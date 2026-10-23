/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Strategy.h
 *  模块:   strategy（L6 刀路策略） / registry（策略注册表与通用入口）
 *  职责:   刀路策略的注册、参数描述与统一生成入口
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **策略是数据，不是代码分支**（ADR-2 的前端一侧）。每种加工策略向注册表
 *      登记一份"参数描述 + 生成函数"，上层便能**按名**创建与调用，而无需在
 *      编译期知道具体有哪些策略——这让第三方策略与内置策略获得同等待遇，
 *      也是 hyperMILL "Machining Strategy 模板"模型的技术底座。
 *
 *      **统一入口的意义**：`XnStrategy_Run` 是 L6 对上层的**唯一**公开入口
 *      （与 `XnOperation_Generate` 配合）。新增一个策略时：
 *      上层调用代码**零改动**、后处理与仿真**零改动**、公共头**零改动**。
 *      这正是 ADR-2"编译器三段式"想要买到的东西，必须在契约层面锁死——
 *      否则一旦某个策略"图省事"直接定义自己的生成函数，边界就破了。
 *
 *      **参数描述与参数分离**：参数以 `XnParamDesc[]` 表描述（名字/类型/范围/
 *      默认值/单位/分组），而不是靠一堆函数重载。这样参数面板、模板继承、
 *      批处理变量替换都能自动从表派生，不必为每个策略手写 UI。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、math/pos、motion/toolpath、
 *           setup/setup
 *  导出:   XnStratFamily、XnParamType、XnParamDesc、XnStrategyDesc、
 *          XnStrategy_Register、XnStrategy_Run、XnStrategy_Find、
 *          XnStrategy_AskParams
 *  不变量: 策略键全局唯一；参数描述中的 offset 落在宿主选项结构体范围内；
 *          同一策略在同版本下参数布局不变
 *  线程:   ctx-confined（注册须在引擎初始化期完成，运行期只读）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev3  W299：**把 `XnStrategy_Run` 的非有限浮点承诺收紧到事实**
 *                    （纯注释，零 ABI）——承诺**成立**（逐族实测：`common` 的
 *                    三个 double 由统一入口的 `sValidateCommon` 覆盖；11 个
 *                    内建族各在 `sValidateOpts` 里逐字段 `isfinite`，覆盖其
 *                    opts 的**全部** double 字段 ⇒ 端到端仍是 `XN_BAD_PARAM`）
 *                    ⇒ 但**校验落点必须写明**：`common` 由统一入口自审，
 *                    **族选项由族入口自审、统一入口不代劳**（它只校验族选项的
 *                    `structSize`）⇒ @retval 与 @note 均已按此收紧；另**如实
 *                    登记**"失败时 `*out` 逐字节未改写"当前**属空洞成立**
 *                    （11 族皆诚实桩 ⇒ 从不写 `*out` ⇒ 无出参可被改写）。
 *      2026-10-20  rev2  W58：补**非有限浮点入参的拒绝契约**（纯注释，零 ABI）——
 *                    `XnStrategy_Register` 拒非有限的参数表边界/默认值；
 *                    `XnStrategy_Run` 拒 `common` 与族选项的非有限浮点字段
 *                    （D-94 第三类浮点入参）。
 *      2026-10-12  rev1  初版（阶段一：L6 策略契约冻结）
 *============================================================================*/
#ifndef XN_STRATEGY_STRATEGY_H
#define XN_STRATEGY_STRATEGY_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Common.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 策略族（用于分组与默认参数选择）[STABLE]
typedef enum XnStratFamily {
    XN_FAM_ROUGH    = 0,  ///< 粗加工（等高/平行/区域清除/摆线）
    XN_FAM_SEMI     = 1,  ///< 半精加工（均匀留量）
    XN_FAM_FINISH   = 2,  ///< 精加工（流线/等距/曲面投影）
    XN_FAM_REST     = 3,  ///< 清根（前刀未到区域）
    XN_FAM_DRILL    = 4,  ///< 钻孔/攻丝/镗孔
    XN_FAM_TURN     = 5,  ///< 车削
    XN_FAM_CONTOUR  = 6,  ///< 轮廓/型腔侧铣
    XN_FAM_SW       = 7   ///< 五轴联动（刀轴驱动）
} XnStratFamily;

/// 参数类型 [STABLE]
typedef enum XnParamType {
    XN_PARAM_DOUBLE = 0,  ///< 双精度实数
    XN_PARAM_INT    = 1,  ///< 整数
    XN_PARAM_BOOL   = 2,  ///< 布尔
    XN_PARAM_ENUM   = 3,  ///< 枚举
    XN_PARAM_VEC3   = 4,  ///< 三维向量
    XN_PARAM_GEOMREF= 5   ///< 几何引用（面/边/曲线集）
} XnParamType;

/// 参数描述（参数面板与模板的自动来源）[STABLE]
///
/// @note **三个 double 字段必须有限**（登记契约，`XnStrategy_Register` 强制）：
///        `minVal` / `maxVal` 是**越界判据的两端**，`defVal` 是**模板解析结果的
///        "引擎默认值"**。NaN 边界会让下游的越界判据**整个被架空**（NaN 与任何值
///        比较恒假 ⇒ `minVal <= maxVal` 恒不成立 ⇒ 越界值被静默接受），
///        NaN 默认值会一路进工艺参数集 ⇒ 故登记时即拒（`XN_BAD_PARAM`），
///        **不夹值、不换缺省**。
typedef struct XnParamDesc {
    const char*   name;     ///< 参数键名（ASCII，<= 32，全局唯一于本策略）
    XnParamType   type;     ///< 类型
    int32_t       offset;   ///< 在宿主选项结构体中的字节偏移（由构建期校验）
    double        minVal;   ///< 下界（BOOL/GEOMREF 忽略）
    double        maxVal;   ///< 上界（BOOL/GEOMREF 忽略）
    double        defVal;   ///< 默认值
    int32_t       group;    ///< 分组号（0 = 基础；1 = 几何；2 = 进给；3 = 高级）
    const char*   unit;     ///< 单位字符串（可空；如 "mm"、"mm/min"、"deg"）
    const char*   label;    ///< 显示名（可空）
} XnParamDesc;

/// 策略描述符（注册时提供）[STABLE]
typedef struct XnStrategyDesc {
    const char*     key;        ///< 策略键（如 "rough_zlevel"；ASCII，<= 48）
    const char*     name;       ///< 显示名
    XnStratFamily   family;     ///< 策略族
    uint32_t        version;    ///< 参数布局版本（**变更布局必须递增**）
    int32_t         optsSize;   ///< 宿主选项结构体字节数（偏移校验用）
    const XnParamDesc* params;  ///< 参数描述表（以 name == NULL 结尾）
    int32_t         nParams;    ///< 参数个数（>= 0）
    const char*     prereq;      ///< 前置条件描述（可空；如"需圆角刀具"）
    /// @note **字段名不可用 `requires`**：那是 C++20 概念的关键字，GCC/Clang/MSVC
    ///   均拒绝其作为标识符。2026-10-13 首次真实编译（WSL gcc 15.2）时当场暴露——
    ///   静态检查与 lint 全绿，只有编译器会拦。命名纪律由此增补：
    ///   **公共头的成员名须避让 C++20 全部关键字**（`17 篇 §4` 黑名单的隐含前提）。
} XnStrategyDesc;

/**
 * @brief 向策略注册表登记一个策略。[STABLE]
 * @param[in] part 所属分区号（**该策略实体将被物化到该分区的实体表**；
 *                   键表仍是描述符的唯一权威，见下方 rev2 注记）。
 * @param[in] desc 策略描述符（`desc->params` 生命周期须覆盖运行期）。
 * @param[out] out 接收策略句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（如 `key` 为空、params 无 NULL 结尾、
 *         **参数表的 `minVal` / `maxVal` / `defVal` 非有限**）。
 * @retval XN_OVERFLOW 同名策略已注册（**不覆盖**：静默覆盖会让已存档的工艺
 *         文件指向错误的实现）。
 * @note **注册只在引擎初始化期允许**。运行期注册会使"策略键 → 实现"的映射
 *       在进程生命周期内漂移，破坏工艺存档的可复现性。
 * @note **rev2 补注（D-103）——描述符里的**全部**指针都必须活得比注册表久**：
 *       本入口把 `XnStrategyDesc` **按值**存入全局注册表 ⇒ `desc->key` /
 *       `desc->name` / `desc->prereq` **以及** `desc->params` 指向的一切
 *       （参数表本身与表内各 `XnParamDesc.name`）**都必须在注册表存活期间有效**。
 *       此前本头只注了 `desc->params` 的生命周期 ⇒ **契约缺口**：
 *       实测把 `key` 放在栈上、登记返回后即悬垂 ⇒ 后续登记会把该条目**误判成同名**
 *       （`XN_OVERFLOW`），而真正的原因是**调用方违约**，不是"策略已存在" ⇒
 *       诊断会误导。⇒ **登记时务必用静态存储期或与引擎同寿命的缓冲**。
 *       下一版考虑"注册表**拷贝**字符串"或提供 `unregister`，本轮不改（属全局表
 *       生命周期设计，且**破坏性**）。
 */
XnStatus XnStrategy_Register(int32_t part, const XnStrategyDesc* desc,
                             XnHandle* out);

/**
 * @brief 按键查找策略句柄。[STABLE]
 * @param[in]  key 策略键。
 * @param[out] out 接收策略句柄。
 * @return XnStatus 成功返回 `XN_OK`；未登记返回 `XN_STRAT_FAULT`。
 * @note 提供此入口是为了让**存档/工艺模板**在加载时能校验所引用的策略仍然
 *       存在，而不是等到生成刀路时才失败。
 * @note **rev2（2026-10-20，负责人裁决 D-49）——本入口返回的句柄有两种形态**：
 *       ① **当前线程已绑定分区** ⇒ 在该分区**惰性物化**出策略实体（11 内建族
 *          在该分区首次被需要时登记），返回**分区实体句柄**（可在该分区的
 *          `XN_STORE_STRATEGY` 类里解析）⇒ **L5 工序可直接引用它**；
 *       ② **未绑定分区** ⇒ 返回**引擎级句柄**（供存档/工艺模板校验存在性用）。
 *       两种形态**位域不相交**（引擎级形态保留分区号 65535 ＋ 槽位基址 2^20，
 *       真实实体槽位上限 2^18）⇒ **句柄自描述其形态**，不依赖"线程是否绑定"
 *       这类环境状态。
 */
XnStatus XnStrategy_Find(const char* key, XnHandle* out);

/**
 * @brief 生成刀路（**L6 统一入口**）。[STABLE]
 * @param[in]     part  所属分区号。
 * @param[in]     strat 策略句柄。
 * @param[in]     op    工序句柄（提供几何、刀具、留量与 Setup 上下文）。
 * @param[in]     opts  策略**族特有**选项（结构体布局由策略描述符的 `optsSize` 决定；
 *                       首字段须为 `structSize`，等于 `optsSize`）。
 *                       **缓冲区必须至少为该族 `optsSize` 字节**——`structSize` 只证明
 *                       "**布局**对得上"，**不证明"块够大"**；谎报块大小 ⇒ 族读字段时
 *                       **越界读**（**责任在调用方**，D-83）。
 * @param[in]     common 跨族**通用**参数（`XnStratCommon`；可空 = 用引擎默认）。
 *                       **rev2 新增**：通用参数与族选项**并列**传入，不嵌套。
 * @param[in]     arena Arena（刀路在其中分配）。
 * @param[in,out] stock 残料模型（可空；非空时按预测结果就地更新，
 *                       **更新后 `predicted` 置 1**，见 Setup.h 更新纪律）。
 * @param[out]    out   接收刀路（借用视图，随 Arena 生命周期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 与策略 `optsSize` 不符，
 *         **或 `common` 的三个浮点字段（`chordTol` / `stepover` / `safeZ`）
 *         非有限**（NaN / ±Inf）——**这一段由本入口自己审**；
 *         **族选项的浮点字段非有限同样返回本码**，但**由族入口自审**
 *         （各族的 `sValidateOpts`；平行/清根两族另有前置核对 `CheckPre`）
 *         ⇒ 本入口**不代劳**族选项的浮点校验（它只校验族选项的 `structSize`）。
 * @retval XN_STRAT_EMPTY_REGION 加工区域为空。
 * @retval XN_STRAT_UNREACHABLE 区域不可达（刀具过小/余量不足/夹具阻挡）。
 * @retval XN_STRAT_TOL_NOT_MET  离散公差严于几何能力。
 * @retval XN_STRAT_GOUGE_PREDICT 自检预判过切（**MILD，可继续**，可生成刀路）。
 * @note `opts` 的实际类型由策略决定，故本入口取 `const void*` 语义
 *       （以 `const XnStratOptsBase*` 传入）。**布局由 `structSize` 自证**，
 *       不做静默重解释——传错布局必须显式失败。
 * @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：`common` 的
 *       `chordTol` / `stepover` / `safeZ` 与族选项的全部浮点字段，任一为
 *       NaN / ±Inf ⇒ `XN_BAD_PARAM`，且**失败时 `*out` 逐字节未改写**。
 *       **校验落点（rev3 订正，W299 逐族实测）**——"拒绝"成立，但**两段的
 *       落点不同**：① `common` 由**本入口**审（`sValidateCommon`，
 *       `src/Strategy/Strategy.cpp`；`chordTol` / `stepover` 还须 `> 0`，
 *       `passes` 须 `>= 1`）；② **族选项的浮点字段由族入口自审**（11 个内建
 *       族各在 `sValidateOpts` 里逐字段 `isfinite`，覆盖其 opts 的**全部**
 *       double 字段）⇒ **本入口分派前只校验族选项的 `structSize`**（布局自证）。
 *       ⚠️ **"失败时 `*out` 逐字节未改写"当前属空洞成立**：11 个内建族
 *       **全是诚实桩**（几何未接入 ⇒ 族入口返回 `XN_NOT_IMPLEMENTED`，
 *       且**从不写** `*out`）⇒ 还没有族会写出参可被改写。
 *       理由：NaN 与任何值比较**恒为 false** ⇒ NaN 穿过所有 `> tol` 类判据 ⇒
 *       **判据静默失效**（离散步长 / 抬刀高度判据失效能产出自交刀路）；
 *       `+Inf` 则穿得过 `!(x > 0.0)` 这类判据。**不夹值、不换缺省**。
 *
 * @note **rev2（2026-10-19，负责人裁决 D-10）**：新增 `common` 形参，
 *       把**通用参数**与**族特有参数**分开传。原设计只有 `const void* opts`
 *       一个入口，导致通用参数（弦高公差/刀轨间距/走刀次数/安全面/自检开关）
 *       只能"复制进每个族的 opts"——10 个族复制 6 个字段，改一次改 10 处。
 *       现在通用参数有**单一归属** `XN/Strategy/Common.h` 的 `XnStratCommon`，
 *       族选项只放本族特有量。
 *       **为什么现在改成本为零**：ABI 基线是 0.1.0 且**尚未发布**；
 *       等 L6 落地后再改就是一次带迁移说明的破坏性变更。
 */
XnStatus XnStrategy_Run(int32_t part, XnHandle strat, XnHandle op,
                        const XnStratCommon* common, const void* opts,
                        XnArena* arena, XnStockModel* stock, XnToolpath** out);

/**
 * @brief 查询策略的参数描述表。[STABLE]
 * @param[in]  strat  策略句柄。
 * @param[out] params 接收参数描述数组指针（**借用视图**，指向注册时的表）。
 * @param[out] n      接收参数个数。
 * @param[out] optsSize 接收选项结构体字节数（可空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @note 借用视图——注册表的描述符生命周期由注册方保证为进程级。
 */
XnStatus XnStrategy_AskParams(XnHandle strat, const XnParamDesc** params,
                              int32_t* n, int32_t* optsSize);

/**
 * @brief 读取策略的**描述符**（键 / 族 / 版本 / 前置条件 / 选项大小）。[STABLE]
 * @param[in]  strat 策略句柄。
 * @param[out] desc  接收描述符拷贝（`params` 字段为借用视图，指向注册时的表）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **rev2 增补（2026-10-13，负责人裁定 D-21）**：此前只有
 *       `XnStrategy_AskParams` 能取到**参数表**，而 `key` / `family` / `version` /
 *       `optsSize` / `requires` **取不到**——L11 模板要绑策略版本、
 *       机床能力检查要读 `family`、存档要记 `version`，全都无从下手。
 * @note `version` 是**模板绑定的一部分**：模板记录的策略版本必须与实现当前
 *       登记的版本一致，否则模板解析结果不可复现（`XnTemplate` 的覆盖链依赖
 *       参数表的**具体形状**，参数表变了、覆盖链的语义就变了）。
 */
XnStatus XnStrategy_AskDesc(XnHandle strat, XnStrategyDesc* desc);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_STRATEGY_STRATEGY_H */