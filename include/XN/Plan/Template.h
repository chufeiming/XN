/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Template.h
 *  模块:   plan（L11 工艺规划） / template（工艺模板）
 *  职责:   工艺模板的继承链、覆盖形式、来源标记与规范化序列化
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **L11 属 Component，不进 `xn_core`**（21 篇 §3.2 与 §4 的第 1 条否决项）：
 *      工艺模板是**可变的业务资产**，随行业演化极快；进核心会让 ABI 冻结被
 *      模板变更绑架。故本头只提供**模板数据与决策逻辑**；而**注册机制、
 *      参数描述、版本协商在核心**（`Strategy.h` 的 `XnParamDesc` 与
 *      `XnStrategyDesc`）——模板**消费**前者，不重新发明后者。
 *
 *      **只存差异 + 显式来源标记，不做全量展开**（12 篇 §2.2）：模板链上每一层
 *      只记自己显式声明的那些项；解析时按父链深度优先**扁平化一次**。
 *      展开之所以必要，是因为"未声明"与"显式声明了默认值"**必须可区分**——
 *      否则变型审阅做不了：审阅者要能回答"这一项是继承来的，还是这一层
 *      恰好也写了默认值"。为此每条记录都带**来源标记**（`XnParamSource`）与
 *      **来源标识**（模板键 / 工序标识 / 变量名）；而"未声明"用
 *      `XN_OVR_NONE` 这个**独立的覆盖形式**表示，而不是"值恰好等于默认值"。
 *
 *      **覆盖有三种形式**（12 篇 §2.2 的表）：值覆盖（简单调参）、区间约束
 *      （材料不确定时的稳健约束）、条件覆盖（如"若材料为铝合金则 …"）。
 *      三者是**同一字段的三种解释**，不是三套结构——故用 `XnOverrideKind`
 *      区分、`XnOverride` 统一承载，避免"三套结构各带一份 paramKey/src"。
 *
 *      **模板可 diff 是 XN 相对商业 CAM 的超越点**（12 篇 §2.3）：商业 CAM 的
 *      模板是二进制工程文件，跨版本不可读、不可 diff；XN 把模板序列化为
 *      **规范化文本**（键序固定、浮点精度固定、**无时间戳**），于是任意两版
 *      模板能 diff 出真正的工艺变更。"无时间戳"不是洁癖：带了时间戳，同一份
 *      工艺的两次导出就永远不同，diff 会被噪声淹没。
 *
 *      **模板版本独立于内核版本**（12 篇 §2.4）：模板只依赖 `XnParamDesc` 的
 *      **名字与单位**，不依赖任何结构体布局——本头因此**不引用任何 `offset`**，
 *      绑定点是参数键名 + 单位。内核升到 2.0 不会让模板库作废。
 *
 *      **不做什么**：本层不替工艺人员决定"用哪个模板、参数填多少"
 *      （12 篇 §7）——继承/覆盖/校验是机制，决策在上层。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、strategy/strategy（参数描述表）
 *  导出:   XnParamSource、XnOverrideKind、XnCondDim、XnCondOp、XnCond、
 *          XnOverride、XnParamSet、XnSemVer、XnResolveCtx、XnSerializeMode、
 *          XnDiffKind、XnDiffItem、XnDiff、XnPlanFault、XnTemplateOpts、
 *          XnTemplate、XnTemplate_Create / _Ask / _Delete / _SetOverride /
 *          _Resolve / _Serialize / _Diff / _Find / _AskParams
 *  不变量: 模板实体只存**仅差异**（未声明的参数不出现在模板记录里）；
 *          解析结果中每个策略参数**恰好一条**记录，未声明者为 `XN_OVR_NONE`；
 *          序列化对同一语义的模板**逐字节相同**（键序固定、精度固定、无时间戳）；
 *          覆盖链按父链深度优先**扁平化一次**（不在运行期逐层查表）
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  **只改注释**（W102 / D-142 ⑤）：`XnTemplate_Resolve` 补
 *                    "引擎默认值 `defVal` 非有限 ⇒ `XN_BAD_PARAM`"；`XnTemplate_AskParams`
 *                    补"参数表边界（`minVal`/`maxVal`）非有限 ⇒ `XN_BAD_PARAM`
 *                    ⇒ **坏表不外借**"。**零 ABI 变化**。
 *      2026-10-19  rev1  初版（阶段一：L11 工艺规划契约冻结；工艺规划组）
 *============================================================================*/
#ifndef XN_PLAN_TEMPLATE_H
#define XN_PLAN_TEMPLATE_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Strategy/Strategy.h"

#ifdef __cplusplus
extern "C" {
#endif

/// L11 工艺规划段的失败码（段内序号 1；段号见 `Status.h` 的 `XN_SEG_PLAN`）[EVOLVING]
///
/// @note **本码在 Plan 头内定义，而不是在 `Status.h`**：`Status.h` 已冻结，
///       且未预留 `XN_PLAN_FAULT`；而 01 篇 §6.5 要求"错误码归属必须与
///       实际发出阶段一致"——工艺段的失败不该记成 Core 段的 `XN_BAD_PARAM`。
/// @note **若日后 `Status.h` 补上同名宏，须删除本处定义**：重复定义会
///       **编译失败**——这正是我们要的性质：冲突必须显形，不得静默。
#define XN_PLAN_FAULT XN_MAKE_STATUS(XN_SEG_PLAN, 1)

/**
 * L11 工艺规划段的结构化失败分类。[EVOLVING]
 *
 *  @note **下沉到本头的原因同 `Status.h` 的 `XnPrepFault`**：C 不能前向声明
 *        enum，而 `Workflow.h` / `Batch.h` / `Schedule.h` / `Probe.h` 四个头
 *        都要按值引用本枚举；若各头各定义一份，四份枚举会各自漂移。
 *  @note 本枚举**不含文本描述入口**：Plan 是 Component、不进 `xn_core`，
 *        不占用核心的 `XnStatus_Text` 表；文本由宿主侧给出。
 */
typedef enum XnPlanFault {
    XN_PLANFAULT_OK           = 0,   ///< 无失败
    XN_PLANFAULT_NO_TEMPLATE  = 1,   ///< 模板不存在或版本不匹配
    XN_PLANFAULT_CHAIN_BROKEN = 2,   ///< 父模板链断裂（父键不存在或成环）
    XN_PLANFAULT_PARAM_UNKN   = 3,   ///< 参数键不在策略参数表内（拼错或已被移除）
    XN_PLANFAULT_UNIT_DRIFT   = 4,   ///< 单位漂移：模板记录的单位与策略参数表不符
    XN_PLANFAULT_RANGE        = 5,   ///< 区间约束与继承值冲突（继承值落在区间外）
    XN_PLANFAULT_VAR_UNDEF    = 6,   ///< 变量未定义（**禁止**替换为 0 或留空）
    XN_PLANFAULT_VAR_ROLE     = 7,   ///< 变量目标参数的工艺角色不允许被替换
    XN_PLANFAULT_LIMIT        = 8,   ///< 违反刀具额定上限（**报错而非钳位**）
    XN_PLANFAULT_ORDER        = 9,   ///< 排序键冲突（不同装夹不可混排）
    XN_PLANFAULT_CAPABILITY   = 10,  ///< 机床能力不足（策略所需能力机床不支持）
    XN_PLANFAULT_OTHER        = 11   ///< 其它
} XnPlanFault;

/// 参数值的来源标记（"未声明"与"显式声明默认值"的分界）[EVOLVING]
typedef enum XnParamSource {
    XN_PSRC_NONE      = 0,  ///< 哨兵：未声明（继承链上无人显式声明）
    XN_PSRC_DEFAULT   = 1,  ///< 引擎默认值（`XnParamDesc.defVal`；**不是**显式声明）
    XN_PSRC_TEMPLATE  = 2,  ///< 模板显式声明（`origin` 给出模板键）
    XN_PSRC_OPERATION = 3,  ///< 工序显式设置（`origin` 给出工序标识）
    XN_PSRC_VARIABLE  = 4   ///< 批处理变量替换（`origin` 给出变量名）
} XnParamSource;

/// 覆盖形式（12 篇 §2.2 的三种形式 + 未声明哨兵）[EVOLVING]
typedef enum XnOverrideKind {
    XN_OVR_NONE   = 0,  ///< 未声明（继承而来；与"显式声明了默认值"**可区分**）
    XN_OVR_VALUE  = 1,  ///< 值覆盖：直接给一个值
    XN_OVR_RANGE  = 2,  ///< 区间约束：值必须落在 [下界, 上界] 内
    XN_OVR_COND   = 3   ///< 条件覆盖：上下文满足判据时生效
} XnOverrideKind;

/// 条件覆盖的判据维度（只取上下文属性，不取参数间耦合）[EVOLVING]
typedef enum XnCondDim {
    XN_COND_NONE      = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_COND_MATERIAL  = 1,  ///< 材料（牌号或牌族；由宿主解析为字符串）
    XN_COND_MACHINE   = 2,  ///< 机床（型号或能力标签）
    XN_COND_STOCKTYPE = 3,  ///< 毛坯类型（取值同 `XnStockType`）
    XN_COND_STOCKDIM  = 4   ///< 毛坯特征尺寸（数值维度，mm）
} XnCondDim;

/// 条件覆盖的比较算子 [EVOLVING]
typedef enum XnCondOp {
    XN_CONDOP_EQ  = 0,  ///< 等于（字符串维度为精确匹配）
    XN_CONDOP_NEQ = 1,  ///< 不等于
    XN_CONDOP_GE  = 2,  ///< 大于等于（**仅**数值维度）
    XN_CONDOP_LE  = 3   ///< 小于等于（**仅**数值维度）
} XnCondOp;

/// 条件覆盖的判据（维度 + 比较算子 + 取值）[EVOLVING]
typedef struct XnCond {
    XnCondDim   dim;  ///< 判据维度
    XnCondOp    cmp;  ///< 比较算子
    const char* key;  ///< 字符串维度的取值（材料牌号等；精确匹配；可空）
    double      num;  ///< 数值维度的阈值（mm；字符串维度忽略）
} XnCond;

/**
 * 覆盖记录（模板链上的一条"仅差异"；同时是解析结果的载体）[EVOLVING]
 *
 *  @note **同一类型承担两种角色**：模板里存的是"本层显式声明了什么"，
 *        解析结果里存的是"最终生效的是什么、来自哪里"。两者的差别只在
 *        `src` 与 `origin`——模板里的记录 `src` 恒为 `XN_PSRC_TEMPLATE` 或
 *        `XN_PSRC_VARIABLE`，解析结果里可以是任意来源。
 *  @note **"未声明"用 `XN_OVR_NONE` 表示，不靠"值等于默认值"来暗示**：
 *        后者会让"这一层恰好写了默认值"与"没人写过"混同，变型审阅随之失效。
 *
 *  @note **区间约束是一等覆盖形式**（12 篇 §2.2 明确列出"值覆盖 / 区间约束 /
 *        条件覆盖"三种），且 12 篇把"变型审阅做得了"挂在"不声明与显式默认值
 *        必须可区分"上。故区间在**解析结果**里必须可见。
 *  @note **rev2（2026-10-20，负责人裁决 D-43）——两组区间语义正交，不可混用**：
 *        - `v` / `hi`：**本条覆盖声明的值本身**。区间形式时，`v` = 值域下界、
 *          `hi` = 值域上界；其余形式 `hi` 忽略。
 *        - `cLo` / `cHi`：**继承链上累积下来的校验区间**——"最终生效的值必须落在
 *          这里"。典型场景：父模板写"切深 ∈ [1.0, 2.0]"（稳健约束），子模板写
 *          "切深 = 1.5"。此时生效值是单值 1.5，而区间约束**仍在**——它是一条
 *          必须被校验、且必须能被审阅看见的约束。缺了它，父层的稳健意图在
 *          解析后**静默消失**。
 *        两者回答的是不同的问题（"这一层声明了什么"vs"最终值受什么约束"），
 *        故**不合并为一对字段**——合并会让"值本身是区间"与"值受区间约束"不可区分。
 */
typedef struct XnOverride {
    int32_t        structSize; ///< 必须为 `sizeof(XnOverride)`；版本化打头
    XnOverrideKind kind;      ///< 覆盖形式
    const char*    paramKey;   ///< 目标参数键（对应 `XnParamDesc.name`）
    const char*    unit;       ///< 编写时的单位（借用视图；可空；如 "mm"）
    double         v;          ///< 值覆盖：实值；区间覆盖：下界；条件覆盖：条件成立时的实值
    double         hi;         ///< 区间覆盖：上界（含）；其余形式忽略
    XnParamSource  src;        ///< 来源标记
    const char*    origin;     ///< 来源标识（模板键 / 工序标识 / 变量名；借用视图）
    const char*    varName;    ///< 变量名（非空 = 本值是**变量引用**，实值由批处理替换）
    XnCond         cond;       ///< 条件覆盖：判据（其余形式忽略）
    int32_t        constrained;///< 非 0 = 本条生效值受**继承链累积区间**约束
                                ///< （此时 `cLo` / `cHi` 有效，且 `cLo <= cHi`）
                                ///< **rev2 追加**（2026-10-20，负责人裁决 D-43）
    double         cLo;        ///< 继承链累积约束区间：下界（含）；`constrained == 0` 时忽略
    double         cHi;        ///< 继承链累积约束区间：上界（含）；`constrained == 0` 时忽略
} XnOverride;

/**
 * 参数集合（扁平数组；**借用视图**，只读）[EVOLVING]
 *
 *  @note 顺序约定：解析结果按**策略参数描述表的顺序**排列（不是模板声明
 *        顺序，更不是字典序）——这样"同一策略的两份结果逐项对照"天然对齐，
 *        审阅者不必自己做映射。
 *  @note 与 07 篇 §14.2 的草案同构（扁平数组、顺序 == 参数表顺序），
 *        差别是本类型是**借用视图**且带版本化打头——公开 ABI 上不暴露
 *        可写的裸指针数组。
 */
typedef struct XnParamSet {
    int32_t           structSize; ///< 必须为 `sizeof(XnParamSet)`；版本化打头
    int32_t           n;          ///< 元素个数
    const XnOverride* items;       ///< 元素数组（借用视图；**只读**）
} XnParamSet;

/// 语义化版本（模板版本；**与内核版本独立演进**）[EVOLVING]
typedef struct XnSemVer {
    int32_t major; ///< 主版本：不兼容的模板语义变更
    int32_t minor; ///< 次版本：向后兼容的新增（新增参数键、增设约束）
    int32_t patch; ///< 修订号：不改变语义的修正（措辞、注释、序列化细节）
} XnSemVer;

/// 解析上下文（条件覆盖与工序跳过的求值环境）[EVOLVING]
typedef struct XnResolveCtx {
    int32_t     structSize; ///< 必须为 `sizeof(XnResolveCtx)`；版本化打头
    const char* material;   ///< 材料牌号（借用视图；可空）
    const char* machine;    ///< 机床型号或能力标签（借用视图；可空）
    int32_t     stockType;  ///< 毛坯类型（取值同 `XnStockType`；-1 = 未知）
    double      stockDim;   ///< 毛坯特征尺寸（mm；用于数值维度条件）
} XnResolveCtx;

/// 序列化模式（决定输出本模板的声明，还是解析后的有效值）[EVOLVING]
typedef enum XnSerializeMode {
    XN_SERMODE_OWN      = 0,  ///< 本模板自身的声明（仅差异；不含继承）
    XN_SERMODE_RESOLVED = 1   ///< 解析后的有效值（含继承与来源标识）
} XnSerializeMode;

/// 差异种类（两模板解析结果之间的一处不同）[EVOLVING]
typedef enum XnDiffKind {
    XN_DIFF_NONE    = 0,  ///< 哨兵：未指定
    XN_DIFF_ADDED   = 1,  ///< 新增（右侧有、左侧无）
    XN_DIFF_REMOVED = 2,  ///< 删除（左侧有、右侧无）
    XN_DIFF_CHANGED = 3   ///< 变更（两侧都有但值不同）
} XnDiffKind;

/// 单条差异（变型审阅的载体）[EVOLVING]
typedef struct XnDiffItem {
    const char* paramKey;  ///< 参数键名
    XnDiffKind  kind;      ///< 差异种类
    double      oldV;      ///< 旧值（`kind` 为 `XN_DIFF_ADDED` 时无意义）
    double      newV;      ///< 新值（`kind` 为 `XN_DIFF_REMOVED` 时无意义）
    const char* oldOrigin; ///< 旧来源标识（借用视图；可空）
    const char* newOrigin; ///< 新来源标识（借用视图；可空）
} XnDiffItem;

/// 差异报告 [EVOLVING]
typedef struct XnDiff {
    int32_t           structSize; ///< 必须为 `sizeof(XnDiff)`；版本化打头
    int32_t           nItems;     ///< 差异条数
    int32_t           nSame;      ///< 未变化项数（供审阅进度显示）
    const XnDiffItem* items;      ///< 差异数组（借用视图，随 Arena）
} XnDiff;

/// 模板创建选项（版本化）[EVOLVING]
typedef struct XnTemplateOpts {
    int32_t    structSize;   ///< 必须为 `sizeof(XnTemplateOpts)`；版本化打头
    const char* key;          ///< 模板键（全局唯一；ASCII，<= 64）
    XnSemVer   version;       ///< 模板版本（与内核版本独立演进）
    const char* parentKey;    ///< 父模板键（可空 = 根模板）
    const char* stratKey;     ///< 绑定的策略键（ASCII，<= 48）
    uint32_t   stratVersion;  ///< 绑定的策略参数布局版本（登记用；比对待 L6 补读入口）
} XnTemplateOpts;

/// 模板实体视图 [EVOLVING]
typedef struct XnTemplate {
    int32_t           structSize;  ///< 必须为 `sizeof(XnTemplate)`；版本化打头
    const char*       key;         ///< 模板键（借用视图）
    XnSemVer          version;     ///< 模板版本
    const char*       parentKey;   ///< 父模板键（借用视图；空 = 根模板）
    const char*       stratKey;    ///< 绑定的策略键（借用视图）
    uint32_t          stratVersion;///< 绑定的策略参数布局版本
    int32_t           nOverrides;  ///< 本模板声明的覆盖条数（**仅差异**）
    const XnOverride* overrides;   ///< 覆盖数组（借用视图，随实体表）
} XnTemplate;

/**
 * @brief 创建工艺模板实体。[STABLE]
 * @param[in]  part 所属分区号（模板注册表在引擎级共享，part 仅用于诊断路由）。
 * @param[in]  opts 模板属性（`opts->structSize` 必须为 `sizeof(XnTemplateOpts)`）。
 * @param[out] out  接收模板句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_PLAN_FAULT 模板键已被占用，或父模板键不存在（见 `XnPlanFault`）。
 * @note **模板注册表在引擎级共享**（与策略注册表同构）：模板是跨零件复用的
 *       业务资产，按分区隔离会让"同一套模板跑不同机台"必须复制三份。
 * @note **同名不覆盖**：键已存在时创建失败。静默覆盖会让已存档的工艺文件
 *       指向另一个模板，且这种错误在工件上表现为"参数莫名其妙变了"。
 */
XnStatus XnTemplate_Create(int32_t part, const XnTemplateOpts* opts, XnHandle* out);

/**
 * @brief 读取模板实体属性。[STABLE]
 * @param[in]  h   模板句柄。
 * @param[out] out 接收属性拷贝（含键、版本、父键、策略绑定与覆盖数组）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或 `out->structSize` 不符。
 * @retval XN_STALE_HANDLE 句柄悬空（世代号不匹配）。
 * @note 标量字段为**值拷贝**；`overrides` 为**借用视图**：生命周期随实体表，
 *       一律 `const`、调用方不得释放或改写（见 `GeomSet.h` 的同类约定）。
 */
XnStatus XnTemplate_Ask(XnHandle h, XnTemplate* out);

/**
 * @brief 删除模板实体。[STABLE]
 * @param[in] h 模板句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @warning **不级联**：删除父模板不会自动改写子模板的父键，删除后子模板的
 *          覆盖链即断裂，解析时返回 `XN_PLAN_FAULT`（`XN_PLANFAULT_CHAIN_BROKEN`）。
 *          这是刻意的：级联改写子模板等于替人做了"改版"这个工艺决策。
 */
XnStatus XnTemplate_Delete(XnHandle h);

/**
 * @brief 追加（或替换）一条覆盖声明。[STABLE]
 * @param[in] h  模板句柄。
 * @param[in] ov 覆盖记录（`ov->structSize` 必须为 `sizeof(XnOverride)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符；**或本批新增覆盖的浮点
 *         字段为 NaN / ±Inf**（`hi`（值/条件形式）、`cLo` / `cHi`、`cond.num`
 *         （字符串维度））——**形态非法**；`v` 与区间形式的 `hi`、数值维度的
 *         `cond.num` **既有守卫已覆盖**（判据与错误码原样保留，D-102 ①）。
 * @retval XN_PLAN_FAULT 覆盖形式与字段不自洽（如区间上下界倒置）。
 * @note **本模板对同一参数键最多声明一条**：再次声明同一键即**替换**
 *       （而非追加），否则同一键会出现两条互相矛盾的记录，而"哪条生效"
 *       取决于遍历顺序——那会让模板的解析结果不可复现（违反 P6）。
 * @note **只写差异**：本入口**不**接受"把整个参数表铺开"式的写入意图；
 *       未声明的参数不出现在模板记录里，解析时按父链继承。
 * @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：`NaN` 与任何值的
 *       比较恒为 false ⇒ 区间判据 `hi < v` **恒假** ⇒ 区间倒置被静默放过。
 *       校验置于**任何落笔之前** ⇒ 失败时模板槽位逐字节未改写。
 */
XnStatus XnTemplate_SetOverride(XnHandle h, const XnOverride* ov);

/**
 * @brief 解析模板的覆盖链，得到逐参数的最终有效值。[STABLE]
 * @param[in]  h    模板句柄。
 * @param[in]  ctx  解析上下文（可空 = 只解析无条件覆盖）。
 * @param[in]  arena Arena（结果数组在其中分配；由调用方持有并释放）。
 * @param[out] out  接收参数集合（**借用视图**，随 Arena 生命周期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针；**或 `ctx` 非空且 `ctx->stockDim` 为 NaN / ±Inf**
 *         ——**形态非法**；**或引擎默认值的 `defVal` 为 NaN / ±Inf**（默认值被
 *         **物化进工艺参数集** ⇒ 非有限值直接进后续判据）。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_PLAN_FAULT 父链断裂、参数键不在策略参数表内、或单位漂移。
 * @note **解析只做一次扁平化**：按父链深度优先求出"根 → … → 本层"的覆盖序，
 *       就地合并成一份结果（07 篇 §14.2 的确定性覆盖序）：
 *       `默认值 < 父模板 < 子模板 < 工序显式设置 < 批处理变量替换`。
 *       **不在运行期逐层查表**——批处理 N 个零件就是 N 次链解析，且中途
 *       模板被改会漂移。
 * @note **结果覆盖策略的每一个参数，恰好一条记录**：未被任何层声明的参数
 *       以 `XN_OVR_NONE` 出现（其 `src` 为 `XN_PSRC_DEFAULT`，即引擎默认值，
 *       **不是**某层显式声明）。这正是"未声明"与"显式声明默认值"的分界。
 * @note **区间约束不产生值**：区间只约束——继承值落在区间外时返回
 *       `XN_PLAN_FAULT`（`XN_PLANFAULT_RANGE`），落在区间内则沿用继承值。
 * @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：`stockDim` 参与
 *       条件判据求值 ⇒ `NaN` 让 `>=` / `<=` **恒不成立**（条件覆盖被**静默
 *       跳过**）、`!=` **恒成立**（误判成立）⇒ 解析结果静默答错。校验置于
 *       **任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。
 */
XnStatus XnTemplate_Resolve(XnHandle h, const XnResolveCtx* ctx, XnArena* arena,
                            XnParamSet** out);

/**
 * @brief 把模板序列化为规范化文本。[STABLE]
 * @param[in]  h     模板句柄。
 * @param[in]  mode  序列化模式（声明 or 解析后的有效值）。
 * @param[in]  ctx   解析上下文（可空；仅 `XN_SERMODE_RESOLVED` 用到）。
 * @param[in]  arena Arena（文本在其中分配；由调用方持有并释放）。
 * @param[out] out   接收文本首地址（**借用视图**，随 Arena 生命周期）。
 * @param[out] len   接收文本字节数（不含结尾的 `\0`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针；**或 `ctx` 非空且 `ctx->stockDim` 为 NaN / ±Inf**
 *         ——**形态非法**。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_PLAN_FAULT `mode` 为解析模式而解析失败。
 * @note **规范化是契约的一部分，不是实现细节**：键序固定（按参数键名字典序）、
 *       浮点定点 6 位小数、负零归一为 `0.000000`、**无时间戳**、无绝对路径、
 *       无机器标识。同一语义的模板序列化结果**逐字节相同**——这是外部
 *       `diff` 工具能 diff 出"真正的工艺变更"的前提（12 篇 §2.3）。
 * @note 文本形如 `xn-template/1` 抬头 + 键/版本/父键/策略行 + 每参数一行；
 *       行尾一律 `\n`，文本以 `\0` 结尾但 `len` 不含它。
 * @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：同 `XnTemplate_Resolve`
 *       ——`stockDim` 非有限 ⇒ 条件判据静默失效 ⇒ 序列化出的有效值与刀路不一致。
 *       校验置于**任何落笔之前** ⇒ 失败时 `*out` / `*len` 逐字节未改写。
 */
XnStatus XnTemplate_Serialize(XnHandle h, XnSerializeMode mode,
                              const XnResolveCtx* ctx, XnArena* arena,
                              char** out, int32_t* len);

/**
 * @brief 比较两个模板的解析结果，给出逐项差异。[STABLE]
 * @param[in]  a     左侧模板句柄（旧版）。
 * @param[in]  b     右侧模板句柄（新版）。
 * @param[in]  ctx   解析上下文（可空）。
 * @param[in]  arena Arena（差异数组在其中分配；由调用方持有并释放）。
 * @param[out] out   接收差异报告（**借用视图**，随 Arena 生命周期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针；**或 `ctx` 非空且 `ctx->stockDim` 为 NaN / ±Inf**
 *         ——**形态非法**。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_PLAN_FAULT 解析失败（父链断裂或参数键非法）。
 * @note 比较的是**解析后的有效值**（含继承），不是两边的声明列表——声明
 *       列表之差无法回答"改版后实际变了什么"。每条差异同时给出旧/新的
 *       **来源标识**，审阅者能直接看到"这一项是从哪个模板继承来的"。
 * @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：同 `XnTemplate_Resolve`
 *       ——`stockDim` 非有限 ⇒ 条件判据静默失效 ⇒ diff 比的是**两份都不对**的
 *       解析结果。校验置于**任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。
 */
XnStatus XnTemplate_Diff(XnHandle a, XnHandle b, const XnResolveCtx* ctx,
                         XnArena* arena, XnDiff** out);

/**
 * @brief 按键（可选按版本）查找模板句柄。[STABLE]
 * @param[in]  key 模板键。
 * @param[in]  ver 模板版本（可空 = 取该键的**最新**版本）。
 * @param[out] out 接收模板句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_PLAN_FAULT 模板不存在或版本不匹配（XN_PLANFAULT_NO_TEMPLATE）。
 * @note 供**存档与批处理**在加载时校验所引用的模板仍然存在，而不是等到
 *       生成刀路时才失败（与 `XnStrategy_Find` 同理）。
 */
XnStatus XnTemplate_Find(const char* key, const XnSemVer* ver, XnHandle* out);

/**
 * @brief 取模板所绑策略的参数描述表。[STABLE]
 * @param[in]  h      模板句柄。
 * @param[out] params 接收参数描述数组指针（**借用视图**，指向注册时的表）。
 * @param[out] n      接收参数个数。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针；**或参数描述表的边界（`minVal`/`maxVal`）为
 *         `NaN` / `±Inf`**——**形态非法**（边界非有限 ⇒ 越界判据 `minVal <=
 *         maxVal` **恒假** ⇒ **越界值被静默接受**）⇒ **坏表不外借**（合法表的
 *         行为逐位不变）。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_PLAN_FAULT 模板绑定的策略未登记，或模板声明了参数表里没有的键。
 * @note **本入口同时是一次"模板 ↔ 策略"的一致性检查**：模板里出现的每个
 *       参数键都必须在策略参数表内，否则返回 `XN_PLAN_FAULT`
 *       （`XN_PLANFAULT_PARAM_UNKN`）——键拼错、策略改版删键，都在这里暴露，
 *       而不是等到生成刀路时静默用错值。
 * @note 模板**只依赖参数键的名字与单位**，不依赖结构体布局：策略改版新增
 *       参数不会让旧模板失效（新增键在旧模板里是"未声明"，即继承默认）。
 */
XnStatus XnTemplate_AskParams(XnHandle h, const XnParamDesc** params, int32_t* n);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_PLAN_TEMPLATE_H */
