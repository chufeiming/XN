/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   MultiAxis.h
 *  模块:   strategy（L6 刀路策略） / multiaxis（五轴综合策略族）
 *  职责:   五轴联动的族契约：刀轴策略、形态过渡、刀轴连续性与限位预判级别
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本族只管"生成什么刀轴"，不管"机床解不解决得出来"**（07 篇 §11）。关节
 *      角 A/B/C 属 L8，在选定机床后才产生；本族产出的是刀尖位置 + 刀轴向量。
 *
 *      **球头刀的中心零速问题决定了 λ 必须存在**（07 篇 §11.1）：刀轴严格沿法
 *      向时，球头刀的接触点位于球心正下方，该点线速度为 0，只靠自转切削 ⇒ 产
 *      生"抛光摩擦"而非切削，效率极低且烧刀。λ（前/后角）的唯一作用就是把接触
 *      点沿球面偏移（偏心距 = R_ball·sin λ），工程默认 15°。
 *      六种刀轴策略：法向、远离（法向绕切向朝远离前进方向倾 λ）、朝向（朝迎
 *      着前进方向倾 λ）、固定向量（平行铣）、锥角（与主轴轴线成固定锥角 γ，
 *      叶盘/整体叶盘，刃口磨损均匀）、混合（主副策略按权重插值）。
 *
 *      **形态过渡必须用球面插值，且必须复查转角上限**（07 篇 §11.2）。
 *      `XN_MOVE_ARC_MORPH` 的契约是"只动 axis 不动 pt"；插值**必须用 Slerp 而
 *      非分量线性插值再归一化**——后者改变角度随时间的分布（先快后慢），使角
 *      速度不可控、机床抖动。生成后的**修复承诺**是复查
 *      `XnToolpath_Stats.maxAxisTurn` 不超过本族的刀轴转角上限。
 *
 *      **奇异的应对是"不制造奇异"，而不是"处理奇异"**。奇异的成因是刀轴与某
 *      旋转关节轴共线（该轴角不唯一）；L8 的既定处置是 `XnIkStatus.AXIS_LOCKED`
 *      ——单轴锁死时**返回成功**，该轴角由上游固定取上一刀位值，两轴同时锁死才
 *      是硬失败（`XN_MACH_AXIS_LOCK`）。**本族不感知也不依赖该分类**：L6 → L8
 *      是**向上跨越一层**的依赖，07 篇 §11.3 已明文否决（会形成 L6↔L8 双向依
 *      赖，破坏分层的单向性），本仓依赖门禁的层号表亦不允许 L6 引用 L8 的头。
 *      本族能承担且**必须**承担的是"不制造奇异"：① 刀轴场连续（相邻刀位夹角
 *      不超过转角上限）——刀轴突变会让某个旋转轴瞬间对心，是奇异的常见诱因；
 *      ② 策略边界处的刀轴跳变一律用 morph 链过渡，**不得直接跨接**。
 *
 *      **限位预判分三级，本族只直接实现第一级的降级形态**（07 篇 §11.3）：
 *        · 级别 1（静态可达性，零成本）：由刀具长度 + 机床行程做**保守包络**
 *          检查。真正的可达性包络需要运动学层新增一个**可达性包络查询入口**
 *          （07 篇 §17 D-09 已登记该缺口，**该入口尚未冻结**），故当前只能用
 *          行程盒（`XnLimit.travel`）+ 刀身长度（`XnTool.fluteToHolder`）做
 *          静态包络，**会产生误报**。
 *          ⇒ 级别 1 的结果**不是硬失败**：保守包络误报率高，硬失败会拒掉大量
 *          本可加工的刀路。超出者**记诊断、仍生成刀路**。
 *        · 级别 2（采样探测，推荐）：每 N 个刀位试探一次，记录首个超限索引。
 *          **回调契约已冻结**（07 篇 D-08 的原型；台账 23 篇 ③ 采纳）⇒ 本头
 *          **追加**回调型新入口 `XnMultiAxis_ProbeSample` ＋ 配套新结构体
 *          （**新结构体 + 新入口**；**不改** `XnMultiAxisOpts`——族 opts 带
 *          精确 `structSize` 校验 ⇒ 追加字段 ≡ **破坏性变更**）。
 *          ★ **注入点仍不在族 opts 里** ⇒ **族 opts 的 `probe = SAMPLE` 仍被
 *          显式拒绝**（族内限位预判分级判据返 `XN_NOT_IMPLEMENTED`，
 *          **不静默降级为级别 1**）：opts 结构体**装不下回调**，而级别 2 的
 *          能力由**独立入口**承载 ⇒ 两条路径各司其职、互不冒充。
 *        · 级别 3（完整 IK）：由 L8 批量求解完成，超限时把首个坏点索引回报给
 *          L6，由 L6 切换刀轴策略或收紧 λ——**不在 L6 的返回码里**。
 *
 *      **跨族量一律不重复定义**（本族不定义的项及其宿主）：
 *      留量 → `XnOperation.stockAllow`（L5）；离散公差 → `XnGeomSet.tolEff`
 *      （L4）；刀具几何与刀身长度 → `XnTool`（L2）；机床行程与限位 → `XnLimit`
 *      （L3）；面语义分组 → `XnFaceGroup`（L4）。**刀轴策略与刀轴转角上限属
 *      本族**：刀轴向量是五轴族的存在理由；转角上限是**可验证的后置条件**
 *      （`XnToolpath_Stats.maxAxisTurn`），不是可调的工艺偏好。
 *------------------------------------------------------------------------------
 *  依赖:   math/pos、tool/tool、machine/machine、geomprep/geomset、
 *           motion/toolpath、setup/setup、strategy/strategy（仅允许向下依赖）
 *  导出:   XnMultiAxisStrategy、XnMultiAxisProbe、XnMultiAxisOpts、
 *           XnMultiAxis_DefaultOpts、XnMultiAxis_AskParams、
 *           XnReachProbe、XnMultiAxisProbeSample、XnMultiAxisProbeRequest、
 *           XnMultiAxisProbeResult、XnMultiAxis_ProbeSample
 *  不变量: 选项结构体首字段为 `structSize` 且等于 `sizeof(XnMultiAxisOpts)`；
 *          参数描述表的每一项 `offset` 落在本结构体内且与字段一一对应；
 *          产出 Move 仅限 `XN_MOVE_RAPID`、`XN_MOVE_FEED`、`XN_MOVE_ARC`、
 *          `XN_MOVE_LEAD_IN`、`XN_MOVE_LEAD_OUT`、`XN_MOVE_ARC_MORPH`
 *          （07 篇 §2 硬约束）；产出刀路须满足
 *          `XnToolpath_Stats.maxAxisTurn <= maxAxisTurn`；
 *          **探测请求 / 探测结果**的首字段均为 `structSize` 且分别等于
 *          `sizeof(XnMultiAxisProbeRequest)` / `sizeof(XnMultiAxisProbeResult)`；
 *          **探测入口的失败期不改写调用方出参**（逐字节未改写）；
 *          **被探测刀位的 6 个浮点分量逐字段有限**（非有限 ⇒ `XN_BAD_PARAM`，
 *          **不夹取、不换缺省**）
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev3  W300②：**追加**级别 2 采样探测的**回调通道**（原型逐字
 *                    取自《07 篇》§17 D-08；台账 23 篇 ③ 已采纳）——
 *                    `XnReachProbe` ＋ `XnMultiAxisProbeSample` /
 *                    `XnMultiAxisProbeRequest` / `XnMultiAxisProbeResult`
 *                    ＋ 新入口 `XnMultiAxis_ProbeSample`。
 *                    ★ **只追加**：既有 `XnMultiAxisOpts` **一字未改**（族 opts
 *                    带精确 `structSize` 校验 ⇒ 追加字段 ≡ **破坏性变更**）
 *                    ⇒ 注入点**不在族 opts 里**，而是**独立的新结构体 +
 *                    独立的新入口**。
 *                    ★ **族 opts 的 `probe = SAMPLE` 仍被显式拒绝**（opts 装不下
 *                    回调 ⇒ 级别 2 的能力由独立入口承载；**不静默降级为级别 1**）。
 *      2026-10-20  rev2  W63：补**非有限浮点入参的拒绝契约**与 `fixedAxis`
 *                    "族入口当前不读该字段"的说明（纯注释，零 ABI；D-94 第三类
 *                    浮点入参）。
 *      2026-10-19  rev1  初版（阶段一：L6 策略契约冻结；策略组 B）
 *============================================================================*/
#ifndef XN_STRATEGY_MULTIAXIS_H
#define XN_STRATEGY_MULTIAXIS_H

#include <stdint.h>

#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Strategy.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 本族的策略键（注册表用；ASCII，<= 48）[STABLE]
#define XN_STRAT_KEY_MULTIAXIS "sw_blend"

/// 本族的策略族归属（五轴联动族）[STABLE]
#define XN_STRAT_FAMILY_MULTIAXIS XN_FAM_SW

/// 五轴刀轴策略（刀轴向量的生成方式）[EVOLVING]
typedef enum XnMultiAxisStrategy {
    XN_MULTIAXIS_STRATEGY_NONE   = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_MULTIAXIS_STRATEGY_NORMAL = 1,  ///< 法向：刀轴取接触点处法向（球头刀接触点零速）
    XN_MULTIAXIS_STRATEGY_SWARM  = 2,  ///< 远离：法向绕切向朝远离前进方向倾 λ
    XN_MULTIAXIS_STRATEGY_TOWARD = 3,  ///< 朝向：法向绕切向朝迎着前进方向倾 λ
    XN_MULTIAXIS_STRATEGY_FIXED  = 4,  ///< 固定向量：刀轴恒为 `fixedAxis`（平行铣）
    XN_MULTIAXIS_STRATEGY_CONE   = 5,  ///< 偏摆（锥角）：刀轴与主轴轴线成固定锥角 γ
    XN_MULTIAXIS_STRATEGY_BLEND  = 6   ///< 混合：主策略与副策略按权重插值
} XnMultiAxisStrategy;

/// 限位预判级别（07 篇 §11.3 的三级预判）[EVOLVING]
typedef enum XnMultiAxisProbe {
    XN_MULTIAXIS_PROBE_NONE   = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_MULTIAXIS_PROBE_OFF    = 1,  ///< 不预判：生成后由 L8 全量 IK 反馈
    XN_MULTIAXIS_PROBE_STATIC = 2,  ///< 级别 1：静态包络（行程盒 + 刀身长度；保守）
    XN_MULTIAXIS_PROBE_SAMPLE = 3   ///< 级别 2：采样探测（需 L7/L8 注入回调；契约待补）
} XnMultiAxisProbe;

/**
 * 五轴综合加工选项（版本化）[EVOLVING]
 *
 *  @note **字段顺序按"实数在前、枚举在后"排布**，且新增字段只能追加到末尾：
 *        参数描述表的 `offset` 是存档与模板的绑定点，插入字段会让已存档的
 *        工艺文件整体错位（07 篇 §14.1）。
 *  @note **本族不承载留量、离散公差、刀具几何与机床限位**：分别由
 *        `XnOperation.stockAllow`、`XnGeomSet.tolEff`、`XnTool`、`XnLimit`
 *        承担。
 *  @note **本族不引用运动学层的类型**：L6 → L8 是向上跨越一层，07 篇 §11.3
 *        明文否决。故奇异分类（`XN_IK_AXIS_LOCKED`）与关节角解算**不在本头
 *        的契约面内**；本族以"刀轴场连续"这一可验证的后置条件来履行"不制造
 *        奇异"的义务。
 *  @note **`blendWeight` 是标量权重**：07 篇 §11.1 描述的"分区权重插值"需要
 *        一张随位置变化的权重场，该契约尚未冻结；本族先支持标量权重。
 *  @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：本结构的 4 个
 *        double（`coneAngle` / `leadAngle` / `maxAxisTurn` / `blendWeight`）与
 *        通用参数 `XnStratCommon` 的 3 个 double（`chordTol` / `stepover` /
 *        `safeZ`）任一为 NaN / ±Inf ⇒ 消费方（`XnStrategy_Run` 与**本族族入口**）
 *        返回 `XN_BAD_PARAM`，**失败时出参逐字节未改写**。理由：NaN 与任何值
 *        比较**恒为 false** ⇒ 穿过所有 `> tol` 类判据 ⇒ **判据静默失效**
 *        （锥角/转角上限判据失效能产出不可达刀轴；离散步长判据失效 ⇒ 刀轨点
 *        分布不受控；`safeZ` 非有限 ⇒ 抬刀判据失效 ⇒ 抬不过腔口 ⇒ 快移穿工件）。
 *        **不夹值、不换缺省**。`safeZ` 的**负值合法**（负值 = 取毛坯顶面）
 *        ⇒ 只拒**非有限**，不拒负值。
 *  @note **`fixedAxis` 的三个分量当前**不参与**族入口的任何计算**（FIXED 策略
 *        的固定刀轴由几何段的 `XnMultiAxisCtx.fixedAxis` 承载，层内上下文不
 *        从本选项结构体读取该字段）⇒ 故它**不在**本条的拒绝契约内（属
 *        "入口不读该字段"）。**不自动修正**：一旦几何段接线后真的读取本字段，
 *        必须**同批**补上非有限拒绝，否则该字段的坏值会从这条缝里穿过去。
 */
typedef struct XnMultiAxisOpts {
    int32_t              structSize; ///< 必须为 `sizeof(XnMultiAxisOpts)`；版本化打头
    int32_t              probeStride;///< 采样预判的刀位间隔（个；级别 2 用）
    int32_t              pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnAxis               fixedAxis;  ///< FIXED 策略的固定刀轴向量（工件坐标系）
    double               coneAngle;  ///< 偏摆策略的锥角 γ（deg）
    double               leadAngle;  ///< 前后角 λ（deg；法向绕切向的倾角）
    double               maxAxisTurn;///< 相邻刀位刀轴夹角的硬上限（deg）
    double               blendWeight;///< 混合模式中副策略的权重（0..1）
    XnMultiAxisStrategy strategy;   ///< 主刀轴策略
    XnMultiAxisStrategy secondary;  ///< 混合模式的副策略（仅 BLEND 生效）
    XnMultiAxisProbe     probe;      ///< 限位预判级别
    int32_t              pad1;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
} XnMultiAxisOpts;

/**
 * @brief 写入五轴综合加工的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @retval 无（`void` 返回：本入口无失败分支，故不产生状态码）。
 * @note **本入口不会失败**：它只做字段写入，无可失败分支。`opts` 为空指针
 *       属调用方错误（行为未定义），调用方须自行保证。
 * @note 默认刀轴策略取**法向**、前后角取 15°（07 篇 §11.1 的工程默认）、
 *       刀轴转角上限取 1.5°/Move（07 篇 §11.2 的 morph 单步默认），限位预判
 *       取**级别 1 静态包络**（零成本）。**这些是工程默认值**，不是算法正确性
 *       的依据。
 */
void XnMultiAxis_DefaultOpts(XnMultiAxisOpts* opts);

/**
 * @brief 查询五轴综合加工的参数描述表。[STABLE]
 * @param[out] params 接收参数描述数组指针（**借用视图**，指向静态常量表）。
 * @param[out] n      接收参数个数（表项数；表以 `name == NULL` 结尾）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `params` 或 `n` 为空指针。
 * @note 表项与 `XnMultiAxisOpts` 的字段**一一对应**，`offset` 取 `offsetof`；
 *       `structSize` 本身**不**出现在表中——它是版本协商字段，不是工艺参数。
 * @note **参数键一律带 `ma_` 前缀**：参数键会出现在模板、存档与批处理变量
 *       的同一作用域里，不加前缀会让两个策略族的同名键互相遮蔽。
 * @note 键名是 ASCII 稳定键，一经发布不得改名——改名等于让已存档的工艺
 *       模板静默丢参数。
 */
XnStatus XnMultiAxis_AskParams(const XnParamDesc** params, int32_t* n);

/* ═══════════════════════════════════════════════════════════════════════════
 * 级别 2 采样探测（07 篇 §11.3；回调原型见《07 篇》§17 D-08）
 *
 * ★ **注入点不在族 opts 里**：族 opts 带**精确 `structSize` 校验** ⇒ 往里追加
 *   字段 ≡ **破坏性变更**（台账 23 篇 ③ 的标准处置是"新结构体 + 新入口"）
 *   ⇒ 本段是**独立的新结构体 + 独立的新入口**，**既有 `XnMultiAxisOpts`
 *   一字未改**。
 * ★ **两条路径各司其职**：族 opts 的 `probe = SAMPLE` 仍被**显式拒绝**（opts
 *   结构体**装不下回调**；**不静默降级为级别 1**）；级别 2 的能力由本段的
 *   **独立入口**承载 ⇒ 宿主可在**求解过程中**随时提供探测信息。
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief 级别 2 采样探测回调（宿主注入的可达性探测）。[EVOLVING]
 * @param[in] user 宿主上下文（引擎**原样回传**，不解释、不持有、不释放）。
 * @param[in] tip  该采样刀位的刀尖位置（工件坐标系，mm）。
 * @param[in] axis 该采样刀位的刀轴（工件坐标系，单位向量）。
 * @return 探测结论：`XN_OK` = **通过**（该刀位可达）；**任何非 `XN_OK` 的码**
 *         = **未通过**（不可达 / 超限 / 求解失败）。
 * @note **原型逐字取自《07 篇》§17 D-08**（原文：`typedef XnStatus (*XnReachProbe)(void* user,`
 *       `const XnVec3* tip, const XnAxis* axis);`）——台账 23 篇 ③ 已采纳该原型，
 *       本 typedef 与之**逐字一致**。
 * @note **调用方向是「引擎 → 宿主」** ⇒ **宿主写出的数据对引擎是入方向**
 *       ⇒ 宿主**可能**传入非有限值 ⇒ 引擎侧必须**逐字段**做有限性守卫
 *       （非有限 ⇒ `XN_BAD_PARAM`，**不夹取、不换缺省**）。
 * @note **`tip` / `axis` 是借用视图**：指向宿主提供的刀位数组元素（引擎不复制、
 *       不持有、不延长其寿命）；回调返回后引擎**还要复查**这两个分量
 *       （宿主**可能**在回调里写坏它们）。
 */
typedef XnStatus (*XnReachProbe)(void* user, const XnVec3* tip, const XnAxis* axis);

/**
 * 级别 2 采样探测的**单个刀位**（宿主提供的待探测点）[EVOLVING]
 *
 * @note **本结构体是宿主写出的数据** ⇒ 对引擎是**入方向** ⇒ 引擎读到的每个
 *       浮点分量都必须**逐字段**过有限性守卫（NaN / ±Inf ⇒ `XN_BAD_PARAM`）。
 */
typedef struct XnMultiAxisProbeSample {
    XnVec3 tip;   ///< 刀尖位置（工件坐标系，mm）
    XnAxis axis;  ///< 刀轴（工件坐标系，单位向量）
} XnMultiAxisProbeSample;

/**
 * 级别 2 采样探测请求（宿主填写；版本化）[EVOLVING]
 *
 * @note **与 `XnMultiAxisOpts` 是两件事**：族 opts 带精确 `structSize` 校验 ⇒
 *       追加字段 ≡ **破坏性变更** ⇒ 探测回调的注入点**不在族 opts 里**。
 * @note **`structSize` 是布局自证**：必须等于 `sizeof(XnMultiAxisProbeRequest)`，
 *       不等即 `XN_BAD_PARAM`（**不静默按旧布局解释**）。
 */
typedef struct XnMultiAxisProbeRequest {
    int32_t                       structSize; ///< 必须为 `sizeof(XnMultiAxisProbeRequest)`
    int32_t                       stride;     ///< 采样间隔（刀位数；>= 1）
    int32_t                       nSamples;   ///< 刀位总数（>= 0）
    int32_t                       pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnReachProbe                  probe;      ///< 探测回调（**可为空** ⇒ 不探测）
    void*                         user;       ///< 宿主上下文（原样回传给 `probe`）
    const XnMultiAxisProbeSample* samples;    ///< 刀位数组（`nSamples` 个；宿主持有）
} XnMultiAxisProbeRequest;

/**
 * 级别 2 采样探测结果（引擎回填；版本化）[EVOLVING]
 *
 * @note **`structSize` 由调用方预置**（等于 `sizeof(XnMultiAxisProbeResult)`）
 *       并由引擎校验；其余字段**由引擎在成功时回填**。
 * @note **失败期本结构体逐字节未改写**（《17 篇》§3.1.3「写入型出参」）⇒ 调用方
 *       **判码在前、读字段在后**。
 */
typedef struct XnMultiAxisProbeResult {
    int32_t  structSize;     ///< 必须为 `sizeof(XnMultiAxisProbeResult)`（调用方预置）
    int32_t  nProbed;        ///< 实际发起的探测次数（含未通过的那一次）
    int32_t  firstBadIndex;  ///< 首个探测未通过的刀位索引（-1 = 全部通过）
    XnStatus firstBadStatus; ///< 该刀位上回调返回的码（`firstBadIndex >= 0` 时有效）
} XnMultiAxisProbeResult;

/**
 * @brief 级别 2 采样探测（按采样间隔逐点问宿主"该刀位可达否"）。[EVOLVING]
 * @param[in]  req 探测请求（宿主填写；`structSize` 须自证）。
 * @param[out] out 接收探测结果（`structSize` **由调用方预置**）。
 * @return XnStatus 成功返回 `XN_OK`（**含"探测到未通过刀位"的情形**——探测结论
 *         由出参给出，**不在返回码里**，同《07 篇》§11.3 级别 3 的口径）。
 * @retval XN_BAD_PARAM 参数非法：空指针 / `structSize` 不符 / 采样间隔非法 /
 *         刀位数非法 / **被探测刀位的浮点分量非有限**（NaN / ±Inf）。
 *         **失败时 `*out` 逐字节未改写**。
 * @note **探测点的取法**：被探测的刀位索引为 `k * stride`（`k = 0, 1, 2, …`，只要
 *       `k * stride < nSamples`）⇒ 首个刀位（索引 0）**必被探测**；探测次数
 *       = `ceil(nSamples / stride)`（`nSamples == 0` 时为 0）；**按索引升序**。
 * @note **探测在首个未通过处停止**（《07 篇》§11.3「记录首个超限刀位索引」）⇒
 *       `nProbed` 是**实际发起**的探测次数（不是"本应探测"的次数）。
 * @note **回调可为空**（`req->probe == nullptr`）⇒ **不探测**：`nProbed = 0`、
 *       `firstBadIndex = -1`、`firstBadStatus = XN_OK`；且引擎**不读**刀位数组
 *       ⇒ 刀位里的非有限值**不判**（不读 ⇒ 不判，D-94）。
 * @note **非有限守卫**：宿主写出的数据对引擎是**入方向** ⇒ 引擎对**每个被探测
 *       刀位**的 6 个浮点分量**逐字段**判有限性（NaN / ±Inf ⇒ `XN_BAD_PARAM`），
 *       **不夹取、不换缺省、不用 0 顶替**；守卫**先于任何出参写入** ⇒ 失败期
 *       出参逐字节未改写。**回调返回后再查一遍**（回调**可能**写坏它拿到的刀位）。
 * @note **本入口是探测服务，不是策略判决**：它**报告**探测结论；是否因探测结果
 *       否决刀路，由**调用方**（策略层）决定。
 */
XnStatus XnMultiAxis_ProbeSample(const XnMultiAxisProbeRequest* req,
                                  XnMultiAxisProbeResult* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_STRATEGY_MULTIAXIS_H */
