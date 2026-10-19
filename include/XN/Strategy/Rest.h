/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Rest.h
 *  模块:   strategy（L6 刀路策略） / rest（清根策略族）
 *  职责:   清根的族契约：前刀直径、残料厚度窗口、多刀接力与残料来源可信度
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **清根是残料模型"一等实体"这个裁定的直接兑现者**（06 篇 §4.1）。它的
 *      本质是"按前一刀的结果定位残余"——没有跨工序累积的残料，清根这个策略
 *      根本不存在。故本族的输入**不是几何，而是残料**；本族也**不重算**"前刀
 *      到过哪里"，那由残料模型的"已加工面标记"承载（06 篇 §4.5）。
 *
 *      **残料来源：预测更新 vs 仿真权威更新——本族的可靠性差异是结构性的**。
 *      `Setup.h` 的更新纪律是：仿真（L9）是唯一的权威更新源；刀路生成阶段可
 *      以基于"预测"更新（`XnStockModel.predicted = 1`），但未仿真的残料不可
 *      作为清根的唯一依据。两种残料的差别不在精度高低，而在**能力缺失**：
 *        · 预测路径只做"刀具扫掠体 ∩ 毛坯"的布尔差集，**不区分"材料被切掉了"
 *          与"材料本来就薄"**——薄壁件上，预测残料会把从未加工过的薄处也
 *          标成待清；
 *        · 预测模型**没有"已加工面标记"**（06 篇 §4.5：该标记不能从"厚度 <
 *          毛坯厚度"推出，需额外 1 bit/列），故基于预测残料的清根**会去动
 *          没有资格动的面**；
 *        · 预测残料的体积只反映扫掠体差集，与真实去除量有系统偏差，
 *          `relayVolEps` 一类体积判据在预测残料上不可信。
 *      ⇒ 故本族提供 `trust` 参数把这条纪律变成**可执行的闸门**：默认要求
 *      仿真权威残料（`predicted != 0` 即拒绝生成），仅在预览/试算场景显式
 *      选择 `XN_REST_TRUST_PREDICTED`，且此时结果**必须标注为未经仿真验证**
 *      （残料按预测更新，`predicted = 1`），**不得**用作最终验收依据。
 *
 *      **多刀接力各自独立成工序，不在一条 IR 内换刀**（07 篇 §9.3）。换刀需要
 *      停主轴、回安全位、`M19` 定向，是**工序级**语义；塞进 Move 流会让 L10
 *      的状态机承担工序编排（00 篇 §3.1 对 L11 的边界）。故本族**只生成当前
 *      一把刀**的那一条；`relayRatio` / `relayVolEps` / `relayMax` 是**交给
 *      L11 编排的接力参数**，由 Plan 层逐把改写 `restDia` 后再次调用本族。
 *
 *      **L4 的不可达报告不能直接否决清根**：几何准备层判定的不可达是针对
 *      **当前工序那把刀**的（内圆角半径小于该刀的有效半径 ⇒ 该刀进不去）。
 *      清根用的是**更小的刀**，那些被判不可达的内圆角**正是清根的目标区域**。
 *      判据必须按 `restDia` 重算，否则会把本族最该做的工作全部判死。
 *
 *      **跨族量一律不重复定义**（本族不定义的项及其宿主）：
 *      留量 → `XnOperation.stockAllow`（L5，07 篇 §2 的 `allow` 即此项）；
 *      离散公差 → `XnGeomSet.tolEff`（L4）；刀具几何 → `XnTool`（L2）；
 *      面语义分组 → `XnFaceGroup`（L4）。**`restDia` 属本族**：清根刀直径
 *      只有在"上一把刀没清到角区"这个语义下才有意义，且它与工序刀具直径的
 *      **一致性**是本族的自洽性判据。
 *
 *      **失败语义（四类码，性质分两档）**：
 *      ① `XN_STRAT_EMPTY_REGION`（**可失败**）：角区内无满足残料厚度窗口的
 *         区域——无料可清，**不产出刀路**。
 *      ② `XN_STRAT_UNREACHABLE`（**性质由 `unreach` 决定**）：角区最小内切圆
 *         半径小于清根刀半径。`XN_REST_UNREACH_SKIP` ⇒ 局部降级（跳过该角区
 *         继续处理其余角区，**刀路仍产出**，但被跳过的角区必须进诊断，且
 *         **不得**声称"已清干净"）；`XN_REST_UNREACH_FAIL` ⇒ 整体**不产出
 *         刀路**。
 *      ③ `XN_STRAT_TOL_NOT_MET`（**可失败**）：残料厚度窗口下界小于残料
 *         模型的层厚（残料模型分辨不出该厚度的残留）——**不产出刀路**。
 *      ④ `XN_STRAT_GOUGE_PREDICT`（**MILD，带告警，可继续**）：自检预判清根
 *         轨迹切入已加工面——**刀路仍然产出并写入出参**。
 *      另有两类**非策略段**失败：残料来源不满足 `trust` 要求或残料模型缺失
 *      ⇒ `XN_STRAT_FAULT`。
 *
 *      **rev2（2026-10-13，负责人裁定 D-16）——残料查询契约缺口已关闭**：
 *      `XN/Setup/StockQuery.h` 已冻结 06 篇 §4.5 的七个查询
 *      （`TopZ`/`Thickness`/`Machined`+`FaceMachined`/`Probe.minPocketR`/
 *      `LayerContour`/`WallDist`/`Boundary`），外加角区提取与刀具可达性重算。
 *      ⇒ 本族**不再因"契约未冻结"而缺桩**；但**实现尚未落地**，
 *      生成路径仍返回 `XN_NOT_IMPLEMENTED`（MILD，**诚实桩**）。
 *      **诚实桩 ≠ 契约缺口**：桩表示"实现未写"，契约缺口表示"没法定"。
 *      两者混为一谈会让后来者以为"只要实现了就行"——实际还差一整层实现。
 *
 *      **已加工面标记是本族的过切防线**（`StockQuery.h` 的 `XnMachinedState` 三态）：
 *      预测来源的残料**没有**该标记（`XN_MACHINED_NA`）⇒ 本族必须**拒绝**
 *      在其上清根，而不是把 NA 当成"未加工"去全盘清、或当成"已加工"去过切。
 *      资格判据 = `machined == YES` ∧ 厚度落在窗口内，**两者缺一即过切**。
 *------------------------------------------------------------------------------
 *  依赖:   tool/tool、geomprep/geomset、motion/toolpath、setup/setup、
 *           strategy/strategy（仅允许向下依赖）
 *  导出:   XnRestStockTrust、XnRestUnreach、XnRestOpts、XnRest_DefaultOpts、
 *           XnRest_AskParams
 *  不变量: 选项结构体首字段为 `structSize` 且等于 `sizeof(XnRestOpts)`；
 *          参数描述表的每一项 `offset` 落在本结构体内且与字段一一对应；
 *          产出 Move 仅限 `XN_MOVE_RAPID`、`XN_MOVE_FEED`、`XN_MOVE_LEAD_IN`、
 *          `XN_MOVE_LEAD_OUT`（07 篇 §2 硬约束）
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W63：补**非有限浮点入参的拒绝契约**（纯注释，零 ABI；
 *                    D-94 第三类浮点入参）。
 *      2026-10-19  rev1  初版（阶段一：L6 策略契约冻结；策略组 B）
 *============================================================================*/
#ifndef XN_STRATEGY_REST_H
#define XN_STRATEGY_REST_H

#include <stdint.h>

#include "XN/Tool/Tool.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Strategy.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 本族的策略键（注册表用；ASCII，<= 48）[STABLE]
#define XN_STRAT_KEY_REST "rest_corner"

/// 本族的策略族归属（清根族）[STABLE]
#define XN_STRAT_FAMILY_REST XN_FAM_REST

/// 残料来源的可信度要求（预测更新还是仿真权威更新）[EVOLVING]
typedef enum XnRestStockTrust {
    XN_REST_TRUST_NONE      = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_REST_TRUST_SIMULATED = 1,  ///< 要求仿真权威残料：残料为预测更新时拒绝生成
    XN_REST_TRUST_PREDICTED = 2   ///< 接受预测残料：结果须标注为未经仿真验证
} XnRestStockTrust;

/// 角区不可达时的处置（清根最常见的局部失败）[EVOLVING]
typedef enum XnRestUnreach {
    XN_REST_UNREACH_NONE = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_REST_UNREACH_SKIP  = 1,  ///< 跳过该角区并记诊断，继续处理其余角区
    XN_REST_UNREACH_FAIL  = 2   ///< 整体失败：任一角区不可达即不产出刀路
} XnRestUnreach;

/**
 * 清根加工选项（版本化）[EVOLVING]
 *
 *  @note **字段顺序按"实数在前、枚举在后"排布**，且新增字段只能追加到末尾：
 *        参数描述表的 `offset` 是存档与模板的绑定点，插入字段会让已存档的
 *        工艺文件整体错位（07 篇 §14.1）。
 *  @note **本族不承载留量、离散公差与刀具几何**：分别由
 *        `XnOperation.stockAllow`、`XnGeomSet.tolEff`、`XnTool` 承担。
 *  @note **`restDia` 属本族且必须与工序刀具一致**：当它大于 0 时，须等于
 *        `XnOperation.tool` 所指刀具的直径，否则返回 `XN_BAD_PARAM`——
 *        **不一致即失败，不静默取其一**：两个真值源会让"清根刀到底是哪把"
 *        取决于实现读的是哪个字段，而这在机床上是崩刀与报废的差别。
 *        取 0 表示"以工序刀具直径为准"（不校验）。
 *  @note **残料厚度窗口必须覆盖前刀留下的余量**：`resMinThk` 不得大于
 *        `XnOperation.stockAllow`（否则该留的量没清掉），`resMaxThk` 不得小于
 *        它（否则越权清掉别的工序该留的量）。
 *  @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：本结构的 6 个
 *        double（`restDia` / `resMinThk` / `resMaxThk` / `restClear` /
 *        `relayRatio` / `relayVolEps`）与通用参数 `XnStratCommon` 的 3 个
 *        double（`chordTol` / `stepover` / `safeZ`）任一为 NaN / ±Inf ⇒ 消费方
 *        （`XnStrategy_Run` 与**本族族入口**）返回 `XN_BAD_PARAM`，**失败时出参
 *        逐字节未改写**。理由：NaN 与任何值比较**恒为 false** ⇒ 穿过所有
 *        `> tol` 类判据 ⇒ **判据静默失效**（残料厚度窗口判据失效 ⇒ 残留超差；
 *        离散步长判据失效 ⇒ 刀轨点分布不受控；`safeZ` 非有限 ⇒ 抬刀判据失效
 *        ⇒ 抬不过腔口 ⇒ 快移穿工件）。**不夹值、不换缺省**。`safeZ` 的**负值
 *        合法**（负值 = 取毛坯顶面）⇒ 只拒**非有限**，不拒负值。
 */
typedef struct XnRestOpts {
    int32_t          structSize; ///< 必须为 `sizeof(XnRestOpts)`；版本化打头
    int32_t          relayMax;   ///< 多刀接力的把数上限（> 0）
    int32_t          pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double           restDia;    ///< 清根刀直径（mm；<= 0 = 以工序刀具直径为准）
    double           resMinThk;  ///< 值得清除的残料厚度下限 tMin（mm）
    double           resMaxThk;  ///< 单把清根刀可清除的残料厚度上限 tMax（mm）
    double           restClear;  ///< 刀身与已加工面的让刀间隙（mm）
    double           relayRatio; ///< 接力刀的半径递减比 λ（0.5..0.7）
    double           relayVolEps;///< 接力终止的相对残料体积阈值（无量纲）
    XnRestStockTrust trust;      ///< 残料来源的可信度要求
    XnRestUnreach    unreach;    ///< 角区不可达时的处置
} XnRestOpts;

/**
 * @brief 写入清根加工的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @retval 无（`void` 返回：本入口无失败分支，故不产生状态码）。
 * @note **本入口不会失败**：它只做字段写入，无可失败分支。`opts` 为空指针
 *       属调用方错误（行为未定义），调用方须自行保证。
 * @note 默认残料来源取**仿真权威**（`XN_REST_TRUST_SIMULATED`）——这是对
 *       `Setup.h` 更新纪律的保守落点：宁可拒绝生成，也不拿未验证的残料去清角。
 *       不可达处置取**跳过**（`XN_REST_UNREACH_SKIP`）：清根的常见结局就是
 *       "大角区清干净、极小角区够不着"，整体失败会让本族在多数零件上不可用。
 */
void XnRest_DefaultOpts(XnRestOpts* opts);

/**
 * @brief 查询清根加工的参数描述表。[STABLE]
 * @param[out] params 接收参数描述数组指针（**借用视图**，指向静态常量表）。
 * @param[out] n      接收参数个数（表项数；表以 `name == NULL` 结尾）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `params` 或 `n` 为空指针。
 * @note 表项与 `XnRestOpts` 的字段**一一对应**，`offset` 取 `offsetof`；
 *       `structSize` 本身**不**出现在表中——它是版本协商字段，不是工艺参数。
 * @note **参数键一律带 `rs_` 前缀**：参数键会出现在模板、存档与批处理变量
 *       的同一作用域里，不加前缀会让两个策略族的同名键互相遮蔽。
 * @note 键名是 ASCII 稳定键，一经发布不得改名——改名等于让已存档的工艺
 *       模板静默丢参数。
 */
XnStatus XnRest_AskParams(const XnParamDesc** params, int32_t* n);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_STRATEGY_REST_H */
