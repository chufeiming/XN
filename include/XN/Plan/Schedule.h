/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Schedule.h
 *  模块:   plan（L11 工艺规划） / schedule（排程与工时）
 *  职责:   换刀路径与换刀时机、工时汇总、刀具寿命估算
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **L11 属 Component，不进 `xn_core`**（21 篇 §3.2）：排程与工时是工艺
 *      语义（何时换刀、一批活干多久），随车间与行业演化极快。
 *
 *      **本层是"算"不是"排"**：它给出换刀次数、刀库行程、工时合计与刀具
 *      寿命消耗，但**不决定**工序顺序、也不决定"跑哪一批"（12 篇 §7）。
 *      换刀优化尤其如此——12 篇 §3.1 明写"规则 + 人工微调是工业界实际做法"，
 *      故本层**只报告当前顺序的代价并给出下界**，由工艺人员决定是否重排。
 *
 *      **换刀路径是确定性的，不是"最优解"**：ATC 的最短换刀路径按
 *      **最近邻 + 平局取小刀位号**求解，固定刀具序列下的路径因此可复现
 *      （P6）。不做 TSP 精确解：换刀顺序由工艺顺序决定，刀库排布是次要
 *      问题，而精确解的代价与不透明性换不来工艺认可。
 *
 *      **工时数据经记录传入，不经头文件耦合**：工时由 L9 仿真（或宿主自算）
 *      填入 `XnTimeRecord` 后传入。本层**不 include** L9 的头——一是 L9 的
 *      头由另一组并行编写，契约冻结期内经**数据记录**耦合比经**头文件**
 *      耦合更稳；二是工艺规划作为 Component，其依赖面应停在工艺语义与
 *      实体层，工时数据由调用方中介传入。
 *
 *      **工时链的构成**（10 篇 §6）：切削时间 + 换刀时间 + 快移时间 +
 *      定位稳定时间。**恒线速段须按实际 rpm 反算进给**——名义进给算出的
 *      工时会低估封顶段（`rpmMax` 封顶后实际进给下降）。该修正发生在 L9，
 *      本层只汇总，不重算。
 *
 *      **刀具寿命是排程的输入，不是事后统计**（`Tool.h` 说明段）：磨损改变
 *      有效刃口半径，进而影响残料与表面质量；多工序排程必须知道"何时换刀"。
 *      寿命消耗按 MRR、切削速度与材料系数估算（10 篇 §6），超过 1 即过载
 *      （与 `XN_TOOL_OVERLOAD` 联动）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、tool/tool、machine/machine
 *  导出:   XnTimeRecord、XnAtcLayout、XnChangeCost、XnToolChangePlan、
 *          XnTimeSummary、XnLifeModel、XnToolLife、XnSchedule_PlanToolChange /
 *          _SumTime / _ToolLife / _CheckTools
 *  不变量: 换刀路径**确定性**（同输入必得同输出，平局取小刀位号）；
 *          换刀次数**不小于**不同刀具数（当前顺序与下界之差即"浪费"）；
 *          工时合计 = 切削 + 换刀 + 快移 + 定位稳定；寿命消耗 > 1 判过载
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W62：补 3 个入口的"**结构体入参的浮点字段非有限 ⇒
 *                     `XN_BAD_PARAM`**" `@retval`（**纯注释，零 ABI**，D-94 第三
 *                     类浮点入参；守卫范围按各入口实际读取的字段划分）
 *      2026-10-19  rev1  初版（阶段一：L11 工艺规划契约冻结；工艺规划组）
 *============================================================================*/
#ifndef XN_PLAN_SCHEDULE_H
#define XN_PLAN_SCHEDULE_H

#include <stdint.h>

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 单工序的工时与负荷记录（由 L9 仿真或宿主填好后传入）[EVOLVING]
 *
 *  @note **本记录是本层与 L9 的唯一耦合点**：L9 填 `XnTimeRecord`，本层
 *        汇总与折算。字段取值口径见 10 篇 §6 的工时链。
 */
typedef struct XnTimeRecord {
    int32_t structSize;    ///< 必须为 `sizeof(XnTimeRecord)`；版本化打头
    double  cutTimeSec;    ///< 切削时间（s）
    double  rapidTimeSec;  ///< 快移时间（s）
    double  changeTimeSec; ///< 换刀时间（s）
    double  settleTimeSec; ///< 定位稳定时间（s）
    double  mrr;           ///< 材料去除率（mm³/s；寿命估算用）
    double  toolLifePct;   ///< L9 已给出的寿命消耗比例（0..1；<= 0 表示未估算）
} XnTimeRecord;

/// 刀位表（刀位号 → 刀具号）[EVOLVING]
typedef struct XnAtcLayout {
    int32_t        structSize; ///< 必须为 `sizeof(XnAtcLayout)`；版本化打头
    int32_t        nStations;  ///< 刀位数（与 `XnAtc.capacity` 一致）
    const int32_t* toolAt;     ///< 刀位 → 刀具号（借用视图；-1 = 空位）
} XnAtcLayout;

/// 换刀成本模型 [EVOLVING]
typedef struct XnChangeCost {
    int32_t structSize;  ///< 必须为 `sizeof(XnChangeCost)`；版本化打头
    double  timeSec;     ///< 单次换刀时间（s；不含刀库行程时间）
    double  moveSecPerMm;///< 刀库行程时间（s/mm）
    double  pitchMm;     ///< 相邻刀位的物理间距（mm；行程 = 刀位差 × 本值）
} XnChangeCost;

/**
 * 换刀计划（ATC 换刀路径与代价）[EVOLVING]
 *
 *  @note **`minChanges` 是下界，不是承诺**：它等于刀具序列中**不同刀具的
 *        数量**——即"若允许重排工序顺序，换刀次数最少也要这么多"。当前
 *        顺序的 `nChanges` 与它的差额即"排序浪费的换刀"。**是否重排由
 *        工艺人员决定**（12 篇 §3.1：规则 + 人工微调）。
 */
typedef struct XnToolChangePlan {
    int32_t        structSize;   ///< 必须为 `sizeof(XnToolChangePlan)`；版本化打头
    int32_t        nChanges;     ///< 换刀次数
    int32_t        minChanges;   ///< 换刀次数下界（不同刀具数）
    int32_t        nAtcMoves;    ///< ATC 空行程次数（含回库 / 取刀两段）
    int32_t        nStations;    ///< 路径中的刀位序列长度
    double         travelMm;     ///< 累计换刀行程（mm）
    double         changeTimeSec;///< 累计换刀时间（s）
    const int32_t* stations;     ///< 换刀路径（刀位号序列；借用视图，随 Arena）
} XnToolChangePlan;

/// 工时汇总 [EVOLVING]
typedef struct XnTimeSummary {
    int32_t structSize;    ///< 必须为 `sizeof(XnTimeSummary)`；版本化打头
    int32_t nOps;          ///< 计入的工序数
    double  cutTimeSec;    ///< 切削时间合计（s）
    double  rapidTimeSec;  ///< 快移时间合计（s）
    double  changeTimeSec; ///< 换刀时间合计（s）
    double  settleTimeSec; ///< 定位稳定时间合计（s）
    double  totalTimeSec;  ///< 总工时合计（s）
} XnTimeSummary;

/// 刀具寿命估算模型（材料与工况修正）[EVOLVING]
typedef struct XnLifeModel {
    int32_t structSize;  ///< 必须为 `sizeof(XnLifeModel)`；版本化打头
    double  baseLifeSec; ///< 基准寿命（s；在参考负荷下的额定寿命）
    double  refMrr;      ///< 参考材料去除率（mm³/s；负荷折算的基准）
    double  matFactor;   ///< 材料系数（> 0；1.0 = 基准材料；越大越耐用）
} XnLifeModel;

/// 刀具寿命与换刀时机 [EVOLVING]
typedef struct XnToolLife {
    int32_t       structSize;   ///< 必须为 `sizeof(XnToolLife)`；版本化打头
    double        consumedPct;  ///< 本次消耗的寿命比例（0..1）
    double        remainingPct; ///< 消耗后的剩余寿命比例（0..1）
    int32_t       changeDue;    ///< 非 0 = 应在此处换刀
    XnToolKind    toolKind;     ///< 刀具用途分类（借用自 `XnTool`）
    const char*   reason;       ///< 换刀理由（借用视图；可空）
} XnToolLife;

/**
 * @brief 规划一次换刀路径并累计换刀代价。[STABLE]
 * @param[in]  toolSeq 刀具号序列（按工序顺序；长度 `n`）。
 * @param[in]  n       序列长度（>= 0）。
 * @param[in]  atc     刀库模型（提供初始刀位与刀位数）。
 * @param[in]  layout  刀位表（刀位 → 刀具号）。
 * @param[in]  cost    换刀成本模型。
 * @param[in]  arena   Arena（路径数组在其中分配；由调用方持有并释放）。
 * @param[out] out     接收换刀计划（**借用视图**，随 Arena 生命周期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或参数非法。
 * @retval XN_BAD_PARAM `cost` 的**任一浮点字段非有限**（NaN/±Inf）：`timeSec` /
 *         `moveSecPerMm` / `pitchMm`（本入口读**全部三个**）。
 * @retval XN_MACH_NO_TOOL 序列中的某把刀**不在刀库里**（机床段码：语义是
 *         "机床的刀库没有这把刀"，不是工艺层的问题）。
 * @note **求解规则是确定性的**：从 `atc.initSta` 出发，按刀具序列逐把取刀，
 *       行程按**最近邻**、平局**取刀位号较小者**。同一输入必得同一输出
 *       （P6）——排程结果要能写回存档并复现。
 * @note **不重排工序顺序**：本入口只算代价，不改顺序。顺序是工艺决策
 *       （12 篇 §3.1、§7）。
 */
XnStatus XnSchedule_PlanToolChange(const int32_t* toolSeq, int32_t n,
                                   const XnAtc* atc, const XnAtcLayout* layout,
                                   const XnChangeCost* cost, XnArena* arena,
                                   XnToolChangePlan** out);

/**
 * @brief 汇总一批工序的工时。[STABLE]
 * @param[in]  recs 工时记录数组（长度 `n`）。
 * @param[in]  n    记录条数（>= 0）。
 * @param[out] out  接收工时汇总（`out->structSize` 必须为 `sizeof(XnTimeSummary)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或 `structSize` 不符。
 * @retval XN_BAD_PARAM `recs` 的**被本入口读取的浮点字段非有限**（NaN/±Inf）：
 *         `cutTimeSec` / `rapidTimeSec` / `changeTimeSec` / `settleTimeSec`
 *         （工时链四段）。`mrr` / `toolLifePct` 属负荷域，本入口**不读**。
 * @note **总工时 = 切削 + 换刀 + 快移 + 定位稳定**（10 篇 §6）。空切时间
 *       计入快移，**不计入材料去除**——二者分开报（10 篇 §6 的材料利用率
 *       一节：空切不浪费材料但浪费工时）。
 */
XnStatus XnSchedule_SumTime(const XnTimeRecord* recs, int32_t n, XnTimeSummary* out);

/**
 * @brief 估算刀具寿命消耗并判定换刀时机。[STABLE]
 * @param[in]  tool      刀具属性（提供类型与额定）。
 * @param[in]  rec       本工序的工时与负荷记录。
 * @param[in]  model     寿命估算模型。
 * @param[in]  remainPct 换刀前的剩余寿命比例（0..1）。
 * @param[out] out       接收寿命与换刀时机（`out->structSize` 必须为
 *                       `sizeof(XnToolLife)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或 `structSize` 不符。
 * @retval XN_BAD_PARAM `rec` 的**被本入口读取的浮点字段非有限**（NaN/±Inf）：
 *         `mrr` / `toolLifePct` / `cutTimeSec`（寿命折算域）。`rapidTimeSec` /
 *         `changeTimeSec` / `settleTimeSec` 本入口**不读**。
 * @retval XN_BAD_PARAM `model` 的**被本入口读取的浮点字段非有限**（NaN/±Inf）：
 *         `baseLifeSec` / `refMrr`（`matFactor` 的非有限由既有守卫拒绝）。
 * @retval XN_BAD_PARAM `remainPct` 非有限（NaN/±Inf）。
 * @retval XN_TOOL_OVERLOAD 消耗超过剩余寿命（**MILD 级**：已成功执行并
 *         报告告警，不是失败）。
 * @note **`tool` 只被读一个非浮点字段**（`tool->kind`）⇒ `XnTool` 的 14 个
 *       `double` 本入口**一个都不读** ⇒ 其非有限值**不**被本入口拒绝。
 * @note **优先采信 L9 已给出的消耗**：`rec->toolLifePct > 0` 时直接采用
 *       （仿真已按实际工况算过）；否则按 `mrr / refMrr` 的负荷比与
 *       `matFactor` 折算（10 篇 §6）。
 * @note **`changeDue` 才是"换刀时机"的答案**：剩余寿命归零、或本次消耗
 *       超过剩余寿命时置位。**不替人决定**是否换刀——换刀时机属工艺决策
 *       （21 篇 §3.3 明列"换刀时机"为 App 层职责）。
 */
XnStatus XnSchedule_ToolLife(const XnTool* tool, const XnTimeRecord* rec,
                             const XnLifeModel* model, double remainPct,
                             XnToolLife* out);

/**
 * @brief 校核刀具序列所需的刀具是否都在刀库里。[STABLE]
 * @param[in] toolSeq 刀具号序列（长度 `n`）。
 * @param[in] n       序列长度（>= 0）。
 * @param[in] layout  刀位表（刀位 → 刀具号）。
 * @return XnStatus 全部在库返回 `XN_OK`；否则返回 `XN_MACH_NO_TOOL`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_MACH_NO_TOOL 某把刀不在刀库中。
 * @note 这是 `Workflow.h` 的 `XN_WFC_TOOL`（刀具冲突）约束的**数据来源**：
 *       刀库占用冲突与换刀次数统计都建立在"这把刀在不在库里"之上。
 */
XnStatus XnSchedule_CheckTools(const int32_t* toolSeq, int32_t n,
                               const XnAtcLayout* layout);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_PLAN_SCHEDULE_H */
