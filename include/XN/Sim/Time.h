/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Time.h
 *  模块:   sim（L9 仿真与验证） / time（工时与节拍）
 *  职责:   切削 / 换刀 / 快移 / 定位稳定四段工时链的核算与恒线速进给反算
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **工时是报价与排程的输入，不是事后统计**（10 篇 §1）。故本层把工时拆成
 *      四段可核对的链：切削时间 + 换刀时间 + 快移时间 + 定位稳定时间。少算一段
 *      不会让程序跑错，但会让报价系统性偏低——而报价偏低的代价要到车间才结算。
 *
 *      **恒线速段的实际进给必须反算，不能用名义进给**（10 篇 §6）。这是本层
 *      最容易出事的一处：恒线速指令的名义进给是按**请求转速**算出来的，而请求
 *      转速可能被 `rpmMax`（刀具策略上限或机床主轴上限）封顶。封顶后机床实际
 *      跑的是更低的转速、更低的进给，若仍按名义进给算时间，**该段工时被系统性
 *      低估**——低估的幅度与封顶比例成正比，在小直径刀具深切铝件时可以到
 *      两三成。故本头把"实际进给"的反算做成**独立可测的纯函数**
 *      （`XnSimTime_EffectiveFeed`），并在分解里给出被封顶的 Move 计数
 *      （`nSpeedCapped`）——低估值必须可被看见，否则它只是悄悄发生。
 *
 *      **换刀时间必须含 ATC 换刀与主轴定向**（10 篇 §6）。漏掉定向时间会让
 *      五轴机（每次换刀都要 M19 定向）的工时明显偏低；而"定向"是否需要取决于
 *      `XnSpindle.orientable`，不是所有机床都有。
 *
 *      **空切与切削必须分开报**（10 篇 §6）。空切不浪费材料但**浪费工时**，
 *      两者混在一起会让"材料利用率"与"工时"两个指标互相掩盖：本层把空切时间
 *      单独列出，并在 `topAirCut` 里给出最严重空切的**定位记录**（Move 序号 +
 *      位置），以便使用者回头改刀路而不是只看到一个数字。
 *
 *      **空切的判据属于材料模块，本层只提供接缝**：是否切到材料要问体素场，
 *      而体素场由去除 / 材料模块拥有。故本头以回调
 *      （`XnSimAirCutProbe`）接入，**不**反向依赖材料模块——依赖方向只向下，
 *      且两个模块可以各自独立落地。
 *
 *      **空切判定的权威在材料模块，两个模块不得各判各的**（`Sim/Material.h`
 *      文件头同款纪律）：同一批 Move 是不是空切，本层与材料模块必须给同一
 *      个答案。两个数对不上时，使用者无法判断该信哪一份——那是**同一件事
 *      出现在两份报告里**的老毛病。故本头的回调**必须**由材料模块的判读结果
 *      喂给（`XnMaterial_AskAirRuns` / `XnMaterial_Account` 是其产物），
 *      本层**不得**自行猜测。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、tool/tool、machine/machine、
 *           motion/toolpath、sim/sim
 *  导出:   XnSimTimeSeg、XnSimTimeIssue、XnSimTimeBreakdown、XnSimTimeOpts、
 *           XnSimAirCutProbe、XnSimTime_EffectiveFeed、XnSimTime_Compute，以及
 *           内置空切记录条数上限宏 `XN_SIM_TIME_TOP_AIR_MAX`
 *  不变量: `totalTimeSec` == 切削（含空切）+ 换刀 + 定向 + 快移 + 定位稳定；
 *          `materialCutTimeSec` + `airCutTimeSec` == `cutTimeSec`；
 *          实际进给恒 > 0 当且仅当该 Move 参与切削
 *  线程:   ctx-confined（只读刀路；结果与串行逐位一致，见 P6）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L9 仿真契约冻结：门面 `Sim.h` 的内部拆分之三）
 *============================================================================*/
#ifndef XN_SIM_TIME_H
#define XN_SIM_TIME_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Sim/Sim.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 工时链分段 [STABLE]
typedef enum XnSimTimeSeg {
    XN_TIMESEG_NONE    = 0,  ///< 哨兵（无分段）
    XN_TIMESEG_CUT     = 1,  ///< 切削（切到材料）
    XN_TIMESEG_AIRCUT  = 2,  ///< 空切（不浪费材料，但浪费工时）
    XN_TIMESEG_RAPID   = 3,  ///< 快移
    XN_TIMESEG_TOOLCHG = 4,  ///< 换刀（ATC）
    XN_TIMESEG_ORIENT  = 5,  ///< 主轴定向（M19）
    XN_TIMESEG_SETTLE  = 6   ///< 定位稳定（伺服到位后等待振动衰减）
} XnSimTimeSeg;

/** 内置的"最严重空切"定位记录条数上限 [STABLE]
 *
 *  @note 空切 Move 可能多达百万条，全量落表既无必要也无意义（报告是给人看的
 *        决策依据，不是流水账）。本层只保留**最严重的前若干条**并给出计数，
 *        计数与条数一并可查，故不存在"只报了 3 条却让人以为只有 3 处"的
 *        假绿——这与 `XnSimOpts.capHits` 截断须置 `fault` 是同一条纪律。
 */
#define XN_SIM_TIME_TOP_AIR_MAX 16  ///< 最严重空切定位记录条数上限

/** 工时异常定位记录（**可定位到 Move**）[EVOLVING]
 *
 *  @note 本层只产出一种这类记录：**空切**。其余工时异常（工时超预算等）属
 *        上层排程语义，由 L11 Plan 消费本层的分解后自行判定。
 */
typedef struct XnSimTimeIssue {
    int32_t      structSize;  ///< 必须为 `sizeof(XnSimTimeIssue)`
    XnSimTimeSeg seg;         ///< 所属分段
    int32_t      moveIndex;   ///< Move 序号（**可审计性要求**）
    int32_t      pad0;        ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnVec3       pt;          ///< 位置（工件系，mm）
    double       magnitude;   ///< 量值（空切时为该段长度 mm）
} XnSimTimeIssue;

/** 工时分解 [EVOLVING]
 *
 *  @note `cutTimeSec` 含空切；`materialCutTimeSec` 是其中**真正切到材料**的
 *        部分。两者与 `airCutTimeSec` 的关系是
 *        `materialCutTimeSec + airCutTimeSec == cutTimeSec`——**分开报**的理由
 *        见文件头：空切不浪费材料但浪费工时，混报会让两个指标互相掩盖。
 */
typedef struct XnSimTimeBreakdown {
    int32_t        structSize;                         ///< 必须为 `sizeof(XnSimTimeBreakdown)`
    XnSimFault     fault;                              ///< 执行失败分类（`XnSimFault`；0 = 无失败）
    int32_t        nMoves;                             ///< 参与统计的 Move 数
    int32_t        nCutMoves;                          ///< 切削 Move 数（含 LEAD_IN / LEAD_OUT）
    int32_t        nRapidMoves;                        ///< 快移 Move 数
    int32_t        nDrillMoves;                        ///< 钻孔 Move 数
    int32_t        nToolChanges;                       ///< 换刀次数
    int32_t        nOrientEvents;                      ///< 主轴定向次数（= 可定向机床的换刀次数）
    int32_t        nSettleEvents;                      ///< 定位稳定事件数
    int32_t        nAirCutMoves;                       ///< 空切 Move 数
    int32_t        nSpeedCapped;                       ///< **因封顶而降速**的 Move 数（名义进给不可用）
    int32_t        nTopAirCut;                         ///< `topAirCut` 中的有效条数
    double         cutLength;                          ///< 切削总长（mm）
    double         rapidLength;                        ///< 快移总长（mm）
    double         cutTimeSec;                         ///< 切削时间（s；**含空切**）
    double         airCutTimeSec;                      ///< 空切时间（s）
    double         materialCutTimeSec;                 ///< 实际切削（切到材料）时间（s）
    double         rapidTimeSec;                       ///< 快移时间（s）
    double         toolChangeTimeSec;                  ///< 换刀时间（s）
    double         orientTimeSec;                      ///< 主轴定向时间（s）
    double         settleTimeSec;                      ///< 定位稳定时间（s）
    double         totalTimeSec;                       ///< 总工时（s）
    double         minActualFeed;                      ///< 最小实际进给（mm/min）
    double         avgActualFeed;                      ///< 平均实际进给（mm/min；按长度加权）
    XnSimTimeIssue topAirCut[XN_SIM_TIME_TOP_AIR_MAX]; ///< 最严重空切的定位记录
} XnSimTimeBreakdown;

/** 空切判别回调（**材料模块 → 工时模块的接缝**）[EVOLVING]
 *
 *  @param[in] ctx       调用方上下文（**由调用方持有**，本层不解释其生命周期）。
 *  @param[in] moveIndex 待判定的 Move 序号。
 *  @return 非 0 表示该 Move **未切到材料**（空切）；0 表示切到了材料或不可判。
 *  @note 回调对越界序号须返回 0（视为切削），且**不得抛出异常**
 *        （核心禁异常，见 01 篇 §1.3）。
 */
typedef int32_t (*XnSimAirCutProbe)(void* ctx, int32_t moveIndex);

/// 工时核算选项（版本化）[EVOLVING]
typedef struct XnSimTimeOpts {
    int32_t         structSize;        ///< 必须为 `sizeof(XnSimTimeOpts)`
    int32_t         settleOnRapid;     ///< 非 0 = 快移后计一次定位稳定（默认 1）
    int32_t         settleOnLead;      ///< 非 0 = LEAD_IN / LEAD_OUT 后计一次定位稳定（默认 1）
    int32_t         settleOnToolChange;///< 非 0 = 换刀后计一次定位稳定（默认 0）
    int32_t         countDrillAsCut;   ///< 非 0 = 钻孔段计入切削时间（默认 1）
    int32_t         pad0;              ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double          toolChangeSec;     ///< 一次 ATC 换刀耗时（s；0 = 不计）
    double          orientSec;         ///< 一次主轴定向耗时（s；0 = 不计）
    double          rapidRateMmPerMin; ///< 快移速率（mm/min；0 = 由机床 `limit` 推导）
    double          feedOverride;      ///< 进给倍率（0 = 用机床默认 `feedOverride`）
    double          rapidOverride;     ///< 快移倍率（0 = 用机床默认 `rapidOverride`）
    XnHandle        mach;              ///< 机床句柄（0 = 不读机床，取保守缺省）
    XnHandle        tool;              ///< 刀具句柄（0 = 不读刀具）
    XnSimAirCutProbe airCut;           ///< 空切判别回调（可空 = 不区分空切）
    void*           airCutCtx;         ///< 回调上下文（**由调用方持有**）
} XnSimTimeOpts;

/**
 * @brief 反算一条 Move 的**实际进给**（恒线速封顶后的真实值）。[STABLE]
 * @param[in]  mv           Move（只读）。
 * @param[in]  tool         刀具（可空 = 无刀具信息，按名义进给处理）。
 * @param[in]  spindle      主轴参数（可空 = 无封顶约束）。
 * @param[in]  feedOverride 进给倍率（0 = 不额外缩放）。
 * @param[out] capped       接收"是否因封顶而降速"标志（可空）。
 * @return 实际进给（mm/min）；该 Move 不参与切削时返回 0。
 * @note **恒线速段必须按实际转速反算**（10 篇 §6）：
 *
 *        ```
 *        f_nom = mv->feed
 *        若 speedMode == XN_SPEED_SURFACE:
 *            cap  = min(mv->rpmMax, spindle->rpmMax)   （仅取 > 0 者）
 *            n    = min(mv->rpm, cap)
 *            f_rpm = π * D * n / 1000      （D = 刀具直径 mm，n = rpm）
 *            f     = min(f_nom, f_rpm)
 *        否则:
 *            f = f_nom
 *        f *= feedOverride
 *        ```
 *
 *        `capped` 置位 ⟺ `f < f_nom`，即**名义进给不可用**。此时若仍用名义值
 *        算时间，该段工时被系统性低估——低估幅度与封顶比例成正比。
 * @note `mv->rpm <= 0` 时无转速信息可反算，退化为名义进给且 `capped` 不置位。
 */
double XnSimTime_EffectiveFeed(const XnMove* mv, const XnTool* tool,
                               const XnSpindle* spindle, double feedOverride,
                               int32_t* capped);

/**
 * @brief 汇总一条刀路的工时链。[STABLE]
 * @param[in]  part 所属分区号（用于校验 `opts` 内句柄的分区归属）。
 * @param[in]  opts 选项（`structSize` 必须为 `sizeof(XnSimTimeOpts)`；可空 = 全部默认）。
 * @param[in]  tp   刀路（只读）。
 * @param[out] out  接收工时分解（`structSize` 必须为 `sizeof(XnSimTimeBreakdown)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_SIM_FAULT 执行失败（原因见 `out->fault`）。
 * @note **工时链的四段**：① 切削 = Σ(段长 / 实际进给)，其中空切单列；② 换刀 =
 *       `toolChangeSec` × 换刀次数（ATC），并在机床支持 M19（`spindle.orientable`
 *       非 0）时叠加 `orientSec` × 定向次数；③ 快移 = Σ(段长 / 快移速率)；
 *       ④ 定位稳定 = `settleTimeMs` × 定位事件数（取自 `XnMachine.settleTimeMs`）。
 *       定位事件的来源由 `settleOnRapid` / `settleOnLead` / `settleOnToolChange`
 *       三个开关分别控制（快移后 / LEAD 段后 / 换刀后），计数落在
 *       `nSettleEvents`。
 * @note **换刀与定向时间是选项而非机床字段**：`XnMachine` / `XnAtc` 当前**没有**
 *       换刀时间与定向时间字段（待契约，见 01 篇 §11 缺口清单），故由
 *       `opts->toolChangeSec` / `opts->orientSec` 提供，缺省为 0（**不计**）。
 *       缺省为 0 时 `nToolChanges` 仍如实给出次数，报告据此显示"换刀 N 次，
 *       换刀时间未计入"——**不得**把 0 读成"不换刀"。
 * @note **工时链与"切削工作量"是两个视角**：本头算的是**工时链**（报价口径：
 *       切削 + 换刀 + 快移 + 定位稳定）；材料模块的 `cutTimeSec` / `airTimeSec`
 *       是**切削工作量**口径（用于 MRR 与刀具寿命估算）。两者对**切削段**的
 *       定义必须一致（同一批 Move、同一实际进给），否则 MRR 与报价工时对不上；
 *       差额只允许出现在换刀 / 快移 / 稳定这三段上。
 * @note **快移速率的缺省取法**：`opts->rapidRateMmPerMin` 为 0 时，由机床
 *       `limit.rapidMax` 的**各线性轴最小值**推导（旋转轴单位为度/分，不参与）。
 *       取最小值是**保守**的：快移是多轴联动的合成速度，按最慢轴估只会让工时
 *       偏高，不会偏低——报价偏高可谈，偏低只能靠返工纠正。
 * @note 刀路生成三问（离散公差 / 残料更新 / 过切可能性）**不适用**：本函数
 *       只读刀路，不生成刀路。
 */
XnStatus XnSimTime_Compute(int32_t part, const XnSimTimeOpts* opts,
                           const XnToolpath* tp, XnSimTimeBreakdown* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_SIM_TIME_H */
