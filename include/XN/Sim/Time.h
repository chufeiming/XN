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
 *      **进给倍率必须有限**（D-89 ③）：`feedOverride` 非有限（NaN / ±Inf）时，
 *      `XnSimTime_EffectiveFeed` **返回 NaN 并发一条诊断**——该入口返回
 *      `double`，**没有错误码通道**，NaN 是唯一能让"不知道"显式传出去的载体。
 *      理由：`+Inf` 过去返回 `inf` ⇒ `段长/inf = 0` ⇒ **工时被静默算成 0**，
 *      而 0 是一个"看起来合理"的错数（它进报价与排程，代价到车间才结算）；
 *      NaN 会沿时间累加一路传到总工时 ⇒ **总量显式失真**（一看就知道坏），
 *      符合 D-44/D-48/D-59"宁可说不知道，不可说没有"。**调用方义务**：传入
 *      的倍率**必须有限**；**不得**把非有限倍率夹成 1.0（掩盖问题）或 0.0
 *      （零进给 = 机床不动，风险不低于 NaN）——两种做法均已被 D-89 ③ 否决。
 *      需要**可报错**的调用方请用 `XnSimTime_EffectiveFeedEx`（返回 `XnStatus`，
 *      非有限 ⇒ `XN_BAD_PARAM`，失败不改写出参）。
 *
 *      **Move 载荷与全局选项的浮点也必须有限**（D-94 第三类浮点入参；W70）：
 *      ① **Move 载荷侧**（`mv->feed` / `mv->rpm` / `mv->rpmMax`）是**刀路 IR
 *      的载荷**（本层只读、不拥有）⇒ 浮点藏在签名之外 ⇒ 非有限时：`feed`
 *      ⇒ `段长/inf = 0` ⇒ **工时被静默算成 0**（`NaN` ⇒ 该段被判"不参与
 *      切削"⇒ 工时被静默漏算）；`rpm` / `rpmMax` ⇒ **恒线速封顶判据被静默
 *      跳过** ⇒ 实际进给退化为名义进给 ⇒ 该段工时被**系统性低估**。旧入口
 *      **返回 NaN**（并发一条诊断），`…Ex` **报 `XN_BAD_PARAM`**。
 *      ② **全局选项侧**（`opts->rapidOverride` / `opts->rapidRateMmPerMin` /
 *      `opts->toolChangeSec` / `opts->orientSec`）与 `feedOverride` **同类、
 *      同入口、同语义** ⇒ 沿用同一口径（**诊断 + 相应工时显式 NaN**）。
 *      **`<= 0` 在这些字段上仍是合法值**（0 = 不计 / 用机床默认）⇒ 守卫
 *      **只判非有限**。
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
 *           XnSimAirCutProbe、XnSimTime_EffectiveFeed、
 *           XnSimTime_EffectiveFeedEx、XnSimTime_Compute、XnSimStationTime、
 *           XnSimTime_ComputeStations，以及内置空切记录
 *           条数上限宏 `XN_SIM_TIME_TOP_AIR_MAX`
 *  不变量: `totalTimeSec` == 切削（含空切）+ 换刀 + 定向 + 快移 + 定位稳定；
 *          `materialCutTimeSec` + `airCutTimeSec` == `cutTimeSec`；
 *          实际进给恒 > 0 当且仅当该 Move 参与切削（**有限**进给口径；非有限
 *          进给 ⇒ 该 Move 的工时未知 ⇒ NaN，见 D-89 ③）
 *  线程:   ctx-confined（只读刀路；结果与串行逐位一致，见 P6）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev10  **D-187 ①：补「两族的 `0` 语义不同」的逐入口口径**（W153
 *                    实测暴露的**门面 vs 直调分叉**的**契约面澄清**，纯注释、零布局
 *                    变化、零 ABI 破坏）：① `XnSimTimeOpts`（**只属于自带 `mach` 的
 *                    `Compute` / `ComputeStations` 族**）⇒ `feedOverride` /
 *                    `rapidOverride` 的缺省来源是 **`<= 0` ⇒ 取机床默认**（机床值也
 *                    `<= 0` ⇒ 1.0）⇒ 与 `src/Sim/Time.cpp` 既有归一**逐字同款**；
 *                    ② `XnSimTime_EffectiveFeed` / `…Ex` 是**纯函数**（**无机床句柄**）
 *                    ⇒ 形参 **`0` = 不额外缩放** ⇒ ⇒ **两族的 `0` 语义不同**
 *                    （**层级职责之别，不是矛盾**）⇒ **宿主不得混读**。
 *      2026-10-21  rev9  **D-186 ④：补「工时不含『机床当前位 → 刀路起点』趋近段」的
 *                    口径声明注记**（W156 查实 + 实测：**缺失 0.2 ~ 0.9 s**，占比
 *                    **0.332% ~ 33.333%**；短刀路偏高得多）⇒ **口径声明，不是缺陷**
 *                    ——IR **不携带机床当前位** ⇒ 缺失是**结构性**的（公共面 9 项排查
 *                    **全无**承载点）⇒ ⇒ 宿主**按整机周期报价须自行补这段**；
 *                    并写明「要提供承载面 = 新功能，**不得**靠给既有结构体追加字段
 *                    实现（D-153 ③）」——**纯注释、零布局变化、零 ABI 破坏**。
 *      2026-10-21  rev8  **D-180 负责人订正（纯注释、零布局变化、零 ABI）**：补两个
 *                    入口的**句柄类错误码**：`XnSimTime_Compute` 与
 *                    `XnSimTime_ComputeStations` 的实现**都**传播
 *                    `XN_WRONG_PARTITION`（`opts` 内的机床 / 刀具句柄不属本分区）与
 *                    `XN_STALE_HANDLE`（句柄悬空）——但公共头的 `@retval` **两个入口都
 *                    没列** ⇒ 调用方按 `@retval` 写错误处理会**漏掉这两类**。
 *                    ⇒ 现补上（**新入口与既有入口同款**）。⚠️ **这是负责人派工单里
 *                    的规格遗漏**（逐字指定的 `@retval` 只列了两条）⇒ 组员按资料写、
 *                    如实登记后由负责人补齐（23 篇 D-180 已登记该错）。
 *                    另补：`XnSimTime_ComputeStations` 的**“只取工位数”模式不读
 *                    机床 / 刀具**（刻意差异 ⇒ 两模式失败口径不同 ⇒ 调用方可见）。
 *                    **结构体 / 枚举 / 函数签名一个未改**。
 *      2026-10-21  rev7  **W146 / D-174 裁①：追加逐工位工时入口**（**只追加**、
 *                    零布局变化、零 ABI 破坏）：① `XnSimStationTime`（逐工位的工时
 *                    分解；**每工位一条**）；② `XnSimTime_ComputeStations`（**引擎侧
 *                    单遍累加 + 按工位归属**的逐工位工时；口径与 `XnSimTime_Compute`
 *                    **同款** ⇒ 两模式**同一段工时逐位相等**）。**既有结构体 / 枚举 /
 *                    函数签名一个未改**。
 *      2026-10-21  rev6  **W139 查实 / D-174 裁定：补“切片式分段”的工时口径注记**
 *                    （**纯注记、零布局变化、零 ABI 破坏**）：① 披露“把刀路切成两
 *                    段分别求解 ⇒ 后一段首条 Move 的工时整条丢掉”的陷阱，并指明
 *                    **正确做法是整条算一次**；② 披露**求和结合律**差异 ⇒ 中间切点
 *                    **不得**承诺逐位相等；③ 披露“前置 `XN_MOVE_DWELL`”权宜法的
 *                    **三项限制**（出不了 NC / `nMoves` 多 1 / 修不好材料口径）。
 *                    **函数签名、结构体、枚举一个未改**。
 *      2026-10-20  rev5  W77：披露 `XnSimTime_Compute` 的**刀具侧**非有限守卫
 *                     在**正常创建路径上不可达**（D-122 ③）：`opts->tool` 是句柄
 *                     ⇒ 刀具取自实体表，而 `XnTool_Create` 拒非有限 `dia` ⇒ 该
 *                     判据走不到 ⇒ 属**纵深防御**（防陈旧实体 / 表被损坏 / 未
 *                     来 API 变化），**主防线在刀具创建侧**。**纯注释、零 ABI**。
 *      2026-10-20  rev4  W70：补齐 L9 工时层的**浮点入参守卫**（D-94 第三类）——
 *                     ① Move 载荷侧（`mv->feed` / `mv->rpm` / `mv->rpmMax`）：
 *                     旧入口非有限 ⇒ 返回 NaN 并发诊断；`…Ex` ⇒ `XN_BAD_PARAM`
 *                     （失败不改写出参）；② `XnSimTimeOpts` 的其余四项
 *                     （`rapidOverride` / `rapidRateMmPerMin` / `toolChangeSec` /
 *                     `orientSec`）：沿 W55 的 `feedOverride` 同口径——逐项各发
 *                     **一条**诊断 + 相应工时**显式 NaN**；**纯注释、零 ABI**
 *      2026-10-20  rev3  W62：刀具侧（`tool->dia`）浮点入参的语义明文化——
 *                     旧入口非有限 ⇒ 返回 NaN；`…Ex` ⇒ `XN_BAD_PARAM`（D-94）
 *      2026-10-20  rev2  进给倍率有限性判据（D-89 ③）：旧入口非有限 ⇒ 返回
 *                     NaN 并发诊断；只追加 `XnSimTime_EffectiveFeedEx`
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

/** 工时核算选项（版本化）[EVOLVING]
 *
 * @note ⚠️ **本结构体只属于「工时层自带机床」那一族**（`XnSimTime_Compute` 与
 *       `XnSimTime_ComputeStations`）——这两个入口**自带 `mach` 句柄** ⇒ ⇒ 本结构体里
 *       `feedOverride` / `rapidOverride` 的缺省来源是 **`<= 0` ⇒ 取机床默认**
 *       （机床值也 `<= 0` ⇒ 取 1.0 不缩放）⇒ 与 `src/Sim/Time.cpp` 的既有归一
 *       **逐字同款**（D-187 ①）。
 * @note ⚠️ **与纯函数族的 `0` 语义不同**（**不是矛盾，是层级职责之别**，D-187 ①）：
 *       `XnSimTime_EffectiveFeed` 与 `XnSimTime_EffectiveFeedEx` 是**纯函数**
 *       （**没有机床句柄**）⇒ 它们的 `feedOverride` 形参 **`0` = 不额外缩放**
 *       （**没有机床默认可回落**）⇒ ⇒ **宿主不要把两族的 `0` 读成同一件事**。
 * @note ⚠️ **门面路径**（`XnSim_Run` / `XnSim_RunStations`）**自己解析**机床默认倍率
 *       （`src/Sim/Sim.cpp`）⇒ 它的 `opts` **不是**本结构体 ⇒ 门面那条路另有
 *       `XnSimOpts.feedOverride`（口径**同款**：`<= 0` ⇒ 取机床默认）。
 */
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
    double          feedOverride;      ///< 进给倍率（**`<= 0` = 用机床默认 `feedOverride`**）
    double          rapidOverride;     ///< 快移倍率（**`<= 0` = 用机床默认 `rapidOverride`**）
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
 * @param[in]  feedOverride 进给倍率（**`0` = 不额外缩放**——本入口是**纯函数**、
 *                            **没有机床句柄** ⇒ **取不到机床默认** ⇒ 与
 *                            `XnSimTimeOpts.feedOverride` 的「`<= 0` ⇒ 取机床默认」
 *                            **语义不同**（D-187 ①：层级职责之别，不是矛盾））。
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
 * @note **进给倍率必须有限**（D-89 ③）：`feedOverride` 为 NaN / ±Inf 时本入口
 *        **返回 NaN**（并发一条诊断），**不**夹成 1.0、**不**夹成 0.0——
 *        夹 1.0 是**掩盖**问题，夹 0.0 是"零进给 = 机床不动"，风险不低于
 *        NaN，两者均已被 D-89 ③ 明文否决。**调用方义务**：倍率必须有限；
 *        判据在**任何计算之前**、且在"该 Move 是否参与切削"判据**之前**
 *        （倍率是入参，它坏不坏与本 Move 是否切削无关）。
 * @note **刀具直径必须有限**（D-94 第三类浮点入参，W62）：本入口读 `tool->dia`
 *        （恒线速段的进给反算 `f_rpm = π·D·n/1000`）⇒ 非有限（NaN / ±Inf）时
 *        `tool->dia > 0.0` 恒 false ⇒ **恒线速封顶判据被静默跳过**（实际进给
 *        退化为名义进给 ⇒ 该段工时被系统性低估）。旧入口**没有错误码通道**
 *        ⇒ 沿 D-89 ③ 的既定口径**返回 NaN**（并发一条诊断）：NaN 是唯一能
 *        让"不知道"显式传出去的载体，**不**夹 1.0（掩盖）、**不**夹 0.0
 *        （零进给 = 机床不动）。**需要区分错误请用 `XnSimTime_EffectiveFeedEx`**
 *        （报 `XN_BAD_PARAM`）。
 * @note 本入口**没有错误码通道**（返回类型是 `double`）⇒ 需要状态码的调用方
 *        请用 `XnSimTime_EffectiveFeedEx`（只追加，不破 ABI）。
 * @note **Move 载荷的浮点也必须有限**（D-94 第三类浮点入参，W70）：本入口读
 *        `mv->feed` / `mv->rpm` / `mv->rpmMax`（IR 载荷 ⇒ 浮点藏在签名之外）⇒
 *        非有限（NaN / ±Inf）时：· `mv->feed` ⇒ `段长/inf = 0` ⇒ **工时被
 *        静默算成 0**（`NaN` 时该段被判"不参与切削"⇒ 工时被静默漏算）；
 *        · `mv->rpm` / `mv->rpmMax` ⇒ **恒线速封顶判据被静默跳过** ⇒ 实际
 *        进给退化为名义进给 ⇒ 该段工时被**系统性低估**。旧入口**没有错误码
 *        通道** ⇒ 沿 D-89 ③ 的既定口径**返回 NaN**（并发一条诊断），**不**
 *        夹 1.0（掩盖）、**不**夹 0.0（零进给 = 机床不动）。**需要区分错误
 *        请用 `XnSimTime_EffectiveFeedEx`**（报 `XN_BAD_PARAM`）。
 */
double XnSimTime_EffectiveFeed(const XnMove* mv, const XnTool* tool,
                               const XnSpindle* spindle, double feedOverride,
                               int32_t* capped);

/**
 * @brief 反算一条 Move 的**实际进给**（恒线速封顶后的真实值）——**可报错**版本。[STABLE]
 * @param[in]  mv           Move（只读）。
 * @param[in]  tool         刀具（可空 = 无刀具信息，按名义进给处理）。
 * @param[in]  spindle      主轴参数（可空 = 无封顶约束）。
 * @param[in]  feedOverride 进给倍率（0 = 不额外缩放；**必须有限**）。
 * @param[out] capped       接收"是否因封顶而降速"标志（可空）。
 * @param[out] out          接收实际进给（mm/min；该 Move 不参与切削时为 0）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为空，或 `feedOverride` 非有限（NaN / ±Inf）。
 * @retval XN_BAD_PARAM `tool` 的**被本入口读取的浮点字段非有限**（NaN / ±Inf）：
 *         `dia`（恒线速段的进给反算）。`XnTool` 的其余 13 个 `double` 本入口
 *         **不读** ⇒ 不拒（不误拒）。
 * @retval XN_BAD_PARAM `mv` 的**被本入口读取的浮点字段非有限**（NaN / ±Inf）：
 *         `feed` / `rpm` / `rpmMax`（IR 载荷）。危害：非有限进给 ⇒
 *         `段长/inf = 0` ⇒ **工时被静默算成 0**（`NaN` ⇒ 该段被判"不参与
 *         切削"）；非有限转速 ⇒ 恒线速封顶判据被**静默跳过** ⇒ 该段工时被
 *         **系统性低估**。`mv == nullptr` **不拒**（旧入口对它的语义是
 *         "无 Move ⇒ 无进给 ⇒ 0"，本入口**平移**该语义）。
 * @note **与 `XnSimTime_EffectiveFeed` 同源**：两者走**同一条**计算路径 ⇒ 对
 *        **合法**入参，`*out` 与旧入口的返回值**逐位相同**（不是"约定相同"，
 *        是**同一条代码**的两次执行）。
 * @note **失败不改写调用方出参**：`out` 为空或倍率非有限时，`*out` 与
 *        `*capped` **一个字节都不动** ⇒ 调用方可区分"算出来的 0"与"没算出来"。
 * @note **本入口不重复发诊断**：状态码**就是**报告（旧入口无状态码通道，
 *        才必须靠诊断发声）⇒ 同一件事只在一条通道上出现一次。
 * @note 旧入口语义**不变**：本入口是**只追加**的补充（不破 ABI，见 D-38），
 *        旧入口的返回值口径、倍率语义（`<= 0` = 不覆盖）一字未改。
 */
XnStatus XnSimTime_EffectiveFeedEx(const XnMove* mv, const XnTool* tool,
                                   const XnSpindle* spindle, double feedOverride,
                                   int32_t* capped, double* out);

/**
 * @brief 汇总一条刀路的工时链。[STABLE]
 * @param[in]  part 所属分区号（用于校验 `opts` 内句柄的分区归属）。
 * @param[in]  opts 选项（`structSize` 必须为 `sizeof(XnSimTimeOpts)`；可空 = 全部默认）。
 * @param[in]  tp   刀路（只读）。
 * @param[out] out  接收工时分解（`structSize` 必须为 `sizeof(XnSimTimeBreakdown)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_SIM_FAULT 执行失败（原因见 `out->fault`）。
 * @retval XN_WRONG_PARTITION `opts` 内的机床 / 刀具句柄不属本分区。
 * @retval XN_STALE_HANDLE `opts` 内的机床 / 刀具句柄悬空。
 * @note **工时链的四段**：① 切削 = Σ(段长 / 实际进给)，其中空切单列；② 换刀 =
 *       `toolChangeSec` × 换刀次数（ATC），并在机床支持 M19（`spindle.orientable`
 *       非 0）时叠加 `orientSec` × 定向次数；③ 快移 = Σ(段长 / 快移速率)；
 *       ④ 定位稳定 = `settleTimeMs` × 定位事件数（取自 `XnMachine.settleTimeMs`）。
 *       定位事件的来源由 `settleOnRapid` / `settleOnLead` / `settleOnToolChange`
 *       三个开关分别控制（快移后 / LEAD 段后 / 换刀后），计数落在
 *       `nSettleEvents`。
 * @note **进给倍率非有限 ⇒ 工时显式失真**（D-89 ③）：`opts->feedOverride`
 *       （或被采纳的机床 `feedOverride`）非有限时，切削段的实际进给**未知**
 *       ⇒ 该段工时按 **NaN** 计入 ⇒ `cutTimeSec` 与 `totalTimeSec` 为 NaN
 *       ⇒ **这份工时不可用于报价**。**不得**把 NaN 夹回 0（那是"静默低估"，
 *       D-89 ③ 要消灭的错数）或 1.0（那是"掩盖问题"），两种做法均已被否决。
 *       快移 / 换刀 / 定向 / 稳定四段与进给倍率无关，仍**如实给出**。
 * @note **其余三项全局浮点入参也必须有限**（W70）：`opts->rapidOverride` /
 *       `opts->rapidRateMmPerMin` / `opts->toolChangeSec` / `opts->orientSec`
 *       与上面那条 `feedOverride` **同类、同入口、同语义** ⇒ **沿用同一口径**：
 *       **逐项各发一条诊断**（倍率 / 速率是**全局**入参，逐 Move 发会冲掉
 *       诊断环形缓冲）+ **相应工时显式 NaN**（不夹 0、不夹 1.0）：
 *         · `rapidOverride` / `rapidRateMmPerMin` 非有限 ⇒ 快移倍率 / 速率
 *           **未知** ⇒ **快移工时显式 NaN**（`+Inf` ⇒ `段长/inf = 0` ⇒ **快移
 *           工时被静默算成 0**；`NaN` ⇒ `rapidRate > kTimeEps` 恒假 ⇒ 整段
 *           快移工时**静默漏算**）；
 *         · `toolChangeSec` / `orientSec` 非有限 ⇒ 换刀 / 定向工时**未知** ⇒
 *           该段工时显式 NaN（`+Inf` ⇒ 该段工时为 `+Inf` ⇒ **总工时为无穷
 *           大**；`NaN` ⇒ 该段被 IEEE 运算静默染成 NaN ⇒ 调用方**分辨不出
 *           是哪一项坏了**）。
 *       **`<= 0` 仍是合法值**（0 = 不计 / 用机床默认）⇒ 守卫**只判非有限**。
 *       判据在**归一之后**（归一会采纳机床的 `rapidOverride` 与
 *       `limit.rapidMax`）——与 `feedOverride` 同口径。
 * @note **本入口的刀具侧守卫在正常创建路径上不可达**（D-122 ③）：`opts->tool` 是
 *       **句柄** ⇒ 刀具取自**实体表**（`XnTool_Ask`），而 `XnTool_Create` **拒非
 *       有限 `dia`** ⇒ **实体表存不出非有限刀径** ⇒ 这条判据**走不到**。它防的
 *       是**陈旧实体**（该拒绝引入之前创建的）/ **实体表被损坏** / **未来 API 变化**
 *       这三种情形 ⇒ 属**纵深防御**，**不是主防线**。**主防线在刀具创建侧**
 *       （`XnTool_Create`）⇒ 宿主**不要**指望本入口去挡坏刀径（要挡就去修刀具
 *       创建路径）。⚠️ 与 `XnSimTime_EffectiveFeed` 的**区别**：那里的 `tool` 是
 *       **调用方直接给的结构体指针** ⇒ 同一判据在那里**可达**（两处的判据与
 *       后果相同：非有限 ⇒ 实际进给为 NaN ⇒ 该段工时显式失真）。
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
 * @warning **不要用“切片”做分段工时**（W139 查实 / D-174 裁定）：本入口按「**上一
 *       条 Move 的刀尖 → 本条 Move 的刀尖**」算段长 ⇒ **把一条刀路切成两段分别求
 *       解**时，**后一段的首条 Move 没有“上一 Move”** ⇒ 它的段长恒为 0 ⇒ **那一条
 *       Move 的工时整条丢掉**（少算量 = 被切那条段自身的工时，随该段长与该段进给变
 *       化，**不是常数**；整条算与切片算**不逐位相等**）。
 *       ⇒ **正确做法**：把**整条刀路**一次交给本入口。**分段 / 逐工位工时当前没有
 *       公共入口**（逐工位工时属 23 篇 D-164 的下一波，形态是“引擎侧单遍累加 +
 *       按工位归属”，**不是**宿主侧切片）⇒ 需要分段工时的宿主**不要**自造切片。
 * @note **切片方案之间的浮点差异（不得承诺逐位相等）**：整条是 `((c1+c2)+c3)+…`，
 *       切片是 `((c1+c2)+…) + ((ck+ck+1)+…)` ⇒ **求和结合律不同** ⇒ **中间切点可差
 *       1 ULP 量级**（实测：喂 777 mm/min、段长 10/20/1 mm、切在 k=2 ⇒
 *       `2.3938223938223935` vs `2.393822393822394`）。**切在首段或末段**时两段与
 *       整条**同序** ⇒ 逐位相等是**结构性**的。⇒ 任何“分段之和 == 整条”的断言
 *       **不得**对中间切点用零容差。
 * @note **“前置一条零位移记录”是仿真侧的权宜之计，不是通用解**（W139 提出、负责人
 *       复核后**限定适用范围**）：在后一段头部前置一条 `XN_MOVE_DWELL`（刀尖 =
 *       **上一段的末点**）⇒ 被切那条段的段长恢复 ⇒ 切片工时与整条工时**至多差
 *       1 ULP 量级**。⚠️ 但：① **后处理写出器对 `XN_MOVE_DWELL` 判
 *       `XN_POST_UNREPRESENTABLE`**（IR 无停留时长字段）⇒ **含该记录的刀路出不了
 *       NC** ⇒ 该法**只适用于**“只算工时 / 材料、不出 NC”的刀路；② 该记录**计入**
 *       `out->nMoves`（`nDwellMoves` 是**实现内局部计数**、**不是**公共可观测字段）
 *       ⇒ 分段各算的 `nMoves` 之和比整条多 1（**宿主自行扣减**）；③ 它**修不好材料
 *       口径**（见 `Sim/Material.h` 的"不可按段核算"警告）。
 * @note ⚠️ **工时覆盖的是「刀路内运动」，不含「机床当前位 → 刀路起点」的趋近段**
 *       （D-186 ④）：IR **只描述刀路**、**不携带机床当前位** ⇒ 那段趋近**无处可算**
 *       ⇒ 本入口的 `totalTimeSec` **不含**它 ⇒ ⇒ **按整机周期报价会偏低**：W156 实测
 *       缺失 **0.2 ~ 0.9 s**，占比 **0.332% ~ 33.333%**（**短刀路偏高得多**）
 *       ⇒ ⇒ 宿主**按整机周期报价**时须**自行补这一段**，或**按"刀路内工时"口径报价
 *       并声明**。
 * @note ⚠️ **这是口径声明，不是缺陷**（D-186 ④ 裁定）：缺失是**结构性**的——公共面
 *       **没有**任何承载「机床当前位」的字段（W156 排查 9 项公共面**全无**）⇒
 *       **不属实现疏忽**；若要提供承载面 = **新功能**（另立，见 23 篇 D-186 ⑤）。
 *       ⚠️ **不得**靠「给既有结构体追加字段」实现（D-153 ③：带精确 `structSize` 校验
 *       的结构体追加字段 ≡ 破坏性变更）⇒ 必须走「新结构体 + 新入口」。
 */
XnStatus XnSimTime_Compute(int32_t part, const XnSimTimeOpts* opts,
                           const XnToolpath* tp, XnSimTimeBreakdown* out);

/// 逐工位的工时分解（**单遍累加**；每工位一条）[STABLE]
typedef struct XnSimStationTime {
    int32_t structSize;   ///< 必须为 `sizeof(XnSimStationTime)`；版本化打头
    int32_t station;      ///< 工位号（0 起；与 IR 的 `XN_LINK_STATION` **出现序**一致）
    int32_t nMoves;       ///< 归属该工位的 Move 数（含该工位内的全部 kind）
    int32_t nCutMoves;    ///< 其中参与切削的 Move 数（口径同 `nCutMoves`）
    double  cutTimeSec;   ///< 该工位的切削工时（s）
    double  totalTimeSec; ///< 该工位的总工时（s；含快移与定位稳定）
} XnSimStationTime;

/**
 * @brief 逐工位分解整条刀路的工时（**单遍累加**）。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  opts 时间选项（**可空** = 用缺省；口径与 `XnSimTime_Compute` **同款**）。
 * @param[in]  tp   刀路（只读）。
 * @param[out] buf  接收逐工位结果（**调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap  `buf` 的容量（元素数；**0** = 只取工位数）。
 * @param[out] n    接收工位数（成功时为已写入数；溢出时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容**不得依赖**。
 * @retval XN_BAD_PARAM 参数非法或 `opts->structSize` 不符。
 * @retval XN_WRONG_PARTITION `opts` 内的机床 / 刀具句柄不属本分区。
 * @retval XN_STALE_HANDLE `opts` 内的机床 / 刀具句柄悬空。
 * @note **“只取工位数”模式不读机床 / 刀具**（**刻意的差异**）：`buf == NULL` 时本入口只做
 *       **数工位**这一遍（`XN_OK` + `*n` = 工位数）⇒ **不读** `opts->mach` / `opts->tool`
 *       ⇒ 该模式**不产生**句柄类错误——口径同 `XnSimReport_Serialize` 的“长度查询”
 *       （`buf == NULL` ⇒ 只给长度）⇒ 容量查询**不该**被句柄问题挡住。
 *       ⚠️ ⇒ **两模式的失败口径不同**：要工时，就得给**有效**的句柄。
 * @note **工位划分口径与 `XnSim_RunStations` 逐位一致**：IR 里的 `XN_LINK_STATION` 标记
 *       **按索引升序**出现 ⇒ 第 j 个标记**开启**第 j 个工位（0 起）⇒ **n 个标记 = n 个
 *       工位**；**第一个标记之前**的那段刀位归**第 0 工位**。
 * @note **为什么必须"单遍"而不是"切片"**（D-174 实测）：段长按「上一 Move 的刀尖 → 本 Move
 *       的刀尖」算 ⇒ 切片后**后一段的首条 Move 没有上一 Move** ⇒ 被切那条段的工时**整条
 *       丢掉**；且切片与整条的**求和结合律**不同 ⇒ 中间切点**可差 1 ULP 量级**。⇒ 本入口
 *       **一次遍历整条刀路**，把每条 Move 的段工时记到它**所属的工位**上 ⇒ **不丢任何段**。
 * @note **各工位之和与整条工时不是逐位相等**：整条是 `((t1+t2)+t3)+…` 的单累加器，各工位是
 *       **各自**的累加器 ⇒ 两者的**求和结合律不同** ⇒ **至多差 1 ULP 量级**。⇒ 调用方比较
 *       时**不得**用零容差（用 `1e-12` 之类的绝对容差即可）。
 * @note **本入口只做工时，不做材料**：材料口径**不可按段分解**（"切到料 / 空切"判定依赖
 *       **跨 Move 的去除历史**，D-174）⇒ 材料必须**整条算一次**。
 * @see XnSimTime_Compute
 */
XnStatus XnSimTime_ComputeStations(int32_t part, const XnSimTimeOpts* opts,
                                   const XnToolpath* tp,
                                   XnSimStationTime* buf, int32_t cap, int32_t* n);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_SIM_TIME_H */
