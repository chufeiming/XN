/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   SimFacade.h
 *  模块:   src / Sim（L9 仿真与验证）/ **层内内部头**（非公共头 ⇒ 不进 ABI 面）
 *  职责:   仿真门面的**跨 TU 共享内部件**（时间轴 / 工位内核 / 体素规模核算 /
 *          越界判定 …）的**唯一**实现
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么要有这个文件**：W231（性能债 K-06）把 W131 的门面级多工位入口
 *      `XnSim_RunStations` 从 `src/Sim/Sim.cpp` **拆到独立 TU**（`SimStations.cpp`）
 *      ⇒ 目的是让 `XnSim_Run` 所在的 TU 重新拿回"热路径助手内联进 `XnSim_Run`"
 *      的代码生成形态（W226 已用确定性计数器双向证明该形态差异是 K-06 回退的
 *      **唯一**成因：被执行到的函数体逐字节相同，只是内联边界移动了）。
 *
 *      **共享件为什么是 `static inline` 而不是普通 `inline`**（关键）：
 *      GCC 的 `-finline-functions-called-once` 只对**内部链接**（`static`）且
 *      **在本 TU 内只被调用一次**的函数生效；普通 `inline`（弱链接 / vague
 *      linkage）与**外部链接**的函数**不在**该路径上 ⇒ 会被编译成独立的
 *      `.part.0` 克隆并走真实调用。W231 的合成探针（`build/wave/w231/`）实测：
 *      同一份 ~8.9 KB 函数体，`static` + 调用一次 ⇒ **整体内联**（无独立符号）；
 *      `inline`（弱链接）或外部链接 ⇒ **不内联**（保留独立符号 + 真实调用）。
 *      ⇒ 本文件的每个助手都写 `static inline`：**每个 TU 各得一份私有副本**
 *      （内部链接 ⇒ 无 ODR 冲突 ⇒ 链接期不会合并），从而在**各自**的 TU 里
 *      都能满足"内部链接 + 只被调用一次" ⇒ **两处都内联**。
 *      `inline` 同时消掉 `-Wunused-function`（本仓 `-Werror`；GCC 只对
 *      **非 inline** 的 static 函数报未用）。
 *
 *      **判据只允许有一份**（与 `src/Sim/SegmentLength.h` / `CutKind.h` /
 *      `StationIndex.h` 同款纪律）：助手**本体**在本文件里**只有一份源码**
 *      ⇒ 门面 TU 与工位 TU **不可能**分叉。
 *
 *      **本文件是层内内部头**：`include/` 下是**公共契约面**（ABI 冻结），本文件
 *      **不**属于它 ⇒ **不进 ABI 快照**、**不**承诺任何对外符号。引用方式用
 *      **尖括号**（`<Sim/SimFacade.h>`）：`src/` 已在各层目标的私有 include 路径上
 *      （`CMakeLists.txt` 的 `target_include_directories(... PRIVATE .../src)`）
 *      ⇒ 路径与 CWD 无关；尖括号写法**不进入** `tools/lint.py` 的 L001 与
 *      `tools/depscan.py` 的 D001/D002 引号 include 扫描。
 *------------------------------------------------------------------------------
 *  依赖:   XN/Core/Status.h、XN/Math/Pos.h、XN/Tool/Tool.h、XN/Machine/Machine.h、
 *           XN/Motion/Toolpath.h、XN/Setup/StockQuery.h、XN/Setup/Setup.h、
 *           XN/Sim/Sim.h、XN/Sim/Clash.h、Sim/StationIndex.h、Sim/SegmentLength.h、
 *           Sim/CutKind.h
 *  导出:   xn_sim_facade::（层内私有命名空间；**不进 ABI 面**）
 *  不变量: 各助手的行为与拆分前**逐字节等价**（函数体逐字搬迁，未改任何判据）；
 *          `sRunTimeline` 的时间轴口径与公共端 `XnSimTime_Compute` 仍**同源**
 *          （统一方向见 23 篇 D-164，本波**不**动）
 *  线程:   无状态纯函数（可被任意线程并发调用；门面入口本身是 ctx-confined）
 *  变更:
 *      2026-10-25  rev3  **A2（方案 D2：夹具"被请求但无实体"如实计入）**：新增
 *                    `sFixtureRequestedAbsent`（**来源级**判据；**单一真相源**）——
 *                    夹具**被请求**（`XnFixture.active != 0`）但**无实体**
 *                    （`XnFixture.solid == XN_HANDLE_NULL`）⇒ 门面**如实计入**
 *                    `rep.nSkipped`；**未请求**（`active == 0`）⇒ **不计入**
 *                    （不误报"报告不完整"）。同时把**选项级**判据
 *                    `sClashFixtureUnavailable` **收拢到本文件**（原先在
 *                    `src/Sim/Clash.cpp` 的匿名命名空间里）⇒ 夹具"检不了"的两级
 *                    判据**同处一份真相**（直调入口用选项级，门面用来源级；在门面
 *                    装配出的选项上两者同值）。**零公共头改动**（零 ABI）；
 *                    **直调路径逐位不变**（选项级判据的取值与判式一字未改）。
 *      2026-10-25  rev2  **W-A（夹具链路贯通）**：缺省表**接上夹具来源**——
 *                    新增 XnSimFixtureSrc ＋ `sResolveFixtureSource`（**唯一**
 *                    的 `op → 工序 → 组 → Setup → XnFixture` 回溯实现）＋
 *                    `sClashDefaultOpts` 的夹具三槽（`fixture` / `clearance` /
 *                    `targets` 的夹具位）按来源填。**零公共头改动**（零 ABI）；
 *                    **直调路径逐位不变**（无来源 ⇒ 缺省值一字未动）。
 *      2026-10-22  rev1  **W231：初版**（性能债 K-06 的主修法）——把门面 TU
 *              （`src/Sim/Sim.cpp`）与工位 TU（`src/Sim/SimStations.cpp`）**共用**
 *              的内部件从 `Sim.cpp` 搬到这里，**函数体逐字搬迁、判据一字未改**
 *              ⇒ 行为零变化；**唯一**的结构变化是这些助手改为**每个 TU 一份
 *              私有副本**（`static inline`）⇒ 两个 TU 里它们各自"只被调用一次"
 *              ⇒ GCC 的 "called once" 内联路径重新生效 ⇒ `XnSim_Run` 的热路径
 *              重新整体内联 ⇒ K-06 的指令/分支增量回落到基线水平。
 *              ⚠️ **公共头零改动** ⇒ 零 ABI。
 *============================================================================*/
#ifndef XN_SRC_SIM_SIMFACADE_H
#define XN_SRC_SIM_SIMFACADE_H

#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Setup/Setup.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Clash.h"

#include <Sim/StationIndex.h>
#include <Sim/SegmentLength.h>
#include <Sim/CutKind.h>

#include <cmath>
#include <math.h>

namespace xn_sim_facade {

// ── 常量（`kTwoPi` / `kRadToDeg` / `kDegToRad` **已搬到**层内内部头
// `src/Sim/SegmentLength.h`——它们**只**服务于段长 / 弧长算法 ⇒ 随算法同迁）────
constexpr double kPi = 3.14159265358979323846;       ///< 圆周率
constexpr double kLenEps = 1.0e-9;                    ///< 段长判零容差（mm）
constexpr double kTimeEps = 1.0e-12;                  ///< 时间判零容差（s）

/// 仿真时间轴与统计（**内部形态**；不进入公共 ABI）。
typedef struct XnSimTimeline {
    int32_t nMoves;        ///< 参与统计的 Move 数
    int32_t nCutMoves;     ///< 切削 Move 数（含 LEAD_IN / LEAD_OUT / DRILL）
    int32_t nRapidMoves;   ///< 快移 Move 数
    int32_t nDrillMoves;   ///< 钻孔 Move 数
    int32_t nLeadMoves;    ///< 进刀 / 退刀 Move 数
    int32_t nDwellMoves;   ///< 停留 Move 数
    int32_t nMorphMoves;   ///< 刀轴渐变 Move 数
    int32_t nToolChanges;  ///< 换刀次数
    int32_t nSpeedCapped;  ///< 因主轴转速封顶导致进给下调的 Move 数
    int32_t nSettleEvents; ///< 定位稳定事件数
    double  cutLength;     ///< 切削总长（mm）
    double  rapidLength;   ///< 快移总长（mm）
    double  cutTimeSec;    ///< 切削工时（s）
    double  rapidTimeSec;  ///< 快移工时（s）
    double  settleTimeSec; ///< 定位稳定工时（s）
    double  totalTimeSec;  ///< 总工时（s）
    double  spindleRevs;   ///< 主轴转数（rev）
} XnSimTimeline;

// ── 实际进给反算（恒线速封顶后的真实值；`capped` ⟺ 因封顶降速）────────────
//
// 公式与 `Sim/Time.h` 的 `XnSimTime_EffectiveFeed` 同源。**差异一处并登记**：
// 本实现把 `capped` 限定为"**因主轴转速封顶**而降速"，而 `Time.h` 的字面写法是
// "进给倍率作用后仍小于名义值即置位"。本实现取前者，因门面的 `nSpeedCapped`
// 字段语义就是"因主轴转速封顶导致进给被下调"（`Sim.h`）。
static inline double sEffectiveFeed(const XnMove* mv, double toolDia, double spindleRpmMax,
                      double feedOverride, int32_t* capped)
{
    if (capped != nullptr) {
        *capped = 0;
    }
    double feed = mv->feed;
    if (feed <= 0.0) {
        return 0.0;
    }
    if (xn_sim_station::EnumRaw(mv->speedMode) == XN_SPEED_SURFACE) {   // **按位取值**
        double cap = 0.0;
        if (mv->rpmMax > 0.0) {
            cap = mv->rpmMax;
        }
        if (spindleRpmMax > 0.0 && (cap <= 0.0 || spindleRpmMax < cap)) {
            cap = spindleRpmMax;
        }
        double n = mv->rpm;
        if (cap > 0.0 && n > cap) {
            n = cap;
        }
        if (n > 0.0 && toolDia > 0.0) {
            const double fRpm = kPi * toolDia * n / 1000.0;  // mm/min
            if (fRpm < feed) {
                feed = fRpm;
                if (capped != nullptr) {
                    *capped = 1;
                }
            }
        }
    }
    if (feedOverride > 0.0) {
        feed *= feedOverride;
    }
    return feed;
}

// ── 门面级进给倍率解析（D-183 ① ② + 追加裁定 ② + D-187 ① 订正）─────────────
//
// **层级职责**：机床默认倍率的回落**只发生在门面**（`XnSim_Run` /
// `XnSim_RunStations`）——它们**有**机床句柄 ⇒ 门面**先**解析出**最终因子**，
// 再把它作为**既有实参**（`sRunTimeline` 的 `feedOverride` 形参）传给工时层。
// **不给工时层追加机床参数**（ABI 冻结，D-153 ③），**不新开第二个入口**。
//
// **解析规则（与工时层既有归一逐字同款）**：
//   · `optsValue > 0`  ⇒ 用该**显式因子**；
//   · `optsValue <= 0` ⇒ 取**机床默认倍率**（`machDefault`）；**无机床 / 无有效
//     默认 ⇒ 1.0** ⇒ 不缩放，**不得报错**（兑现 `Sim/Sim.h` 的 "0 = 用机床默认"
//     承诺）。
//
// ⚠️ **D-187 ①（订正：删去负数特例）**：此前本解析器把**负数**单列为"不缩放"
// （沿用 D-89 ③ 的负数半边）⇒ 与工时层（`src/Sim/Time.cpp`：`feedOverride <= 0
// ⇒ 取机床值 ⇒ 否则 1.0`）**分叉**。经核实：D-89 ③ 的语境是**没有机床默认可
// 回落**的**旧纯函数入口**（`XnSimTime_EffectiveFeed` / `…Ex`）⇒ 那里**没有**机床
// 可回落 ⇒ 负数只能"不缩放"；而门面**有**机床默认 ⇒ **负数与 0 同义**（都取机床
// 默认）⇒ 本解析器**删去**负数特例，改为 `<= 0 ⇒ 取机床默认` ⇒ **两条路径逐位
// 同款，不再分叉**。
// ⚠️ **纯函数族不受影响**：`XnSimTime_EffectiveFeed` / `…Ex` **无机床句柄** ⇒ 其
// 倍率实参 `0` = **不缩放**（`Sim/Time.h` 的既有注释，**不改**）。
//
// ⚠️ **非有限不会走到这里**：门面入口**已**拒绝 `opts->feedOverride` 非有限
// （`XN_BAD_PARAM`，见 `XnSim_Run` / `XnSim_RunStations` 的入口守卫）⇒ 本助手
// **不会**收到 NaN / ±Inf；机床默认只可能经 `XnMachine_SetOverride` 写入
// （**恒有限且 > 0**）⇒ `machDefault` 非法 ⇒ 按"无有效机床默认"处理（1.0）。
static inline double sResolveFeedOverride(double optsValue, double machDefault)
{
    if (optsValue > 0.0) {
        return optsValue;                           // 显式因子
    }
    // <= 0 ⇒ 取机床默认（**与工时层既有归一逐字同款**）
    if (machDefault > 0.0 && std::isfinite(machDefault)) {
        return machDefault;
    }
    return 1.0;                                     // 无机床 / 无有效默认 = 不缩放
}

// ── 快移速率：机床 `limit.rapidMax` 的**各线性轴最小值**（保守取值）────────
//
// 无机床（或机床无有效快移限位）时返回 0 —— 调用方据此判定"快移工时不可算"，
// **不用任何假定的快移速度糊一个数出来**。
static inline double sRapidRate(const XnMachine* mach)
{
    if (mach == nullptr) {
        return 0.0;
    }
    double rate = 0.0;
    const int32_t nJ = mach->chain.nJoints;
    for (int32_t i = 0; i < nJ; ++i) {
        if (mach->chain.joints[i].type != XN_JOINT_LINEAR) {
            continue;  // 旋转轴单位为度/分，不参与
        }
        const double v = mach->limit.rapidMax[i];
        if (v <= 0.0) {
            continue;
        }
        if (rate <= 0.0 || v < rate) {
            rate = v;
        }
    }
    return rate;
}

// ── 时间轴推进：逐 Move 事件派发 + 统计汇总（遍历按序号升序）────────────────
//
// `toolDia` <= 0：无刀具信息（恒线速段按名义进给处理）。
// `rapidRate` <= 0：快移速率不可得 ⇒ 快移工时不可算（本实现记 0 并登记）。
// `settleSec` <= 0：机床无定位稳定时间 ⇒ 不计定位稳定事件。
static inline XnStatus sRunTimeline(const XnToolpath* tp, double toolDia, double spindleRpmMax,
                      double rapidRate, double settleSec, double feedOverride,
                      XnSimTimeline* out)
{
    if (tp == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnSimTimeline tl;
    tl.nMoves = 0;
    tl.nCutMoves = 0;
    tl.nRapidMoves = 0;
    tl.nDrillMoves = 0;
    tl.nLeadMoves = 0;
    tl.nDwellMoves = 0;
    tl.nMorphMoves = 0;
    tl.nToolChanges = 0;
    tl.nSpeedCapped = 0;
    tl.nSettleEvents = 0;
    tl.cutLength = 0.0;
    tl.rapidLength = 0.0;
    tl.cutTimeSec = 0.0;
    tl.rapidTimeSec = 0.0;
    tl.settleTimeSec = 0.0;
    tl.totalTimeSec = 0.0;
    tl.spindleRevs = 0.0;

    const int32_t n = XnToolpath_Count(tp);
    tl.nMoves = n;
    const XnMove* prev = nullptr;
    int32_t prevTool = 0;

    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus st = XnToolpath_At(tp, i, &mv);
        if (st != XN_OK || mv == nullptr) {
            return st != XN_OK ? st : XN_BAD_PARAM;
        }
        const double len = xn_sim_segment::SegmentLength(prev, mv);

        switch (xn_sim_station::EnumRaw(mv->kind)) {   // **按位取值**（不读枚举值）
        case XN_MOVE_RAPID:
            tl.nRapidMoves += 1;
            tl.rapidLength += len;
            break;
        case XN_MOVE_DWELL:
            tl.nDwellMoves += 1;
            break;
        case XN_MOVE_LEAD_IN:
        case XN_MOVE_LEAD_OUT:
            tl.nLeadMoves += 1;
            tl.nCutMoves += 1;
            tl.cutLength += len;
            break;
        case XN_MOVE_DRILL:
            tl.nDrillMoves += 1;
            tl.nCutMoves += 1;
            tl.cutLength += len;
            break;
        case XN_MOVE_ARC_MORPH:
            tl.nMorphMoves += 1;
            break;
        default:
            tl.nCutMoves += 1;
            tl.cutLength += len;
            break;
        }

        // ── 工时累加 ────────────────────────────────────────────────────────
        double segTime = 0.0;
        if (xn_sim_cut::IsCutKind(mv->kind)) {
            int32_t capped = 0;
            const double feed = sEffectiveFeed(mv, toolDia, spindleRpmMax,
                                               feedOverride, &capped);
            if (capped != 0) {
                tl.nSpeedCapped += 1;
            }
            if (feed > kTimeEps && len > kLenEps) {
                segTime = len / feed * 60.0;  // mm / (mm/min) → min → s
                tl.cutTimeSec += segTime;
                if (mv->rpm > 0.0) {
                    tl.spindleRevs += mv->rpm / 60.0 * segTime;
                }
            }
        } else if (xn_sim_station::EnumRaw(mv->kind) == XN_MOVE_RAPID) {   // **按位取值**
            if (rapidRate > kTimeEps && len > kLenEps) {
                segTime = len / rapidRate * 60.0;
                tl.rapidTimeSec += segTime;
            }
        }

        // ── 定位稳定事件（快移后 / 进退刀后各计一次；换刀后不计）────────────
        if (settleSec > 0.0) {
            if (xn_sim_station::EnumRaw(mv->kind) == XN_MOVE_RAPID ||   // **按位取值**
                xn_sim_station::EnumRaw(mv->kind) == XN_MOVE_LEAD_IN ||
                xn_sim_station::EnumRaw(mv->kind) == XN_MOVE_LEAD_OUT) {
                tl.nSettleEvents += 1;
                tl.settleTimeSec += settleSec;
            }
        }

        // ── 换刀事件（刀号变化即换刀；刀号 0 = 不换刀）────────────────────
        if (mv->tool != 0 && mv->tool != prevTool) {
            tl.nToolChanges += 1;
        }
        if (mv->tool != 0) {
            prevTool = mv->tool;
        }
        prev = mv;
    }

    tl.totalTimeSec = tl.cutTimeSec + tl.rapidTimeSec + tl.settleTimeSec;
    *out = tl;
    return XN_OK;
}

// ── 门面私有：命中缓冲的自洽性校验（容量与缓冲必须同时给出）────────────────
static inline XnStatus sCheckHitsBuffer(const XnSimOpts* opts)
{
    if (opts == nullptr) {
        return XN_OK;
    }
    if (opts->capHits < 0) {
        return XN_BAD_PARAM;
    }
    if (opts->hits == nullptr && opts->capHits > 0) {
        return XN_BAD_PARAM;  // 容量非零却无缓冲：自相矛盾
    }
    if (opts->hits != nullptr && opts->capHits <= 0) {
        return XN_BAD_PARAM;  // 有缓冲却无容量：截断语义无法判定
    }
    return XN_OK;
}

// ── 体素分辨率（`XnSimOpts.voxel`）的常量与网格规模核算 ───────────────────
//
// **体素边长是残料/干涉判定的分辨率**：网格越细，能分辨的过切越浅，
// 但格数按三次方增长 ⇒ 分辨率过高就是内存不足。`XN_SIM_MEMORY` 的分类语义
// 原文就是"内存不足（体素分辨率过高）"——本门面据此把分辨率与内存直接挂钩。
//
// **单位分工**：用户值是 **µm**（D-63 / D-91），本块常量与格数核算是 **mm**
// （内部量纲）⇒ 换算点唯一，在 `sResolveVoxel` 的用户值分支。
constexpr int32_t kVoxelCellsPerAxis = 256;   ///< 自动派生时每轴的格数上限
constexpr int64_t kVoxelCellsMax = 67108864;   ///< 网格总格数上限（64 Mi 格）
constexpr double kVoxelMinMm = 1.0e-4;         ///< 体素边长下界（mm；更细无意义）

// ── 刀路扫掠包围盒（**网格规模的下界**；残料模型不可得时用之）──────────────
//
// **不是模型**：残料模型不可得时，本门面用它核算"网格至少得有多大"，
// 并在文件头登记（不冒充模型、不拿它当毛坯尺寸）。
static inline XnStatus sToolpathExtent(const XnToolpath* tp, XnVec3* bbMin, XnVec3* bbMax)
{
    if (tp == nullptr || bbMin == nullptr || bbMax == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t n = XnToolpath_Count(tp);
    if (n <= 0) {
        return XN_SIM_INPUT;               // 空刀路：失败原因出参
    }
    bool first = true;
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus st = XnToolpath_At(tp, i, &mv);
        if (st != XN_OK || mv == nullptr) {
            return (st != XN_OK) ? st : XN_BAD_PARAM;
        }
        if (first) {
            *bbMin = mv->pt;
            *bbMax = mv->pt;
            first = false;
            continue;
        }
        if (mv->pt.x < bbMin->x) { bbMin->x = mv->pt.x; }
        if (mv->pt.y < bbMin->y) { bbMin->y = mv->pt.y; }
        if (mv->pt.z < bbMin->z) { bbMin->z = mv->pt.z; }
        if (mv->pt.x > bbMax->x) { bbMax->x = mv->pt.x; }
        if (mv->pt.y > bbMax->y) { bbMax->y = mv->pt.y; }
        if (mv->pt.z > bbMax->z) { bbMax->z = mv->pt.z; }
    }
    return XN_OK;
}

// ── 网格格数：各轴 ceil(边长 / 体素) 的乘积（各轴至少 1 格）────────────────
//
// **溢出保护**：任一轴的格数已超上限时**直接返回超限值**，不做乘法
// （避免 int64 溢出后反而变小）。
static inline int64_t sGridCells(const XnVec3& bbMin, const XnVec3& bbMax, double voxel)
{
    const double ex = bbMax.x - bbMin.x;
    const double ey = bbMax.y - bbMin.y;
    const double ez = bbMax.z - bbMin.z;
    double axes[3] = { ex, ey, ez };
    int64_t n[3] = { 1, 1, 1 };
    for (int32_t k = 0; k < 3; ++k) {
        if (!(axes[k] > 0.0)) {
            continue;                       // 该轴退化：按 1 格计
        }
        const double cells = ceil(axes[k] / voxel);
        if (!isfinite(cells) || cells > static_cast<double>(kVoxelCellsMax)) {
            return kVoxelCellsMax + 1;       // 明显超限：不做乘法
        }
        n[k] = static_cast<int64_t>(cells);
        if (n[k] < 1) {
            n[k] = 1;
        }
    }
    return n[0] * n[1] * n[2];
}

// ── 体素分辨率的解析：用户值优先，0 = 按模型自动派生 ───────────────────────
//
// **两套单位，转换点唯一**：用户值（`XnSimOpts.voxel`）的单位是 **µm**
// （D-63 裁决 / D-91 补落地），而本文件的**内部量纲一律是 mm**（包围盒边长、
// `kVoxelMinMm`、格数核算都是 mm）⇒ 用户值分支在此**做一次 µm → mm 换算**，
// 其余代码**只见 mm**。
//
// 自动派生规则：按**模型**（残料包围盒；不可得时用刀路扫掠包围盒）的最长边，
// 使每轴格数不超过 `kVoxelCellsPerAxis`；并以下界 `kVoxelMinMm` 兜底。
// @return 解析出的体素边长（**mm**，> 0）；0 = **分辨率不可解**（范围不可得）。
static inline double sResolveVoxel(const XnSimOpts* opts, const XnVec3& bbMin, const XnVec3& bbMax)
{
    if (opts != nullptr && opts->voxel > 0) {
        // **µm → mm**（D-63：用户值单位是 µm）。`int32_t` 不变 ⇒ 零 ABI。
        // 换算只发生在此**一处** ⇒ 内部量纲（mm）不受影响，自动派生路径逐位不变。
        return static_cast<double>(opts->voxel) * 1.0e-3;
    }
    const double ex = bbMax.x - bbMin.x;
    const double ey = bbMax.y - bbMin.y;
    const double ez = bbMax.z - bbMin.z;
    double longest = ex;
    if (ey > longest) { longest = ey; }
    if (ez > longest) { longest = ez; }
    if (!(longest > 0.0)) {
        return 0.0;                         // 范围不可得：分辨率不可解
    }
    const double auto_ = longest / static_cast<double>(kVoxelCellsPerAxis);
    return (auto_ > kVoxelMinMm) ? auto_ : kVoxelMinMm;
}

// ── 门面私有：报告的零值初始化（成功路径一次性写全，杜绝半写）──────────────
static inline void sInitReport(XnSimReport* rep)
{
    rep->fault = XN_SIM_OK;
    rep->nHits = 0;
    rep->nGouge = 0;
    rep->nClash = 0;
    rep->maxGouge = 0.0;
    rep->cutTimeSec = 0.0;
    rep->totalTimeSec = 0.0;
    rep->removedVol = 0.0;
    rep->stockLeft = 0.0;
    rep->toolLifePct = 0.0;
    rep->coverage = 0;       // 覆盖位：**未执行的检查不置位**（D-18）
    rep->nSkipped = 0;
    rep->nAirMoves = 0;
    rep->airTimeSec = 0.0;
    rep->nSpeedCapped = 0;
}

/// 该 Move 是否参与过切判定（"**真正吃材料**"的 kind）。
///
/// **判**（切削类）：`FEED` / `ARC` / `HELIX` / `TROCHOID` / `DRILL`。
/// **不判**（非切削 / 过渡类）：`RAPID`（快移）/ `DWELL`（停留）/
/// `LEAD_IN` / `LEAD_OUT`（进退刀）/ `ARC_MORPH`（刀轴渐变，**只动 axis 不动
/// pt**）——快移、停留、进退刀**不判**（D-145 的口径：只对真正吃材料的 Move
/// 判过切；快移越过毛坯不构成"切坏毛坯"）。
///
/// @param kind Move 类型（**按位取值**判 ⇒ 对越界值安全）
/// @return 非 0 = 该 Move 参与过切判定
///
/// @note **枚举读取口径（D-109 ③）**：`kind` 是**公共结构体 `XnMove` 的字段** ⇒
///       宿主**可以**构造 ⇒ 属**引擎外**的值 ⇒ 越界值**一读即 UB** ⇒ "先读再判"
///       的守卫**自身**成了缺陷。形参取 **const 引用** ⇒ 调用点**不触发**
///       lvalue-to-rvalue 转换；体内**按位取值**（`xn_sim_station::EnumRaw`）⇒
///       **case 集合与返回值一字未改**（越界值走 `default` ⇒ 非切削类 ⇒ 改前是
///       UB 下的"通常结果"、改后是**定义良好的**⇒ **移除 UB 面，不是新增行为**）。
static inline bool sIsGougeJudged(const XnMoveKind& kind)
{
    switch (xn_sim_station::EnumRaw(kind)) {   // **按位取值**（不读枚举值）
    case XN_MOVE_FEED:
    case XN_MOVE_ARC:
    case XN_MOVE_HELIX:
    case XN_MOVE_TROCHOID:
    case XN_MOVE_DRILL:
        return true;
    default:
        return false;
    }
}

/// 三分量是否全有限（**第三类浮点入参**守卫；D-94 / D-98）。
///
/// @param v 三维向量
/// @return 非 0 = 全有限
static inline bool sVec3Finite(const XnVec3& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

/// 越界判定：刀刃包络越出毛坯 XY 包络 / 刀尖穿出毛坯底面。
///
/// **判据（与 `Sim.h` rev3 的头注一一对应）**：
///   ① **刀刃包络** = 以刀尖为中心、半径 `r = 刃径/2` 的圆盘（在 XY 平面上的
///      投影）；**越出毛坯 XY 包络** ⇔
///      `pt.x - r < bbMin.x` ∨ `pt.x + r > bbMax.x` ∨
///      `pt.y - r < bbMin.y` ∨ `pt.y + r > bbMax.y`；
///   ② **刀尖穿出毛坯底面** ⇔ `pt.z < bbMin.z`。
///
/// **比较方向**：一律**严格不等号** ⇒ **贴边不算越界**（`pt.x + r == bbMax.x`
/// **不**命中）——刀刃恰好落在毛坯边界上是**正常加工状态**，不是过切。
///
/// **越界深度（mm，**非负**）**：① 取四侧越界量（刀刃包络超出该侧面的量）的
/// **最大者**；② = `bbMin.z - pt.z`。两类同时成立时取**更深**者（相等时取 ①
/// ⇒ 顺序固定 ⇒ **确定性**）。
///
/// **命中位置**（工件系，mm）：① = 刀刃包络在该越界方向上的**极值点**（落在
/// 圆周上，即真正越界的那点刃口）；② = 刀尖本身。
///
/// @param pt    刀尖（工件系，mm）
/// @param r     刀刃包络半径（mm；> 0）
/// @param bbMin 毛坯包围盒最小角（工件系，mm）
/// @param bbMax 毛坯包围盒最大角（工件系，mm）
/// @param out   接收命中位置与深度（**仅在返回非 0 时被写**）
/// @return 非 0 = 该 Move 越界（过切）
static inline bool sJudgeGouge(const XnVec3& pt, double r, const XnVec3& bbMin, const XnVec3& bbMax,
                 XnSimHit* out)
{
    // 四侧越界量（> 0 才算越界 ⇒ 贴边不算）
    const double over[4] = {
        bbMin.x - (pt.x - r),   // −X 侧
        (pt.x + r) - bbMax.x,   // +X 侧
        bbMin.y - (pt.y - r),   // −Y 侧
        (pt.y + r) - bbMax.y    // +Y 侧
    };
    int32_t side = -1;
    double best = 0.0;
    for (int32_t k = 0; k < 4; ++k) {
        if (over[k] > best) {   // 严格大于 ⇒ 并列时取**先出现**者（确定性）
            best = over[k];
            side = k;
        }
    }
    const double below = bbMin.z - pt.z;   // > 0 ⇒ 刀尖穿出毛坯底面
    if (side < 0 && !(below > 0.0)) {
        return false;                        // 未越界（**贴边也不算**）
    }
    if (side < 0) {
        // **只有**底面穿出（无 XY 侧越界）⇒ 命中位置 = 刀尖（穿出点）
        out->pt = pt;
        out->depth = below;
        return true;
    }
    if (below > best) {
        // 底面穿出更深 ⇒ 命中位置 = 刀尖（穿出点）
        out->pt = pt;
        out->depth = below;
        return true;
    }
    XnVec3 hitPt = pt;
    if (side == 0) {
        hitPt.x = pt.x - r;
    } else if (side == 1) {
        hitPt.x = pt.x + r;
    } else if (side == 2) {
        hitPt.y = pt.y - r;
    } else {
        hitPt.y = pt.y + r;
    }
    out->pt = hitPt;
    out->depth = best;
    return true;
}

// ═══════════════════════════════════════════════════════════════════════════
// 逐工位过切内核（W123）：**每工位一份**包络与刃径 ⇒ "全检语义"**可兑现**
// ═══════════════════════════════════════════════════════════════════════════
//
// **为什么另起一套内核**（不改 `sRunGougeStock`）：旧内核的判据**只有一份**包络与
// **一把**刀 ⇒ 多工位下**无法**保证各工位段都判过 ⇒ 覆盖位**恒不置位**（W112-A
// 的"全检语义"）⇒ **功能未兑现**。⇒ 新增**逐工位**内核：每个工位段用**它自己
// 的**毛坯包络与刃径判。**旧内核 `sRunGougeStock` 一个字节未动** ⇒ 旧入口
// `XnSim_CheckGougeEx` 的行为**逐字段不变**。

/// 逐工位的判定上下文（**内部形态**；不进入公共 ABI）。
struct XnGougeStationCtx {
    XnVec3 bbMin;      ///< 该工位的毛坯包围盒最小角（工件系，mm）
    XnVec3 bbMax;      ///< 该工位的毛坯包围盒最大角（工件系，mm）
    double  r;         ///< 该工位的刀刃包络半径（mm；= 刃径/2）
    double  maxGouge;  ///< 该工位**已写入**命中的最大深度（mm）
    int32_t judged;    ///< 1 = 该工位有真实包络与刃径（**已判**）
    int32_t nGouge;    ///< 该工位**已写入**的命中数
};

/// 逐工位内核的产物（**内部形态**；不进入公共 ABI）。
struct XnGougeStationsOutcome {
    int32_t nTotal;    ///< 命中总数（**不因容量截断**）
    int32_t nWritten;  ///< 实际写入条数
    double  maxDepth;  ///< 最大越界深度（mm；**只覆盖已写入**的条目）
    int32_t truncated; ///< 非 0 = 命中数超出容量（截断）
    int32_t nUnjudged; ///< 未判工位数（缺包络或缺刀）
};

/// 预检遍 ①：数工位（IR 里的 `XN_LINK_STATION` 标记数）+ 校验 Move 可取与坐标有限。
///
/// **不写任何东西**（计数落在局部变量里 ⇒ 预检遍**一个字节都不写** ⇒ 失败路径
/// 调用方出参**逐字节未改写**）。
///
/// @param tp     刀路（只读）
/// @param nMark  接收工位数（标记数）
/// @return `XN_OK`；Move 取不到 ⇒ 如实上报；**切削类** Move 的刀尖坐标非有限 ⇒
///         `XN_BAD_PARAM`（比较式判据遇非有限**恒假** ⇒ **静默漏报** ⇒ D-98 方向）
static inline XnStatus sCountStations(const XnToolpath* tp, int32_t* nMark)
{
    if (tp == nullptr || nMark == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t n = XnToolpath_Count(tp);
    int32_t count = 0;   // 工位数（`XN_LINK_STATION` 标记数；**只读不写**）
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus st = XnToolpath_At(tp, i, &mv);
        if (st != XN_OK || mv == nullptr) {
            return (st != XN_OK) ? st : XN_BAD_PARAM;
        }
        /* **工位/换面标记计数**（D-149）：**按位取值**（D-109 ③）——`link` 是公共
           枚举、宿主**可以**构造越界值 ⇒ 直读枚举值**一读即 UB** ⇒ 按整数值判
           （与 `src/Post/Post.cpp` 的同款读法）。计数**按索引升序**遍历 ⇒ 与遍历
           顺序无关（P6 确定性）。*/
        if (xn_sim_station::IsStationMark(mv)) {
            ++count;
        }
        if (sIsGougeJudged(mv->kind) && !sVec3Finite(mv->pt)) {
            // 刀尖非有限 ⇒ 比较式判据**恒假** ⇒ **静默漏报**（D-98 的方向
            // 判据：漏报 = 过切）⇒ 显式报错（**不夹值、不静默跳过**）。
            // ⚠️ **纵深防御**：IR 写入门（`XnToolpath_Push`，D-64）已先拒
            // **非有限的 Move 浮点字段** ⇒ 经公共 API **不可达**本判据。
            return XN_BAD_PARAM;
        }
    }
    *nMark = count;
    return XN_OK;
}

/// 预检遍 ②：逐工位输入的**校验与取数**（**不写调用方出参**）。
///
/// **逐工位取数**（每工位**各自**的毛坯包络与刃径）⇒ 判定遍才能"各判各的"。
/// **缺资料不报错**：缺包络或缺刀 ⇒ 该工位 `judged = 0`（**不判**）⇒ 由调用遍
/// 计入 `nSkipped` 并让覆盖位**不置位**（D-18：覆盖位被置位 ⟺ 该检查确实执行过）。
/// **不自动修正**：**不借用**邻工位的包络、不拿别的工位的刀顶替。
///
/// @param part      分区号
/// @param stations  逐工位输入数组
/// @param nStations 工位数
/// @param ctx       接收每工位的上下文（**已判**的工位填包络与刃径）
/// @return `XN_OK`；`structSize` 不符 / `station` 与下标不匹配 ⇒ `XN_BAD_PARAM`；
///         刀具句柄属其它分区 ⇒ `XN_WRONG_PARTITION`；句柄悬空 ⇒ 如实上报；
///         刃径非法（`<= 0` 或非有限）或包络非有限 ⇒ `XN_BAD_PARAM`
static inline XnStatus sPrepareStations(int32_t part, const XnGougeStation* stations, int32_t nStations,
                           XnGougeStationCtx* ctx)
{
    if (stations == nullptr && nStations > 0) {
        return XN_BAD_PARAM;
    }
    if (nStations > 0 && ctx == nullptr) {
        return XN_BAD_PARAM;
    }
    for (int32_t k = 0; k < nStations; ++k) {
        if (stations[k].structSize != static_cast<int32_t>(sizeof(XnGougeStation))) {
            return XN_BAD_PARAM;
        }
        if (stations[k].station != k) {
            // 工位号与下标不匹配 ⇒ **不裁剪、不投影、不静默忽略**（照实报错）。
            return XN_BAD_PARAM;
        }
        if (stations[k].stock == nullptr || stations[k].tool == XN_HANDLE_NULL) {
            ctx[k].judged = 0;   // 缺包络或缺刀 ⇒ 该工位**不判**
            continue;
        }
        if (XN_HANDLE_PARTITION(stations[k].tool) != part) {
            // 跨分区引用（与 `XnSim_CheckGougeEx` **同款纪律**）：拿到的刀径**不是
            // 调用方以为的那把刀** ⇒ 显式拒绝（不静默替它判）。
            return XN_WRONG_PARTITION;
        }
        XnTool toolData = {};
        const XnStatus stTool = XnTool_Ask(stations[k].tool, &toolData);
        if (stTool != XN_OK) {
            return stTool;   // 句柄悬空：如实上报，不改写调用方出参
        }
        if (!std::isfinite(toolData.dia) || !(toolData.dia > 0.0)) {
            return XN_BAD_PARAM;   // 刃径 ⇒ 包络半径无来源 ⇒ 不判（但**不夹值**）
        }
        XnStockModelInfo info = {};
        info.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
        const XnStatus stInfo = XnStockQuery_Info(stations[k].stock, &info);
        if (stInfo != XN_OK) {
            return stInfo;
        }
        // 有限性守卫：`XnStockQuery_Info` 已拒非有限包围盒（W82 / rev6），此处
        // **再挡一层**（本层自己拿它做算术 ⇒ 判据遇 NaN 恒假 ⇒ 静默漏报）。
        if (!sVec3Finite(info.bbMin) || !sVec3Finite(info.bbMax)) {
            return XN_BAD_PARAM;
        }
        ctx[k].bbMin = info.bbMin;
        ctx[k].bbMax = info.bbMax;
        ctx[k].r = toolData.dia * 0.5;
        ctx[k].judged = 1;
    }
    return XN_OK;
}

/// 判定遍：逐 Move 判越界（**每条 Move 用它所属工位的包络与刃径**）。
///
/// **工位归属**：IR 里的 `XN_LINK_STATION` 标记**按索引升序**出现 ⇒ 第 j 个标记
/// **开启**第 j 个工位（0 起）⇒ **n 个标记 = n 个工位**；**第一个标记之前的那段
/// 刀位归第 0 工位**（L8 给那一段的工位号**标签**是 −1，**归属**归第 0 工位）
/// ⇒ 刀路里的**每一条**切削 Move 都**有且只有一个**主人 ⇒ "全检"**不会**留下
/// **没判**的刀位。
///
/// **两遍扫描的判定遍**：**此后不再失败** ⇒ 命中缓冲**不会被半写**。
/// **遍历按 Move 序号升序**（P6：结果与串行**逐位一致**）⇒ 命中也按序号升序产出。
///
/// @param tp       刀路（只读）
/// @param ctx      每工位的上下文（**已判**的工位带包络与刃径；**已判**标志与命中
///                 计数**就地**回填）
/// @param nStations 工位数
/// @param hitsBuf  命中缓冲（可空 = 只计数不落笔）
/// @param capHits  命中缓冲容量
/// @param out      接收产物
/// @return `XN_OK`（判定遍**不再失败**）
static inline XnStatus sJudgeStations(const XnToolpath* tp, XnGougeStationCtx* ctx, int32_t nStations,
                         XnSimHit* hitsBuf, int32_t capHits, XnGougeStationsOutcome* out)
{
    if (tp == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t n = XnToolpath_Count(tp);
    XnGougeStationsOutcome oc;
    oc.nTotal = 0;
    oc.nWritten = 0;
    oc.maxDepth = 0.0;
    oc.truncated = 0;
    oc.nUnjudged = 0;
    for (int32_t k = 0; k < nStations; ++k) {
        if (ctx[k].judged == 0) {
            oc.nUnjudged += 1;   // 缺包络或缺刀 ⇒ 该工位**未判**
        }
    }
    int32_t cur = -1;   // 当前工位号（−1 = 还在第一个标记之前）
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        if (XnToolpath_At(tp, i, &mv) != XN_OK || mv == nullptr) {
            continue;   // 预检已证可取 ⇒ **不可达**；此处不返回错误（避免半写）
        }
        if (xn_sim_station::IsStationMark(mv)) {
            ++cur;      // 标记**开启**下一个工位（0 起；标记**本身**属该工位）
        }
        const int32_t owner = xn_sim_station::OwnerOf(cur);   // 标记之前的那段归第 0 工位
        if (owner >= nStations) {
            continue;   // 无此工位（刀路无标记 ⇒ 无工位可判）
        }
        if (!sIsGougeJudged(mv->kind)) {
            continue;   // 快移 / 停留 / 进退刀 / 刀轴渐变：**不判**
        }
        if (ctx[owner].judged == 0) {
            continue;   // 该工位缺包络或缺刀 ⇒ **不判**（且**不借用**邻工位的包络）
        }
        XnSimHit hit = {};
        if (!sJudgeGouge(mv->pt, ctx[owner].r, ctx[owner].bbMin, ctx[owner].bbMax, &hit)) {
            continue;
        }
        hit.target = XN_SIM_STOCK;        // 命中对象：**毛坯**（越出毛坯边界）
        hit.kind = XN_HIT_CUTTING_EDGE;   // 命中部位：**切削刃口**
        hit.moveIndex = i;                // 可审计性：**整条 IR 里的 Move 序号**
        oc.nTotal += 1;
        if (oc.nWritten < capHits && hitsBuf != nullptr) {
            hitsBuf[oc.nWritten] = hit;
            oc.nWritten += 1;
            if (hit.depth > oc.maxDepth) {
                oc.maxDepth = hit.depth;  // 只覆盖**已写入**的条目（同 `Report.cpp`）
            }
            ctx[owner].nGouge += 1;       // **逐工位**计数（只计已写入的）
            if (hit.depth > ctx[owner].maxGouge) {
                ctx[owner].maxGouge = hit.depth;
            }
        }
    }
    oc.truncated = (oc.nTotal > oc.nWritten) ? 1 : 0;
    *out = oc;
    return XN_OK;
}

// ── 夹具来源（**工序上下文 ⇒ 工序 ⇒ 组 ⇒ Setup ⇒ `XnFixture`**）─────────────
//
// **为什么要有这一段**：夹具是**装夹**的属性（L5 `XnSetup.fixture`），而碰撞判定
// 在 L9 ⇒ 取夹具的**唯一**路径是"从工序上下文回溯到 Setup"——**与刀具从工序取
// 同源**（门面的刀具同样取自 `req->op` ⇒ 不另造第二套"来源"机制）。
//
// **判据只允许有一份**（本文件纪律）：`op → 工序 → 组 → Setup` 的回溯**只有这份
// 实现**；门面（`src/Sim/Sim.cpp`）与直调入口（`src/Sim/Clash.cpp`）**共用它**
// ⇒ 不可能分叉（同款纪律：`src/Sim/SegmentLength.h` / `CutKind.h` / `StationIndex.h`）。
//
// **`XnFixture.active` 的语义（首次被消费）**：非 0 = 夹具**参与**碰撞检查；
// 0 = 夹具**不参与** ⇒ 此时夹具**不在请求集内**（`targets` 的夹具位**不置**）
// ⇒ 与门面既有口径**同款**（`checkHolder` 关闭 ⇒ 该检查不在请求集内 ⇒ 不计入
// `nSkipped`；否则"用户关了检查却被告知报告不完整"是**误披露**）。
//
// **`XnFixture.solid` = 夹具实体句柄（0 表示无）**：它**就是** `opts->fixture`
// 要传的令牌（`Clash.h`：`XnSimClashOpts.fixture` = 夹具句柄；后端自己解析）。

/// 夹具来源的解析结果（**内部形态**；不进公共 ABI）。
typedef struct XnSimFixtureSrc {
    XnHandle token;      ///< 夹具令牌（= `XnFixture.solid`；0 = 无实体）
    double   clearance;  ///< 最小允许间隙（mm；三轴取**最紧的一轴**）
    int32_t  requested;  ///< 非 0 = 夹具**被请求**参与检测（`XnFixture.active` 非 0）
} XnSimFixtureSrc;

/**
 * @brief 解析夹具来源（工序 → 组 → Setup → `XnFixture`）。
 * @param[in]  op  工序句柄（可空 = 无工序上下文 ⇒ 无夹具）。
 * @param[out] out 接收解析结果（必填）。
 * @return `XN_OK` 成功；`XN_BAD_PARAM` 出参为空；句柄悬空 ⇒ **原样传播**
 *         （`XN_STALE_HANDLE`；不归一为 `XN_BAD_PARAM`）。
 * @note **失败不改写调用方出参**：回溯途中**句柄悬空** ⇒ **原样上抛** ⇒ `*out`
 *       **未被写**（保持调用方给的值）。
 */
static inline XnStatus sResolveFixtureSource(XnHandle op, XnSimFixtureSrc* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (op == XN_HANDLE_NULL) {
        // 无工序上下文 ⇒ 无装夹 ⇒ 无夹具（**不请求** ⇒ 不算"未检"）
        out->token = XN_HANDLE_NULL;
        out->clearance = 0.0;
        out->requested = 0;
        return XN_OK;
    }
    XnOperation opAttr = {};
    const XnStatus stOp = XnOperation_Ask(op, &opAttr);
    if (stOp != XN_OK) {
        return stOp;  // 句柄悬空：原样传播
    }
    if (opAttr.group == XN_HANDLE_NULL) {
        out->token = XN_HANDLE_NULL;
        out->clearance = 0.0;
        out->requested = 0;
        return XN_OK;  // 工序未挂组 ⇒ 无 Setup ⇒ 无夹具
    }
    XnGroup grp = {};
    const XnStatus stGrp = XnGroup_Ask(opAttr.group, &grp);
    if (stGrp != XN_OK) {
        return stGrp;
    }
    if (grp.setup == XN_HANDLE_NULL) {
        out->token = XN_HANDLE_NULL;
        out->clearance = 0.0;
        out->requested = 0;
        return XN_OK;  // 组未挂 Setup ⇒ 无夹具
    }
    XnSetup setup = {};
    const XnStatus stSetup = XnSetup_Ask(grp.setup, &setup);
    if (stSetup != XN_OK) {
        return stSetup;
    }
    if (setup.fixture.active == 0) {
        out->token = XN_HANDLE_NULL;
        out->clearance = 0.0;
        out->requested = 0;
        return XN_OK;  // ★ 夹具**不在场** ⇒ 不参与（且不在请求集内）
    }
    // 夹具**在场** ⇒ 被请求参与检测。**实体句柄为空**时仍算"被请求"（用户确实
    // 配了夹具，只是几何没建模）⇒ 该情形由碰撞层如实披露"夹具未检"。
    out->token = setup.fixture.solid;
    out->requested = 1;
    // 三轴间隙 → 标量：取**最紧的一轴**（保守方向：只多报不漏报）。
    // 非有限 / 负值 ⇒ 归 0（= 头文件口径"0 = 用夹具自带间隙"）。
    const XnVec3 cl = setup.fixture.clearance;
    double tight = cl.x;
    if (cl.y < tight) {
        tight = cl.y;
    }
    if (cl.z < tight) {
        tight = cl.z;
    }
    out->clearance = (std::isfinite(tight) && tight > 0.0) ? tight : 0.0;
    return XN_OK;
}

/// 夹具「**被请求 ＋ 无实体**」的判据（**单一真相源**；方案 D2）。
///
/// ★ **语义**：夹具**被请求**参与碰撞检查（`XnFixture.active != 0`）**且**
/// **无实体**（`XnFixture.solid == XN_HANDLE_NULL`）⇒ 夹具这一项**未执行**
/// （碰撞层不查询夹具目标 ⇒ 覆盖位 `XN_CLASHCOV_FIXTURE` **不置位**）
/// ⇒ ⇒ 门面**如实计入 `rep.nSkipped`**（**项**，不是工位数）⇒ 报告被标注为
/// "不完整" ⇒ 调用方不会把"夹具没检"读成"检过且干净"（D-18）。
///
/// ★ **反向口径（未请求 ⇒ 不计入）**：夹具**未请求**（`active == 0` ⇒ 夹具**不在
/// 请求集内**）⇒ **不计入** `nSkipped`——否则"用户关了检查"却被告知"报告不完整"
/// 那是**误披露**（与门面既有 `checkHolder` 口径**同款**）。
///
/// ★ **零公共面改动**：不新增字段、不改枚举、不动 ABI ⇒ **零 ABI 漂移**。
/// ★ **不塞进 `skips[]`**：那是**组件**维度（`XnSimHitKind`）⇒ 塞进去**会说谎**
/// （刃口 / 刀柄对工件 / 毛坯的检测**照做**了）。
///
/// @param fs 夹具来源解析结果（可空 = 无来源 ⇒ 不计入）
/// @return 非 0 = 夹具**被请求但无实体**
static inline bool sFixtureRequestedAbsent(const XnSimFixtureSrc* fs)
{
    return fs != nullptr && fs->requested != 0 && fs->token == XN_HANDLE_NULL;
}

/// 夹具目标「**被请求 ＋ 无实体令牌**」的判据（**单一真相源**；**选项级**）。
///
/// ★ **与缺省表同源**：`sClashDefaultOpts` 把夹具**来源**接上之后，"夹具**被请求**"
/// 由 `targets` 的夹具位表达、"夹具**实体在不在**"由 `opts->fixture` 表达 ⇒ 二者
/// 合起来就是"夹具检不了"的**充要条件**。
///
/// ★ **与 `sFixtureRequestedAbsent` 的分工**（**同一概念、两级输入**）：
/// · 本判据是**选项级**——直调入口 `XnSimClash_Check` 的调用方**自己**写
///   `opts->targets` 与 `opts->fixture`（**没有**来源可解析）⇒ 本判据是那一侧
///   **唯一**可用的判据；
/// · `sFixtureRequestedAbsent` 是**来源级**——门面级入口 `XnSim_RunClash` 手里有
///   XnSimFixtureSrc（**层内类型** ⇒ 不加反引号：L013 的符号表只收 `include/`
///   的公共面 ⇒ 反引号包裹层内类型名会被判成"悬挂引用"）⇒ 用它把"被请求但无实体"
///   **如实计入 `rep.nSkipped`**（D2）。
/// 在"门面装配出的选项"上两者**同值**（`sClashDefaultOpts` 只在 `requested == 0`
/// 时清掉夹具位，且 `opts->fixture` 恒取 `fs->token`）⇒ **不可能分叉**。
///
/// ⚠️ **本判据只产出一个事实**（"夹具未检"）：覆盖位 `XN_CLASHCOV_FIXTURE`
/// **不置位** ⇒ 调用方读得到"未检"（D-18）。
///
/// @param o 碰撞选项（可空 = 无选项 ⇒ 不成立）
/// @return 非 0 = 夹具**被请求但无实体**
static inline bool sClashFixtureUnavailable(const XnSimClashOpts* o)
{
    return o != nullptr
        && (o->targets & XN_CLASHTGT_FIXTURE) != 0u
        && o->fixture == XN_HANDLE_NULL;
}

// ── 碰撞缺省表（**单一真相源**；门面与 `Clash.cpp` 共用）─────────────────────
//
// **为什么抽到这里**（Q-04b / R4）：碰撞的缺省表（组件 / 检测对象 / 段范围 /
// 跳过策略 / 缓冲 …）原先**只写在** `src/Sim/Clash.cpp` 的选项归一段里
// ⇒ 门面级碰撞入口（`XnSim_RunClash`）若**另抄一份**，那就是**两份真相**
// ⇒ 迟早分叉（且分叉后"直调"与"走门面"检出的东西不一样 ⇒ 不可审计）。
// ⇒ 本助手是**唯一**的实现：`Clash.cpp` 的"选项为空 ⇒ 取缺省"分支与门面的
// 装配**共用它** ⇒ **不可能**分叉（同款机制：`src/Sim/SegmentLength.h` /
// `src/Sim/CutKind.h` / `src/Sim/StationIndex.h`）。
//
// **字段清单与取值逐条照抄自 `Clash.cpp` 的既有缺省段**（一字未改 ⇒ 直调路径
// 的行为**逐位不变**）。
//
// ★ **rev2：夹具来源接上**——`fs` 非空 ⇒ 夹具三槽（`fixture` / `clearance` /
// `targets` 的夹具位）按**解析出来的来源**填；`fs` 为空（直调入口无工序上下文）
// ⇒ **一字不动**地保持缺省（`fixture = 0` / `clearance = 0` / 夹具位在掩码内）
// ⇒ **直调路径逐位不变**。
static inline void sClashDefaultOpts(XnSimClashOpts* o, const XnSimFixtureSrc* fs)
{
    if (o == nullptr) {
        return;
    }
    o->structSize = static_cast<int32_t>(sizeof(XnSimClashOpts));
    o->components = XN_CLASHCMP_ALL;
    o->targets = XN_CLASHTGT_ALL;
    o->segScope = XN_CLASHSEG_NONCUT;
    o->skipNoJoint = 1;
    o->pad0 = 0;
    o->clearance = 0.0;
    o->mach = XN_HANDLE_NULL;
    o->fixture = XN_HANDLE_NULL;
    o->tool = XN_HANDLE_NULL;
    o->backend = nullptr;
    o->head = nullptr;
    o->hits = nullptr;
    o->capHits = 0;
    o->pad1 = 0;
    // ── 夹具三槽（**来源单一**：解析结果由本表唯一定义处消费）──────────────
    if (fs != nullptr) {
        o->fixture = fs->token;
        o->clearance = fs->clearance;
        if (fs->requested == 0) {
            // 夹具**不在场** ⇒ 该检查**不在请求集内** ⇒ 不计"未执行"
            // （与门面既有 `checkHolder` 口径同款：用户关了检查就不误报不完整）。
            o->targets = o->targets & ~static_cast<uint32_t>(XN_CLASHTGT_FIXTURE);
        }
    }
}

}  // namespace xn_sim_facade

#endif /* XN_SRC_SIM_SIMFACADE_H */
