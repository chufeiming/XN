/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Time.cpp
 *  模块:   sim（L9 仿真与验证） / time（工时与节拍）
 *  职责:   切削 / 空切 / 快移 / 换刀 / 定向 / 定位稳定六段工时链的核算与恒线速进给反算
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **工时是报价与排程的输入，不是事后统计**（10 篇 §1）。故本层把工时拆成
 *      可逐段核对的链：切削（含空切）+ 换刀 + 定向 + 快移 + 定位稳定。少算一段
 *      不会让程序跑错，但会让报价系统性偏低——而报价偏低的代价要到车间才结算。
 *
 *      **本层是真做，不是桩**：工时链全部由刀路 IR 的事件与长度、机床的限位与
 *      稳定时间、刀具与主轴的封顶参数**算出来**，不依赖任何真实几何 ⇒ XK 未
 *      接入**不影响**本层的可用性。（与 `Sim.cpp` / `Clash.cpp` 的诚实桩口径
 *      不同：那两个入口缺的是**几何判定**能力，工时链不缺。）
 *
 *      **恒线速段的实际进给必须反算，不能用名义进给**（10 篇 §6）。恒线速指令
 *      的名义进给按**请求转速**算出，而请求转速可能被 `rpmMax`（刀具策略上限或
 *      机床主轴上限）封顶；封顶后机床实际跑的是更低的转速、更低的进给，若仍按
 *      名义进给算时间，**该段工时被系统性低估**——低估幅度与封顶比例成正比。
 *      故本层把"实际进给"做成**独立可测的纯函数**（`XnSimTime_EffectiveFeed`），
 *      并给出被封顶的 Move 计数（`nSpeedCapped`）——低估值必须可被看见。
 *
 *      **空切判定的权威在材料模块，本层只提供接缝**：是否切到材料要问体素场，
 *      而体素场由去除 / 材料模块拥有。故本层以回调（`XnSimAirCutProbe`）接入，
 *      **不**反向依赖材料模块——依赖方向只向下，且两个模块可以各自独立落地。
 *      回调为空时本层**不区分**空切（全部计入切削段），**不得**因此报错。
 *
 *      **检出问题 ≠ 执行失败**：本层不产出任何问题分类，只产出工时数字；"空切"
 *      在本层是**工时链的一个分段**，不是错误码（10 篇 §6 的空切/切削分列口径）。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **`capped` 的口径歧义**：`Time.h` 的 @note 写"capped 置位 ⟺ f < f_nom"，
 *         而同头的结构体字段写"**因封顶而降速**的 Move 数"。二者只在"进给倍率
 *         < 1"时分歧（倍率缩小也会让 f < f_nom，但与封顶无关）。本实现取**后者**：
 *         `capped` ⟺ 恒线速封顶把进给压低（**进给倍率不参与该判定**）。理由：
 *         门面 `XnSimReport.nSpeedCapped` 的语义是"因主轴转速封顶导致进给被
 *         下调"，且与 W23b 的 `Sim.cpp` 同口径——两个模块对同一批 Move 必须给
 *         同一答案。待裁：把 `Time.h` 的 @note 写死为"封顶前/后"口径。
 *      ② **进给 / 快移倍率的缺省来源歧义**：`XnMachine.feedOverride` /
 *         `rapidOverride` 的字段注释是"倍率**上限**"，而 `Time.h` 的选项注释是
 *         "0 = 用机床默认"——"上限"与"默认值"不是一回事。本实现取"选项优先，
 *         为 0 时取机床值，机床值也 <= 0 时取 1.0"，并把机床值当**倍率因子**
 *         用（而非上限裁剪）。待裁：写死机床字段的语义。
 *      ③ **钻孔段是否计入切削由开关决定**：`countDrillAsCut` 为 0 时钻孔段
 *         **不计入** `nCutMoves` / `cutLength` / `cutTimeSec`（但 `nDrillMoves`
 *         仍如实给出）。本实现让"切削 Move 数"与"贡献切削长度的 Move 集合"
 *         **恒等**，避免出现"计数算作切削、长度却不计"的错账。
 *      ④ **换刀 / 定向时间无机床字段**：`XnMachine` / `XnAtc` 没有换刀时间与
 *         定向时间字段（01 篇 §11 缺口清单）⇒ 由 `opts->toolChangeSec` /
 *         `opts->orientSec` 提供，缺省 0（**不计**）。此时 `nToolChanges` 仍
 *         如实给出次数——**不得**把 0 读成"不换刀"。
 *      ⑤ **弧长取近似**：圆弧段长按"半径 × 方位角小角差"算（整圆取 2π），
 *         摆线段取弦长（IR 未携带摆线幅度）。这是 10 篇 §2 "统计量对离散误差
 *         不敏感"的授权口径；`Sim.cpp` 的门面时间轴用**同一套**算法，两处
 *         必须给出同一个数。
 *      ⑥ **段长辅助函数与 `Sim.cpp` 重复**：L9 内部无共享私有头的机制（公共头
 *         冻结，私有头不在本组归属内）⇒ 本文件复制了同一套段长/弧长算法。
 *         两处必须逐位一致；改动其一必须同步另一（登记待裁：把段长算法提到
 *         L9 的公共头或一个内部头）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、tool/tool、machine/machine、
 *           motion/toolpath、sim/sim、sim/time
 *  导出:   XnSimTime_EffectiveFeed、XnSimTime_Compute
 *  不变量: `totalTimeSec` == 切削（含空切）+ 换刀 + 定向 + 快移 + 定位稳定；
 *          `materialCutTimeSec` + `airCutTimeSec` == `cutTimeSec`；
 *          切削与空切的 Move 数之和 == 参与判读的 Move 数；
 *          实际进给恒 > 0 当且仅当该 Move 参与切削；遍历按 Move 序号升序
 *  线程:   ctx-confined（只读刀路；结果与串行逐位一致，见 P6）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（L9 仿真实现组：工时链核算 / 恒线速进给反算）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Time.h"

#include <math.h>

namespace {

// ── 常量 ────────────────────────────────────────────────────────────────────
constexpr double kPi = 3.14159265358979323846;       ///< π
constexpr double kTwoPi = 6.28318530717958647692;     ///< 2π
constexpr double kRadToDeg = 57.29577951308232087680; ///< 弧度 → 度
constexpr double kDegToRad = 0.01745329251994329577;  ///< 度 → 弧度
constexpr double kLenEps = 1.0e-9;                    ///< 段长判零容差（mm）
constexpr double kTimeEps = 1.0e-12;                  ///< 时间判零容差（s）
constexpr double kMinToSec = 60.0;                    ///< 分钟 → 秒

// ── 该 Move 是否为**切削类**（参与切削工时与空切判读）────────────────────────
//
// 口径：**排除** RAPID（快移不是切削）、DWELL（无运动）、ARC_MORPH（只动刀轴
// 不动刀尖）。LEAD_IN / LEAD_OUT 计入（`Time.h` 的 `nCutMoves` 明写含之），
// DRILL 计入（是否计入工时另由 `countDrillAsCut` 开关控制）。
bool sIsCutKind(XnMoveKind kind)
{
    switch (kind) {
    case XN_MOVE_FEED:
    case XN_MOVE_ARC:
    case XN_MOVE_HELIX:
    case XN_MOVE_TROCHOID:
    case XN_MOVE_LEAD_IN:
    case XN_MOVE_LEAD_OUT:
    case XN_MOVE_DRILL:
        return true;
    default:
        return false;
    }
}

// ── 两点距离 ────────────────────────────────────────────────────────────────
double sDist(const XnVec3& a, const XnVec3& b)
{
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

// ── 绕圆心的方位角（度）：取值域 [0, 360) ───────────────────────────────────
double sAzimuthDeg(const XnVec3& p, const XnVec3& center)
{
    const double a = atan2(p.y - center.y, p.x - center.x) * kRadToDeg;
    return (a < 0.0) ? (a + 360.0) : a;
}

// ── 圆弧类段长：radius × |Δθ|（带符号小角差；整圆取 2π）────────────────────
double sArcLength(const XnMove* mv, const XnVec3& prev)
{
    if (mv->arcFull != 0) {
        return mv->radius * kTwoPi;
    }
    double d = sAzimuthDeg(mv->pt, mv->center) - sAzimuthDeg(prev, mv->center);
    if (d > 180.0) {
        d -= 360.0;
    } else if (d < -180.0) {
        d += 360.0;
    }
    return mv->radius * fabs(d) * kDegToRad;
}

// ── 段长：自上一 Move 的刀尖到本 Move 刀尖（首段无起点，长度记 0）──────────
double sSegmentLength(const XnMove* prev, const XnMove* mv)
{
    if (prev == nullptr) {
        return 0.0;
    }
    switch (mv->kind) {
    case XN_MOVE_ARC:
    case XN_MOVE_HELIX:
        return sArcLength(mv, prev->pt);
    case XN_MOVE_TROCHOID:
        return sDist(prev->pt, mv->pt);  // 摆线段取弦长（IR 未携带摆线幅度）
    case XN_MOVE_DWELL:
    case XN_MOVE_ARC_MORPH:
        return 0.0;                      // 无位移
    default:
        return sDist(prev->pt, mv->pt);
    }
}

// ── 快移速率：机床 `limit.rapidMax` 的**各线性轴最小值**（保守取值）────────
//
// 无机床（或机床无有效快移限位）时返回 0 —— 调用方据此判定"快移工时不可算"，
// **不用任何假定的快移速度糊一个数出来**（与 `Sim.cpp` 同口径）。
double sRapidRate(const XnMachine* mach)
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

// ── 把一条空切记录并入"最严重前 N 条"（按长度降序；同长保留先到者）──────────
//
// 确定性：插入位置由长度**严格大于**决定 ⇒ 同长时先到者留在前面，遍历序变化
// 不会改出不同的表（见 P6）。
void sInsertTopAir(XnSimTimeIssue* top, int32_t* nTop, const XnSimTimeIssue& rec)
{
    const int32_t cap = XN_SIM_TIME_TOP_AIR_MAX;
    int32_t n = *nTop;
    if (n >= cap) {
        if (!(rec.magnitude > top[n - 1].magnitude)) {
            return;  // 不比最差的一条更严重 ⇒ 丢弃（同长保留先到者）
        }
        n = cap - 1;  // 挤出最差的一条
    }
    int32_t pos = n;
    while (pos > 0 && rec.magnitude > top[pos - 1].magnitude) {
        top[pos] = top[pos - 1];
        --pos;
    }
    top[pos] = rec;
    *nTop = n + 1;
}

}  // namespace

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
 *        `capped` 置位 ⟺ **恒线速封顶把进给压低**（即 `f_rpm < f_nom`）。
 *        **进给倍率不参与该判定**——倍率缩小与"封顶"是两件事，混在一起会让
 *        `nSpeedCapped` 谎报"因主轴封顶降速"（口径说明见本文件头缺口 ①）。
 * @note `mv->rpm <= 0` 时无转速信息可反算，退化为名义进给且 `capped` 不置位；
 *       无刀具（`tool == nullptr`）时无刀径可反算，同样退化为名义进给。
 * @note 参与切削的 Move 口径：FEED / ARC / HELIX / TROCHOID / LEAD_IN /
 *       LEAD_OUT / DRILL；RAPID / DWELL / ARC_MORPH 返回 0。
 */
double XnSimTime_EffectiveFeed(const XnMove* mv, const XnTool* tool,
                               const XnSpindle* spindle, double feedOverride,
                               int32_t* capped)
{
    if (capped != nullptr) {
        *capped = 0;
    }
    if (mv == nullptr || !sIsCutKind(mv->kind)) {
        return 0.0;  // 不参与切削
    }
    const double fNom = mv->feed;
    if (fNom <= 0.0) {
        return 0.0;  // 无进给信息
    }
    double feed = fNom;
    if (mv->speedMode == XN_SPEED_SURFACE) {
        double cap = 0.0;
        if (mv->rpmMax > 0.0) {
            cap = mv->rpmMax;
        }
        if (spindle != nullptr && spindle->rpmMax > 0 &&
            (cap <= 0.0 || static_cast<double>(spindle->rpmMax) < cap)) {
            cap = static_cast<double>(spindle->rpmMax);
        }
        double n = mv->rpm;
        if (cap > 0.0 && n > cap) {
            n = cap;
        }
        if (n > 0.0 && tool != nullptr && tool->dia > 0.0) {
            const double fRpm = kPi * tool->dia * n / 1000.0;  // mm/min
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

/**
 * @brief 汇总一条刀路的工时链。[STABLE]
 * @param[in]  part 所属分区号（用于校验 `opts` 内句柄的分区归属）。
 * @param[in]  opts  选项（`structSize` 必须为 `sizeof(XnSimTimeOpts)`；可空 = 全部默认）。
 * @param[in]  tp   刀路（只读）。
 * @param[out] out  接收工时分解（`structSize` 必须为 `sizeof(XnSimTimeBreakdown)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_WRONG_PARTITION `opts` 内的机床 / 刀具句柄不属本分区。
 * @retval XN_STALE_HANDLE `opts` 内的机床 / 刀具句柄悬空。
 * @note **工时链的六段**：① 切削 = Σ(段长 / 实际进给)，其中空切单列；② 换刀 =
 *       `toolChangeSec` × 换刀次数（ATC）；③ 定向 = `orientSec` × 定向次数
 *       （机床 `spindle.orientable` 非 0 时定向次数 = 换刀次数）；④ 快移 =
 *       Σ(段长 / 快移速率)；⑤ 定位稳定 = `settleTimeMs` × 定位事件数
 *       （取自 `XnMachine.settleTimeMs`）；⑥ 合计 = ①+②+③+④+⑤。
 * @note **定位事件的来源**由 `settleOnRapid` / `settleOnLead` / `settleOnToolChange`
 *       三个开关分别控制（快移后 / LEAD 段后 / 换刀后），事件数落在
 *       `nSettleEvents`；机床无 `settleTimeMs`（或无机床）时该段工时为 0，
 *       **事件数仍如实给出**——不得读成"没有稳定事件"。
 * @note **换刀与定向时间是选项而非机床字段**：缺省为 0（**不计**），此时
 *       `nToolChanges` 仍如实给出次数，报告据此显示"换刀 N 次，换刀时间未计入"。
 * @note **快移速率的缺省取法**：`opts->rapidRateMmPerMin` 为 0 时，由机床
 *       `limit.rapidMax` 的**各线性轴最小值**推导（旋转轴单位为度/分，不参与）。
 *       取最小值是**保守**的：快移是多轴联动的合成速度，按最慢轴估只会让工时
 *       偏高，不会偏低。
 * @note **空切判别**由 `opts->airCut` 回调提供（权威在材料模块）；回调为空时
 *       **不区分**空切（全部计入切削段），**不报错**。
 * @note **检出问题 ≠ 执行失败**：本入口不产生任何问题分类，空切只是工时链的
 *       一个分段，**不**返回 `XN_SIM_FAULT`。
 */
XnStatus XnSimTime_Compute(int32_t part, const XnSimTimeOpts* opts,
                           const XnToolpath* tp, XnSimTimeBreakdown* out)
{
    if (tp == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnSimTimeBreakdown))) {
        return XN_BAD_PARAM;
    }

    // ── 选项归一（可空 = 全部默认）─────────────────────────────────────────
    XnSimTimeOpts o = {};
    if (opts != nullptr) {
        if (opts->structSize != static_cast<int32_t>(sizeof(XnSimTimeOpts))) {
            return XN_BAD_PARAM;
        }
        o = *opts;
    } else {
        o.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
        o.settleOnRapid = 1;        // 默认：快移后计一次定位稳定
        o.settleOnLead = 1;         // 默认：进退刀后计一次定位稳定
        o.settleOnToolChange = 0;   // 默认：换刀后不计
        o.countDrillAsCut = 1;      // 默认：钻孔段计入切削时间
        o.pad0 = 0;
        o.toolChangeSec = 0.0;
        o.orientSec = 0.0;
        o.rapidRateMmPerMin = 0.0;
        o.feedOverride = 0.0;
        o.rapidOverride = 0.0;
        o.mach = XN_HANDLE_NULL;
        o.tool = XN_HANDLE_NULL;
        o.airCut = nullptr;
        o.airCutCtx = nullptr;
    }
    if (o.mach != XN_HANDLE_NULL && XN_HANDLE_PARTITION(o.mach) != part) {
        return XN_WRONG_PARTITION;
    }
    if (o.tool != XN_HANDLE_NULL && XN_HANDLE_PARTITION(o.tool) != part) {
        return XN_WRONG_PARTITION;
    }

    // ── 实体读取（机床 / 刀具）：句柄悬空如实上报 ─────────────────────────
    XnMachine mach = {};
    const XnMachine* machPtr = nullptr;
    if (o.mach != XN_HANDLE_NULL) {
        const XnStatus st = XnMachine_Ask(o.mach, &mach);
        if (st != XN_OK) {
            return st;
        }
        machPtr = &mach;
    }
    XnTool tool = {};
    const XnTool* toolPtr = nullptr;
    if (o.tool != XN_HANDLE_NULL) {
        const XnStatus st = XnTool_Ask(o.tool, &tool);
        if (st != XN_OK) {
            return st;
        }
        toolPtr = &tool;
    }

    // ── 倍率与速率归一（口径歧义见本文件头缺口 ②）─────────────────────────
    double feedOverride = o.feedOverride;
    if (feedOverride <= 0.0 && machPtr != nullptr && machPtr->feedOverride > 0.0) {
        feedOverride = machPtr->feedOverride;
    }
    if (feedOverride <= 0.0) {
        feedOverride = 1.0;
    }
    double rapidOverride = o.rapidOverride;
    if (rapidOverride <= 0.0 && machPtr != nullptr && machPtr->rapidOverride > 0.0) {
        rapidOverride = machPtr->rapidOverride;
    }
    if (rapidOverride <= 0.0) {
        rapidOverride = 1.0;
    }
    double rapidRate = o.rapidRateMmPerMin;
    if (rapidRate <= 0.0) {
        rapidRate = sRapidRate(machPtr);
    }
    if (rapidRate > 0.0) {
        rapidRate *= rapidOverride;
    }
    double settleSec = 0.0;
    if (machPtr != nullptr && machPtr->settleTimeMs > 0) {
        settleSec = static_cast<double>(machPtr->settleTimeMs) / 1000.0;
    }

    // ── 逐 Move 推进（遍历按序号升序，结果与并行度无关，见 P6）────────────
    const int32_t nMoves = XnToolpath_Count(tp);
    const XnSpindle* spindlePtr = (machPtr != nullptr) ? &machPtr->spindle : nullptr;
    int32_t nCutMoves = 0;
    int32_t nRapidMoves = 0;
    int32_t nDrillMoves = 0;
    int32_t nToolChanges = 0;
    int32_t nSettleEvents = 0;
    int32_t nAirCutMoves = 0;
    int32_t nSpeedCapped = 0;
    int32_t nTopAir = 0;
    double cutLength = 0.0;
    double rapidLength = 0.0;
    double cutTimeSec = 0.0;
    double airCutTimeSec = 0.0;
    double materialCutTimeSec = 0.0;
    double rapidTimeSec = 0.0;
    double minActualFeed = 0.0;
    bool hasFeedSample = false;
    double feedWeighted = 0.0;  // Σ(长度 × 实际进给)
    double feedLength = 0.0;    // Σ(长度)
    const XnMove* prev = nullptr;
    int32_t prevTool = 0;
    XnSimTimeIssue topAir[XN_SIM_TIME_TOP_AIR_MAX] = {};

    for (int32_t i = 0; i < nMoves; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus stMv = XnToolpath_At(tp, i, &mv);
        if (stMv != XN_OK || mv == nullptr) {
            return (stMv != XN_OK) ? stMv : XN_BAD_PARAM;
        }
        const double len = sSegmentLength(prev, mv);
        const bool drill = (mv->kind == XN_MOVE_DRILL);
        const bool cutMove = drill ? (o.countDrillAsCut != 0) : sIsCutKind(mv->kind);

        // ── Move 分类计数 ──────────────────────────────────────────────────
        if (mv->kind == XN_MOVE_RAPID) {
            nRapidMoves += 1;
            rapidLength += len;
        } else if (drill) {
            nDrillMoves += 1;
            if (cutMove) {
                nCutMoves += 1;
                cutLength += len;
            }
        } else if (cutMove) {
            nCutMoves += 1;
            cutLength += len;
        }

        // ── 切削工时（含空切分列）──────────────────────────────────────────
        if (cutMove) {
            int32_t capped = 0;
            const double feed = XnSimTime_EffectiveFeed(mv, toolPtr, spindlePtr,
                                                       feedOverride, &capped);
            if (capped != 0) {
                nSpeedCapped += 1;
            }
            if (feed > kTimeEps) {
                if (!hasFeedSample || feed < minActualFeed) {
                    minActualFeed = feed;
                }
                hasFeedSample = true;
                feedWeighted += len * feed;
                feedLength += len;
                if (len > kLenEps) {
                    const double segTime = len / feed * kMinToSec;  // mm/(mm/min) → s
                    cutTimeSec += segTime;
                    const bool air = (o.airCut != nullptr) &&
                                     (o.airCut(o.airCutCtx, i) != 0);
                    if (air) {
                        airCutTimeSec += segTime;
                        nAirCutMoves += 1;
                        XnSimTimeIssue rec = {};
                        rec.structSize = static_cast<int32_t>(sizeof(XnSimTimeIssue));
                        rec.seg = XN_TIMESEG_AIRCUT;
                        rec.moveIndex = i;
                        rec.pad0 = 0;
                        rec.pt = mv->pt;
                        rec.magnitude = len;  // 该段长度（mm）
                        sInsertTopAir(topAir, &nTopAir, rec);
                    } else {
                        materialCutTimeSec += segTime;
                    }
                }
            }
        } else if (mv->kind == XN_MOVE_RAPID) {
            if (rapidRate > kTimeEps && len > kLenEps) {
                rapidTimeSec += len / rapidRate * kMinToSec;
            }
        }

        // ── 换刀事件（刀号变化即换刀；刀号 0 = 不换刀）────────────────────
        bool toolChanged = false;
        if (mv->tool != 0 && mv->tool != prevTool) {
            nToolChanges += 1;
            toolChanged = true;
        }
        if (mv->tool != 0) {
            prevTool = mv->tool;
        }

        // ── 定位稳定事件（快移后 / 进退刀后 / 换刀后，各由开关控制）────────
        if (o.settleOnRapid != 0 && mv->kind == XN_MOVE_RAPID) {
            nSettleEvents += 1;
        }
        if (o.settleOnLead != 0 &&
            (mv->kind == XN_MOVE_LEAD_IN || mv->kind == XN_MOVE_LEAD_OUT)) {
            nSettleEvents += 1;
        }
        if (o.settleOnToolChange != 0 && toolChanged) {
            nSettleEvents += 1;
        }

        prev = mv;
    }

    // ── 换刀 / 定向 / 定位稳定三段 ────────────────────────────────────────
    const double toolChangeTimeSec = o.toolChangeSec * static_cast<double>(nToolChanges);
    int32_t nOrientEvents = 0;
    if (machPtr != nullptr && machPtr->spindle.orientable != 0) {
        nOrientEvents = nToolChanges;  // 可定向机床：每次换刀都要定向
    }
    const double orientTimeSec = o.orientSec * static_cast<double>(nOrientEvents);
    const double settleTimeSec = settleSec * static_cast<double>(nSettleEvents);
    const double totalTimeSec = cutTimeSec + toolChangeTimeSec + orientTimeSec +
                                rapidTimeSec + settleTimeSec;
    const double avgActualFeed = (feedLength > kLenEps) ? (feedWeighted / feedLength) : 0.0;

    // ── 写回（成功路径一次性写全；失败路径不改写调用方出参）──────────────
    out->fault = XN_SIM_OK;
    out->nMoves = nMoves;
    out->nCutMoves = nCutMoves;
    out->nRapidMoves = nRapidMoves;
    out->nDrillMoves = nDrillMoves;
    out->nToolChanges = nToolChanges;
    out->nOrientEvents = nOrientEvents;
    out->nSettleEvents = nSettleEvents;
    out->nAirCutMoves = nAirCutMoves;
    out->nSpeedCapped = nSpeedCapped;
    out->nTopAirCut = nTopAir;
    out->cutLength = cutLength;
    out->rapidLength = rapidLength;
    out->cutTimeSec = cutTimeSec;
    out->airCutTimeSec = airCutTimeSec;
    out->materialCutTimeSec = materialCutTimeSec;
    out->rapidTimeSec = rapidTimeSec;
    out->toolChangeTimeSec = toolChangeTimeSec;
    out->orientTimeSec = orientTimeSec;
    out->settleTimeSec = settleTimeSec;
    out->totalTimeSec = totalTimeSec;
    out->minActualFeed = hasFeedSample ? minActualFeed : 0.0;
    out->avgActualFeed = avgActualFeed;
    for (int32_t i = 0; i < nTopAir; ++i) {
        out->topAirCut[i] = topAir[i];
    }
    for (int32_t i = nTopAir; i < XN_SIM_TIME_TOP_AIR_MAX; ++i) {
        out->topAirCut[i] = XnSimTimeIssue();
    }
    return XN_OK;
}
