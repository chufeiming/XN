/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Sim.cpp
 *  模块:   sim（L9 仿真与验证） / sim（仿真门面）
 *  职责:   仿真门面的时间轴推进、统计汇总与三个对外入口的编排
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **门面是聚合入口，不是几何引擎**（`Sim.h` 的定位）。本文件只做三件事：
 *      ① **时间轴与统计**（纯簿记，不依赖几何，真做）；② **阶段编排**（按依赖
 *      顺序推进各仿真阶段，并把"哪些阶段没跑"如实披露到门面报告）；③ **参数
 *      校验**（版本化结构的 `structSize`、句柄归属、容量一致性）。
 *
 *      **"没检"与"检过且没问题"必须可区分**（D-18）。故本门面守三条纪律：
 *      ① 覆盖位**被置位 ⟺ 该检查确实执行过**；没做的检查**不置位**，绝不以
 *         "零值顶替"冒充"已检查"；② 因能力缺失而未执行的检查计入 `nSkipped`，
 *         报告因此被显式标注为**不完整**；③ 能力缺失时 `fault` 置
 *         `XN_SIM_OTHER`（"其它"），调用方据此知道这份报告**不可作最终依据**。
 *
 *      **检出过切 / 检出碰撞都不是错误码**（全局铁律）：过切与碰撞是"**成功执行
 *      并告警**"，走 `rep->nGouge` / `rep->nClash` 与覆盖位，**不**走
 *      `XN_SIM_FAULT`。只有"检查本身跑不起来"才是失败。
 *
 *      **工时与统计的口径**（本组自洽实现；`Sim/Time.h` 尚未落地，见缺口 ③）：
 *      ① 段长：直线段取前后点距离，圆弧/螺旋段取 `radius × |Δθ|`（Δθ 为起止
 *         点相对圆心的方位角差，带符号小角差，**不用 acos**），摆线段取弦长；
 *      ② 切削时间 = Σ(段长 / 实际进给)，实际进给按 `Sim/Time.h` 的公式反算
 *         （恒线速段遇 `rpmMax` 封顶时按实际转速折算，并计入 `nSpeedCapped`）；
 *      ③ 快移时间 = Σ(段长 / 快移速率)，快移速率取机床 `limit.rapidMax` 的
 *         **各线性轴最小值**（保守：宁可高估工时）；**无机床时该段不可算**，
 *         置 0 并在文件头登记（**不用假定的快移速度糊一个数出来**）；
 *      ④ 定位稳定时间 = 机床 `settleTimeMs` × 定位事件数（快移后 / 进退刀后
 *         各计一次，换刀后不计）；⑤ 主轴转数 = Σ(rpm / 60 × 该段工时)。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **门面级选项缺几何后端注入点**：`XnSimOpts`（`Sim.h`）只有
 *         `hits` / `capHits`，**没有** `backend`；而 `XnSimClashOpts`
 *         （`Clash.h`）有 `backend`。⇒ 门面级的 `XnSim_CheckClash` 与
 *         `XnSim_Run` 的碰撞段**无法注入几何后端**，本组只能交付
 *         `XnSimClash_Check`（`Clash.cpp`）这一层的真实实现。待裁：`XnSimOpts`
 *         尾部追加 `const XnSimClashBackend* backend` 与 `XnHandle tool`。
 *      ② **门面级过切检测缺注入点**：`Sim.h` 的过切检测需要"刀尖轨迹扫掠管 vs
 *         工件"的点-体包含判定，而 `Clash.h` 的静态组件查询模型（半径/长度/
 *         偏置）**表达不了扫掠管**（扫掠管沿轨迹反向延伸，`compOffset` 无负值
 *         语义）。⇒ 过切检测在本构建只能是诚实桩；待裁：为过切单列一个扫掠体
 *         查询契约。
 *      ③ **工时模块尚未落地**：`Sim/Time.h` 的 `XnSimTime_Compute` /
 *         `XnSimTime_EffectiveFeed` 尚无实现（`src/Sim/Time.cpp` 属后续组）。
 *         本文件按上文的自洽公式实现同口径统计，**口径须与后续组一致**；待裁：
 *         后续组落地后门面改调 `XnSimTime_Compute`，本文件的内部引擎退化为
 *         薄封装。
 *      ④ **残料权威更新在本构建不可用**：`XnRemove_Apply` 的推进引擎依赖真实
 *         几何（扫掠体 ∩ 毛坯的布尔差集），XK 未接入 ⇒ 门面在调用方要求
 *         `updateStock` 时**返回 `XN_NOT_IMPLEMENTED` 且不写残料**——**绝不**
 *         静默降级为"按名义余量清根"（06 篇 §4.6）。
 *      ⑤ **三个选项此前"声明了从不读"（rev2 关闭）**：`voxel` / `checkHolder` /
 *         `parallel` 原先只写在默认值里，仿真路径**从不读它们** ⇒ 体素分辨率、
 *         刀柄检查开关与并行档位全是**假开关**。rev2 把三者接进本门面：
 *         ① `voxel` = **残料/干涉判定的分辨率**（**用户单位 µm**，内部按 mm 核算）：
 *            本门面据此核算网格规模，**分辨率过高 ⇒ `XN_SIM_MEMORY`**
 *            （"体素分辨率过高"正是该分类的语义，见 `Sim.h`）；
 *            0 = 按模型自动派生（按残料包围盒的最长边派生格数）。
 *         ② `checkHolder` = **刀柄/主轴头碰撞检查是否在请求集内**：关闭时该检查
 *            **不是"因能力缺失而未执行"**，故**不计入** `nSkipped`（该计数只计
 *            "因能力缺失而未执行"的检查项）；开启时该检查被请求但本门面无几何
 *            后端 ⇒ 计入 `nSkipped` 并如实披露。
 *         ③ `parallel` = **并行档位**：本门面**只有串行档** ⇒ 请求 > 1 时
 *            **显式拒绝**（`XN_NOT_IMPLEMENTED`，MILD），**不**"接住请求照样
 *            串行跑"（那会让调用方以为并行档已生效）。P6：并行档落地后结果必须
 *            与串行**逐位一致**。
 *      ⑥ **`voxel` 的用户单位由 mm 改为 µm（D-63 裁决，D-91 补落地）**：
 *         裁决写进了台账却**从未在代码里落地**（头注与 `sResolveVoxel` 都按 mm
 *         解释）⇒ 用户最细只能给 1 mm ⇒ φ0.5 以下的小刀具在干涉判定网格里
 *         **根本不可表达**（等于"承诺了分辨率却只给到 1 mm"）。现补落地：
 *         用户值按 **µm** 解释，**转换点唯一**（`sResolveVoxel` 的用户值分支，
 *         µm → mm）；**内部量纲仍是 mm** ⇒ **自动派生路径逐位不变**；
 *         `int32_t` 不变 ⇒ **零 ABI**（类型与字段偏移均未动）。
 *         **反向风险（登记在案）**：旧调用方传入的 mm 值会被当成 µm（放大 1000 倍
 *         ⇒ 网格细 1000 倍 ⇒ 必然触发 `XN_SIM_MEMORY`）——但本项目**未发布、
 *         无外部调用方**（全仓亦无任何调用方设置 `voxel`）⇒ 现在改零成本；
 *         且失败是**显式报错**（非静默错算）。**发布后此项即 ABI 语义冻结项，
 *         不可再改。**
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、tool/tool、machine/machine、
 *           motion/toolpath、setup/setup、sim/sim、sim/remove
 *  导出:   XnSim_Run、XnSim_CheckGouge、XnSim_CheckClash
 *  不变量: 成功路径下出参被完整写入；失败路径不改写调用方出参（`rep->fault`
 *          作为失败原因出参除外）；同一刀路 + 同一机床 ⇒ 逐位相同的统计；
 *          统计遍历一律按 Move 序号升序
 *  线程:   ctx-confined（只读刀路；结果与串行逐位一致，见 P6）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（L9 仿真实现组：门面 / 时间轴 / 统计汇总）
 *      2026-10-20  rev2  **接通三个"写而不读"的选项**（D-50 派工）：`voxel`
 *                      变成残料/干涉判定的真实分辨率（网格规模核算 + 分辨率过高
 *                      ⇒ `XN_SIM_MEMORY`）、`checkHolder` 决定刀柄/主轴头检查是否
 *                      在请求集内（影响 `nSkipped` 的披露口径）、`parallel` 在无
 *                      并行档时**显式拒绝**（不留假开关）。
 *      2026-10-20  rev3  **D-63 补落地 / D-91**：`voxel` 的**用户单位由 mm 改为
 *                      µm**（`int32_t` 不变 ⇒ 零 ABI）；转换点唯一，在
 *                      `sResolveVoxel` 的用户值分支；自动派生路径逐位不变
 *      2026-10-20  rev4  **W94（第三类浮点入参审计）**：`XnSim_Run` 补
 *                      `opts->feedOverride` 的逐字段 `isfinite` 守卫 ⇒ 非有限
 *                      ⇒ `XN_BAD_PARAM`（置于任何落笔之前，`rep` 逐字节未改写，
 *                      实测）；**只判非有限**（`0` = 用机床默认、负值 = 不缩放，
 *                      皆合法）。既有判据与错误码**一字不动**（D-102 ①）。
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Remove.h"

#include <cmath>
#include <math.h>

namespace {

// ── 常量 ────────────────────────────────────────────────────────────────────
constexpr double kPi = 3.14159265358979323846;       ///< 圆周率
constexpr double kTwoPi = 6.28318530717958647692;     ///< 2π
constexpr double kRadToDeg = 57.29577951308232087680; ///< 弧度 → 度
constexpr double kDegToRad = 0.01745329251994329577;  ///< 度 → 弧度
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

// ── 该 Move 是否参与切削（L7 口径：排除 RAPID 与 DWELL）────────────────────
bool sIsCutting(XnMoveKind kind)
{
    return kind != XN_MOVE_RAPID && kind != XN_MOVE_DWELL;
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

// ── 实际进给反算（恒线速封顶后的真实值；`capped` ⟺ 因封顶降速）────────────
//
// 公式与 `Sim/Time.h` 的 `XnSimTime_EffectiveFeed` 同源。**差异一处并登记**：
// 本实现把 `capped` 限定为"**因主轴转速封顶**而降速"，而 `Time.h` 的字面写法是
// "进给倍率作用后仍小于名义值即置位"。本实现取前者，因门面的 `nSpeedCapped`
// 字段语义就是"因主轴转速封顶导致进给被下调"（`Sim.h`）。
double sEffectiveFeed(const XnMove* mv, double toolDia, double spindleRpmMax,
                      double feedOverride, int32_t* capped)
{
    if (capped != nullptr) {
        *capped = 0;
    }
    double feed = mv->feed;
    if (feed <= 0.0) {
        return 0.0;
    }
    if (mv->speedMode == XN_SPEED_SURFACE) {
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

// ── 快移速率：机床 `limit.rapidMax` 的**各线性轴最小值**（保守取值）────────
//
// 无机床（或机床无有效快移限位）时返回 0 —— 调用方据此判定"快移工时不可算"，
// **不用任何假定的快移速度糊一个数出来**。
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

// ── 时间轴推进：逐 Move 事件派发 + 统计汇总（遍历按序号升序）────────────────
//
// `toolDia` <= 0：无刀具信息（恒线速段按名义进给处理）。
// `rapidRate` <= 0：快移速率不可得 ⇒ 快移工时不可算（本实现记 0 并登记）。
// `settleSec` <= 0：机床无定位稳定时间 ⇒ 不计定位稳定事件。
XnStatus sRunTimeline(const XnToolpath* tp, double toolDia, double spindleRpmMax,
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
        const double len = sSegmentLength(prev, mv);

        switch (mv->kind) {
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
        if (sIsCutting(mv->kind)) {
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
        } else if (mv->kind == XN_MOVE_RAPID) {
            if (rapidRate > kTimeEps && len > kLenEps) {
                segTime = len / rapidRate * 60.0;
                tl.rapidTimeSec += segTime;
            }
        }

        // ── 定位稳定事件（快移后 / 进退刀后各计一次；换刀后不计）────────────
        if (settleSec > 0.0) {
            if (mv->kind == XN_MOVE_RAPID || mv->kind == XN_MOVE_LEAD_IN ||
                mv->kind == XN_MOVE_LEAD_OUT) {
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
XnStatus sCheckHitsBuffer(const XnSimOpts* opts)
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
XnStatus sToolpathExtent(const XnToolpath* tp, XnVec3* bbMin, XnVec3* bbMax)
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
int64_t sGridCells(const XnVec3& bbMin, const XnVec3& bbMax, double voxel)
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
double sResolveVoxel(const XnSimOpts* opts, const XnVec3& bbMin, const XnVec3& bbMax)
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
void sInitReport(XnSimReport* rep)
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

}  // namespace

/**
 * @brief 对一条刀路执行完整仿真（材料去除 + 过切 + 碰撞）。[STABLE]
 * @param[in]     part  所属分区号。
 * @param[in]     op    工序句柄（提供刀具与残料模型归属；可空 = 无工序上下文）。
 * @param[in]     tp    刀路（只读）。
 * @param[in]     mach  机床句柄（可空 = 跳过碰撞检查，快移工时不可算）。
 * @param[in]     opts  仿真选项（可空 = 默认）。
 * @param[in,out] stock 残料模型（可空；非空且 `opts->updateStock` 时就地更新）。
 * @param[out]    rep   接收报告（`rep->structSize` 必须为 `sizeof(XnSimReport)`）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符或句柄跨区。
 * @retval XN_WRONG_PARTITION `op` / `mach` 属其它分区。
 * @retval XN_SIM_FAULT 执行失败（原因见 `rep->fault`；如空刀路 → `XN_SIM_INPUT`）。
 * @retval XN_NOT_IMPLEMENTED 调用方要求残料权威更新，但推进引擎尚未实现
 *         （XK 未接入）——**不静默降级为"按名义余量清根"**。
 * @note **本入口交付的是"部分完成"的报告**：XK 未接入时，材料去除与过切检测
 *       **无法执行**，二者计入 `rep->nSkipped` 且对应覆盖位**不置位**；
 *       `rep->fault` 置 `XN_SIM_OTHER` 表明"这份报告不完整"。**时间轴与统计
 *       是真实计算并照常交付**（`cutTimeSec` / `totalTimeSec` /
 *       `nSpeedCapped`），其余几何字段（`removedVol` / `stockLeft` /
 *       `nGouge` / `maxGouge` / `toolLifePct`）**保持 0 且不得被读作
 *       "没有切到料 / 没有过切"**——调用方**必须**先读 `rep->fault`、
 *       `rep->coverage` 与 `rep->nSkipped`。
 * @note **检出过切不是错误码**：过切与碰撞走 `nGouge` / `nClash` 与覆盖位披露，
 *       不走 `XN_SIM_FAULT`（全局铁律）。
 */
XnStatus XnSim_Run(int32_t part, XnHandle op, const XnToolpath* tp,
                   XnHandle mach, const XnSimOpts* opts, XnStockModel* stock,
                   XnSimReport* rep)
{
    if (rep == nullptr) {
        return XN_BAD_PARAM;
    }
    if (rep->structSize != static_cast<int32_t>(sizeof(XnSimReport))) {
        return XN_BAD_PARAM;
    }
    if (tp == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnStatus stHits = sCheckHitsBuffer(opts);
    if (stHits != XN_OK) {
        return stHits;
    }
    // ── 并行档位：本门面**只有串行档** ⇒ 请求并行档时**显式拒绝** ──────────
    //
    // **不留假开关**：接住请求再照样串行跑，会让调用方以为并行档已生效。
    // P6：并行档落地后，结果必须与串行**逐位一致**（遍历按 Move 序号升序）。
    if (opts != nullptr && opts->parallel > 1) {
        return XN_NOT_IMPLEMENTED;  // 失败路径：不改写调用方出参
    }
    if (opts != nullptr && opts->voxel < 0) {
        return XN_BAD_PARAM;       // 非法分辨率（负值）：在动手之前就拒
    }
    /* **第三类浮点入参（D-94）·进给倍率**：本门面**读** `opts->feedOverride`
       （`sRunTimeline` → `sEffectiveFeed` 的 `feed *= feedOverride`，src/Sim/Sim.cpp:249）
       ⇒ 非有限时的后果是**静默的错数**，不是"不知道"：
         · `+Inf` ⇒ `feed *= Inf` ⇒ `段长/Inf = 0` ⇒ **切削工时被算成 0**
           （总工时随之低估 ⇒ 节拍 / 报价失真，且报 `XN_OK` ⇒ 无任何痕迹）；
         · `NaN` ⇒ `feedOverride > 0.0` **恒假** ⇒ 倍率被**静默丢弃** ⇒ 工时按
           **名义**进给算 ⇒ 调用方要求的倍率**根本没生效**，同样无任何痕迹。
       本入口**有错误码通道**（返回 `XnStatus`，`XN_BAD_PARAM` 已在契约里）
       ⇒ 沿 D-89 ③ 的口径：非有限 ⇒ `XN_BAD_PARAM`（**不夹值、不换缺省**）。
       判据置于**任何落笔之前** ⇒ `rep` 一个字节都不动（失败路径不改写出参）。
       ⚠️ **只判非有限**：`0` = "用机床默认"（`Sim.h` 头注）、负值 = "不缩放"
       （`sEffectiveFeed` 的 `feedOverride > 0.0` 判据）⇒ **都是合法值，不拒**
       （D-93：精确可表示量用位模式硬判据，判据不扩大）。 */
    if (opts != nullptr && !std::isfinite(opts->feedOverride)) {
        return XN_BAD_PARAM;       // 非有限倍率：在动手之前就拒（`rep` 不动）
    }
    if (op != XN_HANDLE_NULL && XN_HANDLE_PARTITION(op) != part) {
        return XN_WRONG_PARTITION;
    }
    if (mach != XN_HANDLE_NULL && XN_HANDLE_PARTITION(mach) != part) {
        return XN_WRONG_PARTITION;
    }
    if (XnToolpath_Count(tp) <= 0) {
        rep->fault = XN_SIM_INPUT;  // 空刀路：失败**原因出参**，其余字段不动
        return XN_SIM_FAULT;
    }

    // ── 机床（可空）：快移速率 / 定位稳定时间 / 主轴转速上限 ────────────────
    double rapidRate = 0.0;
    double settleSec = 0.0;
    double spindleRpmMax = 0.0;
    if (mach != XN_HANDLE_NULL) {
        XnMachine machData = {};
        const XnStatus st = XnMachine_Ask(mach, &machData);
        if (st != XN_OK) {
            return st;  // 句柄悬空：如实上报，不改写调用方出参
        }
        rapidRate = sRapidRate(&machData);
        settleSec = static_cast<double>(machData.settleTimeMs) / 1000.0;
        spindleRpmMax = static_cast<double>(machData.spindle.rpmMax);
    }

    // ── 刀具（经工序取得）：恒线速段的实际进给反算需要刀径 ─────────────────
    double toolDia = 0.0;
    if (op != XN_HANDLE_NULL) {
        XnOperation opAttr = {};
        const XnStatus st = XnOperation_Ask(op, &opAttr);
        if (st != XN_OK) {
            return st;
        }
        if (opAttr.tool != XN_HANDLE_NULL) {
            XnTool toolData = {};
            const XnStatus stTool = XnTool_Ask(opAttr.tool, &toolData);
            if (stTool != XN_OK) {
                return stTool;
            }
            toolDia = toolData.dia;
        }
    }

    // ── 阶段 A：时间轴与统计（纯簿记，真做）────────────────────────────────
    XnSimTimeline tl;
    const XnStatus stTl = sRunTimeline(tp, toolDia, spindleRpmMax, rapidRate,
                                        settleSec,
                                        (opts != nullptr) ? opts->feedOverride : 0.0,
                                        &tl);
    if (stTl != XN_OK) {
        return stTl;
    }

    // ── 阶段 B：残料权威更新（**仅在调用方显式要求时**执行）────────────────
    //
    // 残料来源三态（D-15）与"预测残料不得被权威更新"（06 篇 §4.6）的判据在
    // `XnRemove_Apply` 内执行；本门面只负责把它的结论如实上抛，绝不代为降级。
    if (opts != nullptr && opts->updateStock != 0) {
        if (stock == nullptr) {
            rep->fault = XN_SIM_INPUT;  // 无残料模型：失败原因出参
            return XN_SIM_FAULT;
        }
        XnRemoveRequest req = {};
        req.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        req.tp = tp;
        req.opts = nullptr;
        const XnStatus stRem = XnRemove_Apply(part, &req, stock);
        if (stRem != XN_OK) {
            return stRem;  // XN_BAD_PARAM（预测残料污染）/ XN_NOT_IMPLEMENTED
        }
    }

    // ── 阶段 B'：体素分辨率与网格规模（**分辨率过高 ⇒ XN_SIM_MEMORY**）──────
    //
    // `voxel` 是残料/干涉判定的分辨率：网格必须覆盖**模型**（残料包围盒）；
    // 残料模型不可得时以**刀路扫掠包围盒**为下界（只用于核算规模，登记在
    // 文件头，不冒充模型）。格数按三次方增长 ⇒ 分辨率过高即内存不足，
    // 这正是 `XN_SIM_MEMORY` 的分类语义（"内存不足（体素分辨率过高）"）。
    // （负值分辨率已在动手之前被拒。）
    XnVec3 bbMin = {};
    XnVec3 bbMax = {};
    bool haveBox = false;
    if (stock != nullptr && stock->structSize == static_cast<int32_t>(sizeof(XnStockModel))) {
        bbMin = stock->bbMin;
        bbMax = stock->bbMax;
        haveBox = true;
    }
    if (!haveBox) {
        const XnStatus stExt = sToolpathExtent(tp, &bbMin, &bbMax);
        if (stExt == XN_OK) {
            haveBox = true;
        }
    }
    if (haveBox) {
        const double voxel = sResolveVoxel(opts, bbMin, bbMax);
        if (voxel > 0.0) {
            const int64_t cells = sGridCells(bbMin, bbMax, voxel);
            if (cells > kVoxelCellsMax) {
                rep->fault = XN_SIM_MEMORY;  // 体素分辨率过高：失败原因出参
                return XN_SIM_FAULT;
            }
        }
        // 分辨率不可解（范围不可得）时**不猜**：材料阶段照旧按"未执行"披露
    }

    // ── 阶段 C：过切检测（几何能力缺失 ⇒ 未执行，如实披露）────────────────
    // ── 阶段 D：碰撞检测（门面级无几何后端注入点 ⇒ 未执行，如实披露）──────
    //
    // 两者的真实实现分别见 `XnSim_CheckGouge`（过切，诚实桩）与
    // `XnSimClash_Check`（`Clash.cpp`，带注入后端时可真实执行）。此处按
    // D-18 计入 `nSkipped` 并**不置**对应覆盖位。
    int32_t nSkipped = 0;
    nSkipped += 1;  // 材料去除（网格体素推进）：XK 未接入
    nSkipped += 1;  // 过切检测（扫掠体 vs 工件）：XK 未接入
    // 刀柄/主轴头碰撞检查：**只在被请求时**才计入"因能力缺失而未执行"——
    // `checkHolder` 关闭 ⇒ 该检查不在请求集内 ⇒ 不计入（否则用户关了检查却
    // 仍被告知"报告不完整"，那是**误披露**）。
    if (opts == nullptr || opts->checkHolder != 0) {
        nSkipped += 1;  // 碰撞检测（几何后端）：门面无注入点
    }

    // ── 交付报告（成功路径一次性写全）──────────────────────────────────────
    sInitReport(rep);
    rep->cutTimeSec = tl.cutTimeSec;
    rep->totalTimeSec = tl.totalTimeSec;
    rep->nSpeedCapped = tl.nSpeedCapped;
    rep->nSkipped = nSkipped;
    rep->coverage = 0;  // 几何检查一项都未执行 ⇒ 覆盖位全 0（"什么都没查"）
    rep->fault = XN_SIM_OTHER;  // 部分未执行：报告不完整，不可作最终依据
    return XN_OK;
}

/**
 * @brief 仅做过切检测（跳过材料去除与碰撞）。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  tp   刀路（只读）。
 * @param[in]  opts 仿真选项（`hits` / `capHits` 生效；其余字段忽略）。
 * @param[out] hits 接收命中记录数组（借用视图，指向 `opts->hits`）。
 * @param[out] rep  接收报告（可空）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_NOT_IMPLEMENTED 过切检测依赖真实几何（刀尖轨迹扫掠体 vs 工件的
 *         点-体包含判定），XK 未接入 ⇒ **诚实桩**：不产出任何命中，也不产出
 *         任何"零命中即无过切"的结论。
 * @note **本入口在 XK 接入前不会返回 `XN_OK`**：返回 `XN_OK` 等于宣告
 *       "过切检查已执行且干净"，那是**假绿**（`Sim.h` 的 D-18 条款禁止）。
 */
XnStatus XnSim_CheckGouge(int32_t part, const XnToolpath* tp,
                          const XnSimOpts* opts, XnSimHit* hits, XnSimReport* rep)
{
    if (tp == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnStatus stHits = sCheckHitsBuffer(opts);
    if (stHits != XN_OK) {
        return stHits;
    }
    if (rep != nullptr && rep->structSize != static_cast<int32_t>(sizeof(XnSimReport))) {
        return XN_BAD_PARAM;
    }
    (void)part;
    (void)hits;
    return XN_NOT_IMPLEMENTED;
}

/**
 * @brief 仅做碰撞检测（刀柄 / 主轴头 / 夹具）。[STABLE]
 * @param[in]  part    所属分区号。
 * @param[in]  mach    机床句柄（必填）。
 * @param[in]  tp      刀路（只读）。
 * @param[in]  fixture 夹具句柄（0 = 不检查夹具）。
 * @param[in]  opts    仿真选项（`hits` / `capHits` 生效）。
 * @param[out] hits    接收命中记录数组（可空）。
 * @param[out] nHits   接收命中数（可空）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符或 `mach` 为空。
 * @retval XN_NOT_IMPLEMENTED 几何后端不可用——**门面级选项缺注入点**：
 *         `XnSimOpts` 无 `backend` / `tool` 字段（见文件头缺口 ①），
 *         而 `XnSimClashOpts` 有 ⇒ 门面无法把求交后端交给碰撞模块。
 * @note **本入口的可用形态是 `XnSimClash_Check`**（`Clash.h` / `Clash.cpp`）：
 *       它接受 `XnSimClashOpts`（含 `backend` / `tool` / `head` / 段范围），
 *       能真实执行逐 Move 的组件求交、覆盖披露与漏检边界计数。
 */
XnStatus XnSim_CheckClash(int32_t part, XnHandle mach, const XnToolpath* tp,
                          XnHandle fixture, const XnSimOpts* opts,
                          XnSimHit* hits, int32_t* nHits)
{
    if (tp == nullptr || mach == XN_HANDLE_NULL) {
        return XN_BAD_PARAM;
    }
    const XnStatus stHits = sCheckHitsBuffer(opts);
    if (stHits != XN_OK) {
        return stHits;
    }
    if (mach != XN_HANDLE_NULL && XN_HANDLE_PARTITION(mach) != part) {
        return XN_WRONG_PARTITION;
    }
    (void)fixture;
    (void)hits;
    (void)nHits;
    return XN_NOT_IMPLEMENTED;
}
