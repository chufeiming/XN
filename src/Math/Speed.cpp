/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Speed.cpp
 *  模块:   math（L1 CAM 数学） / speed（进给与速度链）
 *  职责:   恒线速到实际转速/实际线速/实际进给的求解实现与约束取小口径
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **封顶后回写实际线速、并按实际转速反算进给**：恒线速被转速上限封顶时，
 *      真实线速只有 `π·D·n/1000`；若仍按目标线速往下算，工时与刀具寿命估算
 *      会全部偏乐观（`03 篇` §5.3）。故本实现先钳转速、再回写线速、最后用
 *      **实际转速**算进给。
 *
 *      **扭矩不进取小**：扭矩给出的是切宽上限 `A_e ≤ T_max·1000/(k_c·R)`，
 *      把它当进给上限塞进取小式等于凭空再压一道进给。本实现只把它算出来
 *      回报（`aeMaxTorque`），由调用方据此收窄切宽。
 *
 *      **不消费刀具额定值**：额定线速/切宽/切深由调用方按刀具实体先行裁剪，
 *      理由是 L1 不依赖 L2 刀具库、且材料知识库归 L11（`03 篇` §5.2 的裁决）。
 *------------------------------------------------------------------------------
 *  依赖:   math/speed、core/status
 *  导出:   XnSpeed_Resolve
 *  不变量: 成功路径上转速落在 rpmMin..rpmMax 内；实际线速与实际转速满足
 *          `v_c = π·D·n/1000`；进给恒为正且有限；失败路径不改写出参
 *  线程:   immutable（纯函数，无共享可变状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L1 数学契约补齐组：由 CAM 原型迁入）
 *============================================================================*/

#include "XN/Math/Speed.h"

#include <math.h>

namespace {

/// 圆周率（内部一律弧度；出口/入口才转度）。
constexpr double kPi = 3.14159265358979323846;

}  // namespace

// ── 速度链求解 ────────────────────────────────────────────────────────────────
extern "C" XnStatus XnSpeed_Resolve(const XnSpeedIn* in, XnSpeedOut* out)
{
    if (in == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    /* 结构体大小不符即版本不符：输入输出两侧都校验，绝不按旧布局解释
       （17 篇 §2.4 规则 4）。 */
    if (in->structSize != static_cast<int32_t>(sizeof(XnSpeedIn))) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnSpeedOut))) {
        return XN_BAD_PARAM;
    }

    if (!(in->dia > 0.0) || !isfinite(in->dia)) {
        return XN_MATH_DEGENERATE;      // 零直径
    }
    if (!(in->vcTarget > 0.0) || !isfinite(in->vcTarget)) {
        return XN_MATH_DEGENERATE;      // 无切削速度即无旋转
    }
    if (in->teeth <= 0) {
        return XN_MATH_DEGENERATE;
    }
    if (!(in->fzTarget > 0.0) || !isfinite(in->fzTarget)) {
        return XN_MATH_DEGENERATE;
    }
    if (!(in->rpmMax > 0.0) || !isfinite(in->rpmMax)) {
        return XN_MATH_DEGENERATE;
    }
    if (in->rpmMin > in->rpmMax) {
        return XN_BAD_PARAM;            // 转速区间自相矛盾
    }

    /* n = 1000·v_c / (π·D)  [rpm]，v_c 以 m/min 计（03 篇 §5.1） */
    const double rpmReq = 1000.0 * in->vcTarget / (kPi * in->dia);
    const double rpm = (rpmReq < in->rpmMin) ? in->rpmMin
                    : ((rpmReq > in->rpmMax) ? in->rpmMax : rpmReq);

    /* 封顶后必须如实回写实际线速 v_c = π·D·rpm/1000：若仍报目标线速，
       工时与刀具寿命估算会全部偏乐观（03 篇 §5.3 的明确要求）。 */
    const double vcActual = kPi * in->dia * rpm / 1000.0;

    /* 单齿载荷上限：f ≤ n·z·min(maxFz, f_z_target) */
    const double fzCap = (in->maxFz > 0.0 && in->maxFz < in->fzTarget) ? in->maxFz
                                                                     : in->fzTarget;
    const double fTooth = rpm * static_cast<double>(in->teeth) * fzCap;

    /* 功率约束：P = k_c·A_e·A_p·f/60000 ⇒ f ≤ P·60000/(k_c·A_e·A_p) */
    const bool hasPower = (in->powerKw > 0.0 && in->kc > 0.0 &&
                           in->ae > 0.0 && in->ap > 0.0);
    const double fPower = hasPower
        ? (in->powerKw * 60000.0 / (in->kc * in->ae * in->ap))
        : 0.0;

    /* 取小：单齿载荷 / 功率 / 机床限速（03 篇 §5.2） */
    double feed = fTooth;
    int32_t limited = 0;
    if (hasPower && fPower < feed) {
        feed = fPower;
        limited = 1;
    }
    if (in->feedMax > 0.0 && in->feedMax < feed) {
        feed = in->feedMax;
        limited = 1;
    }
    if (!(feed > 0.0) || !isfinite(feed)) {
        /* 溢出保护：宁可报退化，也不让 Inf/NaN 进给进入刀路。 */
        return XN_MATH_DEGENERATE;
    }

    /* 扭矩约束是**切宽**约束而非进给约束：A_e ≤ T_max·1000/(k_c·R) */
    double aeMaxTorque = 0.0;
    if (in->torqueNm > 0.0 && in->kc > 0.0 && in->rEff > 0.0) {
        aeMaxTorque = in->torqueNm * 1000.0 / (in->kc * in->rEff);
    }

    out->rpm         = rpm;
    out->vcActual    = vcActual;
    out->feed        = feed;
    out->aeMaxTorque = aeMaxTorque;
    out->capped      = (rpmReq > in->rpmMax) ? 1 : 0;
    out->feedLimited = limited;
    return XN_OK;
}
