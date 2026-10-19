/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Step.cpp
 *  模块:   math（L1 CAM 数学） / step（自适应离散步长）
 *  职责:   弦高公差到离散步长的反解实现：刀心轨迹曲率半径的求法与不可达判据
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **凹面够不着单独用一条错误码，不与数值退化混用**：凹面曲率半径小于刀具
 *      有效半径时，刀心轨迹曲率半径趋零、步长趋零；若按数值退化处理，调用方
 *      只会得到"再加密一点"的错误建议，而正确答案是"换把更小的刀"（`03 篇`
 *      §6.1）。故此时返回 `XN_STRAT_UNREACHABLE`。
 *
 *      **判据顺序即代价顺序**：先排掉非法输入（空指针、结构体大小不符），
 *      再排掉数值退化，最后才算。失败路径一律不改写出参——调用方据此判定
 *      "本次未算出步长"，而不是拿到半写出的数值。
 *
 *      **本文件不做单位换算**：长度一律 mm，容差与半径同单位。
 *------------------------------------------------------------------------------
 *  依赖:   math/step、core/status
 *  导出:   XnStep_Adaptive、XnStep_ChordHeight
 *  不变量: 成功路径上步长恒有限且为正；失败路径不改写任何出参
 *  线程:   immutable（纯函数，无共享可变状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L1 数学契约补齐组：由 CAM 原型迁入）
 *============================================================================*/

#include "XN/Math/Step.h"

#include <math.h>

// ── 自适应步长（一般曲面） ────────────────────────────────────────────────────
extern "C" XnStatus XnStep_Adaptive(const XnStepOpts* opts, double* stepOut,
                                    double* rhoCenterOut)
{
    if (opts == nullptr || stepOut == nullptr) {
        return XN_BAD_PARAM;
    }
    /* 结构体大小不符即版本不符：绝不按旧布局解释（17 篇 §2.4 规则 4）。 */
    if (opts->structSize != static_cast<int32_t>(sizeof(XnStepOpts))) {
        return XN_BAD_PARAM;
    }

    const double rho      = opts->rho;
    const double rEff     = opts->rEff;
    const double chordTol = opts->chordTol;

    if (!(rho > 0.0) || !isfinite(rho)) {
        return XN_MATH_DEGENERATE;      // 零曲率半径：无曲面可言
    }
    if (!(rEff >= 0.0) || !isfinite(rEff)) {
        return XN_MATH_DEGENERATE;
    }
    if (!(chordTol > 0.0) || !isfinite(chordTol)) {
        return XN_MATH_DEGENERATE;      // 容差非正
    }

    const bool convex = (opts->convex != 0);
    if (!convex && rEff > 0.0 && rho < rEff) {
        /* 凹面半径小于刀具有效半径 ⇒ 这把刀够不着这个凹角。
           这不是数值问题而是工艺问题：ρ_c → 0 时步长 → 0，继续加密只会
           让点集发散，把工艺问题伪装成数值问题（03 篇 §6.1 的明确裁决）。 */
        return XN_STRAT_UNREACHABLE;
    }

    /* 凸面外偏：刀心轨迹半径 = 面半径 + 刀具有效半径；
       凹面内偏：刀心轨迹半径 = |面半径 − 刀具有效半径|。 */
    const double rhoCenter = convex ? (rho + rEff) : fabs(rho - rEff);
    if (!(rhoCenter > 0.0)) {
        return XN_MATH_DEGENERATE;      // 刀心轨迹退化为一点
    }

    /* 一般曲面用小角度近似式 Δ ≈ sqrt(8·ρ_c·h)（03 篇 §6.1）。 */
    const double step = sqrt(8.0 * rhoCenter * chordTol);
    if (!(step > 0.0) || !isfinite(step)) {
        /* 溢出保护：宁可报退化，也不让 Inf 进入引擎（Pos.h 的无 NaN/Inf 不变量）。 */
        return XN_MATH_DEGENERATE;
    }

    *stepOut = step;
    if (rhoCenterOut != nullptr) {
        *rhoCenterOut = rhoCenter;
    }
    return XN_OK;
}

// ── 圆弧路径的弦高反解（精确式） ──────────────────────────────────────────────
extern "C" XnStatus XnStep_ChordHeight(double radius, double chordTol,
                                        double* stepOut)
{
    if (stepOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!(radius > 0.0) || !isfinite(radius)) {
        return XN_MATH_DEGENERATE;      // 零半径无弧可言
    }
    if (!(chordTol > 0.0) || !isfinite(chordTol)) {
        return XN_MATH_DEGENERATE;      // 容差非正
    }
    /* 弦高的物理上限就是半径：最长弦（2R）对应的弦高恰为 R。超过即无解，
       此时公式的根号仍为正但解出的弦长 > 2R，几何上不存在。 */
    if (chordTol > radius) {
        return XN_MATH_DEGENERATE;
    }
    const double disc = 2.0 * radius * chordTol - chordTol * chordTol;
    if (!(disc > 0.0)) {
        return XN_MATH_DEGENERATE;
    }
    const double step = 2.0 * sqrt(disc);
    if (!(step > 0.0) || !isfinite(step)) {
        return XN_MATH_DEGENERATE;
    }
    *stepOut = step;
    return XN_OK;
}
