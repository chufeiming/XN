/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   AxisField.cpp
 *  模块:   math（L1 CAM 数学） / axisField（刀轴向量场）
 *  职责:   刀轴 roll 参考的平行输运与刀轴球面插值实现（法向连续化原语）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **最小旋转完全闭式，不调用三角函数**：单位向量之间的旋转满足
 *      `cosφ = a·b`、`sinφ = |a×b|`，故 Rodrigues 公式的两项系数由点积与
 *      叉积直接给出——没有 sincos 融合风险，逐位可复现（`00 篇` P6）。
 *      唯一的三角函数是角度**读数**用的 `atan2`：它不在 sincos 融合路径上，
 *      且同输入逐位可复现。
 *
 *      **法向翻转时 roll 有确定延续**：来源与目标法向反向时转轴不定，按
 *      `03 篇` §3.2 的约定以 roll 为转轴旋转 π，roll 本身原样保留。
 *
 *      **退化一律返回错误码，不静默产出 NaN/Inf**：非单位刀轴、与刀轴不正交的
 *      roll、零长度 roll、零长度刀轴各有各的码，调用方据此区分"输入不合法"
 *      与"方向不存在"。
 *------------------------------------------------------------------------------
 *  依赖:   math/axisField、math/pos、core/status
 *  导出:   XnAxis_Transport、XnAxis_Slerp
 *  不变量: 成功路径上 roll 输出恒为单位长度且与目标刀轴正交；失败路径不改写
 *          任何出参；角度读数恒落在 [0, π]
 *  线程:   immutable（纯函数，无共享可变状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L1 数学契约补齐组：由 CAM 原型迁入）
 *============================================================================*/

#include "XN/Math/AxisField.h"

#include <math.h>

namespace {

/// 单位向量长度判据（相对误差）。
constexpr double kUnitEps = 1e-9;

/// 平行判据：sinφ 小于此值即按"同向/反向"退化处理。
constexpr double kParallelEps = 1e-12;

/// 构造三分量向量。
XnVec3 MakeVec(double x, double y, double z)
{
    XnVec3 v = { x, y, z };
    return v;
}

/// 向量乘标量。
XnVec3 ScaleVec(XnVec3 a, double s)
{
    return MakeVec(a.x * s, a.y * s, a.z * s);
}

/// 点积。
double DotVec(XnVec3 a, XnVec3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/// 叉积。
XnVec3 CrossVec(XnVec3 a, XnVec3 b)
{
    return MakeVec(a.y * b.z - a.z * b.y,
                   a.z * b.x - a.x * b.z,
                   a.x * b.y - a.y * b.x);
}

/// 模长。
double LenVec(XnVec3 a)
{
    return sqrt(DotVec(a, a));
}

/// 分量是否全为有限值。
bool FiniteVec(XnVec3 a)
{
    return isfinite(a.x) && isfinite(a.y) && isfinite(a.z);
}

}  // namespace

// ── 平行输运（roll 参考的传播） ────────────────────────────────────────────────
extern "C" XnStatus XnAxis_Transport(const XnAxis* from, const XnAxis* to,
                                    const XnRoll* roll, XnRoll* rollOut,
                                    double* angleRadOut)
{
    if (from == nullptr || to == nullptr || roll == nullptr || rollOut == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnVec3 a = *from;
    const XnVec3 b = *to;
    const XnVec3 t = *roll;

    if (!FiniteVec(a) || !FiniteVec(b) || !FiniteVec(t)) {
        return XN_MATH_DEGENERATE;
    }
    const double la = LenVec(a);
    const double lb = LenVec(b);
    if (!(la > 0.0) || !(lb > 0.0)) {
        return XN_MATH_SINGULAR;      // 零长度刀轴：无方向可定向
    }
    if (fabs(la - 1.0) > kUnitEps || fabs(lb - 1.0) > kUnitEps) {
        return XN_MATH_DEGENERATE;    // 输入不是单位向量
    }
    if (fabs(DotVec(t, a)) > kUnitEps) {
        return XN_MATH_DEGENERATE;    // roll 参考未与刀轴正交
    }
    const double lt = LenVec(t);
    if (!(lt > 0.0)) {
        return XN_MATH_DEGENERATE;    // roll 零长度
    }
    const XnVec3 tUnit = ScaleVec(t, 1.0 / lt);

    /* cosφ = a·b、sinφ = |a×b|：两项都由闭式给出，旋转量全程不碰 sin/cos。 */
    const double c = DotVec(a, b);          // cosφ
    const XnVec3 cross = CrossVec(a, b);
    const double s = LenVec(cross);         // sinφ
    const double angle = atan2(s, c);       // φ ∈ [0, π]（仅用于角度读数）

    XnVec3 tNext = tUnit;
    if (s > kParallelEps) {
        /* Rodrigues：t' = t·cosφ + (k×t)·sinφ + k·(k·t)·(1−cosφ)，k = (a×b)/sinφ */
        const XnVec3 k = ScaleVec(cross, 1.0 / s);
        const XnVec3 kxt = CrossVec(k, tUnit);
        const double kdot = DotVec(k, tUnit);
        tNext = MakeVec(tUnit.x * c + kxt.x * s + k.x * kdot * (1.0 - c),
                        tUnit.y * c + kxt.y * s + k.y * kdot * (1.0 - c),
                        tUnit.z * c + kxt.z * s + k.z * kdot * (1.0 - c));
    }
    /* 同向（c > 0）：roll 原样保留；反向（c < 0）：绕 roll 旋转 π，roll 不变
       ——03 篇 §3.2 的翻转约定，保证 roll 有确定延续而非任选。 */

    const double ln = LenVec(tNext);
    if (!(ln > 0.0)) {
        return XN_MATH_DEGENERATE;
    }
    tNext = ScaleVec(tNext, 1.0 / ln);
    if (angleRadOut != nullptr) {
        *angleRadOut = angle;
    }
    *rollOut = tNext;
    return XN_OK;
}

// ── 球面线性插值 ──────────────────────────────────────────────────────────────
extern "C" XnStatus XnAxis_Slerp(const XnAxis* v0, const XnAxis* v1, double t,
                                 XnAxis* out)
{
    if (v0 == nullptr || v1 == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(t) || t < 0.0 || t > 1.0) {
        return XN_BAD_PARAM;
    }
    const XnVec3 a = *v0;
    const XnVec3 b = *v1;
    if (!FiniteVec(a) || !FiniteVec(b)) {
        return XN_MATH_DEGENERATE;
    }
    const double l0 = LenVec(a);
    const double l1 = LenVec(b);
    if (!(l0 > 0.0) || !(l1 > 0.0)) {
        return XN_MATH_SINGULAR;      // 零长度刀轴
    }
    if (fabs(l0 - 1.0) > kUnitEps || fabs(l1 - 1.0) > kUnitEps) {
        return XN_MATH_DEGENERATE;    // 输入不是单位向量
    }
    const double c = DotVec(a, b);
    const XnVec3 cross = CrossVec(a, b);
    const double s = LenVec(cross);
    if (s <= kParallelEps) {
        if (c > 0.0) {
            *out = a;                  // 同向：无旋转可插
            return XN_OK;
        }
        return XN_MATH_DEGENERATE;     // 反向：最短弧不唯一
    }
    const double omega = atan2(s, c);
    const double so = sin(omega);
    if (!(fabs(so) > kParallelEps)) {
        return XN_MATH_DEGENERATE;
    }
    /* ⚠ 分量线性插值再归一化被明令禁止：它改变角度随时间的分布，角速度不可控
       （08 篇 §4.2）。故按球面插值原式求权重。 */
    const double w0 = sin((1.0 - t) * omega) / so;
    const double w1 = sin(t * omega) / so;
    const XnVec3 r = MakeVec(w0 * a.x + w1 * b.x,
                             w0 * a.y + w1 * b.y,
                             w0 * a.z + w1 * b.z);
    const double lr = LenVec(r);
    if (!(lr > 0.0)) {
        return XN_MATH_DEGENERATE;
    }
    *out = ScaleVec(r, 1.0 / lr);
    return XN_OK;
}
