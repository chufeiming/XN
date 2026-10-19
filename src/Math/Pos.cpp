/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Pos.cpp
 *  模块:   math（L1 CAM 数学） / pos（位置与向量）
 *  职责:   刀轴单位化与物理单位换算的契约实现
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **归一化失败时不改写是本文件最要紧的契约细节**：刀轴长度为 0 时
 *      *axis 保持调用方原值，调用方据此判定"此处无有效刀轴"。改写成零向量
 *      会让"无刀轴"与"刀轴为零"不可区分，而后者在运动学解算里会解出错误
 *      的旋转角——这正是五轴刀路最经典的一类偏差来源。
 *
 *      **单位换算只允许在本文件这一个边界发生**（Pos.h 的单位纪律）：引擎
 *      内部恒为 mm / mm·min⁻¹ / rpm，线速 m/min 只出现在恒线速路径上。
 *      长度换算用精确因子（1 in = 25.4 mm、1 m = 1000 mm），走"先折到毫米
 *      基点、再从基点折出"，避免成对因子表里 0.0393701… 这类无限小数引入
 *      的额外舍入。
 *
 *      **不可换算的组合一律拒绝**：转速只受主轴档位与机床限位约束、不经
 *      长度单位；秒是报表单位。故 mm→rpm、mm→mm·min⁻¹ 一律返回 XN_BAD_PARAM，
 *      绝不"瞎算一个数"——那会让上游拿到物理上无意义的进给值。
 *------------------------------------------------------------------------------
 *  依赖:   core/status
 *  导出:   XnAxis_Normalize、XnUnit_Convert
 *  不变量: 成功路径下 |*axis| == 1（双精度内）；失败路径不改写任何出参；
 *          换算结果恒有限
 *  线程:   immutable（纯函数，无共享可变状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L1 CAM 数学实现组）
 *============================================================================*/

#include "XN/Math/Pos.h"

#include <math.h>

namespace {

/// 长度单位到毫米基点的**精确**因子（1 in = 25.4 mm 精确；1 m = 1000 mm 精确）。
constexpr double kMmPerInch  = 25.4;
constexpr double kMmPerMeter = 1000.0;

/// 单位族（内部实现用；不进公共头）。
enum XnUnitFamily {
    XN_UF_LENGTH,   ///< 长度族：mm / inch / m
    XN_UF_FEED,     ///< 进给（线速）族：mm·min⁻¹ / m·min⁻¹
    XN_UF_RPM,      ///< 转速族：rpm（除恒等外不可换算）
    XN_UF_TIME,     ///< 时间族：秒（报表用，除恒等外不可换算）
    XN_UF_INVALID   ///< 未登记的单位值
};

/// 取单位所属族；未登记的单位值返回 XN_UF_INVALID。
XnUnitFamily FamilyOf(XnUnit u)
{
    switch (u) {
    case XN_UNIT_MM:      return XN_UF_LENGTH;
    case XN_UNIT_INCH:    return XN_UF_LENGTH;
    case XN_UNIT_M:       return XN_UF_LENGTH;
    case XN_UNIT_MM_MIN:  return XN_UF_FEED;
    case XN_UNIT_M_MIN:   return XN_UF_FEED;
    case XN_UNIT_RPM:     return XN_UF_RPM;
    case XN_UNIT_SEC:     return XN_UF_TIME;
    default:              return XN_UF_INVALID;
    }
}

/// 长度 → 毫米基点。
double ToMillimetres(double v, XnUnit u)
{
    if (u == XN_UNIT_INCH) {
        return v * kMmPerInch;
    }
    if (u == XN_UNIT_M) {
        return v * kMmPerMeter;
    }
    return v;   // XN_UNIT_MM
}

/// 毫米基点 → 目标长度单位。
double FromMillimetres(double mm, XnUnit u)
{
    if (u == XN_UNIT_INCH) {
        return mm / kMmPerInch;
    }
    if (u == XN_UNIT_M) {
        return mm / kMmPerMeter;
    }
    return mm;   // XN_UNIT_MM
}

}  // namespace

// ── 刀轴单位化 ──────────────────────────────────────────────────────────────
extern "C" XnStatus XnAxis_Normalize(XnAxis* axis)
{
    if (axis == nullptr) {
        return XN_BAD_PARAM;
    }

    /* 判平方而非判模长：平方没有 sqrt 的边界舍入，且极小长度的平方下溢为 0，
       于是"长度恰为 0"与"长度小到平方下溢"落在同一分支里——两者在几何上
       都是没有方向的输入。判据写成 !(lenSq > 0.0) 而非 lenSq <= 0.0：NaN 的
       比较恒为假，否定式可把 NaN 输入一并挡在成功路径之外（不裸比较浮点）。 */
    const double lenSq = axis->x * axis->x + axis->y * axis->y + axis->z * axis->z;
    if (!(lenSq > 0.0) || !isfinite(lenSq)) {
        /* **失败不改写**：*axis 保持调用方原值，调用方据此判定"此处无有效
           刀轴"，而不是拿到一个被写成零的向量。 */
        return XN_MATH_SINGULAR;
    }

    /* 先算模长再逐分量相除，而不是先取 1/len 连乘：连乘会把倒数的舍入误差
       一次性摊到三个分量上，逐分量相除则各自只经历一次正确舍入。 */
    const double len = sqrt(lenSq);
    axis->x /= len;
    axis->y /= len;
    axis->z /= len;
    return XN_OK;
}

// ── 物理单位换算 ────────────────────────────────────────────────────────────
extern "C" XnStatus XnUnit_Convert(double value, XnUnit from, XnUnit to,
                                   double* converted)
{
    if (converted == nullptr) {
        return XN_BAD_PARAM;
    }
    /* 非有限输入直接拒绝：任何换算都不可能把 NaN/Inf 变成有限值，放行等于
       让脏值进入引擎（Pos.h 的"无 NaN/Inf 进入引擎"不变量）。 */
    if (!isfinite(value)) {
        return XN_BAD_PARAM;
    }

    const XnUnitFamily fromFam = FamilyOf(from);
    const XnUnitFamily toFam   = FamilyOf(to);
    if (fromFam == XN_UF_INVALID || toFam == XN_UF_INVALID) {
        return XN_BAD_PARAM;   // 未登记的单位值
    }
    if (from == to) {
        *converted = value;    // 恒等：含 rpm→rpm、sec→sec
        return XN_OK;
    }
    if (fromFam != toFam) {
        /* 跨族不可换算：mm→rpm、mm→mm·min⁻¹、rpm→sec …… 一律拒绝 */
        return XN_BAD_PARAM;
    }

    if (fromFam == XN_UF_LENGTH) {
        *converted = FromMillimetres(ToMillimetres(value, from), to);
        return XN_OK;
    }
    if (fromFam == XN_UF_FEED) {
        const double mmPerMin = (from == XN_UNIT_M_MIN) ? (value * kMmPerMeter) : value;
        *converted = (to == XN_UNIT_M_MIN) ? (mmPerMin / kMmPerMeter) : mmPerMin;
        return XN_OK;
    }

    /* 转速族与时间族除恒等外没有换算语义：转速只受主轴档位与机床限位约束 */
    return XN_BAD_PARAM;
}
