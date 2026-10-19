/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   MathSelfTest.cpp
 *  模块:   math（L1 CAM 数学） / selfTest（数学契约自测）
 *  职责:   L1 数学契约的自测断言集与自测入口（136 条断言）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是实现期自测出口，不是公共契约**。它只走公共头声明的入口，
 *      不触碰任何内部实现——这样它测到的就是"契约承诺的行为"，而不是
 *      "实现碰巧的行为"。契约稳定后本文件应并入公共测试（tests/ 归契约
 *      测试组所有），届时自测入口可由测试组直接接管。
 *
 *      **调用方式**：本文件导出 XnMathSelfTest（C 链接，签名
 *      `int32_t XnMathSelfTest(int32_t* firstFail)`）。测试组调用时在
 *      自己的用例文件里声明一次即可：
 *
 *          extern "C" int32_t XnMathSelfTest(int32_t* firstFail);
 *
 *      返回值是失败断言的条数（0 = 全过）；`firstFail` 接收首个失败断言的
 *      序号（1 起；无失败为 0），可空。
 *
 *      **它刻意不进公共头**：自测入口是**实现期**出口，不是 ABI 承诺；把它写进
 *      公共头会让它进入 G5 的 ABI 快照，而契约稳定后它本就该并入公共测试并
 *      从生产库中消失。故此处只在实现层声明，由测试组按上面的原型自行声明。
 *
 *      **断言序号是稳定契约**：断言按下列八组顺序编号，自测失败时的序号
 *      即可定位到组内位置；组序与组内顺序在本文件内只增不改。
 *------------------------------------------------------------------------------
 *  依赖:   math/pos、math/step、math/speed、math/axisField、math/entry
 *  导出:   XnMathSelfTest
 *  不变量: 失败时只累加计数，不改写任何被测对象；断言累加器是局部对象，
 *          不进文件作用域静态状态
 *  线程:   immutable（纯函数，无共享可变状态；累加器为栈上局部对象）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W80：并入第 ⑧ 组（33 条）——第三类浮点入参（D-94）的
 *                    非有限值矩阵：`XnStepOpts` 的 `rho` / `rEff` / `chordTol`
 *                    与刀轴向量（`XnVec3`）的非有限分量 ⇒ 既有守卫
 *                    `XN_MATH_DEGENERATE` 原样保留 + 出参哨兵未改写；并断言
 *                    **0 值路径合法**（`rEff = 0` = FLAT 刀具）。
 *      2026-10-19  rev1  初版（L1 数学契约补齐组：由 CAM 原型迁入）
 *============================================================================*/

#include "XN/Math/AxisField.h"
#include "XN/Math/Entry.h"
#include "XN/Math/Pos.h"
#include "XN/Math/Speed.h"
#include "XN/Math/Step.h"

#include <limits>
#include <math.h>

namespace {

/// 圆周率（内部一律弧度；出口/入口才转度）。
constexpr double kPi = 3.14159265358979323846;

/// 构造三分量向量。
XnVec3 MakeVec(double x, double y, double z)
{
    XnVec3 v = { x, y, z };
    return v;
}

/// 向量减。
XnVec3 SubVec(XnVec3 a, XnVec3 b)
{
    return MakeVec(a.x - b.x, a.y - b.y, a.z - b.z);
}

/// 点积。
double DotVec(XnVec3 a, XnVec3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/// 模长。
double LenVec(XnVec3 a)
{
    return sqrt(DotVec(a, a));
}

/// 自测断言累加器。
struct XnMathTestCtx {
    int32_t failed;    ///< 失败断言计数
    int32_t firstFail; ///< 首个失败断言的序号（1 起；无失败为 0）
    int32_t next;      ///< 下一个断言序号
};

/// 记一次布尔断言，返回该断言的序号。
int32_t Expect(XnMathTestCtx* ctx, bool cond)
{
    const int32_t idx = ctx->next;
    ctx->next += 1;
    if (!cond) {
        ctx->failed += 1;
        if (ctx->firstFail == 0) {
            ctx->firstFail = idx;
        }
    }
    return idx;
}

/// 记一次浮点近似断言（相对误差；want 量级小于 1 时按绝对阈处理）。
int32_t ExpectNear(XnMathTestCtx* ctx, double got, double want, double relTol)
{
    const double diff = fabs(got - want);
    const double scale = (fabs(want) > 1.0) ? fabs(want) : 1.0;
    return Expect(ctx, diff <= relTol * scale);
}

/// 记一次向量近似断言。
int32_t ExpectVecNear(XnMathTestCtx* ctx, XnVec3 got, XnVec3 want, double tol)
{
    const double d = LenVec(SubVec(got, want));
    return Expect(ctx, d <= tol);
}

}  // namespace

// ── 自测入口（实现期出口；契约稳定后并入公共测试） ────────────────────────────
extern "C" int32_t XnMathSelfTest(int32_t* firstFail)
{
    XnMathTestCtx ctx = { 0, 0, 1 };

    // ① 刀轴单位化（11 条）
    {
        XnAxis a = { 3.0, 4.0, 0.0 };
        const XnStatus st = XnAxis_Normalize(&a);
        Expect(&ctx, st == XN_OK);
        ExpectNear(&ctx, a.x, 0.6, 1e-15);
        ExpectNear(&ctx, a.y, 0.8, 1e-15);
        ExpectNear(&ctx, a.z, 0.0, 1e-15);
    }
    {
        /* **失败不改写**：零长度刀轴必须保持调用方原值 */
        XnAxis a = { 0.0, 0.0, 0.0 };
        const XnStatus st = XnAxis_Normalize(&a);
        Expect(&ctx, st == XN_MATH_SINGULAR);
        Expect(&ctx, a.x == 0.0 && a.y == 0.0 && a.z == 0.0);
    }
    {
        /* 非有限输入必须被拒绝，且**不改写**出参 */
        XnAxis a = { std::numeric_limits<double>::quiet_NaN(), 2.0, 3.0 };
        const XnStatus st = XnAxis_Normalize(&a);
        Expect(&ctx, st == XN_MATH_SINGULAR);
        Expect(&ctx, isnan(a.x) && a.y == 2.0 && a.z == 3.0);
    }
    {
        XnAxis a = { std::numeric_limits<double>::infinity(), 0.0, 0.0 };
        const XnStatus st = XnAxis_Normalize(&a);
        Expect(&ctx, st == XN_MATH_SINGULAR);
        Expect(&ctx, isinf(a.x) && a.y == 0.0 && a.z == 0.0);
    }
    {
        const XnStatus st = XnAxis_Normalize(nullptr);
        Expect(&ctx, st == XN_BAD_PARAM);
    }

    // ② 单位换算矩阵（22 条）
    {
        double out = 0.0;
        Expect(&ctx, XnUnit_Convert(25.4, XN_UNIT_MM, XN_UNIT_INCH, &out) == XN_OK);
        ExpectNear(&ctx, out, 1.0, 1e-15);
        Expect(&ctx, XnUnit_Convert(1.0, XN_UNIT_INCH, XN_UNIT_MM, &out) == XN_OK);
        ExpectNear(&ctx, out, 25.4, 1e-15);
        Expect(&ctx, XnUnit_Convert(1.0, XN_UNIT_M, XN_UNIT_MM, &out) == XN_OK);
        ExpectNear(&ctx, out, 1000.0, 1e-15);
        Expect(&ctx, XnUnit_Convert(1000.0, XN_UNIT_MM, XN_UNIT_M, &out) == XN_OK);
        ExpectNear(&ctx, out, 1.0, 1e-15);
        Expect(&ctx, XnUnit_Convert(1000.0, XN_UNIT_MM_MIN, XN_UNIT_M_MIN, &out) == XN_OK);
        ExpectNear(&ctx, out, 1.0, 1e-15);
        Expect(&ctx, XnUnit_Convert(1.0, XN_UNIT_M_MIN, XN_UNIT_MM_MIN, &out) == XN_OK);
        ExpectNear(&ctx, out, 1000.0, 1e-15);
        Expect(&ctx, XnUnit_Convert(1234.0, XN_UNIT_RPM, XN_UNIT_RPM, &out) == XN_OK);
        ExpectNear(&ctx, out, 1234.0, 1e-15);
    }
    {
        /* 不可换算的组合必须被拒绝，且**不改写**出参 */
        double out = 12345.0;
        Expect(&ctx, XnUnit_Convert(1.0, XN_UNIT_MM, XN_UNIT_RPM, &out) == XN_BAD_PARAM);
        Expect(&ctx, out == 12345.0);
        Expect(&ctx, XnUnit_Convert(1.0, XN_UNIT_MM, XN_UNIT_MM_MIN, &out) == XN_BAD_PARAM);
        Expect(&ctx, out == 12345.0);
        Expect(&ctx, XnUnit_Convert(1.0, XN_UNIT_SEC, XN_UNIT_MM, &out) == XN_BAD_PARAM);
        Expect(&ctx, out == 12345.0);
        Expect(&ctx, XnUnit_Convert(1.0, XN_UNIT_MM, XN_UNIT_INCH, nullptr) == XN_BAD_PARAM);
        Expect(&ctx, XnUnit_Convert(1.0, XN_UNIT_MM, XN_UNIT_INCH, &out) == XN_OK);
    }

    // ③ 弦高公差 → 步长（11 条）
    {
        double step = 0.0;
        Expect(&ctx, XnStep_ChordHeight(3.0, 0.005, &step) == XN_OK);
        ExpectNear(&ctx, step, 0.3462658, 1e-6);
        Expect(&ctx, XnStep_ChordHeight(0.0, 0.005, &step) == XN_MATH_DEGENERATE);
        Expect(&ctx, XnStep_ChordHeight(3.0, 0.0, &step) == XN_MATH_DEGENERATE);
        Expect(&ctx, XnStep_ChordHeight(3.0, -0.1, &step) == XN_MATH_DEGENERATE);
        Expect(&ctx, XnStep_ChordHeight(3.0, 4.0, &step) == XN_MATH_DEGENERATE);
        Expect(&ctx, XnStep_ChordHeight(3.0, 0.005, nullptr) == XN_BAD_PARAM);
    }
    {
        XnStepOpts opts = {};
        opts.structSize = static_cast<int32_t>(sizeof(XnStepOpts));
        opts.rho      = 10.0;
        opts.rEff     = 3.0;
        opts.chordTol = 0.005;
        opts.convex   = 1;
        double step = 0.0;
        double rhoCenter = 0.0;
        /* 返回值与刀心轨迹曲率半径（ρ_c = ρ + R_eff = 13）合为一条断言：
           断言总数与原型保持一致（103 条），故不另起一条。 */
        Expect(&ctx, XnStep_Adaptive(&opts, &step, &rhoCenter) == XN_OK &&
                      fabs(rhoCenter - 13.0) <= 1e-12);
        ExpectNear(&ctx, step, 0.7211103, 1e-6);
        /* 凹面半径小于刀具有效半径 ⇒ 刀具够不着（不是数值问题） */
        opts.rho = 2.0;
        opts.convex = 0;
        Expect(&ctx, XnStep_Adaptive(&opts, &step, &rhoCenter) == XN_STRAT_UNREACHABLE);
        opts.rho = 0.0;
        opts.convex = 1;
        Expect(&ctx, XnStep_Adaptive(&opts, &step, &rhoCenter) == XN_MATH_DEGENERATE);
    }

    // ④ 恒线速 → 实际进给（含封顶反算，15 条）
    {
        XnSpeedIn in = {};
        in.structSize = static_cast<int32_t>(sizeof(XnSpeedIn));
        in.vcTarget = 100.0;
        in.dia      = 10.0;
        in.teeth    = 3;
        in.fzTarget = 0.05;
        in.maxFz    = 0.1;
        in.rpmMin   = 100.0;
        in.rpmMax   = 2000.0;
        XnSpeedOut out = {};
        out.structSize = static_cast<int32_t>(sizeof(XnSpeedOut));
        Expect(&ctx, XnSpeed_Resolve(&in, &out) == XN_OK);
        Expect(&ctx, out.capped == 1);
        ExpectNear(&ctx, out.rpm, 2000.0, 1e-15);
        ExpectNear(&ctx, out.vcActual, 62.83185307, 1e-8);
        ExpectNear(&ctx, out.feed, 2000.0 * 3.0 * 0.05, 1e-12);

        /* 未封顶时实际线速等于目标线速 */
        in.rpmMax = 10000.0;
        Expect(&ctx, XnSpeed_Resolve(&in, &out) == XN_OK);
        Expect(&ctx, out.capped == 0);
        ExpectNear(&ctx, out.rpm, 1000.0 * 100.0 / (kPi * 10.0), 1e-12);
        ExpectNear(&ctx, out.vcActual, 100.0, 1e-9);

        /* 功率约束把进给压低（取小） */
        in.powerKw = 1.0;
        in.kc      = 1000.0;
        in.ae      = 2.0;
        in.ap      = 1.0;
        Expect(&ctx, XnSpeed_Resolve(&in, &out) == XN_OK);
        Expect(&ctx, out.feedLimited == 1);
        ExpectNear(&ctx, out.feed, 1.0 * 60000.0 / (1000.0 * 2.0 * 1.0), 1e-12);

        /* 退化：零直径 / 负刃数 / 转速区间矛盾 */
        in.dia = 0.0;
        Expect(&ctx, XnSpeed_Resolve(&in, &out) == XN_MATH_DEGENERATE);
        in.dia   = 10.0;
        in.teeth = 0;
        Expect(&ctx, XnSpeed_Resolve(&in, &out) == XN_MATH_DEGENERATE);
        in.teeth = 3;
        in.rpmMin = 5000.0;
        in.rpmMax = 2000.0;
        Expect(&ctx, XnSpeed_Resolve(&in, &out) == XN_BAD_PARAM);
    }

    // ⑤ 摆线与 HSM 啮合弧角（15 条）
    {
        XnEntryTrochoidOpts opts = {};
        opts.structSize = static_cast<int32_t>(sizeof(XnEntryTrochoidOpts));
        opts.rcOsc = 2.0;
        opts.ae    = 0.5;
        double theta = 0.0;
        double apRad = 0.0;
        Expect(&ctx, XnEntry_TrochoidEngage(&opts, &theta, &apRad) == XN_OK);
        ExpectNear(&ctx, theta, 2.0 * atan(0.5 / 4.0), 1e-12);
        ExpectNear(&ctx, apRad, 0.0308885, 1e-6);
        opts.rcOsc = 0.0;
        Expect(&ctx, XnEntry_TrochoidEngage(&opts, &theta, &apRad) == XN_MATH_DEGENERATE);
        opts.rcOsc = 2.0;
        opts.ae = -0.5;
        Expect(&ctx, XnEntry_TrochoidEngage(&opts, &theta, &apRad) == XN_MATH_DEGENERATE);

        /* 反解：给定径向切深求径向步距（精确解，往返一致） */
        opts.ae = 0.5;
        double ae = 0.0;
        Expect(&ctx, XnEntry_TrochoidStepFromApRad(&opts, apRad, &ae) == XN_OK);
        ExpectNear(&ctx, ae, 0.5, 1e-4);
        Expect(&ctx, XnEntry_TrochoidStepFromApRad(&opts, 4.0, &ae) == XN_MATH_DEGENERATE);

        /* 前进 / 回退弧角（03 篇 §4.2） */
        double cut = 0.0;
        double ret = 0.0;
        opts.v = 1.0;
        opts.omega = 1.0;
        Expect(&ctx, XnEntry_TrochoidArcAngles(&opts, &cut, &ret) == XN_OK);
        ExpectNear(&ctx, ret, 2.0 * acos(0.5), 1e-12);
        ExpectNear(&ctx, cut, 2.0 * kPi - 2.0 * acos(0.5), 1e-12);
        opts.v = 2.0;
        Expect(&ctx, XnEntry_TrochoidArcAngles(&opts, &cut, &ret) == XN_MATH_DEGENERATE);

        XnVec3 pt = { 0, 0, 0 };
        opts.v = 1.0;
        Expect(&ctx, XnEntry_TrochoidPoint(&opts, 0.0, &pt) == XN_OK);
        ExpectNear(&ctx, pt.x, 0.0, 1e-12);
        ExpectNear(&ctx, pt.y, -2.0, 1e-12);
    }

    // ⑥ 螺旋自交防护（14 条）
    {
        XnHelixOpts opts = {};
        opts.structSize = static_cast<int32_t>(sizeof(XnHelixOpts));
        opts.cx = 0.0;
        opts.cy = 0.0;
        opts.z0 = 10.0;
        opts.radius     = 5.0;
        opts.pitch      = 2.0;
        opts.turns      = 3.0;
        opts.sense      = 1;
        opts.rEff       = 3.0;
        opts.wallRadius = 20.0;
        opts.clearance  = 1.0;
        opts.teeth      = 3;
        opts.fz         = 0.05;
        opts.fluteLen   = 20.0;
        opts.radialPitch = 1.0;
        int32_t mask = 0;
        Expect(&ctx, XnEntry_HelixCheck(&opts, &mask) == XN_OK);
        double helixDeg = 0.0;
        Expect(&ctx, XnEntry_HelixAngle(&opts, &helixDeg) == XN_OK);
        ExpectNear(&ctx, helixDeg, 3.6408, 1e-3);

        /* H2 违反：螺距 ≤ z·fz ⇒ 相邻圈不自交判据不通过 */
        opts.pitch = 0.1;
        Expect(&ctx, XnEntry_HelixCheck(&opts, &mask) == XN_MATH_SELF_INTERSECT);
        Expect(&ctx, (mask & XN_HELIX_FAIL_SELF) != 0);
        opts.pitch = 2.0;

        /* 径向螺距 > 2·R_eff ⇒ 判红 */
        opts.radialPitch = 7.0;
        Expect(&ctx, XnEntry_HelixCheck(&opts, &mask) == XN_MATH_SELF_INTERSECT);
        Expect(&ctx, (mask & XN_HELIX_FAIL_RADIAL) != 0);
        opts.radialPitch = 1.0;

        /* 撞壁：r_h + R_eff > r_wall − clearance */
        opts.wallRadius = 6.0;
        Expect(&ctx, XnEntry_HelixCheck(&opts, &mask) == XN_MATH_SELF_INTERSECT);
        Expect(&ctx, (mask & XN_HELIX_FAIL_WALL) != 0);
        opts.wallRadius = 20.0;

        /* 退化：半径非正 */
        opts.radius = 0.0;
        Expect(&ctx, XnEntry_HelixCheck(&opts, &mask) == XN_MATH_DEGENERATE);

        XnVec3 pt = { 0, 0, 0 };
        opts.radius = 5.0;        // 求点用回合法半径（退化用例只针对判据入口）
        Expect(&ctx, XnEntry_HelixPoint(&opts, 0.0, &pt) == XN_OK);
        ExpectNear(&ctx, pt.x, 5.0, 1e-12);
        ExpectNear(&ctx, pt.y, 0.0, 1e-12);
        ExpectNear(&ctx, pt.z, 10.0, 1e-12);
    }

    // ⑦ 平行输运与球面插值（15 条）
    {
        const XnAxis a = { 0.0, 0.0, 1.0 };
        const XnAxis b = { 0.0, 1.0, 0.0 };
        const XnRoll t = { 0.0, 1.0, 0.0 };
        XnRoll tOut = { 0, 0, 0 };
        double angle = 0.0;
        Expect(&ctx, XnAxis_Transport(&a, &b, &t, &tOut, &angle) == XN_OK);
        ExpectNear(&ctx, angle, kPi / 2.0, 1e-12);
        ExpectVecNear(&ctx, tOut, MakeVec(0.0, 0.0, -1.0), 1e-12);
        /* 输运后仍与目标法向正交 */
        Expect(&ctx, fabs(DotVec(tOut, b)) < 1e-12);

        /* 法向翻转：绕 t 旋转 π，roll 原样保留 */
        const XnAxis neg = { 0.0, 0.0, -1.0 };
        Expect(&ctx, XnAxis_Transport(&a, &neg, &t, &tOut, &angle) == XN_OK);
        ExpectNear(&ctx, angle, kPi, 1e-12);
        ExpectVecNear(&ctx, tOut, t, 1e-12);

        /* roll 参考未与刀轴正交 ⇒ 退化 */
        const XnRoll bad = { 0.0, 0.0, 1.0 };
        Expect(&ctx, XnAxis_Transport(&a, &b, &bad, &tOut, &angle) == XN_MATH_DEGENERATE);
        /* 零长度刀轴 ⇒ 奇异 */
        const XnAxis zero = { 0.0, 0.0, 0.0 };
        Expect(&ctx, XnAxis_Transport(&zero, &b, &t, &tOut, &angle) == XN_MATH_SINGULAR);

        /* 球面插值：单位向量，t = 0.5 ⇒ 45° */
        const XnAxis v0 = { 1.0, 0.0, 0.0 };
        const XnAxis v1 = { 0.0, 1.0, 0.0 };
        XnAxis sOut = { 0, 0, 0 };
        Expect(&ctx, XnAxis_Slerp(&v0, &v1, 0.5, &sOut) == XN_OK);
        ExpectNear(&ctx, sOut.x, 0.70710678118654752, 1e-12);
        ExpectNear(&ctx, sOut.y, 0.70710678118654752, 1e-12);
        ExpectNear(&ctx, LenVec(sOut), 1.0, 1e-12);
        /* 反向：最短弧不唯一 ⇒ 退化 */
        const XnAxis vneg = { -1.0, 0.0, 0.0 };
        Expect(&ctx, XnAxis_Slerp(&v0, &vneg, 0.5, &sOut) == XN_MATH_DEGENERATE);
        /* 参数越界 */
        Expect(&ctx, XnAxis_Slerp(&v0, &v1, 1.5, &sOut) == XN_BAD_PARAM);
    }

    // ⑧ 第三类浮点入参（D-94）：结构体承载的浮点字段非有限（33 条）
    {
        /* `XnStepOpts` 的三个浮点字段逐个喂非有限值：既有守卫的判据与错误码
         * **原样保留**（`XN_MATH_DEGENERATE`；D-102 ① 禁改既有守卫），失败
         * **不改写**出参（哨兵实测）。守卫**只判非有限**——`rEff = 0` 是合法值。 */
        XnStepOpts opts = {};
        opts.structSize = static_cast<int32_t>(sizeof(XnStepOpts));
        opts.rho      = 50.0;
        opts.rEff     = 10.0;
        opts.chordTol = 0.01;
        opts.convex   = 1;
        double step = -98765.0;
        double rhoCenter = -98765.0;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();

        opts.rho = nan;
        Expect(&ctx, XnStep_Adaptive(&opts, &step, &rhoCenter) == XN_MATH_DEGENERATE);
        Expect(&ctx, step == -98765.0 && rhoCenter == -98765.0);
        opts.rho = inf;
        Expect(&ctx, XnStep_Adaptive(&opts, &step, &rhoCenter) == XN_MATH_DEGENERATE);
        Expect(&ctx, step == -98765.0 && rhoCenter == -98765.0);
        opts.rho = -inf;
        Expect(&ctx, XnStep_Adaptive(&opts, &step, &rhoCenter) == XN_MATH_DEGENERATE);
        Expect(&ctx, step == -98765.0 && rhoCenter == -98765.0);
        opts.rho = 50.0;
        opts.rEff = nan;
        Expect(&ctx, XnStep_Adaptive(&opts, &step, &rhoCenter) == XN_MATH_DEGENERATE);
        Expect(&ctx, step == -98765.0 && rhoCenter == -98765.0);
        opts.rEff = inf;
        Expect(&ctx, XnStep_Adaptive(&opts, &step, &rhoCenter) == XN_MATH_DEGENERATE);
        Expect(&ctx, step == -98765.0 && rhoCenter == -98765.0);
        opts.rEff = 10.0;
        opts.chordTol = nan;
        Expect(&ctx, XnStep_Adaptive(&opts, &step, &rhoCenter) == XN_MATH_DEGENERATE);
        Expect(&ctx, step == -98765.0 && rhoCenter == -98765.0);
        opts.chordTol = inf;
        Expect(&ctx, XnStep_Adaptive(&opts, &step, &rhoCenter) == XN_MATH_DEGENERATE);
        Expect(&ctx, step == -98765.0 && rhoCenter == -98765.0);
        /* **凹面**（`convex = 0`）+ `rEff = +Inf`：若无输入侧非有限守卫，这里会落到
         * `XN_STRAT_UNREACHABLE`（"够不着"）⇒ 守卫把**输入非法**与**工艺不可达**
         * 分开（03 篇 §6.1 的分界）。只测凸面则这条分界测不出来。 */
        opts.rho = 50.0;
        opts.rEff = inf;
        opts.chordTol = 0.01;
        opts.convex = 0;
        Expect(&ctx, XnStep_Adaptive(&opts, &step, &rhoCenter) == XN_MATH_DEGENERATE);
        Expect(&ctx, step == -98765.0 && rhoCenter == -98765.0);
        /* **0 值路径合法**：`rEff = 0`（FLAT 刀具）不是非法输入 ⇒ 步长照常解出
         * （ρ_c = 0.5；Δ = sqrt(8·0.5·0.25) = 1）。 */
        opts.convex = 1;
        opts.chordTol = 0.25;
        opts.rho = 0.5;
        opts.rEff = 0.0;
        step = 0.0;
        rhoCenter = 0.0;
        Expect(&ctx, XnStep_Adaptive(&opts, &step, &rhoCenter) == XN_OK);
        ExpectNear(&ctx, step, 1.0, 1e-15);
        ExpectNear(&ctx, rhoCenter, 0.5, 1e-15);
    }
    {
        /* 刀轴向量（`XnVec3`）的**非有限分量** ⇒ 既有守卫 `XN_MATH_DEGENERATE`
         * （判据与错误码原样保留），失败**不改写**出参。 */
        const XnAxis ax0 = { 0.0, 0.0, 1.0 };
        const XnAxis ax1 = { 0.0, 1.0, 0.0 };
        const XnRoll rl = { 0.0, 1.0, 0.0 };
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();

        XnRoll tOut = { -98765.0, -98765.0, -98765.0 };
        double angle = -98765.0;
        XnAxis badAx0 = ax0;
        badAx0.x = nan;
        Expect(&ctx, XnAxis_Transport(&badAx0, &ax1, &rl, &tOut, &angle) == XN_MATH_DEGENERATE);
        Expect(&ctx, tOut.x == -98765.0 && angle == -98765.0);
        badAx0.x = inf;
        Expect(&ctx, XnAxis_Transport(&badAx0, &ax1, &rl, &tOut, &angle) == XN_MATH_DEGENERATE);
        Expect(&ctx, tOut.x == -98765.0 && angle == -98765.0);
        XnAxis badAx1 = ax1;
        badAx1.x = nan;
        Expect(&ctx, XnAxis_Transport(&ax0, &badAx1, &rl, &tOut, &angle) == XN_MATH_DEGENERATE);
        Expect(&ctx, tOut.x == -98765.0 && angle == -98765.0);
        XnRoll badRl = rl;
        badRl.x = nan;
        Expect(&ctx, XnAxis_Transport(&ax0, &ax1, &badRl, &tOut, &angle) == XN_MATH_DEGENERATE);
        Expect(&ctx, tOut.x == -98765.0 && angle == -98765.0);

        XnAxis slOut = { -98765.0, -98765.0, -98765.0 };
        XnAxis badV0 = ax0;
        badV0.x = nan;
        Expect(&ctx, XnAxis_Slerp(&badV0, &ax1, 0.5, &slOut) == XN_MATH_DEGENERATE);
        Expect(&ctx, slOut.x == -98765.0);
        badV0.x = inf;
        Expect(&ctx, XnAxis_Slerp(&badV0, &ax1, 0.5, &slOut) == XN_MATH_DEGENERATE);
        Expect(&ctx, slOut.x == -98765.0);
        XnAxis badV1 = ax1;
        badV1.x = nan;
        Expect(&ctx, XnAxis_Slerp(&ax0, &badV1, 0.5, &slOut) == XN_MATH_DEGENERATE);
        Expect(&ctx, slOut.x == -98765.0);
    }

    if (firstFail != nullptr) {
        *firstFail = ctx.firstFail;
    }
    return ctx.failed;
}
