/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Entry.cpp
 *  模块:   math（L1 CAM 数学） / entry（进刀几何判据与参数化）
 *  职责:   螺旋进刀的自交与撞壁判据、摆线与 HSM 的啮合弧角及径向切深实现
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **失败掩码是失败的原因，必须在失败路径上写出**：判据不通过时调用方要
 *      知道"哪几条不过"才能改参数，故 `XnEntry_HelixCheck` 在返回
 *      `XN_MATH_SELF_INTERSECT` 的同时写出掩码；只有数值退化与参数非法这两类
 *      失败才不改写出参（它们与判据无关，没有"哪几条不过"可言）。
 *
 *      **数值退化与工艺判据分属两类错误码**：半径非正、螺距非正、刃数非正等
 *      是数值退化（`XN_MATH_DEGENERATE`），撞壁、相邻圈自交等是工艺判据
 *      不通过（`XN_MATH_SELF_INTERSECT`）——前者是输入非法，后者要交 L6
 *      改参数。
 *
 *      **两个半径不混用**：`rcOsc` 是摆线振荡圆半径，`rBall` 是刀球半径；
 *      摆线族用前者、HSM 族用后者，各绑定各的公式。
 *
 *      **契约缺口 ⑨（第三类浮点入参，D-94）**：入参是**结构体指针** ⇒ 浮点字段
 *      藏在**签名之外** ⇒ 只按入口签名枚举**必然漏掉**这一类。现象——`wallRadius`
 *      / `clearance` / `fluteLen` 非有限时，`radius + rEff <= wallRadius − clearance`
 *      与 `turns·pitch <= fluteLen` 两个判据**恒为 false** ⇒ 判据静默失效（报的是
 *      工艺判据不通过，不是"参数非法"）；`radialPitch` 非有限时
 *      `radialPitch > 0.0` 恒为 false ⇒ **该项检查被静默跳过**（判据直接消失）；
 *      `cx` / `cy` / `z0` 非有限 ⇒ 螺旋点带 NaN 进 IR。依据——D-94（枚举口径不
 *      完整）、D-88（探针优先于读码）。处置——逐字段有限性校验（**位模式判据**，
 *      见文件内的有限性判据宏 XN_FINITE），置于**任何
 *      落笔之前**（失败时出参逐字节未改写）；**既有守卫的判据与错误码原样保留**。
 *      待裁——全树同类入口由门禁 `tools/structfloat.py` 驱动清零。
 *------------------------------------------------------------------------------
 *  依赖:   math/entry、math/pos、core/status
 *  导出:   XnEntry_HelixCheck、XnEntry_HelixAngle、XnEntry_HelixPoint、
 *          XnEntry_TrochoidEngage、XnEntry_HsmEngageAngle、
 *          XnEntry_TrochoidArcAngles、XnEntry_TrochoidStepFromApRad、
 *          XnEntry_TrochoidPoint
 *  不变量: 成功路径上出参恒有限；除判据失败路径外不改写任何出参
 *  线程:   immutable（纯函数，无共享可变状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev4  W218：浮点有限性判据改**位模式判据**（零契约变更）——
 *                    两笔账一起消：① **Dev(`-O0`) 构型**下本 TU 的 `isfinite`
 *                    解析到 libstdc++ 的**外部函数** `std::isfinite(double)`
 *                    （实测：目标文件里 `R_X86_64_PLT32 std::isfinite(double)`
 *                    重定位 43 条）⇒ 「逐字段判有限」＝「逐字段跨 TU 调用」；
 *                    ② **Release(`-O3`) 构型**下守卫 `helixOptsFinite` 是**未内联的
 *                    独立符号**（函数体 53 条指令）且把入口既有守卫**已判过的 5 个
 *                    字段**又查了一遍 ⇒ 一次守卫 ≈ 63 条指令。改用与 `isfinite`
 *                    **逐条等价**的位模式判据（IEEE-754 binary64：非有限 ⟺ 阶码字段
 *                    全 1；**宏** ⇒ 任何优化级别下都就地展开，`-O0` 下也不退化成
 *                    函数调用）并让守卫**可内联** ⇒ ① 跨 TU 调用归零；② 内联后
 *                    编译器把那 5 个重复检查**公共子表达式消除**掉。
 *                    **字段集合、判据、错误码、失败路径一字未改**。
 *      2026-10-20  rev3  W64：`XnTrochoidOpts` 改名 `XnEntryTrochoidOpts`
 *                    （**布局零变化**；消除与 L6 同名类型的 ODR 违规，D-109）
 *      2026-10-20  rev2  W56：结构体入参的浮点字段拒非有限值（D-94 第三类漏项）
 *      2026-10-19  rev1  初版（L1 数学契约补齐组：由 CAM 原型迁入）
 *============================================================================*/

#include "XN/Math/Entry.h"

#include <bit>
#include <math.h>
#include <stdint.h>

namespace {

/// 圆周率（内部一律弧度；出口/入口才转度）。
constexpr double kPi = 3.14159265358979323846;

/// 构造三分量向量。
XnVec3 MakeVec(double x, double y, double z)
{
    XnVec3 v = { x, y, z };
    return v;
}

/// 向量加。
XnVec3 AddVec(XnVec3 a, XnVec3 b)
{
    return MakeVec(a.x + b.x, a.y + b.y, a.z + b.z);
}

/// IEEE-754 binary64 的**阶码掩码**（11 位阶码全 1 ⇒ 该 double 是 Inf 或 NaN）。
constexpr uint64_t kExpMask = 0x7FF0000000000000ull;

/// 判定一个 double 是否**有限**（位模式判据；**宏** ⇒ 任何优化级别下都无函数调用）。
///
/// @note **为什么不用 `isfinite`**：在 `Dev` 构型（`-O0`）下本 TU 的 `isfinite`
///       解析到 libstdc++ 的 `std::isfinite(double)`——**外部函数**（实测：目标
///       文件里 `R_X86_64_PLT32 std::isfinite(double)` 重定位 43 条）⇒ 每判一次
///       「是否有限」都付一次**跨 TU 调用**；D-94 的守卫一次要判 12 个字段
///       ⇒ 一次守卫 = 12 次跨 TU 调用。
/// @note **为什么是宏而不是内联函数**：`-O0`（`Dev` 构型）下编译器**不做任何
///       内联** ⇒ 内联函数退化成一次**本地函数调用**（带栈帧开销）⇒ 比 libm
///       的外部调用**更贵**（实测：T-09 指令数 +20.8%）。宏在**任何**优化级别
///       下都**就地展开**为纯表达式 ⇒ 两种构型同一条代码路径、同一份语义。
/// @note **语义逐条等价**：`isfinite(x)` 为真 ⟺ x 既非 Inf 也非 NaN ⟺ x 的
///       **阶码字段不是全 1**（IEEE-754 binary64）⇒ 位模式判据与 `isfinite`
///       对**每一个** double 给出相同答案（含 NaN、±Inf、次正规数、±0、
///       ±DBL_MAX）⇒ **错误码与失败路径一字不改**。
/// @note 判据是**整数**运算、且**实参只读一次** ⇒ 编译器可把它当纯表达式做
///       **公共子表达式消除**（同一字段在同一路径上被查两次时只算一次）。
#define XN_FINITE(v) \
    ((std::bit_cast<uint64_t>(v) & kExpMask) != kExpMask)

/// 判定螺旋选项的**全部浮点字段**是否有限（**第三类浮点入参**，D-94）
///
/// @note 入参本身是结构体指针 ⇒ 浮点字段藏在签名之外 ⇒ 只按入口签名枚举
///       **必然漏掉**这一类（D-94 的审计方法论补一条）。`NaN` 让区间/比较判据
///       **恒为 false** ⇒ 判据静默失效；`±Inf` 让判据退化为无意义的界。
/// @note 本判据置于**既有守卫之后**：半径/螺距/圈数/有效半径/单齿进给五项的
///       既有守卫（判据与错误码 `XN_MATH_DEGENERATE`）**原样保留**，不被改写。
/// @note **实现换法（W218，零契约变更）**：判据的**字段集合与顺序一字未改**，
///       只把「逐字段判有限」的实现从跨 TU 调用换成**位模式判据**
///       （有限性判据宏 XN_FINITE），并让本函数**可内联** ⇒ ① 消掉 12 次跨 TU
///       调用；② 内联后编译器能把「入口既有守卫已判过的字段」（半径/螺距/圆心
///       X/Y/起点 Z）**公共子表达式消除**掉 ⇒ 同一字段不再查两遍。
inline bool helixOptsFinite(const XnHelixOpts* o)
{
    return XN_FINITE(o->cx) && XN_FINITE(o->cy) && XN_FINITE(o->z0) &&
           XN_FINITE(o->radius) && XN_FINITE(o->pitch) && XN_FINITE(o->turns) &&
           XN_FINITE(o->rEff) && XN_FINITE(o->wallRadius) && XN_FINITE(o->clearance) &&
           XN_FINITE(o->fz) && XN_FINITE(o->fluteLen) && XN_FINITE(o->radialPitch);
}

/// 判定摆线/HSM 选项的**全部浮点字段**是否有限（**第三类浮点入参**，D-94）
///
/// @note 同 `helixOptsFinite`：**逐字段**审计该结构体携带的全部浮点字段——
///       未被本入口公式用到的字段同样不得携带非有限值（调用方会把同一份选项
///       结构体复用于多个入口，字段里的 NaN 会在别的入口静默失效）。
inline bool trochoidOptsFinite(const XnEntryTrochoidOpts* o)
{
    return XN_FINITE(o->rcOsc) && XN_FINITE(o->rBall) && XN_FINITE(o->ae) &&
           XN_FINITE(o->v) && XN_FINITE(o->omega);
}

}  // namespace

// ── 螺旋进刀判据 ──────────────────────────────────────────────────────────────
extern "C" XnStatus XnEntry_HelixCheck(const XnHelixOpts* opts, int32_t* failMask)
{
    if (opts == nullptr || failMask == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnHelixOpts))) {
        return XN_BAD_PARAM;
    }

    /* 数值退化先行：这些是输入非法，与"哪条工艺判据不过"无关。 */
    if (!(opts->radius > 0.0) || !XN_FINITE(opts->radius)) {
        return XN_MATH_DEGENERATE;      // H5：半径非退化
    }
    if (!(opts->pitch > 0.0) || !XN_FINITE(opts->pitch)) {
        return XN_MATH_DEGENERATE;
    }
    if (!(opts->turns > 0.0) || !XN_FINITE(opts->turns)) {
        return XN_MATH_DEGENERATE;
    }
    if (!(opts->rEff >= 0.0) || !XN_FINITE(opts->rEff)) {
        return XN_MATH_DEGENERATE;
    }
    if (opts->teeth <= 0) {
        return XN_MATH_DEGENERATE;
    }
    if (!(opts->fz > 0.0) || !XN_FINITE(opts->fz)) {
        return XN_MATH_DEGENERATE;
    }
    /* **第三类浮点入参（D-94）**：`wallRadius` / `clearance` / `fluteLen` /
       `radialPitch` / `cx` / `cy` / `z0` 非有限时，H1/H4/径向螺距三个判据
       **恒为 false 或被静默跳过** ⇒ 判据静默失效。校验置于**任何落笔之前**
       ⇒ 失败时 `*failMask` 逐字节未改写。 */
    if (!helixOptsFinite(opts)) {
        return XN_BAD_PARAM;
    }

    int32_t mask = 0;
    /* H1 撞壁：r_h + R_eff ≤ r_wall − clearance */
    if (!(opts->radius + opts->rEff <= opts->wallRadius - opts->clearance)) {
        mask |= XN_HELIX_FAIL_WALL;
    }
    /* H2 相邻圈不自交：p > z·fz（每转下降量必须大于每转送进量） */
    if (!(opts->pitch > static_cast<double>(opts->teeth) * opts->fz)) {
        mask |= XN_HELIX_FAIL_SELF;
    }
    /* H3 螺旋角 ∈ [2°, 10°]：θ_h = atan(p/(2π·r_h)) */
    const double helixDeg = atan2(opts->pitch, 2.0 * kPi * opts->radius) * 180.0 / kPi;
    if (!(helixDeg >= 2.0 && helixDeg <= 10.0)) {
        mask |= XN_HELIX_FAIL_ANGLE;
    }
    /* H4 圈数与刃长相容：n·p ≤ fluteLen */
    if (!(opts->turns * opts->pitch <= opts->fluteLen)) {
        mask |= XN_HELIX_FAIL_FLUTE;
    }
    /* 径向螺距判据：每转径向推进量 ≤ 2·R_eff（刀具须宽于径向推进量） */
    if (opts->radialPitch > 0.0 && !(opts->radialPitch <= 2.0 * opts->rEff)) {
        mask |= XN_HELIX_FAIL_RADIAL;
    }

    /* 掩码是失败原因本身，必须在失败路径上写出（调用方据此改参数）。 */
    *failMask = mask;
    return (mask != 0) ? XN_MATH_SELF_INTERSECT : XN_OK;
}

// ── 螺旋角 ────────────────────────────────────────────────────────────────────
extern "C" XnStatus XnEntry_HelixAngle(const XnHelixOpts* opts, double* angleDegOut)
{
    if (opts == nullptr || angleDegOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnHelixOpts))) {
        return XN_BAD_PARAM;
    }
    if (!(opts->radius > 0.0) || !XN_FINITE(opts->radius)) {
        return XN_MATH_DEGENERATE;
    }
    if (!(opts->pitch > 0.0) || !XN_FINITE(opts->pitch)) {
        return XN_MATH_DEGENERATE;
    }
    /* **第三类浮点入参（D-94）**：本入口只用到 `radius` / `pitch`，但入参结构体
       携带的**其余浮点字段**同样须有限（同一份选项会复用于多个入口，字段里的
       非有限值会在别的入口静默失效）。校验置于**任何落笔之前**。 */
    if (!helixOptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    *angleDegOut = atan2(opts->pitch, 2.0 * kPi * opts->radius) * 180.0 / kPi;
    return XN_OK;
}

// ── 螺旋参数化求点 ────────────────────────────────────────────────────────────
extern "C" XnStatus XnEntry_HelixPoint(const XnHelixOpts* opts, double theta,
                                       XnVec3* ptOut)
{
    if (opts == nullptr || ptOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnHelixOpts))) {
        return XN_BAD_PARAM;
    }
    if (!(opts->radius > 0.0) || !XN_FINITE(opts->radius)) {
        return XN_MATH_DEGENERATE;
    }
    if (!(opts->pitch > 0.0) || !XN_FINITE(opts->pitch)) {
        return XN_MATH_DEGENERATE;
    }
    if (opts->sense != 1 && opts->sense != -1) {
        return XN_BAD_PARAM;
    }
    if (!XN_FINITE(theta) || !XN_FINITE(opts->cx) || !XN_FINITE(opts->cy) ||
        !XN_FINITE(opts->z0)) {
        return XN_MATH_DEGENERATE;
    }
    /* **第三类浮点入参（D-94）**：其余浮点字段（`turns` / `rEff` / `wallRadius` /
       `clearance` / `fz` / `fluteLen` / `radialPitch`）同样须有限 ⇒ 显式报错，
       不静默忽略。校验置于**任何落笔之前** ⇒ 失败时 `*ptOut` 逐字节未改写。 */
    if (!helixOptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    /* x = cx + r_h·cosθ；y = cy + r_h·sinθ；z = z0 − σ·(p/2π)·θ */
    const double cs = cos(theta);
    const double sn = sin(theta);
    *ptOut = MakeVec(opts->cx + opts->radius * cs,
                     opts->cy + opts->radius * sn,
                     opts->z0 - static_cast<double>(opts->sense) *
                               (opts->pitch / (2.0 * kPi)) * theta);
    return XN_OK;
}

// ── 摆线啮合弧角与自动径向切深 ────────────────────────────────────────────────
extern "C" XnStatus XnEntry_TrochoidEngage(const XnEntryTrochoidOpts* opts,
                                            double* thetaRadOut, double* apRadOut)
{
    if (opts == nullptr || thetaRadOut == nullptr || apRadOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnEntryTrochoidOpts))) {
        return XN_BAD_PARAM;
    }
    const double rc = opts->rcOsc;
    const double ae = opts->ae;
    if (!(rc > 0.0) || !XN_FINITE(rc)) {
        return XN_MATH_DEGENERATE;      // 摆动圆半径非正
    }
    if (!(ae >= 0.0) || !XN_FINITE(ae)) {
        return XN_MATH_DEGENERATE;      // 径向步距为负
    }
    /* **第三类浮点入参（D-94）**：`rBall` / `v` / `omega` 虽不参与本公式，仍须
       有限（同一份选项会复用于 HSM 入口，非有限值在那里静默失效）。 */
    if (!trochoidOptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    /* θ = 2·arctan(ae/(2·Rc))；ap_rad = 2·Rc·(1 − Rc/sqrt(Rc² + (ae/2)²)) */
    const double half = ae / (2.0 * rc);
    const double beta = atan(half);
    const double hyp  = sqrt(rc * rc + (ae * 0.5) * (ae * 0.5));
    if (!(hyp > 0.0)) {
        return XN_MATH_DEGENERATE;
    }
    *thetaRadOut = 2.0 * beta;
    *apRadOut = 2.0 * rc * (1.0 - rc / hyp);
    return XN_OK;
}

// ── HSM 啮合弧角（球头刀族） ──────────────────────────────────────────────────
extern "C" XnStatus XnEntry_HsmEngageAngle(const XnEntryTrochoidOpts* opts,
                                           double* thetaRadOut)
{
    if (opts == nullptr || thetaRadOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnEntryTrochoidOpts))) {
        return XN_BAD_PARAM;
    }
    const double rBall = opts->rBall;
    const double ae = opts->ae;
    if (!(rBall > 0.0) || !XN_FINITE(rBall)) {
        return XN_MATH_DEGENERATE;      // 刀球半径非正
    }
    if (!(ae >= 0.0) || !XN_FINITE(ae)) {
        return XN_MATH_DEGENERATE;
    }
    /* **第三类浮点入参（D-94）**：`rcOsc` / `v` / `omega` 虽不参与本公式，仍须
       有限（同一份选项会复用于摆线族入口，非有限值在那里静默失效）。 */
    if (!trochoidOptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    /* θ = 2·arctan(ae/(2·R_ball))（07 篇 §13） */
    *thetaRadOut = 2.0 * atan(ae / (2.0 * rBall));
    return XN_OK;
}

// ── 摆线循环圆的前进/回退弧角 ─────────────────────────────────────────────────
extern "C" XnStatus XnEntry_TrochoidArcAngles(const XnEntryTrochoidOpts* opts,
                                               double* cutRadOut, double* retRadOut)
{
    if (opts == nullptr || cutRadOut == nullptr || retRadOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnEntryTrochoidOpts))) {
        return XN_BAD_PARAM;
    }
    const double rc = opts->rcOsc;
    const double omega = opts->omega;
    const double v = opts->v;
    if (!(rc > 0.0) || !XN_FINITE(rc)) {
        return XN_MATH_DEGENERATE;
    }
    if (!(omega > 0.0) || !XN_FINITE(omega)) {
        return XN_MATH_DEGENERATE;      // 摆动频率非正
    }
    if (!(v >= 0.0) || !XN_FINITE(v)) {
        return XN_MATH_DEGENERATE;
    }
    /* **第三类浮点入参（D-94）**：`rBall` / `ae` 虽不参与本公式，仍须有限。 */
    if (!trochoidOptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    const double alpha = v / (rc * omega);
    if (!(alpha >= 0.0) || !(alpha < 1.0)) {
        /* α → 1 时退化为一个圆、刀具几乎原地打转，03 篇 §4.2 判为不可用 */
        return XN_MATH_DEGENERATE;
    }
    const double ret = 2.0 * acos(alpha);
    *retRadOut = ret;
    *cutRadOut = 2.0 * kPi - ret;
    return XN_OK;
}

// ── 由目标径向切深反解径向步距（精确解） ─────────────────────────────────────
extern "C" XnStatus XnEntry_TrochoidStepFromApRad(const XnEntryTrochoidOpts* opts,
                                                  double apRad, double* aeOut)
{
    if (opts == nullptr || aeOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnEntryTrochoidOpts))) {
        return XN_BAD_PARAM;
    }
    const double rc = opts->rcOsc;
    if (!(rc > 0.0) || !XN_FINITE(rc)) {
        return XN_MATH_DEGENERATE;
    }
    if (!(apRad >= 0.0) || !XN_FINITE(apRad)) {
        return XN_MATH_DEGENERATE;
    }
    /* **第三类浮点入参（D-94）**：`rBall` / `ae` / `v` / `omega` 虽不参与本
       公式，仍须有限（同一份选项会复用于摆线族入口）。 */
    if (!trochoidOptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    const double limit = 2.0 * rc;
    if (apRad >= limit) {
        return XN_MATH_DEGENERATE;      // 径向切深不可能达到 2·Rc
    }
    /* ap_rad = 2·Rc·(1 − Rc/sqrt(Rc² + (ae/2)²)) 的精确反解：
       ae = 2·Rc·sqrt(1/(1 − ap_rad/(2·Rc))² − 1) */
    const double inv = 1.0 / (1.0 - apRad / limit);
    const double u2  = rc * rc * (inv * inv - 1.0);
    if (!(u2 >= 0.0)) {
        return XN_MATH_DEGENERATE;
    }
    *aeOut = 2.0 * sqrt(u2);
    return XN_OK;
}

// ── 摆线刀心轨迹求点 ──────────────────────────────────────────────────────────
extern "C" XnStatus XnEntry_TrochoidPoint(const XnEntryTrochoidOpts* opts, double t,
                                          XnVec3* ptOut)
{
    if (opts == nullptr || ptOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnEntryTrochoidOpts))) {
        return XN_BAD_PARAM;
    }
    const double rc = opts->rcOsc;
    const double omega = opts->omega;
    const double v = opts->v;
    if (!(rc > 0.0) || !XN_FINITE(rc)) {
        return XN_MATH_DEGENERATE;
    }
    if (!(omega > 0.0) || !XN_FINITE(omega)) {
        return XN_MATH_DEGENERATE;
    }
    if (!XN_FINITE(v) || !XN_FINITE(t)) {
        return XN_MATH_DEGENERATE;
    }
    /* **第三类浮点入参（D-94）**：`rBall` / `ae` 虽不参与本公式，仍须有限。 */
    if (!trochoidOptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    const double phase = omega * t;
    const double sn = sin(phase);
    const double cs = cos(phase);
    /* C(t) = (v·t, 0)；T(t) = C(t) + R_c·(sin(ωt), −cos(ωt)) */
    const XnVec3 center = MakeVec(v * t, 0.0, 0.0);
    const XnVec3 offset = MakeVec(rc * sn, -rc * cs, 0.0);
    *ptOut = AddVec(center, offset);
    return XN_OK;
}

/// 有限性判据是**文件内私有**的：宏在文件末尾收回 ⇒ 不会漏到本 TU 之外。
#undef XN_FINITE
