/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestMath.cpp
 *  模块:   tests / Unit（L2 单元层）/ math（L1 CAM 数学的解析对照）
 *  职责:   对 src/Math/ 的五个实现做**与解析解对照**的行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件替代骨架期的 `Unit.MathPending` 占位**。该占位的 SKIP 理由写的是
 *      "`src/Math/` 无实现，此刻写断言只会得到链接期幽灵 API 错误"——而该目录
 *      已有 6 个实现文件（Pos / Step / Speed / AxisField / Entry / MathSelfTest），
 *      理由早已不成立。实现已落地，占位即告失效，故改为真实断言。
 *
 *      **断言标准是"解析对照"而非"与上一次运行一致"**（02 篇 §3 M1 出口判据）：
 *      每条数值断言都写出**闭式解**作为期望值，容差来源逐条注明。理由是
 *      "快照对照"只能发现"变了"，发现不了"一开始就错"；而本层的每个原语都有
 *      独立的教科书解析解，用它做期望值才能同时钉住**正确性**与**稳定性**。
 *
 *      **失败路径不改写出参是本层的核心契约之一**（各头 @note）：
 *      调用方据此判定"本次未算出结果"，而不是拿到一个半写出的数值。故本文件
 *      对每条失败路径都用**哨兵值**占位后调用，再断言哨兵原样保留。
 *
 *      **不可达与数值退化是两回事**（03 篇 §6.1 的明文裁决）：凹面曲率半径小于
 *      刀具有效半径时，正确的错误码是 `XN_STRAT_UNREACHABLE`（工艺问题：换把
 *      更小的刀），而 `XN_MATH_DEGENERATE` 表示输入非法。两者混用会让诊断层
 *      把锅甩给错误的一方，故本文件对这条分界单独断言。
 *
 *      **第三类浮点入参（D-94）**：入参是**结构体指针** ⇒ 浮点字段藏在签名之外
 *      ⇒ 只按入口签名枚举必然漏掉这一类。本文件对 `XnSpeedIn` 与
 *      `XnHelixOpts` / `XnEntryTrochoidOpts` 的**每个浮点字段**喂 `NaN` / `±Inf`，
 *      断言**新增守卫的字段**返回 `XN_BAD_PARAM`、**既有守卫的字段**仍返回
 *      `XN_MATH_DEGENERATE`（既有守卫的判据与错误码原样保留），且两种失败都
 *      **不改写调用方出参**（哨兵实测）。
 *
 *      **有限但极端 ≠ 非法**（W218 补的「假阳性」护栏）：守卫只拒「**非有限**」
 *      ⇒ `DBL_MAX` / 最小正规数 / 次正规数 / `±0` 这些**有限**的值必须**仍被接受**
 *      （不得被误拒成 `XN_BAD_PARAM`）。判据收紧错一边（把有限当非有限）在这里
 *      判红；既有守卫对非正值的判决（`XN_MATH_DEGENERATE`）**照旧**。
 *
 *      **W80 补齐 `XnStepOpts` 与 `XnVec3`（刀轴）两条结构体承载**：前者的
 *      `rho` / `rEff` / `chordTol`、后者的三分量，逐字段喂非有限值 ⇒ 既有守卫
 *      仍返回 `XN_MATH_DEGENERATE` 且出参哨兵未改写。**0 值路径合法**
 *      （`rEff = 0` = FLAT 刀具）⇒ 守卫只判非有限，不把 0 判成非法。
 *      **合法路径用位模式硬判据**（D-93）：精确可表示量（`rho_c = 0.5`、
 *      `Δ = sqrt(1) = 1`、同向刀轴的 roll 原样保留）**逐位**比较，不用容差。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Math/Pos.h、
 *           XN/Math/Step.h、XN/Math/Speed.h、XN/Math/AxisField.h、XN/Math/Entry.h
 *  导出:   用例 Unit.MathAxisNormalize / Unit.MathUnitConvert /
 *          Unit.MathStepAdaptive / Unit.MathStepChordHeight /
 *          Unit.MathSpeedResolve / Unit.MathAxisTransport / Unit.MathSlerp
 *  不变量: 成功路径上步长恒为正且有限、转速落在区间内、roll 恒为单位长度；
 *          失败路径不改写任何出参
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev5  W245：★ **消掉负向测试自身的枚举域 UB**（M1/M2）——
 *                    `Unit.MathUnitConvert` 此前用 `static_cast<XnUnit>(99)`
 *                    构造「未登记的单位值」⇒ **域外的 `int→E` 转换本身就是
 *                    UB**（W241 的 C1；UBSan **不**检查枚举**转换** ⇒ 仓内
 *                    「零报告」不等于「无 UB」）⇒ 改为**按位注入**值域内但
 *                    **未登记**的 id（7）⇒ 引擎仍拒（`XN_BAD_PARAM`）⇒
 *                    **断言含义不变**，且**零 UBSan 报告**。
 *      2026-10-22  rev4  W218：并入**有限但极端的值不得被守卫误拒**的断言
 *                    （`DBL_MAX` / `-DBL_MAX` / 最小正规数 / 次正规数 / `±0`
 *                    × 螺旋 12 字段 ⇒ 新增守卫**不得**返回 `XN_BAD_PARAM`）——
 *                    有限性判据的「假阳性」护栏：判据收紧错一边（把有限当非有限）
 *                    在这里判红
 *      2026-10-20  rev3  W80：并入 `XnStepOpts` / `XnVec3`（刀轴）的第三类浮点
 *                    入参非有限值矩阵（逐字段 `NaN` / `±Inf` ⇒ `XN_MATH_DEGENERATE`
 *                    + 出参哨兵未改写）+ **0 值路径合法**与**位模式硬判据**断言
 *      2026-10-20  rev2  W56：并入第三类浮点入参（D-94）的非有限值矩阵
 *                    （`XnSpeedIn` / `XnHelixOpts` / `XnEntryTrochoidOpts` 逐字段）
 *      2026-10-20  rev1  初版（W27 测试组：把 `Unit.MathPending` 占位用例
 *                    改写为对 src/Math/ 的解析对照断言）
 *============================================================================*/
#include "XN/Math/AxisField.h"
#include "XN/Math/Entry.h"
#include "XN/Math/Pos.h"
#include "XN/Math/Speed.h"
#include "XN/Math/Step.h"

#include <stdint.h>
#include <string.h>

#include <limits>
#include <math.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 弧度常量（与实现同值；只用于构造解析期望值）。
constexpr double kPi = 3.14159265358979323846;

/// 哨兵值：用于证明失败路径**不改写**调用方出参。
constexpr double kSentinel = -98765.0;

/// 判定是否为 NaN（用于证明失败路径未写入出参）。
bool IsNan(double v)
{
    return v != v;
}

/// 浮点位模式（**位模式硬判据**，D-93）。
/// @note 精确可表示量（90° / 45° / 0.5 …）逐位比较，**不用容差**——容差会把
///       "差一个 ulp" 的回归放过，而位模式不会。FK 派生量（经 libm）才用容差 1e-9。
uint64_t BitsOf(double v)
{
    uint64_t u = 0;
    memcpy(&u, &v, sizeof(u));
    return u;
}

/// 非有限浮点样本（第三类浮点入参的"坏值"全集：D-94）。
struct BadFloat {
    const char* name;  ///< 样本名（NaN / +Inf / −Inf）
    double      value; ///< 样本值
};

/// 坏值全集：**逐个**喂（不抽样）——`NaN` 与 `±Inf` 的失效机理不同
/// （`NaN` 让比较判据恒为 false，`±Inf` 让判据退化为无意义的界）。
const BadFloat kBadFloats[3] = {
    { "NaN",  std::numeric_limits<double>::quiet_NaN() },
    { "+Inf", HUGE_VAL },
    { "-Inf", -HUGE_VAL },
};

/// 构造三分量向量。
XnVec3 Vec(double x, double y, double z)
{
    XnVec3 v = { x, y, z };
    return v;
}

/// 向量模长。
double Len(XnVec3 v)
{
    return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

/// 点积。
double Dot(XnVec3 a, XnVec3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

} // namespace

// ── 刀轴单位化：成功路径长度归一，失败路径**不改写** ───────────────────────
XN_TEST(Unit, MathAxisNormalize)
{
    /* 非单位向量按原方向归一（长度判据用平方，无 sqrt 的边界舍入）。 */
    XnAxis a = Vec(0.0, 0.0, 5.0);
    XN_CHECK_STATUS(XnAxis_Normalize(&a));
    XN_CHECK_NEAR(a.x, 0.0, 1e-15, "解析：(0,0,5)/5 ⇒ x 分量恰为 0");
    XN_CHECK_NEAR(a.y, 0.0, 1e-15, "解析：(0,0,5)/5 ⇒ y 分量恰为 0");
    XN_CHECK_NEAR(a.z, 1.0, 1e-15, "解析：(0,0,5)/5 ⇒ z 分量恰为 1");
    XN_CHECK_NEAR(Len(a), 1.0, 1e-15, "解析：归一后模长恒为 1");

    /* 3-4-5 三角：逐分量相除（不是连乘倒数）⇒ 0.6 / 0.8。 */
    XnAxis b = Vec(3.0, 4.0, 0.0);
    XN_CHECK_STATUS(XnAxis_Normalize(&b));
    XN_CHECK_NEAR(b.x, 0.6, 1e-15, "解析：3/5 = 0.6");
    XN_CHECK_NEAR(b.y, 0.8, 1e-15, "解析：4/5 = 0.8");
    XN_CHECK_NEAR(b.z, 0.0, 1e-15, "解析：0/5 = 0");
    XN_CHECK_NEAR(Len(b), 1.0, 1e-15, "解析：归一后模长恒为 1");

    /* 已是单位向量：归一后逐位不变（幂等）。 */
    XnAxis c = Vec(0.0, 0.0, 1.0);
    XN_CHECK_STATUS(XnAxis_Normalize(&c));
    XN_CHECK_NEAR(c.x, 0.0, 1e-15, "解析：单位向量归一后 x 不变");
    XN_CHECK_NEAR(c.y, 0.0, 1e-15, "解析：单位向量归一后 y 不变");
    XN_CHECK_NEAR(c.z, 1.0, 1e-15, "解析：单位向量归一后 z 不变");

    /* 零长度：奇异，且**不改写**出参（调用方据此判定"此处无有效刀轴"）。
     * 防的回归：失败时把刀轴写成零 ⇒ "无刀轴"与"刀轴为零"不可区分，
     * 运动学会解出错误的旋转角（五轴刀路最经典的偏差来源）。 */
    XnAxis zero = Vec(0.0, 0.0, 0.0);
    XN_CHECK_STATUS_EQ(XnAxis_Normalize(&zero), XN_MATH_SINGULAR);
    XN_CHECK_NEAR(zero.x, 0.0, 0.0, "解析：失败不改写出参 ⇒ x 保持 0");
    XN_CHECK_NEAR(zero.y, 0.0, 0.0, "解析：失败不改写出参 ⇒ y 保持 0");
    XN_CHECK_NEAR(zero.z, 0.0, 0.0, "解析：失败不改写出参 ⇒ z 保持 0");

    /* NaN 输入同样判奇异，且**不改写**（若失败时被写成 0，本行会红）。
     * 防的回归：失败路径写了出参 ⇒ 脏值进入引擎。 */
    XnAxis nanAxis = Vec(std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0);
    XN_CHECK_TRUE(IsNan(nanAxis.x));
    XN_CHECK_STATUS_EQ(XnAxis_Normalize(&nanAxis), XN_MATH_SINGULAR);
    XN_CHECK_TRUE(IsNan(nanAxis.x));

    /* 空指针：参数非法。 */
    XN_CHECK_STATUS_EQ(XnAxis_Normalize(nullptr), XN_BAD_PARAM);
}

// ── 单位换算：只在同族内换算，跨族一律拒绝 ─────────────────────────────────
XN_TEST(Unit, MathUnitConvert)
{
    double out = 0.0;

    /* 长度族：1 in = 25.4 mm 精确、1 m = 1000 mm 精确。 */
    XN_CHECK_STATUS(XnUnit_Convert(25.4, XN_UNIT_MM, XN_UNIT_INCH, &out));
    XN_CHECK_NEAR(out, 1.0, 1e-15, "解析：25.4 mm / 25.4 = 1 in（精确因子）");

    XN_CHECK_STATUS(XnUnit_Convert(1.0, XN_UNIT_INCH, XN_UNIT_MM, &out));
    XN_CHECK_NEAR(out, 25.4, 1e-15, "解析：1 in × 25.4 = 25.4 mm（精确因子）");

    XN_CHECK_STATUS(XnUnit_Convert(1.0, XN_UNIT_M, XN_UNIT_MM, &out));
    XN_CHECK_NEAR(out, 1000.0, 1e-12, "解析：1 m × 1000 = 1000 mm（精确因子）");

    XN_CHECK_STATUS(XnUnit_Convert(1000.0, XN_UNIT_MM, XN_UNIT_M, &out));
    XN_CHECK_NEAR(out, 1.0, 1e-12, "解析：1000 mm / 1000 = 1 m（精确因子）");

    /* 进给族：mm/min ↔ m/min。 */
    XN_CHECK_STATUS(XnUnit_Convert(100.0, XN_UNIT_MM_MIN, XN_UNIT_M_MIN, &out));
    XN_CHECK_NEAR(out, 0.1, 1e-15, "解析：100 mm/min ÷ 1000 = 0.1 m/min");

    XN_CHECK_STATUS(XnUnit_Convert(1.0, XN_UNIT_M_MIN, XN_UNIT_MM_MIN, &out));
    XN_CHECK_NEAR(out, 1000.0, 1e-12, "解析：1 m/min × 1000 = 1000 mm/min");

    /* 同单位走**恒等**路径（不换算）：m/min → m/min 仍是 1，不是 1000。 */
    XN_CHECK_STATUS(XnUnit_Convert(1.0, XN_UNIT_M_MIN, XN_UNIT_M_MIN, &out));
    XN_CHECK_NEAR(out, 1.0, 0.0, "解析：同单位恒等，位级不变");

    /* 恒等：含 rpm→rpm 与 sec→sec（这两族除恒等外无换算语义）。 */
    XN_CHECK_STATUS(XnUnit_Convert(42.0, XN_UNIT_MM, XN_UNIT_MM, &out));
    XN_CHECK_NEAR(out, 42.0, 0.0, "解析：同单位恒等，位级不变");

    XN_CHECK_STATUS(XnUnit_Convert(1200.0, XN_UNIT_RPM, XN_UNIT_RPM, &out));
    XN_CHECK_NEAR(out, 1200.0, 0.0, "解析：同单位恒等，位级不变");

    XN_CHECK_STATUS(XnUnit_Convert(5.0, XN_UNIT_SEC, XN_UNIT_SEC, &out));
    XN_CHECK_NEAR(out, 5.0, 0.0, "解析：同单位恒等，位级不变");

    /* 跨族：拒绝而非"瞎算一个数"。
     * 防的回归：mm→rpm 被放行 ⇒ 上游拿到物理上无意义的进给值。 */
    XN_CHECK_STATUS_EQ(XnUnit_Convert(10.0, XN_UNIT_MM, XN_UNIT_RPM, &out),
                        XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnUnit_Convert(10.0, XN_UNIT_MM, XN_UNIT_MM_MIN, &out),
                        XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnUnit_Convert(10.0, XN_UNIT_MM_MIN, XN_UNIT_MM, &out),
                        XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnUnit_Convert(10.0, XN_UNIT_RPM, XN_UNIT_SEC, &out),
                        XN_BAD_PARAM);

    /* 失败不改写出参：哨兵必须原样保留。 */
    out = kSentinel;
    XN_CHECK_STATUS_EQ(XnUnit_Convert(10.0, XN_UNIT_MM, XN_UNIT_RPM, &out), XN_BAD_PARAM);
    XN_CHECK_NEAR(out, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    /* 非有限输入直接拒绝（脏值不得进入引擎）。 */
    out = kSentinel;
    XN_CHECK_STATUS_EQ(XnUnit_Convert(std::numeric_limits<double>::quiet_NaN(),
                                      XN_UNIT_MM, XN_UNIT_INCH, &out),
                        XN_BAD_PARAM);
    XN_CHECK_NEAR(out, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    /* 未登记的单位枚举值：参数非法。
     * ★ W245：改前写的是 `static_cast<XnUnit>(99)` ⇒ **测试自身带 UB**
     *   （**域外**的 `int→E` 转换；W241 的 C1：UBSan **不**检查枚举**转换**）
     *   ⇒ 改为**按位注入**（`memcpy`，与 `TestPost.cpp` 的 M3 同型）：7 落在
     *   `XnUnit` 的**值域**（0..7；枚举项只有 0..6）**之内** ⇒ **不是** UB
     *   （域内），却是**未登记**的单位 id ⇒ 引擎仍拒（`FamilyOf` 的 `default`
     *   ⇒ `XN_UF_INVALID` ⇒ `XN_BAD_PARAM`）⇒ **断言含义不变**（仍是「未登记的
     *   单位值 ⇒ 参数非法」）。★ 域外的 99 **改不动**（公共头形参仍是枚举型：
     *   传整数要么走 `int→E` 转换、要么读枚举 lvalue ⇒ **两处都是 UB**）——
     *   真正消除它要等 H1（形参改 `int32_t`）的版本批。 */
    {
        const int32_t oob = 7;               // 值域内（0..7）但**未登记**的单位 id
        XnUnit unitOob;
        memcpy(&unitOob, &oob, sizeof(oob)); // **按位注入**（不写 `= 7`）
        out = kSentinel;
        XN_CHECK_STATUS_EQ(XnUnit_Convert(1.0, unitOob, XN_UNIT_MM, &out),
                            XN_BAD_PARAM);
        XN_CHECK_NEAR(out, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
        out = kSentinel;
        XN_CHECK_STATUS_EQ(XnUnit_Convert(1.0, XN_UNIT_MM, unitOob, &out),
                            XN_BAD_PARAM);
        XN_CHECK_NEAR(out, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
    }

    /* 空指针：参数非法。 */
    XN_CHECK_STATUS_EQ(XnUnit_Convert(1.0, XN_UNIT_MM, XN_UNIT_INCH, nullptr),
                        XN_BAD_PARAM);
}

// ── 自适应步长：刀心轨迹曲率半径的两种取法 + 不可达与退化的分界 ────────────
XN_TEST(Unit, MathStepAdaptive)
{
    XnStepOpts opts;
    double step = 0.0;
    double rhoCenter = 0.0;

    /* 凸面外偏：rho_c = rho + rEff；step = sqrt(8·rho_c·h)。 */
    opts.structSize = static_cast<int32_t>(sizeof(XnStepOpts));
    opts.rho = 50.0;
    opts.rEff = 10.0;
    opts.chordTol = 0.01;
    opts.convex = 1;
    step = 0.0;
    rhoCenter = 0.0;
    XN_CHECK_STATUS(XnStep_Adaptive(&opts, &step, &rhoCenter));
    XN_CHECK_NEAR(rhoCenter, 60.0, 1e-12, "解析：凸面 rho_c = rho + rEff = 50+10");
    XN_CHECK_NEAR(step, sqrt(8.0 * 60.0 * 0.01), 1e-12,
                  "解析：一般曲面步长 Δ ≈ sqrt(8·rho_c·h)");
    XN_CHECK_TRUE(step > 0.0);

    /* 凹面内偏：rho_c = |rho − rEff|。 */
    opts.convex = 0;
    step = 0.0;
    rhoCenter = 0.0;
    XN_CHECK_STATUS(XnStep_Adaptive(&opts, &step, &rhoCenter));
    XN_CHECK_NEAR(rhoCenter, 40.0, 1e-12, "解析：凹面 rho_c = |rho − rEff| = |50−10|");
    XN_CHECK_NEAR(step, sqrt(8.0 * 40.0 * 0.01), 1e-12,
                  "解析：一般曲面步长 Δ ≈ sqrt(8·rho_c·h)");

    /* 凹面够不着 ⇒ XN_STRAT_UNREACHABLE（**工艺问题**：换把更小的刀），
     * 而非 XN_MATH_DEGENERATE（输入非法）。两者混用会让诊断层甩错锅。 */
    opts.rho = 5.0;
    opts.rEff = 10.0;
    step = kSentinel;
    rhoCenter = kSentinel;
    XN_CHECK_STATUS_EQ(XnStep_Adaptive(&opts, &step, &rhoCenter), XN_STRAT_UNREACHABLE);
    XN_CHECK_NEAR(step, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
    XN_CHECK_NEAR(rhoCenter, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    /* 同一组输入在**凸面**下是可达的 ⇒ 证明上一条不是被"rho < rEff"以外的
     * 条件误判。 */
    opts.convex = 1;
    step = 0.0;
    rhoCenter = 0.0;
    XN_CHECK_STATUS(XnStep_Adaptive(&opts, &step, &rhoCenter));
    XN_CHECK_NEAR(rhoCenter, 15.0, 1e-12, "解析：凸面 rho_c = rho + rEff = 5+10");

    /* 退化：rho <= 0 / chordTol <= 0 / rEff < 0。 */
    opts.convex = 0;
    opts.rho = 50.0;
    opts.rEff = 10.0;
    opts.chordTol = 0.01;
    opts.rho = 0.0;
    step = kSentinel;
    XN_CHECK_STATUS_EQ(XnStep_Adaptive(&opts, &step, nullptr), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(step, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    opts.rho = 50.0;
    opts.chordTol = 0.0;
    step = kSentinel;
    XN_CHECK_STATUS_EQ(XnStep_Adaptive(&opts, &step, nullptr), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(step, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    opts.chordTol = 0.01;
    opts.rEff = -1.0;
    step = kSentinel;
    XN_CHECK_STATUS_EQ(XnStep_Adaptive(&opts, &step, nullptr), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(step, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    /* **第三类浮点入参（D-94）**：`XnStepOpts` 的**每个**浮点字段喂 `NaN` / `±Inf`
     * ⇒ 既有守卫的判据与错误码**原样保留**（`XN_MATH_DEGENERATE`；D-102 ① 禁改
     * 既有守卫），失败**不改写**调用方出参（哨兵实测）。
     * ⚠️ `rEff = 0` 是**合法值**（FLAT 刀具）⇒ 守卫**只判非有限**，不把 0 判非法。
     * ⚠️ **凹/凸两种几何都要过**：凹面（`convex = 0`）+ `rEff = +Inf` 若无守卫会落到
     * `XN_STRAT_UNREACHABLE`（"够不着"）⇒ 守卫把**输入非法**与**工艺不可达**分开
     * （03 篇 §6.1 的分界）；只测凸面则这条分界测不出来。 */
    for (int field = 0; field < 3; ++field) {
        for (int bi = 0; bi < 3; ++bi) {
            for (int cv = 0; cv < 2; ++cv) {
                XnStepOpts bad;
                bad.structSize = static_cast<int32_t>(sizeof(XnStepOpts));
                bad.rho = 50.0;
                bad.rEff = 10.0;
                bad.chordTol = 0.01;
                bad.convex = cv;
                double* target = &bad.rho;
                if (field == 1) {
                    target = &bad.rEff;
                } else if (field == 2) {
                    target = &bad.chordTol;
                }
                *target = kBadFloats[bi].value;
                step = kSentinel;
                rhoCenter = kSentinel;
                XN_CHECK_STATUS_EQ(XnStep_Adaptive(&bad, &step, &rhoCenter),
                                    XN_MATH_DEGENERATE);
                XN_CHECK_NEAR(step, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_NEAR(rhoCenter, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
            }
        }
    }

    /* **0 值路径合法**：`rEff = 0`（FLAT 刀具）**不是**非法输入 ⇒ 步长照常解出。
     * **位模式硬判据**（D-93）：`rho_c = 0.5 + 0 = 0.5` 精确可表示；
     * `Δ = sqrt(8·0.5·0.25) = sqrt(1) = 1` 精确 ⇒ 出参**逐位**等于解析值（无容差）。 */
    opts.structSize = static_cast<int32_t>(sizeof(XnStepOpts));
    opts.rho = 0.5;
    opts.rEff = 0.0;
    opts.chordTol = 0.25;
    opts.convex = 1;
    step = 0.0;
    rhoCenter = 0.0;
    XN_CHECK_STATUS(XnStep_Adaptive(&opts, &step, &rhoCenter));
    XN_CHECK_EQ(BitsOf(step), BitsOf(1.0));
    XN_CHECK_EQ(BitsOf(rhoCenter), BitsOf(0.5));

    /* 版本自证：structSize 不符即 XN_BAD_PARAM（绝不按旧布局解释）。 */
    opts.rEff = 10.0;
    opts.structSize = static_cast<int32_t>(sizeof(XnStepOpts)) + 1;
    step = kSentinel;
    XN_CHECK_STATUS_EQ(XnStep_Adaptive(&opts, &step, nullptr), XN_BAD_PARAM);
    XN_CHECK_NEAR(step, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    /* 空指针：参数非法。 */
    XN_CHECK_STATUS_EQ(XnStep_Adaptive(nullptr, &step, nullptr), XN_BAD_PARAM);
    opts.structSize = static_cast<int32_t>(sizeof(XnStepOpts));
    XN_CHECK_STATUS_EQ(XnStep_Adaptive(&opts, nullptr, nullptr), XN_BAD_PARAM);
}

// ── 圆弧弦高反解：精确式，且以"弦高往返"独立验证 ──────────────────────────
XN_TEST(Unit, MathStepChordHeight)
{
    double step = 0.0;

    /* 精确式 Δ = 2·sqrt(2·R·h − h²)。 */
    XN_CHECK_STATUS(XnStep_ChordHeight(100.0, 0.5, &step));
    XN_CHECK_NEAR(step, 2.0 * sqrt(2.0 * 100.0 * 0.5 - 0.5 * 0.5), 1e-12,
                  "解析：Δ = 2·sqrt(2Rh − h²)（精确式，非 sqrt(8Rh) 近似）");
    XN_CHECK_TRUE(step <= 200.0);

    /* **独立验证**：把解出的弦长代回弦高定义 h = R − sqrt(R² − (Δ/2)²)，
     * 必须还原出原弦高公差。这条不依赖实现公式，只依赖几何定义。 */
    const double radius = 100.0;
    const double tol = 0.5;
    XN_CHECK_STATUS(XnStep_ChordHeight(radius, tol, &step));
    const double halfChord = step * 0.5;
    const double hBack = radius - sqrt(radius * radius - halfChord * halfChord);
    XN_CHECK_NEAR(hBack, tol, 1e-12, "解析：弦高往返 h' = R − sqrt(R² − (Δ/2)²) = h");

    /* 弦高恰等于半径 ⇒ 最长弦 2R（几何上限）。 */
    XN_CHECK_STATUS(XnStep_ChordHeight(radius, radius, &step));
    XN_CHECK_NEAR(step, 2.0 * radius, 1e-12, "解析：h = R ⇒ Δ = 2R（最长弦）");
    XN_CHECK_NEAR(step, 200.0, 1e-12, "解析：R = 100 ⇒ Δ = 200 mm");

    /* 弦高超过半径：几何上无解 ⇒ 退化（不是超限，是"根本不存在该弦"）。 */
    step = kSentinel;
    XN_CHECK_STATUS_EQ(XnStep_ChordHeight(radius, radius * 1.01, &step), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(step, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    /* 半径非正 / 弦高非正 ⇒ 退化。 */
    step = kSentinel;
    XN_CHECK_STATUS_EQ(XnStep_ChordHeight(0.0, 0.5, &step), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(step, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    step = kSentinel;
    XN_CHECK_STATUS_EQ(XnStep_ChordHeight(-10.0, 0.5, &step), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(step, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    step = kSentinel;
    XN_CHECK_STATUS_EQ(XnStep_ChordHeight(radius, 0.0, &step), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(step, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    /* 空指针：参数非法。 */
    XN_CHECK_STATUS_EQ(XnStep_ChordHeight(radius, tol, nullptr), XN_BAD_PARAM);
}

// ── 速度链：恒线速到转速、封顶后回写实际线速、扭矩**不**进取小式 ───────────
XN_TEST(Unit, MathSpeedResolve)
{
    XnSpeedIn in;
    XnSpeedOut out;

    /* 基准输入：D = 10 mm、v_c = 100 m/min、z = 4、f_z = 0.1 mm/z。 */
    in.structSize = static_cast<int32_t>(sizeof(XnSpeedIn));
    in.vcTarget = 100.0;
    in.dia = 10.0;
    in.teeth = 4;
    in.fzTarget = 0.1;
    in.maxFz = 0.0;         // <= 0 = 不约束
    in.rpmMin = 100.0;
    in.rpmMax = 8000.0;
    in.feedMax = 0.0;       // <= 0 = 不约束
    in.powerKw = 0.0;       // <= 0 = 不约束功率项
    in.kc = 0.0;
    in.ae = 0.0;
    in.ap = 0.0;
    in.torqueNm = 0.0;
    in.rEff = 0.0;

    out.structSize = static_cast<int32_t>(sizeof(XnSpeedOut));
    out.rpm = 0.0;
    out.vcActual = 0.0;
    out.feed = 0.0;
    out.aeMaxTorque = 0.0;
    out.capped = 0;
    out.feedLimited = 0;

    /* 解析：n = 1000·v_c /(π·D)；未被封顶时实际线速 == 目标线速。 */
    const double rpmExpect = 1000.0 * 100.0 / (kPi * 10.0);
    XN_CHECK_STATUS(XnSpeed_Resolve(&in, &out));
    XN_CHECK_NEAR(out.rpm, rpmExpect, 1e-9, "解析：n = 1000·v_c/(π·D)");
    XN_CHECK_NEAR(out.vcActual, 100.0, 1e-9, "解析：未封顶 ⇒ v_c 实际 = π·D·n/1000 = 目标");
    XN_CHECK_NEAR(out.feed, rpmExpect * 4.0 * 0.1, 1e-9, "解析：f = n·z·f_z");
    XN_CHECK_EQ(out.capped, 0);
    XN_CHECK_EQ(out.feedLimited, 0);
    XN_CHECK_EQ(out.aeMaxTorque, 0.0);

    /* **封顶后必须回写真实线速**（03 篇 §5.3）：若仍报目标线速，
     * 工时与刀具寿命估算会全部偏乐观。防的回归：封顶后仍返回 vcTarget。 */
    in.rpmMax = 2000.0;
    XN_CHECK_STATUS(XnSpeed_Resolve(&in, &out));
    XN_CHECK_NEAR(out.rpm, 2000.0, 1e-12, "解析：n 被 rpmMax 封顶 = 2000");
    XN_CHECK_NEAR(out.vcActual, kPi * 10.0 * 2000.0 / 1000.0, 1e-9,
                  "解析：封顶后 v_c 实际 = π·D·n/1000（不是目标线速）");
    XN_CHECK_TRUE(out.vcActual < in.vcTarget);
    XN_CHECK_NEAR(out.feed, 2000.0 * 4.0 * 0.1, 1e-9, "解析：进给按**实际**转速反算");
    XN_CHECK_EQ(out.capped, 1);

    /* 转速下限：n 不得低于 rpmMin。 */
    in.rpmMax = 8000.0;
    in.rpmMin = 5000.0;
    XN_CHECK_STATUS(XnSpeed_Resolve(&in, &out));
    XN_CHECK_NEAR(out.rpm, 5000.0, 1e-12, "解析：n 被 rpmMin 兜底 = 5000");
    XN_CHECK_EQ(out.capped, 0);
    in.rpmMin = 100.0;

    /* 单齿进给上限：f ≤ n·z·min(maxFz, f_z_target)。 */
    in.maxFz = 0.05;
    XN_CHECK_STATUS(XnSpeed_Resolve(&in, &out));
    XN_CHECK_NEAR(out.feed, rpmExpect * 4.0 * 0.05, 1e-9, "解析：取小后 f = n·z·maxFz");
    in.maxFz = 0.0;

    /* 机床进给上限：取小式中的第三项。 */
    in.feedMax = 500.0;
    XN_CHECK_STATUS(XnSpeed_Resolve(&in, &out));
    XN_CHECK_NEAR(out.feed, 500.0, 1e-12, "解析：f = min(f_tooth, f_power, feedMax)");
    XN_CHECK_EQ(out.feedLimited, 1);
    in.feedMax = 0.0;

    /* 功率项：f ≤ P·60000/(k_c·A_e·A_p)。 */
    in.powerKw = 10.0;
    in.kc = 2000.0;
    in.ae = 5.0;
    in.ap = 2.0;
    XN_CHECK_STATUS(XnSpeed_Resolve(&in, &out));
    XN_CHECK_NEAR(out.feed, 30.0, 1e-9, "解析：f_power = P·60000/(k_c·A_e·A_p) = 30");
    XN_CHECK_EQ(out.feedLimited, 1);

    /* **扭矩是切宽约束，不是进给约束**（03 篇 §5.2 的表格行）：
     * 扭矩只回报切宽上限，不得压低进给。
     * 防的回归：把扭矩当进给上限塞进取小式 ⇒ 工时系统性偏保守。 */
    const double feedBeforeTorque = out.feed;
    in.torqueNm = 50.0;
    in.rEff = 5.0;
    XN_CHECK_STATUS(XnSpeed_Resolve(&in, &out));
    XN_CHECK_NEAR(out.aeMaxTorque, 5.0, 1e-9, "解析：A_e ≤ T·1000/(k_c·R) = 5 mm");
    XN_CHECK_NEAR(out.feed, feedBeforeTorque, 0.0, "解析：扭矩不参与进给取小式");
    in.torqueNm = 0.0;
    in.rEff = 0.0;
    in.powerKw = 0.0;
    in.kc = 0.0;
    in.ae = 0.0;
    in.ap = 0.0;

    /* 转速区间自相矛盾：参数非法（不是退化）。 */
    in.rpmMin = 9000.0;
    in.rpmMax = 8000.0;
    XN_CHECK_STATUS_EQ(XnSpeed_Resolve(&in, &out), XN_BAD_PARAM);
    in.rpmMin = 100.0;

    /* 退化：直径 / 目标线速 / 目标单齿进给 / 转速上限非正，或刃数非正。 */
    out.feed = kSentinel;
    in.dia = 0.0;
    XN_CHECK_STATUS_EQ(XnSpeed_Resolve(&in, &out), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(out.feed, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
    in.dia = 10.0;

    in.vcTarget = 0.0;
    XN_CHECK_STATUS_EQ(XnSpeed_Resolve(&in, &out), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(out.feed, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
    in.vcTarget = 100.0;

    in.fzTarget = 0.0;
    XN_CHECK_STATUS_EQ(XnSpeed_Resolve(&in, &out), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(out.feed, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
    in.fzTarget = 0.1;

    in.teeth = 0;
    XN_CHECK_STATUS_EQ(XnSpeed_Resolve(&in, &out), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(out.feed, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
    in.teeth = 4;

    in.rpmMax = 0.0;
    XN_CHECK_STATUS_EQ(XnSpeed_Resolve(&in, &out), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(out.feed, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
    in.rpmMax = 8000.0;

    /* 版本自证：输入与输出两侧都校验 structSize。 */
    in.structSize = static_cast<int32_t>(sizeof(XnSpeedIn)) + 1;
    XN_CHECK_STATUS_EQ(XnSpeed_Resolve(&in, &out), XN_BAD_PARAM);
    in.structSize = static_cast<int32_t>(sizeof(XnSpeedIn));
    out.structSize = static_cast<int32_t>(sizeof(XnSpeedOut)) + 1;
    XN_CHECK_STATUS_EQ(XnSpeed_Resolve(&in, &out), XN_BAD_PARAM);
    XN_CHECK_NEAR(out.feed, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
    out.structSize = static_cast<int32_t>(sizeof(XnSpeedOut));

    /* 空指针：参数非法。 */
    XN_CHECK_STATUS_EQ(XnSpeed_Resolve(nullptr, &out), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnSpeed_Resolve(&in, nullptr), XN_BAD_PARAM);

    /* ── D-94 第三类浮点入参（结构体指针承载）· 速度链 ──────────────────────
     * `XnSpeedIn` 的 9 个字段以"`<= 0` 表示不约束"表达"无约束" ⇒ 非有限值若被
     * 放过去，`> 0.0` 判据恒为 false ⇒ **该约束项被静默忽略**（约束退化为
     * "不约束"）⇒ 产出**偏乐观**的进给（工时与刀具寿命随之偏乐观）。
     * 修复后：一律 `XN_BAD_PARAM`，且出参逐字节未改写（哨兵实测）。
     * **期望码取自实测**（探针 396 条目逐条跑），不是读码推断。 */
    {
        /* 既有守卫覆盖的字段（实现里已有 `isfinite` 判据）⇒ 仍报
           `XN_MATH_DEGENERATE`（既有守卫的判据与错误码**原样保留**）。 */
        double XnSpeedIn::* kOldFields[] = {
            &XnSpeedIn::vcTarget, &XnSpeedIn::dia, &XnSpeedIn::fzTarget,
            &XnSpeedIn::rpmMax,
        };
        const int kOldCount =
            static_cast<int>(sizeof(kOldFields) / sizeof(kOldFields[0]));
        for (int f = 0; f < kOldCount; ++f) {
            for (int b = 0; b < 3; ++b) {
                XnSpeedIn bad = in;
                bad.*(kOldFields[f]) = kBadFloats[b].value;
                out.rpm = kSentinel;
                out.vcActual = kSentinel;
                out.feed = kSentinel;
                out.aeMaxTorque = kSentinel;
                out.capped = 0x5A5A5A5A;
                out.feedLimited = 0x5A5A5A5A;
                XN_CHECK_STATUS_EQ(XnSpeed_Resolve(&bad, &out), XN_MATH_DEGENERATE);
                XN_CHECK_NEAR(out.feed, kSentinel, 0.0,
                              "既有守卫：错误码与不改写出参的语义原样保留");
                XN_CHECK_EQ(out.capped, 0x5A5A5A5A);
            }
        }

        /* 本批新增守卫的字段 ⇒ 一律 `XN_BAD_PARAM`。 */
        double XnSpeedIn::* kGuardFields[] = {
            &XnSpeedIn::maxFz,   &XnSpeedIn::rpmMin,  &XnSpeedIn::feedMax,
            &XnSpeedIn::powerKw, &XnSpeedIn::kc,      &XnSpeedIn::ae,
            &XnSpeedIn::ap,      &XnSpeedIn::torqueNm, &XnSpeedIn::rEff,
        };
        const int kFieldCount =
            static_cast<int>(sizeof(kGuardFields) / sizeof(kGuardFields[0]));
        for (int f = 0; f < kFieldCount; ++f) {
            for (int b = 0; b < 3; ++b) {
                XnSpeedIn bad = in;
                bad.*(kGuardFields[f]) = kBadFloats[b].value;
                out.rpm = kSentinel;
                out.vcActual = kSentinel;
                out.feed = kSentinel;
                out.aeMaxTorque = kSentinel;
                out.capped = 0x5A5A5A5A;
                out.feedLimited = 0x5A5A5A5A;
                XN_CHECK_STATUS_EQ(XnSpeed_Resolve(&bad, &out), XN_BAD_PARAM);
                XN_CHECK_NEAR(out.rpm, kSentinel, 0.0,
                              "第三类浮点入参：失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_NEAR(out.vcActual, kSentinel, 0.0,
                              "第三类浮点入参：失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_NEAR(out.feed, kSentinel, 0.0,
                              "第三类浮点入参：失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_NEAR(out.aeMaxTorque, kSentinel, 0.0,
                              "第三类浮点入参：失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_EQ(out.capped, 0x5A5A5A5A);
                XN_CHECK_EQ(out.feedLimited, 0x5A5A5A5A);
            }
        }
    }

    /* **坏值调用不得污染后续合法调用**（判据静默失效的另一面）：喂过坏值之后，
     * 同一份合法输入的产出必须与"喂坏值之前"的基准**逐位相同**。 */
    {
        XnSpeedOut base = {};
        base.structSize = static_cast<int32_t>(sizeof(XnSpeedOut));
        XN_CHECK_STATUS(XnSpeed_Resolve(&in, &base));
        XnSpeedOut fresh = {};
        fresh.structSize = static_cast<int32_t>(sizeof(XnSpeedOut));
        XN_CHECK_STATUS(XnSpeed_Resolve(&in, &fresh));
        XN_CHECK_NEAR(fresh.rpm, base.rpm, 0.0, "坏值调用后：合法产出逐位不变（rpm）");
        XN_CHECK_NEAR(fresh.vcActual, base.vcActual, 0.0, "坏值调用后：合法产出逐位不变（线速）");
        XN_CHECK_NEAR(fresh.feed, base.feed, 0.0, "坏值调用后：合法产出逐位不变（进给）");
        XN_CHECK_NEAR(fresh.aeMaxTorque, base.aeMaxTorque, 0.0,
                      "坏值调用后：合法产出逐位不变（扭矩切宽上限）");
    }

    /* ── D-94 第三类浮点入参 · L1 进刀判据族（螺旋 / 摆线 / HSM）──────────
     * **既有守卫的字段**（半径、螺距、圈数、有效半径、单齿进给、摆动圆半径、
     * 刀球半径、径向步距、频率、前进速度）**错误码原样保留**
     * （`XN_MATH_DEGENERATE`）；**新增守卫的字段**（几何位置、腔壁、边距、
     * 刃长、径向螺距）返回 `XN_BAD_PARAM`。两种失败都**不改写调用方出参**。 */
    {
        /* 螺旋选项的合法基线（H1–H4 全通过）。 */
        XnHelixOpts h = {};
        h.structSize = static_cast<int32_t>(sizeof(XnHelixOpts));
        h.cx = 0.0;
        h.cy = 0.0;
        h.z0 = 0.0;
        h.radius = 5.0;
        h.pitch = 2.0;
        h.turns = 3.0;
        h.sense = 1;
        h.rEff = 3.0;
        h.wallRadius = 20.0;
        h.clearance = 1.0;
        h.teeth = 3;
        h.fz = 0.05;
        h.fluteLen = 20.0;
        h.radialPitch = 1.0;

        /* 字段序：cx cy z0 radius pitch turns rEff wallRadius clearance fz
           fluteLen radialPitch。**1 = 该入口的既有守卫已覆盖**（实现里已有
           `isfinite` 判据 ⇒ 非有限时仍报 `XN_MATH_DEGENERATE`，既有守卫的判据
           与错误码**原样保留**）；**0 = 本批新增守卫**（⇒ `XN_BAD_PARAM`）。
           期望码取自**实测**（探针 396 条目逐条跑），不是读码推断。 */
        double XnHelixOpts::* kHelixFields[] = {
            &XnHelixOpts::cx, &XnHelixOpts::cy, &XnHelixOpts::z0,
            &XnHelixOpts::radius, &XnHelixOpts::pitch, &XnHelixOpts::turns,
            &XnHelixOpts::rEff, &XnHelixOpts::wallRadius,
            &XnHelixOpts::clearance, &XnHelixOpts::fz,
            &XnHelixOpts::fluteLen, &XnHelixOpts::radialPitch,
        };
        const int kOldHelixCheck[12] = { 0, 0, 0, 1, 1, 1, 1, 0, 0, 1, 0, 0 };
        const int kOldHelixAngle[12] = { 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0 };
        const int kOldHelixPoint[12] = { 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0 };
        for (int f = 0; f < 12; ++f) {
            for (int b = 0; b < 3; ++b) {
                XnHelixOpts bad = h;
                bad.*(kHelixFields[f]) = kBadFloats[b].value;

                int32_t mask = 0x5A5A5A5A;
                XN_CHECK_STATUS_EQ(XnEntry_HelixCheck(&bad, &mask),
                                   kOldHelixCheck[f] ? XN_MATH_DEGENERATE : XN_BAD_PARAM);
                XN_CHECK_EQ(mask, 0x5A5A5A5A);

                double deg = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_HelixAngle(&bad, &deg),
                                   kOldHelixAngle[f] ? XN_MATH_DEGENERATE : XN_BAD_PARAM);
                XN_CHECK_NEAR(deg, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");

                XnVec3 pt = Vec(kSentinel, kSentinel, kSentinel);
                XN_CHECK_STATUS_EQ(XnEntry_HelixPoint(&bad, 0.0, &pt),
                                   kOldHelixPoint[f] ? XN_MATH_DEGENERATE : XN_BAD_PARAM);
                XN_CHECK_NEAR(pt.x, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_NEAR(pt.y, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_NEAR(pt.z, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
            }
        }

        /* **有限但极端的值必须仍被接受**（W218：有限性判据的「假阳性」护栏）。
         * 新增守卫只拒「**非有限**」；`DBL_MAX` / 最小正规数 / 次正规数 / `±0`
         * 都是**有限**的 ⇒ 守卫不得把它们误拒成 `XN_BAD_PARAM`。判据收紧或放宽
         * 错了一边都会在这里露出来：例如「把 12 个字段求和再看是否有限」的写法
         * 会被 `DBL_MAX` 的求和溢出误伤。既有守卫（半径/螺距/圈数/有效半径/
         * 单齿进给）对这些值的判决**照旧**（非正 ⇒ `XN_MATH_DEGENERATE`）⇒ 此处
         * 只断言「**不是** `XN_BAD_PARAM`」＝新增守卫没有误伤。 */
        {
            const double kExtremeFinite[6] = {
                std::numeric_limits<double>::max(),
                -std::numeric_limits<double>::max(),
                std::numeric_limits<double>::min(),
                std::numeric_limits<double>::denorm_min(),
                0.0,
                -0.0,
            };
            for (int f = 0; f < 12; ++f) {
                for (int e = 0; e < 6; ++e) {
                    XnHelixOpts x = h;
                    x.*(kHelixFields[f]) = kExtremeFinite[e];

                    int32_t mask = 0x5A5A5A5A;
                    const XnStatus stCheck = XnEntry_HelixCheck(&x, &mask);
                    XN_CHECK_TRUE(stCheck != XN_BAD_PARAM);

                    double deg = kSentinel;
                    const XnStatus stAngle = XnEntry_HelixAngle(&x, &deg);
                    XN_CHECK_TRUE(stAngle != XN_BAD_PARAM);
                    if (stAngle != XN_OK) {
                        XN_CHECK_NEAR(deg, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                    }

                    XnVec3 pt = Vec(kSentinel, kSentinel, kSentinel);
                    const XnStatus stPoint = XnEntry_HelixPoint(&x, 0.0, &pt);
                    XN_CHECK_TRUE(stPoint != XN_BAD_PARAM);
                    if (stPoint != XN_OK) {
                        XN_CHECK_NEAR(pt.x, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                        XN_CHECK_NEAR(pt.y, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                        XN_CHECK_NEAR(pt.z, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                    }
                }
            }
        }

        /* **合并判据的拒绝集逐值钉死**（W227）：入口的「域判据」与「有限性判据」
         * 合并成一次浮点比较后（`x > 0 ∧ finite` ⟺ `x > 0.0 && x <= DBL_MAX`；
         * `x ≥ 0 ∧ finite` ⟺ `x >= 0.0 && x <= DBL_MAX`），两类字段的**拒绝集
         * 必须与旧写法逐条相同**。本块把「合并」可能引入的两类误判钉死：
         * ① 上界写成严格 `<` ⇒ `DBL_MAX` 被误拒；② 「≥ 0」类写成位模式口径
         * ⇒ `−0.0` 被误拒（位模式口径下 `−0.0` 的阶码是 0 但符号位为 1 ⇒
         * 「非有限」判据虽放行，而「非负」判据若按位模式写就会误杀）。
         * 逐入口的域字段集合＝该入口公共头 `@retval XN_MATH_DEGENERATE` 的
         * 字段清单（`radius` / `pitch` / `turns` / `rEff` / `fz` 的逐入口子集），
         * 与 `include/XN/Math/Entry.h` 逐条一致。 */
        {
            /* 值表：值 + 「> 0」类是否必拒 + 「≥ 0」类是否必拒。 */
            struct RejectCase {
                double v;
                bool   rejectPos;    ///< 「> 0」类：拒绝？
                bool   rejectNonNeg;  ///< 「≥ 0」类：拒绝？
            };
            const RejectCase kRejectCases[] = {
                { std::numeric_limits<double>::quiet_NaN(),      true,  true  },
                { std::numeric_limits<double>::infinity(),       true,  true  },
                { -std::numeric_limits<double>::infinity(),      true,  true  },
                { 0.0,                                       true,  false },
                { -0.0,                                      true,  false },
                { -1.0,                                      true,  true  },
                { 0.5,                                       false, false },
                { 1.0,                                       false, false },
                { std::numeric_limits<double>::max(),        false, false },
                { std::numeric_limits<double>::min(),        false, false },
                { std::numeric_limits<double>::denorm_min(), false, false },
                { -std::numeric_limits<double>::denorm_min(), true,  true  },
                { -std::numeric_limits<double>::max(),       true,  true  },
            };
            /* 逐入口的域字段：字段下标（与 `kHelixFields` 同序）+ 是否「≥ 0」类。 */
            struct DomainField {
                int  f;
                bool nonNeg;
            };
            const DomainField kCheckDomain[] = {
                { 3, false }, { 4, false }, { 5, false }, { 6, true }, { 9, false },
            };
            const DomainField kAngleDomain[] = { { 3, false }, { 4, false } };
            const DomainField kPointDomain[] = { { 3, false }, { 4, false } };

            for (int entry = 0; entry < 3; ++entry) {
                const DomainField* dom = (entry == 0) ? kCheckDomain
                                        : (entry == 1) ? kAngleDomain
                                                       : kPointDomain;
                const int nDom = (entry == 0) ? 5 : 2;
                for (int d = 0; d < nDom; ++d) {
                    const int f = dom[d].f;
                    for (std::size_t c = 0;
                         c < sizeof(kRejectCases) / sizeof(kRejectCases[0]); ++c) {
                        const bool reject = dom[d].nonNeg ? kRejectCases[c].rejectNonNeg
                                                          : kRejectCases[c].rejectPos;
                        XnHelixOpts x = h;
                        x.*(kHelixFields[f]) = kRejectCases[c].v;

                        if (entry == 0) {
                            int32_t mask = 0x5A5A5A5A;
                            const XnStatus st = XnEntry_HelixCheck(&x, &mask);
                            if (reject) {
                                XN_CHECK_STATUS_EQ(st, XN_MATH_DEGENERATE);
                                XN_CHECK_EQ(mask, 0x5A5A5A5A);  // 失败不改写 failMask
                            } else {
                                /* 域判据**通过**（可能被工艺判据判红 ⇒
                                 * `XN_MATH_SELF_INTERSECT`，但**不得**是退化/参数非法） */
                                XN_CHECK_TRUE(st != XN_MATH_DEGENERATE);
                                XN_CHECK_TRUE(st != XN_BAD_PARAM);
                            }
                        } else if (entry == 1) {
                            double deg = kSentinel;
                            const XnStatus st = XnEntry_HelixAngle(&x, &deg);
                            if (reject) {
                                XN_CHECK_STATUS_EQ(st, XN_MATH_DEGENERATE);
                                XN_CHECK_NEAR(deg, kSentinel, 0.0,
                                              "失败不改写出参 ⇒ 哨兵原样保留");
                            } else {
                                XN_CHECK_STATUS_EQ(st, XN_OK);
                            }
                        } else {
                            XnVec3 pt = Vec(kSentinel, kSentinel, kSentinel);
                            const XnStatus st = XnEntry_HelixPoint(&x, 0.0, &pt);
                            if (reject) {
                                XN_CHECK_STATUS_EQ(st, XN_MATH_DEGENERATE);
                                XN_CHECK_NEAR(pt.x, kSentinel, 0.0,
                                              "失败不改写出参 ⇒ 哨兵原样保留");
                                XN_CHECK_NEAR(pt.y, kSentinel, 0.0,
                                              "失败不改写出参 ⇒ 哨兵原样保留");
                                XN_CHECK_NEAR(pt.z, kSentinel, 0.0,
                                              "失败不改写出参 ⇒ 哨兵原样保留");
                            } else {
                                XN_CHECK_STATUS_EQ(st, XN_OK);
                            }
                        }
                    }
                }
            }
        }

        /* 摆线 / HSM 选项：字段序 rcOsc rBall ae v omega；同上两分类。 */
        XnEntryTrochoidOpts t = {};
        t.structSize = static_cast<int32_t>(sizeof(XnEntryTrochoidOpts));
        t.rcOsc = 2.0;
        t.rBall = 1.5;
        t.ae = 0.5;
        t.v = 1000.0;
        t.omega = 300.0;

        double XnEntryTrochoidOpts::* kTrochFields[] = {
            &XnEntryTrochoidOpts::rcOsc, &XnEntryTrochoidOpts::rBall, &XnEntryTrochoidOpts::ae,
            &XnEntryTrochoidOpts::v, &XnEntryTrochoidOpts::omega,
        };
        const int kOldEngage[5] = { 1, 0, 1, 0, 0 };
        const int kOldHsm[5]    = { 0, 1, 1, 0, 0 };
        const int kOldArc[5]    = { 1, 0, 0, 1, 1 };
        const int kOldStep[5]   = { 1, 0, 0, 0, 0 };
        const int kOldPoint[5]  = { 1, 0, 0, 1, 1 };
        for (int f = 0; f < 5; ++f) {
            for (int b = 0; b < 3; ++b) {
                XnEntryTrochoidOpts bad = t;
                bad.*(kTrochFields[f]) = kBadFloats[b].value;

                double theta = kSentinel;
                double apRad = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_TrochoidEngage(&bad, &theta, &apRad),
                                   kOldEngage[f] ? XN_MATH_DEGENERATE : XN_BAD_PARAM);
                XN_CHECK_NEAR(theta, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_NEAR(apRad, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");

                double hsm = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_HsmEngageAngle(&bad, &hsm),
                                   kOldHsm[f] ? XN_MATH_DEGENERATE : XN_BAD_PARAM);
                XN_CHECK_NEAR(hsm, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");

                double cut = kSentinel;
                double ret = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_TrochoidArcAngles(&bad, &cut, &ret),
                                   kOldArc[f] ? XN_MATH_DEGENERATE : XN_BAD_PARAM);
                XN_CHECK_NEAR(cut, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_NEAR(ret, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");

                double ae = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_TrochoidStepFromApRad(&bad, 0.1, &ae),
                                   kOldStep[f] ? XN_MATH_DEGENERATE : XN_BAD_PARAM);
                XN_CHECK_NEAR(ae, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");

                XnVec3 pt = Vec(kSentinel, kSentinel, kSentinel);
                XN_CHECK_STATUS_EQ(XnEntry_TrochoidPoint(&bad, 0.0, &pt),
                                   kOldPoint[f] ? XN_MATH_DEGENERATE : XN_BAD_PARAM);
                XN_CHECK_NEAR(pt.x, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
            }
        }

        /* ── W222：**有限但极端 ≠ 非法**（摆线/HSM 五入口的假阳性护栏）──────
         * 守卫只拒「**非有限**」⇒ `DBL_MAX` / `−DBL_MAX` / 最小正规数 /
         * 最小次正规数 / `±0` 这些**有限**的值不得被误拒成 `XN_BAD_PARAM`。
         * 判据收紧错一边（例如把判据写成「位模式落在某个窄区间」）会在这里露出来。
         * 域判据（`> 0` / `≥ 0`）对这些值的判决**照旧**（域外 ⇒
         * `XN_MATH_DEGENERATE`）⇒ 此处只断言「**不是** `XN_BAD_PARAM`」
         * ＝ 新守卫没有误伤。 */
        {
            const double kExtremeFinite[6] = {
                std::numeric_limits<double>::max(),
                -std::numeric_limits<double>::max(),
                std::numeric_limits<double>::min(),
                std::numeric_limits<double>::denorm_min(),
                0.0,
                -0.0,
            };
            for (int f = 0; f < 5; ++f) {
                for (int e = 0; e < 6; ++e) {
                    XnEntryTrochoidOpts x = t;
                    x.*(kTrochFields[f]) = kExtremeFinite[e];

                    double theta = kSentinel;
                    double apRad = kSentinel;
                    const XnStatus stEngage = XnEntry_TrochoidEngage(&x, &theta, &apRad);
                    XN_CHECK_TRUE(stEngage != XN_BAD_PARAM);
                    if (stEngage != XN_OK) {
                        XN_CHECK_NEAR(theta, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                        XN_CHECK_NEAR(apRad, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                    }

                    double hsm = kSentinel;
                    const XnStatus stHsm = XnEntry_HsmEngageAngle(&x, &hsm);
                    XN_CHECK_TRUE(stHsm != XN_BAD_PARAM);
                    if (stHsm != XN_OK) {
                        XN_CHECK_NEAR(hsm, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                    }

                    double cut = kSentinel;
                    double ret = kSentinel;
                    const XnStatus stArc = XnEntry_TrochoidArcAngles(&x, &cut, &ret);
                    XN_CHECK_TRUE(stArc != XN_BAD_PARAM);
                    if (stArc != XN_OK) {
                        XN_CHECK_NEAR(cut, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                        XN_CHECK_NEAR(ret, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                    }

                    double ae = kSentinel;
                    const XnStatus stStep = XnEntry_TrochoidStepFromApRad(&x, 0.1, &ae);
                    XN_CHECK_TRUE(stStep != XN_BAD_PARAM);
                    if (stStep != XN_OK) {
                        XN_CHECK_NEAR(ae, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                    }

                    XnVec3 pt = Vec(kSentinel, kSentinel, kSentinel);
                    const XnStatus stPoint = XnEntry_TrochoidPoint(&x, 0.0, &pt);
                    XN_CHECK_TRUE(stPoint != XN_BAD_PARAM);
                    if (stPoint != XN_OK) {
                        XN_CHECK_NEAR(pt.x, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                    }
                }
            }
        }

        /* ── W222：**域判据与有限性判据合并**后的逐值判决（等价性护栏）──────
         * 合并后的判据是「`x > 0 ∧ finite`」/「`x ≥ 0 ∧ finite`」⇒ 两端的
         * **边界值**必须逐个钉死（判据收紧/放宽错一边都会在这里露出来）：
         *   · 接受集（有限且落在域内）⇒ 入口**必须**返回 `XN_OK`；
         *   · 拒绝集 ⇒ 一律 `XN_MATH_DEGENERATE`（域判据与有限性**同一错误码**），
         *     且**不改写调用方出参**。
         * **「≥ 0」类域必须接受 `±0`**（IEEE：`−0.0 >= 0.0` 为真）——位模式口径
         * 会误拒 `−0.0`，故此处显式钉住。
         * 观测入口取「除域判据外没有别的失败源」的那几个（公式在合法域内恒成立）：
         * `XnEntry_TrochoidEngage`（域字段 `rcOsc` / `ae`）、
         * `XnEntry_HsmEngageAngle`（域字段 `rBall`）、
         * `XnEntry_TrochoidPoint`（域字段 `rcOsc` / `omega`）。 */
        {
            /* 接受集：有限且为正（`DBL_MAX` 亦在内：它**有限**）。 */
            const double kAccept[4] = {
                1.0,
                std::numeric_limits<double>::min(),
                std::numeric_limits<double>::denorm_min(),
                std::numeric_limits<double>::max(),
            };
            /* 拒绝集（两类域共用）：负值 / `±Inf` / `NaN`。 */
            const double kReject[4] = {
                -std::numeric_limits<double>::max(),
                std::numeric_limits<double>::infinity(),
                -std::numeric_limits<double>::infinity(),
                std::numeric_limits<double>::quiet_NaN(),
            };
            /* 「> 0」类域额外拒绝 `±0`；「≥ 0」类域**接受** `±0`。 */
            const double kZero[2] = { 0.0, -0.0 };

            /* 「> 0」类域：Engage 的 `rcOsc`。 */
            for (int c = 0; c < 4; ++c) {
                XnEntryTrochoidOpts x = t;
                x.rcOsc = kAccept[c];
                double theta = kSentinel;
                double apRad = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_TrochoidEngage(&x, &theta, &apRad), XN_OK);
            }
            for (int c = 0; c < 4; ++c) {
                XnEntryTrochoidOpts x = t;
                x.rcOsc = kReject[c];
                double theta = kSentinel;
                double apRad = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_TrochoidEngage(&x, &theta, &apRad),
                                   XN_MATH_DEGENERATE);
                XN_CHECK_NEAR(theta, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_NEAR(apRad, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
            }
            for (int c = 0; c < 2; ++c) {
                XnEntryTrochoidOpts x = t;
                x.rcOsc = kZero[c];
                double theta = kSentinel;
                double apRad = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_TrochoidEngage(&x, &theta, &apRad),
                                   XN_MATH_DEGENERATE);
                XN_CHECK_NEAR(theta, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_NEAR(apRad, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
            }

            /* 「> 0」类域：HSM 的 `rBall`（`DBL_MAX` 在此**可观测**为 `XN_OK`）。 */
            for (int c = 0; c < 4; ++c) {
                XnEntryTrochoidOpts x = t;
                x.rBall = kAccept[c];
                double hsm = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_HsmEngageAngle(&x, &hsm), XN_OK);
            }
            for (int c = 0; c < 4; ++c) {
                XnEntryTrochoidOpts x = t;
                x.rBall = kReject[c];
                double hsm = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_HsmEngageAngle(&x, &hsm), XN_MATH_DEGENERATE);
                XN_CHECK_NEAR(hsm, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
            }
            for (int c = 0; c < 2; ++c) {
                XnEntryTrochoidOpts x = t;
                x.rBall = kZero[c];
                double hsm = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_HsmEngageAngle(&x, &hsm), XN_MATH_DEGENERATE);
                XN_CHECK_NEAR(hsm, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
            }

            /* 「≥ 0」类域：Engage 的 `ae`（`±0` **必须被接受**）。 */
            for (int c = 0; c < 4; ++c) {
                XnEntryTrochoidOpts x = t;
                x.ae = kAccept[c];
                double theta = kSentinel;
                double apRad = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_TrochoidEngage(&x, &theta, &apRad), XN_OK);
            }
            for (int c = 0; c < 2; ++c) {
                XnEntryTrochoidOpts x = t;
                x.ae = kZero[c];
                double theta = kSentinel;
                double apRad = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_TrochoidEngage(&x, &theta, &apRad), XN_OK);
            }
            for (int c = 0; c < 4; ++c) {
                XnEntryTrochoidOpts x = t;
                x.ae = kReject[c];
                double theta = kSentinel;
                double apRad = kSentinel;
                XN_CHECK_STATUS_EQ(XnEntry_TrochoidEngage(&x, &theta, &apRad),
                                   XN_MATH_DEGENERATE);
                XN_CHECK_NEAR(theta, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_NEAR(apRad, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
            }

            /* 「> 0」类域：Point 的 `omega` 与 `rcOsc`。 */
            for (int c = 0; c < 4; ++c) {
                XnEntryTrochoidOpts x = t;
                x.omega = kAccept[c];
                XnVec3 pt = Vec(kSentinel, kSentinel, kSentinel);
                XN_CHECK_STATUS_EQ(XnEntry_TrochoidPoint(&x, 0.0, &pt), XN_OK);
            }
            for (int c = 0; c < 4; ++c) {
                XnEntryTrochoidOpts x = t;
                x.omega = kReject[c];
                XnVec3 pt = Vec(kSentinel, kSentinel, kSentinel);
                XN_CHECK_STATUS_EQ(XnEntry_TrochoidPoint(&x, 0.0, &pt), XN_MATH_DEGENERATE);
                XN_CHECK_NEAR(pt.x, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_NEAR(pt.y, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
                XN_CHECK_NEAR(pt.z, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
            }
            for (int c = 0; c < 2; ++c) {
                XnEntryTrochoidOpts x = t;
                x.omega = kZero[c];
                XnVec3 pt = Vec(kSentinel, kSentinel, kSentinel);
                XN_CHECK_STATUS_EQ(XnEntry_TrochoidPoint(&x, 0.0, &pt), XN_MATH_DEGENERATE);
                XN_CHECK_NEAR(pt.x, kSentinel, 0.0, "失败不改写出参 ⇒ 哨兵原样保留");
            }
        }
    }
}

// ── 平行输运：roll 的传播、翻转约定与失败路径 ─────────────────────────────
XN_TEST(Unit, MathAxisTransport)
{
    const XnAxis from = Vec(0.0, 0.0, 1.0);
    const XnAxis to = Vec(0.5, 0.0, 0.8660254037844387);  ///< 绕 Y 轴转 30°
    const XnRoll roll = Vec(1.0, 0.0, 0.0);

    XnRoll out = Vec(kSentinel, kSentinel, kSentinel);
    double angle = kSentinel;

    XN_CHECK_STATUS(XnAxis_Transport(&from, &to, &roll, &out, &angle));

    /* **解析对照**：a×b = (0, 0.5, 0) ⇒ k = (0,1,0)；φ = 30°；
     * roll ⊥ k ⇒ roll' = roll·cosφ + (k×roll)·sinφ
     *            = (0.8660254037844387, 0, −0.5)。 */
    XN_CHECK_NEAR(out.x, 0.8660254037844387, 1e-12, "解析：roll' = roll·cos30°");
    XN_CHECK_NEAR(out.y, 0.0, 1e-12, "解析：roll' 的 y 分量为 0");
    XN_CHECK_NEAR(out.z, -0.5, 1e-12, "解析：(k×roll)·sin30° = (0,0,−1)·0.5");
    XN_CHECK_NEAR(angle, kPi / 6.0, 1e-12, "解析：两刀轴夹角 = 30° = π/6");
    XN_CHECK_NEAR(Len(out), 1.0, 1e-12, "解析：输出 roll 恒为单位长度");
    XN_CHECK_NEAR(Dot(out, to), 0.0, 1e-12, "解析：输出 roll 与目标刀轴正交");

    /* 同向：roll 原样保留，夹角为 0。 */
    const XnAxis same = Vec(0.0, 0.0, 1.0);
    out = Vec(kSentinel, kSentinel, kSentinel);
    angle = kSentinel;
    XN_CHECK_STATUS(XnAxis_Transport(&from, &same, &roll, &out, &angle));
    XN_CHECK_NEAR(out.x, 1.0, 1e-15, "解析：同向 ⇒ roll 原样保留");
    XN_CHECK_NEAR(out.y, 0.0, 1e-15, "解析：同向 ⇒ roll 原样保留");
    XN_CHECK_NEAR(out.z, 0.0, 1e-15, "解析：同向 ⇒ roll 原样保留");
    XN_CHECK_NEAR(angle, 0.0, 1e-15, "解析：同向 ⇒ 夹角 = 0");

    /* **法向翻转约定**（03 篇 §3.2）：a = −b 时以 roll 为转轴旋转 π，
     * roll 本身原样保留（而不是任选一个）。 */
    const XnAxis flipped = Vec(0.0, 0.0, -1.0);
    out = Vec(kSentinel, kSentinel, kSentinel);
    angle = kSentinel;
    XN_CHECK_STATUS(XnAxis_Transport(&from, &flipped, &roll, &out, &angle));
    XN_CHECK_NEAR(out.x, 1.0, 1e-15, "解析：翻转 ⇒ roll 原样保留（π 旋转的自变量）");
    XN_CHECK_NEAR(out.z, 0.0, 1e-15, "解析：翻转 ⇒ roll 原样保留（π 旋转的自变量）");
    XN_CHECK_NEAR(angle, kPi, 1e-12, "解析：反向 ⇒ 夹角 = π");

    /* 失败路径：空指针 / 零长度刀轴 / 非单位刀轴 / roll 未正交 / roll 零长。 */
    out = Vec(kSentinel, kSentinel, kSentinel);
    XN_CHECK_STATUS_EQ(XnAxis_Transport(nullptr, &to, &roll, &out, nullptr), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnAxis_Transport(&from, nullptr, &roll, &out, nullptr), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnAxis_Transport(&from, &to, nullptr, &out, nullptr), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnAxis_Transport(&from, &to, &roll, nullptr, nullptr), XN_BAD_PARAM);
    XN_CHECK_NEAR(out.x, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    const XnAxis zeroAxis = Vec(0.0, 0.0, 0.0);
    XN_CHECK_STATUS_EQ(XnAxis_Transport(&zeroAxis, &to, &roll, &out, nullptr),
                        XN_MATH_SINGULAR);
    XN_CHECK_NEAR(out.x, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    const XnAxis notUnit = Vec(0.0, 0.0, 2.0);
    XN_CHECK_STATUS_EQ(XnAxis_Transport(&notUnit, &to, &roll, &out, nullptr),
                        XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(out.x, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    const XnRoll notOrtho = Vec(0.0, 0.0, 1.0);   ///< 与 from 同向 ⇒ 不正交
    XN_CHECK_STATUS_EQ(XnAxis_Transport(&from, &to, &notOrtho, &out, nullptr),
                        XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(out.x, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    const XnRoll zeroRoll = Vec(0.0, 0.0, 0.0);
    XN_CHECK_STATUS_EQ(XnAxis_Transport(&from, &to, &zeroRoll, &out, nullptr),
                        XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(out.x, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    /* **第三类浮点入参（D-94）**：`XnVec3` 的**每个**分量喂 `NaN` / `±Inf` ⇒
     * 既有守卫（`XN_MATH_DEGENERATE`）的判据与错误码**原样保留**（D-102 ① 禁改
     * 既有守卫），失败**不改写**两个出参（哨兵实测）。
     * ⚠️ 守卫**只判非有限**：`0` 分量本身合法（零长度刀轴另有 `XN_MATH_SINGULAR`）。 */
    for (int arg = 0; arg < 3; ++arg) {
        for (int bi = 0; bi < 3; ++bi) {
            XnAxis badFrom = from;
            XnAxis badTo = to;
            XnRoll badRoll = roll;
            double* target = &badFrom.x;
            if (arg == 1) {
                target = &badTo.x;
            } else if (arg == 2) {
                target = &badRoll.x;
            }
            *target = kBadFloats[bi].value;
            out = Vec(kSentinel, kSentinel, kSentinel);
            angle = kSentinel;
            XN_CHECK_STATUS_EQ(XnAxis_Transport(&badFrom, &badTo, &badRoll, &out, &angle),
                                XN_MATH_DEGENERATE);
            XN_CHECK_NEAR(out.x, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
            XN_CHECK_NEAR(angle, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
        }
    }

    /* **位模式硬判据**（D-93）：同向刀轴 ⇒ `c = 1`、`s = 0` ⇒ roll 原样保留
     * （1.0/1.0 精确），夹角 = `atan2(0, 1)` = 0（精确）⇒ 出参**逐位**等于解析值。 */
    out = Vec(kSentinel, kSentinel, kSentinel);
    angle = kSentinel;
    XN_CHECK_STATUS(XnAxis_Transport(&from, &from, &roll, &out, &angle));
    XN_CHECK_EQ(BitsOf(out.x), BitsOf(1.0));
    XN_CHECK_EQ(BitsOf(out.y), BitsOf(0.0));
    XN_CHECK_EQ(BitsOf(out.z), BitsOf(0.0));
    XN_CHECK_EQ(BitsOf(angle), BitsOf(0.0));
}

// ── 球面插值：等角速度性质（与"归一化线性插值"严格区分）──────────────────
XN_TEST(Unit, MathAxisSlerp)
{
    const XnAxis v0 = Vec(0.0, 0.0, 1.0);
    const XnAxis v1 = Vec(0.5, 0.0, 0.8660254037844387);  ///< 绕 Y 轴 30°
    const double omega = kPi / 6.0;                        ///< 两刀轴夹角 = 30°

    XnAxis out = Vec(kSentinel, kSentinel, kSentinel);

    /* 端点：t = 0 ⇒ v0，t = 1 ⇒ v1。 */
    XN_CHECK_STATUS(XnAxis_Slerp(&v0, &v1, 0.0, &out));
    XN_CHECK_NEAR(out.x, 0.0, 1e-15, "解析：t=0 ⇒ v0");
    XN_CHECK_NEAR(out.z, 1.0, 1e-15, "解析：t=0 ⇒ v0");

    XN_CHECK_STATUS(XnAxis_Slerp(&v0, &v1, 1.0, &out));
    XN_CHECK_NEAR(out.x, 0.5, 1e-15, "解析：t=1 ⇒ v1");
    XN_CHECK_NEAR(out.z, 0.8660254037844387, 1e-15, "解析：t=1 ⇒ v1");

    /* 中点：角平分方向（sin15°, 0, cos15°）。 */
    XN_CHECK_STATUS(XnAxis_Slerp(&v0, &v1, 0.5, &out));
    XN_CHECK_NEAR(out.x, 0.25881904510252074, 1e-12, "解析：t=0.5 ⇒ sin15°");
    XN_CHECK_NEAR(out.y, 0.0, 1e-12, "解析：t=0.5 ⇒ 角平分在 XZ 平面内");
    XN_CHECK_NEAR(out.z, 0.9659258262890683, 1e-12, "解析：t=0.5 ⇒ cos15°");
    XN_CHECK_NEAR(Len(out), 1.0, 1e-12, "解析：输出恒为单位长度");

    /* **等角速度性质**：∠(v0, slerp(t)) = t·Ω。
     * 防的回归：用"分量线性插值再归一化"替代 slerp —— 那会改变角度随时间的
     * 分布、角速度不可控（08 篇 §4.2）。本条对 t=0.25/0.75 最有鉴别力。 */
    const double ts[4] = { 0.25, 0.5, 0.75, 1.0 };
    for (int i = 0; i < 4; ++i) {
        const double t = ts[i];
        XN_CHECK_STATUS(XnAxis_Slerp(&v0, &v1, t, &out));
        const double c = Dot(out, v0);
        const double ang = atan2(sqrt(1.0 - c * c), c);
        XN_CHECK_NEAR(ang, t * omega, 1e-9, "解析：等角速度 ⇒ ∠(v0, slerp(t)) = t·Ω");
    }

    /* 同向：无旋转可插，直接返回 v0。 */
    const XnAxis same = Vec(0.0, 0.0, 1.0);
    XN_CHECK_STATUS(XnAxis_Slerp(&v0, &same, 0.5, &out));
    XN_CHECK_NEAR(out.z, 1.0, 1e-15, "解析：同向 ⇒ 直接返回 v0");

    /* 反向：最短弧不唯一 ⇒ 判退化（而不是任选一条弧）。 */
    const XnAxis flipped = Vec(0.0, 0.0, -1.0);
    out = Vec(kSentinel, kSentinel, kSentinel);
    XN_CHECK_STATUS_EQ(XnAxis_Slerp(&v0, &flipped, 0.5, &out), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(out.x, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    /* t 越界 / 非有限 / 空指针：参数非法。 */
    out = Vec(kSentinel, kSentinel, kSentinel);
    XN_CHECK_STATUS_EQ(XnAxis_Slerp(&v0, &v1, -0.1, &out), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnAxis_Slerp(&v0, &v1, 1.1, &out), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnAxis_Slerp(&v0, &v1, std::numeric_limits<double>::quiet_NaN(),
                                    &out),
                        XN_BAD_PARAM);
    XN_CHECK_NEAR(out.x, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
    XN_CHECK_STATUS_EQ(XnAxis_Slerp(nullptr, &v1, 0.5, &out), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnAxis_Slerp(&v0, nullptr, 0.5, &out), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnAxis_Slerp(&v0, &v1, 0.5, nullptr), XN_BAD_PARAM);

    /* 零长度刀轴：奇异。 */
    const XnAxis zeroAxis = Vec(0.0, 0.0, 0.0);
    XN_CHECK_STATUS_EQ(XnAxis_Slerp(&zeroAxis, &v1, 0.5, &out), XN_MATH_SINGULAR);
    XN_CHECK_NEAR(out.x, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    /* 非单位刀轴：退化。 */
    const XnAxis notUnit = Vec(0.0, 0.0, 2.0);
    XN_CHECK_STATUS_EQ(XnAxis_Slerp(&notUnit, &v1, 0.5, &out), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(out.x, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");

    /* **第三类浮点入参（D-94）**：`XnVec3` 的**每个**分量喂 `NaN` / `±Inf` ⇒
     * 既有守卫（`XN_MATH_DEGENERATE`）的判据与错误码**原样保留**（D-102 ① 禁改
     * 既有守卫），失败**不改写**出参（哨兵实测）。 */
    for (int arg = 0; arg < 2; ++arg) {
        for (int bi = 0; bi < 3; ++bi) {
            XnAxis bad0 = v0;
            XnAxis bad1 = v1;
            double* target = &bad0.x;
            if (arg == 1) {
                target = &bad1.x;
            }
            *target = kBadFloats[bi].value;
            out = Vec(kSentinel, kSentinel, kSentinel);
            XN_CHECK_STATUS_EQ(XnAxis_Slerp(&bad0, &bad1, 0.5, &out), XN_MATH_DEGENERATE);
            XN_CHECK_NEAR(out.x, kSentinel, 0.0, "解析：失败不改写出参 ⇒ 哨兵原样保留");
        }
    }

    /* **位模式硬判据**（D-93）：同向刀轴 ⇒ 直接返回 `v0`（**逐位复制**，不经任何
     * 浮点运算）⇒ 出参**逐位**等于入参。 */
    out = Vec(kSentinel, kSentinel, kSentinel);
    XN_CHECK_STATUS(XnAxis_Slerp(&v0, &v0, 0.5, &out));
    XN_CHECK_EQ(BitsOf(out.x), BitsOf(v0.x));
    XN_CHECK_EQ(BitsOf(out.y), BitsOf(v0.y));
    XN_CHECK_EQ(BitsOf(out.z), BitsOf(v0.z));
}
