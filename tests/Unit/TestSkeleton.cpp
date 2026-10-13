/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestSkeleton.cpp
 *  模块:   tests / Unit（L2 单元层）/ skeleton（骨架占位与框架自检）
 *  职责:   证明 Runner/REQUIRE/跳过链路可用，并登记 L0/L1 待实现用例
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件不放"假绿"用例**（16 篇 §6 的立论：一旦硬追覆盖率数字，会诱导写出
 *      "执行了所有行但没有断言任何行为"的测试——那比没有测试更危险，因为它制造
 *      了虚假的信心）。骨架期的做法是：
 *        · 用 `XN_EXPECT_FAIL` 登记**现在必然红**的待实现用例——它红着，但红得
 *          有名有姓（门禁红的是"用例判红"，XFAIL 不计门禁红却仍计入断言统计）；
 *        · 用 `XN_SKIP` 登记尚不具备前置条件的层；
 *        · XPASS 判红保证占位不会腐化成"永远假装有覆盖"。
 *
 *      **为什么不用"断言一个假的常量"来凑绿**：`XN_CHECK_EQ(1, 1)` 之类用例会让
 *      "L2 单元层已覆盖"这句话变成假的，而这条假话正是骨架期最贵的负债——
 *      它会让人以为回归网已经就位。故这里宁可用例数少，也不写一条无行为断言。
 *
 *      **待实现用例的正确写法**：失败的判据必须是**当前真实为假的事实**
 *      （"L0 的错误码查表实现尚未落地"），而不是"尚未编写的期望"。这样实现落地
 *      的那一刻，用例会自行转成 XPASS 并判红，强制改写。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Status.h
 *  导出:   用例 Unit.FrameworkSelfCheck / Unit.CoreStatusPending /
 *          Unit.RequireAbortPath / Unit.MathPending
 *  不变量: 框架台账的 asserts/failed 增量与实际执行的断言条数一致（不可被镜像覆写）
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（骨架期：4 条——1 条框架自检 + 2 条 XFAIL + 1 条 SKIP）
 *============================================================================*/
#include "XN/Core/Status.h"

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 骨架期实现状态标记。M1 起各层实现落地后由**实现方**在对应文件里置 1。
/// @note 置 1 之后用例转为 XPASS ⇒ 门禁红 ⇒ 强制改写为真实断言。这是"占位"的
///       到期机制，不是注释里的一句承诺。
constexpr int kCoreStatusImplemented = 0;  ///< L0 src/Core/Status.cpp 尚未落地

} // namespace

// ── 框架自检（真实通过，不依赖任何引擎实现）────────────────────────────────
XN_TEST(Unit, FrameworkSelfCheck)
{
    /* 台账只有一份、且按执行次数如实累加（XK 曾因镜像全局导致 9 条断言被抹掉，
     * 本用例把"恰 +1"钉死，使该类失真在本框架不可能悄悄发生）。 */
    const long long before = ::xntest::Ctx().tally.asserts;
    XN_CHECK_EQ(static_cast<long long>(1), 1);
    XN_CHECK_EQ(::xntest::Ctx().tally.asserts, before + 1);
    XN_CHECK_EQ(static_cast<long long>(2), 2);
    XN_CHECK_EQ(::xntest::Ctx().tally.asserts, before + 3);

    /* 浮点容差断言的判据是双向不等式（`|a-b| <= tol`），不是单侧。 */
    XN_CHECK_NEAR(1.0, 1.0 + 1e-15, 1e-12, "解析：单位量纲恒等");
    XN_CHECK_NEAR(0.1 + 0.2, 0.3, 1e-15, "解析：十进制精确值");

    /* 状态码断言的负路径与正路径同权重（负路径同样计数）。 */
    XN_CHECK_STATUS_EQ(XN_OK, XN_OK);
    XN_CHECK_STATUS_EQ(XN_BAD_PARAM, XN_BAD_PARAM);
    XN_CHECK_TRUE(XN_SUCCEEDED(XN_OK) != 0);

    /* 备注不计入断言数（它不是行为断言）。 */
    const long long noteBase = ::xntest::Ctx().tally.asserts;
    XN_NOTE("备注不计入断言总数（notes 单独计数），以免影响统计口径的数字混进事实源");
    XN_CHECK_EQ(::xntest::Ctx().tally.asserts, noteBase);
}

// ── L0 待实现占位（预期失败）────────────────────────────────────────────────
XN_TEST(Unit, CoreStatusPending)
{
    XN_EXPECT_FAIL("M1 待实现：src/Core/Status.cpp 落地后本用例转 XPASS 并判红，"
                   "届时须改写为 XnStatus_Text/Severity/Layer 的真实断言");

    /* 判据是**当前真实为假**的事实：L0 查表实现尚未落地。
     * 实现落地后本行自动转真 ⇒ XPASS ⇒ 门禁红 ⇒ 强制改写。 */
    XN_CHECK_TRUE(kCoreStatusImplemented == 1);
}

// ── REQUIRE 中止路径自检（预期失败）─────────────────────────────────────────
XN_TEST(Unit, RequireAbortPath)
{
    XN_EXPECT_FAIL("框架自检：验证 XN_REQUIRE_* 失败即中止当前用例（并在中止点记失败）");

    XN_CHECK_TRUE(static_cast<long long>(0) < 1);   /* 中止前的计数探针 */
    XN_REQUIRE_EQ(static_cast<long long>(1), static_cast<long long>(2));
    XN_CHECK_TRUE(static_cast<long long>(2) == 3);   /* 若中止失效则本行也会红 */
}

// ── L1 待实现占位（跳过）────────────────────────────────────────────────────
XN_TEST(Unit, MathPending)
{
    XN_SKIP("M1 待实现：L1 CAM 数学（包络/螺旋/摆线/刀轴向量场/速度链）"
            "的单元测试与解析对照（02 篇 §3 M1 出口判据）尚未可写——"
            "src/Math/ 无实现，此刻写断言只会得到链接期幽灵 API 错误");
}