/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestSkeleton.cpp
 *  模块:   tests / Unit（L2 单元层）/ skeleton（框架自检）
 *  职责:   证明 Runner/REQUIRE/中止链路可用；**只放框架自检，不放实现占位**
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件现在只剩"框架自检"**（W27 测试组的处置，见下）。实现落地后，
 *      骨架期的三个占位用例已按其自身声明的到期机制逐个处理完毕：
 *
 *        · `Unit.CoreStatusPending`（XFAIL）——判据是"`src/Core/Status.cpp`
 *          尚未落地"这一**当时为真**的事实；实现落地后判据转真 ⇒ XPASS ⇒
 *          门禁红 ⇒ 强制改写。现已改写为对 `XnStatus_Text`/`Severity`/`Layer`
 *          三个查表入口的**真实行为断言**，迁至 `tests/Unit/TestCore.cpp`。
 *        · `Unit.MathPending`（SKIP）——理由写的是"`src/Math/` 无实现"，
 *          而该目录已有 6 个实现文件（Pos/Step/Speed/AxisField/Entry/
 *          MathSelfTest），理由已不成立。现已改写为对 L1 数学的**解析对照
 *          断言**，迁至 `tests/Unit/TestMath.cpp`。
 *        · `Unit.RequireAbortPath`（XFAIL）——**不是实现占位，而是故意的框架
 *          自检**：它必须失败才能证明 `XN_REQUIRE_*` 失败即中止当前用例。
 *          故**保留 XFAIL**，只把注记写准（见该用例处）。
 *
 *      **为什么不给自检用例套上"真实断言"**：把一个必须失败的用例改写成
 *      永远通过的用例，就等于**删掉了对中止机制的覆盖**——REQUIRE 静默失效
 *      （不中止、继续往下跑）在本框架里是**最难发现**的一类缺陷：它不产生
 *      任何红，只会让"失败即中止"这条契约悄悄失效而无人察觉。故此处**故意
 *      让它红**，并用 XFAIL 把它排除在门禁红之外。
 *
 *      **本文件不放"假绿"用例**（16 篇 §6 的立论：一旦硬追覆盖率数字，会诱导
 *      写出"执行了所有行但没有断言任何行为"的测试——那比没有测试更危险）。
 *      `XN_CHECK_EQ(1, 1)` 之类会让"L2 单元层已覆盖"这句话变成假的。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Status.h
 *  导出:   用例 Unit.FrameworkSelfCheck / Unit.RequireAbortPath
 *  不变量: 框架台账的 asserts/failed 增量与实际执行的断言条数一致（不可被镜像覆写）
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W27 测试组：移除两个已过期的实现占位用例
 *                    （CoreStatusPending / MathPending），改写为真实断言并
 *                    迁至 TestCore.cpp / TestMath.cpp；保留 RequireAbortPath
 *                    为 XFAIL 并写准注记（本用例是**故意的**框架自检）。
 *      2026-10-13  rev1  初版（骨架期：4 条——1 条框架自检 + 2 条 XFAIL + 1 条 SKIP）
 *============================================================================*/
#include "XN/Core/Status.h"

#include "Framework/Assert.h"
#include "Framework/Runner.h"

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

// ── REQUIRE 中止路径自检（**故意失败**的框架自检，保留 XFAIL）──────────────
//
// **为什么这不是过期占位**：本用例的目的是验证 `XN_REQUIRE_*` 失败即中止
// 当前用例。它**必须失败**——若它通过，恰恰说明中止机制失效了。故它保留
// `XN_EXPECT_FAIL` 标记（XFAIL 不计门禁红），并**故意**让 REQUIRE 失败。
//
// **注记写准了什么**（原注记只说"验证 XN_REQUIRE_* 失败即中止"，没说清
// "为什么它必须红"）：XPASS ⇒ 门禁红 ⇒ 说明中止机制已失效，必须回头改写。
// 这正是 XPASS 判红机制的设计意图——它把"占位腐化"变成硬失败。
XN_TEST(Unit, RequireAbortPath)
{
    XN_EXPECT_FAIL("框架自检（**故意失败**）：本用例须失败以证明 XN_REQUIRE_* "
                   "失败即中止当前用例并在中止点记失败；若它转为 XPASS，"
                   "说明中止机制已失效，必须回头改写。");

    XN_CHECK_TRUE(static_cast<long long>(0) < 1);   /* 中止前的计数探针 */
    XN_REQUIRE_EQ(static_cast<long long>(1), static_cast<long long>(2));
    XN_CHECK_TRUE(static_cast<long long>(2) == 3);   /* 若中止失效则本行也会红 */
}
