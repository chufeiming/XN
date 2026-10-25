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
 *      **rev3（组员 H · 0.7.0 第 2 波「测试早退漏检治理」）：把「REQUIRE
 *      不再中止」从检测力为零改成门禁红。**
 *      问题：Runner 对 XFAIL 用例判 `failed>0 ⇒ kXFail`，而 `kXFail`
 *      **不计入 `gate-failed`** ⇒ ⇒ XFAIL 用例内部的失败**产不出门禁红**
 *      ⇒ ⇒ 「REQUIRE 只记失败、不再中止」这条失效**在原实现下无人能看见**
 *      （实测：把 `RequireTrue`/`RequireEq` 的 `throw RequireAbort{}` 去掉后，
 *      全套件仍 `gate-failed=0`、退出码 0 —— 见交卷报告的实测读数）。
 *      修法（**纯用例文件内**，不改 `tests/Framework/` 下任何文件、不加豁免、
 *      不放宽判据、不删任何既有断言）：
 *        ① `Unit.RequireAbortPath` 在**越过中止点**时置位文件静态标志
 *           `g_abortBypassed`；
 *        ② 紧随其后的**非 XFAIL** 用例 `Unit.FrameworkSelfCheck` 断言
 *           该标志为假 ⇒ ⇒ 中止被绕过 ⇒ **门禁红**。
 *      ⇒ ★ **只可能红、不会误红**：标志仅在"真的越过中止点"时置位；
 *        用例被 `--filter` 过滤掉时标志恒假 ⇒ 观测用例仍然绿。
 *      ⇒ ★ **两条用例必须同在一个 TU 且本顺序固定**：框架按**注册序**执行
 *        用例，而同一 TU 内的静态初始化顺序 = 声明顺序 ⇒ 故把
 *        `Unit.RequireAbortPath` 放在 `Unit.FrameworkSelfCheck` **之前**
 *        （跨 TU 的静态初始化顺序标准未作规定 ⇒ 不把观测点放到别的 TU）。
 *
 *      **本文件不放"假绿"用例**（16 篇 §6 的立论：一旦硬追覆盖率数字，会诱导
 *      写出"执行了所有行但没有断言任何行为"的测试——那比没有测试更危险）。
 *      `XN_CHECK_EQ(1, 1)` 之类会让"L2 单元层已覆盖"这句话变成假的。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Status.h
 *  导出:   用例 Unit.RequireAbortPath / Unit.FrameworkSelfCheck
 *  不变量: 框架台账的 asserts/failed 增量与实际执行的断言条数一致（不可被镜像覆写）；
 *          `g_abortBypassed` 恒为假，除非 REQUIRE 真的没有中止当前用例
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev3  组员 H（0.7.0 第 2 波「测试早退漏检治理」）：补上
 *                    「REQUIRE 不再中止」这条失效的**门禁级**检出力（跨用例
 *                    观测：文件静态标志 + 非 XFAIL 观测用例），并订正原第 3 行
 *                    注释「若中止失效则本行也会红」——**实测为假**（XFAIL 吸收
 *                    失败，该行的失败进不了 `gate-failed`）。
 *                    ★ 断言条数 **+1**（`Unit.FrameworkSelfCheck` 新增 1 条，
 *                      已向负责人登记）；既有断言的判据与条数**一条未动**。
 *      2026-10-20  rev2  W27 测试组：移除两个已过期的实现占位用例
 *                    （CoreStatusPending / MathPending），改写为真实断言并
 *                    迁至 TestCore.cpp / TestMath.cpp；保留 RequireAbortPath
 *                    为 XFAIL 并写准注记（本用例是**故意的**框架自检）。
 *      2026-10-13  rev1  初版（骨架期：4 条——1 条框架自检 + 2 条 XFAIL + 1 条 SKIP）
 *============================================================================*/
#include "XN/Core/Status.h"

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 「REQUIRE 未中止」标志：`Unit.RequireAbortPath` 若越过中止点则置真。
/// @note 只在**真的越过**时置位 ⇒ 观测用例只可能红、不会误红。
/// @note 必须由**非 XFAIL** 用例来断言：XFAIL 用例内部的失败被 Runner 判成
///       `kXFail`，而 `kXFail` 不计入 `gate-failed` ⇒ 产不出门禁红。
bool g_abortBypassed = false;

} // namespace

// ── REQUIRE 中止路径自检（**故意失败**的框架自检，保留 XFAIL）──────────────
//
// **为什么这不是过期占位**：本用例的目的是验证 `XN_REQUIRE_*` 失败即中止
// 当前用例。它**必须失败**——若它通过，恰恰说明中止机制失效了。故它保留
// `XN_EXPECT_FAIL` 标记（XFAIL 不计门禁红），并**故意**让 REQUIRE 失败。
//
// **注记写准了什么**（原注记只说"验证 XN_REQUIRE_* 失败即中止"，没说清
// "为什么它必须红"）：XPASS ⇒ 门禁红 ⇒ 说明中止机制已失效，必须回头改写。
// 这正是 XPASS 判红机制的设计意图——它把"占位腐化"变成硬失败。
//
// ★ **rev3 订正**：本用例原先第 3 行带着一句「若中止失效则本行也会红」。
// **实测为假**——XFAIL 用例内部的失败一律被判成 `kXFail`，`kXFail` 不计入
// `gate-failed` ⇒ ⇒ 那行断言**没有任何门禁级检出力**。rev3 保留该行
// （它仍让"中止被绕过"在**台账数字**上可见：asserts 2→3、failed 1→2），
// 并把**门禁级**检出力交给 `Unit.FrameworkSelfCheck` 的跨用例观测。
XN_TEST(Unit, RequireAbortPath)
{
    XN_EXPECT_FAIL("框架自检（**故意失败**）：本用例须失败以证明 XN_REQUIRE_* "
                   "失败即中止当前用例并在中止点记失败；若它转为 XPASS，"
                   "说明中止机制已失效，必须回头改写。");

    XN_CHECK_TRUE(static_cast<long long>(0) < 1);   /* 中止前的计数探针 */
    XN_REQUIRE_EQ(static_cast<long long>(1), static_cast<long long>(2));

    /* ↓↓↓ 以下两行**只有「REQUIRE 没有中止」时**才可能执行到 ↓↓↓
     * 第一行：置位跨用例观测标志（门禁级检出力）。
     * 第二行：让"中止被绕过"在台账数字上可见（asserts 2→3、failed 1→2）。 */
    g_abortBypassed = true;
    XN_CHECK_TRUE(static_cast<long long>(2) == 3);   /* 中止被绕过时本行执行并失败 */
}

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

    /* ★ rev3：跨用例观测「REQUIRE 是否真的中止了当前用例」。
     * `Unit.RequireAbortPath` 只有在**越过中止点**时才会置位 `g_abortBypassed`
     * ⇒ ⇒ 本断言为假 ⇔ 中止机制被绕过 ⇒ ⇒ **门禁红**（本用例非 XFAIL）。
     * ⇒ 只可能红、不会误红：标志仅在真的越过中止点时置位；本用例被 `--filter`
     *   过滤掉时标志恒假 ⇒ 断言仍绿。 */
    XN_CHECK_FALSE(g_abortBypassed);
}
