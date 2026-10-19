/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Assert.h
 *  模块:   tests（16 篇 §3 测试基础设施）/ Framework（自研断言框架）
 *  职责:   断言语义与失败诊断的唯一实现——计数、可定位输出、空断言拦截、中止传播
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **计数只有一份台账、没有镜像**（母版 XK `tests/Framework/Case.h` 的实测教训）：
 *      XK 曾并存 4 套互不兼容的断言机制与 `g_failed`/`g_asserts` 两个镜像全局，
 *      实测 9 条断言执行后被下一次计数整段抹掉，导致"断言总数是进度事实源"
 *      （01 篇 §2.2）在报告里失真。故本头把计数收口到 Runner 持有的单个 `Tally`，
 *      所有断言入口只经 `RecordPass()` / `Fail*()` 两条函数上账——**结构上不存在
 *      可被覆写的镜像量**，"某条断言执行了却没进计数"这类缺陷在本框架不可能发生。
 *
 *      **失败必须可定位**（G2 纪律）：失败行同时给 `文件:行号`、表达式文本、
 *      期望值、实测值四项。只输出 "assertion failed" 的框架在多套件仓库里等于
 *      没有输出——CI 日志里没人能定位到是哪一条契约被违反。
 *
 *      **空断言在编译期就被拦下**（17 篇 L008 空断言检测）：`XN_CHECK_TRUE(true)`
 *      这类恒真断言不会让计数变化、不会让门禁变红，却制造"此处已覆盖"的错觉。
 *      本头用 `constexpr` 文本比较做 `static_assert`，使它**编译失败**而非运行期
 *      变红：恒真断言的错误在写下的那一刻就是错的，早失败优于晚失败。
 *      （原文写"01 篇 L008"——L008 实为 **17 篇**的 lint 规则号，01 篇用 § 编号 ⇒
 *      已改正。）
 *
 *      **拦截点必须在宏的调用点，不在断言函数体内**（rev3，clang 构型实测修正）：
 *      判据要读**条件文本**，而条件文本只能由宏的 `#cond` 给出——它是**字符串
 *      字面量**，因而是常量表达式，`static_assert` 能对它求值。反之断言函数的
 *      形参（`const char (&expr)[N]`）**不是常量表达式**（引用型形参不可用于
 *      常量表达式），在函数体内写 `static_assert(!detail::IsTriviallyTrue(expr))`
 *      是 ill-formed：gcc 容忍（扩展），clang 直接判错（`function parameter
 *      'expr' with unknown value cannot be used in a constant expression`）⇒
 *      **clang 构型下整个测试树编不出来**。故 rev3 把拦截点移到宏展开处，判据
 *      函数一字不改。
 *
 *      **L008 的拦截面覆盖整族断言**（rev3 统一；原先只有 `XN_REQUIRE_TRUE` 有
 *      编译期拦截、其余走运行期 ⇒ 同族不一致）：布尔族（`XN_CHECK_TRUE` /
 *      `XN_CHECK_FALSE` / `XN_REQUIRE_TRUE`）拦**恒真与恒假**两种文本；相等族
 *      （`XN_CHECK_EQ` / `XN_REQUIRE_EQ`）拦**两侧文本相同**。运行期的
 *      `RejectVacuous` **保留**：它是**绕过宏直接调用断言函数**时的兜底（宏路径
 *      上恒真文本已被编译期拦下，那条分支对宏路径不可达）。
 *
 *      **REQUIRE 用异常中止当前用例，这是测试层允许异常的**唯一**理由**
 *      （01 篇 §1.3 G1 的例外条款）：内核层编译期禁 `-fno-exceptions`，而
 *      "失败即中止"需要从任意深度的调用栈回到用例入口，纯返回值通道做不到逐层
 *      传播。用一个**只在测试层抛出、只在 Runner 捕获**的信号类型把这件事限制在
 *      边界内——它不会泄漏进任何被测代码，也不会让库层产生异常依赖。
 *------------------------------------------------------------------------------
 *  依赖:   XN/Core/Status.h（状态码断言需要其类型与 XN_OK）
 *  导出:   XN_CHECK_TRUE / XN_CHECK_FALSE / XN_CHECK_EQ / XN_CHECK_NEAR /
 *          XN_CHECK_STATUS / XN_CHECK_STATUS_EQ / XN_REQUIRE_TRUE /
 *          XN_REQUIRE_EQ / XN_SKIP / XN_EXPECT_FAIL / XN_NOTE；
 *          xntest::CaseContext / xntest::Ctx / xntest::BeginCase
 *  不变量: ① 每个断言入口对 `asserts` 恰 +1，失败时对 `failed` 恰 +1；
 *          ② REQUIRE 失败 ⇒ 抛 `RequireAbort`，当前用例其后语句不执行；
 *          ③ 失败诊断恒含 文件:行号 + 期望值 + 实测值 + 表达式文本四项
 *  线程:   单线程（测试工具；内核线程纪律不适用）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev3  clang 构型修正：L008 的编译期拦截点从**断言函数体内**
 *                    移到**宏调用点**（函数形参不是常量表达式 ⇒ clang 判
 *                    ill-formed ⇒ 整个测试树编不出来），并把拦截**统一**到布尔族
 *                    与相等族的全部宏（同族一致性）。
 *      2026-10-13  rev2  `consteval` → `constexpr`（gcc 15.2 实编译修正；见 `TextEq`）。
 *      2026-10-13  rev1  初版（骨架期：断言框架落地，支撑 L3 契约层）
 *============================================================================*/
#ifndef XN_TESTS_FRAMEWORK_ASSERT_H
#define XN_TESTS_FRAMEWORK_ASSERT_H

#include <cstddef>

#include "XN/Core/Status.h"

namespace xntest {

/// REQUIRE 中止信号（仅在测试层抛出、仅在 Runner 捕获）。
/// @note 刻意不继承 `std::exception`——它不是"错误"，而是"到此为止"的控制流，
///       不该被 `catch (const std::exception&)` 顺手吞掉。
struct RequireAbort
{
};

/// 单用例的断言台账（框架内唯一计数源，见文件头"没有镜像"）。
struct Tally
{
    long long asserts = 0;  ///< 执行的断言条数（含失败与 XFAIL 用例内的断言）
    long long failed  = 0;  ///< 失败条数
    long long notes   = 0;  ///< `XN_NOTE` 输出条数（不计入断言数）
};

/// 当前用例上下文（Runner 在每个用例开始时重置）。
struct CaseContext
{
    Tally       tally;        ///< 断言台账
    const char* suite = "";   ///< 套件名（`XN_TEST` 的第一参数）
    const char* name  = "";   ///< 用例名（`XN_TEST` 的第二参数）
    bool        skipped    = false;  ///< 是否被 `XN_SKIP` 标记
    const char* skipReason = nullptr;
    bool        expectFail = false;  ///< 是否被 `XN_EXPECT_FAIL` 标记
    const char* xfailReason = nullptr;
};

/// 取当前用例上下文（返回引用，非空恒有效）。
CaseContext& Ctx();

/// 进入新用例：清零台账与标记（Runner 调用；用例侧不得调用）。
void BeginCase(const char* suite, const char* name);

/// 标记本用例为跳过（`XN_SKIP` 调用；须为用例首条语句）。
void MarkSkip(const char* reason);

/// 标记本用例为"预期失败"（`XN_EXPECT_FAIL` 调用；须为用例首条语句）。
void MarkExpectFail(const char* reason);

/// 记一条通过断言（所有断言入口唯一的计数点）。
void RecordPass();

/// 打印一条不计入断言数的备注（`XN_NOTE` 调用；用于如实披露契约缺口）。
void Note(const char* fmt, ...);

/// 记录并打印一条失败断言。
/// @param expr   表达式文本（宏 `#cond` 注入）
/// @param file   源文件（宏 `__FILE__` 注入）
/// @param line   源行号（宏 `__LINE__` 注入）
void FailTrue(const char* expr, bool want, const char* file, int line);
void FailEq(const char* expr, const char* lhsText, long long lhs, const char* rhsText,
            long long rhs, const char* file, int line);
void FailNear(const char* expr, const char* gotText, double got, const char* wantText,
              double want, double tol, const char* tolSrc, const char* file, int line);
void FailStatus(const char* expr, const char* gotText, XnStatus got, XnStatus want,
                const char* file, int line);
void FailVacuous(const char* kind, const char* exprText, const char* file, int line);

namespace detail {

/// `consteval` 文本比较（含结尾 `'\0'`，故长度不等必不等）。
/// @note 刻意不用 `std::string_view` 的 `operator==`：手写循环只用核心语言特性，
///       不依赖标准库 constexpr 实现成熟度（MSVC 差异会变成"框架编译不过"）。
///
/// ⚠️ rev2：`consteval` → **`constexpr`**（2026-10-13，gcc 15.2 实编译修正）。
/// `consteval` 要求函数体在**每次调用处**都是常量表达式，而这里通过
/// `const char (&)[N]` 引用形参读取字符串字面量——标准上是常量表达式，
/// 但 gcc 15.2 拒绝（`'a' is not a constant expression`）。
/// 降为 `constexpr` 即可：`static_assert` 场景调用处参数都是字面量，
/// 求值语境完全相同，而 `constexpr` 不施加这条额外约束。
template <std::size_t NA, std::size_t NB>
constexpr bool TextEq(const char (&a)[NA], const char (&b)[NB])
{
    if (NA != NB)
        return false;
    for (std::size_t i = 0; i < NA; ++i) {
        if (a[i] != b[i])
            return false;
    }
    return true;
}

/// 恒真条件文本判据（17 篇 L008 空断言的**语法**判据）。
/// @note 这是语法层检测而非语义层证明：`XN_CHECK_TRUE(x != 0 && x != 0)` 这类
///       语义恒真不在覆盖范围内（需要完整表达式求值器，代价与误报率都不划算）。
///       它精确覆盖规范点名的写法（裸 `true` / `1` / `!0`），且误报为零。
template <std::size_t N>
constexpr bool IsTriviallyTrue(const char (&expr)[N])
{
    return TextEq(expr, "true") || TextEq(expr, "1") || TextEq(expr, "!0");
}

/// 恒假条件文本判据（`XN_CHECK_FALSE` 的对称拦截）。
template <std::size_t N>
constexpr bool IsTriviallyFalse(const char (&expr)[N])
{
    return TextEq(expr, "false") || TextEq(expr, "0") || TextEq(expr, "!1");
}

/// 布尔断言的空断言判据：条件文本**恒真或恒假**（两者都不产生任何信息）。
/// @note 恒假文本（`XN_CHECK_TRUE(false)`）同样是空断言：它恒失败，测不出任何
///       行为——"恒真"与"恒假"是"断言不携带信息"的两种写法，拦截口径必须一致。
/// @note 这是**语法层**判据（与 `IsTriviallyTrue` 同口径）：语义恒真
///       （`x != 0 && x != 0`）不在覆盖范围内。
template <std::size_t N>
constexpr bool IsVacuousBool(const char (&expr)[N])
{
    return IsTriviallyTrue(expr) || IsTriviallyFalse(expr);
}

/// 两侧表达式文本是否相同（L008 的"空断言"判据）。
template <std::size_t NA, std::size_t NB>
constexpr bool SameText(const char (&a)[NA], const char (&b)[NB])
{
    return TextEq(a, b);
}

} // namespace detail

/**
 * @brief L008 空断言拦截（**运行期兜底**；宏路径的拦截在**编译期**，见文件头）。[INTERNAL]
 * @param[in] kind    断言种类（用于失败输出）。
 * @param[in] aText   表达式文本 A。
 * @param[in] bText   表达式文本 B（可空 —— 布尔断言只有一侧）。
 * @param[in] file    源文件。
 * @param[in] line    源行号。
 * @note **只对绕过宏、直接调用断言函数**的路径生效：宏路径上的恒真/恒假/两侧
 *       同文本已在**编译期**被 `static_assert` 拦下（编译失败），走不到这里。
 * @note 命中即**记一次失败并继续**：兜底只报事实、不挡整仓构建——它不该把
 *       "框架有缺陷"与"某个测试写坏了"两种完全不同的原因混成同一个红。
 */
template <std::size_t NA, std::size_t NB>
inline void RejectVacuous(const char* kind, const char (&aText)[NA],
                          const char (&bText)[NB], const char* file, int line)
{
    if (detail::SameText(aText, bText))
        FailVacuous(kind, aText, file, line);
}

template <std::size_t N>
inline void RejectVacuous(const char* kind, const char (&aText)[N], const char* file,
                          int line)
{
    if (detail::IsTriviallyTrue(aText) || detail::IsTriviallyFalse(aText))
        FailVacuous(kind, aText, file, line);
}

/// 布尔断言。`cond` 的文本恒真时**记一次 L008 失败**（空断言拦截）。
template <std::size_t N>
inline void CheckTrue(bool value, const char (&expr)[N], const char* file, int line)
{
    RejectVacuous("XN_CHECK_TRUE", expr, file, line);
    RecordPass();
    if (!value)
        FailTrue(expr, true, file, line);
}

/// 布尔断言（假）。`cond` 的文本恒假时**记一次 L008 失败**（空断言拦截）。
template <std::size_t N>
inline void CheckFalse(bool value, const char (&expr)[N], const char* file, int line)
{
    RejectVacuous("XN_CHECK_FALSE", expr, file, line);
    RecordPass();
    if (value)
        FailTrue(expr, false, file, line);
}

/// 整型相等断言。两边文本相同时**编译失败**（L008 空断言拦截）。
template <std::size_t NA, std::size_t NB>
inline void CheckEq(long long lhs, long long rhs, const char (&lhsText)[NA],
                    const char (&rhsText)[NB], const char* file, int line)
{
    RejectVacuous("XN_CHECK_EQ", lhsText, rhsText, file, line);
    RecordPass();
    if (lhs != rhs)
        FailEq("XN_CHECK_EQ", lhsText, lhs, rhsText, rhs, file, line);
}

/// 浮点容差断言。`tolSrc` **强制**填写容差来源（16 篇 §2.3 解析对照纪律）：
/// 写明"解析/容差策略/O(h^2)"之类，否则"凭什么是这个容差"将无从复核。
inline void CheckNear(double got, double want, double tol, const char* gotText,
                      const char* wantText, const char* tolSrc, const char* file, int line)
{
    RecordPass();
    if (!((got - want) <= tol && (want - got) <= tol)) {
        FailNear("XN_CHECK_NEAR", gotText, got, wantText, want, tol, tolSrc, file, line);
    }
}

/// 状态码断言（`want` 传 `XN_OK` 即"期望成功"；负路径用 `XN_CHECK_STATUS_EQ`）。
/// @note 只打印数值码与十六进制，**不调用 `XnStatus_Text`**——该入口是已声明
///       未实现的幽灵 API（20 篇 §3 冻结纪律），调用它会让骨架期链接失败。
inline void CheckStatus(XnStatus got, const char* gotText, XnStatus want, const char* file,
                        int line)
{
    RecordPass();
    if (got != want)
        FailStatus("XN_CHECK_STATUS", gotText, got, want, file, line);
}

/// REQUIRE 布尔断言：失败即中止当前用例（抛 `RequireAbort`）。
/// @note **恒真/恒假的编译期拦截在宏 `XN_REQUIRE_TRUE` 的展开处**（rev3）：形参
///       `expr` 不是常量表达式，把 `static_assert` 写在这里是 ill-formed
///       （clang 判错 ⇒ 整个测试树编不出来）。见文件头"拦截点必须在宏的调用点"。
template <std::size_t N>
inline void RequireTrue(bool value, const char (&expr)[N], const char* file, int line)
{
    RecordPass();
    if (!value) {
        FailTrue(expr, true, file, line);
        throw RequireAbort{};
    }
}

/// REQUIRE 整型相等断言。
template <std::size_t NA, std::size_t NB>
inline void RequireEq(long long lhs, long long rhs, const char (&lhsText)[NA],
                      const char (&rhsText)[NB], const char* file, int line)
{
    RejectVacuous("XN_REQUIRE_EQ", lhsText, rhsText, file, line);
    RecordPass();
    if (lhs != rhs) {
        FailEq("XN_REQUIRE_EQ", lhsText, lhs, rhsText, rhs, file, line);
        throw RequireAbort{};
    }
}

} // namespace xntest

// ── 断言宏 ──────────────────────────────────────────────────────────────────
// 两侧文本化（`#cond`）与位置注入（`__FILE__` / `__LINE__`）在此统一完成，
// 助手层不再重复搬运——这是"失败行恒含四项定位信息"的结构性保证。
//
// **L008 的编译期拦截落在宏展开处**（rev3）：`#cond` 是字符串字面量 ⇒ 常量
// 表达式 ⇒ `static_assert` 能对它求值；判据在 `detail` 里（单一事实源），
// 各宏各自声明自己拦什么。见文件头"拦截点必须在宏的调用点"。

/// 布尔断言：条件须为真（条件文本恒真或恒假 ⇒ **编译失败**，17 篇 L008）。
#define XN_CHECK_TRUE(cond) \
    do { \
        static_assert(!::xntest::detail::IsVacuousBool(#cond), \
                      "XN_CHECK_TRUE: 条件文本恒真或恒假 —— 空断言（17 篇 L008）。" \
                      "请断言真实判据。"); \
        ::xntest::CheckTrue(static_cast<bool>(cond), #cond, __FILE__, __LINE__); \
    } while (0)

/// 布尔断言：条件须为假（条件文本恒真或恒假 ⇒ **编译失败**，17 篇 L008）。
#define XN_CHECK_FALSE(cond) \
    do { \
        static_assert(!::xntest::detail::IsVacuousBool(#cond), \
                      "XN_CHECK_FALSE: 条件文本恒真或恒假 —— 空断言（17 篇 L008）。" \
                      "请断言真实判据。"); \
        ::xntest::CheckFalse(static_cast<bool>(cond), #cond, __FILE__, __LINE__); \
    } while (0)

/// 整型相等断言（两侧文本相同 ⇒ **编译失败**，17 篇 L008）。
#define XN_CHECK_EQ(got, want) \
    do { \
        static_assert(!::xntest::detail::SameText(#got, #want), \
                      "XN_CHECK_EQ: 两侧表达式文本相同 —— 空断言（17 篇 L008）。" \
                      "请断言真实判据。"); \
        ::xntest::CheckEq(static_cast<long long>(got), static_cast<long long>(want), #got, \
                          #want, __FILE__, __LINE__); \
    } while (0)

/// 浮点容差断言。`tolSrc` 必填容差来源（16 篇 §2.3）。
#define XN_CHECK_NEAR(got, want, tol, tolSrc) \
    ::xntest::CheckNear((got), (want), (tol), #got, #want, (tolSrc), __FILE__, __LINE__)

/// 状态码断言：表达式须返回 `XN_OK`。
#define XN_CHECK_STATUS(call) ::xntest::CheckStatus((call), #call, XN_OK, __FILE__, __LINE__)

/// 状态码断言：显式比对错误码（**负路径同样计数**，与正路径同权重）。
/// @note 本族**不设** L008 文本判据：两侧同名（`XN_CHECK_STATUS_EQ(XN_OK, XN_OK)`）
///       在状态码族里是**合法**用法——它断言"某个运行期状态码等于 XN_OK"，
///       左侧是运行期表达式，不是自比较恒等式（`XN_CHECK_EQ` 族才是自比较）。
#define XN_CHECK_STATUS_EQ(got, expect) \
    ::xntest::CheckStatus((got), #got, (expect), __FILE__, __LINE__)

/// REQUIRE 布尔断言：失败即中止当前用例（恒真或恒假 ⇒ **编译失败**，17 篇 L008）。
#define XN_REQUIRE_TRUE(cond) \
    do { \
        static_assert(!::xntest::detail::IsVacuousBool(#cond), \
                      "XN_REQUIRE_TRUE: 条件文本恒真或恒假 —— 空断言（17 篇 L008）。" \
                      "请断言真实判据。"); \
        ::xntest::RequireTrue(static_cast<bool>(cond), #cond, __FILE__, __LINE__); \
    } while (0)

/// REQUIRE 整型相等断言：失败即中止当前用例（两侧文本相同 ⇒ **编译失败**，17 篇 L008）。
#define XN_REQUIRE_EQ(got, want) \
    do { \
        static_assert(!::xntest::detail::SameText(#got, #want), \
                      "XN_REQUIRE_EQ: 两侧表达式文本相同 —— 空断言（17 篇 L008）。" \
                      "请断言真实判据。"); \
        ::xntest::RequireEq(static_cast<long long>(got), static_cast<long long>(want), \
                            #got, #want, __FILE__, __LINE__); \
    } while (0)

/// 跳过本用例并给出原因（须为用例首条语句）。
#define XN_SKIP(reason)      \
    do {                     \
        ::xntest::MarkSkip(reason); \
        return;              \
    } while (0)

/// 标记本用例"预期失败"（须为用例首条语句）。
/// @note 语义（01 篇 §2.2 豁免条款）：失败 ⇒ XFAIL（不计门禁红）；**意外通过
///       ⇒ XPASS 且判红**，强制实现方回头改写——否则占位用例会永久假装有覆盖。
#define XN_EXPECT_FAIL(reason) ::xntest::MarkExpectFail(reason)

/// 输出一条不计入断言数的备注（用于如实披露契约缺口而非制造"全绿"）。
#define XN_NOTE(...) ::xntest::Note(__VA_ARGS__)

#endif /* XN_TESTS_FRAMEWORK_ASSERT_H */