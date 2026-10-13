/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Runner.cpp
 *  模块:   tests（16 篇 §3 测试基础设施）/ Framework（自研测试运行器）
 *  职责:   用例执行循环、清单交叉校验、过滤/列表与汇总口径输出
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **一次运行摆出全部缺陷**：用例失败、REQUIRE 中止、异常逃逸都不中止整体
 *      运行，只有"框架自身不自洽"（清单不一致 / 注册表为空）才立即返回非 0。
 *      理由与 `Diag.h` 断言纪律 ② 同源——运行器无权替使用者决定何时停止收集。
 *
 *      **XPASS 判红是刻意的**：被 `XN_EXPECT_FAIL` 标记的用例一旦意外通过，
 *      说明被占位的实现已经落地而用例没跟上。此时判红会逼人改写用例，
 *      否则占位用例会永久假装有覆盖——这正是"骨架期的测试不再更新"这一腐化
 *      路径的入口。
 *
 *      **异常只在两处被识别**：`RequireAbort`（用例内 REQUIRE 中止）与
 *      `std::exception`（未捕获异常 ⇒ 该用例判红）。二者都在**用例边界**被捕获，
 *      绝不穿过测试层进入被测代码。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Runner.h、Framework/Assert.h、<chrono>、<cstdio>、<cstring>、
 *          <exception>、<set>、<string>
 *  导出:   xntest::Registry::Instance、xntest::RunAll
 *  不变量: 见 Framework/Runner.h 的"不变量"字段（三条逐条对应）
 *  线程:   单线程（测试工具；内核线程纪律不适用）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（骨架期）
 *============================================================================*/
#include "Framework/Runner.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <exception>
#include <set>
#include <string>

#include "Framework/Assert.h"

namespace xntest {
namespace {

/// 用例终态（五态；SKIP 与 XFAIL 不使门禁变红，XPASS 变红）。
enum class State
{
    kPass,
    kFail,
    kXFail,
    kXPass,
    kSkip
};

/// 运行统计（汇总口径的唯一计算处）。
struct RunStats
{
    long long cases     = 0;  ///< 执行的用例数
    long long asserts   = 0;  ///< 执行的断言数（各用例求和）
    long long failed    = 0;  ///< 失败的断言数（**含 XFAIL 用例内**，见文件头口径）
    long long notes     = 0;  ///< XN_NOTE 条数
    long long gateRed   = 0;  ///< 使退出码非零的用例数（kFail + kXPass）
    long long xfailed   = 0;
    long long xpassed   = 0;
    long long skipped   = 0;
    double    totalMs   = 0.0;
};

/// 用例全名（GTest 风格：`XnTest.<套件>.<用例>`）。
std::string FullName(const TestCase& tc)
{
    return std::string("XnTest.") + tc.suite + "." + tc.name;
}

/// 终态文本（与 `State` 一一对应，不允许拼错）。
const char* StateText(State s)
{
    switch (s) {
    case State::kPass:  return "     OK";
    case State::kFail:  return "  FAILED";
    case State::kXFail: return "  XFAIL";
    case State::kXPass: return "  XPASS";
    case State::kSkip:  return "   SKIP";
    }
    return "  UNKNOWN";
}

/// 执行单条用例并判定终态。
/// @note REQUIRE 中止与异常逃逸都在此收口，用例体本身不含任何异常处理代码。
State RunOne(const TestCase& tc, RunStats& stats)
{
    BeginCase(tc.suite, tc.name);
    try {
        tc.fn();
    } catch (const RequireAbort&) {
        /* 失败已在 RequireTrue/RequireEq 内记账，此处只需停止执行本用例。 */
    } catch (const std::exception& e) {
        FailTrue("用例抛出未捕获的 std::exception", false, __FILE__, __LINE__);
        std::printf("  what : %s\n", e.what());
    } catch (...) {
        FailTrue("用例抛出未捕获的未知异常", false, __FILE__, __LINE__);
    }

    const CaseContext& ctx = Ctx();
    State state;
    if (ctx.skipped) {
        state = State::kSkip;
    } else if (ctx.tally.failed > 0) {
        state = ctx.expectFail ? State::kXFail : State::kFail;
    } else {
        state = ctx.expectFail ? State::kXPass : State::kPass;
    }

    stats.cases   += 1;
    stats.asserts += ctx.tally.asserts;
    stats.failed  += ctx.tally.failed;
    stats.notes   += ctx.tally.notes;
    switch (state) {
    case State::kPass:
    case State::kFail:
    case State::kXPass:
        break;
    case State::kXFail:
        stats.xfailed += 1;
        break;
    case State::kSkip:
        stats.skipped += 1;
        break;
    }

    const char* why = "";
    if (ctx.skipped && ctx.skipReason != nullptr)
        why = ctx.skipReason;
    else if (ctx.expectFail && ctx.xfailReason != nullptr)
        why = ctx.xfailReason;

    std::printf("[%s] %-46s asserts=%-5lld failed=%-3lld %s\n", StateText(state),
                FullName(tc).c_str(), ctx.tally.asserts, ctx.tally.failed, why);
    return state;
}

/// 核对声明清单与注册表（双向）。返回不一致条数。
/// @note 双向而非单向：多出来的注册项意味着有人加了用例却没写进清单，
///       清单会因此失去"可读的用例库存"价值（14 篇 §4 要求口径可核对）。
int CrossCheck(const DeclaredCase* declared, std::size_t nDeclared)
{
    const std::vector<TestCase>& cases = Registry::Instance().Cases();
    std::set<std::string> registered;
    for (const TestCase& tc : cases)
        registered.insert(FullName(tc));

    int bad = 0;
    std::set<std::string> declaredSet;
    for (std::size_t i = 0; i < nDeclared; ++i) {
        std::string full = std::string("XnTest.") + declared[i].suite + "." + declared[i].name;
        declaredSet.insert(full);
        if (registered.find(full) == registered.end()) {
            std::printf("FATAL 清单缺登记: %s 已写入声明清单，但没有对应的 XN_TEST\n",
                        full.c_str());
            ++bad;
        }
    }
    for (const std::string& full : registered) {
        if (declaredSet.find(full) == declaredSet.end()) {
            std::printf("FATAL 缺声明: %s 已注册为 XN_TEST，但没有写进 TestMain 的声明清单\n",
                        full.c_str());
            ++bad;
        }
    }
    if (bad == 0) {
        std::printf("[  PASSED ] 清单交叉校验: 声明 %zu 条 == 注册 %zu 条\n", nDeclared,
                    cases.size());
    }
    return bad;
}

/// 打印用法。
void PrintUsage(const char* exe)
{
    std::printf(
        "usage: %s [--filter <子串>] [--list] [--help]\n"
        "  --filter <子串>  只执行 XnTest.<套件>.<用例> 全名含该子串的用例\n"
        "  --list           列出全部用例（登记为空时返回非 0：空跑即绿是最隐蔽的假绿）\n"
        "  --help           本帮助\n",
        exe);
}

} // namespace

Registry& Registry::Instance()
{
    static Registry inst;
    return inst;
}

void Registry::Add(const char* suite, const char* name, TestFn fn)
{
    cases_.push_back(TestCase{suite, name, fn});
}

int RunAll(const DeclaredCase* declared, std::size_t nDeclared, int argc, char** argv)
{
    const char* filter = nullptr;
    bool        list   = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            PrintUsage(argv[0]);
            return 0;
        }
        if (std::strcmp(argv[i], "--list") == 0) {
            list = true;
        } else if (std::strcmp(argv[i], "--filter") == 0 && i + 1 < argc) {
            filter = argv[++i];
        } else {
            std::printf("FATAL 未知参数: %s\n", argv[i]);
            PrintUsage(argv[0]);
            return 2;
        }
    }

    const std::vector<TestCase>& cases = Registry::Instance().Cases();

    if (list) {
        for (const TestCase& tc : cases)
            std::printf("%s\n", FullName(tc).c_str());
        if (cases.empty()) {
            std::printf("FATAL 注册表为空：框架未链接任何 XN_TEST（空跑即绿）\n");
            return 3;
        }
        std::printf("# listed=%zu\n", cases.size());
        return 0;
    }

    std::printf("[==========] XN test run: suites/cases/asserts 汇总见末尾\n");
    std::printf("[----------] 清单交叉校验（缺登记/缺声明均判红）\n");

    if (cases.empty()) {
        std::printf("FATAL 注册表为空：没有任何 XN_TEST 被登记\n");
        return 3;
    }
    const int bad = CrossCheck(declared, nDeclared);
    if (bad > 0) {
        std::printf("FATAL 清单与注册表不一致 %d 处：请同步 TestMain.cpp 的声明清单与 CMake 登记\n",
                    bad);
        return 4;
    }

    RunStats stats;
    std::set<std::string> suiteSeen;
    const auto t0 = std::chrono::steady_clock::now();
    for (const TestCase& tc : cases) {
        if (filter != nullptr && FullName(tc).find(filter) == std::string::npos)
            continue;
        suiteSeen.insert(tc.suite);
        const State st = RunOne(tc, stats);
        if (st == State::kFail || st == State::kXPass)
            stats.gateRed += 1;
    }
    const auto t1 = std::chrono::steady_clock::now();
    stats.totalMs = std::chrono::duration<double, std::milli>(t1 - t0).count();

    std::printf("suites=%zu cases=%lld asserts=%lld failed=%lld\n", suiteSeen.size(),
                stats.cases, stats.asserts, stats.failed);
    std::printf("gate-failed=%lld xfailed=%lld xpassed=%lld skipped=%lld notes=%lld total=%.1fms\n",
                stats.gateRed, stats.xfailed, stats.xpassed, stats.skipped, stats.notes,
                stats.totalMs);
    /* 14 篇 §4：口径必须写在数字旁边，否则后续读者无从判断数字是否与实测一致。 */
    std::printf("caliber: suites=本次执行的用例所涉的**不同套件名**个数；"
                "cases=实际执行的 XN_TEST 注册数（本框架**无参数化子用例**，故不含子用例）；\n");
    std::printf("         asserts=各用例**执行到的**断言调用条数之和（一条调用恰计 1，"
                "含 XFAIL 用例内）；\n");
    std::printf("         failed=其中判定失败的条数（**含 XFAIL 用例内**，不因门禁豁免抹除）；\n");
    std::printf("         gate-failed=使退出码非零的用例数（kFail + kXPass），与 failed 是两套口径。\n");

    if (stats.cases == 0) {
        std::printf("WARN 过滤器 '%s' 匹配 0 条用例（显式过滤下不判红）\n",
                    filter != nullptr ? filter : "(null)");
        return 0;
    }
    return (stats.gateRed == 0) ? 0 : 1;
}

} // namespace xntest