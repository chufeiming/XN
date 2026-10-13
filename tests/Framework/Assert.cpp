/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Assert.cpp
 *  模块:   tests（16 篇 §3 测试基础设施）/ Framework（自研断言框架）
 *  职责:   断言台账、失败诊断格式化与 REQUIRE 中止信号的实现
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **失败诊断的格式在此收口一处**。四条 `Fail*` 是仅有的失败打印入口，
 *      每条都必须同时给出：用例全名、`文件:行号`、表达式文本、期望值、实测值。
 *      分散在宏里拼字符串会产生"某条断言忘了打行号"的漂移，而这类漂移在 CI 日志里
 *      表现为"知道红了但定位不到"，正是 XK `Case.h` 记录的那类排查成本。
 *
 *      **不调用任何已声明未实现的引擎函数**（如 `XnStatus_Text`）：骨架期链接
 *      不到实现，调用它会让整个测试可执行无法生成。状态码只按数值与十六进制打印。
 *
 *      **失败不中止进程**（对齐 `Diag.h` 的断言纪律 ② 的精神）：内核无权替宿主
 *      决定退出，测试框架同理——一次运行要把**全部**缺陷摆出来，而不是第一条就停。
 *      中止当前用例的语义只由 `XN_REQUIRE_*` 通过 `RequireAbort` 提供。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、<cstdarg>、<cstdio>
 *  导出:   见 Framework/Assert.h 声明
 *  不变量: 每条失败诊断恒含 位置 + 期望 + 实测 + 表达式 四项；打印过程不失败
 *  线程:   单线程（测试工具；内核线程纪律不适用）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（骨架期）
 *============================================================================*/
#include "Framework/Assert.h"

#include <cstdarg>
#include <cstdio>

namespace xntest {
namespace {

/// 全框架唯一的用例上下文（文件作用域静态可变状态：测试层豁免，见文件头）。
/// @note 单线程下无竞态；即便将来引入多线程 Runner，也须换成每线程一份——
///       当前不引入该复杂度，避免为一个不存在的需求付同步成本。
CaseContext g_ctx;

/// 失败诊断的公共抬头（用例全名 + 位置）。
void PrintHeader(const char* expr, const char* file, int line)
{
    std::printf("FAIL XnTest.%s.%s\n", g_ctx.suite, g_ctx.name);
    std::printf("  at   : %s:%d\n", file, line);
    std::printf("  expr : %s\n", expr);
}

/// 打印一条期望/实测行。
void PrintPair(const char* tag, const char* text, const char* value)
{
    std::printf("  %-5s: %-28s = %s\n", tag, text, value);
}

} // namespace

CaseContext& Ctx()
{
    return g_ctx;
}

void BeginCase(const char* suite, const char* name)
{
    g_ctx = CaseContext{};
    g_ctx.suite = suite;
    g_ctx.name  = name;
}

void MarkSkip(const char* reason)
{
    g_ctx.skipped    = true;
    g_ctx.skipReason = reason;
}

void MarkExpectFail(const char* reason)
{
    g_ctx.expectFail = true;
    g_ctx.xfailReason = reason;
}

void RecordPass()
{
    ++g_ctx.tally.asserts;
}

void Note(const char* fmt, ...)
{
    ++g_ctx.tally.notes;
    std::printf("  NOTE [XnTest.%s.%s] ", g_ctx.suite, g_ctx.name);
    va_list args;
    va_start(args, fmt);
    std::vfprintf(stdout, fmt, args);
    va_end(args);
    std::printf("\n");
}

void FailTrue(const char* expr, bool want, const char* file, int line)
{
    ++g_ctx.tally.failed;
    PrintHeader(expr, file, line);
    PrintPair("want", "true", want ? "true" : "false");
    PrintPair("got", expr, want ? "false" : "true");
}

void FailEq(const char* expr, const char* lhsText, long long lhs, const char* rhsText,
            long long rhs, const char* file, int line)
{
    ++g_ctx.tally.failed;
    PrintHeader(expr, file, line);
    char lhsVal[32];
    char rhsVal[32];
    std::snprintf(lhsVal, sizeof lhsVal, "%lld (0x%llX)", lhs,
                  static_cast<unsigned long long>(lhs));
    std::snprintf(rhsVal, sizeof rhsVal, "%lld (0x%llX)", rhs,
                  static_cast<unsigned long long>(rhs));
    PrintPair("lhs", lhsText, lhsVal);
    PrintPair("rhs", rhsText, rhsVal);
}

void FailNear(const char* expr, const char* gotText, double got, const char* wantText,
              double want, double tol, const char* tolSrc, const char* file, int line)
{
    ++g_ctx.tally.failed;
    PrintHeader(expr, file, line);
    char buf[128];
    std::snprintf(buf, sizeof buf, "%.17g", got);
    PrintPair("got", gotText, buf);
    std::snprintf(buf, sizeof buf, "%.17g", want);
    PrintPair("want", wantText, buf);
    std::snprintf(buf, sizeof buf, "%.17g", tol);
    PrintPair("tol", (tolSrc != nullptr) ? tolSrc : "(未注明容差来源)", buf);
    std::printf("  diff : %.17g\n", got - want);
}

void FailStatus(const char* expr, const char* gotText, XnStatus got, XnStatus want,
                const char* file, int line)
{
    ++g_ctx.tally.failed;
    PrintHeader(expr, file, line);
    char buf[64];
    std::snprintf(buf, sizeof buf, "%d (0x%08X)", static_cast<int>(got),
                  static_cast<unsigned int>(got));
    PrintPair("got", gotText, buf);
    std::snprintf(buf, sizeof buf, "%d (0x%08X)", static_cast<int>(want),
                  static_cast<unsigned int>(want));
    PrintPair("want", "expected status", buf);
    std::printf("  seg  : got seg=0x%04X want seg=0x%04X\n",
                static_cast<unsigned>((static_cast<unsigned int>(got) >> 16) & 0xFFFFu),
                static_cast<unsigned>((static_cast<unsigned int>(want) >> 16) & 0xFFFFu));
}

void FailVacuous(const char* kind, const char* exprText, const char* file, int line)
{
    ++g_ctx.tally.failed;
    PrintHeader(kind, file, line);
    std::printf("  why  : 空断言（L008）—— 表达式文本为恒真/恒假或两侧完全相同\n");
    PrintPair("expr", "expression text", exprText);
    std::printf("  hint : 请断言真实判据；恒真条件的断言永远通过，等于没有断言\n");
}

} // namespace xntest