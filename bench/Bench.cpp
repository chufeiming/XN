/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Bench.cpp
 *  模块:   bench（G6 性能门禁）/ harness（基准框架）
 *  职责:   机器资产探测、多次采样计时、报告输出（含取 min 与硬件记录）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **计时用 `steady_clock` 而非 `high_resolution_clock`**：后者在部分平台上
 *      会退化成系统时钟（可被 NTP 调整），一次采样被调时抹掉就会污染 min。
 *
 *      **CPU 型号探测不引第三方库**：优先读显式覆盖变量 `XN_BENCH_CPU_MODEL`
 *      （CI 上最可靠的方式是把机型写进环境），其次读平台自带环境变量
 *      （Windows 的 `PROCESSOR_IDENTIFIER`），Linux 再退到解析 `/proc/cpuinfo`。
 *      都不行时输出 `unknown` **并显式警告**——不知道跑在哪台机器上的性能数字
 *      不该被当成可门禁的基线。
 *
 *      **浮点打印用 `%.3f`**：G6 的判红阈值是 15%，三位小数远细于阈值，且
 *      保证同一台机器上重复运行的文本可逐字节 diff。
 *------------------------------------------------------------------------------
 *  依赖:   Bench/Bench.h、<algorithm>、<chrono>、<cstdio>、<cstdlib>、<cstring>、
 *          <fstream>（Linux 读 /proc/cpuinfo）、<string>、<vector>
 *  导出:   xnb::Cpu、xnb::RunBench
 *  不变量: 见 Bench.h 的"不变量"字段
 *  线程:   单线程（基准按 P6 纪律固定线程数与分块执行）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（骨架期）
 *============================================================================*/
#include "Bench.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#if !defined(_WIN32)
#include <unistd.h>
#endif

#ifndef XN_BENCH_BUILD_TYPE
#define XN_BENCH_BUILD_TYPE "unknown"
#endif
#ifndef XN_BENCH_COMPILER
#define XN_BENCH_COMPILER "unknown"
#endif
#ifndef XN_BENCH_BUILD_TAG
#define XN_BENCH_BUILD_TAG "unknown"
#endif

namespace xnb {
namespace {

/// 读环境变量（不存在或为空则返回 nullptr）。
const char* EnvOrNull(const char* key)
{
    const char* v = std::getenv(key);
    return (v != nullptr && v[0] != '\0') ? v : nullptr;
}

/// Linux：从 /proc/cpuinfo 读第一个 "model name" 的值。
/// @note 只做最小解析（找到该行后跳到 ':' 并去前导空白）。不做通用解析器——
///       基准框架不该成为需要测试的新代码。
const char* CpuModelFromProcCpuinfo()
{
#if defined(__linux__)
    static std::string cached;
    if (!cached.empty())
        return cached.c_str();

    std::ifstream in("/proc/cpuinfo");
    std::string   line;
    while (std::getline(in, line)) {
        if (line.rfind("model name", 0) != 0)
            continue;
        const std::string::size_type colon = line.find(':');
        if (colon == std::string::npos)
            break;
        std::string value = line.substr(colon + 1);
        std::size_t first = value.find_first_not_of(" \t");
        if (first == std::string::npos)
            break;
        cached = value.substr(first);
        return cached.c_str();
    }
    return nullptr;
#else
    return nullptr;
#endif
}

/// 探测逻辑核数（环境变量优先，其次系统调用）。
int DetectCores()
{
    if (const char* v = EnvOrNull("XN_BENCH_CORES"))
        return std::atoi(v);
    if (const char* v = EnvOrNull("NUMBER_OF_PROCESSORS"))
        return std::atoi(v);
#if !defined(_WIN32)
    const long n = ::sysconf(_SC_NPROCESSORS_ONLN);
    if (n > 0)
        return static_cast<int>(n);
#endif
    return 0;
}

/// 探测 CPU 型号（返回静态字符串，生命周期覆盖进程期）。
const char* DetectModel()
{
    if (const char* v = EnvOrNull("XN_BENCH_CPU_MODEL"))
        return v;
    if (const char* v = EnvOrNull("PROCESSOR_IDENTIFIER"))
        return v;
    if (const char* v = CpuModelFromProcCpuinfo())
        return v;
    return "unknown";
}

/// 单次套件计时（毫秒）。
double TimeOnce(BenchFn fn, void* ctx)
{
    const auto t0 = std::chrono::steady_clock::now();
    fn(ctx);
    const auto t1 = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::milli>(t1 - t0).count();
}

/// 中位数（样本数取奇时取正中；偶数取偏左中位）。
double Median(std::vector<double>& sorted)
{
    const std::size_t n = sorted.size();
    if (n == 0)
        return 0.0;
    return sorted[(n - 1) / 2];
}

/// 表中已实现（`fn != nullptr`）的套件数。
std::size_t CountImpl(const Suite* suites, std::size_t n)
{
    std::size_t c = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (suites[i].fn != nullptr)
            ++c;
    }
    return c;
}

/// 打印元数据块（benchgate 的机器可比性判据来源）。
void PrintMeta(const Options& opt)
{
    const CpuInfo& cpu = Cpu();
    const bool     release = (std::strcmp(XN_BENCH_BUILD_TYPE, "Release") == 0 ||
                          std::strcmp(XN_BENCH_BUILD_TYPE, "release") == 0 ||
                          std::strcmp(XN_BENCH_BUILD_TYPE, "RelWithDebInfo") == 0 ||
                          std::strcmp(XN_BENCH_BUILD_TYPE, "MinSizeRel") == 0);

    std::printf("# XN bench report v1\n");
    std::printf("# build_type : %s\n", XN_BENCH_BUILD_TYPE);
    std::printf("# build_tag  : %s\n", XN_BENCH_BUILD_TAG);
    std::printf("# compiler   : %s\n", XN_BENCH_COMPILER);
    std::printf("# cpu_model  : %s\n", cpu.model);
    std::printf("# cpu_cores  : %d\n", cpu.cores);
    std::printf("# samples    : %d\n", opt.samples);
    std::printf("# warmup     : %d\n", opt.warmup);
    std::printf("# aggregate  : min\n");
    std::printf("# fp_contract: off (由 cmake/XNPlatform.cmake §5 统一施加；否则 FMA 让基线漂移)\n");
    std::printf("# columns    : id|name|metric|target|min_ms|median_ms|max_ms|samples|status\n");

    if (!release) {
        std::printf("# WARNING    : 非 release 构型——**本次耗时数字无门禁意义**"
                    "（G6 只认 release，01 篇 §1.2）。\n");
    }
    if (cpu.cores <= 0) {
        std::printf("# WARNING    : 探测不到逻辑核数（cpu_cores=0）——"
                    "P6 要求固定线程数，线程数未知时结果不可复现。\n");
    }
    if (std::strcmp(cpu.model, "unknown") == 0) {
        std::printf("# WARNING    : 探测不到 CPU 型号（cpu_model=unknown）——"
                    "跨机器比对视为无效（13 篇 §6）。请设置 XN_BENCH_CPU_MODEL。\n");
    }
}

} // namespace

const CpuInfo& Cpu()
{
    static CpuInfo info = {DetectModel(), DetectCores()};
    return info;
}

int RunBench(const Suite* suites, std::size_t n, const Options& optIn)
{
    Options opt = optIn;
    if (opt.samples <= 0)
        opt.samples = 1;
    if (opt.warmup < 0)
        opt.warmup = 0;

    if (opt.listOnly) {
        std::printf("# XN bench suites (listed)\n");
        for (std::size_t i = 0; i < n; ++i)
            std::printf("%s|%s|%s|%s|%s\n", suites[i].id, suites[i].name, suites[i].metric,
                        suites[i].target, (suites[i].fn != nullptr) ? "OK" : "MISSING");
        std::printf("# listed=%zu implemented=%zu\n", n, CountImpl(suites, n));
        return 0;
    }

    PrintMeta(opt);

    std::size_t ran = 0;
    std::size_t missing = 0;
    std::vector<double> samples;
    for (std::size_t i = 0; i < n; ++i) {
        const Suite& s = suites[i];
        if (opt.filter != nullptr && std::strstr(s.id, opt.filter) == nullptr &&
            std::strstr(s.name, opt.filter) == nullptr) {
            continue;
        }
        if (s.fn == nullptr) {
            /* 未实现即如实报 MISSING：门禁看到 MISSING 应报"无基线可比"，
             * 而不是当作 0 ms 参与 15% 判定——那会让门禁对未实现的基准假绿。 */
            std::printf("%s|%s|%s|%s|-|-|-|%d|MISSING\n", s.id, s.name, s.metric, s.target,
                        opt.samples);
            ++missing;
            continue;
        }

        for (int w = 0; w < opt.warmup; ++w)
            (void)TimeOnce(s.fn, nullptr);

        samples.clear();
        samples.reserve(static_cast<std::size_t>(opt.samples));
        for (int k = 0; k < opt.samples; ++k)
            samples.push_back(TimeOnce(s.fn, nullptr));

        std::vector<double> sorted = samples;
        std::sort(sorted.begin(), sorted.end());
        const double tMin = sorted.front();
        const double tMed = Median(sorted);
        const double tMax = sorted.back();

        std::printf("%s|%s|%s|%s|%.3f|%.3f|%.3f|%d|OK\n", s.id, s.name, s.metric, s.target, tMin,
                    tMed, tMax, opt.samples);
        ++ran;
    }

    std::printf("# suites=%zu implemented=%zu missing=%zu\n", ran + missing, ran, missing);
    if (ran == 0) {
        std::printf("# WARNING    : 本次运行**没有任何基准被测量**（骨架期正常）。"
                    "G6 比对无基线可用，须如实报告为 SKIPPED 而非通过。\n");
    }
    return 0;
}

} // namespace xnb