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
 *
 *      **rev2（2026-10-20，W35 组）——失败必须可见**：
 *      套件入口改为返回 `BenchStatus`。非 `XNB_OK` 的套件**照常出现在报告里**，
 *      `status` 列写明原因（`XK_PENDING` / `NOT_IMPL` / `PARTIAL` / `FAIL`），
 *      计时列写 `-`（PARTIAL 例外：它测到了一部分，数字照报，但**不进基线**）。
 *      **绝不**把没测到的套件写成 `MISSING` 或 `OK`——那会让 G6 对一条根本没有
 *      数据的路径判绿。进程返回码在有套件未测成功时为非 0（`--no-strict` 可关），
 *      因为"跑过了"与"测到了"是两件事，门禁只认后者。
 *      **rev3（2026-10-20，W44 组 · D-68）——CPU 时间主判据**：
 *      每次采样**同时**取 wall time（`steady_clock`）与 **CPU 时间**
 *      （`CLOCK_PROCESS_CPUTIME_ID`；Windows 走 `GetProcessTimes`）。
 *      两者**用同一批样本**（同一次调用前后各取一次），故采样数必然一致。
 *      CPU 时间对**调度争抢免疫**：进程被换出时墙钟照走而 CPU 钟不走 ⇒
 *      "机器变忙"不会伪装成"代码变慢"。门禁据此以 CPU 为主判据。
 *      另加**负载可用性提示**（`/proc/loadavg` 的 1 分钟负载 + 核数），
 *      让人能判断本次数字可不可信（G6 只在专用 CI 机器上作门禁）。
 *------------------------------------------------------------------------------
 *  依赖:   Bench/Bench.h、<algorithm>、<chrono>、<cstdio>、<cstdlib>、<cstring>、
 *          <fstream>（Linux 读 /proc/cpuinfo 与 /proc/loadavg）、<string>、<vector>
 *  导出:   xnb::Cpu、xnb::RunBench、xnb::BenchCtx::Note
 *  不变量: 见 Bench.h 的"不变量"字段
 *  线程:   单线程（基准按 P6 纪律固定线程数与分块执行）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-24  rev5  **D-272 ⑤ 残洞修复**（负责人裁定 · G-03 追加轮）：`Note()`
 *                    的 UTF-8 边界回退里**首字节的下标取错了**（`note[start]` 实为
 *                    **续接字节** ⇒ `need` **恒为 1** ⇒ 「末字符不完整 ⇒ 砍掉」那条
 *                    判据**从不触发** ⇒ 半个多字节字符留在报告里 ⇒ 报告成非法
 *                    UTF-8 ⇒ `benchgate.py` 解码失败 ⇒ **G6 门禁跑不起来**）
 *                    ⇒ ⇒ 改取 `note[start - 1]`、可用长度改取 `end - start + 1`，
 *                    并**显式处理 `start == 0`**（首字节不在缓冲里 ⇒ 字符长度无从
 *                    判断 ⇒ 保守不截断、且**不越界读** `note[-1]`）。
 *      2026-10-24  rev4  `Note()` 恒吞最后一个 ASCII 字符（量具自述失真）——★ **本表
 *                    此前漏记该修订**（提交 `87b6f3a`）⇒ 一并补记事实。
 *      2026-10-20  rev3  W44：CPU 时间采样（D-68）+ 负载可用性提示 + 采样下限提示
 *      2026-10-20  rev2  W35：套件状态上报、规模档位、失败可见化
 *      2026-10-13  rev1  初版（骨架期）
 *============================================================================*/
#if defined(__linux__) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L      /* `clock_gettime` 在严格 ISO 模式下需显式要 */
#endif

#include "Bench.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#else
#include <time.h>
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

void BenchCtx::Note(const std::string& text)
{
    if (text.empty()) {
        return;
    }
    const std::size_t cap = sizeof(note) - 1;
    std::size_t len = static_cast<std::size_t>(noteLen);
    if (len > cap) {
        len = cap;
    }
    for (std::size_t i = 0; i < text.size() && len < cap; ++i) {
        note[len++] = text[i];
    }
    /* **不得把 UTF-8 多字节字符拦腰截断**：半个汉字会让整份报告变成非法
     * UTF-8，`benchgate.py` 读它时直接解码失败（门禁因此跑不起来）。
     * 截断后回退到**最后一个完整字符**的边界。 */
    std::size_t end = len;
    std::size_t start = end;
    while (start > 0 && (static_cast<unsigned char>(note[start - 1]) & 0xC0u) == 0x80u) {
        --start;                                   // 跳过续接字节 ⇒ start = 末字符起点
    }
    if (start == end) {
        /* **rev4（D-272 缺陷修复）**：末字节**不是**续接字节 ⇒ 它要么是
         * **ASCII**（**单字节即完整** ⇒ **不得砍**），要么是**多字节字符的首
         * 字节**（手里只有 1 字节 ⇒ **确实被截断** ⇒ 砍掉）。
         * ★ 旧写法在这里**无条件** `end - 1` ⇒ **凡是 Note 以 ASCII 结尾就
         *   恒吞掉最后一个字符**（实测：`XN_NOT_IMPLEMENTED` 显示成
         *   `XN_NOT_IMPLEMENTE`，少一个 `D`）⇒ 量具自述失真。 */
        if (end > 0 && static_cast<unsigned char>(note[end - 1]) >= 0x80u) {
            end -= 1;              // 多字节首字节且只有 1 字节 ⇒ 截断 ⇒ 砍掉
        }
    } else if (start > 0) {
        /* **rev5（D-272 ⑤ 残洞修复 · 负责人裁定）——首字节的下标此前取错了**：
         *
         * ★ **回退循环退出后的下标语义**（这是本条修复的全部依据）：
         *   循环体每次判的是 `note[start - 1]` ⇒ ⇒ 退出时
         *     · **`note[start - 1]` 才是末字符的**首字节**（lead）；
         *     · **`note[start .. end-1]` 全是**续接字节（0x80–0xBF）；
         *     · ⇒ 该字符在本缓冲里**实际占用** `end - (start - 1)` 个字节。
         *   ⇒ ⇒ 旧写法取 `note[start]`（**续接字节**）当首字节 ⇒
         *     `(0xB5 & 0xE0)=0xA0`／`(0xB5 & 0xF0)=0xB0`／`(0xB5 & 0xF8)=0xB0`
         *     ⇒ **`need` 恒为 1** ⇒ ⇒ `need > (end - start)` **恒为假**
         *     ⇒ ⇒ 「末字符不完整 ⇒ 砍掉」这条判据**从不触发**（**死代码**）
         *     ⇒ ⇒ **半个多字节字符会留在报告里** ⇒ 报告成非法 UTF-8
         *         ⇒ `benchgate.py` 解码失败 ⇒ **G6 门禁跑不起来**
         *         （实测：3 字节字符被截成 2 字节时，缓冲末尾残留 `E6 B5`）。
         *
         * ⇒ ⇒ **修法**：首字节改取 `note[start - 1]`、可用长度改取
         *   `end - (start - 1)`（＝ `end - start + 1`）⇒ ⇒ `need` 判定**真的能
         *   判出「不完整」** ⇒ 不完整时**整个末字符砍掉**（`end = start - 1`）。
         *   ★ **行为变更仅限「末字符确实不完整」这一支**：ASCII 结尾、单字节首
         *     字节、完整多字节字符三条路径的取值**逐字不变**。 */
        const unsigned char lead = static_cast<unsigned char>(note[start - 1]);
        std::size_t need = 1;
        if ((lead & 0xE0u) == 0xC0u) {
            need = 2;
        } else if ((lead & 0xF0u) == 0xE0u) {
            need = 3;
        } else if ((lead & 0xF8u) == 0xF0u) {
            need = 4;
        }
        const std::size_t have = end - start + 1;   // 末字符在本缓冲里实际占用的字节数
        if (need > have) {
            end = start - 1;                         // 末字符不完整 ⇒ 整个砍掉
        }
    }
    /* ★ **`start == 0`**（缓冲里**没有任何首字节** ⇒ 末字符长度**无法确定**）：
     *   循环能走到 `start == 0`，说明 `note[0 .. end-1]` **全是续接字节**
     *   ⇒ ⇒ 这个末字符的**首字节根本不在缓冲里** ⇒ 它该占几字节**无从判断**
     *   ⇒ ⇒ **保守处理：不猜测、不截断**（一个字都不改 ⇒ 与 rev4 的该分支
     *   行为**逐字一致** ⇒ 零行为变更）——这些续接字节是**调用侧**写入的非法
     *   数据（`Note()` 的契约是 ASCII/UTF-8 文本）⇒ ⇒ 本函数**不制造**非法
     *   UTF-8（它连一个字节都不动）⇒ 非法字节的来源在调用侧，不在截断逻辑。
     *   ★ **关键**：此处**绝不可**读 `note[start - 1]`（`start == 0` 时那是
     *     `note[-1]` ⇒ **越界读**）⇒ ⇒ 故本分支**单独显式处理**、不落进上面
     *     那个 `else if`（`start > 0` 的守卫）。 */

    note[end] = '\0';
    noteLen = static_cast<int>(end);
}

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

/// 清空套件自述（**每次调用前**都要清：套件每次调用都追加自述，
/// 不清就会把 6 次调用的自述叠在一起，报告既难读又可能被截成非法 UTF-8）。
void ResetNote(BenchCtx& ctx)
{
    ctx.noteLen = 0;
    ctx.note[0] = '\0';
}

/// 单次采样的结果：wall time 与 CPU 时间（毫秒）。
struct Sample
{
    double wall;  ///< 墙钟耗时（ms）——会被调度争抢抬高
    double cpu;   ///< 进程 CPU 耗时（ms）——对调度争抢免疫
};

/// 取进程 CPU 时间（毫秒）。
/// @note POSIX 走 `CLOCK_PROCESS_CPUTIME_ID`（纳秒分辨率，**含全部线程**）；
///       Windows 走 `GetProcessTimes`（100 ns 分辨率）。取不到时返回 -1，
///       由调用方如实标注"CPU 时间不可用"（**不**用 0 冒充）。
double ProcessCpuTimeMs()
{
#if defined(_WIN32)
    FILETIME creation;
    FILETIME exitTime;
    FILETIME kernel;
    FILETIME user;
    if (GetProcessTimes(GetCurrentProcess(), &creation, &exitTime, &kernel, &user) == 0) {
        return -1.0;
    }
    const ULARGE_INTEGER k = {{kernel.dwLowDateTime, kernel.dwHighDateTime}};
    const ULARGE_INTEGER u = {{user.dwLowDateTime, user.dwHighDateTime}};
    const ULARGE_INTEGER total = k + u;
    return static_cast<double>(total.QuadPart) / 10000.0;   /* 100 ns → ms */
#else
    struct timespec ts;
    if (clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts) != 0) {
        return -1.0;
    }
    return static_cast<double>(ts.tv_sec) * 1000.0
         + static_cast<double>(ts.tv_nsec) / 1000000.0;
#endif
}

/// 单次套件计时（wall + CPU，毫秒）；`*rcOut` 回报套件自报状态。
Sample TimeOnce(BenchFn fn, BenchCtx* ctx, int* rcOut)
{
    const double cpu0 = ProcessCpuTimeMs();
    const auto t0 = std::chrono::steady_clock::now();
    const int rc = fn(ctx);
    const auto t1 = std::chrono::steady_clock::now();
    const double cpu1 = ProcessCpuTimeMs();
    *rcOut = rc;
    Sample s;
    s.wall = std::chrono::duration<double, std::milli>(t1 - t0).count();
    s.cpu = (cpu0 >= 0.0 && cpu1 >= 0.0) ? (cpu1 - cpu0) : -1.0;
    return s;
}

/// 取机器的 1 分钟负载（读 `/proc/loadavg`；取不到返回 -1）。
double LoadAverage1()
{
#if defined(__linux__)
    std::ifstream in("/proc/loadavg");
    double load = -1.0;
    if (in >> load) {
        return load;
    }
    return -1.0;
#else
    return -1.0;
#endif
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

/// 状态码 → 报告里的 status 文本。
const char* StatusText(int rc)
{
    switch (rc) {
    case XNB_OK:      return "OK";
    case XNB_XK:      return "XK_PENDING";
    case XNB_NOTIMPL: return "NOT_IMPL";
    case XNB_PARTIAL: return "PARTIAL";
    default:          return "FAIL";
    }
}

/// 打印元数据块（benchgate 的机器可比性判据来源）。
void PrintMeta(const Options& opt)
{
    const CpuInfo& cpu = Cpu();
    const bool     release = (std::strcmp(XN_BENCH_BUILD_TYPE, "Release") == 0 ||
                          std::strcmp(XN_BENCH_BUILD_TYPE, "release") == 0 ||
                          std::strcmp(XN_BENCH_BUILD_TYPE, "RelWithDebInfo") == 0 ||
                          std::strcmp(XN_BENCH_BUILD_TYPE, "MinSizeRel") == 0);
    const char* tier = (opt.sizeTier == 0) ? "small"
                     : (opt.sizeTier == 2) ? "large" : "medium";
    const double load = LoadAverage1();

    std::printf("# XN bench report v1\n");
    std::printf("# build_type : %s\n", XN_BENCH_BUILD_TYPE);
    std::printf("# build_tag  : %s\n", XN_BENCH_BUILD_TAG);
    std::printf("# compiler   : %s\n", XN_BENCH_COMPILER);
    std::printf("# cpu_model  : %s\n", cpu.model);
    std::printf("# cpu_cores  : %d\n", cpu.cores);
    std::printf("# samples    : %d\n", opt.samples);
    std::printf("# warmup     : %d\n", opt.warmup);
    std::printf("# size       : %s\n", tier);
    std::printf("# aggregate  : min\n");
    std::printf("# cpu_clock  : CLOCK_PROCESS_CPUTIME_ID（进程 CPU 时间；对调度争抢免疫）\n");
    std::printf("# criterion  : cpu_primary（CPU 时间主判据 + wall 时间第二判据，"
                "两者都回退才判红；D-68）\n");
    if (load >= 0.0) {
        std::printf("# load1      : %.2f\n", load);
        if (cpu.cores > 0) {
            std::printf("# load_ratio : %.2f（load1 / 核数；> 1 = 机器上有其它负载，"
                        "wall 数字不可作门禁依据）\n", load / static_cast<double>(cpu.cores));
        }
    } else {
        std::printf("# load1      : unknown（取不到机器负载；wall 数字不可作门禁依据）\n");
    }
    std::printf("# fp_contract: off (由 cmake/XNPlatform.cmake §5 统一施加；否则 FMA 让基线漂移)\n");
    std::printf("# columns    : id|name|metric|target|wall_min_ms|wall_median_ms|wall_max_ms"
                "|cpu_min_ms|cpu_median_ms|cpu_max_ms|samples|status\n");

    if (!release) {
        std::printf("# WARNING    : 非 release 构型——**本次耗时数字无门禁意义**"
                    "（G6 只认 release，01 篇 §1.2）。\n");
    }
    if (opt.samples < kMinSamples) {
        std::printf("# WARNING    : 采样数 %d < G6 判定下限 %d——本次产出**不可用于门禁判定**"
                    "（门禁将报“采样不足，不判定”）。\n", opt.samples, kMinSamples);
    }
    if (load >= 0.0 && cpu.cores > 0 && load > static_cast<double>(cpu.cores)) {
        std::printf("# WARNING    : 机器负载 load1=%.2f 超过 %d 核——**wall 时间被争抢抬高**，"
                    "本次数字只作参考（G6 只在专用 CI 机器上作门禁，D-68）。\n",
                    load, cpu.cores);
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
    if (opt.sizeTier < 0 || opt.sizeTier > 2)
        opt.sizeTier = 1;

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
    std::size_t notMeasured = 0;
    std::size_t failed = 0;
    std::vector<Sample> samples;
    std::vector<double> walls;
    std::vector<double> cpus;
    BenchCtx         ctx;
    ctx.user = opt.user;

    for (std::size_t i = 0; i < n; ++i) {
        const Suite& s = suites[i];
        if (opt.filter != nullptr && std::strstr(s.id, opt.filter) == nullptr &&
            std::strstr(s.name, opt.filter) == nullptr) {
            continue;
        }
        if (s.fn == nullptr) {
            /* 未实现即如实报 MISSING：门禁看到 MISSING 应报"无基线可比"，
             * 而不是当作 0 ms 参与 15% 判定——那会让门禁对未实现的基准假绿。 */
            std::printf("%s|%s|%s|%s|-|-|-|-|-|-|%d|MISSING\n", s.id, s.name, s.metric, s.target,
                        opt.samples);
            ++missing;
            continue;
        }

        ctx.sizeTier = opt.sizeTier;
        ctx.noteLen  = 0;
        ctx.note[0]  = '\0';

        int rc = XNB_OK;
        for (int w = 0; w < opt.warmup; ++w) {
            ResetNote(ctx);
            const int rcWarm = s.fn(&ctx);
            if (rcWarm != XNB_OK && rcWarm != XNB_PARTIAL) {
                rc = rcWarm;
                break;
            }
        }

        samples.clear();
        samples.reserve(static_cast<std::size_t>(opt.samples));
        for (int k = 0; k < opt.samples; ++k) {
            int rcSample = XNB_OK;
            ResetNote(ctx);
            const Sample sm = TimeOnce(s.fn, &ctx, &rcSample);
            if (rcSample == XNB_PARTIAL) {
                /* 部分执行：**计时照收**（它描述已执行的那一段），但状态保持
                 * PARTIAL ⇒ 该用例不进基线（门禁不会拿它判绿）。 */
                samples.push_back(sm);
                rc = XNB_PARTIAL;
                continue;
            }
            if (rcSample != XNB_OK) {
                rc = rcSample;
                break;
            }
            samples.push_back(sm);
        }

        /* wall 与 CPU 两组统计量**用同一批样本**（采样数必然一致，D-68）。 */
        walls.clear();
        cpus.clear();
        for (std::size_t k = 0; k < samples.size(); ++k) {
            walls.push_back(samples[k].wall);
            if (samples[k].cpu >= 0.0) {
                cpus.push_back(samples[k].cpu);
            }
        }
        const bool hasCpu = (cpus.size() == samples.size()) && !cpus.empty();
        std::vector<double> wSorted = walls;
        std::sort(wSorted.begin(), wSorted.end());
        std::vector<double> cSorted = cpus;
        std::sort(cSorted.begin(), cSorted.end());

        if (rc != XNB_OK) {
            /* **失败可见**：状态列写明原因，计时列写 `-`（PARTIAL 例外）。 */
            const bool partial = (rc == XNB_PARTIAL) && !samples.empty();
            if (partial) {
                std::printf("%s|%s|%s|%s|%.3f|%.3f|%.3f|%.3f|%.3f|%.3f|%d|%s\n", s.id, s.name,
                            s.metric, s.target, wSorted.front(), Median(wSorted), wSorted.back(),
                            (hasCpu ? cSorted.front() : -1.0),
                            (hasCpu ? Median(cSorted) : -1.0),
                            (hasCpu ? cSorted.back() : -1.0),
                            opt.samples, StatusText(rc));
            } else {
                std::printf("%s|%s|%s|%s|-|-|-|-|-|-|%d|%s\n", s.id, s.name, s.metric, s.target,
                            opt.samples, StatusText(rc));
            }
            std::printf("# suite_note : %s %s\n", s.id, ctx.note);
            if (rc == XNB_FAIL) {
                ++failed;
            } else {
                ++notMeasured;
            }
            continue;
        }

        std::printf("%s|%s|%s|%s|%.3f|%.3f|%.3f|%.3f|%.3f|%.3f|%d|OK\n", s.id, s.name, s.metric,
                    s.target, wSorted.front(), Median(wSorted), wSorted.back(),
                    (hasCpu ? cSorted.front() : -1.0),
                    (hasCpu ? Median(cSorted) : -1.0),
                    (hasCpu ? cSorted.back() : -1.0),
                    opt.samples);
        if (ctx.noteLen > 0) {
            std::printf("# suite_note : %s %s\n", s.id, ctx.note);
        }
        ++ran;
    }

    std::printf("# suites=%zu measured=%zu not_measured=%zu failed=%zu missing=%zu\n",
                ran + notMeasured + failed + missing, ran, notMeasured, failed, missing);
    if (notMeasured > 0 || failed > 0) {
        std::printf("# WARNING    : %zu 个套件未测成功（status 非 OK）——"
                    "这些用例**不进基线**，门禁不会把它们当成有基线可比。\n",
                    notMeasured + failed);
    }
    if (ran == 0) {
        std::printf("# WARNING    : 本次运行**没有任何基准被测量**。"
                    "G6 比对无基线可用，须如实报告为 SKIPPED 而非通过。\n");
    }
    if ((failed > 0 || notMeasured > 0) && opt.strict) {
        return 1;
    }
    return 0;
}

} // namespace xnb
