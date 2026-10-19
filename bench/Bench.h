/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Bench.h
 *  模块:   bench（G6 性能门禁）/ harness（基准框架）
 *  职责:   套件登记、多次采样取 min、CPU 资产记录与可被 benchgate 解析的输出
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **取 min 而非均值**（13 篇 §1 纪律 3）：均值会被调度抖动污染，而噪声在
 *      跨版本对比时会制造**假回归**——让人去查一个并不存在的性能问题。
 *      因此框架对每个套件跑 `samples` 次并报 min / median / max，其中
 *      **min 是门禁比对用的数**，median/max 只作噪声幅度诊断。
 *
 *      **必须记录 CPU 型号与核数**（13 篇 §6）：跨机器比对视为无效。框架把
 *      硬件资产写进输出的 `#` 元数据块，使 `tools/benchgate.py` 能在 CPU
 *      不同机时**拒绝对比**而不是给出一个没有意义的 15% 判定。取不到 CPU 型号
 *      时输出显式警告——"未知机器"的基线不可用于门禁，这一点必须可见。
 *
 *      **输出格式（benchgate 的解析契约）**：
 *        · `#` 开头为元数据行（键 : 值），人可读、工具可读；
 *        · 非 `#` 非空行为数据行，字段以 `|` 分隔，共 **12 列**：
 *              id | name | metric | target
 *              | wall_min_ms | wall_median_ms | wall_max_ms
 *              | cpu_min_ms  | cpu_median_ms  | cpu_max_ms
 *              | samples | status
 *          `status` 取 `OK` / `XK_PENDING` / `NOT_IMPL` / `PARTIAL` / `FAIL`。
 *          **wall 与 CPU 两组统计量的采样数相同**（同一批样本，逐次同时采）。
 *      **`MISSING` 不再是合法状态**：它表示"套件根本没实现"，而本框架的每一个
 *      套件都真实调用引擎公共 API；跑不出来的套件**如实报自己的失败原因**
 *      （`XK_PENDING` 等），不静默当作"没实现"——那会让门禁对未测到的路径假绿。
 *      旧版 9 列报告（只有 wall）仍被门禁解析器**兼容接受**（走 wall 单判据，
 *      更严 ⇒ 不会假绿）。
 *
 *      **为什么只有 release 构型的数字有意义**（01 篇 §1.2 / 13 篇 §2）：
 *      G6 是门禁，唯一有效构型是 release。非 release 下框架仍可运行（供自检），
 *      但会在输出首行打出醒目警告。
 *
 *      **rev2（2026-10-20，W35 组）**：套件入口由 `void (*)(void*)` 改为
 *      `int (*)(void*)`（返回 `BenchStatus`），使"执行失败"成为**可报告的事实**
 *      而不是被吞掉的沉默；新增 `BenchCtx`（携带规模档位与自述）、`Options.sizeTier`
 *      （`--size small|medium|large`）与 `Options.strict`。
 *
 *      **rev3（2026-10-20，W44 组 · 负责人裁决 D-68）——CPU 时间主判据**：
 *      报告**同时记录 wall time 与 CPU time**（`CLOCK_PROCESS_CPUTIME_ID`）。
 *      理由：wall time 会被**调度争抢**抬高（别的进程占着 CPU 时本进程被换出，
 *      墙钟照走而 CPU 钟不走）⇒ 机器变忙会伪装成"代码变慢"；CPU 时间对争抢免疫。
 *      门禁以 **CPU 时间为主判据、wall 时间为第二判据，两者都回退才判红**。
 *      数据行由 9 列扩为 **12 列**（见下"输出格式"）。
 *------------------------------------------------------------------------------
 *  依赖:   <cstddef>（仅标准库；基准框架零第三方依赖）
 *  导出:   xnb::BenchStatus / xnb::BenchCtx / xnb::Suite / xnb::Options /
 *          xnb::CpuInfo / xnb::Cpu / xnb::RunBench
 *  不变量: ① 每个实现套件至少采样 1 次（samples <= 0 时取 1）；
 *          ② 输出恒含 build_type / compiler / cpu_model / cpu_cores 四项元数据
 *  线程:   单线程（并发度由套件自行控制；P6 要求并行结果与串行逐位一致）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W35：套件入口改为返回状态码；新增规模档位与自述通道
 *      2026-10-13  rev1  初版（骨架期：框架可编译可运行；26 个基准套件待实现）
 *============================================================================*/
#ifndef XN_BENCH_BENCH_H
#define XN_BENCH_BENCH_H

#include <cstddef>
#include <string>

namespace xnb {

/// **采样下限**（负责人裁决 D-68）：基线与判定**各自至少 11 次取 min**。
/// @note 低于此数的运行**不作判定**——`tools/benchgate.py` 报"采样不足，不判定"
///       并返回专用退出码（3），**既不判绿也不判红**。理由：min 本身是极值统计量，
///       样本太少时它随机器状态漂移（实测 5 样本时同一用例 min 波动 15%~35%），
///       拿它当基线等于拿噪声当事实。
constexpr int kMinSamples = 11;

/// 套件自报状态（`BenchFn` 的返回值；0 = 成功）。
/// @note **除 `XNB_OK` 外一律不进基线**：`tools/benchgate.py --write-baseline`
///       只收录 `status == OK` 的用例，故"未测到的路径"永远不会变成一条
///       "看起来有基线"的记录。
enum BenchStatus
{
    XNB_OK      = 0,  ///< 测量成功（数据可用于门禁比对）
    XNB_FAIL    = 1,  ///< 失败：套件执行出现非预期错误（**须查**）
    XNB_XK      = 2,  ///< 规范路径依赖 XK 几何（当前构建 `-DXN_WITH_XK=OFF`）
    XNB_NOTIMPL = 3,  ///< 规范路径在引擎中尚未实现
    XNB_PARTIAL = 4   ///< 只测到部分路径（覆盖面不全，**不进基线**）
};

/// 套件执行上下文（框架在每次采样前填好 `sizeTier`，套件自行取用）。
struct BenchCtx
{
    int  sizeTier;   ///< 规模档位：0 = small / 1 = medium（默认）/ 2 = large
    void* user;      ///< 套件私有数据（框架不解释）
    char note[320];  ///< 套件自述（实测范围与规模；打印为 `# suite_note : ...`）
    int  noteLen;    ///< `note` 的有效长度

    /// 构造（清零自述缓冲）。
    BenchCtx() : sizeTier(1), user(nullptr), noteLen(0)
    {
        note[0] = '\0';
    }

    /// 追加一条自述（截断保护；不抛异常——工程禁异常）。
    /// @param text 待追加文本（可空）。
    void Note(const std::string& text);
};

/// 套件执行入口（返回 `BenchStatus`；`XNB_OK` = 测量成功）。
using BenchFn = int (*)(void* ctx);

/// 基准套件描述符。
/// @note `id` 取《13_性能基准与验收.md》§2 的编号（P/T/K/N 四族，共 26 项），
///       与基线文件 `docs/BENCH/` 的基线 JSON 首列同源。
struct Suite
{
    const char* id;      ///< 基准编号（如 "T-01"）
    const char* name;    ///< 场景名（如 "等高铣粗加工"；**代测路径须在名中标明**）
    const char* metric;  ///< 指标列名（如 "ms"）
    const char* target;  ///< 目标量级（如 "< 8 s"）
    BenchFn    fn;       ///< 测量函数；**nullptr 表示未实现**（输出 status=MISSING）
};

/// 运行参数。
struct Options
{
    int         samples  = 5;      ///< 采样次数（报 min）
    int         warmup   = 1;      ///< 预热次数（耗时丢弃）
    const char* filter   = nullptr;///< 只跑 id 或 name 含该子串的套件
    bool        listOnly = false;  ///< 只列清单，不测量
    int         sizeTier = 1;      ///< 规模档位：0=small / 1=medium / 2=large
    bool        strict   = true;   ///< 非 0 = 有套件未测成功时进程返回非 0（默认开）
    void*       user     = nullptr;///< 传给套件的共享数据（框架原样放进 `BenchCtx::user`）
};

/// 机器资产（13 篇 §6：跨机器比对视为无效）。
struct CpuInfo
{
    const char* model;  ///< CPU 型号；取不到时为 "unknown"（**门禁须视为不可比对**）
    int         cores;  ///< 逻辑核数；取不到时为 0
};

/// 取机器资产（结果缓存，首次调用后不再读环境）。
const CpuInfo& Cpu();

/// 运行全部套件并输出报告。
/// @param suites 套件表
/// @param n      表长
/// @param opt    运行参数
/// @return 0 = 正常完成；非 0 = 参数错误，或有套件未测成功（`opt.strict`）
int RunBench(const Suite* suites, std::size_t n, const Options& opt);

} // namespace xnb

#endif /* XN_BENCH_BENCH_H */
