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
 *        · 非 `#` 非空行为数据行，字段以 `|` 分隔，共 9 列：
 *              id | name | metric | target | min_ms | median_ms | max_ms | samples | status
 *          `status` 取 `OK` 或 `MISSING`（`fn == nullptr` 即未实现）。
 *      `MISSING` **不等于通过**：它表示该基准尚无实现，门禁比对应视为"无基线可比"
 *      并如实报告，而不是当作 0 耗时参与比对。
 *
 *      **为什么只有 release 构型的数字有意义**（01 篇 §1.2 / 13 篇 §2）：
 *      G6 是门禁，唯一有效构型是 release。非 release 下框架仍可运行（供自检），
 *      但会在输出首行打出醒目警告，且把 status 列标为 `NON-RELEASE/OK`。
 *------------------------------------------------------------------------------
 *  依赖:   <cstddef>（仅标准库；基准框架零第三方依赖）
 *  导出:   xnb::Suite / xnb::Options / xnb::CpuInfo / xnb::Cpu / xnb::RunBench
 *  不变量: ① 每个实现套件至少采样 1 次（samples <= 0 时取 1）；
 *          ② 输出恒含 build_type / compiler / cpu_model / cpu_cores 四项元数据
 *  线程:   单线程（并发度由套件自行控制；P6 要求并行结果与串行逐位一致）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（骨架期：框架可编译可运行；26 个基准套件待实现）
 *============================================================================*/
#ifndef XN_BENCH_BENCH_H
#define XN_BENCH_BENCH_H

#include <cstddef>

namespace xnb {

/// 套件执行入口（`ctx` 由调用方决定传什么；骨架期恒传 nullptr）。
using BenchFn = void (*)(void* ctx);

/// 基准套件描述符。
/// @note `id` 取《13_性能基准与验收.md》§2 的编号（P/T/K/N 四族，共 26 项），
///       与基线文件 `docs/BENCH/current-bench.txt` 的首列同源。
struct Suite
{
    const char* id;      ///< 基准编号（如 "T-01"）
    const char* name;    ///< 场景名（如 "等高铣粗加工"）
    const char* metric;  ///< 指标列名（如 "ms"）
    const char* target;  ///< 目标量级（如 "< 8 s"）
    BenchFn    fn;       ///< 测量函数；**nullptr 表示未实现**（输出 status=MISSING）
};

/// 运行参数。
struct Options
{
    int         samples  = 5;     ///< 采样次数（报 min）
    int         warmup   = 1;     ///< 预热次数（耗时丢弃）
    const char* filter   = nullptr; ///< 只跑 id 含该子串的套件
    bool        listOnly = false;///< 只列清单，不测量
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
/// @return 0 = 正常完成（含"全部套件 MISSING"）；非 0 = 参数错误
int RunBench(const Suite* suites, std::size_t n, const Options& opt);

} // namespace xnb

#endif /* XN_BENCH_BENCH_H */