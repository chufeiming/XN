/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   BenchMain.cpp
 *  模块:   bench（G6 性能门禁）/ entry（基准入口与套件登记表）
 *  职责:   main + 26 个黄金基准套件的登记（骨架期全部 fn == nullptr）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是 13 篇 §2 黄金基准集的登记账**。26 个套件（P-01…P-05 /
 *      T-01…T-10 / K-01…K-06 / N-01…N-05）在骨架期**全部 `fn == nullptr`**，
 *      输出为 `status=MISSING`。
 *
 *      **为什么先登记空套件而不是留空表**：门禁的价值在于"缺了什么"必须可见。
 *      空表会让 G6 无声地什么都不比；而 26 行 `MISSING` 会让报告读者一眼看到
 *      "这 26 项基准一个都没实现"，这正是骨架期的真实状态。`tools/benchgate.py`
 *      必须把 `MISSING` 视为**无基线可比并如实上报**，不得当作 0 耗时参与 15%
 *      判定——否则未实现的基准会假绿。
 *
 *      **编号与目标量级逐字取自 13 篇 §2 的四张表**（场景名做了长度压缩以便
 *      文本可 diff，但编号、指标列名与目标量级未改）。改动其中任何一项都须与
 *      `docs/BENCH/current-bench.txt` 基线同步（13 篇 §6：基线走 snapshot-accept 评审）。
 *
 *      **微基准锚点（13 篇 §3）不在本表**：它们是库内 `PERF:` 标注点的阈值，随
 *      实现落地逐条加入，不属于"黄金基准集"这一 G6 输入集。
 *------------------------------------------------------------------------------
 *  依赖:   Bench/Bench.h
 *  导出:   main
 *  不变量: 套件 id 全局唯一（登记期由人工保证；框架不校验，重复 id 会让基线列错位）
 *  线程:   单线程（各套件内部并行度由套件自行固定，P6）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（骨架期：登记 26 个基准套件，实现 0 个）
 *============================================================================*/
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "Bench.h"

namespace {

/// 26 个黄金基准套件（13 篇 §2）。`fn == nullptr` ⇒ 输出 MISSING（未实现）。
const xnb::Suite kSuites[] = {
    /* ── 几何准备与残料（P-01…P-05）───────────────────────────────────────── */
    {"P-01", "100万面模型去特征(剔R<2mm圆角)", "ms", "< 20 s",   nullptr},
    {"P-02", "100万面模型缝合并简化至5万面",   "ms", "< 30 s",   nullptr},
    {"P-03", "加工面识别(法向聚类+连通性)",    "ms", "< 10 s",   nullptr},
    {"P-04", "毛坯-零件布尔(10万面)",          "ms", "< 5 s",    nullptr},
    {"P-05", "残料模型初始化(体素0.2mm)",      "ms", "< 15 s",   nullptr},
    /* ── 刀路生成（T-01…T-10）——核心竞争力基准 ───────────────────────────── */
    {"T-01", "等高铣粗加工(10万面腔体D20)",    "ms", "< 8 s",    nullptr},
    {"T-02", "区域清除Steeple-Despill",        "ms", "< 10 s",   nullptr},
    {"T-03", "Voronoi区域清除",                "ms", "< 15 s",   nullptr},
    {"T-04", "流线精加工(D6公差0.01mm)",       "ms", "< 12 s",   nullptr},
    {"T-05", "摆线加工(D10 Rc=D/3 步距0.5mm)",  "ms", "< 15 s",   nullptr},
    {"T-06", "清根(D20->D6接力三级)",          "ms", "< 20 s",   nullptr},
    {"T-07", "侧铣(叶片型腔 3D HSM)",          "ms", "< 20 s",   nullptr},
    {"T-08", "五轴综合(整体叶盘D10 0.005mm)",   "ms", "< 45 s",   nullptr},
    {"T-09", "钻孔阵列(10000孔 G83)",          "ms", "< 3 s",    nullptr},
    {"T-10", "参数扫描(100组xT-01)",           "ms", "< 8 s",    nullptr},
    /* ── 运动学与仿真（K-01…K-06）─────────────────────────────────────────── */
    {"K-01", "批量IK(100万Move T-H五轴)",      "ms", "< 3 s",    nullptr},
    {"K-02", "IK近邻增量求解",                 "ms", "< 0.5 s",  nullptr},
    {"K-03", "Gouge检测(100万Move 网格法)",    "ms", "< 25 s",   nullptr},
    {"K-04", "完整材料去除仿真",               "ms", "< 60 s",   nullptr},
    {"K-05", "碰撞检测(含刀柄+主轴头)",        "ms", "< 30 s",   nullptr},
    {"K-06", "仿真正交性(8线程 vs 1线程)",     "bits", "0",      nullptr},
    /* ── 后处理与 IO（N-01…N-05）──────────────────────────────────────────── */
    {"N-01", "100万Move->FANUC NC",            "ms", "< 4 s",    nullptr},
    {"N-02", "模态压缩前后语义等价性",         "check", "PASS",  nullptr},
    {"N-03", "同刀路->6种方言",                "ms", "< 12 s",   nullptr},
    {"N-04", "刀路存档往返(100万Move)",        "ms", "< 5 s",    nullptr},
    {"N-05", "工程文件读写(100工序+100面)",     "ms", "< 3 s",    nullptr},
};

/// 解析命令行（支持 `--samples N` / `--warmup N` / `--filter <子串>` / `--list`）。
xnb::Options ParseArgs(int argc, char** argv)
{
    xnb::Options opt;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--samples") == 0 && i + 1 < argc)
            opt.samples = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "--warmup") == 0 && i + 1 < argc)
            opt.warmup = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "--filter") == 0 && i + 1 < argc)
            opt.filter = argv[++i];
        else if (std::strcmp(argv[i], "--list") == 0)
            opt.listOnly = true;
        else {
            std::printf("usage: %s [--samples N] [--warmup N] [--filter <子串>] [--list]\n",
                        argv[0]);
            std::exit(2);
        }
    }
    return opt;
}

} // namespace

int main(int argc, char** argv)
{
    const xnb::Options opt = ParseArgs(argc, argv);
    return xnb::RunBench(kSuites, sizeof(kSuites) / sizeof(kSuites[0]), opt);
}