#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   benchgate.py
 *  模块:   tools（工程工具） / benchgate（G6 性能门禁）
 *  职责:   release 预设下跑 xn_bench，与**同场重建的基线二进制**比对，回退 >15% 判红
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **判据来源**：README 门禁表"G6 性能"行——"release 预设下 `xn_bench`
 *      比对基线，回退 >15% 判红，多次采样取 min"。判据与阈值由 README 冻结，
 *      本脚本只实现，**不提供阈值开关**（能改阈值就不叫门禁）。
 *
 *      **rev3（W217）——两个结构性缺陷的修法**：
 *
 *      ① **口径错配记账（rc=4「口径不符，拒绝判定」）**：
 *         此前 `--json` 喂一份**只含 1 轮（11 样本）**的报告时，`check_floor()`
 *         却按 `args.repeat=3` 把它记成 **33 次有效样本** ⇒ 拿「单轮 min」去比
 *         「33 样本 min」的基线 ⇒ **幅度被系统性放大**（实测同一棵树：单轮中位
 *         24.967 ms vs 合并 min 20.537 ms ⇒ 高 21.5%）⇒ **假红**。
 *         现在：有效样本数**按被喂产物自带**的元数据记账
 *         （`samples`（每轮） × `rounds`（轮数，缺省 1）），
 *         **绝不用 `args.repeat` 虚报样本数**；产物口径与基线口径不可比时
 *         **拒绝判定**（退出码 4），不照样比出一个数字。
 *
 *      ② **跨机器态比较（同场基线二进制对照，L1 主方案）**：
 *         基线 JSON 是**历史**数字，与今天的机器态（load1、缓存/频率状态）不可比。
 *         实测：把基线自己那个提交（`d32d249`）的引擎在今天同场重建并测量，
 *         **它自己都比历史 JSON 慢 23.2%（N-01）** ⇒ 拿历史 JSON 判今天，
 *         方向可能反（既会假红也会假绿）。
 *         现在：**主判据 = 候选 vs 同场基线**——同一场次内把候选 `xn_bench` 与
 *         **由基线 JSON 的 `commit` 重建**的基线 `xn_bench`
 *         （`git archive` 展开 + cmake 构建，**按 commit 缓存**于
 *         `build/wave/g6cache/<commit>/`）**交错**测量（见 `run_bench_pair`）：
 *         warm-up（丢弃）→ 逐轮 A/B 交错且轮内次序交替 → 两侧各自取 min。
 *         ⇒ 两数同机同时段同构型**且采到同一段负载条件** ⇒ 差值只含代码差。
 *         **历史 JSON 降为次级参考**：只作**漂移告警**（两个数都打印，说明差异
 *         来源），**不得**用历史 JSON 单独判红。
 *
 *      ③ **交错是必需的，不是锦上添花**（W217 实测）：同一二进制在同机连跑
 *         6 次，逐用例 CPU min 的 run-to-run 波动达 **±15%~25%**（他组编译进程
 *         100% CPU 时，本进程缓存行被挤掉 ⇒ 连 CPU 时间也变慢）。若"先跑候选、
 *         再跑基线"，两段窗口采到的是**不同的负载条件** ⇒ 差值里混进序差
 *         ⇒ **假红**（实测：同一二进制当候选 ⇒ 13 个用例全 +15%~+29%）。
 *
 *      **rev4（W268）——口径收口：构建旗一致 ＋ 确定性计数器主判据**：
 *
 *      ④ **两侧构建旗必须逐字相同（前置校验 ⇒ rc=4）**：
 *         此前**门禁重建的基线**（`DEFAULT_BASELINE_CMAKE_ARGS`）**没有 IPO/LTO**，
 *         而 `release` 预设的候选**开 LTO** ⇒ 两侧**不是同一构型** ⇒ 实测 LTO 对
 *         指令数的影响是 **−3.8%（N-02）~ −72.1%（N-04）** ⇒ ⇒ 门禁会把"带 LTO 的
 *         候选"看成"快 4%~72%" ⇒ **可掩盖 N-04 上高达 72% 的真回退**。这正是
 *         "G6 在 HEAD 上红/不红"反复翻转的深层原因：**各波次候选的构建旗不一致**。
 *         现在：① **基线也开 IPO**（`DEFAULT_BASELINE_CMAKE_ARGS` 加
 *         `-DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON`）⇒ 两侧旗标逐字相同；
 *         ② **再加一道前置校验**：比较两侧 `build.ninja` 的 `FLAGS =` 里
 *         **与代码生成相关的旗**（`-O*` / `-flto*` / `-DNDEBUG` / `-ffp-contract` /
 *         `-march` / `-m*`；**不含 `-I` 等机器相关路径**）⇒ **不一致 ⇒ rc=4
 *         拒绝判定**（不许默默判绿）。这道校验是**防止下次再跑偏**的关键。
 *
 *      ⑤ **确定性计数器为主判据（D-222 ③ 的落地）**：
 *         计时幅度只作**区间**（共享机上同一棵树的 min 在不同机器态下可差 20% 以上）
 *         ⇒ ⇒ **主判据改为 `perf stat -e instructions:u,branches:u` 数出的指令数**
 *         （候选 vs **同场**基线；负载无关、可重复；实测同一二进制三轮相对波动
 *         **~1e-6 ~ 1e-5** ⇒ 比 15% 阈值低 4~5 个数量级 ⇒ 可作硬判据）。
 *         计时判据**保留为辅判据**（不被推翻）。
 *         ⚠️ **判据用净值**（= 进程总量 − **夹具固定开销**）：计时判据只计**套件
 *            函数本身**（`bench/Bench.cpp` 的 `TimeOnce`）⇒ 计数器若用进程总量，
 *            两条判据**口径就不一样**；且进程总量会把**夹具（引擎建机/建刀路
 *            路径）的变化记到用例头上**（实测候选 vs 同场基线的夹具开销
 *            11,347,877 vs 6,485,097 条指令＝**＋74.9%** ⇒ K-06 的进程总量差
 *            ＋41.2%，而**用例自身只差 ＋1.84%**）⇒ ⇒ 净值口径**更灵敏**。
 *         ⚠️ **perf 不可用 ⇒ 明确「不可判定」（rc=3）**，**不静默跳过、不假绿**：
 *         计数器是主判据 ⇒ 算不出来就**不许**给出"通过"结论。
 *      **rev5（W278）——「共享路径成本差」判据：把净值口径看不见的那部分成本显性化**：
 *
 *      ⑥ **盲区（rev4 ⑤ 自曝）**：净值口径对「套件变慢」灵敏，对「**夹具自己
 *         变重**」**完全失明**——夹具开销是**两侧各自减掉的常量**，它怎么变都
 *         **不落到任何套件头上** ⇒ ⇒ 若两侧夹具**不对称地变重**，这个差会被净值
 *         整个吃掉 ⇒ ⇒ **必须单独判它**。
 *         ⚠️ **负责人裁决（D-266）**：净值口径的前提**不是**「两侧共享路径同构」，
 *         而是「**每侧各减各的夹具**」⇒ ⇒ **夹具不对称不会使净值判据失效**（净值
 *         对夹具差异是**无偏**的）⇒ ⇒ **不得**再宣称「判据失效」「不得宣称绿 =
 *         无回退」。⇒ 本判据揭示的是一条**有信息量的产品事实**：夹具走的是**产品
 *         代码路径**（引擎建机/建刀路/写入门）⇒ 两侧该路径的成本差 ＝ **共享
 *         路径成本差** ⇒ 它是**真实的产品成本变化**，只是**其中落在夹具侧的那
 *         一部分**不被任何被测套件覆盖 ⇒ ⇒ 不单独记账，它就永远不被任何门禁看见。
 *
 *      ⑦ **判据形态（方向很重要）**：共享路径**也是产品代码** ⇒ 这条差**不是**
 *         量具噪声，而是**产品成本变化** ⇒ ⇒ 判据判的是「**共享路径成本差超出
 *         阈值 ⇒ 有一条未被任何被测套件覆盖的产品成本变化，必须归因并记账**」。
 *         ⇒ 退出码取 **1（判红）**：该差是**仓库侧可复现的确定性事实**
 *         （不是环境抖动、也不是「数据不足」）⇒ 若用 rc=3「不可判定」，CI 容易
 *         当作环境问题放行 ⇒ 漏记重开；⇒ 判红强制「归因该差（写入台账）or 刷新
 *         基线使两侧共享路径同构」。
 *         ⚠️ 判红文案**必须写明**：本条**不是**「产品变慢」的结论，也**不是**
 *         「净值判据失效」的结论——**净值判据仍然成立且有效**。
 *
 *      ⑧ **采集（两侧成对交错、逐轮取 min）**：① **夹具开销** = 「只跑夹具、
 *         不跑套件」那一趟的进程总量（`--filter` 匹配不到任何套件 ⇒ 套件全不跑、
 *         **夹具照跑**）；② **进程启动开销** = `--list` 早退那一趟（`main()` 在
 *         `SetupFixture` **之前**返回 ⇒ 只含进程启动、**不含夹具**）⇒ 两者相减
 *         即**纯夹具开销**（诊断用）；③ **套件开销** = 净值口径的分子（逐用例净
 *         指令数）。⇒ **夹具开销与基线比对**（同场基线二进制；基线 JSON 若记了
 *         `fixture_overhead` 字段则**再交叉核对**一次）。
 *
 *      ⑨ **阈值 0.15 ＝ 与主判据同口径**（`FIXTURE_ASYMMETRY_RATIO`）：共享路径
 *         **也是产品代码**（引擎的建机/写入门路径）⇒ 门禁对「产品代码」的**实质性
 *         门槛**就是 15% ⇒ 对它用**更宽**的门槛＝凭空开出一个比主判据还宽的盲区
 *         ⇒ ⇒ 取**同一个 0.15**（不更宽、也不更严）。
 *
 *      ⑩ **基线格式向后兼容**：判据要用的夹具开销**记在基线 JSON 的可选字段**
 *         `fixture_overhead`（`{"instructions":N,"branches":M,"size_tier":"medium"}`）
 *         ⇒ **旧基线没有这个字段 ⇒ 该项 SKIP 并说明原因**（**不按 0 判定**）。
 *
 *      **降级路径**：无 git / 无该提交 / 构建失败 / 非 WSL ⇒ **响亮告警**
 *         （明说「机器态不可比，本次判定基于历史 JSON」）并继续用历史 JSON 判定，
 *         **不得崩**。降级路径有自测覆盖（合成故障注入）。
 *         ⚠️ 降级路径下**计数器判据不可得**（没有同场基线二进制）⇒ **rc=3**
 *         （不可判定）——历史 JSON 的计时数字**不足以**给出通过结论（D-220）。
 *
 *      **采样下限（负责人裁决 D-68）**：基线与判定**各自至少 11 次取 min**。
 *      min 是极值统计量：样本太少时它随机器状态漂移（实测 5 样本时同一用例
 *      min 波动 15%~35%），拿它当噪声当事实。低于下限 ⇒ **不判定**
 *      （退出码 3）：**既不判绿也不判红**。
 *
 *      **CPU 时间主判据（D-68）**：报告同时给出 **wall time** 与 **CPU 时间**
 *      （`CLOCK_PROCESS_CPUTIME_ID`）。wall time 会被**调度争抢**抬高 ⇒ 机器变忙
 *      会伪装成"代码变慢"。判红条件因此改为 **AND**：
 *          **CPU 时间回退 >15% 且 wall 时间回退 >15% ⇒ 判红**。
 *      `--criterion wall|cpu` 供**对照实验**用（更严 ⇒ 不会造成假绿）。
 *
 *      **采样的"取 min"是两层**：① bench 自身对每次测量取 min（聚合列
 *      `aggregate: min`）；② 本脚本对**整轮 bench 跑 repeat 次**，逐用例
 *      再取一次 min。两层 min 合起来 = "对全部 N 个样本取 min"
 *      ⇒ **N 相同 ⇒ 统计口径相同 ⇒ 可比**（这是 rev3 口径核对的依据）。
 *
 *      **非 release 构型判红**：dev 构型的耗时数字没有门禁意义。
 *
 *      **基线格式（JSON，`schema: xn-bench-baseline/2`，兼容读 `/1`）**：
 *          {
 *            "schema": "xn-bench-baseline/2",
 *            "commit": "d32d249",       ← 同场基线的重建锚点（溯源确定）
 *            "created": "2026-10-20",
 *            "created_at": "2026-10-20T03:18:02",
 *            "build_type": "Release",
 *            "compiler": "GNU-15.2.0",
 *            "cpu_model": "Intel(R) Xeon(R) CPU E5-2696 v3 @ 2.30GHz",
 *            "samples": "11", "repeat": "3", "samples_total": "33",
 *            "criterion": "cpu_primary",
 *            "load1": "17.01",
 *            "cases": { "T-01": {"name": "...", "metric": "ms",
 *                               "min_ms": 12.345, "cpu_min_ms": 12.301} }
 *          }
 *      基线由 `--write-baseline` 从一次 bench 报告**机器生成**，不手写。
 *
 *      **退出码**：
 *          0 = PASS（回退均未超阈值）
 *          1 = FAIL（有回退违规，或同源性检查不过，**或共享路径成本差超阈值**）
 *              —— 共享路径成本差这一条**不是**「产品变慢」的结论，也**不是**
 *              「净值判据失效」的结论（净值口径**每侧各减各的夹具**、对夹具差异
 *              **无偏** ⇒ 仍然有效）；它说的是「**有一条未被任何被测套件覆盖的
 *              产品成本变化，必须归因并记账**」（见 rev5 ⑦）
 *          2 = 用法/参数错误
 *          3 = **不可判定**（采样不足、缺 CPU 时间数据、**计数器判据不可得**等）
 *              ——**不是**判绿
 *          4 = **口径不符，拒绝判定**（产物口径与基线口径不可比）——**不是**判绿
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/datetime/json/os/re/subprocess/sys/
 *          pathlib/shutil/tarfile/tempfile/time/contextlib）
 *  导出:   CLI：benchgate.py --baseline <基线> --bench <xn_bench 可执行>
 *          CLI：benchgate.py --baseline <基线> --json <bench 输出文件>
 *          CLI：benchgate.py --write-baseline <基线> --json <bench 输出文件>
 *          CLI：benchgate.py --selftest
 *  不变量: 回退阈值恒为 15%（不暴露为命令行参数）；采样取 min 而非取末次；
 *          同一用例在多轮采样里取逐项 min；**有效样本数只按产物自带元数据记账**
 *          （`samples` × `rounds`），绝不用 `args.repeat` 虚报；
 *          产物口径与基线口径不可比 ⇒ 拒绝判定（rc=4），不硬比；
 *          历史 JSON 不得单独判红（只作漂移告警）；
 *          采样数 < 11 ⇒ 不判定（退出码 3）；
 *          两侧**代码生成相关**构建旗必须逐字相同，否则**拒绝判定**（rc=4）；
 *          **主判据是确定性计数器**（指令数）；计数器不可得 ⇒ **不判定**（rc=3）
 *          **夹具开销相对基线上涨 >15% ⇒ 判据失效 ⇒ 判红**（rc=1）：夹具是**量具**
 *          不是产品 ⇒ 该差**不是**产品变慢的结论，但**不许**据此宣称「性能无回退」；
 *          **旧基线缺 `fixture_overhead` 字段 ⇒ 该项 SKIP（并说明原因，不按 0 判定）**
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev5  W278：★ 新增「**夹具对称性**」判据（夹具开销 vs 基线；
 *                          上涨 >15% ⇒ 净值判据失效 ⇒ **rc=1 判红**，**不是**
 *                          「产品变慢」的结论）＋ 夹具/进程启动开销**成对交错**
 *                          采集（`--filter` 命中不到套件 / `--list` 早退）＋
 *                          基线 JSON **可选**字段 `fixture_overhead`（旧基线缺 ⇒
 *                          **SKIP 并说明原因**，不按 0 判定）＋ 阈值 0.15
 *                          （与主判据同口径，不更宽也不更严）
 *      2026-10-23  rev4  W268：★ 两侧构建旗逐字相同（基线开 IPO ＋ build.ninja
 *                          `FLAGS =` 前置校验，不一致 ⇒ rc=4）＋ ★ 主判据升级为
 *                          `perf stat` 确定性计数器（指令数），perf 不可用 ⇒ rc=3
 *                          （不可判定，不假绿）＋ 阈值 0.15 与退出码语义不变
 *      2026-10-22  rev3  W217：★ 口径记账按产物自带元数据（`samples` × `rounds`）＋
 *                          新增 rc=4「口径不符，拒绝判定」＋ ★ 同场基线二进制对照
 *                          （`git archive` + cmake，按 commit 缓存于
 *                          `build/wave/g6cache/<commit>/`）为主判据，历史 JSON 降为
 *                          漂移告警 ＋ 降级路径（无 git/无提交/构建失败/非 WSL）
 *                          响亮告警并回退 ＋ 基线 JSON 升 `xn-bench-baseline/2`
 *                          （只增 `commit` 元数据，**不动任何数值**）
 *      2026-10-20  rev2  W44：CPU 时间主判据（D-68）+ 采样下限 11 + 背靠背同源
 *                          校验 + 负载可用性提示 + 12 列报告解析（旧格式兼容）
 *      2026-10-20  rev1  初版（门禁工具组：补齐 README 已登记未实现的 G6 性能门禁）
 *==============================================================================
"""

from __future__ import annotations

import argparse
import contextlib
import datetime
import io
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Set, Tuple

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = Path(__file__).resolve().parent / "fixtures" / "bench"

# ── 判据常量（冻结；不暴露为命令行参数）──────────────────────────────────────
REGRESSION_RATIO = 0.15          # 回退 >15% 判红（README G6 行）
DEFAULT_REPEAT = 3               # 整轮 bench 的重复次数（取 min 用）
DEFAULT_SAMPLES = 11             # 每轮 bench 的采样数（D-68 下限即 11）
MIN_SAMPLES = 11                 # 采样下限：低于此数**不判定**（D-68）

SCHEMA = "xn-bench-baseline/2"
LEGACY_SCHEMAS = ("xn-bench-baseline/1",)
ACCEPTED_SCHEMAS = (SCHEMA,) + LEGACY_SCHEMAS

# ── 退出码 ───────────────────────────────────────────────────────────────────
EXIT_OK = 0            # 通过
EXIT_REGRESSION = 1    # 判红：有回退违规 / 同源性检查不过
EXIT_USAGE = 2         # 用法或参数错误
EXIT_INDETERMINATE = 3 # **不可判定**（采样不足 / 缺 CPU 数据）——不是判绿
EXIT_PROTOCOL = 4      # **口径不符，拒绝判定**——不是判绿（rev3 新增）

# 同场基线缓存根（按 commit 缓存；不与主树 build/ 抢目录）
DEFAULT_CACHE_ROOT = ROOT / "build" / "wave" / "g6cache"
# ⚠️ **IPO/LTO 必须两侧一致**（W268）：候选走 `release` 预设（IPO=ON），基线此前
#    **没开** ⇒ 两侧不是同一构型 ⇒ 实测 LTO 对**指令数**的影响是 −3.8%（N-02）~
#    −72.1%（N-04）⇒ ⇒ 门禁会把"带 LTO 的候选"看成"快 4%~72%" ⇒ **可掩盖 N-04 上
#    高达 72% 的真回退**。⇒ 基线**也开 IPO** ⇒ 两侧旗标逐字相同（并由
#    `compare_build_flags` 做前置校验 ⇒ 不一致 ⇒ rc=4 拒绝判定）。
DEFAULT_BASELINE_CMAKE_ARGS = ("-DXN_WITH_XK=OFF", "-DXN_BUILD_TESTS=OFF",
                                "-DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON")

# ── 构建旗一致性（W268）──────────────────────────────────────────────────────
# **只取与代码生成相关的旗**：`-O*` / `-flto*` / `-DNDEBUG` / `-ffp-contract` /
# `-march` / `-m*`（含 LTO 配套旗 `-f(no-)fat-lto-objects`）。
# ⚠️ **不含 `-I` / `-L` 等路径旗**（机器相关 ⇒ 两侧天然不同 ⇒ 比了就是假红）。
RE_CODEGEN_FLAG = re.compile(
    r"^-O[0-3sgz]$"                       # 优化级别
    r"|^-O$"
    r"|^-Ofast$"
    r"|^-flto(=.*)?$"                      # LTO 开关
    r"|^-flto-partition(=.*)?$"
    r"|^-f(no-)?fat-lto-objects$"          # LTO 配套旗（同一 cmake 选项产出）
    r"|^-fuse-linker-plugin$"
    r"|^-DNDEBUG$"
    r"|^-ffp-contract(=.*)?$"
    r"|^-m[a-z0-9_=.,+-]*$"                # 架构旗（-march/-mtune/-mavx…）
)
# `build.ninja` 里的编译旗行（`  FLAGS = …`）。
RE_NINJA_FLAGS = re.compile(r"^\s*FLAGS\s*=\s*(?P<flags>.*)$")

# ── 确定性计数器判据（W268；D-222 ③ 的落地）─────────────────────────────────
COUNTER_EVENTS = ("instructions:u", "branches:u")
COUNTER_ROUNDS = 3            # 计数器判据的重复轮数（实测三轮逐位稳定）
# 过滤串：**匹配不到任何套件**（id 与 name 都不含它）⇒ 这次 perf 只量到
# **进程级夹具固定开销**（建上下文/建机/建刀路），⇒ 用来把进程总量扣成净值。
NO_SUITE_FILTER = "@@xn-no-such-suite@@"

# ── 共享路径成本差判据（W278 / rev5）──────────────────────────────────────────
# ⚠️ **方向（负责人裁决 D-266）**：净值口径的前提是「**每侧各减各的夹具**」⇒
#    **夹具不对称不会使净值判据失效**（净值对夹具差异**无偏**）⇒ ⇒ 本判据
#    **不**判「量具失效」，**不**判「产品变慢」；它判的是「**共享路径成本差超出
#    阈值 ⇒ 有一条未被任何被测套件覆盖的产品成本变化，必须归因并记账**」——
#    因为夹具走的是**产品代码路径**（引擎建机/建刀路/写入门），两侧该路径的成本
#    差是**真实的产品成本**，只是其中落在夹具侧的那部分不被任何套件覆盖。
#    阈值 **0.15 ＝ 与主判据同口径**：共享路径**也是产品代码**，门禁对产品代码的
#    **实质性门槛**就是 15% ⇒ 对它用**更宽**的门槛
#    ＝凭空开出一个比主判据还宽的盲区 ⇒ ⇒ 取**同一个 0.15**（不更宽、也不更严；
#    **冻结，不暴露为命令行参数** —— 能改阈值就不叫门禁）。
FIXTURE_ASYMMETRY_RATIO = 0.15
# 夹具单跑那一趟的**规模档**（`--size` 缺省＝medium＝5 万条 Move）：记进基线的
# `fixture_overhead.size_tier` ⇒ 两侧档位不一致 ⇒ 夹具开销**不可比**。
FIXTURE_SIZE_TIER = "medium"
# `perf stat -x,` 的 CSV 行：value,unit,event,run_time,pct,…（事件名在第 3 列）
RE_PERF_CSV = re.compile(r"^(?P<val>[^,]*),(?P<unit>[^,]*),(?P<event>[^,]*),")

# 报告数据行（12 列，rev2）：id|name|metric|target|wall_min|wall_median|wall_max
#                        |cpu_min|cpu_median|cpu_max|samples|status
RE_ROW_12 = re.compile(r"^(?P<id>[^|]+)\|(?P<name>[^|]*)\|(?P<metric>[^|]*)\|"
                       r"(?P<target>[^|]*)\|(?P<wmin>[^|]*)\|(?P<wmed>[^|]*)\|"
                       r"(?P<wmax>[^|]*)\|(?P<cmin>[^|]*)\|(?P<cmed>[^|]*)\|"
                       r"(?P<cmax>[^|]*)\|(?P<samples>[^|]*)\|(?P<status>[^|]*)$")
# 旧格式数据行（9 列，rev1）：id|name|metric|target|min_ms|median_ms|max_ms|samples|status
RE_ROW_9 = re.compile(r"^(?P<id>[^|]+)\|(?P<name>[^|]*)\|(?P<metric>[^|]*)\|"
                      r"(?P<target>[^|]*)\|(?P<min>[^|]*)\|(?P<med>[^|]*)\|"
                      r"(?P<max>[^|]*)\|(?P<samples>[^|]*)\|(?P<status>[^|]*)$")
# 清单行：id|name|metric|target|status（`--list` 模式）
RE_LIST_ROW = re.compile(r"^(?P<id>[^|]+)\|(?P<name>[^|]*)\|(?P<metric>[^|]*)\|"
                         r"(?P<target>[^|]*)\|(?P<status>OK|MISSING)$")
RE_META = re.compile(r"^#\s*(?P<key>[A-Za-z_][A-Za-z0-9_ ]*?)\s*:\s*(?P<val>.*)$")


class BenchCase:
    """一个基准用例的一次测量结果。"""

    __slots__ = ("cid", "name", "metric", "target", "wall_min_ms", "cpu_min_ms", "status")

    def __init__(self, cid: str, name: str, metric: str, target: str,
                 wall_min_ms: Optional[float], cpu_min_ms: Optional[float],
                 status: str) -> None:
        self.cid = cid
        self.name = name
        self.metric = metric
        self.target = target
        self.wall_min_ms = wall_min_ms
        self.cpu_min_ms = cpu_min_ms
        self.status = status

    @property
    def min_ms(self) -> Optional[float]:
        """旧字段名（= wall 最小值），供旧代码与夹具兼容。"""
        return self.wall_min_ms

    def __repr__(self) -> str:            # pragma: no cover - 调试用
        return f"BenchCase({self.cid}, {self.wall_min_ms}, {self.cpu_min_ms}, {self.status})"


class BenchReport:
    """一次 bench 运行的解析结果。

    `meta` 里的 `samples` = 每轮 bench 的采样数；`rounds` = 该产物合并了几轮
    （**产物自带**；缺省 1）。两者相乘 = 有效样本数 = min 的统计口径。"""

    __slots__ = ("meta", "cases")

    def __init__(self, meta: Dict[str, str],
                 cases: Dict[str, BenchCase]) -> None:
        self.meta = meta
        self.cases = cases


def _to_float(text: str) -> Optional[float]:
    s = text.strip()
    if not s or s == "-":
        return None
    try:
        return float(s)
    except ValueError:
        return None


def parse_bench_text(text: str) -> BenchReport:
    """解析 `xn_bench` 的文本报告（`# XN bench report v1` 格式）。

    **同时接受 12 列（rev2，含 CPU 时间）与 9 列（rev1，仅 wall）**。"""
    meta: Dict[str, str] = {}
    cases: Dict[str, BenchCase] = {}
    for raw in text.split("\n"):
        line = raw.rstrip()
        if not line.strip():
            continue
        if line.lstrip().startswith("#"):
            m = RE_META.match(line.strip())
            if m:
                key = m.group("key").strip()
                if key and key != "columns":
                    meta[key] = m.group("val").strip()
            continue
        m = RE_ROW_12.match(line)
        if m:
            cid = m.group("id").strip()
            status = m.group("status").strip() or "OK"
            cases[cid] = BenchCase(
                cid, m.group("name").strip(), m.group("metric").strip(),
                m.group("target").strip(), _to_float(m.group("wmin")),
                _to_float(m.group("cmin")), status)
            continue
        m = RE_ROW_9.match(line)
        if m:
            cid = m.group("id").strip()
            status = m.group("status").strip() or "OK"
            cases[cid] = BenchCase(
                cid, m.group("name").strip(), m.group("metric").strip(),
                m.group("target").strip(), _to_float(m.group("min")),
                None, status)
            continue
        m = RE_LIST_ROW.match(line)
        if m:
            cid = m.group("id").strip()
            cases[cid] = BenchCase(cid, m.group("name").strip(),
                                    m.group("metric").strip(),
                                    m.group("target").strip(), None,
                                    None, m.group("status").strip())
    return BenchReport(meta, cases)


def parse_bench_json(text: str) -> BenchReport:
    """解析 JSON 形态的 bench 输出（自测与外部工具链用）。

    结构：`{"meta": {...}, "cases": [{"id","name","metric","target",
    "min_ms","cpu_min_ms","status"}, ...]}`。"""
    data = json.loads(text)
    meta = {str(k): str(v) for k, v in (data.get("meta") or {}).items()}
    cases: Dict[str, BenchCase] = {}
    for c in data.get("cases") or []:
        cid = str(c.get("id", ""))
        if not cid:
            continue
        cases[cid] = BenchCase(
            cid, str(c.get("name", "")), str(c.get("metric", "")),
            str(c.get("target", "")), c.get("min_ms"), c.get("cpu_min_ms"),
            str(c.get("status", "OK")))
    return BenchReport(meta, cases)


def parse_bench_output(path: Path) -> BenchReport:
    """按内容分派：JSON 走 JSON 解析，其余按文本报告解析。"""
    text = path.read_text(encoding="utf-8", errors="replace")
    if text.lstrip().startswith("{"):
        return parse_bench_json(text)
    return parse_bench_text(text)


def merge_reports(reports: Sequence[BenchReport]) -> BenchReport:
    """多轮采样合并：逐用例取 **min**（不是取最后一次）。"""
    if not reports:
        return BenchReport({}, {})
    meta = dict(reports[0].meta)
    cases: Dict[str, BenchCase] = {}
    for rep in reports:
        for cid, c in rep.cases.items():
            prev = cases.get(cid)
            if prev is None:
                cases[cid] = c
                continue
            if c.wall_min_ms is None:
                continue
            if prev.wall_min_ms is None or c.wall_min_ms < prev.wall_min_ms:
                cases[cid] = c
    return BenchReport(meta, cases)


# ── 口径记账（rev3 / L0）────────────────────────────────────────────────────
def artifact_rounds(rep: BenchReport) -> int:
    """产物**自带**的轮数（`rounds` 元数据；缺省 1）。

    ⚠️ **不得**用 `args.repeat` 顶替：那是"打算跑几轮"，不是"产物里有几轮"。
    `--json` 喂进来的是**别人跑出来的产物**，轮数只能由产物自己说。"""
    rounds = _meta_int(rep, "rounds")
    return max(1, rounds) if rounds is not None else 1


def report_protocol(rep: BenchReport) -> Tuple[Optional[int], int, Optional[int]]:
    """产物口径 = (每轮样本数, 轮数, 有效样本数)。

    有效样本数 = 每轮样本数 × 轮数（缺任一 ⇒ None ⇒ 口径无法核对）。"""
    per_run = _meta_int(rep, "samples")
    rounds = artifact_rounds(rep)
    total = None if per_run is None else per_run * rounds
    return per_run, rounds, total


def baseline_protocol(base: Dict[str, object]) -> Tuple[Optional[int], int, Optional[int]]:
    """基线口径 = (每轮样本数, 轮数, 有效样本数)。

    优先取 `samples_total`（基线自己记的有效样本数）；没有则 `samples` × `repeat`。"""
    per_run = _as_int(base.get("samples"))
    rounds = _as_int(base.get("repeat"))
    rounds = max(1, rounds) if rounds is not None else 1
    total = _as_int(base.get("samples_total"))
    if total is None and per_run is not None:
        total = per_run * rounds
    return per_run, rounds, total


def check_protocol(base: Dict[str, object], current: BenchReport
                   ) -> Tuple[List[str], List[str]]:
    """**口径核对**（rev3 / L0）：产物口径与基线口径不可比 ⇒ **拒绝判定**。

    不可比的三种情形：
      ① 有效样本数不同（min 的统计口径不同 ⇒ 幅度不可比）；
      ② 聚合方式不同（min vs 均值）；
      ③ 任一侧的有效样本数无法确定。

    @return (拒绝判定项, 提示项)
    """
    bad: List[str] = []
    notes: List[str] = []
    b_per, b_rounds, b_total = baseline_protocol(base)
    c_per, c_rounds, c_total = report_protocol(current)

    if b_total is None:
        bad.append("基线未记录有效样本数（`samples_total` 或 `samples`×`repeat`）"
                   "⇒ 无法核对口径 ⇒ **拒绝判定**")
    elif c_total is None:
        bad.append("本次产物未记录 `samples` 元数据 ⇒ 无法确认实际样本数 "
                   "⇒ **拒绝判定**")
    elif c_total != b_total:
        bad.append(
            f"口径不符：本次**实际样本数 {c_total}**"
            f"（{c_per} 样本/轮 × {c_rounds} 轮）"
            f" ≠ 基线**需要样本数 {b_total}**"
            f"（{b_per} 样本/轮 × {b_rounds} 轮）"
            f" ⇒ min 的统计口径不同 ⇒ **拒绝判定**（不判绿也不判红；"
            f"少样本的 min 系统性偏高 ⇒ 直接比必然假红）")
    else:
        notes.append(f"口径一致：有效样本数 {c_total}"
                     f"（{c_per} 样本/轮 × {c_rounds} 轮）== 基线 {b_total}")

    b_agg = str(base.get("aggregate", "min"))
    c_agg = current.meta.get("aggregate", "min")
    if b_agg and c_agg and b_agg != c_agg:
        bad.append(f"口径不符：聚合方式不同（本次 `{c_agg}` vs 基线 `{b_agg}`）"
                   f"⇒ 统计量不同 ⇒ **拒绝判定**")
    elif b_agg and c_agg:
        notes.append(f"聚合方式一致：{c_agg}")
    return bad, notes


# ── 基线 ──────────────────────────────────────────────────────────────────────
def load_baseline(path: Path) -> Dict[str, object]:
    """读基线 JSON，并校验结构。"""
    if not path.is_file():
        raise FileNotFoundError(f"基线文件不存在：{path}")
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("基线根节点必须是对象")
    schema = str(data.get("schema", ""))
    if schema not in ACCEPTED_SCHEMAS:
        raise ValueError(f"基线 schema 须为 `{SCHEMA}`"
                         f"（兼容旧格式 {list(LEGACY_SCHEMAS)}），实为 `{schema}`")
    if not isinstance(data.get("cases"), dict):
        raise ValueError("基线缺 `cases` 对象")
    return data


def baseline_payload(rep: BenchReport, created: str, repeat: int,
                     commit: Optional[str] = None,
                     fixture_overhead: Optional[Dict[str, object]] = None
                     ) -> Dict[str, object]:
    """由一份 bench 报告构造基线字典（`--write-baseline` 与同场基线共用）。

    @param repeat 该产物合并了几轮（**有效样本数 = samples × repeat**）。
        ⚠️ **基线与判定必须用同一套统计程序**（同样的 repeat 与 samples）：
        min 是极值统计量，样本数不同 ⇒ min 的期望不同 ⇒ 两边的数不可比
        （实测：21 样本的基线 min 比 11×3=33 样本的判定 min 高 10%~23%）。"""
    cases: Dict[str, Dict[str, object]] = {}
    for cid in sorted(rep.cases):
        c = rep.cases[cid]
        if c.status != "OK" or c.wall_min_ms is None:
            continue                    # 未实现的用例不进基线
        entry: Dict[str, object] = {"name": c.name, "metric": c.metric,
                                    "target": c.target, "min_ms": c.wall_min_ms}
        if c.cpu_min_ms is not None:
            entry["cpu_min_ms"] = c.cpu_min_ms
        cases[cid] = entry
    per_run = _meta_int(rep, "samples")
    rounds = max(1, repeat)
    data: Dict[str, object] = {
        "schema": SCHEMA,
        "created": created,
        "created_at": datetime.datetime.now().isoformat(timespec="seconds"),
        "build_type": rep.meta.get("build_type", ""),
        "build_tag": rep.meta.get("build_tag", ""),
        "compiler": rep.meta.get("compiler", ""),
        "cpu_model": rep.meta.get("cpu_model", ""),
        "cpu_cores": rep.meta.get("cpu_cores", ""),
        "aggregate": rep.meta.get("aggregate", "min"),
        "criterion": rep.meta.get("criterion", "cpu_primary"),
        "samples": "" if per_run is None else str(per_run),
        "samples_total": ("" if per_run is None else str(per_run * rounds)),
        "repeat": str(rounds),
        "load1": rep.meta.get("load1", ""),
        "cases": cases,
    }
    if commit:
        data["commit"] = commit
    if fixture_overhead:
        # ⚠️ **可选字段**（向后兼容）：旧基线没有它 ⇒ 「夹具对称性」判据对旧基线
        #    **SKIP 并说明原因**（**不按 0 判定**）⇒ 既有基线文件的字段语义**不动**。
        data["fixture_overhead"] = fixture_overhead
    return data


def write_baseline(path: Path, rep: BenchReport, created: str,
                   samples: Optional[int] = None, repeat: int = 1,
                   commit: Optional[str] = None,
                   fixture_overhead: Optional[Dict[str, object]] = None) -> None:
    """把一次 bench 报告写成基线（机器生成，不手写）。"""
    if samples is not None:
        rep.meta["samples"] = str(samples)
    data = baseline_payload(rep, created, repeat, commit, fixture_overhead)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2,
                               sort_keys=True) + "\n", encoding="utf-8")


def detect_head_commit(root: Path = ROOT) -> Optional[str]:
    """取当前 HEAD 的短 sha（写基线时登记溯源锚点；失败返回 None）。"""
    git = shutil.which("git")
    if not git:
        return None
    try:
        proc = subprocess.run([git, "-C", str(root), "rev-parse", "--short", "HEAD"],
                              capture_output=True, text=True, timeout=60)
    except (OSError, subprocess.SubprocessError):
        return None
    if proc.returncode != 0:
        return None
    return proc.stdout.strip() or None


# ── 判定 ──────────────────────────────────────────────────────────────────────
def check_floor(baseline: Dict[str, object], current: BenchReport,
                rounds: int) -> Tuple[List[str], List[str]]:
    """采样下限检查（D-68）：基线与判定**各自至少 11 次取 min**。

    @param rounds **产物里实际合并了几轮**（不是 `args.repeat`）。
    @return (不可判定项, 提示项)
    """
    bad: List[str] = []
    notes: List[str] = []

    cur_samples = _meta_int(current, "samples")
    cur_rounds = max(1, rounds)
    cur_total = None if cur_samples is None else cur_samples * cur_rounds
    if cur_samples is None:
        bad.append("本次报告没有 `samples` 元数据 ⇒ 无法确认采样数，**不判定**")
    elif cur_total is not None and cur_total < MIN_SAMPLES:
        bad.append(f"本次有效样本数 {cur_total}"
                   f"（{cur_samples} 样本/轮 × {cur_rounds} 轮）< 下限 {MIN_SAMPLES}"
                   f" ⇒ **采样不足，不判定**"
                   f"（min 是极值统计量，样本太少时它随机器状态漂移）")
    else:
        notes.append(f"采样数 {cur_samples} × {cur_rounds} 轮 ⇒ 有效样本 {cur_total} "
                     f"次取 min（下限 {MIN_SAMPLES}）")

    base_samples = _as_int(baseline.get("samples"))
    base_total = baseline_protocol(baseline)[2]
    if base_samples is None:
        notes.append("基线未记录 `samples`（旧格式基线）⇒ 基线侧采样数无法核验")
    elif base_total is not None and base_total < MIN_SAMPLES:
        bad.append(f"基线有效样本数 {base_total} < 下限 {MIN_SAMPLES} "
                   f"⇒ **基线采样不足，不判定**"
                   f"（这样的基线不能作为门禁依据）")
    else:
        notes.append(f"基线有效样本数 {base_total}（≥ 下限 {MIN_SAMPLES}）")
    return bad, notes


def _meta_int(rep: BenchReport, key: str) -> Optional[int]:
    raw = rep.meta.get(key)
    if raw is None:
        return None
    try:
        return int(float(raw.strip()))
    except (TypeError, ValueError):
        return None


def _as_int(value: object) -> Optional[int]:
    if value is None:
        return None
    try:
        return int(float(str(value).strip()))
    except (TypeError, ValueError):
        return None


def check_origin(baseline: Dict[str, object], current: BenchReport) -> Tuple[List[str], List[str]]:
    """基线与本次的**同源性**检查（背靠背；D-68）。

    @return (违规项, 提示项)
    """
    viols: List[str] = []
    notes: List[str] = []
    base_meta = {k: str(v) for k, v in baseline.items() if k not in ("cases", "schema")}
    cur_meta = current.meta

    base_build = base_meta.get("build_type", "")
    cur_build = cur_meta.get("build_type", "")
    if cur_build and cur_build.lower() not in ("release", "relwithdebinfo",
                                               "minsizerel"):
        viols.append(f"构型不是 release（本次 build_type=`{cur_build}`）——"
                     "G6 只认 release，dev 构型的耗时数字无门禁意义")
    if base_build and cur_build and base_build != cur_build:
        viols.append(f"构型与基线不同（基线 build_type=`{base_build}`，"
                     f"本次=`{cur_build}`）⇒ 两侧不是同一构型 ⇒ 不可比")
    base_cpu = base_meta.get("cpu_model", "")
    cur_cpu = cur_meta.get("cpu_model", "")
    if base_cpu and cur_cpu and base_cpu != cur_cpu:
        viols.append(f"基线不可比：机器不同（基线 cpu_model=`{base_cpu}`，"
                     f"本次=`{cur_cpu}`）——13 篇 §6 规定跨机器比对无效")
    base_cc = base_meta.get("compiler", "")
    cur_cc = cur_meta.get("compiler", "")
    if base_cc and cur_cc and base_cc != cur_cc:
        notes.append(f"编译器与基线不同（基线=`{base_cc}`，本次=`{cur_cc}`）"
                     "——数字仍可比（同一台机器），但差异可能来自编译器变更")

    # ── 背靠背：基线生成时刻与当时负载（供人判断本次数字可不可信）────────────
    created_at = base_meta.get("created_at", "")
    if created_at:
        notes.append(f"基线生成于 {created_at}（背靠背要求：同机同时段相邻执行）")
    else:
        notes.append("基线未记录 `created_at`（旧格式基线）⇒ 生成时刻无法核验")
    base_load = base_meta.get("load1", "")
    cur_load = cur_meta.get("load1", "")
    if base_load and cur_load:
        try:
            bl = float(base_load)
            cl = float(cur_load)
            notes.append(f"机器负载：基线生成时 load1={bl}，本次 load1={cl}"
                         f"（CPU 时间主判据对此不敏感；wall 判据在负载高时会失真）")
        except ValueError:
            pass
    base_cores = base_meta.get("cpu_cores", "")
    cur_cores = cur_meta.get("cpu_cores", "")
    if base_cores and cur_cores and base_cores != cur_cores:
        notes.append(f"核数与基线不同（基线={base_cores}，本次={cur_cores}）"
                     "——并行度相关的用例不可直接比对")
    return viols, notes


def compare(baseline: Dict[str, object], current: BenchReport,
            criterion: str = "both",
            guard: Optional[Dict[str, float]] = None) -> Tuple[List[str], List[str], List[str]]:
    """比对基线与本次结果。

    @param criterion `both`（默认，D-68 口径：CPU 与 wall **都**回退才判红）/
                     `wall`（仅 wall，对照实验用）/ `cpu`（仅 CPU，对照实验用）。
                     后两者**更严**（判红条件更宽 ⇒ 只会多判红不会假绿）。
    @param guard **噪声确认护栏**（可选）：{用例 id: 配对轮次 CPU 幅度中位数}。
                     提供时，min 口径判红还要**被配对轮次确认**才成立。
                     ⚠️ 这是**收紧**（AND），不是放宽：真回归在 min 与配对轮次上
                     同号且同量级 ⇒ 仍判红；只有"某一轮运气不好"造成的假红会被
                     挡下。实测依据：同机同二进制的 run-to-run 波动可达 ±60%
                     （他组编译挤占缓存），**高于** 15% 阈值 ⇒ 单看 min 必假红。
    @return (违规表, 提示表, 不可判定表)
    """
    viols: List[str] = []
    notes: List[str] = []
    undet: List[str] = []

    base_cases = baseline.get("cases") or {}
    if not isinstance(base_cases, dict):
        raise ValueError("基线 `cases` 必须是对象")
    for cid in sorted(base_cases):
        b = base_cases[cid] or {}
        cur = current.cases.get(cid)
        if cur is None or cur.status != "OK" or cur.wall_min_ms is None:
            viols.append(f"用例 `{cid}` 在本次运行中缺失（基线有、现在没有）"
                         "——基准消失是回退，不得静默放行")
            continue
        metric = str(b.get("metric", cur.metric))
        if metric != "ms":
            notes.append(f"用例 `{cid}`（metric=`{metric}`）已执行，"
                         "非计时指标不参与回退阈值")
            continue
        base_ms = b.get("min_ms")
        if not isinstance(base_ms, (int, float)) or base_ms <= 0:
            viols.append(f"用例 `{cid}` 的基线值非法（`{base_ms}`）"
                         "——基线须为正的毫秒数")
            continue
        base_cpu = b.get("cpu_min_ms")
        wall_ratio = (cur.wall_min_ms - float(base_ms)) / float(base_ms)
        cpu_ratio: Optional[float] = None
        has_base_cpu = isinstance(base_cpu, (int, float)) and base_cpu > 0
        if has_base_cpu and cur.cpu_min_ms is not None:
            cpu_ratio = (cur.cpu_min_ms - float(base_cpu)) / float(base_cpu)

        if criterion == "wall":
            red = wall_ratio > REGRESSION_RATIO
        elif criterion == "cpu":
            if cpu_ratio is None:
                undet.append(f"用例 `{cid}` 缺 CPU 时间数据（基线或本次）⇒ **不可判定**")
                continue
            red = cpu_ratio > REGRESSION_RATIO
        else:                                   # both（D-68 口径）
            if not has_base_cpu:
                # **旧格式基线**（无 `cpu_min_ms`）⇒ 该用例走 wall 单判据。
                # 单判据**更严**（判红条件更宽）⇒ 不会造成假绿。
                red = wall_ratio > REGRESSION_RATIO
                notes.append(f"用例 `{cid}` 走 wall 单判据（基线是旧格式，无 CPU 时间）")
            elif cur.cpu_min_ms is None:
                undet.append(f"用例 `{cid}` 缺 CPU 时间数据（本次报告无 CPU 列）⇒ **不可判定**"
                             "（CPU 时间是主判据；旧格式报告请用 --criterion wall）")
                continue
            else:
                red = (wall_ratio > REGRESSION_RATIO) and (cpu_ratio > REGRESSION_RATIO)

        if red:
            # ── 噪声确认护栏：min 判红还要被**配对轮次**确认（AND ⇒ 收紧）────
            if guard is not None and cid in guard:
                g = guard[cid]
                if g <= REGRESSION_RATIO:
                    red = False
                    notes.append(f"用例 `{cid}` 的 min 口径回退 {cpu_ratio * 100:.1f}%"
                                 f"（CPU）**未被配对轮次确认**（配对中位数 "
                                 f"{g * 100:+.1f}%）⇒ 判为测量噪声，**不判红**"
                                 f"（护栏：min 与配对轮次须**同时**超 "
                                 f"{REGRESSION_RATIO * 100:.0f}%）")
        if red:
            if cpu_ratio is not None:
                viols.append(
                    f"用例 `{cid}` 性能回退（wall {wall_ratio * 100:.1f}%、"
                    f"CPU {cpu_ratio * 100:.1f}%；基线 wall {float(base_ms):.3f} ms → "
                    f"本次 {cur.wall_min_ms:.3f} ms，基线 CPU "
                    f"{float(base_cpu) if base_cpu is not None else 0.0:.3f} ms → "
                    f"本次 {(cur.cpu_min_ms or 0.0):.3f} ms），超过 "
                    f"{REGRESSION_RATIO * 100:.0f}% 阈值")
            else:
                viols.append(
                    f"用例 `{cid}` 性能回退 {wall_ratio * 100:.1f}%"
                    f"（基线 {float(base_ms):.3f} ms → 本次 {cur.wall_min_ms:.3f} ms），"
                    f"超过 {REGRESSION_RATIO * 100:.0f}% 阈值")
        elif wall_ratio > 0:
            cpu_txt = (f"CPU {cpu_ratio * 100:.1f}%" if cpu_ratio is not None
                       else "CPU 无数据")
            notes.append(f"用例 `{cid}` 回退（wall {wall_ratio * 100:.1f}%、"
                         f"{cpu_txt}）（未超阈值）")
        elif wall_ratio < -REGRESSION_RATIO:
            notes.append(f"用例 `{cid}` 比基线**快** {abs(wall_ratio) * 100:.1f}%"
                         "（wall）——基线可能偏保守或机器态不同，建议背靠背重取基线")
    for cid in sorted(current.cases):
        if cid not in base_cases:
            notes.append(f"用例 `{cid}` 不在基线中（新增用例，本次不参与判定）")
    return viols, notes, undet


def case_ratios(base: Dict[str, object], current: BenchReport
                ) -> List[Tuple[str, float, Optional[float]]]:
    """逐用例算出 (cid, wall 幅度, CPU 幅度)，用于**漂移告警**的展示。"""
    out: List[Tuple[str, float, Optional[float]]] = []
    base_cases = base.get("cases") or {}
    if not isinstance(base_cases, dict):
        return out
    for cid in sorted(base_cases):
        b = base_cases[cid] or {}
        cur = current.cases.get(cid)
        if cur is None or cur.status != "OK" or cur.wall_min_ms is None:
            continue
        if str(b.get("metric", cur.metric)) != "ms":
            continue
        base_ms = b.get("min_ms")
        if not isinstance(base_ms, (int, float)) or base_ms <= 0:
            continue
        wall = (cur.wall_min_ms - float(base_ms)) / float(base_ms)
        cpu: Optional[float] = None
        base_cpu = b.get("cpu_min_ms")
        if (isinstance(base_cpu, (int, float)) and base_cpu > 0
                and cur.cpu_min_ms is not None):
            cpu = (cur.cpu_min_ms - float(base_cpu)) / float(base_cpu)
        out.append((cid, wall, cpu))
    return out


def format_ratios(ratios: Sequence[Tuple[str, float, Optional[float]]]) -> List[str]:
    """把逐用例幅度格式化成一行行文本。"""
    lines: List[str] = []
    for cid, wall, cpu in ratios:
        cpu_txt = f"{cpu * 100:+.1f}%" if cpu is not None else "CPU 无数据"
        lines.append(f"{cid}: CPU {cpu_txt} / wall {wall * 100:+.1f}%")
    return lines


# ── 跑 bench ─────────────────────────────────────────────────────────────────
def run_bench(exe: Path, repeat: int, samples: int
              ) -> Tuple[BenchReport, List[str]]:
    """跑 bench `repeat` 轮并合并（逐用例取 min）。

    合并结果自带 `rounds` 元数据（= 实际跑成功的轮数）⇒ 下游口径记账
    **不需要**（也不允许）再拿 `args.repeat` 去顶替。"""
    reports: List[BenchReport] = []
    errs: List[str] = []
    for i in range(max(1, repeat)):
        cmd = [str(exe), "--samples", str(samples)]
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True,
                                  timeout=1800)
        except OSError as exc:
            raise OSError(f"无法执行 bench 可执行文件 `{exe}`：{exc}")
        except subprocess.TimeoutExpired:
            raise TimeoutError(f"bench 执行超时（{cmd}）")
        if proc.returncode != 0:
            errs.append(f"第 {i + 1} 轮 bench 返回码 {proc.returncode}："
                        f"{proc.stderr.strip()[:200]}")
        if not proc.stdout.strip():
            errs.append(f"第 {i + 1} 轮 bench 无输出")
            continue
        reports.append(parse_bench_output_text(proc.stdout))
    if not reports:
        raise RuntimeError("bench 没有任何可解析的输出：\n" + "\n".join(errs))
    merged = merge_reports(reports)
    merged.meta["rounds"] = str(len(reports))
    return merged, errs


def parse_bench_output_text(text: str) -> BenchReport:
    """按内容分派文本/JSON。"""
    if text.lstrip().startswith("{"):
        return parse_bench_json(text)
    return parse_bench_text(text)


def run_bench_pair(exe_cand: Path, exe_base: Path, repeat: int, samples: int,
                   warmup_rounds: int = 1
                   ) -> Tuple[BenchReport, BenchReport, List[str]]:
    """**同场交错**跑候选与同场基线（rev3 / L1 的量具核心）。

    ⚠️ **为什么必须交错，而不是"先跑候选、再跑基线"**（实测证据，W217）：
       同一二进制在**同一台机器**上连跑 6 次，逐用例 CPU min 的
       run-to-run 波动达 **±15%~25%**（外部负载所致：他组编译进程 100% CPU 时，
       本进程的缓存行被挤掉 ⇒ 连 CPU 时间也变慢）。实测表见
       `build/wave/w217/logs/bias/`。若把候选的 3 轮和基线的 3 轮**先后**测，
       两段窗口采到的是**不同的负载条件** ⇒ 差值里混进"序差" ⇒ **假红**
       （实测：同一二进制当候选 ⇒ 13 个用例全部 +15%~+29% ⇒ 门禁假红）。
       ⇒ 做法：**warm-up（丢弃，不计入样本）→ 逐轮 A/B 交错且轮内次序交替**
         （偶数轮 候选先、奇数轮 基线先）→ 两侧各自逐用例取 min。
       这样两侧在**同一场次、同一负载条件序列**下各取 3×11 个样本的 min
       ⇒ 序差被抵消，只剩代码差。

    @return (候选合并报告, 基线合并报告, 过程消息)
    """
    msgs: List[str] = []
    cand_reps: List[BenchReport] = []
    base_reps: List[BenchReport] = []
    loads: List[str] = []

    def _one(exe: Path) -> BenchReport:
        cmd = [str(exe), "--samples", str(samples)]
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=1800)
        if proc.returncode != 0:
            msgs.append(f"bench `{exe}` 返回码 {proc.returncode}："
                        f"{proc.stderr.strip()[:200]}")
        if not proc.stdout.strip():
            raise RuntimeError(f"bench `{exe}` 无输出")
        return parse_bench_output_text(proc.stdout)

    # ── warm-up（两侧各跑 warmup_rounds 轮，**丢弃**）：消掉"冷启动"序差 ──────
    for _ in range(max(0, warmup_rounds)):
        for exe in (exe_cand, exe_base):
            try:
                _one(exe)
            except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
                msgs.append(f"warm-up 轮失败（{exe}）：{exc}")
    if warmup_rounds:
        msgs.append(f"同场对照：两侧各跑 {warmup_rounds} 轮 warm-up（**丢弃**，"
                    f"不计入有效样本数）⇒ 消掉冷启动序差")

    # ── 交错测量轮（轮内次序交替 ⇒ 两边各占一半"先跑"位置）──────────────────
    for i in range(max(1, repeat)):
        # ⚠️ **按位置归堆，不按路径比较**：阴性对照会把**同一个二进制**同时当作
        #    候选与基线（路径相同）⇒ 按路径归堆会把基线那一侧吃空。
        order = [(exe_cand, cand_reps), (exe_base, base_reps)]
        if i % 2 == 1:
            order.reverse()
        for exe, bucket in order:
            try:
                rep = _one(exe)
            except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
                msgs.append(f"第 {i + 1} 轮 bench 失败（{exe}）：{exc}")
                continue
            bucket.append(rep)
            loads.append(f"轮{i + 1}/{repeat} {exe.name}: load1="
                         f"{rep.meta.get('load1', '?')}")
    if not cand_reps or not base_reps:
        raise RuntimeError("同场对照：候选或基线没有任何可解析的输出")
    cand = merge_reports(cand_reps)
    cand.meta["rounds"] = str(len(cand_reps))
    base = merge_reports(base_reps)
    base.meta["rounds"] = str(len(base_reps))
    msgs.append("同场对照：交错轮次与当时负载（load1）——"
                + "；".join(loads))
    return cand, base, cand_reps, base_reps, msgs


def paired_ratios(cand_rounds: Sequence[BenchReport],
                  base_rounds: Sequence[BenchReport]) -> Dict[str, float]:
    """逐轮**配对**求 CPU 幅度，再取**中位数**（抗噪护栏的输入）。

    实测依据（W217）：同机同二进制的 run-to-run 波动可达 ±60%（他组编译进程挤占
    缓存 ⇒ 连 CPU 时间都变慢），而 15% 的阈值**低于噪声地板** ⇒ 单看
    "候选 min vs 基线 min" 会被噪声打成假红。逐轮配对（同一轮的两侧相邻测量）
    再取中位数，可把"某一轮运气不好"的影响压掉。

    @return {用例 id: 配对 CPU 幅度的中位数}
    """
    out: Dict[str, float] = {}
    n = min(len(cand_rounds), len(base_rounds))
    if n == 0:
        return out
    cids = set()
    for rep in cand_rounds:
        cids |= set(rep.cases)
    for cid in sorted(cids):
        ratios: List[float] = []
        for i in range(n):
            c = cand_rounds[i].cases.get(cid)
            b = base_rounds[i].cases.get(cid)
            if c is None or b is None:
                continue
            if c.status != "OK" or b.status != "OK":
                continue
            if c.cpu_min_ms is None or b.cpu_min_ms is None or b.cpu_min_ms <= 0:
                continue
            ratios.append((c.cpu_min_ms - b.cpu_min_ms) / b.cpu_min_ms)
        if ratios:
            ratios.sort()
            mid = len(ratios) // 2
            out[cid] = (ratios[mid] if len(ratios) % 2
                        else 0.5 * (ratios[mid - 1] + ratios[mid]))
    return out




# ── 通用命令执行（降级路径要活 ⇒ 不抛异常）─────────────────────────────────
def _run_cmd(cmd: Sequence[str], timeout: Optional[int] = None,
             cwd: Optional[Path] = None) -> Tuple[int, str, str]:
    """跑一条命令，返回 (返回码, stdout, stderr)。**不抛异常**（降级路径要活）。"""
    try:
        proc = subprocess.run([str(c) for c in cmd], capture_output=True,
                              text=True, timeout=timeout,
                              cwd=(str(cwd) if cwd else None))
    except subprocess.TimeoutExpired:
        return 124, "", f"命令超时：{' '.join(str(c) for c in cmd)}"
    except OSError as exc:
        return 127, "", f"命令无法执行：{exc}"
    return proc.returncode, proc.stdout, proc.stderr


# ── 构建旗一致性（W268 / rev4）──────────────────────────────────────────────
def find_build_ninja(exe: Path, max_up: int = 4) -> Optional[Path]:
    """从可执行文件往上找 `build.ninja`（构建树根）。

    候选可执行文件在 `<build>/bin/xn_bench` ⇒ 上溯两级即命中 `<build>/build.ninja`。

    @return 命中的路径；找不到 ⇒ None（⇒ 无法核对构建旗 ⇒ 拒绝判定）。
    """
    d = exe.parent
    for _ in range(max_up):
        ninja = d / "build.ninja"
        if ninja.is_file():
            return ninja
        if d.parent == d:
            break
        d = d.parent
    return None


def extract_codegen_flags(ninja: Path, target_hint: str = "xn_bench"
                          ) -> Tuple[Optional[Set[str]], str]:
    """抽出 `build.ninja` 里**与代码生成相关**的编译旗（去重集合）。

    ⚠️ **只取代码生成旗**：`-I` / `-L` / 路径类宏**机器相关** ⇒ 两侧天然不同
       ⇒ 比了就是假红 ⇒ 一律不取。
    ⚠️ **优先取 bench 目标自身的编译块**（`.../xn_bench.dir/...`）：基线树关掉
       了 `XN_BUILD_TESTS` ⇒ 两边的目标集合不同 ⇒ 拿"全部目标的旗并集"去比会
       把无关目标的旗差混进来。取不到 bench 目标时退回"全部旗并集"。

    @return (旗集合 或 None, 取法说明)
    """
    try:
        text = ninja.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None, "读不到"
    picked: Set[str] = set()
    fallback: Set[str] = set()
    hit = False
    for block in re.split(r"\n\s*\n", text):
        out_line = None
        flags_line = None
        for line in block.splitlines():
            if out_line is None and line.startswith("build "):
                out_line = line
            m = RE_NINJA_FLAGS.match(line)
            if m:
                flags_line = m
        if flags_line is None:
            continue
        toks = {t for t in flags_line.group("flags").split()
                if RE_CODEGEN_FLAG.match(t)}
        if not toks:
            continue
        fallback |= toks
        if out_line is not None and target_hint in out_line:
            picked |= toks
            hit = True
    if hit:
        return picked, f"{target_hint} 目标的编译块"
    return fallback, "全部目标旗并集（取不到 bench 目标）"


def compare_build_flags(cand_ninja: Path, base_ninja: Path
                        ) -> Tuple[List[str], List[str]]:
    """**两侧构建旗逐字相同**的前置校验（W268）。

    ⇒ 不一致 ⇒ **rc=4 拒绝判定**（口径不符 ⇒ 既不是判绿也不是判红）。
    ⇒ 这是**防止下次再跑偏**的关键闸门：两侧旗标不一致时，计时差里混着
      "构建旗差"（实测 LTO 单独就能造成 −3.8%~−72.1% 的指令数差）。

    @return (不一致项, 提示项)
    """
    bad: List[str] = []
    notes: List[str] = []
    cand, cand_mode = extract_codegen_flags(cand_ninja)
    base, base_mode = extract_codegen_flags(base_ninja)
    if cand is None or base is None:
        bad.append(f"读不到构建旗（候选 `{cand_ninja}` / 基线 `{base_ninja}`）"
                   "⇒ **无法核对两侧是否同一构型 ⇒ 拒绝判定**")
        return bad, notes
    only_cand = sorted(cand - base)
    only_base = sorted(base - cand)
    if only_cand or only_base:
        bad.append(
            "两侧**构建旗不一致**（代码生成相关）⇒ 差值里混进了『构建旗差』"
            "（实测 LTO 单独就值 −3.8%~−72.1% 的指令数）⇒ **拒绝判定**；"
            f"候选独有：{only_cand or '（无）'}；基线独有：{only_base or '（无）'}"
            f"（候选取法：{cand_mode}；基线取法：{base_mode}）")
    else:
        notes.append("两侧构建旗（代码生成相关）**逐字相同**："
                     + (" ".join(sorted(cand)) or "（无）")
                     + f"（候选取法：{cand_mode}；基线取法：{base_mode}）")
    return bad, notes


# ── 确定性计数器判据（W268 / rev4；D-222 ③ 的落地）──────────────────────────
def _min_counts(series: Sequence[Dict[str, int]]) -> Optional[Dict[str, int]]:
    """一组计数里**逐事件取 min**（与全局"取 min"纪律一致）。

    @return 合并后的计数；空输入 ⇒ None（⇒ 上层判「不可判定」）。
    """
    out: Dict[str, int] = {}
    for one in series:
        for ev, val in one.items():
            if ev not in out or val < out[ev]:
                out[ev] = val
    return out or None


def parse_perf_counts(text: str) -> Dict[str, int]:
    """解析 `perf stat -x,` 的 CSV 输出 → {事件名: 计数}。

    ⚠️ 值形如 `<not counted>` / `<not supported>` ⇒ **该事件数不到** ⇒ 不入表
       （⇒ 上层判为「不可判定」，**不静默当成 0**）。
    """
    counts: Dict[str, int] = {}
    for raw in text.splitlines():
        m = RE_PERF_CSV.match(raw.strip())
        if not m:
            continue
        event = m.group("event").strip()
        if event not in COUNTER_EVENTS:
            continue
        val = m.group("val").strip().replace(" ", "")
        if not val or val.startswith("<"):
            continue
        try:
            counts[event] = int(float(val))
        except ValueError:
            continue
    return counts


def probe_perf(which_fn=shutil.which, run_fn=_run_cmd) -> Tuple[Optional[str], str]:
    """探测 `perf` 是否**真的能数到事件**（不是"perf 在"就当可用）。

    ⚠️ 审计组实测：某些 WSL 上 perf **无法符号化**（缺 libdw/libunwind）⇒
       perf 在但数不出来 ⇒ 计数器判据**不可用** ⇒ 必须报「不可判定」（rc=3），
       **不许**静默跳过、更不许假绿。

    @return (perf 可执行文件路径 或 None, 说明)
    """
    perf = which_fn("perf")
    if not perf:
        return None, "找不到 `perf` 可执行文件"
    rc, out, err = run_fn([perf, "stat", "-x,", "-e", ",".join(COUNTER_EVENTS),
                           "--", "/bin/true"], timeout=120)
    if rc != 0:
        return None, (f"`perf stat` 执行失败（rc={rc}）："
                      f"{(err or out).strip()[:200]}")
    counts = parse_perf_counts(out + "\n" + err)
    if "instructions:u" not in counts:
        return None, ("`perf stat` 的输出里没有可用的 `instructions:u` 计数"
                      "（事件不被支持 / 无法计数）")
    return perf, (f"perf 可用（能数 {', '.join(COUNTER_EVENTS)}；"
                  f"自检计数 instructions={counts.get('instructions:u')})")


def parse_bench_case_status(text: str, case_id: str) -> Optional[str]:
    """从 bench 的文本报告里取指定用例的**状态**（12 列报告的第 12 列）。

    @return 状态字符串（如 "OK"）；找不到 ⇒ None。
    """
    for raw in text.splitlines():
        line = raw.rstrip()
        if not line or line.lstrip().startswith("#"):
            continue
        parts = line.split("|")
        if len(parts) >= 12 and parts[0].strip() == case_id:
            return parts[11].strip()
    return None


def bench_run_complete(text: str, marker: str = "# suites=") -> bool:
    """bench 是否**跑完**（打印了 `marker` 汇总行）。

    ⇒ 汇总行在 ⇒ 报告完整 ⇒ perf 记到的指令数覆盖了整轮运行。

    @param marker 收尾标记：套件跑完是 `# suites=`；`--list` 早退是 `# listed=`
                （`bench/Bench.cpp` 的 `RunBench` 在 `listOnly` 分支打印后者）。
    """
    return any(line.lstrip().startswith(marker) for line in text.splitlines())


def run_counter_once(perf: str, exe: Path, case_id: Optional[str] = None,
                     run_fn=_run_cmd) -> Optional[Dict[str, int]]:
    """跑一次 `perf stat` 包住 `xn_bench`（可带 `--filter <case>`）。

    ⚠️ `--samples 1 --warmup 0`：计数器要的是**单次确定性执行**的指令数；
       bench 自身的预热/多次采样会把指令数放大成"采样数倍"⇒ 不再是可比的量。
    ⚠️ **不以进程返回码为准**：`--filter <id>` 是**子串匹配**（`bench/Bench.cpp`
       对 id **与** name 同时匹配）⇒ 别的套件名里含该 id 时也会被匹配
       （实测：T-10 的名字 `参数扫描(100组xT-01)[待XK]` 含 "T-01"）⇒ 严格模式
       因**那个**套件未测成功而返回 1，**但目标用例本身测成功了** ⇒ 计数有效。
       ⇒ 判据改为：**目标用例的状态行是 `OK`** 且 **bench 跑完了**（有 `# suites=`
       汇总行）⇒ 既不误丢有效计数，也不把"崩在中途"的残缺计数当数。

    @return {事件: 计数}；**跑不完整 / 目标用例非 OK / 数不到 ⇒ None**
        （⇒ 上层判「不可判定」，**不**拿残缺的计数去比）。
    """
    cmd = [perf, "stat", "-x,", "-e", ",".join(COUNTER_EVENTS), "--",
           str(exe), "--samples", "1", "--warmup", "0"]
    if case_id:
        cmd += ["--filter", case_id]
    _rc, out, err = run_fn(cmd, timeout=900)
    if not bench_run_complete(out):
        return None
    if case_id is not None and case_id != NO_SUITE_FILTER:
        if parse_bench_case_status(out, case_id) != "OK":
            return None
    counts = parse_perf_counts(err)              # perf 的 CSV 走 stderr
    if "instructions:u" not in counts:
        counts = parse_perf_counts(out)          # 兜底（部分 perf 版本走 stdout）
    if "instructions:u" not in counts:
        return None
    return counts


def run_startup_once(perf: str, exe: Path, run_fn=_run_cmd
                     ) -> Optional[Dict[str, int]]:
    """跑一次 `perf stat` 包住 `xn_bench --list`（**进程启动**那一趟）。

    ⚠️ **为什么要有这一趟**：`bench/BenchMain.cpp` 的 `main()` 在 `listOnly`
       分支里**先于 `SetupFixture` 返回** ⇒ 这一趟**只含进程启动**（动态链接
       ＋ 参数解析 ＋ 清单打印），**不含夹具** ⇒ ⇒
       **纯夹具开销 = 「只跑夹具那一趟」 − 「这一趟」**。
       （W277 的三段分解用的就是这两趟；此处把它固化成门禁的一部分。）
    ⚠️ **不作为判据量**：判据量是**夹具单跑那一趟的进程总量**（负责人口径：
       「进程总量 − 套件总量」）；进程启动的差只是**诊断**（两侧二进制不同 ⇒
       启动开销本就可能不同，那不是「夹具不对称」）。

    @return {事件: 计数}；跑不完整 / 数不到 ⇒ None。
    """
    cmd = [perf, "stat", "-x,", "-e", ",".join(COUNTER_EVENTS), "--",
           str(exe), "--list"]
    _rc, out, err = run_fn(cmd, timeout=900)
    if not bench_run_complete(out, marker="# listed="):
        return None
    counts = parse_perf_counts(err)
    if "instructions:u" not in counts:
        counts = parse_perf_counts(out)
    if "instructions:u" not in counts:
        return None
    return counts


def run_counter_criterion(exe_cand: Path, exe_base: Path,
                           case_ids: Sequence[str],
                           rounds: int = COUNTER_ROUNDS,
                           which_fn=shutil.which, run_fn=_run_cmd
                           ) -> Dict[str, object]:
    """**确定性计数器判据**（W268）：候选 vs 同场基线的指令数。

    ⇒ 每个用例**逐轮**（`rounds` 轮）各测一次 ⇒ 两侧各自取 min
      （与全局"取 min"纪律一致）；实测同一二进制三轮相对波动 **~1e-6**
      （最坏 ~1e-5，见报告）⇒ 比 15% 阈值低 4~5 个数量级。
    ⇒ 另测**夹具固定开销**（进程级建机/建刀路；两侧**成对交错**、逐轮取 min）
      ⇒ 供**净值**口径（扣减）与**夹具对称性**判据（比对）。
    ⇒ 再测**进程启动开销**（`--list` 早退那一趟）⇒ 诊断「纯夹具开销」。

    @return 计数器判据的结果字典（见 `compare_counters`）。
    """
    msgs: List[str] = []
    perf, why = probe_perf(which_fn=which_fn, run_fn=run_fn)
    if perf is None:
        return {"available": False,
                "msgs": [f"计数器判据**不可用**：{why}"]}
    msgs.append(f"计数器判据：{why}；事件 {', '.join(COUNTER_EVENTS)}；"
                f"每个用例各跑 {max(1, rounds)} 轮（逐轮取 min）")
    # ── 夹具固定开销（两侧**成对交错**测，逐轮取 min）────────────────────────
    # ⚠️ **为什么成对交错**：机器上常有多组并发构建 ⇒ 指令计数会带**系统性负载
    #    偏移**（W277 实测约 +2,270，两侧同量）⇒ 两侧必须**同一批次**测，
    #    且轮内次序交替 ⇒ 序差被抵消 ⇒ 剩下的差只含代码差。
    ov_c_series: List[Dict[str, int]] = []
    ov_b_series: List[Dict[str, int]] = []
    st_c_series: List[Dict[str, int]] = []
    st_b_series: List[Dict[str, int]] = []
    for i in range(max(1, rounds)):
        order = [(exe_cand, ov_c_series, st_c_series),
                 (exe_base, ov_b_series, st_b_series)]
        if i % 2 == 1:
            order.reverse()                    # 轮内次序交替 ⇒ 抵消批内序差
        for exe, ov_bucket, st_bucket in order:
            r = run_counter_once(perf, exe, NO_SUITE_FILTER, run_fn=run_fn)
            if r is not None:
                ov_bucket.append(r)
            s = run_startup_once(perf, exe, run_fn=run_fn)
            if s is not None:
                st_bucket.append(s)
    ov_cand = _min_counts(ov_c_series)
    ov_base = _min_counts(ov_b_series)
    if ov_cand is None or ov_base is None:
        return {"available": False,
                "msgs": msgs + ["计数器判据**不可用**：夹具固定开销测不到"
                                "（bench 未跑完 / 数不到事件）"]}
    st_cand = _min_counts(st_c_series)
    st_base = _min_counts(st_b_series)
    o_c = ov_cand.get("instructions:u", 0)
    o_b = ov_base.get("instructions:u", 0)
    msgs.append(f"计数器判据：**夹具固定开销**（只跑夹具、不跑套件那一趟的"
                f"进程总量；两侧成对交错 {max(1, rounds)} 轮，逐轮取 min）"
                f"基线 {o_b} → 候选 {o_c} 条指令"
                f"（{(o_c - o_b) / o_b * 100:+.1f}%）"
                f"—— **判据量**（见「夹具对称性」判据）")
    cand: Dict[str, List[Dict[str, int]]] = {}
    base: Dict[str, List[Dict[str, int]]] = {}
    for cid in case_ids:
        c_list: List[Dict[str, int]] = []
        b_list: List[Dict[str, int]] = []
        for _ in range(max(1, rounds)):
            c = run_counter_once(perf, exe_cand, cid, run_fn=run_fn)
            b = run_counter_once(perf, exe_base, cid, run_fn=run_fn)
            if c is not None:
                c_list.append(c)
            if b is not None:
                b_list.append(b)
        if c_list:
            cand[cid] = c_list
        if b_list:
            base[cid] = b_list
    return {"available": True, "cand": cand, "base": base,
            "overhead": {"cand": ov_cand, "base": ov_base},
            "startup": {"cand": st_cand, "base": st_base},
            "msgs": msgs}


def compare_counters(res: Dict[str, object]
                     ) -> Tuple[List[str], List[str], List[str]]:
    """比对**指令数**（主判据；确定性、负载无关）。

    ⚠️ **判据用净值**（= 进程总量 − 夹具固定开销）：
       ① **计时判据只计套件函数本身**（`bench/Bench.cpp` 的 `TimeOnce` 只包住
          `s.fn`）⇒ 计数器若用进程总量，两条判据的**口径就不一样**；
       ② 台账（23 篇 D-236）的逐用例指令数也是这个口径（K-06：指令 −2.76%／
          分支 ＋7.72%；实测净口径给出 ＋1.84%／＋0.005%，同量级）；
       ③ 进程总量会把**夹具（引擎建机/建刀路路径）的变化记到用例头上**：
          实测候选 vs 同场基线的夹具开销 11,347,877 vs 6,485,097 条指令
          （**＋74.9%**）⇒ K-06 的进程总量差 ＋41.2%，而**用例自身只差 ＋1.84%**
          ⇒ ⇒ 用净值 ⇒ **更灵敏**（不是放宽判据）。
    ⚠️ 判红只看**指令数**；**分支数只作诊断**（分支变多不等于变慢）。

    @return (违规表, 提示表, 不可判定表)
    """
    viols: List[str] = []
    notes: List[str] = []
    undet: List[str] = []
    cand = res.get("cand") or {}
    base = res.get("base") or {}
    ov = res.get("overhead") or {}
    ov_c = ov.get("cand") or {}
    ov_b = ov.get("base") or {}
    # ⚠️ 用净值的前提是**两侧的夹具开销都测到了**（"键在表里"，不是"值非零"：
    #    基线侧的夹具开销理论上可以为 0）。
    use_net = ("instructions:u" in ov_c) and ("instructions:u" in ov_b)
    for cid in sorted(set(cand) | set(base)):
        cl = cand.get(cid) or []
        bl = base.get(cid) or []
        if not cl or not bl:
            undet.append(f"用例 `{cid}` 的指令计数缺失（候选 {len(cl)} 轮 / "
                         f"基线 {len(bl)} 轮）⇒ **不可判定**")
            continue
        c_raw = min(x.get("instructions:u", 0) for x in cl)
        b_raw = min(x.get("instructions:u", 0) for x in bl)
        c_br_raw = min((x.get("branches:u", 0) for x in cl), default=0)
        b_br_raw = min((x.get("branches:u", 0) for x in bl), default=0)
        if use_net:
            c_instr = c_raw - ov_c.get("instructions:u", 0)
            b_instr = b_raw - ov_b.get("instructions:u", 0)
            c_br = c_br_raw - ov_c.get("branches:u", 0)
            b_br = b_br_raw - ov_b.get("branches:u", 0)
        else:
            c_instr, b_instr = c_raw, b_raw
            c_br, b_br = c_br_raw, b_br_raw
        if c_instr <= 0 or b_instr <= 0:
            undet.append(f"用例 `{cid}` 的净指令数非法（候选 {c_instr} / "
                         f"基线 {b_instr}）⇒ **不可判定**")
            continue
        ratio = (c_instr - b_instr) / b_instr
        raw_ratio = ((c_raw - b_raw) / b_raw) if b_raw > 0 else 0.0
        br = ""
        if c_br > 0 and b_br > 0:
            br = f"；分支 {(c_br - b_br) / b_br * 100:+.1f}%（诊断，不判红）"
        extra = f"；进程总量 {raw_ratio * 100:+.1f}%（含夹具，仅诊断）" if use_net else ""
        if ratio > REGRESSION_RATIO:
            viols.append(
                f"用例 `{cid}` **指令数回退** {ratio * 100:.1f}%"
                f"（基线 {b_instr} → 候选 {c_instr} 条指令，**已扣夹具开销**），超过 "
                f"{REGRESSION_RATIO * 100:.0f}% 阈值"
                f"（确定性计数器判据：负载无关、可重复）{br}{extra}")
        else:
            notes.append(f"用例 `{cid}` 指令数 {ratio * 100:+.2f}%"
                         f"（基线 {b_instr} → 候选 {c_instr}，已扣夹具开销）{br}{extra}")
    return viols, notes, undet


def compare_fixture_symmetry(res: Dict[str, object],
                             baseline: Optional[Dict[str, object]] = None,
                             cand_tier: str = FIXTURE_SIZE_TIER
                             ) -> Tuple[List[str], List[str], List[str]]:
    """**共享路径成本差**判据（W278 / rev5）：夹具开销相对基线上涨 ⇒ **必须归因记账**。

    ⚠️ **判据的形态与方向（负责人裁决 D-266，这一条最要紧）**：
       **净值口径的前提是「每侧各减各的夹具」** ⇒ **夹具不对称不会使净值判据
       失效**（净值对夹具差异是**无偏**的）⇒ ⇒ 本判据**不是**「量具失效」，
       也**不是**「不得宣称绿 ＝ 无回退」。
       ⇒ 它揭示的是一条**有信息量的产品事实**：夹具走的是**产品代码路径**
       （引擎建机/建刀路/写入门）⇒ 两侧该路径的成本差 ＝ **共享路径成本差**
       ⇒ 那是**真实的产品成本变化**，只是**其中落在夹具侧的那一部分**不被任何
       被测套件覆盖 ⇒ ⇒ 不单独判它，它就永远不被任何门禁看见。
       ⇒ 违规文案**必须**写明「本条不是产品变慢、净值判据仍然有效」。
    ⚠️ **只判「上涨」**：盲区是「**被净值藏起来的产品成本增加**」⇒ 夹具**变轻**
       不构成盲区 ⇒ 只作提示，不判红。
    ⚠️ **阈值 0.15 ＝ 与主判据同口径**（`FIXTURE_ASYMMETRY_RATIO`）：共享路径
       **也是产品代码** ⇒ 对它用**更宽**的门槛＝凭空开出一个比主判据还宽的盲区。
    ⚠️ **旧基线兼容**：基线 JSON 的 `fixture_overhead` 是**可选**字段 ⇒ 缺失时
       **该项 SKIP 并说明原因**（**绝不**按 0 判定、也**绝不**静默）。

    @param res 计数器判据的结果字典（`overhead` / `startup` 段）。
    @param baseline 基线 JSON（可选字段 `fixture_overhead` ⇒ 交叉核对）。
    @param cand_tier 本次夹具单跑那一趟的规模档（默认 medium）。
    @return (违规表, 提示表, 不可判定表)
    """
    viols: List[str] = []
    notes: List[str] = []
    undet: List[str] = []
    ov = res.get("overhead") or {}
    ov_c = ov.get("cand") or {}
    ov_b = ov.get("base") or {}
    if "instructions:u" not in ov_c or "instructions:u" not in ov_b:
        undet.append("夹具对称性判据**不可判定**：夹具开销（只跑夹具、不跑套件"
                     "那一趟的进程总量）没测到 ⇒ 无法核对两侧量具是否同构")
        return viols, notes, undet
    f_c = int(ov_c.get("instructions:u", 0))
    f_b = int(ov_b.get("instructions:u", 0))
    if f_c <= 0 or f_b <= 0:
        undet.append(f"夹具对称性判据**不可判定**：夹具开销非法"
                     f"（候选 {f_c} / 基线 {f_b} 条指令）")
        return viols, notes, undet

    # ── 诊断：把「进程启动」从「夹具单跑总量」里剥出来（不改判据量）────────
    st = res.get("startup") or {}
    st_c = (st.get("cand") or {}).get("instructions:u")
    st_b = (st.get("base") or {}).get("instructions:u")
    if st_c is not None and st_b is not None:
        pure_c = f_c - int(st_c)
        pure_b = f_b - int(st_b)
        notes.append(f"诊断：进程启动开销（`--list` 早退那一趟）"
                     f"基线 {int(st_b)} → 候选 {int(st_c)} 条指令；"
                     f"纯夹具开销（夹具单跑总量 − 进程启动）"
                     f"基线 {pure_b} → 候选 {pure_c} 条指令")

    ratio = (f_c - f_b) / f_b
    if ratio > FIXTURE_ASYMMETRY_RATIO:
        viols.append(
            f"**共享路径成本差超阈值**（这是**产品代码**的成本变化，**不是**"
            f"「产品变慢」的结论，也**不是**「净值判据失效」的结论——净值口径"
            f"**每侧各减各的夹具**、对夹具差异**无偏** ⇒ **仍然有效**）：夹具开销"
            f"（只跑夹具、不跑套件那一趟的进程总量）相对基线 {ratio * 100:+.1f}%"
            f"（基线 {f_b} → 候选 {f_c} 条指令），超过 "
            f"{FIXTURE_ASYMMETRY_RATIO * 100:.0f}% 阈值 ⇒ ⇒ 夹具走的是**产品路径**"
            f"（引擎建机/建刀路/写入门）⇒ ⇒ **有一条产品成本变化，其中落在夹具侧"
            f"的那一部分不被任何被测套件覆盖** ⇒ ⇒ 它会被净值口径整个吃掉、"
            f"**不落到任何套件头上** ⇒ ⇒ **必须归因并记账**"
            f"（处置：归因该差并写入台账；或刷新基线使两侧共享路径同构）")
    else:
        notes.append(f"共享路径成本差相对基线 {ratio * 100:+.2f}%"
                     f"（基线 {f_b} → 候选 {f_c} 条指令），未超 "
                     f"{FIXTURE_ASYMMETRY_RATIO * 100:.0f}% 阈值 ⇒ "
                     f"两侧共享路径同构 ⇒ 无未被套件覆盖的产品成本变化")

    # ── 与基线 JSON 记录的夹具开销**交叉核对**（旧基线缺该字段 ⇒ SKIP）─────
    fx = (baseline or {}).get("fixture_overhead")
    if not isinstance(fx, dict) or not isinstance(fx.get("instructions"), (int, float)):
        notes.append("基线记录值交叉核对：基线 JSON **没有**"
                     "`fixture_overhead` 字段（旧格式基线）⇒ **该项 SKIP**"
                     "（**不按 0 判定**；同场基线二进制那一路的比对仍然有效）")
        return viols, notes, undet
    b_instr = float(fx.get("instructions"))
    tier = str(fx.get("size_tier", ""))
    if tier and cand_tier and tier != cand_tier:
        notes.append(f"基线记录值交叉核对：基线记录的规模档 `{tier}` "
                     f"≠ 本次 `{cand_tier}` ⇒ **不可比 ⇒ 该项 SKIP**")
    elif b_instr <= 0:
        notes.append(f"基线记录值交叉核对：基线记录的夹具开销非法"
                     f"（{b_instr}）⇒ **该项 SKIP**")
    else:
        r2 = (f_c - b_instr) / b_instr
        if r2 > FIXTURE_ASYMMETRY_RATIO:
            viols.append(
                f"**共享路径成本差超阈值**（对基线 JSON 记录的夹具开销；这是"
                f"**产品代码**的成本变化，**不是**「产品变慢」或「净值判据失效」"
                f"的结论）：候选夹具开销 {f_c} 条指令 vs "
                f"基线记录 {int(b_instr)} 条指令（{r2 * 100:+.1f}%），超过 "
                f"{FIXTURE_ASYMMETRY_RATIO * 100:.0f}% 阈值 ⇒ ⇒ "
                f"**有一条产品成本变化未被任何被测套件覆盖，必须归因并记账**"
                f"（处置：归因该差并写入台账；或刷新基线）")
        else:
            notes.append(f"基线记录值交叉核对：候选夹具开销 {f_c} vs "
                         f"基线记录 {int(b_instr)} 条指令（{r2 * 100:+.2f}%），"
                         f"未超 {FIXTURE_ASYMMETRY_RATIO * 100:.0f}% 阈值")
    return viols, notes, undet


def suite_overhead_totals(res: Dict[str, object]
                           ) -> Tuple[Optional[int], Optional[int]]:
    """**套件开销**合计（净值口径的分子逐用例求和）：(候选, 基线)。

    逐用例净指令数 ＝ 该用例的进程总量 − **该侧自己的**夹具开销
    ⇒ 两侧各自减各自的 ⇒ 合计即两侧的「套件开销」总量。
    ⚠️ 这是**诊断量**（逐用例判据仍以 `compare_counters` 为准）。

    @return (候选合计, 基线合计)；夹具开销缺 ⇒ (None, None)。
    """
    cand = res.get("cand") or {}
    base = res.get("base") or {}
    ov = res.get("overhead") or {}
    ov_c = (ov.get("cand") or {}).get("instructions:u")
    ov_b = (ov.get("base") or {}).get("instructions:u")
    if ov_c is None or ov_b is None:
        return None, None
    tot_c = 0
    tot_b = 0
    for cid in sorted(set(cand) | set(base)):
        cl = cand.get(cid) or []
        bl = base.get(cid) or []
        if not cl or not bl:
            continue
        c_raw = min(x.get("instructions:u", 0) for x in cl)
        b_raw = min(x.get("instructions:u", 0) for x in bl)
        tot_c += c_raw - ov_c
        tot_b += b_raw - ov_b
    return tot_c, tot_b


def measure_fixture_overhead(exe: Path, which_fn=shutil.which, run_fn=_run_cmd
                             ) -> Tuple[Optional[Dict[str, object]], List[str]]:
    """量一次**夹具开销**（写基线用）：只跑夹具、不跑套件那一趟的进程总量。

    ⚠️ perf 不可用 ⇒ 返回 None（⇒ 基线**不写** `fixture_overhead` 字段 ⇒
       基线仍是合法旧格式 ⇒ 门禁对该项 **SKIP**，**不按 0 判定**）。

    @return (夹具开销字典 或 None, 过程消息)
    """
    perf, why = probe_perf(which_fn=which_fn, run_fn=run_fn)
    if perf is None:
        return None, [f"夹具开销**不可测**（{why}）⇒ 基线不记 `fixture_overhead` "
                      f"字段（该判据对新基线 SKIP）"]
    counts = run_counter_once(perf, exe, NO_SUITE_FILTER, run_fn=run_fn)
    if counts is None:
        return None, ["夹具开销**不可测**（bench 未跑完 / 数不到事件）⇒ "
                      "基线不记 `fixture_overhead` 字段"]
    out: Dict[str, object] = {
        "instructions": int(counts.get("instructions:u", 0)),
        "branches": int(counts.get("branches:u", 0)),
        "size_tier": FIXTURE_SIZE_TIER,
    }
    st = run_startup_once(perf, exe, run_fn=run_fn)
    if st is not None:
        out["startup_instructions"] = int(st.get("instructions:u", 0))
    return out, [f"基线已记夹具开销：{out['instructions']} 条指令"
                 f"（规模档 {FIXTURE_SIZE_TIER}）"]


# ── 同场基线（rev3 / L1）──────────────────────────────────────────────────────
def _extract_tar(tar_path: Path, dest: Path) -> None:
    """解包 `git archive` 产出的 tar（拒绝绝对路径与越界路径）。"""
    dest.mkdir(parents=True, exist_ok=True)
    with tarfile.open(str(tar_path), "r:*") as tf:
        members = []
        for m in tf.getmembers():
            name = m.name.replace("\\", "/")
            if name.startswith("/") or ".." in Path(name).parts:
                raise ValueError(f"归档成员路径非法：{m.name}")
            members.append(m)
        try:
            tf.extractall(str(dest), members=members, filter="data")
        except TypeError:                        # Python < 3.12 无 filter 参数
            tf.extractall(str(dest), members=members)


def ensure_baseline_binary(root: Path, commit: str, cache_root: Path,
                           build_type: str = "Release",
                           extra_args: Sequence[str] = (),
                           jobs: int = 8,
                           build_timeout: int = 3600,
                           which_fn=shutil.which,
                           run_fn=_run_cmd) -> Tuple[Optional[Path], List[str]]:
    """按 commit 取得（必要时重建）基线 `xn_bench`。

    缓存布局：`build/wave/g6cache/<commit>/{src,build}` ＋ 戳记
    `gate-stamp.json`（记录 commit/构型/cmake 参数 ⇒ 参数变了就重建）。

    @return (基线可执行文件路径 或 None, 过程消息)
    """
    msgs: List[str] = []
    git = which_fn("git")
    if not git:
        msgs.append("同场基线不可用：本机找不到 `git` ⇒ 无法按 commit 重建基线")
        return None, msgs
    cmake = which_fn("cmake")
    if not cmake:
        msgs.append("同场基线不可用：本机找不到 `cmake` ⇒ 无法重建基线")
        return None, msgs

    cdir = cache_root / commit
    exe = cdir / "build" / "bin" / "xn_bench"
    stamp = cdir / "gate-stamp.json"
    want = {"commit": commit, "build_type": build_type,
            "cmake_args": list(extra_args)}
    if exe.is_file() and stamp.is_file():
        try:
            got = json.loads(stamp.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            got = None
        if isinstance(got, dict) and all(got.get(k) == v for k, v in want.items()):
            msgs.append(f"同场基线构建：**缓存命中**（复用 {exe}，耗时 0.0 s）")
            return exe, msgs
        msgs.append("同场基线构建：缓存存在但戳记不匹配（构型/cmake 参数变了）⇒ 重建")
    else:
        msgs.append("同场基线构建：**缓存未命中** ⇒ 现场重建")

    t0 = time.time()
    tar_path = cdir / "archive.tar"
    try:
        rc, _out, err = run_fn([git, "-C", str(root), "cat-file", "-e",
                                f"{commit}^{{commit}}"])
        if rc != 0:
            msgs.append(f"同场基线不可用：仓库里没有提交 `{commit}`"
                        f"（git cat-file rc={rc}：{err.strip()[:160]}）")
            return None, msgs
        src = cdir / "src"
        bdir = cdir / "build"
        shutil.rmtree(src, ignore_errors=True)
        shutil.rmtree(bdir, ignore_errors=True)
        src.mkdir(parents=True, exist_ok=True)
        rc, _out, err = run_fn([git, "-C", str(root), "archive", "--format=tar",
                                f"--output={tar_path}", commit])
        if rc != 0:
            msgs.append(f"同场基线不可用：`git archive {commit}` 失败"
                        f"（rc={rc}：{err.strip()[:160]}）")
            return None, msgs
        try:
            _extract_tar(tar_path, src)
        except (OSError, ValueError, tarfile.TarError) as exc:
            msgs.append(f"同场基线不可用：解包 `{commit}` 失败：{exc}")
            return None, msgs

        gen = ["-G", "Ninja"] if which_fn("ninja") else []
        cfg = ([cmake, "-S", str(src), "-B", str(bdir)] + gen
               + [f"-DCMAKE_BUILD_TYPE={build_type}"] + list(extra_args))
        rc, _out, err = run_fn(cfg, timeout=build_timeout)
        if rc != 0:
            msgs.append(f"同场基线不可用：cmake 配置失败（rc={rc}："
                        f"{err.strip()[-300:]}）")
            return None, msgs
        rc, _out, err = run_fn([cmake, "--build", str(bdir), "-j", str(jobs)],
                               timeout=build_timeout)
        if rc != 0:
            msgs.append(f"同场基线不可用：cmake 构建失败（rc={rc}："
                        f"{err.strip()[-300:]}）")
            return None, msgs
        if not exe.is_file():
            msgs.append("同场基线不可用：构建返回成功但找不到 "
                        f"`{exe}` ⇒ 构型可能没开 `XN_BUILD_BENCH`")
            return None, msgs
        elapsed = time.time() - t0
        try:
            stamp.write_text(json.dumps(
                {**want, "built_at": datetime.datetime.now().isoformat(timespec="seconds"),
                 "elapsed_s": round(elapsed, 3)},
                ensure_ascii=False, indent=2, sort_keys=True) + "\n",
                encoding="utf-8")
        except OSError as exc:
            msgs.append(f"同场基线：构建成功但写戳记失败（{exc}）"
                        "⇒ 下次会重建（不影响本次判定）")
        msgs.append(f"同场基线构建：**缓存未命中** ⇒ 现场重建完成，"
                    f"耗时 {elapsed:.1f} s")
        return exe, msgs
    finally:
        try:
            tar_path.unlink()
        except OSError:
            pass


def acquire_same_session(root: Path, baseline: Dict[str, object],
                          commit: Optional[str],
                          cache_root: Path,
                          build_type: str = "Release",
                          extra_args: Sequence[str] = DEFAULT_BASELINE_CMAKE_ARGS,
                          jobs: int = 8,
                          build_timeout: int = 3600,
                          which_fn=shutil.which,
                          run_fn=_run_cmd,
                          system_fn=platform.system) -> Tuple[Optional[Dict[str, object]],
                                                             List[str]]:
    """取得**同场基线**（重建并在本场跑一遍）。

    @return (同场基线字典 或 None, 过程消息)
    """
    msgs: List[str] = []
    if system_fn() == "Windows":
        msgs.append("同场基线不可用：当前不是 WSL（宿主 Windows 无 C++ 工具链）"
                    "⇒ **机器态不可比，本次判定基于历史 JSON**")
        return None, msgs
    if not commit:
        msgs.append("同场基线不可用：基线 JSON 没有 `commit` 字段"
                    "（旧格式基线）⇒ **机器态不可比，本次判定基于历史 JSON**")
        return None, msgs
    msgs.append(f"同场基线锚点：commit={commit}（缓存根 {cache_root}）")
    exe, bmsgs = ensure_baseline_binary(root, commit, cache_root,
                                        build_type=build_type,
                                        extra_args=extra_args, jobs=jobs,
                                        build_timeout=build_timeout,
                                        which_fn=which_fn, run_fn=run_fn)
    msgs.extend(bmsgs)
    if exe is None:
        msgs.append("⇒ **机器态不可比，本次判定基于历史 JSON**"
                    "（历史数字与本次机器态不同 ⇒ 该判定只能作参考）")
        return None, msgs
    return {"exe": exe, "commit": commit}, msgs


def probe_xk_linkage(exe: Path, which_fn=shutil.which) -> Optional[bool]:
    """探测二进制是否链了 XK（静态库 ⇒ `ldd` 看不见 ⇒ 用 `nm` 找符号）。

    @return True=链了 XK / False=没链 / None=探测不了
    """
    nm = which_fn("nm")
    if not nm or not exe.is_file():
        return None
    rc, out, _err = _run_cmd([nm, "-C", "--defined-only", str(exe)], timeout=300)
    if rc != 0:
        rc, out, _err = _run_cmd([nm, "-C", str(exe)], timeout=300)
        if rc != 0:
            return None
    for line in out.splitlines():
        if "xk::" in line or "xk_core" in line or "XK::" in line:
            return True
    return False


# ── 自测（自造数据端到端）────────────────────────────────────────────────────
def _write_fake_bench(path: Path, report_text: str) -> Path:
    """造一个假的 `xn_bench`（shell 脚本），用于端到端自测。"""
    path.write_text("#!/bin/sh\ncat <<'XNEOF'\n" + report_text +
                    "\nXNEOF\n", encoding="utf-8")
    try:
        path.chmod(0o755)
    except OSError:
        pass
    return path


def selftest(verbose: bool = True) -> int:
    """用自造 bench 输出做端到端自测（**非真实 xn_bench**）。"""
    import builtins
    failed = 0
    total = 0
    _real_print = builtins.print

    def _counting_print(*args: object, **kwargs: object) -> None:
        """局部遮蔽 `print`：**自动统计检查项数**（加/减检查项都不会漏数）。"""
        nonlocal total
        text = " ".join(str(a) for a in args)
        if text.startswith("[selftest] ok   ") or text.startswith("[selftest] FAIL "):
            total += 1
        _real_print(*args, **kwargs)

    print = _counting_print                    # noqa: A001 - 局部遮蔽（统计用）
    base_path = FIXTURES / "baseline.json"
    if not base_path.is_file():
        print(f"[selftest] FAIL 缺少自造基线 {base_path}")
        return 1
    baseline = load_baseline(base_path)

    def check(name: str, expect_pass: bool, reports: Sequence[BenchReport]
              ) -> None:
        nonlocal failed
        merged = merge_reports(reports)
        viols, _notes, _undet = compare(baseline, merged)
        ok = not viols
        if ok != expect_pass:
            failed += 1
            print(f"[selftest] FAIL {name}：期望 "
                  f"{'通过' if expect_pass else '判红'}，实得 "
                  f"{'通过' if ok else '判红'}；违规：{viols[:2]}")
        elif verbose:
            print(f"[selftest] ok   {name}"
                  + (f"（{len(viols)} 条违规）" if viols else ""))

    ok_rep = parse_bench_output_text((FIXTURES / "report-ok.txt").read_text(
        encoding="utf-8"))
    slow_rep = parse_bench_output_text((FIXTURES / "report-slow.txt").read_text(
        encoding="utf-8"))
    miss_rep = parse_bench_output_text((FIXTURES / "report-missing.txt")
                                       .read_text(encoding="utf-8"))
    json_rep = parse_bench_output_text((FIXTURES / "report.json").read_text(
        encoding="utf-8"))

    check("与基线一致的报告 → 通过", True, [ok_rep])
    check("JSON 形态的报告 → 通过", True, [json_rep])
    check("某用例回退 20% → 判红", False, [slow_rep])
    check("基线用例消失 → 判红", False, [miss_rep])
    # **取 min 而非取末次**：先快后慢两轮，取 min 后仍应通过。
    # 若实现取"最后一次"，这里会误判红——这正是该自测要卡的回归。
    check("多轮采样取 min（慢轮不得污染结果）→ 通过", True,
          [ok_rep, slow_rep])

    # ── rev2（D-68）：CPU 时间主判据 + 采样下限 ──────────────────────────────
    cpu_base_path = FIXTURES / "baseline-cpu.json"
    if not cpu_base_path.is_file():
        print(f"[selftest] FAIL 缺少自造 CPU 基线 {cpu_base_path}")
        return 1
    cpu_base = load_baseline(cpu_base_path)
    cpu_ok = parse_bench_output_text((FIXTURES / "report-ok-cpu.txt").read_text(
        encoding="utf-8"))
    cpu_slow = parse_bench_output_text((FIXTURES / "report-slow-cpu.txt").read_text(
        encoding="utf-8"))
    cpu_busy = parse_bench_output_text((FIXTURES / "report-busy-cpu.txt").read_text(
        encoding="utf-8"))

    def check_cpu(name: str, expect_red: bool, rep: BenchReport,
                  criterion: str = "both") -> None:
        nonlocal failed
        viols, _notes, undet = compare(cpu_base, rep, criterion)
        ok = not viols
        if ok == expect_red:
            failed += 1
            print(f"[selftest] FAIL {name}：期望 "
                  f"{'判红' if expect_red else '通过'}，实得 "
                  f"{'判红' if viols else '通过'}；违规：{viols[:2]}")
        elif verbose:
            print(f"[selftest] ok   {name}"
                  + (f"（{len(viols)} 条违规）" if viols else ""))

    check_cpu("CPU 格式：与基线一致 → 通过", False, cpu_ok)
    check_cpu("CPU 格式：wall 与 CPU 同时回退 → 判红", True, cpu_slow)
    check_cpu("**争抢噪声**（只有 wall 回退、CPU 未回退）→ 通过（CPU 主判据）",
              False, cpu_busy)
    check_cpu("**争抢噪声**在 wall 单判据下 → 判红（对照实验：更严）",
              True, cpu_busy, criterion="wall")

    # 采样下限：5 次采样 ⇒ 不可判定（不是判绿，也不是判红）
    few = parse_bench_output_text((FIXTURES / "report-ok-cpu.txt").read_text(
        encoding="utf-8"))
    few.meta["samples"] = "5"
    bad, _notes = check_floor(cpu_base, few, rounds=1)
    if not bad:
        failed += 1
        print("[selftest] FAIL 采样下限：5 次采样本应判为不可判定")
    elif verbose:
        print(f"[selftest] ok   采样下限（{bad[0][:40]}…）")

    # 采样下限的反面：11 次采样 ⇒ 可判定
    ok11, _notes = check_floor(cpu_base, cpu_ok, rounds=1)
    if ok11:
        failed += 1
        print("[selftest] FAIL 采样下限：11 次采样本应可判定")
    elif verbose:
        print("[selftest] ok   采样下限（11 次采样 ⇒ 可判定）")

    # ── rev3（W217 / L0）：口径记账 ──────────────────────────────────────────
    # 基线口径 11 样本/轮 × 3 轮 = 33 有效样本（与真实基线同口径）
    base33: Dict[str, object] = dict(cpu_base)
    base33["repeat"] = "3"
    base33["samples_total"] = "33"

    one_round = parse_bench_output_text((FIXTURES / "report-ok-cpu.txt").read_text(
        encoding="utf-8"))
    one_round.meta["rounds"] = "1"
    pbad, _pnotes = check_protocol(base33, one_round)
    if not pbad:
        failed += 1
        print("[selftest] FAIL 口径核对：1 轮 11 样本 vs 基线 33 样本应判口径不符")
    elif verbose:
        print(f"[selftest] ok   口径核对（1×11 vs 33 ⇒ 拒绝判定：{pbad[0][:60]}…）")

    three_round = parse_bench_output_text((FIXTURES / "report-ok-cpu.txt").read_text(
        encoding="utf-8"))
    three_round.meta["rounds"] = "3"
    pbad2, _pnotes2 = check_protocol(base33, three_round)
    if pbad2:
        failed += 1
        print(f"[selftest] FAIL 口径核对：3 轮 × 11 样本 vs 基线 33 样本应判口径一致，"
              f"实得拒绝：{pbad2[:1]}")
    elif verbose:
        print("[selftest] ok   口径核对（3×11 == 33 ⇒ 口径一致，可判定）")

    # ── rev3（W217 / L1）：同场基线对照 ──────────────────────────────────────
    # 阴性对照：候选 == 同场基线 ⇒ 绿且幅度 ≈ 0（证明新口径不产生假红）
    same_base = baseline_payload(cpu_ok, created="2026-10-22", repeat=1)
    viols_same, _n, undet_same = compare(same_base, cpu_ok)
    max_ratio = 0.0
    for _cid, wall, cpu in case_ratios(same_base, cpu_ok):
        max_ratio = max(max_ratio, abs(wall), abs(cpu or 0.0))
    if viols_same or undet_same or max_ratio > 1e-9:
        failed += 1
        print(f"[selftest] FAIL 同场基线阴性对照：候选==基线应绿且幅度≈0，"
              f"实得违规 {viols_same[:2]} / 幅度 {max_ratio}")
    elif verbose:
        print("[selftest] ok   同场基线阴性对照（候选==基线 ⇒ 绿，幅度≈0）")

    # 阳性对照：候选比同场基线慢 20% ⇒ 红
    viols_slow, _n2, _u2 = compare(same_base, cpu_slow)
    if not viols_slow:
        failed += 1
        print("[selftest] FAIL 同场基线阳性对照：候选慢 20% 应判红")
    elif verbose:
        print(f"[selftest] ok   同场基线阳性对照（候选慢 20% ⇒ 判红："
              f"{viols_slow[0][:60]}…）")

    # 降级路径：无 git / 无该提交 / 构建失败 ⇒ 返回 None + 响亮消息，不崩
    def _fake_which_none(_prog: str) -> Optional[str]:
        return None
    exe_none, msgs_none = ensure_baseline_binary(
        ROOT, "deadbee", DEFAULT_CACHE_ROOT, which_fn=_fake_which_none)
    if exe_none is not None or not any("找不到 `git`" in m for m in msgs_none):
        failed += 1
        print(f"[selftest] FAIL 降级路径（无 git）：应返回 None + 响亮消息，"
              f"实得 {exe_none} / {msgs_none}")
    elif verbose:
        print("[selftest] ok   降级路径（无 git ⇒ 响亮告警 + 继续）")

    def _fake_run_fail(cmd: Sequence[str], timeout: Optional[int] = None,
                       cwd: Optional[Path] = None) -> Tuple[int, str, str]:
        return 1, "", "合成故障：命令失败"

    exe_fail, msgs_fail = ensure_baseline_binary(
        ROOT, "deadbee", DEFAULT_CACHE_ROOT, which_fn=lambda p: "/usr/bin/" + p,
        run_fn=_fake_run_fail)
    if exe_fail is not None or not any("同场基线不可用" in m for m in msgs_fail):
        failed += 1
        print(f"[selftest] FAIL 降级路径（构建失败）：应返回 None + 响亮消息，"
              f"实得 {exe_fail} / {msgs_fail}")
    elif verbose:
        print("[selftest] ok   降级路径（构建失败 ⇒ 响亮告警 + 继续）")

    # 降级路径：不在 WSL（宿主 Windows 无 C++ 工具链）⇒ 响亮告警 + 继续
    acquired_ws, msgs_ws = acquire_same_session(
        ROOT, {"commit": "d32d249"}, "d32d249", DEFAULT_CACHE_ROOT,
        system_fn=lambda: "Windows")
    if acquired_ws is not None or not any("不是 WSL" in m for m in msgs_ws):
        failed += 1
        print(f"[selftest] FAIL 降级路径（无 WSL）：应返回 None + 响亮消息，"
              f"实得 {acquired_ws} / {msgs_ws}")
    elif verbose:
        print("[selftest] ok   降级路径（无 WSL ⇒ 响亮告警 + 继续）")

    # 同场交错机制：warm-up 轮**不计入**轮数；两侧各得 `repeat` 轮
    with tempfile.TemporaryDirectory(prefix="benchgate-pair-") as tmpdir:
        tmp = Path(tmpdir)

        def _fake_report(wall: float, cpu: float) -> str:
            return ("# XN bench report v1\n"
                    "# build_type : Release\n"
                    "# compiler   : synthetic-fixture\n"
                    "# cpu_model  : synthetic-fixture\n"
                    "# cpu_cores  : 8\n"
                    "# samples    : 11\n"
                    "# aggregate  : min\n"
                    "# load1      : 1.00\n"
                    "# columns    : id|name|metric|target|wall_min_ms|wall_median_ms"
                    "|wall_max_ms|cpu_min_ms|cpu_median_ms|cpu_max_ms|samples|status\n"
                    f"T-01|轮廓(1000点)|ms|< 1 s|{wall:.3f}|{wall:.3f}|{wall:.3f}|"
                    f"{cpu:.3f}|{cpu:.3f}|{cpu:.3f}|11|OK\n")

        exe_a = _write_fake_bench(tmp / "fake_a", _fake_report(100.0, 99.0))
        exe_b = _write_fake_bench(tmp / "fake_b", _fake_report(101.0, 100.0))
        try:
            cand_rep, base_rep, _cr, _br, _pm = run_bench_pair(
                exe_a, exe_b, repeat=3, samples=11, warmup_rounds=1)
            ok_pair = (artifact_rounds(cand_rep) == 3
                       and artifact_rounds(base_rep) == 3
                       and abs((cand_rep.cases["T-01"].wall_min_ms or 0) - 100.0) < 1e-6
                       and abs((base_rep.cases["T-01"].wall_min_ms or 0) - 101.0) < 1e-6)
        except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
            ok_pair = False
            print(f"[selftest] 同场交错机制运行异常：{exc}")
        if not ok_pair:
            failed += 1
            print("[selftest] FAIL 同场交错机制：两侧各应得 3 轮（warm-up 丢弃），"
                  "且数值取自各自那一侧")
        elif verbose:
            print("[selftest] ok   同场交错机制（两侧各 3 轮；warm-up 轮已丢弃）")

        # 阴性对照用的是**同一个二进制**当两侧 ⇒ 归堆必须按位置而非按路径
        try:
            same_rep, same_rep2, _cr2, _br2, _pm2 = run_bench_pair(
                exe_a, exe_a, repeat=3, samples=11, warmup_rounds=1)
            ok_same = (artifact_rounds(same_rep) == 3
                       and artifact_rounds(same_rep2) == 3)
        except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
            ok_same = False
            print(f"[selftest] 同路径配对运行异常：{exc}")
        if not ok_same:
            failed += 1
            print("[selftest] FAIL 同路径配对：两侧用同一二进制时也应各得 3 轮")
        elif verbose:
            print("[selftest] ok   同路径配对（两侧同一二进制 ⇒ 仍各得 3 轮）")

    # ── 噪声确认护栏（min 判红须被配对轮次确认）───────────────────────────────
    noise_cur = parse_bench_output_text((FIXTURES / "report-ok-cpu.txt").read_text(
        encoding="utf-8"))
    c = noise_cur.cases["T-02"]
    noise_cur.cases["T-02"] = BenchCase("T-02", c.name, c.metric, c.target,
                                        360.0, 355.0, c.status)   # +44% 的 min
    v_noise, _n3, _u3 = compare(same_base, noise_cur,
                                guard={"T-02": 0.02})              # 配对中位数 +2%
    v_real, _n4, _u4 = compare(same_base, noise_cur,
                                guard={"T-02": 0.30})              # 配对中位数 +30%
    if v_noise:
        failed += 1
        print(f"[selftest] FAIL 噪声护栏：min +44% 但配对中位数仅 +2% ⇒ 不该判红，"
              f"实得违规 {v_noise[:1]}")
    elif not v_real:
        failed += 1
        print("[selftest] FAIL 噪声护栏：min +44% 且配对中位数 +30% ⇒ 应判红")
    elif verbose:
        print("[selftest] ok   噪声护栏（min 口径判红须被配对轮次确认；"
              "未确认⇒不判红，确认⇒判红）")

    # 端到端：`--json` 喂 1 轮 11 样本 ⇒ rc=4 拒绝判定；喂 33 样本 ⇒ 正常判定
    with tempfile.TemporaryDirectory(prefix="benchgate-selftest-") as tmpdir:
        tmp = Path(tmpdir)
        rep1 = tmp / "report-1round.txt"
        rep1.write_text((FIXTURES / "report-ok-cpu.txt").read_text(encoding="utf-8"),
                        encoding="utf-8")
        rep33 = tmp / "report-33samples.txt"
        rep33.write_text((FIXTURES / "report-ok-cpu.txt").read_text(encoding="utf-8"),
                         encoding="utf-8")
        bl33 = tmp / "baseline-33.json"
        write_baseline(bl33, cpu_ok, created="2026-10-22", samples=11, repeat=3)
        # 把"轮数"写进产物：1 轮 vs 3 轮
        bl33_data = json.loads(bl33.read_text(encoding="utf-8"))
        bl33_data["samples_total"] = "33"
        bl33_data["repeat"] = "3"
        bl33.write_text(json.dumps(bl33_data, ensure_ascii=False, indent=2,
                                   sort_keys=True) + "\n", encoding="utf-8")

        rep1_1 = tmp / "report-1round-11.txt"
        rep1_1.write_text((FIXTURES / "report-ok-cpu.txt").read_text(encoding="utf-8"),
                          encoding="utf-8")
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc1 = main(["--baseline", str(bl33), "--json", str(rep1_1),
                        "--repeat", "3", "--samples", "11"])
        out1 = buf.getvalue()
        if rc1 != EXIT_PROTOCOL:
            failed += 1
            print(f"[selftest] FAIL 端到端 L0 阳性：1 轮 11 样本应 rc=4（口径不符），"
                  f"实得 rc={rc1}")
        elif "口径不符" not in out1 or "实际样本数" not in out1 \
                or "需要样本数" not in out1:
            failed += 1
            print("[selftest] FAIL 端到端 L0 阳性：输出须含『口径不符』与"
                  f"『实际样本数 / 需要样本数』；实得：{out1[-300:]}")
        elif re.search(r"CPU [+-]\d", out1) or "判定摘要" in out1:
            # **拒绝判定时不得比出任何幅度数字**（否则就是"照样比出一个数字"）
            failed += 1
            print("[selftest] FAIL 端到端 L0 阳性：拒绝判定时不得输出幅度数字")
        elif verbose:
            print(f"[selftest] ok   端到端 L0 阳性（1 轮 11 样本 ⇒ rc={EXIT_PROTOCOL} "
                  f"拒绝判定，且未输出任何幅度数字）")

        # 33 样本（3 轮 × 11）的产物：与基线口径相符 ⇒ 正常判定，不得误拒
        rep33_text = (FIXTURES / "report-ok-cpu.txt").read_text(encoding="utf-8")
        rep33_text = rep33_text.replace("# samples    : 11",
                                        "# samples    : 11\n# rounds     : 3")
        rep33.write_text(rep33_text, encoding="utf-8")
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc2 = main(["--baseline", str(bl33), "--json", str(rep33),
                        "--repeat", "3", "--samples", "11"])
        if rc2 == EXIT_PROTOCOL:
            failed += 1
            print("[selftest] FAIL 端到端 L0 阴性：33 样本产物不得被误拒（rc=4）")
        elif verbose:
            print(f"[selftest] ok   端到端 L0 阴性（33 样本 ⇒ rc={rc2}，未误拒）")

        # 端到端降级：同场基线不可用 ⇒ 继续用历史 JSON 判定，不崩
        # （--repeat 3 ⇒ 工具自己跑 3 轮 ⇒ 有效样本 33 ⇒ 与基线口径相符）
        fake_exe = _write_fake_bench(tmp / "fake_xn_bench",
                                     rep33_text)
        fake_base = tmp / "baseline-fake.json"
        fake_base.write_text(json.dumps(bl33_data, ensure_ascii=False, indent=2,
                                        sort_keys=True) + "\n", encoding="utf-8")
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc3 = main(["--baseline", str(fake_base), "--bench", str(fake_exe),
                        "--repeat", "3", "--samples", "11", "--no-same-session"])
        out3 = buf.getvalue()
        if rc3 not in (EXIT_OK, EXIT_REGRESSION, EXIT_INDETERMINATE):
            failed += 1
            print(f"[selftest] FAIL 端到端降级：应继续判定（rc 0/1/3），实得 rc={rc3}")
        elif verbose:
            print(f"[selftest] ok   端到端降级（同场基线不可用 ⇒ 继续用历史 JSON，"
                  f"rc={rc3}）")

        # 端到端降级（合成故障注入）：同场基线取不到 ⇒ 仍继续判定
        def _dead_acquirer(*_a: object, **_kw: object
                           ) -> Tuple[Optional[Dict[str, object]], List[str]]:
            return None, ["同场基线不可用：合成故障注入（本机没有 git）"]

        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc4 = main(["--baseline", str(fake_base), "--bench", str(fake_exe),
                        "--repeat", "3", "--samples", "11"],
                       same_session_acquirer=_dead_acquirer)
        out4 = buf.getvalue()
        if rc4 not in (EXIT_OK, EXIT_REGRESSION, EXIT_INDETERMINATE):
            failed += 1
            print(f"[selftest] FAIL 端到端降级（故障注入）：应继续判定，实得 rc={rc4}")
        elif "机器态不可比" not in out4 and "同场基线不可用" not in out4:
            failed += 1
            print("[selftest] FAIL 端到端降级（故障注入）：输出里应有响亮的降级告警")
        elif verbose:
            print(f"[selftest] ok   端到端降级（故障注入 ⇒ 响亮告警 + 继续，"
                  f"rc={rc4}）")

    # ── rev4（W268）：构建旗一致性 ────────────────────────────────────────────
    with tempfile.TemporaryDirectory(prefix="benchgate-flags-") as tmpdir:
        tmp = Path(tmpdir)
        ninja_plain = tmp / "plain.ninja"
        ninja_plain.write_text(
            "build CMakeFiles/xn_bench.dir/bench/BenchMain.cpp.o: CXX_COMPILER__xn_bench\n"
            "  DEFINES = \n"
            "  FLAGS = -O3 -DNDEBUG -std=c++20 -ffp-contract=off -fno-exceptions "
            "-I/mnt/e/MiniMax/123/XN/include\n"
            "  INCLUDES = -I/mnt/e/MiniMax/123/XN/include\n",
            encoding="utf-8")
        ninja_lto = tmp / "lto.ninja"
        ninja_lto.write_text(
            "build CMakeFiles/xn_bench.dir/bench/BenchMain.cpp.o: CXX_COMPILER__xn_bench\n"
            "  DEFINES = \n"
            "  FLAGS = -O3 -DNDEBUG -std=c++20 -ffp-contract=off -fno-exceptions "
            "-flto=auto -fno-fat-lto-objects -I/mnt/e/MiniMax/123/XN/include\n"
            "  INCLUDES = -I/mnt/e/MiniMax/123/XN/include\n",
            encoding="utf-8")
        fbad, _fnote = compare_build_flags(ninja_plain, ninja_plain)
        if fbad:
            failed += 1
            print(f"[selftest] FAIL 构建旗：两侧旗标相同应判一致，实得 {fbad[:1]}")
        elif verbose:
            print("[selftest] ok   构建旗（两侧逐字相同 ⇒ 一致；`-I` 路径不参与比较）")
        fbad2, _fn2 = compare_build_flags(ninja_lto, ninja_plain)
        if not fbad2:
            failed += 1
            print("[selftest] FAIL 构建旗：候选带 `-flto` 而基线不带 ⇒ 应判不一致")
        elif verbose:
            print("[selftest] ok   构建旗（候选带 `-flto`、基线不带 ⇒ 判不一致 ⇒ rc=4）")

    # ── rev4（W268）：确定性计数器 ────────────────────────────────────────────
    counts = parse_perf_counts("1234,,instructions:u,791413,100.00,,\n"
                                "567,,branches:u,791413,100.00,,\n"
                                "<not counted>,,instructions:u,0,0.00,,\n")
    if counts.get("instructions:u") != 1234 or counts.get("branches:u") != 567:
        failed += 1
        print(f"[selftest] FAIL perf CSV 解析：实得 {counts}")
    elif verbose:
        print("[selftest] ok   perf CSV 解析（能取到计数；`<not counted>` 不入表）")

    cviol, _cnote, cundet = compare_counters(
        {"cand": {"T-01": [{"instructions:u": 1000, "branches:u": 100}]},
         "base": {"T-01": [{"instructions:u": 1000, "branches:u": 100}]}})
    if cviol or cundet:
        failed += 1
        print(f"[selftest] FAIL 计数器：候选==基线应无违规，实得 {cviol[:1]}")
    elif verbose:
        print("[selftest] ok   计数器（候选==基线 ⇒ 无违规）")
    cviol2, _cn2, _cu2 = compare_counters(
        {"cand": {"T-01": [{"instructions:u": 1200, "branches:u": 100}]},
         "base": {"T-01": [{"instructions:u": 1000, "branches:u": 100}]}})
    if not cviol2:
        failed += 1
        print("[selftest] FAIL 计数器：指令数 +20% 应判红")
    elif verbose:
        print("[selftest] ok   计数器（指令数 +20% ⇒ 判红）")
    # **净值口径**：进程总量 +20%，但夹具开销同步 +20% ⇒ 用例自身没变 ⇒ 不判红
    cviol3, _cn3, _cu3 = compare_counters(
        {"cand": {"T-01": [{"instructions:u": 1200, "branches:u": 120}]},
         "base": {"T-01": [{"instructions:u": 1000, "branches:u": 100}]},
         "overhead": {"cand": {"instructions:u": 200, "branches:u": 20},
                      "base": {"instructions:u": 0, "branches:u": 0}}})
    if cviol3:
        failed += 1
        print(f"[selftest] FAIL 计数器净值口径：夹具开销吃掉的增量不应算用例回退，"
              f"实得 {cviol3[:1]}")
    elif verbose:
        print("[selftest] ok   计数器（净值口径：扣掉夹具开销后 +0% ⇒ 不判红）")

    perf_none, why_none = probe_perf(which_fn=lambda p: None)
    if perf_none is not None:
        failed += 1
        print("[selftest] FAIL perf 探测：本机没有 perf 时应返回 None")
    elif verbose:
        print(f"[selftest] ok   perf 探测（没有 perf ⇒ 不可用：{why_none[:40]}…）")

    # ── 端到端（rev4）：计数器不可用 ⇒ rc=3；计数器回退 ⇒ rc=1 ─────────────────
    with tempfile.TemporaryDirectory(prefix="benchgate-counter-") as tmpdir:
        tmp = Path(tmpdir)
        fake_build_dir = tmp / "fakebuild"
        (fake_build_dir / "bin").mkdir(parents=True, exist_ok=True)
        (fake_build_dir / "build.ninja").write_text(
            "build CMakeFiles/xn_bench.dir/bench/BenchMain.cpp.o: CXX_COMPILER__xn_bench\n"
            "  FLAGS = -O3 -DNDEBUG -ffp-contract=off\n",
            encoding="utf-8")
        rep_text = (FIXTURES / "report-ok-cpu.txt").read_text(encoding="utf-8")
        fake_pair_exe = _write_fake_bench(fake_build_dir / "bin" / "fake_xn_bench",
                                          rep_text)
        bl = tmp / "baseline-counter.json"
        bl.write_text(json.dumps({"schema": SCHEMA, "created": "2026-10-23",
                                   "created_at": "2026-10-23T00:00:00",
                                   "build_type": "Release", "aggregate": "min",
                                   "samples": "11", "repeat": "3",
                                   "samples_total": "33",
                                   "cases": {cid: {"name": c.name, "metric": c.metric,
                                                   "target": c.target,
                                                   "min_ms": c.wall_min_ms,
                                                   "cpu_min_ms": c.cpu_min_ms}
                                             for cid, c in
                                             parse_bench_output_text(rep_text).cases.items()
                                             if c.status == "OK"}},
                                  ensure_ascii=False, indent=2, sort_keys=True) + "\n",
                     encoding="utf-8")

        def _fake_acquirer(*_a: object, **_kw: object
                           ) -> Tuple[Optional[Dict[str, object]], List[str]]:
            return ({"exe": fake_pair_exe, "commit": "d32d249"},
                    ["（自测：注入同场基线）"])

        def _counter_unavailable(*_a: object, **_kw: object
                                 ) -> Dict[str, object]:
            return {"available": False,
                    "msgs": ["计数器判据**不可用**：（自测注入）本机没有 perf"]}

        def _counter_regress(*_a: object, **_kw: object
                             ) -> Dict[str, object]:
            return {"available": True,
                    "cand": {"T-01": [{"instructions:u": 1300, "branches:u": 100}]},
                    "base": {"T-01": [{"instructions:u": 1000, "branches:u": 100}]},
                    "overhead": {"cand": {"instructions:u": 0, "branches:u": 0},
                                 "base": {"instructions:u": 0, "branches:u": 0}},
                    "msgs": ["（自测：注入计数器回退）"]}

        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc_c1 = main(["--baseline", str(bl), "--bench", str(fake_pair_exe),
                          "--repeat", "3", "--samples", "11"],
                         same_session_acquirer=_fake_acquirer,
                         counter_runner=_counter_unavailable)
        out_c1 = buf.getvalue()
        if rc_c1 != EXIT_INDETERMINATE:
            failed += 1
            print(f"[selftest] FAIL 端到端计数器不可用：应 rc=3（不可判定），"
                  f"实得 rc={rc_c1}")
        elif "计数器判据" not in out_c1:
            failed += 1
            print(f"[selftest] FAIL 端到端计数器不可用：输出须说明计数器不可用；"
                  f"实得：{out_c1[-300:]}")
        elif verbose:
            print(f"[selftest] ok   端到端计数器不可用（rc={rc_c1}，**不假绿**）")

        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc_c2 = main(["--baseline", str(bl), "--bench", str(fake_pair_exe),
                          "--repeat", "3", "--samples", "11"],
                         same_session_acquirer=_fake_acquirer,
                         counter_runner=_counter_regress)
        out_c2 = buf.getvalue()
        if rc_c2 != EXIT_REGRESSION:
            failed += 1
            print(f"[selftest] FAIL 端到端计数器回退：应 rc=1（判红），"
                  f"实得 rc={rc_c2}")
        elif "指令数回退" not in out_c2:
            failed += 1
            print(f"[selftest] FAIL 端到端计数器回退：输出须含『指令数回退』；"
                  f"实得：{out_c2[-300:]}")
        elif verbose:
            print(f"[selftest] ok   端到端计数器回退（rc={rc_c2}，判红）")

    # ── rev5（W278）：夹具对称性判据 ───────────────────────────────────────────
    def _fx_res(cand_ov: int, base_ov: int) -> Dict[str, object]:
        return {"available": True,
                "cand": {"T-01": [{"instructions:u": cand_ov + 1000,
                                   "branches:u": 100}]},
                "base": {"T-01": [{"instructions:u": base_ov + 1000,
                                   "branches:u": 100}]},
                "overhead": {"cand": {"instructions:u": cand_ov, "branches:u": 10},
                             "base": {"instructions:u": base_ov, "branches:u": 10}},
                "startup": {"cand": {"instructions:u": 1000},
                            "base": {"instructions:u": 1000}},
                "msgs": ["（自测：注入夹具开销）"]}

    # 阳性：夹具开销相对基线 +20% ⇒ 判红（共享路径成本差超阈值）
    fv, fn, fu = compare_fixture_symmetry(_fx_res(1200, 1000), None)
    if not fv:
        failed += 1
        print(f"[selftest] FAIL 共享路径成本差：夹具开销 +20% 应判红，实得无违规")
    elif "共享路径成本差" not in fv[0] or "必须归因并记账" not in fv[0]:
        failed += 1
        print(f"[selftest] FAIL 共享路径成本差：违规文案须写明『共享路径成本差』与"
              f"『必须归因并记账』；实得：{fv[0][:120]}")
    elif "量具失效" in fv[0] or "不得宣称" in fv[0]:
        # ★ D-266：净值口径的前提是「每侧各减各的夹具」⇒ 夹具不对称**不**使净值
        #   判据失效 ⇒ 文案**不得**再出现「量具失效」/「不得宣称绿＝无回退」。
        failed += 1
        print(f"[selftest] FAIL 共享路径成本差：违规文案**不得**出现『量具失效』"
              f"或『不得宣称』（D-266：净值对夹具差异无偏）；实得：{fv[0][:160]}")
    elif verbose:
        print(f"[selftest] ok   共享路径成本差（夹具开销 +20% ⇒ 判红：{fv[0][:40]}…）")

    # 阴性：夹具开销对称 ⇒ 不判红
    fv2, fn2, fu2 = compare_fixture_symmetry(_fx_res(1000, 1000), None)
    if fv2 or fu2:
        failed += 1
        print(f"[selftest] FAIL 夹具对称性：夹具开销对称时不应有违规/不可判定，"
              f"实得 {fv2[:1]} / {fu2[:1]}")
    elif verbose:
        print("[selftest] ok   夹具对称性（夹具开销对称 ⇒ 不判红）")

    # 方向：夹具**变轻**不构成盲区 ⇒ 只作提示，不判红
    fv3, fn3, _fu3 = compare_fixture_symmetry(_fx_res(800, 1000), None)
    if fv3:
        failed += 1
        print(f"[selftest] FAIL 夹具对称性：夹具变轻不应判红，实得 {fv3[:1]}")
    elif verbose:
        print("[selftest] ok   夹具对称性（夹具**变轻**只作提示，不判红）")

    # 旧基线（缺 `fixture_overhead` 字段）⇒ 该项 SKIP 且**说明原因**（不按 0 判定）
    fv4, fn4, _fu4 = compare_fixture_symmetry(_fx_res(1000, 1000),
                                               {"schema": SCHEMA, "cases": {}})
    if fv4:
        failed += 1
        print(f"[selftest] FAIL 夹具对称性：旧基线缺 `fixture_overhead` 不该判红，"
              f"实得 {fv4[:1]}")
    elif not any("SKIP" in n for n in fn4):
        failed += 1
        print(f"[selftest] FAIL 夹具对称性：旧基线缺字段须**明确说明原因**（SKIP），"
              f"实得提示：{fn4}")
    elif verbose:
        print("[selftest] ok   夹具对称性（旧基线缺 `fixture_overhead` ⇒ SKIP 并"
              "说明原因，**不按 0 判定**）")

    # 新基线（记了 `fixture_overhead`）且候选超出 ⇒ 判红
    bl_fx = {"schema": SCHEMA, "cases": {},
             "fixture_overhead": {"instructions": 1000, "branches": 10,
                                  "size_tier": "medium"}}
    fv5, _fn5, _fu5 = compare_fixture_symmetry(_fx_res(1300, 1000), bl_fx)
    if not fv5:
        failed += 1
        print("[selftest] FAIL 夹具对称性：基线记录的夹具开销被超出 30% 应判红")
    elif verbose:
        print(f"[selftest] ok   夹具对称性（对基线记录值超出 30% ⇒ 判红："
              f"{fv5[0][:40]}…）")

    # 端到端：注入夹具不对称 ⇒ rc=1（判红），且**不是**「指令数回退」
    with tempfile.TemporaryDirectory(prefix="benchgate-fx-") as tmpdir:
        tmp = Path(tmpdir)
        fake_build_dir = tmp / "fakebuild"
        (fake_build_dir / "bin").mkdir(parents=True, exist_ok=True)
        (fake_build_dir / "build.ninja").write_text(
            "build CMakeFiles/xn_bench.dir/bench/BenchMain.cpp.o: CXX_COMPILER__xn_bench\n"
            "  FLAGS = -O3 -DNDEBUG -ffp-contract=off\n",
            encoding="utf-8")
        rep_text = (FIXTURES / "report-ok-cpu.txt").read_text(encoding="utf-8")
        fake_pair_exe = _write_fake_bench(fake_build_dir / "bin" / "fake_xn_bench",
                                          rep_text)
        bl_fx2 = tmp / "baseline-fx.json"
        bl_fx2.write_text(json.dumps({"schema": SCHEMA, "created": "2026-10-23",
                                      "created_at": "2026-10-23T00:00:00",
                                      "build_type": "Release", "aggregate": "min",
                                      "samples": "11", "repeat": "3",
                                      "samples_total": "33",
                                      "cases": {cid: {"name": c.name,
                                                      "metric": c.metric,
                                                      "target": c.target,
                                                      "min_ms": c.wall_min_ms,
                                                      "cpu_min_ms": c.cpu_min_ms}
                                                for cid, c in
                                                parse_bench_output_text(rep_text).cases.items()
                                                if c.status == "OK"}},
                                     ensure_ascii=False, indent=2, sort_keys=True) + "\n",
                       encoding="utf-8")

        def _fake_acq_fx(*_a: object, **_kw: object
                         ) -> Tuple[Optional[Dict[str, object]], List[str]]:
            return ({"exe": fake_pair_exe, "commit": "d32d249"},
                    ["（自测：注入同场基线）"])

        def _counter_fx_asym(*_a: object, **_kw: object) -> Dict[str, object]:
            return _fx_res(1200, 1000)

        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc_fx = main(["--baseline", str(bl_fx2), "--bench", str(fake_pair_exe),
                          "--repeat", "3", "--samples", "11"],
                         same_session_acquirer=_fake_acq_fx,
                         counter_runner=_counter_fx_asym)
        out_fx = buf.getvalue()
        if rc_fx != EXIT_REGRESSION:
            failed += 1
            print(f"[selftest] FAIL 端到端共享路径成本差：应 rc=1（判红），实得 rc={rc_fx}")
        elif "共享路径成本差" not in out_fx:
            failed += 1
            print(f"[selftest] FAIL 端到端共享路径成本差：输出须含『共享路径成本差』；"
                  f"实得：{out_fx[-300:]}")
        elif "量具失效" in out_fx or "不得宣称" in out_fx:
            # ★ D-266：净值对夹具差异无偏 ⇒ 输出**不得**再出现「量具失效」/
            #   「不得宣称绿＝无回退」这类被推翻的定性。
            failed += 1
            print(f"[selftest] FAIL 端到端共享路径成本差：输出**不得**出现"
                  f"『量具失效』或『不得宣称』（D-266）；实得：{out_fx[-300:]}")
        elif "PASS" in out_fx:
            failed += 1
            print(f"[selftest] FAIL 端到端共享路径成本差：**不许**输出『PASS』；"
                  f"实得：{out_fx[-300:]}")
        elif verbose:
            print(f"[selftest] ok   端到端夹具不对称（rc={rc_fx}，判红，**未**假绿）")

    if failed:
        print(f"[selftest] FAIL：{failed} 项不通过（共 {total} 项）")
        return 1
    print(f"[selftest] PASS：全部 {total} 项通过（自造数据驱动，非真实 xn_bench）")
    return 0


# ── CLI ───────────────────────────────────────────────────────────────────────
def main(argv: Optional[Sequence[str]] = None,
         same_session_acquirer=None, counter_runner=None) -> int:
    ap = argparse.ArgumentParser(
        description="G6 性能门禁：release 预设下比对基线，回退 >15% 判红")
    ap.add_argument("--baseline", default=None, help="基线 JSON 路径")
    ap.add_argument("--bench", default=None, help="xn_bench 可执行文件路径")
    ap.add_argument("--json", default=None,
                    help="已产出的 bench 输出文件（文本报告或 JSON）")
    ap.add_argument("--repeat", type=int, default=DEFAULT_REPEAT,
                    help=f"整轮 bench 重复次数（逐用例取 min），默认 {DEFAULT_REPEAT}"
                         "（**只对 --bench 生效**：--json 的轮数由产物自带的 "
                         "`rounds` 决定，缺省 1）")
    ap.add_argument("--samples", type=int, default=DEFAULT_SAMPLES,
                    help=f"每轮 bench 的采样数，默认 {DEFAULT_SAMPLES}"
                         f"（下限 {MIN_SAMPLES}，低于则不判定）")
    ap.add_argument("--criterion", choices=("both", "wall", "cpu"), default="both",
                    help="判据：both=CPU 主判据+wall 第二判据（默认，D-68 口径）；"
                         "wall/cpu=对照实验用（更严，只会多判红不会假绿）")
    ap.add_argument("--write-baseline", default=None,
                    help="把一次 bench 输出写成基线（机器生成，不手写）")
    ap.add_argument("--baseline-commit", default=None,
                    help="同场基线的重建锚点（默认取基线 JSON 的 `commit` 字段）")
    ap.add_argument("--baseline-cache", default=None,
                    help=f"同场基线缓存根（默认 {DEFAULT_CACHE_ROOT}）")
    ap.add_argument("--baseline-cmake-args", default=None,
                    help="同场基线构建的额外 cmake 参数（默认 "
                         f"{' '.join(DEFAULT_BASELINE_CMAKE_ARGS)}）")
    ap.add_argument("--baseline-build-jobs", type=int, default=8,
                    help="同场基线构建并行度，默认 8")
    ap.add_argument("--warmup-rounds", type=int, default=1,
                    help="同场对照前两侧各跑的 warm-up 轮数（**丢弃**，"
                         "不计入有效样本数；默认 1，用于消掉冷启动序差）")
    ap.add_argument("--no-same-session", action="store_true",
                    help="关闭同场基线对照（强制只用历史 JSON 判定；"
                         "仅用于对照实验）")
    ap.add_argument("--selftest", action="store_true", help="只跑合成数据自测")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    # ── 写基线模式 ─────────────────────────────────────────────────────────
    if args.write_baseline:
        out = Path(args.write_baseline)
        commit = args.baseline_commit or detect_head_commit()
        if args.bench:
            # **与判定同一套统计程序**：跑 repeat 轮 × samples 采样，逐用例取 min
            # 后再写基线。否则基线的 min 与判定的 min 期望不同 ⇒ 不可比。
            exe = Path(args.bench)
            if not exe.is_file():
                print(f"ERROR: bench 可执行文件 `{exe}` 不存在", file=sys.stderr)
                return EXIT_USAGE
            try:
                rep, errs = run_bench(exe, args.repeat, args.samples)
            except (OSError, RuntimeError, TimeoutError) as exc:
                print(f"ERROR: 取 bench 结果失败：{exc}", file=sys.stderr)
                return EXIT_USAGE
            for e in errs:
                print(f"[benchgate] 提示：{e}")
            rounds = artifact_rounds(rep)
            # **夹具开销**（可选字段）：写进基线 ⇒ 日后判「夹具对称性」时可交叉
            # 核对；perf 不可用 ⇒ 不写该字段（基线仍是合法旧格式 ⇒ 该项 SKIP）。
            fx_overhead, fx_msgs = measure_fixture_overhead(exe)
            for m in fx_msgs:
                print(f"[benchgate] 提示：{m}")
            write_baseline(out, rep, datetime.date.today().isoformat(),
                           samples=args.samples, repeat=rounds, commit=commit,
                           fixture_overhead=fx_overhead)
        elif args.json:
            src_path = Path(args.json)
            if not src_path.is_file():
                print(f"ERROR: bench 输出文件 `{src_path}` 不存在", file=sys.stderr)
                return EXIT_USAGE
            try:
                rep = parse_bench_output(src_path)
            except (ValueError, json.JSONDecodeError) as exc:
                print(f"ERROR: 解析 bench 输出失败：{exc}", file=sys.stderr)
                return EXIT_USAGE
            rounds = artifact_rounds(rep)
            write_baseline(out, rep, datetime.date.today().isoformat(),
                           samples=None, repeat=rounds, commit=commit)
        else:
            print("ERROR: --write-baseline 需要 --bench <xn_bench> 或 --json <bench 输出文件>",
                  file=sys.stderr)
            return EXIT_USAGE
        print(f"[benchgate] 已写基线 {out}（{len(rep.cases)} 个用例，"
              f"其中 {sum(1 for c in rep.cases.values() if c.status == 'OK')} 个已测量；"
              f"采样 {args.samples} × {rounds} 轮 = "
              f"{args.samples * rounds} 有效样本）")
        if commit:
            print(f"[benchgate] 基线 commit 锚点 = {commit}"
                  "（同场基线重建用；产物来自别处时请用 --baseline-commit 指定）")
        else:
            print("[benchgate] ⚠ 未记录 commit 锚点（取不到 git/HEAD）"
                  "⇒ 该基线无法用于同场基线对照")
        return EXIT_OK

    if not args.baseline:
        print("ERROR: 需给出 --baseline <基线>（或 --write-baseline / --selftest）",
              file=sys.stderr)
        return EXIT_USAGE
    base_path = Path(args.baseline)
    try:
        baseline = load_baseline(base_path)
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        print(f"ERROR: 读基线失败：{exc}", file=sys.stderr)
        return EXIT_USAGE
    if str(baseline.get("schema")) in LEGACY_SCHEMAS:
        print(f"[benchgate] 提示：基线是旧格式 schema `{baseline.get('schema')}`"
              f"（无 `commit` 锚点）⇒ 同场基线对照不可用 ⇒ 判定基于历史 JSON")

    # ── 同场基线（主判据；rev3/L1）──────────────────────────────────────────
    # ⚠️ **顺序很重要**：同场基线必须**先**把二进制备好（构建不产生测量），
    #    然后**候选与基线交错**测（见 `run_bench_pair` 的序差说明）。
    acquirer = same_session_acquirer or acquire_same_session
    same_base: Optional[Dict[str, object]] = None
    errs: List[str] = []
    current: BenchReport
    rounds: int

    if args.bench:
        exe = Path(args.bench)
        if not exe.is_file():
            print(f"ERROR: bench 可执行文件 `{exe}` 不存在", file=sys.stderr)
            return EXIT_USAGE
    elif not args.json:
        print("ERROR: 需给出 --bench <xn_bench> 或 --json <bench 输出>",
              file=sys.stderr)
        return EXIT_USAGE

    base_exe: Optional[Path] = None
    guard: Optional[Dict[str, float]] = None
    if args.bench and not args.no_same_session:
        commit = args.baseline_commit or str(baseline.get("commit", "") or "")
        cache_root = Path(args.baseline_cache) if args.baseline_cache else DEFAULT_CACHE_ROOT
        extra = (tuple(args.baseline_cmake_args.split())
                 if args.baseline_cmake_args is not None
                 else DEFAULT_BASELINE_CMAKE_ARGS)
        build_type = "Release"
        try:
            acquired, same_msgs = acquirer(
                ROOT, baseline, commit or None, cache_root,
                build_type=build_type, extra_args=extra,
                jobs=args.baseline_build_jobs)
        except Exception as exc:                      # noqa: BLE001 - 降级不许崩
            acquired = None
            same_msgs = [f"同场基线不可用：取基线时异常（{exc}）"]
        for m in same_msgs:
            print(f"[benchgate] {m}")
        if acquired is not None:
            cand = acquired.get("exe")
            if isinstance(cand, Path) and cand.is_file():
                base_exe = cand
            else:
                print("[benchgate] ⚠ 同场基线不可用：拿不到基线可执行文件"
                      "⇒ **机器态不可比，本次判定基于历史 JSON**")
        else:
            print("[benchgate] ⚠ 同场基线不可用"
                  "⇒ **机器态不可比，本次判定基于历史 JSON**")

    # ── 构建旗一致性前置校验（W268）：两侧旗标必须逐字相同，否则 rc=4 ──────────
    # ⚠️ **必须先于任何测量**：旗标不一致时，计时差里混着"构建旗差"
    #    （实测 LTO 单独就值 −3.8%~−72.1% 的指令数）⇒ 量出来的数没有意义。
    if base_exe is not None and args.bench:
        cand_ninja = find_build_ninja(Path(args.bench))
        base_ninja = find_build_ninja(base_exe)
        if cand_ninja is None or base_ninja is None:
            flag_bad = [f"找不到构建树（候选 `{cand_ninja}` / 基线 `{base_ninja}`）"
                        "⇒ **无法核对两侧是否同一构型 ⇒ 拒绝判定**"]
            flag_notes: List[str] = []
        else:
            flag_bad, flag_notes = compare_build_flags(cand_ninja, base_ninja)
        for n in flag_notes:
            print(f"[benchgate] 提示：{n}")
        if flag_bad:
            for b in flag_bad:
                print(f"[benchgate] 拒绝判定：{b}")
            print(f"[benchgate] INDETERMINATE（构建旗不符）：两侧不是同一构型 "
                  f"⇒ **拒绝判定**（退出码 {EXIT_PROTOCOL}；既不是通过也不是判红）"
                  f"；**未输出任何幅度数字**")
            return EXIT_PROTOCOL
    elif args.json and not args.no_same_session:
        print("[benchgate] 提示：`--json` 模式下的产物轮数不可控"
              "（口径由产物自带 `rounds` 决定）⇒ 本次判定基于历史 JSON；"
              "要同场对照请用 `--bench`")
    elif args.no_same_session:
        print("[benchgate] ⚠ 已关闭同场基线对照（--no-same-session）"
              "⇒ **机器态不可比，本次判定基于历史 JSON**")

    # ── 取本次结果（候选；同场基线可用 ⇒ **交错**测）─────────────────────────
    try:
        if args.bench:
            assert exe is not None
            if base_exe is not None:
                current, base_rep, cand_rounds, base_rounds, pair_msgs = run_bench_pair(
                    exe, base_exe, args.repeat, args.samples,
                    warmup_rounds=args.warmup_rounds)
                for m in pair_msgs:
                    print(f"[benchgate] {m}")
                same_base = baseline_payload(
                    base_rep, created=datetime.date.today().isoformat(),
                    repeat=artifact_rounds(base_rep))
                same_base["commit"] = str(baseline.get("commit", "") or "")
                # **噪声确认护栏**：逐轮配对的 CPU 幅度中位数（min 判红须被确认）
                guard = paired_ratios(cand_rounds, base_rounds)
                print(f"[benchgate] 同场基线跑完：{base_exe}"
                      f"（{artifact_rounds(base_rep)} 轮 × "
                      f"{base_rep.meta.get('samples', '?')} 样本/轮；"
                      f"与候选**同场交错**测量）")
                print(f"[benchgate] 噪声护栏：逐轮配对 CPU 幅度中位数已算出"
                      f"（{len(guard)} 个用例）⇒ min 判红须**同时**被配对轮次确认")
            else:
                current, errs = run_bench(exe, args.repeat, args.samples)
        else:
            src = Path(args.json or "")
            if not src.is_file():
                print(f"ERROR: bench 输出文件 `{src}` 不存在", file=sys.stderr)
                return EXIT_USAGE
            current = parse_bench_output(src)
        # **产物自带的轮数**（`rounds` 元数据；缺省 1）——绝不用 args.repeat。
        rounds = artifact_rounds(current)
    except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
        print(f"ERROR: 取 bench 结果失败：{exc}", file=sys.stderr)
        return EXIT_USAGE

    # ── 主判据：同场基线（若有）否则历史 JSON ────────────────────────────────
    primary = same_base if same_base is not None else baseline
    primary_label = ("同场基线（commit "
                     f"{same_base.get('commit', '?') if same_base else '?'}）"
                     if same_base is not None else "历史 JSON")
    hist_only = same_base is None

    # ── 同源性检查（背靠背；机器/构型不可比 ⇒ 判红）────────────────────────
    origin_viols, origin_notes = check_origin(primary, current)
    for n in origin_notes:
        print(f"[benchgate] 提示：{n}")

    # ── 采样下限（D-68）：不足 ⇒ **不判定**（退出码 3，不是判绿）────────────
    floor_bad, floor_notes = check_floor(primary, current, rounds)
    for n in floor_notes:
        print(f"[benchgate] 提示：{n}")

    # ── 口径核对（rev3/L0）：不可比 ⇒ **拒绝判定**（退出码 4）────────────────
    proto_bad, proto_notes = check_protocol(primary, current)
    for n in proto_notes:
        print(f"[benchgate] 提示：{n}")

    if not proto_bad and hist_only:
        # 历史 JSON 降为次级参考时，口径不一致只作**漂移告警**，不阻断判定
        hbad, hnotes = check_protocol(baseline, current)
        for n in hnotes:
            print(f"[benchgate] 提示（历史 JSON 对照）：{n}")
        if hbad:
            print("[benchgate] ⚠ 漂移参考：历史 JSON 与本次产物口径不一致"
                  "（见上）⇒ 漂移幅度不可比，不作数字比较")

    # ── 退出码裁决（**口径不符优先**）：拒绝判定 ⇒ **不得**比出任何数字 ────────
    # ⚠️ 顺序是契约的一部分：口径不可比时必须**先**拒绝，**再**谈别的；
    #    若先比后拒，输出里就会出现一个"看起来像结论"的幅度数字
    #    ⇒ 那正是 L0 缺陷（假红）的表现形式。
    if proto_bad:
        for b in proto_bad:
            print(f"[benchgate] 拒绝判定：{b}")
        print(f"[benchgate] INDETERMINATE（口径不符）：产物口径与基线口径不可比 "
              f"⇒ **拒绝判定**（退出码 {EXIT_PROTOCOL}；既不是通过也不是判红）"
              f"；**未输出任何幅度数字**")
        return EXIT_PROTOCOL

    # ── 主判据：确定性计数器（W268；D-222 ③ 的落地）──────────────────────────
    # ⚠️ **计数器不可用 ⇒ 不可判定（rc=3）**，**不静默跳过、不假绿**：
    #    计数器是主判据 ⇒ 算不出来就不许给出"通过"结论。
    counter_viols: List[str] = []
    counter_notes: List[str] = []
    counter_undet: List[str] = []
    counter_available = False
    cnt_res: Dict[str, object] = {}
    if args.bench and base_exe is not None:
        base_cases = primary.get("cases") or {}
        case_ids = sorted(cid for cid in current.cases
                          if current.cases[cid].status == "OK"
                          and cid in base_cases)
        if not case_ids:
            counter_undet.append("候选与基线的 OK 用例交集为空 ⇒ 没有可比对的用例"
                                 "⇒ **不可判定**")
        else:
            runner = counter_runner or run_counter_criterion
            cnt_res = runner(Path(args.bench), base_exe, case_ids)
            for m in (cnt_res.get("msgs") or []):
                print(f"[benchgate] {m}")
            counter_available = bool(cnt_res.get("available"))
            if not counter_available:
                counter_undet.append(
                    "确定性计数器判据**不可用**（perf 不可用 / 数不到事件）"
                    "⇒ 主判据缺失 ⇒ **不判定**（**不假绿**）")
            else:
                counter_viols, counter_notes, counter_undet = compare_counters(
                    cnt_res)
                for n in counter_notes:
                    print(f"[benchgate] 计数器：{n}")
    else:
        counter_undet.append(
            "确定性计数器判据**不可用**（"
            + ("本次是 `--json` 模式（只有产物、没有可执行文件）"
               if not args.bench else "同场基线二进制不可用（无同场对照）")
            + "）⇒ 主判据缺失 ⇒ **不判定**（**不假绿**）")

    # ── 共享路径成本差判据（W278 / rev5）：夹具开销相对基线上涨 ⇒ **须归因记账** ──
    # ⚠️ **追加判据，不改任何既有判据**：主判据（计数器）、计时判据、旗标一致性
    #    （rc=4）、perf 不可用（rc=3）的语义**一个字都不动**。
    # ⚠️ **方向（D-266）**：判红表示「**有一条未被任何被测套件覆盖的产品成本变化
    #    ⇒ 必须归因并记账**」，**不是**「产品变慢」，也**不是**「净值判据失效」
    #    （净值口径每侧各减各的夹具 ⇒ 对夹具差异无偏 ⇒ 仍然有效）。
    fixture_viols: List[str] = []
    fixture_notes: List[str] = []
    fixture_undet: List[str] = []
    if counter_available:
        fixture_viols, fixture_notes, fixture_undet = compare_fixture_symmetry(
            cnt_res, baseline, cand_tier=str(current.meta.get("size",
                                                              FIXTURE_SIZE_TIER)))
        for n in fixture_notes:
            print(f"[benchgate] 共享路径成本差：{n}")
    else:
        fixture_undet.append("共享路径成本差判据**不可用**（计数器判据不可用 ⇒ "
                             "夹具开销测不到 ⇒ 无法核对两侧共享路径的成本差）")

    viols, notes, undet = compare(primary, current, args.criterion, guard)
    for e in errs:
        notes.append(f"运行告警：{e}")
    for n in notes:
        print(f"[benchgate] 提示：{n}")

    # ── 两个数都打印：vs 主判据基线 + vs 历史 JSON（漂移告警）───────────────
    print(f"[benchgate] ===== 判定摘要 =====")
    print(f"[benchgate] 主判据基线：{primary_label}")
    print(f"[benchgate] 主判据：**确定性计数器**（perf {', '.join(COUNTER_EVENTS)}，"
          f"负载无关）——"
          + (f"{len(counter_viols)} 条违规 / {len(counter_notes)} 条正常"
             if counter_available else "**不可用**（⇒ 不可判定）"))
    # ── 读数分列：**夹具开销**（量具）与**套件开销**（被测物）────────────────
    if counter_available:
        ov = cnt_res.get("overhead") or {}
        st = cnt_res.get("startup") or {}
        o_c = (ov.get("cand") or {}).get("instructions:u")
        o_b = (ov.get("base") or {}).get("instructions:u")
        s_c = (st.get("cand") or {}).get("instructions:u")
        s_b = (st.get("base") or {}).get("instructions:u")
        if o_c is not None and o_b is not None:
            pct = ((o_c - o_b) / o_b * 100.0) if o_b else 0.0
            print(f"[benchgate] **夹具开销**（只跑夹具、不跑套件那一趟的进程总量）："
                  f"基线 {o_b} → 候选 {o_c} 条指令（{pct:+.1f}%）"
                  + (f"；其中进程启动（`--list` 早退）基线 {s_b} → 候选 {s_c}"
                     if s_c is not None and s_b is not None else ""))
        tot_c, tot_b = suite_overhead_totals(cnt_res)
        if tot_c is not None and tot_b:
            print(f"[benchgate] **套件开销**（净值口径的分子逐用例合计）："
                  f"基线 {tot_b} → 候选 {tot_c} 条指令"
                  f"（{(tot_c - tot_b) / tot_b * 100.0:+.2f}%）")
        print(f"[benchgate] 共享路径成本差判据：阈值 "
              f"{FIXTURE_ASYMMETRY_RATIO * 100:.0f}%（与主判据同口径）——"
              + (f"{len(fixture_viols)} 条违规（**未被任何套件覆盖的产品成本"
                 f"变化 ⇒ 必须归因并记账**；净值判据仍然有效）" if fixture_viols
                 else "通过（两侧共享路径同构）"))
    for line in format_ratios(case_ratios(primary, current)):
        print(f"[benchgate]   {line}")
    if guard:
        gl = [f"{cid}: 配对中位数 {v * 100:+.1f}%"
              for cid, v in sorted(guard.items())]
        print(f"[benchgate] 配对轮次（噪声护栏）CPU 幅度中位数："
              + "；".join(gl))
    if same_base is not None:
        hbad2, _hn = check_protocol(baseline, current)
        if hbad2:
            print("[benchgate] 漂移参考（历史 JSON）：口径不可比 ⇒ 不作数字比较")
        else:
            print("[benchgate] 漂移参考（历史 JSON，**不作判据**）：")
            for line in format_ratios(case_ratios(baseline, current)):
                print(f"[benchgate]   {line}")
        base_meta = {k: str(v) for k, v in baseline.items() if k != "cases"}
        cur_load = current.meta.get("load1", "?")
        print(f"[benchgate] 差异来源：① 机器态不同（历史 JSON 采集于 "
              f"{base_meta.get('created_at', '?')}，当时 load1="
              f"{base_meta.get('load1', '?')}；本次 load1={cur_load}）"
              f" ⇒ 历史数字与今天的数字不在同一机器态上；"
              f"② 引擎源码不同（历史 JSON 由 commit "
              f"{base_meta.get('commit', '?')} 写入，本次候选来自当前工作树）"
              f" ⇒ 差值同时含『机器态差』与『代码差』，不可单独归因。"
              f"同场基线与候选同机同时段同构型 ⇒ 两数之差只含代码差。")

    # ── 退出码裁决（违规 > 不可判定 > 通过）──────────────────────────────────
    # ⚠️ **共享路径成本差的违规并入"违规"类**（rc=1）：它是**仓库侧可复现的确定性
    #    事实**（共享路径两侧成本不同），不是环境抖动、也不是"数据不足" ⇒ 若归入
    #    rc=3「不可判定」，CI 容易当环境问题放行 ⇒ 漏记重开。
    all_viols = origin_viols + viols + counter_viols + fixture_viols
    if all_viols:
        for v in all_viols:
            print(f"[benchgate] 违规：{v}")
        print(f"[benchgate] FAIL：{len(all_viols)} 条违规"
              + (f"（其中共享路径成本差 {len(fixture_viols)} 条："
                 f"**未被任何被测套件覆盖的产品成本变化 ⇒ 必须归因并记账**；"
                 f"**净值判据仍然有效**）"
                 if fixture_viols else ""))
        return EXIT_REGRESSION

    if floor_bad or undet or counter_undet or fixture_undet:
        for b in floor_bad:
            print(f"[benchgate] 不判定：{b}")
        for u in undet:
            print(f"[benchgate] 不判定：{u}")
        for u in counter_undet:
            print(f"[benchgate] 不判定：{u}")
        for u in fixture_undet:
            print(f"[benchgate] 不判定：{u}")
        print(f"[benchgate] INDETERMINATE：采样不足 / 缺 CPU 时间数据 / "
              f"计数器判据不可得 ⇒ **不判定**"
              f"（退出码 {EXIT_INDETERMINATE}；既不是通过也不是判红）")
        return EXIT_INDETERMINATE

    print(f"[benchgate] PASS：{len(current.cases)} 个用例，"
          f"回退均未超 {REGRESSION_RATIO * 100:.0f}% 阈值"
          f"（判据={args.criterion}；基线={primary_label}；"
          f"计数器判据已核（{len(counter_notes)} 个用例）；"
          f"共享路径成本差已核（阈值 {FIXTURE_ASYMMETRY_RATIO * 100:.0f}%））")
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
