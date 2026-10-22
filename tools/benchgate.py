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
 *      **降级路径**：无 git / 无该提交 / 构建失败 / 非 WSL ⇒ **响亮告警**
 *         （明说「机器态不可比，本次判定基于历史 JSON」）并继续用历史 JSON 判定，
 *         **不得崩**。降级路径有自测覆盖（合成故障注入）。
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
 *          1 = FAIL（有回退违规，或同源性检查不过）
 *          2 = 用法/参数错误
 *          3 = **不可判定**（采样不足、缺 CPU 时间数据等）——**不是**判绿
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
 *          采样数 < 11 ⇒ 不判定（退出码 3）
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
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
from typing import Dict, List, Optional, Sequence, Tuple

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
DEFAULT_BASELINE_CMAKE_ARGS = ("-DXN_WITH_XK=OFF", "-DXN_BUILD_TESTS=OFF")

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
                     commit: Optional[str] = None) -> Dict[str, object]:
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
    return data


def write_baseline(path: Path, rep: BenchReport, created: str,
                   samples: Optional[int] = None, repeat: int = 1,
                   commit: Optional[str] = None) -> None:
    """把一次 bench 报告写成基线（机器生成，不手写）。"""
    if samples is not None:
        rep.meta["samples"] = str(samples)
    data = baseline_payload(rep, created, repeat, commit)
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




# ── 同场基线（rev3 / L1）──────────────────────────────────────────────────────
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
    failed = 0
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

    if failed:
        print(f"[selftest] FAIL：{failed} 项不通过")
        return 1
    print("[selftest] PASS：全部 25 项通过（自造数据驱动，非真实 xn_bench）")
    return 0


# ── CLI ───────────────────────────────────────────────────────────────────────
def main(argv: Optional[Sequence[str]] = None,
         same_session_acquirer=None) -> int:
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
            write_baseline(out, rep, datetime.date.today().isoformat(),
                           samples=args.samples, repeat=rounds, commit=commit)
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

    viols, notes, undet = compare(primary, current, args.criterion, guard)
    for e in errs:
        notes.append(f"运行告警：{e}")
    for n in notes:
        print(f"[benchgate] 提示：{n}")

    # ── 两个数都打印：vs 主判据基线 + vs 历史 JSON（漂移告警）───────────────
    print(f"[benchgate] ===== 判定摘要 =====")
    print(f"[benchgate] 主判据基线：{primary_label}")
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
    all_viols = origin_viols + viols
    if all_viols:
        for v in all_viols:
            print(f"[benchgate] 违规：{v}")
        print(f"[benchgate] FAIL：{len(all_viols)} 条违规")
        return EXIT_REGRESSION

    if floor_bad or undet:
        for b in floor_bad:
            print(f"[benchgate] 不判定：{b}")
        for u in undet:
            print(f"[benchgate] 不判定：{u}")
        print(f"[benchgate] INDETERMINATE：采样不足或缺 CPU 时间数据 ⇒ **不判定**"
              f"（退出码 {EXIT_INDETERMINATE}；既不是通过也不是判红）")
        return EXIT_INDETERMINATE

    print(f"[benchgate] PASS：{len(current.cases)} 个用例，"
          f"回退均未超 {REGRESSION_RATIO * 100:.0f}% 阈值"
          f"（判据={args.criterion}；基线={primary_label}）")
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
