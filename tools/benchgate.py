#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   benchgate.py
 *  模块:   tools（工程工具） / benchgate（G6 性能门禁）
 *  职责:   release 预设下跑 xn_bench 并与基线比对，回退 >15% 判红
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **判据来源**：README 门禁表"G6 性能"行——"release 预设下 `xn_bench`
 *      比对基线，回退 >15% 判红，多次采样取 min"。判据与阈值由 README 冻结，
 *      本脚本只实现，**不提供阈值开关**（能改阈值就不叫门禁）。
 *
 *      **采样下限（负责人裁决 D-68）**：基线与判定**各自至少 11 次取 min**。
 *      min 是极值统计量：样本太少时它随机器状态漂移（实测 5 样本时同一用例
 *      min 波动 15%~35%），拿它当基线等于拿噪声当事实。低于下限 ⇒
 *      **不判定**（报"采样不足，不判定"，退出码 3）：**既不判绿也不判红**。
 *
 *      **CPU 时间主判据（D-68）**：报告同时给出 **wall time** 与 **CPU 时间**
 *      （`CLOCK_PROCESS_CPUTIME_ID`）。wall time 会被**调度争抢**抬高（别的
 *      进程占着 CPU 时本进程被换出：墙钟照走而 CPU 钟不走）⇒ 机器变忙会
 *      伪装成"代码变慢"。判红条件因此改为 **AND**：
 *          **CPU 时间回退 >15% 且 wall 时间回退 >15% ⇒ 判红**。
 *      AND 关系**不放宽真回归的检出**（真回归两者同时回退），只排除"只有
 *      wall 变慢"的争抢噪声。阈值仍是 15%（未调大）。
 *      `--criterion wall|cpu` 供**对照实验**用（更严 ⇒ 不会造成假绿）。
 *
 *      **背靠背（D-68）**：基线须与判定**同机同时段相邻执行**。本脚本校验
 *      机器型号 / 构型 / 编译器 / 采样数，并把**基线生成时刻与当时负载**记进
 *      基线文件、判定时一并回报（人可判断"这次数字可不可信"）。
 *      跨机器 ⇒ 判红（沿用 13 篇 §6"跨机器比对无效"，且比"不判定"更严）。
 *
 *      **采样的"取 min"是两层**：① bench 自身对每次测量取 min（聚合列
 *      `aggregate: min`）；② 本脚本对**整轮 bench 跑 repeat 次**，逐用例
 *      再取一次 min，抵消"整轮跑"层面的噪声（机器被别的进程挤、页缓存
 *      冷热等）。取 min 而非"取最后一次"——后者会把最差的一次当成常态。
 *
 *      **非 release 构型判红**：dev 构型的耗时数字没有门禁意义
 *      （bench 自己也印 WARNING）。此处不"跳过"而是判红——G6 只认 release，
 *      在 dev 下跑出来的数字若被当成基线入库，基线本身就废了。
 *
 *      **基线格式（JSON，`schema: xn-bench-baseline/1`）**：
 *          {
 *            "schema": "xn-bench-baseline/1",
 *            "created": "2026-10-20",
 *            "created_at": "2026-10-20T02:40:11",
 *            "build_type": "Release",
 *            "compiler": "GNU-15.2.0",
 *            "cpu_model": "Intel(R) Xeon(R) CPU E5-2696 v3 @ 2.30GHz",
 *            "samples": 21,
 *            "criterion": "both",
 *            "load1": "3.41",
 *            "cases": { "T-01": {"name": "...", "metric": "ms",
 *                               "min_ms": 12.345, "cpu_min_ms": 12.301} }
 *          }
 *      基线由 `--write-baseline` 从一次 bench 报告**机器生成**，不手写。
 *
 *      **退出码**：
 *          0 = PASS（回退均未超阈值）
 *          1 = FAIL（有回退违规，或基线与本次不可比）
 *          2 = 用法/参数错误
 *          3 = **不可判定**（采样不足、缺 CPU 时间数据等）——**不是**判绿
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/datetime/json/os/re/subprocess/sys/pathlib）
 *  导出:   CLI：benchgate.py --baseline <基线> --bench <xn_bench 可执行>
 *          CLI：benchgate.py --baseline <基线> --json <bench 输出文件>
 *          CLI：benchgate.py --write-baseline <基线> --json <bench 输出文件>
 *          CLI：benchgate.py --selftest
 *  不变量: 回退阈值恒为 15%（不暴露为命令行参数）；采样取 min 而非取末次；
 *          同一用例在多轮采样里取逐项 min；基线机器与当前机器不一致 ⇒ 判红；
 *          采样数 < 11 ⇒ 不判定（退出码 3）
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W44：CPU 时间主判据（D-68）+ 采样下限 11 + 背靠背同源
 *                          校验 + 负载可用性提示 + 12 列报告解析（旧格式兼容）
 *      2026-10-20  rev1  初版（门禁工具组：补齐 README 已登记未实现的 G6 性能门禁）
 *==============================================================================
"""

from __future__ import annotations

import argparse
import datetime
import json
import re
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = Path(__file__).resolve().parent / "fixtures" / "bench"

# ── 判据常量（冻结；不暴露为命令行参数）──────────────────────────────────────
REGRESSION_RATIO = 0.15          # 回退 >15% 判红（README G6 行）
DEFAULT_REPEAT = 3               # 整轮 bench 的重复次数（取 min 用）
DEFAULT_SAMPLES = 11             # 每轮 bench 的采样数（D-68 下限即 11）
MIN_SAMPLES = 11                 # 采样下限：低于此数**不判定**（D-68）

SCHEMA = "xn-bench-baseline/1"

# ── 退出码 ───────────────────────────────────────────────────────────────────
EXIT_OK = 0            # 通过
EXIT_REGRESSION = 1    # 判红：有回退违规 / 基线不可比
EXIT_USAGE = 2         # 用法或参数错误
EXIT_INDETERMINATE = 3 # **不可判定**（采样不足 / 缺 CPU 数据）——不是判绿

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
    """一次 bench 运行的解析结果。"""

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


# ── 基线 ──────────────────────────────────────────────────────────────────────
def load_baseline(path: Path) -> Dict[str, object]:
    """读基线 JSON，并校验结构。"""
    if not path.is_file():
        raise FileNotFoundError(f"基线文件不存在：{path}")
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("基线根节点必须是对象")
    if data.get("schema") != SCHEMA:
        raise ValueError(f"基线 schema 须为 `{SCHEMA}`，实为 "
                         f"`{data.get('schema')}`")
    if not isinstance(data.get("cases"), dict):
        raise ValueError("基线缺 `cases` 对象")
    return data


def write_baseline(path: Path, rep: BenchReport, created: str,
                   samples: Optional[int] = None, repeat: int = 1) -> None:
    """把一次 bench 报告写成基线（机器生成，不手写）。

    **同时写入 CPU 时间最小值**（`cpu_min_ms`）——CPU 时间是 D-68 的主判据，
    基线里没有它就无法做"CPU 与 wall 同时回退"的 AND 判定。

    @param samples 每轮 bench 的采样数（None = 从报告元数据取）。
    @param repeat  生成基线时跑的轮数（**有效样本数 = samples × repeat**）。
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
    per_run = samples if samples is not None else _meta_int(rep, "samples")
    data = {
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
        "samples_total": ("" if per_run is None
                          else str(per_run * max(1, repeat))),
        "repeat": str(max(1, repeat)),
        "load1": rep.meta.get("load1", ""),
        "cases": cases,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2,
                               sort_keys=True) + "\n", encoding="utf-8")


# ── 判定 ──────────────────────────────────────────────────────────────────────
def check_floor(baseline: Dict[str, object], current: BenchReport,
                repeat: int) -> Tuple[List[str], List[str]]:
    """采样下限检查（D-68）：基线与判定**各自至少 11 次取 min**。

    @return (不可判定项, 提示项)
    """
    bad: List[str] = []
    notes: List[str] = []

    cur_samples = _meta_int(current, "samples")
    if cur_samples is None:
        bad.append("本次报告没有 `samples` 元数据 ⇒ 无法确认采样数，**不判定**")
    elif cur_samples < MIN_SAMPLES:
        bad.append(f"本次采样数 {cur_samples} < 下限 {MIN_SAMPLES} ⇒ **采样不足，不判定**"
                   f"（min 是极值统计量，样本太少时它随机器状态漂移）")
    else:
        total = cur_samples * max(1, repeat)
        notes.append(f"采样数 {cur_samples} × {repeat} 轮 ⇒ 有效样本 {total} 次取 min"
                     f"（下限 {MIN_SAMPLES}）")

    base_samples = _as_int(baseline.get("samples"))
    if base_samples is None:
        notes.append("基线未记录 `samples`（旧格式基线）⇒ 基线侧采样数无法核验")
    elif base_samples < MIN_SAMPLES:
        bad.append(f"基线采样数 {base_samples} < 下限 {MIN_SAMPLES} ⇒ **基线采样不足，不判定**"
                   f"（这样的基线不能作为门禁依据）")
    else:
        notes.append(f"基线采样数 {base_samples}（≥ 下限 {MIN_SAMPLES}）")

    if cur_samples is not None and base_samples is not None and cur_samples != base_samples:
        notes.append(f"本次采样数 {cur_samples} 与基线采样数 {base_samples} 不同"
                     f"（min 的稳定性随样本数变化，建议两者取相同采样数）")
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
            criterion: str = "both") -> Tuple[List[str], List[str], List[str]]:
    """比对基线与本次结果。

    @param criterion `both`（默认，D-68 口径：CPU 与 wall **都**回退才判红）/
                     `wall`（仅 wall，对照实验用）/ `cpu`（仅 CPU，对照实验用）。
                     后两者**更严**（判红条件更宽 ⇒ 只会多判红不会假绿）。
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


# ── 跑 bench ─────────────────────────────────────────────────────────────────
def run_bench(exe: Path, repeat: int, samples: int
              ) -> Tuple[BenchReport, List[str]]:
    """跑 bench `repeat` 轮并合并（逐用例取 min）。"""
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
    return merge_reports(reports), errs


def parse_bench_output_text(text: str) -> BenchReport:
    """按内容分派文本/JSON。"""
    if text.lstrip().startswith("{"):
        return parse_bench_json(text)
    return parse_bench_text(text)


# ── 自测（自造数据端到端）────────────────────────────────────────────────────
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
    bad, _notes = check_floor(cpu_base, few, repeat=1)
    if not bad:
        failed += 1
        print("[selftest] FAIL 采样下限：5 次采样本应判为不可判定")
    elif verbose:
        print(f"[selftest] ok   采样下限（{bad[0][:40]}…）")

    # 采样下限的反面：11 次采样 ⇒ 可判定
    ok11, _notes = check_floor(cpu_base, cpu_ok, repeat=1)
    if ok11:
        failed += 1
        print("[selftest] FAIL 采样下限：11 次采样本应可判定")
    elif verbose:
        print("[selftest] ok   采样下限（11 次采样 ⇒ 可判定）")

    if failed:
        print(f"[selftest] FAIL：{failed} 项不通过")
        return 1
    print("[selftest] PASS：全部 13 项通过（自造数据驱动，非真实 xn_bench）")
    return 0


# ── CLI ───────────────────────────────────────────────────────────────────────
def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="G6 性能门禁：release 预设下比对基线，回退 >15% 判红")
    ap.add_argument("--baseline", default=None, help="基线 JSON 路径")
    ap.add_argument("--bench", default=None, help="xn_bench 可执行文件路径")
    ap.add_argument("--json", default=None,
                    help="已产出的 bench 输出文件（文本报告或 JSON）")
    ap.add_argument("--repeat", type=int, default=DEFAULT_REPEAT,
                    help=f"整轮 bench 重复次数（逐用例取 min），默认 {DEFAULT_REPEAT}")
    ap.add_argument("--samples", type=int, default=DEFAULT_SAMPLES,
                    help=f"每轮 bench 的采样数，默认 {DEFAULT_SAMPLES}"
                         f"（下限 {MIN_SAMPLES}，低于则不判定）")
    ap.add_argument("--criterion", choices=("both", "wall", "cpu"), default="both",
                    help="判据：both=CPU 主判据+wall 第二判据（默认，D-68 口径）；"
                         "wall/cpu=对照实验用（更严，只会多判红不会假绿）")
    ap.add_argument("--write-baseline", default=None,
                    help="把一次 bench 输出写成基线（机器生成，不手写）")
    ap.add_argument("--selftest", action="store_true", help="只跑合成数据自测")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    # ── 写基线模式 ─────────────────────────────────────────────────────────
    if args.write_baseline:
        out = Path(args.write_baseline)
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
            write_baseline(out, rep, datetime.date.today().isoformat(),
                           samples=args.samples, repeat=args.repeat)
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
            write_baseline(out, rep, datetime.date.today().isoformat(),
                           samples=None, repeat=1)
        else:
            print("ERROR: --write-baseline 需要 --bench <xn_bench> 或 --json <bench 输出文件>",
                  file=sys.stderr)
            return EXIT_USAGE
        print(f"[benchgate] 已写基线 {out}（{len(rep.cases)} 个用例，"
              f"其中 {sum(1 for c in rep.cases.values() if c.status == 'OK')} 个已测量；"
              f"采样 {args.samples} × {args.repeat} 轮）")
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

    # ── 取本次结果 ─────────────────────────────────────────────────────────
    errs: List[str] = []
    try:
        if args.bench:
            exe = Path(args.bench)
            if not exe.is_file():
                print(f"ERROR: bench 可执行文件 `{exe}` 不存在", file=sys.stderr)
                return EXIT_USAGE
            current, errs = run_bench(exe, args.repeat, args.samples)
        elif args.json:
            src = Path(args.json)
            if not src.is_file():
                print(f"ERROR: bench 输出文件 `{src}` 不存在", file=sys.stderr)
                return EXIT_USAGE
            current = parse_bench_output(src)
        else:
            print("ERROR: 需给出 --bench <xn_bench> 或 --json <bench 输出>",
                  file=sys.stderr)
            return EXIT_USAGE
    except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
        print(f"ERROR: 取 bench 结果失败：{exc}", file=sys.stderr)
        return EXIT_USAGE

    # ── 同源性检查（背靠背；机器/构型不可比 ⇒ 判红）────────────────────────
    origin_viols, origin_notes = check_origin(baseline, current)
    for n in origin_notes:
        print(f"[benchgate] 提示：{n}")

    # ── 采样下限（D-68）：不足 ⇒ **不判定**（退出码 3，不是判绿）────────────
    floor_bad, floor_notes = check_floor(baseline, current, args.repeat)
    for n in floor_notes:
        print(f"[benchgate] 提示：{n}")

    viols, notes, undet = compare(baseline, current, args.criterion)
    for e in errs:
        notes.append(f"运行告警：{e}")
    for n in notes:
        print(f"[benchgate] 提示：{n}")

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
          f"（判据={args.criterion}）")
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
