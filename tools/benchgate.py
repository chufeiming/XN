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
 *      **采样的"取 min"是两层**：① bench 自身对每次测量取 min（聚合列
 *      `aggregate: min`）；② 本脚本对**整轮 bench 跑 repeat 次**，逐用例
 *      再取一次 min，抵消"整轮跑"层面的噪声（机器被别的进程挤、页缓存
 *      冷热等）。取 min 而非"取最后一次"——后者会把最差的一次当成常态。
 *
 *      **基线可比性是硬前置**：13 篇 §6 要求跨机器比对无效。故基线里记
 *      下 `build_type` / `cpu_model` / `compiler`；**机器或构型对不上 ⇒
 *      判红**（数字不可比，比出来的"回退"是假的）。编译器不同只告警——
 *      编译器升级通常让程序变快，真出现 >15% 回退仍值得追。
 *
 *      **非 release 构型判红**：dev 构型的耗时数字没有门禁意义
 *      （bench 自己也印 WARNING）。此处不"跳过"而是判红——G6 只认 release，
 *      在 dev 下跑出来的数字若被当成基线入库，基线本身就废了。
 *
 *      **基线格式（JSON，`schema: xn-bench-baseline/1`）**：
 *          {
 *            "schema": "xn-bench-baseline/1",
 *            "created": "2026-10-20",
 *            "build_type": "Release",
 *            "compiler": "gcc-15.2",
 *            "cpu_model": "unknown",
 *            "aggregate": "min",
 *            "cases": { "T-01": {"name": "...", "metric": "ms",
 *                               "min_ms": 12.345} }
 *          }
 *      基线由 `--write-baseline` 从一次 bench 报告**机器生成**，不手写。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/json/os/re/subprocess/sys/pathlib）
 *  导出:   CLI：benchgate.py --baseline <基线> --bench <xn_bench 可执行>
 *          CLI：benchgate.py --baseline <基线> --json <bench 输出文件>
 *          CLI：benchgate.py --write-baseline <基线> --json <bench 输出文件>
 *          CLI：benchgate.py --selftest
 *  不变量: 回退阈值恒为 15%（不暴露为命令行参数）；采样取 min 而非取末次；
 *          同一用例在多轮采样里取逐项 min；基线机器与当前机器不一致 ⇒ 判红
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（门禁工具组：补齐 README 已登记未实现的 G6 性能门禁）
==============================================================================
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
DEFAULT_SAMPLES = 3              # bench 内部每次测量的采样数

SCHEMA = "xn-bench-baseline/1"

# 报告数据行：id|name|metric|target|min_ms|median_ms|max_ms|samples|status
RE_ROW = re.compile(r"^(?P<id>[^|]+)\|(?P<name>[^|]*)\|(?P<metric>[^|]*)\|"
                    r"(?P<target>[^|]*)\|(?P<min>[^|]*)\|(?P<median>[^|]*)\|"
                    r"(?P<max>[^|]*)\|(?P<samples>[^|]*)\|(?P<status>[^|]*)$")
# 清单行：id|name|metric|target|status（`--list` 模式）
RE_LIST_ROW = re.compile(r"^(?P<id>[^|]+)\|(?P<name>[^|]*)\|(?P<metric>[^|]*)\|"
                         r"(?P<target>[^|]*)\|(?P<status>OK|MISSING)$")
RE_META = re.compile(r"^#\s*(?P<key>[A-Za-z_][A-Za-z0-9_ ]*?)\s*:\s*(?P<val>.*)$")


class BenchCase:
    """一个基准用例的一次测量结果。"""

    __slots__ = ("cid", "name", "metric", "target", "min_ms", "status")

    def __init__(self, cid: str, name: str, metric: str, target: str,
                 min_ms: Optional[float], status: str) -> None:
        self.cid = cid
        self.name = name
        self.metric = metric
        self.target = target
        self.min_ms = min_ms
        self.status = status

    def __repr__(self) -> str:            # pragma: no cover - 调试用
        return f"BenchCase({self.cid}, {self.min_ms}, {self.status})"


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
    """解析 `xn_bench` 的文本报告（`# XN bench report v1` 格式）。"""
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
        m = RE_ROW.match(line)
        if m:
            cid = m.group("id").strip()
            status = m.group("status").strip() or "OK"
            cases[cid] = BenchCase(
                cid, m.group("name").strip(), m.group("metric").strip(),
                m.group("target").strip(), _to_float(m.group("min")), status)
            continue
        m = RE_LIST_ROW.match(line)
        if m:
            cid = m.group("id").strip()
            cases[cid] = BenchCase(cid, m.group("name").strip(),
                                    m.group("metric").strip(),
                                    m.group("target").strip(), None,
                                    m.group("status").strip())
    return BenchReport(meta, cases)


def parse_bench_json(text: str) -> BenchReport:
    """解析 JSON 形态的 bench 输出（自测与外部工具链用）。

    结构：`{"meta": {...}, "cases": [{"id","name","metric","target",
    "min_ms","status"}, ...]}`。
    """
    data = json.loads(text)
    meta = {str(k): str(v) for k, v in (data.get("meta") or {}).items()}
    cases: Dict[str, BenchCase] = {}
    for c in data.get("cases") or []:
        cid = str(c.get("id", ""))
        if not cid:
            continue
        cases[cid] = BenchCase(
            cid, str(c.get("name", "")), str(c.get("metric", "")),
            str(c.get("target", "")), c.get("min_ms"), str(c.get("status", "OK")))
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
            if c.min_ms is None:
                continue
            if prev.min_ms is None or c.min_ms < prev.min_ms:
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


def write_baseline(path: Path, rep: BenchReport, created: str) -> None:
    """把一次 bench 报告写成基线（机器生成，不手写）。"""
    cases: Dict[str, Dict[str, object]] = {}
    for cid in sorted(rep.cases):
        c = rep.cases[cid]
        if c.status != "OK" or c.min_ms is None:
            continue                    # 未实现的用例不进基线
        cases[cid] = {"name": c.name, "metric": c.metric,
                      "target": c.target, "min_ms": c.min_ms}
    data = {
        "schema": SCHEMA,
        "created": created,
        "build_type": rep.meta.get("build_type", ""),
        "build_tag": rep.meta.get("build_tag", ""),
        "compiler": rep.meta.get("compiler", ""),
        "cpu_model": rep.meta.get("cpu_model", ""),
        "cpu_cores": rep.meta.get("cpu_cores", ""),
        "aggregate": rep.meta.get("aggregate", "min"),
        "cases": cases,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2,
                               sort_keys=True) + "\n", encoding="utf-8")


# ── 判定 ──────────────────────────────────────────────────────────────────────
def compare(baseline: Dict[str, object], current: BenchReport
            ) -> Tuple[List[str], List[str]]:
    """比对基线与本次结果 → (违规表, 提示表)。"""
    viols: List[str] = []
    notes: List[str] = []
    base_meta = {k: str(v) for k, v in baseline.items()
                 if k not in ("cases", "schema")}
    cur_meta = current.meta

    # ── 可比性前置 ─────────────────────────────────────────────────────────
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

    base_cases = baseline.get("cases") or {}
    if not isinstance(base_cases, dict):
        raise ValueError("基线 `cases` 必须是对象")
    for cid in sorted(base_cases):
        b = base_cases[cid] or {}
        base_ms = b.get("min_ms")
        cur = current.cases.get(cid)
        if cur is None or cur.status != "OK" or cur.min_ms is None:
            viols.append(f"用例 `{cid}` 在本次运行中缺失（基线有、现在没有）"
                         "——基准消失是回退，不得静默放行")
            continue
        metric = str(b.get("metric", cur.metric))
        if metric != "ms":
            # 非计时指标（check / bits）：只判"有没有跑成"，不套耗时阈值
            notes.append(f"用例 `{cid}`（metric=`{metric}`）已执行，"
                         "非计时指标不参与回退阈值")
            continue
        if not isinstance(base_ms, (int, float)) or base_ms <= 0:
            viols.append(f"用例 `{cid}` 的基线值非法（`{base_ms}`）"
                         "——基线须为正的毫秒数")
            continue
        ratio = (cur.min_ms - float(base_ms)) / float(base_ms)
        if ratio > REGRESSION_RATIO:
            viols.append(
                f"用例 `{cid}` 性能回退 {ratio * 100:.1f}%"
                f"（基线 {float(base_ms):.3f} ms → 本次 {cur.min_ms:.3f} ms），"
                f"超过 {REGRESSION_RATIO * 100:.0f}% 阈值")
        elif ratio > 0:
            notes.append(f"用例 `{cid}` 回退 {ratio * 100:.1f}%"
                         f"（未超 {REGRESSION_RATIO * 100:.0f}% 阈值）")
    for cid in sorted(current.cases):
        if cid not in base_cases:
            notes.append(f"用例 `{cid}` 不在基线中（新增用例，本次不参与判定）")
    return viols, notes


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
        viols, _notes = compare(baseline, merged)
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
    if failed:
        print(f"[selftest] FAIL：{failed} 项不通过")
        return 1
    print("[selftest] PASS：全部 5 项通过（自造数据驱动，非真实 xn_bench）")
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
                    help=f"bench 内部每次测量的采样数，默认 {DEFAULT_SAMPLES}")
    ap.add_argument("--write-baseline", default=None,
                    help="把一次 bench 输出写成基线（机器生成，不手写）")
    ap.add_argument("--selftest", action="store_true", help="只跑合成数据自测")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    # ── 写基线模式 ─────────────────────────────────────────────────────────
    if args.write_baseline:
        src = args.json
        if not src:
            print("ERROR: --write-baseline 需要 --json <bench 输出文件>",
                  file=sys.stderr)
            return 2
        src_path = Path(src)
        if not src_path.is_file():
            print(f"ERROR: bench 输出文件 `{src_path}` 不存在", file=sys.stderr)
            return 2
        try:
            rep = parse_bench_output(src_path)
        except (ValueError, json.JSONDecodeError) as exc:
            print(f"ERROR: 解析 bench 输出失败：{exc}", file=sys.stderr)
            return 2
        out = Path(args.write_baseline)
        write_baseline(out, rep, datetime.date.today().isoformat())
        print(f"[benchgate] 已写基线 {out}（{len(rep.cases)} 个用例，"
              f"其中 {sum(1 for c in rep.cases.values() if c.status == 'OK')} 个已测量）")
        return 0

    if not args.baseline:
        print("ERROR: 需给出 --baseline <基线>（或 --write-baseline / --selftest）",
              file=sys.stderr)
        return 2
    base_path = Path(args.baseline)
    try:
        baseline = load_baseline(base_path)
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        print(f"ERROR: 读基线失败：{exc}", file=sys.stderr)
        return 2

    # ── 取本次结果 ─────────────────────────────────────────────────────────
    errs: List[str] = []
    try:
        if args.bench:
            exe = Path(args.bench)
            if not exe.is_file():
                print(f"ERROR: bench 可执行文件 `{exe}` 不存在", file=sys.stderr)
                return 2
            current, errs = run_bench(exe, args.repeat, args.samples)
        elif args.json:
            src = Path(args.json)
            if not src.is_file():
                print(f"ERROR: bench 输出文件 `{src}` 不存在", file=sys.stderr)
                return 2
            current = parse_bench_output(src)
        else:
            print("ERROR: 需给出 --bench <xn_bench> 或 --json <bench 输出>",
                  file=sys.stderr)
            return 2
    except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
        print(f"ERROR: 取 bench 结果失败：{exc}", file=sys.stderr)
        return 2

    viols, notes = compare(baseline, current)
    for e in errs:
        notes.append(f"运行告警：{e}")
    for n in notes:
        print(f"[benchgate] 提示：{n}")
    if viols:
        for v in viols:
            print(f"[benchgate] 违规：{v}")
        print(f"[benchgate] FAIL：{len(viols)} 条违规")
        return 1
    print(f"[benchgate] PASS：{len(current.cases)} 个用例，"
          f"回退均未超 {REGRESSION_RATIO * 100:.0f}% 阈值")
    return 0


if __name__ == "__main__":
    sys.exit(main())
