#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   gatereg.py
 *  模块:   tools（工程工具） / gatereg（门禁注册表自检）
 *  职责:   核对 cmake/XNGates.cmake 的门禁注册块与冻结期望清单一致，且门禁脚本/
 *          基线文件**真的存在**（堵「门禁不见了」这个比「门禁红了」更危险的洞）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么必须有**：台账 6520 自己写了「**门禁『不见了』比『门禁红了』更危险**」，
 *      6521 的收口纪律是「必须显式核对测试清单（`ctest -N`），不能只看『全绿』」——
 *      而这条纪律**至今纯人工**。已实测的两个洞：
 *        ① `cmake/XNGates.cmake:105` 的 `NOT EXISTS` 分支会在 ABI 基线改名时
 *           **静默摘除 G5**（ctest 项数变少，但**仍然全绿**）；
 *        ② 删掉任何一条 `xn_add_gate` ⇒ ctest 项数变少，**仍然全绿**。
 *      ⇒ 「全绿」**不蕴含**「该有的门禁都在」⇒ 必须有一台**自己会红**的检查。
 *
 *      **判据（六条，缺一即红）**：
 *        ① 期望清单格式合法（`GATE` 行 6 段、`BASELINE` 行 5 段；理由/轮次/负责人
 *           三项**非空**——与 `tools/deadopts-bless.txt` 同形："裸条目进不来"）；
 *        ② `xn_add_gate(` 块数 == 期望清单 `GATE` 条数；
 *        ③ 逐项比对（按 **TEST 名**）：期望有而实际无 ⇒ 红（门禁不见了）；
 *           实际有而期望无 ⇒ 红（未登记的门禁）；同名但 SCRIPT/NAME 不同 ⇒ 红；
 *        ④ 每个门禁的 `SCRIPT` 文件**真的存在**（**先**查 `<root>/tools/<SCRIPT>`、
 *           **再**查 `<root>/<SCRIPT>` —— 与 `cmake/XNGates.cmake` 的
 *           `xn_add_gate` **逐字同序**：门禁脚本可住在自己的主题旁边）；
 *        ⑤ 每个期望基线文件**真的存在**（`<root>/<路径>`）；
 *        ⑥ **基线变量解析一致**：从 `CMakeLists.txt` 解析 `XN_ABI_BASELINE` /
 *           `XN_BENCH_BASELINE`，展开后必须指向期望清单登记的那个文件。
 *           ★ 这一条专门堵 ①：**基线改名 ⇒ 变量指向新文件 ⇒ 期望清单对不上 ⇒ 红**，
 *           而不会像现在这样让 G5 悄悄消失。
 *
 *      **只读仓库**：本脚本只读 `cmake/XNGates.cmake`、`CMakeLists.txt`、
 *      `tools/gatereg-expect.txt` 与被核对的文件**存在性**，不改动任何文件。
 *      `--selftest` 只在**临时目录**里造假例，不碰主树。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/json/os/re/sys/tempfile/pathlib）
 *  导出:   CLI：gatereg.py [--root <源码根>] [--gates <XNGates.cmake>]
 *                   [--expect <期望清单>] [--json] [--selftest]
 *  不变量: 只读仓库；期望清单的「理由/轮次/负责人」缺一即红；不静默跳过任何一条
 *          缺失的门禁或基线；输出顺序按（类别, 名称）稳定
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev1b **修解析缺陷：剥离 CMake 注释**（负责人 D-243 独立复验时
 *                   实测发现）。本工具的输入就是 `cmake/XNGates.cmake`，而**那个文件
 *                   自己的注释里会出现字面量 `xn_add_gate(`**（登记块的说明文字）
 *                   ⇒ ⇒ 旧解析器把**注释里那一次出现**当成注册块起点 ⇒ ⇒ 括号配平
 *                   失败 ⇒ ⇒ **实有块数被读成 0** ⇒ ⇒ 门禁报「22 个门禁全不见了」
 *                   ⇒ ⇒ **假红，且方向相反**（把「全在」报成「全没」）。
 *                   ⇒ 修法：解析前**剥离注释但保持字节位置不变**（注释内容换成空格、
 *                   换行保留）⇒ ⇒ 行号不变（报错仍指向真实行）⇒ ⇒ 注释里提到
 *                   `xn_add_gate(` 不再影响解析。
 *      2026-10-23  rev1  初版（W240 / P1：补「门禁注册表自检」这道缺失的机器检查）
 *      2026-10-23  rev1a **落位改为 `tools/gates/`**：本工具与 `output_baseline.py`
 *                   两个新 `.py` 若平铺在 `tools/` 下 ⇒ 同类文件 11 → **13** 个
 *                   ⇒ 超 plancheck L016 的**硬阈 12** ⇒ 门禁 G4 判红（实测）。
 *                   ⇒ 00 篇/工具自述的**规定处置**就是「须建聚合子目录」
 *                   ⇒ 本工具与同批新工具一并置于 `tools/gates/`（**不动他人文件、
 *                   不放宽任何判据**；`tools/` 直属 .py 仍为 11 个）。
 *      2026-10-23  rev2  （W300）**判据④ 支持「仓库根相对路径」的门禁脚本**
 *                   ＋ **新增自测 ⑪⑫**。
 *                   背景：`cmake/XNGates.cmake` 的注册辅助函数本波起支持**先
 *                   `tools/`、再仓库根**的两顺位解析（理由见该文件 rev6 记录）⇒
 *                   本工具的判据④ **必须同序**，否则会出现「门禁实际注册了、
 *                   注册表自检却判它脚本缺失」的**假红**（两处口径不一致）。
 *                   ⇒ ⑪ 正例（脚本住仓库根下 ⇒ 绿）＋ ⑫ 反例（两处都没有 ⇒ 红）
 *                   ⇒ ⑪⑫ 是**严格对照组**（同一份 cmake、同一份期望清单，
 *                   唯一差别＝那个脚本文件在不在）⇒ 差异只能归因于该文件。
 *==============================================================================
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple


def _find_root(start: Path) -> Path:
    """从 `start` 向上找仓库根（`CMakeLists.txt` + `include/XN` 齐备即算）。

    ⇒ 工具**放在哪一层都能定位仓库根**（本工具现居 `tools/gates/`）。
    """
    cur = start
    for _ in range(8):
        if (cur / "CMakeLists.txt").is_file() and (cur / "include" / "XN").is_dir():
            return cur
        if cur.parent == cur:
            break
        cur = cur.parent
    return start.parent.parent


TOOL_DIR = Path(__file__).resolve().parent
ROOT = _find_root(TOOL_DIR)

# ── 期望清单格式 ──────────────────────────────────────────────────────────────
# GATE    | <TEST 名> | <SCRIPT> | <理由> | <轮次> | <负责人>     （6 段）
# BASELINE| <仓库相对路径> | <理由> | <轮次> | <负责人>              （5 段）
# COUNT   | <门禁块数> | <GATE 条数> | <BASELINE 条数>          （4 段）
GATE_SEGMENTS = 6
BASELINE_SEGMENTS = 5
COUNT_SEGMENTS = 4
#: 期望清单里必须非空的三段（理由 / 轮次 / 负责人）——"裸条目进不来"
MANDATORY_TAIL = ("理由", "轮次", "负责人")

_KW_RE = re.compile(r"^\s*(NAME|SCRIPT|TEST|ARGS)\b\s*(.*)$")
_GATE_CALL_RE = re.compile(r"xn_add_gate\s*\(")


def strip_cmake_comments(text: str) -> str:
    """剥离 CMake 注释（`#` 到行尾），**但保持字节位置不变**。

    ★ **为什么必须有**（rev1b）：本工具的输入 `cmake/XNGates.cmake`
    **自己的注释里就会出现字面量 `xn_add_gate(`** ⇒ 不剥离 ⇒ 解析器把注释里那一次
    当成块起点 ⇒ 括号配平失败 ⇒ **实有块数被读成 0** ⇒ 门禁把「22 个门禁全在」
    报成「全不见了」⇒ **假红，且方向相反**。

    ⇒ 注释内容换成**空格**、**换行保留** ⇒ 长度不变 ⇒ **行号不变** ⇒ 报错定位
    仍指向真实行。
    ⇒ 双引号内的 `#` 不当注释（`"${A_SCRIPT}"` 之类）。
    """
    out: List[str] = []
    in_str = False
    i = 0
    n = len(text)
    while i < n:
        ch = text[i]
        if in_str:
            out.append(ch)
            if ch == '"':
                in_str = False
        elif ch == '"':
            in_str = True
            out.append(ch)
        elif ch == "#":
            while i < n and text[i] != "\n":
                out.append(" ")
                i += 1
            continue
        else:
            out.append(ch)
        i += 1
    return "".join(out)
_SET_RE = re.compile(
    r"^\s*set\s*\(\s*([A-Za-z_][A-Za-z0-9_]*)\s+(\"[^\"]*\"|[^\s\)]*)", re.M)
_PROJECT_VER_RE = re.compile(
    r"project\s*\(\s*XN\s+VERSION\s+([0-9]+)\.([0-9]+)\.([0-9]+)")


class Gate:
    """一个 `xn_add_gate(...)` 注册块。"""

    def __init__(self, name: str, script: str, test: str, line: int,
                 args_text: str) -> None:
        self.name = name
        self.script = script
        self.test = test
        self.line = line
        self.args_text = args_text

    def __repr__(self) -> str:                              # pragma: no cover
        return f"<Gate {self.test} <- {self.script} @{self.line}>"


# ── 解析 cmake/XNGates.cmake ─────────────────────────────────────────────────
def _match_paren(text: str, open_idx: int) -> int:
    """返回与 `text[open_idx]`（必须是 `(`）配对的 `)` 下标；找不到返回 -1。"""
    depth = 0
    in_str = False
    i = open_idx
    while i < len(text):
        ch = text[i]
        if in_str:
            if ch == '"':
                in_str = False
        elif ch == '"':
            in_str = True
        elif ch == "(":
            depth += 1
        elif ch == ")":
            depth -= 1
            if depth == 0:
                return i
        i += 1
    return -1


def parse_gates(cmake_text: str) -> Tuple[List[Gate], List[str]]:
    """解析全部 `xn_add_gate(` 块 ⇒ (门禁列表, 解析错误列表)。

    **容错口径**：块内缺 `NAME`/`SCRIPT` 时**不静默跳过**，而是记进错误列表
    （⇒ 判红）——否则「写坏了一个块」会退化成「门禁不见了」。
    """
    gates: List[Gate] = []
    errors: List[str] = []
    # ★ rev1b：解析前剥离注释（**长度不变** ⇒ 行号不变）⇒ 注释里提到
    #   `xn_add_gate(` 不会被误当成块起点（否则实有块数被读成 0 ⇒ 假红）。
    scan_text = strip_cmake_comments(cmake_text)
    pos = 0
    while True:
        m = _GATE_CALL_RE.search(scan_text, pos)
        if not m:
            break
        open_idx = m.end() - 1
        close_idx = _match_paren(scan_text, open_idx)
        if close_idx < 0:
            errors.append(f"第 {cmake_text.count(chr(10), 0, m.start()) + 1} 行："
                          f"`xn_add_gate(` 的括号未闭合")
            break
        block = cmake_text[open_idx + 1:close_idx]
        line_no = cmake_text.count("\n", 0, m.start()) + 1
        fields: Dict[str, str] = {}
        args_parts: List[str] = []
        in_args = False
        for raw in block.split("\n"):
            km = _KW_RE.match(raw)
            if km:
                kw = km.group(1)
                rest = km.group(2).strip()
                if kw == "ARGS":
                    in_args = True
                    args_parts = [rest] if rest else []
                    fields["ARGS"] = rest
                else:
                    in_args = False
                    fields[kw] = rest.strip('"')
            elif in_args and raw.strip():
                # ARGS 的续行（CMake 里 ARGS 可跨行）
                args_parts.append(raw.strip())
        args_text = " ".join(args_parts)
        name = fields.get("NAME", "")
        script = fields.get("SCRIPT", "")
        test = fields.get("TEST", "") or (f"xn_gate_{name}" if name else "")
        if not name:
            errors.append(f"第 {line_no} 行：门禁块缺 NAME")
        if not script:
            errors.append(f"第 {line_no} 行：门禁块缺 SCRIPT")
        gates.append(Gate(name, script, test, line_no, args_text))
        pos = close_idx + 1
    return gates, errors


# ── 解析期望清单 ──────────────────────────────────────────────────────────────
class ExpectEntry:
    """期望清单里的一条记录。"""

    def __init__(self, kind: str, ident: str, script: str, reason: str,
                 rnd: str, owner: str, line: int,
                 counts: Optional[Tuple[int, int, int]] = None) -> None:
        self.kind = kind
        self.ident = ident
        self.script = script
        self.reason = reason
        self.round = rnd
        self.owner = owner
        self.line = line
        #: 仅 `COUNT` 行有值：(门禁块数, GATE 条数, BASELINE 条数)
        self.counts = counts

    def __repr__(self) -> str:                              # pragma: no cover
        return f"<Expect {self.kind}:{self.ident}>"


def parse_expect(text: str, path: Path) -> Tuple[List[ExpectEntry], List[str]]:
    """解析期望清单 ⇒ (条目列表, 格式错误列表)。"""
    entries: List[ExpectEntry] = []
    errors: List[str] = []
    for ln, raw in enumerate(text.split("\n"), 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        parts = [p.strip() for p in s.split("|")]
        rule = parts[0]
        if rule == "GATE":
            if len(parts) != GATE_SEGMENTS:
                errors.append(f"{path.as_posix()}:{ln}: GATE 行须 {GATE_SEGMENTS} 段"
                              f"（TEST|SCRIPT|理由|轮次|负责人），实为 {len(parts)} 段")
                continue
            _, test, script, reason, rnd, owner = parts
            if not reason or not rnd or not owner:
                errors.append(f"{path.as_posix()}:{ln}: GATE 条目缺"
                              f"{'/'.join(MANDATORY_TAIL)}（三段缺一即拒收）")
                continue
            entries.append(ExpectEntry("GATE", test, script, reason, rnd, owner, ln))
        elif rule == "BASELINE":
            if len(parts) != BASELINE_SEGMENTS:
                errors.append(f"{path.as_posix()}:{ln}: BASELINE 行须 "
                              f"{BASELINE_SEGMENTS} 段（路径|理由|轮次|负责人），"
                              f"实为 {len(parts)} 段")
                continue
            _, rel, reason, rnd, owner = parts
            if not reason or not rnd or not owner:
                errors.append(f"{path.as_posix()}:{ln}: BASELINE 条目缺"
                              f"{'/'.join(MANDATORY_TAIL)}（三段缺一即拒收）")
                continue
            entries.append(ExpectEntry("BASELINE", rel, "", reason, rnd, owner, ln))
        elif rule == "COUNT":
            # ★ W272：表头数字**机器可核**（不再写会过期的散文数字）。
            if len(parts) != COUNT_SEGMENTS:
                errors.append(f"{path.as_posix()}:{ln}: COUNT 行须 "
                              f"{COUNT_SEGMENTS} 段（门禁块数|GATE 条数|"
                              f"BASELINE 条数），实为 {len(parts)} 段")
                continue
            _, n_gates, n_list, n_bases = parts
            try:
                counts = (int(n_gates), int(n_list), int(n_bases))
            except ValueError:
                errors.append(f"{path.as_posix()}:{ln}: COUNT 行的三个数字必须是"
                              f"整数（实为 `{n_gates}`/`{n_list}`/`{n_bases}`）")
                continue
            entries.append(ExpectEntry("COUNT", "COUNT", "", "", "", "", ln,
                                        counts=counts))
        else:
            errors.append(f"{path.as_posix()}:{ln}: 规则号须为 GATE/BASELINE/COUNT，"
                          f"实为 `{rule}`")
    return entries, errors


# ── CMake 变量解析（堵「基线改名 ⇒ 门禁静默消失」）────────────────────────────
def parse_cmake_vars(cmake_text: str, root: Path) -> Dict[str, str]:
    """解析 `set(...)` 与 `project(... VERSION ...)` ⇒ 变量表。"""
    variables: Dict[str, str] = {}
    for m in _SET_RE.finditer(cmake_text):
        variables[m.group(1)] = m.group(2).strip('"')
    pm = _PROJECT_VER_RE.search(cmake_text)
    if pm:
        variables["PROJECT_VERSION_MAJOR"] = pm.group(1)
        variables["PROJECT_VERSION_MINOR"] = pm.group(2)
        variables["PROJECT_VERSION_PATCH"] = pm.group(3)
    variables["CMAKE_CURRENT_SOURCE_DIR"] = str(root)
    return variables


def expand_cmake(value: str, variables: Dict[str, str], depth: int = 0) -> str:
    """展开 `${VAR}` 引用（递归，带深度上限）。未定义的变量保持原样。"""
    if depth > 12:
        return value

    def sub(m: "re.Match[str]") -> str:
        name = m.group(1)
        if name in variables:
            return expand_cmake(variables[name], variables, depth + 1)
        return m.group(0)

    return re.sub(r"\$\{([A-Za-z_][A-Za-z0-9_]*)\}", sub, value)


def rel_to_root(path: Path, root: Path) -> Optional[str]:
    """把绝对路径转成仓库相对路径（POSIX 风格）；不在仓库内返回 None。"""
    try:
        return path.resolve().relative_to(root.resolve()).as_posix()
    except ValueError:
        return None


# ── 主判据 ────────────────────────────────────────────────────────────────────
def check(root: Path, gates_path: Path, expect_path: Path) -> Dict[str, object]:
    """跑六条判据 ⇒ 结果字典（`violations` 为违规总数）。"""
    violations: List[str] = []
    notes: List[str] = []

    if not gates_path.is_file():
        return {"violations": 1, "violation_list": [f"门禁注册文件不存在："
                                                     f"{gates_path.as_posix()}"],
                "notes": [], "gates": [], "expect": []}
    if not expect_path.is_file():
        return {"violations": 1, "violation_list": [f"期望清单不存在："
                                                     f"{expect_path.as_posix()}"],
                "notes": [], "gates": [], "expect": []}

    cmake_text = gates_path.read_text(encoding="utf-8")
    gates, parse_errors = parse_gates(cmake_text)
    expect_text = expect_path.read_text(encoding="utf-8")
    expect, expect_errors = parse_expect(expect_text, expect_path)
    violations.extend(parse_errors)
    violations.extend(expect_errors)

    exp_gates = [e for e in expect if e.kind == "GATE"]
    exp_bases = [e for e in expect if e.kind == "BASELINE"]
    exp_counts = [e for e in expect if e.kind == "COUNT"]

    # ② 块数一致
    if len(gates) != len(exp_gates):
        violations.append(f"门禁块数不符：`cmake/XNGates.cmake` 实有 "
                          f"{len(gates)} 个 `xn_add_gate(` 块，期望清单登记 "
                          f"{len(exp_gates)} 条 ⇒ 差 {len(gates) - len(exp_gates):+d}")
    # ②' ★ W272：**表头数字机器可核**（COUNT 行）——不再写会过期的散文数字。
    #   ⚠️ **ctest 项数不在此列**：它随构型变（dev 不注册 benchgate）⇒
    #   「某次运行的 ctest 项数」由 `tools/gates/gateitems.py` 在**构型级**核对。
    if len(exp_counts) != 1:
        violations.append(f"期望清单里必须**恰好一条** `COUNT` 行（表头数字必须"
                          f"机器可核），实为 {len(exp_counts)} 条")
    else:
        want = exp_counts[0].counts or (0, 0, 0)
        got = (len(gates), len(exp_gates), len(exp_bases))
        if want != got:
            violations.append(f"**期望清单的 COUNT 行已过期**：声明 "
                              f"门禁块={want[0]} / GATE 条={want[1]} / "
                              f"BASELINE 条={want[2]}，实有 "
                              f"{got[0]} / {got[1]} / {got[2]} ⇒ **判红**"
                              f"（不许靠改判据求绿 ⇒ 请把 COUNT 行改成实有数）")
    # ③ 逐项比对
    actual_by_test = {g.test: g for g in gates if g.test}
    exp_by_test = {e.ident: e for e in exp_gates}
    for test in sorted(exp_by_test):
        if test not in actual_by_test:
            violations.append(f"**门禁不见了**：期望清单登记 `{test}`，"
                              f"但 `cmake/XNGates.cmake` 里没有对应注册块")
    for test in sorted(actual_by_test):
        if test not in exp_by_test:
            violations.append(f"**未登记的门禁**：`cmake/XNGates.cmake` 注册了 "
                              f"`{test}`，期望清单里没有")
    for test in sorted(set(actual_by_test) & set(exp_by_test)):
        act = actual_by_test[test]
        exp = exp_by_test[test]
        if act.script != exp.script:
            violations.append(f"`{test}` 的 SCRIPT 不符：实为 `{act.script}`，"
                              f"期望 `{exp.script}`")
        if exp.script and act.name and act.name not in act.script:
            # NAME 与 SCRIPT 文件名不一致不必然是错（NAME 是逻辑名），只作提示
            notes.append(f"`{test}`：NAME=`{act.name}` 与 SCRIPT=`{act.script}` "
                         f"不同名（仅提示）")

    # ④ SCRIPT 文件存在
    #   ★ 解析顺序与 `cmake/XNGates.cmake` 的 `xn_add_gate` **逐字一致**：
    #   **先 `<root>/tools/<SCRIPT>`，再 `<root>/<SCRIPT>`** ⇒ 门禁脚本可以住在
    #   自己的主题旁边（如 `tests/Contract/scan_enums.py`）而不必搬进 `tools/`。
    #   ⇒ 两处都找不到 ⇒ 判红（与 `xn_add_gate` 的 NOT EXISTS 分支同一条洞）。
    for gate in gates:
        if not gate.script:
            continue
        p_tools = root / "tools" / gate.script
        p_root = root / gate.script
        if p_tools.is_file() or p_root.is_file():
            continue
        violations.append(f"**门禁脚本缺失**：`{gate.test}` 的 SCRIPT "
                          f"`{gate.script}` 在 {p_tools.as_posix()} 与 "
                          f"{p_root.as_posix()} **都不存在**"
                          f" ⇒ 该门禁会被 `xn_add_gate` 的 NOT EXISTS 分支"
                          f"**静默摘除**")

    # ⑤ 基线文件存在
    for entry in exp_bases:
        base_path = root / entry.ident
        if not base_path.is_file():
            violations.append(f"**基线文件缺失**：期望清单登记的基线 "
                              f"`{entry.ident}` 在 {base_path.as_posix()} 不存在"
                              f" ⇒ 依赖它的门禁会被**静默摘除**")

    # ⑥ 基线变量解析一致（CMakeLists.txt 的变量必须指向期望清单登记的文件）
    cmake_lists = root / "CMakeLists.txt"
    if cmake_lists.is_file():
        variables = parse_cmake_vars(
            cmake_lists.read_text(encoding="utf-8"), root)
        for var in ("XN_ABI_BASELINE", "XN_BENCH_BASELINE"):
            if var not in variables:
                violations.append(f"`CMakeLists.txt` 里没有 `set({var} ...)` "
                                  f"⇒ 无法核对基线路径（基线可能已被改名/摘除）")
                continue
            expanded = expand_cmake(variables[var], variables)
            rel = rel_to_root(Path(expanded), root)
            if rel is None:
                violations.append(f"`{var}` 解析出的路径 `{expanded}` 不在仓库内")
                continue
            if rel not in [e.ident for e in exp_bases]:
                violations.append(f"`{var}` 指向 `{rel}`，但期望清单登记的基线是 "
                                  f"{sorted(e.ident for e in exp_bases)}"
                                  f" ⇒ **基线已被改名**（G5/G6 会因此**静默摘除**）")
    else:
        violations.append(f"找不到 `{cmake_lists.as_posix()}` ⇒ 无法核对基线路径")

    return {
        "violations": len(violations),
        "violation_list": violations,
        "notes": notes,
        "gates": [{"name": g.name, "script": g.script, "test": g.test,
                   "line": g.line} for g in gates],
        "expect": [{"kind": e.kind, "ident": e.ident, "script": e.script,
                    "line": e.line} for e in expect],
        "gate_count": len(gates),
        "expect_gate_count": len(exp_gates),
        "expect_baseline_count": len(exp_bases),
        "expect_count_row": (exp_counts[0].counts if exp_counts else None),
    }


def report(res: Dict[str, object], as_json: bool) -> int:
    """打印结果并返回退出码（0 = 全过；1 = 有违规）。"""
    if as_json:
        print(json.dumps(res, ensure_ascii=False, indent=2, sort_keys=True))
        return 1 if res["violations"] else 0
    print("XN · 门禁注册表自检（堵「门禁不见了」）")
    print(f"  注册文件：{res.get('gates_path', '')}".rstrip())
    print(f"  实际门禁块数：{res.get('gate_count', 0)}"
          f"   期望清单登记：{res.get('expect_gate_count', 0)} 条门禁"
          f" + {res.get('expect_baseline_count', 0)} 条基线")
    cr = res.get("expect_count_row")
    if cr:
        print(f"  期望清单 COUNT 行（机器可核）：门禁块={cr[0]} / GATE 条={cr[1]}"
              f" / BASELINE 条={cr[2]}")
    else:
        print("  期望清单 COUNT 行：**缺失** ⇒ 表头数字不可机器核 ⇒ 判红")
    for g in res.get("gates", []):
        print(f"    - {g['test']:<34s} ← {g['script']:<24s}（第 {g['line']} 行）")
    for n in res.get("notes", []):
        print(f"  ⚠ {n}")
    if res["violations"]:
        print(f"  ✗ 违规：{res['violations']} 条")
        for v in res["violation_list"]:
            print(f"    - {v}")
    else:
        print("  ✓ 违规：0 条 ⇒ 注册表与期望清单一致，门禁脚本与基线文件均在位")
    print(f"  合计违规：{res['violations']} 条 ⇒ "
          f"{'红' if res['violations'] else '绿'}")
    return 1 if res["violations"] else 0


# ── selftest 夹具的版本口径（单一来源）──────────────────────────────────────
# ★ W300：夹具的版本号**只声明一处**（`_ST_VERSION`），其余全部由它派生 ⇒
#   ① 正例两侧恒等（基线版本演进时**不会假红**）；
#   ⑦ 改名目标恒与「期望清单钉住的值」不同（**不会退化成恒等 ⇒ 不会假绿**）。
#   夹具版本**以本仓 `CMakeLists.txt` 为准**（能定位到仓库时）⇒ 夹具永不与仓库漂移；
#   仓外独立跑（`python3 tools/gates/gatereg.py --selftest`）时退回合成占位版本
#   `0.0.0` —— 该值**不承载任何仓库事实**，只保证合成树内部自洽。
def _detect_fixture_version() -> str:
    """取夹具版本号：本仓 `project(... VERSION x.y.z)` 的值；取不到则用合成占位。"""
    cm = ROOT / "CMakeLists.txt"
    if cm.is_file():
        m = re.search(r"project\s*\([^)]*?\bVERSION\s+([0-9]+\.[0-9]+\.[0-9]+)",
                      cm.read_text(encoding="utf-8"), re.S)
        if m:
            return m.group(1)
    return "0.0.0"


_ST_VERSION = _detect_fixture_version()
_ST_ABI_BASELINE = f"docs/ABI/XN_{_ST_VERSION}-abi.txt"
_ST_BENCH_BASELINE = "docs/BENCH/baseline-medium.json"

#: ★ **公开**给同目录的 `gateitems.py` 复用（避免第二处**写死版本号**）。
#: ⇒ 夹具里的基线路径**一律由本仓 `CMakeLists.txt` 派生** ⇒ 版本演进后夹具恒成立
#: ⇒ 也杜绝了「夹具写死旧版本 ⇒ 变异退化成恒等 ⇒ 反例变正例 ⇒ 假绿」那类洞。
FIXTURE_VERSION = _ST_VERSION
FIXTURE_ABI_BASELINE = _ST_ABI_BASELINE


# ── selftest（判据自测：合成正反例，不碰主树）────────────────────────────────
SELFTEST_GATES_CMAKE = """\
set(XN_TOOLS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/tools")

xn_add_gate(
    NAME    depscan
    SCRIPT  depscan.py
    TEST    xn_gate_depscan
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

xn_add_gate(
    NAME    abi
    SCRIPT  abi.py
    TEST    xn_gate_abi
    ARGS    --check --baseline "${XN_ABI_BASELINE}"
            --root "${CMAKE_CURRENT_SOURCE_DIR}/include/XN")
"""

SELFTEST_CMAKE_LISTS = f"""\
project(XN
        VERSION {_ST_VERSION}
        LANGUAGES CXX)
set(XN_VERSION_MAJOR ${{PROJECT_VERSION_MAJOR}})
set(XN_VERSION_MINOR ${{PROJECT_VERSION_MINOR}})
set(XN_VERSION_PATCH ${{PROJECT_VERSION_PATCH}})
set(XN_VERSION "${{XN_VERSION_MAJOR}}.${{XN_VERSION_MINOR}}.${{XN_VERSION_PATCH}}")
set(XN_ABI_BASELINE "${{CMAKE_CURRENT_SOURCE_DIR}}/docs/ABI/XN_${{XN_VERSION}}-abi.txt")
set(XN_BENCH_BASELINE "${{CMAKE_CURRENT_SOURCE_DIR}}/{_ST_BENCH_BASELINE}")
"""

SELFTEST_EXPECT = f"""\
# XN 门禁注册表冻结清单（自测夹具）
GATE | xn_gate_depscan | depscan.py | G4 依赖只向下 | W240 | 测试
GATE | xn_gate_abi | abi.py | G5 ABI 快照冻结 | W240 | 测试
BASELINE | {_ST_ABI_BASELINE} | G5 的 ABI 基线 | W240 | 测试
BASELINE | {_ST_BENCH_BASELINE} | G6 的性能基线 | W240 | 测试
COUNT | 2 | 2 | 2
"""


# ★ W300：门禁脚本**住在仓库根下**（住在自己的主题旁边，如
#   `tests/Contract/scan_enums.py`）⇒ 判据④ 的**两顺位解析**
#   （先 `tools/`、再仓库根）必须认它 ⇒ 下面这对夹具是 ⑪⑫ 的**对照组**。
_ST_ROOT_SCRIPT = "tests/Contract/scan_enums.py"

SELFTEST_GATES_CMAKE_ROOT_SCRIPT = """\
set(XN_TOOLS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/tools")

xn_add_gate(
    NAME    depscan
    SCRIPT  depscan.py
    TEST    xn_gate_depscan
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

xn_add_gate(
    NAME    scan_enums
    SCRIPT  tests/Contract/scan_enums.py
    TEST    xn_gate_scan_enums
    ARGS    --gate --root "${CMAKE_CURRENT_SOURCE_DIR}")
"""

# ★ 基线路径**由夹具常量派生**（`_ST_ABI_BASELINE` / `_ST_BENCH_BASELINE`）⇒
#   **不写死任何版本字面量** ⇒ 版本演进后本夹具恒成立。
SELFTEST_EXPECT_ROOT_SCRIPT = f"""\
# XN 门禁注册表冻结清单（自测夹具：含住在仓库根下的门禁脚本）
GATE | xn_gate_depscan | depscan.py | G4 依赖只向下 | W240 | 测试
GATE | xn_gate_scan_enums | tests/Contract/scan_enums.py | GK 契约枚举覆盖门禁 | W300 | 测试
BASELINE | {_ST_ABI_BASELINE} | G5 的 ABI 基线 | W240 | 测试
BASELINE | {_ST_BENCH_BASELINE} | G6 的性能基线 | W240 | 测试
COUNT | 2 | 2 | 2
"""


def _make_fixture(root: Path, *, gates_cmake: str = SELFTEST_GATES_CMAKE,
                  expect: str = SELFTEST_EXPECT,
                  cmake_lists: str = SELFTEST_CMAKE_LISTS,
                  scripts: Sequence[str] = ("depscan.py", "abi.py"),
                  root_scripts: Sequence[str] = (),
                  baselines: Sequence[str] = (_ST_ABI_BASELINE,
                                              _ST_BENCH_BASELINE)
                  ) -> Tuple[Path, Path]:
    """造一棵合成树（临时目录用）⇒ (gates 路径, expect 路径)。

    ★ `root_scripts`：造**住在仓库根下**的门禁脚本（如 `tests/Contract/xxx.py`）
      —— 用于钉住判据④ 的**两顺位解析**（先 `tools/`、再仓库根）。
    """
    (root / "cmake").mkdir(parents=True, exist_ok=True)
    (root / "tools").mkdir(parents=True, exist_ok=True)
    gates = root / "cmake" / "XNGates.cmake"
    gates.write_text(gates_cmake, encoding="utf-8")
    exp = root / "tools" / "gatereg-expect.txt"
    exp.write_text(expect, encoding="utf-8")
    (root / "CMakeLists.txt").write_text(cmake_lists, encoding="utf-8")
    for s in scripts:
        (root / "tools" / s).write_text("# selftest fixture\n", encoding="utf-8")
    for s in root_scripts:
        p = root / s
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("# selftest fixture\n", encoding="utf-8")
    for b in baselines:
        p = root / b
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("# selftest fixture\n", encoding="utf-8")
    return gates, exp


def selftest() -> int:
    """用合成正反例钉住判据的两侧行为。

    **必须两侧都钉**：① 正例（注册表一致 ⇒ 绿）；② 期望清单少一条 ⇒ 红；
    ③ 期望清单多一条 ⇒ 红；④ 门禁脚本文件缺失 ⇒ 红；⑤ 基线文件缺失 ⇒ 红；
    ⑥ 从 cmake 文件里删掉一个注册块 ⇒ 红；⑦ 基线文件改名（变量指向新名）
    ⇒ 红（这正是「G5 静默消失」那条洞）；⑧ 期望清单格式坏 ⇒ 红；
    ⑨ COUNT 行过期 ⇒ 红；⑩ COUNT 行缺失 ⇒ 红；
    ⑪ **门禁脚本住在仓库根下**（如 `tests/Contract/scan_enums.py`）⇒ 绿
    （判据④ 的**两顺位解析**：先 `tools/`、再仓库根 —— 与 `cmake/XNGates.cmake`
    的 `xn_add_gate` **逐字同序**）；⑫ 该脚本**两处都不存在** ⇒ 红
    （⑪ 与 ⑫ 是**严格对照组**：同一份 cmake、同一份期望清单，唯一差别＝文件在不在）。

    ★ W300：**每个「把夹具改坏」的变异都要过 `mut()` 这道关** ——
    变异若退化成恒等（改坏之后与改坏之前逐字相同），那条反例其实**还是正例**
    ⇒ 夹具**假绿**（判据没有牙却报绿）。本轮实况：⑦ 号反例把改名目标写死成
    与期望清单**同值**的版本号 ⇒ 变异恒等 ⇒ 实得 0 条违规 ⇒ 夹具自毁。
    """
    bad = 0

    def chk(name: str, cond: bool, detail: str = "") -> None:
        nonlocal bad
        if cond:
            print(f"  selftest OK    {name}")
        else:
            print(f"  selftest FAILED {name}：{detail}")
            bad += 1

    def mut(before: str, after: str, what: str) -> str:
        """★ W300：断言「变异**真的发生**了」—— 变异退化成恒等 ⇒ 反例变正例 ⇒ 假绿。"""
        if before == after:
            chk(f"变异有效性：{what} 的变异**未生效**", False,
                "变异前后文本逐字相同 ⇒ 该反例已退化成正例（假绿）")
        return after

    with tempfile.TemporaryDirectory(prefix="xn_gatereg_st_") as td:
        base = Path(td)

        # ① 正例：一切一致 ⇒ 绿
        r1 = base / "ok"
        g1, e1 = _make_fixture(r1)
        res_ok = check(r1, g1, e1)
        chk("① 注册表与期望清单一致 ⇒ 绿（正例）",
            res_ok["violations"] == 0,
            f"实得 {res_ok['violations']} 条违规：{res_ok['violation_list']}")

        # ② 期望清单少一条 ⇒ 红（实际多出一道**未登记**的门禁）
        r2 = base / "missing_expect"
        expect2 = mut(SELFTEST_EXPECT,
                       "\n".join(l for l in SELFTEST_EXPECT.split("\n")
                                 if "xn_gate_abi |" not in l),
                       "② 期望清单少一条")
        g2, e2 = _make_fixture(r2, expect=expect2)
        res2 = check(r2, g2, e2)
        chk("② 期望清单少一条 ⇒ 红（反例）",
            res2["violations"] > 0
            and any("未登记" in v for v in res2["violation_list"]),
            f"实得 {res2['violations']} 条违规：{res2['violation_list']}")

        # ③ 期望清单多一条 ⇒ 红（实际**没有**这一道门禁 ⇒ 门禁不见了）
        r3 = base / "extra_expect"
        expect3 = mut(SELFTEST_EXPECT,
                       SELFTEST_EXPECT + (
                           "GATE | xn_gate_ghostapi | ghostapi.py | 多出来的一条 "
                           "| W240 | 测试\n"),
                       "③ 期望清单多一条")
        g3, e3 = _make_fixture(r3, expect=expect3)
        res3 = check(r3, g3, e3)
        chk("③ 期望清单多一条 ⇒ 红（反例）",
            res3["violations"] > 0
            and any("不见了" in v for v in res3["violation_list"]),
            f"实得 {res3['violations']} 条违规：{res3['violation_list']}")

        # ④ 门禁脚本文件缺失 ⇒ 红
        r4 = base / "no_script"
        g4, e4 = _make_fixture(r4, scripts=("depscan.py",))
        res4 = check(r4, g4, e4)
        chk("④ 门禁 SCRIPT 文件缺失 ⇒ 红（反例）",
            res4["violations"] > 0
            and any("脚本缺失" in v for v in res4["violation_list"]),
            f"实得 {res4['violations']} 条违规：{res4['violation_list']}")

        # ⑤ 基线文件缺失 ⇒ 红
        r5 = base / "no_baseline"
        g5, e5 = _make_fixture(r5, baselines=("docs/BENCH/baseline-medium.json",))
        res5 = check(r5, g5, e5)
        chk("⑤ 基线文件缺失 ⇒ 红（反例）",
            res5["violations"] > 0
            and any("基线文件缺失" in v for v in res5["violation_list"]),
            f"实得 {res5['violations']} 条违规：{res5['violation_list']}")

        # ⑥ 从 cmake 文件里删掉一个注册块 ⇒ 红（= 「门禁不见了」）
        r6 = base / "no_block"
        cmake6 = mut(SELFTEST_GATES_CMAKE,
                      SELFTEST_GATES_CMAKE.split("xn_add_gate(")[0],
                      "⑥ 删掉一个注册块")
        g6, e6 = _make_fixture(r6, gates_cmake=cmake6)
        res6 = check(r6, g6, e6)
        chk("⑥ cmake 里删掉一个注册块 ⇒ 红（反例）",
            res6["violations"] > 0
            and any("不见了" in v for v in res6["violation_list"]),
            f"实得 {res6['violations']} 条违规：{res6['violation_list']}")

        # ⑦ 基线改名（CMake 变量指向新名，旧名文件仍在）⇒ 红
        #  ★ W300：**改名目标由夹具常量派生**（`_ST_ABI_BASELINE` 追加 `-renamed`），
        #    **不写死任何版本字面量** ⇒ 基线版本演进后本反例恒成立。
        #    （原写法把改名目标写死成与期望清单**同值**的版本号 ⇒ 变异恒等
        #      ⇒ 反例其实还是正例 ⇒ 夹具假绿；且版本一升夹具即自毁。）
        #    改名后的文件**照样造出来** ⇒ 该反例只暴露「改名」这一条缺陷。
        r7 = base / "renamed_baseline"
        renamed_abi = f"{_ST_ABI_BASELINE}-renamed"
        cmake7 = mut(
            SELFTEST_CMAKE_LISTS,
            re.sub(r"^set\(XN_ABI_BASELINE\s+.*$",
                   lambda _m: ('set(XN_ABI_BASELINE '
                               '"${CMAKE_CURRENT_SOURCE_DIR}/'
                               + renamed_abi + '")'),
                   SELFTEST_CMAKE_LISTS, count=1, flags=re.M),
            "⑦ 基线改名")
        g7, e7 = _make_fixture(r7, cmake_lists=cmake7,
                               baselines=(_ST_ABI_BASELINE, _ST_BENCH_BASELINE,
                                         renamed_abi))
        res7 = check(r7, g7, e7)
        chk("⑦ 基线被改名（变量指向新文件）⇒ 红（反例）",
            res7["violations"] > 0
            and any("基线已被改名" in v for v in res7["violation_list"]),
            f"实得 {res7['violations']} 条违规：{res7['violation_list']}")

        # ⑧ 期望清单自身格式坏（缺「负责人」）⇒ 红
        r8 = base / "bad_expect"
        expect8 = mut(SELFTEST_EXPECT,
                       SELFTEST_EXPECT.replace(
                           "GATE | xn_gate_abi | abi.py | G5 ABI 快照冻结 "
                           "| W240 | 测试",
                           "GATE | xn_gate_abi | abi.py | G5 ABI 快照冻结 | W240 |"),
                       "⑧ 期望清单缺「负责人」")
        g8, e8 = _make_fixture(r8, expect=expect8)
        res8 = check(r8, g8, e8)
        chk("⑧ 期望清单缺「负责人」⇒ 红（反例）",
            res8["violations"] > 0
            and any("负责人" in v for v in res8["violation_list"]),
            f"实得 {res8['violations']} 条违规：{res8['violation_list']}")

        # ⑨ ★ W272：**COUNT 行过期**（表头数字写成旧值）⇒ 红
        r9 = base / "stale_count"
        expect9 = mut(SELFTEST_EXPECT,
                       SELFTEST_EXPECT.replace("COUNT | 2 | 2 | 2",
                                               "COUNT | 22 | 23 | 2"),
                       "⑨ COUNT 行过期")
        g9, e9 = _make_fixture(r9, expect=expect9)
        res9 = check(r9, g9, e9)
        chk("⑨ COUNT 行过期 ⇒ 红（反例）",
            res9["violations"] > 0
            and any("COUNT 行已过期" in v for v in res9["violation_list"]),
            f"实得 {res9['violations']} 条违规：{res9['violation_list']}")

        # ⑩ ★ W272：**COUNT 行缺失** ⇒ 红（表头数字必须机器可核）
        r10 = base / "no_count"
        expect10 = mut(SELFTEST_EXPECT,
                        "\n".join(l for l in SELFTEST_EXPECT.split("\n")
                                  if not l.startswith("COUNT")),
                        "⑩ COUNT 行缺失")
        g10, e10 = _make_fixture(r10, expect=expect10)
        res10 = check(r10, g10, e10)
        chk("⑩ COUNT 行缺失 ⇒ 红（反例）",
            res10["violations"] > 0
            and any("COUNT" in v for v in res10["violation_list"]),
            f"实得 {res10['violations']} 条违规：{res10['violation_list']}")

        # ⑪ ★ W300：门禁脚本**住在仓库根下**（如 `tests/Contract/scan_enums.py`）
        #    ⇒ 判据④ 的**两顺位解析**（先 `tools/`、再仓库根）必须认它 ⇒ 绿。
        #    ★ 与 ⑫ 是**严格对照组**：两块用**同一份** cmake 与**同一份**期望清单，
        #      **唯一差别**＝那个脚本文件在不在 ⇒ ⇒ 两者的差异只能归因于该文件。
        r11 = base / "root_script"
        g11, e11 = _make_fixture(r11,
                                 gates_cmake=SELFTEST_GATES_CMAKE_ROOT_SCRIPT,
                                 expect=SELFTEST_EXPECT_ROOT_SCRIPT,
                                 scripts=("depscan.py",),
                                 root_scripts=(_ST_ROOT_SCRIPT,))
        res11 = check(r11, g11, e11)
        chk("⑪ 门禁脚本住在仓库根下 ⇒ 绿（正例）",
            res11["violations"] == 0,
            f"实得 {res11['violations']} 条违规：{res11['violation_list']}")

        # ⑫ ★ W300：同一个脚本**两处都不存在** ⇒ 红（点名「门禁脚本缺失」）
        r12 = base / "root_script_missing"
        g12, e12 = _make_fixture(r12,
                                 gates_cmake=SELFTEST_GATES_CMAKE_ROOT_SCRIPT,
                                 expect=SELFTEST_EXPECT_ROOT_SCRIPT,
                                 scripts=("depscan.py",))
        # 变异有效性断言：**文件确实不在**（否则 ⑫ 与 ⑪ 同形 ⇒ ⑫ 退化成正例 ⇒ 假绿）
        chk("变异有效性：⑫ 的门禁脚本文件**确实不在**",
            not (r12 / _ST_ROOT_SCRIPT).exists()
            and (r11 / _ST_ROOT_SCRIPT).is_file(),
            "⑪ 与 ⑫ 的唯一差别必须是该脚本文件的存在性")
        res12 = check(r12, g12, e12)
        chk("⑫ 门禁脚本两处都不存在 ⇒ 红（反例）",
            res12["violations"] > 0
            and any("门禁脚本缺失" in v for v in res12["violation_list"]),
            f"实得 {res12['violations']} 条违规：{res12['violation_list']}")

    if bad:
        print(f"selftest FAILED: {bad} 项失败")
        return 1
    print(f"selftest OK: 门禁注册表判据 12 组正反例全部命中预期"
          "（正例 2 + 反例 10）")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="门禁注册表自检：核对 XNGates.cmake 与冻结期望清单一致，"
                    "且门禁脚本与基线文件都在位（堵「门禁不见了」）")
    ap.add_argument("--root", default=str(ROOT), help="源码根（默认仓库根）")
    ap.add_argument("--gates", default=None,
                    help="门禁注册文件路径（默认 <root>/cmake/XNGates.cmake）")
    ap.add_argument("--expect", default=None,
                    help="期望清单路径（默认本工具同目录的 gatereg-expect.txt）")
    ap.add_argument("--json", action="store_true", help="以 JSON 输出结果")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑合成正反例自测（临时目录，不碰主树）")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    root = Path(args.root).resolve()
    gates_path = (Path(args.gates) if args.gates
                  else root / "cmake" / "XNGates.cmake")
    expect_path = (Path(args.expect) if args.expect
                   else TOOL_DIR / "gatereg-expect.txt")
    res = check(root, gates_path, expect_path)
    res["gates_path"] = gates_path.as_posix()
    res["expect_path"] = expect_path.as_posix()
    return report(res, args.json)


if __name__ == "__main__":
    sys.exit(main())
