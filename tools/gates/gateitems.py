#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   tools/gates/gateitems.py
 *  模块:   tools/gates（门禁工程） / gateitems（**本次构型**的 ctest 项核对）
 *  职责:   核对「**本次构型真的产出了对应的 ctest 项**」（堵「门禁静默消失」）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么必须有**（洞②）：
 *        `cmake/XNGates.cmake` 里有**条件注册**的门禁块（`abi` / `benchgate` /
 *        `output_baseline`）⇒ 它们**不注册**时，**ctest 项数变少，但 ctest 仍全绿**
 *        ⇒ 「门禁不见了」**无人发现**。
 *        而 `tools/gates/gatereg.py` 只核「`xn_add_gate(` **注册块**存在」，
 *        **不核**「本次构型下真的产出了对应的 ctest 项」⇒ 那正是残余洞。
 *        台账纪律：「**门禁『不见了』比『门禁红了』更危险**」——此工具把它变成
 *        **机器可见**。
 *
 *      **判据（五条，两种情形都判）**：
 *        ① **无条件注册块** ⇒ 必须在本次构型的 ctest 列表里出现
 *           （缺 ⇒ 「门禁不见了」⇒ 红）。
 *        ② **条件注册块** ⇒ 必须在 `tools/gates/gateitems-expect.txt` 里
 *           **显式登记注册条件**（没登记 ⇒ 红）。
 *        ③ 登记的条件**必须与 CMake 源里的条件一致**（原子式逐个核对 ＋
 *           **求值结果必须相同**）⇒ 登记表不会悄悄过期。
 *        ④ 条件**应当**满足但块**没出现** ⇒ 红（门禁被无声删掉）；
 *           条件**不**满足且块**没出现** ⇒ 绿（这是**设计行为**，如 Dev 构型
 *           不注册 `benchgate`）。
 *        ⑤ ctest 列表里出现**未登记**的 `xn_gate_*` 项 ⇒ 红（未登记的门禁）。
 *
 *      **ctest 项列表从哪来**（实测确定）：
 *        读构建目录下的 **`CTestTestfile.cmake`**（**递归**收集子目录里的）。
 *        ★ **不用 `ctest -N`**：`ctest -N` 需要**构建成功**才能列出；
 *          `CTestTestfile.cmake` 在 **configure 之后**就有 ⇒ 不依赖构建成功
 *          ⇒ 判据更早生效。
 *        ★ 格式：`add_test([=[<名字>]=] "<命令>" "<参数>" ...)`（CMake ≥ 3.9 的
 *          方括号包裹写法；旧格式 `add_test(<名字> "<命令>" ...)` 也认）。
 *
 *      **构建目录不在仓内** ⇒ 参数化传入 `--build-dir`，**不许硬编码路径**。
 *
 *  依赖:   Python 3.8+（仅标准库 argparse/json/os/re/sys/tempfile/pathlib）
 *  导出:   CLI：gateitems.py --root <源码根> --build-dir <构建目录>
 *          CLI：gateitems.py --selftest
 *  不变量: ① 判定只看**本次构型**的 ctest 项列表，不看「全绿」；
 *          ② 条件块**两种情形都判**（该在时必须在、不该在时必须不在）；
 *          ③ 构建目录不可用 ⇒ **显式非零**（纪律③：`cmake/XNGates.cmake:8-9`），
 *             **绝不**因为「读不到项列表」而静默通过。
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev1  （W272）初版：堵洞②「条件注册的门禁会静默消失」。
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
from typing import Dict, List, Optional, Sequence, Set, Tuple

TOOL_DIR = Path(__file__).resolve().parent
if str(TOOL_DIR) not in sys.path:
    sys.path.insert(0, str(TOOL_DIR))

import gatereg  # noqa: E402  （同目录复用：CMake 注释剥离 / 块解析 / 变量展开）

ROOT = gatereg.ROOT

#: **构建目录不可用**时的退出码（区别于 1＝判据违规）。
#: 纪律③（`cmake/XNGates.cmake:8-9`）：「因为环境不具备而跳过必须**显式非零**」。
RC_NO_BUILD = 3

# ── 期望清单格式 ──────────────────────────────────────────────────────────────
# COND | <TEST 名> | <原子式，逗号分隔> | <理由> | <轮次> | <负责人>   （6 段）
COND_SEGMENTS = 6
COND_MANDATORY_TAIL = ("理由", "轮次", "负责人")

#: **原子式**语法（登记用的条件）：
#:   `baseline:<仓库相对路径>` ⇒ 该文件存在
#:   `build_type:<构型名>`     ⇒ 本次构型的 `CMAKE_BUILD_TYPE`（小写）等于它
#:   `target:<目标名>`          ⇒ 本次构型里该目标存在
_ATOM_RE = re.compile(r"^(baseline|build_type|target):(.+)$")


class GateBlock:
    """一个 `xn_add_gate(...)` 注册块 ＋ 它的**注册条件**。"""

    def __init__(self, name: str, script: str, test: str, line: int,
                 cond_texts: Sequence[Tuple[str, bool]]) -> None:
        self.name = name
        self.script = script
        self.test = test
        self.line = line
        #: `[(条件文本, 是否取反)]`；**空** ⇒ 无条件注册块。
        self.cond_texts = list(cond_texts)

    @property
    def conditional(self) -> bool:
        return bool(self.cond_texts)

    def cond_repr(self) -> str:
        if not self.cond_texts:
            return "<无条件>"
        return " AND ".join((f"NOT ({txt})" if neg else txt)
                           for txt, neg in self.cond_texts)

    def __repr__(self) -> str:                              # pragma: no cover
        return f"<GateBlock {self.test} cond={self.cond_repr()}>"


# ── CMake 条件扫描（找出哪些注册块是**条件注册**）────────────────────────────
_CMD_RE = re.compile(
    r"(?<![A-Za-z0-9_])("
    r"if|elseif|else|endif|foreach|endforeach|while|endwhile|"
    r"function|endfunction|macro|endmacro|xn_add_gate"
    r")\s*\(")

#: 非条件型块栈帧（`foreach`/`while`/`function`/`macro`）：只影响嵌套深度。
_PUSH_KINDS = ("if", "foreach", "while", "function", "macro")
_POP_KINDS = ("endif", "endforeach", "endwhile", "endfunction", "endmacro")


def scan_gate_blocks(cmake_text: str) -> Tuple[List[GateBlock], List[str]]:
    """扫描 `cmake/XNGates.cmake` ⇒ (注册块列表, 解析错误列表)。

    ★ **条件上下文的判定**：维护 `if`/`else`/`endif` 栈 ⇒ 每个 `xn_add_gate(`
    块记录**它所处的条件链**（`[(条件文本, 是否取反)]`）：
      · 在 `if` 的**真分支** ⇒ 条件取该 `if` 的条件文本；
      · 在 `else` 分支 ⇒ 条件**取反**（`else` ⇒ 「if 条件不成立时注册」）。
    """
    scan_text = gatereg.strip_cmake_comments(cmake_text)
    blocks: List[GateBlock] = []
    errors: List[str] = []
    # 栈帧：`("if", 条件文本, 已见 else)` 或 `("other", "", False)`
    stack: List[Tuple[str, str, bool]] = []
    pos = 0
    while True:
        m = _CMD_RE.search(scan_text, pos)
        if not m:
            break
        cmd = m.group(1)
        open_idx = m.end() - 1
        close_idx = gatereg._match_paren(scan_text, open_idx)
        if close_idx < 0:
            errors.append(f"第 {cmake_text.count(chr(10), 0, m.start()) + 1} 行："
                          f"`{cmd}(` 的括号未闭合")
            break
        inside = scan_text[open_idx + 1:close_idx].strip()
        pos = close_idx + 1
        if cmd == "if":
            stack.append(("if", inside, False))
        elif cmd == "elseif":
            if not stack or stack[-1][0] != "if":
                errors.append(f"`elseif(` 出现在没有配对 `if(` 的位置")
                continue
            kind, prev, _seen = stack[-1]
            stack[-1] = (kind, f"NOT ({prev}) AND ({inside})", True)
        elif cmd == "else":
            if not stack or stack[-1][0] != "if":
                errors.append(f"`else(` 出现在没有配对 `if(` 的位置")
                continue
            kind, prev, _seen = stack[-1]
            stack[-1] = (kind, prev, True)
        elif cmd in ("endif",):
            if not stack or stack[-1][0] != "if":
                errors.append(f"`endif(` 没有配对的 `if(`")
                continue
            stack.pop()
        elif cmd in _PUSH_KINDS[1:]:
            stack.append(("other", "", False))
        elif cmd in _POP_KINDS[1:]:
            if not stack or stack[-1][0] != "other":
                errors.append(f"`{cmd}(` 没有配对的开始块")
                continue
            stack.pop()
        elif cmd == "xn_add_gate":
            fields: Dict[str, str] = {}
            for raw in inside.split("\n"):
                km = gatereg._KW_RE.match(raw)
                if km:
                    fields[km.group(1)] = km.group(2).strip().strip('"')
            name = fields.get("NAME", "")
            script = fields.get("SCRIPT", "")
            test = fields.get("TEST", "") or (f"xn_gate_{name}" if name else "")
            line_no = cmake_text.count("\n", 0, m.start()) + 1
            if not name or not script:
                errors.append(f"第 {line_no} 行：门禁块缺 NAME/SCRIPT")
                continue
            conds: List[Tuple[str, bool]] = []
            for kind, text, seen_else in stack:
                if kind != "if":
                    continue
                conds.append((text, seen_else))
            blocks.append(GateBlock(name, script, test, line_no, conds))
    if stack:
        errors.append(f"条件块未闭合：残留 {len(stack)} 层 ⇒ 条件上下文不可信")
    return blocks, errors


# ── CMake 条件求值（子集：EXISTS / TARGET / STREQUAL / AND / OR / NOT）───────
_TOKEN_RE = re.compile(r'"[^"]*"|\S+')


def _tokenize(cond: str) -> List[str]:
    return _TOKEN_RE.findall(cond)


class Facts:
    """求值所需的事实：构建目录 + 源码根 + CMake 变量表。"""

    def __init__(self, root: Path, build_dir: Path, variables: Dict[str, str]) -> None:
        self.root = root
        self.build_dir = build_dir
        self.variables = variables

    def var(self, name: str) -> str:
        if name == "XN_BUILD_TYPE_LOWER":
            # ★ `CMakeLists.txt:43` 是 `string(TOLOWER "${CMAKE_BUILD_TYPE}"
            #   XN_BUILD_TYPE_LOWER)` ⇒ **不是** `set()` ⇒ `parse_cmake_vars`
            #   读不到 ⇒ 这里**显式**从构建目录的 CMakeCache 取。
            return self.build_type()
        if name in self.variables:
            return self.variables[name]
        if name == "CMAKE_BUILD_TYPE":
            return self.build_type()
        return ""

    def build_type(self) -> str:
        cache = self.build_dir / "CMakeCache.txt"
        if not cache.is_file():
            return ""
        for line in cache.read_text(encoding="utf-8", errors="replace").split("\n"):
            if line.startswith("CMAKE_BUILD_TYPE:"):
                return line.split("=", 1)[1].strip().lower()
        return ""

    def target_exists(self, name: str) -> bool:
        """本次构型里**目标是否存在**。

        ★ **实测口径**（W272）：目标的目标文件目录**不一定**在构建根下 ——
          `xn_demo` 在 `<build>/demo/CMakeFiles/xn_demo.dir`、
          `xn_bench` 在 `<build>/bench/CMakeFiles/xn_bench.dir` ⇒
          判「`<build>/CMakeFiles/<名>.dir` 存在」会**误判为不存在**。
        ⇒ 改用 CMake 自己生成的 **`CMakeFiles/TargetDirectories.txt`**
          （**所有生成器**都有，configure 之后即有，**含各子目录里的目标**）⇒
          命中 `<名>.dir` ⇒ 目标存在。
        ⚠️ 该文件存在却未命中 ⇒ 目标**确实**不存在 ⇒ 直接 False（不许猜）。
        """
        td = self.build_dir / "CMakeFiles" / "TargetDirectories.txt"
        if td.is_file():
            suffix = f"/CMakeFiles/{name}.dir"
            for line in td.read_text(encoding="utf-8", errors="replace").split("\n"):
                if line.strip().endswith(suffix):
                    return True
            return False
        # 退化路径：没有 TargetDirectories.txt ⇒ 扫一遍
        return any(p.is_dir() for p in self.build_dir.rglob(f"{name}.dir"))

    def expand(self, text: str) -> str:
        return gatereg.expand_cmake(text, self.variables)


def eval_cond(cond: str, facts: Facts) -> Optional[bool]:
    """求值一个 CMake `if` 条件（子集）⇒ True/False；**不支持 ⇒ None**。

    支持：`EXISTS "<路径>"` / `TARGET <名>` / `<变量> STREQUAL "<串>"` /
    `AND` / `OR` / `NOT` / 括号。
    ⚠️ 返回 `None` ⇒ **本工具不猜** ⇒ 调用方须判红（「条件不可求值 ⇒ 判红」）。
    """
    toks = _tokenize(cond)
    pos = 0

    def peek() -> Optional[str]:
        return toks[pos] if pos < len(toks) else None

    def take() -> Optional[str]:
        nonlocal pos
        t = toks[pos] if pos < len(toks) else None
        pos += 1
        return t

    def parse_or() -> Optional[bool]:
        left = parse_and()
        if left is None:
            return None
        while True:
            t = peek()
            if t is None or t.upper() != "OR":
                return left
            take()
            right = parse_and()
            if right is None:
                return None
            left = left or right

    def parse_and() -> Optional[bool]:
        left = parse_unary()
        if left is None:
            return None
        while True:
            t = peek()
            if t is None or t.upper() != "AND":
                return left
            take()
            right = parse_unary()
            if right is None:
                return None
            left = left and right

    def parse_unary() -> Optional[bool]:
        t = peek()
        if t is None:
            return None
        if t.upper() == "NOT":
            take()
            v = parse_unary()
            return None if v is None else (not v)
        return parse_primary()

    def parse_primary() -> Optional[bool]:
        t = take()
        if t is None:
            return None
        if t == "(":
            v = parse_or()
            close = take()
            if close != ")":
                return None
            return v
        up = t.upper()
        if up == "EXISTS":
            p = take()
            if p is None:
                return None
            path = facts.expand(p.strip('"'))
            if not path:
                return None
            pp = Path(path)
            if not pp.is_absolute():
                pp = facts.root / path
            return pp.exists()
        if up == "TARGET":
            n = take()
            if n is None:
                return None
            return facts.target_exists(n)
        # `<var> STREQUAL "<str>"`
        nxt = peek()
        if nxt is not None and nxt.upper() == "STREQUAL":
            take()
            s = take()
            if s is None:
                return None
            return facts.var(t).lower() == s.strip('"').lower()
        return None

    return parse_or()


# ── 条件登记表（COND 行）─────────────────────────────────────────────────────
class CondEntry:
    def __init__(self, test: str, atoms: str, reason: str, rnd: str,
                 owner: str, line: int) -> None:
        self.test = test
        self.atoms = atoms
        self.reason = reason
        self.round = rnd
        self.owner = owner
        self.line = line

    def parsed_atoms(self) -> List[Tuple[str, str]]:
        out: List[Tuple[str, str]] = []
        for raw in self.atoms.split(","):
            a = raw.strip()
            if a:
                out.append((a.split(":", 1)[0], a.split(":", 1)[1]))
        return out

    def __repr__(self) -> str:                              # pragma: no cover
        return f"<Cond {self.test}: {self.atoms}>"


def parse_conds(text: str, path: Path) -> Tuple[List[CondEntry], List[str]]:
    """解析条件登记表 ⇒ (条目列表, 格式错误列表)。"""
    entries: List[CondEntry] = []
    errors: List[str] = []
    for ln, raw in enumerate(text.split("\n"), 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        parts = [p.strip() for p in s.split("|")]
        if parts[0] != "COND":
            errors.append(f"{path.as_posix()}:{ln}: 规则号须为 COND，"
                          f"实为 `{parts[0]}`")
            continue
        if len(parts) != COND_SEGMENTS:
            errors.append(f"{path.as_posix()}:{ln}: COND 行须 {COND_SEGMENTS} 段"
                          f"（TEST|原子式|理由|轮次|负责人），实为 {len(parts)} 段")
            continue
        _, test, atoms, reason, rnd, owner = parts
        if not reason or not rnd or not owner:
            errors.append(f"{path.as_posix()}:{ln}: COND 条目缺"
                          f"{'/'.join(COND_MANDATORY_TAIL)}（三段缺一即拒收）")
            continue
        if not test or not atoms:
            errors.append(f"{path.as_posix()}:{ln}: COND 条目缺 TEST 或原子式")
            continue
        entries.append(CondEntry(test, atoms, reason, rnd, owner, ln))
    return entries, errors


# ── ctest 项列表（读 `CTestTestfile.cmake`，**不依赖构建成功**）────────────────
_ADD_TEST_RE = re.compile(
    r"add_test\(\s*(?:\[=\[([^\]]*)\]=\]|([A-Za-z0-9_.\-]+))")


def read_ctest_items(build_dir: Path) -> Tuple[Set[str], List[str]]:
    """读构建目录下的 `CTestTestfile.cmake` ⇒ (ctest 项名集合, 读到的文件列表)。

    ★ **递归**收集：子目录（`tests/`、`bench/`、`demo/`）里的项也在内。
    """
    items: Set[str] = set()
    files: List[str] = []
    if not build_dir.is_dir():
        return items, files
    for p in sorted(build_dir.rglob("CTestTestfile.cmake")):
        try:
            text = p.read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        files.append(p.as_posix())
        for m in _ADD_TEST_RE.finditer(text):
            name = m.group(1) or m.group(2)
            if name:
                items.add(name)
    return items, files


# ── 主判据 ────────────────────────────────────────────────────────────────────
def check(root: Path, gates_path: Path, expect_path: Path, conds_path: Path,
          build_dir: Path) -> Dict[str, object]:
    """跑五条判据 ⇒ 结果字典。"""
    violations: List[str] = []
    notes: List[str] = []
    result: Dict[str, object] = {
        "violations": 0, "violation_list": violations, "notes": notes,
        "build_dir": build_dir.as_posix(), "blocks": [], "conds": [],
        "ctest_items": [], "unavailable": None,
    }
    if not gates_path.is_file():
        violations.append(f"门禁注册文件不存在：{gates_path.as_posix()}")
        result["violations"] = len(violations)
        return result
    if not expect_path.is_file():
        violations.append(f"期望清单不存在：{expect_path.as_posix()}")
        result["violations"] = len(violations)
        return result
    if not conds_path.is_file():
        violations.append(f"条件登记表不存在：{conds_path.as_posix()}")
        result["violations"] = len(violations)
        return result
    if not build_dir.is_dir():
        result["unavailable"] = (f"构建目录不存在：`{build_dir.as_posix()}`"
                                 " ⇒ 无法核对「本次构型真的产出了 ctest 项」"
                                 " ⇒ **本门禁本次未生效**")
        result["violations"] = len(violations)
        return result

    cmake_text = gates_path.read_text(encoding="utf-8")
    blocks, parse_errors = scan_gate_blocks(cmake_text)
    violations.extend(parse_errors)
    expect_text = expect_path.read_text(encoding="utf-8")
    expect, expect_errors = gatereg.parse_expect(expect_text, expect_path)
    violations.extend(expect_errors)
    conds_text = conds_path.read_text(encoding="utf-8")
    conds, cond_errors = parse_conds(conds_text, conds_path)
    violations.extend(cond_errors)

    exp_tests = {e.ident for e in expect if e.kind == "GATE"}
    cond_by_test = {c.test: c for c in conds}
    items, ctest_files = read_ctest_items(build_dir)
    if not ctest_files:
        result["unavailable"] = (f"构建目录 `{build_dir.as_posix()}` 下**没有任何**"
                                 " `CTestTestfile.cmake` ⇒ 该构型**未 configure**"
                                 " ⇒ **本门禁本次未生效**")
        result["violations"] = len(violations)
        return result

    # CMake 变量（展开 `${XN_ABI_BASELINE}` 等）
    cmake_lists = root / "CMakeLists.txt"
    variables = gatereg.parse_cmake_vars(
        cmake_lists.read_text(encoding="utf-8"), root) if cmake_lists.is_file() else {}
    facts = Facts(root, build_dir, variables)

    blocks_by_test = {b.test: b for b in blocks}
    cond_blocks = [b for b in blocks if b.conditional]
    uncond_blocks = [b for b in blocks if not b.conditional]

    # ── ① 无条件注册块 ⇒ 必须在 ctest 列表里 ────────────────────────────────
    must_have = sorted(exp_tests - {b.test for b in cond_blocks})
    for test in must_have:
        if test not in items:
            violations.append(f"**门禁不见了**：期望清单登记的 `{test}` 是"
                              f"**无条件注册块**，但**本次构型**的 ctest 列表里"
                              f"**没有**这一项 ⇒ 门禁被**无声摘除**")

    # ── ② 条件注册块 ⇒ 必须显式登记注册条件 ────────────────────────────────
    for b in cond_blocks:
        if b.test not in cond_by_test:
            violations.append(f"**条件注册块未登记注册条件**：`{b.test}` 在 "
                              f"`cmake/XNGates.cmake` 里位于条件块内"
                              f"（条件：`{b.cond_repr()}`），但 "
                              f"`{conds_path.as_posix()}` 里**没有**它的 COND 条目"
                              f" ⇒ 它的注册与否**无人核对**")

    # ── ③④ 条件块：登记与源一致 ＋ 两种情形都判 ───────────────────────────
    for b in cond_blocks:
        entry = cond_by_test.get(b.test)
        if entry is None:
            continue
        # ③ 登记的原子式必须与 CMake 源条件**一致**
        expanded = facts.expand(" AND ".join(t for t, _n in b.cond_texts))
        for kind, value in entry.parsed_atoms():
            if kind == "baseline":
                if value not in expanded:
                    violations.append(f"**条件登记与 CMake 源条件脱节**：`{b.test}` "
                                      f"登记了 `baseline:{value}`，但源条件"
                                      f"（展开后 `{expanded}`）里**没有**该路径"
                                      f" ⇒ 登记表已过期 ⇒ 判红")
            elif kind == "target":
                if value not in expanded:
                    violations.append(f"**条件登记与 CMake 源条件脱节**：`{b.test}` "
                                      f"登记了 `target:{value}`，但源条件"
                                      f"（展开后 `{expanded}`）里**没有**该目标"
                                      f" ⇒ 登记表已过期 ⇒ 判红")
            elif kind == "build_type":
                if value.lower() not in expanded.lower():
                    violations.append(f"**条件登记与 CMake 源条件脱节**：`{b.test}` "
                                      f"登记了 `build_type:{value}`，但源条件"
                                      f"（展开后 `{expanded}`）里**没有**该构型名"
                                      f" ⇒ 登记表已过期 ⇒ 判红")
            else:
                violations.append(f"**未知的条件原子式**：`{kind}:{value}`"
                                  f"（`{b.test}`）⇒ 判红")
        # 源条件求值（权威）＋ 登记表求值（镜像）⇒ 两者必须一致
        src_truth: Optional[bool] = True
        src_ok = True
        for text, negated in b.cond_texts:
            v = eval_cond(text, facts)
            if v is None:
                violations.append(f"**条件不可求值**：`{b.test}` 的源条件"
                                  f"（`{text}`）超出本工具支持的子集 ⇒ "
                                  f"**不许猜** ⇒ 判红（请把该条件登记成原子式）")
                src_ok = False
                break
            # `else` 分支 ⇒ 条件**取反**（「if 条件不成立时注册」）
            eff = (not v) if negated else v
            src_truth = src_truth and eff
        if not src_ok:
            src_truth = None
        reg_truth = True
        reg_ok = True
        for kind, value in entry.parsed_atoms():
            if kind == "baseline":
                ok = (root / value).is_file()
            elif kind == "target":
                ok = facts.target_exists(value)
            elif kind == "build_type":
                ok = facts.build_type() == value.lower()
            else:
                ok = False
                reg_ok = False
            reg_truth = reg_truth and ok
        if src_truth is not None and reg_ok and src_truth != reg_truth:
            violations.append(f"**条件登记与 CMake 源条件求值不一致**：`{b.test}` "
                              f"源条件求值 = {src_truth}，登记求值 = {reg_truth}"
                              f" ⇒ 登记表已过期 ⇒ 判红")
        # ④ 条件为真 ⇒ 必须在；为假 ⇒ 必须不在
        truth = src_truth if src_truth is not None else reg_truth
        if truth is None:
            continue
        present = b.test in items
        if truth and not present:
            violations.append(f"**门禁不见了**：条件块 `{b.test}` 的注册条件"
                              f"**已满足**（`{b.cond_repr()}`），但**本次构型**的"
                              f"ctest 列表里**没有**这一项 ⇒ 门禁被**无声删掉**")
        elif not truth and present:
            violations.append(f"**条件不满足却注册了**：条件块 `{b.test}` 的注册条件"
                              f"**不成立**（`{b.cond_repr()}`），但 ctest 列表里"
                              f"**有**这一项 ⇒ 条件登记与实际注册对不上 ⇒ 判红")

    # ── ⑤ 未登记的 ctest 门禁项 ─────────────────────────────────────────────
    for name in sorted(items):
        if name.startswith("xn_gate_") and name not in exp_tests:
            violations.append(f"**未登记的门禁项**：ctest 列表里有 `{name}`，"
                              f"但期望清单 `gatereg-expect.txt` 里**没有**")

    result["blocks"] = [{"test": b.test, "script": b.script, "line": b.line,
                         "conditional": b.conditional, "cond": b.cond_repr()}
                        for b in blocks]
    result["conds"] = [{"test": c.test, "atoms": c.atoms} for c in conds]
    result["ctest_items"] = sorted(items)
    result["ctest_files"] = ctest_files
    result["unconditional_count"] = len(uncond_blocks)
    result["conditional_count"] = len(cond_blocks)
    result["violations"] = len(violations)
    return result


def report(res: Dict[str, object], as_json: bool) -> int:
    """打印结果并返回退出码。"""
    if as_json:
        print(json.dumps(res, ensure_ascii=False, indent=2, sort_keys=True))
        if res.get("unavailable"):
            return RC_NO_BUILD
        return 1 if res["violations"] else 0
    print("XN · 本次构型的 ctest 项核对（堵「门禁静默消失」）")
    print(f"  构建目录：{res.get('build_dir', '')}")
    print(f"  注册块：无条件 {res.get('unconditional_count', 0)} 个 ＋ "
          f"条件 {res.get('conditional_count', 0)} 个")
    print(f"  ctest 项：{len(res.get('ctest_items', []))} 项"
          f"（来自 {len(res.get('ctest_files', []))} 个 CTestTestfile.cmake）")
    for b in res.get("blocks", []):
        if b.get("conditional"):
            print(f"    - [条件] {b['test']:<32s} 条件：{b['cond']}")
    for n in res.get("notes", []):
        print(f"  ⚠ {n}")
    if res.get("unavailable"):
        print(f"  ✗ {res['unavailable']}")
        print(f"  合计违规：{res['violations']} 条 ⇒ 红（显式非零，纪律③）")
        return RC_NO_BUILD
    if res["violations"]:
        print(f"  ✗ 违规：{res['violations']} 条")
        for v in res["violation_list"]:
            print(f"    - {v}")
    else:
        print("  ✓ 违规：0 条 ⇒ 本次构型的 ctest 项与期望清单（含条件登记）一致")
    print(f"  合计违规：{res['violations']} 条 ⇒ "
          f"{'红' if res['violations'] else '绿'}")
    return 1 if res["violations"] else 0


# ── selftest（判据自测：合成正反例，不碰主树）────────────────────────────────
SELFTEST_GATES = """\
xn_add_gate(
    NAME    alpha
    SCRIPT  alpha.py
    TEST    xn_gate_alpha
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

if(NOT EXISTS "${XN_ABI_BASELINE}")
    message(STATUS "no abi")
else()
    xn_add_gate(
        NAME    abi
        SCRIPT  abi.py
        TEST    xn_gate_abi
        ARGS    --check --baseline "${XN_ABI_BASELINE}")
endif()

if(XN_BUILD_TYPE_LOWER STREQUAL "release" AND TARGET xn_bench)
    xn_add_gate(
        NAME    bench
        SCRIPT  benchgate.py
        TEST    xn_gate_bench
        ARGS    --baseline "${XN_BENCH_BASELINE}")
endif()
"""

# ★ 夹具的 ABI 基线路径**由本仓版本派生**（复用同目录 `gatereg.py` 的同一机制）
#   ⇒ **不写死版本号** ⇒ 版本演进后夹具恒成立；也杜绝了「夹具写死旧版本 ⇒
#   变异退化成恒等 ⇒ 反例其实还是正例 ⇒ 夹具假绿」那类洞。
_ST_VERSION = gatereg.FIXTURE_VERSION
_ST_ABI_BASELINE = gatereg.FIXTURE_ABI_BASELINE

SELFTEST_EXPECT = """\
GATE | xn_gate_alpha | alpha.py | 正例门禁 | W272 | 测试
GATE | xn_gate_abi | abi.py | 条件门禁（基线存在） | W272 | 测试
GATE | xn_gate_bench | benchgate.py | 条件门禁（release 构型） | W272 | 测试
"""

SELFTEST_CONDS = f"""\
COND | xn_gate_abi | baseline:{_ST_ABI_BASELINE} | 基线存在才注册 | W272 | 测试
COND | xn_gate_bench | build_type:release,target:xn_bench | release 构型且 bench 目标存在才注册 | W272 | 测试
"""

SELFTEST_CMAKE_LISTS = f"""\
project(XN
        VERSION {_ST_VERSION}
        LANGUAGES CXX)
set(XN_VERSION_MAJOR ${{PROJECT_VERSION_MAJOR}})
set(XN_VERSION_MINOR ${{PROJECT_VERSION_MINOR}})
set(XN_VERSION_PATCH ${{PROJECT_VERSION_PATCH}})
set(XN_VERSION "${{XN_VERSION_MAJOR}}.${{XN_VERSION_MINOR}}.${{XN_VERSION_PATCH}}")
set(XN_ABI_BASELINE "${{CMAKE_CURRENT_SOURCE_DIR}}/{_ST_ABI_BASELINE}")
set(XN_BENCH_BASELINE "${{CMAKE_CURRENT_SOURCE_DIR}}/docs/BENCH/baseline-medium.json")
"""


def _make_fixture(root: Path, *, gates: str = SELFTEST_GATES,
                  expect: str = SELFTEST_EXPECT, conds: str = SELFTEST_CONDS,
                  cmake_lists: str = SELFTEST_CMAKE_LISTS,
                  ctest_items: Sequence[str] = ("xn_gate_alpha", "xn_gate_abi",
                                               "xn_gate_bench"),
                  build_type: str = "Release",
                  with_bench_target: bool = True,
                  with_baseline: bool = True) -> Tuple[Path, Path, Path, Path]:
    """造一棵合成树（临时目录用）⇒ (gates, expect, conds, build_dir)。"""
    (root / "cmake").mkdir(parents=True, exist_ok=True)
    (root / "tools" / "gates").mkdir(parents=True, exist_ok=True)
    (root / "docs" / "ABI").mkdir(parents=True, exist_ok=True)
    gates_p = root / "cmake" / "XNGates.cmake"
    gates_p.write_text(gates, encoding="utf-8")
    expect_p = root / "tools" / "gates" / "gatereg-expect.txt"
    expect_p.write_text(expect, encoding="utf-8")
    conds_p = root / "tools" / "gates" / "gateitems-expect.txt"
    conds_p.write_text(conds, encoding="utf-8")
    (root / "CMakeLists.txt").write_text(cmake_lists, encoding="utf-8")
    if with_baseline:
        (root / _ST_ABI_BASELINE).write_text("# fixture\n", encoding="utf-8")
    build = root / "build"
    (build / "CMakeFiles").mkdir(parents=True, exist_ok=True)
    (build / "CMakeCache.txt").write_text(
        f"CMAKE_BUILD_TYPE:STRING={build_type}\n", encoding="utf-8")
    if with_bench_target:
        # ★ 目标目录放在**子目录**下（与真实构型同形：`<build>/bench/CMakeFiles/…`）
        (build / "bench" / "CMakeFiles" / "xn_bench.dir").mkdir(parents=True,
                                                                exist_ok=True)
    (build / "CMakeFiles" / "TargetDirectories.txt").write_text(
        (f"{build}/CMakeFiles/xn_alpha.dir\n"
         + (f"{build}/bench/CMakeFiles/xn_bench.dir\n" if with_bench_target else "")
         + f"{build}/demo/CMakeFiles/xn_demo.dir\n"),
        encoding="utf-8")
    lines = ["# CMake generated Testfile\n"]
    for name in ctest_items:
        lines.append(f"add_test([=[{name}]=] \"/usr/bin/python3\" \"x.py\")\n")
    (build / "CTestTestfile.cmake").write_text("".join(lines), encoding="utf-8")
    return gates_p, expect_p, conds_p, build


def selftest() -> int:
    """用合成正反例钉住五条判据的两侧行为（含**阳性对照**）。"""
    bad = 0

    def chk(name: str, cond: bool, detail: str = "") -> None:
        nonlocal bad
        if cond:
            print(f"  selftest OK    {name}")
        else:
            print(f"  selftest FAILED {name}：{detail}")
            bad += 1

    def mut(before: str, after: str, what: str) -> str:
        """★ 断言「变异**真的发生**了」—— 变异退化成恒等 ⇒ 反例变正例 ⇒ 假绿。

        （与 `tools/gates/gatereg.py` 的同名辅助**同款**：任何「把夹具改坏」的反例
        都必须先过这道关，否则「反例其实还是正例 ⇒ 判据没有牙却报绿」。）
        """
        if before == after:
            chk(f"变异有效性：{what} 的变异**未生效**", False,
                "变异前后文本逐字相同 ⇒ 该反例已退化成正例（假绿）")
        return after

    with tempfile.TemporaryDirectory(prefix="xn_gateitems_st_") as td:
        base = Path(td)

        # ① 正例：无条件块在、两个条件块状态与登记一致 ⇒ 绿
        r1 = base / "ok"
        g1, e1, c1, b1 = _make_fixture(r1)
        res1 = check(r1, g1, e1, c1, b1)
        chk("① 构型一致 ⇒ 绿（正例）",
            res1["violations"] == 0,
            f"实得 {res1['violations']} 条违规：{res1['violation_list']}")

        # ② **阳性对照**：无条件块在 ctest 列表里**缺** ⇒ 红
        r2 = base / "missing"
        g2, e2, c2, b2 = _make_fixture(r2, ctest_items=("xn_gate_abi",))
        res2 = check(r2, g2, e2, c2, b2)
        chk("② 无条件块未产出 ctest 项 ⇒ 红（阳性对照）",
            res2["violations"] > 0
            and any("门禁不见了" in v for v in res2["violation_list"]),
            f"实得 {res2['violations']} 条违规：{res2['violation_list']}")

        # ③ 条件**不**满足且块**没出现** ⇒ 绿（设计行为：Dev 构型不注册 benchgate）
        r3 = base / "cond_false"
        g3, e3, c3, b3 = _make_fixture(r3, build_type="Dev",
                                       ctest_items=("xn_gate_alpha", "xn_gate_abi"))
        res3 = check(r3, g3, e3, c3, b3)
        chk("③ 条件不满足且块未出现 ⇒ 绿（设计行为）",
            res3["violations"] == 0,
            f"实得 {res3['violations']} 条违规：{res3['violation_list']}")

        # ④ 条件**应当**满足但块**没出现** ⇒ 红（门禁被无声删掉）
        r4 = base / "cond_true_missing"
        g4, e4, c4, b4 = _make_fixture(r4, ctest_items=("xn_gate_alpha", "xn_gate_abi"))
        res4 = check(r4, g4, e4, c4, b4)
        chk("④ 条件满足但块未出现 ⇒ 红（门禁被无声删掉）",
            res4["violations"] > 0
            and any("门禁不见了" in v for v in res4["violation_list"]),
            f"实得 {res4['violations']} 条违规：{res4['violation_list']}")

        # ⑤ 条件块**未登记**注册条件 ⇒ 红
        r5 = base / "no_cond_record"
        conds5 = mut(SELFTEST_CONDS,
                     "\n".join(l for l in SELFTEST_CONDS.split("\n")
                               if "xn_gate_abi" not in l),
                     "⑤ 条件块未登记注册条件")
        g5, e5, c5, b5 = _make_fixture(r5, conds=conds5)
        res5 = check(r5, g5, e5, c5, b5)
        chk("⑤ 条件块未登记注册条件 ⇒ 红",
            res5["violations"] > 0
            and any("未登记注册条件" in v for v in res5["violation_list"]),
            f"实得 {res5['violations']} 条违规：{res5['violation_list']}")

        # ⑥ 条件登记与源条件**脱节**（登记了另一个基线）⇒ 红
        r6 = base / "stale_cond"
        conds6 = mut(SELFTEST_CONDS,
                     SELFTEST_CONDS.replace(_ST_ABI_BASELINE,
                                            "docs/ABI/XN_9.9.9-abi.txt"),
                     "⑥ 条件登记与源条件脱节")
        g6, e6, c6, b6 = _make_fixture(r6, conds=conds6)
        res6 = check(r6, g6, e6, c6, b6)
        chk("⑥ 条件登记与源条件脱节 ⇒ 红",
            res6["violations"] > 0
            and any("脱节" in v for v in res6["violation_list"]),
            f"实得 {res6['violations']} 条违规：{res6['violation_list']}")

        # ⑦ 条件**不**满足却**注册了** ⇒ 红
        r7 = base / "cond_false_present"
        g7, e7, c7, b7 = _make_fixture(r7, build_type="Dev",
                                       ctest_items=("xn_gate_alpha", "xn_gate_abi",
                                                    "xn_gate_bench"))
        res7 = check(r7, g7, e7, c7, b7)
        chk("⑦ 条件不满足却注册 ⇒ 红",
            res7["violations"] > 0
            and any("条件不满足却注册了" in v for v in res7["violation_list"]),
            f"实得 {res7['violations']} 条违规：{res7['violation_list']}")

        # ⑧ ctest 列表里有**未登记**的门禁项 ⇒ 红
        r8 = base / "unregistered"
        g8, e8, c8, b8 = _make_fixture(
            r8, ctest_items=("xn_gate_alpha", "xn_gate_abi", "xn_gate_ghost"))
        res8 = check(r8, g8, e8, c8, b8)
        chk("⑧ 未登记的门禁项 ⇒ 红",
            res8["violations"] > 0
            and any("未登记的门禁项" in v for v in res8["violation_list"]),
            f"实得 {res8['violations']} 条违规：{res8['violation_list']}")

        # ⑨ 构建目录不存在 ⇒ **显式非零**（纪律③），不是绿
        r9 = base / "nobuild"
        g9, e9, c9, b9 = _make_fixture(r9)
        res9 = check(r9, g9, e9, c9, r9 / "no_such_build")
        chk("⑨ 构建目录不存在 ⇒ 显式不可用（非零）",
            res9.get("unavailable") is not None,
            f"实得 {res9.get('unavailable')}")

    if bad:
        print(f"selftest FAILED: {bad} 项失败")
        return 1
    print("selftest OK: 本次构型 ctest 项核对判据 9 组正反例全部命中预期"
          "（正例 2 ＋ 反例 7，含阳性对照 ②）")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="核对「本次构型真的产出了对应的 ctest 项」"
                    "（堵条件注册门禁静默消失）")
    ap.add_argument("--root", default=str(ROOT), help="源码根（默认仓库根）")
    ap.add_argument("--build-dir", default=None,
                    help="**本次构型**的构建目录（含 CTestTestfile.cmake）"
                         "——**参数化传入，不许硬编码**")
    ap.add_argument("--gates", default=None,
                    help="门禁注册文件路径（默认 <root>/cmake/XNGates.cmake）")
    ap.add_argument("--expect", default=None,
                    help="期望清单路径（默认 <root>/tools/gates/gatereg-expect.txt）")
    ap.add_argument("--conds", default=None,
                    help="条件登记表路径"
                         "（默认 <root>/tools/gates/gateitems-expect.txt）")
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
                   else root / "tools" / "gates" / "gatereg-expect.txt")
    conds_path = (Path(args.conds) if args.conds
                  else root / "tools" / "gates" / "gateitems-expect.txt")
    if not args.build_dir:
        print("ERROR: 缺 --build-dir（**本次构型**的构建目录）——"
              "本门禁**只**对具体构型生效 ⇒ 显式非零", file=sys.stderr)
        return RC_NO_BUILD
    build_dir = Path(args.build_dir).resolve()
    res = check(root, gates_path, expect_path, conds_path, build_dir)
    return report(res, args.json)


if __name__ == "__main__":
    sys.exit(main())
