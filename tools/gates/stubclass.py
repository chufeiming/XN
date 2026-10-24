#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   tools/gates/stubclass.py
 *  模块:   tools/gates（门禁工程） / stubclass（桩点三档口径机器判定）
 *  职责:   把「返回 XN_NOT_IMPLEMENTED 的桩点」按三档口径机器判定，并与冻结清单双向比对
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么必须有**（D-274 G-01）：
 *        仓里「桩点」一直是被**人工按字面**数出来的（约 49/50 处），而这些桩点
 *        里混着三种**性质完全不同**的返回：
 *          ① **整函数未实现**：整个入口就是桩 ⇒ 工作量＝「新写一份原语」；
 *          ② **分支拒绝**：入口是真实实现，只对某个参数组合显式拒绝
 *             ⇒ 工作量＝「补一个分支」，**不是**新写原语；
 *          ③ **纯 XK 降级**：本仓实现存在，只因几何内核缺席而诚实返回未实现
 *             ⇒ 工作量＝「等 XK」，**不是**新写原语。
 *        ⇒ 三者混列 ⇒ 排期估工**严重失真**（把 21 个真缺口当成 21 份新写工作量）。
 *        ⇒ 本工具把三档口径做成**机器判定**，并把「对外入口的定性」冻结成清单
 *          ⇒ 每次提交都被复算 ⇒ 定性错 ⇒ 后面每一波估工都错 ⇒ 必须有牙齿。
 *
 *      **采集面与口径（逐条可复算）**：
 *        采集面＝`src/**/*.cpp` 内的**桩点返回语句**：
 *          口径 A：`return XN_NOT_IMPLEMENTED;` ＋ `return kHonestStub;`
 *          口径 B：口径 A ＋ `return sFail(kHonestStub, ...)`（多 1 处）
 *        「入口」＝**公共头 `include/XN/**/*.h` 里有声明**的函数（对外入口）；
 *        内部静态助手与策略族入口**不算**入口（另计「非入口桩点」）。
 *
 *      **定档判据（只看源码结构，不看注释措辞）**：
 *        每个桩点按它在函数体里的**位置**定成三种「位点」之一：
 *          **U（无条件）**：不在任何运行时控制流块内
 *                     ⇒ 该入口**所有**路径都到桩 ⇒ 整函数未实现；
 *          **P（XK 缺席守卫）**：落在 `#ifndef XN_HAVE_XK` 分支内
 *                     ⇒ XK 接入即实现 ⇒ 纯 XK 降级；
 *          **R（运行时条件）**：落在 `if` / `else` / `switch` 等控制流块内
 *                     ⇒ 只对某个参数组合拒绝，其余路径是真实现 ⇒ 分支拒绝。
 *        入口定档（**互斥且穷尽**）：
 *          全部桩点是 U ⇒ **整函数未实现**（WHOLE）；
 *          全部桩点是 P ⇒ **纯 XK 降级**（XKDOWN）；
 *          其余（出现 R，或 U 与 P 兼有）⇒ **分支拒绝**（BRANCH）。
 *
 *      **判据（四条，双向）**：
 *        ① 输出三档计数 ＋ 逐条清单（符号名 / 文件:行号 / 档位 / 判据依据）；
 *        ② 与冻结清单 `tools/gates/stubclass-expect.txt` **双向**逐项比对：
 *           期望有而实际无 ⇒ 红；实际有而期望无 ⇒ 红；档位不符 ⇒ 红；
 *        ③ 冻结清单的 `COUNT` 行（三档计数）与 `STUBS` 行（桩点总数）也要对上；
 *        ④ ★ **反向判据**：不得把「分支拒绝」误判为「整函数未实现」
 *           ⇒ 自测用**自造数据**造一个确属分支拒绝的样本，钉住它归第 2 档。
 *
 *      ★ **期望值一律不写死**：三档计数与桩点总数都来自冻结清单（或命令行
 *        覆盖参数 `--expect-counts` / `--expect-stubs`）⇒ 口径演进时改清单，
 *        **不改判据**。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/json/re/sys/tempfile/pathlib）
 *  导出:   CLI：stubclass.py --root <源码根> [--expect <冻结清单>]
 *          CLI：stubclass.py --selftest
 *  不变量: ① 入口集合＝「公共头有声明 且 仓内有桩点」的函数，**不含**内部静态助手；
 *          ② 三档互斥且穷尽（每个入口**有且仅有一个**档位）；
 *          ③ 判定**只看源码结构**（控制流 ＋ 预处理守卫），不看注释措辞；
 *          ④ 期望值**一律来自冻结清单或命令行参数**，**不写死成常量**；
 *          ⑤ 读不到冻结清单 ⇒ **显式非零**（rc=3），绝不静默通过。
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-24  rev1  （W501 / D-274 G-01）初版：桩点三档口径机器判定 ＋ 双向门禁。
 *      2026-10-24  rev2  （W501 / D-274 G-01）**落位改为 `tools/gates/`**：
 *                     初版落在 `tools/` 顶层 ⇒ 该目录顶层同类 `.py` 由 12 变 13
 *                     ⇒ **越过 plancheck L016 硬阈 12** ⇒ `xn_gate_plancheck` 判红。
 *                     ⇒ 按 L016 自带的处置（「须建聚合子目录」）搬进 `tools/gates/`
 *                     （既有 5 个门禁脚本住在那里，含同波 G-04 的 `benchstatus.py`）
 *                     ⇒ `tools/` 顶层回到 12、`tools/gates/` 变 6 ⇒ 复绿。
 *                     **工具的行为、CLI、判据一字未改**，只换了落位。
 *==============================================================================
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Set, Tuple

# ── 退出码 ───────────────────────────────────────────────────────────────────
RC_RED = 1          # 判据违规（产品缺陷）
RC_ENV = 3          # 环境 / 前置未就绪（纪律③：绝不静默假绿）

# ── 三档 ─────────────────────────────────────────────────────────────────────
TIER_WHOLE = "WHOLE"      # 整函数未实现
TIER_BRANCH = "BRANCH"    # 分支拒绝
TIER_XK = "XKDOWN"        # 纯 XK 降级
TIERS: Tuple[str, ...] = (TIER_WHOLE, TIER_BRANCH, TIER_XK)
TIER_LABEL: Dict[str, str] = {
    TIER_WHOLE: "整函数未实现",
    TIER_BRANCH: "分支拒绝",
    TIER_XK: "纯 XK 降级",
}
TIER_BY_INDEX: Dict[int, str] = {0: TIER_WHOLE, 1: TIER_BRANCH, 2: TIER_XK}

# ── 位点（桩点在函数体里的位置性质）────────────────────────────────────────
SITE_U = "U"   # 无条件（所有路径都到桩）
SITE_P = "P"   # XK 缺席守卫内（XK 接入即实现）
SITE_R = "R"   # 运行时控制流内（只对某个参数组合拒绝）
SITE_E = "E"   # 状态转译回声（case 标签本身就是「未实现」状态 ⇒ 不是桩点）
SITE_LABEL: Dict[str, str] = {
    SITE_U: "无条件尾部返回",
    SITE_P: "`#ifndef XN_HAVE_XK` 守卫内",
    SITE_R: "运行时控制流块内",
    SITE_E: "状态转译回声（case 标签即未实现状态）",
}

# ── 桩点字面量（口径 A / B）────────────────────────────────────────────────
RE_STUB_DIRECT = re.compile(r"\breturn\s+XN_NOT_IMPLEMENTED\s*;")
RE_STUB_KHONEST = re.compile(r"\breturn\s+kHonestStub\s*;")
RE_STUB_SFAIL = re.compile(r"\breturn\s+sFail\(\s*kHonestStub\b")

#: 运行时控制流关键字（`{` 之前是它们 ⇒ 该块是控制流块，深度 +1）。
CONTROL_KEYWORDS = frozenset(
    ("if", "for", "while", "switch", "catch", "else", "do"))

#: 预处理指令里与几何内核构型相关的宏。
RE_XK_MACRO = re.compile(r"\bXN_HAVE_XK\b")


# ── 源码掩码（注释 ＋ 字面量 → 等长空白，保住行号）──────────────────────────
def mask(text: str) -> str:
    """把注释、字符串字面量、字符字面量替换成等长空白（**保留换行**）。

    ★ 为什么连**字符串**也要掩掉：判定依赖 `{}` / `()` 的配平，若字符串里
      出现花括号（例如 `"{"`），配平就会错 ⇒ 位点判定失真。
    ★ C++ 的**数字分隔符**（`1'000`）不是字符字面量 ⇒ 判 `'` 前一个非空白字符
      是不是字母/数字，是则**不**当字面量开头。
    """
    out = list(text)
    i = 0
    n = len(text)
    while i < n:
        c = text[i]
        if c == "/" and i + 1 < n and text[i + 1] == "/":
            j = text.find("\n", i)
            j = n if j < 0 else j
            for k in range(i, j):
                out[k] = " "
            i = j
        elif c == "/" and i + 1 < n and text[i + 1] == "*":
            j = text.find("*/", i + 2)
            j = n if j < 0 else j + 2
            for k in range(i, j):
                if text[k] != "\n":
                    out[k] = " "
            i = j
        elif c == '"':
            j = i + 1
            while j < n:
                if text[j] == "\\":
                    j += 2
                    continue
                if text[j] == '"':
                    j += 1
                    break
                j += 1
            for k in range(i, min(j, n)):
                if text[k] != "\n":
                    out[k] = " "
            i = j
        elif c == "'":
            prev = ""
            k = i - 1
            while k >= 0 and text[k] in " \t":
                k -= 1
            if k >= 0 and (text[k].isalnum() or text[k] == "_"):
                i += 1                 # 数字分隔符（如 1'000），不是字面量
                continue
            j = i + 1
            while j < n:
                if text[j] == "\\":
                    j += 2
                    continue
                if text[j] == "'":
                    j += 1
                    break
                j += 1
            for k in range(i, min(j, n)):
                if text[k] != "\n":
                    out[k] = " "
            i = j
        else:
            i += 1
    return "".join(out)


# ── 词法 ─────────────────────────────────────────────────────────────────────
RE_TOKEN = re.compile(
    r"(?P<ws>[ \t\r\n]+)"
    r"|(?P<id>[A-Za-z_][A-Za-z0-9_]*)"
    r"|(?P<num>[0-9]+(?:\.[0-9]*)?(?:[eE][+-]?[0-9]+)?)"
    r"|(?P<op>.)")


class Tok:
    """一个词法单元（种类 / 文本 / 在**掩码后**源码里的偏移）。"""

    __slots__ = ("kind", "text", "pos")

    def __init__(self, kind: str, text: str, pos: int) -> None:
        self.kind = kind
        self.text = text
        self.pos = pos

    def __repr__(self) -> str:                              # pragma: no cover
        return f"<Tok {self.kind} {self.text!r} @{self.pos}>"


def tokenize(code: str) -> List[Tok]:
    """把掩码后的源码切成词法单元（空白丢弃）。"""
    toks: List[Tok] = []
    for m in RE_TOKEN.finditer(code):
        kind = m.lastgroup or "op"
        if kind == "ws":
            continue
        toks.append(Tok(kind, m.group(0), m.start()))
    return toks


def _match_paren_back(toks: List[Tok], close_idx: int) -> int:
    """返回与 `toks[close_idx]`（一个 `)`）配对的 `(` 的下标；找不到返回 -1。"""
    depth = 0
    k = close_idx
    while k >= 0:
        if toks[k].text == ")":
            depth += 1
        elif toks[k].text == "(":
            depth -= 1
            if depth == 0:
                return k
        k -= 1
    return -1


def _match_brace_forward(toks: List[Tok], open_idx: int) -> int:
    """返回与 `toks[open_idx]`（一个 `{`）配对的 `}` 的下标；找不到返回 -1。"""
    depth = 0
    k = open_idx
    while k < len(toks):
        if toks[k].text == "{":
            depth += 1
        elif toks[k].text == "}":
            depth -= 1
            if depth == 0:
                return k
        k += 1
    return -1


def _is_control_brace(toks: List[Tok], brace_idx: int) -> bool:
    """该 `{` 是否开启一个**运行时控制流块**（if / else / for / while / switch）。"""
    if brace_idx < 1:
        return False
    prev = toks[brace_idx - 1]
    if prev.kind == "id" and prev.text in ("else", "do"):
        return True
    if prev.text != ")":
        return False
    open_idx = _match_paren_back(toks, brace_idx - 1)
    if open_idx <= 0:
        return False
    head = toks[open_idx - 1]
    return head.kind == "id" and head.text in CONTROL_KEYWORDS


def _case_label_text(toks: List[Tok], case_idx: int) -> str:
    """取 `case <标签>:` 的标签文本（到 `:` 为止）。"""
    parts: List[str] = []
    k = case_idx + 1
    while k < len(toks) and toks[k].text != ":" and len(parts) < 8:
        parts.append(toks[k].text)
        k += 1
    return " ".join(parts)


def scan_structure(toks: List[Tok]) -> Tuple[List[int], List[str]]:
    """逐词法单元给出 (运行时控制流深度, 当前 `case` 标签文本)。

    ★ `case` 标签是**状态转译回声**的判据来源：`case XK_NOT_IMPLEMENTED:
      return kHonestStub;` 里的桩点**不是**「本入口是桩」，而是**在转译**
      上游的未实现状态 ⇒ 必须与桩点分开。
    """
    depths: List[int] = []
    labels: List[str] = []
    depth = 0
    #: 每个块的三元组 [是否控制流块, 是否 switch 块, 当前 case 标签]
    stack: List[List[object]] = []
    for idx, tok in enumerate(toks):
        text = tok.text
        if text == "{":
            is_ctrl = _is_control_brace(toks, idx)
            is_switch = False
            if is_ctrl and idx >= 1 and toks[idx - 1].text == ")":
                open_idx = _match_paren_back(toks, idx - 1)
                if (open_idx > 0 and toks[open_idx - 1].kind == "id"
                        and toks[open_idx - 1].text == "switch"):
                    is_switch = True
            stack.append([is_ctrl, is_switch, ""])
            if is_ctrl:
                depth += 1
            depths.append(depth)
            labels.append(_current_case_label(stack))
        elif text == "}":
            if stack:
                entry = stack.pop()
                if entry[0]:
                    depth -= 1
            depths.append(depth)
            labels.append(_current_case_label(stack))
        elif text == "case":
            for entry in reversed(stack):
                if entry[1]:
                    entry[2] = _case_label_text(toks, idx)
                    break
            depths.append(depth)
            labels.append(_current_case_label(stack))
        else:
            depths.append(depth)
            labels.append(_current_case_label(stack))
    return depths, labels


def _current_case_label(stack: List[List[object]]) -> str:
    """最内层 switch 块的当前 `case` 标签（无 ⇒ 空串）。"""
    for entry in reversed(stack):
        if entry[1] and entry[2]:
            return str(entry[2])
    return ""


class FuncDef:
    """一个函数定义（名字 / 定义行 / 词法下标区间 / 源码偏移区间）。"""

    __slots__ = ("name", "def_line", "tok_open", "tok_close",
                 "pos_open", "pos_close")

    def __init__(self, name: str, def_line: int, tok_open: int, tok_close: int,
                 pos_open: int, pos_close: int) -> None:
        self.name = name
        self.def_line = def_line
        self.tok_open = tok_open
        self.tok_close = tok_close
        self.pos_open = pos_open
        self.pos_close = pos_close


def find_functions(code: str, toks: List[Tok]) -> List[FuncDef]:
    """找出全部**函数定义**（`{` 之前是 `)` 且其头是标识符 ⇒ 函数体）。"""
    out: List[FuncDef] = []
    i = 0
    n = len(toks)
    while i < n:
        if toks[i].text != "{":
            i += 1
            continue
        if i < 1 or toks[i - 1].text != ")":
            i += 1
            continue
        open_idx = _match_paren_back(toks, i - 1)
        if open_idx <= 0:
            i += 1
            continue
        head = toks[open_idx - 1]
        if head.kind != "id" or head.text in CONTROL_KEYWORDS:
            i += 1
            continue
        close_idx = _match_brace_forward(toks, i)
        if close_idx < 0:
            i += 1
            continue
        out.append(FuncDef(head.text, code.count("\n", 0, toks[open_idx].pos) + 1,
                            open_idx, close_idx, toks[i].pos, toks[close_idx].pos))
        i = close_idx + 1
    return out


def xk_absent_lines(code: str) -> List[bool]:
    """逐行给出「该行是否落在**XK 缺席**的预处理分支里」。

    ★ 只认三种形态：`#ifdef XN_HAVE_XK`（在场）／`#ifndef XN_HAVE_XK`（缺席）
      ／它们各自的 `#else`；其余 `#if` 一律视为**中性**（不改变判定）。
    """
    stack: List[str] = []
    out: List[bool] = []
    for raw in code.split("\n"):
        s = raw.strip()
        m = re.match(r"#\s*(ifdef|ifndef|if|elif|else|endif)\b(.*)$", s)
        if m:
            d = m.group(1)
            rest = m.group(2).strip()
            if d == "ifdef":
                stack.append("present" if RE_XK_MACRO.search(rest) else "neutral")
            elif d == "ifndef":
                stack.append("absent" if RE_XK_MACRO.search(rest) else "neutral")
            elif d == "if":
                neg = bool(re.search(r"!\s*(defined\s*\(\s*)?XN_HAVE_XK", rest))
                stack.append("absent" if neg else "neutral")
            elif d == "elif":
                top = stack[-1] if stack else "neutral"
                if RE_XK_MACRO.search(rest):
                    neg = bool(re.search(r"!\s*(defined\s*\(\s*)?XN_HAVE_XK", rest))
                    stack[-1] = "absent" if neg else "present"
                else:
                    stack[-1] = "neutral" if top in ("absent", "present") else top
            elif d == "else":
                if stack:
                    top = stack[-1]
                    stack[-1] = {"absent": "present", "present": "absent"}.get(
                        top, "neutral")
            elif d == "endif":
                if stack:
                    stack.pop()
        eff = "neutral"
        for v in stack:
            if v != "neutral":
                eff = v
        out.append(eff == "absent")
    return out


# ── 公共头声明 ───────────────────────────────────────────────────────────────
def public_declarations(root: Path) -> Dict[str, List[Tuple[str, int]]]:
    """扫描公共头 ⇒ {函数名: [(头文件相对路径, 行号), ...]}。

    ★ 判据：标识符后紧跟 `(`，且与之配对的 `)` 之后是 `;` 或 `{`
      ⇒ 是**声明**（原型或内联定义）；否则是调用/类型名，**不算**声明。
    """
    out: Dict[str, List[Tuple[str, int]]] = {}
    inc = root / "include" / "XN"
    if not inc.is_dir():
        return out
    for h in sorted(inc.rglob("*.h")):
        code = mask(h.read_text(encoding="utf-8", errors="replace"))
        toks = tokenize(code)
        rel = h.relative_to(root).as_posix()
        for idx, tok in enumerate(toks):
            if tok.kind != "id" or idx + 1 >= len(toks):
                continue
            if toks[idx + 1].text != "(":
                continue
            j = idx + 1
            depth = 0
            while j < len(toks):
                if toks[j].text == "(":
                    depth += 1
                elif toks[j].text == ")":
                    depth -= 1
                    if depth == 0:
                        break
                j += 1
            if j + 1 >= len(toks) or toks[j + 1].text not in (";", "{"):
                continue
            line = code.count("\n", 0, tok.pos) + 1
            out.setdefault(tok.text, []).append((rel, line))
    return out


# ── 桩点扫描 ────────────────────────────────────────────────────────────────
class Site:
    """一个桩点返回语句。"""

    __slots__ = ("file", "line", "token", "func", "kind", "scope")

    def __init__(self, file: str, line: int, token: str, func: str,
                 kind: str, scope: str) -> None:
        self.file = file
        self.line = line
        self.token = token
        self.func = func
        self.kind = kind
        self.scope = scope

    def loc(self) -> str:
        return f"{self.file}:{self.line}"

    def __repr__(self) -> str:                              # pragma: no cover
        return f"<Site {self.func} {self.loc()} {self.kind}>"


class Entry:
    """一个**对外入口**（公共头有声明 ＋ 仓内有桩点）的三档定性。"""

    __slots__ = ("symbol", "tier", "sites", "decls", "basis")

    def __init__(self, symbol: str) -> None:
        self.symbol = symbol
        self.tier = ""
        self.sites: List[Site] = []
        self.decls: List[Tuple[str, int]] = []
        self.basis = ""

    def primary_loc(self) -> str:
        return self.sites[0].loc() if self.sites else "-"


def _stub_kind_of(text: str) -> str:
    """桩点字面量的档内记号（口径 A 的两种形态 + 口径 B 的一种形态）。"""
    if RE_STUB_DIRECT.search(text):
        return "XN_NOT_IMPLEMENTED"
    if RE_STUB_KHONEST.search(text):
        return "kHonestStub"
    return "sFail(kHonestStub)"


def scan_sites(root: Path) -> Tuple[List[Site], Dict[str, List[Tuple[str, int]]]]:
    """扫描 `src/**/*.cpp` ⇒ (全部桩点, {函数名: [(文件, 定义行)]})。"""
    sites: List[Site] = []
    defs: Dict[str, List[Tuple[str, int]]] = {}
    src = root / "src"
    if not src.is_dir():
        return sites, defs
    for cpp in sorted(src.rglob("*.cpp")):
        raw = cpp.read_text(encoding="utf-8", errors="replace")
        code = mask(raw)
        toks = tokenize(code)
        depths, labels = scan_structure(toks)
        xk = xk_absent_lines(code)
        funcs = find_functions(code, toks)
        rel = cpp.relative_to(root).as_posix()
        for fdef in funcs:
            defs.setdefault(fdef.name, []).append((rel, fdef.def_line))
        positions = [t.pos for t in toks]
        for rx in (RE_STUB_DIRECT, RE_STUB_KHONEST, RE_STUB_SFAIL):
            for m in rx.finditer(code):
                pos = m.start()
                line = code.count("\n", 0, pos) + 1
                ti = _token_index_at(positions, pos)
                depth = depths[ti] if ti < len(depths) else 0
                label = labels[ti] if ti < len(labels) else ""
                owner = None
                for fdef in funcs:
                    if fdef.tok_open <= ti <= fdef.tok_close:
                        owner = fdef
                        break
                scope = owner.name if owner else "<文件作用域>"
                if depth > 0:
                    # ★ 状态转译回声：`case` 标签本身就是「未实现」状态 ⇒
                    #   这是**在转译上游的未实现**，不是「本入口是桩」。
                    kind = SITE_E if "NOT_IMPLEMENTED" in label else SITE_R
                elif xk[line - 1] if line - 1 < len(xk) else False:
                    kind = SITE_P
                else:
                    kind = SITE_U
                sites.append(Site(rel, line, _stub_kind_of(m.group(0)),
                                  scope, kind, scope))
    sites.sort(key=lambda s: (s.file, s.line))
    return sites, defs


def _token_index_at(positions: List[int], pos: int) -> int:
    """返回覆盖 `pos` 的词法单元下标（找不到 ⇒ 末尾）。"""
    import bisect
    i = bisect.bisect_right(positions, pos) - 1
    return i if i >= 0 else 0


# ── 三档判定 ────────────────────────────────────────────────────────────────
def classify_entry(entry: Entry) -> None:
    """按位点集合给入口定档（互斥且穷尽），并写出判据依据。"""
    kinds = {s.kind for s in entry.sites}
    if kinds == {SITE_U}:
        entry.tier = TIER_WHOLE
        entry.basis = ("全部桩点为无条件尾部返回（该入口所有路径都到桩）"
                       f"：{len(entry.sites)} 处")
    elif kinds == {SITE_P}:
        entry.tier = TIER_XK
        entry.basis = ("全部桩点落在 `#ifndef XN_HAVE_XK` 守卫内"
                       "（XK 接入即实现，本仓实现已存在）"
                       f"：{len(entry.sites)} 处")
    else:
        entry.tier = TIER_BRANCH
        n_r = sum(1 for s in entry.sites if s.kind == SITE_R)
        n_p = sum(1 for s in entry.sites if s.kind == SITE_P)
        n_u = sum(1 for s in entry.sites if s.kind == SITE_U)
        entry.basis = (f"桩点条件可达（运行时条件 {n_r} 处 / XK 缺席守卫 {n_p} 处"
                       f" / 无条件尾部 {n_u} 处）⇒ 不是整函数桩")


def build_entries(root: Path) -> Tuple[List[Entry], List[Site], List[Site], Dict[str, int]]:
    """⇒ (入口清单, 非入口真桩点, 状态转译回声, 计数散料)。"""
    sites, defs = scan_sites(root)
    decls = public_declarations(root)
    entries: Dict[str, Entry] = {}
    non_entry: List[Site] = []
    echoes: List[Site] = []
    for site in sites:
        if site.kind == SITE_E:
            echoes.append(site)
            continue
        if site.func in decls:
            e = entries.get(site.func)
            if e is None:
                e = Entry(site.func)
                e.decls = decls[site.func]
                entries[site.func] = e
            e.sites.append(site)
        else:
            non_entry.append(site)
    out = []
    for e in entries.values():
        classify_entry(e)
        out.append(e)
    out.sort(key=lambda e: (TIERS.index(e.tier), e.symbol))

    def _is_a(s: Site) -> bool:
        return s.token != "sFail(kHonestStub)"

    sites_a = sum(1 for s in sites if _is_a(s))
    echo_a = sum(1 for s in echoes if _is_a(s))
    non_a = sum(1 for s in non_entry if _is_a(s))
    stats = {
        # 口径 A / B：**字面扫描**的桩点返回语句数（与台账 D-273 的 49/50 同口径）
        "sites_a": sites_a,
        "sites_b": len(sites),
        # 口径 A′：**真桩点**＝口径 A 扣除「状态转译回声」
        "real_points": sites_a - echo_a,
        "echo_sites": echo_a,
        "echo_sites_b": len(echoes),
        "entry_sites_a": sites_a - echo_a - non_a,
        "non_entry_sites": non_a,
        "non_entry_sites_b": len(non_entry),
        "functions_with_stubs": len(defs),
    }
    return out, non_entry, echoes, stats


# ── 冻结清单 ────────────────────────────────────────────────────────────────
class ExpectFile:
    """冻结清单的解析结果。"""

    def __init__(self) -> None:
        self.entries: Dict[str, Tuple[str, str]] = {}   # 符号 → (档位, 导航行)
        self.echoes: Dict[str, str] = {}                # 回声符号 → 导航行
        self.counts: Optional[Tuple[int, int, int]] = None
        self.stubs: Optional[Tuple[int, int, int]] = None
        self.errors: List[str] = []


def parse_expect(text: str, path: Path) -> ExpectFile:
    """解析冻结清单（缺一即判红：段数、档位名、计数行）。"""
    out = ExpectFile()
    for lineno, raw in enumerate(text.split("\n"), 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        parts = [p.strip() for p in s.split("|")]
        kind = parts[0]
        if kind == "STUB":
            if len(parts) != 4:
                out.errors.append(f"{path.as_posix()}:{lineno}: STUB 行须 4 段"
                                  f"（档位|符号|文件:行号），实为 {len(parts)} 段")
                continue
            tier, sym, loc = parts[1], parts[2], parts[3]
            if tier not in TIERS:
                out.errors.append(f"{path.as_posix()}:{lineno}: 未知档位 `{tier}`"
                                  f"（须为 {'/'.join(TIERS)}）")
                continue
            if not sym:
                out.errors.append(f"{path.as_posix()}:{lineno}: STUB 行的符号名为空")
                continue
            if sym in out.entries:
                out.errors.append(f"{path.as_posix()}:{lineno}: 符号 `{sym}` 重复登记")
                continue
            out.entries[sym] = (tier, loc)
        elif kind == "ECHO":
            if len(parts) != 3:
                out.errors.append(f"{path.as_posix()}:{lineno}: ECHO 行须 3 段"
                                  f"（符号|文件:行号），实为 {len(parts)} 段")
                continue
            sym, loc = parts[1], parts[2]
            if not sym:
                out.errors.append(f"{path.as_posix()}:{lineno}: ECHO 行的符号名为空")
                continue
            if sym in out.echoes:
                out.errors.append(f"{path.as_posix()}:{lineno}: 回声 `{sym}` 重复登记")
                continue
            out.echoes[sym] = loc
        elif kind == "COUNT":
            if len(parts) != 4:
                out.errors.append(f"{path.as_posix()}:{lineno}: COUNT 行须 4 段"
                                  f"（整函数未实现|分支拒绝|纯 XK 降级）")
                continue
            try:
                out.counts = (int(parts[1]), int(parts[2]), int(parts[3]))
            except ValueError:
                out.errors.append(f"{path.as_posix()}:{lineno}: COUNT 行的计数不是整数")
        elif kind == "STUBS":
            if len(parts) != 4:
                out.errors.append(f"{path.as_posix()}:{lineno}: STUBS 行须 4 段"
                                  f"（口径A 字面|口径B 字面|真桩点）")
                continue
            try:
                out.stubs = (int(parts[1]), int(parts[2]), int(parts[3]))
            except ValueError:
                out.errors.append(f"{path.as_posix()}:{lineno}: STUBS 行的计数不是整数")
        else:
            out.errors.append(f"{path.as_posix()}:{lineno}: 未知行类型 `{kind}`"
                              f"（须为 STUB / ECHO / COUNT / STUBS）")
    return out


def _split_locs(text: str) -> Set[str]:
    """把「文件:行号,文件:行号」拆成集合；`-` 视为「未登记导航行」。"""
    if not text:
        return set()
    parts = {p.strip() for p in text.split(",") if p.strip()}
    if "-" in parts:
        return set()
    return parts


def compare(entries: List[Entry], echoes: List[Site], stats: Dict[str, int],
            exp: ExpectFile, expect_path: Path,
            want_counts: Optional[Tuple[int, int, int]],
            want_stubs: Optional[Tuple[int, int, int]]
            ) -> Tuple[List[str], List[str]]:
    """双向逐项比对 ⇒ (违规列表, 提示列表)（违规为空 ⇒ 绿）。

    ★ **行号只是导航、符号名才是锚点** ⇒ 导航行漂移进**提示**，**不进违规**。
    """
    violations: List[str] = list(exp.errors)
    notes: List[str] = []
    actual = {e.symbol: e for e in entries}

    # ① 期望有而实际无
    for sym in sorted(exp.entries):
        if sym not in actual:
            violations.append(f"**期望有而实际无**：冻结清单登记了 `{sym}`，"
                              f"但仓内实测不到该入口的桩点（桩点被删/改名/降级）")
    # ② 实际有而期望无
    for sym in sorted(actual):
        if sym not in exp.entries:
            violations.append(f"**实际有而期望无**：仓内实测出入口 `{sym}`"
                              f"（{actual[sym].tier}），但冻结清单未登记"
                              f"（新增入口 ⇒ 必须重拍清单）")
    # ③ 档位不符（定性变了 ⇒ 估工口径变了 ⇒ 必须重拍清单）
    for sym in sorted(set(exp.entries) & set(actual)):
        want_tier = exp.entries[sym][0]
        got_tier = actual[sym].tier
        if want_tier != got_tier:
            violations.append(
                f"**档位不符**：`{sym}` 冻结为 {want_tier}"
                f"（{TIER_LABEL.get(want_tier, '?')}），实测为 {got_tier}"
                f"（{TIER_LABEL.get(got_tier, '?')}）⇒ 定性变了 ⇒ 必须重拍清单")
        else:
            want_locs = _split_locs(exp.entries[sym][1])
            got_locs = {s.loc() for s in actual[sym].sites}
            if want_locs and "-" not in want_locs and want_locs != got_locs:
                notes.append(
                    f"导航行漂移：`{sym}` 清单记 {sorted(want_locs)}，"
                    f"实测 {sorted(got_locs)}"
                    f"（行号只是导航、符号名才是锚点 ⇒ **不判红**，仅提示）")

    # ④ 状态转译回声的登记（★ case 分支与桩点返回点必须分开登记）
    actual_echo = {s.func: s for s in echoes}
    for sym in sorted(exp.echoes):
        if sym not in actual_echo:
            violations.append(f"**期望有而实际无（回声）**：冻结清单登记了状态转译回声 "
                              f"`{sym}`，但仓内实测不到 ⇒ 回声被删或改写")
    for sym in sorted(actual_echo):
        if sym not in exp.echoes:
            violations.append(f"**实际有而期望无（回声）**：仓内实测到状态转译回声 "
                              f"`{sym}`（{actual_echo[sym].loc()}），但冻结清单未登记"
                              f"（新增回声 ⇒ 必须重拍清单）")

    # ⑤ 三档计数
    got_counts = tuple(
        sum(1 for e in entries if e.tier == t) for t in TIERS)
    want = want_counts if want_counts is not None else exp.counts
    if want is None:
        violations.append(f"冻结清单 {expect_path.as_posix()} 缺 `COUNT` 行"
                          f"（三档计数必须登记 ⇒ 期望值不得写死在代码里）")
    elif tuple(want) != got_counts:
        violations.append(
            f"**三档计数不符**：期望 {want[0]}/{want[1]}/{want[2]}"
            f"（整函数未实现/分支拒绝/纯 XK 降级），实测 "
            f"{got_counts[0]}/{got_counts[1]}/{got_counts[2]}")

    # ⑥ 桩点总数（口径 A 字面 / 口径 B 字面 / 真桩点）
    got_stubs = (stats["sites_a"], stats["sites_b"], stats["real_points"])
    want_s = want_stubs if want_stubs is not None else exp.stubs
    if want_s is None:
        violations.append(f"冻结清单 {expect_path.as_posix()} 缺 `STUBS` 行"
                          f"（桩点总数必须登记 ⇒ 期望值不得写死在代码里）")
    elif tuple(want_s) != got_stubs:
        violations.append(
            f"**桩点总数不符**：期望 口径A字面={want_s[0]} / 口径B字面={want_s[1]} / "
            f"真桩点={want_s[2]}，实测 口径A字面={got_stubs[0]} / "
            f"口径B字面={got_stubs[1]} / 真桩点={got_stubs[2]}")
    return violations, notes


# ── 报告 ────────────────────────────────────────────────────────────────────
def report(entries: List[Entry], non_entry: List[Site], echoes: List[Site],
           stats: Dict[str, int], violations: Sequence[str],
           notes: Sequence[str], as_json: bool) -> int:
    got_counts = {t: sum(1 for e in entries if e.tier == t) for t in TIERS}
    if as_json:
        print(json.dumps({
            "counts": got_counts,
            "total_entries": len(entries),
            "stats": stats,
            "entries": [{"symbol": e.symbol, "tier": e.tier,
                         "tier_label": TIER_LABEL.get(e.tier, "?"),
                         "loc": e.primary_loc(),
                         "decls": [f"{p}:{l}" for p, l in e.decls],
                         "basis": e.basis,
                         "sites": [{"loc": s.loc(), "kind": s.kind,
                                    "token": s.token} for s in e.sites]}
                        for e in entries],
            "non_entry_sites": [{"loc": s.loc(), "func": s.func,
                                 "kind": s.kind} for s in non_entry],
            "echo_sites": [{"loc": s.loc(), "func": s.func,
                            "kind": s.kind, "token": s.token} for s in echoes],
            "violations": list(violations),
            "notes": list(notes),
        }, ensure_ascii=False, indent=2, sort_keys=True))
        return RC_RED if violations else 0

    print("XN · 桩点三档口径（整函数未实现 / 分支拒绝 / 纯 XK 降级）")
    print(f"  对外入口（公共头有声明且仓内有桩点）：{len(entries)} 个")
    for t in TIERS:
        print(f"    - {t:<7s} {TIER_LABEL[t]:<8s} {got_counts[t]:>3d} 个")
    print(f"  桩点口径：口径A 字面 {stats['sites_a']} 处 / 口径B 字面 "
          f"{stats['sites_b']} 处 ⇒ **真桩点** {stats['real_points']} 处"
          f"（扣除状态转译回声 {stats['echo_sites']} 处）")
    print(f"  分布：入口桩点 {stats['entry_sites_a']} 处 ＋ 非入口真桩点 "
          f"{stats['non_entry_sites']} 处")
    print("  ── 逐条清单（符号名 ｜ 档位 ｜ 文件:行号 ｜ 判据依据）──────────")
    for e in entries:
        locs = ", ".join(s.loc() for s in e.sites)
        print(f"    {e.symbol:<28s} {e.tier:<7s} {locs:<44s} {e.basis}")
        if e.decls:
            d0 = ", ".join(f"{p}:{l}" for p, l in e.decls)
            print(f"      公共头声明：{d0}")
    if echoes:
        print(f"  ── 状态转译回声（{len(echoes)} 处；**不是**桩点，单列登记）──")
        for s in echoes:
            print(f"    {s.func:<28s} {s.kind:<3s} {s.loc()}  {s.token}")
    if non_entry:
        print(f"  ── 非入口真桩点（{len(non_entry)} 处；口径 A "
              f"{stats['non_entry_sites']} 处 ＋ 口径 B 多出 "
              f"{stats['non_entry_sites_b'] - stats['non_entry_sites']} 处；"
              f"内部静态助手 / 策略族入口）──")
        for s in non_entry:
            print(f"    {s.func:<28s} {s.kind:<3s} {s.loc()}")
    for n in notes:
        print(f"  ⚠ {n}")
    if violations:
        print(f"  ✗ 违规：{len(violations)} 条")
        for v in violations:
            print(f"    - {v}")
    else:
        print("  ✓ 违规：0 条 ⇒ 三档口径与冻结清单（双向）一致")
    print(f"  合计违规：{len(violations)} 条 ⇒ {'红' if violations else '绿'}")
    return RC_RED if violations else 0


# ── selftest（自造数据驱动；不依赖真实仓内状态）─────────────────────────────
SELFTEST_HEADER = """\
XnStatus XnSynth_Whole(int32_t x);
XnStatus XnSynth_Branch(int32_t x);
XnStatus XnSynth_Xk(int32_t x);
XnStatus XnSynth_Mixed(int32_t x);
"""

SELFTEST_SRC = """\
#include "XN/Synth.h"

XnStatus XnSynth_Whole(int32_t x)
{
    if (x < 0) {
        return XN_BAD_PARAM;
    }
    (void)x;
    return XN_NOT_IMPLEMENTED;
}

XnStatus XnSynth_Branch(int32_t x)
{
    if (x > 1) {
        return XN_NOT_IMPLEMENTED;
    }
    return XN_OK;
}

XnStatus XnSynth_Xk(int32_t x)
{
#ifndef XN_HAVE_XK
    (void)x;
    return XN_NOT_IMPLEMENTED;
#else
    (void)x;
    return XN_OK;
#endif
}

XnStatus XnSynth_Mixed(int32_t x)
{
#ifndef XN_HAVE_XK
    (void)x;
    return XN_NOT_IMPLEMENTED;
#else
    (void)x;
    return XN_NOT_IMPLEMENTED;
#endif
}

static XnStatus sSynthEcho(int32_t x)
{
    switch (x) {
    case XK_NOT_IMPLEMENTED:
        return kHonestStub;
    default:
        return XN_OK;
    }
}

static XnStatus sSynthPropagate(int32_t x)
{
    XnStatus st = (x > 0) ? XN_OK : XN_BAD_PARAM;
    return st;
}
"""

#: ★ 导航行一律写 `-`：**行号只是导航、符号名才是锚点** ⇒ 夹具不钉行号
#:   （钉了就会随夹具文本改动而漂移 ⇒ 反例退化成假绿）。
SELFTEST_EXPECT = """\
STUB | WHOLE | XnSynth_Whole | -
STUB | BRANCH | XnSynth_Branch | -
STUB | XKDOWN | XnSynth_Xk | -
STUB | BRANCH | XnSynth_Mixed | -
ECHO | sSynthEcho | -
COUNT | 1 | 2 | 1
STUBS | 6 | 6 | 5
"""


def _make_fixture(base: Path, expect_text: str = SELFTEST_EXPECT) -> Tuple[Path, Path]:
    """造一棵合成树（临时目录）⇒ (源码根, 冻结清单路径)。"""
    (base / "include" / "XN").mkdir(parents=True, exist_ok=True)
    (base / "src").mkdir(parents=True, exist_ok=True)
    (base / "include" / "XN" / "Synth.h").write_text(SELFTEST_HEADER,
                                                      encoding="utf-8")
    (base / "src" / "Synth.cpp").write_text(SELFTEST_SRC, encoding="utf-8")
    exp_path = base / "expect.txt"
    exp_path.write_text(expect_text, encoding="utf-8")
    return base, exp_path


def selftest() -> int:
    """用合成正反例钉住判据的两侧行为（含**阳性对照**）。"""
    bad = 0

    def chk(name: str, cond: bool, detail: str = "") -> None:
        nonlocal bad
        if cond:
            print(f"  selftest OK    {name}")
        else:
            print(f"  selftest FAILED {name}：{detail}")
            bad += 1

    def mut(before: str, after: str, what: str) -> str:
        """断言「变异**真的发生**了」——变异退化成恒等 ⇒ 反例变正例 ⇒ 假绿。"""
        if before == after:
            chk(f"变异有效性：{what} 的变异**未生效**", False,
                "变异前后文本逐字相同 ⇒ 该反例已退化成正例（假绿）")
        return after

    with tempfile.TemporaryDirectory(prefix="xn_stubclass_st_") as td:
        base = Path(td)

        # ① 正例：清单与实测一致 ⇒ 绿
        r1 = base / "ok"
        root1, exp1 = _make_fixture(r1)
        entries1, non1, echo1, stats1 = build_entries(root1)
        exp1o = parse_expect(exp1.read_text(encoding="utf-8"), exp1)
        v1, n1 = compare(entries1, echo1, stats1, exp1o, exp1, None, None)
        chk("① 清单与实测一致 ⇒ 绿（正例）", not v1, f"实得违规：{v1}")

        # ② ★ **反向判据**：确属「分支拒绝」的样本 ⇒ 必须归第 2 档
        got = {e.symbol: e.tier for e in entries1}
        chk("② 反向判据：分支拒绝样本 ⇒ 归 BRANCH 而非 WHOLE",
            got.get("XnSynth_Branch") == TIER_BRANCH,
            f"实得 {got.get('XnSynth_Branch')}")
        chk("② 反向判据：整函数样本 ⇒ 归 WHOLE",
            got.get("XnSynth_Whole") == TIER_WHOLE,
            f"实得 {got.get('XnSynth_Whole')}")
        chk("② 反向判据：XK 缺席样本 ⇒ 归 XKDOWN",
            got.get("XnSynth_Xk") == TIER_XK,
            f"实得 {got.get('XnSynth_Xk')}")
        chk("② 反向判据：U 与 P 兼有 ⇒ 归 BRANCH（不是整函数未实现）",
            got.get("XnSynth_Mixed") == TIER_BRANCH,
            f"实得 {got.get('XnSynth_Mixed')}")

        # ③ 期望有而实际无 ⇒ 红（清单登记了一个仓里根本没有的入口）
        exp3 = mut(SELFTEST_EXPECT,
                   SELFTEST_EXPECT.replace(
                       "STUB | WHOLE | XnSynth_Whole | -\n",
                       "STUB | WHOLE | XnSynth_Whole | -\n"
                       "STUB | WHOLE | XnSynth_Ghost | -\n"),
                   "③ 期望清单多登记一个不存在的入口")
        r3 = base / "missing"
        root3, expp3 = _make_fixture(r3, exp3)
        e3, n3, x3, s3 = build_entries(root3)
        ex3 = parse_expect(expp3.read_text(encoding="utf-8"), expp3)
        v3, _ = compare(e3, x3, s3, ex3, expp3, None, None)
        chk("③ 期望有而实际无 ⇒ 红",
            any("期望有而实际无" in x for x in v3), f"实得违规：{v3}")

        # ④ 实际有而期望无 ⇒ 红
        exp4 = mut(SELFTEST_EXPECT,
                   SELFTEST_EXPECT.replace(
                       "STUB | BRANCH | XnSynth_Branch | -\n", ""),
                   "④ 期望清单少登记一条")
        r4 = base / "extra"
        root4, expp4 = _make_fixture(r4, exp4)
        e4, n4, x4, s4 = build_entries(root4)
        ex4 = parse_expect(expp4.read_text(encoding="utf-8"), expp4)
        v4, _ = compare(e4, x4, s4, ex4, expp4, None, None)
        chk("④ 实际有而期望无 ⇒ 红",
            any("实际有而期望无" in x for x in v4), f"实得违规：{v4}")

        # ⑤ 档位不符 ⇒ 红
        exp5 = mut(SELFTEST_EXPECT,
                   SELFTEST_EXPECT.replace(
                       "STUB | BRANCH | XnSynth_Branch | -",
                       "STUB | WHOLE | XnSynth_Branch | -"),
                   "⑤ 档位被改错")
        r5 = base / "tier"
        root5, expp5 = _make_fixture(r5, exp5)
        e5, n5, x5, s5 = build_entries(root5)
        ex5 = parse_expect(expp5.read_text(encoding="utf-8"), expp5)
        v5, _ = compare(e5, x5, s5, ex5, expp5, None, None)
        chk("⑤ 档位不符 ⇒ 红",
            any("档位不符" in x for x in v5), f"实得违规：{v5}")

        # ⑥ 三档计数不符 ⇒ 红
        exp6 = mut(SELFTEST_EXPECT,
                   SELFTEST_EXPECT.replace("COUNT | 1 | 2 | 1", "COUNT | 2 | 2 | 1"),
                   "⑥ COUNT 行被改错")
        r6 = base / "count"
        root6, expp6 = _make_fixture(r6, exp6)
        e6, n6, x6, s6 = build_entries(root6)
        ex6 = parse_expect(expp6.read_text(encoding="utf-8"), expp6)
        v6, _ = compare(e6, x6, s6, ex6, expp6, None, None)
        chk("⑥ 三档计数不符 ⇒ 红",
            any("三档计数不符" in x for x in v6), f"实得违规：{v6}")

        # ⑦ 桩点总数不符 ⇒ 红
        exp7 = mut(SELFTEST_EXPECT,
                   SELFTEST_EXPECT.replace("STUBS | 6 | 6 | 5", "STUBS | 4 | 4 | 4"),
                   "⑦ STUBS 行被改错")
        r7 = base / "stubs"
        root7, expp7 = _make_fixture(r7, exp7)
        e7, n7, x7, s7 = build_entries(root7)
        ex7 = parse_expect(expp7.read_text(encoding="utf-8"), expp7)
        v7, _ = compare(e7, x7, s7, ex7, expp7, None, None)
        chk("⑦ 桩点总数不符 ⇒ 红",
            any("桩点总数不符" in x for x in v7), f"实得违规：{v7}")

        # ⑧ 期望值可被参数覆盖（COUNT / STUBS 行被改错时，覆盖参数把它救回来 ⇒ 绿）
        v8, _ = compare(e7, x7, s7, ex7, expp7, (1, 2, 1), (6, 6, 5))
        chk("⑧ 期望值可被命令行覆盖（覆盖后 ⇒ 绿）",
            not any("三档计数不符" in x or "桩点总数不符" in x for x in v8),
            f"实得违规：{v8}")

        # ⑨ 清单缺 COUNT / STUBS 行 ⇒ 红（期望值不得写死在代码里）
        exp9 = mut(SELFTEST_EXPECT,
                   "\n".join(l for l in SELFTEST_EXPECT.split("\n")
                             if not l.startswith(("COUNT", "STUBS"))),
                   "⑨ 清单缺 COUNT / STUBS 行")
        r9 = base / "nocount"
        root9, expp9 = _make_fixture(r9, exp9)
        e9, n9, x9, s9 = build_entries(root9)
        ex9 = parse_expect(expp9.read_text(encoding="utf-8"), expp9)
        v9, _ = compare(e9, x9, s9, ex9, expp9, None, None)
        chk("⑨ 清单缺 COUNT / STUBS 行 ⇒ 红",
            any("缺 `COUNT` 行" in x or "缺 `STUBS` 行" in x for x in v9),
            f"实得违规：{v9}")

        # ⑩ 非入口桩点不计入入口清单（内部静态助手不算对外入口）
        r10 = base / "nonentry"
        root10, expp10 = _make_fixture(r10)
        (root10 / "src" / "Synth.cpp").write_text(
            SELFTEST_SRC + "\nstatic XnStatus sSynthHelper(int32_t x)\n{\n"
            "    (void)x;\n    return kHonestStub;\n}\n", encoding="utf-8")
        e10, n10, x10, s10 = build_entries(root10)
        chk("⑩ 内部静态助手不计入入口（只进「非入口真桩点」）",
            s10["non_entry_sites"] == 1 and len(e10) == 4,
            f"实得 非入口={s10['non_entry_sites']} 入口={len(e10)}")

        # ⑪ ★ **错误传播不是桩点**：`return st;` 不得计入（否则计数严重虚高）
        chk("⑪ 错误传播 `return st;` 不计入桩点",
            stats1["sites_a"] == 6 and stats1["real_points"] == 5
            and not any(s.func == "sSynthPropagate" for s in non1),
            f"实得 口径A={stats1['sites_a']} 真桩点={stats1['real_points']}")

        # ⑫ ★ **状态转译回声单列**：`case XK_NOT_IMPLEMENTED: return kHonestStub;`
        #      不是「本入口是桩」⇒ 不进三档、不进真桩点，但**必须被登记**
        chk("⑫ 状态转译回声单列（不进三档、不计真桩点、但被检出）",
            len(echo1) == 1 and echo1[0].func == "sSynthEcho"
            and stats1["echo_sites"] == 1 and stats1["real_points"] == 5
            and not any(e.symbol == "sSynthEcho" for e in entries1),
            f"实得 回声={[(e.func, e.loc()) for e in echo1]} "
            f"真桩点={stats1['real_points']}")

        # ⑬ 回声未登记 ⇒ 红（双向）
        exp13 = mut(SELFTEST_EXPECT,
                    SELFTEST_EXPECT.replace("ECHO | sSynthEcho | -\n", ""),
                    "⑬ 回声未登记")
        r13 = base / "echo"
        root13, expp13 = _make_fixture(r13, exp13)
        e13, n13, x13, s13 = build_entries(root13)
        ex13 = parse_expect(expp13.read_text(encoding="utf-8"), expp13)
        v13, _ = compare(e13, x13, s13, ex13, expp13, None, None)
        chk("⑬ 状态转译回声未登记 ⇒ 红",
            any("实际有而期望无（回声）" in x for x in v13), f"实得违规：{v13}")

        # ⑭ 导航行漂移 ⇒ **只提示不判红**（行号只是导航、符号名才是锚点）
        exp14 = mut(SELFTEST_EXPECT,
                    SELFTEST_EXPECT.replace(
                        "STUB | WHOLE | XnSynth_Whole | -",
                        "STUB | WHOLE | XnSynth_Whole | src/Synth.cpp:999"),
                    "⑭ 导航行漂移")
        r14 = base / "drift"
        root14, expp14 = _make_fixture(r14, exp14)
        e14, n14, x14, s14 = build_entries(root14)
        ex14 = parse_expect(expp14.read_text(encoding="utf-8"), expp14)
        v14, n14b = compare(e14, x14, s14, ex14, expp14, None, None)
        chk("⑭ 导航行漂移 ⇒ 只提示、不判红",
            not v14 and any("导航行漂移" in x for x in n14b),
            f"实得违规：{v14} 提示：{n14b}")

    if bad:
        print(f"selftest FAILED: {bad} 项失败")
        return RC_RED
    print("selftest OK: 桩点三档判据 14 组正反例全部命中预期"
          "（含反向判据的阳性对照 ②、双向比对 ③④、回声单列 ⑫⑬、"
          "错误传播排除 ⑪、导航漂移只提示 ⑭）")
    return 0


# ── 主流程 ──────────────────────────────────────────────────────────────────
def find_root(start: Path) -> Path:
    """向上找仓库根（须同时有 `include/XN` 与 `src`）。"""
    cur = start.resolve()
    for cand in [cur] + list(cur.parents):
        if (cand / "include" / "XN").is_dir() and (cand / "src").is_dir():
            return cand
    return cur


def _parse_counts(text: str, what: str) -> Tuple[int, int, int]:
    parts = [p.strip() for p in text.split(",")]
    if len(parts) != 3:
        raise argparse.ArgumentTypeError(f"{what} 须为三个逗号分隔的整数")
    try:
        return (int(parts[0]), int(parts[1]), int(parts[2]))
    except ValueError:
        raise argparse.ArgumentTypeError(f"{what} 须为三个逗号分隔的整数")


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="桩点三档口径机器判定（整函数未实现 / 分支拒绝 / 纯 XK 降级）"
                    " ＋ 与冻结清单双向比对")
    ap.add_argument("--root", default=None,
                    help="源码根（默认：向上自动找含 include/XN 与 src 的目录）")
    ap.add_argument("--expect", default=None,
                    help="冻结清单路径（默认 <root>/tools/gates/stubclass-expect.txt）")
    ap.add_argument("--expect-counts", default=None,
                    help="**覆盖**期望的三档计数（整函数未实现,分支拒绝,纯 XK 降级）"
                         "——默认取自冻结清单的 COUNT 行")
    ap.add_argument("--expect-stubs", default=None,
                    help="**覆盖**期望的桩点总数（口径A,口径B,非入口桩点）"
                         "——默认取自冻结清单的 STUBS 行")
    ap.add_argument("--json", action="store_true", help="以 JSON 输出结果")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑合成正反例自测（临时目录，不碰主树）")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    root = find_root(Path(args.root) if args.root else Path.cwd())
    expect_path = (Path(args.expect) if args.expect
                   else root / "tools" / "gates" / "stubclass-expect.txt")
    if not expect_path.is_file():
        print(f"ERROR: 冻结清单不存在：{expect_path.as_posix()}"
              f" ⇒ 本门禁**本次未生效**（显式非零，纪律③），绝不静默通过",
              file=sys.stderr)
        return RC_ENV
    if not (root / "src").is_dir():
        print(f"ERROR: 源码根无效：{root.as_posix()}（缺 src/）⇒ 显式非零",
              file=sys.stderr)
        return RC_ENV

    want_counts = (_parse_counts(args.expect_counts, "--expect-counts")
                   if args.expect_counts else None)
    want_stubs = (_parse_counts(args.expect_stubs, "--expect-stubs")
                  if args.expect_stubs else None)

    entries, non_entry, echoes, stats = build_entries(root)
    exp = parse_expect(expect_path.read_text(encoding="utf-8"), expect_path)
    violations, notes = compare(entries, echoes, stats, exp, expect_path,
                                want_counts, want_stubs)
    if want_counts is not None or want_stubs is not None:
        print("  ⚠ 本次三档计数 / 桩点总数的期望值已被**命令行覆盖**"
              "（命令行 > 冻结清单）")
    return report(entries, non_entry, echoes, stats, violations, notes,
                  args.json)


if __name__ == "__main__":
    sys.exit(main())
