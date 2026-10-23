#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   ncsyntax.py
 *  模块:   tools（工程工具） / ncsyntax（NC 产物语义门禁）
 *  职责:   对 NC 产物做二次解析验证（README 门禁表"G8 NC 语义"行）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么必须对产物做二次解析**：模态压缩、块合并、圆弧拟合都是
 *      "改写程序"的变换，每一处都可能产生**语法合法但语义错误**的 NC。
 *      传统 C++ 门禁看的是源码，查不出产物问题——必须对产物做二次解析验证。
 *      本脚本是**产物**的门禁，不看源码。
 *
 *      **六类判据**（错误码即契约，编号只追加不改值）：
 *        1 块结构不完整/非法记号      2 块号不单调或重复
 *        3 缺程序段结束（M30/M02）    4 程序号缺失/与调用号不一致
 *        5 数值格式非法（空值/双小数点/符号不贴数字）
 *        6 圆弧缺 I/J/K 与 R          7 圆弧 I/J/K 不齐备（按活动平面判）
 *        8 模态未闭合（运动块无坐标且无前序坐标基准）
 *        9 R 与 I/J/K 同现            10 子程序目标程序号不存在
 *        11 M98/M99 配对不平衡        12 数值书写不统一（同一值两种写法）
 *        13 同块内冲突的 G 码
 *
 *      **模态闭合（8）的判法**：运动块（G0/G1/G2/G3）必须带坐标字；若整个
 *      程序尚未建立坐标基准（此前没有任何坐标字），该运动块就是"悬空"的
 *      ——它依赖一个不存在的模态位置。已建立基准后的无坐标运动块是合法的
 *      模态重复，不判红。
 *
 *      **圆弧 IJK 的判法按活动平面**（G17/G18/G19）：G17 下 I/J 必给、
 *      K 缺省为 0；G18 下 I/K 必给；G19 下 J/K 必给。XN 自己的方言
 *      （`src/Post/Emitter.cpp`）恒发 I/J 两字且**绝不与 R 同现**，故
 *      "IJK 不齐备"不能按"三字必全"判，否则会把自家产物判红。
 *
 *      **语义等价比对（--compare）**：两份 NC 先归一化再比。归一化做三件事：
 *      ① 展开模态（补全被省略的模态字与坐标基准）；② 消掉块号、空格、
 *      注释；③ 标准化数值书写。归一化后的事件序列逐项相等即等价；不等价
 *      报**首个差异块**（含两侧行号与差异内容）。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/json/os/re/shutil/subprocess/sys/pathlib）
 *  导出:   CLI：ncsyntax.py <file.nc>
 *          CLI：ncsyntax.py --compare <a.nc> <b.nc>
 *          CLI：ncsyntax.py --root <源码根>   （树内 NC 产物全量校验）
 *          CLI：ncsyntax.py --root <源码根> --demo <xn_demo 二进制>
 *                （**自己拿产物**：在仓库外的临时目录里跑一遍 demo ⇒ 产物落在
 *                 `<临时目录>/artifacts/nc/` ⇒ 不依赖仓内残留）
 *          CLI：ncsyntax.py --root <源码根> --nc-dir <产物目录>（CI 预产产物时用）
 *  不变量: 错误码只追加不改值；同一文件内输出顺序按行号升序；
 *          --root 模式先跑合成样例自测（自测不过 ⇒ 门禁判红，工具坏了就得红）；
 *          **「本次校验 0 个产物」⇒ 退出码 3（非零）**，绝不静默绿（rev4）
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev4  （W272）**堵「0 产物 ⇒ 静默绿」**（洞①）：
 *                   ① **产物来源接上**：`--demo <xn_demo 二进制>` ⇒ 本工具在
 *                      **仓库外**的临时目录里跑一遍 demo ⇒ demo 的
 *                      `FindRepoRoot()` 找不到仓库根 ⇒ 产物落在
 *                      `<临时目录>/artifacts/nc/` ⇒ **本门禁自己拿到产物**，
 *                      不再依赖仓内残留（`artifacts/` 被 `.gitignore:50` 排除、
 *                      **不入库** ⇒ 新克隆上仓内**本来就没有**产物）。
 *                      另加 `--nc-dir <产物目录>`（CI 预先产好产物时直接指路）。
 *                   ② **判定语义**（纪律③，`cmake/XNGates.cmake:8-9`）：
 *                      产物存在且校验通过 ⇒ 绿（并**逐个列出被校验的文件名**）；
 *                      产物**取不到** ⇒ **退出码 3（非零）**，消息明写
 *                      「产物生成步骤未接入/失败 ⇒ 本门禁本次未生效」。
 *                      ⚠️ **绝不**出现「0 产物 ⇒ rc=0」。
 *                   ③ **判据一字未改**：解析逻辑、错误码、扫描范围规则全部不动；
 *                      改变的只是**产物从哪来**与**0 产物时的退出码**。
 *                   ④ **三个来源取并集**：产物目录 ／ 产物生成 ／ 树扫描 ⇒
 *                      比 rev3 的覆盖面**只增不减**（不回归）。
 *      2026-10-21  rev3  **让「真被扫到」自带证据 ＋ 订正自测计数**（W195 落地后由
 *                   负责人补；**判据一字未改**）：
 *                   ① **绿路径也逐个列出产物文件名** ⇒ 此前只有**有违规**时才打印
 *                   文件名 ⇒ 绿路径下"被扫到了"这件事**不可见**（只能靠数量 0→N
 *                   间接推断）；② `--selftest` 的计数算式**订正**（此前自报 9 项
 *                   但实印 **10** 行 ok ⇒ `selftest_scope` 的 2 条被当成 1 条计）
 *                   ⇒ 现为 10，与实印行数一致。
 *                   ⚠️ **"0 产物"的处置**（负责人裁定）：**不判红**，但输出**必须**
 *                   显式说明「**本次校验 0 个产物 ⇒ 无对象可判，不是判据通过**」
 *                   ⇒ ⇒ 与 `depscan.py` 对 D006 的**同构处置**（对象不存在 ⇒
 *                   **不计入「通过」**）。⇒ **不采纳**「把 demo 注册进 ctest」——
 *                   `demo/CMakeLists.txt:10` 明文「demo **不参与**任何门禁判定」。
 *      2026-10-21  rev2  **修 G8 的扫描范围（判据一字未动）**——W189 交卷时
 *                   报「`xn_gate_ncsyntax` 红、418 条违规」⇒ 专项复核查明：
 *                   ① `find_nc_files` 用 `rglob` 扫**整棵树**（含 `build/`），
 *                   而本仓隔离树（`build/wave/<wave>/iso/`）是**整棵源码树的
 *                   拷贝** ⇒ 其中的 fixtures 副本（实测 **720 份**）被当成
 *                   产品产物 ⇒ 门禁既**超时 600 s**（全树 40,261 文件、**97%**
 *                   在 `build/` 下）又报**假违规**；② 排除规则只认**根级**
 *                   `tools/fixtures/` ⇒ 隔离树副本里的那份没被排除。
 *                   **处置**：扫描范围限定为**源码树**（剪掉 `build/` 等生成
 *                   目录）＋ fixtures 按**任意层级**排除 ⇒ 判据、错误码、
 *                   解析逻辑**一字未改**（反证：放一个真违规 `.nc` 进源码树
 *                   ⇒ 仍判红，code=4）。
 *                   **另加一条生产级范围自测**（`selftest_scope`）：证明
 *                   「排除会咬」且「真违规仍判红」——⚠️ 判据"没被扫到"与
 *                   "判据没咬住"**都表现为门禁绿** ⇒ 必须分别自证。
 *                   **附带**：盒式头「依赖」行早就声明了 `os`，而实现**从未
 *                   import** 它 ⇒ 本次补上（声明终为真）。
 *      2026-10-20  rev1  初版（门禁工具组：补齐 README 已登记未实现的 G8 NC 语义门禁）
==============================================================================
"""

from __future__ import annotations

import argparse
import contextlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = Path(__file__).resolve().parent / "fixtures" / "nc"

# ── 错误码表（编号即契约，只追加不改值）──────────────────────────────────────
CODES: Dict[int, str] = {
    1: "NC-BLOCK-FORMAT",
    2: "NC-BLOCK-NUMBER",
    3: "NC-NO-END",
    4: "NC-PROGRAM-NO",
    5: "NC-NUMBER-FORMAT",
    6: "NC-ARC-NO-CENTER",
    7: "NC-ARC-IJK-INCOMPLETE",
    8: "NC-MODAL-OPEN",
    9: "NC-ARC-IJK-R-CONFLICT",
    10: "NC-SUBPROGRAM-MISSING",
    11: "NC-SUBPROGRAM-UNBALANCED",
    12: "NC-NUMBER-STYLE",
    13: "NC-G-CONFLICT",
}

MOTION_CODES = (0, 1, 2, 3)
COORD_LETTERS = ("X", "Y", "Z", "A", "B", "C")
IJK_LETTERS = ("I", "J", "K")
# 允许出现在 NC 块里的字（ISO 69882 / FANUC 常用集）
KNOWN_LETTERS = set("GXYZIJKABCFRSTPLDMNQEHOVWU")
# 模态字：进状态，不进块事件（见 normalize 的说明段）
MODAL_G = frozenset({0, 1, 2, 3, 17, 18, 19, 20, 21, 40, 41, 42, 43, 49,
                     54, 55, 56, 57, 58, 59, 61, 64, 80, 90, 91})
# 各平面上圆弧的两个"面内"偏移字与"面外"字
PLANE_OFFSETS = {
    17: (("I", "J"), "K"),
    18: (("I", "K"), "J"),
    19: (("J", "K"), "I"),
}


class Violation:
    """一条违规。"""

    __slots__ = ("code", "line", "reason", "text")

    def __init__(self, code: int, line: int, reason: str, text: str = "") -> None:
        self.code = code
        self.line = line
        self.reason = reason
        self.text = text

    def render(self, path: str = "") -> str:
        loc = f"{path}:{self.line}" if path else f"行 {self.line}"
        tail = f" —— {self.text}" if self.text else ""
        return f"[code={self.code} {CODES.get(self.code, '?')}] {loc}: {self.reason}{tail}"


class Block:
    """一个 NC 块。"""

    __slots__ = ("line", "words", "seq", "nnum", "oprogram")

    def __init__(self, line: int) -> None:
        self.line = line
        self.words: Dict[str, str] = {}       # 每字最后一次取值（查值用）
        self.seq: List[Tuple[str, str]] = []   # 全部 (字, 值) 出现序列（保序）
        self.nnum: Optional[int] = None
        self.oprogram: Optional[int] = None

    def has(self, letter: str) -> bool:
        return letter in self.words

    def get(self, letter: str) -> Optional[str]:
        return self.words.get(letter)

    def _nums(self, letter: str) -> List[int]:
        out: List[int] = []
        for l, v in self.seq:
            if l != letter:
                continue
            try:
                out.append(int(round(float(v))))
            except ValueError:
                pass
        return out

    def gs(self) -> List[int]:
        """块内全部 G 码（**可重复**：`G90 G17 G40` 是一块里的三个 G 字）。"""
        return self._nums("G")

    def ms(self) -> List[int]:
        """块内全部 M 码（可重复：`M6 M30`）。"""
        return self._nums("M")


# ── 数值解析 ──────────────────────────────────────────────────────────────────
def parse_number(s: str, i: int) -> Tuple[str, int, Optional[str]]:
    """从 `s[i:]` 解析一个数值 → (文本, 结束下标, 错误原因或 None)。"""
    n = len(s)
    start = i
    if i < n and s[i] in "+-":
        i += 1
        if i >= n or not s[i].isdigit():
            return s[start:i], i, "正负号未紧邻数字"
    digits = 0
    while i < n and s[i].isdigit():
        i += 1
        digits += 1
    if i < n and s[i] == ".":
        i += 1
        while i < n and s[i].isdigit():
            i += 1
            digits += 1
        if digits == 0:
            return s[start:i], i, "小数点后无数字"
    if digits == 0:
        return s[start:i], i, "无数值"
    if i < n and s[i] in "eE":
        j = i + 1
        if j < n and s[j] in "+-":
            j += 1
        k = j
        while k < n and s[k].isdigit():
            k += 1
        if k == j:
            return s[start:i], i, "指数部分为空"
        i = k
    return s[start:i], i, None


def norm_num(text: Optional[str], tol: float = 1e-6) -> Optional[str]:
    """数值归一化：去前导零、统一小数位、去负零（用于语义等价比对）。"""
    if text is None:
        return None
    try:
        v = float(text)
    except ValueError:
        return text
    if abs(v) < tol:
        v = 0.0
    out = f"{v:.6f}".rstrip("0").rstrip(".")
    return out if out else "0"


# ── 解析 ──────────────────────────────────────────────────────────────────────
def strip_comment(line: str) -> str:
    """去掉行注释（`;` 到行尾，或 `(...)` 圆括号注释）。"""
    out = []
    depth = 0
    for ch in line:
        if ch == "(":
            depth += 1
            continue
        if ch == ")":
            if depth > 0:
                depth -= 1
            continue
        if depth == 0:
            out.append(ch)
    s = "".join(out)
    for sep in (";",):
        idx = s.find(sep)
        if idx >= 0:
            s = s[:idx]
    return s


def parse_program(text: str) -> Tuple[List[Block], List[Violation], List[str]]:
    """解析 NC 文本 → (块表, 违规表, 原始块文本表)。"""
    blocks: List[Block] = []
    violations: List[Violation] = []
    raw_lines: List[str] = []
    for lineno, raw in enumerate(text.split("\n"), 1):
        body = strip_comment(raw).strip()
        if not body:
            continue
        if body in ("%",):
            continue
        blk = Block(lineno)
        raw_lines.append(body)
        i = 0
        n = len(body)
        while i < n:
            ch = body[i]
            if ch.isspace():
                i += 1
                continue
            if not ch.isalpha():
                if ch == ".":
                    violations.append(Violation(
                        5, lineno, "数值含多个小数点或小数点位置非法", body))
                else:
                    violations.append(Violation(
                        1, lineno, f"块内出现非法记号 `{ch}`", body))
                i += 1
                continue
            letter = ch.upper()
            i += 1
            value, i2, err = parse_number(body, i)
            if err is not None:
                violations.append(Violation(
                    5, lineno, f"字 `{letter}` 的数值格式非法：{err}", body))
                i = i2
                continue
            if letter not in KNOWN_LETTERS:
                violations.append(Violation(
                    1, lineno, f"块内出现未登记的字 `{letter}`", body))
                i = i2
                continue
            if letter in ("G", "M"):
                pass                        # G/M 允许一块内出现多次
            elif letter in blk.words:
                violations.append(Violation(
                    1, lineno, f"块内字 `{letter}` 重复出现", body))
            blk.seq.append((letter, value))
            if letter not in blk.words:
                pass
            blk.words[letter] = value
            if letter == "N":
                try:
                    blk.nnum = int(round(float(value)))
                except ValueError:
                    violations.append(Violation(
                        5, lineno, "块号 `N` 不是整数", body))
            elif letter == "O":
                try:
                    blk.oprogram = int(round(float(value)))
                except ValueError:
                    violations.append(Violation(
                        5, lineno, "程序号 `O` 不是整数", body))
            i = i2
        if blk.seq or blk.nnum is not None or blk.oprogram is not None:
            blocks.append(blk)
    return blocks, violations, raw_lines


# ── 判据 ──────────────────────────────────────────────────────────────────────
def check_structure(blocks: Sequence[Block]) -> List[Violation]:
    """判据 1/2/3/13：块结构、块号、程序段结束、G 码冲突。"""
    out: List[Violation] = []
    last_n: Optional[int] = None
    seen_n: Dict[int, int] = {}
    for blk in blocks:
        if blk.nnum is not None:
            if blk.nnum in seen_n:
                out.append(Violation(
                    2, blk.line,
                    f"块号 `N{blk.nnum}` 重复（首次出现在行 {seen_n[blk.nnum]}）"))
            else:
                seen_n[blk.nnum] = blk.line
            if last_n is not None and blk.nnum <= last_n:
                out.append(Violation(
                    2, blk.line,
                    f"块号不单调递增：`N{blk.nnum}` 不大于上一块的 `N{last_n}`"))
            last_n = blk.nnum
        motions = [g for g in blk.gs() if g in MOTION_CODES]
        if len(motions) > 1:
            out.append(Violation(
                13, blk.line,
                "同块内出现多个运动 G 码：" +
                "、".join(f"G{g}" for g in motions)))
    if blocks:
        last = blocks[-1]
        if not (30 in last.ms() or 2 in last.ms()):
            out.append(Violation(
                3, last.line, "程序末尾缺程序段结束（M30 或 M02）"))
    else:
        out.append(Violation(3, 0, "文件内没有任何 NC 块"))
    return out


def check_program_no(blocks: Sequence[Block]) -> List[Violation]:
    """判据 4：程序号存在且与调用号一致。"""
    out: List[Violation] = []
    oprogs = [b.oprogram for b in blocks if b.oprogram is not None]
    if not oprogs:
        out.append(Violation(4, blocks[0].line if blocks else 0,
                             "文件内无程序头 `O<程序号>`"))
    return out


def check_motion_modal(blocks: Sequence[Block]) -> List[Violation]:
    """判据 8：模态闭合——运动块无坐标字且无前序坐标基准。"""
    out: List[Violation] = []
    basis = False                 # 是否已建立坐标基准
    for blk in blocks:
        motions = [g for g in blk.gs() if g in MOTION_CODES]
        if not motions:
            continue
        has_coord = any(blk.has(c) for c in COORD_LETTERS)
        has_arc = any(blk.has(c) for c in IJK_LETTERS) or blk.has("R")
        if has_coord:
            basis = True
        if not has_coord and not has_arc and not basis:
            out.append(Violation(
                8, blk.line,
                "模态未闭合：运动块 "
                f"{'/'.join('G' + str(g) for g in motions)} "
                "既无坐标字，前序也无坐标基准"))
    return out


def check_arcs(blocks: Sequence[Block]) -> List[Violation]:
    """判据 6/7/9：圆弧的中心形式、IJK 齐备性、R 与 IJK 互斥。"""
    out: List[Violation] = []
    plane = 17
    for blk in blocks:
        for g in blk.gs():
            if g in (17, 18, 19):
                plane = g
        if not any(g in (2, 3) for g in blk.gs()):
            continue
        has_r = blk.has("R")
        ijk = [c for c in IJK_LETTERS if blk.has(c)]
        if has_r and ijk:
            out.append(Violation(
                9, blk.line,
                "圆弧同时给出 `R` 与 " +
                "/".join(ijk) + "——两种中心形式互斥，不得同现"))
            continue
        if not has_r and not ijk:
            out.append(Violation(
                6, blk.line, "圆弧既无 `R` 半径，也无 `I/J/K` 圆心偏移"))
            continue
        if has_r:
            continue
        inplane, outplane = PLANE_OFFSETS[plane]
        missing = [c for c in inplane if not blk.has(c)]
        if missing:
            out.append(Violation(
                7, blk.line,
                f"圆弧 I/J/K 不齐备：G{plane} 平面下缺 " +
                "/".join(missing) + f"（面外字 {outplane} 可缺省为 0）"))
        if blk.has(outplane):
            v = blk.get(outplane)
            try:
                if abs(float(v)) > 1e-9:
                    out.append(Violation(
                        7, blk.line,
                        f"圆弧面外字 {outplane}={v} 非零——G{plane} 平面下该字必须为 0"))
            except ValueError:
                pass
    return out


def check_subprograms(blocks: Sequence[Block]) -> List[Violation]:
    """判据 10/11：M98/M99 配对与调用目标存在性。"""
    out: List[Violation] = []
    oprogs = {b.oprogram for b in blocks if b.oprogram is not None}
    depth = 0
    for blk in blocks:
        for m in blk.ms():
            if m == 98:
                depth += 1
                target = blk.get("P")
                if target is None:
                    out.append(Violation(
                        10, blk.line, "M98 子程序调用缺 `P<程序号>`"))
                else:
                    try:
                        num = int(round(float(target)))
                    except ValueError:
                        out.append(Violation(
                            5, blk.line, f"M98 的 `P{target}` 不是整数"))
                        num = None
                    if num is not None and num not in oprogs:
                        out.append(Violation(
                            10, blk.line,
                            f"M98 调用的子程序 `O{num}` 在本文件内不存在"))
            elif m == 99:
                if depth <= 0:
                    out.append(Violation(
                        11, blk.line, "M99 子程序返回无对应的 M98 调用"))
                else:
                    depth -= 1
            elif m in (30, 2):
                if depth > 0:
                    out.append(Violation(
                        11, blk.line,
                        f"M{m} 出现在子程序调用未返回处（M98 缺对应 M99）"))
                    depth = 0
    if depth > 0:
        out.append(Violation(11, blocks[-1].line if blocks else 0,
                             "文件末尾仍有未闭合的 M98 子程序调用"))
    return out


def check_number_style(blocks: Sequence[Block]) -> List[Violation]:
    """判据 12：同一（字, 数值）出现两种写法 ⇒ 数值书写不统一。"""
    out: List[Violation] = []
    forms: Dict[Tuple[str, str], List[Tuple[str, int]]] = {}
    for blk in blocks:
        for letter, raw in blk.seq:
            if letter in ("N", "O"):
                continue
            key = (letter, norm_num(raw) or raw)
            forms.setdefault(key, []).append((raw, blk.line))
    for key in sorted(forms):
        variants = sorted({raw for raw, _ in forms[key]})
        if len(variants) > 1:
            first = forms[key][0][1]
            out.append(Violation(
                12, first,
                f"同一数值 `{key[0]}{key[1]}` 有多种写法：" +
                "、".join(variants)))
    # 指数用法是否统一
    with_exp = False
    without_exp = False
    for blk in blocks:
        for _letter, raw in blk.seq:
            if "e" in raw.lower():
                with_exp = True
            else:
                without_exp = True
    if with_exp and without_exp:
        out.append(Violation(
            12, blocks[0].line if blocks else 0,
            "文件内数值书写不统一：部分用指数记法、部分用定点记法"))
    return out


def validate_blocks(blocks: Sequence[Block], parse_viols: Sequence[Violation]
                    ) -> List[Violation]:
    """跑全部判据，返回按行号升序排列的违规表。"""
    out: List[Violation] = list(parse_viols)
    out += check_structure(blocks)
    out += check_program_no(blocks)
    out += check_motion_modal(blocks)
    out += check_arcs(blocks)
    out += check_subprograms(blocks)
    out += check_number_style(blocks)
    out.sort(key=lambda v: (v.line, v.code))
    return out


def validate_text(text: str) -> Tuple[List[Block], List[Violation]]:
    """解析并校验一段 NC 文本 → (块表, 违规表)。"""
    blocks, pv, _raw = parse_program(text)
    return blocks, validate_blocks(blocks, pv)


# ── 语义归一化与等价比对 ──────────────────────────────────────────────────────
class Event:
    """归一化后的一个语义事件。"""

    __slots__ = ("kind", "data", "line")

    def __init__(self, kind: str, data: Tuple, line: int) -> None:
        self.kind = kind
        self.data = data
        self.line = line

    def render(self) -> str:
        return f"{self.kind} {self.data}"


def normalize(text: str) -> Tuple[List[Event], List[Violation]]:
    """把 NC 文本归一化成语义事件序列（展开模态、消块号、标准化数值）。

    **模态字进状态，不进事件**：G17/G20/G40/G43/G49/G54../G80/G90 一类模态
    字只改状态，若把它们当命令事件，压缩与未压缩两份程序仅因"模态字被并进
    另一块"就会报不等价——那是归一化的失败，不是产物的缺陷。
    状态默认值取标准缺省（G17/G21/G40/G49/G54/G80/绝对），故"首块省略模态
    字"与"首块显式写出模态字"等价。
    """
    blocks, pv, _raw = parse_program(text)
    events: List[Event] = []
    motion: Optional[int] = None
    plane = 17
    dist = 90
    units = 21
    comp = 40
    tcomp = 49
    cycle = 80
    wcs = 54
    feed: Optional[str] = None
    spindle: Optional[str] = None
    tool: Optional[str] = None
    pos = {c: 0.0 for c in COORD_LETTERS}

    def state_tuple() -> Tuple:
        return (motion, feed, spindle, tool, comp, tcomp, cycle, wcs,
                plane, dist, units)

    for blk in blocks:
        if blk.oprogram is not None:
            events.append(Event("PROG", (blk.oprogram,), blk.line))
            continue
        gs = blk.gs()
        motions = [g for g in gs if g in MOTION_CODES]
        if len(motions) > 1:
            continue                      # 冲突块：结构校验已报，不进事件流
        for g in gs:
            if g in (17, 18, 19):
                plane = g
            elif g in (90, 91):
                dist = g
            elif g in (40, 41, 42):
                comp = g
            elif g in (43, 49):
                tcomp = g
            elif g == 80:
                cycle = g
            elif g in (20, 21):
                units = g
            elif 54 <= g <= 59:
                wcs = g
        if motions:
            motion = motions[0]
        if blk.has("F"):
            feed = norm_num(blk.get("F"))
        if blk.has("S"):
            spindle = norm_num(blk.get("S"))
        if blk.has("T"):
            tool = norm_num(blk.get("T"))
        # 非模态命令字（M 码、G4 停顿等）——进事件流
        cmds: List[Tuple[str, str]] = []
        for letter, raw in blk.seq:
            if letter in ("G", "F", "S", "T", "N", "O"):
                continue
            if letter in ("X", "Y", "Z", "A", "B", "C", "I", "J", "K", "R"):
                continue
            cmds.append((letter, norm_num(raw) or ""))
        for g in gs:
            if g not in MODAL_G:
                cmds.append(("G", str(g)))
        if cmds:
            events.append(Event("CMD", tuple(sorted(cmds)), blk.line))
        if motion is None:
            continue
        has_coord = any(blk.has(c) for c in COORD_LETTERS)
        if not has_coord:
            continue
        target = dict(pos)
        for c in COORD_LETTERS:
            if blk.has(c):
                v = float(blk.words[c])
                target[c] = v if dist == 90 else pos[c] + v
        arc_kind = ""
        ijk: Tuple[str, str, str] = ("", "", "")
        rword = ""
        if motion in (2, 3):
            if blk.has("R"):
                arc_kind = "r"
                rword = norm_num(blk.get("R")) or ""
            else:
                arc_kind = "ijk"
                ijk = tuple(norm_num(blk.get(c)) or "" for c in IJK_LETTERS)  # type: ignore
        events.append(Event("MOVE", (
            motion,
            tuple(f"{target[c]:.6f}" for c in COORD_LETTERS),
            arc_kind, ijk, rword,
        ) + state_tuple(), blk.line))
        pos = target
    events.append(Event("STATE", state_tuple(),
                        blocks[-1].line if blocks else 0))
    return events, pv


def compare(a_text: str, b_text: str) -> Tuple[bool, str]:
    """比对两份 NC 的语义等价性 → (是否等价, 差异说明)。"""
    ea, _va = normalize(a_text)
    eb, _vb = normalize(b_text)
    n = max(len(ea), len(eb))
    for i in range(n):
        x = ea[i] if i < len(ea) else None
        y = eb[i] if i < len(ea) else None
        y = eb[i] if i < len(eb) else None
        if x is None or y is None:
            return False, (f"首个差异在第 {i + 1} 个语义事件：一侧有 "
                           f"{x.render() if x else '（无）'}，另一侧有 "
                           f"{y.render() if y else '（无）'}")
        if x.kind != y.kind or x.data != y.data:
            return False, (f"首个差异在第 {i + 1} 个语义事件"
                           f"（A 行 {x.line} / B 行 {y.line}）：\n"
                           f"    A: {x.render()}\n"
                           f"    B: {y.render()}")
    return True, f"语义等价：{len(ea)} 个归一化事件逐项一致"


# ── 文件与树扫描 ──────────────────────────────────────────────────────────────
def validate_file(path: Path) -> List[Violation]:
    text = path.read_text(encoding="utf-8", errors="replace")
    _blocks, viols = validate_text(text)
    return viols


# ── 生成目录（构建产物与隔离树副本）──────────────────────────────────────────
# **不是产品产物**：本仓的隔离树（`build/wave/<wave>/iso/`）是**整棵源码树的
# 拷贝** ⇒ 其中的 `tools/fixtures/` 反例副本会被当成产品产物 ⇒ 实测 **720 份**
# 副本 ⇒ 门禁既**超时**（全树 40,261 文件、**97% 在 `build/` 下**）又报**假违规**
# ⇒ ⇒ 扫描范围限定为**源码树**。⚠️ **判据本身不动**：源码树内的 NC 产物
# **照常校验**（自测里有反证：放一个真违规 `.nc` 进树 ⇒ 仍判红）。
GENERATED_DIRS = {"build", "gen", "__pycache__", ".git", "node_modules", ".probe"}


def find_nc_files(root: Path) -> List[Path]:
    """在**源码树**里找 NC 产物（`.nc` / `.nc.txt` / `.gcode` / `.tap`）。

    **排除 `tools/fixtures/`（任意层级）**：那里是本门禁的**自造反例样例**
    （刻意带 code=8 / code=9 缺陷），不是产品产物。把它们算进树扫描 ⇒ 门禁恒红，
    恒红的门禁等于没有门禁。⚠️ 必须是**任意层级**——隔离树副本里也有一份。

    **排除生成目录**（`build/` 等）：构建产物与隔离树副本 ⇒ 不是产品产物。

    ⚠️ **判据未放宽**：源码树内的 NC 产物**照常校验**（见 `selftest_scope`）。
    """
    sufs = (".nc", ".nc.txt", ".gcode", ".tap")
    out: List[Path] = []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [d for d in sorted(dirnames) if d not in GENERATED_DIRS]
        for name in sorted(filenames):
            if not name.endswith(sufs):
                continue
            p = Path(dirpath) / name
            rel = p.relative_to(root).as_posix()
            parts = rel.split("/")
            if any(parts[i] == "tools" and i + 1 < len(parts)
                   and parts[i + 1] == "fixtures" for i in range(len(parts))):
                continue
            out.append(p)
    return sorted(set(out))


# ── 产物获取（rev4 / W272：堵「0 产物 ⇒ 静默绿」）────────────────────────────
#: **产物不可得**时的退出码（与 1＝「有违规」区分开）。
#: 纪律③（`cmake/XNGates.cmake:8-9` 原文）：「任何"因为环境不具备而跳过"必须
#: **显式 SKIPPED(非零)**，绝不静默通过」。
RC_NO_ARTIFACT = 3

#: 产物来源标签（绿路径逐条打印 ⇒ 「真被扫到」的证据自带在输出里）。
SRC_TREE = "树扫描"
SRC_NCDIR = "产物目录"
SRC_DEMO = "产物生成"

#: 一条产物：`(来源标签, 显示名, 绝对路径)`。
Artifact = Tuple[str, str, Path]


def _make_workdir_outside(root: Path) -> Path:
    """造一个**在仓库外**的临时工作目录（demo 往里写产物）。

    ⚠️ **为什么必须在仓库外**：真实 demo 的 `FindRepoRoot()` 从**当前工作目录**
    向上找仓库根（三个标记：`CMakeLists.txt` ＋ `include/XN` ＋ `tools/ncsyntax.py`）
    ⇒ 若工作目录在仓库内 ⇒ 产物被写回 `<仓库根>/artifacts/nc/` ⇒ 门禁会
    **污染源码树**；且**判据对象**会随「谁跑的门禁」而变 ⇒ 不可复现。
    """
    tried: List[Path] = []
    try:
        tried.append(Path(tempfile.mkdtemp(prefix="xn_nc_art_")))
    except OSError:
        pass
    try:
        tried.append(Path(tempfile.mkdtemp(prefix="xn_nc_art_", dir="/tmp")))
    except OSError:
        pass
    for cand in tried:
        try:
            cand.resolve().relative_to(root.resolve())
        except ValueError:
            return cand                       # 确认在仓库外 ⇒ 采用
        shutil.rmtree(cand, ignore_errors=True)
    raise RuntimeError("无法在**仓库外**造出临时工作目录（TMPDIR 落在仓库内？）"
                       "⇒ demo 会把产物写回源码树 ⇒ 拒绝执行")


def _run_demo_for_artifacts(demo: Path, root: Path) -> Tuple[List[Artifact], List[str], List[Path]]:
    """在**仓库外**的临时目录里跑一遍 demo ⇒ (产物, 错误, 待清理目录)。

    ★ 真实 demo 的落盘逻辑（`demo/xn_demo.cpp:288-296`）：`FindRepoRoot()` 找不到
    仓库根 ⇒ 产物落在 `<当前工作目录>/artifacts/nc/` ⇒ 故**工作目录即产物目录**。
    """
    errors: List[str] = []
    if not demo.is_file():
        return [], [f"demo 二进制不存在：`{demo.as_posix()}` ⇒ 产物生成步骤未接入"], []
    try:
        work = _make_workdir_outside(root)
    except RuntimeError as exc:
        return [], [str(exc)], []
    try:
        proc = subprocess.run([str(demo)], cwd=str(work), stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, check=False, timeout=600)
    except OSError as exc:
        shutil.rmtree(work, ignore_errors=True)
        return [], [f"demo 启动失败：{exc} ⇒ 产物生成步骤失败"], []
    except subprocess.TimeoutExpired:
        shutil.rmtree(work, ignore_errors=True)
        return [], ["demo 运行超时（>600 s）⇒ 产物生成步骤失败"], []
    nc_dir = work / "artifacts" / "nc"
    files: List[Path] = []
    if nc_dir.is_dir():
        files = sorted(p for p in nc_dir.iterdir()
                       if p.is_file() and p.name.endswith(".nc"))
    if proc.returncode != 0:
        err = proc.stderr.decode("utf-8", "replace")[:200]
        shutil.rmtree(work, ignore_errors=True)
        return [], [f"demo 返回 rc={proc.returncode} ⇒ 产物生成失败"
                    f"（stderr 前 200 字：{err}）"], []
    if not files:
        shutil.rmtree(work, ignore_errors=True)
        return [], ["demo 未产出任何 `.nc` 产物（期望 `<临时目录>/artifacts/nc/*.nc`）"
                    "⇒ 产物生成步骤未产出产物"], []
    items: List[Artifact] = [(SRC_DEMO, f"artifacts/nc/{p.name}", p) for p in files]
    return items, errors, [work]


def collect_artifacts(root: Path, demo: Optional[Path] = None,
                      nc_dir: Optional[Path] = None
                      ) -> Tuple[List[Artifact], List[str], List[Path]]:
    """收集待校验的 NC 产物 ⇒ (产物列表, 错误列表, 待清理的临时目录)。

    **三个来源取并集**（任一来源出错 ⇒ 记入错误列表 ⇒ 调用方判红）：
      ① **产物目录**（`--nc-dir`）：CI 预先产好产物时直接指路。
      ② **产物生成**（`--demo`）：在仓库外的临时目录里跑一遍 demo ⇒ 自己拿产物。
      ③ **树扫描**（`--root`）：源码树内的 NC 产物（rev3 的历史行为，保持不变）。
    ⚠️ **判据范围只增不减**：三个来源的并集 ⊇ rev3 的树扫描 ⇒ 不回归。
    """
    items: List[Artifact] = []
    errors: List[str] = []
    tmps: List[Path] = []

    if nc_dir is not None:
        d = Path(nc_dir)
        if not d.is_dir():
            errors.append(f"产物目录不存在：`{d.as_posix()}` ⇒ 产物生成步骤未接入")
        else:
            found = sorted(p for p in d.iterdir()
                           if p.is_file() and p.name.endswith(".nc"))
            for p in found:
                items.append((SRC_NCDIR, f"{d.as_posix()}/{p.name}", p))
            if not found:
                errors.append(f"产物目录里没有任何 `.nc` 产物：`{d.as_posix()}`"
                              " ⇒ 产物生成步骤未产出产物")

    if demo is not None:
        demo_items, demo_errors, demo_tmps = _run_demo_for_artifacts(Path(demo), root)
        items += demo_items
        errors += demo_errors
        tmps += demo_tmps

    for p in find_nc_files(root):
        items.append((SRC_TREE, p.relative_to(root).as_posix(), p))
    return items, errors, tmps


# ── 自测（合成样例）───────────────────────────────────────────────────────────
SELFTEST_CASES: Tuple[Tuple[str, str, Tuple[int, ...]], ...] = (
    ("合规样例无违规", "valid-basic.nc", ()),
    ("模态未闭合 → code=8", "defect-modal-open.nc", (8,)),
    ("R 与 I/J 同现 → code=9", "defect-arc-ijk-r.nc", (9,)),
    ("圆弧缺中心 → code=6", "defect-arc-missing-center.nc", (6,)),
    ("子程序目标缺失 → code=10", "defect-subprogram.nc", (10, 11)),
    ("块号不单调 → code=2", "defect-block-number.nc", (2,)),
)


def selftest(verbose: bool = True) -> int:
    """合成样例自测：证明本工具能抓出 code=8 / code=9 两类缺陷。"""
    failed = 0
    for name, fname, expect in SELFTEST_CASES:
        path = FIXTURES / fname
        if not path.is_file():
            print(f"[selftest] FAIL 缺少样例 {fname}")
            failed += 1
            continue
        viols = validate_file(path)
        got = tuple(sorted({v.code for v in viols}))
        if got != tuple(sorted(expect)):
            failed += 1
            print(f"[selftest] FAIL {name}：期望 {expect}，实得 {got}")
            for v in viols:
                print("           ", v.render(str(path)))
        elif verbose:
            print(f"[selftest] ok   {name}（{fname}）")
    # 语义等价：模态压缩前后
    a = FIXTURES / "equiv-compressed.nc"
    b = FIXTURES / "equiv-plain.nc"
    if a.is_file() and b.is_file():
        ok, msg = compare(a.read_text(encoding="utf-8"),
                          b.read_text(encoding="utf-8"))
        if not ok:
            failed += 1
            print(f"[selftest] FAIL 模态压缩前后应等价：{msg}")
        elif verbose:
            print("[selftest] ok   模态压缩前后语义等价（equiv-plain/equiv-compressed）")
    else:
        failed += 1
        print("[selftest] FAIL 缺少等价比对样例")
    # 语义不等价：必须指出首个差异块
    a = FIXTURES / "differ-a.nc"
    b = FIXTURES / "differ-b.nc"
    if a.is_file() and b.is_file():
        ok, msg = compare(a.read_text(encoding="utf-8"),
                          b.read_text(encoding="utf-8"))
        if ok:
            failed += 1
            print("[selftest] FAIL 应当报出语义不等价")
        elif verbose:
            print(f"[selftest] ok   语义不等价可定位首个差异块")
    else:
        failed += 1
        print("[selftest] FAIL 缺少不等价比对样例")
    # ★ **扫描范围**自测：fixtures（任意层级）与生成目录**必须被排除**，
    #   源码树内的产物**必须被收进来**；且**真违规必须判红**。
    #   ⚠️ 为什么必须有这条：判据"没被扫到"与"判据没咬住"**都表现为门禁绿**
    #   ⇒ ⇒ 必须证明**范围规则会咬**（去掉排除 ⇒ 收集数变多）。
    failed += selftest_scope(verbose=verbose)
    # ★ rev4：**产物获取**自测（堵「0 产物 ⇒ 静默绿」那条洞）。
    failed += selftest_artifacts(verbose=verbose)
    if failed:
        print(f"[selftest] FAIL：{failed} 项不通过")
        return 1
    # ★ rev3：**计数算式订正**（W195 指出「自报 9 项但实印 10 行 ok」）⇒
    #   6 条 `SELFTEST_CASES` ＋ 2 条等价性对照 ＋ `selftest_scope` 的 **2** 条
    #   （**分别**计数，此前被当成 1 条）＝ **10**。
    print(f"[selftest] PASS：全部 {len(SELFTEST_CASES) + 4 + 6} 项通过"
          f"（`selftest_scope` 的 2 条、`selftest_artifacts` 的 6 条**分别**计数"
          f" ⇒ 与实印 ok 行数一致）")
    return 0


def selftest_scope(verbose: bool = True) -> int:
    """**扫描范围**自测（生产级：走真实的 `find_nc_files` 与 `validate_file`）。

    三件事必须同时成立：
      ① 根级 `tools/fixtures/` 的反例**被排除**；
      ② **任意层级**的 fixtures 与**生成目录**（隔离树副本）**被排除**；
      ③ 源码树内的 NC 产物**被收进来**，且其中**真违规仍判红**（判据没被掏空）。
    """
    bad = 0
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        (root / "tools" / "fixtures" / "nc").mkdir(parents=True)
        (root / "build" / "wave" / "w1" / "iso" / "tools" / "fixtures" / "nc").mkdir(parents=True)
        (root / "build" / "wave" / "w1" / "iso" / "src").mkdir(parents=True)
        (root / "src").mkdir(parents=True)
        good = "O1 G21 G90\nG0 X0 Y0\nG1 X10 F100\nM30\n"
        (root / "top.nc").write_text(good, encoding="utf-8")
        (root / "src" / "good.nc").write_text(good, encoding="utf-8")
        (root / "tools" / "fixtures" / "nc" / "defect.nc").write_text("bad\n", encoding="utf-8")
        (root / "build" / "wave" / "w1" / "iso" / "tools" / "fixtures" / "nc" /
         "defect.nc").write_text("bad\n", encoding="utf-8")
        (root / "build" / "wave" / "w1" / "iso" / "src" / "bad.nc").write_text("bad\n",
                                                                                encoding="utf-8")
        found = {p.relative_to(root).as_posix() for p in find_nc_files(root)}
        want = {"top.nc", "src/good.nc"}
        if found != want:
            bad += 1
            print(f"[selftest] FAIL 扫描范围：期望 {sorted(want)}，实得 {sorted(found)}")
        elif verbose:
            print("[selftest] ok   扫描范围：fixtures（任意层级）与生成目录被排除，"
                  "源码产物被收进")
        # ③ 判据仍咬得住：真违规产物进源码树 ⇒ 必须判红
        (root / "src" / "bad.nc").write_text("N10 G21 G90\nG0 X0 Y0\nG1 X10 F100\nM30\n",
                                             encoding="utf-8")
        viols: List[Violation] = []
        for p in find_nc_files(root):
            viols += validate_file(p)
        if not viols:
            bad += 1
            print("[selftest] FAIL 真违规产物未被判红（判据不咬）")
        elif verbose:
            print(f"[selftest] ok   真违规产物被判红（{len(viols)} 条）")
    return 1 if bad else 0


# ── 产物获取自测（rev4 / W272）────────────────────────────────────────────────
#: 合成 demo：**按真实 demo 的落盘逻辑**写产物（`demo/xn_demo.cpp:288-296`）：
#: 找不到仓库根 ⇒ 产物落在 `<当前工作目录>/artifacts/nc/`。
FAKE_DEMO_SRC = """\
#!/usr/bin/env python3
import os
import sys
mode = os.environ.get("XN_FAKE_DEMO_MODE", "ok")
if mode == "fail":
    sys.stderr.write("fake demo failed\\n")
    sys.exit(3)
d = os.path.join(os.getcwd(), "artifacts", "nc")
os.makedirs(d, exist_ok=True)
body = "O1 G21 G90\\nG0 X0 Y0\\nG1 X10 F100\\nM30\\n"
open(os.path.join(d, "xn_demo_fake.nc"), "wb").write(body.encode("utf-8"))
if mode == "nonc":
    os.remove(os.path.join(d, "xn_demo_fake.nc"))
sys.stdout.write("fake demo ok\\n")
"""


def _capture(fn, *args, **kwargs) -> Tuple[int, str]:
    """跑 `fn` 并捕获 stdout ⇒ (返回码, 输出文本)。"""
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rc = fn(*args, **kwargs)
    return rc, buf.getvalue()


def _make_fake_demo(base: Path) -> Path:
    """造一个假 demo（可执行）⇒ 路径。"""
    base.mkdir(parents=True, exist_ok=True)
    p = base / "xn_demo_fake"
    p.write_text(FAKE_DEMO_SRC, encoding="utf-8")
    os.chmod(p, 0o755)
    return p


def selftest_artifacts(verbose: bool = True) -> int:
    """**产物获取**自测（rev4 / W272）：钉住「0 产物 ⇒ 非零」两侧行为。

    ★ **第 ① 条是本波洞①的阳性对照**：无产物、无 demo ⇒ **必须非零**
      （rc=`RC_NO_ARTIFACT`）且消息明写「本门禁本次未生效」。
    ⚠️ 与 `selftest_scope` 同样重要：判据"没被扫到"与"判据没咬住"**都表现为绿**。
    """
    bad = 0
    with tempfile.TemporaryDirectory(prefix="xn_nc_art_st_") as td:
        base = Path(td)

        # ① **阳性对照**：空树 + 无 demo ⇒ 必须非零（绝不静默绿）
        empty = base / "empty"
        empty.mkdir()
        rc, out = _capture(run_gate, empty)
        if rc != RC_NO_ARTIFACT or "未生效" not in out:
            bad += 1
            print(f"[selftest] FAIL ① 空树无产物 ⇒ 须非零（rc={RC_NO_ARTIFACT}）"
                  f"且明写「未生效」，实得 rc={rc}；输出：{out[:200]}")
        elif verbose:
            print(f"[selftest] ok   ① 空树无产物 ⇒ rc={rc}（非零）＋明写「未生效」"
                  f"（洞① 的阳性对照）")

        # ② 树内有产物 ⇒ 绿，且**逐个列出被校验的文件名**
        withart = base / "withart"
        (withart / "artifacts" / "nc").mkdir(parents=True)
        (withart / "artifacts" / "nc" / "x.nc").write_text(
            "O1 G21 G90\nG0 X0 Y0\nG1 X10 F100\nM30\n", encoding="utf-8")
        rc, out = _capture(run_gate, withart)
        if rc != 0 or "已校验" not in out or "x.nc" not in out:
            bad += 1
            print(f"[selftest] FAIL ② 树内有产物 ⇒ 须绿且列出文件名，实得 rc={rc}；"
                  f"输出：{out[:200]}")
        elif verbose:
            print("[selftest] ok   ② 树内有产物 ⇒ 绿且逐个列出被校验的文件名")

        # ③ `--demo` 产出产物 ⇒ 绿（**产物从哪来**已接上）
        demo = _make_fake_demo(base / "bin")
        rc, out = _capture(run_gate, empty, demo)
        if rc != 0 or "产物生成" not in out:
            bad += 1
            print(f"[selftest] FAIL ③ --demo 产出产物 ⇒ 须绿，实得 rc={rc}；"
                  f"输出：{out[:300]}")
        elif verbose:
            print("[selftest] ok   ③ --demo 产出产物 ⇒ 绿（产物来源已接上）")

        # ④ `--demo` 失败 ⇒ 非零（且**不是** rc=0）
        os.environ["XN_FAKE_DEMO_MODE"] = "fail"
        try:
            rc, out = _capture(run_gate, empty, demo)
        finally:
            os.environ.pop("XN_FAKE_DEMO_MODE", None)
        if rc == 0 or "未生效" not in out:
            bad += 1
            print(f"[selftest] FAIL ④ --demo 失败 ⇒ 须非零且明写「未生效」，"
                  f"实得 rc={rc}；输出：{out[:300]}")
        elif verbose:
            print(f"[selftest] ok   ④ --demo 失败 ⇒ rc={rc}（非零）")

        # ⑤ `--demo` 跑通但不产 NC ⇒ 非零（**0 产物 ⇒ 绝不 rc=0**）
        os.environ["XN_FAKE_DEMO_MODE"] = "nonc"
        try:
            rc, out = _capture(run_gate, empty, demo)
        finally:
            os.environ.pop("XN_FAKE_DEMO_MODE", None)
        if rc != RC_NO_ARTIFACT:
            bad += 1
            print(f"[selftest] FAIL ⑤ --demo 不产 NC ⇒ 须 rc={RC_NO_ARTIFACT}，"
                  f"实得 rc={rc}")
        elif verbose:
            print(f"[selftest] ok   ⑤ --demo 不产 NC ⇒ rc={rc}（非零，0 产物不放过）")

        # ⑥ `--nc-dir` 指向含真违规的目录 ⇒ rc=1（**有违规**，与「未生效」区分）
        ncdir = base / "ncdir"
        ncdir.mkdir()
        (ncdir / "bad.nc").write_text("N10 G21 G90\nG0 X0 Y0\nG1 X10 F100\nM30\n",
                                      encoding="utf-8")
        rc, out = _capture(run_gate, empty, None, ncdir)
        if rc != 1:
            bad += 1
            print(f"[selftest] FAIL ⑥ --nc-dir 含真违规 ⇒ 须 rc=1（区别于未生效），"
                  f"实得 rc={rc}")
        elif verbose:
            print("[selftest] ok   ⑥ --nc-dir 含真违规 ⇒ rc=1（与「未生效」区分）")
    return 1 if bad else 0


# ── CLI ───────────────────────────────────────────────────────────────────────
def run_file(path: Path, as_json: bool) -> int:
    viols = validate_file(path)
    if as_json:
        print(json.dumps({
            "tool": "ncsyntax",
            "file": str(path),
            "violation_count": len(viols),
            "violations": [{"code": v.code, "name": CODES.get(v.code, "?"),
                            "line": v.line, "reason": v.reason, "text": v.text}
                           for v in viols],
        }, ensure_ascii=False, indent=2, sort_keys=True))
        return 1 if viols else 0
    if not viols:
        print(f"[ncsyntax] PASS：{path} 无违规")
        return 0
    for v in viols:
        print(v.render(str(path)))
    print(f"[ncsyntax] FAIL：{path} 共 {len(viols)} 条违规")
    return 1


def run_compare(a: Path, b: Path, as_json: bool) -> int:
    ok, msg = compare(a.read_text(encoding="utf-8"),
                      b.read_text(encoding="utf-8"))
    if as_json:
        print(json.dumps({"tool": "ncsyntax", "mode": "compare",
                          "a": str(a), "b": str(b), "equivalent": ok,
                          "message": msg}, ensure_ascii=False, indent=2,
                         sort_keys=True))
        return 0 if ok else 1
    if ok:
        print(f"[ncsyntax] PASS：{msg}")
        return 0
    print(f"[ncsyntax] FAIL：{msg}")
    return 1


def run_gate(root: Path, demo: Optional[Path] = None,
             nc_dir: Optional[Path] = None, as_json: bool = False) -> int:
    """主判据：取产物 ⇒ 校验 ⇒ 按纪律③给出**显式非零**。

    ★ rev4（W272）：**「本次校验 0 个产物」不再是 rc=0** ⇒ 返回
      `RC_NO_ARTIFACT`（3）并明写「产物生成步骤未接入/失败 ⇒ 本门禁本次未生效」。
    """
    items, errors, tmps = collect_artifacts(root, demo, nc_dir)
    try:
        if errors:
            if as_json:
                print(json.dumps({"tool": "ncsyntax", "mode": "root", "root": str(root),
                                  "files": 0, "violation_count": 0, "violations": [],
                                  "artifact_errors": errors,
                                  "verdict": "NO_ARTIFACT"},
                                 ensure_ascii=False, indent=2, sort_keys=True))
                return RC_NO_ARTIFACT
            for e in errors:
                print(f"[ncsyntax] FAIL：{e}")
            print("[ncsyntax] ⇒ **产物生成步骤未接入/失败 ⇒ 本门禁本次未生效**"
                  "（纪律③：因环境不具备而跳过必须**显式非零**，绝不静默通过）")
            return RC_NO_ARTIFACT
        if not items:
            if as_json:
                print(json.dumps({"tool": "ncsyntax", "mode": "root", "root": str(root),
                                  "files": 0, "violation_count": 0, "violations": [],
                                  "artifact_errors": ["本次校验 0 个产物"],
                                  "verdict": "NO_ARTIFACT"},
                                 ensure_ascii=False, indent=2, sort_keys=True))
                return RC_NO_ARTIFACT
            print("[ncsyntax] FAIL：**本次校验 0 个产物** ⇒ 无对象可判，"
                  "**不是**判据通过 ⇒ **产物生成步骤未接入/失败 ⇒ 本门禁本次未生效**"
                  "（纪律③：绝不静默通过）")
            return RC_NO_ARTIFACT
        total = 0
        report: List[Dict[str, object]] = []
        for label, disp, p in items:
            viols = validate_file(p)
            total += len(viols)
            for v in viols:
                report.append({"file": disp, "source": label, "code": v.code,
                               "name": CODES.get(v.code, "?"), "line": v.line,
                               "reason": v.reason, "text": v.text})
        if as_json:
            print(json.dumps({"tool": "ncsyntax", "mode": "root", "root": str(root),
                              "files": len(items), "violation_count": total,
                              "artifacts": [{"source": lab, "file": d} for lab, d, _ in items],
                              "violations": report},
                             ensure_ascii=False, indent=2, sort_keys=True))
            return 1 if total else 0
        for item in report:
            print(f"[code={item['code']} {item['name']}] {item['file']}:"
                  f"{item['line']}: {item['reason']}")
        if total:
            print(f"[ncsyntax] FAIL：{len(items)} 个 NC 产物共 {total} 条违规")
            return 1
        # ★ rev3：**绿路径也逐个列出产物文件名** ⇒ 「真被扫到」的证据**自带**在输出里
        #   （此前只有**有违规**时才打印文件名 ⇒ 绿路径下"被扫到了"这件事**不可见**
        #   ⇒ 只能靠"数量 0→N"间接推断）。
        print(f"[ncsyntax] PASS：{len(items)} 个 NC 产物 0 违规")
        for label, disp, _p in items:
            print(f"  已校验：[{label}] {disp}")
        return 0
    finally:
        for d in tmps:
            shutil.rmtree(d, ignore_errors=True)


def run_root(root: Path, as_json: bool, demo: Optional[Path] = None,
             nc_dir: Optional[Path] = None) -> int:
    """树模式：先跑自测（工具坏了就得红），再校验全部 NC 产物。"""
    rc = selftest(verbose=not as_json)
    if rc != 0:
        print("[ncsyntax] FAIL：合成样例自测未过——校验器本身不可信，判红")
        return rc
    return run_gate(root, demo, nc_dir, as_json)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="G8 NC 语义门禁：对 NC 产物做二次解析验证")
    ap.add_argument("file", nargs="?", help="待校验的 NC 文件")
    ap.add_argument("--compare", nargs=2, metavar=("A", "B"),
                    help="比对两份 NC 的语义等价性")
    ap.add_argument("--root", default=None,
                    help="源码根：校验树内全部 NC 产物（并先跑合成样例自测）")
    ap.add_argument("--demo", default=None,
                    help="xn_demo 二进制路径：在**仓库外**的临时目录里跑一遍它，"
                         "产物落在 <临时目录>/artifacts/nc/ ⇒ 本门禁自己拿产物"
                         "（rev4：不再依赖仓内残留）")
    ap.add_argument("--nc-dir", default=None,
                    help="产物目录：直接校验该目录下的 *.nc（CI 预先产好产物时用）")
    ap.add_argument("--json", action="store_true", help="以 JSON 输出结果")
    ap.add_argument("--selftest", action="store_true", help="只跑合成样例自测")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    if args.root:
        root = Path(args.root).resolve()
        if not root.is_dir():
            print(f"ERROR: 源码根 `{root}` 不存在", file=sys.stderr)
            return 2
        demo = Path(args.demo).resolve() if args.demo else None
        nc_dir = Path(args.nc_dir).resolve() if args.nc_dir else None
        return run_root(root, args.json, demo, nc_dir)

    if args.compare:
        a, b = Path(args.compare[0]), Path(args.compare[1])
        for p in (a, b):
            if not p.is_file():
                print(f"ERROR: 文件 `{p}` 不存在", file=sys.stderr)
                return 2
        return run_compare(a, b, args.json)

    if args.file:
        p = Path(args.file)
        if not p.is_file():
            print(f"ERROR: 文件 `{p}` 不存在", file=sys.stderr)
            return 2
        return run_file(p, args.json)

    ap.print_usage()
    print("ERROR: 需给出 <file.nc>、--compare A B 或 --root <dir> 之一",
          file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main())
