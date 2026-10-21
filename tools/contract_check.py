#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   contract_check.py
 *  模块:   tools（工程工具） / check（契约交叉自检）
 *  职责:   骨架期快速自检：include 守卫 / 悬挂引用 / include 白名单 / 文档引用
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是原型，不是门禁。** 它的四条判据（C1 守卫、C2 悬挂引用、
 *      C3 include 白名单、C4 文档引用）已被正式门禁分别接管：
 *
 *          C1 → plancheck.py 的 L014（include 守卫，含路径派生与跨头唯一）
 *          C2 → lint.py      的 L013（注释/正文引用未定义标识符）
 *          C3 → depscan.py   的 D001（路径前缀白名单）+ D002（层升序）
 *          C4 → （暂无正式门禁；文档-契约对齐仍靠评审 + 本脚本兜底）
 *
 *      保留它的理由只有一条：**在没有 CMake、没有编译器、Python 刚装上的
 *      那一刻，它是唯一能在三秒内给出"头契约自洽吗"答案的东西。**
 *
 *      ── rev3（W132，2026-10-21）：符号表从"只有公共头"扩为"若干来源的并集" ──
 *
 *      起因：rev2 的已知符号集合**只认公共头里的宏 / 函数 / `} XnFoo;` 别名**——
 *      **不认 typedef 名、不认枚举项、不认任何非公共源** ⇒ 24 项引用全部被
 *      误判成"未定义符号"（3 项 C2 + 21 项 C4）。逐条裁定见 23 篇 D-116 的
 *      五类成因法与本轮证据文件 build/wave/w132_*.txt。
 *
 *      ⚠️ **本轮的核心约束：扩展判据 ≠ 放宽判据。**
 *      扩展后的"已知符号"是**若干来源的并集**，每个来源给出**可追溯的证据**
 *      （文件:行）；而**真·未定义**（拼错的公共 API 名）**仍须判红**。
 *      为此本文件自带 `--selftest`：用合成夹具同时钉住两侧——
 *      "该解析的必须解析"与"**该判红的必须判红**"。
 *      ⇒ **门禁判据的扩展必须配一条"仍能抓到真问题"的护栏**，否则就是把门禁废掉。
 *
 *      ── rev3 的判据**收紧**之处（如实登记，非"放宽"）──
 *
 *      rev2 的 C4 有一条兜底：`tok not in corpus`——"该名字在公共头正文里出现过
 *      就算已知"。它是**子串**测试 ⇒ `XnFoo` 会被 `XnFooBar` 顶上 ⇒
 *      **真·未定义被吞掉**（`--selftest` 实测到了这一条）。rev3 **删掉**了它：
 *      判据只认**抽取出来的符号**。这条收紧让 rev2 隐藏的真问题浮了出来
 *      （见「变更」rev3 的实测数字）。
 *
 *      ⚠️ **已知盲区（rev3 未修，如实登记）**：
 *        ① 跨行**非 typedef** 枚举（`enum X { ... };`）的枚举项仍不抽 ⇒
 *           引用这类枚举项会假红（当前全树无此形态，故未触发）。
 *        ② 叙事性引用靠**行内标记词**识别 ⇒ 标记词与被引名相距 >120 字符时
 *           会漏判成"未定义"（假红）。
 *        ③ 字符串哨兵档只认 `src/` 与 `include/` 里的字面量 ⇒ 写在 `tools/`
 *           或 `tests/` 里的哨兵串不被识别。
 *        ④ **守卫源（guard）在当前形态下无法独立生效**：每个 `#ifndef` 守卫都配
 *           一个同名 `#define` ⇒ 守卫名必然也是宏 ⇒ 被 core 档先取到。
 *           实测（`--sources=guard` 与全源同判红数）证实：本树里守卫源**零贡献**。
 *           它作为显式来源保留（形态正确的树里它才是该名字的取证出处）。
 *
 *      ── rev4（W178，2026-10-21）：C4 的「整文件豁免」盲区已关 ──
 *
 *      起因：rev3 之前，C4 对**含「待新增契约」字样的文件整体豁免**
 *      （`check_docs` 里的 `if "待新增契约" in src: continue`）⇒ ⇒
 *      **最需要被检查的正本**（`txt/XN/11_后处理设计.md` 恰好含该字样）
 *      **完全不被检查** ⇒ ⇒ 符号名写错不会被任何门禁拦住
 *      （`lint` 的 L013 只扫 `include/` 与 `src/` ⇒ `txt/` 没有第二道网）。
 *
 *      rev4 的修法：**去掉整文件豁免**，改由**逐符号**的「待冻结登记」豁免承担：
 *      只有**该文档自己登记为未冻结**的那些符号（登记语境 = 标题行或
 *      某一行含「待…契约」）才被豁免，**文件其余部分照常检查**。
 *      ⇒ 判据**更强**（受检面从 9 个文件扩到全部 22 个），
 *        且**拼错的符号仍判红**（登记的是 `XnFoo`，写错成 `XnFooBar`
 *        是**另一个符号**）⇒ 判据的鉴别力**未被削弱**。
 *
 *      ⚠️ **残留盲区（如实登记）**：登记语境**内部**的符号名不再被检查
 *      （例如「## 9. 待新增契约」整节）—— 这比原先的「整文件」小两个数量级，
 *      但仍是盲区；本条登记为**已知盲区 ⑤**。
 *------------------------------------------------------------------------------
 *  依赖:   core/status（无；纯文本分析，零第三方依赖）
 *  导出:   无（命令行工具）
 *  不变量: 退出码 0 = 全通过；1 = 有失败项
 *  线程:   immutable（单进程、无状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-12  rev1  初版（项目负责人自建，用于在无编译器的宿主上自检）
 *      2026-10-13  rev2  补盒式头；登记与正式门禁的分工（C1–C4 去向）
 *      2026-10-21  rev3  W132：符号表扩为多来源并集（6 个扩展源）+ 归档报告
 *                         + --selftest 鉴别力护栏 + --baseline A/B 对照
 *                         + 删掉 rev2 的"公共头正文子串"兜底（判据收紧）
 *      2026-10-21  rev4  W178：C4 去掉「待新增契约」**整文件豁免**（门禁盲区）
 *                         ⇒ 改「待冻结登记」**逐符号**豁免 ＋ 新增 7 组鉴别力自测
 *============================================================================*/

"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# ── 来源档（符号表的分区）────────────────────────────────────────────────────
SOURCE_CORE = "core"          # 公共头：类型 / 函数 / 宏 / 枚举项
SOURCE_BUILD = "build"        # 构建期：CMake 编译定义 + option()/set() 变量
SOURCE_GUARD = "guard"        # include 守卫名
SOURCE_TEST = "test"          # tests/Framework 的宏
SOURCE_PRIVATE = "private"    # src/ 里的非公共（文件内 / 层内）符号
SOURCE_STRING = "string"      # 字符串字面量里的哨兵串
SOURCE_NARRATIVE = "narrative"  # 文档里的否定式 / 假想式 / 示例式 / 引用式提及
SOURCE_PENDING = "pending"    # 文档**自己登记**为「未冻结 / 待新增」的契约符号

EXTENDED_SOURCES = (SOURCE_BUILD, SOURCE_GUARD, SOURCE_TEST,
                    SOURCE_PRIVATE, SOURCE_STRING, SOURCE_NARRATIVE)

SOURCE_LABEL = {
    SOURCE_CORE: "公共头",
    SOURCE_BUILD: "构建期",
    SOURCE_GUARD: "守卫名",
    SOURCE_TEST: "测试宏",
    SOURCE_PRIVATE: "非公共源",
    SOURCE_STRING: "字符串值",
    SOURCE_NARRATIVE: "叙事性",
    SOURCE_PENDING: "待冻结登记",
}

# 冲突时的取证优先级：数值小者胜（core 最强，narrative 最弱）。
SOURCE_RANK = {name: i for i, name in
               enumerate((SOURCE_CORE,) + EXTENDED_SOURCES + (SOURCE_PENDING,))}

# ── 叙事性引用的行内标记词 ───────────────────────────────────────────────────
# ⚠️ **只收"明确不主张该符号存在"的词**，且**必须与被引名同行**。
# 判据的鉴别力护栏见 `--selftest`：肯定句里的错名**仍须判红**。
# 分档语义（对应 23 篇 D-116 的"五种成因"）：
#   命名示例 / 反例 / 假想符号 / 否定式引用 / 原文引用 / 历史名 / 笔误订正 / 台账判读。
NARRATIVE_MARKERS = (
    ("示例", "命名示例"), ("举例", "命名示例"), ("例如", "命名示例"),
    ("譬如", "命名示例"), ("反例", "反例"),
    ("假想", "假想符号"), ("设想", "假想符号"), ("日后", "假想符号"),
    ("将来", "假想符号"),
    ("不用", "否定式引用"), ("不应", "否定式引用"), ("不得", "否定式引用"),
    ("禁止", "否定式引用"), ("不要", "否定式引用"), ("切勿", "否定式引用"),
    ("避免", "否定式引用"), ("并非", "否定式引用"), ("无需", "否定式引用"),
    ("无须", "否定式引用"), ("不必", "否定式引用"),
    ("写着", "原文引用"), ("原文", "原文引用"),
    ("原名", "历史名"), ("曾名", "历史名"), ("旧名", "历史名"),
    ("曾用", "历史名"), ("曾想", "历史名"), ("曾叫", "历史名"),
    ("改名", "历史名"), ("已改名", "历史名"), ("更名", "历史名"),
    ("移除", "历史名"), ("已移除", "历史名"), ("删除", "历史名"),
    ("已删除", "历史名"), ("名实相反", "历史名"),
    ("已清偿", "历史名"), ("已裁定", "历史名"), ("从未有过定义", "历史名"),
    ("笔误", "笔误订正"), ("真名是", "笔误订正"), ("已订正", "笔误订正"),
    ("叙事性", "台账判读"),
)
NARRATIVE_WINDOW = 120          # 标记词与被引名的最大字符距离

# ── 族 / 前缀记法（必须**紧邻**被引名的右侧）────────────────────────────────
# `XnI`（"加 `XnI` 前缀"）、`XnModal`（"`XnModal` 族那条"）这类**不是符号**，
# 是**记法**。故要求标记**紧贴右侧**（GAP 个字符内）——放宽就会误吞真错名。
NARRATIVE_SUFFIXES = ("族", "前缀", "系列")
NARRATIVE_SUFFIX_GAP = 8

# ── 引用与抽取用的正则 ───────────────────────────────────────────────────────
REF_RE = re.compile(r"`(Xn[A-Za-z0-9_]+|XN_[A-Z0-9_]+)`")
RE_MACRO = re.compile(r"^[ \t]*#[ \t]*define[ \t]+([A-Za-z_]\w*)", re.M)
RE_TYPEDEF_SIMPLE = re.compile(
    r"^[ \t]*typedef\b[^;{}()]*?([A-Za-z_]\w*)[ \t]*;", re.M | re.S)
RE_TYPEDEF_FNPTR = re.compile(
    r"^[ \t]*typedef\b[^;()]*\(\s*\*\s*([A-Za-z_]\w*)\s*\)", re.M | re.S)
RE_FUNC_DECL = re.compile(
    r"^[ \t]*(?:extern[ \t]+\"C\"[ \t]*)?"
    r"(?:[A-Za-z_][\w \t\*]*?[ \t]+)?(Xn[A-Za-z0-9_]+)[ \t]*\(", re.M)
RE_FUNC_ANY = re.compile(r"\b(Xn[A-Za-z0-9_]+)[ \t]*\(")
RE_ENUM_OPEN = re.compile(r"\benum\b[^{;()]*\{")
RE_TAG_OPEN = re.compile(r"\b(?:struct|union|class)\b[^{;()]*\{")
RE_STRING_LIT = re.compile(r'"((?:[^"\\\n]|\\.)*)"')
RE_CMAKE_COMPILE_DEF = re.compile(
    r"^[ \t]*(?:target_compile_definitions|add_compile_definitions)[ \t]*\((.*?)\)",
    re.M | re.S)
RE_CMAKE_OPTION = re.compile(r"^[ \t]*option[ \t]*\([ \t]*([A-Za-z_][\w]*)", re.M)
RE_CMAKE_SET = re.compile(r"^[ \t]*set[ \t]*\([ \t]*([A-Za-z_][\w]*)", re.M)
RE_GUARD = re.compile(r"^[ \t]*#[ \t]*ifndef[ \t]+([A-Za-z_]\w*)", re.M)
# ATX 标题行（Markdown 章节边界）——「待冻结登记」语境判定要用。
RE_ATX_HEADING = re.compile(r"^ {0,3}#{1,6}[ \t]")
# 「待…契约」登记语句：待 与 契约 之间最多隔 12 个字符（跨句号 / 换行不算）。
PENDING_RE = re.compile(r"待[^。\n；;]{0,12}契约")

# rev2（W132 之前）的抽取器：仅用于 `--baseline` 的 A/B 对照，逐字复刻。
LEGACY_DEFINE_RE = re.compile(
    r"^\s*(?:typedef\b.*?\b(?P<ty>\w+)\s*(?:\[[^\]]*\])?\s*;|#define\s+(?P<mc>\w+))",
    re.M,
)
LEGACY_FUNC_RE = re.compile(r"^\s*(?:[A-Za-z_][\w \*]*?\s+)?(?P<fn>Xn\w+)\s*\(", re.M)


# ── 文本处理 ─────────────────────────────────────────────────────────────────
def strip_comments_and_strings(text: str) -> str:
    """剥掉注释与字面量，**保留长度与换行**（行号与偏移都不变）。

    与 lint.py 的同名函数同源（各自工具各持一份，见 tools/ 的既有惯例）：
    剥注释是抽符号的前提（否则盒式头里"禁止裸 new"这类正文会被当成声明）；
    保留换行是报行号的前提。
    """
    out = []
    i, n = 0, len(text)
    state = None                       # None / 'line' / 'block' / '"' / "'"
    while i < n:
        ch = text[i]
        if state is None:
            if text.startswith("//", i):
                state = "line"
                out.append("  ")
                i += 2
                continue
            if text.startswith("/*", i):
                state = "block"
                out.append("  ")
                i += 2
                continue
            if ch in "\"'":
                state = ch
                out.append(" ")
                i += 1
                continue
            out.append(ch)
            i += 1
        elif state == "line":
            if ch == "\n":
                state = None
                out.append("\n")
            else:
                out.append(" ")
            i += 1
        elif state == "block":
            if text.startswith("*/", i):
                state = None
                out.append("  ")
                i += 2
                continue
            out.append("\n" if ch == "\n" else " ")
            i += 1
        else:
            if ch == "\\" and i + 1 < n:
                out.append("  ")
                i += 2
                continue
            if ch == state:
                state = None
            out.append("\n" if ch == "\n" else " ")
            i += 1
    return "".join(out)


def lineno(text: str, offset: int) -> int:
    """偏移 → 行号（1 起）。"""
    return text.count("\n", 0, offset) + 1


def brace_blocks(code: str, opener: re.Pattern) -> list[tuple[str, str, int]]:
    """抽出 `{ ... }` 块 → [(标签名, 块体, 块首偏移)]。

    用**括号配对**而不是非贪婪正则：嵌套结构体里的 `}` 会让 `.*?` 提前收口。
    """
    out: list[tuple[str, str, int]] = []
    for m in opener.finditer(code):
        head = m.group(0)
        # ⚠️ 关键字与名字之间**必须允许空白**（`struct XnFoo {`）——漏掉 `\s*`
        # 会让**所有**结构体 / 类 / 枚举的标签名一个都抽不到。
        tag = re.search(r"(?:struct|union|class|enum)\b\s*([A-Za-z_]\w*)", head)
        name = tag.group(1) if tag else ""
        start = m.end() - 1                 # '{' 的位置
        depth = 0
        i = start
        while i < len(code):
            if code[i] == "{":
                depth += 1
            elif code[i] == "}":
                depth -= 1
                if depth == 0:
                    break
            i += 1
        out.append((name, code[start + 1:i], start))
    return out


def enumerators(body: str) -> list[str]:
    """枚举块体 → 枚举项名（兼容 `A = 1,` 与 `A,` 两种写法）。"""
    parts: list[str] = []
    depth = 0
    cur: list[str] = []
    for ch in body:
        if ch in "({[":
            depth += 1
        elif ch in ")}]":
            depth -= 1
        if ch == "," and depth == 0:
            parts.append("".join(cur))
            cur = []
        else:
            cur.append(ch)
    parts.append("".join(cur))
    out: list[str] = []
    for p in parts:
        m = re.match(r"\s*([A-Za-z_]\w*)", p)
        if m:
            out.append(m.group(1))
    return out


def extract_symbols(code: str, permissive: bool) -> dict[str, int]:
    """从**已剥注释与字面量**的 C++ 文本抽取"确实定义的符号" → {名字: 首见行号}。

    覆盖 rev2 抽取器的**全部**能力并补齐其盲区：
      ① 宏（对象式与函数式）；② **typedef 名**（rev2 完全没抽 ⇒ `XnStatus` 假红）；
      ③ **枚举项**（rev2 完全没抽 ⇒ `XN_CLAMP_NONE` 假红）；④ struct/union/class
      标签名与 `} XnFoo;` 别名；⑤ 函数名；⑥ 函数指针 typedef 名。
    `permissive=True` 时额外收"任意调用形态"的 `Xn*(`（用于 src/：在实现文件里
    一个名字能被调用 ⇒ 它必然存在于该文件）。
    """
    out: dict[str, int] = {}

    def put(name: str, offset: int) -> None:
        if name and name not in out:
            out[name] = lineno(code, offset)

    for m in RE_MACRO.finditer(code):
        put(m.group(1), m.start())
    for m in RE_TYPEDEF_SIMPLE.finditer(code):
        put(m.group(1), m.start())
    for m in RE_TYPEDEF_FNPTR.finditer(code):
        put(m.group(1), m.start())
    for name, body, off in brace_blocks(code, RE_ENUM_OPEN):
        if name:
            put(name, off)
        for e in enumerators(body):
            put(e, off)
    for name, _body, off in brace_blocks(code, RE_TAG_OPEN):
        if name:
            put(name, off)
    for m in RE_FUNC_DECL.finditer(code):
        put(m.group(1), m.start())
    if permissive:
        for m in RE_FUNC_ANY.finditer(code):
            put(m.group(1), m.start())
    # `} XnFoo;` 别名（rev2 唯一认的 typedef 形态）——按块尾扫描
    for m in re.finditer(r"\}[ \t\r\n]*([A-Za-z_]\w*)[ \t]*;", code):
        put(m.group(1), m.start())
    return out


# ── 符号索引 ─────────────────────────────────────────────────────────────────
class SymbolIndex:
    """名字 → (来源档, 证据)。冲突时按 `SOURCE_RANK` 取取证最强的一档。"""

    def __init__(self) -> None:
        self._items: dict[str, tuple[str, str]] = {}

    def add(self, name: str, source: str, evidence: str) -> None:
        """登记一个符号（同名字重复登记时保留优先级更高的一档）。"""
        if not name:
            return
        cur = self._items.get(name)
        if cur is None or SOURCE_RANK[source] < SOURCE_RANK[cur[0]]:
            self._items[name] = (source, evidence)

    def get(self, name: str) -> tuple[str, str] | None:
        """查一个符号 → (来源档, 证据)；未登记则 None。"""
        return self._items.get(name)

    def names(self) -> set[str]:
        """本索引收录的全部符号名。"""
        return set(self._items)

    def items(self) -> list[tuple[str, tuple[str, str]]]:
        """本索引的全部条目，**按名字升序**（确定性遍历）。"""
        return [(n, self._items[n]) for n in sorted(self._items)]

    def __contains__(self, name: str) -> bool:
        return name in self._items


def build_core_index(headers: list[Path], root: Path) -> SymbolIndex:
    """公共头符号表（core 档）——类型 / 函数 / 宏 / 枚举项。"""
    idx = SymbolIndex()
    for h in headers:
        raw = h.read_text(encoding="utf-8")
        code = strip_comments_and_strings(raw)
        for name, line in sorted(extract_symbols(code, False).items()):
            idx.add(name, SOURCE_CORE, f"{h.relative_to(root).as_posix()}:{line}")
    return idx


def build_build_index(root: Path) -> SymbolIndex:
    """构建期符号表（build 档）——CMake 编译定义与 option()/set() 变量。

    与 lint.py 的 `build_defined_symbols` 同判据（同一份 CMake 真值），
    但额外记下**文件:行**作为取证。
    """
    idx = SymbolIndex()
    cands = [root / "CMakeLists.txt"]
    cmake_dir = root / "cmake"
    if cmake_dir.is_dir():
        cands += sorted(cmake_dir.glob("*.cmake"))
    for path in cands:
        if not path.is_file():
            continue
        raw = path.read_text(encoding="utf-8", errors="replace")
        rel = path.relative_to(root).as_posix()
        for m in RE_CMAKE_COMPILE_DEF.finditer(raw):
            for t in re.finditer(r"\b(XN_[A-Z0-9_]+)\b", m.group(1)):
                # ⚠️ `t.start()` 是**匹配体内部**的偏移 ⇒ 行号必须加回
                # `m.start(1)`（匹配体在文件中的起点），否则报的行号是错的。
                idx.add(t.group(1), SOURCE_BUILD,
                        f"{rel}:{lineno(raw, m.start(1) + t.start())}"
                        "（target_compile_definitions）")
        for rx, kind in ((RE_CMAKE_OPTION, "option"), (RE_CMAKE_SET, "set")):
            for m in rx.finditer(raw):
                idx.add(m.group(1), SOURCE_BUILD,
                        f"{rel}:{lineno(raw, m.start())}（{kind}）")
    return idx


def build_guard_index(root: Path) -> SymbolIndex:
    """include 守卫名（guard 档）——`include/**` 里 `#ifndef XN_..._H` 的名字。"""
    idx = SymbolIndex()
    base = root / "include"
    if not base.is_dir():
        return idx
    for h in sorted(base.rglob("*.h")):
        raw = h.read_text(encoding="utf-8", errors="replace")
        rel = h.relative_to(root).as_posix()
        for m in RE_GUARD.finditer(raw):
            idx.add(m.group(1), SOURCE_GUARD, f"{rel}:{lineno(raw, m.start())}（include 守卫）")
    return idx


def build_test_index(root: Path) -> SymbolIndex:
    """测试框架宏（test 档）——`tests/Framework/**` 里 `#define` 的名字。"""
    idx = SymbolIndex()
    base = root / "tests" / "Framework"
    if not base.is_dir():
        return idx
    for p in sorted(base.rglob("*")):
        if p.suffix not in (".h", ".hpp", ".cpp"):
            continue
        raw = p.read_text(encoding="utf-8", errors="replace")
        rel = p.relative_to(root).as_posix()
        for m in RE_MACRO.finditer(raw):
            idx.add(m.group(1), SOURCE_TEST, f"{rel}:{lineno(raw, m.start())}（测试框架宏）")
    return idx


def build_private_index(root: Path) -> SymbolIndex:
    """非公共符号表（private 档）——`src/**` 里的文件内 / 层内符号。

    这些符号**确实存在**（只是不在公共头上）⇒ 文档引用它们是合法的。
    """
    idx = SymbolIndex()
    base = root / "src"
    if not base.is_dir():
        return idx
    for p in sorted(base.rglob("*")):
        if p.suffix not in (".h", ".hpp", ".cpp", ".cxx"):
            continue
        raw = p.read_text(encoding="utf-8", errors="replace")
        code = strip_comments_and_strings(raw)
        rel = p.relative_to(root).as_posix()
        for name, line in sorted(extract_symbols(code, True).items()):
            idx.add(name, SOURCE_PRIVATE, f"{rel}:{line}")
    return idx


def build_string_index(root: Path) -> SymbolIndex:
    """字符串哨兵表（string 档）——`src/` 与 `include/` 里**字面量**中的名字。

    典型：`src/Core/Status.cpp` 里 `return "XN_PREPFAULT_UNKNOWN";` ⇒
    `XN_PREPFAULT_UNKNOWN` 是**字符串值**，不是标识符 ⇒ 不该判"未定义"。
    """
    idx = SymbolIndex()
    for base in (root / "src", root / "include"):
        if not base.is_dir():
            continue
        for p in sorted(base.rglob("*")):
            if p.suffix not in (".h", ".hpp", ".cpp", ".cxx"):
                continue
            raw = p.read_text(encoding="utf-8", errors="replace")
            rel = p.relative_to(root).as_posix()
            for m in RE_STRING_LIT.finditer(raw):
                for t in re.finditer(r"\b(XN_[A-Z0-9_]+|Xn[A-Za-z0-9_]+)\b", m.group(1)):
                    idx.add(t.group(1), SOURCE_STRING,
                            f"{rel}:{lineno(raw, m.start())}（字符串字面量）")
    return idx


# ── 叙事性引用 ───────────────────────────────────────────────────────────────
def narrative_marker(text: str, tok: str) -> tuple[str, int]:
    """判定一个名字在文中是否属"否定式 / 假想式 / 示例式 / 历史式"提及。

    返回 (取证串, 命中行号)；未命中则 ("", 0)。

    ⚠️ 判据在**全文**上找该名字的**每一次出现**：只要文中有一处把它框成
    "历史 / 假想 / 示例"，这个名字就不是在主张它存在（逐条裁定见 23 篇 D-116
    的"五种成因"：只有"笔误"一种需要改文档）。
    ⚠️ **只认同行的标记词**——标记词与被引名的距离上限 `NARRATIVE_WINDOW`。
    """
    quoted = "`" + tok + "`"
    pos = text.find(quoted)
    while pos >= 0:
        line_no = lineno(text, pos)
        line_start = text.rfind("\n", 0, pos) + 1
        line_end = text.find("\n", pos)
        if line_end < 0:
            line_end = len(text)
        line = text[line_start:line_end]
        col = pos - line_start
        # ① 紧邻右侧的"族 / 前缀 / 系列"记法（不是符号，是写法）
        tail = line[col + len(quoted): col + len(quoted) + NARRATIVE_SUFFIX_GAP]
        for suf in NARRATIVE_SUFFIXES:
            if suf in tail:
                return (f"族/前缀记法（右侧「{suf}」）", line_no)
        # ② 行内标记词（对称窗口）
        lo = max(0, col - NARRATIVE_WINDOW)
        hi = min(len(line), col + len(tok) + NARRATIVE_WINDOW)
        window = line[lo:hi]
        for marker, label in NARRATIVE_MARKERS:
            if marker in window:
                return (f"{label}（行内标记「{marker}」）", line_no)
        pos = text.find(quoted, pos + 1)
    return ("", 0)


# ── 待冻结登记（文档自己登记的未冻结契约）────────────────────────────────────
def pending_registrations(text: str) -> dict[str, tuple[int, str]]:
    """文档**自己登记**为「未冻结 / 待新增」的契约符号 → {符号: (登记行号, 摘要)}。

    语境只有**两种**形态（缺一不可，故不会外溢）：
      ① **章节语境**：ATX 标题行含「待…契约」⇒ 该**整节**（标题 + 正文）；
      ② **行语境**：某一行含「待…契约」⇒ 该**行**。

    ⚠️ 豁免是**逐符号**的：登记的是 `XnFoo`，写错成 `XnFooBar` 是**另一个符号**
    ⇒ 仍判红（这正是本判据的鉴别力所在，勿把它改成"按行跳过"）。
    """
    lines = text.split("\n")
    heads = [i for i, ln in enumerate(lines) if RE_ATX_HEADING.match(ln)]
    ctx: set[int] = set()
    for k, h in enumerate(heads):
        if not PENDING_RE.search(lines[h]):
            continue
        end = heads[k + 1] - 1 if k + 1 < len(heads) else len(lines) - 1
        ctx.update(range(h, end + 1))
    for i, ln in enumerate(lines):
        if PENDING_RE.search(ln):
            ctx.add(i)
    out: dict[str, tuple[int, str]] = {}
    for i in sorted(ctx):
        snippet = lines[i].strip()
        for m in REF_RE.finditer(lines[i]):
            tok = m.group(1)
            if tok not in out:
                out[tok] = (i + 1, snippet[:48])
    return out


# ── 扫描结果 ─────────────────────────────────────────────────────────────────
class ScanResult:
    """一次扫描的产物：问题表 + 归档表。

    归档表 = 被**非公共源**解析掉的引用（逐条给出归一档与取证）。
    """

    def __init__(self) -> None:
        self.problems: list[tuple[str, str, str]] = []
        self.archives: list[tuple[str, str, str, str, int]] = []

    def fail(self, cid: str, path: Path, root: Path, msg: str) -> None:
        """登记一个问题（C1–C4）。"""
        self.problems.append((cid, path.relative_to(root).as_posix(), msg))

    def archive(self, cls: str, tok: str, evidence: str, rel: str, line: int) -> None:
        """登记一条归档（归一档 + 取证 + 引用处）。"""
        self.archives.append((cls, tok, evidence, rel, line))


def resolve_token(tok: str, known: set[str], index: SymbolIndex, corpus: str | None,
                  use_corpus: bool, use_narrative: bool,
                  text: str) -> tuple[str, str] | None:
    """解析一个被引用的名字 → (来源档, 取证)；解析不出来则 None（⇒ 判红）。

    解析顺序即**取证强度**顺序：公共头 → 扩展源 → 公共头正文兜底 → 叙事性。
    `text` 是**被引名所在的文件全文**（叙事性判据要在全文里找它的每一次出现）。
    """
    if tok in known:
        return (SOURCE_CORE, "")
    hit = index.get(tok)
    if hit is not None:
        return hit
    if use_corpus and corpus is not None and tok in corpus:
        return (SOURCE_CORE, "公共头正文出现")
    if use_narrative:
        marker, _line = narrative_marker(text, tok)
        if marker:
            return (SOURCE_NARRATIVE, marker)
    return None


# ── C1 include 守卫 ─────────────────────────────────────────────────────────
def expected_guard(h: Path, inc: Path) -> str:
    """由路径派生守卫名（路径 → 守卫名必须是纯函数）。"""
    rel = h.relative_to(inc).with_suffix("")
    return "XN_" + "_".join(rel.parts).upper() + "_H"


def check_guards(headers: list[Path], inc: Path, root: Path, res: ScanResult) -> None:
    """C1：每个公共头必须有且仅有一个路径派生的 `#ifndef` 守卫。"""
    seen: dict[str, Path] = {}
    for h in headers:
        src = h.read_text(encoding="utf-8")
        has_pragma = "#pragma once" in src
        guards = re.findall(r"^\s*#ifndef\s+(\w+)\s*$", src, re.M)
        if has_pragma and guards:
            res.fail("C1", h, root, "`#pragma once` 与 `#ifndef` 守卫并存（形态互斥）")
        elif not has_pragma and not guards:
            res.fail("C1", h, root, "既无 `#pragma once` 也无 `#ifndef` 守卫")
        if guards:
            g = guards[0]
            exp = expected_guard(h, inc)
            if g != exp:
                res.fail("C1", h, root, f"守卫名 `{g}` 与路径派生名 `{exp}` 不符")
            if g in seen:
                res.fail("C1", h, root,
                         f"守卫名 `{g}` 与 {seen[g].relative_to(root).as_posix()} 重复")
            seen[g] = h
        if not re.search(r"#endif\s*/\*\s*" + re.escape(expected_guard(h, inc)) + r"\s*\*/", src):
            res.fail("C1", h, root, "文件末尾缺少与守卫名对应的 `#endif /* GUARD */`")


# ── C2 悬挂引用（头注释）─────────────────────────────────────────────────────
def check_refs(headers: list[Path], known: set[str], index: SymbolIndex, corpus: str | None,
               use_corpus: bool, use_narrative: bool, root: Path, res: ScanResult) -> None:
    """C2：头注释里 `@see` / `@retval` 引用的符号必须解析得出来。"""
    for h in headers:
        src = h.read_text(encoding="utf-8")
        rel = h.relative_to(root).as_posix()
        for m in re.finditer(r"@(?:see|retval)\s+([^\n]*)", src):
            line = lineno(src, m.start())
            for tok in REF_RE.findall(m.group(1)):
                hit = resolve_token(tok, known, index, corpus,
                                    use_corpus, use_narrative, src)
                if hit is None:
                    res.fail("C2", h, root, f"注释引用未定义的符号 `{tok}`")
                elif hit[0] != SOURCE_CORE:
                    res.archive(hit[0], tok, hit[1], rel, line)


# ── C4 文档引用 ─────────────────────────────────────────────────────────────
def check_docs(txt: Path, known: set[str], index: SymbolIndex, corpus: str | None,
               use_corpus: bool, use_narrative: bool, use_pending: bool,
               file_exempt: bool, root: Path, res: ScanResult) -> None:
    """C4：文档里反引号引用的 XN 符号必须解析得出来。

    ⚠️ **rev4（W178）：不再整文件豁免。**
    旧规则是「文档含「待新增契约」字样 ⇒ 整个文件不扫」⇒ ⇒ 最需要被检查的
    正本（`txt/XN/11_后处理设计.md` 恰好含该字样）**完全不被检查**（门禁盲区）。
    新规则：**只豁免该文档自己登记为「未冻结 / 待新增」的那些符号**（逐符号），
    文件其余部分照常检查 ⇒ 判据**更强**，且**拼错的符号仍判红**。

    `file_exempt=True` 是**旧规则**的逐字复刻，**仅供 `--baseline`（rev2 A/B 对照）**
    使用；正式判据路径不走它。
    """
    if not txt.is_dir():
        return
    for md in sorted(txt.rglob("*.md")):
        src = md.read_text(encoding="utf-8")
        rel = md.relative_to(root).as_posix()
        if file_exempt and "待新增契约" in src:   # rev2 复刻路径（--baseline）专用
            continue
        pending = pending_registrations(src) if use_pending else {}
        for tok in sorted(set(REF_RE.findall(src))):
            if tok.startswith("XN_SEG_") or tok in ("XN_NOT_IMPLEMENTED",):
                continue
            # 叙事性判据要拿**该名字所在的行**做档位标注，但归档判定本身
            # 在**全文**上做（该名字在别处被框成"历史 / 假想"也算）。
            pos = src.find("`" + tok + "`")
            line_no = lineno(src, pos)
            hit = resolve_token(tok, known, index, corpus,
                                use_corpus, use_narrative, src)
            if hit is None:
                reg = pending.get(tok)
                if reg is not None:
                    # 该文档自己登记的未冻结契约 ⇒ 不主张它存在 ⇒ 归档而非判红。
                    res.archive(SOURCE_PENDING, tok,
                                f"{rel}:{reg[0]}（待冻结契约登记：{reg[1]}）",
                                rel, line_no)
                else:
                    res.fail("C4", md, root, f"引用了契约头中不存在的符号 `{tok}`")
            elif hit[0] != SOURCE_CORE:
                res.archive(hit[0], tok, hit[1], rel, line_no)


# ── C3 include 白名单 ───────────────────────────────────────────────────────
ALLOWED_ROOTS = ("XN/", "XK/", "Xk/")
LOCAL_RE = re.compile(r'^\s*#include\s*"([^"]+)"')


def check_includes(headers: list[Path], inc: Path, root: Path, res: ScanResult) -> None:
    """C3：本地 include 路径必须在白名单内，且目标头确实存在。"""
    for h in headers:
        src = h.read_text(encoding="utf-8")
        for m in LOCAL_RE.finditer(src):
            p = m.group(1)
            if not p.startswith(ALLOWED_ROOTS):
                res.fail("C3", h, root, f"include 路径不在白名单：{p}")
            elif p.startswith("XN/"):
                target = inc / p[len("XN/"):]
                if not target.exists():
                    res.fail("C3", h, root, f"include 的头不存在：{p}")


# ── 主扫描 ───────────────────────────────────────────────────────────────────
def legacy_known(headers: list[Path]) -> tuple[set[str], set[str], str]:
    """rev2（W132 之前）的两个已知符号集合 + 公共头正文。

    仅供 `--baseline` 的 A/B 对照用：逐字复刻旧判据，确保"改判据"这件事
    本身可被**同一次运行**复现与反证。
    """
    c2: set[str] = set()
    for h in headers:
        src = h.read_text(encoding="utf-8")
        c2 |= {m.group("mc") for m in LEGACY_DEFINE_RE.finditer(src) if m.group("mc")}
        c2 |= {m.group("fn") for m in LEGACY_FUNC_RE.finditer(src)}
        c2 |= set(re.findall(r"\}\s*(Xn\w+)\s*;", src))
        c2 |= set(re.findall(r"^\s*#\s*define\s+(\w+)\s*\(", src, re.M))
    corpus = "\n".join(h.read_text(encoding="utf-8") for h in headers)
    c4 = {m.group("mc") for m in LEGACY_DEFINE_RE.finditer(corpus) if m.group("mc")}
    c4 |= {m.group("fn") for m in LEGACY_FUNC_RE.finditer(corpus)}
    c4 |= set(re.findall(r"\}\s*(Xn\w+)\s*;", corpus))
    return c2, c4, corpus


def scan(root: Path, sources: frozenset[str], legacy: bool) -> ScanResult:
    """扫描一棵源码树 → 扫描结果。

    `legacy=True` 时逐字复刻 rev2 的判据（C2 无公共头正文兜底、无叙事性档）。
    """
    inc = root / "include" / "XN"
    txt = root / "txt" / "XN"
    res = ScanResult()
    headers = sorted(inc.rglob("*.h")) if inc.is_dir() else []

    if legacy:
        c2_known, c4_known, corpus = legacy_known(headers)
        check_refs(headers, c2_known, SymbolIndex(), corpus, False, False, root, res)
        # rev2 逐字复刻：旧判据的「待新增契约 ⇒ 整文件豁免」在此**原样保留**，
        # 使 `--baseline` 的 A/B 对照基线不因本波改动而漂移。
        check_docs(txt, c4_known, SymbolIndex(), corpus, True, False,
                   False, True, root, res)
    else:
        core = build_core_index(headers, root)
        index = SymbolIndex()
        builders = ((SOURCE_BUILD, build_build_index),
                    (SOURCE_GUARD, build_guard_index),
                    (SOURCE_TEST, build_test_index),
                    (SOURCE_PRIVATE, build_private_index),
                    (SOURCE_STRING, build_string_index))
        for cls, builder in builders:
            if cls not in sources:
                continue
            for name, hit in builder(root).items():
                index.add(name, hit[0], hit[1])
        known = core.names()
        corpus = "\n".join(h.read_text(encoding="utf-8") for h in headers)
        use_narrative = SOURCE_NARRATIVE in sources
        # ⚠️ **rev3 起不再用"公共头正文子串"兜底**（rev2 的 `tok not in corpus`）。
        # 那是**子串**测试 ⇒ `XnFoo` 会被 `XnFooBar` 顶上 ⇒ **真·未定义被吞掉**
        # （判别力自测实测到了这一条）。保留它只会掩盖拼错的公共 API 名。
        # `--baseline` 仍逐字复刻旧行为，供 A/B 对照。
        check_refs(headers, known, index, corpus, False, use_narrative, root, res)
        # 正式判据路径：**无整文件豁免**；只逐符号豁免「该文档自己登记为未冻结」的符号。
        check_docs(txt, known, index, corpus, False, use_narrative,
                   True, False, root, res)

    check_guards(headers, inc, root, res)
    check_includes(headers, inc, root, res)
    return res


# ── 报告 ─────────────────────────────────────────────────────────────────────
def render(res: ScanResult, headers: int, root: Path, legacy: bool) -> str:
    """渲染一份**确定性**报告（同样输入 ⇒ 逐字节相同）。"""
    lines: list[str] = []
    lines.append(f"XN 契约交叉校验：扫描 {headers} 个公共头")
    if not res.problems:
        lines.append("C1 守卫 / C2 悬挂引用 / C3 include 白名单 / C4 文档引用：全部通过")
    else:
        by_code: dict[str, list[tuple[str, str]]] = {}
        for cid, path, msg in res.problems:
            by_code.setdefault(cid, []).append((path, msg))
        lines.append("")
        for cid in sorted(by_code):
            lines.append(f"[{cid}] {len(by_code[cid])} 项")
            for path, msg in by_code[cid]:
                lines.append(f"  {path}: {msg}")
    if not legacy and res.archives:
        arch = sorted(res.archives, key=lambda a: (a[3], a[4], a[0], a[1]))
        lines.append("")
        lines.append(f"── 归档（非公共源解析，{len(arch)} 处；逐条给出归一档与依据）────")
        for cls, tok, evidence, rel, line in arch:
            label = SOURCE_LABEL.get(cls, cls)
            lines.append(f"  [{label}] `{tok}` ← {evidence}｜引用处 {rel}:{line}")
    lines.append("")
    lines.append(f"合计 {len(res.problems)} 项问题")
    return "\n".join(lines)


# ── 自测（鉴别力护栏）────────────────────────────────────────────────────────
FIXTURE: dict[str, str] = {
    "CMakeLists.txt":
        "option(XN_SELFTEST_OPT \"x\" OFF)\n"
        "set(XN_SELFTEST_VAR \"y\")\n"
        "target_compile_definitions(xn_selftest PUBLIC XN_SELFTEST_DEF=1)\n",
    "include/XN/Selftest/Fixture.h":
        "#ifndef XN_SELFTEST_FIXTURE_H\n"
        "#define XN_SELFTEST_FIXTURE_H\n"
        "typedef int32_t XnSelftestType;\n"
        "typedef enum XnSelftestEnum {\n"
        "    XN_SELFTEST_ENUMVAL = 1\n"
        "} XnSelftestEnum;\n"
        "XnSelftestType XnSelftest_Fn(void);\n"
        "/**\n * @brief 真·未定义样例：这一行引用一个确实不存在的符号。\n"
        " * @see `XnSelftest_GhostC2`\n"
        " */\n"
        "#endif /* XN_SELFTEST_FIXTURE_H */\n",
    "include/XN/Selftest/Other.h":
        "#ifndef XN_SELFTEST_OTHER_H\n"
        "#define XN_SELFTEST_OTHER_H\n"
        "#endif /* XN_SELFTEST_OTHER_H */\n",
    "src/Selftest.cpp":
        "struct XnSelftestPriv { int32_t v; };\n"
        "static void sSelftestHelper(void) { }\n"
        "const char* sSelftestText(void) { return \"XN_SELFTEST_STRING\"; }\n",
    "tests/Framework/Selftest.h":
        "#define XN_SELFTEST_MACRO(x) ((x) + 1)\n",
    "txt/XN/Selftest.md":
        "公共头 typedef `XnSelftestType`、枚举项 `XN_SELFTEST_ENUMVAL`、\n"
        "公共头函数 `XnSelftest_Fn`、构建期 `XN_SELFTEST_OPT` / `XN_SELFTEST_VAR` /\n"
        "`XN_SELFTEST_DEF`、守卫 `XN_SELFTEST_OTHER_H`、测试宏 `XN_SELFTEST_MACRO`、\n"
        "非公共符号 `XnSelftestPriv`、字符串哨兵 `XN_SELFTEST_STRING`。\n"
        "\n"
        "命名示例（**示例**：`XnSelftest_NeverMade`）不得判红。\n"
        "族记法（`XnSelftest_Family` 族那条）不得判红。\n"
        "历史名（该入口**原名** `XnSelftest_OldName`）不得判红。\n"
        "\n"
        "**真·未定义样例**：本行引用一个确实不存在的公共 API 名 `XnSelftest_Ghost`\n"
        "⇒ 必判红。\n",
}

# ── rev4（W178）夹具：「待冻结登记」豁免的鉴别力用例 ──────────────────────────
# 与上面的 FIXTURE **分开**（独立临时树）⇒ 原 18 组的夹具与断言逐字不变。
FIXTURE_PENDING: dict[str, str] = {
    "include/XN/Pending/Fixture.h":
        "#ifndef XN_PENDING_FIXTURE_H\n"
        "#define XN_PENDING_FIXTURE_H\n"
        "typedef int32_t XnPendingType;\n"
        "#endif /* XN_PENDING_FIXTURE_H */\n",
    "txt/XN/Pending.md":
        "# 待冻结契约登记\n"
        "\n"
        "## 1. 待新增契约\n"
        "\n"
        "| # | 缺口 | 建议 |\n"
        "|---|---|---|\n"
        "| D-01 | 缺一个入口 | 建议 L8 增 `XnPending_Planned` |\n"
        "\n"
        "## 2. 正本\n"
        "\n"
        "公共头已有的类型 `XnPendingType` 不得判红。\n"
        "\n"
        "**真·未定义样例**：本节（登记语境**之外**）引用一个确实不存在的符号\n"
        "`XnPending_Typo` ⇒ 必判红。\n",
}


def selftest() -> int:
    """用合成夹具钉住两侧行为：**该解析的必须解析，该判红的必须判红**。

    这是本工具的鉴别力护栏：判据扩展若把"真·未定义"一起吞掉，判据就废了。
    """
    import tempfile

    bad = 0

    def chk(name: str, ok: bool, detail: str = "") -> None:
        nonlocal bad
        if not ok:
            print(f"selftest FAILED {name}" + (f"：{detail}" if detail else ""))
            bad += 1

    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        for rel, body in sorted(FIXTURE.items()):
            p = root / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(body, encoding="utf-8")

        all_src = frozenset(EXTENDED_SOURCES)
        res = scan(root, all_src, legacy=False)
        reported = [(cid, msg) for cid, _p, msg in res.problems]
        rtext = "\n".join(f"{cid}|{msg}" for cid, msg in reported)

        # ① 真反例必须判红（文档侧 + 头注释侧各一）
        chk("真·未定义（文档侧）必判红", "XnSelftest_Ghost" in rtext, rtext)
        chk("真·未定义（头注释侧）必判红", "XnSelftest_GhostC2" in rtext, rtext)
        # ② 判红的**只有**这两条（其余一律不得误红）
        chk("判红条目恰好 2 条（无假红）", len(reported) == 2, rtext)
        # ③ 五个扩展源的**抽取器**各自命中自己的名字
        #    （守卫源不在此列：每个 `#ifndef` 守卫都配一个同名的 `#define` ⇒
        #      守卫名必然也是宏 ⇒ 被 core 档先取到 ⇒ 守卫源**无法独立观察**。
        #      这是如实登记的事实，不是漏测——见文件头「已知盲区」。）
        builders = ((SOURCE_BUILD, build_build_index, "XN_SELFTEST_OPT"),
                    (SOURCE_GUARD, build_guard_index, "XN_SELFTEST_OTHER_H"),
                    (SOURCE_TEST, build_test_index, "XN_SELFTEST_MACRO"),
                    (SOURCE_PRIVATE, build_private_index, "XnSelftestPriv"),
                    (SOURCE_STRING, build_string_index, "XN_SELFTEST_STRING"))
        for cls, builder, tok in builders:
            chk(f"扩展源 {cls} 抽到 {tok}", builder(root).get(tok) is not None)
        doc_text = (root / "txt" / "XN" / "Selftest.md").read_text(encoding="utf-8")
        for tok in ("XnSelftest_NeverMade", "XnSelftest_Family", "XnSelftest_OldName"):
            chk(f"叙事性判据认出 {tok}", narrative_marker(doc_text, tok)[0] != "")
        # ④ 扩展源解析掉的名字**一律不得判红**
        for tok in ("XnSelftestType", "XN_SELFTEST_ENUMVAL", "XnSelftest_Fn",
                    "XN_SELFTEST_OPT", "XN_SELFTEST_VAR", "XN_SELFTEST_DEF",
                    "XN_SELFTEST_OTHER_H", "XN_SELFTEST_MACRO",
                    "XnSelftestPriv", "XN_SELFTEST_STRING",
                    "XnSelftest_NeverMade", "XnSelftest_Family", "XnSelftest_OldName"):
            chk(f"{tok} 不得判红", tok not in rtext, rtext)
        # ⑤ 归档表里必须有扩展源的档位（core 档不入归档）
        got = {a[0] for a in res.archives}
        for cls in (SOURCE_BUILD, SOURCE_TEST, SOURCE_PRIVATE,
                    SOURCE_STRING, SOURCE_NARRATIVE):
            chk(f"归档含 {cls} 档", cls in got, str(sorted(got)))
        archived = {a[1] for a in res.archives}
        for tok in ("XnSelftestType", "XN_SELFTEST_ENUMVAL", "XnSelftest_Fn"):
            chk(f"公共头符号 {tok} 不得进归档", tok not in archived, str(sorted(archived)))
        # ⑥ 撤掉扩展源 ⇒ 扩展源解析的那些名字重新判红（判别性）
        res_core = scan(root, frozenset(), legacy=False)
        core_text = "\n".join(f"{cid}|{msg}" for cid, _p, msg in res_core.problems)
        for tok in ("XN_SELFTEST_OPT", "XN_SELFTEST_VAR", "XN_SELFTEST_DEF",
                    "XN_SELFTEST_MACRO", "XnSelftestPriv", "XN_SELFTEST_STRING",
                    "XnSelftest_NeverMade", "XnSelftest_Family", "XnSelftest_OldName"):
            chk(f"撤掉扩展源后 {tok} 重新判红", tok in core_text, core_text)
        chk("撤掉扩展源后真·未定义仍在",
            "XnSelftest_Ghost" in core_text, core_text)
        # ⑦ 确定性：两次扫描的报告逐字节相同
        r1 = render(scan(root, all_src, legacy=False), 2, root, legacy=False)
        r2 = render(scan(root, all_src, legacy=False), 2, root, legacy=False)
        chk("同一输入两次报告逐字节相同", r1 == r2)

    # ── rev4（W178）：登记豁免**收窄**后的鉴别力护栏 ──────────────────────────
    bad_p, groups_p = pending_selftest()
    bad += bad_p

    if bad:
        print(f"selftest FAILED: {bad} 条判据未达预期")
        return 1
    print("selftest OK: 6 个扩展源 + 公共头抽取 + 真·未定义判红 + 判别性 + 确定性，"
          "共 18 组正反例全部命中预期"
          f"；W178 新增 {groups_p} 组「待冻结登记」正反例全部命中预期"
          f"（共 {18 + groups_p} 组）")
    return 0


def pending_selftest() -> tuple[int, int]:
    """rev4（W178）鉴别力护栏：登记豁免**收窄**后，错符号名仍须判红。

    返回 (失败数, 组数)。0 失败 = 全过。
    """
    import tempfile

    bad = 0
    groups = 0

    def chk(name: str, ok: bool, detail: str = "") -> None:
        nonlocal bad, groups
        groups += 1
        if not ok:
            print(f"selftest FAILED {name}" + (f"：{detail}" if detail else ""))
            bad += 1

    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        for rel, body in sorted(FIXTURE_PENDING.items()):
            p = root / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(body, encoding="utf-8")

        res = scan(root, frozenset(EXTENDED_SOURCES), legacy=False)
        reported = [(cid, msg) for cid, _p, msg in res.problems]
        rtext = "\n".join(f"{cid}|{msg}" for cid, msg in reported)
        doc = (root / "txt" / "XN" / "Pending.md").read_text(encoding="utf-8")
        reg_line = lineno(doc, doc.find("`XnPending_Planned`"))

        # ① 登记语境内的规划符号 ⇒ 不得判红（豁免生效）
        chk("登记语境内的规划符号不得判红", "XnPending_Planned" not in rtext, rtext)
        # ② **核心鉴别力**：登记语境**之外**的错符号名 ⇒ 必须判红
        chk("登记语境外的错符号名必判红", "XnPending_Typo" in rtext, rtext)
        # ③ 公共头已有符号 ⇒ 不得判红
        chk("公共头符号不得判红", "XnPendingType" not in rtext, rtext)
        # ④ 判红的**只有**那一条（其余一律不得误红）
        chk("判红条目恰好 1 条（无假红）", len(reported) == 1, rtext)
        # ⑤ 归档表里必须有「待冻结登记」档，且只登记规划符号
        arch = [a for a in res.archives if a[0] == SOURCE_PENDING]
        chk("归档含 pending 档且只含规划符号",
            len(arch) == 1 and arch[0][1] == "XnPending_Planned", str(res.archives))
        # ⑥ 登记档的取证须指向**登记行**（可审计）
        chk("pending 档取证指向登记行",
            bool(arch) and f":{reg_line}（" in arch[0][2], str(arch))
        # ⑦ 确定性：两次扫描的报告逐字节相同
        r1 = render(res, 1, root, legacy=False)
        r2 = render(scan(root, frozenset(EXTENDED_SOURCES), legacy=False),
                    1, root, legacy=False)
        chk("同一输入两次报告逐字节相同", r1 == r2)

    return bad, groups


# ── 主流程 ───────────────────────────────────────────────────────────────────
def parse_sources(spec: str, ap: argparse.ArgumentParser) -> frozenset[str]:
    """解析 `--sources` → 扩展源集合（`all` / `none` / 逗号分隔清单）。"""
    s = spec.strip().lower()
    if s == "all" or s == "":
        return frozenset(EXTENDED_SOURCES)
    if s == "none":
        return frozenset()
    parts = {p.strip() for p in spec.split(",") if p.strip()}
    unknown = parts - set(EXTENDED_SOURCES)
    if unknown:
        ap.error(f"未知符号源 {sorted(unknown)}；可选：{', '.join(EXTENDED_SOURCES)} / all / none")
    return frozenset(parts)


def main() -> int:
    """命令行入口。返回 0 = 全通过，1 = 有失败项。"""
    ap = argparse.ArgumentParser(
        description="XN 契约交叉校验（公共头 ↔ 文档的符号一致性；**已注册为 ctest 门禁**"
                    "——`xn_gate_contract_check` 与鉴别力护栏 `xn_gate_contract_check_selftest`，"
                    "见 `cmake/XNGates.cmake`）")
    ap.add_argument("--root", default=str(ROOT), help="源码根（默认仓库根）")
    ap.add_argument("--sources", default="all",
                    help="扩展符号源（逗号分隔）："
                         f"{','.join(EXTENDED_SOURCES)} / all / none")
    ap.add_argument("--baseline", action="store_true",
                    help="复刻 rev2（W132 之前）的判据，用于 A/B 对照")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑判据自测（合成正反例），不扫描代码树")
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    root = Path(args.root).resolve()
    inc = root / "include" / "XN"
    if not inc.is_dir():
        print("ERROR: include/XN 不存在", file=sys.stderr)
        return 1
    sources = parse_sources(args.sources, ap)
    res = scan(root, sources, legacy=args.baseline)
    headers = len(sorted(inc.rglob("*.h")))
    print(render(res, headers, root, legacy=args.baseline))
    return 1 if res.problems else 0


if __name__ == "__main__":
    sys.exit(main())
