#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   ghostapi.py
 *  模块:   tools（工程工具） / ghostapi（幽灵 API 门禁）
 *  职责:   公共头有声明而 src/ 无实现者即判红（README 门禁表"幽灵 API"行）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **判据来源**：README 门禁表"幽灵 API"行——"公共头有声明、src/ 无实现者；
 *      核心层新增即红"。判据与阈值由 README 冻结，本脚本只负责实现，不改判据。
 *
 *      **判据分级**：核心层（Core/Math/Tool/Machine）出现幽灵一律判红且**不可
 *      豁免**；其余层可逐条登记到 `tools/ghostapi-bless.txt` 豁免（逐符号，
 *      须写全理由/轮次/负责人）。台账纪律与 `tools/lint-bless.txt` 一致：
 *      "存量只减不增"——**未被任何违规命中**的条目同样判红，否则台账会退化成
 *      一份只增不减的债务清单。
 *
 *      **用小型记号扫描器而不是一条粗正则**：粗正则会把"类内成员函数"、
 *      "头内 inline 定义"、"函数指针 typedef"、"宏包裹的声明"统统误判成幽灵。
 *      假红一旦成为常态，这条门禁就等于不存在。故本脚本逐记号扫描，跟踪作用域
 *      栈（namespace / class / extern "C" / 函数体），**只在自由函数作用域上**
 *      判定声明与定义。
 *
 *      **`extern "C"` 块内的声明照常受检**：本仓 63 个公共头的 API 全部裹在
 *      `extern "C"` 里，若把整块豁免掉，这条门禁在本仓就是空的。故按
 *      "块内声明 = 自由函数（C 链接）"处理，匹配时按**末段名**而非限定名
 *      ——C 链接的符号没有名字修饰。
 *
 *      **匹配规则**：公共头里的声明记为 decl；`src/`（或头内 inline）里带函数体
 *      的记为 def。decl 的限定名在 def 集合中查不到 ⇒ 幽灵。模板声明按
 *      **末段名**匹配（显式实例化 `template void XnFoo<int>(...)` 不算定义，
 *      但主模板必须在某处有定义，否则链接期必炸——判据从宽，倾向不误报）。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/json/os/re/sys/pathlib）
 *  导出:   CLI：ghostapi.py [--root <源码根>] [--bless <台账>] [--json]
 *  不变量: 核心层幽灵恒判红且不可豁免；豁免台账不得有未命中的条目；
 *          同一符号在多个公共头重复声明时，报告取（路径, 行号）字典序最靠前者
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev2  **selftest 补文件发现路径**（W271 门禁覆盖面审计）：
 *                   既有 12 组用例全部走 `_scan_text`（单文件扫描器）+
 *                   `ghosts_from_refs`（纯比对），**从不调用 `collect()`** ⇒
 *                   **文件发现路径**（`include/XN/**.h` + `src/**.cpp` 的枚举）
 *                   **无护栏** ⇒ 扫描面写错 ⇒ "扫到 0 个头 ⇒ 0 违规 ⇒ 绿"，而
 *                   自测照样绿（**双绿**洞）。
 *                   ⇒ 补 **1 组**：临时目录里造最小树（1 个只有声明的头 +
 *                   1 个没有对应实现的实现文件）⇒ 断言 `collect()` **恰好发现
 *                   2 个文件**、**恰好 1 条幽灵**（且幽灵正是那个无实现的符号），
 *                   并核对 `find_ghosts()` 的头/实现计数自洽。
 *                   **主判据逻辑一字未改**（本轮只加 selftest 组）。
 *      2026-10-20  rev1  初版（门禁工具组：补齐 README 已登记未实现的幽灵 API 门禁）
==============================================================================
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

ROOT = Path(__file__).resolve().parent.parent

# 核心层：幽灵即红且不可豁免（README 门禁表"核心层新增即红"）
CORE_LAYERS = ("Core", "Math", "Tool", "Machine")

_IDENT_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")
_TOKEN_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_]*|\d+|::|->|\S")

# 不能作为"类型"出现在函数名之前的控制类记号
_CONTROL_KEYWORDS = frozenset({
    "if", "else", "for", "while", "do", "switch", "case", "default", "return",
    "break", "continue", "goto", "sizeof", "catch", "throw", "new", "delete",
    "typeid", "dynamic_cast", "static_cast", "const_cast", "reinterpret_cast",
    "alignof", "decltype", "noexcept", "defined", "and", "or", "not",
})

# 限定名回溯时必须停下的记号（它们是类型限定词，不是命名空间成员）
_CHAIN_STOP = frozenset({
    "void", "const", "static", "extern", "inline", "virtual", "constexpr",
    "template", "struct", "class", "enum", "union", "signed", "unsigned",
    "long", "short", "volatile", "mutable", "typename", "bool", "int",
    "char", "float", "double", "auto",
})


class FuncRef:
    """一处函数声明或定义。"""

    __slots__ = ("kind", "qualified", "bare", "path", "line", "is_template")

    def __init__(self, kind: str, qualified: str, bare: str, path: str,
                 line: int, is_template: bool) -> None:
        self.kind = kind                  # "decl" / "def"
        self.qualified = qualified        # 限定名（ns 路径 + 末段名）
        self.bare = bare                  # 末段名（如 XnFoo）
        self.path = path                  # 相对路径
        self.line = line
        self.is_template = is_template

    def __repr__(self) -> str:            # pragma: no cover - 调试用
        return f"FuncRef({self.kind}, {self.qualified}, {self.path}:{self.line})"


# ── 文本预处理 ────────────────────────────────────────────────────────────────
def strip_comments_and_strings(text: str) -> str:
    """剥掉注释与字符串字面量，**保留换行以维持行号**。

    字符串一并剥掉是为了让 `extern "C" {` 退化成 `extern {`：链接域对"是不是
    C 链接"没有区别，而块结构对作用域判定有区别。
    """
    out: List[str] = []
    i = 0
    n = len(text)
    state: Optional[str] = None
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


def blank_preprocessor(code: str) -> str:
    """把预处理指令行（含反斜杠续行）置空。

    宏包裹的声明（`#define XN_DECL(n) void n(void);`）不进扫描面——它在头里
    展开成什么由使用者决定，静态判据无法认定它是公开契约。
    """
    out: List[str] = []
    in_cont = False
    for ln in code.split("\n"):
        s = ln.lstrip()
        if in_cont or s.startswith("#"):
            out.append(" " * len(ln))
            in_cont = ln.rstrip().endswith("\\")
            continue
        in_cont = False
        out.append(ln)
    return "\n".join(out)


def match_paren(code: str, open_idx: int) -> Optional[int]:
    """返回与 `code[open_idx]`（必为 `(`）配对的 `)` 下标；配不上返回 None。"""
    depth = 0
    i = open_idx
    n = len(code)
    while i < n:
        c = code[i]
        if c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
            if depth == 0:
                return i
        i += 1
    return None


def declarator_name(stmt: Sequence[Tuple[str, int]]
                    ) -> Optional[Tuple[str, str, Optional[str]]]:
    """从语句记号尾部取声明子名称。

    返回 (末段名, 记号内的限定名, 名称前的记号)；取不到返回 None。
    名称前的记号用于判定"前面是不是一个类型"——`int x = XnFoo(1);` 里的
    `XnFoo` 前面是 `=`，不是类型，故不是声明。
    """
    i = len(stmt) - 1
    if i < 0:
        return None
    # 跳过函数名**之后**的模板实参：XnFoo<int>(...)
    if stmt[i][0] == ">":
        depth = 0
        while i >= 0:
            t = stmt[i][0]
            if t == ">":
                depth += 1
            elif t == "<":
                depth -= 1
                if depth == 0:
                    i -= 1
                    break
            i -= 1
        if i < 0:
            return None
    if not _IDENT_RE.match(stmt[i][0]):
        return None
    name = stmt[i][0]
    j = i - 1
    parts = [name]
    while (j >= 1 and stmt[j][0] == "::" and _IDENT_RE.match(stmt[j - 1][0])
           and stmt[j - 1][0] not in _CHAIN_STOP):
        parts.insert(0, stmt[j - 1][0])
        j -= 2
    prev = stmt[j][0] if j >= 0 else None
    return name, "::".join(parts), prev


def is_typeish(tok: Optional[str]) -> bool:
    """记号能否充当"类型"（函数名之前的那一段）。"""
    if tok is None:
        return False
    if tok in ("*", "&", "::", ">"):
        return True
    return bool(_IDENT_RE.match(tok)) and tok not in _CONTROL_KEYWORDS


# ── 记号扫描 ──────────────────────────────────────────────────────────────────
def scan_functions(code: str, path: str) -> List[FuncRef]:
    """扫描 C++ 记号流，返回自由函数作用域上的声明与定义。

    只认**自由函数**：类内成员函数、函数体内的局部声明、函数指针 typedef、
    宏包裹的声明一律不进结果集。
    """
    n = len(code)
    i = 0
    line = 1
    scope: List[Tuple[str, str]] = []        # (kind, name)
    ns_stack: List[str] = []
    stmt: List[Tuple[str, int]] = []          # (记号, 行号)
    ns_buf: List[str] = []
    ns_active = False
    pending_template = False
    func_depth = 0
    pending_def: Optional[FuncRef] = None
    out: List[FuncRef] = []

    def in_class() -> bool:
        return any(k == "class" for k, _ in scope)

    while i < n:
        ch = code[i]
        if ch == "\n":
            line += 1
            i += 1
            continue
        if ch.isspace():
            i += 1
            continue
        m = _TOKEN_RE.match(code, i)
        if m is None:
            i += 1
            continue
        tok = m.group(0)
        tok_line = line
        i = m.end()

        # ── 作用域开合 ────────────────────────────────────────────────────
        if tok == "{":
            if pending_def is not None:
                out.append(pending_def)
                scope.append(("func", pending_def.bare))
                func_depth += 1
            elif ns_active:
                name = "::".join(ns_buf) if ns_buf else "(anon)"
                scope.append(("namespace", name))
                ns_stack.append(name)
            elif any(t == "namespace" for t, _ in stmt):
                name = "::".join(ns_buf) if ns_buf else "(anon)"
                scope.append(("namespace", name))
                ns_stack.append(name)
            elif any(t in ("class", "struct", "union") for t, _ in stmt):
                scope.append(("class", ""))
                pending_template = False
            elif stmt and stmt[-1][0] == "extern":
                scope.append(("linkage", ""))
            else:
                scope.append(("block", ""))
            ns_active = False
            ns_buf = []
            stmt = []
            pending_def = None
            continue

        if tok == "}":
            if scope:
                kind, _ = scope.pop()
                if kind == "func":
                    func_depth -= 1
                elif kind == "namespace" and ns_stack:
                    ns_stack.pop()
            stmt = []
            pending_def = None
            ns_active = False
            continue

        if tok == ";":
            stmt = []
            pending_def = None
            ns_active = False
            ns_buf = []
            continue

        # ── 声明子 ────────────────────────────────────────────────────────
        if tok == "(":
            close = match_paren(code, i - 1)
            if close is None:
                i += 1
                continue
            after_idx = close + 1
            while after_idx < n and code[after_idx].isspace():
                after_idx += 1
            after = code[after_idx] if after_idx < n else ""
            info = declarator_name(stmt)
            if (info is not None and func_depth == 0 and not in_class()):
                bare, qual, prev = info
                is_typedef = any(t == "typedef" for t, _ in stmt)
                if (is_typeish(prev) and not is_typedef
                        and bare.startswith("Xn")):
                    # **符号身份键**：C 链接（C 链接的符号没有名字修饰，也没有
                    # 命名空间）取末段名；C++ 链接取「命名空间路径 + 末段名」。
                    # 匿名命名空间记作 `(anon)`——内部链接的辅助函数**不算**
                    # 公共符号的实现（否则 src 里的静态助手会替幽灵 API 顶罪）。
                    is_c_link = (any(k == "linkage" for k, _ in scope)
                                 or any(t == "extern" for t, _ in stmt))
                    if is_c_link:
                        qualified = bare
                    else:
                        qualified = "::".join(ns_stack + qual.split("::"))
                    if after == "{":
                        pending_def = FuncRef("def", qualified, bare, path,
                                              tok_line, pending_template)
                    elif after in (";", "=", ":"):
                        if after == ":":
                            # 构造函数初始化列表：等 '{' 出现即定义
                            pending_def = FuncRef("def", qualified, bare, path,
                                                  tok_line, pending_template)
                        else:
                            out.append(FuncRef("decl", qualified, bare, path,
                                               tok_line, pending_template))
                    pending_template = False
            stmt = []
            i = close + 1
            continue

        # ── 普通记号 ──────────────────────────────────────────────────────
        if tok == "namespace":
            ns_active = True
            ns_buf = []
        elif ns_active and (tok == "::" or _IDENT_RE.match(tok)):
            ns_buf.append(tok)
        elif tok == "template":
            pending_template = True
        stmt.append((tok, tok_line))

    return out


def scan_file(path: Path, root: Path) -> List[FuncRef]:
    """扫描一个 C++ 文件，返回其中的函数声明与定义。"""
    text = path.read_text(encoding="utf-8", errors="replace")
    code = blank_preprocessor(strip_comments_and_strings(text))
    rel = path.relative_to(root).as_posix()
    return scan_functions(code, rel)


# ── 豁免台账 ──────────────────────────────────────────────────────────────────
def load_bless(path: Path) -> Tuple[Dict[str, str], List[str]]:
    """读豁免台账 → (符号 → 理由, 坏条目列表)。

    格式五段：`GHOST | <符号> | <理由> | <登记轮次> | <负责人>`（与
    `tools/lint-bless.txt` 同形）。缺段即坏条目——不许"裸条目进得来"。
    """
    table: Dict[str, str] = {}
    bad: List[str] = []
    if not path.is_file():
        return table, bad
    for ln, raw in enumerate(path.read_text(encoding="utf-8").split("\n"), 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        parts = [p.strip() for p in s.split("|")]
        if len(parts) != 5:
            bad.append(f"{path.as_posix()}:{ln}: 豁免条目缺段（须 5 段）：{s[:60]}")
            continue
        rule, sym, reason, rnd, owner = parts
        if rule != "GHOST":
            bad.append(f"{path.as_posix()}:{ln}: 规则号须为 GHOST，实为 `{rule}`")
            continue
        if not reason or not rnd or not owner:
            bad.append(f"{path.as_posix()}:{ln}: 豁免条目缺理由/轮次/负责人")
            continue
        if sym in table:
            bad.append(f"{path.as_posix()}:{ln}: 符号 `{sym}` 重复登记")
            continue
        table[sym] = reason
    return table, bad


# ── 主判据 ────────────────────────────────────────────────────────────────────
def layer_of_header(rel: str) -> str:
    """公共头所属层（include/XN/<层>/<头>.h → <层>）。"""
    parts = rel.split("/")
    if len(parts) >= 3 and parts[0] == "include" and parts[1] == "XN":
        return parts[2]
    return "?"


def collect(root: Path) -> Tuple[List[FuncRef], List[FuncRef], List[str]]:
    """收集公共头与实现文件 → (头里的声明, 全部定义, 扫描到的文件列表)。"""
    inc = root / "include" / "XN"
    src = root / "src"
    header_paths = sorted(p for p in inc.rglob("*.h")) if inc.is_dir() else []
    source_paths = sorted(p for p in src.rglob("*.cpp")) if src.is_dir() else []
    decls: List[FuncRef] = []
    defs: List[FuncRef] = []
    files: List[str] = []
    for p in header_paths:
        refs = scan_file(p, root)
        files.append(p.relative_to(root).as_posix())
        for r in refs:
            if r.kind == "decl":
                decls.append(r)
            else:
                defs.append(r)
    for p in source_paths:
        refs = scan_file(p, root)
        files.append(p.relative_to(root).as_posix())
        for r in refs:
            if r.kind == "def":
                defs.append(r)
    return decls, defs, files


def find_ghosts(root: Path) -> Tuple[List[Dict[str, object]], Dict[str, int]]:
    """主判据：公共头有声明、src/ 无实现者 ⇒ 幽灵。返回 (违规表, 统计)。"""
    decls, defs, files = collect(root)
    stats = {
        "headers": sum(1 for f in files if f.startswith("include/")),
        "sources": sum(1 for f in files if f.startswith("src/")),
        "declared": len({d.bare for d in decls}),
        "defined": len({d.bare for d in defs}),
    }
    return ghosts_from_refs(decls, defs), stats


def ghosts_from_refs(decls: Sequence[FuncRef], defs: Sequence[FuncRef]
                     ) -> List[Dict[str, object]]:
    """由已扫描的声明/定义集合算出幽灵表。

    匹配用**符号身份键**（见扫描器里的链接性判定）：C 链接取末段名，
    C++ 链接取「命名空间路径 + 末段名」。键相等才算实现——同名不同域
    （命名空间不同、匿名命名空间内）**不算**实现。
    """
    def_keys = {d.qualified for d in defs}

    # 同一符号在多个头重复声明时，取 (路径, 行号) 字典序最靠前者
    by_symbol: Dict[str, FuncRef] = {}
    for d in sorted(decls, key=lambda r: (r.path, r.line, r.bare)):
        by_symbol.setdefault(d.bare, d)

    violations: List[Dict[str, object]] = []
    for bare in sorted(by_symbol):
        d = by_symbol[bare]
        if d.qualified in def_keys:
            continue
        layer = layer_of_header(d.path)
        violations.append({
            "rule": "GHOST",
            "symbol": bare,
            "qualified": d.qualified,
            "header": d.path,
            "line": d.line,
            "layer": layer,
            "core": layer in CORE_LAYERS,
            "is_template": d.is_template,
            "reason": "公共头有声明，src/ 中无实现者（链接期必炸：undefined reference）",
        })
    return violations


# ── 自测：合成用例验证扫描器的排除能力 ──────────────────────────────────────
# 每条用例 = (用例名, 头文本, 实现文本, 期望幽灵符号元组)。
# 用例取自本门禁必须正确排除的五类合法情形 + 两条对照（应判红的）。
SELFTEST_CASES: Tuple[Tuple[str, str, str, Tuple[str, ...]], ...] = (
    ("头内 inline / static 定义不算幽灵",
     "inline void XnInline(int x) { (void)x; }\n"
     "static void XnHelper(void) { }\n",
     "", ()),
    ("类内成员函数不进声明集",
     "struct XnHolder {\n    void XnMember(int x);\n};\n",
     "", ()),
    ("头内定义的函数模板不算幽灵",
     "template<typename T> void XnTmpl(T v) { (void)v; }\n",
     "", ()),
    ("无定义的函数模板是真幽灵",
     "template<typename T> void XnTmpl2(T v);\n",
     "", ("XnTmpl2",)),
    ("宏包裹的声明不进扫描面",
     "#define XnMacroFn(x) do { (void)(x); } while (0)\n",
     "", ()),
    ("函数指针 typedef 不是函数声明",
     "typedef void (*XnSink)(int);\n",
     "", ()),
    ("extern C 块内声明有实现则不红",
     "extern \"C\" {\nvoid XnCdecl(void);\n}\n",
     "extern \"C\" void XnCdecl(void) { }\n", ()),
    ("extern C 块内声明无实现即幽灵",
     "extern \"C\" {\nvoid XnCmiss(void);\n}\n",
     "", ("XnCmiss",)),
    ("命名空间内的声明与实现按限定名匹配",
     "namespace xn {\nvoid XnNs(void);\n}\n",
     "namespace xn {\nvoid XnNs(void) { }\n}\n", ()),
    ("同名但落在不同命名空间不算实现",
     "namespace xn {\nvoid XnNs2(void);\n}\n",
     "void XnNs2(void) { }\n", ("XnNs2",)),
    ("匿名命名空间内的同名助手不算实现",
     "void XnAnon(void);\n",
     "namespace {\nvoid XnAnon(void) { }\n}\n", ("XnAnon",)),
    ("普通声明缺实现即幽灵",
     "void XnPlain(void);\n",
     "", ("XnPlain",)),
)


def _scan_text(text: str, path: str = "<selftest>") -> List[FuncRef]:
    """扫描一段合成 C++ 文本。"""
    return scan_functions(blank_preprocessor(strip_comments_and_strings(text)),
                          path)


def _selftest_collect_group() -> list[str]:
    """**文件发现路径**（真实 `collect()`）的自测（W271 门禁覆盖面审计）。

    既有 12 组用例全部走 `_scan_text`（**单文件**扫描器）+ `ghosts_from_refs`
    （**纯比对**），**从不调用 `collect()`** ⇒ **文件发现路径**
    （`include/XN/**.h` 与 `src/**.cpp` 的枚举）**无护栏**：扫描面写错
    （如把 `src/` 写成 `source/`、或把头目录写偏）⇒ "扫到 0 个头 ⇒ 0 违规 ⇒ 绿"，
    而自测**照样绿**（双绿洞）。

    本组在**临时目录**里造一棵最小树：1 个**只有声明**的头 + 1 个**没有对应
    实现**的实现文件 ⇒ 断言 `collect()` 恰好发现 **2 个文件**，且**恰好 1 条
    幽灵**（且幽灵正是头里那个无实现的符号）。

    返回失败消息列表（空 = 全部命中预期）。
    """
    fails: list[str] = []
    with tempfile.TemporaryDirectory(prefix="xn_ghost_selftest_") as td:
        root = Path(td)
        (root / "include" / "XN" / "Core").mkdir(parents=True)
        (root / "src" / "Core").mkdir(parents=True)
        (root / "include" / "XN" / "Core" / "Ghost.h").write_text(
            "#ifndef XN_GHOST_H\n#define XN_GHOST_H\n"
            "void XnGhost_Missing(void);\n"
            "#endif\n", encoding="utf-8")
        # 实现文件里**没有** XnGhost_Missing 的实现（只有另一个符号）
        (root / "src" / "Core" / "Other.cpp").write_text(
            "void XnOther_Present(void) { }\n", encoding="utf-8")

        decls, defs, files = collect(root)
        ghosts = ghosts_from_refs(decls, defs)
        if len(files) != 2:
            fails.append(f"collect() 应恰好发现 2 个文件（1 头 + 1 实现），"
                         f"实得 {len(files)} 个：{files}")
        if len(ghosts) != 1:
            fails.append(f"应有恰好 1 条幽灵，实得 {len(ghosts)} 条："
                         f"{[g['symbol'] for g in ghosts]}")
        else:
            if ghosts[0]["symbol"] != "XnGhost_Missing":
                fails.append(f"幽灵符号应为 XnGhost_Missing，"
                             f"实得 {ghosts[0]['symbol']}")
            if ghosts[0]["header"] != "include/XN/Core/Ghost.h":
                fails.append(f"幽灵出处应为 include/XN/Core/Ghost.h，"
                             f"实得 {ghosts[0]['header']}")
        # 主判据 `find_ghosts()` 走**同一条** `collect()` 路径 ⇒ 统计必须自洽
        viol, stats = find_ghosts(root)
        if len(viol) != 1:
            fails.append(f"find_ghosts() 应报 1 条幽灵，实得 {len(viol)} 条："
                         f"{[v['symbol'] for v in viol]}")
        if stats["headers"] != 1 or stats["sources"] != 1:
            fails.append(f"统计应为 1 头 / 1 实现，实得 {stats['headers']} 头 / "
                         f"{stats['sources']} 实现")
    return fails


def selftest() -> int:
    """合成用例自测：验证扫描器对五类合法情形的排除与两条对照的判红。"""
    failed = 0
    for name, header, source, expect in SELFTEST_CASES:
        decls = [r for r in _scan_text(header) if r.kind == "decl"]
        defs = [r for r in _scan_text(header) if r.kind == "def"]
        defs += [r for r in _scan_text(source) if r.kind == "def"]
        got = tuple(sorted(v["symbol"] for v in
                           ghosts_from_refs(decls, defs)))
        if got != tuple(sorted(expect)):
            failed += 1
            print(f"[selftest] FAIL {name}: 期望 {expect}，实得 {got}")
        else:
            print(f"[selftest] ok   {name}")
    # ── rev2（W271）：**文件发现路径**（真实 `collect()`）────────────────────
    collect_fails = _selftest_collect_group()
    if collect_fails:
        failed += len(collect_fails)
        for f in collect_fails:
            print(f"[selftest] FAIL {f}")
    else:
        print("[selftest] ok   collect() 文件发现路径：恰好 2 个文件 + 恰好 1 条幽灵")
    if failed:
        print(f"[selftest] FAIL：{failed}/{len(SELFTEST_CASES) + 1} 条用例不通过")
        return 1
    print(f"[selftest] PASS：{len(SELFTEST_CASES)}/{len(SELFTEST_CASES)} 条"
          f"扫描器用例 + 1 条文件发现路径用例通过")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="幽灵 API 门禁：公共头有声明、src/ 无实现者即判红")
    ap.add_argument("--root", default=str(ROOT), help="源码根（默认仓库根）")
    ap.add_argument("--bless", default=None,
                    help="豁免台账路径（默认 <root>/tools/ghostapi-bless.txt）")
    ap.add_argument("--json", action="store_true", help="以 JSON 输出结果")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑合成用例自测（不扫描仓库）")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    root = Path(args.root).resolve()
    if not (root / "include" / "XN").is_dir():
        print(f"ERROR: 在 {root} 下找不到 include/XN（源码根不对？）", file=sys.stderr)
        return 2
    bless_path = Path(args.bless) if args.bless else root / "tools" / "ghostapi-bless.txt"
    bless, bless_bad = load_bless(bless_path)

    violations, stats = find_ghosts(root)

    # 核心层不可豁免；其余层可逐条豁免
    used: set = set()
    reported: List[Dict[str, object]] = []
    for v in violations:
        sym = str(v["symbol"])
        if v["core"]:
            v["blessed"] = False
            v["bless_reason"] = ""
            reported.append(v)
            continue
        if sym in bless:
            used.add(sym)
            v["blessed"] = True
            v["bless_reason"] = bless[sym]
            continue
        v["blessed"] = False
        v["bless_reason"] = ""
        reported.append(v)

    stale = sorted(set(bless) - used)
    for sym in stale:
        reported.append({
            "rule": "GHOST-STALE",
            "symbol": sym,
            "header": "",
            "line": 0,
            "layer": "",
            "core": False,
            "is_template": False,
            "blessed": False,
            "bless_reason": bless[sym],
            "reason": "豁免台账条目未被任何违规命中——台账只减不增，须删除",
        })
    for msg in bless_bad:
        reported.append({
            "rule": "GHOST-BLESS-BAD",
            "symbol": "",
            "header": "",
            "line": 0,
            "layer": "",
            "core": False,
            "is_template": False,
            "blessed": False,
            "bless_reason": "",
            "reason": msg,
        })

    reported.sort(key=lambda v: (str(v["rule"]), str(v["header"]),
                                 int(v["line"]), str(v["symbol"])))

    if args.json:
        print(json.dumps({
            "tool": "ghostapi",
            "root": str(root),
            "stats": stats,
            "violation_count": len(reported),
            "violations": reported,
        }, ensure_ascii=False, indent=2, sort_keys=True))
        return 1 if reported else 0

    print(f"[ghostapi] 公共头 {stats['headers']} 个 / 实现文件 "
          f"{stats['sources']} 个；声明符号 {stats['declared']} 个，"
          f"实现符号 {stats['defined']} 个")
    if not reported:
        print("[ghostapi] PASS：0 违规（无幽灵 API）")
        return 0
    for v in reported:
        loc = f"{v['header']}:{v['line']}" if v["header"] else "-"
        tag = "核心层" if v["core"] else "非核心层"
        print(f"[{v['rule']}] {loc}: {v['symbol']}（{tag}）— {v['reason']}")
    print(f"[ghostapi] FAIL：{len(reported)} 违规")
    return 1


if __name__ == "__main__":
    sys.exit(main())
