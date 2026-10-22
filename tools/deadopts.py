#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   deadopts.py
 *  模块:   tools（工程工具） / deadopts（死选项门禁）
 *  职责:   公共契约里"写了从不读"的字段与形参检出（README 门禁表"死选项"行）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **判据来源**：README 门禁表"死选项"行——"形参/选项'写了从不读'；新增即红"。
 *      判据由 README 冻结，本脚本只实现，不改判据。
 *
 *      **扫描面**：① 公共头里的选项结构体字段（`Xn*Opts` 族与其它公共结构体）；
 *      ② 公共函数形参。两面都只在**实现侧**找"读"。
 *
 *      **命中归属靠类型推断而非名字**：`stepDown` 这类字段名在 8 个不同的
 *      opts 里同名不同义，按名字搜会把 Contour 的读算成摆线族的读。故每处
 *      成员访问都按**访问者的声明类型**归属到具体结构体；归属不出来的访问
 *      一律按"读过"处理（宁可漏报，不误报）。
 *
 *      **结构体先分"输入契约 / 输出契约"**：输出契约（结构性出参）的字段由
 *      实现回填、由调用方读取，在 src/ 里"从不读"是**正常的**——按 §白名单
 *      类别 OUT 免；输入契约（`const X*` 入参）的字段从不读才是真缺陷。
 *      分类依据是公共函数签名里该结构体只以非 const 指针出现还是也以 const
 *      出现，不靠命名猜。
 *
 *      **"读"的判据是表达式上下文**：赋值左侧（`x.f = v`）算写不算读；
 *      其余（比较、算术、取址、传参、返回）都算读。`offsetof(S, f)` 记为
 *      **绑定**——字段被绑到参数键上，但值仍无人读。
 *
 *      **诚实桩不算死选项**：实现体含 `XN_NOT_IMPLEMENTED` 的入口是**未实现**
 *      （AGENTS.md §3.4），不是"写了从不读"，故单列一档统计，不判红。
 *
 *      **白名单四类**（tools/deadopts-bless.txt，六段格式，与 lint-bless 同形）：
 *      `DEADOPT | <项路径> | <类别> | <理由> | <轮次> | <负责人>`——类别取
 *      SER 仅用于序列化/反序列化（逐字段编解码，ADR-11）／OVF 仅用于
 *      `XN_OVERFLOW` 写出需求数／OUT 仅用于回填出参（结构性出参）／
 *      RSV 纯预留或对齐字段。RSV 类由**命名约定**（`pad*` / `reserved*`）机械
 *      免登记——那是命名层面的既成事实，不是逐项判断；其余三类须逐条登记。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/json/os/re/sys/pathlib）
 *          + 本目录 ghostapi.py 的 C++ 扫描器（注释/字符串剥离、预处理置空）
 *  导出:   CLI：deadopts.py [--root <源码根>] [--bless <台账>] [--json] [--selftest]
 *  不变量: 归属不出的成员访问一律按"读过"处理；诚实桩入口不判红；
 *          豁免台账不得有未命中的条目；输出顺序按（规则, 路径, 行号, 符号）稳定
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（门禁工具组：补齐 README 已登记未实现的死选项门禁）
==============================================================================
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Set, Tuple

try:
    from ghostapi import blank_preprocessor, strip_comments_and_strings
except ImportError:                                  # pragma: no cover
    print("ERROR: deadopts.py 依赖同目录的 ghostapi.py（文本剥离器真值源）。"
          "请确认 tools/ 下两个文件都在，并以 `python tools/deadopts.py` 运行"
          "（脚本目录须在 sys.path 上）。", file=sys.stderr)
    raise

ROOT = Path(__file__).resolve().parent.parent

# 结构性预留/对齐字段的命名约定（RSV 类机械免登记）
RE_RESERVED = re.compile(r"^(pad|reserved)\d*$")

# 公共结构体：`typedef struct [XnName] { ... } [Alias];`
RE_STRUCT_OPEN = re.compile(
    r"^\s*typedef\s+struct\s+(?:Xn[A-Za-z0-9_]+\s*)?\{")
RE_STRUCT_CLOSE = re.compile(r"^\s*\}\s*(Xn[A-Za-z0-9_]*)?\s*;")
# 公共结构体字段声明行（尾部 `///<` 说明先行剥掉）
RE_FIELD = re.compile(
    r"^\s*(?:const\s+)?(?P<type>[A-Za-z_][A-Za-z0-9_]*(?:\s*<[^>]*>)?)\s*[*&]?\s*"
    r"(?P<name>[A-Za-z_][A-Za-z0-9_]*)\s*(?:\[[^\]]*\])?"
    r"(?:\s*:\s*\d+\s*)?;")
# 类型别名：`typedef XnTrochoidOpts XnHsmOpts;`
RE_ALIAS = re.compile(r"^\s*typedef\s+(Xn[A-Za-z0-9_]+)\s+(Xn[A-Za-z0-9_]+)\s*;")
# 变量/形参声明 → 变量名到类型名
RE_VARDECL = re.compile(
    r"\b(?:const\s+)?\b(Xn[A-Za-z0-9_]+)\s*[*&]{0,2}\s*"
    r"([A-Za-z_][A-Za-z0-9_]*)\s*(?=[=;,)\[])")
# 公共函数声明（返回类型 + 名字 + 形参表）
RE_FUNCDECL = re.compile(
    r"^[ \t]*(?:extern\s+\"C\"\s+)?"
    r"(?P<ret>[A-Za-z_][A-Za-z0-9_]*\s*[*&]?)\s+"
    r"(?P<name>Xn[A-Za-z0-9_]+)\s*\((?P<args>[^;{}]*)\)\s*;", re.M)
# 成员访问：基标识符 + 若干级 `.name` / `->name`
RE_CHAIN = re.compile(
    r"\b(?P<base>[A-Za-z_][A-Za-z0-9_]*)"
    r"(?P<chain>(?:\s*(?:\.|->)\s*[A-Za-z_][A-Za-z0-9_]*)+)")
# 链式访问的一级
RE_STEP = re.compile(r"(\.|->)\s*([A-Za-z_][A-Za-z0-9_]*)")
# 整结构体拷贝：`dst = *src;` / `*dst = *src;`
RE_STRCOPY = re.compile(r"=\s*\*\s*(?P<src>[A-Za-z_][A-Za-z0-9_]*)\s*;")
# 整结构体拷贝：`memcpy(dst, src, sizeof(T))`
RE_MEMCPY = re.compile(
    r"\bmemcpy\s*\([^;]*?sizeof\s*\(\s*(?P<type>[A-Za-z_][A-Za-z0-9_]*)\s*\)")
RE_OFFSETOF = re.compile(r"offsetof\s*\(\s*(?P<struct>Xn[A-Za-z0-9_]+)\s*,"
                          r"\s*(?P<field>[A-Za-z_][A-Za-z0-9_]*)\s*\)")
RE_IDENT = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")


class Field:
    """公共结构体的一个字段。"""

    __slots__ = ("name", "owner", "path", "line", "decl", "ftype")

    def __init__(self, name: str, owner: str, path: str, line: int,
                 decl: str, ftype: str = "") -> None:
        self.name = name
        self.owner = owner
        self.path = path
        self.line = line
        self.decl = decl
        self.ftype = ftype          # 字段的类型名（用于链式访问的类型解析）


class Struct:
    """公共结构体。"""

    __slots__ = ("name", "path", "line", "fields", "kind")

    def __init__(self, name: str, path: str, line: int) -> None:
        self.name = name
        self.path = path
        self.line = line
        self.fields: List[Field] = []
        self.kind = "NONE"          # IN / OUT / MIXED / NONE


class FuncDecl:
    """公共函数声明。"""

    __slots__ = ("name", "path", "line", "params")

    def __init__(self, name: str, path: str, line: int,
                 params: List[Tuple[str, str, bool]]) -> None:
        self.name = name
        self.path = path
        self.line = line
        self.params = params          # [(类型名, 形参名, 是否 const)]


# ── 公共头解析 ────────────────────────────────────────────────────────────────
def parse_headers(root: Path) -> Tuple[List[Struct], List[FuncDecl],
                                       Dict[str, str]]:
    """解析公共头 → (结构体表, 公共函数声明表, 类型别名表)。"""
    inc = root / "include" / "XN"
    structs: Dict[str, Struct] = {}
    funcs: List[FuncDecl] = []
    aliases: Dict[str, str] = {}
    for h in sorted(inc.rglob("*.h")):
        rel = h.relative_to(root).as_posix()
        lines = h.read_text(encoding="utf-8", errors="replace").split("\n")
        i = 0
        while i < len(lines):
            ln = lines[i]
            m = RE_ALIAS.match(ln)
            if m:
                aliases[m.group(2)] = m.group(1)
            if RE_STRUCT_OPEN.match(ln):
                name = ""
                start = i + 1
                i += 1
                body: List[Tuple[int, str]] = []
                while i < len(lines) and not RE_STRUCT_CLOSE.match(lines[i]):
                    body.append((i + 1, lines[i]))
                    i += 1
                cm = RE_STRUCT_CLOSE.match(lines[i]) if i < len(lines) else None
                alias = cm.group(1) if cm else ""
                if not name:
                    name = alias
                if name:
                    st = Struct(name, rel, start)
                    for bno, bl in body:
                        decl = bl.split("///<")[0].rstrip()
                        if not decl.strip() or "(" in decl:
                            continue          # 函数指针成员不是字段
                        fm = RE_FIELD.match(decl)
                        if fm:
                            st.fields.append(Field(fm.group("name"), name, rel,
                                                   bno, decl.strip(),
                                                   fm.group("type")))
                    structs[name] = st
                    if alias and alias != name:
                        aliases[alias] = name
            i += 1
        # 公共函数声明
        text = "\n".join(lines)
        code = strip_comments_and_strings(text)
        for m in RE_FUNCDECL.finditer(code):
            fname = m.group("name")
            lineno = code[:m.start("name")].count("\n") + 1
            params = parse_params(m.group("args"))
            funcs.append(FuncDecl(fname, rel, lineno, params))
    return list(structs.values()), funcs, aliases


def parse_params(args: str) -> List[Tuple[str, str, bool]]:
    """解析形参表 → [(类型名, 形参名, 是否 const)]（`void` 单独成表返回空）。

    `const` 只认 `const X` 形态（`const X* p` 是只读入参；`X* const p` 是
    常量指针，指向的目标仍可写，不算只读入参）。
    """
    out: List[Tuple[str, str, bool]] = []
    for p in split_top_level(args):
        s = p.strip()
        if not s or s == "void":
            continue
        toks = re.findall(r"[A-Za-z_][A-Za-z0-9_]*", s)
        if not toks:
            continue
        pname = toks[-1]
        if pname in ("const", "int", "char", "void", "double", "float",
                     "unsigned", "long", "short", "bool"):
            continue
        tm = re.search(r"\b(Xn[A-Za-z0-9_]+)\b", s)
        ptype = tm.group(1) if tm else toks[0]
        is_const = bool(re.search(r"\bconst\s+" + re.escape(ptype) + r"\b", s))
        out.append((ptype, pname, is_const))
    return out


def classify_structs(structs: Sequence[Struct], funcs: Sequence[FuncDecl],
                     aliases: Dict[str, str]) -> None:
    """按公共函数签名把结构体分成 IN / OUT / MIXED / NONE。

    IN：只以 `const X*` / `const X&` 出现（调用方给实现读）⇒ 字段应被读。
    OUT：只以非 const `X*` 出现（实现回填给调用方）⇒ 字段"从不读"是正常的。
    MIXED：两者都有 ⇒ 逐字段判，字段级证据说话。
    """
    const_use: Set[str] = set()
    mut_use: Set[str] = set()
    for f in funcs:
        for ptype, _pname, is_const in f.params:
            if is_const:
                const_use.add(ptype)
            else:
                mut_use.add(ptype)
    for st in structs:
        names = {st.name}
        for a, b in aliases.items():
            if b == st.name:
                names.add(a)
        c = bool(names & const_use)
        m = bool(names & mut_use)
        if c and m:
            st.kind = "MIXED"
        elif c:
            st.kind = "IN"
        elif m:
            st.kind = "OUT"
        else:
            st.kind = "NONE"
    # 只有"被当作只读入参传进公共入口"的结构体才是**选项结构体**——
    # 字段本就该被实现读。其余结构体是数据记录（序列化载荷、变体记录），
    # 不在本门禁的字段扫描面内。
    for st in structs:
        st.kind = "OPTS" if st.kind in ("IN", "MIXED") else st.kind


# ── 实现侧扫描 ────────────────────────────────────────────────────────────────
class Hit:
    """一处成员访问。"""

    __slots__ = ("path", "line", "kind", "owner")

    def __init__(self, path: str, line: int, kind: str, owner: str) -> None:
        self.path = path
        self.line = line
        self.kind = kind          # READ / WRITE / BIND
        self.owner = owner        # 归属的结构体名（"" = 未知）

    def loc(self) -> str:
        return f"{self.path}:{self.line}"


def read_uses(text: str, ftypes: Dict[str, Dict[str, str]]
              ) -> Dict[str, List[Hit]]:
    """扫一份实现文件，返回 {字段名: [命中]}。

    命中按**访问链的类型解析**归属到结构体：`ctx->quota.maxPartitions` 的
    末级字段属于 `XnStoreQuota`（`quota` 成员的类型），不是 `XnContext`。
    解析不出来（`owner == ""`）的访问在判定时按"读过"处理。
    """
    code = blank_preprocessor(strip_comments_and_strings(text))
    varmap: Dict[str, str] = {}
    for m in RE_VARDECL.finditer(code):
        varmap.setdefault(m.group(2), m.group(1))

    hits: Dict[str, List[Hit]] = {}

    def add(fname: str, kind: str, owner: str, lineno: int) -> None:
        hits.setdefault(fname, []).append(Hit("", lineno, kind, owner))

    covered: List[Tuple[int, int]] = []
    for m in RE_CHAIN.finditer(code):
        base = m.group("base")
        steps = RE_STEP.findall(m.group("chain"))
        if not steps:
            continue
        covered.append((m.start(), m.end()))
        cur = varmap.get(base, "")
        owner = ""
        for _arrow, acc in steps:
            if cur and cur in ftypes and acc in ftypes[cur]:
                owner = cur
                cur = ftypes[cur][acc]
            else:
                owner = ""
                cur = ""
                break
        fname = steps[-1][1]
        rest = code[m.end():]
        kind = "WRITE" if re.match(r"\s*=(?!=)", rest) else "READ"
        add(fname, kind, owner, code[:m.start()].count("\n") + 1)

    # 链式访问没覆盖到的裸字段访问（如 `arr[i].f`、`fn().f`）：归属推不出，
    # 按"读过"处理（宁可漏报，不误报）。
    for m in re.finditer(r"\.\s*([A-Za-z_][A-Za-z0-9_]*)\b", code):
        if any(s <= m.start() < e for s, e in covered):
            continue
        add(m.group(1), "READ", "", code[:m.start()].count("\n") + 1)

    # 整结构体拷贝：源结构的**全部字段**都被读过
    for m in RE_STRCOPY.finditer(code):
        styp = varmap.get(m.group("src"), "")
        if styp and styp in ftypes:
            for fname in ftypes[styp]:
                add(fname, "READ", styp, code[:m.start()].count("\n") + 1)
    for m in RE_MEMCPY.finditer(code):
        styp = m.group("type")
        if styp in ftypes:
            for fname in ftypes[styp]:
                add(fname, "READ", styp, code[:m.start()].count("\n") + 1)

    for m in RE_OFFSETOF.finditer(code):
        lineno = code[:m.start()].count("\n") + 1
        add(m.group("field"), "BIND", m.group("struct"), lineno)
    return hits


def scan_sources(root: Path, ftypes: Optional[Dict[str, Dict[str, str]]] = None
                 ) -> Dict[str, Tuple[str, Dict[str, List[Hit]]]]:
    """扫全部实现文件 → {相对路径: (文本, 命中表)}。

    `ftypes` 是结构体的字段类型表（供访问链的类型解析用）。**可省**：省略时
    退化为"只按名字归属"，归属不出的访问按"读过"处理——宁可漏报，不误报。
    两种调用都合法，省略参数不应成为调用方的负担。
    """
    src = root / "src"
    out: Dict[str, Tuple[str, Dict[str, List[Hit]]]] = {}
    if not src.is_dir():
        return out
    for p in sorted(src.rglob("*.cpp")):
        rel = p.relative_to(root).as_posix()
        text = p.read_text(encoding="utf-8", errors="replace")
        out[rel] = (text, read_uses(text, ftypes or {}))
    return out


def field_type_map(structs: Sequence[Struct]) -> Dict[str, Dict[str, str]]:
    """结构体 → {字段名: 字段类型名}（供访问链的类型解析用）。"""
    out: Dict[str, Dict[str, str]] = {}
    for st in structs:
        out[st.name] = {f.name: f.ftype for f in st.fields}
    return out


# ── 形参分析 ──────────────────────────────────────────────────────────────────
def split_top_level(text: str, sep: str = ",") -> List[str]:
    """按顶层分隔符切分（括号/尖括号/方括号内不切）。"""
    parts: List[str] = []
    depth = 0
    cur = ""
    for ch in text:
        if ch in "(<[":
            depth += 1
        elif ch in ")>]":
            depth -= 1
        if ch == sep and depth == 0:
            parts.append(cur)
            cur = ""
        else:
            cur += ch
    parts.append(cur)
    return parts


def find_definition(text: str, name: str) -> Optional[Tuple[List[str], str, int]]:
    """在实现文本里找同名定义 → (形参名表, 函数体文本, 定义行号)；找不到 None。"""
    code = blank_preprocessor(strip_comments_and_strings(text))
    for m in re.finditer(r"\b" + re.escape(name) + r"\s*\(", code):
        open_idx = m.end() - 1
        depth = 0
        i = open_idx
        while i < len(code):
            if code[i] == "(":
                depth += 1
            elif code[i] == ")":
                depth -= 1
                if depth == 0:
                    break
            i += 1
        if i >= len(code):
            continue
        arglist = code[open_idx + 1:i]
        j = i + 1
        while j < len(code) and code[j].isspace():
            j += 1
        if j >= len(code) or code[j] != "{":
            continue                    # 不是定义（是声明或调用）
        # 提取函数体
        depth = 0
        k = j
        while k < len(code):
            if code[k] == "{":
                depth += 1
            elif code[k] == "}":
                depth -= 1
                if depth == 0:
                    break
            k += 1
        body = code[j:k + 1] if k < len(code) else code[j:]
        pnames: List[str] = []
        for part in split_top_level(arglist):
            s = part.strip()
            if not s or s == "void":
                continue
            toks = re.findall(r"[A-Za-z_][A-Za-z0-9_]*", s)
            if toks:
                pnames.append(toks[-1])
        def_line = code[:m.start()].count("\n") + 1
        return pnames, body, def_line
    return None


def param_usage(body: str, pname: str) -> Tuple[int, int, List[int]]:
    """形参在函数体里的用法 → (读次数, 写次数, 命中行号)。

    判定：记号后面紧跟 `=`（且不是 `==`）⇒ 写；其余 ⇒ 读。
    **`(void)param;` 不算读**——那是"明确忽略此参"的惯用写法，读它等于
    没读；把 `(void)opts;` 当成读过，死选项就永远抓不出来。
    """
    reads = 0
    writes = 0
    lines: List[int] = []
    for m in re.finditer(r"\b" + re.escape(pname) + r"\b", body):
        pre = body[:m.start()]
        if re.search(r"\(\s*void\s*\)\s*$", pre):
            continue                      # (void)param; —— 明确忽略
        rest = body[m.end():]
        lineno = body[:m.start()].count("\n") + 1
        if re.match(r"\s*=(?!=)", rest):
            writes += 1
        else:
            reads += 1
        lines.append(lineno)
    return reads, writes, lines


# ── 豁免台账 ──────────────────────────────────────────────────────────────────
def load_bless(path: Path) -> Tuple[Dict[str, str], List[str]]:
    """读豁免台账 → (项路径 → 类别|理由, 坏条目列表)。

    格式六段：`DEADOPT | <项路径> | <类别> | <理由> | <轮次> | <负责人>`。
    类别取 SER / OVF / OUT / RSV 四者之一。缺段即坏条目——不许"裸条目进得来"。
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
        if len(parts) != 6:
            bad.append(f"{path.as_posix()}:{ln}: 豁免条目缺段（须 6 段）：{s[:60]}")
            continue
        rule, item, cat, reason, rnd, owner = parts
        if rule != "DEADOPT":
            bad.append(f"{path.as_posix()}:{ln}: 规则号须为 DEADOPT，实为 `{rule}`")
            continue
        if cat not in ("SER", "OVF", "OUT", "RSV"):
            bad.append(f"{path.as_posix()}:{ln}: 类别须为 SER/OVF/OUT/RSV，"
                       f"实为 `{cat}`")
            continue
        if not reason or not rnd or not owner:
            bad.append(f"{path.as_posix()}:{ln}: 豁免条目缺理由/轮次/负责人")
            continue
        if item in table:
            bad.append(f"{path.as_posix()}:{ln}: 项 `{item}` 重复登记")
            continue
        table[item] = f"{cat}|{reason}"
    return table, bad


# ── 主判据 ────────────────────────────────────────────────────────────────────
def analyze(root: Path) -> Tuple[List[Dict[str, object]], Dict[str, int]]:
    """主判据：返回 (违规表, 统计)。"""
    structs, funcs, aliases = classify_and_collect(root)
    sources = scan_sources(root, field_type_map(structs))

    # 字段名 → 各结构体的命中；归属为空（类型推不出）的命中按"读过"处理
    field_hits: Dict[Tuple[str, str], List[Hit]] = {}
    field_any_read: Dict[Tuple[str, str], bool] = {}
    for rel, (_text, hits) in sources.items():
        for fname, hs in hits.items():
            for h in hs:
                h.path = rel
                owners = {h.owner} if h.owner else set()
                if h.owner == "":
                    # 归属不出来：对所有同名结构体都算"读过"（宁可漏报）
                    for st in structs:
                        if any(f.name == fname for f in st.fields):
                            owners.add(st.name)
                for o in owners:
                    key = (o, fname)
                    field_hits.setdefault(key, []).append(h)
                    if h.kind == "READ":
                        field_any_read[key] = True

    violations: List[Dict[str, object]] = []
    stats = {"structs": len(structs), "opts_structs": 0, "fields": 0,
             "funcs": len(funcs), "stubs": 0, "params": 0, "pending": 0}

    # ── 公共函数的定义与桩判定 ────────────────────────────────────────────
    # `const X*` 入参的公共入口 = 选项结构体的消费方；消费方若是**诚实桩**
    # （实现体含 XN_NOT_IMPLEMENTED），字段"从不读"是**未实现**而非死选项。
    defs: Dict[str, Tuple[str, List[str], str, int, bool]] = {}
    for fn in funcs:
        for rel, (text, _hits) in sources.items():
            got = find_definition(text, fn.name)
            if got is not None:
                pnames, body, def_line = got
                defs[fn.name] = (rel, pnames, body,
                                 "XN_NOT_IMPLEMENTED" in body, def_line)
                break

    consumers: Dict[str, List[str]] = {}
    for fn in funcs:
        for ptype, _pname, is_const in fn.params:
            if is_const:
                consumers.setdefault(ptype, []).append(fn.name)

    # ── 判据 A：死字段 ────────────────────────────────────────────────────
    for st in sorted(structs, key=lambda s: (s.path, s.line, s.name)):
        if st.kind != "OPTS":
            continue
        stats["opts_structs"] += 1
        cnames = consumers.get(st.name, [])
        for a, b in aliases.items():
            if b == st.name:
                cnames = cnames + consumers.get(a, [])
        all_stub = bool(cnames) and all(
            defs.get(cn, ("", [], "", False))[3] for cn in cnames)
        for f in st.fields:
            stats["fields"] += 1
            key = (st.name, f.name)
            hs = field_hits.get(key, [])
            reads = [h for h in hs if h.kind == "READ"]
            if reads:
                continue
            # RSV 类（命名约定的预留/对齐字段）机械免登记
            if RE_RESERVED.match(f.name):
                continue
            if all_stub:
                stats["pending"] += 1
                continue
            ev = "; ".join(f"{h.kind}@{h.loc()}" for h in sorted(
                hs, key=lambda h: (h.path, h.line))[:4])
            violations.append({
                "rule": "DEADOPT-FIELD",
                "item": f"{st.name}.{f.name}",
                "symbol": f.name,
                "owner": st.name,
                "path": f.path,
                "line": f.line,
                "kind": st.kind,
                "evidence": ev or "实现中无任何引用",
                "reason": "公共契约字段在实现中从未被读（只写不读 / 完全未引用）",
            })

    # ── 判据 B：死形参 ────────────────────────────────────────────────────
    for fn in sorted(funcs, key=lambda f: (f.path, f.line, f.name)):
        got = defs.get(fn.name)
        if got is None:
            continue
        rel, pnames, body, is_stub, def_line = got
        for idx, pname in enumerate(pnames):
            stats["params"] += 1
            reads, writes, lines = param_usage(body, pname)
            if reads:
                continue
            cname = fn.params[idx][1] if idx < len(fn.params) else pname
            item = f"{fn.name}({cname})"
            if is_stub:
                stats["stubs"] += 1
                continue
            if writes:
                kind = "只写不读（结构性出参）"
                rule = "DEADOPT-PARAM-OUT"
            else:
                kind = "完全未使用"
                rule = "DEADOPT-PARAM"
            violations.append({
                "rule": rule,
                "item": item,
                "symbol": pname,
                "owner": fn.name,
                "path": rel,
                "line": lines[0] if lines else def_line,
                "kind": kind,
                "evidence": f"写 {writes} 次 / 读 0 次",
                "reason": f"公共函数形参 `{cname}` 在实现体中从未被读",
            })
    return violations, stats


def classify_and_collect(root: Path) -> Tuple[List[Struct], List[FuncDecl],
                                              Dict[str, str]]:
    """解析公共头并给结构体分类。"""
    structs, funcs, aliases = parse_headers(root)
    classify_structs(structs, funcs, aliases)
    return structs, funcs, aliases


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="死选项门禁：公共契约里写了从不读的字段与形参")
    ap.add_argument("--root", default=str(ROOT), help="源码根（默认仓库根）")
    ap.add_argument("--bless", default=None,
                    help="豁免台账路径（默认 <root>/tools/deadopts-bless.txt）")
    ap.add_argument("--json", action="store_true", help="以 JSON 输出结果")
    ap.add_argument("--selftest", action="store_true", help="只跑合成用例自测")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    root = Path(args.root).resolve()
    if not (root / "include" / "XN").is_dir():
        print(f"ERROR: 在 {root} 下找不到 include/XN（源码根不对？）", file=sys.stderr)
        return 2
    bless_path = Path(args.bless) if args.bless else root / "tools" / "deadopts-bless.txt"
    bless, bless_bad = load_bless(bless_path)

    violations, stats = analyze(root)

    used: Set[str] = set()
    reported: List[Dict[str, object]] = []
    for v in violations:
        item = str(v["item"])
        if item in bless:
            used.add(item)
            cat, reason = bless[item].split("|", 1)
            v["blessed"] = True
            v["bless_category"] = cat
            v["bless_reason"] = reason
            continue
        v["blessed"] = False
        v["bless_category"] = ""
        v["bless_reason"] = ""
        reported.append(v)

    for item in sorted(set(bless) - used):
        reported.append({
            "rule": "DEADOPT-STALE",
            "item": item,
            "symbol": item,
            "owner": "",
            "path": "",
            "line": 0,
            "kind": "",
            "evidence": "",
            "reason": "豁免台账条目未被任何违规命中——台账只减不增，须删除",
        })
    for msg in bless_bad:
        reported.append({
            "rule": "DEADOPT-BLESS-BAD",
            "item": "",
            "symbol": "",
            "owner": "",
            "path": "",
            "line": 0,
            "kind": "",
            "evidence": "",
            "reason": msg,
        })

    reported.sort(key=lambda v: (str(v["rule"]), str(v["path"]),
                                 int(v["line"]), str(v["item"])))

    if args.json:
        print(json.dumps({
            "tool": "deadopts",
            "root": str(root),
            "stats": stats,
            "violation_count": len(reported),
            "violations": reported,
        }, ensure_ascii=False, indent=2, sort_keys=True))
        return 1 if reported else 0

    print(f"[deadopts] 公共结构体 {stats['structs']} 个 / 字段 {stats['fields']} 个；"
          f"公共函数 {stats['funcs']} 个 / 形参 {stats['params']} 个"
          f"（诚实桩入口 {stats['stubs']} 个形参不计）")
    if not reported:
        print("[deadopts] PASS：0 违规（无死选项）")
        return 0
    for v in reported:
        loc = f"{v['path']}:{v['line']}" if v["path"] else "-"
        print(f"[{v['rule']}] {loc}: {v['item']}（{v['kind']}）— {v['reason']}"
              + (f"；证据：{v['evidence']}" if v["evidence"] else ""))
    print(f"[deadopts] FAIL：{len(reported)} 违规")
    return 1


# ── 自测 ──────────────────────────────────────────────────────────────────────
SELFTEST_HEADER = """
typedef struct XnDemoOpts {
    int32_t structSize;
    double  used;
    double  unused;
    int32_t pad0;
} XnDemoOpts;

void XnDemo_DefaultOpts(XnDemoOpts* opts);
XnStatus XnDemo_Apply(const XnDemoOpts* opts, XnDemoOut* out);
"""

SELFTEST_SOURCE = """
void XnDemo_DefaultOpts(XnDemoOpts* opts)
{
    opts->structSize = 16;
    opts->used = 1.0;
    opts->unused = 2.0;
    opts->pad0 = 0;
}

XnStatus XnDemo_Apply(const XnDemoOpts* opts, XnDemoOut* out)
{
    if (opts->structSize != 16) {
        return XN_BAD_PARAM;
    }
    if (opts->used > 0.0) {
        out->n = 1;
    }
    return XN_OK;
}
"""
# ⚠️ **夹具里 `structSize` 必须被读**（rev2，2026-10-22，D-215）：原夹具让
#   `XnDemo_Apply` 从不读 `opts->structSize` ⇒ 按本工具自己的判据
#   （只写不读 ＝ 死选项）它**就是**一条死选项 ⇒ 实得
#   `['XnDemoOpts.structSize', 'XnDemoOpts.unused']` ≠ 期望的 `['XnDemoOpts.unused']`
#   ⇒ **自测长期红着**（而本仓的门禁复验只跑工具本体、**不跑自测** ⇒ 没人看见）。
#   ⇒ 处置：**改夹具，不改判据**。真实世界里版本化结构的 `structSize` 必被消费者
#   读取与校验，**原夹具不真实**；若改为"把 `structSize` 写进期望列表"，等于给
#   `structSize` 开豁免 ⇒ 会**削弱**本工具在真实仓里的判据（`structSize` 真没人读时
#   就该判红）。⇒ 现在的夹具：三个字段各司其职 —— `used` 读、`unused` 只写
#   （**唯一的期望违规**）、`structSize` 读、`pad0` 由命名约定豁免（RSV）。


def selftest() -> int:
    """合成用例自测：验证"只写不读 / 完全未引用 / 归属推断"三件事。"""
    import tempfile

    with tempfile.TemporaryDirectory() as td:
        base = Path(td)
        (base / "include" / "XN" / "Demo").mkdir(parents=True)
        (base / "src").mkdir(parents=True)
        (base / "include" / "XN" / "Demo" / "Demo.h").write_text(
            SELFTEST_HEADER, encoding="utf-8")
        (base / "src" / "Demo.cpp").write_text(SELFTEST_SOURCE, encoding="utf-8")
        violations, _stats = analyze(base)
        items = sorted(str(v["item"]) for v in violations)
    expect = ["XnDemoOpts.unused"]
    if items != expect:
        print(f"[selftest] FAIL 期望 {expect}，实得 {items}")
        return 1
    print("[selftest] PASS：只写不读的字段被检出，读过的字段与 pad 字段不误报")
    return 0


if __name__ == "__main__":
    sys.exit(main())
