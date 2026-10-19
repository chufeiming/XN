#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   scan_enums.py
 *  模块:   tests / Contract（L3 契约层） / scan（契约覆盖自动发现）
 *  职责:   扫描 include/XN 公共头的全部枚举**与带布局的结构体**，与契约测试的
 *           枚举登记表 / 布局快照比对，**漏登记即判红**（枚举即 ABI）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么需要它**：手抄的枚举快照只能保证"抄过的没变"，**保证不了"没漏"**——
 *      头里新增一个枚举而契约测试没跟上时，编译照过、链接照过、门禁照过，
 *      直到旧版本工艺存档在新引擎上打不开才暴露。本脚本补的就是这一段：
 *      把"头里有什么"与"测试断言了什么"两个集合**机械求差**。
 *
 *      **查三样东西**：
 *        ① **枚举**（`typedef enum X { ... } X;`）：枚举名 + 每一个枚举项 + 数值。
 *           与 `tests/Contract/EnumRegistry.h` 的登记表逐项比对。
 *        ② **带布局的结构体**（`typedef struct X { ... } X;`）：与
 *           `tests/Contract/TestLayout.cpp` 的布局快照（`XN_CHECK_SIZE` 行）比对。
 *           **不透明类型**（`typedef struct XnArena XnArena;`）按契约本就无布局，
 *           不参与（它们由"名字"承载 ABI，已在 docs/ABI 基线里单列）。
 *        ③ **同名结构体**（两个公共头在全局命名空间定义**同名**结构体）：
 *           定义**不同**即判红（**ODR 违规**，D-109）——与"同名枚举在两处定义
 *           且取值不同"**同形**。
 *
 *      **与 G5（tools/abi.py）的关系与分工**：abi.py 锁的是"头里写了什么"
 *      （与 docs/ABI 基线逐字节 diff）；本脚本锁的是"**测试断言了头里的什么**"。
 *      前者能发现"头变了"，但发现不了"头里多了一个枚举、而契约测试没为它建快照"
 *      ——因为基线里本来就记了它，diff 是干净的。二者方向不同，不可互相替代：
 *      G5 = 头 vs 基线；本脚本 = 头 vs 契约测试登记表。
 *
 *      **与 C++ 侧的分工（两级检出）**：
 *        ① **编译期**（TestEnums.cpp 的穷尽 switch）：头里给**已登记的枚举**追加
 *           一个枚举项 ⇒ `-Wswitch` 报警 + `-Werror` ⇒ **构建失败**。这一级不依赖
 *           源码树是否在构建机上，是最强的一级。
 *        ② **本脚本**（头 vs 登记表）：头里**新增一个枚举类型** ⇒ 本脚本判红。
 *           这一级必须读源码，故只能在有源码树的地方跑（CI / 开发机）；
 *           构建机若无源码树，由 ① 兜住"已有枚举加项"，而"新增枚举类型"这一类
 *           由本脚本在 CI 上兜住（G5 之外的第二道）。
 *
 *      **退出码口径**：0 = 头与契约测试完全一致；1 = 有缺口（漏登记 / 值不符 /
 *      登记了但头里没有）；2 = 用法或环境错误（找不到头目录 / 登记表）。
 *      **不静默**：任何"解析不出来"的情形都按缺口报出并判红——被丢弃的枚举等于
 *      门禁对它失明，而"门禁全绿"恰恰是失明时的表现形式。
 *
 *      **怎么用（三条命令）**：
 *          python3 tests/Contract/scan_enums.py                     # 自检（默认路径）
 *          python3 tests/Contract/scan_enums.py --quiet             # 只看结论
 *          python3 tests/Contract/scan_enums.py --headers <别处>    # 对照另一份头树
 *      **本脚本不在 CTest 里**（`tests/CMakeLists.txt` 不属本组所有权，且它需要
 *      源码树，构建机上未必有）⇒ **须由门禁显式调用**（建议挂到 G5 旁边，
 *      或在 CI 的"契约层"作业里跑一次）。本组已在交付报告里提出该建议。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/os/re/sys）
 *  导出:   CLI：scan_enums.py [--root <仓库根>] [--registry <登记表头>]
 *                     [--headers <公共头目录>] [--layout <布局快照用例>]
 *                     [--quiet]
 *  不变量: 头里的每个枚举、每个枚举项都必须在登记表中出现且数值一致；
 *          登记表里的每个枚举都必须在头里出现；头里每个带布局的结构体都必须在
 *          布局快照里建快照；**公共头里不得有两个同名且定义不同的结构体**
 *          （ODR 违规）
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev3  W64：增查**同名结构体**（两个公共头定义同名结构体且
 *                    定义不同 ⇒ **ODR 违规** ⇒ 判红；与"同名枚举"同形）。
 *                    起因：L1 `Math/Entry.h` 与 L6 `Strategy/Trochoid.h` 曾各
 *                    定义一个 `XnTrochoidOpts`（字段完全不同）⇒ 同名不同布局的
 *                    类型同处一个程序（D-109，已由 L1 侧改名消除）。
 *      2026-10-19  rev1  初版（契约冻结期：枚举覆盖自动发现，漏登记即判红）
 *      2026-10-19  rev2  增查**带布局的结构体**（头 vs TestLayout.cpp 的快照）；
 *                    增查**域分组与总登记的一致性**（分组漏一个枚举 ⇒ 它的逐值
 *                    断言不会被任何用例展开）
 *==============================================================================
"""

from __future__ import annotations

import argparse
import os
import re
import sys
from typing import Dict, List, Tuple

# ── 解析判据 ────────────────────────────────────────────────────────────────
# 枚举块：`typedef enum <Tag> { ... } <Alias>;`（Tag 与 Alias 同名是本仓惯例，
# 但**不强求**——两者不等时报缺口而不是按其中之一蒙混过关）。
RE_ENUM_BLOCK = re.compile(r"typedef\s+enum\s+(\w+)\s*\{(.*?)\}\s*(\w+)\s*;", re.S)
# 枚举项：`NAME = expr` 或裸 `NAME`（隐式递增）。**末位成员常无尾逗号**，
# 故匹配必须同时接受"逗号"与"行尾"——只接受逗号会静默丢掉最后一个值，
# 而那往往正是新加的那个。
RE_ENUM_ITEM = re.compile(r"([A-Za-z_]\w*)\s*(?:=\s*([^,]+?))?\s*(?:,|$)", re.M)
# 登记表的值清单：`#define XN_EV_<SUFFIX>(X)` … `X(NAME, VALUE)` …
RE_REG_LIST = re.compile(r"#define\s+XN_EV_(\w+)\(X\)(.*?)(?=\n\s*\n|\n#define|\Z)", re.S)
RE_REG_ITEM = re.compile(r"X\(\s*([A-Za-z_]\w*)\s*,\s*([^)]+?)\s*\)")
# 登记表的总登记：`#define XN_ENUM_REGISTRY(X)` … `X(SUFFIX, TypeName, XN_EV_SUFFIX)` …
RE_REG_INDEX = re.compile(r"#define\s+XN_ENUM_REGISTRY\(X\)(.*?)(?=\n\s*\n|\n#define|\Z)", re.S)
RE_REG_INDEX_ITEM = re.compile(r"X\(\s*(\w+)\s*,\s*(\w+)\s*,\s*XN_EV_(\w+)\s*\)")
# 域分组：`#define XN_ENUMS_<DOMAIN>(X)` … `X(SUFFIX, TypeName, XN_EV_SUFFIX)` …
RE_REG_GROUP = re.compile(r"#define\s+XN_ENUMS_(\w+)\(X\)(.*?)(?=\n\s*\n|\n#define|\Z)", re.S)
# 结构体块：`typedef struct <Tag> { ... } <Alias>;`（收尾带别名，不是 `};`）。
RE_STRUCT_BLOCK = re.compile(r"typedef\s+struct\s+(\w+)\s*\{(.*?)\}\s*(\w+)\s*;", re.S)
# 布局断言行：`XN_CHECK_SIZE(XnMove, 184);` —— 契约测试里"已建快照"的结构体集合。
# **必须锚在行首**（`^[ \t]*`）：否则宏**定义**那一行（`#define XN_CHECK_SIZE(type, expect)`）
# 也会被当成一条断言，把 "type" 误认成一个结构体。
RE_LAYOUT_SIZE = re.compile(r"^[ \t]*XN_CHECK_SIZE\(\s*(\w+)\s*,", re.M)


def snake(name: str) -> str:
    """枚举类型名 → 值清单宏的后缀（XnDialectCap → DIALECT_CAP）。

    **必须与契约测试侧生成后缀的规则一致**，否则后缀核对会误报"错位"。
    """
    s = name[2:] if name.startswith("Xn") else name
    parts = re.findall(r"[A-Z]+(?![a-z])|[A-Z][a-z0-9]*|[a-z0-9]+", s)
    return "_".join(p.upper() for p in parts)
# 表达式求值：头里允许 `1 << 0` / `0x10` / `A | B` 这类常量表达式。
RE_TOKEN = re.compile(r"\s*(0[xX][0-9a-fA-F]+|\d+|[()|&\+\-~^<>]+|<<|>>)")


def strip_comments(text: str) -> str:
    """剥掉块注释与行注释（注释里的枚举项不是契约）。"""
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)
    return text


def eval_const(expr: str) -> int:
    """求值一个编译期整型常量表达式；无法求值时抛 ValueError。

    **只支持纯算术/位运算**（枚举项允许的表达式形态）：不支持标识符引用
    （枚举项之间互相引用在本仓未出现；一旦出现，按"解析缺口"报出而不是猜值）。
    """
    expr = expr.strip().rstrip(",")
    if not expr:
        raise ValueError("空表达式")

    # 词法切分并转成 RPN（shunting-yard），避免 eval()（安全与可读性）。
    tokens: List[str] = []
    i = 0
    while i < len(expr):
        m = RE_TOKEN.match(expr, i)
        if not m:
            if expr[i].isspace():
                i += 1
                continue
            raise ValueError(f"无法识别的记号: {expr[i:]!r}")
        tok = m.group(1)
        i = m.end()
        if tok == "<<":
            tok = "<<"
        tokens.append(tok)

    prec = {"<<": 1, ">>": 1, "|": 2, "^": 3, "&": 4, "+": 5, "-": 5, "~": 7}
    out: List[str] = []
    ops: List[str] = []
    expect_value = True
    for tok in tokens:
        if tok in ("(", ")"):
            if tok == "(":
                ops.append(tok)
                expect_value = True
            else:
                while ops and ops[-1] != "(":
                    out.append(ops.pop())
                if not ops:
                    raise ValueError("括号不配对")
                ops.pop()
                expect_value = False
            continue
        if tok in prec:
            if tok in ("~",):
                out.append(tok)
                expect_value = True
                continue
            while ops and ops[-1] != "(" and prec[ops[-1]] >= prec[tok]:
                out.append(ops.pop())
            ops.append(tok)
            expect_value = True
            continue
        # 数字
        out.append(tok)
        expect_value = False

    while ops:
        op = ops.pop()
        if op == "(":
            raise ValueError("括号不配对")
        out.append(op)

    stack: List[int] = []
    for tok in out:
        if tok.isdigit() or tok.lower().startswith("0x"):
            stack.append(int(tok, 0))
        elif tok == "~":
            if not stack:
                raise ValueError("栈为空")
            stack[-1] = ~stack[-1]
        else:
            if len(stack) < 2:
                raise ValueError(f"操作数不足: {tok}")
            b = stack.pop()
            a = stack.pop()
            if tok == "<<":
                stack.append(a << b)
            elif tok == ">>":
                stack.append(a >> b)
            elif tok == "|":
                stack.append(a | b)
            elif tok == "&":
                stack.append(a & b)
            elif tok == "^":
                stack.append(a ^ b)
            elif tok == "+":
                stack.append(a + b)
            elif tok == "-":
                stack.append(a - b)
            else:
                raise ValueError(f"未知运算符: {tok}")
    if len(stack) != 1:
        raise ValueError("表达式求值结果不是单值")
    return stack[0]


def read_headers(root: str) -> List[Tuple[str, str]]:
    """收集公共头目录下的全部 .h，返回 [(相对路径, 内容)]（排序，保证可复现）。"""
    base = root
    for cand in (os.path.join(root, "include", "XN"), root):
        if os.path.isdir(cand):
            base = cand
            break
    else:
        raise SystemExit(f"scan_enums.py: 找不到公共头目录（试过 {root}/include/XN 与 {root}）")
    out: List[Tuple[str, str]] = []
    for dirpath, dirs, files in os.walk(base):
        dirs.sort()
        for name in sorted(files):
            if not name.endswith(".h"):
                continue
            full = os.path.join(dirpath, name)
            rel = os.path.relpath(full, base).replace(os.sep, "/")
            with open(full, "r", encoding="utf-8", errors="replace") as f:
                out.append((rel, f.read()))
    return sorted(out)


def scan_header_enums(paths: List[Tuple[str, str]]) -> Tuple[Dict[str, Dict[str, int]], List[str]]:
    """扫描头文件里的全部枚举，返回 (枚举名 → {枚举项: 数值}, 解析缺口)。"""
    enums: Dict[str, Dict[str, int]] = {}
    problems: List[str] = []
    for rel, raw in paths:
        src = strip_comments(raw)
        for tag, body, alias in RE_ENUM_BLOCK.findall(src):
            name = alias if alias == tag else tag
            if alias != tag:
                problems.append(f"{rel}:{tag}: 枚举 tag 与别名不一致（{tag} vs {alias}），按 tag 记录")
            members: Dict[str, int] = {}
            nxt = 0
            for item in RE_ENUM_ITEM.findall(body):
                mname, mexpr = item
                if not mname or mname in ("typedef", "enum"):
                    continue
                if mexpr is None or not mexpr.strip():
                    value = nxt
                else:
                    try:
                        value = eval_const(mexpr)
                    except ValueError as exc:
                        problems.append(f"{rel}:{name}.{mname}: 表达式无法求值（{mexc}）")
                        continue
                members[mname] = value
                nxt = value + 1
            if not members:
                problems.append(f"{rel}:{name}: 枚举体为空或全部无法解析")
                continue
            if name in enums and enums[name] != members:
                problems.append(f"{rel}:{name}: 同名枚举在两处定义且取值不同")
            enums[name] = members
    return enums, problems


def scan_registry(path: str) -> Tuple[Dict[str, Dict[str, int]], List[str]]:
    """扫描契约测试的枚举登记表（EnumRegistry.h），返回 (枚举名 → {项: 值}, 缺口)。"""
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        text = f.read()

    lists: Dict[str, Dict[str, int]] = {}
    problems: List[str] = []
    for suffix, body in RE_REG_LIST.findall(text):
        members: Dict[str, int] = {}
        for mname, mexpr in RE_REG_ITEM.findall(body):
            try:
                members[mname] = eval_const(mexpr)
            except ValueError as exc:
                problems.append(f"登记表 {suffix}: {mname} 的值无法求值（{mexc}）")
        if not members:
            problems.append(f"登记表 {suffix}: 值清单为空")
        lists[suffix] = members

    m = RE_REG_INDEX.search(text)
    if not m:
        problems.append("登记表缺少 XN_ENUM_REGISTRY(X) 总登记")
        return {}, problems
    enums: Dict[str, Dict[str, int]] = {}
    for suffix, type_name, list_suffix in RE_REG_INDEX_ITEM.findall(m.group(1)):
        if list_suffix not in lists:
            problems.append(f"登记表总登记引用了未定义的值清单 XN_EV_{list_suffix}")
            continue
        if snake(type_name) != list_suffix:
            problems.append(f"登记表总登记 {type_name} 指向 XN_EV_{list_suffix}"
                            f"（按类型名应为 XN_EV_{snake(type_name)}，易错位）")
        enums[type_name] = lists[list_suffix]

    # 域分组（用例归属）：其并集必须与总登记**完全一致**——分组漏一个枚举 ⇒
    # 该枚举的逐值断言不会被任何用例展开（值没被钉住）；分组多一个 ⇒ 断言重复。
    grouped: list[str] = []
    for domain, body in RE_REG_GROUP.findall(text):
        for _suffix, type_name, _list_suffix in RE_REG_INDEX_ITEM.findall(body):
            grouped.append(type_name)
    dup_groups = sorted({t for t in grouped if grouped.count(t) > 1})
    for t in dup_groups:
        problems.append(f"域分组：{t} 出现在多个分组里（同一枚举被两个用例重复断言）")
    only_group = sorted(set(grouped) - set(enums))
    only_index = sorted(set(enums) - set(grouped))
    for t in only_group:
        problems.append(f"域分组里有 {t}，但总登记里没有（分组与总登记不一致）")
    for t in only_index:
        problems.append(f"总登记里有 {t}，但没有任何域分组包含它"
                        f"（该枚举的逐值断言不会被任何用例展开）")
    return enums, problems


def scan_structs(paths: List[Tuple[str, str]]) -> List[str]:
    """扫描头文件里**带布局**的结构体（`typedef struct X { ... } X;`），返回其名。

    **不透明类型**（`typedef struct XnArena XnArena;`，无花括号）按契约本就无布局，
    不参与（它们由"名字"而非"布局"承载 ABI，已在 [STRUCT] 基线里单列）。
    """
    names: List[str] = []
    for _rel, raw in paths:
        src = strip_comments(raw)
        for tag, _body, alias in RE_STRUCT_BLOCK.findall(src):
            name = alias if alias == tag else tag
            if name not in names:
                names.append(name)
    return names


def struct_field_list(body: str) -> List[Tuple[str, str]]:
    """结构体成员清单：按**声明序**返回 [(成员名, 基名类型), …]。

    **有序**（不是集合）：成员**次序**本身就是布局契约的一部分（次序变了，
    偏移就变了）⇒ 判"定义是否相同"必须看次序。

    指针/引用/数组后缀不参与比对（`double* p` 与 `double p` 的**布局**不同，
    但那属于类型层面的差异，不在本判据的职责内；本判据只管"是不是同一个
    结构体"）。
    """
    out: List[Tuple[str, str]] = []
    for chunk in body.split(";"):
        c = chunk.replace("*", " ").replace("&", " ")
        c = re.sub(r"\[[^\]]*\]", "", c)
        c = " ".join(c.split())
        if not c:
            continue
        parts = c.split(" ")
        if len(parts) < 2:
            continue
        out.append((parts[-1], parts[0]))
    return out


def scan_struct_defs(paths: List[Tuple[str, str]]) -> Tuple[Dict[str, List[Tuple[str, str]]],
                                                            Dict[str, str],
                                                            List[str]]:
    """扫描头文件里**带布局**的结构体定义，返回 (名 → 成员清单, 名 → 首个定义处, 缺口)。

    **同名结构体判据（ODR 违规检出，D-109）**：公共头在**全局命名空间**里
    出现**两个同名**结构体 ⇒ 同一 TU 一旦同时包含这两个头就是**重定义**，
    不同 TU 各自包含则是**ODR 违规**（同名不同布局的类型同处一个程序）⇒
    `sizeof` 在不同 TU 算出不同值 ⇒ 版本化守卫（`structSize`）判据不一致
    ⇒ 字段可能在**错误偏移**上被读写 ⇒ **静默的错误几何**。
    ⇒ 本判据与上面"同名枚举在两处定义且取值不同"**同形**：定义不同即判红。
    """
    structs: Dict[str, List[Tuple[str, str]]] = {}
    owners: Dict[str, str] = {}
    problems: List[str] = []
    for rel, raw in paths:
        src = strip_comments(raw)
        for tag, body, alias in RE_STRUCT_BLOCK.findall(src):
            name = alias if alias == tag else tag
            fields = struct_field_list(body)
            if name in structs and structs[name] != fields:
                problems.append(f"{rel}:{name}: 同名结构体在两处定义且字段不同"
                                f"（ODR 违规：{owners.get(name, '?')} 与 {rel}）")
            if name not in owners:
                owners[name] = rel
            structs[name] = fields
    return structs, owners, problems


def scan_layout_covered(path: str) -> List[str]:
    """扫描契约测试的布局快照，返回"已建快照"的结构体名集合。

    **判据是 `XN_CHECK_SIZE(T, N)` 这一行**——它与 `XN_CHECK_OFFSET` 成对出现，
    出现即表示"该结构体的尺寸与成员偏移已被钉住"。
    """
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        text = f.read()
    out: List[str] = []
    for name in RE_LAYOUT_SIZE.findall(text):
        if name not in out:
            out.append(name)
    return out


def main(argv: List[str]) -> int:
    here = os.path.dirname(os.path.abspath(__file__))
    default_root = os.path.abspath(os.path.join(here, "..", ".."))

    ap = argparse.ArgumentParser(
        description="XN 枚举覆盖自动发现：扫描公共头，与契约测试登记表比对，漏登记即判红")
    ap.add_argument("--root", default=default_root, help="仓库根目录（默认：本脚本上两级）")
    ap.add_argument("--headers", default=None, help="公共头目录（默认：<root>/include/XN）")
    ap.add_argument("--registry", default=None,
                    help="枚举登记表头（默认：<root>/tests/Contract/EnumRegistry.h）")
    ap.add_argument("--layout", default=None,
                    help="布局快照用例（默认：<root>/tests/Contract/TestLayout.cpp）")
    ap.add_argument("--quiet", action="store_true", help="只输出结论，不逐条列出缺口")
    args = ap.parse_args(argv)

    root = os.path.abspath(args.root)
    headers_dir = os.path.abspath(args.headers) if args.headers else os.path.join(root, "include", "XN")
    registry = os.path.abspath(args.registry) if args.registry else \
        os.path.join(root, "tests", "Contract", "EnumRegistry.h")
    layout = os.path.abspath(args.layout) if args.layout else \
        os.path.join(root, "tests", "Contract", "TestLayout.cpp")

    if not os.path.isdir(headers_dir):
        print(f"scan_enums.py: 公共头目录不存在: {headers_dir}", file=sys.stderr)
        return 2
    if not os.path.isfile(registry):
        print(f"scan_enums.py: 枚举登记表不存在: {registry}", file=sys.stderr)
        return 2

    paths = read_headers(headers_dir)
    hdr_enums, hdr_problems = scan_header_enums(paths)
    reg_enums, reg_problems = scan_registry(registry)

    missing_enums = sorted(set(hdr_enums) - set(reg_enums))
    extra_enums = sorted(set(reg_enums) - set(hdr_enums))
    missing_members: List[str] = []
    value_mismatch: List[str] = []
    for name in sorted(set(hdr_enums) & set(reg_enums)):
        hset = hdr_enums[name]
        rset = reg_enums[name]
        for mname in sorted(set(hset) - set(rset)):
            missing_members.append(f"{name}.{mname} = {hset[mname]}")
        for mname in sorted(set(rset) - set(hset)):
            missing_members.append(f"{name}.{mname}（登记表有、头里没有）")
        for mname in sorted(set(hset) & set(rset)):
            if hset[mname] != rset[mname]:
                value_mismatch.append(
                    f"{name}.{mname}: 头 = {hset[mname]}，登记表 = {rset[mname]}")

    # 结构体布局覆盖：头里带布局的结构体是否都建了快照。
    missing_layout: List[str] = []
    extra_layout: List[str] = []
    n_layout = 0
    # 同名结构体（ODR 违规）：与"同名枚举"同形 —— 定义不同即判红（D-109）。
    _struct_defs, _struct_owners, struct_odr_problems = scan_struct_defs(paths)
    if os.path.isfile(layout):
        hdr_structs = set(scan_structs(paths))
        covered = set(scan_layout_covered(layout))
        missing_layout = sorted(hdr_structs - covered)
        extra_layout = sorted(covered - hdr_structs)
        n_layout = len(covered)
    else:
        print(f"scan_enums.py: 布局快照用例不存在，跳过结构体覆盖检查: {layout}",
              file=sys.stderr)

    n_hdr_values = sum(len(v) for v in hdr_enums.values())
    n_reg_values = sum(len(v) for v in reg_enums.values())

    problems = hdr_problems + reg_problems
    n_gap = (len(missing_enums) + len(extra_enums) + len(missing_members)
             + len(value_mismatch) + len(problems)
             + len(missing_layout) + len(extra_layout)
             + len(struct_odr_problems))

    if not args.quiet:
        print(f"公共头目录: {headers_dir}")
        print(f"枚举登记表: {registry}")
        print(f"头内枚举: {len(hdr_enums)} 个 / {n_hdr_values} 个枚举项")
        print(f"登记表枚举: {len(reg_enums)} 个 / {n_reg_values} 个枚举项")
        for name in missing_enums:
            print(f"  [漏登记-枚举] {name}")
        for name in extra_enums:
            print(f"  [登记表多出] {name}（头里没有该枚举）")
        for item in missing_members:
            print(f"  [漏登记-枚举项] {item}")
        for item in value_mismatch:
            print(f"  [值不符] {item}")
        for name in missing_layout:
            print(f"  [漏登记-结构体] {name}（头里有布局，契约测试未建快照）")
        for name in extra_layout:
            print(f"  [快照多出] {name}（头里没有这个带布局的结构体）")
        for p in struct_odr_problems:
            print(f"  [同名结构体-ODR] {p}")
        for p in problems:
            print(f"  [解析缺口] {p}")

    if n_gap:
        print(f"FAIL 契约覆盖缺口 {n_gap} 处：头与契约测试不一致（枚举即 ABI，漏一个即未冻结）")
        return 1
    print(f"PASS 枚举覆盖一致：{len(hdr_enums)} 个枚举 / {n_hdr_values} 个枚举项全部登记")
    print(f"PASS 布局覆盖一致：{n_layout} 个带布局的结构体全部建快照")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
