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
 *      **退出码口径（rev4 起分两档，与 `tools/ledger_refs.py` 的门禁模式同款）**：
 *        · **默认档（信息性）**：`0` = 无缺口；**有缺口也返回 0**（只列明细）。
 *          ⇒ 默认档**不判红**（"永远红的审计器 ＝ 没有牙齿的工具"：既判不出真
 *          问题，也没人看它的红）。
 *        · **门禁档（`--gate --gate-baseline <基线>`）**：`0` = 无**新增**缺口；
 *          `1` = 判红（新增漏登记 / 基线过期 / 基线格式问题）；`3` = 环境或前置
 *          未就绪（基线缺失）⇒ ctest 侧配 `SKIP_RETURN_CODE 3` ⇒ 显式 SKIPPED。
 *        · `2` = 用法错误（找不到头目录 / 登记表）。
 *      **不静默**：任何"解析不出来"的情形都按缺口报出——被丢弃的枚举等于
 *      门禁对它失明，而"门禁全绿"恰恰是失明时的表现形式。
 *
 *      **存量基线 ＋ strict（门禁档的语义，照抄 `tools/ledger_refs.py`）**：
 *        ① 公共头现存 **27 处**漏登记（枚举 6 + 结构体 21，pristine HEAD 实测）
 *           ⇒ 直接判红等于**当天即红** ⇒ 故引入**存量基线**
 *           （`tests/Contract/enum-coverage-baseline.txt`，**工具自举生成**，
 *           不得手写）：基线内的存量漏登记**不判红但要打印**（让人知道还欠多少），
 *           **新增**漏登记 ⇒ rc=1 且**点名**；
 *        ② **存量只减不增**：基线中**已不再命中**的条目 ⇒ rc=1 并提示重采
 *           （**不自动清掉**：判定模式改仓库会违反"只读"不变量，且静默清掉会
 *           掩盖"基线已过期"这一事实）；
 *        ③ ★ **基线是"存量债务快照"，不是"允许清单"**：每一行都必须能在
 *           **pristine HEAD 上复现** ⇒ **新增漏登记一律不得洗进基线**；
 *        ④ **只有"漏登记"可入基线**；**值不符 / 登记表多出 / 快照多出 /
 *           同名结构体 ODR / 解析缺口**属**契约破损**（不是欠账）⇒
 *           **恒判红**，不可入基线。
 *
 *      **★ `--selftest`（判据自检；本仓铁律要求「每一道主判据都必须有
 *      `_selftest` 孪生门禁」）**：门禁档若在**头扫描 / 登记表解析**上**静默失效**
 *      （例如解析器改动后返回 0 个枚举）⇒ 门禁会打印「PASS 枚举覆盖一致：0 个枚举」
 *      并 **rc=0 恒绿** ⇒ **真实的假绿洞**。⇒ `--selftest` 用**合成正反例**
 *      （**只在临时目录里跑**，**主树只读**）钉住门禁档的两侧行为：绿必须绿、
 *      红必须红、**退出码分档不得错位**（1 ＝ 缺陷 / 3 ＝ 环境）。
 *
 *      **怎么用（六条命令）**：
 *          python3 tests/Contract/scan_enums.py --selftest          # 判据自检（合成正反例）
 *          python3 tests/Contract/scan_enums.py                     # 默认档（信息性）
 *          python3 tests/Contract/scan_enums.py --quiet             # 只看结论
 *          python3 tests/Contract/scan_enums.py --headers <别处>    # 对照另一份头树
 *          python3 tests/Contract/scan_enums.py --gate \
 *              --gate-baseline tests/Contract/enum-coverage-baseline.txt
 *          python3 tests/Contract/scan_enums.py --write-gate-baseline \
 *              --gate-baseline <文件>        # 自举重采基线（存量只减不增）
 *      **本脚本不在 CTest 里**（`tests/CMakeLists.txt` 不属本组所有权，且它需要
 *      源码树，构建机上未必有）⇒ **须由门禁显式调用**（建议挂到 G5 旁边，
 *      或在 CI 的"契约层"作业里跑一次）。**已具备被注册成 ctest 门禁的条件**
 *      （门禁档退出码分两档：缺陷 1 / 环境 3 ⇒ 配 `SKIP_RETURN_CODE 3` 即可）；
 *      **注册动作须由 `cmake/XNGates.cmake` 的所有者代办**（不在本组路权内）。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/contextlib/io/os/re/shutil/sys/tempfile）
 *  导出:   CLI：scan_enums.py [--root <仓库根>] [--registry <登记表头>]
 *                     [--headers <公共头目录>] [--layout <布局快照用例>]
 *                     [--quiet]
 *                     [--gate] [--gate-baseline <门禁基线文件>]
 *                     [--write-gate-baseline] [--baseline-round <轮次>]
 *                     [--baseline-owner <负责人>]
 *                     [--selftest]
 *  不变量: 头里的每个枚举、每个枚举项都必须在登记表中出现且数值一致；
 *          登记表里的每个枚举都必须在头里出现；头里每个带布局的结构体都必须在
 *          布局快照里建快照；**公共头里不得有两个同名且定义不同的结构体**
 *          （ODR 违规）；**门禁档**：不在基线内的漏登记 ⇒ 判红，基线内 ⇒ 只打印
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev5  **W300 契约组**：**新增 `--selftest` 判据自检**（合成正
 *                    反例；**只在临时目录里跑**，主树 `include/XN` 与
 *                    `tests/Contract/` 一律**只读**）：13 组正反例钉住门禁档两侧
 *                    行为 ＋ **退出码分档**（rc=1 缺陷 / rc=3 环境）＋ 阳性对照
 *                    （把夹具改坏必须变红）＋ **变异有效性断言**（改坏前后逐字
 *                    不同 ⇒ 否则反例退化成正例 ⇒ 夹具假绿）。
 *                    ★ **`--gate` 与默认档的语义逐字未变**（本 rev 只**新增**
 *                    `--selftest` 分支）。
 *      2026-10-23  rev4  **W300 契约组**：**接成门禁**（新增 `--gate` /
 *                    `--gate-baseline` / `--write-gate-baseline`）：语义＝
 *                    「**存量基线 ＋ strict**」——公共头现存 **27 处**漏登记
 *                    ⇒ 直接判红等于**当天即红** ⇒ 故引入**存量基线**
 *                    （`tests/Contract/enum-coverage-baseline.txt`，**工具自举
 *                    生成**，不得手写）：基线内的存量漏登记**不判红但要打印**，
 *                    **新增**漏登记 ⇒ rc=1 且**点名**。★ **基线是"存量债务
 *                    快照"不是"允许清单"** ⇒ 每行须能在 **pristine HEAD 上
 *                    复现** ⇒ 新增漏登记**不得**洗进基线。
 *                    ★ **默认档改为信息性**（有缺口也 rc=0）⇒ 审计器不再
 *                    "永远红"；两档语义由 `--gate` 显式区分。
 *                    ★ **退出码分两档**：rc=1＝产品缺陷（新增漏登记 / 基线过期 /
 *                    基线格式问题）；rc=3＝环境未就绪（基线缺失）⇒ ctest 侧配
 *                    `SKIP_RETURN_CODE 3` ⇒ **显式 SKIPPED（非零）**。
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
import contextlib
import io
import os
import re
import shutil
import sys
import tempfile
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

# ── 缺口分类（门禁基线的键）───────────────────────────────────────────────────
# 缺口分两类，**判定语义不同**：
#   ① **可入基线的存量欠账**（"漏登记"）：公共头里声明了、而契约测试**没有登记**
#      的枚举 / 带布局结构体 ⇒ 即"枚举即 ABI、漏一个即未冻结"的**未冻结债务**。
#      它们可以登记进存量基线（基线内只打印不判红）。
#   ② **恒判红的契约破损**（其余全部）：值不符 / 登记表多出 / 快照多出 /
#      同名结构体 ODR / 解析缺口 ⇒ 这些不是"欠账"，而是**契约已经破损**（或
#      判据已失明）⇒ **不可入基线**，出现即判红。
GAP_MISSING_ENUM = "MISSING_ENUM"
GAP_MISSING_STRUCT = "MISSING_STRUCT"
GAP_HARD_KINDS = (
    "EXTRA_ENUM",         # 登记表里有、头里没有的枚举
    "MISSING_MEMBER",     # 枚举项漏登记（含"登记表有、头里没有"）
    "VALUE_MISMATCH",     # 枚举项的数值两边不等
    "EXTRA_LAYOUT",       # 布局快照里有、头里没有的结构体
    "STRUCT_ODR",         # 两个公共头定义同名且字段不同的结构体
    "PARSE_PROBLEM",      # 解析缺口（表达式求不出值 / 分组与总登记不一致 …）
)
#: 可入基线的缺口类别。
GAP_BASELINE_KINDS = (GAP_MISSING_ENUM, GAP_MISSING_STRUCT)

#: 门禁基线文件的仓内默认落位（相对仓库根）。
GATE_BASELINE_REL = "tests/Contract/enum-coverage-baseline.txt"

#: 门禁档退出码分两档（与 `tools/ledger_refs.py` 同款）：
#: rc=1 ＝ 产品缺陷（新增漏登记 / 基线过期 / 基线格式问题）；
#: rc=3 ＝ 环境或前置未就绪（基线缺失）⇒ ctest 配 `SKIP_RETURN_CODE 3`。
RC_GATE_DEFECT = 1
RC_GATE_ENV = 3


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


def collect_gaps(missing_enums: List[str], extra_enums: List[str],
                 missing_members: List[str], value_mismatch: List[str],
                 missing_layout: List[str], extra_layout: List[str],
                 struct_odr_problems: List[str], problems: List[str]
                 ) -> List[Tuple[str, str, str]]:
    """把各类缺口归一成 [(类别, 键, 打印文本)]。

    **键（第二项）**：对**可入基线**的缺口（漏登记的枚举 / 结构体）是**类型名**
    —— 足以唯一定位 ⇒ 构成基线键 `(类别, 类型名)`；
    对**恒判红**的缺口是**该缺口的可读定位串**（它们不可入基线 ⇒ 无需键唯一）。

    **打印文本与 rev3 逐字一致** ⇒ 默认档与门禁档的明细可逐行对照。
    """
    gaps: List[Tuple[str, str, str]] = []
    for name in missing_enums:
        gaps.append((GAP_MISSING_ENUM, name, f"[漏登记-枚举] {name}"))
    for name in extra_enums:
        gaps.append(("EXTRA_ENUM", name,
                     f"[登记表多出] {name}（头里没有该枚举）"))
    for item in missing_members:
        gaps.append(("MISSING_MEMBER", item, f"[漏登记-枚举项] {item}"))
    for item in value_mismatch:
        gaps.append(("VALUE_MISMATCH", item, f"[值不符] {item}"))
    for name in missing_layout:
        gaps.append((GAP_MISSING_STRUCT, name,
                     f"[漏登记-结构体] {name}（头里有布局，契约测试未建快照）"))
    for name in extra_layout:
        gaps.append(("EXTRA_LAYOUT", name,
                     f"[快照多出] {name}（头里没有这个带布局的结构体）"))
    for p in struct_odr_problems:
        gaps.append(("STRUCT_ODR", p, f"[同名结构体-ODR] {p}"))
    for p in problems:
        gaps.append(("PARSE_PROBLEM", p, f"[解析缺口] {p}"))
    return gaps


# ── 门禁基线（存量债务快照；照抄 tools/ledger_refs.py 的同类机制）────────────


def split_baseline_line(s: str) -> List[str]:
    """按 `|` 切分基线行，**识别反斜杠转义**（照抄 `tools/ledger_refs.py`）。

    规则：反斜杠后跟任意字符 ⇒ 该字符按字面取（反斜杠本身也吃掉）；
    未转义的 `|` 才是字段分隔符。
    """
    parts: List[str] = []
    cur: List[str] = []
    i = 0
    while i < len(s):
        ch = s[i]
        if ch == "\\" and i + 1 < len(s):
            cur.append(s[i + 1])
            i += 2
            continue
        if ch == "|":
            parts.append("".join(cur))
            cur = []
            i += 1
            continue
        cur.append(ch)
        i += 1
    parts.append("".join(cur))
    return [p.strip() for p in parts]


def write_gate_baseline(path: str, keys: List[Tuple[str, str]],
                         rnd: str, owner: str) -> int:
    """把当前的可入基线缺口写成**门禁基线**（**自举** ⇒ 禁止手写）。

    ★ 手写豁免会掩盖真问题 ⇒ 基线必须由工具从**当前树**生成 ⇒ 本函数是
      唯一的生成入口（`--write-gate-baseline`）。
    ★ 这是**写模式**：允许改仓库（判定模式仍只读）。
    """
    lines = [
        "# XN 契约枚举覆盖 · 门禁存量基线",
        "#",
        "# ★ **本文件由工具自举生成**（tests/Contract/scan_enums.py --write-gate-baseline）",
        "#   ⇒ **不得手写**（手写豁免会掩盖真问题）。",
        "#   采集范围：公共头 `include/XN` 里**已声明、而契约测试未登记**的枚举与",
        "#   **带布局结构体**（即「枚举即 ABI、漏一个即未冻结」的**未冻结债务**）。",
        "#   ★ 本基线是**存量债务快照**，**不是允许清单** ⇒ 每一行都须能在",
        "#   **pristine HEAD 上复现** ⇒ **新增漏登记不得洗进基线**。",
        "#",
        "# ── 格式（六段，缺一即判红）────────────────────────────────────────",
        "#   ENUMCOV | <类别> | <类型名> | <理由> | <登记轮次> | <负责人>",
        "#   **一行一条，不得折行**。理由 / 轮次 / 负责人三项缺一即判红。",
        "#   类别只接受 MISSING_ENUM（漏登记的枚举）/ MISSING_STRUCT（漏登记的",
        "#   带布局结构体）；其余类别（值不符 / ODR / 解析缺口 …）属**契约破损**",
        "#   ⇒ **恒判红**，不可入基线。",
        "#",
        "# ── 纪律 ────────────────────────────────────────────────────────────",
        "#   ① **新增即红**：不在本文件里的漏登记 ⇒ 门禁判红（rc=1）并**点名**；",
        "#   ② **存量只减不增**：本文件中**已不再命中**的条目 ⇒ 门禁判红（rc=1）",
        "#      并提示重采（**不自动清掉**：判定模式改仓库违反只读不变量，且",
        "#      静默清掉会掩盖「基线已过期」这一事实）；",
        "#   ③ **基线缺失 ⇒ rc=3**（环境档；ctest 显式 SKIPPED，绝不静默假绿）。",
        "",
    ]
    for kind, name in keys:
        # ⚠️ 类型名里可能有 `|` ⇒ 必须转义，否则会被字段分隔符切成两段。
        name = name.replace("\\", "\\\\").replace("|", "\\|")
        lines.append(f"ENUMCOV | {kind} | {name} | 存量基线（工具自举生成）"
                     f" | {rnd} | {owner}")
    parent = os.path.dirname(path)
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    return len(keys)


def read_gate_baseline(path: str) -> Tuple[set, List[str]]:
    """读门禁基线 ⇒ (键集合, 问题列表)。格式不合 ⇒ 报错（不当成空基线）。"""
    keys: set = set()
    problems: List[str] = []
    if not os.path.isfile(path):
        return keys, [f"基线文件不存在：{path}"]
    with open(path, "r", encoding="utf-8") as f:
        for i, ln in enumerate(f.read().split("\n"), 1):
            s = ln.strip()
            if not s or s.startswith("#"):
                continue
            parts = split_baseline_line(s)
            if len(parts) != 6 or parts[0] != "ENUMCOV":
                problems.append(f"基线 L{i}: 段数/首段不合规（须六段且首段为 ENUMCOV）")
                continue
            if not parts[3] or not parts[4] or not parts[5]:
                problems.append(f"基线 L{i}: 理由/轮次/负责人缺一")
                continue
            if parts[1] not in GAP_BASELINE_KINDS:
                problems.append(f"基线 L{i}: 类别 {parts[1]} 不可入基线"
                                f"（只接受 {' / '.join(GAP_BASELINE_KINDS)}；"
                                f"其余类别属契约破损 ⇒ 恒判红）")
                continue
            keys.add((parts[1], parts[2]))
    return keys, problems


def gate_check(gaps: List[Tuple[str, str, str]], baseline_path: str) -> dict:
    """门禁判定 ⇒ 结果字典（含**退出码分档**）。

    **退出码两档**：
      * **rc=1 产品缺陷**：**新增**漏登记 / 基线过期（陈旧项）/ 基线格式问题 /
        恒判红的契约破损（值不符 / ODR / 解析缺口 …）；
      * **rc=3 环境或前置未就绪**：基线文件缺失 ⇒ ctest 侧配
        `SKIP_RETURN_CODE 3` ⇒ **显式 SKIPPED（非零）**，绝不静默假绿。
    """
    res: dict = {"rc": RC_GATE_DEFECT, "tier": "defect", "baseline": baseline_path,
                 "known": [], "new": [], "stale": [], "hard": [],
                 "problems": [], "message": ""}
    if not os.path.isfile(baseline_path):
        res.update(rc=RC_GATE_ENV, tier="env",
                   message=f"基线缺失：{baseline_path} 不存在 ⇒ 门禁无法判定存量边界"
                           f"（请先跑 `python3 tests/Contract/scan_enums.py "
                           f"--write-gate-baseline` 生成）")
        return res

    baselinable = [(k, key, msg) for (k, key, msg) in gaps if k in GAP_BASELINE_KINDS]
    hard = [(k, key, msg) for (k, key, msg) in gaps if k not in GAP_BASELINE_KINDS]

    bkeys, problems = read_gate_baseline(baseline_path)
    hit = {(k, key) for (k, key, _msg) in baselinable}
    known = [x for x in baselinable if (x[0], x[1]) in bkeys]
    new = [x for x in baselinable if (x[0], x[1]) not in bkeys]
    stale = sorted(bkeys - hit)

    res.update(known=known, new=new, stale=stale, hard=hard, problems=problems)
    if new or stale or problems or hard:
        res["rc"] = RC_GATE_DEFECT
        res["tier"] = "defect"
    else:
        res["rc"] = 0
        res["tier"] = "green"
    return res


def fmt_gate(res: dict) -> str:
    """门禁的人读输出（**必须点名**新增漏登记）。"""
    out: List[str] = []
    a = out.append
    a("=" * 78)
    a("XN 契约枚举覆盖 · 门禁（存量基线 ＋ strict）")
    a(f"基线: {res['baseline']}")
    a("=" * 78)
    if res["tier"] == "env":
        a(f"[环境 / 前置未就绪] {res['message']}")
        a("⇒ 退出码 3（ctest 显式 SKIPPED；绝不静默假绿）")
        return "\n".join(out)

    a(f"漏登记 {len(res['known']) + len(res['new'])} 处 ⇒ "
      f"已知存量 {len(res['known'])} 处 / 新增 {len(res['new'])} 处")
    a("")
    a(f"── 已知存量明细（{len(res['known'])} 处；基线已登记 ⇒ **不判红**）──────")
    for kind, name, msg in res["known"]:
        a(f"  [存量] {kind} | {name}")
    if res["new"]:
        a("")
        a(f"── 新增漏登记（{len(res['new'])} 处）⇒ **判红** ─────────────────────")
        for kind, name, msg in res["new"]:
            a(f"  [新增] {kind} | {name}  —— {msg}")
    if res["stale"]:
        a("")
        a(f"── 基线过期（{len(res['stale'])} 处：已不再命中 ⇒ 须重采）───────────")
        for kind, name in res["stale"]:
            a(f"  [须重采] {kind} | {name}")
        a("  ⇒ 重采命令：python3 tests/Contract/scan_enums.py --write-gate-baseline")
    if res["hard"]:
        a("")
        a(f"── 契约破损（{len(res['hard'])} 处；**不可入基线** ⇒ 恒判红）──────────")
        for kind, name, msg in res["hard"]:
            a(f"  [破损] {kind} | {name}  —— {msg}")
    if res["problems"]:
        a("")
        a("── 基线格式问题 ─────────────────────────────────────────────────")
        for p in res["problems"]:
            a(f"  [基线问题] {p}")
    a("")
    if res["tier"] == "green":
        a("⇒ 绿：无新增漏登记（存量已在基线内登记）⇒ 退出码 0")
    else:
        a("⇒ 红：见上方明细 ⇒ 退出码 1")
    return "\n".join(out)


# ── 判据自检（`--selftest`；合成正反例，**只在临时目录里跑**）──────────────────
# ★ 本仓铁律（见 `cmake/XNGates.cmake` 文件头与 `AGENTS.md`）：「只注册主判据
#   的话，判据一旦退化成『什么都不报』，主判据恒绿 ⇒ 门禁**假绿** ⇒ 二者缺一
#   不可」⇒ **每一道主判据都必须有 `_selftest` 孪生门禁**。
#   本脚本的门禁档若在**头扫描 / 登记表解析**上静默失效（例如解析器改动后返回
#   0 个枚举）⇒ 门禁打印「PASS 枚举覆盖一致：0 个枚举」并 **rc=0 恒绿** ⇒ 假绿洞。
#
# ★ **主树只读**：本节只往**临时目录**里写；`include/XN`、`tests/Contract/`
#   一律只读 ⇒ 自检跑完不留任何残渣（临时区退出即删）。

#: 合成公共头（一个枚举 + 一个带布局结构体）。
SELFTEST_HEADER = """\
#ifndef XN_DEMO_H
#define XN_DEMO_H

/* 自检夹具：合成公共头 */
typedef enum XnDemoMode {
    XN_DEMO_MODE_OFF = 0,
    XN_DEMO_MODE_ON  = 1
} XnDemoMode;

typedef struct XnDemoBox {
    int x;
    int y;
} XnDemoBox;

#endif /* XN_DEMO_H */
"""

#: 合成枚举登记表（值清单 + 总登记 + 域分组三件齐 ⇒ 无解析缺口）。
SELFTEST_REGISTRY = """\
#ifndef XN_ENUM_REGISTRY_H
#define XN_ENUM_REGISTRY_H

#define XN_EV_DEMO_MODE(X) \\
    X(XN_DEMO_MODE_OFF, 0) \\
    X(XN_DEMO_MODE_ON, 1)

#define XN_ENUM_REGISTRY(X) \\
    X(DEMO_MODE, XnDemoMode, XN_EV_DEMO_MODE)

#define XN_ENUMS_DEMO(X) \\
    X(DEMO_MODE, XnDemoMode, XN_EV_DEMO_MODE)

#endif /* XN_ENUM_REGISTRY_H */
"""

#: 合成布局快照用例（一条 `XN_CHECK_SIZE`）。
SELFTEST_LAYOUT = """\
// 自检夹具：合成布局快照用例
#define XN_CHECK_SIZE(type, expect) static_assert(sizeof(type) == (expect), #type)
#define XN_CHECK_OFFSET(type, field, expect) \\
    static_assert(offsetof(type, field) == (expect), #field)

XN_CHECK_SIZE(XnDemoBox, 8);
"""

#: 空基线（无存量欠账 ⇒ 门禁应绿）。
SELFTEST_BASELINE_OK = """\
# 自检夹具：门禁基线（无存量欠账）
"""

#: 一条**合法**的基线条目（`{name}` 为类型名）。
SELFTEST_BASELINE_ENTRY = ("ENUMCOV | MISSING_ENUM | {name} | 存量基线（夹具）"
                           " | W300 | 契约组\n")


def _selftest_repo_root() -> str:
    """本脚本所在仓库根（本脚本在 `<root>/tests/Contract/` ⇒ 上两级）。"""
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.abspath(os.path.join(here, "..", ".."))


def _selftest_mkdtemp() -> str:
    """造一个自检专用临时区 ⇒ 返回路径（**调用方负责删除**）。

    默认走 `tempfile`（系统临时目录）；**写不进去**时（tmpfs 被占满是本机常态）
    退回 `<仓库根>/build/_lead/tmp_scratch/` ⇒ 退出时同样删除 ⇒ 不留残渣。
    """
    try:
        return tempfile.mkdtemp(prefix="xn_scan_enums_st_")
    except OSError:
        scratch = os.path.join(_selftest_repo_root(), "build", "_lead", "tmp_scratch")
        os.makedirs(scratch, exist_ok=True)
        return tempfile.mkdtemp(prefix="xn_scan_enums_st_", dir=scratch)


def _selftest_write(path: str, text: str) -> str:
    """写一个自检夹具文件（UTF-8 / **LF**）⇒ 返回路径。"""
    parent = os.path.dirname(path)
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    return path


def _selftest_insert_enum(header: str, name: str, item: str) -> str:
    """在夹具公共头里追加一个枚举（合成"头里多了一个枚举"用）。"""
    block = (f"/* 变异：登记表里没有 {name} */\n"
             f"typedef enum {name} {{\n"
             f"    {item} = 0\n"
             f"}} {name};\n"
             f"\n")
    return header.replace("#endif /* XN_DEMO_H */", block + "#endif /* XN_DEMO_H */")


def _make_selftest_fixture(root: str, header: str = SELFTEST_HEADER,
                           registry: str = SELFTEST_REGISTRY,
                           layout: str = SELFTEST_LAYOUT) -> None:
    """在临时目录里造一棵**合成树**（公共头 + 登记表 + 布局快照用例）。"""
    _selftest_write(os.path.join(root, "include", "XN", "Demo.h"), header)
    _selftest_write(os.path.join(root, "tests", "Contract", "EnumRegistry.h"), registry)
    _selftest_write(os.path.join(root, "tests", "Contract", "TestLayout.cpp"), layout)


def _run_selftest_gate(root: str, baseline: str) -> Tuple[int, str]:
    """走**真 CLI 路径**跑一次门禁档 ⇒ (退出码, 输出文本)。

    ★ 必须**显式检查退出码**（不得拿"打印了成功文案"当成功证据）。
    """
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rc = main(["--root", root, "--gate", "--gate-baseline", baseline])
    return rc, buf.getvalue()


def selftest() -> int:
    """用合成正反例钉住**门禁档**的两侧行为（★ 主判据的 `_selftest` 孪生门禁）。

    **十三组正反例**（全部**只在临时目录里跑**，主树只读）：
      ① 正例（头与登记表一致）⇒ **rc=0**；
      ② ★ **阳性对照**：头里多一个未登记的枚举 ⇒ **rc=1** 且**点名**该枚举；
      ③ 基线过期（登记了已不再命中的条目）⇒ **rc=1** 且列出「须重采」；
      ④ 基线格式坏（段数不对 / 首段不是 ENUMCOV / 理由-轮次-负责人缺一）⇒ **rc=1**；
      ⑤ 基线缺失 ⇒ **rc=3**（环境档，**既不是 1 也不是 0**）；
      ⑥ **不可入基线的契约破损恒判红**：枚举项**值不符** / 结构体**快照多出**
         ⇒ **rc=1**，且**写进基线也依然判红**（基线只豁免 MISSING_ENUM /
         MISSING_STRUCT，豁免不了破损项）；
      ⑦ 存量漏登记且**已在基线内** ⇒ **rc=0**（基线只豁免"漏登记"）；
      ⑧ 默认档（信息性）**不判红** ⇒ 有缺口也 **rc=0**（默认档语义未被放宽）。

    ★ **阳性对照纪律（W300）**：任何「把夹具改坏」的反例都必须过 `mut()` ——
      变异若退化成恒等（改坏之后与改坏之前**逐字相同**），那条反例其实**还是
      正例** ⇒ **夹具假绿**（判据没有牙却报绿）。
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
            chk(f"变异有效性：{what}", False,
                "变异前后文本逐字相同 ⇒ 该反例已退化成正例（夹具假绿）")
        else:
            chk(f"变异有效性：{what}", True)
        return after

    td = _selftest_mkdtemp()
    try:
        # ── ① 正例：头与登记表一致 ⇒ 门禁档绿（rc=0）─────────────────────────
        r1 = os.path.join(td, "ok")
        _make_selftest_fixture(r1)
        b1 = _selftest_write(os.path.join(r1, "baseline.txt"), SELFTEST_BASELINE_OK)
        rc1, out1 = _run_selftest_gate(r1, b1)
        chk("① 正例：头与登记表一致 ⇒ 门禁档 rc=0（绿）",
            rc1 == 0, f"实得 rc={rc1}；输出：{out1}")

        # ── ② ★ 阳性对照：把夹具改坏（头里多一个未登记的枚举）⇒ 必须变红 ─────
        r2 = os.path.join(td, "new_missing")
        hdr2 = mut(SELFTEST_HEADER,
                   _selftest_insert_enum(SELFTEST_HEADER, "XnDemoExtra",
                                         "XN_DEMO_EXTRA_A"),
                   "② 头里新增一个未登记的枚举")
        _make_selftest_fixture(r2, header=hdr2)
        b2 = _selftest_write(os.path.join(r2, "baseline.txt"), SELFTEST_BASELINE_OK)
        rc2, out2 = _run_selftest_gate(r2, b2)
        chk("② 新增漏登记 ⇒ 门禁档 rc=1 且**点名**该枚举",
            rc2 == 1 and "XnDemoExtra" in out2,
            f"实得 rc={rc2}（须为 1）；输出：{out2}")

        # ── ③ 基线过期：基线登记了一个当前已不再命中的条目 ⇒ 红 + 须重采 ──────
        r3 = os.path.join(td, "stale")
        _make_selftest_fixture(r3)
        stale3 = mut(SELFTEST_BASELINE_OK,
                     SELFTEST_BASELINE_OK
                     + SELFTEST_BASELINE_ENTRY.format(name="XnDemoGone"),
                     "③ 基线里塞一条已不再命中的条目")
        b3 = _selftest_write(os.path.join(r3, "baseline.txt"), stale3)
        rc3, out3 = _run_selftest_gate(r3, b3)
        chk("③ 基线过期 ⇒ rc=1 且列出「须重采」",
            rc3 == 1 and "须重采" in out3 and "XnDemoGone" in out3,
            f"实得 rc={rc3}（须为 1）；输出：{out3}")

        # ── ④ 基线格式坏（三种坏法分别验证）⇒ 恒判红（rc=1）────────────────
        r4 = os.path.join(td, "badfmt")
        _make_selftest_fixture(r4)
        for label, line in (
            ("④a 基线段数不对",
             "ENUMCOV | MISSING_ENUM | XnDemoMode | 理由 | 轮次\n"),
            ("④b 基线首段不是 ENUMCOV",
             "NOTENUMCOV | MISSING_ENUM | XnDemoMode | 理由 | 轮次 | 负责人\n"),
            ("④c 基线理由/轮次/负责人缺一",
             "ENUMCOV | MISSING_ENUM | XnDemoMode |  | W300 | 契约组\n"),
        ):
            bad4 = mut(SELFTEST_BASELINE_OK, SELFTEST_BASELINE_OK + line, label)
            b4 = _selftest_write(os.path.join(r4, "baseline.txt"), bad4)
            rc4, out4 = _run_selftest_gate(r4, b4)
            chk(f"{label} ⇒ rc=1",
                rc4 == 1 and "基线格式问题" in out4,
                f"实得 rc={rc4}（须为 1）；输出：{out4}")

        # ── ⑤ 基线缺失 ⇒ 环境档 rc=3（既不是 1 也不是 0）─────────────────────
        r5 = os.path.join(td, "nobaseline")
        _make_selftest_fixture(r5)
        b5 = os.path.join(r5, "baseline-does-not-exist.txt")
        rc5, out5 = _run_selftest_gate(r5, b5)
        chk("⑤ 基线缺失 ⇒ rc=3（环境档：既不是 1 也不是 0）",
            rc5 == 3 and not os.path.exists(b5),
            f"实得 rc={rc5}（须为 3）；基线确实不存在：{not os.path.exists(b5)}；"
            f"输出：{out5}")

        # ── ⑥ 不可入基线的契约破损 ⇒ 恒判红（写进基线也救不回来）──────────────
        # ⑥a 枚举项**值不符**（头里值改了、登记表没改）
        r6a = os.path.join(td, "value_mismatch")
        reg6a = mut(SELFTEST_REGISTRY,
                    SELFTEST_REGISTRY.replace("X(XN_DEMO_MODE_OFF, 0)",
                                              "X(XN_DEMO_MODE_OFF, 5)"),
                    "⑥a 登记表里的枚举项值改成 5")
        _make_selftest_fixture(r6a, registry=reg6a)
        b6a = _selftest_write(os.path.join(r6a, "baseline.txt"), SELFTEST_BASELINE_OK)
        rc6a, out6a = _run_selftest_gate(r6a, b6a)
        chk("⑥a 值不符 ⇒ rc=1（破损项不可入基线 ⇒ 恒判红）",
            rc6a == 1 and "值不符" in out6a,
            f"实得 rc={rc6a}（须为 1）；输出：{out6a}")
        hard6a = mut(SELFTEST_BASELINE_OK,
                     SELFTEST_BASELINE_OK
                     + "ENUMCOV | VALUE_MISMATCH | XnDemoMode.XN_DEMO_MODE_OFF"
                       " | 试图豁免 | W300 | 契约组\n",
                     "⑥a 把「值不符」写进基线")
        _selftest_write(b6a, hard6a)
        rc6a2, out6a2 = _run_selftest_gate(r6a, b6a)
        chk("⑥a 值不符写进基线 ⇒ **依然 rc=1**（基线豁免不了破损项）",
            rc6a2 == 1 and "不可入基线" in out6a2,
            f"实得 rc={rc6a2}（须为 1）；输出：{out6a2}")
        # ⑥b 结构体**快照多出**（登记表快照里有、头里没有）
        r6b = os.path.join(td, "extra_layout")
        lay6b = mut(SELFTEST_LAYOUT,
                    SELFTEST_LAYOUT.replace(
                        "XN_CHECK_SIZE(XnDemoBox, 8);",
                        "XN_CHECK_SIZE(XnDemoBox, 8);\nXN_CHECK_SIZE(XnDemoGhost, 16);"),
                    "⑥b 布局快照里多出一个头里没有的结构体")
        _make_selftest_fixture(r6b, layout=lay6b)
        b6b = _selftest_write(os.path.join(r6b, "baseline.txt"), SELFTEST_BASELINE_OK)
        rc6b, out6b = _run_selftest_gate(r6b, b6b)
        chk("⑥b 快照多出 ⇒ rc=1（破损项不可入基线 ⇒ 恒判红）",
            rc6b == 1 and "快照多出" in out6b,
            f"实得 rc={rc6b}（须为 1）；输出：{out6b}")
        hard6b = mut(SELFTEST_BASELINE_OK,
                     SELFTEST_BASELINE_OK
                     + "ENUMCOV | EXTRA_LAYOUT | XnDemoGhost | 试图豁免"
                       " | W300 | 契约组\n",
                     "⑥b 把「快照多出」写进基线")
        _selftest_write(b6b, hard6b)
        rc6b2, out6b2 = _run_selftest_gate(r6b, b6b)
        chk("⑥b 快照多出写进基线 ⇒ **依然 rc=1**（基线豁免不了破损项）",
            rc6b2 == 1 and "不可入基线" in out6b2,
            f"实得 rc={rc6b2}（须为 1）；输出：{out6b2}")

        # ── ⑦ 存量漏登记且**已在基线内** ⇒ 绿（基线只豁免"漏登记"）───────────
        r7 = os.path.join(td, "known")
        hdr7 = mut(SELFTEST_HEADER,
                   _selftest_insert_enum(SELFTEST_HEADER, "XnDemoLegacy",
                                         "XN_DEMO_LEGACY_A"),
                   "⑦ 头里新增一个枚举（模拟存量漏登记）")
        base7 = mut(SELFTEST_BASELINE_OK,
                    SELFTEST_BASELINE_OK
                    + SELFTEST_BASELINE_ENTRY.format(name="XnDemoLegacy"),
                    "⑦ 把该存量登记进基线")
        _make_selftest_fixture(r7, header=hdr7)
        b7 = _selftest_write(os.path.join(r7, "baseline.txt"), base7)
        rc7, out7 = _run_selftest_gate(r7, b7)
        chk("⑦ 存量漏登记且已在基线内 ⇒ rc=0（基线只豁免漏登记）",
            rc7 == 0 and "XnDemoLegacy" in out7,
            f"实得 rc={rc7}（须为 0）；输出：{out7}")

        # ── ⑧ 默认档（信息性）**不判红**：有缺口也 rc=0（语义未被放宽）──────
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc8 = main(["--root", r2])
        out8 = buf.getvalue()
        chk("⑧ 默认档（信息性）⇒ 有缺口也 rc=0，且缺口照列",
            rc8 == 0 and "XnDemoExtra" in out8,
            f"实得 rc={rc8}（须为 0）；输出：{out8}")
    finally:
        # ★ 临时区**用完即清**（否则下一次运行会继承上一次的垃圾）。
        shutil.rmtree(td, ignore_errors=True)

    chk("临时区已清理（跑完不留残渣给下一次运行）", not os.path.exists(td))

    if bad:
        print(f"selftest FAILED: {bad} 项失败")
        return 1
    print("selftest OK: 门禁档判据 13 组正反例全部命中预期"
          "（正例 2 + 反例 11）；11 处「把夹具改坏」的变异均已断言逐字不同"
          "（阳性对照）")
    return 0


def main(argv: List[str]) -> int:
    here = os.path.dirname(os.path.abspath(__file__))
    default_root = os.path.abspath(os.path.join(here, "..", ".."))

    ap = argparse.ArgumentParser(
        description="XN 枚举覆盖自动发现：扫描公共头，与契约测试登记表比对；"
                    "默认档＝信息性（列明细不判红），门禁档＝只对新增漏登记判红")
    ap.add_argument("--root", default=default_root, help="仓库根目录（默认：本脚本上两级）")
    ap.add_argument("--headers", default=None, help="公共头目录（默认：<root>/include/XN）")
    ap.add_argument("--registry", default=None,
                    help="枚举登记表头（默认：<root>/tests/Contract/EnumRegistry.h）")
    ap.add_argument("--layout", default=None,
                    help="布局快照用例（默认：<root>/tests/Contract/TestLayout.cpp）")
    ap.add_argument("--quiet", action="store_true", help="只输出结论，不逐条列出缺口")
    ap.add_argument("--gate", action="store_true",
                    help="门禁模式：只对**新增**漏登记判红（rc=1）；"
                         "环境/前置未就绪 rc=3（显式 SKIPPED）")
    ap.add_argument("--gate-baseline", default=None,
                    help=f"门禁基线文件（默认 <仓库根>/{GATE_BASELINE_REL}）")
    ap.add_argument("--write-gate-baseline", action="store_true",
                    help="把当前漏登记写成**门禁基线**（自举生成，不得手写）")
    ap.add_argument("--baseline-round", default="W300",
                    help="基线登记轮次（写入基线文件）")
    ap.add_argument("--baseline-owner", default="契约组",
                    help="基线登记负责人（写入基线文件）")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑判据自检（合成正反例；临时目录，**不碰主树**）")
    args = ap.parse_args(argv)

    # ★ 判据自检：**不依赖主树**（合成夹具全在临时目录里）⇒ 必须最先分派。
    if args.selftest:
        return selftest()

    root = os.path.abspath(args.root)
    headers_dir = os.path.abspath(args.headers) if args.headers else os.path.join(root, "include", "XN")
    registry = os.path.abspath(args.registry) if args.registry else \
        os.path.join(root, "tests", "Contract", "EnumRegistry.h")
    layout = os.path.abspath(args.layout) if args.layout else \
        os.path.join(root, "tests", "Contract", "TestLayout.cpp")
    baseline = os.path.abspath(args.gate_baseline) if args.gate_baseline else \
        os.path.join(root, *GATE_BASELINE_REL.split("/"))
    gate_mode = args.gate or args.write_gate_baseline

    # ★ 门禁档的前置未就绪 ⇒ **rc=3（环境档）**，绝不静默假绿；
    #   默认档沿用 rev3 的 rc=2（用法或环境错误）。
    if not os.path.isdir(headers_dir):
        msg = f"公共头目录不存在: {headers_dir}"
        if gate_mode:
            print(f"scan_enums.py: [环境 / 前置未就绪] {msg}", file=sys.stderr)
            return RC_GATE_ENV
        print(f"scan_enums.py: {msg}", file=sys.stderr)
        return 2
    if not os.path.isfile(registry):
        msg = f"枚举登记表不存在: {registry}"
        if gate_mode:
            print(f"scan_enums.py: [环境 / 前置未就绪] {msg}", file=sys.stderr)
            return RC_GATE_ENV
        print(f"scan_enums.py: {msg}", file=sys.stderr)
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
    gaps = collect_gaps(missing_enums, extra_enums, missing_members, value_mismatch,
                        missing_layout, extra_layout, struct_odr_problems, problems)
    n_gap = len(gaps)

    if not args.quiet:
        print(f"公共头目录: {headers_dir}")
        print(f"枚举登记表: {registry}")
        print(f"头内枚举: {len(hdr_enums)} 个 / {n_hdr_values} 个枚举项")
        print(f"登记表枚举: {len(reg_enums)} 个 / {n_reg_values} 个枚举项")
        for _kind, _key, msg in gaps:
            print(f"  {msg}")

    # ── 门禁档（存量基线 ＋ strict）──────────────────────────────────────────
    # ★ 刻意**独立于**默认档 ⇒ 默认档（信息性）的语义**逐字不受影响**。
    if args.write_gate_baseline:
        keys = [(k, key) for (k, key, _msg) in gaps if k in GAP_BASELINE_KINDS]
        n = write_gate_baseline(baseline, keys, args.baseline_round, args.baseline_owner)
        print(f"已写出门禁基线 {baseline}：{n} 条"
              f"（自举生成；不得手写；存量只减不增）")
        return 0
    if args.gate:
        res = gate_check(gaps, baseline)
        print(fmt_gate(res))
        return res["rc"]

    # ── 默认档（信息性）：**有缺口也不判红** ────────────────────────────────
    # ★ 为什么默认档不判红：一个**永远红**的审计器 ＝ 没有牙齿的工具——
    #   既判不出真问题（存量欠债淹没新增），也没人看它的红 ⇒ 改为
    #   「**列明细、不判红**」；**判红交给门禁档**（只对新增判红）。
    if n_gap:
        print(f"WARN 契约覆盖缺口 {n_gap} 处：头与契约测试不一致（枚举即 ABI，漏一个即未冻结）")
        print("     （信息性档：**不判红**；门禁档：--gate --gate-baseline <基线文件>）")
        return 0
    print(f"PASS 枚举覆盖一致：{len(hdr_enums)} 个枚举 / {n_hdr_values} 个枚举项全部登记")
    print(f"PASS 布局覆盖一致：{n_layout} 个带布局的结构体全部建快照")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
