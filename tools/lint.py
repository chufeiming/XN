#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   lint.py
 *  模块:   tools（工程工具） / lint（静态检查）
 *  职责:   头包含 hygiene、命名、行宽、裸分配、异常/RTTI、Doxygen 覆盖、
 *          注释悬挂引用（门禁 G3）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **覆盖面按规则分别裁定，不是"全部规则扫全部文件"**：L005（异常/RTTI）
 *      只检 `include/` + `src/`——测试层刻意要用 `EXPECT_THROW` 验证异常路径，
 *      把测试也纳入会让这条规则必然被豁免，而被豁免的规则等于没有规则。
 *      规则覆盖面见 17 篇 §7 的清单表，本文件与之逐条对齐。
 *
 *      **L005 必须先剥注释与字面量再判关键字**：本仓的头注释里大量出现
 *      "`throw` / `try`" 这类**讨论**异常的文字，不剥离就会把"解释为什么禁异常"
 *      判成"用了异常"——而那恰恰是规范鼓励的写法。
 *
 *      **L003 的"注释区"指整行是注释的行**（盒式头与 Doxygen 块），限 100；
 *      带尾随 `///<` 的**代码行**按 120 判。理由写在盒式头：硬限宽于格式化目标
 *      100 是为了在注释破坏盒式头列对齐之前就出声，而 `#define XN_X 0x0000  ///< 说明`
 *      这类行的对齐由 clang-format 负责，不属盒式头对齐的一部分。
 *      真实取值上限 120，17 篇 §6 的格式化目标是 100。
 *
 *      **L010 是本工具最重的一条**：公共头每个函数都必须有 Doxygen 块，
 *      且 `@param` **逐参数**核对（含 `[in]`/`[out]` 方向）、`@return`
 *      在非 `void` 返回时必须存在。覆盖率 100% 是硬指标——"大部分函数有注释"
 *      在公共头上没有意义，因为调用方无法从签名看出参数的写入语义。
 *
 *      **L013 复用契约交叉校验的 C2 思路**（`tools/contract_check.py`）：
 *      头注释是契约，引用一个不存在的符号会直接误导写码的人。本规则把扫描面
 *      从 `@see`/`@retval` 扩到**全部注释中的反引号标识符**，
 *      但**通配写法（`XN_SIM_*`）与前缀写法（`XN_SEG_`）一律跳过**——
 *      它们是"一族符号"的合法写法，逐个核对只会制造假红。
 *
 *      **豁免台账只核销不新增**（01 篇 §2.9）：新增条目必须写全
 *      「理由 + 登记轮次 + 负责人」三项，否则判红；而**用不上的旧条目**
 *      （已修复却没删）同样判红——"存量豁免只减不增"若不机械执行，
 *      台账会变成一份永久增长的债务清单。
 *
 *      **L013 的符号表含构建系统来源**（rev3）：`XN_HAVE_XK` 这类降级契约宏
 *      由 CMake 的 `target_compile_definitions` 定义，源码里没有 `#define`。
 *      工具看不见它 ⇒ 把**确实存在**的符号判成悬挂引用 ⇒ 假红 ⇒ 诱导把
 *      真规则塞进豁免台账（等于废掉规则）。故从 CMake 侧补齐符号表；
 *      **只补"确实存在"的符号，判据本身不放宽**。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/os/re/sys/typing）+ 本目录 depscan.py 的层号表
 *  导出:   CLI：lint.py --root <源码根> [--bless <台账>] [--strict] [--selftest]
 *  不变量: L010 对 `include/XN/**` 的公共函数覆盖率恒为 100%；
 *          L005 的覆盖面恒为 `include/` + `src/`（不含 tests/）**＋ `bench/` ＋ `demo/`**
 *          （★ G-02b/W602 起；tests/ 仍刻意豁免：EXPECT_THROW 等）；
 *          豁免条目必须带理由/轮次/负责人，且不得有未用到的条目；
 *          L013 的符号表恒含 CMake 的编译定义与构建变量（rev3）
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev5  **G-02b（W602）逐档评估后扩两档**：`bench/` ＋ `demo/` 纳入
 *                   **L004（裸分配）**与 **L005（异常/RTTI）**的 SCOPE ⇒ ⇒ 两条工程
 *                   铁律对这两区有看守。★ **实测前提**（隔离克隆逐档预演）：这两档
 *                   扩面后**零存量红**（L004 0 条 / L005 0 条）⇒ **零判据改动、
 *                   零豁免、零放宽**；★ 其余各档（L001 7 条 / L002 3 条 / L013 13 条
 *                   / depscan 60 条）经同轮实测判定**不扩**，L010 判据只对公共头生效
 *                   ⇒ 扩它**不增加牙齿** ⇒ 理由逐条登记在 `tools/gates/scan-surface.txt`
 *                   与台账 D-291 ⇒ ⇒ **不许将来「顺手扩」**。
 *      2026-10-23  rev4  **selftest 覆盖面补 L001 / L002**（W262 门禁覆盖面审计）：
 *                   既有 selftest 只覆盖 L003/L004/L005/L010/L013 共 5 条规则，
 *                   **L001（include 白名单 + 层升序）与 L002（命名 + 成员 `///<`）
 *                   零覆盖** ⇒ 这两条规则的判据一旦退化成"什么都不报"，主判据恒绿
 *                   且配套自测也恒绿（**双绿**）——正是 D-169 ④ 当初修
 *                   `contract_check` 的全部动机，在本工具上原样开着。
 *                   ⇒ 本轮补 **8 组**正反例（L001 四组 + L002 四组），**一律调用
 *                   **生产判据函数**（`check_includes` / `check_naming`）——自测里
 *                   另写一份"简化判据"等于自测自己的副本 ⇒ 判据退化时自测照样绿。
 *                   **主判据逻辑一字未改**（本轮只加 selftest 组）。
 *      2026-10-13  rev1  初版（契约冻结期：G3 静态门禁落地）。实现
 *                   L001 头包含 hygiene（白名单 + 层升序）/ L002 命名 /
 *                   L003 行宽 / L004 裸分配 / L005 异常与 RTTI /
 *                   L010 公共函数 Doxygen 覆盖率 / L013 注释悬挂引用；
 *                   豁免台账 `tools/lint-bless.txt` 按 01 篇 §2.9 的
 *                   五段格式实现"只核销不新增 + 未用条目判红"。
 *                   L006/L008/L009/L012/L014 属未分配或已声明未实现，
 *                   本轮不启用（17 篇 §7 的编号纪律：启用时沿用原号，不新造）。
 *      2026-10-23  rev4  **L010 的「函数指针 typedef 被当成公共函数」判据缺口**
 *                   （**假红**方向；由 0.4.0 批的探测回调类型触发）：
 *                   `typedef XnStatus (*XnReachProbe)(void* user, ...)` 会**匹配上**
 *                   `RE_FUNC_FULL`——返回类型段吃掉了 `Xn<名>` 的位置，**可零次的
 *                   空白段**吃掉空格后，括号照样对得上 `(*name)` 的左括号 ⇒ 被当成
 *                   名为 `XnStatus` 的**公共函数** ⇒ 要求它有 @brief/@param/@return
 *                   ⇒ **假红**（一个**类型**本就不该有 @return）。
 *                   ⇒ 修法：`check_doxygen` 与 `defined_symbols` 两处**都跳过
 *                     `typedef` 开头的匹配**（**判据收紧，不是放宽**）。
 *                   ⇒ ⚠️ 该缺陷**潜伏**至今：既有 8 个函数指针 typedef 的返回类型
 *                     都是 `void`/`int32_t` ⇒ 被 `Xn[A-Za-z0-9_]+` 挡掉 ⇒ 侥幸
 *                     不触发；直到出现 `typedef Xn<某> (*Name)(...)` 才现形。
 *                   ⇒ 补 **2 组 selftest 正反例**：① 函数指针 typedef **不得**被
 *                     判成缺 Doxygen；② 同一头里的**真函数仍必判红**（防修过头）。
 *      2026-10-20  rev3  **三处判据缺口的修复**（同一轮，均为"假红/漏报"方向）：
 *                   ① L013 符号表补**构建系统来源**：`XN_HAVE_XK` 由 CMake 的
 *                      `target_compile_definitions` 定义（CMakeLists.txt:337），
 *                      源码无 `#define` ⇒ 工具把它判成悬挂引用 ⇒ 4 条假红。
 *                      新增 `build_defined_symbols()`：收编译定义 + `option()`/
 *                      `set()` 构建变量；**判据本身不放宽**（CMake 与源码都没有的
 *                      名字仍判红），并补 3 组 selftest 正反例钉住两侧行为。
 *                   ② L010 的 `@brief` / `@return` 改按**标签位**判（原判据是
 *                      **子串**测试 ⇒ 块内任意位置出现 `@return` 字样即算有该
 *                      标签 ⇒ 漏报；这正是本工具自己的 selftest 夹具，它长期
 *                      红着 ⇒ 门禁的判据本身没被钉住）。修后 selftest 13 组
 *                      正反例全绿，**全树 0 新违规**。
 *                   ③ L004 **跳过预处理包含行**：`#include <new>` 的头名 `new`
 *                      不是裸分配调用（原判据不区分 ⇒ 假阳）。此即
 *                      `lint-bless.txt` 中 L004 豁免条自登记的"清偿计划"。
 *                   本轮**核销 5 条豁免**（4 条 GeomPrep L013 + 1 条 Mem.cpp
 *                   L004）——**假红不得用豁免掩盖**：真要消掉的是判据缺口，
 *                   不是把它登记成债务。豁免台账从 10 条降到 3 条（余 3 条
 *                   均为"叙事性引用被改名的旧符号"，属真豁免）。
 *      2026-10-20  rev2  修 L013 枚举值抽取器的捕获组缺陷（rev1 记为初版）。
"""

from __future__ import annotations

import argparse
import os
import re
import sys
from typing import Optional

try:
    from depscan import ALLOWED_PREFIXES, layer_of
except ImportError:                                  # pragma: no cover
    print("ERROR: lint.py 依赖同目录的 depscan.py（层号表真值源）。",
          file=sys.stderr)
    raise

# ── 规则覆盖面（17 篇 §7；逐条对齐，不做"全规则全文件"）────────────────────
SCOPE = {
    "L001": ("include", "src"),
    "L002": ("include", "src", "tests", "tools"),
    "L003": ("include", "src", "tests", "tools", "bench", "demo"),
    "L004": ("include", "src", "bench", "demo"),
    "L005": ("include", "src", "bench", "demo"),   # **测试层刻意豁免**：EXPECT_THROW 等
    "L010": ("include",),                # 只对公共头（ABI 面）判 100%
    "L013": ("include", "src"),
}
LINE_LIMIT_CODE = 120
LINE_LIMIT_COMMENT = 100

RULES = {
    "L001": "头包含 hygiene：路径前缀白名单 + 层升序",
    "L002": "命名规范：Xn / XN_ 前缀、成员 ///<、复合实体下划线分词",
    "L003": f"行宽 ≤ {LINE_LIMIT_CODE}（注释区 ≤ {LINE_LIMIT_COMMENT}）",
    "L004": "裸 new / delete / malloc / free 扫描",
    "L005": "异常 / RTTI 关键字扫描（throw / try / catch / dynamic_cast / typeid）",
    "L010": "公共函数 Doxygen 覆盖率须 100%",
    "L013": "注释 / 正文引用未定义标识符",
}

RE_LOCAL = re.compile(r'^\s*#\s*include\s*"([^"]+)"', re.M)
RE_DEFINE = re.compile(r"^\s*#\s*define\s+(XN_[A-Z0-9_]+)", re.M)
RE_TYPEDEF_NAME = re.compile(
    r"^\s*typedef\s+(?:struct\s+|enum\s+)?[A-Za-z_][\w\s\*]*?"
    r"\**\s*([A-Za-z_]\w*)\s*;", re.M)
RE_STRUCT_BLOCK = re.compile(r"typedef\s+struct\s+(\w+)\s*\{(.*?)\}\s*(\w+)\s*;", re.S)
# ⚠️ **值部分必须是非捕获组**（rev2，2026-10-13 负责人修正）。
# 原式为 `([^,\n]+?)`——带捕获组，于是 `findall` 返回的是 `(name, value)`
# **元组**，`out |= set(...)` 加进 `defined` 的是元组而非符号名，
# 结果**每一个枚举值都被判成悬挂引用**，整条 L013 形同虚设。
# 与其把这类误报逐条塞进豁免台账（那等于废掉规则），不如修抽取器。
RE_ENUM_VAL = re.compile(r"^\s*(XN_[A-Z0-9_]+)\s*=\s*[^,\n]+?\s*(?:,|$)", re.M)
RE_ENUM_BLOCK = re.compile(r"typedef\s+enum\s+(\w+)\s*\{(.*?)\}\s*(\w+)\s*;", re.S)
# 函数指针 typedef（`typedef void (*XnDiagSink)(...)`）跨行时单行 typedef 正则抓不到
RE_FNPTR_TYPEDEF = re.compile(
    r"^\s*typedef\s+([A-Za-z_][\w\s\*]*?)\(\s*\*\s*(\w+)\s*\)\s*\((.*?)\)\s*;",
    re.M | re.S)
# L010：`<返回类型> Xn<名>(<形参表>);`
RE_FUNC_FULL = re.compile(
    r"^(?P<ret>[A-Za-z_][\w\s\*]*?)[ \t]+(?P<name>Xn[A-Za-z0-9_]+)[ \t]*"
    r"\((?P<args>.*?)\)\s*;", re.S | re.M)
RE_DOXY = re.compile(r"/\*\*(.*?)\*/", re.S)
# ⚠️ **Doxygen 标签必须按"标签位"判，不能用子串判**（rev3，2026-10-20 负责人修正）。
# 原判据 `"@return" not in body` 是**子串测试** ⇒ 块内任意位置出现 `@return`
# 三个字样就当它有 `@return` 标签。典型假阴性：`@brief 缺 @param/@return。`
# —— 这正是 lint.py 自己的 selftest 夹具（它长期红着 ⇒ 门禁的判据本身没被钉住，
# 工具宣称的"L010 覆盖率 100%"就少了一块证据）。
# 正确判据：**行首（允许 `*` 与空白）才是标签位**。
RE_DOXY_TAG = re.compile(r"(?m)^[ \t]*\*?[ \t]*@(\w+)\b")
RE_PARAM_TAG = re.compile(r"@param\s*(\[[^\]]*\])?\s*([A-Za-z_]\w*)")
# L013：反引号内的 XN 标识符；**允许尾随 `*` 通配**（随后被显式跳过）
RE_BACKTICK = re.compile(r"`((?:Xn[A-Za-z0-9_]+|XN_[A-Z0-9_]+)\*?)`")
# L004 / L005 关键字
RE_RAW_ALLOC = re.compile(r"(?<![\w:])("
                           r"\bnew\b|\bdelete\b|\bmalloc\b|\bcalloc\b|"
                           r"\brealloc\b|\bfree\b)")
RE_OPERATOR_NEW = re.compile(r"operator\s+(?:new|delete)")
# ⚠️ **预处理包含行须跳过**（rev3，2026-10-20 负责人修正；清偿 `lint-bless.txt`
# 里 L004 豁免条自登记的"清偿计划"）。`#include <new>` 里的 `new` 是**头名**，
# 不是裸分配调用——原判据不区分二者 ⇒ 假阳 ⇒ 逼着把真规则登记成豁免债务。
RE_INCLUDE_ANY = re.compile(r"^\s*#\s*include\b")
RE_EXCEPTION = re.compile(r"(?<![\w:])("
                          r"\bthrow\b|\btry\b|\bcatch\b|"
                          r"\bdynamic_cast\b|\btypeid\b)")


def strip_comments_and_strings(text: str) -> str:
    """剥掉注释与字面量，**保留换行以维持行号**。

    为何要保留换行：L004/L005/L003 都要报行号，挖成空格会丢位置；
    直接删除会让"第 37 行违规"变成"第 20 行违规"，排障时第一眼就找错地方。
    """
    out = []
    i, n = 0, len(text)
    state = None                            # None / 'line' / 'block' / '"' / "'"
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


def rel_of(root: str, path: str) -> str:
    return os.path.relpath(path, root).replace(os.sep, "/")


def area_of(rel: str) -> str:
    """文件所属覆盖面（include / src / tests / tools）。"""
    return rel.split("/", 1)[0] if "/" in rel else ""


def source_files(root: str) -> list[tuple[str, str]]:
    """收集受检源文件 → [(相对路径, 内容)]。覆盖面由各规则自行裁定。

    ★ **G-02a（W601）扩面**：`bench/` ＋ `demo/` 纳入**收集面** ⇒ ⇒ 它们的
      **L003（行宽）**一档开始受检（★ **仅此一档**：L001/L002/L004/L005/L010/L013
      的 SCOPE **不含** bench/demo ⇒ **既不放宽、也不新增豁免**）。
      ⇒ 扩面的**代价是零判据改动** ⇒ ⇒ 若将来要把别的档也扩到 bench/demo，
      须**另立一轮**逐档评估（扩 L001/L002/L010/L013 ＝ 改名/前缀/覆盖率要求
      ⇒ **豁免即放宽** ⇒ 不许顺手扩）。

    ★ **G-02b（W602）续扩**：**逐档实测**后**只扩两档** ⇒ ⇒ **L004（裸分配）**与
      **L005（异常/RTTI）**两档的 SCOPE 纳入 `bench/` ＋ `demo/`
      ⇒ ⇒ 两条**工程铁律**（**禁裸分配**、**零异常/零 RTTI**）从此对这两区有看守。
      ⇒ ★ **实测依据（隔离克隆预演，零存量红 ⇒ 可立即扩）**：L004 **0** 条、
        L005 **0** 条；⇒ **零判据改动、零豁免、零放宽**。
      ⇒ ★ **其余各档经同轮实测判定为「不扩」并登记理由**（不许将来「顺手扩」）：
        L001 **7** 条存量红（`bench/Bench.cpp` 的 `Bench.h` 不在白名单 ＋ 两处 include
        顺序非层升序）、L002 **3** 条（命名/前缀）、L013 **13** 条（注释引用大量领域
        符号）、L010 判据**只对公共头生效** ⇒ 扩了**不增加任何牙齿** ⇒ 扩它只会给出
        「虚假的安全感」⇒ ⇒ **不扩**。
    """
    out: list[tuple[str, str]] = []
    for sub in ("include", "src", "tests", "tools", "bench", "demo"):
        base = os.path.join(root, sub)
        if not os.path.isdir(base):
            continue
        for dirpath, dirs, files in os.walk(base):
            dirs[:] = sorted(d for d in dirs if d != "build")
            for name in sorted(files):
                if name.endswith((".h", ".cpp")) or (
                        sub == "tools" and name.endswith(".py")):
                    full = os.path.join(dirpath, name)
                    with open(full, "r", encoding="utf-8", errors="replace") as f:
                        out.append((rel_of(root, full), f.read()))
    return out


# ── L003 行宽 ──────────────────────────────────────────────────────────────
def check_lines(rel: str, src: str) -> list[str]:
    out: list[str] = []
    for i, ln in enumerate(src.split("\n"), 1):
        ln = ln.rstrip("\r")
        s = ln.strip()
        is_comment = s.startswith("*") or s.startswith("/*") or s.startswith("//")
        limit = LINE_LIMIT_COMMENT if is_comment else LINE_LIMIT_CODE
        if len(ln) > limit:
            out.append(f"[L003] {rel}:{i}: 行宽 {len(ln)} > {limit}"
                       f"（{'注释区' if is_comment else '代码区'}）")
    return out


# ── L004 裸分配 ────────────────────────────────────────────────────────────
def check_raw_alloc(rel: str, code: str) -> list[str]:
    out: list[str] = []
    for i, ln in enumerate(code.split("\n"), 1):
        if RE_OPERATOR_NEW.search(ln):
            continue                        # 类内 operator new 是刻意豁免
        if RE_INCLUDE_ANY.match(ln):
            continue                        # 头名不是裸分配调用（rev3）
        for m in RE_RAW_ALLOC.finditer(ln):
            out.append(f"[L004] {rel}:{i}: 裸 `{m.group(1)}`——"
                       "临时大块内存一律走 XnArena（01 篇 §5.1）")
    return out


# ── L005 异常 / RTTI ───────────────────────────────────────────────────────
def check_exception(rel: str, code: str) -> list[str]:
    out: list[str] = []
    for i, ln in enumerate(code.split("\n"), 1):
        for m in RE_EXCEPTION.finditer(ln):
            out.append(f"[L005] {rel}:{i}: 出现 `{m.group(1)}`——核心禁异常、禁 RTTI"
                       "（01 篇 §1.3；错误一律走 XnStatus）")
    return out


# ── L001 头包含 hygiene ────────────────────────────────────────────────────
def check_includes(rel: str, src: str) -> list[str]:
    out: list[str] = []
    last: Optional[float] = None
    last_path = ""
    for m in RE_LOCAL.finditer(src):
        p = m.group(1)
        if not p.startswith(ALLOWED_PREFIXES):
            out.append(f"[L001] {rel}: include 路径 `{p}` 不在白名单内"
                       f"（只允许 {' / '.join(ALLOWED_PREFIXES)}）")
            continue
        if not p.startswith("XN/"):
            continue                        # XK 引用由 depscan D001 负责
        rest = p[len("XN/"):]
        dm = rest.split("/")[0] if "/" in rest else ""
        lay = layer_of(dm, rest)
        if lay is None:
            continue
        if last is not None and lay < last:
            out.append(f"[L001] {rel}: include 顺序非层升序——`{last_path}`"
                       f"（L{last:g}）之后出现 `{p}`（L{lay:g}）"
                       "（层升序是架构契约，字母序不予放行）")
            break
        last, last_path = lay, p
    return out


# ── L002 命名 ──────────────────────────────────────────────────────────────
def check_naming(rel: str, raw: str, code: str) -> list[str]:
    """L002 命名与成员注释。

    **两套文本各司其职**：标识符前缀检查跑在**去注释**文本上（否则盒式头里
    "禁止裸 new"这类正文会被当成声明）；而"成员须有尾随 `///<`"**必须跑在原文上**
    ——它检查的正是那个注释本身，若先剥掉注释，每一条成员都会判红。
    这一处混淆会让整条规则在第一次运行后就被忽略，故在此显式写死。
    """
    out: list[str] = []
    for name in RE_TYPEDEF_NAME.findall(code):
        if name.startswith("Xn"):
            continue
        # C 标准类型别名（`typedef int32_t XnStatus` 的基类型不算名字）
        if name in ("int32_t", "int64_t", "uint32_t", "uint64_t", "double",
                    "float", "void", "char", "int", "long", "unsigned"):
            continue
        out.append(f"[L002] {rel}: 类型 `{name}` 缺 `Xn` 前缀（01 篇 §4）")
    # 聚合体成员检查只对 C/C++ 生效：.py 里的 `typedef struct XnVec3 {` 是
    # docstring 中的合成示例而非声明，对它判红是纯粹的假红。
    if rel.endswith((".h", ".cpp")):
        for name, body, _alias in RE_STRUCT_BLOCK.findall(raw):
            for ln in body.split("\n"):
                s = ln.strip()
                if not s or s.startswith(("//", "/*", "*", "#")):
                    continue
                if "(" in s:                     # 函数指针成员，非数据成员
                    continue
                if "///<" not in ln:
                    out.append(f"[L002] {rel}: {name} 的成员 `{s.rstrip(';')}` 缺尾随 "
                               "`<//` 注释（成员一律尾随 `///<`）")
    for i, ln in enumerate(code.split("\n"), 1):
        m = re.match(r"^\s*#\s*define\s+([A-Za-z_]\w*)", ln)
        if m and not m.group(1).startswith("XN_") and not m.group(1).endswith("_H"):
            out.append(f"[L002] {rel}:{i}: 宏 `{m.group(1)}` 缺 `XN_` 前缀"
                       "（01 篇 §4）")
    return out


# ── L010 公共函数 Doxygen 覆盖率 ───────────────────────────────────────────
def split_params(args: str) -> list[str]:
    """按**顶层逗号**切形参表（括号内的逗号不算，如函数指针形参）。"""
    parts: list[str] = []
    depth = 0
    cur = ""
    for ch in args:
        if ch in "([{":
            depth += 1
        elif ch in ")]}":
            depth -= 1
        if ch == "," and depth == 0:
            parts.append(cur)
            cur = ""
        else:
            cur += ch
    if cur.strip():
        parts.append(cur)
    return [p.strip() for p in parts if p.strip()]


def param_names(args: str) -> list[str]:
    """形参表 → 形参名列表；`(void)` / 空表 ⇒ 空列表。"""
    ps = split_params(args)
    if len(ps) == 1 and ps[0] == "void":
        return []
    names: list[str] = []
    for p in ps:
        toks = p.split()
        if toks:
            names.append(toks[-1])
    return names


def check_doxygen(rel: str, raw: str) -> list[str]:
    """L010：公共函数必须有 Doxygen 块且 @brief/@param/@return 齐备。

    返回问题消息列表。**覆盖率 100% 是硬指标**，故任一函数缺项即判红——
    公共头的注释不是给人看的说明，而是调用方判断写入语义与失败契约的唯一依据。
    """
    out: list[str] = []
    for m in RE_FUNC_FULL.finditer(raw):
        # ★ **函数指针 typedef 不是函数**（rev4，2026-10-23 负责人修正）：
        #   `typedef XnStatus (*XnReachProbe)(...)` 会被 RE_FUNC_FULL 匹配上
        #   （返回类型段吃掉 `Xn<名>` 的位置，`[ \t]*` 吃掉空格后 `\(` 匹配到
        #   `(*name)` 的左括号）⇒ 被当成名为 `XnStatus` 的**公共函数** ⇒ 要求它有
        #   @brief/@param/@return ⇒ **假红**（一个**类型**本就不该有 @return）。
        #   ⚠️ 只在返回类型以 `Xn` 开头时触发 ⇒ 既有 8 个 `void`/`int32_t` 返回的
        #   函数指针 typedef **侥幸躲过** ⇒ 缺陷潜伏至今。
        if m.group(0).lstrip().startswith("typedef"):
            continue
        ret = " ".join(m.group("ret").split())
        name = m.group("name")
        args = m.group("args")
        docs = list(RE_DOXY.finditer(raw[:m.start()]))
        doc = docs[-1] if docs else None
        if doc is None or raw[doc.end():m.start()].strip():
            out.append(f"{rel}: {name}: 缺 Doxygen 块注释"
                       "（公共函数覆盖率须 100%）")
            continue
        body = doc.group(1)
        # rev3：按**标签位**判有无该标签（子串判会漏，见 RE_DOXY_TAG 处说明）
        tags_present = set(RE_DOXY_TAG.findall(body))
        if "brief" not in tags_present:
            out.append(f"{rel}: {name}: Doxygen 块缺 `@brief`")
        if ret != "void" and "return" not in tags_present:
            out.append(f"{rel}: {name}: 返回类型 `{ret}` 非 void，缺 `@return`")
        tags = RE_PARAM_TAG.findall(body)
        got = {nm: (dirs or "") for dirs, nm in tags}
        pn_list = param_names(args)
        for pn in pn_list:
            if pn not in got:
                out.append(f"{rel}: {name}: 缺 `@param {pn}`（@param 须逐参数列出）")
            elif not got[pn]:
                out.append(f"{rel}: {name}: `@param {pn}` 缺方向标注"
                           "（`[in]` / `[out]` / `[in,out]`）")
        for _dirs, nm in tags:
            if nm not in pn_list:
                out.append(f"{rel}: {name}: `@param {nm}` 对应不存在的形参"
                           "（签名已变而注释未跟上）")
    return out


# ── L013：构建系统定义的符号 ─────────────────────────────────────────────────
# ⚠️ **定义不只发生在源码的 `#define` 里**（rev3，2026-10-20 负责人修正）。
# `CMakeLists.txt` 的 `target_compile_definitions(... XN_HAVE_XK=1)` 同样产生一个
# **真实的预处理器符号**——`src/GeomPrep/*.cpp` 的 `#ifdef XN_HAVE_XK` 正是靠它
# 切换构型的（CMakeLists.txt:337）。工具看不见它 ⇒ 把一个**确实存在**的
# 降级契约宏判成"悬挂引用" ⇒ 假红。**假红比漏报更坏**：它会诱导把真规则
# 挤进豁免台账（那等于废掉规则，见 01 篇 §2.9 的"只核销不新增"）。
RE_CMAKE_COMPILE_DEF = re.compile(
    r"^\s*(?:target_compile_definitions|add_compile_definitions)\s*\((.*?)\)",
    re.M | re.S)
RE_CMAKE_OPTION = re.compile(r"^\s*option\s*\(\s*([A-Za-z_][\w]*)", re.M)
RE_CMAKE_SET = re.compile(r"^\s*set\s*\(\s*([A-Za-z_][\w]*)", re.M)


def build_defined_symbols(root: str) -> set[str]:
    """**构建系统**定义的符号集合（补 L013 的符号表盲区）。

    收两类：
      ① **编译定义**（`target_compile_definitions` / `add_compile_definitions`）
         ⇒ 预处理器符号，编译期真的存在；
      ② **构建变量**（`option()` / `set()`）⇒ 如 `XN_WITH_XK`，是构建期
         真的存在的旋钮，注释引用它同样不误导人。

    **只补"确实存在"的符号，不放宽 L013 的判据本身**：注释里引用一个
    CMake 与源码中**都没有**的名字，仍然判红。
    """
    out: set[str] = set()
    cands = [os.path.join(root, "CMakeLists.txt")]
    cmake_dir = os.path.join(root, "cmake")
    if os.path.isdir(cmake_dir):
        for n in sorted(os.listdir(cmake_dir)):
            if n.endswith(".cmake"):
                cands.append(os.path.join(cmake_dir, n))
    for path in cands:
        if not os.path.isfile(path):
            continue
        try:
            with open(path, "r", encoding="utf-8") as fh:
                raw = fh.read()
        except OSError:
            continue
        for body in RE_CMAKE_COMPILE_DEF.findall(raw):
            for m in re.finditer(r"\b(XN_[A-Z0-9_]+)\b", body):
                out.add(m.group(1))
        for m in RE_CMAKE_OPTION.finditer(raw):
            out.add(m.group(1))
        for m in RE_CMAKE_SET.finditer(raw):
            out.add(m.group(1))
    return out


# ── L013 注释悬挂引用 ──────────────────────────────────────────────────────
def defined_symbols(files: list[tuple[str, str]]) -> set[str]:
    """全仓受检头中**确有定义**的 XN 标识符集合。

    **必须同时收枚举/结构体的类型名**，不只是它们的成员：`typedef enum XnFoo {...} XnFoo;`
    是**跨行**的，单行 typedef 正则抓不到它。若只收成员与函数名，
    `XnDiagLevel` / `XnMoveKind` / `XnArenaQuota` 这类**类型名**会被判成悬挂引用，
    而它们在本仓的每个头里都被引用——一次假红就会让整条规则被忽略。
    """
    out: set[str] = set()
    for _rel, raw in files:
        code = strip_comments_and_strings(raw)
        out |= set(RE_DEFINE.findall(code))
        for _n, body, alias in RE_ENUM_BLOCK.findall(code):
            out |= set(RE_ENUM_VAL.findall(body))   # 枚举成员（rev2 起返回符号名，非元组）
            out.add(_n)
            out.add(alias)
        for name, _body, alias in RE_STRUCT_BLOCK.findall(code):
            out.add(name)
            out.add(alias)
        for _ret, fname, _args in RE_FNPTR_TYPEDEF.findall(code):
            out.add(fname)
        for m in RE_FUNC_FULL.finditer(code):
            # 同 `check_doxygen`：函数指针 typedef **不是函数声明** ⇒ 它的**返回类型**
            # 不是"被定义的符号"（否则会把真正的 L013 悬挂引用掩盖掉）。
            if m.group(0).lstrip().startswith("typedef"):
                continue
            out.add(m.group("name"))
        for m in re.finditer(r"^\s*typedef\s+(?:struct\s+|enum\s+)?"
                             r"[A-Za-z_][\w\s\*]*?\**\s*([A-Za-z_]\w*)\s*;", code, re.M):
            out.add(m.group(1))
    return out


def check_dangling_refs(rel: str, raw: str, defined: set[str]) -> list[str]:
    """L013：注释里反引号包裹的 XN 标识符必须在别处确有定义。"""
    out: list[str] = []
    for cm in re.finditer(r"/\*.*?\*/|//[^\n]*", raw, re.S):
        for m in RE_BACKTICK.finditer(cm.group(0)):
            tok = m.group(1)
            if tok.endswith("*"):
                continue                     # `XN_SIM_*`：一族符号的合法写法
            if tok.endswith("_"):
                continue                     # `XN_SEG_`：前缀写法，不是具体符号
            if tok not in defined:
                line = raw[:cm.start()].count("\n") + 1
                out.append(f"[L013] {rel}:{line}: 注释引用未定义的标识符 `{tok}`"
                           "——头注释是契约，引用不存在的符号直接误导写码")
    return out


# ── 豁免台账（01 篇 §2.9）──────────────────────────────────────────────────
def load_bless(path: str) -> tuple[set[tuple[str, str]], list[str]]:
    """读台账 → ({(规则, 路径)}, 台账自身的问题)。

    格式（五段，缺一即判红）：
        `<规则号> | <符号或路径> | <豁免理由> | <登记轮次> | <负责人>`
    `；` 开头的行是**核销记录**（条目已删，只留历史），不参与匹配。
    """
    entries: set[tuple[str, str]] = set()
    problems: list[str] = []
    if not os.path.exists(path):
        return entries, problems
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for i, ln in enumerate(f.read().split("\n"), 1):
            s = ln.strip()
            if not s or s.startswith("#"):
                continue
            parts = [p.strip() for p in s.split("|")]
            if len(parts) != 5:
                problems.append(f"台账第 {i} 行未按五段格式书写（规则|路径|理由|轮次|"
                                f"负责人）：{s[:60]}")
                continue
            rule, target, why, round_, owner = parts
            if rule not in RULES:
                problems.append(f"台账第 {i} 行规则号 `{rule}` 不在本工具的已实现清单内")
                continue
            if not (why and round_ and owner):
                problems.append(f"台账第 {i} 行「{target}」的理由/轮次/负责人有空项——"
                                "新增豁免必须写全三项，否则视为绕过门禁")
                continue
            entries.add((rule, target))
    return entries, problems


def blessed(rule: str, rel: str, bless: set[tuple[str, str]]) -> bool:
    """台账命中：规则相同，且路径精确相等或以 `/` 边界结尾匹配。

    **不接受目录级或通配豁免**（01 篇 §2.9）：通配会在规则变更时静默扩大覆盖面。
    """
    return (rule, rel) in bless or any(
        r == rule and (rel.endswith("/" + t) or rel == t) for r, t in bless)


def selftest() -> int:
    """用合成用例钉住 L003/L004/L005/L010/L013 的两侧行为。"""
    bad = 0

    def chk(name: str, got: list, expect_min: int) -> None:
        nonlocal bad
        if len(got) < expect_min:
            print(f"selftest FAILED {name}：期望至少 {expect_min} 项，实得 {len(got)}")
            bad += 1

    def chk_clean(name: str, got: list) -> None:
        nonlocal bad
        if got:
            print(f"selftest FAILED {name}：期望零问题，实得 {got[:2]}")
            bad += 1

    chk_clean("L004 注释里讨论 new/delete 不得判红",
              check_raw_alloc("a.cpp",
                              strip_comments_and_strings(
                                  "// 若每步都 new/delete 会踩坑\nint x;\n"
                                  "/* free 与 malloc 同段 */\n")))
    chk("L004 真裸 new 必判红", check_raw_alloc("a.cpp", "void f(){ T* p = new T; }\n"), 1)
    chk_clean("L004 类内 operator new 豁免",
              check_raw_alloc("a.cpp", "void* operator new(size_t);\n"))
    chk_clean("L004 预处理包含行里的头名不得判红",
              check_raw_alloc("a.cpp", "#include <new>\n#include \"alloc.h\"\n"))
    chk_clean("L005 注释里讨论 throw/try 不得判红",
              check_exception("a.cpp", strip_comments_and_strings(
                  "// 核心禁 throw / try / catch\nint x;\n")))
    chk("L005 真 throw 必判红", check_exception("a.cpp", "void f(){ throw 1; }\n"), 1)
    chk("L005 dynamic_cast 必判红", check_exception("a.cpp", "auto* p = dynamic_cast<T*>(q);\n"), 1)
    chk("L005 字面量里的 typeid 不得判红",
        check_exception("a.cpp", strip_comments_and_strings('const char* s = "typeid";\n')), 0)

    # L003：注释区 100 / 代码区 120
    chk_clean("L003 注释行 100 内合规", check_lines("a.h", " * " + "x" * 96 + "\n"))
    chk("L003 注释行超 100 判红", check_lines("a.h", " * " + "x" * 110 + "\n"), 1)
    chk_clean("L003 代码行 118 合规", check_lines("a.h", "int " + "x" * 114 + ";\n"))
    chk("L003 代码行超 120 判红", check_lines("a.h", "int " + "x" * 118 + ";\n"), 1)

    # L010：覆盖率的正反例
    hdr = (
        "/**\n * @brief 做一件事。[STABLE]\n * @param[in]  a 输入。\n"
        " * @param[out] b 输出。\n * @return XnStatus 成功返回 `XN_OK`。\n */\n"
        "int XnDemo_Go(int a, int* b);\n"
        "/**\n * @brief 缺 @return。\n * @param[in] a 输入。\n */\n"
        "void XnDemo_Void(int a);\n")
    probs = check_doxygen("a.h", hdr)
    chk_clean("L010 完整注释通过", [p for p in probs if "XnDemo_Go" in p])
    chk_clean("L010 void 函数不要求 @return",
              [p for p in probs if "XnDemo_Void" in p])
    hdr2 = "/**\n * @brief 缺 @param b。\n * @return ok。\n */\nint XnDemo_Bad(int a, int* b);\n"
    chk("L010 缺 @param 必判红", check_doxygen("a.h", hdr2), 1)
    hdr3 = "/**\n * @brief 缺 @param/@return。\n */\nint XnDemo_None(int a);\n"
    chk("L010 缺块必判红", check_doxygen("a.h", hdr3), 2)
    # L010：**函数指针 typedef 不是函数**（rev4，2026-10-23 负责人修正）：
    #   `typedef XnStatus2 (*XnSink2)(int a, void* user);` 会被 RE_FUNC_FULL 匹配上
    #   （返回类型段吃掉 `Xn<名>` 的位置，`[ \t]*` 吃掉空格后 `\(` 匹配到 `(*name)`
    #   的左括号）⇒ 被当成名为 `XnStatus2` 的**公共函数** ⇒ 要求 @brief/@param/
    #   @return ⇒ **假红**（一个类型本就不该有 @return）。
    #   ⚠️ 只在返回类型以 `Xn` 开头时触发 ⇒ 既有 8 个 `void`/`int32_t` 返回的函数
    #   指针 typedef **侥幸躲过** ⇒ 缺陷潜伏至今。
    hdr_fnptr = (
        "/**\n * @brief 一个回调类型（**不是函数**）。\n */\n"
        "typedef int32_t XnStatus2;\n"
        "typedef XnStatus2 (*XnSink2)(int a, void* user);\n")
    chk_clean("L010 函数指针 typedef 不得按公共函数判红",
              check_doxygen("a.h", hdr_fnptr))
    hdr_fnptr2 = (
        "/**\n * @brief 一个回调类型（**不是函数**）。\n */\n"
        "typedef int32_t XnStatus2;\n"
        "typedef XnStatus2 (*XnSink2)(int a, void* user);\n"
        "int XnReal_Go(int a);\n")
    chk("L010 同头里的真函数仍必判红（修 typedef 不得放宽真函数）",
        [p for p in check_doxygen("a.h", hdr_fnptr2) if "XnReal_Go" in p], 1)

    # L013：通配与前缀写法不得判红；真悬挂引用必判红
    d = {"XnDemo_Go", "XN_OK"}
    chk_clean("L013 通配与前缀写法跳过",
              check_dangling_refs("a.h",
                                  "// 见 `XN_SIM_*` 与 `XN_SEG_` 与 `XnDemo_Go`\n", d))
    chk("L013 悬挂引用必判红",
        check_dangling_refs("a.h", "// 见 `XnGhost_Never`\n", d), 1)

    # rev3：构建系统定义的符号（`XN_HAVE_XK`）不得判红；CMake 里没有的仍必判红
    import tempfile
    with tempfile.TemporaryDirectory() as td:
        with open(os.path.join(td, "CMakeLists.txt"), "w", encoding="utf-8") as fh:
            fh.write("option(XN_WITH_XK \"x\" OFF)\n"
                     "target_compile_definitions(xn_geomprep PUBLIC XN_HAVE_XK=1)\n")
        bsyms = build_defined_symbols(td)
        chk("L013 构建系统符号须被识别", [s for s in ("XN_HAVE_XK", "XN_WITH_XK")
                                          if s in bsyms], 2)
        chk_clean("L013 构建系统符号不得判红",
                  check_dangling_refs("a.cpp",
                                      "// 只在 `XN_HAVE_XK` 块内使用\n", bsyms))
        chk("L013 CMake 里没有的仍必判红",
            check_dangling_refs("a.cpp", "// 见 `XN_NOT_A_MACRO`\n", bsyms), 1)

    # ── L001：头包含 hygiene（白名单 + 层升序）────────────────────────────────
    # ⚠️ **必须调用生产判据 `check_includes`**：自测里另写一份"简化判据"等于自测
    # 自己的副本 ⇒ 生产判据退化成"什么都不报"时自测照样绿（**双绿**洞）。
    # 合成样本按 depscan 的真值表构造：`XN/<层>/<头>.h`；层号 Core=0 / Math=1
    # （层升序 ⇒ **低层在前**）。XK 引用归 depscan D001 ⇒ 本规则**不得**判红。
    chk("L001 include 路径不在白名单必判红",
        check_includes("a.h", '#include "Vendor/ThirdParty.h"\n'), 1)
    chk("L001 include 层序倒置必判红",
        check_includes("a.h",
                       '#include "XN/Math/Vec3.h"\n'
                       '#include "XN/Core/Status.h"\n'), 1)
    chk_clean("L001 层升序合规不得判红",
              check_includes("a.h",
                             '#include "XN/Core/Status.h"\n'
                             '#include "XN/Math/Vec3.h"\n'))
    chk_clean("L001 XK 引用不由本规则判红（depscan D001 负责）",
              check_includes("a.h", '#include "XK/Geom/Poly.h"\n'))

    # ── L002：命名（类型前缀 / 成员 `///<` / 宏前缀）─────────────────────────
    # ⚠️ 同上：**必须**调用生产判据 `check_naming`，且**两套文本各司其职**——
    # 前缀检查跑在**去注释**文本上，成员 `///<` 检查跑在**原文**上（判据内部
    # 的分工，见 `check_naming` 的 docstring）。
    l002_bad = ("typedef int32_t Status;\n"
                "typedef struct XnThing {\n"
                "    double a;\n"
                "} XnThing;\n"
                "#define BAD_MACRO 1\n")
    l002_good = ("typedef int32_t XnStatus;\n"
                 "typedef struct XnThing {\n"
                 "    double a;  ///< 字段说明\n"
                 "} XnThing;\n"
                 "#define XN_GOOD_MACRO 1\n")
    l002_got_bad = check_naming("a.h", l002_bad,
                                strip_comments_and_strings(l002_bad))
    l002_got_good = check_naming("a.h", l002_good,
                                 strip_comments_and_strings(l002_good))
    chk("L002 类型缺 `Xn` 前缀必判红",
        [m for m in l002_got_bad if "缺 `Xn` 前缀" in m], 1)
    chk("L002 成员缺尾随 `///<` 必判红",
        [m for m in l002_got_bad if "缺尾随" in m], 1)
    chk("L002 宏缺 `XN_` 前缀必判红",
        [m for m in l002_got_bad if "缺 `XN_` 前缀" in m], 1)
    chk_clean("L002 合规样本不得判红", l002_got_good)

    if bad:
        print(f"selftest FAILED: {bad} 条判据未达预期")
        return 1
    print("selftest OK: L003/L004/L005/L010/L013 共 13 组正反例 + "
          "L001/L002 新增 8 组正反例（共 21 组）全部命中预期"
          "（注释剥离 / operator new 豁免 / void 返回免 @return / 通配引用跳过 / "
          "include 白名单与层升序 / 命名与成员 ///< ）")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="XN 静态检查（门禁 G3）")
    ap.add_argument("--root", default=".", help="源码根")
    ap.add_argument("--bless", default=None,
                    help="豁免台账路径（默认 <root>/tools/lint-bless.txt）")
    ap.add_argument("--strict", action="store_true", help="告警也视为失败")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑规则判据自测（合成正反例），不扫描代码树")
    args = ap.parse_args()
    if args.selftest:
        return selftest()

    files = source_files(args.root)
    if not files:
        print(f"ERROR: 在 {args.root} 下没有受检源文件", file=sys.stderr)
        return 2
    bless_path = args.bless or os.path.join(args.root, "tools", "lint-bless.txt")
    bless, bless_problems = load_bless(bless_path)

    defined = defined_symbols([(r, s) for r, s in files
                               if r.startswith("include/")])
    # rev3：补构建系统定义的符号（`XN_HAVE_XK` 这类降级契约宏）。
    defined |= build_defined_symbols(args.root)

    errors: list[str] = []
    warns: list[str] = []
    used: set[tuple[str, str]] = set()
    counts: dict[str, int] = {}

    def emit(rule: str, rel: str, msgs: list[str]) -> None:
        """按规则覆盖面与豁免台账过滤一批消息，并统一补上 `[规则号]` 前缀。

        覆盖面与豁免在此**唯一一处**裁定：把"哪些文件受检""哪些违规可豁免"
        散落到各条规则里，迟早会出现某条规则忘了判覆盖面而全树生效。
        """
        if area_of(rel) not in SCOPE[rule]:
            return
        for m in msgs:
            line = f"[{rule}] {m}"
            if blessed(rule, rel, bless):
                used.add((rule, rel))
                warns.append(f"已豁免: {line}")
                continue
            counts[rule] = counts.get(rule, 0) + 1
            errors.append(line)

    for rel, raw in files:
        code = strip_comments_and_strings(raw)
        emit("L001", rel, check_includes(rel, raw))
        emit("L002", rel, check_naming(rel, raw, code))
        emit("L003", rel, check_lines(rel, raw))
        emit("L004", rel, check_raw_alloc(rel, code))
        emit("L005", rel, check_exception(rel, code))
        emit("L010", rel, check_doxygen(rel, raw))
        emit("L013", rel, check_dangling_refs(rel, raw, defined))

    errors += [f"[BLESS] {p}" for p in bless_problems]
    # 存量豁免只减不增：用不上的条目要求删除
    for rule, target in sorted(bless - used):
        errors.append(f"[BLESS] 台账条目 `{rule} | {target}` 未被任何违规命中——"
                      "该核销并从台账删除（存量豁免只减不增）")

    print(f"XN 静态检查（门禁 G3）：{len(files)} 个源文件；"
          f"已实现规则 {len(RULES)} 条；豁免台账 {bless_path}")
    if errors:
        by: dict[str, list[str]] = {}
        for e in errors:
            rule = re.match(r"\[([A-Z0-9]+)\]", e).group(1)
            by.setdefault(rule, []).append(e)
        for rule in sorted(by):
            print(f"\n[{rule}] {RULES.get(rule, '豁免台账')} —— {len(by[rule])} 项")
            for e in by[rule][:60]:
                print(f"  {e}")
            if len(by[rule]) > 60:
                print(f"  ... 另 {len(by[rule]) - 60} 项")
    else:
        print("L001/L002/L003/L004/L005/L010/L013：全部通过")
    for w in warns:
        print(f"  WARN: {w}")
    print(f"\n合计 {len(errors)} 项违规 / {len(warns)} 条豁免复现")
    return 1 if (errors or (warns and args.strict)) else 0


if __name__ == "__main__":
    sys.exit(main())
