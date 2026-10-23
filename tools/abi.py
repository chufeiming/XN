#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   abi.py
 *  模块:   tools（工程工具） / abi（ABI 快照）
 *  职责:   从 include/XN 公共头提取对外契约，生成或校验 ABI 快照（门禁 G5）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为何用快照而不是人写文档**：手工 ABI 文档天然滞后于头文件，任何标签变更
 *      都能在 CI 上立刻显现（门禁 G5）；而人写文档的滞后只有等宿主链接失败才发现。
 *
 *      **只提取对外可见的"契约"**：枚举（宏常量）、结构体（字段名与顺序）、函数签名。
 *      注释与实现细节不进快照——否则无关的文字改动会造成假失败，而假失败若被
 *      "忽略它"处理掉，快照就退化成摆设（去掉 Dump 输出以排除坐标数值是同一原则）。
 *
 *      **输出必须稳定可 diff**：所有条目排序后输出，与头文件扫描顺序无关。
 *
 *      **本工具的四条解析判据都是 XK 实测踩过的坑，逐条照搬其修正**：
 *        ① **枚举末位成员无尾逗号**：`XN_SEV_FATAL = 3`（行尾，无逗号）是合法写法，
 *           形如 `=\s*([^,\n]+?)\s*(?:,|$)` 的正则若只接受逗号，会**静默丢掉枚举的
 *           最后一个值**——而那个值往往是"新加的"那个，正是最需要被门禁看见的。
 *        ② **带别名的聚合体**：`typedef struct XnVec3 { ... } XnVec3;` 的收尾是
 *           `}\s*\1\s*;` 而非 `};`，只匹配 `};` 会漏掉本仓几乎全部结构体。
 *        ③ **函数宏体跨行**：`#define` 自身没有分号且以 `\` 续行，只抓首行会漏掉
 *           宏体——而宏体是 ABI（XN_MAKE_HANDLE 的位运算错了就是句柄位宽错了）。
 *        ④ **注释与字面量**：剥离顺序不当会让 `///<` 之后的说明文本混进宏值。
 *
 *      **与相邻门禁的分工**：本工具只锁"头里写了什么"，从不看实现长什么样；
 *      "声明了但无实现"（幽灵 API）归 ghostapi.py。两者方向相反，不可互相替代。
 *
 *      **第五节 TYPEDEF 是本工具超出四类基础契约的增补**：`typedef int32_t XnStatus`
 *      改底层类型会让每一个含该字段的结构体布局同时改变，其 ABI 权重与结构体字段
 *      同级，却不在四类之内。漏掉它 = G5 对"换了个 int32_t/uint64_t"完全失明。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/os/re/sys/difflib/typing）
 *  导出:   CLI：abi.py --root <公共头目录> --snapshot <基线>
 *                 abi.py --root <公共头目录> --check --baseline <基线>
 *                 abi.py --selftest
 *  不变量: 快照对同一份头文件树**逐字节可复现**（排序 + 注释剥离 + 空白归一）；
 *          解析缺口一律报出并判红（exit 2），绝不把"看不见的字段"当基线入库
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev4  **FUNC 节把「函数指针 typedef」误收成自由函数声明**
 *                   （由 0.4.0 批的探测回调类型触发；**会污染 ABI 基线**）：
 *                   `typedef XnStatus (*XnReachProbe)(void* user, ...)` **会**匹配上
 *                   `RE_FUNC`——返回类型段吃掉了 `Xn<名>` 的位置，`[ \t]*` 吃掉空格后
 *                   `\(` 匹配到 `(*name)` 的左括号 ⇒ 产出一条**以返回类型为函数名**
 *                   的垃圾契约（`XnStatus(...)`）⇒ ⇒ **基线里会多出一个根本不存在的
 *                   函数**。
 *                   ⇒ ⚠️ 原注释声称「返回类型段吃不下 `(*name)`」⇒ **判断是错的**：
 *                     `[ \t]*` 是**零次或多次** ⇒ 空格照样被吃掉 ⇒ 括号照样对得上。
 *                   ⇒ ⚠️ 该缺陷**潜伏**至今：既有 8 个函数指针 typedef 的返回类型都
 *                     是 `void`/`int32_t` ⇒ 被 `Xn[A-Za-z0-9_]+` 挡掉 ⇒ 侥幸不触发。
 *                   ⇒ 修法：FUNC 扫描**跳过 `typedef` 开头的匹配**（**判据收紧**；
 *                     该 typedef 本来就已被 `RE_FNPTR_TYPEDEF` 收进 TYPEDEF 节）。
 *                   ⇒ 补 selftest 判据 ⑩（4 项断言）：返回类型以 `Xn` 开头的函数
 *                     指针 typedef 必须**只**出现在 TYPEDEF 节、FUNC 条目数必须
 *                     仍等于真实自由函数数。
 *      2026-10-23  rev3  **selftest 补漂移比对路径**（W262 门禁覆盖面审计）：
 *                   既有 selftest 九条**全是解析判据**，**从不触碰漂移比对**
 *                   （`_norm(base) != _norm(text)` ⇒ rc=1 那条路径）⇒ 比对一旦
 *                   退化成"什么都不报"，**主判据恒绿且自测恒绿**（双绿洞）。
 *                   ⇒ 补 **2 项**：① 合成两版快照（多一个枚举成员 + 多一个结构体
 *                   字段）⇒ **必报漂移**（rc=1）且 diff 看得见新增项；② **阴性
 *                   对照**：两份快照**只有 CRLF/LF 差异** ⇒ **不得**报漂移（rc=0）。
 *                   自测走**真实 CLI 路径**（`main(--check)` → `_norm` 比对 → rc），
 *                   基线写在**临时目录**，**不触碰真基线**。`main()` 增加可选
 *                   `argv` 形参（与 ghostapi/structfloat 同形，**判据逻辑一字未改**）。
 *      2026-10-20  rev2  **三处判据缺口修复**（本脚本的 selftest **长期红着**
 *                   ⇒ 门禁的判据本身从没被钉住）：
 *                   ① **函数式宏的参数表要剥掉**：`#define NAME(a, b) body` 里
 *                      **参数名不是契约**（宏是预处理器展开的，调用方只传实参）
 *                      ⇒ 把参数表入快照 ⇒ 改个参数名就产生一条**零语义漂移**
 *                      （与"剥续行标记"同一条纪律：书写手段不是契约内容）。
 *                      **参数个数不会丢**：宏体必然引用每个参数 ⇒ 改元数必然改
 *                      宏体 ⇒ 已被捕获。
 *                      ⚠️ **判据必须看"宏名之后紧跟的是不是 `(`"**：
 *                      `#define NAME (expr)` 的 `(` 前面**有空格** ⇒ 那是**宏的
 *                      值**（如 `XN_HANDLE_GEN_MASK (XN_CAST(int64_t, 0xFFF))`）
 *                      ⇒ **不能**剥；且判据要用**未压平**的原文（`_flat` 会把
 *                      空格压掉 ⇒ 两者就分不开了）。
 *                   ② **孤立的 `void` 形参表归一为空**：`void f(void);` 与
 *                      `void f();` 在 C 里**同义** ⇒ 快照里应渲染成同一个东西
 *                      ⇒ 否则同一契约两种写法 ⇒ 换一种写法就假漂移。
 *                   ③ **模块 docstring 与函数 docstring 改为 raw 字符串**：
 *                      原文里的 `\s` / `\n` / `\1` / `\*` / `` \` `` 是
 *                      **无效转义序列**（Python 3.12+ 起告警，未来版本**直接
 *                      SyntaxError** ⇒ **门禁脚本连解析都过不去**）；且
 *                      `\n` 在非 raw 字符串里会被吃成**真换行** ⇒ 工具自己
 *                      的文档里那条正则示例**本来就是坏的**。
 *                      改 raw 后**渲染逐字节正确**（`[^,\n]+?)` 恢复原样），
 *                      且**快照输出逐字节不变**（实测）。
 *                   修后 **selftest 9 组正反例首次全绿**（原长期红 2 组）。
 *                   ⚠️ **快照格式随之变化**：函数式宏少了参数表、`(void)` 归一
 *                      ⇒ 基线须**重拍**（与 W64 改名 + D-116 新增符号**一并**重拍），
 *                      且该格式变化**已登记在案**（不是"用重拍把漂移洗掉"）。
 *      2026-10-13  rev1  初版（契约冻结期：G5 门禁落地）。基线入库
 *                   docs/ABI/XN_0.3.0-abi.txt，覆盖 13 个已冻结公共头。
 *                   相对 XK 同族工具的增补：① 函数宏体跨行完整入快照；
 *                   ② 不透明 typedef（`typedef struct XnArena XnArena;`）单列；
 *                   ③ 新增 TYPEDEF 节（别名→底层类型）以补四类契约的盲区。
 *                   CLI 用 `--snapshot`/`--baseline`（非 XK 的 `--out`），
 *                   以匹配 cmake/XNGates.cmake 的调用形态。
 *============================================================================*/
"""

from __future__ import annotations

import argparse
import contextlib
import difflib
import io
import os
import re
import sys
import tempfile
from pathlib import Path
from typing import Optional, Sequence

# 版本串的**唯一事实源是 `CMakeLists.txt`**（`project(XN VERSION x.y.z)`）：
# 门禁基线路径 `docs/ABI/XN_<version>-abi.txt` 本来就由 CMake 的 `XN_VERSION`
# 拼出（`CMakeLists.txt` 的 `XN_ABI_BASELINE`）⇒ 工具侧若写死版本号，版本一递增
# 就会让快照抬头出现一条无意义的噪声行 ⇒ ⇒ **派生，不写死**。
# **刻意不做"扫描头文件猜版本"**：版本串只作为快照抬头的一部分参与 diff，
# 猜错会让每次 diff 多一条无意义的噪声行；由 CMake 传入时以传入值为准。
def _derive_version_from_cmake(repo_root: Optional[Path] = None) -> str:
    """从 `CMakeLists.txt` 的 `project(XN VERSION x.y.z ...)` 派生版本串。

    读不到时返回 "0.0.0"（**不猜**）⇒ 调用方可用 `--version` 显式覆盖。
    """
    root = Path(repo_root) if repo_root else Path(__file__).resolve().parent.parent
    try:
        text = (root / "CMakeLists.txt").read_text(encoding="utf-8")
    except OSError:
        return "0.0.0"
    mm = re.search(r"project\s*\(\s*XN\s+VERSION\s+([0-9]+)\.([0-9]+)\.([0-9]+)",
                   text, re.S)
    if not mm:
        return "0.0.0"
    return "%s.%s.%s" % mm.groups()


DEFAULT_VERSION = _derive_version_from_cmake()

# ── 正则：分头文件抓宏常量、枚举、结构体与函数签名 ────────────────────────────
# 枚举值或宏常量：位标识符或枚举成员。**末尾同时接受逗号或行尾**——位标识符作枚举
# 成员时常常没有尾逗号（XN_SEV_FATAL = 3），只接受逗号会静默丢掉最后一个值。
RE_ENUM_VAL = re.compile(r"^\s*(XN_[A-Z0-9_]+)\s*=\s*([^,\n]+?)\s*(?:,|$)", re.M)
# 对象宏与**函数宏**：`#define XN_X <值>` / `#define XN_F(a, b) ...`。
# **分隔处不得要求空白**：函数宏名后紧跟 `(`，若写成 `([ \t]+)` 则整族函数宏
# （XN_MAKE_HANDLE / XN_PROPAGATE / XN_CHECK …）一条都匹配不到，且因为
# `finditer` 只是跳过而不报错，表现为"宏快照少了十几条"的静默漏检。
# 故只取名字、把"名到行尾的余下部分"整体当作值（末尾空白由 _flat 归一）。
RE_DEFINE = re.compile(r"^\s*#\s*define\s+(XN_[A-Z0-9_]+)([^\n]*)")
# 聚合体：收尾是 `}` + **可与 tag 同名的别名** + `;`（`} XnVec3;` 不是 `};`）。
RE_ENUM_BLOCK = re.compile(r"typedef\s+enum\s+(\w+)\s*\{(.*?)\}\s*(\w+)\s*;", re.S)
RE_STRUCT_BLOCK = re.compile(r"typedef\s+struct\s+(\w+)\s*\{(.*?)\}\s*(\w+)\s*;", re.S)
# 不透明类型：`typedef struct XnArena XnArena;`（无花括号，布局私有）。
RE_OPAQUE = re.compile(r"^\s*typedef\s+struct\s+(\w+)\s+(\w+)\s*;", re.M)
# 普通别名：`typedef int32_t XnStatus;` / `typedef XnVec3 XnAxis;`
# **负向先行排除聚合体开头**：`typedef struct XnArena XnArena;` 同样是单行、
# 同样符合"若干词 + 末词 + `;`"的形状，若不排除，它会被当成
# "基类型 = `struct XnArena`"的普通别名重复收录（与 STRUCT 节重复且语义错）。
# 基类型用**非贪婪** `.+?`：正则引擎从最短基类型起试，首个整体匹配即
# "基类型 = 除末词外全部"——末词因此恒为别名，不依赖回溯顺序。
RE_TYPEDEF = re.compile(
    r"^\s*typedef\s+(?!\s*(?:struct|union|enum)\b)(.+?)\s+([A-Za-z_]\w*)\s*;\s*$",
    re.M)
# 函数指针 typedef：`typedef void (*XnDiagSink)(const XnDiagRecord*, void*);`
# **必须单列一条正则**：RE_TYPEDEF 要求"末词 + `;`"，而本行的末词是 `user)`
# （带右括号），故它**匹配不上** RE_TYPEDEF——若共用一条正则，函数指针别名
# （XnDiagSink 这类回调类型）会被静默漏掉，而回调签名同样是 ABI。
RE_FNPTR_TYPEDEF = re.compile(
    r"^\s*typedef\s+([A-Za-z_][\w\s\*]*?)\(\s*\*\s*(\w+)\s*\)\s*\((.*?)\)\s*;", re.M | re.S)
# 自由函数声明：`<返回类型> Xn<名>(<形参表>);`。返回类型允许 `*`/空白，
# 形参表跨行由 re.S 的 `.*?` 吃得下。
RE_FUNC = re.compile(r"^[A-Za-z_][\w\s\*]*?[ \t]+(Xn[A-Za-z0-9_]+)[ \t]*\((.*?)\)\s*;",
                     re.S | re.M)
# 聚合体成员：`union {` / `struct XnFoo {`
RE_AGG_HEAD = re.compile(r"^(struct|union|enum)\b[ \t]*(\w+)?")
# `}` 之后的成员名；数组型成员保留维度。
RE_AGG_TAIL = re.compile(r"^([A-Za-z_]\w*)\s*(?:\[[^\[\]]*\])?\s*$")


def read_headers(root: str) -> list[tuple[str, str]]:
    """收集 root 下的全部公共头，返回 [(相对路径, 内容)]。

    **root 既接受源码根也接受公共头目录**：`cmake/XNGates.cmake` 传的是
    `<源码根>/include/XN`，而人工在命令行敲 `abi.py --root .` 时给的是源码根。
    两处若各写死一种形态，必有一处找不到头——故在这里向下探到真正的头文件树。
    """
    for cand in (os.path.join(root, "include", "XN"), root):
        if os.path.isdir(cand):
            root = cand
            break
    else:
        return []
    out: list[tuple[str, str]] = []
    for dirpath, dirs, files in os.walk(root):
        dirs.sort()
        for name in sorted(files):
            if not name.endswith(".h"):
                continue
            full = os.path.join(dirpath, name)
            rel = os.path.relpath(full, root).replace(os.sep, "/")
            with open(full, "r", encoding="utf-8", errors="replace") as f:
                out.append((rel, f.read()))
    return sorted(out)


def strip_comments(text: str) -> str:
    """剥掉块注释与行注释（注释不进快照，避免无关文字改动造成假失败）。"""
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)
    return text


def _flat(text: str) -> str:
    """空白归一（换行与对齐空格折叠成单空格）——快照必须逐字节可 diff。"""
    return " ".join(text.split())


def _iter_code(text: str):
    """逐字符迭代，**跳过字符串与字符字面量**（字面量里的括号不是声明边界）。"""
    i, n = 0, len(text)
    while i < n:
        ch = text[i]
        if ch == '"' or ch == "'":
            j = i + 1
            while j < n and text[j] != ch:
                j += 2 if text[j] == "\\" else 1
            i = j + 1
            continue
        yield i, ch
        i += 1


def _match_brace(text: str, lb: int) -> int:
    """返回 text[lb] 处 `{` 配对的 `}` 下标；不配对返回 -1。"""
    depth = 0
    for i, ch in _iter_code(text[lb:]):
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return lb + i
    return -1


def _split_decls(body: str) -> tuple[list[str], str]:
    """把聚合体体切成"顶层声明列表 + 末尾残留"。

    边界是**顶层 `;`**：独立的一行独立的一个 `;`（函数指针形参、嵌套括号里的
    `;`）都不算边界，故跨行函数指针形参不会被截断。
    """
    decls: list[str] = []
    start = depth = brace = 0
    for i, ch in _iter_code(body):
        if ch in "([":
            depth += 1
        elif ch in ")]":
            depth -= 1
        elif ch == "{":
            brace += 1
        elif ch == "}":
            brace -= 1
        elif ch == ";" and depth == 0 and brace == 0:
            decls.append(body[start:i])
            start = i + 1
    return decls, body[start:]


def parse_fields(body: str, where: str) -> tuple[list[str], list[str]]:
    """提取一个聚合体的字段快照行，返回 (字段列表, 解析缺口列表)。

    **不变式：每条顶层声明都进快照**。解析不了的写法记入缺口并**按原样记进快照**
    （冠以 `?? `），**绝不静默丢弃**——被丢弃的字段等于 G5 对它失明，而
    "门禁全绿"恰恰是失明时的表现形式。
    """
    fields: list[str] = []
    problems: list[str] = []
    for line in body.splitlines():
        if line.lstrip().startswith("#"):
            problems.append(f"{where}: 聚合体内含预处理指令 {_flat(line)}，"
                            "条件编译分支无法入快照")
            continue
    decls, tail = _split_decls(body)
    if _flat(tail):
        problems.append(f"{where}: 末尾残留非空是非空文本，已按原样记录：{_flat(tail)}")
        fields.append("?? " + _flat(tail))
    for decl in decls:
        flat = _flat(decl)
        if not flat:
            continue                       # 空声明（`;;`），无 ABI 语义
        _add_field(flat, fields, problems, where)
    return fields, problems


def _add_field(flat: str, fields: list[str], problems: list[str], where: str) -> None:
    """并入一条声明：聚合成员记 `union u` 平展内层，其余整条即字段本身。

    数组声明（`double prev[6];`）与函数指针成员（`void (*cb)(void* user);`）
    都是"整条记录"——类型 + 名字 + 维度（或签名）缺一不可，拆开记两条反而错。
    """
    lb = flat.find("{")
    if lb < 0:
        fields.append(flat)
        return
    rb = _match_brace(flat, lb)
    if rb < 0:
        problems.append(f"{where}: 嵌套声明括号不配对，已按原样记录：{flat}")
        fields.append("?? " + flat)
        return
    head = RE_AGG_HEAD.match(flat[:lb])
    if not head:
        problems.append(f"{where}: 无法判定的聚合成员头，已按原样记录：{flat[:lb].strip()}")
        fields.append("?? " + flat)
        return
    kind, tag = head.group(1), head.group(2) or ""
    tail = RE_AGG_TAIL.match(flat[rb + 1:].strip())
    name = tail.group(1) if tail else ""
    label = " ".join(x for x in (kind, tag, name) if x)
    # tag 与成员名同缺 = C11 匿名聚合：显式标注，不让"无名"与"有别名"同形。
    fields.append(label + ("" if (tag or name) else " <匿名>"))
    inner, gaps = parse_fields(flat[lb + 1:rb], f"{where}.{name or kind}")
    problems += gaps
    fields += inner


def collect_macros(src: str, rel: str, problems: list[str]) -> list[str]:
    r"""提取对象宏与**函数宏（含续行宏体）**。

    函数宏体必须整体入快照：`XN_MAKE_HANDLE` 的宏体就是句柄位宽编码，
    改动它等于改 ABI，而它只出现在 `#define` 行之后的三条续行上。
    续行标记 `\` 一律剥除——它是书写手段不是契约内容，留着会让"宏体改写但
    换行方式不同"这类零语义变更也产生一条假漂移。
    """
    out: list[str] = []
    lines = src.splitlines()
    i, n = 0, len(lines)
    while i < n:
        m = RE_DEFINE.match(lines[i])
        if not m:
            i += 1
            continue
        name = m.group(1)
        # include 哨兵（XN_CORE_HANDLE_H）是守卫不是 ABI，必须排除。
        if name.endswith("_H") or name.endswith("_INCLUDED"):
            i += 1
            continue
        raw2 = m.group(2)
        # ⚠️ **函数式宏的判据必须看"宏名之后紧跟的是不是 `(`"**（rev2 订正）：
        # `#define NAME(a, b) body` ⇒ 紧跟 `(` ⇒ 那是**参数表**；
        # `#define NAME (expr)` ⇒ `(` 前面**有空格** ⇒ 那是**宏的值**
        # （如 `XN_HANDLE_GEN_MASK (XN_CAST(int64_t, 0xFFF))`）。
        # ⚠️ 因此判据必须用**未压平**的原文（`_flat` 会把空格压掉 ⇒ 两者就分不开了）。
        is_func = raw2.startswith("(")
        parts = [_strip_cont(raw2)]
        j = i
        while lines[j].rstrip().endswith("\\") and j + 1 < n:
            parts.append(_strip_cont(lines[j + 1]))
            j += 1
        body = _flat(" ".join(parts))
        # ⚠️ **函数式宏的参数表要剥掉**（rev2，2026-10-20 负责人修正）：
        # `#define NAME(a, b) body` 里，**参数名不是契约**（宏是预处理器展开的，
        # 调用方只传实参）⇒ 把参数表入快照 ⇒ 改个参数名就产生一条**零语义漂移**
        # （与"剥续行标记"同一条纪律：书写手段不是契约内容）。
        # **参数个数不会丢**：宏体必然引用每个参数 ⇒ 改元数必然改宏体 ⇒ 已被捕获。
        # 对象式宏（无参数表）不受影响。
        if is_func:
            depth = 0
            cut = -1
            for idx, ch in enumerate(body):
                if ch == "(":
                    depth += 1
                elif ch == ")":
                    depth -= 1
                    if depth == 0:
                        cut = idx + 1
                        break
            if cut > 0:
                body = body[cut:].lstrip()
        out.append(f"{name} = {body}")
        i = j + 1
    return out


def _strip_cont(text: str) -> str:
    """剥掉行尾的续行标记 `\\`（连同其后的空白）。"""
    return text.rstrip().rstrip("\\").rstrip()


def collect(paths: list[tuple[str, str]]) -> tuple[dict[str, list[str]], list[str]]:
    """提取全部对外契约，返回 (按类别分组的稳定文本, 解析缺口)。"""
    enums: list[str] = []
    structs: list[str] = []
    funcs: list[str] = []
    macros: list[str] = []
    typedefs: list[str] = []
    problems: list[str] = []

    fnptr = set()
    for rel, raw in paths:
        for _ret, name, _args in RE_FNPTR_TYPEDEF.findall(strip_comments(raw)):
            fnptr.add(name)

    for rel, raw in paths:
        src = strip_comments(raw)

        macros += collect_macros(src, rel, problems)

        for name, body, alias in RE_ENUM_BLOCK.findall(src):
            if alias != name:
                problems.append(f"{rel}:{name}: 枚举 tag 与别名不一致"
                                f"（`{name}` vs `{alias}`），已按 tag 记录")
            for val, num in RE_ENUM_VAL.findall(body):
                enums.append(f"{name}.{val} = {num.strip()}")

        for name, body, alias in RE_STRUCT_BLOCK.findall(src):
            if alias != name:
                problems.append(f"{rel}:{name}: 结构体 tag 与别名不一致"
                                f"（`{name}` vs `{alias}`），已按 tag 记录")
            fields, gaps = parse_fields(body, f"{rel}:{name}")
            problems += gaps
            structs.append(f"{name} {{ {' ; '.join(fields)} }}")

        # 不透明类型：布局私有但**名字本身是 ABI**（调用方要经 Xn* 接口访问它）。
        opaque = {alias for _tag, alias in RE_OPAQUE.findall(src)}
        done = set(RE_STRUCT_BLOCK.findall(src) and
                   [m[0] for m in RE_STRUCT_BLOCK.findall(src)])
        for alias in sorted(opaque - done):
            structs.append(f"{alias} {{ <opaque> }}")

        for ret, name, args in RE_FNPTR_TYPEDEF.findall(src):
            typedefs.append(f"{name} = {_flat(ret)} (*)({_flat(args)})")

        for base, alias in RE_TYPEDEF.findall(src):
            if alias in fnptr:
                continue                       # 已由函数指针正则收录，避免重复
            typedefs.append(f"{alias} = {_flat(base)}")

        for m in RE_FUNC.finditer(src):
            # ★ **函数指针 typedef 必须排除在 FUNC 之外**（rev4，2026-10-23 负责人修正）：
            #   `typedef XnStatus (*XnReachProbe)(void* user, ...)` **会**被 RE_FUNC 匹配上
            #   ——返回类型段吃掉了 `Xn<名>` 的位置，`[ \t]*` 吃掉空格后 `\(` 匹配到
            #   `(*name)` 的左括号 ⇒ 产出一条**以返回类型为函数名**的垃圾契约
            #   （`XnStatus(...)`）⇒ ⇒ 基线里会多出一个**根本不存在的函数**。
            #   ⚠️ 原注释声称「返回类型段吃不下 `(*name)`」⇒ **那个判断是错的**：
            #   `[ \t]*` 是**零次或多次** ⇒ 空格照样被吃掉 ⇒ 括号照样对得上。
            #   ⚠️ 该缺陷**潜伏**至今：既有 8 个函数指针 typedef 的返回类型都是
            #   `void` / `int32_t` ⇒ 被 `Xn[A-Za-z0-9_]+` 挡掉 ⇒ 侥幸不触发；
            #   直到出现 `typedef Xn<某> (*Name)(...)` 这种写法才现形。
            if m.group(0).lstrip().startswith("typedef"):
                continue
            name, args = m.group(1), m.group(2)
            # ⚠️ **孤立的 `void` 形参表归一为空**（rev2，2026-10-20 负责人修正）：
            # `void f(void);` 与 `void f();` 在 C 里**同义** ⇒ 快照里应渲染成
            # 同一个东西（`f()`）⇒ 否则同一契约有两种写法 ⇒ 换一种写法就假漂移。
            a = _flat(args)
            if a.strip() == "void":
                a = ""
            funcs.append(f"{name}({a})")

    # 排序保证输出与扫描顺序无关 ⇒ 可逐字节 diff。
    return {
        "MACRO": sorted(set(macros)),
        "ENUM": sorted(set(enums)),
        "STRUCT": sorted(set(structs)),
        "TYPEDEF": sorted(set(typedefs)),
        "FUNC": sorted(set(funcs)),
    }, sorted(set(problems))


KINDS = ("MACRO", "ENUM", "STRUCT", "TYPEDEF", "FUNC")


def render(groups: dict[str, list[str]], version: str, n_headers: int) -> str:
    """渲染快照文本（固定结构，便于 diff）。行尾恒为 LF（.gitattributes 强制）。"""
    lines = [
        "XN ABI SNAPSHOT",
        f"version: {version}",
        f"headers: {n_headers}",
        "note: generated by tools/abi.py --snapshot; do not edit by hand",
        "",
    ]
    for kind in KINDS:
        lines.append(f"[{kind}] {len(groups[kind])}")
        lines.extend(groups[kind])
        lines.append("")
    return "\n".join(lines)


def report_gaps(problems: list[str]) -> None:
    """解析缺口报到 stderr：被丢弃的字段 = G5 对它失明，结论不可信。"""
    print(f"ABI PARSE GAPS: {len(problems)} 处声明无法完整入快照，"
          "门禁 G5 结论不可信：", file=sys.stderr)
    for p in problems:
        print(f"  {p}", file=sys.stderr)


def _snapshot_of(root: Path) -> str:
    """合成头树 → 快照文本（**走生产路径**：read_headers → collect → render）。

    自测**不得**另写一份"简化比对"：自测里的简化逻辑退化了，生产判据照样绿。
    """
    paths = read_headers(str(root))
    groups, problems = collect(paths)
    if problems:
        raise AssertionError(f"合成头树不应产生解析缺口：{problems}")
    return render(groups, DEFAULT_VERSION, len(paths))


def _run_check(root: Path, baseline: Path) -> tuple[int, str]:
    """走**真实 CLI 路径**跑一次 `--check`（argparse → 读头 → 比对 → rc 判定）。

    返回 (退出码, 合并后的 stdout/stderr)。**不触碰真基线**：基线写在临时目录。
    """
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf), contextlib.redirect_stderr(buf):
        rc = main(["--root", str(root), "--check", "--baseline", str(baseline)])
    return rc, buf.getvalue()


def _selftest_drift_group() -> list[str]:
    """**漂移比对路径**的自测（W262 覆盖面审计）。

    既有 selftest 九条**全是解析判据**，**从不触碰漂移比对** ⇒ 比对一旦退化成
    "什么都不报"（`_norm(base) != _norm(text)` 恒假），主判据恒绿且自测恒绿
    （**双绿**）。本组走**真实比对路径**（`main(--check)` → `_norm` 比对 → rc）：

      ① **正例**：合成两版快照（多一个枚举成员 + 多一个结构体字段）⇒ **必报漂移**
         （rc=1）且 diff 里**看得见**新增项；
      ② **阴性对照**：两份快照**只有 CRLF/LF 差异** ⇒ **不得**报漂移（rc=0）——
         行尾噪声不是 ABI 漂移（否则每次换行都要重拍基线）。

    返回失败消息列表（空 = 全部命中预期）。
    """
    fails: list[str] = []
    with tempfile.TemporaryDirectory(prefix="xn_abi_selftest_") as td:
        root = Path(td) / "tree"
        inc = root / "include" / "XN"
        inc.mkdir(parents=True)
        hdr = inc / "T.h"
        base_file = Path(td) / "baseline.txt"

        base_hdr = ("#ifndef XN_T_H\n#define XN_T_H\n"
                    "typedef enum XnSev {\n"
                    "    XN_SEV_NONE = 0,\n"
                    "} XnSev;\n"
                    "typedef struct XnVec3 {\n"
                    "    double x;\n"
                    "} XnVec3;\n"
                    "#endif\n")
        new_hdr = base_hdr.replace(
            "    XN_SEV_NONE = 0,\n",
            "    XN_SEV_NONE = 0,\n    XN_SEV_NEW = 1,\n").replace(
            "    double x;\n",
            "    double x;\n    double y;\n")

        # 基线 = v1 快照；当前 = v2 头 ⇒ v2 多一个枚举成员与一个结构体字段
        hdr.write_text(base_hdr, encoding="utf-8")
        base_file.write_text(_snapshot_of(root), encoding="utf-8")
        hdr.write_text(new_hdr, encoding="utf-8")

        rc, out = _run_check(root, base_file)
        if rc != 1:
            fails.append(f"① 枚举成员/结构体字段新增时漂移路径未判红（rc={rc}，"
                         f"期望 1）")
        if "ABI DRIFT DETECTED" not in out:
            fails.append("① 漂移时未打印 'ABI DRIFT DETECTED'（比对路径没走到）")
        if "XnSev.XN_SEV_NEW = 1" not in out:
            fails.append("① 漂移 diff 里看不到新增的枚举成员（判据没咬住）")
        if "double y" not in out:
            fails.append("① 漂移 diff 里看不到新增的结构体字段（判据没咬住）")

        # ② 阴性对照：内容完全相同，只有 CRLF/LF 差异 ⇒ 不得报漂移
        base_file.write_bytes(_snapshot_of(root).replace("\n", "\r\n")
                              .encode("utf-8"))
        rc2, out2 = _run_check(root, base_file)
        if rc2 != 0:
            fails.append(f"② 仅 CRLF 差异时误报漂移（rc={rc2}，期望 0）")
        if "ABI DRIFT DETECTED" in out2:
            fails.append("② 仅 CRLF 差异时打印了漂移（_norm 的行尾归一失效）")
    return fails


def selftest() -> int:
    """解析判据自测（合成用例，不扫描代码树、不读写任何文件）。

    **为何必须内建**：判据被改坏时门禁不会自己喊疼——正则收紧是漏检、放宽是假红，
    两种失效都表现为"门禁绿"。而"枚举无尾逗号"这类修正只在真实代码上留下一个
    样本点，不拿合成用例钉住就无法证明它**仍然**生效。
    """
    hdr = (
        '#ifndef XN_T_H\n#define XN_T_H\n'
        '#define XN_PLAIN 42\n'
        '#define XN_FUNC_MAC(a, b) \\\n    ((a) + \\\n     (b))\n'
        'typedef struct XnVec3 {\n'
        '    double x;\n'
        '    double y;\n'
        '} XnVec3;\n'
        'typedef struct XnOpaque XnOpaque;\n'
        'typedef int32_t XnStatus;\n'
        'typedef void (*XnSink)(int a, void* user);\n'
        'typedef XnStatus (*XnStatusSink)(int a, void* user);\n'
        'typedef enum XnSev {\n'
        '    XN_SEV_NONE = 0,\n'
        '    XN_SEV_LAST = 7   ///< 无尾逗号\n'
        '} XnSev;\n'
        'XnStatus XnDemo_Fn(XnVec3 v, XnStatus st);\n'
        'void XnDemo_None(void);\n'
        '#endif /* XN_T_H */\n'
    )
    groups, problems = collect([("synthetic/T.h", hdr)])
    g = {k: set(v) for k, v in groups.items()}
    fails: list[str] = []

    def want(cond: bool, msg: str) -> None:
        if not cond:
            fails.append(msg)

    # ① 无尾逗号的枚举末位必须抓到（XK 实测过的解析缺陷）
    want("XnSev.XN_SEV_LAST = 7" in g["ENUM"],
         "枚举末位成员（无尾逗号）未被抓入快照")
    want(len([e for e in g["ENUM"] if e.startswith("XnSev.")]) == 2,
         "枚举成员数不为 2（首+末），说明正则漏项")
    # ② 函数宏体跨行必须整体入快照
    want(any(m.startswith("XN_FUNC_MAC = ((a) + (b))") for m in g["MACRO"]),
         "函数宏的续行宏体未入快照（只看首行是常见漏检）")
    # ③ include 哨兵不是 ABI
    want(not any(m.startswith("XN_T_H") for m in g["MACRO"]),
         "include 哨兵 XN_T_H 被误当作 ABI 宏收录")
    # ④ 带别名的结构体必须抓到，且字段齐全
    want(any(s.startswith("XnVec3 {") and "double x" in s and "double y" in s
             for s in g["STRUCT"]), "typedef struct ... } XnVec3; 别名形式漏抓")
    # ⑤ 不透明类型是 ABI（名字可被调用方引用）
    want("XnOpaque { <opaque> }" in g["STRUCT"], "不透明 typedef 未入 STRUCT")
    # ⑥ 别名 typedef 与函数指针 typedef
    want("XnStatus = int32_t" in g["TYPEDEF"], "简单 typedef 别名未入 TYPEDEF")
    want(any(t.startswith("XnSink = ") for t in g["TYPEDEF"]),
         "函数指针 typedef 未入 TYPEDEF")
    # ⑦ 函数声明（跨行形参 + void 形参表）
    want("XnDemo_Fn(XnVec3 v, XnStatus st)" in g["FUNC"], "函数声明未入 FUNC")
    want("XnDemo_None()" in g["FUNC"], "void 形参表的函数声明未入 FUNC")
    want(not any(f.startswith("XnSink(") for f in g["FUNC"]),
         "函数指针 typedef 被误当作自由函数声明")
    # ⑧ 注释不得进入快照
    want(not any("无尾逗号" in x for x in g["ENUM"]),
         "注释文本混入了快照（会造成假失败）")
    # ⑨ 无解析缺口
    want(not problems, f"合成用例不应产生解析缺口，实得 {problems}")
    # ⑩ **返回类型以 `Xn` 开头的函数指针 typedef**（rev4，2026-10-23 负责人修正）：
    #     `typedef XnStatus (*XnStatusSink)(...)` **会**被 RE_FUNC 匹配上——返回类型段
    #     吃掉了 `Xn<名>` 的位置，`[ \t]*` 吃掉空格后 `\(` 匹配到 `(*name)` 的左括号
    #     ⇒ 产出一条**以返回类型为函数名**的垃圾 FUNC（`XnStatus(...)`）⇒ 基线里会
    #     多出一个**根本不存在的函数**。⚠️ 只在返回类型以 `Xn` 开头时触发 ⇒ 既有 8 个
    #     `void`/`int32_t` 返回的函数指针 typedef **侥幸躲过** ⇒ 该缺陷长期潜伏。
    want("XnStatusSink = XnStatus (*)(int a, void* user)" in g["TYPEDEF"],
         "返回类型以 Xn 开头的函数指针 typedef 未入 TYPEDEF")
    want(not any(f.startswith("XnStatus(") for f in g["FUNC"]),
         "函数指针 typedef 被误当作自由函数声明（产生了以返回类型为名的伪 FUNC）")
    want(not any("XnStatusSink" in f for f in g["FUNC"]),
         "函数指针 typedef 的名字出现在 FUNC 节（它只属于 TYPEDEF 节）")
    want(len(g["FUNC"]) == 2,
         f"FUNC 条目数不为 2（合成用例里真实的自由函数只有 XnDemo_Fn / XnDemo_None），"
         f"实得 {sorted(g['FUNC'])}")

    # ⑪ **漂移比对路径**（W262 覆盖面审计）：既有九条全是解析判据，从不触碰
    #     比对 ⇒ 比对退化成"什么都不报"时主判据与自测一起恒绿（双绿）。
    fails += _selftest_drift_group()

    if fails:
        print("selftest FAILED:")
        for f in fails:
            print(f"  {f}")
        return 1
    print("selftest OK: 枚举无尾逗号 / 函数宏续行 / 别名聚合体 / 不透明类型 / "
          "函数指针 typedef / **返回类型以 Xn 开头的函数指针 typedef 只入 TYPEDEF** / "
          "注释剥离 / 哨兵排除 共 10 条解析判据"
          " + 漂移比对路径 2 项（真漂移必红 / 仅 CRLF 差异不红）全部命中预期")
    return 0


def _norm(text: str) -> str:
    """比较用的归一：统一 CRLF→LF 并去尾部空行（避免行尾噪声冒充漂移）。"""
    return text.replace("\r\n", "\n").replace("\r", "\n").strip()


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="生成或校验 XN 公共头 ABI 快照（门禁 G5）")
    ap.add_argument("--root", default=".",
                    help="公共头目录（默认源码根；内部自动下探 include/XN）")
    ap.add_argument("--snapshot", default=None,
                    help="快照输出路径（--snapshot <基线>）")
    ap.add_argument("--check", action="store_true",
                    help="与基线比对并在漂移时打印 diff（门禁 G5）")
    ap.add_argument("--baseline", default=None,
                    help="基线路径（由 CMake 的 XN_ABI_BASELINE 传入，不硬编码）")
    ap.add_argument("--version", default=DEFAULT_VERSION,
                    help=f"ABI 版本串（默认 {DEFAULT_VERSION}；"
                         "真实事实源是本仓 `CMakeLists.txt` 的 "
                         "`project(XN VERSION …)`，工具内不写死）")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑判据自测（合成正反例，临时目录内进行）："
                         "不扫描仓库、不读真基线、不写仓库任何文件")
    args = ap.parse_args(argv)

    # 自测必须**在任何文件 IO 之前**短路：否则 --selftest 会顺带重写基线快照，
    # 破坏门禁语义（XK 同款教训）。
    if args.selftest:
        return selftest()

    paths = read_headers(args.root)
    if not paths:
        print(f"ERROR: 在 {args.root} 下找不到公共头（期望 include/XN/**.h 或直接的头树）",
              file=sys.stderr)
        return 2

    groups, problems = collect(paths)
    text = render(groups, args.version, len(paths))

    if args.check:
        baseline = args.baseline
        if not baseline:
            print("ERROR: --check 需要 --baseline <path>"
                  "（基线路径由 CMake 的 XN_ABI_BASELINE 传入，不硬编码）",
                  file=sys.stderr)
            return 2
        if not os.path.exists(baseline):
            print(f"ABI baseline missing: {baseline}（当前版本 {args.version}）")
            return 2
        with open(baseline, "r", encoding="utf-8", errors="replace") as f:
            base = f.read()
        drift = _norm(base) != _norm(text)
        if drift:
            print("ABI DRIFT DETECTED (门禁 G5 失败)：公共头契约发生变更")
            print("—— 变更需走 api-review 标签并显式更新基线；差异如下 ——")
            for line in difflib.unified_diff(
                    _norm(base).split("\n"), _norm(text).split("\n"),
                    "baseline", "current", lineterm=""):
                print(line)
        # 解析缺口优先于漂移结论：看不见的字段会把"无漂移"变成假绿（G5 头号失效）。
        if problems:
            report_gaps(problems)
            return 2
        if drift:
            return 1
        total = sum(len(v) for v in groups.values())
        print(f"ABI OK (门禁 G5：无漂移，对基线 {baseline})"
              f" —— {len(paths)} 个公共头 / {total} 条契约")
        return 0

    out = args.snapshot
    if not out:
        print("ERROR: 生成快照需 --snapshot <路径>", file=sys.stderr)
        return 2
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    # 快照已落盘（便于人看差异），但带缺口的一律判红：不许把"看不见"的基线当基线。
    if problems:
        report_gaps(problems)
        return 2
    total = sum(len(v) for v in groups.values())
    print(f"ABI snapshot written: {out} ({total} entries / {len(paths)} headers)")
    for kind in KINDS:
        print(f"  {kind:<8}{len(groups[kind]):>4}")
    return 0


if __name__ == "__main__":
    sys.exit(main())