#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   structfloat.py
 *  模块:   tools（工程工具） / structfloat（结构体承载浮点的入参门禁）
 *  职责:   公共入口以结构体指针承载浮点入参时，该结构体的浮点字段必须被审计过
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **判据来源**：《23 篇》**D-94** —— W45 的 NaN/Inf 审计按**入口签名里的
 *      double/float token** 枚举入口 ⇒ "浮点藏在结构体指针里"的入口**根本没进**
 *      那 31 条名单 ⇒ 属**枚举口径不完整**。本门禁把这一类变成**可清零的清单**。
 *
 *      **判定语义（不靠静态猜测实现有没有写 `isfinite`）**：静态猜测必然误报
 *      （守卫写法五花八门，且"已审计"是**过程事实**不是代码事实）⇒ 采用**审计
 *      台账式**判定：
 *        ① **枚举**：扫 `include/XN/**.h`，找出所有含 `double` 字段的公共结构体；
 *           再扫所有公共入口，找出**以这些结构体指针为入参**的入口 ⇒ 产出
 *           (入口, 结构体, 浮点字段) 三元组清单。
 *        ② **台账**：`tools/structfloat-audit.txt` 记录**已审计并处理完毕**的条目。
 *        ③ **判定**：清单里有、台账里没有 ⇒ **未审计** ⇒ 判红；台账里有、清单里
 *           没有 ⇒ **陈旧条目** ⇒ 判红（台账只减不增，防假绿）。
 *      ⇒ 门禁语义 =「这一类必须被审计过，审计过的必须登记」：既是**防新增**
 *      （新结构体/新入口自动进清单），也是**驱动清零**（未审计即红）。
 *
 *      **枚举口径（什么算"入参方向"）**：
 *        - 形参为 `const Xxx*` ⇒ **入参方向**（只读入参）⇒ 计入清单。
 *        - 形参为 `Xxx*`（**非 const**）⇒ **出参方向**（结构性出参，调用方可写）
 *          ⇒ **不计入**（`XnEntry_Default(XnEntryOpts*)` 属此类；把出参当入参去
 *          校验就是**过度校验**）。
 *        - **rev3（D-136）**：形参为 `const Xxx**`（**双指针**）⇒ 也是**出参方向**
 *          （调用方交出一个"待填的指针槽"，被调方写 `*out = …`，**不读** `Xxx` 的
 *          任何字段）⇒ **不计入**。旧判据只看类型名前缀 ⇒ 把 `const XnMove** mv`
 *          这类**出参**误判成入参 ⇒ 清单凭空多出 **59 条**假键（`XnMove` 16 /
 *          `XnParamDesc` 39 / `XnDialectTable` 4）⇒ 组员会被要求"审计"一个**根本
 *          不读浮点的入口"，甚至可能给**出参**加守卫（**改写出参方向** ⇒ 违约）。
 *        - **嵌套展开**：结构体里**值类型**的子结构体字段继续展开（深度上限 2），
 *          字段路径用点号记（`pos.tolChord` / `entryDir.x`）；**指针/数组**字段
 *          不展开（那是"间接承载"⇒ 归盲区，见下）。
 *        - **同名结构体按头路径消歧**：公共头里**同名不同义**的结构体存在（Math 族
 *          与 Strategy 族各有一个 `XnTrochoidOpts`）⇒ 只看类型名**无法**判定某个
 *          入口的 `const Xxx*` 指的是哪一族 ⇒ 消歧顺序：**同头优先**（入口与结构体
 *          同一头 ⇒ 精确）→ **唯一名** → **跨头同名 ⇒ 歧义**（不展开字段，转盲区
 *          C 类）。**不消歧就会造出幻觉条目**（把策略族字段挂到 Math 族入口上 ⇒
 *          要求审计一个不存在的字段 ⇒ 审计做了也永远显示"未审计"）。
 *        - **类型别名按别名解析**：`typedef XnVec3 XnAxis;` 这类**类型别名**
 *          （**无花括号**的 typedef）**没有自己的结构体定义** ⇒ 枚举器按类型名
 *          查不到 ⇒ 该字段**不展开** ⇒ 浮点承载**不可见**（D-103：**盲区必须
 *          可见**）。⇒ 枚举器建**别名表**（别名 → 实际结构体），**先按直接名查、
 *          查不到再按别名解析后重查**；**别名链**（`typedef A B; typedef B C;`）
 *          **传递解析**，**成环即判不可展开**（既不挂死也不无限递归）。
 *          **基础类型别名**（`typedef int32_t XnStatus;`）**不产生浮点字段**；
 *          **有结构体定义**的 typedef（`typedef struct { ... } Name;`）**仍按
 *          结构体展开**（不误判成别名）。
 *
 *      **族级登记（不可枚举的那一类）**：有些浮点承载**到不了按 (入口, 字段) 枚举
 *      的粒度**——① **类型擦除**：入口形参是 `const void*`（如 `XnStrategy_Run` 的
 *      opts 形参）⇒ `XnSwarfOpts` / `XnTrochoidOpts` / `XnZLevelOpts` 的 18 个
 *      `double` **根本不在清单里**；② **数组/指针间接**：`XnPostOpts.wcsShift[3]`、
 *      `XnLimit` 的四组 6 元数组、`XnJoint` 槽位数组、`XnToolLibEntry.offX/offY/offZ`
 *      （经 `XnToolLib.entries` 指针）⇒ 静态不可逐字段枚举。
 *      ⇒ 台账新增**族级条目**（5 段）：
 *          `STRUCTFLOAT-FAMILY | <结构体[@头路径]> | <理由> | <轮次> | <负责人>`
 *      **语义** = 「该结构体的浮点承载**已整体审计**（含数组/间接承载），但只能经
 *      类型擦除或指针/数组间接路径到达，故按**结构体整体**登记」。
 *      **理由是强制字段**：为空即**坏条目**（拒收）⇒ 防"借族级登记绕过审计"。
 *      `@头路径` 用于**同名结构体消歧**（如 `XnTrochoidOpts@include/XN/Strategy/
 *      Trochoid.h`），无 `@` 则该名下所有头都算覆盖。
 *      **第三态**：族级条目**不判"台账陈旧"**——门禁**枚举不到**它们，若按"台账有
 *      清单无 ⇒ 陈旧"处理，会与"清单有台账无 ⇒ 未审计"**互相矛盾**（既说审计过、
 *      又说没审计过）⇒ 族级登记是**独立的第三态**：已审计、不可枚举、不可陈旧。
 *
 *      **盲区计数（盲区必须可见，不能沉默）**：盲区 = 浮点承载**不可逐字段枚举**的
 *      结构体，分三类：**A 擦除**（`*Opts` 选项结构体但无带类型的指针入参可达 ⇒
 *      只能经 `const void*` 路径到达）、**B 间接**（可直接到达但浮点经数组/指针
 *      承载，或经宿主结构的指针/数组字段到达）、**C 同名歧义**（跨头同名 ⇒ 静态
 *      无法判定归属）。⇒ 输出给出**盲区结构体数 + 清单**（结构体名 + 头 + 原因）
 *      与**族级登记数** ⇒ "红"变得**可解释**：红 = 未审计（可枚举部分）+ 盲区
 *      （不可枚举部分）。
 *
 *      **为什么必须支持族级登记**：不记 ⇒ 审计做过了却永远显示"未审计" ⇒ 下一位
 *      只能**虚登记**（或干脆无视门禁）⇒ **虚登记 = 假绿** ⇒ 比红更坏。⇒ 族级
 *      登记是"**如实记下已做的审计**"的唯一出口，代价是**理由强制**（写明擦除/
 *      间接路径）⇒ 登记人对该结构体的完整性负责。
 *
 *      **台账格式**（`tools/structfloat-audit.txt`，每行一条，`|` 分隔 7 段）：
 *          `STRUCTFLOAT | <入口> | <结构体>.<字段路径> | <处置> | <理由> | <轮次> | <负责人>`
 *          处置取 `GUARD`（已加非有限拒绝）/ `PRE-EXISTING`（既有守卫已覆盖，
 *          判据与错误码原样保留）/ `NA`（该入口**不读**该字段 ⇒ 不适用）/
 *          `STUB`（诚实桩，浮点字段不会被读）。
 *          **登记纪律**：只登记**真正审计并处理完**的条目；**不得**把全树一次性
 *          登记为已审计（那是假绿）⇒ 未审计的条目让门禁**如实红着**，作为下一批
 *          的驱动。台账是**只追加**的（多组并发追加 ⇒ 谁都不许重排/删改他人行）。
 *
 *      **如何新增登记**：审计完一个 (入口, 结构体, 字段) 后在台账里加一行；键
 *          （入口 + `结构体.字段路径`）必须与本脚本的清单**逐字一致**——用
 *          `--list` 打印清单来抄，别手打。**族级条目**的键是 `结构体[@头路径]`，
 *          盲区清单用 `--list` 输出的 `#BLIND|` 行抄。
 *
 *      **只读仓库**：本脚本只读 `include/XN/**` 与自己的台账文件，不改动仓库
 *          其它任何文件。
 *
 *      **两个必踩的坑（后来者请先读这一段）**：
 *        ① **台账假绿**——`const XnTool*` 也是**入参方向** ⇒ `XnTool` 的 14 个
 *           `double` 字段会进清单（属 Tool 层，本组**没有审计**）⇒ 若台账按
 *           **入口**登记，就会把"别的层的、没审计过的字段"登记成已处理 ⇒ **假绿**。
 *           ⇒ **台账必须按结构体粒度对齐**：只登记本批**真正审计过的结构体**的
 *           条目，其余（别的层的结构体）留在"未审计"清单里让门禁红着。
 *        ② **键定义内部不一致**——清单项的键若含入口前缀、而判定时又拼一次
 *           前缀，则**每一条**都会误判成"未审计"（本脚本初版即如此：988 条全部
 *           误报未审计 + 全部误报陈旧）。⇒ **键必须有单一真源**：清单项存
 *           `结构体.字段`，比较时统一拼成 `入口|结构体.字段`。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/json/os/re/sys/tempfile/time/pathlib）
 *          + 本目录 ghostapi.py 的 C++ 扫描器（注释/字符串剥离、预处理置空）
 *  导出:   CLI：structfloat.py [--root <源码根>] [--ledger <台账>] [--list] [--json]
 *                   [--selftest]
 *  不变量: 同一棵树两次运行**输出逐字节相同**（遍历按路径排序、输出按键排序）；
 *          台账不得有未命中的条目；只读仓库（只写自己的台账文件）；
 *          **别名成环不得挂死**（枚举必终止）
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev4  **「重复键＝坏条目」死规则修复**（W240 / P5）：查表键与写表键
 *                   **不同形** ⇒ 恒不命中 ⇒ 台账纪律「重复键＝坏条目」**当前无有效守门**。
 *                   机理：原 `:631` 查**裸 `key`**（`结构体.字段`），而 `:634` 写
 *                   **`f"{entry}|{key}"`**（入口 + 键）⇒ 两种键永不相等 ⇒ **两条完全
 *                   相同的登记不会被判为坏条目**（W238 实测：table=1 条 / bad=0 条）。
 *                   ⇒ 修法：查表键改为与写表键**同形**（`f"{entry}|{key}"`）——台账
 *                   条目的身份就是**「入口 + 键」双键**（与 rev3 的陈旧判定同口径）。
 *                   ⚠️ **为什么不是裸键**：真实台账 1040 行里裸键重复 **234** 种、双键
 *                   重复 **0** 种 ⇒ 若误用裸键判据，真实台账会凭空多出 234 种误报 ⇒
 *                   ⇒ 必须同时钉住**阴性对照**（不同入口同字段**不得**误报）。
 *                   ⇒ `--selftest` 补 **2 项**（同键重复**必须**报坏条目 + 不同入口同
 *                   字段**不得**误报）⇒ `--selftest` 14 项全绿（RC=0）。
 *      2026-10-20  rev3  **出参方向判据修复 + 陈旧判定改双键**（D-136）：① **入参
 *                   方向要求指针深度恰为 1**——`const Xxx**` 是**出参方向**（被调方
 *                   写 `*out = …`，不读 `Xxx` 的字段）⇒ 旧判据（只看类型名前缀）
 *                   把出参误判成入参 ⇒ 清单凭空多出 **59 条**假键（`XnMove` 16 /
 *                   `XnParamDesc` 39 / `XnDialectTable` 4）⇒ 实测清单 1112 → **1053**
 *                   （入口 162 → **146**），未审计 113 → **97**；`XnParamDesc` 的
 *                   浮点因此**只经指针间接到达** ⇒ 归入**盲区 B**（盲区 7 → **8**，
 *                   **可见**，D-103）。② **陈旧判定按「入口 + 键」双键**——台账条目
 *                   的身份就是双键；旧判据只看「结构体.字段」⇒ 同一结构体的**另一个**
 *                   入口还在枚举就掩盖了陈旧 ⇒ 已登记的**出参方向假键**永远清不掉。
 *                   ⇒ 依双键判定撤除 **43 条**陈旧登记（39 条 `XnParamDesc` +
 *                   4 条 `XnDialect_Find`/`_Builtin`）。③ **擦除路径**同样收紧
 *                   （`const void*` 不匹配 `const void**`）。④ **自测补 2 项**
 *                   （双指针出参不产生浮点键 + 同入口单指针入参仍展开）⇒
 *                   `--selftest` 12 项全绿（RC=0）。
 *      2026-10-20  rev2  **类型别名盲区修复**（D-103「盲区必须可见」）：枚举器
 *                   补**类型别名**解析（`typedef XnVec3 XnAxis;` 这类**无花括号**
 *                   的 typedef）⇒ 别名字段**不再不可见**。实测：清单 989 → 1112
 *                   （**+123** 条新可见键，入口 159 → 162，**0 条键消失**）；
 *                   其中 **+42** 条已被 W75 的两条**族级登记**覆盖（`XnIkOpts`
 *                   的 `work.z.*` 21 条 + `XnIkRotCtx` 的 `target.*` 21 条）⇒
 *                   W75 当批"守卫连同刀轴一并判"的成果**现在可见**；**+81** 条
 *                   为**新增未审计**（盲区变可见 ⇒ 门禁红变多，**正确**）。
 *                   **别名链**传递解析、**成环**判不可展开（不挂死）、**基础类型
 *                   别名**不产生浮点字段、**带结构体定义**的 typedef 仍按结构体
 *                   展开 ⇒ 5 组正反例 + 3 项解析器判据进 `--selftest`（RC=0）。
 *      2026-10-20  rev1  初版（门禁工具组：把 D-94 的第三类浮点入参变成永久门禁）
==============================================================================
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import tempfile
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Set, Tuple

try:
    from ghostapi import blank_preprocessor, strip_comments_and_strings
except ImportError:                                  # pragma: no cover
    print("ERROR: structfloat.py 依赖同目录的 ghostapi.py（文本剥离器真值源）。"
          "请确认 tools/ 下两个文件都在，并以 `python tools/structfloat.py` 运行"
          "（脚本目录须在 sys.path 上）。", file=sys.stderr)
    raise

ROOT = Path(__file__).resolve().parent.parent

# 嵌套展开的深度上限：顶层结构体 + 一层子结构体（`pos.tolChord` / `entryDir.x`）
MAX_DEPTH = 2

# 公共结构体：`typedef struct [XnName] { ... } [Alias];`
RE_STRUCT_OPEN = re.compile(r"typedef\s+struct\s+(?:Xn[A-Za-z0-9_]+\s*)?\{")
# 结构体字段：`[const] Type [*]name[array];`（一行一条）
#   1=类型 2=是否指针 3=字段名 4=是否数组
RE_FIELD = re.compile(
    r"^\s*(?:const\s+)?([A-Za-z_]\w*)\s*(\*)?\s*(\w+)\s*(\[[^\]]*\])?\s*;", re.M)
# 公共入口声明：`XnName(params);`（声明式；`{` 开头的定义不进本扫描面）
RE_DECL = re.compile(r"\b(Xn[A-Za-z0-9_]*)\s*\(([^;{()]*(?:\([^()]*\)[^;{()]*)*)\)\s*;")
# 形参里的结构体指针：`[const] Type* name`
# **rev2（D-136）：指针深度必须恰为 1**——`const T**` 是**出参方向**（调用方交出
# 一个"待填的指针槽"，被调方写 `*out = …`）⇒ 被调方**不读** `T` 的任何字段 ⇒
# **不是入参方向** ⇒ 不得枚举其浮点承载。旧判据（只看类型名前缀）把
# `const XnMove** mv` 这类**出参**误判成入参 ⇒ 清单凭空多出 **72 条**假键
# （XnMove 16 / XnParamDesc 39 / XnIkStation 13 / XnDialectTable 4）。
RE_PARAM_PTR = re.compile(r"(?:^|,)\s*(const\s+)?([A-Za-z_]\w*)\s*(\*+)\s*(\w+)?")
# 类型别名：`typedef <已有类型> <新名>;`（**无花括号** ⇒ 该 typedef **不是**结构体定义）
RE_ALIAS = re.compile(r"^\s*typedef\s+([A-Za-z_]\w*)\s+([A-Za-z_]\w*)\s*;", re.M)
# C/C++ 关键字：出现在 typedef 的**类型位**时**不是别名**——`typedef struct X Y;` 是
# **前向声明**，`typedef void (*Fn)(void);` 是**函数指针**（两者都不进别名表）。
C_KEYWORDS = frozenset({
    "auto", "bool", "char", "const", "double", "enum", "extern", "float", "inline",
    "int", "long", "restrict", "short", "signed", "static", "struct", "union",
    "unsigned", "void", "volatile",
})
# 别名链的最大长度（**防环兜底**）：链长超出 ⇒ 与成环同处理（判不可解析）。
MAX_ALIAS_CHAIN = 32

# 处置类别（台账第 4 段）
DISPOSITIONS = ("GUARD", "PRE-EXISTING", "NA", "STUB")


# ── 文本预处理 ────────────────────────────────────────────────────────────────
def read_code(path: Path) -> str:
    """读公共头并做扫描前处理（剥注释/字符串、置空预处理行）。"""
    text = path.read_text(encoding="utf-8", errors="replace")
    return blank_preprocessor(strip_comments_and_strings(text))


def parse_structs(code: str) -> Dict[str, List[Tuple[str, str]]]:
    """扫出公共结构体 → [(字段名, 类型名, 是否指针, 是否数组)]。

    **数组字段保留**（它们是浮点承载，只是**不可逐字段枚举**⇒ 归族级登记）；
    **指针字段保留**（用于识别"经指针间接到达"的盲区）。
    """
    out: Dict[str, List[Tuple[str, str, bool, bool]]] = {}
    for m in RE_STRUCT_OPEN.finditer(code):
        depth = 1
        i = m.end()
        while i < len(code) and depth > 0:
            if code[i] == "{":
                depth += 1
            elif code[i] == "}":
                depth -= 1
            i += 1
        if depth != 0:
            continue
        body = code[m.end():i - 1]
        tail = code[i:]
        name_m = re.match(r"\s*(Xn[A-Za-z0-9_]+)\s*;", tail)
        if name_m is None:
            continue
        name = name_m.group(1)
        fields: List[Tuple[str, str, bool, bool]] = []
        for fm in RE_FIELD.finditer(body):
            fields.append((fm.group(3), fm.group(1),
                           fm.group(2) is not None, fm.group(4) is not None))
        out[name] = fields
    return out


def parse_aliases(code: str) -> List[Tuple[str, str]]:
    """扫出**类型别名** → [(别名, 被别名的类型名)]。

    **只认"无花括号"的 typedef**：`typedef struct { ... } Name;` 是**结构体定义**
    （由 `parse_structs` 展开，**不得**误判成别名）；`typedef struct X Y;` 是
    **前向声明**（类型位是关键字 `struct` ⇒ 拒收）；`typedef void (*Fn)(void);` 是
    **函数指针**（形态不匹配 ⇒ 拒收）。
    **基础类型别名**（`typedef int32_t XnStatus;`）**进表但不解结构**——它不产生
    浮点字段（解析到它时按"非结构体"收口）。
    """
    out: List[Tuple[str, str]] = []
    for m in RE_ALIAS.finditer(code):
        target, alias = m.group(1), m.group(2)
        if target in C_KEYWORDS:
            continue
        out.append((alias, target))
    return out


def resolve_alias(name: str, alias_map: Dict[str, Tuple[str, str]]
                  ) -> Optional[Tuple[str, str]]:
    """沿**别名链**解析 `name` → (最终类型名, 该 typedef 所在头)；不可解析 ⇒ None。

    **成环即止**：`typedef A B; typedef B A;` ⇒ 链上出现重复名 ⇒ 返回 None
    （**不可展开**）⇒ 既不挂死也不无限递归；`MAX_ALIAS_CHAIN` 另设长度兜底。
    **基础类型别名**正常解析到 `int32_t` 之类（调用方按"非结构体"收口）。
    """
    seen: Set[str] = set()
    cur, hdr = name, ""
    for _ in range(MAX_ALIAS_CHAIN):
        if cur in seen:
            return None                     # 别名成环 ⇒ 不可展开
        seen.add(cur)
        nxt = alias_map.get(cur)
        if nxt is None:
            return (cur, hdr)               # 链尾：cur 就是真实类型名
        cur, hdr = nxt
    return None                             # 链超长 ⇒ 不可展开


def parse_decls(code: str) -> List[Tuple[str, str]]:
    """扫出公共入口声明 → [(函数名, 形参串)]（跳过函数指针 typedef）。"""
    out: List[Tuple[str, str]] = []
    for m in RE_DECL.finditer(code):
        fn, params = m.group(1), m.group(2)
        if "(*" in params:
            continue                  # 函数指针：不是公共入口
        out.append((fn, params))
    return out


# ── 浮点字段收集 ──────────────────────────────────────────────────────────────
def float_fields(structs: Dict[Tuple[str, str], List[Tuple[str, str, bool, bool]]],
                 key: Tuple[str, str], depth: int = 0, prefix: str = "",
                 resolver: Optional[Callable[[str, str],
                                             Optional[Tuple[str, str]]]] = None
                 ) -> List[str]:
    """结构体携带的**标量**浮点字段路径（值类型子结构体展开一层）。

    **数组字段不在此列**（`double x[6];` 的元素不是"字段"⇒ 不可逐字段枚举⇒
    归族级登记）；**指针字段不在此列**（指向另一个结构体⇒ 属"间接承载"）。
    `resolver` 把**字段的类型名**解析成可展开的结构体键（**含类型别名**）⇒
    `typedef XnVec3 XnAxis;` 的字段 `XnAxis z;` 与 `XnVec3 z;` **同口径**展开。
    """
    res: List[str] = []
    for fname, ftype, is_ptr, is_array in structs.get(key, []):
        if ftype == "double":
            if not is_array:
                res.append(prefix + fname)
            continue
        if is_ptr or is_array:
            continue
        sub = None
        if resolver is not None:
            sub = resolver(ftype, key[1])
        if sub is not None and sub in structs and depth < MAX_DEPTH:
            res.extend(float_fields(structs, sub, depth + 1, prefix + fname + ".",
                                    resolver))
    return res


# ── 枚举清单 ──────────────────────────────────────────────────────────────────
def collect(root: Path) -> Dict[str, object]:
    """枚举清单、盲区与统计。

    @return 字典：items（清单）/ blind（盲区结构体）/ conflicts（同名键歧义）/
            stats（计数）。清单按 (入口, 结构体, 字段) 排序 ⇒ 两次运行逐字节相同。
    """
    inc = root / "include" / "XN"
    structs: Dict[Tuple[str, str], List[Tuple[str, str, bool, bool]]] = {}
    by_name: Dict[str, List[str]] = {}
    alias_map: Dict[str, Tuple[str, str]] = {}   # 别名 → (实际类型名, typedef 所在头)
    alias_conflicts: List[str] = []
    decls: List[Tuple[str, str, str]] = []      # (函数名, 形参串, 头文件相对路径)
    headers = 0
    for p in sorted(inc.rglob("*.h")):
        headers += 1
        code = read_code(p)
        rel = p.relative_to(root).as_posix()
        for name, fields in parse_structs(code).items():
            structs.setdefault((name, rel), fields)
            by_name.setdefault(name, []).append(rel)
        for alias, target in parse_aliases(code):
            prev = alias_map.get(alias)
            if prev is not None and prev[0] != target:
                # 同名别名指向**不同目标** ⇒ 静态不可判定 ⇒ 剔除（不可解析）
                alias_conflicts.append(f"{alias} ⇒ {prev[0]}（{prev[1]}）"
                                       f" / {target}（{rel}）")
                alias_map.pop(alias, None)
                continue
            alias_map.setdefault(alias, (target, rel))
        for fn, params in parse_decls(code):
            decls.append((fn, params, rel))

    def struct_key(ftype: str, host_rel: str) -> Optional[Tuple[str, str]]:
        """类型名 → 可展开的结构体键 (名, 头)；静态不可判定 ⇒ None。

        **先按直接名查**（该类型自己有结构体定义）→ 查不到则**按别名解析后重查**
        （`typedef XnVec3 XnAxis;` ⇒ `XnAxis` 展开为 `XnVec3` 的字段集）。
        消歧顺序沿用「枚举口径」：**同头优先** → **唯一名** → **跨头同名 ⇒ 歧义**。
        """
        cands = by_name.get(ftype, [])
        if cands:
            if host_rel in cands:
                return (ftype, host_rel)
            if len(cands) == 1:
                return (ftype, cands[0])
            return None
        tgt = resolve_alias(ftype, alias_map)
        if tgt is None:
            return None                      # 成环 / 链超长 / 未知类型
        tname, theader = tgt
        tcands = by_name.get(tname, [])
        if not tcands:
            return None                      # 基础类型别名（`typedef int32_t XnStatus;`）
        if theader in tcands:
            return (tname, theader)
        if len(tcands) == 1:
            return (tname, tcands[0])
        return None

    def resolve(typ: str, rel: str) -> List[Tuple[str, str]]:
        """入口所在头 `rel` 里的类型名 `typ` 解析成 (名, 头) 列表。

        **类型别名同样解析**：`const XnAxis*` ⇒ 解析为 `XnVec3`（其字段集）⇒ 键的
        结构体名取**解析后的真实结构体**（与嵌套展开的「字段名按原文」一致）。
        """
        cands = by_name.get(typ, [])
        if rel in cands:
            return [(typ, rel)]
        if len(cands) == 1:
            return [(typ, cands[0])]
        tgt = resolve_alias(typ, alias_map)
        if tgt is None:
            return []
        tname, theader = tgt
        tcands = by_name.get(tname, [])
        if theader in tcands:
            return [(tname, theader)]
        if len(tcands) == 1:
            return [(tname, tcands[0])]
        return []                      # 跨头同名 ⇒ 歧义（盲区 C）

    # 可达性：`const Xxx*` 入参 ⇒ 该结构体（按 名+头）**直接可达**。
    # **同名消歧规则**：公共头里**同名不同义**的结构体存在（如 Math 族与
    # Strategy 族各有一个 `XnTrochoidOpts`）⇒ 只看类型名**无法**判定某个入口
    # 的 `const Xxx*` 指的是哪一族 ⇒ 消歧顺序：**同头优先**（入口与结构体在
    # 同一头 ⇒ 精确）→ **唯一名**（全树只有一族）→ **跨头同名 ⇒ 歧义**
    # （不展开字段，转入盲区 C：静态不可枚举）。
    reachable: Set[Tuple[str, str]] = set()
    entry_count = 0
    decls_by_entry: List[Tuple[str, Set[str], str]] = []
    for fn, params, rel in decls:
        in_params: Set[str] = set()
        for pm in RE_PARAM_PTR.finditer(params):
            constness, typ, stars = pm.group(1), pm.group(2), pm.group(3)
            # **rev2（D-136）：指针深度 > 1 ⇒ 出参方向**（`const T**` 的被调方写
            # `*out = …`，**不读** `T` 的字段）⇒ 不是入参方向 ⇒ 不枚举。
            if len(stars) != 1:
                continue
            # **别名形参也要算数**（`const XnAxis*` ⇒ 解析得到 `XnVec3`）⇒ 用
            # `resolve` 判"能否解析到一个结构体"，而不是"名字是否在 by_name 里"
            # （基础类型别名 `const XnStatus*` 解析不到结构体 ⇒ 不计入）。
            if constness and resolve(typ, rel):
                in_params.add(typ)
        if not in_params:
            continue
        entry_count += 1
        decls_by_entry.append((fn, in_params, rel))

    for fn, in_params, rel in decls_by_entry:
        for typ in sorted(in_params):
            for key in resolve(typ, rel):
                reachable.add(key)

    items: List[Dict[str, str]] = []
    seen: Set[Tuple[str, str, str]] = set()
    field_owner: Dict[Tuple[str, str], str] = {}   # (结构体, 字段) → 头（查歧义）
    conflicts: List[Dict[str, str]] = []
    for fn, in_params, rel in decls_by_entry:
        for typ in sorted(in_params):
            for typ2, srel in resolve(typ, rel):
                sfields = structs.get((typ2, srel), [])
                for field in float_fields(structs, (typ2, srel), 0, "", struct_key):
                    key = (fn, typ2, field)
                    if key in seen:
                        continue
                    seen.add(key)
                    items.append({
                        "entry": fn,
                        "struct": typ2,
                        "field": field,
                        "key": f"{typ2}.{field}",
                        "path": srel,
                    })
                    owner = field_owner.get((typ2, field))
                    if owner is None:
                        field_owner[(typ2, field)] = srel
                    elif owner != srel:
                        # 同名结构体 + 同名字段 ⇒ 台账键歧义（如两族 XnTrochoidOpts）
                        conflicts.append({
                            "struct": typ2, "field": field,
                            "paths": f"{owner}, {srel}",
                        })
    items.sort(key=lambda it: (it["entry"], it["struct"], it["field"]))

    # ── 盲区：浮点承载**不可逐字段枚举**的结构体 ──────────────────────────
    #  A 类「擦除」：含浮点承载、**不可达**、且是**选项结构体**（`*Opts`）⇒
    #     只能经类型擦除路径（`const void*` 形参，如 `XnStrategy_Run`）到达。
    #  B 类「间接」：可直接到达，但浮点**经数组或指针间接**承载
    #     （`double x[6];`、`const T* p;` 指向含浮点的 T）。
    #  C 类「同名歧义」：类型名在多个头定义且被**跨头**引用 ⇒ 静态无法判定
    #     归属 ⇒ 不可逐字段枚举。
    erased: List[str] = []
    for fn, params, rel in decls:
        # 只认**入参方向**的擦除（`const void*`）；`void**` / `const void**` 是出参
        # （**rev2 / D-136**：负向先行 ⇒ `const void**` 不被当成擦除路径）。
        if re.search(r"\bconst\s+void\s*\*(?!\*)", params):
            erased.append(fn)
    erased.sort()
    ambiguous_types: Set[str] = set()
    for fn, in_params, rel in decls_by_entry:
        for typ in in_params:
            if len(by_name.get(typ, [])) > 1 and not resolve(typ, rel):
                ambiguous_types.add(typ)

    def child_keys(typ: str, srel: str) -> Tuple[List[Tuple[str, str]],
                                                  List[Tuple[str, str]]]:
        """结构体 (typ, srel) 的子结构体：值类型（可随宿主展开）与指针/数组（间接）。

        **类型别名同样计入**（`XnAxis z;` ⇒ 子结构体是 `XnVec3`）⇒ 别名字段的
        浮点**随宿主进清单** ⇒ 不再是"看不见的承载"。
        """
        val: List[Tuple[str, str]] = []
        ind: List[Tuple[str, str]] = []
        for _f, ftype, is_ptr, is_array in structs.get((typ, srel), []):
            if ftype == "double":
                continue
            target = struct_key(ftype, srel)
            if target is None:
                continue
            if is_ptr or is_array:
                ind.append(target)
            else:
                val.append(target)
        return val, ind

    # 可枚举闭包 E：直接可达的结构体 + 其**值类型**嵌套的结构体
    # （值类型子结构体的浮点随宿主进入清单 ⇒ **不是**盲区）。
    enum_set: Set[Tuple[str, str]] = set()
    stack = list(reachable)
    while stack:
        key = stack.pop()
        if key in enum_set:
            continue
        enum_set.add(key)
        val, _ind = child_keys(key[0], key[1])
        stack.extend(val)

    # 间接可达：E 中某结构体以**指针/数组**引用的结构体（其浮点不可枚举）。
    indirect: Set[Tuple[str, str]] = set()
    for key in enum_set:
        _val, ind = child_keys(key[0], key[1])
        indirect.update(ind)

    blind: List[Dict[str, str]] = []
    for (typ, srel), sfields in sorted(structs.items()):
        has_double = any(t == "double" for _, t, _, _ in sfields)
        if not has_double:
            continue
        if typ in ambiguous_types:
            blind.append({"struct": typ, "path": srel, "kind": "C",
                          "why": "同名结构体被跨头引用 ⇒ 静态无法判定归属，"
                                 "不可逐字段枚举"})
            continue
        if (typ, srel) in enum_set:
            arr = [f for f, t, _, a in sfields if t == "double" and a]
            if arr:
                blind.append({
                    "struct": typ, "path": srel, "kind": "B",
                    "why": f"浮点经数组字段 {'、'.join(arr)} 承载（不可逐字段枚举）"})
            continue
        if (typ, srel) in indirect:
            blind.append({"struct": typ, "path": srel, "kind": "B",
                          "why": "浮点经**指针/数组**间接到达（宿主只暴露指针，"
                                 "静态不可逐字段枚举）"})
            continue
        if typ.endswith("Opts"):
            blind.append({
                "struct": typ, "path": srel, "kind": "A",
                "why": "选项结构体但无带类型的指针入参可达 ⇒ 只能经类型擦除路径"
                       f"到达（`const void*` 形参入口：{', '.join(erased)}）"})

    stats = {
        "headers": headers,
        "float_structs": len({t for (t, _r), f in structs.items()
                              if any(ft == "double" for _, ft, _, _ in f)}),
        "entries": entry_count,
        "items": len(items),
        "blind": len(blind),
        "conflicts": len(conflicts),
        "aliases": len(alias_map),
        "alias_conflicts": len(alias_conflicts),
    }
    return {"items": items, "blind": blind, "conflicts": conflicts,
            "alias_conflicts": alias_conflicts, "stats": stats}


# ── 审计台账 ──────────────────────────────────────────────────────────────────
def load_ledger(path: Path) -> Tuple[Dict[str, str], Dict[str, str], List[str]]:
    """读审计台账 → (逐条表, 族级表, 坏条目列表)。

    **逐条条目**（7 段）：`STRUCTFLOAT | <入口> | <结构体>.<字段> | <处置> | <理由> |
    <轮次> | <负责人>`（与 `tools/deadopts-bless.txt` 同形：理由/轮次/负责人缺一即
    坏条目——"裸条目进不来"）。

    **族级条目**（5 段）：`STRUCTFLOAT-FAMILY | <结构体[@头路径]> | <理由> | <轮次> |
    <负责人>`——语义见文件头"族级登记"一节。**理由是强制字段**：为空即坏条目
    （拒收）⇒ 防"借族级登记绕过审计"。
    """
    table: Dict[str, str] = {}
    family: Dict[str, str] = {}
    bad: List[str] = []
    if not path.is_file():
        return table, family, bad
    for ln, raw in enumerate(path.read_text(encoding="utf-8").split("\n"), 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        parts = [p.strip() for p in s.split("|")]
        if not parts:
            continue
        rule = parts[0]
        if rule == "STRUCTFLOAT-FAMILY":
            if len(parts) != 5:
                bad.append(f"{path.as_posix()}:{ln}: 族级条目缺段（须 5 段）：{s[:60]}")
                continue
            _r, fkey, freason, frnd, fowner = parts
            if not fkey or not freason or not frnd or not fowner:
                bad.append(f"{path.as_posix()}:{ln}: 族级条目缺结构体/**理由**/轮次/负责人"
                           "（理由是强制字段：无理由的族级登记一律拒收）")
                continue
            if fkey in family:
                bad.append(f"{path.as_posix()}:{ln}: 族级键 `{fkey}` 重复登记")
                continue
            family[fkey] = freason
            continue
        if len(parts) != 7:
            bad.append(f"{path.as_posix()}:{ln}: 台账条目缺段（须 7 段）：{s[:60]}")
            continue
        rule, entry, key, disp, reason, rnd, owner = parts
        if rule != "STRUCTFLOAT":
            bad.append(f"{path.as_posix()}:{ln}: 规则号须为 STRUCTFLOAT，实为 `{rule}`")
            continue
        if disp not in DISPOSITIONS:
            bad.append(f"{path.as_posix()}:{ln}: 处置须为 {'/'.join(DISPOSITIONS)}，"
                       f"实为 `{disp}`")
            continue
        if not entry or not key or not reason or not rnd or not owner:
            bad.append(f"{path.as_posix()}:{ln}: 台账条目缺入口/键/理由/轮次/负责人")
            continue
        # **rev4（W240 / P5）**：查表键必须与**写表键同形**（`f"{entry}|{key}"`）。
        # 原实现查的是**裸 `key`**（`结构体.字段`），而写表用的是**双键**
        # （`入口|结构体.字段`）⇒ 两种键**永不相等** ⇒ 查表**恒不命中** ⇒
        # 台账纪律「重复键＝坏条目」**从来没有生效过**（W238 实测：两条完全相同的
        # 登记 ⇒ table 1 条 / bad 0 条 ⇒ 门禁仍绿）。
        # ⇒ 台账条目的身份是**「入口 + 键」双键**（与 rev3 的陈旧判定同一口径：
        # 同一结构体的**另一个**入口还在枚举 ⇒ 不是重复）。
        _dup_key = f"{entry}|{key}"
        if _dup_key in table:
            bad.append(f"{path.as_posix()}:{ln}: 键 `{_dup_key}` 重复登记")
            continue
        table[_dup_key] = disp
    return table, family, bad


# ── 判定 ──────────────────────────────────────────────────────────────────────
def family_covers(family: Dict[str, str], struct: str, path: str) -> bool:
    """族级登记是否覆盖 (结构体, 所在头)。

    族级键 `名@头路径` ⇒ 精确匹配该 (名, 头)；`名`（无 `@`）⇒ 该名下所有头。
    """
    for fkey in family:
        if "@" in fkey:
            fname, fpath = fkey.split("@", 1)
            if fname == struct and fpath == path:
                return True
        elif fkey == struct:
            return True
    return False


def analyze(root: Path, ledger_path: Path) -> Dict[str, object]:
    """主判据：清单与台账求差。返回可 JSON 化的结果字典。

    **三态**：① 逐条已登记 ⇒ 已审计；② 逐条未登记且未被族级覆盖 ⇒ **未审计**（红）；
    ③ 族级登记（**不可枚举**，门禁枚举不到 ⇒ **不判陈旧**）。
    """
    got = collect(root)
    items = got["items"]
    stats = got["stats"]
    ledger, family, bad = load_ledger(ledger_path)
    # **rev3（D-136）：陈旧判定按「入口 + 键」双键**——台账条目的身份就是双键
    # （`table[f"{entry}|{key}"]`）⇒ 只有当**这一对**不再被枚举时，该条目才陈旧。
    # 旧判据只看「结构体.字段」⇒ 同一结构体的**另一个**入口还在枚举 ⇒ 陈旧被
    # 掩盖 ⇒ 已登记的**出参方向假键**（`const T**`）永远清不掉。
    item_pairs = {f"{it['entry']}|{it['key']}" for it in items}
    unaudited = [it for it in items
                  if f"{it['entry']}|{it['key']}" not in ledger
                  and not family_covers(family, it["struct"], it["path"])]
    stale = sorted(k for k in ledger if k not in item_pairs)
    # 盲区：族级登记覆盖的盲区结构体**移出**盲区清单（已审计 ⇒ 不再是盲区）。
    blind_open = [b for b in got["blind"]
                  if not family_covers(family, b["struct"], b["path"])]
    blind_done = [b for b in got["blind"]
                  if family_covers(family, b["struct"], b["path"])]
    return {
        "stats": stats,
        "items": items,
        "ledger_size": len(ledger),
        "family_size": len(family),
        "family": family,
        "unaudited": unaudited,
        "stale": stale,
        "blind_open": blind_open,
        "blind_done": blind_done,
        "conflicts": got["conflicts"],
        "alias_conflicts": got["alias_conflicts"],
        "ledger_bad": bad,
        "violations": len(unaudited) + len(stale) + len(bad) + len(blind_open),
    }


def report(res: Dict[str, object], as_json: bool) -> int:
    """打印结果并返回退出码（0 = 全过；1 = 有未审计/盲区/陈旧/坏条目）。"""
    stats = res["stats"]
    unaudited = res["unaudited"]
    stale = res["stale"]
    bad = res["ledger_bad"]
    blind_open = res["blind_open"]
    blind_done = res["blind_done"]
    if as_json:
        print(json.dumps({
            "stats": stats,
            "ledger_size": res["ledger_size"],
            "family_size": res["family_size"],
            "family": res["family"],
            "unaudited": unaudited,
            "stale": stale,
            "blind_open": blind_open,
            "blind_done": blind_done,
            "conflicts": res["conflicts"],
            "alias_conflicts": res["alias_conflicts"],
            "ledger_bad": bad,
            "violations": res["violations"],
        }, ensure_ascii=False, indent=2, sort_keys=True))
        return 1 if res["violations"] else 0

    print("XN · 结构体承载浮点的入参门禁（第三类浮点入参，D-94）")
    print(f"  扫描面：include/XN/**.h（{stats['headers']} 个公共头）")
    print(f"  含 double 字段的公共结构体：{stats['float_structs']} 个")
    print(f"  类型别名（`typedef A B;`）：{stats['aliases']} 条"
          f"（别名成环/同名歧义 {stats['alias_conflicts']} 条）")
    print(f"  入参方向入口（以该结构体指针入参）：{stats['entries']} 个")
    print(f"  清单条目（入口 × 结构体 × 浮点字段）：{stats['items']} 条")
    print(f"  台账已登记：{res['ledger_size']} 条（逐条）"
          f" + {res['family_size']} 条（族级/不可枚举）")
    if unaudited:
        print(f"  ✗ 未审计条目：{len(unaudited)} 条")
        for it in unaudited:
            print(f"    - {it['entry']} | {it['struct']}.{it['field']}"
                  f"  ({it['path']})")
    else:
        print("  ✓ 未审计条目：0 条")
    if blind_open:
        print(f"  ✗ 盲区结构体（浮点承载**不可逐字段枚举**）：{len(blind_open)} 个")
        for b in blind_open:
            print(f"    - {b['struct']}  [{b['kind']} 类]  ({b['path']})：{b['why']}")
    else:
        print("  ✓ 盲区结构体：0 个")
    if blind_done:
        print(f"  ✓ 已由族级登记覆盖的盲区：{len(blind_done)} 个"
              f"（族级登记数 {res['family_size']} 条）")
        for b in blind_done:
            print(f"    - {b['struct']}  [{b['kind']} 类]  ({b['path']})")
    else:
        print(f"  族级登记数：{res['family_size']} 条")
    if res["conflicts"]:
        print(f"  ⚠ 同名结构体的键歧义：{len(res['conflicts'])} 处"
              f"（同名 + 同名字段 ⇒ 台账键不唯一，需以 `结构体@头` 区分）")
        for c in res["conflicts"]:
            print(f"    - {c['struct']}.{c['field']}  ({c['paths']})")
    if res["alias_conflicts"]:
        print(f"  ⚠ 同名类型别名的歧义：{len(res['alias_conflicts'])} 处"
              f"（同一别名指向不同类型 ⇒ 静态不可判定 ⇒ 不可展开）")
        for c in res["alias_conflicts"]:
            print(f"    - {c}")
    if stale:
        print(f"  ✗ 台账陈旧条目（清单里已不存在）：{len(stale)} 条")
        for key in stale:
            print(f"    - {key}")
    else:
        print("  ✓ 台账陈旧条目：0 条")
    for msg in bad:
        print(f"  ✗ 台账坏条目：{msg}")
    print(f"  待处理合计（未审计 {len(unaudited)} + 盲区 {len(blind_open)}）："
          f"{len(unaudited) + len(blind_open)} 条")
    print(f"  合计违规：{res['violations']} 条 ⇒ "
          f"{'红（未审计即红）' if res['violations'] else '绿'}")
    return 1 if res["violations"] else 0


# ── selftest（判据自测：合成正反例，不扫描代码树）────────────────────────────
# 夹具：合成公共头（5 组：别名 / 别名链 / 别名成环 / 基础类型别名 / 结构体定义）
FIX_ALIAS = """typedef struct XnVec3 {
    double x;
    double y;
    double z;
} XnVec3;

typedef XnVec3 XnAlias;

typedef struct XnHolder {
    XnVec3 plain;
    XnAlias aliased;
} XnHolder;

XnStatus XnT1_Take(const XnHolder* holder);
"""

FIX_CHAIN = """typedef XnVec3 XnChainA;
typedef XnChainA XnChainB;

typedef struct XnChainHolder {
    XnChainB v;
} XnChainHolder;

XnStatus XnT2_Take(const XnChainHolder* h);
"""

FIX_CYCLE = """typedef XnCycleB XnCycleA;
typedef XnCycleA XnCycleB;

typedef struct XnCycleHolder {
    XnCycleA v;
    double d;
} XnCycleHolder;

XnStatus XnT3_Take(const XnCycleHolder* h);
"""

FIX_BASE = """typedef int32_t XnCount;

typedef struct XnBaseHolder {
    XnCount n;
    double d;
} XnBaseHolder;

XnStatus XnT4_Take(const XnBaseHolder* h);
"""

FIX_OWN = """typedef struct XnOwn {
    double a;
    double b;
} XnOwn;

typedef struct XnOwnHolder {
    XnOwn o;
} XnOwnHolder;

XnStatus XnT5_Take(const XnOwnHolder* h);
"""

# **rev2（D-136）夹具**：**双指针形参是出参方向** ⇒ 其结构体的浮点承载
# **不得**进清单（被调方写 `*out = …`，不读任何字段）；同入口的**单指针**
# 入参仍须照常展开（不得误伤）。
FIX_DP = """typedef struct XnDpThing {
    double x;
    double y;
} XnDpThing;

typedef struct XnDpHolder {
    double z;
} XnDpHolder;

XnStatus XnT6_Take(const XnDpHolder* h, const XnDpThing** out);
"""


def selftest() -> int:
    """用合成正反例钉住「类型别名」枚举判据的两侧行为。

    **为何必须内建**：判据被改坏时门禁**不会自己喊疼**——**漏检**（别名不解析 ⇒
    浮点承载不可见 ⇒ D-103 的盲区隐形）与**误检**（基础类型别名被当结构体展开）
    两种失效都表现为"门禁绿"⇒ 无人喊疼。

    **五组正反例**：① 别名字段**应当**进清单；② 别名链**应当**解到最终类型；
    ③ 别名成环**不得**挂死/无限递归（**必须终止**）；④ 基础类型别名**不得**产生
    浮点字段；⑤ **有结构体定义**的 typedef **仍**按结构体展开（不得被误判成别名）。

    **rev4（W240 / P5）追加第 6 组**：台账「重复键＝坏条目」判据。该判据此前是
    **死规则**（查表键与写表键不同形 ⇒ 恒不命中 ⇒ 重复登记**永远不判红**）⇒ 必须
    用合成台账把**两侧**都钉住：⑦ 同入口同键重复 ⇒ **必须**报坏条目；⑧ 不同入口
    同字段 ⇒ **不得**误报。
    """
    bad = 0

    def chk(name: str, cond: bool, detail: str = "") -> None:
        nonlocal bad
        if cond:
            print(f"  selftest OK    {name}")
        else:
            print(f"  selftest FAILED {name}：{detail}")
            bad += 1

    fixtures = {"T1.h": FIX_ALIAS, "T2.h": FIX_CHAIN, "T3.h": FIX_CYCLE,
                "T4.h": FIX_BASE, "T5.h": FIX_OWN, "T6.h": FIX_DP}
    with tempfile.TemporaryDirectory(prefix="xn_sf_selftest_") as td:
        root = Path(td)
        inc = root / "include" / "XN"
        inc.mkdir(parents=True)
        for name, body in fixtures.items():
            (inc / name).write_text(body, encoding="utf-8")
        # ① 枚举必须**终止**（成环夹具若让递归失控 ⇒ 抛错/超时 ⇒ 判红）
        t0 = time.monotonic()
        try:
            got = collect(root)
        except Exception as exc:                    # 自测要抓**任何**异常（含递归失控）
            print(f"  selftest FAILED 枚举成环夹具未终止：{exc!r}")
            return 1
        elapsed = time.monotonic() - t0
    keys = {f"{it['entry']}|{it['key']}" for it in got["items"]}

    want_alias = {"XnT1_Take|XnHolder.aliased.x", "XnT1_Take|XnHolder.aliased.y",
                  "XnT1_Take|XnHolder.aliased.z"}
    chk("① 别名字段进清单（正例）",
        want_alias <= keys,
        f"缺 {sorted(want_alias - keys)}")
    chk("① 直接名字段仍进清单（正例·未回归）",
        {"XnT1_Take|XnHolder.plain.x", "XnT1_Take|XnHolder.plain.y",
         "XnT1_Take|XnHolder.plain.z"} <= keys,
        "直接名展开被破坏")
    chk("② 别名链解到最终类型（正例）",
        {"XnT2_Take|XnChainHolder.v.x", "XnT2_Take|XnChainHolder.v.y",
         "XnT2_Take|XnChainHolder.v.z"} <= keys,
        "别名链未传递解析")
    chk("③ 别名成环：终止且不展开（反例）",
        elapsed < 10.0
        and not any(k.startswith("XnT3_Take|XnCycleHolder.v.") for k in keys),
        f"成环未终止或仍展开了环上的字段（{elapsed:.3f}s）")
    chk("③ 别名成环：同结构体的直接字段仍在（反例·未回归）",
        "XnT3_Take|XnCycleHolder.d" in keys, "成环夹具把正常字段也吞了")
    chk("④ 基础类型别名不产生浮点字段（反例）",
        "XnT4_Take|XnBaseHolder.d" in keys
        and not any(k.startswith("XnT4_Take|XnBaseHolder.n") for k in keys),
        "基础类型别名被当结构体展开了")
    chk("⑤ 有结构体定义的 typedef 仍按结构体展开（反例）",
        {"XnT5_Take|XnOwnHolder.o.a", "XnT5_Take|XnOwnHolder.o.b"} <= keys,
        "带结构体定义的 typedef 被误判成别名")

    # **rev2（D-136）**：双指针形参是**出参方向** ⇒ 其浮点承载**不得**进清单；
    # 同入口的**单指针**入参**仍须**展开（不得误伤）。
    chk("⑥ 双指针形参（出参方向）不产生浮点键（反例）",
        not any(k.startswith("XnT6_Take|XnDpThing.") for k in keys),
        "出参方向的双指针被当入参枚举")
    chk("⑥ 同入口的单指针入参仍展开（正例·未回归）",
        "XnT6_Take|XnDpHolder.z" in keys,
        "单指针入参被误伤（连带丢了真实审计面）")

    # 别名解析的**单元级**判据：成环 / 自环 / 链超长 ⇒ 不可解析（不得抛错）
    amap = {"A": ("B", "h.h"), "B": ("A", "h.h")}
    chk("③ 别名成环：解析器返回不可解析（反例）",
        resolve_alias("A", amap) is None, "成环未判不可解析")
    chk("③ 别名自环：解析器返回不可解析（反例）",
        resolve_alias("S", {"S": ("S", "h.h")}) is None, "自环未判不可解析")
    chk("② 别名链：解析器逐级传递（正例）",
        resolve_alias("C", {"C": ("D", "h.h"), "D": ("E", "h.h")}) == ("E", "h.h"),
        "别名链未传递到最终类型")

    # ── **rev4（W240 / P5）**：台账「重复键＝坏条目」判据 ──────────────────────
    # 这条判据此前是**死规则**（查表键与写表键不同形 ⇒ 恒不命中 ⇒ 重复登记永远
    # 不会被判红）⇒ 必须钉住**两侧**：
    #   ⑦ **正例**：两条**完全相同**的登记（同入口 + 同键）⇒ **必须**报为坏条目。
    #   ⑧ **阴性对照**：**不同入口** + **同一字段** ⇒ **不得**误报——台账条目的
    #     身份是「入口 + 键」**双键**；真实台账裸键重复 **234** 种、双键重复
    #     **0** 种 ⇒ 若误用裸键判据，真实台账会凭空多出 234 种误报 ⇒ 阴性对照
    #     是**必须**的（否则"把死规则改成另一条错规则"也算通过）。
    with tempfile.TemporaryDirectory(prefix="xn_sf_dup_") as td:
        led = Path(td) / "ledger.txt"
        # ⑦ 正例：同入口 + 同键（处置/理由不同 ⇒ 仍是**重复登记**）
        led.write_text(
            "STRUCTFLOAT | XnT7_Take | XnDupHolder.v.x | GUARD | 理由甲 | W240 | 甲\n"
            "STRUCTFLOAT | XnT7_Take | XnDupHolder.v.x | PRE-EXISTING | 理由乙 | W240 | 乙\n",
            encoding="utf-8")
        t_dup, _f_dup, b_dup = load_ledger(led)
        # ⑧ 阴性对照：不同入口 + 同一字段 ⇒ 两个**不同**的条目
        led.write_text(
            "STRUCTFLOAT | XnT7_Take | XnDupHolder.v.x | GUARD | 理由甲 | W240 | 甲\n"
            "STRUCTFLOAT | XnT8_Take | XnDupHolder.v.x | GUARD | 理由丙 | W240 | 丙\n",
            encoding="utf-8")
        t_two, _f_two, b_two = load_ledger(led)

    chk("⑦ 同入口同键重复登记必须判为坏条目（正例）",
        len(b_dup) == 1 and "重复登记" in b_dup[0] and len(t_dup) == 1,
        f"期望 1 条坏条目 + 保留 1 条登记，实得 bad={len(b_dup)} 条 / table={len(t_dup)} 条"
        f"（坏条目={b_dup}）")
    chk("⑧ 不同入口同字段不得误报（阴性对照）",
        len(b_two) == 0 and len(t_two) == 2,
        f"期望 0 条坏条目 + 2 条登记，实得 bad={len(b_two)} 条 / table={len(t_two)} 条"
        f"（坏条目={b_two}）")

    if bad:
        print(f"selftest FAILED: {bad} 项失败")
        return 1
    print(f"selftest OK: 类型别名判据 5 组正反例 + 3 项解析器判据"
          f" + 台账重复键判据 2 项全部命中预期"
          f"（成环夹具枚举耗时 {elapsed:.3f}s）")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="第三类浮点入参门禁：结构体指针承载的浮点字段必须被审计并登记")
    ap.add_argument("--root", default=str(ROOT), help="源码根（默认仓库根）")
    ap.add_argument("--ledger", default=None,
                    help="审计台账路径（默认 <root>/tools/structfloat-audit.txt）")
    ap.add_argument("--list", action="store_true",
                    help="只打印清单（不判定）——用于抄台账的键")
    ap.add_argument("--json", action="store_true", help="以 JSON 输出结果")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑类型别名判据自测（合成正反例），不扫描代码树")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    root = Path(args.root).resolve()
    if not (root / "include" / "XN").is_dir():
        print(f"ERROR: 在 {root} 下找不到 include/XN（源码根不对？）", file=sys.stderr)
        return 2
    ledger_path = (Path(args.ledger) if args.ledger
                   else root / "tools" / "structfloat-audit.txt")

    if args.list:
        got = collect(root)
        for it in got["items"]:
            print(f"{it['entry']}|{it['struct']}.{it['field']}|{it['path']}")
        for b in got["blind"]:
            print(f"#BLIND|{b['struct']}@{b['path']}|{b['kind']} 类|{b['why']}")
        print(f"# 清单 {got['stats']['items']} 条"
              f"（{got['stats']['entries']} 个入参方向入口）；"
              f"盲区 {got['stats']['blind']} 个", file=sys.stderr)
        return 0

    res = analyze(root, ledger_path)
    return report(res, args.json)


if __name__ == "__main__":
    sys.exit(main())
