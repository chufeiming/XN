#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   plancheck.py
 *  模块:   tools（工程工具） / plancheck（结构校验）
 *  职责:   盒式头字段与形状、include 守卫、include 顺序、目录扇出与镜像（门禁 G4）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **结构债必须可测量**：目录过度平铺、盒式字段缺失、include 顺序退化，
 *      这些"看起来不严重"的问题在长期迭代中会累积成难以拆分的结构债；
 *      故扇出用硬阈 + 软阈两级：软阈只提示并登记台账，硬阈才失败。
 *
 *      **刻意不做行数检查**（01 篇 §7）：职责单一与文件大小无关，
 *      用行数判拆会逼出"为拆而拆"的坏结构，故本脚本只看盒式字段与扇出。
 *
 *      **L011 只拦畸形，不统一风格**：`╔═╗` 双线盒是自洽的另一种盒式，
 *      **不判红**。把风格偏好写成判据的结果是门禁被绕过——一旦有人批量
 *      "修格式"，真正的问题反而混在里面看不见了。
 *
 *      **L015 include 顺序只认层升序，字母序不予放行**（01 篇 §11 缺口 4 已清偿）：
 *      include 顺序是架构契约（"只向下"在源文件上的可见形式），
 *      clang-format 的 `SortIncludes: Never` 也是为此设的。
 *      **放行字母序等于把判据降格成"有顺序就行"**——而字母序与层序在
 *      三层以上几乎必然冲突，工具若同时放行两种，缺口就等于没清偿。
 *
 *      **L014 守卫名必须严格由完整路径派生**：守卫一旦允许"就近取名"
 *      （`GeomPrep/Prep.h` 用 `XN_PREP_H` 舍掉目录），截断式就升格为可继承的
 *      约定——日后新增同名头的人照此约定写出的仍是同一个守卫名，
 *      于是后者的 `#ifndef` 恒假、整份内容被静默吞掉，表现为缺声明的编译错，
 *      或更坏的"能编过但少了一族声明"。故守卫名由路径机械派生，
 *      并同时要求全局唯一，把这一整类碰撞陷阱在提交时拦下。
 *
 *      **层号表不在本文件**：L015 的层升序判据依赖层序，而层序的唯一真值源是
 *      `depscan.LAYERS`（含 00 篇 §3.0 的 IR 数据契约面伪层）。本文件
 *      `import depscan` 取用而非自抄一份——两份层表一旦分叉，include 顺序
 *      门禁就会用过期层号判红，而"判红原因与真实层号无关"是最难排查的故障。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/os/re/sys/tempfile）+ 本目录 depscan.py 的层号表
 *  导出:   CLI：plancheck.py --root <源码根> [--strict] [--selftest]
 *  不变量: 每个源文件必含 11 字段盒式头与"职责:"行（L007）；每个 .h 恰有一种
 *          守卫形态、守卫名由完整路径派生且跨头唯一、末尾 `#endif /* GUARD */`
 *          带名（L014）；引号 include 按**层升序**排列（L015）
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev5  **构建目录按**内容**排除，不按名字**（D-215）：原实现
 *                   只跳过名为 `build` 的目录 ⇒ 换个构建目录名（`build-rel/`、
 *                   `out/`、`cmake-build-debug/`…）时，CMake 生成的头文件（本仓
 *                   生成物落在构建树的 `gen/` 下）就会被当成源码参与**扇出统计**
 *                   ⇒ **假红**。实测：同一份源码，`build-rel/gen` 以「同类文件
 *                   64 个 > 硬阈 12」判红，树外构建的同一棵树 0 违规 ⇒ **判红与
 *                   源码结构无关，只与构建目录名有关**。修法：**含
 *                   `CMakeCache.txt` 即是构建目录**，一律跳过 ⇒ 任何目录名都覆盖，
 *                   且**不误伤**真叫 `gen` 的源码目录。判据本身未放宽（源码目录
 *                   的扇出照旧判）。
 *                   ⇒ 配套新增 2 组 selftest（**阳性**：带后缀的构建目录必须被
 *                   跳过；**阴性对照**：无 `CMakeCache.txt` 的同名目录仍参与统计）
 *                   —— 判别力用例放在 `check_dirs` **真正扫描的路径**下。
 *      2026-10-21  rev4  **L011 的判红语分两档**（D-202 ①）：盒式头**格式完好**却
 *                   **超出 400 行扫描窗口**时，旧措辞「未以 `*====...*/` 收尾」
 *                   **误导**（读起来像「文件坏了」，实则是「写得太长」）⇒ **连续四波**
 *                   （W173 / W175 / W176 / W177）都撞在这条措辞上 ⇒ ⇒ 现在**报出
 *                   实际收尾行号与超出多少**，并指明处置方向（**压缩盒式头，不删
 *                   事实**）；确实**无收尾**时补上「已扫 400 行仍无收尾 ⇒ **畸形**」。
 *                   ⇒ **判据本身未变**（该红还是红）⇒ 配套新增 1 组 selftest：超窗
 *                   ⇒ **判红**，且判红语必须含「超出扫描窗口」。
 *      2026-10-20  rev3  **三处判据缺口修复**（同一轮；本脚本的 selftest
 *                   **长期红着** ⇒ 门禁的判据本身从没被钉住）：
 *                   ① **盒式头的"扫描窗口"不是"行数上限"**：原实现只在起始行
 *                      之后的 **120 行**内找收尾 ⇒ 一个格式完全正确、只是写得
 *                      长的盒式头被判成"未收尾" ⇒ **假红**。假红的危害不是
 *                      "多判一次"，而是它**逼着写码的人删事实**——W66 组就因为
 *                      三个文件的盒式头已满 120 行而**无法登记自己的修订记录**
 *                      ⇒ 门禁反过来损害了它要保护的东西。且本脚本盒式头自己
 *                      写明"**刻意不做行数检查**"（01 篇 §7）⇒ 窗口放宽到
 *                      400 行；**完全没有收尾的盒式头仍判红**（判据未放宽）。
 *                   ② **横线行被误当成字段内容**：字段内容提取只跳过纯 `*` 行
 *                      ⇒ 盒式头里的分隔横线（` * ------…`）被当作字段的续行
 *                      内容 ⇒ 一个**空的**「职责:」字段看起来"有内容" ⇒ L007
 *                      判不出空字段。
 *                   ③ **「`==*` 畸形变体」判据一直是死代码**：横线行正则要求
 *                      `*` 后**紧接**横线，而本仓形态是 `* 后有空格` ⇒ 对真实
 *                      横线行**永不匹配** ⇒ 该判据从未生效过。修法：`\*` 后
 *                      允许空白、允许 `*` 参与横线段、用 `$` 锚住（正文行含
 *                      字母，不会被误判为横线行）。
 *                   补 2 组 selftest（超长但格式正确的盒式头**不得**判红 /
 *                   无收尾**仍须**判红）⇒ **selftest 12 组正反例首次全绿**；
 *                   全树 **0 结构违规**。
 *      2026-10-20  rev4  **盒式头判定要认 Python 的字符串前缀**（负责人修正）：
 *                   rev3 把本工具与 `tools/abi.py` 的模块 docstring 改成
 *                   **raw 字符串**（原文有 `\s` / `\n` / `\1` / `\*` 等**无效
 *                   转义序列** ⇒ Python 3.12+ 起告警、**未来版本直接
 *                   SyntaxError** ⇒ 门禁脚本连解析都过不去；且 `\n` 在非 raw
 *                   字符串里被吃成**真换行** ⇒ 工具自己文档里那条正则示例
 *                   **本来就是坏的**）⇒ 盒式头的三处判定（起始行 / 收尾行 /
 *                   是否 Python）若不认前缀 ⇒ **工具自己判红自己**
 *                   （本轮实测：两个 Python 工具各报 2 条 L011 ⇒ 已修）。
 *                   补 1 组 selftest（Python raw docstring 的盒式头**不得**判红）
 *                   ⇒ **13 组正反例全绿**；全树 **0 结构违规**。
 *      2026-10-13  rev1  初版（契约冻结期：G4 结构门禁落地）。落实
 *                   L007 盒式头 11 字段、L011 形状（`╔═╗` 不判红）、
 *                   L014 include 守卫、L015 include 顺序按层升序
 *                   （字母序不予放行）、L016 目录扇出软/硬阈、L017 镜像告警。
 *                   层号表引自 depscan，不自抄。
 *============================================================================*/
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import tempfile
from typing import Optional

try:
    # 同目录兄弟模块：层号表的唯一真值源在 depscan（见盒式头说明）。
    from depscan import IR_CONTRACT_HEADS, LAYERS, layer_of
except ImportError:                                  # pragma: no cover
    print("ERROR: plancheck.py 依赖同目录的 depscan.py（层号表真值源）。"
          "请确认 tools/ 下两个文件都在，且以 `python tools/plancheck.py` "
          "或 ctest 注册的方式运行（脚本目录须在 sys.path 上）。",
          file=sys.stderr)
    raise

# ── 目录扇出软/硬阈（00 篇 §4.1）──────────────────────────────────────────
# 公共头目录（include）：**公共头永远留父级**（移动即破坏 include 路径与 ABI），
# 故阈值放宽——头文件平铺是刻意设计，不视为结构债。
INC_SOFT, INC_HARD = 12, 20
# 实现目录（src）：拆分为聚合子目录成本低，故阈值更严。
DIR_SOFT, DIR_HARD = 8, 12
# 测试/工具目录：不享有 include 的豁免理由（无 ABI 约束），按实现层口径判定。
TEST_SOFT, TEST_HARD = 8, 12
# 距硬阈不足这么多名额时额外告警：悬崖要在**撞上之前**先出声。
FANOUT_HEADROOM = 2

TITLE_MARK = "XN — 工业级 CAM 加工引擎"        # 盒式头标识（01 篇 §3.1）
DUTY_MARK = "职责:"                             # 单一职责声明行

# ── 盒式头 11 字段（01 篇 §3.1：项目标题 → 文件 → 模块 → 职责 → 版权 →
#    说明 → 依赖 → 导出 → 不变量 → 线程 → 变更）────────────────────────────
# 键 = 规范字段名，值 = 同义写法（"版权"写成 "Copyright" 等须能归一）。
# **同义变体必须收进表里**而不是判红：规范要的是"字段齐全且被填写"，
# 不是"必须用这几个字"。但字段**内容为空**一律判红——空字段与缺字段同义。
BOX_FIELDS: dict[str, tuple[str, ...]] = {
    "文件": ("文件:", "File:"),
    "模块": ("模块:", "Module:"),
    "职责": ("职责:", "Duty:"),
    "版权": ("版权:", "Copyright:"),
    "说明": ("说明:", "Notes:", "Description:"),
    "依赖": ("依赖:", "Dependencies:"),
    "导出": ("导出:", "Exports:"),
    "不变量": ("不变量:", "Invariant:", "Invariants:"),
    "线程": ("线程:", "Thread:"),
    "变更": ("变更:", "Changes:", "History:"),
}
# 项目标题不是"字段"而是盒式头的标识行，故单列。
TITLE_ALIASES = (TITLE_MARK,)

RE_IFNDEF = re.compile(r"^\s*#\s*ifndef\s+([A-Za-z_]\w*)", re.M)
RE_PRAGMA_ONCE = re.compile(r"^\s*#\s*pragma\s+once")
RE_ENDIF_GUARD = re.compile(r"#\s*endif\s*/\*\s*([A-Za-z_]\w*)\s*\*/")
RE_LOCAL = re.compile(r'^\s*#\s*include\s*"([^"]+)"', re.M)
# 盒式头首行 `/*====...` 与底行 ` *====...*/`。
# **首行须容忍 Python 的 docstring 开引号**：`.py` 的盒式头写在模块 docstring 里，
# 首行是 `"""====...`。若只认 `/*`，则三个门禁脚本自己都会被判红——
# 门禁对自己的源码判红，等于逼人把盒式头写坏，故此处按"同一形状的两种载体"接受。
# 三连引号用**字符类**而不是把 `"""` 直接写进正则串：.NET 的 re 把 `"` 当作
# 定界符（`"..."` 是字面量组），`"""` 在其中是非法表达式；而 Python 的 re 虽能编译，
# 两种引擎对同一模式的解释不一致的门禁判据是不能接受的。字符类 `[<dq><sq>]{3}`
# 两边解释相同，且**不含任何转义**——本机无 Python，无法实测的模式一律不写进代码。
_QUOTES = '"' + chr(39)                     # " 与 '，写成字符类以避开转义与引擎差异
RE_BOX_BOT = re.compile(r"^\s*\*={6,}\*/(?:\s*[" + _QUOTES + r"]{3})?\s*$")

# ⚠️ **Python docstring 允许字符串前缀**（rev4，2026-10-20 负责人修正）：
# `r"""…"""` / `b"""…"""` / `rb"""…"""` 都是合法 docstring 写法。
# 本工具的 `tools/abi.py` 与 `tools/plancheck.py` 自 rev3 起把模块 docstring
# 改成了 **raw 字符串**（原文里有 `\s` / `\n` / `\1` 等**无效转义序列**，
# Python 3.12+ 起告警、**未来版本直接 SyntaxError** ⇒ 门禁脚本连解析都过不去；
# 且 `\n` 在非 raw 字符串里被吃成**真换行** ⇒ 工具自己文档里那条正则示例
# **本来就是坏的**）。
# ⇒ 盒式头的三处判定（起始行 / 收尾行 / 是否 Python）**都要认前缀**，
# 否则**自己判红自己**（本轮实测：两个 Python 工具各报 2 条 L011）。
_STR_PREFIX = r"[rRbBuUfF]{0,2}"                 # 字符串前缀（至多两个字母）
RE_PY_DOCSTRING = re.compile(r"^" + _STR_PREFIX + r"(?:[" + _QUOTES + r"]{3})")
RE_BOX_TOP = re.compile(r"^(?:" + _STR_PREFIX + r"(?:[" + _QUOTES + r"]{3})?|/\*)?={6,}\s*$")
# Python 盒式头：**模块级 docstring**，故起止定界符都是裸三引号行，且起始行不是
# 文件第 0 行（前面有 shebang 与 coding 声明）。
RE_BOX_BOT_PY = re.compile(r"^\s*" + _STR_PREFIX
                           + r"(?:[" + _QUOTES + r"]{3})\s*$")
# 盒式头**横线行**：星号后紧跟 4 个以上 `-`/`=` 的行（分隔线与首尾线）。
# ⚠️ **横线行必须容忍 `*` 与横线之间的空白、且组间可能夹 `*`**（rev3，2026-10-20
# 负责人修正）。本仓的横线行形态是 ` * --------…`（星号后**有空格**）⇒ 原式
# `^\s*(?:/\*)?\*(?:[-=]){4,}` 要求 `*` 后**紧接**横线 ⇒ **对真实横线行永不匹配**
# ⇒ 「`==*` 畸形变体」这条判据**一直是死代码**（本脚本自己的 selftest 夹具
# 长期红着 ⇒ 门禁的判据本身没被钉住）。
# 修法三处：① `\*` 后允许空白；② 允许 `*` 参与横线（畸形写法常把 `*` 混进
# 横线段，如 ` *==- *==- …`）；③ 用 `$` 锚住 ⇒ **正文行不会被误当成横线行**
# （正文行含字母）。
RE_BOX_RULELINE = re.compile(r"^\s*(?:/\*)?\*[ \t]*(?:[-=*][ \t]*)+$")
# `╔═╗` 双线盒：自洽的另一种盒式，**不判红**（L011 取舍：只拦畸形，不统一风格）。
RE_BOX_DOUBLE = re.compile(r"^\s*(?:/\*)?[╔╗╠╣╦╩╬═║╥╨╞╡]")

RULES = {
    "L007": "盒式头字段齐全性（11 字段）",
    "L011": "盒式头形状（`==*` 畸形判红；`╔═╗` 双线盒不判红）",
    "L014": "include 守卫（形态互斥 / 路径派生 / 跨头唯一 / #endif 带名）",
    "L015": "include 顺序按层升序（字母序不予放行）",
    "L016": "目录扇出软/硬阈",
    "L017": "include/src 镜像",
}


# ── L007 / L011 盒式头 ────────────────────────────────────────────────────
# ⚠️ **盒式头的"扫描窗口"不是"行数上限"**（rev3，2026-10-20 负责人修正）。
# 原实现只在盒式头起始行之后的 **120 行**内找收尾 ⇒ 一个**格式完全正确**、
# 只是写得很长的盒式头（"变更"段随每次修订增长，很容易超过 120 行）会被判成
# 「盒式头未以 `*====...*/` 收尾」⇒ **假红**。
# 假红的危害不是"多判一次"，而是它**逼着写码的人删事实**：W66 组就因为
# 三个文件的盒式头已满 120 行而**无法登记自己的修订记录**（"变更"段写不下
# ⇒ 只能压缩措辞，或把事实丢掉）⇒ **门禁反过来损害了它要保护的东西**。
# 且本脚本自己的盒式头已写明：**"刻意不做行数检查"**（01 篇 §7）——
# 职责单一与文件大小无关，用行数判拆会逼出"为拆而拆"的坏结构。
# ⇒ 规则的真实意图是 **L011 只拦畸形**（缺收尾 / `==*` 畸形变体），
#   不是限制盒式头能写多长 ⇒ 扫描窗口放宽到 400 行；
#   **完全没有收尾的盒式头仍然判红**（判据本身未放宽）。
BOX_SCAN_LINES = 400


def check_box(rel: str, src: str) -> list[str]:
    """校验盒式头字段齐全性与形状，返回问题列表（已带规则号前缀）。"""
    out: list[str] = []
    lines = src.split("\n")
    if not any(m in src[:4000] for m in TITLE_ALIASES):
        out.append(f"[L007] {rel}: 文件开头未找到盒式头标识"
                   f"（须含标题行 `{TITLE_MARK}`）")
        return out                          # 无盒式头则字段无从校验

    # 盒式头区间：从**首条起界定行**（不假设它在第 0 行）到对应的收尾行（含）。
    # ⚠️ Python 文件的盒式头是**模块级 docstring**，前面隔着 shebang 与 coding 声明；
    #   收尾也是裸 `"""` 行而非 `*====*/`。若沿用"从第 0 行扫起 + 只认 C 风格收尾"，
    #   四个门禁脚本会**全部**被判红——一条把规则制定者自己判红的规则没人会信。
    #   （rev2，2026-10-13 负责人修正）
    top = next((i for i, ln in enumerate(lines[:BOX_SCAN_LINES])
                if RE_BOX_TOP.match(ln.rstrip())), None)
    if top is None:
        out.append(f"[L011] {rel}: 未找到盒式头起始行（`/*====...` 或 `\"\"\"====...`）")
        box = lines[:BOX_SCAN_LINES]
    else:
        is_py = bool(RE_PY_DOCSTRING.match(lines[top].lstrip()))
        bot_re = RE_BOX_BOT_PY if is_py else RE_BOX_BOT
        end = next((i for i in range(top, min(top + BOX_SCAN_LINES, len(lines)))
                    if bot_re.match(lines[i].rstrip())), None)
        if end is None:
            # ★ **区分「太长」与「畸形」**（D-202 ①）：盒式头**格式完好**却
            #   **超出扫描窗口**时，旧措辞「未以 `*====...*/` 收尾」**误导**
            #   （读起来像「文件坏了」，实则是「写得太长」）⇒ 而**连续四波**
            #   （W173 / W175 / W176 / W177）都撞在这条措辞上 ⇒ ⇒ 现在
            #   **报出实际收尾行号与超出多少**，并指明处置方向
            #   （**压缩盒式头，不删事实**）⇒ 判据**本身未变**（该红还是红）。
            far = next((i for i in range(top + BOX_SCAN_LINES, len(lines))
                        if bot_re.match(lines[i].rstrip())), None)
            if far is not None:
                out.append(
                    f"[L011] {rel}: 盒式头**超出扫描窗口**（{BOX_SCAN_LINES} 行）"
                    f"——收尾在第 {far + 1} 行（超出 {far + 1 - (top + BOX_SCAN_LINES)} 行）"
                    f"⇒ 请**压缩盒式头**（把别处已有正本的重复叙述挪走），**不删事实**")
            else:
                out.append(f"[L011] {rel}: 盒式头未以"
                           f"{'裸三引号（Python docstring）' if is_py else '`*====...*/`'}"
                           f" 收尾（已扫 {BOX_SCAN_LINES} 行仍无收尾 ⇒ **畸形**）")
            box = lines[top:top + BOX_SCAN_LINES]
        else:
            box = lines[top:end + 1]

    # ── L011 形状 ────────────────────────────────────────────────────────
    # 双线盒（`╔═╗`）是自洽的另一种盒式，**不判红**——只拦畸形，不统一风格。
    if not RE_BOX_DOUBLE.match(box[0].rstrip()):
        if not RE_BOX_TOP.match(box[0].rstrip()):
            out.append(f"[L011] {rel}: 首行不是盒式头起始形态："
                       f"{box[0].rstrip()[:60]}")
        # `==*` 畸形变体：等号与短横线混成同一条横线（XK 实测的破坏字段列对齐的
        # 写法）。判据只施加于**横线行**——盒体内容里出现 `-` 或 `=` 是正常的。
        for ln in box:
            s = ln.rstrip()
            if RE_BOX_RULELINE.match(s) and "-" in s and "=" in s:
                out.append(f"[L011] {rel}: 盒式头出现 `==*` 畸形变体"
                           f"（等号与短横线混成一条，破坏字段列对齐）：{s[:60]}")
                break

    # ── L007 字段齐全性 ──────────────────────────────────────────────────
    # **多行字段的"内容"在标记行的续行上**：本仓范式里 `说明:` 与 `变更:`
    # 的标记行本身就是空的（19 个公共头无一例外），正文在紧随其后的缩进行上。
    # 若按"标记行右侧须有文字"判，这两条会**在每一个合规文件上恒判红**——
    # 假红一旦成为常态就会被忽略，于是这条规则等于不存在。
    # 故：字段内容 = 标记行右侧 ∪ 其后到下一个字段标记（或盒末）之间的续行。
    marks = [(i, ln) for i, ln in enumerate(box)]
    for field, aliases in BOX_FIELDS.items():
        idx = None
        for i, ln in enumerate(box):
            s = ln.strip()
            if s.startswith("*") and any(al in s for al in aliases):
                idx = i
                break
        if idx is None:
            out.append(f"[L007] {rel}: 盒式头缺字段「{field}」"
                       f"（字段名或同义写法之一须出现：{' / '.join(aliases)}）")
            continue
        content = box[idx].split(":", 1)[-1].strip()
        for ln in box[idx + 1:]:
            s = ln.strip()
            # ⚠️ **横线行 / 收尾行不是字段内容**（rev3，2026-10-20 负责人修正）。
            # 原实现只跳过纯 `*` 行 ⇒ 盒式头里的分隔横线（` * ------…`）被当成
            # 字段的**续行内容** ⇒ 一个**空的**「职责:」字段（后面紧跟横线行）
            # 看起来"有内容" ⇒ L007 判不出空字段。
            # 该缺陷长期潜伏：本脚本自己的 selftest 夹具（空「职责:」）**一直红着**
            # ⇒ 门禁的判据本身没被钉住。
            if s and all(ch in "*-=/ \t" for ch in s):
                continue                     # 横线行 / 收尾行 / 纯填充
            if s.startswith("*") and any(
                    al in s for al in
                    [a for _f, als in BOX_FIELDS.items() for a in als]):
                break                     # 撞上下一个字段标记
            if s not in ("*", ""):
                content = s
                break
        if not content:
            out.append(f"[L007] {rel}: 盒式头字段「{field}」为空——"
                       "空字段与缺字段同义（规范要的是被填写）")
    head = "\n".join(box)
    if DUTY_MARK not in head and "Duty:" not in head:
        out.append(f"[L007] {rel}: 缺单一职责声明行「{DUTY_MARK}」")
    return out


# ── L014 include 守卫 ─────────────────────────────────────────────────────
def guard_for(rel: str) -> str:
    """守卫名 = `XN_` + 头相对 include/XN 的完整路径，分隔符换 `_`、大写、缀 `_H`。

    例：`Core/Handle.h` → `XN_CORE_HANDLE_H`；`GeomPrep/Prep.h` →
    `XN_GEOMPREP_PREP_H`。**完整路径**是硬要求：只取文件名会在两个层目录
    各有一个同名头时撞车（`Motion/Toolpath.h` 与 `Post/Toolpath.h`），
    而撞车的后果是后一份头被静默吞掉。
    """
    stem = rel[:-2] if rel.endswith(".h") else rel
    return "XN_" + "_".join(stem.split("/")).upper() + "_H"


def check_guards(root: str) -> tuple[list[str], list[str]]:
    """L014：每个 .h 恰有一种守卫形态，守卫名由路径派生、跨头唯一、末尾带名。"""
    inc = os.path.join(root, "include", "XN")
    errors: list[str] = []
    warns: list[str] = []
    seen: dict[str, str] = {}
    for dirpath, dirs, files in os.walk(inc):
        dirs.sort()
        for name in sorted(files):
            if not name.endswith(".h"):
                continue
            full = os.path.join(dirpath, name)
            rel = os.path.relpath(full, inc).replace(os.sep, "/")
            with open(full, "r", encoding="utf-8", errors="replace") as f:
                src = f.read()
            has_pragma = bool(RE_PRAGMA_ONCE.search(src))
            ifndef = RE_IFNDEF.findall(src)
            if has_pragma and ifndef:
                errors.append(f"[L014] {rel}: `#pragma once` 与 `#ifndef` 守卫并存"
                              "（形态互斥）")
            elif not has_pragma and not ifndef:
                errors.append(f"[L014] {rel}: 既无 `#pragma once` 也无 `#ifndef` 守卫")
            exp = guard_for(rel)
            if ifndef:
                got = ifndef[0]
                if got != exp:
                    errors.append(f"[L014] {rel}: 守卫名 `{got}` 与路径派生名 "
                                  f"`{exp}` 不符")
                if got in seen and seen[got] != rel:
                    errors.append(f"[L014] {rel}: 守卫名 `{got}` 与 "
                                  f"{seen[got]} 重复（跨头唯一）")
                seen.setdefault(got, rel)
            tail = RE_ENDIF_GUARD.findall(src)
            if not tail or tail[-1] != exp:
                errors.append(f"[L014] {rel}: 文件末尾缺少 `#endif /* {exp} */`"
                              f"（带名收尾；实得 {tail[-1] if tail else '无'}）")
            # 盒式头字段与形状（消息已自带 [L00x] 前缀，直接并入）
            errors += check_box(rel, src)
    return errors, warns


# ── L015 include 顺序（层升序）─────────────────────────────────────────────
def check_include_order(root: str) -> list[str]:
    """引号 include 必须按**层升序**排列。

    **字母序不予放行**（01 篇 §11 缺口 4）：两种顺序并存等于判据不存在。
    层序取自 depscan 的层号表；`Motion/Toolpath.h` 走 IR 数据契约伪层，
    故它排在 L4 与 L5 之间——这正是"该头由谁产出"的真实拓扑。
    """
    inc = os.path.join(root, "include", "XN")
    errors: list[str] = []
    for dirpath, dirs, files in os.walk(inc):
        dirs.sort()
        for name in sorted(files):
            if not name.endswith((".h", ".cpp")):
                continue
            full = os.path.join(dirpath, name)
            rel = os.path.relpath(full, root).replace(os.sep, "/")
            mod = rel.split("/")[2] if rel.startswith("include/XN/") else ""
            layer_rel = rel[len("include/XN/"):] if rel.startswith("include/XN/") else rel
            with open(full, "r", encoding="utf-8", errors="replace") as f:
                src = f.read()
            last: Optional[float] = None
            last_path = ""
            for m in RE_LOCAL.finditer(src):
                p = m.group(1)
                if not p.startswith("XN/"):
                    continue                 # 白名单由 depscan D001 负责
                rest = p[len("XN/"):]
                dm = rest.split("/")[0] if "/" in rest else ""
                lay = layer_of(dm, rest)
                if lay is None:
                    continue
                if last is not None and lay < last:
                    errors.append(f"[L015] {rel}: include 顺序非层升序——"
                                  f"`{last_path}`（L{last:g}）之后出现 `{p}`"
                                  f"（L{lay:g}）。字母序不予放行"
                                  "（01 篇 §11 缺口 4）")
                    break
                last, last_path = lay, p
    return errors


# ── L016 目录扇出 ─────────────────────────────────────────────────────────
def source_files(files: list[str]) -> list[str]:
    """目录内计入扇出的同类文件（三类后缀，与历史口径一致）。"""
    return [f for f in files if f.endswith((".h", ".cpp", ".py"))]


#: **名字**上就该跳过的目录（与历史口径一致）。
SKIP_DIR_NAMES = (".git", "__pycache__", "docs", "build")


def is_cmake_binary_dir(path: str) -> bool:
    """判定该目录是不是 **CMake 二进制目录**（含 `CMakeCache.txt` 即是）。

    **为什么按内容判定而不按目录名**（rev5，2026-10-22，D-215）：构建目录的名字
    随工具链而变（`build/`、`build-rel/`、`out/`、`cmake-build-debug/`…），
    按名字排除只能覆盖一种 ⇒ 其余名字下，CMake 生成的成百上千个头文件
    （本仓生成物落在构建树的 `gen/` 下）会被当成源码参与**扇出统计** ⇒ **假红**。

    实测（2026-10-22）：同一份源码，树内构建目录叫 `build-rel/` 时，
    `build-rel/gen` 以「同类文件 64 个 > 硬阈 12」判红；而同一份源码在
    树外构建的同一棵树里是 0 违规 ⇒ **判红与源码结构无关**，只与构建目录名有关。

    按内容判定 ⇒ 任何构建目录名都覆盖，且**不会误伤**真叫 `gen` 的源码目录
    （本仓的 `gen` 一律在构建树内，必然伴随 `CMakeCache.txt`）。
    """
    return os.path.isfile(os.path.join(path, "CMakeCache.txt"))


def prune_dirs(dirs: list[str], dirpath: str) -> list[str]:
    """筛掉不参与扫描的子目录（CMake 二进制目录 + 名字级排除项）。"""
    keep = []
    for d in dirs:
        if d in SKIP_DIR_NAMES:
            continue
        if is_cmake_binary_dir(os.path.join(dirpath, d)):
            continue
        keep.append(d)
    return sorted(keep)


def fanout_thresholds(rel: str) -> tuple[int, int]:
    """按目录选（软阈, 硬阈）。"""
    if rel.startswith("include/XN"):
        return INC_SOFT, INC_HARD
    if rel.startswith("tests") or rel.startswith("tools"):
        return TEST_SOFT, TEST_HARD
    return DIR_SOFT, DIR_HARD


def check_dirs(root: str) -> tuple[list[str], list[str]]:
    """目录扇出：软阈提示、硬阈失败；距硬阈不足 N 个名额额外告警。"""
    errors: list[str] = []
    warns: list[str] = []
    for dirpath, dirs, files in os.walk(root):
        dirs[:] = prune_dirs(dirs, dirpath)
        rel = os.path.relpath(dirpath, root).replace(os.sep, "/")
        if rel == ".":
            continue
        cnt = len(source_files(files))
        soft, hard = fanout_thresholds(rel)
        if cnt > hard:
            errors.append(f"[L016] {rel}: 同类文件 {cnt} 个 > 硬阈 {hard}，"
                          "须建聚合子目录（00 篇 §4.1）")
        elif cnt > soft:
            warns.append(f"[L016] {rel}: 同类文件 {cnt} 个 > 软阈 {soft}，"
                         "登记台账（不强制拆分）")
        elif cnt >= hard - FANOUT_HEADROOM:
            warns.append(f"[L016] {rel}: 同类文件 {cnt} 个，距硬阈 {hard} 只剩 "
                         f"{hard - cnt} 个名额")
    return errors, warns


# ── L017 include/src 镜像 ──────────────────────────────────────────────────
def check_mirror(root: str) -> list[str]:
    """include/XN 的层目录须在 src/ 下有镜像目录（骨架期只告警）。

    只告警不失败：契约先行阶段存在"头已冻结、实现未开工"的合法状态，
    这正是本仓当前所处的阶段——把它判红会让门禁从第一天就被绕过。
    """
    inc = os.path.join(root, "include", "XN")
    src = os.path.join(root, "src")
    warns: list[str] = []
    if not os.path.isdir(inc):
        return warns
    have = set(d for d in os.listdir(src) if os.path.isdir(os.path.join(src, d))) \
        if os.path.isdir(src) else set()
    for mod in sorted(d for d in os.listdir(inc)
                      if os.path.isdir(os.path.join(inc, d))):
        if mod not in have:
            warns.append(f"[L017] include/XN/{mod} 在 src/ 下无镜像目录"
                         "（实现开工后须补齐）")
    return warns


def collect_sources(root: str) -> list[str]:
    """盒式头覆盖面（17 篇 §7 的 XK 做法）：.h/.cpp 全部 + tools/*.py。

    **只检 .h 会导致 .cpp 的盒式字段大面积缺失而门禁全绿**，
    故覆盖面与规范一致地扩到全部源文件。

    ★ **G-02a（W601）扩面**：`bench/` ＋ `demo/` 纳入**盒式头覆盖面**
      ⇒ ⇒ 它们的盒式头**字段（L007）**与**形状（L011，收尾行 ≤ 400）**开始受检。
      ⇒ ⇒ 本波**零判据改动、零豁免** ⇒ ⇒ 存量唯一一条红（L011）由**先行的盒式头
      压缩**消解（同批落地）⇒ ⇒ **没有「靠豁免求绿」的余地**。
    """
    out: list[str] = []
    for sub in ("include", "src", "tests", "bench", "demo"):
        base = os.path.join(root, sub)
        for dirpath, dirs, files in os.walk(base):
            dirs[:] = prune_dirs(dirs, dirpath)
            for name in sorted(files):
                if name.endswith((".h", ".cpp")):
                    out.append(os.path.join(dirpath, name))
    tools = os.path.join(root, "tools")
    if os.path.isdir(tools):
        for name in sorted(os.listdir(tools)):
            if name.endswith(".py"):
                out.append(os.path.join(tools, name))
    return out


def selftest() -> int:
    """用合成用例钉住盒式头字段、守卫与 include 顺序判据。

    **为何必须内建**：判据被改坏时门禁不会自己喊疼——收紧是漏检、放宽是假红，
    两种失效都表现为"门禁绿"。
    """
    def box(fields: list[str], tail: str = "") -> str:
        head = "/*" + "=" * 78 + "\n"
        head += " *  " + TITLE_MARK + "\n"
        head += " *" + "-" * 77 + "\n"
        for f in fields:
            head += " *  " + f + "\n"
        head += " *" + "-" * 77 + "\n"
        head += " *" + "=" * 77 + "*/\n"
        return head + tail

    full = ["文件:   T.h", "模块:   tools / t", "职责:   测试", "版权:   Copyright (c)",
            "说明:   为什么", "依赖:   无", "导出:   无", "不变量:   无",
            "线程:   immutable", "变更:   2026-10-13 rev1"]
    cases: list[tuple[str, str, bool]] = [
        # (用例名, 文件内容, 期望零问题)
        ("11 字段齐全 + 正常形状", box(full) + "\nint x;\n", True),
        ("缺「不变量」字段", box([f for f in full if not f.startswith("不变量")]),
         False),
        ("缺「导出」字段", box([f for f in full if not f.startswith("导出")]), False),
        ("「职责:」为空字段（标记行与续行皆无内容）",
         box([f for f in full if not f.startswith("职责")] + ["职责:"]), False),
        ("同义字段名（File:/Duty:/Copyright:）应被归一接受",
         box(["File:   T.h", "Module:   tools", "Duty:   测试",
              "Copyright: (c)", "Notes:   为什么", "Dependencies:   无",
              "Exports:   无", "Invariant:   无", "Thread:   immutable",
              "Changes:   2026"]), True),
        ("`==*` 畸形变体须判红",
         box(full).replace(" *" + "-" * 77 + "\n", " *==-" * 15 + "\n"), False),
        ("缺盒式头标识", "int x;\n", False),
    ]
    # rev4：**Python raw docstring**（`r"""…"""`）的盒式头**不得**判红。
    # （rev3 把本工具自己的模块 docstring 改成 raw 字符串以消除无效转义序列 ⇒
    #   若盒式头判定不认字符串前缀，本工具会**自己判红自己**。）
    py_fields = ["文件:   t.py", "模块:   tools / t", "职责:   测试",
                 "版权:   Copyright (c)", "说明:   为什么", "依赖:   无",
                 "导出:   无", "不变量:   无", "线程:   immutable",
                 "变更:   2026-10-20 rev1"]
    py_raw = ('#!/usr/bin/env python3\n'
              'r"""' + "=" * 78 + '\n'
              ' *  ' + TITLE_MARK + '\n'
              ' *' + "-" * 77 + '\n')
    for _f in py_fields:
        py_raw += " *  " + _f + "\n"
    py_raw += (' *' + "-" * 77 + '\n'
               '"""\n')
    cases.append(("Python raw docstring 的盒式头不得判红", py_raw, True))
    # rev3：**长盒式头不得判红**（扫描窗口不是行数上限），但**无收尾仍须判红**。
    long_full = full[:]
    long_box = box(long_full)
    # 造一个 150 行、格式完全正确的盒式头：在「变更:」续行里塞足行数。
    pad = "".join(f" *      追加修订条目 {i:03d}：事实一条未删，只是行数变长。\n"
                  for i in range(150))
    long_box = long_box.replace(" *  变更:   2026-10-13 rev1",
                                " *  变更:\n" + pad + " *                    2026-10-13 rev1")
    cases.append(("超长但格式正确的盒式头不得判红（扫描窗口 ≠ 行数上限）",
                  long_box + "\nint x;\n", True))
    cases.append(("盒式头完全没有收尾仍须判红",
                  long_box.replace(" *" + "=" * 77 + "*/\n", "") + "\nint x;\n", False))
    bad = 0
    for name, content, want_clean in cases:
        probs = check_box("T.h", content)
        clean = not probs
        if clean != want_clean:
            print(f"selftest FAILED {name}：期望"
                  f"{'零问题' if want_clean else '至少一个问题'}，实得 {probs}")
            bad += 1
    # 守卫名派生（路径派生是硬要求）
    guard_cases = [("Core/Handle.h", "XN_CORE_HANDLE_H"),
                   ("GeomPrep/Prep.h", "XN_GEOMPREP_PREP_H"),
                   ("Motion/Toolpath.h", "XN_MOTION_TOOLPATH_H")]
    for rel, want in guard_cases:
        got = guard_for(rel)
        if got != want:
            print(f"selftest FAILED 守卫名派生 {rel}：期望 {want}，实得 {got}")
            bad += 1
    # rev5（D-202 ①）：**超出扫描窗口但格式完好**的盒式头 ⇒ 判红**且判红语要说清**
    #   「是太长、不是畸形」并报出**实际收尾行号**。旧措辞「未以 `*====...*/` 收尾」
    #   读起来像「文件坏了」⇒ **连续四波**（W173/W175/W176/W177）都撞在这条措辞上
    #   ⇒ ⇒ 措辞本身就是一种缺陷（判据没错，**报错语**误导）。
    over = box(full).replace(" *" + "=" * 77 + "*/\n", "")
    over += "".join(f" *      追加修订条目 {i:03d}：事实一条未删，只是行数变长。\n"
                    for i in range(BOX_SCAN_LINES + 20))
    over += " *" + "=" * 77 + "*/\n"
    probs_over = check_box("T.h", over)
    if not probs_over:
        print("selftest FAILED 超出扫描窗口的盒式头：应判红")
        bad += 1
    elif not any("超出扫描窗口" in p for p in probs_over):
        print("selftest FAILED 超出扫描窗口的盒式头：判红语应说明「超出扫描窗口」，"
              f"实得 {probs_over}")
        bad += 1
    # rev5（D-215）：**CMake 二进制目录不得参与扇出统计**（按**内容**判定，不按名字）。
    #   判别力用例必须放在被测工具**真正扫描的路径**下（`check_dirs`），否则是假绿。
    #   ① 阳性：构建目录名带后缀（`build-rel/`，**不是** `build/`）且含大量生成头
    #      ⇒ 必须被跳过（构建目录名随工具链而变，按名字排除覆盖不到）。
    #   ② 阴性对照：同名但**不含** `CMakeCache.txt` 的目录**仍要参与**统计
    #      （不得过度排除 ⇒ 不得把真源码目录误伤）。
    with tempfile.TemporaryDirectory() as td:
        bin_dir = os.path.join(td, "build-rel")
        gen_dir = os.path.join(bin_dir, "gen")
        os.makedirs(gen_dir)
        with open(os.path.join(bin_dir, "CMakeCache.txt"), "w", encoding="utf-8") as f:
            f.write("# fake cmake cache\n")
        for i in range(DIR_HARD + 30):
            with open(os.path.join(gen_dir, f"g{i}.h"), "w", encoding="utf-8") as f:
                f.write("/* generated */\n")
        errs_bin, _ = check_dirs(td)
        if any("build-rel" in e for e in errs_bin):
            print("selftest FAILED CMake 二进制目录参与了扇出统计："
                  "build-rel（含 CMakeCache.txt）应被跳过")
            bad += 1
    with tempfile.TemporaryDirectory() as td:
        gen_dir = os.path.join(td, "gen")
        os.makedirs(gen_dir)
        for i in range(DIR_HARD + 30):
            with open(os.path.join(gen_dir, f"g{i}.h"), "w", encoding="utf-8") as f:
                f.write("/* real source */\n")
        errs_real, _ = check_dirs(td)
        if not any("gen" in e for e in errs_real):
            print("selftest FAILED 非构建目录被误排除："
                  "gen（无 CMakeCache.txt）应参与扇出统计")
            bad += 1

    if bad:
        print(f"selftest FAILED: {bad} 项失败")
        return 1
    print(f"selftest OK: 盒式头 字段齐全性/空字段/同义归一/`==*` 畸形/"
          f"超窗措辞/守卫名路径派生/构建目录排除 共 {len(cases) + len(guard_cases) + 3} 条判据全部命中预期")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(
        description="校验 XN 工程结构（门禁 G4）")
    ap.add_argument("--root", default=".", help="源码根")
    ap.add_argument("--strict", action="store_true", help="告警也视为失败")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑盒式头/守卫判据自测（合成正反例），不扫描代码树")
    args = ap.parse_args()
    if args.selftest:
        return selftest()

    errors: list[str] = []
    warns: list[str] = []
    if not os.path.isdir(os.path.join(args.root, "include", "XN")):
        print(f"ERROR: {os.path.join(args.root, 'include', 'XN')} 不存在",
              file=sys.stderr)
        return 2

    guards_err, guards_warn = check_guards(args.root)
    errors += guards_err
    warns += guards_warn
    errors += check_include_order(args.root)
    dir_err, dir_warn = check_dirs(args.root)
    errors += dir_err
    warns += dir_warn
    warns += check_mirror(args.root)

    # 盒式头覆盖面：include/ + src/ + tests/ 的 .h/.cpp 与 tools/*.py
    # （include/XN 的盒式头已由 check_guards 一并校验，此处不重复报同一问题）
    n_src = 0
    for full in collect_sources(args.root):
        rel = os.path.relpath(full, args.root).replace(os.sep, "/")
        n_src += 1
        if rel.startswith("include/XN/"):
            continue
        with open(full, "r", encoding="utf-8", errors="replace") as f:
            src = f.read()
        errors += check_box(rel, src)

    print(f"XN 结构检查（门禁 G4）：{n_src} 个源文件；"
          f"层号表来自 depscan.LAYERS（{len(LAYERS)} 层，"
          f"IR 数据契约面 L4.5）")
    if errors:
        by: dict[str, list[str]] = {}
        for e in errors:
            by.setdefault(e[1:5], []).append(e)
        for rule in sorted(by):
            print(f"\n[{rule}] {RULES.get(rule, '')} —— {len(by[rule])} 项")
            for e in by[rule]:
                print(f"  {e}")
    else:
        print("L007 盒式头字段 / L011 形状 / L014 include 守卫 / "
              "L015 include 层升序：全部通过")
    for w in warns:
        print(f"  WARN: {w}")
    print(f"\n合计 {len(errors)} 项结构违规 / {len(warns)} 条告警")
    return 1 if (errors or (warns and args.strict)) else 0


if __name__ == "__main__":
    sys.exit(main())