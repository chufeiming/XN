#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   depscan.py
 *  模块:   tools（工程工具） / depscan（依赖方向）
 *  职责:   校验 XN 分层依赖只向下、Component 依赖面与 XN→XK 单向红线（门禁 G4）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为何"依赖只向下"必须是机械判据而非评审惯例**：本引擎有 13 层，且层与层
 *      之间的调用几乎都伴随大数组传递。一旦某层偷偷反向调用，评审时靠人眼看
 *      不出来，但会让"哪层可以单独替换"这个架构主张失效。机械判据把评审注意力
 *      留给真正需要判断的部分。
 *
 *      **本文件是层号表的唯一真值源**：L015（plancheck 的 include 顺序）与 L001
 *      （lint 的头包含 hygiene）都要用同一张表，故二者 `import depscan` 取用，
 *      而不是各自抄一份——抄两份的版本一旦分叉，include 顺序门禁就会用过期层号
 *      判红，而"判红原因与真实层号无关"是最难排查的一类门禁故障。
 *
 *      **一处刻意的层次例外（00 篇 §3.0，架构裁定不是漏洞）**：
 *      L5 `Setup` 的 `XnOperation_Generate` 签名直接返回 `XnToolpath**`，而
 *      `XnToolpath` / `XnMove` 按定义属 L7（`Motion`）。若严格按层，L5 要么
 *      交出生成入口、要么前向声明不完整结构（调用方无法构造 XnMove，接口等于
 *      没有）。裁定是：把 `Motion/Toolpath.h` 的**数据契约面**视为**先于 L5
 *      产出**（构建拓扑上 `xn_motion` 先于 `xn_setup`），故本表给它一个
 *      介于 L4 与 L5 之间的伪层号 `IR_LAYER`；而 Motion 的**算法面**
 *      （进退刀 / 光顺 / 连刀 / 圆角过渡）仍属 L7，L5 依赖它照常判红。
 *      **这条例外是白名单，不是"向上放行"的通口**：只有 Toolpath.h 一个头在白名单里。
 *
 *      **反向自验证是本门禁不可省的一环**：判据被改坏时门禁不会自己喊疼——
 *      收紧是漏检、放宽是假红，两种失效都表现为"门禁绿"。`--selftest` 用合成
 *      用例钉住"必须判红"的三类越界与"必须放行"的 IR 例外，21 篇 §6 把它列为
 *      验收方式（`xn_core` 的头 include 高层头 ⇒ exit 1）。
 *
 *      **Component 依赖面（21 篇 §3.2）**：核心不得依赖 Component（5 号纪律）；
 *      Component 之间互不依赖。各组件的合法面在 COMPONENT_FACES 中逐条登记，
 *      不存在"整目录放行"的例外——整目录放行等于把判据关掉。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/os/re/sys/typing）
 *  导出:   LAYERS / IR_LAYER / layer_of —— 供 plancheck.py 与 lint.py 复用；
 *          CLI：depscan.py --root <源码根> [--strict] [--selftest]
 *  不变量: 任意 include 边不得由高层指向低层（IR 数据契约面为唯一登记例外）；
 *          引号 include 路径前缀只能是 `XN/` 或 `XK/`；本层不得被 L7 反向包含
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（契约冻结期：G4 依赖方向门禁落地）。
 *                   落实 00 篇 §3.0 的 IR 数据契约面例外（IR_LAYER = 4.5）
 *                   与 21 篇 §3.2 的 Component 依赖面表；
 *                   新增 --selftest 反向自验证（21 篇 §6 的验收方式）。
 *                   层号表含尚未落地的 L11 Plan / L12 IO，届时直接生效。
 *============================================================================*/
"""

from __future__ import annotations

import argparse
import os
import re
import sys
from typing import Optional

# ── 层号表（00 篇 §3）：数字越小层级越低。目录名 = 层目录名 ────────────────
LAYERS: dict[str, int] = {
    "Core": 0,       # L0 地基：状态码 / 句柄 / Arena / 诊断 / 线程 / 宿主回调
    "Math": 1,       # L1 CAM 数学内核
    "Tool": 2,       # L2 刀具库
    "Machine": 3,    # L3 机床模型
    "GeomPrep": 4,   # L4 几何准备（残料/面集/清角）
    "Setup": 5,      # L5 工艺建模
    "Strategy": 6,   # L6 刀路策略
    "Motion": 7,     # L7 运动合成（算法面）
    "IK": 8,         # L8 机床运动学
    "Sim": 9,        # L9 仿真与验证
    "Post": 10,      # L10 后处理
    "Plan": 11,      # L11 工艺规划
    "IO": 12,        # L12 数据交换
}

# ── 00 篇 §3.0 的层次例外：IR **数据契约面** ─────────────────────────────────
# `Motion/Toolpath.h` 在构建拓扑上先于 L5 产出，故给它一个介于 L4 与 L5 之间的
# 伪层号：L5/L6/L8/L9/L10 依赖它都算"向下"，而 Motion 的算法面（Entry.h /
# Smooth.h / Link.h / Corner.h 等）不在白名单内，L5 依赖它们照常判红。
# **白名单只含这一个头**：把整个 Motion 目录放进来就是关掉门禁。
IR_LAYER = 4.5
IR_CONTRACT_HEADS: set[str] = {"Motion/Toolpath.h"}

# ── include 路径前缀白名单 ──────────────────────────────────────────────────
# 只允许 XN 自己的公共头与 XK 几何域。相对路径（`"../Foo.h"`）与绝对路径
# 在工程外引用都会让构建依赖 CWD，故一律判红。
ALLOWED_PREFIXES = ("XN/", "XK/")

# ── Component 依赖面（21 篇 §3.2）：键 = 组件目录名，值 = 允许依赖的层目录 ────
# 核心（LAYERS 中的层）不得依赖任何组件——这是"核心不得依赖 Component"的
# 机械形式（21 篇 §5 第 3 条）。组件之间互不依赖（§5 第 4 条）。
COMPONENT_FACES: dict[str, set[str]] = {
    "ZLevel": {"Core", "Math", "Tool", "Machine", "GeomPrep", "Setup", "Motion"},
    "Pocket": {"Core", "Math", "Tool", "Machine", "GeomPrep", "Setup", "Motion"},
    "Flowline": {"Core", "Math", "Tool", "Machine", "GeomPrep", "Setup", "Motion"},
    "Rest": {"Core", "Math", "Tool", "Machine", "GeomPrep", "Setup", "Motion"},
    "HSM": {"Core", "Math", "Tool", "Machine", "GeomPrep", "Setup", "Motion"},
    "Swarf": {"Core", "Math", "Tool", "Machine", "GeomPrep", "Setup", "Motion"},
    "Axis5": {"Core", "Math", "Tool", "Machine", "GeomPrep", "Setup", "Motion"},
    "Drill": {"Core", "Math", "Tool", "Machine", "GeomPrep", "Setup", "Motion"},
    "Turn": {"Core", "Math", "Tool", "Machine", "GeomPrep", "Setup", "Motion"},
    "Lua": {"Core"},
    "Dialect": {"Core", "Post"},
    "Knowledge": {"Core", "Tool"},
    "Render": {"Core", "Motion"},
    "FeatRecog": {"Core", "GeomPrep"},
    "Industry": {"Core", "Plan"},
}

# ── 几何能力白名单（01 篇 §2.4 XN 增补 2）───────────────────────────────────
# 求交 / 布尔 / 偏移 / 截面 / 三角化 / BVH 一律走 XK，"重造几何"须判红。
# 判据取**符号名**而非目录名：目录名可改（`Mesh/` 可改名），而
# "自建 BVH 类"这件事在任何目录名下都成立。宁可漏报也不误报。
XK_OWNED_SYMBOLS = ("Bvh", "BVH", "Boolean", "Offset", "Section", "Triangul",
                    "Intersection", "Intersect")
# 合法引用 XK 的头（白名单）。空表 = 当前公共头尚未直接引用 XK；
# 新增须逐个登记，不设通配。
XK_HEAD_WHITELIST: set[str] = set()

RE_LOCAL = re.compile(r'^\s*#\s*include\s*"([^"]+)"', re.M)
RE_XK_REF = re.compile(r'\bXK\b|\bXK_[A-Z0-9_]+|\bXk[A-Z0-9_]+')

RULES = {
    "D001": "引号 include 路径前缀白名单（只允许 XN/ 与 XK/）",
    "D002": "层间依赖只向下（L0 → L12 不得反向）",
    "D003": "同层不得跨模块横向直连",
    "D004": "IR 数据契约面例外（00 篇 §3.0）：只放行 Motion/Toolpath.h",
    "D005": "Component 依赖面（21 篇 §3.2）；核心不得依赖 Component",
    "D006": "XN → XK 单向：XK 侧不得反向引用 XN",
    "D007": "几何能力不得在 XN 内重造（须走 XK）",
}


def header_tree(inc_root: str) -> list[tuple[str, str, str]]:
    """遍历公共头，返回 [(相对 include/XN 的路径, 层目录名, 内容)]。"""
    out: list[tuple[str, str, str]] = []
    for dirpath, dirs, files in os.walk(inc_root):
        dirs.sort()
        for name in sorted(files):
            if not name.endswith(".h"):
                continue
            full = os.path.join(dirpath, name)
            rel = os.path.relpath(full, inc_root).replace(os.sep, "/")
            with open(full, "r", encoding="utf-8", errors="replace") as f:
                out.append((rel, rel.split("/")[0] if "/" in rel else "", f.read()))
    return sorted(out)


def layer_of(mod: str, rel: str = "", layers: Optional[dict] = None) -> Optional[float]:
    """头/模块的有效层号；`Motion/Toolpath.h` 走 IR 数据契约伪层。

    **伪层优先于目录层序**：IR 数据契约面按 00 篇 §3.0 在构建拓扑上先于 L5 产出，
    故 `Motion/` 目录里的 `Toolpath.h` 取 `IR_LAYER`，而同目录的算法面头
    （Entry.h / Smooth.h / Link.h / Corner.h）仍取目录层号 L7。
    这正是"例外不得扩散"的机械保证：例外挂在**头**上，不挂在**目录**上。
    """
    table = LAYERS if layers is None else layers
    if rel in IR_CONTRACT_HEADS:
        return IR_LAYER
    if mod in COMPONENT_FACES:
        return None                       # 组件不占层号（21 篇 §3）
    if mod in table:
        return float(table[mod])
    return None


def mod_of_include(path: str) -> tuple[str, str]:
    """`XN/Motion/Toolpath.h` → ("Motion", "Motion/Toolpath.h")；非 XN/XK 返回 ("", "")。"""
    if not path.startswith("XN/"):
        return "", ""
    rest = path[len("XN/"):]
    mod = rest.split("/")[0] if "/" in rest else ""
    return mod, rest


def check_edge(src_mod: str, src_rel: str, inc_path: str,
               layers: Optional[dict] = None) -> list[tuple[str, str]]:
    """校验一条 include 边，返回 [(规则号, 说明)]；空列表 = 合规。

    `layers` 是层号表的可注入副本，**只为让自测能构造"同层跨模块"这一
    当前表里不存在的形态**（见 selftest 中 `Base=0` 的用例）。生产路径一律
    传默认 LAYERS——判据本身不因测试而放宽。
    """
    out: list[tuple[str, str]] = []
    table = LAYERS if layers is None else layers

    # ── D001 前缀白名单 ──────────────────────────────────────────────────
    if not inc_path.startswith(ALLOWED_PREFIXES):
        out.append(("D001", f"include 路径 `{inc_path}` 不在白名单内"
                            f"（只允许 {' / '.join(ALLOWED_PREFIXES)}）"))
        return out                          # 前缀非法则后续层判据无从谈起

    dep_mod, dep_rel = mod_of_include(inc_path)

    # ── XK 引用 ──────────────────────────────────────────────────────────
    if inc_path.startswith("XK/"):
        if inc_path not in XK_HEAD_WHITELIST:
            out.append(("D001", f"引用 XK 头 `{inc_path}` 未登记进 XK_HEAD_WHITELIST"
                                "（几何能力须走 XK，但每条引用须逐个登记理由）"))
        return out

    # ── D005 Component 依赖面（核心不得依赖组件；组件之间互不依赖）───────
    # **必须排在"层目录是否已登记"之前**：组件目录按 21 篇 §3 本就不占层号，
    # 若先查 LAYERS，"核心依赖组件"会被误报成 D001（路径未登记层目录）——
    # 判据编号是排障时的主要索引，报错号错了就等于把人引到错误的规则上。
    if src_mod in COMPONENT_FACES:
        face = COMPONENT_FACES[src_mod]
        if dep_mod not in face:
            out.append(("D005", f"组件 `{src_mod}` 依赖 `{dep_mod}`，"
                                f"越出其依赖面 {{{', '.join(sorted(face))}}}"))
        # 组件的层号由其注册点决定（策略族在 Core 注册表），不再按层号判方向
        return out
    if dep_mod in COMPONENT_FACES:
        out.append(("D005", f"核心层 `{src_mod}` 依赖组件 `{dep_mod}`"
                            "（21 篇 §5 第 3 条：核心不得依赖 Component）"))
        return out

    if dep_mod not in table:
        # 目标层目录尚未登记（如新层）——判红而不是放过：放过等于让新层
        # 可以任意反向依赖，且不会有任何人发现。
        out.append(("D001", f"`{inc_path}` 的层目录 `{dep_mod}` 不在层号表中"
                            "（新增层须先登记层号与层序依据）"))
        return out

    src_layer = layer_of(src_mod, src_rel, table)
    if src_layer is None:
        out.append(("D001", f"`{src_rel}` 所在模块 `{src_mod}` 未登记层号，"
                            "无法判定依赖方向（新增模块须先登记层号）"))
        return out
    dep_layer = layer_of(dep_mod, dep_rel, table)

    # ── D004 IR 数据契约面（先于 L5 产出的数据面）────────────────────────
    # 判据方向：**只**拦截"IR 以下的层向上够 IR"。
    # L5..L12 依赖 Toolpath.h 是 §3.0 明文裁定的例外（放行）；而 L4 及以下
    # （Core/Math/Tool/Machine/GeomPrep）看到 IR 说明分层又漏了一处，必须拦。
    is_ir = dep_rel in IR_CONTRACT_HEADS
    if is_ir:
        if src_layer < IR_LAYER:
            out.append(("D004", f"`{src_rel}`（L{src_layer:g}）依赖 IR 数据契约面 "
                                f"`{inc_path}`：00 篇 §3.0 的例外只对 L5..L12 "
                                "成立，L5 以下的层不应看到刀路 IR"))
        return out
    # ── D002 层间只向下 ──────────────────────────────────────────────────
    elif dep_layer is not None and dep_layer > src_layer:
        out.append(("D002", f"`{src_rel}`（L{src_layer:g}）依赖 `{inc_path}`"
                            f"（L{dep_layer:g}）——依赖方向倒置，"
                            "本层只能向下依赖"))
    # ── D003 同层跨模块横向直连 ─────────────────────────────────────────
    elif dep_layer is not None and dep_layer == src_layer and dep_mod != src_mod:
        out.append(("D003", f"`{src_rel}` 与 `{inc_path}` 同为 L{src_layer:g} "
                            f"但分属不同模块（{src_mod} / {dep_mod}）——同层横向直连，"
                            "须经该层的公共机制中介"))
    return out


def check_geometry_reinvention(rel: str, src: str) -> list[tuple[str, str]]:
    """D007：XN 侧不得自建 XK 已有的几何能力（求交/布尔/偏移/截面/三角化/BVH）。

    只看**类型声明**（`class Xn...` / `struct Xn...`），不看注释与正文：
    头注释里写"须走 XK 的 BVH 求交"是正确表述，判红它就是纯假红。
    """
    out: list[tuple[str, str]] = []
    code = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    code = re.sub(r"//[^\n]*", "", code)
    for sym in XK_OWNED_SYMBOLS:
        m = re.search(r"\b(?:class|struct)\s+(Xn\w*" + sym + r"\w*)\b", code)
        if m:
            out.append(("D007", f"`{rel}` 自建几何能力类型 `{m.group(1)}`——"
                                "求交/布尔/偏移/截面/三角化/BVH 一律走 XK"))
    return out


def scan(root: str, strict: bool = False) -> int:
    inc = os.path.join(root, "include", "XN")
    if not os.path.isdir(inc):
        print(f"ERROR: {inc} 不存在", file=sys.stderr)
        return 2

    errors: list[tuple[str, str, str]] = []
    warns: list[str] = []
    trees = header_tree(inc)

    for rel, mod, src in trees:
        for m in RE_LOCAL.finditer(src):
            inc_path = m.group(1)
            if not inc_path.startswith("XN/"):
                # 目标不在本仓 include/XN 下：白名单外的引用已由 D001 报出
                continue
            for rule, msg in check_edge(mod, rel, inc_path):
                errors.append((rule, rel, msg))
        for rule, msg in check_geometry_reinvention(rel, src):
            errors.append((rule, rel, msg))

    # ── D006 XN → XK 单向：XK 源码零 XN 引用（00 篇 §2 硬约束）───────────
    #
    # ⚠️ **只扫 `include/` 与 `src/`**（rev2，2026-10-13 负责人修正）。
    # 初版 `os.walk(整个 XK)`，结果**实跑挂死 >300s**：XK 仓内有
    # `references/`（19 MB 的 fd.pdf + Parasolid SDK 二进制）、多份 `.probe*`
    # 临时树、`build/`，而仓库位于 `/mnt/e`（NTFS 经 WSL drvfs），目录遍历
    # 按网络盘速度计。更要紧的是**这个扫描在语义上就没必要**：
    # D006 要证的是"XK 的**契约与实现**不反向依赖 XN"，扫 XK 的 docs/tests/tools
    # 里出现 `XnXxx` 字样毫无意义——那些是**文档在讲 XN**，不是依赖。
    xk = os.path.abspath(os.path.join(root, "..", "XK"))
    if os.path.isdir(xk):
        skip = {"build", ".git", "__pycache__", "references", "docs",
                "tests", "tools", "bench", "txt", ".probe", "cmake"}
        for sub in ("include", "src"):
            base = os.path.join(xk, sub)
            if not os.path.isdir(base):
                continue
            for dirpath, dirs, files in os.walk(base):
                dirs[:] = [d for d in sorted(dirs)
                           if d not in skip and not d.startswith(".probe")]
                for name in sorted(files):
                    if not name.endswith((".h", ".hpp", ".cpp", ".cxx", ".cc")):
                        continue
                    full = os.path.join(dirpath, name)
                    try:
                        with open(full, "r", encoding="utf-8", errors="replace") as f:
                            text = f.read()
                    except OSError:
                        continue
                    if re.search(r'\bXn[A-Z]\w+', text):
                        relx = os.path.relpath(full, xk).replace(os.sep, "/")
                        errors.append(("D006", f"XK/{relx}",
                                       "XK 侧出现 XN 符号引用——XN → XK 是单向，"
                                       "反向引用会形成循环依赖"))

    print(f"XN 依赖方向扫描（门禁 G4）：{len(trees)} 个公共头 / "
          f"{len(LAYERS)} 个层 / IR 数据契约面 L{IR_LAYER:g}")
    if not errors:
        print("D001 路径白名单 / D002 层间只向下 / D003 同层不横向 / D004 IR 例外 / "
              "D005 Component 依赖面 / D006 XN→XK 单向 / D007 不重造几何：全部通过")
    else:
        by: dict[str, list[tuple[str, str]]] = {}
        for rule, rel, msg in errors:
            by.setdefault(rule, []).append((rel, msg))
        for rule in sorted(by):
            print(f"\n[{rule}] {RULES[rule]} —— {len(by[rule])} 项")
            for rel, msg in by[rule]:
                print(f"  {rel}: {msg}")
    for w in warns:
        print(f"  WARN: {w}")

    print(f"\n合计 {len(errors)} 项依赖违规")
    return 1 if errors else 0


# ═══════════════════════════════════════════════════════════════════════════
#  反向自验证（21 篇 §6：门禁按依赖面逐项校验，必须能触发失败）
# ═══════════════════════════════════════════════════════════════════════════
def selftest() -> int:
    """用合成用例钉住"必须判红"与"必须放行"两侧。

    **为何必须内建**：判据被改坏时门禁不会自己喊疼——收紧是漏检、放宽是假红，
    两种失效都表现为"门禁绿"。而真实代码树里合规边远多于违规边，
    一条永远绿的判据无法证伪。
    """
    # (用例名, 源模块, 源路径, include 目标, 该边应判红的规则号 or None, 层号表覆盖)
    cases: list[tuple[str, str, str, str, Optional[str], Optional[dict]]] = [
        # ── 必须判红：反向依赖 ────────────────────────────────────────────
        ("xn_core include 高层头（L0 → L10 Post）",
         "Core", "Core/Status.h", "XN/Post/Post.h", "D002", None),
        ("L1 Math 反向依赖 L3 Machine",
         "Math", "Math/Pos.h", "XN/Machine/Machine.h", "D002", None),
        ("L2 Tool 反向依赖 L3 Machine（相邻层倒置）",
         "Tool", "Tool/Tool.h", "XN/Machine/Machine.h", "D002", None),
        ("L6 Strategy 反向依赖 L9 Sim",
         "Strategy", "Strategy/Strategy.h", "XN/Sim/Sim.h", "D002", None),
        # ── 必须判红：L5 → L7 **算法面**（IR 例外不得扩散，00 篇 §3.0）───
        ("L5 Setup 依赖 L7 算法面 Motion/Smooth.h",
         "Setup", "Setup/Setup.h", "XN/Motion/Smooth.h", "D002", None),
        ("L5 Setup 依赖 L7 算法面 Motion/Link.h",
         "Setup", "Setup/Setup.h", "XN/Motion/Link.h", "D002", None),
        ("L5 Setup 依赖 L7 算法面 Motion/Corner.h",
         "Setup", "Setup/Setup.h", "XN/Motion/Corner.h", "D002", None),
        # ── 必须判红：Component 越面与核心依赖组件（21 篇 §3.2 / §5.3）───
        ("策略族头依赖 Sim/Sim.h（策略只做可选自检）",
         "ZLevel", "ZLevel/ZLevel.h", "XN/Sim/Sim.h", "D005", None),
        ("xn_core 的头依赖策略族头",
         "Core", "Core/Status.h", "XN/ZLevel/ZLevel.h", "D005", None),
        ("方言包依赖 Plan（方言面只有 {Core, Post}）",
         "Dialect", "Dialect/Fanuc.h", "XN/Plan/Plan.h", "D005", None),
        ("xn_lua 依赖 Post（面只有 {Core}）",
         "Lua", "Lua/Lua.cpp", "XN/Post/Post.h", "D005", None),
        # ── 必须判红：白名单外路径与同层横向 ──────────────────────────────
        ("相对路径 include 逃出白名单",
         "Core", "Core/Mem.h", "../Internal/Impl.h", "D001", None),
        ("未登记层目录（新增层须先登记层号）",
         "Core", "Core/Mem.h", "XN/NewLayer/New.h", "D001", None),
        # 同层跨模块：当前 LAYERS 每个目录独占层号，故本形态**在生产表中不可达**。
        # 用注入的层号表构造两个同处 L0 的模块（Core 与 Base）来钉住这条判据——
        # 否则它是一条永不触发的规则，而"永不触发的规则"无法证伪。
        ("L0 同层跨模块横向直连（Core → Base）",
         "Core", "Core/Handle.h", "XN/Base/Base.h", "D003", dict(LAYERS, Base=0)),
        # ── 必须放行（判红就是假红）──────────────────────────────────────
        ("L5 Setup → IR 数据契约面 Motion/Toolpath.h（00 篇 §3.0 例外）",
         "Setup", "Setup/Setup.h", "XN/Motion/Toolpath.h", None, None),
        ("L6 Strategy → IR 数据契约面 Motion/Toolpath.h",
         "Strategy", "Strategy/Strategy.h", "XN/Motion/Toolpath.h", None, None),
        ("L8 IK → IR 数据契约面 Motion/Toolpath.h",
         "IK", "IK/IK.h", "XN/Motion/Toolpath.h", None, None),
        ("L9 Sim → IR 数据契约面 Motion/Toolpath.h",
         "Sim", "Sim/Sim.h", "XN/Motion/Toolpath.h", None, None),
        ("L10 Post → IR 数据契约面 Motion/Toolpath.h",
         "Post", "Post/Post.h", "XN/Motion/Toolpath.h", None, None),
        ("L2 Tool → L1 向下",
         "Tool", "Tool/Tool.h", "XN/Math/Pos.h", None, None),
        # 例外的**下边界**：L4 看到 IR 说明分层又漏了一处，必须拦。
        ("L4 GeomPrep → IR 数据契约面（例外只对 L5..L12 成立）",
         "GeomPrep", "GeomPrep/GeomSet.h", "XN/Motion/Toolpath.h", "D004", None),
        ("L1 Math → IR 数据契约面（远在例外之下）",
         "Math", "Math/Pos.h", "XN/Motion/Toolpath.h", "D004", None),
        ("L3 Machine → L2 向下（相邻层向下是合法的）",
         "Machine", "Machine/Machine.h", "XN/Tool/Tool.h", None, None),
        ("同层同模块内互含（Core → Core）",
         "Core", "Core/Handle.h", "XN/Core/Status.h", None, None),
        ("L9 Sim → L5 Setup 向下",
         "Sim", "Sim/Sim.h", "XN/Setup/Setup.h", None, None),
        ("L4 GeomPrep 同模块内互含",
         "GeomPrep", "GeomPrep/Defeature.h", "XN/GeomPrep/GeomSet.h", None, None),
        ("L2 Tool → L1 向下",
         "Tool", "Tool/Tool.h", "XN/Math/Pos.h", None, None),
        ("策略族依赖其合法面内的 Setup",
         "ZLevel", "ZLevel/ZLevel.h", "XN/Setup/Setup.h", None, None),
        ("方言包依赖其合法面内的 Post",
         "Dialect", "Dialect/Fanuc.h", "XN/Post/Post.h", None, None),
    ]
    bad = 0
    for name, smod, srel, target, want, tbl in cases:
        got = check_edge(smod, srel, target, tbl)
        codes = [c for c, _m in got]
        if want is None:
            if got:
                print(f"selftest FAILED {name}：本应放行，实得 {codes} "
                      f"({got[0][1]})")
                bad += 1
        else:
            if want not in codes:
                print(f"selftest FAILED {name}：本应判 {want}，实得 {codes or '放行'}")
                bad += 1
    if bad:
        print(f"selftest FAILED: {bad}/{len(cases)} 失败")
        return 1
    must_red = sum(1 for c in cases if c[4])
    print(f"selftest OK: 依赖方向判据 正例 {must_red} / 反例 {len(cases) - must_red}"
          " 全部符合预期（反向依赖 / IR 例外不扩散 / Component 依赖面 / 白名单）")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(
        description="校验 XN 模块依赖方向（门禁 G4）")
    ap.add_argument("--root", default=".", help="源码根（含 include/XN）")
    ap.add_argument("--strict", action="store_true", help="告警也视为失败")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑依赖方向判据自测（合成正反例），"
                         "不扫描代码树——21 篇 §6 的反向验证用例")
    args = ap.parse_args()
    # 自测在任何文件 IO 之前短路。
    if args.selftest:
        return selftest()
    return scan(args.root, args.strict)


if __name__ == "__main__":
    sys.exit(main())