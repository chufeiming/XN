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
 *
 *      ── rev3（W190）：覆盖面补全（**原版是"窄得连自己宣称的都不覆盖"**）──
 *      初版的三处覆盖面缺陷使**多条规则在生产扫描里是死规则**（永不触发）：
 *        ① `scan()` 只 `os.walk(include/XN)` ⇒ **`src/` 树完全没进扫描**
 *           ⇒ 源文件里的向上依赖、族间横向直连、公共头之外的 C++ 标准库依赖
 *             全部不可见；
 *        ② `RE_LOCAL` 只匹配**双引号** ⇒ 尖括号 include 完全绕过判据
 *           （`<XN/Post/Post.h>` 可从 Core 直达而不判红）；
 *        ③ `scan()` 内 `if not inc_path.startswith("XN/"): continue` ⇒
 *           **非 `XN/` 前缀的 include 一律跳过** ⇒ D001 的「相对路径逃逸」与
 *           「XK/ 未登记白名单」两条在生产扫描里**永不触发**。
 *      同时 D005（Component 依赖面）在生产扫描里**不可达**：`COMPONENT_FACES`
 *      的键是族名（ZLevel/Pocket/…），而 `include/XN` 下**没有**这些目录
 *      （族头在 `include/XN/Strategy/<族>.h`，族实现在 `src/Strategy/families/`）
 *      ⇒ 既管不住"核心依赖组件"，也管不住"族与族横向直连"。
 *      本次修订把覆盖面补到 `include/XN/**` + `src/**`，并引入**组件视角**
 *      （族头/族实现 ⇒ Component 身份）以复活 D005，并新增 D008（族间横向直连）。
 *
 *      **两种视角必须同时给出，且不得混为一谈**：
 *        * **层视角**（LAYERS）：`include/XN/Strategy/ZLevel.h` 与
 *          `include/XN/Strategy/Common.h` 同属 L6、同一模块 ⇒ 横向是"同层同模块"，
 *          合法；
 *        * **组件视角**（COMPONENT_FACES / 21 篇 §3.2）：前者是**族**（Component），
 *          后者是**注册表与通用层**（**核心**，§5.5"注册机制进核心"）⇒ 族→核心合法，
 *          而族→族非法（§5.4"Component 之间互不依赖"）。
 *      只有层视角时，"族 A 直接 include 族 B"是**同层同模块**⇒ 判据看不见；
 *      这就是 D008 存在的理由。
 *
 *      **既有违规只登记不擅自修**：新判据一旦在存量代码上判红，那是**既有违规**
 *      （不是本波引入的），按纪律**逐条登记**在 PREEXISTING_DEBT 中、**照常打印**，
 *      但**不判红**（`--strict` 可令其判红）。登记是**逐指纹**的（规则号 + 源文件
 *      + include 目标三者全等），因此**判据范围一点没缩小**：同一类违规换个位置
 *      出现照常判红。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/os/re/sys/typing/tempfile/shutil）
 *  导出:   LAYERS / IR_LAYER / layer_of —— 供 plancheck.py 与 lint.py 复用；
 *          CLI：depscan.py --root <源码根> [--strict] [--selftest]
 *  不变量: 任意 include 边不得由高层指向低层（IR 数据契约面为唯一登记例外）；
 *          include 路径前缀只能是 `XN/` 或 `XK/`（`src/` 私有头逐个登记）；
 *          本层不得被 L7 反向包含；`include/XN/**` 不得依赖 C++ 标准库头
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev5  **W267：新增 D010「XK 引用按层」**（L4 几何运算面 P0 的
 *                   配套门禁）。动机——`XK_IMPL_WHITELIST` 只查**头名**、**不查
 *                   源层号** ⇒ L5/L6/L9/L12 今天就能直接 include XK 头并链接
 *                   XK 符号，**无人拦** ⇒ "L4 是唯一被授权消费 XK 的层"此前只是
 *                   一句口号 ⇒ L4 运算面一旦落地就会被绕过、变成又一层旁路。
 *                   ⇒ ① 新增 `XK_ALLOWED_SRC_LAYERS`（**只有 L4**）＋ `check_
 *                   target_form` 的按层判据（越层 ⇒ **D010 判红**，并给出可操作
 *                   提示「几何能力请走 L4 运算面 `include/XN/GeomPrep/GeomOps.h`」）；
 *                   ② `XK_IMPL_WHITELIST` 追加 `XK/Core/Thread.h`（L4 运算面装载
 *                   期一次性关闭几何内核的并行档 ⇒ 确定性 P6）；
 *                   ③ `--selftest` 补 **7 条函数级用例**（L5/L6/L9/L12 越层必判
 *                   红 ＋ L4 已登记引用必放行 ＋ 公共头仍按 D001 判红）＋
 *                   **2 条生产级用例**（真树上的越层边必被判红）＋ **1 条放行
 *                   侧**（合规树里放一个合法的 L4 XK 引用 ⇒ 仍须 rc=0 ⇒ 证明
 *                   新规则**不误伤**既有合法用法）。
 *                   **判据范围未缩小**：D001 的 XK 白名单判据**一字未改**，
 *                   D001–D009 的语义与编号**全部不动**（D010 是**纯追加**）。
 *      2026-10-21  rev4  **修 D006 的「假绿」**（W197 查实）：D006（XN→XK 单向）
 *                   的 XK 仓定位**只认** `root/../XK`（两仓同级的旧布局）⇒ 仓根
 *                   迁到 `<父>/123/XN` 后该路径不存在 ⇒ **静默跳过**，而报告
 *                   仍打印「全部通过」⇒ **假绿**（且该规则的自测覆盖 = 0 ⇒
 *                   **不可自证判红**）。⇒ 处置：① 定位顺序 = `xn_xk_root` 环境变量
 *                   → `root/../XK` → `root/../../XK` → 逐级向上（≤3 层）；
 *                   ② **找不到时显式报「本条本次未生效」并**不计入「全部通过」**
 *                   （`skipped_rules`）；③ 补 **D006 的生产级夹具**（真树 + 同级
 *                   XK 仓）＋ **D007 的函数级夹具** ⇒ ⇒ 自测覆盖 0 → 各 ≥1。
 *                   ——**判据一字未改**（只改**对象定位**与**报告口径**）。
 *      2026-10-21  rev3  W190：覆盖面补全 + 死规则复活 + 生产级鉴别力。
 *                   ① 扫描面扩到 `include/XN/**`（.h）+ `src/**`
 *                      （.cpp/.h/.hpp/.cxx/.cc）；源模块按**层目录**映射，
 *                      族实现（`src/Strategy/families/<族>.cpp`）的**层视角**为
 *                      L6、**组件视角**为族名。
 *                   ② 尖括号 include 与双引号**同等受检**（D001–D005 一视同仁）。
 *                   ③ 新增 D009：`include/XN/**` 禁 C++ 标准库头（按纯 C 头
 *                      白名单判；`<limits>` 与 `<limits.h>` 是不同的头）。
 *                   ④ 新增 D008：族↔族横向直连（21 篇 §5.4）。
 *                   ⑤ D001 复活：相对路径（`"../Foo.h"` / `"./Foo.h"`）与绝对路径
 *                      在 `include/` 与 `src/` 下**都判红**；`XK/` 未登记白名单
 *                      改为**按头适用**（公共头用 XK_HEAD_WHITELIST，实现侧用
 *                      XK_IMPL_WHITELIST）。
 *                   ⑥ 既有违规登记进 PREEXISTING_DEBT（13 项，见文末清单）。
 *                   ⑦ `--selftest` 新增**走真实扫描路径**的用例（临时树 + scan()）。
 *                   **LAYERS / IR_LAYER / IR_CONTRACT_HEADS / ALLOWED_PREFIXES /
 *                   layer_of 的语义一字未改**（plancheck 与 lint 依赖它们）。
 *      2026-10-13  rev1  初版（契约冻结期：G4 依赖方向门禁落地）。
 *                   落实 00 篇 §3.0 的 IR 数据契约面例外（IR_LAYER = 4.5）
 *                   与 21 篇 §3.2 的 Component 依赖面表；
 *                   新增 --selftest 反向自验证（21 篇 §6 的验收方式）。
 *                   层号表含尚未落地的 L11 Plan / L12 IO，届时直接生效。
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
from typing import Optional

# ── 层号表（00 篇 §3）：数字越小层级越低。目录名 = 层目录名 ────────────────
# ⚠️ **本表是 plancheck.py / lint.py 的唯一真值源**：语义一字不得改。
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
# ⚠️ **语义一字不得改**：lint.py 的 L001 判据直接取用本常量。
ALLOWED_PREFIXES = ("XN/", "XK/")

# ── Component 依赖面（21 篇 §3.2）：键 = 组件目录名，值 = 允许依赖的层目录 ────
# 核心（LAYERS 中的层）不得依赖任何组件——这是"核心不得依赖 Component"的
# 机械形式（21 篇 §5 第 3 条）。组件之间互不依赖（§5 第 4 条）。
# ⚠️ **语义一字不得改**：layer_of() 以本表判定"组件不占层号"。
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
# ⚠️ **本表只管公共头**（`include/XN/**`）：公共头是冻结的 ABI 面，引入 XK
# 头会把 XK 的类型泄进 ABI。实现侧另有一张表（XK_IMPL_WHITELIST）。
XK_HEAD_WHITELIST: set[str] = set()

# ── 实现侧 XK 引用白名单（rev3 新增）────────────────────────────────────────
# 00 篇 §2 硬约束："求交 / 布尔 / 偏移 / 截面 / 三角化 / BVH 一律走 XK"。
# L4 `GeomPrep` 是**唯一**被授权消费 XK 的层（几何准备层），其实现对 XK 的
# 引用逐个登记如下——**不设通配**：新增一条 XK 引用必须在此登记理由。
XK_IMPL_WHITELIST: set[str] = {
    "XK/Core/Handle.h",        # 几何侧句柄（L4 只取句柄，不取其类型）
    "XK/Core/Mem.h",           # 几何侧内存接口
    "XK/Geom/Surface.h",       # 曲面抽象
    "XK/Geom/Surf/Analytic/Plane.h",   # 解析平面（求交前置）
    "XK/Math/Tol.h",           # 几何公差
    "XK/Mesh/Mesh.h",          # 网格表示
    "XK/Model/Model.h",        # 几何模型
    "XK/Query/Query.h",        # 几何查询
    "XK/Repair/Repair.h",      # 修复
    "XK/Session/Delta.h",      # 会话增量
    "XK/Session/Partition.h",  # 会话分区
    "XK/Session/Session.h",    # 几何会话
    "XK/Topo/Body.h",          # 拓扑体
    "XK/Topo/Iter.h",          # 拓扑迭代
    "XK/Topo/Topo.h",          # 拓扑抽象
    "XK/Core/Thread.h",        # 线程与并行策略（W267：L4 运算面装载期一次性
                                #   关闭几何内核的并行档 ⇒ 确定性 P6）
    "XK/Math/Space/BVH.h",     # BVH 粗筛（2026-10-25 W-F 真后端接线骨架：XK 的
                                #   `XkBvh_Clash` 只做**包围盒级**候选对粗筛，不做三角
                                #   判定 ⇒ 精确谓词仍落在 XN 本层 ⇒ 两边职责不重叠）
}

# ── XK 引用**按层**（rev5 新增，D010）──────────────────────────────────────
# 00 篇 §2 硬约束："求交 / 布尔 / 偏移 / 截面 / 三角化 / BVH 一律走 XK"，
# 且 L4 `GeomPrep` 是**唯一**被授权消费 XK 的层（几何准备层）。
#
# ★ **为什么必须按层判**（W267 查实）：`XK_IMPL_WHITELIST` 只管**头名**
#   （哪些 XK 头可以被引用），**完全不看源层号** ⇒ L5 / L6 / L9 / L12 今天就能
#   直接 include XK 头并链接 XK 符号，**无人拦** ⇒ "几何能力一律走 L4"这条
#   架构规则此前只是一句口号（可被静默绕过 ⇒ 绕过后成为又一层旁路）。
#   ⇒ 本表把"引用 XK 的**源层**"也纳入判据：**只有 L4 可引用**。
#   ⚠️ **不设通配**：新增一个可引用 XK 的层，必须先在此登记理由。
XK_ALLOWED_SRC_LAYERS: set[str] = {"GeomPrep"}

# ── `src/` 私有头登记（rev3 新增）──────────────────────────────────────────
# `src/**` 下有 4 个**层内私有**实现头，它们不对外暴露（公共头面是冻结的），
# 实现文件按「层名/头名」引用它们。逐个登记，不设通配：
#   键 = include 文本（尖括号与引号同形），值 = 所属层目录名。
# **跨层引用私有头判红**（层内私有 ⇒ 不是公共机制中介）。
SRC_PRIVATE_HEADS: dict[str, str] = {
    "Sim/CutKind.h":         "Sim",
    "Sim/SegmentLength.h":   "Sim",
    "Sim/StationIndex.h":    "Sim",
    "Sim/SimFacade.h":       "Sim",   # 2026-10-22 W231：仿真门面层拆 TU 用的层内私有头（同层引用）
    "Post/Format.h":         "Post",
    "GeomPrep/ClashBackend.h": "GeomPrep",  # 2026-10-25 W-F：真后端接线骨架的层内私有头
                                #   （碰撞后端不属公共面 ⇒ 不得进 include/XN/**）
}

# ── 纯 C 标准头白名单（rev3 新增）──────────────────────────────────────────
# 约束（01 篇 §1）：`include/` 禁标准库 **C++** 头 ⇒ 纯 C 形式的头是既有合法
# 用法（`include/XN` 下 64 个公共头共用到 `<stdint.h>` / `<stddef.h>`）。
# ⚠️ **白名单只收 C 形式文件名**：`<limits>`（C++）与 `<limits.h>`（C）是
# **两个不同的头**；`<cmath>`（C++）与 `<math.h>`（C）同理。C++ 形式一律判红。
C_STDLIB_HEADERS: set[str] = {
    # C 标准（ISO C11/C17）
    "assert.h", "complex.h", "ctype.h", "errno.h", "fenv.h", "float.h",
    "inttypes.h", "iso646.h", "limits.h", "locale.h", "math.h", "setjmp.h",
    "signal.h", "stdarg.h", "stdbool.h", "stddef.h", "stdint.h", "stdio.h",
    "stdlib.h", "string.h", "tgmath.h", "threads.h", "time.h", "uchar.h",
    "wchar.h", "wctype.h",
    # C11/C17 附加入口（仍是 C 形式）
    "stdalign.h", "stdnoreturn.h",
}

# ── C++ 标准头（rev3 新增）：`include/XN/**` 中一律判红（D009）──────────────
# 收录标准 C++ 库头**与 C++ 形式的 C 兼容头**（`cstddef` / `cstdint` …）。
# 注意 `cstdint` 等是 **C++ 形式**（<cstdint> ≠ <stdint.h>）⇒ 判红。
CXX_STDLIB_HEADERS: set[str] = {
    "algorithm", "any", "array", "atomic", "barrier", "bit", "bitset",
    "cassert", "ccomplex", "cctype", "cerrno", "cfenv", "cfloat", "charconv",
    "chrono", "cinttypes", "ciso646", "climits", "clocale", "cmath", "compare",
    "concepts", "coroutine", "csetjmp", "csignal", "cstdalign", "cstdarg",
    "cstdbool", "cstddef", "cstdint", "cstdio", "cstdlib", "cstring", "ctgmath",
    "ctime", "cwchar", "cwctype", "deque", "exception", "execution", "expected",
    "filesystem", "format", "forward_list", "fstream", "functional", "future",
    "initializer_list", "iomanip", "ios", "iosfwd", "iostream", "iterator",
    "latch", "limits", "list", "locale", "map", "memory", "memory_resource",
    "mutex", "new", "numbers", "numeric", "optional", "ostream", "queue",
    "random", "ranges", "ratio", "regex", "scoped_allocator", "semaphore", "set",
    "shared_mutex", "source_location", "span", "sstream", "stack", "stdexcept",
    "stop_token", "streambuf", "string", "string_view", "syncstream",
    "system_error", "thread", "tuple", "type_traits", "typeindex", "typeinfo",
    "unordered_map", "unordered_set", "utility", "valarray", "variant",
    "vector", "version",
}

# ── 策略族（21 篇 §3.2 的"策略族实现" = Component）──────────────────────────
# 族头在 `include/XN/Strategy/<族>.h`，族实现在 `src/Strategy/families/<族>.cpp`。
# **注册表与通用层是核心，不是族**（21 篇 §5.5"注册机制进核心、具体算法进组件"）
# ⇒ `Strategy.h` / `Common.h` 在组件视角下算 Core，族引用它们合法。
STRATEGY_CORE_RELS: set[str] = {"Strategy/Strategy.h", "Strategy/Common.h"}
# 族实现在 src/ 下的子目录名
STRATEGY_FAMILY_DIR = "families"
# 21 篇 §3.2 给"策略族实现"这一**类**登记的通用依赖面。未在 COMPONENT_FACES
# 逐个登记的族（Contour / MultiAxis / Parallel / Spiral / Trochoid）取本面——
# **面是"族"这个类的属性**，不是每个族各自拍一份。
STRATEGY_FAMILY_FACE: set[str] = {
    "Core", "Math", "Tool", "Machine", "GeomPrep", "Setup", "Motion",
}

# ── 既有违规登记（W190）─────────────────────────────────────────────────────
# 口径：**逐指纹**（规则号 + 源文件相对源码根的路径 + include 目标文本 三者全等）
# 才算登记命中。判据范围**一点未缩小**——同类违规换个位置出现照常判红。
# 这些条目是**存量债**：逐条列在文末与报告里，是否清偿由负责人裁定。
# ⚠️ 本表是**内联**的：本波的唯一可改文件是 `tools/depscan.py`（不得新增
# `tools/*.py`），故不另立台账文件。台账格式沿用本仓既有惯例
# （`tools/lint-bless.txt` / `tools/ghostapi-bless.txt` 的"带编号与清偿计划"）。
PREEXISTING_DEBT: list[tuple[str, str, str, str]] = [
    # ── D008：**已裁定的设计**（负责人裁定：登记为窄口径例外，P3）────────────
    #   07 篇 §13 的架构裁定：HSM 族与摆线族**共用同一 opts 结构体**
    #   （`XnHsmOpts` 是 `XnTrochoidOpts` 的**类型别名**，非副本）⇒ 族间直连是
    #   **已裁定的设计**，不是误写 ⇒ 比照 `IR_CONTRACT_HEADS` 的做法登记。
    #   ★ **清偿状态**：**长期登记**（不清偿）——除非 07 篇 §13 的裁定被改。
    ("D008", "include/XN/Strategy/HSM.h", "XN/Strategy/Trochoid.h",
     "07 篇 §13 已裁定的设计（`XnHsmOpts` 是 `XnTrochoidOpts` 的**类型别名**，非副本）"
     "⇒ 族间直连是**已裁定的设计**，不是误写 ⇒ **负责人裁定：登记为窄口径例外**"
     "（比照 IR_CONTRACT_HEADS 的做法）⇒ **长期登记**，除非 07 篇 §13 被改"),
]

# ── 正则 ───────────────────────────────────────────────────────────────────
# 尖括号与双引号**同等提取**：初版只匹配双引号 ⇒ 尖括号 include 完全绕过判据。
RE_INCLUDE = re.compile(r'^\s*#\s*include\s*(?:"([^"]+)"|<([^>]+)>)', re.M)
RE_LOCAL = re.compile(r'^\s*#\s*include\s*"([^"]+)"', re.M)   # 兼容旧名
RE_XK_REF = re.compile(r'\bXK\b|\bXK_[A-Z0-9_]+|\bXk[A-Z0-9_]+')
RE_WIN_ABS = re.compile(r'^[A-Za-z]:[\\/]')

RULES = {
    "D001": "include 路径白名单（XN/ 公共头、XK/ 几何域、已登记的 src/ 私有头；"
            "相对与绝对路径判红）",
    "D002": "层间依赖只向下（L0 → L12 不得反向）",
    "D003": "同层不得跨模块横向直连",
    "D004": "IR 数据契约面例外（00 篇 §3.0）：只放行 Motion/Toolpath.h",
    "D005": "Component 依赖面（21 篇 §3.2）：核心不得依赖 Component；"
            "Component 只许依赖其登记面",
    "D006": "XN → XK 单向：XK 侧不得反向引用 XN",
    "D007": "几何能力不得在 XN 内重造（须走 XK）",
    "D008": "策略族横向直连（21 篇 §5.4）：族之间不得直接 include 对方族头",
    "D009": "公共头不得依赖 C++ 标准库头（include/XN 只允许纯 C 形式头）",
    "D010": "XK 引用按层：只有 L4 几何准备层（src/GeomPrep）可消费几何内核头",
}


# ═══════════════════════════════════════════════════════════════════════════
#  源文件分类：层目录 / 组件身份
# ═══════════════════════════════════════════════════════════════════════════
def layer_dir_of(rel: str) -> str:
    """根相对路径 ⇒ 层目录名（`src/Strategy/families/X.cpp` → `Strategy`）。"""
    parts = rel.split("/")
    if rel.startswith("include/XN/"):
        parts = parts[2:]
    elif rel.startswith("src/"):
        parts = parts[1:]
    else:
        return ""
    return parts[0] if parts else ""


def rel_in_include_root(rel: str) -> str:
    """根相对路径 ⇒ 相对 `include/XN` 的路径（`include/XN/Core/Status.h`
    → `Core/Status.h`）；非公共头返回空串。"""
    if rel.startswith("include/XN/"):
        return rel[len("include/XN/"):]
    return ""


def family_of_source(rel: str) -> Optional[str]:
    """`src/Strategy/families/<族>.cpp` ⇒ 族名；否则 None。"""
    parts = rel.split("/")
    if (len(parts) == 4 and parts[0] == "src" and parts[1] == "Strategy"
            and parts[2] == STRATEGY_FAMILY_DIR):
        stem = parts[3]
        for ext in (".cpp", ".h", ".hpp", ".cxx", ".cc"):
            if stem.endswith(ext):
                return stem[:-len(ext)]
        return stem
    return None


def component_of_include(rel_in_inc: str) -> Optional[str]:
    """`Strategy/ZLevel.h` ⇒ `ZLevel`（族 = Component）；注册表/通用层 ⇒ None。"""
    if not rel_in_inc.startswith("Strategy/"):
        return None
    base = rel_in_inc.split("/")[-1]
    if rel_in_inc in STRATEGY_CORE_RELS or base in ("Strategy.h", "Common.h"):
        return None
    stem = base[:-2] if base.endswith(".h") else base
    return stem or None


def component_view_layer(rel_in_inc: str) -> str:
    """组件视角下的"层"：注册表与通用层算 **Core**（21 篇 §5.5）。"""
    if rel_in_inc in STRATEGY_CORE_RELS:
        return "Core"
    return rel_in_inc.split("/")[0] if "/" in rel_in_inc else ""


def face_of(component: str) -> set[str]:
    """组件的依赖面：逐个登记优先，未登记的族取 21 篇 §3.2 的族通用面。"""
    if component in COMPONENT_FACES:
        return COMPONENT_FACES[component]
    return STRATEGY_FAMILY_FACE


# ═══════════════════════════════════════════════════════════════════════════
#  既有导出（语义一字不得改：plancheck.py / lint.py 依赖）
# ═══════════════════════════════════════════════════════════════════════════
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


# ═══════════════════════════════════════════════════════════════════════════
#  判据
# ═══════════════════════════════════════════════════════════════════════════
def check_edge(src_mod: str, src_rel: str, inc_path: str,
               layers: Optional[dict] = None, *,
               src_comp: Optional[str] = None,
               dst_comp: Optional[str] = None,
               src_layer_rel: Optional[str] = None) -> list[tuple[str, str]]:
    """校验一条 include 边，返回 [(规则号, 说明)]；空列表 = 合规。

    `layers` 是层号表的可注入副本，**只为让自测能构造"同层跨模块"这一
    当前表里不存在的形态**（见 selftest 中 `Base=0` 的用例）。生产路径一律
    传默认 LAYERS——判据本身不因测试而放宽。

    `src_comp` / `dst_comp` 是**组件身份**（策略族名，rev3 新增）：
    初版用"目录名即组件名"的口径（`COMPONENT_FACES` 的键）判定组件，而真实的
    族头在 `include/XN/Strategy/<族>.h`、族实现在 `src/Strategy/families/<族>.cpp`
    ⇒ 目录名口径在生产扫描里**不可达**（D005 是死规则）。rev3 起由扫描器显式
    传入组件身份；不传时回退到旧口径（供旧自测用例与外部调用保持原语义）。

    `src_rel` 是**显示用**的源路径（根相对，如 `src/Core/Mem.cpp`）；
    `src_layer_rel` 是**判定用**的源路径（相对 `include/XN`，如 `Motion/Toolpath.h`
    ⇒ 命中 IR 数据契约伪层）。不传时二者同值 ⇒ 旧调用语义不变。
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

    # ── 组件身份（显式优先；否则回退旧口径）─────────────────────────────
    s_comp = src_comp if src_comp is not None else (
        src_mod if src_mod in COMPONENT_FACES else None)
    d_comp = dst_comp if dst_comp is not None else (
        dep_mod if dep_mod in COMPONENT_FACES else None)

    # ── D005 Component 依赖面（核心不得依赖组件；组件之间互不依赖）───────
    # **必须排在"层目录是否已登记"之前**：组件目录按 21 篇 §3 本就不占层号，
    # 若先查 LAYERS，"核心依赖组件"会被误报成 D001（路径未登记层目录）——
    # 判据编号是排障时的主要索引，报错号错了就等于把人引到错误的规则上。
    if s_comp is None and d_comp is not None:
        out.append(("D005", f"核心（组件视角：非族）`{src_rel}` 依赖组件 `{d_comp}`"
                            "（21 篇 §5 第 3 条：核心不得依赖 Component）"))
        return out
    if s_comp is not None:
        # ── D008 族↔族横向直连（21 篇 §5 第 4 条）──────────────────────
        # 组件之间互不依赖，必要时经**核心**机制中介（注册表 / 事件总线）。
        # 本族自己的公共头不是横向直连（族实现必然要引自己的契约头）。
        if d_comp is not None and d_comp != s_comp:
            out.append(("D008", f"策略族 `{s_comp}`（`{src_rel}`）直接依赖族 "
                                f"`{d_comp}`（`{inc_path}`）——族之间互不依赖"
                                "（21 篇 §5 第 4 条），须经核心机制中介"))
            return out
        if d_comp is None:
            view = component_view_layer(dep_rel)
            face = face_of(s_comp)
            if view not in face:
                out.append(("D005", f"组件 `{s_comp}`（`{src_rel}`）依赖 `{view}`，"
                                    f"越出其依赖面 {{{', '.join(sorted(face))}}}"))
        # 组件的层号由其注册点决定（策略族在 Core 注册表），不再按层号判方向
        return out

    if dep_mod not in table:
        # 目标层目录尚未登记（如新层）——判红而不是放过：放过等于让新层
        # 可以任意反向依赖，且不会有任何人发现。
        out.append(("D001", f"`{inc_path}` 的层目录 `{dep_mod}` 不在层号表中"
                            "（新增层须先登记层号与层序依据）"))
        return out

    src_layer = layer_of(src_mod,
                         src_layer_rel if src_layer_rel is not None else src_rel,
                         table)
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


def is_escaping_path(path: str) -> bool:
    """相对路径（`./` / `../`）或绝对路径（`/` / `C:\\` / `\\`）⇒ 判红。"""
    if path.startswith("./") or path.startswith("../") or path in (".", ".."):
        return True
    if path.startswith("/") or path.startswith("\\"):
        return True
    return bool(RE_WIN_ABS.match(path))


def classify_target(inc_path: str) -> str:
    """include 目标分类：xn / xk / private / c / cxx / escape / unknown。"""
    if inc_path.startswith("XN/"):
        return "xn"
    if inc_path.startswith("XK/"):
        return "xk"
    if inc_path in SRC_PRIVATE_HEADS:
        return "private"
    if inc_path in C_STDLIB_HEADERS:
        return "c"
    if inc_path in CXX_STDLIB_HEADERS:
        return "cxx"
    if is_escaping_path(inc_path):
        return "escape"
    return "unknown"


def check_target_form(src_rel: str, src_kind: str, src_layer_dir: str,
                      inc_path: str) -> list[tuple[str, str]]:
    """判**目标形态**（与层/组件无关的那部分）：路径白名单 / 私有头 / 标准库。

    `src_kind`：`"header"` = 公共头（`include/XN/**`），`"source"` = 实现文件。
    """
    out: list[tuple[str, str]] = []
    kind = classify_target(inc_path)

    if kind == "escape":
        out.append(("D001", f"`{src_rel}` 引用逃逸路径 `{inc_path}`"
                            "（相对路径与绝对路径让构建依赖 CWD，一律判红）"))
        return out

    if kind == "unknown":
        out.append(("D001", f"`{src_rel}` 引用 `{inc_path}` 不在任何白名单内"
                            "（只允许 XN/ 公共头、XK/ 几何域、已登记的 src/ "
                            "私有头与标准库头）"))
        return out

    if kind == "xk":
        # ── D010：XK 引用**按层**（rev5，W267）────────────────────────────
        # 公共头本来就**一律禁** XK（`XK_HEAD_WHITELIST` 是空集 ⇒ D001 判红），
        # 本条管的是**实现侧**：**只有 L4（`src/GeomPrep`）** 可消费几何内核头。
        # ⚠️ 判红时**不再补报 D001**（"未登记进白名单"）：越层的引用**不该**靠
        #    登记白名单来解决（登记了也仍然越层）⇒ 只报**根因**（D010）。
        if src_kind == "source" and src_layer_dir not in XK_ALLOWED_SRC_LAYERS:
            out.append(("D010", f"`{src_rel}`（层 {src_layer_dir}）引用几何内核头 "
                                f"`{inc_path}`——**只有 L4 几何准备层"
                                "（`src/GeomPrep`）可消费 XK**（00 篇 §2：几何能力"
                                "一律走 XK，L4 是唯一被授权消费 XK 的层）；"
                                "几何能力请走 L4 运算面 "
                                "`include/XN/GeomPrep/GeomOps.h`"))
            return out
        wl = XK_HEAD_WHITELIST if src_kind == "header" else XK_IMPL_WHITELIST
        if inc_path not in wl:
            out.append(("D001", f"`{src_rel}` 引用 XK 头 `{inc_path}` 未登记"
                                f"进 {'XK_HEAD_WHITELIST' if src_kind == 'header' else 'XK_IMPL_WHITELIST'}"
                                "（几何能力须走 XK，但每条引用须逐个登记理由）"))
        return out

    if kind == "private":
        owner = SRC_PRIVATE_HEADS[inc_path]
        if src_kind == "header":
            out.append(("D001", f"公共头 `{src_rel}` 引用了实现侧私有头 "
                                f"`{inc_path}`（私有头不是公共机制中介）"))
        elif owner != src_layer_dir:
            out.append(("D001", f"`{src_rel}`（层 {src_layer_dir}）跨层引用了 "
                                f"`{owner}` 层的私有头 `{inc_path}`"
                                "（私有头只在层内可见）"))
        return out

    if kind == "cxx" and src_kind == "header":
        out.append(("D009", f"公共头 `{src_rel}` 依赖 C++ 标准库头 "
                            f"`<{inc_path}>`——`include/` 禁标准库 C++ 头"
                            "（纯 C 形式头如 <stdint.h> 才是既有合法用法；"
                            f"注意 <{inc_path}> 与 <{inc_path}.h> 是不同的头）"))
    return out


# ═══════════════════════════════════════════════════════════════════════════
#  扫描
# ═══════════════════════════════════════════════════════════════════════════
def iter_scanned(root: str) -> list[tuple[str, str, str]]:
    """遍历**生产扫描面** ⇒ [(根相对路径, 种类, 内容)]。

    覆盖面（rev3）：`include/XN/**`（.h）+ `src/**`（.cpp/.h/.hpp/.cxx/.cc）。
    **源树必须进扫描**——初版只扫 `include/XN`，使 src/ 里的向上依赖、族间
    横向直连全部不可见。
    """
    out: list[tuple[str, str, str]] = []
    inc = os.path.join(root, "include", "XN")
    if os.path.isdir(inc):
        for dirpath, dirs, files in os.walk(inc):
            dirs.sort()
            for name in sorted(files):
                if not name.endswith(".h"):
                    continue
                full = os.path.join(dirpath, name)
                rel = os.path.relpath(full, root).replace(os.sep, "/")
                with open(full, "r", encoding="utf-8", errors="replace") as f:
                    out.append((rel, "header", f.read()))
    src = os.path.join(root, "src")
    if os.path.isdir(src):
        for dirpath, dirs, files in os.walk(src):
            dirs.sort()
            for name in sorted(files):
                if not name.endswith((".cpp", ".h", ".hpp", ".cxx", ".cc")):
                    continue
                full = os.path.join(dirpath, name)
                rel = os.path.relpath(full, root).replace(os.sep, "/")
                with open(full, "r", encoding="utf-8", errors="replace") as f:
                    out.append((rel, "source", f.read()))
    return sorted(out)


def _find_xk_root(root: str) -> Optional[str]:
    """定位 XK 仓（D006 的扫描对象）；找不到返回 `None`。

    **定位顺序**（rev4，2026-10-21）：① 环境变量 `xn_xk_root`（显式优先）；
    ② `root/../XK`（**原布局**：两仓同级）；③ `root/../../XK`（**仓根迁移后**的
    布局：`<父>/123/XN` 与 `<父>/XK`）；④ 逐级向上（最多 3 层）找同名目录。

    ⚠️ **为什么要这么多**：D006 此前**只认** `root/../XK`，而仓根迁移（`123/`）
    把这条假设打断了 ⇒ D006 **静默跳过**却仍报「全部通过」⇒ **假绿**。
    ⇒ **找不到时必须显式报"本条未生效"**（见 `scan()` 的 `skipped_rules`），
    **不得**把没跑过的判据算进"通过"。
    """
    env = os.environ.get("xn_xk_root")
    if env and os.path.isdir(env):
        return os.path.abspath(env)
    base = os.path.abspath(root)
    for up in range(1, 4):
        cand = os.path.join(base, *([".."] * up), "XK")
        cand = os.path.abspath(cand)
        if os.path.isdir(cand):
            return cand
    return None


def scan(root: str, strict: bool = False) -> int:
    inc = os.path.join(root, "include", "XN")
    if not os.path.isdir(inc):
        print(f"ERROR: {inc} 不存在", file=sys.stderr)
        return 2

    errors: list[tuple[str, str, str, str]] = []
    debt: list[tuple[str, str, str, str]] = []
    warns: list[str] = []
    # ★ rev4：**本次未生效的规则**（对象不存在 ⇒ 无从判）⇒ **不计入「全部通过」**
    skipped_rules: list[str] = []
    files = iter_scanned(root)

    n_edge = 0
    by_form: dict[str, int] = {"quote": 0, "angle": 0}
    by_kind: dict[str, int] = {}

    for rel, kind, src in files:
        layer_dir = layer_dir_of(rel)
        rel_inc = rel_in_include_root(rel)
        src_comp = (component_of_include(rel_inc) if kind == "header"
                    else family_of_source(rel))
        # 判定用路径：公共头用"相对 include/XN"（IR 伪层靠它命中），
        # 源文件用空串（实现 TU 不是 IR 契约面）。显示用路径一律根相对。
        src_layer_rel = rel_inc if kind == "header" else ""
        for m in RE_INCLUDE.finditer(src):
            quoted, angled = m.group(1), m.group(2)
            inc_path = quoted if quoted is not None else angled
            form = "quote" if quoted is not None else "angle"
            n_edge += 1
            by_form[form] = by_form.get(form, 0) + 1
            tkind = classify_target(inc_path)
            by_kind[tkind] = by_kind.get(tkind, 0) + 1

            for rule, msg in check_target_form(rel, kind, layer_dir, inc_path):
                errors.append((rule, rel, inc_path, msg))

            if tkind == "xn":
                _dep_mod, dep_rel = mod_of_include(inc_path)
                dst_comp = component_of_include(dep_rel)
                for rule, msg in check_edge(layer_dir, rel, inc_path,
                                            src_comp=src_comp, dst_comp=dst_comp,
                                            src_layer_rel=src_layer_rel):
                    errors.append((rule, rel, inc_path, msg))
            elif tkind == "xk":
                pass                      # XK 判据已在 check_target_form 内

        for rule, msg in check_geometry_reinvention(rel, src):
            errors.append((rule, rel, "", msg))

    # ── D006 XN → XK 单向：XK 源码零 XN 引用（00 篇 §2 硬约束）───────────
    #
    # ⚠️ **只扫 `include/` 与 `src/`**（rev2，2026-10-13 负责人修正）。
    # 初版 `os.walk(整个 XK)`，结果**实跑挂死 >300s**：XK 仓内有
    # `references/`（19 MB 的 fd.pdf + Parasolid SDK 二进制）、多份 `.probe*`
    # 临时树、`build/`，而仓库位于 `/mnt/e`（NTFS 经 WSL drvfs），目录遍历
    # 按网络盘速度计。更要紧的是**这个扫描在语义上就没必要**：
    # D006 要证的是"XK 的**契约与实现**不反向依赖 XN"，扫 XK 的 docs/tests/tools
    # 里出现 `XnXxx` 字样毫无意义——那些是**文档在讲 XN**，不是依赖。
    # ⚠️ **rev4（2026-10-21）：路径假设被"仓根迁移"打断 ⇒ D006 变假绿** ——
    # 本仓原在 `<父>/XN`（与 XK 同级）⇒ `root/../XK` 恰好命中；迁到
    # `<父>/123/XN` 后该路径不存在 ⇒ D006 **静默跳过**，而报告仍打印
    # 「全部通过」⇒ **假绿**（W197 查实：XK 仓在 `<父>/XK`，是 `123/` 的
    # **上一层**；真跑该判据 382 文件 / 6.7 s / **0 命中** ⇒ 约束本身成立，
    # 但**门禁此前从未真正跑过**）。⇒ 处置：① 定位顺序 = 环境变量 `xn_xk_root`
    # → `root/../XK` → `root/../../XK` → 逐级向上找同名目录；② **找不到时显式
    # 报「本条本次未生效」**，**不计入「全部通过」** ⇒ ⇒ 假绿被关掉。
    xk = _find_xk_root(root)
    if xk is None:
        skipped_rules.append("D006")
    else:
        skip = {"build", ".git", "__pycache__", "references", "docs",
                "tests", "tools", "bench", "txt", ".probe", "cmake"}
        for sub in ("include", "src"):
            base = os.path.join(xk, sub)
            if not os.path.isdir(base):
                continue
            # ⚠️ **rev4**：此处**不得**复用 `files` / `dirs` 这两个名字——它们是
            #   **外层**的（`files` = 扫描面文件列表）。rev3 写成
            #   `for dirpath, dirs, files in os.walk(base)` ⇒ **变量遮蔽** ⇒
            #   D006 一旦真跑，外层 `files` 被换成 walk 的文件名字符串列表 ⇒
            #   随后的 `n_head = sum(... for r, k, _ in files ...)` 解包炸掉。
            #   ★ 这条潜伏 bug **能存在**，正是因为 rev3 里 D006 **从未真跑过**
            #   （XK 定位失败 ⇒ 静默跳过）⇒ ⇒ 「没跑过的代码路径，其正确性未被证明」
            #   ——与「假绿」同族。
            for dirpath, xdirs, xfiles in os.walk(base):
                xdirs[:] = [d for d in sorted(xdirs)
                            if d not in skip and not d.startswith(".probe")]
                for name in sorted(xfiles):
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
                        errors.append(("D006", f"XK/{relx}", "",
                                       "XK 侧出现 XN 符号引用——XN → XK 是单向，"
                                       "反向引用会形成循环依赖"))

    # ── 既有违规分流（逐指纹登记；不判红，--strict 判红）──────────────────
    debt_index = {(r, s, i) for (r, s, i, _why) in PREEXISTING_DEBT}
    real_errors: list[tuple[str, str, str, str]] = []
    for rule, rel, inc_path, msg in errors:
        if (rule, rel, inc_path) in debt_index:
            debt.append((rule, rel, inc_path, msg))
        else:
            real_errors.append((rule, rel, inc_path, msg))
    errors = real_errors

    n_head = sum(1 for r, k, _ in files if k == "header")
    n_src = len(files) - n_head
    print(f"XN 依赖方向扫描（门禁 G4）：{len(files)} 个文件"
          f"（公共头 {n_head} / 源文件 {n_src}） / {n_edge} 条 include 边")
    print(f"  边构成：引号 {by_form.get('quote', 0)} / 尖括号 {by_form.get('angle', 0)}"
          f"；XN 内部 {by_kind.get('xn', 0)} / XK {by_kind.get('xk', 0)}"
          f" / src 私有头 {by_kind.get('private', 0)}"
          f" / 纯 C 标准头 {by_kind.get('c', 0)}"
          f" / C++ 标准头 {by_kind.get('cxx', 0)}"
          f" / 逃逸路径 {by_kind.get('escape', 0)}"
          f" / 白名单外 {by_kind.get('unknown', 0)}")
    print(f"  分层：{len(LAYERS)} 个层 / IR 数据契约面 L{IR_LAYER:g}"
          f" / 组件 {len(COMPONENT_FACES)} 个 / 策略族实现 "
          f"{len(_families_in_tree(files))} 个")

    _ALL = ("D001 路径白名单", "D002 层间只向下", "D003 同层不横向", "D004 IR 例外",
            "D005 Component 依赖面", "D006 XN→XK 单向", "D007 不重造几何",
            "D008 族间不直连", "D009 公共头禁 C++ 标准库", "D010 XK 引用按层")
    _ran = [n for n in _ALL if n.split()[0] not in skipped_rules]
    if not errors and not debt:
        print(" / ".join(_ran) + "：全部通过")
    else:
        by: dict[str, list[tuple[str, str]]] = {}
        for rule, rel, _inc, msg in errors:
            by.setdefault(rule, []).append((rel, msg))
        for rule in sorted(by):
            print(f"\n[{rule}] {RULES[rule]} —— {len(by[rule])} 项")
            for rel, msg in by[rule]:
                print(f"  {rel}: {msg}")
    if skipped_rules:
        print("\n  ⚠️ **本次未生效的规则**（判据对象不存在 ⇒ 无从判；"
              "**不计入「全部通过」**）：" + "、".join(skipped_rules)
              + " ⇒ 补上对象后本门禁才会真的判它（D006 需 XK 仓：设 `xn_xk_root`"
                " 或放在本仓同级/上两级）")

    if debt:
        print(f"\n[既有违规登记] {len(debt)} 项（逐指纹登记，**不判红**；"
              f"--strict 判红；是否清偿由负责人裁定）")
        why_by = {(r, s, i): why for (r, s, i, why) in PREEXISTING_DEBT}
        for rule, rel, inc_path, msg in debt:
            print(f"  {rel}: [{rule}] {msg}")
            print(f"      └ 登记理由：{why_by.get((rule, rel, inc_path), '')}")
    for w in warns:
        print(f"  WARN: {w}")

    print(f"\n合计 {len(errors)} 项依赖违规"
          f"（另有既有违规登记 {len(debt)} 项）")
    return 1 if (errors or (strict and debt)) else 0


def _families_in_tree(files: list[tuple[str, str, str]]) -> set[str]:
    out: set[str] = set()
    for rel, kind, _ in files:
        if kind == "header":
            c = component_of_include(rel_in_include_root(rel))
            if c:
                out.add(c)
        else:
            c = family_of_source(rel)
            if c:
                out.add(c)
    return out


# ═══════════════════════════════════════════════════════════════════════════
#  反向自验证（21 篇 §6：门禁按依赖面逐项校验，必须能触发失败）
# ═══════════════════════════════════════════════════════════════════════════
def selftest() -> int:
    """用合成用例钉住"必须判红"与"必须放行"两侧。

    **为何必须内建**：判据被改坏时门禁不会自己喊疼——收紧是漏检、放宽是假红，
    两种失效都表现为"门禁绿"。而真实代码树里合规边远多于违规边，
    一条永远绿的判据无法证伪。

    **两类用例**：
      ① **函数级**：直接调 `check_edge`，钉住判据分支本身；
      ② **生产级**（rev3 新增）：在临时目录造一棵**真树**
         （`include/XN/<层>/` 与 `src/<层>/`），跑**真实的 `scan()`**，
         断言 rc 与规则号——钉住"扫描器把违规边真的喂进判据"这一段。
         **只做①不做②，等于"函数级绿、生产级空证明"**：判据分支在，
         但生产扫描没把违规边喂进来（本波初版正是如此）。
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
    must_red = sum(1 for c in cases if c[4])
    fn_total = len(cases)

    # ── rev3：组件视角的函数级用例（族身份显式传入）────────────────────
    # 元组：(用例名, 源组件身份 or None, 源路径, include 目标, 期望规则号)
    # 源组件身份 = None 表示**核心**（非族）。
    comp_cases: list[tuple[str, Optional[str], str, str, Optional[str]]] = [
        ("族 HSM 直接依赖族 Trochoid（21 篇 §5.4）",
         "HSM", "Strategy/HSM.h", "XN/Strategy/Trochoid.h", "D008"),
        ("族 HSM 依赖族 ZLevel（跨族直连）",
         "HSM", "Strategy/HSM.h", "XN/Strategy/ZLevel.h", "D008"),
        ("核心（注册表）依赖族 ZLevel（21 篇 §5.3）",
         None, "Strategy/Strategy.h", "XN/Strategy/ZLevel.h", "D005"),
        ("族依赖 Sim/Sim.h（越出族的面）",
         "HSM", "Strategy/HSM.h", "XN/Sim/Sim.h", "D005"),
        ("族依赖 IK/IK.h（越出族的面）",
         "HSM", "Strategy/HSM.h", "XN/IK/IK.h", "D005"),
        # 必须放行
        ("族依赖自己的公共头（族实现必然要引自己的契约头）",
         "HSM", "Strategy/HSM.h", "XN/Strategy/HSM.h", None),
        ("族依赖注册表 Strategy.h（§5.5：注册机制进核心）",
         "HSM", "Strategy/HSM.h", "XN/Strategy/Strategy.h", None),
        ("族依赖通用层 Common.h（§5.5：机制进核心）",
         "HSM", "Strategy/HSM.h", "XN/Strategy/Common.h", None),
        ("族依赖其面内的 Motion/Toolpath.h",
         "HSM", "Strategy/HSM.h", "XN/Motion/Toolpath.h", None),
        ("族依赖其面内的 Setup/Setup.h",
         "HSM", "Strategy/HSM.h", "XN/Setup/Setup.h", None),
        ("核心依赖核心（注册表依赖通用层）",
         None, "Strategy/Strategy.h", "XN/Strategy/Common.h", None),
    ]
    for name, scomp, srel, target, want in comp_cases:
        dst = component_of_include(mod_of_include(target)[1])
        got = check_edge("Strategy", srel, target, src_comp=scomp, dst_comp=dst)
        codes = [c for c, _m in got]
        if want is None:
            if got:
                print(f"selftest FAILED {name}：本应放行，实得 {codes} ({got[0][1]})")
                bad += 1
        elif want not in codes:
            print(f"selftest FAILED {name}：本应判 {want}，实得 {codes or '放行'}")
            bad += 1
    fn_total += len(comp_cases)
    must_red += sum(1 for c in comp_cases if c[4])

    # ── rev3：路径形态的函数级用例（D001 相对/绝对、D009 C++ 标准库）────
    form_cases: list[tuple[str, str, str, str, Optional[str]]] = [
        ("src 侧相对路径逃逸", "source", "src/Core/Mem.cpp", "../Internal/Impl.h", "D001"),
        ("src 侧绝对路径逃逸", "source", "src/Core/Mem.cpp", "/usr/include/stdio.h", "D001"),
        ("src 侧 ./ 相对路径逃逸", "source", "src/Core/Mem.cpp", "./Local.h", "D001"),
        ("公共头相对路径逃逸", "header", "include/XN/Core/Mem.h", "../Internal/Impl.h", "D001"),
        ("公共头绝对路径逃逸", "header", "include/XN/Core/Mem.h", "/opt/x.h", "D001"),
        ("公共头引用 C++ 标准库头 <string>", "header", "include/XN/Core/Mem.h",
         "string", "D009"),
        ("公共头引用 C++ 标准库头 <limits>", "header", "include/XN/Core/Mem.h",
         "limits", "D009"),
        ("公共头引用 C++ 标准库头 <cmath>", "header", "include/XN/Core/Mem.h",
         "cmath", "D009"),
        # 必须放行
        ("公共头引用纯 C 头 <stdint.h>", "header", "include/XN/Core/Mem.h",
         "stdint.h", None),
        ("公共头引用纯 C 头 <stddef.h>", "header", "include/XN/Core/Mem.h",
         "stddef.h", None),
        ("src 引用 C++ 标准库头 <string>（src 允许用标准库）", "source",
         "src/Core/Mem.cpp", "string", None),
        ("src 引用纯 C 头 <stdint.h>", "source", "src/Core/Mem.cpp", "stdint.h", None),
        ("src 引用已登记的同层私有头", "source", "src/Sim/Sim.cpp",
         "Sim/CutKind.h", None),
        # ── rev5：XK 引用**按层**（D010）──────────────────────────────────
        # 越层引用 XK 头必须判红（L5/L6/L9/L12 均不可）；
        # L4 引用**已登记**的 XK 头必须放行（既有合法用法不得误伤）。
        ("L6 src 引用 XK 头 ⇒ D010", "source", "src/Strategy/Strategy.cpp",
         "XK/Topo/Body.h", "D010"),
        ("L9 src 引用 XK 头 ⇒ D010", "source", "src/Sim/Sim.cpp",
         "XK/Topo/Body.h", "D010"),
        ("L12 src 引用 XK 头 ⇒ D010", "source", "src/IO/Format.cpp",
         "XK/Math/Tol.h", "D010"),
        ("L5 src 引用 XK 头 ⇒ D010", "source", "src/Setup/Setup.cpp",
         "XK/Topo/Body.h", "D010"),
        ("L4 src 引用已登记的 XK 头（放行）", "source", "src/GeomPrep/GeomOps.cpp",
         "XK/Topo/Body.h", None),
        ("L4 src 引用另一张已登记的 XK 头（放行）", "source",
         "src/GeomPrep/Stock.cpp", "XK/Model/Model.h", None),
        ("公共头引用 XK 头 ⇒ D001（公共头本就不许碰 XK）", "header",
         "include/XN/Core/Mem.h", "XK/Topo/Body.h", "D001"),
    ]
    for name, skind, srel, target, want in form_cases:
        got = check_target_form(srel, skind, layer_dir_of(srel), target)
        codes = [c for c, _m in got]
        if want is None:
            if got:
                print(f"selftest FAILED {name}：本应放行，实得 {codes} ({got[0][1]})")
                bad += 1
        elif want not in codes:
            print(f"selftest FAILED {name}：本应判 {want}，实得 {codes or '放行'}")
            bad += 1
    fn_total += len(form_cases)
    must_red += sum(1 for c in form_cases if c[4])

    # ── rev3：**生产级**用例（真实 scan() 走一遍生产扫描路径）────────────
    prod_bad, prod_total = selftest_production()
    bad += prod_bad
    prod_pass = prod_total - prod_bad

    if bad:
        print(f"selftest FAILED: {bad}/{fn_total + prod_total} 失败")
        return 1
    print(f"selftest OK: 依赖方向判据 正例 {must_red} / 反例 "
          f"{fn_total - must_red} 全部符合预期（反向依赖 / IR 例外不扩散 / "
          f"Component 依赖面 / 白名单）")
    print(f"selftest OK: 生产级鉴别力 {prod_pass}/{prod_total} 通过"
          "（真实 scan() 扫描真树：违规边必须被判红）")
    return 0


def selftest_production() -> tuple[int, int]:
    """生产级自测：在临时目录造真树，跑**真实的 scan()**。

    返回 (失败数, 用例数)。

    **为何必须走真实扫描路径**：只调 `check_edge` 只能证明"判据分支存在"，
    不能证明"生产扫描器把违规边喂进判据"——初版正是如此（scan() 跳过
    非 `XN/` 前缀 ⇒ D001 的相对路径逃逸与 XK 白名单两条在生产里永不触发）。
    本用例把违规 include 放在**扫描器真正会走到的路径**下
    （`include/XN/<层>/` 与 `src/<层>/`），断言 scan() 返回 1 且报出期望规则号。
    """
    cases: list[tuple[str, str, str, Optional[str]]] = [
        # (用例名, 相对路径, 文件内容, 期望规则号)
        ("生产级：公共头引用 C++ 标准库头 <string> ⇒ D009",
         "include/XN/Core/W190Fixture.h",
         "#include <string>\n#include <stdint.h>\n", "D009"),
        ("生产级：src 侧相对路径逃逸 ⇒ D001",
         "src/Core/W190Fixture.cpp",
         '#include "../Internal/Impl.h"\n', "D001"),
        ("生产级：src 侧绝对路径逃逸 ⇒ D001",
         "src/Core/W190FixtureAbs.cpp",
         '#include "/usr/include/stdio.h"\n', "D001"),
        ("生产级：尖括号写 XN/ 头绕过判据 ⇒ D002",
         "src/Core/W190FixtureAngle.cpp",
         "#include <XN/Post/Post.h>\n", "D002"),
        ("生产级：src 侧向上依赖 ⇒ D002",
         "src/Core/W190FixtureUp.cpp",
         '#include "XN/Post/Post.h"\n', "D002"),
        ("生产级：族↔族横向直连 ⇒ D008",
         "include/XN/Strategy/W190Fixture.h",
         '#include "XN/Strategy/Trochoid.h"\n', "D008"),
        ("生产级：核心依赖族 ⇒ D005",
         "src/Strategy/W190FixtureCore.cpp",
         '#include "XN/Strategy/Trochoid.h"\n', "D005"),
        ("生产级：族越出依赖面（引 Sim/Sim.h）⇒ D005",
         "include/XN/Strategy/W190FixtureFace.h",
         '#include "XN/Sim/Sim.h"\n', "D005"),
        # ── rev5（W267）：XK 引用**按层**（D010）─────────────────────────
        ("生产级：L6 src 引用 XK 头 ⇒ D010",
         "src/Strategy/W267Fixture.cpp",
         '#include "XK/Topo/Body.h"\n', "D010"),
        ("生产级：L9 src 引用 XK 头 ⇒ D010",
         "src/Sim/W267Fixture.cpp",
         '#include "XK/Math/Tol.h"\n', "D010"),
    ]
    bad = 0
    for name, rel, content, want in cases:
        tmp = tempfile.mkdtemp(prefix="w190_selftest_")
        try:
            full = os.path.join(tmp, rel)
            os.makedirs(os.path.dirname(full), exist_ok=True)
            with open(full, "w", encoding="utf-8") as f:
                f.write(content)
            # 造一棵最小的真树：扫描器要求 include/XN 存在
            os.makedirs(os.path.join(tmp, "include", "XN"), exist_ok=True)
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = scan(tmp)
            out = buf.getvalue()
            if want is None:
                if rc != 0:
                    print(f"selftest FAILED {name}：本应放行，rc={rc}\n{out}")
                    bad += 1
            else:
                if rc != 1 or f"[{want}]" not in out:
                    print(f"selftest FAILED {name}：期望 rc=1 且报 {want}，"
                          f"实得 rc={rc}\n{out}")
                    bad += 1
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    # 必须放行：同样走真实 scan()（真树上放一个合规文件 ⇒ rc=0）
    tmp = tempfile.mkdtemp(prefix="w190_selftest_ok_")
    try:
        os.makedirs(os.path.join(tmp, "include", "XN", "Core"), exist_ok=True)
        os.makedirs(os.path.join(tmp, "include", "XN", "Strategy"), exist_ok=True)
        os.makedirs(os.path.join(tmp, "src", "Core"), exist_ok=True)
        # ★ rev5（W267）：**L4 可引用 XK**（D010 的放行侧）——这棵"合规树"里放一个
        #   合法的 L4 XK 引用 ⇒ scan() 仍须 rc=0 ⇒ 证明 D010 **不误伤**既有合法
        #   用法（否则新规则会把 L4 自己判红 ⇒ 门禁立刻不可用）。
        os.makedirs(os.path.join(tmp, "src", "GeomPrep"), exist_ok=True)
        with open(os.path.join(tmp, "src", "GeomPrep", "Ok.cpp"), "w",
                  encoding="utf-8") as f:
            f.write('#include "XK/Topo/Body.h"\n')
        with open(os.path.join(tmp, "include", "XN", "Core", "Ok.h"), "w",
                  encoding="utf-8") as f:
            f.write("#include <stdint.h>\n#include <stddef.h>\n")
        with open(os.path.join(tmp, "include", "XN", "Strategy", "Ok.h"), "w",
                  encoding="utf-8") as f:
            f.write('#include "XN/Strategy/Strategy.h"\n')
        with open(os.path.join(tmp, "src", "Core", "Ok.cpp"), "w",
                  encoding="utf-8") as f:
            f.write('#include <string>\n#include <memory>\n'
                    '#include "XN/Core/Ok.h"\n')
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = scan(tmp)
        out = buf.getvalue()
        if rc != 0:
            print(f"selftest FAILED 生产级放行用例：期望 rc=0，实得 rc={rc}\n{out}")
            bad += 1
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    # ★ rev4：**D006 的生产级用例**（此前 D006 的自测覆盖 = 0 ⇒ 它**不可自证判红**，
    #   而它又恰好是"静默跳过 ⇒ 假绿"的那一条 ⇒ 最该有夹具）。
    #   夹具布局：`<tmp>/XN`（本仓）+ `<tmp>/XK`（**同级**）⇒ 验证 `root/../XK` 定位。
    #   ⚠️ 必须**临时清掉** `xn_xk_root`（否则会被环境变量指向真实 XK ⇒ 夹具不被执行）。
    tmp = tempfile.mkdtemp(prefix="w197_selftest_d006_")
    saved_env = os.environ.pop("xn_xk_root", None)
    try:
        repo = os.path.join(tmp, "XN")
        xk = os.path.join(tmp, "XK")
        os.makedirs(os.path.join(repo, "include", "XN", "Core"), exist_ok=True)
        os.makedirs(os.path.join(xk, "src"), exist_ok=True)
        with open(os.path.join(repo, "include", "XN", "Core", "Ok.h"), "w",
                  encoding="utf-8") as f:
            f.write("#include <stdint.h>\n")
        with open(os.path.join(xk, "src", "Bad.cpp"), "w", encoding="utf-8") as f:
            f.write("int Bad() { return XnFoo; }\n")   # XK 侧引用 XN 符号 ⇒ D006
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = scan(repo)
        out = buf.getvalue()
        if rc != 1 or "[D006]" not in out:
            print(f"selftest FAILED 生产级 D006 用例：期望 rc=1 且报 D006，"
                  f"实得 rc={rc}\n{out}")
            bad += 1
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
        if saved_env is not None:
            os.environ["xn_xk_root"] = saved_env

    # ★ rev4：**D007 的函数级用例**（此前 D007 的自测覆盖 = 0）
    if not check_geometry_reinvention("X.h", "class XnBvhTree { public: int n; };"):
        print("selftest FAILED D007 用例：自建 BVH 类应被判红（该能力属 XK）")
        bad += 1
    if check_geometry_reinvention("X.h", "class XnPlainThing { public: int n; };"):
        print("selftest FAILED D007 放行用例：普通类不该被判红")
        bad += 1

    return bad, len(cases) + 3


def main() -> int:
    ap = argparse.ArgumentParser(
        description="校验 XN 模块依赖方向（门禁 G4）")
    ap.add_argument("--root", default=".", help="源码根（含 include/XN）")
    ap.add_argument("--strict", action="store_true", help="告警也视为失败")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑依赖方向判据自测（合成正反例 + 生产级真树扫描），"
                         "不扫描代码树——21 篇 §6 的反向验证用例")
    args = ap.parse_args()
    # 自测在任何文件 IO 之前短路。
    if args.selftest:
        return selftest()
    return scan(args.root, args.strict)


if __name__ == "__main__":
    sys.exit(main())
