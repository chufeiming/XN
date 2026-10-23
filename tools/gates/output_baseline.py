#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   output_baseline.py
 *  模块:   tools（工程工具） / output_baseline（输出逐字节基线）
 *  职责:   跑 xn_demo，比对「归一化后 stdout + NC 产物」的 sha256 与冻结基线一致
 *          （把「demo stdout 逐字节不变」这类断言接上机器检查）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么必须有**：「demo stdout 逐字节不变（10176 B / sha256 55a9300…f7845a）」
 *      这类断言在台账里出现 **118** 次，并被 D-221 ② 当作「行为保持型优化」的
 *      **唯一硬证据**；但 `git grep -l 55a9300` ⇒ **只有台账自己命中**，代码／测试／
 *      工具**零命中** ⇒ 这条「证据」**今天没有任何机器检查** ⇒ 台账里的
 *      「逐字节不变」是**人工声称**，不是机器守住。
 *
 *      **判据（五条，缺一即红）**：
 *        ① demo 二进制**必须存在**（找不到 ⇒ 红，**绝不静默跳过**——静默跳过
 *           就是另一个「门禁不见了」的洞）；
 *        ② demo **必须跑成功**（rc≠0 ⇒ 红）；
 *        ③ **确定性**：同一产物**跑两遍**的归一化哈希必须相同 ⇒ 不同 ⇒ 红
 *           （**不静默跳过**）；
 *        ④ **产物集合**：基线登记的对象集合必须与本次实际产出**完全一致**
 *           （少一个 ⇒ 红＝产物缺失；多一个 ⇒ 红＝产物漂移）；
 *        ⑤ **哈希**：每个对象的归一化 sha256 必须等于基线登记值 ⇒ 不等 ⇒ 红。
 *        ⑥ **构型自检**（rev2 / W256）：demo stdout 里的 **XK=OFF 真标记**
 *           （`几何内核未接入（XK=OFF）`——由 `XnStock_Build` 返回
 *           `XN_NOT_IMPLEMENTED` 时**运行时**打印 ⇒ 是**真标记**，不是编译期开关）
 *           必须与 `--config` **声明**的构型一致 ⇒ 不一致 ⇒ 红
 *           ⇒ ⇒ 挡住「XK=ON 的二进制去比 XK=OFF 的基线」这类**假红/假绿**
 *           （假红＝白忙一场；假绿＝XK=OFF 的产物被当成 XK=ON 档登记 ⇒
 *           **构型覆盖披露失效**）。**命中次数必须打印**（暗改即洞）。
 *
 *      **归一化规则（五条，逐条可证活 —— 见 `--selftest` 的第 6 组用例）**：
 *        N1 **CRLF → LF**：C 运行库的**文本模式** stdout 在 Windows 上把 `\n`
 *           翻译成 `\r\n` ⇒ 同一个 demo 在两台机器上字节不同 ⇒ 归一化掉的是
 *           **平台产物**，不是引擎行为。
 *        N2 **仓库根绝对路径 → `<ROOT>`**：机器相关路径。
 *        N3 **构建目录绝对路径 → `<BUILD>`**：机器相关路径。
 *        N4 **ISO-8601 时间戳 → `<TS>`**：`YYYY-MM-DDThh:mm:ss[.fff][Z|±hh:mm]`。
 *        N5 **纯日期 → `<DATE>`**：`YYYY-MM-DD`（可带时间）。
 *      ⇒ **为什么不会掩盖真实变化**：① N1–N3 只在**字面串真的出现**时替换，
 *        而当前 demo 的输出**根本不含任何路径**（实测）⇒ 今天是**空操作**；
 *        ② N4/N5 要求**严格日期形状**（4-2-2 位 + 分隔符），而 demo 的真实内容是
 *        NC 块、块数、字节数与数值（`X-10.000 Y-8.000 Z8.000` 之类）⇒ 形状不重叠；
 *        ③ 工具**逐条报告每条规则的命中次数** ⇒ 归一化一旦真的动了内容，
 *        **命中数会出现在输出里**（不是暗改）；④ 基线同时登记**归一化前后的字节数**。
 *        ⚠️ **诚实声明**：若将来 demo 的输出里出现一个**恰好**是日期形状的**真实**
 *        数据，它会被 N5 归一化掉 ⇒ 属**已登记的局限**（见报告 §⑦），不是隐藏风险。
 *
 *      **不改仓库**：demo 在**系统临时目录**里跑（cwd 不在仓库内 ⇒ demo 找不到
 *      仓库根 ⇒ NC 产物落在临时目录）⇒ **本门禁不改源码树一个字节**。
 *      `--selftest` 只在**临时目录**里造假例，不碰主树。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/hashlib/json/os/re/shutil/subprocess/
 *          sys/tempfile/pathlib）
 *  导出:   CLI：output_baseline.py [--root <源码根>] [--demo <xn_demo 路径>]
 *                   [--baseline <基线文件>] [--config xk-on|xk-off]
 *                   [--round <轮次>] [--xk-commit <id>] [--xk-version <ver>]
 *                   [--write-baseline <文件>] [--json]
 *                   [--selftest]
 *  不变量: 只读仓库（判定模式）；产物只落系统临时目录；同一产物跑两遍哈希必须
 *          相同；输出里的路径一律**绝对路径**
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev2  **新增构型档位（XK=OFF / XK=ON）＋ 构型自检**（W256）。
 *                   背景：rev1 的基线采自 **XK=OFF** 构型 ⇒ 而 `XN_WITH_XK=ON`
 *                   的构型里 demo **真的**跑起毛坯实体/残料/材料/过切 ⇒ stdout
 *                   **合法地**多出内容 ⇒ 拿同一份基线去比 ⇒ **假红**。
 *                   ⇒ 本条不是「把门禁调绿」，而是**补上一个构型档位**：
 *                     · 基线**分档**：`output-baseline.txt`（XK=OFF，**逐字节
 *                       不动**）／`output-baseline-xk-on.txt`（XK=ON，新采）；
 *                     · **构型由构建系统显式传入**（`--config xk-on|xk-off`），
 *                       **门禁不许猜**（CMake 传 `XN_WITH_XK` 的实际取值）；
 *                     · **构型自检**（判据⑥）：用 demo stdout 的 **XK=OFF 真
 *                       标记**判定二进制的**实际**构型，与 `--config` 声明
 *                       **不一致 ⇒ 判红** ⇒ 挡住「拿错基线比」。
 *                   ⚠️ **不新增归一化规则**（N1..N5 不变）：demo stdout 不含
 *                     XK 版本号（实测 `grep XK` 只命中固定文案）⇒ 构型差异
 *                     **不靠归一化掩盖**，而是**分档登记**。
 *      2026-10-23  rev1  初版（W240 / P3：把「逐字节不变」类断言接上机器检查）
 *      2026-10-23  rev1a **落位改为 `tools/gates/`**：与 `gatereg.py` 同批安置
 *                   （`tools/` 直属 .py 平铺会超 plancheck L016 硬阈 12 ⇒ G4 判红；
 *                   规定处置＝建聚合子目录，见 `tools/gates/gatereg.py` 头部说明）。
 *==============================================================================
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple


def _find_root(start: Path) -> Path:
    """从 `start` 向上找仓库根（`CMakeLists.txt` + `include/XN` 齐备即算）。"""
    cur = start
    for _ in range(8):
        if (cur / "CMakeLists.txt").is_file() and (cur / "include" / "XN").is_dir():
            return cur
        if cur.parent == cur:
            break
        cur = cur.parent
    return start.parent.parent


TOOL_DIR = Path(__file__).resolve().parent
ROOT = _find_root(TOOL_DIR)

# ── 归一化规则 ────────────────────────────────────────────────────────────────
#: 规则号 → (说明, 正则)。替换目标是固定占位符，便于人工核对基线。
NORM_RULES: List[Tuple[str, str, "re.Pattern[str]"]] = [
    ("N1", "CRLF → LF（C 运行时文本模式的平台产物）",
     re.compile(rb"\r\n")),
    ("N4", "ISO-8601 时间戳 → <TS>",
     re.compile(rb"\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}(?:\.\d+)?(?:Z|[+-]\d{2}:?\d{2})?")),
    ("N5", "纯日期 → <DATE>",
     re.compile(rb"\d{4}-\d{2}-\d{2}(?:[ ]\d{2}:\d{2}:\d{2})?")),
]
#: 各规则的替换占位符（固定串 ⇒ 基线里一眼可辨）
NORM_PLACEHOLDERS = {
    "N1": b"<LF>",
    "N2": b"<ROOT>",
    "N3": b"<BUILD>",
    "N4": b"<TS>",
    "N5": b"<DATE>",
}

# ── 构型档位（rev2 / W256）───────────────────────────────────────────────────
#: 构型标识。**由构建系统显式传入**（CMake 传 `XN_WITH_XK` 的实际取值）⇒
#: 门禁**不许猜**（猜 = 拿错基线比 = 假红/假绿）。
CONFIG_XK_OFF = "xk-off"
CONFIG_XK_ON = "xk-on"
CONFIGS = (CONFIG_XK_OFF, CONFIG_XK_ON)
#: 各构型对应的**基线文件名**（相对本工具所在目录 `tools/gates/`）。
#: ⚠️ XK=OFF 那份是 **rev1 冻结的原始基线** ⇒ **逐字节不得改动**。
BASELINE_FILES = {
    CONFIG_XK_OFF: "output-baseline.txt",
    CONFIG_XK_ON: "output-baseline-xk-on.txt",
}
#: **XK=OFF 真标记**：demo 在 XK=OFF 构型下 stdout 里**唯一**出现的特征串。
#: ⚠️ 它由 `XnStock_Build` 返回 `XN_NOT_IMPLEMENTED` 时**运行时**打印
#: （demo/xn_demo.cpp 的「诚实降级」分支）⇒ **真标记**（不是编译期开关，
#: 也不是会被复述在结论里的措辞 ⇒ 不会被误命中）。
XK_OFF_MARKER = "几何内核未接入（XK=OFF）"


def normalize(data: bytes, root: Path, build_dir: Optional[Path]
              ) -> Tuple[bytes, Dict[str, int]]:
    """归一化 ⇒ (归一化后的字节, 每条规则的命中次数)。

    **顺序要紧**：N1（行尾）在前；N2/N3（路径）在中；N4/N5（时间）在后。
    ⚠️ **N2/N3 之间按长度降序替换**（更具体的先替）——构建目录通常**在仓库内**
    （`<root>/build`）⇒ 若仓库根先替换，构建目录前缀会被吃掉 ⇒ N3 永远命中 0 次
    ⇒ **N3 会退化成死规则**（P5 的教训：死规则＝无人喊疼的洞）。
    """
    hits: Dict[str, int] = {"N1": 0, "N2": 0, "N3": 0, "N4": 0, "N5": 0}
    out = data
    # N1：CRLF → LF
    n = out.count(b"\r\n")
    if n:
        out = out.replace(b"\r\n", b"\n")
    hits["N1"] = n
    # N2 / N3：路径（**按长度降序**，更具体的先替）
    path_targets: List[Tuple[bytes, str]] = []
    root_bytes = str(root).encode("utf-8")
    if root_bytes:
        path_targets.append((root_bytes, "N2"))
    if build_dir is not None:
        build_bytes = str(build_dir).encode("utf-8")
        if build_bytes:
            path_targets.append((build_bytes, "N3"))
    path_targets.sort(key=lambda item: len(item[0]), reverse=True)
    for raw, rule_id in path_targets:
        if raw in out:
            hits[rule_id] = out.count(raw)
            out = out.replace(raw, NORM_PLACEHOLDERS[rule_id])
    # N4 / N5：时间戳与日期
    for rule_id, _desc, pattern in NORM_RULES:
        if rule_id == "N1":
            continue
        out, n = pattern.subn(NORM_PLACEHOLDERS[rule_id], out)
        hits[rule_id] = n
    return out, hits


def sha256(data: bytes) -> str:
    """字节的 sha256 十六进制串。"""
    return hashlib.sha256(data).hexdigest()


# ── 基线文件 ──────────────────────────────────────────────────────────────────
# ⚠️ **rev2 / W256**：`BASELINE_HEADER` 是 **XK=OFF 档**的冻结表头 ⇒ **逐字节
#    不得改动**（它与已冻结的 `output-baseline.txt` 逐字对应 ⇒ 改动会让
#    「工具写出的基线」与「仓库里的基线」不再等价 ⇒ 冻结证据失效）。
#    XK=ON 档另有一份表头（`BASELINE_HEADER_XK_ON`）。
BASELINE_HEADER = """\
# XN 输出基线（W240 / P3）——「逐字节不变」类断言的机器检查
#
# ── 格式（7 段，缺一即判红；与 tools/deadopts-bless.txt 同形）───────────────
#   OUTPUT | <对象> | <sha256> | <字节数> | <理由> | <轮次> | <负责人>
#   <对象> := demo_stdout | nc:<filename>
#   <sha256> := **归一化后**内容的 sha256（归一化规则见 tools/output_baseline.py
#               顶部「归一化规则」一节，共 5 条：N1..N5）
#   <字节数> := **归一化后**的字节数
#
# ── 采集命令（机器生成，不手写）──────────────────────────────────────────────
#   python3 tools/gates/output_baseline.py --demo <builddir>/bin/xn_demo \\
#       --write-baseline tools/gates/output-baseline.txt
#   ⇒ 该命令跑 xn_demo **两遍**（cwd = 系统临时目录 ⇒ 不改源码树），把 stdout 与
#     `artifacts/nc/*.nc` 逐个归一化后取 sha256 写入本文件。
#
# ── 纪律 ─────────────────────────────────────────────────────────────────────
#   ① **改基线必须同时改代码**（或说明为何改）：本文件是「行为保持型优化」的
#      **唯一硬证据** ⇒ 随手改基线 = 亲手拆掉证据。
#   ② **产物集合变化（多/少一个 .nc）即判红** ⇒ 那是**行为变化**，须显式重采。
#   ③ 本文件**只由工具写出**，不手改。
"""

BASELINE_SEGMENTS = 7

#: **XK=ON 档**的表头（rev2 / W256）。与 XK=OFF 档**同形**（同样 7 段格式、
#: 同样「只由工具写出」纪律），差别只在**构型档位**与**几何内核来源登记**。
BASELINE_HEADER_XK_ON = """\
# XN 输出基线（XK=ON 档 / W256）——「逐字节不变」类断言的机器检查
#
# ── 格式（7 段，缺一即判红；与 tools/deadopts-bless.txt 同形）───────────────
#   OUTPUT | <对象> | <sha256> | <字节数> | <理由> | <轮次> | <负责人>
#   <对象> := demo_stdout | nc:<filename>
#   <sha256> := **归一化后**内容的 sha256（归一化规则见 tools/gates/output_baseline.py
#               顶部「归一化规则」一节，共 5 条：N1..N5）
#   <字节数> := **归一化后**的字节数
#
# ── 本档是什么 ───────────────────────────────────────────────────────────────
#   XK=OFF 档（`output-baseline.txt`）采自**不链接几何内核**的构型；XK=ON 构型里
#   demo **真的**跑起毛坯实体/残料模型/材料核算/过切校核 ⇒ stdout **合法地**
#   多出内容 ⇒ 两档**不可共用**一份基线 ⇒ 故**分档登记**。
#   ★ **几何内核来源登记**：各条目的「理由」段写明采基线时的 XK 版本与 commit id
#     ⇒ 日后 stdout 漂移时**能判断漂移来源**（是 XK 变了，还是 XN 自己变了）。
#   ★ **构型自检**：门禁运行时用 demo stdout 的 XK=OFF 真标记核对二进制的
#     **实际**构型 ⇒ 拿 XK=OFF 的二进制来比本档 ⇒ **判红**（不会假绿）。
#
# ── 采集命令（机器生成，不手写）──────────────────────────────────────────────
#   python3 tools/gates/output_baseline.py --demo <builddir>/bin/xn_demo \\
#       --config xk-on --write-baseline tools/gates/output-baseline-xk-on.txt
#   ⇒ 该命令跑 xn_demo **两遍**（cwd = 系统临时目录 ⇒ 不改源码树），把 stdout 与
#     `artifacts/nc/*.nc` 逐个归一化后取 sha256 写入本文件。
#
# ── 纪律 ─────────────────────────────────────────────────────────────────────
#   ① **改基线必须同时改代码**（或说明为何改）：本文件是「行为保持型优化」的
#      **唯一硬证据** ⇒ 随手改基线 = 亲手拆掉证据。
#   ② **产物集合变化（多/少一个 .nc）即判红** ⇒ 那是**行为变化**，须显式重采。
#   ③ 本文件**只由工具写出**，不手改。
#   ④ **换 XK 版本必须重采本档**（并在「理由」段更新 XK 版本与 commit id）——
#      否则几何侧的行为变化会被当成「XN 自己变了」。
"""


def baseline_header(config: str) -> str:
    """按构型取基线表头（XK=OFF 档用**冻结**的表头，逐字节不动）。"""
    if config == CONFIG_XK_ON:
        return BASELINE_HEADER_XK_ON
    return BASELINE_HEADER


def parse_baseline(text: str, path: Path) -> Tuple[Dict[str, Dict[str, str]],
                                                   List[str]]:
    """解析基线文件 ⇒ ({对象: {sha, bytes, ...}}, 错误列表)。"""
    entries: Dict[str, Dict[str, str]] = {}
    errors: List[str] = []
    for ln, raw in enumerate(text.split("\n"), 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        parts = [p.strip() for p in s.split("|")]
        if parts[0] != "OUTPUT":
            errors.append(f"{path.as_posix()}:{ln}: 规则号须为 OUTPUT，实为 `{parts[0]}`")
            continue
        if len(parts) != BASELINE_SEGMENTS:
            errors.append(f"{path.as_posix()}:{ln}: OUTPUT 行须 {BASELINE_SEGMENTS} 段"
                          f"（对象|sha256|字节数|理由|轮次|负责人），实为 {len(parts)} 段")
            continue
        _, ident, digest, nbytes, reason, rnd, owner = parts
        if not reason or not rnd or not owner:
            errors.append(f"{path.as_posix()}:{ln}: OUTPUT 条目缺理由/轮次/负责人"
                          f"（三段缺一即拒收）")
            continue
        if not re.fullmatch(r"[0-9a-f]{64}", digest):
            errors.append(f"{path.as_posix()}:{ln}: sha256 必须是 64 位小写十六进制，"
                          f"实为 `{digest}`")
            continue
        if ident in entries:
            errors.append(f"{path.as_posix()}:{ln}: 对象 `{ident}` 重复登记")
            continue
        entries[ident] = {"sha256": digest, "bytes": nbytes,
                          "reason": reason, "round": rnd, "owner": owner}
    return entries, errors


def format_baseline(entries: Dict[str, Dict[str, str]],
                    config: str = CONFIG_XK_OFF) -> str:
    """把条目渲染成基线文件文本（表头按构型取）。"""
    lines = [baseline_header(config)]
    for ident in sorted(entries):
        e = entries[ident]
        lines.append(f"OUTPUT | {ident} | {e['sha256']} | {e['bytes']} | "
                     f"{e['reason']} | {e['round']} | {e['owner']}")
    return "\n".join(lines) + "\n"


# ── demo 定位与运行 ───────────────────────────────────────────────────────────
def find_demo(root: Path, explicit: Optional[str]) -> Optional[Path]:
    """定位 xn_demo：显式路径 → 环境变量 → `<root>/build/bin` → `<root>/build/*/bin`。"""
    if explicit:
        p = Path(explicit).resolve()
        return p if p.is_file() else None
    env = os.environ.get("XN_DEMO")
    if env and Path(env).is_file():
        return Path(env).resolve()
    candidates = [root / "build" / "bin" / "xn_demo"]
    build_root = root / "build"
    if build_root.is_dir():
        for child in sorted(build_root.iterdir()):
            if child.is_dir():
                candidates.append(child / "bin" / "xn_demo")
    for c in candidates:
        if c.is_file():
            return c.resolve()
    return None


def run_demo(demo: Path, workdir: Path) -> Tuple[int, bytes, bytes, List[str]]:
    """在 `workdir` 里跑一遍 demo ⇒ (rc, stdout 字节, stderr 字节, 产物文件名列表)。

    **cwd 故意不在仓库内** ⇒ demo 找不到仓库根 ⇒ NC 产物落在 `workdir` ⇒
    **本门禁不改源码树**。
    """
    workdir.mkdir(parents=True, exist_ok=True)
    proc = subprocess.run([str(demo)], cwd=str(workdir),
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          check=False)
    names: List[str] = []
    nc_dir = workdir / "artifacts" / "nc"
    if nc_dir.is_dir():
        names = sorted(p.name for p in nc_dir.iterdir() if p.is_file())
    return (proc.returncode, proc.stdout, proc.stderr, names)


# ── 主判据 ────────────────────────────────────────────────────────────────────
def count_xk_off_marker(raws: Sequence[bytes]) -> int:
    """统计 demo stdout 里 **XK=OFF 真标记**的命中次数（多遍合计）。"""
    marker = XK_OFF_MARKER.encode("utf-8")
    return sum(raw.count(marker) for raw in raws)


def collect(demo: Path, root: Path, build_dir: Optional[Path],
            config: str = CONFIG_XK_OFF
            ) -> Tuple[Dict[str, bytes], Dict[str, int], List[str], int, int, int]:
    """跑两遍 demo ⇒ (对象→归一化字节, 规则命中数汇总, 错误列表, rc1, rc2,
    XK=OFF 真标记命中数)。"""
    errors: List[str] = []
    merged_hits: Dict[str, int] = {"N1": 0, "N2": 0, "N3": 0, "N4": 0, "N5": 0}
    objects: Dict[str, bytes] = {}
    with tempfile.TemporaryDirectory(prefix="xn_ob_run1_") as td1, \
            tempfile.TemporaryDirectory(prefix="xn_ob_run2_") as td2:
        rc1, out1, err1, names1 = run_demo(demo, Path(td1))
        rc2, out2, err2, names2 = run_demo(demo, Path(td2))
        if rc1 != 0:
            errors.append(f"demo 第 1 遍返回 rc={rc1} ⇒ 判红"
                          f"（stderr: {err1.decode('utf-8', 'replace')[:200]}）")
        if rc2 != 0:
            errors.append(f"demo 第 2 遍返回 rc={rc2} ⇒ 判红"
                          f"（stderr: {err2.decode('utf-8', 'replace')[:200]}）")
        # ⑥ 构型自检：二进制的**实际**构型必须与 `--config` 声明的一致
        # ⇒ 否则会「拿错基线比」（假红）或「拿错产物登记」（假绿）。
        # ⚠️ 只在 demo **跑成功**时判：demo 没跑起来时，rc≠0 已经判红，
        #    再叠一条「构型不符」只会**掩盖真因**。
        marker_hits = count_xk_off_marker((out1, out2))
        if rc1 == 0 and rc2 == 0:
            actual = CONFIG_XK_OFF if marker_hits > 0 else CONFIG_XK_ON
            if actual != config:
                errors.append(
                    f"**构型不符**：声明 `--config {config}`，但 demo stdout 的 "
                    f"XK=OFF 真标记命中 {marker_hits} 次 ⇒ 该二进制**实为 "
                    f"{actual} 构型** ⇒ 判红（防「拿错基线比」）")
        # ③ 确定性：两遍的归一化结果必须逐字节相同
        n1, h1 = normalize(out1, root, build_dir)
        n2, h2 = normalize(out2, root, build_dir)
        for k in merged_hits:
            merged_hits[k] += h1[k] + h2[k]
        if n1 != n2:
            errors.append(f"**非确定性**：demo 的 stdout 跑两遍归一化后不同"
                          f"（第 1 遍 sha256={sha256(n1)[:16]}… / "
                          f"第 2 遍 sha256={sha256(n2)[:16]}…）⇒ 判红")
        else:
            objects["demo_stdout"] = n1
        if names1 != names2:
            errors.append(f"**非确定性**：两遍产出的 NC 产物集合不同"
                          f"（{names1} vs {names2}）⇒ 判红")
        for name in names1:
            if name not in names2:
                continue
            p1 = Path(td1) / "artifacts" / "nc" / name
            p2 = Path(td2) / "artifacts" / "nc" / name
            a1, _ = normalize(p1.read_bytes(), root, build_dir)
            a2, _ = normalize(p2.read_bytes(), root, build_dir)
            if a1 != a2:
                errors.append(f"**非确定性**：NC 产物 `{name}` 跑两遍归一化后不同"
                              f" ⇒ 判红")
                continue
            objects[f"nc:{name}"] = a1
        if not names1:
            errors.append(f"demo **没有产出任何 NC 产物**"
                          f"（期望在 `<临时目录>/artifacts/nc/` 下）⇒ 判红")
    return objects, merged_hits, errors, rc1, rc2, marker_hits


def check(root: Path, demo: Path, baseline_path: Path,
          build_dir: Optional[Path],
          config: str = CONFIG_XK_OFF) -> Dict[str, object]:
    """主判据 ⇒ 结果字典。"""
    violations: List[str] = []
    if not baseline_path.is_file():
        return {"violations": 1,
                "violation_list": [f"基线文件不存在：{baseline_path.as_posix()}"],
                "hits": {}, "objects": [], "baseline": [],
                "config": config, "marker_hits": 0}
    base_entries, base_errors = parse_baseline(
        baseline_path.read_text(encoding="utf-8"), baseline_path)
    violations.extend(base_errors)
    objects, hits, errors, rc1, rc2, marker_hits = collect(
        demo, root, build_dir, config)
    violations.extend(errors)
    # ④ 产物集合一致
    for ident in sorted(base_entries):
        if ident not in objects:
            violations.append(f"**产物缺失**：基线登记了 `{ident}`，本次未产出 ⇒ 判红")
    for ident in sorted(objects):
        if ident not in base_entries:
            violations.append(f"**产物漂移**：本次产出了 `{ident}`，基线未登记 ⇒ 判红")
    # ⑤ 哈希一致
    for ident in sorted(set(objects) & set(base_entries)):
        got = sha256(objects[ident])
        want = base_entries[ident]["sha256"]
        if got != want:
            violations.append(f"**哈希不符**：`{ident}` 归一化后 sha256={got}，"
                              f"基线={want} ⇒ 判红")
        else:
            want_bytes = base_entries[ident]["bytes"]
            got_bytes = str(len(objects[ident]))
            if want_bytes != got_bytes:
                violations.append(f"**字节数不符**：`{ident}` 归一化后 {got_bytes} 字节，"
                                  f"基线={want_bytes} ⇒ 判红")
    return {
        "violations": len(violations),
        "violation_list": violations,
        "hits": hits,
        "objects": [{"id": k, "sha256": sha256(v), "bytes": len(v)}
                    for k, v in sorted(objects.items())],
        "baseline": [{"id": k, "sha256": v["sha256"], "bytes": v["bytes"]}
                     for k, v in sorted(base_entries.items())],
        "demo_rc": [rc1, rc2],
        "config": config,
        "marker_hits": marker_hits,
    }


def capture(demo: Path, root: Path, build_dir: Optional[Path],
            config: str = CONFIG_XK_OFF, rnd: str = "W240",
            xk_commit: Optional[str] = None,
            xk_version: Optional[str] = None) -> Dict[str, object]:
    """采集模式：跑两遍 demo，把归一化后的哈希写成基线条目。

    ★ **构型自检同样生效**：构型与 `--config` 不符 ⇒ `errors` 非空 ⇒
      **拒绝写基线**（否则会把 XK=OFF 的产物写进 XK=ON 档 ⇒ 假绿）。
    ★ **几何内核来源登记**（`xk_commit` / `xk_version`）：写进每条目的「理由」段
      ⇒ 日后 stdout 漂移时**能判断漂移来源**（XK 变了 vs XN 自己变了）。
    """
    objects, hits, errors, rc1, rc2, marker_hits = collect(
        demo, root, build_dir, config)
    suffix = ""
    if xk_version or xk_commit:
        parts = []
        if xk_version:
            parts.append(f"XK {xk_version}")
        if xk_commit:
            parts.append(f"commit {xk_commit}")
        suffix = "；几何内核来源 " + " ".join(parts)
    config_tag = "XK=ON 构型档" if config == CONFIG_XK_ON else "XK=OFF 构型档"
    if config == CONFIG_XK_ON:
        stdout_reason = (f"demo 端到端 stdout（{config_tag}；"
                         "台账「逐字节不变」断言的判据对象）")
        nc_reason = f"demo 产出的 NC 程序（{config_tag}；G8 的被测对象）"
    else:
        # ⚠️ **XK=OFF 档沿用 rev1 的**原文**理由串**（不追加构型标签）
        #    ⇒ 工具现写出的 OFF 基线与仓库冻结的 OFF 基线**逐字节相同**
        #    （唯一残差＝表头那两行**过期**的旧路径 `tools/output_baseline.py`：
        #    那是 rev1a 搬文件到 `tools/gates/` 时留下的，**不是**本波引入）。
        stdout_reason = "demo 端到端 stdout（台账「逐字节不变」断言的判据对象）"
        nc_reason = "demo 产出的 NC 程序（G8 的被测对象）"
    entries: Dict[str, Dict[str, str]] = {}
    for ident, data in objects.items():
        entries[ident] = {
            "sha256": sha256(data),
            "bytes": str(len(data)),
            "reason": (stdout_reason if ident == "demo_stdout"
                       else nc_reason) + suffix,
            "round": rnd,
            "owner": "工具组",
        }
    return {"entries": entries, "hits": hits, "errors": errors,
            "rc": [rc1, rc2], "marker_hits": marker_hits}


def report(res: Dict[str, object], as_json: bool) -> int:
    """打印结果并返回退出码（0 = 全过；1 = 有违规）。"""
    if as_json:
        print(json.dumps(res, ensure_ascii=False, indent=2, sort_keys=True))
        return 1 if res["violations"] else 0
    print("XN · 输出逐字节基线（把「逐字节不变」接上机器检查）")
    cfg = res.get("config", "")
    hits_m = res.get("marker_hits", 0)
    rc = res.get("demo_rc", [])
    demo_ok = (len(rc) == 2 and rc[0] == 0 and rc[1] == 0)
    if demo_ok:
        actual = CONFIG_XK_OFF if hits_m > 0 else CONFIG_XK_ON
    else:
        # demo 没跑成功（或压根没跑）⇒ 「实测构型」**不可判**
        # （不许拿 0 次命中硬说它是 xk-on）
        actual = "不可判（demo 未运行/未跑成功）"
    print(f"  构型：声明 {cfg} · 实测 {actual} · "
          f"XK=OFF 真标记命中 {hits_m} 次（demo 跑两遍的合计）")
    for o in res.get("objects", []):
        print(f"    - {o['id']:<32s} sha256={o['sha256'][:16]}… {o['bytes']} B")
    hits = res.get("hits", {})
    if hits:
        print("  归一化命中次数：" +
              " · ".join(f"{k}={v}" for k, v in sorted(hits.items())))
    if res["violations"]:
        print(f"  ✗ 违规：{res['violations']} 条")
        for v in res["violation_list"]:
            print(f"    - {v}")
    else:
        print("  ✓ 违规：0 条 ⇒ 归一化后产物与基线逐字节一致")
    print(f"  合计违规：{res['violations']} 条 ⇒ "
          f"{'红' if res['violations'] else '绿'}")
    return 1 if res["violations"] else 0


# ── selftest（判据自测：合成正反例，不碰主树）────────────────────────────────
#: 合成 demo：一个假 xn_demo（打印固定内容 + 写两个 NC 产物）。
#: ★ **真标记**（rev2）：假 demo 默认打印 `XK_OFF_MARKER` ⇒ 模拟 **XK=OFF**
#:   二进制；`FAKE_DEMO_MODE=xkon` 时不打印 ⇒ 模拟 **XK=ON** 二进制。
#:   ⇒ 构型自检（判据⑥）在自测里**两侧都有样本**（不会恒红、也不会恒绿）。
FAKE_DEMO = """\
#!/usr/bin/env python3
import os
import sys
mode = os.environ.get("FAKE_DEMO_MODE", "stable")
out = sys.argv[1] if len(sys.argv) > 1 else ""
d = os.path.join(out, "artifacts", "nc")
os.makedirs(d, exist_ok=True)
body = "O0001\\nG90\\n"
if mode == "drift":
    body = "O0002\\nG91\\n"
if mode == "nondet":
    body = "O0001\\nG90\\n" if int(os.environ.get("FAKE_DEMO_N", "0")) % 2 == 0 \\
        else "O0003\\nG92\\n"
# ⚠️ 一律走 sys.stdout.buffer：stdout 的**文本**编码随 locale 变
#    （WSL 的 POSIX locale 下非 ASCII 会 UnicodeEncodeError）⇒ 字节不可复现。
#    真实 demo 是 C++ 直接写字节 ⇒ 行为一致。
sys.stdout.buffer.write(("demo stdout " + body).encode("utf-8"))
if mode != "xkon":
    # 模拟 XK=OFF 二进制的**真标记**（xkon 模式不打印 ⇒ 模拟 XK=ON）
    sys.stdout.buffer.write(("      __MARKER__\\n").encode("utf-8"))
if mode != "nonc":
    open(os.path.join(d, "a.nc"), "wb").write(body.encode())
    open(os.path.join(d, "b.nc"), "wb").write(b"NC-B\\n")
"""

SELFTEST_BASELINE = """\
# selftest 基线
OUTPUT | demo_stdout | {s_out} | {b_out} | 理由 | W240 | 测试
OUTPUT | nc:a.nc | {s_a} | {b_a} | 理由 | W240 | 测试
OUTPUT | nc:b.nc | {s_b} | {b_b} | 理由 | W240 | 测试
"""


def _fake_demo_text() -> str:
    """假 demo 的脚本文本（把真标记占位符替换成实际标记串）。"""
    return FAKE_DEMO.replace("__MARKER__", XK_OFF_MARKER)


def _make_fake_demo(base: Path, mode: str = "stable") -> Path:
    """造一个假 demo ⇒ 路径。"""
    base.mkdir(parents=True, exist_ok=True)
    p = base / "xn_demo_fake"
    p.write_text(_fake_demo_text(), encoding="utf-8")
    os.chmod(p, 0o755)
    return p


def selftest() -> int:
    """用合成正反例钉住六条判据与五条归一化规则的两侧行为。

    **必须两侧都钉**：判据退化（放宽成"永远绿"）与判据过紧（把合法变化判红）
    都是「门禁绿」或「门禁永远红」⇒ 都表现为**无人喊疼**。
    ★ rev2 追加**第 ⑧ 组阳性对照**：三条**注入**（篡改基线 sha256／构型错配／
      demo 不产 NC），每条都要求「注入前绿 → 注入后红 → 复原后绿」。
    """
    bad = 0

    def chk(name: str, cond: bool, detail: str = "") -> None:
        nonlocal bad
        if cond:
            print(f"  selftest OK    {name}")
        else:
            print(f"  selftest FAILED {name}：{detail}")
            bad += 1

    with tempfile.TemporaryDirectory(prefix="xn_ob_st_") as td:
        base = Path(td)

        # ① 正例：产物与基线一致 ⇒ 绿
        demo = _make_fake_demo(base / "bin")
        cap = capture(demo, base, None)
        chk("① 采集模式：无错误且拿到 3 个对象（正例）",
            not cap["errors"] and len(cap["entries"]) == 3,
            f"errors={cap['errors']} entries={sorted(cap['entries'])}")
        bl = base / "baseline.txt"
        bl.write_text(format_baseline(cap["entries"]), encoding="utf-8")
        res_ok = check(base, demo, bl, None)
        chk("① 产物与基线一致 ⇒ 绿（正例）",
            res_ok["violations"] == 0,
            f"实得 {res_ok['violations']} 条违规：{res_ok['violation_list']}")

        # ② demo 输出漂移 ⇒ 红
        os.environ["FAKE_DEMO_MODE"] = "drift"
        res_drift = check(base, demo, bl, None)
        chk("② demo 输出漂移 ⇒ 红（反例）",
            res_drift["violations"] > 0
            and any("哈希不符" in v for v in res_drift["violation_list"]),
            f"实得 {res_drift['violations']} 条违规：{res_drift['violation_list']}")
        os.environ["FAKE_DEMO_MODE"] = "stable"

        # ③ 产物缺失（demo 不写 b.nc）⇒ 红
        fa = _fake_demo_text().replace(
            'open(os.path.join(d, "b.nc"), "wb").write(b"NC-B\\n")',
            'pass  # 不写 b.nc')
        p = base / "bin" / "xn_demo_missing"
        p.write_text(fa, encoding="utf-8")
        os.chmod(p, 0o755)
        res_missing = check(base, p, bl, None)
        chk("③ 产物缺失 ⇒ 红（反例）",
            res_missing["violations"] > 0
            and any("产物缺失" in v for v in res_missing["violation_list"]),
            f"实得 {res_missing['violations']} 条违规：{res_missing['violation_list']}")

        # ④ 非确定性（同一产物两遍不同）⇒ 红
        fn = _fake_demo_text().replace(
            'body = "O0001\\nG90\\n"',
            'body = "O0001\\nG90\\n" if int(os.environ.get("FAKE_DEMO_N","0")) % 2 == 0 '
            'else "O0003\\nG92\\n"')
        p2 = base / "bin" / "xn_demo_nondet"
        p2.write_text(fn, encoding="utf-8")
        os.chmod(p2, 0o755)
        os.environ["FAKE_DEMO_N"] = "0"
        # 让两遍看到不同的 N：采集函数内部跑两遍 ⇒ 用一次性计数器模拟
        seq = {"n": 0}
        orig_run = run_demo

        def counting_run(demo_path: Path, workdir: Path):  # type: ignore[no-untyped-def]
            seq["n"] += 1
            os.environ["FAKE_DEMO_N"] = str(seq["n"])
            return orig_run(demo_path, workdir)

        globals()["run_demo"] = counting_run
        try:
            res_nondet = check(base, p2, bl, None)
        finally:
            globals()["run_demo"] = orig_run
            os.environ.pop("FAKE_DEMO_N", None)
        chk("④ 非确定性（两遍哈希不同）⇒ 红（反例）",
            res_nondet["violations"] > 0
            and any("非确定性" in v for v in res_nondet["violation_list"]),
            f"实得 {res_nondet['violations']} 条违规：{res_nondet['violation_list']}")

        # ⑤ 基线多登记一个对象 ⇒ 红
        bl2 = base / "baseline_extra.txt"
        extra = format_baseline(cap["entries"]) + (
            "OUTPUT | nc:ghost.nc | " + "0" * 64 + " | 10 | 理由 | W240 | 测试\n")
        bl2.write_text(extra, encoding="utf-8")
        res_extra = check(base, demo, bl2, None)
        chk("⑤ 基线登记了不存在的产物 ⇒ 红（反例）",
            res_extra["violations"] > 0
            and any("产物缺失" in v for v in res_extra["violation_list"]),
            f"实得 {res_extra['violations']} 条违规：{res_extra['violation_list']}")

        # ⑥ 五条归一化规则**逐条可证活**（否则它们就是死规则 —— P5 的教训）
        root_b = str(base).encode("utf-8")
        n1, h1 = normalize(b"a\r\nb\r\n", base, None)
        chk("⑥ N1 CRLF→LF 会命中（反例：规则是活的）",
            h1["N1"] == 2 and n1 == b"a\nb\n",
            f"命中 {h1['N1']} 次，结果 {n1!r}")
        n2, h2 = normalize(b"path=" + root_b + b"/x", base, None)
        chk("⑥ N2 仓库根路径会命中（反例：规则是活的）",
            h2["N2"] == 1 and b"<ROOT>" in n2,
            f"命中 {h2['N2']} 次，结果 {n2!r}")
        bdir = base / "bd"
        n3, h3 = normalize(b"path=" + str(bdir).encode("utf-8") + b"/x", base, bdir)
        chk("⑥ N3 构建目录路径会命中（反例：规则是活的）",
            h3["N3"] == 1 and b"<BUILD>" in n3,
            f"命中 {h3['N3']} 次，结果 {n3!r}")
        n4, h4 = normalize(b"t=2026-10-23T01:23:45Z end", base, None)
        chk("⑥ N4 ISO 时间戳会命中（反例：规则是活的）",
            h4["N4"] == 1 and b"<TS>" in n4,
            f"命中 {h4['N4']} 次，结果 {n4!r}")
        n5, h5 = normalize(b"d=2026-10-23 end", base, None)
        chk("⑥ N5 纯日期会命中（反例：规则是活的）",
            h5["N5"] == 1 and b"<DATE>" in n5,
            f"命中 {h5['N5']} 次，结果 {n5!r}")

        # ⑦ 归一化**不会**吃掉真实数值（形状不重叠）
        n6, h6 = normalize(b"X-10.000 Y-8.000 Z8.000 F800 S3000", base, None)
        chk("⑦ 归一化不吃掉真实数值（反例）",
            n6 == b"X-10.000 Y-8.000 Z8.000 F800 S3000"
            and sum(h6.values()) == 0,
            f"结果 {n6!r} 命中 {h6}")

        # ⑧ **阳性对照（rev2 / W256）**：三条注入，每条都必须**真的转红**，
        #    且**复原**后回到绿。
        #    ⚠️ **参照物不能是被对照逻辑自己跳过的对象**：注入样本与参照样本
        #       都取**判据真正走过**的样本（demo 真跑、产物真比对、真标记真命中）
        #       ⇒ 不拿「已跳过/已裁决」的对象当参照。
        #    ⚠️ 改判据后**必须重跑**本组（判别力可能已变）。
        good_text = bl.read_text(encoding="utf-8")

        # ⑧-1 篡改基线里的 sha256 ⇒ 必须报「哈希不符」
        ref1 = check(base, demo, bl, None, CONFIG_XK_OFF)
        chk("⑧-1 注入前：原基线 ⇒ 绿（参照）",
            ref1["violations"] == 0,
            f"实得 {ref1['violations']} 条违规：{ref1['violation_list']}")
        orig_sha = cap["entries"]["demo_stdout"]["sha256"]
        fake_sha = "0" * 64 if orig_sha != "0" * 64 else "1" * 64
        bl.write_text(good_text.replace(orig_sha, fake_sha), encoding="utf-8")
        res_t = check(base, demo, bl, None, CONFIG_XK_OFF)
        chk("⑧-1 注入后：篡改基线 sha256 ⇒ 红（反例）",
            res_t["violations"] > 0
            and any("哈希不符" in v for v in res_t["violation_list"]),
            f"实得 {res_t['violations']} 条违规：{res_t['violation_list']}")
        bl.write_text(good_text, encoding="utf-8")
        back1 = check(base, demo, bl, None, CONFIG_XK_OFF)
        chk("⑧-1 复原后：回到绿",
            back1["violations"] == 0,
            f"实得 {back1['violations']} 条违规：{back1['violation_list']}")

        # ⑧-2 构型自检：XK=OFF 的二进制却声明 `--config xk-on` ⇒ 必须报「构型不符」
        ref2 = check(base, demo, bl, None, CONFIG_XK_OFF)
        chk("⑧-2 注入前：XK=OFF 假 demo 声明 xk-off ⇒ 绿（参照）",
            ref2["violations"] == 0,
            f"实得 {ref2['violations']} 条违规：{ref2['violation_list']}")
        res_c = check(base, demo, bl, None, CONFIG_XK_ON)
        chk("⑧-2 注入后：XK=OFF 二进制声明 xk-on ⇒ 红（构型自检生效）",
            res_c["violations"] > 0
            and any("构型不符" in v for v in res_c["violation_list"]),
            f"实得 {res_c['violations']} 条违规：{res_c['violation_list']}")
        back2 = check(base, demo, bl, None, CONFIG_XK_OFF)
        chk("⑧-2 复原后：回到绿",
            back2["violations"] == 0,
            f"实得 {back2['violations']} 条违规：{back2['violation_list']}")
        #  ⑧-2 另侧：XK=ON 假 demo（**无**真标记）声明 xk-on + **它自己的**基线
        #        ⇒ 绿 ⇒ 证明构型自检**非恒红**（不是「一律判红」骗人）。
        os.environ["FAKE_DEMO_MODE"] = "xkon"
        cap_on = capture(demo, base, None, CONFIG_XK_ON)
        bl_on = base / "baseline_xkon.txt"
        bl_on.write_text(format_baseline(cap_on["entries"], CONFIG_XK_ON),
                         encoding="utf-8")
        res_on = check(base, demo, bl_on, None, CONFIG_XK_ON)
        chk("⑧-2 另侧：XK=ON 假 demo 声明 xk-on ⇒ 绿（构型自检非恒红）",
            res_on["violations"] == 0,
            f"实得 {res_on['violations']} 条违规：{res_on['violation_list']}")
        res_on_off = check(base, demo, bl_on, None, CONFIG_XK_OFF)
        chk("⑧-2 另侧：XK=ON 假 demo 声明 xk-off ⇒ 红（构型自检生效）",
            res_on_off["violations"] > 0
            and any("构型不符" in v for v in res_on_off["violation_list"]),
            f"实得 {res_on_off['violations']} 条违规："
            f"{res_on_off['violation_list']}")
        os.environ["FAKE_DEMO_MODE"] = "stable"

        # ⑧-3 demo 不产 NC ⇒ 必须报「产物缺失」
        ref3 = check(base, demo, bl, None, CONFIG_XK_OFF)
        chk("⑧-3 注入前：正常假 demo（有 NC）⇒ 绿（参照）",
            ref3["violations"] == 0,
            f"实得 {ref3['violations']} 条违规：{ref3['violation_list']}")
        os.environ["FAKE_DEMO_MODE"] = "nonc"
        res_nc = check(base, demo, bl, None, CONFIG_XK_OFF)
        chk("⑧-3 注入后：demo 不产 NC ⇒ 红（产物缺失）",
            res_nc["violations"] > 0
            and any("产物缺失" in v for v in res_nc["violation_list"]),
            f"实得 {res_nc['violations']} 条违规：{res_nc['violation_list']}")
        os.environ["FAKE_DEMO_MODE"] = "stable"
        back3 = check(base, demo, bl, None, CONFIG_XK_OFF)
        chk("⑧-3 复原后：回到绿",
            back3["violations"] == 0,
            f"实得 {back3['violations']} 条违规：{back3['violation_list']}")

    if bad:
        print(f"selftest FAILED: {bad} 项失败")
        return 1
    print("selftest OK: 输出基线判据 7 组正反例 + 5 条归一化规则逐条可证活 + "
          "构型阳性对照 3 条注入（注入前绿/注入后红/复原后绿），全部命中预期")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="输出逐字节基线：跑 xn_demo，归一化后与冻结基线比对")
    ap.add_argument("--root", default=str(ROOT), help="源码根（默认仓库根）")
    ap.add_argument("--demo", default=None,
                    help="xn_demo 可执行文件路径（默认在 <root>/build[/<构型>]/bin 下找）")
    ap.add_argument("--baseline", default=None,
                    help="基线文件路径（默认按 --config 取本工具同目录的对应档位）")
    ap.add_argument("--config", choices=list(CONFIGS), default=CONFIG_XK_OFF,
                    help="**声明**本次二进制的构型（xk-off / xk-on）；"
                         "由构建系统显式传入，门禁不猜；与实测构型不符即判红")
    ap.add_argument("--round", default="W240",
                    help="基线条目的「轮次」字段（采集模式用）")
    ap.add_argument("--xk-commit", default=None,
                    help="采集时几何内核的 commit id（写进条目「理由」段，"
                         "便于日后判断漂移来源）")
    ap.add_argument("--xk-version", default=None,
                    help="采集时几何内核的版本号（写进条目「理由」段）")
    ap.add_argument("--write-baseline", default=None,
                    help="采集模式：把本次的归一化哈希写成基线文件")
    ap.add_argument("--json", action="store_true", help="以 JSON 输出结果")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑合成正反例自测（临时目录，不碰主树）")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    root = Path(args.root).resolve()
    config = args.config
    baseline_path = (Path(args.baseline) if args.baseline
                     else TOOL_DIR / BASELINE_FILES[config])
    demo = find_demo(root, args.demo)
    if demo is None:
        print(f"ERROR: 找不到 xn_demo（已查：--demo / $XN_DEMO / "
              f"{root.as_posix()}/build/bin/xn_demo / "
              f"{root.as_posix()}/build/*/bin/xn_demo）"
              f" ⇒ **判红**（绝不静默跳过：静默跳过＝另一个「门禁不见了」的洞）",
              file=sys.stderr)
        return 1
    build_dir = demo.parent.parent

    if args.write_baseline:
        cap = capture(demo, root, build_dir, config, args.round,
                      args.xk_commit, args.xk_version)
        if cap["errors"]:
            for e in cap["errors"]:
                print(f"ERROR: {e}", file=sys.stderr)
            print("⇒ **拒绝写基线**（构型自检/判据不过 ⇒ 写出来的基线是假的）",
                  file=sys.stderr)
            return 1
        out_path = Path(args.write_baseline).resolve()
        out_path.write_text(format_baseline(cap["entries"], config),
                            encoding="utf-8")
        print(f"已写出基线：{out_path.as_posix()}")
        print(f"  构型：声明 {config} · XK=OFF 真标记命中 "
              f"{cap['marker_hits']} 次")
        for ident, e in sorted(cap["entries"].items()):
            print(f"    - {ident:<32s} sha256={e['sha256']} {e['bytes']} B")
        print("  归一化命中次数：" +
              " · ".join(f"{k}={v}" for k, v in sorted(cap["hits"].items())))
        return 0

    res = check(root, demo, baseline_path, build_dir, config)
    res["demo"] = demo.as_posix()
    res["baseline_path"] = baseline_path.as_posix()
    return report(res, args.json)


if __name__ == "__main__":
    sys.exit(main())
