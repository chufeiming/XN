#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   ledger_refs.py
 *  模块:   tools（工程工具） / ledger_refs（台账引用体检）
 *  职责:   体检跨组裁决台账里的「文件:行号」引用、「已清零」类计数断言与硬证据零命中
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么必须有**：设计资料是活文档，事实源是跨组裁决台账
 *      `txt/XN/23_项目决策记录.md`。台账里大量引用源码的「文件:行号」，而这类引用
 *      会随代码演进而**静默失效**——读者按台账去翻代码，翻到的是别的东西，
 *      **没有任何报错**（台账 D-259 就是一次「行号引用批量订正」的实录）。
 *      另一类腐烂是「N 处已清零 / 零违规 / 逐字节不变」这类**人工声称**：它们把
 *      「已清零」写成硬证据，却往往**全仓只有台账自己命中** ⇒ 没有任何机器检查
 *      守着它（W240 的 `tools/gates/output_baseline.py` 就是把「逐字节不变」
 *      接上机器检查的样板）。
 *
 *      **本工具的定位是「报告漂移」，不是「判红」**：台账里的数字**会随开发漂移**
 *      （那是活文档的正常形态，不是缺陷）⇒ 默认只报告并给出实测值；`--strict`
 *      才把发现变成非零退出码 ⇒ **是否接成门禁、用哪种语义，由负责人裁定**
 *      （见 W264 交付报告 §⑦）。
 *
 *      **行号基准 = LF 计数（1 起）**：台账里的行号是编辑器 / `grep -n` 口径 ⇒ 本
 *      工具按 `\n` 切分统计行数，**不用** `str.splitlines()`（后者还会在 U+2028 /
 *      0x0c 等处多切 ⇒ 行号基准会漂，实测本仓台账两者相差 1 行）。
 *
 *      **解析阶梯（无手写豁免名单）**：仓库相对路径 → 仓根相对（`/src/...`）→
 *      裸文件名（全仓唯一）⇒ 三级皆落空即「悬空」。含目录层级却落空的
 *      （如 `XK/CMakeLists.txt`，指向**仓外**工程）**判悬空而不按文件名兜底**：
 *      兜底会把它错指到本仓的同名文件 ⇒ 制造假绿。大小写不符单列一类
 *      （Windows 上文件系统不敏感，Linux 上敏感 ⇒ 值得单独看）。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/json/os/re/subprocess/sys/tempfile）
 *  导出:   CLI：ledger_refs.py [--root <源码根>] [--ledger <台账路径>]
 *                   [--scan-all] [--mode refs|claims|zero|all] [--top N]
 *                   [--recipes] [--recheck-gates] [--baseline <基线文件>]
 *                   [--write-baseline <文件>] [--baseline-round <轮次>]
 *                   [--baseline-owner <负责人>] [--json] [--strict]
 *                   [--selftest]
 *          CLI：ledger_refs.py --gate [--gate-baseline <门禁基线文件>]
 *          CLI：ledger_refs.py --write-gate-baseline [--gate-baseline <文件>]
 *          CLI：ledger_refs.py --gate-selftest
 *  不变量: 判定模式只读仓库（判定模式不改仓库任何文件；复算产物只落系统临时
 *          目录）；引用行号一律 1 起、行数一律按 LF 计数；
 *          悬空 / 越界 / 歧义 / 大小写不符**分列**报告（不合并成「一处失效」）；
 *          计数断言只在「作用域 + 模式 + 期望值」三者**唯一可配对**、且台账
 *          **自己把计数绑到检索上**时才判成败，否则报「不可判定」（不猜语义）；
 *          存量基线**只减不增**（未被命中的条目判红），且基线由工具自举生成
 *          ── 门禁模式（`--gate`）另立一条不变量链（**rev2 口径零变化**）──
 *          ① **只判引用类**失效（不判计数断言漂移与零命中自检）；
 *          ② **新增失效 ⇒ rc=1**（产品缺陷档），且**点名**（定位串 + 台账行号）；
 *          ③ **基线过期（陈旧项）⇒ rc=1** 并提示重采（**不自动清掉**：
 *             判定模式改仓库会违反「只读」不变量，且静默清掉会掩盖
 *             「基线已过期」这一事实）；
 *          ④ **基线缺失 / 前置未就绪 ⇒ rc=3**（环境档；ctest 侧显式 SKIPPED，
 *             **绝不**静默假绿）；
 *          ⑤ 门禁基线**由工具自举生成**（`--write-gate-baseline`）⇒ 不得手写；
 *          ⑥ 定位串用**内容**（路径:行号）不用台账行号 ⇒ 台账整体位移不失效。
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev3  （W285）**接成门禁**（新增 `--gate` / `--write-gate-baseline`
 *                   / `--gate-selftest`）：语义＝「**存量基线 ＋ strict**」——
 *                   台账现存 **27 条**去重失效引用 ⇒ 直接判红等于**当天即红**
 *                   ⇒ 故引入**门禁基线**（`docs/LEDGER/ledger-refs-baseline.txt`，
 *                   **工具自举生成**，不得手写）：基线内的存量失效**不判红但要
 *                   打印**（让人知道还欠多少），**新增**失效 ⇒ rc=1 且**点名**。
 *                   ★ **退出码分两档**：rc=1＝产品缺陷（新增失效 / 基线过期 /
 *                   基线格式问题）；rc=3＝环境或前置未就绪（基线缺失 / 台账缺失）
 *                   ⇒ ctest 侧配 `SKIP_RETURN_CODE 3` ⇒ **显式 SKIPPED（非零）**，
 *                   绝不静默假绿（纪律：`cmake/XNGates.cmake:8-9`）。
 *                   ★ **rev2 的 `--strict` / `--baseline` 语义逐字未动**（门禁另立
 *                   一套基线路径 ⇒ 不混用 ⇒ 既有行为零削弱）。
 *      2026-10-23  rev2  补**存量基线机制**（`--baseline` / `--write-baseline`）：
 *                   台账现存 44 项腐烂 ⇒ 若直接接成门禁则**当天即红** ⇒ 需一个
 *                   「只对新增判红」的存量登记机制。纪律三条：① 基线由**工具自举
 *                   生成**（不得手写 ⇒ 手写遮羞布会掩盖真问题）；② **存量只减
 *                   不增**（未被命中的条目判红 ⇒ 台账订正后必须删条目）；
 *                   ③ 定位串用**内容**（不是台账行号）当键 ⇒ 台账行号位移不会
 *                   让基线整体失配。
 *      2026-10-23  rev1  初版（W264：台账引用体检）。模式 1 引用有效性（越界 /
 *                   路径错位 / 文件缺失 / 歧义）、模式 2 计数断言复算（A 类 grep
 *                   计数 / B 类门禁基线）、模式 3 零命中自检（哈希硬证据 +
 *                   「不存在」断言）、引用热点反查（前 30 位）；`--selftest`
 *                   阳性对照三类注入 + 阴性对照。
 *============================================================================*/
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
from typing import Optional, Sequence

# ── 常量 ──────────────────────────────────────────────────────────────────────

DEFAULT_LEDGER = "txt/XN/23_项目决策记录.md"
TITLE_MARK = "XN — 工业级 CAM 加工引擎"

#: 目录名级排除（与 plancheck.py 同口径）。
SKIP_DIR_NAMES = (".git", "__pycache__", "build", "out", "cmake-build-debug")

#: 参与文本扫描的扩展名（其余文件只登记路径，不读内容）。
TEXT_EXT = frozenset({
    ".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".inc", ".in",
    ".cmake", ".py", ".sh", ".bat", ".ps1", ".md", ".txt", ".json", ".yml",
    ".yaml", ".cfg", ".ini", ".toml", ".xml", ".csv", ".dat", ".lua", ".mk",
    ".am", ".ac", ".rc", ".proto", ".idl", ".def", ".sql", ".csv",
})

#: 引用可指向的文件扩展名（决定「什么算一个引用」）。
REF_EXT = ("cpp", "h", "hpp", "hh", "inc", "c", "cc", "cxx", "cmake", "py",
           "md", "txt", "json", "yml", "yaml", "cfg", "ini", "sh", "bat",
           "ps1", "xml", "csv", "dat", "lua", "toml", "mk", "am", "ac", "rc",
           "proto", "idl", "def", "in")

#: 单文件最大读取字节数（超限只登记路径，不读内容 ⇒ 防爆内存）。
MAX_TEXT_BYTES = 8 * 1024 * 1024

#: 引用抽取：路径片段里**允许中文**（台账引用 `txt/XN/23_项目决策记录.md` 这类
#: 中文文件名）⇒ 故不能用 ASCII 字符类。排除的是空白与成对标点。
_PATH_STOP = " \t\r\n`'\"“”()（）[]{}[]<>《》「」『』,，。、；;：:!！?？*＊=＝~～"
RE_REF = re.compile(
    r"(?P<path>[^" + re.escape(_PATH_STOP) + r"]{2,240}?"
    r"\.(?:" + "|".join(REF_EXT) + r"))"
    r"(?P<sep>[:：])(?P<line>\d{1,7})")

#: 作用域（目录 / 文件 / 通配）：含至少一个 `/`。
RE_SCOPE = re.compile(r"[A-Za-z0-9_.\-一-鿿]+(?:/[A-Za-z0-9_.\-*一-鿿]*)+/?"
                      r"(?:\*\*)?(?:/[A-Za-z0-9_.\-*一-鿿]*)*")

#: 字面量（反引号 / 双引号 / 单引号）：模式候选与「不存在」断言的载体。
#: ⚠️ **必须分三趟抽**：反引号跨度里**嵌套**着双引号（`grep -rn "引擎默认" include/`）
#: ⇒ 单趟交替匹配会先吃掉整个反引号跨度 ⇒ 里面的双引号字面量永远抽不到。
RE_LITERAL = re.compile(r"`([^`\n]+)`")
RE_LITERAL_DQ = re.compile(r'"([^"\n]+)"')
RE_LITERAL_SQ = re.compile(r"'([^'\n]+)'")

#: 计数表达式的「数字 + 量词」形态。
RE_COUNT_UNIT = re.compile(r"(\d+)\s*(处|条|个|次|项|张|枚|命中)")

#: 计数表达式的「零」形态：`零` 或**独立**的 `0`。
#: ⚠️ 必须挡掉数字内部与标识符内部的 0（`C++20` 的 0、`X0` 的 0）——否则
#: 「20 个版本」这类词会把 0 当成一个计数候选 ⇒ 配对错乱 ⇒ 假漂移。
RE_COUNT_ZERO = re.compile(r"零|(?<![0-9A-Za-z._])0(?![0-9A-Za-z._])")

#: 证据标记：台账**自己**把计数绑到检索上 ⇒ 该计数才是「grep 实测值」。
#: ⚠️ 缺这一层判据就会把「12 个 suite 全是 nullptr」这种**语义未绑定**的
#: 计数当成 grep 计数复算 ⇒ 报出 38 ≠ 12 的**假漂移**（N 处指的是实体数，
#: 不是命中行数）⇒ 故**绑定不了就不判**。
RE_MARKER = re.compile(r"grep|\brg\b|wc\s+-l|命中|搜索|检索")

#: 作用域附近的扩展名限定（`12 个 .cpp` / `13 头` ⇒ 只数 .cpp / .h）。
RE_EXT_HINT = re.compile(r"\.([A-Za-z0-9]{1,6})\b|(\d+)\s*(?:个|头|份)\s*"
                         r"\.?([A-Za-z0-9]{1,6})\b")

#: 「不存在 / 零命中」断言的语境标记。
RE_ABSENCE = re.compile(r"零命中|零处|不存在|不存在于|无任何|全部消失|0\s*命中"
                         r"|没有命中|查无|未见|代码里没有|全仓没有|全篇没有|均没有")

#: 「不存在」断言里的**文档级作用域**提示（`03 篇` / `11 篇` …）⇒ 该断言可能
#: 只针对某篇设计文件 ⇒ 全仓命中不等于它失真（工具不做文档级作用域判定 ⇒
#: 只提示，不改判）。
RE_DOC_SCOPE = re.compile(r"\d{1,2}\s*篇")

#: 硬证据哈希：完整十六进制串，或被省略号掐头的缩写形。
RE_SHA_FULL = re.compile(r"(?<![0-9a-f])([0-9a-f]{12,64})(?![0-9a-f])")
RE_SHA_ABBR = re.compile(r"([0-9a-f]{6,12})[….]{1,3}([0-9a-f]{4,12})")

#: 哈希语境：只有这些词附近的十六进制串才当硬证据（否则文件摘要会误判）。
RE_SHA_CTX = re.compile(r"sha256|sha-256|哈希|摘要|指纹|checksum|digest")

#: 「大致 / 约」：该计数是近似声称 ⇒ 漂移只提示不判硬错。
RE_APPROX = re.compile(r"约|大概|左右|上下|approximately|roughly")

#: 门禁脚本的复算配方（**可审计的复算配方表**，不是豁免名单）：台账声称的
#: 门禁基线数字要在当前树上复算 ⇒ 必须知道每个脚本怎么跑。配方表在
#: `--recipes` 里全量打印，便于审计与扩充。
GATE_RECIPES: dict[str, list[str]] = {
    "depscan.py": ["--root", "{root}"],
    "plancheck.py": ["--root", "{root}"],
    "lint.py": ["--root", "{root}"],
    "ghostapi.py": ["--root", "{root}"],
    "deadopts.py": ["--root", "{root}"],
    "contract_check.py": ["--root", "{root}"],
    "gates/gatereg.py": ["--root", "{root}"],
}

#: 门禁输出里「违规 / 问题」计数的抽取形态（各脚本汇总行的实测口径）。
RE_GATE_COUNT_SUM = re.compile(r"合计\s*(\d+)\s*项")
RE_GATE_COUNT_PASS = re.compile(r"(?:PASS|FAIL)\s*[：:]\s*(\d+)\s*违规")

#: 台账里提到门禁脚本时用的名字（行内出现的 `xxx.py`）。
RE_TOOL_NAME = re.compile(r"\b([A-Za-z0-9_]+\.py)\b")


# ── 仓库索引 ──────────────────────────────────────────────────────────────────

def is_build_dir(path: str) -> bool:
    """含 `CMakeCache.txt` 即是 CMake 二进制目录（按内容判，不按名字）。"""
    return os.path.isfile(os.path.join(path, "CMakeCache.txt"))


def count_lf_lines(raw: bytes) -> int:
    """按 **LF** 计行数（编辑器 / `grep -n` / `wc -l` 口径）。

    末尾无换行的文件多算一行；空文件算 0 行。
    """
    if not raw:
        return 0
    n = raw.count(b"\n")
    if not raw.endswith(b"\n"):
        n += 1
    return n


class RepoIndex:
    """仓库文件索引：相对路径 → 绝对路径 / 行数 / 文本 / 同名索引。"""

    def __init__(self, root: str) -> None:
        self.root = os.path.abspath(root)
        self.abs_of: dict[str, str] = {}
        self.lines_of: dict[str, int] = {}
        self.text_of: dict[str, str] = {}
        self.by_base: dict[str, list[str]] = {}
        self.by_lower: dict[str, list[str]] = {}
        self.top_dirs: set[str] = set()
        self._build()

    def _build(self) -> None:
        for dirpath, dirs, files in os.walk(self.root):
            dirs[:] = [d for d in sorted(dirs)
                       if d not in SKIP_DIR_NAMES
                       and not is_build_dir(os.path.join(dirpath, d))]
            for name in sorted(files):
                full = os.path.join(dirpath, name)
                rel = os.path.relpath(full, self.root).replace(os.sep, "/")
                self.abs_of[rel] = full
                self.by_base.setdefault(name, []).append(rel)
                self.by_lower.setdefault(rel.lower(), []).append(rel)
                self.top_dirs.add(rel.split("/", 1)[0])
                if os.path.splitext(rel)[1].lower() not in TEXT_EXT:
                    continue
                try:
                    if os.path.getsize(full) > MAX_TEXT_BYTES:
                        continue
                    with open(full, "rb") as f:
                        raw = f.read()
                except OSError:
                    continue
                self.lines_of[rel] = count_lf_lines(raw)
                self.text_of[rel] = raw.decode("utf-8", errors="replace")

    def text_lines(self, rel: str) -> list[str]:
        """按 LF 切分的内容行（0 起；第 N 行 ⇒ text_lines()[N-1]）。"""
        return self.text_of.get(rel, "").split("\n")

    def file_class(self, rel: str) -> str:
        """文件类别（用于「这条断言有没有机器面守着」的判定）。"""
        top = rel.split("/", 1)[0]
        return {
            "tests": "test", "tools": "tool", "src": "src", "include": "inc",
            "cmake": "cmake", "demo": "demo", "txt": "doc", "docs": "doc",
        }.get(top, "other")


# ── 模式 1：引用有效性 ────────────────────────────────────────────────────────

def extract_refs(lines: Sequence[str]) -> list[dict]:
    """抽出全部「路径:行号」引用（路径可含中文；行号 1 起）。"""
    out: list[dict] = []
    for i, ln in enumerate(lines, 1):
        for m in RE_REF.finditer(ln):
            out.append({"ledger_line": i, "raw": m.group(0),
                        "path": m.group("path"), "line": int(m.group("line"))})
    return out


def resolve_ref(raw_path: str, index: RepoIndex) -> tuple[Optional[str], str, list[str]]:
    """解析引用路径 ⇒ (仓库相对路径 | None, 判定, 候选列表)。

    判定取值：`exact` / `basename` / `case` / `dangling` / `ambiguous` / `empty`。
    """
    p = raw_path.replace("\\", "/").strip().strip("`\"'").strip()
    while p.startswith("./"):
        p = p[2:]
    if p.startswith("/"):
        p = p[1:]                      # 仓根相对（`/src/Post/NcWriter.cpp`）
    if not p:
        return None, "empty", []
    if p in index.abs_of:
        return p, "exact", [p]
    low = index.by_lower.get(p.lower(), [])
    if len(low) == 1:
        return None, "case", low
    if len(low) > 1:
        return None, "ambiguous", low
    base = p.rsplit("/", 1)[-1]
    cands = index.by_base.get(base, [])
    if "/" in p:
        # 含目录层级却解析不到 ⇒ **不按文件名兜底**（兜底会错指到本仓同名文件
        # ⇒ 制造假绿）⇒ 但要报出「同名文件在别处」⇒ 台账路径可**批量订正**。
        if len(cands) == 1:
            return None, "path_mismatch", cands
        if len(cands) > 1:
            return None, "ambiguous", cands
        return None, "missing_file", []
    if len(cands) == 1:
        return cands[0], "basename", cands
    if len(cands) > 1:
        return None, "ambiguous", cands
    return None, "missing_file", []


def dangling_hint(path: str, index: RepoIndex) -> str:
    """悬空引用的归因提示：仓外子树 / 被忽略的构建产物 / 本仓顶层下丢失。"""
    p = path.replace("\\", "/").lstrip("./").lstrip("/")
    first = p.split("/", 1)[0]
    if first in SKIP_DIR_NAMES:
        return "首段是被排除的目录（构建产物 / 版本库元数据）⇒ 引用不可复现"
    if first in index.top_dirs:
        return "首段是本仓顶层目录 ⇒ 按本仓结构核对（文件已改名或删除）"
    return f"首段 `{first}` 不是本仓顶层目录 ⇒ 指向仓外工程（如 XK）"


def check_refs(refs: Sequence[dict], index: RepoIndex) -> list[dict]:
    """判定每条引用 ⇒ ok / out_of_range / path_mismatch / missing_file /
    ambiguous / case。"""
    out: list[dict] = []
    for r in refs:
        rel, how, cands = resolve_ref(r["path"], index)
        item = {"ledger_line": r["ledger_line"], "raw": r["raw"],
                "path": r["path"], "line": r["line"], "how": how,
                "resolved": rel, "candidates": cands}
        if rel is None:
            item["verdict"] = how
            item["detail"] = dangling_hint(r["path"], index) if how in (
                "path_mismatch", "missing_file") else ""
            out.append(item)
            continue
        nlines = index.lines_of.get(rel, 0)
        item["file_lines"] = nlines
        if r["line"] > nlines:
            item["verdict"] = "out_of_range"
            item["detail"] = f"文件共 {nlines} 行（LF 计数），引用 {r['line']}"
        else:
            item["verdict"] = "ok"
            body = index.text_lines(rel)[r["line"] - 1].strip()
            item["detail"] = body[:120]
        out.append(item)
    return out


def ref_hotspots(results: Sequence[dict], top: int) -> list[tuple[str, int, int]]:
    """被引用最多的位置（前 N）⇒ (仓库相对路径, 行号, 引用次数)。"""
    cnt: dict[tuple[str, int], int] = {}
    for r in results:
        if r["verdict"] != "ok" or not r["resolved"]:
            continue
        key = (r["resolved"], r["line"])
        cnt[key] = cnt.get(key, 0) + 1
    return sorted(cnt.items(), key=lambda kv: (-kv[1], kv[0]))[:top]


def path_hotspots(results: Sequence[dict], top: int) -> list[tuple[str, int]]:
    """被引用最多的文件（前 N）⇒ (仓库相对路径, 引用次数)。"""
    cnt: dict[str, int] = {}
    for r in results:
        if r["verdict"] != "ok" or not r["resolved"]:
            continue
        cnt[r["resolved"]] = cnt.get(r["resolved"], 0) + 1
    return sorted(cnt.items(), key=lambda kv: (-kv[1], kv[0]))[:top]


# ── 模式 2：计数断言复算 ──────────────────────────────────────────────────────

def scope_files(scope: str, index: RepoIndex) -> tuple[Optional[list[str]], str]:
    """把作用域 token 解析成文件集合 ⇒ (文件列表 | None, 口径说明)。"""
    s = scope.strip().strip("`\"'").strip()
    if not s:
        return None, "空作用域"
    if "**" in s:
        head = s.split("**", 1)[0].rstrip("/")
        files = [f for f in index.text_of if not head or f.startswith(head + "/")]
        m = re.search(r"\*+\.([A-Za-z0-9]+)$", s)
        if m:
            ext = "." + m.group(1).lower()
            files = [f for f in files if f.lower().endswith(ext)]
        return files, f"通配 {s}"
    if s.endswith("/"):
        head = s.rstrip("/")
        return [f for f in index.text_of if f.startswith(head + "/")], f"目录 {head}/**"
    if s in index.abs_of:
        return ([s] if s in index.text_of else []), f"文件 {s}"
    if os.path.isdir(os.path.join(index.root, s)):
        return [f for f in index.text_of if f.startswith(s + "/")], f"目录 {s}/**"
    return None, f"作用域解析不到（{s}）"


def clause_literals(clause: str) -> list[str]:
    """抽子句里的字面量（反引号 / 双引号 / 单引号，**分三趟** ⇒ 嵌套可见）。"""
    out: list[str] = []
    for rx in (RE_LITERAL, RE_LITERAL_DQ, RE_LITERAL_SQ):
        for m in rx.finditer(clause):
            lit = m.group(1).strip()
            if lit and lit not in out:
                out.append(lit)
    return out


def literal_spans(clause: str) -> list[tuple[int, int, str]]:
    """字面量在子句里的位置 ⇒ [(起, 止, 文本)]（用于「离标记最近」判定）。"""
    out: list[tuple[int, int, str]] = []
    for rx in (RE_LITERAL, RE_LITERAL_DQ, RE_LITERAL_SQ):
        for m in rx.finditer(clause):
            out.append((m.start(1), m.end(1), m.group(1).strip()))
    out.sort(key=lambda t: t[0])
    return out


def ok_pattern(lit: str) -> bool:
    """字面量能否当「被检索的模式」：排除路径、命令、纯数字与过长散文。

    另排除**不是检索对象**的形态：Markdown 强调（`**放行**`）、命令行开关
    （`--selftest`）、台账自身的裁决编号（`D-174`）⇒ 它们在仓内「出现」是
    废话 ⇒ 留着只会制造假信号。
    """
    if len(lit) < 2 or len(lit) > 120:
        return False
    if "/" in lit or lit.endswith((".cpp", ".h", ".py", ".md", ".txt", ".cmake")):
        return False
    if re.search(r"\b(grep|rg|wc|git)\b", lit):
        return False
    if re.fullmatch(r"[\W\d_]+", lit):
        return False
    if lit.count(" ") >= 3:
        return False
    if "*" in lit or lit.startswith("-"):
        return False
    if re.fullmatch(r"[A-Z]-\d+", lit):
        return False
    return True


def count_candidates(clause: str) -> list[tuple[int, int, str]]:
    """计数表达式候选 ⇒ [(位置, 数值, 原文)]。"""
    out: list[tuple[int, int, str]] = []
    for m in RE_COUNT_UNIT.finditer(clause):
        out.append((m.start(), int(m.group(1)), m.group(0)))
    for m in RE_COUNT_ZERO.finditer(clause):
        out.append((m.start(), 0, m.group(0)))
    out.sort(key=lambda t: t[0])
    return out


def pick_expectation(clause: str) -> tuple[Optional[int], str, bool]:
    """从子句里挑出「期望计数」⇒ (值 | None, 理由, 是否近似)。

    **前置判据：台账必须自己把这个计数绑到检索上**（子句里出现 grep / 命中 /
    搜索 之类的证据标记）⇒ 否则该计数指的是「实体数」而不是「命中行数」
    （例：「12 个 suite 全是 nullptr」里的 12 是 suite 数）⇒ 复算它必然得到
    假漂移 ⇒ **不可判定**（不猜语义）。

    规则：候选唯一 ⇒ 直接取；有多个 ⇒ 取**离证据标记最近**的那个（标记右侧优先，
    因为「grep ⇒ 0」里的 0 才是实测值，前面的「11 个」是叙述里的旧数）；
    仍无法定位 ⇒ 不可判定。
    """
    cands = count_candidates(clause)
    if not cands:
        return None, "子句里没有计数表达式", False
    markers = list(RE_MARKER.finditer(clause))
    if not markers:
        return None, "计数未绑定检索证据（无 grep / 命中标记）⇒ 语义不可判定", False
    best: Optional[tuple[int, int, str]] = None
    best_key: Optional[tuple[int, int]] = None
    for pos, val, raw in cands:
        for mk in markers:
            if pos >= mk.end():
                key = (0, pos - mk.end())
            elif pos <= mk.start():
                key = (1, mk.start() - pos)
            else:
                continue
            if best_key is None or key < best_key:
                best_key, best = key, (pos, val, raw)
    if best is None:
        return None, "计数表达式与证据标记无法配对", False
    approx = bool(RE_APPROX.search(clause[:best[0]][-12:]))
    return best[1], "取离证据标记最近的计数", approx


def scope_ext_filter(clause: str, scope: str) -> Optional[str]:
    """作用域附近的扩展名限定 ⇒ `.cpp` / `.h` / …（找不到则不限定）。"""
    pos = clause.find(scope)
    if pos < 0:
        return None
    window = clause[pos + len(scope): pos + len(scope) + 24]
    hits = {m.group(1).lower() for m in re.finditer(r"\.([A-Za-z0-9]{1,6})\b", window)}
    if len(hits) == 1:
        return "." + hits.pop()
    return None


def extract_claims(lines: Sequence[str], index: RepoIndex) -> list[dict]:
    """抽取「N 处 / 零命中」类计数断言 ⇒ 可判定的与不可判定的都留痕。

    **只留「有作用域 + 有模式 + 有计数」的子句**：三者缺一 ⇒ 这句话根本不是
    可复算的检索型断言（多留只会把 12000+ 行散文灌进报告里淹掉真信号）。
    """
    out: list[dict] = []
    for i, ln in enumerate(lines, 1):
        clauses = [c for c in re.split(r"[；;。]", ln) if c.strip()]
        for clause in clauses:
            scopes: list[tuple[str, list[str], str]] = []
            for m in RE_SCOPE.finditer(clause):
                tok = m.group(0)
                files, note = scope_files(tok, index)
                if files is None or not files:
                    continue
                if any(tok == s[0] for s in scopes):
                    continue
                scopes.append((tok, files, note))
            pats: list[str] = []
            for lit in clause_literals(clause):
                if ok_pattern(lit) and lit not in pats:
                    pats.append(lit)
            exp, why, approx = pick_expectation(clause)
            if exp is None or not scopes or not pats:
                # 缺计数 / 缺作用域 / 缺模式 ⇒ **不是可复算的检索型断言**
                # （「全库零命中」那类由模式 3 的零命中自检负责）。
                continue
            claim = {"ledger_line": i, "clause": clause.strip()[:160],
                     "scopes": [s[0] for s in scopes], "patterns": pats,
                     "expected": exp, "expect_reason": why, "approx": approx,
                     "verdict": "unresolved", "actual_lines": None,
                     "actual_occ": None, "hit_files": None, "note": why}
            if exp is None:
                out.append(claim)
                continue
            if len(scopes) != 1:
                claim["note"] = (f"{len(scopes)} 个作用域候选 ⇒ 不可判定"
                                 if scopes else "作用域解析不到 ⇒ 不可判定")
                out.append(claim)
                continue
            if len(pats) != 1:
                claim["note"] = (f"{len(pats)} 个模式候选 ⇒ 不可判定"
                                 if pats else "子句里没有可检索的模式 ⇒ 不可判定")
                out.append(claim)
                continue
            scope, files, note = scopes[0]
            pat = pats[0]
            ext = scope_ext_filter(clause, scope)
            if ext:
                files = [f for f in files if f.lower().endswith(ext)]
                note = f"{note} + 扩展名 {ext}"
            lines_hit, occ, nfiles = count_hits(files, pat, index)
            claim["actual_lines"] = lines_hit
            claim["actual_occ"] = occ
            claim["hit_files"] = nfiles
            claim["scope"] = scope
            claim["scope_note"] = note
            claim["pattern"] = pat
            claim["verdict"] = "match" if lines_hit == exp else "drift"
            claim["note"] = (f"期望 {exp}，实测 {lines_hit} 行命中"
                             f"（{occ} 次 / {nfiles} 个文件）")
            out.append(claim)
    return out


def count_hits(files: Sequence[str], pattern: str, index: RepoIndex) -> tuple[int, int, int]:
    """统计命中行数 / 命中次数 / 命中文件数（口径：`grep -rn | wc -l` 的行数）。"""
    lines = 0
    occ = 0
    nfiles = 0
    for rel in files:
        text = index.text_of.get(rel)
        if text is None:
            continue
        l = 0
        for ln in text.split("\n"):
            if pattern in ln:
                l += 1
                occ += ln.count(pattern)
        if l:
            nfiles += 1
        lines += l
    return lines, occ, nfiles


# ── 模式 3：零命中自检 ────────────────────────────────────────────────────────

def hash_tokens(lines: Sequence[str]) -> dict[str, list[int]]:
    """抽出硬证据哈希 token ⇒ {token: [台账行号]}。"""
    out: dict[str, list[int]] = {}
    for i, ln in enumerate(lines, 1):
        if not RE_SHA_CTX.search(ln):
            continue
        for m in RE_SHA_FULL.finditer(ln):
            out.setdefault(m.group(1), []).append(i)
        for m in RE_SHA_ABBR.finditer(ln):
            for frag in (m.group(1), m.group(2)):
                out.setdefault(frag, []).append(i)
    return out


def absence_literals(lines: Sequence[str]) -> dict[str, list[int]]:
    """抽出「不存在 / 零命中」断言**所指的那个**字面量 ⇒ {字面量: [台账行号]}。

    ⚠️ **只取离「不存在」标记最近的那一个字面量**：一行里往往有好几个反引号
    字面量（路径、符号、散文），断言只针对其中一个（例：「② `makeAxis3`
    **无任何有限性判据** ⇒ 非有限毛坯坐标系在 `NaN` 反而被拦下」——断言的是
    `makeAxis3`，不是 `NaN`）。取最近者 ⇒ 语义正确。

    ⚠️ **字面量 ≥ 4 个的子句整条跳过**：那是表格行 / 多项并列（族名清单之类），
    「哪个字面量被断言不存在」不可判定 ⇒ 不猜（宁可漏报也不制造假信号）。
    """
    out: dict[str, list[int]] = {}
    for i, ln in enumerate(lines, 1):
        if not RE_ABSENCE.search(ln):
            continue
        for clause in re.split(r"[；;。]", ln):
            if not RE_ABSENCE.search(clause):
                continue
            spans = [s for s in literal_spans(clause)
                     if ok_pattern(s[2])
                     and (re.search(r"[A-Za-z_]", s[2])
                          or not re.search(r"[一-鿿]{4,}", s[2]))]
            if len(spans) < 1 or len(spans) >= 4:
                continue
            marks = list(RE_ABSENCE.finditer(clause))
            if not marks:
                continue
            best: Optional[tuple[int, int, str]] = None
            best_d: Optional[int] = None
            for s in spans:
                for mk in marks:
                    d = (s[0] - mk.end()) if s[0] >= mk.end() else \
                        (mk.start() - s[1]) if s[1] <= mk.start() else 0
                    if best_d is None or d < best_d:
                        best_d, best = d, s
            if best is not None:
                out.setdefault(best[2], []).append(i)
    return out


def doc_scope_hint(lines: Sequence[str], lit: str) -> list[int]:
    """该字面量所在断言是否**限定在某篇设计文件**（`03 篇` 之类）⇒ 台账行号。"""
    out: list[int] = []
    for i, ln in enumerate(lines, 1):
        if lit in ln and RE_ABSENCE.search(ln) and RE_DOC_SCOPE.search(ln):
            out.append(i)
    return out


def scan_literal(lit: str, index: RepoIndex, exclude: Sequence[str]) -> list[str]:
    """全仓（排除给定文件）里包含该字面量的文件列表。"""
    hits: list[str] = []
    for rel, text in index.text_of.items():
        if rel in exclude:
            continue
        if lit in text:
            hits.append(rel)
    return sorted(hits)


def zero_hit_report(lines: Sequence[str], index: RepoIndex,
                    ledger_rel: str) -> dict:
    """模式 3：硬证据与「不存在」断言的机器守卫现状。

    **「有守卫」的判据 = 命中面里有机器面**（`tests/` 或 `tools/`）⇒ 文档里提到
    一个哈希**不算**守卫（文档不会因为哈希变了而报错）⇒ 判定只看机器面。
    """
    exclude = [ledger_rel]
    canon = DEFAULT_LEDGER
    if canon != ledger_rel and canon in index.abs_of:
        # 扫的是台账**副本**（仓外）⇒ 仓内正本也要排除，否则「台账自己命中」
        # 会把每条断言都算成「有守卫」。
        exclude.append(canon)
    hashes = hash_tokens(lines)
    hash_rows = []
    for tok, ls in sorted(hashes.items()):
        hits = scan_literal(tok, index, exclude)
        classes: dict[str, int] = {}
        for h in hits:
            c = index.file_class(h)
            classes[c] = classes.get(c, 0) + 1
        machine = [h for h in hits if index.file_class(h) in ("test", "tool")]
        hash_rows.append({"token": tok, "ledger_lines": sorted(set(ls)),
                          "guarded_by": machine, "hits": hits, "classes": classes,
                          "guarded": bool(machine)})
    lits = absence_literals(lines)
    lit_rows = []
    for lit, ls in sorted(lits.items()):
        hits = scan_literal(lit, index, exclude)
        classes: dict[str, int] = {}
        for h in hits:
            c = index.file_class(h)
            classes[c] = classes.get(c, 0) + 1
        if hits:
            # 字面量在仓内**已经出现** ⇒ 台账那句「不存在 / 零命中」要么口径已
            # 失真、要么作用域被限定在某篇文档（工具不做文档级作用域判定 ⇒
            # 交人工核对命中位置）。
            verdict = "now_present"
        else:
            # 字面量确实不存在 ⇒ 断言**当前成立**；但**没有任何机器面提到它**
            # ⇒ 它若被重新引入，**没有任何机器检查会报错** ⇒ 该「不存在」断言
            # 是纯人工声称（这正是模式 3 要报的东西）。
            verdict = "zero_unguarded"
        lit_rows.append({"literal": lit, "ledger_lines": sorted(set(ls)),
                         "hits": hits, "classes": classes, "verdict": verdict,
                         "doc_scoped": doc_scope_hint(lines, lit)})
    return {"hashes": hash_rows, "literals": lit_rows}


# ── 模式 2 B 类：门禁基线复算 ────────────────────────────────────────────────

def gate_scripts(index: RepoIndex) -> list[str]:
    """从冻结的门禁注册表里取脚本清单（事实源 = `tools/gates/gatereg-expect.txt`）。"""
    reg = "tools/gates/gatereg-expect.txt"
    if reg not in index.abs_of:
        return []
    out: list[str] = []
    for ln in index.text_of[reg].split("\n"):
        if not ln.startswith("GATE |"):
            continue
        parts = [p.strip() for p in ln.split("|")]
        if len(parts) >= 3 and parts[2] and parts[2] not in out:
            out.append(parts[2])
    return out


def recheck_gate(script: str, index: RepoIndex) -> dict:
    """跑一个门禁脚本并抽出它的计数 ⇒ 结果字典。"""
    recipe = GATE_RECIPES.get(script)
    if recipe is None:
        return {"script": script, "status": "no_recipe",
                "cmd": "", "rc": None, "count": None, "note": "无复算配方"}
    rel = "tools/" + script
    if rel not in index.abs_of:
        return {"script": script, "status": "missing",
                "cmd": "", "rc": None, "count": None, "note": "脚本不在仓库里"}
    # ⚠️ 脚本路径必须是**绝对路径**：子进程的 cwd 是临时目录（避免工具往仓库里
    # 写东西）⇒ 相对路径会「文件不存在」⇒ argparse rc=2 ⇒ 每项都变成假漂移。
    argv = [sys.executable, index.abs_of[rel]] + \
        [a.replace("{root}", index.root) for a in recipe]
    cmd = " ".join(argv)
    try:
        with tempfile.TemporaryDirectory(prefix="xn_ledger_gates_") as td:
            proc = subprocess.run(argv, cwd=td, capture_output=True, text=True,
                                  timeout=600)
    except (OSError, subprocess.SubprocessError) as exc:
        return {"script": script, "status": "run_failed", "cmd": cmd,
                "rc": None, "count": None, "note": f"执行失败：{exc}"}
    out = proc.stdout or ""
    cnt = None
    m = RE_GATE_COUNT_SUM.search(out) or RE_GATE_COUNT_PASS.search(out)
    if m:
        cnt = int(m.group(1))
    return {"script": script, "status": "ok", "cmd": cmd, "rc": proc.returncode,
            "count": cnt, "note": "" if cnt is not None else "输出里没抽出计数"}


def gate_claims(lines: Sequence[str], index: RepoIndex) -> list[dict]:
    """抽出台账里的门禁基线断言（脚本名 + 期望计数 / RC）。"""
    known = {os.path.basename(s) for s in gate_scripts(index)}
    out: list[dict] = []
    for i, ln in enumerate(lines, 1):
        names = [n for n in RE_TOOL_NAME.findall(ln) if n in known]
        if not names:
            continue
        exp = None
        m = RE_GATE_COUNT_SUM.search(ln)
        if m:
            exp = int(m.group(1))
        else:
            m = re.search(r"(\d+)\s*项\s*(?:违规|问题)", ln)
            if m:
                exp = int(m.group(1))
        rc = None
        m = re.search(r"RC\s*=\s*(\d+)", ln)
        if m:
            rc = int(m.group(1))
        if exp is None and rc is None:
            continue
        out.append({"ledger_line": i, "tools": names, "expected": exp,
                    "expected_rc": rc, "text": ln.strip()[:160]})
    return out


# ── 汇总与输出 ────────────────────────────────────────────────────────────────

#: 发现项的**类别**（基线文件按此分段登记）。
#: ⚠️ `REF_CASE`（大小写不符）是**门禁口径**用的类别（见 GATE_REF_KIND）；
#:    它**不在** REF_KIND 里 ⇒ 既有 `--strict` / `--baseline` 的口径**零变化**。
FINDING_KINDS = ("REF_OUT_OF_RANGE", "REF_PATH_MISMATCH", "REF_MISSING_FILE",
                 "REF_AMBIGUOUS", "REF_CASE", "CLAIM_DRIFT", "ZERO_UNGUARDED")

#: 引用判据 → 基线类别。
REF_KIND = {"out_of_range": "REF_OUT_OF_RANGE",
            "path_mismatch": "REF_PATH_MISMATCH",
            "missing_file": "REF_MISSING_FILE",
            "ambiguous": "REF_AMBIGUOUS"}

#: **门禁口径**的失效判定 → 基线类别（**只含引用类**，与上面的 REF_KIND 不同）。
#: ⚠️ 门禁多一类 `case`（大小写不符）：Windows 上文件系统不敏感、Linux 上敏感
#:    ⇒ 跨平台拷贝后台账引用会静默失效 ⇒ 值得单列（rev2 口径**不含**它 ⇒
#:    `--strict` / `--baseline` 的既有口径**零变化**）。
GATE_REF_KIND = {"out_of_range": "REF_OUT_OF_RANGE",
                 "path_mismatch": "REF_PATH_MISMATCH",
                 "missing_file": "REF_MISSING_FILE",
                 "ambiguous": "REF_AMBIGUOUS",
                 "case": "REF_CASE"}

#: 门禁基线文件的**仓内落位**（相对源码根）。
GATE_BASELINE_REL = "docs/LEDGER/ledger-refs-baseline.txt"

#: 门禁的**两档退出码**（派工要求：产品缺陷 vs 环境/前置未就绪）。
#:   1＝产品缺陷（新增失效 / 基线过期 / 基线格式问题）；
#:   3＝环境或前置未就绪（基线缺失 / 台账缺失 / 源码根缺失）
#:     ⇒ ctest 侧配 `SKIP_RETURN_CODE 3` ⇒ **显式 SKIPPED（非零）**，
#:       绝不静默假绿（纪律：`cmake/XNGates.cmake:8-9`「跳过必须显式 SKIPPED」；
#:       同仓 `tools/gates/gateitems.py` 的 `RC_NO_BUILD` 也是 3）。
RC_GATE_DEFECT = 1
RC_GATE_ENV = 3


def finding_keys(res: dict) -> list[tuple[str, str]]:
    """把全部发现折成 (类别, 定位) 键 ⇒ 基线比对与存量统计的公共口径。

    **定位用「内容」不用「行号」**：台账行号会随负责人编辑而整体位移 ⇒ 用行号
    当键会让基线在第一次改台账后全部失配 ⇒ 基线变成负担而不是护栏。
    """
    keys: list[tuple[str, str]] = []
    for r in res["refs"]:
        kind = REF_KIND.get(r["verdict"])
        if kind:
            keys.append((kind, r["raw"]))
    for c in res["claims"]:
        if c["verdict"] == "drift":
            keys.append(("CLAIM_DRIFT",
                         f"{c.get('scope', '')} :: {c.get('pattern', '')}"))
    for h in res["zero"]["hashes"]:
        if not h["guarded"]:
            keys.append(("ZERO_UNGUARDED", h["token"]))
    for l in res["zero"]["literals"]:
        if l["verdict"] == "zero_unguarded":
            keys.append(("ZERO_UNGUARDED", l["literal"]))
    seen: set[tuple[str, str]] = set()
    out: list[tuple[str, str]] = []
    for k in keys:
        if k not in seen:
            seen.add(k)
            out.append(k)
    return out


def write_baseline(path: str, keys: Sequence[tuple[str, str]],
                   rnd: str, owner: str) -> int:
    """把当前发现写成基线文件（**自举**：由工具从当前树生成，不是手写）⇒ 1。"""
    lines = [
        "# XN 台账体检存量基线（tools/ledger_refs.py --write-baseline 生成）",
        "#",
        "# ── 格式（六段，缺一即判红；与 tools/deadopts-bless.txt 同形）────────────",
        "#   LEDGER | <类别> | <定位> | <理由> | <登记轮次> | <负责人>",
        "#   **一行一条，不得折行**。理由/轮次/负责人三项缺一即判红——\"裸条目进不来\"。",
        "#",
        "# ── 纪律 ──────────────────────────────────────────────────────────────",
        "#   ① **存量只减不增**：本文件中未被任何发现命中的条目，每次运行都判红并",
        "#      要求删除——基线是登记，不是额度。",
        "#   ② **基线是护栏不是遮羞布**：它只登记\"已知存量\"，**新出现的腐烂一律",
        "#      判红**；基线里的条目在台账订正后必须删掉（纪律 ① 会强制）。",
        "#   ③ 本文件由工具生成 ⇒ **不得手写**（手写豁免会掩盖真问题）。",
        "",
    ]
    for kind, loc in keys:
        # ⚠️ 定位串里可能有 `|`（如 grep 模式 `A|B`）⇒ 必须转义，否则会被
        # 基线文件的字段分隔符切成两段 ⇒ 读回来键对不上 ⇒ 基线全部失配。
        loc = loc.replace("\\", "\\\\").replace("|", "\\|")
        lines.append(f"LEDGER | {kind} | {loc} | 存量基线（工具自举生成）"
                     f" | {rnd} | {owner}")
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    return len(keys)


def split_baseline_line(s: str) -> list[str]:
    """按 `|` 切分基线行，**识别反斜杠转义**（定位串里可能有 `|`）。

    规则：反斜杠后跟任意字符 ⇒ 该字符按字面取（反斜杠本身也吃掉）；
    未转义的 `|` 才是字段分隔符。
    """
    parts: list[str] = []
    cur: list[str] = []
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


def read_baseline(path: str) -> tuple[set[tuple[str, str]], list[str]]:
    """读基线 ⇒ (键集合, 问题列表)。格式不合 ⇒ 报错（不当成空基线）。"""
    keys: set[tuple[str, str]] = set()
    problems: list[str] = []
    if not os.path.isfile(path):
        return keys, [f"基线文件不存在：{path}"]
    with open(path, "r", encoding="utf-8") as f:
        for i, ln in enumerate(f.read().split("\n"), 1):
            s = ln.strip()
            if not s or s.startswith("#"):
                continue
            parts = split_baseline_line(s)
            if len(parts) != 6 or parts[0] != "LEDGER":
                problems.append(f"基线 L{i}: 段数/首段不合规（须六段且首段为 LEDGER）")
                continue
            if not parts[3] or not parts[4] or not parts[5]:
                problems.append(f"基线 L{i}: 理由/轮次/负责人缺一")
                continue
            if parts[1] not in FINDING_KINDS:
                problems.append(f"基线 L{i}: 未知类别 {parts[1]}")
                continue
            keys.add((parts[1], parts[2]))
    return keys, problems


def analyze(root: str, ledger_rel: str, scan_all: bool,
            recheck: bool) -> dict:
    """跑一遍体检 ⇒ 结果字典。"""
    index = RepoIndex(root)
    led_abs = index.abs_of.get(ledger_rel)
    if led_abs is None and os.path.isabs(ledger_rel) and os.path.isfile(ledger_rel):
        # 允许指向**仓外**的绝对路径 ⇒ 注入对照实验不必把副本塞进仓库
        # （「只读」纪律：仓库里一个字节都不动）。
        led_abs = ledger_rel
    if led_abs is None:
        raise FileNotFoundError(f"台账不在仓库里：{ledger_rel}")
    with open(led_abs, "rb") as f:
        raw = f.read()
    lines = raw.decode("utf-8", errors="replace").split("\n")
    ledger_lines = count_lf_lines(raw)

    targets = [(ledger_rel, lines)]
    if scan_all:
        for rel in sorted(index.text_of):
            if not rel.startswith("txt/XN/") or rel == ledger_rel:
                continue
            if not rel.endswith(".md"):
                continue
            targets.append((rel, index.text_of[rel].split("\n")))

    all_refs: list[dict] = []
    for rel, ls in targets:
        for r in extract_refs(ls):
            r["source"] = rel
            all_refs.append(r)
    ref_results = check_refs(all_refs, index)

    all_claims: list[dict] = []
    for rel, ls in targets:
        for c in extract_claims(ls, index):
            c["source"] = rel
            all_claims.append(c)

    zero = zero_hit_report(lines, index, ledger_rel)

    gate_cl = gate_claims(lines, index)
    gate_rc: list[dict] = []
    if recheck:
        # ⚠️ **按脚本去重**：台账里提到同一门禁的行有几十条 ⇒ 逐行跑一遍
        # 会把「deadopts 66 秒」乘以几十 ⇒ 必须每个脚本只跑一次。
        cache: dict[str, dict] = {}
        for g in gate_cl:
            for script in g["tools"]:
                if script not in cache:
                    cache[script] = recheck_gate(script, index)
                r = dict(cache[script])
                r["ledger_line"] = g["ledger_line"]
                r["expected"] = g["expected"]
                r["expected_rc"] = g["expected_rc"]
                gate_rc.append(r)

    counts: dict[str, int] = {}
    for r in ref_results:
        counts[r["verdict"]] = counts.get(r["verdict"], 0) + 1
    claim_counts: dict[str, int] = {}
    for c in all_claims:
        claim_counts[c["verdict"]] = claim_counts.get(c["verdict"], 0) + 1
    zero_counts: dict[str, int] = {}
    for h in zero["hashes"]:
        zero_counts["hash_guarded" if h["guarded"] else "hash_unguarded"] = \
            zero_counts.get("hash_guarded" if h["guarded"]
                            else "hash_unguarded", 0) + 1
    for l in zero["literals"]:
        zero_counts[l["verdict"]] = zero_counts.get(l["verdict"], 0) + 1

    return {"root": index.root, "ledger": ledger_rel,
            "ledger_lines": ledger_lines, "ledger_bytes": len(raw),
            "scan_all": scan_all, "targets": [t[0] for t in targets],
            "refs": ref_results, "ref_counts": counts,
            "claims": all_claims, "claim_counts": claim_counts,
            "zero": zero, "zero_counts": zero_counts,
            "gate_claims": gate_cl, "gate_recheck": gate_rc,
            "hotspots": ref_hotspots(ref_results, 30),
            "path_hotspots": path_hotspots(ref_results, 30)}


def fmt_report(res: dict, top: int = 30) -> str:
    """人读版报告。"""
    out: list[str] = []
    a = out.append
    a("=" * 78)
    a(f"XN 台账引用体检 —— {res['ledger']}")
    a(f"仓库根: {res['root']}")
    a(f"台账规模: {res['ledger_lines']} 行 / {res['ledger_bytes']} 字节"
      f"（行号基准 = LF 计数，1 起）")
    if res["scan_all"]:
        a(f"扫描范围: {len(res['targets'])} 个设计文件 {res['targets']}")
    else:
        a("扫描范围: 仅台账本篇")
    a("=" * 78)

    a("")
    a("── 模式 1：引用有效性 ──────────────────────────────────────────")
    total = sum(res["ref_counts"].values())
    a(f"引用总数: {total}")
    for k in ("ok", "out_of_range", "path_mismatch", "missing_file",
              "ambiguous", "case", "empty"):
        if res["ref_counts"].get(k):
            a(f"  {k:14s}: {res['ref_counts'][k]}")
    bad = [r for r in res["refs"] if r["verdict"] != "ok"]
    if bad:
        a("")
        a(f"失效引用明细（{len(bad)} 条）:")
        for r in bad:
            a(f"  [台账 L{r['ledger_line']}] {r['raw']}"
              f" ⇒ {r['verdict']}"
              + (f"（候选: {', '.join(r['candidates'][:4])}）" if r["candidates"] else "")
              + (f" —— {r['detail']}" if r["detail"] else ""))
    else:
        a("  （无失效引用）")

    a("")
    a("── 模式 2：计数断言复算 ────────────────────────────────────────")
    a(f"候选断言: {len(res['claims'])}")
    for k in ("match", "drift", "unresolved"):
        if res["claim_counts"].get(k):
            a(f"  {k:14s}: {res['claim_counts'][k]}")
    decidable = [c for c in res["claims"] if c["verdict"] in ("match", "drift")]
    if decidable:
        a("")
        a("可判定断言明细:")
        for c in decidable:
            mark = "≈" if c.get("approx") else "="
            a(f"  [台账 L{c['ledger_line']}] {c['scope']}  grep `{c['pattern']}`"
              f"  声称 {mark}{c['expected']} ⇒ 实测 {c['actual_lines']} 行"
              f"（{c['actual_occ']} 次 / {c['hit_files']} 文件）"
              f"  ⇒ {c['verdict'].upper()}")
    unres = [c for c in res["claims"] if c["verdict"] == "unresolved"]
    if unres:
        a("")
        a(f"不可判定断言（{len(unres)} 条，只列前 20）:")
        for c in unres[:20]:
            a(f"  [台账 L{c['ledger_line']}] {c['note']} :: {c['clause'][:70]}")

    a("")
    a("── 模式 3：零命中自检 ──────────────────────────────────────────")
    zc = res["zero_counts"]
    a(f"硬证据哈希: {zc.get('hash_guarded', 0)} 有机器面 / "
      f"{zc.get('hash_unguarded', 0)} 无机器面")
    a(f"「不存在」断言: 成立但无机器面 {zc.get('zero_unguarded', 0)} / "
      f"仓内已出现（须人工核对口径）{zc.get('now_present', 0)}")
    un = [h for h in res["zero"]["hashes"] if not h["guarded"]]
    if un:
        a("")
        a("无机器面守着的硬证据哈希:")
        for h in un:
            a(f"  `{h['token']}`  台账行 {h['ledger_lines'][:6]}")
    ug = [l for l in res["zero"]["literals"] if l["verdict"] == "zero_unguarded"]
    if ug:
        a("")
        a(f"无机器面守着的「不存在」断言（{len(ug)} 条，只列前 20）:")
        for l in ug[:20]:
            a(f"  `{l['literal']}`  台账行 {l['ledger_lines'][:6]}")
    np = [l for l in res["zero"]["literals"] if l["verdict"] == "now_present"]
    if np:
        a("")
        a(f"断言「不存在」但当前仓内已出现的字面量（{len(np)} 条，只列前 20））:")
        for l in np[:20]:
            a(f"  `{l['literal']}`  台账行 {l['ledger_lines'][:4]}"
              f"  命中 {len(l['hits'])} 文件 {l['classes']}")

    a("")
    a(f"── 引用热点：被引用最多的前 {top} 个位置 ─────────────────────────")
    for (rel, line), n in res["hotspots"][:top]:
        a(f"  {n:4d}×  {rel}:{line}")
    a("")
    a(f"── 被引用最多的前 {top} 个文件 ─────────────────────────────────")
    for rel, n in res["path_hotspots"][:top]:
        a(f"  {n:4d}×  {rel}")

    if res["gate_recheck"]:
        a("")
        a("── 模式 2 B 类：门禁基线复算 ──────────────────────────────────")
        for g in res["gate_recheck"]:
            a(f"  [台账 L{g['ledger_line']}] {g['script']}")
            a(f"      复算命令: {g['cmd']}")
            a(f"      台账声称: 计数 {g['expected']} / RC {g['expected_rc']}"
              f" ⇒ 实测 计数 {g['count']} / RC {g['rc']}"
              + (f"（{g['note']}）" if g["note"] else ""))
    return "\n".join(out)


# ── 门禁模式（存量基线 ＋ strict）────────────────────────────────────────────
#
# ★ **为什么门禁另立一套基线**（不复用 rev2 的 `--baseline`）：
#   rev2 的基线是**通用**机制（覆盖引用 / 计数断言 / 零命中三类），其退出码语义
#   是「有发现 ⇒ 1」；而门禁要的是「**只对新增失效判红**」＋**退出码分两档**
#   （产品缺陷 1 ／ 环境未就绪 3）＋ 门禁专属基线路径 ⇒ 语义不同 ⇒ 混用会
#   **改动 rev2 的既有行为**（派工明令不得削弱 `--strict`）⇒ ⇒ 另立一套，
#   rev2 的 `--baseline` / `--write-baseline` / `--strict` 路径**逐字未动**。


def gate_ref_keys(res: dict) -> list[tuple[str, str]]:
    """门禁口径的失效键 ⇒ [(类别, 定位)]（去重，**只含引用类**判定）。

    与 rev2 的 `finding_keys()` 有两条差别：
      ① **只取引用类**判定（不含计数断言漂移与零命中自检）——门禁要回答的是
         「台账里的引用还指得到东西吗」；
      ② **多一类** `case`（大小写不符）——见 `GATE_REF_KIND` 的说明。

    **定位用「内容」（路径:行号）不用台账行号**：台账行号会随负责人编辑整体
    位移 ⇒ 用行号当键会让基线在第一次改台账后全部失配 ⇒ 基线变成负担。
    """
    keys: list[tuple[str, str]] = []
    seen: set[tuple[str, str]] = set()
    for r in res["refs"]:
        kind = GATE_REF_KIND.get(r["verdict"])
        if not kind:
            continue
        key = (kind, r["raw"])
        if key in seen:
            continue
        seen.add(key)
        keys.append(key)
    return keys


def write_gate_baseline(path: str, keys: Sequence[tuple[str, str]],
                         rnd: str, owner: str, ledger_rel: str) -> int:
    """把当前失效引用写成**门禁基线**（**自举** ⇒ 禁止手写）。

    ★ 手写豁免会掩盖真问题 ⇒ 基线必须由工具从**当前树**生成 ⇒ 本函数是
      唯一的生成入口（`--write-gate-baseline`）。
    ★ 这是**写模式**：允许改仓库（判定模式仍只读）。
    """
    lines = [
        "# XN 台账引用体检 · 门禁存量基线",
        "#",
        "# ★ **本文件由工具自举生成**（tools/ledger_refs.py --write-gate-baseline）",
        "#   ⇒ **不得手写**（手写豁免会掩盖真问题）。",
        f"#   采集范围：台账 `{ledger_rel}`，**只判引用类**失效（不含计数断言 / 零命中）。",
        "#   定位串用**内容**（路径:行号）不用台账行号 ⇒ 台账整体位移不会让基线失配。",
        "#",
        "# ── 格式（六段，缺一即判红）────────────────────────────────────────",
        "#   LEDGER | <类别> | <定位> | <理由> | <登记轮次> | <负责人>",
        "#   **一行一条，不得折行**。理由 / 轮次 / 负责人三项缺一即判红。",
        "#",
        "# ── 纪律 ────────────────────────────────────────────────────────────",
        "#   ① **新增即红**：不在本文件里的失效引用 ⇒ 门禁判红（rc=1）并**点名**；",
        "#   ② **存量只减不增**：本文件中**已不再命中**的条目 ⇒ 门禁判红（rc=1）",
        "#      并提示重采（**不自动清掉**：判定模式改仓库违反只读不变量，且",
        "#      静默清掉会掩盖「基线已过期」这一事实）；",
        "#   ③ **基线缺失 ⇒ rc=3**（环境档；ctest 显式 SKIPPED，绝不静默假绿）。",
        "",
    ]
    for kind, loc in keys:
        # ⚠️ 定位串里可能有 `|` ⇒ 必须转义，否则会被字段分隔符切成两段。
        loc = loc.replace("\\", "\\\\").replace("|", "\\|")
        lines.append(f"LEDGER | {kind} | {loc} | 存量基线（工具自举生成）"
                     f" | {rnd} | {owner}")
    parent = os.path.dirname(path)
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    return len(keys)


def read_gate_baseline(path: str) -> tuple[set[tuple[str, str]], list[str]]:
    """读门禁基线 ⇒ (键集合, 问题列表)。

    ★ 复用 rev2 的 `read_baseline()`（**同一套转义与六段校验**）⇒ 门禁只额外
      追加一条：**类别必须是引用类**（`CLAIM_DRIFT` / `ZERO_UNGUARDED` 不属门禁
      口径 ⇒ 出现在门禁基线里就是错 ⇒ 记为问题 ⇒ 判红）。
    ★ 基线文件不存在 ⇒ `read_baseline()` 返回问题「基线文件不存在：…」⇒
      由调用方据此走**环境档**（rc=3），**绝不**当成「空基线」而假绿。
    """
    keys, problems = read_baseline(path)
    allowed = set(GATE_REF_KIND.values())
    gate_keys: set[tuple[str, str]] = set()
    extra: list[str] = []
    for kind, loc in sorted(keys):
        if kind in allowed:
            gate_keys.add((kind, loc))
        else:
            extra.append(f"基线条目类别 `{kind}` 不属门禁口径（只接受引用类）")
    return gate_keys, problems + extra


def gate_check(root: str, ledger_rel: str, baseline_path: str) -> dict:
    """门禁判定 ⇒ 结果字典（含**退出码分档**）。

    **退出码两档**（派工要求）：
      * **rc=1 产品缺陷**：新增失效引用 / 基线过期（陈旧项）/ 基线格式问题；
      * **rc=3 环境或前置未就绪**：基线文件缺失 / 台账缺失 / 源码根缺失
        ⇒ ctest 侧配 `SKIP_RETURN_CODE 3` ⇒ **显式 SKIPPED（非零）**，
          绝不静默假绿（纪律：`cmake/XNGates.cmake:8-9`）。
    """
    res: dict = {"rc": RC_GATE_DEFECT, "tier": "defect", "root": root,
                 "ledger": ledger_rel, "baseline": baseline_path,
                 "keys": [], "known": [], "new": [], "stale": [],
                 "problems": [], "ref_count": 0, "new_detail": [],
                 "message": ""}
    if not os.path.isdir(root):
        res.update(rc=RC_GATE_ENV, tier="env",
                   message=f"源码根不存在：{root}")
        return res
    if not os.path.isfile(baseline_path):
        res.update(rc=RC_GATE_ENV, tier="env",
                   message=f"基线缺失：{baseline_path} 不存在 ⇒ 门禁无法判定"
                           f"存量边界（请先跑 `python3 tools/ledger_refs.py "
                           f"--write-gate-baseline` 生成）")
        return res
    try:
        analysis = analyze(root, ledger_rel, False, False)
    except FileNotFoundError as exc:
        res.update(rc=RC_GATE_ENV, tier="env",
                   message=f"前置未就绪：{exc}")
        return res
    except OSError as exc:
        res.update(rc=RC_GATE_ENV, tier="env",
                   message=f"前置未就绪（读取失败）：{exc}")
        return res

    keys = gate_ref_keys(analysis)
    bkeys, problems = read_gate_baseline(baseline_path)
    hit = set(keys)
    known = [k for k in keys if k in bkeys]
    new = [k for k in keys if k not in bkeys]
    stale = sorted(bkeys - hit)
    new_set = set(new)
    detail: list[dict] = []
    for r in analysis["refs"]:
        kind = GATE_REF_KIND.get(r["verdict"])
        if not kind or (kind, r["raw"]) not in new_set:
            continue
        detail.append({"kind": kind, "raw": r["raw"],
                       "ledger_line": r["ledger_line"],
                       "detail": r.get("detail", "")})
    bad_refs = [r for r in analysis["refs"] if GATE_REF_KIND.get(r["verdict"])]
    res.update(keys=keys, known=known, new=new, stale=stale,
               problems=problems, ref_count=len(bad_refs), new_detail=detail)
    if new or stale or problems:
        res["rc"] = RC_GATE_DEFECT
        res["tier"] = "defect"
    else:
        res["rc"] = 0
        res["tier"] = "green"
    return res


def fmt_gate(res: dict) -> str:
    """门禁的人读输出（**必须点名**新增失效引用）。"""
    out: list[str] = []
    a = out.append
    a("=" * 78)
    a("XN 台账引用体检 · 门禁（存量基线 ＋ strict）")
    a(f"仓库根: {res['root']}")
    a(f"台账:   {res['ledger']}")
    a(f"基线:   {res['baseline']}")
    a("=" * 78)
    if res["tier"] == "env":
        a(f"[环境 / 前置未就绪] {res['message']}")
        a("⇒ 退出码 3（ctest 显式 SKIPPED；绝不静默假绿）")
        return "\n".join(out)

    a(f"失效引用 {res['ref_count']} 处 / 去重 {len(res['keys'])} 条"
      f" ⇒ 已知存量 {len(res['known'])} 条 / 新增 {len(res['new'])} 条")
    a("")
    a(f"── 已知存量明细（{len(res['known'])} 条；基线已登记 ⇒ **不判红**）──────")
    for kind, loc in res["known"]:
        a(f"  [存量] {kind} | {loc}")
    if res["new"]:
        a("")
        a(f"── 新增失效（{len(res['new'])} 条）⇒ **判红** ─────────────────────")
        for d in res["new_detail"]:
            a(f"  [新增] {d['kind']} | {d['raw']}（台账行 {d['ledger_line']}）"
              + (f" —— {d['detail']}" if d["detail"] else ""))
    if res["stale"]:
        a("")
        a(f"── 基线过期（{len(res['stale'])} 条：已不再命中 ⇒ 须重采）───────────")
        for kind, loc in res["stale"]:
            a(f"  [须重采] {kind} | {loc}")
        a("  ⇒ 重采命令：python3 tools/ledger_refs.py --write-gate-baseline")
    if res["problems"]:
        a("")
        a("── 基线格式问题 ─────────────────────────────────────────────────")
        for p in res["problems"]:
            a(f"  [基线问题] {p}")
    a("")
    if res["tier"] == "green":
        a("⇒ 绿：无新增失效引用（存量已在基线内登记）⇒ 退出码 0")
    else:
        a("⇒ 红：见上方明细 ⇒ 退出码 1")
    return "\n".join(out)


def gate_baseline_path(root: str, given: Optional[str]) -> str:
    """门禁基线路径：显式给出就用它，否则用仓内默认落位。"""
    if given:
        return given
    return os.path.join(root, GATE_BASELINE_REL)


# ── selftest（阳性对照 + 阴性对照）─────────────────────────────────────────────

def _make_fake_repo(base: str) -> tuple[str, str]:
    """造一个合成仓（临时目录）⇒ (源码根, 台账相对路径)。"""
    src = os.path.join(base, "src", "IK")
    txt = os.path.join(base, "txt", "XN")
    os.makedirs(src, exist_ok=True)
    os.makedirs(txt, exist_ok=True)
    body = ["// fake Inverse.cpp"]
    body += ["int f%d(void) { return %d; }" % (i, i) for i in range(1, 29)]
    body += ["// return XN_NOT_IMPLEMENTED"]
    body += ["// return XN_NOT_IMPLEMENTED"]
    body += ["int last(void) { return 0; }"]
    with open(os.path.join(src, "Inverse.cpp"), "w", encoding="utf-8") as f:
        f.write("\n".join(body) + "\n")
    led = os.path.join(txt, "23_项目决策记录.md")
    return base, "txt/XN/23_项目决策记录.md"


DANGLING_LINE = "修 `src/IK/NoSuchFile.cpp:12` 的引用"
OOR_LINE = "修 `src/IK/Inverse.cpp:9999` 的引用"
DRIFT_LINE = "实测 `src/IK/` 下 `return XN_NOT_IMPLEMENTED` **7 处**（grep ⇒ 7）"
MATCH_LINE = "实测 `src/IK/` 下 `return XN_NOT_IMPLEMENTED` **2 处**（grep ⇒ 2）"
UNGUARDED_LINE = "全仓 `XN_GHOST_SYMBOL_XYZ` **零命中**（机器检查零）"
GUARDED_LINE = "全仓 `XN_GHOST_SYMBOL_XYZ` **零命中**（机器检查零）"


def selftest() -> int:
    """用合成正反例钉住三类判据的两侧行为。

    **注入样本必须落在判据真正走过的路径上**（阳性对照的参照物不能是被对照
    逻辑自己跳过的对象）：注入的引用指向合成仓里**真实存在**的文件（越界判定
    需要文件存在、行号超范围）；注入的计数断言给出**唯一**的作用域 + 模式 +
    期望值（否则判据按设计判「不可判定」，那不算阳性对照）。
    """
    bad = 0

    def chk(name: str, cond: bool, detail: str = "") -> None:
        nonlocal bad
        if cond:
            print(f"  selftest OK    {name}")
        else:
            print(f"  selftest FAILED {name}：{detail}")
            bad += 1

    with tempfile.TemporaryDirectory(prefix="xn_ledger_st_") as td:
        root, led_rel = _make_fake_repo(td)
        led_abs = os.path.join(root, led_rel)

        # ── 阳性对照：三类缺陷各注入一条 ──────────────────────────────
        dirty = "\n".join([
            "# 合成台账（阳性对照）",
            "## D-001",
            DANGLING_LINE,
            OOR_LINE,
            DRIFT_LINE,
            MATCH_LINE,
            UNGUARDED_LINE,
            "## D-002",
            "引用 `src/IK/Inverse.cpp:3` 仍然有效。",
            "",
        ])
        with open(led_abs, "w", encoding="utf-8") as f:
            f.write(dirty)
        res = analyze(root, led_rel, False, False)

        verdicts = {}
        for r in res["refs"]:
            verdicts.setdefault(r["verdict"], []).append(r["raw"])
        chk("① 悬空引用被报出",
            any(r["raw"] == "src/IK/NoSuchFile.cpp:12"
                and r["verdict"] in ("missing_file", "path_mismatch")
                for r in res["refs"]),
            f"refs={[(r['raw'], r['verdict']) for r in res['refs']]}")
        chk("② 行号越界被报出",
            any(r["raw"] == "src/IK/Inverse.cpp:9999"
                and r["verdict"] == "out_of_range" for r in res["refs"]),
            f"refs={[(r['raw'], r['verdict']) for r in res['refs']]}")
        chk("③ 计数不符被判漂移",
            any(c["verdict"] == "drift" for c in res["claims"]),
            f"claims={[(c['verdict'], c.get('expected')) for c in res['claims']]}")
        chk("④ 计数相符判一致",
            any(c["verdict"] == "match" and c["expected"] == 2
                for c in res["claims"]),
            f"claims={[(c['verdict'], c.get('expected')) for c in res['claims']]}")
        chk("⑤ 合法引用判 ok 且不误报",
            "ok" in verdicts and not any(
                r["raw"] == "src/IK/Inverse.cpp:3" and r["verdict"] != "ok"
                for r in res["refs"]),
            f"verdicts={ {k: len(v) for k, v in verdicts.items()} }")
        unguarded = [l for l in res["zero"]["literals"]
                     if l["verdict"] == "zero_unguarded"]
        chk("⑥ 「零命中且无机器面」被报出",
            any(l["literal"] == "XN_GHOST_SYMBOL_XYZ" for l in unguarded),
            f"literals={[(l['literal'], l['verdict']) for l in res['zero']['literals']]}")

        # ── 阴性对照：复原后三类红项归零 ──────────────────────────────
        clean = "\n".join([
            "# 合成台账（阴性对照）",
            "## D-001",
            MATCH_LINE,
            "引用 `src/IK/Inverse.cpp:3` 仍然有效。",
            "",
        ])
        with open(led_abs, "w", encoding="utf-8") as f:
            f.write(clean)
        res2 = analyze(root, led_rel, False, False)
        chk("⑦ 复原后无悬空引用",
            not [r for r in res2["refs"]
                 if r["verdict"] in ("missing_file", "path_mismatch")],
            f"refs={[(r['raw'], r['verdict']) for r in res2['refs']]}")
        chk("⑧ 复原后无越界引用",
            not [r for r in res2["refs"] if r["verdict"] == "out_of_range"],
            f"refs={[(r['raw'], r['verdict']) for r in res2['refs']]}")
        chk("⑨ 复原后无漂移计数",
            not [c for c in res2["claims"] if c["verdict"] == "drift"],
            f"claims={[(c['verdict'], c.get('expected')) for c in res2['claims']]}")
        chk("⑩ 复原后无「无机器面」零命中",
            not [l for l in res2["zero"]["literals"]
                 if l["verdict"] == "zero_unguarded"],
            f"literals={[(l['literal'], l['verdict']) for l in res2['zero']['literals']]}")

        # ── 判据自身：行号基准 = LF 计数 ───────────────────────────────
        chk("⑪ 行号基准按 LF 计数（末尾无换行多算一行）",
            count_lf_lines(b"a\nb") == 2 and count_lf_lines(b"a\nb\n") == 2
            and count_lf_lines(b"") == 0,
            "count_lf_lines 行为异常")
        chk("⑫ 合成仓里越界引用确实越界（注入样本未被跳过）",
            any(r["verdict"] == "out_of_range"
                and r["path"] == "src/IK/Inverse.cpp" for r in res["refs"]),
            "越界样本没走判据")

        # ── 存量基线机制（自举 + 只减不增）────────────────────────────
        bl = os.path.join(root, "bless.txt")
        keys = finding_keys(res)
        write_baseline(bl, keys, "W264", "工具组")
        bkeys, bproblems = read_baseline(bl)
        chk("⑬ 基线往返一致（写进去再读出来键全对上）",
            bkeys == set(keys) and not bproblems,
            f"keys={len(keys)} back={len(bkeys)} problems={bproblems}")
        with open(bl, "a", encoding="utf-8") as f:
            f.write("LEDGER | REF_MISSING_FILE | 手写遮羞布:1 | 理由 | W264 | 工具组\n")
        bkeys2, bproblems2 = read_baseline(bl)
        chk("⑭ 手写假条目被抓（未被任何发现命中 ⇒ 存量只减不增）",
            ("REF_MISSING_FILE", "手写遮羞布:1") in bkeys2
            and not bproblems2,
            f"problems={bproblems2}")

    if bad:
        print(f"selftest FAILED: {bad} 项失败")
        return 1
    print("selftest OK: 引用 / 计数 / 零命中三类判据 + 存量基线机制的"
          "阳性对照与阴性对照全绿（14 组）")
    return 0


# ── 门禁判据自测（合成正反例；**不碰主树**）─────────────────────────────────

GATE_ST_NEW_REF = "修 `src/IK/GateNew.cpp:7` 的引用"
GATE_ST_OLD_REF = "修 `src/IK/NoSuchFile.cpp:12` 的引用"


def gate_selftest() -> int:
    """门禁判据的自测（**阳性对照 + 阴性对照**，只在临时目录里造正反例）。

    钉住六条行为：
      ① 基线**往返一致**（写进去再读出来键全对上）；
      ② 存量在基线内 ⇒ **绿**（rc=0）；
      ③ **新增失效 ⇒ 判红**（rc=1）；
      ④ 判红时**点名**该引用（定位串出现在输出里）；
      ⑤ **撤除 ⇒ 复绿**（rc=0）；
      ⑥ **基线缺失 ⇒ rc=3**（环境档，不静默假绿）；
      ⑦ **基线过期（陈旧项）⇒ rc=1** 并提示重采；
      ⑧ **基线格式问题 ⇒ rc=1**（不当作空基线）。
    """
    bad = 0

    def chk(name: str, cond: bool, detail: str = "") -> None:
        nonlocal bad
        if cond:
            print(f"  gate-selftest OK    {name}")
        else:
            print(f"  gate-selftest FAILED {name}：{detail}")
            bad += 1

    with tempfile.TemporaryDirectory(prefix="xn_ledger_gate_st_") as td:
        root, led_rel = _make_fake_repo(td)
        led_abs = os.path.join(root, led_rel)
        bl = os.path.join(root, "gate-baseline.txt")

        def write_ledger(*lines: str) -> None:
            body = "\n".join(["# 合成台账（门禁自测）", "## D-001", *lines, ""])
            with open(led_abs, "w", encoding="utf-8") as f:
                f.write(body)

        # ① 往返一致：自举写出再读回
        write_ledger(GATE_ST_OLD_REF)
        res0 = analyze(root, led_rel, False, False)
        keys0 = gate_ref_keys(res0)
        write_gate_baseline(bl, keys0, "W285", "工具组", led_rel)
        back, problems = read_gate_baseline(bl)
        chk("① 基线往返一致（写进去再读出来键全对上）",
            back == set(keys0) and not problems,
            f"keys={len(keys0)} back={len(back)} problems={problems}")

        # ② 存量在基线内 ⇒ 绿
        r2 = gate_check(root, led_rel, bl)
        chk("② 存量在基线内 ⇒ 绿（rc=0）",
            r2["rc"] == 0 and len(r2["known"]) == 1 and not r2["new"],
            f"rc={r2['rc']} known={len(r2['known'])} new={len(r2['new'])}")

        # ③ 新增失效 ⇒ 判红（rc=1）
        write_ledger(GATE_ST_OLD_REF, GATE_ST_NEW_REF)
        r3 = gate_check(root, led_rel, bl)
        chk("③ 新增失效 ⇒ 判红（rc=1）",
            r3["rc"] == RC_GATE_DEFECT and len(r3["new"]) == 1
            and r3["new"][0][1] == "src/IK/GateNew.cpp:7",
            f"rc={r3['rc']} new={r3['new']}")

        # ④ 判红时**点名**该引用
        text = fmt_gate(r3)
        chk("④ 判红时点名该引用（定位串出现在输出里）",
            "src/IK/GateNew.cpp:7" in text and "新增" in text,
            f"输出未点名：{text[-300:]}")

        # ⑤ 撤除 ⇒ 复绿
        write_ledger(GATE_ST_OLD_REF)
        r5 = gate_check(root, led_rel, bl)
        chk("⑤ 撤除新增引用 ⇒ 复绿（rc=0）",
            r5["rc"] == 0 and not r5["new"] and not r5["stale"],
            f"rc={r5['rc']} new={r5['new']} stale={r5['stale']}")

        # ⑥ 基线缺失 ⇒ rc=3（环境档）
        r6 = gate_check(root, led_rel, os.path.join(root, "没有这个基线.txt"))
        chk("⑥ 基线缺失 ⇒ rc=3（环境档；显式说明「基线缺失」）",
            r6["rc"] == RC_GATE_ENV and "基线缺失" in r6["message"],
            f"rc={r6['rc']} message={r6['message'][:120]}")

        # ⑦ 基线过期（陈旧项）⇒ rc=1 并提示重采
        stale_bl = os.path.join(root, "stale-baseline.txt")
        write_gate_baseline(stale_bl, keys0 + [("REF_MISSING_FILE", "src/IK/Gone.cpp:1")],
                            "W285", "工具组", led_rel)
        r7 = gate_check(root, led_rel, stale_bl)
        chk("⑦ 基线过期（陈旧项）⇒ rc=1 并提示重采",
            r7["rc"] == RC_GATE_DEFECT and len(r7["stale"]) == 1
            and "重采" in fmt_gate(r7),
            f"rc={r7['rc']} stale={r7['stale']}")

        # ⑧ 基线格式问题 ⇒ rc=1（不当成空基线）
        bad_bl = os.path.join(root, "bad-baseline.txt")
        with open(bad_bl, "w", encoding="utf-8") as f:
            f.write("LEDGER | REF_MISSING_FILE | 只有三段 | 理由\n")
        r8 = gate_check(root, led_rel, bad_bl)
        chk("⑧ 基线格式问题 ⇒ rc=1（不当成空基线）",
            r8["rc"] == RC_GATE_DEFECT and r8["problems"],
            f"rc={r8['rc']} problems={r8['problems']}")

    if bad:
        print(f"gate-selftest FAILED: {bad} 项失败")
        return 1
    print("gate-selftest OK: 门禁判据（基线往返 / 新增判红 / 点名 / 撤除复绿 / "
          "基线缺失 rc=3 / 基线过期 rc=1 / 格式问题 rc=1）全绿（8 组）")
    return 0


# ── CLI ──────────────────────────────────────────────────────────────────────

def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        prog="ledger_refs.py",
        description="台账引用体检：引用有效性 / 计数断言复算 / 零命中自检")
    ap.add_argument("--root", default=None,
                    help="源码根（默认取本脚本所在仓库根）")
    ap.add_argument("--ledger", default=DEFAULT_LEDGER,
                    help=f"台账相对路径（默认 {DEFAULT_LEDGER}）")
    ap.add_argument("--scan-all", action="store_true",
                    help="连同 txt/XN/*.md 其余各篇一起扫")
    ap.add_argument("--mode", default="all",
                    choices=["all", "refs", "claims", "zero"],
                    help="只跑某几个模式（默认全跑）")
    ap.add_argument("--top", type=int, default=30,
                    help="热点榜长度（默认 30）")
    ap.add_argument("--recipes", action="store_true",
                    help="打印门禁复算配方表（可审计）并退出")
    ap.add_argument("--baseline", default=None,
                    help="存量基线文件（比对本轮发现 ⇒ 只对新增判红）")
    ap.add_argument("--write-baseline", default=None,
                    help="把当前发现写成存量基线文件（自举生成，不得手写）")
    ap.add_argument("--baseline-round", default="W264",
                    help="基线登记轮次（写入基线文件）")
    ap.add_argument("--baseline-owner", default="工具组",
                    help="基线登记负责人（写入基线文件）")
    ap.add_argument("--recheck-gates", action="store_true",
                    help="复算台账里的门禁基线断言（会跑门禁脚本，只读）")
    ap.add_argument("--json", action="store_true", help="以 JSON 输出结果")
    ap.add_argument("--strict", action="store_true",
                    help="有发现即非零退出（默认只报告，不判红）")
    ap.add_argument("--gate", action="store_true",
                    help="门禁模式：只对**新增**失效引用判红（rc=1）；"
                         "环境/前置未就绪 rc=3（显式 SKIPPED）")
    ap.add_argument("--gate-baseline", default=None,
                    help=f"门禁基线文件（默认 <源码根>/{GATE_BASELINE_REL}）")
    ap.add_argument("--write-gate-baseline", action="store_true",
                    help="把当前失效引用写成**门禁基线**（自举生成，不得手写）")
    ap.add_argument("--gate-selftest", action="store_true",
                    help="只跑门禁判据的合成用例自测（不碰主树）")
    ap.add_argument("--selftest", action="store_true", help="只跑合成用例自测")
    args = ap.parse_args(argv)

    if args.recipes:
        print("门禁复算配方表（可审计；键 = 相对 tools/ 的脚本路径）：")
        for k, v in sorted(GATE_RECIPES.items()):
            print(f"  {k:26s} {' '.join(v)}")
        return 0

    if args.gate_selftest:
        return gate_selftest()

    if args.selftest:
        return selftest()

    # ── 门禁模式（`--gate` / `--write-gate-baseline`）──────────────────────
    # ★ 刻意**独立于**下面的通用分析路径 ⇒ rev2 的 `--strict` / `--baseline`
    #   语义逐字不受影响（派工明令不得削弱既有行为）。
    if args.gate or args.write_gate_baseline:
        root = args.root or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        ledger_rel = args.ledger.replace("\\", "/")
        baseline = gate_baseline_path(root, args.gate_baseline)
        if args.write_gate_baseline:
            if not os.path.isdir(root):
                print(f"ERROR: 源码根不存在：{root}", file=sys.stderr)
                return RC_GATE_ENV
            try:
                analysis = analyze(root, ledger_rel, False, False)
            except (FileNotFoundError, OSError) as exc:
                print(f"ERROR: 前置未就绪：{exc}", file=sys.stderr)
                return RC_GATE_ENV
            keys = gate_ref_keys(analysis)
            n = write_gate_baseline(baseline, keys, args.baseline_round,
                                    args.baseline_owner, ledger_rel)
            print(f"已写出门禁基线 {baseline}：{n} 条"
                  f"（自举生成；不得手写；存量只减不增）")
            return 0
        res = gate_check(root, ledger_rel, baseline)
        print(fmt_gate(res))
        return res["rc"]

    root = args.root or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if not os.path.isdir(root):
        print(f"ERROR: 源码根不存在：{root}", file=sys.stderr)
        return 2
    try:
        res = analyze(root, args.ledger.replace("\\", "/"), args.scan_all,
                      args.recheck_gates)
    except FileNotFoundError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    except OSError as exc:
        print(f"ERROR: 读取失败：{exc}", file=sys.stderr)
        return 2

    if args.mode != "all":
        if args.mode == "refs":
            res["claims"] = []
            res["gate_claims"] = []
        elif args.mode == "claims":
            res["refs"] = []
            res["zero"] = {"hashes": [], "literals": []}
        elif args.mode == "zero":
            res["refs"] = []
            res["claims"] = []
            res["gate_claims"] = []

    if args.json:
        payload = dict(res)
        payload["hotspots"] = [{"path": p, "line": l, "count": n}
                               for (p, l), n in res["hotspots"]]
        payload["path_hotspots"] = [{"path": p, "count": n}
                                    for p, n in res["path_hotspots"]]
        print(json.dumps(payload, ensure_ascii=False, indent=2))
    else:
        print(fmt_report(res, args.top))

    keys = finding_keys(res)
    if args.write_baseline:
        n = write_baseline(args.write_baseline, keys, args.baseline_round,
                           args.baseline_owner)
        print(f"已写出存量基线 {args.write_baseline}：{n} 条"
              f"（自举生成；不得手写；存量只减不增）")
        return 0
    baseline: dict = {"path": args.baseline, "known": [], "new": list(keys),
                      "stale": [], "problems": []}
    if args.baseline:
        bkeys, bproblems = read_baseline(args.baseline)
        hit = set(keys)
        baseline["known"] = [list(k) for k in keys if k in bkeys]
        baseline["new"] = [list(k) for k in keys if k not in bkeys]
        baseline["stale"] = [list(k) for k in sorted(bkeys - hit)]
        baseline["problems"] = bproblems
        if not args.json:
            print("")
            print("── 存量基线比对 ───────────────────────────────────────────────")
            print(f"基线文件: {args.baseline}")
            print(f"当前发现 {len(keys)} 项 ⇒ 已知存量 {len(baseline['known'])} / "
                  f"新出现 {len(baseline['new'])}")
            for k in baseline["new"]:
                print(f"  [新增] {k[0]} | {k[1]}")
            for k in baseline["stale"]:
                print(f"  [须删除] {k[0]} | {k[1]}（已不再命中 ⇒ 存量只减不增）")
            for p in baseline["problems"]:
                print(f"  [基线格式问题] {p}")

    if args.strict:
        findings = len(baseline["new"])
        if findings:
            print(f"\n--strict: {findings} 项发现 ⇒ 退出码 1")
            return 1
        if baseline["stale"]:
            print(f"\n--strict: 基线有 {len(baseline['stale'])} 条未命中条目"
                  "（存量只减不增）⇒ 退出码 1")
            return 1
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception:                      # noqa: BLE001 —— 明确非零退出，不吞异常
        import traceback
        traceback.print_exc()
        sys.exit(2)
