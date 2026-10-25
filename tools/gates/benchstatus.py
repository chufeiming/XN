#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   tools/gates/benchstatus.py
 *  模块:   tools/gates（门禁工程） / benchstatus（bench **实测状态**直方图核对）
 *  职责:   把 26 个 bench 套件的**实测状态**（跑出来的，不是登记出来的）冻结成
 *          常驻机器检查：实测直方图与冻结清单**双向**逐项比对，差集非空即红；
 *          并按**构型档位**（`xk-off`／`xk-on`）分档比对各自的冻结清单
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么必须有**（台账 D-274 · 编排条目 G-04）：
 *        bench 的 `Suite` 结构**没有 status 字段** ⇒ `xn_bench --list` 只反映
 *        「是否登记」（26 行全 `OK`）⇒ 而**真实跑**是 10 个 `XK_PENDING` ＋
 *        1 个 `PARTIAL`（其余 15 个 `OK`）⇒ ⇒ **状态是跑出来的，不是登记出来的**
 *        ⇒ ⇒ 「一个套件悄悄从 `OK` 掉到 `PARTIAL`」在 Dev 构型下**无人发现**
 *        ⇒ ⇒ 本门禁把这条**此前零机器检查**的事实变成常驻判据。
 *
 *      **四条判据**（缺一即红）：
 *        ① **双向逐项比对**：期望有而实际无 ⇒ 红；实际有而期望无 ⇒ 红；
 *           同一 id 的状态不符 ⇒ 红。
 *        ② **直方图逐档相等**：实测直方图与冻结直方图**逐档相等**。
 *        ③ **恒等式**：直方图各档之和**恒等于**套件总数（当前 15 ＋ 10 ＋ 1
 *           ＝ **26**）⇒ 工具自己验算并打印，不靠人读。
 *        ④ **严格 rc 恰为 1**：bench 进程在严格模式下的退出码必须**恰为 1**
 *           （「有套件未测成功 ⇒ 进程返 1」）⇒ ★ 这是本门禁**刻意**与仓库
 *           其它门禁（「rc=0 才绿」）不同的判据 ⇒ ctest 侧必须专门包装。
 *
 *      ★ **退出码契约（刻意与其它门禁不同；ctest 侧的包装见文件末）**：
 *          rc=1 → **绿态**（直方图与冻结一致 **且** 严格 rc 恰为 1）——**不是 0**；
 *          rc=2 → 判红（差集非空 / 直方图不等 / 恒等式不成立 / 严格 rc 不符 /
 *                 **喂进来的不是实测数据**——如 `--list` 输出）；
 *          rc=3 → 环境或前置未就绪（bench 不可用 / 冻结清单缺失 / 非 release
 *                 构型）⇒ ctest 侧 `SKIP_RETURN_CODE 3`
 *                 ⇒ **显式 SKIPPED**（不是失败，也不是静默绿）；
 *          rc=4 → 用法错误。
 *
 *      ★ **ctest 侧的包装（实测得出，不是推测）**：
 *        ctest 对「退出码非 0 **且** 输出命中 `PASS_REGULAR_EXPRESSION`」的测试
 *        判 **PASSED**（实测：cmake/ctest 4.2.3）⇒ ⇒ 故 ctest 侧用
 *        `PASS_REGULAR_EXPRESSION "GATE-VERDICT: GREEN rc=1"` 承接 rc=1。
 *        ⚠️ **不得用 `WILL_FAIL`**：实测 `WILL_FAIL` 会把 rc=2 的**判红一并
 *        放行** ⇒ 假绿 ⇒ 本门禁**只**用 PASS_REGULAR_EXPRESSION ＋
 *        SKIP_RETURN_CODE 两项。
 *
 *      **构型口径**：状态**必须在 release 构型下测**（G6 的唯一有效构型是
 *        release）⇒ 本工具读 bench 输出**自报**的 `# build_type` ⇒ 非 release
 *        ⇒ rc=3（显式跳过）。⚠️ `--list` 输出（只反映「是否登记」）**一律拒绝
 *        采信并判红**——它正是本门禁要堵的那条假绿路径。
 *
 *      **冻结清单**（`tools/gates/benchstatus-expect.txt`）**可被参数覆盖**
 *        （`--expect <路径>`）⇒ ★ 本工具**不含任何硬编码的期望值**（不写死
 *        「哪条是 PARTIAL」之类）⇒ 期望值只有一个事实源：那份清单。
 *
 *      ★ **构型分档（rev2 / W-5）——「不拿错基线比」**：
 *        `XN_WITH_XK=ON` 构型下 bench 的**实测状态**与 `XN_WITH_XK=OFF` **不同**
 *        （XK 缺席才测不到的规范路径，接上 XK 后才真的测得到 ⇒ 状态从
 *        `XK_PENDING` 变 `OK`）⇒ ⇒ 拿 `xk-off` 档的清单去比 XK=ON 的读数
 *        ⇒ **假红**（台账 D-295 ② 实测：状态不符 2 条）⇒ ⇒ 故本工具
 *        **按构型分档**（形态对齐 `tools/gates/output_baseline.py` 的 rev2/W256：
 *        `xk-off`／`xk-on` 两档）：
 *        · **档位 → 清单**：`xk-off` → `tools/gates/benchstatus-expect.txt`
 *          （**既有冻结清单，逐字节不动**）；`xk-on` →
 *          `tools/gates/benchstatus-expect-xk-on.txt`（**rev2 已按真实读数
 *          采集**：XK 0.13.0 装在仓外前缀 ⇒ `XN_WITH_XK=ON` 实测直方图
 *          **OK=18 ／ XK_PENDING=8 ／ PARTIAL=1**，与 `xk-off` 档**只差 P-04**）。
 *        · **构型由构建系统显式传入**（`--config xk-off|xk-on`）⇒ **门禁不许猜**
 *          （猜 = 拿错基线比 = 假红/假绿）。
 *        · **清单自带档位**：清单可写 `CONFIG | <档位>` 行（**可选**、至多一条）
 *          ⇒ 工具据此核对「声明的构型」与「清单的档位」⇒ 不一致 ⇒ **判红**
 *          （★ 「拿错基线比」⇒ 假红/假绿**二者都更坏**）。
 *        · **该档清单尚未拍摄 ⇒ 显式 SKIP**：声明了 `xk-on` 而该档清单**不存在**
 *          ⇒ rc=3（**显式 SKIPPED**：不是失败，也不是静默绿）＋ 明写
 *          「该构型的冻结基线尚未拍摄」⇒ **绝不**回退去比 `xk-off` 的清单。
 *        · **默认行为零变化**：**不给 `--config`** ⇒ 沿用 `xk-off` 档清单，
 *          **输出与 rev1 逐字一致** ⇒ 既有清单**不需要**重拍。
 *        · **采集模式** `--write-expect <路径>`：把本次**实测**状态写成该档
 *          冻结清单（自带 `CONFIG | <档位>` 行）⇒ **已存在则拒绝覆盖**。
 *
 *  依赖:   Python 3.8+（仅标准库 argparse/json/re/subprocess/sys/tempfile/pathlib）
 *  导出:   CLI：benchstatus.py --bench <xn_bench> [--expect <清单>] [--root <根>]
 *          CLI：benchstatus.py --bench-output <已产出的 bench 报告> [...]
 *          CLI：benchstatus.py [--config xk-off|xk-on] [--write-expect <清单>]
 *          CLI：benchstatus.py --selftest
 *  不变量: ① 期望值**只**来自冻结清单，本工具不硬编码任何 id→status；
 *          ② 直方图之和恒等于套件总数（恒等式由工具自己验算并打印）；
 *          ③ 绿态的退出码恒为 **1**（刻意），ctest 侧靠 PASS_REGULAR_EXPRESSION 承接；
 *          ④ 环境未就绪一律 rc=3（**不判红，也不假绿**）；
 *          ⑤ 构型档位**只**由 `--config` 显式声明；声明与清单档位不一致 ⇒ 判红；
 *             该档清单缺失 ⇒ rc=3 ＋ 明写「尚未拍摄」，**绝不**回退去比别的档。
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev2  （W-5 · D-295 ⑤ 基建债）**新增 `--config` 构型分档**：
 *                   背景：`XN_WITH_XK=ON` 构型下 bench 的实测状态与
 *                   `XN_WITH_XK=OFF` **不同** ⇒ 拿同一份清单去比 ⇒ **假红**
 *                   ⇒ ⇒ 本工具按构型分档（形态对齐 `output_baseline.py` 的 rev2）。
 *                   ★ **默认行为零变化**：不给 `--config` ⇒ 输出与 rev1
 *                   **逐字一致** ⇒ 既有 `benchstatus-expect.txt` **逐字节不动**。
 *                   ★ **不拿错基线比**：声明的构型与清单档位不一致 ⇒ **判红**；
 *                     该档清单不存在 ⇒ rc=3 ＋ 明写「尚未拍摄」（**不回落**）。
 *                   ★ **清单格式扩展**：`CONFIG | <档位>` 行（**可选**、至多一条）
 *                     ⇒ 既有清单无此行 ⇒ 仍按 `xk-off` 档解读（**向后兼容**）。
 *      2026-10-24  rev1  （D-274 · G-04）初版：把 26 个套件的实测状态直方图
 *                   变成常驻机器检查（冻结清单 + 双向差集 + 恒等式 + 严格 rc）。
 *==============================================================================
"""

from __future__ import annotations

import argparse
import io
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

TOOL_DIR = Path(__file__).resolve().parent
ROOT = TOOL_DIR.parent.parent

# ── 构型档位（rev2 / W-5；形态对齐 `tools/gates/output_baseline.py` 的 rev2）──
#: 构型标识。**由构建系统显式传入**（CMake 传 `XN_WITH_XK` 的实际取值）⇒
#: 门禁**不许猜**（猜 = 拿错基线比 = 假红/假绿）。
CONFIG_XK_OFF = "xk-off"
CONFIG_XK_ON = "xk-on"
CONFIGS = (CONFIG_XK_OFF, CONFIG_XK_ON)

#: 档位 → 冻结清单的**仓库相对路径**（默认解析用；**单一真源**）。
#: ⚠️ `xk-off` 那份是 **rev1 冻结的原始清单** ⇒ **逐字节不得改动**。
EXPECT_RELS = {
    CONFIG_XK_OFF: "tools/gates/benchstatus-expect.txt",
    CONFIG_XK_ON: "tools/gates/benchstatus-expect-xk-on.txt",
}

#: 档位 → 冻结清单的**文件名**（判「清单属于哪一档」时用；由 `EXPECT_RELS` 派生）。
EXPECT_FILES = {cfg: rel.rsplit("/", 1)[-1] for cfg, rel in EXPECT_RELS.items()}

#: 冻结清单的默认位置（仓库相对路径；**可被 --expect 覆盖**）。
DEFAULT_EXPECT_REL = EXPECT_RELS[CONFIG_XK_OFF]

#: 清单里的**档位声明行**（**可选**、至多一条）：`CONFIG | <档位>`。
#: ★ 既有清单**没有**这一行 ⇒ 仍按 `xk-off` 档解读（**向后兼容** ⇒ 既有冻结
#: 清单**逐字节不动**）。
CONFIG_RULE = "CONFIG"

# ── bench 报告的解析契约 ─────────────────────────────────────────────────────
# 与 `tools/benchgate.py` 同源：`bench/Bench.cpp` 的 `PrintMeta()` / `RunBench()`
# 打印 12 列数据行；rev1 的 9 列旧格式一并兼容。
RE_ROW_12 = re.compile(r"^(?P<id>[^|]+)\|(?P<name>[^|]*)\|(?P<metric>[^|]*)\|"
                        r"(?P<target>[^|]*)\|(?P<wmin>[^|]*)\|(?P<wmed>[^|]*)\|"
                        r"(?P<wmax>[^|]*)\|(?P<cmin>[^|]*)\|(?P<cmed>[^|]*)\|"
                        r"(?P<cmax>[^|]*)\|(?P<samples>[^|]*)\|(?P<status>[^|]*)$")
RE_ROW_9 = re.compile(r"^(?P<id>[^|]+)\|(?P<name>[^|]*)\|(?P<metric>[^|]*)\|"
                       r"(?P<target>[^|]*)\|(?P<min>[^|]*)\|(?P<med>[^|]*)\|"
                       r"(?P<max>[^|]*)\|(?P<samples>[^|]*)\|(?P<status>[^|]*)$")
RE_META = re.compile(r"^#\s*(?P<key>[A-Za-z_][A-Za-z0-9_ ]*?)\s*:\s*(?P<val>.*)$")

#: `--list` 输出的标识行 —— 它只反映「是否登记」，**不是实测状态** ⇒ 一律拒绝。
LIST_MARKER = "XN bench suites (listed)"

#: 状态取值全集（`bench/Bench.cpp` 的 `StatusText()` ＋ `MISSING`）。
VALID_STATUS = ("OK", "XK_PENDING", "PARTIAL", "NOT_IMPL", "FAIL", "MISSING")

#: 直方图的**规范状态序**（输出顺序固定 ⇒ 两次输出可逐字比对）。
CANON_STATUS_ORDER = ("OK", "XK_PENDING", "PARTIAL", "NOT_IMPL", "FAIL", "MISSING")

# ── 冻结清单格式（与 `tools/gates/gatereg-expect.txt` 同形："裸条目进不来"）──
#   SUITE | <套件 id> | <实测状态>            （3 段，一行一条，不得折行）
#   COUNT | <套件数>   | <期望严格 rc>        （3 段，恰好一条）
#   CONFIG | <构型档位>                        （2 段，**可选**、至多一条；rev2）
SUITE_SEGMENTS = 3
COUNT_SEGMENTS = 3
CONFIG_SEGMENTS = 2

# ── 退出码契约 ───────────────────────────────────────────────────────────────
RC_GREEN = 1      # ★ 绿态（刻意不是 0）
RC_RED = 2        # 判红
RC_ENV = 3        # 环境/前置未就绪 ⇒ ctest 侧显式 SKIPPED
RC_USAGE = 4      # 用法错误

#: 判词行（ctest 侧 `PASS_REGULAR_EXPRESSION "GATE-VERDICT: GREEN rc=1"` 命中它）。
VERDICT_PREFIX = "GATE-VERDICT:"

#: 本门禁唯一有效的构型（与 `cmake/XNGates.cmake` 的 release 口径一致）。
REQUIRED_BUILD_TYPE = "release"


class ToolError(Exception):
    """工具内部的可预期错误（**只用于把一条错误带到调用点**，不是控制流）。"""

    def __init__(self, kind: str, message: str) -> None:
        """记录错误类别与文案。

        @param kind `env` / `red` / `usage` —— 决定退出码（3 / 2 / 4）。
        @param message 人可读的原因。
        """
        super().__init__(message)
        self.kind = kind
        self.message = message


# ── 解析：bench 文本报告 ─────────────────────────────────────────────────────
def parse_bench_text(text: str) -> Tuple[Dict[str, str], Dict[str, str], List[str]]:
    """解析 bench 文本报告 ⇒ (元数据, {id: status}, 错误列表)。

    **只认数据行**（12 列 / 9 列旧格式）⇒ `--list` 那种 5 列清单行**不被采信**
    （它只反映「是否登记」，正是本门禁要堵的假绿路径）。
    """
    meta: Dict[str, str] = {}
    statuses: Dict[str, str] = {}
    errors: List[str] = []
    if LIST_MARKER in text:
        errors.append("喂进来的是 `--list` 输出（只反映「是否登记」，26 行全 OK）"
                      "——它**不是实测状态** ⇒ 拒绝采信")
        return meta, statuses, errors
    for raw in text.split("\n"):
        line = raw.rstrip("\r")
        if not line.strip():
            continue
        if line.lstrip().startswith("#"):
            m = RE_META.match(line.strip())
            if m:
                key = m.group("key").strip()
                if key and key != "columns":
                    meta[key] = m.group("val").strip()
            continue
        m = RE_ROW_12.match(line) or RE_ROW_9.match(line)
        if not m:
            continue
        cid = m.group("id").strip()
        status = m.group("status").strip() or "OK"
        if cid in statuses:
            errors.append(f"套件 id 重复：{cid}（bench 输出里出现两次）")
            continue
        if status not in VALID_STATUS:
            errors.append(f"套件 {cid} 的状态取值非法：`{status}`"
                          f"（合法取值：{' / '.join(VALID_STATUS)}）")
            continue
        statuses[cid] = status
    return meta, statuses, errors


# ── 解析：冻结清单 ───────────────────────────────────────────────────────────
def parse_expect_file(path: Path) -> Tuple[Dict[str, str], int, int, Optional[str]]:
    """解析冻结清单 ⇒ ({id: status}, 期望套件数, 期望严格 rc, 声明的构型档位)。

    @exception ToolError `red`（清单格式坏 ⇒ 判红）/ `env`（清单缺失 ⇒ 跳过）。

    ★ **`CONFIG | <档位>` 行是可选的**（rev2）：**至多一条**；既有清单**没有**
    这一行 ⇒ 返回的档位为 `None` ⇒ 由 `baseline_config()` 按文件名/兜底判定
    （既有 `benchstatus-expect.txt` ⇒ `xk-off` 档 ⇒ **向后兼容**）。
    """
    if not path.is_file():
        raise ToolError("env", f"冻结清单不存在：{path}"
                              "（⇒ 环境/前置未就绪 ⇒ 显式 SKIPPED，不判红也不假绿）")
    expected: Dict[str, str] = {}
    counts: List[Tuple[int, int]] = []
    configs: List[str] = []
    try:
        raw = path.read_text(encoding="utf-8")
    except OSError as exc:
        raise ToolError("env", f"冻结清单读不出来：{path}（{exc}）") from None
    for lineno, line in enumerate(raw.split("\n"), 1):
        text = line.strip()
        if not text or text.startswith("#"):
            continue
        parts = [p.strip() for p in text.split("|")]
        rule = parts[0]
        if rule == "SUITE":
            if len(parts) != SUITE_SEGMENTS:
                raise ToolError("red", f"{path}:{lineno}: SUITE 行须 {SUITE_SEGMENTS} 段"
                                       "（SUITE | <套件 id> | <实测状态>），"
                                       f"实为 {len(parts)} 段")
            cid, status = parts[1], parts[2]
            if not cid:
                raise ToolError("red", f"{path}:{lineno}: SUITE 行的套件 id 为空")
            if status not in VALID_STATUS:
                raise ToolError("red", f"{path}:{lineno}: 套件 {cid} 的状态取值非法："
                                       f"`{status}`")
            if cid in expected:
                raise ToolError("red", f"{path}:{lineno}: 套件 id 重复：{cid}")
            expected[cid] = status
        elif rule == "COUNT":
            if len(parts) != COUNT_SEGMENTS:
                raise ToolError("red", f"{path}:{lineno}: COUNT 行须 {COUNT_SEGMENTS} 段"
                                       "（COUNT | <套件数> | <期望严格 rc>），"
                                       f"实为 {len(parts)} 段")
            try:
                counts.append((int(parts[1]), int(parts[2])))
            except ValueError:
                raise ToolError("red", f"{path}:{lineno}: COUNT 行的两个数字必须"
                                       "是整数") from None
        elif rule == CONFIG_RULE:
            if len(parts) != CONFIG_SEGMENTS:
                raise ToolError("red", f"{path}:{lineno}: CONFIG 行须 {CONFIG_SEGMENTS} 段"
                                       "（CONFIG | <构型档位>），"
                                       f"实为 {len(parts)} 段")
            cfg = parts[1]
            if cfg not in CONFIGS:
                raise ToolError("red", f"{path}:{lineno}: CONFIG 行的构型档位非法："
                                       f"`{cfg}`（合法取值：{' / '.join(CONFIGS)}）")
            configs.append(cfg)
        else:
            raise ToolError("red", f"{path}:{lineno}: 规则号须为 SUITE / COUNT / CONFIG，"
                                   f"实为 `{rule}`")
    if len(counts) != 1:
        raise ToolError("red", f"{path}: COUNT 行须**恰好一条**，实为 {len(counts)} 条")
    if len(configs) > 1:
        raise ToolError("red", f"{path}: CONFIG 行须**至多一条**，实为 {len(configs)} 条")
    total, expect_rc = counts[0]
    if total != len(expected):
        raise ToolError("red", f"{path}: COUNT 行声明 {total} 条套件，"
                               f"实有 {len(expected)} 条 ⇒ 清单自相矛盾")
    if expect_rc < 0:
        raise ToolError("red", f"{path}: COUNT 行的期望严格 rc 不得为负：{expect_rc}")
    declared = configs[0] if configs else None
    return expected, total, expect_rc, declared


def baseline_config(path: Path, declared: Optional[str]) -> str:
    """冻结清单的**档位身份** ⇒ 这份清单属于哪一档（rev2）。

    **判定序（三级，逐级兜底）**：① 清单里的 `CONFIG | <档位>` 行（**内容优先**，
    不受文件名影响）；② 清单的**文件名**命中 `EXPECT_FILES` 的某一档；③ 都没有
    ⇒ 兜底 `xk-off`（**legacy 档**：既有清单既无 `CONFIG` 行、文件名也正是
    `benchstatus-expect.txt` ⇒ ② 已覆盖；③ 只是最后的兜底）。

    ★ 遍历**按 `CONFIGS` 的固定序**（不依赖字典/集合的迭代序 ⇒ 确定性）。
    """
    if declared is not None:
        return declared
    for cfg in CONFIGS:
        if path.name == EXPECT_FILES[cfg]:
            return cfg
    return CONFIG_XK_OFF


# ── 直方图 ───────────────────────────────────────────────────────────────────
def histogram(statuses: Dict[str, str]) -> Dict[str, int]:
    """{id: status} ⇒ {status: 条数}。"""
    hist: Dict[str, int] = {}
    for status in statuses.values():
        hist[status] = hist.get(status, 0) + 1
    return hist


def ordered_hist(hist: Dict[str, int]) -> List[Tuple[str, int]]:
    """直方图按**规范状态序**排序（其余状态按字母序追加）⇒ 输出稳定可比对。"""
    keys = [s for s in CANON_STATUS_ORDER if s in hist]
    keys += sorted(k for k in hist if k not in CANON_STATUS_ORDER)
    return [(k, hist[k]) for k in keys]


def hist_text(hist: Dict[str, int]) -> str:
    """直方图的一行文本（如 `OK=15  XK_PENDING=10  PARTIAL=1`）。"""
    return "  ".join(f"{k}={v}" for k, v in ordered_hist(hist))


def identity_text(hist: Dict[str, int]) -> str:
    """恒等式的一行文本（如 `15 (OK) + 10 (XK_PENDING) + 1 (PARTIAL) = 26`）。"""
    parts = [f"{v} ({k})" for k, v in ordered_hist(hist)]
    return " + ".join(parts) + f" = {sum(hist.values())}"


# ── 核对 ─────────────────────────────────────────────────────────────────────
def judge(actual: Dict[str, str], expected: Dict[str, str], total: int,
          strict_rc: int, expect_rc: int) -> Tuple[List[str], Dict[str, int]]:
    """双向比对 + 直方图 + 恒等式 + 严格 rc ⇒ (违例列表, 实测直方图)。

    **判据**（缺一即红）：① 双向逐项比对；② 直方图逐档相等；
    ③ 恒等式（各档之和 == 套件总数 == 实际条数）；④ 严格 rc 恰等于期望值。
    """
    viol: List[str] = []
    missing = [cid for cid in expected if cid not in actual]
    extra = [cid for cid in actual if cid not in expected]
    mismatch = [(cid, expected[cid], actual[cid]) for cid in expected
                if cid in actual and expected[cid] != actual[cid]]
    if missing:
        viol.append("① 期望有而实际无（套件消失/未跑）：" + "、".join(sorted(missing)))
    if extra:
        viol.append("① 实际有而期望无（多出未登记的套件）：" + "、".join(sorted(extra)))
    if mismatch:
        viol.append("① 状态不符：" + "、".join(
            f"{cid}（期望 {exp} / 实测 {act}）" for cid, exp, act in sorted(mismatch)))
    hist_actual = histogram(actual)
    hist_expected = histogram(expected)
    if hist_actual != hist_expected:
        viol.append("② 直方图不等：实测 " + hist_text(hist_actual)
                    + " ／ 冻结 " + hist_text(hist_expected))
    n_actual = sum(hist_actual.values())
    if n_actual != total:
        viol.append(f"③ 恒等式不成立：直方图各档之和 {n_actual} ≠ 套件总数 {total}")
    if strict_rc != expect_rc:
        viol.append(f"④ 严格 rc 不符：实测 {strict_rc} ≠ 期望 {expect_rc}"
                    "（严格模式：有套件未测成功 ⇒ bench 进程返 1）")
    return viol, hist_actual


# ── 跑 bench ─────────────────────────────────────────────────────────────────
def run_bench(exe: Path, samples: int, warmup: int,
              timeout: int) -> Tuple[int, str, str]:
    """跑一次 bench ⇒ (退出码, stdout, stderr)。"""
    cmd = [str(exe), "--samples", str(samples), "--warmup", str(warmup)]
    try:
        proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                              timeout=timeout)
    except FileNotFoundError:
        raise ToolError("env", f"bench 可执行文件不存在：{exe}") from None
    except PermissionError:
        raise ToolError("env", f"bench 可执行文件不可执行：{exe}") from None
    except subprocess.TimeoutExpired:
        raise ToolError("env", f"bench 运行超时（>{timeout}s）：{exe}") from None
    except OSError as exc:
        raise ToolError("env", f"bench 运行失败：{exe}（{exc}）") from None
    return (proc.returncode,
            proc.stdout.decode("utf-8", "replace"),
            proc.stderr.decode("utf-8", "replace"))


def derived_strict_rc(statuses: Dict[str, str]) -> int:
    """由实测状态推出的严格 rc（∃ 非 OK ⇒ 1，否则 0）——bench 的 strict 语义。"""
    return 1 if any(s != "OK" for s in statuses.values()) else 0


# ── 采集模式：把实测状态写成冻结清单（rev2）──────────────────────────────────
def format_expect(statuses: Dict[str, str], config: str, expect_rc: int) -> str:
    """把实测状态写成冻结清单文本（`CONFIG` 行 ＋ `SUITE` 行 ＋ `COUNT` 行）。

    ★ 清单**自带档位**（`CONFIG | <档位>` 行）⇒ 工具据此核对「声明的构型」与
    「清单的档位」⇒ 不一致 ⇒ 判红（★ 防「拿错基线比」）。
    """
    lines = [
        "# XN bench **实测状态**冻结清单（由 tools/gates/benchstatus.py",
        "#   --write-expect 采集）",
        "#",
        "# ★ 本清单**只**适用于它自己声明的构型档位 ⇒ **换构型必须重拍**",
        "#   （★ 不得拿别的档的清单去比 ⇒ 假红/假绿，**二者都更坏**）。",
        "# 构型：%s" % config,
        "# 采集：`xn_bench --samples 1 --warmup 0`（**状态与采样数无关**：状态是",
        "#       套件入口的返回值，采样数只影响耗时；本门禁不比对任何耗时）",
        "# 构型口径：**release**（本门禁唯一有效构型）",
        "#",
        "# CONFIG | <构型档位>            （2 段；工具据此核对「声明的构型」）",
        "CONFIG | %s" % config,
        "#",
        "# SUITE | <套件 id> | <实测状态>  （3 段，一行一条，不得折行）",
    ]
    for cid in statuses:                    # ★ 按实测出现顺序（= bench 登记顺序）
        lines.append("SUITE | %s | %s" % (cid, statuses[cid]))
    lines.append("#")
    lines.append("# COUNT | <套件数> | <期望严格 rc>   （3 段，恰好一条）")
    lines.append("COUNT | %d | %d" % (len(statuses), expect_rc))
    return "\n".join(lines) + "\n"


def capture_expect(expect_path: Path, bench: Optional[Path],
                   bench_output: Optional[Path], samples: int, warmup: int,
                   timeout: int, build_type: Optional[str], out,
                   config: str) -> int:
    """采集模式 ⇒ 把本次**实测**状态写成该构型档的冻结清单 ⇒ 退出码（0 成功）。

    **拒写条件**（与门禁同一口径）：① 目标已存在（护住既有冻结清单）；
    ② bench 输出不可采信；③ 非 release 构型；④ 严格 rc 与实测状态不自洽。

    @exception ToolError `red`（判据不过 ⇒ 拒写）/ `env`（环境未就绪）/ `usage`。
    """
    print("════ XN bench 实测状态冻结清单 · 采集模式（%s 档）════════════════" % config,
          file=out)
    if expect_path.exists():
        raise ToolError("usage", f"目标已存在，拒绝覆盖：{expect_path}"
                                "（★ 既有冻结清单**逐字节不得改动**；"
                                "请先删除它或改用别的路径）")
    bench_rc: Optional[int] = None
    if bench_output is not None:
        if not bench_output.is_file():
            raise ToolError("env", f"bench 报告文件不存在：{bench_output}")
        text = bench_output.read_text(encoding="utf-8", errors="replace")
        print(f"[来源] 已产出的 bench 报告：{bench_output}", file=out)
    else:
        if bench is None:
            raise ToolError("usage", "既没有 --bench 也没有 --bench-output")
        bench_rc, text, err = run_bench(bench, samples, warmup, timeout)
        print(f"[来源] bench 二进制：{bench}", file=out)
        print(f"[来源] bench 退出码（严格模式）：{bench_rc}", file=out)
    meta, statuses, parse_errors = parse_bench_text(text)
    if parse_errors:
        for msg in parse_errors:
            print(f"[解析] {msg}", file=out)
        raise ToolError("red", "bench 输出不可采信 ⇒ **拒绝写基线**"
                              "（写出来的基线是假的）")
    actual_type = meta.get("build_type", "").strip()
    effective = (actual_type or build_type or "").strip()
    if effective.lower() != REQUIRED_BUILD_TYPE:
        raise ToolError("env", f"build_type = `{effective or '(未知)'}`（要求 "
                               f"`{REQUIRED_BUILD_TYPE}`）⇒ **拒绝**在非 release "
                               "构型下采集冻结清单")
    derived = derived_strict_rc(statuses)
    if bench_rc is not None and bench_rc != derived:
        raise ToolError("red", f"bench 退出码 {bench_rc} 与实测状态推出的 {derived} "
                               "不自洽 ⇒ **拒绝写基线**")
    try:
        expect_path.write_text(format_expect(statuses, config, derived),
                                encoding="utf-8")
    except OSError as exc:
        raise ToolError("env", f"冻结清单写不出来：{expect_path}（{exc}）") from None
    hist = histogram(statuses)
    print(f"[采集] 已写出冻结清单：{expect_path}（{len(statuses)} 条，"
          f"期望严格 rc={derived}）", file=out)
    print(f"[采集] 实测直方图：{hist_text(hist)}        合计 {len(statuses)}", file=out)
    print(f"[采集] 构型档位：{config}（清单已写 `CONFIG | {config}` 行）", file=out)
    return 0


# ── 主流程 ───────────────────────────────────────────────────────────────────
def run_gate(expect_path: Path, bench: Optional[Path],
             bench_output: Optional[Path], samples: int, warmup: int,
             timeout: int, build_type: Optional[str], out,
             config: Optional[str] = None) -> int:
    """跑一遍门禁判据 ⇒ 退出码（1 绿 / 2 红 / 3 环境未就绪 / 4 用法错）。

    @param expect_path 冻结清单路径（**期望值的唯一事实源**）。
    @param bench `xn_bench` 可执行文件（与 `bench_output` 二选一）。
    @param bench_output 已产出的 bench 文本报告（与 `bench` 二选一）。
    @param samples/warmup 跑 bench 时的采样数/预热数（**只影响耗时，不影响状态**）。
    @param timeout 跑 bench 的超时（秒）。
    @param build_type 构建系统**声明**的构型（可选；给了就与 bench 自报的核对）。
    @param out 输出流。
    @param config **声明**的构型档位（rev2；`None` = **未声明** ⇒ 旧行为：
        沿用 `xk-off` 档清单，**不**做档位自检、**输出与 rev1 逐字一致**）。
    """
    print("════ XN bench 实测状态直方图门禁（D-274 · G-04）════════════════════",
          file=out)
    try:
        expected, total, expect_rc, declared = parse_expect_file(expect_path)
    except ToolError as exc:
        msg = exc.message
        reason = "冻结清单缺失"
        if config is not None and not expect_path.is_file():
            # ★ rev2：该构型的清单**尚未拍摄** ⇒ 显式 SKIP（不是失败，也不是静默绿）
            #   ⇒ ★ **绝不**回退去比别的档的清单（那是「拿错基线比」⇒ 假红/假绿）。
            msg = (f"构型 `{config}` 的冻结基线**尚未拍摄**：{expect_path} 不存在"
                   "（★ **不得**拿别的档的清单代替比 —— 那是**拿错基线比**"
                   "⇒ 假红/假绿，**二者都更坏**）")
            reason = f"构型 {config} 的冻结基线尚未拍摄"
        print(f"[冻结] {msg}", file=out)
        if exc.kind == "env":
            print(f"{VERDICT_PREFIX} SKIP rc={RC_ENV} 原因={reason}", file=out)
            return RC_ENV
        print(f"{VERDICT_PREFIX} RED rc={RC_RED} violations=1 "
              "（冻结清单格式非法）", file=out)
        return RC_RED
    if config is not None:
        # ★ rev2：**声明的构型**必须与**清单的档位**一致 ⇒ 否则是「拿错基线比」。
        identity = baseline_config(expect_path, declared)
        if identity != config:
            print(f"[构型] **拿错基线比**：声明 `--config {config}`，但冻结清单 "
                  f"{expect_path} 属于 `{identity}` 档 ⇒ 拒绝对比"
                  "（★ 假红/假绿**二者都更坏**）", file=out)
            print(f"{VERDICT_PREFIX} RED rc={RC_RED} violations=1 "
                  "（声明的构型与冻结清单的档位不符）", file=out)
            return RC_RED
        print(f"[构型] 声明档位 {config} · 清单档位 {identity} ⇒ 档位自检通过",
              file=out)
    print(f"[冻结] 清单：{expect_path}（{len(expected)} 条，期望严格 rc={expect_rc}）",
          file=out)

    # ── 取实测数据 ──────────────────────────────────────────────────────────
    bench_rc: Optional[int] = None
    if bench_output is not None:
        if not bench_output.is_file():
            raise ToolError("env", f"bench 报告文件不存在：{bench_output}")
        text = bench_output.read_text(encoding="utf-8", errors="replace")
        print(f"[来源] 已产出的 bench 报告：{bench_output}", file=out)
        print("[来源] 严格 rc 由**实测状态**推出（无进程退出码可读）", file=out)
    else:
        if bench is None:
            raise ToolError("usage", "既没有 --bench 也没有 --bench-output")
        cmd = f"{bench} --samples {samples} --warmup {warmup}"
        print(f"[来源] bench 二进制：{bench}", file=out)
        print(f"[来源] bench 命令：{cmd}", file=out)
        bench_rc, text, err = run_bench(bench, samples, warmup, timeout)
        print(f"[来源] bench 退出码（严格模式）：{bench_rc}", file=out)
        if err.strip():
            print(f"[来源] bench stderr：{err.strip()[:400]}", file=out)

    meta, actual, parse_errors = parse_bench_text(text)
    if parse_errors:
        for msg in parse_errors:
            print(f"[解析] {msg}", file=out)
        print(f"{VERDICT_PREFIX} RED rc={RC_RED} violations={len(parse_errors)} "
              "（bench 输出不可采信）", file=out)
        return RC_RED

    # ── 构型口径：状态必须在 release 构型下测 ───────────────────────────────
    actual_type = meta.get("build_type", "").strip()
    if build_type and actual_type and build_type.lower() != actual_type.lower():
        print(f"[构型] 构型自检不一致：构建系统声明 `{build_type}`，"
              f"bench 自报 `{actual_type}` ⇒ 不许猜 ⇒ 判红", file=out)
        print(f"{VERDICT_PREFIX} RED rc={RC_RED} violations=1 （构型声明与实测不符）",
              file=out)
        return RC_RED
    effective = (actual_type or build_type or "").strip()
    if effective.lower() != REQUIRED_BUILD_TYPE:
        print(f"[构型] build_type = `{effective or '(未知)'}`（要求 "
              f"`{REQUIRED_BUILD_TYPE}`）⇒ 本门禁**只认 release 构型** ⇒ "
              "显式跳过（不是失败，也不是静默绿）", file=out)
        print(f"{VERDICT_PREFIX} SKIP rc={RC_ENV} 原因=非 release 构型", file=out)
        return RC_ENV
    print(f"[构型] build_type = {effective} ⇒ 构型自检通过", file=out)

    # ── 严格 rc ─────────────────────────────────────────────────────────────
    derived = derived_strict_rc(actual)
    if bench_rc is None:
        strict_rc = derived
        rc_source = "由实测状态推出"
    else:
        strict_rc = bench_rc
        rc_source = "bench 进程退出码"
        if bench_rc != derived:
            print(f"[严格] ⚠️ bench 退出码 {bench_rc} 与实测状态推出的 {derived} "
                  "不自洽 ⇒ 判红", file=out)
            print(f"{VERDICT_PREFIX} RED rc={RC_RED} violations=1 "
                  "（严格 rc 与实测状态不自洽）", file=out)
            return RC_RED
    print(f"[严格] 严格 rc = {strict_rc}（来源：{rc_source}；"
          f"期望 {expect_rc}）", file=out)

    # ── 判据 ────────────────────────────────────────────────────────────────
    viol, hist_actual = judge(actual, expected, total, strict_rc, expect_rc)
    hist_expected = histogram(expected)

    print("", file=out)
    print("── 实测状态逐条清单（%d 条，来源：bench 实际输出）────────────" % len(actual),
          file=out)
    print("   %-4s %-7s %-13s %-13s %s" % ("#", "id", "实测状态", "冻结状态", "判定"),
          file=out)
    for idx, cid in enumerate(sorted(actual, key=lambda c: _sort_key(c, expected)), 1):
        act = actual[cid]
        exp = expected.get(cid, "(未登记)")
        mark = "✓" if (cid in expected and expected[cid] == act) else "✗"
        print("   %-4d %-7s %-13s %-13s %s" % (idx, cid, act, exp, mark), file=out)

    print("", file=out)
    print("── 直方图 ────────────────────────────────────────────────", file=out)
    print("  实测：" + hist_text(hist_actual) + "        合计 %d" % sum(hist_actual.values()),
          file=out)
    print("  冻结：" + hist_text(hist_expected) + "        合计 %d"
          % sum(hist_expected.values()), file=out)
    ident = identity_text(hist_actual)
    ident_ok = sum(hist_actual.values()) == total
    print("  恒等式：%s  %s" % (ident, "✓" if ident_ok else "✗"), file=out)

    print("", file=out)
    print("── 判据 ──────────────────────────────────────────────────", file=out)
    print("  ① 双向逐项比对：期望有而实际无 %d 条；实际有而期望无 %d 条；状态不符 %d 条"
          % (len([c for c in expected if c not in actual]),
             len([c for c in actual if c not in expected]),
             len([c for c in actual if c in expected
                  and expected[c] != actual[c]])), file=out)
    print("  ② 直方图：%s" % ("实测 == 冻结 ⇒ 一致" if hist_actual == hist_expected
                             else "实测 ≠ 冻结 ⇒ 不一致"), file=out)
    print("  ③ 恒等式：%d %s %d" % (sum(hist_actual.values()),
                                   "==" if ident_ok else "!=", total), file=out)
    print("  ④ 严格 rc：实测 %d %s 期望 %d"
          % (strict_rc, "==" if strict_rc == expect_rc else "!=", expect_rc), file=out)

    if viol:
        print("", file=out)
        print("── 违例 ──────────────────────────────────────────────────", file=out)
        for v in viol:
            print("  ✗ " + v, file=out)
        print(f"{VERDICT_PREFIX} RED rc={RC_RED} {hist_text(hist_actual)} "
              f"total={sum(hist_actual.values())} violations={len(viol)}", file=out)
        return RC_RED

    print(f"{VERDICT_PREFIX} GREEN rc={strict_rc} {hist_text(hist_actual)} "
          f"total={sum(hist_actual.values())}", file=out)
    return RC_GREEN


def _sort_key(cid: str, expected: Dict[str, str]) -> Tuple[int, str]:
    """清单排序：冻结清单里的按清单序在前，其余按字母序追加。"""
    order = list(expected.keys())
    if cid in order:
        return (order.index(cid), "")
    return (len(order), cid)


# ── 自测（**自造数据驱动**，不依赖真实 bench 产物）─────────────────────────────
def _synthetic_report(ids: Sequence[str], statuses: Sequence[str],
                      build_type: str = "Release") -> str:
    """造一份 bench 形态的文本报告（12 列数据行 ＋ 元数据块）。"""
    lines = ["# XN bench report v1",
             "# build_type : %s" % build_type,
             "# compiler   : synthetic-fixture",
             "# cpu_model  : synthetic-fixture",
             "# cpu_cores  : 8",
             "# samples    : 1",
             "# warmup     : 0",
             "# size       : medium",
             "# aggregate  : min",
             "# load1      : 1.00",
             "# columns    : id|name|metric|target|wall_min_ms|wall_median_ms"
             "|wall_max_ms|cpu_min_ms|cpu_median_ms|cpu_max_ms|samples|status"]
    for cid, status in zip(ids, statuses):
        if status == "OK":
            timing = "1.000|1.000|1.000|1.000|1.000|1.000|1"
        else:
            timing = "-|-|-|-|-|-|1"
        lines.append("%s|%s|ms|< 1 s|%s|%s" % (cid, "套件 " + cid, timing, status))
    lines.append("# suites=%d measured=%d not_measured=%d failed=0 missing=0"
                 % (len(ids), sum(1 for s in statuses if s == "OK"),
                    sum(1 for s in statuses if s != "OK")))
    return "\n".join(lines) + "\n"


def _synthetic_expect(ids: Sequence[str], statuses: Sequence[str],
                      expect_rc: int = 1,
                      config: Optional[str] = None) -> str:
    """造一份冻结清单（SUITE 行 ＋ COUNT 行；**可选** CONFIG 行）。"""
    lines = ["# 合成冻结清单（自测用）"]
    if config is not None:
        lines.append("CONFIG | %s" % config)
    lines.append("SUITE | %s | %s" % (ids[0], statuses[0]))
    for cid, status in zip(ids[1:], statuses[1:]):
        lines.append("SUITE | %s | %s" % (cid, status))
    lines.append("COUNT | %d | %d" % (len(ids), expect_rc))
    return "\n".join(lines) + "\n"


def _write_fake_bench(path: Path, report: str, rc: int) -> None:
    """造一个「假 bench」：打印报告并按给定退出码退出。"""
    path.write_text("#!/bin/sh\ncat <<'XNBENCH_EOF'\n%s\nXNBENCH_EOF\nexit %d\n"
                    % (report, rc), encoding="utf-8")
    path.chmod(0o755)


def selftest() -> int:
    """用**自造数据**钉住本门禁的判据（临时目录，不碰主树，不依赖真实 bench 产物）。

    阳性对照 1 组 ＋ 阴性对照 9 组 ⇒ 判据一旦退化成「什么都不报」，本自测即红。
    """
    ids = ["P-%02d" % i for i in range(1, 6)] + \
          ["T-%02d" % i for i in range(1, 11)] + \
          ["K-%02d" % i for i in range(1, 7)] + \
          ["N-%02d" % i for i in range(1, 6)]
    good = ["OK"] * 15 + ["XK_PENDING"] * 10 + ["PARTIAL"]
    failed = 0

    def check(name: str, ok: bool, detail: str = "") -> None:
        """记一条自测结论（失败计数 +1）。"""
        nonlocal failed
        if ok:
            print("[selftest] ok   %s" % name)
        else:
            failed += 1
            print("[selftest] FAIL %s%s" % (name, ("：" + detail) if detail else ""))

    with tempfile.TemporaryDirectory(prefix="benchstatus-") as tmpdir:
        tmp = Path(tmpdir)
        expect_path = tmp / "expect.txt"
        expect_path.write_text(_synthetic_expect(ids, good), encoding="utf-8")

        # ① 阳性对照：状态与冻结一致 ⇒ 绿态（rc 恰为 1）
        bench = tmp / "fake_bench"
        _write_fake_bench(bench, _synthetic_report(ids, good), 1)
        buf = io.StringIO()
        rc = run_gate(expect_path, bench, None, 1, 0, 60, "Release", buf)
        text = buf.getvalue()
        check("阳性对照：状态与冻结一致 ⇒ 绿态 rc=1",
              rc == RC_GREEN and "GATE-VERDICT: GREEN rc=1" in text,
              f"实得 rc={rc}")
        check("阳性对照：输出含 26 条逐条清单",
              len(re.findall(r"(?m)^\s*\d+\s+[PTKNZ]-\d+\s+\S+\s+\S+\s+.", text)) == 26,
              "逐条清单条数不是 26")
        check("阳性对照：恒等式 15 + 10 + 1 = 26 被打印",
              "15 (OK) + 10 (XK_PENDING) + 1 (PARTIAL) = 26" in text,
              "恒等式未打印")

        # ② 阴性对照：某套件状态从 OK 掉到 PARTIAL ⇒ 判红并点名
        bad = list(good)
        bad[0] = "PARTIAL"
        expect_path.write_text(_synthetic_expect(ids, good), encoding="utf-8")
        _write_fake_bench(bench, _synthetic_report(ids, bad), 1)
        buf = io.StringIO()
        rc = run_gate(expect_path, bench, None, 1, 0, 60, "Release", buf)
        text = buf.getvalue()
        check("阴性对照①：套件状态从 OK 掉到 PARTIAL ⇒ 判红并点名",
              rc == RC_RED and "P-01" in text and "GATE-VERDICT: RED" in text,
              f"实得 rc={rc}")

        # ③ 阴性对照：期望有而实际无（少跑一条）⇒ 判红
        fewer = good[:-1]
        _write_fake_bench(bench, _synthetic_report(ids[:-1], fewer), 1)
        buf = io.StringIO()
        rc = run_gate(expect_path, bench, None, 1, 0, 60, "Release", buf)
        text = buf.getvalue()
        check("阴性对照②：期望有而实际无 ⇒ 判红",
              rc == RC_RED and "期望有而实际无" in text, f"实得 rc={rc}")

        # ④ 阴性对照：实际有而期望无（多跑一条）⇒ 判红
        more_ids = ids + ["Z-99"]
        more_status = good + ["OK"]
        _write_fake_bench(bench, _synthetic_report(more_ids, more_status), 1)
        buf = io.StringIO()
        rc = run_gate(expect_path, bench, None, 1, 0, 60, "Release", buf)
        text = buf.getvalue()
        check("阴性对照③：实际有而期望无 ⇒ 判红",
              rc == RC_RED and "实际有而期望无" in text, f"实得 rc={rc}")

        # ⑤ 阴性对照：直方图变了但逐条都"有登记" ⇒ 仍须判红
        swapped = list(good)
        swapped[1] = "OK"
        swapped[2] = "XK_PENDING"
        _write_fake_bench(bench, _synthetic_report(ids, swapped), 1)
        buf = io.StringIO()
        rc = run_gate(expect_path, bench, None, 1, 0, 60, "Release", buf)
        text = buf.getvalue()
        check("阴性对照④：直方图与冻结不等 ⇒ 判红",
              rc == RC_RED and "直方图不等" in text, f"实得 rc={rc}")

        # ⑥ 阴性对照：全部 OK ⇒ 严格 rc 变成 0 ≠ 期望 1 ⇒ 判红
        allok = ["OK"] * 26
        _write_fake_bench(bench, _synthetic_report(ids, allok), 0)
        buf = io.StringIO()
        rc = run_gate(expect_path, bench, None, 1, 0, 60, "Release", buf)
        text = buf.getvalue()
        check("阴性对照⑤：全部 OK ⇒ 严格 rc≠期望 ⇒ 判红",
              rc == RC_RED and "严格 rc 不符" in text, f"实得 rc={rc}")

        # ⑦ 阴性对照：`--list` 输出 ⇒ 拒绝采信并判红（rc=2）
        list_report = ("# XN bench suites (listed)\n"
                       + "".join("%s|套件 %s|ms|< 1 s|OK\n" % (c, c) for c in ids)
                       + "# listed=26 implemented=26\n")
        _write_fake_bench(bench, list_report, 0)
        buf = io.StringIO()
        rc = run_gate(expect_path, bench, None, 1, 0, 60, "Release", buf)
        text = buf.getvalue()
        check("阴性对照⑥：`--list` 输出 ⇒ 拒绝采信并判红（rc=2）",
              rc == RC_RED and "拒绝采信" in text, f"实得 rc={rc}")

        # ⑧ 阴性对照：非 release 构型 ⇒ 显式跳过（rc=3）
        _write_fake_bench(bench, _synthetic_report(ids, good, "Debug"), 1)
        buf = io.StringIO()
        rc = run_gate(expect_path, bench, None, 1, 0, 60, "Debug", buf)
        text = buf.getvalue()
        check("阴性对照⑦：非 release 构型 ⇒ 显式跳过（rc=3）",
              rc == RC_ENV and "非 release 构型" in text, f"实得 rc={rc}")

        # ⑨ 阴性对照：冻结清单缺失 ⇒ rc=3（不判红也不假绿）
        buf = io.StringIO()
        rc = run_gate(tmp / "no-such-expect.txt", bench, None, 1, 0, 60,
                      "Release", buf)
        check("阴性对照⑧：冻结清单缺失 ⇒ rc=3", rc == RC_ENV, f"实得 rc={rc}")

        # ⑩ 阴性对照：冻结清单格式坏 ⇒ 判红（不是跳过）
        bad_expect = tmp / "bad-expect.txt"
        bad_expect.write_text("SUITE | P-01\n", encoding="utf-8")
        buf = io.StringIO()
        rc = run_gate(bad_expect, bench, None, 1, 0, 60, "Release", buf)
        check("阴性对照⑨：冻结清单格式坏 ⇒ 判红", rc == RC_RED, f"实得 rc={rc}")

        # ── 构型分档（rev2）──────────────────────────────────────────────────
        # ★ 判别力：若「该档清单缺失 ⇒ 回退去比别的档」这条退化成「不比对 /
        #   静默拿 xk-off 的清单」，下面「阴性对照⑩」这条就会变绿 ⇒ 本自测即红。
        on_expect = tmp / "benchstatus-expect-xk-on.txt"

        # ⑪ 阴性对照⑩：声明 xk-on 而该档清单**尚未拍摄** ⇒ rc=3 ＋ 明写
        #     「尚未拍摄」（★ **绝不**回退去比 xk-off 的清单 ⇒ 不得出现 GREEN）
        buf = io.StringIO()
        rc = run_gate(on_expect, bench, None, 1, 0, 60, "Release", buf,
                      CONFIG_XK_ON)
        text = buf.getvalue()
        check("阴性对照⑩：xk-on 档清单尚未拍摄 ⇒ rc=3 ＋ 明写「尚未拍摄」"
              "（**不回落**到别的档）",
              rc == RC_ENV and "尚未拍摄" in text and "GREEN" not in text,
              f"实得 rc={rc}")

        # ⑫ 阴性对照⑪：声明 xk-on，却拿 xk-off 档的清单比 ⇒ **拿错基线比** ⇒ 判红
        buf = io.StringIO()
        rc = run_gate(expect_path, bench, None, 1, 0, 60, "Release", buf,
                      CONFIG_XK_ON)
        text = buf.getvalue()
        check("阴性对照⑪：声明 xk-on 却拿 xk-off 档清单 ⇒ 判红（拿错基线比）",
              rc == RC_RED and "拿错基线比" in text, f"实得 rc={rc}")

        # ⑬ 阴性对照⑫：清单**内容**声明 `CONFIG | xk-off`，却声明 xk-on ⇒ 判红
        off_declared = tmp / "expect-declared-xk-off.txt"
        off_declared.write_text(_synthetic_expect(ids, good, 1, CONFIG_XK_OFF),
                                encoding="utf-8")
        buf = io.StringIO()
        rc = run_gate(off_declared, bench, None, 1, 0, 60, "Release", buf,
                      CONFIG_XK_ON)
        text = buf.getvalue()
        check("阴性对照⑫：清单声明 xk-off 档却声明 xk-on ⇒ 判红（拿错基线比）",
              rc == RC_RED and "拿错基线比" in text, f"实得 rc={rc}")

        # ⑭ 阴性对照⑬（反向）：声明 xk-off，却拿 xk-on 档的清单比 ⇒ 判红
        on_status = ["OK"] * (len(ids) - 1) + ["PARTIAL"]
        on_expect.write_text(_synthetic_expect(ids, on_status, 1, CONFIG_XK_ON),
                             encoding="utf-8")
        buf = io.StringIO()
        rc = run_gate(on_expect, bench, None, 1, 0, 60, "Release", buf,
                      CONFIG_XK_OFF)
        text = buf.getvalue()
        check("阴性对照⑬：声明 xk-off 却拿 xk-on 档清单 ⇒ 判红（拿错基线比）",
              rc == RC_RED and "拿错基线比" in text, f"实得 rc={rc}")

        # ⑮ 阳性对照②：xk-on 档清单 ＋ 同构型的实测 ⇒ 绿态（rc 恰为 1）
        _write_fake_bench(bench, _synthetic_report(ids, on_status), 1)
        buf = io.StringIO()
        rc = run_gate(on_expect, bench, None, 1, 0, 60, "Release", buf,
                      CONFIG_XK_ON)
        text = buf.getvalue()
        check("阳性对照②：xk-on 档清单 ＋ 一致的实测 ⇒ 绿态 rc=1",
              rc == RC_GREEN and "GATE-VERDICT: GREEN rc=1" in text
              and "档位自检通过" in text,
              f"实得 rc={rc}")

        # ⑯ 阳性对照③：采集模式 ⇒ 写出带 `CONFIG` 行的清单，且**拒绝覆盖**
        captured = tmp / "captured-xk-on.txt"
        _write_fake_bench(bench, _synthetic_report(ids, on_status), 1)
        buf = io.StringIO()
        rc = capture_expect(captured, bench, None, 1, 0, 60, "Release", buf,
                            CONFIG_XK_ON)
        text = buf.getvalue()
        cap_ok = (rc == 0 and captured.is_file()
                  and "CONFIG | %s" % CONFIG_XK_ON in captured.read_text(encoding="utf-8")
                  and "COUNT | %d | 1" % len(ids)
                  in captured.read_text(encoding="utf-8"))
        check("阳性对照③：采集模式 ⇒ 写出带 `CONFIG | xk-on` 行的清单",
              cap_ok, f"实得 rc={rc}")
        # 回读：采集出来的清单必须能被门禁自己读懂（档位＝xk-on）
        back = io.StringIO()
        rc2 = run_gate(captured, bench, None, 1, 0, 60, "Release", back,
                       CONFIG_XK_ON)
        check("阳性对照③：采集出来的清单可被门禁回读（档位自检通过 ⇒ 绿态）",
              rc2 == RC_GREEN, f"实得 rc={rc2}")
        buf = io.StringIO()
        try:
            rc3 = capture_expect(captured, bench, None, 1, 0, 60, "Release", buf,
                                 CONFIG_XK_ON)
            detail = buf.getvalue()
        except ToolError as exc:
            rc3 = {"env": RC_ENV, "red": RC_RED, "usage": RC_USAGE}[exc.kind]
            detail = exc.message
        check("阳性对照③：采集模式对**已存在**的清单 ⇒ 拒绝覆盖（rc=4）",
              rc3 == RC_USAGE and "拒绝覆盖" in detail,
              f"实得 rc={rc3}")

    if failed:
        print("selftest FAILED: %d 条判据未达预期" % failed)
        return 1
    print("selftest OK: 阳性对照 3 组 ＋ 阴性对照 13 组全部命中预期"
          "（状态漂移 / 少一条 / 多一条 / 直方图变 / 全 OK / --list /"
          " 非 release / 清单缺失 / 清单格式坏 / 该档清单尚未拍摄 /"
          " 拿错基线比×3 / 采集模式）")
    return 0


# ── CLI ──────────────────────────────────────────────────────────────────────
def parse_args(argv: Sequence[str]) -> argparse.Namespace:
    """解析命令行。"""
    ap = argparse.ArgumentParser(
        description="G-04：bench 26 套件的实测状态直方图门禁"
                    "（绿态退出码**刻意**是 1，不是 0）")
    ap.add_argument("--root", default=None,
                    help="源码根（默认按本文件位置推断）")
    ap.add_argument("--expect", default=None,
                    help="冻结清单路径（默认 <root>/" + DEFAULT_EXPECT_REL
                         + "；**期望值的唯一事实源**）")
    ap.add_argument("--bench", default=None,
                    help="xn_bench 可执行文件路径（**实测状态的来源**）")
    ap.add_argument("--bench-output", default=None,
                    help="已产出的 bench 文本报告（与 --bench 二选一）")
    ap.add_argument("--config", choices=list(CONFIGS), default=None,
                    help="**声明**本次二进制的构型档位（xk-off / xk-on）；"
                         "不给 ⇒ 旧行为（xk-off 档清单，**不**做档位自检）")
    ap.add_argument("--write-expect", default=None,
                    help="采集模式：把本次**实测**状态写成该构型档的冻结清单"
                         "（**已存在则拒绝覆盖**；与 --expect 互斥）")
    ap.add_argument("--samples", type=int, default=1,
                    help="跑 bench 时的采样数（默认 1；**只影响耗时，不影响状态**）")
    ap.add_argument("--warmup", type=int, default=0,
                    help="跑 bench 时的预热次数（默认 0）")
    ap.add_argument("--timeout", type=int, default=900,
                    help="跑 bench 的超时秒数（默认 900）")
    ap.add_argument("--build-type", default=None,
                    help="构建系统**声明**的构型（给了就与 bench 自报的 build_type 核对）")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑合成正反例自测（临时目录，不碰主树）")
    ap.add_argument("--json", action="store_true",
                    help="末尾额外打印一行 JSON 摘要（判词行始终打印）")
    return ap.parse_args(list(argv))


def main(argv: Sequence[str]) -> int:
    """CLI 入口 ⇒ 退出码。"""
    args = parse_args(argv)
    if args.selftest:
        return selftest()
    root = Path(args.root).resolve() if args.root else ROOT
    config = args.config
    bench = Path(args.bench).resolve() if args.bench else None
    bench_output = (Path(args.bench_output).resolve() if args.bench_output else None)
    if bench is None and bench_output is None:
        print("用法错误：须给 --bench <xn_bench> 或 --bench-output <报告文件>",
              file=sys.stderr)
        return RC_USAGE
    if args.write_expect:
        # ── 采集模式 ────────────────────────────────────────────────────────
        if args.expect:
            print("用法错误：--write-expect 与 --expect 互斥"
                  "（采集模式写新清单，不用既有清单）", file=sys.stderr)
            return RC_USAGE
        if config is None:
            print("用法错误：--write-expect 必须配 --config <档位>"
                  "（采集必须**显式声明**构型档位 ⇒ 门禁不许猜）", file=sys.stderr)
            return RC_USAGE
        write_path = Path(args.write_expect).resolve()
        try:
            return capture_expect(write_path, bench, bench_output, args.samples,
                                  args.warmup, args.timeout, args.build_type,
                                  sys.stdout, config)
        except ToolError as exc:
            code = {"env": RC_ENV, "red": RC_RED, "usage": RC_USAGE}[exc.kind]
            print(f"[采集] {exc.message}", file=sys.stdout)
            print(f"{VERDICT_PREFIX} SKIP rc={code} 原因={exc.message}", file=sys.stdout)
            return code
    # ★ 默认（不给 --config）⇒ `xk-off` 档清单 ⇒ **与 rev1 的路径逐字一致**。
    expect_path = (Path(args.expect).resolve() if args.expect
                   else root / EXPECT_RELS[config or CONFIG_XK_OFF])
    try:
        rc = run_gate(expect_path, bench, bench_output, args.samples,
                      args.warmup, args.timeout, args.build_type, sys.stdout,
                      config)
    except ToolError as exc:
        code = {"env": RC_ENV, "red": RC_RED, "usage": RC_USAGE}[exc.kind]
        print(exc.message, file=sys.stdout)
        print(f"{VERDICT_PREFIX} SKIP rc={code} 原因={exc.message}", file=sys.stdout)
        return code
    if args.json:
        print(json.dumps({"verdict": "GREEN" if rc == RC_GREEN else "RED",
                          "rc": rc}, ensure_ascii=False), file=sys.stdout)
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
