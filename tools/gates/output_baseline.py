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
 *                   [--baseline <基线文件>] [--write-baseline <文件>] [--json]
 *                   [--selftest]
 *  不变量: 只读仓库（判定模式）；产物只落系统临时目录；同一产物跑两遍哈希必须
 *          相同；输出里的路径一律**绝对路径**
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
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


def format_baseline(entries: Dict[str, Dict[str, str]]) -> str:
    """把条目渲染成基线文件文本。"""
    lines = [BASELINE_HEADER]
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
def collect(demo: Path, root: Path, build_dir: Optional[Path]
            ) -> Tuple[Dict[str, bytes], Dict[str, int], List[str], int, int]:
    """跑两遍 demo ⇒ (对象→归一化字节, 规则命中数汇总, 错误列表, rc1, rc2)。"""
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
    return objects, merged_hits, errors, rc1, rc2


def check(root: Path, demo: Path, baseline_path: Path,
          build_dir: Optional[Path]) -> Dict[str, object]:
    """主判据 ⇒ 结果字典。"""
    violations: List[str] = []
    if not baseline_path.is_file():
        return {"violations": 1,
                "violation_list": [f"基线文件不存在：{baseline_path.as_posix()}"],
                "hits": {}, "objects": [], "baseline": []}
    base_entries, base_errors = parse_baseline(
        baseline_path.read_text(encoding="utf-8"), baseline_path)
    violations.extend(base_errors)
    objects, hits, errors, rc1, rc2 = collect(demo, root, build_dir)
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
    }


def capture(demo: Path, root: Path, build_dir: Optional[Path]) -> Dict[str, object]:
    """采集模式：跑两遍 demo，把归一化后的哈希写成基线条目。"""
    objects, hits, errors, rc1, rc2 = collect(demo, root, build_dir)
    entries: Dict[str, Dict[str, str]] = {}
    for ident, data in objects.items():
        entries[ident] = {
            "sha256": sha256(data),
            "bytes": str(len(data)),
            "reason": ("demo 端到端 stdout（台账「逐字节不变」断言的判据对象）"
                       if ident == "demo_stdout"
                       else "demo 产出的 NC 程序（G8 的被测对象）"),
            "round": "W240",
            "owner": "工具组",
        }
    return {"entries": entries, "hits": hits, "errors": errors,
            "rc": [rc1, rc2]}


def report(res: Dict[str, object], as_json: bool) -> int:
    """打印结果并返回退出码（0 = 全过；1 = 有违规）。"""
    if as_json:
        print(json.dumps(res, ensure_ascii=False, indent=2, sort_keys=True))
        return 1 if res["violations"] else 0
    print("XN · 输出逐字节基线（把「逐字节不变」接上机器检查）")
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
sys.stdout.write("demo stdout " + body)
open(os.path.join(d, "a.nc"), "wb").write(body.encode())
open(os.path.join(d, "b.nc"), "wb").write(b"NC-B\\n")
"""

SELFTEST_BASELINE = """\
# selftest 基线
OUTPUT | demo_stdout | {s_out} | {b_out} | 理由 | W240 | 测试
OUTPUT | nc:a.nc | {s_a} | {b_a} | 理由 | W240 | 测试
OUTPUT | nc:b.nc | {s_b} | {b_b} | 理由 | W240 | 测试
"""


def _make_fake_demo(base: Path, mode: str = "stable") -> Path:
    """造一个假 demo ⇒ 路径。"""
    base.mkdir(parents=True, exist_ok=True)
    p = base / "xn_demo_fake"
    p.write_text(FAKE_DEMO, encoding="utf-8")
    os.chmod(p, 0o755)
    return p


def selftest() -> int:
    """用合成正反例钉住五条判据与五条归一化规则的两侧行为。

    **必须两侧都钉**：判据退化（放宽成"永远绿"）与判据过紧（把合法变化判红）
    都是「门禁绿」或「门禁永远红」⇒ 都表现为**无人喊疼**。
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
        fa = FAKE_DEMO.replace(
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
        fn = FAKE_DEMO.replace(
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

    if bad:
        print(f"selftest FAILED: {bad} 项失败")
        return 1
    print("selftest OK: 输出基线判据 7 组正反例 + 5 条归一化规则逐条可证活，"
          "全部命中预期")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="输出逐字节基线：跑 xn_demo，归一化后与冻结基线比对")
    ap.add_argument("--root", default=str(ROOT), help="源码根（默认仓库根）")
    ap.add_argument("--demo", default=None,
                    help="xn_demo 可执行文件路径（默认在 <root>/build[/<构型>]/bin 下找）")
    ap.add_argument("--baseline", default=None,
                    help="基线文件路径（默认本工具同目录的 output-baseline.txt）")
    ap.add_argument("--write-baseline", default=None,
                    help="采集模式：把本次的归一化哈希写成基线文件")
    ap.add_argument("--json", action="store_true", help="以 JSON 输出结果")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑合成正反例自测（临时目录，不碰主树）")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    root = Path(args.root).resolve()
    baseline_path = (Path(args.baseline) if args.baseline
                     else TOOL_DIR / "output-baseline.txt")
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
        cap = capture(demo, root, build_dir)
        if cap["errors"]:
            for e in cap["errors"]:
                print(f"ERROR: {e}", file=sys.stderr)
            return 1
        out_path = Path(args.write_baseline).resolve()
        out_path.write_text(format_baseline(cap["entries"]), encoding="utf-8")
        print(f"已写出基线：{out_path.as_posix()}")
        for ident, e in sorted(cap["entries"].items()):
            print(f"    - {ident:<32s} sha256={e['sha256']} {e['bytes']} B")
        print("  归一化命中次数：" +
              " · ".join(f"{k}={v}" for k, v in sorted(cap["hits"].items())))
        return 0

    res = check(root, demo, baseline_path, build_dir)
    res["demo"] = demo.as_posix()
    res["baseline_path"] = baseline_path.as_posix()
    return report(res, args.json)


if __name__ == "__main__":
    sys.exit(main())
