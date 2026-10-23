#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   tools/gates/coverage.py
 *  模块:   tools/gates（门禁工程） / coverage（**静态门禁覆盖面**核对）
 *  职责:   核对「每个 tracked 文件是否被至少一道静态门禁扫到」；
 *          未被扫到的**必须显式登记** ⇒ 差集非空 ⇒ 判红
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么必须有**（洞③）：
 *        有一整块代码区**被编译、但零静态检查** ⇒ 没人知道 ⇒ 没人管。
 *        本波**只做「登记式」**：把「未受检文件」**显式登记**下来 ⇒ 差集非空
 *        且**未登记** ⇒ 判红 ⇒ ⇒ **新增一个文件却没人管 ⇒ 立刻响**。
 *        ⚠️ **刻意不**把 `bench/` ＋ `demo/` 拉进 lint/plancheck/depscan 的
 *          扫描面（那会立刻引爆一批存量违规 ⇒ 需要另一轮专门消化）。
 *
 *      **覆盖面从哪来**（**不许照抄清单**）：
 *        扫描面登记在 `tools/gates/scan-surface.txt`，**每条规则都带锚点**
 *        （该门禁脚本里**逐字**存在的代码片段）⇒ 本工具每次运行都**回读门禁
 *        脚本**核对锚点 ⇒ 锚点对不上 ⇒ **判红**（「扫描面声明已与门禁脚本脱节」）
 *        ⇒ ⇒ **覆盖面不会悄悄失真**。
 *
 *      **四条判据**：
 *        ① 每条扫描面声明的锚点必须在门禁脚本里**逐字存在** ⇒ 否则红。
 *        ② 差集 = tracked 文件 − 被覆盖的 − 已登记的 ⇒ **非空 ⇒ 红**。
 *        ③ 已登记条目若**已不再未受检**（被覆盖了）⇒ 红（登记过期）。
 *        ④ 已登记条目若**已不在 tracked 集合里**（文件被删了）⇒ 红。
 *
 *  依赖:   Python 3.8+（仅标准库 argparse/json/os/re/subprocess/sys/tempfile/pathlib）
 *  导出:   CLI：coverage.py --root <源码根>
 *          CLI：coverage.py --selftest
 *  不变量: 覆盖面**只从门禁脚本的锚点**来，不从本工具的硬编码来；
 *          白名单**只允许登记**，不允许**替未登记项开脱**。
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev1  （W272）初版：堵洞③「一整块被编译、但零静态检查的代码区」。
 *==============================================================================
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Set, Tuple

TOOL_DIR = Path(__file__).resolve().parent
ROOT = TOOL_DIR.parent.parent

# ── 登记表格式 ────────────────────────────────────────────────────────────────
# SURFACE   | <门禁名> | <脚本相对路径> | <锚点，;; 分隔> | <规则，; 分隔>
#           | <理由> | <轮次> | <负责人>                                   （8 段）
# UNCOVERED | <仓库相对路径> | <类别> | <为什么现在不检查> | <轮次> | <负责人>（6 段）
SURFACE_SEGMENTS = 8
UNCOVERED_SEGMENTS = 6
MANDATORY_TAIL = ("理由", "轮次", "负责人")

#: 扫描面规则语法：
#:   `dir:<目录>@<扩展名1,扩展名2>` ⇒ 该目录**及其子目录**下的这些扩展名
#:   `dir1:<目录>@<扩展名1,...>`    ⇒ **仅该目录**（不含子目录）下的这些扩展名
#:   `file:<仓库相对路径>`           ⇒ 精确匹配这一个文件
RULE_RE = re.compile(r"^(dir|dir1|file):(.+)$")


class Surface:
    """一道静态门禁的扫描面声明。"""

    def __init__(self, gate: str, script: str, anchors: Sequence[str],
                 rules: Sequence[str], reason: str, rnd: str, owner: str,
                 line: int) -> None:
        self.gate = gate
        self.script = script
        self.anchors = list(anchors)
        self.rules = list(rules)
        self.reason = reason
        self.round = rnd
        self.owner = owner
        self.line = line

    def __repr__(self) -> str:                              # pragma: no cover
        return f"<Surface {self.gate}: {self.rules}>"


class Uncovered:
    """一条「未受检文件」登记。"""

    def __init__(self, path: str, category: str, reason: str, rnd: str,
                 owner: str, line: int) -> None:
        self.path = path
        self.category = category
        self.reason = reason
        self.round = rnd
        self.owner = owner
        self.line = line

    def __repr__(self) -> str:                              # pragma: no cover
        return f"<Uncovered {self.path} [{self.category}]>"


def parse_surfaces(text: str, path: Path) -> Tuple[List[Surface], List[str]]:
    """解析扫描面登记表 ⇒ (条目列表, 格式错误列表)。"""
    out: List[Surface] = []
    errors: List[str] = []
    for ln, raw in enumerate(text.split("\n"), 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        parts = [p.strip() for p in s.split("|")]
        if parts[0] != "SURFACE":
            errors.append(f"{path.as_posix()}:{ln}: 规则号须为 SURFACE，"
                          f"实为 `{parts[0]}`")
            continue
        if len(parts) != SURFACE_SEGMENTS:
            errors.append(f"{path.as_posix()}:{ln}: SURFACE 行须 "
                          f"{SURFACE_SEGMENTS} 段（门禁|脚本|锚点|规则|理由|轮次|负责人），"
                          f"实为 {len(parts)} 段")
            continue
        _, gate, script, anchors, rules, reason, rnd, owner = parts
        if not reason or not rnd or not owner:
            errors.append(f"{path.as_posix()}:{ln}: SURFACE 条目缺"
                          f"{'/'.join(MANDATORY_TAIL)}（三段缺一即拒收）")
            continue
        if not gate or not script or not anchors or not rules:
            errors.append(f"{path.as_posix()}:{ln}: SURFACE 条目缺门禁/脚本/锚点/规则")
            continue
        out.append(Surface(gate, script, [a.strip() for a in anchors.split(";;")
                                         if a.strip()],
                           [r.strip() for r in rules.split(";") if r.strip()],
                           reason, rnd, owner, ln))
    return out, errors


def parse_uncovered(text: str, path: Path) -> Tuple[List[Uncovered], List[str]]:
    """解析未受检文件登记表 ⇒ (条目列表, 格式错误列表)。"""
    out: List[Uncovered] = []
    errors: List[str] = []
    for ln, raw in enumerate(text.split("\n"), 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        parts = [p.strip() for p in s.split("|")]
        if parts[0] != "UNCOVERED":
            errors.append(f"{path.as_posix()}:{ln}: 规则号须为 UNCOVERED，"
                          f"实为 `{parts[0]}`")
            continue
        if len(parts) != UNCOVERED_SEGMENTS:
            errors.append(f"{path.as_posix()}:{ln}: UNCOVERED 行须 "
                          f"{UNCOVERED_SEGMENTS} 段（路径|类别|为什么现在不检查|轮次|负责人），"
                          f"实为 {len(parts)} 段")
            continue
        _, fpath, category, reason, rnd, owner = parts
        if not reason or not rnd or not owner:
            errors.append(f"{path.as_posix()}:{ln}: UNCOVERED 条目缺"
                          f"{'/'.join(MANDATORY_TAIL)}（三段缺一即拒收）")
            continue
        if not fpath or not category:
            errors.append(f"{path.as_posix()}:{ln}: UNCOVERED 条目缺路径或类别")
            continue
        out.append(Uncovered(fpath, category, reason, rnd, owner, ln))
    return out, errors


def rule_matches(rule: str, rel: str) -> bool:
    """一条扫描面规则是否覆盖文件 `rel`（仓库相对路径）。"""
    m = RULE_RE.match(rule)
    if not m:
        return False
    kind, value = m.group(1), m.group(2)
    if kind == "file":
        return rel == value
    if "@" not in value:
        return False
    d, ext_text = value.rsplit("@", 1)
    exts = {e.strip() for e in ext_text.split(",") if e.strip()}
    prefix = d.rstrip("/") + "/"
    if not rel.startswith(prefix):
        return False
    name = rel[len(prefix):]
    if kind == "dir1" and "/" in name:
        return False          # `dir1` ⇒ **仅该目录**，不含子目录
    return any(name.endswith(e) for e in exts)


def git_tracked_files(root: Path) -> Tuple[List[str], Optional[str]]:
    """`git ls-files` ⇒ (tracked 文件列表, 错误消息)。"""
    try:
        proc = subprocess.run(["git", "-C", str(root), "ls-files", "-z"],
                              stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                              check=False)
    except OSError as exc:
        return [], f"无法执行 git ls-files：{exc}"
    if proc.returncode != 0:
        return [], (f"git ls-files 返回 rc={proc.returncode}："
                    f"{proc.stderr.decode('utf-8', 'replace')[:200]}")
    raw = proc.stdout.decode("utf-8", "replace")
    return sorted(p for p in raw.split("\0") if p), None


def check(root: Path, surfaces_path: Path, uncovered_path: Path,
          tracked: Optional[Sequence[str]] = None) -> Dict[str, object]:
    """跑四条判据 ⇒ 结果字典。"""
    violations: List[str] = []
    notes: List[str] = []
    result: Dict[str, object] = {
        "violations": 0, "violation_list": violations, "notes": notes,
        "surfaces": [], "uncovered": [], "tracked_count": 0,
        "covered_count": 0, "difference": [], "matrix": {},
    }
    if not surfaces_path.is_file():
        violations.append(f"扫描面登记表不存在：{surfaces_path.as_posix()}")
        result["violations"] = len(violations)
        return result
    if not uncovered_path.is_file():
        violations.append(f"未受检文件登记表不存在：{uncovered_path.as_posix()}")
        result["violations"] = len(violations)
        return result

    surfaces, s_errors = parse_surfaces(surfaces_path.read_text(encoding="utf-8"),
                                        surfaces_path)
    violations.extend(s_errors)
    regs, u_errors = parse_uncovered(uncovered_path.read_text(encoding="utf-8"),
                                      uncovered_path)
    violations.extend(u_errors)

    # ① 锚点核对：扫描面声明必须与门禁脚本**逐字**对得上
    script_cache: Dict[str, Optional[str]] = {}
    for surf in surfaces:
        if surf.script not in script_cache:
            sp = root / surf.script
            script_cache[surf.script] = (sp.read_text(encoding="utf-8",
                                                       errors="replace")
                                         if sp.is_file() else None)
        text = script_cache[surf.script]
        if text is None:
            violations.append(f"**门禁脚本缺失**：`{surf.gate}` 的脚本 "
                              f"`{surf.script}` 不存在 ⇒ 扫描面无从核对 ⇒ 判红")
            continue
        for anchor in surf.anchors:
            if anchor not in text:
                violations.append(f"**扫描面声明与门禁脚本脱节**：`{surf.gate}` 的"
                                  f"锚点 `{anchor}` 在 `{surf.script}` 里**找不到了**"
                                  f" ⇒ 覆盖面声明已过期 ⇒ **判红**（不许靠改判据求绿）")

    # tracked 集合
    if tracked is None:
        files, err = git_tracked_files(root)
        if err:
            violations.append(f"**取不到 tracked 文件清单**：{err} ⇒ 判红")
            files = []
    else:
        files = sorted(tracked)
    tracked_set = set(files)

    # 覆盖矩阵
    covered_by: Dict[str, List[str]] = {}
    matrix: Dict[str, int] = {}
    for surf in surfaces:
        hit = [f for f in files if any(rule_matches(r, f) for r in surf.rules)]
        matrix[surf.gate] = len(hit)
        for f in hit:
            covered_by.setdefault(f, []).append(surf.gate)
    covered = set(covered_by)

    # ② 差集：tracked − covered − 已登记
    registered = {r.path for r in regs}
    diff = sorted(tracked_set - covered - registered)
    for f in diff:
        violations.append(f"**未受检且未登记**：tracked 文件 `{f}` 不在任何一道"
                          f"静态门禁的扫描面里，且**没有**登记进"
                          f"`{uncovered_path.as_posix()}` ⇒ 新增一个文件却没人管"
                          f" ⇒ 判红")
    # ③ 登记过期：已不再未受检 / 文件已被删除
    for r in regs:
        if r.path not in tracked_set:
            if (root / r.path).exists():
                # ⚠️ **新建待提交**的文件：它在版本控制里还没有 ⇒ 登记是**必要**的
                #   （一旦提交就会进 tracked ⇒ 差集判据立刻对它生效）⇒ 只作提示。
                notes.append(f"登记条目 `{r.path}` 尚未纳入版本控制（新建待提交）"
                             f" ⇒ 提交后它会进入差集判据的管辖范围")
            else:
                violations.append(f"**登记条目已失效（文件已被删除）**："
                                  f"`{r.path}`（{uncovered_path.as_posix()}:{r.line}）"
                                  f" 既不在 tracked 集合里、磁盘上也不存在 ⇒ 请删除该登记")
        elif r.path in covered:
            violations.append(f"**登记条目已过期（该文件已被覆盖）**：`{r.path}`"
                              f"（{uncovered_path.as_posix()}:{r.line}）现已被 "
                              f"{sorted(set(covered_by[r.path]))} 覆盖 ⇒ "
                              f"请删除该登记")

    result["surfaces"] = [{"gate": s.gate, "script": s.script, "rules": s.rules}
                          for s in surfaces]
    result["uncovered"] = [{"path": r.path, "category": r.category,
                            "reason": r.reason, "line": r.line} for r in regs]
    result["tracked_count"] = len(files)
    result["covered_count"] = len(covered)
    result["difference"] = diff
    result["matrix"] = matrix
    result["violations"] = len(violations)
    return result


def report(res: Dict[str, object], as_json: bool) -> int:
    """打印结果并返回退出码。"""
    if as_json:
        print(json.dumps(res, ensure_ascii=False, indent=2, sort_keys=True))
        return 1 if res["violations"] else 0
    print("XN · 静态门禁覆盖面核对（堵「被编译、但零静态检查的代码区」）")
    print(f"  tracked 文件：{res.get('tracked_count', 0)} 个"
          f"   已被覆盖：{res.get('covered_count', 0)} 个"
          f"   已登记未受检：{len(res.get('uncovered', []))} 个")
    print("  ── 覆盖矩阵（每道静态门禁扫到多少个 tracked 文件）──")
    for gate, cnt in sorted(res.get("matrix", {}).items()):
        print(f"    - {gate:<18s} {cnt:>4d} 个")
    print("  ── 已登记的未受检文件（按类别分组）──")
    by_cat: Dict[str, List[Dict[str, object]]] = {}
    for u in res.get("uncovered", []):          # type: ignore[union-attr]
        by_cat.setdefault(str(u["category"]), []).append(u)
    for cat in sorted(by_cat):
        items = by_cat[cat]
        print(f"    【{cat}】（{len(items)} 个）")
        print(f"      理由：{items[0]['reason']}")
        for u in items:
            print(f"      - {u['path']}")
    if res.get("difference"):
        print("  ── 差集（未受检且未登记）──")
        for f in res["difference"]:              # type: ignore[union-attr]
            print(f"    - {f}")
    for n in res.get("notes", []):
        print(f"  ⚠ {n}")
    if res["violations"]:
        print(f"  ✗ 违规：{res['violations']} 条")
        for v in res["violation_list"]:
            print(f"    - {v}")
    else:
        print("  ✓ 违规：0 条 ⇒ 每个 tracked 文件要么被静态门禁扫到，要么已显式登记")
    print(f"  合计违规：{res['violations']} 条 ⇒ "
          f"{'红' if res['violations'] else '绿'}")
    return 1 if res["violations"] else 0


# ── selftest（判据自测：合成正反例，不碰主树）────────────────────────────────
SELFTEST_SURFACES = (
    "SURFACE | lint | tools/lint.py | name.endswith((\".h\", \".cpp\")) "
    ";; for sub in (\"include\", \"src\", \"tests\", \"tools\"): "
    "| dir:include@.h,.cpp;dir:src@.h,.cpp "
    "| G3 静态检查的受检面 | W272 | 测试\n"
    "SURFACE | ghostapi | tools/ghostapi.py | inc.rglob(\"*.h\") "
    ";; src.rglob(\"*.cpp\") "
    "| dir:include/XN@.h;dir:src@.cpp "
    "| 幽灵 API 的受检面 | W272 | 测试\n"
)

SELFTEST_UNCOVERED = """\
UNCOVERED | bench/Bench.cpp | bench 性能量具 | bench 纳入静态检查面会引爆一批存量违规，需另立一轮 | W272 | 测试
UNCOVERED | demo/xn_demo.cpp | demo 活证据 | demo 纳入静态检查面会引爆一批存量违规，需另立一轮 | W272 | 测试
"""

SELFTEST_FILES = """\
include/XN/Core/Status.h
src/Core/Status.cpp
bench/Bench.cpp
demo/xn_demo.cpp
"""


def _make_fixture(root: Path, *, surfaces: str = SELFTEST_SURFACES,
                  uncovered: str = SELFTEST_UNCOVERED,
                  files: str = SELFTEST_FILES) -> Tuple[Path, Path]:
    """造一棵合成树（临时目录用）⇒ (surfaces 路径, uncovered 路径)。"""
    (root / "tools").mkdir(parents=True, exist_ok=True)
    (root / "tools" / "lint.py").write_text(
        "for sub in (\"include\", \"src\", \"tests\", \"tools\"):\n"
        "    if name.endswith((\".h\", \".cpp\")):\n", encoding="utf-8")
    (root / "tools" / "ghostapi.py").write_text(
        "inc.rglob(\"*.h\")\nsrc.rglob(\"*.cpp\")\n", encoding="utf-8")
    sp = root / "tools" / "gates" / "scan-surface.txt"
    sp.parent.mkdir(parents=True, exist_ok=True)
    sp.write_text(surfaces, encoding="utf-8")
    up = root / "tools" / "gates" / "uncovered-files.txt"
    up.write_text(uncovered, encoding="utf-8")
    return sp, up


def selftest() -> int:
    """用合成正反例钉住四条判据的两侧行为（含**阳性对照**）。"""
    bad = 0

    def chk(name: str, cond: bool, detail: str = "") -> None:
        nonlocal bad
        if cond:
            print(f"  selftest OK    {name}")
        else:
            print(f"  selftest FAILED {name}：{detail}")
            bad += 1

    with tempfile.TemporaryDirectory(prefix="xn_coverage_st_") as td:
        base = Path(td)
        files = [f for f in SELFTEST_FILES.split("\n") if f.strip()]

        # ① 正例：差集为空 ⇒ 绿
        r1 = base / "ok"
        s1, u1 = _make_fixture(r1)
        res1 = check(r1, s1, u1, tracked=files)
        chk("① 差集为空 ⇒ 绿（正例）",
            res1["violations"] == 0,
            f"实得 {res1['violations']} 条违规：{res1['violation_list']}")

        # ② **阳性对照**：白名单少登记一个文件 ⇒ 差集非空 ⇒ 红
        r2 = base / "missing"
        unc2 = "\n".join(l for l in SELFTEST_UNCOVERED.split("\n")
                          if "bench/Bench.cpp" not in l)
        s2, u2 = _make_fixture(r2, uncovered=unc2)
        res2 = check(r2, s2, u2, tracked=files)
        chk("② 白名单少登记一个文件 ⇒ 红（阳性对照）",
            res2["violations"] > 0
            and any("未受检且未登记" in v for v in res2["violation_list"]),
            f"实得 {res2['violations']} 条违规：{res2['violation_list']}")

        # ③ 锚点失配（门禁脚本改了）⇒ 红
        r3 = base / "drift"
        s3, u3 = _make_fixture(r3)
        (r3 / "tools" / "lint.py").write_text("# 扫描面改了\n", encoding="utf-8")
        res3 = check(r3, s3, u3, tracked=files)
        chk("③ 锚点与门禁脚本脱节 ⇒ 红",
            res3["violations"] > 0
            and any("脱节" in v for v in res3["violation_list"]),
            f"实得 {res3['violations']} 条违规：{res3['violation_list']}")

        # ④ 登记过期（文件已被覆盖）⇒ 红
        r4 = base / "stale"
        unc4 = (SELFTEST_UNCOVERED
                 + "UNCOVERED | src/Core/Status.cpp | x | x | W272 | 测试\n")
        s4, u4 = _make_fixture(r4, uncovered=unc4)
        res4 = check(r4, s4, u4, tracked=files)
        chk("④ 登记条目已过期（已被覆盖）⇒ 红",
            res4["violations"] > 0
            and any("已过期" in v for v in res4["violation_list"]),
            f"实得 {res4['violations']} 条违规：{res4['violation_list']}")

        # ⑤ 登记条目指向已不存在的文件 ⇒ 红
        r5 = base / "gone"
        unc5 = (SELFTEST_UNCOVERED
                 + "UNCOVERED | bench/Gone.cpp | bench 性能量具 | x | W272 | 测试\n")
        s5, u5 = _make_fixture(r5, uncovered=unc5)
        res5 = check(r5, s5, u5, tracked=files)
        chk("⑤ 登记条目指向不在 tracked 集合里的文件 ⇒ 红",
            res5["violations"] > 0
            and any("已失效" in v for v in res5["violation_list"]),
            f"实得 {res5['violations']} 条违规：{res5['violation_list']}")

    if bad:
        print(f"selftest FAILED: {bad} 项失败")
        return 1
    print("selftest OK: 静态门禁覆盖面核对判据 5 组正反例全部命中预期"
          "（正例 1 ＋ 反例 4，含阳性对照 ②）")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="静态门禁覆盖面核对：未受检的 tracked 文件必须显式登记，"
                    "差集非空 ⇒ 判红")
    ap.add_argument("--root", default=str(ROOT), help="源码根（默认仓库根）")
    ap.add_argument("--surfaces", default=None,
                    help="扫描面登记表路径"
                         "（默认 <root>/tools/gates/scan-surface.txt）")
    ap.add_argument("--uncovered", default=None,
                    help="未受检文件登记表路径"
                         "（默认 <root>/tools/gates/uncovered-files.txt）")
    ap.add_argument("--tracked-from", default=None,
                    help="tracked 文件清单（每行一个；**仅供夹具/自测**，"
                         "默认走 `git ls-files`）")
    ap.add_argument("--json", action="store_true", help="以 JSON 输出结果")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑合成正反例自测（临时目录，不碰主树）")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    root = Path(args.root).resolve()
    surfaces_path = (Path(args.surfaces) if args.surfaces
                     else root / "tools" / "gates" / "scan-surface.txt")
    uncovered_path = (Path(args.uncovered) if args.uncovered
                      else root / "tools" / "gates" / "uncovered-files.txt")
    tracked: Optional[List[str]] = None
    if args.tracked_from:
        tracked = [ln.strip() for ln in
                   Path(args.tracked_from).read_text(encoding="utf-8").split("\n")
                   if ln.strip()]
    res = check(root, surfaces_path, uncovered_path, tracked)
    return report(res, args.json)


if __name__ == "__main__":
    sys.exit(main())
