#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   xn_watch.py
 *  模块:   tools（工程工具） / watch（常驻守望）
 *  职责:   常驻守望进程：源码变更后自动配置→编译→测试→门禁，并把结果写成交付台账
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **它解决的是"并行开发的真实失效模式"**：多个工作组同时改同一套契约，
 *      各自在本地编译通过，但**组合起来**才崩（层序倒置、include 缺项、
 *      枚举撞名、ABI 漂移）。等到波末验收才发现，返工的是所有人。
 *      ⇒ 把"编译 + 测试 + 门禁"变成**常驻**的，冲突在落盘后数秒内暴露，
 *      而不是在波末。
 *
 *      **它不是 CI 的替代品**：CI 跑的是干净的检出、完整的历史、跨平台矩阵。
 *      本进程跑的是**你正在写的那棵树**，它的价值是"边写边验"。
 *
 *      **缺陷台账只追加**：每次失败按"指纹"去重（同一次失败不重复刷屏），
 *      修复后记录 `RESOLVED`。台账是**可审计的证据**，不是刷屏的日志——
 *      这一点沿用 `01 篇` 对"断言台账只增不减"的纪律。
 *
 *      **构型轮转**：默认每轮跑 `dev`（快），每 N 轮追加一次 `release`（G6 有效构型）
 *      与 `clang`（双编译器矩阵）。消毒器（ASan/TSan）**不常驻**——
 *      它慢一个数量级，常驻会拖垮守望节奏；留给 CI 与波末验收。
 *------------------------------------------------------------------------------
 *  用法:
 *      python3 tools/xn_watch.py                 # 常驻（Ctrl-C 退出）
 *      python3 tools/xn_watch.py --once          # 跑一轮就退出（CI 用）
 *      python3 tools/xn_watch.py --interval 3    # 轮询间隔秒
 *      python3 tools/xn_watch.py --status        # 只打印上次结果并退出
 *
 *  产出:
 *      build/watch/status.json    最新一轮的机器可读状态
 *      build/watch/defects.log    缺陷台账（只追加；同指纹不重复）
 *      build/watch/watch.log      完整运行日志
 *------------------------------------------------------------------------------
 *  依赖:   无（标准库；被测源码走 cmake/ninja/ctest 子进程）
 *  导出:   无（命令行工具）
 *  不变量: 同一指纹只记录一次缺陷；修复后记 RESOLVED；进程退出不留孤儿
 *  线程:   单线程（串行轮询）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（负责人：把"波末验收"前移为"落盘即验"）
 *      2026-10-20  rev2  D-45 协调：显式 -DXN_WITH_XK=OFF 进 cmake 命令行
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

# ── 关注路径：任一变动即触发一轮 ──────────────────────────────────────────────
WATCH_DIRS = ["include", "src", "tools", "cmake", "tests", "bench"]
WATCH_FILES = ["CMakeLists.txt", "CMakePresets.json", ".clang-format"]
# 忽略：构建产物与临时件（它们每轮都在变，会造成自触发循环）
WATCH_IGNORE_DIRS = {"build", ".git", "__pycache__", ".probe", "node_modules"}
WATCH_IGNORE_SUFFIX = (".pyc", ".o", ".a", ".log", ".tmp", ".actual", ".new")

# ── 轮转构型 ─────────────────────────────────────────────────────────────────
# 顺序即优先级；每轮跑第一个，其余每 `SPREAD` 轮追加一次。
CONFIGS = [
    ("dev", ["-DCMAKE_BUILD_TYPE=Dev"], {}),
    ("clang", ["-DCMAKE_BUILD_TYPE=Dev"], {"CXX": "clang++"}),
    ("release", ["-DCMAKE_BUILD_TYPE=Release",
                 "-DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON"], {}),
]
SPREAD = 4  # 每 SPREAD 轮追加一次非主构型
RETRY_DELAY = 8.0  # 瞬态失败后的退避重试等待秒数


def repo_root() -> Path:
    return Path(__file__).resolve().parent.parent


def fingerprint(root: Path) -> str:
    """受监视文件的 (相对路径, mtime_ns, size) 摘要。

    用 mtime+size 而非内容哈希：NTFS/drvfs 上算哈希要把整棵树读一遍，
    代价与本进程要避免的 IO 量同量级，得不偿失；而 mtime+size 足以
    捕获"有人改了文件"这一事实。
    """
    h = hashlib.sha256()
    items: list[tuple[str, int, int]] = []
    for d in WATCH_DIRS:
        base = root / d
        if not base.is_dir():
            continue
        for p in base.rglob("*"):
            if not p.is_file():
                continue
            if any(part in WATCH_IGNORE_DIRS for part in p.parts):
                continue
            if p.suffix in WATCH_IGNORE_SUFFIX:
                continue
            try:
                st = p.stat()
            except OSError:
                continue
            items.append((str(p.relative_to(root)).replace(os.sep, "/"),
                          st.st_mtime_ns, st.st_size))
    for f in WATCH_FILES:
        p = root / f
        if p.is_file():
            try:
                st = p.stat()
                items.append((f, st.st_mtime_ns, st.st_size))
            except OSError:
                pass
    for rel, mt, sz in sorted(items):
        h.update(f"{rel}:{mt}:{sz}\n".encode())
    return h.hexdigest()[:16]


def run(cmd: list[str], cwd: Path, log: Path, timeout: int = 900,
        env: dict | None = None) -> tuple[int, str]:
    """跑一条命令，输出写入 log，返回 (退出码, 尾部文本)。

    @param env **必须显式传入**：CMake 的编译器选择由 `CXX` 环境变量决定，
           不传就会静默用默认编译器——那样"clang 轮"其实跑的是 gcc，
           轮转形同虚设却看不出任何异常。
    """
    try:
        p = subprocess.run(cmd, cwd=str(cwd), capture_output=True, text=True,
                           timeout=timeout, errors="replace", env=env)
    except subprocess.TimeoutExpired:
        return 124, f"(timeout {timeout}s)"
    out = (p.stdout or "") + (p.stderr or "")
    with log.open("a", encoding="utf-8") as f:
        f.write(f"\n$ {' '.join(cmd)}\n{out}\n")
    return p.returncode, out


def tail(text: str, n: int = 25) -> str:
    lines = [ln for ln in text.splitlines() if ln.strip()]
    return "\n".join(lines[-n:])


def one_round(root: Path, outdir: Path, cfg_index: int, build_dir: Path) -> dict:
    """跑一轮：configure → build → ctest → 门禁。返回结构化结果。"""
    name, cmake_args, env_extra = CONFIGS[cfg_index]
    bdir = build_dir / name
    log = outdir / "watch.log"
    result: dict = {"config": name, "ts": time.strftime("%Y-%m-%dT%H:%M:%S"),
                    "steps": {}, "ok": True}

    env = dict(os.environ)
    env.update(env_extra or {})
    env["XN_WITH_XK"] = "OFF"  # 注：option() 有默认值时不读环境变量（实测）

    rc, out = run(["cmake", "-S", ".", "-B", str(bdir), "-G", "Ninja",
                   *cmake_args, "-DXN_BUILD_TESTS=ON", "-DXN_BUILD_BENCH=ON",
                   "-DXN_WITH_XK=OFF"],
                  root, log, env=env)
    result["steps"]["configure"] = rc
    if rc != 0:
        result["ok"] = False
        result["detail"] = tail(out)
        return result

    rc, out = run(["cmake", "--build", str(bdir), "-j", "8"], root, log, env=env)
    result["steps"]["build"] = rc
    if rc != 0:
        result["ok"] = False
        result["detail"] = tail(out, 40)
        return result

    rc, out = run(["ctest", "--test-dir", str(bdir), "--output-on-failure"],
                  root, log, env=env)
    result["steps"]["ctest"] = rc
    if rc != 0:
        result["ok"] = False
        result["detail"] = tail(out, 40)
        return result

    # 门禁（工具可能尚未落地 —— 缺席即跳过，不算失败）
    gates = {
        "depscan": ["python3", "tools/depscan.py"],
        "plancheck": ["python3", "tools/plancheck.py"],
        "lint": ["python3", "tools/lint.py"],
    }
    for g, cmd in gates.items():
        if not (root / "tools" / f"{g}.py").is_file():
            result["steps"][f"gate_{g}"] = "skipped"
            continue
        rc, out = run(cmd, root, log, timeout=600, env=env)
        result["steps"][f"gate_{g}"] = rc
        if rc != 0:
            result["ok"] = False
            result["detail"] = tail(out, 40)
            return result

    abi = root / "docs" / "ABI"
    baselines = sorted(abi.glob("XN_*-abi.txt")) if abi.is_dir() else []
    if baselines:
        rc, out = run(["python3", "tools/abi.py", "--check",
                       "--baseline", str(baselines[-1])], root, log, timeout=600, env=env)
        result["steps"]["gate_abi"] = rc
        if rc != 0:
            result["ok"] = False
            result["detail"] = tail(out, 40)
            return result
    else:
        result["steps"]["gate_abi"] = "skipped"

    return result


def write_status(outdir: Path, result: dict, fp: str) -> None:
    payload = dict(result)
    payload["fingerprint"] = fp
    (outdir / "status.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")


def _ledger_state(text: str) -> tuple[dict[str, str], set[str]]:
    """解析台账，返回 (开缺陷集合 {身份: 首次出现行}, 已解封身份集合)。"""
    open_defects: dict[str, str] = {}
    resolved: set[str] = set()
    for m in re.finditer(r"===\s*(DEFECT|RESOLVED)\s*\[([^\]]+)\]", text):
        kind, ident = m.group(1), m.group(2)
        if kind == "DEFECT":
            open_defects.setdefault(ident, "")
        else:
            resolved.add(ident)
    return open_defects, resolved


def _defect_identity(result: dict) -> str:
    """缺陷身份 = **失败步骤 + 错误特征**，**不是树指纹**。

    ⚠️ **rev3（2026-10-13 负责人修正）**：初版用"树指纹"当缺陷身份，结果是
    **每次改代码就多一条 DEFECT**（实测 53 条），且**永远没有 RESOLVED**——
    因为源码一改指纹就变了，"同指纹再通过"根本不会发生。
    ⇒ 缺陷身份改为 **(失败步骤, 错误首行特征)**：
      · 同一个错误反复出现 ⇒ **同一条**缺陷（只更新"最近一次"），不刷屏；
      · 换了错误 ⇒ **新的一条**；
      · 任一轮转绿 ⇒ **关闭所有**仍开着的缺陷。
    树指纹降级为"最近一次观测到的树状态"，仅作追溯用。
    """
    steps = result.get("steps", {}) or {}
    failed = [k for k, v in steps.items() if v not in (0, "skipped", None)]
    step = failed[0] if failed else "unknown"
    detail = (result.get("detail") or "").strip().splitlines()
    sig = ""
    for ln in detail:
        s = ln.strip()
        if s and ("error" in s.lower() or "Error" in s or "失败" in s):
            sig = s[:160]
            break
    if not sig and detail:
        sig = detail[-1].strip()[:160]
    return f"{step}|{sig}"


def append_defect(outdir: Path, fp: str, result: dict) -> None:
    """缺陷台账：按 **（失败步骤, 错误特征）** 管理生命周期。

    语义（rev3）：
      · 失败 ⇒ 身份 = (失败步骤, 错误首行)。已存在 ⇒ **只更新"最近观测"**，
        不新增条目；不存在 ⇒ 新增 DEFECT。
      · 成功 ⇒ 关闭**所有**仍开着的缺陷（树已变且当前是绿的 ⇒ 先前的失败不复存在）。
      · 树指纹只作为"最近观测到的树状态"记录，供追溯。
    """
    path = outdir / "defects.log"
    existing = path.read_text(encoding="utf-8") if path.exists() else ""
    open_defects, resolved = _ledger_state(existing)
    ts = result.get("ts", "")

    if not result.get("ok", True):
        ident = _defect_identity(result)
        if ident in open_defects or ident in resolved:
            # 同一错误再次出现：只更新最近观测，不新增条目
            with path.open("a", encoding="utf-8") as f:
                f.write(f"\n--- SEEN [{ident}] {ts} tree={fp}\n")
            return
        with path.open("a", encoding="utf-8") as f:
            f.write(f"\n=== DEFECT [{ident}] {ts} tree={fp} "
                    f"config={result.get('config')} ===\n")
            f.write("steps: " + json.dumps(result.get("steps", {}),
                                           ensure_ascii=False) + "\n")
            f.write((result.get("detail") or "") + "\n")
        return

    # 成功：关闭所有仍开着的缺陷
    still_open = {k: v for k, v in open_defects.items() if k not in resolved}
    if not still_open:
        return
    with path.open("a", encoding="utf-8") as f:
        for ident in sorted(still_open):
            f.write(f"\n=== RESOLVED [{ident}] {ts} tree={fp} ===\n")


def main() -> int:
    ap = argparse.ArgumentParser(description="XN 常驻守望进程")
    ap.add_argument("--root", default=str(repo_root()))
    ap.add_argument("--outdir", default="")
    ap.add_argument("--builddir", default="")
    ap.add_argument("--interval", type=float, default=5.0)
    ap.add_argument("--once", action="store_true", help="跑一轮就退出")
    ap.add_argument("--status", action="store_true", help="只打印上次状态")
    args = ap.parse_args()

    root = Path(args.root).resolve()
    outdir = Path(args.outdir).resolve() if args.outdir else root / "build" / "watch"
    # 构建目录放 /tmp：源码在 /mnt/e（NTFS 经 drvfs，编译 IO 慢一个数量级），
    # 而守望进程每轮都要编译 —— 构建产物不该压在网络盘上。
    build_dir = Path(args.builddir) if args.builddir else Path("/tmp/xn_watch_build")
    outdir.mkdir(parents=True, exist_ok=True)
    build_dir.mkdir(parents=True, exist_ok=True)

    status_file = outdir / "status.json"

    if args.status:
        if status_file.is_file():
            print(status_file.read_text(encoding="utf-8"))
            return 0
        print("尚无状态记录")
        return 0

    round_no = 0
    last_fp = ""
    while True:
        fp = fingerprint(root)
        if fp != last_fp:
            last_fp = fp
            round_no += 1
            cfg_index = 0 if round_no % SPREAD == 1 else (round_no % len(CONFIGS))
            res = one_round(root, outdir, cfg_index, build_dir)

            # ── 瞬态失败重试 ────────────────────────────────────────────────
            # 一次失败**不等于**一个缺陷：并行构建时 CPU/内存争用会让
            # `check_cxx_source_compiles` 的 try_compile 偶发失败（实测：
            # 另有一个 -j 8 构建在跑时，本进程的首轮 configure 报了
            # "XN_COMPILER_OK - Failed"，而同一命令单独跑必然成功）。
            # 若把这种抖动记进台账，台账会变成噪声而被忽略——那等于没有台账。
            # ⇒ 失败后**退避重试一次**；两次都失败才记为缺陷。
            if not res.get("ok", True):
                time.sleep(RETRY_DELAY)
                res2 = one_round(root, outdir, cfg_index, build_dir)
                if res2.get("ok", True):
                    res = res2
                    res["retried"] = True

            write_status(outdir, res, fp)
            append_defect(outdir, fp, res)
            mark = "OK " if res.get("ok") else "FAIL"
            note = " (after retry)" if res.get("retried") else ""
            print(f"[{res['ts']}] round={round_no} cfg={res['config']} {mark}{note} "
                  f"steps={res.get('steps')}", flush=True)
            if not res.get("ok"):
                print(tail(res.get("detail", ""), 12), flush=True)
            if args.once:
                return 0 if res.get("ok") else 1
        time.sleep(args.interval)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\nwatch stopped")
        sys.exit(0)
