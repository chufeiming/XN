#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   critmut.py
 *  模块:   tools（工程工具） / gates（门禁）
 *  职责:   几何准备待裁判据的**变异体自证**（证明判据退化了会自己报出来）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **要解决的问题**：四条几何准备待裁判据（自交 P4 / 环深 P5 / 胶囊 P6 /
 *      零阈 P7）的**鉴别力**此前只有**负责人侧的人工探针**钉住 ⇒ ⇒ 常驻测试里
 *      只有**正向断言** ⇒ ⇒ 「判据哪天退化了」**不会有人知道** ⇒ ⇒ 本门禁把
 *      那份证据**搬进机器**：把判据源码**在临时目录里变异**、重编译、用**真实
 *      常驻测试**跑 ⇒ ⇒ 断言「变异后**必须判红**，且红在**指定用例**上」。
 *
 *      **为什么必须注入式（而不是多写几条断言）**：多写几条断言只能证明
 *      「判据在**当前**实现下对某些输入给出某些答案」⇒ ⇒ 它**证不了**
 *      「判据一旦被改坏，常驻测试会不会报出来」⇒ ⇒ 后者必须靠**注入一个已知
 *      的退化**、观察**既有**测试是否变红来回答 ⇒ ⇒ 这就是**变异体**。
 *
 *      **四条对照缺一不可**：
 *        ① **基线对照**：未注入 ⇒ 必须**全绿**（rc=0、无 FAILED 行）⇒
 *           否则说明「判据自身或常驻测试已经不健康」⇒ rc=1。
 *        ② **阳性对照**：注入 6 条退化 ⇒ 每条都必须**判红**，且红在**指定用例**
 *           上 ⇒ 仍绿 ⇒ 「判据失去鉴别力」⇒ rc=1；红在**别的**用例 ⇒
 *           「期望表与实现脱节」⇒ rc=1（报出两处用例名，逼人更新期望表）。
 *        ③ **惰性对照**：只改**注释** ⇒ 必须**仍绿** ⇒ 转红 ⇒ 「本门禁只会
 *           报红、不会认绿」⇒ rc=1 ⇒ ⇒ 这一条是「红不是任何 diff 的噪声」的
 *           **装置有效性证明**。
 *        ④ **锚点前置**：每条锚点在判据源码里**必须唯一命中** ⇒ 否则
 *           「变异落在哪」不可知 ⇒ rc=4（对照无效，**拒绝判定**）。
 *
 *      **★ 不写仓库**：判据源码被**复制**到临时目录后才变异 ⇒ ⇒ **主树零改动**
 *      ⇒ ⇒ 门禁自身**零副作用**（可随时在任意中间态上跑）。
 *
 *      **★ 依赖封闭性（本门禁成立的前提）**：`src/GeomPrep/Criteria.cpp` 只
 *      include **公共头** ＋ `<math.h>` ⇒ ⇒ 它**可单独编译**，且可连同**测试
 *      框架** ＋ **真实常驻测试**一起**脱离主库**编译链接 ⇒ ⇒ 注入式自证才
 *      可能 ⇒ ⇒ 若将来该 TU 开始 include **私有头**或**相对路径**，本门禁
 *      会**前置未就绪**（rc=3）⇒ ⇒ 届时须改注入方式，**不得**改成放宽判据。
 *
 *      **退出码**：
 *        0 = 绿（判据有鉴别力，且本门禁自身健康）
 *        1 = 判红（判据失去鉴别力 / 基线不健康 / 惰性对照转红 / 期望表脱节）
 *        3 = 前置未就绪（缺编译器、缺源文件、判据 TU 不再可独立编译）
 *        4 = 对照无效（锚点不唯一、清单 FATAL、编译失败 ⇒ **拒绝判定**）
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/os/re/subprocess/sys/tempfile/shutil）
 *  导出:   CLI：critmut.py --root <源码根> [--selftest]
 *  不变量: 主树零写入；锚点命中数恒为 1（否则 rc=4）；基线与惰性对照恒全绿
 *          （否则 rc=1）；每条变异体必须红在**指定用例**上（否则 rc=1）
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev1  ★ 初版（D-287）：把「四条几何准备判据的『变异体必红』
 *                   证据」从**负责人侧人工探针**搬进**常驻门禁** ⇒ 6 条变异体
 *                   ＋ 惰性对照 ＋ 基线/阳性双对照；判据源码与常驻测试**零改动**
 *                   ⇒ 公共面零改动 ⇒ ABI 零漂移。
 *==============================================================================
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile

# ── 被测面（事实源：仓内路径；不在这里写死行号）──────────────────────────────
CRITERIA_SRC = "src/GeomPrep/Criteria.cpp"
CRITERIA_TEST = "tests/Unit/geomprep/TestGeomOpsCriteria.cpp"
FRAMEWORK_SRCS = ("tests/Framework/Assert.cpp", "tests/Framework/Runner.cpp")

# ── 变异体表 ────────────────────────────────────────────────────────────────
# (id, 锚点原文, 替换文本, 期望判红的用例名, 一句话说明)
# ★ 锚点**不含行首缩进** ⇒ 替换只动表达式、缩进由原文保留。
# ★ 期望用例名与 `tests/Unit/geomprep/TestGeomOpsCriteria.cpp` 里的
#   `XN_TEST(Unit, <名>)` 逐字对应 ⇒ 改名后本表会「红在别的用例」⇒ 逼人更新。
MUTATIONS = (
    ("M1",
     "return (best > ratioMax) || (crossings > 0);",
     "return (best > ratioMax);",
     "GeomOpsCriteriaSelfIntersect",
     "自交判据：删掉「支 B 析取」那一支"),
    ("M2",
     "return (best > ratioMax) || (crossings > 0);",
     "return (best >= ratioMax) || (crossings > 0);",
     "GeomOpsCriteriaSelfIntersect",
     "自交判据：阈值严格性由「>」放宽成「>=」"),
    ("M3",
     "return t > 0.0 && t < 1.0 && u > 0.0 && u < 1.0;",
     "return t >= 0.0 && t <= 1.0 && u >= 0.0 && u <= 1.0;",
     "GeomOpsCriteriaSelfIntersect",
     "真交叉内点判定由开区间放宽成闭区间"),
    ("M4",
     "if (RingContains(pts, ringStart[j], ringCount[j], ringStart[i], ringCount[i]))",
     "if (RingContains(pts, ringStart[i], ringCount[i], ringStart[j], ringCount[j]))",
     "GeomOpsCriteriaRingDepth",
     "环包含的方向颠倒（包含关系写成被包含）"),
    ("M5",
     "return toolR + wearBand;",
     "return toolR;",
     "GeomOpsCriteriaSweepCapsule",
     "胶囊半径漏掉磨损带"),
    ("M6",
     "return (dist <= zeroTol);",
     "return (dist == zeroTol);",
     "GeomOpsCriteriaOnTolerance",
     "零阈判据由「落在零阈带内」退回「严格相等」"),
)

# ── 惰性对照：只改注释 ⇒ 必须仍绿（证明「红」不是任何 diff 的噪声）──────────
LAZY_ANCHOR = " *  文件:   Criteria.cpp"
LAZY_REPLACEMENT = " *  文件:   Criteria.cpp  （惰性对照：只改注释，行为不变）"

# ── 生成的 main（只声明判据那几条用例 ⇒ 避开 TestMain.cpp 的全量清单）───────
# ★ 用例名从**常驻测试源码里解析** ⇒ 不在门禁里再抄一份名单（抄两份就会分叉）。
RE_CASE = re.compile(r"XN_TEST\(\s*Unit\s*,\s*([A-Za-z0-9_]+)\s*\)")

MAIN_TEMPLATE = """// ★ 由 critmut.py 生成（临时文件，不入仓库）。
//   只声明判据那几条用例 ⇒ 全量清单交叉校验不适用（TestMain.cpp 是负责人
//   独占的登记面，门禁不得改它，也不得依赖它）。
#include "Framework/Runner.h"

int main(int argc, char** argv)
{
    static const xntest::DeclaredCase kDeclared[] = {
%s
    };
    return xntest::RunAll(kDeclared,
                          sizeof(kDeclared) / sizeof(kDeclared[0]), argc, argv);
}
"""

RE_FAILED_CASE = re.compile(r"FAILED\]\s+XnTest\.Unit\.([A-Za-z0-9_]+)")
RE_SUMMARY = re.compile(r"^suites=\d+\s+cases=(\d+)\s+asserts=(\d+)\s+failed=(\d+)",
                        re.M)


# ── 退出码 ──────────────────────────────────────────────────────────────────
GREEN = 0
RED = 1
SKIP = 3
INVALID = 4


def eprint(*args: object) -> None:
    print(*args, file=sys.stderr)


def short(text: str, n: int = 1200) -> str:
    """诊断摘录取**开头**（编译诊断从开头写起；取尾部会只剩二进制噪声）。"""
    text = text.replace("\x00", "�")
    return text if len(text) <= n else text[:n] + "\n…（截断）"


def find_compiler() -> str | None:
    """找 C++ 编译器 ⇒ 找不到则**前置未就绪**（rc=3），不静默假绿。"""
    for name in (os.environ.get("XN_CXX"), "g++", "c++", "clang++"):
        if not name:
            continue
        found = shutil.which(name)
        if found:
            return found
    return None


def read_text(path: str) -> str:
    with open(path, "r", encoding="utf-8") as fh:
        return fh.read()


def parse_cases(test_src: str) -> list[str]:
    """从常驻测试源码解析判据用例名（**不另抄名单**）。"""
    return RE_CASE.findall(test_src)


def build_main(cases: list[str], path: str) -> None:
    body = "".join('        {"Unit", "%s"},\n' % c for c in cases)
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(MAIN_TEMPLATE % body)


def run_cmd(cmd: list[str]) -> tuple[int, str]:
    """跑一条命令并**容错**取回输出。

    ★ **不能用 `text=True`**：编译/链接的诊断里可能出现**非 UTF-8 字节**
    （实测踩到：`UnicodeDecodeError: 'utf-8' codec can't decode byte 0xf3`）
    ⇒ ⇒ 那会让门禁**以 traceback 崩掉**、退出码恰好落在「判红」区间
    ⇒ ⇒ **装置自己的崩溃会被误读成「判据失去鉴别力」** ⇒ ⇒ 一律按字节取回、
    再用 `errors="replace"` 解码 ⇒ ⇒ **任何情况下都不抛 UnicodeDecodeError**。
    """
    proc = subprocess.run(cmd, capture_output=True)
    raw = (proc.stdout or b"") + (proc.stderr or b"")
    return proc.returncode, raw.decode("utf-8", errors="replace")


def compile_support(cxx: str, root: str, work: str) -> tuple[bool, str, list[str]]:
    """把**框架 ＋ 常驻测试 ＋ 生成的 main** 编成目标文件（**只编一次**）。

    ★ 这三个 TU 在所有变体里都不变 ⇒ ⇒ 只编一次、各变体只重编**判据 TU**
    ⇒ ⇒ 整门禁的墙钟时间从「8 × 全量编译」降到「1 次全量 ＋ 8 次单 TU」。
    返回 (是否成功, 输出, 目标文件列表)。
    """
    objs: list[str] = []
    units = [(os.path.join(root, FRAMEWORK_SRCS[0]), os.path.join(work, "Assert.o")),
             (os.path.join(root, FRAMEWORK_SRCS[1]), os.path.join(work, "Runner.o")),
             (os.path.join(root, CRITERIA_TEST),
              os.path.join(work, "TestGeomOpsCriteria.o")),
             (os.path.join(work, "main_crit.cpp"),
              os.path.join(work, "main_crit.o"))]
    for src, obj in units:
        cmd = [cxx, "-std=c++20", "-O0", "-c",
               "-I", os.path.join(root, "include"),
               "-I", os.path.join(root, "tests"),
               "-I", work, src, "-o", obj]
        rc, out = run_cmd(cmd)
        if rc != 0:
            return False, out, []
        objs.append(obj)
    return True, "", objs


def compile_variant(cxx: str, root: str, work: str, src_text: str,
                    support: list[str]) -> tuple[bool, str]:
    """把（可能变异的）判据源码编成 .o，并与支撑对象链接成可执行文件。

    返回 (是否成功, 输出或可执行文件路径)。
    """
    crit = os.path.join(work, "Criteria_variant.cpp")
    with open(crit, "w", encoding="utf-8") as fh:
        fh.write(src_text)
    obj = os.path.join(work, "Criteria_variant.o")
    cmd = [cxx, "-std=c++20", "-O0", "-c",
           "-I", os.path.join(root, "include"),
           "-I", os.path.join(root, "tests"),
           "-I", work, crit, "-o", obj]
    rc, out = run_cmd(cmd)
    if rc != 0:
        return False, out
    exe = os.path.join(work, "crit_mut")
    link = [cxx] + support + [obj, "-o", exe]
    rc, out = run_cmd(link)
    if rc != 0:
        return False, out
    return True, exe


def run_variant(exe: str) -> tuple[int, str]:
    rc, out = run_cmd([exe])
    return rc, out


def classify(rc: int, out: str) -> tuple[str, list[str], str]:
    """把一次运行判成四种状态之一（纯函数 ⇒ 可被 selftest 钉住）。

    返回 (状态, 失败用例名列表, 摘要)。
      green          全绿
      red            有用例判红
      fatal          清单交叉校验 FATAL（⇒ 对照无效，不是「判据红」）
      broken         没跑起来（无汇总行 ⇒ 装置无效）
    """
    if "FATAL" in out:
        return "fatal", [], "清单交叉校验 FATAL"
    failed = RE_FAILED_CASE.findall(out)
    if failed:
        return "red", failed, "失败用例 " + ", ".join(sorted(set(failed)))
    m = RE_SUMMARY.search(out)
    if not m:
        return "broken", [], "无汇总行（装置未跑起来）"
    cases, asserts, nfail = int(m.group(1)), int(m.group(2)), int(m.group(3))
    if rc != 0:
        return "broken", [], ("退出码 %d 非 0 但无失败用例行" % rc)
    if nfail != 0:
        return "red", [], "failed=%d" % nfail
    return "green", [], "cases=%d asserts=%d failed=0" % (cases, asserts)


def apply_mutation(src: str, anchor: str, replacement: str) -> tuple[bool, str]:
    """在源码里注入变异 ⇒ 锚点必须**唯一命中** ⇒ 否则返回 (False, 说明)。"""
    n = src.count(anchor)
    if n != 1:
        return False, "锚点命中 %d 处（须恰好 1 处）" % n
    return True, src.replace(anchor, replacement, 1)


def run_gate(root: str) -> int:
    cxx = find_compiler()
    if cxx is None:
        eprint("[critmut] 前置未就绪：找不到 C++ 编译器 ⇒ rc=%d（不静默假绿）" % SKIP)
        return SKIP
    crit_path = os.path.join(root, CRITERIA_SRC)
    test_path = os.path.join(root, CRITERIA_TEST)
    for p in (crit_path, test_path):
        if not os.path.isfile(p):
            eprint("[critmut] 前置未就绪：缺少 %s ⇒ rc=%d" % (p, SKIP))
            return SKIP
    for rel in FRAMEWORK_SRCS:
        if not os.path.isfile(os.path.join(root, rel)):
            eprint("[critmut] 前置未就绪：缺少 %s ⇒ rc=%d" % (rel, SKIP))
            return SKIP

    crit_src = read_text(crit_path)
    cases = parse_cases(read_text(test_path))
    if not cases:
        eprint("[critmut] 前置未就绪：常驻测试里解析不到判据用例名 ⇒ rc=%d" % SKIP)
        return SKIP
    for _mid, _a, _r, expect, _d in MUTATIONS:
        if expect not in cases:
            eprint("[critmut] 对照无效：期望用例 `%s` 不在常驻测试的用例清单里"
                   "（%s）⇒ rc=%d" % (expect, ", ".join(cases), INVALID))
            return INVALID

    work = tempfile.mkdtemp(prefix="xn-critmut-")
    try:
        build_main(cases, os.path.join(work, "main_crit.cpp"))

        # ── 支撑目标文件（框架 ＋ 常驻测试 ＋ 生成的 main）：**只编一次** ──────
        ok, out, support = compile_support(cxx, root, work)
        if not ok:
            eprint("[critmut] 前置未就绪：框架/常驻测试**编译失败** ⇒ rc=%d" % SKIP)
            eprint(short(out))
            return SKIP

        # ── ① 基线对照：未注入必须全绿 ──────────────────────────────────────
        ok, out = compile_variant(cxx, root, work, crit_src, support)
        if not ok:
            eprint("[critmut] 对照无效：判据 TU **编译失败** ⇒ rc=%d" % INVALID)
            eprint(short(out))
            return INVALID
        rc, out = run_variant(out)
        state, failed, detail = classify(rc, out)
        if state != "green":
            eprint("[critmut] 判红：基线对照**不是全绿**（%s）⇒ rc=%d" % (detail, RED))
            eprint(short(out))
            return RED
        print("[critmut] 基线对照：全绿（%s）" % detail)

        # ── ③ 惰性对照：只改注释必须仍绿 ───────────────────────────────────
        ok, mutated = apply_mutation(crit_src, LAZY_ANCHOR, LAZY_REPLACEMENT)
        if not ok:
            eprint("[critmut] 对照无效：惰性对照锚点 %s ⇒ rc=%d" % (mutated, INVALID))
            return INVALID
        ok, exe = compile_variant(cxx, root, work, mutated, support)
        if not ok:
            eprint("[critmut] 对照无效：惰性对照**编译失败** ⇒ rc=%d" % INVALID)
            eprint(exe[-2000:])
            return INVALID
        rc, out = run_variant(exe)
        state, _f, detail = classify(rc, out)
        if state != "green":
            eprint("[critmut] 判红：惰性对照**转红**（%s）⇒ 本门禁只会报红、"
                   "不会认绿 ⇒ rc=%d" % (detail, RED))
            eprint(short(out))
            return RED
        print("[critmut] 惰性对照：仍绿（只改注释不改变行为）")

        # ── ② 阳性对照：6 条变异体必须红在指定用例上 ────────────────────────
        bad = []
        for mid, anchor, repl, expect, desc in MUTATIONS:
            ok, mutated = apply_mutation(crit_src, anchor, repl)
            if not ok:
                eprint("[critmut] 对照无效：%s 的锚点 %s ⇒ rc=%d" % (mid, mutated, INVALID))
                return INVALID
            ok, exe = compile_variant(cxx, root, work, mutated, support)
            if not ok:
                eprint("[critmut] 对照无效：%s **编译失败** ⇒ rc=%d" % (mid, INVALID))
                eprint(short(exe))
                return INVALID
            rc, out = run_variant(exe)
            state, failed, detail = classify(rc, out)
            if state == "fatal":
                eprint("[critmut] 对照无效：%s 触发清单 FATAL ⇒ rc=%d" % (mid, INVALID))
                eprint(short(out))
                return INVALID
            if state == "broken":
                eprint("[critmut] 对照无效：%s 的运行**没跑起来**（%s）⇒ rc=%d"
                       % (mid, detail, INVALID))
                eprint(short(out))
                return INVALID
            if state == "green":
                bad.append("%s 变异后**仍绿** ⇒ 判据对该退化失去鉴别力（%s）" % (mid, desc))
                continue
            if expect not in failed:
                bad.append("%s 红了但红在 `%s`（期望 `%s`）⇒ 期望表与实现脱节"
                           % (mid, ", ".join(sorted(set(failed))) or "?", expect))
                continue
            print("[critmut] %s：判红于 `%s` ✔（%s）" % (mid, expect, desc))
        if bad:
            eprint("[critmut] 判红：%d 条变异体未按预期判红 ⇒ rc=%d" % (len(bad), RED))
            for line in bad:
                eprint("  └─ " + line)
            return RED
        print("[critmut] 阳性对照：%d 条变异体全部按预期判红" % len(MUTATIONS))
        print("[critmut] 结论：四条判据的鉴别力**已被机器钉住**（退化了会自己报出来）")
        return GREEN
    finally:
        shutil.rmtree(work, ignore_errors=True)


def selftest() -> int:
    """用**合成输出**钉住 classify 的四态判定（正反例各一组）。

    ★ 不注入、不编译 ⇒ 纯逻辑自测（秒级）⇒ ⇒ CI 每次都跑得起。
    """
    good = ("suites=1 cases=4 asserts=64 failed=0\ngate-failed=0 xfailed=0\n")
    red = ("[  FAILED] XnTest.Unit.GeomOpsCriteriaSelfIntersect  asserts=22  failed=1  \n"
           "suites=1 cases=4 asserts=64 failed=1\n")
    fatal = "FATAL 清单与注册表不一致 4 处：请同步 TestMain.cpp 的声明清单与 CMake 登记\n"

    cases = [
        ("全绿读数必须判 green", (0, good), "green"),
        ("有 FAILED 行必须判 red", (1, red), "red"),
        ("FATAL 必须判 fatal（不是 red）", (4, fatal), "fatal"),
        ("无汇总行必须判 broken", (0, ""), "broken"),
        ("非 0 退出但无失败用例行必须判 broken", (2, good), "broken"),
    ]
    bad = 0
    for name, args, want in cases:
        got = classify(args[0], args[1])[0]
        if got != want:
            print("selftest FAILED %s：期望 %s，实得 %s" % (name, want, got))
            bad += 1
    # 锚点唯一性：0 处与 2 处都必须被拒
    for name, src, anchor in (
            ("锚点零命中必须被拒", "abc", "zzz"),
            ("锚点多命中必须被拒", "xx xx", "xx")):
        ok, _msg = apply_mutation(src, anchor, "y")
        if ok:
            print("selftest FAILED %s" % name)
            bad += 1
    if bad:
        print("critmut selftest FAILED：%d 项" % bad)
        return 1
    print("critmut selftest OK：%d 组用例全绿" % (len(cases) + 2))
    return 0


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description="几何准备判据的变异体自证门禁")
    ap.add_argument("--root", default=".", help="源码根（默认当前目录）")
    ap.add_argument("--selftest", action="store_true", help="跑判据自测（合成夹具）")
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()
    try:
        return run_gate(os.path.abspath(args.root))
    except Exception:  # ★ 装置自身的异常**不得冒充「判据判红」**
        # ⇒ 崩在别处（编码、IO、工具缺失…）若让退出码恰好落在「判红」区间，
        #   读数会被误读成「判据失去鉴别力」⇒ ⇒ **显式声明「这是门禁自身异常」**
        #   并照样判红（不许静默跳过 ⇒ 门禁坏了就得修）。
        import traceback
        eprint("[critmut] ★ 门禁自身异常（**不是**判据判红）⇒ rc=%d" % RED)
        traceback.print_exc()
        return RED


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
