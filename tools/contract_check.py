#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   contract_check.py
 *  模块:   tools（工程工具） / check（契约交叉自检）
 *  职责:   骨架期快速自检：include 守卫 / 悬挂引用 / include 白名单 / 文档引用
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是原型，不是门禁。** 它的四条判据（C1 守卫、C2 悬挂引用、
 *      C3 include 白名单、C4 文档引用）已被正式门禁分别接管：
 *
 *          C1 → plancheck.py 的 L014（include 守卫，含路径派生与跨头唯一）
 *          C2 → lint.py      的 L013（注释/正文引用未定义标识符）
 *          C3 → depscan.py   的 D001（路径前缀白名单）+ D002（层升序）
 *          C4 → （暂无正式门禁；文档-契约对齐仍靠评审 + 本脚本兜底）
 *
 *      保留它的理由只有一条：**在没有 CMake、没有编译器、Python 刚装上的
 *      那一刻，它是唯一能在三秒内给出"头契约自洽吗"答案的东西。**
 *      正式判据一落地，它的角色就从"门禁"降为"开发期冒烟"，因此本文件
 *      刻意不追求完备——它宁可漏报，也绝不误报到让人不再看它。
 *
 *      ⚠️ **它的 C2 与 lint 的 L013 有同一处已知盲区**：枚举值抽取
 *      需按 `typedef enum X { ... } Name;` 的**跨行块**匹配，早期版本只取
 *      单行 typedef 而漏掉全部枚举值。lint.py 已修（RE_ENUM_VAL 改用
 *      非捕获组）；本文件保持简单，误报由调用方人工判读。
 *------------------------------------------------------------------------------
 *  依赖:   core/status（无；纯文本分析，零第三方依赖）
 *  导出:   无（命令行工具）
 *  不变量: 退出码 0 = 全通过；1 = 有失败项
 *  线程:   immutable（单进程、无状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-12  rev1  初版（项目负责人自建，用于在无编译器的宿主上自检）
 *      2026-10-13  rev2  补盒式头；登记与正式门禁的分工（C1–C4 去向）
 *============================================================================*/

"""
from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
INC = ROOT / "include" / "XN"
TXT = ROOT / "txt" / "XN"

problems: list[tuple[str, str, str]] = []


def fail(cid: str, path: Path, msg: str) -> None:
    problems.append((cid, str(path.relative_to(ROOT)), msg))


# ── C1 include 守卫 ─────────────────────────────────────────────────────────
def expected_guard(h: Path) -> str:
    rel = h.relative_to(INC).with_suffix("")
    return "XN_" + "_".join(rel.parts).upper() + "_H"


def check_guards() -> list[Path]:
    headers = sorted(INC.rglob("*.h"))
    seen: dict[str, Path] = {}
    for h in headers:
        src = h.read_text(encoding="utf-8")
        has_pragma = "#pragma once" in src
        guards = re.findall(r"^\s*#ifndef\s+(\w+)\s*$", src, re.M)
        if has_pragma and guards:
            fail("C1", h, "`#pragma once` 与 `#ifndef` 守卫并存（形态互斥）")
        elif not has_pragma and not guards:
            fail("C1", h, "既无 `#pragma once` 也无 `#ifndef` 守卫")
        if guards:
            g = guards[0]
            exp = expected_guard(h)
            if g != exp:
                fail("C1", h, f"守卫名 `{g}` 与路径派生名 `{exp}` 不符")
            if g in seen:
                fail("C1", h, f"守卫名 `{g}` 与 {seen[g].relative_to(ROOT)} 重复")
            seen[g] = h
        # 守卫必须以对应 #endif 收尾
        if not re.search(r"#endif\s*/\*\s*" + re.escape(expected_guard(h)) + r"\s*\*/", src):
            fail("C1", h, "文件末尾缺少与守卫名对应的 `#endif /* GUARD */`")
    return headers


# ── C2 悬挂引用 ─────────────────────────────────────────────────────────────
DEFINE_RE = re.compile(
    r"^\s*(?:typedef\b.*?\b(?P<ty>\w+)\s*(?:\[[^\]]*\])?\s*;|#define\s+(?P<mc>\w+))",
    re.M,
)
FUNC_RE = re.compile(r"^\s*(?:[A-Za-z_][\w \*]*?\s+)?(?P<fn>Xn\w+)\s*\(", re.M)
REF_RE = re.compile(r"`(Xn[A-Za-z0-9_]+|XN_[A-Z0-9_]+)`")


def check_refs(headers: list[Path]) -> None:
    defined: set[str] = set()
    for h in headers:
        src = h.read_text(encoding="utf-8")
        defined |= {m.group("mc") for m in DEFINE_RE.finditer(src) if m.group("mc")}
        defined |= {m.group("fn") for m in FUNC_RE.finditer(src)}
        defined |= set(re.findall(r"\}\s*(Xn\w+)\s*;", src))          # typedef 别名
        defined |= set(re.findall(r"^\s*#\s*define\s+(\w+)\s*\(", src, re.M))

    for h in headers:
        src = h.read_text(encoding="utf-8")
        # 只校验头注释区（盒式头 + Doxygen），排除代码体
        for m in re.finditer(r"@(?:see|retval)\s+([^\n]*)", src):
            for tok in REF_RE.findall(m.group(1)):
                if tok not in defined:
                    fail("C2", h, f"注释引用未定义的符号 `{tok}`")


def check_docs() -> None:
    """文档引用的 XN 符号必须在契约头中确有定义，或已标注「待新增契约」。"""
    if not TXT.is_dir():
        return
    headers = sorted(INC.rglob("*.h"))
    corpus = "\n".join(h.read_text(encoding="utf-8") for h in headers)
    known = set(DEFINE_RE.findall(corpus) and
                [m.group("mc") for m in DEFINE_RE.finditer(corpus) if m.group("mc")])
    known |= {m.group("fn") for m in FUNC_RE.finditer(corpus)}
    known |= set(re.findall(r"\}\s*(Xn\w+)\s*;", corpus))

    for md in sorted(TXT.rglob("*.md")):
        src = md.read_text(encoding="utf-8")
        if "待新增契约" in src:          # 该文档已声明存在未冻结契约，跳过全量校验
            continue
        for tok in sorted(set(REF_RE.findall(src))):
            if tok.startswith("XN_SEG_") or tok in ("XN_NOT_IMPLEMENTED",):
                continue
            if tok not in known and tok not in corpus:
                fail("C4", md, f"引用了契约头中不存在的符号 `{tok}`")


# ── C3 include 白名单 ───────────────────────────────────────────────────────
ALLOWED_ROOTS = ("XN/", "XK/", "Xk/")
STD_OK = re.compile(r"^\s*#include\s*<([^>]+)>")
LOCAL_RE = re.compile(r'^\s*#include\s*"([^"]+)"')


def check_includes(headers: list[Path]) -> None:
    for h in headers:
        src = h.read_text(encoding="utf-8")
        for m in LOCAL_RE.finditer(src):
            p = m.group(1)
            if not p.startswith(ALLOWED_ROOTS):
                fail("C3", h, f"include 路径不在白名单：{p}")
            elif p.startswith("XN/"):
                target = INC / p[len("XN/"):]
                if not target.exists():
                    fail("C3", h, f"include 的头不存在：{p}")


# ── 主流程 ──────────────────────────────────────────────────────────────────
def main() -> int:
    if not INC.is_dir():
        print("ERROR: include/XN 不存在", file=sys.stderr)
        return 1
    headers = check_guards()
    check_refs(headers)
    check_includes(headers)
    check_docs()

    print(f"XN 契约交叉校验：扫描 {len(headers)} 个公共头")
    if not problems:
        print("C1 守卫 / C2 悬挂引用 / C3 include 白名单 / C4 文档引用：全部通过")
        return 0

    by_code: dict[str, list[tuple[str, str]]] = {}
    for cid, path, msg in problems:
        by_code.setdefault(cid, []).append((path, msg))
    print()
    for cid in sorted(by_code):
        print(f"[{cid}] {len(by_code[cid])} 项")
        for path, msg in by_code[cid]:
            print(f"  {path}: {msg}")
    print()
    print(f"合计 {len(problems)} 项问题")
    return 1


if __name__ == "__main__":
    sys.exit(main())
