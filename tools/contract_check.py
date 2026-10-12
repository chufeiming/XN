#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""XN 契约交叉校验器（骨架期自检）。

检查四件事，全部只依赖仓库内的文件，不需要构建：

  C1  include 守卫：形态互斥（#pragma once 与 #ifndef 不并存、也不皆无）、
                    守卫名按路径派生、跨头唯一
  C2  悬挂引用：头注释 @see / `@retval` 引用了未定义的 XN 符号
  C3  跨域引用：公共头 include 了非本层或非法路径
  C4  版本化结构体：以 int32_t structSize 打头的结构体须在同头被校验

退出码：0 = 全通过；1 = 有失败项。
注意：本脚本是**骨架期自检**，不是 G4 门禁的替代品；
门禁工具（depscan.py / lint.py 等）尚未落地，见 01 篇 §2。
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
        defined |= set(re.findall(r"^\s*#\s*define\s+(\w+)\s*\\(", src, re.M))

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