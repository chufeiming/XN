#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   structfloat.py
 *  模块:   tools（工程工具） / structfloat（结构体承载浮点的入参门禁）
 *  职责:   公共入口以结构体指针承载浮点入参时，该结构体的浮点字段必须被审计过
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **判据来源**：《23 篇》**D-94** —— W45 的 NaN/Inf 审计按**入口签名里的
 *      double/float token** 枚举入口 ⇒ "浮点藏在结构体指针里"的入口**根本没进**
 *      那 31 条名单 ⇒ 属**枚举口径不完整**。本门禁把这一类变成**可清零的清单**。
 *
 *      **判定语义（不靠静态猜测实现有没有写 `isfinite`）**：静态猜测必然误报
 *      （守卫写法五花八门，且"已审计"是**过程事实**不是代码事实）⇒ 采用**审计
 *      台账式**判定：
 *        ① **枚举**：扫 `include/XN/**.h`，找出所有含 `double` 字段的公共结构体；
 *           再扫所有公共入口，找出**以这些结构体指针为入参**的入口 ⇒ 产出
 *           (入口, 结构体, 浮点字段) 三元组清单。
 *        ② **台账**：`tools/structfloat-audit.txt` 记录**已审计并处理完毕**的条目。
 *        ③ **判定**：清单里有、台账里没有 ⇒ **未审计** ⇒ 判红；台账里有、清单里
 *           没有 ⇒ **陈旧条目** ⇒ 判红（台账只减不增，防假绿）。
 *      ⇒ 门禁语义 =「这一类必须被审计过，审计过的必须登记」：既是**防新增**
 *      （新结构体/新入口自动进清单），也是**驱动清零**（未审计即红）。
 *
 *      **枚举口径（什么算"入参方向"）**：
 *        - 形参为 `const Xxx*` ⇒ **入参方向**（只读入参）⇒ 计入清单。
 *        - 形参为 `Xxx*`（**非 const**）⇒ **出参方向**（结构性出参，调用方可写）
 *          ⇒ **不计入**（`XnEntry_Default(XnEntryOpts*)` 属此类；把出参当入参去
 *          校验就是**过度校验**）。
 *        - **嵌套展开**：结构体里**值类型**的子结构体字段继续展开（深度上限 2），
 *          字段路径用点号记（`pos.tolChord` / `entryDir.x`）；**指针**字段不展开
 *          （那是指向另一个入参的引用，不是"承载浮点"）。
 *
 *      **台账格式**（`tools/structfloat-audit.txt`，每行一条，`|` 分隔 7 段）：
 *          `STRUCTFLOAT | <入口> | <结构体>.<字段路径> | <处置> | <理由> | <轮次> | <负责人>`
 *          处置取 `GUARD`（已加非有限拒绝）/ `PRE-EXISTING`（既有守卫已覆盖，
 *          判据与错误码原样保留）/ `NA`（该入口**不读**该字段 ⇒ 不适用）/
 *          `STUB`（诚实桩，浮点字段不会被读）。
 *          **登记纪律**：只登记**真正审计并处理完**的条目；**不得**把全树一次性
 *          登记为已审计（那是假绿）⇒ 未审计的条目让门禁**如实红着**，作为下一批
 *          的驱动。
 *
 *      **如何新增登记**：审计完一个 (入口, 结构体, 字段) 后在台账里加一行；键
 *          （入口 + `结构体.字段路径`）必须与本脚本的清单**逐字一致**——用
 *          `--list` 打印清单来抄，别手打。
 *
 *      **只读仓库**：本脚本只读 `include/XN/**` 与自己的台账文件，不改动仓库
 *          其它任何文件。
 *
 *      **两个必踩的坑（后来者请先读这一段）**：
 *        ① **台账假绿**——`const XnTool*` 也是**入参方向** ⇒ `XnTool` 的 14 个
 *           `double` 字段会进清单（属 Tool 层，本组**没有审计**）⇒ 若台账按
 *           **入口**登记，就会把"别的层的、没审计过的字段"登记成已处理 ⇒ **假绿**。
 *           ⇒ **台账必须按结构体粒度对齐**：只登记本批**真正审计过的结构体**的
 *           条目，其余（别的层的结构体）留在"未审计"清单里让门禁红着。
 *        ② **键定义内部不一致**——清单项的键若含入口前缀、而判定时又拼一次
 *           前缀，则**每一条**都会误判成"未审计"（本脚本初版即如此：988 条全部
 *           误报未审计 + 全部误报陈旧）。⇒ **键必须有单一真源**：清单项存
 *           `结构体.字段`，比较时统一拼成 `入口|结构体.字段`。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/json/os/re/sys/pathlib）
 *          + 本目录 ghostapi.py 的 C++ 扫描器（注释/字符串剥离、预处理置空）
 *  导出:   CLI：structfloat.py [--root <源码根>] [--ledger <台账>] [--list] [--json]
 *  不变量: 同一棵树两次运行**输出逐字节相同**（遍历按路径排序、输出按键排序）；
 *          台账不得有未命中的条目；只读仓库（只写自己的台账文件）
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（门禁工具组：把 D-94 的第三类浮点入参变成永久门禁）
==============================================================================
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Set, Tuple

try:
    from ghostapi import blank_preprocessor, strip_comments_and_strings
except ImportError:                                  # pragma: no cover
    print("ERROR: structfloat.py 依赖同目录的 ghostapi.py（文本剥离器真值源）。"
          "请确认 tools/ 下两个文件都在，并以 `python tools/structfloat.py` 运行"
          "（脚本目录须在 sys.path 上）。", file=sys.stderr)
    raise

ROOT = Path(__file__).resolve().parent.parent

# 嵌套展开的深度上限：顶层结构体 + 一层子结构体（`pos.tolChord` / `entryDir.x`）
MAX_DEPTH = 2

# 公共结构体：`typedef struct [XnName] { ... } [Alias];`
RE_STRUCT_OPEN = re.compile(r"typedef\s+struct\s+(?:Xn[A-Za-z0-9_]+\s*)?\{")
# 结构体字段：`[const] Type name[array];`（一行一条）
RE_FIELD = re.compile(r"^\s*(?:const\s+)?([A-Za-z_]\w*)\s+(\w+)\s*(\[[^\]]*\])?\s*;",
                      re.M)
# 公共入口声明：`XnName(params);`（声明式；`{` 开头的定义不进本扫描面）
RE_DECL = re.compile(r"\b(Xn[A-Za-z0-9_]*)\s*\(([^;{()]*(?:\([^()]*\)[^;{()]*)*)\)\s*;")
# 形参里的结构体指针：`[const] Type* name`
RE_PARAM_PTR = re.compile(r"(?:^|,)\s*(const\s+)?([A-Za-z_]\w*)\s*\*\s*(\w+)?")

# 处置类别（台账第 4 段）
DISPOSITIONS = ("GUARD", "PRE-EXISTING", "NA", "STUB")


# ── 文本预处理 ────────────────────────────────────────────────────────────────
def read_code(path: Path) -> str:
    """读公共头并做扫描前处理（剥注释/字符串、置空预处理行）。"""
    text = path.read_text(encoding="utf-8", errors="replace")
    return blank_preprocessor(strip_comments_and_strings(text))


def parse_structs(code: str) -> Dict[str, List[Tuple[str, str]]]:
    """扫出公共结构体 → [(字段名, 字段类型名)]（数组字段不计：不是标量浮点）。"""
    out: Dict[str, List[Tuple[str, str]]] = {}
    for m in RE_STRUCT_OPEN.finditer(code):
        depth = 1
        i = m.end()
        while i < len(code) and depth > 0:
            if code[i] == "{":
                depth += 1
            elif code[i] == "}":
                depth -= 1
            i += 1
        if depth != 0:
            continue
        body = code[m.end():i - 1]
        tail = code[i:]
        name_m = re.match(r"\s*(Xn[A-Za-z0-9_]+)\s*;", tail)
        if name_m is None:
            continue
        name = name_m.group(1)
        fields: List[Tuple[str, str]] = []
        for fm in RE_FIELD.finditer(body):
            if fm.group(3):            # 数组字段：不是标量浮点承载
                continue
            fields.append((fm.group(2), fm.group(1)))
        out[name] = fields
    return out


def parse_decls(code: str) -> List[Tuple[str, str]]:
    """扫出公共入口声明 → [(函数名, 形参串)]（跳过函数指针 typedef）。"""
    out: List[Tuple[str, str]] = []
    for m in RE_DECL.finditer(code):
        fn, params = m.group(1), m.group(2)
        if "(*" in params:
            continue                  # 函数指针：不是公共入口
        out.append((fn, params))
    return out


# ── 浮点字段收集 ──────────────────────────────────────────────────────────────
def float_fields(structs: Dict[str, List[Tuple[str, str]]], name: str,
                 depth: int = 0, prefix: str = "") -> List[str]:
    """结构体携带的浮点字段路径（`double` 直接字段 + 值类型子结构体的展开）。"""
    res: List[str] = []
    for fname, ftype in structs.get(name, []):
        if ftype == "double":
            res.append(prefix + fname)
        elif ftype in structs and depth < MAX_DEPTH:
            res.extend(float_fields(structs, ftype, depth + 1, prefix + fname + "."))
    return res


# ── 枚举清单 ──────────────────────────────────────────────────────────────────
def collect(root: Path) -> Tuple[List[Dict[str, str]], Dict[str, int]]:
    """枚举 (入口, 结构体, 浮点字段) 清单与统计。

    @return (清单, 统计)。清单按 (入口, 结构体, 字段) 排序 ⇒ 两次运行逐字节相同。
    """
    inc = root / "include" / "XN"
    structs: Dict[str, List[Tuple[str, str]]] = {}
    struct_path: Dict[str, str] = {}
    decls: List[Tuple[str, str, str]] = []      # (函数名, 形参串, 头文件相对路径)
    headers = 0
    for p in sorted(inc.rglob("*.h")):
        headers += 1
        code = read_code(p)
        rel = p.relative_to(root).as_posix()
        for name, fields in parse_structs(code).items():
            structs.setdefault(name, fields)
            struct_path.setdefault(name, rel)
        for fn, params in parse_decls(code):
            decls.append((fn, params, rel))

    items: List[Dict[str, str]] = []
    seen: Set[Tuple[str, str, str]] = set()
    entry_count = 0
    for fn, params, rel in decls:
        # 入参方向：`const Xxx*`（只读入参）；非 const 指针是出参方向 ⇒ 不计。
        in_params: Set[str] = set()
        for pm in RE_PARAM_PTR.finditer(params):
            constness, typ = pm.group(1), pm.group(2)
            if constness and typ in structs:
                in_params.add(typ)
        if not in_params:
            continue
        entry_count += 1
        for sname in sorted(in_params):
            for field in float_fields(structs, sname):
                key = (fn, sname, field)
                if key in seen:
                    continue
                seen.add(key)
                items.append({
                    "entry": fn,
                    "struct": sname,
                    "field": field,
                    "key": f"{sname}.{field}",
                    "path": struct_path.get(sname, rel),
                })
    items.sort(key=lambda it: (it["entry"], it["struct"], it["field"]))
    stats = {
        "headers": headers,
        "float_structs": len([s for s, f in structs.items()
                              if any(t == "double" for _, t in f)]),
        "entries": entry_count,
        "items": len(items),
    }
    return items, stats


# ── 审计台账 ──────────────────────────────────────────────────────────────────
def load_ledger(path: Path) -> Tuple[Dict[str, str], List[str]]:
    """读审计台账 → (键 → 处置, 坏条目列表)。

    格式 7 段：`STRUCTFLOAT | <入口> | <结构体>.<字段> | <处置> | <理由> | <轮次> |
    <负责人>`（与 `tools/deadopts-bless.txt` 同形：理由/轮次/负责人缺一即坏条目
    ——"裸条目进不来"）。
    """
    table: Dict[str, str] = {}
    bad: List[str] = []
    if not path.is_file():
        return table, bad
    for ln, raw in enumerate(path.read_text(encoding="utf-8").split("\n"), 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        parts = [p.strip() for p in s.split("|")]
        if len(parts) != 7:
            bad.append(f"{path.as_posix()}:{ln}: 台账条目缺段（须 7 段）：{s[:60]}")
            continue
        rule, entry, key, disp, reason, rnd, owner = parts
        if rule != "STRUCTFLOAT":
            bad.append(f"{path.as_posix()}:{ln}: 规则号须为 STRUCTFLOAT，实为 `{rule}`")
            continue
        if disp not in DISPOSITIONS:
            bad.append(f"{path.as_posix()}:{ln}: 处置须为 {'/'.join(DISPOSITIONS)}，"
                       f"实为 `{disp}`")
            continue
        if not entry or not key or not reason or not rnd or not owner:
            bad.append(f"{path.as_posix()}:{ln}: 台账条目缺入口/键/理由/轮次/负责人")
            continue
        if key in table:
            bad.append(f"{path.as_posix()}:{ln}: 键 `{key}` 重复登记")
            continue
        table[f"{entry}|{key}"] = disp
    return table, bad


# ── 判定 ──────────────────────────────────────────────────────────────────────
def analyze(root: Path, ledger_path: Path) -> Dict[str, object]:
    """主判据：清单与台账求差。返回可 JSON 化的结果字典。"""
    items, stats = collect(root)
    ledger, bad = load_ledger(ledger_path)
    keys = {it["key"] for it in items}
    unaudited = [it for it in items if f"{it['entry']}|{it['key']}" not in ledger]
    stale = sorted(k for k in ledger if k.split("|", 1)[1] not in keys)
    return {
        "stats": stats,
        "items": items,
        "ledger_size": len(ledger),
        "unaudited": unaudited,
        "stale": stale,
        "ledger_bad": bad,
        "violations": len(unaudited) + len(stale) + len(bad),
    }


def report(res: Dict[str, object], as_json: bool) -> int:
    """打印结果并返回退出码（0 = 全过；1 = 有未审计/陈旧/坏条目）。"""
    stats = res["stats"]
    unaudited = res["unaudited"]
    stale = res["stale"]
    bad = res["ledger_bad"]
    if as_json:
        print(json.dumps({
            "stats": stats,
            "ledger_size": res["ledger_size"],
            "unaudited": unaudited,
            "stale": stale,
            "ledger_bad": bad,
            "violations": res["violations"],
        }, ensure_ascii=False, indent=2, sort_keys=True))
        return 1 if res["violations"] else 0

    print("XN · 结构体承载浮点的入参门禁（第三类浮点入参，D-94）")
    print(f"  扫描面：include/XN/**.h（{stats['headers']} 个公共头）")
    print(f"  含 double 字段的公共结构体：{stats['float_structs']} 个")
    print(f"  入参方向入口（以该结构体指针入参）：{stats['entries']} 个")
    print(f"  清单条目（入口 × 结构体 × 浮点字段）：{stats['items']} 条")
    print(f"  台账已登记：{res['ledger_size']} 条")
    if unaudited:
        print(f"  ✗ 未审计条目：{len(unaudited)} 条")
        for it in unaudited:
            print(f"    - {it['entry']} | {it['struct']}.{it['field']}"
                  f"  ({it['path']})")
    else:
        print("  ✓ 未审计条目：0 条")
    if stale:
        print(f"  ✗ 台账陈旧条目（清单里已不存在）：{len(stale)} 条")
        for key in stale:
            print(f"    - {key}")
    else:
        print("  ✓ 台账陈旧条目：0 条")
    for msg in bad:
        print(f"  ✗ 台账坏条目：{msg}")
    print(f"  合计违规：{res['violations']} 条 ⇒ "
          f"{'红（未审计即红）' if res['violations'] else '绿'}")
    return 1 if res["violations"] else 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="第三类浮点入参门禁：结构体指针承载的浮点字段必须被审计并登记")
    ap.add_argument("--root", default=str(ROOT), help="源码根（默认仓库根）")
    ap.add_argument("--ledger", default=None,
                    help="审计台账路径（默认 <root>/tools/structfloat-audit.txt）")
    ap.add_argument("--list", action="store_true",
                    help="只打印清单（不判定）——用于抄台账的键")
    ap.add_argument("--json", action="store_true", help="以 JSON 输出结果")
    args = ap.parse_args(argv)

    root = Path(args.root).resolve()
    if not (root / "include" / "XN").is_dir():
        print(f"ERROR: 在 {root} 下找不到 include/XN（源码根不对？）", file=sys.stderr)
        return 2
    ledger_path = (Path(args.ledger) if args.ledger
                   else root / "tools" / "structfloat-audit.txt")

    if args.list:
        items, stats = collect(root)
        for it in items:
            print(f"{it['entry']}|{it['struct']}.{it['field']}|{it['path']}")
        print(f"# 清单 {stats['items']} 条（{stats['entries']} 个入参方向入口）",
              file=sys.stderr)
        return 0

    res = analyze(root, ledger_path)
    return report(res, args.json)


if __name__ == "__main__":
    sys.exit(main())
