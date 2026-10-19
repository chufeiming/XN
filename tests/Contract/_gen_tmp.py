"""Temporary generator: measures struct layouts and drafts the enum registry.

Lives in tests/Contract/ only during this task; deleted before hand-off.
"""
import sys
import os
import re

sys.path.insert(0, "/mnt/e/MiniMax/XN/tests/Contract")
import scan_enums as S  # noqa: E402

ROOT = "/mnt/e/MiniMax/XN"
PATHS = S.read_headers(os.path.join(ROOT, "include", "XN"))

RE_STRUCT = re.compile(r"typedef\s+struct\s+(\w+)\s*\{(.*?)\}\s*(\w+)\s*;", re.S)
RE_FNPTR = re.compile(r"\(\s*\*\s*(\w+)\s*\)")
RE_IDENT = re.compile(r"[A-Za-z_]\w*")


def top_level_decls(body):
    out, start, depth, brace = [], 0, 0, 0
    for i, ch in enumerate(body):
        if ch in "([":
            depth += 1
        elif ch in ")]":
            depth -= 1
        elif ch == "{":
            brace += 1
        elif ch == "}":
            brace -= 1
        elif ch == ";" and depth == 0 and brace == 0:
            out.append(body[start:i])
            start = i + 1
    return out


def fields_of(body):
    """Return the list of field names of a struct body (None if unparsable)."""
    names = []
    for d in top_level_decls(body):
        flat = " ".join(d.split())
        if not flat:
            continue
        if "," in flat:
            return None  # multiple declarators in one declaration: not handled
        m = RE_FNPTR.search(flat)
        if m:
            names.append(m.group(1))
            continue
        flat_nodim = re.sub(r"\[[^\]]*\]", "", flat)
        ids = RE_IDENT.findall(flat_nodim)
        if len(ids) < 2:
            return None
        names.append(ids[-1])
    return names


def main():
    structs = {}
    order = []
    for rel, raw in PATHS:
        src = S.strip_comments(raw)
        for tag, body, alias in RE_STRUCT.findall(src):
            name = alias if alias == tag else tag
            if name in structs:
                continue
            flds = fields_of(body)
            if flds is None:
                print("UNPARSED", name, rel, file=sys.stderr)
                continue
            structs[name] = (rel, flds)
            order.append(name)

    hdrs = sorted(rel for rel, _ in PATHS)
    lines = [
        "/* auto-generated probe: measure struct layout (temporary) */",
        "#include <cstddef>",
        "#include <cstdio>",
    ]
    for h in hdrs:
        lines.append('#include "XN/%s"' % h)
    lines.append("int main() {")
    for name in sorted(structs):
        rel, flds = structs[name]
        lines.append(f'    std::printf("STRUCT {name} %zu %zu\\n", sizeof({name}), alignof({name}));')
        for f in flds:
            lines.append(
                f'    std::printf("MEMBER {name} {f} %zu %zu\\n", '
                f'offsetof({name}, {f}), sizeof({name}::{f}));')
    lines.append("    return 0;")
    lines.append("}")
    with open("/tmp/xn_probe.cpp", "w") as fh:
        fh.write("\n".join(lines) + "\n")

    with open("/tmp/xn_struct_owners.txt", "w") as fh:
        for name in sorted(structs):
            fh.write("%s %s\n" % (name, structs[name][0]))
    print("structs:", len(structs))


main()
