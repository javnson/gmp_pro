"""Build and validate control API documentation against the CTL Doxygen profile."""

from __future__ import annotations
import argparse
from collections import Counter
import json
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

from api_docs import declarations, read, TAG, DOC

ROOT = Path(__file__).resolve().parents[3]
TREES = ("ctl/component", "ctl/component_f", "cctl/ctl_component")
PROFILE = """@INCLUDE = ctl/doxyfile.config
RECURSIVE = YES
EXCLUDE_PATTERNS = */tests/*
FILE_PATTERNS = *.h *.H *.hpp *.c
QUIET = YES
EXTRACT_STATIC = YES
EXTRACT_ALL = NO
WARN_IF_UNDOCUMENTED = YES
WARN_NO_PARAMDOC = YES
WARN_IF_INCOMPLETE_DOC = YES
WARN_IF_UNDOC_ENUM_VAL = YES
WARN_IF_DOC_ERROR = YES
GENERATE_HTML = YES
USE_MATHJAX = YES
GENERATE_TREEVIEW = NO
HTML_DYNAMIC_MENUS = NO
HTML_EXTRA_STYLESHEET =
HTML_HEADER =
HTML_FOOTER =
GENERATE_XML = YES
XML_PROGRAMLISTING = NO
HAVE_DOT = NO
GENERATE_LATEX = NO
MACRO_EXPANSION = YES
EXPAND_ONLY_PREDEF = YES
PREDEFINED = "GMP_STATIC_INLINE=static inline" "GMP_INLINE=inline"
"""


def check_sources(tree):
    errors = []
    counts = Counter()
    for p in sorted((ROOT / tree).rglob("*")):
        if not p.is_file() or p.suffix.lower() not in (".h", ".hpp", ".c") or "tests" in p.parts:
            continue
        name = p.relative_to(ROOT).as_posix()
        text = read(p)
        counts["files"] += 1
        if not any("@file" in m[0] and "@brief" in m[0] for m in DOC.finditer(text)):
            errors.append(f"{name}: missing file description")
        if tree != "ctl/component" or p.suffix.lower() != ".h":
            continue
        for a in declarations(text):
            counts[a.kind] += 1
            m = f"{name}:{a.row+1}: {a.name}"
            if a.kind in ("function", "type") and "@brief" not in a.doc:
                errors.append(m + " needs @brief")
            if a.kind in ("field", "enumvalue") and not (a.doc or a.tail):
                errors.append(m + " needs a field description")
            if a.kind == "function":
                documented = {q[1]: q[0] for q in TAG.findall(a.doc)}
                for n, _ in a.args:
                    if documented.get(n, "").replace(" ", "") not in ("in", "out", "in,out"):
                        errors.append(m + " needs @param direction for " + n)
                if a.typename != "void" and not re.search(r"@(?:return|retval)", a.doc):
                    errors.append(m + " needs a return contract")
    return counts, errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work", type=Path, required=True)
    parser.add_argument("--doxygen", default="doxygen")
    args = parser.parse_args()
    work = args.work.resolve()
    report = {}
    passed = True
    for tree in TREES:
        counts, issues = check_sources(tree)
        folder = work / Path(tree).name
        folder.mkdir(parents=True, exist_ok=True)
        log = folder / "warnings.log"
        config = folder / "Doxyfile"
        text = (
            PROFILE
            + f'PROJECT_NAME = "GMP {tree}"\nINPUT = {tree}\nOUTPUT_DIRECTORY = "{folder.as_posix()}"\nWARN_LOGFILE = "{log.as_posix()}"\n'
        )
        if tree == "ctl/component":
            text += f'GENERATE_TAGFILE = "{(folder/"ctl.tag").as_posix()}"\n'
        elif tree == "ctl/component_f":
            text += f'TAGFILES = "{(work/"component"/"ctl.tag").as_posix()}=../../component/html"\n'
        config.write_text(text, encoding="utf-8")
        subprocess.run([args.doxygen, str(config)], cwd=ROOT, check=True)
        index = ET.parse(folder / "xml/index.xml")
        counts["xml_files"] = len(index.findall(".//compound[@kind='file']"))
        counts["xml_functions"] = len({i.get("refid") for i in index.findall(".//member[@kind='function']")})
        if counts["files"] != counts["xml_files"]:
            issues.append("Doxygen skipped input files")
        warnings = log.read_text(encoding="utf-8", errors="replace").strip()
        report[tree] = dict(counts=counts, issues=issues, warnings=warnings.splitlines())
        if issues or warnings:
            passed = False
        print(
            tree, dict(counts), len(issues), "contract issues,", len(warnings.splitlines()), "warning lines"
        )
        for issue in issues[:8]:
            print(issue)
    (work / "audit.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    return int(not passed)


if __name__ == "__main__":
    raise SystemExit(main())
