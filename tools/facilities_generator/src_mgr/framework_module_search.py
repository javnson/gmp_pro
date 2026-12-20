"""Search the GMP Facility registry by identifier, alias, path, filename or API."""

from __future__ import annotations

import argparse
import json
import re
import sys
import unicodedata
from pathlib import Path

from framework_registry import SDPE_C, SDPE_CPP, load_registry

LOCATION = "${GMP_PRO_LOCATION}/"
API = re.compile(r"\b(?:ctl_|gmp_)[a-zA-Z0-9_]+\b")
MACRO = re.compile(r"^[ \t]*#\s*define\s+([A-Za-z_]\w*)", re.MULTILINE)
LAYERS = {
    "ctl|component|": "c", "ctl|component_f|": "float", "cctl|ctl_component|": "cpp",
    f"ctl|{SDPE_C}|": "c", f"ctl|{SDPE_CPP}|": "cpp",
}


def _layer(name):
    return next((label for prefix, label in LAYERS.items() if name.startswith(prefix)), "")


def _normalize(text):
    return re.sub(r"[\W_]+", "", unicodedata.normalize("NFKC", text).casefold())


def _header_terms(root, patterns):
    """Index local CTL headers only. Never traverse external macro paths."""
    for pattern in patterns:
        if not pattern.startswith((LOCATION + "ctl/component/", LOCATION + "ctl/component_f/",
                                   LOCATION + "ctl/hardware_preset/")):
            continue
        for path in root.glob(pattern[len(LOCATION):]):
            if path.suffix.lower() != ".h" or not path.is_file():
                continue
            try:
                content = path.read_text(encoding="utf-8-sig", errors="replace")
            except OSError:
                continue
            if brief := re.search(r"@brief\s+([^\n]+)", content):
                yield brief.group(1)
            yield from sorted(set(API.findall(content)) | set(MACRO.findall(content)))


class ModuleIndex:
    def __init__(self, registry, root):
        self.modules = {
            f"{group}|{key}": value
            for group, modules in registry["modules"].items()
            for key, value in modules.items() if value.get("type") == "module"
        }
        self.groups = {}
        self.terms = {}
        symbols = {}
        for name, data in self.modules.items():
            canonical = data.get("variant_of", name)
            self.groups.setdefault(canonical, []).append(name)
            original = self.modules.get(canonical, data)
            if canonical not in symbols:
                patterns = original.get("inc_patterns", [])
                symbols[canonical] = tuple(_header_terms(Path(root), patterns[:1] if original.get("sdpe_generated") else patterns))
            paths = [p.removeprefix(LOCATION) for field in ("inc_patterns", "src_patterns")
                     for p in data.get(field, [])]
            if data.get("sdpe_generated"):
                paths = paths[:1]
            exact = [name, name.rsplit("|", 1)[-1], *original.get("aliases", [])]
            if data.get("sdpe_generated") and _layer(name) == "cpp":
                typename = "gmp::hardware_preset::" + data["sdpe_type"]
                exact.append(typename)
                for member in data["sdpe_members"]:
                    exact.extend([member, f"{typename}::{member}"])
            if name.startswith("cctl|ctl_component|"):
                # C++ class names follow the file stem. Numeric value classes
                # share the support package and have no C function to index.
                exact.extend("cctl::ctl_component::" + Path(p).stem.replace("-", "_") for p in paths)
            exact.extend(Path(p).name for p in paths)
            for path in paths:
                if path.startswith("ctl/component/") and "*" in path:
                    exact.extend(header.name for header in Path(root).glob(path)
                                 if header.is_file() and header.suffix.lower() == ".h")
            # A grouped Facility entry may own several different header files.
            fields = [*exact, *paths, data.get("description", ""), *symbols[canonical]]
            if name.startswith("ctl|component_f|"):
                fields.extend(_header_terms(Path(root), data["inc_patterns"]))
            self.terms[name] = (set(map(_normalize, exact)), " ".join(map(_normalize, fields)))

    def variants(self, name):
        canonical = self.modules[name].get("variant_of", name)
        return sorted(self.groups[canonical], key=lambda item: (item != canonical, item.startswith("cctl|"), item))

    def search(self, query, variant=None):
        query_key = _normalize(query)
        tokens = [t for t in map(_normalize, query.split()) if t]
        if not tokens:
            return []
        matches = []
        for name, (exact, words) in self.terms.items():
            if variant and variant != _layer(name):
                continue
            if query_key in exact:
                rank = 0
            elif any(query_key in word for word in exact):
                rank = 1
            elif query_key in words:
                rank = 2
            elif all(t in words for t in tokens):
                rank = 3
            else:
                continue
            # Prefer the public interface over the translation unit that
            # also owns its declarations (ADC, DAC and PWM share a C file).
            matches.append((rank, name.endswith("|_internal"), self.modules[name].get("variant_of", name),
                            self.variants(name).index(name), name))
        # A multiword match such as 'dq PI' should not also report every
        # header mentioning unrelated 'dq' and 'pi' substrings.
        if any(rank < 3 for rank, *_ in matches):
            matches = [row for row in matches if row[0] < 3]
        return [row[-1] for row in sorted(matches)]


def attach_search(app, parent):
    """Use the existing selection handler without toggling project checkboxes."""
    import tkinter as tk
    from tkinter import ttk

    bar = ttk.Frame(parent)
    bar.pack(fill=tk.X, pady=(0, 5))
    entry = ttk.Entry(bar, width=15)
    entry.pack(side=tk.LEFT, fill=tk.X, expand=True)
    count = ttk.Label(bar, text="Ctrl+F", width=8, anchor=tk.CENTER)
    count.pack(side=tk.LEFT)
    app.module_index = None

    def navigate(step=1, related=False):
        if app.module_index is None:
            app.module_index = ModuleIndex(app.registry, app.gmp_location)
        selected = app.tree.selection()
        name = selected[0].removeprefix("MOD|") if selected else ""
        if related:
            results = app.module_index.variants(name) if name in app.module_index.modules else []
        else:
            results = app.module_index.search(entry.get())
        if not results:
            count.config(text="0/0")
            return "break"
        pos = ((results.index(name) + step) if name in results else (0 if step > 0 else -1)) % len(results)
        node = "MOD|" + results[pos]
        app.tree.selection_set(node)
        app.tree.focus(node)
        app.tree.see(node)
        count.config(text=f"{pos + 1}/{len(results)}")
        return "break"

    app.root.bind("<Control-f>", lambda event: entry.focus_set())
    entry.bind("<Return>", lambda event: navigate())
    entry.bind("<Shift-Return>", lambda event: navigate(-1))
    ttk.Button(bar, text="Find", width=5, command=navigate).pack(side=tk.LEFT)
    ttk.Button(bar, text="Variants", width=8, command=lambda: navigate(related=True)).pack(side=tk.LEFT)
    return entry


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("query", nargs="+", help="e.g. 双环, dq PI, sine_analyzer.h")
    parser.add_argument("--variant", choices=sorted(set(LAYERS.values())))
    parser.add_argument("--json", action="store_true", help="emit machine-readable matches")
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    registry = load_registry(here / "gmp_framework_dic.json")
    index = ModuleIndex(registry, here.parents[2])
    matches = index.search(" ".join(args.query), args.variant)
    if args.json:
        print(json.dumps([{"id": name, "variants": index.variants(name), **index.modules[name]}
                          for name in matches], ensure_ascii=False, indent=2))
    else:
        for name in matches:
            data = index.modules[name]
            print(f"{name}  {data.get('description', '')}")
            for path in data.get("inc_patterns", []):
                print("    " + path.removeprefix(LOCATION))
    return 0 if matches else 1


if __name__ == "__main__":
    sys.exit(main())
