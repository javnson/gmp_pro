"""Refresh derived float C and C++17 Facility entries from the generated headers."""

from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path

from facility_dependency_audit import direct_includes, find_cycles
from framework_data_model_v4 import FrameworkDataModel

LOCATION = "${GMP_PRO_LOCATION}/"
C_ROOT = "ctl/component/"
FLOAT_ROOT = "ctl/component_f/"
CPP_ROOT = "cctl/ctl_component/"
FLOAT_SUPPORT = {"config.h", "detail/control_math.h"}
CPP_SUPPORT = {"detail/control_math.hpp", "numeric/fixed.hpp", "numeric/complex.hpp", "numeric/vector.hpp"}
# Only system headers may use <> in the relocatable C tree.
C_HEADERS = set("""
    assert.h complex.h ctype.h errno.h fenv.h float.h inttypes.h iso646.h limits.h locale.h
    math.h setjmp.h signal.h stdalign.h stdarg.h stdatomic.h stdbool.h stddef.h stdint.h
    stdio.h stdlib.h stdnoreturn.h string.h tgmath.h threads.h time.h uchar.h wchar.h wctype.h
""".split())


def _owners(repo, registry):
    """Keep historical logical keys, including Facilities owning multiple headers."""
    owners = {}
    for key, data in registry["modules"]["ctl"].items():
        if not key.startswith("component|"):
            continue
        for pattern in data.get("inc_patterns", []):
            if not pattern.startswith(LOCATION + C_ROOT):
                continue
            for header in repo.glob(pattern[len(LOCATION):]):
                if header.is_file() and header.suffix.lower() == ".h":
                    path = header.relative_to(repo / C_ROOT).with_suffix("").as_posix()
                    # An internal translation unit can implement several APIs.
                    # Its shared headers belong to the individual public entries.
                    previous = owners.get(path)
                    if previous and previous != key:
                        if key.endswith("|_internal") and "ctl|" + key in registry["modules"]["ctl"][previous]["depends_on"]:
                            continue
                        if not previous.endswith("|_internal") or "ctl|" + previous not in data["depends_on"]:
                            raise ValueError(f"Ambiguous C header owner for {header}")
                    owners[path] = key
    return owners


def _entries(repo, registry, owners, prefix, old):
    is_float = prefix == FLOAT_ROOT
    directory = repo / prefix
    layer = prefix.strip("/").replace("/", "|")
    groups = defaultdict(list)
    header_keys = {}
    base_key = "component|_internal"
    support = FLOAT_SUPPORT if is_float else CPP_SUPPORT
    for header in sorted(directory.rglob("*")):
        if not header.is_file() or header.suffix.lower() != (".h" if is_float else ".hpp"):
            continue
        relative = header.relative_to(directory)
        if relative.as_posix() in support or relative.parts[0] in ("detail", "numeric"):
            key = base_key
        else:
            key = owners.get(relative.with_suffix("").as_posix())
            if not key:
                raise ValueError(f"Register the original C header before exporting {header}")
        groups[key].append(header)
        header_keys[header.relative_to(repo).as_posix()] = key
        # Match FrameworkDataModel.ensure_internals without depending on GUI side effects.
        parts = key.split("|")
        for i in range(1, len(parts)):
            groups.setdefault("|".join(parts[:i] + ["_internal"]), [])
    if not groups[base_key] or len(header_keys) == len(groups[base_key]):
        raise ValueError(f"Missing generated control headers under {directory}")
    missing = support - {p.relative_to(directory).as_posix() for p in groups[base_key]}
    if missing:
        raise ValueError(f"Missing support headers under {directory}: {sorted(missing)}")

    def module(key):
        return layer + key[len("component"):]

    model = FrameworkDataModel(repo, "")
    for key, headers in sorted(groups.items()):
        source = registry["modules"]["ctl"][key]
        name = module(key)
        dependencies = set()
        if is_float and headers and key != base_key:
            dependencies.add(module(base_key))
        for header in headers:
            for quoted, path in direct_includes(repo, header.relative_to(repo).as_posix(), local_only=is_float):
                if is_float and not quoted:
                    if path not in C_HEADERS:
                        raise ValueError(f"{header} requires a non-standard C header: {path}")
                    continue
                if path.startswith(prefix):
                    if path not in header_keys:
                        raise ValueError(f"{header} includes missing header {path}")
                    if header_keys[path] != key:
                        dependencies.add(module(header_keys[path]))
                elif not is_float and source.get("requires_platform") and (
                    path.startswith("core/") or path == "gmp_type.h"
                ):
                    # A typed Data Link bridge shares the platform service ABI.
                    # scope_protocol.h can use parameter_gt when GMP CTL is enabled.
                    dependencies.update(dep for dep in source["depends_on"]
                                        if dep.startswith(("core|", "ctl|math_block|")))
                elif quoted or path.startswith(("ctl/", "core/", "cctl/")):
                    raise ValueError(f"{header} refers outside {prefix}: {path}")

        label = "Float C" if is_float else "C++17"
        title = source.get("description") or key.rsplit("|", 1)[-1]
        if key == base_key:
            title = "Standalone float math" if is_float else "Typed math, fixed point, complex and vector arithmetic"
        elif is_float and source.get("requires_platform"):
            title = "Standalone trigger and scope capture with application callbacks"
        dirs = [LOCATION] if headers else []
        if is_float and key == base_key:
            dirs.insert(0, LOCATION + FLOAT_ROOT.rstrip("/"))
        data = {
            "type": "module",
            "variant_of": "ctl|" + key,
            "description": f"{label} | {title}",
            "src_patterns": [],
            "inc_patterns": [LOCATION + h.relative_to(repo).as_posix() for h in headers],
            "inc_dirs": dirs,
            "help_docs": list(dict.fromkeys([
                LOCATION + prefix + "README.md",
                LOCATION + prefix + "README_CN.md",
                LOCATION + "cctl/tb/ctl_component_test/README.md",
                LOCATION + "cctl/tb/ctl_component_test/README_CN.md",
                *source.get("help_docs", []),
            ])),
            "depends_on": sorted(dependencies),
        }
        if not is_float and source.get("requires_platform"):
            data["requires_platform"] = True
        previous = old.get(name, {})
        if previous.get("variant_of") == data["variant_of"] and "tasks" in previous:
            data["tasks"] = previous["tasks"]
        model.inject_default_tasks(key, data)
        yield name, data


def refresh(repo, registry):
    """Update just the managed namespaces. Never copy verification from canonical C."""
    owners = _owners(repo, registry)
    generated = {}
    for prefix in (FLOAT_ROOT, CPP_ROOT):
        root, group, _ = prefix.split("/")
        modules = registry["modules"][root]
        old = {root + "|" + key: value for key, value in modules.items() if key.startswith(group + "|")}
        for name, data in old.items():
            if not data.get("variant_of") and not name.endswith("|_internal"):
                raise ValueError(f"Unexpected user-managed entry in a generated namespace: {name}")
        generated.update(_entries(repo, registry, owners, prefix, old))
        for name in old:
            del modules[name.split("|", 1)[1]]
    if cycles := find_cycles(generated):
        raise ValueError(f"Generated Facility dependency cycle: {sorted(cycles)}")
    for name, data in generated.items():
        root, key = name.split("|", 1)
        registry["modules"][root][key] = data
    return generated


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--write", action="store_true", help="replace derived entries only")
    mode.add_argument("--check", action="store_true", help="fail if the registry needs refreshing")
    args = parser.parse_args()
    path = Path(__file__).resolve().with_name("gmp_framework_dic.json")
    text = path.read_text(encoding="utf-8-sig")
    registry = json.loads(text)
    generated = refresh(path.parents[3], registry)
    for root in ("ctl", "cctl"):
        entries = [v for k, v in generated.items() if k.startswith(root + "|") and v["inc_patterns"]]
        print(f"{root}: {len(entries)} non-empty entries, {sum(len(v['inc_patterns']) for v in entries)} headers")
    if registry != json.loads(text):
        if args.check:
            print("Registry is stale. Run framework_component_variants.py --write")
            return 1
        path.write_text(json.dumps(registry, ensure_ascii=False, indent=4), encoding="utf-8", newline="\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
