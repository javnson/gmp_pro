"""Export each standalone control Facility separately and compile its own mirror.

Run in a CMake developer shell. The optional C++ Data Link bridge requires a
platform and is covered by the full control test bench.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import tempfile
from contextlib import redirect_stdout
from pathlib import Path

from framework_generate_cmake import generate_cmake
from framework_registry import load_registry, resolve_selected_modules, standalone_controls
from framework_sync_inc_v3 import run_inc_sync
from framework_sync_src_v3 import run_src_sync


def export(manager, registry, layer, key):
    """Use the same sync entry points as the GUI, with one explicit selection."""
    selection = {"selected_modules": [{"root": layer, "module": key}], "sync_mode": "all"}
    modules = resolve_selected_modules(registry, selection)
    if not standalone_controls(modules):
        raise ValueError(f"Unexpected platform dependency in {layer}|{key}")
    manager.mkdir(parents=True)
    (manager / "gmp_framework_config.json").write_text(json.dumps(selection), encoding="utf-8")
    previous = Path.cwd()
    try:
        os.chdir(manager)
        with (manager / "sync.log").open("w", encoding="utf-8") as log, redirect_stdout(log):
            if not run_inc_sync() or not run_src_sync():
                raise RuntimeError(f"Cannot export {layer}|{key}. Check {manager / 'sync.log'}")
    finally:
        os.chdir(previous)

    includes = manager / "gmp_inc"
    actual = {p.relative_to(includes).as_posix() for p in includes.rglob("*") if p.is_file()}
    expected = {
        pattern.removeprefix("${GMP_PRO_LOCATION}/")
        for root, module in modules
        for pattern in registry["modules"][root][module]["inc_patterns"]
    }
    if expected != actual or any((manager / "gmp_src").iterdir()):
        raise ValueError(f"Incomplete mirror or unexpected files for {layer}|{key}: {sorted(actual ^ expected)}")
    content = generate_cmake(manager).read_text(encoding="utf-8")
    for token in ("GMP_PRO_LOCATION", "GMP_PRO_ROOT", "GMP_CTL_PORTABLE", "GMP_COMPONENT_F_USE_PLATFORM"):
        if token in content:
            raise ValueError(f"{layer}|{key} unexpectedly requires {token}")


def stage(directory, registry):
    """Give every Facility its own include paths and every header its own translation unit."""
    rules = [
        "cmake_minimum_required(VERSION 3.18)",
        "project(ControlExports LANGUAGES C CXX)",
        "if(MSVC)",
        "    add_compile_options(/utf-8)",
        "    set(CMAKE_C_STANDARD 11)",
        "else()",
        "    set(CMAKE_C_STANDARD 99)",
        "endif()",
    ]
    manifest = {}
    for layer, prefix, extension in (("ctl", "component_f|", "c"), ("cctl", "ctl_component|", "cpp")):
        for key, entry in registry["modules"][layer].items():
            if not key.startswith(prefix) or not entry["inc_patterns"] or entry.get("requires_platform"):
                continue
            name = f"m{len(manifest):03d}"
            folder = directory / name
            export(folder / "gmp_src_mgr", registry, layer, key)
            sources = []
            for i, pattern in enumerate(entry["inc_patterns"]):
                header = pattern.removeprefix("${GMP_PRO_LOCATION}/")
                path = folder / f"header{i}.{extension}"
                path.write_text(f"#include <{header}>\nint {name}_{i}(void) {{ return 0; }}\n", encoding="utf-8")
                sources.append(path.relative_to(directory).as_posix())
            rules.extend([
                f"add_library({name} OBJECT {' '.join(sources)})",
                f"set(GMP_CMAKE_TARGET {name})",
                f"include({name}/gmp_src_mgr/gmp_config.cmake)",
            ])
            manifest[name] = {"module": layer + "|" + key, "headers": len(sources)}
    if not manifest:
        raise ValueError("No standalone Facilities were registered")
    (directory / "CMakeLists.txt").write_text("\n".join(rules) + "\n", encoding="utf-8")
    (directory / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work", required=True, type=Path, help="parent of a fresh test directory")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    repo = Path(os.environ["GMP_PRO_LOCATION"]).resolve()
    registry = load_registry(repo / "tools/facilities_generator/src_mgr/gmp_framework_dic.json", repo)
    args.work.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix="exports-", dir=args.work.resolve()))
    print(f"Control export checks in {directory}", flush=True)
    manifest = stage(directory, registry)
    env = os.environ.copy()
    for key in ("GMP_PRO_LOCATION", "CPATH", "C_INCLUDE_PATH", "CPLUS_INCLUDE_PATH"):
        env.pop(key, None)
    build = directory / "build"
    with (directory / "build.log").open("w", encoding="utf-8") as log:
        for command in (["cmake", "-S", directory, "-B", build, "-DCMAKE_BUILD_TYPE=Release"],
                        ["cmake", "--build", build, "--config", "Release", "--parallel", str(args.jobs)]):
            result = subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT)
            if result.returncode:
                raise SystemExit(f"Control export check failed. See {directory / 'build.log'}")
    count = sum(row["headers"] for row in manifest.values())
    print(f"Compiled {count} headers in {len(manifest)} independent mirrors.")


if __name__ == "__main__":
    main()
