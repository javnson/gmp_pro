"""Compile every published control header in isolation and instantiate both scalar types.

Use a developer shell with cl / clang / gcc in PATH. Artifacts go to --work.
The numerical regression suite is in cctl/tb/ctl_component_test.
"""

from __future__ import annotations

import argparse
import csv
import os
import shutil
from tempfile import TemporaryDirectory
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
C = ROOT / "ctl/component"
F = ROOT / "ctl/component_f"
T = ROOT / "cctl/ctl_component"
PLATFORM = "dsa_dl_scope"
PROFILE = """#pragma once
#define SPECIFY_DISABLE_CSP
#define SPECIFY_ENABLE_GMP_CTL
#define SPECIFY_PC_ENVIRONMENT
#define SPECIFY_DISABLE_GMP_LOGO
#define SPECIFY_PARAMETER_GT_TYPE USING_FLOAT_FPU
#define SPECIFY_REAL_GT_TYPE USING_DOUBLE_FPU
#define SPECIFY_CTRL_GT_TYPE USING_FLOAT_FPU
"""


def files(root, suffix):
    return sorted(
        p
        for p in root.rglob("*")
        if p.is_file() and p.suffix.lower() == suffix and "tests" not in p.relative_to(root).parts
    )


# Application-owned hooks have no definition in the controller library.
# Pin their public signatures independently of the generated source. A consumer
# must declare specializations before explicitly instantiating the entire class.
EXTERNAL_HOOKS = {
    "acim_smo": [
        ("void", "ctl_init_im_smo_consultant",
         "ctl_im_smo_t*, const ctl_consultant_im_t*, const ctl_consultant_pu_im_t*, "
         "parameter_gt, parameter_gt, parameter_gt, parameter_gt"),
    ],
    "pmsm_offline_id_sm": [
        ("void", "ctl_disable_pmsm_offline_id", "ctl_pmsm_offline_id_t*"),
        ("void", "ctl_id_apply_dc_current", "ctl_pmsm_offline_id_t*, ctrl_gt, ctrl_gt"),
        ("void", "ctl_id_apply_voltage_pulse", "ctl_pmsm_offline_id_t*, ctrl_gt, ctrl_gt"),
        ("void", "ctl_id_commit_encoder_calibration", "ctl_pmsm_offline_id_t*, uint16_t, ctrl_gt"),
        ("void", "ctl_id_disable_output", "ctl_pmsm_offline_id_t*"),
        ("ctrl_gt", "ctl_id_get_idq", "ctl_pmsm_offline_id_t*, fast_gt"),
        ("ctrl_gt", "ctl_id_get_speed", "ctl_pmsm_offline_id_t*"),
        ("ctrl_gt", "ctl_id_get_udc", "ctl_pmsm_offline_id_t*"),
        ("ctrl_gt", "ctl_id_get_vdq", "ctl_pmsm_offline_id_t*, fast_gt"),
        ("void", "ctl_id_route_foc_angle", "ctl_pmsm_offline_id_t*, pmsm_oid_angle_src_e"),
        ("void", "ctl_id_set_foc_state", "ctl_pmsm_offline_id_t*, pmsm_id_foc_state_e"),
        ("void", "ctl_id_set_pwm_output", "ctl_pmsm_offline_id_t*, fast_gt"),
    ],
}


def instantiate(tag, cls, args):
    """Verify public application bindings without supplying stand-in implementations."""
    owner = f"cctl::ctl_component::{cls}<{args}>"
    declarations = []
    for result, name, signature in EXTERNAL_HOOKS.get(cls, ()):
        output = "void" if result == "void" else f"{owner}::{result}"
        declarations.append(f"template<> {output} {owner}::{name}({signature});\n")
    return "".join(declarations) + f"template {tag} {owner};\n"


def cases():
    joined_c = []
    for p in files(F, ".h"):
        source = f"#include <{p.relative_to(F).as_posix()}>\n"
        if "hardware_preset" not in p.parts and p.parent != F:
            joined_c.append(source)
            source += (
                '_Static_assert(_Generic((ctrl_gt)0, float: 1, default: 0),"expected float");\n'
                '_Static_assert(_Generic((parameter_gt)0, float: 1, default: 0),"expected float");\n'
            )
        yield "standalone", p, source
    yield "standalone-combined", F / "all.h", "".join(joined_c)
    for p in files(C, ".c"):
        yield "original-source", p, ""
    for p in files(C, ".h"):
        if p.parent == C:
            yield "aggregation", p, f"#include <{p.relative_to(ROOT).as_posix()}>\n"
    joined = []
    for p in files(T, ".hpp"):
        cls = p.stem.replace("-", "_")
        tag = "class" if cls in {"complex", "fixed", "dq_pi", "fir_filter"} else "struct"
        params = {
            "fixed": ["16", "8, std::int16_t"],
            "vector": ["float, 2", "double, 3"],
            "fir_filter": ["float, 5", "double, 5"],
        }.get(cls, ["float", "double"])
        code = f"#include <{p.relative_to(ROOT).as_posix()}>\n" + "".join(
            instantiate(tag, cls, args) for args in params
        )
        yield "template", p, code
        if p.stem != PLATFORM:
            joined.append(code)
    yield "combined", T / "all.hpp", "".join(joined)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="cl" if os.name == "nt" else "cc")
    parser.add_argument("--cxx", default="cl" if os.name == "nt" else "c++")
    parser.add_argument("--work", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=8)
    parser.add_argument("--family", help="Only check this top-level control family")
    args = parser.parse_args()
    work = args.work.resolve()
    work.mkdir(parents=True, exist_ok=True)
    (work / "xplt.config.h").write_text(PROFILE, encoding="ascii")

    def check(case):
        mode, p, code = case
        name = p.relative_to(ROOT).as_posix()
        cpp = mode in {"template", "combined"}
        platform = p.stem == PLATFORM
        compiler = args.cxx if cpp else args.cc
        msvc = Path(compiler).stem.lower() in {"cl", "clang-cl"}
        src = p
        stem = mode + "_" + name.replace("/", "_").replace(".", "_")
        if code:
            src = work / (stem + (".cpp" if cpp else ".c"))
            src.write_text(code, encoding="utf-8")
        includes = [work, ROOT]
        defines = []
        if mode.startswith("standalone"):
            includes = [standalone]
        elif not cpp and not platform:
            includes.insert(0, ROOT / "cctl/tb/ctl_component_test/config")
            defines += ["GMP_CTL_PORTABLE"]
        if msvc:
            flags = ["/nologo", "/utf-8", "/bigobj", "/c", "/Fo" + stem + ".obj"]
            flags += ["/std:c++17", "/permissive-", "/EHsc", "/we4458", "/we4661"] if cpp else ["/std:c11", "/TC"]
        else:
            flags = ["-Werror=varargs", "-c", "-o", stem + ".o"]
            if cpp:
                flags.extend(["-std=c++17", "-Werror=shadow"])
            elif mode == "standalone-combined":
                flags.extend(["-std=c99", "-pedantic-errors"])
            else:
                flags.append("-std=c11")
        command = [
            compiler,
            *flags,
            *["-I" + str(i) for i in includes],
            *["-D" + d for d in defines],
            str(src),
        ]
        env = os.environ.copy()
        if mode.startswith("standalone"):
            for key in ("GMP_PRO_LOCATION", "CPATH", "C_INCLUDE_PATH", "CPLUS_INCLUDE_PATH"):
                env.pop(key, None)
        run = subprocess.run(command, cwd=work, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (work / (stem + ".log")).write_bytes(run.stdout)
        passed = run.returncode == 0
        return name, mode, "PASS" if passed else "FAIL", stem + ".log"

    todo = [c for c in cases() if not args.family or args.family in c[1].relative_to(ROOT).parts]
    if not todo:
        parser.error("No matching control components")
    with TemporaryDirectory(dir=work) as tmp:
        standalone = Path(tmp) / "renamed_library"
        shutil.copytree(F, standalone)
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            rows = list(pool.map(check, todo))
    with (work / "results.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["source", "check", "result", "log"])
        w.writerows(rows)
    failures = [r for r in rows if r[2] != "PASS"]
    for row in failures:
        print(*row)
    print(f"{len(rows)-len(failures)}/{len(rows)} passed")
    return int(bool(failures))


if __name__ == "__main__":
    raise SystemExit(main())
