# Control variant maintenance

[中文](README_CN.md) · [Registry](../src_mgr/README.md) · [Numerical bench](../../../cctl/tb/ctl_component_test/README.md)

Maintain API names, control formulas, units, timing and Doxygen contracts in `ctl/component`. Use `ctl/component_f` for single-precision C and `cctl/ctl_component` for C++17 float/double templates. The resource manager links each derived entry to its source through `variant_of`. Search for a function, original path or alias such as `dual_loop` before adding a new implementation.

The inventory covers 44 intrinsic, 35 digital power, 51 motor control, 14 interface, 5 DSA and 33 hardware preset headers. Four aggregate C indexes, four reserved headers and test harnesses do not define standalone controllers. Platform Data Link Scope, offline identification hooks and board expressions retain external requirements. Use explicit ACIM observer parameters. Automatic consultant tuning has no implementation.

`generate.py` owns the 149 control pairs in the first five families. The 33 legacy presets in each control tree remain available for compatibility tests. Their banners record historical provenance. Maintain new hardware in [SDPE](../../SDPE_v2/README.md) and generate both languages under `ctl/hardware_preset`.

## Workflow

Run from the repository root in a compiler developer shell. Use Python 3.10 or newer. Reproduction was checked with Python 3.13, Clang 17.0.3, clang-format 20.1.8 and Doxygen 1.12.0. Consumers can compile the checked-in headers directly.

```powershell
$work = Join-Path $env:LOCALAPPDATA 'gmp-build/control-variants'
$gen = 'tools/facilities_generator/control_variants'
$mgr = 'tools/facilities_generator/src_mgr'
python -m pip install -r "$gen/requirements.txt"
python -B "$gen/generate.py" --work "$work/generated"
python -B "$mgr/framework_component_variants.py" --write
python -B "$gen/generate.py" --work "$work/generated" --check
python -B "$mgr/framework_component_variants.py" --check
python -B "$mgr/facility_dependency_audit.py"
python -B -m unittest discover -s "$mgr"
python -B "$gen/check_docs.py" --work "$work/api"
python -B "$gen/verify.py" --work "$work/objects"
cmake -S cctl/tb/ctl_component_test -B "$work/bench"
cmake --build "$work/bench" --config Release --parallel
ctest --test-dir "$work/bench" -C Release --output-on-failure
```

`generate.py` selects the portable floating-point implementation, pairs C prototypes and definitions, reads comments and emits typed templates and float profile headers. Review `coverage.json` for unresolved declarations and actual sources. Specify tools with `--compiler` and `--formatter`. Check mode leaves repository files untouched. Obsolete files are reported for review.

`check_docs.py` builds HTML/XML using the CTL profile, audits original parameter directions and public fields, and links float wrappers to C reference pages. `verify.py` builds separate translation units, both template specializations and a combined include test. Use `--cc`, `--cxx` and optionally `--family intrinsic`. The numerical bench checks representative behaviors. Run its Debug configuration and affected application regressions before integration. Hardware validation remains independent.
