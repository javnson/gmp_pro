# Control variant maintenance

[中文](README_CN.md) · [Registry](../src_mgr/README.md) · [Numerical bench](../../../cctl/tb/ctl_component_test/README.md)

Maintain the reference formulas, units, timing and Doxygen contracts in `ctl/component`. Use [standalone C99](../../../ctl/component_f/README.md) on single-precision targets and [C++17](../../../cctl/ctl_component/README.md) for typed controller objects. The resource manager links each derived entry to its source through `variant_of`. Search for a function, original path or alias such as `dual_loop` before adding a new implementation.

The inventory covers 44 intrinsic, 35 digital power, 51 motor control, 14 interface, 5 DSA and 33 hardware preset headers. Four aggregate C indexes, four reserved headers and test harnesses do not define standalone controllers. The C++ DataLink Scope requires the GMP platform. Applications provide offline identification hooks and unavailable board expressions. Use explicit ACIM observer parameters. Automatic consultant tuning has no implementation.

`generate.py` tracks the 149 control pairs in the first five families. Each library has 147 generated algorithm headers and a generated math header.

- `standalone.py` emits C99 float code with relative includes. Maintain `config.h`, the caller-buffer FIR and callback-driven trigger capture in `ctl/component_f`.
- `cpp_api.py` turns syntax trees into state methods and arithmetic expressions. Nullable services and callbacks have separate entry points. Maintain `numeric/`, dq PI and fixed-length FIR in `cctl/ctl_component`.

The 33 legacy presets in each control tree remain available for compatibility tests. Their banners record historical provenance. Maintain new hardware in [SDPE](../../SDPE_v2/README.md) and generate both languages under `ctl/hardware_preset`.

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
python -B -m unittest discover -s "$gen"
python -B -m unittest discover -s "$mgr"
python -B "$gen/check_docs.py" --work "$work/api"
python -B "$gen/verify.py" --work "$work/objects"
python -B "$mgr/verify_control_exports.py" --work "$work/exports"
cmake -S cctl/tb/ctl_component_test -B "$work/bench"
cmake --build "$work/bench" --config Release --parallel
ctest --test-dir "$work/bench" -C Release --output-on-failure
```

`generate.py` pairs declarations and definitions in portable floating-point CTL and reads their contracts. Inspect `coverage.json` for sources, unresolved declarations, the `cpp_methods` mapping and the `native_cpp` marker. Specify tools with `--compiler` and `--formatter`. Check mode leaves the repository untouched and reports obsolete files for review.

`check_docs.py` builds independent Doxygen HTML and XML for all three libraries and audits the public C contracts. `test_cpp_api.py` checks receiver and parameter bindings, including their Doxygen names. `verify.py` compiles individual headers in a renamed standalone C copy, original C sources, both floating-point C++ specializations and combined includes. The non-MSVC combined C check uses strict C99. C++ builds reject member shadowing. Before instantiating whole classes, the harness declares application specializations for 13 external hooks in float and double. This checks the ACIM tuning and offline PMSM identification signatures. Applications provide their definitions. Inspect `results.csv`. Use `--cc`, `--cxx` and optionally `--family intrinsic`. `verify_control_exports.py` compiles independent source-manager exports with the GMP environment removed. Run the numerical tests in Debug as well as Release and check downstream applications before integration. Hardware validation is separate.
