# GMP source manager

[简体中文](README_CN.md)

Press **Ctrl+F** in either application. **Enter** and **Shift+Enter** visit matching modules. **Variants** cycles through related implementations. Search leaves project checkboxes unchanged. Double-click a result in the project configurator to select it.

From this directory, use the same search in a shell.

```powershell
python framework_module_search.py "dq PI"
python framework_module_search.py 双环 --variant float
python framework_module_search.py ctl_init_sine_analyzer --json
python framework_module_search.py cctl/ctl_component/intrinsic/complex/dq_pi.hpp
python framework_module_search.py cctl::ctl_component::fixed --variant cpp
```

Names, aliases, paths, descriptions and CTL header symbols are indexed. A search for `dual_loop` finds the reusable two-axis PI building block. A cascaded voltage/current controller still needs its own signal routing and loop instances. The trigger and sine analyzer share the `dsa|dsa_trigger` Facility and a C implementation file.

| Selection in `gmp_framework_config.json` | Header | Build |
| --- | --- | --- |
| `ctl` → `component\|intrinsic\|complex\|dq_pi` | `ctl/component/intrinsic/complex/dq_pi.h` | Project-defined C numeric types |
| `ctl` → `component_f\|intrinsic\|complex\|dq_pi` | `ctl/component_f/intrinsic/complex/dq_pi.h` | Standalone C99 float headers |
| `cctl` → `ctl_component\|intrinsic\|complex\|dq_pi` | `cctl/ctl_component/intrinsic/complex/dq_pi.hpp` | C++17 with `cctl::ctl_component::dq_pi<float>` or `<double>` |

### Deploying controllers

- **Float C**. Copy [component_f](../../../ctl/component_f/README.md) directly or synchronize only selected modules. The two-axis PI requires `dq_pi.h`, `continuous_pid.h`, `detail/control_math.h` and `config.h`. Keep their relative paths, add the copied directory to the include path and use `#include <intrinsic/complex/dq_pi.h>`. Provide C99 math functions and link `-lm` where required. The headers need no GMP platform defines, runtime or original CTL sources. The float `dsa_dl_scope` uses application callbacks for capture.
- **C++17**. Add the mirror root `gmp_inc` to the include path. The PI selection includes the fixed-point, complex and vector headers under `numeric`. Find the shared `ctl_component|_internal` entry by searching for `cctl::ctl_component::fixed`, `cctl::ctl_component::complex` or `cctl::ctl_component::vector`. See [C++ controls](../../../cctl/ctl_component/README.md).
- **Synchronization**. After switching implementations, use `all` mode to refresh headers and prune obsolete files from `gmp_src`. Then regenerate the CMake integration for your executable or compiled library. With only standalone controls selected, the default header mirror and CMake file move with the project. Generation uses `GMP_PRO_LOCATION`. The exported project builds without it. Source-only mode or explicit `emit_external_include_paths` retains repository paths.
- **Mixed selections**. Explicit original CTL, CSP, core and C++ `dsa_dl_scope` selections retain their own dependencies. The C++ Data Link adapter requires a full GMP platform configuration. Keep original CTL and standalone float C headers in separate translation units because they share C type and function names.

The configurator preserves legacy group selections and temporarily unavailable SDPE entries on save. Restoring missing presets re-enables synchronization. Independent SDPE presets can travel with a standalone controller. Presets that use GMP numeric conversions keep their math dependencies. A missing standalone header blocks pruning the previous mirror. Regenerate an incomplete mirror before generating CMake.

The developer GUI reserves generated control metadata for `framework_component_variants.py` and keeps verification tasks editable. Reverse header sync skips generated or archived controls. Edit their source algorithms or generator inputs, then regenerate and verify the result.

## SDPE hardware presets

The source manager discovers generated headers in `ctl/hardware_preset/<family>/` when it loads the registry. If a fresh checkout lacks presets, set `GMP_PRO_LOCATION`, run `ctl/hardware_preset/gmp_sdpe_generate_all.bat`, then reopen the manager. Review local changes before regenerating global files.

Press **Ctrl+F** in either GUI to find an entity such as `gmp_harmonia_3ph_lc_filter`. **Variants** switches between available C and C++17 headers. The CLI supports the same lookup.

```powershell
python framework_module_search.py gmp_harmonia_3ph_lc_filter --variant c
python framework_module_search.py gmp::hardware_preset::gmp_harmonia_3ph_lc_filter --variant cpp
```

- `ctl|hardware_preset|grid_lc_filter|gmp_harmonia_3ph_lc_filter` exports the C preset and its components. For macros using `real2param`, include the GMP math header configured for the project first.
- `ctl|hardware_preset_cpp|grid_lc_filter|gmp_harmonia_3ph_lc_filter` exports one standalone `.hpp`. Use `gmp::hardware_preset::gmp_harmonia_3ph_lc_filter<double>` or accept the default `float` type.

The developer GUI displays SDPE entries as read-only. Historical presets remain selectable under `ctl/component`, `ctl/component_f` and `cctl/ctl_component`.

## Maintaining the registry

1. Register the C header, sources, dependencies and optional `aliases` once in `gmp_framework_dic.json`. Shared channel implementations belong to the interface internal package. The four optional C umbrella headers are under `ctl|component|index`. Selecting a single API leaves those headers out.
2. Regenerate the control headers with [the variant generator](../control_variants/generate.py). From this directory run `python framework_component_variants.py --write`. This updates both namespaces from the actual headers and their includes. The standalone C tree accepts only standard C headers and relative includes within the tree. `variant_of` identifies the corresponding C entry. Verification records remain specific to each implementation.
3. Run the checks below. A passing registration check does not certify numerical behavior or target hardware.

```powershell
python framework_component_variants.py --check
python facility_dependency_audit.py
python -m unittest discover
```

4. Run the [per-module export check](verify_control_exports.py) in a GMP developer shell with CMake and C/C++ compilers. It creates a mirror per standalone selection, unsets `GMP_PRO_LOCATION` for compilation and records `manifest.json` and `build.log`. The full bench covers the C++ `dsa_dl_scope` platform adapter separately.

```powershell
python -B verify_control_exports.py --work "$env:TEMP/gmp-controls"
```
