# GMP source manager

[简体中文](README_CN.md)

Press **Ctrl+F** in either application. **Enter** and **Shift+Enter** visit matching modules. **Variants** cycles through related implementations. Search leaves project checkboxes unchanged. Double-click a result in the project configurator to select it.

From this directory, use the same search in a shell.

```powershell
python framework_module_search.py "dq PI"
python framework_module_search.py 双环 --variant float
python framework_module_search.py ctl_init_sine_analyzer --json
python framework_module_search.py cctl/ctl_component/intrinsic/complex/dq_pi.hpp
```

Names, aliases, paths, descriptions and CTL header symbols are indexed. A search for `dual_loop` finds the reusable two-axis PI building block. A cascaded voltage/current controller still needs its own signal routing and loop instances. The trigger and sine analyzer share the `dsa|dsa_trigger` Facility and a C implementation file.

| Selection in `gmp_framework_config.json` | Header | Build |
| --- | --- | --- |
| `ctl` → `component\|intrinsic\|complex\|dq_pi` | `ctl/component/intrinsic/complex/dq_pi.h` | Project-defined C numeric types |
| `ctl` → `component_f\|intrinsic\|complex\|dq_pi` | `ctl/component_f/intrinsic/complex/dq_pi.h` | One single-precision ABI across all C translation units |
| `cctl` → `ctl_component\|intrinsic\|complex\|dq_pi` | `cctl/ctl_component/intrinsic/complex/dq_pi.hpp` | C++17 with `cctl::ctl_component::dq_pi<float>` or `<double>` |

Run header and source synchronization after changing selections. Then regenerate the CMake integration for your executable or compiled library. A header-only selection can leave `gmp_src` empty. For a non-CMake portable float build, define `GMP_CTL_PORTABLE` across the target and include the mirror root and `gmp_inc/ctl/component_f`. A float project reuses the original C sources exactly once. Build a second executable to use another C numeric ABI.

Selecting a CSP or explicitly requesting core services requires a complete GMP platform configuration. The float profile then uses `GMP_COMPONENT_F_USE_PLATFORM` and both `SPECIFY_CTRL_GT_TYPE` and `SPECIFY_PARAMETER_GT_TYPE` set to `USING_FLOAT_FPU`. The `dsa_dl_scope` adapter in either layer needs `xplt.config.h`, the Data Link core and platform hooks including critical sections. The C++ bridge links core services while its control algorithm stays in the template. Select `dsa_scope` for standalone capture.

## SDPE hardware presets

The source manager discovers generated headers in `ctl/hardware_preset/<family>/` when it loads the registry. If a fresh checkout lacks presets, set `GMP_PRO_LOCATION`, run `ctl/hardware_preset/gmp_sdpe_generate_all.bat`, then reopen the manager. Review local changes before regenerating global files.

Press **Ctrl+F** in either GUI to find an entity such as `gmp_harmonia_3ph_lc_filter`. **Variants** switches between available C and C++17 headers. The CLI supports the same lookup.

```powershell
python framework_module_search.py gmp_harmonia_3ph_lc_filter --variant c
python framework_module_search.py gmp::hardware_preset::gmp_harmonia_3ph_lc_filter --variant cpp
```

- `ctl|hardware_preset|grid_lc_filter|gmp_harmonia_3ph_lc_filter` exports the C preset and its components. For macros using `real2param`, include the GMP math header configured for the project first.
- `ctl|hardware_preset_cpp|grid_lc_filter|gmp_harmonia_3ph_lc_filter` exports one standalone `.hpp`. Use `gmp::hardware_preset::gmp_harmonia_3ph_lc_filter<double>` or accept the default `float` type.

The developer GUI displays SDPE entries as read-only. Existing compatibility presets remain selectable under `ctl/component`, `ctl/component_f` and `cctl/ctl_component`.

## Maintaining the registry

1. Register the C header, sources, dependencies and optional `aliases` once in `gmp_framework_dic.json`. Shared channel implementations belong to the interface internal package. The four optional C umbrella headers are under `ctl|component|index`. Selecting a single API leaves those headers out.
2. Regenerate the control headers with [the variant generator](../control_variants/generate.py). From this directory run `python framework_component_variants.py --write`. This updates the two derived namespaces using the real generated files and their includes. `variant_of` identifies the corresponding C entry. Verification records remain specific to each implementation.
3. Run the checks below. A passing registration check does not certify numerical behavior or target hardware.

```powershell
python framework_component_variants.py --check
python facility_dependency_audit.py
python -m unittest discover
```
