# Single-precision C control components

The `hardware_preset` subtree preserves historical APIs and calibration. Use [SDPE](../../tools/SDPE_v2/README.md) to maintain new hardware and include its generated `.h` or `.hpp` from `ctl/hardware_preset`.

[中文](README_CN.md) · [Configurable C](../component/readme.md) · [C++17](../../cctl/ctl_component/README.md) · [Test bench](../../cctl/tb/ctl_component_test/README.md)

Select `component_f` in the [resource manager](../../tools/facilities_generator/src_mgr/README.md). The same paths, names and algorithms as `ctl/component` are available with both `ctrl_gt` and `parameter_gt` fixed to `float`. A wrapper selects the numeric profile and includes the canonical header. External definitions come from the original C sources.

For manual portable builds define `GMP_CTL_PORTABLE` in every translation unit and put the `ctl/component_f` include directory before the repository root and other project profiles. Alternatively force-include `ctl/component_f/config.h` throughout the target. Compile the corresponding CTL sources and their dependencies once. A full platform build can specify `GMP_COMPONENT_F_USE_PLATFORM` with matching float configuration. Data Link Scope requires the platform services.

```c
#include <ctl/component_f/intrinsic/complex/dq_pi.h>

void configure_current_loop(ctl_dq_pi_t *loop)
{
    ctl_init_dq_pi(loop, 0.2f, 15.0f, 0.2f, 15.0f, 20000.0f);
}
```

Gains illustrate argument order only. Each cascaded loop needs its own state. Use one C ABI per linked target. Use the typed C++ API for mixed precisions. Inspect preset warnings before using board-specific aliases. Maintain public contracts in CTL and follow the [regeneration instructions](../../tools/facilities_generator/control_variants/README.md).
