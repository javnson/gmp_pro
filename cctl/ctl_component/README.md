# C++17 control templates

The `hardware_preset` subtree preserves historical APIs and calibration. Use [SDPE](../../tools/SDPE_v2/README.md) to maintain new hardware and include its generated `.h` or `.hpp` from `ctl/hardware_preset`.

[中文](README_CN.md) · [Configurable C](../../ctl/component/readme.md) · [Float C](../../ctl/component_f/README.md) · [Test bench](../tb/ctl_component_test/README.md)

Control algorithms live here. Simulation elements live in `cctl/component`. The paths mirror `ctl/component`. Include the repository root and select `float` (default) or `double` in the same translation unit.

```cpp
#include <cctl/ctl_component/intrinsic/complex/dq_pi.hpp>
using D = cctl::ctl_component::dq_pi<double>;
D::ctl_dq_pi_t current{};
D::ctl_dq_pi_t voltage{};
```

Use `D::ctl_init_dq_pi` and `D::ctl_step_dq_pi` for complete two-axis loops. For external limiting, evaluate `ctl_dq_pi_axis_command` before updating `ctl_step_dq_pi_axis_integral` with the actual residual. PVESS uses this ordering. Always give the two loops independent state.

Each type name is the source stem with hyphens converted to underscores. C function and state names are scoped by this template. Control and parameter types follow the selected precision. ADC/PWM counts keep their integer types. The real-number interface and variadic promotion retain double. Hardware constant names are lowercase. Expressions that require external board definitions remain text with an `_expression` suffix. Function-like macros use lowercase methods, except TI DLOG which already provides `DLOG_4CH_F_FUNC`.

Generation selects the portable floating branches. Use CTL for alternate hardware-specific math and compile-time options. Data Link Scope requires the platform configuration and core service sources. PMSM offline identification requires application hooks for the selected precision. Use explicit `ctl_init_im_smo` parameters. Consultant-based tuning is declaration-only.

Maintain formulas and contracts in the original C sources and follow the [regeneration procedure](../../tools/facilities_generator/control_variants/README.md).
