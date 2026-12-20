# Standalone float control library

[中文](README_CN.md) · [Requirements](config.h) · [Math and coordinates](detail/control_math.h) · [D-q PI](intrinsic/complex/dq_pi.h)

Copy this folder into your application. Renaming it is fine. Add the copied folder to the include path and keep its internal structure intact. The headers require C99 or later, the C standard library, float math functions and binary32 `float`. No GMP checkout, target macros, generators, control source files, heap or startup framework are required. Select the FPU and ABI appropriate to the target toolchain.

## First sample

Save this example as `check.c`. With the copied directory named `flight_ctrl`, a typical build command is `cc -std=c99 -O2 -Iflight_ctrl check.c -lm -o check`. A successful run returns zero.

```c
#include "intrinsic/complex/dq_pi.h"

int main(void)
{
    ctl_dq_pi_t loop = {0};
    ctl_vector2_t ref = {{0.25f, -0.5f}}, measured = {{0.0f, 0.0f}}, output;
    ctl_init_dq_pi(&loop, 0.2f, 15.0f, 0.2f, 15.0f, 20000.0f);
    ctl_step_dq_pi(&loop, &ref, &measured, NULL, &output);
    return fabsf(output.dat[0] - 0.0501875f) < 1e-7f &&
           fabsf(output.dat[1] + 0.1003750f) < 1e-7f ? 0 : 1;
}
```

This parallel PI uses per-unit inputs and a 20 kHz update rate (50 µs per sample). Initialize once, retain the state between samples and call the step function once per tick. Use separate instances for the voltage and current loops. The gains here are for this first-sample check only.

## Integration

- The 149 control headers cover `intrinsic`, `digital_power`, `motor_control`, `interface` and `dsa`. `ctrl_gt`, `parameter_gt` and `real_gt` are `float`. Counts and ADC/PWM codes remain integers. Math calls use float functions such as `sqrtf`. The optional variadic recorder follows the C default argument promotions. Use fixed-channel calls to avoid promotion to double.
- [FIR](intrinsic/discrete/fir_filter.h) uses caller-owned storage. Supply `ctl_init_fir_filter(&fir, n, taps, samples, capacity)` with distinct coefficient and history arrays, each holding at least n elements. Retain them for the filter lifetime and check the return status before stepping. There is no allocation or destruction step.
- [Triggered acquisition](dsa/dsa_dl_scope.h) uses the caller's sample clock. `ctl_init_dsa_dl_scope_workspace(&scope, data, 16, 2, 20000)` allocates two channels of four samples each in the first half of the 16-float workspace. The second half holds pre-trigger history. Call `ctl_step_dsa_dl_scope_2ch` for each tuple. The default trigger is a rising zero crossing on channel 0. Read the channel-major capture when `state == CTL_SCOPE_READY` or set `scope.publish` and `scope.context` after initialization for synchronous notification. The application owns synchronization and transport. Call `ctl_dsa_dl_scope_arm` to start a new capture.
- [PMSM offline identification](motor_control/pmsm_offline_id/pmsm_offline_id_sm.h) needs the application to implement the declared `ctl_id_*` and `ctl_disable_pmsm_offline_id` hardware functions for sampling, PWM and calibration. Use `ctl_init_im_smo` with explicit parameters for the [ACIM observer](motor_control/observer/acim_smo.h). Applications using `ctl_init_im_smo_consultant` supply their own tuning rule.
- `hardware_preset` holds 33 historical calibration snapshots. Isolate presets with overlapping motor macros. Check board identifiers, optional conversion macros and channel warnings before use. A missing calibration is not a zero value. Maintain new hardware in the source repository's SDPE tool.

## Maintenance

Only this directory is needed for deployment. In the source repository, `tools/facilities_generator/control_variants/generate.py` calls `standalone.py` to export 147 algorithm headers and the math header from the control formulas and Doxygen contracts. Configuration, caller-owned FIR and acquisition callbacks are maintained directly in this directory. The float library provides no ABI compatibility with the configurable C library. Select one implementation per translation unit.
