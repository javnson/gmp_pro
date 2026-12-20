# Control component numerical tests

[中文说明](README_CN.md)

This CMake project tests selected behavior from [CTL](../../../ctl/component), the
[standalone single-precision C library](../../../ctl/component_f) and the
[typed C++17 components](../../ctl_component). It runs on a host without a board.
Build from this directory with CMake 3.20 or newer and a C11/C++17 toolchain.
The commands below use PowerShell and Visual Studio 2022 x64.

```powershell
$build = Join-Path $env:LOCALAPPDATA 'gmp-build/ctl-component-test'
cmake -S . -B $build -G "Visual Studio 17 2022" -A x64
cmake --build $build --config Release --parallel
ctest --test-dir $build -C Release --output-on-failure -j 4
```

Run a subset or inspect a trace with the same build directory.

```powershell
ctest --test-dir $build -C Release -L digital_power --output-on-failure
ctest --test-dir $build -C Release -L hosted --output-on-failure
ctest --test-dir $build -C Release -R 'dq_pi$' -V
& "$build/Release/bench_component_f.exe" dq_pi --samples
```

Use `Debug` in both build and test commands for the debug configuration.
No GMP installation, target BSP, Python environment or network connection is required.

## Test matrix

The 47 portable cases contribute 188 checks. One hosted DataLink test, two standalone C tests and two C++ tests bring the total to 193. Each of the three C builds runs in its own executable alongside both C++ precisions.

| CTest label | Reference and comparison |
| --- | --- |
| `ctl_float` / `ctl_double` | Original CTL in single or double precision |
| `component_f` | Standalone C headers copied into the build tree, with no reference C sources linked into the C target |
| `same_float` | Exact match of ordered names and 17-digit outputs from the two single-precision C implementations in 44 cases |
| `preset_ulp` | Legacy `quad_sensor`, `lvfb` and `pmsm_preset` formulas include double literals. Require matching order and names and at most one ULP after conversion to binary32 |
| `hosted` | Original C and both floating-point C++ versions with GMP DataLink Scope |
| `standalone` | Standalone C [FIR storage](standalone_fir.c) and [trigger, rearm and callback behavior](standalone_scope.c) |
| `cpp` | [Fixed-point and complex arithmetic](numeric.cpp) and [controller, filter and transform objects](objects.cpp) |

Each portable case checks all three traces against its expected values and compares C to
the matching C++ precision. The bound is `tol * max(1, abs(reference))` with
`tol = 4e-6` for float and `8e-12` for double. A nonfinite error, missing sample
or inconsistent trace length fails the case. The bound applies to the quantity
reported by the test, including any explicit unit scale in its label.

| Family | Portable cases | Checks |
| --- | ---: | --- |
| `intrinsic` | 9 | d-q PI, PID, direct form, lookup interpolation, slew, protection, LMS storage ownership, 1P1Z and all-pass responses |
| `digital_power` | 10 | Inverter handover, GFL enables, P/Q bypass, GFM angle wrap, virtual impedance, P&O, boost duty, sine reference and live PFC ports |
| `motor_control` | 15 | All 12 subdirectories, including field-weakening angle units, MRAS excitation, detent position control, offline identification sequencing and suite mode flags |
| `dsa` | 3 | Trigger timeout, two-channel variadic capture and four-channel decimated logging |
| `interface` | 3 | Sensor gains, single and differential ADC conversion, DAC quantization |
| `hardware_preset` | 7 | One example from each preset family, including the LC filter, sensor ranges, flux scale, motor slip and lookup table ordering |

The d-q PI case uses 160 ticks at 20 kHz and records the applied output, integrator,
feedforward and error on both axes. It exercises circle and rectangular limits, a zero
radius, a mid-run reset, and optional output pointers. A final input of `1 + 2^-30`
checks that the double path preserves a change below float precision. The reference
uses CTL's integrate-before-command order. The 1P1Z and all-pass cases sample the impulse
response for 128 ticks and evaluate the DFT at 17 frequencies from DC to Nyquist.

The [hosted tests](hosted/capture.inc) use `xplt.config.h` with CSP disabled. Only
the board clock and critical-section hooks are supplied locally. The real GMP DataLink,
Scope, facility and CRC sources are linked. Tests register and remove a facility, reject
invalid dimensions and trigger channels, and capture two channels twice at a 20 kHz input
rate. The second capture skips every other tick. The checks include F32/F64 sample type,
byte length, channel layout, history, rearming and generation counters.

These tests sample behavior across the module families. They do not exercise every exported
function, evaluate switching stability, run a hardware transport, or validate a fixed-point
target. `kinematics` has no component header in this checkout. Full header coverage and
source mapping belong to the [variant generator](../../../tools/facilities_generator/control_variants).

## Adding a case

1. Include the public C and C++ headers in `native.c` and `templates.cpp`. Add any original CTL source to `ctl_sources`.
2. Add `BENCH_CASE(name)` to the appropriate `.inc` file with independently computed expectations. `POINT` records one observation.
3. Register `DISPATCH(name)` in `vectors.inc` and add the same name to `register_family` in `CMakeLists.txt`.
4. Build and rerun the family plus applicable `same_float` or `preset_ulp` cases. Keep build products outside the checkout.
