# PWM edge schedule tests

[中文](README_CN.md)

The [scheduler](../../component/control_peripheral/pwm_edge_schedule.hpp) partitions a normalized carrier period at switching edges and refines the adjoining intervals. Run this standalone C++17 test from the repository root.

```powershell
$build = Join-Path $env:TEMP 'cctl_pwm_edge_schedule'
cmake -S cctl/tb/pwm_edge_schedule_test -B $build -DCMAKE_BUILD_TYPE=Release
cmake --build $build --config Release
ctest --test-dir $build -C Release --output-on-failure
```

The test covers aligned, coincident and endpoint events, overlapping refinements, zero and full duty, invalid inputs and capacity limits. The [PVESS bench](../../../ctl/tb/pgs_pvess/README.md) exercises the ADC, PWM and circuit integration.
