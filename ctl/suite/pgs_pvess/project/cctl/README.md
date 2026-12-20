# PVESS host and loopback

[中文](README_CN.md)

The host solves the [LC circuit](hw/pvess_lc.cir), encodes ADC samples and latches PWM commands once per 50 µs control interval. Local loopback uses the same wire codec as the [AM2434 target](../am243x/README.md). Run from this directory with CMake 3.20+, Python 3.10+ and a C++17 toolchain.

```powershell
$b = Join-Path $env:TEMP 'gmp-pvess-host'
cmake -S . -B $b -G "Visual Studio 17 2022" -A x64
cmake --build $b --config Release -j 8
ctest --test-dir $b -C Release --output-on-failure
$main = 'pre=2.5 post=1.85 mode=auto threshold=2.15 method=x damp=3 t=1'.Split(' ')
& "$b\Release\pvess_cctl.exe" @main transport=local audit=1 steps=50 edge_steps=1 "out=$b\main.csv" "io=$b\main_io.csv" "edges=$b\main_edges.csv" rawstart=.39 rawend=.51
```

The example stays on the host. `audit=1` checks duplicate and out-of-order requests. Use `pvess_cctl_f32` with the float32 firmware and `pvess_cctl` with double. Match the firmware precision before selecting UDP. See the [suite](../../README.md) and [edge schedule tests](../../../../../cctl/tb/pwm_edge_schedule_test/README.md).
