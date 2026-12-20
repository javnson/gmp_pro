# PVESS software-in-the-loop simulation

[中文](README_CN.md)

The simulation exchanges dq values with the PV and ESS controllers. The default `ipc=0` runs both controllers in process. The Windows `ipc=1` example starts two workers from the same output directory. Keep all three executables together. Run from this directory with CMake 3.20+, Python 3.10+ and a C++17 toolchain.

```powershell
$b = Join-Path $env:TEMP 'gmp-pvess-sil'
cmake -S . -B $b -G "Visual Studio 17 2022" -A x64
cmake --build $b --config Release -j 8
ctest --test-dir $b -C Release --output-on-failure
& "$b\Release\pvess_sil.exe" ipc=1 pwm=1 steps=50 pre=2.5 post=1.85 threshold=2.15 method=x damp=3 diag=1 "out=$b\sil.csv"
```

`pwm=0` uses averaged bridge voltage. In switching mode, `steps` sets the base grid per carrier period. For ADC codes, PWM counters or board exchange use the [CCTL host](../cctl/README.md). See the [regression tests](../../../../tb/pgs_pvess/README.md).
