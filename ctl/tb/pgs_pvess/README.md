# PVESS regression tests

[中文](README_CN.md)

Run these offline tests from this directory with CMake 3.20+, a C/C++17 toolchain and Python 3.10+. The normal suite uses the Python standard library. It sends no packets to a board.

```powershell
$b = Join-Path $env:TEMP 'gmp-pvess-tests'
cmake -S . -B $b -G "Visual Studio 17 2022" -A x64
cmake --build $b --config Release -j 8
ctest --test-dir $b -C Release --output-on-failure -j 4
```

[Controller tests](control) exercise PI tracking, mode handover, frequency response and damping. [Plant tests](hw) cover LC dynamics, PWM edge timing and ADC encoding. The optional [timing audit](am243x/timing_audit.py) requires NumPy and matched board traces. See the [suite](../../suite/pgs_pvess/README.md) for signal conventions.
