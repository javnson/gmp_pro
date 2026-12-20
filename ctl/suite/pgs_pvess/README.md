# PGS PVESS · Grid-connected PV and storage

[中文](README_CN.md)

A grid-following PV inverter and a bidirectional GFL/GFM storage inverter share an LC-filtered point of common coupling. Each has its own controller and DC source. Both control and PWM run at 20 kHz.

| Project | Purpose |
|---|---|
| [project/cctl](project/cctl/README_CN.md) | Host MNA solver, local loopback and ADC/PWM exchange with AM2434 |
| [project/am243x](project/am243x/README_CN.md) | One R5F or a coordinator and two R5F workers over the PVS1 UDP protocol |
| [project/simulate](project/simulate/README_CN.md) | Direct dq SIL, in process or with two Windows controller workers |
| [ctl/tb/pgs_pvess](../../tb/pgs_pvess/README_CN.md) | Regression tests, LC model checks and PWM benchmarks |

Choose a project as the CMake source directory. For a local test from this suite directory, use PowerShell with Visual Studio 2022, CMake 3.20 or newer and Python 3.10 or newer.

~~~powershell
$b = Join-Path $env:TEMP 'gmp-pvess-host'
cmake -S project/cctl -B $b -G "Visual Studio 17 2022" -A x64
cmake --build $b --config Release -j 8
ctest --test-dir $b -C Release --output-on-failure
& "$b\Release\pvess_cctl.exe" transport=local audit=1 method=x damp=3 pre=2.5 post=1.85 threshold=2.15 "out=$b\main.csv"
~~~

The projects use [shared controller sources](src), [common SDPE requirements](sdpe_general/sdpe_requirement.json) and headers from the GMP checkout. The [SDPE build helper](sdpe_general/generate.py) generates common and target headers in the build directory. Keep builds and traces outside the source tree. Physical PWM outputs remain disabled. LC is the only grid topology. The host accepts `lc=1` for older batch files and rejects `lc=0` and `clamp=1`.

[LC circuit](doc/LC_CN.md) · [Controller and protection](doc/CONTROL_CN.md) · [Sampling and PWM scheduling](doc/ADC_PWM_CN.md)
