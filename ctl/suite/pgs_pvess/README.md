# PV + ESS three-phase LC switching simulation and processor-in-the-loop tests

Start with the [CCTL host](project/cctl/README_CN.md). `pvess_cctl` runs the LC circuit with 20 kHz control and PWM, 23 virtual ADC channels and six center-aligned PWM commands. Use a local controller service or [AM2434 lockstep firmware](project/am243x/README_CN.md). See [sampling and modulation](hw/sim/README_CN.md) and the [standalone PWM event schedule](../../../cctl/tb/pwm_edge_schedule_test/README_CN.md).

## Legacy three-process SIL regression

The defaults below apply only to `pvess_sil`.

[Five transfer paths and comparison campaign](COMPARE_CN.md) · [Fault response, reverse interlock and extended cases (Chinese)](PROTECTION_CN.md)

[LC filter and transition damping](LC_CN.md) · Use `lc=1 damp=3` for transition damping or `lc=1 damp=5` for damping plus the ESS fault response and reverse interlock. The default is the original RL case with both options off.

[中文说明与复算方法](README_CN.md) · [Plant and generated MNA](plant/README_CN.md) · [Control modules](control/README_CN.md)

An ideal two-level PV bridge with a grid-following current controller and an independently controlled storage bridge share a three-wire PCC. The plant runs on the host. Both controllers run at 20 kHz. Each receives its own samples and returns voltage references. The ESS also receives a grid-current measurement for its impedance estimator.

Build the plant and both controller executables together. Mixing versions changes the binary frames. Build from this directory on Windows with Visual Studio 2022 and CMake 3.20 or newer. Choose an out-of-tree build directory. The generated plant header is included.

~~~powershell
cmake -S . -B "$env:TEMP\pvess-build" -G "Visual Studio 17 2022" -A x64
cmake --build "$env:TEMP\pvess-build" --config Release --parallel
ctest --test-dir "$env:TEMP\pvess-build" -C Release --output-on-failure
& "$env:TEMP\pvess-build\Release\pvess_sil.exe" ipc=1 pwm=1 "out=$env:TEMP\pvess.csv"
~~~

Run the LC case with a Thevenin voltage sag and a phase jump. The second command checks the fault response, reverse interlock, repeated latch transfers and selected circuit options.

~~~powershell
$sil = Join-Path $env:TEMP 'pvess-build\Release\pvess_sil.exe'
& $sil ipc=1 lc=1 pwm=1 diag=1 method=x damp=5 pre=2.5 post=1.85 threshold=2.15 sag=.5 jump=15 fault=.45 clear=.49 t=1.2 "out=$env:TEMP\pvess-fault.csv"
python -B tests/extension_regression.py $sil
~~~

`damp=5` expands to `damp=3 protect=2`. Use `method=latch damp=3` to inject damping after computing the release command. Its window follows the scheduled forming weight `a`, even when the synchronization weight `a_sync` changes in one sample. The `gao` and `track` paths require `damp=0`. With `protect=2`, the reverse interlock checks the estimated grid strength in both timed and automatic mode. Read `block`, `fire` and `a` together with `diag=1`.

For the legacy parameter campaign use Python 3.10+ and a fresh output folder. It includes five independent-process checks and threaded runs with the same control code.

~~~powershell
python -B tests/campaign.py "$env:TEMP\pvess-build\Release\pvess_sil.exe" "$env:TEMP\pvess-cases" --jobs 8
~~~

DC sources and switches are ideal by default. Optional PV DC-link dynamics, first-order PWM dead time and measurement quantization are sensitivity tests. The limits apply to commands. Check both actual phase-current peaks (`peak_b`, `peak_p`) separately. This host simulation has no device-level overcurrent shutdown, sensor calibration or real-time execution guarantee. Do not drive hardware with it.
