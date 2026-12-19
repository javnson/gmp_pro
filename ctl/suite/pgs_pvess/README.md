# PV + ESS three-phase SIL

[中文说明与复算方法](README_CN.md) · [Plant and generated MNA](plant/README_CN.md) · [Control modules](control/README_CN.md)

An ideal two-level PV bridge with a grid-following current controller and an independently controlled storage bridge share a three-wire PCC. The plant runs on the host. Both controllers run at 20 kHz. Each receives its own samples and returns voltage references. The ESS also receives a grid-current measurement for its impedance estimator.

Build from this directory on Windows with Visual Studio 2022 and CMake 3.20 or newer. Choose an out-of-tree build directory. The generated plant header is included.

~~~powershell
cmake -S . -B "$env:TEMP\pvess-build" -G "Visual Studio 17 2022" -A x64
cmake --build "$env:TEMP\pvess-build" --config Release --parallel
ctest --test-dir "$env:TEMP\pvess-build" -C Release --output-on-failure
& "$env:TEMP\pvess-build\Release\pvess_sil.exe" ipc=1 pwm=1 "out=$env:TEMP\pvess.csv"
~~~

For a parameter campaign use Python 3.10+ and a fresh output folder. This includes the five independent-process checks, followed by threaded runs with the same control code.

~~~powershell
python -B tests/campaign.py "$env:TEMP\pvess-build\Release\pvess_sil.exe" "$env:TEMP\pvess-cases" --jobs 8
~~~

This is a software experiment with ideal DC sources, ideal switches and a grid impedance change. Do not drive hardware with this host model. It has no dead time, semiconductor protection or sensor calibration.

