# PVESS 软件在环仿真

[English](README.md)

[套件](../../README_CN.md) · [控制方法](../../doc/CONTROL_CN.md) · [LC 电路](../../doc/LC_CN.md) · [CCTL 主机](../cctl/README_CN.md)

`pvess_sil` 驱动电路与两套控制状态。Windows 下设置 `ipc=1` 后，主程序从同一目录启动 `pvess_pv_ctrl` 和 `pvess_ess_ctrl`，通过两组管道分别交换采样和指令。三个可执行文件应当一起部署。默认 `ipc=0` 在进程内运行，支持 `batch=cases.txt jobs=4`。

需 CMake 3.20 及以上、Python 3.10 及以上和 C++17 工具链。从本目录执行以下 PowerShell 命令。测试中的固定工况会比较两种进程组织方式的完整 CSV。

~~~powershell
$b = Join-Path $env:TEMP 'gmp-pvess-sil'
cmake -S . -B $b -G "Visual Studio 17 2022" -A x64
cmake --build $b --config Release -j 8
ctest --test-dir $b -C Release --output-on-failure
& "$b\Release\pvess_sil.exe" ipc=1 pwm=1 steps=50 pre=2.5 post=1.85 threshold=2.15 method=x damp=3 diag=1 "out=$b\sil.csv"
~~~

本项目共用 [LC 求解器](../cctl/hw/circuit.hpp)和[参数解析](../cctl/scenario.hpp)，直接交换 dq 量。默认 `pwm=1 steps=8 bits=0`，每周期划分 8 个基础格并插入翻转时刻。`pwm=0` 使用平均桥压。需要 ADC 编码、计数器量化、可调边沿细分或 PVS1 板端通信时使用 CCTL。[采样与时序说明](../../doc/ADC_PWM_CN.md)列出了两者的对照条件。
