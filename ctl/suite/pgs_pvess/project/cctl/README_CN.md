# CCTL 主机工程

[English](README.md)

[套件](../../README_CN.md) · [板端构建与加载](../am243x/README_CN.md) · [ADC 与 PWM 时序](../../doc/ADC_PWM_CN.md) · [LC 网表](hw/pvess_lc.cir) · [边沿调度单测](../../../../../cctl/tb/pwm_edge_schedule_test/README_CN.md)

主机持有仿真时钟，执行 MNA 求解、ADC 编码和 PWM 锁存。[回环与板端](../../src/pil/pil_device.cpp)共用逐拍服务，只有成功完成一拍才推进状态。硬件目标的等待时间不改变仿真时间。控制周期固定为 50 μs。

## 本机运行

从本目录执行。需要完整的 GMP 源码、CMake 3.20 及以上、Python 3.10 及以上和 C++17 工具链。已包含生成的 MNA 内核。

~~~powershell
$b = Join-Path $env:TEMP 'gmp-pvess-host'
cmake -S . -B $b -G "Visual Studio 17 2022" -A x64
cmake --build $b --config Release -j 8
ctest --test-dir $b -C Release --output-on-failure
$main = 'pre=2.5 post=1.85 mode=auto threshold=2.15 method=x damp=3 t=1'.Split(' ')
& "$b\Release\pvess_cctl.exe" @main transport=local audit=1 steps=50 edge_steps=1 "out=$b\main.csv" "io=$b\main_io.csv" "edges=$b\main_edges.csv" rawstart=.39 rawend=.51
~~~

`transport=local` 执行完整编解码。`audit=1` 在第一拍额外检查重复请求幂等性和超前序号拒绝，不多算控制拍。双精度与中心化单精度的主机程序分别为 `pvess_cctl` 与 `pvess_cctl_f32`，板端必须加载对应固件。已加载固件后可把 `transport=local` 换成 `transport=udp bind=<PC_IPv4>` 并更换输出名。请将 bind 改成 PC 直连网卡的实际链路本地 IPv4，板端地址为 `169.254.243.34:5001`。超时或回包校验失败即终止本次记录。单板只顺序调度，批量多线程仅限本机。

| 参数 | 含义 |
|---|---|
| `steps=50` | 每 50 μs 载波划 50 个基础格，最大步长 1 μs，可选 1 至 50000 格 |
| `edge_steps=1` | 按有效开关时刻切开基础格，左右相邻区间各走一步。若值为 m，每个相邻区间等分 m 段，范围 1 至 64。夹在两个事件之间的段只细分一次 |
| `adc=16 period=2500 plain=1` | 三相平均、16 位码、每个半载波 2500 个计数。每拍采样一次，影子占空比到下一拍生效 |
| `adc=32 period=0 plain=0` | 同步补偿平均、浮点采样、连续占空比，用于对照理论。`adc=0` 改为双精度采样 |
| `out=... io=... timing=...` | 状态轨迹、原始测量与 active/shadow、计算周期与主机往返时间。`out` 内的六路调制为当拍计算值 |
| `raw=... edges=... rawstart=.39 rawend=.51` | 只在选定的载波窗口内输出子步和翻转。边沿文件记录秒单位翻转点、前后实际步长、前后高电平位图及异或变化位，低位开始依次 ESS abc、PV abc |
| `replay=...` | 每拍 23 个 little-endian double 的物理量文件，按配置编码后送给控制器。仅重放，不能同时要求电路细步录波 |

`steps`、`edge_steps` 均不改变控制频率。`raw` 中的非均匀步不能直接 FFT。恒定桥状态段内数字量保持，电流在相邻端点间线性重构后再做等间距分析。普通 20 kHz 状态记录无法观测 20 kHz 载波。

## 批量本机仿真

每行一个独立工况，输出名不得重复，也不得指向批次清单或任一重放输入。运行前检查规范化路径，请勿用硬链接复用文件。下例把文件写入构建目录。更多参数见[控制说明](../../doc/CONTROL_CN.md)。

~~~powershell
Push-Location $b
try {
    @('out=forward.csv pre=2.5 post=1.85 threshold=2.15 method=x damp=3',
      'out=reverse.csv pre=1.85 post=2.5 threshold=2.15 method=y damp=3 reverse=1') |
        Set-Content cases.txt -Encoding ascii
    & '.\Release\pvess_cctl.exe' batch=cases.txt jobs=2
} finally { Pop-Location }
~~~

修改网表后使用 `python -B hw/generate_lc.py` 重新生成内核。校验步骤见[独立测试工程](../../../../tb/pgs_pvess/README_CN.md)。
