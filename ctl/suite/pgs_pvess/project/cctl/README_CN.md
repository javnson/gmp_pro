# PVESS 主机工程和 PWM 频谱复算

[板端构建与加载](../am243x/README_CN.md) · [电路和外设假设](../../hw/sim/README_CN.md) · [LC 网表](../../plant/pvess_lc.cir) · [网格调度单测](../../../../../cctl/tb/pwm_edge_schedule_test/README_CN.md)

本工程沿用 GMP 套件的工程入口、板级适配和公用控制器分层。`src/ctl_main.hpp`、`src/pil_device.cpp` 和 `control/` 编译进 PC 与目标固件。`hw/sim` 和 `sil/circuit.hpp` 在 PC 仿真电气系统。主机进程持有仿真时钟，`project/am243x` 中的两个独立工作核分别持有 PV、ESS 状态。新入口仅接受 LC、固定直流母线、PWM 开关模型。原 `pvess_sil` 保留三进程回归。

## 编译与本地运行

从套件根目录执行以下 PowerShell 示例。采用空的外部目录，避免覆盖之前的数据。也可以只配置 `project/cctl` 单独编译主机。

~~~powershell
$s = (Get-Location).Path
$work = 'E:\MATLAB\paper_gfm_gfl_sw_algo\pvess_example'
cmake -S $s -B "$work\build" -G "Visual Studio 17 2022" -A x64
cmake --build "$work\build" --config Release -j 8
ctest --test-dir "$work\build" -C Release --output-on-failure
$bin = "$work\build\Release"
Set-Location $work
$main = 'pre=2.5 post=1.85 mode=auto threshold=2.15 method=x damp=3 t=1'.Split(' ')
& "$bin\pvess_cctl.exe" @main transport=local audit=1 steps=50 edge_steps=1 out=main.csv io=main_io.csv edges=main_edges.csv rawstart=.39 rawend=.51
~~~

`transport=local` 执行完整编解码。`audit=1` 在第一拍额外检查重复请求幂等性和超前序号拒绝，不多算控制拍。双精度与中心化单精度的主机程序分别为 `pvess_cctl` 与 `pvess_cctl_f32`，板端必须加载对应固件。已加载固件后可把 `transport=local` 换成 `transport=udp bind=169.254.29.55` 并更换输出名。请将 bind 改成 PC 直连网卡的实际链路本地 IPv4，板端地址为 `169.254.243.34:5001`。超时或回包校验失败即终止本次记录。单板只顺序调度，批量多线程仅限本机。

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

## 批量试验

Python 需要 NumPy、SciPy，画图另需 Matplotlib 和中文字体。以下命令从新的外部目录运行。本地批次覆盖 20 个核心工况和两个固定端点。历史基线 `base8` 另传 `--baseline` 指向对应版本的 `pvess_sil`。

~~~powershell
python -B "$s\tests\pil_campaign.py" run --root runs --exe "$bin\pvess_cctl.exe" --jobs 4 --variants mna50 adc32 standard
python -B "$s\tests\pil_campaign.py" analyze --root runs --variants mna50 adc32 standard
~~~

[开环重放](../../tests/pil_replay.py) 使用 `--waves` 指向旧模型主切换、故障录波目录，省略 `--bind` 即为本机。实际板端顺序闭环用 [pil_board.py](../../tests/pil_board.py)，`--images` 指向三核镜像的父目录，`--bind` 指向直连网卡。该脚本记录主机和镜像哈希、每组拍号、限幅、功率、峰值和时序。已有工况文件会拒绝覆盖。第二组用新目录加 `--precision-mode`，这只更改 ADC、平均方式和 PWM 表示。

## 1 ns 参考和载波 FFT

限于标称 800 V 双直流源、零死区、SCR 2.5 → 1.85、2500 计数、20 kHz 的 `g1_main_xd` 与 `g4_05p15_coop`。两者都取 [440,460) ms。故障组在 450 ms 跌至 0.5 pu 并正跳 15°。只输入实测生效的 PWM，控制器不再次闭环。以下示例中 `$capture` 指向上述板端标准组输出，也可用同配置本机的 `io` 和 `edges` 记录。

~~~powershell
$capture = "$work\board"
python -B "$s\tests\pwm_spectrum.py" --root fft_main --scenario main --exe "$bin\pvess_pwm_fft.exe" --io "$capture\g1_main_xd_io.csv" --edges "$capture\g1_main_xd_edges.csv" --trace "$capture\g1_main_xd.csv"
python -B "$s\tests\pwm_spectrum.py" --root fft_fault --scenario fault --exe "$bin\pvess_pwm_fft.exe" --io "$capture\g4_05p15_coop_io.csv" --edges "$capture\g4_05p15_coop_edges.csv" --trace "$capture\g4_05p15_coop.csv"
python -B "$s\tests\pwm_figures.py" fft_main fft_fault figures
~~~

单个工况需约 1.5 GB 磁盘。`ref1ns` 与所有候选方法共用 1 μs 基础格加边沿切分的预热状态，随后用 1 ns 积分。`full1ns` 从 0 到 460 ms 全部用 1 ns 推进，另作预热误差检查。`gridN` 将两边沿对称地取至最近基础网格，`edgeNxM` 保留真实边沿。N 代表每拍格数，名称带 ns 时使用时间单位。`runtime.csv` 的积分次数和计时只覆盖分析窗口，计时包括取样。

`.f64` 是按行排列的三列双精度数据，依次为 PV A 相上管门极、去零序桥相压、变流器侧 A 相电流。`ref1ns` 留下原生 1 ns 采样，其他记录按 10 ns 存储。`errors.csv` 使用同一 10 ns 网格，频带误差为复谱差的二范数除以参考谱二范数再乘 100。`_vs_full` 列另与全程 1 ns 参考比较。`integral_check.csv` 对照连续矩形脉冲解析积分。`edge_audit.csv` 由可选的 `--edges` 校验产生。`--trace` 对照原始闭环电流，校验同一时窗内的 400 个载波边界。省略 `--exe` 可复算已有文件。
