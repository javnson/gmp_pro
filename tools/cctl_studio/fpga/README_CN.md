# CCTL Studio 的 FPGA 矩阵回放工具

[English](README.md) · [通用定点内核](../../../vcore/TPU/README_CN.md) · [KU5P 板级设计](../../../vcore/vctl/hardware/FINC_KU5P/README_CN.md) · [光储](../../../ctl/suite/pgs_pvess/project/hil/README_CN.md) · [电机和逆变桥](../../../ctl/suite/mcs_pmsm_nt/project/hil/README_CN.md)

这里生成可综合的 SystemVerilog 和独立 Vivado 工程。每步选择一组矩阵，执行 `x[k+1] = A[b[k]] [x[k], u[k]]`。状态在片上反馈。控制输入、开关序列和拓扑选择由主机事先生成，适用于验证主电路计算和片内时间预算。外部 ADC、实时控制器闭环、PWM 边沿插值及在线拓扑判定未接入。

## 从双精度到 RTL

从 GMP 根目录运行。需要 Python 3.10 以上、NumPy、套件的模型依赖和 PATH 中的 Icarus Verilog。电机开关电路使用现有 MNA Solver，依赖及与 C++ 的对照方法见对应算例。每次给出新的仓库外短路径。Vivado 2022.2 在 Windows 下生成 MIG 时需要较短的临时目录。

```powershell
$env:PYTHONPATH = "$PWD/tools/cctl_studio"
$env:GMP_PRO_LOCATION = "$PWD"
$env:PYTHONDONTWRITEBYTECODE = '1'
python -B -m unittest discover -s tools/cctl_studio/fpga/tests
python -B -m fpga.build pvess --limit 0.001 --out E:/hil/pv
python -B -m fpga.build pmsm --limit 0.001 --out E:/hil/motor
python -B -m fpga.build pmsm_mna --limit 0.001 --out E:/hil/bridge --rows 23 --inputs 8 --banks 4 --steps 4096 --depth 4096
```

前两组共用 8 × 14、2 组矩阵、4 通道和 8192 步深度，电机有效矩阵只有 4 × 9，多余行列补零。第三组需要单独综合。`--frac` 默认 29，所有数值使用 32 位补码。`--limit` 是比例。0.001 对应 0.1%。

1. 先逐步复核双精度轨迹。以各状态及输入的峰值为初始基值，增大必要的状态基值以容纳行系数。设状态和输入的对角基值矩阵为 S、U，则量化对象为 `S⁻¹ A[b] diag(S,U)`，状态回写沿用同一个 S。
2. 中点向远离零的方向舍入。整行宽累加，末端一次舍入和饱和。以实际定点反馈重跑全程。对每个状态要求 `max|x固定 − x双精度| / max|x双精度| ≤ limit`，含初值。参考全为零的状态要求误差恒为零。任何饱和或超量程系数均阻止发布。
3. `qualification.json` 给出基值、逐状态误差和时序。`trace.npz` 存双精度与定点还原轨迹。Icarus 回放两轮并核对末轮全部状态。`check_release.py` 核对 RTL、板级文件及向量摘要和 HEX/BIN 一致性。阈值只覆盖被验证的模型及工况，修改输入必须重新验证。
4. 数值通过和实时性分开验收。以 `floor(dt × 125 MHz)` 设置步限。100 ns 只能容纳 12 个完整时钟。每轮重装初值，首步包含初始化，超时按整个回放累计。连续多轮不等于一条持续演化的长轨迹。

## 建立工程与编程

```powershell
$tools = "$PWD/tools/cctl_studio/fpga"
$env:GMP_PYTHON = (Get-Command python).Source
$vivado = "C:/Xilinx/Vivado/2022.2/bin/vivado.bat"
Set-Location E:/hil/pv
& $vivado -mode batch -source "$tools/project.tcl" -tclargs E:/hil/pv build
```

`create` 只创建工程。`build` 从新目录开始，综合、实现、检查时序并生成 `ku/ku.runs/impl_1/finc_ku5p_hil.bit` 和 `qspi0.bin`。生成器也接受 `--vivado` 及 `--create-only`。复核器件、引脚、时序、DRC 与 CDC 后再连接目标。保持主机 DMA 停止并确保设备未被驱动占用。切换 FPGA 配置会中断 PCIe，主机可能要重新枚举。

```powershell
$io = "$tools/board_io.tcl"
$serial = "REPLACE_WITH_CABLE_SERIAL"
& $vivado -mode batch -source $io -tclargs probe $serial
& $vivado -mode batch -source $io -tclargs ram $serial ku/ku.runs/impl_1/finc_ku5p_hil.bit
```

永久部署仅针对 U2 主闪存。`backup` 和 `verify` 也会加载临时 SPI 操作镜像。先备份 64 MiB 原件并整片验证，保存哈希和备份。以下最后两条会替换启动镜像并从 QSPI0 重新配置。回退时用已核验的原件替换 `qspi0.bin`。`boot` 为 FPGA 热重配置，冷启动须另测。

```powershell
& $vivado -mode batch -source $io -tclargs backup $serial original.bin
& $vivado -mode batch -source $io -tclargs verify $serial original.bin
Get-FileHash original.bin
& $vivado -mode batch -source $io -tclargs program $serial qspi0.bin WRITE_QSPI0
& $vivado -mode batch -source $io -tclargs boot $serial
```

## PCIe 运行和基准

在配置好可信 XDMA 驱动的主机运行。Windows 设备 ID 为 `10EE:9028`。仅选定一个设备，按驱动权限打开 user、h2c_0、c2h_0。先读取 ABI、尺寸和 DDR 校准位。H2C 写入从地址 0 开始的 `payload.bin`，C2H 全量比对后，预取到片上存储。Flash 仅保存硬件配置，重新配置后重新上传。测试前确认这段 DDR 可覆盖。

```powershell
python -B -m fpga.xdma
python -B -m fpga.xdma E:/hil/pv --repeats 10000 --timeout 180 --log E:/hil/pv/run.json
cmake -S $tools -B E:/hil/cpu -G "Visual Studio 17 2022" -A x64
cmake --build E:/hil/cpu --config Release
E:/hil/cpu/Release/gmp_hil_cpu.exe E:/hil/pv/cpu.bin
```

CPU 基线只计算有效维度的双精度递推并保存状态。用 `--cpu-ns` 传入其 median_ns。分别看板内周期、主机上传、DDR 校验、预取、执行和读出时间。轮询超时适用于状态等待，不能中止被操作系统阻塞的同步 I/O。对照完整回读的最后一轮，计数、饱和或轨迹异常即报错。`deadline_misses` 单独报告。

## 数据和寄存器

DDR 输入按 32 位小端排列，依次为全部矩阵（组、行、列）、初态、各步的矩阵编号及输入向量。编号从零起。BAR0 的地址为字节偏移。

| 偏移 | 作用 |
|---|---|
| 0x00 / 0x04 | 标识 0x474D5001 和状态。位 0..4 依次是忙、已装入、完成、故障和 DDR 就绪 |
| 0x08 | 写 1 预取，写 2 运行 |
| 0x0C / 0x10 / 0x14 | 步数、轮数、每步周期上限 |
| 0x18 / 0x1C | 64 位回放总拍数，低位在前 |
| 0x20 / 0x24 / 0x28 | 最慢步拍数、迟到步数、出现饱和的步数 |
| 0x2C / 0x30 | 预取拍数、最近一次矩阵计算拍数 |
| 0x34 至 0x4C | 状态数、输入数、矩阵组数、小数位、深度、时钟频率、并行通道数 |
| 0x50 | 已完成轮数 |
| 0x40000 起 | 结束后读取最后一轮的全状态，时间在外、行在内 |
