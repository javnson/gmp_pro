# FINC_KU5P 板级 PCIe 与 DDR4 接口

[English](README.md) · [工程入口](board.tcl) · [板级顶层](finc_ku5p_hil.sv) · [引脚约束](finc_ku5p.xdc) · [矩阵计算单元](../../../TPU/gmp_tpu_matvec.sv)

本目录把生成的 `gmp_hil_axi` 接到 PCIe 和外部 DDR4。当前工程没有物理 ADC、功率开关驱动或网络输出。两个光口、相应的时钟合成器和剩余 GT 通道留给后续 Aurora 扩展。

## 板卡与器件

硬件依据为 FINC/FNIC KU5P Rev 1.0 原理图、引脚表及逻辑手册的 Flash 和 DDR 章节。Vivado 从本机 IP 库创建工程。板商演示工程和原理图不随本目录分发。

| 项目 | 配置和作用 |
|---|---|
| FPGA | XCKU5P-1FFVB676I，Vivado 器件名 `xcku5p-ffvb676-1-i` |
| PCIe | Gen2 x8，每通道 5 GT/s。硬核 X0Y0，插槽第 0 通道接 Quad 225 的 GTYE4_CHANNEL_X0Y7，第 7 通道接 Quad 224 的 X0Y0。AB7/AB6 接 100 MHz 差分参考时钟，T19 为低电平有效的 PERST#。 |
| DDR4 | 原理图标注 MT40A512M16LY-062E。按板卡手册使用 MIG 的兼容型号 MT40A512M16LY-075。4 片 x16 组成 64 位总线，板上额外 8 位保留，可用容量 4 GiB，未启用 ECC。 |
| 存储器时钟 | V23/W23 接标称 200 MHz 参考时钟。MIG 采用 4,998 ps 输入时钟参数及 833 ps 存储器时钟参数，用户端为 4 比 1 分频和 512 位 AXI。 |
| 配置闪存 | MT25QU512，1.8 V、512 Mbit。SPI x4 仅用于启动配置，计算单元不访问闪存。 |

## 工程集成

在仓库外创建 Vivado 2022.2 工程并选定上述器件。先添加矩阵内核和生成的 `gmp_hil_axi.sv`，再在空白工程中执行一次 `source board.tcl`。脚本创建包含 XDMA 4.1、DDR4 2.2、SmartConnect 1.0、复位逻辑和中断常低输入的 `ku_bus`，设置顶层和 XDC，并启用 BIN 输出。

由生成器调用综合、实现和时序分析。实现完成后还须核查布线后建立与保持时间裕量、DRC 和实际引脚报告。该脚本不操作板卡，改写启动闪存会改变断电重启后的配置。

[工程生成脚本](../../../../tools/cctl_studio/fpga/project.tcl)会先检查数值精度、RTL 回放和源码摘要。Windows 下建议将工作区和临时目录都放在短路径下。板卡操作由独立的[调试脚本](../../../../tools/cctl_studio/fpga/board_io.tcl)执行。JTAG 调试用 `.bit`，启动镜像用 `write_cfgmem` 按 SPI x4、64 MiB 容量及起始地址 0 打包。启动芯片为 U2（QSPI0），保留 QSPI1。重新配置后需重新确认 PCIe 枚举和 DDR4 标定。

**检查跨时钟域路径。** Vivado 2022.2 的方法学报告可能标记 PCIe IP 内部时钟组约束（TIMING-54）。请用 `report_cdc -details` 核对每条异常路径的起点和终点。当前架构中，跨入用户逻辑的标定信号应识别为三级 CDC-3 同步器，矩阵计算单元 `engine` 全部使用同一时钟。若出现涉及用户逻辑的未知跨域路径，应先查明原因。厂商 IP 内部警告仍须记录，并通过 PCIe 与 DDR 回读、重复运算和复位后的数据校验验证接口行为。

## 运行协议

| 通路 | 约定 |
|---|---|
| 用户寄存器 | PCI ID `10ee:9028`，PF0 BAR0 为 1 MiB 的 AXI-Lite 窗口，基址 0，按四字节对齐。BAR1 的 64 KiB 由 XDMA 驱动使用。 |
| H2C 与 C2H | 设备端偏移为 DDR4 字节地址 `0x00000000` 到 `0xffffffff`。通过 H2C 上传矩阵、初值和输入序列，经 C2H 回读后校验。 |
| 矩阵预取 | 同一时间仅有一笔对齐的 32 位读请求。SmartConnect 执行双主机仲裁、位宽转换和时钟域转换。 |
| 控制时序 | XDMA 用户时钟 125 MHz，周期 8 ns。20 kHz 控制周期对应 6,250 个时钟。离线回放的物理用时与模型步长分别统计。 |

完成 PCIe 枚举后先从 BAR0 检查签名和 DDR 标定状态。MIG 标定完成信号经过三级同步。**标定完成后才能开始任何 DMA 或矩阵预取**。等待 DMA 完成后再发起预取，预取期间不得改写 DDR4 中的模型数据。板级复位后应重新载入。性能报告须分别记录上传、预取、回放及回读时间，端到端加速比应计入数据传输。

## 引脚

[完整引脚表](README.md#active-pins)按最低位在前列出 152 个已用封装引脚。[XDC](finc_ku5p.xdc)定义电气标准和驱动参数，DDR4 控制器提供内存时钟与物理层约束。更换板卡版本前请重新核对实际布线。
