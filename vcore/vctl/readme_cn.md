# GMP FPGA 控制与板级支持

[English](readme.md) · [vcore](../readme_cn.md)

板级代码负责将生成的 HIL 控制器连接到 FPGA 引脚和器件专用 IP。不同板卡可共用 [TPU 矩阵计算内核](../TPU/README_CN.md)。

| 目录 | 功能 |
|---|---|
| [hardware/FINC_KU5P](hardware/FINC_KU5P/README_CN.md) | 适配 XCKU5P 的 Vivado 2022.2 工程。主机通过 PCIe XDMA 加载 DDR4，HIL 控制器使用独立寄存器窗口和共享 DDR4 读端口。 |
| [mvme_src](mvme_src/) | 早期定点矩阵设计，依赖专用算术 IP，独立保留在本目录。 |

请将应用对应的控制器和工程生成到源码树外。板级脚本从 Vivado IP 目录创建所需 IP。上板前应核对板卡版本、引脚分配、时序及设计规则检查报告。
