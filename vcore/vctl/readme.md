# GMP FPGA control and board support

[简体中文](readme_cn.md) · [vcore](../readme.md)

The board layer connects a generated HIL controller to the FPGA pins and device-specific IP. Arithmetic shared by board targets lives in the [TPU matrix engine](../TPU/README.md).

| Path | Purpose |
|---|---|
| [hardware/FINC_KU5P](hardware/FINC_KU5P/README.md) | Vivado 2022.2 shell for the XCKU5P card. The host loads DDR4 through PCIe XDMA. The HIL controller uses a separate register window and a read port to the shared DDR4 memory. |
| [mvme_src](mvme_src/) | Earlier fixed-point matrix design with device-specific arithmetic IP. Kept separately from the FINC_KU5P project. |

Generate the application-specific controller and project outside the source tree. The board script creates the required IP from the Vivado catalog. Check the board revision, pin assignments, timing and DRC reports before programming.
