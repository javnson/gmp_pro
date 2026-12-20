# FINC_KU5P PCIe and DDR4 interface

[中文](README_CN.md) · [Project setup](board.tcl) · [Top module](finc_ku5p_hil.sv) · [Pin constraints](finc_ku5p.xdc) · [Matrix core](../../../TPU/gmp_tpu_matvec.sv)

This board target connects a generated `gmp_hil_axi` controller to a PCIe slot and external memory. It has no physical ADC, gate drive or network outputs. The optical cages, their clock synthesizer and the remaining GT lanes are reserved for a future Aurora link.

## Board facts

These facts were checked against the FINC/FNIC KU5P Rev 1.0 PCB schematic, the pin list and chapters on flash and DDR in the board logic manual. The project creates its own IP from the Vivado catalog. Board project files and vendor demos are not required.

| Component | Selected interface |
|---|---|
| Kintex UltraScale+ | XCKU5P-1FFVB676I, Vivado part `xcku5p-ffvb676-1-i` |
| PCIe | Eight lanes, Gen2 at 5 GT/s per lane. X0Y0 integrated block, slot lane 0 at GTYE4_CHANNEL_X0Y7 in quad 225, lane 7 at X0Y0 in quad 224. AB7/AB6 receive the 100 MHz differential reference. T19 is active-low PERST#. |
| DDR4 | Schematic MT40A512M16LY-062E. The board manual specifies compatible MIG part MT40A512M16LY-075. Four x16 devices supply the 64-bit data bus. The extra byte lane on the PCB is unused. 4 GiB addressable, no ECC. |
| DDR clock | V23/W23 receive nominal 200 MHz. MIG input and memory periods are 4,998 ps and 833 ps as supported by its clock parameters. The controller uses a 4:1 ratio with 512-bit AXI data. |
| Boot flash | MT25QU512, 1.8 V, 512 Mbit. SPI x4 configuration only. The accelerator never issues flash accesses. |

## Build contract

From a new Vivado 2022.2 project for this part, add the matrix engine and generated `gmp_hil_axi.sv`. Source [board.tcl](board.tcl) once. It creates `ku_bus` with XDMA 4.1, DDR4 2.2, SmartConnect 1.0, reset logic and an inactive interrupt request. It adds the top and XDC, and enables BIN generation. Keep the project, IP cache and output images in a separate build directory.

Use the generator to run synthesis, implementation and timing analysis. A completed implementation can still violate timing. Verify routed setup and hold slack, check DRC and inspect the pin report before loading any image. The project script does not program the card. Programming the boot flash is a separate operation that persists through reset.

The [project script](../../../../tools/cctl_studio/fpga/project.tcl) checks numerical tolerances, RTL replay and source hashes first. On Windows use short paths for both project and temporary files. Use the separate [hardware script](../../../../tools/cctl_studio/fpga/board_io.tcl) for board operations. JTAG uses the `.bit` file. Package the boot image with `write_cfgmem` for SPI x4, 64 MiB at offset 0. The boot device is U2 (QSPI0). Leave QSPI1 untouched. Check PCIe enumeration and DDR4 calibration again after reconfiguration.

**Review clock crossings.** Vivado 2022.2 can flag the scoped clock group in the PCIe IP (TIMING-54). Check both endpoints of each crossing with `report_cdc -details`. The calibration indication entering user logic should be a three-stage CDC-3 synchronizer. The `engine` instance uses one clock. Investigate any unknown user-logic crossing before using the design. Keep IP warnings visible and validate the interface with PCIe transfers, DDR readback, repeated replays and data checks after reset.

## Address and timing contract

| Path | Addressing |
|---|---|
| XDMA user window | PCI ID `10ee:9028`, PF0 BAR0, 1 MiB at AXI address 0. Aligned 32-bit AXI-Lite accesses. BAR1 is the 64 KiB DMA control aperture. |
| H2C/C2H | Device byte offsets `0x00000000` through `0xffffffff` in DDR4, shared with the reader. H2C transfers model data. Use C2H for readback before replay. |
| Local matrix reader | One outstanding aligned 32-bit AXI-Lite read. SmartConnect adapts both masters to the MIG port and crosses clock domains. |
| Accelerator | 125 MHz XDMA user clock, 8 ns per fabric cycle. The 20 kHz control interval corresponds to 6,250 fabric cycles. The clock does not impose a wall-clock replay rate. |

After enumeration, check the HIL identity and calibration status over BAR0. The MIG completion signal traverses a three-stage synchronizer. Wait for calibration before **any** DMA or prefetch. Finish DMA before requesting a load, and keep the image unchanged during prefetch. Reload the DDR image after reset. Report upload, prefetch, replay and readback time separately. An in-core throughput measurement alone does not establish end-to-end speedup.

## Active pins

| Signal | Package pins, bit 0 first |
|---|---|
| `rx_p` | P2 T2 V2 Y2 AB2 AD2 AE4 AF2 |
| `rx_n` | P1 T1 V1 Y1 AB1 AD1 AE3 AF1 |
| `tx_p` | R5 U5 W5 AA5 AC5 AD7 AE9 AF7 |
| `tx_n` | R4 U4 W4 AA4 AC4 AD6 AE8 AF6 |
| `ref_p` | AB7 |
| `ref_n` | AB6 |
| `perst_n` | T19 |
| `memclk_p` | V23 |
| `memclk_n` | W23 |
| `ddr_adr` | N23 P23 P19 R21 P20 N22 R22 Y22 Y23 N19 R23 P21 R20 Y25 P25 V26 U26 |
| `ddr_ba` | R26 R25 |
| `ddr_bg` | P26 |
| `ddr_ck_c` | U24 |
| `ddr_ck_t` | T24 |
| `ddr_cke` | AA25 |
| `ddr_cs_n` | T25 |
| `ddr_dm_n` | A22 C18 H18 G15 G24 L18 E25 L22 |
| `ddr_dq` | C22 B22 C23 B24 E21 D21 A25 A24 A19 B15 B19 C17 B20 A15 A20 B17 E18 D19 D18 F18 F19 D20 G20 G21 H16 G16 G17 H17 E15 C16 D16 D15 H21 J26 H23 J25 H22 H26 H24 G26 L20 J20 M20 K21 J19 J21 M21 K20 F23 D26 D24 B26 E23 B25 D25 C26 M25 J23 M26 K25 K22 J24 K23 K26 |
| `ddr_dqs_c` | B21 A18 E20 E17 F25 L19 C24 L25 |
| `ddr_dqs_t` | C21 A17 F20 E16 F24 M19 D23 L24 |
| `ddr_odt` | U25 |
| `ddr_reset_n` | W26 |
| `ddr_act_n` | P24 |

The [XDC](finc_ku5p.xdc) contains the electrical standards and drive settings. Controller-generated constraints cover the memory clock and PHY. Do not apply the table to another board revision without comparing the routing.
