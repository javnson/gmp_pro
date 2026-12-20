# AM243x Cortex-R5F CSP

[中文使用指南](README_CN.md) · [Physical test results](launchpad/RESULTS_CN.md) · [Network layer](network/README.md)

The LP-AM243 example targets AM2434 R5FSS0-0 with MCU+ SDK 10.01.00.32,
CCS 20.0.2, TI Arm Clang 4.0.1.LTS and SysConfig 1.21.2. It provides two
separate applications. One runs a no-RTOS GPIO latch and UART challenge test.
The other runs the GMP loop and FreeRTOS CPSW/lwIP UDP echo service.

## CCS projects

Import `csp/am243x/launchpad` (GMP_AM243X_LAUNCHPAD) or
`ctl/suite/pgs_pvess/project/am243x` (GMP_PVESS_AM243X) in place.
Leave **Copy projects into workspace** unchecked. Select `RAM_Debug` for
JTAG or `FLASH_Release` to also package a boot image. Prefix either name
with `UART_` for the serial test or `MULTI_` for the three-core PVESS build.
The projects use the same SDK make rules as the command line. Look for
`GMP AM243x build verified` and the active configuration in the build log.

For RAM debugging load the single-core ELF on R5FSS0-0. Use the PVESS
`load_multi.cjs` script with `MULTI_RAM_Debug/double` to start all three cores.
Flash builds need OpenSSL. Build and Debug leave OSPI unchanged.
[flash.py](launchpad/flash.py) previews the signed image by default.
Programming requires LP-AM243 HS-FS, SDK 10.01.00.32, UART boot mode and an
explicit port and action. It replaces the existing bootloader with SBL_OSPI.
See the [CCS and boot guide](launchpad/CCS_CN.md) for commands, verification
and SBL_NULL recovery. The following PowerShell tests use RAM only.

## Bring-up

Follow the [TI launch board setup](https://software-dl.ti.com/mcu-plus-sdk/esd/AM243X/10_01_00_32/exports/docs/api_guide_am243x/EVM_SETUP_PAGE.html).
Power J10 from a suitable 5 V / 3 A USB-C source, connect the XDS110 and use
one cable from P19 to an isolated PC adapter. Start with an initialized SoC
such as one booted with SBL_NULL. Close other debugger and serial sessions.
Check the installed probe firmware before connecting. CCS can update it.

In PowerShell, from this directory, substitute the actual port and interface
index. Use Python 3.10 or later and install pyserial for the UART test.

```powershell
Get-CimInstance Win32_SerialPort | Format-Table DeviceID,Name
Get-NetAdapter -Physical | Format-Table Name,ifIndex,Status
.\launchpad\test.ps1 -Action Build -Test uart
.\launchpad\test.ps1 -Action Run -Test uart -ComPort COM20 -Count 200
.\launchpad\test.ps1 -Action Run -Test udp -SystemReset -InterfaceIndex 26 -Size 128 -Count 10000
.\launchpad\test.ps1 -Action Verify -Test udp -InterfaceIndex 26
```

Build checks the ELF memory layout offline. Run rebuilds the image, resets
the core, replaces its running program, disconnects and checks responses.
Verify only talks to the existing image. A power cycle removes the RAM image.
Use `-SystemReset` on an SBL_NULL board to reset the entire SoC after an Ethernet session.
Build paths must be free of spaces. The defaults place output under
`%TEMP%\gmp_lp_am243`. Override `-OutputRoot`, `-CcsPath` and `-SdkPath` as needed.

UART0 uses the application VCOM at 115200 8N1. The PC checks a random
challenge, board reply counter and advancing clock. The UDP target is
`169.254.243.34/16` on port 5001. The host adapter needs a distinct link-local
IPv4 address with the same mask. The verifier pins its source address, checks
the peer and compares all bytes including a run ID and sequence number.
No network settings are changed. Each successful run prints JSON and
records raw round-trip times in CSV.

## Integration

Select `csp|am243x` using the [source manager configuration](launchpad/gmp_src_mgr/gmp_framework_config.json).
The public include paths in a generated mirror are `gmp_inc` and
`gmp_inc/csp/am243x`. The test makefile uses the repository directly by
default and supports `GMP_MIRROR=<absolute-directory>` for a generated mirror.
Provide the SDK, SysConfig outputs and an application `xplt.config.h`.
The SDK owns pinmux, peripheral instances, driver lifetime and startup.
Call `gmp_base_entry()` after opening the board drivers. Applications with
their own scheduler may use `gmp_base_init()` and `gmp_base_loop()` separately.

The R5 port uses millisecond ClockP ticks and nested local IRQ masking.
GPIO accepts a physical base and pin number. Pass open blocking SDK handles
to UART, I2C and MCSPI, serializing access per handle. For bounded console
output bind the UART via `gmp_am243x_set_console()`. The UART test polls
from the foreground to avoid long TX interrupt service times. The optional
`GMP_AM243X_ENABLE_I2C` and `GMP_AM243X_ENABLE_MCSPI` paths require blocking,
polled SDK HLD instances. I2C uses 7-bit addresses and big-endian registers.
MCSPI uses channel 0, 8-bit words and a nonzero configured timeout within
the caller's budget. Both optional buses have compile and host test coverage
only. The optional network layer is built separately from the basic CSP.
