# LP-AM243 CPSW UDP echo

This optional board test runs on **R5FSS0-0 under FreeRTOS**. Its purpose is to
verify the path from a PC network adapter through the LaunchPad PHY, CPSW,
UDMA, lwIP and back. It only echoes data. It does not advance a control step
or run a PV/ESS simulation.

## Build a RAM image

The makefile uses the installed MCU+ SDK AM243x 10.01.00.32 project at
`source/networking/enet/core/examples/lwip/enet_cpsw_udpclient/am243x-lp/r5fss0-0_freertos`.
It reads the project's SysConfig input, startup and compiler/linker rules,
and replaces its DHCP/client application with this directory's C files.
Run from a dedicated output directory so generated files stay outside the SDK
and repository. The default Windows paths select CCS 20.0.2, TI Arm Clang
4.0.1.LTS and SysConfig 1.21.2.

From the repository root in PowerShell, run

```powershell
$build = Join-Path $env:TEMP 'am243x_udp_build'
New-Item -ItemType Directory -Force -Path $build | Out-Null
$makefile = (Resolve-Path 'csp/am243x/network/makefile').Path
& 'C:/ti/ccs2002/ccs/utils/bin/gmake.exe' -C $build -j4 -f $makefile
```

Use `PROFILE=debug` for the debug libraries. Override `MCU_PLUS_SDK_PATH`,
`CCS_PATH` and `SYSCFG_PATH` as needed. Use forward slashes and paths without
spaces for make variables. Load `gmp_am243x_net.release.out` on the initialized
R5FSS0-0 target. The build creates no flash image and never starts a debugger.
The R5F vectors and MSRAM contents are volatile.

## Check one cable

1. Connect only P19 to the chosen PC Ethernet adapter. Use a distinct IPv4
   address in `169.254.0.0/16` on that adapter. Leave the board's fixed
   `169.254.243.34` address free. The application uses no gateway or DHCP.
2. Watch UART0 at 115200 8N1. The `UDP echo bound` message means the endpoint
   exists. PHY negotiation is asynchronous. The `MAC port N link up` line
   identifies the active port. The generated LaunchPad board configuration maps
   MAC port 1 to PHY address 3 and MAC port 2 to PHY address 15. Both ports
   share one lwIP interface. CPSW MAC-only mode disables port-to-port switching.
   In the [P19 single-cable test](../launchpad/RESULTS_CN.md) only MAC port 1 came up.
3. Bind a PC UDP socket to the **direct adapter's IPv4 address** and an
   ephemeral port. Send a distinctive binary payload of 1 to 1472 bytes to
   `169.254.243.34:5001`. Verify the source IP, port, length and each byte in the
   reply. Vary the payload on repeat probes to detect stale responses. A link
   light or ping alone cannot verify the UDP path.
4. In CCS, inspect `g_am243x_udp_stats`. The fields are `link_up`, `received`,
   `echoed` and `dropped`. The latter three are wrapping 32-bit counters.
   `echoed` means lwIP accepted the send. Confirm delivery on the PC.
   `dropped` counts callback rejections, allocation failures and send errors.
   Frames discarded before the callback never enter these counters.

The address is fixed for an isolated cable. There is no automatic conflict
resolution. Keep this test off shared networks.

## Integrate a GMP test

Set `EXTRA_DEFINES=-DGMP_CONNECTION_TEST` and supply a C function
`void gmp_connection_start(void)`. Pass additional C basenames via
`EXTRA_SOURCES`, their directories via `EXTRA_SOURCE_DIRS` and include
directories via `EXTRA_INCLUDES`. Each is a space-separated list. Source
basenames must be unique. The hook runs after `Drivers_open`,
`Board_driversOpen` and a successful UDP bind. It runs on the SDK's highest
priority startup task. Return promptly or block on FreeRTOS primitives to
allow the network and PHY tasks to run. UART0 is already open.

For a custom entry point, pass `AM243X_USER_APP=my_app.c` and put its directory
in `EXTRA_SOURCE_DIRS`. Implement `void appMain(void *args)` and call
`am243x_udp_start(address, netmask, port)` once. Zero means the endpoint is
bound. Reset the system after startup failure. Keep the task alive since
returning to the SDK startup routine closes the drivers.

The raw UDP callback runs in the TCP/IP thread. It copies received data to
a TX buffer and releases the RX buffer immediately after the send call.
Future lockstep PIL logic should use bounded queues and a separate task.
Waiting for PC input or executing a controller inside this callback would
hold up the entire network stack.

## Applications with their own UDP service

Call `am243x_netif_start(address, netmask)` instead of `am243x_udp_start` to
initialize the same Ethernet interface without the echo listener. Bind a
socket from an application task and use its own counters. The shared stats
in this mode only report the link. The [PVESS firmware](../../../ctl/suite/pgs_pvess/project/am243x/README_CN.md)
uses this entry. Its build passes `EXTRA_OBJECTS` for C++ objects and, when
using a joint multi-core SysConfig invocation, `AM243X_SYSCFG_STAGED=1` to
reuse the generated board files in the build directory.
