# TI AM243x Cortex-R5F 支持包

[English](README.md) · [LP-AM243 实测记录](launchpad/RESULTS_CN.md) · [网络实现](network/README.md)

本包面向 LP-AM243 的 AM2434，首个测试工程使用 R5FSS0-0。GMP 负责运行时与外设接口，TI MCU+ SDK 提供芯片初始化、板级驱动、引脚复用、链接布局和可选网络协议栈。裸机串口测试和 FreeRTOS 网络测试是两套独立的应用，同一时刻运行其中一套。

## 在 CCS 中选择运行方式

按照 [CCS 导入、RAM 调试与 OSPI 烧录指南](launchpad/CCS_CN.md) 原地导入 `launchpad` 目录的 `GMP_AM243X_LAUNCHPAD` 工程。P19 回显使用 `RAM_Debug` 或 `FLASH_Release`，串口自检使用 `UART_RAM_Debug` 或 `UART_FLASH_Release`。Build 仅生成并检查产物。OSPI 写入需单独调用 [flash.py](launchpad/flash.py)，默认仅预览。三核控制应用请导入 [GMP_PVESS_AM243X](../../ctl/suite/pgs_pvess/project/am243x/README_CN.md)。

下面的 PowerShell 测试入口独立于 CCS 工作区，只构建和加载 RAM 程序。

## 在 Windows 上复测

本机验证环境为 MCU+ SDK AM243x 10.01.00.32、CCS 20.0.2、TI Arm Clang 4.0.1.LTS、SysConfig 1.21.2、Python 3.13。串口测试需要 pyserial 3.5，UDP 测试仅使用 Python 标准库。构建脚本使用 TI 自带的 gmake。默认安装路径在 [test.ps1](launchpad/test.ps1) 中，允许用 `-CcsPath`、`-SdkPath`、`-OutputRoot` 覆盖。构建路径不能含空格。

1. 按 [TI 供电与调试指南](https://software-dl.ti.com/mcu-plus-sdk/esd/AM243X/10_01_00_32/exports/docs/api_guide_am243x/EVM_SETUP_PAGE.html) 为 J10 提供支持 5 V / 3 A 的 USB-C 电源，确认绿灯亮、LD9 不常亮。连接板载 XDS110 和 P19 直连网线。将另一只 RJ45 留空。
2. 使用已完成 SoC 初始化、允许 JTAG 调试的启动环境，例如预装的 SBL_NULL。DEV BOOT 模式需先按 TI 指引运行匹配器件的初始化脚本。单核程序运行在 R5FSS0-0。默认仅复位该核，添加 `-SystemReset` 时会复位整个芯片。
3. 关闭占用 XDS110 的 CCS 调试会话和串口终端。第一次连接前核对 CCS 与探针固件版本，工具可能更新板载 XDS110。下列示例中的 COM20 和接口号 26 来自一次测试，复测时以本机枚举为准。

```powershell
Set-Location (Join-Path $env:GMP_PRO_LOCATION 'csp/am243x/launchpad')
Get-CimInstance Win32_SerialPort | Format-Table DeviceID,Name
Get-NetAdapter -Physical | Format-Table Name,ifIndex,Status,LinkSpeed
Get-NetIPAddress -InterfaceIndex 26 -AddressFamily IPv4

# 只编译、链接并核对 ELF 加载区间
.\test.ps1 -Action Build -Test uart
.\test.ps1 -Action Build -Test udp

# 分别构建、复位该核、加载 RAM、运行并校验
.\test.ps1 -Action Run -Test uart -ComPort COM20 -Count 200
.\test.ps1 -Action Run -Test udp -SystemReset -InterfaceIndex 26 -Size 128 -Count 10000

# 板上已经运行 UDP 固件时只发测试包
.\test.ps1 -Action Verify -Test udp -InterfaceIndex 26 -Count 100
```

`Run` 会替换当前核的 RAM 程序。加载前会核对 ELF 可装载段的地址，允许 64 字节向量表和本工程使用的 MSRAM 区间。板卡重启后需重新加载。若从运行中的网络工程重复加载时驱动初始化失败，请重新上电完成 SoC 初始化后再试。`Verify` 不复位处理器，适合重复测量。脚本不会配置网卡、路由、共享上网或防火墙。输出默认位于 `%TEMP%\gmp_lp_am243\<uart 或 udp>`，每轮测量独立保存 CSV。

**串口**使用 XDS110 Application/User UART，115200 8N1。程序先通过板载 LED 的输出锁存器自检，再接受 `GMP? 0123abcd` 加 LF。应答含 `GMP!`、同一请求码、连续计数和毫秒时间。测试程序对异常和超长帧丢弃至下一个 LF。串口在前台轮询，避免连续发送时 TI 驱动在发送中断内等待移位寄存器清空而影响系统节拍。

**网络**使用 CPSW、UDMA、lwIP 和独立直连地址 `169.254.243.34/16`，UDP 端口 `5001`。电脑的指定物理网卡需要一个不同的 `169.254.x.x/16` 地址。脚本通过指定网卡的源地址通信。每次只允许一条请求在途，逐字节核对返回数据，超时或数据不一致即失败。`-Size` 为 16 到 1472 字节，包含 16 字节标识、随机批次号和序号组成的头部。网络固件用 UART0 输出启动信息，串口应答协议仅在裸机固件上运行。

## 接入其他 GMP 工程

- 源码管理器选择 `csp|am243x`，可复用 [最小配置](launchpad/gmp_src_mgr/gmp_framework_config.json)。同步后的包含目录为 `gmp_inc` 和 `gmp_inc/csp/am243x`。默认测试直接使用仓库源码，也可向 gmake 传 `GMP_MIRROR=同步目录绝对路径` 使用镜像。网络工程在应用层另外引入，可独立于基础 CSP 选择。
- 工程提供自己的 `xplt.config.h`，添加 SDK 和 SysConfig 生成目录。示例关闭 CTL，保留完整的 GMP 运行时。`GMP_ARCH_ARM_R` 由编译目标识别，默认 `time_gt` 为 32 位。不要同时选择其他 CSP。
- 先依次执行 `System_init`、`Board_init`、`Drivers_open` 和 `Board_driversOpen`，再调用 `gmp_base_entry()`。已有主循环可拆成一次 `gmp_base_init()` 和周期性 `gmp_base_loop()`。应用提供 `setup_peripheral`、`init` 和 `mainloop`。在 FreeRTOS 任务中应主动阻塞或让出处理器。
- `gmp_base_get_system_tick()` 返回 ClockP 毫秒值。临界区保存并恢复本核 IRQ 状态，支持嵌套。跨核共享数据需独立同步。看门狗启用时需由应用提供实际喂狗实现。
- GPIO 句柄是 `gmp_am243x_gpio_t` 的指针，成员为 SysConfig 物理基地址和实例内引脚号。UART 句柄使用打开的 `gUartHandle[]`，支持阻塞轮询或阻塞中断。通过 `gmp_am243x_set_console()` 绑定格式化输出。限任务上下文，避免多个任务或日志模块同时操作同一句柄。
- `GMP_AM243X_ENABLE_I2C` 启用阻塞轮询 I²C。使用 7 位设备地址，寄存器地址和值按高字节优先编码，单次存储区写入上限 256 字节，读取上限 65535 字节。`GMP_AM243X_ENABLE_MCSPI` 启用阻塞轮询 MCSPI，通道 0、8 位帧。SysConfig 预设的传输超时必须非零且不超过调用方上限。两类总线均需应用生成对应 HLD 实例。
- [网络目录](network/README.md) 提供单独的回显测试入口和初始化函数。收包回调运行于 lwIP TCP/IP 线程。回显应用只检查传输。实际 PV 和 ESS 控制器、ADC 码与 PWM 调制值的逐拍交换由 [PVESS PIL 工程](../../ctl/suite/pgs_pvess/project/am243x/README_CN.md) 实现。
