# LP-AM243 的 CCS 工程、RAM 调试与 OSPI 烧录

日常调试选 `RAM_Debug`。PVESS 同时运行协调核、光伏核和储能核时选 `MULTI_RAM_Debug`。如需上电自启，选对应的 `FLASH_Release` 配置，构建后单独执行烧录。**切换配置、Build、Debug 和 JTAG 加载都不会改写 OSPI Flash。**

## 在 CCS 中导入

1. 选用 Windows 版 CCS 20.0.2、TI Arm Clang 4.0.1.LTS、MCU+ SDK AM243x 10.01.00.32、SysConfig 1.21.2。确保 CCS 发现了 SDK，终端与 IDE 都能运行 `python`（验证版本 3.13，最低 3.10）。仓库和 TI 工具路径须无空格。SysConfig 默认位于 SDK 同级的 `sysconfig_1.21.2`，可用 `SYSCFG_PATH` 指定。
2. 在 CCS 的 **Import Projects** 中选取下表的工程目录。取消 **Copy projects into workspace**，保留工程对仓库中源码、控制库和目标配置的相对引用。两个工程可以分别导入。
3. 在项目的 **Build Configurations / Set Active** 中选定配置，执行 **Build Project**。控制台最后须有 `GMP AM243x build verified` 和所选配置名。若缺少标记，向上查找 gmake 和 Python 错误。CCS 命令行的返回值和错误计数可能漏报嵌套构建失败。
4. 每个配置在工程下的同名子目录生成 `.out`、`.map` 和中间文件。Clean 仅清理由构建器标记的对应配置目录。请将手工文件保存在配置目录外。CCS 和命令行共用 TI gmake 规则，编译选项见各自的 `makefile`，控制器参数由 SDPE 在构建目录生成。

| 工程和导入目录（相对 GMP 根目录） | 用途 | RAM 配置 | Flash 配置 | Flash 配置目录下的 HS-FS 文件 |
|---|---|---|---|---|
| `GMP_AM243X_LAUNCHPAD` · `csp/am243x/launchpad` | P19 UDP 回显 | `RAM_Debug` | `FLASH_Release` | `gmp_am243x_udp.release.appimage.hs_fs` |
| 同上 | GPIO 自检和串口应答 | `UART_RAM_Debug` | `UART_FLASH_Release` | `gmp_am243x_uart.release.appimage.hs_fs` |
| `GMP_PVESS_AM243X` · `ctl/suite/pgs_pvess/project/am243x` | PV/ESS 单核 | `RAM_Debug` | `FLASH_Release` | `pvess_double.appimage.hs_fs` |
| 同上 | PV/ESS 三核 | `MULTI_RAM_Debug` | `MULTI_FLASH_Release` | `pvess_multi.appimage.hs_fs` |

## RAM 调试

按 [TI 板卡准备说明](https://software-dl.ti.com/mcu-plus-sdk/esd/AM243X/10_01_00_32/exports/docs/api_guide_am243x/EVM_SETUP_PAGE.html) 连接 LP-AM243、J10 供电及 XDS110。网络测试再接 P19。使用已由 SBL_NULL 完成初始化的芯片。单核可在 CCS 中以 [LP_AM243.ccxml](targetConfigs/LP_AM243.ccxml) 连接 `MAIN_Cortex_R5_0_0`，通过 **Load Program** 选择当前配置的 `.out`，再设断点或运行。参见 [TI CCS 加载指南](https://software-dl.ti.com/mcu-plus-sdk/esd/AM243X/10_01_00_32/exports/docs/api_guide_am243x/CCS_LAUNCH_PAGE.html)。

也可以关闭占用 XDS110 的调试会话，用 CCS 脚本运行。PowerShell 中先设置路径。若未设置 `GMP_PRO_LOCATION`，将 `$root` 改为实际仓库根目录。

```powershell
$root = $env:GMP_PRO_LOCATION
$lp   = Join-Path $root 'csp/am243x/launchpad'
$am   = Join-Path $root 'ctl/suite/pgs_pvess/project/am243x'
$run  = 'C:\ti\ccs2002\ccs\scripting\run.bat'
$sdk  = 'C:\ti\mcu_plus_sdk_am243x_10_01_00_32'
```

以下四条命令按用途**任选一条**。每次 System Reset 会中止当前应用并重新初始化整个芯片，适用于从一个网络程序切换到另一个网络程序。

```powershell
& $run "$lp/load_ram.cjs" "$lp/RAM_Debug/gmp_am243x_udp.debug.out" --system-reset
& $run "$lp/load_ram.cjs" "$lp/UART_RAM_Debug/gmp_am243x_uart.debug.out" --system-reset
& $run "$am/load_ram.cjs" "$am/RAM_Debug/pvess_double.out" --system-reset
& $run "$am/load_multi.cjs" "$am/MULTI_RAM_Debug/double"
```

三核需要同时加载 `double/coordinator`、`double/pv`、`double/ess` 下的三个 ELF。仅加载协调核会在 IPC 同步阶段等待。三核脚本按核检查地址、复位、下载并启动。待串口出现 `IPC barrier ready`、服务地址和端口链路正常后启动 [PVESS 主机](../../../ctl/suite/pgs_pvess/project/cctl/README_CN.md)。回显和串口测试的主机命令见 [CSP 指南](../README_CN.md)。

## 生成和预检 Flash 镜像

本工程采用 [TI UART UniFlash 流程](https://software-dl.ti.com/mcu-plus-sdk/esd/AM243X/10_01_00_32/exports/docs/api_guide_am243x/TOOLS_FLASH.html)。Flash 配置仍将代码链接到片上 RAM。构建器调用 TI 的 elf2rprc、xipGen、multicoreImageGen 及开发签名脚本，生成 `.appimage` 和 `.appimage.hs_fs`。启动时 SBL_OSPI 从 Flash 读入应用再交给 R5F 执行。工程未启用 XIP。可先用同一配置的 `.out` 通过 JTAG 试跑。

签名需要 OpenSSL，脚本会尝试定位 Git for Windows 自带版本。预检使用 Python 的 `cryptography`，实机操作还需要 `pyserial`、`xmodem`、`tqdm` 和 `pyelftools`。只对 **LP-AM243、HS-FS、MCU+ SDK 10.01.00.32** 提供以下烧录流程。脚本核对 LP 版引导文件摘要、开发签名、负载、核号和分区。板卡型号与安全类型仍要在实物上确认。不得把 EVM、HS-SE 或其他版本的引导文件混用。

以下示例预览三核应用。替换 `$image` 即可选择表中其他应用。预览无需连接板卡。

```powershell
$image = "$am/MULTI_FLASH_Release/pvess_multi.appimage.hs_fs"
python -B "$lp/flash.py" "$image" --sdk "$sdk"
```

## 明确执行写入、比对或恢复

**只有确认要替换当前引导程序时才执行 program。** 先备份需要保留的 Flash 内容，关闭串口终端及调试器。按 [TI 的 LP-AM243 拨码图](https://software-dl.ti.com/mcu-plus-sdk/esd/AM243X/10_01_00_32/exports/docs/api_guide_am243x/EVM_SETUP_PAGE.html) 在断电时将 SW4 置于 UART BOOT，再重新上电。确认 XDS110 Application/User UART 端口，示例中的 COM20 仅代表本次枚举。执行任意一次新的实机命令前都要重新进入 UART BOOT 等待状态。

```powershell
Get-CimInstance Win32_SerialPort | Format-Table DeviceID,Name
$port = 'COM20'
```

**写入并比对**。脚本向 RAM 发送 writer，写入 PHY 调谐数据，在 `0x80000` 写入并比对应用，再于 `0x0` 写入并比对 SBL_OSPI。应用比对失败会中止后续引导程序写入。写入期间不要断电。完成后断电，将 SW4 设为 OSPI BOOT 并重新上电，脱离 JTAG 检查串口和通信，三核还需确认 IPC 同步。

```powershell
python -B "$lp/flash.py" "$image" --sdk "$sdk" --action program --port "$port"
```

**仅比对已写入的应用及 SBL_OSPI**。此命令会重新加载 RAM writer，要求板卡已重新进入 UART BOOT。

```powershell
python -B "$lp/flash.py" "$image" --sdk "$sdk" --action verify --port "$port"
```

**恢复调试用引导程序**。在 UART BOOT 下执行下列命令，在 `0x0` 写回并比对 SDK 的 SBL_NULL。它保留应用分区内容，不恢复过去的自定义 Flash 数据。完成后断电切到 OSPI BOOT 并上电，恢复前述 RAM 调试流程。

```powershell
python -B "$lp/flash.py" --sdk "$sdk" --action restore --port "$port"
```

当前验收覆盖 CCS 构建、XDS110 实板 RAM 加载、通信、镜像结构及烧录流程的离线测试。实际 OSPI 擦写、板端比对和断电自启有待实机验证。[查看实测记录](RESULTS_CN.md)。
