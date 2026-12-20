# AM2434 非实时闭环 PIL 工程

[English](README.md)

本工程使用 LP-AM243 的 P19 与 PC 直连，运行时只交换 ADC 测量、PWM 调制和诊断帧。仿真拍号以 **20 kHz** 计，固定控制间隔为 **50 µs**。PC 内部 MNA 子步、网络响应时间和片上任务调度均不能改变这个间隔。三核模式在两个独立 R5F 上运行 PV 和 ESS 控制器，单核模式保留相同线协议以便隔离 IPC 误差。两种模式均未连接真实功率级，固件没有配置物理 ePWM 输出。

[套件](../../README_CN.md) · [PC 主机](../cctl/README_CN.md) · [逐拍时序](../../doc/ADC_PWM_CN.md)

## CCS 工程

原地导入本目录的 `GMP_PVESS_AM243X`，取消复制到工作区。与 [LaunchPad 基础工程](../../../../../csp/am243x/launchpad/CCS_CN.md) 共用 XDS110 目标配置和烧录工具。CCS 配置使用 `double`，如需 `float32`，使用下节的 PowerShell 脚本。

| 配置 | 产物及用法 |
|---|---|
| `RAM_Debug` | 用 `load_ram.cjs` 加载 `RAM_Debug/pvess_double.out` |
| `MULTI_RAM_Debug` | 用 `load_multi.cjs` 加载 `MULTI_RAM_Debug/double` 下的协调核、PV 核、ESS 核 |
| `FLASH_Release` | 单核签名镜像 `FLASH_Release/pvess_double.appimage.hs_fs` |
| `MULTI_FLASH_Release` | 三核签名镜像 `MULTI_FLASH_Release/pvess_multi.appimage.hs_fs` |

在本目录执行以下命令可将三核程序下载到 RAM，或预览三核 OSPI 写入计划。两条命令各需先构建对应配置。写入、比对和恢复步骤见 [CCS 指南](../../../../../csp/am243x/launchpad/CCS_CN.md)。

```powershell
& 'C:\ti\ccs2002\ccs\scripting\run.bat' "$PWD\load_multi.cjs" "$PWD\MULTI_RAM_Debug\double"
python -B ..\..\..\..\..\csp\am243x\launchpad\flash.py .\MULTI_FLASH_Release\pvess_multi.appimage.hs_fs --sdk C:\ti\mcu_plus_sdk_am243x_10_01_00_32
```

三核调试配置中，协调核使用 SDK 的 Release 网络库以满足 768 KiB 的内存分区限制。协调核应用 C 代码保留 Debug 配置，控制器 C++ 代码保留 `-O2 -g`，两个工作核各自使用 Debug 库。调试优化后的控制代码时，部分局部变量可能已被优化掉。工程没有放宽核间的地址边界。

## 离线构建

已验证的工具为 TI MCU+ SDK AM243x 10.01.00.32、CCS 20.0.2、TI Arm Clang 4.0.1.LTS、SysConfig 1.21.2、Python 3.13 和 PowerShell。将本目录设为工作目录，使用不带空格的外部输出路径。

```powershell
$out = Join-Path $env:TEMP 'gmp-pvess-am243x'
foreach ($mode in 'double','float32') {
    .\build.ps1 -Precision $mode -OutputRoot $out
    .\build.ps1 -MultiCore -Precision $mode -OutputRoot $out
}
```

`build.ps1` 先在输出目录的 `sdpe_mgr` 中生成公共和目标参数头，再构建并检查 ELF 可加载段，不操作板卡。C++ 控制代码采用 `-mcpu=cortex-r5 -mfloat-abi=hard -mfpu=vfpv3-d16 -mthumb -O2 -ffp-contract=off -fno-exceptions -fno-rtti -std=c++17`。`float32` 版本定义 `PVESS_CENTERED_F32=1`，控制律内部采用中心化单精度状态，线协议、SCR 估计和外围换算沿用公共格式。TI SDK 初始化和外设 C 代码使用对应 SDK 的 Release 规则。`multi_syscfg.py` 从本机 SDK 的 UDP 和 IPC 示例生成三套配置，仅写入本次构建目录。

固件资源、未定义符号和实测时序的离线检查见[独立测试工程](../../../../tb/pgs_pvess/README_CN.md#am243x)。

## 使用 XDS110 加载

先完成 [LP-AM243 接线和开发环境准备](../../../../../csp/am243x/README_CN.md)。目标芯片需要已经具备能完成 SoC 初始化的启动环境。关闭其他占用该调试器的会话。在隔离的直连网络上使用板端 `169.254.243.34/16`、UDP 端口 `5001`。本程序不修改主机网络设置。应用串口为 XDS110 Application/User UART，115200 8N1。

```powershell
$run = 'C:\ti\ccs2002\ccs\scripting\run.bat'
# 单核，从已有网络镜像切换时先清理 CPSW 和 UDMA 的系统状态
& $run "$PWD\load_ram.cjs" "$out\double\pvess_double.out" --system-reset

# 三核，自动先 System Reset，参数为包含三个核目录的文件夹
& $run "$PWD\load_multi.cjs" "$out\multi\double"

# 主机已停发请求，且板上运行的是同一套三核镜像时再读统计
& $run "$PWD\load_multi.cjs" "$out\multi\double" --stats
```

运行示例中的每条加载命令会替换之前的 RAM 镜像。单核加载器省略 `--system-reset` 时仅执行 R5F CPU 复位，适用于已初始化且尚未运行过网络程序的板卡。三核加载器始终先做 System Reset，等待引导完成并重新连接调试器，再按三个互不重叠的内存区间加载 RAM。脚本既不擦除也不写入外部启动 Flash。使用 `float32` 时同步替换目录与文件名。不要混用不同版本的三个核。

在串口核对 CPU 频率、PMCCNTR 校准值和启动消息。三核模式须观察到 `IPC barrier ready`。等待 `waiting at 169.254.243.34:5001` 和 `MAC port 1 link up` 后再发起 PC 测试。单核加载器也支持在镜像路径后使用 `--stats`。查询动作会短暂停核，并依据原有 map 定位符号，只应在实验暂停后使用。

## 目标分工与时序

| 镜像 | R5F | 系统 | MSRAM 区间（含首地址，不含尾地址） | 工作 |
| --- | --- | --- | --- | --- |
| coordinator | SS0-0 | FreeRTOS | `0x70080000–0x70140000` | CPSW、帧序号、重复帧缓存、ADC 解码、IPC 调度及 PWM 调制 |
| pv | SS0-1 | NoRTOS | `0x70140000–0x70180000` | 光伏跟网控制 |
| ess | SS1-0 | NoRTOS | `0x70180000–0x701C0000` | 储能 SCR 估计、切换、阻尼和保护 |
| 共享区 | 以上三核 | MPU | `0x701D0000–0x701E0000` | 非缓存、可共享、禁止执行，前 16 KiB 内使用对齐的请求与应答槽 |

启动时三个核只启用彼此的 IPC Notify。所有核完成注册后通过 `IpcNotify_syncAll` 同步。协调核在专用任务上阻塞接收数据，调用 `pvess_process`，每拍在同一非缓存区写入两套同拍输入并执行内存屏障，再分别发送 IPC 通知。工作核独占各自的完成槽，核对请求序号、精度与拍号后执行控制，写回结果、周期数和序号，完成屏障后通知协调核。协调核只接受两份同序号完成通知。任一核超时或通知发送失败，当前 IPC 会话停止，需重新共同加载三核，避免将未完成的结果用于下一拍。

CPSW 发送使用独占并按 128 字节对齐的缓冲区，发送前显式执行数据缓存写回。TI SDK 此版本的 `lwip_sendto` 使用引用发送路径，不能假设发包时会自动复制全部用户数据。测试保持单一主机和一次一条在途请求。应用层重复请求检查与缓存由 [pil_device.cpp](../../src/pil/pil_device.cpp) 实现。发包内容及接收条件由 [pil_wire.hpp](../../src/pil/pil_wire.hpp) 定义。

## 量测口径

- 协调核在启动时等待 300 ms，随后以 ClockP 的独立计时器对照约 100 ms 的 PMCCNTR 增量。计数与 `SOC_getSelfCpuClk()` 的偏差超过 2% 时禁止启动控制服务。此检查用于排除分频和明显停核异常。示波器校准仍需另行执行。
- 三核模式的 `cycles_p` 和 `cycles_b` 分别由各个工作核在调用 `Node::step` 前后读 PMCCNTR。该区间屏蔽本核 IRQ。单核串行模式的相应区间可能包含抢占。每个工作核还会回传核频并与协调核核频核对。
- 三核 `ipc` 为协调核分发至汇总的周期数减去较长的控制执行区间，包含复制、启动偏差、屏障、通知、抢占等开销。该值不能单独解释为硬件邮箱延时。`total` 包含 ADC 采样换算、分发、计算和 PWM 生成，不含主机网络往返和帧编解码。实测最大值受测试路径约束，不能保证所有路径的执行时间上界。
- 协调核用 FreeRTOS 栈填充信息每 1024 包抽查一次控制任务高水位，两个裸机工作核在加载阶段向各自 24 KiB 的主栈预填哨兵。`--stats` 报告已覆盖的最大深度，包含启动与前台代码，不含独立的异常模式栈。
