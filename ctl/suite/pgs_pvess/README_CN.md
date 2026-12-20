# 光储双变流器并网控制 · PGS PVESS

[English](README.md)

两台三相变流器通过各自的桥侧电感接入同一 PCC，PCC 接并联电容支路和电网阻抗。PV 使用跟网控制，储能支持跟网与构网双向切换。默认使用两个独立的 800 V 直流源。控制和 PWM 均为 **20 kHz**。

## 选择一个工程

| 任务 | 入口 | 数据接口 |
|---|---|---|
| 本机闭环、非实时 PIL 主机 | [project/cctl](project/cctl/README_CN.md) | PC 求解 LC 电路，发送 ADC 帧，接收下一拍 PWM |
| 构建或加载 AM2434 固件 | [project/am243x](project/am243x/README_CN.md) | 单核串行，或一个协调核和两个独立控制核 |
| 对比进程内与三进程 SIL | [project/simulate](project/simulate/README_CN.md) | 电路与两个控制器直接交换 dq 量，Windows 支持命名管道 |
| 开发回归与模型核验 | [ctl/tb/pgs_pvess](../../tb/pgs_pvess/README_CN.md) | CTest、独立 MNA 核验和 PWM 步长对照 |

从套件根目录选择上表中的子工程构建。主机构建需要 CMake 3.20 及以上、Python 3.10 及以上和 C++17 工具链。首次运行建议先用 CCTL 本地回环，无需连接板卡。示例输出保存在系统临时目录。切换旧版构建路径时请使用新的构建目录。

~~~powershell
$b = Join-Path $env:TEMP 'gmp-pvess-host'
cmake -S project/cctl -B $b -G "Visual Studio 17 2022" -A x64
cmake --build $b --config Release -j 8
ctest --test-dir $b -C Release --output-on-failure
& "$b\Release\pvess_cctl.exe" transport=local audit=1 method=x damp=3 pre=2.5 post=1.85 threshold=2.15 "out=$b\main.csv"
~~~

## 修改与核验

- [src](src) 保存 PV、ESS 控制律、[逐拍入口](src/ctl_main.hpp)和[公共 PVS1 接口](src/pil)。两个 PC 工程共用 [CCTL 电路](project/cctl/hw)和[场景解析](project/cctl/scenario.hpp)。平台相关的采样、调制与处理器接口在各项目的 `xplt` 目录。
- [sdpe_general](sdpe_general/sdpe_requirement.json) 定义共享参数。CCTL 和 AM243x 在各自的 `sdpe_mgr` 中定义平台参数。构建时[生成入口](sdpe_general/generate.py)先处理公共层，再处理目标层，两个头文件仅写入构建目录。校验命令见[回归说明](../../tb/pgs_pvess/README_CN.md#sdpe)。当前配置按 20 kHz、50 Hz 电网验证。
- 两个工程均使用 LC 拓扑。旧批次可以保留 `lc=1`。`lc=0` 和 `clamp=1` 会报错。SIL 与 CCTL 的默认采样和积分设置不同，对照前请先阅读[外设与时序](doc/ADC_PWM_CN.md)。
- 工程直接引用本仓库的 GMP 头文件。AM243x 使用专用 PVS1 UDP 逐拍协议，与通用下载协议分开。构建时需要完整的 GMP 源码树，研究批次与绘图工具另行管理。使用专用协议进行离线验证时，物理 PWM 保持关闭。

[LC 拓扑与方程](doc/LC_CN.md) · [切换、阻尼与保护](doc/CONTROL_CN.md) · [ADC、PWM 与积分步长](doc/ADC_PWM_CN.md)
