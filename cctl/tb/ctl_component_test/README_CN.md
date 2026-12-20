# 控制元件数值测试

[English](README.md)

本工程在主机上对照 [原版 CTL](../../../ctl/component)、[独立单精度 C 库](../../../ctl/component_f) 和
[C++17 模板](../../ctl_component)。使用 CMake 3.20 及以上版本和支持 C11、C++17 的编译器即可。
在当前目录打开 PowerShell，使用 Visual Studio 2022 x64 运行以下命令。

```powershell
$build = Join-Path $env:LOCALAPPDATA 'gmp-build/ctl-component-test'
cmake -S . -B $build -G "Visual Studio 17 2022" -A x64
cmake --build $build --config Release --parallel
ctest --test-dir $build -C Release --output-on-failure -j 4
```

可以按模块族筛选、单独运行 DataLink，或查看 d-q PI 的逐点结果。

```powershell
ctest --test-dir $build -C Release -L digital_power --output-on-failure
ctest --test-dir $build -C Release -L hosted --output-on-failure
ctest --test-dir $build -C Release -R 'dq_pi$' -V
& "$build/Release/bench_component_f.exe" dq_pi --samples
```

调试构建时将构建和测试命令中的 `Release` 同步替换为 `Debug`。运行无需连接开发板或网络。

## 验收方式

47 个便携用例各有 4 项检查，共 188 项。另有一项 GMP DataLink 主机测试、两项独立 C 测试和两项 C++ 对象与算术测试，共 193 项。三种 C 实现分别编译为独立程序，各自与两种精度的 C++ 模板对照。

| CTest 标签 | 检查内容 |
| --- | --- |
| `ctl_float` / `ctl_double` | 原始 CTL 以单精度或双精度构建 |
| `component_f` | 从构建目录中的副本编译独立 C 头文件，C 端不链接原始控制源 |
| `same_float` | 44 个用例，两份单精度 C 记录的名称、顺序和 17 位有效数字输出完全一致 |
| `preset_ulp` | `quad_sensor`、`lvfb` 和 `pmsm_preset` 的历史宏包含双精度字面量。校验同名同序的结果转为 binary32 后相差不超过 1 ULP |
| `hosted` | 原始 C 和两种浮点 C++ 精度接入 GMP DataLink Scope |
| `standalone` | 独立 C 的 [FIR 工作区](standalone_fir.c)与[触发采集、重装和回调](standalone_scope.c) |
| `cpp` | [复数、定点量化、饱和、开方](numeric.cpp)与[双轴 PI、滤波、坐标变换等对象](objects.cpp) |

每个便携用例将三组结果分别与给定参考值比较，再将 C 结果与同精度 C++ 结果逐项比较。
允许误差为 `tol * max(1, abs(reference))`，单精度 `tol = 4e-6`，双精度 `tol = 8e-12`。
误差非有限、结果缺失或序列长度不一致均失败。误差限以每个观测量标明的单位为准。

| 模块族 | 便携用例 | 检查重点 |
| --- | ---: | --- |
| `intrinsic` | 9 | d-q PI、PID、直接型滤波器、插值、斜率限制、保护、LMS 外部存储、1P1Z 和全通响应 |
| `digital_power` | 10 | 参考量交接、跟网使能、功率下垂旁路、构网周角回绕、虚拟阻抗、扰动观察、升压占空比、正弦参考、PFC 实时输入 |
| `motor_control` | 15 | 涵盖 12 个子目录，包含弱磁角度单位、MRAS 激励条件、旋钮定位、离线辨识顺序和控制模式 |
| `dsa` | 3 | 触发超时、双通道可变参数记录和四通道分频记录 |
| `interface` | 3 | 传感器增益、单通道与差分 ADC、DAC 量化 |
| `hardware_preset` | 7 | 每个预设子族各选一例，涵盖 LC 参数、传感器量程、磁链换算、转差率和查表顺序 |

d-q PI 在 20 kHz 下执行 160 拍，按 CTL 先积分再生成指令的时序，检查双轴输出、积分、前馈、
误差、圆形和矩形限幅、零半径、运行中复位与可选输出指针。最后以 `1 + 2^-30` 验证 double
在单精度分辨率以下仍能保留变化。1P1Z 和全通用例记录 128 点单位冲激响应，再从直流到
奈奎斯特频率取 17 点做离散傅里叶变换。

[DataLink 主机用例](hosted/capture.inc) 通过 `xplt.config.h` 禁用 CSP，本地仅提供时钟和临界区钩子。
工程链接实际 GMP DataLink、Scope、服务注册和 CRC 源文件，验证注册与移除、错误尺寸和通道拒绝、
双通道触发、重新布防、隔拍采集、F32/F64 标识、字节数、通道排列和采集计数。

这些代表性验证不覆盖每个导出函数，也不涉及切换稳定性、硬件通信或目标处理器上的定点性能。
`kinematics` 在当前版本没有可测的元件头文件。
全量头文件检查与映射由[元件生成工具](../../../tools/facilities_generator/control_variants)维护。

## 扩充用例

1. 在 `native.c` 和 `templates.cpp` 分别引入公开头文件，将需要的 C 源加入原始 CTL 的 `ctl_sources`。
2. 在对应的 `.inc` 中新增 `BENCH_CASE(name)`，独立计算参考值并用 `POINT` 记录。
3. 在 `vectors.inc` 添加 `DISPATCH(name)`，在 `CMakeLists.txt` 的 `register_family` 中登记同一名称。
4. 重新构建并运行对应模块族及适用的 `same_float` 或 `preset_ulp`，将构建产物保存在仓库外。
