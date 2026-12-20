# 光储双机独立测试

[English](README.md)

测试对象为 [pgs_pvess](../../suite/pgs_pvess/README_CN.md)。从本目录执行，使用 CMake 3.20、C/C++17 工具链和 Python 3.10 或更新版本。常规回归只需要 Python 标准库，离线运行，不发送板卡请求。

~~~powershell
$b = Join-Path $env:TEMP 'gmp-pvess-tests'
cmake -S . -B $b -G "Visual Studio 17 2022" -A x64
cmake --build $b --config Release -j 8
ctest --test-dir $b -C Release --output-on-failure -j 4
~~~

| 检查 | 位置 |
|---|---|
| GFL 约定、控制器频响、附加阻尼、单双精度交接 | [control](control) |
| dq PI 分步时序、虚拟阻抗及双环限幅回算，float 和 double | [test_dq_pi.cpp](control/test_dq_pi.cpp) |
| LC 电路、ADC、PWM、边沿插步 | [hw](hw) |
| 批次清单、重放输入和输出名冲突 | [trace_paths.py](trace_paths.py) |
| 20 kHz、LC 默认值、旧开关拒绝 | [lc_defaults.py](lc_defaults.py) |
| 并网事件、保护、五种交接方法 | [LC](lc_regression.py) · [保护](extension_regression.py) · [切换](transfer_regression.py) |
| 回环协议、量测与调制、记录和重放 | [pil_smoke.py](pil_smoke.py) |
| Windows 进程内与三进程 CSV 一致性 | [simulate](../../suite/pgs_pvess/project/simulate/CMakeLists.txt) |

## 网表和步长核验

以下扩展核验需要 NumPy 与 SymEngine。网表对比只读检查生成的头文件。`--fine` 增加细网格计算。更改网表后先从 [CCTL 工程](../../suite/pgs_pvess/project/cctl/README_CN.md)重新生成，再重建测试程序。

~~~powershell
python -B ../../suite/pgs_pvess/project/cctl/hw/generate_lc.py --check
python -B hw/validate_lc.py --fine --exe "$b\Release\pvess_lc_test.exe" --out "$b\lc"
cmake --build $b --config Release --target pvess_pwm_benchmark
python -B hw/validate_pwm.py --exe "$b\Release\pvess_pwm_benchmark.exe" --out "$b\pwm"
~~~

## SDPE

CMake 配置和板端 `build.ps1` 调用[同一个生成入口](../../suite/pgs_pvess/sdpe_general/generate.py)。它从当前源码树调用 GMP 的 SDPE 工具，两层分别在独立目录生成。两份输出检查通过后才更新构建目录，避免旧头文件掩盖生成错误。两个主机入口共享 CCTL 平台参数。修改参数 JSON 后重新配置。更改 SDPE 生成器后也请重新配置。

从本目录执行以下 PowerShell 命令可单独检查和生成，不会修改源文件。

~~~powershell
$repo = (Resolve-Path '../../..').Path
$env:GMP_PRO_LOCATION = $repo
$suite = Join-Path $repo 'ctl/suite/pgs_pvess'
$sd = Join-Path $repo 'tools/SDPE_v2/sdpe.py'
$b = Join-Path $env:TEMP 'gmp-pvess-tests'
python -B $sd validate
foreach ($d in 'sdpe_general','project/cctl/sdpe_mgr','project/am243x/sdpe_mgr') {
    python -B $sd inspect-project "$suite/$d/sdpe_requirement.json"
}
foreach ($target in 'cctl','am243x') {
    python -B "$suite/sdpe_general/generate.py" $target "$b/check/$target"
}
~~~

## AM243x

按[板端说明](../../suite/pgs_pvess/project/am243x/README_CN.md)完成离线编译后，从本测试目录执行。若使用其他输出目录，应同步调整 `$out`。脚本使用 TI 工具链中的 `tiarmnm`，可通过 `--nm` 指定路径。

~~~powershell
$out = Join-Path $env:TEMP 'gmp-pvess-am243x'
python -B .\am243x\firmware_audit.py $out
~~~

`firmware_resources.csv` 给出实际链接的各主段大小、RAM 预留、Flash 用量、镜像与 map 摘要。检查范围包括控制器、PIL 编解码与多核分发对象的直接外部符号，覆盖动态内存、异常和软浮点算术辅助函数。它不证明 SDK、网络栈或运行库的全部间接调用都没有动态分配。`.sysmem` 是堆的预留量，`.stack` 是启动程序或裸机前台栈的预留量。FreeRTOS 控制任务的独立 32 KiB 栈已计入 `.bss`。

### 批量复核时序

将同一次实测的 `<key>.csv` 和 `<key>_timing.csv` 文件放在同一目录中。使用下列命令复核每个记录的拍号连续性、与 20 kHz 等间隔的对齐情况，以及片上计时和 PC 往返时延的分布。统计脚本需要 NumPy 1.22 或更高版本。`--mhz` 应与启动实测核频匹配。

```powershell
python -B .\am243x\timing_audit.py "$out\records" --mhz 800 --output "$out\timing_summary.csv"
```

`all` 统计全部采样。`trigger` 取触发标志从 0 变 1 的拍。`transition` 取权重在开区间 (0,1) 且无冻结、无 TVI 的拍。`protected` 取冻结包络为正或 TVI 已动作的拍。这些条件可重叠。汇总按原始样本合并，P99 使用排序后第 `ceil(0.99 × N)` 项。`total_ge_50us` 保留片上控制路径达到或超过 50 µs 的次数。该计数不能用于增加仿真时钟步数。
