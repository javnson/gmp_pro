# 光储双变流器 LC 开关仿真与非实时 PIL

新实验从 [CCTL 主机工程](project/cctl/README_CN.md) 进入。`pvess_cctl` 默认 LC、20 kHz 控制及 PWM、23 路 ADC16、六路中心对齐 PWM。可本机运行，或通过 [AM2434 三核工程](project/am243x/README_CN.md) 逐拍联调。参见 [ADC 与 PWM 时序](hw/sim/README_CN.md) 和 [独立 PWM 边沿调度](../../../cctl/tb/pwm_edge_schedule_test/README_CN.md)。

## 原三进程 SIL 回归入口

以下默认值仅适用于 `pvess_sil`。

[五种切换方法与对照试验](COMPARE_CN.md) · [故障保护、回切闭锁和扩展参数](PROTECTION_CN.md)

[LC 并网与储能过渡阻尼](LC_CN.md) · 常规过渡阻尼用 `lc=1 damp=3`，叠加故障控制与反向闭锁用 `lc=1 damp=5`。默认运行原 RL 算例，两项均关闭。

这是 50 Hz 平衡三相三线的主机研究例程。PV 和储能独立，直流侧默认各用一只理想 800 V 电压源。400 V 为交流线电压有效值。每台桥使用居中对称两电平 PWM，开关和控制同为 20 kHz。程序不依赖 MATLAB。测试仅覆盖软件仿真，可选 PV 直流动态、PWM 死区近似和量测扰动，不含器件级过流关断或传感器标定。

## 构建和运行

在本目录打开 PowerShell，使用 Visual Studio 2022 x64、CMake 3.20 以上。预生成的 MNA 系数头已包含在例程中。编译、测试和录波应使用仓库外的目录。

~~~powershell
$build = Join-Path $env:TEMP 'pvess-build'
cmake -S . -B $build -G "Visual Studio 17 2022" -A x64 -DBUILD_TESTING=ON
cmake --build $build --config Release --parallel 8
ctest --test-dir $build -C Release --output-on-failure
$sil = Join-Path $build 'Release\pvess_sil.exe'
& $sil ipc=1 pwm=1 lc=1 diag=1 method=x damp=5 pre=2.5 post=1.85 threshold=2.15 "out=$build\lc_main.csv"
& $sil ipc=1 pwm=1 lc=1 diag=1 method=latch damp=3 pre=2.5 post=1.85 threshold=2.15 "out=$build\lc_latch.csv"
python -B tests/extension_regression.py $sil
# 以下命令保留原 RL 基线
& $sil ipc=1 pwm=1 "out=$build\auto.csv"
& $sil ipc=1 pwm=1 mode=fixed a=0 "out=$build\fixed.csv"
& $sil ipc=1 pwm=1 reverse=1 pre=1.6 post=2.5 "out=$build\back.csv"
& $sil ipc=1 pwm=1 low=1 pre=3 "out=$build\low.csv"
python -B tests/campaign.py $sil "$build\cases" --jobs 12
~~~

三个同一版本、同一架构的 exe 需放在同一目录。主程序 pvess_sil 以 ipc=1 启动两个独立的 pvess_pv_ctrl 与 pvess_ess_ctrl，发送一次初始化参数，随后每拍各写一帧采样并读取两份响应，再推进主电路。工作进程的标准输入输出传输二进制定长帧，不能独立用终端输入数值。仿真按样本同步，不保证实际墙钟耗时等于仿真时长。

不带参数默认运行单进程平均桥并写当前目录 waveform.csv。ipc=0 时主程序直接实例化与工作进程相同的控制库，每组独立状态。文件同名会覆盖，请指定新的输出目录并保持目录已存在。Windows 提供三进程模式。批处理在单进程中并行不同工况，禁止在批处理行内使用 ipc=1。

## 参数和对照

| 参数 | 用法 |
|---|---|
| pwm, steps, vdc | pwm=1 启用 PWM。每周期默认 8 等分并额外插入两桥所有边沿。steps=16 可将最大步长缩至 3.125 μs。两只独立直流源使用相同的额定电压参数。 |
| pre, post, event, t, base | SCR 在默认 0.4 s 从 2.5 变至 1.6，记录至 1 s 前一拍。以两机总容量定义，默认 xr=10。电网电势按 base 对应的额定工作点生成，默认 base=post，事件前后电势连续。 |
| mode, a, trigger, duration, reverse | auto 在线触发。fixed 固定权重 a。timed 在 trigger 秒触发。正向默认 0→1，reverse=1 为 1→0，duration 默认 0.2 s，三次 S 曲线。 |
| threshold, hyst, dwell, arm | 默认中心 1.85、半宽 0.10、确认 12 拍，0.15 s 起允许触发。60 拍回归需电网电流边界与均值，激励不足时保持最近估计并清除计数。滞回带内保留计数。自动模式单次锁存。 |
| method, track_hz | x、y 连续融合，gao、latch、track 首拍切换同步律。仅 track 接受备用跟踪频率。latch 可加 damp=3 或 5，按计划权重调度。见 [方法对照](COMPARE_CN.md)。 |
| lc, bc, rc, damp, protect, diag | LC 滤波参数、附加阻尼、储能保护和扩展诊断。damp=5 展开为 damp=3 protect=2。反向请求可能被闭锁，结合 block、fire、a 判断。 |
| floor, nlock, repeat, angle, de | 回切网强门槛、连续有效拍数、三次定时交接间隔、接管相角和内电势偏差。参见 [保护与扩展说明](PROTECTION_CN.md)。 |
| ratio, xr, dual, hdc, dead, bits | PV 与储能容量比、电网 X/R、双环比较、PV 直流储能时间常数、死区（μs）和量测位数。可选，默认保持等容量、原控制器和理想量测。 |
| xb, xp, ib, ip | ESS/PV 串联电抗 0.115、0.05 pu，有功电流 0.60、0.85 pu。正值向网注入。 |
| fb, fp, zb, zp, tb, tp | 电流 PI 比例设计频率 350、375 Hz，零点均 62 Hz，PCC 电压低通时间常数 0.0026、0.0004 s。 |
| imax, rv, xv, linear | 给定电流模限值 1.35 pu，虚拟阻抗 0.10+j0.09 pu。linear=1 将端点导纳线性插值，原路径为 a 乘以 (aR I+X J) 的逆。 |
| low | low=1 采用动态电压 PI 的低频 A 组，默认 post=2.05、threshold=2.28。pre=2.5 时激励不足，不触发。pre=3 用于触发试验。不能叠加 linear=1。 |
| clamp, tones, amp, axis | 仅原 RL 电路可用 clamp=1 将 PCC 接至理想电压源。tones 是逗号分隔的频率列表，amp 为各频点幅值，axis=0 或 1 分别为 d 或 q。诊断注入仅用于扫频。 |
| out, stride, logstart, compact | CSV 路径、每几拍记录一行、记录开始秒数、是否仅记录电路和监测量。 |
| raw, rawstart, rawend | 输出指定区间 A 相逐子步的开关桥电压、中点 PCC 电压、电流端点和时间边界。 |

多线程文件每行一组空格分隔的 key=value，行内文件名不应含空格，行尾可用 # 注释。输出和 raw 路径必须各自唯一。相对路径以当前工作目录为准。

~~~powershell
Set-Content -Encoding ascii -Path "$build\cases.txt" -Value @(
 'out=auto.csv pwm=1',
 'out=detune.csv pwm=1 zp=10',
 'out=linear.csv pwm=1 linear=1'
)
Push-Location $build
& $sil batch=cases.txt jobs=3
Pop-Location
~~~

tests/campaign.py 使用 Python 3.10 或更高，逐字节核对五组独立进程与库内调用。随后可在 cases 目录读取对照、140 组局部扫描及八组权重扫频。脚本的输出目录只用于本次运行。仅运行某一部分可指定 --group event、freq 或 ipc，ipc 需要同一目录已存在 event 对照文件。

## 数据与时序

- t 为边界 k 的秒数。scr 是主电路设定，仅用于复核，未传给 ESS。estimate、excitation、fire、a 是监测值、激励、锁存标志、权重。0 表示未得到首次有效估计。
- vd/vq、bmd/bmq、pmd/pmq 分别为上一周期 PCC 和两侧电流在 50 Hz 公共 dq 坐标的均值。bd/bq、pd/pq 为当前边界电流。peak_b、peak_p 是上一周期各子步末三相绝对值最大值。
- b_ 与 p_ 标记两台控制器。P/Q 取滤波电压与边界电流计算的反馈量，不能直接充当桥臂能量。angle 为角偏差 rad，pll 为频偏 rad/s，speed 为 VSM 频偏 pu。limit 位 0 为电流给定限幅，位 1 为调制指令限幅。ud/uq 在下一周期施加。
- 电路参数变化保留电感电流与 LC 支路电容电压。MPPT、器件开断保护与实际线路开断过程不在模型中。容量比非 1 时，PV 电路电流以储能为基准，peak_p 及 PV 控制器以 PV 为基准。

[电路生成与核验](plant/README_CN.md) · [控制结构与核验](control/README_CN.md)

正序原型的两个可选上游宏与本例控制库独立。上游仅有原配置时只运行默认值探针。若启用 GFL_CURRENT_PI_PARALLEL 或 GFL_DECOUPLE_INJECTION_POSITIVE，编译调用方和上游实现时需保持配置一致，先复核电流方向。
