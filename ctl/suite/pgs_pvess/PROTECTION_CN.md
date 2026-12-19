# LC 光储并网的故障保护、回切闭锁与扩展工况

[构建与基本参数](README_CN.md) · [LC 拓扑](LC_CN.md) · [五种交接路径](COMPARE_CN.md) · [带通与余量门控](control/DAMPING_CN.md)

这里的保护是 20 kHz 主机 SIL 的储能控制律。PV 仍独立跟网。两台变流器各有电流给定、桥压限幅，只有储能执行过渡阻尼、故障给定、同步恢复和回切闭锁。默认不加这些动作。以下参数均为 `pvess_sil` 的 `key=value` 选项，时间单位为秒，另有标注时除外。每个键只写一次。

## 1　先复测四个事件

按 [README_CN.md](README_CN.md) 完成 Release 构建，在本例目录打开 PowerShell。三个程序需来自同一构建。选择未使用过的文件名，已有同名文件将被覆盖。前两例启动独立 PV 和储能进程，后两例在主程序内调用相同控制库。

~~~powershell
$build = Join-Path $env:TEMP 'pvess-build'
$sil = Join-Path $build 'Release\pvess_sil.exe'
$common = 'lc=1','pwm=1','diag=1','method=x','pre=2.5','post=1.85','threshold=2.15'
& $sil @common ipc=1 damp=5 "out=$build\main.csv"
& $sil @common ipc=1 damp=5 sag=.5 jump=15 fault=.45 clear=.49 t=1.2 "out=$build\fault.csv"
& $sil lc=1 pwm=1 diag=1 method=x damp=5 reverse=1 pre=1.85 post=2.5 threshold=2.15 "out=$build\back.csv"
& $sil lc=1 pwm=1 diag=1 method=x damp=5 reverse=1 pre=2.5 post=1.5 mode=timed trigger=.4034 t=4 "out=$build\lock.csv"
~~~

| CSV | 预期现象（默认参数，Windows x64 Release） |
|---|---|
| `main.csv` | SCR 在 0.4 s 由 2.50 降至 1.85，约 0.40340 s 自动向构网移交，最终 `a=1`。该事件保护未动作，`damp=3` 与 `damp=5` 轨迹相同。 |
| `fault.csv` | 0.45–0.49 s 戴维南源暂降至原幅值的 50%，相角增加 15°，清除时两项恢复。0.4 s 起 `peak_b` 约 1.07584 pu，`peak_p` 约 1.01851 pu。 |
| `back.csv` | 反向自动回切，约 0.40325 s 放行，最终 `a=0`。 |
| `lock.csv` | 定时请求回切到 SCR 1.50，未放行。末拍 `block=1, fire=0, a=1`，保持构网。 |

事件时刻和峰值用于核对本算例。`pre`、`post` 改变电网阻抗，`base` 默认等于 `post`，确定源电势。`threshold` 用于自动触发，`floor` 单独限制目标为 GFL 的移交。`sag` 表示保留幅值比例，`jump` 为角度（度），作用区间为 $[\mathrm{fault},\mathrm{clear})$。PCC 实测电压受网络动态影响。

## 2　选择阻尼和保护

| 选项 | 默认 | 行为 |
|---|---|---|
| `lc`、`pwm`、`diag` | 均 0 | 分别选用 LC 电路、显式开关、扩展诊断。`lc=1` 禁用 `clamp=1`。 |
| `damp` | 0 | 0 关闭，1 常开，2 对称窗，3 计划窗加余量门控，4 仅计划窗，5 为组合简写。 |
| `protect` | 0 | 1 在越线时冻结带通，恢复时逐步降低故障权重。2 再启用故障给定、暂态虚拟阻抗（TVI）、同步恢复和反向闭锁。非零要求 `lc=1 low=0`。 |
| `damp=5` | 隐含 `protect=2` | 等价于 `damp=3 protect=2`。显式配 0 或 1 会报错。直接调用 C++ 时用 `Params.damp=3` 和 `Params.protect=2`，控制库不接受内部模式 5。 |

`method=x` 和 `method=y` 可配全部阻尼模式。`method=latch` 接受 `damp=0`、`damp=3` 和符合上表的 `damp=5`。`method=gao`、`method=track` 只接受 `damp=0`。五条路径均可单独用 `protect=2` 做同保护条件对照。`low=1` 禁用非零阻尼和保护。`method` 不能与 `linear=1` 或 `low=1` 组合。直接移交 G、L、T 只接受 `mode=auto` 或 `mode=timed`。

**建议的逐项对照。** 对同一故障分别设置 `damp=0`、`damp=4`、`damp=3`、`damp=3 protect=1`、`damp=5`。进一步用 `damp=5 kr=0` 单独关闭 TVI，`damp=5 transient=0` 关闭电压快慢差项，`damp=5 arrest=0` 关闭同步修正。`damp=5 support=0 arrest=0` 仍保留冻结、TVI 和回切闭锁。`damp=0 protect=2` 保留保护而无带通支路。不要将不同保护配置之间的峰值差全部归到阻尼增益。

## 3　逐拍信号和参数

### 快速检测与恢复

检测器以前一载波周期平均 PCC 电压 $\bar v$ 与本拍边界储能桥流 $i_B$ 为输入。若 $\|\bar v\|<v_{\rm trip}$ 或 $\|i_B\|>i_{\rm trip}$，重新装入 $\lceil t_{\rm rec}/T\rceil$ 拍计数，$T=50$ μs。保持期间 $\beta=1$，带通状态清零、附加给定为零。保持结束后每拍以 $T/t_{\rm ramp}$ 递减 $\beta$ 至零，恢复滤波与注入。交接计划和物理角继续推进。

| 参数 | 默认 | 命令行范围及作用 |
|---|---|---|
| `vtrip`、`itrip` | 0.82、1.12 | 0.1–0.99、0.1–5 pu。检测未经过控制器慢速测压滤波器的电压和电流矢量模。 |
| `rec`、`ramp` | 0.010、0.015 | 50 μs–1 s、50 μs–0.2 s。保持时间包含动作拍，反复越限会延长保持。 |

### 电流、同步与桥压

在本地 $dq$ 中先合成基础给定 $r_0$。L 在锁存并释放偏差后得到 $r_0$。阻尼窗口按计划构网权重 `a` 调度，余量 $m=I_{\max}-\|r_0\|$。开启保护后，正常支路门控还要乘 $1-\beta$。记经过支路限幅后的注入为 $\Delta r$。仅当 `protect=2` 时，故障给定参与混合。定义 $d_v=[1-\|h\|]_+$、$e=k_tR(-\theta)(h-\bar v)$，其中 $h$ 为滤波电压。$\operatorname{sat}_L$ 为标量双向限幅，$\Pi_L$ 为半径 $L$ 的矢量圆限幅。

$$
L=\min(I_{\max},I_{\rm fault}),\quad
r_q^f=\operatorname{sat}_L(e_q-k_qd_v),\qquad
r_d^f=\operatorname{sat}_{\sqrt{L^2-(r_q^f)^2}}\left[I_B(1-k_cd_v)+e_d\right].
$$

$$
\lambda=\beta\,\mathrm{support},\qquad
r^*=\Pi_{I_{\max}}\left[(1-\lambda)(r_0+\Delta r)+\lambda r^f\right].
$$

电流 PI、前馈和解耦给出公共系 $u_0$。`protect=2` 独立计算 $R_t=\min(0.55,k_r[\|i_B\|-I_{\rm TVI}]_+)$。先减去 $R_t i_B$，再做电压圆限幅并回算电流 PI。TVI 可早于冻结动作。指令下一周期施加。

| 参数 | 默认 | 命令行范围及作用 |
|---|---|---|
| `ifault`、`support` | 1.05、1 | 0.1–2 pu、0–1。故障无功优先支路的模上限和混合系数。 |
| `transient`、`curtail`、`qgain` | 1.5、1、1.5 | 0–4、0–1、0–6。对应 $k_t,k_c,k_q$。`qgain` 只用于故障无功给定。 |
| `tvi`、`kr` | 1.05、1.8 | 0.1–3 pu、0–5。TVI 电流起点和电阻斜率。`kr=0` 关闭电阻。 |
| `arrest`、`align` | 1、80 | 0–1、0–200。以 $\beta\,\mathrm{arrest}$ 在常规角速度和 $\mathrm{align}\,v_q^{\rm loc}$（rad/s）之间混合，同权重将 VSM 加速度换成 $-200\omega$，对更新后的 PLL 积分施加 $100$ s$^{-1}$ 泄放。`align=0` 仍有转速与 PLL 修正。 |

### 回切放行与重复请求

- `protect=2` 对所有反向请求检查 60 拍滑窗回归。激励 `excitation` 大于 0.025 且估计电抗处于 (0.025, 1) pu 才有效。估计 SCR 必须连续 `nlock` 拍**严格大于** `floor`。无效拍或不达标即清零单独的确认计数，显示的 `estimate` 仍可能保留上次有效值。确认在请求前即可积累。
- 自动请求仍需经过 `arm`、`threshold`、`hyst` 和 `dwell`。定时请求到时也检查闭锁。`block=1` 表示当拍有未获准请求。单次仿真未放行时保持构网，继续评估。放行后不在途中撤销。固定权重 `mode=fixed` 不发起请求。
- `repeat` 用于三次定时请求的机理试验。以 `reverse` 定义第一次方向，后两次依次反向、同向。请求时刻按 `trigger` 起算，电网按 `event` 起算，以同一间隔按 `pre → post → pre → post` 改变。源电势始终按同一 `base` 构造。重装按计划时刻计时，若叠加闭锁导致迟发或漏发，须逐次检查 `fire`、`rev`、`a`，不能假设上一次已完成或时间表会随实际放行顺延。

| 参数 | 默认 | 命令行范围及作用 |
|---|---|---|
| `floor`、`nlock` | 1.80、12 | 0.1–10、整数 1–10000 拍。反向放行门槛和有效连续拍数。 |
| `repeat` | 0 | 0–10 s，换算为最近整数拍。非零拍数要求 `mode=timed`、触发时刻不早于电网事件、间隔严格大于 `duration` 加一拍。应给 `t` 留出第三次释放和恢复时间。 |
| `angle`、`de` | 0、0 | −60° 至 +60°、−0.2 至 +0.2 pu。每次 `fire` 上升沿给储能相对角和内电势各加一次偏差，同时调整无功滤波状态。角度在命令行以度输入，控制库用弧度。局部给定连续时，公共系矢量仍可能跳变。 |

闭锁使用网侧电流的边界值与上周期均值及 PCC 电压，假设已知电网 X/R。它由 [调度器](sil/node.hpp) 执行，单独调用 `ESS::step` 不包含网强估计、计数或放行决策。门槛 1.80 只用于该配置，实际 SCR 恰为门槛时仍可能因估计偏差放行。

## 4　扩展电路与控制对照

继续使用第 1 节的 PowerShell 变量。

~~~powershell
& $sil lc=1 pwm=1 diag=1 method=latch damp=3 mode=timed pre=2.5 post=1.85 trigger=.4034 repeat=.6 t=2.5 angle=5 de=.03 "out=$build\cycle.csv"
& $sil @common damp=3 dual=1 kv=2 kiv=3200 "out=$build\dual.csv"
& $sil @common damp=3 ratio=2 "out=$build\capacity.csv"
& $sil @common damp=3 hdc=.025 fdc=15 "out=$build\dc.csv"
& $sil @common damp=3 dead=1.5 bits=12 "out=$build\adc.csv"
& $sil @common damp=3 xr=3 ib=-.6 "out=$build\charging.csv"
~~~

| 参数 | 默认 | 命令行范围及模型 |
|---|---|---|
| `dual` | 0 | 1、2 均改为储能电压外 PI 加电流内 PI。要求 `lc=1 low=0 linear=0` 及默认或显式 `method=x`。模式 1 的虚拟电抗为 $(5-4a)X_v$，模式 2 固定 $X_v$。两者均按 $a$ 释放外环输出。 |
| `kv`、`kiv`、`fx` | 0.5、754、3 | 仅 `dual=1/2` 接受。范围为 0.001–50、0.001–50000、0.01–200 Hz。外环比例、积分、待机泄放频率。控制器需额外读取电容边界电压，$1+jB_CR_C$ 仅在基频校正串阻。 |
| `ratio` | 1 | 0.2–5，PV 与 ESS 容量比 $r=S_P/S_B$。非 1 需 LC。电路使用 ESS 基准，PV 电流给定及其控制器用 PV 自身基准，PV 串联阻抗折算为 $(0.01+jX_P)/r$。 |
| `bc`、`rc` | $0.03(1+r)$、$0.20/(1+r)$ | 仅 LC 接受，两机并联合计电纳 0.001–1 pu、等效串阻 0–2 pu。显式值覆盖随容量比变化的默认值。 |
| `xr` | 10 | 1–100。电路及辨识器共用 X/R，按 ESS 基准 $\lvert Z_g\rvert=1/[(1+r)\,\mathrm{SCR}]$。SCR 按合计容量。 |
| `hdc`、`fdc` | 0、15 | 0 或 0.005–1 s、1–100 Hz。正 `hdc` 需 LC，表示 PV 额定直流储能除以自身容量。高频方案用 `fdc` 配置 PV 直流电压 PI。 |
| `dead` | 0 | 0–5 **μs**，非零需 `pwm=1`。按载波起点三相电流极性逐桥延迟对应开关边沿，周期内保持极性。 |
| `bits` | 0 | 0 或整数 8–24。两机桥流和 PCC 电压各 $dq$ 分量在 $[-2,2-\Delta]$ 饱和后按 $\Delta=4/2^{\mathrm{bits}}$ 四舍五入。未量化网侧电流和电容电压。 |
| `noise`、`seed` | 0、42 | 0–0.1 pu、整数 0–2147483647。仅在储能 PCC 两轴电压上加独立高斯噪声，再量化。 |

`hdc>0` 时，PV 侧恒功率输入为 $I_P+0.01 I_P^2$，按 $v_{{dc},k+1}^2=v_{{dc},k}^2+T(P_{\rm in}-P_{\rm bridge})/\mathrm{hdc}$ 更新。能量非正时终止。`pwm=1` 下更新后的母线参与占空比及开关电平计算，电压指令上限仍按额定母线取值。平均桥直接施加给定。`low=1` 走独立控制分支，未接入此 PV 电压 PI。复测直流影响请用 `lc=1 pwm=1 low=0`。储能侧直流源固定。双环、直流动态和保护逻辑增加了状态或改变了控制律，基础平滑区的 32 维模型不直接覆盖这些配置。

## 5　核查记录与证据边界

`diag=1` 在原 CSV 右侧追加以下列。检查保护时建议保留 `compact=0 stride=1`，并显式选择 `method`。

| 列 | 判读 |
|---|---|
| `block`、`rev` | 请求被闭锁的当拍标志、当前计划方向（1 为向 GFL）。`fire` 在本次释放期间保持为 1，统计事件需找上升沿。 |
| `frozen`、`tvi` | 连续故障权重 $\beta$、实际 TVI 电阻。命令行 `tvi` 是电流起点。`frozen=1` 时 `bp`、`add_d`、`add_q` 均为零，恢复段 $0<\beta<1$。 |
| `b_pre`、`p_pre` | 高频控制器最终电流圆限幅前的给定模，含适用的阻尼和故障混合。与限幅后的 `b_rd,b_rq`、`p_rd,p_rq` 及 `b_limit,p_limit` 对读。低频支路未填这两列。 |
| `bp` | 两轴带通输出模，处于窗口、门控和支路限幅之前。窗口关闭时仍可非零。 |
| `vdc_p`、`dc_power` | PV 直流电压 pu 和上一周期交流桥口平均有功 pu，均按 PV 自身基准。 |

- `t` 指当前边界。`peak_b` 和 `peak_p` 是上一周期各积分子区间末的三相最大绝对值，各用自身容量基准。`pd,pq,pmd,pmq` 与 `raw` 的 PV 电流用电路基准，比较 PV 控制器量时除以 `ratio`。主录波的 `vd,vq`、桥流是电路输出，不含控制器输入端的噪声或量化误差。
- 显式 `method` 的 `raw` 与 `corr` 两组分量相加得到 $r_0$。`add_d,add_q` 为局部坐标附加电流，尚未经故障混合与总限幅。故障支路动作时不能直接把三组量相加当作实际参考。
- [扩展回归](tests/extension_regression.py) 检查典型故障、冻结、正常轨迹一致性、反向闭锁、锁存三次触发、部分电路选项和非法组合。Windows 下还对部分用例逐字节比较同进程与三进程输出。构建时找到 Python 后可执行下列命令。

~~~powershell
ctest --test-dir $build -C Release -R 'pvess_(extension_event|transfer_event|inv_handover_)' --output-on-failure
python -B tests/extension_regression.py $sil
~~~

这些测试不覆盖全部参数组合。单次限幅约束的是指令，实际相电流仍受延迟、网络和开关过程影响。这里没有器件级过流关断、热模型、传感器标定、MPPT 或实时硬件时序证明。死区和量化仅为参数扰动试验，浮点 C 接口通过测试也不能替代整机单精度闭环与硬件验证。
