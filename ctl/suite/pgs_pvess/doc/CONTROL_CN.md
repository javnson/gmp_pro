# PV 与 ESS 的控制接口

[PV](../src/pv.cpp) 固定运行 GFL，[ESS](../src/ess.cpp) 支持双向切换。两者各自持有状态，按 [20 kHz 采样与锁存时序](ADC_PWM_CN.md)独立推进。[节点](../src/ctl_main.hpp)的 `init(Setup)` 成功时重建控制和调度状态，参数无效时返回 `false` 并保留原状态。`step(Sample)` 接收上一周期 PCC 电压均值、本拍桥侧电流和附加测量量，返回未施加 PWM 延迟的电压指令及诊断量。

下列参数取自[场景入口](../project/cctl/scenario.hpp)的默认配置。电气量为 pu，频率为 Hz，时间为 s。两台设备的电流均以本机额定容量为基准，向 [PCC](LC_CN.md) 注入为正。

## 基本控制

| 参数 | ESS | PV |
| --- | --- | --- |
| d 轴电流偏置 $I_0$ | `ib=0.6` | `ip=0.85` |
| 电流环带宽 $f_c$ | `fb=350` | `fp=375` |
| 电流 PI 零点 $f_z$ | `zb=62` | `zp=62` |
| PCC 电压滤波时间常数 | `tb=0.0026` | `tp=0.0004` |

[控制器](../src/detail.hpp)在公共同步 dq 系中滤波电压，以本机相对角变换到局部 dq 系。令 $J(x_d,x_q)=(-x_q,x_d)$，$e_d=(1,0)^T$。局部电流 PI 增益为 $K_p=Xf_c/50$、$K_i=2\pi f_zK_p$，叠加滤波电压前馈与 $XJi$ 解耦。电流参考圆限幅 `imax=1.35`，电压限幅 $\min(1.32,V_{dc,pu}/\sqrt 3)$，电压残差回算到积分器。

两台 PLL 的默认自然频率为 10 Hz。ESS 以 $a_s$ 表示同步权重，相对角速度为 $(1-a_s)\omega_{\mathrm{PLL}}+a_s\omega_b\Delta\omega$。VSM 按 $2H\dot{\Delta\omega}=I_0-P-D\Delta\omega$ 和 $E=1-k_qQ_f$ 更新。$H=0.3$ s、$D=16$、$k_q=0.05$，无功低通与 PLL 积分泄放频率分别为 20 Hz 和 12 Hz。状态字段与单位见[公共接口](../src/control.hpp)。

## 触发与切换

| 运行方式 | 行为 |
| --- | --- |
| `mode=fixed` | 固定 GFM 权重 `a`，0 为 GFL，1 为 GFM |
| `mode=timed` | 到 `trigger` 发出请求，默认与网络 `event` 同时。可设 `repeat` 交替请求三次，须满足 `trigger≥event` 且间隔大于 `duration` 加一拍 |
| `mode=auto`（默认） | 由连续 60 拍的 PCC 电压与电网电流估计 SCR，`arm=0.15` 后允许触发 |

自动模式给定 `xr`，用含未知电源截距的最小二乘法估计电网电抗。要求 `excitation>0.025` 且 $0.025<\hat X_g<1$。无效样本清空判定计数，日志 `estimate` 保留上次结果。正向判据为 `threshold−estimate`，反向取相反数。默认 `threshold=1.85`，超过 `hyst=0.10` 增计数，低于 `−hyst` 清零，区间内保持。达到 `dwell=12` 拍可请求切换。

从触发时刻起，以 `duration=0.2` 归一化经过时间并截断到 $[0,1]$，记为 $s$。进度 $w=s^2(3-2s)$。默认正向 GFL → GFM 时 $a=w$，`reverse=1` 反向时 $a=1-w$。`fire` 触发后保持，取上升沿定位接管时刻。可用 `angle`（度）和 `de`（pu）在该拍施加相角、内电势偏差。

设 $v_l$ 是局部滤波电压，$\delta v=Ee_d-v_l$，`rv=0.1`、`xv=0.09`。以下方法共用电流 PI。`x` 和 `y` 取 $a_s=a$，其余三种在触发拍切换同步源，$w$ 只决定参考量过渡，须使用 `timed` 或 `auto`。

| `method` | 局部电流参考或接管规则 | 可选 `damp` |
| --- | --- | --- |
| `x`（默认） | $I_0 e_d+a(aR_v I+X_vJ)^{-1}\delta v$，改变虚拟阻抗 | 0–5 |
| `y` | $I_0 e_d+a(R_v I+X_vJ)^{-1}\delta v$，线性混合两端参考 | 0–5 |
| `gao` | 正向从接管时刻的局部 d 轴电压过渡到实时 $E$，反向从实测电流过渡到 $I_0e_d$ | 0 |
| `latch` | 锁存上一拍限幅参考与接管拍目标之差，乘 $1-w$ 后叠加到实时目标 | 0、3、5 |
| `track` | 接管前以 `track_hz=50` 跟踪在用限幅参考和备用目标之差，接管后按 $1-w$ 释放补偿 | 0 |

[双环选项](../src/detail.hpp)配合 `method=x` 使用。`dual=1` 的电压 PI 使用 $(5-4a)X_v$，`dual=2` 固定 $X_v$，两者均按 $a$ 接入外环输出。边界电容电压乘 $1+jB_cR_c$ 做基频补偿，`kv=0.5 kiv=754 fx=3` 分别为比例、积分增益和备用状态泄放频率。`linear=1` 为 `y` 的兼容入口。`low=1` 另用公共 dq 电压、电流 PI。后两种入口不能与显式 `method`、`dual` 同用，`low=1` 还要求关闭补充阻尼和保护。

## 两轴 PI 与切换时序

PV、ESS 的电流环和储能的两个电压环选项均调用 [CCTL 的 `dq_pi<Real>`](../../../../cctl/ctl_component/intrinsic/complex/dq_pi.hpp)。其算法源为 [CTL 的 `dq_pi.h`](../../../component/intrinsic/complex/dq_pi.h)，默认控制精度为 double，中心化版本为 float。普通 `ctl_step_dq_pi` 先积分再算输出，默认积分上下限为 $\pm0.8$，并根据最终输出回算积分状态。PVESS 的外部限幅与坐标变换需要在本拍输出和下一拍状态之间执行，因此使用同一组件中的两个分步接口。

1. `ctl_dq_pi_axis_command` 读取旧积分状态，逐轴形成 $u^*=u_{ff}+K_pe+z[k]$。电压外环先取 $u_{ff}=0$，再将 $a u^*$ 加到基准电流。
2. 在应用层完成两轴联合限幅。回算残差 $\Delta u$ 定义为施加值减去请求值，并转换回该 PI 的积分坐标系。局部 dq 电压环用补充阻尼和保护介入前的自身参考圆限幅计算残差，实际的电流给定稍后统一限幅。
3. `ctl_step_dq_pi_axis_integral` 按 $z[k+1]=z[k]+T_s\{K_i(e_I+\Delta u/K_p)-\lambda z[k]\}$ 推进一次。电流环传入已离散化的 $K_iT_s$，调用接口时把时间步置 1。两个电压环的泄放率均为 $\lambda=(1-a)2\pi f_x$。

| 控制路径 | 积分坐标系 | $e_I$ 与退备行为 |
|---|---|---|
| `dual=1/2` 电压环 | 局部 dq | $e_I=e$，$a=0$ 时仍跟踪误差并泄放 |
| `low=1` 电压环 | 公共 dq | $e_I=a e$，$a=0$ 时只泄放，基准电流的限幅残差不回灌 |
| 电流环 | `low=1` 用公共 dq，其他模式用局部 dq | $e_I=e$，$\lambda=0$，回算电压残差 |

[双精度及单精度测试](../../../tb/pgs_pvess/control/test_dq_pi.cpp)对照标准与分步 PI 的首拍响应，再以复数独立计算双向权重扫动下的电流给定、电压输出以及两环的下一拍积分值。

## ESS 补充阻尼与保护

带通滤波局部电压偏差 $(v_{ld}-1,v_{lq})$，输出 $b$。`fd=110 bw=200` 为中心频率和带宽。电流补偿为 $-\mathrm{window}\cdot\mathrm{gate}\,(k_d I+k_{qj}J)b$，默认 `kd=1.8 kqj=1.2 dmax=0.35`。先限制补偿幅值，再限制合成参考。

- `damp=0` 关闭，`1` 常开，`2` 窗口为 $4a(1-a)$。
- `damp=3` 在 `a=0` 至 `rise=0.04` 平滑开启，在 `fall=0.55` 至 `stop=0.95` 平滑关闭。剩余电流裕量 $m=I_{\max}-\|r_0\|$ 按 `head=0.18` 归一化后平滑控制增益，补偿幅值不超过 $\max(0,\min(m,d_{\max}))$。`4` 保留窗口，取消裕量约束。`5` 等效于 `damp=3 protect=2`。
- `protect=0` 关闭附加保护。`1` 在 PCC 电压幅值低于 `vtrip=0.82` 或 ESS 电流幅值超过 `itrip=1.12` 时停止阻尼注入并清空滤波状态，持续越限会重置 `rec=0.010` 保持计时，随后按 `ramp=0.015` 恢复。`frozen` 表示抑制比例，调度权重仍按时间推进。
- `protect=2` 另加无功优先限流（`ifault=1.05 support=1 qgain=1.5 curtail=1 transient=1.5`）、同步修正（`arrest=1 align=80`）与暂态虚拟电阻 $R_t=\min(0.55,k_r\max(0,\|i_B\|-i_{\mathrm{tvi}}))$。`kr=1.8 tvi=1.05`，电压指令扣除 $R_t i_B$。反向切换还需连续 `nlock=12` 个有效估计值高于 `floor=1.8`，未满足时 `block=1`。

## 诊断字段

`b_` 和 `p_` 分别标记 ESS、PV。`limit` 的位 0 表示参考电流限幅，位 1 表示电压限幅。`b_pre/p_pre` 为总限幅前参考幅值，`peak_b/peak_p` 为上一载波三相电流绝对值最大值。`bp`、`window`、`gate`、`add_d/add_q` 分别记录带通输出幅值、窗口、门控和实际附加电流。SIL 设 `diag=1` 可记录保护量，显式选择 `method` 还会记录 `a_sync`、`raw_d/raw_q` 和 `corr_d/corr_q`。
