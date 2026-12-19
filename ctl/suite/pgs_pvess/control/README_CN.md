# 光储双控制器及独立核验

## 1　控制器边界

`pv.cpp` 与 `ess.cpp` 分别编译成 `pvess_pv`、`pvess_ess` 静态库。上层的两个独立 SIL 工作进程只链接各自的库。两个实例不共享积分器、相角或滤波器状态。批量扫描也可以在同一进程按工况实例化独立对象。每次试验先判断 `init(Params)` 是否返回 `true`，再按 20 kHz 控制频率每 50 μs 调用一次 `step(Input)`。配置失败时返回 `false` 并保留原状态，调用方应终止本次试验。MNA 在每个 50 μs 区间内的子步和开关边沿不会额外调用控制器。

默认双精度库沿用原 SIL 的 VSM 计算，在每次更新内部构造绝对频率。链接 `pvess_pv_f32` 与 `pvess_ess_f32` 启用 `PVESS_CENTERED_F32=1`，参数、控制状态与控制运算采用单精度。VSM 的内部参考频率及额定频率同时减去 50 Hz，避免小转矩扰动在 50 Hz 附近舍入成零。两种构建均保留双精度 `Params`、`Input` 和 `Output` 记录，入口收窄，出口还原。上层 SCR 判别与传输精度单独选择。手工编译时必须让所有使用控制器对象的翻译单元采用相同宏。不能将两种对象库链接到同一程序。库自身不读取仿真时间、电网 SCR 真值或另一台变流器的状态。

所有输入使用 50 Hz 公共同步坐标和单机容量标幺。正电流由逆变器注入 PCC。输入为前一周期的 PCC 平均电压、当前边界的输出电流、储能权重。控制程序不负责开关事件调度、计算延时或逆变桥，输出是尚待施加的电压指令。注入机器应将各自的直流电压和调制方式折算为 `vmax`，再在外部处理计算延迟及脉宽调制。两侧均按直流电压源供电，光伏用固定局部 d 轴电流给定，q 轴为零。未实现 MPPT、直流电压环或功率闭环。

`theta` 是相对公共坐标系的未折回角差，单位 rad。`pll` 是 PLL 分支的频偏，单位 rad/s。`omega` 是 VSM 分支的转速偏差，单位 pu。`hd,hq` 是刷新后的公共坐标电压测量，`rd,rq` 是限幅后的本地电流给定，`zd,zq` 是本周期更新前的本地电流 PI 积分量。若选择 `low=1`，后两组量均改用公共同步坐标。`p,q` 按滤波后电压和当前电流计算，能量分析应另用原始同步采样电压、电流。`limit` 按位记录两项限幅，位 0 表示电流**给定**，位 1 表示电压指令。给定限幅无法保证电感电流和开关器件实际峰值满足保护要求。

## 2　GMP 原型的适用性

| 模块 | 在本例中的处理 |
|---|---|
| `ctl_ct_park2`、`ctl_ct_ipark2` | 将公共坐标电流和滤波电压转至本地坐标，按 GMP 的 {sin, cos} 顺序提供相量，再把 PI 电压指令转回公共坐标。 |
| `ctl_step_filter_iir1` | 电压低通采用离散极点 $\rho=\exp(-T_s/\tau)$，$b_0=1-\rho,\ b_1=0,\ a_1=-\rho$。 |
| `ctl_step_inv_gfm_vsm` | 有功直接通过，无功使用一阶欧拉滤波。为满足 $2H\dot\omega=P^*-P-D\omega$，原型中的频率以 Hz 计，故 `inertia_s` 为 $2H/f_b$，`damping_pu_per_hz` 为 $D/f_b$。高幅值上限仅用于近似无约束转动方程。 |
| `ctl_blend_inv_gfm_transition` | 混合两条分支的角速度与 PLL 积分器导数。原生 `ctl_step_inv_gfm_transition` 进行相量归一化和单向线性过渡，和本研究的速度混合、双向 S 曲线定义不同。 |
| `inv_gfm_virtual_impedance.h` | 原生模块输出电压压降。本例在高频方案中用逆映射，由电压误差求电流给定，位于 `detail::reference`。 |
| `pll_srf.h`、`gfl_core.h` | 原生 PLL 采用圈、频率标幺和本拍积分。本例需要公共同步坐标偏差、非工作积分器泄放以及前向欧拉更新。用局部状态明确实现 SRF-PLL 与积分递推。 |

GFL 例程的 `ctl_main.h` 在当前环外配置 P/Q、负序、电压等辅助环节。GFM 例程在切换相量后执行同一内环，另外可选 VSM 或下垂和虚拟阻抗。默认的开关、信号极性、采样滤波和状态更新顺序均可能与待验证模型不同。

## 3　实现方程

设 $J[d,q]^\top=[-q,d]^\top$，$R(\theta)$ 为二维旋转矩阵，$T_s=50~\mu s$。计算顺序为

$$
h[k]=\rho h[k-1]+(1-\rho)\bar v[k-1],\quad
v_l=R^\top h,\quad i_l=R^\top i .
$$

以 $w_n=2\pi f_n$ 表示 PLL 自然频率，$\omega_b=2\pi50$。正序 SRF-PLL 阻尼在高频方案中取 $1/\sqrt2$。电压、电流变换使用更新前的 $\theta[k]$，同步环按下式显式积分

$$
\dot\theta=(1-a)(\sqrt2w_n v_{lq}+g)+a\omega_b\omega,\qquad
\dot g=(1-a)w_n^2v_{lq}-a2\pi f_{\rm leak}g .
$$

PV 固定 $a=0$ 并关闭 VSM。ESS 的 VSM 与无功低通在切换前已经跟踪

$$
2H\dot\omega=I_0-h^\top i-D\omega,\quad
\dot Q_f=2\pi f_Q(h^\top Ji-Q_f),\quad
E=1-k_Q Q_f.
$$

默认高频方案在 `linear=0` 下 $r_a=aR_v$，在 `linear=1` 下 $r_a=R_v$。本地给定为

$$
i^*=\mathrm{sat}_{I_{\max}}\left(I_0d+a(r_aI+X_vJ)^{-1}(Ed-v_l)\right).
$$

定义 $K_p=X f_c/f_b$，$K_i=2\pi f_z K_p$，$e_i=i^*-i_l$。圆限幅保留矢量方向，积分器按电压误差回算

$$
u_0=h+XJi+R(K_pe_i+\xi),\quad u=\mathrm{sat}_{V_{\max}}(u_0),\qquad
\xi[k+1]=\xi[k]+K_iT_s\left(e_i+R^\top(u-u_0)/K_p\right).
$$

初始 $h=[1,0]^\top,\ \xi=[rI_0,0]^\top,\ \theta=g=\omega=Q_f=0,\ E=1$。这是并网稳态初始化，不能直接用于硬件冷启动。

### 3.1　低频方案的区别

`low=1` 启用低频 A 方案。主程序在启动两个控制器时同时设置参数。低频 A 的相角方程将 $\sqrt 2$ 换成 $2\times0.707$。两套方案共用采样时序、测压低通、转动方程和无功低通。令 $n=[\cos\theta,\sin\theta]^\top$，增量虚拟阻抗为 $Z_v=R_vI+X_vJ$。储能的电压 PI 和两台变流器的电流 PI 都在公共同步坐标中积分。储能计算

$$
e_v=En-h-Z_v(i-I_0n),\qquad
r_0=I_0n+a(K_ve_v+z_v),\qquad r=\mathrm{sat}_{I_{\max}}(r_0),
$$

$$
z_v[k+1]=z_v[k]+T_s\left[K_{iv}\left(ae_v+\mathbf{1}_{a>0}(r-r_0)/K_v\right)-(1-a)2\pi f_xz_v[k]\right].
$$

电压积分初始为零。$a=0$ 时仅保留积分泄放，即使 $I_{\max}<|I_0|$ 也不回灌纯跟网限幅残差。$a=1$ 时完整接通电压 PI。PV 始终使用 $r_0=I_0n$。令 $e=r-i$，则

$$
u_0=h+XJi+K_pe+\xi,\quad u=\mathrm{sat}_{V_{\max}}(u_0),\qquad
\xi[k+1]=\xi[k]+K_iT_s\left(e+(u-u_0)/K_p\right).
$$

初始 $\xi=r_fI_0d$ 保留在公共同步坐标。若把这个积分量随 $\theta$ 旋转，q 轴小信号电压将多出 $r_fI_0\Delta\theta$。电阻压降由物理电路计算，控制端保留交叉前馈 $XJi$。`linear=1` 的两端导纳插值仅适用于高频方案。

A 的默认充电点取 ESS、PV 的 $I_0$ 分别为 $-0.60$ 和 $0.90$，PLL 自然频率分别为 7 和 11 Hz。两支路 $X=0.12$、$r_f=0.01$、$f_c=400$ Hz、$f_z=50r_f/X=4.1667$ Hz、$\tau=1/(2\pi400)$ s。储能 $H=0.10$ s、$D=10$、$k_Q=0.04$、$f_Q=30$ Hz、$f_{\rm leak}=10$ Hz、$R_v=0.03$、$X_v=0.05$、$K_v=0.50$、$K_{iv}=2\pi120$、$f_x=3$ Hz。$K_{iv}$ 是积分增益。与含 PV 直流动态的连续模型相比，本例取消直流电压及其积分状态，增加离散控制延时。能否复现低频振荡需另做全系统计算。

## 4　上游正序电流环兼容选项

上游 `gfl_core.h` 新增的两个编译选项默认均为 0，保持历史实现。两个选项互相独立，并只作用于该文件的正序电流控制器。负序、电压环、ADC 与 PWM 极性、P/Q 约定均不随之改变。更换目标板或电流方向后应单独验证正负号。下表为 `test_gfl_contract.c` 调用实际初始化及控制步骤的结果。

| `GFL_CURRENT_PI_PARALLEL` | `GFL_DECOUPLE_INJECTION_POSITIVE` | 等效 $K_i/(2\pi K_p)$ | d、q 轴交叉前馈 pu |
|---|---|---:|---|
| 0 | 0 | 46.2 Hz | −0.022，−0.066 |
| 1 | 0 | 60 Hz | −0.022，−0.066 |
| 0 | 1 | 46.2 Hz | +0.022，+0.066 |
| 1 | 1 | 60 Hz | +0.022，+0.066 |

测试点为 $X=0.11,\ f_c=350$ Hz、$K_p=0.77,\ f_z=60$ Hz，$i_d=0.60,\ i_q=-0.20$，正序同步角为零。原始初始化把连续并联积分增益 $K_i$ 换算为 $K_i/F_s$，之后串联式调用又乘一次 $K_p$。这使等效参数变为 $0.77\times60=46.2$ Hz。表中频率为增益比折算，不能直接当作含数字延迟的电流闭环带宽。标准正向 Park、桥端至 PCC 注入为正时，RL 支路的前馈为 $(-Xi_q,+Xi_d)$。开启两个选项能匹配此参数与极性口径。上游 PID 仍先积分再输出，若要求逐采样点贴合本例，应使用本例的显式时序。

## 5　复测

在仓库根目录以 Visual Studio 2022 x64 Build Tools 执行。建议将输出目录换为自己的本地工作目录。

~~~powershell
$build = "E:/MATLAB/paper_gfm_gfl_sw_algo/gmp_pvess/control/build"
cmake -S ctl/suite/pgs_pvess/control -B $build -G "Visual Studio 17 2022" -A x64 -DBUILD_TESTING=ON
cmake --build $build --config Release -j 5
ctest --test-dir $build -C Release --output-on-failure
& "$build/Release/pvess_control_test.exe" | Set-Content "$build/control_tests.csv" -Encoding ascii
& "$build/Release/pvess_control_frequency.exe" | Set-Content "$build/frequency.csv" -Encoding ascii
& "$build/Release/pvess_control_test.exe" --low | Set-Content "$build/low_tests.csv" -Encoding ascii
& "$build/Release/pvess_control_frequency.exe" --low | Set-Content "$build/low_frequency.csv" -Encoding ascii
~~~

独立控制工程共 10 个 CTest 项。单精度回归检验小于 50 Hz 附近半个单精度量化间距的 VSM 增量、错误配置保护与重新初始化。原有 7 项包含 4 个上游编译选项组合、2 个独立离散递推与极限工况测试、1 个逐频测量程序。`test_control.cpp` 使用复数除法、独立指数滤波、欧拉递推和极坐标限幅作为外部参考，默认输出 19 项结果，`--low` 另输出 6 项结果。`test_frequency.cpp` 对两个参数组各 9 个传递关系扫描 47 个频点，单频幅值 $10^{-4}$ pu，3 s 中取末 1 s 同步检波。两组均使用直流源。`near_parameters` 沿用之前近频电抗、零点和测压时间，`dc_source` 对应本轮工况 D。可独立运行 `--low` 扫频，将 A 的 2 个权重与 3 条控制关系分别在 47 个频点验证。低频扫频通过复算脚本单独执行。测量不含 PWM、运输延时和功率级。运行测试通过仅表示与离散控制方程一致，不能替代整机导纳、硬件保护或实机验证。

## 6　过渡阻尼支路

高频储能方案支持额外的带通与电流裕量门控。默认关闭。新增两项独立验证及调用参数见 [过渡阻尼算法与独立核验](DAMPING_CN.md)。
