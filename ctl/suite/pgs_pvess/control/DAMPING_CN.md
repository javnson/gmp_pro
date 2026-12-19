# 储能过渡阻尼支路与独立核验

## 1　适用范围

本模块用于储能的高频控制方案，可叠加在连续融合、锁存释放或可选电压外 PI 给定之后。默认 `damp=0`。PV、低频方案及两套原虚拟导纳插值均保留。`low=1` 与非零 `damp` 的组合由上层命令行拒绝。控制频率 20 kHz。输入取控制器在本拍已经得到的滤波本地端电压。没有增加新的传感器或一个采样周期的延迟。支路状态由各自控制实例持有，每拍不分配堆内存。

[故障保护与扩展参数](../PROTECTION_CN.md) 说明保护开关和命令行组合。表中列出控制库的内部模式，门控一列按未发生故障给出。命令行 `damp=5` 展开为 `damp=3 protect=2`，要求 `lc=1`。直接使用控制器时应传展开后的参数。

| `damp` | 窗口 $w$ | 门控 $g$ | 附加电流上限 $c$ |
|---|---|---|---|
| 0 | 关闭 | 关闭 | 支路旁路 |
| 1 | 1 | 1 | $d_{\max}$ |
| 2 | $4a(1-a)$ | 1 | $d_{\max}$ |
| 3 | $W(a)$ | $S(m/h_m)$ | $\min(d_{\max},\max(0,m))$ |
| 4 | $W(a)$ | 1 | $d_{\max}$ |

`add_d,add_q` 为本地轴上经支路限幅的附加电流给定，记录在总给定限幅之前。`window` 为计划窗，`gate` 为含故障恢复系数的门控。完全冻结时两个记录值均为零。`limit` 仍只反映总电流给定和电压指令限幅。`damp=0` 时四个新增字段均为零。模式 1 为常开对照，动态扰动下在两端仍有附加量。模式 2、3、4 在两端均退出。上述结论仅针对附加阻尼，保护在端点仍可动作。

以下为命令行默认值与可接受范围。范围只检查参数格式，不能保证闭环稳定。

| 参数 | 默认 | 范围与单位 |
|---|---|---|
| `kd`、`kqj` | 1.8、1.2 | 同轴、交叉轴增益，各 −50 至 50 |
| `fd`、`bw` | 110、200 | 中心频率 1–9000 Hz，带宽 1–10000 Hz |
| `rise`、`fall`、`stop` | 0.04、0.55、0.95 | 计划权重满足 $0.0001\le a_r\le a_f<a_s\le1$ |
| `head`、`dmax` | 0.18、0.35 | 余量门宽 0.00001–2 pu，支路附加电流上限 0.00001–3 pu |

## 2　从局部电压到电流给定

用 $J[d,q]^T=[-q,d]^T$，$d=[1,0]^T$。控制器先刷新测量低通 $h$，按更新前的同步角得到 $v_l=R(\theta)^Th$。在得到未限幅的基础给定 $r$ 后，给两个轴独立施加同一个带通。

$$
x=v_l-d,\qquad H(s)=\frac{Bs}{s^2+Bs+\Omega^2},\qquad
\Omega=2f_s\tan(\pi f_d/f_s),\quad B=2\pi b_w .
$$

对 $s=2f_s(1-z^{-1})/(1+z^{-1})$ 作双线性变换。令 $t=\tan(\pi f_d/f_s)$、$b=\pi b_w/f_s$、$D_0=1+b+t^2$，则

$$
H(z)=\frac{b_0(1-z^{-2})}{1+a_1z^{-1}+a_2z^{-2}},\quad
b_0=\frac b{D_0},\quad a_1=\frac{2(t^2-1)}{D_0},\quad
a_2=\frac{1-b+t^2}{D_0}.
$$

两轴输出 $y=H(z)x$。默认 $f_d=110$ Hz、$b_w=200$ Hz。数值系数依次为 0.0304502120、−1.9379418334、0.9390995760，极点约为 $0.968971\pm j0.013962$。仅预畸变中心频率。单个数字带通在 110 Hz 为单位增益，两个半功率点约为 48.67 和 248.54 Hz。电压低通及同步环会改变整个附加通道的峰值位置。

实际实现调用 GMP `ctl_step_biquad_filter` 的直接 I 型。每轴保留两拍输入和两拍输出。理论扩维只需要每轴两个最小状态。令 $x_i=x[k-i]$，$y_i=y[k-i]$，则本拍更新前的直接 II 型转置状态可写为

$$
t_1=-b_0x_2-a_1y_1-a_2y_2,\qquad t_2=-b_0x_1-a_2y_1 .
$$

于是 $y[k]=b_0x[k]+t_1$，$t_1^+=t_2-a_1y[k]$，$t_2^+=-b_0x[k]-a_2y[k]$。这样可在扩维模型中逐拍复现同一带通而避免引入多余的历史变量。正常运行时，窗口关闭或余量不足时带通仍逐拍跟踪。若保护动作且 `frozen=1`，则清零两轴带通并停算。恢复斜坡开始即重新滤波。限幅残差不反馈到滤波器。

## 3　风险窗与裕量约束

窗口使用计划构网权重 `a`。`method=latch` 只支持非零内部模式 3。它先完成锁存偏差的逐拍释放，再以该拍释放给定 $r$ 计算余量和注入。触发时同步权重 `a_sync` 已切至目标端，若将其代入 $W$ 会在整个释放段得到零。`method=gao` 和 `method=track` 不接受非零阻尼。

令 $v=\mathrm{clip}(u,0,1)$、$S(u)=v^2(3-2v)$，并定义

$$
W(a)=S(a/a_r)\,S\left((a_s-a)/(a_s-a_f)\right),\qquad
m=I_{\max}-\|r\|_2 .
$$

默认 $a_r=0.04$、$a_f=0.55$、$a_s=0.95$。因此 $a=0$ 时权重为零，在 $[0.04,0.55]$ 为 1，从 0.55 到 0.95 平滑退出。反向切换沿同一函数倒序通过。$h_m=0.18$ pu，$d_{\max}=0.35$ pu。令 $\Pi_c$ 为投影到半径 $c$ 的闭圆盘，$k_d=1.8$、$k_J=1.2$，则未触发保护时的指令为

$$
\Delta r=\Pi_c\left[-wg(k_dI+k_JJ)y\right],\qquad i^*=\Pi_{I_{\max}}(r+\Delta r) .
$$

开启保护后，设上表的正常门控为 $g_0$，实际 $g=(1-\beta)g_0$。`protect=2` 还在总电流圆限幅前，将 $r+\Delta r$ 与无功优先的故障给定按 $\beta\,\mathrm{support}$ 混合。TVI 作用于后续桥压指令。

`kd` 与 `kqj` 可设置为有符号实数。模式 3 在 $m\ge0$ 时满足 $\|r+\Delta r\|\le\|r\|+\|\Delta r\|\le I_{\max}$，因此支路不会额外触发总给定限幅。$m<0$ 时支路退出，原电流给定仍需限幅。该保守规则不利用矢量相消。它只约束给定值，实际电流的峰值仍由功率级动态和保护环节决定。

在文中额定平衡点，$x=0,y=0$，且 $m>h_m$。忽略限幅并固定 $a$，则

$$
\delta\Delta r=-W(a)(k_dI+k_JJ)H(z)(\delta h-\delta\theta Jd).
$$

这项线性关系适用于保护未动作的模式 3、4。窗权在平衡点沿参数方向的直接项为零，因为它乘以零稳态滤波输出。该结论不适用于大扰动下的整个非平衡轨迹。窗口退出只保证附加电流立即为零，不能抹去过渡过程中原控制器、网络和功率级已经积累的状态。是否抑制某支模态需看闭环极点和时域结果，不能把支路中心频率或增益正负直接解释为系统阻尼。

## 4　独立测试与扫频方法

`test_damping.cpp` 仅经 `ESS::init`、`ESS::step` 和 PV 对应公开入口给控制器施加输入。独立参考采用复数双轴振子 $\dot p=\Omega y$、$\dot y=-\Omega p+B(x-y)$，同时用梯形法更新两状态，避免重复调用被测数字滤波器。将独立电压低通按输出的当前角度旋入本地坐标，重建原虚拟导纳、窗口、门控、支路和总电流限幅。两种增益符号、两种虚拟导纳路径、四种非零模式以及反复开闭窗口均有覆盖。

端点位级检查比较同样初始状态、同样扰动、始终停在同一端点时的 14 个原有浮点信号和 1 个限幅标志。测试逐个比较浮点表示，排除结构体填充和新增诊断量。另测先经历完整过渡后 `add_d`、`add_q` 与 `window` 是否为正零。

独立扫频使用 $I_0=0$、$i=0$ 隔离转动和无功环，保留同步环的动态。控制器测压时间常数 2.6 ms，PLL 自然频率 10 Hz，PLL 泄放 12 Hz。单轴测压幅值 $2\times10^{-5}$ pu，各频点持续 3 s，末 1 s 同步检波。输入为 `step` 读取的上周期电压样本，未额外计入从实际端口到该平均样本的传输、PWM 和网络动态。以 $T=1/f_s,\ z=e^{j2\pi fT},\ L=T/(z-1),\ \rho=e^{-T/\tau}$，有

$$
F=\frac{1-\rho}{1-\rho/z},\quad
P=\sqrt2\omega_n+\frac{(1-a)\omega_n^2L}{1+a\,2\pi f_{\rm leak}L},\qquad
C_q=\frac1{1+(1-a)LP}.
$$

在连续融合、未限幅且 $g=1$ 时，双轴传递矩阵为

$$
\frac{\partial\Delta r}{\partial\bar v}
=-wH(z)F(z)
\begin{bmatrix}
k_d&-k_J C_q\\
k_J&k_d C_q
\end{bmatrix}.
$$

模式 1、2、3、4 分别取 $a=1,0.30,0.30,0.75$。扫频检验全部四个矩阵元素，包括符号和相位。频点从 1 Hz 到 9 kHz，不含奈奎斯特点。实测与解析之比为 $R$，幅差为 $100\left||R|-1\right|$，相差为 $|\arg R|$ 按角度计。

## 5　复测命令

在 GMP 仓库根目录运行。下例为 Visual Studio 2022 x64。

~~~powershell
$b = Join-Path $env:TEMP 'pvess-control-build'
cmake -S ctl/suite/pgs_pvess/control -B $b -G "Visual Studio 17 2022" -A x64 -DBUILD_TESTING=ON
cmake --build $b --config Release -j 5
ctest --test-dir $b -C Release --output-on-failure
$exe = "$b/Release/pvess_control_damping.exe"
& $exe | Set-Content "$b/damping_check.csv" -Encoding ascii
& $exe --frequency | Set-Content "$b/damping_frf.csv" -Encoding ascii
& $exe --curves | Set-Content "$b/curves.csv" -Encoding ascii
& $exe --waveform | Set-Content "$b/waveform.csv" -Encoding ascii
~~~

其中 `pvess_damping_individual` 和 `pvess_damping_frf` 分别覆盖独立时间序列和逐频检波。保护、锁存和多事件检查需构建 [完整例程](../README_CN.md) 后运行 `pvess_extension_event`。`--curves` 提供独立的窗口与裕量曲线。`--waveform` 提供两组相同强迫输入的合成测量波形。
