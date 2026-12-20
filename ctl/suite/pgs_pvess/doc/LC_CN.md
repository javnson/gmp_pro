# 三相并网 LC 电路与 MNA 内核

[SIL](../project/simulate/main.cpp) 和 [CCTL](../project/cctl/cctl_pvess.cpp) 共用同一套[电路调度](../project/cctl/hw/circuit.hpp)。ESS 与 PV 各接一个两电平电压桥，桥侧串联滤波电感和绕组电阻。两路在 PCC 汇合，经电网阻抗接至戴维南电源。默认两路直流源恒压，`vdc=800` V。

```text
ESS ── Rb,Lb ──┐
               ├── PCC ── Rg,Lg ── eg
 PV ── Rp,Lp ──┘    │
                    Rc
                    │
                    Cf
                    │
                 浮动星点
```

[单相网表](../project/cctl/hw/pvess_lc.cir)复制到三相。各桥极点电压减去自身三相均值，电源平衡，初值无零序。`0` 为单相等效参考点。PCC 的串联阻尼支路表示共点并联的电容组。两组相同支路各取电纳 $B_c/2$、电阻 $2R_c$，且电容初压相同时，可用一个电容状态等效。

## 基准与场景参数

网络采用 ESS 容量基准 $S_B$，线电压有效值 400 V，电压瞬时值的基准为相峰值 $400\sqrt{2/3}$ V。设 $r=S_P/S_B$，$\omega_b=2\pi\cdot50$ rad/s。PV 控制器的电流以自身容量为基准，送入网络时乘 $r$。下表采用[场景解析器](../project/cctl/scenario.hpp)的默认值。

| 输入 | 换算与含义 |
| --- | --- |
| `ratio=1`，`xb=0.115`，`xp=0.05` | $R_b+jX_b=0.01+jx_b$，$R_p+jX_p=(0.01+jx_p)/r$ |
| `bc=0.03(1+r)`，`rc=0.20/(1+r)` | 合并电纳 $B_c$ 和串联电阻 $R_c$。等容量时为 0.06 和 0.10 pu |
| `xr=10` | $\rho=X_g/R_g$。SCR 以两机总容量定义，$Z_m=1/[(1+r)\mathrm{SCR}]$，$X_g=Z_m/\sqrt{1+\rho^{-2}}$，$R_g=X_g/\rho$ |
| `pre=2.5`，`post=1.6`，`event=0.4` | 在 0.4 s 由前一 SCR 换至后一 SCR，只更新网络系数，保留储能状态 |
| `base` 默认等于 `post` | 由目标 PCC 电压 $1+j0$ 和初始电网电流求 $e_g=1-(R_{g0}+jX_{g0})i_{g0}$。改变 `post` 并保持电源不变时，应显式固定 `base` |
| `sag=1`，`jump=0` | 在 `[fault,clear)` 对电源施加幅值保留比例与相位增量（度）。默认 `fault=event+0.05` s，`clear=fault+0.04` s，PCC 电压由网络求解 |

稳态初始化取 $v_{c0}=1/(1+jB_cR_c)$，$i_{g0}=i_{b0}+i_{p0}-jB_cv_{c0}$。当 `base` 与 `pre` 不同，起始阶段可能有调节过程，比较切换响应时需留出预运行时间。

## 每相状态方程与离散化

令 $l_j=X_j/\omega_b$，$c=B_c/\omega_b$。桥电流流向 PCC，电网电流从 PCC 流向电源。$v$ 为 PCC 电压，$v_c$ 为阻尼电阻后的电容电压。

$$
\begin{aligned}
i_c &= i_b+i_p-i_g, & v &= v_c+R_c i_c, & c\dot v_c &= i_c,\\
l_j\dot i_j &= v_j-R_j i_j-v \quad(j=b,p), &&
l_g\dot i_g = v-R_gi_g-e_g .
\end{aligned}
$$

[生成器](../project/cctl/hw/generate_lc.py)调用 [GMP MNA Solver](../../../../tools/cctl_studio/mna_solver/mna_solver.py)，从 14 个未知量的符号方程消去代数量。每次用[边沿切分](ADC_PWM_CN.md)后的实际区间长度 $h$ 做隐式中点积分。桥电压在区间内恒定，电源在中点取值。定义

$$
d_j=(2l_j/h+R_j)^{-1},\quad m_j=2l_ji_j^k/h,\quad
D=d_b+d_p+d_g,\quad z=R_c+h/(2c).
$$

由 KCL 与电容中点电压消去 $i_c$，得到

$$
\begin{aligned}
\bar v&=\frac{v_c^k+z[d_b(m_b+v_b)+d_p(m_p+v_p)-d_g(m_g-e_g)]}{1+zD},\\
\bar i_j&=d_j(m_j+v_j-\bar v)\quad(j=b,p),\qquad
\bar i_g=d_g(m_g+\bar v-e_g),\\
i_j^{k+1}&=2\bar i_j-i_j^k\quad(j=b,p,g),\qquad
v_c^{k+1}=v_c^k+\frac{h}{c}(\bar i_b+\bar i_p-\bar i_g).
\end{aligned}
$$

[LCPlant](../project/cctl/hw/lc_plant.hpp) 的 `reset` 写入四组三相初值，`init` 更新本区间系数，`step` 推进状态。要求电抗、电纳、步长均为正，电阻非负。输出 `ib/ip/ig/vc` 属于右端点，`pcc` 属于区间中点。修改网表后在 `project/cctl/hw` 运行 `python generate_lc.py` 更新[内核](../project/cctl/hw/generated/lc_kernel.hpp)，加 `--check` 可只校验一致性。
