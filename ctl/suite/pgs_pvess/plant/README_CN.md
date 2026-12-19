# 光储三相主电路与独立校验

本目录对应 PV 与 ESS 共接 PCC 的三相三线系统。两台变流器分别使用独立的理想直流源。单台容量为标幺基准，基频为 50 Hz。外部主程序给定每个区间的三相桥端电压和电网内电势，主电路求解器返回两支路的末端电流及 PCC 中点电压。三个相单元共用系数，各自保留电流状态。

## 从网表生成代码

- [pvess.cir](pvess.cir) 描述一相。VB 与 VP 表示两台变流器对相应浮动中性点的等效桥电压，VG 表示电网内电势。两侧滤波电感与集电线电感串联，中间无分支，按总串联值计入。网表中的三个电流均以流入 PCC 为正，因此电网电感 LG 的电流与计入电网的电流方向相反。
- [generate.py](generate.py) 使用仓库内 [MNA 求解器](../../../../tools/cctl_studio/mna_solver/mna_solver.py) 的 parse_netlist、assemble_symbolic_mna。每相有 7 个非参考节点、3 个理想电压源电流与 3 个电感电流。生成器对完整的 13 行描述符做隐式中点离散和拓扑专用符号消元，运算只用 GMP 已声明的 SymEngine 和 NumPy。
- [mna_coefficients.hpp](mna_coefficients.hpp) 是生成结果。头文件中没有固化电网参数或控制参数。[plant.hpp](plant.hpp) 维护每个仿真实例的状态，在参数或步长改变时调用 init，只更新系数。reset 接收两侧初始电流，在每次仿真开始时调用一次。不要在线路事件时重置电流。
- 主程序 [circuit.hpp](../sil/circuit.hpp) 提供两个理想桥的中心对齐 PWM 和共模去除逻辑。对每桥，设三相上管命令为 $s_a,s_b,s_c\in\{0,1\}$，则 $v_k=V_{dc}[s_k-(s_a+s_b+s_c)/3]$。各开关边沿合并入积分网格。电路求解器只看到相电压，未建模二极管正向压降、死区、器件寄生参数、零序回路、MPPT、直流电容动态或 LCL 并联电容。

## 数学模型与输出时刻

标幺电抗 $X$ 在微分式中的时间系数为 $L=X/(2\pi 50)$。两台等容量机组，SCR 基于总容量，故单台基值下 $|Z_g|=1/(2\,\mathrm{SCR})$。三条电感接至没有并联电容的 PCC，形成电感割集，三个电流中只有两个独立。初始电流按 $i_{Lg}=-i_B-i_P$ 约束，每步也对支路平均斜率施加此约束。

设 MNA 描述符为 $E\dot z=Az+Bu$。$S$ 将 $x=[i_B,i_P]^T$ 映射为三个电感初值，$T$ 选取代数变量。步长为 $h$。在电感列上使用平均斜率 $k$，在代数列上使用中点值 $w$。代入

$$
z_m=Sx_n+\frac h2 k+Tw,\qquad \dot i=k .
$$

在上式中 $k$ 已嵌入全部电感对应的行，代数变量所在的行取零。生成器把电感列改为 $E_j-hA_j/2$，其他列为 $-A_j$，右端为 $ASx_n+Bu_m$。PCC 的 KCL 行按 $\dot i_{Lg}+\dot i_B+\dot i_P=0$ 归一化。此写法避免对接近采样边界的短脉冲使用两项 $O(1/h)$ 变量相减。绝对电压源可置 $R_g=X_g=0$，生成器在电网行优先消去 PCC 电压。

每次 init 生成 $3\times5$ 系数矩阵，step 只执行三个相单元的矩阵乘法。输出时刻满足

$$
\begin{bmatrix}i_{B,n+1}\\ i_{P,n+1}\\v_{\mathrm{PCC},m}\end{bmatrix}
=H(h)\begin{bmatrix}i_{B,n}\\ i_{P,n}\\v_{B,m}\\v_{P,m}\\e_{g,m}\end{bmatrix}.
$$

PCC 电压为区间中点近似。主程序按每个区间的时长加权，再作为前一拍的平均值使用。两侧电流取边界样本。外部给定应为去共模后的三相电压，初始电流也应满足三相和为零。

独立检查另外选择回路电流 $x$，得到

$$
M\dot x+W x=\begin{bmatrix}v_B-e_g\\ v_P-e_g\end{bmatrix},
\quad M=\mathrm{diag}(L_B,L_P)+L_g\mathbf 1\mathbf 1^T,
\quad W=\mathrm{diag}(R_B,R_P)+R_g\mathbf 1\mathbf 1^T.
$$

该回路模型仅用于验证。在每个 PWM 边沿之间，两桥输出恒定，电网保持连续正弦。对 $-M^{-1}W$ 作模态分解，积分常量和正弦输入，得到分段解析基准。SCR 事件表示等效线路参数的重配置，两支路电流连续。能量残差按每个参数恒定区间的储能变化计算。线路切除造成的外部储能重分配、重燃或电弧没有纳入本模型。

## 复算

GMP 主实例构建启用 BUILD_TESTING 时会加入 pvess_plant_test。也可单独构建。以下 PowerShell 以本目录为工作位置，所有结果写入仓库外，示例使用 Visual Studio 2022。

~~~powershell
$dest = Join-Path $env:TEMP 'pvess-plant'
python -B generate.py --check
cmake -S . -B "$dest\build" -G "Visual Studio 17 2022" -A x64
cmake --build "$dest\build" --config Release
ctest --test-dir "$dest\build" -C Release --output-on-failure
python -B validate.py --exe "$dest\build\Release\pvess_plant_test.exe" --out $dest
python -B plot_checks.py --out $dest
~~~

如需重新生成系数，执行 python -B generate.py。修改拓扑时须同时核对生成器中的 KCL 行和消元顺序。plot_checks.py 支持 --font 指定本机已安装的中文字体。其他平台可将 --exe 指向相应的编译产物。

## 各项独立试验

1. 纯 C++ CTest 核验相同阻抗时的电压三等分、各支路电流方向以及切换强母线时的状态连续性。
2. 随机单步测试用 1024 组数据，其中 256 组为理想母线。对照独立两回路隐式中点解，电压和电流误差上限均设为 $10^{-10}$ pu。
3. frequency.csv 比较连续完整 MNA、KCL 解析阻抗和 C++ 五个基向量恢复的离散传递矩阵。共 213 个物理相频率，范围 1 Hz 至 5 kHz。每个频点包含三路输入到三路输出共九个通道，分别检查每拍 1、8、16、40 子步。频率指静止坐标系中的电气频率，不能直接当作控制闭环在同步坐标系中的特征根频率。
4. multisine.csv 由 C++ 时域计算获得。针对 SIL 支路，每个电压端口独立注入 14 个整 Hz 的多正弦分量，单分量幅值 0.002 pu。以 160 kHz 推进，前 1 s 等待暂态衰减，后 1 s 取相干 FFT。电流比激励中心超前半个步长，提取频响时对齐。第 3、4 项的 8 子步门槛同时要求 500 Hz 内的最大幅值相对偏差低于 0.01%、相位绝对偏差低于 0.01°。
5. waveform.csv 采用 800 V 直流、400 V 交流线电压基值、20 kHz 开环 PWM，储能和光伏支路电抗分别为 0.115、0.050 pu，电阻均为 0.01 pu。负 20 ms 开始，0 ms 时 SCR 从 2.5 降至 1.6，正 40 ms 结束。按事件前 PCC 额定电压和 0.60、0.85 pu 的两侧电流构造固定桥电压指令与电网内电势。检查六路电流在每个边沿和均匀子步后的误差，8 子步时要求小于 $10^{-5}$ pu。此独立试验不运行控制器，初始工作点也可与闭环试验不同。
6. validation.json 汇总三组支路的幅相偏差、PWM 细化误差、三相和、区间能量残差。检验门槛为本例数值回归要求，不能据此断言实际器件或完整 SIL 闭环满足同等误差。

| 频响标签 | 储能支路电抗 pu | 光伏支路电抗 pu | 总容量 SCR |
|---|---:|---:|---:|
| near | 0.110 | 0.050 | 1.6 |
| B | 0.150 | 0.080 | 1.5 |
| sil | 0.115 | 0.050 | 1.6 |

