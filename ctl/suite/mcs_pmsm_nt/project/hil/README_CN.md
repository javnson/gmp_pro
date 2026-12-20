# 永磁同步电机及逆变桥矩阵回放

[English](README.md)

[FPGA 生成器](../../../../../tools/cctl_studio/fpga)可分别验证电机本体和逆变桥。第二个工况在双精度主机上联立运行电机与开关电路，生成每拍的输入和拓扑编号。回放时，硬件接收预先记录的激励，自行递推并返回状态轨迹。

| 工况名 | 导出程序 | 4096 步时的矩阵形状 | 主机计算量 |
| --- | --- | --- | --- |
| `pmsm` | [case.py](case.py) | 1 × 4 × 9 | PWM、Park 变换及转速电流乘积 |
| `pmsm_mna` | [mna_case.py](mna_case.py) | 4 × 23 × 31 | PWM、拓扑选择、电机反馈及物理端口输出 |

## 运行工况

参数来自 CCTL 目标和 SM060R20B30MNAD 电机预设。电机静止起动，初始电流为零。母线 48 V，互补居中 PWM 忽略死区，采用 `vd = 0.75 V`、`vq = 3 V` 的固定指令。20 kHz 控制周期为 50 µs，每个载波周期包含 500 个 100 ns 子步。为在短记录内覆盖负载阶跃，将 0.02 N·m 负载的投入时刻从套件默认的 0.5 s 提前到 100 µs。本工况未接入速度环或电流环。

无凸极电机的 `R = 0.165 Ω`、`Ld = Lq = 0.45 mH`、极对数 `p = 4`、`ψ ≈ 0.006684395 Wb`。转动惯量为 `4.97 × 10⁻⁵ kg·m²`，黏性摩擦为 `247.3 × 10⁻⁶ N·m·s/rad`。前向欧拉法以当前状态计算全部导数。

```text
did/dt = (vd − R id) / L + ωe iq
diq/dt = (vq − R iq − ωe ψ) / L − ωe id
dωm/dt = (1.5 p ψ iq − B ωm − TL) / J
dθm/dt = ωm
ωe = p ωm
```

四个状态依次为 d、q 轴电流（A）、机械转速（rad/s）和连续机械角（rad）。五个输入为 `vd, vq, ωe iq, ωe id, TL`。小规模工况由主机根据理想桥臂电压和双精度轨迹计算这五个输入。FPGA 在子步间连续递推，没有用主机轨迹替换状态。两个乘积来自回放，因此尚未计入状态量化对后续乘积的影响。

## 逆变桥及采样电路

附加工况直接调用 GMP MNA 求解器处理 [PMSM.CIR](../cctl/hw/PMSM.CIR)。六个开关导通电阻均采用 SDPE 中 BSC040N10NS5 的 3.4 mΩ，VS1 从网表默认 5 V 改为目标母线电压，保留三路 1.65 V 偏置源。启动时全部关断，采用后向欧拉法运行 200 个 1 ns 短步。结束状态作为正常步回放的第零个采样点。

此后每个 100 ns 子步由双精度主机提供电机三相电流和六路开关信号，并把求得的相端电压反馈给电机。前 4096 步访问的计算索引为 91、253、271 和 273，只将本次轨迹实际用到的矩阵装入硬件。主电路方程为 `x' = [A B bias] [x u 1]ᵀ`，七个模拟输入按求解器端口顺序排列。23 个降阶坐标沿用求解器的基底，不能直接当作传感器电压。物理端口由 `y = C x' + D u + offset` 还原。

4096 步 CTest 同时检查 Q29 状态和物理端口直接还原的误差，示例峰值相对阈值均为 0.001。主机使用量化后的状态和输入，以双精度计算输出方程。独立量化三相电流后，微小的残差会在中性点 1 MΩ 电阻 R11 上形成电压偏移。测试同时报告直接还原和强制 `ic = −ia − ib` 两种读出方式的端电压误差。后一项仅调整输出计算，保留原定点状态轨迹及直接还原的验收结果。

## 从仓库根目录运行

需要 CMake 3.20 或更高版本、C++17 编译器、Python 3.10 或更高版本及 NumPy。附加 MNA 对照测试需要 Eigen，可通过 `-DEIGEN3_INCLUDE_DIR=...` 指向包含 `Eigen/Dense` 的文件夹。仅测试小规模 C++ 电机时使用 `-DGMP_HIL_MNA=OFF`。运行 RTL 还需 Icarus Verilog 及全新的仓库外目录，示例精度阈值可按需求调整。

```powershell
$build = Join-Path $env:TEMP "gmp-pmsm-reference"
cmake -S ctl/suite/mcs_pmsm_nt/project/hil -B $build -DGMP_HIL_MNA=ON
cmake --build $build --config Release
ctest --test-dir $build -C Release -V
python -B -m tools.cctl_studio.fpga.build pmsm --steps 8192 --limit 0.001 --out "$env:TEMP/gmp-pmsm-rtl"
python -B -m tools.cctl_studio.fpga.build pmsm_mna --rows 23 --inputs 8 --banks 4 --depth 4096 --steps 4096 --limit 0.001 --out "$env:TEMP/gmp-pmsm-mna-rtl"
```

小规模工况用 [CCTL pmsm_cs](../../../../../cctl/component/circuit_model/pmsm_cs.hpp) 比较 16,384 步，各状态按本身 SI 单位计算的绝对容差为 5 × 10⁻¹¹。附加测试在外部构建目录生成匹配的 Eigen C++ 求解器与矩阵归档，逐一核对 4096 步的拓扑编号、主电路状态、13 路物理端口和四个电机状态，状态绝对容差 10⁻⁹，端口容差 10⁻⁸。两套求解程序共享 MNA 系数。这一对照验证递推和电机耦合逻辑。电路模型的物理精度、实板时序及在线闭环表现需要单独测试。
