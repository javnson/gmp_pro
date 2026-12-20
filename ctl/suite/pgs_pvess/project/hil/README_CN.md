# 光储双变流器并网矩阵回放

[English](README.md)

本项目将 [CCTL 三相电路](../cctl/hw/circuit.hpp)中的电气对象导出给 [FPGA 生成器](../../../../../tools/cctl_studio/fpga)。储能桥和光伏桥分别通过独立的滤波电感连接到公共耦合点 PCC。PCC 并联一条电容与阻尼电阻串联的支路，经电网 RL 支路接戴维南电压源。三相参数对称，三线制模型消去零序。

## 电路与工况

`case.py` 从套件 SDPE 读取控制频率、电网频率和每周期基步数。当前控制及开关频率为 20 kHz，电网频率为 50 Hz。每周期 50 个等长子步，每步 1 µs。两台变流器等容量，分别使用 800 V 理想直流电源。交流电压基值取相电压峰值 `400 sqrt(2/3) V`，电流及阻抗按单机容量标幺。

| 标幺参数 | 储能 | 光伏 | 电网或电容 |
| --- | ---: | ---: | --- |
| 初始 d 轴电流 | 0.60 | 0.85 | 由 PCC 节点电流方程确定 |
| 支路电阻 | 0.01 | 0.01 | 电网 X/R = 10 |
| 支路电抗 | 0.115 | 0.05 | `Xg = 0.5 / (SCR sqrt(1 + 0.1²))` |
| 电容电纳与阻尼电阻 | | | `Bc = 0.06`，`Rc = 0.10` |

状态按储能电流、光伏电流、电网电流、电容电压的顺序排列，每一项包含 αβ 两个分量。电网电流以流向电网为正。六个输入依次为两台桥和网侧电源的 αβ 电压。令 `ic = iess + ipv − ig`，`vpcc = vc + Rc ic`，用归一化时间 `τ = 2π f t` 写出每一轴的方程。

```text
Xess diess/dτ = vess − Ress iess − vpcc
Xpv  dipv/dτ  = vpv  − Rpv ipv   − vpcc
Xg   dig/dτ   = vpcc − Rg ig     − vg
Bc   dvc/dτ   = ic
```

将方程写成 `E dx/dτ = F x + G u`，取 `h = 2π f Δt`，隐式中点法给出 `(E − hF/2) [A B] = [E + hF/2, hG]`。每种 SCR 对应一张 8 × 14 矩阵。初始 SCR 为 2.5，电网电源相量按初始工况确定并保持。2 ms 时切换到 SCR 1.85，首个新矩阵子步的索引为 2000，状态连续。因此回放至少 2001 步才能观察到这次事件。

主机保持初始工作点的 dq 电压指令，采用居中零序注入，将 PWM 边沿取整至基步边界，半周期有 25 个计数。当前工况忽略死区，未启用边沿自适应插帧。它验证电网强度改变时的状态递推，GFL/GFM 控制切换、ADC 交互和实时闭环仍需单独验证。

## 从仓库根目录运行

需要 Python 3.10 或更高版本、NumPy、GMP 的 SDPE 依赖、CMake 3.20 或更高版本和 C++17 编译器。最后一行还需要 Icarus Verilog 和一个全新的仓库外目录。示例阈值 0.001 表示各状态绝对最大误差不得超过各自峰值的 0.1%，使用前应按目标精度设置。

```powershell
$build = Join-Path $env:TEMP "gmp-pvess-reference"
cmake -S ctl/suite/pgs_pvess/project/hil -B $build
cmake --build $build --config Release
ctest --test-dir $build -C Release -V
python -B -m tools.cctl_studio.fpga.build pvess --steps 8192 --limit 0.001 --out "$env:TEMP/gmp-pvess-rtl"
```

`build(steps)` 返回双精度矩阵、逐拍输入和矩阵编号、初始状态及各拍结束后的完整轨迹。CTest 独立执行原套件 C++ PWM 与 LC 求解器，比较 16,384 个子步。两桥电压投影容差为 2 × 10⁻¹⁴ pu，八个状态容差为 5 × 10⁻¹¹ pu。定点和 RTL 分别验收。实时性和 PCIe 吞吐仍以实板测试为准。
