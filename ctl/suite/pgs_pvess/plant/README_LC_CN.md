# LC 并网主电路

本目录的 `LCPlant` 是两台三相两电平桥共用 PCC 的无源电路求解器。两台桥的 PWM、电压限幅、控制器和零序投影均在调用方完成。每条支路的电阻和电抗按单台容量及 50 Hz 标幺化。网表 `pvess_lc.cir` 给出零序投影后的一相电路，三相由同一份无全局状态的系数独立计算。

## 使用约定

- `pvess::LCPlant::reset(b,p,g,c)` 初始化两台桥侧电感电流、电网电流和纯电容电压。实参均为长度 3 的数组，按 abc 排列。初值应无零序分量。`pcc` 在首次推进前无有效中点值。
- `init(rb,xb,rp,xp,rg,xg,bc,rc,dt)` 更新本段系数，保持全部状态。`xb,xp,xg,bc,dt` 必须严格大于零，电阻非负，`dt` 的单位为秒。每段 PWM 的时长不同时须在每段调用。电网切换在相邻区间的边界执行。
- `step(vb,vp,eg)` 以三组无零序的区间电压推进一个步长，桥端电压在区间内保持电平，电网输入取中点值。`ib,ip` 为桥到 PCC 的正向电流，`ig` 为 PCC 向电网的正向电流，`vc` 是纯电容电压。这四组量在区间末读取，`pcc` 为区间中点电压。
- 两台同规格串联 RC 浮星支路均直接接 PCC，每台每相取电纳 `bc/2`、电阻 `2*rc`。等值模型可恢复端口总电流。分别观察内部状态还要求两台初值一致。主例 `bc=0.06`、`rc=0.10`。`rc=0` 可用，去除整个电容支路时请使用 `plant.hpp` 中的 `Plant`。

## 生成器与计算路径

`generate_lc.py` 调用仓库中 `tools/cctl_studio/mna_solver/mna_solver.py` 的 `parse_netlist` 和 `assemble_symbolic_mna`，符号消去 14 个未知量中的代数量并生成 `lc_kernel.hpp`。先相加 PCC 和电容节点 KCL，再引入串联阻尼电阻压降，消除无阻尼情况下的除零。三条电感支路和一条电容支路由隐式中点法联立，三相共用一次标量消元系数。生成器面向当前固定拓扑，改变元件位置时需同步复核消元步骤。

```math
\begin{aligned}
i_C &= i_B+i_P-i_g,\qquad v=v_C+r_C i_C,\qquad c\dot v_C=i_C,\\
\ell_B\dot i_B &= v_B-r_B i_B-v,\quad
\ell_P\dot i_P = v_P-r_P i_P-v,\quad
\ell_g\dot i_g = v-r_g i_g-e_g.
\end{aligned}
```

其中 `ℓ=x/(2π·50)`，`c=bc/(2π·50)`。只需 C++17 即可直接使用现有生成头。重新生成或独立校验另需 Python、NumPy 和 SymEngine。验证环境为 Python 3.13、NumPy 2.1.3、SymEngine 0.14.1 和 Visual Studio 2022 x64。

## 独立复现

在本目录开启 PowerShell，`$out` 可更换为独立的结果目录。网表变更后先执行 `python -B generate_lc.py`，再运行以下校验。

```powershell
$out = Join-Path $env:TEMP 'pgs_pvess_lc_check'
python -B generate_lc.py --check
cmake -S . -B "$out\build" -G "Visual Studio 17 2022" -A x64
cmake --build "$out\build" --config Release
ctest --test-dir "$out\build" -C Release --output-on-failure
python -B validate_lc.py --exe "$out\build\Release\pvess_lc_test.exe" --out $out
```

- `test_lc.cpp` 以独立非零电源驱动三相支路，检查电感 KVL、电容 KCL、阻尼电阻压降、分段能量平衡、零序分量和网强切换。在无串阻与额定串阻下运行，并覆盖不同子区间长度。
- `validate_lc.py` 对比完整数值 MNA、独立连续 KVL、两个分列 RC 支路导纳和编译得到的离散映射。通过二进制流实际驱动 C++ 求解器作多正弦试验，按中点输入和端点状态校正相位。另外用连续模态分段解验证真实开关边沿与网强切换。
- `lc_validation.json` 汇总误差。`lc_frequency.csv` 是逐频点 15 通道最坏误差和耦合传递，`lc_multisine.csv` 是全部多正弦输入输出，`lc_modes.csv` 是连续极点及频响局部峰。`lc_wave_*.csv` 是三相验证中 A 相的区间级记录。

这里所有频率均为静止坐标下开环物理电路的交流频率。与控制器联合闭环仿真时需同时纳入旋转坐标变换、采样及控制延时。
