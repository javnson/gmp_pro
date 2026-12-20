# PMSM and inverter matrix replay

[简体中文](README_CN.md)

The [FPGA generator](../../../../../tools/cctl_studio/fpga) accepts two related tests. The first integrates the motor. The second advances the switched bridge and its analog sensor network. The double host couples the motor and bridge when generating the second test. In both cases the hardware receives a recorded stimulus, updates its own state recursively and returns the trajectory.

| Generator name | Export | Matrices at 4,096 steps | Quantities evaluated by the host |
| --- | --- | --- | --- |
| `pmsm` | [case.py](case.py) | 1 × 4 × 9 | PWM, Park transform and products of current and speed |
| `pmsm_mna` | [mna_case.py](mna_case.py) | 4 × 23 × 31 | PWM, topology selection, motor feedback and physical outputs |

## Operating point

The profile uses the CCTL target and the SM060R20B30MNAD preset. The motor starts at rest with zero currents. The inverter uses a 48 V bus and complementary centered PWM without dead time. The command is `vd = 0.75 V` and `vq = 3 V`. Duty updates every 50 µs, with 500 plant steps of 100 ns per carrier. To test a torque step in a short capture, the 0.02 N·m load begins at 100 µs instead of the suite's 0.5 s. There is no speed or current regulator in this profile.

For the non-salient motor, `R = 0.165 Ω`, `Ld = Lq = 0.45 mH`, `p = 4` pole pairs and `ψ ≈ 0.006684395 Wb`. Inertia is `4.97 × 10⁻⁵ kg·m²` and viscous friction is `247.3 × 10⁻⁶ N·m·s/rad`. Forward Euler uses the current sample for every derivative.

```text
did/dt = (vd − R id) / L + ωe iq
diq/dt = (vq − R iq − ωe ψ) / L − ωe id
dωm/dt = (1.5 p ψ iq − B ωm − TL) / J
dθm/dt = ωm
ωe = p ωm
```

The four states are d and q currents in A, mechanical speed in rad/s and unwrapped mechanical angle in rad. The five inputs are `vd, vq, ωe iq, ωe id, TL`. In the small test the host computes these using the ideal complementary poles and the double trajectory. The FPGA never receives a replacement state between substeps. Replaying the two products omits the effect of quantization on future products.

## Power-stage experiment

The optional case calls GMP's MNA solver directly on [PMSM.CIR](../cctl/hw/PMSM.CIR). It overrides the six channel resistances with the SDPE BSC040N10NS5 value of 3.4 mΩ. It replaces the 5 V netlist default for VS1 with the target bus voltage, retaining the three 1.65 V bias sources. Backward Euler initializes the model with 200 gate-off intervals of 1 ns. The resulting state becomes sample zero of the normal-step replay.

For each 100 ns interval the double host supplies three phase currents from the motor, applies the six gates and feeds the resulting terminal voltages back to the motor. The first 4,096 steps visit calculation indices 91, 253, 271 and 273. Only visited matrices occupy the exported banks. The electrical update is `x' = [A B bias] [x u 1]ᵀ` with seven analog inputs in solver order. The 23 reduced coordinates use the solver's own basis. Interpreting a coordinate as a sensor voltage would give misleading errors. The physical readout uses `y = C x' + D u + offset`.

In the 4,096-step CTest, Q29 state replay and the direct physical port projection are each checked against a peak-relative limit of 0.001. The host evaluates the projection in double using the quantized states and port inputs. Independent current rounding leaves a small residual through the 1 MΩ neutral resistor R11. The test reports terminal voltage errors for this direct readout and for an alternative readout that enforces `ic = −ia − ib`. Only the readout changes. The hardware trajectory and the direct error check stay intact.

## Run from the repository root

Use CMake 3.20 or later, a C++17 compiler, Python 3.10 or later and NumPy. Enable the optional MNA test with Eigen headers available. Pass `-DEIGEN3_INCLUDE_DIR=...` pointing at the folder containing `Eigen/Dense` if needed. Use `-DGMP_HIL_MNA=OFF` for the small C++ test alone. The RTL commands need Icarus Verilog and fresh external output folders. Adjust the example limit to the required accuracy.

```powershell
$build = Join-Path $env:TEMP "gmp-pmsm-reference"
cmake -S ctl/suite/mcs_pmsm_nt/project/hil -B $build -DGMP_HIL_MNA=ON
cmake --build $build --config Release
ctest --test-dir $build -C Release -V
python -B -m tools.cctl_studio.fpga.build pmsm --steps 8192 --limit 0.001 --out "$env:TEMP/gmp-pmsm-rtl"
python -B -m tools.cctl_studio.fpga.build pmsm_mna --rows 23 --inputs 8 --banks 4 --depth 4096 --steps 4096 --limit 0.001 --out "$env:TEMP/gmp-pmsm-mna-rtl"
```

The small test compares 16,384 steps to [CCTL pmsm_cs](../../../../../cctl/component/circuit_model/pmsm_cs.hpp) within 5 × 10⁻¹¹ in each state's SI unit. The optional test generates a matching C++ Eigen solver and archive in the external build tree. It compares every topology index, all electrical states, 13 physical ports and all motor states for 4,096 steps. Its absolute tolerances are 10⁻⁹ for states and 10⁻⁸ for ports. Both solvers share MNA coefficients. The comparison checks replay and coupling, leaving circuit fidelity, hardware timing and live closed-loop behavior to separate tests.
