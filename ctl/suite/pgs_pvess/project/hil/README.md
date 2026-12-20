# PV and battery grid matrix replay

[简体中文](README_CN.md)

This project exports the three-wire electrical plant in [the CCTL circuit](../cctl/hw/circuit.hpp) to the [FPGA generator](../../../../../tools/cctl_studio/fpga). Two independent switched bridges supply one PCC through their own filter inductors. A shared series RC branch shunts the PCC. The grid is a Thévenin source behind RL. The export assumes symmetric branches and removes zero sequence.

## Electrical model

`case.py` reads the carrier, grid frequency and base interval count from the suite's SDPE requirements. The current profile uses a 20 kHz carrier, a 50 Hz grid and 50 uniform intervals per carrier. Each interval is 1 µs. The bridge ratings are equal. Phase peak voltage base is `400 sqrt(2/3) V` and each bridge has an ideal 800 V DC source. Currents and impedances use the individual converter rating.

| Quantity in pu | ESS | PV | Grid or capacitor |
| --- | ---: | ---: | --- |
| Initial d-axis current | 0.60 | 0.85 | From KCL at the PCC |
| Branch resistance | 0.01 | 0.01 | Grid X/R = 10 |
| Inductive reactance | 0.115 | 0.05 | `Xg = 0.5 / (SCR sqrt(1 + 0.1²))` |
| Capacitor susceptance and damping resistance | | | `Bc = 0.06` and `Rc = 0.10` |

The state vector contains αβ pairs of ESS current, PV current, grid current and capacitor voltage. Grid current flows toward the external source. The six inputs are the αβ voltages of both bridges and the grid source. With `ic = iess + ipv − ig` and `vpcc = vc + Rc ic`, the four equations on either axis use normalized time `τ = 2π f t`.

```text
Xess diess/dτ = vess − Ress iess − vpcc
Xpv  dipv/dτ  = vpv  − Rpv ipv   − vpcc
Xg   dig/dτ   = vpcc − Rg ig     − vg
Bc   dvc/dτ   = ic
```

For `E dx/dτ = F x + G u` the implicit midpoint update solves `(E − hF/2) [A B] = [E + hF/2, hG]` with `h = 2π f Δt`. Each SCR gives an 8 × 14 matrix. The source phasor is set once at SCR 2.5. The bank changes to SCR 1.85 at 2 ms, before interval 2000 with zero-based indexing. All states carry through. Use at least 2001 steps to include the event.

The host holds dq voltage commands at the initial operating point, applies centered common-mode injection and rounds the PWM edges to the step grid. This gives 25 counts per half-carrier. There is no dead time or adaptive edge subdivision. The experiment measures state recursion under a grid-strength change. A controller transition, ADC exchange and live closed-loop operation require separate tests.

## Run from the repository root

Use Python 3.10 or later with NumPy and the GMP SDPE dependencies, CMake 3.20 or later and a C++17 compiler. The last command also needs Icarus Verilog and a fresh external output directory. The example limit is a ratio of 0.001, or 0.1% of each state peak. Set it to the required accuracy before qualification.

```powershell
$build = Join-Path $env:TEMP "gmp-pvess-reference"
cmake -S ctl/suite/pgs_pvess/project/hil -B $build
cmake --build $build --config Release
ctest --test-dir $build -C Release -V
python -B -m tools.cctl_studio.fpga.build pvess --steps 8192 --limit 0.001 --out "$env:TEMP/gmp-pvess-rtl"
```

`build(steps)` returns double matrices, an input and bank index for each interval, and the initial state followed by the post-step trajectory. CTest independently runs the suite's C++ PWM and LC solver for 16,384 steps. It checks every projected bridge voltage within 2 × 10⁻¹⁴ pu and all eight states within 5 × 10⁻¹¹ pu. The fixed-point and RTL checks run separately. Their pass criteria do not establish real-time operation or PCIe throughput.
