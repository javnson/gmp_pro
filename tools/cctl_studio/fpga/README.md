# FPGA matrix replay for CCTL Studio

[简体中文](README_CN.md) · [Fixed-point core](../../../vcore/TPU/README.md) · [KU5P shell](../../../vcore/vctl/hardware/FINC_KU5P/README.md) · [PVESS](../../../ctl/suite/pgs_pvess/project/hil/README.md) · [PMSM](../../../ctl/suite/mcs_pmsm_nt/project/hil/README.md)

Each step computes `x[k+1] = A[b[k]] [x[k], u[k]]`. The circuit state feeds back on chip. A host supplies a recorded input vector and topology selector per step. This checks arithmetic, latency and the last replay's entire state trace. Live ADC, controller feedback, PWM edge insertion and online topology selection remain outside this fixture.

## Qualification

Start in the GMP root with Python 3.10 or newer, NumPy, the suite dependencies and Icarus Verilog on PATH. Use fresh short directories outside GMP. The switched PMSM case uses the existing MNA Solver. Each suite documents its C++ reference checks.

```powershell
$env:PYTHONPATH = "$PWD/tools/cctl_studio"
$env:GMP_PRO_LOCATION = "$PWD"
$env:PYTHONDONTWRITEBYTECODE = '1'
python -B -m unittest discover -s tools/cctl_studio/fpga/tests
python -B -m fpga.build pvess --limit 0.001 --out E:/hil/pv
python -B -m fpga.build pmsm --limit 0.001 --out E:/hil/motor
python -B -m fpga.build pmsm_mna --limit 0.001 --out E:/hil/bridge --rows 23 --inputs 8 --banks 4 --steps 4096 --depth 4096
```

The default two-bank 8 × 14, four-lane, 8192-step image also hosts the zero-padded 4 × 9 motor. The bridge requires a separate image. The datapath uses signed 32-bit values with 29 fractional bits by default.

The generator checks the double recurrence. Diagonal state and input scales S and U start at the observed peaks. State scales grow where needed to represent `S⁻¹ A[b] diag(S,U)`. The fixed-point replay feeds back its own results, using a wide row accumulator and rounding ties away from zero once per result. The ratio of maximum absolute error to peak absolute double value must be at most `--limit` for every state, including the initial condition. A zero reference peak requires exact zero. Coefficient overflow and any saturation block release.

`qualification.json` includes scales, per-state errors and RTL counters. `trace.npz` contains both trajectories. Icarus runs two replays with DDR backpressure and checks every final state word. The release check binds the design and payload hashes and verifies HEX/BIN correspondence. Rerun for changed inputs. A pass applies to the recorded scenario. Timing is a separate test. Each replay reloads the initial state, so the first step includes initialization. The deadline in ticks is `floor(dt × 125 MHz)`, giving 12 ticks for 100 ns.

## Vivado 2022.2

```powershell
$tools = "$PWD/tools/cctl_studio/fpga"
$env:GMP_PYTHON = (Get-Command python).Source
$vivado = "C:/Xilinx/Vivado/2022.2/bin/vivado.bat"
Set-Location E:/hil/pv
& $vivado -mode batch -source "$tools/project.tcl" -tclargs E:/hil/pv build
```

`create` stops after project generation. `build` starts from a fresh project, implements the design, checks timing and writes `ku/ku.runs/impl_1/finc_ku5p_hil.bit` and `qspi0.bin`. The generator also accepts `--vivado` and `--create-only`. Inspect pin, DRC, CDC and timing reports. Stop DMA and release the device before reconfiguration. PCIe may need a fresh host enumeration.

```powershell
$io = "$tools/board_io.tcl"
$serial = "REPLACE_WITH_CABLE_SERIAL"
& $vivado -mode batch -source $io -tclargs probe $serial
& $vivado -mode batch -source $io -tclargs ram $serial ku/ku.runs/impl_1/finc_ku5p_hil.bit
```

Permanent deployment targets U2 only. Backup and verify also load a temporary SPI helper. Check the full 64 MiB backup first and retain it with its hash. The last two commands replace the boot image and trigger a warm FPGA reload. Use the verified original instead of `qspi0.bin` for recovery. Test cold boot separately.

```powershell
& $vivado -mode batch -source $io -tclargs backup $serial original.bin
& $vivado -mode batch -source $io -tclargs verify $serial original.bin
Get-FileHash original.bin
& $vivado -mode batch -source $io -tclargs program $serial qspi0.bin WRITE_QSPI0
& $vivado -mode batch -source $io -tclargs boot $serial
```

## PCIe and benchmarking

Use one trusted XDMA interface with access to user, h2c_0 and c2h_0. Windows expects device `10EE:9028`. After checking the ABI, dimensions and DDR calibration, the host overwrites DDR from offset zero with `payload.bin`, reads back and compares the entire payload, then prefetches it to local memory. Flash contains only the hardware configuration. Reload data after reset.

```powershell
python -B -m fpga.xdma
python -B -m fpga.xdma E:/hil/pv --repeats 10000 --timeout 180 --log E:/hil/pv/run.json
cmake -S $tools -B E:/hil/cpu -G "Visual Studio 17 2022" -A x64
cmake --build E:/hil/cpu --config Release
E:/hil/cpu/Release/gmp_hil_cpu.exe E:/hil/pv/cpu.bin
```

Pass the CPU median_ns as `--cpu-ns`. This reference computes only the active double dimensions and stores the trace. Report kernel ticks separately from upload, DDR check, prefetch, execution and readout. Poll timeouts cannot cancel a blocking OS I/O request. Counter and trace mismatch or saturation fails the test. Deadline misses are reported independently.

DDR uses little-endian 32-bit words in bank, row, column order, followed by the initial state and one zero-based selector plus input vector per step.

| BAR0 byte offsets | Purpose |
|---|---|
| 0x00 / 0x04 | 0x474D5001 and status bits 0..4 for busy, loaded, complete, fault and DDR ready |
| 0x08 | Write 1 to prefetch, 2 to run |
| 0x0C / 0x10 / 0x14 | Steps, repeats and per-step deadline |
| 0x18 / 0x1C | 64-bit elapsed ticks, low word first |
| 0x20 / 0x24 / 0x28 | Peak ticks, late steps and steps with saturation |
| 0x2C / 0x30 | Prefetch ticks and latest matrix latency |
| 0x34 through 0x4C | Rows, inputs, banks, fractional bits, depth, clock in Hz and lanes |
| 0x50 | Completed replays |
| 0x40000 onward | Final replay state words, time-major, readable after completion |
