# GMP TPU fixed-point matrix engine

[简体中文](README_CN.md) · [Synthesizable RTL](gmp_tpu_matvec.sv) · [Self-checking bench](tb/gmp_tpu_matvec_tb.sv)

`gmp_tpu_matvec` evaluates one dense signed matrix-vector product per command. Store discrete-time plant matrices in banks, write the augmented vector `X = [state, sources, 1]` and select a bank for each switching state. Append a unity word only if the model includes an affine offset and the chosen format can represent it. A general matrix product can be evaluated by issuing successive columns of the right-hand matrix as vectors with feedback disabled.

The core has one synchronous clock domain. The surrounding design owns host registers, clock crossings, scheduling and DDR transfers. A bank holds one resident matrix locally. Preload from the host or DDR before launch. The engine has no direct dependence on PCIe, external RAM, a specific part, or generated multiplier IP.

## Dimensions and arithmetic

| Parameter | Default | Meaning |
|---|---:|---|
| `ROWS` | 8 | Output words per operation |
| `COLS` | 12 | Vector length including external inputs |
| `BANKS` | 1 | Resident matrices selected by a zero-based number |
| `LANES` | 4 | Parallel signed products issued per cycle |
| `WIDTH` | 32 | Two's-complement word width including sign |
| `FRAC` | 26 | Fractional bits shared by coefficients, vector and result |

All dimensions must be positive. Use `2 ≤ WIDTH ≤ 32` and `0 ≤ FRAC < WIDTH`. Keep elaboration-time sizes, products and the cycle count within the positive range of a 32-bit signed integer. Non-power-of-two lane counts and incomplete column groups are supported.

For stored integers `a` and `x`, real values equal the stored values divided by `2^FRAC`. For each output row, form `s = Σ a[j] × x[j]` in `2×WIDTH + ceil(log2(COLS))` signed bits. Shift right by `FRAC` after the complete sum, round to nearest with ties away from zero, then clamp to the signed `WIDTH`-bit range. The accumulator never truncates individual products. With `WIDTH=32` and `FRAC=26`, one LSB is `2^-26` and the range is `[-32, 32 − 2^-26]`. A repeated state update requires identical input and output scales for each feedback coordinate. Choose scales and check trajectory error against the floating reference at application level.

## Command contract

All active edges are rising edges. A write and a launch are mutually exclusive. Addresses and `cycles` are unsigned 32-bit values.

| Signal | Operation |
|---|---|
| `rst` | Synchronous high. Abort any operation, clear status and zero X and Y. Coefficient RAM is uninitialized. Load all required coefficients again before use. |
| `cfg_we` | Accept one scalar while idle. For `cfg_vector=0`, `cfg_bank` and `cfg_index = row × COLS + column` select a coefficient. For `cfg_vector=1`, `cfg_index` selects X and `cfg_bank` is ignored. Supply signed `cfg_data`. |
| `start` | Pulse for one idle clock. The core latches `bank` and `feedback`. The clock immediately after the final configuration write is legal. |
| `busy`, `done` | Busy covers all computation. A one-clock done pulse indicates committed results, with busy low. The next launch may be accepted at the next rising edge. |
| `feedback` | At completion, copy the first `min(ROWS,COLS)` results into X. Keep any remaining external inputs unchanged. Every row uses the same old X. |
| `result_index`, `result_data` | Combinational read. Select `0 … ROWS-1` when idle. Out-of-range reads return zero. During an operation some rows may already have changed. |
| `saturated` | Set if any row was clamped. Read at done. Cleared by the next accepted launch or reset. |
| `fault` | Sticky until reset. Reject busy writes or starts, simultaneous commands, invalid matrix banks and out-of-range writes. An ongoing operation continues. |
| `cycles` | Zero at launch and increments on busy clocks. Holds the measured count when idle. |

The non-stalling pipeline issues one group per clock. From accepted launch to done the latency in cycles is

```text
L = ROWS × ceil(COLS / LANES) + 9 + ceil(log2(LANES))
```

Minimum launch interval is `L + 1` clocks. The 8×14, two-bank, four-lane example has L = 43. At 250 MHz that is 172 ns from launch to done and at least 176 ns between launches. Transfer, bank loading, control and scheduler costs must be measured separately before reporting a host speedup.

## Reproduction

Use Python 3.10+ and Icarus Verilog (tested with 12.0). Run in PowerShell from this directory.

```powershell
$work = Join-Path $env:TEMP 'gmp-tpu-tests'
python -B tb/run_tests.py --work $work
```

The [runner](tb/run_tests.py) creates a fresh subdirectory for the summary CSV and per-case logs. The bench independently uses magnitude division with remainder. Checks cover both signed half ties, saturation, cancellation, multiple banks, partial groups, feedback, command rejection, reset in flight and exact latency. Thirteen configurations executed 950 operations, including the 8×14, four-lane HIL geometry at FRAC = 29. The example 8×14 instance also passed 74 operations in XSim with a Vivado 2022.2 post-route functional netlist. Define `GMP_TPU_POST_SYNTH` for that bench so the instantiated netlist has no parameter overrides.

For register-to-register timing, use an empty build folder and run the [Vivado script](tb/check_ooc.tcl) from a Vivado environment.

```powershell
$script = (Resolve-Path tb/check_ooc.tcl).Path
$build = Join-Path $env:TEMP ("gmp-tpu-ooc-" + [guid]::NewGuid())
New-Item -ItemType Directory $build | Out-Null
Push-Location $build
try {
    vivado -mode batch -source $script -tclargs xcku5p-ffvb676-1-i 4.0 8 14 2 4 32 26
    if ($LASTEXITCODE) { throw "Vivado failed" }
} finally { Pop-Location }
```

Arguments are part, period in ns, rows, columns, banks, lanes, width and fractional bits. The [timing fixture](tb/gmp_tpu_ooc.sv) adds boundary registers. The fixture's external package paths are excluded, and every path between registers inside the core and across its interface is timed. Vivado 2022.2 reported setup slack +1.119 ns and hold slack +0.042 ns after routing the example. The arithmetic core occupied 1,046 LUTs, 1,667 flip-flops and 16 DSPs with zero block RAM tiles. These are isolated implementation results. Confirm timing and end-to-end latency again in the complete shell on the board.
