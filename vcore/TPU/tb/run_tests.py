"""Build independent RTL configurations with Icarus and validate every PASS marker."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
import re
import subprocess
import tempfile

TOP = "gmp_tpu_matvec_tb"
TB = Path(__file__).resolve().parent
FIELDS = ("ROWS", "COLS", "BANKS", "LANES", "WIDTH", "FRAC")
# Include a single product, a rectangular feedback loop in both directions,
# non-power-of-two lane counts, lane padding, integer mode and signed Q31.
CONFIGS = (
    (1, 1, 1, 1, 8, 0),
    (1, 1, 2, 4, 32, 31),
    (2, 1, 2, 1, 16, 12),
    (3, 7, 3, 3, 18, 14),
    (7, 4, 2, 2, 16, 15),
    (4, 4, 1, 4, 32, 31),
    (8, 12, 1, 4, 32, 26),
    (8, 14, 2, 4, 32, 26),
    (8, 14, 2, 4, 32, 29),
    (8, 14, 2, 8, 32, 26),
    (12, 15, 8, 5, 24, 18),
    (16, 17, 1, 1, 32, 0),
    (16, 32, 2, 16, 32, 24),
)


def run(argv: list[str], folder: Path) -> str:
    """Fail with the compiler's or simulator's complete diagnostics."""
    result = subprocess.run(
        argv, cwd=folder, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, errors="replace", timeout=120, check=False,
    )
    if result.returncode:
        raise RuntimeError(f"{argv[0]} failed, code {result.returncode}\n{result.stdout}")
    return result.stdout


def check(config: tuple[int, ...], folder: Path) -> tuple[int, int]:
    """Compile, run and independently check transaction count and launch latency."""
    rows, cols, _, lanes, _, frac = config
    options = [f"-P{TOP}.{key}={value}" for key, value in zip(FIELDS, config)]
    image = "matvec.vvp"
    build = run([
        "iverilog", "-g2012", "-Wall", "-s", TOP, *options, "-o", image,
        str(TB.parent / "gmp_tpu_matvec.sv"), str(TB / f"{TOP}.sv"),
    ], folder)
    transcript = run(["vvp", image], folder)
    (folder / "test.log").write_text(build + transcript, encoding="utf-8")
    expected = (68 + (6 if frac else 0), rows * ((cols + lanes - 1) // lanes) + 9 + (lanes - 1).bit_length())
    marker = "PASS " + " ".join(f"{k.lower()}={v}" for k, v in zip(FIELDS, config))
    match = re.search(r"^" + re.escape(marker) + r" ops=(\d+) latency=(\d+)$", transcript, re.MULTILINE)
    if not match or tuple(map(int, match.groups())) != expected or "FATAL:" in transcript:
        raise ValueError(f"Incomplete or unexpected simulation for {config}\n{transcript}")
    print(match[0])
    return expected


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work", type=Path, required=True, help="Existing or new parent directory for run artifacts")
    args = parser.parse_args()
    root = args.work.resolve()
    root.mkdir(parents=True, exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix="matvec-", dir=root))
    print(f"Results in {folder}", flush=True)
    total = 0
    with (folder / "summary.csv").open("w", newline="", encoding="utf-8") as out:
        report = csv.writer(out)
        report.writerow((*FIELDS, "OPERATIONS", "LATENCY_CYCLES"))
        for index, config in enumerate(CONFIGS):
            case = folder / f"case-{index:02d}"
            case.mkdir()
            count, latency = check(config, case)
            report.writerow((*config, count, latency))
            total += count
    print(f"Validated {total} operations in {len(CONFIGS)} configurations")


if __name__ == "__main__":
    main()
