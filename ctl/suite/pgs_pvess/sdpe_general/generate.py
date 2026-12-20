"""Generate only PVESS settings into an external build tree, common layer first."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

SUITE = Path(__file__).resolve().parents[1]
GMP = SUITE.parents[2]


def generate(target: str, output: Path) -> None:
    tool = GMP / "tools/SDPE_v2/sdpe.py"
    layers = [
        (SUITE / "sdpe_general", "sdpe_pgs_pvess_common_settings.h"),
        (SUITE / "project" / target / "sdpe_mgr", "ctrl_settings.h"),
    ]
    output.mkdir(parents=True, exist_ok=True)
    # A prior successful generation must never hide a missing output.
    with TemporaryDirectory(dir=output) as temp:
        headers = []
        for directory, name in layers:
            layer_dir = Path(temp) / directory.name
            spec = directory / "sdpe_requirement.json"
            project = json.loads(spec.read_text(encoding="utf-8-sig"))
            if project["output_header"] != name or project["suite"] != SUITE.name:
                raise ValueError(f"Inconsistent PVESS settings in {spec}")
            subprocess.run([sys.executable, "-B", str(tool), "generate-project-local",
                            str(spec), "--out", str(layer_dir)], check=True,
                           env={**os.environ, "GMP_PRO_LOCATION": str(GMP)})
            src = layer_dir / name
            content = src.read_text(encoding="utf-8-sig")
            if f'"{project["id"]}"' not in content or "PVESS_CONTROL_HZ" not in content:
                raise ValueError(f"Incomplete SDPE output for {spec}")
            headers.append((src, output / name))
        for src, dest in headers:
            if not dest.is_file() or dest.read_bytes() != src.read_bytes():
                src.replace(dest)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", choices=("cctl", "am243x"))
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    generate(args.target, args.output.resolve())
