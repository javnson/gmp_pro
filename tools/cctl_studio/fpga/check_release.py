"""Validate all numerical and RTL inputs before a FINC_KU5P build."""

import hashlib
import json
import math
from pathlib import Path
import sys
import struct


def digest_bytes(data):
    return hashlib.sha256(data).hexdigest()


def digest(path):
    return digest_bytes(path.read_bytes())


def files(out):
    root = Path(__file__).resolve().parents[3]
    board = root / "vcore/vctl/hardware/FINC_KU5P"
    paths = [out / "gmp_hil_axi.sv", out / "tb_hil.sv", root / "vcore/TPU/gmp_tpu_matvec.sv",
             board / "board.tcl", board / "finc_ku5p_hil.sv", board / "finc_ku5p.xdc"]
    return {p.name:digest(p) for p in paths}


def verify_hex(out):
    """Icarus and the optional lab fixture consume the same bytes as PCIe."""
    for stem in ("payload", "expected"):
        raw = (out / (stem + ".bin")).read_bytes()
        actual = (out / (stem + ".hex")).read_bytes()
        words = (f"{word:08x}\n".encode("ascii") for word, in struct.iter_unpack("<I", raw))
        if actual.replace(b"\r\n", b"\n") != b"".join(words):
            raise ValueError(f"changed HEX fixture: {stem}")


def check(out):
    q = json.loads((out / "qualification.json").read_text(encoding="utf-8"))
    if not (q["passed"] and q["rtl_passed"] and q["saturation_count"] == 0
            and 0 < q["limit"] < 1 and 0 < q["steps"] <= q["geometry"]["depth"]
            and 1 <= q["geometry"]["clock"] * q["dt"] + 1e-8 < 2**32
            and len(q["state_labels"]) == len(q["normalized_max"]) > 0
            and all(math.isfinite(v) and 0 <= v <= q["limit"] for v in q["normalized_max"])
            and max(q["normalized_max"]) == q["peak_ratio"]):
        raise ValueError("qualification gate failed")
    if q["geometry"]["clock"] != 125000000:
        raise ValueError("the board clock must match the XDMA IP configuration")
    if (digest(out/"payload.bin") != q["payload_sha256"]
            or digest(out/"expected.bin") != q["oracle_sha256"] or files(out) != q["source_sha256"]):
        raise ValueError("qualified sources or vectors changed. Rerun the generator.")
    verify_hex(out)
    sim = q.get("simulation", {})
    if (not isinstance(sim, dict) or any(type(sim.get(k)) is not int or sim[k] < 1
            for k in ("ticks", "replays", "worst_ticks")) or sim["ticks"] % sim["replays"]):
        raise ValueError("invalid simulation counters")
    return q


if __name__ == "__main__":
    print("Qualified", check(Path(sys.argv[1]))["name"])
