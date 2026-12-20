"""Check every substep against an independently executed CCTL model."""

import io
import subprocess
import sys

import numpy as np

from case import build


def verify(executable, steps):
    case = build(steps)
    raw = subprocess.check_output([executable, str(steps)])
    reference = np.loadtxt(io.BytesIO(raw), ndmin=2)
    np.testing.assert_allclose(case["inputs"][:, :4], reference[:, :4], atol=2e-14, rtol=0)
    reference = reference[:, 4:]
    if np.unique(case["bank"]).size != 2:
        raise AssertionError("both SCR banks must be exercised")
    np.testing.assert_allclose(case["states"][1:], reference, atol=5e-11, rtol=0)
    state = case["initial"].copy()
    peak = np.zeros_like(state)
    for i, u in enumerate(case["inputs"]):
        state = case["matrices"][case["bank"][i]] @ np.concatenate((state, u))
        peak = np.maximum(peak, np.abs(reference[i] - state))
    if not np.isfinite(peak).all() or np.max(peak) > 5e-11:
        raise AssertionError(f"matrix trajectory drifted from CCTL by {peak}")
    print(steps, "steps, maximum absolute error by state", dict(zip(case["labels"], peak.tolist())))


if __name__ == "__main__":
    verify(sys.argv[1], 16384)
