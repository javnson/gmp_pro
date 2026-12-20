"""Generate and check the independent C++ inverter and motor reference."""

import argparse
import io
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

import mna_case


def generate(directory):
    """Keep the matching C++ solver and coefficient archive in the build tree."""
    directory.mkdir(exist_ok=True, parents=True)
    data = directory / "PMSM.json"
    data.write_text(json.dumps(mna_case.circuit(), separators=(",", ":")), encoding="utf-8")
    subprocess.run([sys.executable, "-B", mna_case.SOLVER / "euler_codegen.py", data,
                    directory, "--backend", "eigen"], check=True)


def verify_ports(doc, case):
    """Project the Q29 state trace through the solver's double physical output equations."""
    sys.path.insert(0, str(mna_case.SUITE.parents[2]))
    try:
        from tools.cctl_studio.fpga.qualify import Geometry, prepare, quantize
    finally:
        sys.path.pop(0)
    geometry = Geometry(rows=23, inputs=8, banks=4, depth=len(case["bank"]), frac=29)
    report, _, _, x = prepare(case, geometry, 0.001)
    if not report["passed"]:
        raise AssertionError("Q29 state error or saturation exceeded the example threshold")
    scales = np.array(report["input_scale"])
    quantized = quantize(case["inputs"] / scales, geometry.frac).astype(float)
    u = np.ldexp(quantized, -geometry.frac) * scales
    with mna_case._solver() as solver:
        sim = solver.CircuitDataSimulator(doc)
    ports = [port["signal_index"] for port in doc["ports"]["outputs"]]

    def peak_errors():
        result = np.empty_like(case["outputs"])
        for h, index in enumerate(case["calculation_indices"]):
            data = sim.discrete_states[index]["normal"]
            select = case["bank"] == h
            signals = (x[1:][select] @ data["C"].T + u[select, :-1] @ data["D"].T
                       + data["output_bias"])
            result[select] = signals[:, ports]
        return np.max(np.abs(result - case["outputs"]), axis=0)

    # In the netlist, R11 (1 Mohm) converts a phase-current residual to a neutral shift.
    # This alternative projection only changes the readout, never the recorded trajectory.
    direct = peak_errors()
    a, b, c = [case["input_labels"].index(f"IPMSM1_{p}") for p in "ABC"]
    u[:, c] = -u[:, a] - u[:, b]
    balanced = peak_errors()
    for errors in (direct, balanced):
        if not np.all(errors <= 0.001 * np.max(np.abs(case["outputs"]), axis=0)):
            raise AssertionError(f"Q29 reconstructed port exceeds the example threshold: {errors}")
    print("Q29 state and port peak ratios", report["peak_ratio"],
          np.max(direct / np.max(np.abs(case["outputs"]), axis=0)))
    print("max terminal voltage error in V, direct / balanced", max(direct[-3:]), max(balanced[-3:]))


def verify(executable, steps=4096):
    """Compare the full power-stage recurrence, all ports and the nonlinear motor."""
    doc = mna_case.circuit()
    case = mna_case.replay(doc, steps)
    raw = subprocess.check_output([executable, str(steps)])
    ref = np.loadtxt(io.BytesIO(raw), ndmin=2)
    indices = np.asarray(case["calculation_indices"])
    np.testing.assert_array_equal(indices[case["bank"]], ref[:, 0])
    if len(indices) != 4:
        raise AssertionError("expected four visited calculation states")

    state = case["initial"].copy()
    replay = np.empty_like(case["states"][1:])
    for k, u in enumerate(case["inputs"]):
        state = case["matrices"][case["bank"][k]] @ np.concatenate((state, u))
        replay[k] = state
    n = replay.shape[1]
    np.testing.assert_allclose(case["states"][1:], ref[:, 1:n+1], atol=1e-9, rtol=0)
    np.testing.assert_allclose(replay, ref[:, 1:n+1], atol=1e-9, rtol=0)
    np.testing.assert_allclose(case["outputs"], ref[:, n+1:-4], atol=1e-8, rtol=0)
    np.testing.assert_allclose(case["motor_states"][1:], ref[:, -4:], atol=1e-9, rtol=0)
    print(steps, "steps, calculation states", indices.tolist())
    print("max absolute errors, MNA / ports / motor",
          np.max(np.abs(replay - ref[:, 1:n+1])),
          np.max(np.abs(case["outputs"] - ref[:, n+1:-4])),
          np.max(np.abs(case["motor_states"][1:] - ref[:, -4:])))

    verify_ports(doc, case)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--generate", type=Path)
    mode.add_argument("--verify", type=Path)
    args = parser.parse_args()
    if args.generate:
        generate(args.generate)
    else:
        verify(args.verify)
