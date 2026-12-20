"""Export the switched PMSM.CIR power stage with host-side motor feedback."""

from contextlib import contextmanager
import json
import math
from pathlib import Path
import runpy
import sys

import numpy as np


HERE = Path(__file__).resolve().parent
MOTOR = runpy.run_path(str(HERE / "case.py"))
SUITE = MOTOR["SUITE"]
SOLVER = SUITE.parents[2] / "tools/cctl_studio/mna_solver"


@contextmanager
def _solver():
    # CCTL's standalone solver imports its own sibling modules by name.
    sys.path.insert(0, str(SOLVER))
    try:
        import circuit_data
        if Path(circuit_data.__file__).resolve().parent != SOLVER:
            raise ImportError("another circuit_data module shadows GMP's MNA solver")
        yield circuit_data
    finally:
        sys.path.pop(0)


def circuit():
    """Regenerate from source. Avoid mixing a stale local archive with a newer netlist."""
    netlist = SUITE / "project/cctl/hw/PMSM.CIR"
    device = SUITE.parents[1] / "hardware_preset/sdpe_src/power_switch/bsc040n10ns5.json"
    ron = json.loads(device.read_text(encoding="utf-8-sig"))["parameters"]["rdson_ohm"]
    with _solver() as solver:
        model = solver.build_piecewise_model(
            solver.parse_netlist(netlist), {f"T{i}.Ron": float(ron) for i in range(1, 7)},
            retain_topology_details=False,
        )
        raw = solver.build_circuit_data(
            model, source_path=netlist, normal_step_s=MOTOR["parameters"]()["dt"],
            short_step_s=1e-9, method="backward_euler", matrix_tolerance=1e-12,
        )
        return solver.compact_circuit_data(raw)


def replay(doc, steps):
    """Run the coupled double model, then extract only the visited normal-step matrices."""
    p = MOTOR["parameters"]()
    with _solver() as solver:
        sim = solver.CircuitDataSimulator(doc)
    for _ in range(p["startup"]):
        sim.step_short({}, {"VS1": p["vdc"]})
    indices = {t["name"]: t["calculation_state_index"] for t in doc["topologies"]}
    mappings = {}
    matrices = []
    states = np.empty((steps + 1, len(sim.x)))
    states[0] = sim.x
    inputs = np.ones((steps, len(sim.external_inputs) + 1))
    bank = np.empty(steps, dtype=np.int64)
    outputs = np.empty((steps, len(doc["ports"]["outputs"])))

    def inverter(k, upper, state):
        i_d, i_q, _, angle = state
        theta = p["pairs"] * angle
        sine, cosine = math.sin(theta), math.cos(theta)
        alpha, beta = i_d * cosine - i_q * sine, i_d * sine + i_q * cosine
        sources = dict(VS1=p["vdc"], IPMSM1_A=alpha,
                       IPMSM1_B=-0.5 * alpha + math.sqrt(0.75) * beta,
                       IPMSM1_C=-0.5 * alpha - math.sqrt(0.75) * beta)
        gates = {f"PWM{i+1}": int(upper[i // 2]) ^ (i % 2) for i in range(6)}
        signals = sim.step_normal(gates, sources)
        outputs[k] = [signals[port["name"]] for port in doc["ports"]["outputs"]]
        index = indices[sim.last_topology]
        if index not in mappings:
            mappings[index] = len(matrices)
            m = sim.discrete_states[index]["normal"]
            matrices.append(np.column_stack((m["A"], m["B"], m["bias"])))
        bank[k] = mappings[index]
        states[k + 1] = sim.x
        inputs[k, :-1] = [sources.get(port["name"], port["default"]) for port in sim.external_inputs]
        return signals["VPMSM1_A"], signals["VPMSM1_B"], signals["VPMSM1_C"]

    motor, _ = MOTOR["trajectory"](steps, inverter)
    return dict(name="pmsm_mna", labels=doc["state"]["names"], dt=p["dt"],
                input_labels=[port["name"] for port in sim.external_inputs] + ["one"],
                matrices=np.stack(matrices), bank=bank, initial=states[0].copy(), states=states,
                inputs=inputs, calculation_indices=list(mappings), motor_states=motor["states"],
                output_labels=[port["name"] for port in doc["ports"]["outputs"]], outputs=outputs)


def build(steps: int = 4096) -> dict:
    """Return switched circuit matrices with the double host's recorded port inputs."""
    if not isinstance(steps, int) or steps <= 0:
        raise ValueError("steps must be a positive integer")
    return replay(circuit(), steps)
