"""PVESS three-wire LC grid for fixed-step switched matrix replay."""

import json
import math
from pathlib import Path

import numpy as np


SUITE = Path(__file__).resolve().parents[2]
SCR = (2.5, 1.85)
XR = 10.0
XB, XP, RB, RP, BC, RC = 0.115, 0.05, 0.01, 0.01, 0.06, 0.10
IB, IP = 0.6, 0.85
BUS = 800.0 / (400.0 * math.sqrt(2.0 / 3.0))
EVENT_CARRIER = 40


def _setting(path, key):
    settings = json.loads((SUITE / path / "sdpe_requirement.json").read_text(encoding="utf-8-sig"))
    item = next(x for x in settings["requirements"] if x["macro"] == key and x["enabled"])
    return int(item["binding"]["number"])


def _xg(scr):
    # Equal converter ratings. Convert total SCR to the single-converter base.
    return 0.5 / (scr * math.sqrt(1.0 + XR ** -2))


def _cell(scr, omega_dt):
    """Eliminate the PCC node, then solve the implicit midpoint equations."""
    # x = [i_ess, i_pv, i_grid, v_cap] with grid current positive into the grid.
    # v_pcc = v_cap + Rc (i_ess + i_pv - i_grid).
    xg = _xg(scr)
    voltage = np.array([RC, RC, -RC, 1.0])
    a = np.diag([-RB, -RP, -xg / XR, 0.0])
    a[:2] -= voltage
    a[2] += voltage
    a[3] = [1.0, 1.0, -1.0, 0.0]
    b = np.diag([1.0, 1.0, -1.0, 0.0])[:, :3]
    energy = np.diag([XB, XP, xg, BC])
    mid = 0.5 * omega_dt * a
    ab = np.linalg.solve(energy - mid, np.column_stack((energy + mid, omega_dt * b)))
    # Duplicate each coefficient on alpha and beta. The PWM removes common mode.
    return np.kron(ab, np.eye(2))


def _axes(phasor, angles):
    ph = phasor * np.exp(1j * angles)
    return np.column_stack((ph.real, ph.imag))


def _bridge(command, carrier_angle, dc, count, steps):
    """Centered common-mode-injected PWM with edges on substep boundaries."""
    axes = _axes(command, carrier_angle)
    z = math.sqrt(3.0) / 2
    abc = axes @ np.array([[1, -0.5, -0.5], [0, z, -z]])
    offset = (abc.max(axis=1) + abc.min(axis=1)) * 0.5
    duty = np.clip(0.5 + (abc - offset[:, None]) / dc, 0.0, 1.0)
    width = np.floor(duty * (count // 2) + 0.5).astype(np.int64)
    k = np.arange(steps)
    gates = np.abs(2 * (k % count) + 1 - count)[:, None] < 2 * width[k // count]
    return gates @ (dc * (2.0 / 3) * np.array([[1, 0], [-0.5, z], [-0.5, -z]]))


def build(steps: int = 4096) -> dict:
    """Return the double trajectory and two [A|B] banks for the matrix engine."""
    if not isinstance(steps, int) or steps <= 0:
        raise ValueError("steps must be a positive integer")
    hz = _setting("sdpe_general", "PVESS_CONTROL_HZ")
    grid_hz = _setting("sdpe_general", "PVESS_GRID_HZ")
    count = _setting("project/cctl/sdpe_mgr", "PVESS_MNA_STEPS")
    if (hz, grid_hz) != (20000, 50) or count < 2 or count % 2:
        raise ValueError("expected 20 kHz / 50 Hz PVESS with an even MNA step count")
    dt = 1.0 / (hz * count)
    omega_dt = 2 * math.pi * grid_hz * dt
    matrices = np.stack([_cell(scr, omega_dt) for scr in SCR])

    cap = 1.0 / (1.0 + 1j * BC * RC)
    grid = IB + IP - 1j * BC * cap
    source = 1.0 - _xg(SCR[0]) * (1.0 / XR + 1j) * grid
    start = np.array([IB, 0.0, IP, 0.0, grid.real, grid.imag, cap.real, cap.imag])
    carrier = (np.arange((steps + count - 1) // count) + 0.5) * (count * omega_dt)
    inputs = np.column_stack((
        _bridge(1 + IB * complex(RB, XB), carrier, BUS, count, steps),
        _bridge(1 + IP * complex(RP, XP), carrier, BUS, count, steps),
        _axes(source, (np.arange(steps) + 0.5) * omega_dt),
    ))
    bank = (np.arange(steps) >= EVENT_CARRIER * count).astype(np.int64)
    states = np.empty((steps + 1, 8))
    states[0] = start
    for k, u in enumerate(inputs):
        states[k + 1] = matrices[bank[k]] @ np.concatenate((states[k], u))
    return dict(name="pvess", matrices=matrices, bank=bank, dt=dt, initial=start,
                inputs=inputs, states=states,
                labels=[f"{s}_{a}_pu" for s in ("i_ess", "i_pv", "i_grid", "v_cap") for a in ("alpha", "beta")],
                input_labels=[f"{s}_{a}_pu" for s in ("v_ess", "v_pv", "v_grid") for a in ("alpha", "beta")])
