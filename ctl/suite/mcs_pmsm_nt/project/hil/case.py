"""Replay the current-source PMSM in mcs_pmsm_nt at its physical plant step.

The host evaluates PWM, the Park transform and the two bilinear products.
The matrix engine integrates both winding currents and the mechanical states.
"""

import json
import math
from pathlib import Path

import numpy as np


SUITE = Path(__file__).resolve().parents[2]
LOAD_CARRIER = 2


def parameters():
    """Read the CCTL target and its selected motor from SDPE sources in SI units."""
    target = SUITE / "project/cctl/sdpe_mgr/sdpe_requirement.json"
    config = json.loads(target.read_text(encoding="utf-8-sig"))
    bindings = {r["macro"]: r["binding"] for r in config["requirements"] if r["enabled"]}
    entity = "sm060r20b30mnad"
    motor = SUITE.parents[1] / "hardware_preset/sdpe_src/pmsm_motor" / f"{entity}.json"
    preset = json.loads(motor.read_text(encoding="utf-8-sig"))["parameters"]

    def value(macro):
        item = bindings[macro]
        if "export" in item:
            name, field = item["export"].split(".")
            if name != entity:
                raise ValueError("unrecognized PMSM preset")
            return float(str(preset[field]).removesuffix("f"))
        for key in ("literal", "number", "parameter"):
            if key in item:
                return float(item[key])
        raise ValueError(f"unsupported binding for {macro}")

    if value("CCTL_SIM_PMSM_INTEGRATION_ORDER") != 1:
        raise ValueError("the matrix export requires CCTL forward Euler integration")
    ld, lq = value("MOTOR_PARAM_LD"), value("MOTOR_PARAM_LQ")
    if ld != lq:
        raise ValueError("the four-state motor export requires a non-salient rotor")
    return dict(dt=value("CCTL_SIM_PLANT_STEP_S"), carrier=value("CCTL_SIM_CONTROL_FREQUENCY_HZ"),
                vdc=value("CCTL_SIM_DC_BUS_V"), load=value("CCTL_SIM_LOAD_TORQUE_NM"),
                startup=int(value("CCTL_SIM_STARTUP_SHORT_STEPS")),
                r=value("MOTOR_PARAM_RS"), l=ld, psi=value("MOTOR_PARAM_FLUX"),
                pairs=value("MOTOR_PARAM_POLE_PAIRS"), inertia=value("MOTOR_PARAM_INERTIA") * 1e-7,
                friction=value("MOTOR_PARAM_FRICTION") * 1e-6)


def _matrix(p):
    """Forward Euler of the SPMSM windings, rotor speed and unwrapped angle."""
    dt, l, r, psi, pairs = (p[k] for k in ("dt", "l", "r", "psi", "pairs"))
    inertia, drag = p["inertia"], p["friction"]
    # Last five columns are vd, vq, omega_e*iq, omega_e*id, load torque.
    m = np.eye(4, 9)
    m[0, [0, 4, 6]] = [1 - dt * r / l, dt / l, dt]
    m[1, [1, 2, 5, 7]] = [1 - dt * r / l, -dt * pairs * psi / l, dt / l, -dt]
    m[2, [1, 2, 8]] = [dt * 1.5 * pairs * psi / inertia, 1 - dt * drag / inertia, -dt / inertia]
    m[3, 2] = dt
    return m


def _width(angle, dc, count):
    """Centered PWM, hold a 0.75 V d and 3 V q command for one carrier."""
    alpha = 0.75 * math.cos(angle) - 3.0 * math.sin(angle)
    beta = 0.75 * math.sin(angle) + 3.0 * math.cos(angle)
    abc = np.array([alpha, -0.5 * alpha + math.sqrt(0.75) * beta, -0.5 * alpha - math.sqrt(0.75) * beta])
    duty = np.clip(0.5 + (abc - 0.5 * (abc.max() + abc.min())) / dc, 0.0, 1.0)
    return np.floor(duty * (count // 2) + 0.5).astype(np.int64)


def trajectory(steps, inverter=None):
    """Generate independent nonlinear double reference and the replay stimuli."""
    if not isinstance(steps, int) or steps <= 0:
        raise ValueError("steps must be a positive integer")
    p = parameters()
    dt, l, r, psi, pairs = (p[k] for k in ("dt", "l", "r", "psi", "pairs"))
    dc, drag, inertia = p["vdc"], p["friction"], p["inertia"]
    count = round(1.0 / (dt * p["carrier"]))
    if count < 2 or count % 2 or not math.isclose(dt * count * p["carrier"], 1.0):
        raise ValueError("expected an even integer number of plant steps per PWM period")

    inputs = np.empty((steps, 5))
    states = np.zeros((steps + 1, 4))
    gates = np.empty((steps, 3), dtype=np.int64)
    for k in range(steps):
        i_d, i_q, speed, angle = states[k]
        theta, omega = pairs * angle, pairs * speed
        if k % count == 0:
            width = _width(theta, dc, count)
        gates[k] = abs(2 * (k % count) + 1 - count) < 2 * width
        if inverter is None:
            a, b, c = gates[k] * dc
        else:
            a, b, c = inverter(k, gates[k], states[k])
        alpha = (2 * a - b - c) / 3
        beta = (b - c) / math.sqrt(3)
        sine, cosine = math.sin(theta), math.cos(theta)
        vd, vq = alpha * cosine + beta * sine, -alpha * sine + beta * cosine
        load = p["load"] if k >= LOAD_CARRIER * count else 0.0
        inputs[k] = [vd, vq, omega * i_q, omega * i_d, load]
        states[k + 1] = [
            i_d + dt * ((vd - r * i_d) / l + omega * i_q),
            i_q + dt * ((vq - r * i_q - omega * psi) / l - omega * i_d),
            speed + dt * (1.5 * pairs * psi * i_q - drag * speed - load) / inertia,
            angle + dt * speed,
        ]
    return dict(name="pmsm", matrices=_matrix(p)[None], inputs=inputs,
                bank=np.zeros(steps, dtype=np.int64), initial=states[0].copy(), states=states, dt=dt,
                labels=["id_A", "iq_A", "omega_m_rad_s", "theta_m_rad"],
                input_labels=["vd_V", "vq_V", "omega_e_iq_A_s", "omega_e_id_A_s", "load_Nm"]), gates


def build(steps: int = 4096) -> dict:
    """Export one [A|B] bank and the host-generated inputs for matrix replay."""
    return trajectory(steps)[0]
