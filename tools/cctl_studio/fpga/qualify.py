"""Scale each state independently and replay the actual feedback recurrence."""

from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class Geometry:
    rows: int = 8
    inputs: int = 6
    banks: int = 2
    lanes: int = 4
    frac: int = 29
    depth: int = 8192
    clock: int = 125_000_000

    def __post_init__(self):
        if any(type(v) is not int or v <= 0 for v in vars(self).values()):
            raise ValueError("positive integer geometry required")
        if self.frac > 30 or self.lanes > self.rows + self.inputs or self.depth < 2:
            raise ValueError("unsupported precision, lanes or depth")
        if self.rows * self.depth > 196608:
            raise ValueError("trace exceeds 1 MiB user BAR")
        if self.banks * self.rows * (self.rows + self.inputs) + self.rows + self.depth * (1+self.inputs) >= 2**30:
            raise ValueError("AXI address overflow")


def quantize(x, frac):
    """Round ties away from zero. Report overflow before any narrowing."""
    t = np.ldexp(np.asarray(x, dtype=np.float64), frac)
    q = np.copysign(np.floor(np.abs(t) + 0.5), t)
    if not np.isfinite(q).all() or np.any((q < -(2**31)) | (q >= 2**31)):
        raise ValueError("coefficient or sample cannot be represented")
    return q.astype(np.int64)


def replay(a, x0, u, banks, frac):
    """Accumulate exactly, round once per dot product, feed back the clipped state."""
    x = np.array(x0, dtype=np.int64)
    result = np.empty((len(u), len(x)), dtype=np.int64)
    vec = np.empty(a.shape[-1], dtype=np.int64)
    bias = 1 << (frac - 1)
    saturations = 0
    # The absolute product bound is checked before each int64 matrix operation.
    # Wider rows use Python integers, preserving the RTL guard bits.
    sums = [max(sum(abs(int(v)) for v in row) for row in matrix) for matrix in a]
    for k, bank in enumerate(banks):
        vec[:len(x)], vec[len(x):] = x, u[k]
        if sums[bank] * int(np.max(np.abs(vec))) + bias < 2**63:
            total = a[bank] @ vec
            raw = (total + bias - (total < 0)) >> frac
        else:
            raw = np.array([(t + bias - int(t < 0)) >> frac
                            for t in (sum(int(v)*int(z) for v, z in zip(row, vec)) for row in a[bank])],
                           dtype=object)
        saturations += np.count_nonzero((raw < -(2**31)) | (raw >= 2**31))
        x = np.clip(raw, -(2**31), 2**31-1).astype(np.int64)
        result[k] = x
    return result, int(saturations)


def prepare(case, g, limit):
    """Verify the double model and generate a DDR image. Limit is a ratio."""
    a, ref, u, x0 = [np.asarray(case[key], dtype=np.float64)
                     for key in ("matrices", "states", "inputs", "initial")]
    b = np.asarray(case["bank"])
    steps, m = u.shape
    n = len(x0)
    if not (0 < limit < 1 and 0 < case["dt"] < np.inf):
        raise ValueError("invalid error threshold or timestep")
    if not (0 < n <= g.rows and 0 < m <= g.inputs and 0 < steps <= g.depth
            and a.ndim == 3 and 0 < len(a) <= g.banks and a.shape[1:] == (n, n+m)
            and ref.shape == (steps+1, n) and x0.shape == (n,) and b.shape == (steps,)
            and b.dtype.kind in "iu" and b.min() >= 0 and b.max() < len(a)
            and len(case["labels"]) == n and len(case["input_labels"]) == m):
        raise ValueError("invalid or oversized state-space model")
    if not all(np.isfinite(t).all() for t in (ref, a, x0, u)):
        raise ValueError("nonfinite reference")
    predicted = np.einsum("tij,tj->ti", a[b], np.column_stack([ref[:-1], u]))
    if not np.array_equal(ref[0], x0) or not np.allclose(predicted, ref[1:], rtol=1e-11, atol=1e-12):
        raise ValueError("double trace does not implement the declared recurrence")
    peak = np.max(np.abs(ref), axis=0)
    scales = np.r_[peak, np.max(np.abs(u), axis=0)]
    scales[scales == 0] = 1.
    # Limit the scaled row coefficients without changing the error denominator.
    for _ in range(n+1):
        rowmax = np.max(np.abs(a) * scales, axis=(0, 2))
        scales[:n] = np.maximum(scales[:n], rowmax / (0.95 * 2**(31-g.frac)))
    scaled = a * scales / scales[:n, None]
    coeff = quantize(scaled, g.frac)
    initial = quantize(x0 / scales[:n], g.frac)
    stim = quantize(u / scales[n:], g.frac)
    result, clipped = replay(coeff, initial, stim, b, g.frac)
    approx = np.ldexp(np.vstack((initial, result)).astype(float), -g.frac) * scales[:n]
    delta = np.abs(approx - ref)
    error = delta.max(axis=0)
    # An identically zero state must remain exactly zero.
    rel = np.divide(error, peak, out=np.zeros_like(error), where=peak != 0)
    if np.any((peak == 0) & (error != 0)):
        raise ValueError("a state with zero reference peak became nonzero")
    accepted = bool((rel <= limit).all() and clipped == 0)
    report = dict(name=case["name"], geometry=vars(g), steps=steps, dt=case["dt"],
                  state_labels=case["labels"], input_labels=case["input_labels"],
                  state_scale=scales[:n].tolist(), input_scale=scales[n:].tolist(),
                  peaks=peak.tolist(), error_peak=error.tolist(), normalized_max=rel.tolist(),
                  worst_step=delta.argmax(axis=0).tolist(), peak_ratio=float(max(rel)),
                  saturation_count=clipped, limit=limit, passed=accepted)
    # The same physical shape can host smaller plants without a bitstream change.
    banks = np.zeros((g.banks, g.rows, g.rows+g.inputs), dtype="<i4")
    banks[:len(a), :n, :n] = coeff[:, :, :n]
    banks[:len(a), :n, g.rows:g.rows+m] = coeff[:, :, n:]
    tape = np.zeros((steps, g.inputs+1), dtype="<i4")
    tape[:, 0], tape[:, 1:m+1] = b, stim
    payload = np.concatenate((banks.ravel(), np.pad(initial, (0, g.rows-n)), tape.ravel())).astype("<i4")
    expected = np.pad(result, ((0, 0), (0, g.rows-n))).astype("<i4")
    return report, payload, expected, approx
