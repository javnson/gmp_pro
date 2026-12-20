"""Specialize the GMP MNA stamps for the three-inductor and series RC star."""
import argparse
from pathlib import Path
import re
import sys

import symengine as se

HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE.parents[5] / "tools" / "cctl_studio" / "mna_solver"))
from mna_solver import parse_netlist, assemble_symbolic_mna  # noqa: E402


def symbolic_kernel():
    d = assemble_symbolic_mna(parse_netlist(HERE / "pvess_lc.cir"))
    n = len(d.unknown_names)
    if n != 14 or d.input_names != ["VB", "VP", "VG"]:
        raise ValueError("Unexpected netlist structure")
    index = d.unknown_names.index
    cap, pcc = index("v(cap)"), index("v(pcc)")
    cells = [index(f"i(L{k})") for k in "BPG"]
    rows = [[d.A[i, j] for j in range(n)] + [d.B[i, j] for j in range(3)] for i in range(n)]

    def remove(row, col):
        pivot = rows[row][col]
        if not pivot or d.E[row, row] != 0:
            raise ValueError("Expected a nonzero algebraic pivot")
        x = [r / pivot for r in rows[row]]
        for i in range(n):
            fact = rows[i][col]
            if fact != 0:
                rows[i] = [a - fact * b for a, b in zip(rows[i], x)]

    # Remove independent sources, their branch currents, and the three
    # nodes between series R and L, preserving the physical current signs.
    for k in "bpg":
        v = index(f"v(e{k})")
        i = index(f"i(V{k.upper()})")
        remove(i, v)
        remove(v, i)
        j = index(f"v(r{k}_n)")
        remove(j, j)

    h = se.Symbol("dt") / 2
    # Sum the shunt KCL equations before eliminating the damping resistor.
    # Taking its zero limit now requires no division by zero at runtime.
    q = [a + b for a, b in zip(rows[cap], rows[pcc])]
    if any(x != 0 for j, x in enumerate(q) if j not in cells):
        raise ValueError("Expected a series shunt RC branch")
    a = [q[k] for k in cells]
    damping = 1 / rows[pcc][cap]
    h_over_c = h / d.E[cap, cap]
    z = damping + h_over_c
    # im_j = r_j * i_j + u_j * e_j + d_j * v_pcc.
    # Store midpoint coefficients and the voltage Schur complement.
    params = {}
    y = se.Integer(0)
    for j, k in enumerate(cells):
        if any(x != 0 for col, x in enumerate(rows[k]) if col not in (k, pcc, n + j)):
            raise ValueError("Expected an independent series source branch")
        denom = d.E[k, k] - h * rows[k][k]
        params[f"r{j}"] = d.E[k, k] / denom
        params[f"u{j}"] = h * rows[k][n + j] / denom
        params[f"d{j}"] = h * rows[k][pcc] / denom
        y += a[j] * params[f"d{j}"]
    params.update(z=z, inv=1 / (1 - z * y), dq=2 * h_over_c)
    return params, sum(v * i for v, i in zip(a, se.symbols("b p g")))


def expression(expr):
    code = re.sub(r"pow\(([^,]+), -1\)", r"(1.0 / (\1))", se.ccode(expr))
    if "pow(" in code:
        raise ValueError(f"Unsupported power {code}")
    return code


def header():
    params, kcl = symbolic_kernel()
    common, out = se.cse(list(params.values()))
    lines = [
        "// Generated from pvess_lc.cir by generate_lc.py with CCTL Studio MNA.",
        "#pragma once", "", "namespace pvess", "{", "namespace detail", "{",
        "struct LCKernel", "{",
        "    double " + ", ".join(params) + ";",
        "    void init(double RB, double LB, double RP, double LP, double RG, double LG,",
        "              double CF, double RC, double dt)",
        "    {",
    ]
    lines += [f"        const double {k} = {expression(x)};" for k, x in common]
    lines += [f"        {name} = {expression(v)};" for name, v in zip(params, out)]
    lines += [
        "    }", "",
        "    void advance(double& ib, double& ip, double& ig, double& vc, double& v,",
        "                 double vb, double vp, double vg) const", "    {",
        "        double b = r0 * ib + u0 * vb;",
        "        double p = r1 * ip + u1 * vp;",
        "        double g = r2 * ig + u2 * vg;",
        f"        v = (vc + z * ({expression(kcl)})) * inv;",
        "        b += d0 * v;",
        "        p += d1 * v;",
        "        g += d2 * v;",
        "        ib = 2 * b - ib;",
        "        ip = 2 * p - ip;",
        "        ig = 2 * g - ig;",
        f"        vc += dq * ({expression(kcl)});",
        "    }", "};", "} // namespace detail", "} // namespace pvess", "",
    ]
    return "\n".join(lines)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    path = HERE / "generated" / "lc_kernel.hpp"
    code = header()
    if parser.parse_args().check:
        if code != path.read_text(encoding="utf-8"):
            raise SystemExit("LC generated header mismatch")
    else:
        path.parent.mkdir(exist_ok=True)
        path.write_text(code, encoding="utf-8", newline="\n")
    print(path)
