#pragma once

#include "lc_kernel.hpp"

namespace pvess
{
// Three independent phase cells, driven by zero-sequence-free source voltages.
struct LCPlant
{
    double ib[3]{}, ip[3]{}, ig[3]{}, vc[3]{}, pcc[3]{};

    // Grid current flows from PCC to grid. vc is the voltage on the ideal
    // capacitor, downstream of the damping resistor. All four states are
    // boundary values, while pcc is the last interval's midpoint voltage.
    void reset(const double *b, const double *p, const double *g, const double *c)
    {
        for (int j = 0; j < 3; ++j)
        {
            ib[j] = b[j];
            ip[j] = p[j];
            ig[j] = g[j];
            vc[j] = c[j];
            pcc[j] = 0.0;
        }
    }

    // Single-converter pu base at 50 Hz. bc and rc represent the combined
    // shunt branch. Require xb, xp, xg, bc and dt > 0. rc may be zero.
    // Updating the step or the grid preserves the state.
    void init(double rb, double xb, double rp, double xp, double rg, double xg,
              double bc, double rc, double dt)
    {
        constexpr double omega = 314.159265358979323846;
        cell.init(rb, xb / omega, rp, xp / omega, rg, xg / omega, bc / omega, rc, dt);
    }

    void step(const double *b, const double *p, const double *e)
    {
        for (int j = 0; j < 3; ++j)
            cell.advance(ib[j], ip[j], ig[j], vc[j], pcc[j], b[j], p[j], e[j]);
    }

  private:
    detail::LCKernel cell{};
};
} // namespace pvess

