#pragma once

#include "mna_coefficients.hpp"

namespace pvess
{
// A single instance contains all state for one simulation. Supply phase
// voltages after removing bridge common mode. Inputs are held over dt.
struct Plant
{
    double ib[3]{};   // ESS -> PCC, end of the last interval
    double ip[3]{};   // PV  -> PCC, end of the last interval
    double pcc[3]{};  // interval midpoint, not the instantaneous ADC voltage

    // R, X are pu on one unit's base, dt is in seconds. Changing step or SCR
    // does not reset currents. rb, rp, xb, xp, dt > 0; rg, xg >= 0.
    void init(double rb, double xb, double rp, double xp, double rg, double xg, double dt)
    {
        constexpr double omega = 314.159265358979323846; // 2 pi * 50 Hz
        detail::mna_coefficients(rb, xb / omega, rp, xp / omega, rg, xg / omega, dt, h);
    }

    void reset(const double ib0[3], const double ip0[3])
    {
        for (int j = 0; j < 3; ++j)
        {
            ib[j] = ib0[j];
            ip[j] = ip0[j];
            pcc[j] = 0.0;
        }
    }

    void step(const double vb[3], const double vp[3], const double vg[3])
    {
        for (int j = 0; j < 3; ++j)
        {
            const double b = ib[j], p = ip[j], eb = vb[j], ep = vp[j], eg = vg[j];
            ib[j] = dot(h[0], b, p, eb, ep, eg);
            ip[j] = dot(h[1], b, p, eb, ep, eg);
            pcc[j] = dot(h[2], b, p, eb, ep, eg);
        }
    }

  private:
    double h[3][5]{};

    static double dot(const double *r, double b, double p, double eb, double ep, double eg)
    {
        return r[0] * b + r[1] * p + r[2] * eb + r[3] * ep + r[4] * eg;
    }
};
} // namespace pvess

