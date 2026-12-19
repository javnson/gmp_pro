// Generated from pvess_lc.cir by generate_lc.py with CCTL Studio MNA.
#pragma once

namespace pvess
{
namespace detail
{
struct LCKernel
{
    double r0, u0, d0, r1, u1, d1, r2, u2, d2, z, inv, dq;
    void init(double RB, double LB, double RP, double LP, double RG, double LG,
              double CF, double RC, double dt)
    {
        const double x0 = (1.0/2.0)*dt;
        const double x1 = (1.0 / (LB + x0*RB));
        const double x2 = x0*x1;
        const double x3 = -x2;
        const double x4 = (1.0 / (LP + x0*RP));
        const double x5 = x0*x4;
        const double x6 = -x5;
        const double x7 = (1.0 / (LG + x0*RG));
        const double x8 = x0*x7;
        const double x9 = -x8;
        const double x10 = dt/CF;
        const double x11 = RC + (1.0/2.0)*x10;
        r0 = x1*LB;
        u0 = x2;
        d0 = x3;
        r1 = x4*LP;
        u1 = x5;
        d1 = x6;
        r2 = x7*LG;
        u2 = x9;
        d2 = x8;
        z = x11;
        inv = (1.0 / (1 - (x3 + x6 + x9)*x11));
        dq = x10;
    }

    void advance(double& ib, double& ip, double& ig, double& vc, double& v,
                 double vb, double vp, double vg) const
    {
        double b = r0 * ib + u0 * vb;
        double p = r1 * ip + u1 * vp;
        double g = r2 * ig + u2 * vg;
        v = (vc + z * (b - g + p)) * inv;
        b += d0 * v;
        p += d1 * v;
        g += d2 * v;
        ib = 2 * b - ib;
        ip = 2 * p - ip;
        ig = 2 * g - ig;
        vc += dq * (b - g + p);
    }
};
} // namespace detail
} // namespace pvess
