#pragma once
#include "../plant/plant.hpp"
#include "../plant/lc_plant.hpp"
#include "node.hpp"
#include <cstdio>
namespace pvess
{
struct DQ
{
    double d = 0, q = 0;
    DQ operator+(DQ v) const
    {
        return {d + v.d, q + v.q};
    }
    DQ operator*(double a) const
    {
        return {d * a, q * a};
    }
};
using ABC = std::array<double, 3>;
struct Reference
{
    double c, s;
    static constexpr double k = .86602540378443864676;
    explicit Reference(double t) : c(std::cos(wb * t)), s(std::sin(wb * t))
    {
    }
    ABC abc(DQ x) const
    {
        const double a = x.d * c - x.q * s, b = x.d * s + x.q * c;
        return {a, -.5 * a + k * b, -.5 * a - k * b};
    }
    DQ dq(const double* v) const
    {
        const double a = (2 * v[0] - v[1] - v[2]) / 3, b = (v[1] - v[2]) / (2 * k);
        return {a * c + b * s, b * c - a * s};
    }
};
// Symmetric centered pulses with common-mode injection. Keep the six individual
// switching edges of each converter. Three-wire floating neutral on each bridge.
inline ABC duty(ABC v, double dc)
{
    auto mm = std::minmax_element(v.begin(), v.end());
    double offset = (*mm.first + *mm.second) * .5;
    for (auto& x : v)
        x = std::clamp(.5 + (x - offset) / dc, 0., 1.);
    return v;
}
inline ABC switch_state(ABC d, double time, double dc)
{
    double sum = 0;
    for (auto& x : d)
    {
        x = std::abs(time * 2 - 1) < x ? dc : 0;
        sum += x;
    }
    for (auto& x : d)
        x -= sum / 3;
    return d;
}
struct Circuit
{
    Plant rl;
    LCPlant lc;
    // Grid branch current and capacitor voltage at the sample boundary.
    DQ grid, cap, meanGrid;
    double bc, rc;
    DQ v{1, 0}, b, p, mean, meanB, meanP;
    double peakB = 0, peakP = 0;
    double xb, xp, rx=.1, ratio=1., dead=0., dc_pu=1., powerP=0.;
    Circuit(const Params& ess, const Params& pv, double susceptance = 0, double resistance = 0, double scale=1.)
        : bc(susceptance), rc(resistance), b{ess.i0, 0}, p{pv.i0*scale, 0}, mean{b + p}, meanB{b}, meanP{p}, xb(ess.x), xp(pv.x/scale), ratio(scale)
    {
        auto t = Reference(0);
        // At the final rated PCC voltage the shunt draws j Bc / (1 + j Bc Rc).
        const double inv = 1. / (1. + bc * bc * rc * rc);
        cap = {inv, -bc * rc * inv};
        grid = {b.d + p.d - bc * bc * rc * inv, -bc * inv};
        meanGrid = grid;
        if (bc > 0)
            lc.reset(t.abc(b).data(), t.abc(p).data(), t.abc(grid).data(), t.abc(cap).data());
        else
            rl.reset(t.abc(b).data(), t.abc(p).data());
    }
    void advance(double t, DQ u, DQ w, DQ e, double xg, int steps, bool pwm, double dc, FILE* scope)
    {
        if (bc > 0)
            integrate(lc, t, u, w, e, xg, steps, pwm, dc, scope);
        else
            integrate(rl, t, u, w, e, xg, steps, pwm, dc, scope);
    }
  private:
    template<class Network>
    void integrate(Network& m, double t, DQ u, DQ w, DQ e, double xg, int steps, bool pwm, double dc, FILE* scope)
    {
        constexpr bool shunt = std::is_same_v<Network, LCPlant>;
        std::array<double, 269> edges{};
        int n = 0;
        for (int i = 1; i <= steps; ++i)
            edges[n++] = double(i) / steps;
        Reference mid(t + Ts * .5);
        const double dcP=dc*dc_pu;
        ABC db = duty(mid.abc(u), dc), dp = duty(mid.abc(w), dcP);
        // First-order dead-time approximation: hold boundary current polarity
        // through one carrier period. Delay the diode-blocked edge only.
        ABC delaysB{},delaysP{};
        if (dead>0.)
        {
            auto delay=[&](ABC& duties,ABC& shifts,const double* currents)
            {
                for (int l=0;l<3;++l)
                {
                    const double width=duties[l];
                    if (width==0 || width==1 || currents[l]==0) continue;
                    const double start=.5*(1.-width), end=1.-start;
                    const double lo=currents[l]>0 ? std::min(end,start+dead/Ts) : start;
                    const double hi=currents[l]<0 ? std::min(1.,end+dead/Ts) : end;
                    duties[l]=hi-lo;
                    shifts[l]=(hi+lo-1.)*.5;
                }
            };
            delay(db,delaysB,m.ib);
            delay(dp,delaysP,m.ip);
        }
        if (pwm)
        {
            auto add_edges=[&](const ABC& ds,const ABC& shifts) {
                for (int l=0;l<3;++l)
                {
                    edges[n++] = .5 - .5 * ds[l]+shifts[l];
                    edges[n++] = .5 + .5 * ds[l]+shifts[l];
                }
            };
            add_edges(db,delaysB);
            add_edges(dp,delaysP);
            std::sort(edges.begin(), edges.begin() + n);
        }
        double start = 0;
        v = {};
        mean = {};
        meanGrid = {};
        meanB = {};
        meanP = {};
        powerP=0.;
        peakB = peakP = 0;
        for (int ix = 0; ix < n; ++ix)
        {
            const double len = edges[ix] - start;
            if (len < 1e-13)
                continue;
            const double tc = start + .5 * len;
            Reference ref(t + Ts * tc);
            ABC vb = pwm ? switch_state(db, tc, dc) : ref.abc(u);
            ABC vp = pwm ? switch_state(dp, tc, dcP) : ref.abc(w);
            if (dead>0.)
            {
                auto delayed=[&](ABC& volts,const ABC& ds,const ABC& shifts,double bus) {
                    double total=0.;
                    for (int l=0;l<3;++l) {
                        volts[l]=std::abs(2.*(tc-shifts[l])-1.)<ds[l] ? bus : 0.;
                        total+=volts[l];
                    }
                    for (double& v:volts) v-=total/3.;
                };
                delayed(vb,db,delaysB,dc);
                delayed(vp,dp,delaysP,dcP);
            }
            ABC eg = ref.abc(e);
            ABC half{}, left{}, line{};
            std::copy_n(m.ib, 3, left.begin());
            for (int l = 0; l < 3; ++l)
                half[l] = .5 * (m.ib[l] + m.ip[l]);
            if constexpr (shunt)
            {
                std::copy_n(m.ig, 3, line.begin());
                m.init(.01, xb, .01/ratio, xp, rx * xg, xg, bc, rc, len * Ts);
            }
            else
                m.init(.01, xb, .01, xp, rx * xg, xg, len * Ts);
            m.step(vb.data(), vp.data(), eg.data());
            for (int l = 0; l < 3; ++l)
            {
                half[l] += .5 * (m.ib[l] + m.ip[l]);
                left[l] = .5 * (left[l] + m.ib[l]);
                powerP+=(2./3.)*vp[l]*(half[l]-left[l])*len/ratio;
                if constexpr (shunt)
                    line[l] = .5 * (line[l] + m.ig[l]);
                peakB = std::max(peakB, std::abs(m.ib[l]));
                peakP = std::max(peakP, std::abs(m.ip[l]));
            }
            v = v + ref.dq(m.pcc) * len;
            mean = mean + ref.dq(half.data()) * len;
            meanB = meanB + ref.dq(left.data()) * len;
            meanP = mean + meanB * (-1);
            if constexpr (shunt)
                meanGrid = meanGrid + ref.dq(line.data()) * len;
            if (scope)
            {
                double ig = m.ib[0] + m.ip[0];
                if constexpr (shunt)
                    ig = m.ig[0];
                std::fprintf(scope,
                    "%.12g,%.12g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g\n",
                    t + Ts * start,
                    t + Ts * edges[ix],
                    vb[0],
                    vp[0],
                    eg[0],
                    m.pcc[0],
                    m.ib[0],
                    m.ip[0],
                    ig);
            }
            start = edges[ix];
        }
        Reference next(t + Ts);
        b = next.dq(m.ib);
        p = next.dq(m.ip);
        if constexpr (shunt)
        {
            grid = next.dq(m.ig);
            cap = next.dq(m.vc);
        }
        else
        {
            grid = b + p;
            meanGrid = mean;
        }
    }
};
} // namespace pvess
