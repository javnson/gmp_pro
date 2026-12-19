#pragma once
#include "../plant/plant.hpp"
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
    Plant m;
    DQ v{1, 0}, b, p, mean, meanB, meanP;
    double peakB = 0, peakP = 0;
    double xb, xp;
    Circuit(const Params& ess, const Params& pv)
        : b{ess.i0, 0}, p{pv.i0, 0}, mean{b + p}, meanB{b}, meanP{p}, xb(ess.x), xp(pv.x)
    {
        auto t = Reference(0);
        m.reset(t.abc(b).data(), t.abc(p).data());
    }
    void advance(double t, DQ u, DQ w, DQ e, double xg, int steps, bool pwm, double dc, FILE* scope)
    {
        std::array<double, 269> edges{};
        int n = 0;
        for (int i = 1; i <= steps; ++i)
            edges[n++] = double(i) / steps;
        Reference mid(t + Ts * .5);
        ABC db = duty(mid.abc(u), dc), dp = duty(mid.abc(w), dc);
        if (pwm)
        {
            for (auto ds : {db, dp})
                for (double d : ds)
                {
                    edges[n++] = .5 - .5 * d;
                    edges[n++] = .5 + .5 * d;
                }
            std::sort(edges.begin(), edges.begin() + n);
        }
        double start = 0;
        v = {};
        mean = {};
        meanB = {};
        meanP = {};
        peakB = peakP = 0;
        for (int ix = 0; ix < n; ++ix)
        {
            const double len = edges[ix] - start;
            if (len < 1e-13)
                continue;
            const double tc = start + .5 * len;
            Reference ref(t + Ts * tc);
            ABC vb = pwm ? switch_state(db, tc, dc) : ref.abc(u);
            ABC vp = pwm ? switch_state(dp, tc, dc) : ref.abc(w);
            ABC eg = ref.abc(e);
            ABC half{}, left{};
            std::copy_n(m.ib, 3, left.begin());
            for (int l = 0; l < 3; ++l)
                half[l] = .5 * (m.ib[l] + m.ip[l]);
            m.init(.01, xb, .01, xp, .1 * xg, xg, len * Ts);
            m.step(vb.data(), vp.data(), eg.data());
            for (int l = 0; l < 3; ++l)
            {
                half[l] += .5 * (m.ib[l] + m.ip[l]);
                left[l] = .5 * (left[l] + m.ib[l]);
                peakB = std::max(peakB, std::abs(m.ib[l]));
                peakP = std::max(peakP, std::abs(m.ip[l]));
            }
            v = v + ref.dq(m.pcc) * len;
            mean = mean + ref.dq(half.data()) * len;
            meanB = meanB + ref.dq(left.data()) * len;
            meanP = mean + meanB * (-1);
            if (scope)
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
                    m.ib[0] + m.ip[0]);
            start = edges[ix];
        }
        Reference next(t + Ts);
        b = next.dq(m.ib);
        p = next.dq(m.ip);
    }
};
} // namespace pvess
