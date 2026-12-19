#pragma once
#include "../plant/plant.hpp"
#include "../plant/lc_plant.hpp"
#include "../hw/sim/pwm.hpp"
#include <cctl/component/control_peripheral/pwm_edge_schedule.hpp>
#include <cstdio>
namespace pvess
{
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
    // Zero keeps continuous duty edges. Otherwise this is the number of
    // compare counts in one half-carrier for the direct PWM interface.
    unsigned pwm_counts = 0;
    unsigned edge_steps = 1; // MNA substeps on each edge-adjacent interval.
    std::size_t intervals = 0; // Accepted MNA substeps in the last carrier.
    FILE* edge_log = nullptr; // Optional CSV at each actual pole transition.
    // Streaming observer. The LC state is read-only and valid for this
    // call. Currents and vc are right endpoint values, pcc is the midpoint.
    using IntervalObserver = void (*)(void*, double, double, unsigned, const ABC&, const ABC&, const LCPlant&);
    IntervalObserver on_interval = nullptr;
    void* interval_context = nullptr;
    ABC avgPccAbc{}, avgGridAbc{};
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
    // At t=kT use the two upper-switch duty vectors held from k-1.
    // These are the only control inputs to the switching circuit.
    void advance_pwm(double t, ABC db, ABC dp, DQ e, double xg, int steps,
                     double dc, FILE* scope = nullptr)
    {
        if (!(bc > 0. && dc > 0. && dc_pu > 0. && xg > 0. && dead >= 0. && dead < Ts) ||
            steps < 1 || steps > 1000000 || pwm_counts > 1000000000U)
            throw std::invalid_argument("invalid LC/PWM integration settings");
        for (unsigned i = 0; i < 3; ++i)
            if (!(db[i] >= 0. && db[i] <= 1. && dp[i] >= 0. && dp[i] <= 1.))
                throw std::invalid_argument("PWM duty outside [0,1]");
        integrate(lc, t, {}, {}, e, xg, steps, true, dc, scope, &db, &dp);
    }
  private:
    double last_dt = 0.;
    unsigned last_state = 0;
    template<class Network>
    void integrate(Network& m, double t, DQ u, DQ w, DQ e, double xg, int steps, bool pwm, double dc, FILE* scope,
                   const ABC* direct_b = nullptr, const ABC* direct_p = nullptr)
    {
        if (steps < 1 || steps > 1000000 || !edge_steps || edge_steps > 64)
            throw std::invalid_argument("expected steps=1..1000000 and edge_steps=1..64");
        cctl::pwm_edge_schedule<12> edges;
        const double dcP=dc*dc_pu;
        ABC db = direct_b ? *direct_b : pwm_duty(t + Ts * .5, u.d, u.q, dc);
        ABC dp = direct_p ? *direct_p : pwm_duty(t + Ts * .5, w.d, w.q, dcP);
        const bool discrete = direct_b && pwm_counts;
        PwmBank bankB, bankP;
        double delay_fraction = dead / Ts;
        if (discrete)
        {
            delay_fraction = bankB.latch(db, pwm_counts, dead, m.ib);
            bankP.latch(dp, pwm_counts, dead, m.ip);
        }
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
                    const double lo=currents[l]>0 ? std::min(end,start+delay_fraction) : start;
                    const double hi=currents[l]<0 ? std::min(1.,end+delay_fraction) : end;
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
                    edges.add_pulse(.5 - .5 * ds[l] + shifts[l], .5 + .5 * ds[l] + shifts[l]);
                }
            };
            add_edges(db,delaysB);
            add_edges(dp,delaysP);
        }
        v = {};
        mean = {};
        meanGrid = {};
        meanB = {};
        meanP = {};
        avgPccAbc = {};
        avgGridAbc = {};
        powerP=0.;
        peakB = peakP = 0;
        intervals = edges.for_each_interval(unsigned(steps), edge_steps, [&](double start, double end) {
            const double len = end - start;
            const double tc = start + .5 * len;
            Reference ref(t + Ts * tc);
            ABC vb = pwm ? switch_state(db, tc, dc) : ref.abc(u);
            ABC vp = pwm ? switch_state(dp, tc, dcP) : ref.abc(w);
            unsigned state = 0;
            if (discrete)
            {
                vb = bankB.voltage(tc, dc, &state);
                vp = bankP.voltage(tc, dcP, &state, 3);
            }
            else if (dead>0.)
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
            // Record the true adjacent accepted steps, even if an edge falls
            // on the base mesh or the boundary of two successive carriers.
            if (pwm)
            {
                if (!discrete)
                    for (unsigned l = 0; l < 3; ++l)
                    {
                        if (std::abs(2. * (tc - delaysB[l]) - 1.) < db[l]) state |= 1u << l;
                        if (std::abs(2. * (tc - delaysP[l]) - 1.) < dp[l]) state |= 8u << l;
                    }
                if (edge_log && last_dt > 0. && state != last_state)
                    std::fprintf(edge_log, "%.17g,%.17g,%.17g,%u,%u,%u\n",
                                 t + Ts * start, last_dt, Ts * len, last_state, state, last_state ^ state);
                last_state = state;
                last_dt = Ts * len;
            }
            else
                last_dt = 0.;
            ABC eg = ref.abc(e);
            ABC half{}, left{}, line{};
            std::copy_n(m.ib, 3, left.begin());
            for (int l = 0; l < 3; ++l)
                half[l] = .5 * (m.ib[l] + m.ip[l]);
            if constexpr (std::is_same_v<Network, LCPlant>)
            {
                std::copy_n(m.ig, 3, line.begin());
                m.init(.01, xb, .01/ratio, xp, rx * xg, xg, bc, rc, len * Ts);
            }
            else
                m.init(.01, xb, .01, xp, rx * xg, xg, len * Ts);
            m.step(vb.data(), vp.data(), eg.data());
            if constexpr (std::is_same_v<Network, LCPlant>)
                if (on_interval)
                    on_interval(interval_context, t + Ts * start, t + Ts * end, state, vb, vp, m);
            for (int l = 0; l < 3; ++l)
            {
                half[l] += .5 * (m.ib[l] + m.ip[l]);
                left[l] = .5 * (left[l] + m.ib[l]);
                powerP+=(2./3.)*vp[l]*(half[l]-left[l])*len/ratio;
                if constexpr (std::is_same_v<Network, LCPlant>)
                    line[l] = .5 * (line[l] + m.ig[l]);
                peakB = std::max(peakB, std::abs(m.ib[l]));
                peakP = std::max(peakP, std::abs(m.ip[l]));
            }
            v = v + ref.dq(m.pcc) * len;
            mean = mean + ref.dq(half.data()) * len;
            meanB = meanB + ref.dq(left.data()) * len;
            meanP = mean + meanB * (-1);
            if constexpr (std::is_same_v<Network, LCPlant>)
            {
                meanGrid = meanGrid + ref.dq(line.data()) * len;
                if (direct_b)
                    for (unsigned l = 0; l < 3; ++l)
                    {
                        avgPccAbc[l] += len * m.pcc[l];
                        avgGridAbc[l] += len * line[l];
                    }
            }
            if (scope)
            {
                double ig = m.ib[0] + m.ip[0];
                if constexpr (std::is_same_v<Network, LCPlant>)
                    ig = m.ig[0];
                std::fprintf(scope,
                    "%.12g,%.12g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g\n",
                    t + Ts * start,
                    t + Ts * end,
                    vb[0],
                    vp[0],
                    eg[0],
                    m.pcc[0],
                    m.ib[0],
                    m.ip[0],
                    ig);
            }
        });
        Reference next(t + Ts);
        b = next.dq(m.ib);
        p = next.dq(m.ip);
        if constexpr (std::is_same_v<Network, LCPlant>)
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
