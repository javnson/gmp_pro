#pragma once
#include "../ctl_main.hpp"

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

inline ABC pwm_duty(double t_mid, double ud, double uq, double bus)
{
    return duty(Reference(t_mid).abc({ud, uq}), bus);
}

// Shared input contract. Values are pu on the per-unit bases defined by the
// LC netlist. Each three-phase group is ordered A, B, C.
enum AdcChannel : unsigned
{
    v_ess = 0,
    v_pv = 3,
    i_ess = 6,
    i_pv = 9,
    i_grid = 12,
    i_grid_mean = 15,
    v_cap = 18,
    dc_ess = 21,
    dc_pv = 22,
    adc_channels = 23
};
using Adc = std::array<double, adc_channels>;
using AdcCodes = std::array<std::uint16_t, adc_channels>;

// Bipolar voltage and branch current +/-2, aggregate grid current +/-4,
// unipolar DC [0,8). The positive rail is one code beyond full scale.
constexpr double adc_span(unsigned i)
{
    return ((i >= i_grid && i < v_cap) || i >= dc_ess) ? 8. : 4.;
}
constexpr double adc_bottom(unsigned i)
{
    return i >= dc_ess ? 0. : -.5 * adc_span(i);
}
inline std::uint32_t adc_clip_mask(const Adc& x)
{
    std::uint32_t mask = 0;
    for (unsigned i = 0; i < adc_channels; ++i)
        if (!(x[i] >= adc_bottom(i) && x[i] < adc_bottom(i) + adc_span(i)))
            mask |= 1u << i;
    return mask;
}
inline Adc adc_decode(const AdcCodes& codes)
{
    Adc x{};
    for (unsigned i = 0; i < adc_channels; ++i)
        x[i] = adc_bottom(i) + codes[i] * (adc_span(i) / 65536.);
    return x;
}

// The boundary samples belong to kT. For a plain abc average, demodulate
// the completed aperture at its midpoint. Phase-compensated channels are
// already aligned with kT. No previous acquisition exists at k = 0.
inline void adc_samples(const Adc& x, int k, Sample& ess, Sample& pv, bool plain_average = false)
{
    const Reference end(k * Ts);
    const Reference mean = plain_average && k ? Reference((k - .5) * Ts) : end;
    const DQ vb = mean.dq(x.data() + v_ess), vp = mean.dq(x.data() + v_pv);
    const DQ ib = end.dq(x.data() + i_ess), ip = end.dq(x.data() + i_pv);
    const DQ g = end.dq(x.data() + i_grid), gm = mean.dq(x.data() + i_grid_mean);
    const DQ vc = end.dq(x.data() + v_cap);
    ess = {};
    pv = {};
    ess.k = pv.k = k;
    ess.u = {vb.d, vb.q, ib.d, ib.q, 0};
    pv.u = {vp.d, vp.q, ip.d, ip.q, 0};
    ess.u.vcd = vc.d;
    ess.u.vcq = vc.q;
    ess.gd = g.d;
    ess.gq = g.q;
    ess.md = gm.d;
    ess.mq = gm.q;
    // Both sources use the same nominal bus in this test bench.
    pv.u.dc = x[dc_pv] / x[dc_ess];
}
} // namespace pvess
