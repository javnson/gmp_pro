// Exercise the centered frequency state on a step smaller than one 50 Hz ULP.
#include "control.hpp"
#include <cmath>
#include <cstdio>
#include <limits>
#include <type_traits>

int main()
{
    using namespace pvess;
    static_assert(std::is_same_v<detail::Real, float>);
    static_assert(std::is_same_v<decltype(Input{}.id), double>);
    static_assert(std::is_same_v<decltype(Output{}.ud), double>);

    Params p;
    p.i0 = .5; // Exactly representable so that only the intended imbalance remains.
    ESS ess;
    if (!ess.init(p))
        return 1;
    Input x;
    x.a = 1.;
    x.id = p.i0 - 1. / 32768.;
    const double increment = (p.i0 - x.id) / (2 * p.H * 20000.);
    const double half_ulp_hz = .5 * (std::nextafter(50.f, 51.f) - 50.f);
    if (!(50. * increment < half_ulp_hz))
        return 2;
    const auto initial = ess.step(x);
    const auto second = ess.step(x);
    if (initial.omega != 0 || std::abs(second.omega - increment) > 1e-13)
        return 3;

    // A bad reconfiguration must not erase an already advancing VSM state.
    auto copy = ess;
    auto bad = p;
    bad.xv = 0.;
    if (ess.init(bad))
        return 4;
    for (int k = 0; k < 1000; ++k)
    {
        const auto u = ess.step(x);
        const auto v = copy.step(x);
        if (!std::isfinite(u.theta) || u.theta <= 0 || u.theta != v.theta || u.omega != v.omega || u.ud != v.ud ||
            u.uq != v.uq)
            return 5;
    }
    // Both controller types must reject invalid base parameters without throwing.
    bad = p;
    bad.tau = std::numeric_limits<double>::quiet_NaN();
    PV pv;
    if (pv.init(bad) || ess.init(bad))
        return 6;
    if (!pv.init(p) || !ess.init(p) || ess.step(x).omega != 0)
        return 7;
    std::printf("centered first increment %.9g pu, controller reset and rejection passed\n", second.omega);
    return 0;
}
