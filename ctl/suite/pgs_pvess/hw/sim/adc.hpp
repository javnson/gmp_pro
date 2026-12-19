#pragma once
#include "../../sil/circuit.hpp"
#include <cctl/component/control_peripheral/ti_adc.hpp>

namespace pvess
{
// The virtual aperture is one completed carrier period. In compensated
// mode the MNA interval means were integrated after rotating every sample
// to a common phase, then expressed as abc at this boundary. For an
// uncompensated sample, use the actual abc area under each phase waveform.
inline Adc adc_snapshot(const Circuit& z, double t, double dc,
                        double noise_d = 0., double noise_q = 0., bool plain_average = false)
{
    const Reference r(t);
    const bool plain = plain_average && t > 0.;
    const ABC volts = plain ? z.avgPccAbc : r.abc(z.v);
    const ABC line = plain ? z.avgGridAbc : r.abc(z.meanGrid);
    const ABC noise = (plain ? Reference(t - .5 * Ts) : r).abc({noise_d, noise_q});
    Adc x{};
    for (unsigned j = 0; j < 3; ++j)
    {
        x[v_ess + j] = volts[j] + noise[j];
        x[v_pv + j] = volts[j];
        x[i_ess + j] = z.lc.ib[j];
        x[i_pv + j] = z.lc.ip[j] / z.ratio;
        x[i_grid + j] = z.lc.ig[j];
        x[i_grid_mean + j] = line[j];
        x[v_cap + j] = z.lc.vc[j];
    }
    x[dc_ess] = dc;
    x[dc_pv] = dc * z.dc_pu;
    return x;
}

// One virtual simultaneous sample bank. The linear analog front end uses
// the same span as the decoder on the R5F. Code conversion is floor plus
// saturation at either rail, as in the common CCTL ADC model.
inline AdcCodes adc_encode(const Adc& x)
{
    constexpr double reference = 4.; // Exact binary scaling at every code boundary.
    auto adc = cctl::ti_adc<double, adc_channels>::make(16, reference);
    for (unsigned i = 0; i < adc_channels; ++i)
        adc.set_input_voltage(i, (x[i] - adc_bottom(i)) * (reference / adc_span(i)));
    AdcCodes codes{};
    adc.trigger_and_transfer(codes.data(), codes.size());
    adc.acknowledge_interrupt();
    return codes;
}
} // namespace pvess
