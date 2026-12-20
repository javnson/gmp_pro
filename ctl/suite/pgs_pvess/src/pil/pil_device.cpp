// Common PC loopback and AM2434 controller service. No plant, files or network
// calls here. A successful STEP is the sole clock for both controller states.
#include "pil_device.hpp"
#include "xplt.ctl_interface.h"

namespace pvess::pil
{
Status Device::execute(Header h, Reader& rd, Writer& wr)
{
    if (h.cmd == init || h.cmd == reset)
    {
        if (h.index || (active && (h.session != session || h.cmd == init)))
            return bad_order;
        Settings candidate{};
        settings(rd, candidate);
        if (!rd.done() || !good(candidate))
            return bad_config;
        active = false;
#if defined(PVESS_MULTICORE)
        if (!multi_init(candidate))
            return bad_config;
#else
        if (!battery.init(candidate.ess) || !solar.init(candidate.pv))
            return bad_config;
#endif
        cfg = candidate;
        session = h.session;
        active = true;
        next = 0;
#if PVESS_CENTERED_F32
        wr(uint32_t(32));
#else
        wr(uint32_t(64));
#endif
        return ok;
    }
    if (!active || h.session != session)
        return bad_order;
    if (h.cmd == abort_run || h.cmd == end)
    {
        if (!rd.done() || (h.cmd == end && h.index != next))
            return bad_order;
        active = false;
        return ok;
    }
    if (h.cmd != step || h.index != next || next >= 1200000)
        return bad_order;
    Adc samples{};
    if (cfg.bits == 16)
    {
        AdcCodes codes{};
        for (auto& x : codes)
            rd(x);
        samples = adc_decode(codes);
    }
    else if (cfg.bits == 32)
    {
        for (auto& x : samples)
        {
            float v = 0;
            rd(v);
            x = v;
        }
    }
    else
        for (auto& x : samples)
            rd(x);
    if (!rd.done())
        return malformed;
    for (double x : samples)
        if (!std::isfinite(x) || std::abs(x) > 32.)
            return bad_measurement;
    if (samples[21] < .1 || samples[22] < .1)
        return bad_measurement;

    Result r{};
    Sample b{}, p{};
    const auto start = pvess_cycles();
    adc_samples(samples, int(next), b, p, cfg.raw_mean);
#if defined(PVESS_MULTICORE)
    if (!multi_step(b, p, r))
    {
        active = false;
        return failed;
    }
#else
    const auto t0 = pvess_cycles();
    r.p = solar.step(p);
    const auto t1 = pvess_cycles();
    r.b = battery.step(b);
    const auto t2 = pvess_cycles();
    r.cycles_p = t1 - t0;
    r.cycles_b = t2 - t1;
#endif
    const double mid = (next + 1) * Ts + Ts * .5;
    const ABC db = pwm_duty(mid, r.b.y.ud, r.b.y.uq, samples[21]);
    const ABC dp = pwm_duty(mid, r.p.y.ud, r.p.y.uq, samples[22]);
    for (unsigned i = 0; i < 3; i++)
    {
        r.duty[i] = db[i];
        r.duty[3 + i] = dp[i];
    }
    r.total = pvess_cycles() - start;
    for (double x : r.duty)
        if (!(x >= 0 && x <= 1))
        {
            active = false;
            return failed;
        }
    response(wr, r, cfg.period);
    if (!wr.valid)
    {
        active = false;
        return failed;
    }
    ++next;
    return ok;
}

size_t Device::process(const uint8_t* data, size_t n, uint8_t* out, size_t limit)
{
    if (!data || !out || n > capacity || n < 20 || limit < capacity)
        return 0;
    Reader rd{data, n};
    Header h{};
    header(rd, h);
    if (!rd.valid || h.signature != magic || !h.session || h.status)
        return 0;
    if (request.size == n && !std::memcmp(request.data, data, n))
    {
        std::memcpy(out, reply.data, reply.size);
        return reply.size;
    }
    Frame result;
    Writer wr(result);
    header(wr, h);
    h.status = execute(h, rd, wr);
    if (h.status != ok)
    {
        Writer err(result);
        header(err, h);
    }
    else
    {
        std::memcpy(request.data, data, n);
        request.size = n;
        std::memcpy(reply.data, result.data, result.size);
        reply.size = result.size;
    }
    std::memcpy(out, result.data, result.size);
    return result.size;
}
} // namespace pvess::pil

#if defined(PVESS_TARGET)
static pvess::pil::Device board;
extern "C" size_t pvess_process(const uint8_t* in, size_t n, uint8_t* out, size_t capacity)
{
    return board.process(in, n, out, capacity);
}
#endif
