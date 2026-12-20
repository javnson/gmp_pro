#pragma once
#include "../ctl_main.hpp"
#include <cstring>
#include <limits>

// Only the two little-endian endpoints supported by this project. Never put
// a native C++ object (padding, bools, enum widths) on the wire.
namespace pvess::pil
{
static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559 && sizeof(float) == 4 && sizeof(int) == 4);
constexpr uint32_t magic = 0x31535650; // PVS1
constexpr size_t capacity = 1400;
enum Command : uint32_t
{
    init = 1,
    step = 2,
    abort_run = 3,
    reset = 4,
    end = 5
};
enum Status : uint32_t
{
    ok,
    malformed,
    bad_order,
    bad_config,
    bad_measurement,
    failed
};
struct Header
{
    uint32_t signature = magic, session = 0, index = 0, cmd = 0, status = ok;
};
struct Settings
{
    Setup ess{}, pv{};
    uint32_t bits = 16, period = 2500;
    bool raw_mean = false;
    double dc = 1.;
};
struct Frame
{
    uint8_t data[capacity];
    size_t size = 0;
};
struct Writer
{
    Frame& f;
    bool valid = true;
    explicit Writer(Frame& frame) : f(frame)
    {
        f.size = 0;
    }
    template <class T> void put(T x)
    {
        if (f.size + sizeof x > capacity)
        {
            valid = false;
            return;
        }
        std::memcpy(f.data + f.size, &x, sizeof x);
        f.size += sizeof x;
    }
    template <class T> void field(T x)
    {
        if constexpr (std::is_floating_point_v<T>)
            put(x);
        else if constexpr (std::is_same_v<T, uint16_t>)
            put(x);
        else
            put(uint32_t(x));
    }
    template <class... T> void operator()(T... x)
    {
        (field(x), ...);
    }
};
struct Reader
{
    const uint8_t* data;
    size_t size, pos = 0;
    bool valid = true;
    template <class T> void read(T& x)
    {
        if (pos + sizeof x > size)
        {
            valid = false;
            return;
        }
        std::memcpy(&x, data + pos, sizeof x);
        pos += sizeof x;
    }
    template <class T> void field(T& x)
    {
        if constexpr (std::is_floating_point_v<T>)
        {
            read(x);
            if (!std::isfinite(x))
                valid = false;
        }
        else if constexpr (std::is_same_v<T, uint16_t> || std::is_same_v<T, int>)
            read(x);
        else
        {
            uint32_t val = 0;
            read(val);
            if constexpr (std::is_same_v<T, bool>)
                if (val > 1)
                    valid = false;
            x = static_cast<T>(val);
        }
    }
    template <class... T> void operator()(T&... x)
    {
        (field(x), ...);
    }
    bool done() const
    {
        return valid && pos == size;
    }
};
template <class Codec> void header(Codec& c, Header& h)
{
    c(h.signature, h.session, h.index, h.cmd, h.status);
}
template <class Codec> void params(Codec& c, Params& p)
{
    c(p.r, p.x, p.i0, p.fc, p.fzero, p.tau, p.fn, p.H, p.D, p.kq, p.fq, p.fleak, p.rv, p.xv, p.imax, p.vmax);
    c(p.linear,
        p.low,
        p.kv,
        p.kiv,
        p.fx,
        p.damp,
        p.kd,
        p.kqj,
        p.fd,
        p.bw,
        p.transfer,
        p.track_hz,
        p.angle_error,
        p.emf_error,
        p.protect,
        p.vtrip,
        p.itrip,
        p.recovery,
        p.tvi_on,
        p.kr);
    c(p.arrest,
        p.align,
        p.ramp,
        p.transient,
        p.curtail,
        p.emergency,
        p.qgain,
        p.support,
        p.dc_h,
        p.dc_hz,
        p.dual,
        p.bc_rc,
        p.rise,
        p.fall,
        p.stop,
        p.head,
        p.dmax);
}
template <class Codec> void settings(Codec& c, Settings& v)
{
    auto& s = v.ess;
    c(v.bits,
        v.period,
        v.raw_mean,
        v.dc,
        s.mode,
        s.start,
        s.duration,
        s.threshold,
        s.hysteresis,
        s.arm,
        s.direction,
        s.trigger,
        s.dwell,
        s.floor,
        s.xr,
        s.ratio,
        s.nlock,
        s.repeat);
    params(c, s.p);
    params(c, v.pv.p);
}
template <class Codec> void telemetry(Codec& c, Reply& r)
{
    auto& y = r.y;
    // dq quantities here are for verification only. Only PWM can drive the plant.
    c(y.ud,
        y.uq,
        y.theta,
        y.pll,
        y.omega,
        y.emf,
        y.hd,
        y.hq,
        y.rd,
        y.rq,
        y.zd,
        y.zq,
        y.p,
        y.q,
        y.limit,
        y.fault,
        y.tvi,
        y.before,
        y.bp,
        y.sync,
        y.raw_d,
        y.raw_q,
        y.corr_d,
        y.corr_q,
        y.add_d,
        y.add_q,
        y.gate,
        y.window);
    c(r.a, r.scr, r.excitation, r.triggered, r.blocked, r.reverse);
}
struct Result
{
    std::array<double, 6> duty{};
    Reply b{}, p{};
    uint32_t cycles_b = 0, cycles_p = 0, ipc = 0, total = 0;
};
template <class Codec> void response(Codec& c, Result& r, uint32_t period)
{
    for (double& v : r.duty)
    {
        if (!period)
            c(v);
        else
        {
            uint16_t width = uint16_t(std::round(std::clamp(v, 0., 1.) * period));
            c(width);
            if (width > period)
                c.valid = false;
            v = double(width) / period;
        }
    }
    telemetry(c, r.b);
    telemetry(c, r.p);
    c(r.cycles_b, r.cycles_p, r.ipc, r.total);
}
inline bool good(const Settings& v)
{
    const auto& b = v.ess;
    return (v.bits == 16 || v.bits == 0 || v.bits == 32) && (v.period == 0 || (v.period >= 32 && v.period <= 65535)) &&
           v.dc > 0 && b.xr > 0 && b.ratio > 0 && b.duration >= Ts && b.duration <= 60 && b.nlock > 0 && b.dwell > 0 &&
           b.arm >= 0 && b.trigger >= 0 && b.trigger <= 1200000 && b.repeat >= 0 && b.repeat <= 200000 &&
           (b.direction == 1 || b.direction == -1) && b.mode >= Mode::fixed && b.mode <= Mode::timed &&
           b.p.transfer >= Transfer::reactance && b.p.transfer <= Transfer::track && v.pv.p.dc_h == 0;
}
} // namespace pvess::pil
