#pragma once
#include <ctl/component/digital_power/inv/inv_gfm_handover.h>
#include <sdpe_pgs_pvess_common_settings.h>

namespace pvess
{

// Output blending, live reference matching, latched error or standby integral.
enum class Transfer : int
{
    reactance,
    blend,
    match,
    latch,
    track
};
inline bool edge_transfer(Transfer m)
{
    return m == Transfer::match || m == Transfer::latch || m == Transfer::track;
}

// Public records stay double for the host, SCR estimator and communication layer.
// Narrow measurements once at step entry, then widen telemetry once on return.
// All gains, state and feedback math inside a controller use the selected Real.
// SI frequencies (Hz), time constants (s), and single-unit pu electrical values.
template <class T> struct ParamsOf
{
    T r = .01, x = .11, i0 = .6, fc = 350, fzero = 60, tau = .0025, fn = 10;
    T H = .3, D = 16, kq = .05, fq = 20, fleak = 12, rv = .1, xv = .09;
    T imax = 1.35, vmax = 1.32;
    int linear = 0;   // high band only: interpolate endpoint admittances
    bool low = false; // low band: common-dq PI and dynamic voltage loop
    T kv = .50, kiv = 753.9822368615503, fx = 3.;
    // ESS high band only: off, continuous, quadratic, risk + reserve, risk only.
    int damp = 0;
    T kd = 1.8, kqj = 1.2, fd = 110, bw = 200;
    Transfer transfer = Transfer::reactance;
    T track_hz = 50.;
    T angle_error = 0, emf_error = 0;
    int protect = 0; // 1: freeze only, 2: add current support, TVI and reverse interlock
    T vtrip = .82, itrip = 1.12, recovery = .010, tvi_on = 1.05, kr = 1.8;
    T arrest = 1., align = 80., ramp = .015;
    T transient = 1.5, curtail = 1.;
    T emergency = 1.05, qgain = 1.5, support = 1.;
    T dc_h = 0., dc_hz = 15.;
    int dual = 0;
    T bc_rc = .006;
    T rise = .04, fall = .55, stop = .95, head = .18, dmax = .35;

    template <class U> ParamsOf<U> cast() const noexcept
    {
        return {U(r),
            U(x),
            U(i0),
            U(fc),
            U(fzero),
            U(tau),
            U(fn),
            U(H),
            U(D),
            U(kq),
            U(fq),
            U(fleak),
            U(rv),
            U(xv),
            U(imax),
            U(vmax),
            linear,
            low,
            U(kv),
            U(kiv),
            U(fx),
            damp,
            U(kd),
            U(kqj),
            U(fd),
            U(bw),
            transfer,
            U(track_hz),
            U(angle_error),
            U(emf_error),
            protect,
            U(vtrip),
            U(itrip),
            U(recovery),
            U(tvi_on),
            U(kr),
            U(arrest),
            U(align),
            U(ramp),
            U(transient),
            U(curtail),
            U(emergency),
            U(qgain),
            U(support),
            U(dc_h),
            U(dc_hz),
            dual,
            U(bc_rc),
            U(rise),
            U(fall),
            U(stop),
            U(head),
            U(dmax)};
    }
};
using Params = ParamsOf<double>;

template <class T> struct InputOf
{
    T vd = 1, vq = 0;                    // previous PWM-period mean PCC voltage
    T id = 0, iq = 0;                    // boundary sample, positive towards PCC
    T a = 0;                             // scheduled GFM weight, including the release envelope
    bool fired = false, reverse = false; // edge transfers change synchronizer at fire
    T dc = 1., vcd = 1., vcq = 0.;

    template <class U> InputOf<U> cast() const noexcept
    {
        return {U(vd), U(vq), U(id), U(iq), U(a), fired, reverse, U(dc), U(vcd), U(vcq)};
    }
};
using Input = InputOf<double>;

template <class T> struct OutputOf
{
    T ud, uq;                 // voltage command in common dq, before PWM delay
    T theta, pll, omega, emf; // rad, rad/s, pu speed deviation, pu voltage
    T hd, hq, rd, rq, zd, zq; // h common, r and z local unless low=true
    T p, q;                   // feedback power using filtered PCC voltage
    int limit;                // 1 = current reference, 2 = voltage, 3 = both
    T fault = 0, tvi = 0, before = 0, bp = 0;
    T sync = 0, raw_d = 0, raw_q = 0, corr_d = 0, corr_q = 0;
    T add_d = 0, add_q = 0, gate = 0, window = 0; // local injection before total limit

    template <class U> OutputOf<U> cast() const noexcept
    {
        return {U(ud),
            U(uq),
            U(theta),
            U(pll),
            U(omega),
            U(emf),
            U(hd),
            U(hq),
            U(rd),
            U(rq),
            U(zd),
            U(zq),
            U(p),
            U(q),
            limit,
            U(fault),
            U(tvi),
            U(before),
            U(bp),
            U(sync),
            U(raw_d),
            U(raw_q),
            U(corr_d),
            U(corr_q),
            U(add_d),
            U(add_q),
            U(gate),
            U(window)};
    }
};
using Output = OutputOf<double>;

namespace detail
{
using Real = ctrl_gt;
using NativeParams = ParamsOf<Real>;
using NativeInput = InputOf<Real>;
using NativeOutput = OutputOf<Real>;

struct State
{
    NativeParams p{};
    inv_gfm_handover_t handover{};
    Real track_gain = 0;
    bool edge = false;
    int hold = 0;
    Real enable = 1., dc_int = 0.;
    Real hd = 1, hq = 0, zd = 0, zq = 0, theta = 0, pll_int = 0, omega = 0, emf = 1, qf = 0;
    Real zvd = 0, zvq = 0; // common dq voltage PI, low band ESS only
    Real pole = 0, kp = 0, ki_dt = 0, pll_kp = 0, pll_ki = 0;
    Real b0 = 0, a1 = 0, a2 = 0;
    struct Biquad
    {
        Real x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    } bpd, bpq;
};
} // namespace detail

struct PV
{
    // A rejected configuration leaves the previous state unchanged.
    bool init(const Params&) noexcept;
    Output step(const Input&) noexcept;

  private:
    detail::State state_;
};

struct ESS
{
    // A rejected configuration leaves the previous state unchanged.
    bool init(const Params&) noexcept;
    Output step(const Input&) noexcept;

  private:
    detail::State state_;
};

} // namespace pvess
