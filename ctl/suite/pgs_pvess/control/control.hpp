#pragma once
#include <ctl/component/digital_power/inv/inv_gfm_handover.h>

namespace pvess {

// Output blending, live reference matching, latched error or standby integral.
enum class Transfer : int { reactance, blend, match, latch, track };
inline bool edge_transfer(Transfer m)
{
    return m == Transfer::match || m == Transfer::latch || m == Transfer::track;
}

// SI frequencies (Hz), time constants (s), and single-unit pu electrical values.
struct Params
{
    double r=.01, x=.11, i0=.6, fc=350, fzero=60, tau=.0025, fn=10;
    double H=.3, D=16, kq=.05, fq=20, fleak=12, rv=.1, xv=.09;
    double imax=1.35, vmax=1.32;
    int linear=0;           // high band only: interpolate endpoint admittances
    bool low=false;         // low band: common-dq PI and dynamic voltage loop
    double kv=.50, kiv=753.9822368615503, fx=3.;
    // ESS high band only: off, continuous, quadratic, risk + reserve, risk only.
    int damp=0;
    double kd=1.8, kqj=1.2, fd=110, bw=200;
    Transfer transfer=Transfer::reactance;
    double track_hz=50.;
    double angle_error=0, emf_error=0;
    int protect=0; // 1: freeze only, 2: add current support, TVI and reverse interlock
    double vtrip=.82, itrip=1.12, recovery=.010, tvi_on=1.05, kr=1.8;
    double arrest=1., align=80., ramp=.015;
    double transient=1.5, curtail=1.;
    double emergency=1.05, qgain=1.5, support=1.;
    double dc_h=0., dc_hz=15.;
    int dual=0;
    double bc_rc=.006;
    double rise=.04, fall=.55, stop=.95, head=.18, dmax=.35;
};

struct Input
{
    double vd=1, vq=0;      // previous PWM-period mean PCC voltage
    double id=0, iq=0;      // boundary sample, positive towards PCC
    double a=0;             // scheduled GFM weight, including the release envelope
    bool fired=false, reverse=false; // edge transfers change synchronizer at fire
    double dc=1., vcd=1., vcq=0.;
};

struct Output
{
    double ud, uq;                  // voltage command in common dq, before PWM delay
    double theta, pll, omega, emf;  // rad, rad/s, pu speed deviation, pu voltage
    double hd, hq, rd, rq, zd, zq;  // h common, r and z local unless low=true
    double p, q;                    // feedback power using filtered PCC voltage
    int limit;                      // 1 = current reference, 2 = voltage, 3 = both
    double fault=0, tvi=0, before=0, bp=0;
    double sync=0, raw_d=0, raw_q=0, corr_d=0, corr_q=0;
    double add_d=0, add_q=0, gate=0, window=0; // local injection before total limit
};

namespace detail {
struct State
{
    Params p{};
    inv_gfm_handover_t handover{};
    double track_gain=0;
    bool edge=false;
    int hold=0;
    double enable=1., dc_int=0.;
    double hd=1, hq=0, zd=0, zq=0, theta=0, pll_int=0, omega=0, emf=1, qf=0;
    double zvd=0, zvq=0; // common dq voltage PI, low band ESS only
    double pole=0, kp=0, ki_dt=0, pll_kp=0, pll_ki=0;
    double b0=0, a1=0, a2=0;
    struct Biquad { double x1=0, x2=0, y1=0, y2=0; } bpd, bpq;
};
}

struct PV
{
    void init(const Params&);
    Output step(const Input&);
private:
    detail::State state_;
};

struct ESS
{
    void init(const Params&);
    Output step(const Input&);
private:
    detail::State state_;
};

} // namespace pvess
