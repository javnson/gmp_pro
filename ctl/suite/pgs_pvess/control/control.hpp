#pragma once

namespace pvess {

// SI frequencies (Hz), time constants (s), and single-unit pu electrical values.
struct Params
{
    double r=.01, x=.11, i0=.6, fc=350, fzero=60, tau=.0025, fn=10;
    double H=.3, D=16, kq=.05, fq=20, fleak=12, rv=.1, xv=.09;
    double imax=1.35, vmax=1.32;
    int linear=0;           // high band only: interpolate endpoint admittances
    bool low=false;         // low band: common-dq PI and dynamic voltage loop
    double kv=.50, kiv=753.9822368615503, fx=3.;
};

struct Input
{
    double vd=1, vq=0;      // previous PWM-period mean PCC voltage
    double id=0, iq=0;      // boundary sample, positive towards PCC
    double a=0;             // ESS only: 0 GFL, 1 GFM
};

struct Output
{
    double ud, uq;                  // voltage command in common dq, before PWM delay
    double theta, pll, omega, emf;  // rad, rad/s, pu speed deviation, pu voltage
    double hd, hq, rd, rq, zd, zq;  // h common, r and z local unless low=true
    double p, q;                    // feedback power using filtered PCC voltage
    int limit;                      // 1 = current reference, 2 = voltage, 3 = both
};

namespace detail {
struct State
{
    Params p{};
    double hd=1, hq=0, zd=0, zq=0, theta=0, pll_int=0, omega=0, emf=1, qf=0;
    double zvd=0, zvq=0; // common dq voltage PI, low band ESS only
    double pole=0, kp=0, ki_dt=0, pll_kp=0, pll_ki=0;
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
