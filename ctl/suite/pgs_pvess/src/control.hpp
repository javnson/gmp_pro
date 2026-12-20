/**
 * @file control.hpp
 * @brief Sampled PV and storage controller interfaces for the shared LC grid model.
 * @details Step each converter once per PWM period at PVESS_CONTROL_HZ (20 kHz in this suite). Electrical
 * quantities use each converter rating. Positive bridge current flows to the PCC. A positive relative angle
 * in radians rotates the local d axis toward common q. Host records use double. The selected Real type holds
 * controller arithmetic and histories.
 */

#pragma once
#include <ctl/component/digital_power/inv/inv_gfm_handover.h>
#include <sdpe_pgs_pvess_common_settings.h>

namespace pvess
{

/** @brief Select the ESS current handover law. The PV controller remains grid following. */
enum class Transfer : int
{
    reactance, /**< Schedule virtual reactance or the configured outer voltage regulator. */
    blend, /**< Mix the two live current commands in local d-q coordinates. */
    match, /**< Capture the measured voltage or current at the trigger. */
    latch, /**< Capture the command mismatch once and release it over the transition. */
    track /**< Track the inactive command mismatch continuously before release. */
};
/**
 * @brief Identify methods that switch the synchronizer on the trigger sample.
 * @param[in] m Selected reference transition.
 * @return True for match, latch and track. Other methods interpolate synchronizer rates.
 */
inline bool edge_transfer(Transfer m)
{
    return m == Transfer::match || m == Transfer::latch || m == Transfer::track;
}

/**
 * @brief Electrical bases, gains, limits and transition settings for one converter.
 * @tparam T Floating scalar for one record. Use double at the host boundary.
 */
template <class T> struct ParamsOf
{
    T r = .01, /**< Bridge filter resistance in pu. */
        x = .11, /**< Bridge filter reactance at grid frequency in pu. */
        i0 = .6, /**< Nominal d-axis current injected at the PCC in pu. */
        fc = 350, /**< Current loop bandwidth in Hz. */
        fzero = 60, /**< Current PI zero frequency in Hz. */
        tau = .0025, /**< PCC low-pass time constant in seconds. */
        fn = 10; /**< PLL natural frequency in Hz. */
    T H = .3, /**< Virtual inertia constant in seconds. */
        D = 16, /**< Power damping in pu power per pu speed deviation. */
        kq = .05, /**< Voltage droop in pu voltage per pu reactive power. */
        fq = 20, /**< Reactive power low-pass cutoff in Hz. */
        fleak = 12, /**< PLL integral decay frequency in Hz. */
        rv = .1, /**< Virtual resistance in pu. */
        xv = .09; /**< Virtual reactance in pu. */
    T imax = 1.35, /**< Circular current magnitude bound in pu. */
        vmax = 1.32; /**< Circular output voltage bound in pu. */
    /**
     * @brief Nonzero selects endpoint admittance interpolation in the high-frequency model.
     */
    int linear = 0;
    /**
     * @brief Use the common-frame PI loops for the low-frequency experiment.
     */
    bool low = false;
    T kv = .50, /**< Voltage PI gain in pu current per pu voltage. */
        kiv = 753.9822368615503, /**< Voltage PI integral gain per second. */
        fx = 3.; /**< Standby decay frequency in Hz. */
    /**
     * @brief ESS high-frequency damping mode. 0 off, 1 continuous, 2 quadratic, 3 scheduled with current
     * reserve, 4 scheduled only.
     */
    int damp = 0;
    T kd = 1.8, /**< Direct damping gain in pu current per pu voltage. */
        kqj = 1.2, /**< Quadrature damping gain in pu current per pu voltage. */
        fd = 110, /**< Band-pass center frequency in Hz. */
        bw = 200; /**< Band-pass width in Hz. */
    /**
     * @brief Storage reference transition law.
     */
    Transfer transfer = Transfer::reactance;
    /**
     * @brief Standby mismatch tracking bandwidth in Hz.
     */
    T track_hz = 50.;
    T angle_error = 0, /**< One-time angle offset in rad at takeover. */
        emf_error = 0; /**< One-time internal voltage offset in pu at takeover. */
    /**
     * @brief Protection mode. 0 off, 1 freeze injection, 2 add transient resistance, support and
     * synchronization control.
     */
    int protect = 0;
    T vtrip = .82, /**< PCC undervoltage threshold in pu. */
        itrip = 1.12, /**< Bridge overcurrent threshold in pu. */
        recovery = .010, /**< Protection hold time in seconds. */
        tvi_on = 1.05, /**< Transient resistance activation current in pu. */
        kr = 1.8; /**< Slope in pu resistance per pu excess current. */
    T arrest = 1., /**< Fraction of frequency arrest during a fault. */
        align = 80., /**< Alignment gain in rad/s per pu q voltage. */
        ramp = .015; /**< Protection release duration in seconds. */
    T transient = 1.5, /**< Transient conductance in pu current per pu voltage. */
        curtail = 1.; /**< Active current curtailment per pu voltage sag. */
    T emergency = 1.05, /**< Emergency current magnitude bound in pu. */
        qgain = 1.5, /**< Reactive current gain per pu voltage sag. */
        support = 1.; /**< Fraction of the fault current request to blend in. */
    T dc_h = 0., /**< PV DC-link energy constant in seconds. Zero disables DC regulation. */
        dc_hz = 15.; /**< PV DC regulator natural frequency in Hz. */
    /**
     * @brief High-frequency storage voltage PI. 0 off, 1 scheduled virtual reactance, 2 fixed virtual
     * reactance.
     */
    int dual = 0;
    /**
     * @brief Fundamental capacitor susceptance times series resistance, dimensionless.
     */
    T bc_rc = .006;
    T rise = .04, /**< Normalized progress at full damping. */
        fall = .55, /**< Normalized progress at the start of damping release. */
        stop = .95, /**< Normalized progress at zero damping after release. */
        head = .18, /**< Current reserve for a fully open gate in pu. */
        dmax = .35; /**< Maximum damping current magnitude in pu. */

    /**
     * @brief Copy controller parameters at initialization.
     * @tparam U Destination floating scalar.
     * @return Converted record with unchanged physical units and flags.
     */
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
/** @brief Host controller settings. */
using Params = ParamsOf<double>;

/**
 * @brief Measurements and schedule available at a PWM boundary in common synchronous d-q.
 * @tparam T Floating scalar for one record. Use double at the host boundary.
 */
template <class T> struct InputOf
{
    T vd = 1, /**< Common d voltage averaged over the preceding PWM period in pu. */
        vq = 0; /**< Common q voltage averaged over the preceding PWM period in pu. */
    T id = 0, /**< Common d bridge current toward the PCC at the sample boundary in pu. */
        iq = 0; /**< Common q bridge current toward the PCC at the sample boundary in pu. */
    /**
     * @brief Scheduled forming weight between zero (GFL) and one (GFM).
     */
    T a = 0;
    bool fired = false, /**< Trigger held high after a handover request. */
        reverse = false; /**< True for transition from GFM to GFL. */
    T dc = 1., /**< DC-link voltage in pu. */
        vcd = 1., /**< Instantaneous capacitor d voltage in pu. */
        vcq = 0.; /**< Instantaneous capacitor q voltage in pu. */

    /**
     * @brief Convert one incoming sample to controller precision.
     * @tparam U Destination floating scalar.
     * @return Converted record with unchanged physical units and flags.
     */
    template <class U> InputOf<U> cast() const noexcept
    {
        return {U(vd), U(vq), U(id), U(iq), U(a), fired, reverse, U(dc), U(vcd), U(vcq)};
    }
};
/** @brief Host measurements and schedule. */
using Input = InputOf<double>;

/**
 * @brief Command and diagnostics for one sample before applying the PWM delay.
 * @tparam T Floating scalar for one record. Use double at the host boundary.
 */
template <class T> struct OutputOf
{
    T ud, /**< Common d voltage request before PWM delay in pu. */
        uq; /**< Common q voltage request before PWM delay in pu. */
    T theta, /**< Unwrapped relative electrical angle in rad. */
        pll, /**< PLL angular rate relative to the synchronous frame in rad/s. */
        omega, /**< Virtual speed deviation in pu. */
        emf; /**< Internal voltage in pu. */
    T hd, /**< Filtered common d voltage in pu. */
        hq, /**< Filtered common q voltage in pu. */
        rd, /**< Direct current reference in pu, local except in low mode. */
        rq, /**< Quadrature current reference in pu, local except in low mode. */
        zd, /**< Direct PI integral voltage in pu, local except in low mode. */
        zq; /**< Quadrature PI integral voltage in pu, local except in low mode. */
    T p, /**< Active power in pu, positive into the grid. */
        q; /**< Reactive power in pu, hq times id minus hd times iq. */
    /**
     * @brief Limiter bit mask. Bit 0 denotes current clipping, bit 1 voltage clipping.
     */
    int limit;
    T fault = 0, /**< Fault response fraction in [0, 1]. */
        tvi = 0, /**< Transient virtual resistance in pu. */
        before = 0, /**< Current request magnitude before the common limit in pu. */
        bp = 0; /**< Band-pass voltage magnitude in pu. */
    T sync = 0, /**< Actual forming weight used by the synchronizer. */
        raw_d = 0, /**< Uncorrected local d current target in pu. */
        raw_q = 0, /**< Uncorrected local q current target in pu. */
        corr_d = 0, /**< Handover correction to d current in pu. */
        corr_q = 0; /**< Handover correction to q current in pu. */
    T add_d = 0, /**< Local damping d current before the total limit in pu. */
        add_q = 0, /**< Local damping q current before the total limit in pu. */
        gate = 0, /**< Combined current reserve and protection gate fraction. */
        window = 0; /**< Scheduled damping envelope in [0, 1]. */

    /**
     * @brief Convert a completed sample for the host or transport layer.
     * @tparam U Destination floating scalar.
     * @return Converted record with unchanged physical units and flags.
     */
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
/** @brief Host voltage commands and telemetry. */
using Output = OutputOf<double>;

namespace detail
{
/** @brief Build-selected arithmetic type inside the control ISR. */
using Real = ctrl_gt;
/** @brief Controller-precision gains and limits. */
using NativeParams = ParamsOf<Real>;
/** @brief Controller-precision measurements. */
using NativeInput = InputOf<Real>;
/** @brief Controller-precision command and telemetry. */
using NativeOutput = OutputOf<Real>;

/** @brief Mutable states for one converter. Do not share between PV and ESS instances. */
struct State
{
    /**
     * @brief Validated configuration in controller precision.
     */
    NativeParams p{};
    /**
     * @brief Reference capture, mismatch tracking and release state.
     */
    inv_gfm_handover_t handover{};
    /**
     * @brief One-sample mismatch tracking gain.
     */
    Real track_gain = 0;
    /**
     * @brief Previous trigger level for detecting a rising or falling edge.
     */
    bool edge = false;
    /**
     * @brief Remaining protection hold interval in control samples.
     */
    int hold = 0;
    Real enable = 1., /**< Protection release fraction from zero to one. */
        dc_int = 0.; /**< PV DC-link integral current in pu. */
    Real hd = 1, /**< Filtered common d voltage in pu. */
        hq = 0, /**< Filtered common q voltage in pu. */
        zd = 0, /**< Direct PI integral voltage in pu, local except in low mode. */
        zq = 0, /**< Quadrature PI integral voltage in pu, local except in low mode. */
        theta = 0, /**< Unwrapped relative electrical angle in rad. */
        pll_int = 0, /**< PLL integral rate in rad/s. */
        omega = 0, /**< Virtual speed deviation in pu. */
        emf = 1, /**< Internal voltage in pu. */
        qf = 0; /**< Filtered reactive power in pu. */
    Real zvd = 0, /**< Voltage PI d integral in pu current, local in dual mode. */
        zvq = 0; /**< Voltage PI q integral in pu current, local in dual mode. */
    Real pole = 0, /**< Discrete PCC low-pass pole. */
        kp = 0, /**< Current PI gain in pu voltage per pu current. */
        ki_dt = 0, /**< Current PI integral gain multiplied by sample time. */
        pll_kp = 0, /**< PLL proportional gain in rad/s per pu voltage. */
        pll_ki = 0; /**< PLL integral gain in rad/s squared per pu voltage. */
    Real b0 = 0, /**< Band-pass numerator coefficient, b1 = 0 and b2 = -b0. */
        a1 = 0, /**< First denominator coefficient after normalization. */
        a2 = 0; /**< Second denominator coefficient after normalization. */
    /** @brief Two-sample history for one axis of the supplementary damping filter. */
    struct Biquad
    {
        Real x1 = 0, /**< Input voltage one tick earlier in pu. */
            x2 = 0, /**< Input voltage two ticks earlier in pu. */
            y1 = 0, /**< Output voltage one tick earlier in pu. */
            y2 = 0; /**< Output voltage two ticks earlier in pu. */
    } bpd, /**< Direct-axis band-pass filter memory. */
        bpq; /**< Quadrature-axis band-pass filter memory. */
};
} // namespace detail

/** @brief Grid-following photovoltaic converter with a private current regulator and PLL. */
struct PV
{
    /**
     * @brief Validate controller settings and initialize one instance.
     * @param[in] p Parameters on the converter base. Use SI seconds and Hz.
     * @return True on success. Invalid settings leave the previous state unchanged.
     */
    bool init(const Params&) noexcept;
    /**
     * @brief Advance one sample after successful initialization.
     * @details Call once at each PWM boundary, nominally every 50 microseconds.
     * @param[in] x Previous-period PCC voltage, boundary measurements and transfer schedule.
     * @return Common d-q voltage command in pu and diagnostics for the current sample.
     */
    Output step(const Input&) noexcept;

  private:
    /**
     * @brief Controller state owned exclusively by this converter.
     */
    detail::State state_;
};

/** @brief Storage converter with PLL, VSM and bidirectional reference transfer. */
struct ESS
{
    /**
     * @brief Validate controller settings and initialize one instance.
     * @param[in] p Parameters on the converter base. Use SI seconds and Hz.
     * @return True on success. Invalid settings leave the previous state unchanged.
     */
    bool init(const Params&) noexcept;
    /**
     * @brief Advance one sample after successful initialization.
     * @details Call once at each PWM boundary, nominally every 50 microseconds.
     * @param[in] x Previous-period PCC voltage, boundary measurements and transfer schedule.
     * @return Common d-q voltage command in pu and diagnostics for the current sample.
     */
    Output step(const Input&) noexcept;

  private:
    /**
     * @brief Controller state owned exclusively by this converter.
     */
    detail::State state_;
};

} // namespace pvess
