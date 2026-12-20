/**
 * @file dq_pi.hpp
 * @brief Stateful d-q PI pair and explicit tracking operations for external vector limiters.
 * @details Corresponds to ctl/component/intrinsic/complex/dq_pi.h. This native implementation
 * owns the value API and the per-sample coefficient path for fixed-point targets.
 */
#pragma once

#include <cassert>
#include <cctl/ctl_component/intrinsic/continuous/continuous_pid.hpp>
#include <cctl/ctl_component/numeric/vector.hpp>
#include <cmath>

namespace cctl::ctl_component
{
/**
 * @brief Two parallel PI axes with feedforward, shared voltage limits and integrator tracking.
 * @tparam T Signed control scalar. Allow range for the unlimited squared vector magnitude.
 * @details Each instance owns its two histories. The full step integrates before limiting.
 * For external modulation use command() and advance() separately with caller-owned integrals.
 */
template <class T = float> class dq_pi
{
  public:
    using scalar_type = T;                               ///< Representation of coefficients and samples.
    using pair_type = vector<T, 2>;                      ///< D then q, in per-unit.
    using axis_type = typename continuous_pid<T>::state; ///< One axis in parallel PI mode.
    using ctl_dq_pi_t = dq_pi;                           ///< Type used by the motor-control compositions.
    using ctl_vector2_t = pair_type;                     ///< D-q sample type shared with the coordinate transforms.

    axis_type axis[2]{};                   ///< Axis gains, integrals and applied outputs.
    pair_type error{};                     ///< Signed reference minus measurement.
    pair_type ctrl_out{};                  ///< Unlimited PI terms before feedforward.
    pair_type ff_out{};                    ///< Applied feedforward.
    pair_type out{};                       ///< Last limited command.
    bool flag_enable_feedforward = false;  ///< Include the feedforward argument.
    bool flag_enable_circle_limit = false; ///< Limit the shared Euclidean magnitude.
    bool flag_enable_rect_limit = true;    ///< Enforce the component-wise limits last.

    /**
     * @brief Configure gains in continuous units, as in ctl_init_dq_pi.
     * @param[in] kp_d Direct proportional gain.
     * @param[in] ki_d Direct integral gain per second.
     * @param[in] kp_q Quadrature proportional gain.
     * @param[in] ki_q Quadrature integral gain per second.
     * @param[in] fs Positive control frequency in Hz, representable in T.
     */
    void init(T kp_d, T ki_d, T kp_q, T ki_q, T fs)
    {
        assert(fs > T{});
        configure({{kp_d, kp_q}}, {{ki_d / fs, ki_q / fs}});
    }

    /**
     * @brief Configure per-sample gains without storing a large sampling frequency in a Q format.
     * @param[in] kp Proportional gains, d then q.
     * @param[in] ki_ts Integral gains already multiplied by the sample interval.
     */
    void configure(pair_type kp, pair_type ki_ts)
    {
        *this = dq_pi{};
        for (unsigned i = 0; i < 2; ++i)
        {
            axis[i].kp = kp[i];
            axis[i].ki = ki_ts[i];
            axis[i].set_int_limit(T(0.8), T(-0.8));
            axis[i].out_min = T(-1);
            axis[i].out_max = T(1);
        }
    }

    /** @brief Reset both histories and reported values, retaining gains and limits. */
    void clear()
    {
        for (auto& a : axis)
            a.clear();
        error = ctrl_out = ff_out = out = {};
    }

    /**
     * @brief Advance a sample and return the limited d-q command.
     * @param[in] reference Target in input pu.
     * @param[in] measured Measurement on the same base.
     * @param[in] feedforward Optional additive output in pu, used only if enabled.
     * @return Command in output pu after circle and rectangle limiting.
     */
    pair_type step(pair_type reference, pair_type measured, pair_type feedforward = {})
    {
        error = reference - measured;
        for (unsigned i = 0; i < 2; ++i)
            ctrl_out[i] = axis[i].step_par_raw(error[i]);
        ff_out = flag_enable_feedforward ? feedforward : pair_type{};
        out = ctrl_out + ff_out;
        if (flag_enable_circle_limit)
            out = out.limited_squared(radius_sq_);
        if (flag_enable_rect_limit)
            out = out.clamped(lower_, upper_);
        for (unsigned i = 0; i < 2; ++i)
        {
            auto& a = axis[i];
            a.out = out[i] - ff_out[i];
            a.clamping_correction_using_real_output(a.out);
        }
        return out;
    }

    /**
     * @brief Set the radial bound, retaining the enable flag.
     * @param[in] radius Nonnegative radius in pu.
     */
    void set_circle_limit(T radius)
    {
        assert(radius >= T{});
        set_circle_limit_sq(radius * radius);
    }

    /**
     * @brief Set the stored squared radius.
     * @param[in] value Nonnegative squared limit in pu squared.
     */
    void set_circle_limit_sq(T value)
    {
        assert(value >= T{});
        radius_sq_ = value;
    }

    /**
     * @brief Set axis bounds.
     * @param[in] upper Maximum d and q values in pu.
     * @param[in] lower Minimum d and q values in pu.
     */
    void set_rect_limit(pair_type upper, pair_type lower)
    {
        assert(lower[0] <= upper[0] && lower[1] <= upper[1]);
        upper_ = upper;
        lower_ = lower;
    }

    /** @brief Include feedforward in the commanded voltage. */
    void enable_feedforward()
    {
        flag_enable_feedforward = true;
    }
    /** @brief Ignore feedforward without clearing the histories. */
    void disable_feedforward()
    {
        flag_enable_feedforward = false;
    }
    /** @brief Apply the stored radius before the component bounds. */
    void enable_circle_limit()
    {
        flag_enable_circle_limit = true;
    }
    /** @brief Bypass the shared magnitude limit. */
    void disable_circle_limit()
    {
        flag_enable_circle_limit = false;
    }
    /** @brief Apply the stored d and q bounds. */
    void enable_rect_limit()
    {
        flag_enable_rect_limit = true;
    }
    /** @brief Bypass the component bounds. */
    void disable_rect_limit()
    {
        flag_enable_rect_limit = false;
    }

    /**
     * @brief Compute an axis command from the previous integral, before external limiting.
     * @param[in] kp Proportional gain.
     * @param[in] error Reference minus measurement in pu.
     * @param[in] integral Previous integral contribution in pu.
     * @param[in] feedforward Additive output in pu.
     * @return Unlimited command in pu.
     */
    static constexpr T command(T kp, T error, T integral, T feedforward = {})
    {
        return (feedforward + kp * error) + integral;
    }

    /**
     * @brief Advance a single externally limited axis by forward Euler, once per sample.
     * @param[in] integral Current integral contribution in pu.
     * @param[in] error Effective integrator input in pu.
     * @param[in] residual Applied minus requested voltage in this axis frame.
     * @param[in] kp Proportional gain. Zero disables residual tracking.
     * @param[in] ki Integral gain per second.
     * @param[in] leak Nonnegative decay rate per second.
     * @param[in] dt Sample interval in seconds, or one for per-sample gains.
     * @return Integral contribution for the next sample.
     */
    static constexpr T advance(T integral, T error, T residual, T kp, T ki, T leak, T dt)
    {
        const T tracked = kp != T{} ? error + residual / kp : error;
        return integral + dt * (ki * tracked - leak * integral);
    }

  private:
    T radius_sq_ = T(1);
    pair_type upper_{{T(1), T(1)}};
    pair_type lower_{{T(-1), T(-1)}};
};
} // namespace cctl::ctl_component
