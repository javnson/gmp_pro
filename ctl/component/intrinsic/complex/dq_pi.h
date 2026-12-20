/**
 * @file dq_pi.h
 * @brief D-q PI control with two independent axes and coordinated output limits.
 * @details All vectors use the order [d, q] in one rotating frame. Keep reference and measurement on the same
 * base. Outputs, feedforward and integrals use the output base. Run once per sample at fs Hz.
 * @version 0.1
 * @date 2026-07-28
 */

#ifndef _FILE_CTL_DQ_PI_H_
#define _FILE_CTL_DQ_PI_H_

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/continuous/continuous_pid.h>
#include <ctl/math_block/vector_lite/vector2.h>

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/**
 * @defgroup dq_pi_controller Decoupled D-Q PI Controller
 * @ingroup CTL_INTRINSIC_COMPLEX
 * @brief Two independent PI axes with optional feedforward, circular limiting,
 * rectangular limiting, and external-limit anti-windup.
 * @{
 */

/**
 * @brief Two PI states and one limiter shared by the d and q commands.
 */
typedef struct _tag_ctl_dq_pi_t
{
    ctl_pid_t axis[2]; /**< PI states, d at index 0 and q at index 1. */

    ctl_vector2_t error; /**< Target minus feedback in input pu. */
    ctl_vector2_t ctrl_out; /**< Unconstrained PI command before feedforward in output pu. */
    ctl_vector2_t ff_out; /**< Applied feedforward in output pu, or zero if disabled. */
    ctl_vector2_t out; /**< Command after both enabled limiters in output pu. */

    ctrl_gt circle_limit_sq; /**< Squared vector radius in output pu squared. */
    ctl_vector2_t rect_limit_max; /**< Upper d and q bounds in output pu. */
    ctl_vector2_t rect_limit_min; /**< Lower d and q bounds in output pu. */

    fast_gt flag_enable_feedforward; /**< Enables addition of the feedforward vector. */
    fast_gt flag_enable_circle_limit; /**< Enables circular limiting. */
    fast_gt flag_enable_rect_limit; /**< Enables rectangular limiting. */
} ctl_dq_pi_t;

/**
 * @brief Configure the parallel PI pair before the control loop starts.
 * @details The PID initializer divides each continuous integral gain by fs once. The initial integral bounds
 * are +/-0.8 pu. Both feedforward and circular limiting start disabled.
 * @param[out] dq Storage for both axis regulators, limits and diagnostics.
 * @param[in] kp_d Direct-axis gain in output pu per input pu.
 * @param[in] ki_d Direct-axis continuous integral gain in output pu per input pu per second.
 * @param[in] kp_q Quadrature-axis gain in output pu per input pu.
 * @param[in] ki_q Quadrature-axis continuous integral gain in output pu per input pu per second.
 * @param[in] fs Positive execution frequency in Hz.
 * @post Initialization clears the histories and selects rectangular limits of +/-1 pu.
 */
void ctl_init_dq_pi(ctl_dq_pi_t* dq, parameter_gt kp_d, parameter_gt ki_d, parameter_gt kp_q,
                    parameter_gt ki_q, parameter_gt fs);

/**
 * @brief Clear integrals, cached outputs and tracking errors between runs.
 * @param[in,out] dq Initialized d-q PI instance.
 * @post Gains, bounds and enable flags are preserved.
 */
GMP_STATIC_INLINE void ctl_clear_dq_pi(ctl_dq_pi_t* dq)
{
    ctl_clear_pid(&dq->axis[0]);
    ctl_clear_pid(&dq->axis[1]);
    ctl_vector2_clear(&dq->error);
    ctl_vector2_clear(&dq->ctrl_out);
    ctl_vector2_clear(&dq->ff_out);
    ctl_vector2_clear(&dq->out);
}

/**
 * @brief Compute a complete d-q command and perform anti-windup once per sample.
 * @details This entry point integrates the new error first. It adds feedforward, limits the vector magnitude,
 * then applies per-axis bounds. Each integrator tracks the limited command minus feedforward and its own
 * proportional contribution. Use the split axis functions when an external limiter must see the previous
 * integral instead.
 * @param[in,out] dq Initialized d-q PI instance.
 * @param[in] target D and q references in input pu.
 * @param[in] feedback D and q measurements in input pu.
 * @param[in] feedforward Additive output vector in pu. May be null only when feedforward is disabled.
 * @param[out] output Optional limited d-q vector in output pu. May be null.
 * @post The limited command remains available in dq->out.
 */
GMP_STATIC_INLINE void ctl_step_dq_pi(ctl_dq_pi_t* dq, const ctl_vector2_t* target,
                                      const ctl_vector2_t* feedback, const ctl_vector2_t* feedforward,
                                      ctl_vector2_t* output)
{
    ctl_vector2_t command;
    uint_fast8_t axis; /**< PI states, d at index 0 and q at index 1. */

    gmp_ctl_assert(dq);
    gmp_ctl_assert(target);
    gmp_ctl_assert(feedback);

    for (axis = 0; axis < 2; ++axis)
    {
        dq->error.dat[axis] = target->dat[axis] - feedback->dat[axis];
        dq->ctrl_out.dat[axis] = ctl_step_pid_par_raw(&dq->axis[axis], dq->error.dat[axis]);
    }

    if (dq->flag_enable_feedforward)
    {
        gmp_ctl_assert(feedforward);
        ctl_vector2_copy(&dq->ff_out, feedforward);
    }
    else
    {
        ctl_vector2_clear(&dq->ff_out);
    }
    ctl_vector2_add(&command, &dq->ctrl_out, &dq->ff_out);

    if (dq->flag_enable_circle_limit)
        ctl_vector2_sat_circle_sq(&command, &command, dq->circle_limit_sq);

    if (dq->flag_enable_rect_limit)
        ctl_vector2_sat_rect(&command, &command, &dq->rect_limit_max, &dq->rect_limit_min);

    ctl_vector2_copy(&dq->out, &command);

    for (axis = 0; axis < 2; ++axis)
    {
        ctrl_gt applied_ctrl = dq->out.dat[axis] - dq->ff_out.dat[axis];
        ctl_pid_clamping_correction_using_real_output(&dq->axis[axis], applied_ctrl);
        dq->axis[axis].out = applied_ctrl;
    }

    if (output)
        ctl_vector2_copy(output, &dq->out);
}

/**
 * @brief Store the vector magnitude limit before the next control step.
 * @param[in,out] dq Initialized d-q PI instance.
 * @param[in] radius Nonnegative Euclidean radius in output pu.
 * @post The corresponding enable flag is unchanged.
 */
GMP_STATIC_INLINE void ctl_set_dq_pi_circle_limit(ctl_dq_pi_t* dq, ctrl_gt radius)
{
    gmp_ctl_assert(radius >= CTL_CTRL_CONST_ZERO);
    dq->circle_limit_sq = ctl_mul(radius, radius);
}

/**
 * @brief Store a precomputed limit for the squared d-q norm.
 * @param[in,out] dq Initialized d-q PI instance.
 * @param[in] radius_sq Nonnegative squared radius in output pu squared.
 * @post The corresponding enable flag is unchanged.
 */
GMP_STATIC_INLINE void ctl_set_dq_pi_circle_limit_sq(ctl_dq_pi_t* dq, ctrl_gt radius_sq)
{
    gmp_ctl_assert(radius_sq >= CTL_CTRL_CONST_ZERO);
    dq->circle_limit_sq = radius_sq;
}

/**
 * @brief Store component-wise bounds for the rectangular limiter.
 * @param[in,out] dq Initialized d-q PI instance.
 * @param[in] limit_max Inclusive upper bounds for d and q in output pu.
 * @param[in] limit_min Inclusive lower bounds in output pu, each no greater than its upper bound.
 * @post The corresponding enable flag is unchanged.
 */
GMP_STATIC_INLINE void ctl_set_dq_pi_rect_limit(ctl_dq_pi_t* dq, const ctl_vector2_t* limit_max,
                                                const ctl_vector2_t* limit_min)
{
    gmp_ctl_assert(limit_max);
    gmp_ctl_assert(limit_min);
    gmp_ctl_assert(limit_max->dat[0] >= limit_min->dat[0]);
    gmp_ctl_assert(limit_max->dat[1] >= limit_min->dat[1]);
    ctl_vector2_copy(&dq->rect_limit_max, limit_max);
    ctl_vector2_copy(&dq->rect_limit_min, limit_min);
}

/**
 * @brief Enable feedforward for subsequent samples.
 * @details When enabled, supply a valid vector at every step.
 * @param[in,out] dq Initialized d-q PI instance.
 * @post Existing integrator states are retained.
 */
GMP_STATIC_INLINE void ctl_enable_dq_pi_feedforward(ctl_dq_pi_t* dq)
{
    dq->flag_enable_feedforward = 1;
}

/**
 * @brief Disable feedforward for subsequent samples.
 * @details When enabled, supply a valid vector at every step.
 * @param[in,out] dq Initialized d-q PI instance.
 * @post Existing integrator states are retained.
 */
GMP_STATIC_INLINE void ctl_disable_dq_pi_feedforward(ctl_dq_pi_t* dq)
{
    dq->flag_enable_feedforward = 0;
}

/**
 * @brief Enable the circular magnitude limit for subsequent samples.
 * @details The circular limit acts before either rectangular bound.
 * @param[in,out] dq Initialized d-q PI instance.
 * @post Existing integrator states are retained.
 */
GMP_STATIC_INLINE void ctl_enable_dq_pi_circle_limit(ctl_dq_pi_t* dq)
{
    dq->flag_enable_circle_limit = 1;
}

/**
 * @brief Disable the circular magnitude limit for subsequent samples.
 * @details The circular limit acts before either rectangular bound.
 * @param[in,out] dq Initialized d-q PI instance.
 * @post Existing integrator states are retained.
 */
GMP_STATIC_INLINE void ctl_disable_dq_pi_circle_limit(ctl_dq_pi_t* dq)
{
    dq->flag_enable_circle_limit = 0;
}

/**
 * @brief Enable the d and q axis limits for subsequent samples.
 * @details The stored minimum and maximum survive disabling.
 * @param[in,out] dq Initialized d-q PI instance.
 * @post Existing integrator states are retained.
 */
GMP_STATIC_INLINE void ctl_enable_dq_pi_rect_limit(ctl_dq_pi_t* dq)
{
    dq->flag_enable_rect_limit = 1;
}

/**
 * @brief Disable the d and q axis limits for subsequent samples.
 * @details The stored minimum and maximum survive disabling.
 * @param[in,out] dq Initialized d-q PI instance.
 * @post Existing integrator states are retained.
 */
GMP_STATIC_INLINE void ctl_disable_dq_pi_rect_limit(ctl_dq_pi_t* dq)
{
    dq->flag_enable_rect_limit = 0;
}

/**
 * @brief Evaluate one d or q axis before externally coordinated vector limiting.
 * @details Explicit PI form for controllers that apply a transition weight or a
 * coordinate transform between command evaluation and anti-windup. Evaluate both
 * axes using the previous integral states. Then limit the combined vector and
 * call ctl_step_dq_pi_axis_integral once for each axis. This split API leaves
 * the existing integrate-first ctl_step_dq_pi contract unchanged.
 * @param[in] kp Proportional gain in pu output per pu error.
 * @param[in] error Signed tracking error in the controller frame (pu).
 * @param[in] integral Integral contribution at the start of this sample (pu).
 * @param[in] feedforward Additive command in the same frame (pu), or zero.
 * @return Unlimited axis command, evaluated as (feedforward + kp * error) + integral.
 */
GMP_STATIC_INLINE ctrl_gt ctl_dq_pi_axis_command(ctrl_gt kp, ctrl_gt error, ctrl_gt integral, ctrl_gt feedforward)
{
    return ctl_add(ctl_add(feedforward, ctl_mul(kp, error)), integral);
}

/**
 * @brief Advance one externally limited d or q PI integral by forward Euler.
 * @details The caller supplies the limiting residual after rotating it back to
 * the axis frame, with optional error weighting. No internal clamp is applied.
 * For gains already scaled per sample, use dt = 1 and scale both ki and leak.
 * @param[in] integral Integral contribution at the start of this sample (pu).
 * @param[in] error Effective axis error used by the integrator (pu).
 * @param[in] residual Applied minus requested command in the controller frame (pu).
 * @param[in] kp Proportional gain. Zero disables residual tracking for a pure I loop.
 * @param[in] ki Integral gain per second.
 * @param[in] leak Nonnegative decay rate per second, or zero.
 * @param[in] dt Positive sampling interval in seconds.
 * @return Integral contribution for the next sample (pu). Store it once.
 */
GMP_STATIC_INLINE ctrl_gt ctl_step_dq_pi_axis_integral(ctrl_gt integral,
    ctrl_gt error,
    ctrl_gt residual,
    ctrl_gt kp,
    ctrl_gt ki,
    ctrl_gt leak,
    ctrl_gt dt)
{
    const ctrl_gt tracked = kp != CTL_CTRL_CONST_ZERO ? ctl_add(error, ctl_div(residual, kp)) : error;
    const ctrl_gt rate = ctl_sub(ctl_mul(ki, tracked), ctl_mul(leak, integral));
    return ctl_add(integral, ctl_mul(dt, rate));
}

/** @} */

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_CTL_DQ_PI_H_
