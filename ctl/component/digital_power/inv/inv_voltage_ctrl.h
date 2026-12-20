/**
 * @file inv_voltage_ctrl.h
 * @brief Capacitor-voltage outer loop for an LC-filtered inverter.
 */

#ifndef _FILE_DP_INV_VOLTAGE_CTRL_H_
#define _FILE_DP_INV_VOLTAGE_CTRL_H_

#include <ctl/math_block/gmp_math.h>
#include <ctl/math_block/coordinate/coord_trans.h>

#include <ctl/component/interface/interface_base.h>

#include <ctl/component/intrinsic/continuous/continuous_pid.h>
#include <ctl/component/intrinsic/discrete/biquad_filter.h>

#include <ctl/component/digital_power/inv/gfl_core.h>

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/**
 * @brief Stand-alone inverter capacitor-voltage controller.
 * @details This is an outer loop. It transforms the attached capacitor voltage
 * with the inner current loop's phasor, regulates d/q voltage with parallel PI
 * controllers, and writes the resulting current reference to the inner loop.
 */
typedef struct _tag_inv_voltage_ctrl
{
    /* Attached ports. */
    ctl_vector2_t* vab; /**< Terminal voltage in stationary alpha-beta coordinates in p.u. */
    ctl_vector2_t* phasor; /**< Electrical sine and cosine indexed by phasor_sin and phasor_cos. */
    ctl_vector2_t* idq_sink; /**< Writable current-loop d-q command in p.u. */

    /* References, feedback and outputs. */
    ctl_vector2_t vdq_set; /**< D-q capacitor voltage command in p.u. */
    ctl_vector2_t vdq; /**< Measured d-q terminal voltage in p.u. */
    ctl_vector2_t idq_pi; /**< Voltage PI current output in p.u. */
    ctl_vector2_t idq_ff_decouple; /**< Capacitive decoupling current in p.u. */
    ctl_vector2_t idq_unlimited; /**< D-q current request before magnitude and axis limits in p.u. */
    ctl_vector2_t idq_out; /**< Limited output current command in p.u. */

    ctl_pid_t pid_vdq[2]; /**< Ordinary capacitor-voltage PI controllers. */

    ctrl_gt coef_ff_decouple; /**< omega*C*Vbase/Ibase in per-unit. */
    ctrl_gt current_circle_limit; /**< D-q current-vector magnitude limit (p.u.). */
    ctrl_gt current_square_limit; /**< Independent absolute d/q-axis limit (p.u.). */

    fast_gt flag_enable; /**< Nonzero enables the control action. */
    fast_gt flag_enable_decouple; /**< Nonzero enables cross-coupling feedforward. */
    fast_gt flag_enable_circle_limit; /**< Nonzero enables d-q current magnitude limiting. */
    fast_gt flag_enable_square_limit; /**< Nonzero enables individual d-axis and q-axis limits. */
} inv_voltage_ctrl_t;

/**
 * @brief Initialization parameters for the stand-alone voltage outer loop.
 */
typedef struct _tag_inv_voltage_ctrl_init
{
    parameter_gt fs; /**< Positive control execution rate in Hz. */
    parameter_gt freq_base; /**< Nominal electrical grid frequency in Hz. */
    parameter_gt v_base; /**< Voltage base in V for per-unit conversion. */
    parameter_gt i_base; /**< Current base in A for per-unit conversion. */
    parameter_gt filter_C; /**< Shunt filter capacitance in F. */

    parameter_gt voltage_loop_bw; /**< Voltage-loop design bandwidth in Hz. */
    parameter_gt voltage_loop_zero; /**< Voltage PI zero frequency in Hz. */

    parameter_gt current_circle_limit; /**< D-q current-vector magnitude limit (p.u.). */
    parameter_gt current_square_limit; /**< Independent absolute d/q-axis limit (p.u.). */
    fast_gt flag_enable_circle_limit; /**< Nonzero enables d-q current magnitude limiting. */
    fast_gt flag_enable_square_limit; /**< Nonzero enables individual d-axis and q-axis limits. */
} inv_voltage_ctrl_init_t;

/**
 * @brief Derive voltage-loop bandwidth, PI zero and current limits from the GFL plant parameters.
 * @param[out] voltage_init Prepared voltage-loop design including capacitor value in F.
 * @param[in] gfl_init GFL design including control and nominal electrical frequencies in Hz.
 */
void ctl_auto_tuning_voltage_inv(inv_voltage_ctrl_init_t* voltage_init, const gfl_inv_ctrl_init_t* gfl_init);
/**
 * @brief Configure capacitor-voltage gains, feedforward and current bounds before enabling the loop.
 * @param[in,out] voltage Capacitor-voltage controller state.
 * @param[in] init Design settings with positive control rate fs in Hz.
 */
void ctl_update_voltage_inv_coeff(inv_voltage_ctrl_t* voltage, const inv_voltage_ctrl_init_t* init);
/**
 * @brief Initialize an inactive voltage loop with feedforward enabled and disconnected ports.
 * @param[in,out] voltage Capacitor-voltage controller state.
 * @param[in] init Design settings with positive control rate fs in Hz.
 */
void ctl_init_voltage_inv(inv_voltage_ctrl_t* voltage, const inv_voltage_ctrl_init_t* init);

/**
 * @brief Reset the voltage regulator state and current-command history.
 * @param[in,out] voltage Capacitor-voltage controller state.
 */
GMP_STATIC_INLINE void ctl_clear_voltage_inv(inv_voltage_ctrl_t* voltage)
{
    ctl_clear_pid(&voltage->pid_vdq[phase_d]);
    ctl_clear_pid(&voltage->pid_vdq[phase_q]);
    ctl_vector2_clear(&voltage->vdq);
    ctl_vector2_clear(&voltage->idq_pi);
    ctl_vector2_clear(&voltage->idq_ff_decouple);
    ctl_vector2_clear(&voltage->idq_unlimited);
    ctl_vector2_clear(&voltage->idq_out);
}

/**
 * @brief Run one capacitor-voltage tick at fs and publish the limited current command to the sink.
 * @details Supply the live terminal voltage and phasor before this step. The output goes to idq_sink in p.u. for
 * the inner current loop. Disabling the loop zeros an attached sink.
 * @param[in,out] voltage Capacitor-voltage controller state.
 */
GMP_STATIC_INLINE void ctl_step_voltage_inv_ctrl(inv_voltage_ctrl_t* voltage)
{
    gmp_ctl_assert(voltage);

    if (!voltage->flag_enable)
    {
        ctl_vector2_clear(&voltage->idq_pi);
        ctl_vector2_clear(&voltage->idq_ff_decouple);
        ctl_vector2_clear(&voltage->idq_unlimited);
        ctl_vector2_clear(&voltage->idq_out);
        if (voltage->idq_sink != NULL)
            ctl_vector2_clear(voltage->idq_sink);
        return;
    }

    gmp_ctl_assert(voltage->vab);
    gmp_ctl_assert(voltage->phasor);
    gmp_ctl_assert(voltage->idq_sink);

    ctl_ct_park2(voltage->vab, voltage->phasor, &voltage->vdq);

    if (voltage->flag_enable_decouple)
    {
        /*
         * iCd = C(dvd/dt - omega*vq)
         * iCq = C(dvq/dt + omega*vd)
         */
        voltage->idq_ff_decouple.dat[phase_d] =
            -ctl_mul(voltage->coef_ff_decouple, voltage->vdq.dat[phase_q]);
        voltage->idq_ff_decouple.dat[phase_q] =
            ctl_mul(voltage->coef_ff_decouple, voltage->vdq.dat[phase_d]);
    }
    else
    {
        ctl_vector2_clear(&voltage->idq_ff_decouple);
    }

    voltage->idq_pi.dat[phase_d] =
        ctl_step_pid_par_raw(&voltage->pid_vdq[phase_d],
                             voltage->vdq_set.dat[phase_d] - voltage->vdq.dat[phase_d]);
    voltage->idq_pi.dat[phase_q] =
        ctl_step_pid_par_raw(&voltage->pid_vdq[phase_q],
                             voltage->vdq_set.dat[phase_q] - voltage->vdq.dat[phase_q]);

    ctl_vector2_add(&voltage->idq_unlimited, &voltage->idq_pi, &voltage->idq_ff_decouple);
    ctl_vector2_copy(&voltage->idq_out, &voltage->idq_unlimited);

    /* Limit the complete command so circular limiting retains the d-q direction. */
    if (voltage->flag_enable_circle_limit)
        ctl_vector2_sat_circle(&voltage->idq_out, &voltage->idq_out, voltage->current_circle_limit);

    if (voltage->flag_enable_square_limit)
        ctl_vector2_sat_square(&voltage->idq_out, &voltage->idq_out, voltage->current_square_limit);

    /*
     * Return the final actuator result (with feed-forward removed) to each
     * ordinary PID integrator. This supports either limiter and their
     * intersection without imposing an early per-axis PID saturation.
     */
    ctl_pid_clamping_correction_using_real_output(
        &voltage->pid_vdq[phase_d],
        voltage->idq_out.dat[phase_d] - voltage->idq_ff_decouple.dat[phase_d]);
    ctl_pid_clamping_correction_using_real_output(
        &voltage->pid_vdq[phase_q],
        voltage->idq_out.dat[phase_q] - voltage->idq_ff_decouple.dat[phase_q]);
    voltage->pid_vdq[phase_d].out =
        voltage->idq_out.dat[phase_d] - voltage->idq_ff_decouple.dat[phase_d];
    voltage->pid_vdq[phase_q].out =
        voltage->idq_out.dat[phase_q] - voltage->idq_ff_decouple.dat[phase_q];

    ctl_vector2_copy(voltage->idq_sink, &voltage->idq_out);
}

/**
 * @brief Bind capacitor voltage, reference frame and writable d-q current command.
 * @param[in,out] voltage Capacitor-voltage controller state.
 * @param[in] vab Live stationary alpha-beta terminal voltage in p.u.
 * @param[in] phasor Unit phasor containing sine and cosine of the electrical angle.
 * @param[out] idq_sink Borrowed storage for the d-q current request in p.u.
 */
GMP_STATIC_INLINE void ctl_attach_voltage_inv(inv_voltage_ctrl_t* voltage, ctl_vector2_t* vab,
                                              ctl_vector2_t* phasor, ctl_vector2_t* idq_sink)
{
    gmp_ctl_assert(voltage);
    voltage->vab = vab;
    voltage->phasor = phasor;
    voltage->idq_sink = idq_sink;
}

/**
 * @brief Connect the outer loop to the GFL voltage, frame and current-reference ports.
 * @param[in,out] voltage Capacitor-voltage controller state.
 * @param[in,out] current GFL core providing feedback and accepting the generated command.
 */
GMP_STATIC_INLINE void ctl_attach_voltage_inv_to_gfl(inv_voltage_ctrl_t* voltage, gfl_inv_ctrl_t* current)
{
    gmp_ctl_assert(current);
    ctl_attach_voltage_inv(voltage, (ctl_vector2_t*)&current->vab0, &current->phasor, &current->idq_set);
}

/**
 * @brief Set the capacitor-voltage reference for the next voltage-loop sample.
 * @param[in,out] voltage Capacitor-voltage controller state.
 * @param[in] vd d-axis voltage command in p.u.
 * @param[in] vq q-axis voltage command in p.u.
 */
GMP_STATIC_INLINE void ctl_set_voltage_inv_reference(inv_voltage_ctrl_t* voltage, ctrl_gt vd, ctrl_gt vq)
{
    voltage->vdq_set.dat[phase_d] = vd;
    voltage->vdq_set.dat[phase_q] = vq;
}

/**
 * @brief Enable the outer voltage loop after attaching feedback and command storage.
 * @param[in,out] voltage Capacitor-voltage controller state.
 */
GMP_STATIC_INLINE void ctl_enable_voltage_inv(inv_voltage_ctrl_t* voltage)
{
    voltage->flag_enable = 1;
}

/**
 * @brief Inhibit the outer loop and request zero current at the next step.
 * @param[in,out] voltage Capacitor-voltage controller state.
 */
GMP_STATIC_INLINE void ctl_disable_voltage_inv(inv_voltage_ctrl_t* voltage)
{
    voltage->flag_enable = 0;
}

/**
 * @brief Enable capacitive cross-coupling feedforward.
 * @param[in,out] voltage Capacitor-voltage controller state.
 */
GMP_STATIC_INLINE void ctl_enable_voltage_inv_decouple(inv_voltage_ctrl_t* voltage)
{
    voltage->flag_enable_decouple = 1;
}

/**
 * @brief Bypass capacitive cross-coupling feedforward.
 * @param[in,out] voltage Capacitor-voltage controller state.
 */
GMP_STATIC_INLINE void ctl_disable_voltage_inv_decouple(inv_voltage_ctrl_t* voltage)
{
    voltage->flag_enable_decouple = 0;
}

/**
 * @brief Set the maximum d-q current magnitude without changing its enable flag.
 * @param[in,out] voltage Capacitor-voltage controller state.
 * @param[in] limit Nonnegative current limit in p.u.
 */
GMP_STATIC_INLINE void ctl_set_voltage_inv_circle_limit(inv_voltage_ctrl_t* voltage, ctrl_gt limit)
{
    gmp_ctl_assert(limit >= CTL_CTRL_CONST_ZERO);
    voltage->current_circle_limit = limit;
}

/**
 * @brief Set the symmetric per-axis current bound without changing its enable flag.
 * @param[in,out] voltage Capacitor-voltage controller state.
 * @param[in] limit Nonnegative current limit in p.u.
 */
GMP_STATIC_INLINE void ctl_set_voltage_inv_square_limit(inv_voltage_ctrl_t* voltage, ctrl_gt limit)
{
    gmp_ctl_assert(limit >= CTL_CTRL_CONST_ZERO);
    voltage->current_square_limit = limit;
}

/**
 * @brief Enable magnitude limiting before any per-axis clamp.
 * @param[in,out] voltage Capacitor-voltage controller state.
 */
GMP_STATIC_INLINE void ctl_enable_voltage_inv_circle_limit(inv_voltage_ctrl_t* voltage)
{
    voltage->flag_enable_circle_limit = 1;
}

/**
 * @brief Bypass the current magnitude bound.
 * @param[in,out] voltage Capacitor-voltage controller state.
 */
GMP_STATIC_INLINE void ctl_disable_voltage_inv_circle_limit(inv_voltage_ctrl_t* voltage)
{
    voltage->flag_enable_circle_limit = 0;
}

/**
 * @brief Enable symmetric per-axis clamping after any magnitude limit.
 * @param[in,out] voltage Capacitor-voltage controller state.
 */
GMP_STATIC_INLINE void ctl_enable_voltage_inv_square_limit(inv_voltage_ctrl_t* voltage)
{
    voltage->flag_enable_square_limit = 1;
}

/**
 * @brief Bypass the individual d-axis and q-axis clamps.
 * @param[in,out] voltage Capacitor-voltage controller state.
 */
GMP_STATIC_INLINE void ctl_disable_voltage_inv_square_limit(inv_voltage_ctrl_t* voltage)
{
    voltage->flag_enable_square_limit = 0;
}

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_DP_INV_VOLTAGE_CTRL_H_
