/**
 * @file clllc.h
 * @brief Bidirectional CLLLC/DAB plant blueprint and four-leg modulator.
 */
#ifndef CTL_DCDC_CLLLC_H
#define CTL_DCDC_CLLLC_H

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/digital_power/dcdc/dcdc_core.h>
#include <ctl/component/interface/adv_pwm_channel.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Resonant tank data, conversion bases and control design limits.
 */
typedef struct _tag_ctl_clllc_hardware
{
    parameter_gt fs;              /**< Nominal control execution rate (Hz). */
    parameter_gt f_res_hz;        /**< Series resonance (Hz). */
    parameter_gt f_sw_min_hz; /**< Minimum switching frequency in Hz. */
    parameter_gt f_sw_max_hz; /**< Maximum switching frequency in Hz. */
    parameter_gt lm_h; /**< Magnetizing inductance in H. */
    parameter_gt lr_primary_h; /**< Primary resonant inductance in H. */
    parameter_gt lr_secondary_h; /**< Secondary resonant inductance in H. */
    parameter_gt cr_primary_f; /**< Primary resonant capacitance in F. */
    parameter_gt cr_secondary_f; /**< Secondary resonant capacitance in F. */
    parameter_gt transformer_ratio; /**< Ns/Np. */
    parameter_gt c_out_f; /**< Output filter capacitance in F. */
    parameter_gt r_load_min_ohm; /**< Minimum load resistance in ohms. */
    parameter_gt tank_esr_ohm; /**< Series loss resistance of the resonant tank in ohms. */
    parameter_gt v_base; /**< Voltage base in V. */
    parameter_gt i_base; /**< Base current in A. */
    parameter_gt slope_v_pu_s; /**< Voltage reference slew rate in p.u. per second. */
    parameter_gt slope_i_pu_s; /**< Current reference slew rate in p.u. per second. */
    parameter_gt fc_current_loop; /**< Current-loop crossover frequency in Hz. */
    parameter_gt fc_voltage_loop; /**< Voltage-loop crossover frequency in Hz. */
    ctrl_gt i_limit_max; /**< Upper reference current bound in p.u. */
    ctrl_gt i_limit_min; /**< Lower reference current bound in p.u. */
    ctrl_gt modulation_max; /**< Upper signed modulation limit in p.u. */
    ctrl_gt modulation_min; /**< Lower signed modulation limit in p.u. */
} ctl_clllc_hardware_t;

/**
 * @brief Populate DCDC Core PI/filter settings from the physical resonant tank.
 * @param[out] init_config Destination for the parallel-loop gains and filter settings.
 * @param[in] hw Resonant tank parameters, control rate and operating bounds.
 */
void ctl_dcdc_blueprint_clllc_parallel(ctl_dcdc_core_init_t* init_config,
                                       const ctl_clllc_hardware_t* hw);

/**
 * @brief CLLLC modulator data and operating state.
 */
typedef struct _tag_clllc_modulator
{
    adv_pwm_channel_t leg[4]; /**< Primary A/B, then secondary A/B logical legs. */
    parameter_gt timer_clock_hz; /**< Clock driving the PWM timer in Hz. */
    parameter_gt f_nominal_hz; /**< Nominal switching frequency in Hz. */
    parameter_gt f_min_hz; /**< Minimum switching frequency in Hz. */
    parameter_gt f_max_hz; /**< Maximum switching frequency in Hz. */
    ctrl_gt f_min_pu; /**< Minimum switching frequency divided by nominal frequency. */
    ctrl_gt f_max_pu; /**< Maximum switching frequency divided by nominal frequency. */
    ctrl_gt deadband_pu; /**< Dead time as a fraction of the nominal switching period. */
    ctrl_gt max_phase_shift_pu; /**< Maximum phase shift as a fraction of a cycle. */
} clllc_modulator_t;

/**
 * @brief Initialize the CLLLC modulator.
 * @param[out] mod CLLLC modulator instance.
 * @param[in] timer_clock_hz Clock driving the PWM timer in Hz.
 * @param[in] f_nominal_hz Nominal switching frequency in Hz.
 * @param[in] f_min_hz Lower switching-frequency bound in Hz.
 * @param[in] f_max_hz Upper switching-frequency bound in Hz.
 * @param[in] deadband_s Dead time in seconds.
 * @param[in] max_phase_shift_pu Maximum phase shift as a fraction of a cycle.
 */
GMP_STATIC_INLINE void ctl_init_clllc_modulator(clllc_modulator_t* mod,
                                                 parameter_gt timer_clock_hz,
                                                 parameter_gt f_nominal_hz,
                                                 parameter_gt f_min_hz,
                                                 parameter_gt f_max_hz,
                                                 parameter_gt deadband_s,
                                                 ctrl_gt max_phase_shift_pu)
{
    int i;
    pwm_gt nominal_period = (pwm_gt)(timer_clock_hz / f_nominal_hz);
    for (i = 0; i < 4; ++i)
        ctl_init_adv_pwm_channel(&mod->leg[i], nominal_period);
    mod->timer_clock_hz = timer_clock_hz;
    mod->f_nominal_hz = f_nominal_hz;
    mod->f_min_hz = f_min_hz;
    mod->f_max_hz = f_max_hz;
    mod->f_min_pu = real2ctrl(f_min_hz / f_nominal_hz);
    mod->f_max_pu = real2ctrl(f_max_hz / f_nominal_hz);
    mod->deadband_pu = real2ctrl(deadband_s * f_nominal_hz);
    mod->max_phase_shift_pu = max_phase_shift_pu;
}

/**
 * @brief Convert a signed formal command into joint frequency/phase modulation.
 * @details Command magnitude moves the switching frequency from fmax toward
 * fmin, while command sign and magnitude set the secondary-bridge phase shift.
 * Reversing the sign therefore reverses the requested power-flow direction
 * without abandoning frequency control.  The physical sign is selected by the
 * SDPE logical-leg ordering so a wiring change does not require an algorithm edit.
 * @param[in,out] mod CLLLC modulator instance.
 * @param[in] formal_cmd Signed modulation request in [-1, 1]. Sign selects secondary phase direction.
 */
GMP_STATIC_INLINE void ctl_step_clllc_modulator(clllc_modulator_t* mod, ctrl_gt formal_cmd)
{
    ctrl_gt mag = ctl_abs(formal_cmd);
    ctrl_gt period_pu;
    ctrl_gt secondary_phase;
    ctrl_gt f_cmd_pu;
    adv_pwm_ift cmd;

    mag = ctl_sat(mag, CTL_CTRL_CONST_1, CTL_CTRL_CONST_ZERO);
    f_cmd_pu = mod->f_max_pu - ctl_mul(mag, mod->f_max_pu - mod->f_min_pu);
    secondary_phase = ctl_mul(formal_cmd, mod->max_phase_shift_pu);
    period_pu = ctl_div(CTL_CTRL_CONST_1, f_cmd_pu);

    cmd.period = period_pu;
    cmd.duty = CTL_CTRL_CONST_1_OVER_2;
    /* dead time in seconds remains constant while frequency changes. */
    cmd.deadband = ctl_div(mod->deadband_pu, period_pu);

    cmd.phase = CTL_CTRL_CONST_ZERO;
    ctl_step_adv_pwm_channel(&mod->leg[0], &cmd);
    cmd.phase = CTL_CTRL_CONST_1_OVER_2;
    ctl_step_adv_pwm_channel(&mod->leg[1], &cmd);
    cmd.phase = secondary_phase;
    ctl_step_adv_pwm_channel(&mod->leg[2], &cmd);
    cmd.phase = secondary_phase + CTL_CTRL_CONST_1_OVER_2;
    ctl_step_adv_pwm_channel(&mod->leg[3], &cmd);

}

#ifdef __cplusplus
}
#endif
#endif
