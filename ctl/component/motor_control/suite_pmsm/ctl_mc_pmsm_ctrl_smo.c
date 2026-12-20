/**
 * @file ctl_mc_pmsm_ctrl_smo.c
 * @brief Initialize the sensorless PMSM field-oriented controller.
 * @details Sample at fs Hz and use the configured divider for speed updates. Electrical angles are in turns
 * (1.0 == 2*pi rad). Use the same pu bases throughout feedback, references and limits. Enable the ESMO during
 * open-loop ramp operation. Validate its estimate before requesting the one-way transfer.
 */

#include <ctl/math_block/gmp_math.h>

#include <ctl/component/motor_control/suite_pmsm/pmsm_ctrl_smo.h>

void ctl_init_pmsm_smo_bare_controller(pmsm_smo_controller_t* ctrl, pmsm_smo_controller_init_t* init)
{
#ifdef PMSM_CTRL_USING_DISCRETE_CTRL
    // controller implement
    ctl_init_discrete_pid(
        // d axis current controller
        &ctrl->current_ctrl[phase_d],
        // parameters for current controller
        init->current_pid_gain, init->current_Ti, init->current_Td,
        // controller frequency
        init->fs);
    ctl_set_discrete_pid_limit(&ctrl->current_ctrl[phase_d], init->voltage_limit_max, init->voltage_limit_min);

    ctl_init_discrete_pid(
        // d axis current controller
        &ctrl->current_ctrl[phase_q],
        // parameters for current controller
        init->current_pid_gain, init->current_Ti, init->current_Td,
        // controller frequency
        init->fs);
    ctl_set_discrete_pid_limit(&ctrl->current_ctrl[phase_q], init->voltage_limit_max, init->voltage_limit_min);

    ctl_init_tracking_pid(
        // speed controller
        &ctrl->spd_ctrl,
        // parameters for speed controller
        init->spd_pid_gain, init->spd_Ti, init->spd_Td,
        // saturation
        init->current_limit_max, init->current_limit_min,
        // acceleration
        init->acc_limit_max, init->acc_limit_min,
        // speed controller divider
        init->spd_ctrl_div,
        // controller frequency
        init->fs);

#else // using continuous controller

    ctl_init_pid_Tmode(
        // d axis current controller
        &ctrl->current_ctrl[phase_d],
        // parameters for current controller
        init->current_pid_gain, init->current_Ti, init->current_Td,
        // controller frequency
        init->fs);
    ctl_set_pid_limit(&ctrl->current_ctrl[phase_d], init->voltage_limit_max, init->voltage_limit_min);

    ctl_init_pid_Tmode(
        // d axis current controller
        &ctrl->current_ctrl[phase_q],
        // parameters for current controller
        init->current_pid_gain, init->current_Ti, init->current_Td,
        // controller frequency
        init->fs);
    ctl_set_pid_limit(&ctrl->current_ctrl[phase_q], init->voltage_limit_max, init->voltage_limit_min);

    ctl_init_tracking_continuous_pid(
        // speed controller
        &ctrl->spd_ctrl,
        // parameters for speed controller
        init->spd_pid_gain, init->spd_Ti, init->spd_Td,
        // saturation
        init->current_limit_max, init->current_limit_min,
        // acceleration
        init->acc_limit_max, init->acc_limit_min,
        // speed controller divider
        init->spd_ctrl_div,
        // controller frequency
        init->fs);

#endif // PMSM_CTRL_USING_DISCRETE_CTRL

    ctl_pmsm_esmo_init_t smo_init;
    smo_init.Rs = init->Rs;
    smo_init.Ld = init->Ld;
    smo_init.Lq = init->Lq;
    smo_init.flux_linkage = init->flux_linkage;
    smo_init.V_base = init->u_base;
    smo_init.I_base = init->i_base;
    smo_init.W_base = CTL_PARAM_CONST_2PI * init->speed_base_rpm * init->pole_pairs / real2param(60);
    smo_init.fs = init->fs;
    smo_init.fc_emf = init->smo_fc_e;
    smo_init.ato_bw_hz = init->ato_bw_hz;
    smo_init.fault_time_ms = init->fault_time_ms;
    smo_init.current_err_limit_pu = init->current_err_limit_pu;
    smo_init.z_margin_pu = init->z_margin_pu;

    ctl_init_pmsm_esmo(&ctrl->smo, &smo_init);
    ctl_disable_pmsm_esmo_compensate(&ctrl->smo);
    ctl_disable_pmsm_esmo_bias(&ctrl->smo);

    ctrl->ramp_freq_spd_set_sf = param2ctrl(init->fs / init->pole_pairs / init->speed_base_rpm * 60);

    ctrl->flag_enable_smo = 0;
    ctrl->flag_switch_cplt = 0;

    // controller intermediate variable
    ctl_vector3_clear(&ctrl->iab0);
    ctl_vector3_clear(&ctrl->uab0);
    ctl_vector3_clear(&ctrl->idq0);
    ctl_vector3_clear(&ctrl->udq0);

    // controller feed forward parameters
    ctl_vector2_clear(&ctrl->idq_ff);
    ctl_vector2_clear(&ctrl->vdq_ff);

    // controller set parameters
    ctl_vector3_clear(&ctrl->vab0_set);
    ctl_vector3_clear(&ctrl->vdq_set);
    ctl_vector2_clear(&ctrl->idq_set);
    ctrl->speed_set = 0;

    // attach a speed encoder object with motor controller
    ctl_attach_mtr_velocity(&ctrl->mtr_interface, &ctrl->smo.spd_out);

    // init slope f ramp generator
    ctl_init_const_slope_f_controller(&ctrl->ramp_gen, init->ramp_target_freq, init->ramp_target_freq_slope, init->fs);
    ctl_attach_mtr_position(&ctrl->mtr_interface, &ctrl->ramp_gen.enc);

    // flag stack
    ctl_disable_pmsm_smo_ctrl(ctrl);
    ctl_pmsm_smo_ctrl_valphabeta_mode(ctrl);
}

void ctl_attach_pmsm_smo_bare_output(pmsm_smo_controller_t* ctrl, tri_pwm_ift* _pwm_out)
{
    ctrl->pwm_out = _pwm_out;
}
