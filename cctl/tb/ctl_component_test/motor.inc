/**
 * @file motor.inc
 * @brief Checks for motor control, estimation and motion-planning functions.
 */
BENCH_CASE(dtc_svm_core)
{
    BIND(dtc_svm_core);
    DATA(dtc_svm_ctrl_t) ctrl = EMPTY;
    DATA(ctl_vector2_t) current = {{.25, -.5}};
    ctrl.iab_meas = &current;
    ctrl.vab_out.dat[0] = .625;
    ctrl.vab_out.dat[1] = .25;
    ctrl.coef_rs_pu = .5;
    ctrl.coef_ts_wbase = .25;
    ctrl.coef_drift_comp = .875;
    ctrl.v_max_pu = 1.;
    CALL(ctrl, set_ref, ctl_set_dtc_svm_ref, -.25, .375);
    POINT("torque reference", ctrl.torque_ref_pu, -.25);
    CALL0(ctrl, step, ctl_step_dtc_svm);
    POINT("disabled", ctrl.flux_mag_pu, 0.);
    CALL0(ctrl, enable, ctl_enable_dtc_svm);
    CALL0(ctrl, step, ctl_step_dtc_svm);
    // (v - R i) Ts = (.125, .125), torque = flux x current.
    POINT("alpha flux", ctrl.flux_ab_pu.dat[0], .125);
    POINT("beta flux", ctrl.flux_ab_pu.dat[1], .125);
    POINT("flux norm", ctrl.flux_mag_pu, sqrt(2.) / 8.);
    POINT("torque", ctrl.torque_est_pu, -.09375);
    POINT("flux cosine", ctrl.flux_phasor.dat[0], sqrt(.5));
    ctrl.vab_out.dat[1] = -.5;
    CALL0(ctrl, disable, ctl_disable_dtc_svm);
    POINT("disable clears voltage", ctrl.vab_out.dat[1], 0.);
}

BENCH_CASE(spm_fw_distributor)
{
    BIND(spm_fw_distributor);
    DATA(ctl_spm_fw_distributor_t) dist = EMPTY;
    // A quarter turn is the positive q-axis. The trigonometric API expects turns.
    for (int direction = -1; direction <= 1; direction += 2)
    {
        Real im = (Real)(direction * .75);
        CALL(dist, step, ctl_step_spm_fw_distributor, im, 0., 0.);
        POINT("base angle (turns)", dist.alpha_out_pu, direction < 0 ? .75 : .25);
        POINT("d component", dist.idq_ref.dat[0], 0.);
        POINT("q component", dist.idq_ref.dat[1], im);
    }
    CALL0(dist, clear, ctl_clear_spm_fw_distributor);
    POINT("clear", dist.idq_ref.dat[1], 0.);
}

BENCH_CASE(lut_fw_distributor)
{
    BIND(lut_fw_distributor);
    DATA(ctl_lut_fw_distributor_t) dist = EMPTY;
    DATA(ctl_lut_fw_distributor_init_t) cfg = EMPTY;
    const DATA(ctl_lut1d_pair_t) map[] = {{0., .25}, {1., .5}};
    cfg.fs = 20000.;
    cfg.v_base = 400.;
    cfg.v_nom = 200.;
    cfg.v_fw_margin = .875;
    cfg.alpha_max_fw_pu = .125;
    cfg.lut_table = map;
    cfg.lut_size = 2;
    CALL(dist, init, ctl_init_lut_fw_distributor, &cfg);
    POINT("voltage limit", dist.vs_limit_pu, .4375);
    for (int direction = -1; direction <= 1; direction += 2)
    {
        CALL(dist, step, ctl_step_lut_fw_distributor, (Real)(direction * .5), 0., 0.);
        POINT("angle (turns)", dist.alpha_out_pu, direction < 0 ? .625 : .375);
        POINT("d component", dist.idq_ref.dat[0], -sqrt(.125));
        POINT("q component", dist.idq_ref.dat[1], direction * sqrt(.125));
    }
    dist.im_lut.table = NULL;
    CALL(dist, step, ctl_step_lut_fw_distributor, .5, 0., 0.);
    POINT("invalid table d", dist.idq_ref.dat[0], 0.);
    POINT("invalid table q", dist.idq_ref.dat[1], 0.);
}

BENCH_CASE(trapezoidal_traj)
{
    BIND(trapezoidal_traj);
    DATA(ctl_trap_planner_t) planner = EMPTY;
    DATA(rotation_ift) pos = EMPTY;
    DATA(ctl_divider_t) divider = EMPTY;
    pos.revolutions = 5;
    pos.position = .875;
    divider.target = 4;
    CALL(planner, attach, ctl_attach_trap_planner, &pos, &divider);
    CALL0(planner, sync, ctl_sync_trap_planner);
    POINT("sync revolutions", planner.planner_revs, 5);
    POINT("sync angle", planner.planner_angle, .875);
    POINT("at rest", planner.flag_target_reached, 1);
    CALL(planner, set_trap_target, ctl_set_trap_target, 6, .125);
    POINT("new target", planner.flag_target_reached, 0);
    POINT("cross turn",
        OP(ctl_calc_pure_pos_err)(planner.target_revs,
            planner.target_angle,
            planner.planner_revs,
            planner.planner_angle),
        .25);
    POINT("positive limit", OP(ctl_calc_pure_pos_err)(205, .5, 4, .25), 100.);
    POINT("negative limit", OP(ctl_calc_pure_pos_err)(-205, 0., 4, 0.), -100.);
}

BENCH_CASE(pmsm_rs_est_mras)
{
    BIND(pmsm_rs_est_mras);
    DATA(ctl_pmsm_rs_mras_t) est = EMPTY;
    CALL(est, init, ctl_init_pmsm_rs_mras, 1024., 4, .125, .25, .25, .5, .125);
    POINT("nominal", est.rs_est, .25);
    POINT("excitation threshold over four samples", est.min_id_exc_sum, .5);
    POINT("lower resistance", est.pi_rs.out_min, .125);
    POINT("upper resistance", est.pi_rs.out_max, .5);
    POINT("lower integral", est.pi_rs.integral_min, .125);
    POINT("upper integral", est.pi_rs.integral_max, .5);
    est.flag_enable_mras = 1;
    for (int k = 0; k < 4; ++k)
        POINT("hold Ki below threshold", CALL(est, step, ctl_step_pmsm_rs_mras, 1., .0625, 0., 0.), .125);
    POINT("track unexcited current", est.id_est, .0625);
    POINT("resistance unchanged", est.rs_est, .25);
    for (int k = 0; k < 4; ++k)
        CALL(est, step, ctl_step_pmsm_rs_mras, .515625, .5, 0., 0.);
    POINT("excited current prediction", est.id_est, .078125);
    POINT("resistance moves down", est.rs_est < .25 && est.rs_est >= .125, 1);
    CALL(est, step, ctl_step_pmsm_rs_mras, 1., .5, 0., 0.);
    CALL0(est, clear, ctl_clear_pmsm_rs_mras);
    POINT("clear partial sum", est.sum_id, 0.);
    POINT("clear prediction", est.id_est, 0.);
}

BENCH_CASE(pmsm_offline_id_sm)
{
    BIND(pmsm_offline_id_sm);
    DATA(ctl_pmsm_offline_id_t) ctx = EMPTY;
    POINT("none enabled", CALL(ctx, oid_get_next_state, ctl_oid_get_next_state, OP(PMSM_OFFLINE_ID_READY)), OP(PMSM_OFFLINE_ID_COMPLETE));
    ctx.cfg_basic.flag_enable_encoder_calibration = 1;
    ctx.cfg_basic.flag_enable_flux = 1;
    POINT("encoder before flux",
        CALL(ctx, oid_get_next_state, ctl_oid_get_next_state, OP(PMSM_OFFLINE_ID_READY)),
        OP(PMSM_OFFLINE_ID_ENCODER_CALIB));
    ctx.cfg_basic.is_sensorless = 1;
    POINT("sensorless bypasses encoder",
        CALL(ctx, oid_get_next_state, ctl_oid_get_next_state, OP(PMSM_OFFLINE_ID_READY)),
        OP(PMSM_OFFLINE_ID_FLUX));
    POINT("no inertia test", CALL(ctx, oid_get_next_state, ctl_oid_get_next_state, OP(PMSM_OFFLINE_ID_FLUX)), OP(PMSM_OFFLINE_ID_COMPLETE));
}

BENCH_CASE(acm_sensored_ctrl)
{
    BIND(acm_sensored_ctrl);
    DATA(acm_sensored_bare_controller_t) ctrl = EMPTY;
    CALL0(ctrl, enable_acm_sensored_ctrl, ctl_enable_acm_sensored_ctrl);
    CALL0(ctrl, acm_sensored_ctrl_voltage_mode, ctl_acm_sensored_ctrl_voltage_mode);
    CALL(ctrl, set_acm_sensored_ctrl_vdq_ff, ctl_set_acm_sensored_ctrl_vdq_ff, -.125, .25);
    POINT("enabled", ctrl.flag_enable_controller, 1);
    POINT("voltage mode", ctrl.flag_enable_current_ctrl, 0);
    POINT("q voltage", ctrl.vdq_ff.dat[1], .25);
    CALL0(ctrl, acm_sensored_ctrl_current_mode, ctl_acm_sensored_ctrl_current_mode);
    CALL(ctrl, set_acm_sensored_ctrl_idq_ff, ctl_set_acm_sensored_ctrl_idq_ff, .5, -.25);
    POINT("current mode", ctrl.flag_enable_current_ctrl, 1);
    POINT("d current", ctrl.idq_ff.dat[0], .5);
    CALL0(ctrl, disable_acm_sensored_ctrl_output, ctl_disable_acm_sensored_ctrl_output);
    POINT("output inhibited", ctrl.flag_enable_output, 0);
}

BENCH_CASE(pmsm_ctrl)
{
    BIND(pmsm_ctrl);
    DATA(pmsm_controller_t) ctrl = EMPTY;
    CALL0(ctrl, enable_pmsm_ctrl, ctl_enable_pmsm_ctrl);
    CALL0(ctrl, pmsm_ctrl_position_mode, ctl_pmsm_ctrl_position_mode);
    POINT("position mode", ctrl.flag_enable_position_ctrl, 1);
    POINT("nested velocity", ctrl.flag_enable_velocity_ctrl, 1);
    POINT("nested current", ctrl.flag_enable_current_ctrl, 1);
    CALL0(ctrl, pmsm_ctrl_current_mode, ctl_pmsm_ctrl_current_mode);
    CALL(ctrl, set_pmsm_ctrl_idq_ff, ctl_set_pmsm_ctrl_idq_ff, .125, -.75);
    POINT("position off", ctrl.flag_enable_position_ctrl, 0);
    POINT("velocity off", ctrl.flag_enable_velocity_ctrl, 0);
    POINT("q current", ctrl.idq_ff.dat[1], -.75);
    CALL0(ctrl, pmsm_ctrl_voltage_mode, ctl_pmsm_ctrl_voltage_mode);
    POINT("open current", ctrl.flag_enable_current_ctrl, 0);
    POINT("modulation still enabled", ctrl.flag_enable_modulation, 1);
}

BENCH_CASE(knob_pos_loop)
{
    BIND(knob_pos_loop);
    DATA(ctl_pmsm_knob_pos_loop) knob = EMPTY;
    CALL(knob, init_knob_pos_loop, ctl_init_knob_pos_loop, 2., .0625, 8, 2);
    CALL(knob, input_knob_pos, ctl_input_knob_pos, 9, .25);
    CALL0(knob, step_knob_pos_loop, ctl_step_knob_pos_loop);
    POINT("divider hold", knob.speed_ref, 0.);
    CALL0(knob, step_knob_pos_loop, ctl_step_knob_pos_loop);
    POINT("detent", knob.output_pos, 2);
    POINT("detent center", knob.target_ang, .3125);
    POINT("revolutions", knob.target_pos, 9);
    POINT("positive limit", knob.speed_ref, .0625);
    CALL(knob, input_knob_pos, ctl_input_knob_pos, 9, .328125);
    CALL0(knob, step_knob_pos_loop, ctl_step_knob_pos_loop);
    CALL0(knob, step_knob_pos_loop, ctl_step_knob_pos_loop);
    POINT("return to center", knob.speed_ref, -.03125);
    CALL(knob, init_knob_pos_loop, ctl_init_knob_pos_loop, 1., .125, 16, 3);
    POINT("clear speed", knob.speed_ref, 0.);
    POINT("clear detent", knob.output_pos, 0);
}

BENCH_CASE(ipm_fw_distributor)
{
    BIND(ipm_fw_distributor);
    DATA(ipm_fw_distributor_t) dist = EMPTY;
    DATA(ipm_fw_distributor_init_t) init = EMPTY;
    init.fs = 20000.;
    init.v_base = 400.;
    init.v_lim = 300.;
    init.alpha_lim_fw = 2.;
    init.alpha_const = (Real)(acos(-1.) / 2.);
    init.alpha_neg_torque = (Real)(acos(-1.) / 4.);
    CALL(dist, init_const_distributor, ctl_init_const_distributor, &init);
    POINT("voltage limit", dist.vs_limit, .75);
    POINT("weakening enabled", dist.flag_enable_fw, 1);
    CALL(dist, step_const_distributor, ctl_step_const_distributor, .5, 0., 0.);
    POINT("positive d", CALL0(dist, get_const_distributor_id_ref, ctl_get_const_distributor_id_ref), 0.);
    POINT("positive q", CALL0(dist, get_const_distributor_iq_ref, ctl_get_const_distributor_iq_ref), .5);
    CALL(dist, step_const_distributor, ctl_step_const_distributor, -.5, 0., 0.);
    POINT("negative d", CALL0(dist, get_const_distributor_id_ref, ctl_get_const_distributor_id_ref), -sqrt(.125));
    POINT("negative q", CALL0(dist, get_const_distributor_iq_ref, ctl_get_const_distributor_iq_ref), -sqrt(.125));
    CALL0(dist, clear_const_distributor, ctl_clear_const_distributor);
    POINT("clear", dist.alpha_out, 0.);
}
