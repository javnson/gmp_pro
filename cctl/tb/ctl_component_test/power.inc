/**
 * @file power.inc
 * @brief Numerical checks for converter references, impedance and power loops.
 */
/** @brief Check that each optional GFL path sets only its own enable flag. */
BENCH_CASE(gfl_core)
{
    BIND(gfl_core);
    DATA(gfl_inv_ctrl_t) inv = EMPTY;
    CALL0(inv, set_current_mode, ctl_set_gfl_inv_current_mode);
    CALL0(inv, enable_decouple, ctl_enable_gfl_inv_decouple);
    POINT("decoupling", inv.flag_enable_decouple, 1);
    POINT("damping untouched", inv.flag_enable_active_damping, 0);
    CALL0(inv, enable_active_damp, ctl_enable_gfl_inv_active_damp);
    POINT("damping", inv.flag_enable_active_damping, 1);
    POINT("lead untouched", inv.flag_enable_lead_compensator, 0);
    CALL0(inv, enable_lead_compensator, ctl_enable_gfl_inv_lead_compensator);
    POINT("lead", inv.flag_enable_lead_compensator, 1);
    POINT("damping retained", inv.flag_enable_active_damping, 1);
    POINT("output still off", inv.flag_enable_system, 0);
}

/** @brief Exercise droop bypass and reset with nonzero P/Q base values. */
BENCH_CASE(gfl_pq_droop_ctrl)
{
    BIND(gfl_pq_droop_ctrl);
    DATA(gfl_pq_droop_ctrl_t) ctrl = EMPTY;
    DATA(gfl_pq_droop_init_t) params = EMPTY;
    DATA(ctl_vector2_t) v = {{1., 0.}};
    Real f = 50.;
    params.fs = 20000.;
    params.lpf_hz = 64.;
    params.frequency_nominal_hz = f;
    params.voltage_nominal = 1.;
    CALL(ctrl, init, ctl_init_gfl_pq_droop, &params);
    CALL(ctrl, attach, ctl_attach_gfl_pq_droop, &f, &v);
    CALL(ctrl, set_base, ctl_set_gfl_pq_droop_base, .5, -.25);
    CALL0(ctrl, clear, ctl_clear_gfl_pq_droop);
    POINT("reset P", ctrl.pq_ref.dat[0], .5);
    POINT("reset Q", ctrl.pq_ref.dat[1], -.25);
    CALL(ctrl, set_base, ctl_set_gfl_pq_droop_base, .375, .125);
    CALL0(ctrl, disable, ctl_disable_gfl_pq_droop);
    CALL0(ctrl, step, ctl_step_gfl_pq_droop);
    POINT("bypass P", ctrl.pq_ref.dat[0], .375);
    POINT("bypass Q", ctrl.pq_ref.dat[1], .125);
    POINT("retained P", ctrl.pq_base.dat[0], .375);
}

/** @brief Follow a PLL and advance by one eighth of an electrical turn per tick. */
BENCH_CASE(gfm_droop)
{
    BIND(gfm_droop);
    DATA(gfm_droop_ctrl_t) gfm = EMPTY;
    DATA(gfl_inv_ctrl_t) gfl = EMPTY;
    gfl.pll.theta = .875;
    gfm.Ts = 1. / 512.;
    gfm.f_nom = 64.;
    gfm.v_nom = 1.;
    CALL(gfm, attach_with_gfl_core, ctl_attach_gfm_droop_with_gfl_core, &gfl);
    CALL0(gfm, step, ctl_step_gfm_droop);
    POINT("tracked PLL angle", gfm.theta_out, .875);
    gfm.flag_enable_system = 1;
    for (int k = 0; k < 9; ++k)
    {
        CALL0(gfm, step, ctl_step_gfm_droop);
        const double turn = (k % 8) / 8.;
        POINT("electrical turns", gfm.theta_out, turn);
        POINT("sine", gfm.phasor_out.dat[0], sin(2. * acos(-1.) * turn));
        POINT("cosine", gfm.phasor_out.dat[1], cos(2. * acos(-1.) * turn));
    }
    gfm.f_nom = -64.;
    CALL0(gfm, step, ctl_step_gfm_droop);
    POINT("negative wrap", gfm.theta_out, .875);
}

/** @brief Check the complex voltage drop and preserve the base during bypass. */
BENCH_CASE(inv_gfm_virtual_impedance)
{
    BIND(inv_gfm_virtual_impedance);
    DATA(inv_gfm_virtual_impedance_t) z = EMPTY;
    DATA(inv_gfm_virtual_impedance_init_t) init = EMPTY;
    DATA(ctl_vector2_t) i = {{.5, -.25}};
    init.resistance_pu = .25;
    init.reactance_pu = .5;
    CALL(z, init, ctl_init_inv_gfm_virtual_impedance, &init);
    CALL(z, attach, ctl_attach_inv_gfm_virtual_impedance, &i);
    CALL(z, set_base, ctl_set_inv_gfm_virtual_impedance_base, .75, .125);
    CALL0(z, clear, ctl_clear_inv_gfm_virtual_impedance);
    POINT("reset", z.vdq_ref.dat[0], .75);
    CALL0(z, enable, ctl_enable_inv_gfm_virtual_impedance);
    CALL0(z, step, ctl_step_inv_gfm_virtual_impedance);
    POINT("d drop", z.vdq_ref.dat[0], .5);
    POINT("q drop", z.vdq_ref.dat[1], -.0625);
    CALL0(z, disable, ctl_disable_inv_gfm_virtual_impedance);
    CALL0(z, step, ctl_step_inv_gfm_virtual_impedance);
    POINT("restore d", z.vdq_ref.dat[0], .75);
    POINT("restore q", z.vdq_ref.dat[1], .125);
    POINT("preserve base d", z.vdq_base.dat[0], .75);
    z.voltage_limit = .5;
    CALL(z, set_base, ctl_set_inv_gfm_virtual_impedance_base, .75, 1.);
    CALL0(z, step, ctl_step_inv_gfm_virtual_impedance);
    POINT("limited d", z.vdq_ref.dat[0], .3);
    POINT("limited q", z.vdq_ref.dat[1], .4);
}

BENCH_CASE(inv_gfm_handover)
{
    BIND(inv_gfm_handover);
    DATA(inv_gfm_handover_t) state = EMPTY;
    DATA(ctl_vector2_t) running = {{.625, -.5}}, standby = {{.125, .25}}, ref = EMPTY;
    CALL(state, reset, ctl_reset_inv_gfm_handover, &running);
    for (int k = 1; k <= 8; ++k)
    {
        CALL(state, track_inv_gfm_reference, ctl_track_inv_gfm_reference, &running, &standby, .5);
        POINT("standby d", state.track.dat[0], .5 * (1. - 1. / (1 << k)));
        POINT("standby q", state.track.dat[1], -.75 * (1. - 1. / (1 << k)));
    }
    for (int k = 0; k <= 8; ++k)
    {
        double a = k / 8.;
        CALL(state, release_inv_gfm_reference, ctl_release_inv_gfm_reference, &standby, (Real)a, 1, &ref);
        POINT("latched d", ref.dat[0], .625 - .5 * a);
        POINT("latched q", ref.dat[1], -.5 + .75 * a);
    }
    CALL(state, reset, ctl_reset_inv_gfm_handover, &running);
    CALL(state, match_inv_gfm_reference, ctl_match_inv_gfm_reference, &running, &standby, 0, &ref);
    running.dat[0] = 0.;
    CALL(state, match_inv_gfm_reference, ctl_match_inv_gfm_reference, &running, &standby, .25, &ref);
    POINT("capture once", ref.dat[0], .5);
    CALL(state, reset, ctl_reset_inv_gfm_handover, &running);
    POINT("reset latch", state.captured, 0);
    POINT("reset tracking", state.track.dat[1], 0);
}

BENCH_CASE(virtual_imp)
{
    BIND(virtual_imp);
    DATA(vir_imp_t) z = EMPTY;
    const double r = .125, l = 1. / 8192., fs = 20000.;
    CALL(z, init, ctl_init_vir_imp, (Real)r, 0, (Real)fs);
    POINT("R only", CALL(z, step, ctl_step_vir_imp, -.5), -.0625);
    CALL(z, init, ctl_init_vir_imp, (Real)r, (Real)l, (Real)fs);
    // Tustin approximation of L*w_c*s/(s+w_c) with a corner at fs/10.
    const double wc = 6.28318530717958647693 * fs / 10.;
    const double a = (2. * fs - wc) / (2. * fs + wc);
    const double b = l * wc * (2. * fs) / (2. * fs + wc);
    double v = 0., prev = 0.;
    for (int k = 0; k < 48; ++k)
    {
        const double i = k < 20 ? .5 : -.25;
        v = a * v + b * (i - prev);
        prev = i;
        POINT("R and L", CALL(z, step, ctl_step_vir_imp, (Real)i), i * r + v);
    }
    CALL0(z, clear, ctl_clear_vir_imp);
    POINT("clear differentiator", CALL(z, step, ctl_step_vir_imp, 0.), 0.);
}

BENCH_CASE(PnO_algorithm)
{
    BIND(PnO_algorithm);
    DATA(mppt_PnO_algo_t) tracker = EMPTY;
    CALL(tracker, init, ctl_init_mppt_PnO_algo, .5, .625, .375, .0625, .03125, 1., 256., 1024.);
    POINT("disabled", CALL(tracker, step, ctl_step_mppt_PnO_algo, .5, .5), .5);
    CALL0(tracker, disable_adaptive_step_size, ctl_disable_adaptive_step_size);
    CALL0(tracker, enable, ctl_enable_mppt_PnO_algo);
    // One decision every four ticks. First three perturbations increase
    // voltage and power, then power falls as voltage keeps increasing.
    const Real u[] = {.25, .375, .5, .625, .75};
    const Real i[] = {1., 1., 1., .5, .125};
    const Real ref[] = {.5, .5625, .625, .625, .5625, .5};
    for (int k = 0; k < 20; ++k)
    {
        POINT("P&O", CALL(tracker, step, ctl_step_mppt_PnO_algo, u[k / 4], i[k / 4]), ref[(k + 1) / 4]);
        POINT("divider", tracker.divider.counter, (k + 1) % 4);
    }
    CALL0(tracker, clear, ctl_clear_mppt_PnO_algo);
    POINT("history", tracker.mppt_record, 0);
    POINT("clear power", tracker.current_power, 0.);
}

BENCH_CASE(boost)
{
    BIND(boost);
    DATA(boost_modulator_t) converter = EMPTY;
    CALL(converter, init, ctl_init_boost_modulator, 2048, .875, .125);
    POINT("upper duty", CALL(converter, step, ctl_step_boost_modulator, 0., 1.), 1792.);
    POINT("interior duty", CALL(converter, step, ctl_step_boost_modulator, .375, 1.), 1280.);
    POINT("lower duty", CALL(converter, step, ctl_step_boost_modulator, 2., 1.), 256.);
    POINT("vout floor", CALL(converter, step, ctl_step_boost_modulator, .5, 0.), 256.);
}

BENCH_CASE(sinv_ref_gen)
{
    BIND(sinv_ref_gen);
    DATA(ctl_sinv_ref_gen_t) gen = EMPTY;
    DATA(ctl_vector2_t) angle = {{1., 0.}};
    CALL(gen, init, ctl_init_sinv_ref_gen, 1., .25, 128., 128., 1024.);
    for (int k = 1; k <= 10; ++k)
    {
        double y = .25 * k;
        POINT("ramp and clamp", CALL(gen, step_pq, ctl_step_sinv_ref_gen_pq, 1., 0., 1., &angle), y > 1. ? 1. : y);
        POINT("overcurrent", gen.flag_over_current, k > 4);
    }
    CALL0(gen, clear, ctl_clear_sinv_ref_gen);
    angle.dat[0] = 0.;
    angle.dat[1] = 1.;
    POINT("zero voltage", CALL(gen, step_pq, ctl_step_sinv_ref_gen_pq, 0., -.0625, 0., &angle), -.5);
}

BENCH_CASE(spfc)
{
    BIND(spfc);
    DATA(spfc_t) pfc = EMPTY;
    DATA(adc_ift) u = EMPTY, i = EMPTY, dc = EMPTY;
    CALL(pfc, init_ctrl, ctl_init_spfc_ctrl, .5, 0., 0., .5, 0., 0., 20000.);
    CALL(pfc, attach_input, ctl_attach_spfc_input, &u, &i, &dc);
    CALL(pfc, set_voltage, ctl_set_spfc_voltage, .75);
    u.value = .5;
    i.value = .0625;
    dc.value = .25;
    POINT("disabled PFC", CALL0(pfc, step_ctrl, ctl_step_spfc_ctrl), 0.);
    CALL0(pfc, enable_ctrl, ctl_enable_spfc_ctrl);
    POINT("nested control", CALL0(pfc, step_ctrl, ctl_step_spfc_ctrl), .03125);
    POINT("outer loop", pfc.current_set, .25);
    POINT("rectified reference", pfc.current_ref, .125);
    // The controller must track live inputs, including updates after attachment.
    i.value = .125;
    POINT("changed feedback", CALL0(pfc, step_ctrl, ctl_step_spfc_ctrl), 0.);
}
