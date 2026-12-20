/**
 * @file power.inc
 * @brief Numerical checks for converter references, impedance and power loops.
 */
/** @brief Check that each optional GFL path sets only its own enable flag. */
BENCH_CASE(gfl_core)
{
    BIND(gfl_core);
    DATA(gfl_inv_ctrl_t) inv = EMPTY;
    OP(ctl_set_gfl_inv_current_mode)(&inv);
    OP(ctl_enable_gfl_inv_decouple)(&inv);
    POINT("decoupling", inv.flag_enable_decouple, 1);
    POINT("damping untouched", inv.flag_enable_active_damping, 0);
    OP(ctl_enable_gfl_inv_active_damp)(&inv);
    POINT("damping", inv.flag_enable_active_damping, 1);
    POINT("lead untouched", inv.flag_enable_lead_compensator, 0);
    OP(ctl_enable_gfl_inv_lead_compensator)(&inv);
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
    OP(ctl_init_gfl_pq_droop)(&ctrl, &params);
    OP(ctl_attach_gfl_pq_droop)(&ctrl, &f, &v);
    OP(ctl_set_gfl_pq_droop_base)(&ctrl, .5, -.25);
    OP(ctl_clear_gfl_pq_droop)(&ctrl);
    POINT("reset P", ctrl.pq_ref.dat[0], .5);
    POINT("reset Q", ctrl.pq_ref.dat[1], -.25);
    OP(ctl_set_gfl_pq_droop_base)(&ctrl, .375, .125);
    OP(ctl_disable_gfl_pq_droop)(&ctrl);
    OP(ctl_step_gfl_pq_droop)(&ctrl);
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
    OP(ctl_attach_gfm_droop_with_gfl_core)(&gfm, &gfl);
    OP(ctl_step_gfm_droop)(&gfm);
    POINT("tracked PLL angle", gfm.theta_out, .875);
    gfm.flag_enable_system = 1;
    for (int k = 0; k < 9; ++k)
    {
        OP(ctl_step_gfm_droop)(&gfm);
        const double turn = (k % 8) / 8.;
        POINT("electrical turns", gfm.theta_out, turn);
        POINT("sine", gfm.phasor_out.dat[0], sin(2. * acos(-1.) * turn));
        POINT("cosine", gfm.phasor_out.dat[1], cos(2. * acos(-1.) * turn));
    }
    gfm.f_nom = -64.;
    OP(ctl_step_gfm_droop)(&gfm);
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
    OP(ctl_init_inv_gfm_virtual_impedance)(&z, &init);
    OP(ctl_attach_inv_gfm_virtual_impedance)(&z, &i);
    OP(ctl_set_inv_gfm_virtual_impedance_base)(&z, .75, .125);
    OP(ctl_clear_inv_gfm_virtual_impedance)(&z);
    POINT("reset", z.vdq_ref.dat[0], .75);
    OP(ctl_enable_inv_gfm_virtual_impedance)(&z);
    OP(ctl_step_inv_gfm_virtual_impedance)(&z);
    POINT("d drop", z.vdq_ref.dat[0], .5);
    POINT("q drop", z.vdq_ref.dat[1], -.0625);
    OP(ctl_disable_inv_gfm_virtual_impedance)(&z);
    OP(ctl_step_inv_gfm_virtual_impedance)(&z);
    POINT("restore d", z.vdq_ref.dat[0], .75);
    POINT("restore q", z.vdq_ref.dat[1], .125);
    POINT("preserve base d", z.vdq_base.dat[0], .75);
    z.voltage_limit = .5;
    OP(ctl_set_inv_gfm_virtual_impedance_base)(&z, .75, 1.);
    OP(ctl_step_inv_gfm_virtual_impedance)(&z);
    POINT("limited d", z.vdq_ref.dat[0], .3);
    POINT("limited q", z.vdq_ref.dat[1], .4);
}

BENCH_CASE(inv_gfm_handover)
{
    BIND(inv_gfm_handover);
    DATA(inv_gfm_handover_t) state = EMPTY;
    DATA(ctl_vector2_t) running = {{.625, -.5}}, standby = {{.125, .25}}, ref = EMPTY;
    OP(ctl_reset_inv_gfm_handover)(&state, &running);
    for (int k = 1; k <= 8; ++k)
    {
        OP(ctl_track_inv_gfm_reference)(&state, &running, &standby, .5);
        POINT("standby d", state.track.dat[0], .5 * (1. - 1. / (1 << k)));
        POINT("standby q", state.track.dat[1], -.75 * (1. - 1. / (1 << k)));
    }
    for (int k = 0; k <= 8; ++k)
    {
        double a = k / 8.;
        OP(ctl_release_inv_gfm_reference)(&state, &standby, (Real)a, 1, &ref);
        POINT("latched d", ref.dat[0], .625 - .5 * a);
        POINT("latched q", ref.dat[1], -.5 + .75 * a);
    }
    OP(ctl_reset_inv_gfm_handover)(&state, &running);
    OP(ctl_match_inv_gfm_reference)(&state, &running, &standby, 0, &ref);
    running.dat[0] = 0.;
    OP(ctl_match_inv_gfm_reference)(&state, &running, &standby, .25, &ref);
    POINT("capture once", ref.dat[0], .5);
    OP(ctl_reset_inv_gfm_handover)(&state, &running);
    POINT("reset latch", state.captured, 0);
    POINT("reset tracking", state.track.dat[1], 0);
}

BENCH_CASE(virtual_imp)
{
    BIND(virtual_imp);
    DATA(vir_imp_t) z = EMPTY;
    const double r = .125, l = 1. / 8192., fs = 20000.;
    OP(ctl_init_vir_imp)(&z, (Real)r, 0, (Real)fs);
    POINT("R only", OP(ctl_step_vir_imp)(&z, -.5), -.0625);
    OP(ctl_init_vir_imp)(&z, (Real)r, (Real)l, (Real)fs);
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
        POINT("R and L", OP(ctl_step_vir_imp)(&z, (Real)i), i * r + v);
    }
    OP(ctl_clear_vir_imp)(&z);
    POINT("clear differentiator", OP(ctl_step_vir_imp)(&z, 0.), 0.);
}

BENCH_CASE(PnO_algorithm)
{
    BIND(PnO_algorithm);
    DATA(mppt_PnO_algo_t) tracker = EMPTY;
    OP(ctl_init_mppt_PnO_algo)(&tracker, .5, .625, .375, .0625, .03125, 1., 256., 1024.);
    POINT("disabled", OP(ctl_step_mppt_PnO_algo)(&tracker, .5, .5), .5);
    OP(ctl_disable_adaptive_step_size)(&tracker);
    OP(ctl_enable_mppt_PnO_algo)(&tracker);
    // One decision every four ticks. First three perturbations increase
    // voltage and power, then power falls as voltage keeps increasing.
    const Real u[] = {.25, .375, .5, .625, .75};
    const Real i[] = {1., 1., 1., .5, .125};
    const Real ref[] = {.5, .5625, .625, .625, .5625, .5};
    for (int k = 0; k < 20; ++k)
    {
        POINT("P&O", OP(ctl_step_mppt_PnO_algo)(&tracker, u[k / 4], i[k / 4]), ref[(k + 1) / 4]);
        POINT("divider", tracker.divider.counter, (k + 1) % 4);
    }
    OP(ctl_clear_mppt_PnO_algo)(&tracker);
    POINT("history", tracker.mppt_record, 0);
    POINT("clear power", tracker.current_power, 0.);
}

BENCH_CASE(boost)
{
    BIND(boost);
    DATA(boost_modulator_t) converter = EMPTY;
    OP(ctl_init_boost_modulator)(&converter, 2048, .875, .125);
    POINT("upper duty", OP(ctl_step_boost_modulator)(&converter, 0., 1.), 1792.);
    POINT("interior duty", OP(ctl_step_boost_modulator)(&converter, .375, 1.), 1280.);
    POINT("lower duty", OP(ctl_step_boost_modulator)(&converter, 2., 1.), 256.);
    POINT("vout floor", OP(ctl_step_boost_modulator)(&converter, .5, 0.), 256.);
}

BENCH_CASE(sinv_ref_gen)
{
    BIND(sinv_ref_gen);
    DATA(ctl_sinv_ref_gen_t) gen = EMPTY;
    DATA(ctl_vector2_t) angle = {{1., 0.}};
    OP(ctl_init_sinv_ref_gen)(&gen, 1., .25, 128., 128., 1024.);
    for (int k = 1; k <= 10; ++k)
    {
        double y = .25 * k;
        POINT("ramp and clamp", OP(ctl_step_sinv_ref_gen_pq)(&gen, 1., 0., 1., &angle), y > 1. ? 1. : y);
        POINT("overcurrent", gen.flag_over_current, k > 4);
    }
    OP(ctl_clear_sinv_ref_gen)(&gen);
    angle.dat[0] = 0.;
    angle.dat[1] = 1.;
    POINT("zero voltage", OP(ctl_step_sinv_ref_gen_pq)(&gen, 0., -.0625, 0., &angle), -.5);
}

BENCH_CASE(spfc)
{
    BIND(spfc);
    DATA(spfc_t) pfc = EMPTY;
    DATA(adc_ift) u = EMPTY, i = EMPTY, dc = EMPTY;
    OP(ctl_init_spfc_ctrl)(&pfc, .5, 0., 0., .5, 0., 0., 20000.);
    OP(ctl_attach_spfc_input)(&pfc, &u, &i, &dc);
    OP(ctl_set_spfc_voltage)(&pfc, .75);
    u.value = .5;
    i.value = .0625;
    dc.value = .25;
    POINT("disabled PFC", OP(ctl_step_spfc_ctrl)(&pfc), 0.);
    OP(ctl_enable_spfc_ctrl)(&pfc);
    POINT("nested control", OP(ctl_step_spfc_ctrl)(&pfc), .03125);
    POINT("outer loop", pfc.current_set, .25);
    POINT("rectified reference", pfc.current_ref, .125);
    // The controller must track live inputs, including updates after attachment.
    i.value = .125;
    POINT("changed feedback", OP(ctl_step_spfc_ctrl)(&pfc), 0.);
}
