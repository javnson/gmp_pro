/**
 * @file signals.inc
 * @brief Signal, feedback, machine and hardware-preset checks.
 */
BENCH_CASE(dsa_trigger)
{
    BIND(dsa_trigger);
    DATA(ctl_dsa_trigger_t) trigger = EMPTY;
    trigger.flag_is_force_trigger = 1; // init must discard a request from the previous capture.
    CALL(trigger, init, ctl_init_dsa_trigger, OP(DSA_TRIGGER_OPTION_RISING_EDGE_AUTO), .25, 1. / 256., 1024.);
    const Real x[] = {0., .125, .25, .375, .375, .375, .375, 0., .375};
    for (int k = 0; k < 9; ++k)
        POINT("rising or timeout", CALL(trigger, step, ctl_step_dsa_trigger, x[k]), k == 2 || k == 6 || k == 8);
    trigger.flag_is_force_trigger = 1;
    CALL0(trigger, clear, ctl_clear_dsa_trigger);
    POINT("reset cancels request", CALL(trigger, step, ctl_step_dsa_trigger, 0.), 0);
    trigger.flag_is_force_trigger = 1;
    POINT("forced", CALL(trigger, step, ctl_step_dsa_trigger, 0.), 1);
    POINT("one shot", CALL(trigger, step, ctl_step_dsa_trigger, 0.), 0);
}

BENCH_CASE(dsa_scope)
{
    BIND(dsa_scope);
    DATA(ctl_dsa_scope_t) scope = EMPTY;
    Real storage[8] = EMPTY;
    CALL(scope, init, ctl_init_dsa_scope, storage, 8, 20000.);
    CALL(scope, config, ctl_config_dsa_scope, 2, 1);
    for (int k = 0; k < 4; ++k)
    {
        const Real a = (Real)(k * .125 - .5);
        const Real b = (Real)(k + .25);
        POINT("variadic write", OP(ctl_step_dsa_scope_varargs)(&scope, 2U, a, b), 1);
        POINT("first channel", storage[k], a);
        POINT("second channel", storage[k + 4], b);
    }
    POINT("full", OP(ctl_step_dsa_scope_varargs)(&scope, 2U, (Real)2., (Real)3.), 0);
    POINT("depth", scope.current_idx, 4);
    CALL0(scope, reset_tracker, ctl_reset_dsa_scope_tracker);
    POINT("rewind", scope.current_idx, 0);
}

BENCH_CASE(gain_model)
{
    BIND(gain_model);
    POINT("voltage divider", OP(ctl_gain_calc_volt_divider)(3., 24., 7000., 1000.), 1.);
    POINT("shunt", OP(ctl_gain_calc_shunt_amp)(3., 8., 1. / 128., 32.), 1.5);
    POINT("hall", OP(ctl_gain_calc_hall_sensor)(3., 16., .125), 1.5);
}

BENCH_CASE(adc_channel)
{
    BIND(adc_channel);
    DATA(adc_channel_t) adc = EMPTY;
    CALL(adc, init, ctl_init_adc_channel, 2., .5, 12, 24);
    const unsigned codes[] = {0, 1, 1024, 2048, 3072, 4095};
    for (int k = 0; k < 6; ++k)
    {
        const double converted = codes[k] / 2048. - 1.;
        POINT("adc", CALL(adc, step, ctl_step_adc_channel, codes[k]), converted);
        POINT("port", CALL0(adc, get_ctrl_port, ctl_get_adc_channel_ctrl_port)->value, converted);
    }
    CALL(adc, set_bias, ctl_set_adc_channel_bias, .25);
    POINT("rebias", CALL(adc, step, ctl_step_adc_channel, 1024), 0.);
    DATA(dual_adc_channel_t) pair = EMPTY;
    OP(ctl_init_dual_adc_channel)(&pair, 2., .5, 12, 24);
    OP(ctl_step_dual_adc_channel)(&pair, 1024, 3584);
    POINT("negative channel", OP(ctl_get_dual_adc_channel1)(&pair), -.5);
    POINT("positive channel", OP(ctl_get_dual_adc_channel2)(&pair), .75);
    POINT("differential", OP(ctl_get_dual_adc_channel_diff)(&pair), -1.25);
    POINT("common", OP(ctl_get_dual_adc_channel_comm)(&pair), .125);
}

BENCH_CASE(decouple)
{
    BIND(decouple);
    DATA(ctl_vector2_t) i = {{.5, -.25}}, voltage = EMPTY;
    for (int k = -8; k <= 8; ++k)
    {
        const double w = k / 8.;
        OP(ctl_mtr_pmsm_decouple)(&voltage, &i, .125, .25, (Real)w, .375);
        POINT("PMSM d", voltage.dat[0], .0625 * w);
        POINT("PMSM q", voltage.dat[1], .4375 * w);
        OP(ctl_mtr_acm_decouple)(&voltage, &i, .125, (Real)w);
        POINT("ACM d", voltage.dat[0], .03125 * w);
        POINT("ACM q", voltage.dat[1], .0625 * w);
    }
}

BENCH_CASE(encoder_switcher)
{
    BIND(encoder_switcher);
    POINT("forward through zero", OP(ctl_helper_diff_angle_pu)(.0625, .9375), .125);
    POINT("reverse through zero", OP(ctl_helper_diff_angle_pu)(.9375, .0625), -.125);
    POINT("half-turn convention", OP(ctl_helper_diff_angle_pu)(.75, .25), -.5);
    POINT("negative input", OP(ctl_helper_wrap_angle_pu)(-2.25), .75);
    POINT("positive input", OP(ctl_helper_wrap_angle_pu)(2.125), .125);
}

BENCH_CASE(pmsm_consultant)
{
    BIND(pmsm_consultant);
    DATA(ctl_consultant_pmsm_t) machine = EMPTY;
    CALL(machine, init, ctl_consultant_pmsm_init, 4, .25, 1. / 1024., 1. / 512., .125);
    POINT("torque", CALL(machine, calc_torque, ctl_consultant_pmsm_calc_torque, -4., 8.), 6.1875);
    POINT("tau d", CALL0(machine, tau_d, ctl_consultant_pmsm_tau_d), 1. / 256.);
    POINT("tau q", CALL0(machine, tau_q, ctl_consultant_pmsm_tau_q), 1. / 128.);
    POINT("Kt", CALL0(machine, calc_Kt_SI, ctl_consultant_pmsm_calc_Kt_SI), .75);
}

BENCH_CASE(mit_mech_ctrl)
{
    BIND(mit_mech_ctrl);
    DATA(ctl_mit_pos_ctrl_t) ctrl = EMPTY;
    DATA(ctl_mit_pos_init_t) config = EMPTY;
    DATA(rotation_ift) pos = EMPTY;
    DATA(velocity_ift) vel = EMPTY;
    config.k_pp = 2.;
    config.k_vp = .5;
    config.k_ff = .25;
    config.cur_limit = .75;
    config.mech_division = 2;
    CALL(ctrl, init, ctl_init_mit_pos_ctrl, &config);
    CALL(ctrl, attach, ctl_attach_mit_pos_ctrl, &pos, &vel);
    CALL0(ctrl, enable, ctl_enable_mit_pos_ctrl);
    const Real values[] = {0., .4375, .4375, .75};
    for (int k = 0; k < 4; ++k)
    {
        CALL(ctrl, step, ctl_step_mit_pos_ctrl, k < 2 ? 0 : 2, .125, .25, .25);
        POINT("divided mechanical loop", CALL0(ctrl, get_cmd, ctl_get_mit_pos_cmd), values[k]);
    }
    CALL0(ctrl, disable, ctl_disable_mit_pos_ctrl);
    CALL(ctrl, step, ctl_step_mit_pos_ctrl, 1, 0., 0., 0.);
    POINT("disable", ctrl.cur_output, 0.);
}

BENCH_CASE(acim_pos_calc)
{
    BIND(acim_pos_calc);
    DATA(ctl_im_pos_calc_t) observer = EMPTY;
    DATA(ctl_im_pos_calc_init_t) config = EMPTY;
    config.sf_lpf_kr = .5;
    config.sf_slip_const = .125;
    config.sf_mech_to_elec = 2.;
    config.sf_w_to_angle = .125;
    config.i_md_min_limit_pu = .125;
    CALL(observer, init, ctl_init_im_pos_calc, &config);
    POINT("disabled", CALL(observer, step, ctl_step_im_pos_calc, 1., .5, .25), 0.);
    CALL0(observer, enable, ctl_enable_im_pos_calc);
    POINT("zero flux", CALL(observer, step, ctl_step_im_pos_calc, 0., .5, .25), .0625);
    POINT("slip guard", observer.w_slip_pu, 0.);
    POINT("integrate", CALL(observer, step, ctl_step_im_pos_calc, 1., .5, .25), .140625);
    POINT("slip", observer.w_slip_pu, .125);
    POINT("speed", observer.sync_spd_out.speed, .625);
    CALL0(observer, clear, ctl_clear_im_pos_calc);
    POINT("clear", observer.enc_out.elec_position, 0.);
}

BENCH_CASE(dac_channel)
{
    BIND(dac_channel);
    DATA(dac_channel_t) dac = EMPTY;
    CALL(dac, init, ctl_init_dac_channel, .5, .5, 12, 24);
    for (int k = 0; k <= 8; ++k)
    {
        CALL(dac, set_input, ctl_set_dac_channel_input, (Real)(k / 4. - 1.));
        POINT("12-bit output", CALL0(dac, step, ctl_step_dac_channel), 4095 * k / 8);
        POINT("latched", CALL0(dac, get_value, ctl_get_dac_channel_value), 4095 * k / 8);
    }
}

BENCH_CASE(dlog_4ch_f)
{
    BIND(dlog_4ch_f);
#ifdef __cplusplus
    typedef Real Sample;
#else
    typedef float32_t Sample;
#endif
    DATA(DLOG_4CH_F) log = EMPTY;
    Sample input[4] = EMPTY, samples[4][2] = EMPTY;
    CALL0(log, init, DLOG_4CH_F_init);
    log.input_ptr1 = input;
    log.input_ptr2 = input + 1;
    log.input_ptr3 = input + 2;
    log.input_ptr4 = input + 3;
    log.output_ptr1 = samples[0];
    log.output_ptr2 = samples[1];
    log.output_ptr3 = samples[2];
    log.output_ptr4 = samples[3];
    log.pre_scalar = 2;
    log.size = 2;
    log.status = 1;
    log.trig_value = .5;
    for (int tick = 0; tick <= 5; ++tick)
    {
        for (int channel = 0; channel < 4; ++channel)
            input[channel] = (Sample)(8 * channel + tick);
        CALL0(log, FUNC, DLOG_4CH_F_FUNC);
        POINT("acquiring", log.status, tick > 0 && tick < 5 ? 2 : 1);
    }
    for (int channel = 0; channel < 4; ++channel)
    {
        POINT("first sample", samples[channel][0], 8 * channel + 3);
        POINT("second sample", samples[channel][1], 8 * channel + 5);
    }
}

BENCH_CASE(harmonia_lc)
{
#ifdef __cplusplus
    BIND(GMP_Harmonia_3ph_LC_filter);
    const double l = OP(harmonia_3ph_lc_filter_inductance_h);
    const double c = OP(harmonia_3ph_lc_filter_capacitance_f);
#else
    const double l = HARMONIA_3PH_LC_FILTER_INDUCTANCE_H;
    const double c = HARMONIA_3PH_LC_FILTER_CAPACITANCE_F;
#endif
    // The board macros are float literals even when the controller is double.
    POINT("inductance (mH)", l * 1000., 1000. * 0.0015f);
    POINT("capacitance (uF)", c * 1000000., 1000000. * 0.000005f);
}

BENCH_CASE(quad_sensor)
{
#ifdef __cplusplus
    BIND(GMP_Quad_Sensor_Docker);
    const double gain = OP(quad_sensor_v_sensitive);
    const double volts = OP(quad_sensor_v_max);
    const double amps = OP(quad_sensor_i_max_a);
#else
    const double gain = QUAD_SENSOR_V_SENSITIVE;
    const double volts = QUAD_SENSOR_V_MAX;
    const double amps = QUAD_SENSOR_I_MAX_A;
#endif
    POINT("voltage gain", gain, .4 / (1. + 6. * 71.6 / 15.));
    POINT("full-scale voltage at ADC", volts * gain, 1.65f);
    POINT("full-scale current", amps, 1.65f / .15f);
}

BENCH_CASE(lvfb)
{
#ifdef __cplusplus
    BIND(GMP_LVFB_150_2ph_v2);
    const double gain = OP(gmp_lvfb_sensor_v_sensitive);
    const double volts = OP(gmp_lvfb_sensor_v_max);
    const double amps = OP(gmp_lvfb_sensor_i_max_a);
#else
    const double gain = GMP_LVFB_SENSOR_V_SENSITIVE;
    const double volts = GMP_LVFB_SENSOR_V_MAX;
    const double amps = GMP_LVFB_SENSOR_I_MAX_A;
#endif
    POINT("voltage gain", gain, 1.65f / 61.);
    POINT("full-scale bus", volts, 122.);
    POINT("full-scale voltage at ADC", volts * gain, 3.3f);
    POINT("full-scale current", amps, 1.65f / .15f);
}

BENCH_CASE(acm_preset)
{
#ifdef __cplusplus
    BIND(ACM_4P24V);
    const double frequency = OP(motor_param_rated_frequency);
    const double poles = OP(motor_param_pole_pairs);
    const double rpm = OP(motor_param_max_speed);
#else
    const double frequency = MOTOR_PARAM_RATED_FREQUENCY;
    const double poles = MOTOR_PARAM_POLE_PAIRS;
    const double rpm = MOTOR_PARAM_MAX_SPEED;
#endif
    POINT("slip at rated speed", 1. - rpm * poles / (60. * frequency), 1. / 30.);
}

BENCH_CASE(pmsm_preset)
{
#ifdef __cplusplus
    BIND(GBM2804H_100T);
    const double flux = OP(motor_param_flux);
#else
    const double flux = bench_pmsm_flux();
#endif
    POINT("flux from Kv (mWb)", flux * 1000., 60000. / (2. * sqrt(3.) * acos(-1.) * 206.2f * 7.));
}

BENCH_CASE(pmasrm_lut)
{
#ifdef __cplusplus
    BIND(PMASRM15KW_CURRENT_DISTRIBUTOR_LUT);
    const DATA(current_lookup_table_t)* table = OP(CURRENT_DISTRIBUTION_LUT);
    const int count = (int)OP(current_distribution_lut_size);
#else
    const current_lookup_table_t* table = CURRENT_DISTRIBUTION_LUT;
    const int count = (int)CURRENT_DISTRIBUTION_LUT_SIZE;
#endif
    POINT("table size", count, 26);
    POINT("zero-current angle", table[0].alpha, 0.3056f);
    for (int k = 1; k < count; ++k)
    {
        POINT("increasing current", table[k].im > table[k - 1].im, 1);
        POINT("increasing angle", table[k].alpha > table[k - 1].alpha, 1);
    }
    POINT("full-current angle", table[count - 1].alpha, .4211f);
}

BENCH_CASE(helios)
{
#ifdef __cplusplus
    BIND(GMP_Helios_3PhGaNInv_LV);
    const double r = OP(gmp_inn_lv3phgan_dcbus_shunt_resistance_ohm);
    const double gain = OP(gmp_inn_lv3phgan_dcbus_csa_gain_v_v);
    const double divider = OP(gmp_inn_lv3phgan_dcbus_voltage_sense_gain);
#else
    const double r = GMP_INN_LV3PHGAN_DCBUS_SHUNT_RESISTANCE_OHM;
    const double gain = GMP_INN_LV3PHGAN_DCBUS_CSA_GAIN_V_V;
    const double divider = GMP_INN_LV3PHGAN_DCBUS_VOLTAGE_SENSE_GAIN;
#endif
    POINT("shunt path (mV/A)", 1000. * gain * r, 1000. * 8.2f * .0003f);
    POINT("sense voltage for 48 V bus", 48. * divider, 48. * .0109f);
}
