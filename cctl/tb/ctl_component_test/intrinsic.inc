/**
 * @file intrinsic.inc
 * @brief Numerical checks for intrinsic regulators, state machines and filters.
 */
// CTL's parallel d-q PI integrates BEFORE forming the command. The model below
// applies Euclidean scaling (independent of the inverse-root implementation),
// per-axis bounds, and finally subtracts feedforward to recover the integrator.
BENCH_CASE(dq_pi)
{
    BIND(dq_pi);
    DATA(ctl_dq_pi_t) pi = EMPTY;
    DATA(ctl_vector2_t) ref = EMPTY, feedback = EMPTY, ff = EMPTY, output = EMPTY;
    const DATA(ctl_vector2_t) upper = {{.5, .6875}}, lower = {{-.625, -.5}};
    const double kp[2] = {.5, .75}, ki[2] = {625., 1250.};
    const double fs = 20000.;
    double z[2] = {0., 0.};
    OP(ctl_init_dq_pi)(&pi, (Real)kp[0], (Real)ki[0], (Real)kp[1], (Real)ki[1], (Real)fs);
    POINT("rect default", pi.flag_enable_rect_limit, 1);
    POINT("ff default", pi.flag_enable_feedforward, 0);
    POINT("circle default", pi.flag_enable_circle_limit, 0);
    OP(ctl_set_dq_pi_rect_limit)(&pi, &upper, &lower);
    OP(ctl_set_dq_pi_circle_limit)(&pi, .75);
    for (int k = 0; k < 160; ++k)
    {
        if (k == 16)
            OP(ctl_enable_dq_pi_feedforward)(&pi);
        if (k == 32)
            OP(ctl_enable_dq_pi_circle_limit)(&pi);
        if (k == 80)
            OP(ctl_disable_dq_pi_rect_limit)(&pi);
        if (k == 96)
            OP(ctl_disable_dq_pi_feedforward)(&pi);
        if (k == 112)
        {
            OP(ctl_clear_dq_pi)(&pi);
            z[0] = z[1] = 0.;
            for (int j = 0; j < 2; ++j)
            {
                POINT("clear integral", pi.axis[j].i_term, 0.);
                POINT("clear output", pi.out.dat[j], 0.);
                POINT("preserve kp", pi.axis[j].kp, kp[j]);
            }
        }
        if (k == 128)
            OP(ctl_set_dq_pi_circle_limit_sq)(&pi, 0);
        if (k == 144)
            OP(ctl_disable_dq_pi_circle_limit)(&pi);
        ref.dat[0] = (Real)(k < 16 ? .125 : k < 64 ? 1.875 : k < 112 ? -1.5 : .375);
        ref.dat[1] = (Real)(k < 48 ? -.375 : k < 96 ? 1.5 : -.125);
        feedback.dat[0] = (Real)((k % 7 - 3) / 32.);
        feedback.dat[1] = (Real)((k % 9 - 4) / 16.);
        ff.dat[0] = .25;
        ff.dat[1] = -.125;
        int use_ff = k >= 16 && k < 96;
        int return_output = k % 2;
        OP(ctl_step_dq_pi)(&pi, &ref, &feedback, use_ff ? &ff : NULL, return_output ? &output : NULL);
        double p[2], command[2], feed[2];
        for (int j = 0; j < 2; ++j)
        {
            const double error = ref.dat[j] - feedback.dat[j];
            p[j] = kp[j] * error;
            z[j] = limit(z[j] + ki[j] * error / fs, -.8, .8);
            feed[j] = use_ff ? ff.dat[j] : 0.;
            command[j] = p[j] + z[j] + feed[j];
            POINT("error", pi.error.dat[j], error);
            POINT("raw PI", pi.ctrl_out.dat[j], p[j] + z[j]);
            POINT("feedforward", pi.ff_out.dat[j], feed[j]);
        }
        const double norm = sqrt(command[0] * command[0] + command[1] * command[1]);
        const double radius = k >= 128 ? 0. : .75;
        const double scale = (k >= 32 && k < 144 && norm > radius) ? radius / norm : 1.;
        for (int j = 0; j < 2; ++j)
        {
            double value = command[j] * scale;
            if (k < 80)
                value = limit(value, lower.dat[j], upper.dat[j]);
            z[j] = limit(value - feed[j] - p[j], -.8, .8);
            POINT("output", pi.out.dat[j], value);
            POINT("axis applied", pi.axis[j].out, value - feed[j]);
            POINT("back calculation", pi.axis[j].i_term, z[j]);
            if (return_output)
                POINT("optional output", output.dat[j], value);
        }
    }
    // A true double implementation resolves a 2^-30 increment around one.
    OP(ctl_init_dq_pi)(&pi, 1., 0., 1., 0., (Real)fs);
    OP(ctl_disable_dq_pi_rect_limit)(&pi);
    ref.dat[0] = (Real)(1. + 1. / 1073741824.);
    feedback.dat[0] = 0.;
    OP(ctl_step_dq_pi)(&pi, &ref, &feedback, NULL, &output);
    POINT("sub-float increment", ((double)output.dat[0] - 1.) * 1073741824., sizeof(Real) == sizeof(double));
}

BENCH_CASE(continuous_pid)
{
    BIND(continuous_pid);
    DATA(ctl_pid_t) pid = EMPTY;
    double z = 0., prev = 0.;
    OP(ctl_init_pid)(&pid, .5, 64., 1. / 8192., 1024.);
    for (int k = 0; k < 64; ++k)
    {
        double x = k < 20 ? 1. : k < 48 ? -1.5 : 0.;
        z = limit(z + x / 16., -.8, .8);
        double y = limit(x / 2. + z + (x - prev) / 8., -1., 1.);
        prev = x;
        POINT("pid", OP(ctl_step_pid_par)(&pid, (Real)x), y);
        POINT("integral", pid.i_term, z);
    }
    OP(ctl_clear_pid)(&pid);
    POINT("clear", OP(ctl_step_pid_par)(&pid, 0), 0.);
}

BENCH_CASE(direct_form)
{
    BIND(direct_form);
    DATA(ctl_df11_t) f = EMPTY;
    OP(ctl_init_df11)(&f, .25, .125, -.5);
    double y = 0., prev = 0.;
    for (int k = 0; k < 48; ++k)
    {
        const double x = k == 0 ? 1. : (k < 12 ? 0. : -.625);
        y = x * .25 + prev * .125 + .5 * y;
        prev = x;
        POINT("df11", OP(ctl_step_df11)(&f, (Real)x), y);
        POINT("output delay", f.d2, y);
    }
    POINT("dc gain", OP(ctl_get_df11_gain)(&f, 20000., 0.), .75);
    OP(ctl_clear_df11)(&f);
    POINT("clear", OP(ctl_step_df11)(&f, 0), 0.);
}

BENCH_CASE(paired_lut1d)
{
    BIND(paired_lut1d);
    const DATA(ctl_lut1d_pair_t) pairs[] = {{-1., .25}, {0., .75}, {2., -.25}};
    DATA(ctl_paired_lut1d_t) lut = EMPTY;
    OP(ctl_init_paired_lut1d)(&lut, pairs, 3);
    for (int k = -16; k <= 20; ++k)
    {
        const double x = k / 8.;
        const double y = .75 - .5 * fabs(limit(x, -1., 2.));
        POINT("interpolation", OP(ctl_step_interpolate_paired_lut1d)(&lut, (Real)x), y);
    }
}

BENCH_CASE(slope_limiter)
{
    BIND(slope_limiter);
    DATA(ctl_slope_limiter_t) ramp = EMPTY;
    OP(ctl_init_slope_limiter)(&ramp, 128., -256., 1024.);
    for (int k = 1; k <= 12; ++k)
        POINT("rise", OP(ctl_step_slope_limiter)(&ramp, 1.), limit(k / 8., 0., 1.));
    for (int k = 1; k <= 12; ++k)
        POINT("fall", OP(ctl_step_slope_limiter)(&ramp, -1.), limit(1. - k / 4., -1., 1.));
    OP(ctl_clear_slope_limiter)(&ramp);
    POINT("clear", ramp.out, 0.);
}

BENCH_CASE(protection_slot)
{
    BIND(protection_slot);
    DATA(ctl_prot_single_t) p = EMPTY;
    OP(ctl_init_prot_single)(&p, 16, .75, 3);
    POINT("disabled", OP(ctl_step_prot_single_high_peak)(&p, 1.), 0);
    p.is_enabled = 1;
    const Real inputs[] = {1., 1., .75, 1., 1., 1., 1.25, 1., .5};
    const int counts[] = {1, 2, 0, 1, 2, 3, 3, 3, 0};
    for (int k = 0; k < 9; ++k)
    {
        POINT("trip", OP(ctl_step_prot_single_high_peak)(&p, inputs[k]), counts[k] == 3 ? 16 : 0);
        POINT("delay", p.current_count, counts[k]);
        POINT("peak hold", p.fault_record_val, k < 5 ? 0. : k == 5 ? 1. : 1.25);
    }
}

BENCH_CASE(lms_filter)
{
    BIND(lms_filter);
    DATA(ctl_lms_filter_t) lms = EMPTY;
    Real weights[2] = {9., 8.}, history[2] = {7., 6.};
    POINT("initialize", OP(ctl_init_lms_filter)(&lms, 2, .25, weights, history), 1);
    POINT("clear weights", weights[0], 0.);
    POINT("first sample", OP(ctl_step_lms_filter)(&lms, 1., .5), 0.);
    POINT("first update", weights[0], .125);
    POINT("prediction", OP(ctl_step_lms_filter)(&lms, .5, .0625), .0625);
    OP(ctl_destroy_lms_filter)(&lms);
    POINT("detached", lms.weights == NULL && lms.buffer == NULL && lms.order == 0, 1);
    POINT("clear state", lms.output, 0.);
    POINT("caller-owned weights", weights[0], .125);
    POINT("caller-owned history", history[1], .5);
    OP(ctl_destroy_lms_filter)(&lms);
    POINT("second detach", lms.order, 0);
}

// Independent frequency reference from the sampled impulse response.
// Phase lag is minus the phase of the discrete Fourier transform in radians.
/**
 * @brief Evaluate the discrete Fourier transform at a single normalized frequency.
 * @param[in] h Unit impulse response samples.
 * @param[in] length Number of samples.
 * @param[in] ratio Frequency divided by the sample rate.
 * @param[out] re Real component of the transform.
 * @param[out] im Imaginary component of the transform.
 */
static void impulse_dft(const double* h, int length, double ratio, double* re, double* im)
{
    const double w = 2. * acos(-1.) * ratio;
    *re = *im = 0.;
    for (int k = 0; k < length; ++k)
    {
        *re += h[k] * cos(w * k);
        *im -= h[k] * sin(w * k);
    }
}

BENCH_CASE(pole_zero)
{
    BIND(pole_zero);
    DATA(ctrl_1p1z_t) model = EMPTY;
    double h[128];
    for (int scenario = 0; scenario < 2; ++scenario)
    {
        OP(ctl_init_1p1z)(&model, .75, scenario ? 64 : 192, scenario ? 192 : 64, 1024.);
        for (int k = 0; k < 128; ++k)
            h[k] = OP(ctl_step_1p1z)(&model, k == 0 ? 1 : 0);
        for (int k = 0; k <= 16; ++k)
        {
            double re, im;
            impulse_dft(h, 128, k / 32., &re, &im);
            POINT("gain", OP(ctl_get_1p1z_gain)(&model, 1024., 32 * k), sqrt(re * re + im * im));
            POINT("phase lag (rad)", OP(ctl_get_1p1z_phase_lag)(&model, 1024., 32 * k), -atan2(im, re));
        }
    }
}

BENCH_CASE(biquad_filter)
{
    BIND(biquad_filter);
    DATA(ctl_biquad_filter_t) ap = EMPTY;
    double h[128];
    OP(ctl_init_biquad_allpass)(&ap, 1024., 128., .75);
    for (int k = 0; k < 128; ++k)
        h[k] = OP(ctl_step_biquad_filter)(&ap, k == 0 ? 1 : 0);
    for (int k = 0; k <= 16; ++k)
    {
        double re, im;
        impulse_dft(h, 128, k / 32., &re, &im);
        POINT("unit gain", sqrt(re * re + im * im), 1.);
        if (k == 4)
        {
            POINT("inverted at center", re, -1.);
            POINT("quadrature at center", im, 0.);
        }
    }
}
