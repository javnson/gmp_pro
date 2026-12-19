/*
 * Probe the upstream positive-sequence current-loop convention with the
 * repository's actual initializer, series/parallel PI and three-phase ADCs.
 */
#include <math.h>
#include <stdio.h>
#include <ctl/component/digital_power/inv/gfl_core.h>

int main(void)
{
    gfl_inv_ctrl_t g = {0};
    gfl_inv_ctrl_init_t p = {0};
    adc_ift idc = {0}, udc = {0};
    tri_adc_ift i = {0}, v = {0};
    ctl_vector2_t phasor = {{0,1}};
    const double fs = 20000.0, omega = 2.0 * acos(-1.0) * 50.0;
    const double x = .11, id = .6, iq = -.2, err = .01;
    const double sign = PROBE_EXPECT_INJECTION ? 1.0 : -1.0;
    const double expected_zero = PROBE_EXPECT_PARALLEL ? 60. : 46.2;
    double zero_hz, ud, uq, measured_kp, delta, delta_q;
    int k;
    p.fs = fs;
    p.freq_base = 50;
    p.v_grid = p.i_base = p.v_base = 1;
    p.grid_filter_L = x / omega;
    p.current_adc_fc = p.voltage_adc_fc = 500;
    p.current_loop_bw = 350;
    p.current_loop_zero = 60;
    p.pll_bw = 10;
    ctl_init_gfl_inv(&g, &p);
    ctl_attach_gfl_inv(&g, &idc, &udc, &i, &v);

    // Ideal balanced ADCs and external Park at angle 0 isolate the PI/decoupler.
    for (k = 0; k < 3; ++k)
    {
        const double angle = -k*2.*acos(-1.)/3.;
        g.filter_iabc[k].a1 = g.filter_iabc[k].b1 = 0;
        g.filter_iabc[k].b0 = 1;
        i.value.dat[k] = id*cos(angle) - iq*sin(angle);
        v.value.dat[k] = cos(angle);
    }
    g.flag_enable_system = 1;
    g.flag_enable_current_ctrl = 1;
    g.flag_enable_external_phasor = 1;
    g.phasor_ext = &phasor;
    g.flag_enable_decouple = 1;
    g.idq_set.dat[0] = id;
    g.idq_set.dat[1] = iq;
    ctl_step_gfl_inv_ctrl(&g);
    ud = g.vdq_ff_decouple.dat[0];
    uq = g.vdq_ff_decouple.dat[1];
    if (!(fabs(g.idq.dat[0] - id) < 1e-6 && fabs(g.idq.dat[1]-iq) < 1e-6))
        return 1;

    g.idq_set.dat[0] = g.idq.dat[0] + err;
    g.idq_set.dat[1] = g.idq.dat[1] - err;
    delta = g.pid_idq[0].i_term;
    delta_q = g.pid_idq[1].i_term;
    ctl_step_gfl_inv_ctrl(&g);
    delta = g.pid_idq[0].i_term - delta;
    delta_q = g.pid_idq[1].i_term - delta_q;
    measured_kp = g.pid_idq[0].p_term / err;
    zero_hz = delta*fs/(err*measured_kp*2.*acos(-1.));
    printf("probe,actual,parallel_positive_injection_target\n");
    printf("Kp,%.10f,%.10f\n", measured_kp, x*350./50.);
    printf("Ki_dt_error,%.10f,%.10f\n", delta, err*measured_kp*60.*omega/(fs*50.));
    printf("PI_zero_Hz,%.10f,60\n", zero_hz);
    printf("d_decouple_pu,%.10f,%.10f\n",ud,-x*iq);
    printf("q_decouple_pu,%.10f,%.10f\n",uq,x*id);
    if (!(fabs(measured_kp - .77) < 1e-5 && fabs(delta+delta_q) < 1e-10))
        return 2;
    if (!(fabs(zero_hz - expected_zero) < 1e-4))
        return 3;
    if (!(fabs(uq - sign*x*id) < 1e-6 && fabs(ud + sign*x*iq) < 1e-6))
        return 4;
    g.flag_enable_decouple = 0;
    ctl_step_gfl_inv_ctrl(&g);
    if (g.vdq_ff_decouple.dat[0] != 0 || g.vdq_ff_decouple.dat[1] != 0)
        return 5;
    return 0;
}

