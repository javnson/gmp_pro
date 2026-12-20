/**
 * @file ctl_mc_acim_smo.c
 * @brief Induction motor sliding-mode flux and speed observer.
 * @details Use stationary alpha-beta input samples at fs Hz. The tracking angle is in electrical turns (1.0
 * == 2*pi rad). Positive rotation moves from alpha to beta.
 */

#include <ctl/component/motor_control/observer/acim_smo.h>

void ctl_init_im_smo(ctl_im_smo_t* smo, const ctl_im_smo_init_t* init)
{
    const parameter_gt omega_base = init->sf_v_int * init->fs;
    const parameter_gt fault_ticks = init->fault_time_ms * init->fs / real2param(1000);

    ctl_disable_im_smo(smo);
    ctl_clear_im_smo(smo);
    smo->diverge_limit = 0;
    if (!(init->fs > 0 && init->fc_comp_hz > 0 && init->fc_comp_hz < init->fs / 2 && init->ato_bw_hz > 0 &&
            omega_base > 0 && init->z_margin_pu > 0 && fault_ticks >= 0 && fault_ticks < (parameter_gt)UINT32_MAX))
        return;

    smo->sf_cm_k1 = param2ctrl(init->sf_cm_k1);
    smo->sf_cm_k2 = param2ctrl(init->sf_cm_k2);
    smo->sf_rs = param2ctrl(init->sf_rs);
    smo->sf_lm_over_lr = param2ctrl(init->sf_lm_over_lr);
    smo->sf_sigma_ls = param2ctrl(init->sf_sigma_ls);
    smo->sf_lr_over_lm = param2ctrl(init->sf_lr_over_lm);
    smo->sf_v_int = param2ctrl(init->sf_v_int);
    smo->sf_slip_const = param2ctrl(init->sf_slip_const);
    smo->sf_torque_const = param2ctrl(init->sf_torque_const);
    smo->k_slide = param2ctrl(init->k_slide_pu);
    smo->z_margin = param2ctrl(init->z_margin_pu);
    smo->sf_z_margin_inv = param2ctrl(CTL_PARAM_CONST_1 / init->z_margin_pu);

    ctl_init_filter_iir1_lpf(&smo->filter_comp[0], init->fs, init->fc_comp_hz);
    ctl_init_filter_iir1_lpf(&smo->filter_comp[1], init->fs, init->fc_comp_hz);

    // Use the explicit ACIM flux observer's tracking limits, damping and default flux floor.
    ctl_init_ato_pll(&smo->ato_pll,
        init->ato_bw_hz,
        CTL_PARAM_CONST_1,
        omega_base,
        init->fs,
        real2param(2),
        real2param(-2));
    smo->flux_min_limit = real2ctrl(0.001);
    smo->diverge_limit = fault_ticks >= 1 ? (uint32_t)fault_ticks : 1;
}
