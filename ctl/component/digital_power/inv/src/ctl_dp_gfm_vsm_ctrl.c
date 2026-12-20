/**
 * @file ctl_dp_gfm_vsm_ctrl.c
 * @brief Virtual synchronous machine frequency and voltage references.
 */

#include <ctl/math_block/gmp_math.h>

#include <ctl/component/digital_power/inv/inv_gfm_vsm_ctrl.h>

/**
 * @brief Initialize power filters, virtual inertia and nominal references with swing dynamics disabled.
 * @param[in,out] vsm Virtual synchronous machine state for one converter.
 * @param[in] init Design settings with positive control rate fs in Hz.
 */
void ctl_init_inv_gfm_vsm(inv_gfm_vsm_ctrl_t* vsm, const inv_gfm_vsm_init_t* init)
{
    gmp_ctl_assert(vsm);
    gmp_ctl_assert(init);
    gmp_ctl_assert(init->fs > 0.0f);
    gmp_ctl_assert(init->frequency_nominal_hz > 0.0f);
    gmp_ctl_assert(init->power_lpf_hz > 0.0f);
    gmp_ctl_assert(init->inertia_s > 0.0f);
    gmp_ctl_assert(init->damping_pu_per_hz >= 0.0f);
    gmp_ctl_assert(init->frequency_delta_limit_hz >= 0.0f);
    gmp_ctl_assert(init->voltage_max >= init->voltage_min);

    vsm->vdq = NULL;
    vsm->idq = NULL;
    vsm->frequency_nominal_hz = param2ctrl(init->frequency_nominal_hz);
    vsm->frequency_ref_hz = vsm->frequency_nominal_hz;
    vsm->voltage_nominal = param2ctrl(init->voltage_nominal);
    vsm->inertia_s = param2ctrl(init->inertia_s);
    vsm->damping_pu_per_hz = param2ctrl(init->damping_pu_per_hz);
    vsm->q_droop_v_per_pu = param2ctrl(init->q_droop_v_per_pu);
    vsm->inv_fs = real2ctrl(1.0f / init->fs);
    vsm->frequency_delta_limit_hz = param2ctrl(init->frequency_delta_limit_hz);
    vsm->voltage_min = param2ctrl(init->voltage_min);
    vsm->voltage_max = param2ctrl(init->voltage_max);
    ctl_init_filter_iir1_lpf(&vsm->power_lpf[0], init->fs, init->power_lpf_hz);
    ctl_init_filter_iir1_lpf(&vsm->power_lpf[1], init->fs, init->power_lpf_hz);
    ctl_vector2_clear(&vsm->pq_set);
    vsm->flag_enable = 0;
    ctl_clear_inv_gfm_vsm(vsm);
}
