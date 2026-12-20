/**
 * @file ctl_mc_spm_fw.c
 * @brief Mc spm fw implementation.
 */


#include <ctl/math_block/gmp_math.h>


#include <ctl/component/motor_control/distributor/spm_fw_distributor.h>


/**
 * @brief Auto-tunes the FW PI parameters based on Series-PI formulation.
 * @details
 * For a Series PI Controller defined as:
 * @f[ C(s) = K_p \left( 1 + \frac{K_i}{s} \right) @f]
 * * The plant from "Advance Angle (PU)" to "Voltage Amplitude (PU)" can be approximated
 * by a static gain @f$G_{plant}@f$ at a given high speed.
 * @f[ G_{plant} = \frac{\Delta V_{pu}}{\Delta \alpha_{pu}} @f]
 * * We design @f$K_p@f$ to cancel the plant gain and establish the voltage loop bandwidth @f$\omega_c@f$:
 * @f[ K_p = \frac{\omega_c}{G_{plant}} @f]
 * * Since the Series PI's @f$K_i@f$ term intrinsically acts as the inverse of the integration
 * time constant (@f$1 / T_i@f$), it DOES NOT need to be multiplied by @f$K_p@f$ again
 * in the controller's parameter setup. We set it to match the desired zero frequency:
 * @f[ K_i = \frac{1}{T_i} \approx \omega_{zero} @f]
 */
void ctl_autotuning_spm_fw_distributor(ctl_spm_fw_distributor_init_t* init)
{
    init->v_fw_margin = 0.95f;
    init->alpha_max_fw = 0.25f;

    parameter_gt target_bandwidth_rad = 60.0f;
    parameter_gt plant_gain_estimate = 1.0f;

    init->kp_fw = target_bandwidth_rad / plant_gain_estimate;
    init->ki_fw = 20.0f;
}

/**
 * @brief Initialize the spm fw distributor.
 */
void ctl_init_spm_fw_distributor(ctl_spm_fw_distributor_t* dist, const ctl_spm_fw_distributor_init_t* init)
{
    if (init->v_base > 1e-6f)
    {
        dist->vs_limit_pu = real2ctrl((init->v_nom * init->v_fw_margin) / init->v_base);
    }
    else
    {
        dist->vs_limit_pu = CTL_CTRL_CONST_ZERO;
    }

    dist->alpha_max_fw_pu = param2ctrl(init->alpha_max_fw);
    dist->flag_enable_fw = 0;

    ctl_init_pid(&dist->fw_pid, init->kp_fw, init->ki_fw, 0.0f, init->fs);

    ctl_set_pid_limit(&dist->fw_pid, init->alpha_max_fw, 0.0f);
    ctl_set_pid_int_limit(&dist->fw_pid, init->alpha_max_fw, 0.0f);

    ctl_clear_spm_fw_distributor(dist);
}
