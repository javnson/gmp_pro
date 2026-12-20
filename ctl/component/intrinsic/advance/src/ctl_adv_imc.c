/**
 * @file ctl_adv_imc.c
 * @brief Adv imc implementation.
 */

#include <ctl/math_block/gmp_math.h>

//////////////////////////////////////////////////////////////////////////
// IMC
#include <ctl/component/intrinsic/advance/imc.h>

int ctl_init_imc(ctl_imc_controller_t* imc, const ctl_imc_init_t* init)
{
    // 1. Validate initialization data and protect every denominator.
    gmp_ctl_assert(init->f_ctrl > 0.0f);
    gmp_ctl_assert(param_abs(init->K_p) > CTL_PARAM_CONST_EPSILON); // Kp is used as a denominator.

    // 2. Complete coefficient calculations in the parameter domain.
    parameter_gt Ts = 1.0f / init->f_ctrl;

    // --- Discretize Plant Model (ZOH) ---
    parameter_gt a_p_d_f = param_exp(-(Ts / init->tau_p));
    parameter_gt b_p_d_f = init->K_p * (1.0f - a_p_d_f);

    // --- Calculate Dead Time ---
    imc->dead_time_samples = (uint16_t)roundf(init->theta_p / Ts);
    if (imc->dead_time_samples >= IMC_MAX_DEAD_TIME_SAMPLES)
    {
        return -1; // Error: Dead time exceeds buffer size
    }

    // --- Discretize IMC Controller Q(s) (Tustin's method) ---
    // Q(s) = (1/Kp) * (tau_p*s + 1) / (lambda*s + 1)
    parameter_gt lambda = init->lambda;
    parameter_gt tau_p = init->tau_p;
    parameter_gt K_p = init->K_p;

    parameter_gt den = 2.0f * lambda + Ts;
    parameter_gt inv_den = 1.0f / den;

    parameter_gt a_q_d_f = (2.0f * lambda - Ts) * inv_den;
    parameter_gt b0_q_d_f = (2.0f * tau_p + Ts) * inv_den / K_p;
    parameter_gt b1_q_d_f = (Ts - 2.0f * tau_p) * inv_den / K_p;

    // 3. Quantize only the final coefficients into the control domain.
    imc->a_p_d = real2ctrl(a_p_d_f);
    imc->b_p_d = real2ctrl(b_p_d_f);
    imc->a_q_d = real2ctrl(a_q_d_f);
    imc->b0_q_d = real2ctrl(b0_q_d_f);
    imc->b1_q_d = real2ctrl(b1_q_d_f);

    ctl_clear_imc(imc);
    return 0;
}
