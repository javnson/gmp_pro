/**
 * @file ctl_mc_acim_consultant.c
 * @brief Mc ACIM consultant implementation.
 */


#include <ctl/math_block/gmp_math.h>

#include <ctl/component/motor_control/consultant/acim_consultant.h>

/*
 * Initializes and validates the IM physical model.
 * @details Pre-calculates the complex cross-coupling equivalent parameters
 * necessary for IFOC tuning and MPC predictive matrices.
 */
void ctl_consultant_im_init(ctl_consultant_im_t* motor, uint32_t pp, parameter_gt rs, parameter_gt rr, parameter_gt ls,
                            parameter_gt lr, parameter_gt lm)
{
    // 1. Strict Physical Validation (Gatekeeper)
    // Induction motors rely heavily on accurate inductances. They must be strictly positive.
    gmp_ctl_assert(pp > 0);
    gmp_ctl_assert(rs > 0.0f);
    gmp_ctl_assert(rr > 0.0f);
    gmp_ctl_assert(ls > 0.0f);
    gmp_ctl_assert(lr > 0.0f);
    gmp_ctl_assert(lm > 0.0f);

    // Physics constraint: Mutual inductance cannot exceed self-inductance
    gmp_ctl_assert(ls > lm);
    gmp_ctl_assert(lr > lm);

    // 2. Base Parameter Assignment
    motor->pole_pairs = pp;
    motor->Rs = rs;
    motor->Rr = rr;
    motor->Ls = ls;
    motor->Lr = lr;
    motor->Lm = lm;

    // 3. Derived Intrinsic Properties Calculation
    // Rotor time constant (tau_r). Dictates how fast rotor flux builds up.
    motor->tau_r = lr / rr;

    // Lm^2 / Lr is arguably the most frequently used constant in IM vector control.
    motor->Lm_sq_over_Lr = (lm * lm) / lr;

    // Total Leakage Factor (sigma)
    motor->sigma = 1.0f - (motor->Lm_sq_over_Lr / ls);

    // Stator Transient Inductance (sigma * Ls).
    // This is the actual "plant inductance" seen by the high-frequency current loop.
    // Kp of the current loop MUST be tuned using this value, NOT Ls.
    motor->sigma_Ls = motor->sigma * ls;

    // Equivalent Stator Resistance for PI Integral Tuning.
    motor->R_eq = rs + rr * (lm * lm) / (lr * lr);
}
