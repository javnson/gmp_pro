/**
 * @file ctl_mc_s_curve_traj.c
 * @brief Mc s curve trajectory implementation.
 */


#include <ctl/math_block/gmp_math.h>

//////////////////////////////////////////////////////////////////////////
// s curve trajectory

#include <ctl/component/motor_control/motion/s_curve_traj.h>

/*
 * Initializes the S-Curve planner and perfectly absorbs all dimension constants.
 */
void ctl_init_scurve_planner(ctl_scurve_planner_t* planner, const ctl_scurve_planner_init_t* init)
{
    // Safe Guards
    parameter_gt fs_safe = (init->fs_motion > CTL_PARAM_CONST_EPSILON) ? init->fs_motion : 1000.0f;
    parameter_gt omega_base = (init->omega_base > CTL_PARAM_CONST_EPSILON) ? init->omega_base : 1.0f;
    parameter_gt dt_phy = 1.0f / fs_safe;

    // 1. Direct PU assignments
    planner->dt = real2ctrl(dt_phy);
    planner->max_vel_limit = param2ctrl(init->max_vel_pu);
    planner->max_accel_limit = param2ctrl(init->max_accel_pu);

    // Max Accel change per tick = J_max * dt
    planner->max_jerk_step = param2ctrl(init->max_jerk_pu * dt_phy);

    // 2. Kinematic Conversion (Scale PU Speed to Delta Revs per Tick)
    // 1.0 PU Velocity = omega_base rad/s = (omega_base / 2*PI) revs/s
    parameter_gt scale_v_to_rev_phy = (omega_base / CTL_PARAM_CONST_2PI) * dt_phy;
    planner->scale_v_to_rev = real2ctrl(scale_v_to_rev_phy);

    // 3. Perfect S-Curve Braking Constants Absorption
    // S_brake = V^2 / (2*A_max) + V * A_max / (2*J_max)  [Output in Revs]
    parameter_gt k1 = (1.0f / (2.0f * init->max_accel_pu)) * scale_v_to_rev_phy;
    parameter_gt k2 = (init->max_accel_pu / (2.0f * init->max_jerk_pu)) * scale_v_to_rev_phy;

    // V_flare = A^2 / (2*J_max) [Output in PU Velocity]
    parameter_gt k3 = 1.0f / (2.0f * init->max_jerk_pu);

    planner->coef_k1_vsq = real2ctrl(k1);
    planner->coef_k2_v = real2ctrl(k2);
    planner->coef_k3_flare = real2ctrl(k3);

    // 4. Dynamic Tolerances (Based on the computational step size)
    // Tolerate the distance of one tick of deceleration
    planner->arrival_tol_vel = param2ctrl(init->max_accel_pu * dt_phy * 1.5f);
    planner->arrival_tol_revs = param2ctrl(init->max_vel_pu * scale_v_to_rev_phy * 2.0f);

    // 5. Protection Settings
    planner->tracking_err_limit = param2ctrl(init->tracking_err_limit);
    planner->divergence_limit = (uint32_t)(init->fault_time_ms * fs_safe / 1000.0f);
    if (planner->divergence_limit < 1)
        planner->divergence_limit = 1;

    // 6. Default States
    planner->planner_revs = 0;
    planner->planner_angle = CTL_CTRL_CONST_ZERO;
    planner->planner_vel_pu = CTL_CTRL_CONST_ZERO;
    planner->planner_acc_pu = CTL_CTRL_CONST_ZERO;
    planner->target_revs = 0;
    planner->target_angle = CTL_CTRL_CONST_ZERO;

    planner->pos_if = NULL;
    planner->div_shared = NULL;

    planner->divergence_cnt = 0;
    planner->flag_enable = 0;
    planner->flag_fault_divergence = 0;
    planner->flag_target_reached = 1;
}
