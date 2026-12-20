/**
 * @file ctl_dp_gfl_pq.c
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Grid-following active and reactive power controller.
 * @version 1.05
 * @date 2025-08-05
 *
 * @copyright Copyright GMP(c) 2024
 */

#include <ctl/math_block/gmp_math.h>
#include <math.h>

//////////////////////////////////////////////////////////////////////////
// Three Phase GFL Converter
//////////////////////////////////////////////////////////////////////////

#include <ctl/component/digital_power/inv/gfl_pq_ctrl.h>

/**
 * @brief Initialize the P/Q outer loop in the disabled state and configure the current magnitude bound.
 * @param[in,out] pq Power-loop state with its own d-axis and q-axis PI histories.
 * @param[in] p_kp Active-loop proportional gain in p.u. current per p.u. power.
 * @param[in] p_ki Active-loop series integral gain in inverse seconds.
 * @param[in] q_kp Reactive-loop proportional gain in p.u. current per p.u. power.
 * @param[in] q_ki Reactive-loop series integral gain in inverse seconds.
 * @param[in] i_out_max Positive d-q current magnitude bound in p.u.
 * @param[in] fs Positive execution rate of this loop in Hz.
 */
void ctl_init_gfl_pq(gfl_pq_ctrl_t* pq, parameter_gt p_kp, parameter_gt p_ki, parameter_gt q_kp, parameter_gt q_ki,
                     parameter_gt i_out_max, parameter_gt fs)
{
    pq->flag_enable = 0;
    ctl_init_pid(&pq->pid_p, p_kp, p_ki, 0, fs);
    ctl_init_pid(&pq->pid_q, q_kp, q_ki, 0, fs);
    ctrl_gt current_limit = real2ctrl(i_out_max);
    pq->max_i2_mag = ctl_mul(current_limit, current_limit);
    ctl_set_pid_limit(&pq->pid_p, current_limit, -current_limit);
    ctl_set_pid_limit(&pq->pid_q, current_limit, -current_limit);
    ctl_set_pid_int_limit(&pq->pid_p, current_limit, -current_limit);
    ctl_set_pid_int_limit(&pq->pid_q, current_limit, -current_limit);
    ctl_vector2_clear(&pq->pq_set);
    ctl_vector2_clear(&pq->pq_meas);
    ctl_vector2_clear(&pq->idq_set_out);
    pq->s_mag_sq = 0;
}

/**
 * @brief Bind d-q feedback vectors in the same electrical reference frame.
 * @param[in,out] pq Power-loop state with its own d-axis and q-axis PI histories.
 * @param[in] vdq Live d-q voltage in p.u. in the selected electrical frame.
 * @param[in] idq Live d-q output current in p.u. in the selected electrical frame.
 */
void ctl_attach_gfl_pq(gfl_pq_ctrl_t* pq, ctl_vector2_t* vdq, ctl_vector2_t* idq)
{
    pq->vdq_meas = vdq;
    pq->idq_meas = idq;
}

/**
 * @brief Read the GFL core's live d-q feedback through borrowed pointers.
 * @param[in,out] pq Power-loop state with its own d-axis and q-axis PI histories.
 * @param[in] core GFL core supplying live voltage and current samples in p.u.
 */
void ctl_attach_gfl_pq_to_core(gfl_pq_ctrl_t* pq, gfl_inv_ctrl_t* core)
{
    gmp_ctl_assert(core);
    gmp_ctl_assert(pq);

    pq->vdq_meas = &core->vdq;
    pq->idq_meas = &core->idq;
}
