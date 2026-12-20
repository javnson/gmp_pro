/**
 * @file inv_zero_ctrl.h
 * @brief Tunable zero-sequence current loop and voltage injection.
 */

#ifndef _FILE_DP_INV_ZERO_CTRL_H_
#define _FILE_DP_INV_ZERO_CTRL_H_

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/interface/interface_base.h>

#include <ctl/component/intrinsic/basic/saturation.h>
#include <ctl/component/intrinsic/discrete/biquad_filter.h>
#include <ctl/component/intrinsic/discrete/proportional_resonant_tuner.h>

#include <ctl/component/digital_power/inv/gfl_core.h>

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/**
 * @brief Zero-sequence current controller.
 * @details Regulates Clarke i0 in the stationary frame. The QPR resonant center
 * is normally the fundamental output frequency, allowing the controller to
 * reject fundamental zero-sequence current caused by unbalanced loads.
 */
typedef struct _tag_inv_zero_ctrl
{
    ctrl_gt* i0; /**< Borrowed zero-sequence current measurement in p.u. */
    ctrl_gt* v0_sink; /**< Writable zero-axis voltage injection destination in p.u. */

    ctrl_gt i0_set; /**< Zero-sequence current command in p.u. */
    ctrl_gt i0_fbk; /**< Sampled zero-sequence current in p.u. */
    ctrl_gt v0_raw; /**< Unclamped zero-axis voltage in p.u. */
    ctrl_gt v0_out; /**< Limited zero-axis voltage injection in p.u. */

    qpr_ctrl_t qpr; /**< Zero-sequence proportional and quasi-resonant regulator. */
    ctl_qr_tuner_t tuner; /**< Coefficients staged for the resonant branch. */

    ctrl_gt kp_shadow; /**< Proportional gain awaiting deployment. */
    ctrl_gt output_limit_max; /**< Upper voltage clamp in p.u. */
    ctrl_gt output_limit_min; /**< Lower voltage clamp in p.u. */

    fast_gt flag_enable; /**< Nonzero enables the control action. */
    fast_gt flag_tune_pending; /**< Nonzero while staged coefficients await the next control boundary. */
} inv_zero_ctrl_t;

/** @brief QPR design and zero-axis voltage bounds. */
typedef struct _tag_inv_zero_ctrl_init
{
    parameter_gt fs; /**< Positive control execution rate in Hz. */
    parameter_gt kp; /**< Proportional gain in p.u. voltage per p.u. current. */
    parameter_gt kr; /**< Resonant gain in the QR controller convention. */
    parameter_gt freq_resonant; /**< Resonance frequency in Hz. */
    parameter_gt freq_cut; /**< Resonance cutoff frequency in Hz. */
    ctl_tune_qr_mode_e tune_mode; /**< Resonant coefficient discretization mode. */
    parameter_gt output_limit_max; /**< Upper voltage clamp in p.u. */
    parameter_gt output_limit_min; /**< Lower voltage clamp in p.u. */
} inv_zero_ctrl_init_t;

/**
 * @brief Select default zero-sequence resonance and output limits from the GFL design.
 * @param[out] zero_init Zero-sequence proportional and resonant settings.
 * @param[in] gfl_init GFL design including control and nominal electrical frequencies in Hz.
 */
void ctl_auto_tuning_zero_inv(inv_zero_ctrl_init_t* zero_init, const gfl_inv_ctrl_init_t* gfl_init);
/**
 * @brief Initialize the QPR coefficients, proportional gain and output clamps.
 * @param[in,out] zero Zero-sequence QPR state and background tuning buffer.
 * @param[in] init Design settings with positive control rate fs in Hz.
 */
void ctl_update_zero_inv_coeff(inv_zero_ctrl_t* zero, const inv_zero_ctrl_init_t* init);
/**
 * @brief Initialize an inactive zero-sequence loop with disconnected feedback and injection ports.
 * @param[in,out] zero Zero-sequence QPR state and background tuning buffer.
 * @param[in] init Design settings with positive control rate fs in Hz.
 */
void ctl_init_zero_inv(inv_zero_ctrl_t* zero, const inv_zero_ctrl_init_t* init);

/**
 * @brief Stage a new QPR coefficient set for deployment at a control boundary.
 * @details Prepare the update outside the control ISR. Serialize access to the shadow buffer. Invalid gain or
 * frequency arguments leave the pending request unchanged.
 * @param[in,out] zero Zero-sequence QPR state and background tuning buffer.
 * @param[in] kp Nonnegative proportional gain in p.u. voltage per p.u. current.
 * @param[in] kr Nonnegative resonant gain in the QPR controller convention.
 * @param[in] freq_resonant Resonant frequency in Hz, positive and below half of fs.
 * @param[in] freq_cut Resonator cutoff frequency in Hz, positive and below half of fs.
 * @param[in] mode Discretization mode accepted by the QR tuner.
 * @param[in] fs Positive execution rate of this loop in Hz.
 */
void ctl_tune_zero_inv_ctrl(inv_zero_ctrl_t* zero, parameter_gt kp, parameter_gt kr,
                            parameter_gt freq_resonant, parameter_gt freq_cut,
                            ctl_tune_qr_mode_e mode, parameter_gt fs);

/**
 * @brief Reset the resonator and stored zero-sequence feedback and output.
 * @param[in,out] zero Zero-sequence QPR state and background tuning buffer.
 */
GMP_STATIC_INLINE void ctl_clear_zero_inv(inv_zero_ctrl_t* zero)
{
    ctl_clear_qpr_controller(&zero->qpr);
    zero->i0_fbk = CTL_CTRL_CONST_ZERO;
    zero->v0_raw = CTL_CTRL_CONST_ZERO;
    zero->v0_out = CTL_CTRL_CONST_ZERO;
}

/**
 * @brief Apply the pending QPR settings once and clear the pending flag.
 * @param[in,out] zero Zero-sequence QPR state and background tuning buffer.
 */
GMP_STATIC_INLINE void ctl_deploy_zero_inv_tuning(inv_zero_ctrl_t* zero)
{
    if (zero->flag_tune_pending)
    {
        zero->qpr.kp = zero->kp_shadow;
        ctl_tune_qr_deploy(&zero->tuner, &zero->qpr.resonant_part);
        zero->flag_tune_pending = 0;
    }
}

/**
 * @brief Deploy pending tuning and execute one zero-sequence current-control sample at fs.
 * @details Call after updating the zero-axis measurement and before consuming the voltage injection command.
 * Pending tuning is deployed even when the loop is disabled.
 * @param[in,out] zero Zero-sequence QPR state and background tuning buffer.
 */
GMP_STATIC_INLINE void ctl_step_zero_inv_ctrl(inv_zero_ctrl_t* zero)
{
    gmp_ctl_assert(zero);

    ctl_deploy_zero_inv_tuning(zero);

    if (!zero->flag_enable)
    {
        zero->v0_raw = CTL_CTRL_CONST_ZERO;
        zero->v0_out = CTL_CTRL_CONST_ZERO;
        if (zero->v0_sink != NULL)
            *zero->v0_sink = CTL_CTRL_CONST_ZERO;
        return;
    }

    gmp_ctl_assert(zero->i0);
    gmp_ctl_assert(zero->v0_sink);

    zero->i0_fbk = *zero->i0;
    zero->v0_raw = ctl_step_qpr_controller(&zero->qpr, zero->i0_set - zero->i0_fbk);
    zero->v0_out = ctl_sat(zero->v0_raw, zero->output_limit_max, zero->output_limit_min);
    *zero->v0_sink = zero->v0_out;
}

/**
 * @brief Bind the zero-sequence current input and voltage injection destination.
 * @param[in,out] zero Zero-sequence QPR state and background tuning buffer.
 * @param[in] i0 Live zero-sequence current measurement in p.u.
 * @param[out] v0_sink Borrowed storage for zero-axis voltage injection in p.u.
 */
GMP_STATIC_INLINE void ctl_attach_zero_inv(inv_zero_ctrl_t* zero, ctrl_gt* i0, ctrl_gt* v0_sink)
{
    gmp_ctl_assert(zero);
    zero->i0 = i0;
    zero->v0_sink = v0_sink;
}

/**
 * @brief Connect the GFL zero-axis current and external zero-axis voltage command.
 * @param[in,out] zero Zero-sequence QPR state and background tuning buffer.
 * @param[in,out] current GFL core providing feedback and accepting the generated command.
 */
GMP_STATIC_INLINE void ctl_attach_zero_inv_to_gfl(inv_zero_ctrl_t* zero, gfl_inv_ctrl_t* current)
{
    gmp_ctl_assert(current);
    ctl_attach_zero_inv(zero, &current->iab0.dat[phase_0], &current->vab0_ff_external.dat[phase_0]);
}

/**
 * @brief Store the zero-sequence current reference for the next control sample.
 * @param[in,out] zero Zero-sequence QPR state and background tuning buffer.
 * @param[in] i0_set Zero-sequence current target in p.u.
 */
GMP_STATIC_INLINE void ctl_set_zero_inv_current(inv_zero_ctrl_t* zero, ctrl_gt i0_set)
{
    zero->i0_set = i0_set;
}

/**
 * @brief Enable zero-sequence compensation after binding both ports.
 * @param[in,out] zero Zero-sequence QPR state and background tuning buffer.
 */
GMP_STATIC_INLINE void ctl_enable_zero_inv(inv_zero_ctrl_t* zero)
{
    zero->flag_enable = 1;
}

/**
 * @brief Inhibit the QPR output. The next step also zeros the bound voltage sink.
 * @param[in,out] zero Zero-sequence QPR state and background tuning buffer.
 */
GMP_STATIC_INLINE void ctl_disable_zero_inv(inv_zero_ctrl_t* zero)
{
    zero->flag_enable = 0;
}

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_DP_INV_ZERO_CTRL_H_
