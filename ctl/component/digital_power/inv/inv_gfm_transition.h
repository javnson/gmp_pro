/**
 * @file inv_gfm_transition.h
 * @brief PLL-to-forming angle tracking and command blending.
 */

#ifndef _FILE_DP_INV_GFM_TRANSITION_H_
#define _FILE_DP_INV_GFM_TRANSITION_H_

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/basic/saturation.h>
#include <ctl/math_block/coordinate/coordinate.h>

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief Angle-source state for transfer from PLL tracking to forming operation. */
typedef enum _tag_inv_gfm_transition_mode
{
    INV_GFM_TRANSITION_TRACK_PLL = 0, /**< Copy the live PLL angle and phasor. */
    INV_GFM_TRANSITION_RAMP = 1, /**< Advance the forming angle and blend the two phasors. */
    INV_GFM_TRANSITION_FORMING = 2 /**< Drive the output from the free-running angle. */
} inv_gfm_transition_mode_t;

/** @brief Runtime PLL ports, free-running angle and interpolation state. */
typedef struct _tag_inv_gfm_transition
{
    ctrl_gt* pll_angle; /**< Borrowed PLL electrical angle in turns, 1.0 == 2*pi rad. */
    ctl_vector2_t* pll_phasor; /**< Live electrical sine and cosine supplied by the PLL. */
    ctl_vector2_t phasor_gfm; /**< Sine and cosine of the free-running electrical angle. */
    ctl_vector2_t phasor_out; /**< Sine and cosine of the selected electrical angle. */
    ctrl_gt angle_gfm; /**< Forming electrical angle in turns, 1.0 == 2*pi rad. */
    ctrl_gt frequency_ref_hz; /**< Electrical frequency command in Hz. */
    ctrl_gt inv_fs; /**< Execution period in seconds. */
    ctrl_gt blend; /**< Forming weight between zero and one. */
    ctrl_gt blend_step; /**< Forming-weight increment per sample. */
    inv_gfm_transition_mode_t mode; /**< Selected angle-source state. */
} inv_gfm_transition_t;

/** @brief Timing parameters for PLL-to-forming transfer. */
typedef struct _tag_inv_gfm_transition_init
{
    parameter_gt fs; /**< Positive control execution rate in Hz. */
    parameter_gt transfer_time_s; /**< Positive transition ramp duration in seconds. */
    parameter_gt frequency_nominal_hz; /**< Nominal electrical frequency in Hz. */
} inv_gfm_transition_init_t;

/**
 * @brief Start in PLL tracking with zero forming weight and set the increment per control tick.
 * @param[in,out] transition Angle-source selector, phase accumulator and ramp state.
 * @param[in] init Control rate and nominal frequency in Hz, positive transfer duration in seconds.
 */
void ctl_init_inv_gfm_transition(inv_gfm_transition_t* transition,
                                 const inv_gfm_transition_init_t* init);

/**
 * @brief Bind coherent angle and phasor sources for tracking and ramping.
 * @param[in,out] transition Angle-source selector, phase accumulator and ramp state.
 * @param[in] pll_angle Live PLL electrical angle in turns, 1.0 == 2*pi rad.
 * @param[in] pll_phasor Live sine and cosine of the same electrical angle.
 */
GMP_STATIC_INLINE void ctl_attach_inv_gfm_transition(inv_gfm_transition_t* transition,
                                                      ctrl_gt* pll_angle,
                                                      ctl_vector2_t* pll_phasor)
{
    gmp_ctl_assert(transition);
    transition->pll_angle = pll_angle;
    transition->pll_phasor = pll_phasor;
}

/**
 * @brief Select direct PLL tracking and zero the forming weight. The next tick copies the PLL phasor.
 * @details Synchronize the two angle sources before returning to the PLL. This entry does not execute a reverse
 * ramp.
 * @param[in,out] transition Angle-source selector, phase accumulator and ramp state.
 */
GMP_STATIC_INLINE void ctl_track_pll_inv_gfm_transition(inv_gfm_transition_t* transition)
{
    transition->mode = INV_GFM_TRANSITION_TRACK_PLL;
    transition->blend = 0;
}

/**
 * @brief Capture the current PLL angle and restart the forming ramp at zero weight.
 * @details Call once after the PLL is synchronized. A repeated request captures a fresh angle and restarts the
 * ramp.
 * @param[in,out] transition Angle-source selector, phase accumulator and ramp state.
 */
GMP_STATIC_INLINE void ctl_request_forming_inv_gfm_transition(inv_gfm_transition_t* transition)
{
    gmp_ctl_assert(transition);
    gmp_ctl_assert(transition->pll_angle);
    transition->angle_gfm = *transition->pll_angle;
    transition->blend = 0;
    transition->mode = INV_GFM_TRANSITION_RAMP;
}

/**
 * @brief Test whether the weight has reached unity and the ramp is complete.
 * @param[in] transition Angle-source selector, phase accumulator and ramp state.
 * @return 1 in the forming state and 0 while tracking or ramping.
 */
GMP_STATIC_INLINE fast_gt ctl_is_forming_inv_gfm_transition(
    const inv_gfm_transition_t* transition)
{
    return transition->mode == INV_GFM_TRANSITION_FORMING;
}

/**
 * @brief Interpolate two compatible vector commands with the current weight, without advancing time.
 * @param[in] transition Angle-source selector, phase accumulator and ramp state.
 * @param[in] tracking_command Tracking-mode vector in the shared frame and p.u. base.
 * @param[in] forming_command Forming-mode vector of the same quantity, frame and p.u. base.
 * @param[out] output Blended two-axis command in the input unit.
 */
GMP_STATIC_INLINE void ctl_blend_inv_gfm_transition(
    const inv_gfm_transition_t* transition, const ctl_vector2_t* tracking_command,
    const ctl_vector2_t* forming_command, ctl_vector2_t* output)
{
    gmp_ctl_assert(transition);
    gmp_ctl_assert(tracking_command);
    gmp_ctl_assert(forming_command);
    gmp_ctl_assert(output);
    output->dat[0] =
        ctl_mul(CTL_CTRL_CONST_1 - transition->blend, tracking_command->dat[0]) +
        ctl_mul(transition->blend, forming_command->dat[0]);
    output->dat[1] =
        ctl_mul(CTL_CTRL_CONST_1 - transition->blend, tracking_command->dat[1]) +
        ctl_mul(transition->blend, forming_command->dat[1]);
}

/**
 * @brief Advance one sample at fs. Update the electrical angle, forming weight and selected phasor.
 * @details Keep both PLL ports attached in every state. The ramp increments before interpolation and the
 * resulting phasor is normalized. Avoid opposing phasors at equal weights. Call ctl_blend_inv_gfm_transition()
 * after this step to reuse its weight.
 * @param[in,out] transition Angle-source selector, phase accumulator and ramp state.
 * @param[in] frequency_ref_hz Signed electrical frequency in Hz. Its magnitude must stay below fs.
 */
GMP_STATIC_INLINE void ctl_step_inv_gfm_transition(inv_gfm_transition_t* transition,
                                                    ctrl_gt frequency_ref_hz)
{
    ctl_vector2_t blended;

    gmp_ctl_assert(transition);
    gmp_ctl_assert(transition->pll_angle);
    gmp_ctl_assert(transition->pll_phasor);
    transition->frequency_ref_hz = frequency_ref_hz;

    if (transition->mode == INV_GFM_TRANSITION_TRACK_PLL)
    {
        transition->angle_gfm = *transition->pll_angle;
        ctl_vector2_copy(&transition->phasor_gfm, transition->pll_phasor);
        ctl_vector2_copy(&transition->phasor_out, transition->pll_phasor);
        transition->blend = 0;
        return;
    }

    transition->angle_gfm += ctl_mul(frequency_ref_hz, transition->inv_fs);
    if (transition->angle_gfm >= CTL_CTRL_CONST_1)
        transition->angle_gfm -= CTL_CTRL_CONST_1;
    else if (transition->angle_gfm < 0)
        transition->angle_gfm += CTL_CTRL_CONST_1;
    ctl_set_phasor_via_angle(transition->angle_gfm, &transition->phasor_gfm);

    if (transition->mode == INV_GFM_TRANSITION_RAMP)
    {
        transition->blend =
            ctl_sat(transition->blend + transition->blend_step, CTL_CTRL_CONST_1, 0);
        blended.dat[0] =
            ctl_mul(CTL_CTRL_CONST_1 - transition->blend, transition->pll_phasor->dat[0]) +
            ctl_mul(transition->blend, transition->phasor_gfm.dat[0]);
        blended.dat[1] =
            ctl_mul(CTL_CTRL_CONST_1 - transition->blend, transition->pll_phasor->dat[1]) +
            ctl_mul(transition->blend, transition->phasor_gfm.dat[1]);
        ctl_vector2_normalize(&transition->phasor_out, &blended);

        if (transition->blend >= CTL_CTRL_CONST_1)
        {
            transition->mode = INV_GFM_TRANSITION_FORMING;
            ctl_vector2_copy(&transition->phasor_out, &transition->phasor_gfm);
        }
    }
    else
    {
        ctl_vector2_copy(&transition->phasor_out, &transition->phasor_gfm);
    }
}

#ifdef __cplusplus
}
#endif

#endif
