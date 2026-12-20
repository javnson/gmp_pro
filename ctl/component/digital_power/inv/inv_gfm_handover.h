/**
 * @file inv_gfm_handover.h
 * @brief Reference transfer between GFL and GFM controllers in a shared frame.
 * @details Pass d,q vectors in the same frame and p.u. base. Supply finite,
 * representable inputs and intermediate values. The caller owns synchronization,
 * timing, monotonic progress and output limits. Use one state per converter
 * and one capture method per transfer. See HANDOVER_CN.md for the sequence.
 */
#ifndef _FILE_DP_INV_GFM_HANDOVER_H_
#define _FILE_DP_INV_GFM_HANDOVER_H_

#include <ctl/component/intrinsic/basic/saturation.h>
#include <ctl/math_block/coordinate/coordinate.h>
#include <ctl/math_block/gmp_math.h>

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief Caller-owned state of a single voltage or current handover. */
typedef struct _tag_inv_gfm_handover
{
    ctl_vector2_t track;  /**< Tracked or latched correction in p.u. */
    ctl_vector2_t last;   /**< Previous limited command in p.u. */
    ctl_vector2_t sample; /**< Captured voltage or current in p.u. */
    fast_gt captured;     /**< 1 after capture, 0 after reset. */
} inv_gfm_handover_t;

/**
 * @brief Initialize the state before standby or reuse it after a completed transfer.
 * @param[out] s Handover state for one converter.
 * @param[in] applied Actual limited d,q reference in p.u. May point to s->last.
 * @return Nothing. Clears the capture flag, sample and correction.
 */
GMP_STATIC_INLINE void ctl_reset_inv_gfm_handover(inv_gfm_handover_t* s, const ctl_vector2_t* applied)
{
    gmp_ctl_assert(s && applied);
    s->last = *applied;
    s->track.dat[0] = s->track.dat[1] = 0;
    s->sample.dat[0] = s->sample.dat[1] = 0;
    s->captured = 0;
}

/**
 * @brief Apply a reserve-angle mismatch once on the takeover edge.
 * @param[in] active Unwrapped working angle in rad or p.u. (1.0 equals 2*pi rad).
 * @param[in] mismatch Reserve minus working angle in the same unit and orientation.
 * @return Unwrapped reserve angle in the input unit.
 * @note The caller remaps local vectors if continuity in the common frame is required.
 */
GMP_STATIC_INLINE ctrl_gt ctl_takeover_inv_gfm_angle(ctrl_gt active, ctrl_gt mismatch)
{
    return active + mismatch;
}

/**
 * @brief Blend two local references each control period without storing state.
 * @param[in] from Initial d,q command in p.u.
 * @param[in] to Destination d,q command in p.u.
 * @param[in] progress Dimensionless fraction, clipped to [0, 1].
 * @param[out] out Blended d,q command in p.u. May alias either input.
 * @return Nothing. The endpoints copy the selected command exactly.
 */
GMP_STATIC_INLINE void ctl_mix_inv_gfm_reference(const ctl_vector2_t* from,
    const ctl_vector2_t* to,
    ctrl_gt progress,
    ctl_vector2_t* out)
{
    gmp_ctl_assert(from && to && out);
    if (progress <= 0)
        *out = *from;
    else if (progress >= CTL_CTRL_CONST_1)
        *out = *to;
    else
    {
        const ctrl_gt rest = CTL_CTRL_CONST_1 - progress;
        out->dat[0] = ctl_mul(rest, from->dat[0]) + ctl_mul(progress, to->dat[0]);
        out->dat[1] = ctl_mul(rest, from->dat[1]) + ctl_mul(progress, to->dat[1]);
    }
}

/**
 * @brief Update the standby correction once per control period after limiting.
 * @param[in,out] s Reset state before the transfer starts.
 * @param[in] applied Working command in p.u. after limiting.
 * @param[in] standby Uncorrected standby command in p.u.
 * @param[in] gain Dimensionless per-sample gain in [0, 1]. Use 0 for latching.
 * @return Nothing. Stores the applied command and updates the correction.
 * @pre Stop tracking on the trigger sample and use ctl_release_inv_gfm_reference().
 */
GMP_STATIC_INLINE void ctl_track_inv_gfm_reference(inv_gfm_handover_t* s,
    const ctl_vector2_t* applied,
    const ctl_vector2_t* standby,
    ctrl_gt gain)
{
    gmp_ctl_assert(s && applied && standby);
    gmp_ctl_assert(gain >= 0 && gain <= CTL_CTRL_CONST_1);
    s->last = *applied;
    if (gain > 0)
    {
        int j;
        for (j = 0; j < 2; ++j)
            s->track.dat[j] += ctl_mul(gain, applied->dat[j] - standby->dat[j] - s->track.dat[j]);
    }
}

/**
 * @brief Capture a measurement once and blend it toward a live target every sample.
 * @param[in,out] s Reset state reserved for matching during this transfer.
 * @param[in] measured Local voltage or current in p.u. Captured on the trigger sample.
 * @param[in] target Live target in p.u. of the same physical quantity.
 * @param[in] progress Dimensionless fraction from 0 at the trigger to 1 at completion.
 * @param[out] out Matched d,q command in p.u. before external limiting.
 * @return Nothing. The original measurement remains latched until reset.
 */
GMP_STATIC_INLINE void ctl_match_inv_gfm_reference(inv_gfm_handover_t* s,
    const ctl_vector2_t* measured,
    const ctl_vector2_t* target,
    ctrl_gt progress,
    ctl_vector2_t* out)
{
    gmp_ctl_assert(s && measured && target && out);
    if (!s->captured)
    {
        s->sample = *measured;
        s->captured = 1;
    }
    ctl_mix_inv_gfm_reference(&s->sample, target, progress, out);
}

/**
 * @brief Release a tracked or latched correction each sample from the trigger onward.
 * @param[in,out] s State holding the last applied command and standby correction.
 * @param[in] target Live destination command in p.u.
 * @param[in] progress Dimensionless fraction from 0 to 1 in either transfer direction.
 * @param[in] latch Keep constant throughout the transfer. Use 1 for latching, 0 for tracking.
 * @param[out] out Corrected d,q command in p.u. before external limiting.
 * @return Nothing. At progress 1 the output equals the live target exactly.
 * @pre Start at progress 0. Do not interleave tracking, matching or reset until complete.
 */
GMP_STATIC_INLINE void ctl_release_inv_gfm_reference(inv_gfm_handover_t* s,
    const ctl_vector2_t* target,
    ctrl_gt progress,
    fast_gt latch,
    ctl_vector2_t* out)
{
    gmp_ctl_assert(s && target && out);
    if (!s->captured)
    {
        if (latch)
        {
            s->track.dat[0] = s->last.dat[0] - target->dat[0];
            s->track.dat[1] = s->last.dat[1] - target->dat[1];
        }
        s->captured = 1;
    }
    if (progress >= CTL_CTRL_CONST_1)
        *out = *target;
    else if (progress <= 0 && latch)
        *out = s->last;
    else
    {
        const ctrl_gt fraction = ctl_sat(progress, CTL_CTRL_CONST_1, 0);
        const ctrl_gt rest = CTL_CTRL_CONST_1 - fraction;
        out->dat[0] = target->dat[0] + ctl_mul(rest, s->track.dat[0]);
        out->dat[1] = target->dat[1] + ctl_mul(rest, s->track.dat[1]);
    }
}

#ifdef __cplusplus
}
#endif
#endif
