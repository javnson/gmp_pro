/**
 * @file inv_gfm_handover.h
 * @brief Reference transfer between GFL and GFM controllers in a shared frame.
 *
 * All commands and errors are vectors in the same local dq frame. The host
 * supplies both controller candidates and the progress of a ONE WAY move.
 * Clock, SCR estimator, PLL, VSM, inner PI and final limiter stay with the
 * caller. No allocation, static state, or dependency on a particular plant.
 * See HANDOVER_CN.md for the source equations and adaptation boundaries.
 */
#ifndef _FILE_DP_INV_GFM_HANDOVER_H_
#define _FILE_DP_INV_GFM_HANDOVER_H_

#include <ctl/math_block/gmp_math.h>
#include <ctl/math_block/coordinate/coordinate.h>
#include <ctl/component/intrinsic/basic/saturation.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct _tag_inv_gfm_handover
{
    ctl_vector2_t track;     /**< Standby tracking integrator or latched correction. */
    ctl_vector2_t last;      /**< Previously applied (limited) reference. */
    ctl_vector2_t sample;    /**< Matched voltage / current at the event. */
    fast_gt captured;        /**< Capture on the first active sample only. */
} inv_gfm_handover_t;

/** Reset at initialization or after completing a handover. Seed with actual output. */
GMP_STATIC_INLINE void ctl_reset_inv_gfm_handover(inv_gfm_handover_t* s, const ctl_vector2_t* applied)
{
    gmp_ctl_assert(s && applied);
    s->last = *applied;
    s->track.dat[0] = s->track.dat[1] = 0;
    s->sample.dat[0] = s->sample.dat[1] = 0;
    s->captured = 0;
}

/** Once per event, accept an independent reserve angle minus active angle.
 * Keep both commanded and physical angles unwrapped. For latch transfer,
 * a continuous local command may still rotate in the common frame.
 */
GMP_STATIC_INLINE ctrl_gt ctl_takeover_inv_gfm_angle(ctrl_gt active, ctrl_gt mismatch)
{
    return active + mismatch;
}

/** Local-frame command blending, including hybrid current references (D5, Eq. 14).
 *  Return exact source values at endpoints, independently of rounding in the interior.
 */
GMP_STATIC_INLINE void ctl_mix_inv_gfm_reference(const ctl_vector2_t* from, const ctl_vector2_t* to,
                                                  ctrl_gt progress, ctl_vector2_t* out)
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

/** Track the applied command in standby (A4, unity-feedback integral adaptation).
 *  Call after current limiting on each sample BEFORE the transfer. Use gain in [0,1].
 *  A zero gain stores only the last applied value for the latch method.
 */
GMP_STATIC_INLINE void ctl_track_inv_gfm_reference(inv_gfm_handover_t* s, const ctl_vector2_t* applied,
                                                    const ctl_vector2_t* standby, ctrl_gt gain)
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

/** Release a captured voltage or current target into the live reference (A5 adaptation).
 *  Call from the trigger sample, with progress=0 on that sample. */
GMP_STATIC_INLINE void ctl_match_inv_gfm_reference(inv_gfm_handover_t* s, const ctl_vector2_t* measured,
                                                    const ctl_vector2_t* target, ctrl_gt progress,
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

/** Release either the standby correction or a freshly latched command mismatch.
 *  Set latch=1 for the D7 adaptation, 0 for the A4 adaptation. The target is live.
 *  The external progress is zero at the event in BOTH directions.
 */
GMP_STATIC_INLINE void ctl_release_inv_gfm_reference(inv_gfm_handover_t* s, const ctl_vector2_t* target,
                                                      ctrl_gt progress, fast_gt latch, ctl_vector2_t* out)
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
        const ctrl_gt rest = CTL_CTRL_CONST_1 - ctl_sat(progress, CTL_CTRL_CONST_1, 0);
        out->dat[0] = target->dat[0] + ctl_mul(rest, s->track.dat[0]);
        out->dat[1] = target->dat[1] + ctl_mul(rest, s->track.dat[1]);
    }
}

#ifdef __cplusplus
}
#endif
#endif
