/**
 * @file ctl_slope_limiter.c
 * @brief Slope limiter implementation.
 */

#include <ctl/math_block/gmp_math.h>

#include <math.h>

//////////////////////////////////////////////////////////////////////////
// Slope Limiter

#include <ctl/component/intrinsic/basic/slope_limiter.h>

void ctl_init_slope_limiter(ctl_slope_limiter_t* obj, parameter_gt slope_max, parameter_gt slope_min, parameter_gt fs)
{
    // Error prevention engineering
    gmp_ctl_assert(slope_min < slope_max);
    gmp_ctl_assert(fs > 0.0f);

    obj->slope_min = real2ctrl(slope_min / fs);
    obj->slope_max = real2ctrl(slope_max / fs);

    obj->out = CTL_CTRL_CONST_ZERO;
}
