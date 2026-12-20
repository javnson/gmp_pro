/**
 * @file ctl_adv_lms.c
 * @brief Adv LMS implementation.
 */


#include <ctl/math_block/gmp_math.h>


//////////////////////////////////////////////////////////////////////////
// LMS filter

#include <ctl/component/intrinsic/advance/lms_filter.h>

fast_gt ctl_init_lms_filter(ctl_lms_filter_t* lms, uint32_t order, parameter_gt mu,
                            ctrl_gt* external_weights,
                            ctrl_gt* external_buffer)
{
    // Validate buffer sizes and adaptation parameters.
    gmp_ctl_assert(order > 0);
    gmp_ctl_assert(external_weights != 0);
    gmp_ctl_assert(external_buffer != 0);

    lms->order = order;
    lms->weights = external_weights;
    lms->buffer = external_buffer;

    // Convert final initialization values into the control domain.
    lms->mu = real2ctrl(mu);

    ctl_clear_lms_filter(lms);

    return 1; // Initialization succeeded.
}

void ctl_destroy_lms_filter(ctl_lms_filter_t* lms)
{
    lms->weights = 0;
    lms->buffer = 0;
    lms->order = 0;
    ctl_clear_lms_filter(lms);
}
