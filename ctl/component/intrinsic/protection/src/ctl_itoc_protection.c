/**
 * @file ctl_itoc_protection.c
 * @brief Itoc protection implementation.
 */

#include <ctl/math_block/gmp_math.h>

//////////////////////////////////////////////////////////////////////////
// ITOC protection
#include <ctl/component/intrinsic/protection/itoc_protection.h>

void ctl_init_trip_protector(ctl_trip_protector_t* prot, const ctrl_gt* source, parameter_gt level_ltd,
                             parameter_gt delay_ltd_ms, parameter_gt level_std, parameter_gt delay_std_ms,
                             parameter_gt level_inst, parameter_gt fs)
{
    gmp_ctl_assert(fs > 0.0f); // 防呆保护

    prot->source = source;

    // Set trip levels
    prot->level_ltd = real2ctrl(level_ltd);
    prot->level_std = real2ctrl(level_std);
    prot->level_inst = real2ctrl(level_inst);

    // Convert delay times from milliseconds to sample counts
    prot->delay_ltd_samples = (uint32_t)(delay_ltd_ms * fs / 1000.0f);
    prot->delay_std_samples = (uint32_t)(delay_std_ms * fs / 1000.0f);

    // Clear initial states
    ctl_clear_trip_protector_fault(prot);
}
