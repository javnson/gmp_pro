/**
 * @file fir_filter.h
 * @brief Float FIR filter with caller-owned storage and no allocation.
 * @details Uses the same tap order as ctl/component/intrinsic/discrete/fir_filter.h.
 */
#pragma once

#include "../../detail/control_math.h"

/** @brief State of a single direct-form FIR stream. */
typedef struct
{
    uint32_t order;        /**< Number of coefficients and active history slots. */
    const float* coeffs;   /**< Tap coefficients, most recent sample first. */
    float* buffer;         /**< Circular input history. */
    uint32_t buffer_index; /**< Next input slot. */
    float output;          /**< Output of the most recent update. */
} ctl_fir_filter_t;

/**
 * @brief Reset history while preserving the storage bindings and coefficients.
 * @param[in,out] fir Initialized filter.
 */
static inline void ctl_clear_fir_filter(ctl_fir_filter_t* fir)
{
    for (uint32_t k = 0; k < fir->order; ++k)
        fir->buffer[k] = 0.0f;
    fir->buffer_index = 0;
    fir->output = 0.0f;
}

/**
 * @brief Attach the supplied history and reset the filter.
 * @param[out] fir Filter to initialize. Invalid arguments leave it unchanged.
 * @param[in] order Positive tap count.
 * @param[in] coeffs Array of at least order coefficients, kept alive by the caller.
 * @param[in,out] workspace Writable history owned by this filter. The active slots must not overlap coeffs.
 * @param[in] capacity Number of float elements available in workspace.
 * @return One on success or zero on an invalid argument or insufficient capacity.
 */
static inline fast_gt ctl_init_fir_filter(ctl_fir_filter_t* fir,
    uint32_t order,
    const float* coeffs,
    float* workspace,
    uint32_t capacity)
{
    if (!fir || !coeffs || !workspace || order == 0 || order > capacity)
        return 0;
    /* Equality is defined across unrelated arrays. Check both starts before clearing any history. */
    for (uint32_t k = 0; k < order; ++k)
        if (workspace + k == coeffs || coeffs + k == workspace)
            return 0;
    fir->order = order;
    fir->coeffs = coeffs;
    fir->buffer = workspace;
    ctl_clear_fir_filter(fir);
    return 1;
}

/**
 * @brief Convolve the current and previous samples with the registered taps.
 * @param[in,out] fir Initialized filter.
 * @param[in] input New sample.
 * @return Filtered sample, also stored in the output field.
 */
static inline float ctl_step_fir_filter(ctl_fir_filter_t* fir, float input)
{
    uint32_t slot = fir->buffer_index;
    fir->buffer[slot] = input;
    fir->output = 0.0f;
    for (uint32_t k = 0; k < fir->order; ++k)
    {
        fir->output += fir->coeffs[k] * fir->buffer[slot];
        slot = slot == 0 ? fir->order - 1 : slot - 1;
    }
    if (++fir->buffer_index == fir->order)
        fir->buffer_index = 0;
    return fir->output;
}
