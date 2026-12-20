/**
 * @file sinc_interpolator.h
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Provides a high-quality fractional delay filter using Windowed-Sinc interpolation.
 * @version 1.0
 * @date 2025-08-09
 *
 * @copyright Copyright GMP(c) 2024
 *
 */

#ifndef _SINC_INTERPOLATOR_H_
#define _SINC_INTERPOLATOR_H_

#include <ctl/math_block/gmp_math.h>

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/**
 * @defgroup sinc_interpolator Sinc Interpolator
 * @brief A high-quality resampling and fractional delay module.
 * @details This file implements a Sinc interpolator, which is theoretically the
 * ideal method for reconstructing a band-limited signal between its discrete samples.
 * To make it practical, this implementation uses a finite-length, windowed version
 * of the Sinc function (specifically, a Blackman window) to create an FIR filter.
 * The filter coefficients are pre-calculated and stored in a look-up table to
 * achieve high performance on embedded systems. This module is ideal for high-precision
 * resampling and fractional delay applications.
 * reference: https://zhuanlan.zhihu.com/p/453094282
 * @{
 */

/*---------------------------------------------------------------------------*/
/* Windowed-Sinc Interpolator                                                */
/*---------------------------------------------------------------------------*/

/**
 * @brief Data structure for the Sinc interpolator.
 */
typedef struct _tag_sinc_interpolator_t
{
    ctrl_gt* buffer;     //!< Pointer to externally allocated circular buffer (size: num_taps).
    ctrl_gt* sinc_table; //!< Pointer to externally allocated 1D flattened table (size: table_size * num_taps).

    uint32_t num_taps;     //!< Length of the FIR filter (number of taps).
    uint32_t table_size;   //!< Number of fractional delay intervals in the table.
    uint32_t buffer_index; //!< Current index for the circular buffer.
    ctrl_gt output;        //!< The latest interpolated output.
} ctl_sinc_interpolator_t;

/**
 * @brief Initializes the Sinc interpolator.
 * @details This function allocates memory and pre-calculates the entire windowed-sinc
 * coefficient table. The user is responsible for calling ctl_destroy_sinc_interpolator
 * to free this memory.
 * @param[out] sinc Pointer to the Sinc interpolator instance.
 * @param[in] num_taps The number of filter taps (e.g., 32, 64). Higher order gives better quality but requires more memory and CPU.
 * @param[in] table_size The resolution of the fractional delay (e.g., 256). Higher resolution gives smoother interpolation.
 * @param[in,out] external_buffer Caller-owned array that stores the sample history.
 * @param[in] external_sinc_table Caller-owned table of interpolation weights.
 * @return fast_gt Returns 1 on success, 0 on failure (memory allocation).
 */
fast_gt ctl_init_sinc_interpolator(ctl_sinc_interpolator_t* sinc, uint32_t num_taps, uint32_t table_size,
                                   ctrl_gt* external_buffer,
                                   ctrl_gt* external_sinc_table);


/**
 * @brief Clears the internal data buffer of the interpolator.
 * @param[out] sinc Pointer to the Sinc interpolator instance.
 */
GMP_STATIC_INLINE void ctl_clear_sinc_interpolator(ctl_sinc_interpolator_t* sinc)
{
    sinc->buffer_index = 0;
    sinc->output = CTL_CTRL_CONST_ZERO;
    uint32_t i;

    if (sinc->buffer != 0)
    {
        for (i = 0; i < sinc->num_taps; i++)
        {
            sinc->buffer[i] = CTL_CTRL_CONST_ZERO;
        }
    }
}

/**
 * @brief Executes one step of the Sinc interpolation.
 * @param[in,out] sinc Pointer to the Sinc interpolator instance.
 * @param[in] input The new input sample, x(n).
 * @param[in] fractional_delay The desired fractional delay (0.0 to 1.0) to interpolate at.
 * @return ctrl_gt The interpolated output value.
 */
GMP_STATIC_INLINE ctrl_gt ctl_step_sinc_interpolator(ctl_sinc_interpolator_t* sinc, ctrl_gt input,
                                                     ctrl_gt fractional_delay)
{
    uint32_t i;

    // 1. Update the Circular Buffer
    sinc->buffer[sinc->buffer_index] = input;

    // Clamp in the control domain before mapping the fraction to a table index.
    ctrl_gt bounded_delay = ctl_sat(fractional_delay, CTL_CTRL_CONST_1, CTL_CTRL_CONST_ZERO);
    uint32_t table_index = ctrl_fraction_to_index(bounded_delay, sinc->table_size);
    if (table_index >= sinc->table_size)
    {
        table_index = sinc->table_size - 1;
    }

    // Locate the selected FIR kernel in the flattened coefficient table.
    ctrl_gt* kernel = &sinc->sinc_table[table_index * sinc->num_taps];

    // Perform the convolution entirely in the ctrl_gt domain.
    sinc->output = CTL_CTRL_CONST_ZERO;
    uint32_t j = sinc->buffer_index;

    for (i = 0; i < sinc->num_taps; i++)
    {
        sinc->output += ctl_mul(kernel[i], sinc->buffer[j]);
        if (j == 0)
        {
            j = sinc->num_taps - 1;
        }
        else
        {
            j--;
        }
    }

    // 4. Advance buffer index
    sinc->buffer_index++;
    if (sinc->buffer_index >= sinc->num_taps)
    {
        sinc->buffer_index = 0;
    }

    return sinc->output;
}

/**
 * @}
 */ // end of sinc_interpolator group

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _SINC_INTERPOLATOR_H_
