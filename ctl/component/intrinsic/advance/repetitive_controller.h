/**
 * @file repetitive_controller.h
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Provides a discrete Repetitive Controller (RC) core module.
 * @version 1.0
 * @date 2025-08-07
 *
 * @copyright Copyright GMP(c) 2024
 *
 */

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/discrete/biquad_filter.h>

#ifndef _REPETITIVE_CONTROLLER_H_
#define _REPETITIVE_CONTROLLER_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/*---------------------------------------------------------------------------*/
/* Constant-Q Repetitive Controller (RC) Core Generator                      */
/*---------------------------------------------------------------------------*/

/**
 * @brief Data structure for the Constant-Q Repetitive Controller core.
 * @details A simplified version of FDRC where the Q(z) filter is replaced
 * by a constant attenuation scalar (q_gain < 1.0).
 */
typedef struct _tag_repetitive_controller_t
{
    ctrl_gt* buffer;          //!< Circular buffer to store past outputs (the delay line).
    uint32_t buffer_capacity; //!< Total capacity of the allocated buffer array.
    uint32_t buffer_index;    //!< Current write index for the circular buffer.

    int32_t phase_lead_k; //!< Phase lead steps to compensate for plant delay.
    ctrl_gt q_gain;       //!< Constant Q factor (e.g., 0.95) for robustness.
    ctrl_gt k_rc;         //!< Learning gain of the RC.

    parameter_gt fs;          //!< Controller frequency, Hz
    parameter_gt f_min_rated; //!< Rated minimum frequency, Hz
    parameter_gt tracked_freq; //!< Tracked frequency.
    uint32_t delay_integer; //!< Delay integer.
    ctrl_gt delay_fraction; //!< Delay fraction.

    // Output Limits
    ctrl_gt out_max; //!< Maximum output limit for anti-windup.
    ctrl_gt out_min; //!< Minimum output limit for anti-windup.

    ctrl_gt output; //!< The last calculated controller output.

    // Control Flags
    fast_gt flag_enable_rc_integrating; //!< Flag to enable/disable integrating new errors.
} ctl_rc_t;

/*---------------------------------------------------------------------------*/
/* Inline Helper Functions                                                   */
/*---------------------------------------------------------------------------*/

#ifndef CTL_RC_CALC_MIN_CAPACITY
/**
 * @brief Size the repetitive-control delay line with a ten-sample indexing margin.
 * @param[in] fs Control update rate in Hz.
 * @param[in] f_min Minimum tracked fundamental frequency in Hz, strictly positive.
 * @return Whole samples in the longest period plus ten extra elements.
 */
#define CTL_RC_CALC_MIN_CAPACITY(fs, f_min) ((uint32_t)((fs) / (f_min)) + 10U)
#endif // CTL_RC_CALC_MIN_CAPACITY

/**
 * @brief Fast circular buffer index wrapping for ctl_rc_t.
 * @param[in] index Zero-based element index.
 * @param[in] capacity Storage capacity in sample elements.
 * @return Ctl repetitive controller wrap index result.
 */
GMP_STATIC_INLINE uint32_t _ctl_rc_wrap_index(int32_t index, uint32_t capacity)
{
    if (index < 0)
    {
        return (uint32_t)(index + (int32_t)capacity);
    }
    else if ((uint32_t)index >= capacity)
    {
        return (uint32_t)(index - (int32_t)capacity);
    }
    return (uint32_t)index;
}

/*---------------------------------------------------------------------------*/
/* Function Prototypes and Inline Implementations                            */
/*---------------------------------------------------------------------------*/

/**
 * @brief Initializes the Constant-Q Repetitive Controller instance.
 * @param[out] obj Pointer to the RC controller instance.
 * @param[in] buffer Pointer to the externally allocated memory buffer.
 * @param[in] capacity Size of the provided buffer.
 * @param[in] fs Sampling frequency in Hz.
 * @param[in] f_min Minimum expected fundamental frequency in Hz.
 * @param[in] q_gain Constant Q attenuation factor (typically 0.90 ~ 0.99).
 * @param[in] k_rc Learning gain.
 * @param[in] phase_lead_k Phase lead step count.
 */
void ctl_init_rc(ctl_rc_t* obj, ctrl_gt* buffer, uint32_t capacity, parameter_gt fs, parameter_gt f_min,
                 parameter_gt q_gain, parameter_gt k_rc, int32_t phase_lead_k);

/**
 * @brief Clears the internal states and memory buffer of the RC.
 * @param[in,out] obj Repetitive controller instance.
 */
GMP_STATIC_INLINE void ctl_clear_rc(ctl_rc_t* obj)
{
    uint32_t i;

    obj->buffer_index = 0;
    obj->output = CTL_CTRL_CONST_ZERO;

    if (obj->buffer != NULL)
    {
        for (i = 0; i < obj->buffer_capacity; i++)
        {
            obj->buffer[i] = CTL_CTRL_CONST_ZERO;
        }
    }
}

/**
 * @brief Executes one step of the Constant-Q Repetitive Controller.
 * @param[in,out] obj Repetitive controller instance.
 * @param[in] error Signed difference between reference and feedback.
 * @return Repetitive compensation for this sample.
 */
GMP_STATIC_INLINE ctrl_gt ctl_step_rc(ctl_rc_t* obj, ctrl_gt error)
{
    int32_t n_int = (int32_t)obj->delay_integer;
    ctrl_gt d_ctrl = obj->delay_fraction;
    ctrl_gt one_minus_d = CTL_CTRL_CONST_1 - d_ctrl;

    // 2. Calculate target depth considering phase lead compensation
    int32_t target_depth = n_int - obj->phase_lead_k;

    if (target_depth < 1)
    {
        target_depth = 1;
    }
    else if ((uint32_t)target_depth >= (obj->buffer_capacity - 1U))
    {
        target_depth = (int32_t)(obj->buffer_capacity - 2U);
    }

    // 3. Address resolution
    uint32_t read_idx_1 = _ctl_rc_wrap_index((int32_t)obj->buffer_index - target_depth, obj->buffer_capacity);
    uint32_t read_idx_2 = _ctl_rc_wrap_index((int32_t)obj->buffer_index - target_depth - 1, obj->buffer_capacity);

    // 4. Fractional linear interpolation
    ctrl_gt past_error = ctl_mul(one_minus_d, obj->buffer[read_idx_1]) + ctl_mul(d_ctrl, obj->buffer[read_idx_2]);

    // 5. Constant Q(z) filtering (Simple scalar multiplication)
    ctrl_gt q_out = ctl_mul(obj->q_gain, past_error);

    // 6. Output calculation and Anti-windup clamping
    ctrl_gt raw_output = ctl_mul(obj->k_rc, q_out);

    if (raw_output > obj->out_max)
    {
        obj->output = obj->out_max;
    }
    else if (raw_output < obj->out_min)
    {
        obj->output = obj->out_min;
    }
    else
    {
        obj->output = raw_output;
    }

    // 7. Buffer update logic
    if (obj->flag_enable_rc_integrating != 0)
    {
        obj->buffer[obj->buffer_index] = error + q_out;
    }
    else
    {
        obj->buffer[obj->buffer_index] = q_out;
    }

    // 8. Advance write pointer
    obj->buffer_index++;
    if (obj->buffer_index >= obj->buffer_capacity)
    {
        obj->buffer_index = 0;
    }

    return obj->output;
}

/**
 * @brief Enable the repetitive controller integrating.
 * @param[in,out] obj Repetitive controller instance.
 */
GMP_STATIC_INLINE void ctl_enable_rc_integrating(ctl_rc_t* obj)
{
    obj->flag_enable_rc_integrating = 1;
}
/**
 * @brief Disable the repetitive controller integrating.
 * @param[in,out] obj Repetitive controller instance.
 */
GMP_STATIC_INLINE void ctl_disable_rc_integrating(ctl_rc_t* obj)
{
    obj->flag_enable_rc_integrating = 0;
}
/**
 * @brief Read the repetitive controller output.
 * @param[in] obj Repetitive controller instance.
 * @return Repetitive controller output result.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_rc_output(ctl_rc_t* obj)
{
    return obj->output;
}
/**
 * @brief Set the repetitive controller saturation.
 * @param[in,out] obj Repetitive controller instance.
 * @param[in] out_min Lower clamp in output units.
 * @param[in] out_max Upper clamp in output units.
 */
GMP_STATIC_INLINE void ctl_set_rc_saturation(ctl_rc_t* obj, ctrl_gt out_min, ctrl_gt out_max)
{
    obj->out_min = out_min;
    obj->out_max = out_max;
}
/**
 * @brief Set the repetitive controller frequency.
 * @param[in,out] obj Repetitive controller instance.
 * @param[in] measured_freq Measured fundamental frequency in Hz.
 */
GMP_STATIC_INLINE void ctl_set_rc_frequency(ctl_rc_t* obj, parameter_gt measured_freq)
{
    parameter_gt n_real;
    uint32_t n_int;
    if (measured_freq < obj->f_min_rated)
        measured_freq = obj->f_min_rated;
    n_real = obj->fs / measured_freq;
    n_int = (uint32_t)n_real;
    if (n_int >= obj->buffer_capacity - 1U)
        n_int = obj->buffer_capacity - 2U;
    obj->tracked_freq = measured_freq;
    obj->delay_integer = n_int;
    obj->delay_fraction = real2ctrl(n_real - (parameter_gt)n_int);
}

/**
 * @brief Set the repetitive controller fs.
 * @param[in,out] obj Repetitive controller instance.
 * @param[in] fs Control update rate in Hz.
 */
GMP_STATIC_INLINE void ctl_set_rc_fs(ctl_rc_t* obj, parameter_gt fs)
{
    obj->fs = fs;
    ctl_set_rc_frequency(obj, obj->tracked_freq);
}


#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _REPETITIVE_CONTROLLER_H_
