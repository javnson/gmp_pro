/**
 * @file mtr_protection.h
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Implements a Motor protection module.
 * + Over Voltage (ISR Protect)
 * + Under Voltage (Main Loop)
 * + Over Current (ISR Protect)
 * + Control Deviation (ISR Protect)
 * + Stall (Main Loop)
 * @version 0.2
 * @date 2026-02-06
 *
 * @copyright Copyright GMP(c) 2024
 */

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/interface/interface_base.h>
#include <ctl/component/intrinsic/basic/divider.h>

#ifndef _FILE_MTR_PROTECTION_H_
#define _FILE_MTR_PROTECTION_H_

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

// ==========================================
// Protection Error Codes (Bitmask)
// ==========================================
// Using generic uint32_t for error codes is standard and efficient.
/**
 * @brief MTR PROT NONE.
 */
#define MTR_PROT_NONE          (0x00000000)
/**
 * @brief MTR PROT OVER VOLT.
 */
#define MTR_PROT_OVER_VOLT     (0x00000001) // Bus Over Voltage
/**
 * @brief MTR PROT UNDER VOLT.
 */
#define MTR_PROT_UNDER_VOLT    (0x00000002) // Bus Under Voltage
/**
 * @brief MTR PROT OVER CURR.
 */
#define MTR_PROT_OVER_CURR     (0x00000004) // Software Over Current
/**
 * @brief MTR PROT DEVIATION.
 */
#define MTR_PROT_DEVIATION     (0x00000008) // Control Deviation (Runaway)
/**
 * @brief MTR PROT MTR OVER TEMP.
 */
#define MTR_PROT_MTR_OVER_TEMP (0x00000010) // Motor Over Temp
/**
 * @brief MTR PROT INV OVER TEMP.
 */
#define MTR_PROT_INV_OVER_TEMP (0x00000020) // Inverter Over Temp

/**
 * @brief Error Code Union
 * Allows accessing individual flags or the whole word efficiently.
 */
typedef union _tag_mtr_protect_error {
    uint32_t all; //!< All.
    struct
    {
        uint32_t over_voltage : 1; //!< Over voltage.
        uint32_t under_voltage : 1; //!< Under voltage.
        uint32_t over_current : 1; //!< Over current.
        uint32_t deviation : 1; //!< Deviation.
        uint32_t mtr_over_temp : 1; //!< Motor over temperature.
        uint32_t inv_over_temp : 1; //!< Inverter over temperature.
        uint32_t reserved : 26; //!< Reserved.
    } bit; //!< Bit.
} mtr_protect_error_t;

/**
 * @brief Motor Protection Module Structure
 */
typedef struct _tag_mtr_protect
{
    // --- 1. Input Interfaces (Bind by Pointer) ---
    // Inputs are const to prevent accidental modification
    ctrl_gt* ptr_udc;       //!< DC bus voltage (PU)
    ctl_vector2_t* ptr_idq; //!< Real Idq current (PU)
    ctl_vector2_t* ptr_ref; //!< Ref Idq current (PU)

    adc_ift* ptr_mtr_temp; //!< Motor Temp Input
    adc_ift* ptr_inv_temp; //!< Inverter Temp Input

    // --- 2. Output State ---
    mtr_protect_error_t error_code; //!< Active Faults
    mtr_protect_error_t error_mask; //!< Mask bits (1 = Disable protection)

    // --- 3. Threshold Parameters (Config) ---
    ctrl_gt limit_ov_pu;     //!< OV Limit
    ctrl_gt limit_uv_pu;     //!< UV Limit
    ctrl_gt limit_oc_sq_pu;  //!< OC Limit (Squared)
    ctrl_gt limit_dev_sq_pu; //!< Deviation Limit (Squared error vector)
    ctrl_gt limit_mtr_ot;    //!< Motor over-temperature limit in the scaled ADC domain
    ctrl_gt limit_inv_ot;    //!< Inverter over-temperature limit in the scaled ADC domain

    // --- 4. Counter Limits (Config) ---
    uint16_t limit_cnt_ov; //!< Trip qualification time in ticks for overvoltage.
    uint16_t limit_cnt_uv; //!< Trip qualification time in ticks for undervoltage.
    uint16_t limit_cnt_oc; //!< Trip qualification time in ticks for overcurrent.
    uint16_t limit_cnt_dev; //!< Trip qualification time in ticks for deviation.
    uint16_t limit_cnt_mtr_ot; //!< Trip qualification time in ticks for motor overtemperature.
    uint16_t limit_cnt_inv_ot; //!< Trip qualification time in ticks for inverter overtemperature.

    // --- 5. Internal Counters (State) ---
    uint16_t cnt_ov; //!< Consecutive fault samples for overvoltage.
    uint16_t cnt_uv; //!< Consecutive fault samples for undervoltage.
    uint16_t cnt_oc; //!< Consecutive fault samples for overcurrent.
    uint16_t cnt_dev; //!< Consecutive fault samples for deviation.
    uint16_t cnt_mtr_ot; //!< Consecutive fault samples for motor overtemperature.
    uint16_t cnt_inv_ot; //!< Consecutive fault samples for inverter overtemperature.

} ctl_mtr_protect_t;

// ==========================================
// Core Functions
// ==========================================

/**
 * @brief Clears all motor protection faults and resets error counters.
 * @details Resets the overall error code flag to none and clears individual
 * fault counters for overvoltage (ov), undervoltage (uv), overcurrent (oc),
 * current deviation (dev), motor over-temperature (mtr_ot), and inverter
 * over-temperature (inv_ot).
 * @param[in,out] prot Pointer to the motor protection controller instance.
 */
GMP_STATIC_INLINE void ctl_clear_mtr_protect(ctl_mtr_protect_t* prot)
{
    prot->error_code.all = MTR_PROT_NONE;

    prot->cnt_ov = 0;
    prot->cnt_uv = 0;
    prot->cnt_oc = 0;
    prot->cnt_dev = 0;
    prot->cnt_mtr_ot = 0;
    prot->cnt_inv_ot = 0;
}

/**
 * @brief Initializes the motor protection controller.
 * @details Sets up the internal states, default thresholds, and timer configurations
 * based on the system's execution frequency.
 * @param[out] prot Pointer to the motor protection controller instance.
 * @param[in] fs Execution frequency of the protection task/loop (Hz).
 */
void ctl_init_mtr_protect(ctl_mtr_protect_t* prot, parameter_gt fs);

/**
 * @brief Attaches observation ports (measurements and references) to the protection module.
 * @details Links external data pointers to the protection structure so it can monitor
 * system states (voltage, current, temperature) without copying data continuously.
 * @param[in,out] prot Pointer to the motor protection controller instance.
 * @param[in] u_dc Pointer to the measured DC bus voltage.
 * @param[in] i_meas Pointer to the measured current vector (e.g., alpha/beta or d/q).
 * @param[in] i_ref Pointer to the reference current vector (d/q).
 * @param[in] mtr_temp Pointer to the motor temperature ADC interface/value.
 * @param[in] inv_temp Pointer to the inverter temperature ADC interface/value.
 */
void ctl_attach_mtr_protect_port(ctl_mtr_protect_t* prot, ctrl_gt* u_dc, ctl_vector2_t* i_meas, ctl_vector2_t* i_ref,
                                 adc_ift* mtr_temp, adc_ift* inv_temp);

/**
 * @brief Sets the overvoltage (OV) protection threshold.
 * @param[in,out] prot Pointer to the motor protection controller instance.
 * @param[in] ov Overvoltage limit in per-unit (pu).
 */
GMP_STATIC_INLINE void ctl_set_mtr_protect_ov(ctl_mtr_protect_t* prot, ctrl_gt ov)
{
    prot->limit_ov_pu = ov;
}

/**
 * @brief Sets the undervoltage (UV) protection threshold.
 * @param[in,out] prot Pointer to the motor protection controller instance.
 * @param[in] uv Undervoltage limit in per-unit (pu).
 */
GMP_STATIC_INLINE void ctl_set_mtr_protect_uv(ctl_mtr_protect_t* prot, ctrl_gt uv)
{
    prot->limit_uv_pu = uv;
}

/**
 * @brief Sets the overcurrent (OC) protection threshold.
 * @details The input threshold is squared internally and stored as limit_oc_sq_pu.
 * This allows direct comparison against the squared magnitude of the current vector
 * (@f$I^2 = I_d^2 + I_q^2@f$), saving MCU execution time by avoiding square root calculations.
 * @param[in,out] prot Pointer to the motor protection controller instance.
 * @param[in] oc Overcurrent limit magnitude in per-unit (pu).
 */
GMP_STATIC_INLINE void ctl_set_mtr_protect_oc(ctl_mtr_protect_t* prot, ctrl_gt oc)
{
    prot->limit_oc_sq_pu = ctl_mul(oc, oc);
}

// ==========================================
// Helper Functions (Static Inline)
// ==========================================

/**
 * @brief Counter-based Debounce Logic
 * @param[in] condition Nonzero when the monitored condition is active.
 * @param[in,out] counter Number of consecutive samples meeting the trip condition.
 * @param[in] limit Comparison threshold in the same units as the monitored signal.
 * @return 1 if confirmed fault, 0 otherwise
 */
GMP_STATIC_INLINE fast_gt ctl_mtr_protect_debounce(fast_gt condition, uint16_t* counter, uint16_t limit)
{
    if (condition)
    {
        // Increment (Saturate at limit + 1 to prevent overflow)
        if (*counter <= limit)
            (*counter)++;
    }
    else
    {
        // Decrement
        if (*counter > 0)
            (*counter)--;
    }

    return (*counter > limit);
}

// Comparison Helpers
/**
 * @brief Test whether the sample exceeds the upper threshold.
 * @param[in] val Sample compared with the threshold.
 * @param[in] limit Comparison threshold in the same units as the monitored signal.
 * @return One when the strict comparison is true, otherwise zero.
 */
GMP_STATIC_INLINE fast_gt ctl_is_greater(ctrl_gt val, ctrl_gt limit)
{
    return val > limit;
}
/**
 * @brief Test whether the sample is below the lower threshold.
 * @param[in] val Sample compared with the threshold.
 * @param[in] limit Comparison threshold in the same units as the monitored signal.
 * @return One when the strict comparison is true, otherwise zero.
 */
GMP_STATIC_INLINE fast_gt ctl_is_less(ctrl_gt val, ctrl_gt limit)
{
    return val < limit;
}

/**
 * @brief Test the high-temperature threshold.
 * @param[in] temp Measured temperature in the configured sensor scale.
 * @param[in] limit_temp Temperature trip threshold in the same units as the measured temperature.
 * @return One when the strict comparison is true, otherwise zero.
 */
GMP_STATIC_INLINE fast_gt ctl_is_greater_ot(ctrl_gt temp, ctrl_gt limit_temp)
{
    return temp > limit_temp;
}

/**
 * @brief Test the low-temperature threshold.
 * @param[in] temp Measured temperature in the configured sensor scale.
 * @param[in] limit_temp Temperature trip threshold in the same units as the measured temperature.
 * @return One when the strict comparison is true, otherwise zero.
 */
GMP_STATIC_INLINE fast_gt ctl_is_less_ot(ctrl_gt temp, ctrl_gt limit_temp)
{
    return temp < limit_temp;
}

/**
 * @brief Set the motor protect mask.
 * @param[in,out] prot Motor protect instance.
 * @param[in] mask Bit mask selecting the monitored conditions.
 */
GMP_STATIC_INLINE void ctl_set_mtr_protect_mask(ctl_mtr_protect_t* prot, uint32_t mask)
{
    prot->error_mask.all = mask;
}

/**
 * @brief Read the motor protect mask.
 * @param[in] prot Motor protect instance.
 * @return Packed protection mask.
 */
GMP_STATIC_INLINE uint32_t ctl_get_mtr_protect_mask(ctl_mtr_protect_t *prot)
{
    return prot->error_mask.all;
}

/**
 * @brief ISR Level Protection Step
 * @param[in,out] prot Motor protect instance.
 * @return 1 if fault active, 0 if safe
 */
GMP_STATIC_INLINE fast_gt ctl_step_mtr_protect_fast(ctl_mtr_protect_t* prot)
{
    // 1. Latch Check
    if ((prot->error_code.all & (~prot->error_mask.all)) != MTR_PROT_NONE)
        return 1;

    // 2. Load Inputs
    ctrl_gt u_dc = *(prot->ptr_udc);
    ctrl_gt id = prot->ptr_idq->dat[0];
    ctrl_gt iq = prot->ptr_idq->dat[1];

    // 3. Check Over Voltage (Critical)
    // Condition: u_dc > limit
    if (ctl_mtr_protect_debounce(ctl_is_greater(u_dc, prot->limit_ov_pu), &prot->cnt_ov, prot->limit_cnt_ov))
    {
        prot->error_code.bit.over_voltage = 1;

        if (!prot->error_mask.bit.over_voltage)
        {
            return 1; // Trip if not masked
        }
    }

    // 4. Check Software Over Current
    // Condition: (id^2 + iq^2) > limit^2
    ctrl_gt i_sq = ctl_mul(id, id) + ctl_mul(iq, iq);
    if (ctl_mtr_protect_debounce(ctl_is_greater(i_sq, prot->limit_oc_sq_pu), &prot->cnt_oc, prot->limit_cnt_oc))
    {
        prot->error_code.bit.over_current = 1;

        if (!prot->error_mask.bit.over_current)
        {
            return 1;
        }
    }

    // 5. Check Control Deviation (Runaway)
    // Condition: |I_ref - I_meas|^2 > limit
    ctrl_gt id_ref = prot->ptr_ref->dat[0];
    ctrl_gt iq_ref = prot->ptr_ref->dat[1];

    ctrl_gt err_d = id_ref - id;
    ctrl_gt err_q = iq_ref - iq;
    ctrl_gt err_sq = ctl_mul(err_d, err_d) + ctl_mul(err_q, err_q);

    if (ctl_mtr_protect_debounce(ctl_is_greater(err_sq, prot->limit_dev_sq_pu), &prot->cnt_dev, prot->limit_cnt_dev))
    {
        prot->error_code.bit.deviation = 1;

        if (!prot->error_mask.bit.deviation)
        {
            return 1;
        }
    }

    return 0; // Safe
}

/**
 * @brief Main Loop Protection Dispatch.
 * This calling frequency of this function should be less than 1kHz.
 * @param[in,out] prot Motor protect instance.
 * @return 1 if fault active, 0 if safe
 */
fast_gt ctl_dispatch_mtr_protect_slow(ctl_mtr_protect_t* prot);


#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_MTR_PROTECTION_H_
