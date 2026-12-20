/**
 * @file npc_modulator.h
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Three-level neutral-point-clamped PWM with current-dependent dead-time compensation.
 * @version 1.0
 * @date 2026-01-15
 *
 * @copyright Copyright GMP(c) 2025
 */

/**
 * @defgroup CTL_TP_MODULATION_API Three-Phase Modulation API
 * @{
 * @ingroup GMP_CTL_COMMON_INTERFACES
 * @brief Provides functions for generating three-phase PWM signals from voltage commands,
 * including dead-time compensation based on current direction.
 */

#ifndef _FILE_THREE_PHASE_NPC_MODULATION_H_
#define _FILE_THREE_PHASE_NPC_MODULATION_H_

#include <ctl/math_block/gmp_math.h>

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

//////////////////////////////////////////////////////////////////////////
// Type-I NPC modulator
//

// --- NPC Output Channel Mapping Macros ---
// 物理含义：0, 2, 4 对应外管(S1/S4)，1, 3, 5 对应内管(S2/S3)
// 实际上S1和S3构成互补关系，S2和S4构成互补关系。
// 假设硬件连接顺序为：A相[S1, S2], B相[S1, S2], C相[S1, S2]
// 注意：这里的定义取决于您的具体硬件和PWM分组，以下为一种常见定义
/**
 * @brief Compare array index for the outer switch pair of phase A.
 */
#define NPC_IDX_PHASE_A_OUTER 0 // Phase A outer switch, S1 or S4 according to polarity
/**
 * @brief Compare array index for the inner switch pair of phase A.
 */
#define NPC_IDX_PHASE_A_INNER 1 // Phase A inner switch pair S2 and S3
/**
 * @brief Compare array index for the outer switch pair of phase B.
 */
#define NPC_IDX_PHASE_B_OUTER 2
/**
 * @brief Compare array index for the inner switch pair of phase B.
 */
#define NPC_IDX_PHASE_B_INNER 3
/**
 * @brief Compare array index for the outer switch pair of phase C.
 */
#define NPC_IDX_PHASE_C_OUTER 4
/**
 * @brief Compare array index for the inner switch pair of phase C.
 */
#define NPC_IDX_PHASE_C_INNER 5

// 或者使用更通用的计算宏
/**
 * @brief Locate the outer switch pair for a given phase.
 * @param[in] phase Phase number, from 0 for A through 2 for C.
 * @return Zero-based index into the six PWM compare values.
 */
#define NPC_OUTER_IDX(phase) ((phase) * 2)
/**
 * @brief Locate the inner switch pair for a given phase.
 * @param[in] phase Phase number, from 0 for A through 2 for C.
 * @return Zero-based index into the six PWM compare values.
 */
#define NPC_INNER_IDX(phase) ((phase) * 2 + 1)

/**
 * @brief Neutral-point-clamped modulation inputs, state and six compare values.
 */
typedef struct _tag_npc_modulator
{
    // --- Input ---
    ctl_vector3_t vab0_out; //!< Voltage reference (-1.0 to 1.0)
    ctl_vector3_t* iuvw;    //!< Current feedback

    // --- Output Ports ---
    // [0]=A_Outer, [1]=A_Inner, [2]=B_Outer, [3]=B_Inner...
    pwm_gt pwm_out[6]; //!< Switch compare values in timer ticks.

    // --- Parameters ---
    pwm_gt pwm_full_scale;        //!< ARR (Period)
    pwm_gt pwm_max_duty_limit;    //!< Bootstrap protection: Max allowed duty cycle (e.g., ARR - MinPulse)
    pwm_gt pwm_deadband_comp_val; //!< Dead-time compensation ticks
    ctrl_gt current_deadband; //!< Zero-crossing threshold in phase-current units.
    ctrl_gt current_hysteresis_band; //!< Width of the direction hysteresis in phase-current units.

    // --- Internal State ---
    vector3_gt vabc_out; //!< Three phase modulation references in p.u.
    signed short last_current_dir[3]; //!< Last detected current direction for each phase.
    fast_gt flag_enable_deadband_compensator; //!< Nonzero to apply current-dependent dead-time compensation.
    //fast_gt flag_enable_bootstrap_protection; //!< Enable max duty limiting
} npc_modulator_t;

/**
 * @brief Clears the internal states of the modulation module.
 * @ingroup CTL_TP_MODULATION_API
 * @param[in,out] mod Pointer to the @ref npc_modulator_t structure.
 */
GMP_STATIC_INLINE void ctl_clear_npc_modulator(npc_modulator_t* mod)
{
    mod->pwm_out[NPC_IDX_PHASE_A_OUTER] = 0;
    mod->pwm_out[NPC_IDX_PHASE_A_INNER] = 0;
    mod->pwm_out[NPC_IDX_PHASE_B_OUTER] = 0;
    mod->pwm_out[NPC_IDX_PHASE_B_INNER] = 0;
    mod->pwm_out[NPC_IDX_PHASE_C_OUTER] = 0;
    mod->pwm_out[NPC_IDX_PHASE_C_INNER] = 0;

    ctl_vector3_clear(&mod->vabc_out);

    mod->last_current_dir[phase_A] = 0;
    mod->last_current_dir[phase_B] = 0;
    mod->last_current_dir[phase_C] = 0;
}

/**
 * @brief Initializes the three-phase NPC bridge modulation module.
 * @ingroup CTL_TP_MODULATION_API
 *
 * @note Set the compensation enable flag explicitly before the first modulation step.
 * @param[in,out] mod NPC compare outputs and current-direction state to initialize.
 * @param[in] pwm_full_scale PWM counter period in timer ticks.
 * @param[in] pwm_deadband_comp_val Dead-time correction magnitude in timer ticks.
 * @param[in] iuvw Borrowed A/B/C current vector. Refresh it before each compensated PWM update.
 * @param[in] current_deadband Zero-current deadband in phase-current units.
 * @param[in] current_hysteresis Width of the direction hysteresis band in phase-current units.
 */
void ctl_init_npc_modulator(npc_modulator_t* mod, pwm_gt pwm_full_scale, pwm_gt pwm_deadband_comp_val,
                            ctl_vector3_t* iuvw, ctrl_gt current_deadband, ctrl_gt current_hysteresis);

/**
 * @brief Get the computed PWM compare value for a specific switch.
 * @param[in] mod Pointer to the modulator.
 * @param[in] phase Phase index (0=A, 1=B, 2=C).
 * @param[in] is_inner 0 for Outer Switch (S1/S4-like), 1 for Inner Switch (S2/S3-like).
 * @return The PWM compare value to be written to the register.
 */
GMP_STATIC_INLINE pwm_gt ctl_npc_get_pwm_cmp(const npc_modulator_t* mod, int phase, int is_inner)
{
    // 这里使用简单的位运算或者乘法来定位
    // 假设索引排列是: A_Out, A_In, B_Out, B_In, C_Out, C_In
    int idx = (phase << 1) + (is_inner ? 1 : 0);
    return mod->pwm_out[idx];
}

/**
 * @brief Determines the current direction zone for dead-time compensation.
 * @param[in] i_sample Current sample value (Per-Unit or Amps).
 * @param[in] deadband The inner deadband threshold (Zone 3 limit).
 * @param[in] hysteresis The hysteresis band width (Zone 4 width).
 * @param[in] last_dir Pointer to the memory of the last state (-1, 0, 1).
 * @return int The new current direction state:
 * 1 : Strong Positive (Current flows OUT)
 * -1: Strong Negative (Current flows IN)
 * 0 : Inside Deadband (Zero Crossing)
 */
GMP_STATIC_INLINE int get_current_zone(ctrl_gt i_sample, ctrl_gt deadband, ctrl_gt hysteresis, signed short* last_dir)
{
    int current_dir = *last_dir; // Default to keep history

    // Thresholds
    ctrl_gt upper_trip_point = deadband + hysteresis;
    ctrl_gt lower_trip_point = -deadband - hysteresis;
    ctrl_gt upper_reset_point = deadband;
    ctrl_gt lower_reset_point = -deadband;

    // --- ZONE 1: Strong Positive ---
    if (i_sample > upper_trip_point)
    {
        current_dir = 1;
    }
    // --- ZONE 2: Strong Negative ---
    else if (i_sample < lower_trip_point)
    {
        current_dir = -1;
    }
    // --- ZONE 3: Inside Deadband (Strict Zero) ---
    else if ((i_sample > lower_reset_point) && (i_sample < upper_reset_point))
    {
        current_dir = 0;
    }
    // --- ZONE 4: Hysteresis Area (Gray Zone) ---
    else
    {
        // Logic:
        // If we were 1, stay 1 until we drop below deadband.
        // If we were -1, stay -1 until we rise above -deadband.
        // If we were 0, stay 0 until we cross trip points (handled by Zone1/2 checks).

        // This 'else' block implicitly maintains 'last_dir' value
        // which implements the hysteresis hold.
    }

    // Update state memory
    *last_dir = (signed short)current_dir;
    return current_dir;
}

/**
 * @brief Step to execute the modulator.
 * @param[in,out] mod Pointer to the modulator.
 */
GMP_STATIC_INLINE void ctl_step_npc_modulator(npc_modulator_t* mod)
{
    gmp_ctl_assert(mod);

    int i;

    // Modulation, SPWM
    ctl_ct_iclarke(&mod->vab0_out, &mod->vabc_out);

    for (i = 0; i < 3; ++i)
    {
        // 注意，在DSP中，如果A接上桥，B接下桥，以变流器输出方向为正
        // 如果不取反输入正电压测量得到的是负电压，为了保证符号统一，需要使用负调制。
#if PWM_MODULATOR_USING_NEGATIVE_LOGIC == 1
        ctrl_gt v_ref = -mod->vabc_out.dat[i];
#else
        ctrl_gt v_ref = mod->vabc_out.dat[i];
#endif // PWM_MODULATOR_USING_NEGATIVE_LOGIC

        pwm_gt cmp_outer = 0;
        pwm_gt cmp_inner = 0;

        // -------------------------------------------------------------
        // Step 1: Base Modulation (分段映射)
        // -------------------------------------------------------------
        if (v_ref >= 0)
        {
            // --- Positive Half (P <-> O) ---
            // S1 (Outer) toggles, S2 (Inner) is ON

            // Calculate S1 Duty
            cmp_outer = pwm_mul(v_ref, mod->pwm_full_scale);

            // S2 kept ON (100%)
            cmp_inner = mod->pwm_full_scale;
        }
        else
        {
            // --- Negative Half (O <-> N) ---
            // S1 (Outer) is OFF, S2 (Inner) toggles
            // Note: S2 duty logic is inverted relative to magnitude for N generation

            // S1 kept OFF
            cmp_outer = 0;

            // Calculate S2 Duty ( 1.0 - |v_ref| )
            //ctrl_gt v_abs = ctl_abs(v_ref);
            cmp_inner = pwm_mul(CTL_CTRL_CONST_1 + v_ref, mod->pwm_full_scale);
        }

        // ============================================================
        // B. 死区补偿逻辑 (Using get_current_zone)
        // ============================================================
        if (mod->flag_enable_deadband_compensator)
        {
            // 调用封装好的函数，传入当前相电流、参数和状态记忆
            int dir = get_current_zone(mod->iuvw->dat[i], mod->current_deadband, mod->current_hysteresis_band,
                                       &mod->last_current_dir[i]);

            if (dir == 1) // Strong Positive (Out)
            {
                // Current flowing out -> Device drop reduces voltage -> Compensate by adding duty
                if (v_ref >= 0)
                    cmp_outer += mod->pwm_deadband_comp_val;
                else
                    cmp_inner += mod->pwm_deadband_comp_val;
            }
            else if (dir == -1) // Strong Negative (In)
            {
                // Current flowing in -> Device drop increases voltage -> Compensate by reducing duty
                if (v_ref >= 0)
                    cmp_outer -= mod->pwm_deadband_comp_val;
                else
                    cmp_inner -= mod->pwm_deadband_comp_val;
            }
            // dir == 0: Inside Deadband -> No compensation
        }

        // -------------------------------------------------------------
        // Step 3: Bootstrap Protection (Saturation / Max Duty Limit)
        // 这一步必须在死区补偿之后、最终赋值之前进行
        // -------------------------------------------------------------
        // if (mod->flag_enable_bootstrap_protection)
        // {
        //     // 限制 Outer 管 (S1) 的最大占空比，确保有时间充电
        //     if (cmp_outer > mod->pwm_max_duty_limit)
        //     {
        //         cmp_outer = mod->pwm_max_duty_limit;
        //     }

        //     // 限制 Inner 管 (S2) 的最大占空比
        //     // 注意：在负半周，S2 负责产生 O 状态。
        //     // 如果 S2 也是浮地驱动(取决于硬件)，也需要限制。
        //     // 通常 S2 也是需要限制的，防止 Inner 驱动过热或掉电。
        //     if (cmp_inner > mod->pwm_max_duty_limit)
        //     {
        //         cmp_inner = mod->pwm_max_duty_limit;
        //     }

        //     // 可选：最小脉宽限制 (防止窄脉冲干扰)
        //     // if (cmp_outer < MIN_PULSE) cmp_outer = 0;
        // }

        // -------------------------------------------------------------
        // Step 4: Write Output (Saturation & Assignment)
        // -------------------------------------------------------------
        // 最终的安全钳位，防止溢出 ARR
        mod->pwm_out[NPC_OUTER_IDX(i)] = pwm_sat(cmp_outer, mod->pwm_full_scale, 0);
        mod->pwm_out[NPC_INNER_IDX(i)] = pwm_sat(cmp_inner, mod->pwm_full_scale, 0);
    }
}

/**
 * @brief Step to execute the modulator.
 * @param[in,out] mod Pointer to the modulator.
 */
GMP_STATIC_INLINE void ctl_step_npc_svpwm_modulator(npc_modulator_t* mod)
{
    gmp_ctl_assert(mod);

    int i;

    // Modulation, SPWM
    //ctl_ct_iclarke(&mod->vab0_out, &mod->vabc_out);
    ctl_ct_svpwm_calc(&mod->vab0_out, &mod->vabc_out);

    for (i = 0; i < 3; ++i)
    {
#if PWM_MODULATOR_USING_NEGATIVE_LOGIC == 1
        ctrl_gt v_ref = -mod->vabc_out.dat[i];
#else
        ctrl_gt v_ref = mod->vabc_out.dat[i];
#endif // PWM_MODULATOR_USING_NEGATIVE_LOGIC

        pwm_gt cmp_outer = 0;
        pwm_gt cmp_inner = 0;

        // -------------------------------------------------------------
        // Step 1: Base Modulation (分段映射)
        // -------------------------------------------------------------
        if (v_ref >= 0)
        {
            // --- Positive Half (P <-> O) ---
            // S1 (Outer) toggles, S2 (Inner) is ON

            // Calculate S1 Duty
            cmp_outer = pwm_mul(v_ref, mod->pwm_full_scale);

            // S2 kept ON (100%)
            cmp_inner = mod->pwm_full_scale;
        }
        else
        {
            // --- Negative Half (O <-> N) ---
            // S1 (Outer) is OFF, S2 (Inner) toggles
            // Note: S2 duty logic is inverted relative to magnitude for N generation

            // S1 kept OFF
            cmp_outer = 0;

            // Calculate S2 Duty ( 1.0 - |v_ref| )
            ctrl_gt v_abs = ctl_abs(v_ref);
            cmp_inner = pwm_mul(ctl_sub(CTL_CTRL_CONST_1, v_abs), mod->pwm_full_scale);
        }

        // ============================================================
        // B. 死区补偿逻辑 (Using get_current_zone)
        // ============================================================
        if (mod->flag_enable_deadband_compensator)
        {
            // 调用封装好的函数，传入当前相电流、参数和状态记忆
            int dir = get_current_zone(mod->iuvw->dat[i], mod->current_deadband, mod->current_hysteresis_band,
                                       &mod->last_current_dir[i]);

            if (dir == 1) // Strong Positive (Out)
            {
                // Current flowing out -> Device drop reduces voltage -> Compensate by adding duty
                if (v_ref >= 0)
                    cmp_outer += mod->pwm_deadband_comp_val;
                else
                    cmp_inner += mod->pwm_deadband_comp_val;
            }
            else if (dir == -1) // Strong Negative (In)
            {
                // Current flowing in -> Device drop increases voltage -> Compensate by reducing duty
                if (v_ref >= 0)
                    cmp_outer -= mod->pwm_deadband_comp_val;
                else
                    cmp_inner -= mod->pwm_deadband_comp_val;
            }
            // dir == 0: Inside Deadband -> No compensation
        }

        // -------------------------------------------------------------
        // Step 3: Bootstrap Protection (Saturation / Max Duty Limit)
        // 这一步必须在死区补偿之后、最终赋值之前进行
        // -------------------------------------------------------------
        // if (mod->flag_enable_bootstrap_protection)
        // {
        //     // 限制 Outer 管 (S1) 的最大占空比，确保有时间充电
        //     if (cmp_outer > mod->pwm_max_duty_limit)
        //     {
        //         cmp_outer = mod->pwm_max_duty_limit;
        //     }

        //     // 限制 Inner 管 (S2) 的最大占空比
        //     // 注意：在负半周，S2 负责产生 O 状态。
        //     // 如果 S2 也是浮地驱动(取决于硬件)，也需要限制。
        //     // 通常 S2 也是需要限制的，防止 Inner 驱动过热或掉电。
        //     if (cmp_inner > mod->pwm_max_duty_limit)
        //     {
        //         cmp_inner = mod->pwm_max_duty_limit;
        //     }

        //     // 可选：最小脉宽限制 (防止窄脉冲干扰)
        //     // if (cmp_outer < MIN_PULSE) cmp_outer = 0;
        // }

        // -------------------------------------------------------------
        // Step 4: Write Output (Saturation & Assignment)
        // -------------------------------------------------------------
        // 最终的安全钳位，防止溢出 ARR
        mod->pwm_out[NPC_OUTER_IDX(i)] = pwm_sat(cmp_outer, mod->pwm_full_scale, 0);
        mod->pwm_out[NPC_INNER_IDX(i)] = pwm_sat(cmp_inner, mod->pwm_full_scale, 0);
    }
}

/**
 * @}
 */

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_THREE_PHASE_NPC_MODULATION_H_
