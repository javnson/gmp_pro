/**
 * @file pmsm_offline_id_sm.h
 * @brief PMSM offline id sm control interface.
 */


#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/basic/state_sequencer.h>

#include <ctl/component/dsa/dsa_scope.h>

#include <ctl/component/motor_control/basic/mtr_protection.h>
#include <ctl/component/motor_control/basic/vf_generator.h>
#include <ctl/component/motor_control/current_loop/foc_core.h>
#include <ctl/component/motor_control/interface/encoder.h>
#include <ctl/component/motor_control/interface/encoder_switcher.h>
#include <ctl/component/motor_control/observer/pmsm_esmo.h>

#include <ctl/component/motor_control/consultant/mech_consultant.h>
#include <ctl/component/motor_control/consultant/pmsm_consultant.h>
#include <ctl/component/motor_control/consultant/pu_consultant.h>

#ifndef _FILE_PMSM_OFFLINE_ID_SM_H_
#define _FILE_PMSM_OFFLINE_ID_SM_H_

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

// ============================================================================

/**
 * @brief State enumeration for the Stator Resistance (Rs) & Dead-Time (DT) sub-state machine.
 * @details This state machine executes a nested loop sequence to identify Rs and Vcomp:
 * Outer Loop: 6 electrical rotor positions (Angles).
 * Inner Loop: N discrete current levels (Steps).
 * * Execution Flow:
 * INIT -> [Loop: Angles -> ALIGN_SETTLE -> [Loop: Steps -> STEP_DELAY -> MEASURE -> EVALUATE] ] -> CALCULATE -> COMPLETE
 */
typedef enum _tag_pmsm_offline_id_rs_dt_sm
{
    /** @brief 0: Idle / Bypassed.
     * @details PWM is off or the module is skipped. Safe state.
     */
    PMSM_ID_RSDT_DISABLED = 0,

    /** @brief 1: Initialization.
     * @details Triggers the background loop to pre-calculate tick delays and current arrays.
     * @note Debug: Resets `angle_idx` = 0, `step_idx` = 0, `tick_timer` = 0.
     */
    PMSM_ID_RSDT_INIT,

    /** @brief 2: Mechanical & Electrical Alignment.
     * @details Forces the FOC static angle to `angle_pu_array[angle_idx]` and injects maximum
     * current to pull the rotor to the target position.
     * @note Debug: `tick_timer` increments until it reaches `align_ticks` (derived from `cfg.align_time_s`).
     */
    PMSM_ID_RSDT_ALIGN_SETTLE,

    /** @brief 3: Step Current Transient Delay.
     * @details Applies the specific target current `current_step_array[step_idx]` and waits for
     * the L/R inductive transient to fully decay into a steady DC state.
     * @note Debug: `tick_timer` increments until it reaches `measure_delay_ticks` (derived from `cfg.measure_delay_s`).
     */
    PMSM_ID_RSDT_STEP_DELAY,

    /** @brief 4: Data Measurement & Accumulation.
     * @details Integrates voltage commands (`vdq_ref`) and actual currents (`idq0`) over a fixed number of ISR cycles.
     * @note Debug: `tick_timer` increments until it reaches `cfg.measure_points`.
     * Variables `sum_u` and `sum_i` will actively accumulate during this state.
     */
    PMSM_ID_RSDT_MEASURE,

    /** @brief 5: Loop Evaluation & Routing.
     * @details A 0-tick transient state. Evaluates if all steps for the current angle are done,
     * and if all 6 angles are completed.
     * @note Debug: Watch `step_idx` and `angle_idx` increment here. Routes back to `STEP_DELAY`,
     * `ALIGN_SETTLE`, or moves forward to `CALCULATE`.
     */
    PMSM_ID_RSDT_STEP_EVALUATE,

    /** @brief 6: Least-Squares Calculation.
     * @details Hands over execution to the background loop to perform linear regression on the
     * accumulated Data Analyzer points. Output is safely clamped to 0V/0A.
     * @note Debug: Watch for `rs_mean` and `vcomp_mean` to be populated in the main context.
     */
    PMSM_ID_RSDT_CALCULATE,

    /** @brief 7: Identification Complete.
     * @details Signals the master state machine that Rs and DT parameters have been successfully
     * updated in the global consultant structure. Output is disabled.
     */
    PMSM_ID_RSDT_COMPLETE,

    /** @brief 8: Fault / Exception.
     * @details Entered upon over-current, timeout, or mathematical singularities during fitting.
     * Output is immediately disabled.
     */
    PMSM_ID_RSDT_FAULT

} pmsm_offline_id_rs_dt_sm_t;

/**
 * @brief Configuration for Stator Resistance (Rs) & Dead-Time (DT) Identification.
 */
typedef struct _tag_pmsm_oid_cfg_rs_dt
{
    parameter_gt max_current_pu;  /*!< Maximum DC current to inject (e.g., 0.8pu). */
    parameter_gt min_current_pu;  /*!< Minimum DC current to inject (e.g., 0.2pu). */
    uint16_t steps;               /*!< Number of current steps between min and max (e.g., 5). */
    parameter_gt align_time_s;    /*!< Time to wait for mechanical rotor alignment (s). */
    parameter_gt measure_delay_s; /*!< Time to wait for L/R transient to decay BEFORE measuring (s). */
    uint16_t measure_points;      /*!< Number of sampling points to average per step during MEASURE state. */
} pmsm_oid_cfg_rs_dt_t;

/**
 * @brief Sub-process context for Resistance and Dead-time identification.
 */
typedef struct _tag_pmsm_offline_id_rs_dt
{
    pmsm_offline_id_rs_dt_sm_t sm; /*!< Sub-SM: Current state of Rs & DT identification. */
    pmsm_oid_cfg_rs_dt_t cfg;      /*!< Configuration specific to this module. */

    // --- Pre-calculated Context (Computed in Loop to save ISR time) ---
    uint32_t align_ticks;         /*!< ISR ticks corresponding to align_time_s. */
    uint32_t measure_delay_ticks; /*!< ISR ticks corresponding to measure_delay_s. */
    ctrl_gt step_size_pu;         /*!< Current increment per step. */
    ctrl_gt inv_measure_points;   /*!< 1.0f / measure_points, to avoid division in ISR. */
    ctrl_gt angle_pu_array[6];    /*!< Pre-calculated electrical angles. */

    // --- Runtime Context (ISR) ---
    uint16_t angle_idx;     /*!< Current electrical angle index (0 to 5). */
    ctrl_gt angle_pu;       /*!< Current active electrical angle. */
    uint16_t step_idx;      /*!< Current injected current step index. */
    ctrl_gt current_ref_pu; /*!< The active DC current reference being applied. */

    // --- Measurement Accumulators (ISR) ---
    ctrl_gt sum_u; /*!< Pure ctrl_gt voltage accumulator for max speed. */
    ctrl_gt sum_i; /*!< Pure ctrl_gt current accumulator for max speed. */

    // --- Identification Results ---
    parameter_gt rs_array[6];    /*!< Identified resistance (PU). */
    parameter_gt vcomp_array[6]; /*!< Identified dead-time voltage (PU). */
    parameter_gt rs_mean; //!< Stator resistance mean.
    parameter_gt rs_var; //!< Stator resistance var.
    parameter_gt vcomp_mean; //!< Vcomp mean.
    parameter_gt vcomp_var; //!< Vcomp var.

} pmsm_offline_id_rs_dt_t;

// ============================================================================

/**
 * @brief Sub-state machine for d-axis and q-axis Inductance (Ld, Lq) identification.
 * Execution flow: INIT -> [Loop: D-axis, Q-axis -> [Loop: N Bias Steps -> BIAS_SETTLE -> PULSE -> COOLDOWN] ] -> CALC -> COMPLETE.
 */
typedef enum _tag_pmsm_offline_id_ld_lq_sm
{
    PMSM_ID_LDQ_DISABLED = 0, /*!< 0: Disabled/Bypass. Allows the main SM to skip this step. */

    PMSM_ID_LDQ_INIT, /*!< 1: Initialize logic. Set target axis to D-axis (theta = alignment_offset).
                                            Reset step counters and clear Data Analyzer buffers. */

    PMSM_ID_LDQ_BIAS_SETTLE, /*!< 2: Apply DC Bias Current (Id_bias or Iq_bias) using PI controllers.
                                            Wait for the L/R transient to settle.
                                            If testing unsaturated L (bias=0A), just wait for I=0. */

    PMSM_ID_LDQ_PULSE_MEASURE, /*!< 3: Open-loop Voltage Pulse Injection.
                                            Suspend PI controllers. Inject a fixed voltage vector (e.g., U_test)
                                            on the active axis for a VERY SHORT duration (e.g., 500us ~ 2ms).
                                            Trigger Data Analyzer to record high-speed current slope (di/dt). */

    PMSM_ID_LDQ_COOLDOWN, /*!< 4: Flux/Energy Reset.
                                            Apply 0V (zero vector) or re-enable PI to drive current back to the
                                            bias level or 0A. Wait until current is fully discharged to prevent
                                            current runaway on the next pulse. */

    PMSM_ID_LDQ_STEP_EVALUATE, /*!< 5: Loop Controller.
                                            - If bias steps remain: Update bias current, go to BIAS_SETTLE.
                                            - If axis is D and D is done: Switch to Q-axis (theta += 90 deg),
                                              reset steps, go to BIAS_SETTLE.
                                            - If both D and Q are mapped: Go to CALCULATE. */

    PMSM_ID_LDQ_CALCULATE, /*!< 6: Trigger Math library.
                                            Calculate L = (U_ref - Rs*I - V_comp) / (di/dt) for each point.
                                            Fit the L-I saturation polynomial curves for D and Q axes. */

    PMSM_ID_LDQ_COMPLETE, /*!< 7: Update the ctl_consultant_pu_pmsm_t structure.
                                            Signal the main state machine to proceed. */

    PMSM_ID_LDQ_FAULT /*!< 8: Exception handling. Triggered by over-current during pulse,
                                            unintended rotor movement (if encoder detects delta_theta > threshold),
                                            or DA timeout. */

} pmsm_offline_id_ld_lq_sm_t;

/**
 * @brief Configuration for Inductance (Ld, Lq) Identification.
 */
typedef struct _tag_pmsm_oid_cfg_ld_lq
{
    parameter_gt pulse_voltage_pu; /*!< Voltage magnitude for the high-frequency pulse (e.g., 0.3pu). */
    parameter_gt max_bias_curr_pu; /*!< Maximum DC bias current for saturation curve (e.g., 1.0pu). */
    uint16_t bias_steps;           /*!< Number of bias current steps (e.g., 5). */
    parameter_gt align_current_pu; /*!< NEW: D-axis DC current applied during Lq measurement to lock rotor. */
    parameter_gt settle_time_s;    /*!< NEW: Time to wait for DC bias and alignment current to stabilize. */
    parameter_gt pulse_time_s;     /*!< Extremely short duration of the voltage pulse (e.g., 0.001s). */
    parameter_gt cooldown_time_s;  /*!< Time to wait for flux to reset between pulses (e.g., 0.1s). */
} pmsm_oid_cfg_ld_lq_t;

/**
 * @brief Sub-process context for Inductance (Ld, Lq) identification.
 */
typedef struct _tag_pmsm_offline_id_ldq
{
    pmsm_offline_id_ld_lq_sm_t sm; /*!< Sub-SM: Current state of Ld/Lq identification. */
    pmsm_oid_cfg_ld_lq_t cfg;      /*!< Configuration specific to this module. */

    // --- Pre-calculated Context (Computed in Loop) ---
    uint32_t settle_ticks;   /*!< ISR ticks corresponding to settle_time_s. */
    uint32_t pulse_ticks;    /*!< ISR ticks corresponding to pulse_time_s. */
    uint32_t cooldown_ticks; /*!< ISR ticks corresponding to cooldown_time_s. */
    ctrl_gt step_size_pu;    /*!< Current increment per bias step. */
    parameter_gt dt_sec;     /*!< Time step per ISR tick (1.0 / isr_freq_hz). */

    // --- Runtime Context (Managed by Loop, consumed by ISR) ---
    uint16_t bias_step_idx;      /*!< Current bias current step index. */
    fast_gt is_measuring_q_axis; /*!< Flag: 0 for D-axis measurement, 1 for Q-axis. */
    ctrl_gt bias_curr_ref_pu;    /*!< The active DC bias current being applied. */

    // --- PI Output Freeze Variables (For Incremental Delta Computation) ---
    ctrl_gt frozen_vd_pu;  /*!< Steady-state Vd before pulse. */
    ctrl_gt frozen_vq_pu;  /*!< Steady-state Vq before pulse. */
    ctrl_gt frozen_id_pu;  /*!< Steady-state Id before pulse (I_0). */
    ctrl_gt frozen_iq_pu;  /*!< Steady-state Iq before pulse (I_0). */
    ctrl_gt frozen_udc_pu; /*!< Steady-state Vdc at pulse (I_0). */

    // --- Identification Results (The "Inductance Curves") ---
    parameter_gt ld_array[16]; /*!< Identified Ld (PU) for each bias step. */
    parameter_gt lq_array[16]; /*!< Identified Lq (PU) for each bias step. */

} pmsm_offline_id_ldq_t;

// ============================================================================

/**
 * @brief State enumeration for the PM Flux Linkage (Psi_m) sub-state machine.
 * @details This state machine executes a step-wise speed profile in I/F mode:
 * Execution Flow:
 * INIT -> [Loop: Steps -> RAMP_SPEED -> SETTLE -> MEASURE -> EVALUATE] -> RAMP_STOP -> CALCULATE -> COMPLETE
 */
typedef enum _tag_pmsm_offline_id_flux_sm
{
    /** @brief 0: Disabled/Bypass. Safe state. */
    PMSM_ID_FLUX_DISABLED = 0,

    /** @brief 1: Initialization.
     * @details Pre-calculates step sizes and timing ticks in the background loop.
     * @note Debug: Resets `step_idx` = 0, `is_first_entry` = 1.
     */
    PMSM_ID_FLUX_INIT,

    /** @brief 2: Speed Trajectory Generator.
     * @details Sets the target speed for the V/F generator and waits for the ramp to finish.
     * @note Debug: Watch `ctx->vf_gen.current_freq_pu` approach `target_w_pu`.
     */
    PMSM_ID_FLUX_RAMP_SPEED,

    /** @brief 3: Mechanical Stabilization.
     * @details Waits for the "spring-pendulum" oscillation of the rotor to dampen.
     * @note Debug: `tick_timer` increments until `settle_ticks`.
     */
    PMSM_ID_FLUX_SETTLE,

    /** @brief 4: Data Collection.
     * @details Accumulates Ud, Uq, Id, Iq, and W_ref over a fixed number of ISR ticks.
     * @note Debug: `tick_timer` increments until `cfg.measure_points`.
     */
    PMSM_ID_FLUX_MEASURE,

    /** @brief 5: Loop Controller.
     * @details Evaluates if all speed steps are completed to route to STOP or next SPEED.
     */
    PMSM_ID_FLUX_STEP_EVALUATE,

    /** @brief 6: Safe Shutdown.
     * @details Ramps the speed down to 0 smoothly to avoid regenerative over-voltage.
     */
    PMSM_ID_FLUX_RAMP_STOP,

    /** @brief 7: Mathematical Fitting.
     * @details Hands over to the background loop. Calculates |E| and uses Data Analyzer to find Psi_m.
     */
    PMSM_ID_FLUX_CALCULATE,

    /** @brief 8: Update ctl_consultant_pu_pmsm_t structure. Signal Main SM. */
    PMSM_ID_FLUX_COMPLETE,

    /** @brief 9: Exception handling. (Over-current, Loss of Sync, OVP). */
    PMSM_ID_FLUX_FAULT

} pmsm_offline_id_flux_sm_t;

/**
 * @brief Configuration for Flux Linkage (Psi_m) Identification.
 */
typedef struct _tag_pmsm_oid_cfg_flux
{
    parameter_gt min_target_speed_pu; /*!< Minimum speed for measurement (e.g., 0.15pu). */
    parameter_gt max_target_speed_pu; /*!< Maximum speed for measurement (e.g., 0.35pu). */
    uint16_t steps;                   /*!< Number of speed steps (e.g., 5). */
    parameter_gt if_current_pu;       /*!< Constant dragging current magnitude (e.g., 0.2pu). */
    parameter_gt settle_time_s;       /*!< Time to wait for rotor oscillation to dampen (s). */
    uint16_t measure_points;          /*!< Number of sampling points to average per step. */
} pmsm_oid_cfg_flux_t;

/**
 * @brief Sub-process context for Flux Linkage (Psi_m) identification.
 */
typedef struct _tag_pmsm_offline_id_flux
{
    pmsm_offline_id_flux_sm_t sm; /*!< Sub-SM: Current state of Flux identification. */
    pmsm_oid_cfg_flux_t cfg;      /*!< Configuration specific to this module. */

    // --- Pre-calculated Context (Computed in Loop to save ISR time) ---
    uint32_t settle_ticks;      /*!< ISR ticks corresponding to settle_time_s. */
    ctrl_gt step_size_pu;       /*!< Speed increment per step. */
    ctrl_gt inv_measure_points; /*!< 1.0f / measure_points, to avoid division in ISR. */

    // --- Runtime Context (Managed by Loop, consumed by ISR) ---
    uint16_t step_idx;   /*!< Current speed step index. */
    ctrl_gt target_w_pu; /*!< Target speed for the current ramp. */

    // --- Measurement Accumulators (Pure ctrl_gt for ISR speed) ---
    ctrl_gt sum_ud; /*!< D-axis voltage accumulator. */
    ctrl_gt sum_uq; /*!< Q-axis voltage accumulator. */
    ctrl_gt sum_id; /*!< D-axis current accumulator. */
    ctrl_gt sum_iq; /*!< Q-axis current accumulator. */
    ctrl_gt sum_w;  /*!< Speed accumulator. */

} pmsm_offline_id_flux_t;

// ============================================================================

#ifndef PMSM_ID_ENCODER_MAX_ANCHORS
/**
 * @brief PMSM ID ENCODER MAX ANCHORS.
 */
#define PMSM_ID_ENCODER_MAX_ANCHORS (32U)
#endif

/** @brief Encoder calibration sub-state machine. */
typedef enum _tag_pmsm_offline_id_encoder_sm
{
    PMSM_ID_ENCODER_DISABLED = 0, //!< PMSM ID ENCODER DISABLED.
    PMSM_ID_ENCODER_INIT, //!< PMSM ID ENCODER INIT.
    PMSM_ID_ENCODER_NOISE_CHECK, //!< PMSM ID ENCODER NOISE CHECK.
    PMSM_ID_ENCODER_ALIGN_ZERO, //!< PMSM ID ENCODER ALIGN ZERO.
    PMSM_ID_ENCODER_SWEEP, //!< PMSM ID ENCODER SWEEP.
    PMSM_ID_ENCODER_ANCHOR_SETTLE, //!< PMSM ID ENCODER ANCHOR SETTLE.
    PMSM_ID_ENCODER_CALCULATE, //!< PMSM ID ENCODER CALCULATE.
    PMSM_ID_ENCODER_COMPLETE, //!< PMSM ID ENCODER COMPLETE.
    PMSM_ID_ENCODER_FAULT //!< PMSM ID ENCODER FAULT.
} pmsm_offline_id_encoder_sm_t;

/** @brief Diagnosed encoder failure reason. */
typedef enum _tag_pmsm_offline_id_encoder_fault
{
    PMSM_ID_ENCODER_FAULT_NONE = 0, //!< PMSM ID ENCODER FAULT NONE.
    PMSM_ID_ENCODER_FAULT_INVALID_CONFIG, //!< PMSM ID ENCODER FAULT INVALID CONFIG.
    PMSM_ID_ENCODER_FAULT_RANDOM_JUMP, //!< PMSM ID ENCODER FAULT RANDOM JUMP.
    PMSM_ID_ENCODER_FAULT_NO_MOTION, //!< PMSM ID ENCODER FAULT NO MOTION.
    PMSM_ID_ENCODER_FAULT_NONUNIFORM, //!< PMSM ID ENCODER FAULT NONUNIFORM.
    PMSM_ID_ENCODER_FAULT_ZERO_RETURN, //!< PMSM ID ENCODER FAULT ZERO RETURN.
    PMSM_ID_ENCODER_FAULT_TIMEOUT //!< PMSM ID ENCODER FAULT TIMEOUT.
} pmsm_offline_id_encoder_fault_t;

/** @brief User settings for sensored encoder calibration. */
typedef struct _tag_pmsm_oid_cfg_encoder
{
    parameter_gt align_current_pu;          /*!< Closed-loop Id used to lock the rotor to phase A. */
    parameter_gt noise_check_time_s;        /*!< PWM-off observation time before energizing the motor. */
    parameter_gt align_settle_time_s;       /*!< Initial phase-A alignment dwell time. */
    parameter_gt sweep_elec_hz;             /*!< Electrical revolutions per second during each sweep. */
    parameter_gt anchor_settle_time_s;      /*!< Dwell at phase A after each electrical revolution. */
    parameter_gt max_sample_jump_pu;        /*!< Maximum wrapped encoder step accepted per ISR sample. */
    parameter_gt max_stationary_span_pu;    /*!< Maximum position span accepted during the PWM-off check. */
    parameter_gt min_cycle_motion_pu;       /*!< Minimum net mechanical motion per electrical revolution. */
    parameter_gt max_cycle_deviation_pu;    /*!< Maximum absolute deviation of cycle motion from its mean. */
    parameter_gt zero_return_tolerance_pu;  /*!< Maximum wrapped error when returning to the first anchor. */
    uint16_t max_pole_pairs;                /*!< Search limit and safety bound for detected pole pairs. */
} pmsm_oid_cfg_encoder_t;

/** @brief Runtime and result storage for sensored encoder calibration. */
typedef struct _tag_pmsm_offline_id_encoder
{
    pmsm_offline_id_encoder_sm_t sm; //!< Sm.
    pmsm_offline_id_encoder_fault_t fault; //!< Fault.
    pmsm_oid_cfg_encoder_t cfg; //!< Cfg.

    uint32_t noise_ticks; //!< Noise in control interrupts.
    uint32_t align_ticks; //!< Align in control interrupts.
    uint32_t anchor_ticks; //!< Anchor in control interrupts.
    uint32_t sweep_timeout_ticks; //!< Sweep timeout in control interrupts.
    uint32_t cycle_count; //!< Cycle count.
    uint32_t sweep_tick; //!< Sweep tick.

    ctrl_gt last_position_pu; //!< Last position in p.u.
    ctrl_gt first_anchor_pu; //!< First anchor in p.u.
    ctrl_gt stationary_min_pu; //!< Stationary minimum in p.u.
    ctrl_gt stationary_max_pu; //!< Stationary maximum in p.u.
    ctrl_gt cycle_net_motion_pu; //!< Cycle net motion in p.u.
    ctrl_gt command_angle_pu; //!< Command angle in p.u.
    ctrl_gt align_current_pu_ctrl; //!< Align current p.u. controller.
    ctrl_gt max_sample_jump_pu_ctrl; //!< Maximum sample jump p.u. controller.
    ctrl_gt sweep_step_pu; //!< Sweep step in p.u.
    fast_gt cycle_ready; //!< Cycle ready.

    parameter_gt cycle_motion_pu[PMSM_ID_ENCODER_MAX_ANCHORS]; //!< Cycle motion in p.u.
    parameter_gt encoder_offset_pu; //!< Electrical angle in turns, 1.0 == 2*pi rad.
    uint16_t identified_pole_pairs; //!< Identified pole pairs.
} pmsm_offline_id_encoder_t;

// ============================================================================

/**
 * @brief State enumeration for the Mechanical Parameters (J, B) sub-state machine.
 * @details Uses a real encoder and the real FOC current loop.  It records the
 * 30%-70% acceleration curve under constant Iq, disables PWM at 75%, then
 * records the 70%-30% free-coast curve.
 */
typedef enum _tag_pmsm_offline_id_mech_sm
{
    PMSM_ID_MECH_DISABLED = 0, //!< PMSM ID MECH DISABLED.
    PMSM_ID_MECH_INIT, //!< PMSM ID MECH INIT.
    PMSM_ID_MECH_ACCEL_TO_WINDOW, //!< PMSM ID MECH ACCEL TO WINDOW.
    PMSM_ID_MECH_ACCEL_RECORD, //!< PMSM ID MECH ACCEL RECORD.
    PMSM_ID_MECH_ACCEL_TO_PWM_OFF, //!< PMSM ID MECH ACCEL TO PWM OFF.
    PMSM_ID_MECH_COAST_TO_WINDOW, //!< PMSM ID MECH COAST TO WINDOW.
    PMSM_ID_MECH_COAST_RECORD, //!< PMSM ID MECH COAST RECORD.
    PMSM_ID_MECH_CALCULATE, //!< PMSM ID MECH CALCULATE.
    PMSM_ID_MECH_COMPLETE, //!< PMSM ID MECH COMPLETE.
    PMSM_ID_MECH_FAULT //!< PMSM ID MECH FAULT.

} pmsm_offline_id_mech_sm_t;

/**
 * @brief Configuration for Mechanical Parameters (Inertia J, Damping B) Identification.
 */
typedef struct _tag_pmsm_oid_cfg_mech
{
    parameter_gt target_speed_pu;       /*!< User-selected target mechanical speed in PU. */
    parameter_gt fit_low_ratio;         /*!< Lower fitting threshold relative to target speed. */
    parameter_gt fit_high_ratio;        /*!< Upper fitting threshold relative to target speed. */
    parameter_gt pwm_off_ratio;         /*!< Speed ratio at which PWM is disabled. */
    parameter_gt accel_iq_pu;           /*!< User-selected constant q-axis acceleration current. */
    parameter_gt max_test_time_s;       /*!< Overall acceleration/coast timeout. */
    parameter_gt record_time_s;         /*!< Expected maximum combined recording duration. */
    parameter_gt min_fit_r2;            /*!< Minimum R-squared accepted for both alpha-vs-speed fits. */
    uint32_t min_fit_samples;            /*!< Minimum samples required in each curve. */
} pmsm_oid_cfg_mech_t;

/**
 * @brief Sub-process context for Mechanical (J, B) identification.
 */
typedef struct _tag_pmsm_offline_id_mech
{
    pmsm_offline_id_mech_sm_t sm; /*!< Sub-SM: Current state of Mechanical identification. */
    pmsm_oid_cfg_mech_t cfg;      /*!< Configuration specific to this module. */

    uint32_t timeout_ticks; //!< Timeout in control interrupts.
    uint32_t elapsed_ticks; //!< Elapsed in control interrupts.

    uint32_t da_idx_accel_start; /*!< DA start index for acceleration phase. */
    uint32_t da_idx_accel_end;   /*!< DA end index for acceleration phase. */
    uint32_t da_idx_decel_start; /*!< DA start index for deceleration phase. */
    uint32_t da_idx_decel_end;   /*!< DA end index for deceleration phase. */

    parameter_gt accel_slope; //!< Accel slope.
    parameter_gt accel_intercept; //!< Accel intercept.
    parameter_gt accel_r2; //!< Accel r2.
    parameter_gt coast_slope; //!< Coast slope.
    parameter_gt coast_intercept; //!< Coast intercept.
    parameter_gt coast_r2; //!< Coast r2.
    parameter_gt average_accel_iq_pu; //!< Average accel IQ in p.u.
    parameter_gt load_torque_Nm; //!< Load torque Nm.

} pmsm_offline_id_mech_t;

//================================================================================
// 2. Identification Configuration Structures
//================================================================================

/**
 * @brief State machine for PMSM offline parameter identification.
 * Follows a strict top-down sequence: Manual Verification -> Prepare -> Electrical -> Mechanical -> Complete.
 */
typedef enum _tag_pmsm_offline_id_sm
{
    PMSM_OFFLINE_ID_DISABLED = 0, /*!< 0: Idle. PWM is OFF. Identification system is inactive. */

    // --- Phase 0: Manual Verification & Readiness ---
    PMSM_OFFLINE_ID_TEST_RUN, /*!< 1: Test Run Mode. User manually drives motor in I/F mode.
                                           Purpose: Verify phase sequence, current sensor integrity, etc. */

    PMSM_OFFLINE_ID_READY, /*!< 2: Ready State. Acts as the staging ground for the automated sequence.
                                           Waits for the master "Start ID" command. */

    // --- Phase 1: Sensor & Hardware Preparation ---
    PMSM_OFFLINE_ID_PREPARE, /*!< 3: Hardware Preparation Phase (Merged ADC & Encoder Calib).
                                           User executes ADC zero-offset calibration and/or Encoder alignment here.
                                           Waits until user software signals completion. */

    // --- Phase 2: Electrical Parameter ID (Static/Quasi-static) ---
    PMSM_OFFLINE_ID_RS_DT, /*!< 4: Stator Resistance (Rs) & Dead-time (DT) compensation. */

    PMSM_OFFLINE_ID_LD_LQ, /*!< 5: Inductance (Ld, Lq) and saturation profiling. */

    // --- Phase 3: Electromechanical Parameter ID (Dynamic) ---
    PMSM_OFFLINE_ID_FLUX, /*!< 6: PM Flux Linkage (Psi_m). */

    PMSM_OFFLINE_ID_MECH, /*!< 7: Mechanical Parameters (J, B). (Optional) */

    // --- Phase 4: Finalization ---
    PMSM_OFFLINE_ID_COMPLETE, /*!< 8: Identification Complete. Motor is safely powered off.
                                           System holds in this state for the user to extract data/results. */

    PMSM_OFFLINE_ID_FAULT, /*!< 9: Fault. Triggered by external protection or math singularity. */

    PMSM_OFFLINE_ID_ENCODER_CALIB = 10 /*!< Sensored encoder offset/pole-pair calibration. */

} pmsm_offline_id_sm_t;

/**
 * @brief Basic configuration and feature flags for the identification process.
 */
typedef struct _tag_pmsm_oid_cfg_basic
{
    parameter_gt isr_freq_hz; /*!< Execution frequency of the control loop (Hz). */
    parameter_gt pole_pairs;  /*!< Motor pole pairs. */

    // --- Feature Options (1 to enable, 0 to skip) ---
    fast_gt flag_enable_prepare; /*!< Enables the PREPARE stage for custom calibration. */
    fast_gt flag_enable_encoder_calibration; /*!< Enables sensored encoder calibration. */
    fast_gt flag_enable_rs_dt;   /*!< Enables Rs & DT identification. */
    fast_gt flag_enable_ldq;     /*!< Enables Ld & Lq identification. */
    fast_gt flag_enable_flux;    /*!< Enables Flux Linkage identification. */
    fast_gt flag_enable_mech_id; /*!< Enables Mechanical (J, B) identification. */

    fast_gt is_sensorless; /*!< Flag: 1 if no physical encoder is present. */

} pmsm_oid_cfg_basic_t;

/**
 * @brief Master Initialization Structure for PMSM Offline Identification.
 * @details This is the "Medical Checkup Form" that the user fills out before starting the process.
 */
typedef struct _tag_ctl_pmsm_offline_id_init
{
    // --- System & Hardware Bases ---
    parameter_gt v_base; /*!< Base Phase Voltage Peak (V). */
    parameter_gt i_base; /*!< Base Phase Current Peak (A). */
    parameter_gt w_base; /*!< Base Electrical Angular Velocity (rad/s). */

    pmsm_oid_cfg_basic_t cfg_basic; //!< Cfg basic.

    // --- Identification Stage Configurations ---
    pmsm_oid_cfg_rs_dt_t cfg_rs_dt; /*!< Config: Resistance & Dead-time. */
    pmsm_oid_cfg_ld_lq_t cfg_ld_lq; /*!< Config: Inductance saturation. */
    pmsm_oid_cfg_flux_t cfg_flux;   /*!< Config: Flux linkage. */
    pmsm_oid_cfg_encoder_t cfg_encoder; /*!< Config: sensored encoder calibration. */
    pmsm_oid_cfg_mech_t cfg_mech;   /*!< Config: Mechanical parameters. */

} ctl_pmsm_offline_id_init_t;

/**
 * @brief Master context structure for the PMSM Offline Identification mechanism.
 */
typedef struct _tag_ctl_pmsm_offline_id
{
    // =========================================================================
    // 1. Core Embedded Components
    // =========================================================================
    ctl_slope_f_pu_controller vf_gen;    /*!< V/F slope frequency generator for I/F mode. */
    ctl_angle_switcher_t angle_switcher; /*!< Smooth transition router for angles. */
    ctl_dsa_scope_t analyzer;            /*!< Data recording and fitting engine. */
    ctl_state_seq_t seq;                 /*!< NEW: Global shared state sequencer for all sub-tasks. */

    // =========================================================================
    // 2. External Interfaces & Routing Dummies
    // =========================================================================
    rotation_ift* enc;         /*!< Pointer to the physical encoder (NULL if sensorless). */
    rotation_ift static_angle; /*!< Internal dummy encoder for static DC injection tests. */

    // =========================================================================
    // 3. State Machines & Sub-Process Trackers
    // =========================================================================
    pmsm_offline_id_sm_t sm; /*!< The Master State Machine tracker. */

    pmsm_offline_id_rs_dt_t sub_rs_dt; /*!< Context for Rs & DT identification. */
    pmsm_offline_id_ldq_t sub_ldq;     /*!< Context for Ld & Lq identification. */
    pmsm_offline_id_flux_t sub_flux;   /*!< Context for Flux identification. */
    pmsm_offline_id_encoder_t sub_encoder; /*!< Context for encoder calibration. */
    pmsm_offline_id_mech_t sub_mech;   /*!< Context for Mechanical parameter ID. */

    // =========================================================================
    // 4. Runtime Configuration & Identified Results
    // =========================================================================
    pmsm_oid_cfg_basic_t cfg_basic; /*!< Basic execution configuration. */

    ctl_consultant_pu_pmsm_t identified_pu; /*!< PU bases used during calculation. */

    ctl_consultant_pmsm_t pmsm_param;       /*!< Identified electrical parameters. */
    ctl_consultant_mech1_t pmsm_mech_param; /*!< Identified mechanical parameters. */

    parameter_gt V_comp_volts; /*!< Identified deadband Voltage */

} ctl_pmsm_offline_id_t;

//
// --- Resistance & Dead-Time (RS_DT) ---
//

/**
 * @brief Initializes the Rs & DT identification sub-task.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_init_oid_rs_dt(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief ISR step function for Rs & DT identification.
 * @details Executes step-current injection. Leverages DSA Scope to safely log U-I data.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_step_oid_rs_dt_isr(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief Background loop function for Rs & DT identification.
 * @details Executes setup configurations and invokes the DSA Scope for linear regression.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_loop_oid_rs_dt(ctl_pmsm_offline_id_t* ctx);

//
// --- Inductance (LD_LQ) ---
//

/**
 * @brief Initializes the Inductance (Ld, Lq) identification sub-task.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_init_oid_ldq(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief ISR step function for Ld & Lq identification.
 * @details Executes DC bias settling, PI freezing, pulse injection, and DA recording.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_step_oid_ldq_isr(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief Background loop function for Ld & Lq identification.
 * @details Computes pre-requisites and performs the di/dt linear regression using the DA.
 * MUST be called from a low-priority task or main loop.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_loop_oid_ldq(ctl_pmsm_offline_id_t* ctx);

//
// --- Flux Linkage (FLUX) ---
//

/**
 * @brief Initializes the Flux Linkage identification sub-task.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_init_oid_flux(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief ISR step function for Flux Linkage identification.
 * @details Executes V/F ramping, I/F dragging, and pushes averaged data to the DSA Scope.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_step_oid_flux_isr(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief Background loop function for Flux Linkage identification.
 * @details Computes pre-requisites and performs the linear regression (|E| vs W) using the DA.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_loop_oid_flux(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief Initialize the encoder identification state for the offline motor identification sequence.
 * @param[out] ctx PMSM offline id instance.
 */
void ctl_init_oid_encoder(ctl_pmsm_offline_id_t* ctx);
/**
 * @brief Advance the oid encoder isr once per update.
 * @param[in,out] ctx PMSM offline id instance.
 */
void ctl_step_oid_encoder_isr(ctl_pmsm_offline_id_t* ctx);
/**
 * @brief Loop oid encoder.
 * @param[in,out] ctx PMSM offline id instance.
 */
void ctl_loop_oid_encoder(ctl_pmsm_offline_id_t* ctx);

//
// --- Mechanical Parameters (MECH) ---
//

/**
 * @brief Initializes the Mechanical Parameters identification sub-task.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_init_oid_mech(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief ISR step function for Mechanical Parameters identification.
 * @details Highly optimized state machine managing V/F start, closed-loop handover,
 * localized speed control, and dual-curve high-speed recording via DSA Scope.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_step_oid_mech_isr(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief Background loop function for Mechanical Parameters identification.
 * @details Safely executes pre-calculations and dual-curve linear regressions.
 * MUST be called from a low-priority task or main loop.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_loop_oid_mech(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief High-frequency ISR step function for PMSM Offline Identification.
 * @details Routes execution to the active sub-task's ISR, steps angle switcher, and executes FOC.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_step_pmsm_offline_id(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief Background loop function for PMSM Offline Identification.
 * @details Manages heavy calculations, timeout checking, and state transitions using the Move Next router.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_loop_pmsm_offline_id(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief Initializes the complete PMSM Offline Identification Master State Machine.
 * @param[out] ctx Pointer to the master offline ID context.
 * @param[in] init_cfg Pointer to the configuration "checkup form".
 * @param[in] dsa_buffer Pointer to the memory pool for the DSA Scope.
 * @param[in] dsa_capacity Total capacity of the DSA Scope memory buffer.
 */
void ctl_init_pmsm_offline_id_sm(ctl_pmsm_offline_id_t* ctx, const ctl_pmsm_offline_id_init_t* init_cfg,
                                 ctrl_gt* dsa_buffer, uint32_t dsa_capacity);

//
// Service function
//

/**
 * @brief Angle source routing options for the offline identification context.
 */
typedef enum _tag_pmsm_oid_angle_src
{
    PMSM_ID_ANGLE_SRC_STATIC = 0, /*!< Route FOC to the internal static dummy angle. */
    PMSM_ID_ANGLE_SRC_VF_GEN,     /*!< Route FOC to the V/F slope generator. */
    PMSM_ID_ANGLE_SRC_REAL_ENC,   /*!< Route FOC to the real physical encoder or SMO. */
    PMSM_ID_ANGLE_SRC_SWITCHER    /*!< Route FOC to the smooth angle transition switcher. */
} pmsm_oid_angle_src_e;

/**
 * @brief Operating states for the FOC core during Offline Identification.
 */
typedef enum _tag_pmsm_id_foc_state
{
    PMSM_ID_VOLTAGE_OPENLOOP = 0, /*!< Open-loop voltage mode (PI controllers disabled). */
    PMSM_ID_CURRENT_CLOSELOOP = 1 /*!< Closed-loop current mode (PI controllers active). */
} pmsm_id_foc_state_e;

//////////////////////////////////////////////////////////////////////////
// FOC interface functions

/**
 * @brief Routes the FOC core's angle input to a specific internal/external source.
 * @param[in,out] ctx Pointer to the master offline ID context.
 * @param[in] src The target angle source enum.
 */
void ctl_id_route_foc_angle(ctl_pmsm_offline_id_t* ctx, pmsm_oid_angle_src_e src);

/**
 * @brief Configures the operating state of the external FOC core.
 * @details Safely switches the FOC core between open-loop voltage injection and
 * closed-loop current regulation. Automatically disables advanced features like
 * cross-coupling decoupling and feedforward to ensure pure fundamental responses during ID.
 * @param[in,out] ctx Pointer to the master offline ID context.
 * @param[in] state The target FOC operating state (Open-loop or Closed-loop).
 */
void ctl_id_set_foc_state(ctl_pmsm_offline_id_t* ctx, pmsm_id_foc_state_e state);

/**
 * @brief Retrieves the measured actual current (Id or Iq) from the FOC core.
 * @param[in] ctx Pointer to the master offline ID context.
 * @param[in] index 0 for D-axis current (Id), 1 for Q-axis current (Iq).
 * @return ctrl_gt  The measured current in PU.
 */
ctrl_gt ctl_id_get_idq(ctl_pmsm_offline_id_t* ctx, fast_gt index);

/**
 * @brief Retrieves the applied voltage reference (Vd or Vq) from the FOC core.
 * @details In closed-loop, this is the PI output. In open-loop, this is the injected voltage.
 * @param[in] ctx Pointer to the master offline ID context.
 * @param[in] index 0 for D-axis voltage (Vd), 1 for Q-axis voltage (Vq).
 * @return ctrl_gt  The applied voltage reference in PU.
 */
ctrl_gt ctl_id_get_vdq(ctl_pmsm_offline_id_t* ctx, fast_gt index);

/**
 * @brief Retrieves the measured DC bus voltage from the FOC core.
 * @param[in] ctx Pointer to the master offline ID context.
 * @return ctrl_gt The DC bus voltage in PU.
 */
ctrl_gt ctl_id_get_udc(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief Retrieves the current electrical speed from the FOC core's position interface.
 * @details Depending on the active angle routing (V/F, SMO, or Encoder),
 * this returns the synchronized speed of that specific source.
 * @param[in] ctx Pointer to the master offline ID context.
 * @return ctrl_gt The electrical speed in PU.
 */
ctrl_gt ctl_id_get_speed(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief Safely shuts down the FOC output (Zero current/voltage injection).
 * @details Instantly disables PI controllers and commands 0V on both axes.
 * Used for transitioning into safe passive states or upon fault detection.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_id_disable_output(ctl_pmsm_offline_id_t* ctx);

/**
 * @brief Enables or physically disables the PWM bridge for coast testing.
 * @param[in,out] ctx PMSM offline id instance.
 * @param[in] enable Nonzero enables the requested function.
 */
void ctl_id_set_pwm_output(ctl_pmsm_offline_id_t* ctx, fast_gt enable);

/**
 * @brief Commits measured pole pairs and mechanical encoder offset to the host encoder.
 * @param[in,out] ctx PMSM offline id instance.
 * @param[in] pole_pairs Number of motor pole pairs.
 * @param[in] encoder_offset_pu Electrical angle in turns, 1.0 == 2*pi rad.
 */
void ctl_id_commit_encoder_calibration(ctl_pmsm_offline_id_t* ctx, uint16_t pole_pairs,
                                       ctrl_gt encoder_offset_pu);

/**
 * @brief Applies a constant closed-loop DC current vector.
 * @details Re-enables the FOC PI controllers if they were disabled, and tracks the target Id/Iq.
 * Exclusively used in Rs, Encoder Alignment, and steady-state dragging (Flux/Mech).
 * @param[in,out] ctx Pointer to the master offline ID context.
 * @param[in] id_pu D-axis current reference in PU.
 * @param[in] iq_pu Q-axis current reference in PU.
 */
void ctl_id_apply_dc_current(ctl_pmsm_offline_id_t* ctx, ctrl_gt id_pu, ctrl_gt iq_pu);

/**
 * @brief Applies an open-loop voltage pulse.
 * @details Disables the FOC PI controllers and directly injects raw Vd/Vq voltages.
 * Exclusively used for high-frequency pulse injection during Ld/Lq measurement.
 * @param[in,out] ctx Pointer to the master offline ID context.
 * @param[in] vd_pu D-axis voltage reference in PU.
 * @param[in] vq_pu Q-axis voltage reference in PU.
 */
void ctl_id_apply_voltage_pulse(ctl_pmsm_offline_id_t* ctx, ctrl_gt vd_pu, ctrl_gt vq_pu);

/**
 * @brief Safely disables the Offline Identification process.
 * @details Immediately turns off the FOC PWM outputs and forces the master state
 * machine into the DISABLED state. Can be used as a soft E-Stop.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
void ctl_disable_pmsm_offline_id(ctl_pmsm_offline_id_t* ctx);

//////////////////////////////////////////////////////////////////////////

/**
 * @brief Sets a fixed electrical angle for static tests (Rs, DT, Ld/Lq).
 * @note Automatically routes the FOC angle to the static source.
 * @param[in,out] ctx Pointer to the master offline ID context.
 * @param[in] angle_pu The fixed electrical angle in per-unit [0.0, 1.0).
 */
GMP_STATIC_INLINE void ctl_id_set_static_angle(ctl_pmsm_offline_id_t* ctx, ctrl_gt angle_pu)
{
    ctl_id_route_foc_angle(ctx, PMSM_ID_ANGLE_SRC_STATIC);
    ctx->static_angle.elec_position = angle_pu;
}

/**
 * @brief Sets the target speed for the V/F slope generator.
 * @param[in,out] ctx Pointer to the master offline ID context.
 * @param[in] target_speed_pu The target electrical speed in PU.
 */
GMP_STATIC_INLINE void ctl_id_set_vf_target_speed(ctl_pmsm_offline_id_t* ctx, ctrl_gt target_speed_pu)
{
    ctx->vf_gen.target_freq_pu = target_speed_pu;
}

/*
 * @brief Steps the V/F generator and routes its output to the FOC.
 * @details Must be called in the ISR during Flux I/F dragging.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
//GMP_STATIC_INLINE void ctl_id_step_vf_generator(ctl_pmsm_offline_id_t* ctx)
//{
//    ctl_id_route_foc_angle(ctx, PMSM_ID_ANGLE_SRC_VF_GEN);
//    ctl_step_slope_f_pu(&ctx->vf_gen);
//}

/**
 * @brief Helper function to navigate to the next enabled state based on configuration.
 * @param[in] ctx Pointer to the master offline ID context.
 * @param[in] current_state The state that just finished executing.
 * @return pmsm_offline_id_sm_t The next state to transition to.
 */
GMP_STATIC_INLINE pmsm_offline_id_sm_t ctl_oid_get_next_state(ctl_pmsm_offline_id_t* ctx,
                                                              pmsm_offline_id_sm_t current_state)
{
    // The fallthrough design perfectly matches sequential identification steps.
    switch (current_state)
    {
    case PMSM_OFFLINE_ID_READY:
        if (ctx->cfg_basic.flag_enable_prepare)
            return PMSM_OFFLINE_ID_PREPARE;
        // fallthrough
    case PMSM_OFFLINE_ID_PREPARE:
        if (ctx->cfg_basic.flag_enable_encoder_calibration && !ctx->cfg_basic.is_sensorless)
            return PMSM_OFFLINE_ID_ENCODER_CALIB;
        // fallthrough
    case PMSM_OFFLINE_ID_ENCODER_CALIB:
        if (ctx->cfg_basic.flag_enable_rs_dt)
            return PMSM_OFFLINE_ID_RS_DT;
        // fallthrough
    case PMSM_OFFLINE_ID_RS_DT:
        if (ctx->cfg_basic.flag_enable_ldq)
            return PMSM_OFFLINE_ID_LD_LQ;
        // fallthrough
    case PMSM_OFFLINE_ID_LD_LQ:
        if (ctx->cfg_basic.flag_enable_flux)
            return PMSM_OFFLINE_ID_FLUX;
        // fallthrough
    case PMSM_OFFLINE_ID_FLUX:
        if (ctx->cfg_basic.flag_enable_mech_id)
            return PMSM_OFFLINE_ID_MECH;
        // fallthrough
    case PMSM_OFFLINE_ID_MECH:
        return PMSM_OFFLINE_ID_COMPLETE; // End of the road

    default:
        return PMSM_OFFLINE_ID_COMPLETE;
    }
}

/**
 * @brief Helper function to initialize the target state sub-machines.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
static void ctl_oid_init_target_state(ctl_pmsm_offline_id_t* ctx)
{
    switch (ctx->sm)
    {
    case PMSM_OFFLINE_ID_PREPARE:
        // Placeholder: Call user's external prepare init if needed
        break;
    case PMSM_OFFLINE_ID_ENCODER_CALIB:
        ctl_init_oid_encoder(ctx);
        break;
    case PMSM_OFFLINE_ID_RS_DT:
        ctl_init_oid_rs_dt(ctx);
        break;
    case PMSM_OFFLINE_ID_LD_LQ:
        ctl_init_oid_ldq(ctx);
        break;
    case PMSM_OFFLINE_ID_FLUX:
        ctl_init_oid_flux(ctx);
        break;
    case PMSM_OFFLINE_ID_MECH:
        ctl_init_oid_mech(ctx);
        break;
    default:
        break;
    }
}

/**
 * @brief Enables the Offline Identification process.
 * @details Commands the state machine to transition from READY to the first
 * active test stage (PREPARE or otherwise). If the system is not in READY, this is ignored.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
GMP_STATIC_INLINE void ctl_enable_pmsm_offline_id(ctl_pmsm_offline_id_t* ctx)
{
    if (ctx->sm == PMSM_OFFLINE_ID_READY)
    {
        // Leverage the Move Next router to automatically jump to the first enabled step
        ctx->sm = ctl_oid_get_next_state(ctx, PMSM_OFFLINE_ID_READY);
        ctl_oid_init_target_state(ctx);
    }
}

/**
 * @brief Clears the operational state and faults of the Offline Identification module.
 * @details Safely stops the motor, wipes the data analyzer memory, resets protection faults,
 * clears FOC internal integrals, and puts the state machine back into the READY state.
 * @param[in,out] ctx Pointer to the master offline ID context.
 */
GMP_STATIC_INLINE void ctl_clear_pmsm_offline_id(ctl_pmsm_offline_id_t* ctx)
{
    // 1. Safe Hardware Shutdown
    //ctl_disable_mtr_current_ctrl(&mtr_ctrl);
    //ctl_clear_mtr_current_ctrl(&mtr_ctrl);

    // 2. Reset Core Components
    //ctl_clear_mtr_protect(&ctx->protect);
    ctl_wipe_dsa_scope_memory(&ctx->analyzer);
    ctl_clear_slope_f_pu(&ctx->vf_gen);

    // 3. Reset Sub-state machines
    ctx->sub_rs_dt.sm = PMSM_ID_RSDT_DISABLED;
    ctx->sub_ldq.sm = PMSM_ID_LDQ_DISABLED;
    ctx->sub_flux.sm = PMSM_ID_FLUX_DISABLED;
    ctx->sub_encoder.sm = PMSM_ID_ENCODER_DISABLED;
    ctx->sub_mech.sm = PMSM_ID_MECH_DISABLED;

    // 4. Return to Staging Ground
    ctx->sm = PMSM_OFFLINE_ID_READY;
}

/**
 * @brief Convert a time interval into whole interrupt ticks.
 * @param[in] sec Nonnegative duration in seconds.
 * @param[in] freq Interrupt frequency in Hz.
 * @return Tick count truncated toward zero.
 */
#define SEC_TO_TICKS(sec, freq) ((uint32_t)((sec) * (freq)))

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_PMSM_OFFLINE_ID_SM_H_
