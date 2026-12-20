/**
 * @file gfl_core.h
 * @brief Grid-following three-phase inverter current loop and angle selection.
 * @details Use consistent positive-sequence PI and decoupling settings in all
 * translation units. The switches do not select ADC polarity or change P/Q
 * metering, the negative-sequence controller or PWM polarity.
 */
#include <ctl/math_block/gmp_math.h>
#include <ctl/math_block/coordinate/coord_trans.h>

#include <ctl/component/interface/interface_base.h>
#include <ctl/component/intrinsic/basic/saturation.h>
#include <ctl/component/intrinsic/continuous/continuous_pid.h>

#include <ctl/component/intrinsic/discrete/biquad_filter.h>
#include <ctl/component/intrinsic/discrete/discrete_filter.h>
#include <ctl/component/intrinsic/discrete/lead_lag.h>
#include <ctl/component/intrinsic/discrete/proportional_resonant.h>
#include <ctl/component/intrinsic/discrete/signal_generator.h>

#include <ctl/component/digital_power/inv/pll_srf.h>
#include <ctl/component/digital_power/inv/pll_dsogi.h>

/** 
 * @defgroup CTL_TOPOLOGY_INV_H_API Three-Phase Inverter Topology API (Header)
 * @{
 * @ingroup CTL_DP_LIB
 * @brief Defines the data structures, control flags, and function interfaces for a
 * comprehensive three-phase inverter, including harmonic compensation, droop control,
 * and multiple operating modes.
 */

#ifndef _FILE_THREE_PHASE_DC_AC_H_
/** @brief Inclusion guard for the GFL inverter core. */
#define _FILE_THREE_PHASE_DC_AC_H_

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus



#ifndef GFL_CURRENT_PI_PARALLEL
/**
 * @brief Choose the positive-sequence current PI realization.
 * @details With Ki = Kp * 2*pi*f_zero from ctl_update_gfl_inv_coeff(), the
 * default series form (0) integrates Kp * Ki * error. The parallel form (1)
 * integrates Ki * error. The sample rate and zero frequency are in Hz.
 */
#define GFL_CURRENT_PI_PARALLEL (0)
#endif

#ifndef GFL_DECOUPLE_INJECTION_POSITIVE
/**
 * @brief Select the positive-sequence inductive voltage feedforward sign.
 * @details The default (0) adds (X*iq, -X*id) in p.u. Select 1 to add
 * (-X*iq, X*id) for positive frame rotation and bridge-to-PCC current.
 * Check the plant convention before enabling this option.
 */
#define GFL_DECOUPLE_INJECTION_POSITIVE (0)
#endif

#ifndef GFL_CURRENT_SAMPLE_PHASE_MODE
/**
 * @brief Configures the current sampling method.
 * - **3**: Sample all three phase currents (Ia, Ib, Ic).
 * - **2**: Sample two phase currents (Ia, Ib), and calculate the third.
 */
#define GFL_CURRENT_SAMPLE_PHASE_MODE (3)
#endif // GFL_CURRENT_SAMPLE_PHASE_MODE

#ifndef GFL_VOLTAGE_SAMPLE_PHASE_MODE
/**
 * @brief Configures the voltage sampling method.
 * - **3**: Sample all three phase voltages (Va, Vb, Vc).
 * - **2**: Sample two phase voltages (Va, Vb), and calculate the third.
 * - **1**: Sample two line-to-line voltages (Vab, Vbc).
 */
#define GFL_VOLTAGE_SAMPLE_PHASE_MODE (3)
#endif // GFL_VOLTAGE_SAMPLE_PHASE_MODE

#ifndef GFL_CAPACITOR_CURRENT_CALCULATE_MODE
/**
 * @brief Select the capacitor-current estimation convention for active damping.
 * - **4**: TODO calculate Ic based on Uuvw and Iabc
 * - **3**: Capacitor Voltage is measured, calculate Ic = C d/dt(Vc)
 * - **2**: Sample inverter current Iuvw and grid current Iabc, calculate Ic = Iuvw - Iabc.
 * - **1**: Sample Capacitor current directly.
 */
#define GFL_CAPACITOR_CURRENT_CALCULATE_MODE (3)
#endif // GFL_CAPACITOR_CURRENT_CALCULATE_MODE

/**
 * @brief Main data structure for the three-phase inverter controller.
 */
typedef struct _tag_gfl_inv_ctrl_type
{

    uint32_t isr_tick; /**< Main ISR tick counter. */

    //
    // --- Input Ports (ADC Interfaces) ---
    //
    adc_ift* adc_udc; /**< DC-link voltage port in p.u. */
    adc_ift* adc_idc; /**< DC-link current port in p.u. */

    ctl_vector2_t* phasor_ext; /**< Optional electrical sine and cosine supplied by the external frame source. */

    // Grid side feedback
    tri_adc_ift* adc_vabc; /**< AC voltage ports in p.u. with configured phase or line convention. */
    tri_adc_ift* adc_iabc; /**< AC phase current ports in p.u. */

    //
    // --- Output Ports ---
    //
    ctl_vector3_t vab0_out; /**< Bridge voltage command in alpha, beta and zero axes in p.u. */

    //
    // --- Setpoints & Intermediate Variables (Read/Write) ---
    //
    ctl_vector2_t idq_set; /**< Positive-sequence d-q current reference in p.u. */
    ctl_vector2_t vdq_out; /**< Rotating-frame voltage command before phase lead in p.u. */

    ctl_vector2_t vdq_ff_external; /**< Caller-owned d-q feedforward storage in p.u. */
    ctl_vector3_t vab0_ff_external; /**< External alpha, beta and zero-axis voltage injection in p.u. */

    //
    // --- Measurement & Internal State Variables (Read-Only) ---
    //
    ctrl_gt angle; /**< Electrical angle in turns, 1.0 == 2*pi rad. External phasor selection leaves this field unchanged. */
    ctl_vector2_t phasor; /**< Electrical sine and cosine indexed by phasor_sin and phasor_cos. */

    ctl_vector3_t iabc; /**< Filtered phase currents in p.u. */
    ctl_vector3_t iab0; /**< Stationary alpha, beta and zero-axis current in p.u. */
    ctl_vector2_t idq; /**< Measured d-q output current in p.u. */

    ctl_vector3_t vabc; /**< Filtered three-phase voltage inputs in p.u. */
    ctl_vector3_t vab0; /**< Stationary alpha, beta and zero-axis voltage in p.u. */
    ctl_vector2_t vdq; /**< Measured d-q terminal voltage in p.u. */

    ctl_vector2_t vdq_ff_decouple; /**< RO: vdq feed forward of decoupling. */
    ctl_vector2_t vdq_ff_damping; /**< Active damping correction in p.u. voltage. */

    ctl_vector2_t vdq_out_comp; /**< Rotating-frame voltage after optional phase lead in p.u. */
    ctl_vector2_t vab_pos; /**< Positive-sequence stationary voltage command in p.u. */

    //
    // --- Controller Objects ---
    //

    // input filter
    ctl_filter_IIR1_t filter_udc; /**< CTRL: DC bus current input filter */
    ctl_filter_IIR1_t filter_idc; /**< CTRL: DC bus voltage input filter */
    ctl_filter_IIR1_t filter_iabc[3]; /**< CTRL: current input filter */
    ctl_filter_IIR1_t filter_uabc[3]; /**< CTRL: voltage input filter */

    // current controller
    ctl_pid_t pid_idq[2]; /**< CTRL: idq PID controller */
    ctrl_gt coef_ff_decouple; /**< Nominal filter reactance X in p.u. */

    // active damping
    ctl_filter_IIR2_t filter_damping[2]; /**< CTRL: active capacitor damping */
    ctrl_gt coef_ff_damping; /**< damping gain */
    vector2_gt vdq_last; /**< Previous d-q terminal voltage in p.u. */

    // output lead compensator
    ctrl_lead_t lead_compensator[2]; /**< D-axis and q-axis voltage phase-lead filters. */

// PLL & RG
#ifdef USING_DSOGI_PLL
    dsogi_pll_t pll; /**< Three-phase PLL for grid synchronization. */
#else
    srf_pll_t pll; /**< Three-phase PLL for grid synchronization. */
#endif // USING_DSOGI_PLL

    ctl_ramp_generator_t rg; /**< Ramp generator for open-loop/free-run operation. */

    //
    // --- Control Flags ---
    //
    fast_gt flag_enable_system; /**< Master enable for the entire controller. */
    fast_gt flag_enable_pll; /**< Enables the three-phase PLL. */
    fast_gt flag_enable_offgrid; /**< Nonzero selects the free-running ramp over PLL and external phasor sources. */
    fast_gt flag_enable_current_ctrl; /**< Enables the inner current control loop. */
    fast_gt flag_enable_decouple; /**< Nonzero enables cross-coupling feedforward. */
    fast_gt flag_enable_active_damping; /**< Enables the virtual resistance of capacitor. */
    fast_gt flag_enable_lead_compensator; /**< Enables the output lead compensator. */
    fast_gt flag_enable_external_phasor; /**< Enables the external phasor input. */

} gfl_inv_ctrl_t;

/**
 * @brief Reset sampling filters, d-q PID, damping, lead and feedforward state while preserving the PLL.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 */
GMP_STATIC_INLINE void ctl_clear_gfl_inv(gfl_inv_ctrl_t* inv)
{
    int i = 0;

    for (i = 0; i < 3; ++i)
    {
        ctl_clear_filter_iir1(&inv->filter_iabc[i]);
        ctl_clear_filter_iir1(&inv->filter_uabc[i]);
    }

    ctl_clear_filter_iir1(&inv->filter_idc);
    ctl_clear_filter_iir1(&inv->filter_udc);

    ctl_clear_pid(&inv->pid_idq[phase_d]);
    ctl_clear_pid(&inv->pid_idq[phase_q]);

    ctl_clear_biquad_filter(&inv->filter_damping[phase_d]);
    ctl_clear_biquad_filter(&inv->filter_damping[phase_q]);

    ctl_vector2_clear(&inv->vdq_last);

    ctl_clear_lead(&inv->lead_compensator[phase_d]);
    ctl_clear_lead(&inv->lead_compensator[phase_q]);

    inv->rg.current = 0;

    // TODO: clear intermediate variables
    ctl_vector2_clear(&inv->vdq_ff_external);
    ctl_vector3_clear(&inv->vab0_ff_external);
}

/**
 * @brief Reset current control and the PLL, then inhibit the inverter output.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 */
GMP_STATIC_INLINE void ctl_clear_gfl_inv_with_PLL(gfl_inv_ctrl_t* inv)
{
    ctl_clear_gfl_inv(inv);

#ifdef USING_DSOGI_PLL
    ctl_clear_dsogi_pll(&inv->pll);
#else
    ctl_clear_pll_3ph(&inv->pll);
#endif // USING_DSOGI_PLL

    inv->flag_enable_system = 0;
}

/** @brief Plant bases, acquisition settings and GFL loop design. */
typedef struct _tag_gfl_inv_ctrl_init
{
    // [fatal] the following information is key parameter for auto-tuning.
    parameter_gt fs; /**< Positive control execution rate in Hz. */
    parameter_gt v_base; /**< Voltage base in V for per-unit conversion. */
    parameter_gt i_base; /**< Current base in A for per-unit conversion. */
    parameter_gt freq_base; /**< Nominal electrical grid frequency in Hz. */
    parameter_gt v_grid; /**< Nominal grid voltage magnitude in p.u. */

    // [fatal] the following information is key parameter for auto-tuning.
    parameter_gt grid_filter_L; /**< Converter filter inductance in H. */
    parameter_gt grid_filter_C; /**< Shunt filter capacitance in F. */

    // the following parameters would be calculated by auto-tuning
    parameter_gt current_adc_fc; /**< Current measurement low-pass cutoff in Hz. */
    parameter_gt voltage_adc_fc; /**< Voltage measurement low-pass cutoff in Hz. */

    // the following parameters would be calculated by auto-tuning.
    parameter_gt current_loop_bw; /**< Current-loop design bandwidth in Hz. */
    parameter_gt current_loop_zero; /**< Current PI zero frequency in Hz. */
    parameter_gt current_phase_lag; /**< Current loop output compensate angle (rad). */

    // the following parameters would be calculated by auto-tuning.
    parameter_gt active_damping_resister; /**< Virtual damping resistance in ohms. */
    parameter_gt active_damping_center_freq; /**< Damping band-pass center frequency in Hz. */
    parameter_gt active_damping_filter_q; /**< active damping filter Q */

    parameter_gt k_pll_sogi; /**< SOGI damping factor */
    parameter_gt pll_bw; /**< PLL design bandwidth in Hz. */

} gfl_inv_ctrl_init_t;

/**
 * @brief Derive sampling filters, current bandwidth, phase lead, damping and PLL settings from the plant.
 * @param[in,out] init Plant and sampling data. Receives controller settings in Hz, rad and ohms.
 */
void ctl_auto_tuning_gfl_inv(gfl_inv_ctrl_init_t* init);

/**
 * @brief Initialize filters, d-q gains, phase lead and the selected PLL from the prepared parameters.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 * @param[in] init Design settings with positive control rate fs in Hz.
 */
void ctl_update_gfl_inv_coeff(gfl_inv_ctrl_t* inv, gfl_inv_ctrl_init_t* init);

/**
 * @brief Configure and reset the inverter before selecting a mode and attaching measurement ports.
 * @details Start with zero-initialized storage. Select the mode first, then the angle source and optional
 * compensation, then enable the controller.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 * @param[in] init Design settings with positive control rate fs in Hz.
 */
void ctl_init_gfl_inv(gfl_inv_ctrl_t* inv, gfl_inv_ctrl_init_t* init);

/**
 * @brief Bind the four measurement ports. Refresh all of them before each control tick.
 * @details The caller owns the port storage and keeps it valid for the lifetime of the attachment.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 * @param[in] adc_idc Live DC-link current port in p.u.
 * @param[in] adc_udc Live DC-link voltage port in p.u.
 * @param[in] adc_iabc Live phase-current port in p.u. according to GFL_CURRENT_SAMPLE_PHASE_MODE.
 * @param[in] adc_vabc Live phase or line-voltage port in p.u. according to GFL_VOLTAGE_SAMPLE_PHASE_MODE.
 */
void ctl_attach_gfl_inv(gfl_inv_ctrl_t* inv, adc_ift* adc_idc, adc_ift* adc_udc, tri_adc_ift* adc_iabc,
                        tri_adc_ift* adc_vabc);

/**
 * @brief Update samples and the enabled PLL once per control tick, then produce the bridge voltage request.
 * @details Run at fs after refreshing all ADC ports. Frame precedence is free-running ramp, external phasor,
 * then PLL. With output disabled the stationary voltage command is zero. The PWM stage consumes vab0_out in p.u.
 * @param[in,out] gfl GFL core with current measurements and electrical phase state.
 */
GMP_STATIC_INLINE void ctl_step_gfl_inv_ctrl(gfl_inv_ctrl_t* gfl)
{
    // assert critical pointer
    gmp_ctl_assert(gfl);
    gmp_ctl_assert(gfl->adc_idc && gfl->adc_udc);
    gmp_ctl_assert(gfl->adc_iabc);
    gmp_ctl_assert(gfl->adc_vabc);

    gfl->isr_tick += 1;

    // --- 1. Input Filtering and Coordinate Transformation ---
    ctl_step_filter_iir1(&gfl->filter_udc, gfl->adc_udc->value);
    ctl_step_filter_iir1(&gfl->filter_idc, gfl->adc_idc->value);

    // current sensor
#if GFL_CURRENT_SAMPLE_PHASE_MODE == 3
    gfl->iabc.dat[phase_A] = ctl_step_filter_iir1(&gfl->filter_iabc[phase_A], gfl->adc_iabc->value.dat[phase_A]);
    gfl->iabc.dat[phase_B] = ctl_step_filter_iir1(&gfl->filter_iabc[phase_B], gfl->adc_iabc->value.dat[phase_B]);
    gfl->iabc.dat[phase_C] = ctl_step_filter_iir1(&gfl->filter_iabc[phase_C], gfl->adc_iabc->value.dat[phase_C]);

    ctl_ct_clarke(&gfl->iabc, &gfl->iab0);

#elif GFL_CURRENT_SAMPLE_PHASE_MODE == 2
    gfl->iabc.dat[phase_A] = ctl_step_filter_iir1(&gfl->filter_iabc[phase_A], gfl->adc_iabc->value.dat[phase_A]);
    gfl->iabc.dat[phase_B] = ctl_step_filter_iir1(&gfl->filter_iabc[phase_B], gfl->adc_iabc->value.dat[phase_B]);
    gfl->iabc.dat[phase_C] = 0;

    ctl_ct_clarke_2ph((ctl_vector2_t*)&gfl->iabc, (ctl_vector2_t*)&gfl->iab0);
    gfl->iab0.dat[phase_0] = 0;

#endif // GFL_CURRENT_SAMPLE_PHASE_MODE

    // voltage sensor
#if GFL_VOLTAGE_SAMPLE_PHASE_MODE == 3
    gfl->vabc.dat[phase_A] = ctl_step_filter_iir1(&gfl->filter_uabc[phase_A], gfl->adc_vabc->value.dat[phase_A]);
    gfl->vabc.dat[phase_B] = ctl_step_filter_iir1(&gfl->filter_uabc[phase_B], gfl->adc_vabc->value.dat[phase_B]);
    gfl->vabc.dat[phase_C] = ctl_step_filter_iir1(&gfl->filter_uabc[phase_C], gfl->adc_vabc->value.dat[phase_C]);

    ctl_ct_clarke(&gfl->vabc, &gfl->vab0);

#elif GFL_VOLTAGE_SAMPLE_PHASE_MODE == 2
    gfl->vabc.dat[phase_A] = ctl_step_filter_iir1(&gfl->filter_uabc[phase_A], gfl->adc_vabc->value.dat[phase_A]);
    gfl->vabc.dat[phase_B] = ctl_step_filter_iir1(&gfl->filter_uabc[phase_B], gfl->adc_vabc->value.dat[phase_B]);
    gfl->vabc.dat[phase_C] = 0;

    ctl_ct_clarke_2ph((ctl_vector2_t*)&gfl->vabc, (ctl_vector2_t*)&gfl->vab0);
    gfl->vab0.dat[phase_0] = 0;

#elif GFL_VOLTAGE_SAMPLE_PHASE_MODE == 1
    gfl->vabc.dat[phase_UAB] = ctl_step_filter_iir1(&gfl->filter_uabc[phase_UAB], gfl->adc_vabc->value.dat[phase_UAB]);
    gfl->vabc.dat[phase_UBC] = ctl_step_filter_iir1(&gfl->filter_uabc[phase_UBC], gfl->adc_vabc->value.dat[phase_UBC]);
    gfl->vabc.dat[phase_0] = 0;
    ctl_ct_clarke_from_line((ctl_vector2_t*)&gfl->vabc, (ctl_vector2_t*)&gfl->vab0);
    gfl->vab0.dat[phase_0] = 0;

#endif // GFL_VOLTAGE_SAMPLE_PHASE_MODE

    // --- 2. Grid Synchronization (PLL) ---
    if (gfl->flag_enable_pll)
    {
#ifdef USING_DSOGI_PLL
        ctl_step_dsogi_pll(&gfl->pll, gfl->vab0.dat[phase_alpha], gfl->vab0.dat[phase_beta]);
#else
        ctl_step_pll_3ph(&gfl->pll, gfl->vab0.dat[phase_alpha], gfl->vab0.dat[phase_beta]);
#endif // USING_DSOGI_PLL
    }

    // --- 3. Main Control Logic ---
    if (gfl->flag_enable_system)
    {
        // --- 3a. Angle and Phasor Generation ---
        if (gfl->flag_enable_offgrid)
        {
            gfl->angle = ctl_step_ramp_generator(&gfl->rg);
            ctl_set_phasor_via_angle(gfl->angle, &gfl->phasor);
        }
        // using external phasor
        else if (gfl->flag_enable_external_phasor)
        {
            gmp_ctl_assert(gfl->phasor_ext);
            ctl_vector2_copy(&gfl->phasor, gfl->phasor_ext);
        }
        // using PLL phasor
        else
        {
#ifdef USING_DSOGI_PLL
            gfl->angle = gfl->pll.srf_pll.theta;
            ctl_vector2_copy(&gfl->phasor, &gfl->pll.srf_pll.phasor);
#else
            gfl->angle = gfl->pll.theta;
            ctl_vector2_copy(&gfl->phasor, &gfl->pll.phasor);
#endif // USING_DSOGI_PLL
        }

        // --- 3b. Park Transformation ---
        ctl_ct_park2((ctl_vector2_t*)&gfl->iab0, &gfl->phasor, &gfl->idq);
        ctl_ct_park2((ctl_vector2_t*)&gfl->vab0, &gfl->phasor, &gfl->vdq);

        // --- 3c. current controller ---
        // if current controller is disabled the vdq_out would output directly.
        if (gfl->flag_enable_current_ctrl)
        {
#if GFL_CURRENT_PI_PARALLEL
            gfl->vdq_out.dat[phase_d] =
                ctl_step_pid_par(&gfl->pid_idq[phase_d], gfl->idq_set.dat[phase_d] - gfl->idq.dat[phase_d]);
            gfl->vdq_out.dat[phase_q] =
                ctl_step_pid_par(&gfl->pid_idq[phase_q], gfl->idq_set.dat[phase_q] - gfl->idq.dat[phase_q]);
#else
            gfl->vdq_out.dat[phase_d] =
                ctl_step_pid_ser(&gfl->pid_idq[phase_d], gfl->idq_set.dat[phase_d] - gfl->idq.dat[phase_d]);
            gfl->vdq_out.dat[phase_q] =
                ctl_step_pid_ser(&gfl->pid_idq[phase_q], gfl->idq_set.dat[phase_q] - gfl->idq.dat[phase_q]);
#endif

            // decouple
            if (gfl->flag_enable_decouple)
            {
#if GFL_DECOUPLE_INJECTION_POSITIVE
                gfl->vdq_ff_decouple.dat[phase_d] = -ctl_mul(gfl->coef_ff_decouple, gfl->idq.dat[phase_q]);
                gfl->vdq_ff_decouple.dat[phase_q] = ctl_mul(gfl->coef_ff_decouple, gfl->idq.dat[phase_d]);
#else
                gfl->vdq_ff_decouple.dat[phase_d] = ctl_mul(gfl->coef_ff_decouple, gfl->idq.dat[phase_q]);
                gfl->vdq_ff_decouple.dat[phase_q] = -ctl_mul(gfl->coef_ff_decouple, gfl->idq.dat[phase_d]);
#endif
            }
            else
            {
                gfl->vdq_ff_decouple.dat[phase_d] = 0;
                gfl->vdq_ff_decouple.dat[phase_q] = 0;
            }

            // active damping
            if (gfl->flag_enable_active_damping)
            {
                // Voltage increments track capacitive current.
                ctrl_gt diff_d = gfl->vdq.dat[phase_d] - gfl->vdq_last.dat[phase_d];
                ctrl_gt diff_q = gfl->vdq.dat[phase_q] - gfl->vdq_last.dat[phase_q];

                // damping filter
                gfl->vdq_ff_damping.dat[phase_d] =
                    ctl_step_biquad_filter(&gfl->filter_damping[phase_d], gfl->coef_ff_damping * diff_d);
                gfl->vdq_ff_damping.dat[phase_q] =
                    ctl_step_biquad_filter(&gfl->filter_damping[phase_q], gfl->coef_ff_damping * diff_q);

                ctl_vector2_copy(&gfl->vdq_last, &gfl->vdq);
            }
            else
            {
                gfl->vdq_ff_damping.dat[phase_d] = 0;
                gfl->vdq_ff_damping.dat[phase_q] = 0;
            }

            // mix all vdq up
            gfl->vdq_out.dat[phase_d] += gfl->vdq_ff_decouple.dat[phase_d] + gfl->vdq_ff_damping.dat[phase_d];
            gfl->vdq_out.dat[phase_q] += gfl->vdq_ff_decouple.dat[phase_q] + gfl->vdq_ff_damping.dat[phase_q];
        }

        // --- 3d. lead compensator ---
        if (gfl->flag_enable_lead_compensator)
        {
            gfl->vdq_out_comp.dat[phase_d] = ctl_step_lead(&gfl->lead_compensator[phase_d], gfl->vdq_out.dat[phase_d]);
            gfl->vdq_out_comp.dat[phase_q] = ctl_step_lead(&gfl->lead_compensator[phase_q], gfl->vdq_out.dat[phase_q]);
        }
        else
        {
            ctl_vector2_copy(&gfl->vdq_out_comp, &gfl->vdq_out);
        }

        // --- 3e. output inverse park Transformation ---
        ctl_ct_ipark2(&gfl->vdq_out_comp, &gfl->phasor, &gfl->vab_pos);

        gfl->vab0_out.dat[phase_alpha] = gfl->vab_pos.dat[phase_alpha] + gfl->vab0_ff_external.dat[phase_alpha];
        gfl->vab0_out.dat[phase_beta] = gfl->vab_pos.dat[phase_beta] + gfl->vab0_ff_external.dat[phase_beta];
        gfl->vab0_out.dat[phase_0] = gfl->vab0_ff_external.dat[phase_0];
    }
    else
    {
        gfl->vab0_out.dat[phase_alpha] = 0;
        gfl->vab0_out.dat[phase_beta] = 0;
        gfl->vab0_out.dat[phase_0] = 0;
    }
}

//////////////////////////////////////////////////////////////////////////
// Mode Setting Functions
//////////////////////////////////////////////////////////////////////////

/**
 * @brief Select a free-running voltage command. The mode change disables output, PLL and compensation.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 */
GMP_STATIC_INLINE void ctl_set_gfl_inv_openloop_mode(gfl_inv_ctrl_t* inv)
{
    inv->flag_enable_system = 0;
    inv->flag_enable_pll = 0;
    inv->flag_enable_offgrid = 1;
    inv->flag_enable_current_ctrl = 0;
    inv->flag_enable_decouple = 0;
    inv->flag_enable_active_damping = 0;
    inv->flag_enable_lead_compensator = 0;
}

/**
 * @brief Write the rotating-frame voltage command used in open-loop mode.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 * @param[in] vd d-axis voltage command in p.u.
 * @param[in] vq q-axis voltage command in p.u.
 */
GMP_STATIC_INLINE void ctl_set_gfl_inv_voltage_openloop(gfl_inv_ctrl_t* inv, ctrl_gt vd, ctrl_gt vq)
{
    inv->vdq_out.dat[phase_d] = vd;
    inv->vdq_out.dat[phase_q] = vq;
}

/**
 * @brief Select closed-loop current control. The mode change disables output, PLL and compensation.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 */
GMP_STATIC_INLINE void ctl_set_gfl_inv_current_mode(gfl_inv_ctrl_t* inv)
{
    inv->flag_enable_system = 0;
    inv->flag_enable_pll = 0;
    inv->flag_enable_offgrid = 1;
    inv->flag_enable_current_ctrl = 1;
    inv->flag_enable_decouple = 0;
    inv->flag_enable_active_damping = 0;
    inv->flag_enable_lead_compensator = 0;
}

/**
 * @brief Set the positive-sequence current target for the next enabled current tick.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 * @param[in] id d-axis current command in p.u.
 * @param[in] iq q-axis current command in p.u.
 */
GMP_STATIC_INLINE void ctl_set_gfl_inv_current(gfl_inv_ctrl_t* inv, ctrl_gt id, ctrl_gt iq)
{
    inv->idq_set.dat[phase_d] = id;
    inv->idq_set.dat[phase_q] = iq;
}

//////////////////////////////////////////////////////////////////////////
// Utility Functions
//////////////////////////////////////////////////////////////////////////

/**
 * @brief Compute active power from the most recent rotating-frame samples.
 * @param[in] inv GFL inverter state with controller-owned filter and PLL storage.
 * @return Active power Vd Id + Vq Iq in p.u.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_gfl_inv_Pout(gfl_inv_ctrl_t* inv)
{
    return ctl_add(ctl_mul(inv->vdq.dat[phase_d], inv->idq.dat[phase_d]),
                   ctl_mul(inv->vdq.dat[phase_q], inv->idq.dat[phase_q]));
}

/**
 * @brief Compute reactive power with the positive direction defined by Vq Id minus Vd Iq.
 * @param[in] inv GFL inverter state with controller-owned filter and PLL storage.
 * @return Reactive power Vq Id - Vd Iq in p.u.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_gfl_inv_Qout(gfl_inv_ctrl_t* inv)
{
    return ctl_sub(ctl_mul(inv->vdq.dat[phase_q], inv->idq.dat[phase_d]),
                   ctl_mul(inv->vdq.dat[phase_d], inv->idq.dat[phase_q]));
}

/**
 * @brief Select the internal ramp generator on the next enabled tick.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 */
GMP_STATIC_INLINE void ctl_set_gfl_inv_freerun(gfl_inv_ctrl_t* inv)
{
    inv->flag_enable_offgrid = 1;
}

/**
 * @brief Leave free-running mode. The external phasor takes priority over the PLL when selected.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 */
GMP_STATIC_INLINE void ctl_set_gfl_inv_grid_connect(gfl_inv_ctrl_t* inv)
{
    inv->flag_enable_offgrid = 0;
}

/**
 * @brief Add the configured inductive cross-coupling compensation during current control.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 */
GMP_STATIC_INLINE void ctl_enable_gfl_inv_decouple(gfl_inv_ctrl_t* inv)
{
    inv->flag_enable_decouple = 1;
}

/**
 * @brief Enable the capacitor-voltage damping path after configuring the LC filter.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 */
GMP_STATIC_INLINE void ctl_enable_gfl_inv_active_damp(gfl_inv_ctrl_t* inv)
{
    inv->flag_enable_active_damping = 1;
}

/**
 * @brief Enable phase lead on the d-q voltage command before inverse Park transformation.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 */
GMP_STATIC_INLINE void ctl_enable_gfl_inv_lead_compensator(gfl_inv_ctrl_t* inv)
{
    inv->flag_enable_lead_compensator = 1;
}

/**
 * @brief Read the most recent PLL q-axis voltage error.
 * @param[in] inv GFL inverter state with controller-owned filter and PLL storage.
 * @return Most recent q-axis voltage error in p.u.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_gfl_pll_error(gfl_inv_ctrl_t* inv)
{
#ifdef USING_DSOGI_PLL
    return inv->pll.srf_pll.e_error;
#else
    return inv->pll.e_error;
#endif // USING_DSOGI_PLL
}

/**
 * @brief Update the selected PLL on subsequent samples even while bridge output is disabled.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 */
GMP_STATIC_INLINE void ctl_enable_gfl_inv_pll(gfl_inv_ctrl_t* inv)
{
    inv->flag_enable_pll = 1;
}

/**
 * @brief Freeze the PLL state without changing the angle-source selection.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 */
GMP_STATIC_INLINE void ctl_disable_gfl_inv_pll(gfl_inv_ctrl_t* inv)
{
    inv->flag_enable_pll = 0;
}

/**
 * @brief Read the selected angle-source mode. This flag does not measure a breaker or PLL lock.
 * @param[in] inv GFL inverter state with controller-owned filter and PLL storage.
 * @return 0 in free-running mode and 1 otherwise.
 */
GMP_STATIC_INLINE fast_gt ctl_is_gfl_grid_connected(gfl_inv_ctrl_t* inv)
{
    if (inv->flag_enable_offgrid)
        return 0;
    else
        return 1;
}

/**
 * @brief Enable bridge voltage calculation after mode selection and feedback attachment.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 */
GMP_STATIC_INLINE void ctl_enable_gfl_inv(gfl_inv_ctrl_t* inv)
{
    inv->flag_enable_system = 1;
}

/**
 * @brief Inhibit the bridge voltage request on the next tick. Sampling and PLL updates remain available.
 * @param[in,out] inv GFL inverter state with controller-owned filter and PLL storage.
 */
GMP_STATIC_INLINE void ctl_disable_gfl_inv(gfl_inv_ctrl_t* inv)
{
    inv->flag_enable_system = 0;
}

/**
 * @brief Read the latest integrated PLL angle regardless of the active frame source.
 * @param[in] inv GFL inverter state with controller-owned filter and PLL storage.
 * @return Electrical angle in turns, 1.0 == 2*pi rad.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_gfl_inv_pll_theta(gfl_inv_ctrl_t* inv)
{
#ifdef USING_DSOGI_PLL
    return inv->pll.srf_pll.theta;
#else
    return inv->pll.theta;
#endif // USING_DSOGI_PLL
}

/**
 * @brief Copy the phasor used by the PLL for the most recent voltage transformation.
 * @param[in] inv GFL inverter state with controller-owned filter and PLL storage.
 * @param[out] phasor Unit phasor containing sine and cosine of the electrical angle.
 */
GMP_STATIC_INLINE void ctl_get_gfl_inv_pll_phasor(gfl_inv_ctrl_t* inv, vector2_gt* phasor)
{
#ifdef USING_DSOGI_PLL
    ctl_vector2_copy(phasor, &inv->pll.srf_pll.phasor);
#else
    ctl_vector2_copy(phasor, &inv->pll.phasor);
#endif // USING_DSOGI_PLL
}


#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_THREE_PHASE_DC_AC_H_

/**
 * @}
 */
