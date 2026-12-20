/**
 * @file imfoc_core.h
 * @brief Standalone induction-motor d/q current-loop core.
 *
 * @details This module is the ACIM peer of `mc_foc_core_t`. It owns only the
 * high-frequency current loop: sampling, Clarke/Park transforms, d/q PI,
 * ACIM feedforward, voltage limiting, anti-windup and inverse Park transform.
 * Flux/speed observers and mechanical controllers are deliberately external.
 *
 * @warning An ACIM has two independent position domains. Shaft rotor position
 * belongs to the mechanical loop. This current core must receive rotor-FLUX
 * position and synchronous electrical speed. Passing raw encoder rotor angle
 * to `field_pos_if` omits slip angle and breaks field orientation.
 */

#ifndef _FILE_IM_IFOC_CORE_H_
#define _FILE_IM_IFOC_CORE_H_

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/complex/dq_pi.h>
#include <ctl/component/intrinsic/discrete/discrete_filter.h>
#include <ctl/component/motor_control/consultant/acim_consultant.h>
#include <ctl/component/motor_control/consultant/pu_consultant.h>
#include <ctl/component/motor_control/interface/motor_universal_interface.h>
#include <ctl/math_block/coordinate/coord_trans.h>

#ifdef __cplusplus
extern "C"
{
#endif

#ifndef MC_CURRENT_SAMPLE_PHASE_MODE
/**
 * @brief Number of phase-current samples available for current reconstruction.
 */
#define MC_CURRENT_SAMPLE_PHASE_MODE (3)
#endif

/**
 * @brief Configuration required to initialize the IM IFOC.
 */
typedef struct _tag_im_ifoc_init
{
    parameter_gt fs; //!< Control update rate in Hz.
    parameter_gt v_bus; //!< Nominal DC bus voltage in V.
    parameter_gt v_phase_limit; //!< RMS phase voltage limit in V, converted to a peak before normalization.
    parameter_gt v_base; //!< Voltage base in V.
    parameter_gt i_base; //!< Base current in A.
    parameter_gt freq_base; //!< Base frequency in Hz.
    parameter_gt spd_base; //!< Mechanical base in krpm; fallback when freq_base is zero.
    parameter_gt pole_pairs; //!< Number of motor pole pairs.

    parameter_gt mtr_Rs; //!< Stator phase resistance in ohms.
    parameter_gt mtr_Rr; //!< Rotor resistance referred to the stator in ohms.
    parameter_gt mtr_Ls; //!< Stator self-inductance in H.
    parameter_gt mtr_Lr; //!< Rotor self-inductance referred to the stator in H.
    parameter_gt mtr_Lm; //!< Magnetizing inductance in H.
    parameter_gt current_loop_bw; //!< Zero selects delay-based automatic bandwidth.
} im_ifoc_init_t;

/**
 * @brief IM IFOC controller data and operating state.
 */
typedef struct _tag_im_ifoc_ctrl
{
    uint32_t isr_tick; //!< Control interrupt count.

    tri_adc_ift* adc_iuvw; //!< Three-phase current acquisition interface.
    adc_ift* adc_udc; //!< DC bus voltage acquisition interface.
    rotation_ift* field_pos_if;       //!< Rotor-flux angle, never raw shaft angle.
    velocity_ift* synchronous_spd_if; //!< Synchronous electrical speed paired with field angle.

    ctrl_gt magnetizing_current_pu; //!< External i_md = psi_r/Lm, normalized by stator-current base.
    ctl_vector2_t vdq_ff;           //!< Optional user voltage feedforward in d/q PU.
    ctl_vector2_t idq_ref; //!< D-q current reference.
    ctl_vector2_t vdq_ref;          //!< Open-loop d/q command when current control is disabled.

    ctrl_gt udc; //!< Measured DC bus voltage in p.u.
    ctl_vector3_t iuvw; //!< Simultaneous three-phase current feedback in p.u.
    ctl_vector3_t iab0; //!< Stationary alpha, beta and zero-sequence current components in p.u.
    ctl_vector3_t idq0; //!< Measured d, q and zero-sequence currents in the synchronous frame, in p.u.
    ctl_vector2_t phasor; //!< Cosine and sine of the electrical rotor-flux angle.

    ctl_vector2_t vdq_ctrl_out; //!< Voltage command from the d- and q-axis current controllers in p.u.
    ctl_vector2_t vdq_decouple; //!< Cross-coupling compensation voltages in p.u.
    ctl_vector3_t vdq_out; //!< Combined synchronous-frame voltage command in p.u.
    ctl_vector2_t vdq_out_bus_compensator; //!< Voltage command after DC bus compensation in p.u.
    ctl_vector2_t vdq_out_sat; //!< Voltage command after magnitude limiting in p.u.
    ctl_vector3_t vab0; //!< Stationary alpha, beta and zero-sequence voltage commands in p.u.

    ctl_filter_IIR1_t filter_iuvw[3]; //!< One input filter per phase current, in U, V, W order.
    ctl_filter_IIR1_t filter_udc; //!< DC bus voltage measurement filter.
    ctl_dq_pi_t idq_ctrl; //!< D-q current controller.

    ctrl_gt sf_dec_lsigma;  //!< sigma*Ls*Wbase*Ibase/Vbase.
    ctrl_gt sf_dec_backemf; //!< (Lm^2/Lr)*Wbase*Ibase/Vbase.
    ctrl_gt max_vs_mag; //!< Circular limit on the d-q voltage vector magnitude in p.u.
    ctrl_gt max_vs_mag_sq; //!< Squared d-q voltage magnitude limit in p.u. squared.
    ctrl_gt max_vs_rect; //!< Independent voltage limit for each d-q axis in p.u.
    ctrl_gt max_dcbus_voltage; //!< Nominal bus voltage divided by the stator voltage base, used for feedforward scaling.

    fast_gt flag_enable_current_ctrl; //!< Nonzero when enable current controller is active.
    fast_gt flag_enable_decouple; //!< Nonzero enables d-q cross-coupling compensation.
    fast_gt flag_enable_bus_compensation; //!< Nonzero compensates the voltage command for DC bus variation.
    fast_gt flag_enable_vdq_feedforward; //!< Nonzero adds the external d-q feedforward voltage to the controller output.
} im_ifoc_ctrl_t;

/**
 * @brief Tune and initialize the IM IFOC.
 * @param[out] mc IM IFOC controller instance.
 * @param[in] init Initialization parameters read during configuration.
 */
void ctl_autotune_and_init_im_ifoc(im_ifoc_ctrl_t* mc, const im_ifoc_init_t* init);

/**
 * @brief Tune and initialize the IM IFOC consultant.
 * @param[out] mc IM IFOC controller instance.
 * @param[in] motor Motor parameters in the specified machine model.
 * @param[in] pu Per-unit bases shared by the controller and the plant.
 * @param[in] fs Control update rate in Hz.
 * @param[in] v_bus Nominal DC bus voltage in V.
 * @param[in] v_phase_limit RMS phase voltage limit in V, converted to a peak before normalization.
 * @param[in] current_loop_bw Desired current loop bandwidth.
 */
void ctl_autotune_and_init_im_ifoc_consultant(im_ifoc_ctrl_t* mc, const ctl_consultant_im_t* motor,
                                              const ctl_consultant_pu_im_t* pu, parameter_gt fs,
                                              parameter_gt v_bus, parameter_gt v_phase_limit,
                                              parameter_gt current_loop_bw);

/**
 * @brief Set the IM IFOC saturation.
 * @param[in,out] mc IM IFOC controller instance.
 * @param[in] volt_rect_pu Absolute voltage limit per axis in p.u.
 * @param[in] volt_circle_pu Voltage vector magnitude limit in p.u.
 */
void ctl_set_im_ifoc_saturation(im_ifoc_ctrl_t* mc, parameter_gt volt_rect_pu, parameter_gt volt_circle_pu);

/**
 * @brief Bind the phase-current and DC bus measurements and the synchronous frame interfaces.
 * @param[in,out] mc IM IFOC controller instance.
 * @param[in] iuvw Retained ADC interface for U, V and W phase currents in p.u.
 * @param[in] udc Retained ADC interface for DC bus voltage in p.u.
 * @param[in] field_position Retained rotor-flux electrical angle feedback in turns.
 * @param[in] synchronous_speed Retained synchronous electrical speed feedback in p.u.
 */
GMP_STATIC_INLINE void ctl_attach_im_ifoc_port(im_ifoc_ctrl_t* mc, tri_adc_ift* iuvw, adc_ift* udc,
                                               rotation_ift* field_position,
                                               velocity_ift* synchronous_speed)
{
    gmp_ctl_assert(mc && iuvw && udc && field_position);
    mc->adc_iuvw = iuvw;
    mc->adc_udc = udc;
    mc->field_pos_if = field_position;
    mc->synchronous_spd_if = synchronous_speed;
}

/**
 * @brief Reset the IM IFOC.
 * @param[in,out] mc IM IFOC controller instance.
 */
GMP_STATIC_INLINE void ctl_clear_im_ifoc(im_ifoc_ctrl_t* mc)
{
    int i;
    for (i = 0; i < 3; ++i) ctl_clear_filter_iir1(&mc->filter_iuvw[i]);
    ctl_clear_filter_iir1(&mc->filter_udc);
    ctl_clear_dq_pi(&mc->idq_ctrl);
    ctl_vector2_clear(&mc->vdq_ff);
    /* User references intentionally survive a dynamic-state reset, matching
     * foc_core. BUILD_LEVEL installs them before ctl_enable_pwm() clears the
     * controller for a bumpless start. */
    ctl_vector3_clear(&mc->iuvw);
    ctl_vector3_clear(&mc->iab0);
    ctl_vector3_clear(&mc->idq0);
    ctl_vector2_clear(&mc->phasor);
    ctl_vector2_clear(&mc->vdq_ctrl_out);
    ctl_vector2_clear(&mc->vdq_decouple);
    ctl_vector3_clear(&mc->vdq_out);
    ctl_vector2_clear(&mc->vdq_out_bus_compensator);
    ctl_vector2_clear(&mc->vdq_out_sat);
    ctl_vector3_clear(&mc->vab0);
    mc->magnetizing_current_pu = CTL_CTRL_CONST_ZERO;
    mc->udc = CTL_CTRL_CONST_ZERO;
    mc->isr_tick = 0;
}

/**
 * @brief Enable the IM IFOC.
 * @param[in,out] mc IM IFOC controller instance.
 */
GMP_STATIC_INLINE void ctl_enable_im_ifoc(im_ifoc_ctrl_t* mc) { mc->flag_enable_current_ctrl = 1; }
/**
 * @brief Disable the IM IFOC.
 * @param[in,out] mc IM IFOC controller instance.
 */
GMP_STATIC_INLINE void ctl_disable_im_ifoc(im_ifoc_ctrl_t* mc) { mc->flag_enable_current_ctrl = 0; }
/**
 * @brief Enable the IM IFOC decouple.
 * @param[in,out] mc IM IFOC controller instance.
 */
GMP_STATIC_INLINE void ctl_enable_im_ifoc_decouple(im_ifoc_ctrl_t* mc) { mc->flag_enable_decouple = 1; }
/**
 * @brief Disable the IM IFOC decouple.
 * @param[in,out] mc IM IFOC controller instance.
 */
GMP_STATIC_INLINE void ctl_disable_im_ifoc_decouple(im_ifoc_ctrl_t* mc) { mc->flag_enable_decouple = 0; }
/**
 * @brief Enable the IM IFOC bus compensation.
 * @param[in,out] mc IM IFOC controller instance.
 */
GMP_STATIC_INLINE void ctl_enable_im_ifoc_bus_compensation(im_ifoc_ctrl_t* mc) { mc->flag_enable_bus_compensation = 1; }
/**
 * @brief Disable the IM IFOC bus compensation.
 * @param[in,out] mc IM IFOC controller instance.
 */
GMP_STATIC_INLINE void ctl_disable_im_ifoc_bus_compensation(im_ifoc_ctrl_t* mc) { mc->flag_enable_bus_compensation = 0; }
/**
 * @brief Enable the IM IFOC d-q voltage feedforward.
 * @param[in,out] mc IM IFOC controller instance.
 */
GMP_STATIC_INLINE void ctl_enable_im_ifoc_vdq_ff(im_ifoc_ctrl_t* mc) { mc->flag_enable_vdq_feedforward = 1; }
/**
 * @brief Disable the IM IFOC d-q voltage feedforward.
 * @param[in,out] mc IM IFOC controller instance.
 */
GMP_STATIC_INLINE void ctl_disable_im_ifoc_vdq_ff(im_ifoc_ctrl_t* mc) { mc->flag_enable_vdq_feedforward = 0; }

/**
 * @brief Set the IM IFOC reference.
 * @param[in,out] mc IM IFOC controller instance.
 * @param[in] id_ref Direct-axis current reference in p.u.
 * @param[in] iq_ref Quadrature-axis current reference in p.u.
 */
GMP_STATIC_INLINE void ctl_set_im_ifoc_ref(im_ifoc_ctrl_t* mc, ctrl_gt id_ref, ctrl_gt iq_ref)
{
    mc->idq_ref.dat[phase_d] = id_ref;
    mc->idq_ref.dat[phase_q] = iq_ref;
}

/**
 * @brief Set the IM IFOC d-q voltage reference.
 * @param[in,out] mc IM IFOC controller instance.
 * @param[in] vd Direct-axis voltage in p.u.
 * @param[in] vq Quadrature-axis voltage in p.u.
 */
GMP_STATIC_INLINE void ctl_set_im_ifoc_vdq_ref(im_ifoc_ctrl_t* mc, ctrl_gt vd, ctrl_gt vq)
{
    mc->vdq_ref.dat[phase_d] = vd;
    mc->vdq_ref.dat[phase_q] = vq;
}

/**
 * @brief Set the IM IFOC magnetizing current.
 * @param[in,out] mc IM IFOC controller instance.
 * @param[in] i_md_pu Direct-axis magnetizing current in p.u.
 */
GMP_STATIC_INLINE void ctl_set_im_ifoc_magnetizing_current(im_ifoc_ctrl_t* mc, ctrl_gt i_md_pu)
{
    mc->magnetizing_current_pu = i_md_pu;
}

/**
 * @brief Update indirect field orientation and current feedback at the configured interrupt rate.
 * @param[in,out] mc IM IFOC controller instance.
 */
GMP_STATIC_INLINE void ctl_step_im_ifoc(im_ifoc_ctrl_t* mc)
{
    ctl_vector2_t total_ff;
    ctl_vector2_t limit_max;
    ctl_vector2_t limit_min;
    ctrl_gt v_scale = CTL_CTRL_CONST_1;

    gmp_ctl_assert(mc->adc_iuvw && mc->adc_udc && mc->field_pos_if);
    ++mc->isr_tick;
    ctl_set_phasor_via_angle(mc->field_pos_if->elec_position, &mc->phasor);

#if MC_CURRENT_SAMPLE_PHASE_MODE == 3
    mc->iuvw.dat[phase_U] = ctl_step_filter_iir1(&mc->filter_iuvw[phase_U], mc->adc_iuvw->value.dat[phase_A]);
    mc->iuvw.dat[phase_V] = ctl_step_filter_iir1(&mc->filter_iuvw[phase_V], mc->adc_iuvw->value.dat[phase_B]);
    mc->iuvw.dat[phase_W] = ctl_step_filter_iir1(&mc->filter_iuvw[phase_W], mc->adc_iuvw->value.dat[phase_C]);
    ctl_ct_clarke(&mc->iuvw, &mc->iab0);
#else
    mc->iuvw.dat[phase_U] = ctl_step_filter_iir1(&mc->filter_iuvw[phase_U], mc->adc_iuvw->value.dat[phase_A]);
    mc->iuvw.dat[phase_V] = ctl_step_filter_iir1(&mc->filter_iuvw[phase_V], mc->adc_iuvw->value.dat[phase_B]);
    ctl_ct_clarke_2ph((ctl_vector2_t*)&mc->iuvw, (ctl_vector2_t*)&mc->iab0);
    mc->iab0.dat[phase_0] = CTL_CTRL_CONST_ZERO;
#endif
    mc->udc = ctl_step_filter_iir1(&mc->filter_udc, mc->adc_udc->value);
    ctl_ct_park(&mc->iab0, &mc->phasor, &mc->idq0);

    ctl_vector2_clear(&mc->vdq_decouple);
    if (mc->flag_enable_decouple)
    {
        gmp_ctl_assert(mc->synchronous_spd_if);
        mc->vdq_decouple.dat[phase_d] =
            -ctl_mul(mc->synchronous_spd_if->speed,
                     ctl_mul(mc->sf_dec_lsigma, mc->idq0.dat[phase_q]));
        mc->vdq_decouple.dat[phase_q] =
            ctl_mul(mc->synchronous_spd_if->speed,
                    ctl_mul(mc->sf_dec_lsigma, mc->idq0.dat[phase_d]) +
                        ctl_mul(mc->sf_dec_backemf, mc->magnetizing_current_pu));
    }
    ctl_vector2_copy(&total_ff, &mc->vdq_decouple);
    if (mc->flag_enable_vdq_feedforward)
        ctl_vector2_add(&total_ff, &total_ff, &mc->vdq_ff);

    if (mc->flag_enable_current_ctrl)
    {
        ctl_step_dq_pi(&mc->idq_ctrl, &mc->idq_ref, (ctl_vector2_t*)&mc->idq0, &total_ff, &mc->vdq_ref);
        ctl_vector2_copy(&mc->vdq_ctrl_out, &mc->idq_ctrl.ctrl_out);
    }
    else
    {
        ctl_vector2_add((ctl_vector2_t*)&mc->vdq_out, &mc->vdq_ref, &total_ff);
        ctl_vector2_sat_circle_sq((ctl_vector2_t*)&mc->vdq_out, (ctl_vector2_t*)&mc->vdq_out,
                                  mc->max_vs_mag_sq);
        ctl_vector2_copy(&mc->vdq_ref, (ctl_vector2_t*)&mc->vdq_out);
    }

    ctl_vector2_copy((ctl_vector2_t*)&mc->vdq_out, &mc->vdq_ref);
    if (mc->flag_enable_bus_compensation)
    {
        v_scale = (mc->udc > CTL_CTRL_CONST_1_OVER_2) ? ctl_div(mc->max_dcbus_voltage, mc->udc)
                                               : mc->max_dcbus_voltage;
    }
    mc->vdq_out_bus_compensator.dat[phase_d] = ctl_mul(mc->vdq_out.dat[phase_d], v_scale);
    mc->vdq_out_bus_compensator.dat[phase_q] = ctl_mul(mc->vdq_out.dat[phase_q], v_scale);

    ctl_vector2_copy(&mc->vdq_out_sat, &mc->vdq_out_bus_compensator);
    ctl_vector2_sat_circle_sq(&mc->vdq_out_sat, &mc->vdq_out_sat, mc->max_vs_mag_sq);
    limit_max.dat[0] = limit_max.dat[1] = mc->max_vs_rect;
    limit_min.dat[0] = limit_min.dat[1] = -mc->max_vs_rect;
    ctl_vector2_sat_rect(&mc->vdq_out_sat, &mc->vdq_out_sat, &limit_max, &limit_min);
    mc->vdq_out.dat[phase_d] = mc->vdq_out_sat.dat[phase_d];
    mc->vdq_out.dat[phase_q] = mc->vdq_out_sat.dat[phase_q];
    mc->vdq_out.dat[phase_0] = CTL_CTRL_CONST_ZERO;
    ctl_ct_ipark(&mc->vdq_out, &mc->phasor, &mc->vab0);
}

#ifdef __cplusplus
}
#endif

#endif
