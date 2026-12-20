/**
 * @file inv_gfm_virtual_impedance.h
 * @brief Grid-forming d-q virtual impedance correction and voltage limits.
 */

#ifndef _FILE_DP_INV_GFM_VIRTUAL_IMPEDANCE_H_
#define _FILE_DP_INV_GFM_VIRTUAL_IMPEDANCE_H_

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/basic/saturation.h>
#include <ctl/math_block/coordinate/coord_trans.h>

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief Runtime d-q current input and impedance-corrected voltage request. */
typedef struct _tag_inv_gfm_virtual_impedance
{
    ctl_vector2_t* idq; /**< Measured d-q output current in p.u. */
    ctl_vector2_t vdq_base; /**< Uncompensated d-q voltage command in p.u. */
    ctl_vector2_t vdq_ref; /**< Generated d-q voltage reference in p.u. */
    ctrl_gt resistance_pu; /**< Nonnegative virtual series resistance in p.u. */
    ctrl_gt reactance_pu; /**< Virtual series reactance in p.u. */
    ctrl_gt voltage_limit; /**< Voltage vector magnitude limit in p.u. Zero disables the limit. */
    fast_gt flag_enable; /**< Nonzero enables the control action. */
} inv_gfm_virtual_impedance_t;

/** @brief Series impedance and output magnitude limit. */
typedef struct _tag_inv_gfm_virtual_impedance_init
{
    parameter_gt resistance_pu; /**< Nonnegative virtual series resistance in p.u. */
    parameter_gt reactance_pu; /**< Virtual series reactance in p.u. */
    parameter_gt voltage_limit; /**< Voltage vector magnitude limit in p.u. Zero disables the limit. */
} inv_gfm_virtual_impedance_init_t;

/**
 * @brief Configure the d-q impedance and optional magnitude limit with voltage-drop correction disabled.
 * @param[in,out] impedance Virtual impedance state with stored d-q base and output voltages.
 * @param[in] init Virtual resistance, reactance and voltage limit in p.u.
 */
void ctl_init_inv_gfm_virtual_impedance(
    inv_gfm_virtual_impedance_t* impedance,
    const inv_gfm_virtual_impedance_init_t* init);

/**
 * @brief Bind the inverter output current in the voltage reference frame.
 * @param[in,out] impedance Virtual impedance state with stored d-q base and output voltages.
 * @param[in] idq Live d-q output current in p.u. in the selected electrical frame.
 */
GMP_STATIC_INLINE void ctl_attach_inv_gfm_virtual_impedance(
    inv_gfm_virtual_impedance_t* impedance, ctl_vector2_t* idq)
{
    gmp_ctl_assert(impedance);
    impedance->idq = idq;
}

/**
 * @brief Store the d-q voltage command before the virtual drop.
 * @param[in,out] impedance Virtual impedance state with stored d-q base and output voltages.
 * @param[in] vd d-axis voltage command in p.u.
 * @param[in] vq q-axis voltage command in p.u.
 */
GMP_STATIC_INLINE void ctl_set_inv_gfm_virtual_impedance_base(
    inv_gfm_virtual_impedance_t* impedance, ctrl_gt vd, ctrl_gt vq)
{
    impedance->vdq_base.dat[phase_d] = vd;
    impedance->vdq_base.dat[phase_q] = vq;
}

/**
 * @brief Restore the unmodified base voltage without erasing its reference.
 * @param[in,out] impedance Virtual impedance state with stored d-q base and output voltages.
 */
GMP_STATIC_INLINE void ctl_clear_inv_gfm_virtual_impedance(
    inv_gfm_virtual_impedance_t* impedance)
{
    ctl_vector2_copy(&impedance->vdq_ref, &impedance->vdq_base);
}

/**
 * @brief Subtract the complex impedance drop on subsequent samples.
 * @param[in,out] impedance Virtual impedance state with stored d-q base and output voltages.
 */
GMP_STATIC_INLINE void ctl_enable_inv_gfm_virtual_impedance(
    inv_gfm_virtual_impedance_t* impedance)
{
    impedance->flag_enable = 1;
}

/**
 * @brief Bypass the impedance drop while retaining the output magnitude limit.
 * @param[in,out] impedance Virtual impedance state with stored d-q base and output voltages.
 */
GMP_STATIC_INLINE void ctl_disable_inv_gfm_virtual_impedance(
    inv_gfm_virtual_impedance_t* impedance)
{
    impedance->flag_enable = 0;
}

/**
 * @brief Calculate the d-q voltage request once per sample, then apply the magnitude bound.
 * @details Supply current in the same frame as the base voltage even in bypass. The enabled calculation is Vref
 * = Vbase - (R + jX) I. A positive voltage_limit bounds the vector in either mode.
 * @param[in,out] impedance Virtual impedance state with stored d-q base and output voltages.
 */
GMP_STATIC_INLINE void ctl_step_inv_gfm_virtual_impedance(
    inv_gfm_virtual_impedance_t* impedance)
{
    ctrl_gt magnitude_sq;
    ctrl_gt scale;

    gmp_ctl_assert(impedance);
    gmp_ctl_assert(impedance->idq);

    if (impedance->flag_enable)
    {
        /* V* = Vbase - (R + jX) I in the active synchronous frame. */
        impedance->vdq_ref.dat[phase_d] =
            impedance->vdq_base.dat[phase_d] -
            ctl_mul(impedance->resistance_pu, impedance->idq->dat[phase_d]) +
            ctl_mul(impedance->reactance_pu, impedance->idq->dat[phase_q]);
        impedance->vdq_ref.dat[phase_q] =
            impedance->vdq_base.dat[phase_q] -
            ctl_mul(impedance->resistance_pu, impedance->idq->dat[phase_q]) -
            ctl_mul(impedance->reactance_pu, impedance->idq->dat[phase_d]);
    }
    else
    {
        ctl_vector2_copy(&impedance->vdq_ref, &impedance->vdq_base);
    }

    magnitude_sq = ctl_vector2_mag_sq(&impedance->vdq_ref);
    if ((impedance->voltage_limit > 0) &&
        (magnitude_sq > ctl_mul(impedance->voltage_limit,
                                impedance->voltage_limit)))
    {
        scale = ctl_div(impedance->voltage_limit, ctl_sqrt(magnitude_sq));
        impedance->vdq_ref.dat[phase_d] =
            ctl_mul(impedance->vdq_ref.dat[phase_d], scale);
        impedance->vdq_ref.dat[phase_q] =
            ctl_mul(impedance->vdq_ref.dat[phase_q], scale);
    }
}

#ifdef __cplusplus
}
#endif

#endif
