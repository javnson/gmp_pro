/**
 * @file ctl_dp_gfm_virtual_impedance.c
 * @brief Grid-forming d-q virtual impedance correction and voltage limits.
 */

#include <ctl/math_block/gmp_math.h>

#include <ctl/component/digital_power/inv/inv_gfm_virtual_impedance.h>

/**
 * @brief Configure the d-q impedance and optional magnitude limit with voltage-drop correction disabled.
 * @param[in,out] impedance Virtual impedance state with stored d-q base and output voltages.
 * @param[in] init Virtual resistance, reactance and voltage limit in p.u.
 */
void ctl_init_inv_gfm_virtual_impedance(
    inv_gfm_virtual_impedance_t* impedance,
    const inv_gfm_virtual_impedance_init_t* init)
{
    gmp_ctl_assert(impedance);
    gmp_ctl_assert(init);
    gmp_ctl_assert(init->resistance_pu >= 0.0f);
    gmp_ctl_assert(init->voltage_limit >= 0.0f);

    impedance->idq = NULL;
    impedance->resistance_pu = param2ctrl(init->resistance_pu);
    impedance->reactance_pu = param2ctrl(init->reactance_pu);
    impedance->voltage_limit = param2ctrl(init->voltage_limit);
    ctl_vector2_clear(&impedance->vdq_base);
    ctl_vector2_clear(&impedance->vdq_ref);
    impedance->flag_enable = 0;
}
