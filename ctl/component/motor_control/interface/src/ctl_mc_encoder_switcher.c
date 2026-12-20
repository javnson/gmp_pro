/**
 * @file ctl_mc_encoder_switcher.c
 * @brief Mc encoder switcher implementation.
 */

#include <ctl/math_block/gmp_math.h>

#include <ctl/component/motor_control/interface/encoder_switcher.h>

/*
 * Initializes the angle switcher context to safe defaults.
 */
void ctl_init_angle_switcher(ctl_angle_switcher_t* ctx, parameter_gt transition_time_s,
                             parameter_gt isr_frequency_hz)
{
    ctx->src_a = NULL;
    ctx->src_b = NULL;
    ctx->spd_a = NULL;
    ctx->spd_b = NULL;
    ctx->out_enc.position = CTL_CTRL_CONST_ZERO;
    ctx->out_enc.elec_position = CTL_CTRL_CONST_ZERO;
    ctx->out_enc.revolutions = 0;
    ctx->out_spd.speed = CTL_CTRL_CONST_ZERO;
    ctx->state = ANGLE_SWITCH_IDLE_A;
    ctx->weight = CTL_CTRL_CONST_ZERO;
    ctx->transition_progress = CTL_CTRL_CONST_1;
    ctx->angle_offset_pu = CTL_CTRL_CONST_ZERO;
    ctx->transition_speed_start = CTL_CTRL_CONST_ZERO;
    ctx->speed_match_enter_pu = CTL_CTRL_CONST_ZERO;
    ctx->speed_match_exit_pu = CTL_CTRL_CONST_ZERO;
    ctx->qualify_ticks_required = 1U;
    ctx->qualify_ticks = 0U;
    ctx->flag_speed_qualification = 0;
    ctx->requested_source_b = 0;
    ctx->request_pending = 0;
    ctl_set_angle_switcher_duration(ctx, transition_time_s, isr_frequency_hz);
}
