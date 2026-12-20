/**
 * @file dsa_dl_scope.h
 * @brief Single-shot, one-to-four-channel float recorder with an optional publication callback.
 * @details The application supplies the sampling clock by calling a step function. All storage is
 * caller-owned. Serialize configuration, rearming and access to the capture in the application.
 */
#pragma once

#include "dsa_trigger.h"

/**
 * @brief Workspace size in float elements, including private trigger history.
 * @param[in] channels Number of channels from one to four.
 * @param[in] depth Samples retained per channel. The result must fit uint32_t.
 * @return Required number of float elements.
 */
#define CTL_DSA_DL_SCOPE_STORAGE_ELEMENTS(channels, depth) (2UL * (uint32_t)(channels) * (uint32_t)(depth))

/** @brief Acquisition phases observed by the sampling task. */
typedef enum
{
    CTL_SCOPE_WAITING,   /**< Waiting for a trigger with sufficient history. */
    CTL_SCOPE_CAPTURING, /**< Recording post-trigger samples. */
    CTL_SCOPE_READY      /**< Capture held until the application rearms it. */
} ctl_scope_state_t;

/**
 * @brief Notify the application synchronously on completion of a capture.
 * @param[in,out] context Application context associated with the scope.
 * @param[in] data Channel-major sample array, stable until rearmed.
 * @param[in] channels Number of valid channels in the array.
 * @param[in] depth Number of valid samples per channel.
 * @param[in] generation Number of captures completed, modulo 2^32.
 * @note If stepping inside an interrupt, keep this callback bounded and nonblocking.
 */
typedef void (
    *ctl_scope_publish_t)(void* context, const float* data, uint16_t channels, uint32_t depth, uint32_t generation);

/**
 * @brief Per-instance acquisition state.
 * @note Stop sampling before changing trigger or divider settings and rearm before the next sample.
 * Use the initializer to change the workspace or channel count.
 */
typedef struct
{
    float* buffer;               /**< Output samples at channel times depth plus sample index. */
    float* history;              /**< Private circular buffer, distinct from the published samples. */
    uint32_t depth;              /**< Samples per channel. */
    uint16_t channels;           /**< Channel count fixed at initialization. */
    uint32_t sample_rate_hz;     /**< Input sampling rate before decimation, in Hz. */
    uint32_t generation;         /**< Completed captures, modulo 2^32. */
    uint32_t write_index;        /**< Next history or output slot. */
    uint32_t history_count;      /**< Number of valid history samples per channel. */
    uint32_t pretrigger_samples; /**< Number of samples retained before the trigger. */
    uint16_t trigger_channel;    /**< Zero-based trigger source. */
    uint16_t sample_divider;     /**< Number of skipped calls after each sampled input. */
    uint16_t skipped;            /**< Remaining calls to skip. */
    ctl_dsa_trigger_t trigger;   /**< Edge, level and auto-timeout in decimated samples. */
    ctl_scope_state_t state;     /**< Current acquisition phase. */
    ctl_scope_publish_t publish; /**< Optional callback on transition to ready. */
    void* context;               /**< Application context passed to publish. */
} ctl_dsa_dl_scope_t;

/**
 * @brief Validate the trigger configuration before indexing a sample or the history.
 * @param[in] scope Recorder with storage and channel dimensions set by the initializer.
 * @return One for a valid configuration, otherwise zero.
 */
static inline fast_gt ctl_dsa_dl_scope_valid(const ctl_dsa_dl_scope_t* scope)
{
    return scope && scope->buffer && scope->history && scope->trigger_channel < scope->channels &&
           scope->pretrigger_samples < scope->depth &&
           (unsigned)scope->trigger.option <= DSA_TRIGGER_OPTION_FALLING_EDGE_AUTO;
}

/**
 * @brief Reinitialize acquisition, preserving configuration, generation and callback.
 * @param[in,out] scope Initialized recorder.
 * @return One on success or zero on invalid trigger settings.
 */
static inline fast_gt ctl_dsa_dl_scope_arm(ctl_dsa_dl_scope_t* scope)
{
    if (!ctl_dsa_dl_scope_valid(scope))
        return 0;
    ctl_clear_dsa_trigger(&scope->trigger);
    scope->trigger.flag_is_first_step = 1;
    scope->trigger.flag_is_force_trigger = 0;
    scope->write_index = 0;
    scope->history_count = 0;
    scope->skipped = 0;
    scope->state = CTL_SCOPE_WAITING;
    return 1;
}

/**
 * @brief Configure and arm a recorder for a rising edge at zero on the first channel.
 * @param[out] scope Recorder with a default trigger position of half the capture depth.
 * @param[in,out] workspace Contiguous storage for published samples and private history.
 * @param[in] workspace_elements Element count, a positive multiple of twice the channel count.
 * @param[in] channels Number of synchronous inputs from one through four.
 * @param[in] sample_rate_hz Undivided sampling rate in Hz.
 * @return One on success, zero for invalid arguments.
 */
static inline fast_gt ctl_init_dsa_dl_scope_workspace(ctl_dsa_dl_scope_t* scope,
    float* workspace,
    uint32_t workspace_elements,
    uint16_t channels,
    uint32_t sample_rate_hz)
{
    if (!scope || !workspace || !channels || channels > 4 || !sample_rate_hz || !workspace_elements ||
        workspace_elements % (2U * channels) != 0)
        return 0;
    scope->channels = channels;
    scope->depth = workspace_elements / (2U * channels);
    scope->sample_rate_hz = sample_rate_hz;
    scope->generation = 0;
    scope->sample_divider = 0;
    scope->trigger_channel = 0;
    scope->pretrigger_samples = scope->depth / 2U;
    scope->buffer = workspace;
    scope->history = workspace + workspace_elements / 2U;
    scope->publish = NULL;
    scope->context = NULL;
    scope->trigger.option = DSA_TRIGGER_OPTION_RISING_EDGE;
    scope->trigger.trigger_level = 0.0f;
    scope->trigger.auto_timeout_ticks = sample_rate_hz;
    return ctl_dsa_dl_scope_arm(scope);
}

/**
 * @brief Process one input tuple on the caller's sampling clock.
 * @param[in,out] scope Initialized recorder.
 * @param[in] channels Simultaneous samples in channel order.
 * @param[in] channel_count Number of supplied samples. Short tuples are ignored.
 * @note The trigger call also copies the pre-trigger history. Allow for that cost in an ISR.
 */
static inline void ctl_step_dsa_dl_scope(ctl_dsa_dl_scope_t* scope, const float* channels, uint16_t channel_count)
{
    if (!channels || !ctl_dsa_dl_scope_valid(scope) || scope->state == CTL_SCOPE_READY ||
        channel_count < scope->channels)
        return;
    if (scope->skipped)
    {
        --scope->skipped;
        return;
    }
    scope->skipped = scope->sample_divider;
    if (scope->state == CTL_SCOPE_WAITING)
    {
        const uint32_t pre = scope->pretrigger_samples;
        const fast_gt fired = ctl_step_dsa_trigger(&scope->trigger, channels[scope->trigger_channel]);
        if (!fired || scope->history_count < pre)
        {
            if (pre)
            {
                for (uint16_t c = 0; c < scope->channels; ++c)
                    scope->history[c * scope->depth + scope->write_index] = channels[c];
                if (++scope->write_index == pre)
                    scope->write_index = 0;
                if (scope->history_count < pre)
                    ++scope->history_count;
            }
            return;
        }
        for (uint16_t c = 0; c < scope->channels; ++c)
        {
            const uint32_t base = c * scope->depth;
            uint32_t read_index = scope->write_index;
            for (uint32_t k = 0; k < pre; ++k)
            {
                scope->buffer[base + k] = scope->history[base + read_index];
                if (++read_index == pre)
                    read_index = 0;
            }
        }
        scope->write_index = pre;
        scope->state = CTL_SCOPE_CAPTURING;
    }
    for (uint16_t c = 0; c < scope->channels; ++c)
        scope->buffer[c * scope->depth + scope->write_index] = channels[c];
    if (++scope->write_index == scope->depth)
    {
        ++scope->generation;
        scope->state = CTL_SCOPE_READY;
        if (scope->publish)
            scope->publish(scope->context, scope->buffer, scope->channels, scope->depth, scope->generation);
    }
}

/**
 * @brief Record a two-channel sample.
 * @param[in,out] scope Initialized recorder for one or two channels.
 * @param[in] a First sample.
 * @param[in] b Second sample.
 */
static inline void ctl_step_dsa_dl_scope_2ch(ctl_dsa_dl_scope_t* scope, float a, float b)
{
    const float values[2] = {a, b};
    ctl_step_dsa_dl_scope(scope, values, 2);
}

/**
 * @brief Record a four-channel sample.
 * @param[in,out] scope Initialized recorder for one through four channels.
 * @param[in] a First sample.
 * @param[in] b Second sample.
 * @param[in] c Third sample.
 * @param[in] d Fourth sample.
 */
static inline void ctl_step_dsa_dl_scope_4ch(ctl_dsa_dl_scope_t* scope, float a, float b, float c, float d)
{
    const float values[4] = {a, b, c, d};
    ctl_step_dsa_dl_scope(scope, values, 4);
}
