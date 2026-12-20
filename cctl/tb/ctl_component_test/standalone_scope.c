/**
 * @file standalone_scope.c
 * @brief Check that a copied float recorder publishes complete channel-major captures.
 */
#include <dsa/dsa_dl_scope.h>

/**
 * @brief Count complete captures with the expected chronology.
 * @param[in,out] context Pointer to the completion counter.
 * @param[in] data Channel-major samples.
 * @param[in] channels Number of channels.
 * @param[in] depth Samples per channel.
 * @param[in] generation Acquisition number.
 */
static void publish(void* context, const float* data, uint16_t channels, uint32_t depth, uint32_t generation)
{
    unsigned* events = (unsigned*)context;
    if (channels == 2 && depth == 4 && generation == *events + 1 && data[0] == -2 && data[1] == -1 && data[2] == 1 &&
        data[3] == 2 && data[4] == 10 && data[5] == 11 && data[6] == 12 && data[7] == 13)
        ++*events;
}

/**
 * @brief Check rejection paths, rearming, decimation and trigger history.
 * @return Zero on success or the number of the failed check.
 */
int main(void)
{
    float workspace[CTL_DSA_DL_SCOPE_STORAGE_ELEMENTS(2, 4)];
    unsigned events = 0;
    ctl_dsa_dl_scope_t scope = {0};
    const float x[4] = {-2, -1, 1, 2};
    if (ctl_init_dsa_dl_scope_workspace(&scope, workspace, 15, 2, 20000) ||
        ctl_init_dsa_dl_scope_workspace(&scope, workspace, 16, 5, 20000) ||
        !ctl_init_dsa_dl_scope_workspace(&scope, workspace, 16, 2, 20000))
        return 1;
    scope.context = &events;
    scope.publish = publish;
    for (unsigned capture = 1; capture <= 2; ++capture)
    {
        for (unsigned k = 0; k < 4; ++k)
            ctl_step_dsa_dl_scope_2ch(&scope, x[k], 10.0f + (float)k);
        ctl_step_dsa_dl_scope_2ch(&scope, 99.0f, 99.0f);
        if (scope.state != CTL_SCOPE_READY || events != capture || scope.generation != capture)
            return 2;
        if (!ctl_dsa_dl_scope_arm(&scope))
            return 3;
    }

    /* No sample may enter the history while an invalid setting prevents rearming. */
    scope.trigger_channel = 2;
    if (ctl_dsa_dl_scope_arm(&scope))
        return 4;
    ctl_step_dsa_dl_scope(&scope, x, 2);
    if (scope.history_count)
        return 5;
    scope.trigger_channel = 0;
    scope.pretrigger_samples = scope.depth;
    if (ctl_dsa_dl_scope_arm(&scope))
        return 6;
    scope.pretrigger_samples = 2;
    scope.trigger.option = (ctl_dsa_trigger_option_t)99;
    if (ctl_dsa_dl_scope_arm(&scope))
        return 7;
    scope.trigger.option = DSA_TRIGGER_OPTION_RISING_EDGE;
    scope.sample_divider = 1;
    if (!ctl_dsa_dl_scope_arm(&scope))
        return 8;
    /* Wrap through an odd number of pre-trigger samples and discard the interleaved crossings. */
    const float wave[] = {-3, -2, -1, 1, 2};
    for (unsigned k = 0; k < 5; ++k)
    {
        ctl_step_dsa_dl_scope_2ch(&scope, wave[k], 9.0f + (float)k);
        ctl_step_dsa_dl_scope_2ch(&scope, 99, 99);
    }
    if (scope.state != CTL_SCOPE_READY || events != 3 || scope.generation != 3)
        return 9;

    if (!ctl_init_dsa_dl_scope_workspace(&scope, workspace, 16, 4, 20000))
        return 10;
    scope.trigger_channel = 3;
    scope.trigger.option = DSA_TRIGGER_OPTION_FALLING_EDGE;
    if (!ctl_dsa_dl_scope_arm(&scope))
        return 11;
    ctl_step_dsa_dl_scope_2ch(&scope, -1, -1);
    if (scope.history_count)
        return 12;
    ctl_step_dsa_dl_scope_4ch(&scope, -4, 8, 16, 1);
    ctl_step_dsa_dl_scope_4ch(&scope, -5, 9, 17, 0);
    if (scope.state != CTL_SCOPE_READY || workspace[0] != -4 || workspace[1] != -5 || workspace[2] != 8 ||
        workspace[3] != 9 || workspace[4] != 16 || workspace[5] != 17 || workspace[6] != 1 || workspace[7] != 0)
        return 13;

    if (!ctl_init_dsa_dl_scope_workspace(&scope, workspace, 2, 1, 20000))
        return 14;
    scope.trigger.option = DSA_TRIGGER_OPTION_CONTINUOUS;
    if (!ctl_dsa_dl_scope_arm(&scope))
        return 15;
    ctl_step_dsa_dl_scope(&scope, x, 1);
    if (scope.state != CTL_SCOPE_READY || workspace[0] != x[0] || scope.generation != 1)
        return 16;
    return 0;
}
