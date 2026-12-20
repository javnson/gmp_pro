/**
 * @file standalone_fir.c
 * @brief Exercise storage ownership, rejection paths, tap order and wraparound.
 */
#include <intrinsic/discrete/fir_filter.h>

/**
 * @brief Compare the filter to a direct three-tap sum over five circular passes.
 * @return Zero on success, otherwise the number of the failed check.
 */
int main(void)
{
    const float taps[] = {0.5f, -0.25f, 0.125f};
    float storage[] = {-91.0f, 1.0f, 1.0f, 1.0f, 93.0f};
    ctl_fir_filter_t fir;
    if (ctl_init_fir_filter(&fir, 3, taps, storage + 1, 2) || ctl_init_fir_filter(&fir, 0, taps, storage + 1, 3) ||
        ctl_init_fir_filter(&fir, 3, NULL, storage + 1, 3) || ctl_init_fir_filter(&fir, 3, taps, NULL, 3) ||
        ctl_init_fir_filter(&fir, 3, storage, storage, 3))
        return 1;
    if (!ctl_init_fir_filter(&fir, 3, taps, storage + 1, 3))
        return 2;
    for (unsigned k = 1; k <= 15; ++k)
    {
        float x = (float)k;
        float expected = 0.5f * x - 0.25f * (x - 1.0f) + (k > 2 ? 0.125f * (x - 2.0f) : 0.0f);
        if (ctl_step_fir_filter(&fir, x) != expected)
            return 3;
    }
    ctl_clear_fir_filter(&fir);
    if (fir.output != 0.0f || fir.buffer_index || ctl_step_fir_filter(&fir, 2.0f) != 1.0f)
        return 4;
    if (storage[0] != -91.0f || storage[4] != 93.0f)
        return 5;
    if (!ctl_init_fir_filter(&fir, 1, taps, storage + 1, 3) || ctl_step_fir_filter(&fir, -3.0f) != -1.5f ||
        fir.buffer_index)
        return 6;
    /* A rejected reconfiguration must preserve both the old filter and the proposed buffers. */
    float shared[] = {0.5f, -0.25f, 0.125f, 1.0f, 2.0f, 3.0f};
    if (ctl_init_fir_filter(&fir, 3, shared, shared + 2, 4) || ctl_init_fir_filter(&fir, 3, shared + 2, shared, 3) ||
        shared[2] != 0.125f || fir.output != -1.5f || ctl_step_fir_filter(&fir, 1.0f) != 0.5f)
        return 7;
    /* Adjacent slices of one array are valid. */
    if (!ctl_init_fir_filter(&fir, 3, shared, shared + 3, 3) || ctl_step_fir_filter(&fir, 2.0f) != 1.0f ||
        ctl_step_fir_filter(&fir, 0.0f) != -0.5f)
        return 8;
    return 0;
}
