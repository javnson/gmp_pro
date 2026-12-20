/**
 * @file test_inv_handover.c
 * @brief Test the independent command handover API in a shared p.u. frame.
 */
#include <ctl/component/digital_power/inv/inv_gfm_handover.h>
#include <math.h>
#include <stdio.h>

#define CHECK(test)                                                                                                    \
    do                                                                                                                 \
    {                                                                                                                  \
        if (!(test))                                                                                                   \
        {                                                                                                              \
            fprintf(stderr, "handover line %d\n", __LINE__);                                                           \
            return 1;                                                                                                  \
        }                                                                                                              \
    } while (0)
static int near_dq(const ctl_vector2_t* v, double d, double q)
{
    return fabs(ctrl2param(v->dat[0]) - d) < 2e-6 && fabs(ctrl2param(v->dat[1]) - q) < 2e-6;
}

int main(void)
{
    inv_gfm_handover_t s, t;
    const ctl_vector2_t a = {{real2ctrl(.5), real2ctrl(-.25)}};
    const ctl_vector2_t b = {{real2ctrl(-.25), real2ctrl(.5)}};
    const ctrl_gt one = CTL_CTRL_CONST_1, half = real2ctrl(.5);
    ctl_vector2_t out;
    int k;
    ctl_reset_inv_gfm_handover(&s, &a);
    ctl_reset_inv_gfm_handover(&t, &b);
    for (k = 0; k <= 200; ++k)
    {
        const double portion = k / 200.;
        ctrl_gt f = real2ctrl(portion);
        ctl_mix_inv_gfm_reference(&a, &b, f, &out);
        CHECK(near_dq(&out, .5 - .75 * portion, -.25 + .75 * portion));
        ctl_mix_inv_gfm_reference(&b, &a, f, &out);
        CHECK(near_dq(&out, -.25 + .75 * portion, .5 - .75 * portion));
    }
    /* Out-of-range fractions select the exact endpoints, even in place. */
    out = b;
    ctl_mix_inv_gfm_reference(&a, &out, -half, &out);
    CHECK(out.dat[0] == a.dat[0] && out.dat[1] == a.dat[1]);
    ctl_mix_inv_gfm_reference(&out, &b, one + half, &out);
    CHECK(out.dat[0] == b.dat[0] && out.dat[1] == b.dat[1]);
    ctl_mix_inv_gfm_reference(&a, &out, half, &out);
    CHECK(near_dq(&out, .125, .125));

    ctl_match_inv_gfm_reference(&s, &a, &b, 0, &out);
    CHECK(near_dq(&out, .5, -.25));
    ctl_match_inv_gfm_reference(&s, &b, &b, half, &out);
    CHECK(near_dq(&out, .125, .125)); /* captured once */
    ctl_match_inv_gfm_reference(&s, &b, &b, one, &out);
    CHECK(near_dq(&out, -.25, .5));
    CHECK(t.captured == 0 && near_dq(&t.last, -.25, .5));
    ctl_reset_inv_gfm_handover(&s, &b);
    ctl_track_inv_gfm_reference(&s, &a, &b, 0);
    ctl_release_inv_gfm_reference(&s, &b, 0, 1, &out);
    CHECK(out.dat[0] == a.dat[0] && out.dat[1] == a.dat[1]);
    ctl_release_inv_gfm_reference(&s, &a, half, 1, &out);
    CHECK(near_dq(&out, .875, -.625)); /* live target changed */
    ctl_release_inv_gfm_reference(&s, &b, one, 1, &out);
    CHECK(near_dq(&out, -.25, .5));
    for (k = 0; k < 50; ++k)
    {
        double h = 1. - pow(.875, k + 1.);
        ctl_track_inv_gfm_reference(&t, &b, &a, real2ctrl(.125));
        CHECK(near_dq(&t.track, -.75 * h, .75 * h));
    }
    ctl_release_inv_gfm_reference(&t, &a, 0, 0, &out);
    CHECK(near_dq(&out, .5 + ctrl2param(t.track.dat[0]), -.25 + ctrl2param(t.track.dat[1])));
    ctl_release_inv_gfm_reference(&t, &a, one, 0, &out);
    CHECK(near_dq(&out, .5, -.25));
    ctl_reset_inv_gfm_handover(&t, &out);
    CHECK(!t.captured && near_dq(&t.track, 0, 0) && near_dq(&t.sample, 0, 0));
    /* A gain of one tracks a step in a single sample. Reset can reuse last. */
    ctl_track_inv_gfm_reference(&t, &b, &a, one);
    CHECK(near_dq(&t.track, -.75, .75));
    ctl_release_inv_gfm_reference(&t, &a, 0, 0, &out);
    CHECK(near_dq(&out, -.25, .5));
    ctl_release_inv_gfm_reference(&t, &a, one, 0, &out);
    CHECK(near_dq(&out, .5, -.25));
    ctl_reset_inv_gfm_handover(&t, &t.last);
    CHECK(!t.captured && near_dq(&t.last, -.25, .5) && near_dq(&t.track, 0, 0));
    CHECK(ctl_takeover_inv_gfm_angle(real2ctrl(.25), real2ctrl(-.125)) == real2ctrl(.125));
    CHECK(ctl_takeover_inv_gfm_angle(one, half) == one + half);
    return 0;
}
