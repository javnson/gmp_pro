/* C interface test. Also usable with an INV host configuration in float. */
#include <stdio.h>
#include <math.h>
#include <ctl/component/digital_power/inv/inv_gfm_handover.h>

#define CHECK(test) do { if (!(test)) { fprintf(stderr, "handover line %d\n", __LINE__); return 1; } } while (0)
static int near_dq(const ctl_vector2_t* v, double d, double q)
{
    return fabs(v->dat[0]-d) < 2e-6 && fabs(v->dat[1]-q) < 2e-6;
}

int main(void)
{
    inv_gfm_handover_t s, t;
    const ctl_vector2_t a = {{0.5, -0.25}}, b = {{-0.25, 0.5}};
    ctl_vector2_t out;
    int k;
    ctl_reset_inv_gfm_handover(&s, &a);
    ctl_reset_inv_gfm_handover(&t, &b);
    for (k = 0; k <= 200; ++k)
    {
        ctrl_gt f = (ctrl_gt)(k / 200.);
        ctl_mix_inv_gfm_reference(&a, &b, f, &out);
        CHECK(near_dq(&out, .5-.75*f, -.25+.75*f));
        ctl_mix_inv_gfm_reference(&b, &a, f, &out);
        CHECK(near_dq(&out, -.25+.75*f, .5-.75*f));
    }
    ctl_match_inv_gfm_reference(&s, &a, &b, 0, &out);
    CHECK(near_dq(&out, .5, -.25));
    ctl_match_inv_gfm_reference(&s, &b, &b, .5, &out);
    CHECK(near_dq(&out, .125, .125)); /* captured once */
    ctl_match_inv_gfm_reference(&s, &b, &b, 1, &out);
    CHECK(near_dq(&out, -.25, .5));
    CHECK(t.captured == 0 && near_dq(&t.last, -.25, .5));
    ctl_reset_inv_gfm_handover(&s, &b);
    ctl_track_inv_gfm_reference(&s, &a, &b, 0);
    ctl_release_inv_gfm_reference(&s, &b, 0, 1, &out);
    CHECK(out.dat[0] == a.dat[0] && out.dat[1] == a.dat[1]);
    ctl_release_inv_gfm_reference(&s, &a, .5, 1, &out);
    CHECK(near_dq(&out, .875, -.625)); /* live target changed */
    ctl_release_inv_gfm_reference(&s, &b, 1, 1, &out);
    CHECK(near_dq(&out, -.25, .5));
    for (k = 0; k < 50; ++k)
    {
        double h = 1. - pow(.875, k+1.);
        ctl_track_inv_gfm_reference(&t, &b, &a, .125);
        CHECK(near_dq(&t.track, -.75*h, .75*h));
    }
    ctl_release_inv_gfm_reference(&t, &a, 0, 0, &out);
    CHECK(near_dq(&out, .5+t.track.dat[0], -.25+t.track.dat[1]));
    ctl_release_inv_gfm_reference(&t, &a, 1, 0, &out);
    CHECK(near_dq(&out, .5, -.25));
    ctl_reset_inv_gfm_handover(&t, &out);
    CHECK(!t.captured && near_dq(&t.track, 0, 0) && near_dq(&t.sample, 0, 0));
    CHECK(ctl_takeover_inv_gfm_angle((ctrl_gt).25,(ctrl_gt)-.125)==(ctrl_gt).125);
    return 0;
}

