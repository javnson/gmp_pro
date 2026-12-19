#pragma once
#include "../control/control.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <type_traits>
namespace pvess
{
constexpr double twopi = 6.2831853071795864769, wb = 50 * twopi, Ts = 1. / 20000;
enum class Mode : int
{
    fixed,
    automatic,
    timed
};
struct Setup
{
    Params p;
    Mode mode = Mode::fixed;
    double start = 0, duration = .2, threshold = 1.85, hysteresis = .10;
    int arm = 0, direction = 1, trigger = 0, dwell = 12;
    std::uint32_t version = 0x50560102;
};
struct Sample
{
    Input u;
    double gd = 0, gq = 0, md = 0, mq = 0; // grid current at k and mean on [k-1,k)
    int k = 0;
};
struct Reply
{
    Output y;
    double a = 0, scr = 0, excitation = 0;
    int triggered = 0;
};
static_assert(
    std::is_trivially_copyable_v<Setup> && std::is_trivially_copyable_v<Sample> && std::is_trivially_copyable_v<Reply>);

// Least squares with unknown voltage intercept and known network X/R=10.
// Latch one qualified transition per test. Reject quiescent data.
class Schedule
{
    struct Point
    {
        double d, q, v, w;
    };
    static constexpr int window = 60;
    std::array<Point, window> history{};
    double sd = 0, sq = 0, sv = 0, sw = 0, ss = 0, sy = 0, id = 0, iq = 0, estimate = 0;
    int count = 0, valid = 0, fire = -1;
    void add(const Point& r, double f)
    {
        sd += f * r.d;
        sq += f * r.q;
        sv += f * r.v;
        sw += f * r.w;
        ss += f * (r.d * r.d + r.q * r.q);
        sy += f * (r.v * r.d + r.w * r.q);
    }

  public:
    void update(const Setup& cfg, const Sample& s, Reply& y)
    {
        const auto& u = s.u;
        if (count)
        {
            auto& slot = history[(count - 1) % window];
            add(slot, -1);
            slot = {.1 * s.md - s.mq + (s.gd - id) / (wb * Ts), .1 * s.mq + s.md + (s.gq - iq) / (wb * Ts), u.vd, u.vq};
            add(slot, 1);
        }
        id = s.gd;
        iq = s.gq;
        double var = ss - (sd * sd + sq * sq) / window;
        if (count >= window)
            y.excitation = std::sqrt(std::max(0., var / window));
        if (y.excitation > .025)
        {
            const double x = (sy - (sd * sv + sq * sw) / window) / var;
            if (x > .025 && x < 1.)
            {
                estimate = .5 / (x * std::sqrt(1.01));
                double margin = cfg.direction * (cfg.threshold - estimate);
                if (margin > cfg.hysteresis)
                    ++valid;
                else if (margin < -cfg.hysteresis)
                    valid = 0;
            }
            else
                valid = 0;
        }
        else
            valid = 0;
        ++count;
        y.scr = estimate;
        if (cfg.mode == Mode::fixed)
        {
            y.a = cfg.start;
            return;
        }
        if (fire < 0 && ((cfg.mode == Mode::timed && s.k >= cfg.trigger) ||
                            (cfg.mode == Mode::automatic && s.k >= cfg.arm && valid >= cfg.dwell)))
            fire = s.k;
        double x = fire < 0 ? 0 : std::min(1., (s.k - fire) * Ts / cfg.duration);
        double w = x * x * (3 - 2 * x);
        y.a = cfg.direction > 0 ? w : 1 - w;
        y.triggered = fire >= 0;
    }
};
template <class Ctrl> struct Node
{
    Ctrl ctl{};
    Schedule law{};
    Setup cfg{};
    void init(const Setup& c)
    {
        law = Schedule{};
        cfg = c;
        ctl.init(c.p);
    }
    Reply step(Sample s)
    {
        Reply r{};
        if constexpr (std::is_same_v<Ctrl, ESS>)
            law.update(cfg, s, r);
        s.u.a = r.a;
        r.y = ctl.step(s.u);
        return r;
    }
};
} // namespace pvess
