#include <cctl/component/control_peripheral/pwm_edge_schedule.hpp>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

namespace
{
using Grid = cctl::pwm_edge_schedule<12>;
void check(bool ok, const char* text)
{
    if (!ok)
        throw std::runtime_error(text);
}
template <typename Fn> void invalid(Fn fn)
{
    try
    {
        fn();
    }
    catch (const std::invalid_argument&)
    {
        return;
    }
    throw std::runtime_error("expected invalid parameter");
}

std::vector<double> mesh(Grid& g, unsigned n, unsigned m)
{
    std::vector<double> v{0.};
    double sum = 0.;
    const auto total = g.for_each_interval(n, m, [&](double t0, double t1) {
        check(t0 == v.back() && t1 > t0, "overlap, hole or empty interval");
        sum += t1 - t0;
        v.push_back(t1);
    });
    check(total + 1 == v.size() && v.back() == 1. && std::abs(sum - 1.) < 2.e-14, "coverage");
    return v;
}

void run()
{
    Grid g;
    g.add_pulse(.5, .5);
    g.add_pulse(0., 1.);
    check(mesh(g, 4, 8).size() == 5, "constant signal");
    g.add_edge(.5);
    g.add_edge(.5 + Grid::tolerance * .25);
    g.add_edge(.5);
    check(mesh(g, 4, 2) == std::vector<double>{0., .25, .375, .5, .625, .75, 1.}, "on-grid coincident edges");

    g.clear();
    g.add_edge(.20);
    g.add_edge(.15);
    g.add_edge(.15);
    check(mesh(g, 2, 1) == std::vector<double>{0., .15, .20, .5, 1.}, "off-grid variable steps");
    for (unsigned m : {1U, 2U, 4U, 8U, 64U})
    {
        const auto v = mesh(g, 2, m);
        check(v.size() == 3 * m + 2 && v[m] == .15 && v[2 * m] == .20 && v[3 * m] == .5,
            "interval touching two edges refined more than once");
    }
    g.clear();
    g.add_edge(0.);
    g.add_edge(1.);
    check(mesh(g, 4, 2) == std::vector<double>{0., .125, .25, .5, .75, .875, 1.}, "boundary events");
    invalid([&] { g.add_edge(std::numeric_limits<double>::quiet_NaN()); });
    invalid([&] { g.add_pulse(.5, .25); });
    invalid([&] { mesh(g, 4, 0); });
    invalid([&] { mesh(g, 0, 1); });
    g.clear();
    for (int i = 0; i < 6; ++i)
        g.add_pulse(.2, .8);
    try
    {
        g.add_edge(.5);
        throw std::runtime_error("capacity");
    }
    catch (const std::length_error&)
    {
    }
    check(mesh(g, 1, 1).size() == 4, "simultaneous switching");
}
} // namespace

int main()
{
    try
    {
        run();
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
    return 0;
}
