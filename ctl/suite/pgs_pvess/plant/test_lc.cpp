#include "lc_plant.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

namespace
{
// Binary records for validate_lc.py. Each input has reset, 9 parameters,
// four 3-phase initial states and three 3-phase voltage sources.
int stream()
{
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    double x[31];
    pvess::LCPlant net{};
    for (;;)
    {
        const auto n = std::fread(x, sizeof(double), 31, stdin);
        if (n == 0)
            return std::feof(stdin) ? 0 : 1;
        if (n != 31)
            return 2;
        net.init(x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8], x[9]);
        if (x[0] != 0.0)
            net.reset(x + 10, x + 13, x + 16, x + 19);
        net.step(x + 22, x + 25, x + 28);
        if (std::fwrite(net.ib, sizeof(double), 3, stdout) != 3 ||
            std::fwrite(net.ip, sizeof(double), 3, stdout) != 3 ||
            std::fwrite(net.ig, sizeof(double), 3, stdout) != 3 ||
            std::fwrite(net.vc, sizeof(double), 3, stdout) != 3 ||
            std::fwrite(net.pcc, sizeof(double), 3, stdout) != 3)
            return 3;
    }
}

int check(double rc)
{
    const double b[3] = {.60, -.30, -.30};
    const double p[3] = {.85, -.425, -.425};
    const double g[3] = {1.4, -.7, -.7};
    const double c[3] = {1.0, -.5, -.5};
    constexpr double w = 314.159265358979323846;
    constexpr double xb = .115, xp = .05, bc = .06;
    pvess::LCPlant n;
    n.reset(b, p, g, c);
    for (int k = 0; k < 2000; ++k)
    {
        const double xg = k < 1000 ? .199 : .269;
        const double dt = (k % 5 == 0) ? 1.e-8 : 6.25e-6;
        const double i = n.ib[0], j = n.ip[0], l = n.ig[0], h = n.vc[0];
        const double vb[3] = {.6, -.2, -.4};
        const double vp[3] = {-.45, .25, .2};
        const double eg[3] = {.21, -.25, .04};
        const double zero[3] = {};
        const double* ub = k % 3 == 0 ? vb : zero;
        const double* up = k % 3 == 1 ? vp : zero;
        const double* ug = k % 3 == 2 ? eg : zero;
        n.init(.01, xb, .01, xp, .1 * xg, xg, bc, rc, dt);
        n.step(ub, up, ug);
        const double im = .5 * (i + n.ib[0]), jm = .5 * (j + n.ip[0]);
        const double lm = .5 * (l + n.ig[0]), hm = .5 * (h + n.vc[0]);
        const double ic = im + jm - lm;
        const double change = (xb * im * (n.ib[0] - i) + xp * jm * (n.ip[0] - j) +
                               xg * lm * (n.ig[0] - l) + bc * hm * (n.vc[0] - h)) / w;
        const double loss = dt * (.01 * (im * im + jm * jm) + .1 * xg * lm * lm + rc * ic * ic);
        const double work = dt * (ub[0] * im + up[0] * jm - ug[0] * lm);
        if (!(std::abs(change + loss - work) < 1e-15 &&
              std::abs(n.ib[0] - i - dt * w / xb * (ub[0] - .01 * im - n.pcc[0])) < 1e-12 &&
              std::abs(n.ip[0] - j - dt * w / xp * (up[0] - .01 * jm - n.pcc[0])) < 1e-12 &&
              std::abs(n.ig[0] - l - dt * w / xg * (n.pcc[0] - .1 * xg * lm - ug[0])) < 1e-12 &&
              std::abs(n.pcc[0] - hm - rc * ic) < 1e-12 &&
              std::abs(n.vc[0] - h - dt * w / bc * ic) < 1e-12))
            return 1;
        for (const double* v : {n.ib, n.ip, n.ig, n.vc, n.pcc})
            if (!(std::abs(v[0] + v[1] + v[2]) < 1e-11))
                return 1;
    }
    return 0;
}
} // namespace

int main(int argc, char** argv)
{
    if (argc == 2 && std::strcmp(argv[1], "--stream") == 0)
        return stream();
    if (argc != 1 || check(0.) || check(.1))
        return 1;
    std::puts("LC branch, energy balance and grid update passed with and without damping resistor.");
    return 0;
}

