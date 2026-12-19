#include "plant.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

namespace
{
// Regression interface for validate.py. Each 23-double record carries
// reset, Rb, Xb, Rp, Xp, Rg, Xg, dt, ib0, ip0, vb, vp, vg (vectors in abc).
int stream()
{
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    double x[23];
    pvess::Plant plant{};
    for (;;)
    {
        const auto n = std::fread(x, sizeof(double), 23, stdin);
        if (n == 0)
            return std::feof(stdin) ? 0 : 1;
        if (n != 23)
            return 2;
        plant.init(x[1], x[2], x[3], x[4], x[5], x[6], x[7]);
        if (x[0] != 0)
            plant.reset(x + 8, x + 11);
        plant.step(x + 14, x + 17, x + 20);
        if (std::fwrite(plant.ib, sizeof(double), 3, stdout) != 3 ||
            std::fwrite(plant.ip, sizeof(double), 3, stdout) != 3 ||
            std::fwrite(plant.pcc, sizeof(double), 3, stdout) != 3)
            return 3;
    }
}

int smoke()
{
    pvess::Plant plant{};
    const double zero[3] = {};
    const double vb[] = {1.0, -0.5, -0.5};
    constexpr double dt = 1.0 / 20000.0;
    constexpr double r = 0.01;
    constexpr double l = 0.12 / 314.159265358979323846;
    plant.init(r, 0.12, r, 0.12, r, 0.12, dt);
    plant.reset(zero, zero);

    // Three identical impedances imply a one-third voltage divider.
    const double denom = l + 0.5 * r * dt;
    double reference = 0.0;
    for (int k = 0; k < 400; ++k)
    {
        plant.step(vb, zero, zero);
        reference += dt * (2.0 / 3.0 - r * reference) / denom;
        for (int j = 0; j < 3; ++j)
        {
            if (!(std::abs(plant.pcc[j] - vb[j] / 3.0) < 1e-12 &&
                  std::abs(plant.ib[j] - reference * vb[j]) < 1e-10 &&
                  std::abs(plant.ip[j] + 0.5 * reference * vb[j]) < 1e-10))
                return 1;
        }
    }
    plant.init(r, 0.12, r, 0.12, 0.0, 0.0, dt);
    plant.step(zero, zero, zero);
    reference *= (l - 0.5 * r * dt) / denom;
    if (!(std::abs(plant.ib[0] - reference) < 1e-10 && std::abs(plant.pcc[0]) < 1e-12))
        return 2;
    std::puts("PVESS plant: divider, current polarity and grid reconfiguration passed.");
    return 0;
}
} // namespace

int main(int argc, char **argv)
{
    if (argc == 1)
        return smoke();
    if (argc == 2 && std::strcmp(argv[1], "--stream") == 0)
        return stream();
    return 4;
}

