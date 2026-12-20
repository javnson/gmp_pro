// Native binary SIL frames. Keep diagnostics off stdout.
#include "ctl_main.hpp"
#include <cstdio>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
using namespace pvess;
int main()
{
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
#ifdef PVESS_BATTERY
    Node<ESS> ctrl;
#else
    Node<PV> ctrl;
#endif
    Setup init{};
    if (fread(&init, sizeof init, 1, stdin) != 1 || init.version != Setup{}.version)
        return 2;
    if (!ctrl.init(init))
        return 2;
    Sample v{};
    while (fread(&v, sizeof v, 1, stdin) == 1)
    {
        const auto r = ctrl.step(v);
        if (fwrite(&r, sizeof r, 1, stdout) != 1 || fflush(stdout) != 0)
            return 3;
    }
    return feof(stdin) ? 0 : 4;
}
