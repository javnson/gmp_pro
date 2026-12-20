#pragma once
#include <stdint.h>

// The coordinator reads its PMU. Only the multicore image dispatches to other R5Fs.
extern "C" uint32_t pvess_cycles(void);
#if defined(PVESS_MULTICORE)
#include "multicore.hpp"
#endif
