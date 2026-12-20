#pragma once
#include <stdint.h>

// PC loopback has no target PMU. Host wall-clock timing belongs to the link.
static inline uint32_t pvess_cycles(void)
{
    return 0;
}
