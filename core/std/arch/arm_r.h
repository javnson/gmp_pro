#ifndef _FILE_ARCH_ARM_R_H_
#define _FILE_ARCH_ARM_R_H_

#ifndef ARCH_NAME
#define ARCH_NAME "ARM_R"
#endif

/* The 32-bit Cortex-R profile uses a native-width tick by default.
 * Define it before loading the shared, override-aware byte and word model. */
#ifndef GMP_PORT_TIME_T
#define GMP_PORT_TIME_T              uint32_t
#define GMP_PORT_TIME_SIZE_PER_BITS  (32)
#define GMP_PORT_TIME_SIZE_PER_BYTES (4)
#define GMP_PORT_TIME_MAXIMUM        (UINT32_MAX)
#endif

#include <core/std/arch/model_8_32_time64.h>

#endif // _FILE_ARCH_ARM_R_H_
