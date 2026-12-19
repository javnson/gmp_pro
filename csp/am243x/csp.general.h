/** @file AM243x extensions to the standard GMP CSP interface. */
#ifndef GMP_AM243X_CSP_GENERAL_H
#define GMP_AM243X_CSP_GENERAL_H

#include <core/dev/peripheral_types.h>

#ifdef __cplusplus
extern "C" {
#endif

/* System_init() must have initialized ClockP. All GMP timeouts are in ms. */
uint32_t gmp_am243x_timeout_ticks(uint32_t milliseconds);

/* Bind an open, blocking SysConfig UART handle, or NULL to detach.
 * Serialize use of each driver handle in the application. Task context only. */
ec_gt gmp_am243x_set_console(uart_halt uart);
size_gt gmp_am243x_print(const char *format, ...);

#if defined SPECIFY_ENABLE_CSP_RUNTIME_EXIT
void gmp_am243x_request_exit(void);
#endif

#ifdef __cplusplus
}
#endif

#endif
