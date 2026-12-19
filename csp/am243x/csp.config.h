/** @file AM243x Cortex-R5F defaults. The application owns TI SysConfig. */
#ifndef GMP_AM243X_CSP_CONFIG_H
#define GMP_AM243X_CSP_CONFIG_H

#ifndef USER_SPECIFIED_PRINT_FUNCTION
#define USER_SPECIFIED_PRINT_FUNCTION gmp_am243x_print
#endif

#ifndef GMP_AM243X_CONSOLE_TIMEOUT_MS
#define GMP_AM243X_CONSOLE_TIMEOUT_MS 100U
#endif

/* Optional xplt.config.h switches for src/am243x_bus.c:
 * GMP_AM243X_ENABLE_I2C    SysConfig HLD, blocking and polled, 7-bit address.
 * GMP_AM243X_ENABLE_MCSPI  SysConfig HLD, blocking and polled, channel 0.
 * Set the SPI transfer timeout at open time; the HLD overrides txn.timeout. */

#endif
