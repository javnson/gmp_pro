/** @file AM243x peripheral handles. */
#ifndef GMP_AM243X_CSP_TYPEDEF_H
#define GMP_AM243X_CSP_TYPEDEF_H

#include <stdint.h>

/* Use SysConfig's physical BASE_ADDR and the instance-wide PIN number. */
typedef struct
{
    uint32_t base;
    uint32_t pin;
} gmp_am243x_gpio_t;

#ifndef GMP_PORT_GPIO_T
#define GMP_PORT_GPIO_T const gmp_am243x_gpio_t *
#endif

/* UART_Handle and I2C_Handle fit GMP's default opaque pointer types. */

#endif
