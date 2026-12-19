/** @file AM243x GPIO adapter. Pin multiplexing belongs to SysConfig. */
#include <gmp_core.h>
#include <drivers/gpio.h>
#include <kernel/dpl/AddrTranslateP.h>

static int gpio_valid(gpio_halt pin)
{
    return pin != NULL && pin->base != 0U && pin->pin < GPIO_MAX_PIN_PER_INSTANCE;
}

static uint32_t gpio_base(gpio_halt pin)
{
    return (uint32_t)AddrTranslateP_getLocalAddr(pin->base);
}

ec_gt gmp_hal_gpio_set_dir(gpio_halt pin, gpio_dir_et dir)
{
    if (!gpio_valid(pin) || (dir != GMP_HAL_GPIO_DIR_IN && dir != GMP_HAL_GPIO_DIR_OUT))
        return GMP_EC_INVALID_PARAM;

    /* The TI and GMP direction constants use opposite encodings. */
    GPIO_setDirMode(gpio_base(pin), pin->pin,
                    dir == GMP_HAL_GPIO_DIR_OUT ? GPIO_DIRECTION_OUTPUT : GPIO_DIRECTION_INPUT);
    return GMP_EC_OK;
}

ec_gt gmp_hal_gpio_write(gpio_halt pin, fast_gt level)
{
    if (!gpio_valid(pin))
        return GMP_EC_INVALID_PARAM;
    if (level)
        GPIO_pinWriteHigh(gpio_base(pin), pin->pin);
    else
        GPIO_pinWriteLow(gpio_base(pin), pin->pin);
    return GMP_EC_OK;
}

fast_gt gmp_hal_gpio_read(gpio_halt pin)
{
    return gpio_valid(pin) ? (fast_gt)GPIO_pinRead(gpio_base(pin), pin->pin) : 0;
}
