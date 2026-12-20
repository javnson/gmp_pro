/* LP-AM243, R5FSS0-0, no-RTOS. SysConfig provides UART0 on the XDS110 VCOM. */
#include "ti_board_config.h"
#include "ti_board_open_close.h"
#include "ti_drivers_config.h"
#include "ti_drivers_open_close.h"
#include <gmp_core.h>
#include <kernel/dpl/AddrTranslateP.h>
#include <string.h>

static uart_halt console;
static uint32_t replies;

void setup_peripheral(void)
{
    console = gUartHandle[CONFIG_UART_CONSOLE];
    if (gmp_am243x_set_console(console) != GMP_EC_OK)
        gmp_csp_stuck_routine();
}

void init(void)
{
    const gmp_am243x_gpio_t led = {GPIO_LED_BASE_ADDR, GPIO_LED_PIN};
    uint32_t base = (uint32_t)AddrTranslateP_getLocalAddr(led.base);
    /* Check the output latch on the SDK user LED, not the external voltage. */
    if (gmp_hal_gpio_set_dir(&led, GMP_HAL_GPIO_DIR_OUT) != GMP_EC_OK || gmp_hal_gpio_write(&led, 1) != GMP_EC_OK ||
        !GPIO_pinOutValueRead(base, led.pin) || gmp_hal_gpio_write(&led, 0) != GMP_EC_OK ||
        GPIO_pinOutValueRead(base, led.pin))
    {
        gmp_am243x_print("GMP GPIO latch ERROR\r\n");
        gmp_csp_stuck_routine();
    }
    gmp_am243x_print("GMP AM243x R5FSS0-0 GPIO latch OK, UART ready\r\n");
}

void mainloop(void)
{
    /* Accept exactly "GMP? " plus 8 hex digits and LF. Discard malformed
     * lines through their terminator to recover from partial transfers. */
    static char line[14];
    static unsigned used;
    byte_gt c;
    size_gt n;
    if (gmp_hal_uart_read(console, &c, 1U, UINT32_MAX, &n) != GMP_EC_OK || n != 1U)
        return;
    if (c != '\n')
    {
        if (used < sizeof(line))
            line[used++] = (char)c;
        return;
    }
    if (used == sizeof(line) - 1U && memcmp(line, "GMP? ", 5U) == 0)
    {
        line[used] = '\0';
        if (strspn(line + 5, "0123456789abcdefABCDEF") == 8U)
            gmp_am243x_print("GMP! %s %lu %lu\r\n",
                line + 5,
                (unsigned long)++replies,
                (unsigned long)gmp_base_get_system_tick());
    }
    used = 0U;
}

int main(void)
{
    System_init();
    Board_init();
    /* MCU+ 10.01 UART TX may busy-wait for the shifter in the ISR.
     * Poll from the foreground so the 1 ms ClockP tick can preempt it. */
    gUartParams[CONFIG_UART_CONSOLE].transferMode = UART_CONFIG_MODE_POLLED;
    Drivers_open();
    if (Board_driversOpen() != SystemP_SUCCESS)
        gmp_csp_stuck_routine();
    gmp_base_entry();
    Board_driversClose();
    Drivers_close();
    Board_deinit();
    System_deinit();
    return 0;
}
