/* Runs after lwIP has bound the socket. The SDK startup task owns GMP.
 * Sleep between iterations to allow the Ethernet and TCP/IP tasks to run. */
#include "am243x_udp.h"
#include <gmp_core.h>
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/DebugP.h>

volatile uint32_t g_gmp_tick_ms;

void setup_peripheral(void)
{
    /* The FreeRTOS entry already opened all drivers. DebugP owns UART0. */
}

void init(void)
{
    DebugP_log("[GMP] R5FSS0-0 runtime ready\r\n");
}

void mainloop(void)
{
    g_gmp_tick_ms = (uint32_t)gmp_base_get_system_tick();
    ClockP_usleep(10000U);
}

void gmp_connection_start(void)
{
    gmp_base_entry();
}
