/* Default entry point for the SDK's FreeRTOS startup task. */
#include "am243x_udp.h"
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/DebugP.h>

#ifndef AM243X_BOARD_IP
#define AM243X_BOARD_IP "169.254.243.34"
#endif
#ifndef AM243X_NETMASK
#define AM243X_NETMASK "255.255.0.0"
#endif
#ifndef AM243X_UDP_PORT
#define AM243X_UDP_PORT 5001U
#endif

#ifdef GMP_CONNECTION_TEST
extern void gmp_connection_start(void);
#endif

void appMain(void* args)
{
    (void)args;
    DebugP_log("[GMP] AM243x R5FSS0-0 CPSW startup\r\n");
    int32_t rc = am243x_udp_start(AM243X_BOARD_IP, AM243X_NETMASK, AM243X_UDP_PORT);
    if (rc == 0)
    {
        DebugP_log("[GMP] UDP echo bound %s:%u\r\n", AM243X_BOARD_IP, AM243X_UDP_PORT);
#ifdef GMP_CONNECTION_TEST
        gmp_connection_start();
#endif
    }
    else
    {
        DebugP_log("[GMP] UDP initialization failed: %d\r\n", (int)rc);
    }

    /* Returning to the SDK startup task would close the board drivers. */
    for (;;)
    {
        ClockP_sleep(1U);
    }
}
