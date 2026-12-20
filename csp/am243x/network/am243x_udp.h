/* LP-AM243, R5FSS0-0, FreeRTOS, MCU+ SDK CPSW/lwIP. */
#ifndef GMP_AM243X_UDP_H
#define GMP_AM243X_UDP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* Call once from a FreeRTOS task after Drivers_open and Board_driversOpen.
 * Zero means the IPv4 echo endpoint is bound. PHY negotiation is asynchronous.
 * There is no default gateway and no DHCP client. Reset after setup failure. */
int32_t am243x_udp_start(const char* address, const char* netmask, uint16_t port);

/* Start the same CPSW/lwIP interface without reserving a UDP port. Use this
 * instead of am243x_udp_start for applications with their own sockets. */
int32_t am243x_netif_start(const char* address, const char* netmask);

/* Debugger telemetry. Packet counters wrap modulo 2^32.
 * link_up describes the lwIP interface, not end-to-end reachability. */
typedef struct
{
    uint32_t link_up;
    uint32_t received;
    uint32_t echoed;
    uint32_t dropped;
} am243x_udp_stats_t;

extern volatile am243x_udp_stats_t g_am243x_udp_stats;

#ifdef __cplusplus
}
#endif
#endif
