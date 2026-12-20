/* LP-AM243 UDP echo endpoint. Built against the MCU+ SDK 10.01 CPSW
 * udpclient board configuration, without the example's DHCP or client task. */
#include "am243x_udp.h"
#include "FreeRTOS.h"
#include "task.h"
#include <lwip/tcpip.h>
#include <lwip/udp.h>
#include <string.h>

// The generated CPSW declarations require the SDK's Cpsw_Cfg definition.
#include <enet.h>
#include <enet_apputils.h>
#include <enet_board.h>

#include "ti_board_config.h"
#include "ti_board_open_close.h"
#include "ti_drivers_open_close.h"
#include "ti_enet_config.h"
#include "ti_enet_open_close.h"

#include "ti_enet_lwipif.h"

#if ENET_SYSCFG_NETIF_COUNT != 1
#error The LP-AM243 UDP echo test expects one CPSW network interface
#endif

volatile am243x_udp_stats_t g_am243x_udp_stats;

typedef struct
{
    ip4_addr_t address;
    ip4_addr_t mask;
    uint16_t port;
    int32_t status;
    sys_sem_t ready;
} udp_setup_t;

static void port_changed(Enet_MacPort port, bool up, void* arg)
{
    (void)arg;
    DebugP_log("[GMP] MAC port %u link %s\r\n", ENET_MACPORT_ID(port), up ? "up" : "down");
}

/* SysConfig hook, called before Enet_open. Leave learning enabled so that the
 * host can send to either PHY, but don't switch traffic between the sockets. */
void EnetApp_updateCpswInitCfg(Enet_Type type, uint32_t instance, Cpsw_Cfg* cfg)
{
    (void)type;
    (void)instance;
    cfg->portLinkStatusChangeCb = port_changed;
    cfg->portLinkStatusChangeCbArg = NULL;
    cfg->aleCfg.portCfg[CPSW_ALE_MACPORT_TO_ALEPORT(ENET_MAC_PORT_1)].macModeCfg.macOnlyEn = true;
    cfg->aleCfg.portCfg[CPSW_ALE_MACPORT_TO_ALEPORT(ENET_MAC_PORT_2)].macModeCfg.macOnlyEn = true;
}

static int32_t enable_broadcast(Enet_Type type, uint32_t instance)
{
    Enet_Handle handle = Enet_getHandle(type, instance);
    if (handle == NULL)
    {
        return ENET_EFAIL;
    }
    CpswAle_SetMcastEntryInArgs entry = {0};
    memset(entry.addr.addr, 0xff, sizeof(entry.addr.addr));
    entry.info.fwdState = CPSW_ALE_FWDSTLVL_FWD;
    entry.info.portMask = CPSW_ALE_ALL_PORTS_MASK;

    uint32_t index;
    Enet_IoctlPrms params;
    int32_t status;
    ENET_IOCTL_SET_INOUT_ARGS(&params, &entry, &index);
    ENET_IOCTL(handle, EnetSoc_getCoreId(), CPSW_ALE_IOCTL_ADD_MCAST, &params, status);
    return status;
}

static void link_changed(struct netif* iface)
{
    g_am243x_udp_stats.link_up = netif_is_link_up(iface) ? 1U : 0U;
}

/* lwIP calls this on the TCP/IP thread. Never block for a control tick here.
 * Use a separate TX buffer so the ENET driver can reclaim the RX descriptor. */
static void echo(void* arg, struct udp_pcb* pcb, struct pbuf* rx, const ip_addr_t* src, u16_t port)
{
    struct netif* iface = (struct netif*)arg;
    struct pbuf* tx = NULL;
    err_t result = ERR_VAL;
    ++g_am243x_udp_stats.received;
    if (port != 0U && rx->tot_len <= 1472U &&
        ip4_addr_netcmp(ip_2_ip4(src), netif_ip4_addr(iface), netif_ip4_netmask(iface)) &&
        !ip_addr_isbroadcast(src, iface) && !ip_addr_ismulticast(src) &&
        !ip_addr_isbroadcast(ip_current_dest_addr(), iface))
    {
        tx = pbuf_clone(PBUF_TRANSPORT, PBUF_RAM, rx);
        if (tx != NULL)
        {
            result = udp_sendto(pcb, tx, src, port);
            pbuf_free(tx);
        }
    }
    pbuf_free(rx);
    if (result == ERR_OK)
    {
        ++g_am243x_udp_stats.echoed;
    }
    else
    {
        ++g_am243x_udp_stats.dropped;
    }
}

static void bind_interface(void* arg)
{
    udp_setup_t* setup = (udp_setup_t*)arg;
    LwipifEnetApp_Handle handle = LwipifEnetApp_getHandle();
    ip4_addr_t gateway = {0};
    struct netif* iface = LwipifEnetApp_netifOpen(handle, NETIF_INST_ID0, &setup->address, &setup->mask, &gateway);
    if (iface != NULL)
    {
        netif_set_link_callback(iface, link_changed);
        netif_set_up(iface);
        link_changed(iface);
        LwipifEnetApp_startSchedule(handle, iface);

        if (setup->port == 0U)
        {
            setup->status = ERR_OK;
            sys_sem_signal(&setup->ready);
            return;
        }
        struct udp_pcb* pcb = udp_new_ip_type(IPADDR_TYPE_V4);
        if (pcb != NULL)
        {
            setup->status = udp_bind(pcb, netif_ip_addr4(iface), setup->port);
            if (setup->status == ERR_OK)
            {
                udp_recv(pcb, echo, iface);
            }
            else
            {
                udp_remove(pcb);
            }
        }
    }
    sys_sem_signal(&setup->ready);
}

static int32_t start_interface(const char* address, const char* netmask, uint16_t port)
{
    static bool started;
    udp_setup_t setup = {0};
    if (started || address == NULL || netmask == NULL || !ip4addr_aton(address, &setup.address) ||
        !ip4addr_aton(netmask, &setup.mask) || ip4_addr_isany_val(setup.address) || ip4_addr_isany_val(setup.mask) ||
        !ip4_addr_netmask_valid(setup.mask.addr))
    {
        return ERR_ARG;
    }
    started = true;
    Enet_Type type;
    uint32_t instance;
    EnetApp_getEnetInstInfo(CONFIG_ENET_CPSW0, &type, &instance);
    EnetAppUtils_enableClocks(type, instance);
    EnetApp_driverInit();
    int32_t status = EnetApp_driverOpen(type, instance);
    if (status == ENET_SOK)
    {
        status = enable_broadcast(type, instance);
    }
    if (status != ENET_SOK)
    {
        return status;
    }

    setup.port = port;
    setup.status = ERR_MEM;
    if (sys_sem_new(&setup.ready, 0U) != ERR_OK)
    {
        return ERR_MEM;
    }
    tcpip_init(bind_interface, &setup);
    sys_sem_wait(&setup.ready);
    sys_sem_free(&setup.ready);
    return setup.status;
}

int32_t am243x_udp_start(const char* address, const char* netmask, uint16_t port)
{
    return port == 0U ? ERR_ARG : start_interface(address, netmask, port);
}

int32_t am243x_netif_start(const char* address, const char* netmask)
{
    return start_interface(address, netmask, 0U);
}
