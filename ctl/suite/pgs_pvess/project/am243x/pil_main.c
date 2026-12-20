/* AM2434 PIL coordinator and single-core server. Only validated requests
 * advance virtual control time. Physical PWM outputs remain disabled. */
#include "FreeRTOS.h"
#include "am243x_udp.h"
#include "task.h"
#include <ctrl_settings.h>
#include <drivers/soc.h>
#include <kernel/dpl/CacheP.h>
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/CycleCounterP.h>
#include <kernel/dpl/DebugP.h>
#include <lwip/sockets.h>
#include <stddef.h>
#include <stdint.h>

#define PIL_IP        "169.254.243.34"
#define PIL_MASK      "255.255.0.0"
#define PIL_MAX_BYTES 1400U
_Static_assert(PVESS_PIL_STACK_BYTES > 0 && PVESS_PIL_STACK_BYTES % sizeof(StackType_t) == 0,
    "Configure the PIL task stack in whole words");

extern size_t pvess_process(const uint8_t* in, size_t n, uint8_t* out, size_t capacity);

/* Debugger-visible counters. The first two words are independent clock checks. */
volatile struct
{
    uint32_t cpu_hz, cycles_per_ms, received, sent, rejected, io_errors, stack_used_bytes;
} g_pvess_stats;

static StaticTask_t task;
static StackType_t stack[PVESS_PIL_STACK_BYTES / sizeof(StackType_t)] __attribute__((aligned(32)));
/* One byte of headroom distinguishes a truncated datagram from a valid request. */
static uint8_t request[PIL_MAX_BYTES + 1U];
/* TI lwIP can reference the caller's payload from a non-coherent UDMA
 * descriptor. Keep the complete lines dedicated to this TX buffer. */
static uint8_t reply[(PIL_MAX_BYTES + 127U) & ~127U] __attribute__((aligned(128)));

uint32_t pvess_cycles(void)
{
    return CycleCounterP_getCount32();
}

static int check_clock(void)
{
    /* SDK 10.01 PmuP_armv7r.c configures PMCCNTR without the /64 divider.
     * Compare against the independent 25 MHz ClockP timer, with no WFI. */
    const uint32_t hz = (uint32_t)SOC_getSelfCpuClk();
    CycleCounterP_init(hz);
    const uint64_t t0 = ClockP_getTimeUsec();
    const uint32_t c0 = pvess_cycles();
    uint64_t elapsed;
    do
    {
        elapsed = ClockP_getTimeUsec() - t0;
    } while (elapsed < 100000U);
    uint32_t measured = (uint32_t)((uint64_t)(pvess_cycles() - c0) * 1000U / elapsed);
    g_pvess_stats.cpu_hz = hz;
    g_pvess_stats.cycles_per_ms = measured;
    DebugP_log("[PVESS] CPU %u Hz, PMCCNTR %u cycles/ms\r\n", hz, measured);
    return hz > 0 && measured >= hz / 1000U * 98U / 100U && measured <= hz / 1000U * 102U / 100U;
}

static void serve(void* arg)
{
    (void)arg;
    portTASK_USES_FLOATING_POINT();
    struct sockaddr_in local = {0};
    local.sin_family = AF_INET;
    local.sin_len = sizeof(local);
    local.sin_port = lwip_htons(PVESS_PIL_PORT);
    local.sin_addr.s_addr = inet_addr(PIL_IP);
    int fd = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd < 0 || lwip_bind(fd, (struct sockaddr*)&local, sizeof(local)) != 0)
    {
        DebugP_log("[PVESS] bind failed\r\n");
        if (fd >= 0)
            lwip_close(fd);
        vTaskDelete(NULL);
        return;
    }
    DebugP_log("[PVESS] waiting at %s:%u\r\n", PIL_IP, PVESS_PIL_PORT);
    for (;;)
    {
        struct sockaddr_in peer = {0};
        socklen_t len = sizeof(peer);
        int n = lwip_recvfrom(fd, request, sizeof(request), 0, (struct sockaddr*)&peer, &len);
        if (n < 0)
        {
            ++g_pvess_stats.io_errors;
            vTaskDelay(1U);
            continue;
        }
        ++g_pvess_stats.received;
        if (n == 0 || (size_t)n > PIL_MAX_BYTES || !peer.sin_port ||
            ((peer.sin_addr.s_addr ^ local.sin_addr.s_addr) & inet_addr(PIL_MASK)) != 0U ||
            peer.sin_addr.s_addr == inet_addr("169.254.255.255"))
        {
            ++g_pvess_stats.rejected;
            continue;
        }
        size_t size = pvess_process(request, (size_t)n, reply, PIL_MAX_BYTES);
        if (!size || size > PIL_MAX_BYTES)
        {
            ++g_pvess_stats.rejected;
            continue;
        }
        CacheP_wb(reply, (size + 127U) & ~127U, CacheP_TYPE_L1D);
        if (lwip_sendto(fd, reply, size, 0, (struct sockaddr*)&peer, len) == (int)size)
            ++g_pvess_stats.sent;
        else
            ++g_pvess_stats.io_errors;
        /* FreeRTOS stack fill scan after TX, outside the control interval. */
        if ((g_pvess_stats.received & 1023U) == 1U)
        {
            TaskStatus_t info;
            vTaskGetInfo(NULL, &info, pdTRUE, eRunning);
            g_pvess_stats.stack_used_bytes = sizeof(stack) - info.usStackHighWaterMark * sizeof(StackType_t);
        }
    }
}

#ifdef PVESS_MULTICORE
extern int pvess_multi_start(uint32_t cpu_hz);
#endif

void appMain(void* arg)
{
    (void)arg;
    /* Let CCS disconnect before sampling the free-running timer and PMU.
     * This wall-time delay has no relation to the 50 us simulation step. */
    vTaskDelay(pdMS_TO_TICKS(300U));
    int enabled = check_clock();
#ifdef PVESS_MULTICORE
    enabled = enabled && pvess_multi_start(g_pvess_stats.cpu_hz);
    DebugP_log("[PVESS] IPC barrier %s\r\n", enabled ? "ready" : "failed");
#endif
    if (enabled && am243x_netif_start(PIL_IP, PIL_MASK) == 0 &&
        xTaskCreateStatic(serve, "pvess", sizeof(stack) / sizeof(stack[0]), NULL, TCPIP_THREAD_PRIO - 1U, stack, &task))
    {
        DebugP_log("[PVESS] controller task started\r\n");
    }
    else
    {
        DebugP_log("[PVESS] startup failed, controllers disabled\r\n");
    }
    /* Returning would close all drivers in the SDK startup task. */
    vTaskSuspend(NULL);
}
