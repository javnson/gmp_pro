/** @file GMP runtime hooks for TI MCU+ SDK, one private image per R5F. */
#include <gmp_core.h>
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/HwiP.h>

static uintptr_t saved_irq_key;
static uint32_t critical_depth;

#if defined SPECIFY_ENABLE_CSP_RUNTIME_EXIT
static volatile fast_gt exit_requested;

void gmp_am243x_request_exit(void)
{
    exit_requested = 1;
}

fast_gt gmp_csp_should_exit(void)
{
    return exit_requested;
}
#endif

void gmp_csp_startup(void)
{
    /* SysConfig owns System_init/Board_init and the driver lifetime. The
     * caller completes those steps before entering the GMP service loop. */
#if defined SPECIFY_ENABLE_CSP_RUNTIME_EXIT
    exit_requested = 0;
#endif
}

GMP_WEAK_FUNC_PREFIX
void gmp_csp_post_process(void) GMP_WEAK_FUNC_SUFFIX
{
}

GMP_WEAK_FUNC_PREFIX
void gmp_csp_loop(void) GMP_WEAK_FUNC_SUFFIX
{
#if defined SPECIFY_ENABLE_FEED_WATCHDOG
    /* Window and feed policy depend on the board. Require an actual
     * application implementation when explicitly enabled. */
    gmp_hal_wd_feed();
#endif
}

GMP_WEAK_FUNC_PREFIX
void gmp_csp_exit(void) GMP_WEAK_FUNC_SUFFIX
{
    /* The application closes the drivers after GMP and any services stop. */
}

GMP_WEAK_FUNC_PREFIX
void gmp_csp_stuck_routine(void) GMP_WEAK_FUNC_SUFFIX
{
    (void)HwiP_disable();
    for (;;)
    {
    }
}

void gmp_csp_not_implement(void)
{
    gmp_base_not_impl(__FILE__, __LINE__);
}

time_gt gmp_base_get_system_tick(void)
{
    return (time_gt)(ClockP_getTimeUsec() / 1000U);
}

uint32_t gmp_am243x_timeout_ticks(uint32_t milliseconds)
{
    uint64_t period_us = ClockP_ticksToUsec(1U);
    uint64_t ticks;
    if (milliseconds == UINT32_MAX)
        return UINT32_MAX;
    if (!period_us)
        return 0U;

    /* Round positive delays upwards without wrapping or converting a finite
     * wait into SystemP_WAIT_FOREVER. */
    ticks = ((uint64_t)milliseconds * 1000U + period_us - 1U) / period_us;
    return ticks >= UINT32_MAX ? UINT32_MAX - 1U : (uint32_t)ticks;
}

/* Local IRQ masking only. Do not block, yield or use as a multicore lock. */
void gmp_base_enter_critical(void)
{
    uintptr_t key = HwiP_disable();
    if (critical_depth++ == 0U)
        saved_irq_key = key;
}

void gmp_base_leave_critical(void)
{
    if (critical_depth != 0U && --critical_depth == 0U)
        HwiP_restore(saved_irq_key);
}
