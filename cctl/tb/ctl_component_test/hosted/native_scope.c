/**
 * @file native_scope.c
 * @brief Hosted clock and critical-section hooks for the GMP Scope test.
 */
#include <stdio.h>
#if defined(BENCH_COMPONENT_F)
#include <ctl/component_f/dsa/dsa_dl_scope.h>
#else
#include <ctl/component/dsa/dsa_dl_scope.h>
#endif
#include <core/dev/datalink/datalink.h>

_Static_assert(sizeof(ctrl_gt) == 4 && sizeof(parameter_gt) == 4, "Hosted float configuration required");

// The hosted test is single-threaded and uses no board clock.
/**
 * @brief Supply a deterministic host clock.
 * @return Zero ticks. The recorder advances by explicit sample calls.
 */
time_gt gmp_base_get_system_tick(void)
{
    return 0;
}
/**
 * @brief Enter the single-threaded test's critical section without a hardware lock.
 */
void gmp_base_enter_critical(void)
{
}
/**
 * @brief Leave the single-threaded test's critical section.
 */
void gmp_base_leave_critical(void)
{
}

#include "capture.inc"
