/** @file bench.h
 *  @brief Small C ABI for comparing two backends without sharing a controller layout.
 */
#ifndef GMP_CTL_COMPONENT_BENCH_H
#define GMP_CTL_COMPONENT_BENCH_H

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief Sink for ordered scalar observations from a single test run. */
typedef struct
{
    void* context; /**< Opaque caller-owned destination. */
    void (*point)(void* context, const char* quantity, double value, double expected); /**< Append one observation. */
} bench_trace_t;

/**
 * @brief Run one native C behavioral case.
 * @param[in] test Case identifier registered in CTest.
 * @param[in] trace Callback and storage for the ordered samples.
 * @return 1 for a known case, 0 otherwise.
 */
int bench_run_native(const char* test, bench_trace_t trace);
/**
 * @brief Run one C++ float behavioral case.
 * @param[in] test Case identifier registered in CTest.
 * @param[in] trace Callback and storage for the ordered samples.
 * @return 1 for a known case, 0 otherwise.
 */
int bench_run_cpp_float(const char* test, bench_trace_t trace);
/**
 * @brief Run one C++ double behavioral case.
 * @param[in] test Case identifier registered in CTest.
 * @param[in] trace Callback and storage for the ordered samples.
 * @return 1 for a known case, 0 otherwise.
 */
int bench_run_cpp_double(const char* test, bench_trace_t trace);

#ifdef __cplusplus
}
#endif
#endif
