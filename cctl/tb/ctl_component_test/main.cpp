/**
 * @file main.cpp
 * @brief Compare the native and templated numerical traces against the model.
 */
// The C ABI is shared only by the test sink. No controller state crosses it.
#include "bench.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

namespace
{
/** @brief One signal value and its independent expected result. */
struct Observation
{
    const char* name; /**< Signal label with optional physical unit. */
    double value;     /**< Measured value in the labeled unit. */
    double expected;  /**< Independent reference in the same unit. */
};
using Samples = std::vector<Observation>;
using Runner = int (*)(const char*, bench_trace_t);

/**
 * @brief Append one observation in execution order.
 * @param[in,out] context Opaque pointer to the destination sample vector.
 * @param[in] name Signal label.
 * @param[in] value Scalar measured from the tested module.
 * @param[in] expected Expected value in the same unit.
 */
void record(void* context, const char* name, double value, double expected)
{
    static_cast<Samples*>(context)->push_back({name, value, expected});
}

/**
 * @brief Execute a backend and evaluate its individual reference errors.
 * @param[in] fn Entry point of the selected backend.
 * @param[in] test Case identifier.
 * @param[in] backend Display name for failure diagnostics.
 * @param[in] tol Absolute error floor and relative error coefficient.
 * @param[out] samples Observed values and their reference values.
 * @param[in] dump Suppress summaries during exact trace comparison.
 * @return True if the case produced samples and all values were within tolerance.
 */
bool run(Runner fn, const char* test, const char* backend, double tol, Samples& samples, bool dump)
{
    if (!fn(test, {&samples, record}) || samples.empty())
    {
        std::fprintf(stderr, "%s: no samples for %s\n", backend, test);
        return false;
    }
    double peak = 0;
    for (std::size_t i = 0; i < samples.size(); ++i)
    {
        const auto& s = samples[i];
        const double diff = std::abs(s.value - s.expected);
        if (!std::isfinite(diff) || diff > tol * std::max(1., std::abs(s.expected)))
        {
            std::fprintf(stderr,
                "%s %s[%zu] %s: actual %.17g, expected %.17g\n",
                backend,
                test,
                i,
                s.name,
                s.value,
                s.expected);
            return false;
        }
        peak = std::max(peak, diff);
    }
    if (!dump)
        std::printf("%s %s: %zu points, max |value - model| %.9g\n", backend, test, samples.size(), peak);
    return true;
}
} // namespace

/**
 * @brief Compare one C profile with both C++ precisions and the reference model.
 * @param[in] argc Argument count including the executable name.
 * @param[in] argv Case name and optional --samples selector after the executable name.
 * @return 0 on success, 1 for failed checks or 2 for an invalid argument list.
 */
int main(int argc, char** argv)
{
    const bool preset = argc == 3 && std::strcmp(argv[2], "--preset") == 0;
    const bool dump = preset || (argc == 3 && std::strcmp(argv[2], "--samples") == 0);
    if (argc != 2 && !dump)
        return 2;
    const char* test = argv[1];
    constexpr double float_tol = 4.e-6;
    constexpr double double_tol = 8.e-12;
    Samples native, f32, f64;
#if defined(BENCH_DOUBLE)
    constexpr double tolerance = double_tol;
    const auto& typed = f64;
#else
    constexpr double tolerance = float_tol;
    const auto& typed = f32;
#endif
    if (!run(bench_run_native, test, "C", tolerance, native, dump) ||
        !run(bench_run_cpp_float, test, "C++ float", float_tol, f32, dump) ||
        !run(bench_run_cpp_double, test, "C++ double", double_tol, f64, dump))
        return 1;
    if (native.size() != f32.size() || native.size() != f64.size())
    {
        std::fprintf(stderr,
            "%s: trace sizes differ (C %zu, float %zu, double %zu)\n",
            test,
            native.size(),
            f32.size(),
            f64.size());
        return 1;
    }
    double peak = 0;
    for (std::size_t i = 0; i < native.size(); ++i)
    {
        const double diff = std::abs(native[i].value - typed[i].value);
        if (std::strcmp(native[i].name, typed[i].name) != 0 ||
            diff > tolerance * std::max(1., std::abs(native[i].value)))
        {
            std::fprintf(stderr,
                "%s[%zu] %s: C %.17g, C++ %.17g\n",
                test,
                i,
                native[i].name,
                native[i].value,
                typed[i].value);
            return 1;
        }
        peak = std::max(peak, diff);
    }
    if (!dump)
        std::printf("%s: max |C - C++| %.9g\n", test, peak);
    if (preset)
    {
        // These calibration macros formerly used double intermediates. Compare
        // their final binary32 values within one representable float step.
        std::string line;
        for (const auto& sample : native)
        {
            if (!std::getline(std::cin, line))
                return 1;
            const auto pos = line.rfind(' ');
            if (pos == std::string::npos || line.substr(0, pos) != sample.name)
                return 1;
            char* end = nullptr;
            const char* value = line.c_str() + pos + 1;
            const float previous = static_cast<float>(std::strtod(value, &end));
            if (end == value || *end || !std::isfinite(previous))
                return 1;
            const float current = static_cast<float>(sample.value);
            if (!std::isfinite(current) || (current != previous && std::nextafter(previous, current) != current))
            {
                std::fprintf(stderr, "%s: %.9g vs %.9g exceeds one float step\n", sample.name, previous, current);
                return 1;
            }
        }
        return std::getline(std::cin, line) ? 1 : 0;
    }
    if (dump)
        for (const auto& sample : native)
            std::printf("%s %.17g\n", sample.name, sample.value);
    return 0;
}
