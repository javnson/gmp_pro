/**
 * @file fir_filter.hpp
 * @brief Allocation-free FIR with compile-time tap count and owned coefficients.
 * @details Corresponds to ctl/component/intrinsic/discrete/fir_filter.h.
 */
#pragma once

#include <array>
#include <cstddef>

namespace cctl::ctl_component
{
/**
 * @brief Direct-form finite impulse response filter with a circular input history.
 * @tparam T Sample, tap and accumulator type, including fixed or complex values.
 * @tparam Taps Positive number of coefficients, newest input first.
 * @details Each copy has its own history. Size the scalar for the peak partial sum.
 */
template <class T, std::size_t Taps> class fir_filter
{
    static_assert(Taps > 0, "FIR requires at least one coefficient.");
    std::array<T, Taps> taps_;
    std::array<T, Taps> history_{};
    std::size_t next_ = 0;

  public:
    /** @brief Construct a filter with zero history.
     * @param[in] coefficients Weights from the current to the oldest input.
     */
    explicit constexpr fir_filter(const std::array<T, Taps>& coefficients) : taps_(coefficients)
    {
    }

    /** @brief Reset the delay line while preserving all coefficients. */
    constexpr void clear()
    {
        history_ = {};
        next_ = 0;
    }

    /**
     * @brief Insert one input and evaluate the convolution.
     * @param[in] sample Current sample.
     * @return Weighted sum including this sample.
     */
    constexpr T step(T sample)
    {
        history_[next_] = sample;
        auto index = next_;
        T sum{};
        for (const auto& gain : taps_)
        {
            sum += gain * history_[index];
            index = index ? index - 1 : Taps - 1;
        }
        next_ = next_ + 1 == Taps ? 0 : next_ + 1;
        return sum;
    }
};
} // namespace cctl::ctl_component
