/**
 * @file fixed.hpp
 * @brief Saturating binary fixed-point values for sample-by-sample control in C++17.
 */
#pragma once

#include <cstdint>
#include <limits>
#include <type_traits>

namespace cctl::ctl_component
{
namespace detail
{
/**
 * @brief Compute the nearest integer square root using two radicand bits per step.
 * @param[in] value Unsigned radicand, including the scale of the required output squared.
 * @return Floor square root plus one if the remainder exceeds the floor square root.
 */
constexpr std::uint64_t rounded_root(std::uint64_t value) noexcept
{
    std::uint64_t root = 0;
    for (std::uint64_t bit = std::uint64_t{1} << 62; bit != 0; bit >>= 2)
    {
        if (value >= root + bit)
        {
            value -= root + bit;
            root = (root >> 1) + bit;
        }
        else
            root >>= 1;
    }
    // The midpoint is (root + 0.5)^2. The integer remainder cannot equal root + 0.25.
    return root + (value > root);
}
} // namespace detail

/**
 * @brief Signed fixed point with a compile-time binary point and saturating arithmetic.
 * @tparam FractionBits Fractional bits, from zero through the number of non-sign bits.
 * @tparam Rep Signed storage, std::int16_t or std::int32_t.
 * @details A value is raw()/scale. Inputs, products and quotients round to nearest,
 * with exact halfway cases rounded away from zero. Each operation saturates to its
 * destination range. Division by zero yields the rail with the numerator's sign,
 * or zero for 0/0. Conversions at signal boundaries are explicit. All four arithmetic
 * operators use integer intermediates only. With all non-sign bits fractional,
 * -1 is exact and +1 is one count above the positive rail.
 */
template <int FractionBits, class Rep = std::int32_t> class fixed
{
    static_assert(std::is_same_v<Rep, std::int16_t> || std::is_same_v<Rep, std::int32_t>,
        "Use 16- or 32-bit signed storage.");
    static_assert(FractionBits >= 0 && FractionBits <= std::numeric_limits<Rep>::digits,
        "The binary point must fit inside the signed storage.");

    using wide = std::int64_t;
    static constexpr wide low = (std::numeric_limits<Rep>::min)();
    static constexpr wide high = (std::numeric_limits<Rep>::max)();
    Rep value_{};

    static constexpr Rep clamp(wide raw) noexcept
    {
        return static_cast<Rep>(raw < low ? low : raw > high ? high : raw);
    }

    // Both operands are bounded in magnitude by 2^62 and 2^31, respectively.
    static constexpr fixed quotient(wide numerator, wide denominator) noexcept
    {
        if (denominator == 0)
            return numerator < 0 ? (min)() : numerator > 0 ? (max)() : fixed{};
        const wide n = numerator < 0 ? -numerator : numerator;
        const wide d = denominator < 0 ? -denominator : denominator;
        const wide rounded = (n + d / 2) / d;
        return from_raw(clamp((numerator < 0) != (denominator < 0) ? -rounded : rounded));
    }

    template <class T> static constexpr Rep encode(T value) noexcept
    {
        if constexpr (std::is_floating_point_v<T>)
        {
            const long double x = value;
            if (x != x)
                return 0;
            // Check both rails before scaling or converting any non-finite input to an integer.
            if (x >= static_cast<long double>(high) / scale)
                return static_cast<Rep>(high);
            if (x <= static_cast<long double>(low) / scale)
                return static_cast<Rep>(low);
            const long double scaled = x * scale;
            const wide whole = static_cast<wide>(scaled);
            const long double fraction = scaled - whole;
            return static_cast<Rep>(whole + (fraction >= 0.5L) - (fraction <= -0.5L));
        }
        else
        {
            // Check the input in its own signedness before multiplying even a 64-bit endpoint.
            if constexpr (std::is_unsigned_v<T>)
            {
                if (value > static_cast<std::uint64_t>(high / scale))
                    return static_cast<Rep>(high);
            }
            else
            {
                if (value > high / scale)
                    return static_cast<Rep>(high);
                if (value < low / scale)
                    return static_cast<Rep>(low);
            }
            return static_cast<Rep>(static_cast<wide>(value) * scale);
        }
    }

  public:
    using rep_type = Rep;                                  ///< Signed raw sample type.
    static constexpr int fraction_bits = FractionBits;     ///< Bits to the right of the binary point.
    static constexpr wide scale = wide{1} << FractionBits; ///< Count multiplier for one physical unit.

    /** @brief Construct zero. */
    constexpr fixed() noexcept = default;

    /**
     * @brief Quantize a number into this format. NaN maps to zero and infinities saturate.
     * @param[in] value Numeric input in physical units.
     */
    template <class T, std::enable_if_t<std::is_arithmetic_v<T>, int> = 0>
    explicit constexpr fixed(T value) noexcept : value_(encode(value))
    {
    }

    /**
     * @brief Construct from an existing word without rescaling.
     * @param[in] raw Signed sample in units of one least significant bit.
     * @return Value with exactly the supplied bit pattern.
     */
    static constexpr fixed from_raw(Rep raw) noexcept
    {
        fixed result;
        result.value_ = raw;
        return result;
    }

    /** @brief Read the signed word. @return Raw sample in counts. */
    constexpr Rep raw() const noexcept
    {
        return value_;
    }

    /** @brief Lower saturation limit. @return Most negative representable value. */
    static constexpr fixed(min)() noexcept
    {
        return from_raw(static_cast<Rep>(low));
    }

    /** @brief Upper saturation limit. @return Most positive representable value. */
    static constexpr fixed(max)() noexcept
    {
        return from_raw(static_cast<Rep>(high));
    }

    /** @brief Quantization step. @return One raw count. */
    static constexpr fixed epsilon() noexcept
    {
        return from_raw(1);
    }

    /**
     * @brief Convert at an explicit interface boundary.
     * @return Scaled value. Integer outputs truncate toward zero then saturate.
     * Boolean output reports whether the raw value is nonzero.
     */
    template <class T, std::enable_if_t<std::is_arithmetic_v<T>, int> = 0>
    explicit constexpr operator T() const noexcept
    {
        if constexpr (std::is_floating_point_v<T>)
            return static_cast<T>(value_) / static_cast<T>(scale);
        else if constexpr (std::is_same_v<T, bool>)
            return value_ != 0;
        else
        {
            const wide integral = value_ / scale;
            if constexpr (std::is_unsigned_v<T>)
            {
                if (integral < 0)
                    return 0;
            }
            else if (integral < (std::numeric_limits<T>::min)())
                return (std::numeric_limits<T>::min)();
            if constexpr (std::numeric_limits<T>::digits < std::numeric_limits<Rep>::digits)
            {
                if (integral > static_cast<wide>((std::numeric_limits<T>::max)()))
                    return (std::numeric_limits<T>::max)();
            }
            return static_cast<T>(integral);
        }
    }

    /** @brief Unary plus. @return The unchanged value. */
    constexpr fixed operator+() const noexcept
    {
        return *this;
    }

    /** @brief Negate with saturation. @return The upper rail for min(), otherwise the exact negative. */
    constexpr fixed operator-() const noexcept
    {
        return from_raw(clamp(-static_cast<wide>(value_)));
    }

    /** @brief Saturating sum.
     * @param[in] a First addend.
     * @param[in] b Second addend.
     * @return Sum in the same format.
     */
    friend constexpr fixed operator+(fixed a, fixed b) noexcept
    {
        return from_raw(clamp(static_cast<wide>(a.value_) + b.value_));
    }

    /** @brief Saturating difference.
     * @param[in] a Minuend.
     * @param[in] b Subtrahend.
     * @return Difference in the same format.
     */
    friend constexpr fixed operator-(fixed a, fixed b) noexcept
    {
        return from_raw(clamp(static_cast<wide>(a.value_) - b.value_));
    }

    /** @brief Multiply in wide storage and round once.
     * @param[in] a First factor.
     * @param[in] b Second factor.
     * @return Saturated product.
     */
    friend constexpr fixed operator*(fixed a, fixed b) noexcept
    {
        return quotient(static_cast<wide>(a.value_) * b.value_, scale);
    }

    /** @brief Divide with rounding and saturation.
     * @param[in] a Dividend.
     * @param[in] b Divisor.
     * @return Quotient, signed rail for nonzero divided by zero, or zero for 0/0.
     */
    friend constexpr fixed operator/(fixed a, fixed b) noexcept
    {
        return quotient(a.value_ * scale, b.value_);
    }

    /** @brief Add to the stored value.
     * @param[in] rhs Right operand.
     * @return This object after the update.
     */
    constexpr fixed& operator+=(fixed rhs) noexcept
    {
        return *this = *this + rhs;
    }

    /** @brief Subtract from the stored value.
     * @param[in] rhs Right operand.
     * @return This object after the update.
     */
    constexpr fixed& operator-=(fixed rhs) noexcept
    {
        return *this = *this - rhs;
    }

    /** @brief Multiply the stored value.
     * @param[in] rhs Right operand.
     * @return This object after the update.
     */
    constexpr fixed& operator*=(fixed rhs) noexcept
    {
        return *this = *this * rhs;
    }

    /** @brief Divide the stored value.
     * @param[in] rhs Right operand.
     * @return This object after the update.
     */
    constexpr fixed& operator/=(fixed rhs) noexcept
    {
        return *this = *this / rhs;
    }

    /** @brief Compare two fixed values.
     * @param[in] a Left operand.
     * @param[in] b Right operand.
     * @return True if the left operand equals the right.
     */
    friend constexpr bool operator==(fixed a, fixed b) noexcept
    {
        return a.value_ == b.value_;
    }

    /** @brief Compare two fixed values.
     * @param[in] a Left operand.
     * @param[in] b Right operand.
     * @return True if the left operand differs from the right.
     */
    friend constexpr bool operator!=(fixed a, fixed b) noexcept
    {
        return a.value_ != b.value_;
    }

    /** @brief Compare two fixed values.
     * @param[in] a Left operand.
     * @param[in] b Right operand.
     * @return True if the left operand is less than the right.
     */
    friend constexpr bool operator<(fixed a, fixed b) noexcept
    {
        return a.value_ < b.value_;
    }

    /** @brief Compare two fixed values.
     * @param[in] a Left operand.
     * @param[in] b Right operand.
     * @return True if the left operand does not exceed the right.
     */
    friend constexpr bool operator<=(fixed a, fixed b) noexcept
    {
        return a.value_ <= b.value_;
    }

    /** @brief Compare two fixed values.
     * @param[in] a Left operand.
     * @param[in] b Right operand.
     * @return True if the left operand is greater than the right.
     */
    friend constexpr bool operator>(fixed a, fixed b) noexcept
    {
        return a.value_ > b.value_;
    }

    /** @brief Compare two fixed values.
     * @param[in] a Left operand.
     * @param[in] b Right operand.
     * @return True if the left operand is at least the right.
     */
    friend constexpr bool operator>=(fixed a, fixed b) noexcept
    {
        return a.value_ >= b.value_;
    }
};

/** @brief Identify a fixed-point specialization at compile time. */
template <class T> inline constexpr bool is_fixed_v = false;

/** @brief Match the signed fixed-point formats supported by control components. */
template <int F, class R> inline constexpr bool is_fixed_v<fixed<F, R>> = true;

/**
 * @brief Saturating absolute value.
 * @param[in] x Signed input.
 * @return Magnitude, limited to the positive rail.
 */
template <int F, class R> constexpr fixed<F, R> abs(fixed<F, R> x) noexcept
{
    return x.raw() < 0 ? -x : x;
}

/**
 * @brief Compute the rounded square root with integer arithmetic.
 * @param[in] x Input in the target fixed-point format.
 * @return Square root in the same format. Nonpositive inputs yield zero.
 */
template <int F, class R> constexpr fixed<F, R> sqrt(fixed<F, R> x) noexcept
{
    using T = fixed<F, R>;
    if (x.raw() <= 0)
        return T{};
    const auto root = detail::rounded_root(static_cast<std::uint64_t>(x.raw()) * T::scale);
    return root > static_cast<std::uint64_t>((T::max)().raw()) ? (T::max)() : T::from_raw(static_cast<R>(root));
}
} // namespace cctl::ctl_component
