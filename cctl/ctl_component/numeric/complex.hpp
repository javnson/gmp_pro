/**
 * @file complex.hpp
 * @brief Cartesian phasors with floating or signed fixed-point coordinates.
 */
#pragma once

#include "fixed.hpp"
#include <cmath>

namespace cctl::ctl_component
{
/**
 * @brief A Cartesian pair in a single arithmetic domain.
 * @tparam T Floating-point type or fixed specialization for both coordinates.
 * @details Fixed-point products and quotients round and saturate each output only
 * after combining both terms. This preserves cancellation and keeps small divisor
 * magnitudes below one scalar count from disappearing. Use abs(z) for magnitude:
 * sqrt(norm(z)) can lose precision or saturate early in a restricted format.
 */
template <class T> class complex
{
    static_assert(std::is_floating_point_v<T> || is_fixed_v<T>, "Select a floating-point or fixed-point scalar.");
    T real_;
    T imag_;

    // Each raw product fits in int64_t. Two positive products can sum to exactly 2^63.
    static constexpr std::uint64_t squares(std::int64_t a, std::int64_t b) noexcept
    {
        return static_cast<std::uint64_t>(a * a) + static_cast<std::uint64_t>(b * b);
    }

    // Return round((p + q) * 2^bits / divisor) in raw counts. The divisor lies in [1, 2^63].
    // Produce quotient bits from the remainder instead of forming a potentially 94-bit numerator.
    template <class Q = T>
    static constexpr Q combine(std::int64_t p, std::int64_t q, std::uint64_t divisor, int bits) noexcept
    {
        const bool negative = p < -q;
        const std::uint64_t magnitude = p >= 0 && q >= 0 ? static_cast<std::uint64_t>(p) + static_cast<std::uint64_t>(q)
                                                         : static_cast<std::uint64_t>(negative ? -(p + q) : p + q);
        const auto limit = static_cast<std::uint64_t>((Q::max)().raw()) + negative;
        auto result = magnitude / divisor;
        if (result > (limit >> bits))
            return negative ? (Q::min)() : (Q::max)();
        auto rest = magnitude % divisor;
        for (int i = 0; i < bits; ++i)
        {
            rest *= 2;
            result *= 2;
            if (rest >= divisor)
            {
                rest -= divisor;
                ++result;
            }
        }
        result += (rest * 2 >= divisor);
        if (result > limit)
            return negative ? (Q::min)() : (Q::max)();
        const auto word = static_cast<std::int64_t>(result);
        return Q::from_raw(static_cast<typename Q::rep_type>(negative ? -word : word));
    }

  public:
    using value_type = T; ///< Coordinate type.

    /**
     * @brief Construct from Cartesian components or promote a real scalar.
     * @param[in] real Real coordinate.
     * @param[in] imag Imaginary coordinate.
     */
    constexpr complex(T real = T{}, T imag = T{}) noexcept : real_(real), imag_(imag)
    {
    }

    /** @brief Read the real coordinate. @return In-phase component. */
    constexpr T real() const noexcept
    {
        return real_;
    }

    /** @brief Read the imaginary coordinate. @return Quadrature component. */
    constexpr T imag() const noexcept
    {
        return imag_;
    }

    /** @brief Set the real coordinate.
     * @param[in] x New in-phase component.
     */
    constexpr void real(T x) noexcept
    {
        real_ = x;
    }

    /** @brief Set the imaginary coordinate.
     * @param[in] y New quadrature component.
     */
    constexpr void imag(T y) noexcept
    {
        imag_ = y;
    }

    /** @brief Conjugate the phasor. @return A copy with negated imaginary coordinate. */
    constexpr complex conj() const noexcept
    {
        return {real_, -imag_};
    }

    /** @brief Compute squared magnitude. @return Sum of squares in the coordinate format. */
    constexpr T norm() const noexcept
    {
        if constexpr (is_fixed_v<T>)
        {
            const auto a = static_cast<std::int64_t>(real_.raw());
            const auto b = static_cast<std::int64_t>(imag_.raw());
            return combine(a * a, b * b, T::scale, 0);
        }
        else
            return real_ * real_ + imag_ * imag_;
    }

    /** @brief Compute magnitude without narrowing intermediate squares. @return Nonnegative vector length. */
    constexpr T abs() const noexcept
    {
        if constexpr (is_fixed_v<T>)
        {
            const auto root = detail::rounded_root(squares(real_.raw(), imag_.raw()));
            return root > static_cast<std::uint64_t>((T::max)().raw())
                       ? (T::max)()
                       : T::from_raw(static_cast<typename T::rep_type>(root));
        }
        else
            return std::hypot(real_, imag_);
    }

    /** @brief Unary plus. @return Both coordinates unchanged. */
    constexpr complex operator+() const noexcept
    {
        return *this;
    }

    /** @brief Negate each coordinate. @return The opposite phasor. */
    constexpr complex operator-() const noexcept
    {
        return {-real_, -imag_};
    }

    /** @brief Add phasors.
     * @param[in] a First addend.
     * @param[in] b Second addend.
     * @return Coordinate-wise sum.
     */
    friend constexpr complex operator+(complex a, complex b) noexcept
    {
        return {a.real_ + b.real_, a.imag_ + b.imag_};
    }

    /** @brief Subtract phasors.
     * @param[in] a Minuend.
     * @param[in] b Subtrahend.
     * @return Coordinate-wise difference.
     */
    friend constexpr complex operator-(complex a, complex b) noexcept
    {
        return {a.real_ - b.real_, a.imag_ - b.imag_};
    }

    /** @brief Multiply Cartesian phasors.
     * @param[in] lhs First factor.
     * @param[in] rhs Second factor.
     * @return Rotated and scaled phasor.
     */
    friend constexpr complex operator*(complex lhs, complex rhs) noexcept
    {
        if constexpr (is_fixed_v<T>)
        {
            const std::int64_t a = lhs.real_.raw(), b = lhs.imag_.raw();
            const std::int64_t c = rhs.real_.raw(), d = rhs.imag_.raw();
            return {combine(a * c, -b * d, T::scale, 0), combine(a * d, b * c, T::scale, 0)};
        }
        else
            return {lhs.real_ * rhs.real_ - lhs.imag_ * rhs.imag_, lhs.real_ * rhs.imag_ + lhs.imag_ * rhs.real_};
    }

    /** @brief Divide Cartesian phasors.
     * @param[in] lhs Dividend.
     * @param[in] rhs Divisor.
     * @return Quotient. A zero divisor applies scalar division by zero to each coordinate.
     */
    friend constexpr complex operator/(complex lhs, complex rhs) noexcept
    {
        if (rhs.imag_ == T{})
            return lhs / rhs.real_;
        if constexpr (is_fixed_v<T>)
        {
            const std::int64_t a = lhs.real_.raw(), b = lhs.imag_.raw();
            const std::int64_t c = rhs.real_.raw(), d = rhs.imag_.raw();
            const auto denominator = squares(c, d);
            return {combine(a * c, b * d, denominator, T::fraction_bits),
                combine(b * c, -a * d, denominator, T::fraction_bits)};
        }
        else
        {
            // Scale large finite components before forming sums. Divide by the larger
            // coordinate first so neither squared magnitude nor its reciprocal is needed.
            T a = lhs.real_, b = lhs.imag_, c = rhs.real_, d = rhs.imag_;
            const auto magnitude = [](T x) { return x < T{} ? -x : x; };
            const T half = (std::numeric_limits<T>::max)() / 2;
            if (magnitude(c) > half || magnitude(d) > half ||
                ((magnitude(a) > half || magnitude(b) > half) && (magnitude(c) > T(0.5) || magnitude(d) > T(0.5))))
            {
                a /= 2;
                b /= 2;
                c /= 2;
                d /= 2;
            }
            if (magnitude(c) >= magnitude(d))
            {
                const T ratio = d / c, divisor = c + d * ratio;
                return {(a + b * ratio) / divisor, (b - a * ratio) / divisor};
            }
            const T ratio = c / d, divisor = d + c * ratio;
            return {(a * ratio + b) / divisor, (b * ratio - a) / divisor};
        }
    }

    /** @brief Scale a phasor.
     * @param[in] z Input phasor.
     * @param[in] k Real gain.
     * @return Scaled phasor.
     */
    friend constexpr complex operator*(complex z, T k) noexcept
    {
        return {z.real_ * k, z.imag_ * k};
    }

    /** @brief Apply a gain from the left.
     * @param[in] k Real gain.
     * @param[in] z Input phasor.
     * @return Scaled phasor.
     */
    friend constexpr complex operator*(T k, complex z) noexcept
    {
        return z * k;
    }

    /** @brief Divide each coordinate by a real scalar.
     * @param[in] z Input phasor.
     * @param[in] k Real divisor.
     * @return Scaled phasor, with the scalar type's zero-division behavior.
     */
    friend constexpr complex operator/(complex z, T k) noexcept
    {
        return {z.real_ / k, z.imag_ / k};
    }

    /** @brief Apply a scalar gain in place.
     * @param[in] k Real gain.
     * @return This object after scaling.
     */
    constexpr complex& operator*=(T k) noexcept
    {
        return *this = *this * k;
    }

    /** @brief Divide both coordinates in place.
     * @param[in] k Real divisor.
     * @return This object after scaling.
     */
    constexpr complex& operator/=(T k) noexcept
    {
        return *this = *this / k;
    }

    /** @brief Add to the stored value.
     * @param[in] rhs Right operand.
     * @return This object after the update.
     */
    constexpr complex& operator+=(complex rhs) noexcept
    {
        return *this = *this + rhs;
    }

    /** @brief Subtract from the stored value.
     * @param[in] rhs Right operand.
     * @return This object after the update.
     */
    constexpr complex& operator-=(complex rhs) noexcept
    {
        return *this = *this - rhs;
    }

    /** @brief Multiply the stored value.
     * @param[in] rhs Right operand.
     * @return This object after the update.
     */
    constexpr complex& operator*=(complex rhs) noexcept
    {
        return *this = *this * rhs;
    }

    /** @brief Divide the stored value.
     * @param[in] rhs Right operand.
     * @return This object after the update.
     */
    constexpr complex& operator/=(complex rhs) noexcept
    {
        return *this = *this / rhs;
    }

    /** @brief Compare two complex values.
     * @param[in] a Left operand.
     * @param[in] b Right operand.
     * @return True if the left operand equals the right.
     */
    friend constexpr bool operator==(complex a, complex b) noexcept
    {
        return a.real_ == b.real_ && a.imag_ == b.imag_;
    }

    /** @brief Compare two complex values.
     * @param[in] a Left operand.
     * @param[in] b Right operand.
     * @return True if the left operand differs from the right.
     */
    friend constexpr bool operator!=(complex a, complex b) noexcept
    {
        return !(a == b);
    }
};

/** @brief Extract the real coordinate through argument-dependent lookup.
 * @param[in] z Input phasor.
 * @return In-phase component.
 */
template <class T> constexpr T real(complex<T> z) noexcept
{
    return z.real();
}

/** @brief Extract the imaginary coordinate through argument-dependent lookup.
 * @param[in] z Input phasor.
 * @return Quadrature component.
 */
template <class T> constexpr T imag(complex<T> z) noexcept
{
    return z.imag();
}

/** @brief Conjugate a phasor through argument-dependent lookup.
 * @param[in] z Input phasor.
 * @return Conjugate phasor.
 */
template <class T> constexpr complex<T> conj(complex<T> z) noexcept
{
    return z.conj();
}

/** @brief Compute squared magnitude through argument-dependent lookup.
 * @param[in] z Input phasor.
 * @return Sum of squares.
 */
template <class T> constexpr T norm(complex<T> z) noexcept
{
    return z.norm();
}

/** @brief Compute magnitude through argument-dependent lookup.
 * @param[in] z Input phasor.
 * @return Vector length.
 */
template <class T> constexpr T abs(complex<T> z) noexcept
{
    return z.abs();
}
} // namespace cctl::ctl_component
