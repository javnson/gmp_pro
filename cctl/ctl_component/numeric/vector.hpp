/**
 * @file vector.hpp
 * @brief Fixed-size, allocation-free control vectors and scalar domain selection.
 */
#pragma once

#include "complex.hpp"
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

namespace cctl::ctl_component
{
/** @brief True for a floating scalar or a signed saturating Q format. */
template <class T> inline constexpr bool is_control_scalar_v = std::is_floating_point_v<T> || is_fixed_v<T>;

/**
 * @brief Small value vector for phase quantities and synchronous-frame commands.
 * @tparam T Scalar used for each operation, including accumulation.
 * @tparam N Number of coordinates.
 * @details Aggregate initialization preserves the stored axis order. Use value
 * initialization for zeros. The vector owns its coordinates and never allocates.
 */
template <class T, std::size_t N> struct vector
{
    static_assert(N > 0, "A control vector requires at least one coordinate.");
    T dat[N]; ///< Contiguous samples in controller order.

    /**
     * @brief Access coordinate i, with i less than N.
     * @param[in] i Zero-based axis below N.
     * @return Mutable coordinate.
     */
    constexpr T& operator[](std::size_t i) noexcept
    {
        return dat[i];
    }
    /**
     * @brief Read coordinate i, with i less than N.
     * @param[in] i Zero-based axis below N.
     * @return Coordinate value by constant reference.
     */
    constexpr const T& operator[](std::size_t i) const noexcept
    {
        return dat[i];
    }

    /**
     * @brief Add a vector in the same coordinate system.
     * @param[in] other Vector to add.
     * @return This vector after addition.
     */
    constexpr vector& operator+=(const vector& other)
    {
        for (std::size_t i = 0; i < N; ++i)
            dat[i] += other[i];
        return *this;
    }
    /**
     * @brief Subtract a vector in the same coordinate system.
     * @param[in] other Vector to subtract.
     * @return This vector after subtraction.
     */
    constexpr vector& operator-=(const vector& other)
    {
        for (std::size_t i = 0; i < N; ++i)
            dat[i] -= other[i];
        return *this;
    }
    /**
     * @brief Apply a uniform scalar gain.
     * @param[in] gain Dimensionless multiplier.
     * @return This vector after scaling.
     */
    constexpr vector& operator*=(T gain)
    {
        for (auto& x : dat)
            x *= gain;
        return *this;
    }
    /**
     * @brief Return the component-wise sum.
     * @param[in] a First addend.
     * @param[in] b Second addend.
     * @return Sum in the original coordinate system.
     */
    friend constexpr vector operator+(vector a, const vector& b)
    {
        return a += b;
    }
    /**
     * @brief Return the component-wise difference.
     * @param[in] a Minuend.
     * @param[in] b Subtrahend.
     * @return Difference in the original coordinate system.
     */
    friend constexpr vector operator-(vector a, const vector& b)
    {
        return a -= b;
    }
    /**
     * @brief Return a scaled copy.
     * @param[in] v Input vector.
     * @param[in] gain Dimensionless multiplier.
     * @return Scaled vector.
     */
    friend constexpr vector operator*(vector v, T gain)
    {
        return v *= gain;
    }
    /**
     * @brief Return a scaled copy with the gain on the left.
     * @param[in] gain Dimensionless multiplier.
     * @param[in] v Input vector.
     * @return Scaled vector.
     */
    friend constexpr vector operator*(T gain, vector v)
    {
        return v *= gain;
    }

    /**
     * @brief Evaluate the inner product in axis order.
     * @param[in] other Second vector.
     * @return Sum of coordinate products in the selected scalar domain.
     */
    constexpr T dot(const vector& other) const
    {
        T result{};
        for (std::size_t i = 0; i < N; ++i)
            result += dat[i] * other[i];
        return result;
    }

    /**
     * @brief Squared Euclidean norm, subject to the range of T.
     * @return Sum of the squared coordinates.
     */
    constexpr T squared_norm() const
    {
        return dot(*this);
    }

    /**
     * @brief Project onto a magnitude bound without changing direction.
     * @param[in] radius_sq Nonnegative squared radius in the same units as squared_norm().
     * @return Original or scaled vector. A zero bound always returns zero.
     * @details Fixed-point vectors of up to three axes use widened raw squares.
     * On clipping, round the radius down, the length up and the output toward
     * zero so quantization cannot exceed the requested bound. For larger fixed
     * vectors allow scalar range for all squared terms and their sum.
     */
    vector limited_squared(T radius_sq) const
    {
        assert(radius_sq >= T{});
        // A small nonzero input can have a squared norm that rounds to zero.
        if (radius_sq == T{})
            return {};
        if constexpr (is_fixed_v<T> && N <= 3)
        {
            // Three int32_t squares require all 64 unsigned bits. Q31 cannot
            // represent even the squared length of the diagonal (-1, -1).
            std::uint64_t sum = 0;
            for (const auto& x : dat)
            {
                const std::int64_t word = x.raw();
                sum += static_cast<std::uint64_t>(word * word);
            }
            const auto bound = static_cast<std::uint64_t>(radius_sq.raw()) * T::scale;
            if (sum <= bound)
                return *this;
            const auto r = detail::rounded_root(bound);
            const auto m = detail::rounded_root(sum);
            const auto radius = static_cast<std::int64_t>(r - (r * r > bound));
            const auto length = static_cast<std::int64_t>(m + (m * m < sum));
            vector result{};
            for (std::size_t i = 0; i < N; ++i)
                result[i] = T::from_raw(static_cast<typename T::rep_type>(dat[i].raw() * radius / length));
            return result;
        }
        else
        {
            const T mag_sq = squared_norm();
            if (mag_sq <= radius_sq)
                return *this;
            if (radius_sq <= T(1e-12))
                return {};
            using std::sqrt;
            if constexpr (is_fixed_v<T>)
                return *this * (sqrt(radius_sq) / sqrt(mag_sq));
            else
            {
                // Retain the CTL expression in its normal range. Rescale large
                // finite inputs before the product or squared norm can erase direction.
                if (radius_sq <= T(1) ? std::isfinite(mag_sq) : mag_sq <= (std::numeric_limits<T>::max)() / radius_sq)
                    return *this * (radius_sq * (T(1) / sqrt(radius_sq * mag_sq)));
                T peak{};
                for (const auto& x : dat)
                    if (std::abs(x) > peak)
                        peak = std::abs(x);
                auto unit = *this;
                for (auto& x : unit.dat)
                    x /= peak;
                return unit * sqrt(radius_sq / unit.squared_norm());
            }
        }
    }

    /**
     * @brief Limit each coordinate independently.
     * @param[in] lower Minimum per coordinate.
     * @param[in] upper Maximum per coordinate.
     * @return Component-wise bounded copy.
     */
    constexpr vector clamped(const vector& lower, const vector& upper) const
    {
        vector result{};
        for (std::size_t i = 0; i < N; ++i)
        {
            assert(lower[i] <= upper[i]);
            result[i] = dat[i] < lower[i] ? lower[i] : dat[i] > upper[i] ? upper[i] : dat[i];
        }
        return result;
    }

    /**
     * @brief Copy the first M components, for example d and q from d-q-0.
     * @tparam M Number of leading components to copy.
     * @return An independent vector with no storage aliasing.
     */
    template <std::size_t M> constexpr vector<T, M> head() const
    {
        static_assert(M <= N, "Cannot extract more axes than the source contains.");
        vector<T, M> result{};
        for (std::size_t i = 0; i < M; ++i)
            result[i] = dat[i];
        return result;
    }

    /**
     * @brief Replace only the leading coordinates, preserving the zero sequence.
     * @tparam M Number of coordinates to replace.
     * @param[in] prefix New leading coordinates.
     */
    template <std::size_t M> constexpr void set_head(vector<T, M> prefix)
    {
        static_assert(M <= N, "Too many axes for the destination.");
        for (std::size_t i = 0; i < M; ++i)
            dat[i] = prefix[i];
    }

    /**
     * @brief Interpret the CTL sine-first orientation as cos(theta) + j sin(theta).
     * @return Cartesian unit phasor when the two input components are normalized.
     */
    template <std::size_t M = N, std::enable_if_t<M == 2 && M == N, int> = 0> constexpr complex<T> phasor() const
    {
        return {dat[1], dat[0]};
    }

    /**
     * @brief Rotate the first two axes by a complex phasor, preserving any zero sequence.
     * @param[in] rotation Use the conjugate positive-sequence phasor for the Park transform.
     * @return Transformed vector in the same scalar domain.
     */
    constexpr vector rotated(complex<T> rotation) const
    {
        static_assert(N >= 2, "A rotation needs at least two axes.");
        auto result = *this;
        const auto z = complex<T>(dat[0], dat[1]) * rotation;
        result[0] = z.real();
        result[1] = z.imag();
        return result;
    }
};
} // namespace cctl::ctl_component
