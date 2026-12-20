/**
 * @file numeric.cpp
 * @brief Standalone arithmetic contracts for fixed-point control and complex phasors.
 */
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <limits>
#include <type_traits>

// Simulate a Windows SDK included by the host before the control headers.
// Keep the test portable and ensure the headers leave caller macros intact.
#ifndef min
#define min(a, b) (((a) < (b)) ? (a) : (b))
#endif
#ifndef max
#define max(a, b) (((a) > (b)) ? (a) : (b))
#endif
#include <cctl/ctl_component/numeric/complex.hpp>
#if !defined(min) || !defined(max)
#error "Control headers must preserve application macros."
#endif
#undef min
#undef max

using cctl::ctl_component::complex;
using cctl::ctl_component::fixed;
using cctl::ctl_component::is_fixed_v;

template class cctl::ctl_component::complex<double>;
template class cctl::ctl_component::complex<fixed<31>>;

namespace
{
using Q = fixed<8, std::int16_t>;
using Q31 = fixed<31>;
using I = fixed<0>;

static_assert(is_fixed_v<Q> && is_fixed_v<Q31> && !is_fixed_v<double>);
static_assert(sizeof(Q) == 2 && sizeof(Q31) == 4 && sizeof(complex<Q>) == 4);
static_assert(std::is_trivially_copyable_v<Q> && std::is_trivially_copyable_v<complex<Q>>);
static_assert(!std::is_convertible_v<Q, double> && !std::is_convertible_v<float, Q>);
static_assert(Q::fraction_bits == 8 && Q::scale == 256 && Q{}.raw() == 0);
static_assert(Q(0.5).raw() == 128 && Q(-0.5).raw() == -128);
static_assert((Q(-2) * Q(0.75) + Q(0.5)) / Q(2) == Q(-0.5));
static_assert(Q::epsilon() * Q(-0.5) == -Q::epsilon());
static_assert(Q::epsilon() / Q(-2) == -Q::epsilon());
static_assert(sqrt(Q(2.25)) == Q(1.5) && sqrt(Q(-1)) == Q{});
static_assert(-Q::min() == Q::max() && abs(Q::min()) == Q::max());
static_assert(Q(-1) / Q{} == Q::min() && Q(1) / Q{} == Q::max() && Q{} / Q{} == Q{});
static_assert(Q31(1) == Q31::max() && Q31(-1) == Q31::min());
static_assert(Q31::min() * Q31::min() == Q31::max() && Q31::min() / Q31::min() == Q31::max());
static_assert(Q31::min() + Q31::min() == Q31::min() && Q31::max() - Q31::min() == Q31::max());
static_assert(Q31::min() / Q31::epsilon() == Q31::min());
static_assert(I(std::numeric_limits<std::uint64_t>::max()) == I::max());
static_assert(I(std::numeric_limits<std::int64_t>::min()) == I::min());
static_assert(I::max() * I::max() == I::max() && I::min() / I(-1) == I::max());
static_assert(I(1) / I(2) == I(1) && I(1) / I(-2) == I(-1));
static_assert(static_cast<int>(Q(-1.75)) == -1 && static_cast<unsigned>(Q(-1.75)) == 0);
static_assert(static_cast<std::int8_t>(I(-1000)) == -128 && static_cast<std::uint8_t>(I(256)) == 255);
static_assert(static_cast<bool>(Q::epsilon()) && !static_cast<bool>(Q{}));

constexpr complex<Q> triangle(Q(3), Q(4));
static_assert(abs(triangle) == Q(5) && norm(triangle) == Q(25) && real(triangle) == Q(3) && imag(triangle) == Q(4));
static_assert(triangle * conj(triangle) == complex<Q>(Q(25)) && triangle / triangle == complex<Q>(Q(1)));
static_assert(triangle / Q{} == complex<Q>(Q::max(), Q::max()));
static_assert(triangle / complex<Q>{} == triangle / Q{});
static_assert(Q(2) * triangle == triangle * Q(2) && Q(1) + triangle == complex<Q>(Q(4), Q(4)));
static_assert(Q(1) / complex<Q>(Q(0), Q(1)) == complex<Q>(Q(0), Q(-1)));

static_assert(complex<double>(3, -4) / complex<double>(1, 2) == complex<double>(-1, -2));

// Raw squares sum to 2^63. A signed 64-bit sum would overflow.
constexpr complex<Q31> corner(Q31::min(), Q31::min());
static_assert(corner / corner == complex<Q31>(Q31::max()));
static_assert(corner * corner == complex<Q31>(Q31{}, Q31::max()));
static_assert(abs(corner) == Q31::max() && norm(corner) == Q31::max());
constexpr complex<Q31> lsb(Q31::epsilon(), Q31::epsilon());
static_assert(norm(lsb) == Q31{} && abs(lsb) == Q31::epsilon() && lsb / lsb == complex<Q31>(Q31::max()));
static_assert(complex<Q31>(Q31(0.5), Q31(0.5)) / corner == complex<Q31>(Q31(-0.5)));

// Keep checks active when NDEBUG is defined.
void require(bool ok, const char* operation, int sample)
{
    if (!ok)
    {
        std::fprintf(stderr, "%s failed at sample %d\n", operation, sample);
        std::exit(EXIT_FAILURE);
    }
}

// All inputs here have at most 16 raw bits. The reference products fit exactly in double.
int reference(double units)
{
    if (units <= -32768)
        return -32768;
    if (units >= 32767)
        return 32767;
    return static_cast<int>(std::round(units));
}

void scalar_contract()
{
    const double tie = 0.5 / Q::scale;
    require(Q(tie) == Q::epsilon() && Q(-tie) == -Q::epsilon(), "halfway", 0);
    require(Q(std::nextafter(tie, 0.0)) == Q{} && Q(std::nextafter(-tie, 0.0)) == Q{}, "below halfway", 0);
    const double inf = std::numeric_limits<double>::infinity();
    require(Q(inf) == Q::max() && Q(-inf) == Q::min(), "infinite input", 0);
    require(Q(std::numeric_limits<double>::quiet_NaN()) == Q{}, "NaN input", 0);
    require(Q(std::numeric_limits<double>::max()) == Q::max(), "finite overflow", 0);

    constexpr int probes[] = {-32768, -32767, -1024, -512, -255, -128, -1, 0, 1, 128, 255, 512, 1024, 32767};
    for (int a = -32768; a <= 32767; ++a)
    {
        const Q x = Q::from_raw(static_cast<std::int16_t>(a));
        require(Q(static_cast<double>(x)) == x && Q(static_cast<float>(x)) == x, "word round trip", a);
        require(abs(x).raw() == reference(std::abs(a)), "abs", a);
        require(sqrt(x).raw() == (a <= 0 ? 0 : reference(std::sqrt(a * Q::scale))), "sqrt", a);
        for (int b : probes)
        {
            const Q y = Q::from_raw(static_cast<std::int16_t>(b));
            require((x < y) == (a < b) && (x >= y) == (a >= b) && (x == y) == (a == b), "compare", a);
            Q v = x;
            require((v += y).raw() == reference(a + b), "addition", a);
            v = x;
            require((v -= y).raw() == reference(a - b), "subtraction", a);
            v = x;
            require((v *= y).raw() == reference(static_cast<double>(a) * b / Q::scale), "product", a);
            v = x;
            const int division = b       ? reference(static_cast<double>(a) * Q::scale / b)
                                 : a < 0 ? -32768
                                 : a > 0 ? 32767
                                         : 0;
            require((v /= y).raw() == division, "division", a);
        }
    }
}

void fixed_phasors()
{
    // Probe corners, near-cancelling products and divisors much smaller than one unit.
    constexpr int values[] = {-32768, -32767, -257, -128, -1, 0, 1, 128, 257, 32767};
    auto sample = [](int word) { return Q::from_raw(static_cast<std::int16_t>(word)); };
    int index = 0;
    for (int a : values)
        for (int b : values)
        {
            const complex<Q> x(sample(a), sample(b));
            require(abs(x).raw() == reference(std::hypot(a, b)), "phasor length", index);
            for (int c : values)
                for (int d : values)
                {
                    ++index;
                    const complex<Q> y(sample(c), sample(d));
                    const std::complex<double> lhs(a, b), rhs(c, d);
                    const auto p = lhs * rhs / static_cast<double>(Q::scale);
                    const auto product = x * y;
                    require(product.real().raw() == reference(p.real()) && product.imag().raw() == reference(p.imag()),
                        "phasor product",
                        index);
                    if (c == 0 && d == 0)
                        continue;
                    // Evaluate each rational directly. All integer numerators are exact in binary64.
                    const double den = c * static_cast<double>(c) + d * static_cast<double>(d);
                    const auto top = lhs * std::conj(rhs) * static_cast<double>(Q::scale);
                    const auto quotient = x / y;
                    require(quotient.real().raw() == reference(top.real() / den) &&
                                quotient.imag().raw() == reference(top.imag() / den),
                        "phasor division",
                        index);
                }
        }
}

template <class T> void floating_phasors()
{
    using Z = complex<T>;
    Z x;
    x.real(T(3));
    x.imag(T(-4));
    const Z y(T(1), T(2));
    require(norm(x) == T(25) && abs(x) == T(5) && x * conj(x) == Z(T(25)), "magnitude", 0);
    require(x / y == Z(T(-1), T(-2)) && T(1) - x == Z(T(-2), T(4)), "Cartesian arithmetic", 0);
    auto v = x;
    v += y;
    v -= y;
    v *= y;
    v /= y;
    v *= T(2);
    v /= T(2);
    require(v == x && -v == -x && +v != y, "in-place operators", 0);
    const T peak = (std::numeric_limits<T>::max)();
    const Z diagonal = Z(peak, peak / 2) / Z(T(0.75), T(0.75));
    require(std::isfinite(diagonal.real()) && diagonal.real() == peak, "large numerator", 0);
    for (T scale : {std::numeric_limits<T>::min(), T(1), std::numeric_limits<T>::max()})
    {
        const Z large(scale, scale);
        require(large / large == Z(T(1)), "scaled diagonal division", 0);
        const Z vertical(scale / T(2), scale);
        require(vertical / vertical == Z(T(1)), "scaled vertical division", 0);
    }
}
} // namespace

int main()
{
    scalar_contract();
    fixed_phasors();
    floating_phasors<float>();
    floating_phasors<double>();
    std::puts("PASS: all 65536 signed Q8 words, 10000 phasor pairs, Q31 boundaries, float and double.");
    return EXIT_SUCCESS;
}
