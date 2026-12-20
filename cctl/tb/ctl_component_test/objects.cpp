/**
 * @file objects.cpp
 * @brief Run actual object updates in three scalar domains with independent histories.
 */
#include <cctl/ctl_component/digital_power/basic/virtual_imp.hpp>
#include <cctl/ctl_component/intrinsic/basic/slope_limiter.hpp>
#include <cctl/ctl_component/intrinsic/complex/dq_pi.hpp>
#include <cctl/ctl_component/intrinsic/discrete/biquad_filter.hpp>
#include <cctl/ctl_component/intrinsic/discrete/fir_filter.hpp>
#include <cctl/ctl_component/motor_control/interface/encoder.hpp>
#include <cmath>
#include <cstdio>
#include <limits>

namespace cc = cctl::ctl_component;

#define REQUIRE(expr)                                                                                                  \
    do                                                                                                                 \
    {                                                                                                                  \
        if (!(expr))                                                                                                   \
        {                                                                                                              \
            std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr);                                                    \
            return false;                                                                                              \
        }                                                                                                              \
    } while (0)

template <class T> bool check_controller()
{
    using regulator = cc::dq_pi<T>;
    using pair = typename regulator::pair_type;
    const T half(0.5);
    const pair reference{{half, -half}}, gain{{half, half}}, per_sample{{T(0.125), T(0.125)}};
    regulator first, second;
    first.configure(gain, per_sample);
    second.init(half, T(2500), half, T(2500), T(20000));
    const auto a = first.step(reference, {});
    REQUIRE(a[0] == T(.3125) && a[1] == T(-.3125));
    REQUIRE(first.step(reference, {})[0] == T(.375));
    REQUIRE(second.step(reference, {})[0] == a[0]);
    first.clear();
    REQUIRE(first.step(reference, {})[0] == a[0]);
    first.set_circle_limit(half);
    first.enable_circle_limit();
    first.enable_feedforward();
    first.clear();
    const auto limited = first.step({}, {}, {{T(0.75), T(1)}});
    REQUIRE(std::abs(double(limited[0]) - 0.3) < 0.00003);
    REQUIRE(std::abs(double(limited[1]) - 0.4) < 0.00003);
    REQUIRE(first.axis[0].i_term == limited[0] - T(0.75));
    first.set_circle_limit(T{});
    REQUIRE(first.step(reference, {}).squared_norm() == T{});
    REQUIRE(regulator::command(half, half, T(0.125)) == T(0.375));
    REQUIRE(regulator::advance(T{}, half, T(-.125), half, half, T{}, T(1)) == T(.125));
    REQUIRE(regulator::advance(T{}, half, T(-.125), T{}, half, T{}, T(1)) == T(.25));

    typename cc::biquad_filter<T>::state filter{};
    filter.b[0] = filter.b[1] = half;
    REQUIRE(filter.step(T(1)) == half && filter.step(T{}) == half);
    filter.clear();
    REQUIRE(filter.step(T{}) == T{});
    typename cc::slope_limiter<T>::state ramp{};
    ramp.set_slopes(half, -half);
    REQUIRE(ramp.step(T(1)) == half && ramp.step(T(-1)) == T{});
    const cc::vector<T, 3> dq0{{T(1), half, T(3)}};
    const auto v = dq0.template head<2>() - gain;
    REQUIRE(v[0] == half && v[1] == T{});
    REQUIRE((T(2) * v + gain).dot(gain) == T(1));
    cc::fir_filter<T, 3> fir({half, T(.25), -half});
    REQUIRE(fir.step(T(1)) == half && fir.step(T{}) == T(.25));
    auto copy = fir;
    copy.clear();
    REQUIRE(copy.step(T{}) == T{} && fir.step(T{}) == -half);

    const pair angle{{T(1), T{}}};
    const auto rotated = dq0.rotated(angle.phasor().conj());
    REQUIRE(rotated[0] == half && rotated[1] == T(-1) && rotated[2] == T(3));
    REQUIRE(rotated.rotated(angle.phasor())[0] == dq0[0]);
    cc::fir_filter<cc::complex<T>, 2> rotate({angle.phasor(), cc::complex<T>{}});
    REQUIRE(rotate.step({T(1), half}).real() == -half);
    return true;
}

template <class T> bool check_zero_limit(T small)
{
    cc::dq_pi<T> loop;
    loop.configure({}, {});
    loop.enable_feedforward();
    loop.enable_circle_limit();
    loop.set_circle_limit(T{});
    const auto u = loop.step({}, {}, {{small, -small}});
    // Squaring the small input rounds to zero, so inspect each output directly.
    REQUIRE(u[0] == T{} && u[1] == T{});
    REQUIRE(loop.axis[0].i_term == -small && loop.axis[1].i_term == small);
    return true;
}

template <class T> bool check_large_vector()
{
    const T peak = (std::numeric_limits<T>::max)();
    const cc::vector<T, 2> high{{peak / T(2), -peak}};
    const auto limited = high.limited_squared(T(1));
    REQUIRE(std::abs(limited[0] - T(1) / std::sqrt(T(5))) < T(1e-6));
    REQUIRE(limited[1] == T(-2) * limited[0]);

    // Squared magnitude fits, but the product with the squared bound overflows.
    const cc::vector<T, 2> scaled{{std::sqrt(peak) / T(2), T{}}};
    const auto clipped = scaled.limited_squared(T(100));
    REQUIRE(clipped[0] == T(10) && clipped[1] == T{});
    return check_zero_limit((std::numeric_limits<T>::min)());
}

template <class Q> bool check_fixed_vector()
{
    const Q low = Q::min();
    const cc::vector<Q, 3> corner{{low, low, low}};
    const auto limited = corner.limited_squared(Q(.25));
    REQUIRE(limited[0] == limited[1] && limited[1] == limited[2]);
    const double magnitude = -double(limited[0]) * std::sqrt(3.);
    REQUIRE(magnitude <= .5 && magnitude > .5 - 3. / Q::scale);
    const cc::vector<Q, 2> inside{{Q(.25), Q(.25)}};
    REQUIRE(inside.limited_squared(Q(.25))[0] == Q(.25));
    return check_zero_limit(Q::epsilon());
}

int main()
{
    if (!check_controller<float>() || !check_controller<double>() || !check_controller<cc::fixed<16>>())
        return 1;
    if (!check_large_vector<float>() || !check_large_vector<double>() ||
        !check_fixed_vector<cc::fixed<8, std::int16_t>>() || !check_fixed_vector<cc::fixed<16>>() ||
        !check_fixed_vector<cc::fixed<31>>())
        return 5;
    cc::encoder<double>::pos_encoder_t position{};
    position.init(2, 4096);
    if (position.step(512) != .25 || position.encif.position != .125)
        return 4;
    cc::virtual_imp<double>::state z{};
    z.init(0.25, 0., 20000.);
    if (z.step(2.) != .5)
        return 2;
    using math = cc::control_math<double>;
    math::ctl_matrix2_t rotation{};
    math::ctl_matrix2_set(&rotation, 0, 1, -1.);
    math::ctl_matrix2_set(&rotation, 1, 0, 1.);
    cc::complex<double> a, b;
    math::ctl_matrix2_eigenvalues_complex(&rotation, &a, &b);
    const auto product = a * b;
    return (a.imag() == 1. && b.imag() == -1. && product.real() == 1. && product.imag() == 0.) ? 0 : 3;
}
