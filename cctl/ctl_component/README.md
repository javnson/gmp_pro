# C++17 control components

[中文](README_CN.md) · [Numerical tests](../tb/ctl_component_test/README.md) · [Source manager](../../tools/facilities_generator/src_mgr/README.md) · [Standalone C](../../ctl/component_f/README.md)

Add the repository root or the exported `gmp_inc` directory to the include path. Ordinary controllers are header-only. Plant models live in `cctl/component`. ADC codes, PWM counts and flags retain integer representations.

## Objects and signal order

```cpp
#include <cctl/ctl_component/intrinsic/complex/dq_pi.hpp>
#include <cctl/ctl_component/intrinsic/discrete/fir_filter.hpp>
#include <cctl/ctl_component/intrinsic/basic/slope_limiter.hpp>

namespace cc = cctl::ctl_component;

int main()
{
    cc::dq_pi<double> current;
    current.init(0.5, 20., 0.5, 20., 20000.);
    const auto u = current.step({{1., 0.}}, {{0., 0.}});

    cc::slope_limiter<double>::state ramp{};
    ramp.set_slopes(0.1, -0.1);
    cc::fir_filter<double, 2> average({0.5, 0.5});
    return average.step(ramp.step(u[0])) == 0.05 ? 0 : 1;
}
```

A `dq_pi<T>` owns both axes. The combined `step` integrates the reference error, adds optional feedforward, applies circular then rectangular limits and feeds the actual output back to both axes. Allocate a separate instance for every voltage or current loop. The fixed-size `fir_filter<T, Taps>` owns its coefficients and sample history. A copy evolves independently.

- Other modules usually expose the main state as `module<T>::state`. For modules with multiple states, use the specific type such as `encoder<double>::pos_encoder_t`. Initialize any required parameters before stepping. For example, `continuous_pid<T>::state` has `init`, `step_par`, `step_ser` and `clear` methods.
- [PVESS](../../ctl/suite/pgs_pvess/doc/CONTROL_CN.md) uses `dq_pi<T>::command` to read the previous integral before limiting. Call `advance` after modulation and coordinate conversion to update the integral for the next sample. Use only one update path per sample.
- Migrate old calls such as `module<T>::ctl_step_x(&state, input)` to `state.step(input)`. Check the `cpp_methods` mapping in the generator's `coverage.json`. Nullable services, callbacks and some stateless or cross-object algorithms have separate entry points. Keep any external signals alive while bound.

## Numeric types

```cpp
#include <cctl/ctl_component/intrinsic/complex/dq_pi.hpp>
namespace cc = cctl::ctl_component;
using Q = cc::fixed<16>;
using Z = cc::complex<Q>;

int main()
{
    cc::dq_pi<Q> loop;
    loop.configure({{Q(.5), Q(.5)}}, {{Q(.125), Q(.125)}});
    const auto u = loop.step({{Q(.5), Q(-.5)}}, {});
    const Z rotated = Z(u[0], u[1]) * Z(Q(0), Q(1));
    return rotated.real() == Q(.3125) && rotated.imag() == Q(.3125) ? 0 : 1;
}
```

| Type | Contract |
|---|---|
| [fixed<F, Rep>](numeric/fixed.hpp) | Signed int16_t or int32_t (default). Divide the raw value by 2 raised to F. Conversions are explicit. Rounding is to nearest with ties away from zero. Overflow saturates. Division by zero yields the signed rail or zero for 0/0. Negative square roots return zero. |
| [complex<T>](numeric/complex.hpp) | Use `+ - * /`, `conj`, `abs` and `norm`. Fixed-point multiplication and division combine widened terms before quantization. Use `abs(z)` directly for magnitude. |
| [vector<T,N>](numeric/vector.hpp) | Supports addition, subtraction, scaling, dot products, limiting, slicing and rotation. Given `[sin, cos]`, `phasor()` constructs `cos + j sin`. Positive-sequence Park rotation uses the conjugate, the inverse uses the original phasor. Both preserve zero sequence. |

The compile matrix covers float and double. Fixed-point tests cover the numeric types, dq PI, ramp limiting, biquad steps, FIR and vector operations. Check gain, intermediate and squared magnitude ranges. Supply discrete gains `Ki·Ts` using `configure` when the sampling frequency exceeds the scalar range. Verify scalar support separately for transcendental functions, variable argument lists, dynamic tuning and platform services. `dsa_dl_scope` uses the GMP DataLink and timing services with float or double.

## Maintenance

The [generator](../../tools/facilities_generator/control_variants/README.md) reads CTL formulas and Doxygen contracts to produce the marked headers. Maintain `numeric/`, `dq_pi.hpp` and `fir_filter.hpp` here. Rerun the numerical tests after changing either implementation or the reference. Legacy presets retain their original calibration data. Generate new hardware with [SDPE](../../tools/SDPE_v2/README.md) under `ctl/hardware_preset`. Applications supply the offline PMSM identification hooks. Use explicit ACIM SMO gains or supply an automatic tuning implementation.
