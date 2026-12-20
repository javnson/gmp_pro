# C++17 控制组件

[English](README.md) · [数值测试](../tb/ctl_component_test/README_CN.md) · [资源选择](../../tools/facilities_generator/src_mgr/README_CN.md) · [独立 C 库](../../ctl/component_f/README_CN.md)

这里放控制器，`cctl/component` 放仿真对象。构建时将 GMP 根目录或资源管理器导出的 `gmp_inc` 加入包含路径。普通控制器只需 C++17 头文件。ADC/PWM 编码和计数器使用整数，控制量、状态和系数使用所选标量。

## 使用对象

`dq_pi<T>` 直接持有两轴状态。`step` 按参考减反馈计算误差，更新两个积分项，叠加可选前馈，先做圆形限幅，再做矩形限幅，最后按实际输出回算。给电压环、电流环各建一个对象，每拍只更新一次。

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

- `dq_pi` 和 `fir_filter<T, Taps>` 是独立对象。FIR 的系数和环形历史按值存放，拷贝后各自运行，无动态分配。
- 其他模块通常用 `模块<T>::state` 取得主要状态类型。一个模块包含多种状态时，也可指定具体类型，例如 `encoder<double>::pos_encoder_t`。需要标定的对象先调用相应的初始化方法。`continuous_pid<T>::state` 对应 `init`、`step_par`、`step_ser`、`clear` 等成员。生成记录 `coverage.json` 给出 C 函数与成员方法的对应关系。
- [PVESS](../../ctl/suite/pgs_pvess/doc/CONTROL_CN.md) 在限幅前用 `dq_pi<T>::command` 读取旧积分状态，限幅及坐标变换后用 `advance` 回算下一拍积分。不要对同一状态再调用 `step`。
- C++ 调用方需由 `模块<T>::ctl_step_x(&state, input)` 迁移至 `state.step(input)` 等成员形式。可空服务、函数指针回调、无状态算法和跨对象工具保留独立入口。绑定外部信号的对象要求信号源存活至最后一次计算。

## 标量和复数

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

| 类型 | 数值约定 |
|---|---|
| [fixed<F, Rep>](numeric/fixed.hpp) | `Rep` 为 int16_t 或默认 int32_t。实际值为原始整数除以 2 的 F 次方。显式转换，最接近舍入，中点远离零，溢出饱和。非零数除以零取同号端点，零除零为零。负数平方根返回零。 |
| [complex<T>](numeric/complex.hpp) | 用 `+ - * /`、`conj`、`abs`、`norm` 计算。定点复乘、复除先合并加宽的各项，再量化结果。若只需模长，直接用 `abs(z)`。 |
| [vector<T,N>](numeric/vector.hpp) | 按相序或 d、q、零序存放。支持加减、缩放、内积、限幅、截取和旋转。角度信号顺序为 `[sin, cos]`，`phasor()` 构造 `cos + j sin`。正序 Park 采用共轭相量，逆变换采用原相量，保留零序。 |

浮点控制器的编译覆盖范围为 float 和 double。定点验证覆盖数值类、双轴 PI、斜率限制、双二阶滤波器的逐拍计算、FIR 和向量运算。先确认增益、中间和、平方和都在量程内。频率过大时用 `configure` 传入预先离散化的 `Ki·Ts`。依赖超越函数、可变参数、动态标定或平台接口的模块需单独验证可用的标量和精度。`dsa_dl_scope` 仍使用 GMP DataLink 与时钟服务，支持 float 和 double。

## 维护边界

[生成器](../../tools/facilities_generator/control_variants/README_CN.md)读取原始 CTL 公式和注释，生成标有来源的对象方法。`numeric/`、`dq_pi.hpp`、`fir_filter.hpp` 在此直接维护。修改这些实现或 C 对照仍须复跑数值测试。历史预设仅保留原有取值，新增硬件由 [SDPE](../../tools/SDPE_v2/README_CN.md) 在 `ctl/hardware_preset` 生成。PMSM 离线辨识需要应用提供硬件操作。ACIM SMO 应显式传入增益，可选自动整定由应用实现。
