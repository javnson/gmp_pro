# C++17 控制器模板

本目录下的 `hardware_preset` 只保留历史接口和原标定。请在 [SDPE](../../tools/SDPE_v2/README_CN.md) 维护新硬件，并从 `ctl/hardware_preset` 引用生成的 `.h` 或 `.hpp`。

[English](README.md) · [原始 C](../../ctl/component/readme_cn.md) · [单精度 C](../../ctl/component_f/README_CN.md) · [数值测试](../tb/ctl_component_test/README_CN.md)

`cctl/component` 放置仿真元件。本目录放置控制算法，路径对应 `ctl/component`。模板默认参数为 `float`，可显式选用 `double`。一个实例的控制状态、系数和控制运算采用相同精度。ADC、PWM 计数和枚举保留整数类型。类型别名 `real_gt` 和可变参数提升使用 double。

## 最小示例

把 GMP 仓库根目录加到 C++17 头文件搜索路径。普通模板可直接使用，C 与 C++ 对象分别持有状态。

```cpp
#include <cctl/ctl_component/intrinsic/complex/dq_pi.hpp>

template<class T>
T one_tick(T reference, T measured)
{
    using D = cctl::ctl_component::dq_pi<T>;
    return D::ctl_dq_pi_axis_command(T(0.2), reference - measured, T(0), T(0));
}

float u32 = one_tick(1.0f, 0.8f);
double u64 = one_tick(1.0, 0.8);
```

完整双轴控制器使用 `D::ctl_dq_pi_t` 和 `D::ctl_init_dq_pi`。在泛型上下文中，嵌套类型名前加 `typename`。PVESS 需要等外部电压矢量限幅和调制完成后才知道实际残差，因而将 `ctl_dq_pi_axis_command` 和 `ctl_step_dq_pi_axis_integral` 分别放在指令计算与积分回算位置。见 [PVESS 控制说明](../../ctl/suite/pgs_pvess/doc/CONTROL_CN.md)。

## 对应规则与范围

- 类型名采用头文件主名，连字符转下划线。函数与状态保留原 C 名称，放在模板作用域内。公共向量和算术见 [control_math.hpp](detail/control_math.hpp)。
- 以可移植浮点配置展开条件分支。IQ、CLA、CMSIS、不同 FOC 算法选择等平台配置仍由原始 C 层负责。双精度不会恢复原始板卡常量中已经舍入的小数。
- 硬件宏常量映射为小写成员。外部未定义的板级代码或公式以 `_expression` 字符串保留。函数式宏按小写方法调用，TI DLOG 使用 `DLOG_4CH_F_FUNC`。通用 `MY_BOARD_*` 默认映射由 C 预设选择。
- `dsa_dl_scope` 使用实际 Data Link 与时钟服务，需全平台配置并链接对应 core 源。PMSM 离线辨识保留应用钩子，调用时需为相应精度提供实现。`ctl_init_im_smo_consultant` 仍为声明，ACIM 请使用带明确增益的 `ctl_init_im_smo`。
- 每个头文件标明 C 来源和关联实现。请在原 C 层修订公式或注释，按[生成与验收步骤](../../tools/facilities_generator/control_variants/README_CN.md)更新本目录。
