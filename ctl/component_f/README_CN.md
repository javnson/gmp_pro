# 单精度 C 控制组件

本目录下的 `hardware_preset` 只保留历史接口和原标定。请在 [SDPE](../../tools/SDPE_v2/README_CN.md) 维护新硬件，并从 `ctl/hardware_preset` 引用生成的 `.h` 或 `.hpp`。

[English](README.md) · [原始 C](../component/readme_cn.md) · [C++17](../../cctl/ctl_component/README_CN.md) · [数值测试](../../cctl/tb/ctl_component_test/README_CN.md)

此目录提供与 `ctl/component` 相同的相对路径和 C 函数名。`ctrl_gt` 和 `parameter_gt` 都固定为 `float`。包装头先校验数值配置，再引入原始 C 声明。控制公式和具名 C 实现只有一份。

## 如何使用

在[资源管理器](../../tools/facilities_generator/src_mgr/README_CN.md)中按 Ctrl+F 搜索 `dual_loop`，用 Variants 选择 `component_f`，再勾选需要的模块。要手工构建可移植程序，应在**全部** C 编译单元定义 `GMP_CTL_PORTABLE`，并把 `ctl/component_f` 放在仓库根目录和其他工程配置目录之前。也可对每个编译单元强制包含 `ctl/component_f/config.h`。有外部函数时，还要编译其原始 `.c` 和传递依赖。资源管理器会选择这些源文件。

```c
#include <ctl/component_f/intrinsic/complex/dq_pi.h>

void configure_current_loop(ctl_dq_pi_t *loop)
{
    ctl_init_dq_pi(loop, 0.2f, 15.0f, 0.2f, 15.0f, 20000.0f);
}
```

本例的增益仅演示参数顺序。两轴 PI 共用向量限幅。电压环和电流环各自需要独立的状态。20 kHz 对应 50 µs 的更新间隔。

## 配置约束

- 完整平台工程可定义 `GMP_COMPONENT_F_USE_PLATFORM`，并让平台配置选择两种浮点类型。Data Link Scope 还要求完整的 GMP 时钟、临界区和数据链服务。
- 在同一 C 链接目标中保持统一 ABI。请勿将已为 double 或定点编译的对象与单精度入口混用。同进程双精度对照可用 C++ 模板。
- 数值预设保留原宏。硬件不存在的采样通道不能当成零值。启用板级默认值前请检查对应预设的 `@warning`。
- 在原始 C 声明处维护 API 文档和单位。此目录的 Doxygen `@see` 会指向原始声明。变更后按[生成与验收步骤](../../tools/facilities_generator/control_variants/README_CN.md)更新。
