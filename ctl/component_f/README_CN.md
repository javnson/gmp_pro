# 独立单精度 C 控制库

[English](README.md) · [浮点配置](config.h) · [数学与坐标运算](detail/control_math.h) · [双轴 PI](intrinsic/complex/dq_pi.h)

将整个 `component_f` 文件夹复制到应用，允许改名。将复制后的目录加入头文件搜索路径，保持内部相对布局。编译需 C99 或更新版本、标准 C 库、数学函数和 binary32 `float`。无需 GMP 仓库、平台宏、生成器、外部控制源码、堆分配或启动框架。使用 FPU 时，按照目标器件配置编译器和浮点 ABI。

## 最小验证

将下例保存为 `check.c`。假设目录改名为 `flight_ctrl`，在支持单独链接数学库的平台可运行 `cc -std=c99 -O2 -Iflight_ctrl check.c -lm -o check`。程序成功返回 0。

```c
#include "intrinsic/complex/dq_pi.h"

int main(void)
{
    ctl_dq_pi_t loop = {0};
    ctl_vector2_t ref = {{0.25f, -0.5f}}, measured = {{0.0f, 0.0f}}, output;
    ctl_init_dq_pi(&loop, 0.2f, 15.0f, 0.2f, 15.0f, 20000.0f);
    ctl_step_dq_pi(&loop, &ref, &measured, NULL, &output);
    return fabsf(output.dat[0] - 0.0501875f) < 1e-7f &&
           fabsf(output.dat[1] + 0.1003750f) < 1e-7f ? 0 : 1;
}
```

示例使用并联 PI，给定和反馈均为标幺值。20 kHz 对应 50 µs 的采样间隔。实际应用在初始化阶段设定参数，每拍只调用一次更新函数，并跨拍保存控制器实例。电压环和电流环各需一份状态。示例增益仅用于核对首拍结果。

## 移植约定

- 149 个算法头覆盖 `intrinsic`、`digital_power`、`motor_control`、`interface` 和 `dsa`。`ctrl_gt`、`parameter_gt`、`real_gt` 均为 `float`。计数器和 ADC、PWM 编码保留整数类型。数学函数使用 `sqrtf` 等单精度入口。可变参数录波受 C 默认提升规则约束，如需避免 double 提升，请使用定通道数接口。
- [FIR](intrinsic/discrete/fir_filter.h) 由调用者提供系数和独占历史数组。`ctl_init_fir_filter(&fir, n, taps, samples, capacity)` 的容量以 float 元素计，至少为 n。保存这两个数组直至最后一次更新结束，初始化失败后不得对未初始化实例执行更新。没有堆申请和销毁步骤。
- [触发录波](dsa/dsa_dl_scope.h) 的 `ctl_init_dsa_dl_scope_workspace(&scope, data, 16, 2, 20000)` 将 16 个 float 分为两半，前半区按通道存储 2 路各 4 点，后半区保留触发前历史。初始化后在采样时调用 `ctl_step_dsa_dl_scope_2ch`，默认在第 0 路零值上升沿触发。`CTL_SCOPE_READY` 时可读取数据，或在初始化后绑定 `scope.publish` 和 `scope.context`。回调同步执行。由应用负责并发保护与传输，读完后调用 `ctl_dsa_dl_scope_arm`。
- [PMSM 离线辨识](motor_control/pmsm_offline_id/pmsm_offline_id_sm.h) 驱动真实硬件时，应用必须实现头内声明的 `ctl_id_*` 和 `ctl_disable_pmsm_offline_id` 外部函数，负责采样、PWM 和校准写入。[ACIM 观测器](motor_control/observer/acim_smo.h) 可使用带显式参数的 `ctl_init_im_smo`。如需 `ctl_init_im_smo_consultant`，自动整定规则由应用提供。
- `hardware_preset` 含 33 份历史标定快照。不同电机的通用宏可能重名，请分开使用。硬件型号标识、可选换算和未布线通道以预设中的说明为准。切勿把缺失标定当成零值。新增硬件请在原仓库的 SDPE 中维护。

## 维护说明

部署只需本目录。维护仓库时，带生成标记的 147 个算法头及数学头由 `tools/facilities_generator/control_variants/generate.py` 的 `standalone.py` 从算法源与 Doxygen 契约导出。独立配置、FIR 工作区及采集回调在本目录直接维护。名称相同的旧版可配置 C 控制器与本库没有二进制兼容承诺，请在同一编译单元内选择一种。
