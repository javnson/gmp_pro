# CCTL PWM 边沿网格

[English](README.md)

[头文件](../../component/control_peripheral/pwm_edge_schedule.hpp) 以归一时间处理一个载波周期。独立于 MNA 拓扑、具体器件、调制算法及操作系统。固定容量只需存储未合并的输入边沿数。网格点和局部细分点按序生成，不分配网格缓冲区。

```cpp
#include <cctl/component/control_peripheral/pwm_edge_schedule.hpp>
cctl::pwm_edge_schedule<12> grid;
grid.add_pulse(0.16, 0.84);
grid.add_edge(0.37);
auto count = grid.for_each_interval(50, 2, [&](double left, double right) {
    solve((right - left) * carrier_period, (left + right) * 0.5);
});
grid.clear();
```

`add_pulse` 只接收不跨周期的有效导通区间，恒低、恒高均无内部翻转。跨周期和非对称死区由器件模型确定真实换流时刻后调用 `add_edge`。如需细分跨周期翻转的左右两段，在前一区间注册 1、在后一区间注册 0。归一时间容差为 `1e−13`，相邻同步边沿和基础点只处理一次。局部倍数 1 仅按事件切开基础区间。倍数大于 1 时，仅细分接触边沿的区间。输入无效或容量不足会抛出异常，适用于主机仿真。

## 独立合并建议

可将以下三处作为一个独立变更提交到 GMP 通用分支，先在目标分支单独执行下列测试。无需引入 PVESS、AM2434、GMP 控制器或板卡 SDK。源管理器现有 `cctl|component|control_peripheral` 已覆盖此目录下的 `*.hpp`。

- `cctl/component/control_peripheral/pwm_edge_schedule.hpp`
- `cctl/component/control_peripheral/peripheral_if.hpp` 中新增的 include
- `cctl/tb/pwm_edge_schedule_test/` 本目录

```powershell
$build = Join-Path $env:TEMP 'cctl_pwm_edge_schedule'
cmake -S cctl/tb/pwm_edge_schedule_test -B $build -DCMAKE_BUILD_TYPE=Release
cmake --build $build --config Release
ctest --test-dir $build -C Release --output-on-failure
```

单测覆盖网格内事件、对齐网格、重合事件、两边沿间只细分一次、端点事件、满幅和零宽、非法输入和容量异常。应用层的调制、死区方向和电路精度应在相应套件中分别验证。
