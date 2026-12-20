# 共用 dq 坐标的跟网与构网给定移交

本模块在 inv_gfm_handover.h 中提供可独立使用的 C 内联函数。坐标、单位、相序和峰值基准由调用方统一，状态由每一台变流器分别持有。每拍最多执行一次所选的移交路径。调用方在使能前和下一次待机前重置状态。各向量分量使用 p.u.，标幺角 1.0 对应 $2\pi$ rad。定点工程应保证差值、积分和角度累加均可表示。

## 方法和接口

| 函数 | 调用时机 | 作用 |
|---|---|---|
| ctl_reset_inv_gfm_handover | 上电及每次完成后准备下一次移交 | 清除捕获与跟踪状态，写入当前实际给定 |
| ctl_takeover_inv_gfm_angle | 切换触发沿调用一次 | 返回工作角加上备用角相对工作角的偏差，保留展开角 |
| ctl_mix_inv_gfm_reference | 每拍 | 同一坐标系下混合两套给定，可与 inv_gfm_transition.h 的频率融合配合 |
| ctl_track_inv_gfm_reference | 备用期，每拍在给定限幅后调用 | 保存正在使用的给定，并用可选积分增益跟踪工作侧与备用侧的给定差 |
| ctl_match_inv_gfm_reference | 接管首拍及其后 | 首次捕获测量，之后释放至实时目标。可传电压或电流 |
| ctl_release_inv_gfm_reference | 接管首拍及其后 | latch 为 1 时冻结上一拍给定与新目标的偏差，为 0 时冻结备用期的跟踪状态 |

各支路在同一台设备内互斥。矢量的两轴按 d、q 顺序排列，使用同一标幺基准。角度移交的两个参数需使用同一角度单位，光储例程用弧度。调用前应保证所有输入有限，指针有效。以下示例中的 applied 为上一拍已经限幅的真实给定，standby 为目标模式在同一参考系内算出的未限幅候选值。

~~~c
#include <ctl/component/digital_power/inv/inv_gfm_handover.h>

/* 每台设备独立分配 s，启用前调用一次。 */
ctl_reset_inv_gfm_handover(&s, &applied);

/* 每拍执行。触发前的 applied 在本拍完成限幅后刷新。 */
if (!fired) {
    ctl_track_inv_gfm_reference(&s, &applied, &standby, gain);
} else {
    ctl_release_inv_gfm_reference(&s, &target, progress, latch, &command);
    /* command 还须通过原有电流限幅，之后送入电流内环。 */
}
~~~

- 直接移交的 progress 在两个方向上均由 0 走到 1，触发拍取 0。触发后 fired 必须保持，直到释放结束。完成后可以重置状态并进入下一次待机。该接口本身不决定切换方向、驻留时间和触发阈值。
- 锁存法令 gain 为 0，latch 为 1。首拍直接返回上一拍给定，避免相消舍入。后续命令为实时目标加 (1−progress) 倍捕获偏差。若限值或坐标发生突变，须先重映射。
- 备用跟踪令 latch 为 0，并用 gain = 1−exp(−2π f T) 离线计算积分增益。跟踪只在备用期执行。增益越小，越难跟上触发前的快速扰动。首拍连续性没有硬保证。
- 参考匹配改用 ctl_match_inv_gfm_reference，在独立状态上锁存电压或电流。向电压参考移交时，先混合参考，再代入电压调节或虚拟导纳。测量与内部给定不是同一对象，不能保证接管首拍的电流给定始终连续。

## 相角接管与坐标连续性

`ctl_takeover_inv_gfm_angle(active, mismatch)` 是无状态标量加法。`mismatch` 为备用角减工作角，两者应先对齐旋转方向、参考零点与展开圈数。返回值保留原角度单位。函数不做角度归一、相位跟踪、同步判定或积分器重映射。下例将触发标志的上升沿与释放期区分开，`was_fired` 由每一实例独立保存，初始为 0。

~~~c
if (fired && !was_fired) {
    theta = ctl_takeover_inv_gfm_angle(theta, delta_theta);
}
was_fired = fired;
~~~

光储例程默认共用一个积分角，接管偏差为零。设置 `angle=5` 时在每次触发拍施加 $5\pi/180$ rad 的偏差，再做坐标变换。`de` 是另一项内电势扰动，不属于角度接口。使用锁存路径时，局部 $dq$ 给定首拍即使逐位等于上一拍，公共系矢量仍随角度旋转。仅考虑额外角差 $\delta$ 时，公共系增量模为 $2\|r\||\sin(\delta/2)|$。后续若需保持物理矢量连续，应由调用方将原局部给定旋转 $-\delta$，并核查积分状态及限幅。

[接管偏差与多次请求示例](../../../suite/pgs_pvess/doc/CONTROL_CN.md) 使用一次偏差注入模拟备用角误差，未独立运行第二套同步器。

## GFL 电流环选项与验证范围

正序电流环的两个宏定义在 [gfl_core.h](gfl_core.h)。同一目标的所有编译单元应使用一致的选项。默认保留串联 PI 和原解耦方向。电流以桥侧流向 PCC 为正且坐标系正向旋转时，可选择相应的注入方向。两项选择均不改变负序环、功率定义或外设极性。

| 编译宏 | 0（默认） | 1 |
|---|---|---|
| `GFL_CURRENT_PI_PARALLEL` | 积分增量 $K_p K_i e T_s$ | 积分增量 $K_i e T_s$ |
| `GFL_DECOUPLE_INJECTION_POSITIVE` | $(X i_q,-X i_d)$ | $(-X i_q,X i_d)$ |

$K_i=2\pi f_z K_p$，$T_s$ 为控制周期，$X=2\pi f_{base} L I_{base}/V_{base}$。解耦系数在配置时转换到 `ctrl_gt`。若原定点工程人为补偿过系数截断，升级时需核对该补偿。

[主机回归](../../../tb/pgs_pvess/README_CN.md)包含以下检查。

- [移交接口](../../../tb/pgs_pvess/control/test_inv_handover.c)在 float、double、IQ24 三种格式下检查进度边界、两轴跟踪、锁存、相角和独立状态。
- [正序电流环](../../../tb/pgs_pvess/control/test_gfl_contract.c)在 float、double 下检查两宏的四种组合。IQ24 仅核验解耦系数、方向和关闭时清零。现有 IQmath 乘法在部分主机输入下有误差，未验证 IQ24 的 PI 精度、主动阻尼和整机闭环。这些主机测试也不构成目标板验证。

## 论文与工程适配

- [Liu 等，TPEL 2024](https://doi.org/10.1109/TPEL.2024.3373659) 式 (1) 是角速度融合。例程采用统一触发和三次进度，未复现其双分支 SCR 查表。
- [Chao 等，Energies 2026](https://doi.org/10.3390/en19020549) 式 (13) 后半和式 (14) 对应同一相角下的频率积分与电流指令混合。本例没有实现该文基于 MMC 电流加速度的系数调节器。
- [Gao 等，TIA 2025](https://doi.org/10.1109/TIA.2024.3471728) 图 3、4 及式 (14) 给出角度移交和运行点匹配。本例用本地采样代替预求的稳态电压及功率，三次释放代替待稳态恢复。
- [Jiang 等，Electronics 2025](https://doi.org/10.3390/electronics14193963) 图 15、16 给出双轴电流锁存。本例在单一角度状态下用时限偏置实现，未重建独立预同步角和两套可复位外环。
- [Ruan 等，TIA 2026](https://doi.org/10.1109/TIA.2026.3706647) 图 3、式 (1) 给出 OP/SBY 思路。此处只给电流给定接口增加备用跟踪积分器，不能照搬该文的驻留时间证明。

[光储双机例程](../../../suite/pgs_pvess/README_CN.md)提供[控制与保护说明](../../../suite/pgs_pvess/doc/CONTROL_CN.md)、三进程 SIL 和独立回归测试入口。
