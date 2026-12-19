# 五种共端点切换对照

先按 [构建说明](README_CN.md) 编译 Release 并运行 CTest。五条路径共用同一储能 PLL、VSG、电流环和饱和处理，光伏维持 GFL。电路与阻尼参数见 [LC 算例](LC_CN.md)，文献对应关系与独立接口见 [INV 控制模块](../../component/digital_power/inv/HANDOVER_CN.md)。

| method | 交接机制 | 触发后的同步率 | 可用 damp |
|---|---|---|---|
| x | X，原虚拟电抗路径 a/(aR+jX) | 连续融合 | 0 至 5 |
| y | Y，电流给定仿射融合 a/(R+jX) | 连续融合 | 0 至 5 |
| gao | G，正向捕获本地 d 轴电压，反向捕获桥侧电流 | 首拍接管 | 仅 0 |
| latch | L，锁存上一拍限幅给定与当前新目标之差 | 首拍接管 | 0、3、5 |
| track | T，备用积分器预先跟踪两个端点的差 | 首拍接管 | 仅 0 |

五种实现用于隔离机制。两端共用同一积分角和局部电流 PI。默认情况下，G、L、T 接管时不重置物理积分角，保留原 PLL 积分泄放和 VSG 后台更新。对 G，正向过渡电压给定为 (1−w)vd_s + wE，q 轴目标维持 0，反向电流为 (1−w)i_s + wI0d。对 L、T，接管后的电流给定为新目标加 (1−w) 倍的冻结修正。w 为沿当前切换方向的三次进度。T 的备用跟踪参数 track_hz 默认 50 Hz，允许 0.01 至 5000 Hz。G、L、T 在触发拍改变同步率，a_sync 直接到达目标值。

**L 加阻尼。** 先以锁存偏差形成释放给定，再叠加按计划构网权重 a 调度的阻尼。正向 a=w，反向 a=1−w。两个方向的触发拍窗口值均为零。若误用 a_sync 开窗，整个释放段都会没有注入。给定连续性限于原坐标和限值不变的正常区，接管角误差会改变公共系电流矢量。故障给定也可覆盖正常给定。

damp=5 是 damp=3 protect=2 的简写，要求 lc=1。G、T 可单独设置 protect=2 保留保护。protect=2 时自动和定时的反向请求都接受闭锁检查。详见 [故障保护与扩展参数](PROTECTION_CN.md)。

~~~powershell
$build = Join-Path $env:TEMP 'pvess-build'
$sil = Join-Path $build 'Release\pvess_sil.exe'
foreach ($m in 'x','y','gao','latch','track') {
    & $sil ipc=1 pwm=1 lc=1 "method=$m" pre=2.5 post=1.85 threshold=2.15 "out=$build\f_$m.csv"
    & $sil ipc=1 pwm=1 lc=1 "method=$m" pre=1.85 post=2.5 threshold=2.15 reverse=1 "out=$build\r_$m.csv"
}
& $sil ipc=1 pwm=1 lc=1 method=y damp=3 pre=2.5 post=1.85 threshold=2.15 "out=$build\yd.csv"
& $sil ipc=1 pwm=1 lc=1 diag=1 method=latch damp=3 pre=2.5 post=1.85 threshold=2.15 "out=$build\ld.csv"
python -B tests/extension_regression.py $sil
python -B tests/compare_campaign.py $sil "$build\comparison" --jobs 12
~~~

原五路径批量脚本不包含上述新增的锁存加阻尼专项试验。批量输出写入指定目录下的 scan 子目录，生成 490 组录波、campaign.csv 和 campaign.txt，建议预留 8 GB。每组由同一线程运行独立的电路与两个控制实例，三进程运行另用 ipc=1。默认命令行仍为旧路径。不要把旧版控制器程序与新版主程序混用，SIL 帧版本已更新。

- 显式指定 method 会补充 CSV 列。a 为计划构网权重，a_sync 为实际同步权重。raw_d、raw_q 为实时目标，corr_d、corr_q 为参考移交或跟踪修正，共同构成原限幅和附加阻尼前的本地给定。给定限幅后请读 b_rd、b_rq。连续融合时修正列为零。
- 不指定 method 时保留历史参数和 CSV。linear=1 与 method=y 在数学上等效，浮点运算顺序不同。method 不能与 linear=1 或 low=1 同时启用。直接移交只支持 auto、timed 模式。默认每次仿真锁存一次，mode=timed 可用 repeat 计划三次交接。
- tests/test_inv_handover.c 在 float 与 double 下独立检查 INV。tests/transfer_regression.py 比较双向事件、捕获计算、释放、历史路径及进程一致性。tests/extension_regression.py 检查锁存加阻尼的三次触发、角度偏差和故障闭锁等。电流校验还需查看两台桥的实际峰值。
