# LC 并网与储能过渡阻尼

延续 [原例的编译方法](README_CN.md)。本扩展仍由电路、PV 跟网控制器、ESS 可切换控制器三个独立程序运行。旧工况默认 lc=0、damp=0，保留原 RL 电路和录波格式。以下命令在例程根目录执行，使用前先完成 Release 构建。输出同名文件会覆盖。

~~~powershell
$build = Join-Path $env:TEMP 'pvess-build'
$sil = Join-Path $build 'Release\pvess_sil.exe'
& $sil ipc=1 pwm=1 lc=1 pre=2.5 post=1.85 threshold=2.15 "out=$build\lc_off.csv"
& $sil ipc=1 pwm=1 lc=1 pre=2.5 post=1.85 threshold=2.15 damp=3 "out=$build\lc_on.csv"
& $sil ipc=1 pwm=1 lc=1 pre=1.85 post=2.5 threshold=2.15 reverse=1 damp=3 "out=$build\lc_back.csv"
python -B plant/generate_lc.py --check
python -B plant/validate_lc.py --exe "$build\plant\Release\pvess_lc_test.exe" --out "$build\plant_check"
python -B tests/lc_campaign.py $sil "$build\lc_cases" --jobs 12
~~~

最后一项在独立线程跑 359 组工况，另对 6 组关键事件进行独立进程逐字节比对。批量结果较大，请留出数 GB 空间。自动模式沿用原例的单次锁存逻辑。给定 pre、post、threshold 的作用不同。前两项只设置电路，最后一项用于控制器决策。请保留上面命令的阈值以重现触发。

## 物理电路

- [网表、拓扑、求解器与独立核验](plant/README_LC_CN.md)。每台逆变器桥侧串联 RL、出口并联一组三相浮星电容，每相带串联阻尼电阻。两台共用 PCC，无独立馈线。电网含串联 RL。两组相同支路合并后按单机容量定义 bc=0.06、rc=0.10，每台取 bc/2、2rc。允许 rc=0。无串阻频响复核建议 steps=40。
- 采用三线制，电容电流为两台桥侧电流之和减网侧电流。储能辨识器读取独立的网侧电流，控制环仍取各自的桥侧电流。外网源电压按 base 工作点扣除电容电流，SCR 按两台总容量计算。事件不重置电感电流或电容电压。
- lc=1 或 damp 非零时，在原 CSV 右侧补充 gd、gq（网侧边界电流），gmd、gmq（网侧周期平均电流），vcd、vcq（电容边界电压），add_d、add_q（本地坐标附加电流），gate、window（余量和过渡权重）。前六列在 RL 工况中不用于 LC 分析。

## 储能控制与边界

- [离散实现、限幅、单元测试](control/DAMPING_CN.md)。damp=0 关闭，1 常开，2 对称窗，3 按风险区间加权并预留电流余量，4 使用同一窗口且取消余量门控。low=1 不能与非零 damp 组合。
- 默认 kd=1.8、kqj=1.2、fd=110 Hz、bw=200 Hz，rise=0.04、fall=0.55、stop=0.95，head=0.18 pu、dmax=0.35 pu。窗口只作用于输出，滤波器连续跟踪。参数固定，SCR 估计仅用于选择何时切换。
- 可叠加 sag=0.5 jump=15 fault=0.45 clear=0.49，表示在该秒数区间电网电压源保留 50%、相角增加 15 度。noise 为储能电压测量两轴独立噪声的标准差。imax 同时约束两台电流给定，不能保证实际相电流不过限。无器件保护、死区或直流动态。
- 方向对照采用相同阻抗增量、mode=timed trigger=.4034、duration=.2，可加 reverse=1。以 p_P 在 430 至 600 ms 内的峰峰值表征振荡，另查 400 至 800 ms 全事件。固定时刻反向切换至弱网是机理对照。生产逻辑还需判断目标端点的稳定裕量，尤其需防止退出附加控制后再发散。

