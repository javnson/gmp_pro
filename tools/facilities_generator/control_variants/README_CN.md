# 从 CTL 维护浮点入口和控制模板

[English](README.md) · [开发规范](../../../ctl/component/COMPONENT_DEVELOPMENT_SPEC.md) · [资源管理器](../src_mgr/README_CN.md) · [测试台](../../../cctl/tb/ctl_component_test/README_CN.md)

## 选择实现

| 工程需要 | 对应目录 | 入口 |
| --- | --- | --- |
| 按平台选择定点库、数学后端或控制配置 | [原始 C](../../../ctl/component/readme_cn.md) | 保留现有配置与 C 接口 |
| 原生单精度 C 控制 | [component_f](../../../ctl/component_f/README_CN.md) | 复用原 C 源，控制量与系数均为 float |
| 同时实例化单精度和双精度算法 | [ctl_component](../../../cctl/ctl_component/README_CN.md) | C++17 类模板，默认 float |

先用 Ctrl+F 或 `framework_module_search.py` 查找函数名、用途和原路径。`dual_loop` 可以找到双轴 PI，串级控制仍需两份独立状态。一个注册项可以包含多个头文件。`variant_of` 关联原项，`help_docs` 连接入口说明与数值测试台。

## 覆盖清单

| 族 | 有效 C 头 | 浮点 C 入口 | C++ 类模板 |
| --- | ---: | ---: | ---: |
| intrinsic | 44 | 44 | 44 |
| digital_power | 35 | 35 | 35 |
| motor_control | 51 | 51 | 51 |
| interface | 14 | 14 | 14 |
| dsa | 5 | 5 | 5 |
| hardware_preset | 33 | 33 | 33 |
| 合计 | 182 | 182 | 182 |

原库的四个根级聚合索引分别为 `digital_power.h`、`dsa.h`、`intrinsic.h`、`motor_control.h`，在 C 层维护。`Vienna_rectifier.h`、`spwm3d_modulator.h`、`TLE4971A.h` 和 `TMCS1133.h` 是预留头。测试目录内的辅助文件不发布。无独立控制功能的 `kinematics` 目录不计入实现数。

`generate.py` 只维护前五族的 149 组算法。表中 33 组预设是历史兼容接口，仍参加编译和数值回归。旧文件的生成说明只记录历史来源，请勿据此修改 C 文件重新提取常量。新硬件使用 [SDPE](../../SDPE_v2/README_CN.md) 在 `ctl/hardware_preset` 生成 C 和 C++17 输出，所有参数改动从模型源文件开始。

## 再生成与复查

以下命令从仓库根目录运行。生成工具用 Python 3.10 以上版本、Clang 预处理器和 clang-format。复核环境使用 Python 3.13、Clang 17.0.3、clang-format 20.1.8、Doxygen 1.12.0。不同格式化器版本可能导致文本差异。编译已有生成物不要求安装生成依赖。

```powershell
$work = Join-Path $env:LOCALAPPDATA 'gmp-build/control-variants'
$gen = 'tools/facilities_generator/control_variants'
$mgr = 'tools/facilities_generator/src_mgr'
python -m pip install -r "$gen/requirements.txt"
python -B "$gen/generate.py" --work "$work/generated"
python -B "$mgr/framework_component_variants.py" --write
python -B "$gen/generate.py" --work "$work/generated" --check
python -B "$mgr/framework_component_variants.py" --check
python -B "$mgr/facility_dependency_audit.py"
python -B -m unittest discover -s "$mgr"
python -B "$gen/check_docs.py" --work "$work/api"
python -B "$gen/verify.py" --work "$work/objects"
cmake -S cctl/tb/ctl_component_test -B "$work/bench"
cmake --build "$work/bench" --config Release --parallel
ctest --test-dir "$work/bench" -C Release --output-on-failure
```

在开发者命令行运行编译检查。可用 `--compiler`、`--formatter`、`--doxygen`、`--cc` 和 `--cxx` 指定对应工具。按族核查时给 `verify.py` 传 `--family intrinsic`，并在 CTest 中使用 `-L intrinsic`。一次只验证一个模块族时请为其指定独立工作目录。合入前还要跑完整组合编译、Debug 数值测试和应用回归。

## 如何判读

- `generate.py` 对可移植 C 浮点分支预处理，按声明匹配实现。它从原始注释中提取公开契约，保留控制整数类型、可变参数提升、外部服务和 C 的算术转换顺序。`coverage.json` 列出每个入口的类型、符号、依赖、源文件和仅有声明的接口。遇到生成文件漂移、预留头有了代码、新增未配对源或类型重名时应核查原因，过期文件不会自动删除。
- `check_docs.py` 继承 `ctl/doxyfile.config`，分别生成三套 HTML 和 XML。每套均检查输入文件数和 Doxygen 警告，另逐项核对 C 公开头里的类型、字段、枚举值、形参方向和返回说明。单精度入口通过 Doxygen 标签文件链接到同一份 C 参数表。文档检查不保证每个单位的物理含义正确，涉及角度、电流方向和采样周期的修改应另做波形或解析对照。
- `verify.py` 逐文件编译浮点 C 包装头和 C 实现，显式实例化每个 C++ 类的两种精度，并检查混合包含与错误配置拒绝。`results.csv` 逐项列出结果。`dsa_dl_scope` 使用完整平台配置，独立于可移植算法。
- [数值测试台](../../../cctl/tb/ctl_component_test/README_CN.md)核对各族代表性行为。编译通过、数值通过、实板验证是独立状态。脚本不会自动勾选 `sys_hw`。
- 预设中缺失的外部代码保留为 `_expression`，不可用的旧通道别名带 `@warning`。离线辨识的硬件回调由应用提供。ACIM SMO 需显式给出参数，`ctl_init_im_smo_consultant` 没有可验证的自动整定实现。
