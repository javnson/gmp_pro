# 维护独立 C 控制库和 C++17 控制对象

[English](README.md) · [开发规范](../../../ctl/component/COMPONENT_DEVELOPMENT_SPEC.md) · [资源管理器](../src_mgr/README_CN.md) · [测试台](../../../cctl/tb/ctl_component_test/README_CN.md)

## 选择实现

| 工程需要 | 对应目录 | 入口 |
| --- | --- | --- |
| 按平台选择定点库、数学后端或控制配置 | [原始 C](../../../ctl/component/readme_cn.md) | 保留现有配置与 C 接口 |
| 原生单精度 C 控制 | [component_f](../../../ctl/component_f/README_CN.md) | 可复制的 C99 头文件，独立于 GMP |
| 用模板选择控制量类型和算法行为 | [ctl_component](../../../cctl/ctl_component/README_CN.md) | 对象方法及复数、向量与定点运算 |

先用 Ctrl+F 或 `framework_module_search.py` 查找函数名、用途和原路径。`dual_loop` 可以找到双轴 PI，串级控制仍需两份独立状态。一个注册项可以包含多个头文件。`variant_of` 关联原项，`help_docs` 连接入口说明与数值测试台。

## 覆盖清单

| 族 | 有效 C 头 | 独立浮点 C | C++ 类模板 |
| --- | ---: | ---: | ---: |
| intrinsic | 44 | 44 | 44 |
| digital_power | 35 | 35 | 35 |
| motor_control | 51 | 51 | 51 |
| interface | 14 | 14 | 14 |
| dsa | 5 | 5 | 5 |
| hardware_preset | 33 | 33 | 33 |
| 合计 | 182 | 182 | 182 |

原库的四个根级聚合索引分别为 `digital_power.h`、`dsa.h`、`intrinsic.h`、`motor_control.h`，在 C 层维护。`Vienna_rectifier.h`、`spwm3d_modulator.h`、`TLE4971A.h` 和 `TMCS1133.h` 是预留头。测试目录内的辅助文件不发布。无独立控制功能的 `kinematics` 目录不计入实现数。

`generate.py` 核对前五族的 149 组算法。两套库各有 147 个自动生成的算法头及一个数学头，直接维护的实现分别如下。

- [独立 C99](../../../ctl/component_f/README_CN.md) 维护 `config.h`、使用外部缓冲的 FIR 和带发布回调的触发录波。`standalone.py` 生成局部类型、单精度数学和相对引用。部署时只复制整个目录。
- [C++17](../../../cctl/ctl_component/README_CN.md) 维护 `numeric/`、双轴 PI 和定长 FIR。`cpp_api.py` 从语法树提取状态对象和成员操作，将标量和向量计算转换为表达式。可空状态、回调等保留单独入口。C++ 的 `dsa_dl_scope` 依赖 GMP 平台。

表中 33 组预设是历史兼容接口，仍参加编译和数值回归。旧文件的生成说明只记录历史来源，请勿据此修改 C 文件重新提取常量。新硬件使用 [SDPE](../../SDPE_v2/README_CN.md) 在 `ctl/hardware_preset` 生成 C 和 C++17 输出，所有参数改动从模型源文件开始。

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
python -B -m unittest discover -s "$gen"
python -B -m unittest discover -s "$mgr"
python -B "$gen/check_docs.py" --work "$work/api"
python -B "$gen/verify.py" --work "$work/objects"
python -B "$mgr/verify_control_exports.py" --work "$work/exports"
cmake -S cctl/tb/ctl_component_test -B "$work/bench"
cmake --build "$work/bench" --config Release --parallel
ctest --test-dir "$work/bench" -C Release --output-on-failure
```

在开发者命令行运行编译检查。可用 `--compiler`、`--formatter`、`--doxygen`、`--cc` 和 `--cxx` 指定对应工具。按族核查时给 `verify.py` 传 `--family intrinsic`，并在 CTest 中使用 `-L intrinsic`。一次只验证一个模块族时请为其指定独立工作目录。合入前还要跑完整组合编译、Debug 数值测试和应用回归。

## 如何判读

- `generate.py` 从 C 可移植浮点分支匹配声明和实现，提取注释。`coverage.json` 的 `cpp_methods` 列出由 C 函数生成的成员方法，`native_cpp` 标识独立维护的对象。检查新增源、类型重名、未解析声明和多余文件。`--check` 不改写仓库文件。
- `check_docs.py` 按 `ctl/doxyfile.config` 分别构建三套 HTML 和 XML，核对各自的文件与警告，并检查原始 C 的类型、字段、枚举、参数方向与返回值契约。角度、电流方向和采样周期等物理含义需要单独通过参考值验证。
- `test_cpp_api.py` 检查状态成员、同名参数和 Doxygen 对应关系。`verify.py` 将独立 C 库复制并改名后逐头编译，同时检查原始 C、两种精度的 C++ 模板和组合包含。非 MSVC 的组合 C 用例使用严格 C99，C++ 检查成员遮蔽。整类显式实例化前，测试程序按应用签名声明 13 个外部接口的特化，覆盖 float 与 double。这里只检查 ACIM 自动整定和 PMSM 离线辨识的接口，实际驱动仍由应用实现。`results.csv` 记录逐项结果。`verify_control_exports.py` 在隔离的镜像中编译资源管理器导出的单项，编译进程不使用 GMP 环境变量。
- [数值测试台](../../../cctl/tb/ctl_component_test/README_CN.md)覆盖各族代表性行为、定点算术、对象状态和平台录波。编译、数值与实板验证分别记录。脚本不会自动勾选 `sys_hw`。
- 历史标定中的缺失表达式和不可用别名按各库头文件的说明处理。离线辨识硬件操作由应用提供。ACIM SMO 需显式传入参数，使用 `ctl_init_im_smo_consultant` 时由应用提供整定逻辑。
