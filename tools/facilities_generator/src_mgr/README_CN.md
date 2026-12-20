# GMP 资源管理器

[English](README.md)

在用户配置器或开发者界面按 **Ctrl+F** 输入关键词，按 **Enter** 或 **Shift+Enter** 浏览结果，按 **Variants** 切换对应实现。搜索只定位节点。确认要使用该模块后，在用户配置器里双击勾选。

在本目录中可以用同一套索引查询模块名、中英文别名、文件路径、功能描述和 CTL 头文件中的接口名。

```powershell
python framework_module_search.py "dq PI"
python framework_module_search.py 双环 --variant float
python framework_module_search.py ctl_init_sine_analyzer --json
python framework_module_search.py cctl/ctl_component/intrinsic/complex/dq_pi.hpp
```

搜索 `dual_loop` 可定位到可复用的双轴 PI 模块。搭建电压电流双闭环时仍需分别配置两环的实例与信号连接。正弦分析仪和触发器共用一个 C 源文件，均归在 `dsa|dsa_trigger` 条目下。

| `gmp_framework_config.json` 中的根及模块键 | 入口头文件 | 使用方式 |
| --- | --- | --- |
| `ctl` → `component\|intrinsic\|complex\|dq_pi` | `ctl/component/intrinsic/complex/dq_pi.h` | 工程自选 C 数值类型 |
| `ctl` → `component_f\|intrinsic\|complex\|dq_pi` | `ctl/component_f/intrinsic/complex/dq_pi.h` | 整个 C 目标统一使用单精度 |
| `cctl` → `ctl_component\|intrinsic\|complex\|dq_pi` | `cctl/ctl_component/intrinsic/complex/dq_pi.hpp` | C++17 实例化 `cctl::ctl_component::dq_pi<float>` 或 `<double>` |

变更选项后先同步头文件和源文件，再为可执行目标或编译型库生成 CMake 配置。纯头文件选项允许 `gmp_src` 为空。手工构建独立 float 工程时，对整个目标定义 `GMP_CTL_PORTABLE`，添加镜像根目录和 `gmp_inc/ctl/component_f` 到头文件搜索路径。float 条目复用原始 C 源文件，只编译一次。需要另一套 C 数值类型时请使用独立目标。

选用 CSP 或显式依赖 core 服务时，工程使用完整 GMP 平台配置。float 目标需定义 `GMP_COMPONENT_F_USE_PLATFORM`，将 `SPECIFY_CTRL_GT_TYPE` 和 `SPECIFY_PARAMETER_GT_TYPE` 均设为 `USING_FLOAT_FPU`。两种实现的 `dsa_dl_scope` 均需要 `xplt.config.h`、Data Link 核心服务及平台临界区等接口。C++ 版本只链接核心支持源，控制算法在模板内实现。独立采集可选 `dsa_scope`。

## SDPE 硬件预设

SDPE 生成的头文件保留在 `ctl/hardware_preset/<family>/`。资源管理器加载时扫描实际存在的文件。新检出的仓库若缺少预设，请在配置好 `GMP_PRO_LOCATION` 后运行 `ctl/hardware_preset/gmp_sdpe_generate_all.bat`，然后重新打开资源管理器。重新生成会更新全局头文件，应先检查本地修改。

在两套 GUI 中按 **Ctrl+F** 搜索实体名，例如 `gmp_harmonia_3ph_lc_filter`。**Variants** 在已生成的 C 和 C++17 入口间切换。命令行也可执行以下查询。

```powershell
python framework_module_search.py gmp_harmonia_3ph_lc_filter --variant c
python framework_module_search.py gmp::hardware_preset::gmp_harmonia_3ph_lc_filter --variant cpp
```

- `ctl|hardware_preset|grid_lc_filter|gmp_harmonia_3ph_lc_filter` 导出 C 预设及子件。若宏使用 `real2param`，请按项目数值配置先包含 GMP 数学头。
- `ctl|hardware_preset_cpp|grid_lc_filter|gmp_harmonia_3ph_lc_filter` 仅导出独立的同名 `.hpp`，支持 `gmp::hardware_preset::gmp_harmonia_3ph_lc_filter<double>`。默认类型为 `float`。

预设条目由 SDPE 管理，开发者 GUI 中只读。原 `ctl/component`、`ctl/component_f`、`cctl/ctl_component` 下的兼容预设仍可通过旧路径选取。

## 维护方法

1. 在 `gmp_framework_dic.json` 中维护 C 条目的头文件、源文件、依赖和可选 `aliases`。ADC、DAC 和 PWM 的共用实现由接口内部包持有。四个聚合头在 `ctl|component|index` 单独登记，选择单个模块不会导出整个族。
2. 用[生成器](../control_variants/generate.py)更新派生头文件后，在本目录运行 `python framework_component_variants.py --write`。它按实际文件和包含关系刷新两套派生条目。`variant_of` 记录对应的 C 条目。各实现分别记录验收状态。
3. 运行以下检查。注册和导出验证之外，还需按各模块的测试台核验算法数值和硬件效果。

```powershell
python framework_component_variants.py --check
python facility_dependency_audit.py
python -m unittest discover
```
