# GMP 资源管理器

[English](README.md)

在用户配置器或开发者界面按 **Ctrl+F** 输入关键词，按 **Enter** 或 **Shift+Enter** 浏览结果，按 **Variants** 切换对应实现。搜索只定位节点。确认要使用该模块后，在用户配置器里双击勾选。

在本目录中可以用同一套索引查询模块名、中英文别名、文件路径、功能描述和 CTL 头文件中的接口名。

```powershell
python framework_module_search.py "dq PI"
python framework_module_search.py 双环 --variant float
python framework_module_search.py ctl_init_sine_analyzer --json
python framework_module_search.py cctl/ctl_component/intrinsic/complex/dq_pi.hpp
python framework_module_search.py cctl::ctl_component::fixed --variant cpp
```

搜索 `dual_loop` 可定位到可复用的双轴 PI 模块。搭建电压电流双闭环时仍需分别配置两环的实例与信号连接。正弦分析仪和触发器共用一个 C 源文件，均归在 `dsa|dsa_trigger` 条目下。

| `gmp_framework_config.json` 中的根及模块键 | 入口头文件 | 使用方式 |
| --- | --- | --- |
| `ctl` → `component\|intrinsic\|complex\|dq_pi` | `ctl/component/intrinsic/complex/dq_pi.h` | 工程自选 C 数值类型 |
| `ctl` → `component_f\|intrinsic\|complex\|dq_pi` | `ctl/component_f/intrinsic/complex/dq_pi.h` | 自包含 C99 单精度头文件 |
| `cctl` → `ctl_component\|intrinsic\|complex\|dq_pi` | `cctl/ctl_component/intrinsic/complex/dq_pi.hpp` | C++17 实例化 `cctl::ctl_component::dq_pi<float>` 或 `<double>` |

### 部署控制器

- **单精度 C**。可直接复制 [component_f](../../../ctl/component_f/README_CN.md) 整个目录，也可以只同步选中的模块及其相对引用。例如双轴 PI 只需 `dq_pi.h`、`continuous_pid.h`、`detail/control_math.h` 和 `config.h`。保留相对层次，将复制后的目录加入包含路径，即可使用 `#include <intrinsic/complex/dq_pi.h>`。工具链需提供 C99 数学函数，部分平台链接时需要 `-lm`。无需 GMP 平台宏、运行时或原始 CTL 源文件。`dsa_dl_scope` 通过应用回调交接采样数据。
- **C++17**。以镜像根目录 `gmp_inc` 为包含路径。选择双轴 PI 会自动带入 `numeric` 目录内的定点、复数、向量类和相关控制头文件。按完整类名搜索 `cctl::ctl_component::fixed`、`cctl::ctl_component::complex`、`cctl::ctl_component::vector`，可定位共享的 `ctl_component|_internal` 包。见 [C++ 数值和控制器接口](../../../cctl/ctl_component/README_CN.md)。
- **工程同步**。切换实现后使用 `all` 模式更新头文件及源文件，清除旧的 `gmp_src` 残留，再为可执行目标或编译型库重新生成 CMake 配置。仅选择独立控制头文件时，默认生成的镜像和 CMake 文件可随工程搬迁。生成时需要 `GMP_PRO_LOCATION`，搬迁后的构建无需该环境变量。`src_only` 模式或显式启用 `emit_external_include_paths` 会保留到原仓库的引用。
- **混合选择**。显式选择原始 CTL、CSP、core 或 C++ 的 `dsa_dl_scope` 会保留各自的平台依赖。C++ 的 Data Link 适配器需要完整 GMP 配置。原始 C 和独立单精度库的若干 C 类型与函数同名，应在不同的翻译单元使用。

保存配置时保留旧版模块组和暂时缺失的 SDPE 条目，恢复预设后可重新同步。独立 SDPE 预设可以和独立控制器一起搬迁。使用 GMP 数值转换的预设仍保留数学库依赖。若独立头文件缺失，同步会在清理旧镜像前中止。请先补齐并同步头文件，再生成 CMake。

开发者界面允许修改验收记录，派生控制条目的路径和依赖由 `framework_component_variants.py` 管理。反向头文件同步跳过已标记的生成头及历史控制预设。请修改算法源或生成器输入，重新生成并验证。

## SDPE 硬件预设

SDPE 生成的头文件保留在 `ctl/hardware_preset/<family>/`。资源管理器加载时扫描实际存在的文件。新检出的仓库若缺少预设，请在配置好 `GMP_PRO_LOCATION` 后运行 `ctl/hardware_preset/gmp_sdpe_generate_all.bat`，然后重新打开资源管理器。重新生成会更新全局头文件，应先检查本地修改。

在两套 GUI 中按 **Ctrl+F** 搜索实体名，例如 `gmp_harmonia_3ph_lc_filter`。**Variants** 在已生成的 C 和 C++17 入口间切换。命令行也可执行以下查询。

```powershell
python framework_module_search.py gmp_harmonia_3ph_lc_filter --variant c
python framework_module_search.py gmp::hardware_preset::gmp_harmonia_3ph_lc_filter --variant cpp
```

- `ctl|hardware_preset|grid_lc_filter|gmp_harmonia_3ph_lc_filter` 导出 C 预设及子件。若宏使用 `real2param`，请按项目数值配置先包含 GMP 数学头。
- `ctl|hardware_preset_cpp|grid_lc_filter|gmp_harmonia_3ph_lc_filter` 仅导出独立的同名 `.hpp`，支持 `gmp::hardware_preset::gmp_harmonia_3ph_lc_filter<double>`。默认类型为 `float`。

预设条目由 SDPE 管理，开发者 GUI 中只读。原 `ctl/component`、`ctl/component_f`、`cctl/ctl_component` 下的历史预设仍可通过旧路径选取。

## 维护方法

1. 在 `gmp_framework_dic.json` 中维护 C 条目的头文件、源文件、依赖和可选 `aliases`。ADC、DAC 和 PWM 的共用实现由接口内部包持有。四个聚合头在 `ctl|component|index` 单独登记，选择单个模块不会导出整个族。
2. 用[生成器](../control_variants/generate.py)更新派生头文件后，在本目录运行 `python framework_component_variants.py --write`。它按实际文件和包含关系刷新两套条目。单精度库仅允许标准 C 系统头和目录内的相对引用。`variant_of` 记录对应的 C 条目。各实现分别记录验收状态。
3. 运行以下检查。注册和导出验证之外，还需按各模块的测试台核验算法数值和硬件效果。

```powershell
python framework_component_variants.py --check
python facility_dependency_audit.py
python -m unittest discover
```

4. 在已激活 GMP 且具有 CMake 和 C/C++ 工具链的开发者终端运行[逐项导出检查](verify_control_exports.py)。它为每个独立条目创建一套镜像，在移除 `GMP_PRO_LOCATION` 后逐头文件编译，并保存 `manifest.json` 与 `build.log`。需要平台服务的 C++ `dsa_dl_scope` 在完整测试台中另行验证。

```powershell
python -B verify_control_exports.py --work "$env:TEMP/gmp-controls"
```
