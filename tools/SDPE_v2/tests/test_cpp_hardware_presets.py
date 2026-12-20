"""Regression tests for SDPE hardware presets generated as C and C++17."""

from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from sdpe_v2.cpp import cpp_identifier
from sdpe_v2.generator import HeaderGenerator
from sdpe_v2.library import SDPELibrary
from sdpe_v2.model import SDPEError


ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ROOT / "examples"
SENSOR = "tmcs1133_b2a"
BRIDGE = "lvfb_half_bridge_phase_b_tuned"
INLINE = "fsbb_inline_shunt_half_bridge"
FILTER = "gmp_harmonia_3ph_lc_filter"


def current_sensor_library() -> SDPELibrary:
    """Use the actual repository defaults independently of local SDPE settings."""
    root = ROOT.parents[1] / "ctl" / "hardware_preset"
    return SDPELibrary(
        root,
        schema_dirs=[root / "sdpe_schemas"],
        entity_dirs=[root / "sdpe_src" / "current_sensor"],
    ).load()


def snapshot(root: Path) -> dict[str, tuple[int, bytes]]:
    """Check both contents and timestamps so a check-only invocation cannot rewrite files."""
    return {
        path.relative_to(root).as_posix(): (path.stat().st_mtime_ns, path.read_bytes())
        for path in root.rglob("*")
        if path.is_file()
    }


class HardwarePresetCppTests(unittest.TestCase):
    """Test language selection and standalone entity headers with the bundled JSON examples."""

    def setUp(self) -> None:
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.work = Path(work.name)
        self.out = self.work / "generated"
        self.lib = SDPELibrary(EXAMPLES).load()
        self.generator = HeaderGenerator(self.lib, self.out)

    def test_default_c_and_explicit_c_are_identical(self) -> None:
        original = self.generator.generate_entity_tree(BRIDGE)
        self.assertTrue(original)
        self.assertEqual({item.path.suffix for item in original}, {".h"})
        self.assertTrue(all(item.changed for item in original))
        before = snapshot(self.out)
        explicit = self.generator.generate_entity_tree(BRIDGE, language="c")
        self.assertEqual({item.path for item in original}, {item.path for item in explicit})
        self.assertFalse(any(item.changed for item in explicit))
        self.assertEqual(snapshot(self.out), before)

    def test_cpp_tree_uses_sibling_paths_and_skips_inline_files(self) -> None:
        c_files = self.generator.generate_entity_tree(INLINE, language="c")
        original = snapshot(self.out)
        cpp_files = self.generator.generate_entity_tree(INLINE, language="cpp")
        self.assertEqual(
            {item.path for item in cpp_files},
            {item.path.with_suffix(".hpp") for item in c_files},
        )
        self.assertIn("bsc093n15ns5.hpp", {item.path.name for item in cpp_files})
        self.assertNotIn("fsbb_5m_shunt.hpp", {item.path.name for item in cpp_files})
        self.assertTrue(all(item.changed for item in cpp_files))
        after = snapshot(self.out)
        self.assertEqual(original, {k: v for k, v in after.items() if k.endswith(".h")})
        combined = self.generator.generate_entity_tree(INLINE, language="both")
        self.assertEqual({item.path for item in combined}, {item.path for item in c_files + cpp_files})
        self.assertFalse(any(item.changed for item in combined))
        self.assertEqual(snapshot(self.out), after)

    def test_generate_all_is_deduplicated_and_idempotent(self) -> None:
        expected = {
            self.generator.entity_header_path(self.lib.entity(entity_id)).with_suffix(suffix)
            for entity_id in self.lib.entity_files
            for suffix in (".h", ".hpp")
        }
        first = self.generator.generate_all_entities(language="both")
        self.assertEqual(len(first), len(expected))
        self.assertEqual({item.path for item in first}, expected)
        self.assertTrue(all(item.changed for item in first))
        before = snapshot(self.out)
        second = self.generator.generate_all_entities(language="both")
        self.assertFalse(any(item.changed for item in second))
        self.assertEqual(snapshot(self.out), before)

    def test_render_is_pure_and_does_not_export_c_macros(self) -> None:
        entity = self.lib.entity(FILTER)
        reference = self.generator.render_entity_header(entity)
        rendered = self.generator.render_entity_cpp_header(entity)
        self.assertFalse(self.out.exists())
        self.assertEqual(self.generator.render_entity_cpp_header(entity), rendered)
        self.assertEqual(self.generator.render_entity_header(entity), reference)
        self.assertIn("constexpr", rendered)
        for member in ("inductance_h", "capacitance_f", "current_max_peak_a"):
            self.assertIn(member, rendered)
        self.assertNotIn("#define HARMONIA_3PH_LC_FILTER_", rendered)
        self.assertNotIn("real2param(", rendered)
        self.assertNotIn("real2ctrl(", rendered)
        self.assertNotIn("{CURRENT_MAX_RMS_A}", rendered)
        files = self.generator.generate_entity_tree(FILTER, language="cpp")
        path = self.generator.entity_header_path(entity).with_suffix(".hpp")
        self.assertIn(path, {item.path for item in files})
        self.assertEqual(path.read_text(encoding="utf-8"), rendered)

    def test_overrides_leave_shared_sensor_unchanged(self) -> None:
        shared = self.lib.entity(SENSOR)
        before = self.generator.render_entity_cpp_header(shared)
        self.generator.generate_entity_tree(BRIDGE, language="cpp")
        self.assertEqual(self.generator.render_entity_cpp_header(shared), before)
        self.assertEqual(shared.parameters["range_a"], 31.0)
        path = self.generator.entity_header_path(shared).with_suffix(".hpp")
        self.assertEqual(path.read_text(encoding="utf-8"), before)

    def test_check_mode_reports_only_missing_siblings(self) -> None:
        c_outputs = self.generator.generate_entity_tree(BRIDGE)
        before = snapshot(self.out)
        checked = self.generator.generate_entity_tree(BRIDGE, language="both", check=True)
        self.assertEqual({item.path for item in checked if not item.changed}, {item.path for item in c_outputs})
        self.assertEqual(
            {item.path for item in checked if item.changed},
            {item.path.with_suffix(".hpp") for item in c_outputs},
        )
        self.assertEqual(snapshot(self.out), before)

    def test_normalized_cpp_type_collision_fails_before_any_write(self) -> None:
        entities = self.work / "inputs"
        entities.mkdir()
        sensor = json.loads((EXAMPLES / "entities" / f"{SENSOR}.json").read_text(encoding="utf-8"))
        for index, entity_id in enumerate(("line-probe", "line_probe")):
            data = dict(sensor, id=entity_id, macro_prefix=f"PROBE_{index}")
            (entities / f"probe_{index}.json").write_text(json.dumps(data), encoding="utf-8")
        lib = SDPELibrary(EXAMPLES, entity_dirs=[entities]).load()
        with self.assertRaisesRegex(SDPEError, r"Duplicate C\+\+ type"):
            HeaderGenerator(lib, self.out).generate_all_entities(language="both")
        self.assertFalse(self.out.exists())

    def test_weak_parameters_follow_active_sensor_option(self) -> None:
        # A selected suffix supplies channel-specific limits in place of weak defaults.
        family = self.lib.entity("tmcs1133")
        family.parameter_macros["RANGE_A"] = {"weak": True}
        family.parameter_macros["SENSITIVITY_MV_PER_A"] = {"weak": True}
        for suffix, amps, sensitivity in (("B5A", "10.3", "150.0"), ("B2A", "31.0", "50.0")):
            with self.subTest(suffix=suffix):
                family.option_macros[0]["value"] = suffix
                header = self.generator.render_entity_cpp_header(family)
                self.assertIn(f'current_suffix = "{suffix}"', header)
                self.assertRegex(header, rf"\brange_a\s*=[^;]*\b{re.escape(amps)}\b")
                self.assertRegex(
                    header,
                    rf"\bsensitivity_mv_per_a\s*=[^;]*\b{re.escape(sensitivity)}\b",
                )

    def test_system_tmcs1133_defaults_match_the_selected_b5a_variant(self) -> None:
        sensors = current_sensor_library()
        generator = HeaderGenerator(sensors, self.out)
        family = sensors.entity("tmcs1133")
        dedicated = sensors.entity("tmcs1133_b5a")
        family_cpp = generator.render_entity_cpp_header(family)
        dedicated_cpp = generator.render_entity_cpp_header(dedicated)
        family_c = generator.render_entity_header(family)
        matlab = generator.render_project_matlab_script({"id": "probe", "hardware": [family.id]})
        self.assertIn('current_suffix = "B5A"', family_cpp)
        self.assertIn("#define TMCS1133_CURRENT_SUFFIX_B5A 1", family_c)
        for key, expected in (("range_a", 10.3), ("sensitivity_mv_per_a", 150.0)):
            with self.subTest(parameter=key):
                self.assertEqual(dedicated.parameters[key], expected)
                self.assertIn(f"#ifndef TMCS1133_{key.upper()}", family_c)
                self.assertIn(f"TMCS1133_{key.upper()} = real2param(({expected}));", matlab)
                for header in (family_cpp, dedicated_cpp):
                    self.assertRegex(header, rf"\b{key}\s*=[^;]*\b{re.escape(str(expected))}\b")

    def test_target_only_symbols_are_retained_as_text(self) -> None:
        entity = self.lib.entity("iris_f280039c_node")
        header = self.generator.render_entity_cpp_header(entity)
        self.assertIn('epwm1_base_expression = "IRIS_EPWM1_BASE"', header)
        self.assertNotIn("#define IRIS_EPWM1_BASE", header)
        self.assertNotIn(" = IRIS_EPWM1_BASE;", header)

    def test_cyclic_quantity_is_rejected_before_writing_the_c_sibling(self) -> None:
        self.lib.entity(SENSOR).parameters["bias_v"] = {"expr": "{BIAS_V}"}
        with self.assertRaisesRegex(SDPEError, r"Cyclic.*BIAS_V"):
            self.generator.generate_entity_tree(SENSOR, language="both")
        self.assertFalse(self.out.exists())

    def test_skip_system_filters_both_languages_and_check_mode(self) -> None:
        generator = HeaderGenerator(
            self.lib,
            self.out,
            system_entity_dirs=[EXAMPLES / "entities"],
            system_out_dir=self.work / "system",
        )
        self.assertEqual(generator.generate_entity_tree(SENSOR, skip_system=True, language="both"), [])
        self.assertEqual(generator.generate_entity_tree(SENSOR, skip_system=True, language="both", check=True), [])
        self.assertFalse(self.out.exists())
        self.assertFalse((self.work / "system").exists())

    def cli(self, command: list[str], *extra: str) -> subprocess.CompletedProcess[str]:
        # Even a broken --out implementation must remain confined to this test's temporary directory.
        settings = self.work / "settings.json"
        if not settings.exists():
            settings.write_text(
                json.dumps({
                    "library_root": str(EXAMPLES),
                    "system_hardware": {
                        "entity_dirs": [str(EXAMPLES / "entities")],
                        "out": str(self.work / "system"),
                    },
                    "global_generation": {"out": str(self.work / "global")},
                }),
                encoding="utf-8",
            )
        return subprocess.run(
            [sys.executable, "-B", str(ROOT / "sdpe.py"), "--settings", str(settings),
             *command, "--out", str(self.out), *extra],
            cwd=self.work,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=60,
        )

    def test_global_language_setting_and_explicit_cli_override(self) -> None:
        settings = {
            "library_root": str(EXAMPLES),
            "global_generation": {"language": "both", "out": str(self.work / "global")},
        }
        (self.work / "settings.json").write_text(json.dumps(settings), encoding="utf-8")
        configured = self.cli(["generate-global-hardware"])
        self.assertEqual(configured.returncode, 0, configured.stdout)
        self.assertEqual({Path(k).suffix for k in snapshot(self.out)}, {".h", ".hpp"})
        self.out = self.work / "c_only"
        explicit = self.cli(["generate-global-hardware"], "--language", "c")
        self.assertEqual(explicit.returncode, 0, explicit.stdout)
        self.assertEqual({Path(k).suffix for k in snapshot(self.out)}, {".h"})
        self.assertFalse((self.work / "global").exists())

    def test_cli_explicit_out_overrides_system_hardware_directory(self) -> None:
        for command in (["generate-entity", BRIDGE], ["generate-all"], ["generate-global-hardware"]):
            with self.subTest(command=command[0]):
                self.out = self.work / command[0]
                generated = self.cli(command, "--language", "cpp")
                self.assertEqual(generated.returncode, 0, generated.stdout)
                names = set(snapshot(self.out))
                self.assertIn(f"hardware_preset/half_bridge/{BRIDGE}.hpp", names)
                self.assertIn(f"hardware_preset/current_sensor/{SENSOR}.hpp", names)
                self.assertEqual({Path(name).suffix for name in names}, {".hpp"})
                self.assertFalse((self.work / "system").exists())
                self.assertFalse((self.work / "global").exists())

    def test_cli_check_reports_missing_changed_and_current_files_without_writing(self) -> None:
        command = ["generate-entity", SENSOR]
        missing = self.cli(command, "--language", "both", "--check")
        self.assertNotEqual(missing.returncode, 0, missing.stdout)
        self.assertFalse(self.out.exists())
        generated = self.cli(command, "--language", "both")
        self.assertEqual(generated.returncode, 0, generated.stdout)
        cpp = self.out / "hardware_preset" / "current_sensor" / f"{SENSOR}.hpp"
        self.assertTrue(cpp.is_file())
        self.assertTrue(cpp.with_suffix(".h").is_file())
        clean = snapshot(self.work)
        current = self.cli(command, "--language", "both", "--check")
        self.assertEqual(current.returncode, 0, current.stdout)
        self.assertEqual(snapshot(self.work), clean)
        cpp.write_text("// stale preset\n", encoding="utf-8")
        stale = snapshot(self.work)
        for language in ("both", "cpp"):
            dirty = self.cli(command, "--language", language, "--check")
            self.assertNotEqual(dirty.returncode, 0, dirty.stdout)
            self.assertIn(cpp.name, dirty.stdout)
            self.assertEqual(snapshot(self.work), stale)
        # The C-only check must ignore a stale C++ sibling.
        c_only = self.cli(command, "--language", "c", "--check")
        self.assertEqual(c_only.returncode, 0, c_only.stdout)
        self.assertEqual(snapshot(self.work), stale)

    def test_cli_rejects_unknown_language_without_writing(self) -> None:
        invalid = self.cli(["generate-all"], "--language", "unknown")
        self.assertNotEqual(invalid.returncode, 0, invalid.stdout)
        self.assertFalse(self.out.exists())
        self.assertFalse((self.work / "system").exists())

    @unittest.skipUnless(shutil.which("cmake"), "The C++17 integration probe requires CMake")
    def test_cpp17_constexpr_with_legacy_macros_and_an_isolated_parent(self) -> None:
        source = self.work / "compile"
        source.mkdir()
        # Store an exact binary value that rounds to one if routed through float.
        self.lib.entity(SENSOR).parameters["bias_v"] = 1.0 + 2.0**-30
        for name in (SENSOR, BRIDGE, INLINE, FILTER, "iris_f280039c_node"):
            entity = self.lib.entity(name)
            (source / f"{name}.hpp").write_text(
                self.generator.render_entity_cpp_header(entity), encoding="utf-8"
            )
        (source / "legacy.h").write_text(
            self.generator.render_entity_header(self.lib.entity(SENSOR)), encoding="utf-8"
        )
        sensors = current_sensor_library()
        generator = HeaderGenerator(sensors, self.out)
        for name in ("tmcs1133", "tmcs1133_b5a"):
            (source / f"{name}.hpp").write_text(
                generator.render_entity_cpp_header(sensors.entity(name)), encoding="utf-8"
            )
        (source / "tmcs1133.h").write_text(
            generator.render_entity_header(sensors.entity("tmcs1133")), encoding="utf-8"
        )
        (source / "probe.cpp").write_text(
            r"""#include <type_traits>
#include <string_view>
#define real2param(x) (x)
#include "legacy.h"
#include "tmcs1133.h"
#include "tmcs1133.hpp"
#include "tmcs1133_b5a.hpp"
#include "tmcs1133_b2a.hpp"
#include "tmcs1133_b2a.hpp"
#include "lvfb_half_bridge_phase_b_tuned.hpp"
#include "fsbb_inline_shunt_half_bridge.hpp"
#include "gmp_harmonia_3ph_lc_filter.hpp"
#include "iris_f280039c_node.hpp"

using namespace gmp::hardware_preset;
using DefaultSensor = tmcs1133<double>;
using B5A = tmcs1133_b5a<double>;
static_assert(TMCS1133_RANGE_A == tmcs1133<>::range_a);
static_assert(TMCS1133_SENSITIVITY_MV_PER_A == tmcs1133<>::sensitivity_mv_per_a);
static_assert(DefaultSensor::range_a == 10.3 && DefaultSensor::range_a == B5A::range_a);
static_assert(DefaultSensor::sensitivity_mv_per_a == 150.0);
static_assert(DefaultSensor::sensitivity_mv_per_a == B5A::sensitivity_mv_per_a);
static_assert(DefaultSensor::sensitivity_v_per_a == B5A::sensitivity_v_per_a);
static_assert(DefaultSensor::max_current_from_bias_a == B5A::max_current_from_bias_a);
using F32 = tmcs1133_b2a<>;
using F64 = tmcs1133_b2a<double>;
static_assert(std::is_same_v<decltype(F32::bias_v), const float>);
static_assert(std::is_same_v<decltype(F64::bias_v), const double>);
static_assert(F32::bias_v == 1.0f);
static_assert(F64::bias_v == 1.0 + 0x1p-30);
static_assert(F64::range_a == 31.0);
static_assert(TMCS1133_B2A_RANGE_A == F64::range_a);
static_assert(F64::sensitivity_v_per_a == 0.05);
using Tuned = lvfb_half_bridge_phase_b_tuned<double>;
static_assert(Tuned::current_sensor_range_a == 25.0);
static_assert(Tuned::current_sensor_bias_v == 1.64);
static_assert(Tuned::current_sensor_sensitivity_mv_per_a == F64::sensitivity_mv_per_a);
static_assert(fsbb_inline_shunt_half_bridge<double>::measured_current_range_a == 30.0);
using Filter = gmp_harmonia_3ph_lc_filter<double>;
static_assert(Filter::inductance_h == 0.0015);
static_assert(Filter::capacitance_f == 0.000005);
static_assert(Filter::ph_current_sense_pole_hz == 210000.0);
static_assert(std::string_view(iris_f280039c_node<>::epwm1_base_expression) == "IRIS_EPWM1_BASE");
static_assert(Filter::current_max_peak_a > 56.56 && Filter::current_max_peak_a < 56.58);
""",
            encoding="utf-8",
        )
        self.compile_probes(source)

    @unittest.skipUnless(shutil.which("cmake"), "The catalog probe requires CMake")
    def test_global_catalog_both_precisions_and_c_macro_parity(self) -> None:
        """Compile the real catalog without using any previously generated headers."""

        repo = ROOT.parents[1]
        roots = [repo / "ctl/hardware_preset", repo / "csp/c28x_syscfg/sdpe_component"]
        lib = SDPELibrary(
            roots[0],
            schema_dirs=[p / "sdpe_schemas" for p in roots],
            entity_dirs=[p / "sdpe_src" for p in roots],
        ).load()
        source = self.work / "catalog"
        gen = HeaderGenerator(lib, source / "ctl", include_prefix="ctl")
        files = gen.generate_all_entities(language="both")
        self.assertEqual(len(files), 2 * len(lib.entity_files))
        self.assertFalse(any(f.changed for f in gen.generate_all_entities(language="both", check=True)))
        combined = []
        for key in sorted(lib.entity_files):
            entity = lib.entity(key)
            schema = lib.schema(entity.schema_id)
            prefix = gen.prefix(entity, schema)
            path = gen.entity_header_path(entity)
            header = path.relative_to(source).as_posix()
            typename = "gmp::hardware_preset::" + cpp_identifier(key)
            combined.append(f'#include <{header}pp>')
            combined.extend(f"template struct {typename}<{scalar}>;" for scalar in ("float", "double"))
            # Use a separate translation unit per C preset. C headers can reuse board macros.
            probe = [
                "#include <string_view>",
                "#define real2param(x) static_cast<float>(x)",
                "#define real2ctrl(x) static_cast<float>(x)",
                f"#include <{header}>",
                f"#include <{header}pp>",
                "constexpr double magnitude(double x) { return x < 0 ? -x : x; }",
                "constexpr bool close_value(double x, double y)",
                "{ return magnitude(x-y) <= 2e-6 * magnitude(x) + 1e-15; }",
            ]
            cpp = path.with_suffix(".hpp").read_text(encoding="utf-8")
            values = list(gen.configured_values(entity, schema, prefix))
            for comp in entity.components.values():
                if comp.overrides:
                    values.extend(gen.override_values(comp, entity, schema))
            selectors = {m["macro"] for m in [*entity.option_macros, *schema.option_macros]}
            for item in values:
                member = cpp_identifier(item.macro.removeprefix(prefix + "_"))
                if f" {member}_expression =" in cpp:
                    # SDK symbols and target-only formulas cannot be evaluated by the host.
                    self.assertIn(json.dumps(item.expression, ensure_ascii=False), cpp)
                elif item.macro in selectors and item.expression.startswith('"'):
                    probe.append(f'static_assert(std::string_view({typename}<>::{member}) == {item.expression});')
                elif f' {member} = "' in cpp or item.expression.startswith('"'):
                    probe.append(f'static_assert(std::string_view({typename}<>::{member}) == {item.macro});')
                else:
                    for scalar in ("float", "double"):
                        probe.append(f'static_assert(close_value({item.macro}, {typename}<{scalar}>::{member}));')
            (source / f"check_{key}.cpp").write_text("\n".join(probe) + "\n", encoding="utf-8")
        (source / "probe.cpp").write_text("\n".join(combined) + "\n", encoding="utf-8")
        self.compile_probes(source)

    def compile_probes(self, source: Path) -> None:
        (source / "CMakeLists.txt").write_text(
            """cmake_minimum_required(VERSION 3.15)
project(sdpe_preset_probe LANGUAGES NONE)
include(CheckLanguage)
check_language(CXX)
if(NOT CMAKE_CXX_COMPILER)
    message(STATUS "SDPE_NO_CXX_COMPILER")
    return()
endif()
enable_language(CXX)
file(GLOB probes "*.cpp")
add_library(probe OBJECT ${probes})
target_include_directories(probe PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${GMP_ROOT}")
target_compile_features(probe PRIVATE cxx_std_17)
if(MSVC)
    target_compile_options(probe PRIVATE /permissive- /utf-8 /MP4)
endif()
""",
            encoding="utf-8",
        )
        build = self.work / "build"
        for command in (
            ["-S", str(source), "-B", str(build), f"-DGMP_ROOT={ROOT.parents[1].as_posix()}"],
            ["--build", str(build), "--parallel", "4"],
        ):
            result = subprocess.run(
                ["cmake", *command],
                cwd=self.work,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                errors="replace",
                timeout=120,
            )
            if "SDPE_NO_CXX_COMPILER" in result.stdout:
                self.skipTest("No host C++ compiler was detected by CMake")
            self.assertEqual(result.returncode, 0, result.stdout)


if __name__ == "__main__":
    unittest.main()
