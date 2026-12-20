"""Integration checks against the checked-in CTL, float C and typed C++ catalog."""

from __future__ import annotations

import contextlib
import copy
import io
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from framework_component_variants import refresh
from framework_generate_cmake import generate_cmake
from framework_module_search import ModuleIndex
from framework_registry import resolve_selected_modules, standalone_controls
from framework_sync_inc_v3 import run_inc_sync
from framework_sync_src_v3 import run_src_sync

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
DQ = "intrinsic|complex|dq_pi"
C = "ctl|component|"
FLOAT = "ctl|component_f|"
CPP = "cctl|ctl_component|"


def config(*names):
    return {"selected_modules": [
        {"root": root, "module": module}
        for root, module in (name.split("|", 1) for name in names)
    ]}


class VariantTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.registry = json.loads((HERE / "gmp_framework_dic.json").read_text(encoding="utf-8"))
        cls.index = ModuleIndex(cls.registry, REPO)

    def test_control_variants_have_readable_reference_and_bench(self):
        for layer, group in (("ctl", "component_f|"), ("cctl", "ctl_component|")):
            for key, entry in self.registry["modules"][layer].items():
                if not key.startswith(group) or not entry["inc_patterns"]:
                    continue
                docs = entry["help_docs"]
                for required in (layer + "/" + group[:-1], "cctl/tb/ctl_component_test"):
                    for filename in ("README.md", "README_CN.md"):
                        path = required + "/" + filename
                        self.assertIn("${GMP_PRO_LOCATION}/" + path, docs, key)
                        self.assertTrue((REPO / path).is_file(), path)

    def test_registry_is_current_and_variants_do_not_inherit_verification(self):
        updated = copy.deepcopy(self.registry)
        refresh(REPO, updated)
        self.assertTrue(updated == self.registry, "Run framework_component_variants.py --write")
        original = updated["modules"]["ctl"]["component|" + DQ]
        original["tasks"][0]["completed"] = True
        updated["modules"]["ctl"].pop("component_f|" + DQ)
        typed = updated["modules"]["cctl"]["ctl_component|" + DQ]
        typed["tasks"][1]["reply"] = "typed verification"
        generated = refresh(REPO, updated)
        self.assertFalse(generated[FLOAT + DQ]["tasks"][0]["completed"])
        self.assertEqual(generated[CPP + DQ]["tasks"][1]["reply"], "typed verification")

    def test_search_and_variant_navigation(self):
        variants = [C + DQ, FLOAT + DQ, CPP + DQ]
        for query in ("双环", "dual_loop", "DQ PI", "d-q pi", "ctl_init_dq_pi", "矢量限幅"):
            self.assertEqual(self.index.search(query)[:3], variants, query)
        for key in variants:
            self.assertEqual(self.index.variants(key), variants)
        self.assertEqual(self.index.search("双环", "cpp"), [CPP + DQ])
        self.assertEqual(self.index.search("cctl::ctl_component::dq_pi", "cpp")[0], CPP + DQ)
        for typename in ("fixed", "complex", "vector"):
            self.assertEqual(self.index.search("cctl::ctl_component::" + typename)[0], CPP + "_internal")
        self.assertIn(FLOAT + "dsa|dsa_dl_scope", self.index.search("ctl_dsa_dl_scope_arm", "float"))
        self.assertEqual(self.index.search(r"ctl\component_f\intrinsic\complex\dq_pi.h")[0], FLOAT + DQ)
        self.assertIn(C + "hardware_preset|inverter_3ph", self.index.search("EVLSERVO1_PH_SHUNT_RESISTANCE_OHM"))
        for query in ("sine_analyzer.h", "正弦分析", "ctl_init_sine_analyzer"):
            self.assertEqual(self.index.search(query, "c")[0], C + "dsa|dsa_trigger")

    def test_generated_layers_cover_the_same_header_inventory(self):
        def public_headers(prefix):
            return {
                Path(path.split("}/", 1)[1]).relative_to(prefix).with_suffix("").as_posix()
                for data in self.index.modules.values()
                if data.get("variant_of") and data["variant_of"] != C + "_internal"
                for path in data["inc_patterns"] if "}/" + prefix + "/" in path
            }
        float_headers = public_headers("ctl/component_f")
        cpp_headers = public_headers("cctl/ctl_component")
        self.assertEqual(float_headers, cpp_headers)
        origin = REPO / "ctl/component"
        indices = {"dsa", "digital_power", "motor_control", "intrinsic"}
        reserved = {
            "digital_power/inv/Vienna_rectifier", "interface/spwm3d_modulator",
            "hardware_preset/current_sensor/TLE4971A", "hardware_preset/current_sensor/TMCS1133",
        }
        headers = {
            p.relative_to(origin).with_suffix("").as_posix() for p in origin.rglob("*")
            if p.is_file() and p.suffix.lower() == ".h" and not set(p.relative_to(origin).parts) & {"tests", "test"}
        }
        self.assertEqual(headers - indices - reserved, float_headers)

    def test_standalone_variants_do_not_change_explicit_platform_dependencies(self):
        legacy = resolve_selected_modules(self.registry, config(C + DQ))
        self.assertIn(("core", "std"), legacy)
        self.assertIn(("core", "dev|datalink|_internal"), legacy)
        pure = resolve_selected_modules(self.registry, config(FLOAT + DQ, FLOAT + "dsa|dsa_dl_scope"))
        self.assertTrue(standalone_controls(pure))
        self.assertTrue(all(root == "ctl" and key.startswith("component_f|") for root, key in pure))
        for name in ("csp|cctl", "core|std", C + DQ, CPP + "dsa|dsa_dl_scope"):
            selected = resolve_selected_modules(self.registry, config(FLOAT + DQ, name))
            self.assertFalse(standalone_controls(selected), name)
            self.assertIn(("core", "std"), selected)
            if name == C + DQ:
                self.assertTrue(set(legacy) <= set(selected))
        fir = "ctl_component|intrinsic|discrete|fir_filter"
        self.assertEqual(resolve_selected_modules(self.registry, config("cctl|" + fir)), [("cctl", fir)])
        scope = resolve_selected_modules(self.registry, config(CPP + "dsa|dsa_dl_scope"))
        self.assertIn(("core", "dev|datalink|scope"), scope)
        self.assertIn(("ctl", "math_block|_internal"), scope)
        self.assertNotIn(("ctl", "component|dsa|dsa_dl_scope"), scope)

    def test_shared_implementation_and_aggregates(self):
        self.assertEqual(self.index.search("adc_channel.h")[0], C + "interface|adc")
        for leaf in ("adc", "adv_pwm", "pwm", "dac"):
            keys = resolve_selected_modules(self.registry, config(FLOAT + "interface|" + leaf))
            self.assertNotIn(("ctl", "component|interface|_internal"), keys)
            legacy = resolve_selected_modules(self.registry, config(C + "interface|" + leaf))
            self.assertIn(("ctl", "component|interface|_internal"), legacy)
        for family in ("intrinsic", "digital_power", "motor_control", "dsa"):
            keys = resolve_selected_modules(self.registry, config(C + "index|" + family))
            self.assertNotIn(("ctl", "component|dsa|dsa_dl_scope"), keys)
            self.assertTrue(any(name.startswith("component|" + family + "|") for _, name in keys))

    def test_every_derived_entry_has_real_headers_and_valid_dependencies(self):
        for name, data in self.index.modules.items():
            if "variant_of" not in data or not data["inc_patterns"]:
                continue
            with self.subTest(name=name):
                self.assertIn(data["variant_of"], self.index.modules)
                for header in data["inc_patterns"]:
                    self.assertTrue((REPO / header.split("}/", 1)[1]).is_file(), header)
                keys = resolve_selected_modules(self.registry, config(name))
                if name.startswith(CPP) and not data.get("requires_platform"):
                    self.assertTrue(all(root == "cctl" for root, key in keys))
                if name.startswith(FLOAT):
                    self.assertFalse(data.get("requires_platform"))
                    self.assertFalse(data["src_patterns"])
                    self.assertTrue(all(root == "ctl" and key.startswith("component_f|") for root, key in keys))

    def test_real_export_and_cmake_profile_switch(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, {"GMP_PRO_LOCATION": str(REPO)}):
            manager = Path(tmp) / "gmp_src_mgr"
            manager.mkdir()
            previous = Path.cwd()
            try:
                os.chdir(manager)
                for name in (FLOAT + DQ, CPP + DQ):
                    selection = dict(config(name), sync_mode="all")
                    (manager / "gmp_framework_config.json").write_text(json.dumps(selection), encoding="utf-8")
                    (manager / "gmp_src").mkdir(exist_ok=True)
                    (manager / "gmp_src/ctl_dq_pi.c").touch()
                    with contextlib.redirect_stdout(io.StringIO()):
                        self.assertTrue(run_inc_sync())
                        before_pruning = generate_cmake(manager).read_text(encoding="utf-8")
                        self.assertNotIn("ctl_dq_pi.c", before_pruning)
                        self.assertTrue(run_src_sync())
                    cmake = generate_cmake(manager).read_text(encoding="utf-8")
                    headers = manager / "gmp_inc"
                    sources = [p.name for p in (manager / "gmp_src").iterdir()]
                    self.assertFalse(sources)
                    for forbidden in ("GMP_PRO_ROOT", "GMP_PRO_LOCATION", "target_compile_definitions"):
                        self.assertNotIn(forbidden, cmake)
                    self.assertNotIn(REPO.as_posix(), (manager / "gmp_compiler_includes.txt").read_text())
                    if name.startswith(FLOAT):
                        self.assertIn("gmp_inc/ctl/component_f", cmake)
                        self.assertTrue(all(p.is_relative_to(headers / "ctl/component_f")
                                            for p in headers.rglob("*") if p.is_file()))
                        for header in ("config.h", "detail/control_math.h", "intrinsic/complex/dq_pi.h",
                                       "intrinsic/continuous/continuous_pid.h"):
                            self.assertTrue((headers / "ctl/component_f" / header).is_file(), header)
                    else:
                        self.assertIn("cxx_std_17", cmake)
                        self.assertFalse((headers / "ctl").exists())
                        registered = {p.name for p in headers.rglob("*.hpp")}
                        self.assertTrue({"dq_pi.hpp", "control_math.hpp", "fixed.hpp", "vector.hpp",
                                         "complex.hpp"} <= registered)
            finally:
                os.chdir(previous)


if __name__ == "__main__":
    unittest.main()
