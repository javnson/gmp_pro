"""Generated hardware presets remain independent of legacy control variants."""

import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from framework_data_model_v4 import FrameworkDataModel
from framework_generate_cmake import generate_cmake
from framework_module_search import ModuleIndex
from framework_registry import load_registry, resolve_selected_modules
from framework_sync_inc_v3 import run_inc_sync
from framework_sync_src_v3 import run_src_sync


class PresetTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.repo = Path(temp.name) / "repo"
        self.presets = self.repo / "ctl/hardware_preset"
        self.registry = self.repo / "tools/facilities_generator/src_mgr/gmp_framework_dic.json"
        self.registry.parent.mkdir(parents=True)
        self.registry.write_text(json.dumps({"modules": {"ctl": {}}, "sdpe_presets": "ctl/hardware_preset"}))
        self.board = self.presets / "inverter_3ph/demo.h"
        self.board.parent.mkdir(parents=True)
        self.board.with_suffix(".hpp").write_text("#pragma once")
        self.select = {"selected_modules": [{"root": "ctl", "module": "hardware_preset_cpp|inverter_3ph|demo"}]}

    def test_actual_languages_and_transitive_c_headers(self):
        cpp = "ctl|hardware_preset_cpp|inverter_3ph|demo"
        c = "ctl|hardware_preset|inverter_3ph|demo"
        index = ModuleIndex(load_registry(self.registry), self.repo)
        self.assertEqual(index.variants(cpp), [cpp])
        self.assertEqual(index.search("gmp::hardware_preset::demo", "cpp"), [cpp])
        sensor = self.presets / "current_sensor/hall.h"
        sensor.parent.mkdir()
        sensor.write_text("#define HALL_RANGE_A 30")
        self.board.write_text("#include <ctl/hardware_preset/current_sensor/hall.h>")
        registry = load_registry(self.registry)
        index = ModuleIndex(registry, self.repo)
        self.assertEqual(index.variants(cpp), [c, cpp])
        self.assertEqual(index.search("ctl/hardware_preset/inverter_3ph/demo.hpp"), [cpp])
        self.assertEqual(index.modules[c]["depends_on"], ["ctl|hardware_preset|current_sensor|hall"])
        self.assertEqual(len(resolve_selected_modules(registry, self.select)), 1)
        model = FrameworkDataModel(self.repo, self.registry)
        model.load()
        model.save()
        self.assertEqual(json.loads(self.registry.read_text())["modules"]["ctl"], {})

    def test_discover_actual_cpp_type_and_members_without_a_c_header(self):
        self.board.with_suffix(".hpp").write_text(
            "template <class Scalar> struct sdpe_demo { inline static constexpr auto bias_v = 1.65; };"
        )
        index = ModuleIndex(load_registry(self.registry), self.repo)
        key = "ctl|hardware_preset_cpp|inverter_3ph|demo"
        self.assertEqual(index.search("gmp::hardware_preset::sdpe_demo::bias_v", "cpp"), [key])
        self.assertEqual(index.search("bias_v", "cpp"), [key])

    def test_export_only_cpp_without_c_or_host_paths(self):
        work = self.repo.parent / "project/gmp_src_mgr"
        work.mkdir(parents=True)
        config = dict(self.select, sync_mode="all", emit_external_include_paths=False)
        (work / "gmp_framework_config.json").write_text(json.dumps(config))
        with patch.dict(os.environ, {"GMP_PRO_LOCATION": str(self.repo)}):
            previous = Path.cwd()
            try:
                os.chdir(work)
                self.assertTrue(run_inc_sync())
                self.assertTrue(run_src_sync())
                cmake = generate_cmake(work).read_text()
            finally:
                os.chdir(previous)
        self.assertIn("cxx_std_17", cmake)
        self.assertNotIn("${GMP_PRO_ROOT}", cmake)
        files = [p for p in (work / "gmp_inc").rglob("*") if p.is_file()]
        self.assertEqual(files, [work / "gmp_inc/ctl/hardware_preset/inverter_3ph/demo.hpp"])
