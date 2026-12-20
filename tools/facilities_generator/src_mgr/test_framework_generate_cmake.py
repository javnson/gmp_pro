"""Tests for registry-driven CMake include-path generation."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from framework_generate_cmake import (
    _collect_legacy_include_dirs,
    _collect_registered_include_dirs,
    _render_include_path,
)


class FrameworkGenerateCMakeTests(unittest.TestCase):
    def test_in_tree_mirror_can_move_with_exported_project(self):
        with tempfile.TemporaryDirectory() as temporary:
            repo = Path(temporary).resolve()
            project = repo / "ctl/suite/demo"
            manager = project / "gmp_src_mgr"
            local = manager / "gmp_inc/ctl/component_f"
            self.assertEqual(_render_include_path(str(local), manager, project, manager, repo),
                             "${CMAKE_CURRENT_LIST_DIR}/gmp_inc/ctl/component_f")
            self.assertEqual(_render_include_path(str(repo), manager, project, manager, repo),
                             "${GMP_PRO_ROOT}")

    def test_src_only_resolves_selected_and_dependency_include_dirs(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            manager = root / "project" / "gmp_src_mgr"
            manager.mkdir(parents=True)
            csp_include = root / "csp" / "cctl"
            core_include = root / "core"
            csp_include.mkdir(parents=True)
            core_include.mkdir()

            (manager / "gmp_framework_config.json").write_text(
                json.dumps(
                    {
                        "sync_mode": "src_only",
                        "selected_modules": [{"root": "csp", "module": "cctl"}],
                    }
                ),
                encoding="utf-8",
            )
            registry = root / "registry.json"
            registry.write_text(
                json.dumps(
                    {
                        "modules": {
                            "csp": {
                                "cctl": {
                                    "inc_dirs": ["${GMP_PRO_LOCATION}/csp/cctl"],
                                    "depends_on": ["core|rt"],
                                }
                            },
                            "core": {
                                "rt": {
                                    "inc_dirs": ["${GMP_PRO_LOCATION}/core"],
                                    "depends_on": [],
                                }
                            },
                        }
                    }
                ),
                encoding="utf-8",
            )

            result = _collect_registered_include_dirs(manager, root, registry)
            self.assertEqual(
                result,
                sorted([csp_include.resolve().as_posix(), core_include.resolve().as_posix()]),
            )

    def test_src_only_does_not_require_include_summary(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            manager = root / "gmp_src_mgr"
            manager.mkdir()
            include_dir = root / "include"
            include_dir.mkdir()
            (manager / "gmp_framework_config.json").write_text(
                json.dumps(
                    {
                        "sync_mode": "src_only",
                        "selected_modules": [{"root": "cctl", "module": "dsa"}],
                    }
                ),
                encoding="utf-8",
            )
            registry = root / "registry.json"
            registry.write_text(
                json.dumps(
                    {
                        "modules": {
                            "cctl": {
                                "dsa": {
                                    "inc_dirs": ["${GMP_PRO_LOCATION}/include"],
                                    "depends_on": [],
                                }
                            }
                        }
                    }
                ),
                encoding="utf-8",
            )

            self.assertEqual(
                _collect_registered_include_dirs(manager, root, registry),
                [include_dir.resolve().as_posix()],
            )

    def test_src_only_ignores_stale_legacy_csp_include_summary(self):
        with tempfile.TemporaryDirectory() as temporary:
            manager = Path(temporary) / "gmp_src_mgr"
            manager.mkdir()
            (manager / "gmp_framework_config.json").write_text(
                json.dumps({"sync_mode": "src_only"}), encoding="utf-8"
            )
            (manager / "gmp_compiler_includes.txt").write_text(
                "E:/old-gmp/csp/c28x_syscfg\n", encoding="utf-8"
            )

            self.assertEqual(_collect_legacy_include_dirs(manager), [])


if __name__ == "__main__":
    unittest.main()
