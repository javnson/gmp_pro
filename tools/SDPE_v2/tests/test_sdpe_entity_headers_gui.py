"""Offscreen tests for hardware header selection in the SDPE manager."""

from __future__ import annotations

import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from gui_pyqt.sdpe_gui import QApplication, BindingPage, EntityPage, MainWindow, QMessageBox, Qt

EXAMPLES = ROOT / "examples"
SWITCH = "bsc093n15ns5"
BOARD = "gmp_lvfb_150_2ph_v2"


class EntityHeaderGuiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self) -> None:
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.output = Path(temp.name)
        dialog = patch.object(QMessageBox, "critical")
        self.error = dialog.start()
        self.addCleanup(dialog.stop)
        self.window = MainWindow(
            EXAMPLES,
            mode="project",
            project_dirs=[EXAMPLES / "projects" / "mcs_pmsm_nt_sensor_binding.json"],
            default_output_dir=self.output,
        )
        self.page = next(page for page in self.window.pages if isinstance(page, EntityPage))
        self.window.tabs.setCurrentWidget(self.page)
        self.select_entity(SWITCH)

    def tearDown(self) -> None:
        self.window.deleteLater()
        self.app.processEvents()
        self.error.assert_not_called()

    def select_entity(self, entity_id: str) -> None:
        tree = self.page.list_widget
        item = next(item for item in tree.iter_items() if item.data(0, Qt.ItemDataRole.UserRole) == entity_id)
        tree.setCurrentItem(item)
        self.assertEqual(self.page.current_id, entity_id)

    def select_language(self, language: str) -> None:
        combo = self.page.header_language
        combo.setCurrentIndex(combo.findData(language))
        self.assertEqual(combo.currentData(), language)

    def test_preview_switching_and_menu_generation(self) -> None:
        self.assertEqual(self.page.header_language.currentData(), "c")
        self.assertFalse(self.page.show_code.isChecked())
        self.select_entity(BOARD)
        for language, suffixes in (("c", (".h",)), ("cpp", (".hpp",)), ("both", (".h", ".hpp"))):
            with self.subTest(language=language):
                root = self.output / language
                self.page.out_dir.setText(str(root))
                self.select_language(language)
                self.assertFalse(self.page.show_code.isChecked())
                self.window.action_preview_header.trigger()
                self.assertTrue(self.page.show_code.isChecked())
                self.assertFalse(root.exists())
                self.assertFalse(self.page.dirty_ids)
                self.window.action_generate_header.trigger()
                files = {path.name: path for path in root.rglob("*") if path.is_file()}
                self.assertEqual({path.suffix for path in files.values()}, set(suffixes))
                for suffix in suffixes:
                    self.assertIn(SWITCH + suffix, files)
                    text = files[BOARD + suffix].read_text(encoding="utf-8")
                    if language == "both":
                        self.assertIn(text, self.page.code_panel.toPlainText())
                    else:
                        self.assertEqual(text, self.page.code_panel.toPlainText())
                self.page.show_code.setChecked(False)

    def test_language_change_renders_draft_and_keeps_saved_entity_intact(self) -> None:
        item = next(item for item in self.page.params.iter_items() if item.text(0) == "voltage_rating_v")
        item.setText(3, "162.5")
        self.select_language("cpp")
        self.assertIn("162.5", self.page.code_panel.toPlainText())
        self.assertIn(SWITCH, self.page.dirty_ids)
        self.page.generate_header()
        saved = next(self.output.rglob(SWITCH + ".hpp")).read_text(encoding="utf-8")
        self.assertNotIn("162.5", saved)
        self.select_entity(BOARD)
        self.assertEqual(self.page.header_language.currentData(), "cpp")
        self.assertIn("constexpr", self.page.code_panel.toPlainText())
        self.select_entity(SWITCH)
        self.assertIn("162.5", self.page.code_panel.toPlainText())

    def test_header_output_overrides_the_installed_system_tree(self) -> None:
        self.window.system_entity_dirs = [EXAMPLES / "entities"]
        self.window.system_out_dir = self.output / "installed"
        self.page.out_dir.setText(str(self.output / "export"))
        self.select_entity(BOARD)
        self.select_language("both")
        self.page.generate_header()
        self.assertFalse(self.window.system_out_dir.exists())
        self.assertTrue(list((self.output / "export").rglob(BOARD + ".hpp")))
        self.assertTrue(list((self.output / "export").rglob(SWITCH + ".h")))

    def test_weak_setting_survives_lowercase_c_alias(self) -> None:
        data = {"parameter_macros": {"range_a": {"weak": True}}}
        modifier = self.page.entity_parameter_modifier(data, "measure range", "RANGE_A")
        self.assertEqual(modifier, {"enabled": True, "weak": True})

    def test_invalid_draft_does_not_leave_previous_language_in_preview(self) -> None:
        self.page.id_edit.clear()
        self.select_language("cpp")
        self.assertIn("Failed to render", self.page.code_panel.toPlainText())
        self.page.id_edit.setText(SWITCH)
        self.window.action_preview_header.trigger()
        self.assertIn("constexpr", self.page.code_panel.toPlainText())
        self.assertFalse(list(self.output.iterdir()))

    def test_entity_choice_does_not_change_project_or_matlab_outputs(self) -> None:
        self.select_language("both")
        overview = next(page for page in self.window.pages if isinstance(page, BindingPage))
        self.window.tabs.setCurrentWidget(overview)
        self.window.action_generate_header.trigger()
        self.window.action_generate_matlab.trigger()
        self.assertTrue(list(self.output.rglob("*.h")))
        self.assertTrue(list(self.output.rglob("*.m")))
        self.assertFalse(list(self.output.rglob("*.hpp")))
