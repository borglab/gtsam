"""Regression tests for the suggested-fixes command."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import ANY, patch

from suggest_code_fixes import (
    apply_replacements,
    main,
    print_clang_tidy_fixes,
    render_fix,
    run_clang_tidy_fixes_diff,
    run_clang_tidy_fixes_full_repo,
)


class ApplyReplacementsTest(unittest.TestCase):
    def test_applies_multiple_replacements_right_to_left(self):
        text = "return (int)x;"
        replacements = [
            {"Offset": 7, "Length": 5, "ReplacementText": "static_cast<int>("},
            {"Offset": 13, "Length": 0, "ReplacementText": ")"},
        ]
        self.assertEqual(apply_replacements(text, replacements), "return static_cast<int>(x);")


class RenderFixTest(unittest.TestCase):
    def test_single_line_insertion(self):
        source = "  LintDemoBad(int value) {}\n"
        replacements = [{"Offset": 2, "Length": 0, "ReplacementText": "explicit "}]
        before, after = render_fix(source, replacements)
        self.assertEqual(before, "  LintDemoBad(int value) {}")
        self.assertEqual(after, "  explicit LintDemoBad(int value) {}")

    def test_multi_line_replacement(self):
        source = "  } else\n    return -1;\n"
        replacements = [
            {"Offset": 8, "Length": 0, "ReplacementText": " {"},
            {"Offset": 23, "Length": 0, "ReplacementText": "\n}"},
        ]
        before, after = render_fix(source, replacements)
        self.assertEqual(before, "  } else\n    return -1;")
        self.assertEqual(after, "  } else {\n    return -1;\n}")


class PrintClangTidyFixesTest(unittest.TestCase):
    def test_prints_message_and_fix_from_an_exported_yaml(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            root = Path(tmp_dir)
            (root / "gtsam").mkdir()
            source_path = root / "gtsam" / "Foo.cpp"
            source_path.write_text("int x = (int)y;\n")
            fixes_dir = root / "fixes"
            fixes_dir.mkdir()
            (fixes_dir / "a.yaml").write_text(f"""
MainSourceFile: '{source_path}'
Diagnostics:
  - DiagnosticName: google-readability-casting
    DiagnosticMessage:
      Message: 'C-style casts are discouraged; use static_cast'
      FilePath: '{source_path}'
      FileOffset: 8
      Replacements:
        - FilePath: '{source_path}'
          Offset: 8
          Length: 5
          ReplacementText: 'static_cast<int>('
        - FilePath: '{source_path}'
          Offset: 14
          Length: 0
          ReplacementText: ')'
""")
            with patch("suggest_code_fixes.print") as print_mock:
                self.assertTrue(print_clang_tidy_fixes(root, fixes_dir))
            printed = "\n".join(str(call.args[0]) for call in print_mock.call_args_list)
            self.assertIn("gtsam/Foo.cpp:1: google-readability-casting", printed)
            self.assertIn("- int x = (int)y;", printed)
            self.assertIn("+ int x = static_cast<int>(y);", printed)

    def test_no_diagnostics_returns_false(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            self.assertFalse(print_clang_tidy_fixes(Path(tmp_dir), Path(tmp_dir)))


class RunClangTidyFixesDiffTest(unittest.TestCase):
    def test_exports_fixes_for_the_diff(self):
        with patch("suggest_code_fixes.compute_local_diff", return_value="diff text") as diff_mock, \
             patch("suggest_code_fixes.subprocess.run") as run_mock, \
             patch("suggest_code_fixes.print_clang_tidy_fixes", return_value=True) as print_mock:
            self.assertEqual(run_clang_tidy_fixes_diff("/repo", None), 1)
            diff_mock.assert_called_once_with("/repo", None, pathspecs=["**/*.cpp"])
            self.assertIn("-export-fixes", run_mock.call_args.args[0])
            print_mock.assert_called_once()

    def test_empty_diff_skips_clang_tidy(self):
        with patch("suggest_code_fixes.compute_local_diff", return_value="") as diff_mock, \
             patch("suggest_code_fixes.subprocess.run") as run_mock:
            self.assertEqual(run_clang_tidy_fixes_diff("/repo", None), 0)
            diff_mock.assert_called_once()
            run_mock.assert_not_called()


class RunClangTidyFixesFullRepoTest(unittest.TestCase):
    def test_exports_fixes_for_the_whole_repo(self):
        with patch("suggest_code_fixes.subprocess.run") as run_mock, \
             patch("suggest_code_fixes.print_clang_tidy_fixes", return_value=False) as print_mock:
            self.assertEqual(run_clang_tidy_fixes_full_repo("/repo"), 0)
            args = run_mock.call_args.args[0]
            self.assertEqual(args[0], "run-clang-tidy.py")
            self.assertIn("-export-fixes", args)
            print_mock.assert_called_once()


class MainTest(unittest.TestCase):
    def test_default_mode_runs_full_repo_checks(self):
        with patch("suggest_code_fixes.cpplint_diff.main", return_value=0) as cpplint_mock, \
             patch("suggest_code_fixes.run_clang_tidy_fixes_full_repo", return_value=0) as tidy_mock, \
             patch("suggest_code_fixes.check_code_quality_main", return_value=0) as quality_mock:
            self.assertEqual(main([]), 0)
            cpplint_mock.assert_called_once_with([])
            tidy_mock.assert_called_once_with(ANY)
            quality_mock.assert_called_once_with(["--suggest"])

    def test_diff_mode_runs_diff_scoped_checks(self):
        with patch("suggest_code_fixes.cpplint_diff.main", return_value=0) as cpplint_mock, \
             patch("suggest_code_fixes.run_clang_tidy_fixes_diff", return_value=0) as tidy_mock, \
             patch("suggest_code_fixes.check_code_quality_main", return_value=0) as quality_mock:
            self.assertEqual(main(["--diff"]), 0)
            cpplint_mock.assert_called_once_with(["--diff"])
            tidy_mock.assert_called_once_with(ANY, None)
            quality_mock.assert_called_once_with(["--diff", "--suggest"])

    def test_reports_failure_when_any_check_fails(self):
        with patch("suggest_code_fixes.cpplint_diff.main", return_value=0), \
             patch("suggest_code_fixes.run_clang_tidy_fixes_full_repo", return_value=1), \
             patch("suggest_code_fixes.check_code_quality_main", return_value=0):
            self.assertEqual(main([]), 1)

    def test_diff_mode_forwards_an_explicit_base_to_all_checks(self):
        with patch("suggest_code_fixes.cpplint_diff.main", return_value=0) as cpplint_mock, \
             patch("suggest_code_fixes.run_clang_tidy_fixes_diff", return_value=0) as tidy_mock, \
             patch("suggest_code_fixes.check_code_quality_main", return_value=0) as quality_mock:
            self.assertEqual(main(["--diff", "--base", "abc123"]), 0)
            cpplint_mock.assert_called_once_with(["--diff", "--base", "abc123"])
            tidy_mock.assert_called_once_with(ANY, "abc123")
            quality_mock.assert_called_once_with(["--diff", "--base", "abc123", "--suggest"])


if __name__ == "__main__":
    unittest.main()
