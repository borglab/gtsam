"""Regression tests for the diff-scoped cpplint wrapper and its GTSAM-
specific extra checks."""

import tempfile
import unittest
from pathlib import Path

from cpplint_diff import (
    check_gtsam_conventions,
    filter_cpp_files,
    filter_cpplint_output,
    parse_added_ranges,
    parse_cpplint_line,
)


class FilterCppFilesTest(unittest.TestCase):
    def test_keeps_only_cpp_extensions(self):
        ranges = {
            "gtsam/base/Foo.h": [(1, 1)],
            "gtsam/base/Foo.cpp": [(1, 1)],
            "gtsam/base/Foo.i": [(1, 1)],
            "scripts/check_code_quality.py": [(1, 1)],
        }
        self.assertEqual(filter_cpp_files(ranges), ["gtsam/base/Foo.cpp", "gtsam/base/Foo.h"])

    def test_drops_files_with_no_added_lines(self):
        ranges = {"gtsam/base/Foo.h": []}
        self.assertEqual(filter_cpp_files(ranges), [])


class ParseAddedRangesTest(unittest.TestCase):
    def test_simple_hunk(self):
        diff = """diff --git a/gtsam/base/Foo.h b/gtsam/base/Foo.h
--- a/gtsam/base/Foo.h
+++ b/gtsam/base/Foo.h
@@ -10,0 +11,2 @@
+added line one
+added line two
"""
        self.assertEqual(parse_added_ranges(diff), {"gtsam/base/Foo.h": [(11, 12)]})

    def test_zero_count_hunk_is_a_pure_deletion(self):
        diff = """diff --git a/gtsam/base/Foo.cpp b/gtsam/base/Foo.cpp
--- a/gtsam/base/Foo.cpp
+++ b/gtsam/base/Foo.cpp
@@ -5,2 +5,0 @@
-removed line one
-removed line two
"""
        self.assertEqual(parse_added_ranges(diff), {"gtsam/base/Foo.cpp": []})

    def test_multiple_files(self):
        diff = """diff --git a/a.h b/a.h
--- a/a.h
+++ b/a.h
@@ -1,0 +1,1 @@
+line in a
diff --git a/b.cpp b/b.cpp
--- a/b.cpp
+++ b/b.cpp
@@ -1,0 +1,1 @@
+line in b
"""
        self.assertEqual(parse_added_ranges(diff), {"a.h": [(1, 1)], "b.cpp": [(1, 1)]})


class ParseCpplintLineTest(unittest.TestCase):
    def test_parses_a_diagnostic(self):
        line = "gtsam/base/Foo.h:42:  Single-parameter constructors should be marked explicit.  [runtime/explicit] [4]"
        self.assertEqual(parse_cpplint_line(line), ("gtsam/base/Foo.h", 42))

    def test_ignores_non_diagnostic_lines(self):
        self.assertIsNone(parse_cpplint_line("Done processing gtsam/base/Foo.h"))
        self.assertIsNone(parse_cpplint_line("Total errors found: 3"))


class FilterCpplintOutputTest(unittest.TestCase):
    def test_keeps_only_added_lines(self):
        output = [
            "gtsam/base/Foo.h:5:  pre-existing issue, not touched  [runtime/explicit] [4]",
            "gtsam/base/Foo.h:12:  new issue on an added line  [runtime/explicit] [4]",
            "Done processing gtsam/base/Foo.h",
        ]
        ranges = {"gtsam/base/Foo.h": [(11, 12)]}
        kept = filter_cpplint_output(output, ranges)
        self.assertEqual(kept, ["gtsam/base/Foo.h:12:  new issue on an added line  [runtime/explicit] [4]"])


class CheckGtsamConventionsTest(unittest.TestCase):
    def _write(self, text):
        handle = tempfile.NamedTemporaryFile(mode="w", suffix=".h", delete=False)
        handle.write(text)
        handle.close()
        return handle.name

    def test_flags_single_line_doxygen_comment(self):
        path = self._write("int before;\n/** does a thing */\nint x;\n")
        findings = check_gtsam_conventions(path, [(2, 2)])
        self.assertEqual(len(findings), 1)
        self.assertIn("gtsam/doxygen-single-line", findings[0])
        Path(path).unlink()

    def test_does_not_flag_multiline_doxygen_comment(self):
        path = self._write("/**\n * does a thing\n */\nint x;\n")
        findings = check_gtsam_conventions(path, [(1, 3)])
        self.assertEqual(findings, [])
        Path(path).unlink()

    def test_flags_test_macro_missing_comment(self):
        path = self._write("int before;\nTEST(Suite, Case) {\n}\n")
        findings = check_gtsam_conventions(path, [(2, 2)])
        self.assertEqual(len(findings), 1)
        self.assertIn("gtsam/test-comment", findings[0])
        Path(path).unlink()

    def test_does_not_flag_test_macro_with_preceding_comment(self):
        path = self._write("// Verifies the thing.\nTEST(Suite, Case) {\n}\n")
        findings = check_gtsam_conventions(path, [(2, 2)])
        self.assertEqual(findings, [])
        Path(path).unlink()

    def test_only_checks_lines_in_given_ranges(self):
        path = self._write("/** pre-existing, not in range */\nint x;\n")
        findings = check_gtsam_conventions(path, [(2, 2)])
        self.assertEqual(findings, [])
        Path(path).unlink()


if __name__ == "__main__":
    unittest.main()
