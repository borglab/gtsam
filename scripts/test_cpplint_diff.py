"""Regression tests for the diff-scoped cpplint wrapper."""

import unittest
from unittest.mock import patch

from cpplint_diff import filter_cpp_files, filter_cpplint_output, parse_cpplint_line, run_cpplint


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


class RunCpplintTest(unittest.TestCase):
    def test_missing_binary_is_not_a_crash(self):
        with patch("cpplint_diff.subprocess.run", side_effect=FileNotFoundError):
            output = run_cpplint(["gtsam/base/Foo.h"])
        self.assertEqual(len(output), 1)
        self.assertIn("cpplint", output[0])


if __name__ == "__main__":
    unittest.main()
