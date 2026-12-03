"""Regression tests for the diff-scoped cpplint wrapper."""

import unittest
from unittest.mock import patch

from cpplint_diff import (
    filter_cpp_files,
    filter_cpplint_output,
    main,
    parse_cpplint_line,
    run_cpplint,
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


class MainModeTest(unittest.TestCase):
    def test_diff_mode_refuses_to_block_on_a_terminal(self):
        with patch("cpplint_diff.sys.stdin") as stdin:
            stdin.isatty.return_value = True
            self.assertEqual(main(["--diff"]), 2)
            stdin.read.assert_not_called()

    def test_diff_mode_reads_a_piped_diff(self):
        with patch("cpplint_diff.sys.stdin") as stdin, \
             patch("cpplint_diff.run_cpplint", return_value=[]) as run_mock:
            stdin.isatty.return_value = False
            stdin.read.return_value = ""
            self.assertEqual(main(["--diff"]), 0)
            stdin.read.assert_called_once()
            run_mock.assert_not_called()

    def test_full_repo_mode_lists_the_whole_repo(self):
        with patch("cpplint_diff.list_repo_cpp_files", return_value=["gtsam/base/Foo.cpp"]) as list_mock, \
             patch("cpplint_diff.run_cpplint", return_value=[]) as run_mock:
            self.assertEqual(main([]), 0)
            list_mock.assert_called_once()
            run_mock.assert_called_once_with(["gtsam/base/Foo.cpp"])


if __name__ == "__main__":
    unittest.main()
