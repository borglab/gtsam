"""Regression tests for the linting-only (Clang-Tidy + cpplint) command."""

import unittest
from unittest.mock import ANY, patch

from test_cpp_lint import (
    main,
    run_clang_tidy_diff,
    run_clang_tidy_full_repo,
    run_complexity_advisory_diff,
    run_complexity_advisory_full_repo,
)


class RunClangTidyDiffTest(unittest.TestCase):
    def test_pipes_the_diff_into_clang_tidy_diff(self):
        with patch("test_cpp_lint.compute_local_diff", return_value="diff text") as diff_mock, \
             patch("test_cpp_lint.subprocess.run") as run_mock:
            run_mock.return_value.returncode = 0
            self.assertEqual(run_clang_tidy_diff("/repo", None), 0)
            diff_mock.assert_called_once_with("/repo", None, pathspecs=["**/*.cpp"])
            self.assertEqual(run_mock.call_args.kwargs["input"], "diff text")
            self.assertIn("-warnings-as-errors", run_mock.call_args.args[0])


class RunClangTidyFullRepoTest(unittest.TestCase):
    def test_runs_run_clang_tidy_over_the_compile_database(self):
        with patch("test_cpp_lint.subprocess.run") as run_mock:
            run_mock.return_value.returncode = 0
            self.assertEqual(run_clang_tidy_full_repo("/repo"), 0)
            args = run_mock.call_args.args[0]
            self.assertEqual(args[0], "run-clang-tidy.py")
            self.assertIn("-warnings-as-errors", args)
            self.assertEqual(run_mock.call_args.kwargs["cwd"], "/repo")


class RunComplexityAdvisoryDiffTest(unittest.TestCase):
    def test_runs_advisory_checks_without_promoting_to_errors(self):
        with patch("test_cpp_lint.compute_local_diff", return_value="diff text") as diff_mock, \
             patch("test_cpp_lint.subprocess.run") as run_mock:
            run_complexity_advisory_diff("/repo", None)
            diff_mock.assert_called_once_with("/repo", None, pathspecs=["**/*.cpp"])
            args = run_mock.call_args.args[0]
            self.assertTrue(any(a.startswith("-checks=") for a in args))
            self.assertIn("readability-function-cognitive-complexity", " ".join(args))
            self.assertNotIn("-warnings-as-errors", args)


class RunComplexityAdvisoryFullRepoTest(unittest.TestCase):
    def test_runs_advisory_checks_without_promoting_to_errors(self):
        with patch("test_cpp_lint.subprocess.run") as run_mock:
            run_complexity_advisory_full_repo("/repo")
            args = run_mock.call_args.args[0]
            self.assertEqual(args[0], "run-clang-tidy.py")
            self.assertTrue(any(a.startswith("-checks=") for a in args))
            self.assertNotIn("-warnings-as-errors", args)


class MainTest(unittest.TestCase):
    def test_default_mode_runs_full_repo_checks(self):
        with patch("test_cpp_lint.run_clang_tidy_full_repo", return_value=0) as tidy_mock, \
             patch("test_cpp_lint.run_complexity_advisory_full_repo") as advisory_mock, \
             patch("test_cpp_lint.cpplint_diff.main", return_value=0) as cpplint_mock:
            self.assertEqual(main([]), 0)
            tidy_mock.assert_called_once()
            advisory_mock.assert_called_once()
            cpplint_mock.assert_called_once_with([])

    def test_diff_mode_runs_diff_scoped_checks(self):
        with patch("test_cpp_lint.run_clang_tidy_diff", return_value=0) as tidy_mock, \
             patch("test_cpp_lint.run_complexity_advisory_diff") as advisory_mock, \
             patch("test_cpp_lint.cpplint_diff.main", return_value=0) as cpplint_mock:
            self.assertEqual(main(["--diff"]), 0)
            tidy_mock.assert_called_once_with(ANY, None)
            advisory_mock.assert_called_once_with(ANY, None)
            cpplint_mock.assert_called_once_with(["--diff"])

    def test_reports_failure_when_either_check_fails(self):
        with patch("test_cpp_lint.run_clang_tidy_full_repo", return_value=1), \
             patch("test_cpp_lint.run_complexity_advisory_full_repo"), \
             patch("test_cpp_lint.cpplint_diff.main", return_value=0):
            self.assertEqual(main([]), 1)

    def test_advisory_findings_never_affect_the_result(self):
        with patch("test_cpp_lint.run_clang_tidy_full_repo", return_value=0), \
             patch("test_cpp_lint.run_complexity_advisory_full_repo", return_value=1), \
             patch("test_cpp_lint.cpplint_diff.main", return_value=0):
            self.assertEqual(main([]), 0)

    def test_diff_mode_forwards_an_explicit_base_to_both_checks(self):
        with patch("test_cpp_lint.run_clang_tidy_diff", return_value=0) as tidy_mock, \
             patch("test_cpp_lint.run_complexity_advisory_diff") as advisory_mock, \
             patch("test_cpp_lint.cpplint_diff.main", return_value=0) as cpplint_mock:
            self.assertEqual(main(["--diff", "--base", "abc123"]), 0)
            tidy_mock.assert_called_once_with(ANY, "abc123")
            advisory_mock.assert_called_once_with(ANY, "abc123")
            cpplint_mock.assert_called_once_with(["--diff", "--base", "abc123"])


if __name__ == "__main__":
    unittest.main()
