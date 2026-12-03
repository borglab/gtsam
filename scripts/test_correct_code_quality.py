"""Regression tests for the suggested-fixes command."""

import unittest
from unittest.mock import patch

from correct_code_quality import main


class MainTest(unittest.TestCase):
    def test_default_mode_runs_full_repo_checks(self):
        with patch("correct_code_quality.cpplint_diff.main", return_value=0) as cpplint_mock, \
             patch("correct_code_quality.check_code_quality_main", return_value=0) as quality_mock:
            self.assertEqual(main([]), 0)
            cpplint_mock.assert_called_once_with([])
            quality_mock.assert_called_once_with(["--suggest"])

    def test_diff_mode_runs_diff_scoped_checks(self):
        with patch("correct_code_quality.cpplint_diff.main", return_value=0) as cpplint_mock, \
             patch("correct_code_quality.check_code_quality_main", return_value=0) as quality_mock:
            self.assertEqual(main(["--diff"]), 0)
            cpplint_mock.assert_called_once_with(["--diff"])
            quality_mock.assert_called_once_with(["--diff", "--suggest"])

    def test_reports_failure_when_either_check_fails(self):
        with patch("correct_code_quality.cpplint_diff.main", return_value=1), \
             patch("correct_code_quality.check_code_quality_main", return_value=0):
            self.assertEqual(main([]), 1)

    def test_diff_mode_forwards_an_explicit_base_to_both_checks(self):
        with patch("correct_code_quality.cpplint_diff.main", return_value=0) as cpplint_mock, \
             patch("correct_code_quality.check_code_quality_main", return_value=0) as quality_mock:
            self.assertEqual(main(["--diff", "--base", "abc123"]), 0)
            cpplint_mock.assert_called_once_with(["--diff", "--base", "abc123"])
            quality_mock.assert_called_once_with(["--diff", "--base", "abc123", "--suggest"])


if __name__ == "__main__":
    unittest.main()
