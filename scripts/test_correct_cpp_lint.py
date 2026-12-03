"""Regression tests for the suggested-fixes command."""

import unittest
from unittest.mock import patch

from correct_cpp_lint import main


class MainTest(unittest.TestCase):
    def test_reports_both_checks_passing(self):
        with patch("correct_cpp_lint.cpplint_diff.main", return_value=0) as cpplint_mock, \
             patch("correct_cpp_lint.check_code_quality_main", return_value=0) as quality_mock:
            self.assertEqual(main([]), 0)
            cpplint_mock.assert_called_once_with(["--diff"])
            quality_mock.assert_called_once_with(["--diff", "--suggest"])

    def test_reports_failure_when_either_check_fails(self):
        with patch("correct_cpp_lint.cpplint_diff.main", return_value=1), \
             patch("correct_cpp_lint.check_code_quality_main", return_value=0):
            self.assertEqual(main([]), 1)

    def test_forwards_an_explicit_base_to_both_checks(self):
        with patch("correct_cpp_lint.cpplint_diff.main", return_value=0) as cpplint_mock, \
             patch("correct_cpp_lint.check_code_quality_main", return_value=0) as quality_mock:
            self.assertEqual(main(["--base", "abc123"]), 0)
            cpplint_mock.assert_called_once_with(["--diff", "--base", "abc123"])
            quality_mock.assert_called_once_with(["--diff", "--suggest", "--base", "abc123"])


if __name__ == "__main__":
    unittest.main()
