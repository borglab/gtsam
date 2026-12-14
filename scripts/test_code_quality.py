"""Regression tests for the lightweight GTSAM source checks."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import ANY, patch

from check_code_quality import (
    DOC_COMMENT_MESSAGE,
    ORDINARY_COMMENT_MESSAGE,
    TEST_COMMENT_MESSAGE,
    check_source,
    compute_local_diff,
    line_in_ranges,
    main,
    parse_added_ranges,
    parse_deletion_candidate_lines,
)


class CodeQualityTest(unittest.TestCase):
    def test_module_dependency_direction(self):
        self.assertEqual(
            list(check_source("gtsam/nonlinear/Foo.h", '#include <gtsam/inference/Key.h>')),
            [],
        )
        source = '#include "../nonlinear/Values.h"'
        [(line, message)] = check_source("gtsam/inference/Foo.h", source)
        self.assertEqual(line, 1)
        self.assertIn("inference cannot include nonlinear", message)

    def test_module_dependency_exception(self):
        source = '#include <gtsam/nonlinear/Values.h>'
        self.assertEqual(list(check_source("gtsam/base/numericalDerivative.h", source)), [])
        self.assertTrue(list(check_source("gtsam/base/Foo.h", source)))
        self.assertTrue(list(check_source(
            "gtsam/base/numericalDerivative.h",
            '#include <gtsam/nonlinear/NonlinearFactorGraph.h>',
        )))

    def test_module_dependency_scope(self):
        source = '#include <gtsam/slam/BetweenFactor.h>'
        for path in ("gtsam/base/tests/testFoo.cpp", "gtsam/base/base.i", "gtsam/base/wrap/Foo.h"):
            with self.subTest(path=path):
                self.assertEqual(list(check_source(path, source)), [])

    def test_geometry_in_nonlinear(self):
        source = '#include <gtsam/geometry/Pose3.h>'
        self.assertTrue(list(check_source("gtsam/nonlinear/WnoaFactor.h", source)))
        self.assertEqual(
            list(check_source("gtsam/sam/GraphvizFormatting.cpp", source)),
            [],
        )
        self.assertEqual(list(check_source("gtsam/slam/Foo.h", source)), [])

    def test_stable_dependency(self):
        source = '#include <gtsam_unstable/foo.h>\n#include "../../gtsam_unstable/bar.h"'
        self.assertEqual([line for line, _ in check_source("gtsam/base/Foo.h", source)], [1, 2])
        self.assertEqual(list(check_source("gtsam_unstable/base/Foo.h", source)), [])

    def test_wrapper_exception(self):
        path = "gtsam/navigation/navigation_geometric.i"
        self.assertEqual(
            list(check_source(path, '#include <gtsam_unstable/geometry/ABCEquivariantFilter.h>')),
            [],
        )
        self.assertTrue(list(check_source(path, '#include <gtsam_unstable/Other.h>')))

    def test_export_ownership(self):
        self.assertTrue(list(check_source("gtsam/base/Foo.h", "class GTSAM_UNSTABLE_EXPORT Foo {};")))
        self.assertTrue(list(check_source("gtsam_unstable/base/Foo.h", "class GTSAM_EXPORT Foo {};")))
        self.assertEqual(list(check_source("gtsam/base/Foo.h", "class GTSAM_EXPORT Foo {};")), [])

    def test_exception_spelling(self):
        name = "IndeterminantLinearSystemException"
        self.assertTrue(list(check_source("gtsam/linear/Foo.cpp", f"throw {name}(key);")))
        self.assertEqual(list(check_source("gtsam/linear/linearExceptions.h", f"using {name} = IndeterminateSystemException;")), [])

    def test_deprecated_attribute(self):
        self.assertTrue(list(check_source(
            "gtsam/base/Foo.h",
            '[[deprecated("use Bar instead")]] void Foo();',
        )))
        self.assertTrue(list(check_source("gtsam/base/Foo.h", "[[deprecated]] void Foo();")))
        self.assertEqual(
            list(check_source(
                "gtsam/base/Foo.h",
                "#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43\n"
                "/// @deprecated Use Bar instead.\n"
                "using Foo = Bar;\n"
                "#endif",
            )),
            [],
        )

    def test_deprecated_attribute_scoped_to_cpp_files(self):
        source = '[[deprecated("use Bar instead")]] void Foo();'
        self.assertEqual(list(check_source("gtsam/base/Foo.i", source)), [])
        self.assertTrue(list(check_source("gtsam/base/Foo.h", source)))

    def test_comments_and_literals(self):
        source = '''/*
#include <gtsam_unstable/foo.h>
GTSAM_UNSTABLE_EXPORT
[[deprecated]]
*/
// IndeterminantLinearSystemException
const char* example = "GTSAM_UNSTABLE_EXPORT";
const char* raw = R"doc(
#include <gtsam_unstable/foo.h>
)doc";
'''
        self.assertEqual(list(check_source("gtsam/base/Foo.h", source)), [])

    def test_single_line_doxygen_comment(self):
        self.assertTrue(list(check_source("gtsam/base/Foo.h", "/** does a thing */\nint x;", style=True)))
        self.assertEqual(list(check_source("gtsam/base/Foo.h", "/**\n * does a thing\n */\nint x;", style=True)), [])
        self.assertEqual(list(check_source("gtsam/base/Foo.h", "/* not doxygen */\nint x;", style=True)), [])
        self.assertEqual(list(check_source("gtsam/base/Foo.i", "/** does a thing */\nint x;", style=True)), [])
        self.assertEqual(list(check_source("gtsam/base/Foo.h", "/** does a thing */\nint x;")), [])
        self.assertEqual(
            list(check_source("gtsam/base/tests/testFoo.cpp", "/*********/\nint x;", style=True)), [])

    def test_api_header_documentation(self):
        for path in ("gtsam/base/Foo.h", "gtsam_unstable/foo/Bar.hpp", "gtsam/linear/Foo.cuh"):
            with self.subTest(path=path):
                source = "/// Short summary.\n/**\n * More detail.\n */\n/** Single line. */"
                self.assertEqual(
                    list(check_source(path, source, style=True)), [(5, DOC_COMMENT_MESSAGE)]
                )

    def test_decorative_dividers_are_allowed_everywhere(self):
        source = "/*********/\n/* ***** */\n//***********\n////////////\n"
        for path in (
            "gtsam/base/Foo.h", "gtsam/base/Foo.cpp", "gtsam/base/tests/testFoo.cpp",
            "examples/Foo.cpp", "timing/timeFoo.cpp",
        ):
            with self.subTest(path=path):
                self.assertEqual(list(check_source(path, source, style=True)), [])

    def test_use_ordinary_comments_outside_api_headers(self):
        for path in (
            "gtsam/base/Foo.cpp", "gtsam/base/tests/testFoo.cpp", "tests/fixture.h",
            "gtsam_unstable/examples/Foo.h", "examples/Foo.cpp", "timing/timeFoo.cpp",
        ):
            for comment in (
                "/// Summary", "/** Summary */", "/**\n * @file Foo.cpp\n */",
                "//! Summary", "/*! Summary */", "int x; ///< Coordinate",
            ):
                with self.subTest(path=path, comment=comment):
                    self.assertEqual(
                        list(check_source(path, comment, style=True)), [(1, ORDINARY_COMMENT_MESSAGE)]
                    )
                    self.assertEqual(list(check_source(path, comment)), [])

    def test_documentation_markers_inside_comments_and_literals(self):
        source = '''// Use /// in headers.
/* Example of a /// comment. */
const char* text = "/** literal */";
const char* raw = R"doc(
/// Example
TEST(Not, Code) {}
)doc";
'''
        self.assertEqual(list(check_source("tests/testFoo.cpp", source, style=True)), [])

    def test_divider_does_not_describe_a_test(self):
        for divider in ("/*********/", "//*********", "///////", "//____", "//"):
            with self.subTest(divider=divider):
                source = divider + "\nTEST_F(Suite, Example) {}"
                self.assertEqual(
                    list(check_source("tests/testFoo.cpp", source, style=True)),
                    [(2, TEST_COMMENT_MESSAGE)],
                )
                described = divider + "\n// Checks the result.\nTEST_F(Suite, Example) {}"
                self.assertEqual(list(check_source("tests/testFoo.cpp", described, style=True)), [])

    def test_doxygen_does_not_replace_a_test_description(self):
        source = "/// Checks the result.\nTEST(Suite, Example) {}"
        self.assertEqual(
            list(check_source("tests/testFoo.cpp", source, style=True)),
            [(1, ORDINARY_COMMENT_MESSAGE), (2, TEST_COMMENT_MESSAGE)],
        )

    def test_test_macro_comment(self):
        self.assertTrue(list(check_source("gtsam/base/tests/testFoo.cpp", "TEST(Suite, Case) {\n}\n", style=True)))
        self.assertEqual(
            list(check_source(
                "gtsam/base/tests/testFoo.cpp",
                "// Verifies the thing.\nTEST(Suite, Case) {\n}\n",
                style=True,
            )),
            [],
        )
        self.assertEqual(list(check_source("gtsam/base/tests/testFoo.i", "TEST(Suite, Case) {\n}\n", style=True)), [])
        self.assertEqual(list(check_source("gtsam/base/tests/testFoo.cpp", "TEST(Suite, Case) {\n}\n")), [])


class DiffRangesTest(unittest.TestCase):
    def test_parse_added_ranges_simple_hunk(self):
        diff = """diff --git a/gtsam/base/Foo.h b/gtsam/base/Foo.h
--- a/gtsam/base/Foo.h
+++ b/gtsam/base/Foo.h
@@ -10,0 +11,2 @@
+added line one
+added line two
"""
        self.assertEqual(parse_added_ranges(diff), {"gtsam/base/Foo.h": [(11, 12)]})

    def test_parse_added_ranges_zero_count_hunk_is_a_pure_deletion(self):
        diff = """diff --git a/gtsam/base/Foo.cpp b/gtsam/base/Foo.cpp
--- a/gtsam/base/Foo.cpp
+++ b/gtsam/base/Foo.cpp
@@ -5,2 +5,0 @@
-removed line one
-removed line two
"""
        self.assertEqual(parse_added_ranges(diff), {"gtsam/base/Foo.cpp": []})

    def test_line_in_ranges(self):
        self.assertTrue(line_in_ranges(12, [(11, 12)]))
        self.assertFalse(line_in_ranges(5, [(11, 12)]))


class DeletionCandidateLinesTest(unittest.TestCase):
    def test_pure_deletion_hunk_yields_the_first_surviving_line(self):
        diff = """diff --git a/gtsam/base/tests/testFoo.cpp b/gtsam/base/tests/testFoo.cpp
--- a/gtsam/base/tests/testFoo.cpp
+++ b/gtsam/base/tests/testFoo.cpp
@@ -5 +4,0 @@ line4
-// Verifies the expected result.
"""
        self.assertEqual(
            parse_deletion_candidate_lines(diff), {"gtsam/base/tests/testFoo.cpp": {5}},
        )

    def test_deletion_at_the_start_of_the_file(self):
        diff = """diff --git a/gtsam/base/tests/testFoo.cpp b/gtsam/base/tests/testFoo.cpp
--- a/gtsam/base/tests/testFoo.cpp
+++ b/gtsam/base/tests/testFoo.cpp
@@ -1 +0,0 @@
-// Verifies the expected result.
"""
        self.assertEqual(
            parse_deletion_candidate_lines(diff), {"gtsam/base/tests/testFoo.cpp": {1}},
        )

    def test_a_non_deletion_hunk_yields_no_candidates(self):
        diff = """diff --git a/gtsam/base/Foo.h b/gtsam/base/Foo.h
--- a/gtsam/base/Foo.h
+++ b/gtsam/base/Foo.h
@@ -10,0 +11,2 @@
+added line one
+added line two
"""
        self.assertEqual(parse_deletion_candidate_lines(diff), {})


class ComputeLocalDiffTest(unittest.TestCase):
    def test_uses_merge_base_origin_develop_by_default(self):
        with patch("check_code_quality.subprocess.run") as run:
            run.return_value.stdout = "diff text"
            self.assertEqual(compute_local_diff("/repo"), "diff text")
            args = run.call_args.args[0]
            self.assertIn("--merge-base", args)
            self.assertIn("origin/develop", args)

    def test_uses_explicit_base_when_given(self):
        with patch("check_code_quality.subprocess.run") as run:
            run.return_value.stdout = ""
            compute_local_diff("/repo", base="abc123")
            args = run.call_args.args[0]
            self.assertIn("abc123", args)
            self.assertNotIn("--merge-base", args)


class MainDiffModeTest(unittest.TestCase):
    def test_only_new_documentation_comments_are_flagged_in_tests(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            root = Path(tmp_dir)
            path = root / "tests/testFoo.cpp"
            path.parent.mkdir()
            path.write_text("/**\n * @file testFoo.cpp\n */\nint x;\n/// New comment.\nint y;\n")
            diff = "+++ b/tests/testFoo.cpp\n@@ -4,0 +5,2 @@\n+/// New comment.\n+int y;\n"
            with patch("check_code_quality.__file__", str(root / "scripts/check_code_quality.py")), \
                 patch("check_code_quality.compute_local_diff", return_value=diff), \
                 patch("check_code_quality.print") as printed:
                self.assertEqual(main(["--diff", "--style"]), 1)
            printed.assert_any_call(f"tests/testFoo.cpp:5: {ORDINARY_COMMENT_MESSAGE}")
            printed.assert_any_call("Found 1 GTSAM code quality violation(s).")

    def test_diff_mode_computes_its_own_diff(self):
        with patch("check_code_quality.compute_local_diff", return_value="") as diff_mock:
            self.assertEqual(main(["--diff"]), 0)
            diff_mock.assert_called_once_with(ANY, None)

    def test_diff_mode_forwards_an_explicit_base(self):
        with patch("check_code_quality.compute_local_diff", return_value="") as diff_mock:
            self.assertEqual(main(["--diff", "--base", "abc123"]), 0)
            diff_mock.assert_called_once_with(ANY, "abc123")

    def test_deleting_the_comment_above_an_unchanged_test_is_caught(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            root = Path(tmp_dir)
            test_path = root / "gtsam" / "base" / "tests" / "testFoo.cpp"
            test_path.parent.mkdir(parents=True)
            test_path.write_text("line1\nline2\nTEST(Suite, Case) {\n}\n")
            diff = (
                "diff --git a/gtsam/base/tests/testFoo.cpp b/gtsam/base/tests/testFoo.cpp\n"
                "--- a/gtsam/base/tests/testFoo.cpp\n"
                "+++ b/gtsam/base/tests/testFoo.cpp\n"
                "@@ -3 +2,0 @@ line2\n"
                "-// Verifies the expected result.\n"
            )
            with patch("check_code_quality.__file__", str(root / "scripts" / "check_code_quality.py")), \
                 patch("check_code_quality.compute_local_diff", return_value=diff), \
                 patch("check_code_quality.print") as print_mock:
                self.assertEqual(main(["--diff", "--style"]), 1)
            printed = " ".join(str(call.args[0]) for call in print_mock.call_args_list)
            self.assertIn("gtsam/base/tests/testFoo.cpp:3", printed)
            self.assertIn(TEST_COMMENT_MESSAGE, printed)

    def test_replacing_the_comment_with_a_blank_line_is_caught(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            root = Path(tmp_dir)
            test_path = root / "gtsam" / "base" / "tests" / "testFoo.cpp"
            test_path.parent.mkdir(parents=True)
            test_path.write_text("line1\nline2\n\nTEST(Suite, Case) {\n}\n")
            diff = (
                "diff --git a/gtsam/base/tests/testFoo.cpp b/gtsam/base/tests/testFoo.cpp\n"
                "--- a/gtsam/base/tests/testFoo.cpp\n"
                "+++ b/gtsam/base/tests/testFoo.cpp\n"
                "@@ -3 +3 @@\n"
                "-// Verifies the expected result.\n"
                "+\n"
            )
            with patch("check_code_quality.__file__", str(root / "scripts" / "check_code_quality.py")), \
                 patch("check_code_quality.compute_local_diff", return_value=diff), \
                 patch("check_code_quality.print") as print_mock:
                self.assertEqual(main(["--diff", "--style"]), 1)
            printed = " ".join(str(call.args[0]) for call in print_mock.call_args_list)
            self.assertIn("gtsam/base/tests/testFoo.cpp:4", printed)
            self.assertIn(TEST_COMMENT_MESSAGE, printed)

    def test_core_violation_on_unchanged_line_fails_while_style_violation_does_not(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            root = Path(tmp_dir)
            foo_path = root / "gtsam" / "base" / "Foo.h"
            foo_path.parent.mkdir(parents=True)
            foo_path.write_text(
                "// header comment\n"
                '[[deprecated("old")]] void Foo();\n'
                "/** does a thing */\n"
                "int x;\n"
                "int y;\n"
            )
            diff = (
                "diff --git a/gtsam/base/Foo.h b/gtsam/base/Foo.h\n"
                "--- a/gtsam/base/Foo.h\n"
                "+++ b/gtsam/base/Foo.h\n"
                "@@ -4,0 +5 @@ int x;\n"
                "+int y;\n"
            )
            with patch("check_code_quality.__file__", str(root / "scripts" / "check_code_quality.py")), \
                 patch("check_code_quality.compute_local_diff", return_value=diff), \
                 patch("check_code_quality.print") as print_mock:
                self.assertEqual(main(["--diff", "--style"]), 1)
            printed = " ".join(str(call.args[0]) for call in print_mock.call_args_list)
            self.assertIn("gtsam/base/Foo.h:2", printed)
            self.assertNotIn(DOC_COMMENT_MESSAGE, printed)


if __name__ == "__main__":
    unittest.main()
