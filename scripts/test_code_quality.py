"""Regression tests for the lightweight GTSAM source checks."""

import unittest
from unittest.mock import patch

from check_code_quality import (
    check_source,
    filter_cpp_files,
    filter_cpplint_output,
    line_in_ranges,
    main,
    parse_added_ranges,
    parse_cpplint_line,
    run_cpplint,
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
        self.assertTrue(list(check_source("gtsam/base/Foo.h", "/** does a thing */\nint x;", diff_mode=True)))
        self.assertEqual(list(check_source("gtsam/base/Foo.h", "/**\n * does a thing\n */\nint x;", diff_mode=True)), [])
        self.assertEqual(list(check_source("gtsam/base/Foo.h", "/* not doxygen */\nint x;", diff_mode=True)), [])
        self.assertEqual(list(check_source("gtsam/base/Foo.i", "/** does a thing */\nint x;", diff_mode=True)), [])
        self.assertEqual(list(check_source("gtsam/base/Foo.h", "/** does a thing */\nint x;")), [])

    def test_test_macro_comment(self):
        self.assertTrue(list(check_source("gtsam/base/tests/testFoo.cpp", "TEST(Suite, Case) {\n}\n", diff_mode=True)))
        self.assertEqual(
            list(check_source(
                "gtsam/base/tests/testFoo.cpp",
                "// Verifies the thing.\nTEST(Suite, Case) {\n}\n",
                diff_mode=True,
            )),
            [],
        )
        self.assertEqual(list(check_source("gtsam/base/tests/testFoo.i", "TEST(Suite, Case) {\n}\n", diff_mode=True)), [])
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


class MainDiffModeTest(unittest.TestCase):
    def test_refuses_to_block_on_an_interactive_terminal(self):
        with patch("check_code_quality.sys.stdin") as stdin:
            stdin.isatty.return_value = True
            self.assertEqual(main(["--diff"]), 2)
            stdin.read.assert_not_called()

    def test_reads_a_piped_diff(self):
        with patch("check_code_quality.sys.stdin") as stdin:
            stdin.isatty.return_value = False
            stdin.read.return_value = ""
            self.assertEqual(main(["--diff"]), 0)
            stdin.read.assert_called_once()


class SuggestModeTest(unittest.TestCase):
    def test_suggest_appends_a_fix_for_mechanical_rules(self):
        [(_, message)] = check_source(
            "gtsam/base/Foo.h", "class GTSAM_UNSTABLE_EXPORT Foo {};", suggest=True,
        )
        self.assertIn("Suggested: GTSAM_EXPORT", message)

    def test_suggest_echoes_the_deprecated_attribute_message(self):
        [(_, message)] = check_source(
            "gtsam/base/Foo.h",
            '[[deprecated("use Bar instead")]] void Foo();',
            suggest=True,
        )
        self.assertIn("Suggested: /// @deprecated use Bar instead", message)

    def test_suggest_shows_the_single_line_comment_rewrite(self):
        [(_, message)] = check_source(
            "gtsam/base/Foo.h", "/** does a thing */\nint x;", diff_mode=True, suggest=True,
        )
        self.assertIn("- /** does a thing */", message)
        self.assertIn("+ /// does a thing", message)

    def test_suggest_hides_rules_without_a_mechanical_fix(self):
        self.assertEqual(
            list(check_source(
                "gtsam/inference/Foo.h",
                '#include "../nonlinear/Values.h"',
                suggest=True,
            )),
            [],
        )
        self.assertEqual(
            list(check_source(
                "gtsam/base/tests/testFoo.cpp",
                "TEST(Suite, Case) {\n}\n",
                diff_mode=True,
                suggest=True,
            )),
            [],
        )

    def test_suggest_mode_skips_cpplint(self):
        with patch("check_code_quality.sys.stdin") as stdin, \
             patch("check_code_quality.run_cpplint") as run_cpplint_mock:
            stdin.isatty.return_value = False
            stdin.read.return_value = ""
            self.assertEqual(main(["--diff", "--suggest"]), 0)
            run_cpplint_mock.assert_not_called()


class CpplintIntegrationTest(unittest.TestCase):
    def test_run_cpplint_missing_binary_is_not_a_crash(self):
        with patch("check_code_quality.subprocess.run", side_effect=FileNotFoundError):
            findings = run_cpplint({"gtsam/base/Foo.h": [(1, 1)]})
        self.assertEqual(len(findings), 1)
        self.assertIn("cpplint", findings[0])

    def test_filter_cpp_files_keeps_only_cpp_extensions(self):
        ranges = {
            "gtsam/base/Foo.h": [(1, 1)],
            "gtsam/base/Foo.cpp": [(1, 1)],
            "gtsam/base/Foo.i": [(1, 1)],
            "scripts/check_code_quality.py": [(1, 1)],
        }
        self.assertEqual(filter_cpp_files(ranges), ["gtsam/base/Foo.cpp", "gtsam/base/Foo.h"])

    def test_filter_cpp_files_drops_files_with_no_added_lines(self):
        self.assertEqual(filter_cpp_files({"gtsam/base/Foo.h": []}), [])

    def test_parse_cpplint_line(self):
        line = "gtsam/base/Foo.h:42:  Single-parameter constructors should be marked explicit.  [runtime/explicit] [4]"
        self.assertEqual(parse_cpplint_line(line), ("gtsam/base/Foo.h", 42))

    def test_parse_cpplint_line_ignores_non_diagnostics(self):
        self.assertIsNone(parse_cpplint_line("Done processing gtsam/base/Foo.h"))
        self.assertIsNone(parse_cpplint_line("Total errors found: 3"))

    def test_filter_cpplint_output_keeps_only_added_lines(self):
        output = [
            "gtsam/base/Foo.h:5:  pre-existing issue, not touched  [runtime/explicit] [4]",
            "gtsam/base/Foo.h:12:  new issue on an added line  [runtime/explicit] [4]",
            "Done processing gtsam/base/Foo.h",
        ]
        ranges = {"gtsam/base/Foo.h": [(11, 12)]}
        kept = filter_cpplint_output(output, ranges)
        self.assertEqual(kept, ["gtsam/base/Foo.h:12:  new issue on an added line  [runtime/explicit] [4]"])


if __name__ == "__main__":
    unittest.main()
