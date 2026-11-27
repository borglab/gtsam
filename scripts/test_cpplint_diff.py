"""Regression tests for the diff-scoped cpplint wrapper."""

import unittest

from cpplint_diff import filter_cpplint_output, parse_added_lines, parse_cpplint_line


class CpplintDiffTest(unittest.TestCase):
    def test_parse_added_lines_simple_hunk(self):
        diff = """diff --git a/gtsam/base/Foo.h b/gtsam/base/Foo.h
--- a/gtsam/base/Foo.h
+++ b/gtsam/base/Foo.h
@@ -10,2 +10,3 @@
 unchanged line
+added line one
+added line two
"""
        self.assertEqual(parse_added_lines(diff), {"gtsam/base/Foo.h": {11, 12}})

    def test_parse_added_lines_ignores_removed_lines(self):
        diff = """diff --git a/gtsam/base/Foo.cpp b/gtsam/base/Foo.cpp
--- a/gtsam/base/Foo.cpp
+++ b/gtsam/base/Foo.cpp
@@ -5,2 +5,2 @@
-old line
+new line
 context line
"""
        self.assertEqual(parse_added_lines(diff), {"gtsam/base/Foo.cpp": {5}})

    def test_parse_added_lines_multiple_files(self):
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
        self.assertEqual(parse_added_lines(diff), {"a.h": {1}, "b.cpp": {1}})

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
        added = {"gtsam/base/Foo.h": {11, 12}}
        kept = filter_cpplint_output(output, added)
        self.assertEqual(kept, ["gtsam/base/Foo.h:12:  new issue on an added line  [runtime/explicit] [4]"])


if __name__ == "__main__":
    unittest.main()
