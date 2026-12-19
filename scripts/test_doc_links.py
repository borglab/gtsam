"""Regression tests for the documentation link check."""

import json
import unittest

from check_doc_links import blank_code, broken_links, foreign_colab_badges, markdown_texts

FILES = {
    "doc/math.pdf",
    "gtsam/base/doc/Group.md",
    "gtsam/nonlinear/doc/ISAM2.ipynb",
    "gtsam/nonlinear/DoglegOptimizer.h",
}
DIRECTORIES = {"doc", "gtsam", "gtsam/base", "gtsam/base/doc", "gtsam/nonlinear",
               "gtsam/nonlinear/doc"}


def check(source, text):
    return list(broken_links(source, text, FILES, DIRECTORIES))


class DocLinksTest(unittest.TestCase):
    def test_relative_links(self):
        source = "gtsam/base/doc/Manifold.md"
        self.assertEqual(check(source, "[Group](Group.md)"), [])
        self.assertEqual(check(source, "[dir](../doc)"), [])
        self.assertEqual(check(source, "[pdf](../../../doc/math.pdf#page=2)"), [])
        self.assertEqual(check(source, "[x](Group.md \"title\")"), [])
        self.assertEqual(check(source, "[x](GTSAM-Concepts.md)"), [(1, "GTSAM-Concepts.md")])

    def test_case_mismatch_is_reported(self):
        source = "gtsam/nonlinear/doc/IncrementalFixedLagSmoother.ipynb"
        self.assertEqual(check(source, "[a](ISAM2.ipynb)"), [])
        self.assertEqual(check(source, "[a](iSAM2.ipynb)"), [(1, "iSAM2.ipynb")])

    def test_external_links_and_anchors_are_ignored(self):
        text = "[a](https://example.com/x) [b](mailto:a@b.c) [c](#section) [d]({{ url }})"
        self.assertEqual(check("doc/index.md", text), [])

    def test_repository_links(self):
        url = "https://github.com/borglab/gtsam/blob/develop/"
        self.assertEqual(check("a.md", "[a](%sgtsam/nonlinear/DoglegOptimizer.h)" % url), [])
        [(line, target)] = check("a.md", "x\n[a](%sgtsam/nonlinear/DoglegParams.h)" % url)
        self.assertEqual(line, 2)
        self.assertIn("DoglegParams.h", target)
        colab = "https://colab.research.google.com/github/borglab/gtsam/blob/develop/"
        self.assertEqual(len(check("a.md", "[a](%sdoc/Missing.ipynb)" % colab)), 1)
        self.assertEqual(check("a.md", "[a](%sdoc/math.pdf)" % colab), [])

    def test_code_is_ignored(self):
        text = "`[a](missing.md)`\n```\n[b](missing.md)\n```\n[c](missing.md)"
        self.assertEqual(check("doc/a.md", text), [(5, "missing.md")])
        self.assertEqual(blank_code(text).count("\n"), text.count("\n"))

    def test_indented_code_fences_are_ignored(self):
        text = "  ```\n  [a](missing.md)\n  ```\n~~~\n[b](missing.md)\n~~~\n[c](missing.md)"
        self.assertEqual(check("doc/a.md", text), [(7, "missing.md")])
        self.assertEqual(blank_code(text).count("\n"), text.count("\n"))

    def test_query_strings_are_ignored(self):
        url = "https://github.com/borglab/gtsam/blob/develop/"
        self.assertEqual(check("a.md", "[a](%sdoc/math.pdf?raw=true)" % url), [])
        self.assertEqual(len(check("a.md", "[a](%sdoc/missing.pdf?raw=true)" % url)), 1)

    def test_colab_badge_must_open_its_own_notebook(self):
        def badge(path):
            return ('<a href="https://colab.research.google.com/github/borglab/gtsam/'
                    'blob/develop/%s" target="_parent"><img src="https://colab.research.'
                    'google.com/assets/colab-badge.svg" alt="Open In Colab"/></a>' % path)

        notebook = "gtsam/nonlinear/doc/RISAM.ipynb"
        self.assertEqual(list(foreign_colab_badges(notebook, badge(notebook))), [])
        self.assertEqual(
            list(foreign_colab_badges(notebook, badge("gtsam/nonlinear/doc/GncOptimizer.ipynb"))),
            ["gtsam/nonlinear/doc/GncOptimizer.ipynb"])
        # An ordinary link to another notebook on Colab is not a badge.
        text = "[Gnc](https://colab.research.google.com/github/borglab/gtsam/blob/develop/a.ipynb)"
        self.assertEqual(list(foreign_colab_badges(notebook, text)), [])
        # A query string does not change which notebook opens.
        self.assertEqual(list(foreign_colab_badges(notebook, badge(notebook + "?authuser=0"))), [])
        self.assertEqual(
            list(foreign_colab_badges(notebook, badge("a.ipynb?authuser=0"))), ["a.ipynb"])
        # An example inside a code fence is not a badge.
        self.assertEqual(
            list(foreign_colab_badges(notebook, "```html\n%s\n```" % badge("a.ipynb"))), [])
        self.assertEqual(
            list(foreign_colab_badges(notebook, "  ```\n  %s\n  ```" % badge("a.ipynb"))), [])

    def test_markdown_colab_badge(self):
        def badge(path):
            return ("[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)]"
                    "(https://colab.research.google.com/github/borglab/gtsam/blob/develop/%s)"
                    % path)

        notebook = "gtsam/planning/doc/MPPI.ipynb"
        self.assertEqual(list(foreign_colab_badges(notebook, badge(notebook))), [])
        self.assertEqual(list(foreign_colab_badges(notebook, badge(notebook + "?authuser=0"))), [])
        other = "gtsam/planning/doc/SamplingPlanner.ipynb"
        self.assertEqual(list(foreign_colab_badges(notebook, badge(other))), [other])
        # An ordinary text link to the other notebook still passes.
        text = "[Sampling planner](https://colab.research.google.com/github/borglab/gtsam/blob/develop/%s)" % other
        self.assertEqual(list(foreign_colab_badges(notebook, text)), [])
        # Text around the badge does not matter, and the badge in a fence is ignored.
        self.assertEqual(list(foreign_colab_badges(notebook, "See " + badge(other) + " now")), [other])
        self.assertEqual(list(foreign_colab_badges(notebook, "```\n%s\n```" % badge(other))), [])

    def test_notebook_markdown_cells(self):
        notebook = {"cells": [
            {"cell_type": "code", "source": ["print('[a](missing.md)')"]},
            {"cell_type": "markdown", "source": ["[a](", "missing.md)"]},
        ]}
        [(label, text)] = list(markdown_texts("n.ipynb", json.dumps(notebook)))
        self.assertEqual(label, "n.ipynb, cell 1")
        self.assertEqual(check("n.ipynb", text), [(1, "missing.md")])
        [(label, text)] = list(markdown_texts("bad.ipynb", "{"))
        self.assertIsNone(text)


if __name__ == "__main__":
    unittest.main()
