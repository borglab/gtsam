"""
GTSAM Copyright 2010-2027, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Tests for the docstrings in Python. `docstrings_xml` contains what Doxygen
1.9.8 writes for `docstrings.h`, without the parts that the wrapper ignores.
"""

# pylint: disable=import-error, wrong-import-position

import os.path as osp
import re
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.append(osp.dirname(osp.dirname(osp.abspath(__file__))))

from compile_module import compile_module


def overloads(function):
    """Returns the text of each overload, without its signature."""
    signature = rf'(?m)^(?:\d+\. )?{function.__name__}\(.*\) -> .*$'
    return [
        text.strip() for text in re.split(signature, function.__doc__)[1:]
    ]


class TestDocstrings(unittest.TestCase):
    """Compiles a module with docstrings, and reads them in Python."""

    @classmethod
    def setUpClass(cls):
        # pylint: disable=consider-using-with
        folder = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        cls.addClassCleanup(folder.cleanup)
        xml_source = Path(__file__).parent / 'fixtures' / 'docstrings_xml'
        cls.module = compile_module('docstrings.i',
                                    folder.name,
                                    xml_source=str(xml_source)).shapes

    def test_class(self):
        """Classes have docstrings, also typedefs and specializations."""
        # With a nonbreaking space, which must not become \xa0c in C++.
        self.assertEqual(
            self.module.Solid.__doc__,
            'Something with a weight, such as a "cube" of 5\xa0cm.')
        self.assertEqual(
            self.module.IntBox.__doc__, 'A box.\n\n'
            'It has\n- a size, and\n- a parent.\n\n'
            'Note: The size can be any number.')
        self.assertEqual(self.module.StackVectorint.__doc__,
                         'A stack of boxes.')

    def test_constructor(self):
        """The copy constructor has no text, because the C++ code has none."""
        self.assertEqual(overloads(self.module.IntBox.__init__),
                         ['Create a box.', 'Create a box for a text.', ''])

    def test_overloads(self):
        """The types of the arguments select the text."""
        self.assertEqual(overloads(self.module.IntBox.set),
                         ['Set the size.', 'Set the size to the largest one.'])
        self.assertEqual(overloads(self.module.IntBox.equals),
                         ['Compare the sizes.'])

    def test_parameters(self):
        """The text only has the parameters, and the names, of Python."""
        self.assertEqual(overloads(self.module.IntBox.scaled), [
            'Multiply the size by a fraction.\n\n'
            'Args:\nratio: Any fraction.\n\n'
            'Returns: the new size'
        ])

    def test_base(self):
        """The base class can be a template parameter."""
        self.assertEqual(overloads(self.module.IntBox.scaledWeight),
                         ['Multiply the weight.'])

    def test_specialization(self):
        """The template itself is only declared."""
        self.assertEqual(overloads(self.module.StackVectorint.count),
                         ['Count the boxes.'])

    def test_function(self):
        """Functions in a namespace have docstrings."""
        self.assertEqual(overloads(self.module.countSides),
                         ['Count the sides of a box.'])

    def test_attribute(self):
        """Attributes have docstrings."""
        self.assertEqual(self.module.Solid.weight.__doc__, 'In kilograms.')

    def test_enum(self):
        """Enums and their values have docstrings."""
        self.assertEqual(
            self.module.Color.__doc__, 'The color of a shape.\n\n'
            'Members:\n\n  Red : Like a tomato.\n\n  Green')
        self.assertEqual(
            self.module.IntBox.Side.__doc__, 'A side of the box.\n\n'
            'Members:\n\n  Left : The left one.\n\n  Right')


if __name__ == '__main__':
    unittest.main()
