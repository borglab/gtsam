"""
GTSAM Copyright 2010-2027, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Tests for C++ containers that Python code uses like its own.
"""

# pylint: disable=import-error, wrong-import-position

import os.path as osp
import sys
import tempfile
import unittest

sys.path.append(osp.dirname(osp.dirname(osp.abspath(__file__))))

import gtwrap.interface_parser as parser
import gtwrap.template_instantiator as instantiator
from compile_module import TEMPLATE, compile_module
from gtwrap.pybind_wrapper import PybindWrapper


class TestContainers(unittest.TestCase):
    """Compiles a module with containers, and uses them in Python."""

    @classmethod
    def setUpClass(cls):
        # pylint: disable=consider-using-with
        folder = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        cls.addClassCleanup(folder.cleanup)
        cls.module = compile_module('containers.i', folder.name).containers

    def make_nodes(self, number):
        """Returns a sequence of nodes."""
        nodes = self.module.Nodes()
        for i in range(number):
            nodes.push_back(self.module.Node(i))
        return nodes

    def test_sequence(self):
        """A class with `__getitem__` for an index behaves like a list."""
        nodes = self.make_nodes(3)
        self.assertEqual(len(nodes), 3)
        self.assertEqual([node.id for node in nodes], [0, 1, 2])
        self.assertEqual([node.id for node in reversed(nodes)], [2, 1, 0])
        self.assertEqual([nodes[i].id for i in range(-3, 3)],
                         [0, 1, 2, 0, 1, 2])
        self.assertIs(nodes[0], nodes[-3])
        for index in (3, -4, 2**40):
            with self.assertRaises(IndexError):
                nodes[index]  # pylint: disable=pointless-statement
        with self.assertRaises(TypeError):
            nodes['0']  # pylint: disable=pointless-statement

    def test_sequence_iterator(self):
        """The iterator survives changes, and keeps its container alive."""
        nodes = self.make_nodes(1)
        for node in nodes:
            if node.id < 999:
                nodes.push_back(self.module.Node(node.id + 1))
        self.assertEqual(len(nodes), 1000)

        iterator = iter(self.make_nodes(1000))
        self.assertEqual(sum(node.id for node in iterator), 499500)

    def test_map(self):
        """A class with `__getitem__` for a key behaves like a dictionary."""
        weights = self.module.Weights()
        weights.insert('b', 2)
        weights.insert('a', 1)
        self.assertEqual(len(weights), 2)
        self.assertEqual(list(weights), ['a', 'b'])
        self.assertEqual({name: weights[name]
                          for name in weights}, {
                              'a': 1,
                              'b': 2
                          })
        self.assertIn('a', weights)
        self.assertNotIn('c', weights)
        with self.assertRaisesRegex(KeyError, 'There is no weight for c'):
            weights['c']  # pylint: disable=pointless-statement

    def test_set(self):
        """`in` uses the fast search of the set, here with its own order."""
        names = self.module.Names()
        names.insert('Ann')
        self.assertEqual((len(names), list(names)), (1, ['Ann']))
        self.assertIn('ann', names)
        self.assertNotIn('Bob', names)

    def test_list(self):
        """Both also work for a container without size() and find()."""
        stack = self.module.Stack()
        for number in (1, 2, 3):
            stack.push_front(number)
        self.assertEqual((len(stack), list(stack)), (3, [3, 2, 1]))
        self.assertIn(1, stack)
        self.assertNotIn(4, stack)

    def test_const_elements(self):
        """With a const element, pybind11 returns a read-only array."""
        wrapper = PybindWrapper('const_py', module_template=TEMPLATE)
        content = wrapper.wrap_file(
            'class List { __getitem__(size_t i); };'
            'class Map { __getitem__(Key key); };', 'const_py')
        for name in ('List', 'Map'):
            self.assertRegex(
                content, rf'\({name}\* self, .*\) -> decltype\(auto\).*return '
                r'gtwrap::internal::container_element\(self->at\(')

    def test_unsupported(self):
        """Other special methods raise an exception."""
        wrapper = PybindWrapper('unsupported_py')
        namespace = instantiator.instantiate_namespace(
            parser.Module.parse_string('class Box { __hash__(); };'))
        with self.assertRaisesRegex(ValueError, '__hash__ of class Box'):
            wrapper.wrap_namespace(namespace)


if __name__ == '__main__':
    unittest.main()
