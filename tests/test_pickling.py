"""
GTSAM Copyright 2010-2027, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Tests for copying and pickling wrapped objects.
"""

# pylint: disable=import-error, wrong-import-position

import copy
import os.path as osp
import pickle
import sys
import tempfile
import unittest

sys.path.append(osp.dirname(osp.dirname(osp.abspath(__file__))))

from compile_module import compile_module


class TestPickling(unittest.TestCase):
    """Copies and pickles objects of classes with and without `serialize()`."""

    @classmethod
    def setUpClass(cls):
        # pylint: disable=consider-using-with
        folder = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        cls.addClassCleanup(folder.cleanup)
        cls.module = compile_module('pickling.i',
                                    folder.name,
                                    use_boost_serialization=True).pickling

    def test_serializable(self):
        """Classes that declare `serialize()` can be copied and pickled."""
        original = self.module.Complete(1, 2)
        for clone in (copy.copy(original), copy.deepcopy(original),
                      pickle.loads(pickle.dumps(original))):
            self.assertIsInstance(clone, self.module.Complete)
            self.assertEqual((clone.value(), clone.more()), (1, 2))

    def test_python_subclass(self):
        """This also works for classes that are derived in Python."""

        class Derived(self.module.Complete):
            """Uses the pickling of `Complete`."""

        derived = copy.copy(Derived(1, 2))
        self.assertIsInstance(derived, Derived)
        self.assertEqual((derived.value(), derived.more()), (1, 2))

    def test_inherited(self):
        """Classes that only inherit `serialize()` raise an exception."""
        module = self.module
        state = module.Base(1).__getstate__()
        for cls in (module.Incomplete, module.Child,
                    module.WithoutMembersDouble):
            message = f"cannot pickle '.*{cls.__name__}' object"
            instance = cls.__new__(cls)
            with self.subTest(cls.__name__):
                for function in (copy.copy, copy.deepcopy, pickle.dumps):
                    with self.assertRaisesRegex(TypeError, message):
                        function(instance)
                # This used to end the process
                with self.assertRaisesRegex(TypeError, message):
                    instance.__setstate__(state)

    def test_inherited_but_replaced(self):
        """Python code can still define how to pickle such a class."""
        incomplete = self.module.Incomplete

        class Derived(incomplete):
            """Saves the arguments of its constructor."""

            def __init__(self, *args):
                super().__init__(*args)
                self.args = args

            def __reduce__(self):
                return Derived, self.args

        derived = copy.copy(Derived(1, 2))
        self.assertEqual((derived.value(), derived.args), (1, (1, 2)))

    def test_without_serialization(self):
        """Nothing changes for classes without `serialize()` in any base."""
        other = self.module.ChildOfOther
        self.assertNotIn('__setstate__', dir(other))
        with self.assertRaisesRegex(TypeError, 'cannot pickle'):
            copy.copy(other())


if __name__ == '__main__':
    unittest.main()
