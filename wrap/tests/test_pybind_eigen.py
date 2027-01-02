"""
GTSAM Copyright 2010-2027, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Tests for pybind_eigen.h: it has to convert all arguments and results in the
same way as pybind11 does.
"""

# pylint: disable=missing-function-docstring, cell-var-from-loop

import importlib.util
import os
import os.path as osp
import pickle
import shlex
import subprocess
import sys
import sysconfig
import tempfile
import unittest
import warnings

try:
    import numpy as np
except ImportError:
    np = None

TEST_DIR = osp.dirname(osp.realpath(__file__))
EIGEN_DIR = next(
    (path for path in (os.environ.get('EIGEN3_INCLUDE_DIR', ''),
                       '/usr/include/eigen3', '/usr/local/include/eigen3',
                       '/opt/homebrew/include/eigen3')
     if osp.isfile(osp.join(path, 'Eigen', 'Core'))), None)

TYPES = ('Vector1', 'Vector3', 'VectorX', 'RowVector3', 'RowVectorX',
         'Matrix3', 'Matrix23', 'MatrixXX', 'MatrixX3', 'Matrix3X',
         'RowMajor23', 'RowMajorXX', 'Vector3f')
SHAPES = ((0,), (1,), (2,), (3,), (4,), (0, 3), (1, 1), (1, 3), (3, 1), (2, 3),
          (3, 2), (3, 3), (3, 4), (40, 30), (2, 3, 1))


def load_module(name, folder, *flags):
    """Compiles pybind_eigen_test.cpp and imports it as `name`."""
    output = osp.join(folder, name + sysconfig.get_config_var('EXT_SUFFIX'))
    link = (['-bundle', '-undefined', 'dynamic_lookup']
            if sys.platform == 'darwin' else ['-shared', '-fPIC'])
    command = [
        *shlex.split(os.environ.get('CXX', 'c++')), '-std=c++14', '-O0',
        '-fvisibility=hidden', *link, *flags, f'-DGTWRAP_TEST_MODULE={name}',
        '-I', osp.join(TEST_DIR, '..'),
        '-I', osp.join(TEST_DIR, '..', 'pybind11', 'include'),
        '-I', sysconfig.get_paths()['include'],
        '-I', EIGEN_DIR,
        osp.join(TEST_DIR, 'pybind_eigen_test.cpp'), '-o', output,
    ]  # yapf: disable
    result = subprocess.run(command,
                            capture_output=True,
                            text=True,
                            check=False)
    if result.returncode != 0:
        raise AssertionError(result.stderr)
    spec = importlib.util.spec_from_file_location(name, output)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def arrays(shape):
    """Yields arrays and lists of this shape with the same numbers."""
    # Small integers, because all types can store them.
    array = np.arange(np.prod(shape, dtype=int)).reshape(shape) % 100 - 1.0
    every_second = np.zeros([2 * n for n in shape])
    every_second = every_second[(slice(None, None, 2),) * array.ndim]
    every_second[...] = array
    backwards = (slice(None, None, -1),) * array.ndim
    read_only = array.copy()
    read_only.flags.writeable = False
    unaligned = np.zeros(array.nbytes + 1, np.uint8)[1:].view(np.float64)
    unaligned = unaligned.reshape(shape)
    unaligned[...] = array

    yield 'C order', array
    yield 'Fortran order', np.array(array, order='F')
    yield 'every second element', every_second
    yield 'negative strides', array[backwards].copy()[backwards]
    yield 'transposed', array.T.copy().T
    yield 'read-only', read_only
    yield 'unaligned', unaligned
    yield 'from pickle', pickle.loads(pickle.dumps(array))
    yield 'other byte order', array.astype(array.dtype.newbyteorder())
    yield 'masked', np.ma.array(array)
    yield 'broadcast', np.broadcast_to(array[:1] if shape[0] else array, shape)
    for dtype in (np.float32, np.longdouble, int, bool, complex, object, str):
        yield dtype.__name__, array.astype(dtype)
    yield 'list', array.tolist()


def all_arrays():
    for shape in SHAPES:
        for form, values in arrays(shape):
            yield shape, form, values


@unittest.skipIf(np is None, 'NumPy is not installed')
@unittest.skipIf(EIGEN_DIR is None, 'Eigen not found, set EIGEN3_INCLUDE_DIR')
class TestPybindEigen(unittest.TestCase):
    """Compare the casters of pybind_eigen.h with those of pybind11."""

    @classmethod
    def setUpClass(cls):
        # pylint: disable=consider-using-with
        folder = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        cls.addClassCleanup(folder.cleanup)
        cls.stock = load_module('stock', folder.name)
        cls.direct = load_module('direct', folder.name,
                                 '-DGTWRAP_TEST_DIRECT')

    def assert_same(self, function, *more_types):
        """Checks that `function(module)` does the same with both modules."""
        outcomes = []
        for module in (self.stock, self.direct):
            try:
                with warnings.catch_warnings():
                    warnings.simplefilter('ignore')  # complex to real
                    outcomes.append(function(module))
            except (TypeError, *more_types) as error:
                outcomes.append(type(error))
        expected, actual = outcomes
        self.assertIs(type(actual), type(expected))
        if isinstance(expected, np.ndarray):
            np.testing.assert_array_equal(actual, expected)
            self.assertEqual(actual.shape, expected.shape)
            self.assertEqual(actual.dtype, expected.dtype)
            for flag in ('WRITEABLE', 'ALIGNED', 'C_CONTIGUOUS',
                         'F_CONTIGUOUS'):
                self.assertEqual(actual.flags[flag], expected.flags[flag])
        else:
            self.assertEqual(actual, expected)
        return actual

    def test_arguments(self):
        accepted = 0
        for shape, form, values in all_arrays():
            for name in TYPES:
                for create in ('__call__', 'no_convert'):
                    with self.subTest(shape=shape, form=form, name=name,
                                      create=create):  # yapf: disable
                        result = self.assert_same(lambda module: getattr(
                            getattr(module, name), create)(values).value())
                        accepted += isinstance(result, np.ndarray)
        self.assertGreater(accepted, 1000)

    def test_other_arguments(self):
        for values in (None, 1.0, 'abc', [], [[]], [1.0, 'a', 2.0],
                       [[1.0, 2.0], [3.0]], (1, 2, 3), range(3), {1, 2, 3},
                       np.float64(1.0), np.array(1.0),
                       np.array(['a', 'b', 'c']), object()):
            for name in TYPES:
                with self.subTest(values=values, name=name):
                    self.assert_same(
                        lambda module: getattr(module, name)(values).value())

    def test_overloads(self):
        for shape, form, values in all_arrays():
            with self.subTest(shape=shape, form=form):
                self.assert_same(lambda module: module.overload(values))

    def test_results(self):
        for shape in SHAPES:
            values = np.arange(np.prod(shape, dtype=float)).reshape(shape)
            for name in TYPES:
                for method in ('value', 'const_value', 'reference',
                               'const_reference', 'view', 'const_view',
                               'pointer', 'new_pointer'):
                    with self.subTest(shape=shape, name=name, method=method):
                        # The result has to outlive the object that it is from.
                        self.assert_same(lambda module: getattr(
                            getattr(module, name)(values), method)())

    def test_explicit_return_policies(self):
        values = np.arange(6.0).reshape(2, 3)

        def extract(module, method):
            holder = module.MatrixXX(values)
            result = getattr(module, method)(holder)
            np.testing.assert_array_equal(result, values)
            return holder.value().shape, result.flags.owndata

        for method in ('move_reference', 'move_pointer', 'take_reference'):
            with self.subTest(method=method):
                self.assert_same(lambda module: extract(module, method))

    def test_shared_memory(self):
        """Views and members share their numbers with C++, results don't."""

        def write(module, name, method, values):
            holder = getattr(module, name)(values)
            result = getattr(holder, method)
            result = result if method == 'member' else result()
            result[...] = 7.0
            return holder.value()

        for shape in SHAPES:
            for name in TYPES:
                for method in ('value', 'const_value', 'reference', 'view',
                               'const_view', 'pointer', 'member'):
                    with self.subTest(shape=shape, name=name, method=method):
                        self.assert_same(
                            lambda module: write(module, name, method,
                                                 np.zeros(shape)),
                            ValueError)  # assignment to a read-only array

    def test_error_of_view(self):
        """If NumPy can't keep the owner of a view, its exception is raised."""
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as folder:
            module = load_module('broken', folder, '-DGTWRAP_TEST_DIRECT')
        holder = module.Vector3([1.0, 2.0, 3.0])
        module.break_views()
        references = sys.getrefcount(holder)
        with self.assertRaisesRegex(ValueError, 'no base'):
            holder.view()
        self.assertEqual(sys.getrefcount(holder), references)
        np.testing.assert_array_equal(holder.value(), [1.0, 2.0, 3.0])

    def test_assign_member(self):

        def assign(module, name, values):
            holder = getattr(module, name)(np.ones_like(values))
            holder.member = values
            return holder.value()

        for shape, form, values in all_arrays():
            for name in TYPES:
                with self.subTest(shape=shape, form=form, name=name):
                    self.assert_same(
                        lambda module: assign(module, name, values))


if __name__ == '__main__':
    unittest.main()
