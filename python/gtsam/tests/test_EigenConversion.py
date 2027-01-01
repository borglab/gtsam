"""
GTSAM Copyright 2010-2027, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information.

Unit tests for the conversion between NumPy arrays and Eigen.
"""

# pylint: disable=invalid-name, no-name-in-module, no-member

import gc
import pickle
import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase


def same_numbers(array):
    """Yields the numbers of `array` in all the forms that functions accept."""
    every_second = np.zeros([2 * n for n in array.shape])
    every_second = every_second[(slice(None, None, 2),) * array.ndim]
    every_second[...] = array
    backwards = (slice(None, None, -1),) * array.ndim
    read_only = array.copy()
    read_only.flags.writeable = False
    unaligned = np.zeros(array.nbytes + 1, np.uint8)[1:].view(np.float64)
    unaligned = unaligned.reshape(array.shape)
    unaligned[...] = array

    yield "C order", np.array(array, order="C")
    yield "Fortran order", np.array(array, order="F")
    yield "every second element", every_second
    yield "negative strides", array[backwards].copy()[backwards]
    yield "read-only", read_only
    yield "unaligned", unaligned
    yield "from pickle", pickle.loads(pickle.dumps(array))
    yield "other byte order", array.astype(array.dtype.newbyteorder())
    yield "float32", array.astype(np.float32)
    yield "integers", array.astype(int)
    yield "list", array.tolist()


class TestEigenConversion(GtsamTestCase):
    """Test arguments and results that are vectors or matrices."""

    # Integers, because all types in same_numbers() can store them.
    vector = np.array([1.0, -2.0, 3.0])
    rotation = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    matrix = np.arange(6.0).reshape(2, 3)

    def test_fixed_size_arguments(self):
        for form, vector in same_numbers(self.vector):
            with self.subTest(form=form):
                bias = gtsam.imuBias.ConstantBias(vector, 2 * self.vector)
                np.testing.assert_array_equal(bias.accelerometer(), self.vector)
        for form, rotation in same_numbers(self.rotation):
            with self.subTest(form=form):
                np.testing.assert_array_equal(
                    gtsam.Rot3(rotation).matrix(), self.rotation)

    def test_dynamic_size_arguments(self):
        for form, vector in same_numbers(self.vector):
            with self.subTest(form=form):
                values = gtsam.Values()
                values.insert(0, vector)
                np.testing.assert_array_equal(values.atVector(0), self.vector)
        for form, matrix in same_numbers(self.matrix):
            with self.subTest(form=form):
                values = gtsam.Values()
                values.insert(0, matrix)
                np.testing.assert_array_equal(values.atMatrix(0), self.matrix)

    def test_wrong_arguments(self):
        for wrong in (np.zeros(2), np.zeros(4), np.zeros((3, 3)), np.zeros(0),
                      np.array(1.0), np.array(["a", "b", "c"]), [1.0, 2.0], 1.0,
                      None):
            with self.subTest(wrong=wrong), self.assertRaises(TypeError):
                gtsam.imuBias.ConstantBias(wrong, self.vector)
        for wrong in (np.eye(2), np.zeros((3, 4)), np.zeros(9), None):
            with self.subTest(wrong=wrong), self.assertRaises(TypeError):
                gtsam.Rot3(wrong)

    def test_results_are_copies(self):
        values = gtsam.Values()
        values.insert(0, np.ones((40, 30)))  # large enough to be moved
        bias = gtsam.imuBias.ConstantBias(self.vector, self.vector)
        rotation = gtsam.Rot3(self.rotation)
        for function in (bias.vector, rotation.matrix,
                         lambda: values.atMatrix(0)):
            result = function()
            expected = result.copy()
            result[...] = 7.0
            np.testing.assert_array_equal(function(), expected)

    def test_result_shares_memory(self):
        """A reference to a member keeps the object alive, and is read-only."""
        translation = gtsam.Pose3(gtsam.Rot3(), self.vector).translation()
        gc.collect()
        np.testing.assert_array_equal(translation, self.vector)
        with self.assertRaises(ValueError):
            translation[0] = 0.0

    def test_empty_const_reference(self):
        values = gtsam.VectorValues()
        values.insert(0, np.empty(0))
        result = values.at(0)
        self.assertEqual(result.shape, (0,))
        self.assertFalse(result.flags.writeable)

    def test_optional_jacobian(self):
        pose = gtsam.Pose3(gtsam.Rot3(self.rotation), self.vector)
        H_point = np.zeros((3, 3), order="F")
        expected = pose.transformFrom(self.vector)
        actual = pose.transformFrom(self.vector, None, H_point)
        np.testing.assert_array_equal(actual, expected)
        np.testing.assert_array_equal(H_point, self.rotation)
        H_unaligned = np.ndarray((3, 3), dtype=np.float64,
                                 buffer=bytearray(H_point.nbytes + 1), offset=1)
        pose.transformFrom(self.vector, None, H_unaligned)
        np.testing.assert_array_equal(H_unaligned, self.rotation)
        H_pose = np.zeros((6, 12))[::2, ::2][:3]
        pose.transformFrom(self.vector, H_pose, H_point)
        np.testing.assert_array_equal(H_pose[:, 3:], self.rotation)
        H_pose = pickle.loads(pickle.dumps(np.zeros((3, 6))))
        pose.transformFrom(self.vector, H_pose)
        np.testing.assert_array_equal(H_pose[:, 3:], self.rotation)
        for wrong in (np.zeros((6, 3)), np.zeros((3, 6), np.float32), [[0.0]]):
            with self.assertRaises(TypeError):
                pose.transformFrom(self.vector, wrong)

    def test_transpose_jacobian(self):
        """`H[0] = H[0].T` in a CustomFactor must not bring back old numbers."""
        H = gtsam.JacobianVector([self.rotation])
        H[0] = H[0].T
        np.testing.assert_array_equal(H[0], self.rotation.T)

    def test_output_arguments(self):
        """Functions can write to a pointer or reference to a matrix."""
        params = gtsam.PreintegrationParams.MakeSharedU(9.81)
        pim = gtsam.PreintegratedImuMeasurements(params)
        pim.integrateMeasurement(self.vector, self.vector, 0.1)
        factor = gtsam.ImuFactor(0, 1, 2, 3, 4, pim)
        states = (gtsam.Pose3(), self.vector, gtsam.Pose3(), self.vector,
                  gtsam.imuBias.ConstantBias())
        H_velocity = np.zeros((9, 3))
        factor.evaluateError(*states, None, H_velocity)
        self.assertTrue(np.any(H_velocity))

        unaligned = np.ndarray((9, 3), dtype=np.float64,
                               buffer=bytearray(H_velocity.nbytes + 1), offset=1)
        factor.evaluateError(*states, None, unaligned)
        np.testing.assert_array_equal(unaligned, H_velocity)

        K = gtsam.Cal3_S2(500, 500, 0, 320, 240)
        noise = gtsam.noiseModel.Unit.Create(2)
        smart = gtsam.SmartProjectionFactorPinholeCameraCal3_S2(noise)
        values = gtsam.Values()
        for key in range(3):
            pose = gtsam.Pose3(gtsam.Rot3(), np.array([key, 0.0, 0.0]))
            camera = gtsam.PinholeCameraCal3_S2(pose, K)
            values.insert(key, camera)
            smart.add(camera.project(np.array([0.5, 0.5, 5.0])), key)
        E = np.zeros((6, 3))
        self.assertTrue(smart.triangulateAndComputeE(E, values))
        self.assertTrue(np.any(E))


if __name__ == "__main__":
    unittest.main()
