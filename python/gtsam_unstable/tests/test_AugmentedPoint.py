"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved
Authors: Frank Dellaert, et al. (see THANKS for the full author list)

See LICENSE for the license information

Tests for augmented points, typed Values access, and QCQP bindings.
"""

import unittest

import gtsam
import gtsam_unstable
import numpy as np


class TestAugmentedPoint(unittest.TestCase):
    """Exercise unstable points with stable Values and optimization APIs."""

    def test_augmented_points(self):
        """Point methods marshal coordinates and validate input dimensions."""
        for dimension in (2, 3):
            with self.subTest(dimension=dimension):
                point_type = getattr(gtsam_unstable, f"AugmentedPoint{dimension}")
                coordinates = np.arange(1.0, dimension + 1)
                point = point_type(coordinates)
                np.testing.assert_allclose(point.vector(), coordinates)
                np.testing.assert_allclose(point_type().vector(), np.zeros(dimension))
                np.testing.assert_allclose(
                    point_type.Identity().vector(), np.zeros(dimension)
                )
                self.assertEqual(point.dim(), dimension)
                self.assertAlmostEqual(point.norm(), np.linalg.norm(coordinates))
                self.assertAlmostEqual(point.dot(point), coordinates @ coordinates)
                self.assertTrue(point.equals(point_type(coordinates)))
                self.assertFalse(point.equals(point_type(coordinates + 1)))
                for size in (dimension - 1, dimension + 1):
                    with self.assertRaisesRegex(ValueError, "invalid point dimension"):
                        point_type(np.zeros(size))

    def test_augmented_values(self):
        """Typed Values access preserves coordinates, lifetimes, and 64-bit keys."""
        for dimension in (2, 3):
            with self.subTest(dimension=dimension):
                point_type = getattr(gtsam_unstable, f"AugmentedPoint{dimension}")
                coordinates = np.arange(1.0, dimension + 1)
                key = (1 << 40) + dimension
                point = point_type(coordinates)
                values = gtsam.Values()
                insert = getattr(gtsam_unstable, f"insertAugmentedPoint{dimension}")
                update = getattr(gtsam_unstable, f"updateAugmentedPoint{dimension}")
                assign = getattr(
                    gtsam_unstable, f"insertOrAssignAugmentedPoint{dimension}"
                )
                read = getattr(gtsam_unstable, f"atAugmentedPoint{dimension}")
                insert(key, point, values)
                update(key, point_type(coordinates + 1), values)
                np.testing.assert_allclose(read(key, values).vector(), coordinates + 1)
                assign(key, point, values)
                assign(key + 1, point, values)
                del point
                for _ in range(3):
                    np.testing.assert_allclose(read(key, values).vector(), coordinates)
                    np.testing.assert_allclose(read(key + 1, values).vector(), coordinates)

    def test_qcqp_conversions(self):
        """Lift, recovery, insertion, and extraction work for both dimensions."""
        for dimension in (2, 3):
            with self.subTest(dimension=dimension):
                coordinates = np.arange(1.0, dimension + 1)
                point = getattr(gtsam_unstable, f"AugmentedPoint{dimension}")(coordinates)
                key = (1 << 40) + dimension
                lift = getattr(gtsam_unstable, f"qcqpValue{dimension}")(point)
                expected = np.r_[coordinates, coordinates @ coordinates].reshape(-1, 1)
                self.assertEqual(lift.shape, (dimension + 1, 1))
                np.testing.assert_allclose(lift, expected)
                recover = getattr(gtsam_unstable, f"fromQcqpValue{dimension}")
                self.assertTrue(recover(lift).equals(point))
                # Recovery reads x directly: no sign removal and no projection of u.
                np.testing.assert_allclose(recover(-lift).vector(), -coordinates)
                inconsistent = lift.copy()
                inconsistent[-1, 0] += 1.0
                self.assertTrue(recover(inconsistent).equals(point))
                np.testing.assert_allclose(
                    recover(np.zeros_like(lift)).vector(), np.zeros(dimension)
                )
                for shape in ((dimension, 1), (dimension + 2, 1), (dimension + 1, 2)):
                    with self.subTest(shape=shape):
                        with self.assertRaisesRegex(
                            ValueError, f"requires a {dimension + 1}-by-1"
                        ):
                            recover(np.zeros(shape))
                lifted = gtsam.Values()
                insert = getattr(gtsam_unstable, f"insertQcqpValue{dimension}")
                insert(key, point, lifted)
                insert(key, point, lifted)
                np.testing.assert_allclose(lifted.atMatrix(key), expected)
                recovered = getattr(gtsam_unstable, f"extractQcqpValues{dimension}")(lifted)
                read = getattr(gtsam_unstable, f"atAugmentedPoint{dimension}")
                self.assertTrue(read(key, recovered).equals(point))


if __name__ == "__main__":
    unittest.main()
