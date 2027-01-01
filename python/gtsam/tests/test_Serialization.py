"""
GTSAM Copyright 2010-2019, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Serialization and deep copy tests.

Author: Varun Agrawal
"""
import copy
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np
from gtsam.utils.test_case import GtsamTestCase

import gtsam


@unittest.skipUnless(hasattr(gtsam.Pose3, "serialize"), "Serialization not enabled")
class TestDeepCopy(GtsamTestCase):
    """Tests for deep copy of various GTSAM objects."""

    def test_noise_model_factors_in_fresh_interpreter(self):
        """Polymorphic archives work without unstable's export registrations."""
        script = """
import pickle
import sys
sys.path.insert(0, sys.argv[1])
import gtsam
import numpy as np

models = [
    gtsam.noiseModel.Isotropic.Sigma(2, 0.5, False),
    gtsam.noiseModel.Gaussian.SqrtInformation(
        np.array([[1.0, 0.2], [0.0, 1.0]]), False),
]
for noise in models:
    factor = gtsam.PriorFactorPoint2(0, np.ones(2), noise)
    assert isinstance(factor.serialize(), str)
    assert factor.equals(pickle.loads(pickle.dumps(factor)), 1e-9)
"""
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run(
                [sys.executable, "-I", "-c", script,
                 str(Path(gtsam.__file__).resolve().parents[1])],
                cwd=directory, capture_output=True, text=True, timeout=60)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_PreintegratedImuMeasurements(self):
        """
        Test the deep copy of `PreintegratedImuMeasurements`.
        """
        params = gtsam.PreintegrationParams.MakeSharedD(9.81)
        pim = gtsam.PreintegratedImuMeasurements(params)

        self.assertDeepCopyEquality(pim)

    def test_ImuFactor(self):
        """
        Test the deep copy of `ImuFactor`.
        """
        params = gtsam.PreintegrationParams.MakeSharedD(9.81)
        params.setAccelerometerCovariance(1e-7 * np.eye(3))
        params.setGyroscopeCovariance(1e-8 * np.eye(3))
        params.setIntegrationCovariance(1e-9 * np.eye(3))
        priorBias = gtsam.imuBias.ConstantBias(np.zeros(3), np.zeros(3))
        pim = gtsam.PreintegratedImuMeasurements(params, priorBias)

        # Preintegrate a single measurement for serialization to work.
        pim.integrateMeasurement(measuredAcc=np.zeros(3),
                                 measuredOmega=np.zeros(3),
                                 deltaT=0.005)

        factor = gtsam.ImuFactor(0, 1, 2, 3, 4, pim)

        self.assertDeepCopyEquality(factor)

    def test_PreintegratedCombinedMeasurements(self):
        """
        Test the deep copy of `PreintegratedCombinedMeasurements`.
        """
        params = gtsam.PreintegrationCombinedParams(np.asarray([0, 0, -9.81]))
        pim = gtsam.PreintegratedCombinedMeasurements(params)

        self.assertDeepCopyEquality(pim)

    def test_diagonal_noise_models(self):
        """
        Test that a deep copy of a diagonal noise model keeps all its numbers.
        """
        Diagonal = gtsam.noiseModel.Diagonal
        for model in (
                Diagonal.Sigmas(np.array([1.0, 0.5, 0.2])),
                Diagonal.Sigmas(np.array([1.0, 0.0, 0.2])),  # hard constraint
                Diagonal.Precisions(np.array([1.0, 0.0, 25.0])),
                gtsam.noiseModel.Isotropic.Sigma(3, 0.5),
        ):
            copied = copy.deepcopy(model)
            np.testing.assert_array_equal(copied.sigmas(), model.sigmas())
            np.testing.assert_array_equal(copied.invsigmas(), model.invsigmas())
            np.testing.assert_array_equal(copied.precisions(), model.precisions())

    def test_nonfinite_values(self):
        """
        Test the deep copy of `Values` with infinity and NaN, which a failed
        optimization can leave behind.
        """
        vector = np.array([np.nan, 1.0, np.inf, -np.inf])
        values = gtsam.Values()
        values.insert(0, vector)
        copied = copy.deepcopy(values)
        np.testing.assert_array_equal(copied.atVector(0), vector)

    def test_values(self):
        """
        Test the deep copy of `Values` with each type that `insert()` stores.
        """
        rot, point = gtsam.Rot3.RzRyRx(0.1, 0.2, 0.3), np.array([1.0, 2.0, 3.0])
        pose, unit = gtsam.Pose3(rot, point), gtsam.Unit3(point)
        objects = [
            0.5,
            np.array([1.0, 2.0, 3.0, 4.0]),
            np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]),
            gtsam.Rot2(0.1),
            rot,
            gtsam.Pose2(1.0, 2.0, 0.3),
            pose,
            unit,
            gtsam.NavState(pose, point),
            gtsam.Gal3(rot, point, 2.0 * point, 0.5),
            gtsam.Se23.Expmap(np.arange(9.0) / 10.0),
            gtsam.ExtendedPose3d.Expmap(np.arange(9.0) / 10.0),
            gtsam.Similarity2(gtsam.Rot2(0.1), np.array([1.0, 2.0]), 2.0),
            gtsam.Similarity3(rot, point, 2.0),
            gtsam.SL4.Expmap(np.arange(15.0) / 100.0),
            gtsam.SO3.Expmap(point),
            gtsam.SO4.Expmap(np.arange(6.0) / 10.0),
            gtsam.SOn.FromMatrix(rot.matrix()),
            gtsam.EssentialMatrix(rot, unit),
            gtsam.imuBias.ConstantBias(point, 2.0 * point),
            gtsam.SphericalCamera(pose),
        ]
        for calibration in (
                gtsam.Cal3_S2(500, 510, 0.1, 320, 240),
                gtsam.Cal3DS2(500, 510, 0.1, 320, 240, 0.01, 0.02),
                gtsam.Cal3Bundler(500, 0.01, 0.02, 320, 240),
                gtsam.Cal3Fisheye(500, 510, 0.1, 320, 240, 0.01, 0.02, 0.03, 0.04),
                gtsam.Cal3Unified(500, 510, 0.1, 320, 240, 0.01, 0.02, 0, 0, 0.1),
                gtsam.Cal3f(500, 320, 240),
        ):
            name = type(calibration).__name__
            PinholeCamera = getattr(gtsam, "PinholeCamera" + name)
            PinholePose = getattr(gtsam, "PinholePose" + name)
            objects += [calibration, PinholeCamera(pose, calibration),
                        PinholePose(pose, calibration)]

        together = gtsam.Values()
        for key, value in enumerate(objects):
            with self.subTest(key=key, type=type(value).__name__):
                values = gtsam.Values()
                values.insert(key, value)
                self.assertDeepCopyEquality(values)
                together.insert(key, value)

        # Several wrapper files register the types, but one archive needs all.
        together.insertPoint3(len(objects), point)
        self.assertEqual(together.size(), len(objects) + 1)
        self.assertDeepCopyEquality(together)

    def test_linearized_graph(self):
        """
        Test the deep copy of a linearized graph with a `BetweenFactor`, whose
        linear factor has a type that archives do not know.
        """
        model = gtsam.noiseModel.Isotropic.Sigma(3, 0.1)
        graph = gtsam.NonlinearFactorGraph()
        graph.addPriorPose2(0, gtsam.Pose2(), model)
        graph.add(gtsam.BetweenFactorPose2(0, 1, gtsam.Pose2(1, 0, 0), model))
        values = gtsam.Values()
        values.insert(0, gtsam.Pose2())
        values.insert(1, gtsam.Pose2())
        self.assertDeepCopyEquality(graph.linearize(values))

    def test_values_from_functions(self):
        """
        Test the deep copy of `Values` with a type that only functions store.
        """
        # The scales are of type Vector1, not Vector.
        values = gtsam.LocationRecovery().initializeRandomly({0, 1, 2}, 3, True)
        self.assertDeepCopyEquality(values)


if __name__ == "__main__":
    unittest.main()
