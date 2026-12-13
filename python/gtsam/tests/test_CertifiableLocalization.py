"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved
Authors: Frank Dellaert, et al. (see THANKS for the full author list)

See LICENSE for the license information

Tests for the inverse-pose localization examples.
"""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import gtsam
import numpy as np
from gtsam.utils import CertifiableLocalization as localization
from gtsam.utils.LandmarkLocalizationDataset import LandmarkLocalizationDataset


class TestCertifiableLocalization(unittest.TestCase):
    def test_inverse_pose_graph(self):
        """Exact observations agree with inverse poses and retain their weights."""
        dataset = LandmarkLocalizationDataset(3)
        measurements = dataset.exact_measurements()
        with TemporaryDirectory() as directory:
            filename = str(Path(directory) / "exact.g2o")
            dataset.write_g2o(filename, measurements)
            source, values = gtsam.readG2o(filename, is3D=True)

        graph = localization.build_graph(source, values)
        keys = sorted(graph.keyVector())
        self.assertEqual(keys, [0, 1, 2])
        self.assertEqual(graph.size(), source.size())
        for index, measurement in enumerate(measurements.landmarks):
            factor = graph.at(index)
            self.assertIsInstance(factor, gtsam.KnownLandmarkFactor2Pose3)
            np.testing.assert_allclose(
                factor.noiseModel().information(), measurement.information, rtol=1e-8
            )
        for index in range(len(measurements.landmarks), graph.size()):
            self.assertIsInstance(
                graph.at(index), gtsam.FrobeniusLeftBetweenFactorPose3
            )

        reference, initial = localization.initial_values(values, keys)
        self.assertLess(graph.error(reference), 1e-6)
        self.assertGreater(graph.error(initial), graph.error(reference))
        errors = localization.pose_errors(reference, initial)
        np.testing.assert_allclose(errors, errors[0] * np.arange(1, 4))
        np.testing.assert_allclose(
            localization.world_positions(reference, keys),
            [pose.translation() for pose in dataset.wTks],
            atol=1e-5,
        )

    def test_unexpected_factor(self):
        """Silently dropping a factor would change the objective."""
        source = gtsam.NonlinearFactorGraph()
        source.add(
            gtsam.PriorFactorPose3(0, gtsam.Pose3(), gtsam.noiseModel.Unit.Create(6))
        )
        with self.assertRaisesRegex(TypeError, "PriorFactorPose3"):
            localization.build_graph(source, gtsam.Values())


if __name__ == "__main__":
    unittest.main()
