"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved
Authors: Frank Dellaert, et al. (see THANKS for the full author list)

See LICENSE for the license information

Prepare known-landmark localization examples with inverse poses kTw.
"""

from typing import Sequence, Tuple

import gtsam
import numpy as np


def bearing_range_to_cartesian(
    factor: gtsam.BearingRangeFactor3D,
) -> Tuple[np.ndarray, np.ndarray]:
    """Return the measured point and its first-order covariance in frame k."""
    measurement = factor.measured()
    bearing, distance = measurement.bearing(), measurement.range()
    direction = bearing.unitVector()
    # The two tangent coordinates change direction and the third changes range.
    J = np.column_stack((distance * bearing.basis(), direction))
    return distance * direction, J @ factor.noiseModel().covariance() @ J.T


def build_graph(
    source_graph: gtsam.NonlinearFactorGraph, values: gtsam.Values
) -> gtsam.NonlinearFactorGraph:
    """Convert g2o observations to quadratic factors on kTw, fixing landmarks.

    Each output factor has the same index as the corresponding input factor.
    """
    graph = gtsam.NonlinearFactorGraph()
    for index in range(source_graph.size()):
        factor = source_graph.at(index)
        if isinstance(factor, gtsam.BearingRangeFactor3D):
            k, l = factor.keys()
            kP, covariance = bearing_range_to_cartesian(factor)
            graph.add(
                gtsam.KnownLandmarkFactor2Pose3(
                    k,
                    values.atPoint3(l),
                    kP,
                    gtsam.noiseModel.Gaussian.Covariance(covariance),
                )
            )
        elif isinstance(factor, gtsam.BetweenFactorPose3):
            i, j = factor.keys()
            graph.add(
                gtsam.FrobeniusLeftBetweenFactorPose3(
                    i, j, factor.measured(), factor.noiseModel()
                )
            )
        else:
            raise TypeError(f"Unexpected factor type: {type(factor).__name__}")
    return graph


def initial_values(
    values: gtsam.Values, pose_keys: Sequence[int]
) -> Tuple[gtsam.Values, gtsam.Values]:
    """Invert the reference poses and add the same growing drift as the C++ example."""
    perturbation = np.array([0.02, -0.015, 0.01, 0.08, -0.05, 0.06])
    ground_truth_kTws = gtsam.Values()
    initial_kTws = gtsam.Values()
    for index, k in enumerate(pose_keys, start=1):
        kTw = values.atPose3(k).inverse()
        ground_truth_kTws.insert(k, kTw)
        initial_kTws.insert(k, kTw.retract(index * perturbation))
    return ground_truth_kTws, initial_kTws


def pose_errors(ground_truth_kTws: gtsam.Values, kTws: gtsam.Values) -> np.ndarray:
    """Return per-pose tangent norms combining rotation and translation."""
    return np.array(
        [
            np.linalg.norm(
                ground_truth_kTws.atPose3(k).localCoordinates(kTws.atPose3(k))
            )
            for k in ground_truth_kTws.keys()
        ]
    )


def world_positions(kTws: gtsam.Values, pose_keys: Sequence[int]) -> np.ndarray:
    """Return the world positions of the requested frames from inverse poses."""
    return np.array([kTws.atPose3(k).inverse().translation() for k in pose_keys])
