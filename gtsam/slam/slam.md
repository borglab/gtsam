# SLAM

The `slam` module provides a collection of factors, constraints, utilities, and initialization algorithms commonly used in Simultaneous Localization and Mapping (SLAM) and Structure from Motion (SfM) applications. It builds upon the core GTSAM inference engine (`gtsam/inference`) and geometric types (`gtsam/geometry`).

## Core Factors

These are fundamental factor types often used as building blocks in SLAM.
-   [PriorFactor](../nonlinear/doc/PriorFactor.ipynb) : A prior belief about a variable, expressed as a Gaussian on its value.
-   [BetweenFactor](doc/BetweenFactor.ipynb) : Represents relative measurements between two poses or other Lie group variables (e.g., derived from [odometry](https://en.wikipedia.org/wiki/Odometry)).

### Registration with fixed point correspondences

Use [RegistrationFactor](RegistrationFactor.h) to add a batch of matched points to a pose graph.
Both keys and point pairs follow **target, source** order, as in `Pose3::Align`.
Each pair can also include an information matrix in the target frame.
Both poses transform local coordinates to world coordinates.

```cpp
using gtsam::RegistrationFactor;
const gtsam::Vector3 n = gtsam::Vector3::UnitZ();
const gtsam::Vector3 d = gtsam::Vector3::UnitX();
RegistrationFactor::Correspondences matches{
    {{2, 2, 3}, {1, 2, 3}},
    {{2, 0, 0}, {1, 0, 0}},
    {{1, 1, 2}, {0, 1, 2}, n * n.transpose()},
    {{1, 0, 1}, {0, 0, 1}, gtsam::Matrix3::Identity() - d * d.transpose()}
};
graph.add(RegistrationFactor(targetKey, sourceKey, matches));
```

For a known map pose, pass `world_T_target` in place of `targetKey`.
The residual is `r = world_T_target.transformTo(world_T_source * source) - target`.
Each match contributes `0.5 * r.dot(W * r)`. Use unit normals and directions
for plane and line projectors. A fixed anisotropic weight can also represent
an inverse covariance computed outside the factor. Supply enough independent
constraints to determine the pose and anchor the graph when both poses vary.

To limit the influence of outliers, pass a shared loss function as the last
argument. The factor applies it independently to each match.

```cpp
auto kernel = gtsam::noiseModel::mEstimator::Cauchy::Create(1.0);
graph.add(RegistrationFactor(targetKey, sourceKey, matches, kernel));
```

For each match, the kernel receives the Mahalanobis distance
`d = sqrt(r.dot(W * r))`. The factor sums `loss(d)` and recomputes one
`weight(d)` for all three coordinates of each match at every linearization.
The kernel scale uses the same units as `d`. When using Boost serialization,
register the concrete kernel type with the archive.

Linearization accumulates a 6-by-6 system for the relative pose and maps it
to the pose keys once per batch. The caller owns correspondence search and
updates to the information matrices. When either changes, replace the factor.
With iSAM2, remove the old factor by index and add a new one in the same
update. A factor already marginalized out by a fixed-lag smoother cannot be
replaced this way.

GNC does not reweight this factor internally. Using it in a GNC graph
requires `allowNonNoiseModelFactors`.

## Visual SLAM/SfM Factors

Factors specifically designed for visual data (camera measurements).

-   [GenericProjectionFactor](doc/ProjectionFactor.ipynb) : Standard monocular projection factor relating a 3D landmark, camera pose, and fixed calibration to a 2D measurement.
-   [GeneralSFMFactor](doc/GeneralSFMFactor.ipynb) : Projection factors used when camera calibration is unknown or optimized alongside poses and landmarks.
-   [StereoFactor](doc/StereoFactor.ipynb) : Standard stereo projection factor relating a 3D landmark, camera pose, and fixed stereo calibration to a `StereoPoint2` measurement.
-   [TriangulationFactor](doc/TriangulationFactor.ipynb) : Factor constraining a 3D point based on a measurement from a single known camera view, useful for triangulation.
-   [PlanarProjectionFactor](doc/PlanarProjectionFactor.ipynb) : Projection factors specialized for robots moving on a 2D plane.

## Smart Factors

Factors that implicitly manage landmark variables, marginalizing them out during optimization.

-   [SmartFactorParams](doc/SmartProjectionParams.ipynb) : Configuration parameters controlling the behavior of smart factors (linearization, degeneracy handling, etc.).
-   [SmartProjectionFactor](doc/SmartProjectionFactor.ipynb) : Smart factor for monocular measurements where both camera pose and calibration are optimized.
-   [SmartProjectionPoseFactor](doc/SmartProjectionPoseFactor.ipynb) : Smart factor for monocular measurements where camera calibration is fixed, optimizing only poses.
-   [SmartProjectionRigFactor](doc/SmartProjectionRigFactor.ipynb) : Smart factor for calibrated multi-camera rigs, optimizing only the rig's body pose.
-   [SmartFactorBase](https://github.com/borglab/gtsam/blob/develop/gtsam/slam/SmartFactorBase.h) : Abstract base class for smart factors (internal use).

## Other Geometric Factors & Constraints

Factors representing various geometric relationships or constraints.

-   [PoseRotationPrior](doc/PoseRotationPrior.ipynb) : A prior factor acting only on the rotation component of a pose variable.
-   [PoseTranslationPrior](doc/PoseTranslationPrior.ipynb) : A prior factor acting only on the translation component of a pose variable.
-   [OrientedPlane3Factor](doc/OrientedPlane3Factor.ipynb) : Factors for estimating and constraining 3D planar landmarks (`OrientedPlane3`).
-   [RotateFactor](doc/RotateFactor.ipynb) : Factors constraining an unknown rotation based on how it transforms measured rotations or directions.
-   [WahbaFactor](doc/WahbaFactor.ipynb) : A `Rot3` direction-correspondence factor with a three-dimensional chordal residual and exact D=1 QCQP conversion.
-   [KnownLandmarkFactor](doc/KnownLandmarkFactor.ipynb) : Conventional `wTk` and certifiable inverse-state `kTw` factors for observations of fixed Pose2/Pose3 landmarks.
-   [KarcherMeanFactor](doc/KarcherMeanFactor.ipynb) : Factor for constraining the Karcher mean (geometric average) of a set of rotations or other manifold values.
-   [FrobeniusFactor](doc/FrobeniusFactor.ipynb) : Factors operating directly on rotation matrix entries using the Frobenius norm, an alternative to Lie algebra-based factors.
-   [ReferenceFrameFactor](doc/ReferenceFrameFactor.ipynb) : Factor relating the same landmark observed in two different coordinate frames via an unknown transformation, useful for map merging.

## Initialization & Utilities

Helper functions and classes for SLAM tasks.

-   [lago](doc/lago.ipynb) : Linear Approximation for Graph Optimization (LAGO) for initializing `Pose2` graphs.
-   [InitializePose3](doc/InitializePose3.ipynb) : Methods for initializing `Pose3` graphs by first solving for rotations, then translations.
-   [FAST-Sync](doc/FastSync.ipynb) : A sparse chordal initializer for matrix Lie-group synchronization. In C++, call `fastSync<T>(graph)` for `Rot2`, `Rot3`, `Pose2`, `Pose3`, `Similarity2`, `Similarity3`, or `SL4`. Generated Python and MATLAB entry points are `fastSyncRot2`, `fastSyncRot3`, `fastSyncPose2`, `fastSyncPose3`, `fastSyncSimilarity2`, `fastSyncSimilarity3`, and `fastSyncSL4`; see the runnable [Python](../../python/gtsam/examples/slam/FastSyncExample.ipynb) and [MATLAB](../../matlab/gtsam_examples/FastSyncExample.m) examples.
-   [dataset](doc/dataset.ipynb) : Utility functions for loading/saving common SLAM dataset formats (g2o, TORO).
-   [expressions](https://github.com/borglab/gtsam/blob/develop/gtsam/slam/expressions.h) : Pre-defined Expression trees for common SLAM factor types (internal use for Expression-based factors).

### FAST-Sync input and gauge behavior

`fastSync<T>` reads matching `BetweenFactor<T>` measurements and accepts only finite, positive, isotropic Gaussian noise. Anisotropic, constrained, and robust between-factor models are rejected. The measurement graph must be non-empty and connected; disconnected graphs are detected during QR elimination and raise `IndeterminateSystemException`. The graph may contain at most one matching `PriorFactor<T>`.

The relaxed problem uses fixed-size `N`-by-`N` matrices for measurements, reduced-system blocks, back-substitution, and projection, where `N` is obtained from the matrix representation returned by `T::matrix()`. The complete Gaussian graph retains dynamic sparse storage because its topology is only known at runtime. FAST-Sync defaults to a METIS nested-dissection ordering, accepts another supported `OrderingType` such as COLAMD or a caller-supplied complete `Ordering`, and uses an exact identity gauge at the ordering's final key. Projection to the target group occurs only after the complete ambient-space solve. If a matching prior is present, the rounded solution is subsequently left-aligned to that prior; without a prior, the selected ordering's gauge is retained. Selecting METIS in a build without METIS support reports the nested-dissection error. New fixed-size matrix Lie groups can opt in by specializing `FastSyncProjection<T>`.
