# Nonlinear

The `nonlinear` module in GTSAM includes a comprehensive set of tools for nonlinear optimization using factor graphs. Here's an overview of key components organized by category:

## Core Classes

- [NonlinearFactorGraph](doc/NonlinearFactorGraph.ipynb): Represents the optimization problem as a graph of factors.
- [NonlinearFactor](doc/NonlinearFactor.ipynb): Base class for all nonlinear factors.
- [NoiseModelFactor](doc/NonlinearFactor.ipynb): Base class for factors with noise models.
- [Values](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/Values.h): Container for variable assignments used in optimization.

## Binding factor inputs

Construct a factor with its ordinary keys. Replace any subset of those keys
with constants or expressions in one operation. Unbound keys pass through.
All expressions read the original graph state. For example, a body pose and
a camera rotation can jointly determine the pose used by a camera factor.

```python
from gtsam import expressions as e

mount = e.pose(e.Rot3(rotation_key), e.Vector3.constant(known_offset))
camera = e.compose(e.Pose3(body_key), mount)
graph.add(e.bind(projection_factor, {body_key: camera}))
```

Use `e.Rot3.constant(known_rotation)` and `e.Vector3(offset_key)` to estimate
only translation. With both parameters known, use the existing fixed mounting
constructor. An empty Python binding map returns the original factor.

For joint calibration, choose a factor with a calibration key. Leave the key
unbound to estimate it, bind a constant to fix it, or bind an expression to
derive it from other keys. For example, choose one of these two observations
per pixel and share the calibration and mounting keys across frames.

```python
obs = gtsam.GeneralSFMFactor2Cal3_S2(pixel, noise, body_key, point_key, k)
camera = e.compose(e.Pose3(body_key), e.Pose3(mount_key))
joint = e.bind(obs, {body_key: camera})
fixed_K = e.bind(obs, {body_key: camera, k: e.Cal3_S2.constant(K)})
```

Initialize `k` with a `Cal3_S2` for the joint case. Use the matching
`GeneralSFMFactor2Cal3f` and `Cal3f` for one focal length with a fixed
principal point. A parameter stored inside the factor needs an input key
and a derivative before it can be bound.

In C++, include `gtsam/nonlinear/ExpressionInputFactor.h` and
`gtsam/slam/expressions.h`. For a factor between two sensor poses sharing
one mounting, bind both inputs together.

```cpp
const Pose3_ mount(E(0));
graph.add(ExpressionInputFactor(factor, FactorInputs{
    {X(0), compose(Pose3_(X(0)), mount)},
    {X(1), compose(Pose3_(X(1)), mount)}}));
```

The wrapped factor sees local values for its declared keys. Finish populating
a batch before binding it in C++ or Python. Leave the wrapped object unchanged.
The output type of each expression must match the corresponding original
input. A shared key contributes to a single column block through every path.

For input derivative D the wrapper transforms a Jacobian A to AD, preserving
the linear noise model. For a Hessian it maps (G, g) to (DᵀGD, Dᵀg) and
keeps the constant term. Null linearizations propagate. Compact batch Jacobians are
expanded before column substitution. For an implicit Schur operator, iterative
products evaluate Dᵀ(H(Dx)) without forming a dense Hessian. Shared inputs
such as a camera mounting contribute cross terms to the diagonal blocks.
Direct elimination and explicit matrix requests materialize the quadratic.
Use the offset-based PCG interface for mixed variable dimensions.
The wrapper changes graph inputs only. Calibration embedded inside a
preintegrated measurement still requires its own sensitivity model.

## Batch Optimizers

- [NonlinearOptimizer](doc/NonlinearOptimizer.ipynb): Base class for all batch optimizers.
    - [NonlinearOptimizerParams](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/NonlinearOptimizerParams.h): Base parameters class for all optimizers.

- [GaussNewtonOptimizer](doc/GaussNewtonOptimizer.ipynb): Implements Gauss-Newton optimization.
    - [GaussNewtonParams](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/GaussNewtonOptimizer.h): Parameters for Gauss-Newton optimization.

- [LevenbergMarquardtOptimizer](doc/LevenbergMarquardtOptimizer.ipynb): Implements Levenberg-Marquardt optimization.
    - [LevenbergMarquardtParams](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/LevenbergMarquardtParams.h): Parameters for Levenberg-Marquardt optimization.

- [SparseLevenbergMarquardtOptimizer](doc/SparseLevenbergMarquardtOptimizer.ipynb): GPU-accelerated Levenberg-Marquardt for general factor graphs (CUDA builds); cuDSS direct or matrix-free PCG linear solvers, with automatic CPU fallback.
    - [SparseLevenbergMarquardtParams](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/cuda/SparseLevenbergMarquardt.h): Parameters selecting the CUDA optimizer and its device linear-solver backend.

- [DoglegOptimizer](doc/DoglegOptimizer.ipynb): Implements Powell's Dogleg optimization.
    - [DoglegParams](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/DoglegOptimizer.h): Parameters for Dogleg optimization.

- [GncOptimizer](doc/GncOptimizer.ipynb): Implements robust optimization using Graduated Non-Convexity.
    - For GPU-accelerated GNC on bundle adjustment problems, see [GNC with the CUDA SFM optimizer](../sfm/doc/CudaSfmGncOptimizer.ipynb).
    - [GncParams](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/GncParams.h): Parameters for Graduated Non-Convexity optimization.

## Incremental Optimizers

- [ISAM2](doc/ISAM2.ipynb): Incremental Smoothing and Mapping 2, with fluid relinearization.
    - [ISAM2Params](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/ISAM2Params.h): Parameters controlling the ISAM2 algorithm.
    - [ISAM2Result](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/ISAM2Result.h): Results from ISAM2 update operations.
- [NonlinearISAM](doc/NonlinearISAM.ipynb): Original iSAM implementation (mostly superseded by ISAM2).

## Specialized Factors

- [PriorFactor](doc/PriorFactor.ipynb): Imposes a prior constraint on a variable.
- [AntiFactor](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/AntiFactor.h): Negates an arbitrary nonlinear factor so it can be removed through a graph update.
- [LinearContainerFactor](doc/LinearContainerFactor.ipynb): Wraps linear factors for inclusion in nonlinear factor graphs.
- [WhiteNoiseFactor](doc/WhiteNoiseFactor.ipynb): Binary factor to estimate parameters of zero-mean Gaussian white noise.

## Filtering and Smoothing

- [ExtendedKalmanFilter](doc/ExtendedKalmanFilter.ipynb): Nonlinear Kalman filter implementation.
- [FixedLagSmoother](doc/FixedLagSmoother.ipynb): Base class for fixed-lag smoothers.
    - [BatchFixedLagSmoother](doc/BatchFixedLagSmoother.ipynb): Implementation of a fixed-lag smoother using batch optimization.
    - [IncrementalFixedLagSmoother](doc/IncrementalFixedLagSmoother.ipynb): Implementation of a fixed-lag smoother using iSAM2.

## Analysis and Visualization

- [Marginals](doc/Marginals.ipynb): Computes marginal covariances and joint marginals from optimization results.
- [`Marginals.h`](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/Marginals.h): C++ API declaration for `Marginals` and `JointMarginal`.
- [GraphvizFormatting](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/GraphvizFormatting.h): Provides customization for factor graph visualization.
