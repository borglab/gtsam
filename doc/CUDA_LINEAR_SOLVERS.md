# CUDA linear solvers

Contributing author: Frank Dellaert.

CUDA optimizers prepare a linear system and hand it to
`gtsam::cuda::LinearSolverSession`. The session owns reusable solver state,
validates the selected backend, and reports backend-independent statistics.

## Public API

The installed CUDA solver API consists of:

- `LinearSolverSession`, `LinearSolverOptions`, `PcgOptions`, and solver stats;
- `SparseLevenbergMarquardtOptimizer` for supported general factor graphs; and
- `SfmLevenbergMarquardtOptimizer` for resident BAL-style bundle adjustment.

Assembly plans, CUDA kernels, Schur operators, and concrete solver
implementations are internal details, live under `cuda/internal/`, and are not
installed as public headers.

Walkthrough notebooks for each optimizer:

- [SparseLevenbergMarquardtOptimizer](../gtsam/nonlinear/doc/SparseLevenbergMarquardtOptimizer.ipynb)
- [CudaSfmLevenbergMarquardtOptimizer](../gtsam/sfm/doc/CudaSfmLevenbergMarquardtOptimizer.ipynb)
- [CudaSfmGncOptimizer](../gtsam/sfm/doc/CudaSfmGncOptimizer.ipynb)

## Backends

The general sparse optimizer supports cuDSS and matrix-free PCG. The SFM
optimizer eliminates points with a Schur complement and supports:

| Backend | Reduced system |
|---|---|
| `DenseCholesky` | dense camera system solved with cuSOLVER |
| `Cudss` | sparse camera system with reusable symbolic analysis |
| `Pcg` | implicit Schur operator with block-Jacobi preconditioning |

The SFM default is `DenseCholesky`. The general optimizer defaults to cuDSS.
cuDSS requires `GTSAM_ENABLE_CUDSS` and the separate install described below;
the other backends require only CUDA.

## Installing cuDSS

cuDSS is NVIDIA's direct sparse solver. It is **not** part of the CUDA toolkit
and GTSAM does not bundle it, so `GTSAM_ENABLE_CUDSS=ON` needs it installed
first. It is optional: `GTSAM_ENABLE_CUDSS` defaults to `OFF`, and the dense
Cholesky and PCG backends need nothing beyond CUDA itself.

**GTSAM requires cuDSS 0.8.0 or newer**, which is where `CUDSS_R_64F`,
`cudssReorderingAlg_t`, and `CUDSS_STATUS_IR_FAILED` arrived. An older cuDSS
fails during configuration, naming the version it found. Configuring reports what
was selected:

```
-- GTSAM cuDSS: 0.8.0 (/usr/lib/x86_64-linux-gnu/libcudss/13/libcudss.so)
```

Some distributions still serve 0.7.x, and an active conda or virtual environment
is searched before the system install, so check that line rather than assuming.

Install it from [developer.nvidia.com/cudss](https://developer.nvidia.com/cudss):

```bash
# Debian and Ubuntu, once NVIDIA's CUDA repository is configured
sudo apt-get install libcudss0-cuda-13 libcudss0-dev-cuda-13

# conda
conda install -c conda-forge libcudss-dev

# tarball unpacked anywhere
cmake -S . -B build-cuda -DGTSAM_ENABLE_CUDA=ON -DGTSAM_ENABLE_CUDSS=ON \
  -DCUDSS_ROOT=/opt/nvidia/libcudss
```

`CUDSS_ROOT` is also how to override an install that the search would otherwise
find first. The pip wheels (`nvidia-cudss-cu12`, `nvidia-cudss-cu13`) carry only
the versioned runtime libraries without a development symlink, so they can run
against a prebuilt GTSAM but cannot build one.

Projects consuming an installed GTSAM locate cuDSS the same way through
`GTSAMConfig.cmake`, so `CUDSS_ROOT` applies to them too.

## Independent graphs

Use `gtsam.cuda.optimizeBatch(graphs, initialValues, params)` for independent
LM optimizations with the same graph topology on the current CUDA device.
Each graph uses the same key names and tangent dimensions. Corresponding factor
slots must agree on presence, ordered keys, residual dimension, and whether
the factor can run on a worker thread. Measurements, weights, initial values,
damping, and stopping points can differ. Results and diagnostics follow input order.

The optimizer compiles the first graph's layout and compares the others in one
pass over their variable and factor metadata. A mismatch raises
`std::invalid_argument` (Python `ValueError`) with the input index before any
GPU setup. During CUDA linearization each active factor must return an
unconstrained `JacobianFactor` with the planned rows, keys, and block sizes.
An inactive factor may return a null linearization and leave its reserved rows
zero. A null result from an active factor raises the same error as any other
incompatible linearization, with the graph and factor indices.

cuDSS uses one symbolic analysis per active batch. On cuDSS 0.x the native
call handles at most 15 systems. Shorter calls use the same capacity and return
only the active solutions. Each active system gets its own numerical factorization.

cuDSS 0.8.0 ships a header describing an integer array for the uniform-batch
mask, although its reference manual describes a 64-bit bitmask. In a three-system
CUDA 13 test, the 64-bit form failed at factorization. The array form accepted
`[1, 0, 1]` but the solve overwrote the middle output. GTSAM therefore fills
unused 0.x lanes with a copy of an active matrix and RHS and solves at full
width. On 1.0.0 the same array preserved the excluded output. GTSAM enables
the mask before analysis on 1.x and narrows it for partial groups.
[cuDSS 0.8 mask reference](https://docs.nvidia.com/cuda/cudss/0.8.0/types.html#c.cudssDataParam_t.CUDSS_DATA_UBATCH_MASK)
and [cuDSS 1.0 mask reference](https://docs.nvidia.com/cuda/cudss/1.0.0/types.html#c.cudssDataParam_t.CUDSS_DATA_UBATCH_MASK).

The same group assembles the normal equations for members with a fresh
linearization. A shared table identifies the factors incident on each
Jacobian column. The GPU reads each member's Jacobian and residual and writes
its own Hessian, right-hand side, and damping diagonal into its solve buffers.
A member retrying a step reuses those buffers and applies its own new lambda.
The timing field `normalJtJ` includes the fused right-hand-side and diagonal
work and apportions the group time across the participating linearizations.
Dense Cholesky uses cuSOLVER's batched factorization. Both direct solvers
download the steps and model errors for an active group in one transfer.
Each graph then evaluates its own trial step. Matrix-free PCG shares
indices and block layout across independent CUDA streams and supports up to
16 tangent scalars per variable. The batch reports host plan, device layout,
and cuDSS analysis counts. Per-graph direct-solve times refer to the same
operation for participating graphs. [NVIDIA's cuDSS workaround](https://forums.developer.nvidia.com/t/384903/2)

Run `python timing/cuda_sparse/timeBatchedLM.py --backend Cudss` for the
nine-position odometry comparison. Build `timeCudaBatchedWindowLM` for the
eight-window, 192-scalar benchmark. It accepts `CPU`, `Cudss`, or
`DenseCholesky` and an optional repeat count. Both benchmarks check all
estimates against independent CPU LM.

### Differentiating the optimized paths

Pass the original graphs and their optimized values to `gtsam.BatchedGradients`.
Whether the solutions came from CPU LM or `gtsam.cuda.optimizeBatch`, the
constructor checks the same topology contract. Each solution must contain exactly
the graph's variable keys, including those of inactive factors, with matching
tangent dimensions across the batch. Each variable must occur in a factor that
declares at least one residual row. Every factor slot must agree on presence,
ordered keys, declared residual dimension, and sendability. A mismatch
raises `ValueError` in Python (`std::invalid_argument` in C++) with the input
index before any Bayes tree is built.

Measurements, noise parameters, and factor activity at the solution may differ.
Each active factor must return its declared number of residual rows and one\nJacobian block of the correct width per key. Each graph supplies these\nJacobians at its own optimized values. Its
undamped Gaussian Bayes tree is built on the CPU and queried with the same two
sparse substitutions as `gtsam.Gradients`.

```python
solutions = gtsam.cuda.optimizeBatch(graphs, initials, params).values
gradients = gtsam.BatchedGradients(graphs, solutions)
contributions = gradients.backward(loss_seeds, [calibration_tag], [odometry_noise])
```

Supply one `VectorValues` loss seed per graph. A single pullback per graph
serves all requested parameter tags and noise models. For graph `i`,
`contributions[i].parameters[0]` is the calibration contribution and
`contributions[i].noise[0]` is the sigma contribution for that noise model
instance. An absent contribution is `None`. The caller chooses how to weight
and reduce contributions across graphs. Run
`python timing/cuda_sparse/timeBatchedGradients.py` with a CUDA-enabled Python
build and PyTorch to measure optimization, tree construction, substitutions
and the learned odometry factor callbacks.

## Ordering

Set the inherited optional `Ordering` when using cuDSS. The frontend validates
that every required key appears once, expands key ordering to scalar indices,
and supplies that permutation during symbolic analysis. SFM ordering contains
camera keys because its linear system is the reduced camera system. Ordering is
rejected for dense and PCG backends instead of being silently ignored.

## Lifecycle

Each optimizer creates one solver session. A stable sparse pattern is analyzed
once, while factorization and solve run for each LM damping attempt. PCG keeps
its allocations across attempts and can warm-start until the frontend
invalidates the state. `LinearSolveStats` records analyses, solves, convergence,
iteration counts, transfer costs, and backend timings.

## C++ selection

```cpp
#include <gtsam/nonlinear/cuda/SparseLevenbergMarquardt.h>
#include <gtsam/slam/cuda/SfmLevenbergMarquardt.h>

gtsam::cuda::SparseLevenbergMarquardtParams sparseParams;
sparseParams.linear.backend = gtsam::cuda::LinearSolverType::Pcg;
sparseParams.pcg.relativeTolerance = 1e-6;

gtsam::cuda::SfmLevenbergMarquardtParams sfmParams;
sfmParams.setLinearSolver(gtsam::cuda::LinearSolverType::Cudss);
sfmParams.ordering = cameraOrdering;
```

## Python bindings

CUDA-enabled Python builds expose both optimizers under `gtsam.cuda`. The
namespace is intentionally absent when GTSAM is built without
`GTSAM_ENABLE_CUDA=ON`; see the [Python wrapper README](../python/README.md) for
source-build instructions.

The general optimizer accepts ordinary `gtsam.NonlinearFactorGraph` and
`gtsam.Values` objects as `graph` and `initial`:

```python
import gtsam

cuda = gtsam.cuda

linear = cuda.LinearSolverOptions()
linear.backend = cuda.LinearSolverType.Pcg

pcg = cuda.PcgOptions()
pcg.maxIterations = 250
pcg.relativeTolerance = 1e-6

params = cuda.SparseLevenbergMarquardtParams()
params.linear = linear
params.pcg = pcg
params.fallbackOnUnsupported = False

optimizer = cuda.SparseLevenbergMarquardtOptimizer(graph, initial, params)
values = optimizer.optimize()
diagnostics = optimizer.result()
print(diagnostics.backend, diagnostics.finalError)
```

Setting `fallbackOnUnsupported = False` is useful when execution must stay on
the GPU. The default permits the optimizer to continue with CPU LM when the
runtime or graph is unsupported; `diagnostics.fallbackReason` and
`diagnostics.fallbackDetail` report why. The
[General CUDA LM notebook](../gtsam/nonlinear/doc/SparseLevenbergMarquardtOptimizer.ipynb)
contains a complete runnable graph.

For CUDA SFM, pass a `gtsam.SfmData` as `data`:

```python
params = cuda.SfmLevenbergMarquardtParams.ceresDefaults()
params.setLinearSolver(cuda.LinearSolverType.DenseCholesky)

result = cuda.optimizeSfm(data, params)
print(result.finalError, result.iterations)
values = result.optimizedValues
```

`DenseCholesky` is available to CUDA SFM and independent graph batches.
The single-graph sparse optimizer accepts `Pcg` or `Cudss`. Selecting `Cudss` requires a build with
`GTSAM_ENABLE_CUDSS=ON` and a separate cuDSS installation.

## Build and test

The kernels accumulate into double-precision buffers with `atomicAdd`, so they
require compute capability 6.0 or newer. `GTSAM_ENABLE_CUDA=ON` therefore
defaults `CMAKE_CUDA_ARCHITECTURES` to `native`, which builds only for the GPUs
present in the configuring machine; name the architectures explicitly when
producing binaries for other machines, for example
`-DCMAKE_CUDA_ARCHITECTURES=80;120`. Configuring below 6.0 is a hard error
rather than a compile failure inside the kernels.

A toolkit older than the GPU cannot build for it — CUDA 12.0 rejects
`compute_120` even where the driver supports Blackwell — and CMake by itself
takes whichever `nvcc` comes first on `PATH`. When `CMAKE_CUDA_COMPILER` and
`CUDACXX` are both unset, the configuration therefore tries `CUDAToolkit_ROOT`,
`CUDA_HOME`, `CUDA_PATH`, `/usr/local/cuda`, `PATH`, and the newest
`/usr/local/cuda-*` in turn, and takes the first `nvcc` that compiles for the
requested architectures. Configuring reports the choice:

```
-- GTSAM CUDA compiler: /usr/local/cuda-13.0/bin/nvcc
-- GTSAM CUDA architectures: native
```

A compiler that cannot target the requested architectures fails during
configuration, naming the alternatives that were tried, instead of failing part
way through the build.

A source file is named `.cu` if and only if it contains device code: a
`__global__` or `__device__` function, or a `<<<>>>` launch. Everything else is
`.cpp` and is built by the host compiler, including files that are wall-to-wall
CUDA library calls — `cudss*`, `cusolver*`, `cusparse*`, `cudaMalloc*`, and
`cudaEvent*` are ordinary host functions and need no `nvcc`. Following the rule
keeps files out of the slower compile path; `CudssSpdSolver.cpp` is the clearest
example. Sources are globbed, so renaming a file across the boundary needs no
CMake change.

```bash
cmake -S . -B build-cuda -DGTSAM_ENABLE_CUDA=ON -DGTSAM_ENABLE_CUDSS=ON
cmake --build build-cuda -j6 --target testCudaLinearSolver \
  testCudaSparseJacobian testCudaSparseLevenbergMarquardt testCudaSfm
ctest --test-dir build-cuda --output-on-failure \
  -R 'testCudaLinearSolver|testCudaSparseJacobian|testCudaSparseLevenbergMarquardt|testCudaSfm'
```

The timing executables retain production comparisons and machine-readable
output without embedding benchmark results in the source tree:

```bash
./build-cuda/timing/cuda_sparse/timeCudaSparseLM --help
./build-cuda/timing/sfm_ba/timeCudaSFMBAL --list-configurations
./build-cuda/timing/sfm_ba/timeCudaSFMBAL --cuda-lm \
  --configuration schur-cudss-gtsam --output-format json problem.txt
```
