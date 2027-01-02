# GTSAM repository guidance

GTSAM is a C++17 library for factor graphs and sensor fusion, with Python and
MATLAB wrappers. Follow the existing code near your change and keep changes
focused.

Consult [ARCHITECTURE.md](../ARCHITECTURE.md) before adding functionality to
identify existing abstractions and appropriate extension points. Run
`python3 scripts/check_code_quality.py` for the automated source conventions.

Before pushing C++ changes, run the
[changed-line Clang-Tidy check](../DEVELOP.md#opt-in-local-clang-tidy)
after the final edits and formatting. CI treats warnings as errors.
For a quick check of one file, use `clang-tidy -p build-tidy path/to/file.cpp`
after generating the compilation database as described in the linked setup.

* Match the CI `clang-tidy` version pinned in `.github/workflows/code-quality.yml`
  (installed via `pip install clang-tidy==23.1.4` in a venv) rather than an
  older system or Homebrew LLVM, since newer releases catch additional patterns
  (for example, `bugprone-float-loop-counter` on multiplicative float loops).
* Run `clang-tidy-diff.py` on the full diff from the merge base with the PR's
  target branch. If the PR targets another branch, replace `origin/develop`
  in the linked command with that branch's remote-tracking ref.
* Account for Linux `libstdc++` vs. macOS `libc++` differences: CI runs on
  Ubuntu with GCC `libstdc++`, where `bugprone-throwing-static-initialization`
  flags namespace-scope dynamic containers (such as `const KeyVector` or
  `std::vector` with initializer lists) even when macOS `libc++` stays silent.
  Prefer small factory functions or `constexpr` data over namespace-scope
  containers, use integer loop counters rather than floating-point induction
  variables, and prefer plain functions over namespace-scope lambdas captured by
  reference.

When fixing additional build problems discovered during a task, establish the
concrete failure and explain why each fix is necessary. Keep independently
useful API or infrastructure redesigns in separate PRs.

## Public C++ APIs

* Document public functions at their declarations in API headers. Use `///`
  for single-line Doxygen comments and `/** ... */` for multiline comments.
  For simple APIs, omit redundant tags when the prose is clear.
* For public constructors with input assumptions, use a multiline Doxygen
  block for each overload. Explain what the constructor builds, document
  each argument with `@param`, and state assumptions such as units, frames,
  ordering, size, and valid ranges where relevant. Use `@throws` for errors
  the constructor checks. Distinguish those checks from assumptions the
  caller must satisfy.
* Use ordinary `//` or `/* ... */` comments for implementation details and
  throughout tests, examples, and timing benchmarks, including helper headers.
  Leave unrelated legacy Doxygen comments in place. Run
  `python3 scripts/check_code_quality.py --diff --style` to check new comments.
  See [C++ comments and test dividers](../DEVELOP.md#c-comments-and-test-dividers).
* Use meaningful variable names, for example `measurement` rather than `msm`;
  avoid abbreviations.
* On Windows, externally accessible library APIs must be explicitly exported.
  When adding or modifying public classes or functions, review and follow
  [`Using-GTSAM-EXPORT.md`](../Using-GTSAM-EXPORT.md), including its template
  specialization and header-only rules.

### Deprecating C++ APIs and wrapper bindings

* Use GTSAM's versioned deprecation mechanism rather than adding a standalone
  `[[deprecated]]` attribute. For APIs deprecated since GTSAM 4.3, wrap their
  declarations, definitions, and any tests in
  `#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43`.
* Add a Doxygen `@deprecated` comment that names the supported replacement or
  migration path.
* Verify the normal configuration with deprecated APIs disabled. When changing
  compatibility code itself, also verify a build with the corresponding
  `GTSAM_ALLOW_DEPRECATED_SINCE_*` option enabled.
* Once the wheels for a release have shipped, remove APIs deprecated in that
  release from the shared Python and MATLAB `.i` files on `develop`. Keep the
  version guards in C++ only. Do not add CMake conditionals or generate
  interface files solely to preserve deprecated bindings.

### Moving functionality between directories

* When relocating functionality between directories, move every associated
  `.h` and `.cpp` file with `git mv`. This applies both to promotions from
  `gtsam_unstable/` to `gtsam/` and to moves between directories within
  `gtsam/`; do not copy the implementation to its destination while modifying
  the original headers in place.
* When an old include path must remain available for backward compatibility,
  first move the original header to its canonical destination with `git mv`,
  then add a new forwarding header at the old path. Keep forwarding headers
  minimal: document the replacement, apply the appropriate versioned
  deprecation guard, and include the canonical header.
* Update build manifests, internal includes, tests, wrappers, and documentation
  to use the canonical destination. The old path should remain only as the
  compatibility surface.
* When moving classes, also move their corresponding notebooks from the old
  `doc/` directory to the destination's `doc/` directory with `git mv`. Update
  the relevant documentation indices so they list and link to the notebooks at
  their canonical locations. Review path-dependent links inside each moved
  notebook as well: in particular, update its "Open in Colab" button and links
  to source files when their targets changed.
* Review export directives whenever a move changes the library that owns the
  functionality. Use the destination library's export macro consistently on
  public declarations and any exported definitions; for example, replace
  `GTSAM_UNSTABLE_EXPORT` with `GTSAM_EXPORT` when promoting functionality from
  `gtsam_unstable/` into `gtsam/`. Follow
  [`Using-GTSAM-EXPORT.md`](../Using-GTSAM-EXPORT.md) for the applicable
  platform and template rules.

## Copyright notices

Add missing notices only to GTSAM C++ files and notebooks you create or edit.
Standalone Markdown files need no notice. Preserve existing attribution and
leave third-party and generated files alone.

* **C++ headers and sources**, including tests, start with the copyright and
  license block from [GPSFactor.h](../gtsam/gnss/GPSFactor.h), before
  the file documentation or `#pragma once`.
* In new public C++ API headers, put a multiline Doxygen block immediately
  below the copyright block and before `#pragma once` or the include guard.
  Include `@file` with the filename, `@brief` with the file's purpose, and
  `@author` for the authors.
* In new implementation files, tests, examples, and benchmarks, use an
  ordinary `//` or `/* ... */` file comment in the same position, before
  includes. Give the filename, purpose, and authors in plain text. Preserve
  existing author credits when adding a co-author.
* **Notebooks** use a copyright Markdown cell tagged `remove-cell` immediately
  after the opening cell. See the [notebook preamble](#notebooks).

## C++ style

* Classes and types are `UpperCamelCase`; methods and functions are
  `lowerCamelCase`.
* Public fields in structs use plain names without a trailing underscore.
* Apart from those naming conventions, follow Google C++ style.
* Prefer concise, elegant examples. Use the fewest helpers needed and favor
  direct construction and small local functors or lambdas over adapter
  functions.
* When reviewing changes, flag overly complex or long functions and recommend
  breaking them into smaller functions.

### Eigen Fixed-Size and Dynamic Storage

Use fixed-size types such as `Matrix3`, `Matrix23`, and `Vector6` when
dimensions are known at compile time, especially for `OptionalJacobian`
outputs. Fixed-size types store their coefficients inline and avoid unnecessary
dynamic allocation and fixed/dynamic conversions.

Use `Matrix` and `Vector` when dimensions are determined at runtime or when an
existing API explicitly requires a dynamic type.

When assigning to a fixed-size Jacobian, prefer writing directly to it or using
a fixed-size temporary:

```cpp
if (H) {
  *H = Matrix3{{1.0, 0.0, 0.0},
               {0.0, 1.0, 0.0},
               {0.0, 0.0, 1.0}};
}
```

Use flat initializer lists for vectors and nested initializer lists for
matrices:

```cpp
Vector3 vector{1.0, 2.0, 3.0};
Matrix23 matrix{{1.0, 2.0, 3.0},
                {4.0, 5.0, 6.0}};
```

## Wrappers and vendored code

* When a C++ function is exposed in a wrapper `.i` file, parameter names must
  match exactly between the header declaration and the `.i` declaration.
  Update both whenever a wrapped parameter name changes.
* For templated classes and factors in wrappers, prefer the normal `.i`
  template mechanism over one handwritten wrapper class per instantiation.
  Let the wrapper generate names such as `AttitudeFactorRot3` from
  `template<...> class AttitudeFactor`.
* Do not add or retain C++ `using` or `typedef` aliases solely to manufacture
  wrapper names. Keep aliases only when they are useful in the C++ API.
* The top-level `wrap/` directory is a git subtree of `borglab/wrap`, not a
  submodule. Make wrapper-generator contributions in `borglab/wrap`, then sync
  them into GTSAM with `./update_wrap.sh [branch-or-tag]`, which defaults to
  `master`. Run the sync on a feature branch because it creates GTSAM commits,
  typically a squash followed by a merge commit. Do not edit `wrap/` directly
  for changes that belong upstream.
* Do not edit files under `gtsam/3rdparty/`. These are vendored third-party
  libraries, including Eigen; direct changes make upstream updates difficult.

### Shared Python and MATLAB interfaces

* Keep declarations for the same C++ API in shared `.i` files.
  When an optional dependency controls availability, have both wrappers
  include the same interface conditionally. Use language-specific files
  only for genuinely language-specific APIs, such as MATLAB callbacks.
* Before adding container bindings, inspect existing precedents such as
  KeyVector, Point2Vector, and FixedLagSmootherKeyTimestampMap. Check the
  Python ignore list and compatibility aliases as well as the `.i` files.
  Shared declarations may produce MATLAB proxy classes while Python
  uses native lists and dictionaries.
* Before proposing a wrapper-generator change, demonstrate why existing
  interface declarations and configuration cannot express the required
  binding. Distinguish missing functionality from a preferred conversion
  or naming convention. Keep broader generator improvements separate.
* Validate wrapper changes through actual calls in both languages.
  Successful generation or compilation alone does not establish that
  arguments, returned containers, or object lifetimes work. Exercise
  parameter maps, container access, repeated retrieval, and 64-bit keys
  where relevant. Check optional-dependency configurations too.
* When an investigation reveals a simpler supported approach, remove
  the superseded scaffolding and rewrite the PR description around the
  final implementation.

### Choosing an interface file for wrappers

Place new wrapper declarations in the shared `.i` file for their logical
API group. Add methods, constructors, and overloads to the existing wrapped
class declaration in its current file. For new classes and free functions,
use the following split; inspect declarations rather than `#include` lines,
since sibling files also include headers for dependencies.

* `gtsam/slam/slam.i`: between factors, planar and ordinary projection
  factors, and general SFM factors (`BetweenFactor`, `PlanarProjectionFactor`,
  `GenericProjectionFactor`, `GeneralSFMFactor`, and `GeneralSFMFactor2`).
* `gtsam/slam/slam_smart_projection.i`: smart projection factors, their
  parameters and base classes, and the linear-factor specializations they
  return (`SmartFactorBase`, `SmartProjectionParams`, `SmartProjectionFactor`,
  `SmartProjectionPoseFactor`, `SmartProjectionRigFactor`,
  `RegularHessianFactor`, and `JacobianFactorQ`).
* `gtsam/slam/slam_synchronization.i`: Lie-group synchronization, averaging,
  and initialization (`FastSync`, `KarcherMeanFactor`, Frobenius factors,
  `WahbaFactor`, `RelativeTranslationFactor`, `InitializePose3`, and `lago`);
  dataset I/O; and the smaller SLAM factors already grouped here (stereo,
  reference-frame, rotation, oriented-plane, pose translation/rotation priors,
  known-landmark, and triangulation factors). Extend each family here.
* `gtsam/nonlinear/nonlinear.i`: core nonlinear factor and graph APIs,
  marginals, linear-container factors, batch optimizers and their parameters,
  and incremental optimization (`ISAM2` and `NonlinearISAM`).
* `gtsam/nonlinear/nonlinear_continuous_time.i`: continuous-time
  Gaussian-process APIs (`StateData`, `WnoaMotionFactor`, `WnoaInterpFactor`,
  and `WnoaFactorGraph`, together with its `ExpressionFactorGraph` base);
  prior factors (`PriorFactor`, `ExtendedPriorFactor`, and
  `ConcentratedGaussian`), `VectorNormFactor`, fixed-lag smoothers and their
  supporting types, and `ExtendedKalmanFilter`.
* `gtsam/nonlinear/values.i`: `Values` and its typed accessors.
  `gtsam/nonlinear/custom.i`: `CustomFactor`.
* `gtsam/navigation/navigation.i`: navigation state and IMU bias,
  preintegration and IMU/AHRS factors, clock dynamics, attitude, barometric,
  constant velocity and magnetic factors, and navigation scenarios.
* `gtsam/gnss/gnss.i.in`: GPS factors, raw GNSS factors, measurement models,
  constellation and satellite simulation. Python wraps hybrid ambiguity
  resolution in `gtsam/gnss/gnss_ambiguity.i` and MATLAB uses
  `matlab/ambiguity_graph.i` for MAP resolution.
* `gtsam/navigation/navigation_geometric.i`: manifold, Lie-group, invariant,
  and equivariant filters (`ManifoldEKF`, `LieGroupEKF`, `LeftLinearEKF`,
  `InvariantEKF`, and `AbcEquivariantFilter`), specialized IMU EKFs
  (`NavStateImuEKF` and `Gal3ImuEKF`), and legged estimators and their contact
  measurements and parameters, including the legged fixed-lag smoothers.

For APIs outside these groups, follow the existing shared `.i` file for that
subsystem. Keep related classes and functions together and use descriptive
topic names when a new logical group needs its own interface file. Keep each
file's required includes with its declarations, and preserve registration
order in `python/CMakeLists.txt` and `matlab/CMakeLists.txt`: a wrapped base
class belongs in the same file as its derived classes or in an earlier file.

## Tests

* Run validation relevant to the files changed.
* Run C++ tests from `build/` with `make -j6 testXXX.run`, replacing `testXXX`
  with the relevant test target.
* For Python commands in the standard local development environment, use the
  `py312` conda environment. Run wrapper tests with
  `cmake --build build --target python-test` or
  `cmake --build build --target python-test-unstable`, as appropriate.
* Documentation-only changes do not require unrelated C++ tests, but should
  still pass applicable documentation checks and `git diff --check`.

## Debugging indeterminate linear systems

* Use the correctly spelled `IndeterminateSystemException`. The former
  `IndeterminantLinearSystemException` name is available only through the
  GTSAM 4.3 deprecation machinery.
* Treat `nearbyVariable()` as the key where elimination detected the problem,
  not necessarily its source; the reported key depends on graph structure and
  elimination ordering. When the eigenvalue check below throws, the key is
  the variable with the largest share of the weak direction it found.
* A small normalized pivot can trigger the exception even on full-rank
  systems. Local Cholesky checks use the diagonal entering each elimination
  step. Batch Gauss-Newton, Dogleg, and Levenberg-Marquardt (LM) also check
  their sequential and multifrontal factors against the original system
  diagonal, including any applied damping. The batch fixed-lag smoother
  checks its damped system too. iSAM2 checks newly eliminated frontals
  against original rows unless an orphan boundary and disabled linear
  factor caching leave only local information. Sequential and multifrontal
  solves in batch Gauss-Newton, Dogleg, and LM also estimate the smallest
  eigenvalue of each connected component of the system scaled to a unit
  diagonal, and throw when the estimate is below 1e-15 with Cholesky, or below
  the squared QR pivot tolerance with QR.
  Normalization removes diagonal changes of variable units, but pivot sizes
  still depend on elimination order. With widely varying weights, roundoff
  can also make a singular graph pass the pivot checks. The eigenvalue check
  catches some of these graphs but not all: the estimate is an upper bound,
  it runs only when the pivots or the diagonal suggest a weak direction, and
  it skips components with hard constraints. Check the Jacobian for
  unconstrained motions when a missing prior or gauge is suspected.
* LM retries indeterminate solves with increased damping. When damping is
  exhausted, it throws if no step was accepted yet and otherwise returns the
  last accepted estimate. Enable termination verbosity to distinguish the
  latter case from an ordinary rejected step.
* Preserve the failing nonlinear graph, values, and ordering. Linearize at
  those values, request the Jacobian with an explicit ordering, and inspect its
  singular spectrum and null space. Prefer Jacobian rank analysis over a
  determinant or Hessian rank analysis because forming the Hessian squares the
  condition number.
* Check for missing gauge constraints, unused or accidental keys, disconnected
  components, degenerate geometry or motion, lost observability after
  marginalization, inconsistent units or noise scales, and negative curvature
  introduced by custom Hessian factors.
* Use a temporary, physically meaningful prior to test an observability
  hypothesis, then recompute rank. If the intended prior fixes a gauge exactly,
  prefer a hard constraint such as `noiseModel::Constrained::All(dimension)`;
  it expresses that intent without choosing an arbitrary extreme finite weight.
  Do not present damping or a dense solve as a fix unless the model itself
  becomes observable and well conditioned.
* See `gtsam/linear/doc/IndeterminateSystemException.ipynb` for a runnable
  Python example and a full diagnostic checklist.

## C++ test organization

* For C++ tests of a class, use `test<ClassName>.cpp` and
  `TEST(ClassName, Behavior)` with the actual class name. Add cases to the
  existing file when one exists. For example, put
  `TEST(Constraint, Cardinalities)` in `testConstraint.cpp`.
* Avoid one large anonymous namespace collecting every helper at the top of a
  test file. Prefer small, named fixture-style namespaces containing both the
  helpers and tests that use them.
* Put a short `//` comment immediately above every `TEST()` and `TEST_F()`
  explaining the behavior being verified. A divider alone does not qualify.
* Decorative dividers such as `/*********/` and `/* ******* */` are allowed
  everywhere. When grouping tests in a fixture namespace, prefer dividers
  immediately before and after the namespace.

  ```cpp
  /* ************************************************************************* */
  namespace my_fixture {

  // Verifies the expected behavior.
  TEST(Suite, Case) {}

  }  // namespace my_fixture
  /* ************************************************************************* */
  ```

## Documentation and reports

* Always prefer Plotly for charts and data visualizations, including reports,
  documentation pages, notebooks, and examples, so readers can inspect values
  and interact with the figures.
* Always load Plotly JavaScript from its version-pinned CDN in HTML reports,
  documentation pages, and standalone downloads. Do not embed or vendor the
  Plotly runtime. State that interactive charts require an internet connection.

* Write for a robotics audience, without assuming expertise in GTSAM internals
  or optimization solvers. Explain library-specific concepts, solver choices,
  and numerical metrics when they are needed to interpret an example or result.
* Lead each paragraph with a concrete topic sentence stating its main point.
  Develop that point with the relevant explanation or evidence.
* Use factual, descriptive headings. Avoid slogans, promotional language, and
  conversational headings such as "Meet the datasets."
* State what a comparison measures and how to interpret it before presenting
  implementation details. Keep detailed numerical settings and provenance
  available without making them prerequisites for understanding the results.

## Notebooks

Notebooks in `*/doc/*.ipynb` and `*/examples/*.ipynb` should use this preamble:

1. Title, Colab badge, and introductory Overview Markdown cell.
2. Copyright Markdown cell tagged `remove-cell`.
3. Colab installation code cell tagged `remove-cell`.
4. A dedicated imports-only code cell tagged `hide-input`, with metadata
   `class: gtsam-imports` and `jupyter.source_hidden: true`. The MyST site
   labels this collapsed cell **Imports**. Keep setup and usage code in the
   following cells.

Use the existing `remove-cell` metadata convention so documentation builds and
Colab behavior stay consistent.

* **User guides (`gtsam/*/doc/*.ipynb`):** Keep user-guide notebooks concise and
  focused on API concepts, short runnable usage examples, and links to the C++
  source files (`*.h`, `*.cpp`) and companion example notebooks. Move lengthy
  visualizations, experiments, and timing benchmarks into
  `python/gtsam/examples/<module>/`.
* **Examples (`python/gtsam/examples/*/*.ipynb`):** Put full end-to-end
  demonstrations, visual walkthroughs, and performance benchmarks here, and
  ensure new example subdirectories are registered in `myst.yml`.
* **Plotting cells:** Keep plot construction in separate code cells tagged
  `hide-input`, with metadata `class: gtsam-plot-code` and
  `jupyter.source_hidden: true`. MyST labels the collapsed cell **Plot code**.
  Keep the computations that produce the results visible in preceding cells.
* **MyST outputs and metadata hygiene:** Execute notebooks before committing and
  preserve cell outputs so the MyST documentation site renders them cleanly.
  Strip volatile cell and notebook metadata (such as execution timestamps,
  transient widget/editor fields, and unstable cell IDs, while keeping semantic
  `tags` like `remove-cell` and standard `kernelspec`/`language_info`) to
  minimize repository diff churn.

Always prefer Plotly for graphs and other notebook visualizations so figures
are interactive.
