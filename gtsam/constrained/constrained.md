# Constrained

The `constrained` module in GTSAM provides constrained nonlinear optimization on top of factor graphs.
It includes classes for representing constraints, building constrained problems, and solving them with penalty and augmented Lagrangian methods.

## Core Problem Model

- [`ConstrainedOptProblem`](doc/ConstrainedOptProblem.ipynb): Holds objective costs, equality constraints, and inequality constraints.
- [`ConstrainedOptProblem::AuxiliaryKeyGenerator`](doc/ConstrainedOptProblem.ipynb): Generates keys for auxiliary variables used when transforming inequality constraints.
- [`NonlinearConstraint`](doc/NonlinearConstraint.ipynb): Base class for nonlinear constraints represented as constrained `NoiseModelFactor` objects.
- [`QpProblem`](doc/QpProblem.ipynb): Quadratic programs with affine quadratic costs and linear constraints over direct `Vector` and `Matrix` values, including guidance on sparse versus dense active-set subproblems.
- [QP solver benchmarks](doc/QpBenchmark.md): MPC and captured G1 comparisons against Clarabel, OSQP, and ProxQP, with a downloadable HTML report, graphics, and numerical checks.
- [`LpProblem`](doc/LpProblem.ipynb): Linear programs with linear costs and linear constraints over direct `Vector` and `Matrix` values.

## Equality Constraints

- [`NonlinearEqualityConstraint`](doc/NonlinearEqualityConstraint.ipynb): Base class for constraints of the form `h(x) = 0`.
- [`NonlinearEquality`](doc/NonlinearEquality.ipynb): Pins a variable to a constant value or enforces equality between two variables.
- [`ExpressionEqualityConstraint<T>`](doc/NonlinearEqualityConstraint.ipynb): Equality constraint from an expression and right-hand side.
- [`ZeroCostConstraint`](doc/NonlinearEqualityConstraint.ipynb): Equality constraint that enforces zero residual on a cost factor.
- [`NonlinearEqualityConstraints`](doc/NonlinearEqualityConstraint.ipynb): Container graph for equality constraints.

## Inequality Constraints

- [`NonlinearInequalityConstraint`](doc/NonlinearInequalityConstraint.ipynb): Base class for constraints of the form `g(x) <= 0`.
- [`BoundingConstraint`](https://github.com/borglab/gtsam/blob/develop/gtsam/constrained/BoundingConstraint.h): Base classes for unary and binary scalar bound constraints.
- [`ScalarExpressionInequalityConstraint`](doc/NonlinearInequalityConstraint.ipynb): Scalar expression-based inequality constraint.
- [`NonlinearInequalityConstraints`](doc/NonlinearInequalityConstraint.ipynb): Container graph for inequality constraints.
- [`InequalityPenaltyFunction`](doc/InequalityPenaltyFunction.ipynb): Interface for ramp-like penalty mappings used with inequality constraints.
  Derived classes:
  - [`RampFunction`](doc/InequalityPenaltyFunction.ipynb)
  - [`SmoothRampPoly2`](doc/InequalityPenaltyFunction.ipynb)
  - [`SmoothRampPoly3`](doc/InequalityPenaltyFunction.ipynb)
  - [`SoftPlusFunction`](doc/InequalityPenaltyFunction.ipynb)

## QP and QCQP Problems

- [`QpProblem`](doc/QpProblem.ipynb): Holds affine quadratic costs and linear equality/inequality constraints over vector or matrix variables.
- [`QpCost`](doc/QpProblem.ipynb): Affine quadratic objective term backed by a Hessian factor.
- [`LinearConstraint`](doc/QpProblem.ipynb): Linear constraint represented as equal, less-equal, or greater-equal.
- [`ActiveSetSolver`](doc/QpProblem.ipynb): Active-set QP/LP solver with sparse and dense QP subproblem modes.
- [`QcqpProblem`](doc/QcqpProblem.ipynb): Holds quadratic costs and linear/quadratic constraints over vector or matrix variables.
- [`QpCost`](doc/QcqpProblem.ipynb): Also used for QCQP objectives; `QpCost(keys, Q, columnDim)` creates a pure row-space quadratic cost $\frac{1}{2}\sum_{ij}\operatorname{tr}(X_i^\top Q_{ij}X_j)$ over vectors or matrices $X_i \in \mathbb{R}^{r_i \times d}$.
- [`QuadraticConstraint`](doc/QcqpProblem.ipynb): Scalar quadratic constraint $\operatorname{tr}(X^\top A X) \sim b$, where $\sim$ is equal, less-equal, or greater-equal. For vector variables it may carry a linear term, $x^\top A x + 2a^\top x \sim b$, following Luo et al. (2010); `QuadraticConstraint::FromPqr` accepts the Boyd and Vandenberghe form $\frac{1}{2}x^\top P x + q^\top x + r \sim 0$ (*Convex Optimization*, Eq. (4.35)).
- `QcqpProblem(graph, columnDim, useRedundantConstraints)`: Opt-in conversion hook for supported nonlinear factors that can populate `QpCost` objectives and `QuadraticConstraint` equalities over matrix-valued QCQP variables. With `useRedundantConstraints`, it also adds redundant constraints implied by the manifold constraints, at D=1 the column-orthonormality and cyclic cross-product identities of SO(3) for Rot3 and Pose3: they tighten SDP relaxations, but the QCQP then violates LICQ.
- `insertQcqpValue<T, D>` inserts supported QCQP variable values. `QcqpVariableConstraints::add` lazily generates each variable's equality constraints once per key and collects them in insertion order. Ordinary and redundant variable constraints use separate collectors.
- `extractQcqpValues<T, D>`: Projection of exact-shape D=1 vectors or matrix
  slices back to manifold values. Absolute results from unanchored matrix
  components are gauge-dependent. Extraction is shape-only, so compact D=1 Rot2
  and Vector2 blocks (both 2-by-1) require key-directed recovery when they
  appear in the same `Values` container.
- [`QcqpProblem::certify`](https://github.com/borglab/gtsam/blob/develop/gtsam/constrained/QcqpProblem.h): Checks whether a local solution is a
  global minimum without solving an SDP.

D=1 QCQP vectors carry no homogenizing coordinate. Affine terms are stated
directly: as linear and constant terms of a `QpCost`, as the linear term of a
`QuadraticConstraint`, or as the right-hand side of a `LinearConstraint`. The
lifted SDP adds the constant 1 once per PSD block instead.

The leading factor of `1/2` in row-space `QpCost` construction is intentional:
it follows GTSAM's standard factor-error convention. To represent a QCQP
objective written without the `1/2`, pass twice the row-space `Q` blocks to
`QpCost`.

`QcqpProblem::certify` takes a candidate for an equality-constrained vector
QCQP, such as a Levenberg-Marquardt solution lifted with `insertQcqpValue`. It
checks that the candidate is feasible, that some multipliers $\lambda$ make it a
stationary point of the Lagrangian, and that the Lagrangian's Hessian
$Q + 2\sum_m \lambda_m A_m$ is positive semidefinite. Together these prove that no
feasible point has a lower cost. A failed check is inconclusive, and an SDP
relaxation can then still give the answer. The constraint gradients must be
independent. Those that `QcqpProblem(graph)` creates for Pose2, Rot3 and Pose3
are not, and `certify` reports `RankDeficient` for them. The
`QcqpCertificateFixture` in `tests/testQcqpProblem.cpp` states an independent set
for Pose3, with the first pose fixed. Tighten the error tolerances of
Levenberg-Marquardt first, say to 1e-9, because its defaults can stop before the
gradient passes the stationarity check.

The rotation conversion has two tracks. Rot2 at `D=1` uses the exact minimal
lift $[\cos\theta,\sin\theta]^\top$ and supports a sign-pinning hard prior.
The identities $r_{01}=-r_{10}$ and $r_{11}=r_{00}$ are structural, so its SDP
block has order 3 rather than 5, counting the constant entry. At `D>=N`, Rot2 (`D>=2`) and Rot3
(`D>=3`) use row-Stiefel variables satisfying $XX^\top=I$. Between costs have a
common right-$O(D)$ gauge. Matrix-form priors are intentionally unsupported: a
fixed target $\|X-[M^\top\;0]\|_F^2$ breaks that gauge and cannot be represented
by the Burer--Monteiro Gram matrix alone. A future BM-compatible lowering can
introduce an anchor block and use the invariant cost
$\|X-M^\top X_{\mathrm{anchor}}\|_F^2$. The Stiefel constraints do not enforce
determinant $+1$, so square variables also admit reflections. Unsupported
factors throw from `NonlinearFactor::qcqpFactors`.

## Optimizers

- [`ConstrainedOptimizerParams`](doc/ConstrainedOptimizer.ipynb), [`ConstrainedOptimizerState`](doc/ConstrainedOptimizer.ipynb), [`ConstrainedOptimizer`](doc/ConstrainedOptimizer.ipynb): Shared base interfaces and iteration state for constrained solvers.
- [`PenaltyOptimizerParams`](doc/PenaltyOptimizer.ipynb), [`PenaltyOptimizerState`](doc/PenaltyOptimizer.ipynb), [`PenaltyOptimizer`](doc/PenaltyOptimizer.ipynb): Penalty method solver and its parameters/state.
- [`AugmentedLagrangianSolver`](doc/AugmentedLagrangianSolver.md): Direct Gaussian QP solver sharing the nonlinear optimizer’s ALM engine.
- [`AugmentedLagrangianParams`](doc/AugmentedLagrangianOptimizer.ipynb), [`AugmentedLagrangianState`](doc/AugmentedLagrangianOptimizer.ipynb), [`AugmentedLagrangianOptimizer`](doc/AugmentedLagrangianOptimizer.ipynb): Augmented Lagrangian solver and its parameters/state.
- [`ActiveSetSolver`](doc/QpProblem.ipynb): Active-set solver for [`QpProblem`](doc/QpProblem.ipynb) and [`LpProblem`](doc/LpProblem.ipynb), with sparse and dense QP subproblem modes.

## How the Pieces Fit Together

For a new user, it helps to think in two phases:

1. Build a constrained problem.
2. Run a constrained solver on that problem.

Inequality constraints can use different smooth penalty shapes via
`InequalityPenaltyFunction` (ramp, smooth polynomial ramps, or softplus),
which controls behavior near the active constraint boundary in
`PenaltyOptimizer`. `AugmentedLagrangianOptimizer` instead requires exact PHR
inequality terms and rejects custom smooth penalties so its projected
multiplier update remains mathematically consistent.

Both ALM frontends share one internal engine for penalty and multiplier updates,
LM damping, diagnostics and stopping. `AugmentedLagrangianSolver` accepts native
Gaussian graphs and `VectorValues`; `AugmentedLagrangianOptimizer` supplies
nonlinear function evaluations, Jacobians and manifold retraction. Each call
retains one Gaussian step graph and damped multifrontal workspace, with an
ordering and symbolic structure reused across outer iterations. A standalone
nonlinear `iterate()` call creates its own workspace.

The Gaussian adapter copies objective coefficient storage once, shifts only
RHS/linear terms, and updates augmented constraint coefficients when penalties
or PHR activity change. The nonlinear adapter reuses each original
linearization for its step and stationarity tests. Inactive PHR rows retain
zero Jacobians and their factor slots. Original whitened residuals supply
outer diagnostics and projected multipliers directly. On terminal BCL
convergence, those multipliers agree with the reported stationarity.

`lmParams` supplies damping, ordering, multifrontal settings and iteration
limits. Numerical elimination is repeated for attempted inner solves; numerical
factor reuse is not implemented. Stable model reduction uses gradient/Hessian
products; a trial-gradient check handles roundoff-sized merit differences.
Native ALM convergence does not include an absolute QP gap test. See the
[Gaussian solver guide](doc/AugmentedLagrangianSolver.md) for a small driver,
multiplier units, counters and profiling.

The BCL inner stationarity schedule is bounded below by
`absoluteStationarityTolerance`. This lets feasibility updates continue
without demanding inner accuracy beyond the requested final tolerance.

`timeAugmentedLagrangianPolicies --warmup 3 --repeats 21` benchmarks the policy
examples and sparse inequality chains with 512 and 2,048 variables, reporting
time, iteration counts, success, and final KKT residuals.

### 1) Build the Problem

This stage is about modeling: you separate what you want to minimize
(objective terms) from what must hold (constraints), then combine them into a
single `ConstrainedOptProblem` object that the solvers can consume.

```mermaid
flowchart TB
  User["User-defined model"]
  Costs["Objective terms<br/>NonlinearFactorGraph"]
  Eq["Equality constraints<br/>NonlinearEqualityConstraint(s)<br/>h(x)=0"]
  Ineq["Inequality constraints<br/>NonlinearInequalityConstraint(s)<br/>g(x)<=0"]
  Problem["ConstrainedOptProblem"]

  User --> Costs
  User --> Eq
  User --> Ineq
  Costs --> Problem
  Eq --> Problem
  Ineq --> Problem
```

### 2) Solve the Problem

This stage is algorithmic: pick a constrained solver, form iterative
unconstrained subproblems internally, and solve those subproblems with a
standard nonlinear optimizer until constraint violation and cost are reduced.

```mermaid
flowchart TB
  Problem["ConstrainedOptProblem"]
  Choose{"Choose constrained solver"}
  Penalty["PenaltyOptimizer"]
  AL["AugmentedLagrangianOptimizer"]
  PenFunc["InequalityPenaltyFunction<br/>(ramp / smooth ramp / softplus)"]
  Sub["Iterative unconstrained subproblems"]
  LM["Nonlinear optimizer<br/>(Levenberg-Marquardt by default)"]
  Result["Optimized Values<br/>+ cost and violation metrics"]

  Problem --> Choose
  Choose --> Penalty
  Choose --> AL
  PenFunc --> Penalty
  PenFunc --> AL
  Penalty --> Sub
  AL --> Sub
  Sub --> LM
  LM --> Result
```
