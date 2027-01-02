# Base

The base module provides fundamental data structures, utilities, and mathematical operations that form the foundation of GTSAM. Here are the key header files:

## Core Mathematical Concepts

Utilities to define group, manifold, and Lie group classes, as well as concept checks for them.

- [Manifold.h](Manifold.h) - Defines the concept for differentiable manifolds with retract/local operations. See [Manifold](doc/Manifold.md) docs.
- [Lie.h](Lie.h) - Implements the Lie group concept combining group operations with manifold structure. See [LieGroup](doc/LieGroup.md) docs.
- [MatrixLieGroup.h](MatrixLieGroup.h) - Base class for matrix Lie groups (SO(n), SE(n), SL(n), etc.) with Hat/Vee operators. See [MatrixLieGroup](doc/MatrixLieGroup.md) docs.

And, less common:

- [Group.h](Group.h) - Defines the group concept with identity, inverse, and composition operations. See [Group](doc/Group.md) docs.
- [VectorSpace.h](VectorSpace.h) - Defines the vector space concept. See [VectorSpace](doc/VectorSpace.md) docs.
- [lieProxies.h](lieProxies.h) - Proxy functions for testing

## Constructed Lie Groups

These templates build larger Lie groups from existing group types while preserving GTSAM's traits, tangent-vector ordering, and optional-Jacobian conventions:

- [ProductLieGroup.h](ProductLieGroup.h) constructs independent direct products `G × H`. See the [ProductLieGroup guide](doc/ProductLieGroup.md) for its componentwise operations, adjoints, and dynamic-dimension behavior.
- [SemidirectLieGroup.h](SemidirectLieGroup.h) constructs action-coupled products `G ⋉ H`. See the [SemidirectLieGroup guide](doc/SemidirectLieGroup.md) for action requirements, matrix-function kernels, and coupled Jacobians.
- [TangentLieGroup.h](TangentLieGroup.h) constructs the tangent group `TG = G ⋉ 𝔤`, where `G` acts on its algebra through the adjoint action. See the [TangentLieGroup guide](doc/TangentLieGroup.md) for its structured Jacobians, recursive use, and optimized SO(3) specialization.

## Linear Algebra
Linear algebra operations optimized for robotics applications. `Vector` and `Matrix` are essentially typedefs and wrappers for Eigen:
- [Vector.h](Vector.h) - Vector operations and mathematical functions
- [Matrix.h](Matrix.h) - Essential matrix operations and linear algebra utilities built on Eigen
- [cholesky.h](cholesky.h) - Cholesky decomposition algorithms for solving linear systems

These are used in Jacobian and Hessian factors:
- [VerticalBlockMatrix.h](VerticalBlockMatrix.h) - Specialized block matrix structure for efficient sparse operations
- [SymmetricBlockMatrix.h](SymmetricBlockMatrix.h) - Symmetric block matrix implementation for optimization problems

## Jacobians
- [numericalDerivative.h](numericalDerivative.h) - Numerical differentiation utilities for automatic derivative computation
- [OptionalJacobian.h](OptionalJacobian.h) - Optional Jacobian computation wrapper for optimization efficiency

## Container and Data Structures
- High-performance container types (FastSet, FastMap, etc.) optimized for GTSAM (unclear whether still relevant for recent c++ compilers)
- [DSFMap.h](DSFMap.h) - Disjoint Set Forest implementation using maps for union-find operations
- [DSFVector.h](DSFVector.h) - Disjoint Set Forest implementation using vectors for better performance
- [ForestTraversal.h](ForestTraversal.h) - Top-down and bottom-up forest traversal helpers, with optional TBB acceleration
- [ConcurrentMap.h](ConcurrentMap.h) - Thread-safe concurrent map implementation

## Debugging and Development Tools
- [debug.h](debug.h) - Debugging utilities, assertion macros, and conditional compilation flags
- [timing.h](timing.h) - Performance timing and profiling utilities for benchmarking
- [TestableAssertions.h](TestableAssertions.h) - Assertion macros for unit testing with tolerance checking
- [chartTesting.h](chartTesting.h) - Utilities for testing manifold chart operations

## Sampling and Statistics
- [WeightedSampler.h](WeightedSampler.h) - Weighted random sampling utilities for Monte Carlo methods
- [Sampler.h](../linear/Sampler.h) - Sampling from a noise model (in `gtsam/linear`)

## Graph Algorithms
- [BTree.h](../../gtsam_unstable/base/BTree.h) - Purely functional binary tree (in `gtsam_unstable/base`)

## Type System and Traits
- [types.h](types.h) - Common type definitions, aliases, and forward declarations
- [concepts.h](concepts.h) - C++ concept definitions for type checking and constraints
- [Testable.h](Testable.h) - Base class and concept for objects that can be tested for equality

## Serialization Support
- [serialization.h](serialization.h) - Convenience functions for serializing data structures via boost.serialization
- [std_optional_serialization.h](std_optional_serialization.h) - Serialization support for std::optional types
- [textSerialization.h](textSerialization.h) - The text functions of serialization.h only, which compile faster

## Memory Management and Performance
- [utilities.h](utilities.h) - General utility functions, memory management helpers, and common operations
- [FastDefaultAllocator.h](FastDefaultAllocator.h) - Custom allocator for improved performance in critical paths
- [Value.h](Value.h) - Type-erased value wrapper for heterogeneous containers

## Template Metaprogramming
- [treeTraversal-inst.h](treeTraversal-inst.h) - Template instantiations for tree traversal algorithms
- [concepts.h](concepts.h) - SFINAE utilities and type trait helpers
