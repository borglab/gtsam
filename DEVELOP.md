# Information for Developers

See [GTSAM architecture](ARCHITECTURE.md) for the module map, extension points,
and [include direction diagram](ARCHITECTURE.md#include-direction-between-modules).

## Opt-in local Clang-Tidy

Pull request CI uses [the repository's Clang-Tidy configuration](.clang-tidy)
to check changed lines in C++ source files listed in the Linux compilation
database. The narrowing check ignores conversions between types of equal
width, such as `size_t` and `Eigen::Index` on 64-bit platforms. Check the
value range when converting between signed and unsigned types.

C++ tests, examples, and benchmarks under `timing/` and `gtsam_unstable/timing/`
can use `using namespace` and initialize data at namespace scope. Their
directories inherit the repository checks and disable
`google-build-using-namespace` and `bugprone-throwing-static-initialization`. Copy the
[shared settings](examples/.clang-tidy) into new C++ test, example, or benchmark
directories unless they already inherit these exceptions.

To opt in locally on Linux or macOS, configure a Makefiles or Ninja
build with `-DCMAKE_EXPORT_COMPILE_COMMANDS=ON` and put Clang-Tidy on your `PATH`.
The following setup uses the CI tool version and CMake feature options.

```sh
cmake -S . -B build-tidy -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DGTSAM_BUILD_TESTS=ON -DGTSAM_BUILD_EXAMPLES_ALWAYS=ON \
  -DGTSAM_BUILD_UNSTABLE=ON -DGTSAM_WITH_TBB=OFF \
  -DGTSAM_USE_BOOST_FEATURES=OFF -DGTSAM_ENABLE_BOOST_SERIALIZATION=OFF \
  -DGTSAM_ALLOW_DEPRECATED_SINCE_V43=OFF
python3 -m venv build-tidy/venv
. build-tidy/venv/bin/activate
python -m pip install clang-tidy==23.1.4
```

Run `clang-tidy -p build-tidy path/to/file.cpp` to inspect a translation unit.
For a one-off check, run the following command from the repository root.
It checks changed lines in tracked C++ sources against the merge base with
`origin/develop`. Stage new files first so Git includes them in the diff.

```bash
set -o pipefail
git diff --merge-base origin/develop --no-ext-diff --no-color --unified=0 \
  --diff-filter=AMR -- ':(glob)**/*.cpp' \
  ':(exclude)gtsam/3rdparty' ':(exclude)wrap' ':(exclude)CppUnitLite' |
  clang-tidy-diff.py -p1 -path build-tidy -j 2 -quiet \
    -regex '.*\.cpp' -only-check-in-db -warnings-as-errors '*'
```

To run the same checks automatically on every commit instead, install the
repository's pre-commit hook, which runs this on staged changes (and skips
without blocking the commit if the above setup isn't present):

```sh
git config core.hooksPath scripts/hooks
```

## Coding Conventions

* Classes and types use `UpperCamelCase`; methods and functions use `lowerCamelCase`.
* Apart from those naming conventions, we adopt Google C++ style.
* Use meaningful variable names, e.g. `measurement` not `msm`, avoid abbreviations.

### C++ comments and test dividers

Document an API where readers find its declaration in a header. Use `///`
for one line and `/** ... */` for a multiline description. Use ordinary
`//` or `/* ... */` comments for implementation details, tests, examples,
and timing benchmarks, including their helper headers.

Decorative dividers such as `/*********/` and `/* ******* */` are allowed
everywhere. A divider separates sections. Each `TEST()` or `TEST_F()` still
needs a short `//` explanation immediately above it.

```cpp
/****************************************************************************/
// Pruning retains the two most likely assignments.
TEST(DiscreteFactor, Prune) {
  // ...
}
```

Run `python3 scripts/check_code_quality.py --diff --style` to check a change
against `origin/develop`. The checker looks at added or edited comment
openers and at tests whose declaration or preceding line changed. Leave
unrelated legacy comments in place, including existing `@file` blocks.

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

### Header-Wrapper Parameter Name Matching

If you add a C++ function to a `.i` file to expose it to the wrapper, you must ensure that the parameter names match exactly between the declaration in the header file and the declaration in the `.i`. Similarly, if you change any parameter names in a wrapped function in a header file, or change any parameter names in a `.i` file, you must change the corresponding function in the other file to reflect those changes. 

This includes inherited functions wrapped in `.i` files. If `Pose2` inherits `logmap` from `LieGroup` (in `Lie.h`) and wraps `logmap`, `Pose2.logmap` in the `.i` needs to have the same parameter names as the function definition in `Lie.h`. 

> [!IMPORTANT]
> The Doxygen documentation from the C++ will not carry over into the Python docstring if the parameter names do not match exactly!

If you encounter any functions that do not meet this criterion, please submit a PR to make them match.

## Wrapper Maintenance: How to fix C++ GTSAM functions not showing up in Python

The GTSAM Python wrapper is created using the [wrap](https://github.com/borglab/wrap) library ([docs](https://github.com/borglab/wrap/blob/master/DOCS.md)). The following brief guide is intended to help users extend the GTSAM wrapper themselves if necessary.

The Python wrapper for a class is defined in the `*.i` interface file present in the same directory as the class. For example, the wrapper for `gtsam/geometry/Pose3.h` is defined in `gtsam/geometry/geometry.i`; for `gtsam/navigation/ImuFactor.h`, it's `gtsam/navigation/navigation.i`, etc. With that knowledge and following these steps, you can manipulate your local clone of GTSAM and rebuild the Python package with your custom extended bindings.

1. Follow steps to clone, build, and install GTSAM with Python bindings on your OS, to be sure that you can do so before changing the source code. See [INSTALL.md](INSTALL.md) and the [Python README.md](python/README.md).
2. Identify which folder your problem class is in and the corresponding interface file.
3. Edit the interface file to include your desired functions from C++. Largely, this consists of simply copying the function signature into the appropriate class of the `.i`, but you also must make sure that everything is explicitly referenced (e.g. with `gtsam::`, `Eigen::`). In some cases, such as with Vectors or Jacobians, you may have to change a return type or argument type. In such situations, let the similar code in the `.i` be your guide. Commonly, `VectorN` can be changed to `gtsam::Vector`.
4. Rebuild GTSAM with Python bindings and reinstall the Python package.
5. At this point, your function should be available after `import gtsam`.

### Possible remaining issues

- If the C++ library compiled before the interface change but generated wrapper code does not, first check the new declaration for missing namespaces, semicolons, and unsupported types. Also verify that CMake selected the intended Python interpreter and that stale generated output is not being reused. See the [wrap docs](https://github.com/borglab/wrap/blob/master/DOCS.md) for syntax guidelines.
- If the new function won't show up in Python, make sure you have properly reinstalled the Python package. You might need to `pip uninstall` before reinstalling. On Windows, you might need to recopy the `.pyd` files and then rebuild as mentioned in the Windows installation instructions.

## Windows

Windows shared-library builds require public symbols with out-of-line definitions
to use the export macro for the library that owns them. Use `GTSAM_EXPORT` for
the stable `gtsam` library and `GTSAM_UNSTABLE_EXPORT` for `gtsam_unstable`.

For example:

```cpp
class GTSAM_EXPORT MyClass { ... };
GTSAM_EXPORT ReturnType myFunction();

class GTSAM_UNSTABLE_EXPORT MyUnstableClass { ... };
```

Header-only and template code has additional rules. See
[Using-GTSAM-EXPORT.md](Using-GTSAM-EXPORT.md) before adding an export macro.
