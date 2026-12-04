# Information for Developers

See [GTSAM architecture](ARCHITECTURE.md) for the module map, extension points,
and [include direction diagram](ARCHITECTURE.md#include-direction-between-modules).

## Opt-in local Clang-Tidy

Pull request CI uses [the repository's Clang-Tidy configuration](.clang-tidy)
to check changed lines in C++ source files listed in the Linux compilation
database. To opt in locally on Linux or macOS, configure a Makefiles or Ninja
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
python -m pip install clang-tidy==23.1.4 pyyaml
```

Run `clang-tidy -p build-tidy path/to/file.cpp` to inspect a translation unit.
`pyyaml` is only needed for `scripts/suggest_code_fixes.py`, which reads
Clang-Tidy's exported fix-its.

`scripts/test_cpp_lint.py` also prints a separate, non-blocking advisory for
`readability-function-cognitive-complexity` and `google-readability-function-size`
-- these are a signal to consider a refactor, not a gate.

## Opt-in local cpplint

Pull request CI also runs [cpplint](https://github.com/cpplint/cpplint), Google's
reference linter for the [C++ Style Guide](https://google.github.io/styleguide/cppguide.html),
configured by [CPPLINT.cfg](CPPLINT.cfg). Unlike Clang-Tidy, it needs no compilation
database -- just the tool itself:

```sh
python3 -m venv cpplint-venv
. cpplint-venv/bin/activate
python -m pip install cpplint==2.0.2
```

Run `cpplint --linelength=100 path/to/file.h` to check a single file.

## Pre-commit check: quality and linting

[scripts/check_code_quality.py](scripts/check_code_quality.py) (our own
GTSAM-specific rules) and [scripts/test_cpp_lint.py](scripts/test_cpp_lint.py)
(Clang-Tidy, cpplint) each run independently and report their own
pass/fail. Both scan the whole codebase by default; `--diff` scopes to
just your changes, computing its own diff against `origin/develop`
(or an explicit `--base <ref>`) -- no piping needed. Stage new files
first so Git includes them in the diff. Once Clang-Tidy and cpplint
are set up as above, run both from the repository root:

```sh
python3 scripts/check_code_quality.py --diff
python3 scripts/test_cpp_lint.py --diff
```

Dropping `--diff` runs the full-repo scan instead, which will surface
a large pre-existing backlog for the linting tools (cpplint, Clang-Tidy)
-- CI and this diff-scoped form are the practical way to run them.

## Seeing suggested fixes

`scripts/suggest_code_fixes.py` shows cpplint's own findings verbatim
(it has no fix-it mechanism of its own); Clang-Tidy's own findings,
with its exported fix-it replacement whenever one exists (e.g.
inserting `explicit`, rewriting a C-style cast, adding missing
braces); and the exact suggested replacement for the handful of
`check_code_quality.py` rules that have an unambiguous, mechanical fix
(swapping `GTSAM_EXPORT`/`GTSAM_UNSTABLE_EXPORT`, the
deprecated-exception rename, the `[[deprecated]]` attribute, and
single-line `/** */` comments). Everything else (module
include-direction, the `TEST()`-comment reminder, and any Clang-Tidy
finding with no fix-it) has no mechanical fix to suggest, so only the
plain message is shown for those. Full-repo scan by default; `--diff`
scopes to your changes, same as the other two scripts:

```sh
python3 scripts/suggest_code_fixes.py --diff
```

## Coding Conventions

* Classes and types use `UpperCamelCase`; methods and functions use `lowerCamelCase`.
* Apart from those naming conventions, we adopt Google C++ style.
* Use meaningful variable names, e.g. `measurement` not `msm`, avoid abbreviations.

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
