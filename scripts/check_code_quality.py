#!/usr/bin/env python3
"""Check GTSAM-specific source conventions that can be enforced mechanically."""

from pathlib import Path, PurePosixPath
import posixpath
import re
import subprocess
import sys


SOURCE_SUFFIXES = {".h", ".hpp", ".c", ".cc", ".cpp", ".cxx", ".cu", ".cuh", ".i"}

# Real C++/CUDA source suffixes, excluding .i wrapper-interface files.
CPP_SOURCE_SUFFIXES = {".h", ".hpp", ".c", ".cc", ".cpp", ".cxx", ".cu", ".cuh"}

# Existing wrapper registration of an experimental filter.
UNSTABLE_WRAPPER_INCLUDE = (
    "gtsam/navigation/navigation_geometric.i",
    "gtsam_unstable/geometry/ABCEquivariantFilter.h",
)

# Declaration and regression test of the 4.3 compatibility alias.
DEPRECATED_EXCEPTION_FILES = {
    "gtsam/linear/linearExceptions.h",
    "gtsam/linear/tests/testLinearExceptions.cpp",
}


# Direct includes may target any module reachable through these dependencies.
MODULE_DEPENDENCIES = {
    "base": (),
    "inference": ("base",),
    "geometry": ("inference",),
    "symbolic": ("inference",),
    "discrete": ("inference",),
    "linear": ("symbolic",),
    "nonlinear": ("linear",),
    "hybrid": ("discrete", "geometry", "nonlinear"),
    "basis": ("geometry", "nonlinear"),
    "constrained": ("geometry", "nonlinear"),
    "certifiable": ("constrained",),
    "sam": ("constrained",),
    "slam": ("sam",),
    "sfm": ("slam",),
    "navigation": ("slam",),
    "planning": ("geometry", "nonlinear"),
}

# Existing upward includes. Keep each exception scoped to one file and header.
MODULE_INCLUDE_EXCEPTIONS = {
    # Version-gated 4.3 compatibility paths for the Kruskal header move.
    ("gtsam/base/kruskal-inl.h", "gtsam/inference/kruskal-inl.h"),
    ("gtsam/base/kruskal.h", "gtsam/inference/kruskal.h"),
    ("gtsam/base/numericalDerivative.h", "gtsam/nonlinear/Values.h"),
    ("gtsam/basis/CumulativeSplineTrajectory.h", "gtsam/slam/expressions.h"),
    ("gtsam/discrete/DecisionTreeFactor.cpp", "gtsam/hybrid/HybridValues.h"),
    ("gtsam/discrete/DiscreteConditional.cpp", "gtsam/hybrid/HybridValues.h"),
    ("gtsam/discrete/DiscreteFactor.cpp", "gtsam/hybrid/HybridValues.h"),
    ("gtsam/discrete/TableFactor.cpp", "gtsam/hybrid/HybridValues.h"),
    ("gtsam/geometry/Similarity2.cpp", "gtsam/slam/KarcherMeanFactor-inl.h"),
    ("gtsam/geometry/Similarity3.cpp", "gtsam/slam/KarcherMeanFactor-inl.h"),
    ("gtsam/geometry/triangulation.cpp", "gtsam/nonlinear/LevenbergMarquardtOptimizer.h"),
    ("gtsam/geometry/triangulation.h", "gtsam/nonlinear/NonlinearFactorGraph.h"),
    ("gtsam/geometry/triangulation.h", "gtsam/slam/TriangulationFactor.h"),
    ("gtsam/inference/EliminateableFactorGraph-inst.h", "gtsam/symbolic/IndexedJunctionTree.h"),
    ("gtsam/inference/JunctionTree-inst.h", "gtsam/symbolic/SymbolicConditional.h"),
    ("gtsam/inference/JunctionTree-inst.h", "gtsam/symbolic/SymbolicFactor-inst.h"),
    ("gtsam/inference/graph.h", "gtsam/nonlinear/Values.h"),
    ("gtsam/linear/GaussianConditional.cpp", "gtsam/hybrid/HybridValues.h"),
    ("gtsam/linear/GaussianFactor.cpp", "gtsam/hybrid/HybridValues.h"),
    ("gtsam/nonlinear/NonlinearEquality.h", "gtsam/constrained/NonlinearEquality.h"),
    ("gtsam/nonlinear/NonlinearFactor.cpp", "gtsam/hybrid/HybridValues.h"),
    ("gtsam/nonlinear/NonlinearFactor.h", "gtsam/hybrid/HybridValues.h"),
    ("gtsam/nonlinear/NonlinearMultifrontalSolver.cpp", "gtsam/constrained/NonlinearEqualityConstraint.h"),
    ("gtsam/nonlinear/utilities.h", "gtsam/geometry/Point2.h"),
    ("gtsam/nonlinear/utilities.h", "gtsam/geometry/Point3.h"),
    ("gtsam/nonlinear/utilities.h", "gtsam/geometry/Pose2.h"),
    ("gtsam/nonlinear/utilities.h", "gtsam/geometry/Pose3.h"),
    ("gtsam/nonlinear/utilities.h", "gtsam/geometry/Cal3_S2.h"),
    ("gtsam/nonlinear/utilities.h", "gtsam/geometry/PinholeCamera.h"),
    ("gtsam/nonlinear/utilities.h", "gtsam/slam/ProjectionFactor.h"),
    ("gtsam/slam/EssentialMatrixConstraint.h", "gtsam/sfm/EssentialMatrixConstraint.h"),
    ("gtsam/slam/EssentialMatrixFactor.h", "gtsam/sfm/EssentialMatrixFactor.h"),
}
NON_LIBRARY_DIRS = {"doc", "examples", "tests", "timing", "wrap"}


# Match direct includes, identifiers, comments and literals in lexical order.
# Ignoring comments and literals avoids reporting examples in documentation.
TOKENS = re.compile(
    r'(?P<include>^[ \t]*#[ \t]*include[ \t]*[<"](?P<header>[^>"\n]+)[>"])'
    r'|//[^\n]*'
    r'|(?P<block_comment>/\*[\s\S]*?\*/)'
    r'|R"(?P<delimiter>[^\s()\\]{0,16})\([\s\S]*?\)(?P=delimiter)"'
    r'|"(?:\\[\s\S]|[^"\\])*"'
    r"|(?<!\w)(?:u8|[uUL])?'(?:\\[^\n]|[^'\\\n])*'"
    r'|(?P<identifier>\b(?:GTSAM_UNSTABLE_EXPORT|GTSAM_EXPORT|'
    r'IndeterminantLinearSystemException)\b)'
    r'|(?P<deprecated_attr>\[\[[ \t]*deprecated\b)'
    r'|(?P<test_macro>\bTEST(?:_F)?[ \t]*\()',
    re.MULTILINE,
)

DEPRECATED_MESSAGE = re.compile(r'\[\[\s*deprecated\s*\(\s*"([^"]*)"\s*\)')

HUNK_HEADER = re.compile(r"^@@ -\d+(?:,\d+)? \+(?P<start>\d+)(?:,(?P<count>\d+))? @@")


def parse_added_ranges(diff_text):
    """Map each touched file to its added-line (start, end) ranges."""
    ranges = {}
    current_file = None
    for line in diff_text.splitlines():
        if line.startswith("+++ "):
            path = line[4:].strip()
            current_file = path[2:] if path.startswith("b/") else path
            ranges.setdefault(current_file, [])
        elif line.startswith("@@") and current_file is not None:
            match = HUNK_HEADER.match(line)
            if match and match.group("count") != "0":
                start = int(match.group("start"))
                count = int(match.group("count") or "1")
                ranges[current_file].append((start, start + count - 1))
    return ranges


def line_in_ranges(line_number, file_ranges):
    """Return whether line_number falls in any (start, end) range."""
    return any(start <= line_number <= end for start, end in file_ranges)


CPPLINT_DIAGNOSTIC = re.compile(
    r"^(?P<file>.+):(?P<line>\d+):\s+(?P<message>.*?)\s+\[(?P<category>[^\]]+)\]\s+\[\d+\]\s*$"
)


def parse_cpplint_line(line):
    """Return (file, line_number) for one cpplint diagnostic line, else None."""
    match = CPPLINT_DIAGNOSTIC.match(line)
    if not match:
        return None
    return match.group("file"), int(match.group("line"))


def filter_cpplint_output(output_lines, ranges):
    """Keep only cpplint diagnostics whose (file, line) was actually added."""
    kept = []
    for line in output_lines:
        parsed = parse_cpplint_line(line)
        if parsed is None:
            continue
        path, line_number = parsed
        if line_in_ranges(line_number, ranges.get(path, [])):
            kept.append(line)
    return kept


def filter_cpp_files(ranges):
    """Return sorted, C++-file paths from ranges that have added lines."""
    return sorted(
        path for path, file_ranges in ranges.items()
        if file_ranges and Path(path).suffix in CPP_SOURCE_SUFFIXES
    )


def run_cpplint(ranges):
    """Run cpplint on C++ files with added lines, filtered to those lines."""
    files = filter_cpp_files(ranges)
    if not files:
        return []
    try:
        result = subprocess.run(
            ["cpplint", "--linelength=100", *files],
            capture_output=True,
            text=True,
            check=False,
        )
    except FileNotFoundError:
        return ["cpplint: command not found -- is it installed and on PATH?"]
    return filter_cpplint_output(result.stdout.splitlines() + result.stderr.splitlines(), ranges)


def allowed_dependencies(module):
    """Yield the modules below this module in the dependency graph."""
    for dependency in MODULE_DEPENDENCIES[module]:
        yield dependency
        yield from allowed_dependencies(dependency)


def check_module_include(path, header, module, allowed):
    """Report direct includes outside the library module's dependency graph."""
    target_parts = PurePosixPath(header).parts
    if len(target_parts) < 3 or target_parts[0] != "gtsam":
        return None
    target = target_parts[1]
    if (
        target in MODULE_DEPENDENCIES
        and target != module
        and target not in allowed
        and (path, header) not in MODULE_INCLUDE_EXCEPTIONS
    ):
        return (
            f"Module {module} cannot include {target}. See ARCHITECTURE.md "
            "and place the shared dependency in a lower-level module."
        )
    return None


def check_source(path, source, diff_mode=False, suggest=False):
    """Yield (line number, diagnostic) for each convention violation.
    diff_mode also enables rules with too large a pre-existing backlog
    to run unconditionally over the whole repo. suggest appends a
    concrete fix to the subset of rules that have one."""
    parts = PurePosixPath(path).parts
    stable = path.startswith("gtsam/")
    module = parts[1] if stable and len(parts) >= 3 else None
    check_modules = (
        module in MODULE_DEPENDENCIES
        and not NON_LIBRARY_DIRS.intersection(parts[2:-1])
        and not path.endswith(".i")
    )
    allowed = set(allowed_dependencies(module)) if check_modules else set()
    lines = source.split("\n")
    for token in TOKENS.finditer(source):
        header = token.group("header")
        identifier = token.group("identifier")
        deprecated_attr = token.group("deprecated_attr")
        block_comment = token.group("block_comment")
        test_macro = token.group("test_macro")
        message = None
        if header and stable and not suggest:
            include = posixpath.normpath(header)
            if not include.startswith(("gtsam/", "gtsam_unstable/")):
                include = posixpath.normpath(posixpath.join(posixpath.dirname(path), header))
            if (
                include.startswith("gtsam_unstable/")
                and (path, include) != UNSTABLE_WRAPPER_INCLUDE
            ):
                message = (
                    "Stable code cannot include gtsam_unstable. Move reusable "
                    "functionality into gtsam or keep the caller experimental."
                )
            elif check_modules and "tests" in PurePosixPath(include).parts:
                message = (
                    "Library code cannot include tests/ headers. Only tests "
                    "and timing benchmarks may reuse headers under tests/."
                )
            elif check_modules:
                message = check_module_include(path, include, module, allowed)
        elif identifier == "GTSAM_UNSTABLE_EXPORT" and stable:
            message = "Use GTSAM_EXPORT for symbols owned by the stable library."
            if suggest:
                message += "\n  Suggested: GTSAM_EXPORT"
        elif identifier == "GTSAM_EXPORT" and not stable:
            message = "Use GTSAM_UNSTABLE_EXPORT for symbols owned by the unstable library."
            if suggest:
                message += "\n  Suggested: GTSAM_UNSTABLE_EXPORT"
        elif (
            identifier == "IndeterminantLinearSystemException"
            and path not in DEPRECATED_EXCEPTION_FILES
        ):
            message = "Use IndeterminateSystemException (the supported spelling)."
            if suggest:
                message += "\n  Suggested: IndeterminateSystemException"
        elif deprecated_attr and PurePosixPath(path).suffix in CPP_SOURCE_SUFFIXES:
            message = (
                "Use GTSAM's versioned deprecation mechanism instead of a "
                "standalone [[deprecated]] attribute: wrap the declaration, "
                "definition, and any tests in "
                "#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43 with a "
                "/// @deprecated comment naming the replacement."
            )
            if suggest:
                attr_message = DEPRECATED_MESSAGE.match(source, token.start())
                replacement = attr_message.group(1) if attr_message else "<name the replacement>"
                message += f"\n  Suggested: /// @deprecated {replacement}"
        elif (
            diff_mode
            and block_comment
            and block_comment.startswith("/**")
            and "\n" not in block_comment
            and PurePosixPath(path).suffix in CPP_SOURCE_SUFFIXES
        ):
            message = "Use /// for a single-line documentation comment instead of /** ... */."
            if suggest:
                content = block_comment[3:-2].strip()
                suggested = f"/// {content}" if content else "///"
                message += f"\n  - {block_comment}\n  + {suggested}"
        elif (
            diff_mode
            and test_macro
            and not suggest
            and PurePosixPath(path).suffix in CPP_SOURCE_SUFFIXES
        ):
            line_index = source.count("\n", 0, token.start())
            previous_line = lines[line_index - 1].strip() if line_index > 0 else ""
            if not previous_line.startswith("//"):
                message = (
                    "Add a short // comment immediately above TEST() "
                    "explaining the behavior being verified."
                )

        if message:
            yield source.count("\n", 0, token.start()) + 1, message


def main(argv=None):
    """Full-repo scan by default; --diff reads a unified diff from stdin
    and reports only violations on its added lines. --suggest (with
    --diff) appends a concrete fix to rules that have one; see
    scripts/correct_cpp_lint.sh for a self-contained way to run it."""
    argv = sys.argv[1:] if argv is None else argv
    root = Path(__file__).resolve().parents[1]
    diff_mode = "--diff" in argv
    suggest = "--suggest" in argv

    if diff_mode:
        if sys.stdin.isatty():
            print(
                "--diff reads a unified diff from stdin, e.g.:\n"
                "  git diff ... | python3 scripts/check_code_quality.py --diff\n"
                "No diff was piped in (stdin is a terminal), so there's nothing "
                "to read. For a self-contained local check, run "
                "scripts/correct_cpp_lint.sh instead.",
                file=sys.stderr,
            )
            return 2
        ranges = parse_added_ranges(sys.stdin.read())
        paths = sorted(path for path, file_ranges in ranges.items() if file_ranges)
    else:
        ranges = None
        paths = subprocess.check_output(
            ["git", "ls-files", "-z", "--", "gtsam", "gtsam_unstable"], cwd=root
        ).decode().split("\0")

    count = 0
    checked = 0
    for path in paths:
        if (
            not path
            or path.startswith("gtsam/3rdparty/")
            or PurePosixPath(path).suffix not in SOURCE_SUFFIXES
            or not (root / path).is_file()
        ):
            continue
        checked += 1
        file_ranges = ranges.get(path) if ranges is not None else None
        source = (root / path).read_text(encoding="utf-8")
        for line, message in check_source(path, source, diff_mode=diff_mode, suggest=suggest):
            if file_ranges is not None and not line_in_ranges(line, file_ranges):
                continue
            print(f"{path}:{line}: {message}")
            count += 1

    if diff_mode and not suggest:
        for finding in run_cpplint(ranges):
            print(finding)
            count += 1

    print(f"Checked {checked} file(s).")
    if count:
        print(f"Found {count} GTSAM code quality violation(s).")
        return 1
    print("GTSAM code quality checks passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
