#!/usr/bin/env python3
"""Check GTSAM-specific source conventions that can be enforced mechanically."""

from pathlib import Path, PurePosixPath
import posixpath
import re
import subprocess
import sys


HEADER_SUFFIXES = {".h", ".hpp", ".cuh"}
CPP_SOURCE_SUFFIXES = HEADER_SUFFIXES | {".c", ".cc", ".cpp", ".cxx", ".cu"}
SOURCE_SUFFIXES = CPP_SOURCE_SUFFIXES | {".i"}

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
    "navigation": ("slam", "basis"),
    "gnss": ("navigation", "hybrid"),
    "planning": ("geometry", "nonlinear"),
}

# Existing upward includes. Keep each exception scoped to one file and header.
MODULE_INCLUDE_EXCEPTIONS = {
    # Version-gated 4.3 compatibility paths for GNSS headers.
    ("gtsam/navigation/CarrierPhaseFactor.h", "gtsam/gnss/CarrierPhaseFactor.h"),
    ("gtsam/navigation/DopplerFactor.h", "gtsam/gnss/DopplerFactor.h"),
    ("gtsam/navigation/GnssCommon.h", "gtsam/gnss/GnssCommon.h"),
    ("gtsam/navigation/GPSFactor.h", "gtsam/gnss/GPSFactor.h"),
    ("gtsam/navigation/PseudorangeFactor.h", "gtsam/gnss/PseudorangeFactor.h"),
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
    r'|(?P<comment>//[^\n]*|/\*[\s\S]*?\*/)'
    r'|R"(?P<delimiter>[^\s()\\]{0,16})\([\s\S]*?\)(?P=delimiter)"'
    r'|"(?:\\[\s\S]|[^"\\])*"'
    r"|(?<!\w)(?:u8|[uUL])?'(?:\\[^\n]|[^'\\\n])*'"
    r'|(?P<identifier>\b(?:GTSAM_UNSTABLE_EXPORT|GTSAM_EXPORT|'
    r'IndeterminantLinearSystemException)\b)'
    r'|(?P<deprecated_attr>\[\[[ \t]*deprecated\b)'
    r'|(?P<test_macro>\bTEST(?:_F)?[ \t]*\()',
    re.MULTILINE,
)

DOC_COMMENT_MESSAGE = (
    "Use /// for single-line API documentation and /** ... */ for multiline API documentation."
)
ORDINARY_COMMENT_MESSAGE = (
    "Use // or /* ... */ here. Reserve Doxygen comments for API headers."
)

TEST_COMMENT_MESSAGE = (
    "Add a short // comment immediately above TEST() or TEST_F() "
    "explaining the behavior being verified."
)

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


def parse_deletion_candidate_lines(diff_text):
    """Map each touched file to the first surviving line after each
    pure-deletion hunk, for the TEST()-comment check only: a deleted
    comment leaves the TEST() line itself unchanged, so it never shows
    up as an added line."""
    candidates = {}
    current_file = None
    for line in diff_text.splitlines():
        if line.startswith("+++ "):
            path = line[4:].strip()
            current_file = path[2:] if path.startswith("b/") else path
        elif line.startswith("@@") and current_file is not None:
            match = HUNK_HEADER.match(line)
            if match and match.group("count") == "0":
                candidates.setdefault(current_file, set()).add(int(match.group("start")) + 1)
    return candidates


def line_in_ranges(line_number, file_ranges):
    """Return whether line_number falls in any (start, end) range."""
    return any(start <= line_number <= end for start, end in file_ranges)


def compute_local_diff(root, base=None, pathspecs=None):
    """Return a unified diff of C++ changes vs base, or the merge base
    with origin/develop when base is None."""
    base_args = [base] if base else ["--merge-base", "origin/develop"]
    pathspecs = pathspecs or [f"**/*{suffix}" for suffix in sorted(CPP_SOURCE_SUFFIXES)]
    cmd = [
        "git", "diff", *base_args, "--no-ext-diff", "--no-color", "--unified=0",
        "--diff-filter=AMR", "--", *[f":(glob){spec}" for spec in pathspecs],
        ":(exclude)gtsam/3rdparty", ":(exclude)wrap", ":(exclude)CppUnitLite",
    ]
    return subprocess.run(cmd, cwd=root, capture_output=True, text=True, check=True).stdout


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


def check_comment(comment, api_header):
    """Check documentation syntax, leaving ordinary comments and dividers alone."""
    if not comment.startswith(("///", "//!", "/**", "/*!")):
        return None
    if re.fullmatch(r"[/\s*=_~#-]+", comment):
        return None
    if not api_header:
        return ORDINARY_COMMENT_MESSAGE
    if comment.startswith(("//!", "/*!")) or (
        comment.startswith("/**") and "\n" not in comment
    ):
        return DOC_COMMENT_MESSAGE
    return None


def check_source(path, source, style=False):
    """Yield (line number, diagnostic) for each convention violation.
    Style checks are opt-in so existing comments can be updated incrementally."""
    source_path = PurePosixPath(path)
    parts = source_path.parts
    check_style = style and source_path.suffix in CPP_SOURCE_SUFFIXES
    api_header = (
        source_path.suffix in HEADER_SUFFIXES
        and not NON_LIBRARY_DIRS.intersection(parts[:-1])
    )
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
        comment = token.group("comment")
        test_macro = token.group("test_macro")
        message = None
        if header and stable:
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
        elif identifier == "GTSAM_EXPORT" and not stable:
            message = "Use GTSAM_UNSTABLE_EXPORT for symbols owned by the unstable library."
        elif (
            identifier == "IndeterminantLinearSystemException"
            and path not in DEPRECATED_EXCEPTION_FILES
        ):
            message = "Use IndeterminateSystemException (the supported spelling)."
        elif deprecated_attr and source_path.suffix in CPP_SOURCE_SUFFIXES:
            message = (
                "Use GTSAM's versioned deprecation mechanism instead of a "
                "standalone [[deprecated]] attribute: wrap the declaration, "
                "definition, and any tests in "
                "#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43 with a "
                "/// @deprecated comment naming the replacement."
            )
        elif check_style and comment:
            message = check_comment(comment, api_header)
        elif check_style and test_macro:
            line_index = source.count("\n", 0, token.start())
            previous_line = lines[line_index - 1].strip() if line_index > 0 else ""
            if not re.match(r"//(?![/!])", previous_line) or not any(
                char.isalnum() for char in previous_line
            ):
                message = TEST_COMMENT_MESSAGE

        if message:
            yield source.count("\n", 0, token.start()) + 1, message


def main(argv=None):
    """Full-repo scan by default; --diff compares against origin/develop
    (or --base <ref>) and limits the core rules to each changed file's
    full content, not just its added lines. --style opts into comment
    checks. Under --diff, check new comment openers and affected tests."""
    argv = sys.argv[1:] if argv is None else argv
    root = Path(__file__).resolve().parents[1]
    diff_mode = "--diff" in argv
    style = "--style" in argv
    base = argv[argv.index("--base") + 1] if "--base" in argv else None

    if diff_mode:
        diff_text = compute_local_diff(root, base)
        ranges = parse_added_ranges(diff_text)
        deletion_candidates = parse_deletion_candidate_lines(diff_text)
        paths = sorted(
            path for path in set(ranges) | set(deletion_candidates)
            if ranges.get(path) or path in deletion_candidates
        )
    else:
        ranges = None
        deletion_candidates = {}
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
        path_deletion_candidates = deletion_candidates.get(path, set())
        source = (root / path).read_text(encoding="utf-8")
        for line, message in check_source(path, source, style=style):
            if diff_mode:
                changed = ranges.get(path, [])
                if message in (DOC_COMMENT_MESSAGE, ORDINARY_COMMENT_MESSAGE):
                    if not line_in_ranges(line, changed):
                        continue
                elif message == TEST_COMMENT_MESSAGE:
                    if not (
                        line_in_ranges(line, changed)
                        or line_in_ranges(line - 1, changed)
                        or line in path_deletion_candidates
                    ):
                        continue
            print(f"{path}:{line}: {message}")
            count += 1

    print(f"Checked {checked} file(s).")
    if count:
        print(f"Found {count} GTSAM code quality violation(s).")
        return 1
    print("GTSAM code quality checks passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
