#!/usr/bin/env python3
"""Run linting (Clang-Tidy, cpplint) on GTSAM's C++ source. Full-repo
scan by default; --diff compares against origin/develop (or --base
<ref>) and checks only added lines, mirroring check_code_quality.py's
interface.
"""

import subprocess
import sys
from pathlib import Path

import cpplint_diff
from check_code_quality import compute_local_diff

EXCLUDED_PATH_REGEX = r"^(?!.*(?:3rdparty|CppUnitLite)).*\.cpp$"
ADVISORY_CHECKS = "-*,readability-function-cognitive-complexity,google-readability-function-size"


def run_clang_tidy_diff(root, base):
    """Run clang-tidy-diff.py over this branch's changed .cpp lines."""
    diff_text = compute_local_diff(root, base, pathspecs=["**/*.cpp"])
    result = subprocess.run(
        [
            "clang-tidy-diff.py", "-p1", "-path", "build-tidy", "-j", "2", "-quiet",
            "-regex", r".*\.cpp", "-only-check-in-db", "-warnings-as-errors", "*",
        ],
        input=diff_text, text=True, cwd=root,
    )
    return result.returncode


def run_clang_tidy_full_repo(root):
    """Run clang-tidy over every file in the compilation database."""
    result = subprocess.run(
        [
            "run-clang-tidy.py", "-p", "build-tidy", "-quiet",
            "-warnings-as-errors", "*", EXCLUDED_PATH_REGEX,
        ],
        cwd=root,
    )
    return result.returncode


def run_complexity_advisory_diff(root, base):
    """Print complexity/size findings on changed .cpp lines; never fails."""
    diff_text = compute_local_diff(root, base, pathspecs=["**/*.cpp"])
    subprocess.run(
        [
            "clang-tidy-diff.py", "-p1", "-path", "build-tidy", "-j", "2", "-quiet",
            "-regex", r".*\.cpp", "-only-check-in-db", f"-checks={ADVISORY_CHECKS}",
        ],
        input=diff_text, text=True, cwd=root,
    )


def run_complexity_advisory_full_repo(root):
    """Print complexity/size findings over the whole compile database; never fails."""
    subprocess.run(
        ["run-clang-tidy.py", "-p", "build-tidy", "-quiet", f"-checks={ADVISORY_CHECKS}", EXCLUDED_PATH_REGEX],
        cwd=root,
    )


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    root = Path(__file__).resolve().parents[1]
    diff_mode = "--diff" in argv
    base = argv[argv.index("--base") + 1] if "--base" in argv else None

    if diff_mode:
        clang_tidy_status = run_clang_tidy_diff(root, base)
        run_complexity_advisory_diff(root, base)
        cpplint_status = cpplint_diff.main(["--diff"] + (["--base", base] if base else []))
    else:
        clang_tidy_status = run_clang_tidy_full_repo(root)
        run_complexity_advisory_full_repo(root)
        cpplint_status = cpplint_diff.main([])

    print(f"Clang-Tidy: {'PASS' if clang_tidy_status == 0 else 'FAIL'}")
    print(f"cpplint: {'PASS' if cpplint_status == 0 else 'FAIL'}")
    passed = (clang_tidy_status == 0) + (cpplint_status == 0)
    print(f"{passed}/2 checks passed")
    return 0 if passed == 2 else 1


if __name__ == "__main__":
    raise SystemExit(main())
