#!/usr/bin/env python3
"""Run linting (Clang-Tidy, cpplint) on this branch's changed C++ lines
vs origin/develop, or an explicit --base <ref>.
"""

import subprocess
import sys
from pathlib import Path

import cpplint_diff
from check_code_quality import compute_local_diff


def run_clang_tidy(root, base):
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


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    root = Path(__file__).resolve().parents[1]
    base = argv[argv.index("--base") + 1] if "--base" in argv else None

    clang_tidy_status = run_clang_tidy(root, base)
    cpplint_argv = ["--diff"] + (["--base", base] if base else [])
    cpplint_status = cpplint_diff.main(cpplint_argv)

    print(f"Clang-Tidy: {'PASS' if clang_tidy_status == 0 else 'FAIL'}")
    print(f"cpplint: {'PASS' if cpplint_status == 0 else 'FAIL'}")
    passed = (clang_tidy_status == 0) + (cpplint_status == 0)
    print(f"{passed}/2 checks passed")
    return 0 if passed == 2 else 1


if __name__ == "__main__":
    raise SystemExit(main())
