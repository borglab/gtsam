#!/usr/bin/env python3
"""Show cpplint's own findings, plus suggested fixes for the subset of
GTSAM rules that have one. Full-repo scan by default; --diff compares
against origin/develop (or --base <ref>) and scopes to added lines,
mirroring check_code_quality.py's interface.
"""

import sys

import cpplint_diff
from check_code_quality import main as check_code_quality_main


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    diff_mode = "--diff" in argv
    base = argv[argv.index("--base") + 1] if "--base" in argv else None
    base_args = ["--base", base] if base else []
    diff_args = (["--diff"] if diff_mode else []) + base_args

    cpplint_status = cpplint_diff.main(diff_args)
    quality_status = check_code_quality_main(diff_args + ["--suggest"])
    return 1 if (cpplint_status or quality_status) else 0


if __name__ == "__main__":
    raise SystemExit(main())
