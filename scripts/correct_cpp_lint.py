#!/usr/bin/env python3
"""Show cpplint's own findings, plus suggested fixes for the subset of
GTSAM rules that have one, on this branch's C++ changes vs
origin/develop, or an explicit --base <ref>.
"""

import sys

import cpplint_diff
from check_code_quality import main as check_code_quality_main


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    base = argv[argv.index("--base") + 1] if "--base" in argv else None
    base_args = ["--base", base] if base else []

    cpplint_status = cpplint_diff.main(["--diff"] + base_args)
    quality_status = check_code_quality_main(["--diff", "--suggest"] + base_args)
    return 1 if (cpplint_status or quality_status) else 0


if __name__ == "__main__":
    raise SystemExit(main())
