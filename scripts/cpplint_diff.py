#!/usr/bin/env python3
"""Run cpplint (Google's reference linter for the C++ style guide,
https://google.github.io/styleguide/cppguide.html) on GTSAM's C++ source.
Full-repo scan by default; --diff checks only lines added vs a unified
diff read from stdin, mirroring check_code_quality.py's interface.
"""

import re
import subprocess
import sys
from pathlib import Path

from check_code_quality import CPP_SOURCE_SUFFIXES, line_in_ranges, parse_added_ranges

CPPLINT_DIAGNOSTIC = re.compile(
    r"^(?P<file>.+):(?P<line>\d+):\s+(?P<message>.*?)\s+\[(?P<category>[^\]]+)\]\s+\[\d+\]\s*$"
)


def filter_cpp_files(ranges):
    """Return sorted, C++-file paths from ranges that have added lines."""
    return sorted(
        path for path, file_ranges in ranges.items()
        if file_ranges and Path(path).suffix in CPP_SOURCE_SUFFIXES
    )


def list_repo_cpp_files(root):
    """List every real C++ file under gtsam/gtsam_unstable, excluding 3rdparty."""
    all_files = subprocess.check_output(
        ["git", "ls-files", "-z", "--", "gtsam", "gtsam_unstable"], cwd=root
    ).decode().split("\0")
    return sorted(
        f for f in all_files
        if f and not f.startswith("gtsam/3rdparty/") and Path(f).suffix in CPP_SOURCE_SUFFIXES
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


def run_cpplint(files):
    """Run cpplint on the given files, returning its raw output lines."""
    try:
        result = subprocess.run(
            ["cpplint", "--linelength=100", *files],
            capture_output=True,
            text=True,
            check=False,
        )
    except FileNotFoundError:
        return ["cpplint: command not found -- is it installed and on PATH?"]
    return result.stdout.splitlines() + result.stderr.splitlines()


def main(argv=None):
    """Full-repo scan by default; --diff reads a unified diff from stdin
    and reports only findings on its added lines."""
    argv = sys.argv[1:] if argv is None else argv
    root = Path(__file__).resolve().parents[1]
    diff_mode = "--diff" in argv

    if diff_mode:
        if sys.stdin.isatty():
            print(
                "--diff reads a unified diff from stdin, e.g.:\n"
                "  git diff ... | python3 scripts/cpplint_diff.py --diff\n"
                "No diff was piped in (stdin is a terminal), so there's "
                "nothing to read.",
                file=sys.stderr,
            )
            return 2
        ranges = parse_added_ranges(sys.stdin.read())
        files = filter_cpp_files(ranges)
    else:
        ranges = None
        files = list_repo_cpp_files(root)

    if not files:
        print("Checked 0 file(s).")
        print("cpplint checks passed.")
        return 0

    output = run_cpplint(files)
    if ranges is not None:
        findings = filter_cpplint_output(output, ranges)
    else:
        findings = [line for line in output if parse_cpplint_line(line) is not None]

    print(f"Checked {len(files)} file(s).")
    if findings:
        for finding in findings:
            print(finding)
        print(f"Found {len(findings)} cpplint finding(s).")
        return 1
    print("cpplint checks passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
