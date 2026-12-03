#!/usr/bin/env python3
"""Run cpplint (Google's reference linter for the C++ style guide,
https://google.github.io/styleguide/cppguide.html) on only the added lines
of a unified diff, mirroring the clang-tidy-diff.py-based gating in
.github/workflows/code-quality.yml.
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


def main():
    diff_text = sys.stdin.read()
    ranges = parse_added_ranges(diff_text)
    files = filter_cpp_files(ranges)
    if not files:
        print("cpplint-diff: no added C++ lines to check.")
        return 0

    findings = filter_cpplint_output(run_cpplint(files), ranges)

    if findings:
        for finding in findings:
            print(finding)
        print(f"cpplint-diff: {len(findings)} finding(s) on added lines.")
        return 1

    print("cpplint-diff: no findings on added lines.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
