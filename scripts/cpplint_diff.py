#!/usr/bin/env python3
"""Check added C++ lines of a unified diff against cpplint (Google's
reference linter for the C++ style guide,
https://google.github.io/styleguide/cppguide.html) plus a couple of
GTSAM-specific conventions from .github/copilot-instructions.md that no
off-the-shelf tool checks:
  - single-line "/** ... */" comments should be "///" instead
  - every TEST()/TEST_F() needs an immediately preceding "//" comment

All of this is scoped to added lines only, mirroring the existing
clang-tidy-diff.py-based gating in .github/workflows/code-quality.yml, so
this doesn't surface GTSAM's pre-existing style backlog on every PR that
happens to touch an old file. Diff line ranges are taken straight from each
hunk's "@@ ... +start,count @@" header, the same way clang-tidy-diff.py
does it: with the project's "--unified=0" convention (no context lines),
a hunk's range *is* exactly its added lines, so there's no need to also
walk +/-/context markers line by line.
"""

import re
import subprocess
import sys
from pathlib import Path

HUNK_HEADER = re.compile(r"^@@ -\d+(?:,\d+)? \+(?P<start>\d+)(?:,(?P<count>\d+))? @@")
CPPLINT_DIAGNOSTIC = re.compile(
    r"^(?P<file>.+):(?P<line>\d+):\s+(?P<message>.*?)\s+\[(?P<category>[^\]]+)\]\s+\[\d+\]\s*$"
)
SINGLE_LINE_DOXYGEN_COMMENT = re.compile(r"^\s*/\*\*.*\*/\s*$")
TEST_MACRO = re.compile(r"^\s*TEST(_F)?\(")

# Real C++ source suffixes this script checks, excluding .i wrapper files.
CPP_EXTENSIONS = {".cpp", ".cc", ".cxx", ".h", ".hpp"}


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
    return any(start <= line_number <= end for start, end in file_ranges)


def filter_cpp_files(ranges):
    """Return sorted, C++-file paths from ranges that have added lines."""
    return sorted(
        path for path, file_ranges in ranges.items()
        if file_ranges and Path(path).suffix in CPP_EXTENSIONS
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


def check_gtsam_conventions(path, file_ranges):
    """Flag added lines violating the two GTSAM conventions cpplint can't check."""
    try:
        lines = Path(path).read_text(encoding="utf-8", errors="ignore").splitlines()
    except OSError:
        return []

    findings = []
    for start, end in file_ranges:
        for line_number in range(start, min(end, len(lines)) + 1):
            text = lines[line_number - 1]
            if SINGLE_LINE_DOXYGEN_COMMENT.match(text):
                findings.append(
                    f"{path}:{line_number}:  Use /// for a single-line documentation "
                    f"comment instead of /** ... */.  [gtsam/doxygen-single-line] [5]"
                )
            if TEST_MACRO.match(text):
                previous = lines[line_number - 2].strip() if line_number > 1 else ""
                if not previous.startswith("//"):
                    findings.append(
                        f"{path}:{line_number}:  Add a short // comment immediately "
                        f"above TEST() explaining the behavior being verified.  "
                        f"[gtsam/test-comment] [5]"
                    )
    return findings


def main():
    diff_text = sys.stdin.read()
    ranges = parse_added_ranges(diff_text)
    files = filter_cpp_files(ranges)
    if not files:
        print("cpplint-diff: no added C++ lines to check.")
        return 0

    result = subprocess.run(
        ["cpplint", "--linelength=100", *files],
        capture_output=True,
        text=True,
        check=False,
    )
    findings = filter_cpplint_output(result.stdout.splitlines() + result.stderr.splitlines(), ranges)
    for path in files:
        findings.extend(check_gtsam_conventions(path, ranges[path]))

    if findings:
        for finding in findings:
            print(finding)
        print(f"cpplint-diff: {len(findings)} finding(s) on added lines.")
        return 1

    print("cpplint-diff: no findings on added lines.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
