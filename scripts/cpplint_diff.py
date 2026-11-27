#!/usr/bin/env python3
"""Run cpplint (Google's reference linter for the C++ style guide,
https://google.github.io/styleguide/cppguide.html) on only the added lines
of a unified diff, mirroring the existing clang-tidy-diff.py-based gating in
.github/workflows/code-quality.yml so this doesn't surface GTSAM's
pre-existing style backlog on every PR that happens to touch an old file.
"""

import re
import subprocess
import sys

HUNK_HEADER = re.compile(r"^@@ -\d+(?:,\d+)? \+(?P<start>\d+)(?:,(?P<count>\d+))? @@")
CPPLINT_DIAGNOSTIC = re.compile(
    r"^(?P<file>.+):(?P<line>\d+):\s+(?P<message>.*?)\s+\[(?P<category>[^\]]+)\]\s+\[\d+\]\s*$"
)


def parse_added_lines(diff_text):
    """Map each touched file to the set of its added (new-side) line numbers."""
    added = {}
    current_file = None
    new_line = None
    for line in diff_text.splitlines():
        if line.startswith("+++ "):
            path = line[4:].strip()
            current_file = path[2:] if path.startswith("b/") else path
            added.setdefault(current_file, set())
            new_line = None
        elif line.startswith("@@"):
            match = HUNK_HEADER.match(line)
            if match:
                new_line = int(match.group("start"))
        elif current_file is not None and new_line is not None:
            if line.startswith("+") and not line.startswith("+++"):
                added[current_file].add(new_line)
                new_line += 1
            elif line.startswith(" "):
                new_line += 1
            elif line.startswith("-") and not line.startswith("---"):
                pass  # Removed line: doesn't exist on the new side.
    return added


def parse_cpplint_line(line):
    """Return (file, line_number) for one cpplint diagnostic line, else None."""
    match = CPPLINT_DIAGNOSTIC.match(line)
    if not match:
        return None
    return match.group("file"), int(match.group("line"))


def filter_cpplint_output(output_lines, added_lines):
    """Keep only diagnostics whose (file, line) was actually added in the diff."""
    kept = []
    for line in output_lines:
        parsed = parse_cpplint_line(line)
        if parsed is None:
            continue
        path, line_number = parsed
        if line_number in added_lines.get(path, ()):
            kept.append(line)
    return kept


def main():
    diff_text = sys.stdin.read()
    added = parse_added_lines(diff_text)
    files = sorted(path for path, lines in added.items() if lines)
    if not files:
        print("cpplint-diff: no added C++ lines to check.")
        return 0

    result = subprocess.run(
        ["cpplint", "--linelength=100", *files],
        capture_output=True,
        text=True,
        check=False,
    )
    findings = filter_cpplint_output(result.stdout.splitlines() + result.stderr.splitlines(), added)

    if findings:
        for finding in findings:
            print(finding)
        print(f"cpplint-diff: {len(findings)} finding(s) on added lines.")
        return 1

    print("cpplint-diff: no findings on added lines.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
