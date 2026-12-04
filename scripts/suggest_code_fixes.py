#!/usr/bin/env python3
"""Show cpplint's own findings, Clang-Tidy's own findings (with its
fix-it replacement when one exists), plus suggested fixes for the
subset of GTSAM rules that have one. Full-repo scan by default; --diff
compares against origin/develop (or --base <ref>) and scopes to added
lines, mirroring check_code_quality.py's interface.
"""

import subprocess
import sys
import tempfile
from pathlib import Path

import yaml

import cpplint_diff
from check_code_quality import EXCLUDED_PATH_REGEX, compute_local_diff
from check_code_quality import main as check_code_quality_main


def apply_replacements(text, replacements):
    """Apply Clang-Tidy Replacements (Offset/Length/ReplacementText),
    last to first so earlier offsets stay valid."""
    for replacement in sorted(replacements, key=lambda r: r["Offset"], reverse=True):
        start = replacement["Offset"]
        end = start + replacement["Length"]
        text = text[:start] + replacement["ReplacementText"] + text[end:]
    return text


def render_fix(source, replacements):
    """Return the (before, after) text spanning every line a
    diagnostic's replacements touch."""
    starts = [r["Offset"] for r in replacements]
    ends = [r["Offset"] + r["Length"] for r in replacements]
    line_start = source.rfind("\n", 0, min(starts)) + 1
    line_end = source.find("\n", max(ends))
    if line_end == -1:
        line_end = len(source)
    before = source[line_start:line_end]
    shifted = [{**r, "Offset": r["Offset"] - line_start} for r in replacements]
    return before, apply_replacements(before, shifted)


def print_clang_tidy_fixes(root, fixes_dir):
    """Print each exported diagnostic, with a before/after fix when
    Clang-Tidy has one. Returns whether any diagnostic was printed."""
    found = False
    for yaml_path in sorted(Path(fixes_dir).glob("*.yaml")):
        data = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
        for diagnostic in data.get("Diagnostics", []):
            message = diagnostic["DiagnosticMessage"]
            file_path = message.get("FilePath")
            if not file_path:
                continue
            try:
                rel_path = Path(file_path).resolve().relative_to(root).as_posix()
            except ValueError:
                continue
            source = (root / rel_path).read_text(encoding="utf-8")
            line = source.count("\n", 0, message["FileOffset"]) + 1
            print(f"{rel_path}:{line}: {diagnostic['DiagnosticName']}: {message['Message']}")
            replacements = message.get("Replacements") or []
            if replacements:
                before, after = render_fix(source, replacements)
                for old_line in before.splitlines():
                    print(f"  - {old_line}")
                for new_line in after.splitlines():
                    print(f"  + {new_line}")
            found = True
    return found


def run_clang_tidy_fixes_diff(root, base):
    """Run clang-tidy-diff.py with -export-fixes over changed .cpp lines."""
    diff_text = compute_local_diff(root, base, pathspecs=["**/*.cpp"])
    if not diff_text.strip():
        return 0
    with tempfile.TemporaryDirectory() as fixes_dir:
        subprocess.run(
            [
                "clang-tidy-diff.py", "-p1", "-path", "build-tidy", "-j", "2", "-quiet",
                "-regex", r".*\.cpp", "-only-check-in-db", "-export-fixes", fixes_dir,
            ],
            input=diff_text, text=True, cwd=root, capture_output=True,
        )
        return 1 if print_clang_tidy_fixes(root, fixes_dir) else 0


def run_clang_tidy_fixes_full_repo(root):
    """Run run-clang-tidy.py with -export-fixes over the compile database."""
    with tempfile.TemporaryDirectory() as fixes_dir:
        subprocess.run(
            ["run-clang-tidy.py", "-p", "build-tidy", "-quiet", "-export-fixes", fixes_dir, EXCLUDED_PATH_REGEX],
            cwd=root, capture_output=True,
        )
        return 1 if print_clang_tidy_fixes(root, fixes_dir) else 0


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    root = Path(__file__).resolve().parents[1]
    diff_mode = "--diff" in argv
    base = argv[argv.index("--base") + 1] if "--base" in argv else None
    base_args = ["--base", base] if base else []
    diff_args = (["--diff"] if diff_mode else []) + base_args

    cpplint_status = cpplint_diff.main(diff_args)
    if diff_mode:
        clang_tidy_status = run_clang_tidy_fixes_diff(root, base)
    else:
        clang_tidy_status = run_clang_tidy_fixes_full_repo(root)
    quality_status = check_code_quality_main(diff_args + ["--suggest"])
    return 1 if (cpplint_status or clang_tidy_status or quality_status) else 0


if __name__ == "__main__":
    raise SystemExit(main())
