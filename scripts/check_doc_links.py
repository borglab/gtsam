#!/usr/bin/env python3
"""Check that links to files inside the repository resolve.

Scans the tracked Markdown files and the Markdown cells of the tracked notebooks
for

* relative links, e.g. ``[Group](doc/Group.md)``, and
* links to this repository on GitHub or Colab, e.g.
  ``https://github.com/borglab/gtsam/blob/develop/doc/math.pdf``.

Paths are compared with the list of tracked files, so a link that only works on
a case-insensitive file system (``iSAM2.ipynb`` for ``ISAM2.ipynb``) is reported.
External links, anchors and links inside code are ignored.

It also reports an "Open in Colab" badge that opens a different notebook than the
one it is in, which is usually a copy-and-paste slip. Both the HTML form and the
Markdown form of the badge are checked.

The script can be run from any directory inside the repository.
"""

import argparse
import json
import posixpath
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# Third-party code carries its own documentation.
SKIPPED_PREFIXES = ("gtsam/3rdparty/",)

INLINE_LINK = re.compile(r"\]\(\s*<?([^)\s>]+)>?(?:\s+(?:\"[^\"]*\"|'[^']*'))?\s*\)")
GITHUB_LINK = re.compile(
    r"(?:github\.com/borglab/gtsam/(?:blob|tree)|"
    r"colab\.research\.google\.com/github/borglab/gtsam/blob)/"
    r"(?:develop|master|main)/([^\s)\"'#>\]\\]+)"
)
COLAB_BADGE_LINK = re.compile(
    r"colab\.research\.google\.com/github/borglab/gtsam/blob/[^/]+/([^\s)\"'#>\]\\]+)"
    r"[^>]*>\s*<img[^>]*colab-badge"
)
# The Markdown form is [![Open in Colab](.../colab-badge.svg)](<colab url>).
MARKDOWN_COLAB_BADGE = re.compile(
    r"\[!\[[^\]]*\]\([^)]*colab-badge\.svg\)\]\(\s*"
    r"https://colab\.research\.google\.com/github/borglab/gtsam/"
    r"blob/[^/]+/([^\s)#?]+)"
)
FENCED_CODE = re.compile(
    r"^[ \t]*(```|~~~)[^\n]*\n.*?^[ \t]*\1[ \t]*$", re.MULTILINE | re.DOTALL
)
INLINE_CODE = re.compile(r"`[^`\n]*`")
EXTERNAL = re.compile(r"^(?:[a-zA-Z][a-zA-Z0-9+.-]*:|#|\{|\$)")


def blank_code(text):
    """Replace code with spaces, keeping line numbers intact."""
    def blank(match):
        return re.sub(r"[^\n]", " ", match.group(0))

    return INLINE_CODE.sub(blank, FENCED_CODE.sub(blank, text))


def broken_links(source, text, files, directories):
    """Yield (line, target) for each link in text that does not resolve."""
    text = blank_code(text)
    base = posixpath.dirname(source)
    for match in INLINE_LINK.finditer(text):
        target = match.group(1)
        if EXTERNAL.match(target):
            continue
        target = target.split("#")[0].split("?")[0]
        if not target:
            continue
        if target.startswith("/"):
            path = posixpath.normpath(target[1:])
        else:
            path = posixpath.normpath(posixpath.join(base, target))
        if path not in files and path not in directories:
            yield text.count("\n", 0, match.start()) + 1, match.group(1)
    for match in GITHUB_LINK.finditer(text):
        path = match.group(1).partition("?")[0].rstrip(".,;:").rstrip("/")
        if path not in files and path not in directories:
            yield text.count("\n", 0, match.start()) + 1, match.group(0)


def foreign_colab_badges(notebook, text):
    """Yield the target of each Colab badge in text that is not this notebook."""
    text = blank_code(text)
    for pattern in (COLAB_BADGE_LINK, MARKDOWN_COLAB_BADGE):
        for match in pattern.finditer(text):
            target = match.group(1).partition("?")[0]
            if target != notebook:
                yield target


def markdown_texts(path, content):
    """Yield (label, text) for the Markdown parts of a .md or .ipynb file."""
    if path.endswith(".md"):
        yield path, content
        return
    try:
        notebook = json.loads(content)
    except ValueError:
        yield path + " (invalid JSON)", None
        return
    for index, cell in enumerate(notebook.get("cells", [])):
        if cell.get("cell_type") == "markdown":
            yield "%s, cell %d" % (path, index), "".join(cell.get("source", []))


def tracked_files():
    output = subprocess.run(
        ["git", "ls-files", "-z"], cwd=ROOT, check=True, stdout=subprocess.PIPE
    ).stdout.decode("utf-8")
    return [name for name in output.split("\0") if name]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.parse_args(argv)

    names = tracked_files()
    files = set(names)
    directories = set()
    for name in names:
        parent = posixpath.dirname(name)
        while parent and parent not in directories:
            directories.add(parent)
            parent = posixpath.dirname(parent)

    problems = []
    for name in names:
        if not name.endswith((".md", ".ipynb")) or name.startswith(SKIPPED_PREFIXES):
            continue
        with open(ROOT / name, encoding="utf-8", errors="replace") as handle:
            content = handle.read()
        for label, text in markdown_texts(name, content):
            if text is None:
                problems.append("%s: could not parse" % label)
                continue
            for line, target in broken_links(name, text, files, directories):
                where = label if name.endswith(".ipynb") else "%s:%d" % (name, line)
                problems.append("%s: broken link %s" % (where, target))
            if name.endswith(".ipynb"):
                for target in foreign_colab_badges(name, text):
                    problems.append("%s: Colab badge opens %s" % (label, target))

    for problem in problems:
        print(problem)
    if problems:
        print("%d broken link(s) found." % len(problems))
        return 1
    print("GTSAM documentation link checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
