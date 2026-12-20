#!/usr/bin/env python3
"""Generate data_manifest.json for on-demand example data downloads."""

import hashlib
import json
from pathlib import Path
import subprocess
import sys

def main(data_dir: Path, output: Path, repo_root: Path) -> None:
  try:
    ref = subprocess.check_output(
        ["git", "-C", str(repo_root), "rev-parse", "HEAD"], text=True
    ).strip() or "develop"
  except (OSError, subprocess.CalledProcessError):
    ref = "develop"

  files = {}
  for path in sorted(data_dir.rglob("*")):
    if path.is_file():
      files[path.relative_to(data_dir).as_posix()] = hashlib.sha256(
          path.read_bytes()
      ).hexdigest()

  manifest = {
      "base_url": (
          f"https://raw.githubusercontent.com/borglab/gtsam/{ref}/examples/Data"
      ),
      "files": files,
  }
  output.parent.mkdir(parents=True, exist_ok=True)
  output.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
  main(Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]))
