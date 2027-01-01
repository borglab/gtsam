import os
from pathlib import Path, PurePosixPath
import sys

_DATA_EXTENSIONS = ("", ".graph", ".txt", ".out", ".xml", ".g2o")


def _example_data_cache_dir() -> Path:
    if override := os.environ.get("GTSAM_DATA_DIR"):
        return Path(override).expanduser()
    if os.name == "nt":
        return Path(os.environ.get("LOCALAPPDATA", Path.home() / "AppData" / "Local")) / "gtsam" / "data"
    if sys.platform == "darwin":
        return Path.home() / "Library" / "Caches" / "gtsam" / "data"
    return Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "gtsam" / "data"


def _resolve_manifest_target(name: str, files: dict):
    posix = PurePosixPath(name.replace("\\", "/"))
    if posix.is_absolute() or ".." in posix.parts:
        return None, []
    normalized = posix.as_posix().rstrip("/")
    if not normalized or normalized == ".":
        return None, []

    for ext in _DATA_EXTENSIONS:
        candidate = normalized + ext
        if candidate in files:
            parent = PurePosixPath(candidate).parent.as_posix()
            if parent != ".":
                return candidate, sorted(k for k in files if k.startswith(parent + "/"))
            return candidate, [candidate]

    dir_files = sorted(k for k in files if k.startswith(normalized + "/"))
    return (normalized, dir_files) if dir_files else (None, [])


def urlopen(url):
    """Opens `url`. Imports urllib.request only now, because that takes long."""
    from urllib import request
    return request.urlopen(url)


def _fetch_from_manifest(name: str, package_path: Path):
    manifest_path = package_path / "data_manifest.json"
    if not manifest_path.is_file():
        return None

    # Not at the top, so that `import gtsam` does not wait for them.
    import hashlib
    import json
    import tempfile
    from urllib.error import URLError
    from urllib.parse import quote

    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    files = manifest.get("files", {})
    target_rel, needed = _resolve_manifest_target(name, files)
    if target_rel is None:
        return None

    base_url = manifest["base_url"].rstrip("/")
    cache_root = _example_data_cache_dir()
    offline = os.environ.get("GTSAM_DATA_OFFLINE", "").strip().lower() in ("1", "true", "yes")

    for rel_path in needed:
        dest = cache_root / rel_path
        expected = files[rel_path]
        if dest.is_file() and hashlib.sha256(dest.read_bytes()).hexdigest() == expected:
            continue
        if offline:
            raise FileNotFoundError(
                f"Example data '{name}' is not cached at '{dest}' and GTSAM_DATA_OFFLINE is enabled."
            )
        url = f"{base_url}/{quote(rel_path, safe='/')}"
        dest.parent.mkdir(parents=True, exist_ok=True)
        tmp_path = None
        try:
            with tempfile.NamedTemporaryFile(dir=dest.parent, delete=False, suffix=".part") as tmp:
                tmp_path = Path(tmp.name)
                with urlopen(url) as response:
                    data = response.read()
                actual = hashlib.sha256(data).hexdigest()
                if actual != expected:
                    raise ValueError(f"SHA-256 mismatch for {url}: expected {expected}, got {actual}")
                tmp.write(data)
            os.replace(tmp_path, dest)
            tmp_path = None
        except URLError as error:
            raise FileNotFoundError(f"Failed to download '{rel_path}' from {url}: {error}") from error
        finally:
            if tmp_path is not None and tmp_path.exists():
                tmp_path.unlink()

    return str(cache_root / target_rel)


def findExampleDataFile(name):
    """
    Find the example data file specified by `name`, downloading it if needed.
    """
    # This is okay since gtsam will already be loaded
    # before this function is accessed. Thus no effect.
    import gtsam

    package_path = Path(gtsam.__path__[0]).resolve()
    requested = Path(name)
    roots_to_search = []

    for parent in package_path.parents:
        for candidate in (
            parent / "examples" / "Data",
            parent / "gtsam_examples" / "Data",
        ):
            if candidate.exists():
                roots_to_search.append(candidate)

    package_data = package_path / "Data"
    if package_data.exists():
        roots_to_search.append(package_data)

    unique_roots = []
    for root in roots_to_search:
        if root not in unique_roots:
            unique_roots.append(root)

    extensions = _DATA_EXTENSIONS
    for root in unique_roots:
        for ext in extensions:
            candidate = root / (name + ext)
            if candidate.is_file() or candidate.is_dir():
                return str(candidate)

    if len(requested.parts) == 1:
        for root in unique_roots:
            for candidate in root.iterdir():
                for ext in extensions:
                    if candidate.name == name + ext:
                        return str(candidate)

    fetched = _fetch_from_manifest(name, package_path)
    if fetched is not None:
        return fetched

    raise FileNotFoundError(
        f"Could not find example data file '{name}' under any known GTSAM example data root."
    )
