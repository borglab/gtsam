"""Unit tests for on-demand example data lookup and download."""

import hashlib
import io
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from gtsam.utils import _fetch_from_manifest, _resolve_manifest_target


def _sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


class _FakeResponse(io.BytesIO):
    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
        return False


class TestExampleDataDownload(unittest.TestCase):
    def _write_manifest(self, pkg: Path, files: dict):
        manifest = {"base_url": "https://example.invalid/Data", "files": files}
        (pkg / "data_manifest.json").write_text(json.dumps(manifest), encoding="utf-8")

    def test_resolve_targets(self):
        files = {
            "pose3example-grid.txt": "a",
            "legged_staircase/contacts.csv": "b",
            "legged_staircase/metadata.csv": "c",
            "Balbianello/a.jpg": "d",
        }
        self.assertEqual(
            _resolve_manifest_target("pose3example-grid", files),
            ("pose3example-grid.txt", ["pose3example-grid.txt"]),
        )
        self.assertEqual(
            _resolve_manifest_target("legged_staircase/metadata.csv", files),
            ("legged_staircase/metadata.csv", ["legged_staircase/contacts.csv", "legged_staircase/metadata.csv"]),
        )
        self.assertEqual(
            _resolve_manifest_target("Balbianello", files),
            ("Balbianello", ["Balbianello/a.jpg"]),
        )
        self.assertEqual(_resolve_manifest_target("../secret.txt", files), (None, []))

    def test_download_verify_and_cache(self):
        payloads = {"sub/meta.csv": b"meta\n", "sub/imu.csv": b"imu\n"}
        files = {k: _sha256(v) for k, v in payloads.items()}
        calls = []

        def fake_urlopen(url):
            calls.append(url)
            rel = url.split("/Data/")[1]
            return _FakeResponse(payloads[rel])

        with TemporaryDirectory() as tmp:
            pkg, cache = Path(tmp) / "pkg", Path(tmp) / "cache"
            pkg.mkdir()
            self._write_manifest(pkg, files)
            env = {"GTSAM_DATA_DIR": str(cache), "GTSAM_DATA_OFFLINE": ""}
            with patch.dict(os.environ, env), patch("gtsam.utils.urlopen", side_effect=fake_urlopen):
                path = Path(_fetch_from_manifest("sub/meta.csv", pkg))
                self.assertEqual(path.read_bytes(), payloads["sub/meta.csv"])
                self.assertEqual((cache / "sub/imu.csv").read_bytes(), payloads["sub/imu.csv"])
                self.assertEqual(len(calls), 2)
                self.assertEqual(_fetch_from_manifest("sub/meta.csv", pkg), str(path))
                self.assertEqual(len(calls), 2)

    def test_mismatch_and_offline(self):
        with TemporaryDirectory() as tmp:
            pkg, cache = Path(tmp) / "pkg", Path(tmp) / "cache"
            pkg.mkdir()
            self._write_manifest(pkg, {"bad.txt": _sha256(b"expected")})
            with patch.dict(os.environ, {"GTSAM_DATA_DIR": str(cache), "GTSAM_DATA_OFFLINE": ""}), patch(
                "gtsam.utils.urlopen", side_effect=lambda _: _FakeResponse(b"bad")
            ):
                with self.assertRaises(ValueError):
                    _fetch_from_manifest("bad.txt", pkg)
            self.assertFalse((cache / "bad.txt").exists())
            self.assertEqual(list(cache.glob("*.part")), [])

            with patch.dict(os.environ, {"GTSAM_DATA_DIR": str(cache), "GTSAM_DATA_OFFLINE": "1"}), patch(
                "gtsam.utils.urlopen"
            ) as mock_open:
                with self.assertRaises(FileNotFoundError):
                    _fetch_from_manifest("bad.txt", pkg)
                mock_open.assert_not_called()


if __name__ == "__main__":
    unittest.main()
