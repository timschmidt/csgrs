"""Check the original migration verifier on disposable Git objects, including with -O."""
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch


spec = importlib.util.spec_from_file_location("verify_migration", Path(__file__).with_name("verify-audit-migration.py"))
migration = importlib.util.module_from_spec(spec)
spec.loader.exec_module(migration)


class IndexTests(unittest.TestCase):
    """A report of matching staged bytes requires every artifact and target source."""

    def setUp(self):
        """Keep a binary blob staged and leave its working file independently editable."""
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        original = patch.object(migration, "REPO", self.root)
        original.start()
        self.addCleanup(original.stop)
        self.git("init", "--quiet")
        self.path = self.root / "audits/first"
        self.path.parent.mkdir()
        payload = b"first\x00value\r\n"
        self.path.write_bytes(payload)
        self.git("add", "audits")
        self.record = dict(destination="first", mode=0o644, bytes=len(payload),
                           sha256=hashlib.sha256(payload).hexdigest())

    def git(self, *args):
        """Run the fixture command in its own repository and propagate errors."""
        subprocess.run(["git", *args], cwd=self.root, check=True)

    def test_staged_bytes_only(self):
        """A matching working file cannot excuse a changed index entry."""
        payload = self.path.read_bytes()
        self.path.write_bytes(b"other\x00value\r\n")
        self.assertTrue(migration.index_check({"files": [self.record]})["staged_bytes_match_original"])
        self.git("add", "audits")
        self.path.write_bytes(payload)
        with self.assertRaisesRegex(ValueError, "staged byte transformation"):
            migration.index_check({"files": [self.record]})

    def test_required_entry_mode_and_size(self):
        """Check the expected index key, executable bit and original byte count separately."""
        for change in (dict(destination="missing"), dict(mode=0o755), dict(bytes=0)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                migration.index_check({"files": [dict(self.record, **change)]})

    def test_shared_and_distinct_objects(self):
        """Read two object frames with one shared by two paths, and reject conflicting expectations."""
        self.path.with_name("copy").write_bytes(self.path.read_bytes())
        self.path.with_name("empty").touch()
        self.git("add", "audits")
        copy = dict(self.record, destination="copy")
        empty = dict(self.record, destination="empty", bytes=0, sha256=hashlib.sha256(b"").hexdigest())
        manifest = {"files": [self.record, copy, empty]}
        self.assertEqual(migration.index_check(manifest),
                         dict(artifacts=3, distinct_blobs=2, staged_bytes_match_original=True))
        copy["sha256"] = empty["sha256"]
        with self.assertRaisesRegex(ValueError, "staged byte transformation"):
            migration.index_check(manifest)

    def test_missing_rust_source(self):
        """A successful metadata query can still list a nonexistent target."""
        data = {"packages": [{"name": "probe", "targets": [{"src_path": str(self.root / "absent.rs")}]}]}
        with patch.object(migration.subprocess, "run") as metadata:
            metadata.return_value.stdout = json.dumps(data)
            with self.assertRaisesRegex(ValueError, "absent.rs"):
                migration.rust_targets()


if __name__ == "__main__":
    unittest.main()
