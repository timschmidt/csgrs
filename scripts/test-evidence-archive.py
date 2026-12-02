#!/usr/bin/env python3
"""Regression tests for Git blob framing and the distributed evidence manifest."""

from contextlib import redirect_stdout
import hashlib
import io
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest

import evidence_archive as archive


class EvidenceArchiveTests(unittest.TestCase):
    """Check the independent digest framing, package exclusion and Git stream contracts."""

    def test_package_receipts_describe_removed_files(self):
        """Keep the original digest in the manifest and require the distributed package to be absent."""
        with TemporaryDirectory() as temp:
            root = Path(temp)
            subprocess.run(["git", "init", "-q", root], check=True)
            record = root / "docs/evidence/run"
            record.mkdir(parents=True)
            (record / "result").write_bytes(b"\x00\n")
            package = record / "fixture.crate"
            package.write_bytes(b"package")
            manifest = root / "manifest.tsv"

            def tree():
                """Record the current evidence files in an isolated index and return its tree ID."""
                subprocess.run(["git", "-C", root, "add", "-A", "--", "docs"], check=True)
                return subprocess.check_output(["git", "-C", root, "write-tree"], text=True).strip()

            full = tree()
            payload = hashlib.sha256(b"\x00\n").hexdigest()
            digest = hashlib.sha256(f"{payload}  -  result\n".encode()).hexdigest()
            package_digest = hashlib.sha256(b"package").hexdigest()
            rows = [archive.HEADER, f"docs/evidence/run\t1\t2\t{digest}",
                    f"excluded:docs/evidence/run/fixture.crate\t1\t7\t{package_digest}"]
            self.assertEqual(archive.manifest(root, full), rows)
            manifest.write_text("\n".join(rows) + "\n")
            with redirect_stdout(io.StringIO()):
                self.assertEqual(archive.verify(root, full, manifest), 1)
                package.unlink()
                self.assertEqual(archive.verify(root, tree(), manifest), 0)
                (record / "other.crate").write_bytes(b"package")
                self.assertEqual(archive.verify(root, tree(), manifest), 1)

    def test_empty_and_multichunk_blobs_stop_at_their_own_delimiter(self):
        """Binary payload newlines and following objects stay outside each other's digest."""
        payload = b"\0\n" * (1 << 20)
        wire = io.BytesIO(b"a blob 0\n\nb blob " + str(len(payload)).encode() + b"\n" + payload + b"\n")
        for oid, data in [("a", b""), ("b", payload)]:
            self.assertEqual(archive.read_blob_digest(wire, oid),
                             (hashlib.sha256(data).hexdigest(), len(data)))
        self.assertEqual(wire.read(), b"")

    def test_incomplete_or_mismatched_blob_records_fail(self):
        """Reject missing objects, wrong identities or types, malformed sizes, short bodies and delimiters."""
        class CheckedStream(io.BytesIO):
            """Turn a read past a proven EOF into a prompt test failure."""
            eof_seen = False

            def read(self, size=-1):
                """Allow the first empty read so the parser can report truncation."""
                if self.eof_seen:
                    raise AssertionError("parser retried a read after EOF")
                chunk = super().read(size)
                self.eof_seen = not chunk
                return chunk

        for wire in [b"", b"a missing\n", b"b blob 0\n\n", b"a tree 0\n\n",
                     b"a blob -1\n", b"a blob 4\nabc", b"a blob 3\nabc", b"a blob 3\nabcX"]:
            with self.subTest(wire=wire), self.assertRaises(SystemExit):
                archive.read_blob_digest(CheckedStream(wire), "a")


if __name__ == "__main__":
    unittest.main()
