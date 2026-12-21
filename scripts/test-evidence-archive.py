#!/usr/bin/env python3
"""Regression tests for Git blob framing and the distributed evidence manifest."""

from contextlib import redirect_stdout
from decimal import Decimal
import hashlib
import io
from pathlib import Path
import re
import shlex
import subprocess
from tempfile import TemporaryDirectory
import unittest

import evidence_archive as archive


class EvidenceArchiveTests(unittest.TestCase):
    """Check the independent digest framing, package exclusion and Git stream contracts."""

    def test_part21_ratios_use_elapsed_totals(self):
        """Integer nanoseconds per iteration obscure the difference between two 5 ns rows."""
        # Median elapsed nanoseconds from the three baseline and candidate logs
        # in the 2026-10-15-step-syntax archive. Each pair uses the same work.
        elapsed = {
            "Small exact-lexeme record": (1_000, 3_448_644, 3_040_565),
            "10,000 referenced point records": (20, 177_979_187, 147_439_736),
            "20,000 nested aggregates": (20, 22_576_659, 21_790_578),
            "Byte-limit rejection": (100_000, 500_232, 505_035),
        }
        guide = Path(__file__).resolve().parents[1] / "crates/hyperbrep-io/PERFORMANCE.md"
        section = guide.read_text().split("## Part 21 syntax")[1].split("\n## ")[0]
        table = [[cell.strip() for cell in line.strip("|").split("|")]
                 for line in section.splitlines() if line.startswith("|")]
        column = table[0].index("Ratio from totals")
        self.assertCountEqual([row[0] for row in table[2:]], elapsed.keys())
        for row in table[2:]:
            iterations, before, after = elapsed[row[0]]
            with self.subTest(case=row[0]):
                self.assertEqual(int(row[1].replace(",", "")), iterations)
                self.assertEqual(row[column], f"{Decimal(after) / before:.6f}")

    def test_rustdoc_evidence_references(self):
        """Keep evidence out of filenames and reconcile each receipt with the manifest."""
        docs = Path(__file__).resolve().parents[1] / "docs"
        records = {}
        for line in (docs / "evidence-archive.tsv").read_text().splitlines()[1:]:
            path, count, size, digest = line.split("\t")
            records.setdefault((count, size, digest), set()).add(path)

        main = docs / "research/rustdoc-audit.md"
        for ledger in [main, *main.parent.glob("rustdoc-audit.part-*.md")]:
            text = ledger.read_text()
            with self.subTest(ledger=ledger.name):
                self.assertIsNone(re.search(r"(?m)^ARCHIVE[ \t]*$", text))
            for paragraph in text.split("\n\n"):
                branch = re.search(r"`(rustdoc-[a-z0-9-]+-\d{8})`", paragraph)
                if not branch:
                    continue
                with self.subTest(ledger=ledger.name, branch=branch[1]):
                    self.assertNotRegex(paragraph, r"\S[Ll]ocal evidence branch")
                    self.assertRegex(paragraph, r"`[0-9a-f]{40}`")
                    # Older entries give only the digest and totals. Later entries
                    # also identify the directory containing the archived record.
                    files, = re.findall(r"([\d,]+)\s+files\b", paragraph)
                    size, = re.findall(r"([\d,]+)\s+bytes\b", paragraph)
                    digest, = re.findall(r"`([0-9a-f]{64})`", paragraph)
                    key = files.replace(",", ""), size.replace(",", ""), digest
                    self.assertIn(key, records)
                    for path in re.findall(r"`(docs/evidence/[^`]+)`", paragraph):
                        self.assertIn(path, records[key])

    def test_follow_on_record_links(self):
        """Resolve guide links to plain second-level headings in the evidence archive."""
        root = Path(__file__).resolve().parents[1]
        archive_path = root / "docs/evidence-archive.md"
        headings = {
            re.sub(r"[^\w -]", "", title.lower()).replace(" ", "-")
            for title in re.findall(r"^## (.+)$", archive_path.read_text(), re.M)
        }
        for name in ("PERFORMANCE.md", "crates/hyperreal/PERFORMANCE.md", "docs/research-program.md"):
            guide = root / name
            links = re.findall(r"\]\(([^)\s]*evidence-archive\.md)#([^)]+)\)", guide.read_text())
            self.assertIn("follow-on-records", [section for _, section in links], name)
            for path, section in links:
                with self.subTest(guide=name, section=section):
                    self.assertEqual((guide.parent / path).resolve(), archive_path)
                    self.assertIn(section, headings)

    def test_historical_verification_commands(self):
        """Pair each published example or local replay with its contemporary source index."""
        guide = Path(__file__).resolve().parents[1] / "docs/evidence-archive.md"
        pairs = []
        for block in guide.read_text().split("```sh\n")[1:]:
            command = block.split("```", 1)[0].replace("\\\n", " ")
            if "scripts/evidence_archive.py verify" not in command:
                continue
            argv = shlex.split(command)
            self.assertEqual(len(argv), 10, argv)
            source, path = argv[2].split(":")
            self.assertEqual(path, "docs/evidence-archive.tsv")
            self.assertEqual(argv, ["git", "show", argv[2], "|", "python3",
                                    "scripts/evidence_archive.py", "verify",
                                    "../csgrs-evidence.git", argv[8], "/dev/stdin"])
            pairs.append((source, argv[8]))
        self.assertCountEqual(pairs, [
            ("f612fbfe134053f3e55eb8184151c3c6f8941879", "cd8bf060aa577231f84fffd7cf21e15127c028b0"),
            ("8470a2b206d215d75e34c4fb10074f93e4cf7599", "f9373479078afb36b85094ee23402696d83bf191"),
            ("8931c4261e2006a36cf1e722aa511c26397284e4", "a5623e1bcc778d462080cdeb1b746e5b3be8d09a"),
        ])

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
