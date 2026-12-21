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

    def test_first_research_handoff(self):
        """Match the October index to its dispositions and keep H03 inside the pinned file."""
        docs = Path(__file__).resolve().parents[1] / "docs"
        handoff = (docs / "research/csgrs-remaining-research-projects.txt").read_text()
        program = (docs / "research-program.md").read_text().split("## Follow-on program")[0]
        projects = re.findall(r"^([A-Z]\d\d) — ", handoff, re.M)
        self.assertEqual(len(set(projects)), 44)
        self.assertEqual(projects, re.findall(r"^([A-Z]\d\d): ", handoff, re.M))
        self.assertCountEqual(projects, re.findall(r"^\| ([A-Z]\d\d) \|", program, re.M))

        # At this revision paired_overlap_ranges starts at 4483 and the file
        # ends at 4555. Keep the check usable in source archives without Git.
        section = handoff.split("\nH03 — ")[1].split("\nH04 — ")[0]
        target = ("https://github.com/timschmidt/csgrs/blob/7c726d4c9e5a1a5fefeb9d21a20898f654ae9525/"
                  "crates/hypercurve/src/curve_region_boolean/pair_kernels.rs")
        self.assertIn(target + "#L4483-L4555", section.splitlines())

    def test_follow_on_research_handoff(self):
        """Reconcile R01–R30 and the earlier dispositions, including two truncated source ranges."""
        docs = Path(__file__).resolve().parents[1] / "docs"
        handoff = (docs / "research/csgrs-remaining-research-projects2.txt").read_text()
        program = (docs / "research-program.md").read_text()
        projects = re.findall(r"^(R\d\d) (.+)\nPriority:", handoff, re.M)
        self.assertEqual([key for key, _ in projects], [f"R{i:02}" for i in range(1, 31)])
        self.assertEqual(projects, re.findall(r"^\| (R\d\d) \| (.+?) \|", program, re.M))
        appendix = handoff.split("DISPOSITION OF ALL 44 ORIGINAL PROJECTS")[1]
        earlier = program.split("## Follow-on program")[0]
        self.assertCountEqual(re.findall(r"^([A-Z]\d\d)  ", appendix, re.M),
                              re.findall(r"^\| ([A-Z]\d\d) \|", earlier, re.M))

        # Both ranges originally ran past EOF. Pin the final line of the
        # historical file, independent of subsequent edits to the live code.
        base = "https://github.com/timschmidt/csgrs/blob/3cca6a894858c8b98497a3cfe81cff5e17e1a7f2/"
        for key, path, span in [
            ("R18", "crates/hyperreal/src/computable/node/ring_relations.rs", "L109-L142"),
            ("R25", "tests/downstream_solids.rs", "L580-L689"),
        ]:
            with self.subTest(project=key):
                section = handoff.split(f"\n{key} ")[1].split("\n\n")[0]
                self.assertIn(base + path + "#" + span, section.splitlines())

    def test_hypercurve_handoff_priorities(self):
        """Keep the decision table and package instructions consistent with admission."""
        docs = Path(__file__).resolve().parents[1] / "docs"
        handoff = (docs / "research/hypercurve_rd_program.md").read_text()
        admission = " ".join((docs / "admission.md").read_text().split())
        order = admission.split("The governing order is **")[1].split("**")[0]
        section = handoff.split("### 1.2 ")[1].split("\n### ")[0]
        rows = re.findall(r"^\| ([^|]+) \| ([^|]+) \|", section, re.M)[1:]
        self.assertEqual([name.lower() for name, _ in rows], order.split(" > "))
        self.assertIn(f"**Governing priority:** **{order}**", handoff.split("\n## ")[0])
        for name, protections in rows:
            if name in ("Binary size", "Source size"):
                self.assertIn("memory", protections.lower())
        self.assertIn("../admission.md#bounded-memory-growth-exceptions", section)
        obsolete = (r"five-(part|rung) (order|priority)|memory is diagnostic|"
                    r"heap growth is diagnostic|user-priority override")
        self.assertIsNone(re.search(obsolete, handoff.lower()))

    def test_hypercurve_package_coverage(self):
        """Match all packages in order and connect partial milestones to their qualifications."""
        docs = Path(__file__).resolve().parents[1] / "docs"
        handoff = (docs / "research/hypercurve_rd_program.md").read_text()
        program = (docs / "research-program.md").read_text()
        packages = re.findall(r"^### (P\d\d) — ", handoff, re.M)
        self.assertEqual(packages, [f"P{i:02}" for i in range(30)])
        self.assertEqual(packages, re.findall(r"^\| (P\d\d) ", program, re.M))
        for package, milestone in (("P19", "R06"), ("P22", "R24")):
            with self.subTest(package=package):
                row = next(line for line in program.splitlines() if line.startswith(f"| {package} "))
                owner = next(line for line in program.splitlines() if line.startswith(f"| {milestone} |"))
                link = re.search(r"\((\.\./crates/hypercurve/PERFORMANCE\.md#[^)]+)\)", owner)
                self.assertIsNotNone(link)
                self.assertIn(link[1], row)

    def test_downstream_solid_replay(self):
        """Keep T01 and R25 linked to a release run that includes the long fixtures."""
        docs = Path(__file__).resolve().parents[1] / "docs"
        program = (docs / "research-program.md").read_text().splitlines()
        for key in ("T01", "R25"):
            row, = (line for line in program if line.startswith(f"| {key} |"))
            self.assertIn("(workflow-corpus.md#downstream-solid-checks)", row)
        guide = (docs / "workflow-corpus.md").read_text()
        section = guide.split("## Downstream solid checks")[1].split("\n## ")[0]
        command = shlex.split(section.split("```sh\n")[1].split("```")[0])
        self.assertEqual(command[:2], ["cargo", "test"])
        self.assertIn("--release", command)
        self.assertIn("curve", command[command.index("--features") + 1].split(","))
        self.assertEqual(command[command.index("--test") + 1], "downstream_solids")
        self.assertEqual(command[command.index("--") + 1:], ["--include-ignored"])

    def test_import_cost_exceptions(self):
        """Require the F02 summary to account for every allocation regression in its source table."""
        root = Path(__file__).resolve().parents[1]
        owner = (root / "crates/hyperreal/PERFORMANCE.md").read_text()
        section = owner.split("## Imported operand-domain proofs")[1].split("\n## ")[0]
        rows = [line.strip("|").split(" | ") for line in section.splitlines()
                if " → " in line and line.startswith("|")]
        self.assertEqual(len(rows), 11)
        program = (root / "docs/research-program.md").read_text()
        summary, = (line for line in program.splitlines() if line.startswith("| F02 |"))
        for row in rows:
            name, before, after, change, allocations = (cell.strip() for cell in row)
            old, new = allocations.split(" → ")
            if old != new:
                with self.subTest(payload=name):
                    increase = Decimal(after.replace(",", "")) / Decimal(before.replace(",", "")) - 1
                    self.assertEqual(change, f"{increase:+.0%}")
                    self.assertIn(f"`{name}` {change} ({allocations} allocations)", summary)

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
