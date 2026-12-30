#!/usr/bin/env python3
"""Acceptance witnesses for honest file scope, stable hashes and ledger locators."""

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import tomllib
import unittest
from unittest.mock import patch

import rustdoc_scope


SCRIPT = Path(rustdoc_scope.__file__).resolve()
"""Actual command exercised in subprocess tests, independent of the current cwd."""


class ScopeInventory(unittest.TestCase):
    """Use isolated Git repositories so tests never change the user's index."""

    def setUp(self):
        """Create a committed ledger and a writable temporary checkout."""
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.workspace = Path(temporary.name)
        self.root = self.workspace / "checkout"
        self.root.mkdir()
        self.git("init", "-q")
        self.write("audit.md", "# Audit in progress\n")
        self.git("add", "audit.md")
        self.git("-c", "user.name=Fixture", "-c", "user.email=fixture@example.invalid",
                 "commit", "-qm", "fixture baseline")

    def git(self, *arguments):
        """Run fixture-local Git with argument boundaries preserved."""
        return subprocess.run(["git", "-C", self.root, *arguments], check=True,
                              capture_output=True).stdout

    def write(self, relative, contents):
        """Create a fixture file, retaining supplied bytes exactly."""
        path = self.root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(contents.encode() if isinstance(contents, str) else contents)
        return path

    def report(self):
        """Read the current fixture without granting review or documentation credit."""
        return rustdoc_scope.scan(self.root, Path("audit.md"))

    def stack_audit(self):
        """Invoke the Hyperlimit entry point from outside the fixture checkout."""
        driver = Path("crates/hyperlimit/scripts/generate_stack_exactness_file_audit.sh")
        for script in (driver, Path("scripts/rustdoc_scope.py"), Path("scripts/stack_exactness_audit.py")):
            source = SCRIPT.parents[1] / script
            self.write(script, source.read_bytes())
        return subprocess.run(["bash", self.root / driver], cwd=self.workspace,
                              capture_output=True, text=True)

    def test_stack_audit_uses_the_whole_monorepo_and_live_inputs(self):
        """New packages, nested tools and root tests all start as pending reviews."""
        self.write("Cargo.toml", "[workspace]")
        self.write("src/lib.rs", "compare_reals(a, b)")
        self.write("crates/hyperlimit/build.rs", "if x > 0 {}")
        self.write("crates/hyperbrep/src/lib.rs", "classify_real_sign(x).is_zero()")
        self.write("crates/new member/fuzz/Cargo.toml", "[package]")
        self.write(".gitignore", "ignored.rs\n")
        self.git("add", ".")
        self.write("ignored.rs", "")
        self.write("tests/live input.rs", "x.to_f64_lossy()")
        result = self.stack_audit()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stderr, "")
        rows = [line for line in result.stdout.splitlines() if line.startswith("- [")]
        expected = {"Cargo.toml": "none", "src/lib.rs": "policy",
                    "crates/hyperlimit/build.rs": "scalar",
                    "crates/hyperbrep/src/lib.rs": "policy,scalar",
                    "crates/new member/fuzz/Cargo.toml": "none",
                    "tests/live input.rs": "scalar"}
        self.assertCountEqual(rows, [
            f"- [ ] `{name}` — signals: `{signals}`; disposition: pending"
            for name, signals in expected.items()
        ])

    def test_stack_audit_does_not_publish_incomplete_checklists(self):
        """Missing tracked files and unreadable Markdown paths must fail before output."""
        self.write("Cargo.toml", "[workspace]")
        path = self.write("crates/hyperlimit/src/lib.rs", "fixture")
        self.git("add", ".")
        path.unlink()
        for state in ("missing", "symlink", "line break", "invalid text"):
            if state == "symlink":
                path.symlink_to(self.root / "Cargo.toml")
            elif state == "line break":
                path.unlink()
                path.write_text("fixture")
                self.write("line\nbreak.rs", "")
            elif state == "invalid text":
                (self.root / "line\nbreak.rs").unlink()
                path.write_bytes(b"\xff")
            with self.subTest(state=state):
                result = self.stack_audit()
                self.assertNotEqual(result.returncode, 0)
                self.assertEqual(result.stdout, "")
                self.assertTrue(result.stderr)

    def test_scope_includes_support_nested_manifests_and_unusual_names(self):
        """Track every indexed role, excluding untracked files without ignoring tests."""
        names = ["src/lib.rs", "nested/Cargo.toml", "nested/fuzz/input.rs",
                 "examples/a b.rs", "tests/line\nbreak.rs", "README.md"]
        for name in names:
            self.write(name, "fixture\n")
        self.write("untracked.rs", "not indexed\n")
        self.write("audit.md", "| `src/lib.rs` (partial) | context only |\n"
                   "`README.md` was mentioned, not audited.\n")
        self.git("add", "--", *names, "audit.md")
        report = self.report()
        records = {row["path"]: row for row in report["files"]}
        self.assertEqual(set(records), set(names) | {"audit.md"})
        self.assertEqual(report["summary"]["rust_paths"], 4)
        self.assertEqual(report["cargo_manifest_paths"], ["nested/Cargo.toml"])
        self.assertEqual(records["src/lib.rs"]["ledger_references"],
                         [{"line": 1, "kind": "table_entry"}])
        self.assertEqual(records["README.md"]["ledger_references"],
                         [{"line": 2, "kind": "mention"}])
        self.assertEqual(records["nested/fuzz/input.rs"]["ledger_references"], [])
        self.assertEqual(report["semantic_review_coverage"], "not inferred")
        self.assertEqual(report["rustdoc_item_coverage"], "not measured")
        self.assertTrue(report["metadata_scan_complete"])

    def test_content_change_does_not_inherit_review_and_deletion_stays_visible(self):
        """Keep a historical locator while exposing changed bytes and missing content."""
        path = self.write("lib.rs", "old\n")
        self.write("audit.md", "| `lib.rs` | reviewed at an old revision |\n")
        self.git("add", "lib.rs", "audit.md")
        before = self.report()
        path.write_text("new body\n")
        after = self.report()
        old = next(row for row in before["files"] if row["path"] == "lib.rs")
        new = next(row for row in after["files"] if row["path"] == "lib.rs")
        self.assertEqual(old["index_entries"], new["index_entries"])
        self.assertEqual(old["ledger_references"], new["ledger_references"])
        self.assertNotEqual(old["sha256"], new["sha256"])
        self.assertEqual(new["sha256"], hashlib.sha256(b"new body\n").hexdigest())
        path.unlink()
        missing = self.report()
        self.assertFalse(missing["metadata_scan_complete"])
        self.assertEqual(next(row for row in missing["files"] if row["path"] == "lib.rs")["state"],
                         "missing")

    def test_symlinks_hash_the_target_name_and_decline_escaped_parents(self):
        """Never adopt outside file contents as tracked source through a symlink."""
        outside = self.workspace / "outside"
        outside.mkdir()
        secret = outside / "value"
        secret.write_text("outside bytes must not be inventoried")
        target = os.fspath(secret)
        (self.root / "link").symlink_to(target)
        nested = self.write("nested/value", "inside")
        self.git("add", "link", "nested/value")
        report = self.report()
        link = next(row for row in report["files"] if row["path"] == "link")
        self.assertEqual(link["kind"], "symlink")
        self.assertEqual(link["sha256"], hashlib.sha256(os.fsencode(target)).hexdigest())
        nested.unlink()
        nested.parent.rmdir()
        nested.parent.symlink_to(outside, target_is_directory=True)
        escaped = self.report()
        record = next(row for row in escaped["files"] if row["path"] == "nested/value")
        self.assertEqual(record["state"], "parent_outside_repository")
        self.assertNotIn("sha256", record)
        self.assertFalse(escaped["metadata_scan_complete"])

    def test_redirected_ancestor_cannot_supply_an_indexed_files_contents(self):
        """An in-tree directory alias cannot stand in for the indexed directory."""
        original = self.write("indexed/nested/value.rs", "reviewed source")
        self.git("add", "indexed")
        original.unlink()
        original.parent.rmdir()
        original.parent.parent.rmdir()
        self.write("replacement/nested/value.rs", "different source")
        (self.root / "indexed").symlink_to("replacement", target_is_directory=True)
        report = self.report()
        record = next(row for row in report["files"] if row["path"] == "indexed/nested/value.rs")
        self.assertEqual(record["state"], "parent_redirected")
        self.assertNotIn("sha256", record)
        self.assertFalse(report["metadata_scan_complete"])

    def test_utf8_chunks_binary_and_empty_files_have_honest_line_counts(self):
        """Multibyte boundaries preserve text; NUL and invalid tails have no line count."""
        for contents, lines in [(b"", 0), (b"abc", 1), ("abcé\n".encode(), 1),
                                (b"a\nb", 2), (b"a\0b", None), (b"\xc3", None)]:
            with self.subTest(contents=contents):
                path = self.write("content", contents)
                with patch.object(rustdoc_scope, "CHUNK_BYTES", 4):
                    record = rustdoc_scope.file_content(path)
                self.assertEqual(record["utf8_lines"], lines)
                self.assertEqual(record["bytes"], len(contents))
                self.assertEqual(record["sha256"], hashlib.sha256(contents).hexdigest())

    def test_conflicts_gitlinks_and_malformed_records_cannot_pass_as_complete(self):
        """Retain conflict stages and decline unsupported repository boundaries."""
        listing = b"100644 abc 1\tfile\twith\ncontrols\0" + b"100644 def 3\tfile\twith\ncontrols\0"
        entries = rustdoc_scope.index_entries(listing)
        record = rustdoc_scope.file_record(self.root, "file\twith\ncontrols",
                                          entries["file\twith\ncontrols"])
        self.assertEqual(record["state"], "unmerged")
        self.assertEqual([entry["stage"] for entry in record["index_entries"]], [1, 3])
        record = rustdoc_scope.file_record(self.root, "dependency",
                                          [{"mode": "160000", "stage": 0, "object_id": "abc"}])
        self.assertEqual(record["state"], "gitlink_unexpanded")
        for listing in [b"bad\0", b"100644 abc 4\tfile\0", b"100644 abc 0\t../outside\0"]:
            with self.subTest(listing=listing), self.assertRaises(ValueError):
                rustdoc_scope.index_entries(listing)

    def test_observable_write_during_hashing_invalidates_the_file_observation(self):
        """A hash from a changing path cannot silently become a stable file record."""
        path = self.write("changing", "before")
        original = rustdoc_scope.file_content

        def change_after_read(candidate):
            """Read the original bytes, then perform the controlled intervening write."""
            result = original(candidate)
            candidate.write_text("different bytes after read")
            return result

        with patch.object(rustdoc_scope, "file_content", side_effect=change_after_read):
            record = rustdoc_scope.file_record(self.root, path.name,
                                              [{"mode": "100644", "stage": 0, "object_id": "abc"}])
        self.assertEqual(record["state"], "changed_during_read")

    def test_command_supports_named_worktrees_and_reports_missing_files(self):
        """CLI JSON survives a whitespace-bearing checkout name; missing files exit 1."""
        renamed = self.workspace / "named worktree\n"
        self.root.rename(renamed)
        self.root = renamed
        command = [sys.executable, SCRIPT, "--root", self.root, "--ledger", "audit.md"]
        complete = subprocess.run(command, capture_output=True, text=True)
        self.assertEqual(complete.returncode, 0, complete.stderr)
        self.assertTrue(json.loads(complete.stdout)["metadata_scan_complete"])
        self.write("missing", "temporary")
        self.git("add", "missing")
        (self.root / "missing").unlink()
        incomplete = subprocess.run(command, capture_output=True, text=True)
        self.assertEqual(incomplete.returncode, 1, incomplete.stderr)
        self.assertEqual(json.loads(incomplete.stdout)["summary"]["states"]["missing"], 1)

    def test_linked_worktree_uses_its_own_index(self):
        """A .git indirection file must work without inspecting another worktree's files."""
        linked = self.workspace / "linked worktree"
        self.git("worktree", "add", "--detach", os.fspath(linked), "HEAD")
        self.write("main-only.rs", "untracked in the main fixture")
        report = rustdoc_scope.scan(linked, Path("audit.md"))
        self.assertEqual([row["path"] for row in report["files"]], ["audit.md"])
        self.assertTrue(report["metadata_scan_complete"])

    def test_indexed_volume_references_and_stability(self):
        """Keep locators relative to each source and reject edits after capture."""
        volume = self.write("audit.part-1.md", "# Early work\n| `a.rs` | partial |\n")
        later = self.write("audit.part-2.md", "# Later work\nReviewed `a.rs` again.\n")
        self.write("audit.md", "`a.rs`\n")
        self.write("a.rs", "fn a() {}\n")
        self.write("audit.part-other.md", "`a.rs`\n")
        self.git("add", "--", "audit.md", volume.name, later.name, "a.rs")
        expected_hashes = {
            path.name: hashlib.sha256(path.read_bytes()).hexdigest() for path in (volume, later)
        }
        report = self.report()
        records = {row["path"]: row for row in report["files"]}
        self.assertEqual(records["a.rs"]["ledger_references"], [
            {"line": 1, "kind": "mention"},
            {"ledger": "audit.part-1.md", "line": 2, "kind": "table_entry"},
            {"ledger": "audit.part-2.md", "line": 2, "kind": "mention"},
        ])
        self.assertEqual(report["ledger_volumes"], expected_hashes)
        self.assertTrue(report["metadata_scan_complete"])
        original = rustdoc_scope.file_record

        def change_volume(root, relative, entries):
            """Replace the additional reference source after capture."""
            record = original(root, relative, entries)
            volume.write_text("revised\n")
            return record

        with patch.object(rustdoc_scope, "file_record", side_effect=change_volume):
            report = self.report()
        self.assertFalse(report["metadata_scan_complete"])
        self.assertFalse(report["ledger_observation_unchanged"])
        self.assertEqual(report["ledger_volumes"], expected_hashes)

    def test_malformed_index_cannot_alias_the_reviewed_path(self):
        """Require complete Git records and distinct, consistent stages per path."""
        entry = b"100644 abc 0\tfile\0"
        self.assertEqual(rustdoc_scope.index_entries(b""), {})
        for listing in [entry[:-1], entry + b"\0", entry * 2, entry + b"100644 def 2\tfile\0",
                        b"100644 abc 0\t.\0", b"100644 abc 0\t./file\0",
                        b"100644 abc 0\ta//file\0", b"100644 abc 0\tfile/\0"]:
            with self.subTest(listing=listing), self.assertRaises(ValueError):
                rustdoc_scope.index_entries(listing)

    def test_index_change_invalidates_even_a_matching_record(self):
        """Preserve locators but withhold version comparisons on a moving index."""
        path = self.write("wire.rs", "one")
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        ledger = self.write("audit.md", f"- Whole-file SHA-256 `wire.rs` `{digest}`\n")
        self.git("add", ".")
        original = rustdoc_scope.file_record

        def add_file(root, relative, entries):
            """Change the index once between the two Git observations."""
            if relative == path.name:
                self.write("later.rs", "two")
                self.git("add", "later.rs")
            return original(root, relative, entries)

        with patch.object(rustdoc_scope, "file_record", side_effect=add_file):
            report = rustdoc_scope.scan(self.root, ledger)
        self.assertFalse(report["git_observations_unchanged"])
        self.assertFalse(report["metadata_scan_complete"])
        self.assertEqual(report["summary"]["rust_whole_file_versions"], {"unavailable": 1})
        self.assertEqual(report["files"][-1]["ledger_references"][0]["sha256"], digest)

    def test_explicit_external_ledger_is_a_source_only(self):
        """An absolute external source has no indexed siblings or file record."""
        ledger = self.workspace / "outside.md"
        digest = hashlib.sha256(b"one").hexdigest()
        self.write("wire.rs", "one")
        self.git("add", "wire.rs")
        ledger.write_text(f"- Whole-file SHA-256 `wire.rs` `{digest}`\n")
        report = rustdoc_scope.scan(self.root, ledger)
        self.assertEqual(report["schema"], 2)
        self.assertEqual(report["ledger"], os.fspath(ledger))
        self.assertEqual(report["ledger_volumes"], {})
        self.assertEqual(report["summary"]["tracked_paths"], 2)
        self.assertEqual(report["summary"]["rust_whole_file_versions"], {"same_bytes": 1})

    def test_primary_ledger_uses_the_same_regular_file_rule_as_volumes(self):
        """The CLI cannot silently use a symlink as the reference source."""
        alias = self.write("other.md", "unrelated text\n")
        primary = self.root / "audit.md"
        primary.unlink()
        primary.symlink_to(alias)
        with self.assertRaises(ValueError):
            self.report()
        self.git("add", "audit.md")
        with self.assertRaises(ValueError):
            self.report()
        primary.unlink()
        self.write("audit.md", "regular in the worktree\n")
        with self.assertRaises(ValueError):
            self.report()

    def test_primary_ledger_redirected_directory_is_rejected(self):
        """A directory alias must not substitute a different ledger."""
        self.write("source/audit.md", "different source")
        (self.root / "link").symlink_to("source", target_is_directory=True)
        with self.assertRaises(ValueError):
            rustdoc_scope.scan(self.root, Path("link/audit.md"))

    def test_ledger_hash_must_match_the_observed_file_record(self):
        """A restored reference source can still contradict its worktree observation."""
        for name in ("audit.md", "audit.part-1.md"):
            path = self.write(name, "old text\n")
            self.git("add", name)
            original = rustdoc_scope.file_record

            def temporary_edit(root, relative, entries):
                """Observe a complete alternate body only during the file pass."""
                if relative != name:
                    return original(root, relative, entries)
                path.write_bytes(b"other text\n")
                try:
                    return original(root, relative, entries)
                finally:
                    path.write_bytes(b"old text\n")

            with self.subTest(name=name), patch.object(
                    rustdoc_scope, "file_record", side_effect=temporary_edit):
                report = self.report()
                self.assertFalse(report["ledger_observation_unchanged"])
                self.assertFalse(report["metadata_scan_complete"])
                self.assertTrue(all(row["whole_file_version"] == "unavailable"
                                    for row in report["files"]))

    def test_whole_file_records_are_content_bound_and_path_specific(self):
        """Only an explicit review for these bytes and this path gives a match."""
        path = self.write("wire path.rs", "one\n")
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        self.write("other.rs", "one\n")
        self.write("plain.md", "one\n")
        self.write("audit.md", f"Reviewed `other.rs` at `{digest}`\n"
                               f"| `plain.md` | partial | `{digest}` |\n"
                               f"- Whole-file SHA-256 `wire path.rs` `{'0' * 64}`\n")
        line = f"- Whole-file SHA-256 `wire path.rs` `{digest}`\n"
        self.write("audit.part-2.md", "# Full read\n" + line)
        self.git("add", ".")
        report = self.report()
        records = {row["path"]: row for row in report["files"]}
        self.assertEqual(report["summary"]["whole_file_versions"],
                         {"same_bytes": 1, "unrecorded": 4})
        self.assertEqual(records["wire path.rs"]["ledger_references"], [
            {"line": 3, "kind": "whole_file", "sha256": "0" * 64},
            {"ledger": "audit.part-2.md", "line": 2, "kind": "whole_file", "sha256": digest},
        ])
        self.assertEqual(records["wire path.rs"]["whole_file_version"], "same_bytes")
        self.assertEqual(records["other.rs"]["whole_file_version"], "unrecorded")
        self.assertEqual(records["plain.md"]["whole_file_version"], "unrecorded")
        self.assertEqual(report["semantic_review_coverage"], "not inferred")
        path.write_bytes(b"two\n")
        report = self.report()
        self.assertTrue(report["metadata_scan_complete"])
        self.assertEqual(report["summary"]["rust_whole_file_versions"],
                         {"different_bytes": 1, "unrecorded": 1})
        path.unlink()
        report = self.report()
        self.assertEqual(report["summary"]["rust_whole_file_versions"]["unavailable"], 1)

    def test_link_text_and_fenced_examples_do_not_match_whole_file_records(self):
        """Link targets are not file bodies. Demonstrations are not review records."""
        self.write("wire.rs", "one")
        (self.root / "link.rs").symlink_to("one")
        digest = hashlib.sha256(b"one").hexdigest()
        self.write("audit.md", f"- Whole-file SHA-256 `link.rs` `{digest}`\n"
                               f"````text\n```\n- Whole-file SHA-256 `wire.rs` `{digest}`\n````\n"
                               f"~~~\n- Whole-file SHA-256 `wire.rs` `{digest}`\n~~~\n")
        self.git("add", ".")
        report = self.report()
        self.assertEqual(report["summary"]["rust_whole_file_versions"],
                         {"unavailable": 1, "unrecorded": 1})

    def test_bad_whole_file_record_cannot_silently_disappear(self):
        """Fail at the source line even for a record whose path has since retired."""
        self.write("audit.part-1.md", "# Review\n- Whole-file SHA-256 `old.rs` `abc`\n")
        self.git("add", ".")
        with self.assertRaisesRegex(ValueError, "audit.part-1.md:2"):
            self.report()

    def test_volume_must_remain_a_regular_file(self):
        """An indexed volume replaced by a link cannot provide audit text."""
        volume = self.write("audit.part-1.md", "original")
        self.git("add", "--", "audit.part-1.md")
        volume.unlink()
        volume.symlink_to("audit.md")
        with self.assertRaises(ValueError):
            self.report()

    def test_ledger_change_invalidates_reference_snapshot(self):
        """Retain the reference-source hash and decline a ledger changed during the scan."""
        original = rustdoc_scope.file_record

        def change_ledger(root, relative, entries):
            """Produce a valid file record, then replace the reference source text."""
            result = original(root, relative, entries)
            (root / "audit.md").write_text("a different reference source\n")
            return result

        with patch.object(rustdoc_scope, "file_record", side_effect=change_ledger):
            report = self.report()
        self.assertFalse(report["metadata_scan_complete"])
        self.assertFalse(report["ledger_observation_unchanged"])
        self.assertEqual(report["ledger_sha256"], hashlib.sha256(b"# Audit in progress\n").hexdigest())


class RepositoryManifests(unittest.TestCase):
    """Check library audit scope and manifest paths advertised by Cargo aliases."""

    def test_library_audit_includes_implicit_and_explicit_roots(self):
        """Include libraries beside fuzz binaries and custom roots outside src/.

        Read tracked manifests directly so excluded workspaces count even
        when their external path dependencies are unavailable to Cargo.
        """
        root = SCRIPT.parents[1]
        tracked = rustdoc_scope.index_entries(rustdoc_scope.git(root, "ls-files", "--stage", "-z"))
        expected = []
        for path in tracked:
            manifest = Path(path)
            if manifest.name != "Cargo.toml":
                continue
            data = tomllib.loads((root / manifest).read_text())
            package = data.get("package")
            if package is None:
                continue
            lib = data.get("lib", {})
            source = Path(os.path.normpath(manifest.parent / lib.get("path", "src/lib.rs"))).as_posix()
            if "lib" not in data and (not package.get("autolib", True) or source not in tracked):
                continue
            self.assertIn(source, tracked, path)
            name = lib.get("name", package["name"].replace("-", "_"))
            expected.append((name, path, source))

        ledger = (root / "docs/research/rustdoc-audit.md").read_text()
        header = "| Library target | Cargo manifest | Crate root |"
        self.assertEqual(ledger.count(header), 1)
        table = ledger.split(header)[1].strip().split("\n\n", 1)[0]
        rows = [tuple(cell.strip().strip("`") for cell in line.strip("|").split("|"))
                for line in table.splitlines()[1:]]
        self.assertCountEqual(rows, expected)

    def test_alias_manifest_paths_exist(self):
        """A root alias using --manifest-path must name a manifest in a clean checkout."""
        root = SCRIPT.parents[1]
        config = tomllib.loads((root / ".cargo/config.toml").read_text())
        for name, command in config.get("alias", {}).items():
            args = command.split() if isinstance(command, str) else command
            with self.subTest(alias=name):
                for i, arg in enumerate(args):
                    if arg == "--":
                        break
                    if arg == "--manifest-path":
                        self.assertLess(i + 1, len(args), "missing manifest path")
                        path = args[i + 1]
                    elif arg.startswith("--manifest-path="):
                        path = arg.split("=", 1)[1]
                    else:
                        continue
                    self.assertTrue((root / path).is_file(), path)


class IntegrationRegister(unittest.TestCase):
    """Check claims about current files in the checked-in main integration register."""

    def test_integration_keeps_the_original_review_queue(self):
        """Keep every incoming path and its merge-time digest, including pending reviews.

        The per-file check cannot see removed entries or a duplicate replacing
        another path. Bind this queue to the sorted pairs at a67cb483f so
        shallow checkouts can verify it without the historical Git objects.
        Review status, subsequent digests and row order can change independently.
        """
        register = SCRIPT.parents[1] / "docs/research/rustdoc-integration-status.json"
        files = json.loads(register.read_bytes())["files"]
        pairs = sorted((entry["path"], entry["merged_sha256"]) for entry in files)
        self.assertEqual(len(pairs), 115)
        self.assertEqual(len({path for path, _ in pairs}), len(pairs))
        payload = json.dumps(pairs, separators=(",", ":")).encode()
        self.assertEqual(
            hashlib.sha256(payload).hexdigest(),
            "43170a3e4d656f1d250b9393aa0fc95587e99a842c803cf0d44387664e16c5fe",
        )

    def test_current_reviews_match_the_reviewed_bytes(self):
        """A subsequent edit needs a reviewed digest or an explicit pending status."""
        root = SCRIPT.parents[1]
        register = root / "docs/research/rustdoc-integration-status.json"
        for entry in json.loads(register.read_bytes())["files"]:
            with self.subTest(path=entry["path"]):
                if entry["review_status"] == "full-current-file-review-pending":
                    continue
                self.assertEqual(entry["review_status"], "current-authored-file-reviewed-and-checked")
                observed = rustdoc_scope.file_content(root / entry["path"])
                self.assertEqual(observed["sha256"], entry["reviewed_sha256"])


if __name__ == "__main__":
    unittest.main()
