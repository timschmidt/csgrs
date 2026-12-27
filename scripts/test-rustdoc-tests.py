"""Check test registration and paired compiler output. Run with RUSTUP_TOOLCHAIN=nightly."""

import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

from check_rustdoc_fields import field_coverage
from check_rustdoc_items import item_coverage
from check_rustdoc_tests import libtest_names, test_coverage
from document_rustdoc_generated import reference


class IntegrationSummaries(unittest.TestCase):
    """Check doc comments omitted from ordinary library inventories."""

    def test_numeric_brackets_in_doc_comments(self):
        """Catch accidental Rust paths in intervals, knot lists and matrix indices.

        Rustdoc omits registered tests even with cfg(test). Render each
        candidate comment block on its own item, so Markdown handles code
        spans, escapes and explicit links. Ordinary item paths cannot be
        resolved outside their crate and are checked in the real builds.
        """
        root = Path(__file__).resolve().parents[1]
        paths = subprocess.check_output(
            ["git", "ls-files", "-z", "--", "*.rs"], cwd=root, text=True,
        ).split("\0")
        blocks = re.compile(r"(?m)(?:^[ \t]*//(?:!|/(?!/))[^\n]*\n)+")
        numeric = re.compile(r"\[\d+,")
        lines = ["/// A bare interval [2,3].", "pub fn broken() {}",
                 "/// A span `[2,3]` and a [2,3](#valid) link.", "pub fn valid() {}"]
        locations = {1: "control", 3: "valid"}
        for name in filter(None, paths):
            source = (root / name).read_text(encoding="utf-8")
            if not numeric.search(source):
                continue
            for block in blocks.finditer(source + "\n"):
                if not numeric.search(block[0]):
                    continue
                start = source.count("\n", 0, block.start()) + 1
                for offset, line in enumerate(block[0].splitlines()):
                    lines.append("///" + line.lstrip()[3:])
                    locations[len(lines)] = f"{name}:{start + offset}"
                lines.append(f"pub fn example_{len(lines)}() {{}}")
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run(
                ["rustdoc", "--edition=2024", "--crate-name", "notation",
                 "--error-format=json", "-W", "rustdoc::broken_intra_doc_links",
                 "-o", directory, "-"],
                input="\n".join(lines), text=True, capture_output=True, check=True,
            )
        broken = []
        for message in map(json.loads, result.stderr.splitlines()):
            if (message.get("code") or {}).get("code") != "rustdoc::broken_intra_doc_links":
                continue
            if re.search(r"unresolved link to `\d+,", message["message"]):
                span = next(s for s in message["spans"] if s["is_primary"])
                broken.append(locations[span["line_start"]])
        self.assertIn("control", broken, "rustdoc did not diagnose the bare interval")
        broken.remove("control")
        self.assertFalse(broken, "quote mathematical brackets with backticks in " + ", ".join(broken))

    def test_summary_precedes_crate_gate(self):
        """Rustdoc drops inner comments following a false crate-level cfg."""
        root = Path(__file__).resolve().parents[1]
        sources = [*root.glob("tests/*.rs"), *root.glob("crates/**/tests/*.rs")]
        misplaced = []
        for source in sorted(sources):
            if not (source.parents[1] / "Cargo.toml").is_file():
                continue
            lines = source.read_text(encoding="utf-8").splitlines()
            for line in lines:
                if line.startswith("//!") and line[3:].strip():
                    break
                if line.startswith("#![cfg("):
                    if any(comment.startswith("//!") for comment in lines):
                        misplaced.append(str(source.relative_to(root)))
                    break
        self.assertEqual(misplaced, [], "move //! summaries above #![cfg(...)]")


class ExpandedTests(unittest.TestCase):
    """Check function documentation independently of generated descriptors."""

    @classmethod
    def setUpClass(cls):
        """Expand a small crate with duplicate short names and mixed attributes."""
        source = r'''
macro_rules! case {
    ($doc:expr) => {
        #[test]
        #[doc = $doc]
        fn sample() {}
    }
}
mod generated {
    case!(r#"Check the "]" delimiter."#);
}
mod authored {
    /// Check the panic message.
    #[test]
    #[should_panic(expected = "message with [brackets] to match in an expected error")]
    pub fn sample() { panic!() }
}
mod missing {
    #[test]
    fn sample() { let _ = "/// A string in the body."; }
    /// An unrelated function.
    fn helper() {}
}
#[test] #[doc(hidden)] fn hidden() {}
#[test] #[doc = "  "] fn blank() {}
#[test] #[ignore = "/// reason"] fn ignored() {}
/** Check a block comment. */
#[test] fn block() {}
#[test] #[doc = "First
second"] fn multiline() {}
#[test] #[doc = "\n\t"] fn whitespace() {}
'''
        compiler = subprocess.run(
            ["rustc", "--edition=2024", "--test", "-Zunpretty=expanded", "-"],
            input=source, capture_output=True, text=True,
        )
        if compiler.returncode:
            raise RuntimeError(compiler.stderr)
        cls.expansion = compiler.stdout
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory) / "fixtures"
            subprocess.run(
                ["rustc", "--edition=2024", "--test", "-", "-o", binary],
                input=source, capture_output=True, text=True, check=True,
            )
            cls.text_listing = subprocess.check_output([binary, "--list"], text=True)
            cls.listing = subprocess.check_output(
                [binary, "--list", "-Z", "unstable-options", "--format=json"], text=True,
            )

    def test_only_attached_prose_counts(self):
        """Keep separate module identities and count ignored tests too."""
        rows = test_coverage(self.expansion)
        self.assertEqual(len(rows), 9)
        self.assertEqual({name for name, _, _, documented in rows if documented},
                         {"authored::sample", "generated::sample", "block", "multiline"})
        self.assertTrue(all(source == "<anon>" and line > 0 for _, source, line, _ in rows))

    def test_incomplete_expansion(self):
        """Reject missing descriptors, missing harnesses and unrelated functions."""
        for broken in ("", self.expansion.split("#[rustc_main]")[0],
                       self.expansion.replace("name: test::StaticTestName", "other", 1),
                       self.expansion.replace("source_file:", "other:", 1),
                       self.expansion.replace("assert_test_result(blank()", "assert_test_result(other()"),
                       self.expansion.replace("fn hidden(", "fn unrelated(")):
            with self.subTest(length=len(broken)), self.assertRaises(ValueError):
                test_coverage(broken)

    def test_harness_entry_points(self):
        """Both the minimum and current compilers must account for duplicate names."""
        for entry in ("test_main_static", "test_main_env_args"):
            expansion = self.expansion.replace("test_main_static", entry).replace("test_main_env_args", entry)
            with self.subTest(entry=entry):
                self.assertEqual(len(test_coverage(expansion)), 9)
                with self.assertRaises(ValueError):
                    test_coverage(expansion.replace("&sample", "&missing", 1))

    def test_compiled_names(self):
        """Match the executable even when multiple modules register the same short name."""
        self.assertEqual(len(test_coverage(self.expansion, test_list=self.listing)), 9)
        # The static entry point still contains three references to &sample.
        for alternate in ("authored::sample", "other::sample"):
            broken = self.expansion.replace("missing::sample", alternate)
            with self.subTest(alternate=alternate), self.assertRaisesRegex(ValueError, "missing::sample"):
                test_coverage(broken, test_list=self.listing)

    def test_swapped_targets(self):
        """Identical qualified names in different targets cannot vouch for each other's docs."""
        with tempfile.TemporaryDirectory() as directory:
            sources = [Path(directory) / package / "readme.rs" for package in ("first", "second")]
            for source in sources:
                source.parent.mkdir()
                source.write_text("/// Exercise the documented command.\n#[test] fn quickstart() {}\n")
            binary = Path(directory) / "readme"
            subprocess.run(["rustc", "--test", sources[0], "-o", binary], check=True)
            listing = subprocess.check_output(
                [binary, "--list", "-Z", "unstable-options", "--format=json"], text=True,
            )
            for source in sources:
                expansion = subprocess.check_output(
                    ["rustc", "--test", "-Zunpretty=expanded", source], text=True,
                )
                if source == sources[0]:
                    self.assertEqual(test_coverage(expansion, test_list=listing),
                                     [("quickstart", str(source), 2, True)])
                else:
                    with self.assertRaisesRegex(ValueError, "quickstart"):
                        test_coverage(expansion, test_list=listing)

    def test_registration_identity(self):
        """Reject shifted spans and swapped ignore flags even when all counts agree."""
        rows = list(map(json.loads, self.listing.splitlines()))

        def check(events):
            """Serialize complete discovery records as libtest does."""
            test_coverage(self.expansion, test_list="\n".join(map(json.dumps, events)))

        first = rows[1]
        for field in ("start_line", "start_col", "end_line", "end_col"):
            for value in (first[field] + 1, True, None):
                changed = [rows[0], dict(first, **{field: value}), *rows[2:]]
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    check(changed)
        swapped = [dict(row, ignore=not row["ignore"]) if row.get("name") in ("blank", "ignored")
                   else row for row in rows]
        with self.assertRaisesRegex(ValueError, "ignored"):
            check(swapped)

    def test_escaped_path(self):
        """Compare the decoded filename, including quotes and literal backslashes."""
        path = 'a "quoted" directory\\readme.rs'
        escaped = json.dumps(path)
        rows = test_coverage(self.expansion.replace('"<anon>"', escaped),
                             test_list=self.listing.replace('"<anon>"', escaped))
        self.assertEqual({source for _, source, _, _ in rows}, {path})

    def test_incomplete_discovery(self):
        """Require one nonempty test suite and exact totals, including ignored tests."""
        rows = list(map(json.loads, self.listing.splitlines()))
        filtered = [rows[0], rows[1], dict(rows[-1], tests=1, total=1, ignored=int(rows[1]["ignore"]))]
        invalid = [[], filtered, rows[1:], rows[:-1], rows * 2, rows[:1] + rows[2:]]
        for change in (dict(type="bench"), dict(event="started"), dict(ignore=0)):
            invalid.append([rows[0], rows[1] | change, *rows[2:]])
        for change in (dict(event="discovery"), dict(tests=8), dict(benchmarks=1),
                       dict(ignored=0), dict(total=8), dict(ignored=True)):
            invalid.append([*rows[:-1], rows[-1] | change])
        for broken in invalid:
            with self.subTest(length=len(broken)), self.assertRaises(ValueError):
                test_coverage(self.expansion, test_list="\n".join(map(json.dumps, broken)))
        duplicate = "\n".join(map(json.dumps, rows)).replace('"name":', '"name":"first","name":', 1)
        for broken in (duplicate, self.text_listing, self.listing + "[]", "null"):
            with self.assertRaises(ValueError):
                test_coverage(self.expansion, test_list=broken)

    def test_incomplete_test_list(self):
        """Keep stable WASI name inventories strict about framing and totals."""
        for listing in ("",
                        self.text_listing.split("\n\n")[0], self.text_listing * 2,
                        self.text_listing.replace("9 tests", "8 tests"),
                        self.text_listing.replace("ignored: test", "ignored: benchmark")):
            with self.subTest(listing=listing), self.assertRaises(ValueError):
                libtest_names(listing)


WRAPPER = Path(__file__).with_name("paired_rustdoc.py").resolve()
AXIS = """
/// Coordinates stored as unsigned words.
pub mod left {
    /// Slot in this coordinate space.
    #[derive(PartialEq, Eq)]
    pub struct Slot(pub usize);
}
/// Coordinates stored as signed words.
pub mod right {
    /// Slot in this coordinate space.
    #[derive(PartialEq, Eq)]
    pub struct Slot(pub isize);
}
"""
OWNER = """
/// Native storage.
pub mod storage {
    USE_SLOT
    /// Mathematical representation.
    #[derive(PartialEq, Eq)]
    pub struct Cell {
        /// Coordinate slot.
        pub value: Slot,
    }
}
#[doc(inline)]
pub use storage::Cell as Export;
"""
ALIAS = """
/// Selected coordinate representation.
#[cfg(left)]
pub type Slot = usize;
/// Selected coordinate representation.
#[cfg(not(left))]
pub type Slot = isize;
""" + OWNER.replace("USE_SLOT", "use crate::Slot;")
EXTERNAL = OWNER.replace("USE_SLOT", """
    #[cfg(left)]
    use axis::left::Slot;
    #[cfg(not(left))]
    use axis::right::Slot;
""")


class PayloadInventoryTests(unittest.TestCase):
    """Exercise the compiler's omission markers and the full declarations together."""

    def test_hidden_fields_and_variants(self):
        """Without hidden items both checkers once passed despite seven missing comments."""
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            source = root / "payload.rs"
            source.write_text("""//! Inventory controls.
/// Named record.
pub struct Named {
    /// Lower endpoint.
    pub lo: u32,
    #[doc(hidden)]
    pub hi: u32,
}
/// Tuple record.
pub struct Edges(#[doc(hidden)] u8, /// Exposed endpoint.
                 u8);
/// Alternative storage.
pub union Word {
    /// Full value.
    pub bits: u64,
    #[doc(hidden)]
    pub low: u32,
}
/// Tagged descriptor.
pub enum Tag {
    /// Visible tag.
    Visible,
    #[doc(hidden)]
    Missing(u8),
    /// Named form.
    Record { #[doc(hidden)] key: u8 },
    /// Tuple form.
    Other(#[doc(hidden)] u8),
}
""")
            build = ["rustdoc", "--edition=2024", "--crate-type=lib", "--document-private-items",
                     "-Zunstable-options", "--output-format=json", source, "-o", root]
            subprocess.run(build, check=True)
            report = root / "payload.json"
            partial = json.loads(report.read_bytes())
            for check in (item_coverage, field_coverage):
                with self.assertRaisesRegex(ValueError, "--document-hidden-items"):
                    check(partial, set())

            report.unlink()
            subprocess.run([*build, "--document-hidden-items"], check=True)
            complete = json.loads(report.read_bytes())
            fields, errors = field_coverage(complete, set())
            self.assertEqual((fields, len(errors)), (9, 6))
            coverage = item_coverage(complete, set())
            self.assertCountEqual(
                [(row["kind"], row["name"]) for row in coverage["missing"]],
                [("struct_field", name) for name in ("0", "0", "0", "hi", "low", "key")]
                + [("variant", "Missing")],
            )


class BuildPairTests(unittest.TestCase):
    """Keep defining and inlined signatures fixed while the selected type changes."""

    def setUp(self):
        """Use isolated inventory and HTML outputs, without downloading dependencies."""
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.root = Path(work.name)
        self.source = self.root / "samples.rs"
        self.inventories = self.root / "inventories"
        self.inventories.mkdir()
        self.output = self.root / "annotated"

    def build(self, side, *extra, success=True):
        """Run the Cargo wrapper with explicit crate, target paths and configuration."""
        inventory = self.inventories / side
        inventory.mkdir(exist_ok=True)
        result = subprocess.run(
            [sys.executable, WRAPPER, "--edition=2021", "--crate-name", "samples",
             "--crate-type", "lib", "--document-private-items", "--document-hidden-items",
             "-Zunstable-options", "-Dwarnings", "--cfg", side, *extra,
             self.source, "-o", self.root / side],
            env=dict(os.environ, RUSTDOC_INVENTORIES=str(inventory)),
            capture_output=True, text=True,
        )
        if success:
            self.assertEqual(result.returncode, 0, result.stderr)
        else:
            self.assertNotEqual(result.returncode, 0)
        return inventory / "samples.json"

    def check_pair(self, *extra):
        """Cross both inventories, then replace just one page in an otherwise correct tree."""
        left = self.build("left", *extra)
        right = self.build("right", *extra)
        self.assertNotEqual(left.read_bytes(), right.read_bytes())
        for side, correct, other in (("left", left, right), ("right", right, left)):
            tree = self.root / side
            for exports in (False, True):
                with self.subTest(side=side, exports=exports):
                    notes = reference([correct], tree, exports=exports, annotated_root=self.output)
                    self.assertIn("samples::storage::Cell", notes)
                    self.assertEqual("samples::Export" in notes, exports)
                    self.assertEqual(notes, reference([correct], tree, exports=exports,
                                                      verify_annotated_root=self.output))
                    shutil.rmtree(self.output)
                    with self.assertRaisesRegex(ValueError, "inventory"):
                        reference([other], tree, exports=exports, annotated_root=self.output)
                    self.assertFalse(self.output.exists())
        for page in ("storage/struct.Cell.html", "struct.Export.html", "storage/index.html"):
            original = self.root / "left/samples" / page
            backup = original.read_bytes()
            shutil.copyfile(self.root / "right/samples" / page, original)
            with self.subTest(page=page), self.assertRaisesRegex(ValueError, "inventory"):
                reference([left], self.root / "left", exports=True, annotated_root=self.output)
            self.assertFalse(self.output.exists())
            original.write_bytes(backup)

    def test_changed_alias_target(self):
        """A local alias keeps its link title even when its scalar representation changes."""
        self.source.write_text(ALIAS)
        self.check_pair()

    def test_unlinked_namesakes(self):
        """A dependency without a documentation URL prints both types simply as Slot."""
        axis = self.root / "axis.rs"
        axis.write_text(AXIS)
        library = self.root / "libaxis.rlib"
        subprocess.run(["rustc", "--edition=2021", "--crate-type=lib", axis, "-o", library], check=True)
        self.source.write_text(EXTERNAL)
        self.check_pair("--extern", f"axis={library}")

    def test_failed_build_and_stale_destinations(self):
        """No inventory escapes failed rendering. Never overwrite either prior output."""
        self.source.write_text(ALIAS)
        failed = self.build("left", "--html-in-header", self.root / "missing.html", success=False)
        self.assertFalse(failed.exists())
        self.assertEqual(list(failed.parent.iterdir()), [])
        report = self.build("right")
        inventory = report.read_bytes()
        page = self.root / "right/samples/index.html"
        original = page.read_bytes()
        report.unlink()
        self.build("right", success=False)
        self.assertFalse(report.exists())
        self.assertEqual(page.read_bytes(), original)
        report.write_bytes(inventory)
        shutil.rmtree(self.root / "right")
        self.build("right", success=False)
        self.assertEqual(report.read_bytes(), inventory)
        self.assertFalse(page.exists())


if __name__ == "__main__":
    unittest.main()
