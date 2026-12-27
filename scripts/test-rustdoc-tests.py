"""Exercise the expanded test inventory. Run with RUSTUP_TOOLCHAIN=nightly."""

import json
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

from check_rustdoc_tests import libtest_names, test_coverage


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


if __name__ == "__main__":
    unittest.main()
