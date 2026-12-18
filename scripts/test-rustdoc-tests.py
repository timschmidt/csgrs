"""Exercise the expanded test inventory. Run with RUSTUP_TOOLCHAIN=nightly."""

from pathlib import Path
import subprocess
import tempfile
import unittest

from check_rustdoc_tests import test_coverage


class IntegrationSummaries(unittest.TestCase):
    """Guard crate documentation when Cargo builds an empty feature-gated harness."""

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
            cls.listing = subprocess.check_output([binary, "--list"], text=True)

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

    def test_incomplete_test_list(self):
        """Reject filtered, truncated, concatenated and miscounted executable listings."""
        for listing in ("", "blank: test\n\n1 test, 0 benchmarks\n",
                        self.listing.split("\n\n")[0], self.listing * 2,
                        self.listing.replace("9 tests", "8 tests"),
                        self.listing.replace("ignored: test", "ignored: benchmark")):
            with self.subTest(listing=listing), self.assertRaises(ValueError):
                test_coverage(self.expansion, test_list=listing)


if __name__ == "__main__":
    unittest.main()
