"""Exercise the expanded test inventory. Run with RUSTUP_TOOLCHAIN=nightly."""

import subprocess
import unittest

from check_rustdoc_tests import test_coverage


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


if __name__ == "__main__":
    unittest.main()
