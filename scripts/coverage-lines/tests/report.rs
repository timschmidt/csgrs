//! Exercise the report executable with LLVM-style annotations and ordinary library dep-info.

use std::{
    io::Write,
    path::Path,
    process::{Command, Output, Stdio},
};

/// Execute the public CLI against the fixture with source text supplied on stdin.
fn report(listing: &str, threshold: &str) -> Output {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixture");
    let mut child = Command::new(env!("CARGO_BIN_EXE_coverage-lines"))
        .args([&root, &root, &root.join("dependencies.txt")])
        .arg(threshold)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    child
        .stdin
        .take()
        .unwrap()
        .write_all(listing.as_bytes())
        .unwrap();
    child.wait_with_output().unwrap()
}

/// One of four mapped production lines misses. Test-only, repeated and external
/// rows must neither inflate the denominator nor conceal the missed definition.
#[test]
fn preserves_production_after_tests_and_counts_shared_lines_once() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixture");
    let source = root.join("src/lib.rs");
    let mut listing = format!("{}:\n", source.display());
    for (index, line) in include_str!("fixture/src/lib.rs").lines().enumerate() {
        if line.contains("fn ") {
            let count = usize::from(!line.contains("fn after") && !line.contains("fn before"));
            listing.push_str(&format!("{}|{count}|{line}\n", index + 1));
        }
    }
    // The second object covers a previously missed line of the first.
    listing += &listing.replace("0|fn before", "1|fn before");
    listing.push_str(&format!(
        "{}:\n1|1|foreign\n",
        root.join("src/test_only.rs").display()
    ));
    listing.push_str("/other/crate/src/lib.rs:\n1|1|fn dependency() {}\n");
    let passed = report(&listing, "75");
    assert!(passed.status.success(), "{:?}", passed.stderr);
    let text = String::from_utf8(passed.stdout).unwrap();
    assert_eq!(
        text.lines()
            .last()
            .unwrap()
            .split_whitespace()
            .collect::<Vec<_>>(),
        ["TOTAL", "4", "3", "1", "75.00%"]
    );
    assert!(!report(&listing, "75.001").status.success());
}

/// Both no data and invalid thresholds must fail explicitly at the CLI.
#[test]
fn empty_reports_and_invalid_thresholds_cannot_pass() {
    for threshold in ["0", "95"] {
        let result = report("", threshold);
        assert!(!result.status.success());
        assert!(String::from_utf8(result.stderr)
            .unwrap()
            .contains("no mapped executable"));
    }
    for threshold in ["NaN", "-1", "100.1", "disabled"] {
        assert!(!report("", threshold).status.success());
    }
}

/// LLVM abbreviates large counts. An unrecognized token must fail the report.
#[test]
fn recognizes_display_counts_and_rejects_malformed_measurements() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixture/src/lib.rs");
    let listing = |count: &str| format!("{}:\n4|{count}|fn before() {{}}\n", root.display());
    assert!(report(&listing("1.02k"), "100").status.success());
    for count in ["unknown", "NaNM", "-1"] {
        let output = report(&listing(count), "0");
        assert!(!output.status.success());
        assert!(String::from_utf8(output.stderr)
            .unwrap()
            .contains("invalid LLVM execution count"));
    }
}
