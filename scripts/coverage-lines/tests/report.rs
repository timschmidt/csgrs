//! Exercise line coverage and Rustdoc inventory commands on the same source fixture.

use std::{
    io::Write,
    path::Path,
    process::{Command, Output, Stdio},
};

/// Run the reporter on a synthetic LLVM listing with the fixture's library depfile.
fn report(options: &[&str], listing: &str, threshold: &str) -> Output {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixture");
    run_with_input(
        Command::new(env!("CARGO_BIN_EXE_coverage-lines"))
            .args(options)
            .args([&root, &root, &root.join("dependencies.txt")])
            .arg(threshold),
        listing,
    )
}

/// Close stdin after the supplied listing or path stream and collect both channels.
fn run_with_input(command: &mut Command, input: &str) -> Output {
    let mut child = command
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    child
        .stdin
        .take()
        .unwrap()
        .write_all(input.as_bytes())
        .unwrap();
    child.wait_with_output().unwrap()
}

/// The fixture has eight declarations outside blocks, including gated modules.
/// An unrecognized switch must never silently select the narrower inventory.
#[test]
fn rustdoc_scope_is_explicit() {
    let binary = env!("CARGO_BIN_EXE_rustdoc-locals");
    let source = "tests/fixture/src/lib.rs\0";
    let local = run_with_input(&mut Command::new(binary), source);
    assert!(local.status.success());
    assert_eq!(
        local.stdout,
        b"0/0 block-local declarations have literal documentation\n"
    );
    let all = run_with_input(Command::new(binary).arg("--all-items"), source);
    assert!(all.status.success());
    assert_eq!(
        all.stdout,
        b"8/8 parsed declarations have literal documentation\n"
    );
    for args in [&["--all"][..], &["--all-items", "--all-items"]] {
        let result = Command::new(binary).args(args).output().unwrap();
        assert_eq!(result.status.code(), Some(2));
        assert!(result.stdout.is_empty());
    }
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
    let passed = report(&[], &listing, "75");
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
    assert!(!report(&[], &listing, "75.001").status.success());
}

/// Both no data and invalid thresholds must fail explicitly at the CLI.
#[test]
fn empty_reports_and_invalid_thresholds_cannot_pass() {
    for threshold in ["0", "95"] {
        let result = report(&[], "", threshold);
        assert!(!result.status.success());
        assert!(String::from_utf8(result.stderr)
            .unwrap()
            .contains("no mapped executable"));
    }
    for threshold in ["NaN", "-1", "100.1", "disabled"] {
        assert!(!report(&[], "", threshold).status.success());
    }
}

/// LLVM abbreviates large counts in display text. Reject signs and
/// exponents even if a general-purpose numeric parser accepts them.
#[test]
fn recognizes_display_counts_and_rejects_malformed_measurements() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixture/src/lib.rs");
    let listing = |count: &str| format!("{}:\n4|{count}|fn before() {{}}\n", root.display());
    assert!(report(&[], &listing("1.02k"), "100").status.success());
    for count in ["1.58M", "2G", "18446744073709551615"] {
        assert!(report(&[], &listing(count), "100").status.success());
    }
    for count in [
        "unknown",
        "NaNM",
        "-1",
        "+7",
        "+2k",
        "1e2k",
        "8.3E-1M",
        ".5G",
        "1.k",
        "0.0k",
        "1..2T",
        "18446744073709551616",
        &format!("{}k", "9".repeat(400)),
        &format!("0.{}1k", "0".repeat(400)),
    ] {
        let output = report(&[], &listing(count), "0");
        assert!(!output.status.success(), "{count}");
        assert!(output.stdout.is_empty());
        assert!(String::from_utf8(output.stderr)
            .unwrap()
            .contains("invalid LLVM execution count"));
    }
}

/// Two objects name the same production line differently. Credit its later
/// hit exactly once and keep the missed line, excluding the cfg(test) body.
#[test]
fn lcov_unions_physical_lines_across_path_spellings() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixture");
    let record =
        |name, counts| format!("SF:{}\n{counts}\nend_of_record\n", root.join(name).display());
    let listing = record("src/lib.rs", "DA:4,0\nDA:13,1\nDA:17,0")
        + &record("src/../src/lib.rs", "DA:4,9");
    let output = report(&["--lcov"], &listing, "50");
    assert!(output.status.success(), "{:?}", output.stderr);
    assert_eq!(
        String::from_utf8(output.stdout)
            .unwrap()
            .lines()
            .last()
            .unwrap()
            .split_whitespace()
            .collect::<Vec<_>>(),
        ["TOTAL", "2", "1", "1", "50.00%"]
    );
    for invalid in [
        "DA:4",
        "DA:4,x",
        "DA:0,1",
        "DA:1000,1",
        "DA:4,+7",
        "DA:4,1.02k",
    ] {
        let input = listing.clone() + &record("src/lib.rs", invalid);
        assert!(
            !report(&["--lcov"], &input, "0").status.success(),
            "{invalid}"
        );
    }
}

/// A path can enter the crate through its parent. Its missed definition
/// must lower the total even when the direct spelling has only hits.
#[test]
fn lcov_resolves_source_aliases_before_filtering_the_crate() {
    let tests = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests");
    let direct = tests.join("fixture/src/lib.rs");
    let alias = tests.join("../tests/fixture/src/lib.rs");
    let listing = format!(
        "SF:{}\nDA:4,1\nend_of_record\nSF:{}\nDA:17,0\nend_of_record\n",
        direct.display(),
        alias.display()
    );
    let output = report(&["--lcov"], &listing, "50");
    assert!(output.status.success(), "{:?}", output.stderr);
    assert_eq!(
        String::from_utf8(output.stdout)
            .unwrap()
            .lines()
            .last()
            .unwrap()
            .split_whitespace()
            .collect::<Vec<_>>(),
        ["TOTAL", "2", "1", "1", "50.00%"]
    );
    assert!(!report(&["--lcov"], &listing, "50.001").status.success());
}

/// Even if every valid mapping is a hit, an invalid index must prevent
/// the CLI from printing a passing summary.
fn reject_annotated_index(index: &str) {
    let source = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixture/src/lib.rs");
    let listing = format!(
        "{}:\n4|1|fn before() {{}}\n{index}|0|fn after() {{}}\n",
        source.display()
    );
    let output = report(&[], &listing, "100");
    assert!(!output.status.success());
    assert!(output.stdout.is_empty());
    assert!(String::from_utf8(output.stderr)
        .unwrap()
        .contains("invalid source line"));
}

/// A decimal line number beyond the host index range is still a measurement.
#[test]
fn annotated_line_number_overflow_invalidates_the_report() {
    reject_annotated_index("18446744073709551616");
}

/// Treat a signed negative index as malformed source data.
#[test]
fn negative_annotated_line_number_invalidates_the_report() {
    reject_annotated_index("-1");
}
