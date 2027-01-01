//! Exercise publication through the Linux parent and two real scalar workers.
//! Only the child gets a file size limit. Its stdout and stderr use pipes.

#![cfg(target_os = "linux")]

use std::fs;
use std::process::Command;

/// A short write followed by EFBIG must preserve the last successful TSV,
/// leave no staging file and allow a later run to publish the complete pair.
#[test]
fn failed_report_write_preserves_previous_measurements() {
    let directory = tempfile::tempdir().unwrap();
    let path = directory.path().join("results.tsv");
    let previous = b"previous measurements\n";
    fs::write(&path, previous).unwrap();
    let sweep = env!("CARGO_BIN_EXE_memory-sweep");
    let args = [
        "--operations-only",
        "--operations",
        "rational.add.checked",
        "--output",
        "results.tsv",
    ];
    let failed = Command::new("bash")
        .current_dir(directory.path())
        .args([
            "-c",
            r#"trap '' XFSZ; ulimit -f 1 || exit 125; exec "$@""#,
            "limit",
        ])
        .arg(sweep)
        .args(args)
        .output()
        .unwrap();
    let diagnostic = String::from_utf8_lossy(&failed.stderr);
    assert_eq!(failed.status.code(), Some(1), "{diagnostic}");
    assert!(diagnostic.contains("write results.tsv"), "{diagnostic}");
    assert!(failed.stdout.is_empty());
    assert_eq!(fs::read(&path).unwrap(), previous);
    assert_eq!(fs::read_dir(directory.path()).unwrap().count(), 1);

    let retry = Command::new(sweep)
        .current_dir(directory.path())
        .args(args)
        .output()
        .unwrap();
    assert!(retry.status.success(), "{retry:?}");
    assert_eq!(fs::read(path).unwrap(), retry.stdout);
    let report = String::from_utf8(retry.stdout).unwrap();
    assert!(report.len() > 1024);
    let mut rows = report.lines();
    assert!(rows.next().unwrap().starts_with("library\tworkload\t"));
    for library in ["exactCorelib", "Hyper"] {
        let row = rows.next().unwrap();
        assert!(row.starts_with(&format!(
            "{library}\trational.add.checked\tstreaming\t1\t2\t2\t"
        )));
    }
    assert!(rows.next().is_none());
}
