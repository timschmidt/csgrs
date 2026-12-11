//! Render authored benchmark groups from the stored Criterion mean for each listed row.

use super::{criterion_dir, mean_estimate, read_json};
use crate::benchmark_report::Section;
use std::{io, path::Path};

/// One authored benchmark row and its explanatory text.
///
/// The name selects an on-disk estimate within its group; neither string is escaped
/// for Markdown or checked against Criterion registration.
pub struct BenchDoc {
    /// Benchmark path component and verbatim output label within the group.
    pub name: &'static str,
    /// Authored measurement description inserted verbatim into a Markdown table cell.
    pub description: &'static str,
}

/// One ordered group of benchmark rows for the per-binary catalogue.
///
/// This metadata does not register or execute benchmarks. Names and descriptions
/// are trusted text rather than validated Criterion identifiers.
pub struct BenchGroupDoc {
    /// Group path component below the Criterion directory and verbatim heading.
    pub name: &'static str,
    /// Authored group explanation inserted verbatim below the heading.
    pub description: &'static str,
    /// Fixed rows in display order. An empty slice renders only the group description
    /// for workloads whose individual names are supplied at run time.
    pub benches: &'static [BenchDoc],
}

/// Update one benchmark executable’s section of the crate catalogue. Group and row
/// names are trusted Criterion path components and Markdown labels. A missing estimate
/// produces an unmeasured row. A malformed file or unusable mean aborts publication.
/// Existing UTF-8 and marker structure must validate before replacement. Callers
/// coordinating other sections must serialize edits. On WASI existing reports are
/// updated in place after validation. Stored measurements may come from an earlier run.
pub fn write_binary_report(
    root: &Path,
    crate_title: &str,
    bench_binary: &str,
    description: &str,
    groups: &[BenchGroupDoc],
) -> io::Result<()> {
    publish(
        &root.join("benchmarks.md"),
        &criterion_dir(root, root),
        crate_title,
        bench_binary,
        description,
        groups,
    )
}

/// Assemble all rows before asking the shared section writer to update the destination.
fn publish(
    path: &Path,
    criterion: &Path,
    crate_title: &str,
    bench_binary: &str,
    description: &str,
    groups: &[BenchGroupDoc],
) -> io::Result<()> {
    let begin = format!("<!-- BEGIN {bench_binary} -->");
    let end = format!("<!-- END {bench_binary} -->");
    let mut out = String::new();
    out.push_str(&begin);
    out.push('\n');
    out.push_str(&format!("## `{bench_binary}`\n\n"));
    out.push_str(description);
    out.push_str("\n\n");

    for group in groups {
        out.push_str(&format!("### `{}`\n\n", group.name));
        out.push_str(group.description);
        out.push_str("\n\n");
        if group.benches.is_empty() {
            continue;
        }
        out.push_str("| Benchmark output | Mean | Mean confidence interval | What it measures |\n");
        out.push_str("| --- | ---: | ---: | --- |\n");
        for bench in group.benches {
            let path = criterion
                .join(group.name)
                .join(bench.name)
                .join("new/estimates.json");
            let (mean, interval) = match read_json(&path)? {
                Some(value) => {
                    let estimate = mean_estimate(&value).ok_or_else(|| {
                        io::Error::new(
                            io::ErrorKind::InvalidData,
                            format!("missing or invalid mean in {}", path.display()),
                        )
                    })?;
                    (
                        format_duration(estimate.nanos),
                        estimate.interval_text(format_duration),
                    )
                }
                None => ("no estimate".to_owned(), "-".to_owned()),
            };
            out.push_str(&format!(
                "| `{}/{}` | {} | {} | {} |\n",
                group.name, bench.name, mean, interval, bench.description
            ));
        }
        out.push('\n');
    }

    out.push_str(&end);
    out.push('\n');
    Section::Binary {
        begin: &begin,
        end: &end,
    }
    .write(path, crate_title, &out)
}

/// Display nanoseconds with two decimals below 1,000 and three in larger units.
///
/// Successive thresholds at 1,000, 1,000,000 and 1,000,000,000 select ns, us, ms and
/// s. This rounds only report text, not authoritative geometry. Callers supply
/// validated nonnegative estimates and bounds.
fn format_duration(nanos: f64) -> String {
    if nanos < 1_000.0 {
        format!("{nanos:.2} ns")
    } else if nanos < 1_000_000.0 {
        format!("{:.3} us", nanos / 1_000.0)
    } else if nanos < 1_000_000_000.0 {
        format!("{:.3} ms", nanos / 1_000_000.0)
    } else {
        format!("{:.3} s", nanos / 1_000_000_000.0)
    }
}

/// Per-binary publication fixtures with isolated estimates and existing report bytes.
#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    /// One authored row with a predictable on-disk Criterion path.
    const GROUPS: &[BenchGroupDoc] = &[BenchGroupDoc {
        name: "g",
        description: "group",
        benches: &[BenchDoc {
            name: "b",
            description: "case",
        }],
    }];

    /// Independent report and estimate roots within a writable WASI preopen or native temp directory.
    fn fixture() -> tempfile::TempDir {
        tempfile::tempdir_in(
            std::env::var_os("TMPDIR")
                .map(std::path::PathBuf::from)
                .unwrap_or_else(std::env::temp_dir),
        )
        .unwrap()
    }

    /// Exercise the production file-to-file publication path with deterministic directory selection.
    fn refresh(root: &Path) -> io::Result<()> {
        publish(
            &root.join("benchmarks.md"),
            root,
            "Fixture",
            "probe",
            "description",
            GROUPS,
        )
    }

    /// Invalid JSON, unrelated statistics, and unusable means must leave the prior report intact.
    #[test]
    fn invalid_estimates_preserve_catalog() {
        let dir = fixture();
        let root = dir.path();
        let new = root.join("g/b/new");
        fs::create_dir_all(&new).unwrap();
        let report = root.join("benchmarks.md");
        fs::write(&report, "previous report\n").unwrap();
        for json in [
            r#"{"mean":{"point_estimate":1,"lower_bound":1,"upper_bound":1}}garbage"#,
            r#"{"mean":{"point_estimate":null},"median":{"point_estimate":11,"lower_bound":8,"upper_bound":12}}"#,
            r#"{"mean":{"point_estimate":"11"}}"#,
            r#"{"mean":{"point_estimate":-1}}"#,
            r#"{"mean":{"point_estimate":1e999}}"#,
        ] {
            fs::write(new.join("estimates.json"), json).unwrap();
            assert_eq!(
                refresh(root).unwrap_err().kind(),
                io::ErrorKind::InvalidData,
                "{json}"
            );
            assert_eq!(fs::read(&report).unwrap(), b"previous report\n");
        }
    }

    /// Bad marker pairs and invalid UTF-8 preserve every existing byte on failure.
    #[test]
    fn damaged_catalog_is_never_reinitialized() {
        let dir = fixture();
        let report = dir.path().join("benchmarks.md");
        for bytes in [
            &b"\xff"[..],
            b"<!-- BEGIN probe -->\nmanual tail\n",
            b"<!-- END probe -->\nmanual tail\n",
            b"<!-- BEGIN probe -->\n<!-- END probe -->\n<!-- BEGIN probe -->\n<!-- END probe -->",
        ] {
            fs::write(&report, bytes).unwrap();
            assert_eq!(
                refresh(dir.path()).unwrap_err().kind(),
                io::ErrorKind::InvalidData
            );
            assert_eq!(fs::read(&report).unwrap(), bytes);
        }
    }

    /// Preserve Markdown around the unique marked section and display only statistics recorded
    /// under the mean. Repeating the same publication produces identical bytes.
    #[test]
    fn reports_stored_mean_and_confidence_only() {
        let dir = fixture();
        let root = dir.path();
        let report = root.join("benchmarks.md");
        let prefix = "manual <!-- BEGIN probe -->  \r\n";
        let suffix = "\r\n  manual tail  \r\n";
        fs::write(
            &report,
            format!("{prefix}<!-- BEGIN probe -->\nold\n<!-- END probe -->{suffix}"),
        )
        .unwrap();
        refresh(root).unwrap();
        assert!(
            fs::read_to_string(&report)
                .unwrap()
                .contains("| `g/b` | no estimate | - | case |")
        );
        let new = root.join("g/b/new");
        fs::create_dir_all(&new).unwrap();
        for (json, expected) in [
            (
                r#"{"mean" : {"point_estimate":1010,"confidence_interval":{"lower_bound":900,"upper_bound":1200,"confidence_level":0.9}}}"#,
                "1.010 us | 900.00 ns - 1.200 us (90%)",
            ),
            (
                r#"{"mean":{"point_estimate":0},"median":{"confidence_interval":{"lower_bound":1,"upper_bound":2}}}"#,
                "0.00 ns | -",
            ),
            (
                r#"{"mean":{"point_estimate":1,"confidence_interval":{"lower_bound":3,"upper_bound":2}}}"#,
                "1.00 ns | -",
            ),
            (
                r#"{"mean":{"point_estimate":1,"confidence_interval":{"lower_bound":0,"upper_bound":2}}}"#,
                "1.00 ns | 0.00 ns - 2.00 ns",
            ),
        ] {
            fs::write(new.join("estimates.json"), json).unwrap();
            refresh(root).unwrap();
            let text = fs::read_to_string(&report).unwrap();
            assert!(text.starts_with(prefix) && text.ends_with(suffix));
            assert!(text.contains(&format!("| `g/b` | {expected} | case |")));
            assert!(!text.contains("95%"));
            refresh(root).unwrap();
            assert_eq!(fs::read_to_string(&report).unwrap(), text);
        }
    }
}
