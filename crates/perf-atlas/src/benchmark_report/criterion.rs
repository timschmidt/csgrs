//! Read stored Criterion estimates, catalog explicitly declared benchmarks, and render Markdown.
pub(super) mod binary;

use super::{BEGIN, END};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::io;
use std::path::{Path, PathBuf};

/// Counts from a successfully published report, including the catalog when no timings exist.
#[derive(Debug)]
pub struct ReportSummary {
    /// Destination of the published Markdown document.
    pub path: PathBuf,
    /// Number of distinct full benchmark IDs retained.
    pub rows: usize,
    /// Number of rows participating in cross-implementation groups.
    pub comparisons: usize,
    /// Number of explicit Cargo benchmark targets, excluding additional diagnostic or external rows.
    pub suites: usize,
}

/// One retained Criterion result identified by its full benchmark ID.
#[derive(Debug)]
struct Row {
    /// Criterion identity used for ordering and rejecting duplicate records.
    full_id: String,
    /// Stored group name, empty if absent.
    group_id: String,
    /// Implementation label used for comparisons when present.
    function_id: String,
    /// Input label used to group timings on the same recorded parameter.
    value_str: String,
    /// Formatted count and unit, or a dash when unavailable.
    throughput: String,
    /// Mean and available uncertainty from the same stored statistic.
    mean: MeanEstimate,
    /// Recorded nonnegative median, when supplied.
    median_ns: Option<f64>,
    /// Optional relative change in the mean from the sibling baseline comparison.
    change_mean: Option<f64>,
}

/// Timing and optional confidence evidence from the mean object in Criterion JSON.
#[derive(Debug)]
struct MeanEstimate {
    /// Nonnegative mean point estimate in nanoseconds.
    nanos: f64,
    /// Stored nonnegative, ordered confidence bounds on the mean, when both are available.
    bounds: Option<(f64, f64)>,
    /// Confidence level recorded alongside the bounds, as a fraction from zero to one.
    confidence_level: Option<f64>,
}

impl MeanEstimate {
    /// Display both recorded endpoints using the caller’s precision and include a known
    /// confidence level. A missing or invalid pair renders as a dash.
    fn interval_text(&self, format_duration: fn(f64) -> String) -> String {
        self.bounds.map_or_else(
            || "-".to_owned(),
            |(lo, hi)| {
                let level = self
                    .confidence_level
                    .map_or_else(String::new, |v| format!(" ({}%)", v * 100.0));
                format!("{} - {}{level}", format_duration(lo), format_duration(hi))
            },
        )
    }
}

/// An explicitly declared Cargo benchmark and its source-based report classification.
#[derive(Debug)]
pub struct BenchSuite {
    /// Cargo target name used in benchmark commands.
    pub name: String,
    /// Declared features that Cargo requires to build the target.
    pub required_features: Vec<String>,
    /// Whether the declared source contains a Criterion path or group macro spelling.
    pub criterion: bool,
}

/// Load the crate's stored results, render its catalog, and update its report.
/// The extra rows describe crate-specific external or diagnostic suites. The
/// returned comparison count counts participating rows across all groups.
pub fn write_report(
    root: &Path,
    crate_title: &str,
    timing_command: &str,
    extra_rows: &str,
) -> io::Result<ReportSummary> {
    let rows = collect_rows(&criterion_dir(root, Path::new("")))?;
    let suites = read_bench_suites(root)?;
    let (section, comparisons) = render_section(&rows, &suites, timing_command, extra_rows);
    let path = root.join("benchmarks.md");
    super::write_section(&path, crate_title, &section)?;
    Ok(ReportSummary {
        path,
        rows: rows.len(),
        comparisons,
        suites: suites.len(),
    })
}

/// Look for CRITERION_HOME, then Criterion’s directory under CARGO_TARGET_DIR. With neither
/// override, search executable ancestors for stored results and fall back to the crate’s target.
/// Resolve a relative target override against the caller’s historical base directory.
fn criterion_dir(root: &Path, relative_target_base: &Path) -> PathBuf {
    // CRITERION_HOME is where Criterion itself writes when it is set; the
    // repository bench-report script gives each crate its own.
    if let Some(home) = std::env::var_os("CRITERION_HOME") {
        return PathBuf::from(home);
    }
    match std::env::var_os("CARGO_TARGET_DIR") {
        Some(path) => relative_target_base.join(path).join("criterion"),
        // Bench binaries run from <target>/<profile>/deps, and Criterion writes
        // to <target>/criterion: the workspace target in a monorepo, not
        // necessarily this crate's own.
        None => std::env::current_exe()
            .ok()
            .and_then(|exe| {
                exe.ancestors()
                    .find(|dir| dir.join("criterion").is_dir())
                    .map(Path::to_path_buf)
            })
            .unwrap_or_else(|| root.join("target"))
            .join("criterion"),
    }
}

/// Visit physical directories once and retain usable records from new-result directories in
/// full-ID order. Conflicting IDs fail explicitly. Traversal has no fixed total-work bound.
fn collect_rows(criterion_dir: &Path) -> io::Result<Vec<Row>> {
    let mut rows = BTreeMap::new();
    let mut visited = BTreeSet::new();
    let mut result_dirs = BTreeSet::new();
    let mut pending = vec![criterion_dir.to_owned()];
    if !criterion_dir.try_exists()? {
        return Ok(Vec::new());
    }
    while let Some(dir) = pending.pop() {
        if !visited.insert(dir.canonicalize()?) {
            continue;
        }
        for entry in fs::read_dir(&dir)? {
            let path = entry?.path();
            if !path.is_dir() {
                continue;
            }
            if path.file_name().is_some_and(|name| name == "new") {
                if !result_dirs.insert(path.canonicalize()?) {
                    continue;
                }
                if let Some(row) = read_row(&path)? {
                    use std::collections::btree_map::Entry;
                    match rows.entry(row.full_id.clone()) {
                        Entry::Vacant(slot) => {
                            slot.insert(row);
                        }
                        Entry::Occupied(slot) => {
                            return Err(io::Error::new(
                                io::ErrorKind::InvalidData,
                                format!("duplicate Criterion result ID: {}", slot.key()),
                            ));
                        }
                    }
                }
            } else {
                pending.push(path);
            }
        }
    }
    Ok(rows.into_values().collect())
}

/// Require the ID and nonnegative mean from a result directory. Retain other estimates when
/// available. A missing required field skips the row, while malformed JSON and read errors propagate.
fn read_row(new_dir: &Path) -> io::Result<Option<Row>> {
    let Some(estimates) = read_json(&new_dir.join("estimates.json"))? else {
        return Ok(None);
    };
    let Some(benchmark) = read_json(&new_dir.join("benchmark.json"))? else {
        return Ok(None);
    };
    let Some(full_id) = string_field(&benchmark, "full_id") else {
        return Ok(None);
    };
    let Some(mean) = mean_estimate(&estimates) else {
        return Ok(None);
    };
    let change_mean = match new_dir.parent() {
        Some(parent) => read_json(&parent.join("change/estimates.json"))?
            .and_then(|value| point_estimate(&value, "mean")),
        None => None,
    };

    Ok(Some(Row {
        group_id: string_field(&benchmark, "group_id").unwrap_or_default(),
        function_id: string_field(&benchmark, "function_id").unwrap_or_default(),
        value_str: string_field(&benchmark, "value_str").unwrap_or_default(),
        throughput: format_throughput(benchmark.get("throughput")),
        median_ns: point_estimate(&estimates, "median").filter(|n| *n >= 0.0),
        full_id,
        mean,
        change_mean,
    }))
}

/// Select the nonnegative mean and optional ordered bounds from its own JSON object.
fn mean_estimate(estimates: &Value) -> Option<MeanEstimate> {
    let nanos = point_estimate(estimates, "mean").filter(|n| *n >= 0.0)?;
    let interval = estimates.pointer("/mean/confidence_interval");
    let bounds = interval.and_then(|bounds| {
        let lower = bounds.get("lower_bound")?.as_f64()?;
        let upper = bounds.get("upper_bound")?.as_f64()?;
        (0.0 <= lower && lower <= upper).then_some((lower, upper))
    });
    let confidence_level = interval
        .and_then(|bounds| bounds.get("confidence_level")?.as_f64())
        .filter(|level| (0.0..=1.0).contains(level));
    Some(MeanEstimate {
        nanos,
        bounds,
        confidence_level,
    })
}

/// Read UTF-8 JSON, returning None for an absent path and an I/O error for unreadable or invalid data.
fn read_json(path: &Path) -> io::Result<Option<Value>> {
    let text = match fs::read_to_string(path) {
        Ok(text) => text,
        Err(error) if error.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error),
    };
    serde_json::from_str(&text).map(Some).map_err(|error| {
        io::Error::new(
            io::ErrorKind::InvalidData,
            format!("failed to parse {}: {error}", path.display()),
        )
    })
}

/// Copy a string field from a JSON object, leaving absent and non-string values unavailable.
fn string_field(value: &Value, field: &str) -> Option<String> {
    value.get(field)?.as_str().map(ToOwned::to_owned)
}

/// Read a numeric point estimate from a named statistic in Criterion JSON.
fn point_estimate(value: &Value, section: &str) -> Option<f64> {
    value.get(section)?.get("point_estimate")?.as_f64()
}

/// Format the first stored unit and unsigned count. A missing or malformed count renders as a dash.
fn format_throughput(value: Option<&Value>) -> String {
    let Some(object) = value.and_then(Value::as_object) else {
        return "-".to_owned();
    };
    let Some((unit, count)) = object.iter().next() else {
        return "-".to_owned();
    };
    let unit = match unit.as_str() {
        "Elements" => "elements",
        "Bytes" => "bytes",
        "BytesDecimal" => "decimal bytes",
        other => other,
    };
    count.as_u64().map_or_else(
        || "-".to_owned(),
        |count| format!("{count} {}", markdown(unit)),
    )
}

/// Read explicit Cargo benchmark tables in name order. Honor source paths, conventional flat
/// or directory targets, and required features. Classify Criterion usage by spelling in the
/// source, including comments. A read or malformed declaration error prevents publication.
pub fn read_bench_suites(root: &Path) -> io::Result<Vec<BenchSuite>> {
    let manifest = fs::read_to_string(root.join("Cargo.toml"))?;
    let table = manifest.parse::<toml::Table>().map_err(io::Error::other)?;
    let Some(targets) = table.get("bench") else {
        return Ok(Vec::new());
    };
    let malformed = || {
        io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid Cargo benchmark declaration",
        )
    };
    let mut suites = Vec::new();
    for target in targets.as_array().ok_or_else(malformed)? {
        let name = target
            .get("name")
            .and_then(toml::Value::as_str)
            .ok_or_else(malformed)?;
        let source = if let Some(path) = target.get("path") {
            root.join(path.as_str().ok_or_else(malformed)?)
        } else {
            let flat = root.join("benches").join(format!("{name}.rs"));
            if flat.try_exists()? {
                flat
            } else {
                root.join("benches").join(name).join("main.rs")
            }
        };
        let required_features = match target.get("required-features") {
            Some(features) => features
                .as_array()
                .ok_or_else(malformed)?
                .iter()
                .map(|feature| feature.as_str().map(str::to_owned).ok_or_else(malformed))
                .collect::<io::Result<Vec<_>>>()?,
            None => Vec::new(),
        };
        let text = fs::read_to_string(source)?;
        suites.push(BenchSuite {
            name: name.to_owned(),
            required_features,
            criterion: text.contains("criterion::") || text.contains("criterion_group!"),
        });
    }
    suites.sort_by(|left, right| left.name.cmp(&right.name));
    Ok(suites)
}

/// Render the catalog and stored results, returning the generated section and number of compared rows.
/// Intervals and medians require stored evidence. Ratios require a positive fastest mean.
fn render_section(
    rows: &[Row],
    suites: &[BenchSuite],
    timing_command: &str,
    extra_rows: &str,
) -> (String, usize) {
    let comparisons = comparison_groups(rows);
    let mut out = String::from(BEGIN);
    out.push_str("\n## Complete generated benchmark report\n\n");
    out.push_str("The catalog lists the crate’s explicit Cargo benchmark targets. The tables use stored Criterion results with a benchmark ID and mean duration. The report may include estimates from earlier runs.\n\n");
    out.push_str("Run the crate’s timing command from its directory.\n\n```sh\n");
    out.push_str(timing_command);
    out.push_str("\n```\n\nRegenerate this Markdown from stored Criterion data without rerunning benchmarks:\n\n```sh\ncargo run --example write_benchmarks_md\n```\n\n");

    out.push_str("### Registered benchmark suites\n\n");
    out.push_str("| Target | Kind | Required features | Command | Generated report |\n");
    out.push_str("| --- | --- | --- | --- | --- |\n");
    for suite in suites {
        let features = if suite.required_features.is_empty() {
            "default".to_owned()
        } else {
            suite.required_features.join(", ")
        };
        let mut command = format!("cargo bench --bench {}", suite.name);
        if !suite.required_features.is_empty() {
            command.push_str(" --features ");
            command.push_str(&suite.required_features.join(","));
        }
        let (kind, report) = if suite.criterion {
            ("Criterion timing", "this file".to_owned())
        } else if suite.name.contains("dispatch_trace") {
            let report = if suite.name.starts_with("api_") {
                "api_dispatch_trace.md"
            } else {
                "dispatch_trace.md"
            };
            ("diagnostic", format!("[{report}]({report})"))
        } else {
            let report = format!("{}_benchmarks.md", suite.name);
            ("custom timing", format!("[{report}]({report})"))
        };
        out.push_str(&format!(
            "| `{}` | {kind} | `{}` | `{command}` | {report} |\n",
            markdown(&suite.name),
            markdown(&features),
        ));
    }
    out.push_str(extra_rows);

    out.push_str("\n### Comparative results\n\n");
    out.push_str("Rows sharing a Criterion group and input are compared when they expose distinct implementations. Ratios are elapsed time relative to the fastest stored row; they do not imply identical guarantees or output semantics.\n\n");
    if comparisons.is_empty() {
        out.push_str("No paired Criterion results are currently stored.\n");
    } else {
        out.push_str("| Group | Input | Implementation | Mean | Relative to fastest |\n");
        out.push_str("| --- | --- | --- | ---: | ---: |\n");
        for ((group, input), compared_rows) in &comparisons {
            let fastest = compared_rows
                .iter()
                .map(|row| row.mean.nanos)
                .fold(f64::INFINITY, f64::min);
            for row in compared_rows {
                out.push_str(&format!(
                    "| `{}` | `{}` | `{}` | {} | {} |\n",
                    markdown(group),
                    markdown(if input.is_empty() { "-" } else { input }),
                    markdown(&row.function_id),
                    format_duration(row.mean.nanos),
                    if fastest > 0.0 {
                        format!("{:.2}x", row.mean.nanos / fastest)
                    } else {
                        "-".to_owned()
                    },
                ));
            }
        }
    }

    out.push_str("\n### All Criterion results\n\n");
    if rows.is_empty() {
        out.push_str(
            "No usable Criterion estimates were found in the selected results directory.\n",
        );
    } else {
        out.push_str("| Benchmark | Mean | Mean confidence interval | Median | Change vs baseline | Throughput |\n");
        out.push_str("| --- | ---: | ---: | ---: | ---: | ---: |\n");
        for row in rows {
            out.push_str(&format!(
                "| `{}` | {} | {} | {} | {} | {} |\n",
                markdown(&row.full_id),
                format_duration(row.mean.nanos),
                row.mean.interval_text(format_duration),
                row.median_ns
                    .map_or_else(|| "-".to_owned(), format_duration),
                format_change(row.change_mean),
                row.throughput,
            ));
        }
    }
    out.push('\n');
    out.push_str(END);
    out.push('\n');
    (out, comparisons.values().map(Vec::len).sum())
}

/// Group records by group and parameter when at least two function names are present.
/// For an empty parameter, require a comparison or competitive group label. Sort by mean then name.
fn comparison_groups(rows: &[Row]) -> BTreeMap<(String, String), Vec<&Row>> {
    let mut candidates: BTreeMap<(String, String), Vec<&Row>> = BTreeMap::new();
    for row in rows.iter().filter(|row| !row.function_id.is_empty()) {
        candidates
            .entry((row.group_id.clone(), row.value_str.clone()))
            .or_default()
            .push(row);
    }
    candidates.retain(|(group, input), group_rows| {
        let implementations = group_rows
            .iter()
            .map(|row| row.function_id.as_str())
            .collect::<BTreeSet<_>>();
        implementations.len() > 1
            && (!input.is_empty() || group.contains("competitive") || group.contains("comparison"))
    });
    for group_rows in candidates.values_mut() {
        group_rows.sort_by(|left, right| {
            left.mean
                .nanos
                .total_cmp(&right.mean.nanos)
                .then_with(|| left.function_id.cmp(&right.function_id))
        });
    }
    candidates
}

/// Scale a nanosecond estimate to the largest applicable unit through seconds, with two decimal places.
fn format_duration(ns: f64) -> String {
    if ns < 1_000.0 {
        format!("{ns:.2} ns")
    } else if ns < 1_000_000.0 {
        format!("{:.2} us", ns / 1_000.0)
    } else if ns < 1_000_000_000.0 {
        format!("{:.2} ms", ns / 1_000_000.0)
    } else {
        format!("{:.2} s", ns / 1_000_000_000.0)
    }
}

/// Format a stored fractional change as a signed percentage, or a dash if absent.
fn format_change(change: Option<f64>) -> String {
    change
        .map(|value| format!("{:+.2}%", value * 100.0))
        .unwrap_or_else(|| "-".to_owned())
}

/// Escape pipe and backtick characters in a table cell. Other Markdown and line breaks pass through.
fn markdown(value: &str) -> String {
    value.replace('|', "\\|").replace('`', "\\`")
}

/// Fixtures for the measurement and target metadata consumed by the Markdown tables.
#[cfg(test)]
mod tests {
    use super::*;

    /// Write one Criterion result under the given directory and input identity.
    fn sample(dir: &Path, id: &str, implementation: &str, estimates: &str) {
        let new = dir.join("new");
        fs::create_dir_all(&new).unwrap();
        fs::write(
            new.join("benchmark.json"),
            serde_json::json!({
                "full_id":id, "group_id":"comparison", "value_str":"fixture",
                "function_id":implementation, "throughput":{"Elements":"missing"}
            })
            .to_string(),
        )
        .unwrap();
        fs::write(new.join("estimates.json"), estimates).unwrap();
    }

    /// Absent statistics stay absent, a stored level travels with its bounds,
    /// and a zero fastest time gives no finite relative ratio.
    #[test]
    fn reports_only_observed_statistics() {
        let dir = tempfile::tempdir().unwrap();
        sample(
            &dir.path().join("a"),
            "first",
            "a",
            r#"{"mean":{"point_estimate":0}}"#,
        );
        sample(
            &dir.path().join("b"),
            "second",
            "b",
            r#"{
           "mean":{"point_estimate":10,"confidence_interval":{"confidence_level":0.9,"lower_bound":8,"upper_bound":12}},
           "median":{"point_estimate":9}
        }"#,
        );
        let rows = collect_rows(dir.path()).unwrap();
        let (section, compared) = render_section(&rows, &[], "cargo bench", "");
        assert_eq!(compared, 2);
        assert!(section.contains("| `first` | 0.00 ns | - | - | - | - |"));
        assert!(
            section
                .contains("| `second` | 10.00 ns | 8.00 ns - 12.00 ns (90%) | 9.00 ns | - | - |")
        );
        assert!(section.contains("| `comparison` | `fixture` | `b` | 10.00 ns | - |"));
    }

    /// Different result directories claiming the same full ID cannot silently replace each other.
    #[test]
    fn duplicate_stored_ids_are_an_error() {
        let dir = tempfile::tempdir().unwrap();
        sample(
            &dir.path().join("a"),
            "duplicate",
            "a",
            r#"{"mean":{"point_estimate":1}}"#,
        );
        sample(
            &dir.path().join("b"),
            "duplicate",
            "b",
            r#"{"mean":{"point_estimate":2}}"#,
        );
        assert_eq!(
            collect_rows(dir.path()).unwrap_err().kind(),
            io::ErrorKind::InvalidData
        );
    }

    /// Directory aliases and an ancestor back-edge visit each physical result only once.
    #[cfg(unix)]
    #[test]
    fn criterion_directory_aliases_do_not_repeat_measurements() {
        let dir = tempfile::tempdir().unwrap();
        let case = dir.path().join("case");
        sample(&case, "single", "a", r#"{"mean":{"point_estimate":1}}"#);
        std::os::unix::fs::symlink(dir.path(), case.join("ancestor")).unwrap();
        std::os::unix::fs::symlink(&case, dir.path().join("alias")).unwrap();
        let rows = collect_rows(dir.path()).unwrap();
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].full_id, "single");
    }

    /// Parse the declared path and multiline features even when name follows both;
    /// quoted hash characters belong to the path. Also recognize a directory target.
    #[test]
    fn catalog_respects_cargo_paths_and_multiline_features() {
        let dir = tempfile::tempdir().unwrap();
        fs::write(
            dir.path().join("Cargo.toml"),
            r#"
[[bench]]
path = 'source#1.rs'
required-features = [
    "first", # enables the producer
    "second",
]
name = 'renamed'
[[bench]]
name = "nested"
"#,
        )
        .unwrap();
        fs::write(dir.path().join("source#1.rs"), "use criterion::Criterion;").unwrap();
        fs::create_dir_all(dir.path().join("benches/nested")).unwrap();
        fs::write(dir.path().join("benches/nested/main.rs"), "fn main() {}").unwrap();
        let suites = read_bench_suites(dir.path()).unwrap();
        assert_eq!(suites[0].name, "nested");
        assert!(!suites[0].criterion);
        assert_eq!(suites[1].name, "renamed");
        assert!(suites[1].criterion);
        assert_eq!(suites[1].required_features, ["first", "second"]);
        fs::remove_file(dir.path().join("source#1.rs")).unwrap();
        assert_eq!(
            read_bench_suites(dir.path()).unwrap_err().kind(),
            io::ErrorKind::NotFound
        );
    }
}
