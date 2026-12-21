//! Retained slow-case selection and reporting for a benchmark-specific replay callback.
//!
//! Samples deterministic target/seed identities using wall-clock probes, retains
//! maximum historical minima, and rotates a bounded returned promotion set. It does
//! not execute cargo-fuzz, decode corpus bytes, assert geometric outcomes, or preserve
//! certainty receipts. History and input reads, initial sampling, and re-probing have
//! no overall time/work/memory limit. History and promotion writes are best-effort direct updates;
//! the skip flag suppresses writes/scoring but not collection or promotion re-probes.
//! Generated report terminology does not establish exact completion, replay fidelity,
//! statistical significance, or equivalent workloads across runs.

mod duration;
/// Skip retained-case sampling during metadata and smoke invocations.
///
#[doc(inline)]
pub use crate::benchmark_report::metadata_only_invocation;
/// Format a retained nanosecond count as a losslessly readable history cell.
///
#[doc(inline)]
pub use duration::format_duration;
/// Read a history cell, rounding a nonnegative decimal duration to the nearest nanosecond.
///
#[doc(inline)]
pub use duration::parse_duration_nanos;

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::hint::black_box;
use std::path::Path;
use std::time::Instant;

/// Crate-relative Markdown history file used for retaining worst observed probe values.
const REPORT_NAME: &str = "slow_performers.txt";
/// Crate-relative tab-separated file storing the promoted target/seed replay set.
const PROMOTED_NAME: &str = "promoted_slow_offenders.txt";
/// Crate-relative Markdown file containing the current promoted-score section.
const BENCHMARKS_NAME: &str = "benchmarks.md";
/// Number of immediate wall-clock probes per case; the minimum is retained.
const SAMPLE_REPEATS: usize = 5;
/// Maximum history rows retained after deduplication and worst-first sorting.
const REPORT_LIMIT: usize = 1_000;
/// Default total case count across all targets, despite the target-oriented constant name.
const DEFAULT_TARGET_CASES: usize = 20_000;
/// Maximum fastest existing cases released per refresh and first-pass historical additions.
const PROMOTION_ROTATION: usize = 1;
/// Upper bound on the returned promoted set and desired backfill size, not a guaranteed count.
const PROMOTED_TARGET: usize = 100;
/// Opening marker for the first replaceable promoted-score section.
pub(crate) const SCORE_SECTION_BEGIN: &str = "<!-- BEGIN promoted_slow_offender_score -->";
/// Closing marker searched after a score-section opening marker.
pub(crate) const SCORE_SECTION_END: &str = "<!-- END promoted_slow_offender_score -->";
/// Comment prefix carrying the current average probe time as an integer nanosecond value.
const SCORE_NANOS_PREFIX: &str = "<!-- promoted_slow_score_nanos:";
/// Comment prefix carrying the previous average probe time.
const SCORE_PREVIOUS_NANOS_PREFIX: &str = "<!-- promoted_slow_previous_score_nanos:";
/// Comment prefix carrying the last signed difference between successive score averages.
const SCORE_DELTA_PREFIX: &str = "<!-- promoted_slow_score_delta_nanos:";

/// Names configuring this crate's retained-case benchmark reporting.
///
/// The caller supplies its report directory to [`refresh`].
#[derive(Clone, Copy)]
pub struct Config {
    /// Display name in history and score reports.
    pub crate_title: &'static str,
    /// Cargo command recorded in the reports, including required features.
    pub command: &'static str,
    /// Presence-based switch suppressing persistence and score probes during refresh.
    pub skip_env: &'static str,
    /// Environment variable selecting the total initial probe-case count.
    pub case_count_env: &'static str,
}

/// Target/seed identity paired with a nanosecond timing value.
///
/// The meaning of nanos depends on provenance: fresh best-of-five, retained maximum
/// of such probes, or parsed history. There is no stored revision, policy, machine,
/// success receipt, or timing-distribution evidence.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TimedCase {
    /// Callback dispatch name; replayability is a caller/loader precondition.
    pub target: String,
    /// Deterministic callback seed, not an encoded libFuzzer input.
    pub seed: u64,
    /// Probe duration or retained/parsed historical value, without measurement provenance.
    nanos: u128,
}

impl TimedCase {
    /// Format the replay identity as seed followed by its decimal u64 in square brackets.
    fn input(&self) -> String {
        format!("seed[{}]", self.seed)
    }

    /// Combine a sanitized target label with the decimal seed for Criterion registration.
    ///
    /// Sanitization is lossy, so distinct arbitrary target names can collide.
    pub fn criterion_name(&self) -> String {
        format!("{}_seed_{}", sanitize(&self.target), self.seed)
    }
}

/// Current arithmetic-mean probe score and finite differences from stored score metadata.
///
/// These differences are between refresh values, not time-normalized derivatives.
/// The promoted sets and measurement conditions need not match between refreshes.
#[derive(Clone, Copy, Debug)]
pub struct PromotedScore {
    /// Number of freshly measured rows contributing to the mean.
    cases: usize,
    /// Stored prior average or current average when no usable baseline exists.
    previous_nanos: u128,
    /// Integer-truncated mean of the fresh best-of-five probe durations.
    average_nanos: u128,
    /// Fresh mean duration minus the stored nonnegative signed-range baseline.
    delta_nanos: i128,
    /// Difference between successive deltas, absent when it exceeds the signed nanosecond range.
    delta_change_nanos: Option<i128>,
}

/// Read the distinct names of explicit Cargo binary targets in lexical order.
/// An absent bin list yields an empty registry. Malformed TOML or an unnamed
/// binary returns an error before any benchmark history is read or updated.
pub fn fuzz_targets_from_manifest(manifest: &str) -> std::io::Result<Vec<String>> {
    let table = manifest
        .parse::<toml::Table>()
        .map_err(|error| std::io::Error::new(std::io::ErrorKind::InvalidData, error))?;
    let Some(bins) = table.get("bin") else {
        return Ok(Vec::new());
    };
    let malformed = || {
        std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "expected named Cargo binary targets",
        )
    };
    let mut targets = BTreeSet::new();
    for bin in bins.as_array().ok_or_else(malformed)? {
        let name = bin
            .get("name")
            .and_then(toml::Value::as_str)
            .ok_or_else(malformed)?;
        targets.insert(name.to_owned());
    }
    Ok(targets.into_iter().collect())
}

/// Probe a configured total number of target/seed pairs, then sort slowest first.
///
/// A positive usize environment value overrides the 20,000 total default; absent,
/// non-Unicode, invalid, or zero values fall back to it. Targets are selected round
/// robin in supplied order, with seed = ordinal / target count. A count smaller
/// than target count leaves some targets unsampled. Each case invokes five probes;
/// there is no independent time/work/memory bound or report-skip check here.
///
/// # Panics
///
/// Panics for an empty target list, a seed ordinal not fitting u64, or a panicking
/// callback. Requested capacity is allocated before sampling.
pub fn collect_cases(
    config: Config,
    targets: &[String],
    run_case: fn(&str, u64),
) -> Vec<TimedCase> {
    assert!(
        !targets.is_empty(),
        "the fuzz manifest must register a target"
    );
    let target_cases = std::env::var(config.case_count_env)
        .ok()
        .and_then(|value| value.parse().ok())
        .filter(|count: &usize| *count > 0)
        .unwrap_or(DEFAULT_TARGET_CASES);
    let mut cases = Vec::with_capacity(target_cases);
    for ordinal in 0..target_cases {
        let target = &targets[ordinal % targets.len()];
        let seed = u64::try_from(ordinal / targets.len()).expect("case index fits u64");
        cases.push(time_case(target, seed, run_case));
    }
    sort_worst_first(&mut cases);
    cases
}

/// Invoke one target/seed callback five times and retain minimum elapsed nanoseconds, at least one.
///
/// No explicit warm-up, timeout, isolation, correctness assertion, or certainty
/// inspection occurs. Callback work, input construction, and cache effects are
/// included; black-boxing does not prove successful completion. Panics propagate.
fn time_case(target: &str, seed: u64, run_case: fn(&str, u64)) -> TimedCase {
    let mut best = u128::MAX;
    for _ in 0..SAMPLE_REPEATS {
        let start = Instant::now();
        run_case(black_box(target), black_box(seed));
        best = best.min(start.elapsed().as_nanos());
    }
    TimedCase {
        target: target.to_owned(),
        seed,
        nanos: best.max(1),
    }
}

/// Merge history, rotate the promoted set, and optionally write reports and a fresh score.
///
/// The supplied root owns the history, promoted list and benchmark catalog.
/// Retired targets keep their place in historical measurements. Only currently
/// registered targets enter a replay. Existing promotions are re-timed even
/// when report writing is disabled. With writing enabled, score comparisons
/// use the caller's previous catalog if its promotion file already existed.
/// A released pair cannot reenter during the same refresh. If the resulting
/// set is empty, the promotion file can have no rows while the catalog still
/// shows the last published score. No empty-set timing enters the baseline.
/// Write failures are reported on stderr and the selected cases are returned.
pub fn refresh(
    root: &Path,
    config: Config,
    targets: &[String],
    current: &[TimedCase],
    run_case: fn(&str, u64),
) -> Vec<TimedCase> {
    let report_path = root.join(REPORT_NAME);
    let promoted_path = root.join(PROMOTED_NAME);
    let had_promoted_history = promoted_path.exists();
    let mut historical = merge_historical_cases(&report_path, current);
    let promoted = rotate_promoted_cases(&promoted_path, &historical, targets, run_case);
    historical.truncate(REPORT_LIMIT);

    if std::env::var_os(config.skip_env).is_none() {
        write_promoted_cases(config, &promoted_path, &promoted);
        write_report(
            config,
            &report_path,
            targets,
            current,
            &historical,
            &promoted,
        );
        if let Some((score, timed)) = score_promoted_cases(
            &promoted,
            run_case,
            had_promoted_history
                .then(|| root.join(BENCHMARKS_NAME))
                .as_deref(),
        ) {
            update_benchmarks_score(config, &root.join(BENCHMARKS_NAME), score, &timed);
        }
    }

    promoted
}

/// Keep ASCII letters, digits, and underscores; replace each other character with an underscore.
fn sanitize(value: &str) -> String {
    value
        .chars()
        .map(|ch| {
            if ch.is_ascii_alphanumeric() || ch == '_' {
                ch
            } else {
                '_'
            }
        })
        .collect()
}

/// Sort descending nanos, breaking ties by ascending target text and seed.
fn sort_worst_first(cases: &mut [TimedCase]) {
    cases.sort_by(|left, right| {
        right
            .nanos
            .cmp(&left.nanos)
            .then_with(|| left.target.cmp(&right.target))
            .then_with(|| left.seed.cmp(&right.seed))
    });
}

/// Format a signed nanosecond difference, using unsigned_abs for negative i128 values.
fn format_signed_duration(nanos: i128) -> String {
    if nanos < 0 {
        format!("-{}", format_duration(nanos.unsigned_abs()))
    } else {
        format_duration(nanos as u128)
    }
}

/// One timing row borrowed from a retained Markdown history. The seed-based
/// benchmarks key by target and seed. Hyperreal also keys by family and permits
/// general input text. Neither interpretation establishes replayability.
pub struct HistoryRow<'a> {
    /// Stored probe time rounded to whole nanoseconds.
    pub nanos: u128,
    /// Quoted family when present. Hyperreal requires this label for its merge key.
    pub family: Option<&'a str>,
    /// Target name or scalar operation, before any registry check.
    pub operation: &'a str,
    /// Original quoted input, before parsing a seed or scalar recipe.
    pub input: &'a str,
}

impl<'a> HistoryRow<'a> {
    /// Read a pipe-prefixed row, ignoring rank and trailing columns. Return
    /// `None` for missing cells, an invalid [duration](parse_duration_nanos)
    /// or unquoted operation or input. Only the first backtick pair in a cell
    /// counts. Embedded pipes and Markdown escapes are unsupported.
    pub fn parse(line: &'a str) -> Option<Self> {
        let mut cells = line.strip_prefix('|')?.split('|');
        let nanos = parse_duration_nanos(cells.nth(1)?.trim())?;
        let family = extract_tick_value(cells.next()?);
        let operation = extract_tick_value(cells.next()?)?;
        let input = extract_tick_value(cells.next()?)?;
        Some(Self {
            nanos,
            family,
            operation,
            input,
        })
    }
}

/// Borrow text between the first two backticks without interpreting Markdown escapes.
fn extract_tick_value(value: &str) -> Option<&str> {
    let (_, quoted) = value.split_once('`')?;
    Some(quoted.split_once('`')?.0)
}

/// Parse an exact seed[...] wrapper containing a u64 decimal value, or return None.
fn parse_seed(input: &str) -> Option<u64> {
    input.strip_prefix("seed[")?.strip_suffix(']')?.parse().ok()
}

/// Parse target/seed/timing columns from a prior human-readable Markdown history.
///
/// Read failure returns an empty list. A pipe-prefixed row needs a duration,
/// a backtick-delimited target and a quoted seed. These columns exclude table
/// headers without reserving any header text in target names. Family and rank
/// are ignored. Decimal durations round once to nanoseconds. The reader loads
/// the entire file without a size bound and leaves deduplication to the merge.
fn read_existing_cases(report_path: &Path) -> Vec<TimedCase> {
    let Ok(report) = fs::read_to_string(report_path) else {
        return Vec::new();
    };
    report
        .lines()
        .filter_map(HistoryRow::parse)
        .filter_map(|row| {
            let seed = parse_seed(row.input)?;
            Some(TimedCase {
                target: row.operation.to_owned(),
                seed,
                nanos: row.nanos,
            })
        })
        .collect()
}

/// Deduplicate by target/seed, retain each maximum nanos, and sort the complete pool from slowest to fastest.
///
/// Current probes cannot reduce retained history times. Does not compare revisions,
/// measurement conditions, validity, or policy, nor filter inactive target names.
fn merge_case_sets(previous: Vec<TimedCase>, current: &[TimedCase]) -> Vec<TimedCase> {
    let mut merged: BTreeMap<(String, u64), TimedCase> = BTreeMap::new();
    for case in previous.into_iter().chain(current.iter().cloned()) {
        merged
            .entry((case.target.clone(), case.seed))
            .and_modify(|retained| retained.nanos = retained.nanos.max(case.nanos))
            .or_insert(case);
    }
    let mut merged: Vec<_> = merged.into_values().collect();
    sort_worst_first(&mut merged);
    merged
}

/// Read prior Markdown history and merge it with current probes using maximum-time retention.
fn merge_historical_cases(report_path: &Path, current: &[TimedCase]) -> Vec<TimedCase> {
    merge_case_sets(read_existing_cases(report_path), current)
}

/// Read tab-separated promoted rows whose target is currently registered and seed/time parse.
///
/// Requires four fields but ignores the saved Criterion name; skips comments, blank
/// lines, malformed rows, and inactive targets. Read failure returns empty. Repeated identities
/// retain the first replay position and greatest recorded time.
fn read_promoted_cases(promoted_path: &Path, valid: &BTreeSet<&str>) -> Vec<TimedCase> {
    let Ok(contents) = fs::read_to_string(promoted_path) else {
        return Vec::new();
    };
    let rows = contents
        .lines()
        .filter(|line| !line.trim().is_empty() && !line.trim_start().starts_with('#'))
        .filter_map(|line| {
            let mut parts = line.splitn(4, '\t');
            let target = parts.next()?.to_owned();
            let input = parts.next()?;
            let nanos = parts.next()?.parse().ok()?;
            let _criterion_name = parts.next()?;
            valid.contains(target.as_str()).then_some(TimedCase {
                target,
                seed: parse_seed(input)?,
                nanos,
            })
        });
    let mut positions = BTreeMap::new();
    let mut cases: Vec<TimedCase> = Vec::new();
    for row in rows {
        let key = (row.target.clone(), row.seed);
        let index = *positions.entry(key).or_insert(cases.len());
        if let Some(previous) = cases.get_mut(index) {
            previous.nanos = previous.nanos.max(row.nanos);
        } else {
            cases.push(row);
        }
    }
    cases
}

/// Re-probe one promoted case and keep the maximum of its prior time and current best-of-five.
fn time_promoted_case(case: &TimedCase, run_case: fn(&str, u64)) -> TimedCase {
    let mut timed = time_case(&case.target, case.seed, run_case);
    timed.nanos = timed.nanos.max(case.nanos);
    timed
}

/// Re-probe the unique registered promotions, release the fastest one, and
/// fill available places from eligible worst-first history. A released seed
/// can reenter on a later refresh. Its current rotation skips it.
fn rotate_case_sets<'a>(
    existing: Vec<TimedCase>,
    historical: impl Iterator<Item = &'a TimedCase> + Clone,
    run_case: fn(&str, u64),
) -> Vec<TimedCase> {
    let mut retained: Vec<_> = existing
        .iter()
        .map(|case| time_promoted_case(case, run_case))
        .collect();
    sort_worst_first(&mut retained);
    let removed = retained.len().min(PROMOTION_ROTATION);
    let released = if removed == 0 {
        Vec::new()
    } else {
        retained.split_off(retained.len() - removed)
    };

    let released_keys: BTreeSet<_> = released
        .iter()
        .map(|case| (case.target.as_str(), case.seed))
        .collect();
    let mut added = 0;
    for candidate in historical.clone() {
        let key = (candidate.target.as_str(), candidate.seed);
        if retained
            .iter()
            .any(|case| case.target == candidate.target && case.seed == candidate.seed)
            || released_keys.contains(&key)
        {
            continue;
        }
        retained.push(candidate.clone());
        added += 1;
        if added == PROMOTION_ROTATION {
            break;
        }
    }

    for candidate in historical {
        if retained.len() >= PROMOTED_TARGET {
            break;
        }
        let key = (candidate.target.as_str(), candidate.seed);
        if retained
            .iter()
            .any(|case| case.target == candidate.target && case.seed == candidate.seed)
            || released_keys.contains(&key)
        {
            continue;
        }
        retained.push(candidate.clone());
    }
    sort_worst_first(&mut retained);
    retained.truncate(PROMOTED_TARGET);
    retained
}

/// Use the current target registry for both the saved promotions and the
/// complete historical candidate pool before applying the report cutoff.
fn rotate_promoted_cases(
    promoted_path: &Path,
    historical: &[TimedCase],
    targets: &[String],
    run_case: fn(&str, u64),
) -> Vec<TimedCase> {
    let valid: BTreeSet<_> = targets.iter().map(String::as_str).collect();
    rotate_case_sets(
        read_promoted_cases(promoted_path, &valid),
        historical
            .iter()
            .filter(|case| valid.contains(case.target.as_str())),
        run_case,
    )
}

/// Overwrite the promoted tab-separated file, logging write errors without returning status.
///
/// Writes supplied rows in order without enforcing uniqueness, count, escaping, or
/// replayability. The rotation step bounds the supplied set.
/// The direct write is neither atomic nor coordinated with other report updates.
fn write_promoted_cases(config: Config, path: &Path, cases: &[TimedCase]) {
    let mut out = format!("# Generated by `{}`.\n", config.command);
    out.push_str("# Each refresh releases up to one retained case and backfills from the slowest eligible history.\n");
    out.push_str("# The set holds up to 100 eligible target/seed pairs.\n");
    out.push_str("# Format: fuzz_target<TAB>input<TAB>worst_nanos<TAB>criterion_name\n");
    for case in cases {
        out.push_str(&format!(
            "{}\t{}\t{}\t{}\n",
            case.target,
            case.input(),
            case.nanos,
            case.criterion_name()
        ));
    }
    if let Err(error) = fs::write(path, out) {
        eprintln!("failed to write {}: {error}", path.display());
    }
}

/// Overwrite human-readable timing history and per-target sample/retention counts.
///
/// Consumes supplied order and counts without enforcing the stated retention policy.
/// The fixed family label is cargo-fuzz, but generated seeds need not be libFuzzer
/// corpus bytes. Zero-sample targets are printed as not sampled. Replaces backticks
/// in target labels. Duration cells preserve the full integer nanosecond count.
/// Write errors log only, and the update is not atomic.
fn write_report(
    config: Config,
    path: &Path,
    targets: &[String],
    current: &[TimedCase],
    cases: &[TimedCase],
    promoted: &[TimedCase],
) {
    let mut out = format!("# {} Slow Performer History\n\n", config.crate_title);
    out.push_str(&format!(
        "Generated by `{}`. Timings are best-of-five wall-clock probes of deterministic inputs shaped by the registered cargo-fuzz targets.\n\n",
        config.command
    ));
    out.push_str(&format!(
        "The latest run sampled {} deterministic cases. For each target/seed pair, the table keeps the larger of the saved and current probe times. It retains up to {REPORT_LIMIT} pairs with the longest times.\n\n",
        current.len()
    ));
    out.push_str("## Worst Performers\n\n");
    out.push_str("| Rank | Worst Time | Family | Target | Input |\n");
    out.push_str("| ---: | ---: | --- | --- | --- |\n");
    for (rank, case) in cases.iter().enumerate() {
        out.push_str(&format!(
            "| {} | {} | `cargo-fuzz` | `{}` | `{}` |\n",
            rank + 1,
            format_duration(case.nanos),
            case.target.replace('`', "'"),
            case.input()
        ));
    }
    out.push_str("\n## Fuzz Target Coverage\n\n");
    out.push_str("Every target registered in `fuzz/Cargo.toml` is listed, including targets whose cases were faster than the global 1,000-case history cutoff.\n\n");
    out.push_str("| Fuzz target | Cases sampled | Worst current time | Cases in history | Cases promoted |\n");
    out.push_str("| --- | ---: | ---: | ---: | ---: |\n");
    for target in targets {
        let sampled = current
            .iter()
            .filter(|case| case.target == target.as_str())
            .count();
        let worst_current = current
            .iter()
            .filter(|case| case.target == target.as_str())
            .map(|case| case.nanos)
            .max()
            .map(format_duration)
            .unwrap_or_else(|| "not sampled".to_owned());
        let retained = cases
            .iter()
            .filter(|case| case.target == target.as_str())
            .count();
        let promoted = promoted
            .iter()
            .filter(|case| case.target == target.as_str())
            .count();
        out.push_str(&format!(
            "| `{}` | {sampled} | {worst_current} | {retained} | {promoted} |\n",
            target.replace('`', "'")
        ));
    }
    out.push_str("\n## Retention Policy\n\n");
    out.push_str(
        "- The sampler assigns successive cases to registered targets in round-robin order.\n",
    );
    out.push_str("- Each refresh releases up to one case with the lowest retained time and backfills from the slowest eligible history.\n");
    out.push_str("- `promoted_slow_offenders.txt` holds up to 100 replay cases for dedicated Criterion rows and the mean probe time.\n");
    if let Err(error) = fs::write(path, out) {
        eprintln!("failed to write {}: {error}", path.display());
    }
}

/// Floor the arithmetic mean of the supplied nanoseconds, or return None for an empty set.
/// If their sum exceeds u128, sum whole quotients and carry the combined remainders.
/// Each remainder is smaller than the slice length, which fits in at most 64 bits.
fn average_nanos(samples: impl ExactSizeIterator<Item = u128> + Clone) -> Option<u128> {
    let count = samples.len() as u128;
    if count == 0 {
        return None;
    }
    if let Some(total) = samples.clone().try_fold(0_u128, u128::checked_add) {
        return Some(total / count);
    }
    let mut whole = 0;
    let mut remainder = 0;
    for nanos in samples {
        whole += nanos / count;
        remainder += nanos % count;
    }
    Some(whole + remainder / count)
}

/// Freshly re-probe promotions, average their minima, and compare with optional stored metadata.
///
/// Sorts fresh timings worst-first and returns None for an empty set. If previous
/// score use is allowed, reads benchmarks.md; absent/invalid metadata uses the
/// current average as baseline and zero prior delta. Computes delta and change in
/// delta without checking that the cases/configuration/machine are comparable.
/// Fresh durations fit i128 nanoseconds and stored averages are read in the nonnegative
/// i128 range. The difference of two signed deltas can exceed i128. In that case the
/// score remains available and the report identifies the unrepresentable difference.
fn score_promoted_cases(
    promoted: &[TimedCase],
    run_case: fn(&str, u64),
    previous_catalog: Option<&Path>,
) -> Option<(PromotedScore, Vec<TimedCase>)> {
    let mut timed: Vec<_> = promoted
        .iter()
        .map(|case| time_case(&case.target, case.seed, run_case))
        .collect();
    sort_worst_first(&mut timed);
    let score = PromotedScore::from_probes(timed.iter().map(|case| case.nanos), previous_catalog)
        .expect("wall-clock durations fit signed nanoseconds")?;
    Some((score, timed))
}

impl PromotedScore {
    /// Compare the floor mean of fresh per-case probe minima with the stored baseline.
    /// Empty input yields no score. An absent or unreadable baseline, or one without
    /// valid averages, uses the current mean and zero previous delta. An unavailable
    /// change in delta leaves the other metrics available.
    ///
    /// Returns a conversion error if the mean exceeds the signed metadata range.
    /// Every elapsed [`std::time::Duration`] fits that range. The iterator and its
    /// clone must yield identical samples and report their exact count.
    pub fn from_probes(
        samples: impl ExactSizeIterator<Item = u128> + Clone,
        previous_catalog: Option<&Path>,
    ) -> Result<Option<Self>, std::num::TryFromIntError> {
        let cases = samples.len();
        let Some(average_nanos) = average_nanos(samples) else {
            return Ok(None);
        };
        let current = i128::try_from(average_nanos)?;
        let previous = previous_catalog.and_then(read_previous_promoted_score);
        let (previous_nanos, previous_delta) = previous.unwrap_or((average_nanos, 0));
        let delta_nanos = current - previous_nanos as i128;
        Ok(Some(Self {
            cases,
            average_nanos,
            previous_nanos,
            delta_nanos,
            delta_change_nanos: delta_nanos.checked_sub(previous_delta),
        }))
    }

    /// Whole nanoseconds in the arithmetic mean, rounded down once across all cases.
    pub fn average_nanos(&self) -> u128 {
        self.average_nanos
    }
}

/// Return the first parseable prefixed HTML-comment integer, ignoring malformed matching lines.
fn parse_metadata_i128(contents: &str, prefix: &str) -> Option<i128> {
    contents.lines().find_map(|line| {
        let value = line.trim().strip_prefix(prefix)?.trim();
        value.strip_suffix("-->")?.trim().parse().ok()
    })
}

/// Read the unique marked score, or scan the whole document for legacy unmarked
/// metadata. I/O failure, malformed markers and invalid required averages yield None.
///
/// Missing previous average defaults to current and a missing delta defaults to zero.
/// Only the current baseline mean and its delta are needed by the next refresh.
/// Validate the older average when present for compatibility with stored catalogs.
fn read_previous_promoted_score(path: &Path) -> Option<(u128, i128)> {
    let contents = fs::read_to_string(path).ok()?;
    let range = crate::benchmark_report::Section::Promoted
        .range(&contents)
        .ok()?;
    let metadata = range.map_or(contents.as_str(), |range| &contents[range]);
    let average = parse_metadata_i128(metadata, SCORE_NANOS_PREFIX)?;
    let previous = parse_metadata_i128(metadata, SCORE_PREVIOUS_NANOS_PREFIX).unwrap_or(average);
    u128::try_from(previous).ok()?;
    Some((
        average.try_into().ok()?,
        parse_metadata_i128(metadata, SCORE_DELTA_PREFIX).unwrap_or(0),
    ))
}

impl PromotedScore {
    /// Publish the metrics and the caller’s ranked Markdown table as one marked section.
    /// Prepend it to an unmarked catalog or replace its unique marker pair. Preserve
    /// surrounding content and report malformed markers, encoding and I/O failures.
    /// Concurrent edits to other sections require coordination. Title and table
    /// contain trusted Markdown. WASI Preview 1 validates the complete section
    /// before writing an existing score in place to retain its host permissions.
    /// An interrupted in-place write may leave partial output.
    pub fn write_section(
        &self,
        path: &Path,
        crate_title: &str,
        ranked_table: &str,
    ) -> std::io::Result<()> {
        let mut out = format!("{SCORE_SECTION_BEGIN}\n## `promoted_slow_offender_score`\n\n");
        out.push_str(&format!(
            "The {} score is the arithmetic mean of the fastest of five wall-clock probes per promoted case, rounded down to whole nanoseconds. Delta compares the current mean with the previous baseline. The promoted cases can change between refreshes.\n\n",
            crate_title
        ));
        out.push_str(&format!(
            "{SCORE_NANOS_PREFIX} {} -->\n{SCORE_PREVIOUS_NANOS_PREFIX} {} -->\n{SCORE_DELTA_PREFIX} {} -->\n\n",
            self.average_nanos, self.previous_nanos, self.delta_nanos
        ));
        out.push_str("| Metric | Value |\n| --- | ---: |\n");
        out.push_str(&format!("| Cases scored | {} |\n", self.cases));
        out.push_str(&format!(
            "| Average score | {} |\n| Delta | {} |\n| Change in delta | {} |\n\n",
            format_duration(self.average_nanos),
            format_signed_duration(self.delta_nanos),
            self.delta_change_nanos
                .map(format_signed_duration)
                .unwrap_or_else(|| "outside signed nanosecond range".into())
        ));
        out.push_str(ranked_table);
        out.push_str(&format!("\n{SCORE_SECTION_END}\n"));
        crate::benchmark_report::Section::Promoted.write(path, crate_title, &out)
    }
}

/// Publish the current metrics and the ten slowest supplied target/seed pairs.
/// The caller sorts the cases. Publication errors are reported on stderr.
fn update_benchmarks_score(config: Config, path: &Path, score: PromotedScore, timed: &[TimedCase]) {
    let mut out = String::from(
        "| Rank | Current Time | Fuzz target | Input |\n| ---: | ---: | --- | --- |\n",
    );
    for (rank, case) in timed.iter().take(10).enumerate() {
        out.push_str(&format!(
            "| {} | {} | `{}` | `{}` |\n",
            rank + 1,
            format_duration(case.nanos),
            case.target.replace('`', "'"),
            case.input()
        ));
    }
    if let Err(error) = score.write_section(path, config.crate_title, &out) {
        eprintln!("failed to update {}: {error}", path.display());
    }
}

#[cfg(test)]
/// Persisted history, active replay eligibility and score provenance across a refresh.
mod tests {
    use super::*;

    /// Test-only report identity and switches independent of each crate's benchmark settings.
    const FIXTURE: Config = Config {
        crate_title: "Fixture",
        command: "cargo bench --bench fixture",
        skip_env: "PERF_ATLAS_TEST_SKIP_FIXTURE_REPORTS",
        case_count_env: "PERF_ATLAS_TEST_FIXTURE_CASES",
    };

    /// Make an isolated report directory. WASI requires a writable preopen
    /// at TMPDIR or the current directory because it has no default temp path.
    fn test_directory() -> tempfile::TempDir {
        #[cfg(target_os = "wasi")]
        {
            tempfile::tempdir_in(std::env::var_os("TMPDIR").unwrap_or_else(|| ".".into())).unwrap()
        }
        #[cfg(not(target_os = "wasi"))]
        tempfile::tempdir().unwrap()
    }

    /// Inline tables and array-of-tables spellings select the same sorted names.
    /// An unreadable declaration must stop a refresh before it can retire live seeds.
    #[test]
    fn registry_accepts_cargo_toml_and_rejects_malformed_binary_names() {
        for manifest in [
            "bin = [{name = 'z'}, {name = 'a'}]",
            "[[bin]]\nname = 'z' # trailing comment\n[[bin]]\nname = \"a\"",
        ] {
            assert_eq!(fuzz_targets_from_manifest(manifest).unwrap(), ["a", "z"]);
        }
        for malformed in ["[[bin", "bin = 4", "[[bin]]\npath = 'target.rs'"] {
            assert_eq!(
                fuzz_targets_from_manifest(malformed).unwrap_err().kind(),
                std::io::ErrorKind::InvalidData
            );
        }
    }

    /// Malformed timings must not win a history merge. Distinct integer nanoseconds
    /// survive writing the ranked report and reading it as the next run's input.
    #[test]
    fn history_ranks_only_representable_durations_and_preserves_close_times() {
        let directory = test_directory();
        let path = directory.path().join(REPORT_NAME);
        let mut history = String::new();
        for (seed, time) in [
            (1, "1.000000001 s"),
            (2, "1.000000002 s"),
            (3, "+2.5e-3 us"),
            (4, "NaN ns"),
            (5, "-2 ms"),
            (6, "inf s"),
            (7, "3 ns junk"),
            (8, "1e100 s"),
            (9, "340282366920938463463374607431768211454 ns"),
            (10, "340282366920938463463374607431768211455 ns"),
        ] {
            history.push_str(&format!(
                "| 1 | {time} | `cargo-fuzz` | `probe` | `seed[{seed}]` |\n"
            ));
        }
        fs::write(&path, history).unwrap();
        let ranked = merge_historical_cases(&path, &[]);
        assert_eq!(
            ranked.iter().map(|c| (c.seed, c.nanos)).collect::<Vec<_>>(),
            [
                (10, u128::MAX),
                (9, u128::MAX - 1),
                (2, 1_000_000_002),
                (1, 1_000_000_001),
                (3, 3)
            ]
        );
        write_report(FIXTURE, &path, &["probe".into()], &[], &ranked, &[]);
        assert_eq!(merge_historical_cases(&path, &[]), ranked);
    }

    /// Both history formats allow header text inside a quoted label. The seed
    /// reader also accepts a missing family label, which the scalar reader rejects.
    #[test]
    fn history_columns_distinguish_labels_from_headers() {
        let row = HistoryRow::parse("| 1 | 50 ns | `computable` | `probe` | `Rank` |").unwrap();
        assert_eq!(row.family, Some("computable"));
        assert_eq!((row.operation, row.input, row.nanos), ("probe", "Rank", 50));
        let row = HistoryRow::parse("| 2 | 40 ns | blank | `Rank` | `a---b` |").unwrap();
        assert_eq!(row.family, None);
        assert_eq!((row.operation, row.input, row.nanos), ("Rank", "a---b", 40));
        for line in [
            "| Rank | Worst Time | Family | Operation | Input |",
            "| ---: | ---: | --- | --- | --- |",
            "| 1 | 50 ns | `scalar` | probe | `x` |",
            "| 1 | 50 ns | `scalar` | `probe` | `x |",
        ] {
            assert!(HistoryRow::parse(line).is_none(), "{line}");
        }
    }

    /// Header-like text in a binary name must survive publication and a faster retry.
    #[test]
    fn history_preserves_targets_containing_table_syntax() {
        let directory = test_directory();
        let path = directory.path().join(REPORT_NAME);
        let targets = fuzz_targets_from_manifest(
            "bin = [{name = 'Rank_test'}, {name = 'a---b'}, {name = 'idle'}]",
        )
        .unwrap();
        let cases = [0, 1].map(|i| TimedCase {
            target: targets[i].clone(),
            seed: 7,
            nanos: 90,
        });
        write_report(FIXTURE, &path, &targets, &cases, &cases, &[]);
        let retry = cases.clone().map(|case| TimedCase { nanos: 3, ..case });
        assert_eq!(merge_historical_cases(&path, &retry), cases);
        let report = fs::read_to_string(path).unwrap();
        assert!(report.contains("target/seed pair"));
        assert!(report.contains("up to 1000"));
        assert!(report.contains("| `idle` | 0 | not sampled | 0 | 0 |"));
    }

    /// A single eligible pair rotates out for one refresh. Its last score remains
    /// the baseline when the pair returns, even after an empty promotion file.
    #[test]
    fn empty_rotation_preserves_the_last_measured_baseline() {
        let directory = test_directory();
        let root = directory.path();
        let current = [TimedCase {
            target: "only".into(),
            seed: 0,
            nanos: 1,
        }];
        let rotate = || refresh(root, FIXTURE, &["only".into()], &current, |_, _| {});
        let catalog = root.join(BENCHMARKS_NAME);
        assert_eq!(rotate(), current);
        let first = fs::read_to_string(&catalog).unwrap();
        let (baseline, _) = read_previous_promoted_score(&catalog).unwrap();
        assert!(rotate().is_empty());
        assert!(
            read_promoted_cases(&root.join(PROMOTED_NAME), &BTreeSet::from(["only"])).is_empty()
        );
        assert_eq!(fs::read_to_string(&catalog).unwrap(), first);
        assert_eq!(rotate(), current);
        let third = fs::read_to_string(catalog).unwrap();
        assert!(third.contains(&format!("{SCORE_PREVIOUS_NANOS_PREFIX} {baseline} -->")));
    }

    /// The mean of two nearby maximum durations fits even when their sum exceeds u128.
    #[test]
    fn average_keeps_the_carry_from_large_probe_times() {
        assert_eq!(average_nanos([].into_iter()), None);
        assert_eq!(
            average_nanos([u128::MAX, u128::MAX - 2].into_iter()),
            Some(u128::MAX - 1)
        );
        assert_eq!(average_nanos([0, 2, 2].into_iter()), Some(1));
    }

    /// Persisted deltas can span the signed range even with a valid previous average.
    /// An unrepresentable change in delta must still publish the freshly measured score.
    #[test]
    fn extreme_history_delta_keeps_the_current_score() {
        let root = test_directory();
        let catalog = root.path().join(BENCHMARKS_NAME);
        fs::write(
            &catalog,
            format!(
                "{SCORE_NANOS_PREFIX} 0 -->\n{SCORE_DELTA_PREFIX} {} -->\n",
                i128::MIN
            ),
        )
        .unwrap();
        let case = TimedCase {
            target: "probe".into(),
            seed: 0,
            nanos: 0,
        };
        let (score, _) = score_promoted_cases(&[case], |_, _| {}, Some(&catalog)).unwrap();
        assert_eq!(score.previous_nanos, 0);
        assert_eq!(score.delta_nanos, score.average_nanos as i128);
        assert_eq!(score.delta_change_nanos, None);
    }

    /// Publish one Hyperreal-style row over an extreme baseline, then reload its mean
    /// and delta. Repeated publication preserves hand-edited Markdown byte for byte.
    #[test]
    fn singleton_score_round_trips_without_changing_the_catalog() {
        let dir = test_directory();
        let path = dir.path().join(BENCHMARKS_NAME);
        let notes = "\r\n    notes with trailing spaces  \r\nlast line";
        fs::write(&path, format!("An example in the introduction:\n{SCORE_NANOS_PREFIX} 99 -->\n{SCORE_SECTION_BEGIN}\n{SCORE_NANOS_PREFIX} 0 -->\n{SCORE_DELTA_PREFIX} {} -->\n{SCORE_SECTION_END}{notes}", i128::MIN)).unwrap();
        let score = PromotedScore::from_probes([3].into_iter(), Some(&path))
            .unwrap()
            .unwrap();
        let row = "| 1 | 3 ns | `generated_tan_p96` | `generated[7] 0` |\n";
        score.write_section(&path, "Hyperreal", row).unwrap();
        let report = fs::read_to_string(&path).unwrap();
        for expected in [
            "| Cases scored | 1 |",
            "| Average score | 3 ns |",
            "| Delta | 3 ns |",
            "| Change in delta | outside signed nanosecond range |",
            row,
        ] {
            assert!(report.contains(expected), "{expected}");
        }
        assert!(!report.contains("current 100"));
        assert!(report.ends_with(notes));
        score.write_section(&path, "Hyperreal", row).unwrap();
        assert_eq!(fs::read_to_string(&path).unwrap(), report);
        let next = PromotedScore::from_probes([3, 6].into_iter(), Some(&path))
            .unwrap()
            .unwrap();
        assert_eq!(next.average_nanos(), 4);
        assert_eq!(next.delta_nanos, 1);
        assert_eq!(next.delta_change_nanos, Some(-2));
    }

    /// Keep an empty roster distinct from a mean outside the signed metadata range.
    /// At the signed limit individual durations can still have an overflowing sum.
    #[test]
    fn score_metadata_accepts_the_largest_encodable_mean() {
        assert!(
            PromotedScore::from_probes([].into_iter(), None)
                .unwrap()
                .is_none()
        );
        assert!(PromotedScore::from_probes([u128::MAX].into_iter(), None).is_err());
        let max = i128::MAX as u128;
        let score = PromotedScore::from_probes([max; 3].into_iter(), None)
            .unwrap()
            .unwrap();
        assert_eq!(score.average_nanos(), max);
        assert_eq!(score.delta_nanos, 0);
    }

    /// Prepend a first score to manual notes and initialize a missing catalog with
    /// the crate heading. In either case both generated markers enclose the metrics.
    #[test]
    fn first_score_precedes_the_catalog() {
        let dir = test_directory();
        let path = dir.path().join(BENCHMARKS_NAME);
        let score = PromotedScore::from_probes([1].into_iter(), None)
            .unwrap()
            .unwrap();
        let notes = "hand-edited notes  ";
        for existing in [None, Some(notes)] {
            if let Some(text) = existing {
                fs::write(&path, text).unwrap();
            }
            score.write_section(&path, "test", "ranked rows\n").unwrap();
            let report = fs::read_to_string(&path).unwrap();
            assert!(report.starts_with(SCORE_SECTION_BEGIN));
            let (metrics, suffix) = report.split_once(SCORE_SECTION_END).unwrap();
            assert!(metrics.contains("| Cases scored | 1 |"));
            if let Some(text) = existing {
                assert_eq!(suffix, format!("\n\n{text}"));
            } else {
                assert!(suffix.starts_with("\n\n# test Benchmarks\n"));
            }
        }
    }

    /// A partial marker pair or invalid UTF-8 in the catalog used to be overwritten
    /// during score publication. Preserve both originals on the write error.
    #[test]
    fn invalid_score_catalog_survives_publication() {
        let dir = test_directory();
        let path = dir.path().join(BENCHMARKS_NAME);
        let score = PromotedScore::from_probes([1].into_iter(), None)
            .unwrap()
            .unwrap();
        for original in [SCORE_SECTION_BEGIN.as_bytes(), &[0xff]] {
            fs::write(&path, original).unwrap();
            assert_eq!(
                score
                    .write_section(&path, "test", "row")
                    .unwrap_err()
                    .kind(),
                std::io::ErrorKind::InvalidData
            );
            assert_eq!(fs::read(&path).unwrap(), original);
        }
    }

    /// Retired targets fill the historical top thousand. Two distinct live seeds
    /// must still be replayable, even when a promoted row was saved twice.
    #[test]
    fn retired_history_and_duplicate_promotions_preserve_live_replay() {
        let directory = test_directory();
        let root = directory.path();
        let mut history = String::new();
        for seed in 0..REPORT_LIMIT {
            history.push_str(&format!(
                "| 1 | 1 s | `cargo-fuzz` | `retired` | `seed[{seed}]` |\n"
            ));
        }
        fs::write(root.join(REPORT_NAME), history).unwrap();
        fs::write(root.join(PROMOTED_NAME), format!(
            "retired\tseed[7]\t99\told\nlive\tseed[1]\t9\tfirst\nlive\tseed[1]\t{}\tduplicate\nlive\tseed[2]\t8\trelease\n", u128::MAX
        )).unwrap();
        fs::write(
            root.join(BENCHMARKS_NAME),
            format!("{SCORE_NANOS_PREFIX} 1234 -->\n"),
        )
        .unwrap();
        let current = [TimedCase {
            target: "live".into(),
            seed: 3,
            nanos: 7,
        }];
        let promoted = refresh(root, FIXTURE, &["live".into()], &current, |target, seed| {
            assert_eq!(target, "live");
            assert!((1..=3).contains(&seed));
        });
        assert_eq!(promoted.len(), 2);
        assert_eq!((promoted[0].seed, promoted[0].nanos), (1, u128::MAX));
        assert_eq!((promoted[1].seed, promoted[1].nanos), (3, 7));
        let history = fs::read_to_string(root.join(REPORT_NAME)).unwrap();
        assert_eq!(history.matches(" | `retired` | ").count(), REPORT_LIMIT);
        let catalog = fs::read_to_string(root.join(BENCHMARKS_NAME)).unwrap();
        assert!(catalog.contains(&format!("{SCORE_PREVIOUS_NANOS_PREFIX} 1234 -->")));
        assert!(catalog.contains(
            "arithmetic mean of the fastest of five wall-clock probes per promoted case"
        ));
        assert!(catalog.contains("| Cases scored | 2 |"));
        assert!(history.contains("up to 100"));
        assert!(
            fs::read_to_string(root.join(PROMOTED_NAME))
                .unwrap()
                .contains("up to 100")
        );
    }
}
