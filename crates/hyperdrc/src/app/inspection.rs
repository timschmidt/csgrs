//! Summarize tester handoffs as review warnings. Text hints, scan
//! statements and result labels do not prove coverage or board quality.
//! Read the entire UTF-8 file into memory. Additional storage grows with
//! the longest line, statement or table record and the header.
//! No total work limit is imposed.

use super::{handoff_warning, normalized_field_name};
use crate::checks::artifact_table::{TableDelimiter, detect_table_delimiter, split_row};
use crate::io::InspectionKind;
use crate::report::Diagnostic;
use std::path::Path;

/// Retain the original source on every warning. An unreadable file has
/// no counts. Scan vectors and device descriptions never become tables.
/// Structured XML and JSON receive text hints only.
pub(super) fn diagnostics(
    path: &Path,
    source: &str,
    kind: InspectionKind,
    extension: &str,
) -> Vec<Diagnostic> {
    let text = match std::fs::read_to_string(path) {
        Ok(text) => text,
        Err(error) => {
            return vec![handoff_warning(
                source,
                "test-inspection-unreadable",
                None,
                format!("test/inspection handoff file could not be read: {error}"),
            )];
        }
    };
    let text = text.strip_prefix('\u{feff}').unwrap_or(&text);
    let label = match kind {
        InspectionKind::BoundaryScan => "boundary-scan",
        InspectionKind::FlyingProbe => "flying-probe",
        InspectionKind::Optical => "AOI",
        InspectionKind::Contact => "bed-of-nails/ICT",
        InspectionKind::Fixture => "test/inspection",
    };
    let mut rows = vec![
        handoff_warning(
            source,
            "test-inspection-present",
            None,
            format!(
                "{label} handoff is present; HyperDRC records parser evidence but does not import boundary-scan, flying-probe, AOI, ICT, or fixture semantics yet"
            ),
        ),
        handoff_warning(source, "test-inspection-summary", None, text_summary(text)),
    ];
    if matches!(extension, "xml" | "json" | "bsdl") {
        return rows;
    }
    let mixed =
        matches!(kind, InspectionKind::BoundaryScan) && !matches!(extension, "svf" | "csv" | "tsv");
    let table = if extension == "svf" {
        Ok(None)
    } else {
        table_summary(text, mixed)
    };
    if extension == "svf" || (mixed && matches!(table, Ok(None))) {
        let (scan, pending) = scan_summary(text);
        if scan.commands > 0 {
            let Scan {
                commands,
                sir,
                sdr,
                runtest,
                state,
                trst,
                tdi,
                tdo,
                masks,
            } = scan;
            let message = format!(
                "boundary-scan parser evidence: commands={commands} sir={sir} sdr={sdr} \
                 runtest={runtest} state={state} trst={trst} tdi={tdi} tdo={tdo} masks={masks}"
            );
            rows.push(handoff_warning(
                source,
                "boundary-scan-summary",
                None,
                message,
            ));
        }
        if let Some(line) = pending {
            rows.push(handoff_warning(
                source,
                "boundary-scan-unterminated",
                Some(line),
                "Final scan statement has no semicolon and was excluded from the counts.".into(),
            ));
        }
    }
    match table {
        Ok(Some(message)) => rows.push(handoff_warning(
            source,
            "test-inspection-table-summary",
            None,
            message,
        )),
        Ok(None) => {}
        Err((line, reason)) => rows.push(handoff_warning(
            source,
            "test-inspection-table-invalid",
            Some(line),
            format!("Inspection table counts unavailable: {reason}"),
        )),
    }
    rows
}

/// Count nonblank physical lines, including comments and headers.
/// Each ASCII substring group matches at most once per line. A match
/// inside a longer word is only a hint, independent of table results.
fn text_summary(text: &str) -> String {
    let mut lines = 0;
    let mut probes = 0;
    let mut nets = 0;
    let mut components = 0;
    let mut results = 0;
    for line in text.lines() {
        let lower = line.trim().to_ascii_lowercase();
        if lower.is_empty() {
            continue;
        }
        lines += 1;
        let contains = |words: &[&str]| usize::from(words.iter().any(|word| lower.contains(word)));
        probes += contains(&["probe", "testpoint", "test point"]);
        nets += contains(&["net", "signal"]);
        components += contains(&["refdes", "component", "part", "pin"]);
        results += contains(&["pass", "fail", "open", "short"]);
    }
    format!(
        "test/inspection parser evidence: lines={lines}, probe-like={probes}, net-like={nets}, component-like={components}, pass/fail-like={results}; review against design package outputs until a full tester-format importer is implemented"
    )
}

/// Counts of complete statements with a recognized SVF command word.
/// The five individual totals cover a subset of the vocabulary.
#[derive(Default)]
struct Scan {
    /// Recognized statements including configuration, headers, trailers and parallel I/O.
    commands: usize,
    /// Instruction register scans.
    sir: usize,
    /// Data register scans.
    sdr: usize,
    /// Timed or clocked runs.
    runtest: usize,
    /// Explicit state transitions.
    state: usize,
    /// Reset pin commands.
    trst: usize,
    /// Scan, header or trailer statements mentioning input data.
    tdi: usize,
    /// Scan, header or trailer statements mentioning output data.
    tdo: usize,
    /// Statements specifying MASK or SMASK, counted once even with both.
    masks: usize,
}

impl Scan {
    /// Count a terminated command or recognize a pending one. Inspect
    /// explicit argument names only, without validating bit lengths,
    /// simulating state transitions or carrying values between scans.
    fn record(&mut self, statement: &str, complete: bool) -> bool {
        let upper = statement.to_ascii_uppercase();
        let mut parts = upper.split_ascii_whitespace();
        let Some(command) = parts.next() else {
            return false;
        };
        let counter = match command {
            "SIR" => Some(&mut self.sir),
            "SDR" => Some(&mut self.sdr),
            "STATE" => Some(&mut self.state),
            "RUNTEST" => Some(&mut self.runtest),
            "TRST" => Some(&mut self.trst),
            "ENDIR" | "ENDDR" | "FREQUENCY" | "HIR" | "HDR" | "TIR" | "TDR" | "PIO" | "PIOMAP" => {
                None
            }
            _ => return false,
        };
        if !complete {
            return true;
        }
        self.commands += 1;
        if let Some(count) = counter {
            *count += 1;
        }
        if matches!(command, "SIR" | "SDR" | "HIR" | "HDR" | "TIR" | "TDR") {
            let (mut input, mut output, mut mask) = (false, false, false);
            for part in parts {
                match part.split('(').next() {
                    Some("TDI") => input = true,
                    Some("TDO") => output = true,
                    Some("MASK" | "SMASK") => mask = true,
                    _ => {}
                }
            }
            self.tdi += usize::from(input);
            self.tdo += usize::from(output);
            self.masks += usize::from(mask);
        }
        true
    }
}

/// Strip both SVF line comment forms before recognizing semicolons.
/// Return the one-based first line of a trailing recognized command
/// without its required terminator. Unknown commands contribute nothing.
fn scan_summary(text: &str) -> (Scan, Option<usize>) {
    let mut counts = Scan::default();
    let mut statement = String::new();
    let mut start = 0;
    for (line, raw) in text.lines().enumerate() {
        let content = raw
            .split('!')
            .next()
            .unwrap_or_default()
            .split("//")
            .next()
            .unwrap_or_default();
        for piece in content.split_inclusive(';') {
            let body = piece.trim_end_matches(';').trim();
            if !body.is_empty() {
                if statement.is_empty() {
                    start = line + 1;
                } else {
                    statement.push(' ');
                }
                statement.push_str(body);
            }
            if piece.ends_with(';') {
                counts.record(&statement, true);
                statement.clear();
            }
        }
    }
    let pending = counts.record(&statement, false).then_some(start);
    (counts, pending)
}

/// Yield borrowed logical records with one-based starting lines. Ignore
/// blank and hash-prefixed lines between records. Spaces may precede a
/// comment. A leading tab preserves an empty first column. Paired quotes have no
/// net effect on the boundary. Preserve an unfinished record for validation.
fn records(mut text: &str) -> impl Iterator<Item = (usize, &str)> {
    let mut line = 1;
    std::iter::from_fn(move || {
        let mut start = line;
        let mut length = 0;
        let mut quoted = false;
        for part in text.split_inclusive('\n') {
            line += 1;
            if length == 0
                && (part.trim().is_empty() || part.trim_start_matches(' ').starts_with('#'))
            {
                text = &text[part.len()..];
                start = line;
                continue;
            }
            length += part.len();
            quoted ^= part.matches('"').count() % 2 == 1;
            if !quoted {
                break;
            }
        }
        if length == 0 {
            return None;
        }
        let (record, rest) = text.split_at(length);
        text = rest;
        Some((start, record.trim_end_matches(['\n', '\r'])))
    })
}

/// Require quotes around a whole cell with only padding on either side.
/// The shared decoder accepts looser input in legacy package checks.
fn cells(
    record: &str,
    delimiter: TableDelimiter,
    line: usize,
) -> Result<Vec<String>, (usize, &'static str)> {
    let mut chars = record.chars().peekable();
    let mut quoted = false;
    let mut started = false;
    let mut closed = false;
    while let Some(ch) = chars.next() {
        if quoted {
            if ch == '"' && chars.next_if_eq(&'"').is_none() {
                quoted = false;
                closed = true;
            }
        } else if delimiter.matches(ch) {
            started = false;
            closed = false;
        } else if !ch.is_whitespace() {
            if closed || (ch == '"' && started) {
                return Err((line, "unexpected text or quote in a field"));
            }
            quoted = ch == '"';
            started = true;
        }
    }
    if quoted {
        return Err((line, "unfinished quoted field"));
    }
    Ok(split_row(record, delimiter))
}

/// Summarize an explicit comma, tab or semicolon header. Count nonempty
/// logical rows of matching width. Withhold the whole table summary on
/// malformed records or ambiguous result columns. Report the first error.
/// For mixed scan text require a recognizable column before giving
/// a table priority over commands such as STATE. A leading SVF comment
/// selects the scan reader for this mixed case. Unknown nonempty
/// outcomes count as other. Explicit `FAIL: OPEN` and `FAIL: SHORT` each
/// contribute to both the failure count and the named fault.
fn table_summary(text: &str, mixed: bool) -> Result<Option<String>, (usize, &'static str)> {
    let mut records = records(text);
    let Some((line, header)) = records.next() else {
        return Ok(None);
    };
    if mixed && (header.trim_start().starts_with('!') || header.trim_start().starts_with("//")) {
        return Ok(None);
    }
    if header.matches('"').count() % 2 == 1 {
        return Err((line, "unfinished quoted header"));
    }
    let delimiter = detect_table_delimiter(header);
    if matches!(delimiter, TableDelimiter::Whitespace) {
        return Ok(None);
    }
    let headers = cells(header, delimiter, line)?
        .into_iter()
        .map(|h| normalized_field_name(&h))
        .collect::<Vec<_>>();
    let has = |aliases: &[&str]| headers.iter().any(|key| aliases.contains(&key.as_str()));
    let refdes = has(&["refdes", "reference", "designator", "component", "part"]);
    let net = has(&["net", "signal", "netname"]);
    let probe = has(&[
        "probe",
        "probeid",
        "testpoint",
        "testpointid",
        "tp",
        "fixturepin",
    ]);
    let xy = has(&["x", "xmm", "xmil", "posx", "locationx", "probex"])
        && has(&["y", "ymm", "ymil", "posy", "locationy", "probey"]);
    let mut results = headers.iter().enumerate().filter(|(_, key)| {
        matches!(
            key.as_str(),
            "result" | "status" | "outcome" | "measurement" | "inspectionresult"
        )
    });
    let result = results.next().map(|(index, _)| index);
    if mixed && !(refdes || net || probe || xy || result.is_some()) {
        return Ok(None);
    }
    if results.next().is_some() {
        return Err((line, "multiple candidate result columns"));
    }
    let [mut rows, mut pass, mut fail, mut open, mut short, mut other] = [0usize; 6];
    for (line, record) in records {
        let row = cells(record, delimiter, line)?;
        if row.iter().all(String::is_empty) {
            continue;
        }
        if row.len() != headers.len() {
            return Err((line, "row width differs from header"));
        }
        rows += 1;
        if let Some(index) = result {
            match row[index].to_ascii_lowercase().as_str() {
                "pass" | "passed" | "ok" => pass += 1,
                "fail" | "failed" | "error" => fail += 1,
                "open" | "open circuit" => open += 1,
                "short" | "short circuit" => short += 1,
                "fail: open" => {
                    fail += 1;
                    open += 1;
                }
                "fail: short" => {
                    fail += 1;
                    short += 1;
                }
                "" => {}
                _ => other += 1,
            }
        }
    }
    Ok(Some(format!(
        "test/inspection table evidence: rows={rows} columns={} refdes-column={refdes} net-column={net} probe-column={probe} xy-columns={xy} result-column={} pass-results={pass} fail-results={fail} open-results={open} short-results={short} other-results={other}",
        headers.len(),
        result.is_some()
    )))
}
