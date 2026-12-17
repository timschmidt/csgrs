//! Inspect UTF-8 DXF group records for drawing review.
//!
//! Coordinate bounds describe paired source fields, including fields on
//! uncounted entity types. They omit radii, text extents, extrusion,
//! units, block expansion and transforms. No drawing geometry is imported.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use hyperreal::Problem;

use super::super::coordinates::{Bounds, Coordinate};
use crate::report::{Diagnostic, Severity};

/// Preserve the role and source in the count summary and each refusal.
/// The whole file, distinct layer names and an entity's pending fields
/// reside in memory. No aggregate work or storage limit is imposed.
pub(super) fn diagnostics(path: &Path, role: &str, source: &str) -> Vec<Diagnostic> {
    let warning = |code: &str, line: Option<usize>, message: String| Diagnostic {
        source: source.to_owned(),
        line,
        severity: Severity::Warning,
        code: format!("drawing::dxf-{code}"),
        message: format!("{role} DXF {message}"),
    };
    let text = match std::fs::read_to_string(path) {
        Ok(text) => text,
        Err(error) => {
            return vec![warning(
                "unreadable",
                None,
                format!("sidecar could not be read: {error}"),
            )];
        }
    };
    let summary = summarize(&text);
    let entities = summary.entities();
    let bounds = summary
        .bounds
        .as_ref()
        .filter(|_| summary.issues.is_empty())
        .map(Bounds::display)
        .unwrap_or_else(|| "<missing>".into());
    let mut reports = vec![warning(
        "summary",
        None,
        format!(
            "source fields: sections={} entities-section={} entities={entities} lines={} lwpolylines={} polylines={} circles={} arcs={} text={} mtext={} dimensions={} inserts={} layers={} colors={} coordinate-pairs={} bounds={bounds}",
            summary.sections,
            summary.entity_sections,
            summary.lines,
            summary.lwpolylines,
            summary.polylines,
            summary.circles,
            summary.arcs,
            summary.text,
            summary.mtext,
            summary.dimensions,
            summary.inserts,
            summary.layers.len(),
            summary.colors,
            summary.pairs,
        ),
    )];
    if entities == 0 {
        reports.push(warning(
            "no-entities",
            None,
            "contains no common drawing entities".into(),
        ));
    }
    for ((code, reason), line) in summary.issues {
        reports.push(warning(
            code,
            Some(line),
            format!("coordinate bounds withheld because {reason}"),
        ));
    }
    reports
}

/// Common record counts and the extrema of complete numeric pairs.
#[derive(Default)]
struct Summary<'a> {
    /// SECTION markers before the first EOF record.
    sections: usize,
    /// Sections named ENTITIES by their own group 2.
    entity_sections: usize,
    /// LINE records, independent of endpoint validity.
    lines: usize,
    /// Lightweight polylines, counted once per header.
    lwpolylines: usize,
    /// Classic polylines, excluding their separate VERTEX records.
    polylines: usize,
    /// Circle records, irrespective of the radius field.
    circles: usize,
    /// Circular arc records without sweep evaluation.
    arcs: usize,
    /// Single-line text records.
    text: usize,
    /// Multiline text records.
    mtext: usize,
    /// Dimension annotations without interpreting their measurements.
    dimensions: usize,
    /// Block references without evaluating instances.
    inserts: usize,
    /// Distinct nonempty group 8 spellings after trimming.
    layers: BTreeSet<&'a str>,
    /// Group 62 occurrences, including repeated indices.
    colors: usize,
    /// Complete pairs whose two decimal values both parsed.
    pairs: usize,
    /// Candidate extrema, usable only when no issue was recorded.
    bounds: Option<Bounds<'a, 2>>,
    /// First affected source line per diagnostic code and explanation.
    issues: BTreeMap<(&'static str, &'static str), usize>,
}

impl<'a> Summary<'a> {
    /// Sum the nine recognized entity classes, excluding unrelated records.
    fn entities(&self) -> usize {
        self.lines
            + self.lwpolylines
            + self.polylines
            + self.circles
            + self.arcs
            + self.text
            + self.mtext
            + self.dimensions
            + self.inserts
    }

    /// Count one entity marker. Unknown types can still carry coordinate fields.
    fn entity(&mut self, kind: &str) {
        match kind {
            "LINE" => self.lines += 1,
            "LWPOLYLINE" => self.lwpolylines += 1,
            "POLYLINE" => self.polylines += 1,
            "CIRCLE" => self.circles += 1,
            "ARC" => self.arcs += 1,
            "TEXT" => self.text += 1,
            "MTEXT" => self.mtext += 1,
            "DIMENSION" => self.dimensions += 1,
            "INSERT" => self.inserts += 1,
            _ => {}
        }
    }

    /// Keep the earliest one-based line even if groups close out of order.
    fn issue(&mut self, code: &'static str, reason: &'static str, line: usize) {
        self.issues
            .entry((code, reason))
            .and_modify(|n| *n = (*n).min(line))
            .or_insert(line);
    }

    /// Reject incomplete group records and ambiguous section boundaries.
    fn invalid_group(&mut self, line: usize) {
        self.issue(
            "invalid-group",
            "a group or section is incomplete or misplaced",
            line,
        );
    }

    /// Distinguish syntax errors from unavailable exact coordinates.
    fn coordinate(&mut self, (line, text): Field<'a>) -> Option<Coordinate<'a>> {
        match Coordinate::read(text) {
            Ok(number) => return Some(number),
            Err(Problem::Exhausted) => self.issue(
                "number-unavailable",
                "exact coordinate construction failed (Exhausted)",
                line,
            ),
            Err(_) => self.issue(
                "invalid-coordinate",
                "a coordinate is not a finite decimal",
                line,
            ),
        }
        None
    }

    /// Pair the nth x with the nth y for each group suffix. Never let a
    /// missing or invalid component shift a later occurrence into its slot.
    fn finish_record(&mut self, record: &mut [Components<'a>; 9]) {
        for Components { x, y } in record {
            for (&x, &y) in x.iter().zip(y.iter()) {
                if let (Some(x), Some(y)) = (self.coordinate(x), self.coordinate(y)) {
                    self.pairs += 1;
                    Bounds::include(&mut self.bounds, [x, y]);
                }
            }
            let paired = x.len().min(y.len());
            for &(line, _) in x[paired..].iter().chain(&y[paired..]) {
                self.issue(
                    "unpaired-coordinate",
                    "a coordinate lacks its matching component in the same entity",
                    line,
                );
            }
            x.clear();
            y.clear();
        }
    }
}

/// One-based value line and trimmed text, borrowed until the record closes.
type Field<'a> = (usize, &'a str);

/// Components of one group suffix within the current entity.
#[derive(Default)]
struct Components<'a> {
    /// Group 10 through 18 occurrences in source order.
    x: Vec<Field<'a>>,
    /// Matching group 20 through 28 occurrences in source order.
    y: Vec<Field<'a>>,
}

/// Track section names separately from group 2 names inside blocks.
#[derive(PartialEq, Eq)]
enum Section {
    /// Between sections or before the first header.
    Outside,
    /// Waiting for the section's group 2, allowing comments.
    Name,
    /// Inside a non-entity section such as TABLES or BLOCKS.
    Other,
    /// Inside ENTITIES before the first record.
    Entities,
    /// Inside an entity, including types outside the named inventory.
    Record,
}

/// Read alternating code and value lines. Every group 0 ends the previous
/// record. Stop at the first EOF marker and tolerate its absence after a
/// closed section. Keep independent counts even when bounds are withheld.
fn summarize(text: &str) -> Summary<'_> {
    let mut summary = Summary::default();
    let mut state = Section::Outside;
    let mut record = std::array::from_fn(|_| Components::default());
    let mut lines = text.trim_start_matches('\u{feff}').lines().enumerate();
    let mut last_line = 0;
    while let Some((index, code)) = lines.next() {
        let Some((value_index, value)) = lines.next() else {
            summary.invalid_group(index + 1);
            last_line = index + 1;
            break;
        };
        last_line = value_index + 1;
        let value = value.trim();
        let Ok(code) = code.trim().parse::<i32>() else {
            summary.invalid_group(index + 1);
            continue;
        };
        if code == 999 {
            continue;
        }
        if state == Section::Name {
            if code == 2 {
                state = if value.eq_ignore_ascii_case("ENTITIES") {
                    summary.entity_sections += 1;
                    Section::Entities
                } else {
                    Section::Other
                };
                continue;
            }
            summary.invalid_group(index + 1);
            state = Section::Other;
        }
        if code == 0 {
            if state == Section::Record {
                summary.finish_record(&mut record);
            }
            match value.to_ascii_uppercase().as_str() {
                "SECTION" => {
                    if state != Section::Outside {
                        summary.invalid_group(index + 1);
                    }
                    summary.sections += 1;
                    state = Section::Name;
                }
                "ENDSEC" => {
                    if state == Section::Outside {
                        summary.invalid_group(index + 1);
                    }
                    state = Section::Outside;
                }
                "EOF" => {
                    if state != Section::Outside {
                        summary.invalid_group(index + 1);
                    }
                    return summary;
                }
                kind if matches!(state, Section::Entities | Section::Record) => {
                    summary.entity(kind);
                    state = Section::Record;
                }
                _ => {}
            }
        } else if state == Section::Record {
            match code {
                8 if !value.is_empty() => {
                    summary.layers.insert(value);
                }
                62 => summary.colors += 1,
                10..=18 => record[(code - 10) as usize].x.push((last_line, value)),
                20..=28 => record[(code - 20) as usize].y.push((last_line, value)),
                _ => {}
            }
        } else if state == Section::Entities {
            summary.invalid_group(index + 1);
        }
    }
    if state != Section::Outside {
        summary.finish_record(&mut record);
        summary.invalid_group(last_line);
    }
    summary
}
