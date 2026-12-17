//! Inspect KiCad JSON artifacts without importing geometry or evaluating
//! rules. DRC entries are parser diagnostics, separate from HyperDRC's
//! active and waived findings. Statistics count tokens and key matches.
//!
//! The shared JSON reader retains numeric spellings, rejects duplicate
//! decoded keys and limits nesting to 127 containers. Both the file and
//! its tree reside in memory. There is no total file size or time limit.

use super::json_table::{Object, Value};
use super::{handoff_warning, normalized_field_name};
use crate::report::{Diagnostic, Severity};
use std::path::Path;

/// Parse a complete document. Use only whole-document syntax errors for
/// file line numbers. Duplicate names are detected within object slices,
/// whose local line numbers need not match the surrounding file.
fn document(text: &str) -> Result<Value<'_>, (Option<usize>, String)> {
    Value::parse(text.as_bytes()).map_err(|error| {
        let syntax = serde_json::from_str::<&serde_json::value::RawValue>(text).err();
        match syntax {
            Some(e) => (Some(e.line()), e.to_string()),
            None => (
                None,
                format!("JSON value rejected (local to the value): {error}"),
            ),
        }
    })
}

/// Report syntax, structure and read failures separately from a successful
/// inventory. Accept object and array wrappers without imposing a board schema.
pub(super) fn statistics(path: &Path, source: &str) -> Vec<Diagnostic> {
    let invalid =
        |line, message| handoff_warning(source, "kicad-statistics-invalid", line, message);
    let text = match std::fs::read_to_string(path) {
        Ok(text) => text,
        Err(error) => {
            return vec![handoff_warning(
                source,
                "kicad-statistics-unreadable",
                None,
                format!("KiCad statistics could not be read: {error}"),
            )];
        }
    };
    let root = match document(&text) {
        Ok(Value::Scalar(_)) => {
            return vec![invalid(
                None,
                "Expected a statistics object or array.".into(),
            )];
        }
        Ok(root) => root,
        Err((line, detail)) => {
            return vec![invalid(
                line,
                format!("Invalid KiCad statistics JSON: {detail}"),
            )];
        }
    };
    let mut counts = Statistics::default();
    counts.visit(&root);
    vec![
        handoff_warning(
            source,
            "kicad-statistics-present",
            None,
            "KiCad JSON statistics are available for review.".into(),
        ),
        handoff_warning(source, "kicad-statistics-summary", None, counts.summary()),
    ]
}

/// Structural evidence across the whole document. Count matching
/// fields once each, regardless of the quantities they contain.
#[derive(Default)]
struct Statistics {
    /// JSON objects, including empty ones.
    objects: usize,
    /// JSON arrays, including empty ones.
    arrays: usize,
    /// Number tokens, including negatives, fractions and exponents.
    numbers: usize,
    /// String values excluding object keys.
    strings: usize,
    /// Boolean values of either polarity.
    booleans: usize,
    /// Explicit null values.
    nulls: usize,
    /// Total object members across all depths.
    keys: usize,
    /// Unsigned integer tokens under layers or layercount.
    layers: usize,
    /// Unsigned integer tokens under tracks or trackcount.
    tracks: usize,
    /// Unsigned integer tokens under vias or viacount.
    vias: usize,
    /// Arrays stored under a zones key.
    zones: usize,
    /// Direct Boolean filled fields on objects in zones arrays.
    filled: usize,
}

impl Statistics {
    /// Inspect field shapes using the normalized source names. No numeric
    /// conversion is needed to recognize an unsigned integer token.
    fn visit(&mut self, value: &Value<'_>) {
        match value {
            Value::Object { fields, .. } => {
                self.objects += 1;
                self.keys += fields.len();
                for (name, child) in fields {
                    let key = normalized_field_name(name);
                    if let Value::Scalar(raw) = child
                        && raw.bytes().all(|b| b.is_ascii_digit())
                    {
                        match key.as_str() {
                            "layers" | "layercount" => self.layers += 1,
                            "tracks" | "trackcount" => self.tracks += 1,
                            "vias" | "viacount" => self.vias += 1,
                            _ => {}
                        }
                    }
                    if let Value::Array(zones) = child
                        && key == "zones"
                    {
                        self.zones += 1;
                        for entry in zones {
                            if let Value::Object { fields, .. } = entry {
                                self.filled += fields
                                    .iter()
                                    .filter(|(k, v)| {
                                        normalized_field_name(k) == "filled"
                                            && matches!(v, Value::Scalar("true" | "false"))
                                    })
                                    .count();
                            }
                        }
                    }
                    self.visit(child);
                }
            }
            Value::Array(items) => {
                self.arrays += 1;
                for child in items {
                    self.visit(child);
                }
            }
            Value::Scalar("null") => self.nulls += 1,
            Value::Scalar("true" | "false") => self.booleans += 1,
            Value::Scalar(raw) if raw.starts_with('"') => self.strings += 1,
            Value::Scalar(_) => self.numbers += 1,
        }
    }

    /// Retain the established report labels and identify the unit of counting.
    fn summary(&self) -> String {
        format!(
            "KiCad statistics token and field occurrences: objects={}, arrays={}, numbers={}, \
            strings={}, booleans={}, nulls={}, keys={}, layer-values={}, track-values={}, \
            via-values={}, zone-arrays={}, filled-zone-values={}. These counts do not measure board features.",
            self.objects,
            self.arrays,
            self.numbers,
            self.strings,
            self.booleans,
            self.nulls,
            self.keys,
            self.layers,
            self.tracks,
            self.vias,
            self.zones,
            self.filled
        )
    }
}

/// Read the three finding arrays of the [KiCad DRC report](https://schemas.kicad.org/drc.v1.json).
/// Also accept a flat entry array or a standalone legacy message.
/// Metadata and affected items are never independent findings.
pub(super) fn drc(path: &Path) -> Vec<Diagnostic> {
    let source = path.display().to_string();
    let warning = |kind: &str, line, message| Diagnostic {
        source: source.clone(),
        line,
        severity: Severity::Warning,
        code: format!("kicad-drc::report-{kind}"),
        message,
    };
    let text = match std::fs::read_to_string(path) {
        Ok(text) => text,
        Err(error) => {
            return vec![warning(
                "unreadable",
                None,
                format!("KiCad DRC report could not be read: {error}"),
            )];
        }
    };
    let root = match document(&text) {
        Ok(root) => root,
        Err((line, detail)) => {
            return vec![warning(
                "malformed-json",
                line,
                format!("Invalid KiCad DRC JSON: {detail}"),
            )];
        }
    };
    let newlines = text
        .match_indices('\n')
        .map(|(index, _)| index)
        .collect::<Vec<_>>();
    let mut rows = Vec::new();
    let mut inspect = |value: &Value<'_>| {
        // Object and scalar tokens are slices of this same document.
        let line = match value {
            Value::Object { raw, .. } | Value::Scalar(raw) => {
                let offset = raw.as_ptr() as usize - text.as_ptr() as usize;
                Some(1 + newlines.partition_point(|&at| at < offset))
            }
            Value::Array(_) => None,
        };
        match entry(value, &source, line) {
            Ok(row) => row,
            Err(detail) => warning("invalid-entry", line, detail.to_string()),
        }
    };
    match &root {
        Value::Object { fields, .. } => {
            let mut recognized = false;
            for key in ["violations", "unconnected_items", "schematic_parity"] {
                if let Some(section) = fields.get(key) {
                    recognized = true;
                    if let Value::Array(entries) = section {
                        rows.extend(entries.iter().map(&mut inspect));
                    } else {
                        rows.push(warning(
                            "invalid-structure",
                            None,
                            format!("Expected an array for {key}."),
                        ));
                    }
                }
            }
            if recognized {
                return rows;
            }
            if MESSAGE_KEYS.iter().any(|key| fields.contains_key(*key)) {
                return vec![inspect(&root)];
            }
        }
        Value::Array(entries) => return entries.iter().map(inspect).collect(),
        Value::Scalar(_) => {}
    }
    vec![warning(
        "invalid-structure",
        None,
        "No recognized KiCad DRC report section or entry.".into(),
    )]
}

/// Accepted message spellings, in descending preference.
const MESSAGE_KEYS: &[&str] = &["description", "message", "text", "title", "error"];

/// Decode only nonempty string values. Missing, nonstring and blank
/// aliases leave the next spelling eligible.
fn field(fields: &Object<'_>, keys: &[&str]) -> anyhow::Result<Option<String>> {
    for key in keys {
        if let Some(Value::Scalar(raw)) = fields.get(*key)
            && raw.starts_with('"')
        {
            let text = serde_json::from_str::<String>(raw)?;
            if !text.trim().is_empty() {
                return Ok(Some(text.trim().to_owned()));
            }
        }
    }
    Ok(None)
}

/// Decode one entry. Keep affected descriptions with the parent message.
/// Exact warning and legacy exclusion labels are nonblocking. An explicit
/// exclusion retains its source severity and comment in the diagnostic.
/// Missing or unrecognized severity otherwise defaults to error.
fn entry(value: &Value<'_>, source: &str, line: Option<usize>) -> anyhow::Result<Diagnostic> {
    let Value::Object { fields, .. } = value else {
        anyhow::bail!("Expected a KiCad DRC entry object.")
    };
    let mut message = field(fields, MESSAGE_KEYS)?
        .ok_or_else(|| anyhow::anyhow!("KiCad DRC entry lacks a nonempty message."))?;
    let mut code = "kicad-drc::violation".to_owned();
    for key in ["type", "code", "rule", "id"] {
        if let Some(text) = field(fields, &[key])? {
            let normalized = text
                .chars()
                .map(|c| {
                    if c.is_ascii_alphanumeric() {
                        c.to_ascii_lowercase()
                    } else {
                        '-'
                    }
                })
                .collect::<String>();
            let tag = normalized.trim_matches('-');
            if !tag.is_empty() {
                code = format!("kicad-drc::{tag}");
                break;
            }
        }
    }
    let label = field(fields, &["severity", "level"])?
        .unwrap_or_default()
        .to_ascii_lowercase();
    let excluded = match fields.get("excluded") {
        Some(Value::Scalar("true")) => true,
        Some(Value::Scalar("false")) | None => matches!(
            label.as_str(),
            "excluded" | "exclusion" | "ignore" | "ignored"
        ),
        _ => anyhow::bail!("KiCad DRC excluded must be Boolean."),
    };
    let severity = if excluded || matches!(label.as_str(), "warn" | "warning") {
        Severity::Warning
    } else {
        Severity::Error
    };
    if excluded {
        let original = if label.is_empty() {
            "unspecified"
        } else {
            &label
        };
        message.push_str(&format!(" [excluded by KiCad, severity={original}]"));
        if let Some(reason) = field(fields, &["comment"])? {
            message.push(' ');
            message.push_str(&reason);
        }
    }
    if let Some(Value::Array(items)) = fields.get("items") {
        for item in items {
            if let Value::Object { fields, .. } = item
                && let Some(detail) = field(fields, MESSAGE_KEYS)?
            {
                message.push_str(" [");
                message.push_str(&detail);
                message.push(']');
            }
        }
    }
    Ok(Diagnostic {
        source: source.to_owned(),
        line,
        severity,
        code,
        message,
    })
}
