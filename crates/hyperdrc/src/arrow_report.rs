//! Arrow IPC report sink for design-readiness findings.
//!
//! The file uses one wide schema with a `record_type` discriminator so summary,
//! input, diagnostic, and finding rows can be read by standard Arrow tools
//! without coordinating multiple schemas.

use std::fs::File;
use std::path::Path;
use std::sync::Arc;

use anyhow::{Context, Result};
use arrow_array::builder::{BooleanBuilder, Float64Builder, StringBuilder, UInt64Builder};
use arrow_array::{ArrayRef, RecordBatch};
use arrow_ipc::writer::FileWriter;
use arrow_schema::{DataType, Field, Schema};

use crate::report::{Diagnostic, Report, Violation};

/// Create parent directories and write a single in-memory record batch as an Arrow
/// IPC file. The summary carries files and ordered check coverage. Finding rows carry
/// waiver state, subjects and both IDs. Repetitions survive.
///
/// # Errors
///
/// Reject nonfinite geometry and UTF-8 columns exceeding `i32::MAX` bytes. Propagate
/// serialization, batch and file errors. Opening the file truncates it after batch
/// construction. Later I/O errors may leave a partial file.
pub fn write_report_arrow(report: &Report, path: &Path) -> Result<()> {
    if let Some(parent) = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
    {
        std::fs::create_dir_all(parent)
            .with_context(|| format!("failed to create {}", parent.display()))?;
    }
    let schema = Arc::new(report_schema());
    let batch = report_batch(report, Arc::clone(&schema))?;
    let file = File::create(path)
        .with_context(|| format!("failed to create Arrow report {}", path.display()))?;
    let mut writer = FileWriter::try_new(file, &schema)
        .with_context(|| format!("failed to open Arrow writer for {}", path.display()))?;
    writer
        .write(&batch)
        .with_context(|| format!("failed to write Arrow report {}", path.display()))?;
    writer
        .finish()
        .with_context(|| format!("failed to finish Arrow report {}", path.display()))?;
    Ok(())
}

/// Define the shared IPC and Parquet column order. Only the row discriminator is
/// required. Nulls mark fields that do not apply or optional values that are absent.
pub(crate) fn report_schema() -> Schema {
    Schema::new(vec![
        Field::new("record_type", DataType::Utf8, false),
        Field::new("id", DataType::Utf8, true),
        Field::new("geometry_hash", DataType::Utf8, true),
        Field::new("waived", DataType::Boolean, true),
        Field::new("adapter", DataType::Utf8, true),
        Field::new("role", DataType::Utf8, true),
        Field::new("source", DataType::Utf8, true),
        Field::new("line", DataType::UInt64, true),
        Field::new("severity", DataType::Utf8, true),
        Field::new("code", DataType::Utf8, true),
        Field::new("check_name", DataType::Utf8, true),
        Field::new("message", DataType::Utf8, true),
        Field::new("layers_json", DataType::Utf8, true),
        Field::new("total_area", DataType::Float64, true),
        Field::new("geometry_json", DataType::Utf8, true),
        Field::new("source_json", DataType::Utf8, true),
        Field::new("summary_json", DataType::Utf8, true),
        Field::new("files_json", DataType::Utf8, true),
        Field::new("coverage_json", DataType::Utf8, true),
        Field::new("evidence_id", DataType::Utf8, true),
        Field::new("subjects_json", DataType::Utf8, true),
        Field::new("island_index", DataType::UInt64, true),
    ])
}

/// Validate geometry and populate summary, input, diagnostic, active and waived rows
/// in order. Use [`report_schema`] for positional column agreement. Return encoding
/// and Arrow validation failures.
pub(crate) fn report_batch(report: &Report, schema: Arc<Schema>) -> Result<RecordBatch> {
    report.validate_export_geometry()?;
    let row_count = 1
        + report.inputs.len()
        + report.diagnostics.len()
        + report.violations.len()
        + report.waived_violations.len();
    let mut rows = Rows::with_capacity(row_count);

    rows.push_summary(report)?;
    for input in &report.inputs {
        rows.push_input(input)?;
    }
    for diagnostic in &report.diagnostics {
        rows.push_diagnostic(diagnostic)?;
    }
    for violation in &report.violations {
        rows.push_violation(violation, false)?;
    }
    for violation in &report.waived_violations {
        rows.push_violation(violation, true)?;
    }

    RecordBatch::try_new(schema, rows.finish()).context("failed to build Arrow report batch")
}

/// Accumulate one complete batch in memory. Each push must append one cell to every
/// column, including nulls for inapplicable fields.
struct Rows {
    /// Discriminate summary, input, diagnostic and finding rows.
    record_type: StringBuilder,
    /// Use `summary` for the run and the display key for each finding.
    id: StringBuilder,
    /// Historical alias for the finding ID, distinct from the baseline fingerprint.
    geometry_hash: StringBuilder,
    /// Distinguish active and suppressed finding occurrences.
    waived: BooleanBuilder,
    /// Debug spelling of the input loader.
    adapter: StringBuilder,
    /// Debug spelling of the input role.
    role: StringBuilder,
    /// Input path or diagnostic source label.
    source: StringBuilder,
    /// One-based diagnostic line when available.
    line: UInt64Builder,
    /// Lowercase diagnostic or finding severity.
    severity: StringBuilder,
    /// Machine-readable diagnostic code.
    code: StringBuilder,
    /// Check responsible for a finding.
    check_name: StringBuilder,
    /// Diagnostic explanation or optional finding detail.
    message: StringBuilder,
    /// Ordered finding layers, preserving empty arrays.
    layers_json: StringBuilder,
    /// Sum of the supplied polygon areas in square millimeters.
    total_area: Float64Builder,
    /// Finding polygons and point locations in report coordinates.
    geometry_json: StringBuilder,
    /// Complete structured input record including available unit provenance.
    source_json: StringBuilder,
    /// Stored severity, check and waiver totals for the run.
    summary_json: StringBuilder,
    /// Run-level file list independent of structured input records.
    files_json: StringBuilder,
    /// Ordered check outcomes including reasons and available provenance.
    coverage_json: StringBuilder,
    /// Finding digest with any release and policy context already bound.
    evidence_id: StringBuilder,
    /// Semantic objects and any source ranges for this occurrence.
    subjects_json: StringBuilder,
    /// Optional source island or profile index supplied by the check.
    island_index: UInt64Builder,
}

impl Rows {
    /// Reserve one slot per row and estimate initial UTF-8 buffer sizes. Run-only
    /// fields need space for a single value.
    fn with_capacity(rows: usize) -> Self {
        Self {
            record_type: StringBuilder::with_capacity(rows, rows * 12),
            id: StringBuilder::with_capacity(rows, rows * 16),
            geometry_hash: StringBuilder::with_capacity(rows, rows * 16),
            waived: BooleanBuilder::with_capacity(rows),
            adapter: StringBuilder::with_capacity(rows, rows * 12),
            role: StringBuilder::with_capacity(rows, rows * 16),
            source: StringBuilder::with_capacity(rows, rows * 24),
            line: UInt64Builder::with_capacity(rows),
            severity: StringBuilder::with_capacity(rows, rows * 8),
            code: StringBuilder::with_capacity(rows, rows * 24),
            check_name: StringBuilder::with_capacity(rows, rows * 24),
            message: StringBuilder::with_capacity(rows, rows * 32),
            layers_json: StringBuilder::with_capacity(rows, rows * 24),
            total_area: Float64Builder::with_capacity(rows),
            geometry_json: StringBuilder::with_capacity(rows, rows * 64),
            source_json: StringBuilder::with_capacity(rows, rows * 64),
            summary_json: StringBuilder::with_capacity(rows, 32),
            files_json: StringBuilder::with_capacity(rows, 64),
            coverage_json: StringBuilder::with_capacity(rows, 128),
            evidence_id: StringBuilder::with_capacity(rows, rows * 72),
            subjects_json: StringBuilder::with_capacity(rows, rows * 32),
            island_index: UInt64Builder::with_capacity(rows),
        }
    }

    /// Serialize the stored counts, file list and coverage on the first row.
    fn push_summary(&mut self, report: &Report) -> Result<()> {
        append_string(&mut self.record_type, "summary")?;
        append_string(&mut self.id, "summary")?;
        self.geometry_hash.append_null();
        self.waived.append_null();
        self.adapter.append_null();
        self.role.append_null();
        self.source.append_null();
        self.line.append_null();
        self.severity.append_null();
        self.code.append_null();
        self.check_name.append_null();
        self.message.append_null();
        self.layers_json.append_null();
        self.total_area.append_null();
        self.geometry_json.append_null();
        self.source_json.append_null();
        append_string(
            &mut self.summary_json,
            serde_json::to_string(&report.summary)?,
        )?;
        append_string(&mut self.files_json, serde_json::to_string(&report.files)?)?;
        append_string(
            &mut self.coverage_json,
            serde_json::to_string(&report.coverage)?,
        )?;
        self.evidence_id.append_null();
        self.subjects_json.append_null();
        self.island_index.append_null();
        Ok(())
    }

    /// Expose input selection columns alongside the full serialized source record.
    fn push_input(&mut self, input: &crate::io::SourceRecord) -> Result<()> {
        append_string(&mut self.record_type, "input")?;
        self.id.append_null();
        self.geometry_hash.append_null();
        self.waived.append_null();
        append_string(&mut self.adapter, format!("{:?}", input.adapter))?;
        append_string(&mut self.role, format!("{:?}", input.role))?;
        append_string(&mut self.source, input.path.as_str())?;
        self.line.append_null();
        self.severity.append_null();
        self.code.append_null();
        self.check_name.append_null();
        self.message.append_null();
        self.layers_json.append_null();
        self.total_area.append_null();
        self.geometry_json.append_null();
        append_string(&mut self.source_json, serde_json::to_string(input)?)?;
        self.summary_json.append_null();
        self.files_json.append_null();
        self.coverage_json.append_null();
        self.evidence_id.append_null();
        self.subjects_json.append_null();
        self.island_index.append_null();
        Ok(())
    }

    /// Append one attributed diagnostic, leaving an unknown source line null.
    fn push_diagnostic(&mut self, diagnostic: &Diagnostic) -> Result<()> {
        append_string(&mut self.record_type, "diagnostic")?;
        self.id.append_null();
        self.geometry_hash.append_null();
        self.waived.append_null();
        self.adapter.append_null();
        self.role.append_null();
        append_string(&mut self.source, diagnostic.source.as_str())?;
        append_u64(&mut self.line, diagnostic.line);
        append_string(&mut self.severity, diagnostic.severity.label())?;
        append_string(&mut self.code, diagnostic.code.as_str())?;
        self.check_name.append_null();
        append_string(&mut self.message, diagnostic.message.as_str())?;
        self.layers_json.append_null();
        self.total_area.append_null();
        self.geometry_json.append_null();
        self.source_json.append_null();
        self.summary_json.append_null();
        self.files_json.append_null();
        self.coverage_json.append_null();
        self.evidence_id.append_null();
        self.subjects_json.append_null();
        self.island_index.append_null();
        Ok(())
    }

    /// Keep the occurrence and supplied waiver state even when an earlier row has
    /// identical geometry and IDs. Serialize geometry and subjects separately.
    fn push_violation(&mut self, violation: &Violation, waived: bool) -> Result<()> {
        append_string(&mut self.record_type, "finding")?;
        append_string(&mut self.id, violation.id.as_str())?;
        append_string(&mut self.geometry_hash, violation.id.as_str())?;
        self.waived.append_value(waived);
        self.adapter.append_null();
        self.role.append_null();
        self.source.append_null();
        self.line.append_null();
        append_string(&mut self.severity, violation.severity.label())?;
        self.code.append_null();
        append_string(&mut self.check_name, violation.check.as_str())?;
        if let Some(message) = &violation.message {
            append_string(&mut self.message, message)?;
        } else {
            self.message.append_null();
        }
        append_string(
            &mut self.layers_json,
            serde_json::to_string(&violation.layers)?,
        )?;
        self.total_area.append_value(violation.total_area);
        append_string(
            &mut self.geometry_json,
            serde_json::to_string(&serde_json::json!({
                "polygons": violation.polygons,
                "locations": violation.locations,
            }))?,
        )?;
        self.source_json.append_null();
        self.summary_json.append_null();
        self.files_json.append_null();
        self.coverage_json.append_null();
        append_string(&mut self.evidence_id, violation.evidence_id.as_str())?;
        append_string(
            &mut self.subjects_json,
            serde_json::to_string(&violation.subjects)?,
        )?;
        append_u64(&mut self.island_index, violation.island_index);
        Ok(())
    }

    /// Consume the builders in schema order for positional batch construction.
    fn finish(mut self) -> Vec<ArrayRef> {
        vec![
            Arc::new(self.record_type.finish()),
            Arc::new(self.id.finish()),
            Arc::new(self.geometry_hash.finish()),
            Arc::new(self.waived.finish()),
            Arc::new(self.adapter.finish()),
            Arc::new(self.role.finish()),
            Arc::new(self.source.finish()),
            Arc::new(self.line.finish()),
            Arc::new(self.severity.finish()),
            Arc::new(self.code.finish()),
            Arc::new(self.check_name.finish()),
            Arc::new(self.message.finish()),
            Arc::new(self.layers_json.finish()),
            Arc::new(self.total_area.finish()),
            Arc::new(self.geometry_json.finish()),
            Arc::new(self.source_json.finish()),
            Arc::new(self.summary_json.finish()),
            Arc::new(self.files_json.finish()),
            Arc::new(self.coverage_json.finish()),
            Arc::new(self.evidence_id.finish()),
            Arc::new(self.subjects_json.finish()),
            Arc::new(self.island_index.finish()),
        ]
    }
}

/// Arrow Utf8 uses signed 32-bit byte offsets over the whole column.
/// Check before extending the buffer to avoid a builder panic.
fn check_offset(current: usize, added: usize) -> Result<()> {
    anyhow::ensure!(
        current.saturating_add(added) <= i32::MAX as usize,
        "Arrow report UTF-8 column exceeds the signed 32-bit offset range"
    );
    Ok(())
}

/// Append one non-null UTF-8 cell if its end offset fits the column format.
fn append_string(builder: &mut StringBuilder, value: impl AsRef<str>) -> Result<()> {
    let text = value.as_ref();
    check_offset(builder.values_slice().len(), text.len())?;
    builder.append_value(text);
    Ok(())
}

/// Preserve absent line or island numbers as null and widen native indices to
/// unsigned 64-bit values.
fn append_u64(builder: &mut UInt64Builder, value: Option<usize>) {
    match value {
        Some(value) => builder.append_value(value as u64),
        None => builder.append_null(),
    }
}

/// Verify the same columns after independent Arrow IPC and Parquet decoding.
#[cfg(test)]
pub(crate) fn assert_review_batch(batch: &RecordBatch, report: &Report) {
    use arrow_array::StringArray;
    assert_eq!(batch.num_rows(), 4);
    let strings = |name: &str| {
        batch
            .column_by_name(name)
            .unwrap()
            .as_any()
            .downcast_ref::<StringArray>()
            .unwrap()
    };
    assert_eq!(strings("message").value(1), "first");
    assert_eq!(strings("message").value(2), "second");
    assert_eq!(strings("files_json").value(0), r#"["board.gbr"]"#);
    let coverage: serde_json::Value =
        serde_json::from_str(strings("coverage_json").value(0)).unwrap();
    assert_eq!(coverage["checks"][2]["status"], "uncertain");
    assert_eq!(
        strings("evidence_id").value(1),
        report.violations[0].evidence_id
    );
    assert_eq!(
        strings("evidence_id").value(3),
        report.waived_violations[0].evidence_id
    );
    assert_eq!(
        strings("subjects_json").value(2),
        r#"[{"kind":"net","id":"N1"}]"#
    );
    let islands = batch
        .column_by_name("island_index")
        .unwrap()
        .as_any()
        .downcast_ref::<arrow_array::UInt64Array>()
        .unwrap();
    assert_eq!(islands.value(2), 7);
    assert!(arrow_array::Array::is_null(islands, 3));
}

/// Decode IPC files through the Arrow reader and check the column offset limit.
#[cfg(test)]
mod tests {
    use std::fs::File;

    use arrow_array::{Array, StringArray};
    use arrow_ipc::reader::FileReader;

    use crate::io::{IoAdapter, IoRole, SourceRecord};
    use crate::report::{
        Diagnostic, Report, Severity, Violation, ViolationPolygon, report_summary,
    };

    use super::write_report_arrow;

    /// Check all row kinds and the nullable legacy display key through IPC decoding.
    #[test]
    fn writes_readable_arrow_report() {
        let active = vec![Violation::new(
            "spacing",
            Severity::Error,
            vec!["F.Cu".to_string()],
            None,
            vec![ViolationPolygon {
                area: 1.0,
                exterior: vec![[0.0, 0.0], [1.0, 0.0], [0.0, 0.0]],
                holes: Vec::new(),
            }],
            vec![[0.5, 0.5]],
            Some("too close".to_string()),
        )];
        let waived = vec![Violation::new(
            "silk",
            Severity::Warning,
            vec!["B.SilkS".to_string()],
            None,
            Vec::new(),
            vec![[2.0, 2.0]],
            Some("waived".to_string()),
        )];
        let report = Report {
            files: vec!["board.gbr".to_string()],
            inputs: vec![SourceRecord::new(
                IoAdapter::DirectFile,
                IoRole::GerberLayer,
                "board.gbr",
                Option::<&std::path::Path>::None,
            )],
            diagnostics: vec![Diagnostic {
                source: "board.gbr".to_string(),
                line: Some(3),
                severity: Severity::Warning,
                code: "gerber::example".to_string(),
                message: "example".to_string(),
            }],
            coverage: Default::default(),
            violation_count: active.len(),
            waived_count: waived.len(),
            waived_violations: waived,
            summary: report_summary(&active, 1),
            violations: active,
        };
        let path =
            std::env::temp_dir().join(format!("hyperdrc-report-{}.arrow", std::process::id()));
        let _ = std::fs::remove_file(&path);

        write_report_arrow(&report, &path).unwrap();

        let file = File::open(&path).unwrap();
        let reader = FileReader::try_new(file, None).unwrap();
        let schema = reader.schema();
        assert!(schema.field_with_name("record_type").is_ok());
        assert!(schema.field_with_name("geometry_hash").is_ok());
        assert!(schema.field_with_name("geometry_json").is_ok());
        let batches: Vec<_> = reader.map(Result::unwrap).collect();
        assert_eq!(batches.len(), 1);
        assert_eq!(batches[0].num_rows(), 5);
        let record_type = batches[0]
            .column_by_name("record_type")
            .unwrap()
            .as_any()
            .downcast_ref::<StringArray>()
            .unwrap();
        assert_eq!(record_type.value(0), "summary");
        assert_eq!(record_type.value(1), "input");
        assert_eq!(record_type.value(2), "diagnostic");
        assert_eq!(record_type.value(3), "finding");
        assert_eq!(record_type.value(4), "finding");
        let geometry_hash = batches[0]
            .column_by_name("geometry_hash")
            .unwrap()
            .as_any()
            .downcast_ref::<StringArray>()
            .unwrap();
        let id = batches[0]
            .column_by_name("id")
            .unwrap()
            .as_any()
            .downcast_ref::<StringArray>()
            .unwrap();
        assert!(geometry_hash.is_null(0));
        assert_eq!(geometry_hash.value(3), id.value(3));
        assert_eq!(geometry_hash.value(4), id.value(4));
        let _ = std::fs::remove_file(path);
    }

    /// Read the physical file and retain repeated findings and uncertain coverage.
    #[test]
    fn review_evidence_survives_export() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("review.arrow");
        let report = crate::report::review_fixture();
        write_report_arrow(&report, &path).unwrap();
        let file = File::open(path).unwrap();
        let batch = FileReader::try_new(file, None)
            .unwrap()
            .next()
            .unwrap()
            .unwrap();
        crate::arrow_report::assert_review_batch(&batch, &report);
    }

    /// Exercise the last representable column byte without allocating two GiB.
    #[test]
    fn utf8_offsets_are_cumulative_and_checked() {
        let max = i32::MAX as usize;
        super::check_offset(max - 1, 1).unwrap();
        assert!(super::check_offset(max - 1, 2).is_err());
        assert!(super::check_offset(1, usize::MAX).is_err());
    }
}
