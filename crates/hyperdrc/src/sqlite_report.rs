//! SQLite report sink for design-readiness findings.
//!
//! The schema keeps frequently queried fields as columns and stores nested
//! geometry, subjects and execution coverage as JSON. A report database holds
//! one run. Rewriting it replaces all four report tables’ contents.

use std::path::Path;

use anyhow::{Context, Result};
use rusqlite::{Connection, OptionalExtension, params};

use crate::report::{Diagnostic, Report, Violation};

/// Create or replace a run in a dedicated report database, creating missing parent
/// directories. Replace all rows in one transaction. Existing report tables
/// must have the definitions emitted by this writer. Use a fresh database if
/// a definition differs. The display ID and evidence digest can both repeat.
/// Query `findings` by `rowid` for individual occurrences and
/// `run_summary.coverage_json` for ordered check outcomes.
///
/// # Errors
///
/// Reject nonfinite geometry before opening the database. Return schema,
/// serialization, I/O and SQL errors, including counts or indices outside signed
/// 64-bit range. A failed transaction rolls back changes but a newly created file may
/// remain.
pub fn write_report_sqlite(report: &Report, path: &Path) -> Result<()> {
    report.validate_export_geometry()?;
    if let Some(parent) = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
    {
        std::fs::create_dir_all(parent)
            .with_context(|| format!("failed to create {}", parent.display()))?;
    }
    let mut connection = Connection::open(path)
        .with_context(|| format!("failed to open SQLite report {}", path.display()))?;
    connection.pragma_update(None, "foreign_keys", true)?;
    let transaction = connection.transaction()?;
    create_schema(&transaction)?;
    insert_report(&transaction, report)?;
    transaction.commit()?;
    Ok(())
}

/// Current table definitions for a single report. SQLite stores each
/// statement without the terminating semicolon in its schema catalog.
const REPORT_TABLES: [(&str, &str); 4] = [
    (
        "run_summary",
        "CREATE TABLE run_summary (
    id INTEGER PRIMARY KEY CHECK (id = 1),
    violation_count INTEGER NOT NULL,
    waived_count INTEGER NOT NULL,
    errors INTEGER NOT NULL,
    warnings INTEGER NOT NULL,
    summary_json TEXT NOT NULL,
    coverage_json TEXT,
    files_json TEXT
)",
    ),
    (
        "inputs",
        "CREATE TABLE inputs (
    id INTEGER PRIMARY KEY,
    adapter TEXT NOT NULL,
    role TEXT NOT NULL,
    path TEXT NOT NULL,
    origin TEXT,
    source_units TEXT,
    normalized_units TEXT,
    source_json TEXT NOT NULL
)",
    ),
    (
        "diagnostics",
        "CREATE TABLE diagnostics (
    id INTEGER PRIMARY KEY,
    source TEXT NOT NULL,
    line INTEGER,
    severity TEXT NOT NULL,
    code TEXT NOT NULL,
    message TEXT NOT NULL
)",
    ),
    (
        "findings",
        "CREATE TABLE findings (
    id TEXT NOT NULL,
    waived INTEGER NOT NULL,
    check_name TEXT NOT NULL,
    severity TEXT NOT NULL,
    layers_json TEXT NOT NULL,
    island_index INTEGER,
    total_area REAL NOT NULL,
    polygons_json TEXT NOT NULL,
    locations_json TEXT NOT NULL,
    message TEXT,
    evidence_id TEXT NOT NULL,
    subjects_json TEXT NOT NULL
)",
    ),
];

/// Install missing tables and indexes. Require the writer's own table
/// definitions before clearing any run, even if no findings will be inserted.
fn create_schema(connection: &rusqlite::Transaction<'_>) -> Result<()> {
    for (name, definition) in REPORT_TABLES {
        let existing: Option<String> = connection
            .query_row(
                "SELECT sql FROM sqlite_schema WHERE type='table' AND name=?1 COLLATE NOCASE",
                [name],
                |row| row.get(0),
            )
            .optional()?;
        if let Some(existing) = existing {
            anyhow::ensure!(
                existing == definition,
                "unexpected {name} table definition, write to a new report file"
            );
        } else {
            connection.execute(definition, [])?;
        }
    }
    connection.execute_batch(
        r#"
CREATE INDEX IF NOT EXISTS idx_findings_id ON findings(id);
CREATE INDEX IF NOT EXISTS idx_findings_check ON findings(check_name);
CREATE INDEX IF NOT EXISTS idx_findings_waived ON findings(waived);
CREATE INDEX IF NOT EXISTS idx_diagnostics_code ON diagnostics(code);
"#,
    )?;
    Ok(())
}

/// Replace all run rows with the supplied totals, ordered inputs, diagnostics and
/// both finding lists. Leave commit and failure rollback to the caller.
fn insert_report(connection: &rusqlite::Transaction<'_>, report: &Report) -> Result<()> {
    connection.execute("DELETE FROM run_summary", [])?;
    connection.execute("DELETE FROM inputs", [])?;
    connection.execute("DELETE FROM diagnostics", [])?;
    connection.execute("DELETE FROM findings", [])?;

    connection.execute(
        "INSERT INTO run_summary (id, violation_count, waived_count, errors, warnings, summary_json, coverage_json, files_json)
         VALUES (1, ?1, ?2, ?3, ?4, ?5, ?6, ?7)",
        params![
            i64::try_from(report.violation_count)?,
            i64::try_from(report.waived_count)?,
            i64::try_from(report.summary.errors)?,
            i64::try_from(report.summary.warnings)?,
            serde_json::to_string(&report.summary)?,
            serde_json::to_string(&report.coverage)?,
            serde_json::to_string(&report.files)?,
        ],
    )?;

    for input in &report.inputs {
        connection.execute(
            "INSERT INTO inputs
             (adapter, role, path, origin, source_units, normalized_units, source_json)
             VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7)",
            params![
                format!("{:?}", input.adapter),
                format!("{:?}", input.role),
                input.path.as_str(),
                input.origin.as_deref(),
                input.source_units.as_deref(),
                input.normalized_units.as_deref(),
                serde_json::to_string(input)?,
            ],
        )?;
    }

    for diagnostic in &report.diagnostics {
        insert_diagnostic(connection, diagnostic)?;
    }
    for violation in &report.violations {
        insert_violation(connection, violation, false)?;
    }
    for violation in &report.waived_violations {
        insert_violation(connection, violation, true)?;
    }
    Ok(())
}

/// Bind the optional one-based line as a checked signed integer or SQL null.
fn insert_diagnostic(connection: &Connection, diagnostic: &Diagnostic) -> Result<()> {
    connection.execute(
        "INSERT INTO diagnostics (source, line, severity, code, message)
         VALUES (?1, ?2, ?3, ?4, ?5)",
        params![
            diagnostic.source.as_str(),
            diagnostic.line.map(i64::try_from).transpose()?,
            diagnostic.severity.label(),
            diagnostic.code.as_str(),
            diagnostic.message.as_str(),
        ],
    )?;
    Ok(())
}

/// Insert a separate row per occurrence with its original display ID, evidence
/// digest, subjects, geometry and waiver state. Reject unrepresentable indices.
fn insert_violation(connection: &Connection, violation: &Violation, waived: bool) -> Result<()> {
    connection.execute(
        "INSERT INTO findings
         (id, waived, check_name, severity, layers_json, island_index, total_area,
          polygons_json, locations_json, message, evidence_id, subjects_json)
         VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10, ?11, ?12)",
        params![
            violation.id.as_str(),
            i64::from(waived),
            violation.check.as_str(),
            violation.severity.label(),
            serde_json::to_string(&violation.layers)?,
            violation.island_index.map(i64::try_from).transpose()?,
            violation.total_area,
            serde_json::to_string(&violation.polygons)?,
            serde_json::to_string(&violation.locations)?,
            violation.message.as_deref(),
            violation.evidence_id.as_str(),
            serde_json::to_string(&violation.subjects)?,
        ],
    )?;
    Ok(())
}

/// Query fresh reports and check replacement, schema rejection and transaction rollback.
#[cfg(test)]
mod tests {

    use rusqlite::Connection;

    use crate::io::{IoAdapter, IoRole, SourceRecord};
    use crate::report::{
        Diagnostic, Report, Severity, Violation, ViolationPolygon, report_summary,
    };

    use super::write_report_sqlite;

    /// Count both waiver states, finding identities, inputs and diagnostics through
    /// SQL.
    #[test]
    fn writes_queryable_sqlite_report() {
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
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-report.sqlite");

        write_report_sqlite(&report, &path).unwrap();

        let connection = Connection::open(&path).unwrap();
        let active_count: i64 = connection
            .query_row(
                "SELECT COUNT(*) FROM findings WHERE waived = 0",
                [],
                |row| row.get(0),
            )
            .unwrap();
        let waived_count: i64 = connection
            .query_row(
                "SELECT COUNT(*) FROM findings WHERE waived = 1",
                [],
                |row| row.get(0),
            )
            .unwrap();
        let input_count: i64 = connection
            .query_row("SELECT COUNT(*) FROM inputs", [], |row| row.get(0))
            .unwrap();
        let diagnostic_count: i64 = connection
            .query_row("SELECT COUNT(*) FROM diagnostics", [], |row| row.get(0))
            .unwrap();
        let mut statement = connection
            .prepare("SELECT id, evidence_id FROM findings ORDER BY waived")
            .unwrap();
        let identities = statement
            .query_map([], |row| {
                Ok((row.get::<_, String>(0)?, row.get::<_, String>(1)?))
            })
            .unwrap()
            .collect::<Result<Vec<_>, _>>()
            .unwrap();
        drop(statement);
        let expected = report
            .violations
            .iter()
            .chain(&report.waived_violations)
            .map(|finding| (finding.id.clone(), finding.evidence_id.clone()))
            .collect::<Vec<_>>();
        assert_eq!(identities, expected);

        assert_eq!(active_count, 1);
        assert_eq!(waived_count, 1);
        assert_eq!(input_count, 1);
        assert_eq!(diagnostic_count, 1);
        assert!(
            connection
                .prepare("SELECT geometry_hash FROM findings")
                .is_err()
        );
        connection.close().unwrap();
        fixture.close().unwrap();
    }

    /// A table keyed by display ID cannot retain repeated observations.
    /// Reject the database with or without a custom index and keep its rows.
    #[test]
    fn rejects_incompatible_tables_without_migrating_them() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("legacy.sqlite");
        let db = Connection::open(&path).unwrap();
        db.execute_batch(
            "CREATE TABLE findings (
            id TEXT PRIMARY KEY, waived INTEGER NOT NULL, check_name TEXT NOT NULL,
            severity TEXT NOT NULL, layers_json TEXT NOT NULL, island_index INTEGER,
            total_area REAL NOT NULL, polygons_json TEXT NOT NULL, locations_json TEXT NOT NULL,
            message TEXT);
            CREATE TABLE run_summary (id INTEGER PRIMARY KEY CHECK (id=1),
            violation_count INTEGER NOT NULL, waived_count INTEGER NOT NULL,
            errors INTEGER NOT NULL, warnings INTEGER NOT NULL, summary_json TEXT NOT NULL);
            INSERT INTO run_summary VALUES (1,9,0,9,0,'{}');",
        )
        .unwrap();
        let report = crate::report::review_fixture();
        db.execute("CREATE INDEX custom_review ON findings(message)", [])
            .unwrap();
        assert!(write_report_sqlite(&report, &path).is_err());
        let old: i64 = db
            .query_row("SELECT violation_count FROM run_summary", [], |r| r.get(0))
            .unwrap();
        assert_eq!(old, 9);
        db.execute("DROP INDEX custom_review", []).unwrap();
        assert!(write_report_sqlite(&report, &path).is_err());
        let still_old: i64 = db
            .query_row("SELECT violation_count FROM run_summary", [], |r| r.get(0))
            .unwrap();
        assert_eq!(still_old, 9);
        assert!(db.prepare("SELECT coverage_json FROM run_summary").is_err());
    }

    /// Even an empty replacement must detect incompatible finding columns
    /// before deleting the previous report.
    #[test]
    fn empty_run_cannot_clear_an_incompatible_findings_table() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("review.sqlite");
        let mut report = crate::report::review_fixture();
        write_report_sqlite(&report, &path).unwrap();
        let db = Connection::open(&path).unwrap();
        db.execute("ALTER TABLE findings ADD COLUMN extra TEXT", [])
            .unwrap();
        report.violations.clear();
        report.waived_violations.clear();
        report.violation_count = 0;
        report.waived_count = 0;
        report.summary = report_summary(&[], 0);
        assert!(write_report_sqlite(&report, &path).is_err());
        let rows: i64 = db
            .query_row("SELECT count(*) FROM findings", [], |r| r.get(0))
            .unwrap();
        assert_eq!(rows, 3);
    }

    /// Overwrite a current report without accumulating rows or losing
    /// coverage. The ID index must admit repeated findings.
    #[test]
    fn replaces_current_run_with_indexed_occurrences() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("review.sqlite");
        let report = crate::report::review_fixture();
        write_report_sqlite(&report, &path).unwrap();
        let db = Connection::open(&path).unwrap();
        write_report_sqlite(&report, &path).unwrap();
        let rows: i64 = db
            .query_row(
                "SELECT count(*) FROM findings INDEXED BY idx_findings_id WHERE id IS NOT NULL",
                [],
                |r| r.get(0),
            )
            .unwrap();
        assert_eq!(rows, 3);
        let coverage: String = db
            .query_row("SELECT coverage_json FROM run_summary", [], |r| r.get(0))
            .unwrap();
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(&coverage).unwrap()["checks"][2]["status"],
            "uncertain"
        );
    }

    /// Reports count occurrences even when both hashes and the source subject agree.
    #[test]
    fn retains_repeated_observations_and_evidence() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("review.sqlite");
        let report = crate::report::review_fixture();
        write_report_sqlite(&report, &path).unwrap();
        let db = Connection::open(path).unwrap();
        let messages: Vec<String> = db
            .prepare("SELECT message FROM findings WHERE id=?1 ORDER BY rowid")
            .unwrap()
            .query_map([&report.violations[0].id], |r| r.get(0))
            .unwrap()
            .collect::<Result<_, _>>()
            .unwrap();
        assert_eq!(messages, ["first", "second"]);
        let (id, subjects): (String, String) = db
            .query_row(
                "SELECT evidence_id, subjects_json FROM findings WHERE message='first'",
                [],
                |r| Ok((r.get(0)?, r.get(1)?)),
            )
            .unwrap();
        assert_eq!(id, report.violations[0].evidence_id);
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(&subjects).unwrap()[0]["id"],
            "N1"
        );
    }

    /// A host-sized source line outside the SQL integer domain must roll back all rows.
    #[cfg(target_pointer_width = "64")]
    #[test]
    fn invalid_line_preserves_previous_report() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("rollback.sqlite");
        let mut report = crate::report::review_fixture();
        write_report_sqlite(&report, &path).unwrap();
        report.files.clear();
        report.diagnostics.push(Diagnostic {
            source: "test".into(),
            line: Some(usize::MAX),
            severity: Severity::Warning,
            code: "test".into(),
            message: "bad line".into(),
        });
        assert!(write_report_sqlite(&report, &path).is_err());
        let files: String = Connection::open(path)
            .unwrap()
            .query_row("SELECT files_json FROM run_summary", [], |r| r.get(0))
            .unwrap();
        assert_eq!(files, r#"["board.gbr"]"#);
    }
}
