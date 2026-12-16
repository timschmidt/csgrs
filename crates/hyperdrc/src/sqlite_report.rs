//! SQLite report sink for design-readiness findings.
//!
//! The schema keeps frequently queried fields as columns and stores nested
//! geometry, subjects and execution coverage as JSON. A report database holds
//! one run. Rewriting it replaces all four report tables’ contents.

use std::path::Path;

use anyhow::{Context, Result};
use rusqlite::{Connection, params};

use crate::report::{Diagnostic, Report, Violation};

/// Create or replace a run in a dedicated report database, creating missing parent
/// directories. Upgrade supported legacy tables and replace all rows in one
/// transaction. Query `run_summary.coverage_json` for ordered check outcomes. Use
/// `rowid` to distinguish repeated occurrences within a run. The `geometry_hash`
/// column repeats the display ID.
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

/// Remove the obsolete unique display key only when rewriting a recognized report.
/// Refuse extra columns, triggers, additional indexes and incoming foreign keys
/// before dropping the table. The caller must replace all rows in this transaction.
fn replace_legacy_findings(connection: &rusqlite::Transaction<'_>) -> Result<()> {
    let legacy: bool = connection.query_row(
        "SELECT EXISTS(SELECT 1 FROM pragma_table_info('findings') WHERE name='id' AND pk=1)",
        [],
        |row| row.get(0),
    )?;
    if legacy {
        let columns: String = connection.query_row(
            "SELECT group_concat(name, ',' ORDER BY cid) FROM pragma_table_xinfo('findings') WHERE name <> 'geometry_hash'",
            [],
            |row| row.get(0),
        )?;
        let custom: bool = connection.query_row(
            "SELECT EXISTS(SELECT 1 FROM sqlite_schema WHERE tbl_name='findings'
             AND (type='trigger' OR (type='index' AND name NOT IN
             ('sqlite_autoindex_findings_1','idx_findings_check','idx_findings_geometry_hash','idx_findings_waived'))))
             OR EXISTS(SELECT 1 FROM sqlite_schema AS s, pragma_foreign_key_list(s.name) AS fk
             WHERE s.type='table' AND fk.[table]='findings' COLLATE NOCASE)",
            [], |row| row.get(0),
        )?;
        anyhow::ensure!(
            !custom
                && columns
                    == "id,waived,check_name,severity,layers_json,island_index,total_area,polygons_json,locations_json,message",
            "unrecognized legacy findings schema, write to a new report file"
        );
        connection.execute("DROP TABLE findings", [])?;
    }
    Ok(())
}

/// Create report tables and lookup indexes after removing a legacy display key
/// constraint. Add missing run metadata columns to older databases.
fn create_schema(connection: &rusqlite::Transaction<'_>) -> Result<()> {
    replace_legacy_findings(connection)?;
    connection.execute_batch(
        r#"
CREATE TABLE IF NOT EXISTS run_summary (
    id INTEGER PRIMARY KEY CHECK (id = 1),
    violation_count INTEGER NOT NULL,
    waived_count INTEGER NOT NULL,
    errors INTEGER NOT NULL,
    warnings INTEGER NOT NULL,
    summary_json TEXT NOT NULL,
    coverage_json TEXT,
    files_json TEXT
);
CREATE TABLE IF NOT EXISTS inputs (
    id INTEGER PRIMARY KEY,
    adapter TEXT NOT NULL,
    role TEXT NOT NULL,
    path TEXT NOT NULL,
    origin TEXT,
    source_units TEXT,
    normalized_units TEXT,
    source_json TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS diagnostics (
    id INTEGER PRIMARY KEY,
    source TEXT NOT NULL,
    line INTEGER,
    severity TEXT NOT NULL,
    code TEXT NOT NULL,
    message TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS findings (
    id TEXT NOT NULL,
    geometry_hash TEXT NOT NULL,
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
);
CREATE INDEX IF NOT EXISTS idx_findings_id ON findings(id);
CREATE INDEX IF NOT EXISTS idx_findings_check ON findings(check_name);
CREATE INDEX IF NOT EXISTS idx_findings_geometry_hash ON findings(geometry_hash);
CREATE INDEX IF NOT EXISTS idx_findings_waived ON findings(waived);
CREATE INDEX IF NOT EXISTS idx_diagnostics_code ON diagnostics(code);
"#,
    )?;
    for column in ["coverage_json", "files_json"] {
        let present: bool = connection.query_row(
            "SELECT EXISTS(SELECT 1 FROM pragma_table_info('run_summary') WHERE name=?1)",
            [column],
            |row| row.get(0),
        )?;
        if !present {
            connection.execute(
                &format!("ALTER TABLE run_summary ADD COLUMN {column} TEXT"),
                [],
            )?;
        }
    }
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
         (id, geometry_hash, waived, check_name, severity, layers_json, island_index, total_area,
          polygons_json, locations_json, message, evidence_id, subjects_json)
         VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10, ?11, ?12, ?13)",
        params![
            violation.id.as_str(),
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

/// Query freshly written and migrated databases and exercise transaction rollback.
#[cfg(test)]
mod tests {

    use rusqlite::Connection;

    use crate::io::{IoAdapter, IoRole, SourceRecord};
    use crate::report::{
        Diagnostic, Report, Severity, Violation, ViolationPolygon, report_summary,
    };

    use super::write_report_sqlite;

    /// Count both waiver states, display key aliases, inputs and diagnostics through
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
        let path =
            std::env::temp_dir().join(format!("hyperdrc-report-{}.sqlite", std::process::id()));
        let _ = std::fs::remove_file(&path);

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
        let geometry_hash_count: i64 = connection
            .query_row(
                "SELECT COUNT(*) FROM findings WHERE geometry_hash = id",
                [],
                |row| row.get(0),
            )
            .unwrap();

        assert_eq!(active_count, 1);
        assert_eq!(waived_count, 1);
        assert_eq!(input_count, 1);
        assert_eq!(diagnostic_count, 1);
        assert_eq!(geometry_hash_count, 2);
        let _ = std::fs::remove_file(path);
    }

    /// Opening a pre-hash database must install the column before its index.
    #[test]
    fn upgrades_legacy_findings_and_replaces_run() {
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
        write_report_sqlite(&report, &path).unwrap();
        write_report_sqlite(&report, &path).unwrap();
        let rows: i64 = db.query_row("SELECT count(*) FROM findings INDEXED BY idx_findings_geometry_hash WHERE geometry_hash = id", [], |r|r.get(0)).unwrap();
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
