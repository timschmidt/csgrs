//! Commit a route edit, undo it, reload the history from in-memory
//! JSON and redo it before writing a finite KiCad board projection.

use std::error::Error;
use std::ffi::OsString;
use std::io::Write;
use std::path::Path;

use hypercircuit::{
    BoardId, CircuitId, DesignEdit, DesignEditBatch, DesignEditId, DesignHistory, DesignRevision,
    KiCadExportOptions, KiCadImportOptions, KiCadImportReport, Real, RouteId, SemanticDocument,
};

/// Required positional arguments. The width is a ratio in millimetres.
const USAGE: &str = "usage: semantic_edit INPUT OUTPUT ROUTE WIDTH_NUMERATOR WIDTH_DENOMINATOR";

/// Read at most one argument beyond the required five, so extra
/// arguments fail before the input board or any sidecars are opened.
fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = std::env::args_os().skip(1).take(6).collect();
    run(&args, std::io::stdout().lock())
}

/// Show help or change the width of one imported route. The input and
/// output paths remain native. A malformed ratio, failed edit, replay
/// or projection returns before writing. File writes are sequential,
/// so an I/O failure can leave a partial set of output files.
fn run(args: &[OsString], mut log: impl Write) -> Result<(), Box<dyn Error>> {
    if matches!(args, [flag] if flag == "--help" || flag == "-h") {
        writeln!(log, "{USAGE}")?;
        writeln!(
            log,
            "Use an imported route ID such as kicad-segment-0 and an integer ratio in mm."
        )?;
        writeln!(
            log,
            "Use a fresh output path. The KiCad board and any emitted companions overwrite existing files."
        )?;
        return Ok(());
    }
    let [input, output, route, numerator, denominator] = args else {
        return Err(USAGE.into());
    };
    let route = route.to_str().ok_or(USAGE)?;
    let numerator = numerator.to_str().ok_or(USAGE)?.parse::<i64>()?;
    let denominator = denominator.to_str().ok_or(USAGE)?.parse::<i64>()?;
    let width = (Real::from(numerator) / Real::from(denominator))?;
    let copper_thickness = (Real::from(35) / Real::from(1_000))?;
    let circuit_id = CircuitId::new("semantic-edit")?;
    let board_id = BoardId::new("semantic-edit")?;
    let import_options = || {
        KiCadImportOptions::new(
            circuit_id.clone(),
            board_id.clone(),
            copper_thickness.clone(),
        )
    };
    let input_path = Path::new(input);
    let input_rules = input_path.with_extension("kicad_dru");
    let input_project = input_path.with_extension("kicad_pro");
    let imported = if input_project.is_file() {
        KiCadImportReport::from_project_paths(
            input_path,
            &input_project,
            input_rules.is_file().then_some(input_rules.as_path()),
            import_options(),
        )
    } else if input_rules.is_file() {
        KiCadImportReport::from_paths(input_path, &input_rules, import_options())
    } else {
        KiCadImportReport::from_path(input_path, import_options())
    }?;
    let document = SemanticDocument::new(imported.circuit, None)?.with_pcb(imported.layout)?;
    let mut history = DesignHistory::new(document)?;
    let committed = history.commit(DesignEditBatch {
        id: DesignEditId::new("cli-route-width")?,
        expected_revision: DesignRevision::default(),
        editor: "semantic-edit-example".into(),
        edits: vec![DesignEdit::SetRouteWidth {
            route: RouteId::new(route)?,
            width,
        }],
    })?;
    let undone = history.undo()?;
    let retained_json = history.to_json_pretty()?;
    let mut history = DesignHistory::from_json(&retained_json)?;
    let redone = history.redo()?;
    let document = history.document();
    let exported = document
        .pcb
        .as_ref()
        .expect("imported document has a PCB")
        .export_kicad(&document.circuit, KiCadExportOptions::default())?;
    let output_path = Path::new(output);
    std::fs::write(output_path, exported.board)?;
    if let Some(rules) = exported.design_rules {
        std::fs::write(output_path.with_extension("kicad_dru"), rules)?;
    }
    if let Some(project) = exported.project {
        std::fs::write(output_path.with_extension("kicad_pro"), project)?;
    }
    writeln!(
        log,
        "committed {} at revision {}, undo={}, persisted bytes={}, redo={}; export omissions={}",
        committed.original_batch.as_str(),
        committed.replay.to_revision.value(),
        undone.replay.to_revision.value(),
        retained_json.len(),
        redone.replay.to_revision.value(),
        exported.omissions.len()
    )?;
    writeln!(
        log,
        "numeric imports={}, import omissions={}, numeric projections={}",
        imported.numeric_imports.len(),
        imported.omissions.len(),
        exported.numeric_projections.len()
    )?;
    let field = format!("route.{route}.width");
    for projection in &exported.numeric_projections {
        if projection.field == field {
            writeln!(
                log,
                "{field} = {} mm, projected to {} mm",
                projection.source, projection.emitted
            )?;
        }
    }
    for omission in imported.omissions {
        writeln!(log, "import omitted {omission:?}")?;
    }
    for omission in exported.omissions {
        writeln!(log, "export omitted {omission:?}")?;
    }
    Ok(())
}

/// The documented help command succeeds without a board. A missing
/// argument or a trailing argument is a usage error, not a file lookup.
#[test]
fn help_and_arity_do_not_require_a_board() {
    for flag in ["--help", "-h"] {
        let mut log = Vec::new();
        run(&[flag.into()], &mut log).unwrap();
        assert!(log.starts_with(USAGE.as_bytes()));
    }
    for args in [
        vec![],
        vec!["missing", "out", "route", "1"],
        vec!["missing", "out", "route", "1", "3", "extra"],
    ] {
        let args: Vec<_> = args.into_iter().map(OsString::from).collect();
        assert_eq!(run(&args, Vec::new()).unwrap_err().to_string(), USAGE);
    }
}

/// Editing to a third keeps the exact history and announces both
/// generated route identities and decimal projection. A later width
/// that rounds to zero must leave the output untouched.
#[test]
fn route_edit_reports_import_loss_and_projection_before_retry() {
    let dir = tempfile::tempdir().unwrap();
    let input = dir.path().join("input.kicad_pcb");
    let output = dir.path().join("output.kicad_pcb");
    std::fs::write(
        &input,
        include_str!("../../hyperdrc/tests/fixtures/rule-export.kicad_pcb"),
    )
    .unwrap();
    let mut args = [
        input.into_os_string(),
        output.clone().into_os_string(),
        "kicad-segment-0".into(),
        "1".into(),
        "3".into(),
    ];
    let mut log = Vec::new();
    run(&args, &mut log).unwrap();
    let log = String::from_utf8(log).unwrap();
    assert!(log.contains("import omitted GeneratedFeatureIds"));
    assert!(log.contains("route.kicad-segment-0.width = 1/3 mm, projected to 0.333333333 mm"));
    let board = std::fs::read_to_string(&output).unwrap();
    assert!(board.contains("(width 0.333333333)"));
    args[4] = "4000000000".into();
    let error = run(&args, Vec::new()).unwrap_err();
    assert_eq!(
        error.downcast_ref::<hypercircuit::KiCadExportError>(),
        Some(&hypercircuit::KiCadExportError::DegenerateDimension(
            "route.kicad-segment-0.width".into()
        ))
    );
    assert_eq!(std::fs::read_to_string(output).unwrap(), board);
}
