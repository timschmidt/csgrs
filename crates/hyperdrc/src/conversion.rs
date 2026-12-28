//! Convert TransJLC sources and KiCad boards into directories for readiness checks.
//!
//! Converters are intentionally modeled as external tools. That keeps `hyperdrc`
//! focused on readiness checks while allowing format bridges such as TransJLC to
//! be added without entangling their file naming logic with the checker.

use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};
use std::path::{Path, PathBuf};
use std::process::{Command, ExitStatus, Stdio};

use anyhow::{Context, Result, anyhow};

use crate::cli::{ConversionBackend, SourceEda};
use crate::process_lifecycle::{ChildProcessGuard, configure_child_command};

/// Paths and backend arguments for one external conversion. Pass-through
/// arguments are individual OS arguments. The backend interprets conflicts
/// with built-in flags and can redirect outputs away from the expected paths.
#[derive(Clone, Debug)]
pub struct ConversionRequest {
    /// Select TransJLC conversion or the KiCad CLI export sequence.
    pub backend: ConversionBackend,
    /// TransJLC source tree or individual KiCad board file to fingerprint and pass to the tool.
    pub input_dir: PathBuf,
    /// Create this destination if needed and inventory it after conversion.
    pub output_dir: PathBuf,
    /// TransJLC input dialect, including its automatic detection mode.
    pub source_eda: SourceEda,
    /// Request ZIP output from TransJLC.
    pub zip: bool,
    /// Value passed to the TransJLC archive name flag even if ZIP creation is disabled.
    pub zip_name: String,
    /// Optional front artwork supplied only to TransJLC.
    pub top_color_image: Option<PathBuf>,
    /// Optional back artwork supplied only to TransJLC.
    pub bottom_color_image: Option<PathBuf>,
    /// Program used for TransJLC conversion and its version probe.
    pub transjlc_bin: PathBuf,
    /// Program used for each KiCad command and its version probe.
    pub kicad_cli_bin: PathBuf,
    /// Append to TransJLC or insert before the board path for KiCad Gerber export only.
    pub extra_args: Vec<String>,
    /// Additional KiCad drill arguments after the Excellon format selection.
    pub kicad_drill_args: Vec<String>,
    /// Additional position arguments after CSV and millimetre defaults.
    pub kicad_pos_args: Vec<String>,
    /// Arguments for the KiCad electrical test netlist export.
    pub kicad_ipcd356_args: Vec<String>,
    /// Arguments following JSON, millimetre and all-severity DRC flags.
    pub kicad_drc_args: Vec<String>,
    /// Also request IPC-2581, ODB++, STEP, GLB, PLY and JSON statistics in that order.
    pub kicad_handoff_exports: bool,
    /// Also request DXF, single SVG and single PDF drawings after handoff exports.
    pub kicad_review_exports: bool,
    /// Additional KiCad DXF options when review exports are enabled.
    pub kicad_dxf_args: Vec<String>,
    /// Options following the single-file SVG flag for review exports.
    pub kicad_svg_args: Vec<String>,
    /// Options following the single-file PDF flag for review exports.
    pub kicad_pdf_args: Vec<String>,
}

/// Run the selected external tool and collect source and output evidence.
///
/// Fingerprint the input before creating the destination. A converter error
/// takes precedence over a failed input scan, so the tool can still run and
/// leave files on disk on failure. Use a separate, empty output directory
/// for each independent conversion. Existing output files are retained.
///
/// TransJLC runs once. KiCad runs the five standard exports and checks,
/// then any handoff and drawing exports. Only DRC accepts exit code 5
/// in addition to zero. A version probe follows successful commands.
/// Process creation, capture, inventory or source read failures prevent
/// publication. Success does not certify generated files or their geometry.
///
/// Callers must trust the executables, arguments and trees, including
/// symlink targets. No process deadline or overall memory limit applies.
/// Each input file is read into memory. Both diagnostic pipes are drained
/// to EOF, which can be delayed by workers that inherit them.
pub fn convert(request: &ConversionRequest) -> Result<ConversionOutput> {
    let original = input_hash(&request.input_dir);
    std::fs::create_dir_all(&request.output_dir)
        .with_context(|| format!("failed to create {}", request.output_dir.display()))?;
    let (steps, executable, drc_report) = match request.backend {
        ConversionBackend::Transjlc => (vec![run_transjlc(request)?], &request.transjlc_bin, None),
        ConversionBackend::KicadCli => (
            run_kicad(request)?,
            &request.kicad_cli_bin,
            Some(kicad_drc_report_path(request)),
        ),
    };
    Ok(ConversionOutput {
        source_dir: request.input_dir.clone(),
        gerber_dir: request.output_dir.clone(),
        drc_report,
        input_hash: original?,
        steps,
        version: Some(probe_converter_version(executable)?),
        output_manifest: output_manifest(&request.output_dir)?,
    })
}

/// Evidence from the external commands, before parsing the resulting layers.
#[derive(Clone, Debug)]
pub struct ConversionOutput {
    /// Original input path, including the filename for a single board.
    pub source_dir: PathBuf,
    /// Destination searched for Gerber layers by the application.
    pub gerber_dir: PathBuf,
    /// Expected KiCad JSON report path, even if the tool failed to write a report.
    pub drc_report: Option<PathBuf>,
    /// Pre-conversion `hyperdrc-input-v1` fingerprint of names, sizes and bytes.
    /// This uses Rust's default hasher within a build. It provides neither a
    /// portable cryptographic digest nor a snapshot of concurrent changes.
    pub input_hash: String,
    /// Captured external tool steps that produced this conversion.
    pub steps: Vec<ConversionStepLog>,
    /// Version probe including nonzero status. Inspect the log before relying on its output.
    pub version: Option<ConversionStepLog>,
    /// Regular files found after the probe, sorted by name and including pre-existing files.
    pub output_manifest: Vec<ConversionManifestEntry>,
}

/// Captured evidence for one external conversion command.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ConversionStepLog {
    /// Human-readable operation label.
    pub operation: String,
    /// Program and arguments rendered for review. OS string conversion can be lossy.
    pub command: String,
    /// Process exit status as reported by the OS.
    pub status: String,
    /// First 4,096 stdout bytes decoded with replacement, plus a marker on overflow.
    pub stdout: String,
    /// First 4,096 stderr bytes decoded with replacement, plus a marker on overflow.
    pub stderr: String,
}

/// One file found at inventory time. The record does not attest to its producer.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ConversionManifestEntry {
    /// Path relative to the conversion output directory.
    pub path: String,
    /// File size in bytes.
    pub bytes: u64,
}

/// Run the single conversion and accept only normal exit with status zero.
fn run_transjlc(request: &ConversionRequest) -> Result<ConversionStepLog> {
    let (status, step) = run_conversion_command(
        transjlc_command(request),
        "TransJLC conversion",
        &request.transjlc_bin,
        "failed while waiting for TransJLC conversion to finish",
    )?;

    if !status.success() {
        return Err(anyhow!(
            "TransJLC conversion failed for {} with status {}",
            request.input_dir.display(),
            step.status
        ));
    }

    Ok(step)
}

/// Execute KiCad stages in order, stopping before later exports on failure.
fn run_kicad(request: &ConversionRequest) -> Result<Vec<ConversionStepLog>> {
    let mut steps = vec![
        run_kicad_cli_command(
            kicad_cli_gerber_command(request),
            request,
            "Gerber export",
            "failed while waiting for KiCad CLI Gerber export to finish",
        )?,
        run_kicad_cli_command(
            kicad_cli_drill_command(request),
            request,
            "drill export",
            "failed while waiting for KiCad CLI drill export to finish",
        )?,
        run_kicad_cli_command(
            kicad_cli_position_command(request),
            request,
            "position export",
            "failed while waiting for KiCad CLI position export to finish",
        )?,
        run_kicad_cli_command(
            kicad_cli_ipcd356_command(request),
            request,
            "IPC-D-356 export",
            "failed while waiting for KiCad CLI IPC-D-356 export to finish",
        )?,
        run_kicad_drc(request)?,
    ];
    if request.kicad_handoff_exports {
        for (operation, command) in kicad_cli_handoff_commands(request) {
            steps.push(run_kicad_cli_command(
                command,
                request,
                operation,
                "failed while waiting for KiCad CLI handoff export to finish",
            )?);
        }
    }
    if request.kicad_review_exports {
        steps.push(run_kicad_cli_command(
            kicad_cli_dxf_command(request),
            request,
            "DXF export",
            "failed while waiting for KiCad CLI DXF export to finish",
        )?);
        steps.push(run_kicad_cli_command(
            kicad_cli_svg_command(request),
            request,
            "SVG export",
            "failed while waiting for KiCad CLI SVG export to finish",
        )?);
        steps.push(run_kicad_cli_command(
            kicad_cli_pdf_command(request),
            request,
            "PDF export",
            "failed while waiting for KiCad CLI PDF export to finish",
        )?);
    }

    Ok(steps)
}

/// Record the version invocation even when the program rejects the flag.
fn probe_converter_version(executable: &Path) -> Result<ConversionStepLog> {
    let mut command = Command::new(executable);
    command.arg("--version");
    run_conversion_command(
        command,
        "version probe",
        executable,
        "failed while waiting for converter version probe to finish",
    )
    .map(|(_, step)| step)
}

/// Retain this many source bytes per stream before lossy UTF-8 decoding.
const DIAGNOSTIC_LIMIT: usize = 4096;

/// Keep the OS status for decisions and a rendered copy for evidence. Capture one
/// extra byte per stream to distinguish exact fit from truncated diagnostics.
fn run_conversion_command(
    mut command: Command,
    operation: &str,
    executable: &Path,
    wait_context: &'static str,
) -> Result<(ExitStatus, ConversionStepLog)> {
    let rendered_command = render_command(&command);
    configure_child_command(&mut command);
    command.stdout(Stdio::piped()).stderr(Stdio::piped());
    let child = command.spawn().with_context(|| {
        format!(
            "failed to run converter executable {}",
            executable.display()
        )
    })?;
    let output = ChildProcessGuard::new(child)
        .wait_with_output_limit(DIAGNOSTIC_LIMIT as u64 + 1)
        .with_context(|| wait_context)?;

    Ok((
        output.status,
        ConversionStepLog {
            operation: operation.to_string(),
            command: rendered_command,
            status: output.status.to_string(),
            stdout: bounded_output(&output.stdout),
            stderr: bounded_output(&output.stderr),
        },
    ))
}

/// Join the displayed program and arguments in execution order for report provenance.
fn render_command(command: &Command) -> String {
    std::iter::once(command.get_program())
        .chain(command.get_args())
        .map(|part| shellish_quote(&part.to_string_lossy()))
        .collect::<Vec<_>>()
        .join(" ")
}

/// Mark empty arguments and quote special characters for human inspection only.
fn shellish_quote(value: &str) -> String {
    if !value.is_empty()
        && value
            .chars()
            .all(|character| character.is_ascii_alphanumeric() || "-_./:=+".contains(character))
    {
        value.to_string()
    } else {
        format!("'{}'", value.replace('\'', "'\\''"))
    }
}

/// Decode a byte prefix with replacement and mark discarded data, even across a UTF-8 boundary.
fn bounded_output(bytes: &[u8]) -> String {
    let mut text =
        String::from_utf8_lossy(&bytes[..bytes.len().min(DIAGNOSTIC_LIMIT)]).into_owned();
    if bytes.len() > DIAGNOSTIC_LIMIT {
        text.push_str("\n[truncated]");
    }
    text
}

/// Feed sorted UTF-8 names, metadata sizes and complete file bytes into the v1 fingerprint.
fn input_hash(path: &Path) -> Result<String> {
    let entries = collect_existing_files(path)?;
    let mut hasher = DefaultHasher::new();
    for entry in entries {
        entry.relative.hash(&mut hasher);
        entry.bytes.hash(&mut hasher);
        let content = std::fs::read(&entry.absolute).with_context(|| {
            format!(
                "failed to read converter input {}",
                entry.absolute.display()
            )
        })?;
        content.hash(&mut hasher);
    }
    Ok(format!("hyperdrc-input-v1:{:016x}", hasher.finish()))
}

/// Project the destination inventory onto paths and lengths without reading file contents.
fn output_manifest(path: &Path) -> Result<Vec<ConversionManifestEntry>> {
    let files = collect_existing_files(path)?;
    Ok(files
        .into_iter()
        .map(|file| ConversionManifestEntry {
            path: file.relative,
            bytes: file.bytes,
        })
        .collect())
}

/// One observed file for input hashing or output inventory.
#[derive(Debug)]
struct FileEvidence {
    /// Read path as traversed, possibly relative to the working directory.
    absolute: PathBuf,
    /// UTF-8 inventory key, preserving symlink names.
    relative: String,
    /// Metadata length before the optional content read.
    bytes: u64,
}

/// Inventory regular files in lexical path order, following directory aliases.
/// Track only active ancestors so two distinct aliases keep both source names.
/// Directory depth consumes heap space. Reject inaccessible or cyclic branches
/// instead of silently omitting entries from the hash or manifest.
fn collect_existing_files(root: &Path) -> Result<Vec<FileEvidence>> {
    let mut files = Vec::new();
    let mut pending = vec![(root.to_path_buf(), 0)];
    let mut ancestors = Vec::new();
    while let Some((path, depth)) = pending.pop() {
        let metadata = std::fs::metadata(&path)
            .with_context(|| format!("failed to read metadata for {}", path.display()))?;
        if metadata.is_file() {
            files.push(FileEvidence {
                relative: relative_path(root, &path)?,
                absolute: path,
                bytes: metadata.len(),
            });
        } else if metadata.is_dir() {
            ancestors.truncate(depth);
            let canonical = path
                .canonicalize()
                .with_context(|| format!("failed to resolve {}", path.display()))?;
            if ancestors.contains(&canonical) {
                return Err(anyhow!("cyclic converter directory {}", path.display()));
            }
            ancestors.push(canonical);
            let entries = std::fs::read_dir(&path)
                .with_context(|| format!("failed to scan directory {}", path.display()))?;
            for entry in entries {
                let entry = entry
                    .with_context(|| format!("failed to scan directory {}", path.display()))?;
                pending.push((entry.path(), depth + 1));
            }
        } else {
            return Err(anyhow!("unsupported converter file {}", path.display()));
        }
    }
    files.sort_by(|left, right| left.relative.cmp(&right.relative));
    Ok(files)
}

/// Name directory members relative to the root. Keep the supplied path for
/// a single file, rejecting names that cannot round-trip through a string.
fn relative_path(root: &Path, path: &Path) -> Result<String> {
    path.strip_prefix(root)
        .ok()
        .filter(|relative| !relative.as_os_str().is_empty())
        .unwrap_or(path)
        .to_str()
        .map(str::to_owned)
        .with_context(|| format!("non-UTF-8 converter path {}", path.display()))
}

/// Build TransJLC flags including explicit ZIP intent and any supplied color artwork.
fn transjlc_command(request: &ConversionRequest) -> Command {
    let mut command = Command::new(&request.transjlc_bin);
    command
        .arg("--path")
        .arg(&request.input_dir)
        .arg("--output_path")
        .arg(&request.output_dir)
        .arg("--eda")
        .arg(request.source_eda.as_transjlc_arg())
        .arg("--zip")
        .arg(if request.zip { "true" } else { "false" })
        .arg("--zip_name")
        .arg(&request.zip_name);

    if let Some(path) = &request.top_color_image {
        command.arg("--top_color_image").arg(path);
    }
    if let Some(path) = &request.bottom_color_image {
        command.arg("--bottom_color_image").arg(path);
    }
    for arg in &request.extra_args {
        command.arg(arg);
    }

    command
}

/// Require a zero exit for each ordinary export, reporting the operation and input on failure.
fn run_kicad_cli_command(
    command: Command,
    request: &ConversionRequest,
    operation: &str,
    wait_context: &'static str,
) -> Result<ConversionStepLog> {
    let (status, step) =
        run_conversion_command(command, operation, &request.kicad_cli_bin, wait_context)?;

    if !status.success() {
        return Err(anyhow!(
            "KiCad CLI {operation} failed for {} with status {}",
            request.input_dir.display(),
            step.status
        ));
    }

    Ok(step)
}

/// KiCad can report findings via exit code 5. Only this invocation allows it.
/// Preserve the status for inspection even when the report still needs parsing.
fn run_kicad_drc(request: &ConversionRequest) -> Result<ConversionStepLog> {
    let (status, step) = run_conversion_command(
        kicad_cli_drc_command(request),
        "DRC report",
        &request.kicad_cli_bin,
        "failed while waiting for KiCad CLI DRC report to finish",
    )?;
    if !status.success() && status.code() != Some(5) {
        return Err(anyhow!(
            "KiCad CLI DRC report failed for {} with status {}",
            request.input_dir.display(),
            status
        ));
    }
    Ok(step)
}

/// Pass only Gerber-specific extra arguments before the KiCad board path.
fn kicad_cli_gerber_command(request: &ConversionRequest) -> Command {
    let mut command = Command::new(&request.kicad_cli_bin);
    command
        .arg("pcb")
        .arg("export")
        .arg("gerbers")
        .arg("--output")
        .arg(&request.output_dir);

    for arg in &request.extra_args {
        command.arg(arg);
    }

    command.arg(&request.input_dir);
    command
}

/// Request Excellon drills in the shared conversion directory.
fn kicad_cli_drill_command(request: &ConversionRequest) -> Command {
    let mut command = Command::new(&request.kicad_cli_bin);
    command
        .arg("pcb")
        .arg("export")
        .arg("drill")
        .arg("--output")
        .arg(&request.output_dir)
        .arg("--format")
        .arg("excellon");

    for arg in &request.kicad_drill_args {
        command.arg(arg);
    }

    command.arg(&request.input_dir);
    command
}

/// Request CSV component positions in millimetres at `positions.pos`.
fn kicad_cli_position_command(request: &ConversionRequest) -> Command {
    let mut command = Command::new(&request.kicad_cli_bin);
    command
        .arg("pcb")
        .arg("export")
        .arg("pos")
        .arg("--output")
        .arg(request.output_dir.join("positions.pos"))
        .arg("--format")
        .arg("csv")
        .arg("--units")
        .arg("mm");

    for arg in &request.kicad_pos_args {
        command.arg(arg);
    }

    command.arg(&request.input_dir);
    command
}

/// Direct the electrical test netlist to `ipc356.d356`.
fn kicad_cli_ipcd356_command(request: &ConversionRequest) -> Command {
    let mut command = Command::new(&request.kicad_cli_bin);
    command
        .arg("pcb")
        .arg("export")
        .arg("ipcd356")
        .arg("--output")
        .arg(request.output_dir.join("ipc356.d356"));

    for arg in &request.kicad_ipcd356_args {
        command.arg(arg);
    }

    command.arg(&request.input_dir);
    command
}

/// Request a JSON DRC report in millimetres with all severities.
fn kicad_cli_drc_command(request: &ConversionRequest) -> Command {
    let mut command = Command::new(&request.kicad_cli_bin);
    command
        .arg("pcb")
        .arg("drc")
        .arg("--output")
        .arg(kicad_drc_report_path(request))
        .arg("--format")
        .arg("json")
        .arg("--units")
        .arg("mm")
        .arg("--severity-all");

    for arg in &request.kicad_drc_args {
        command.arg(arg);
    }

    command.arg(&request.input_dir);
    command
}

/// Share the expected JSON location between command construction and report discovery.
fn kicad_drc_report_path(request: &ConversionRequest) -> PathBuf {
    request.output_dir.join(crate::io::KICAD_DRC_REPORT)
}

/// Request the fabrication drawing at `fab_drawing.dxf`.
fn kicad_cli_dxf_command(request: &ConversionRequest) -> Command {
    let mut command = Command::new(&request.kicad_cli_bin);
    command
        .arg("pcb")
        .arg("export")
        .arg("dxf")
        .arg("--output")
        .arg(request.output_dir.join("fab_drawing.dxf"));

    for arg in &request.kicad_dxf_args {
        command.arg(arg);
    }

    command.arg(&request.input_dir);
    command
}

/// Request one assembly SVG before applying the caller’s drawing options.
fn kicad_cli_svg_command(request: &ConversionRequest) -> Command {
    let mut command = Command::new(&request.kicad_cli_bin);
    command
        .arg("pcb")
        .arg("export")
        .arg("svg")
        .arg("--output")
        .arg(request.output_dir.join("assembly_drawing.svg"))
        .arg("--mode-single");

    for arg in &request.kicad_svg_args {
        command.arg(arg);
    }

    command.arg(&request.input_dir);
    command
}

/// Request one fabrication PDF before applying the caller’s drawing options.
fn kicad_cli_pdf_command(request: &ConversionRequest) -> Command {
    let mut command = Command::new(&request.kicad_cli_bin);
    command
        .arg("pcb")
        .arg("export")
        .arg("pdf")
        .arg("--output")
        .arg(request.output_dir.join("fab_drawing.pdf"))
        .arg("--mode-single");

    for arg in &request.kicad_pdf_args {
        command.arg(arg);
    }

    command.arg(&request.input_dir);
    command
}

/// Pair manufacturing, mechanical and statistics exports with their evidence labels.
fn kicad_cli_handoff_commands(request: &ConversionRequest) -> Vec<(&'static str, Command)> {
    vec![
        (
            "IPC-2581 export",
            kicad_cli_export_command(request, "ipc2581", "ipc2581.xml", &[]),
        ),
        (
            "ODB++ export",
            kicad_cli_export_command(request, "odb", "odb_output.zip", &[]),
        ),
        (
            "STEP export",
            kicad_cli_export_command(request, "step", "board.step", &[]),
        ),
        (
            "GLB export",
            kicad_cli_export_command(request, "glb", "board.glb", &[]),
        ),
        (
            "PLY export",
            kicad_cli_export_command(request, "ply", "board.ply", &[]),
        ),
        (
            "statistics export",
            kicad_cli_export_command(request, "stats", "statistics.json", &["--format", "json"]),
        ),
    ]
}

/// Build one handoff command with a fixed filename and the board as its last argument.
fn kicad_cli_export_command(
    request: &ConversionRequest,
    export: &str,
    output_name: &str,
    extra_args: &[&str],
) -> Command {
    let mut command = Command::new(&request.kicad_cli_bin);
    command
        .arg("pcb")
        .arg("export")
        .arg(export)
        .arg("--output")
        .arg(request.output_dir.join(output_name));

    for arg in extra_args {
        command.arg(arg);
    }

    command.arg(&request.input_dir);
    command
}

/// Append `conversion-<index>` for the zero-based CLI input position without touching disk.
pub fn default_conversion_output_dir(base: &Path, index: usize) -> PathBuf {
    base.join(format!("conversion-{index}"))
}

/// Check argument routing, converter status, inventories and retained diagnostics.
#[cfg(test)]
mod tests {
    use std::path::PathBuf;
    use std::process;

    use super::{ConversionOutput, ConversionRequest, default_conversion_output_dir};
    use crate::cli::{ConversionBackend, SourceEda};

    /// Keep per-input directories under the supplied base with the original index.
    #[test]
    fn default_conversion_output_dir_is_stable_and_separate_per_input() {
        assert_eq!(
            default_conversion_output_dir(&PathBuf::from("out"), 2),
            PathBuf::from("out/conversion-2")
        );
    }

    /// Keep input, layer, report and source evidence paths independent.
    #[test]
    fn conversion_output_points_at_generated_gerber_directory() {
        let output = ConversionOutput {
            source_dir: PathBuf::from("source"),
            gerber_dir: PathBuf::from("converted"),
            drc_report: Some(PathBuf::from("converted/kicad_drc.json")),
            input_hash: "hyperdrc-input-v1:test".to_string(),
            steps: Vec::new(),
            version: None,
            output_manifest: Vec::new(),
        };

        assert_eq!(output.source_dir, PathBuf::from("source"));
        assert_eq!(output.gerber_dir, PathBuf::from("converted"));
        assert_eq!(
            output.drc_report,
            Some(PathBuf::from("converted/kicad_drc.json"))
        );
        assert_eq!(output.input_hash, "hyperdrc-input-v1:test");
    }

    /// Check stable traversal of a nested input and lexical ordering of the output inventory.
    #[test]
    fn converter_provenance_hashes_inputs_and_manifests_outputs() {
        let dir = tempfile::tempdir().unwrap();
        let temp_input = dir.path().join("input");
        let temp_output = dir.path().join("output");
        std::fs::create_dir_all(temp_input.join("nested")).unwrap();
        std::fs::create_dir_all(&temp_output).unwrap();
        std::fs::write(temp_input.join("board.kicad_pcb"), "(kicad_pcb)").unwrap();
        std::fs::write(temp_input.join("nested/readme.txt"), "handoff").unwrap();
        std::fs::write(temp_output.join("top.gbr"), "G04 top*").unwrap();
        std::fs::write(temp_output.join("drill.drl"), "M48").unwrap();

        let first_hash = super::input_hash(&temp_input).unwrap();
        let second_hash = super::input_hash(&temp_input).unwrap();
        let manifest = super::output_manifest(&temp_output).unwrap();

        assert!(first_hash.starts_with("hyperdrc-input-v1:"));
        assert_eq!(first_hash, second_hash);
        assert_eq!(manifest.len(), 2);
        assert_eq!(manifest[0].path, "drill.drl");
        assert_eq!(manifest[0].bytes, 3);
        assert_eq!(manifest[1].path, "top.gbr");
    }

    /// Retain TransJLC source dialect and ZIP intent in one request.
    #[test]
    fn transjlc_request_keeps_backend_specific_options_together() {
        let request = ConversionRequest {
            backend: ConversionBackend::Transjlc,
            input_dir: PathBuf::from("in"),
            output_dir: PathBuf::from("out"),
            source_eda: SourceEda::Kicad,
            zip: true,
            zip_name: "board".to_string(),
            top_color_image: Some(PathBuf::from("top.png")),
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("TransJLC"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: vec!["--foo".to_string(), "--bar=baz".to_string()],
            kicad_drill_args: Vec::new(),
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        assert_eq!(request.source_eda.as_transjlc_arg(), "kicad");
        assert!(request.zip);
    }

    /// Preserve both separate flags and arguments with embedded equals signs.
    #[test]
    fn transjlc_command_includes_extra_backend_args() {
        let request = ConversionRequest {
            backend: ConversionBackend::Transjlc,
            input_dir: PathBuf::from("in"),
            output_dir: PathBuf::from("out"),
            source_eda: SourceEda::Kicad,
            zip: false,
            zip_name: "board".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("transjlc"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: vec!["--foo".to_string(), "--bar=baz".to_string()],
            kicad_drill_args: Vec::new(),
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        let command = super::transjlc_command(&request);

        let rendered = format!("{:?}", command);
        assert!(rendered.contains("--foo"));
        assert!(rendered.contains("--bar=baz"));
    }

    /// Send artwork for each supplied face to its corresponding flag.
    #[test]
    fn transjlc_command_includes_color_images_when_supplied() {
        let request = ConversionRequest {
            backend: ConversionBackend::Transjlc,
            input_dir: PathBuf::from("in"),
            output_dir: PathBuf::from("out"),
            source_eda: SourceEda::Kicad,
            zip: false,
            zip_name: "board".to_string(),
            top_color_image: Some(PathBuf::from("top-art.png")),
            bottom_color_image: Some(PathBuf::from("bottom-art.png")),
            transjlc_bin: PathBuf::from("transjlc"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: Vec::new(),
            kicad_drill_args: Vec::new(),
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        let command = super::transjlc_command(&request);
        let rendered = format!("{:?}", command);

        assert!(rendered.contains("--top_color_image"));
        assert!(rendered.contains("top-art.png"));
        assert!(rendered.contains("--bottom_color_image"));
        assert!(rendered.contains("bottom-art.png"));
    }

    /// Forward layer selection to the Gerber exporter and include the board path.
    #[test]
    fn kicad_cli_command_exports_gerbers_to_output_dir() {
        let request = ConversionRequest {
            backend: ConversionBackend::KicadCli,
            input_dir: PathBuf::from("board.kicad_pcb"),
            output_dir: PathBuf::from("gerbers"),
            source_eda: SourceEda::Kicad,
            zip: false,
            zip_name: "Gerber".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("TransJLC"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: vec!["--layers".to_string(), "F.Cu,B.Cu".to_string()],
            kicad_drill_args: vec!["--generate-map".to_string()],
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        let command = super::kicad_cli_gerber_command(&request);
        let rendered = format!("{:?}", command);

        assert!(rendered.contains("kicad-cli"));
        assert!(rendered.contains("pcb"));
        assert!(rendered.contains("export"));
        assert!(rendered.contains("gerbers"));
        assert!(rendered.contains("--output"));
        assert!(rendered.contains("gerbers"));
        assert!(rendered.contains("--layers"));
        assert!(rendered.contains("F.Cu,B.Cu"));
        assert!(rendered.contains("board.kicad_pcb"));
    }

    /// Combine Excellon defaults with caller-requested map generation.
    #[test]
    fn kicad_cli_drill_command_exports_excellon_to_output_dir() {
        let request = ConversionRequest {
            backend: ConversionBackend::KicadCli,
            input_dir: PathBuf::from("board.kicad_pcb"),
            output_dir: PathBuf::from("drills"),
            source_eda: SourceEda::Kicad,
            zip: false,
            zip_name: "Gerber".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("TransJLC"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: Vec::new(),
            kicad_drill_args: vec!["--generate-map".to_string()],
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        let command = super::kicad_cli_drill_command(&request);
        let rendered = format!("{:?}", command);

        assert!(rendered.contains("pcb"));
        assert!(rendered.contains("export"));
        assert!(rendered.contains("drill"));
        assert!(rendered.contains("--output"));
        assert!(rendered.contains("drills"));
        assert!(rendered.contains("--format"));
        assert!(rendered.contains("excellon"));
        assert!(rendered.contains("--generate-map"));
        assert!(rendered.contains("board.kicad_pcb"));
    }

    /// Combine CSV and millimetre defaults with the selected mounting side.
    #[test]
    fn kicad_cli_position_command_exports_csv_centroid_to_output_dir() {
        let request = ConversionRequest {
            backend: ConversionBackend::KicadCli,
            input_dir: PathBuf::from("board.kicad_pcb"),
            output_dir: PathBuf::from("converted"),
            source_eda: SourceEda::Kicad,
            zip: false,
            zip_name: "Gerber".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("TransJLC"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: Vec::new(),
            kicad_drill_args: Vec::new(),
            kicad_pos_args: vec!["--side".to_string(), "front".to_string()],
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        let command = super::kicad_cli_position_command(&request);
        let rendered = format!("{:?}", command);

        assert!(rendered.contains("pcb"));
        assert!(rendered.contains("export"));
        assert!(rendered.contains("pos"));
        assert!(rendered.contains("--output"));
        assert!(rendered.contains("positions.pos"));
        assert!(rendered.contains("--format"));
        assert!(rendered.contains("csv"));
        assert!(rendered.contains("--units"));
        assert!(rendered.contains("mm"));
        assert!(rendered.contains("--side"));
        assert!(rendered.contains("front"));
        assert!(rendered.contains("board.kicad_pcb"));
    }

    /// Send custom options to the electrical test export.
    #[test]
    fn kicad_cli_ipcd356_command_exports_test_netlist_to_output_dir() {
        let request = ConversionRequest {
            backend: ConversionBackend::KicadCli,
            input_dir: PathBuf::from("board.kicad_pcb"),
            output_dir: PathBuf::from("converted"),
            source_eda: SourceEda::Kicad,
            zip: false,
            zip_name: "Gerber".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("TransJLC"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: Vec::new(),
            kicad_drill_args: Vec::new(),
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: vec!["--custom-flag".to_string()],
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        let command = super::kicad_cli_ipcd356_command(&request);
        let rendered = format!("{:?}", command);

        assert!(rendered.contains("pcb"));
        assert!(rendered.contains("export"));
        assert!(rendered.contains("ipcd356"));
        assert!(rendered.contains("--output"));
        assert!(rendered.contains("ipc356.d356"));
        assert!(rendered.contains("--custom-flag"));
        assert!(rendered.contains("board.kicad_pcb"));
    }

    /// Preserve all severities and caller-requested schematic parity.
    #[test]
    fn kicad_cli_drc_command_exports_json_report_to_output_dir() {
        let request = ConversionRequest {
            backend: ConversionBackend::KicadCli,
            input_dir: PathBuf::from("board.kicad_pcb"),
            output_dir: PathBuf::from("converted"),
            source_eda: SourceEda::Kicad,
            zip: false,
            zip_name: "Gerber".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("TransJLC"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: Vec::new(),
            kicad_drill_args: Vec::new(),
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: vec!["--schematic-parity".to_string()],
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        let command = super::kicad_cli_drc_command(&request);
        let rendered = format!("{command:?}");

        assert!(rendered.contains("pcb"));
        assert!(rendered.contains("drc"));
        assert!(rendered.contains("kicad_drc.json"));
        assert!(rendered.contains("--format"));
        assert!(rendered.contains("json"));
        assert!(rendered.contains("--units"));
        assert!(rendered.contains("mm"));
        assert!(rendered.contains("--severity-all"));
        assert!(rendered.contains("--schematic-parity"));
        assert!(rendered.contains("board.kicad_pcb"));
    }

    /// Keep per-format review options and expected drawing filenames.
    #[test]
    fn kicad_cli_review_commands_export_named_drawing_sidecars() {
        let request = ConversionRequest {
            backend: ConversionBackend::KicadCli,
            input_dir: PathBuf::from("board.kicad_pcb"),
            output_dir: PathBuf::from("converted"),
            source_eda: SourceEda::Kicad,
            zip: false,
            zip_name: "Gerber".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("TransJLC"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: Vec::new(),
            kicad_drill_args: Vec::new(),
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: true,
            kicad_dxf_args: vec!["--layers".to_string(), "Edge.Cuts".to_string()],
            kicad_svg_args: vec!["--black-and-white".to_string()],
            kicad_pdf_args: vec!["--include-border-title".to_string()],
        };

        let dxf = format!("{:?}", super::kicad_cli_dxf_command(&request));
        assert!(dxf.contains("dxf"));
        assert!(dxf.contains("fab_drawing.dxf"));
        assert!(dxf.contains("--layers"));
        assert!(dxf.contains("Edge.Cuts"));

        let svg = format!("{:?}", super::kicad_cli_svg_command(&request));
        assert!(svg.contains("svg"));
        assert!(svg.contains("assembly_drawing.svg"));
        assert!(svg.contains("--mode-single"));
        assert!(svg.contains("--black-and-white"));

        let pdf = format!("{:?}", super::kicad_cli_pdf_command(&request));
        assert!(pdf.contains("pdf"));
        assert!(pdf.contains("fab_drawing.pdf"));
        assert!(pdf.contains("--mode-single"));
        assert!(pdf.contains("--include-border-title"));
    }

    /// Check all six handoff subcommands and output filenames, including statistics format.
    #[test]
    fn kicad_cli_handoff_commands_export_package_and_mechanical_files() {
        let request = ConversionRequest {
            backend: ConversionBackend::KicadCli,
            input_dir: PathBuf::from("board.kicad_pcb"),
            output_dir: PathBuf::from("converted"),
            source_eda: SourceEda::Kicad,
            zip: false,
            zip_name: "Gerber".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("TransJLC"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: Vec::new(),
            kicad_drill_args: Vec::new(),
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: true,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        let rendered = super::kicad_cli_handoff_commands(&request)
            .into_iter()
            .map(|(_, command)| format!("{command:?}"))
            .collect::<Vec<_>>()
            .join("\n");

        assert!(rendered.contains("ipc2581"));
        assert!(rendered.contains("ipc2581.xml"));
        assert!(rendered.contains("odb"));
        assert!(rendered.contains("odb_output.zip"));
        assert!(rendered.contains("step"));
        assert!(rendered.contains("board.step"));
        assert!(rendered.contains("glb"));
        assert!(rendered.contains("board.glb"));
        assert!(rendered.contains("ply"));
        assert!(rendered.contains("board.ply"));
        assert!(rendered.contains("stats"));
        assert!(rendered.contains("statistics.json"));
        assert!(rendered.contains("--format"));
        assert!(rendered.contains("json"));
    }

    /// Use a successful no-op to verify TransJLC logs without requiring generated files.
    #[test]
    fn convert_executes_successful_converter_and_returns_output_paths() {
        let dir = tempfile::tempdir().unwrap();
        let temp_input = dir.path().join("input");
        let temp_output = dir.path().join("output");
        std::fs::create_dir_all(&temp_input).unwrap();

        let request = ConversionRequest {
            backend: ConversionBackend::Transjlc,
            input_dir: temp_input.clone(),
            output_dir: temp_output.clone(),
            source_eda: SourceEda::Kicad,
            zip: true,
            zip_name: "bundle".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("/bin/true"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: vec!["--noop".to_string()],
            kicad_drill_args: Vec::new(),
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        let converted = super::convert(&request).unwrap();

        assert_eq!(converted.source_dir, temp_input);
        assert_eq!(converted.gerber_dir, temp_output);
        assert!(temp_output.exists());
        assert!(converted.input_hash.starts_with("hyperdrc-input-v1:"));
        assert_eq!(
            converted
                .version
                .as_ref()
                .map(|step| step.operation.as_str()),
            Some("version probe")
        );
        assert_eq!(converted.steps.len(), 1);
        assert_eq!(converted.steps[0].operation, "TransJLC conversion");
        assert!(converted.steps[0].command.contains("/bin/true"));
    }

    /// Use a successful no-op to check the five default KiCad stages and probe.
    #[test]
    fn convert_executes_successful_kicad_cli_converter_and_returns_output_paths() {
        let dir = tempfile::tempdir().unwrap();
        let temp_input = dir.path().join("input.kicad_pcb");
        let temp_output = dir.path().join("output");
        std::fs::write(&temp_input, "(kicad_pcb)").unwrap();

        let request = ConversionRequest {
            backend: ConversionBackend::KicadCli,
            input_dir: temp_input.clone(),
            output_dir: temp_output.clone(),
            source_eda: SourceEda::Kicad,
            zip: false,
            zip_name: "Gerber".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("TransJLC"),
            kicad_cli_bin: PathBuf::from("/bin/true"),
            extra_args: vec!["--noop".to_string()],
            kicad_drill_args: Vec::new(),
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        let converted = super::convert(&request).unwrap();

        assert_eq!(converted.source_dir, temp_input);
        assert_eq!(converted.gerber_dir, temp_output);
        assert!(converted.gerber_dir.exists());
        assert!(converted.input_hash.starts_with("hyperdrc-input-v1:"));
        assert_eq!(
            converted
                .version
                .as_ref()
                .map(|step| step.operation.as_str()),
            Some("version probe")
        );
        assert_eq!(converted.steps.len(), 5);
        assert!(converted.steps[0].command.contains("pcb export gerbers"));
    }

    /// Keep operation and input context when the converter rejects the request.
    #[test]
    fn convert_reports_command_failure_as_contextual_error() {
        let dir = tempfile::tempdir().unwrap();
        let request = ConversionRequest {
            backend: ConversionBackend::Transjlc,
            input_dir: dir.path().join("input"),
            output_dir: dir.path().join("out"),
            source_eda: SourceEda::Auto,
            zip: false,
            zip_name: "Gerber".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("/bin/false"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: Vec::new(),
            kicad_drill_args: Vec::new(),
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        let error = super::convert(&request)
            .expect_err("conversion should fail when command returns non-zero");
        let message = format!("{}", error);

        assert!(message.contains("TransJLC conversion failed"));
        assert!(message.contains("input"));
    }

    /// Distinguish failure to spawn the named executable from a nonzero exit.
    #[test]
    fn convert_reports_missing_converter_binary() {
        let dir = tempfile::tempdir().unwrap();
        let request = ConversionRequest {
            backend: ConversionBackend::Transjlc,
            input_dir: dir.path().join("input"),
            output_dir: dir.path().join("out"),
            source_eda: SourceEda::Auto,
            zip: false,
            zip_name: "Gerber".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("/does-not-exist"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: Vec::new(),
            kicad_drill_args: Vec::new(),
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        let error = super::convert(&request)
            .expect_err("missing converter should return an execution error");
        let message = format!("{}", error);

        assert!(message.contains("failed to run converter executable"));
        assert!(message.contains("/does-not-exist"));
    }

    /// Reject a destination occupied by a file before starting the tool.
    #[test]
    fn convert_reports_directory_creation_failure() {
        let dir = tempfile::tempdir().unwrap();
        let temp_input = dir.path().join("input");
        let temp_output_file = dir.path().join("occupied.txt");
        std::fs::create_dir_all(&temp_input).unwrap();
        std::fs::write(&temp_output_file, "file-path-conflict").unwrap();

        let request = ConversionRequest {
            backend: ConversionBackend::Transjlc,
            input_dir: temp_input.clone(),
            output_dir: temp_output_file,
            source_eda: SourceEda::Kicad,
            zip: true,
            zip_name: "bundle".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: PathBuf::from("/bin/true"),
            kicad_cli_bin: PathBuf::from("kicad-cli"),
            extra_args: Vec::new(),
            kicad_drill_args: Vec::new(),
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        };

        let error =
            super::convert(&request).expect_err("directory creation must fail for file path");
        let message = format!("{error}");

        assert!(message.contains("failed to create"));
    }

    /// Write a short Unix shell fixture in a fresh directory. The writer exits
    /// before the caller launches either backend, even during parallel tests.
    #[cfg(unix)]
    fn scripted_request(dir: &std::path::Path, script: &str) -> ConversionRequest {
        use std::os::unix::fs::PermissionsExt;
        let executable = dir.join("test-converter");
        // Only a child opens the executable for writing. A concurrent fork in
        // this test binary could otherwise inherit the writer until exec and
        // make the next probe fail with ETXTBSY, even after our file closed.
        let status = process::Command::new("/bin/sh")
            .args(["-c", r#"printf '%s\n' "$1" > "$2""#, "sh"])
            .arg(format!("#!/bin/sh\n{script}"))
            .arg(&executable)
            .status()
            .unwrap();
        assert!(
            status.success(),
            "writing converter fixture failed: {status}"
        );
        std::fs::set_permissions(&executable, std::fs::Permissions::from_mode(0o700)).unwrap();
        std::fs::write(dir.join("input"), "original").unwrap();
        ConversionRequest {
            backend: ConversionBackend::KicadCli,
            input_dir: dir.join("input"),
            output_dir: dir.join("output"),
            source_eda: SourceEda::Kicad,
            zip: false,
            zip_name: "Gerber".to_string(),
            top_color_image: None,
            bottom_color_image: None,
            transjlc_bin: executable.clone(),
            kicad_cli_bin: executable,
            extra_args: Vec::new(),
            kicad_drill_args: Vec::new(),
            kicad_pos_args: Vec::new(),
            kicad_ipcd356_args: Vec::new(),
            kicad_drc_args: Vec::new(),
            kicad_handoff_exports: false,
            kicad_review_exports: false,
            kicad_dxf_args: Vec::new(),
            kicad_svg_args: Vec::new(),
            kicad_pdf_args: Vec::new(),
        }
    }

    /// Another thread may fork between fixture creation and the version probe.
    /// Launch each script immediately and check its own literal arguments and output.
    #[cfg(unix)]
    #[test]
    fn parallel_converter_versions_are_isolated() {
        std::thread::scope(|scope| {
            for index in 0..8 {
                scope.spawn(move || {
                    let dir = tempfile::Builder::new()
                        .prefix("converter '$ ")
                        .tempdir()
                        .unwrap();
                    let script = format!(r#"printf '%s' "fixture {index} $1""#);
                    let request = scripted_request(dir.path(), &script);
                    let step = super::probe_converter_version(&request.kicad_cli_bin).unwrap();
                    assert_eq!(step.stdout, format!("fixture {index} --version"));
                });
            }
        });
    }

    /// A conversion can be the only source of a production table or
    /// diagnostic. Include its origin, fingerprint and rendered commands
    /// on every converted sidecar, including a DRC report read exactly once.
    #[cfg(unix)]
    #[test]
    fn kicad_evidence_converted_inputs() {
        use clap::Parser;
        let dir = tempfile::tempdir().unwrap();
        let request = scripted_request(
            dir.path(),
            r#"
if [ "$2" = drc ]; then
    printf '%s' '{"violations":[{"description":"probe","type":"fixture"}]}' > "$4"
    printf '%s' '{"tracks":1}' > "$(dirname "$4")/statistics.json"
    printf '%s' 'notes' > "$(dirname "$4")/readme.txt"
fi"#,
        );
        let mut cli = crate::cli::Cli::parse_from([
            "hyperdrc",
            "--converter",
            "kicad-cli",
            "--check",
            "file-manifest-readiness",
            "--allow-findings",
        ]);
        cli.conversion_inputs = vec![request.input_dir.clone()];
        cli.kicad_cli_bin = request.kicad_cli_bin;
        cli.conversion_output_dir = request.output_dir;
        let report = crate::app::run(cli).unwrap().report;
        assert_eq!(
            report.parts().inputs.len(),
            3,
            "{:?}",
            report.parts().inputs
        );
        for input in &report.parts().inputs {
            assert_eq!(input.adapter, crate::io::IoAdapter::Conversion);
            assert_eq!(input.origin.as_deref(), request.input_dir.to_str());
            assert_eq!(
                input.source_hash.as_ref(),
                Some(&super::input_hash(&request.input_dir).unwrap())
            );
            assert_eq!(input.transformation_history.len(), 6);
            assert!(input.transformation_history[0].contains("--version"));
            assert!(input.transformation_history[5].contains("kicad_drc.json"));
        }
        assert_eq!(
            report
                .parts()
                .diagnostics
                .iter()
                .filter(|row| row.code == "kicad-drc::fixture")
                .count(),
            1
        );
    }

    /// Only the KiCad DRC invocation admits code 5. A shared final digit is insufficient.
    #[cfg(unix)]
    #[test]
    fn converter_drc_requires_exact_status() {
        use std::os::unix::process::ExitStatusExt;
        for code in [0, 5, 15, 25, 55, 255] {
            let dir = tempfile::tempdir().unwrap();
            let request = scripted_request(
                dir.path(),
                &format!(r#"if [ "$2" = drc ]; then exit {code}; fi"#),
            );
            let result = super::convert(&request);
            if code == 0 || code == 5 {
                let output = result.unwrap();
                assert_eq!(output.steps.len(), 5);
                assert_eq!(output.steps[4].operation, "DRC report");
                assert_eq!(
                    output.steps[4].status,
                    std::process::ExitStatus::from_raw(code << 8).to_string()
                );
            } else {
                let error = result.unwrap_err().to_string();
                assert!(
                    error.contains("DRC report") && error.contains(&code.to_string()),
                    "{error}"
                );
            }
        }
    }

    /// Ordinary exports reject code 5 and signal death.
    #[cfg(unix)]
    #[test]
    fn converter_export_must_exit_successfully() {
        for script in ["exit 5", "kill -TERM $$"] {
            let dir = tempfile::tempdir().unwrap();
            let mut request = scripted_request(dir.path(), script);
            for backend in [ConversionBackend::Transjlc, ConversionBackend::KicadCli] {
                request.backend = backend;
                let error = super::convert(&request).unwrap_err().to_string();
                assert!(
                    error.contains("failed") && error.contains("status"),
                    "{error}"
                );
            }
        }
    }

    /// Keep the original source identity even if the converter rewrites that file.
    #[cfg(unix)]
    #[test]
    fn converter_hash_precedes_external_edits() {
        for backend in [ConversionBackend::Transjlc, ConversionBackend::KicadCli] {
            let dir = tempfile::tempdir().unwrap();
            let mut request =
                scripted_request(dir.path(), r#"printf changed > "$(dirname "$0")/input""#);
            request.backend = backend;
            let original = super::input_hash(&request.input_dir).unwrap();
            let output = super::convert(&request).unwrap();
            assert_ne!(original, super::input_hash(&request.input_dir).unwrap());
            assert_eq!(output.input_hash, original);
        }
    }

    /// A successful process must not turn a missing source into a valid empty tree.
    #[cfg(unix)]
    #[test]
    fn converter_missing_source_is_not_an_empty_directory() {
        let dir = tempfile::tempdir().unwrap();
        let request = scripted_request(dir.path(), "exit 0");
        std::fs::remove_file(&request.input_dir).unwrap();
        assert!(super::convert(&request).is_err());
        std::fs::create_dir(&request.input_dir).unwrap();
        assert_eq!(
            super::convert(&request).unwrap().input_hash,
            super::input_hash(&request.input_dir).unwrap()
        );
    }

    /// Follow ordinary aliases under their own names and reject incomplete inventories.
    #[cfg(unix)]
    #[test]
    fn converter_inventory_rejects_broken_links_and_cycles() {
        use std::os::unix::fs::symlink;
        let dir = tempfile::tempdir().unwrap();
        let alias = dir.path().join("alias");
        symlink("board", &alias).unwrap();
        assert!(super::input_hash(dir.path()).is_err());
        assert!(super::output_manifest(dir.path()).is_err());
        std::fs::write(dir.path().join("board"), b"abc").unwrap();
        let files = super::output_manifest(dir.path()).unwrap();
        assert_eq!(files.len(), 2);
        assert_eq!(files[0].path, "alias");
        assert_eq!(files[1].path, "board");
        symlink(".", dir.path().join("cycle")).unwrap();
        assert!(super::input_hash(dir.path()).is_err());
        assert!(super::output_manifest(dir.path()).is_err());
    }

    /// Keep argument boundaries in diagnostic text, including empty arguments and quotes.
    #[test]
    fn converter_log_keeps_empty_arguments() {
        let mut command = process::Command::new("tool");
        command.args(["", "a b", "c'd"]);
        assert_eq!(super::render_command(&command), r#"tool '' 'a b' 'c'\''d'"#);
    }

    /// Drain more than a pipe buffer from both streams and retain exactly the diagnostic prefix.
    #[cfg(unix)]
    #[test]
    fn converter_drains_both_streams() {
        let dir = tempfile::tempdir().unwrap();
        let request = scripted_request(
            dir.path(),
            r#"
            if [ "$1" = --version ]; then printf version; exit 9; fi
            head -c 262144 /dev/zero >&2
            head -c 262144 /dev/zero
        "#,
        );
        let output = super::convert(&request).unwrap();
        let expected = "\0".repeat(4096) + "\n[truncated]";
        for step in output.steps {
            assert_eq!(step.stdout, expected);
            assert_eq!(step.stderr, expected);
        }
        let probe = output.version.unwrap();
        assert_eq!(probe.stdout, "version");
        assert!(probe.status.contains('9'));
        assert_eq!(super::bounded_output(&[b'x'; 4096]), "x".repeat(4096));
    }

    /// A lossy path or a special file cannot provide the promised regular file evidence.
    #[cfg(unix)]
    #[test]
    fn converter_inventory_rejects_unrepresentable_entries() {
        use std::os::unix::{ffi::OsStrExt, net::UnixListener};
        let dir = tempfile::tempdir().unwrap();
        let file = dir
            .path()
            .join(std::ffi::OsStr::from_bytes(b"invalid-\xff"));
        std::fs::write(&file, b"file").unwrap();
        assert!(super::input_hash(dir.path()).is_err());
        assert!(super::output_manifest(dir.path()).is_err());
        std::fs::remove_file(file).unwrap();
        let _socket = UnixListener::bind(dir.path().join("socket")).unwrap();
        assert!(super::input_hash(dir.path()).is_err());
        assert!(super::output_manifest(dir.path()).is_err());
    }

    /// Execute all optional stages and check ordering and per-command argument isolation.
    #[cfg(unix)]
    #[test]
    fn converter_optional_exports_keep_argument_boundaries() {
        let dir = tempfile::tempdir().unwrap();
        let mut request = scripted_request(dir.path(), r#"printf '%s\n' "$@""#);
        request.kicad_handoff_exports = true;
        request.kicad_review_exports = true;
        request.extra_args = vec!["gerber only".into()];
        request.kicad_pdf_args = vec!["pdf only".into()];
        let output = super::convert(&request).unwrap();
        let expected = [
            "Gerber export",
            "drill export",
            "position export",
            "IPC-D-356 export",
            "DRC report",
            "IPC-2581 export",
            "ODB++ export",
            "STEP export",
            "GLB export",
            "PLY export",
            "statistics export",
            "DXF export",
            "SVG export",
            "PDF export",
        ];
        assert_eq!(output.steps.len(), expected.len());
        for (step, label) in output.steps.iter().zip(expected) {
            assert_eq!(step.operation, label);
            assert_eq!(
                step.stdout.lines().any(|s| s == "gerber only"),
                label == "Gerber export"
            );
            assert_eq!(
                step.stdout.lines().any(|s| s == "pdf only"),
                label == "PDF export"
            );
            assert_eq!(step.stdout.lines().last(), request.input_dir.to_str());
        }
    }
}
