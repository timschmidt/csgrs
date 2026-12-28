//! Project-oriented command-line workflows over retained HyperCircuit documents.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};

use hypercircuit::{
    AssemblyOutputs, Ed25519ReleaseSigner, KiCadExportOptions, ManufacturingReleaseBundle,
    ManufacturingReleaseDifference, ManufacturingReleaseOptions, PcbSvgOptions,
    ProjectDesignProvider, ProjectManifest, ProjectProviderKind, ReleaseOptions, SemanticDocument,
};

/// Manifest filename sought in each ancestor of the process working directory.
const PROJECT_MANIFEST_NAME: &str = "hypercircuit.toml";

/// Validated semantic design paired with the reporting options derived from its source.
struct LoadedDesign {
    /// Directly decoded or provider-emitted design.
    document: SemanticDocument,
    /// Reporting options, including materials resolved from a project manifest.
    release_options: ReleaseOptions,
}

/// Command syntax, project discovery and release exit-status conventions shown to operators.
const USAGE: &str = "\
hypercircuit — validate and release retained circuit projects

USAGE:
    hypercircuit check [design.json | design-name]
    hypercircuit snapshot [design.json | design-name] [--out snapshot.json]
    hypercircuit bom [design.json | design-name] [--out bom.csv]
    hypercircuit export-kicad <design.json | design-name> <board.kicad_pcb>
    hypercircuit export-svg <design.json | design-name> <board.svg>
    hypercircuit release build <design.json | design-name> <output-directory-or-zip>
    hypercircuit release verify <release-directory-or-zip>
    hypercircuit release compare <release-a> <release-b>
    hypercircuit release inspect <release-directory-or-zip>
    hypercircuit release sign <release-directory-or-zip> --key-id <id> --seed-file <hex-file>
    hypercircuit --help
    hypercircuit --version

When a design argument is omitted or is not an existing file, HyperCircuit
searches the current directory and its ancestors for `hypercircuit.toml`, then
executes the selected command or Cargo provider. An omitted name selects the
manifest's `default-design`. Source-attributed `[[pcb-materials]]` declarations
in that manifest are applied to controlled-impedance `check` and `release build`.
Direct JSON paths receive no implicit material catalog.

`check` validates semantic JSON and, for PCB documents, runs the complete
electrical, placement, geometry, HyperDRC, CAM, and assembly release gates.
`snapshot` writes the semantic document as JSON to stdout or the chosen file.
`release build` writes audited fabrication and assembly files even when
reviewable gate findings remain, and exits with status 2 in that case.
";

/// Map clean completion to status 0, reported blockers or empty invocation to 2, and command errors to 1.
fn main() -> ExitCode {
    match run(env::args().skip(1).collect()) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(2),
        Err(error) => {
            eprintln!("hypercircuit: {error}");
            ExitCode::FAILURE
        }
    }
}

/// Dispatch a UTF-8 argument vector. The Boolean result selects the completed command’s exit status.
fn run(arguments: Vec<String>) -> Result<bool, String> {
    let Some(command) = arguments.first().map(String::as_str) else {
        print!("{USAGE}");
        return Ok(false);
    };
    match command {
        "-h" | "--help" | "help" => {
            print!("{USAGE}");
            Ok(true)
        }
        "-V" | "--version" | "version" => {
            println!("hypercircuit {}", env!("CARGO_PKG_VERSION"));
            Ok(true)
        }
        "check" => {
            expect_arity_range(&arguments, 1, 2)?;
            check(&load_design(arguments.get(1).map(String::as_str))?)
        }
        "snapshot" => {
            let (design, output) = design_and_output(&arguments[1..])?;
            emit_semantic_document(&load_design(design)?.document, output.as_deref())
        }
        "bom" => {
            let (design, output) = design_and_output(&arguments[1..])?;
            emit_bom(&load_design(design)?.document, output.as_deref())
        }
        "export-kicad" => {
            expect_arity(&arguments, 3)?;
            export_kicad(
                &load_design(Some(&arguments[1]))?.document,
                Path::new(&arguments[2]),
            )
        }
        "export-svg" => {
            expect_arity(&arguments, 3)?;
            export_svg(
                &load_design(Some(&arguments[1]))?.document,
                Path::new(&arguments[2]),
            )
        }
        "release" => release_command(&arguments),
        other => Err(format!("unknown command `{other}`\n\n{USAGE}")),
    }
}

/// Resolve the release subcommand before looking up a design or opening a bundle.
/// Only an explicit build can start a design provider.
fn release_command(arguments: &[String]) -> Result<bool, String> {
    match arguments.get(1).map(String::as_str) {
        Some("build") => {
            expect_arity(arguments, 4)?;
            build_release(&load_design(Some(&arguments[2]))?, Path::new(&arguments[3]))
        }
        Some("verify") => {
            expect_arity(arguments, 3)?;
            let bundle = ManufacturingReleaseBundle::read_path(Path::new(&arguments[2]))
                .map_err(|error| format!("release verification failed: {error}"))?;
            println!(
                "verified {} ({})",
                bundle.manifest.core_digest.canonical_text(),
                if bundle.manifest.core.release_clean {
                    "release clean"
                } else {
                    "release blockers retained"
                }
            );
            Ok(bundle.manifest.core.release_clean)
        }
        Some("inspect") => {
            expect_arity(arguments, 3)?;
            let bundle = ManufacturingReleaseBundle::read_path(Path::new(&arguments[2]))
                .map_err(|error| format!("release inspection failed: {error}"))?;
            let manifest = bundle
                .manifest_json_pretty()
                .map_err(|error| format!("release inspection failed: {error}"))?;
            println!("{manifest}");
            Ok(true)
        }
        Some("compare") => {
            expect_arity(arguments, 4)?;
            let left = ManufacturingReleaseBundle::read_path(Path::new(&arguments[2]))
                .map_err(|error| format!("cannot read first release: {error}"))?;
            let right = ManufacturingReleaseBundle::read_path(Path::new(&arguments[3]))
                .map_err(|error| format!("cannot read second release: {error}"))?;
            match left.compare(&right) {
                ManufacturingReleaseDifference::Identical => println!("identical releases"),
                ManufacturingReleaseDifference::SignatureOnly => {
                    println!("signature-only change (identical release cores)")
                }
                ManufacturingReleaseDifference::MetadataOnly => {
                    println!("metadata-only release change")
                }
                ManufacturingReleaseDifference::ArtifactOnly => {
                    println!("artifact-byte release change")
                }
                ManufacturingReleaseDifference::Semantic => {
                    println!("semantic design-intent release change")
                }
            }
            Ok(true)
        }
        Some("sign") => sign_release(arguments),
        Some(other) => Err(format!("unknown release subcommand `{other}`\n\n{USAGE}")),
        None => Err(format!("release subcommand required\n\n{USAGE}")),
    }
}

/// Load and verify an existing bundle, sign its core with the supplied hexadecimal Ed25519 seed, and rewrite its original path.
fn sign_release(arguments: &[String]) -> Result<bool, String> {
    expect_arity(arguments, 7)?;
    let path = Path::new(&arguments[2]);
    let mut key_id = None;
    let mut seed_file = None;
    for [name, value] in arguments[3..].as_chunks::<2>().0 {
        match name.as_str() {
            "--key-id" => key_id = Some(value.as_str()),
            "--seed-file" => seed_file = Some(Path::new(value)),
            unknown => return Err(format!("unknown signing option `{unknown}`\n\n{USAGE}")),
        }
    }
    let key_id = key_id.ok_or_else(|| format!("`--key-id` is required\n\n{USAGE}"))?;
    let seed_file = seed_file.ok_or_else(|| format!("`--seed-file` is required\n\n{USAGE}"))?;
    let seed = fs::read_to_string(seed_file)
        .map_err(|error| format!("cannot read {}: {error}", seed_file.display()))?;
    let signer = Ed25519ReleaseSigner::from_seed_hex(key_id, &seed)
        .map_err(|error| format!("invalid signing seed: {error}"))?;
    let mut bundle = ManufacturingReleaseBundle::read_path(path)
        .map_err(|error| format!("cannot read release for signing: {error}"))?;
    bundle
        .sign_with(&signer)
        .map_err(|error| format!("cannot sign release: {error}"))?;
    bundle
        .write_path(path)
        .map_err(|error| format!("cannot write signed release: {error}"))?;
    println!(
        "signed {} with ed25519 key {}",
        bundle.manifest.core_digest.canonical_text(),
        key_id
    );
    Ok(bundle.manifest.core.release_clean)
}

/// Require an inclusive argument count, counting the command when it is present in the slice.
fn expect_arity_range(arguments: &[String], minimum: usize, maximum: usize) -> Result<(), String> {
    if (minimum..=maximum).contains(&arguments.len()) {
        Ok(())
    } else {
        Err(format!("invalid arguments\n\n{USAGE}"))
    }
}

/// Require exactly the given argument count and include usage on failure.
fn expect_arity(arguments: &[String], expected: usize) -> Result<(), String> {
    expect_arity_range(arguments, expected, expected)
}

/// Parse an optional leading design selector and an optional trailing `--out` path.
fn design_and_output(arguments: &[String]) -> Result<(Option<&str>, Option<PathBuf>), String> {
    let mut design = None;
    let mut output = None;
    let mut index = 0;
    if arguments
        .first()
        .is_some_and(|argument| argument != "--out")
    {
        design = Some(arguments[0].as_str());
        index = 1;
    }
    if index < arguments.len() {
        if arguments.get(index).map(String::as_str) != Some("--out") {
            return Err(format!("invalid arguments\n\n{USAGE}"));
        }
        let path = arguments
            .get(index + 1)
            .ok_or_else(|| format!("`--out` requires a path\n\n{USAGE}"))?;
        output = Some(PathBuf::from(path));
        index += 2;
    }
    if index != arguments.len() {
        return Err(format!("invalid arguments\n\n{USAGE}"));
    }
    Ok((design, output))
}

/// Prefer an existing input file. Otherwise resolve the optional selector against the discovered project.
fn load_design(selector: Option<&str>) -> Result<LoadedDesign, String> {
    if let Some(selector) = selector {
        let path = Path::new(selector);
        if path.is_file() {
            return load_document(path);
        }
    }
    load_project_document(selector)
}

/// Decode UTF-8 semantic JSON using default release options.
fn load_document(path: &Path) -> Result<LoadedDesign, String> {
    let json = fs::read_to_string(path)
        .map_err(|error| format!("cannot read {}: {error}", path.display()))?;
    let document = SemanticDocument::from_json(&json)
        .map_err(|error| format!("cannot load {}: {error}", path.display()))?;
    Ok(LoadedDesign {
        document,
        release_options: ReleaseOptions::default(),
    })
}

/// Run the selected provider from the manifest directory, validate its UTF-8 semantic JSON and resolve project PCB materials.
fn load_project_document(design: Option<&str>) -> Result<LoadedDesign, String> {
    let manifest_path = find_project_manifest()?;
    let source = fs::read_to_string(&manifest_path)
        .map_err(|error| format!("cannot read {}: {error}", manifest_path.display()))?;
    let manifest = ProjectManifest::from_toml(&source)
        .map_err(|error| format!("cannot load {}: {error}", manifest_path.display()))?;
    let (name, provider) = manifest
        .design(design)
        .map_err(|error| format!("cannot select project design: {error}"))?;
    let directory = manifest_path
        .parent()
        .expect("a discovered manifest always has a parent");
    let output = execute_provider(provider, directory)
        .map_err(|error| format!("provider for design `{name}` failed: {error}"))?;
    let json = String::from_utf8(output).map_err(|error| {
        format!("provider for design `{name}` emitted non-UTF-8 output: {error}")
    })?;
    let document = SemanticDocument::from_json(&json).map_err(|error| {
        format!("provider for design `{name}` emitted invalid semantic JSON: {error}")
    })?;
    let pcb_materials = manifest
        .pcb_material_library()
        .map_err(|error| format!("cannot resolve project PCB materials: {error}"))?;
    Ok(LoadedDesign {
        document,
        release_options: ReleaseOptions {
            pcb_materials,
            ..ReleaseOptions::default()
        },
    })
}

/// Return the nearest ancestor manifest, starting in the current directory.
fn find_project_manifest() -> Result<PathBuf, String> {
    let mut directory = env::current_dir()
        .map_err(|error| format!("cannot determine current directory: {error}"))?;
    loop {
        let candidate = directory.join(PROJECT_MANIFEST_NAME);
        if candidate.is_file() {
            return Ok(candidate);
        }
        if !directory.pop() {
            return Err(format!(
                "no {PROJECT_MANIFEST_NAME} found in the current directory or its ancestors"
            ));
        }
    }
}

/// Run the validated command or Cargo binary and capture its complete stdout. Include exit status and stderr on failure.
fn execute_provider(provider: &ProjectDesignProvider, directory: &Path) -> Result<Vec<u8>, String> {
    let mut command = match provider.provider {
        ProjectProviderKind::Command => {
            let mut command = Command::new(&provider.command[0]);
            command.args(&provider.command[1..]);
            command
        }
        ProjectProviderKind::Cargo => {
            let mut command = Command::new("cargo");
            command.args([
                "run",
                "--quiet",
                "--package",
                provider
                    .package
                    .as_deref()
                    .expect("validated Cargo provider has a package"),
                "--bin",
                provider
                    .binary
                    .as_deref()
                    .expect("validated Cargo provider has a binary"),
            ]);
            if !provider.features.is_empty() {
                command.arg("--features").arg(provider.features.join(","));
            }
            command
        }
    };
    let output = command
        .current_dir(directory)
        .output()
        .map_err(|error| format!("cannot start provider: {error}"))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(format!(
            "process exited with status {}; stderr: {}",
            output
                .status
                .code()
                .map_or_else(|| "signal".to_owned(), |code| code.to_string()),
            stderr.trim()
        ));
    }
    Ok(output.stdout)
}

/// Validate and emit pretty JSON to stdout or to the requested file.
fn emit_semantic_document(
    document: &SemanticDocument,
    output: Option<&Path>,
) -> Result<bool, String> {
    let json = document
        .to_json_pretty()
        .map_err(|error| format!("cannot encode semantic document: {error}"))?;
    if let Some(output) = output {
        write_file(output, json.as_bytes())?;
        println!("wrote {}", output.display());
    } else {
        println!("{json}");
    }
    Ok(true)
}

/// Resolve placements and write the assembly BOM. Unplaced instances produce a completed command with status 2.
fn emit_bom(document: &SemanticDocument, output: Option<&Path>) -> Result<bool, String> {
    let layout = document
        .pcb
        .as_ref()
        .ok_or_else(|| "semantic document has no PCB layout".to_owned())?;
    let placement = layout.resolve_placement_constraints(&document.circuit);
    if !placement.is_satisfied() {
        return Err(format!(
            "placement constraints are unsatisfied ({} issues)",
            placement.issues.len()
        ));
    }
    let mut resolved = layout.clone();
    resolved.placements = placement.placements;
    let assembly = AssemblyOutputs::try_from((&document.circuit, &resolved))
        .map_err(|error| format!("cannot derive BOM: {error}"))?;
    let csv = assembly.bom_csv();
    if let Some(output) = output {
        write_file(output, csv.as_bytes())?;
        println!(
            "wrote {} with {} BOM line(s)",
            output.display(),
            assembly.bom.len()
        );
    } else {
        print!("{csv}");
    }
    Ok(assembly.unplaced_instances.is_empty())
}

/// Run electrical checks on a circuit-only document or complete release reporting on a board-bearing design.
fn check(loaded: &LoadedDesign) -> Result<bool, String> {
    if loaded.document.pcb.is_none() {
        let erc = loaded
            .document
            .circuit_library()
            .coppertrace_erc(&loaded.document.design_intent);
        println!(
            "semantic document is valid; ERC reported {} issue(s); no PCB is attached",
            erc.issues.len()
                + erc
                    .structural
                    .as_ref()
                    .map_or(0, |report| report.issues.len())
        );
        return Ok(erc.is_valid());
    }

    let report = loaded
        .document
        .release_report(loaded.release_options.clone())
        .map_err(|error| format!("cannot construct release evidence: {error}"))?;
    let blockers = report.release_blockers();
    println!(
        "semantic document is valid; {} release blocker(s), {} DRC violation(s), {} fabrication file(s)",
        blockers.len(),
        report.drc.violations.len(),
        report.fabrication.files.len()
    );
    for blocker in &blockers {
        println!("blocker: {blocker:?}");
    }
    Ok(blockers.is_empty())
}

/// Write the board and any rules and project files. Report projection and omission counts and return false for retained omissions.
fn export_kicad(document: &SemanticDocument, output: &Path) -> Result<bool, String> {
    let layout = document
        .pcb
        .as_ref()
        .ok_or_else(|| "semantic document has no PCB layout".to_owned())?;
    let report = layout
        .export_kicad(&document.circuit, KiCadExportOptions::default())
        .map_err(|error| format!("KiCad export failed: {error}"))?;
    write_file(output, report.board.as_bytes())?;
    if let Some(rules) = &report.design_rules {
        write_file(&output.with_extension("kicad_dru"), rules.as_bytes())?;
    }
    if let Some(project) = &report.project {
        write_file(&output.with_extension("kicad_pro"), project.as_bytes())?;
    }
    println!(
        "wrote {} with {} numeric projection(s) and {} typed omission(s)",
        output.display(),
        report.numeric_projections.len(),
        report.omissions.len()
    );
    Ok(report.omissions.is_empty())
}

/// Write a projected board preview and report the number of numeric projections.
fn export_svg(document: &SemanticDocument, output: &Path) -> Result<bool, String> {
    let layout = document
        .pcb
        .as_ref()
        .ok_or_else(|| "semantic document has no PCB layout".to_owned())?;
    let report = layout
        .to_svg(&document.circuit, PcbSvgOptions::default())
        .map_err(|error| format!("PCB SVG export failed: {error}"))?;
    write_file(output, report.svg.as_bytes())?;
    println!(
        "wrote {} with {} numeric projection(s)",
        output.display(),
        report.projections.len()
    );
    Ok(true)
}

/// Build and write the default unsigned bundle and report every retained release blocker.
fn build_release(loaded: &LoadedDesign, output: &Path) -> Result<bool, String> {
    let options = ManufacturingReleaseOptions::for_document(&loaded.document);
    let bundle = loaded
        .document
        .build_manufacturing_release(options, loaded.release_options.clone())
        .map_err(|error| format!("cannot construct manufacturing release: {error}"))?;
    bundle
        .write_path(output)
        .map_err(|error| format!("cannot write manufacturing release: {error}"))?;
    println!(
        "wrote {} verified release file(s) to {}; {} release blocker(s)",
        bundle.files.len(),
        output.display(),
        bundle.manifest.core.release_blockers.len()
    );
    for blocker in &bundle.manifest.core.release_blockers {
        println!("blocker: {blocker}");
    }
    Ok(bundle.manifest.core.release_clean)
}

/// Create missing parent directories and replace the named file with the supplied bytes.
fn write_file(path: &Path, bytes: &[u8]) -> Result<(), String> {
    if let Some(parent) = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
    {
        fs::create_dir_all(parent)
            .map_err(|error| format!("cannot create {}: {error}", parent.display()))?;
    }
    fs::write(path, bytes).map_err(|error| format!("cannot write {}: {error}", path.display()))
}
