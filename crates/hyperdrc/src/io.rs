//! Input/output discovery and provenance.
//!
//! The DRC engine should not need to know whether a layer came from a direct
//! Gerber file, a Gerber package directory, or a converter. This module keeps
//! that discovery logic and source metadata in one place so future adapters can
//! implement the same shape.
//!
//! Role discovery uses names and the directory markers of unpacked ODB++ jobs. Check ambiguous or missing roles
//! against the supplier's naming convention and fabrication README.
//! Directory scans propagate listing and entry errors. The file and
//! directory predicates follow symbolic links and return false on metadata
//! errors, so an inaccessible entry can be skipped. Supply finite, acyclic
//! trees to recursive scans. They keep no visited set or depth limit.

use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use serde::Serialize;

/// Input adapter that supplied a source file.
#[derive(Clone, Debug, Eq, PartialEq, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum IoAdapter {
    /// A file passed directly on the command line.
    DirectFile,
    /// A file discovered inside a Gerber/package directory.
    GerberDirectory,
    /// A file produced by a conversion backend.
    Conversion,
    /// A file extracted from a manufacturing package archive.
    PackageArchive,
    /// A KiCad board source file.
    KiCad,
    /// An Excellon drill source file.
    Excellon,
    /// An IPC-D-356 netlist source file.
    Ipc356,
    /// A JSON waiver file.
    Waiver,
}

/// Functional role of a source file.
#[derive(Clone, Debug, Eq, PartialEq, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum IoRole {
    /// Gerber or Gerber-like layer geometry.
    GerberLayer,
    /// Native KiCad board input.
    KiCadBoard,
    /// Drill sidecar such as Excellon.
    DrillSidecar,
    /// Electrical test netlist sidecar such as IPC-D-356.
    NetlistSidecar,
    /// General netlist or connectivity export, separate from IPC-D-356.
    NetlistFile,
    /// Routing, tab, or mouse-bite drawing.
    RoutDrawingFile,
    /// Manufacturing exchange or handoff package such as IPC-2581 or ODB++.
    ManufacturingHandoff,
    /// Bill of materials.
    BomFile,
    /// Component placement or centroid file.
    CentroidFile,
    /// Fabrication drawing.
    FabDrawing,
    /// Assembly drawing.
    AssemblyDrawing,
    /// Manufacturing package README or notes file.
    ReadmeFile,
    /// Waiver policy input.
    Waiver,
}

/// Provenance record serialized into reports.
/// Adapter and role names use kebab case. Serialization omits absent
/// optional fields and an empty transformation history. Display strings
/// can lose non-Unicode path data. Use [`DiscoveredFile::path`] to open
/// a discovered file.
#[derive(Clone, Debug, Eq, PartialEq, Serialize)]
pub struct SourceRecord {
    /// Adapter that supplied the file.
    pub adapter: IoAdapter,
    /// Role assigned to the source.
    pub role: IoRole,
    /// Display path for the source.
    pub path: String,
    /// Optional parent package, converter input, or discovery origin.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub origin: Option<String>,
    /// Optional units declared by the source file before internal normalization.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source_units: Option<String>,
    /// Optional normalized unit basis used by HyperDRC for distance reporting.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub normalized_units: Option<String>,
    /// Optional deterministic hash of the converter input file or tree.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source_hash: Option<String>,
    /// Optional command history that transformed the origin into this source.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub transformation_history: Vec<String>,
}

impl SourceRecord {
    /// Record the supplied classification and display paths without reading
    /// the filesystem. Units, source hash and transformation history start empty.
    pub fn new(
        adapter: IoAdapter,
        role: IoRole,
        path: impl AsRef<Path>,
        origin: Option<impl AsRef<Path>>,
    ) -> Self {
        Self {
            adapter,
            role,
            path: path.as_ref().display().to_string(),
            origin: origin.map(|path| path.as_ref().display().to_string()),
            source_units: None,
            normalized_units: None,
            source_hash: None,
            transformation_history: Vec::new(),
        }
    }

    /// Replace both unit labels, clearing either with `None`. This records
    /// the caller's conversion context without converting any coordinates.
    pub fn with_unit_context(
        mut self,
        source_units: Option<String>,
        normalized_units: Option<String>,
    ) -> Self {
        self.source_units = source_units;
        self.normalized_units = normalized_units;
        self
    }

    /// Replace the input hash and entire command history with the supplied
    /// values. The caller computes the hash and records command order.
    pub fn with_transformation_context(
        mut self,
        source_hash: Option<String>,
        transformation_history: Vec<String>,
    ) -> Self {
        self.source_hash = source_hash;
        self.transformation_history = transformation_history;
        self
    }
}

/// Discovered file or unpacked manufacturing job with its source provenance.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DiscoveredFile {
    /// Filesystem path to the discovered source.
    pub path: PathBuf,
    /// Provenance record for reports and manifests.
    pub source: SourceRecord,
}

/// Candidate supporting files grouped by inferred role. Discovery sorts
/// each list by path and retains repeated paths with their own provenance.
/// A match says nothing about whether a downstream parser accepts the file.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct PackageSidecars {
    /// Excellon drill files.
    pub excellon_files: Vec<DiscoveredFile>,
    /// IPC-D-356 netlist files.
    pub ipc356_files: Vec<DiscoveredFile>,
    /// Bills of materials.
    pub bom_files: Vec<DiscoveredFile>,
    /// Component placement files.
    pub centroid_files: Vec<DiscoveredFile>,
    /// General netlist files.
    pub netlist_files: Vec<DiscoveredFile>,
    /// Fabrication drawings.
    pub fab_drawing_files: Vec<DiscoveredFile>,
    /// Assembly drawings.
    pub assembly_drawing_files: Vec<DiscoveredFile>,
    /// Package README or manufacturing notes.
    pub readme_files: Vec<DiscoveredFile>,
    /// Routing/tab drawings.
    pub rout_drawing_files: Vec<DiscoveredFile>,
    /// Manufacturing exchange files and unpacked ODB++ job directories.
    pub manufacturing_handoff_files: Vec<DiscoveredFile>,
}

/// Assign a direct path the Gerber layer role without checking the name
/// or contents. A direct file has no parent origin.
pub fn direct_gerber_file(path: PathBuf) -> DiscoveredFile {
    DiscoveredFile {
        source: SourceRecord::new(
            IoAdapter::DirectFile,
            IoRole::GerberLayer,
            &path,
            Option::<&Path>::None,
        ),
        path,
    }
}

/// Record the converter output path and original source without parsing
/// either. The caller can add a hash and commands to the source record.
pub fn converted_gerber_file(path: PathBuf, origin: &Path) -> DiscoveredFile {
    DiscoveredFile {
        source: SourceRecord::new(
            IoAdapter::Conversion,
            IoRole::GerberLayer,
            &path,
            Some(origin),
        ),
        path,
    }
}

/// Return matching immediate files in path order with their directory
/// of origin. Directory and entry read failures carry path context.
pub fn discover_gerber_dir(directory: &Path) -> Result<Vec<DiscoveredFile>> {
    let mut files = Vec::new();
    for entry in std::fs::read_dir(directory)
        .with_context(|| format!("failed to read Gerber directory {}", directory.display()))?
    {
        let entry =
            entry.with_context(|| format!("failed to read entry in {}", directory.display()))?;
        let path = entry.path();
        if path.is_file() && is_gerber_path(&path) {
            files.push(DiscoveredFile {
                source: SourceRecord::new(
                    IoAdapter::GerberDirectory,
                    IoRole::GerberLayer,
                    &path,
                    Some(directory),
                ),
                path,
            });
        }
    }
    files.sort_by(|left, right| left.path.cmp(&right.path));
    Ok(files)
}

/// Collect matching files under an extracted directory, retaining the
/// archive as origin. Exclude the matrix and step trees of recognized
/// ODB++ jobs. Sort by path and propagate directory read errors.
pub fn discover_gerber_tree_from_archive(
    directory: &Path,
    archive: &Path,
) -> Result<Vec<DiscoveredFile>> {
    let mut files = Vec::new();
    discover_gerber_tree_inner(directory, archive, &mut files)?;
    files.sort_by(|left, right| left.path.cmp(&right.path));
    Ok(files)
}

/// Traverse child directories and append matches to the shared output.
/// Sorting happens once after traversal.
fn discover_gerber_tree_inner(
    directory: &Path,
    archive: &Path,
    files: &mut Vec<DiscoveredFile>,
) -> Result<()> {
    let job = is_odb_directory(directory);
    for entry in std::fs::read_dir(directory).with_context(|| {
        format!(
            "failed to read extracted package directory {}",
            directory.display()
        )
    })? {
        let entry =
            entry.with_context(|| format!("failed to read entry in {}", directory.display()))?;
        let path = entry.path();
        if job && is_odb_internal(&path) {
            continue;
        }
        if path.is_dir() {
            discover_gerber_tree_inner(&path, archive, files)?;
        } else if path.is_file() && is_gerber_path(&path) {
            files.push(DiscoveredFile {
                source: SourceRecord::new(
                    IoAdapter::PackageArchive,
                    IoRole::GerberLayer,
                    &path,
                    Some(archive),
                ),
                path,
            });
        }
    }
    Ok(())
}

/// Classify immediate files and unpacked ODB++ jobs in each directory,
/// retaining the supplied directory as origin. Recognize a job at the
/// root or one level below it by its matrix/matrix file and steps directory.
/// Gerber candidates take precedence over sidecar roles.
/// A directory or entry read error aborts discovery without returning a
/// partial collection.
pub fn discover_package_sidecars(directories: &[PathBuf]) -> Result<PackageSidecars> {
    let mut sidecars = PackageSidecars::default();
    for directory in directories {
        discover_package_sidecars_in(
            directory,
            directory,
            IoAdapter::GerberDirectory,
            &mut sidecars,
        )?;
    }
    sidecars.sort();
    Ok(sidecars)
}

/// Scan each `(archive, extracted_directory)` pair recursively, keeping the
/// archive as origin even for nested files. Report unpacked ODB++ jobs
/// once and skip their matrix and step trees. The caller extracts the archive.
/// Propagate directory and entry read failures and sort each role by path.
pub fn discover_package_sidecars_from_archives(
    packages: &[(PathBuf, PathBuf)],
) -> Result<PackageSidecars> {
    let mut sidecars = PackageSidecars::default();
    for (archive, directory) in packages {
        discover_package_sidecars_in(directory, archive, IoAdapter::PackageArchive, &mut sidecars)?;
    }
    sidecars.sort();
    Ok(sidecars)
}

/// Scan each `(source, output_directory)` pair recursively, recording the
/// converter input as origin. Report unpacked ODB++ jobs once and skip
/// their matrix and step trees. Propagate directory and entry read failures
/// and sort each role by output path.
pub fn discover_package_sidecars_from_conversions(
    outputs: &[(PathBuf, PathBuf)],
) -> Result<PackageSidecars> {
    let mut sidecars = PackageSidecars::default();
    for (source, directory) in outputs {
        discover_package_sidecars_in(directory, source, IoAdapter::Conversion, &mut sidecars)?;
    }
    sidecars.sort();
    Ok(sidecars)
}

/// Recognize an unpacked job by its two conventional lowercase paths.
/// A name containing "odb" alone does not establish a directory's role.
fn is_odb_directory(path: &Path) -> bool {
    path.join("matrix/matrix").is_file() && path.join("steps").is_dir()
}

/// Keep the job's matrix and steps in the handoff reader while allowing
/// independent release files alongside them.
fn is_odb_internal(path: &Path) -> bool {
    matches!(
        path.file_name().and_then(|name| name.to_str()),
        Some("matrix" | "steps")
    )
}

/// Record the directory itself with the same origin as sibling files.
fn record_odb_directory(
    path: &Path,
    origin: &Path,
    adapter: &IoAdapter,
    sidecars: &mut PackageSidecars,
) {
    sidecars.manufacturing_handoff_files.push(DiscoveredFile {
        path: path.to_owned(),
        source: SourceRecord::new(
            adapter.clone(),
            IoRole::ManufacturingHandoff,
            path,
            Some(origin),
        ),
    });
}

/// Assign the first matching role per file. Only archive and converter
/// scans recurse. Preserve their original source through every level.
/// Callers sort and publish the collection after every walk succeeds.
fn discover_package_sidecars_in(
    directory: &Path,
    origin: &Path,
    adapter: IoAdapter,
    sidecars: &mut PackageSidecars,
) -> Result<()> {
    let job = is_odb_directory(directory);
    if job {
        record_odb_directory(directory, origin, &adapter, sidecars);
    }
    for entry in std::fs::read_dir(directory).with_context(|| {
        format!(
            "failed to read package sidecar directory {}",
            directory.display()
        )
    })? {
        let entry =
            entry.with_context(|| format!("failed to read entry in {}", directory.display()))?;
        let path = entry.path();
        if job && is_odb_internal(&path) {
            continue;
        }
        if path.is_dir() {
            if adapter == IoAdapter::GerberDirectory {
                if is_odb_directory(&path) {
                    record_odb_directory(&path, origin, &adapter, sidecars);
                }
            } else {
                discover_package_sidecars_in(&path, origin, adapter.clone(), sidecars)?;
            }
            continue;
        }
        if !path.is_file() {
            continue;
        }
        let Some(role) = classify_package_sidecar(&path) else {
            continue;
        };
        let discovered = DiscoveredFile {
            source: SourceRecord::new(adapter.clone(), role.clone(), &path, Some(origin)),
            path,
        };
        match role {
            IoRole::DrillSidecar => sidecars.excellon_files.push(discovered),
            IoRole::NetlistSidecar => sidecars.ipc356_files.push(discovered),
            IoRole::BomFile => sidecars.bom_files.push(discovered),
            IoRole::CentroidFile => sidecars.centroid_files.push(discovered),
            IoRole::NetlistFile => sidecars.netlist_files.push(discovered),
            IoRole::FabDrawing => sidecars.fab_drawing_files.push(discovered),
            IoRole::AssemblyDrawing => sidecars.assembly_drawing_files.push(discovered),
            IoRole::ReadmeFile => sidecars.readme_files.push(discovered),
            IoRole::RoutDrawingFile => sidecars.rout_drawing_files.push(discovered),
            IoRole::ManufacturingHandoff => sidecars.manufacturing_handoff_files.push(discovered),
            IoRole::GerberLayer | IoRole::KiCadBoard | IoRole::Waiver => {}
        }
    }
    Ok(())
}

/// Isolate the artwork name used in role heuristics, accepting
/// slash and backslash separators in recorded package paths. Keep
/// the original path for discovery, diagnostics and source identity.
pub(crate) fn artwork_name(path: &str) -> &str {
    path.rsplit(['/', '\\']).next().unwrap_or(path)
}

/// Recognize the lowercase suffixes used for mechanical package evidence.
pub(crate) fn is_mechanical_3d_handoff_extension(extension: &str) -> bool {
    matches!(
        extension,
        "step" | "stp" | "stepz" | "stl" | "obj" | "ply" | "glb" | "gltf" | "u3d"
    )
}

/// Recognize lowercase raster suffixes for preview and drawing readers.
/// Automatic discovery also needs a role or review hint in the filename.
pub(crate) fn is_review_image_extension(extension: &str) -> bool {
    matches!(
        extension,
        "png" | "jpg" | "jpeg" | "tif" | "tiff" | "bmp" | "webp"
    )
}

/// Lowercase vector and CAD suffixes used by all three drawing roles.
/// The filename still determines the role. A suffix alone does not
/// cause the file to appear in the package inventory.
fn is_drawing_extension(extension: &str) -> bool {
    matches!(
        extension,
        "pdf"
            | "dxf"
            | "dxb"
            | "svg"
            | "dwg"
            | "sat"
            | "sab"
            | "acis"
            | "ps"
            | "eps"
            | "plt"
            | "hpgl"
            | "hpg"
    )
}

/// Fixed filename shared by the KiCad converter and package discovery.
pub(crate) const KICAD_DRC_REPORT: &str = "kicad_drc.json";

/// Recognize the converter destination and board-specific export suffix
/// in a lowercase filename. Other statistics hints have lower priority.
pub(crate) fn is_kicad_statistics_name(name: &str) -> bool {
    matches!(name, "statistics.json" | "stats.json" | "kicad-stats.json")
        || name.ends_with("_statistics.json")
}

/// Identify a lowercase ODB++ archive name before interpreting artwork,
/// inspection or netlist hints elsewhere in the name. This includes .tar.gz.
pub(crate) fn is_odb_archive(name: &str) -> bool {
    name.contains("odb")
        && name
            .rsplit_once('.')
            .is_some_and(|(_, ext)| matches!(ext, "zip" | "tgz" | "tar" | "gz"))
}

/// Recognize lowercase GenCAD names. The generic CAD suffix still
/// needs a GenCAD, test or fixture hint to select the text reader.
pub(crate) fn is_gencad(name: &str, extension: &str) -> bool {
    matches!(extension, "gencad" | "gcd")
        || (extension == "cad" && has_any(name, &["gencad", "gen-cad", "test", "fixture"]))
}

/// Recognize IPC-2581 exchange paths before interpreting artwork and
/// tester keywords. Generic XML requires a filename hint.
pub(crate) fn is_ipc2581(name: &str, extension: &str) -> bool {
    matches!(extension, "ipc2581" | "cvg")
        || (extension == "xml" && has_any(name, &["ipc2581", "ipc-2581", "dpmx", "cvg"]))
}

/// Select a single inspection reader and its report label at discovery
/// and dispatch. The label describes a filename hint, never a verified format.
#[derive(Clone, Copy)]
pub(crate) enum InspectionKind {
    /// Scan vectors or a device description. Only vectors carry SVF statements.
    BoundaryScan,
    /// Flying probe measurement or result export.
    FlyingProbe,
    /// Automated optical inspection report.
    Optical,
    /// Bed-of-nails or in-circuit test report.
    Contact,
    /// Generic fixture or test-point material.
    Fixture,
}

/// Classify a lowercase basename and suffix together. SVF and BSDL are
/// distinctive on their own. Exchange XML keeps its IPC-2581 route.
/// Short abbreviations may carry an equipment number. Ignore them
/// inside unrelated words such as carbon or prediction.
pub(crate) fn inspection_kind(name: &str, extension: &str) -> Option<InspectionKind> {
    if matches!(extension, "svf" | "bsdl") {
        return Some(InspectionKind::BoundaryScan);
    }
    if !matches!(
        extension,
        "csv" | "tsv" | "txt" | "log" | "xml" | "json" | "brd"
    ) || is_ipc2581(name, extension)
    {
        return None;
    }
    let mut codes = name
        .split(|c: char| !c.is_ascii_alphanumeric())
        .map(|word| word.trim_end_matches(|c: char| c.is_ascii_digit()));
    if has_any(name, &["boundary-scan", "boundary_scan", "jtag"]) {
        Some(InspectionKind::BoundaryScan)
    } else if has_any(name, &["flying-probe", "flying_probe"]) {
        Some(InspectionKind::FlyingProbe)
    } else if codes.clone().any(|word| word == "aoi") {
        Some(InspectionKind::Optical)
    } else if has_any(name, &["bed-of-nails", "bed_of_nails"])
        || codes.any(|word| matches!(word, "bon" | "ict"))
    {
        Some(InspectionKind::Contact)
    } else if has_any(name, &["fixture", "testpoint", "test-point", "test_point"]) {
        Some(InspectionKind::Fixture)
    } else {
        None
    }
}

/// Exclude KiCad JSON, inspection, GenCAD, IPC-2581 and ODB++ paths
/// and mechanical, drawing and raster suffixes on files named
/// for a layer. Check other names for a known Gerber extension, a `gerber_`
/// prefix or a `copper`, `silkscreen`, `soldermask`, `solderpaste` or
/// `outline` substring. Matching ignores ASCII case. Include
/// both `gtp`/`gbp` and `gpt`/`gpb` paste conventions. Return false
/// without a readable filename. No file contents are inspected.
pub fn is_gerber_path(path: &Path) -> bool {
    let Some(name) = path.file_name().and_then(|name| name.to_str()) else {
        return false;
    };
    let lower = name.to_ascii_lowercase();
    let extension = path
        .extension()
        .and_then(|s| s.to_str())
        .map(str::to_ascii_lowercase);
    if lower == KICAD_DRC_REPORT
        || is_kicad_statistics_name(&lower)
        || is_odb_archive(&lower)
        || extension.as_deref().is_some_and(|ext| {
            is_ipc2581(&lower, ext)
                || is_gencad(&lower, ext)
                || inspection_kind(&lower, ext).is_some()
                || is_mechanical_3d_handoff_extension(ext)
                || is_drawing_extension(ext)
                || is_review_image_extension(ext)
        })
    {
        return false;
    }
    matches!(
        extension.as_deref(),
        Some(
            "gbr"
                | "ger"
                | "gtl"
                | "gbl"
                | "gts"
                | "gbs"
                | "gto"
                | "gbo"
                | "gko"
                | "gm1"
                | "gm2"
                | "gml"
                | "gtp"
                | "gbp"
                | "gpb"
                | "gpt"
        )
    ) || lower.starts_with("gerber_")
        || lower.contains("copper")
        || lower.contains("silkscreen")
        || lower.contains("soldermask")
        || lower.contains("solderpaste")
        || lower.contains("outline")
}

/// Exclude Gerber candidates, then take the first matching extension
/// or filename rule. GenCAD, IPC-2581, KiCad JSON, ODB++ archives and
/// scan, mechanical, drawing and image suffixes precede IPC-D-356
/// hints. Other inspection names follow drill and IPC-D-356 matches.
/// A non-UTF-8 filename contributes no keywords, though its extension
/// may still match independently. Return `None` for unrecognized names.
fn classify_package_sidecar(path: &Path) -> Option<IoRole> {
    if is_gerber_path(path) {
        return None;
    }

    let name = path
        .file_name()
        .and_then(|name| name.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let extension = path
        .extension()
        .and_then(|extension| extension.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();

    if name == KICAD_DRC_REPORT
        || is_kicad_statistics_name(&name)
        || is_odb_archive(&name)
        || is_gencad(&name, &extension)
        || is_ipc2581(&name, &extension)
        || matches!(extension.as_str(), "svf" | "bsdl")
        || is_mechanical_3d_handoff_extension(&extension)
    {
        return Some(IoRole::ManufacturingHandoff);
    }
    if is_drawing_extension(&extension) {
        return drawing_role(&name, true);
    }
    if is_review_image_extension(&extension) {
        if has_any(
            &name,
            &[
                "render",
                "preview",
                "screenshot",
                "viewer",
                "visual",
                "raster",
                "image",
            ],
        ) {
            return Some(IoRole::ManufacturingHandoff);
        }
        return match extension.as_str() {
            "png" | "jpg" | "jpeg" => drawing_role(&name, false),
            _ => None,
        };
    }
    if matches!(extension.as_str(), "drl" | "xln" | "exc" | "drill")
        || has_any(&name, &["excellon", "pth", "npth"])
            && matches!(extension.as_str(), "txt" | "tap")
    {
        return Some(IoRole::DrillSidecar);
    }
    if matches!(extension.as_str(), "356" | "ipc")
        || has_any(&name, &["ipc356", "ipc-356", "d-356", "d356"])
    {
        return Some(IoRole::NetlistSidecar);
    }
    if inspection_kind(&name, &extension).is_some() {
        return Some(IoRole::ManufacturingHandoff);
    }
    if extension == "json" && has_any(&name, &["statistics", "stats", "kicad-stats"]) {
        return Some(IoRole::ManufacturingHandoff);
    }
    if has_any(&name, &["bom", "bill-of-materials", "bill_of_materials"])
        && matches!(
            extension.as_str(),
            "csv" | "tsv" | "txt" | "xlsx" | "xls" | "xlsm" | "xlsb" | "ods" | "json"
        )
    {
        return Some(IoRole::BomFile);
    }
    if has_any(
        &name,
        &[
            "centroid",
            "placement",
            "positions",
            "pick-place",
            "pick_place",
            "pnp",
            "cpl",
        ],
    ) && matches!(
        extension.as_str(),
        "csv" | "tsv" | "txt" | "pos" | "xlsx" | "xls" | "xlsm" | "xlsb" | "ods" | "json"
    ) {
        return Some(IoRole::CentroidFile);
    }
    if has_any(&name, &["readme", "release", "notes", "fabrication-notes"])
        && matches!(extension.as_str(), "md" | "markdown" | "txt")
    {
        return Some(IoRole::ReadmeFile);
    }
    if has_any(&name, &["netlist", "nets"])
        && matches!(
            extension.as_str(),
            "csv" | "tsv" | "txt" | "net" | "xlsx" | "xls" | "xlsm" | "xlsb" | "ods" | "json"
        )
    {
        return Some(IoRole::NetlistFile);
    }
    None
}

/// Classify a lowercase drawing filename by the first matching role.
/// Raster discovery supports routing and assembly only.
fn drawing_role(name: &str, allow_fabrication: bool) -> Option<IoRole> {
    if has_any(
        name,
        &[
            "rout", "route", "routing", "vscore", "v-score", "panel", "tool",
        ],
    ) {
        Some(IoRole::RoutDrawingFile)
    } else if allow_fabrication && has_any(name, &["fab", "fabrication", "fabricator"]) {
        Some(IoRole::FabDrawing)
    } else if has_any(name, &["assy", "assembly", "placement"]) {
        Some(IoRole::AssemblyDrawing)
    } else {
        None
    }
}

impl PackageSidecars {
    /// Borrow every sidecar group once for sorting or attaching
    /// conversion evidence without matching lossy display paths.
    pub(crate) fn groups_mut(&mut self) -> [&mut Vec<DiscoveredFile>; 10] {
        [
            &mut self.excellon_files,
            &mut self.ipc356_files,
            &mut self.bom_files,
            &mut self.centroid_files,
            &mut self.netlist_files,
            &mut self.fab_drawing_files,
            &mut self.assembly_drawing_files,
            &mut self.readme_files,
            &mut self.rout_drawing_files,
            &mut self.manufacturing_handoff_files,
        ]
    }

    /// Stably order each role by filesystem path. Equal paths retain
    /// discovery order, including entries from different origins.
    pub(crate) fn sort(&mut self) {
        for files in self.groups_mut() {
            files.sort_by(|left, right| left.path.cmp(&right.path));
        }
    }
}

/// Match any literal substring of an already lowercased filename,
/// including matches inside a longer word.
fn has_any(haystack: &str, needles: &[&str]) -> bool {
    needles.iter().any(|needle| haystack.contains(needle))
}

#[cfg(test)]
/// Check filename precedence, traversal depth, ordering and report origins.
mod tests {
    use std::fs::{create_dir_all, remove_dir_all, write};
    use std::path::PathBuf;
    use std::process::id;

    use super::{
        IoAdapter, IoRole, SourceRecord, discover_gerber_dir, discover_package_sidecars,
        discover_package_sidecars_from_conversions, is_gerber_path,
    };

    /// Recognize common layer names while leaving drill and note files out.
    #[test]
    fn gerber_path_detection_covers_extensions_and_jlc_style_names() {
        assert!(is_gerber_path(&PathBuf::from("board.gbr")));
        assert!(is_gerber_path(&PathBuf::from("Gerber_TopCopperLayer.GTL")));
        assert!(is_gerber_path(&PathBuf::from("Fabrication_Outline.GKO")));
        assert!(!is_gerber_path(&PathBuf::from("board.drl")));
        assert!(!is_gerber_path(&PathBuf::from("readme.txt")));
    }

    /// Preserve the containing directory on path-sorted layer records.
    #[test]
    fn gerber_directory_discovery_is_sorted_and_records_origin() {
        let dir = std::env::temp_dir().join(format!("hyperdrc-io-dir-{}", id()));
        let _ = remove_dir_all(&dir);
        create_dir_all(&dir).unwrap();
        write(dir.join("z-bottom.gbl"), "%").unwrap();
        write(dir.join("a-top.gtl"), "%").unwrap();
        write(dir.join("notes.txt"), "not gerber").unwrap();

        let files = discover_gerber_dir(&dir).unwrap();

        assert_eq!(files[0].path, dir.join("a-top.gtl"));
        assert_eq!(files[1].path, dir.join("z-bottom.gbl"));
        assert_eq!(files[0].source.adapter, IoAdapter::GerberDirectory);
        assert_eq!(files[0].source.role, IoRole::GerberLayer);
        assert_eq!(
            files[0].source.origin.as_deref(),
            Some(dir.to_str().unwrap())
        );
        let _ = remove_dir_all(&dir);
    }

    /// An ordinary directory scan must leave nested artwork to tree discovery.
    #[test]
    fn discover_gerber_dir_skips_directory_nodes_and_non_matching_files() {
        let dir = std::env::temp_dir().join(format!("hyperdrc-io-dir-skip-{}", id()));
        let _ = remove_dir_all(&dir);
        create_dir_all(&dir).unwrap();
        write(dir.join("top-layer.gtl"), "%").unwrap();
        write(dir.join("README.md"), "notes").unwrap();
        create_dir_all(dir.join("subdir")).unwrap();
        write(dir.join("subdir").join("inner.gbr"), "nope").unwrap();

        let files = discover_gerber_dir(&dir).unwrap();

        assert_eq!(files.len(), 1);
        assert_eq!(files[0].path, dir.join("top-layer.gtl"));
        assert_eq!(files[0].source.role, IoRole::GerberLayer);
        let _ = remove_dir_all(&dir);
    }

    /// Keep the missing directory path in the listing failure.
    #[test]
    fn discover_gerber_dir_reports_read_error_when_directory_is_missing() {
        let dir = std::env::temp_dir().join(format!("hyperdrc-io-dir-missing-{}", id()));
        let _ = remove_dir_all(&dir);

        let err = discover_gerber_dir(&dir).unwrap_err().to_string();

        assert!(err.contains("failed to read Gerber directory"));
        assert!(err.contains(dir.to_string_lossy().as_ref()));
    }

    /// Route a mixed release inventory to the expected sidecar lists by name.
    #[test]
    fn package_sidecar_discovery_classifies_common_release_files() {
        let dir = std::env::temp_dir().join(format!("hyperdrc-sidecars-{}", id()));
        let _ = remove_dir_all(&dir);
        create_dir_all(&dir).unwrap();
        for name in [
            "board-top.gtl",
            "board.drl",
            "ipc356.ipc",
            "project_bom.csv",
            "project_cpl.csv",
            "netlist.net",
            "fab_drawing.pdf",
            "fabrication_enclosure.sat",
            "assembly_drawing.pdf",
            "assembly_fixture.dwg",
            "fabrication_plot.ps",
            "assembly_plot.eps",
            "README.md",
            "panel_route.dxf",
            "panel_route.hpgl",
            "panel_route.sab",
            "ipc2581.xml",
            "odb_output.zip",
            "fixture_gencad.cad",
            "flying_probe_report.csv",
            "boundary_scan.svf",
            "board.step",
            "board.glb",
            "board.ply",
            "statistics.json",
            "top_render.png",
            "bottom_preview.tiff",
            "unrelated.log",
        ] {
            write(dir.join(name), "x").unwrap();
        }

        let sidecars = discover_package_sidecars(std::slice::from_ref(&dir)).unwrap();

        assert_eq!(sidecars.excellon_files.len(), 1);
        assert_eq!(sidecars.ipc356_files.len(), 1);
        assert_eq!(sidecars.bom_files.len(), 1);
        assert_eq!(sidecars.centroid_files.len(), 1);
        assert_eq!(sidecars.netlist_files.len(), 1);
        assert_eq!(sidecars.fab_drawing_files.len(), 3);
        assert_eq!(sidecars.assembly_drawing_files.len(), 3);
        assert_eq!(sidecars.readme_files.len(), 1);
        assert_eq!(sidecars.rout_drawing_files.len(), 3);
        assert_eq!(sidecars.manufacturing_handoff_files.len(), 11);
        assert_eq!(
            sidecars.bom_files[0].source.adapter,
            IoAdapter::GerberDirectory
        );
        assert_eq!(sidecars.bom_files[0].source.role, IoRole::BomFile);
        assert_eq!(
            sidecars.bom_files[0].source.origin.as_deref(),
            Some(dir.to_str().unwrap())
        );
        let _ = remove_dir_all(dir);
    }

    /// Classify JSON and spreadsheet paths without requiring parseable contents.
    #[test]
    fn package_sidecar_discovery_classifies_structured_table_files() {
        let dir = std::env::temp_dir().join(format!("hyperdrc-structured-sidecars-{}", id()));
        let _ = remove_dir_all(&dir);
        create_dir_all(&dir).unwrap();
        write(dir.join("project_bom.json"), "[]").unwrap();
        write(dir.join("project_positions.xlsx"), "x").unwrap();
        write(dir.join("netlist.ods"), "x").unwrap();

        let sidecars = discover_package_sidecars(std::slice::from_ref(&dir)).unwrap();

        assert_eq!(sidecars.bom_files.len(), 1);
        assert_eq!(sidecars.centroid_files.len(), 1);
        assert_eq!(sidecars.netlist_files.len(), 1);
        let _ = remove_dir_all(dir);
    }

    /// Retain the converter input as origin for a drill in nested output.
    #[test]
    fn converted_sidecar_discovery_recurses_and_marks_conversion_origin() {
        let source = std::env::temp_dir().join(format!("hyperdrc-conv-source-{}", id()));
        let dir = std::env::temp_dir().join(format!("hyperdrc-conv-sidecars-{}", id()));
        let _ = remove_dir_all(&source);
        let _ = remove_dir_all(&dir);
        create_dir_all(&source).unwrap();
        create_dir_all(dir.join("nested")).unwrap();
        write(dir.join("nested").join("board.drl"), "M48\nMETRIC\nM30\n").unwrap();

        let sidecars =
            discover_package_sidecars_from_conversions(&[(source.clone(), dir.clone())]).unwrap();

        assert_eq!(sidecars.excellon_files.len(), 1);
        assert_eq!(
            sidecars.excellon_files[0].source.adapter,
            IoAdapter::Conversion
        );
        assert_eq!(
            sidecars.excellon_files[0].source.origin.as_deref(),
            Some(source.to_str().unwrap())
        );
        let _ = remove_dir_all(source);
        let _ = remove_dir_all(dir);
    }

    /// Gerber names take priority. Duplicate paths keep their archive order.
    #[test]
    fn archive_sidecars_preserve_origin_and_role_precedence() {
        let dir = tempfile::tempdir().unwrap();
        let nested = dir.path().join("layers");
        create_dir_all(&nested).unwrap();
        write(nested.join("gerber_bom.csv"), "").unwrap();
        let bom = nested.join("BOM_placement.csv");
        write(&bom, "").unwrap();
        let packages = ["z.zip", "a.zip"].map(|name| (PathBuf::from(name), dir.path().to_owned()));
        let files = super::discover_package_sidecars_from_archives(&packages).unwrap();
        assert!(files.centroid_files.is_empty());
        assert_eq!(files.bom_files.len(), 2);
        for (entry, origin) in files.bom_files.iter().zip(["z.zip", "a.zip"]) {
            assert_eq!(entry.path, bom);
            assert_eq!(entry.source.adapter, IoAdapter::PackageArchive);
            assert_eq!(entry.source.origin.as_deref(), Some(origin));
            assert_eq!(entry.source.role, IoRole::BomFile);
        }
    }

    /// Accept bare artwork keywords but require an actual extension for suffixes.
    #[test]
    fn gerber_path_detection_handles_keyword_only_matches_and_rejects_obvious_false_positives() {
        assert!(is_gerber_path(&PathBuf::from("TopCopper_layer")));
        assert!(is_gerber_path(&PathBuf::from("top-copper")));
        assert!(is_gerber_path(&PathBuf::from("outline_bottom")));
        assert!(is_gerber_path(&PathBuf::from("soldermask-top")));
        assert!(is_gerber_path(&PathBuf::from("solderpaste-bottom")));
        assert!(is_gerber_path(&PathBuf::from("silkscreen_top")));
        assert!(!is_gerber_path(&PathBuf::from("readme.gbr.backup")));
        assert!(!is_gerber_path(&PathBuf::from("readme.txt")));
        assert!(!is_gerber_path(&PathBuf::from(".gbr")));
    }

    /// Verify the serialized role and converter history as well as display paths.
    #[test]
    fn source_record_serializes_paths_as_display_strings() {
        let source = SourceRecord::new(
            IoAdapter::Conversion,
            IoRole::GerberLayer,
            PathBuf::from("top.gbr"),
            Some(PathBuf::from("board.kicad_pcb")),
        )
        .with_transformation_context(
            Some("hyperdrc-input-v1:abcd".to_string()),
            vec!["kicad-cli pcb export gerbers board.kicad_pcb".to_string()],
        );

        assert_eq!(source.path, "top.gbr");
        assert_eq!(source.origin.as_deref(), Some("board.kicad_pcb"));
        assert_eq!(
            source.source_hash.as_deref(),
            Some("hyperdrc-input-v1:abcd")
        );
        assert_eq!(source.transformation_history.len(), 1);
        assert_eq!(
            serde_json::to_value(&source).unwrap(),
            serde_json::json!({
                "adapter": "conversion",
                "role": "gerber-layer",
                "path": "top.gbr",
                "origin": "board.kicad_pcb",
                "source_hash": "hyperdrc-input-v1:abcd",
                "transformation_history": ["kicad-cli pcb export gerbers board.kicad_pcb"]
            })
        );
    }
}
