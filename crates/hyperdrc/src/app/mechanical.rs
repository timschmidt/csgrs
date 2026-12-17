//! Diagnostic evidence from mechanical sidecars.
//!
//! Read whole files. Count records and compare source coordinates without
//! applying units, scene transforms, weights or topology. No geometry from
//! these files participates in the board predicates or clearance checks.
//! File size, total arithmetic work and temporary storage are unbounded.

use std::path::Path;

use hyperreal::{Problem, Rational};

use super::json_table::Value;
use crate::report::{Diagnostic, Severity};

/// Attach one machine-readable warning to the original report source.
fn warning(source: &str, code: &str, line: Option<usize>, message: String) -> Diagnostic {
    Diagnostic {
        source: source.to_owned(),
        line,
        severity: Severity::Warning,
        code: format!("manufacturing-handoff::{code}"),
        message,
    }
}

/// Keep file presence and the reported source even when a reader fails.
/// STEPZ and U3D have presence evidence only. An unreadable payload has
/// its own warning and cannot supply counts or vertex extrema.
pub(super) fn mechanical_3d_handoff_diagnostics(
    path: &Path,
    source: &str,
    extension: &str,
) -> Vec<Diagnostic> {
    let size = std::fs::metadata(path)
        .map(|m| format!(" ({} bytes)", m.len()))
        .unwrap_or_default();
    let label = mechanical_3d_label(extension);
    let mut reports = vec![warning(
        source,
        "mechanical-3d-present",
        None,
        format!(
            "{label} mechanical handoff is present{size}. HyperDRC records provenance without importing enclosure, B-rep, mesh, collision or GD&T semantics"
        ),
    )];
    let result = match extension {
        "step" | "stp" => std::fs::read_to_string(path).map(|text| step_summary(&text, source)),
        "stl" => std::fs::read(path).map(|bytes| stl_summary(&bytes, source)),
        "obj" => std::fs::read_to_string(path).map(|text| obj_summary(&text, source)),
        "ply" => std::fs::read_to_string(path).map(|text| ply_summary(&text, source)),
        "glb" => std::fs::read(path).map(|bytes| glb_summary(&bytes, source)),
        "gltf" => std::fs::read_to_string(path).map(|text| gltf_summary(&text, source)),
        _ => return reports,
    };
    match result {
        Ok(summary) => reports.extend(summary),
        Err(error) => {
            let kind = if extension == "stp" {
                "step"
            } else {
                extension
            };
            reports.push(warning(
                source,
                &format!("{kind}-unreadable"),
                None,
                format!("{label} mechanical handoff file could not be read: {error}"),
            ))
        }
    }
    reports
}

/// Select the human-readable family for the file warning.
fn mechanical_3d_label(extension: &str) -> &'static str {
    match extension {
        "step" | "stp" | "stepz" => "STEP/STEPZ",
        "stl" => "STL mesh",
        "obj" => "OBJ mesh",
        "ply" => "PLY mesh",
        "glb" | "gltf" => "glTF/GLB mesh",
        "u3d" => "U3D mesh",
        _ => "3D mechanical",
    }
}

/// Lines containing each class of STEP text marker. Classes can overlap.
#[derive(Default)]
struct StepTextSummary {
    /// PRODUCT or PRODUCT_DEFINITION calls on a line.
    product_count: usize,
    /// Assembly usage markers on a line.
    assembly_count: usize,
    /// Solid or advanced B-rep representation markers on a line.
    solid_count: usize,
    /// Face and face-bound markers on a line.
    face_count: usize,
    /// Open or closed shell markers on a line.
    shell_count: usize,
    /// Curve, circle, ellipse or line markers on a line.
    curve_count: usize,
    /// Axis placements or Cartesian points on a line.
    placement_count: usize,
    /// SI or conversion-based unit markers on a line.
    unit_count: usize,
    /// Shape or geometrically bounded representation markers on a line.
    shape_representation_count: usize,
    /// Dimensional or measure-item markers on a line.
    dimension_count: usize,
    /// Geometric, value or plus-minus tolerance markers on a line.
    tolerance_count: usize,
}

/// Count matching lines once per class using case-insensitive substring tests.
/// Comments and strings can match. Multiple entities may share a line.
fn step_text_summary(text: &str) -> StepTextSummary {
    let mut summary = StepTextSummary::default();
    for line in text.lines() {
        let upper = line.to_ascii_uppercase();
        if upper.contains("PRODUCT(") || upper.contains("PRODUCT_DEFINITION(") {
            summary.product_count += 1;
        }
        if upper.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE")
            || upper.contains("ASSEMBLY_COMPONENT_USAGE")
        {
            summary.assembly_count += 1;
        }
        if upper.contains("MANIFOLD_SOLID_BREP")
            || upper.contains("ADVANCED_BREP_SHAPE_REPRESENTATION")
            || upper.contains("BREP_WITH_VOIDS")
        {
            summary.solid_count += 1;
        }
        if upper.contains("ADVANCED_FACE") || upper.contains("FACE_BOUND") {
            summary.face_count += 1;
        }
        if upper.contains("CLOSED_SHELL") || upper.contains("OPEN_SHELL") {
            summary.shell_count += 1;
        }
        if upper.contains("B_SPLINE_CURVE")
            || upper.contains("CIRCLE(")
            || upper.contains("ELLIPSE(")
            || upper.contains("LINE(")
            || upper.contains("TRIMMED_CURVE")
        {
            summary.curve_count += 1;
        }
        if upper.contains("AXIS2_PLACEMENT") || upper.contains("CARTESIAN_POINT") {
            summary.placement_count += 1;
        }
        if upper.contains("SI_UNIT") || upper.contains("CONVERSION_BASED_UNIT") {
            summary.unit_count += 1;
        }
        if upper.contains("SHAPE_REPRESENTATION")
            || upper.contains("GEOMETRICALLY_BOUNDED")
            || upper.contains("MANIFOLD_SURFACE_SHAPE_REPRESENTATION")
        {
            summary.shape_representation_count += 1;
        }
        if upper.contains("DIMENSIONAL_SIZE")
            || upper.contains("DIMENSIONAL_LOCATION")
            || upper.contains("MEASURE_REPRESENTATION_ITEM")
        {
            summary.dimension_count += 1;
        }
        if upper.contains("GEOMETRIC_TOLERANCE")
            || upper.contains("TOLERANCE_VALUE")
            || upper.contains("PLUS_MINUS_TOLERANCE")
        {
            summary.tolerance_count += 1;
        }
    }
    summary
}

/// Report marker frequencies without claiming to have parsed STEP entities.
fn step_summary(text: &str, source: &str) -> Vec<Diagnostic> {
    let summary = step_text_summary(text);
    vec![warning(
        source,
        "step-summary",
        None,
        format!(
            "STEP matching lines: products={}, assemblies={}, solids={}, faces={}, shells={}, curves={}, placements={}, units={}, shape-representations={}, dimensions={}, tolerances={}. Review against mechanical constraints until full STEP import is implemented",
            summary.product_count,
            summary.assembly_count,
            summary.solid_count,
            summary.face_count,
            summary.shell_count,
            summary.curve_count,
            summary.placement_count,
            summary.unit_count,
            summary.shape_representation_count,
            summary.dimension_count,
            summary.tolerance_count
        ),
    )]
}

/// The first reason a bounding box cannot be published. Counts remain
/// independently useful even when the position data is incomplete.
struct Issue {
    /// Suffix for the format-specific diagnostic code.
    code: &'static str,
    /// One-based source line when a particular record caused the failure.
    line: Option<usize>,
    /// Reason the source evidence was insufficient.
    reason: &'static str,
}

impl Issue {
    /// Report malformed syntax, missing coordinates or nonfinite spellings.
    fn vertex(line: usize) -> Self {
        Self {
            code: "invalid-vertex",
            line: Some(line),
            reason: "expected a complete position with finite decimal coordinates",
        }
    }

    /// A missing or ambiguous declaration prevents identification of vertex rows.
    fn layout(line: Option<usize>) -> Self {
        Self {
            code: "invalid-layout",
            line,
            reason: "expected a single vertex element with unique scalar x, y and z properties",
        }
    }
}

/// Compare rational values while retaining the source text for display.
/// This avoids both rounding and expanding scientific notation for output.
#[derive(Clone)]
struct Coordinate<'a> {
    /// Signed decimal with optional exponent, borrowed from the file.
    text: &'a str,
    /// Exact ordering key for this token.
    value: Rational,
}

impl<'a> Coordinate<'a> {
    /// Exclude fraction syntax and retain a distinct refusal if the power
    /// of ten exceeds the exact parser's expansion allowance.
    fn read(text: &'a str, line: usize) -> Result<Self, Issue> {
        if text.contains('/') {
            return Err(Issue::vertex(line));
        }
        let value = text.parse().map_err(|error| match error {
            Problem::Exhausted => Issue {
                code: "number-unavailable",
                line: Some(line),
                reason: "exact coordinate construction failed (Exhausted)",
            },
            _ => Issue::vertex(line),
        })?;
        Ok(Self { text, value })
    }

    /// Stop on the first failed axis before expanding later exponents.
    fn point([x, y, z]: [&'a str; 3], line: usize) -> Result<[Self; 3], Issue> {
        Ok([
            Self::read(x, line)?,
            Self::read(y, line)?,
            Self::read(z, line)?,
        ])
    }

    /// Retain the six-place display for short fixed decimals without
    /// truncating longer spellings or changing an exponent.
    fn display(&self) -> String {
        if self.text.contains(['e', 'E']) {
            return self.text.to_owned();
        }
        let (whole, decimals) = self.text.split_once('.').unwrap_or((self.text, ""));
        format!("{whole}.{decimals:0<6}")
    }
}

/// Extrema of all positions read so far. A failed update invalidates the
/// entire result, even when earlier rows supplied all three axes.
struct Bounds<'a> {
    /// Smallest source coordinate on each axis in x, y, z order.
    min: [Coordinate<'a>; 3],
    /// Largest source coordinate on each axis in x, y, z order.
    max: [Coordinate<'a>; 3],
}

/// Empty input, an accumulated box, or the first refusal.
type Positions<'a> = Result<Option<Bounds<'a>>, Issue>;

/// Add one complete position. Keep the earliest spelling on exact ties.
fn include<'a>(bounds: &mut Positions<'a>, xyz: [&'a str; 3], line: usize) {
    let Ok(slot) = bounds else { return };
    let point = match Coordinate::point(xyz, line) {
        Ok(point) => point,
        Err(issue) => {
            *bounds = Err(issue);
            return;
        }
    };
    if let Some(b) = slot {
        for (axis, coordinate) in point.into_iter().enumerate() {
            if coordinate.value < b.min[axis].value {
                b.min[axis] = coordinate;
            } else if coordinate.value > b.max[axis].value {
                b.max[axis] = coordinate;
            }
        }
    } else {
        *slot = Some(Bounds {
            min: point.clone(),
            max: point,
        });
    }
}

/// Attach exact extrema to the count summary or explain why no bounds
/// were published. Empty position sequences have no extrema.
fn mesh_summary(
    source: &str,
    kind: &str,
    counts: String,
    bounds: Positions<'_>,
) -> Vec<Diagnostic> {
    let display = match &bounds {
        Ok(Some(b)) => format!(
            "{}..{}",
            b.min.each_ref().map(Coordinate::display).join(","),
            b.max.each_ref().map(Coordinate::display).join(",")
        ),
        _ => "<missing>".to_owned(),
    };
    let mut reports = vec![warning(
        source,
        &format!("{kind}-summary"),
        None,
        format!("{counts} bounds={display}"),
    )];
    if let Err(issue) = bounds {
        reports.push(warning(
            source,
            &format!("{kind}-{}", issue.code),
            issue.line,
            format!(
                "{} vertex bounds withheld because {}",
                kind.to_ascii_uppercase(),
                issue.reason
            ),
        ));
    }
    reports
}

/// Recognize complete binary records before considering a text header.
/// The 80-byte name is arbitrary. Binary positions are not decoded. The
/// 32-bit count and both derived sizes fit in u64, even on 32-bit hosts.
fn stl_summary(bytes: &[u8], source: &str) -> Vec<Diagnostic> {
    let count = bytes
        .get(80..84)
        .and_then(|word| word.try_into().ok())
        .map(u32::from_le_bytes)
        .map(u64::from);
    if let Some(n) = count
        && 84 + 50 * n == bytes.len() as u64
    {
        return mesh_summary(
            source,
            "stl",
            format!(
                "STL mesh parser evidence: ascii=false triangles={n} facets=0 vertices={}",
                n * 3
            ),
            Ok(None),
        );
    }
    if let Ok(text) = std::str::from_utf8(bytes)
        && !text.contains('\0')
        && text.split_ascii_whitespace().next() == Some("solid")
    {
        return ascii_stl_summary(text, source);
    }
    let mut reports = mesh_summary(
        source,
        "stl",
        "STL mesh parser evidence: ascii=false triangles=<missing> facets=0 vertices=<missing>"
            .into(),
        Ok(None),
    );
    let (code, message) = match count {
        Some(n) => (
            "stl-length-mismatch",
            format!(
                "STL declares {n} triangles requiring {} bytes, found {}",
                84 + 50 * n,
                bytes.len()
            ),
        ),
        None => (
            "stl-invalid-header",
            "Missing STL header or triangle count".into(),
        ),
    };
    reports.push(warning(source, code, None, message));
    reports
}

/// Count facet and vertex records. Require three positions per closed
/// facet for bounds. No validation of normals, loops or manifoldness.
fn ascii_stl_summary(text: &str, source: &str) -> Vec<Diagnostic> {
    let (mut facets, mut vertices) = (0usize, 0usize);
    let mut open = None;
    let mut bounds = Ok(None);
    for (index, row) in text.lines().enumerate() {
        let line = index + 1;
        let mut fields = row.split_ascii_whitespace();
        match fields.next() {
            Some("facet") => {
                facets += 1;
                if open.replace((line, vertices)).is_some() && bounds.is_ok() {
                    bounds = Err(Issue::vertex(line));
                }
            }
            Some("vertex") => {
                vertices += 1;
                if bounds.is_ok() {
                    match (fields.next(), fields.next(), fields.next(), fields.next()) {
                        (Some(x), Some(y), Some(z), None) if open.is_some() => {
                            include(&mut bounds, [x, y, z], line)
                        }
                        _ => bounds = Err(Issue::vertex(line)),
                    }
                }
            }
            Some("endfacet") => {
                let complete = open.take().is_some_and(|(_, start)| vertices - start == 3);
                if !complete && bounds.is_ok() {
                    bounds = Err(Issue::vertex(line));
                }
            }
            _ => {}
        }
    }
    if let Some((line, _)) = open
        && bounds.is_ok()
    {
        bounds = Err(Issue::vertex(line));
    }
    mesh_summary(
        source,
        "stl",
        format!(
            "STL mesh parser evidence: ascii=true triangles=<missing> facets={facets} vertices={vertices}"
        ),
        bounds,
    )
}

/// Count whitespace-delimited OBJ records. Only the first three fields
/// of each v record participate. Additional weights or colors, face
/// references and texture coordinates do not adjust the position box.
fn obj_summary(text: &str, source: &str) -> Vec<Diagnostic> {
    let (mut objects, mut groups, mut vertices, mut textures) = (0usize, 0usize, 0usize, 0usize);
    let (mut normals, mut faces, mut materials) = (0usize, 0usize, 0usize);
    let mut bounds = Ok(None);
    for (index, row) in text.lines().enumerate() {
        let mut fields = row.split_ascii_whitespace();
        match fields.next() {
            Some("o") => objects += 1,
            Some("g") => groups += 1,
            Some("v") => {
                vertices += 1;
                if bounds.is_ok() {
                    match (fields.next(), fields.next(), fields.next()) {
                        (Some(x), Some(y), Some(z)) => include(&mut bounds, [x, y, z], index + 1),
                        _ => bounds = Err(Issue::vertex(index + 1)),
                    }
                }
            }
            Some("vt") => textures += 1,
            Some("vn") => normals += 1,
            Some("f") => faces += 1,
            Some("usemtl" | "mtllib") => materials += 1,
            _ => {}
        }
    }
    mesh_summary(
        source,
        "obj",
        format!(
            "OBJ mesh parser evidence: objects={objects} groups={groups} vertices={vertices} texture-vertices={textures} normals={normals} faces={faces} materials={materials}"
        ),
        bounds,
    )
}

/// Storage occupied by one declared property in a vertex row.
enum Property {
    /// Scalar position at the given Cartesian axis index.
    Axis(
        /// Zero for x, one for y, two for z.
        usize,
    ),
    /// One uninterpreted token.
    Scalar,
    /// A count followed by that many uninterpreted tokens.
    List,
}

/// Evidence from the PLY header. All counts are declarations, even when
/// the payload is unavailable. Keep only the schema needed for positions.
#[derive(Default)]
struct PlyHeader {
    /// First token after format, normalized to lowercase.
    format: Option<String>,
    /// Number of rows before the vertex element.
    preceding: usize,
    /// Number of vertex records requested by the header.
    vertices: Option<usize>,
    /// Declared number of face records if present.
    faces: Option<usize>,
    /// Property lines encountered through the end of the header or the first error.
    properties: usize,
    /// Vertex columns in declaration order.
    columns: Vec<Property>,
}

impl PlyHeader {
    /// Consume through end_header. Require one format and vertex element.
    /// Other elements contribute row offsets but never coordinate columns.
    /// A malformed header leaves only the declarations read up to the error.
    fn read<'a>(&mut self, rows: &mut impl Iterator<Item = (usize, &'a str)>) -> Result<(), Issue> {
        let mut vertex = false;
        let mut axes = [false; 3];
        for (index, row) in rows {
            let lower = row.to_ascii_lowercase();
            let tokens = lower.split_ascii_whitespace().collect::<Vec<_>>();
            let invalid = || Issue::layout(Some(index + 1));
            if index == 0 && tokens != ["ply"] {
                return Err(invalid());
            }
            match tokens.as_slice() {
                ["format", name, ..] if self.format.is_none() => {
                    self.format = Some((*name).to_owned())
                }
                ["element", name, count] => {
                    let count = count.parse::<usize>().map_err(|_| invalid())?;
                    vertex = *name == "vertex";
                    if vertex {
                        if self.vertices.is_some() {
                            return Err(invalid());
                        }
                        self.vertices = Some(count);
                    } else {
                        if self.vertices.is_none() {
                            self.preceding =
                                self.preceding.checked_add(count).ok_or_else(invalid)?;
                        }
                        if *name == "face" {
                            self.faces = Some(count);
                        }
                    }
                }
                ["property", fields @ ..] => {
                    self.properties += 1;
                    if !vertex {
                        continue;
                    }
                    let (list, name) = match fields {
                        ["list", _, _, name] => (true, *name),
                        [kind, name] if *kind != "list" => (false, *name),
                        _ => return Err(invalid()),
                    };
                    self.columns.push(
                        if let Some(axis) = ["x", "y", "z"].iter().position(|&n| n == name) {
                            if list || axes[axis] {
                                return Err(invalid());
                            }
                            axes[axis] = true;
                            Property::Axis(axis)
                        } else if list {
                            Property::List
                        } else {
                            Property::Scalar
                        },
                    );
                }
                ["end_header"] if self.format.is_some() && axes == [true; 3] => return Ok(()),
                ["format" | "element" | "end_header", ..] => return Err(invalid()),
                _ => {}
            }
        }
        Err(Issue::layout(None))
    }

    /// Locate exactly three position fields in a row. Scan past list
    /// payloads without allocating space or iterating beyond available data.
    fn coordinates<'a>(&self, row: &'a str) -> Option<[&'a str; 3]> {
        let mut xyz = [""; 3];
        let mut fields = row.split_ascii_whitespace();
        for property in &self.columns {
            let token = fields.next()?;
            match property {
                Property::Axis(i) => xyz[*i] = token,
                Property::Scalar => {}
                Property::List => {
                    let count = token.parse::<usize>().ok()?;
                    if count != 0 {
                        fields.nth(count - 1)?;
                    }
                }
            }
        }
        fields.next().is_none().then_some(xyz)
    }

    /// Interpret one line per element instance for ASCII payloads only.
    /// Require the complete vertex block. Do not check other elements,
    /// declared storage widths or the semantics of auxiliary properties.
    fn bounds<'a>(&mut self, text: &'a str) -> Positions<'a> {
        let mut rows = text.lines().enumerate();
        self.read(&mut rows)?;
        if self.format.as_deref() != Some("ascii") {
            return Err(Issue {
                code: "unsupported-format",
                line: None,
                reason: "only ASCII PLY positions are inspected",
            });
        }
        let mut vertices = rows.skip(self.preceding);
        let mut bounds = Ok(None);
        for _ in 0..self.vertices.ok_or_else(|| Issue::layout(None))? {
            let Some((index, row)) = vertices.next() else {
                return Err(Issue {
                    code: "missing-vertex",
                    line: None,
                    reason: "the file ended before all declared vertex rows",
                });
            };
            let line = index + 1;
            let xyz = self.coordinates(row).ok_or_else(|| Issue::vertex(line))?;
            include(&mut bounds, xyz, line);
            if bounds.is_err() {
                break;
            }
        }
        bounds
    }
}

/// Report declared element counts separately from the vertex bounds.
fn ply_summary(text: &str, source: &str) -> Vec<Diagnostic> {
    let mut header = PlyHeader::default();
    let bounds = header.bounds(text);
    let count = |n: Option<usize>| n.map_or_else(|| "<missing>".to_owned(), |n| n.to_string());
    mesh_summary(
        source,
        "ply",
        format!(
            "PLY header declarations: format={:?} vertices={} faces={} properties={} complete={}",
            header.format.as_deref().unwrap_or("unknown"),
            count(header.vertices),
            count(header.faces),
            header.properties,
            !matches!(&bounds, Err(issue) if issue.code == "invalid-layout")
        ),
        bounds,
    )
}

/// Inspect the 12-byte GLB prefix and compare the declared and actual
/// lengths. Neither the version nor the chunk layout is validated.
fn glb_summary(bytes: &[u8], source: &str) -> Vec<Diagnostic> {
    let Some(header) = bytes.get(..12).filter(|h| h.starts_with(b"glTF")) else {
        return vec![warning(
            source,
            "glb-invalid-header",
            None,
            "GLB mechanical handoff header could not be parsed".into(),
        )];
    };
    let version = u32::from_le_bytes([header[4], header[5], header[6], header[7]]);
    let length = u32::from_le_bytes([header[8], header[9], header[10], header[11]]);
    let mut reports = vec![warning(
        source,
        "glb-summary",
        None,
        format!(
            "GLB mesh parser evidence: version={version} declared-length={length} bytes={}",
            bytes.len()
        ),
    )];
    if length as usize != bytes.len() {
        reports.push(warning(
            source,
            "glb-length-mismatch",
            None,
            format!("GLB declares {length} bytes, found {}", bytes.len()),
        ));
    }
    reports
}

/// Count glTF object arrays and nested primitives only. An absent array
/// contributes zero. Reject other shapes instead of reporting false zeros.
/// No asset version, references, buffers or scene transforms are checked.
fn gltf_counts(value: &Value<'_>) -> Option<String> {
    /// An optional array must contain only objects when present.
    fn objects<'a>(root: &'a Value<'a>, name: &str) -> Option<&'a [Value<'a>]> {
        let Value::Object { fields, .. } = root else {
            return None;
        };
        match fields.get(name) {
            None => Some(&[]),
            Some(Value::Array(rows)) if rows.iter().all(|v| matches!(v, Value::Object { .. })) => {
                Some(rows)
            }
            _ => None,
        }
    }
    let meshes = objects(value, "meshes")?;
    let mut primitives = 0;
    for mesh in meshes {
        primitives += objects(mesh, "primitives")?.len();
    }
    Some(format!(
        "glTF parser evidence: scenes={} nodes={} meshes={} materials={} buffers={} buffer-views={} accessors={} images={} primitives={primitives}",
        objects(value, "scenes")?.len(),
        objects(value, "nodes")?.len(),
        meshes.len(),
        objects(value, "materials")?.len(),
        objects(value, "buffers")?.len(),
        objects(value, "bufferViews")?.len(),
        objects(value, "accessors")?.len(),
        objects(value, "images")?.len()
    ))
}

/// Require unique decoded JSON names and distinguish malformed input
/// from a JSON document outside the array-based inventory.
fn gltf_summary(text: &str, source: &str) -> Vec<Diagnostic> {
    vec![match Value::parse(text.as_bytes()) {
        Ok(value) => match gltf_counts(&value) {
            Some(counts) => warning(source, "gltf-summary", None, counts),
            None => warning(
                source,
                "gltf-invalid-structure",
                None,
                "Expected a glTF object with arrays of objects for counted fields".into(),
            ),
        },
        Err(error) => warning(
            source,
            "gltf-invalid-json",
            None,
            format!("glTF mechanical handoff JSON could not be parsed: {error}"),
        ),
    }]
}
