//! Wavefront OBJ import and export for native Hypermesh triangles.

use super::{IoError, decimal_f64, finite_f64, single_line_metadata, triangulate_planar_face};
use crate::context::GeometryDecisions;
use crate::{GeometryContext, GeometryOutcome};
use hyperlattice::{Point3, Real};
use hypermesh::{Triangle, TriangleMesh};
#[cfg(feature = "attributed")]
use std::collections::HashMap;
use std::io::{BufRead, Write};

/// Adds a one-based source line to a text-only parse or triangulation diagnostic.
fn malformed(line: usize, message: impl std::fmt::Display) -> IoError {
    IoError::MalformedInput(format!("OBJ line {line}: {message}"))
}

/// Parses a scalar exactly, including decimal exponents, retaining errors as text.
fn parse_real(text: &str, line: usize) -> Result<Real, IoError> {
    text.parse().map_err(|error| malformed(line, error))
}

/// Resolves the position part of a face token against vertices already read.
///
/// Positive indices are one-based and negative indices count backward. Zero,
/// forward references and values outside `isize` fail. Slash suffixes are ignored.
fn parse_index(text: &str, position_count: usize, line: usize) -> Result<usize, IoError> {
    let head = text.split('/').next().unwrap_or_default();
    let raw = head
        .parse::<isize>()
        .map_err(|error| malformed(line, format!("invalid face index: {error}")))?;
    let index = if raw > 0 {
        usize::try_from(raw - 1).ok()
    } else if raw < 0 {
        position_count.checked_sub(raw.unsigned_abs())
    } else {
        None
    };
    index
        .filter(|index| *index < position_count)
        .ok_or_else(|| malformed(line, "face index is outside the position array"))
}

#[cfg(feature = "attributed")]
/// Resolves an optional third slash field against normals already read.
///
/// Uses OBJ's positive/negative indexing and rejects a fourth field. The texture
/// field is ignored; an absent or empty normal field yields `None`.
fn parse_optional_normal_index(
    text: &str,
    normal_count: usize,
    line: usize,
) -> Result<Option<usize>, IoError> {
    let mut fields = text.split('/');
    let _ = fields.next();
    let _ = fields.next();
    let normal = fields.next();
    if fields.next().is_some() {
        return Err(malformed(line, "face token has too many index fields"));
    }
    let Some(raw) = normal.filter(|raw| !raw.is_empty()) else {
        return Ok(None);
    };
    let raw = raw
        .parse::<isize>()
        .map_err(|error| malformed(line, format!("invalid normal index: {error}")))?;
    let index = if raw > 0 {
        usize::try_from(raw - 1).ok()
    } else if raw < 0 {
        normal_count.checked_sub(raw.unsigned_abs())
    } else {
        None
    };
    index
        .filter(|index| *index < normal_count)
        .map(Some)
        .ok_or_else(|| malformed(line, "normal index is outside the normal array"))
}

/// Attach the face record's line to native failures. Local face shape
/// errors use the same textual diagnosis as invalid indices.
fn triangulate_face(
    positions: &[Point3],
    face: &[usize],
    line: usize,
    decisions: &GeometryDecisions,
) -> Result<Vec<Triangle>, IoError> {
    triangulate_planar_face(positions, face, "OBJ", decisions).map_err(|error| match error {
        IoError::Construction { format, source, .. } => IoError::Construction {
            format,
            line: Some(line),
            source,
        },
        IoError::Geometry { .. } => malformed(line, error),
        other => other,
    })
}

/// Import OBJ vertex and face records into native triangle geometry.
///
/// Uses strict decisions via [`from_obj_with_context`] and returns only geometry;
/// its embedded qualification remains, but the separate outcome is consumed.
pub fn from_obj<R: BufRead>(reader: R) -> Result<TriangleMesh, IoError> {
    from_obj_with_context(reader, GeometryContext::STRICT).map(GeometryOutcome::into_value)
}

/// Import OBJ geometry with the selected triangulation policy and aggregate certainty.
///
/// Reads exact scalar text from the first three `v` fields and retains all such
/// positions. Extra vertex fields, all records other than `v`/`f`, and texture or
/// normal index suffixes are ignored. Comments begin at `#`. Face indices refer
/// only to positions already read, using positive one-based or negative indexing.
///
/// Three-corner faces pass through after index checks. Larger faces use the
/// shared support/projection triangulator, including fan triangulation for
/// nonplanar faces. This does not validate a closed or nondegenerate solid.
/// Empty input is accepted. The outcome records local predicate certainty;
/// imported geometry still has missing source-history qualification.
/// Native polygon failures retain their cause and one-based face line
/// in [`IoError::Construction`]. Stream errors use [`IoError::StdIo`].
pub fn from_obj_with_context<R: BufRead>(
    reader: R,
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, IoError> {
    let decisions = GeometryDecisions::new(context);
    let mut positions = Vec::new();
    let mut triangles = Vec::new();
    for (line_index, line) in reader.lines().enumerate() {
        let line_number = line_index + 1;
        let line = line?;
        let line = line.split('#').next().unwrap_or_default().trim();
        let mut fields = line.split_whitespace();
        match fields.next() {
            Some("v") => {
                let values = fields.collect::<Vec<_>>();
                if values.len() < 3 {
                    return Err(malformed(line_number, "vertex needs x y z"));
                }
                positions.push(Point3::new(
                    parse_real(values[0], line_number)?,
                    parse_real(values[1], line_number)?,
                    parse_real(values[2], line_number)?,
                ));
            },
            Some("f") => {
                let face = fields
                    .map(|field| parse_index(field, positions.len(), line_number))
                    .collect::<Result<Vec<_>, _>>()?;
                triangles.extend(triangulate_face(
                    &positions,
                    &face,
                    line_number,
                    &decisions,
                )?);
            },
            _ => {},
        }
    }
    Ok(decisions.finish_mesh(TriangleMesh::new(positions, triangles)))
}

/// Imports OBJ geometry with an optional per-position authored-normal sidecar.
///
/// Position/normal pairs are indexed independently at the file boundary and
/// collapsed into the thin [`crate::AttributedMesh`] carrier. Core modeling
/// continues to consume only the returned native geometry.
/// Uses strict decisions through [`from_obj_attributed_with_context`] and consumes
/// the separate outcome while retaining geometry qualification.
#[cfg(feature = "attributed")]
pub fn from_obj_attributed<R: BufRead>(
    reader: R,
) -> Result<crate::AttributedMesh<()>, IoError> {
    from_obj_attributed_with_context(reader, GeometryContext::STRICT)
        .map(GeometryOutcome::into_value)
}

/// Import OBJ geometry and authored normals using the selected triangulation policy.
///
/// Shares the geometry parsing and triangulation rules of [`from_obj_with_context`],
/// adding three-component `vn` records and optional third-field normal indices.
/// Emitted position/normal pairs share slots; different normal indices split
/// positions, and unused source vertices are omitted. If a position appears
/// repeatedly in one face, its first corner's normal selection is used.
///
/// If any face corner lacks a normal, the entire normal sidecar is omitted,
/// although the position splits remain. Supplied normals are copied without
/// checking unit length or agreement with the surface. An eager graphics-buffer
/// attempt caches success but ignores failure, so successful import is not proof
/// that graphics conversion will succeed. Geometry retains missing source history
/// and local predicate qualification; per-triangle metadata is `()`.
#[cfg(feature = "attributed")]
pub fn from_obj_attributed_with_context<R: BufRead>(
    reader: R,
    context: GeometryContext,
) -> Result<GeometryOutcome<crate::AttributedMesh<()>>, IoError> {
    let decisions = GeometryDecisions::new(context);
    let mut source_positions = Vec::new();
    let mut source_normals = Vec::new();
    let mut positions = Vec::new();
    let mut authored_normals = Vec::new();
    let mut triangles = Vec::new();
    let mut position_normal_slots = HashMap::<(usize, Option<usize>), usize>::new();
    let mut all_corners_have_normals = true;

    for (line_index, line) in reader.lines().enumerate() {
        let line_number = line_index + 1;
        let line = line?;
        let line = line.split('#').next().unwrap_or_default().trim();
        let mut fields = line.split_whitespace();
        match fields.next() {
            Some("v") => {
                let values = fields.collect::<Vec<_>>();
                if values.len() < 3 {
                    return Err(malformed(line_number, "vertex needs x y z"));
                }
                source_positions.push(Point3::new(
                    parse_real(values[0], line_number)?,
                    parse_real(values[1], line_number)?,
                    parse_real(values[2], line_number)?,
                ));
            },
            Some("vn") => {
                let values = fields.collect::<Vec<_>>();
                if values.len() != 3 {
                    return Err(malformed(line_number, "normal needs x y z"));
                }
                source_normals.push(hyperlattice::Vector3::from_xyz(
                    parse_real(values[0], line_number)?,
                    parse_real(values[1], line_number)?,
                    parse_real(values[2], line_number)?,
                ));
            },
            Some("f") => {
                let corners = fields
                    .map(|field| {
                        Ok((
                            parse_index(field, source_positions.len(), line_number)?,
                            parse_optional_normal_index(
                                field,
                                source_normals.len(),
                                line_number,
                            )?,
                        ))
                    })
                    .collect::<Result<Vec<_>, IoError>>()?;
                all_corners_have_normals &= corners.iter().all(|(_, normal)| normal.is_some());
                let face = corners
                    .iter()
                    .map(|(position, _)| *position)
                    .collect::<Vec<_>>();
                let face_triangles =
                    triangulate_face(&source_positions, &face, line_number, &decisions)?;
                let normal_for_position = |position| {
                    corners
                        .iter()
                        .find_map(|(candidate, normal)| {
                            (*candidate == position).then_some(*normal)
                        })
                        .flatten()
                };
                for triangle in face_triangles {
                    let mut remapped = [0; 3];
                    for (corner, position) in triangle.indices().into_iter().enumerate() {
                        let normal = normal_for_position(position);
                        remapped[corner] = *position_normal_slots
                            .entry((position, normal))
                            .or_insert_with(|| {
                                let slot = positions.len();
                                positions.push(source_positions[position].clone());
                                authored_normals.push(
                                    normal
                                        .map(|index| source_normals[index].clone())
                                        .unwrap_or_else(hyperlattice::Vector3::z),
                                );
                                slot
                            });
                    }
                    triangles.push(Triangle::new(remapped[0], remapped[1], remapped[2]));
                }
            },
            _ => {},
        }
    }

    let geometry = decisions.qualify_mesh(TriangleMesh::new(positions, triangles));
    let metadata = vec![(); geometry.triangles.len()];
    let attributed = crate::AttributedMesh::with_authored_normals(
        geometry,
        metadata,
        all_corners_have_normals.then_some(authored_normals),
    )
    .map_err(|error| IoError::construction("OBJ", error))?;
    let _ = attributed.exact_gpu_mesh_buffers();
    Ok(decisions.finish(attributed))
}

/// Export native triangle geometry as Wavefront OBJ.
///
/// Every triangle must reference existing positions. Coordinates are projected
/// to finite binary64 values and written as exact terminating decimals, so
/// reimport preserves that projection. Topology validation is a separate operation.
/// Invalid vertex references retain their native cause in [`IoError::Construction`].
///
/// Object names must contain neither control characters nor `#`. Metadata is
/// checked before all index references, then every stored position is projected,
/// including unused ones. Empty and open meshes are accepted. Normals, texture
/// coordinates, materials and source evidence are not serialized.
pub fn to_obj(mesh: &TriangleMesh, object_name: &str) -> Result<String, IoError> {
    let object_name = single_line_metadata(object_name, "OBJ", "object name")?;
    if object_name.contains('#') {
        return Err(IoError::InvalidMetadata {
            format: "OBJ",
            field: "object name",
        });
    }
    for triangle in mesh.triangles.iter().copied() {
        mesh.triangle_points(triangle)
            .map_err(|error| IoError::construction("OBJ", error))?;
    }
    let mut output = format!("# Generated by csgrs\no {object_name}\n");
    for point in mesh.positions.iter() {
        output.push_str(&format!(
            "v {} {} {}\n",
            decimal_f64(finite_f64(&point.x, "OBJ", "vertex x")?),
            decimal_f64(finite_f64(&point.y, "OBJ", "vertex y")?),
            decimal_f64(finite_f64(&point.z, "OBJ", "vertex z")?),
        ));
    }
    for triangle in mesh.triangles.iter() {
        let [a, b, c] = triangle.indices();
        output.push_str(&format!("f {} {} {}\n", a + 1, b + 1, c + 1));
    }
    Ok(output)
}

/// Write OBJ text to an output stream.
///
/// Metadata, vertex references and finite-coordinate conversion are checked
/// before writing the serialized text.
/// Conversion errors leave the writer untouched. An I/O error may leave partial
/// output; this function does not flush or roll back the stream.
pub fn write_obj<W: Write>(
    mesh: &TriangleMesh,
    writer: &mut W,
    object_name: &str,
) -> Result<(), IoError> {
    writer.write_all(to_obj(mesh, object_name)?.as_bytes())?;
    Ok(())
}

#[cfg(test)]
/// OBJ scalar, polygon and optional authored-normal regression witnesses.
mod tests {
    use super::*;

    /// Six outward quads with eight positions and eight non-unit corner normals.
    const QUAD_CUBE: &[u8] = br#"v -1 -1 -1
v 1 -1 -1
v 1 1 -1
v -1 1 -1
v -1 -1 1
v 1 -1 1
v 1 1 1
v -1 1 1
vn -1 -1 -1
vn 1 -1 -1
vn 1 1 -1
vn -1 1 -1
vn -1 -1 1
vn 1 -1 1
vn 1 1 1
vn -1 1 1
f 1//1 4//4 3//3 2//2
f 5//5 6//6 7//7 8//8
f 1//1 2//2 6//6 5//5
f 2//2 3//3 7//7 6//6
f 3//3 4//4 8//8 7//7
f 4//4 1//1 5//5 8//8
"#;

    #[test]
    /// Checks triangle-count preservation through a cube export/import.
    fn cube_round_trips() {
        let cube = crate::solid::cube(Real::from(2_u8)).expect("valid primitive fixture");
        let text = to_obj(&cube, "cube").unwrap();
        let imported = from_obj(text.as_bytes()).unwrap();
        assert_eq!(imported.triangles.len(), cube.triangles.len());
    }

    #[test]
    /// Checks exact decimal-exponent promotion and one resulting triangle.
    fn scientific_notation_is_promoted_exactly() {
        let imported =
            from_obj(b"v 7.78437e-005 0 0\nv 0 1e+0 0\nv 0 0 1E0\nf 1 2 3\n".as_slice())
                .expect("scientific OBJ coordinates");
        assert_eq!(
            imported.positions[0].x,
            "0.0000778437".parse::<Real>().unwrap()
        );
        assert_eq!(imported.triangles.len(), 1);
    }

    #[test]
    /// Checks the quad cube's counts and indexed edge closure after triangulation.
    fn arbitrary_polygon_fixture_triangulates_closed() {
        let imported = from_obj(QUAD_CUBE).expect("quad cube OBJ");
        assert_eq!(imported.positions.len(), 8);
        assert_eq!(imported.triangles.len(), 12);
        assert!(imported.has_paired_indexed_edges().unwrap());
    }

    #[test]
    #[cfg(feature = "attributed")]
    /// Checks sidecar and graphics row counts, without asserting normal unit length.
    fn authored_normals_stay_in_the_optional_sidecar() {
        let imported = from_obj_attributed(QUAD_CUBE).expect("attributed quad cube OBJ");
        assert_eq!(imported.geometry().positions.len(), 8);
        assert_eq!(imported.geometry().triangles.len(), 12);
        assert_eq!(
            imported
                .authored_normals()
                .expect("quad cube has authored normals")
                .len(),
            8
        );
        assert_eq!(
            imported
                .exact_gpu_mesh_buffers()
                .expect("authored graphics rows")
                .indices
                .len(),
            3 * 12
        );
    }
}
