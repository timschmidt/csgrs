//! External release fixture for a cube drilled by two intersecting square bars.
//!
//! Checks the strict modeling session, rational surface topology and signed volume before
//! export. STL and OBJ are read back at their respective coordinate precisions.
//! PLY is export-only and its per-corner data is checked against the source mesh.

use csgrs::{
    Csg, GeometryCertainty, GeometryContext, Real, TriangleMesh, decimal,
    io::{obj, ply, stl},
};
use hypermesh::{MeshCertainty, MeshOutcome, Point3};
use std::{collections::HashMap, io::Cursor};

/// A failed invariant or an error from the packaged modeling and IO APIs.
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// Stop the release fixture at the first failed expectation.
fn check(condition: bool, message: &str) -> Result<()> {
    if condition {
        Ok(())
    } else {
        Err(message.into())
    }
}

/// Six times the oriented volume from the determinant of each indexed triangle.
/// The caller first checks the indices and opposite geometric edge uses.
fn six_volume(mesh: &TriangleMesh) -> Real {
    mesh.triangles.iter().fold(Real::zero(), |sum, triangle| {
        let [a, b, c] = triangle
            .indices()
            .map(|i| mesh.positions[i].clone().to_vector());
        sum + a.dot(&b.cross(&c))
    })
}

/// Require unique nondegenerate triangles with every geometric edge used once
/// in each direction, and inspect the certainty of that particular decision.
fn require_paired_edges(outcome: MeshOutcome<bool>) -> Result<()> {
    check(
        outcome.certainty == MeshCertainty::Certified,
        "edge pairing consumed an approximation",
    )?;
    check(outcome.value, "mesh failed the geometric edge-pairing check")
}

/// Check closed, oriented combinatorial manifoldness of this rational fixture.
///
/// After the native edge check certifies valid faces, identify equal rational
/// coordinates across indices. Each oriented face contributes a successor in
/// each corner's link. Walk one cycle per used vertex and reject any leftover
/// edges. This checks local topology. Geometric self-intersections remain unchecked.
fn check_surface(mesh: &TriangleMesh, context: GeometryContext) -> Result<()> {
    require_paired_edges(mesh.has_paired_geometric_edges(&context.mesh_context())?)?;

    let mut points = HashMap::new();
    let mut ids = Vec::with_capacity(mesh.positions.len());
    for point in mesh.positions.iter() {
        let [Some(x), Some(y), Some(z)] =
            [&point.x, &point.y, &point.z].map(Real::exact_rational_ref)
        else {
            return Err("surface fixture needs rational coordinates".into());
        };
        let next = points.len();
        let key = [x, y, z].map(|r| (r.sign(), r.numerator(), r.denominator()));
        ids.push(*points.entry(key).or_insert(next));
    }
    let mut links = vec![HashMap::new(); points.len()];
    for face in mesh.triangles.iter() {
        let [a, b, c] = face.indices().map(|i| ids[i]);
        for (center, from, to) in [(a, b, c), (b, c, a), (c, a, b)] {
            check(
                links[center].insert(from, to).is_none(),
                "branched vertex link",
            )?;
        }
    }
    for mut link in links {
        let Some(&start) = link.keys().next() else {
            continue;
        };
        let mut at = start;
        while let Some(next) = link.remove(&at) {
            at = next;
        }
        check(
            at == start && link.is_empty(),
            "vertex link is not a single cycle",
        )?;
    }
    Ok(())
}

/// Build the orthogonal cuts and require certified session decisions through
/// both differences. Mesh history remains a separate qualification.
fn drilled_cube(model: &Csg) -> Result<TriangleMesh> {
    let body = model.cube(12)?;
    let bar = model.extrude(&model.square(4)?, 16)?;
    let drill = model.translate(&bar, 4, 4, -2)?;
    let cross = model.translate(&model.rotate(&bar, 90, 0, 0)?, 4, 14, 4)?;
    let drilled = model.difference(&body, &drill)?;
    let part = model.difference(&drilled, &cross)?;
    check(
        model.certainty() == GeometryCertainty::Certified,
        "modeling session consumed an approximation",
    )?;
    check(
        !part.construction_evidence().approximate_512_consumed(),
        "mesh retained an approximate construction",
    )?;
    Ok(part)
}

/// Project one source vertex to the finite binary64 boundary used by these writers.
fn projected(point: &Point3) -> Result<[f64; 3]> {
    point
        .to_f64_array_lossy()
        .ok_or_else(|| "source point has no finite binary64 projection".into())
}

/// Require an exact scalar equal to the rational value of a finite binary64 number.
fn matches_projection(actual: &Real, expected: f64) -> Result<bool> {
    let projection = Real::try_from(expected)?;
    Ok(actual
        .exact_rational()
        .is_some_and(|r| Some(r) == projection.exact_rational()))
}

/// Decode complete binary STL records and check their count, corner order,
/// binary32 projection and exact promotion by the packaged reader.
fn check_stl(mesh: &TriangleMesh, bytes: &[u8], context: GeometryContext) -> Result<()> {
    let (header, data) = bytes
        .split_at_checked(84)
        .ok_or("incomplete binary STL header")?;
    let count = u32::from_le_bytes(header[80..].try_into()?) as usize;
    let (facets, tail) = data.as_chunks::<50>();
    check(
        tail.is_empty() && facets.len() == count && count == mesh.triangles.len(),
        "binary STL facet count mismatch",
    )?;
    let imported = stl::from_stl(bytes)?;
    check(
        imported.triangles.len() == count,
        "STL reimport changed the triangle count",
    )?;
    for ((source, imported_face), facet) in mesh
        .triangles
        .iter()
        .zip(imported.triangles.iter())
        .zip(facets)
    {
        let source = mesh.triangle_points(*source)?;
        let restored = imported.triangle_points(*imported_face)?;
        for ((point, restored), corner) in source
            .into_iter()
            .zip(restored)
            .zip(facet[12..48].as_chunks::<12>().0)
        {
            let expected = projected(point)?;
            for ((bytes, expected), coordinate) in corner
                .as_chunks::<4>()
                .0
                .iter()
                .zip(expected)
                .zip([&restored.x, &restored.y, &restored.z])
            {
                let stored = f32::from_le_bytes(*bytes);
                check(
                    stored == expected as f32,
                    "STL vertex differs from its source projection",
                )?;
                check(
                    matches_projection(coordinate, f64::from(stored))?,
                    "STL reimport changed the encoded coordinate",
                )?;
            }
        }
    }
    let evidence = imported.construction_evidence();
    check(
        evidence.coordinates_projected() && evidence.source_history_missing(),
        "plain STL lost its projection or source-history qualification",
    )?;
    check_surface(&imported, context)
}

/// Require certified local OBJ decisions while retaining the missing source
/// history of the plain text. Check every projected position and index,
/// a stable second export and a closed combinatorial surface.
fn check_obj(mesh: &TriangleMesh, text: &str, context: GeometryContext) -> Result<()> {
    check(
        text.lines().filter(|line| line.starts_with("v ")).count() == mesh.positions.len()
            && text.lines().filter(|line| line.starts_with("f ")).count()
                == mesh.triangles.len(),
        "OBJ vertex or face record count mismatch",
    )?;
    let outcome = obj::from_obj_with_context(Cursor::new(text.as_bytes()), context)?;
    check(
        outcome.certainty == GeometryCertainty::Certified,
        "OBJ import consumed an approximation",
    )?;
    let imported = outcome.value;
    check(
        imported.construction_evidence().source_history_missing(),
        "plain OBJ import claimed source history",
    )?;
    check(
        imported.triangles == mesh.triangles
            && imported.positions.len() == mesh.positions.len(),
        "OBJ changed the indexed mesh layout",
    )?;
    for (original, restored) in mesh.positions.iter().zip(imported.positions.iter()) {
        for (expected, actual) in
            projected(original)?
                .into_iter()
                .zip([&restored.x, &restored.y, &restored.z])
        {
            check(
                matches_projection(actual, expected)?,
                "OBJ vertex differs from its source projection",
            )?;
        }
    }
    check(
        obj::to_obj(&imported, "part")? == text,
        "OBJ re-export changed the text",
    )?;
    check_surface(&imported, context)
}

/// Derive the oriented unit normal of an axis-aligned fixture face
/// from its rational cross product. Reject degenerate or non-axis-aligned input.
fn axis_normal([a, b, c]: [&Point3; 3]) -> Result<[f64; 3]> {
    let cross = (b - a).cross(&(c - a));
    let mut normal = [0.0; 3];
    for (component, value) in normal.iter_mut().zip(cross.0.iter()) {
        let r = value
            .exact_rational()
            .ok_or("fixture normal is not rational")?;
        *component = if r.is_positive() {
            1.0
        } else if r.is_negative() {
            -1.0
        } else {
            0.0
        };
    }
    check(
        normal.iter().filter(|&&v| v != 0.0).count() == 1,
        "expected an axis-aligned nondegenerate face",
    )?;
    Ok(normal)
}

/// Validate this writer's ASCII PLY schema and per-corner flat-shading layout.
/// Check exact decimal coordinates, oriented unit normals and each face's three
/// consecutive indices. The producer supplies the text; this is a fixture oracle.
fn check_ply(mesh: &TriangleMesh, text: &str) -> Result<()> {
    let (header, body) = text
        .split_once("end_header\n")
        .ok_or("PLY header is incomplete")?;
    let faces = mesh.triangles.len();
    let vertices = faces.checked_mul(3).ok_or("PLY vertex count overflow")?;
    let schema = format!(
        "ply\nformat ascii 1.0\nelement vertex {vertices}\n\
         property double x\nproperty double y\nproperty double z\n\
         property double nx\nproperty double ny\nproperty double nz\n\
         element face {faces}\nproperty list uchar int vertex_indices"
    );
    check(
        header
            .lines()
            .filter(|l| !l.starts_with("comment "))
            .eq(schema.lines()),
        "unexpected PLY header or element counts",
    )?;
    let mut rows = body.lines();
    for face in mesh.triangles.iter() {
        let points = mesh.triangle_points(*face)?;
        let normal = axis_normal(points)?;
        for point in points {
            let mut fields = rows.next().ok_or("missing PLY vertex")?.split_whitespace();
            for expected in projected(point)?.into_iter().chain(normal) {
                let field = fields.next().ok_or("missing PLY vertex component")?;
                check(
                    matches_projection(&decimal(field)?, expected)?,
                    "PLY position or normal differs from the source face",
                )?;
            }
            check(fields.next().is_none(), "extra PLY vertex component")?;
        }
    }
    for first in (0..vertices).step_by(3) {
        let fields: Vec<usize> = rows
            .next()
            .ok_or("missing PLY face")?
            .split_whitespace()
            .map(str::parse)
            .collect::<std::result::Result<_, _>>()?;
        check(
            fields == [3, first, first + 1, first + 2],
            "PLY face references the wrong corners",
        )?;
    }
    check(rows.next().is_none(), "extra PLY data rows")
}

/// Exercise the shipped Boolean and format APIs on the intersecting cuts.
/// The overlap of the two removed prisms contributes once to the expected volume.
fn main() -> Result<()> {
    let model = Csg::strict();
    let part = drilled_cube(&model)?;
    check_surface(&part, model.context())?;
    let expected = Real::from(6 * (1728 - 192 - (192 - 64)));
    check(
        six_volume(&part).exact_rational() == expected.exact_rational(),
        "incorrect signed volume",
    )?;
    check_stl(&part, &stl::to_stl_binary(&part, "part")?, model.context())?;
    check_obj(&part, &obj::to_obj(&part, "part")?, model.context())?;
    check_ply(&part, &ply::to_ply(&part, "part")?)?;
    println!(
        "{} vertices, {} triangles. Certified modeling decisions, closed surface topology and exact signed volume. STL, OBJ and PLY projections checked.",
        part.positions.len(),
        part.triangles.len()
    );
    Ok(())
}

#[cfg(test)]
/// Negative controls for the release consumer's certainty and interchange checks.
mod tests {
    use super::*;

    /// A later strict Boolean must leave an earlier recorded approximation visible.
    #[test]
    fn earlier_approximation_rejects_the_completed_chain() {
        let model = Csg::strict();
        model.record(csgrs::GeometryOutcome {
            value: (),
            certainty: GeometryCertainty::Approximate512Consumed,
        });
        assert_eq!(
            drilled_cube(&model).unwrap_err().to_string(),
            "modeling session consumed an approximation"
        );
    }

    /// Pair the two failure modes with a successful certified closure decision.
    #[test]
    fn edge_pairing_requires_both_certainty_and_true() {
        assert!(
            require_paired_edges(MeshOutcome {
                value: true,
                certainty: MeshCertainty::Certified
            })
            .is_ok()
        );
        assert!(
            require_paired_edges(MeshOutcome {
                value: false,
                certainty: MeshCertainty::Certified
            })
            .is_err()
        );
        assert!(
            require_paired_edges(MeshOutcome {
                value: true,
                certainty: MeshCertainty::Approximate512Consumed
            })
            .is_err()
        );
    }

    /// A pair of cubes meeting at one vertex passes edge pairing but has two
    /// disjoint cycles at the shared point. A separated pair remains valid.
    #[test]
    fn vertex_only_contact_fails_the_manifold_check() -> Result<()> {
        let model = Csg::strict();
        let cube_mesh = model.cube(1)?;
        let touching = model.translate(&cube_mesh, 1, 1, 1)?;
        let disjoint = model.translate(&cube_mesh, 2, 2, 2)?;
        let pinch = TriangleMesh::try_concatenate(&[cube_mesh.clone(), touching])?;
        require_paired_edges(
            pinch.has_paired_geometric_edges(&model.context().mesh_context())?,
        )?;
        assert_eq!(
            check_surface(&pinch, model.context())
                .unwrap_err()
                .to_string(),
            "vertex link is not a single cycle"
        );
        check_surface(
            &TriangleMesh::try_concatenate(&[cube_mesh, disjoint])?,
            model.context(),
        )
    }

    /// A translated cube retains its counts and connectivity and round-trips
    /// consistently. Each validator must still bind positions to the submitted source.
    #[test]
    fn translated_exports_fail_source_coordinate_checks() -> Result<()> {
        let model = Csg::strict();
        let cube_mesh = model.cube(1)?;
        let translated = model.translate(&cube_mesh, csgrs::ratio(1, 3)?, 0, 0)?;
        let bytes = stl::to_stl_binary(&translated, "part")?;
        let obj = obj::to_obj(&translated, "part")?;
        let ply = ply::to_ply(&translated, "part")?;
        check_stl(&translated, &bytes, model.context())?;
        check_obj(&translated, &obj, model.context())?;
        check_ply(&translated, &ply)?;
        assert_eq!(
            check_stl(&cube_mesh, &bytes, model.context())
                .unwrap_err()
                .to_string(),
            "STL vertex differs from its source projection"
        );
        assert_eq!(
            check_obj(&cube_mesh, &obj, model.context())
                .unwrap_err()
                .to_string(),
            "OBJ vertex differs from its source projection"
        );
        assert_eq!(
            check_ply(&cube_mesh, &ply).unwrap_err().to_string(),
            "PLY position or normal differs from the source face"
        );
        Ok(())
    }

    /// Changing only the first normal or collapsing only the first face preserves
    /// all PLY counts, field widths and index ranges. Neither output represents the fixture.
    #[test]
    fn ply_rejects_forged_normals_and_in_range_face_indices() -> Result<()> {
        let mesh = Csg::strict().cube(1)?;
        let text = ply::to_ply(&mesh, "part")?;
        let wrong_face = text.replacen("\n3 0 1 2\n", "\n3 0 0 0\n", 1);
        assert_eq!(
            check_ply(&mesh, &wrong_face).unwrap_err().to_string(),
            "PLY face references the wrong corners"
        );
        let (header, body) = text.split_once("end_header\n").unwrap();
        let (first, rest) = body.split_once('\n').unwrap();
        let xyz: Vec<_> = first.split_whitespace().take(3).collect();
        let wrong_normal = format!("{header}end_header\n{} 0 0 0\n{rest}", xyz.join(" "));
        assert_eq!(
            check_ply(&mesh, &wrong_normal).unwrap_err().to_string(),
            "PLY position or normal differs from the source face"
        );
        Ok(())
    }

    /// Binary STL must have a complete header and exactly its stated number
    /// of full facet records before geometry reimport.
    #[test]
    fn binary_stl_rejects_inconsistent_record_boundaries() -> Result<()> {
        let model = Csg::strict();
        let mesh = model.cube(1)?;
        let mut bytes = stl::to_stl_binary(&mesh, "part")?;
        assert!(check_stl(&mesh, &bytes[..83], model.context()).is_err());
        assert!(check_stl(&mesh, &bytes[..bytes.len() - 1], model.context()).is_err());
        bytes[80..84].copy_from_slice(&0_u32.to_le_bytes());
        assert!(check_stl(&mesh, &bytes, model.context()).is_err());
        Ok(())
    }
}
