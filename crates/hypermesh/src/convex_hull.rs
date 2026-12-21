//! Exact three-dimensional convex hull construction.
//!
//! The caller selects the predicate policy. A static point BVH can classify
//! a whole bounding box against a new face. If this fails to decide, the
//! hull scans individual points. The selected outside point determines
//! which visible faces to replace. Its scheduling score never proves incidence.
//!
//! The output uses retained input coordinates, including any non-extreme
//! positions that remain in the boundary triangulation. A different input
//! order can select different diagonals. No caller-supplied face indices are
//! required. The growing face table retains retired slots until compaction.

use std::collections::{BTreeMap, BTreeSet};

use crate::bvh::point::PointHierarchy;
use crate::context::{DecisionContext, MeshContext, MeshOutcome};
use crate::error::{HypermeshError, HypermeshResult};
use crate::geometry::Classification;
use crate::point_interner::{PointCoordinates, PointInterner};
use crate::{Point3, Real, Triangle, TriangleMesh};

/// Incremental hull face with candidate exterior points in the deduplicated input table.
#[derive(Clone, Debug)]
struct HullFace {
    /// Three source indices in outward traversal order.
    vertices: [usize; 3],
    /// Indices of unprocessed points classified outside when the face was built.
    outside: Vec<usize>,
    /// Whether this face remains on the current boundary.
    active: bool,
}

/// Triangulates the three-dimensional convex hull of `input`.
///
/// When point interning finds a match under the caller's policy, it keeps
/// the earlier input position. Triangles wind outwards. Facets may retain coplanar
/// input points. Output order follows construction and can change under
/// permutation. The local receipt and mesh construction evidence record
/// any approximate predicate consumed. A strict undecided orientation
/// returns the hull stage, the required predicate and its refinement request.
///
/// Empty input returns [`HypermeshError::EmptyInput`]. A nonempty set with
/// fewer than four affinely independent points, when decidable, returns
/// [`HypermeshError::DegeneratePointSet`].
pub fn convex_hull(
    context: &MeshContext,
    input: &[Point3],
) -> HypermeshResult<MeshOutcome<TriangleMesh>> {
    let decisions = DecisionContext::new(context);
    let hull = convex_hull_impl(&decisions, input, &[], None)?;
    Ok(decisions.finish(hull))
}

/// Builds a [convex hull](convex_hull()) using caller-proved coplanarity.
///
/// Each group must index input points already known to share a plane.
/// Indices are checked, and duplicate points inherit all group memberships.
/// In indexed orientation tests a shared group establishes coplanarity before
/// scalar orientation is attempted. The caller supplies the truth of the
/// plane relation. The returned receipt covers decisions made during the call.
pub fn convex_hull_with_coplanar_groups(
    context: &MeshContext,
    input: &[Point3],
    coplanar_groups: &[Vec<usize>],
) -> HypermeshResult<MeshOutcome<TriangleMesh>> {
    let decisions = DecisionContext::new(context);
    let hull = convex_hull_impl(&decisions, input, coplanar_groups, None)?;
    Ok(decisions.finish(hull))
}

/// Builds a [convex hull](convex_hull()) using coplanarity groups and
/// caller-proved construction identities.
///
/// Each identity is `[x, y, z, ruled_surface, generator]`. Equal coordinate
/// identities certify coordinate equality. Equal surface and generator pairs
/// certify points on one generator of the same conical or cylindrical surface.
/// The caller must establish these relations. Indexed orientation uses them
/// directly. Two paired edges parallel to the same coordinate axis, or two
/// generators on the same cylinder or cone, establish coplanarity.
/// Supply one identity row per input point, including duplicates. A length
/// mismatch returns [`HypermeshError::PointCountMismatch`] before hull construction.
/// Interning keeps the first identity row for a repeated point and merges
/// group memberships. Use distinct IDs for unproved relationships. The
/// predicate receipt cannot establish the truth of supplied identities.
pub fn convex_hull_with_retained_facts(
    context: &MeshContext,
    input: &[Point3],
    coplanar_groups: &[Vec<usize>],
    coordinate_ids: &[[u64; 5]],
) -> HypermeshResult<MeshOutcome<TriangleMesh>> {
    if input.len() != coordinate_ids.len() {
        return Err(HypermeshError::PointCountMismatch {
            expected: input.len(),
            actual: coordinate_ids.len(),
        });
    }
    let decisions = DecisionContext::new(context);
    let hull = convex_hull_impl(&decisions, input, coplanar_groups, Some(coordinate_ids))?;
    Ok(decisions.finish(hull))
}

/// Grow a tetrahedral seed across visible faces and stitch each remaining
/// horizon to its eye point. BVH scheduling can fall back to linear scans.
/// Carry the decisions’ weakest certainty onto the compacted mesh. The face
/// list retains retired slots until final compaction.
pub(crate) fn convex_hull_impl(
    decisions: &DecisionContext,
    input: &[Point3],
    coplanar_groups: &[Vec<usize>],
    input_coordinate_ids: Option<&[[u64; 5]]>,
) -> HypermeshResult<TriangleMesh> {
    let (points, memberships, coordinate_ids) =
        deduplicate_points(decisions, input, coplanar_groups, input_coordinate_ids)?;
    let memberships = memberships.as_deref();
    let coordinate_ids = coordinate_ids.as_deref();
    let seed = hull_stage(
        seed_tetrahedron(decisions, &points, memberships, coordinate_ids),
        "seed selection",
    )?;
    let interior = hull_stage(tetrahedron_centroid(&points, seed), "seed centroid")?;
    let approximate_points = points
        .iter()
        .map(|point| {
            point.coordinates().map(|coordinate| {
                // A fresh exact-rational view cannot inherit a symbolic
                // primitive approximation cached before a rational proof.
                coordinate
                    .exact_rational_ref()
                    .map_or_else(
                        || coordinate.to_f64_lossy(),
                        |value| Real::new(value.clone()).to_f64_lossy(),
                    )
                    .unwrap_or(0.0)
            })
        })
        .collect::<Vec<_>>();
    // Primitive approximations of symbolic values may change as their shared
    // computation caches refine. They may schedule the BVH, but must not choose
    // a different hull representation. Stored rational coordinates have fixed
    // projections; otherwise use the first unprocessed input point as the eye.
    let eye_points = points
        .iter()
        .all(PointCoordinates::has_exact_rational_coordinates)
        .then_some(approximate_points.as_slice());
    let point_bvh =
        match PointHierarchy::build_with_approximate(decisions, &points, &approximate_points) {
            Ok(point_bvh) => Some(point_bvh),
            Err(HypermeshError::PredicateUndecided { .. }) => None,
            Err(error) => return Err(error),
        };
    let mut processed = vec![false; points.len()];
    for index in seed {
        processed[index] = true;
    }
    let mut faces = Vec::with_capacity(8);
    for vertices in [
        [seed[0], seed[1], seed[2]],
        [seed[0], seed[3], seed[1]],
        [seed[0], seed[2], seed[3]],
        [seed[1], seed[3], seed[2]],
    ] {
        faces.push(hull_stage(
            make_face(
                decisions,
                vertices,
                &points,
                memberships,
                coordinate_ids,
                point_bvh.as_ref(),
                &interior,
                &processed,
            ),
            "initial face construction",
        )?);
    }

    while let Some((source_face, eye)) = faces.iter_mut().enumerate().find_map(|(index, face)| {
        if !face.active {
            return None;
        }
        take_eye_point(face, eye_points, &processed).map(|point| (index, point))
    }) {
        processed[eye] = true;
        let mut visible = Vec::new();
        for (index, face) in faces.iter().enumerate() {
            if face.active
                && hull_stage(
                    orientation_index(
                        decisions,
                        &points,
                        memberships,
                        coordinate_ids,
                        face.vertices,
                        eye,
                    ),
                    "visible face classification",
                )? == Classification::Negative
            {
                visible.push(index);
            }
        }
        if visible.is_empty() {
            faces[source_face].outside.retain(|&point| point != eye);
            continue;
        }

        let mut horizon = BTreeSet::new();
        for &face_index in &visible {
            let [a, b, c] = faces[face_index].vertices;
            for edge in [(a, b), (b, c), (c, a)] {
                if !horizon.remove(&(edge.1, edge.0)) {
                    horizon.insert(edge);
                }
            }
            faces[face_index].active = false;
            faces[face_index].outside.clear();
        }

        for (a, b) in horizon {
            faces.push(hull_stage(
                make_face(
                    decisions,
                    [a, b, eye],
                    &points,
                    memberships,
                    coordinate_ids,
                    point_bvh.as_ref(),
                    &interior,
                    &processed,
                ),
                "horizon face construction",
            )?);
        }
    }

    compact_hull(points, faces, decisions.certainty())
}

/// Consume an unprocessed outside point by swapping it out of the face list.
/// Stored rational inputs use the greatest approximate volume score, breaking
/// ties by least retained index. Without a score table the least index wins
/// regardless of distance. Return `None` once the outside set is exhausted.
fn take_eye_point(
    face: &mut HullFace,
    points: Option<&[[f64; 3]]>,
    processed: &[bool],
) -> Option<usize> {
    face.outside.retain(|&point| !processed[point]);
    let selected = face
        .outside
        .iter()
        .enumerate()
        .max_by(|left, right| {
            let left = *left.1;
            let right = *right.1;
            points
                .map_or(std::cmp::Ordering::Equal, |points| {
                    approximate_volume_score(points, face.vertices, left)
                        .total_cmp(&approximate_volume_score(points, face.vertices, right))
                })
                // Outside discovery may follow different certified BVH paths
                // after caches warm. Equal scheduling scores must not inherit
                // that order. Deduplication retains the first input index.
                .then_with(|| right.cmp(&left))
        })?
        .0;
    Some(face.outside.swap_remove(selected))
}

/// Score candidates on one face by the absolute binary64 determinant,
/// which estimates six times the tetrahedron volume. The common face area
/// need not be divided out for ranking. Nonfinite scores become zero.
/// Only the exact or policy-qualified outside set supplies candidates.
fn approximate_volume_score(points: &[[f64; 3]], face: [usize; 3], point: usize) -> f64 {
    let [a, b, c] = face.map(|index| points[index]);
    let p = points[point];
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
    let determinant = (ab[1] * ac[2] - ab[2] * ac[1]) * ap[0]
        + (ab[2] * ac[0] - ab[0] * ac[2]) * ap[1]
        + (ab[0] * ac[1] - ab[1] * ac[0]) * ap[2];
    if determinant.is_finite() {
        determinant.abs()
    } else {
        0.0
    }
}

/// Attach the stage to an undecided predicate and pass other failures through.
fn hull_stage<T>(result: HypermeshResult<T>, stage: &'static str) -> HypermeshResult<T> {
    result.map_err(|error| match error {
        HypermeshError::PredicateUndecided {
            predicate,
            refinement,
        } => HypermeshError::ConvexHullPredicate {
            stage,
            predicate,
            refinement,
        },
        other => other,
    })
}

/// Intern inputs in order under the active policy, combining coplanar group
/// memberships and retaining the first coordinate-ID row per unique point.
/// Empty input and group indices beyond the input length have typed errors.
fn deduplicate_points(
    decisions: &DecisionContext,
    input: &[Point3],
    coplanar_groups: &[Vec<usize>],
    input_coordinate_ids: Option<&[[u64; 5]]>,
) -> HypermeshResult<(
    Vec<Point3>,
    Option<Vec<BTreeSet<usize>>>,
    Option<Vec<[u64; 5]>>,
)> {
    if input.is_empty() {
        return Err(HypermeshError::EmptyInput);
    }
    let mut points = Vec::with_capacity(input.len());
    let mut memberships =
        (!coplanar_groups.is_empty()).then(|| Vec::<BTreeSet<usize>>::with_capacity(input.len()));
    let mut coordinate_ids =
        input_coordinate_ids.map(|_| Vec::<[u64; 5]>::with_capacity(input.len()));
    let mut input_memberships = if coplanar_groups.is_empty() {
        None
    } else {
        Some(vec![Vec::new(); input.len()])
    };
    if let Some(input_memberships) = &mut input_memberships {
        for (group_index, group) in coplanar_groups.iter().enumerate() {
            for &point_index in group {
                let Some(point_memberships) = input_memberships.get_mut(point_index) else {
                    return Err(HypermeshError::VertexIndexOutOfBounds {
                        index: point_index,
                        vertex_count: input.len(),
                    });
                };
                point_memberships.push(group_index);
            }
        }
    }
    let exact_only = input
        .iter()
        .all(PointCoordinates::has_exact_rational_coordinates);
    let mut interner = PointInterner::<()>::try_with_capacity(input.len(), exact_only, false)?;
    for (input_index, point) in input.iter().enumerate() {
        let unique_count = points.len();
        let point_index = interner.intern_cloned(decisions, &mut points, point, None)?;
        if point_index < unique_count {
            if let (Some(memberships), Some(input_memberships)) =
                (&mut memberships, &input_memberships)
            {
                memberships[point_index].extend(input_memberships[input_index].iter().copied());
            }
        } else {
            if let (Some(coordinate_ids), Some(input_coordinate_ids)) =
                (&mut coordinate_ids, input_coordinate_ids)
            {
                coordinate_ids.push(input_coordinate_ids[input_index]);
            }
            if let (Some(memberships), Some(input_memberships)) =
                (&mut memberships, &input_memberships)
            {
                memberships.push(input_memberships[input_index].iter().copied().collect());
            }
        }
    }
    Ok((points, memberships, coordinate_ids))
}

/// Choose a noncollinear triple and a fourth point off its plane. For the
/// third vertex keep scanning past undecided candidates. Distinguish a
/// proved low-dimensional set from an unresolved predicate.
fn seed_tetrahedron(
    decisions: &DecisionContext,
    points: &[Point3],
    memberships: Option<&[BTreeSet<usize>]>,
    coordinate_ids: Option<&[[u64; 5]]>,
) -> HypermeshResult<[usize; 4]> {
    if points.len() < 4 {
        return Err(HypermeshError::DegeneratePointSet);
    }
    let p0 = 0;
    let p1 = 1;
    let mut p2 = None;
    let mut p2_refinement = None;
    for (candidate, point) in points.iter().enumerate().skip(2) {
        match decisions.resolve(hyperlimit::classify_triangle3_degeneracy(
            &points[p0],
            &points[p1],
            point,
            decisions.policy(),
        )) {
            Ok(hyperlimit::TriangleDegeneracy::NonDegenerate) => {
                p2 = Some(candidate);
                break;
            }
            Ok(hyperlimit::TriangleDegeneracy::Degenerate) => {}
            Err(request) => {
                p2_refinement.get_or_insert(request);
            }
        }
    }
    let p2 = match p2 {
        Some(p2) => p2,
        None if p2_refinement.is_some() => {
            return Err(HypermeshError::PredicateUndecided {
                predicate: "convex hull seed triangle degeneracy",
                refinement: p2_refinement,
            });
        }
        None => return Err(HypermeshError::DegeneratePointSet),
    };
    let mut p3 = None;
    for (candidate, _) in points.iter().enumerate().skip(2) {
        if candidate != p2
            && orientation_index(
                decisions,
                points,
                memberships,
                coordinate_ids,
                [p0, p1, p2],
                candidate,
            )? != Classification::On
        {
            p3 = Some(candidate);
            break;
        }
    }
    let p3 = p3.ok_or(HypermeshError::DegeneratePointSet)?;
    Ok([p0, p1, p2, p3])
}

/// Average each coordinate of the four affinely independent seed vertices.
/// This fixed interior point orients faces as the convex hull grows.
fn tetrahedron_centroid(points: &[Point3], seed: [usize; 4]) -> HypermeshResult<Point3> {
    let four = Real::from(4_u8);
    let average = |coordinate: fn(&Point3) -> &Real| {
        (seed
            .iter()
            .map(|&index| coordinate(&points[index]))
            .fold(Real::zero(), |sum, value| sum + value)
            / &four)
            .map_err(|source| HypermeshError::Scalar {
                operation: "hull seed centroid",
                source,
            })
    };
    Ok(Point3::new(
        average(|point| &point.x)?,
        average(|point| &point.y)?,
        average(|point| &point.z)?,
    ))
}

/// Orient the proposed face against the interior witness and collect exterior
/// unprocessed points. An undecided BVH query discards its partial candidates
/// and retries by scanning the input.
fn make_face(
    decisions: &DecisionContext,
    mut vertices: [usize; 3],
    points: &[Point3],
    memberships: Option<&[BTreeSet<usize>]>,
    coordinate_ids: Option<&[[u64; 5]]>,
    point_bvh: Option<&PointHierarchy<&[Point3]>>,
    interior: &Point3,
    processed: &[bool],
) -> HypermeshResult<HullFace> {
    if hull_stage(
        orientation(decisions, points, vertices, interior),
        "face interior orientation",
    )? == Classification::Negative
    {
        vertices.swap(1, 2);
    }
    let mut outside = Vec::new();
    if let Some(point_bvh) = point_bvh {
        let query = point_bvh.query_negative_oriented_plane_decision(
            decisions,
            points,
            &points[vertices[0]],
            &points[vertices[1]],
            &points[vertices[2]],
            |point| {
                if !processed[point] {
                    outside.push(point);
                }
            },
        );
        match query {
            Ok(()) => {}
            Err(HypermeshError::PredicateUndecided { .. }) => {
                outside.clear();
                linear_outside_query(
                    decisions,
                    points,
                    memberships,
                    coordinate_ids,
                    vertices,
                    &mut outside,
                    processed,
                )?;
            }
            Err(error) => return Err(error),
        }
    } else {
        linear_outside_query(
            decisions,
            points,
            memberships,
            coordinate_ids,
            vertices,
            &mut outside,
            processed,
        )?;
    }
    Ok(HullFace {
        vertices,
        outside,
        active: true,
    })
}

/// Append unprocessed points with negative hull orientation in input order,
/// using retained incidences where available. Propagate an unresolved classification.
fn linear_outside_query(
    decisions: &DecisionContext,
    points: &[Point3],
    memberships: Option<&[BTreeSet<usize>]>,
    coordinate_ids: Option<&[[u64; 5]]>,
    vertices: [usize; 3],
    outside: &mut Vec<usize>,
    processed: &[bool],
) -> HypermeshResult<()> {
    for (point_index, &is_processed) in processed.iter().enumerate() {
        if is_processed {
            continue;
        }
        if hull_stage(
            orientation_index(
                decisions,
                points,
                memberships,
                coordinate_ids,
                vertices,
                point_index,
            ),
            "face outside linear query",
        )? == Classification::Negative
        {
            outside.push(point_index);
        }
    }
    Ok(())
}

/// Classify the ordered face and query point with the policy-bearing orient3
/// predicate. A negative sign denotes the outward side of an oriented hull face.
fn orientation(
    decisions: &DecisionContext,
    points: &[Point3],
    face: [usize; 3],
    point: &Point3,
) -> HypermeshResult<Classification> {
    let outcome = hyperlimit::orient3(
        &points[face[0]],
        &points[face[1]],
        &points[face[2]],
        point,
        decisions.policy(),
    );
    decisions
        .decide(outcome, "convex hull orientation")
        .map(|sign| match sign {
            hyperlimit::Sign::Negative => Classification::Negative,
            hyperlimit::Sign::Zero => Classification::On,
            hyperlimit::Sign::Positive => Classification::Positive,
        })
}

/// Resolve a face vertex, shared coplanar group or compatible construction IDs
/// as on-plane before querying the scalar orientation of the indexed point.
fn orientation_index(
    decisions: &DecisionContext,
    points: &[Point3],
    memberships: Option<&[BTreeSet<usize>]>,
    coordinate_ids: Option<&[[u64; 5]]>,
    face: [usize; 3],
    point_index: usize,
) -> HypermeshResult<Classification> {
    if face.contains(&point_index) {
        return Ok(Classification::On);
    }
    if let Some(memberships) = memberships
        && share_coplanar_group(memberships, face, point_index)
    {
        return Ok(Classification::On);
    }
    if let Some(coordinate_ids) = coordinate_ids
        && (opposite_edges_share_axis_coordinates(coordinate_ids, face, point_index)
            || opposite_edges_share_ruled_surface(coordinate_ids, face, point_index))
    {
        return Ok(Classification::On);
    }
    orientation(decisions, points, face, &points[point_index])
}

/// Check the three pairings for equal coordinate IDs along both directions
/// transverse to one axis, proving the paired lines parallel or coincident.
fn opposite_edges_share_axis_coordinates(
    coordinate_ids: &[[u64; 5]],
    face: [usize; 3],
    point_index: usize,
) -> bool {
    let [a, b, c] = face.map(|index| coordinate_ids[index]);
    let d = coordinate_ids[point_index];
    let equal_except_axis = |left: [u64; 5], right: [u64; 5], axis| {
        (0..3).all(|coordinate| coordinate == axis || left[coordinate] == right[coordinate])
    };
    (0..3).any(|axis| {
        (equal_except_axis(a, b, axis) && equal_except_axis(c, d, axis))
            || (equal_except_axis(a, c, axis) && equal_except_axis(b, d, axis))
            || (equal_except_axis(a, d, axis) && equal_except_axis(b, c, axis))
    })
}

/// Test whether a pairing lies on two generators of one caller-certified
/// cone or cylinder. The lines meet at the apex or are parallel, respectively.
fn opposite_edges_share_ruled_surface(
    retained_ids: &[[u64; 5]],
    face: [usize; 3],
    point_index: usize,
) -> bool {
    let [a, b, c] = face.map(|index| retained_ids[index]);
    let d = retained_ids[point_index];
    let same_generator =
        |left: [u64; 5], right: [u64; 5]| left[3] == right[3] && left[4] == right[4];
    let same_surface = |left: [u64; 5], right: [u64; 5]| left[3] == right[3];
    (same_generator(a, b) && same_generator(c, d) && same_surface(a, c))
        || (same_generator(a, c) && same_generator(b, d) && same_surface(a, b))
        || (same_generator(a, d) && same_generator(b, c) && same_surface(a, b))
}

/// Look for a common group ID among all four interned position memberships.
fn share_coplanar_group(
    memberships: &[BTreeSet<usize>],
    face: [usize; 3],
    point_index: usize,
) -> bool {
    memberships[face[0]].iter().any(|group| {
        memberships[face[1]].contains(group)
            && memberships[face[2]].contains(group)
            && memberships[point_index].contains(group)
    })
}

/// Remap only vertices referenced by active faces and record the hull’s
/// construction and PWN certainty. Fewer than four active faces is degenerate.
fn compact_hull(
    points: Vec<Point3>,
    faces: Vec<HullFace>,
    certainty: crate::MeshCertainty,
) -> HypermeshResult<TriangleMesh> {
    let active_faces = faces
        .into_iter()
        .filter(|face| face.active)
        .collect::<Vec<_>>();
    if active_faces.len() < 4 {
        return Err(HypermeshError::DegeneratePointSet);
    }
    let mut remap = BTreeMap::new();
    for face in &active_faces {
        for &vertex in &face.vertices {
            let next = remap.len();
            remap.entry(vertex).or_insert(next);
        }
    }
    let mut positions = vec![Point3::new(Real::zero(), Real::zero(), Real::zero()); remap.len()];
    for (&old, &new) in &remap {
        positions[new] = points[old].clone();
    }
    let triangles = active_faces
        .into_iter()
        .map(|face| {
            Triangle::new(
                remap[&face.vertices[0]],
                remap[&face.vertices[1]],
                remap[&face.vertices[2]],
            )
        })
        .collect();
    Ok(TriangleMesh::from_construction(
        positions,
        triangles,
        crate::ConstructionEvidence::DECLARED_COORDINATES.with_predicate_certainty(certainty),
    )
    .with_valid_pwn_certainty(certainty))
}

/// Hull scheduling, affine dimension, half-space containment and retained incidence fixtures.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Plane;
    use crate::test_support::{
        approximate_classify_point, approximate_convex_hull, approximate_polygon_soup,
    };

    /// Construct an exact integer point for hull tests.
    fn p(x: i64, y: i64, z: i64) -> Point3 {
        Point3::new(Real::from(x), Real::from(y), Real::from(z))
    }

    /// A fourth point on the seed plane needs an orientation decision even
    /// when all four points have distinct rational projections.
    #[test]
    fn unresolved_hull_seed_retains_orientation_request() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let zero =
            crate::test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
        let points = [
            p(0, 0, 0),
            p(1, 0, 0),
            p(0, 1, 0),
            Point3::new(Real::one(), Real::one(), zero),
        ];
        let strict = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let error = convex_hull(&strict, &points).unwrap_err();
        let request = hyperlimit::PredicateRefinement {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        };
        assert_eq!(
            error,
            HypermeshError::ConvexHullPredicate {
                stage: "seed selection",
                predicate: "convex hull orientation",
                refinement: Some(request),
            }
        );
        assert_eq!(
            std::error::Error::source(&error).unwrap().downcast_ref(),
            Some(&request)
        );
    }

    /// Permute equal-score candidates and require identical eye selection order.
    #[test]
    fn equal_eye_scores_choose_the_least_input_index_in_any_discovery_order() {
        let points = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [2.0, 0.0, 1.0],
        ];
        for outside in [vec![3, 4, 5], vec![5, 3, 4], vec![4, 5, 3]] {
            let mut face = HullFace {
                vertices: [0, 1, 2],
                outside,
                active: true,
            };
            let mut processed = [false; 6];
            for expected in 3..6 {
                assert_eq!(
                    take_eye_point(&mut face, Some(&points), &processed),
                    Some(expected)
                );
                processed[expected] = true;
            }
            assert_eq!(take_eye_point(&mut face, Some(&points), &processed), None);
        }
    }

    /// The symbolic schedule ignores distance and discovery order. The
    /// rational schedule ranks positive finite scores above overflow and skips
    /// processed points even when they would have the largest finite score.
    #[test]
    fn eye_selection_distinguishes_input_order_from_volume_ranking() {
        let points = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, f64::MAX],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 3.0],
            [0.0, 0.0, 4.0],
        ];
        let face = HullFace {
            vertices: [0, 1, 2],
            outside: vec![6, 5, 3, 4],
            active: true,
        };
        let mut processed = [false; 7];
        processed[6] = true;
        assert_eq!(approximate_volume_score(&points, face.vertices, 3), 0.0);
        assert_eq!(approximate_volume_score(&points, face.vertices, 5), 6.0);
        for (scores, order) in [(None, [3, 4, 5]), (Some(points.as_slice()), [5, 4, 3])] {
            let mut active = face.clone();
            for expected in order {
                assert_eq!(
                    take_eye_point(&mut active, scores, &processed),
                    Some(expected)
                );
            }
            assert_eq!(take_eye_point(&mut active, scores, &processed), None);
        }
    }

    /// Check the tetrahedral output dimensions and replay it as a polygon soup.
    #[test]
    fn tetrahedron_hull_is_closed_and_outward() {
        let input = vec![p(0, 0, 0), p(2, 0, 0), p(0, 2, 0), p(0, 0, 2)];
        let hull = approximate_convex_hull(&input).unwrap();
        assert_eq!(hull.positions.len(), 4);
        assert_eq!(hull.triangles.len(), 4);
        approximate_polygon_soup(&[hull.as_ref()]).unwrap();
    }

    /// Compare the hull orientation convention and Cartesian signed plane value on one tetrahedron.
    #[test]
    fn orient3_sign_is_opposite_hull_plane_expression() {
        let points = vec![p(0, 0, 0), p(2, 0, 0), p(0, 2, 0), p(0, 0, 2)];
        let plane = Plane::from_points(&points[0], &points[1], &points[2]);
        assert_eq!(
            orientation(
                &crate::test_support::approximate_decisions(),
                &points,
                [0, 1, 2],
                &points[3]
            )
            .unwrap(),
            Classification::Negative
        );
        assert_eq!(
            approximate_classify_point(&points[3], &plane).unwrap(),
            Classification::Positive
        );
    }

    /// Add a center and repeated corner to a cube and require eight vertices and twelve triangles.
    #[test]
    fn cube_hull_rejects_interior_and_duplicate_points() {
        let mut input = Vec::new();
        for x in [-1, 1] {
            for y in [-1, 1] {
                for z in [-1, 1] {
                    input.push(p(x, y, z));
                }
            }
        }
        input.extend([p(0, 0, 0), p(1, 1, 1)]);
        let hull = approximate_convex_hull(&input).unwrap();
        assert_eq!(hull.positions.len(), 8);
        assert_eq!(hull.triangles.len(), 12);
        approximate_polygon_soup(&[hull.as_ref()]).unwrap();
    }

    /// Use commuted symbolic translations for one duplicate vertex and require the tetrahedral counts.
    #[test]
    fn hull_deduplicates_numeric_points_with_distinct_representations() {
        let left = Real::pi() + Real::e();
        let equivalent_left = Real::e() + Real::pi();
        assert_ne!(left, equivalent_left);
        let input = vec![
            Point3::new(left.clone(), Real::zero(), Real::zero()),
            Point3::new(left.clone() + Real::one(), Real::zero(), Real::zero()),
            Point3::new(left.clone(), Real::one(), Real::zero()),
            Point3::new(left, Real::zero(), Real::one()),
            Point3::new(equivalent_left, Real::zero(), Real::zero()),
        ];

        let hull = approximate_convex_hull(&input).unwrap();

        assert_eq!(hull.positions.len(), 4);
        assert_eq!(hull.triangles.len(), 4);
    }

    /// Require all retained points of the 729-point lattice to lie on its outer cube.
    #[test]
    fn dense_grid_rejects_all_interior_points() {
        let input = (-4..=4)
            .flat_map(|x| (-4..=4).flat_map(move |y| (-4..=4).map(move |z| p(x, y, z))))
            .collect::<Vec<_>>();

        let hull = approximate_convex_hull(&input).unwrap();
        let boundary = Real::from(4);
        assert!(hull.positions.iter().all(|point| {
            point.x == boundary
                || point.x == -boundary.clone()
                || point.y == boundary
                || point.y == -boundary.clone()
                || point.z == boundary
                || point.z == -boundary.clone()
        }));
        approximate_polygon_soup(&[hull.as_ref()]).unwrap();
    }

    /// Check the vertex and triangular face counts of a sampled three-dimensional moment curve.
    #[test]
    fn moment_curve_retains_every_extreme_point() {
        let input = (-16_i64..16)
            .map(|t| p(t, t * t, t * t * t))
            .collect::<Vec<_>>();

        let hull = approximate_convex_hull(&input).unwrap();
        assert_eq!(hull.positions.len(), input.len());
        assert_eq!(hull.triangles.len(), input.len() * 2 - 4);
        approximate_polygon_soup(&[hull.as_ref()]).unwrap();
    }

    /// Require a unit x displacement from 2^60 to survive hull construction.
    #[test]
    fn hull_retains_exact_offsets_beyond_f64_resolution() {
        let base = Real::from(1_i64 << 60);
        let input = vec![
            Point3::new(base.clone(), Real::zero(), Real::zero()),
            Point3::new(base.clone() + Real::one(), Real::zero(), Real::zero()),
            Point3::new(base.clone(), Real::one(), Real::zero()),
            Point3::new(base.clone(), Real::zero(), Real::one()),
        ];
        let hull = approximate_convex_hull(&input).unwrap();
        assert!(
            hull.positions
                .iter()
                .any(|point| point.x == base.clone() + Real::one())
        );
    }

    /// Distinguish absence of input from a low-dimensional cloud. Wrong ID
    /// length precedes deduplication, and a group cannot name a missing point.
    #[test]
    fn hull_validates_point_counts_and_group_indices() {
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let empty = convex_hull(&context, &[]).unwrap_err();
        assert_eq!(empty, HypermeshError::EmptyInput);
        let points = [p(0, 0, 0)];
        assert_eq!(
            convex_hull(&context, &points).unwrap_err(),
            HypermeshError::DegeneratePointSet
        );
        let mismatch =
            convex_hull_with_retained_facts(&context, &points, &[vec![1]], &[]).unwrap_err();
        assert_eq!(
            mismatch,
            HypermeshError::PointCountMismatch {
                expected: 1,
                actual: 0
            }
        );
        assert_eq!(empty.to_string(), "mesh operation received empty input");
        assert_eq!(
            mismatch.to_string(),
            "point count mismatch (expected 1, received 0)"
        );
        assert_eq!(
            convex_hull_with_coplanar_groups(&context, &points, &[vec![1]]).unwrap_err(),
            HypermeshError::VertexIndexOutOfBounds {
                index: 1,
                vertex_count: 1
            }
        );
    }

    /// Require the coplanar square to report a degenerate three-dimensional seed.
    #[test]
    fn coplanar_input_is_rejected() {
        let input = vec![p(0, 0, 0), p(1, 0, 0), p(0, 1, 0), p(1, 1, 0)];
        assert_eq!(
            approximate_convex_hull(&input),
            Err(HypermeshError::DegeneratePointSet)
        );
    }

    /// Check all input points against the outward planes of the irregular hull.
    #[test]
    fn irregular_cloud_is_contained_by_every_hull_halfspace() {
        let mut input = vec![
            p(-20, 0, 0),
            p(20, 0, 0),
            p(0, -20, 0),
            p(0, 20, 0),
            p(0, 0, -20),
            p(0, 0, 20),
        ];
        input.extend((0..96).map(|index| {
            p(
                (index * 17 % 31) - 15,
                (index * 23 % 29) - 14,
                (index * 11 % 27) - 13,
            )
        }));

        let hull = approximate_convex_hull(&input).unwrap();
        approximate_polygon_soup(&[hull.as_ref()]).unwrap();
        for triangle in hull.triangles.iter() {
            let [a, b, c] = triangle.indices();
            let plane =
                Plane::from_points(&hull.positions[a], &hull.positions[b], &hull.positions[c]);
            assert!(input.iter().all(|point| {
                approximate_classify_point(point, &plane).unwrap() != Classification::Positive
            }));
        }
    }

    /// Exercise the trusted-ID shortcut directly. Deliberately noncoplanar
    /// coordinates show that the supplied generator relation controls this branch.
    #[test]
    fn retained_ruled_surface_generators_certify_coplanarity() {
        let retained = [
            [0, 1, 2, 20, 30],
            [3, 4, 5, 20, 30],
            [6, 7, 8, 20, 31],
            [9, 10, 11, 20, 31],
        ];
        assert!(opposite_edges_share_ruled_surface(&retained, [0, 1, 2], 3));
        let points = vec![p(0, 0, 0), p(1, 0, 0), p(0, 1, 0), p(0, 0, 1)];
        assert_eq!(
            orientation_index(
                &crate::test_support::approximate_decisions(),
                &points,
                None,
                Some(&retained),
                [0, 1, 2],
                3
            )
            .unwrap(),
            Classification::On
        );
    }
}
