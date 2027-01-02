//! Exact linear and projected finite triangulation adapters for regions.
//!
//! [`triangulate_linear_contours`] retains native exact vertices. Finite entry
//! points consume explicitly projected vertices. Region profiles carry the
//! material/hole grouping from [`crate::CurveRegion2`]. Callers supplying raw rings
//! provide that grouping directly. Hypertri owns the ear-clipping predicates.

use crate::finite_projection::normalize_finite_ring_vertices;
use crate::policy::{check_curve_work, require_projection};
use crate::storage::{collect_exact, push, reserve_for_append};
use crate::{
    CurveCertainty, CurveContext, CurveError, CurveOutcome, CurveResult, FiniteRegionProfile2, Real,
};

/// A finite triangle emitted from a projected region profile.
///
/// The coordinates are projection-boundary `f64` values. Exact CAD topology
/// remains in [`crate::CurveRegion2`]; this type is intended for mesh generation,
/// rendering, and export layers.
pub type FiniteTriangle2 = [[f64; 2]; 3];

/// Triangulate native linear material/hole contours without quantizing vertices.
///
/// The caller supplies material and hole ownership. Each native ring must have
/// connected, nondegenerate line edges. The explicit policy governs replay of
/// the junction evidence and ear clipping. Each triangle uses the original
/// start vertex at each selected junction. Its receipt includes both stages.
/// Unresolved edge lengths and junctions carry their contour diagnostic with
/// no Hyperlimit refinement record. During clipping, Hypertri preserves
/// the request from the predicate that blocked the triangulation.
/// A refused adapter buffer returns [`hypertri::Error::ReservationFailed`]
/// with the operation and the original reservation error.
pub fn triangulate_linear_contours(
    context: &hypertri::TriangulationContext,
    material: &crate::Contour2,
    holes: &[crate::Contour2],
) -> hypertri::Result<hypertri::TriangulationOutcome<Vec<[crate::Point2; 3]>>> {
    let mut vertices = Vec::new();
    let mut hole_indices = linear_buffer(holes.len(), "linear contour hole offsets")?;
    let validation = crate::evaluate_under(context.predicate_policy(), || {
        let policy = crate::policy::principal_context();
        for (i, ring) in std::iter::once(material).chain(holes).enumerate() {
            if i != 0 {
                hole_indices.push(vertices.len());
            }
            append_linear_ring_vertices(ring, &policy, &mut vertices)?;
        }
        Ok(())
    });
    let contour_certainty = validation.certainty();
    validation.into_unverified()?;
    let mut points = linear_buffer(vertices.len(), "linear contour coordinates")?;
    points.extend(
        vertices
            .iter()
            .map(|p| hypertri::Point2::new(p.x().clone(), p.y().clone())),
    );
    let outcome = hypertri::earcut(context, &points, &hole_indices)?;
    if !outcome.value.len().is_multiple_of(3) {
        return Err(hypertri::Error::InvalidInput {
            reason: "triangulation returned incomplete triangle indices",
        });
    }
    let triples = outcome.value.as_chunks::<3>().0;
    let mut triangles = linear_buffer(triples.len(), "linear contour triangles")?;
    for indices in triples {
        let [a, b, c] = indices.map(|i| vertices.get(i).cloned());
        let (Some(a), Some(b), Some(c)) = (a, b, c) else {
            return Err(hypertri::Error::InvalidInput {
                reason: "triangulation returned an out-of-range vertex index",
            });
        };
        triangles.push([a, b, c]);
    }
    Ok(hypertri::TriangulationOutcome {
        value: triangles,
        certainty: match contour_certainty {
            CurveCertainty::Certified => outcome.certainty,
            CurveCertainty::Approximate512Consumed => {
                hypertri::TriangulationCertainty::Approximate512Consumed
            }
        },
    })
}

/// Reserve a known number of elements while keeping the allocator
/// diagnostic required by the native Hypertri result.
fn linear_buffer<T>(len: usize, operation: &'static str) -> hypertri::Result<Vec<T>> {
    let mut row = Vec::new();
    row.try_reserve_exact(len)
        .map_err(|source| hypertri::Error::ReservationFailed { operation, source })?;
    Ok(row)
}

/// Gather one start vertex per edge and require cyclic incidence before ear clipping.
/// Unchecked lines also need a nonzero-length decision under the selected policy.
fn append_linear_ring_vertices(
    ring: &crate::Contour2,
    policy: &CurveContext,
    vertices: &mut Vec<crate::Point2>,
) -> hypertri::Result<()> {
    vertices
        .try_reserve(ring.segments().len())
        .map_err(|source| hypertri::Error::ReservationFailed {
            operation: "linear contour vertices",
            source,
        })?;
    for segment in ring.segments() {
        let crate::Segment2::Line(line) = segment else {
            return Err(hypertri::Error::UnsupportedFeature {
                feature: "nonlinear contour triangulation",
            });
        };
        if !line.endpoints_decided_distinct() {
            match crate::segment::points_equal(line.start(), line.end(), policy) {
                Some(false) => {}
                Some(true) => {
                    return Err(hypertri::Error::InvalidInput {
                        reason: "zero-length contour edge",
                    });
                }
                None => {
                    return Err(hypertri::Error::PredicateUndecided {
                        predicate: "contour edge length",
                        refinement: None,
                    });
                }
            }
        }
        vertices.push(line.start().clone());
    }
    ring.validate_connections(policy)
        .map_err(|error| match error {
            CurveError::AmbiguousCurveStringConnection
            | CurveError::IncompatiblePredicatePolicy => hypertri::Error::PredicateUndecided {
                predicate: "contour junction",
                refinement: None,
            },
            _ => hypertri::Error::InvalidInput {
                reason: "expected a nonempty connected contour",
            },
        })
}

/// Triangulates a finite material ring with owned finite hole rings.
///
/// This function is the low-level adapter for consumers that already hold
/// projected profile rings. It normalizes repeated adjacent and closing
/// vertices, lifts finite coordinates into hyperreal-backed hypertri points,
/// and returns finite triangles by index into the normalized boundary vertices.
/// Nonfinite coordinates or repeated nonadjacent vertices in an admitted ring fail
/// validation. Rings with fewer than three vertices after normalization contribute
/// no boundary. If the material collapses, each hole must also collapse for the
/// result to be empty. A surviving hole returns [`CurveError::HoleWithoutMaterial`].
/// Callers supply hole ownership. Hypertri evaluates predicates on the lifted finite
/// data. Its failures remain accessible through [`CurveError::Triangulation`].
/// This adapter uses [`hypertri::earcut`] for supplied material and hole boundaries.
/// With no surviving holes, a zero signed-area shell can yield no triangles even
/// when its edges cross. If a hole survives normalization, Hypertri rejects a
/// zero signed-area shell and its error is carried by [`CurveError::Triangulation`].
/// Callers requiring a proof of simplicity must establish it before using this result.
/// Work denial or a refused adapter buffer blocks the entire result.
/// An empty list is published only after all supplied rings have been checked.
pub fn triangulate_finite_rings(
    material: &[[f64; 2]],
    holes: &[&[[f64; 2]]],
) -> crate::ExactCurveResult<Vec<FiniteTriangle2>> {
    triangulate_finite_rings_with_policy(
        material,
        holes.iter().copied(),
        &crate::policy::principal_context(),
    )
    .map(CurveOutcome::into_value)
    .map_err(|cause| {
        crate::ExactCurveError::invalid_unattributed(crate::CurveOperation2::Subdivision, cause)
    })
}

/// Normalize the material first and visit borrowed holes in caller order.
/// Reserve both representations for each ring before appending its vertices.
/// The receipt records the decisions made on the lifted binary64 inputs.
fn triangulate_finite_rings_with_policy<'a>(
    material: &'a [[f64; 2]],
    holes: impl Iterator<Item = &'a [[f64; 2]]>,
    policy: &CurveContext,
) -> CurveResult<CurveOutcome<Vec<FiniteTriangle2>>> {
    let mut vertices = Vec::new();
    let mut exact = Vec::new();
    let mut hole_indices = Vec::new();
    for (index, ring) in std::iter::once(material).chain(holes).enumerate() {
        check_curve_work()?;
        let normalized = normalize_finite_ring_vertices(ring)?;
        if normalized.len() < 3 {
            continue;
        }
        validate_no_repeated_ring_vertices(&normalized)?;
        if index != 0 {
            if vertices.is_empty() {
                return Err(CurveError::HoleWithoutMaterial);
            }
            require_projection(push(&mut hole_indices, vertices.len()))?;
        }
        require_projection(reserve_for_append(&mut vertices, normalized.len()))?;
        require_projection(reserve_for_append(&mut exact, normalized.len()))?;
        for [x, y] in normalized {
            vertices.push([x, y]);
            exact.push(hypertri::Point2::new(
                Real::try_from(x)?,
                Real::try_from(y)?,
            ));
        }
    }
    check_curve_work()?;
    if vertices.is_empty() {
        return Ok(CurveOutcome::new(Vec::new(), CurveCertainty::Certified));
    }

    let context = hypertri::TriangulationContext::new(policy.predicate_policy());
    let outcome =
        hypertri::earcut(&context, &exact, &hole_indices).map_err(CurveError::Triangulation)?;
    let certainty = match outcome.certainty {
        hypertri::TriangulationCertainty::Certified => CurveCertainty::Certified,
        hypertri::TriangulationCertainty::Approximate512Consumed => {
            CurveCertainty::Approximate512Consumed
        }
    };
    triangles_from_indices(&vertices, &outcome.value)
        .map(|triangles| CurveOutcome::new(triangles, certainty))
}

/// Materialize complete triples of validated vertex indices. A malformed group or
/// out-of-range index fails the entire triangulation.
fn triangles_from_indices(
    vertices: &[[f64; 2]],
    indices: &[usize],
) -> CurveResult<Vec<FiniteTriangle2>> {
    check_curve_work()?;
    if !indices.len().is_multiple_of(3) {
        return Err(CurveError::Topology(
            "finite triangulation returned an incomplete triangle index group".into(),
        ));
    }
    let vertex = |i: usize| {
        vertices.get(i).copied().ok_or_else(|| {
            CurveError::Topology(
                "finite triangulation returned a vertex index outside its profile".into(),
            )
        })
    };
    require_projection(collect_exact(indices.as_chunks::<3>().0.iter().map(
        |&[a, b, c]| Ok::<_, CurveError>([vertex(a)?, vertex(b)?, vertex(c)?]),
    ))?)
}

/// Check an already normalized finite ring for repeated vertices by exact `f64` equality.
fn validate_no_repeated_ring_vertices(ring: &[[f64; 2]]) -> CurveResult<()> {
    for (index, point) in ring.iter().enumerate() {
        if ring[index + 1..].iter().any(|candidate| candidate == point) {
            return Err(CurveError::Topology(
                "finite triangulation ring must not contain repeated non-adjacent vertices".into(),
            ));
        }
    }
    Ok(())
}

impl FiniteRegionProfile2 {
    /// Triangulates this projected material-with-holes profile.
    ///
    /// Hole ownership was decided by hypercurve before this finite profile was
    /// built. Hypertri triangulates the finite rings in those roles under the
    /// active predicate policy. The triangles use the projected boundary vertices.
    /// Work or storage refusal withholds all triangles, as in [`triangulate_finite_rings`].
    pub fn triangulate(&self) -> crate::ExactCurveResult<Vec<FiniteTriangle2>> {
        self.triangulate_with_policy(&crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Subdivision,
                    cause,
                )
            })
    }

    /// Pass each borrowed hole directly to the finite adapter and keep
    /// the clipping receipt with the full set of faces.
    pub(crate) fn triangulate_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Vec<FiniteTriangle2>>> {
        triangulate_finite_rings_with_policy(
            self.material().points(),
            self.holes().iter().map(|hole| hole.points()),
            policy,
        )
    }
}

#[cfg(test)]
/// Validate downstream triangle index data before materializing a finite mesh.
mod tests {
    use super::triangles_from_indices;
    use crate::storage::{interrupt_growth, interrupt_workspace_for, refuse_workspace_for};
    use crate::test_support::{after_denial, perforated_triangle};
    use crate::{CurveOperation2, ExactCurveError, FiniteProjectionOptions, UncertaintyReason};

    /// The material is counterclockwise and the hole clockwise. Every
    /// remaining directed edge must be paired with its reverse. Require
    /// each face to use three distinct vertices of the original rings.
    fn assert_perforated_boundary<T: PartialEq>(faces: &[[T; 3]], vertices: [T; 6]) {
        let mut edges = [[0; 6]; 6];
        for face in faces {
            let [a, b, c] = face.each_ref().map(|p| {
                vertices
                    .iter()
                    .position(|v| v == p)
                    .expect("original vertex")
            });
            for (i, j) in [(a, b), (b, c), (c, a)] {
                assert_ne!(i, j);
                edges[i][j] += 1;
                assert_eq!(edges[i][j], 1);
            }
        }
        for (i, j) in [(0, 1), (1, 2), (2, 0), (3, 5), (5, 4), (4, 3)] {
            assert_eq!(edges[i][j], 1);
            assert_eq!(edges[j][i], 0);
            edges[i][j] = 0;
        }
        for (i, row) in edges.iter().enumerate() {
            for (j, &count) in row.iter().enumerate() {
                assert_eq!(count, edges[j][i]);
            }
        }
    }

    /// Outer and inner axes in positive order, before reversing the hole.
    const CORNERS: [[i32; 2]; 6] = [[0, 0], [10, 0], [0, 10], [1, 1], [3, 1], [1, 3]];

    /// The outer triangle has legs of length ten. Removing a triangle
    /// with legs of length two leaves six triangles with total area 48.
    /// Rejecting a vertex row, a hole offset or the final faces must
    /// leave the projected profile available for an unchanged retry.
    #[test]
    fn finite_triangle_storage() {
        let profiles = perforated_triangle()
            .project_to_finite_profiles(&FiniteProjectionOptions::try_new(0.01).unwrap())
            .unwrap();
        let query = || profiles[0].triangulate();
        let blocked = |reason| {
            Err(ExactCurveError::blocked_unattributed(
                CurveOperation2::Subdivision,
                reason,
            ))
        };
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            crate::evaluate_under(policy, || {
                let refused = blocked(UncertaintyReason::StorageUnavailable);
                assert_eq!(interrupt_growth::<[f64; 2], _>(0, None, query), refused);
                assert_eq!(
                    interrupt_growth::<hypertri::Point2, _>(0, None, query),
                    refused
                );
                assert_eq!(interrupt_growth::<usize, _>(0, None, query), refused);
                assert_eq!(
                    refuse_workspace_for::<super::FiniteTriangle2, _>(6, query),
                    refused
                );
                let token = crate::CancellationToken::new();
                let attempt = hypersolve::work_budget::with_cancellable_budget(
                    crate::WorkBudget::UNLIMITED,
                    &token,
                    || {
                        assert_eq!(
                            interrupt_workspace_for::<super::FiniteTriangle2, _>(
                                6,
                                0,
                                Some(token.clone()),
                                query
                            ),
                            blocked(UncertaintyReason::BudgetExhausted)
                        );
                    },
                );
                assert_eq!(
                    attempt.result.unwrap_err().kind(),
                    crate::WorkKind::Cancellation
                );
                let faces = query().unwrap();
                assert_eq!(faces.len(), 6);
                assert_perforated_boundary(&faces, CORNERS.map(|p| p.map(f64::from)));
                let mut twice_area = 0.;
                for [a, b, c] in faces {
                    let area = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
                    assert!(area > 0.);
                    twice_area += area;
                }
                assert_eq!(twice_area, 96.);
            })
            .certified()
            .unwrap();
        }
    }

    /// No index buffer may publish a triangle or even a successful
    /// empty mesh after work denial. Retry uses the exact input order.
    #[test]
    fn finite_triangle_denied_publication() {
        let vertices = [[0., 0.], [4., 0.], [0., 3.]];
        for indices in [&[][..], &[2, 0, 1]] {
            after_denial(|| {
                assert_eq!(
                    triangles_from_indices(&vertices, indices),
                    Err(crate::CurveError::Blocked {
                        reason: UncertaintyReason::BudgetExhausted
                    })
                );
            });
        }
        assert_eq!(
            triangles_from_indices(&vertices, &[2, 0, 1]).unwrap(),
            [[vertices[2], vertices[0], vertices[1]]]
        );
    }

    /// Refuse the native output row after clipping. Preserve the
    /// reservation error and a complete six-face retry on both policies.
    #[test]
    fn linear_triangle_storage() {
        let (material, holes) = perforated_triangle().boundary_profiles().unwrap()[0]
            .sample_to_linear_contours(&FiniteProjectionOptions::try_new(0.01).unwrap())
            .unwrap();
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = hypertri::TriangulationContext::new(policy);
            let query = || super::triangulate_linear_contours(&context, &material, &holes);
            let requests = crate::bezier_offset::matching_rows::<[crate::Point2; 3]>(6, || {
                assert_eq!(query().unwrap().value.len(), 6);
            });
            assert!(requests > 0);
            let refusal = crate::bezier_offset::refuse_matching_row::<[crate::Point2; 3], _>(
                6,
                requests - 1,
                query,
            )
            .unwrap_err();
            assert!(matches!(
                refusal,
                hypertri::Error::ReservationFailed {
                    operation: "linear contour triangles",
                    ..
                }
            ));
            assert!(
                std::error::Error::source(&refusal)
                    .unwrap()
                    .is::<std::collections::TryReserveError>()
            );
            let faces = query().unwrap();
            assert_eq!(faces.value.len(), 6);
            assert_perforated_boundary(
                &faces.value,
                CORNERS.map(|[x, y]| crate::Point2::from_values(x, y)),
            );
            assert_eq!(faces.certainty, hypertri::TriangulationCertainty::Certified);
        }
    }

    #[test]
    /// Reject both a trailing pair and a complete triple with an invalid vertex.
    fn invalid_triangulation_indices_are_not_silently_dropped() {
        let vertices = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]];
        assert!(triangles_from_indices(&vertices, &[0, 1]).is_err());
        assert!(triangles_from_indices(&vertices, &[0, 1, 3]).is_err());
    }
}
