//! Exact linear and projected finite triangulation adapters for regions.
//!
//! [`triangulate_linear_contours`] retains native exact vertices. Finite entry
//! points consume explicitly projected vertices. Region profiles carry the
//! material/hole grouping from [`crate::CurveRegion2`]. Callers supplying raw rings
//! provide that grouping directly. Hypertri owns the ear-clipping predicates.

use crate::finite_projection::normalize_finite_ring_vertices;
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
pub fn triangulate_linear_contours(
    context: &hypertri::TriangulationContext,
    material: &crate::Contour2,
    holes: &[crate::Contour2],
) -> hypertri::Result<hypertri::TriangulationOutcome<Vec<[crate::Point2; 3]>>> {
    let mut vertices = Vec::new();
    let mut hole_indices = Vec::new();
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
    let points = vertices
        .iter()
        .map(|p| hypertri::Point2::new(p.x().clone(), p.y().clone()))
        .collect::<Vec<_>>();
    let outcome = hypertri::earcut(context, &points, &hole_indices)?;
    if !outcome.value.len().is_multiple_of(3) {
        return Err(hypertri::Error::InvalidInput {
            reason: "triangulation returned incomplete triangle indices",
        });
    }
    let triangles = outcome
        .value
        .as_chunks::<3>()
        .0
        .iter()
        .map(|indices| {
            let [a, b, c] = indices.map(|i| vertices.get(i).cloned());
            match (a, b, c) {
                (Some(a), Some(b), Some(c)) => Ok([a, b, c]),
                _ => Err(hypertri::Error::InvalidInput {
                    reason: "triangulation returned an out-of-range vertex index",
                }),
            }
        })
        .collect::<hypertri::Result<Vec<_>>>()?;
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

/// Gather one start vertex per edge and require cyclic incidence before ear clipping.
/// Unchecked lines also need a nonzero-length decision under the selected policy.
fn append_linear_ring_vertices(
    ring: &crate::Contour2,
    policy: &CurveContext,
    vertices: &mut Vec<crate::Point2>,
) -> hypertri::Result<()> {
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
pub fn triangulate_finite_rings(
    material: &[[f64; 2]],
    holes: &[&[[f64; 2]]],
) -> crate::ExactCurveResult<Vec<FiniteTriangle2>> {
    triangulate_finite_rings_with_policy(material, holes, &crate::policy::principal_context())
        .map(CurveOutcome::into_value)
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(crate::CurveOperation2::Subdivision, cause)
        })
}

/// [`triangulate_finite_rings`] under an explicit predicate policy.
pub(crate) fn triangulate_finite_rings_with_policy(
    material: &[[f64; 2]],
    holes: &[&[[f64; 2]]],
    policy: &CurveContext,
) -> CurveResult<CurveOutcome<Vec<FiniteTriangle2>>> {
    let mut vertices = Vec::new();
    let mut exact = Vec::new();
    let mut hole_indices = Vec::new();
    for (index, ring) in std::iter::once(material)
        .chain(holes.iter().copied())
        .enumerate()
    {
        let normalized = normalize_finite_ring_vertices(ring)?;
        if normalized.len() < 3 {
            continue;
        }
        validate_no_repeated_ring_vertices(&normalized)?;
        if index != 0 {
            if vertices.is_empty() {
                return Err(CurveError::HoleWithoutMaterial);
            }
            hole_indices.push(vertices.len());
        }
        for [x, y] in normalized {
            vertices.push([x, y]);
            exact.push(hypertri::Point2::new(
                Real::try_from(x)?,
                Real::try_from(y)?,
            ));
        }
    }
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
    if !indices.len().is_multiple_of(3) {
        return Err(CurveError::Topology(
            "finite triangulation returned an incomplete triangle index group".into(),
        ));
    }
    indices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|triangle| {
            Ok([
                *vertices.get(triangle[0]).ok_or_else(|| {
                    CurveError::Topology(
                        "finite triangulation returned a vertex index outside its profile".into(),
                    )
                })?,
                *vertices.get(triangle[1]).ok_or_else(|| {
                    CurveError::Topology(
                        "finite triangulation returned a vertex index outside its profile".into(),
                    )
                })?,
                *vertices.get(triangle[2]).ok_or_else(|| {
                    CurveError::Topology(
                        "finite triangulation returned a vertex index outside its profile".into(),
                    )
                })?,
            ])
        })
        .collect()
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

    /// [`Self::triangulate`] under an explicit predicate policy.
    pub(crate) fn triangulate_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Vec<FiniteTriangle2>>> {
        let hole_refs = self
            .holes()
            .iter()
            .map(|hole| hole.points())
            .collect::<Vec<_>>();
        triangulate_finite_rings_with_policy(self.material().points(), &hole_refs, policy)
    }
}

#[cfg(test)]
/// Validate downstream triangle index data before materializing a finite mesh.
mod tests {
    use super::triangles_from_indices;

    #[test]
    /// Reject both a trailing pair and a complete triple with an invalid vertex.
    fn invalid_triangulation_indices_are_not_silently_dropped() {
        let vertices = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]];
        assert!(triangles_from_indices(&vertices, &[0, 1]).is_err());
        assert!(triangles_from_indices(&vertices, &[0, 1, 3]).is_err());
    }
}
