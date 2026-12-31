//! Select a polygon triangulator from the algorithms compiled into Hypertri.
//!
//! Enable `runtime-select` together with `earcut`, `cdt` or both. Without
//! either algorithm all three entry points return [`crate::Error::UnsupportedFeature`]
//! before checking the rings, even for empty input. The `nd` feature does
//! not provide a polygon triangulator.
//!
//! [`PolygonTriangulationAlgorithm::Auto`] uses the sole available algorithm
//! for either quality preference. With both available, the default
//! [`QualityPolicy::PreserveBoundary`] selects ear clipping.
//! [`QualityPolicy::PreferDelaunay`] selects constrained Delaunay unless an
//! owned input records a zero-length edge or cannot determine whether an
//! edge has zero length. The cleanup preference also applies if only one
//! coordinate difference has unknown zero status. An explicit closing
//! vertex produces a collapsed closing edge in the raw summaries.
//! [`triangulate_polygon_points`] skips this check for borrowed buffers.
//! Explicit choices bypass automatic selection.
//!
//! CDT opens rings in caller order, retaining a map back to the original
//! indices. Failure to reserve that map, boundary constraints, compacted
//! sites or the tables for selecting interior faces returns
//! [`crate::Error::ReservationFailed`]. Scalar clones and other steps
//! of hull construction can still allocate outside these reservations.
//!
//! This example runs inside Hypertri, so `cfg!` sees Hypertri’s own features.
//!
//! ```
//! use hypertri::{Error, Point2, PredicatePolicy, Real, TriangulationCertainty, TriangulationContext};
//! use hypertri::runtime::{triangulate_polygon_points, TriangulationOptions};
//!
//! let context = TriangulationContext::new(PredicatePolicy::STRICT);
//! let vertices = [(0_i64, 0_i64), (1, 0), (0, 1)]
//!     .map(|(x, y)| Point2::new(Real::from(x), Real::from(y)));
//! let result = triangulate_polygon_points(&context, &vertices, &[], TriangulationOptions::default());
//! if cfg!(any(feature = "earcut", feature = "cdt")) {
//!     let mut outcome = result.unwrap();
//!     assert_eq!(outcome.certainty, TriangulationCertainty::Certified);
//!     outcome.value.sort_unstable();
//!     assert_eq!(outcome.value, [0, 1, 2]);
//! } else {
//!     assert!(matches!(result, Err(Error::UnsupportedFeature {
//!         feature: "compiled polygon triangulation algorithm"
//!     })));
//! }
//! ```

use crate::context::{TriangulationContext, TriangulationOutcome};
use crate::error::Result;
#[cfg(feature = "cdt")]
use crate::polygon::{open_ring_range, polygon_buffer, rings_from_hole_indices};
use crate::predicate_evaluator::PredicateEvaluator;
use crate::types::{Point2, PolygonInput, PolygonInputFacts, TriangleIndices};

/// Polygon triangulation algorithm requested at runtime.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PolygonTriangulationAlgorithm {
    /// Select an available algorithm from input shape and options.
    Auto,
    /// Use the earcut-style polygon algorithm.
    #[cfg(feature = "earcut")]
    Earcut,
    /// Use the constrained-Delaunay path.
    #[cfg(feature = "cdt")]
    ConstrainedDelaunay,
}

/// Triangle quality preference used by [`TriangulationOptions`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum QualityPolicy {
    /// Prefer preserving the input polygon boundary with minimal extra work.
    PreserveBoundary,
    /// Prefer Delaunay-like triangle quality when that algorithm is compiled.
    PreferDelaunay,
}

/// Runtime options shared by polygon triangulation entry points.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct TriangulationOptions {
    /// Algorithm requested by the caller.
    pub algorithm: PolygonTriangulationAlgorithm,
    /// Quality preference used by `Auto`.
    pub quality: QualityPolicy,
}

impl Default for TriangulationOptions {
    /// Choose automatic dispatch with the boundary-preserving preference.
    fn default() -> Self {
        Self {
            algorithm: PolygonTriangulationAlgorithm::Auto,
            quality: QualityPolicy::PreserveBoundary,
        }
    }
}

/// Runtime selection report for one completed polygon triangulation.
///
/// Even for an explicit algorithm, the report retains the requested quality
/// and a copy of the input facts. The surrounding outcome records the
/// certainty of the predicates consumed by the triangulator.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PolygonTriangulationReport {
    /// Algorithm selected for the completed triangulation.
    pub algorithm: PolygonTriangulationAlgorithm,
    /// Requested preference, which does not guarantee a quality bound.
    pub quality: QualityPolicy,
    /// Cached structural facts available to the automatic selector.
    pub facts: PolygonInputFacts,
}

/// Triangulate one exterior and its holes, returning triples of caller vertex indices.
/// Explicit CDT requires simple, disjoint ring boundaries and retains only the
/// polygon interior. The receipt covers normalization and construction together.
pub fn triangulate_polygon(
    context: &TriangulationContext,
    input: &PolygonInput,
    options: TriangulationOptions,
) -> Result<TriangulationOutcome<TriangleIndices>> {
    let evaluator = PredicateEvaluator::new(context);
    let (triangles, _) = triangulate_polygon_selected(&evaluator, input, options)?;
    Ok(evaluator.finish(triangles))
}

/// Return the same indexed result, the actual algorithm and a copy of the cached input facts.
/// Failure to reserve the per-ring report after triangulation returns
/// [`crate::Error::ReservationFailed`] without publishing the triangles.
pub fn triangulate_polygon_with_report(
    context: &TriangulationContext,
    input: &PolygonInput,
    options: TriangulationOptions,
) -> Result<TriangulationOutcome<(TriangleIndices, PolygonTriangulationReport)>> {
    let evaluator = PredicateEvaluator::new(context);
    let (triangles, algorithm) = triangulate_polygon_selected(&evaluator, input, options)?;
    Ok(evaluator.finish((
        triangles,
        PolygonTriangulationReport {
            algorithm,
            quality: options.quality,
            facts: PolygonInputFacts {
                rings: crate::polygon::copy_buffer(
                    &input.facts().rings,
                    "retain polygon ring facts",
                )?,
                ..*input.facts()
            },
        },
    )))
}

/// Triangulate borrowed buffers without building structural scheduling facts.
/// Automatic selection uses quality and compiled features alone. Ring-layout
/// errors and undecided predicates propagate from the selected algorithm.
/// Returned indices address the original buffer, including when CDT removes
/// a repeated closing site before constructing its constraints.
pub fn triangulate_polygon_points(
    context: &TriangulationContext,
    vertices: &[Point2],
    hole_indices: &[usize],
    options: TriangulationOptions,
) -> Result<TriangulationOutcome<TriangleIndices>> {
    #[cfg(not(any(feature = "earcut", feature = "cdt")))]
    let _ = (vertices, hole_indices);

    let algorithm = resolve_algorithm(options)?;
    let evaluator = PredicateEvaluator::new(context);
    let triangles =
        triangulate_polygon_points_with_algorithm(&evaluator, vertices, hole_indices, algorithm)?;
    Ok(evaluator.finish(triangles))
}

/// Resolve the owned input’s options against its cached facts and keep the selected algorithm.
fn triangulate_polygon_selected(
    evaluator: &PredicateEvaluator,
    input: &PolygonInput,
    options: TriangulationOptions,
) -> Result<(TriangleIndices, PolygonTriangulationAlgorithm)> {
    let algorithm = resolve_algorithm_for_facts(options, input.facts())?;
    let triangles = triangulate_polygon_points_with_algorithm(
        evaluator,
        input.vertices(),
        input.hole_indices(),
        algorithm,
    )?;
    Ok((triangles, algorithm))
}

/// Run one resolved algorithm on the supplied evaluator. An unresolved choice is a capability error.
fn triangulate_polygon_points_with_algorithm(
    evaluator: &PredicateEvaluator,
    vertices: &[Point2],
    hole_indices: &[usize],
    algorithm: PolygonTriangulationAlgorithm,
) -> Result<TriangleIndices> {
    #[cfg(not(any(feature = "earcut", feature = "cdt")))]
    let _ = (evaluator, vertices, hole_indices);

    match algorithm {
        #[cfg(feature = "earcut")]
        PolygonTriangulationAlgorithm::Earcut => {
            crate::earcut::triangulate_inner(evaluator, vertices, hole_indices)
        }
        #[cfg(feature = "cdt")]
        PolygonTriangulationAlgorithm::ConstrainedDelaunay => {
            triangulate_polygon_with_cdt(evaluator, vertices, hole_indices)
        }
        PolygonTriangulationAlgorithm::Auto => Err(crate::Error::UnsupportedFeature {
            feature: "compiled polygon triangulation algorithm",
        }),
    }
}

#[cfg(feature = "cdt")]
/// Open explicitly closed rings, triangulate a checked PSLG and select the material side of its boundaries.
fn triangulate_polygon_with_cdt(
    evaluator: &PredicateEvaluator,
    vertices: &[Point2],
    hole_indices: &[usize],
) -> Result<TriangleIndices> {
    let rings = rings_from_hole_indices(vertices, hole_indices)?;
    if rings.exterior().is_empty() {
        return Ok(Vec::new());
    }

    // Each raw position contributes at most one site and one outgoing edge.
    let mut sources = polygon_buffer(vertices.len(), "map polygon source indices")?;
    let mut constraints = polygon_buffer(vertices.len(), "assemble polygon constraints")?;
    append_ring_constraints(
        evaluator,
        vertices,
        rings.exterior(),
        &mut sources,
        &mut constraints,
    )?;
    let exterior_count = sources.len();
    for &hole in rings.holes() {
        append_ring_constraints(evaluator, vertices, hole, &mut sources, &mut constraints)?;
    }

    let points = if sources.len() == vertices.len() {
        std::borrow::Cow::Borrowed(vertices)
    } else {
        let mut compact = polygon_buffer(sources.len(), "compact polygon sites")?;
        compact.extend(sources.iter().map(|&index| vertices[index].clone()));
        std::borrow::Cow::Owned(compact)
    };
    let hull = crate::cdt::constrained_delaunay_convex_hull_inner(evaluator, points, &constraints)?;
    crate::cdt_validate::polygon_interior_indices(
        hull.triangles(),
        &constraints,
        exterior_count,
        &sources,
    )
}

/// Append the open ring in source order. Each compact vertex owns the directed
/// edge to its successor, including the last vertex’s edge back to the first.
/// Both buffers have room for the raw ring. Opening it can only shorten the range.
#[cfg(feature = "cdt")]
fn append_ring_constraints(
    evaluator: &PredicateEvaluator,
    vertices: &[Point2],
    range: crate::polygon::RingRange,
    sources: &mut Vec<usize>,
    constraints: &mut Vec<crate::Constraint>,
) -> Result<()> {
    let ring = open_ring_range(evaluator, vertices, range)?;
    if ring.len() < 3 {
        return Err(crate::Error::InvalidInput {
            reason: "polygon ring is degenerate",
        });
    }

    let start = sources.len();
    sources.extend(ring);
    let end = sources.len();
    constraints.extend(
        (start..end).map(|i| crate::Constraint::new(i, if i + 1 == end { start } else { i + 1 })),
    );
    Ok(())
}

/// Resolve borrowed-buffer options without a structural scan.
fn resolve_algorithm(options: TriangulationOptions) -> Result<PolygonTriangulationAlgorithm> {
    match options.algorithm {
        PolygonTriangulationAlgorithm::Auto => resolve_auto_algorithm(options.quality, None),
        #[cfg(any(feature = "earcut", feature = "cdt"))]
        algorithm => Ok(algorithm),
    }
}

/// Use the owned input’s edge summaries only for an automatic choice.
fn resolve_algorithm_for_facts(
    options: TriangulationOptions,
    facts: &PolygonInputFacts,
) -> Result<PolygonTriangulationAlgorithm> {
    match options.algorithm {
        PolygonTriangulationAlgorithm::Auto => resolve_auto_algorithm(options.quality, Some(facts)),
        #[cfg(any(feature = "earcut", feature = "cdt"))]
        algorithm => Ok(algorithm),
    }
}

/// Choose a compiled algorithm. With both available, a degenerate or unknown edge can favor ear clipping even for a Delaunay preference.
fn resolve_auto_algorithm(
    quality: QualityPolicy,
    facts: Option<&PolygonInputFacts>,
) -> Result<PolygonTriangulationAlgorithm> {
    // Structural-dispatch note: `Auto` consumes only facts already retained on
    // `PolygonInput`; it does not probe primitive coordinates or run topology
    // predicates early. Degenerate or unknown-zero edges are conservative reasons
    // to keep the boundary-preserving earcut path when it is available, because
    // the CDT route has to materialize every ring edge as a constraint before
    // legalization. This is advisory scheduling, not a correctness
    // certificate; the selected algorithm still owns exact orientation and
    // containment predicates.
    let boundary_cleanup_preferred = facts.is_some_and(|facts| {
        facts.known_degenerate_edge_count() > 0 || facts.unknown_edge_zero_status_count() > 0
    });
    #[cfg(not(all(feature = "cdt", feature = "earcut")))]
    let _ = boundary_cleanup_preferred;
    let algorithm = match quality {
        #[cfg(all(feature = "cdt", feature = "earcut"))]
        QualityPolicy::PreferDelaunay if boundary_cleanup_preferred => {
            PolygonTriangulationAlgorithm::Earcut
        }
        #[cfg(feature = "cdt")]
        QualityPolicy::PreferDelaunay => PolygonTriangulationAlgorithm::ConstrainedDelaunay,
        #[cfg(feature = "earcut")]
        QualityPolicy::PreserveBoundary => PolygonTriangulationAlgorithm::Earcut,
        #[cfg(all(feature = "earcut", not(feature = "cdt")))]
        QualityPolicy::PreferDelaunay => PolygonTriangulationAlgorithm::Earcut,
        #[cfg(all(feature = "cdt", not(feature = "earcut")))]
        QualityPolicy::PreserveBoundary => PolygonTriangulationAlgorithm::ConstrainedDelaunay,
        #[allow(unreachable_patterns)]
        _ => PolygonTriangulationAlgorithm::Auto,
    };
    if algorithm == PolygonTriangulationAlgorithm::Auto {
        Err(crate::Error::UnsupportedFeature {
            feature: "compiled polygon triangulation algorithm",
        })
    } else {
        Ok(algorithm)
    }
}

#[cfg(test)]
/// Feature-specific dispatch and polygon normalization fixtures.
mod tests {
    use super::*;
    #[cfg(feature = "cdt")]
    use crate::types::Real;

    #[cfg(feature = "cdt")]
    /// Build an exact integer site for a runtime selection fixture.
    fn point(x: i64, y: i64) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

    #[test]
    /// An unresolved choice has no executable algorithm.
    fn unresolved_auto_cannot_reach_an_algorithm_executor() {
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let evaluator = PredicateEvaluator::new(&context);
        let error = triangulate_polygon_points_with_algorithm(
            &evaluator,
            &[],
            &[],
            PolygonTriangulationAlgorithm::Auto,
        )
        .unwrap_err();
        assert_eq!(
            error,
            crate::Error::UnsupportedFeature {
                feature: "compiled polygon triangulation algorithm"
            }
        );
    }

    #[cfg(feature = "cdt")]
    #[test]
    /// Reject a closed ring with only two vertices after opening.
    fn cdt_ring_constraint_builder_rejects_a_collapsed_closed_ring() {
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let evaluator = PredicateEvaluator::new(&context);
        let vertices = vec![point(0, 0), point(2, 0), point(0, 0)];
        let error = append_ring_constraints(
            &evaluator,
            &vertices,
            crate::polygon::RingRange { start: 0, end: 3 },
            &mut Vec::new(),
            &mut Vec::new(),
        )
        .unwrap_err();
        assert_eq!(
            error,
            crate::Error::InvalidInput {
                reason: "polygon ring is degenerate"
            }
        );
    }

    #[cfg(not(any(feature = "earcut", feature = "cdt")))]
    #[test]
    /// Report unavailable polygon capability when neither backend is compiled.
    fn auto_reports_that_no_polygon_algorithm_was_compiled() {
        let error = resolve_algorithm(TriangulationOptions::default()).unwrap_err();
        assert_eq!(
            error,
            crate::Error::UnsupportedFeature {
                feature: "compiled polygon triangulation algorithm"
            }
        );
    }

    #[cfg(all(feature = "earcut", not(feature = "cdt")))]
    #[test]
    /// Both quality requests route to the sole ear-clipping backend.
    fn earcut_only_build_resolves_both_quality_policies() {
        assert_eq!(
            resolve_auto_algorithm(QualityPolicy::PreserveBoundary, None).unwrap(),
            PolygonTriangulationAlgorithm::Earcut
        );
        assert_eq!(
            resolve_auto_algorithm(QualityPolicy::PreferDelaunay, None).unwrap(),
            PolygonTriangulationAlgorithm::Earcut
        );
    }

    #[cfg(all(feature = "cdt", not(feature = "earcut")))]
    #[test]
    /// Both quality requests route to the sole constrained backend.
    fn cdt_only_build_resolves_both_quality_policies() {
        assert_eq!(
            resolve_auto_algorithm(QualityPolicy::PreserveBoundary, None).unwrap(),
            PolygonTriangulationAlgorithm::ConstrainedDelaunay
        );
        assert_eq!(
            resolve_auto_algorithm(QualityPolicy::PreferDelaunay, None).unwrap(),
            PolygonTriangulationAlgorithm::ConstrainedDelaunay
        );
    }

    #[cfg(all(feature = "earcut", feature = "cdt"))]
    #[test]
    /// An owned ring with a structurally collapsed edge takes the cleanup path.
    fn prefer_delaunay_keeps_boundary_cleanup_on_earcut() {
        let input = PolygonInput::new(
            vec![point(0, 0), point(2, 0), point(2, 0), point(0, 2)],
            vec![],
        );
        assert_eq!(
            resolve_algorithm_for_facts(
                TriangulationOptions {
                    algorithm: PolygonTriangulationAlgorithm::Auto,
                    quality: QualityPolicy::PreferDelaunay,
                },
                input.facts(),
            )
            .unwrap(),
            PolygonTriangulationAlgorithm::Earcut
        );
    }
}
