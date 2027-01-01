//! Project the origin onto a small convex hull with exact arithmetic.
//!
//! Collision, distance, and geometric optimization algorithms repeatedly need
//! the closest point in the convex hull of a handful of points. This module
//! enumerates nonempty vertex subsets and solves the affine projection on
//! each independent subset. Every minimum has a representation with positive
//! weights on an independent subset, even for repeated or dependent inputs.
//! An unresolved comparison or solve leaves a feasible upper bound.

use std::cmp::Ordering;

use hyperreal::{Real, RealSign};

use crate::bareiss::filled_grid;
use crate::bivariate_arithmetic::zero_power_row;
use crate::integer_interpolation::{array_row, reserved_row};
use crate::root_isolation::copy_row;
use crate::{BareissError, PredicatePolicy, solve_dense_linear_system_bareiss};

/// Configuration for exact small-simplex projection.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SimplexProjectionConfig {
    /// Requested vertex cap. Enumeration inspects `2^n - 1` subsets and requires `n < usize::BITS`.
    pub max_vertices: usize,
    /// Binary refinement floor for barycentric signs and distance orderings. The strict
    /// linear solver can try additional certified predicates for an unresolved pivot.
    pub min_precision: i32,
}

impl Default for SimplexProjectionConfig {
    /// Admit up to eight vertices and use the predicate layer’s default refinement floor.
    fn default() -> Self {
        Self {
            max_vertices: 8,
            min_precision: hyperlimit::PredicatePolicy::MAX_REFINEMENT_PRECISION,
        }
    }
}

/// An input or resource failure that prevents simplex projection.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SimplexProjectionError {
    /// A subset, candidate, dense solve or replay table could not be reserved.
    StorageUnavailable,
    /// Active work denial during face enumeration or its dense Gram solve.
    WorkDenied(
        /// Original solver budget receipt.
        crate::work_budget::BudgetExceeded,
    ),
    /// No vertices were supplied.
    EmptySimplex,
    /// Vertex coordinate dimensions differ or are zero.
    DimensionMismatch,
    /// The supplied vertices exceed the configured cap or the face-mask width.
    VertexLimitExceeded {
        /// Supplied vertex count.
        vertex_count: usize,
        /// Smaller of the configured cap and `usize::BITS - 1`.
        max_vertices: usize,
    },
}

impl From<std::collections::TryReserveError> for SimplexProjectionError {
    /// A missing table cannot justify discarding a subset from the minimum search.
    fn from(_: std::collections::TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Proof status for the returned closest-point candidate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SimplexProjectionStatus {
    /// Every relevant sign/order decision was certified.
    Certified,
    /// A face solve, weight sign or distance comparison remained unresolved.
    Unknown,
}

/// Exact closest-point and barycentric report.
#[derive(Clone, Debug, PartialEq)]
pub struct SimplexProjectionReport {
    /// Certification status.
    pub status: SimplexProjectionStatus,
    /// Feasible point in the hull. When certified, this minimizes distance to the origin.
    /// Otherwise its distance is an upper bound on the minimum.
    pub closest_point: Vec<Real>,
    /// Squared Euclidean distance of `closest_point`.
    pub squared_distance: Real,
    /// Barycentric weights in source vertex order.
    pub barycentric_weights: Vec<Real>,
    /// Source vertex indices carrying nonzero candidate weights.
    pub active_vertices: Vec<usize>,
    /// Number of nonempty vertex subsets inspected, including dependent subsets.
    pub inspected_faces: usize,
    /// Number of affine-dependent faces skipped after a certified singular solve.
    pub singular_faces: usize,
    /// Number of faces whose solve or nonnegativity could not be certified.
    pub unknown_faces: usize,
    /// Number of feasible candidates whose distance ordering was undecidable.
    pub unknown_orderings: usize,
}

/// Search the convex hull of up to eight vertices for a point closest to the origin.
/// Check [`SimplexProjectionReport::status`] before treating the distance as minimal.
/// See [`project_origin_onto_simplex_with_config`] for input and failure conditions.
pub fn project_origin_onto_simplex(
    vertices: &[Vec<Real>],
) -> Result<SimplexProjectionReport, SimplexProjectionError> {
    project_origin_onto_simplex_with_config(vertices, SimplexProjectionConfig::default())
}

/// Minimize squared Euclidean distance over the convex hull of the supplied vertices.
/// All vertices must have the same positive dimension. Repetitions and affine
/// dependencies are allowed. Each nonempty subset supplies a candidate affine
/// projection. Negative weights exclude it, and singular systems defer to smaller
/// subsets. Equal distances retain the first candidate in ascending subset-mask
/// order. With [`SimplexProjectionStatus::Unknown`], the returned point is
/// feasible but its squared norm only bounds the minimum from above.
///
/// Enumeration visits `2^n - 1` subsets for `n` vertices. Invalid shapes and
/// vertex limits are checked first. Work denial and refused vector reservations
/// discard all provisional candidates. Polls between subsets and during the
/// solve do not bound individual scalar operations or their allocations.
pub fn project_origin_onto_simplex_with_config(
    vertices: &[Vec<Real>],
    config: SimplexProjectionConfig,
) -> Result<SimplexProjectionReport, SimplexProjectionError> {
    let Some(dimension) = vertices.first().map(Vec::len) else {
        return Err(SimplexProjectionError::EmptySimplex);
    };
    if dimension == 0 || vertices.iter().any(|vertex| vertex.len() != dimension) {
        return Err(SimplexProjectionError::DimensionMismatch);
    }
    let max_vertices = config.max_vertices.min(usize::BITS as usize - 1);
    if vertices.len() > max_vertices {
        return Err(SimplexProjectionError::VertexLimitExceeded {
            vertex_count: vertices.len(),
            max_vertices,
        });
    }

    let poll = || crate::work_budget::check_work().map_err(SimplexProjectionError::WorkDenied);
    poll()?;
    let mut indices = reserved_row(vertices.len())?;
    let mut best: Option<FaceCandidate> = None;
    let mut inspected_faces = 0;
    let mut singular_faces = 0;
    let mut unknown_faces = 0;
    let mut unknown_orderings = 0;
    for mask in 1_usize..(1_usize << vertices.len()) {
        poll()?;
        inspected_faces += 1;
        indices.clear();
        indices.extend((0..vertices.len()).filter(|index| mask & (1_usize << index) != 0));
        let candidate = if indices.len() == 1 {
            Some(single_vertex_candidate(vertices, indices[0])?)
        } else {
            match solve_face(vertices, &indices, config.min_precision)? {
                FaceSolve::Candidate(candidate) => Some(candidate),
                FaceSolve::Outside => None,
                FaceSolve::Singular => {
                    singular_faces += 1;
                    None
                }
                FaceSolve::Unknown => {
                    unknown_faces += 1;
                    None
                }
            }
        };
        let Some(candidate) = candidate else {
            continue;
        };
        match &best {
            None => best = Some(candidate),
            Some(current) => match compare_real(
                &candidate.squared_distance,
                &current.squared_distance,
                config.min_precision,
            ) {
                Some(Ordering::Less) => best = Some(candidate),
                Some(Ordering::Equal | Ordering::Greater) => {}
                None => unknown_orderings += 1,
            },
        }
    }

    // Singleton faces are always feasible, so a valid nonempty input has a best.
    let best = best.expect("a nonempty simplex always has a singleton face candidate");
    poll()?;
    Ok(SimplexProjectionReport {
        status: if unknown_faces == 0 && unknown_orderings == 0 {
            SimplexProjectionStatus::Certified
        } else {
            SimplexProjectionStatus::Unknown
        },
        closest_point: best.point,
        squared_distance: best.squared_distance,
        barycentric_weights: best.weights,
        active_vertices: best.active_vertices,
        inspected_faces,
        singular_faces,
        unknown_faces,
        unknown_orderings,
    })
}

/// One feasible convex combination whose squared norm participates in the minimum search.
struct FaceCandidate {
    /// Weighted sum in the original coordinate space.
    point: Vec<Real>,
    /// Squared Euclidean norm of the retained point.
    squared_distance: Real,
    /// One barycentric weight per input vertex, zero outside this subset.
    weights: Vec<Real>,
    /// Source indices whose certified weights are positive.
    active_vertices: Vec<usize>,
}

/// Outcome for the affine projection onto the span of one vertex subset.
enum FaceSolve {
    /// A replayed stationary point with nonnegative barycentric weights.
    Candidate(
        /// Feasible affine minimizer in source vertex order.
        FaceCandidate,
    ),
    /// A negative weight excludes this affine minimizer from the face.
    Outside,
    /// Affine dependence prevents a unique barycentric solution on this subset.
    Singular,
    /// The solver or a weight predicate could not certify a decision.
    Unknown,
}

/// Use the vertex itself with unit weight, which requires no linear solve.
fn single_vertex_candidate(
    vertices: &[Vec<Real>],
    index: usize,
) -> Result<FaceCandidate, SimplexProjectionError> {
    let point = copy_row(&vertices[index])?;
    let mut weights = zero_power_row(vertices.len())?;
    weights[index] = Real::one();
    Ok(FaceCandidate {
        squared_distance: squared_norm(&point),
        point,
        weights,
        active_vertices: array_row([index])?,
    })
}

/// Solve the Gram system with a sum-to-one multiplier, then check each weight before constructing the point.
fn solve_face(
    vertices: &[Vec<Real>],
    indices: &[usize],
    min_precision: i32,
) -> Result<FaceSolve, SimplexProjectionError> {
    let count = indices.len();
    let mut matrix = filled_grid(count + 1, count + 1, Real::zero())?;
    for row in 0..count {
        for column in 0..count {
            matrix[row][column] = dot(&vertices[indices[row]], &vertices[indices[column]]);
        }
        matrix[row][count] = Real::one();
        matrix[count][row] = Real::one();
    }
    let mut rhs = zero_power_row(count + 1)?;
    rhs[count] = Real::one();
    let solution = match solve_dense_linear_system_bareiss(
        &matrix,
        &rhs,
        min_precision,
        PredicatePolicy::STRICT,
    ) {
        Ok(report) => report.solution,
        Err(BareissError::WorkDenied(error)) => {
            return Err(SimplexProjectionError::WorkDenied(error));
        }
        Err(BareissError::StorageUnavailable) => {
            return Err(SimplexProjectionError::StorageUnavailable);
        }
        Err(BareissError::Singular { .. }) => return Ok(FaceSolve::Singular),
        Err(
            BareissError::UndecidedPivot { .. }
            | BareissError::UnsupportedDivision { .. }
            | BareissError::UnsupportedSolutionDivision { .. }
            | BareissError::UnknownResidual,
        ) => return Ok(FaceSolve::Unknown),
        Err(BareissError::DimensionMismatch) => {
            unreachable!("the constructed Gram system is square")
        }
    };
    let local_weights = &solution[..count];
    for weight in local_weights {
        match certified_sign(weight, min_precision) {
            Some(RealSign::Negative) => return Ok(FaceSolve::Outside),
            Some(RealSign::Zero | RealSign::Positive) => {}
            None => return Ok(FaceSolve::Unknown),
        }
    }

    let dimension = vertices[0].len();
    let mut point = zero_power_row(dimension)?;
    let mut weights = zero_power_row(vertices.len())?;
    let mut active_vertices = reserved_row(count)?;
    for (local_index, &source_index) in indices.iter().enumerate() {
        let weight = local_weights[local_index].clone();
        weights[source_index] = weight.clone();
        if certified_sign(&weight, min_precision) != Some(RealSign::Zero) {
            active_vertices.push(source_index);
        }
        for axis in 0..dimension {
            point[axis] += weight.clone() * vertices[source_index][axis].clone();
        }
    }
    Ok(FaceSolve::Candidate(FaceCandidate {
        squared_distance: squared_norm(&point),
        point,
        weights,
        active_vertices,
    }))
}

/// Accumulate an exact scalar product for equal-dimension vectors supplied by the caller.
fn dot(left: &[Real], right: &[Real]) -> Real {
    left.iter()
        .zip(right)
        .fold(Real::zero(), |sum, (left, right)| {
            sum + left.clone() * right.clone()
        })
}

/// Return the exact squared distance to the origin without extracting a square root.
fn squared_norm(point: &[Real]) -> Real {
    dot(point, point)
}

/// Order squared distances only when the sign of their difference is certified.
fn compare_real(left: &Real, right: &Real, min_precision: i32) -> Option<Ordering> {
    match certified_sign(&(left - right), min_precision)? {
        RealSign::Negative => Some(Ordering::Less),
        RealSign::Zero => Some(Ordering::Equal),
        RealSign::Positive => Some(Ordering::Greater),
    }
}

/// Refine to the requested binary floor, preserving an unresolved sign.
fn certified_sign(value: &Real, min_precision: i32) -> Option<RealSign> {
    value.refine_sign_until(min_precision)
}

#[cfg(test)]
/// Exact barycentric and admission fixtures for exhaustive subset enumeration.
mod tests {
    use super::*;

    /// Lift a signed integer fixture coordinate into exact arithmetic.
    fn r(value: i64) -> Real {
        Real::from(value)
    }

    /// Build an exact vertex in the dimension of the integer slice.
    fn point(values: &[i64]) -> Vec<Real> {
        values.iter().copied().map(r).collect()
    }

    /// Construct an exact expected weight from a ratio with nonzero denominator.
    fn q(numerator: i64, denominator: i64) -> Real {
        (r(numerator) / r(denominator)).unwrap()
    }

    /// Both the configured enumeration limit and the native mask width constrain admission.
    #[test]
    fn vertex_limit_reports_the_effective_maximum() {
        let width = usize::BITS as usize;
        for (count, configured, effective) in [(2, 1, 1), (width, usize::MAX, width - 1)] {
            let vertices = vec![point(&[0]); count];
            assert_eq!(
                project_origin_onto_simplex_with_config(
                    &vertices,
                    SimplexProjectionConfig {
                        max_vertices: configured,
                        ..Default::default()
                    }
                )
                .unwrap_err(),
                SimplexProjectionError::VertexLimitExceeded {
                    vertex_count: count,
                    max_vertices: effective
                }
            );
        }
    }

    /// The second point is closer by a hidden positive displacement.
    /// Failing to order the squared norms must leave only an upper bound.
    #[test]
    fn an_open_order_does_not_certify_an_incumbent_minimum() {
        let delta = crate::test_support::positive_below_terminal_precision();
        let vertices = [point(&[1]), vec![Real::one() - delta]];
        let report = project_origin_onto_simplex(&vertices).unwrap();
        assert_eq!(report.status, SimplexProjectionStatus::Unknown);
        assert_eq!(report.inspected_faces, 3);
        assert_eq!(report.unknown_orderings, 1);
        assert_eq!(report.active_vertices, [0]);
        assert_eq!(report.barycentric_weights, point(&[1, 0]));
        assert_eq!(report.closest_point, vertices[0]);
        assert_eq!(report.squared_distance, Real::one());
    }

    /// The perpendicular foot on x = 2 bisects the supplied segment.
    #[test]
    fn segment_projection_has_exact_barycentric_witness() {
        let report = project_origin_onto_simplex(&[point(&[2, -1]), point(&[2, 1])]).unwrap();

        assert_eq!(report.status, SimplexProjectionStatus::Certified);
        assert_eq!(report.closest_point, point(&[2, 0]));
        assert_eq!(report.squared_distance, r(4));
        assert_eq!(report.barycentric_weights, vec![q(1, 2), q(1, 2)]);
        assert_eq!(report.active_vertices, vec![0, 1]);
    }

    /// A strictly interior origin selects all three vertices at zero distance.
    #[test]
    fn triangle_containing_origin_projects_to_zero() {
        let report =
            project_origin_onto_simplex(&[point(&[-1, -1]), point(&[1, -1]), point(&[0, 1])])
                .unwrap();

        assert_eq!(report.status, SimplexProjectionStatus::Certified);
        assert_eq!(report.closest_point, point(&[0, 0]));
        assert_eq!(report.squared_distance, Real::zero());
        assert_eq!(report.active_vertices.len(), 3);
    }

    /// The origin is the equal-weight barycenter of these four vertices.
    #[test]
    fn tetrahedron_containing_origin_projects_to_zero() {
        let report = project_origin_onto_simplex(&[
            point(&[1, 1, 1]),
            point(&[-1, -1, 1]),
            point(&[-1, 1, -1]),
            point(&[1, -1, -1]),
        ])
        .unwrap();

        assert_eq!(report.status, SimplexProjectionStatus::Certified);
        assert_eq!(report.closest_point, point(&[0, 0, 0]));
        assert_eq!(report.squared_distance, Real::zero());
        assert_eq!(report.barycentric_weights, vec![q(1, 4); 4]);
    }

    /// Collinear triples still admit the closest singleton after a singular face solve.
    #[test]
    fn affine_dependent_faces_do_not_hide_a_valid_projection() {
        let report =
            project_origin_onto_simplex(&[point(&[1, 0]), point(&[2, 0]), point(&[3, 0])]).unwrap();

        assert_eq!(report.status, SimplexProjectionStatus::Certified);
        assert_eq!(report.closest_point, point(&[1, 0]));
        assert_eq!(report.squared_distance, r(1));
        assert!(report.singular_faces > 0);
    }
}
