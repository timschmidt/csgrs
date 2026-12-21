//! Exact-aware Gilbert-Johnson-Keerthi convex collision and distance queries.
//!
//! Support points remain exact Hyper vectors. Each simplex update delegates
//! closest-point and barycentric proof to `hypersolve`, then checks the support
//! optimality condition exactly. Unresolved signs yield partial reports.
//! Support, scalar and solver work failures propagate as typed errors.

use hyperlattice::Vector3;
use hyperreal::{Real, RealSign};
use hypersolve::{
    SimplexProjectionConfig, SimplexProjectionReport, SimplexProjectionStatus,
    project_origin_onto_simplex_with_config,
};

use crate::{AxisAlignedBox3, PhysicsResult};

/// Exact support-map contract for a convex 3D set.
pub trait ExactSupportMap3 {
    /// Return a member attaining the maximum of `point dot direction`. Any maximizer
    /// is valid on a tie, including any member for a zero direction. Return a
    /// typed error if the requested support cannot be established.
    fn support_point_exact(&self, direction: &Vector3) -> PhysicsResult<Vector3>;
}

impl ExactSupportMap3 for AxisAlignedBox3 {
    /// Validate the box and choose an extremal corner coordinate by coordinate.
    fn support_point_exact(&self, direction: &Vector3) -> PhysicsResult<Vector3> {
        Ok(self.support_map(direction.clone())?.support_point)
    }
}

/// One paired support witness in the Minkowski difference `first - second`.
#[derive(Clone, Debug, PartialEq)]
pub struct GjkSupportPoint3 {
    /// Point on the first convex set.
    pub first: Vector3,
    /// Point on the second convex set.
    pub second: Vector3,
    /// Exact Minkowski-difference point `first - second`.
    pub difference: Vector3,
}

/// Certified query classification.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum GjkClassification3 {
    /// The closed convex sets intersect or touch.
    Intersecting,
    /// The closed convex sets are disjoint.
    Separated,
    /// The configured proof path did not decide the relation.
    Unknown,
}

/// Why GJK stopped.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum GjkTermination3 {
    /// Exact simplex projection contains the origin.
    OriginInSimplex,
    /// The support optimality gap certified the current closest point globally.
    SupportOptimality,
    /// The support map repeated a point already in the reduced simplex.
    RepeatedSupport,
    /// A simplex solve or ordering remained explicitly unknown.
    SolverUnknown,
    /// A required exact sign/equality predicate remained unknown.
    PredicateUnknown,
    /// The caller's iteration budget was exhausted.
    IterationLimit,
}

/// Bounded GJK configuration.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct GjkConfig3 {
    /// Maximum simplex projections. The initial support pair is requested even for a zero limit.
    pub max_iterations: usize,
    /// Binary refinement floor for simplex weight signs, distance orderings, and GJK
    /// sign/equality tests. Support providers and strict linear solves have their own predicates.
    pub min_precision: i32,
}

impl Default for GjkConfig3 {
    /// Allow 32 projection iterations and the predicate layer’s default refinement floor.
    fn default() -> Self {
        Self {
            max_iterations: 32,
            min_precision: hyperlimit::PredicatePolicy::MAX_REFINEMENT_PRECISION,
        }
    }
}

/// Exact collision/distance report for two convex support maps.
#[derive(Clone, Debug, PartialEq)]
pub struct GjkQueryReport3 {
    /// Certified intersection classification.
    pub classification: GjkClassification3,
    /// Explicit termination reason.
    pub termination: GjkTermination3,
    /// Number of simplex projection iterations performed.
    pub iterations: usize,
    /// Number of support-map pairs queried.
    pub support_queries: usize,
    /// Support pairs in projection weight order. At the iteration limit these are the
    /// pending vertices for the next projection.
    pub simplex: Vec<GjkSupportPoint3>,
    /// Evidence for this simplex, including an unresolved projection when available.
    /// A pending simplex at the iteration limit has no projection.
    pub projection: Option<SimplexProjectionReport>,
    /// Exact closest point in the Minkowski difference.
    pub closest_difference: Option<Vector3>,
    /// Exact closest witness on the first set.
    pub witness_first: Option<Vector3>,
    /// Exact closest witness on the second set.
    pub witness_second: Option<Vector3>,
    /// Exact squared separation distance. Zero for intersection/contact.
    pub squared_distance: Option<Real>,
    /// Principal square root of the certified squared distance. Zero for contact or intersection.
    pub distance: Option<Real>,
}

/// Run an exact-aware GJK query with default limits.
pub fn gjk_query_3d<A: ExactSupportMap3, B: ExactSupportMap3>(
    first: &A,
    second: &B,
) -> PhysicsResult<GjkQueryReport3> {
    gjk_query_3d_with_config(first, second, GjkConfig3::default())
}

/// Query the closed convex sets through paired support points. A certified zero
/// projection proves contact. Otherwise a repeated active support or a supporting
/// plane through the closest point proves separation. Completed reports include
/// barycentric witnesses on both sets. Unresolved predicates and iteration
/// exhaustion return partial evidence. Support-map errors propagate to the caller.
/// A refused simplex projection returns [`crate::PhysicsError::SimplexProjection`]
/// with its solver diagnostic. An active Hypersolve denial observed at
/// query entry, around a subsequent support pair or before publishing a
/// report gives [`crate::PhysicsError::GjkWorkDenied`]. Support pairs are
/// cooperative calls. Neither the projection count nor the precision
/// floor limits work performed by a support provider. Failure to take
/// the final square root gives [`crate::PhysicsError::ScalarOperation`].
pub fn gjk_query_3d_with_config<A: ExactSupportMap3, B: ExactSupportMap3>(
    first: &A,
    second: &B,
    config: GjkConfig3,
) -> PhysicsResult<GjkQueryReport3> {
    check_query_work()?;
    let report = query_support_maps(first, second, config)?;
    check_query_work()?;
    Ok(report)
}

/// Poll the enclosing scope without reserving a refinement or promotion.
fn check_query_work() -> PhysicsResult<()> {
    match hypersolve::work_budget::exhaustion() {
        Some(receipt) => Err(crate::PhysicsError::GjkWorkDenied(receipt)),
        None => Ok(()),
    }
}

/// Project and reduce successive support simplices. The first projection
/// polls its own budget. The last support pair may terminate the query
/// without another projection.
fn query_support_maps<A: ExactSupportMap3, B: ExactSupportMap3>(
    first: &A,
    second: &B,
    config: GjkConfig3,
) -> PhysicsResult<GjkQueryReport3> {
    let mut support_queries = 1;
    let mut simplex = vec![minkowski_support(
        first,
        second,
        &Vector3::new([Real::one(), Real::zero(), Real::zero()]),
    )?];

    for iteration in 0..config.max_iterations {
        let projection_simplex = simplex.clone();
        let projection = project_origin_onto_simplex_with_config(
            &projection_simplex
                .iter()
                .map(|point| vector_components(&point.difference))
                .collect::<Vec<_>>(),
            SimplexProjectionConfig {
                min_precision: config.min_precision,
                ..Default::default()
            },
        )
        .map_err(crate::PhysicsError::SimplexProjection)?;
        if projection.status != SimplexProjectionStatus::Certified {
            return Ok(unknown_report(
                GjkTermination3::SolverUnknown,
                iteration + 1,
                support_queries,
                projection_simplex,
                Some(projection),
            ));
        }
        let closest = vector_from_components(&projection.closest_point);
        let witnesses = weighted_witnesses(&simplex, &projection.barycentric_weights);
        let distance_sign = match projection
            .squared_distance
            .refine_sign_until(config.min_precision)
        {
            Some(sign) => sign,
            None => {
                return Ok(unknown_report(
                    GjkTermination3::PredicateUnknown,
                    iteration + 1,
                    support_queries,
                    projection_simplex,
                    Some(projection),
                ));
            }
        };
        if distance_sign == RealSign::Zero {
            return complete_report(GjkCompletion {
                classification: GjkClassification3::Intersecting,
                termination: GjkTermination3::OriginInSimplex,
                iterations: iteration + 1,
                support_queries,
                simplex: projection_simplex,
                projection,
                closest_difference: closest,
                witnesses,
            });
        }

        let active_simplex = projection
            .active_vertices
            .iter()
            .map(|&index| projection_simplex[index].clone())
            .collect::<Vec<_>>();
        simplex = active_simplex;
        let direction = -&closest;
        check_query_work()?;
        let next = minkowski_support(first, second, &direction)?;
        check_query_work()?;
        support_queries += 1;
        if has_certified_repeat(&simplex, &next.difference, config.min_precision) {
            return complete_report(GjkCompletion {
                classification: GjkClassification3::Separated,
                termination: GjkTermination3::RepeatedSupport,
                iterations: iteration + 1,
                support_queries,
                simplex: projection_simplex,
                projection,
                closest_difference: closest,
                witnesses,
            });
        }

        // Since `direction = -closest`, global optimality is certified when
        // max_w direction·(w-closest) <= 0.
        let support_gap = direction.dot(&next.difference) + projection.squared_distance.clone();
        match support_gap.refine_sign_until(config.min_precision) {
            Some(RealSign::Negative | RealSign::Zero) => {
                return complete_report(GjkCompletion {
                    classification: GjkClassification3::Separated,
                    termination: GjkTermination3::SupportOptimality,
                    iterations: iteration + 1,
                    support_queries,
                    simplex: projection_simplex,
                    projection,
                    closest_difference: closest,
                    witnesses,
                });
            }
            Some(RealSign::Positive) => simplex.push(next),
            None => {
                return Ok(unknown_report(
                    GjkTermination3::PredicateUnknown,
                    iteration + 1,
                    support_queries,
                    projection_simplex,
                    Some(projection),
                ));
            }
        }
    }

    Ok(unknown_report(
        GjkTermination3::IterationLimit,
        config.max_iterations,
        support_queries,
        simplex,
        None,
    ))
}

/// Pair a maximizer on the first set with a minimizer on the second in the same direction.
fn minkowski_support<A: ExactSupportMap3, B: ExactSupportMap3>(
    first: &A,
    second: &B,
    direction: &Vector3,
) -> PhysicsResult<GjkSupportPoint3> {
    let first_point = first.support_point_exact(direction)?;
    let second_point = second.support_point_exact(&(-direction))?;
    let difference = &first_point - &second_point;
    Ok(GjkSupportPoint3 {
        first: first_point,
        second: second_point,
        difference,
    })
}

/// Apply the projection weights to both source sets in simplex order to recover paired witnesses.
fn weighted_witnesses(simplex: &[GjkSupportPoint3], weights: &[Real]) -> (Vector3, Vector3) {
    let mut first = Vector3::zero();
    let mut second = Vector3::zero();
    for (point, weight) in simplex.iter().zip(weights) {
        first = &first + &(point.first.clone() * weight.clone());
        second = &second + &(point.second.clone() * weight.clone());
    }
    (first, second)
}

/// A proved repeat among the positive-weight vertices certifies optimality.
/// If equality is inconclusive the caller can still use the supporting plane.
fn has_certified_repeat(simplex: &[GjkSupportPoint3], point: &Vector3, min_precision: i32) -> bool {
    simplex.iter().any(|candidate| {
        let difference = &candidate.difference - point;
        (0..3).all(|axis| difference[axis].refine_sign_until(min_precision) == Some(RealSign::Zero))
    })
}

/// Evidence from one completed projection and its global termination proof.
struct GjkCompletion {
    /// Certified relation of the two source sets.
    classification: GjkClassification3,
    /// Certificate that established the relation.
    termination: GjkTermination3,
    /// Number of projections through the terminating iteration.
    iterations: usize,
    /// Number of successful paired support requests.
    support_queries: usize,
    /// Paired supports in the order used by the projection.
    simplex: Vec<GjkSupportPoint3>,
    /// Certified origin projection onto the current simplex.
    projection: SimplexProjectionReport,
    /// Projected point in the Minkowski difference.
    closest_difference: Vector3,
    /// Source points whose difference is the closest point.
    witnesses: (Vector3, Vector3),
}

/// Compute the principal distance from its certified square and publish the paired witnesses.
fn complete_report(completion: GjkCompletion) -> PhysicsResult<GjkQueryReport3> {
    let squared_distance = completion.projection.squared_distance.clone();
    let distance = crate::error::scalar_result("GJK distance", squared_distance.clone().sqrt())?;
    Ok(GjkQueryReport3 {
        classification: completion.classification,
        termination: completion.termination,
        iterations: completion.iterations,
        support_queries: completion.support_queries,
        simplex: completion.simplex,
        projection: Some(completion.projection),
        closest_difference: Some(completion.closest_difference),
        witness_first: Some(completion.witnesses.0),
        witness_second: Some(completion.witnesses.1),
        squared_distance: Some(squared_distance),
        distance: Some(distance),
    })
}

/// Keep the inspected or pending simplex and any local proof while withholding global witnesses.
fn unknown_report(
    termination: GjkTermination3,
    iterations: usize,
    support_queries: usize,
    simplex: Vec<GjkSupportPoint3>,
    projection: Option<SimplexProjectionReport>,
) -> GjkQueryReport3 {
    GjkQueryReport3 {
        classification: GjkClassification3::Unknown,
        termination,
        iterations,
        support_queries,
        simplex,
        projection,
        closest_difference: None,
        witness_first: None,
        witness_second: None,
        squared_distance: None,
        distance: None,
    }
}

/// Copy the three support coordinates into the dimension-independent solver representation.
fn vector_components(vector: &Vector3) -> Vec<Real> {
    vec![vector[0].clone(), vector[1].clone(), vector[2].clone()]
}

/// Recover a spatial point from a projection on three-coordinate inputs.
fn vector_from_components(components: &[Real]) -> Vector3 {
    Vector3::new([
        components[0].clone(),
        components[1].clone(),
        components[2].clone(),
    ])
}

#[cfg(test)]
/// Exact separation, projection precision, contact and budget regression fixtures.
mod tests {
    use super::*;

    /// Lift an integer coordinate into exact arithmetic.
    fn r(value: i64) -> Real {
        Real::from(value)
    }

    /// Construct a spatial vector from three integer coordinates.
    fn vector(x: i64, y: i64, z: i64) -> Vector3 {
        Vector3::new([r(x), r(y), r(z)])
    }

    /// Construct a closed box from ordered integer endpoint triples.
    fn box3(min: (i64, i64, i64), max: (i64, i64, i64)) -> AxisAlignedBox3 {
        AxisAlignedBox3::new(vector(min.0, min.1, min.2), vector(max.0, max.1, max.2)).unwrap()
    }

    /// Inject an invalid square at the reporting boundary to check error transport.
    /// A valid Euclidean projection cannot yield a negative squared distance.
    #[test]
    fn failed_distance_retains_the_scalar_source() {
        let origin = box3((0, 0, 0), (0, 0, 0));
        let point = box3((3, 4, 0), (3, 4, 0));
        let report = gjk_query_3d(&origin, &point).unwrap();
        let mut projection = report.projection.unwrap();
        assert_eq!(projection.squared_distance, r(25));
        projection.squared_distance = r(-1);
        let error = complete_report(GjkCompletion {
            classification: report.classification,
            termination: report.termination,
            iterations: report.iterations,
            support_queries: report.support_queries,
            simplex: report.simplex,
            projection,
            closest_difference: report.closest_difference.unwrap(),
            witnesses: (
                report.witness_first.unwrap(),
                report.witness_second.unwrap(),
            ),
        })
        .unwrap_err();
        assert_eq!(
            error,
            crate::PhysicsError::ScalarOperation {
                operation: "GJK distance",
                source: hyperreal::Problem::SqrtNegative,
            }
        );
        assert_eq!(
            std::error::Error::source(&error).unwrap().downcast_ref(),
            Some(&hyperreal::Problem::SqrtNegative)
        );
    }

    /// A support tie along -Y may select either endpoint of the horizontal segment.
    /// The hidden negative X coordinate prevents an equality proof at the requested
    /// precision, while the supporting plane y = 1 certifies unit separation.
    #[test]
    fn unresolved_repeat_still_checks_the_supporting_plane() {
        let [_, upper] = Real::pi().certified_rational_interval(-256).unwrap();
        let left = Real::pi() - Real::from(upper);
        assert_eq!(left.refine_sign_until(-32), None);
        /// Horizontal segment from a known negative abscissa to zero at y = 1.
        struct Segment(
            /// Left endpoint’s X coordinate, strictly less than zero.
            Real,
        );
        impl ExactSupportMap3 for Segment {
            /// Choose the right endpoint for positive X and the left endpoint on a tie.
            fn support_point_exact(&self, direction: &Vector3) -> PhysicsResult<Vector3> {
                let x = match direction[0].refine_sign_until(-32) {
                    Some(RealSign::Positive) => Real::zero(),
                    Some(RealSign::Negative | RealSign::Zero) => self.0.clone(),
                    None => return Err(crate::PhysicsError::UnknownShapeQuery),
                };
                Ok(Vector3::new([x, r(1), r(0)]))
            }
        }
        let segment = Segment(left);
        let origin = box3((0, 0, 0), (0, 0, 0));
        let report = gjk_query_3d_with_config(
            &segment,
            &origin,
            GjkConfig3 {
                max_iterations: 1,
                min_precision: -32,
            },
        )
        .unwrap();
        assert_eq!(report.termination, GjkTermination3::SupportOptimality);
        assert_eq!(report.classification, GjkClassification3::Separated);
        assert_eq!(report.distance, Some(r(1)));
        assert_eq!(report.witness_first, Some(vector(0, 1, 0)));
        assert_eq!(report.witness_second, Some(vector(0, 0, 0)));
    }

    /// The squared endpoint distances differ by less than the coarse refinement floor.
    /// The second projection must count that unresolved ordering for the caller.
    #[test]
    fn projection_uses_the_query_precision() {
        let [_, upper] = Real::pi().certified_rational_interval(-160).unwrap();
        let delta = Real::from(upper) - Real::pi();
        let segment =
            AxisAlignedBox3::new(Vector3::new([-r(1) - delta, r(1), r(0)]), vector(1, 1, 0))
                .unwrap();
        let origin = box3((0, 0, 0), (0, 0, 0));
        for precision in [-32, -512] {
            let report = gjk_query_3d_with_config(
                &segment,
                &origin,
                GjkConfig3 {
                    max_iterations: 2,
                    min_precision: precision,
                },
            )
            .unwrap();
            let projection = report.projection.unwrap();
            assert_eq!(projection.inspected_faces, 3);
            assert_eq!(projection.unknown_orderings, usize::from(precision == -32));
        }
    }

    /// Cancellation after the first support queries reaches the public GJK result
    /// as a projection error. The support point is valid in a fresh uncancelled query.
    #[test]
    fn cancelled_simplex_projection_preserves_gjk_error() {
        use hypersolve::work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
        };
        /// Singleton support map which cancels its caller while returning the origin.
        struct CancellingOrigin<'a>(
            /// Token shared with the active solver scope.
            &'a CancellationToken,
        );
        impl ExactSupportMap3 for CancellingOrigin<'_> {
            /// Every direction supports the same point.
            fn support_point_exact(&self, _: &Vector3) -> PhysicsResult<Vector3> {
                self.0.cancel();
                Ok(vector(0, 0, 0))
            }
        }
        let token = CancellationToken::new();
        let second = box3((2, 0, 0), (2, 0, 0));
        let denied = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert!(matches!(gjk_query_3d(&CancellingOrigin(&token), &second),
                Err(crate::PhysicsError::SimplexProjection(hypersolve::SimplexProjectionError::WorkDenied(receipt)))
                if receipt.kind() == WorkKind::Cancellation));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
        let retry = gjk_query_3d(&CancellingOrigin(&token), &second).unwrap();
        assert_eq!(retry.distance, Some(r(2)));
    }

    /// The closest X faces are two units apart and each supplies a witness.
    #[test]
    fn disjoint_boxes_return_exact_distance_and_witnesses() {
        let first = box3((0, 0, 0), (1, 1, 1));
        let second = box3((3, 0, 0), (4, 1, 1));

        let report = gjk_query_3d(&first, &second).unwrap();

        assert_eq!(report.classification, GjkClassification3::Separated);
        assert_eq!(report.squared_distance, Some(r(4)));
        assert_eq!(report.distance, Some(r(2)));
        assert_eq!(report.witness_first.unwrap()[0], r(1));
        assert_eq!(report.witness_second.unwrap()[0], r(3));
    }

    /// Both a positive-volume overlap and a boundary contact have zero distance.
    #[test]
    fn overlapping_and_touching_boxes_contain_origin_in_difference() {
        let first = box3((0, 0, 0), (2, 2, 2));
        for second in [box3((1, 1, 1), (3, 3, 3)), box3((2, 0, 0), (4, 2, 2))] {
            let report = gjk_query_3d(&first, &second).unwrap();
            assert_eq!(report.classification, GjkClassification3::Intersecting);
            assert_eq!(report.squared_distance, Some(Real::zero()));
            assert_eq!(report.distance, Some(Real::zero()));
        }
    }

    /// Exchanging the operands preserves both the distance and its square.
    #[test]
    fn separation_distance_is_symmetric() {
        let first = box3((-2, -1, 0), (-1, 1, 1));
        let second = box3((2, 3, 0), (4, 5, 1));

        let forward = gjk_query_3d(&first, &second).unwrap();
        let reverse = gjk_query_3d(&second, &first).unwrap();

        assert_eq!(forward.classification, GjkClassification3::Separated);
        assert_eq!(forward.squared_distance, reverse.squared_distance);
        assert_eq!(forward.distance, reverse.distance);
    }

    /// A zero projection budget returns the initial support pair as a pending simplex.
    #[test]
    fn zero_iteration_budget_is_explicitly_unknown() {
        let first = box3((0, 0, 0), (1, 1, 1));
        let second = box3((3, 0, 0), (4, 1, 1));
        let report = gjk_query_3d_with_config(
            &first,
            &second,
            GjkConfig3 {
                max_iterations: 0,
                min_precision: -64,
            },
        )
        .unwrap();

        assert_eq!(report.classification, GjkClassification3::Unknown);
        assert_eq!(report.termination, GjkTermination3::IterationLimit);
        assert_eq!(
            (
                report.iterations,
                report.support_queries,
                report.simplex.len()
            ),
            (0, 1, 1)
        );
        assert!(report.projection.is_none());
        assert!(
            report.closest_difference.is_none()
                && report.witness_first.is_none()
                && report.witness_second.is_none()
        );
        assert!(report.distance.is_none() && report.squared_distance.is_none());
    }
}
