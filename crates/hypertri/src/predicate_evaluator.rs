//! Operation-local predicate evaluation used by triangulation algorithms.
//!
//! All irreversible topology decisions in exact code should pass through this
//! layer. It combines receipts from consumed decisions, including admissible
//! caller-supplied collinearity. The policy can authorize a terminal approximation.
//! An unresolved required decision retains its predicate name and refinement.

use crate::context::{TriangulationCertainty, TriangulationContext, TriangulationOutcome};
#[cfg(any(feature = "earcut", feature = "cdt", feature = "nd"))]
use crate::error::{Error, Result};
#[cfg(any(feature = "earcut", feature = "cdt"))]
use crate::types::{Point2, Real, Sign, TriangleLocation};
#[cfg(any(feature = "earcut", feature = "cdt", feature = "nd"))]
use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy};
use std::cell::Cell;
#[cfg(feature = "cdt")]
use std::cmp::Ordering;

/// Operation-local predicate evaluator backed by [`hyperreal::Real`].
///
/// A fresh evaluator is created for every public operation. Its interior cell
/// aggregates whether any Hyperlimit decision consumed APPROXIMATE_512 without
/// making the caller's immutable [`TriangulationContext`] stateful.
#[derive(Debug)]
pub(crate) struct PredicateEvaluator {
    #[cfg(any(feature = "earcut", feature = "cdt", feature = "nd"))]
    /// Policy consulted for signs, ordering, equality and admissibility of supplied facts.
    policy: PredicatePolicy,
    /// Sticky aggregate receipt. Consuming a terminal decision qualifies later output.
    certainty: Cell<TriangulationCertainty>,
    #[cfg(feature = "cdt")]
    /// Optional operation-bound lookup for caller-certified incidence on shared lines.
    collinear: Option<crate::collinear::CollinearIndex>,
}

impl PredicateEvaluator {
    /// Start a fresh certified receipt under the caller’s policy, with no supplied incidence facts.
    pub(crate) fn new(context: &TriangulationContext) -> Self {
        #[cfg(not(any(feature = "earcut", feature = "cdt", feature = "nd")))]
        let _ = context;
        Self {
            #[cfg(any(feature = "earcut", feature = "cdt", feature = "nd"))]
            policy: context.predicate_policy(),
            certainty: Cell::new(TriangulationCertainty::Certified),
            #[cfg(feature = "cdt")]
            collinear: None,
        }
    }

    /// An evaluator that takes three points of one line in `facts` as
    /// collinear, for one operation over `points`.
    #[cfg(feature = "cdt")]
    pub(crate) fn with_collinear_facts(
        context: &TriangulationContext,
        points: &[Point2],
        facts: &crate::collinear::CollinearPointFacts,
    ) -> Result<Self> {
        let mut evaluator = Self::new(context);
        if !facts.is_empty() {
            evaluator.collinear = Some(crate::collinear::CollinearIndex::new(points, facts)?);
        }
        Ok(evaluator)
    }

    /// Look up a zero orientation admissible under this operation's policy.
    /// Lookup alone leaves the aggregate certainty untouched. The caller carries
    /// the receipt into the predicate that consumes the orientation.
    #[cfg(feature = "cdt")]
    pub(crate) fn known_zero(
        &self,
        a: &Point2,
        b: &Point2,
        c: &Point2,
    ) -> Option<PredicateOutcome<hyperlimit::Sign>> {
        self.collinear.as_ref()?.known_zero(a, b, c, self.policy)
    }

    #[cfg(any(feature = "earcut", feature = "cdt", feature = "nd"))]
    /// Return the policy used by this evaluator’s predicate calls.
    pub(crate) const fn policy(&self) -> PredicatePolicy {
        self.policy
    }

    /// Attach the accumulated certainty to a completed payload without another predicate call.
    pub(crate) fn finish<T>(&self, value: T) -> TriangulationOutcome<T> {
        TriangulationOutcome::new(value, self.certainty.get())
    }

    #[cfg(any(feature = "earcut", feature = "cdt", feature = "nd"))]
    /// Record a consumed approximate terminal. If the decision is unavailable,
    /// keep the classifier's requested capability and stage with the caller's name.
    pub(crate) fn decide<T>(
        &self,
        outcome: PredicateOutcome<T>,
        predicate: &'static str,
    ) -> Result<T> {
        match outcome {
            PredicateOutcome::Decided {
                value, certainty, ..
            } => {
                if certainty == Certainty::Approximate {
                    self.certainty
                        .set(TriangulationCertainty::Approximate512Consumed);
                }
                Ok(value)
            }
            PredicateOutcome::Unknown { needed, stage } => Err(Error::PredicateUndecided {
                predicate,
                refinement: Some(hyperlimit::PredicateRefinement { needed, stage }),
            }),
        }
    }

    #[cfg(any(feature = "earcut", feature = "cdt"))]
    /// Lift an integer exactly for arithmetic constructions such as the enclosing triangle.
    pub(crate) fn from_i64(value: i64) -> Real {
        Real::from(value)
    }

    #[cfg(any(feature = "earcut", feature = "cdt"))]
    /// Form the exact scalar sum used in coordinate construction.
    pub(crate) fn add(left: &Real, right: &Real) -> Real {
        left + right
    }

    #[cfg(feature = "cdt")]
    /// Form an exact difference of coordinate bounds or offsets.
    pub(crate) fn sub(left: &Real, right: &Real) -> Real {
        left - right
    }

    #[cfg(feature = "cdt")]
    /// Multiply exact construction scalars, including enclosing-triangle scale factors.
    pub(crate) fn mul(left: &Real, right: &Real) -> Real {
        left * right
    }

    #[cfg(any(feature = "earcut", feature = "cdt"))]
    /// Form the quotient and preserve the scalar cause if division fails.
    pub(crate) fn div(left: &Real, right: &Real) -> Result<Real> {
        (left / right).map_err(Error::Scalar)
    }

    #[cfg(feature = "earcut")]
    /// Construct the coordinatewise midpoint used in ear visibility tests, propagating division failures.
    pub(crate) fn midpoint(left: &Point2, right: &Point2) -> Result<Point2> {
        let two = Self::from_i64(2);
        Ok(Point2::new(
            Self::div(&Self::add(&left.x, &right.x), &two)?,
            Self::div(&Self::add(&left.y, &right.y), &two)?,
        ))
    }

    #[cfg(feature = "cdt")]
    /// Order two scalars under the operation policy and record the consumed certainty.
    pub(crate) fn cmp(&self, left: &Real, right: &Real) -> Result<Ordering> {
        self.decide(
            hyperlimit::compare_reals(left, right, self.policy),
            "exact Real ordering",
        )
    }

    #[cfg(any(feature = "earcut", feature = "cdt"))]
    /// Decide the ordered triangle turn, consulting admissible collinearity facts before the determinant.
    pub(crate) fn orient2(&self, a: &Point2, b: &Point2, c: &Point2) -> Result<Sign> {
        self.decide(self.orientation_outcome(a, b, c), "orient2")
            .map(map_hyperlimit_sign)
    }

    #[cfg(any(feature = "earcut", feature = "cdt"))]
    /// Look up a policy-admissible collinearity fact or evaluate the ordered
    /// determinant. The caller commits its receipt when consuming the result.
    fn orientation_outcome(
        &self,
        a: &Point2,
        b: &Point2,
        c: &Point2,
    ) -> PredicateOutcome<hyperlimit::Sign> {
        #[cfg(feature = "cdt")]
        if let Some(zero) = self.known_zero(a, b, c) {
            return zero;
        }
        hyperlimit::orient2(a, b, c, self.policy)
    }

    #[cfg(feature = "cdt")]
    /// Consume the oriented in-circle sign used to decide local Delaunay legality.
    pub(crate) fn incircle2(&self, a: &Point2, b: &Point2, c: &Point2, d: &Point2) -> Result<Sign> {
        // In-circle legality is the CDT edge-flip predicate. Route it through
        // `hyperlimit` so exact lifted-determinant certificates remain
        // centralized. The evaluator records the certainty of the decision
        // before returning its sign.
        self.decide(hyperlimit::incircle2(a, b, c, d, self.policy), "incircle2")
            .map(map_hyperlimit_sign)
    }

    #[cfg(any(feature = "earcut", feature = "cdt"))]
    /// Decide the triangle orientation and locate the query using its three oriented edges.
    pub(crate) fn classify_point_triangle(
        &self,
        a: &Point2,
        b: &Point2,
        c: &Point2,
        point: &Point2,
    ) -> Result<TriangleLocation> {
        let orientation = self.orient2(a, b, c)?;
        self.classify_point_triangle_with_orientation(a, b, c, point, orientation)
    }

    /// Classify a point after the ordered triangle orientation has already
    /// been decided by this operation's predicate evaluator.
    ///
    /// Incremental triangulation retains positive winding for every active
    /// triangle, and cavity ear selection decides the same turn immediately
    /// before testing contained vertices. Reusing that topological fact avoids
    /// rebuilding the fixed determinant while every query-edge orientation
    /// still enters the normal policy-aware predicate cascade.
    #[cfg(any(feature = "earcut", feature = "cdt"))]
    pub(crate) fn classify_point_triangle_with_orientation(
        &self,
        a: &Point2,
        b: &Point2,
        c: &Point2,
        point: &Point2,
        orientation: Sign,
    ) -> Result<TriangleLocation> {
        if orientation == Sign::Zero {
            return Ok(TriangleLocation::Degenerate);
        }
        let edges = [(a, b), (b, c), (c, a)]
            .map(|(start, end)| self.orientation_outcome(start, end, point));
        // The fixed orientation is already in the operation receipt. A single
        // opposing sign excludes the point independently of all other edges.
        let exterior = edges
            .into_iter()
            .filter(|edge| {
                edge.value()
                    .is_some_and(|sign| map_hyperlimit_sign(sign) == orientation.reversed())
            })
            .min_by_key(|edge| {
                matches!(
                    edge,
                    PredicateOutcome::Decided {
                        certainty: Certainty::Approximate,
                        ..
                    }
                )
            });
        if let Some(edge) = exterior {
            self.decide(edge, "orient2")?;
            return Ok(TriangleLocation::Outside);
        }
        let mut zero_count = 0;
        for edge in edges {
            if self.decide(edge, "orient2")? == hyperlimit::Sign::Zero {
                zero_count += 1;
            }
        }
        match zero_count {
            0 => Ok(TriangleLocation::Inside),
            1 => Ok(TriangleLocation::OnEdge),
            _ => Ok(TriangleLocation::OnVertex),
        }
    }
}

#[cfg(all(test, any(feature = "earcut", feature = "cdt")))]
/// Policy propagation, exact incidence and dispatch-count regression fixtures.
mod tests {
    use super::*;

    /// Allow terminal decisions while checking whether each fixture actually consumed one.
    const APPROX: TriangulationContext =
        TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

    /// Create a fresh approximate-policy evaluator for one fixture.
    fn evaluator() -> PredicateEvaluator {
        PredicateEvaluator::new(&APPROX)
    }

    /// Build an exact planar integer site.
    fn p(x: i64, y: i64) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

    /// An approximate incidence on AB qualifies a boundary decision. BC alone
    /// excludes an exterior point on the same line without consuming that fact.
    #[cfg(feature = "cdt")]
    #[test]
    fn triangle_consumes_collinearity_only_for_required_edges() {
        let points = [p(0, 0), p(4, 0), p(0, 4), p(5, 0), p(1, 0)];
        let [a, b, c, exterior, boundary] = &points;
        let mut facts = crate::collinear::CollinearPointFacts::new(
            TriangulationCertainty::Approximate512Consumed,
        );
        facts.push_line(&[0, 1, 3, 4]).unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let context = TriangulationContext::new(policy);
            let evaluator =
                PredicateEvaluator::with_collinear_facts(&context, &points, &facts).unwrap();
            let admitted = policy == PredicatePolicy::APPROXIMATE_512;
            for point in [exterior, boundary] {
                assert_eq!(evaluator.known_zero(a, b, point).is_some(), admitted);
            }
            assert_eq!(
                evaluator.classify_point_triangle(a, b, c, exterior),
                Ok(TriangleLocation::Outside)
            );
            assert_eq!(
                evaluator.finish(()).certainty,
                TriangulationCertainty::Certified
            );
            assert_eq!(
                evaluator.classify_point_triangle(a, b, c, boundary),
                Ok(TriangleLocation::OnEdge)
            );
            assert_eq!(
                evaluator.finish(()).certainty,
                if admitted {
                    TriangulationCertainty::Approximate512Consumed
                } else {
                    TriangulationCertainty::Certified
                }
            );
        }
    }

    /// A certified exclusion on BC stands even when AB needs refinement.
    /// Moving the same query between A and B makes the unresolved edge essential.
    #[test]
    fn triangle_exterior_does_not_consume_unrelated_edge_uncertainty() {
        let [a, b, c] = [p(0, 0), p(4, 0), p(0, 4)];
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let zero =
            crate::test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
        let exterior = Point2::new(Real::from(5), zero.clone());
        let boundary = Point2::new(Real::one(), zero);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let evaluator = PredicateEvaluator::new(&TriangulationContext::new(policy));
            assert_eq!(
                evaluator.classify_point_triangle(&a, &b, &c, &exterior),
                Ok(TriangleLocation::Outside)
            );
            assert_eq!(
                evaluator.finish(()).certainty,
                TriangulationCertainty::Certified
            );
            let result = evaluator.classify_point_triangle(&a, &b, &c, &boundary);
            if policy == PredicatePolicy::STRICT {
                assert_eq!(
                    result,
                    Err(Error::PredicateUndecided {
                        predicate: "orient2",
                        refinement: Some(hyperlimit::PredicateRefinement {
                            needed: hyperlimit::RefinementNeed::RealRefinement,
                            stage: hyperlimit::Escalation::Undecided,
                        })
                    })
                );
            } else {
                assert_eq!(result, Ok(TriangleLocation::OnEdge));
                assert_eq!(
                    evaluator.finish(()).certainty,
                    TriangulationCertainty::Approximate512Consumed
                );
                assert_eq!(
                    evaluator.classify_point_triangle(&a, &b, &c, &exterior),
                    Ok(TriangleLocation::Outside)
                );
                assert_eq!(
                    evaluator.finish(()).certainty,
                    TriangulationCertainty::Approximate512Consumed
                );
            }
        }
    }

    #[test]
    /// Check a positive turn and exact collinearity on integer triangles.
    fn predicate_evaluator_routes_orientation_through_predicate_layer() {
        let evaluator = evaluator();
        assert_eq!(
            evaluator.orient2(&p(0, 0), &p(2, 0), &p(1, 1)).unwrap(),
            Sign::Positive
        );
        assert_eq!(
            evaluator.orient2(&p(0, 0), &p(1, 1), &p(2, 2)).unwrap(),
            Sign::Zero
        );
    }

    /// The same operation can stop for different reasons, or at different stages.
    #[test]
    fn predicate_evaluator_retains_refinement_diagnostics() {
        use hyperlimit::{Escalation, RefinementNeed};
        let evaluator = evaluator();
        let failure = |needed, stage| {
            evaluator
                .decide(PredicateOutcome::<()>::unknown(needed, stage), "probe")
                .unwrap_err()
        };
        let first = failure(RefinementNeed::RealRefinement, Escalation::Filter);
        assert_ne!(
            first,
            failure(RefinementNeed::Unsupported, Escalation::Filter)
        );
        assert_ne!(
            first,
            failure(RefinementNeed::RealRefinement, Escalation::Undecided)
        );
        assert_eq!(
            evaluator.finish(()).certainty,
            TriangulationCertainty::Certified
        );
    }

    #[test]
    /// Preserve the scalar division error for callers inspecting the source chain.
    fn predicate_evaluator_maps_real_division_failure() {
        let error = PredicateEvaluator::div(&Real::one(), &Real::zero()).unwrap_err();
        assert_eq!(error, Error::Scalar(hyperreal::Problem::DivideByZero));
        assert_eq!(
            std::error::Error::source(&error).unwrap().downcast_ref(),
            Some(&hyperreal::Problem::DivideByZero)
        );
    }

    #[cfg(all(feature = "dispatch-trace", feature = "cdt"))]
    #[test]
    /// Require the direct rational comparison path and zero subtraction and GCD work.
    fn predicate_evaluator_compares_rationals_without_materializing_a_difference() {
        let context = TriangulationContext::new(PredicatePolicy::STRICT);
        let evaluator = PredicateEvaluator::new(&context);
        let left = Real::from(hyperreal::Rational::fraction(7, 13).unwrap());
        let right = Real::from(hyperreal::Rational::fraction(8, 13).unwrap());

        hyperreal::dispatch_trace::reset();
        let ordering = hyperreal::dispatch_trace::with_recording(|| evaluator.cmp(&left, &right));

        assert_eq!(ordering, Ok(Ordering::Less));
        assert_eq!(
            evaluator.finish(()).certainty,
            TriangulationCertainty::Certified
        );
        let trace = hyperreal::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            1
        );
        assert_eq!(trace.operation_count("rational", "sub"), 0);
        assert_eq!(trace.rational.gcds, 0);
    }

    #[cfg(feature = "cdt")]
    #[test]
    /// Exercise the in-circle signs of interior, cocircular and exterior sites.
    fn predicate_evaluator_routes_incircle_through_predicate_layer() {
        let evaluator = evaluator();
        let a = p(0, 0);
        let b = p(2, 0);
        let c = p(0, 2);
        assert_eq!(
            evaluator.incircle2(&a, &b, &c, &p(1, 1)).unwrap(),
            Sign::Positive
        );
        assert_eq!(
            evaluator.incircle2(&a, &b, &c, &p(2, 2)).unwrap(),
            Sign::Zero
        );
        assert_eq!(
            evaluator.incircle2(&a, &b, &c, &p(3, 3)).unwrap(),
            Sign::Negative
        );
    }

    #[cfg(feature = "earcut")]
    #[test]
    /// Require the equality policy’s receipt for a representation-distinct zero and typed refusal under strict evaluation.
    fn predicate_evaluator_uses_central_terminal_equality_policy() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let left = Real::from(3)
            + crate::test_uncertainty::terminal_zero(
                (&sine * &sine + &cosine * &cosine + Real::from(2)) - Real::from(3),
            );
        let right = Real::from(3);
        assert_ne!(
            left, right,
            "the fixture must use distinct Real representations"
        );

        let left_point = Point2::new(left, Real::zero());
        let right_point = Point2::new(right, Real::zero());
        let evaluator = evaluator();
        assert_eq!(
            crate::predicates::points_equal(&evaluator, &left_point, &right_point),
            Ok(true)
        );
        assert_eq!(
            evaluator.finish(()).certainty,
            TriangulationCertainty::Approximate512Consumed
        );
        assert!(matches!(
            hyperlimit::classify_real_sign(
                &(&left_point.x - &right_point.x),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        let strict_context = TriangulationContext::new(PredicatePolicy::STRICT);
        let strict_evaluator = PredicateEvaluator::new(&strict_context);
        assert!(matches!(
            crate::predicates::points_equal(&strict_evaluator, &left_point, &right_point),
            Err(Error::PredicateUndecided {
                predicate: "point2_equal",
                refinement: Some(hyperlimit::PredicateRefinement {
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided,
                })
            })
        ));
        assert_eq!(
            strict_evaluator.finish(()).certainty,
            TriangulationCertainty::Certified
        );
    }

    #[cfg(feature = "earcut")]
    #[test]
    /// Recover a vertex through exact edge incidence despite distinct scalar representations.
    fn triangle_vertex_classification_uses_exact_edge_incidence() {
        let left = Real::pi() + Real::e();
        let right = Real::e() + Real::pi();
        let a = Point2::new(left.clone(), Real::zero());
        let b = Point2::new(&left + &Real::from(2), Real::zero());
        let c = Point2::new(left, Real::from(2));
        let representation_distinct_query = Point2::new(right, Real::zero());
        assert_ne!(representation_distinct_query, a);
        assert_eq!(
            evaluator()
                .classify_point_triangle(&a, &b, &c, &representation_distinct_query,)
                .unwrap(),
            TriangleLocation::OnVertex
        );
    }

    #[test]
    /// Compare known-turn classification against expected locations in either winding under both policies.
    fn retained_triangle_orientation_matches_immediate_classification() {
        let triangle = [p(0, 0), p(4, 0), p(0, 4)];
        let queries = [
            (p(1, 1), TriangleLocation::Inside),
            (p(2, 0), TriangleLocation::OnEdge),
            (p(0, 0), TriangleLocation::OnVertex),
            (p(3, 3), TriangleLocation::Outside),
        ];

        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let context = TriangulationContext::new(policy);
            for (indices, orientation) in [([0, 1, 2], Sign::Positive), ([0, 2, 1], Sign::Negative)]
            {
                let [a, b, c] = indices.map(|index| &triangle[index]);
                for (query, expected) in &queries {
                    let immediate = PredicateEvaluator::new(&context);
                    assert_eq!(
                        immediate.classify_point_triangle(a, b, c, query),
                        Ok(*expected)
                    );

                    assert_eq!(
                        immediate.finish(()).certainty,
                        TriangulationCertainty::Certified
                    );
                    let retained = PredicateEvaluator::new(&context);
                    assert_eq!(
                        retained.classify_point_triangle_with_orientation(
                            a,
                            b,
                            c,
                            query,
                            orientation,
                        ),
                        Ok(*expected)
                    );
                    assert_eq!(
                        retained.finish(()).certainty,
                        TriangulationCertainty::Certified
                    );
                }
            }

            let degenerate = PredicateEvaluator::new(&context);
            assert_eq!(
                degenerate.classify_point_triangle_with_orientation(
                    &triangle[0],
                    &triangle[1],
                    &triangle[0],
                    &queries[0].0,
                    Sign::Zero,
                ),
                Ok(TriangleLocation::Degenerate)
            );
        }
    }

    #[cfg(feature = "dispatch-trace")]
    #[test]
    /// Require exactly three edge orientations when the triangle turn is already known, versus four without reuse.
    fn retained_triangle_orientation_omits_the_fixed_determinant() {
        let context = TriangulationContext::new(PredicatePolicy::STRICT);
        let [a, b, c] = [p(0, 0), p(4, 0), p(0, 4)];
        for (query, expected) in [
            (p(1, 1), TriangleLocation::Inside),
            (p(3, 3), TriangleLocation::Outside),
        ] {
            hyperreal::dispatch_trace::reset();
            let immediate = hyperreal::dispatch_trace::with_recording(|| {
                PredicateEvaluator::new(&context).classify_point_triangle(&a, &b, &c, &query)
            });
            assert_eq!(immediate, Ok(expected));
            let immediate_trace = hyperreal::dispatch_trace::take_trace();

            hyperreal::dispatch_trace::reset();
            let retained = hyperreal::dispatch_trace::with_recording(|| {
                PredicateEvaluator::new(&context).classify_point_triangle_with_orientation(
                    &a,
                    &b,
                    &c,
                    &query,
                    Sign::Positive,
                )
            });
            assert_eq!(retained, Ok(expected));
            let retained_trace = hyperreal::dispatch_trace::take_trace();

            assert_eq!(immediate_trace.operation_count("hyperlimit", "orient2d"), 4);
            assert_eq!(retained_trace.operation_count("hyperlimit", "orient2d"), 3);
        }
    }
}

#[cfg(any(feature = "earcut", feature = "cdt"))]
/// Translate sign conventions without modifying the operation receipt.
pub(crate) fn map_hyperlimit_sign(sign: hyperlimit::Sign) -> crate::types::Sign {
    match sign {
        hyperlimit::Sign::Negative => crate::types::Sign::Negative,
        hyperlimit::Sign::Zero => crate::types::Sign::Zero,
        hyperlimit::Sign::Positive => crate::types::Sign::Positive,
    }
}
