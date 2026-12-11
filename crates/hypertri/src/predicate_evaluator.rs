//! Operation-local predicate evaluation used by triangulation algorithms.
//!
//! All irreversible topology decisions in exact code should pass through this
//! layer. Cheap structural facts and filters are used only when they certify a
//! sign; otherwise the exact/refinement path must decide or report uncertainty.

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
    /// Consume a decided value, recording any approximate terminal. An unknown outcome returns the caller’s predicate name.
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
            PredicateOutcome::Unknown { .. } => Err(Error::PredicateUndecided { predicate }),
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
    /// Form the scalar quotient or return the triangulation input error for a failed Real division.
    pub(crate) fn div(left: &Real, right: &Real) -> Result<Real> {
        (left / right).map_err(|_| Error::InvalidInput {
            reason: "Real division failed",
        })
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
        // Triangulation topology consumes `hyperlimit`'s certified predicate
        // pipeline rather than rebuilding a private determinant expression.
        // Keeping the determinant owner in the predicate crate separates
        // application topology from arithmetic policy. The predicate
        // implementation keeps robust-orientation logic and exact
        // rational/common-scale schedules near their use.
        #[cfg(feature = "cdt")]
        if let Some(zero) = self.known_zero(a, b, c) {
            return self.decide(zero, "orient2").map(map_hyperlimit_sign);
        }
        self.decide(hyperlimit::orient2(a, b, c, self.policy), "orient2")
            .map(map_hyperlimit_sign)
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
        classify_point_triangle_with_orientation(self, a, b, c, point, orientation)
    }
}

#[cfg(any(feature = "earcut", feature = "cdt"))]
/// With a known triangle turn, classify a query by its three edge signs. A zero turn gives a degenerate triangle.
fn classify_point_triangle_with_orientation(
    evaluator: &PredicateEvaluator,
    a: &Point2,
    b: &Point2,
    c: &Point2,
    point: &Point2,
    orientation: Sign,
) -> Result<TriangleLocation> {
    if orientation == Sign::Zero {
        return Ok(TriangleLocation::Degenerate);
    }

    let ab = evaluator.orient2(a, b, point)?;
    let bc = evaluator.orient2(b, c, point)?;
    let ca = evaluator.orient2(c, a, point)?;
    let signs = [ab, bc, ca];

    if signs.contains(&orientation.reversed()) {
        return Ok(TriangleLocation::Outside);
    }
    match signs.iter().filter(|&&sign| sign == Sign::Zero).count() {
        0 => Ok(TriangleLocation::Inside),
        1 => Ok(TriangleLocation::OnEdge),
        _ => Ok(TriangleLocation::OnVertex),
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

    #[test]
    /// Check strict left turns and exact collinearity on integer triangles.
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

    #[test]
    /// Map division by zero to the documented triangulation error.
    fn predicate_evaluator_maps_real_division_failure() {
        assert_eq!(
            PredicateEvaluator::div(&Real::one(), &Real::zero()),
            Err(Error::InvalidInput {
                reason: "Real division failed"
            })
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
                predicate: "point2_equal"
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
        let [a, b, c, query] = [p(0, 0), p(4, 0), p(0, 4), p(1, 1)];

        hyperreal::dispatch_trace::reset();
        let immediate = hyperreal::dispatch_trace::with_recording(|| {
            PredicateEvaluator::new(&context).classify_point_triangle(&a, &b, &c, &query)
        });
        assert_eq!(immediate, Ok(TriangleLocation::Inside));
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
        assert_eq!(retained, Ok(TriangleLocation::Inside));
        let retained_trace = hyperreal::dispatch_trace::take_trace();

        assert_eq!(immediate_trace.operation_count("hyperlimit", "orient2d"), 4);
        assert_eq!(retained_trace.operation_count("hyperlimit", "orient2d"), 3);
    }
}

#[cfg(any(feature = "earcut", feature = "cdt"))]
/// Translate the three Hyperlimit signs after the evaluator has recorded their certainty.
pub(crate) fn map_hyperlimit_sign(sign: hyperlimit::Sign) -> crate::types::Sign {
    match sign {
        hyperlimit::Sign::Negative => crate::types::Sign::Negative,
        hyperlimit::Sign::Zero => crate::types::Sign::Zero,
        hyperlimit::Sign::Positive => crate::types::Sign::Positive,
    }
}
