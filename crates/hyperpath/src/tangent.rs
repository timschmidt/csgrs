//! Exact tangent-vector predicates for path continuity.
//!
//! Path smoothing, fillet construction, and PCB length tuning all eventually
//! ask whether two retained path objects meet with compatible tangents. This
//! module keeps that decision in the exact predicate layer: vectors are
//! compared by cross and dot products through `hyperreal` and `hyperlimit`,
//! rather than by normalized floating angles. That follows Yap, "Towards Exact
//! Geometric Computation," and matches the object/predicate split used by CGAL
//! curve arrangement kernels. Farouki's PH-curve work motivates retaining
//! hodographs as exact objects for later feed-rate and arc-length stages.

use std::cmp::Ordering;

use hyperlimit::{Point2, PredicatePolicy, compare_reals, point2_equal};
use hyperreal::Real;
use hypersolve::{
    CandidateCertificationReport, Constraint, ConstraintKind, Expr, Problem, SymbolId,
    certify_candidate, context_from_problem,
};

use crate::arc::{CircularArc, ExplicitCircularArc};
use crate::bezier::{
    BezierParameter, CubicBezier, QuadraticBezier, RationalQuadraticBezier,
    RationalQuadraticBezierError,
};
use crate::segment::LinePathSegment;

/// Exact tangent-vector alignment classification.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TangentAlignment {
    /// The two nonzero vectors are parallel and point the same way.
    SameDirection,
    /// The two nonzero vectors are parallel and point opposite ways.
    OppositeDirection,
    /// The vectors are certified not parallel.
    NotParallel,
    /// At least one vector is exactly zero.
    Degenerate,
    /// The current exact comparison policy could not decide the products.
    Unknown,
}

/// Exact endpoint-and-tangent continuity classification for a path join.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TangentJoinClass {
    /// Endpoints coincide and tangent vectors point the same way.
    G1Continuous,
    /// Endpoints coincide but tangent vectors point opposite ways.
    ReversedTangent,
    /// Endpoints coincide but tangent vectors are certified nonparallel.
    Corner,
    /// Endpoints coincide but at least one tangent vector is zero.
    DegenerateTangent,
    /// Endpoints are certified different.
    EndpointMismatch,
    /// Endpoint equality or tangent alignment could not be decided.
    Unknown,
}

impl TangentJoinClass {
    /// Interpret alignment only after the endpoints have been proved equal.
    fn at_common_endpoint(alignment: TangentAlignment) -> Self {
        match alignment {
            TangentAlignment::SameDirection => TangentJoinClass::G1Continuous,
            TangentAlignment::OppositeDirection => TangentJoinClass::ReversedTangent,
            TangentAlignment::NotParallel => TangentJoinClass::Corner,
            TangentAlignment::Degenerate => TangentJoinClass::DegenerateTangent,
            TangentAlignment::Unknown => TangentJoinClass::Unknown,
        }
    }
}

/// Exact report for one path join continuity check.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct TangentJoinReport {
    /// Final join classification.
    pub class: TangentJoinClass,
    /// Whether endpoint equality was certified.
    pub endpoints_equal: Option<bool>,
    /// Tangent alignment when endpoints were proved coincident, including an undecided alignment.
    pub alignment: Option<TangentAlignment>,
}

impl TangentJoinReport {
    /// Require retained endpoint and alignment evidence consistent with the join label.
    pub(crate) fn has_matching_alignment(&self) -> bool {
        self.endpoints_equal == Some(true)
            && self
                .alignment
                .is_some_and(|a| TangentJoinClass::at_common_endpoint(a) == self.class)
    }
}

/// Retained endpoint/tangent data for one path span.
#[derive(Clone, Debug, PartialEq)]
pub struct TangentSpan {
    /// Exact start endpoint.
    pub start: Point2,
    /// Exact start tangent vector.
    pub start_tangent: Point2,
    /// Exact end endpoint.
    pub end: Point2,
    /// Exact end tangent vector.
    pub end_tangent: Point2,
}

impl TangentSpan {
    /// Retain endpoint/tangent data from an exact line segment.
    ///
    /// The span stores the segment endpoints and the directed displacement
    /// vector exposed by [`LinePathSegment::start_tangent`] and
    /// [`LinePathSegment::end_tangent`]. This follows Yap's exact geometric
    /// computation boundary: downstream continuity and solver replay consume
    /// the constructed exact object, not a sampled or normalized direction.
    pub fn from_line_segment(segment: &LinePathSegment) -> Self {
        Self {
            start: segment.start().clone(),
            start_tangent: segment.start_tangent(),
            end: segment.end().clone(),
            end_tangent: segment.end_tangent(),
        }
    }

    /// Retain endpoint/tangent data from a cardinal circular arc.
    ///
    /// Arc tangents are radial vectors rotated exactly by traversal direction,
    /// matching the circular-arc arrangement-kernel style used by CGAL and the
    /// predicate-first discipline described by Yap. The vectors are not
    /// unit-normalized, so no square-root approximation is introduced.
    pub fn from_cardinal_arc(arc: &CircularArc) -> Self {
        Self {
            start: arc.start(),
            start_tangent: arc.start_tangent(),
            end: arc.end(),
            end_tangent: arc.end_tangent(),
        }
    }

    /// Retain endpoint/tangent data from an explicit circular arc.
    ///
    /// This preserves the exact retained endpoints plus the radial-rotation
    /// tangents used by [`ExplicitCircularArc`]. It is the preferred handoff
    /// from arc construction to chain-level G1 predicates and `hypersolve`
    /// residual replay.
    pub fn from_explicit_arc(arc: &ExplicitCircularArc) -> Self {
        Self {
            start: arc.start().clone(),
            start_tangent: arc.start_tangent(),
            end: arc.end().clone(),
            end_tangent: arc.end_tangent(),
        }
    }

    /// Retain endpoint/tangent data from a quadratic Bezier curve.
    ///
    /// The endpoint tangents are exact evaluations of the polynomial
    /// hodograph at `t = 0` and `t = 1`. Farouki's Pythagorean-hodograph work
    /// motivates carrying the hodograph as the feed-rate and continuity object
    /// instead of replacing the curve by sampled secants.
    pub fn from_quadratic_bezier(curve: &QuadraticBezier) -> Self {
        Self {
            start: curve.start().clone(),
            start_tangent: curve.derivative(BezierParameter::START),
            end: curve.end().clone(),
            end_tangent: curve.derivative(BezierParameter::END),
        }
    }

    /// Retain endpoint/tangent data from a cubic Bezier curve.
    ///
    /// The tangent vectors come from the exact quadratic hodograph at the
    /// endpoints. Keeping that polynomial derivative structure gives later
    /// smoothing and `hypersolve` stages a precise residual input, consistent
    /// with Yap's object/predicate split and Farouki-style PH analysis.
    pub fn from_cubic_bezier(curve: &CubicBezier) -> Self {
        Self {
            start: curve.start().clone(),
            start_tangent: curve.derivative(BezierParameter::START),
            end: curve.end().clone(),
            end_tangent: curve.derivative(BezierParameter::END),
        }
    }

    /// Retain endpoint/tangent data from a rational quadratic Bezier/conic.
    ///
    /// Rational conics use the homogeneous quotient-rule derivative from
    /// [`RationalQuadraticBezier::derivative`]. Division failure remains part
    /// of the result instead of silently degrading to a sampled secant; this is
    /// the exact-construction behavior required before G1 predicates or
    /// `hypersolve` replay accept a conic span.
    pub fn from_rational_quadratic_bezier(
        curve: &RationalQuadraticBezier,
    ) -> Result<Self, RationalQuadraticBezierError> {
        Ok(Self {
            start: curve.start().clone(),
            start_tangent: curve.derivative(BezierParameter::START)?,
            end: curve.end().clone(),
            end_tangent: curve.derivative(BezierParameter::END)?,
        })
    }
}

/// Exact G1 continuity report for a chain of path spans.
#[derive(Clone, Debug, PartialEq)]
pub struct TangentChainReport {
    /// Join reports in adjacent-span order.
    pub joins: Vec<TangentJoinReport>,
    /// Number of adjacent pairs in the original chain, including failed joins.
    expected_joins: usize,
}

/// Exact `hypersolve` replay report for a chain of G1 joins.
#[derive(Clone, Debug, PartialEq)]
pub struct G1ChainCertificationReport {
    /// Per-adjacent-join certification reports.
    pub joins: Vec<CandidateCertificationReport>,
    /// Number of adjacent pairs in the original chain, including failed joins.
    expected_joins: usize,
}

impl TangentChainReport {
    /// Require matching endpoints and same-direction tangents at every original
    /// join. Chains of zero or one span satisfy this condition vacuously.
    pub fn all_g1_continuous(&self) -> bool {
        self.first_non_g1_join().is_none()
    }

    /// Locate the first missing, extra, inconsistent or non-G1 continuity record.
    pub fn first_non_g1_join(&self) -> Option<usize> {
        crate::solve::first_incomplete_row(&self.joins, self.expected_joins, |_, join| {
            join.class != TangentJoinClass::G1Continuous || !join.has_matching_alignment()
        })
    }
}

impl G1ChainCertificationReport {
    /// Require endpoint coincidence, collinearity and strict orientation rows
    /// for every original join. A chain of at most one span has no joins.
    pub fn all_certified(&self) -> bool {
        self.first_uncertified_join().is_none()
    }

    /// Return the first missing or extra join, or one with malformed or unproved G1 rows.
    pub fn first_uncertified_join(&self) -> Option<usize> {
        use ConstraintKind::{Equality, GreaterThan};
        crate::solve::first_incomplete_row(&self.joins, self.expected_joins, |_, join| {
            !crate::solve::replay_satisfied(join, &[Equality, Equality, Equality, GreaterThan])
        })
    }
}

/// Tiny `hypersolve` model for exact tangent cross-product certification.
#[derive(Clone, Debug)]
pub struct TangentAlignmentProblem {
    /// Solver problem containing candidate tangent components.
    pub problem: Problem,
    /// Symbol for the candidate tangent X component.
    pub candidate_x_symbol: SymbolId,
    /// Symbol for the candidate tangent Y component.
    pub candidate_y_symbol: SymbolId,
    /// Retained target tangent vector.
    pub target: Point2,
}

/// Tiny `hypersolve` model for exact G1 join certification.
#[derive(Clone, Debug)]
pub struct G1JoinProblem {
    /// Solver problem containing endpoint and tangent candidate components.
    pub problem: Problem,
    /// Symbol for candidate endpoint X.
    pub endpoint_x_symbol: SymbolId,
    /// Symbol for candidate endpoint Y.
    pub endpoint_y_symbol: SymbolId,
    /// Symbol for candidate tangent X.
    pub tangent_x_symbol: SymbolId,
    /// Symbol for candidate tangent Y.
    pub tangent_y_symbol: SymbolId,
    /// Retained target endpoint.
    pub target_endpoint: Point2,
    /// Retained target tangent vector.
    pub target_tangent: Point2,
}

/// Classify two exact tangent vectors by cross and dot products.
///
/// A zero cross product certifies parallelism; the dot product then separates
/// same-direction from opposite-direction tangency. No normalization is
/// performed, so this predicate works with radius-scaled arc tangents,
/// polynomial Bezier hodographs, rational conic derivatives, and line
/// direction vectors without introducing square roots. A definite alignment
/// requires a certificate even when the caller permits terminal approximation.
/// A nonzero component can establish a direction when squaring a tiny
/// vector leaves its norm unresolved. Parallelism and orientation still
/// require their own decisions.
pub fn classify_tangent_alignment(
    first: &Point2,
    second: &Point2,
    policy: PredicatePolicy,
) -> TangentAlignment {
    classify_certified_alignment(first, second, policy.certified_only())
}

/// Under a certified-only policy, test for zero vectors before testing parallelism and orientation.
fn classify_certified_alignment(
    first: &Point2,
    second: &Point2,
    policy: PredicatePolicy,
) -> TangentAlignment {
    if is_zero_vector(first, policy) == Some(true) || is_zero_vector(second, policy) == Some(true) {
        return TangentAlignment::Degenerate;
    }
    if is_zero_vector(first, policy).is_none() || is_zero_vector(second, policy).is_none() {
        return TangentAlignment::Unknown;
    }

    let cross = tangent_cross(first, second);
    match compare_reals(&cross, &Real::zero(), policy).value() {
        Some(Ordering::Less | Ordering::Greater) => TangentAlignment::NotParallel,
        Some(Ordering::Equal) => {
            let dot = tangent_dot(first, second);
            match compare_reals(&dot, &Real::zero(), policy).value() {
                Some(Ordering::Greater) => TangentAlignment::SameDirection,
                Some(Ordering::Less) => TangentAlignment::OppositeDirection,
                Some(Ordering::Equal) => TangentAlignment::Degenerate,
                None => TangentAlignment::Unknown,
            }
        }
        None => TangentAlignment::Unknown,
    }
}

/// Classify a path join from exact endpoint and tangent data.
///
/// The endpoint decision uses `hyperlimit` point equality, then tangent
/// continuity uses [`classify_tangent_alignment`]. This is intentionally a
/// small predicate report, not a repair operation: tangent fillet construction
/// or `hypersolve` may propose adjusted geometry, but under Yap's exact
/// geometric computation model this function only certifies the retained join.
pub fn classify_tangent_join(
    first_endpoint: &Point2,
    first_tangent: &Point2,
    second_endpoint: &Point2,
    second_tangent: &Point2,
    policy: PredicatePolicy,
) -> TangentJoinReport {
    let policy = policy.certified_only();
    match point2_equal(first_endpoint, second_endpoint, policy).value() {
        Some(false) => TangentJoinReport {
            class: TangentJoinClass::EndpointMismatch,
            endpoints_equal: Some(false),
            alignment: None,
        },
        Some(true) => {
            let alignment = classify_certified_alignment(first_tangent, second_tangent, policy);
            let class = TangentJoinClass::at_common_endpoint(alignment);
            TangentJoinReport {
                class,
                endpoints_equal: Some(true),
                alignment: Some(alignment),
            }
        }
        None => TangentJoinReport {
            class: TangentJoinClass::Unknown,
            endpoints_equal: None,
            alignment: None,
        },
    }
}

/// Classify every adjacent tangent join in a retained path chain.
///
/// Each adjacent pair contributes one [`classify_tangent_join`] result,
/// including mismatches and undecided joins. An open chain of `n` spans
/// has `n.saturating_sub(1)` joins. Closing the chain requires a separate
/// last-to-first check. Reclassify after changing endpoints or tangents.
pub fn classify_tangent_chain(
    spans: &[TangentSpan],
    policy: PredicatePolicy,
) -> TangentChainReport {
    let joins = spans
        .windows(2)
        .map(|pair| {
            classify_tangent_join(
                &pair[0].end,
                &pair[0].end_tangent,
                &pair[1].start,
                &pair[1].start_tangent,
                policy,
            )
        })
        .collect();
    TangentChainReport {
        joins,
        expected_joins: spans.len().saturating_sub(1),
    }
}

/// Certify every adjacent G1 join in a retained path chain through `hypersolve`.
///
/// Each adjacent pair lowers to [`g1_join_problem`] and is replayed by
/// [`certify_g1_join_candidate`]. The bounded solver checks endpoint
/// coordinates, a zero cross product and a strictly positive dot product
/// independently of [`classify_tangent_chain`]. Inspect individual rows
/// to distinguish a violated constraint from an undecided residual.
pub fn certify_g1_chain(spans: &[TangentSpan]) -> G1ChainCertificationReport {
    let joins = spans
        .windows(2)
        .map(|pair| {
            let model = g1_join_problem(
                pair[0].end.clone(),
                pair[0].end_tangent.clone(),
                pair[1].start.clone(),
                pair[1].start_tangent.clone(),
            );
            certify_g1_join_candidate(&model)
        })
        .collect();
    G1ChainCertificationReport {
        joins,
        expected_joins: spans.len().saturating_sub(1),
    }
}

/// Create a two-variable exact tangent-alignment residual.
///
/// The residual is `candidate_x * target_y - candidate_y * target_x = 0`.
/// A nonlinear solver may move the candidate tangent components, but accepted
/// results must be replayed by [`certify_tangent_alignment_candidate`]. This is
/// the tangent analogue of the length replay boundary used in routing and
/// follows Yap's rule that numerical proposals are not trusted until exact
/// predicates certify them.
pub fn tangent_alignment_problem(candidate: Point2, target: Point2) -> TangentAlignmentProblem {
    build_tangent_alignment_problem_with_orientation(candidate, target, false)
}

/// Create a two-variable oriented tangent-alignment model.
///
/// This includes the cross-product equality from
/// [`tangent_alignment_problem`] and adds `candidate · target > 0`.
/// The inequality rejects zero and opposite-direction tangents during exact replay while
/// still avoiding vector normalization. That makes it the solver-side
/// counterpart to [`TangentAlignment::SameDirection`].
pub fn oriented_tangent_alignment_problem(
    candidate: Point2,
    target: Point2,
) -> TangentAlignmentProblem {
    build_tangent_alignment_problem_with_orientation(candidate, target, true)
}

/// Create an exact endpoint-plus-oriented-tangent G1 join model.
///
/// The model contains endpoint equality residuals
/// `candidate_endpoint - target_endpoint = 0`, the tangent cross-product
/// equality, and the same-direction dot-product inequality. It is intentionally
/// a certification target for solver proposals: a fillet or smoothing solver
/// may move endpoint and tangent variables, but this model replays the exact
/// retained candidate before the geometry is accepted. That is the path-level
/// version of Yap's proposed-object/certified-decision boundary.
pub fn g1_join_problem(
    candidate_endpoint: Point2,
    candidate_tangent: Point2,
    target_endpoint: Point2,
    target_tangent: Point2,
) -> G1JoinProblem {
    let mut problem = Problem::default();
    let endpoint_x = problem.add_variable("candidate_endpoint_x", candidate_endpoint.x);
    let endpoint_y = problem.add_variable("candidate_endpoint_y", candidate_endpoint.y);
    let tangent_x = problem.add_variable("candidate_tangent_x", candidate_tangent.x);
    let tangent_y = problem.add_variable("candidate_tangent_y", candidate_tangent.y);

    let endpoint_x_symbol = SymbolId(endpoint_x.0);
    let endpoint_y_symbol = SymbolId(endpoint_y.0);
    let tangent_x_symbol = SymbolId(tangent_x.0);
    let tangent_y_symbol = SymbolId(tangent_y.0);
    let endpoint_x_expr = Expr::symbol(endpoint_x_symbol, "candidate_endpoint_x");
    let endpoint_y_expr = Expr::symbol(endpoint_y_symbol, "candidate_endpoint_y");
    let tangent_x_expr = Expr::symbol(tangent_x_symbol, "candidate_tangent_x");
    let tangent_y_expr = Expr::symbol(tangent_y_symbol, "candidate_tangent_y");

    problem.add_constraint(Constraint::equality(
        "join endpoint x",
        endpoint_x_expr - Expr::real(target_endpoint.x.clone()),
    ));
    problem.add_constraint(Constraint::equality(
        "join endpoint y",
        endpoint_y_expr - Expr::real(target_endpoint.y.clone()),
    ));
    problem.add_constraint(Constraint::equality(
        "join tangent cross product",
        tangent_x_expr.clone() * Expr::real(target_tangent.y.clone())
            - tangent_y_expr.clone() * Expr::real(target_tangent.x.clone()),
    ));
    problem.add_constraint(Constraint {
        name: "join tangent same direction dot product".to_string(),
        kind: ConstraintKind::GreaterThan,
        residual: tangent_x_expr * Expr::real(target_tangent.x.clone())
            + tangent_y_expr * Expr::real(target_tangent.y.clone()),
        weight: Real::one(),
        active: true,
    });

    G1JoinProblem {
        problem,
        endpoint_x_symbol,
        endpoint_y_symbol,
        tangent_x_symbol,
        tangent_y_symbol,
        target_endpoint,
        target_tangent,
    }
}

/// Bind the candidate coordinates and record the cross equality, optionally followed by a strict dot inequality.
fn build_tangent_alignment_problem_with_orientation(
    candidate: Point2,
    target: Point2,
    require_same_direction: bool,
) -> TangentAlignmentProblem {
    let mut problem = Problem::default();
    let candidate_x = problem.add_variable("candidate_tangent_x", candidate.x);
    let candidate_y = problem.add_variable("candidate_tangent_y", candidate.y);
    let candidate_x_symbol = SymbolId(candidate_x.0);
    let candidate_y_symbol = SymbolId(candidate_y.0);
    let candidate_x_expr = Expr::symbol(candidate_x_symbol, "candidate_tangent_x");
    let candidate_y_expr = Expr::symbol(candidate_y_symbol, "candidate_tangent_y");
    let residual = candidate_x_expr.clone() * Expr::real(target.y.clone())
        - candidate_y_expr.clone() * Expr::real(target.x.clone());
    problem.add_constraint(Constraint::equality("tangent cross product", residual));
    if require_same_direction {
        problem.add_constraint(Constraint {
            name: "tangent same direction dot product".to_string(),
            kind: ConstraintKind::GreaterThan,
            residual: candidate_x_expr * Expr::real(target.x.clone())
                + candidate_y_expr * Expr::real(target.y.clone()),
            weight: Real::one(),
            active: true,
        });
    }
    TangentAlignmentProblem {
        problem,
        candidate_x_symbol,
        candidate_y_symbol,
        target,
    }
}

/// Certify the current candidate tangent by exact residual replay.
pub fn certify_tangent_alignment_candidate(
    model: &TangentAlignmentProblem,
) -> CandidateCertificationReport {
    let analysis = model.problem.analyze();
    let context = context_from_problem(&model.problem);
    certify_candidate(&analysis, &context)
}

/// Certify the current G1 join candidate by exact residual replay.
pub fn certify_g1_join_candidate(model: &G1JoinProblem) -> CandidateCertificationReport {
    let analysis = model.problem.analyze();
    let context = context_from_problem(&model.problem);
    certify_candidate(&analysis, &context)
}

/// Return the exact 2D cross product of two tangent vectors.
pub fn tangent_cross(first: &Point2, second: &Point2) -> Real {
    first.x.clone() * second.y.clone() - first.y.clone() * second.x.clone()
}

/// Return the exact dot product of two tangent vectors.
pub fn tangent_dot(first: &Point2, second: &Point2) -> Real {
    first.x.clone() * second.x.clone() + first.y.clone() * second.y.clone()
}

/// Return the exact squared norm of a tangent vector.
pub fn tangent_norm_squared(vector: &Point2) -> Real {
    Real::signed_product_sum(
        [true, true],
        [[&vector.x, &vector.x], [&vector.y, &vector.y]],
    )
}

/// Test components in order. Either nonzero component excludes a
/// stationary vector, even if the other sign is unknown. Only two
/// certified zeros establish stationarity.
pub(crate) fn components_are_zero(vector: &Point2, policy: PredicatePolicy) -> Option<bool> {
    let policy = policy.certified_only();
    let x = compare_reals(&vector.x, &Real::zero(), policy).value();
    if matches!(x, Some(Ordering::Less | Ordering::Greater)) {
        return Some(false);
    }
    match compare_reals(&vector.y, &Real::zero(), policy).value()? {
        Ordering::Less | Ordering::Greater => Some(false),
        Ordering::Equal => x.map(|order| order == Ordering::Equal),
    }
}

/// Check the squared norm first for alignment. If its sign cannot
/// be certified, use the components at their original scale. A negative
/// squared norm is inconsistent and cannot certify a direction.
fn is_zero_vector(vector: &Point2, policy: PredicatePolicy) -> Option<bool> {
    match compare_reals(&tangent_norm_squared(vector), &Real::zero(), policy).value() {
        Some(Ordering::Equal) => Some(true),
        Some(Ordering::Greater) => Some(false),
        Some(Ordering::Less) => None,
        None => components_are_zero(vector, policy),
    }
}
