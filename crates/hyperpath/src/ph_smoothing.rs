//! Exact certification for retained PH smoothing spans.
//!
//! The caller proposes a quintic PH span between oriented endpoint tangents.
//! Replay compares its integrated endpoints and unnormalized derivatives with
//! those targets. Each derivative is the square of the retained complex
//! generator, and endpoint orientation follows from collinearity and positive
//! dot product once both tangent norms are known to be nonzero.

use hyperlimit::{Point2, PredicatePolicy, Sign, classify_real_sign};
use hyperreal::Real;
use hypersolve::{
    CandidateCertificationReport, Constraint, ConstraintKind, Expr, Problem, certify_candidate,
    context_from_problem,
};

use crate::ph::{PhCurveError, QuinticPythagoreanHodograph};
use crate::solve::replay_satisfied;
use crate::tangent::{TangentSpan, tangent_dot};

/// Endpoint and orientation evidence for a proposed quintic PH join.
///
/// A report can include violations and unresolved rows. After changing
/// the curve or targets, rerun [the replay](certify_quintic_ph_g1_smoothing).
#[derive(Clone, Debug)]
pub struct QuinticPhG1SmoothingReport {
    /// Exact PH candidate whose endpoints and branch tangents were replayed.
    pub curve: QuinticPythagoreanHodograph,
    /// Retained point the PH span must start at.
    pub start: Point2,
    /// Retained nonzero tangent direction the PH start derivative must follow.
    pub start_tangent: Point2,
    /// Retained point the PH span must end at.
    pub end: Point2,
    /// Retained nonzero tangent direction the PH end derivative must follow.
    pub end_tangent: Point2,
    /// Exact PH derivative at `t = 0`.
    pub curve_start_derivative: Point2,
    /// Exact PH derivative at `t = 1`.
    pub curve_end_derivative: Point2,
    /// Solver replay report for endpoint equality, tangent cross rows, and
    /// same-direction tangent branch inequalities.
    pub certification: CandidateCertificationReport,
}

impl QuinticPhG1SmoothingReport {
    /// Require all eight residuals in order, with their original constraint
    /// kinds, consistent counts and a proof of satisfaction in every row.
    /// This checks the recorded evidence without recomputing the geometry.
    pub fn all_satisfied(&self) -> bool {
        use ConstraintKind::{Equality, GreaterOrEqual};
        replay_satisfied(
            &self.certification,
            &[
                Equality,
                Equality,
                Equality,
                Equality,
                Equality,
                GreaterOrEqual,
                Equality,
                GreaterOrEqual,
            ],
        )
    }
}

/// Certify a retained quintic PH span against explicit endpoint/tangent data.
///
/// Both policies require certified signs. A proved zero tangent gives
/// [`PhCurveError::DegenerateTangent`] even if another norm is unresolved.
/// With no proved zero, an undecided norm gives [`PhCurveError::PredicateUnresolved`].
///
/// Hypersolve first checks the start and end coordinates in x, y order.
/// At each end it then checks that the cross product vanishes and the dot
/// product is nonnegative. For nonzero collinear vectors this selects the
/// same direction and allows different speeds. A reversed tangent violates
/// the dot row. The solver can also leave a residual undecided.
///
/// Use [`QuinticPhG1SmoothingReport::all_satisfied`] to check the join.
/// This test says nothing about interior regularity or collision clearance.
pub fn certify_quintic_ph_g1_smoothing(
    curve: &QuinticPythagoreanHodograph,
    start: Point2,
    start_tangent: Point2,
    end: Point2,
    end_tangent: Point2,
    policy: PredicatePolicy,
) -> Result<QuinticPhG1SmoothingReport, PhCurveError> {
    let curve_start_derivative = curve.start_derivative();
    let curve_end_derivative = curve.end_derivative();
    require_nonzero_tangents(
        [
            &start_tangent,
            &end_tangent,
            &curve_start_derivative,
            &curve_end_derivative,
        ],
        policy,
    )?;

    let mut problem = Problem::default();
    add_point_equality_rows(&mut problem, "PH smoothing start", curve.start(), &start);
    add_point_equality_rows(&mut problem, "PH smoothing end", curve.end(), &end);
    add_same_direction_rows(
        &mut problem,
        "PH smoothing start tangent",
        &curve_start_derivative,
        &start_tangent,
    );
    add_same_direction_rows(
        &mut problem,
        "PH smoothing end tangent",
        &curve_end_derivative,
        &end_tangent,
    );

    let analysis = problem.analyze();
    let context = context_from_problem(&problem);
    Ok(QuinticPhG1SmoothingReport {
        curve: curve.clone(),
        start,
        start_tangent,
        end,
        end_tangent,
        curve_start_derivative,
        curve_end_derivative,
        certification: certify_candidate(&analysis, &context),
    })
}

/// Certify a PH smoothing candidate inserted between two retained path spans.
///
/// The PH span is checked from `incoming.end` along `incoming.end_tangent` to
/// `outgoing.start` along `outgoing.start_tangent`. This keeps the smoothing
/// candidate separate from route planning: a solver may propose the PH
/// hodograph, but exact replay decides whether the candidate is admissible.
/// Returns the same preflight errors and per-row evidence as the point-based replay.
pub fn certify_quintic_ph_g1_smoothing_between(
    curve: &QuinticPythagoreanHodograph,
    incoming: &TangentSpan,
    outgoing: &TangentSpan,
    policy: PredicatePolicy,
) -> Result<QuinticPhG1SmoothingReport, PhCurveError> {
    certify_quintic_ph_g1_smoothing(
        curve,
        incoming.end.clone(),
        incoming.end_tangent.clone(),
        outgoing.start.clone(),
        outgoing.start_tangent.clone(),
        policy,
    )
}

/// Bind the two candidate coordinates separately and compare each with its retained target.
fn add_point_equality_rows(
    problem: &mut Problem,
    prefix: &str,
    actual: &Point2,
    expected: &Point2,
) {
    let actual_x = problem.add_variable(format!("{prefix} x"), actual.x.clone());
    let actual_y = problem.add_variable(format!("{prefix} y"), actual.y.clone());
    problem.add_constraint(Constraint::equality(
        format!("{prefix} x equality"),
        Expr::symbol(actual_x.into(), "actual_x") - Expr::real(expected.x.clone()),
    ));
    problem.add_constraint(Constraint::equality(
        format!("{prefix} y equality"),
        Expr::symbol(actual_y.into(), "actual_y") - Expr::real(expected.y.clone()),
    ));
}

/// Bind both vectors and test collinearity and nonnegative dot product after the nonzero checks.
fn add_same_direction_rows(
    problem: &mut Problem,
    prefix: &str,
    actual: &Point2,
    expected: &Point2,
) {
    let actual_x = problem.add_variable(format!("{prefix} x"), actual.x.clone());
    let actual_y = problem.add_variable(format!("{prefix} y"), actual.y.clone());
    let expected_x = problem.add_variable(format!("{prefix} expected x"), expected.x.clone());
    let expected_y = problem.add_variable(format!("{prefix} expected y"), expected.y.clone());
    let ax = Expr::symbol(actual_x.into(), "actual_x");
    let ay = Expr::symbol(actual_y.into(), "actual_y");
    let ex = Expr::symbol(expected_x.into(), "expected_x");
    let ey = Expr::symbol(expected_y.into(), "expected_y");
    problem.add_constraint(Constraint::equality(
        format!("{prefix} cross equality"),
        ax.clone() * ey.clone() - ay.clone() * ex.clone(),
    ));
    problem.add_constraint(Constraint {
        name: format!("{prefix} dot same-direction"),
        kind: ConstraintKind::GreaterOrEqual,
        residual: ax * ex + ay * ey,
        weight: Real::one(),
        active: true,
    });
}

/// Inspect the supplied directions first and then the two PH derivatives.
/// Stop at a proved zero. Otherwise remember any missing proof while
/// checking the remaining norms for an independent reason to reject.
fn require_nonzero_tangents(
    tangents: [&Point2; 4],
    policy: PredicatePolicy,
) -> Result<(), PhCurveError> {
    let mut result = Ok(());
    for tangent in tangents {
        let norm = tangent_dot(tangent, tangent);
        match classify_real_sign(&norm, policy.certified_only()).value() {
            Some(Sign::Zero) => return Err(PhCurveError::DegenerateTangent),
            Some(Sign::Positive) => {}
            Some(Sign::Negative) | None => result = Err(PhCurveError::PredicateUnresolved),
        }
    }
    result
}
