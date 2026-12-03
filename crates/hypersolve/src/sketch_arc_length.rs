//! Symbolic comparison of a segment length with a circular minor or selected major sweep.
//! Endpoint incidence and orientation use polynomial rows. The length comparison retains
//! the principal inverse cosine and, for the major sweep, its complement in a full turn.

use hyperreal::Real;

use crate::symbolic::Expr;

/// Exact residual expressions for a retained 2D line/minor-arc length relation.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct LineArcLengthExprs {
    /// Equations certifying that the start and end points lie on the retained
    /// radius circle.
    pub(crate) endpoint_radius: [Expr; 2],
    /// Exact symbolic residual `|line|^2 - (radius * acos(cos(theta)))^2`.
    ///
    /// The angle is the principal unsigned angle between the retained start
    /// and end radius vectors in `[0, π]`. For radius `r > 0`, the minor arc length lies
    /// in `[0, πr]`. A semicircle attains the upper bound.
    pub(crate) length_equality: Expr,
}

/// Exact residual expressions for a retained branch-aware 2D line/arc sweep
/// length relation.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct LineArcSweepLengthExprs {
    /// Equations certifying that the start and end points lie on the retained
    /// radius circle.
    pub(crate) endpoint_radius: [Expr; 2],
    /// Signed orientation predicate for the chosen sweep branch. Callers lower
    /// this as `>= 0`.
    pub(crate) sweep_branch: Expr,
    /// Exact symbolic residual `|line|^2 - (radius * sweep_angle)^2`.
    pub(crate) length_equality: Expr,
}

/// Build exact rows for a retained line length equal to a circular minor arc.
///
/// Let `s = start - center`, `e = end - center`, and `d` be the line direction.
/// The package contains:
///
/// - `|s|^2 - radius^2 == 0`;
/// - `|e|^2 - radius^2 == 0`;
/// - `|d|^2 - (radius * acos((s . e) / (|s| |e|)))^2 == 0`.
///
/// The final residual deliberately contains `acos`: exact replay may evaluate
/// it through `hyperreal`, but callers should not treat it as a polynomial
/// proof row. The line length is squared to avoid introducing a second
/// square-root branch for a segment whose length is already nonnegative by
/// construction. Zero-radius arcs and degenerate endpoints remain explicit
/// retained-domain obligations because the cosine expression divides by
/// `|s| |e|`.
pub(crate) fn line_arc_length_exprs(
    center: &[Expr; 2],
    start: &[Expr; 2],
    end: &[Expr; 2],
    radius: Expr,
    line_direction: &[Expr; 2],
) -> LineArcLengthExprs {
    let start_radius = [
        start[0].clone() - center[0].clone(),
        start[1].clone() - center[1].clone(),
    ];
    let end_radius = [
        end[0].clone() - center[0].clone(),
        end[1].clone() - center[1].clone(),
    ];
    let cosine = angle_cosine_expr(&start_radius, &end_radius);
    let arc_length = radius.clone() * cosine.acos();

    LineArcLengthExprs {
        endpoint_radius: [
            squared_norm2(&start_radius) - radius.clone() * radius.clone(),
            squared_norm2(&end_radius) - radius.clone() * radius,
        ],
        length_equality: squared_norm2(line_direction) - arc_length.clone() * arc_length,
    }
}

/// Build exact rows for a retained line length equal to an explicit circular
/// sweep branch.
///
/// `theta = acos(cos(s,e))` is the principal unsigned endpoint angle. The
/// retained [`crate::sketch::SketchArcLengthSweep`] chooses both a direction and whether that
/// direction follows the minor or major sweep:
///
/// - counterclockwise minor: `s x e >= 0`, angle `theta`;
/// - clockwise minor: `-(s x e) >= 0`, angle `theta`;
/// - counterclockwise major: `-(s x e) >= 0`, angle `2*pi - theta`;
/// - clockwise major: `s x e >= 0`, angle `2*pi - theta`.
///
/// The signed branch row is not redundant metadata. It is the exact replay
/// evidence for the semantic branch, following the exact requirement that branch
/// decisions stay reportable instead of being folded into a numerical solver
/// proposal. The transcendental row stays explicit because circular sweep
/// length is not generally an algebraic predicate.
pub(crate) fn line_arc_sweep_length_exprs(
    center: &[Expr; 2],
    start: &[Expr; 2],
    end: &[Expr; 2],
    radius: Expr,
    line_direction: &[Expr; 2],
    major_sweep: bool,
    positive_cross_branch: bool,
) -> LineArcSweepLengthExprs {
    let start_radius = [
        start[0].clone() - center[0].clone(),
        start[1].clone() - center[1].clone(),
    ];
    let end_radius = [
        end[0].clone() - center[0].clone(),
        end[1].clone() - center[1].clone(),
    ];
    let theta = angle_cosine_expr(&start_radius, &end_radius).acos();
    let sweep_angle = if major_sweep {
        Expr::real(Real::from(2) * Real::pi()) - theta
    } else {
        theta
    };
    let signed_cross = cross2(&start_radius, &end_radius);
    let sweep_branch = if positive_cross_branch {
        signed_cross
    } else {
        Expr::zero() - signed_cross
    };
    let arc_length = radius.clone() * sweep_angle;

    LineArcSweepLengthExprs {
        endpoint_radius: [
            squared_norm2(&start_radius) - radius.clone() * radius.clone(),
            squared_norm2(&end_radius) - radius.clone() * radius,
        ],
        sweep_branch,
        length_equality: squared_norm2(line_direction) - arc_length.clone() * arc_length,
    }
}

/// Divide the endpoint-vector dot product by the product of their lengths. Both radii must be nonzero.
fn angle_cosine_expr(a: &[Expr; 2], b: &[Expr; 2]) -> Expr {
    dot2(a, b) / (squared_norm2(a).sqrt() * squared_norm2(b).sqrt())
}

/// Signed determinant of the two radius vectors in start-to-end order.
fn cross2(a: &[Expr; 2], b: &[Expr; 2]) -> Expr {
    a[0].clone() * b[1].clone() - a[1].clone() * b[0].clone()
}

/// Planar inner product used for endpoint norms and the cosine numerator.
fn dot2(a: &[Expr; 2], b: &[Expr; 2]) -> Expr {
    a[0].clone() * b[0].clone() + a[1].clone() * b[1].clone()
}

/// Square the vector length by taking its inner product with itself.
fn squared_norm2(v: &[Expr; 2]) -> Expr {
    dot2(v, v)
}
