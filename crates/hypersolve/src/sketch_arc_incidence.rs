//! Radius equations and closed sector inequalities for point-on-arc replay.

use crate::sketch::SketchArcPointSweep;
use crate::symbolic::Expr;

/// Exact residual expressions for a retained point-on-circular-arc relation.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ArcPointIncidenceExprs {
    /// Equations certifying that the arc endpoints lie on the retained radius.
    pub(crate) endpoint_radius: [Expr; 2],
    /// Equation certifying that the candidate point lies on the parent circle.
    pub(crate) point_radius: Expr,
    /// Signed orientation predicate certifying the retained arc sweep branch.
    /// Callers lower this as `>= 0`.
    pub(crate) sweep_branch: Expr,
    /// Inclusive sector predicates certifying the point's location on the
    /// selected sweep branch. Callers lower each as `>= 0`.
    pub(crate) point_branch: Vec<Expr>,
    /// Unsquared source radius. A selected radial direction requires strict positivity.
    pub(crate) radius: Expr,
}

/// Build exact rows for a retained point lying on a selected circular-arc
/// sweep branch.
///
/// Let `s = start - center`, `e = end - center`, and `p = point - center`.
/// Each radial vector must have squared length `radius²`, with `radius > 0`.
/// Determinants select the sweep orientation and the closed half-planes
/// containing the query. A [major selection](SketchArcPointSweep) uses
/// one endpoint determinant. Its closed half-plane cuts the circle in a
/// semicircle. The two choices can overlap in an arc of positive length.
///
/// On a minor arc the angle from the start to the query is at most the angle
/// from the start to the end. Cosine decreases on [0, π], so this requires
/// `s · p ≥ s · e`. For coincident endpoints this admits only the start,
/// even though the antipode also lies on both determinant boundaries.
pub(crate) fn arc_point_incidence_exprs(
    center: &[Expr; 2],
    start: &[Expr; 2],
    end: &[Expr; 2],
    point: &[Expr; 2],
    radius: Expr,
    sweep: SketchArcPointSweep,
) -> ArcPointIncidenceExprs {
    let start_radius = [
        start[0].clone() - center[0].clone(),
        start[1].clone() - center[1].clone(),
    ];
    let end_radius = [
        end[0].clone() - center[0].clone(),
        end[1].clone() - center[1].clone(),
    ];
    let point_radius = [
        point[0].clone() - center[0].clone(),
        point[1].clone() - center[1].clone(),
    ];
    let start_cross_end = cross2(&start_radius, &end_radius);
    let start_cross_point = cross2(&start_radius, &point_radius);
    let point_cross_end = cross2(&point_radius, &end_radius);

    ArcPointIncidenceExprs {
        endpoint_radius: [
            squared_norm2(&start_radius) - radius.clone() * radius.clone(),
            squared_norm2(&end_radius) - radius.clone() * radius.clone(),
        ],
        point_radius: squared_norm2(&point_radius) - radius.clone() * radius.clone(),
        radius,
        sweep_branch: signed_for_nonnegative(start_cross_end, sweep.arc_cross_sign()),
        point_branch: sweep
            .point_predicates()
            .into_iter()
            .map(|(kind, sign)| {
                let predicate = match kind {
                    ArcPointBranchPredicate::StartToPoint => start_cross_point.clone(),
                    ArcPointBranchPredicate::PointToEnd => point_cross_end.clone(),
                    ArcPointBranchPredicate::MinorAngleBound => dot2(
                        &start_radius,
                        &[
                            point[0].clone() - end[0].clone(),
                            point[1].clone() - end[1].clone(),
                        ],
                    ),
                };
                signed_for_nonnegative(predicate, sign)
            })
            .collect(),
    }
}

/// Select the determinant or scalar product that bounds the point on its retained sweep.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum ArcPointBranchPredicate {
    /// Determinant from the start radius to the candidate radius.
    StartToPoint,
    /// Determinant from the candidate radius to the end radius.
    PointToEnd,
    /// Start radius dotted with the displacement from the end to the query.
    MinorAngleBound,
}

/// Negate a determinant for a negative branch sign so every sector test can use an inclusive
/// lower bound of zero.
fn signed_for_nonnegative(expr: Expr, sign: i8) -> Expr {
    if sign >= 0 { expr } else { Expr::zero() - expr }
}

/// Compute the signed planar determinant of two radius vectors.
fn cross2(a: &[Expr; 2], b: &[Expr; 2]) -> Expr {
    a[0].clone() * b[1].clone() - a[1].clone() * b[0].clone()
}

/// Form the planar scalar product in component order.
fn dot2(a: &[Expr; 2], b: &[Expr; 2]) -> Expr {
    a[0].clone() * b[0].clone() + a[1].clone() * b[1].clone()
}

/// Square the radial distance by taking the vector’s scalar product with itself.
fn squared_norm2(v: &[Expr; 2]) -> Expr {
    dot2(v, v)
}
