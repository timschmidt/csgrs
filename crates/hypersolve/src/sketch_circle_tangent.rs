//! Center-distance equation for the selected internal or external contact branch of two planar circles.

use crate::sketch::SketchCircleTangencyBranch;
use crate::symbolic::Expr;

/// Exact residual expressions for retained 2D circle/circle tangency.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CircleCircleTangentExprs {
    /// Branch-specific polynomial row:
    /// `|center_b-center_a|^2 - (r_a+r_b)^2` for external tangency, or
    /// `|center_b-center_a|^2 - (r_a-r_b)^2` for internal tangency.
    pub(crate) tangency: Expr,
    /// Both original unsquared radii must be positive for ordinary circle tangency.
    pub(crate) radii: [Expr; 2],
    /// On the internal branch this must be positive to exclude coincident circles.
    pub(crate) internal_separation_squared: Option<Expr>,
}

/// Build the exact circle/circle tangency row for a retained branch.
///
/// Let `d = center_b - center_a`. External tangency replays
/// `|d|^2 == (r_a + r_b)^2`; internal tangency replays
/// `|d|^2 == (r_a - r_b)^2`. The row deliberately avoids square roots,
/// normalization, and absolute values. The positive radii make external contact
/// imply distinct centers. Internal contact requires the separate center guard.
pub(crate) fn circle_circle_tangent_exprs(
    first_center: &[Expr; 2],
    first_radius: Expr,
    second_center: &[Expr; 2],
    second_radius: Expr,
    branch: SketchCircleTangencyBranch,
) -> CircleCircleTangentExprs {
    let center_delta = [
        second_center[0].clone() - first_center[0].clone(),
        second_center[1].clone() - first_center[1].clone(),
    ];
    let separation_squared = squared_norm2(&center_delta);
    let (branch_radius, internal_separation_squared) = match branch {
        SketchCircleTangencyBranch::External => {
            (first_radius.clone() + second_radius.clone(), None)
        }
        SketchCircleTangencyBranch::Internal => (
            first_radius.clone() - second_radius.clone(),
            Some(separation_squared.clone()),
        ),
    };
    CircleCircleTangentExprs {
        tangency: separation_squared - branch_radius.clone() * branch_radius,
        radii: [first_radius, second_radius],
        internal_separation_squared,
    }
}

/// Form the squared distance between circle centers from their planar displacement.
fn squared_norm2(v: &[Expr; 2]) -> Expr {
    v[0].clone() * v[0].clone() + v[1].clone() * v[1].clone()
}
