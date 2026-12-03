//! Represent a planar turn by (dot, cross) of the two measured directions.
//! Its squared norm is the product of their squared lengths. Two such angle
//! vectors have the same direction exactly when their determinant is zero and
//! their dot product is strictly positive.

use crate::symbolic::Expr;

/// Exact residual expressions for a retained oriented 2D equal-angle relation.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct OrientedAngleExprs {
    /// Determinant of the two angle vectors. Replay requires zero.
    pub(crate) angle_vector_collinear: Expr,
    /// Dot product of the two angle vectors. Strict positivity proves both are nonzero.
    pub(crate) same_branch: Expr,
}

/// Build the collinearity equation and strict branch predicate from four unnormalized
/// directions in one planar frame. Positive scaling of any operand scales both rows
/// by that factor and preserves their decisions, including at right angles.
pub(crate) fn oriented_angle_exprs(
    a: &[Expr; 2],
    b: &[Expr; 2],
    c: &[Expr; 2],
    d: &[Expr; 2],
) -> OrientedAngleExprs {
    let first_dot = dot2(a, b);
    let first_cross = cross2(a, b);
    let second_dot = dot2(c, d);
    let second_cross = cross2(c, d);

    OrientedAngleExprs {
        angle_vector_collinear: first_dot.clone() * second_cross.clone()
            - first_cross.clone() * second_dot.clone(),
        same_branch: first_dot * second_dot + first_cross * second_cross,
    }
}

/// Scalar product of two measured directions. For nonzero directions it is their cosine times both lengths.
fn dot2(a: &[Expr; 2], b: &[Expr; 2]) -> Expr {
    a[0].clone() * b[0].clone() + a[1].clone() * b[1].clone()
}

/// Signed determinant of two measured directions. For nonzero directions it is their oriented sine times both lengths.
fn cross2(a: &[Expr; 2], b: &[Expr; 2]) -> Expr {
    a[0].clone() * b[1].clone() - a[1].clone() * b[0].clone()
}
