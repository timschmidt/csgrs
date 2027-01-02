//! Workplane projection polynomials for retained sketch constraints.
//!
//! A scalar-first quaternion gives three polynomial axis vectors. Their use as
//! orthonormal axes requires a separate unit-quaternion residual and replay.

use crate::symbolic::Expr;

/// Build the exact unit-quaternion guard `w^2+x^2+y^2+z^2-1`.
pub(crate) fn unit_quaternion_residual(quaternion: &[Expr; 4]) -> Expr {
    squared_norm4(quaternion) - Expr::int(1)
}

/// Build the exact squared distance after projecting `delta` onto a workplane.
///
/// The returned expression is `(delta . U)^2 + (delta . V)^2`, where `U` and
/// `V` are the polynomial frame axes. A unit quaternion makes this the
/// squared separation in the plane. The normal displacement drops out.
/// Callers retain the square root only for proposal residuals.
pub(crate) fn projected_distance_squared(delta: &[Expr; 3], quaternion: &[Expr; 4]) -> Expr {
    let (u_axis, v_axis, _) = quaternion_frame_axes_expr(quaternion);
    let u = dot3(delta, &u_axis);
    let v = dot3(delta, &v_axis);
    u.clone() * u + v.clone() * v
}

/// Project a retained 3D direction into exact workplane `U/V` coordinates.
///
/// The two coordinates are the dot products with U and V. They retain the
/// projected length. A spatial vector parallel to the frame normal projects
/// to zero. Callers using it as a supporting line or tangent must check its
/// squared length at the candidate.
pub(crate) fn projected_direction2(direction: &[Expr; 3], quaternion: &[Expr; 4]) -> [Expr; 2] {
    let (u_axis, v_axis, _) = quaternion_frame_axes_expr(quaternion);
    [dot3(direction, &u_axis), dot3(direction, &v_axis)]
}

/// Build the exact squared length of a retained 3D direction after workplane projection.
///
/// With a certified unit quaternion the sum of the two squared coordinates
/// measures squared Euclidean length in the plane, including zero for a
/// direction parallel to its normal.
pub(crate) fn projected_direction_squared_length(
    direction: &[Expr; 3],
    quaternion: &[Expr; 4],
) -> Expr {
    let [u, v] = projected_direction2(direction, quaternion);
    u.clone() * u + v.clone() * v
}

/// Return the signed determinant of the projected offset and line direction
/// together with the squared projected direction length.
///
/// The returned pair is `(cross_uv, |dir_uv|^2)`, where `cross_uv` is the
/// 2D cross product after projecting both vectors to the workplane `U/V`
/// basis. Callers can compare `cross_uv^2` with `distance^2 * |dir_uv|^2`
/// without normalizing the line direction. Measure the point displacement from
/// a point on the supporting line. The distance equation requires a unit frame
/// and a strictly positive squared projected direction length.
pub(crate) fn projected_line_cross_and_norm_squared(
    point_delta: &[Expr; 3],
    line_direction: &[Expr; 3],
    quaternion: &[Expr; 4],
) -> (Expr, Expr) {
    let (u_axis, v_axis, _) = quaternion_frame_axes_expr(quaternion);
    let point_u = dot3(point_delta, &u_axis);
    let point_v = dot3(point_delta, &v_axis);
    let line_u = dot3(line_direction, &u_axis);
    let line_v = dot3(line_direction, &v_axis);
    let cross = point_u * line_v.clone() - point_v * line_u.clone();
    let direction_squared = line_u.clone() * line_u + line_v.clone() * line_v;
    (cross, direction_squared)
}

/// Sum the squares of the four quaternion components in their stored order.
fn squared_norm4(direction: &[Expr; 4]) -> Expr {
    direction[0].clone() * direction[0].clone()
        + direction[1].clone() * direction[1].clone()
        + direction[2].clone() * direction[2].clone()
        + direction[3].clone() * direction[3].clone()
}

/// Form a spatial scalar product for a displacement and one polynomial frame axis.
fn dot3(a: &[Expr; 3], b: &[Expr; 3]) -> Expr {
    a[0].clone() * b[0].clone() + a[1].clone() * b[1].clone() + a[2].clone() * b[2].clone()
}

/// Build the U, V and N columns of the quaternion matrix in that order. Their lengths depend on
/// the quaternion norm until the separate unit guard is certified.
pub(crate) fn quaternion_frame_axes_expr(
    quaternion: &[Expr; 4],
) -> ([Expr; 3], [Expr; 3], [Expr; 3]) {
    let w = quaternion[0].clone();
    let x = quaternion[1].clone();
    let y = quaternion[2].clone();
    let z = quaternion[3].clone();
    let two = Expr::int(2);

    let ww = w.clone() * w.clone();
    let xx = x.clone() * x.clone();
    let yy = y.clone() * y.clone();
    let zz = z.clone() * z.clone();
    let wx = w.clone() * x.clone();
    let wy = w.clone() * y.clone();
    let wz = w.clone() * z.clone();
    let xy = x.clone() * y.clone();
    let xz = x.clone() * z.clone();
    let yz = y.clone() * z.clone();

    let u_axis = [
        ww.clone() + xx.clone() - yy.clone() - zz.clone(),
        two.clone() * (xy.clone() + wz.clone()),
        two.clone() * (xz.clone() - wy.clone()),
    ];
    let v_axis = [
        two.clone() * (xy - wz),
        ww.clone() - xx.clone() + yy.clone() - zz.clone(),
        two.clone() * (yz.clone() + wx.clone()),
    ];
    let n_axis = [two.clone() * (xz + wy), two * (yz - wx), ww - xx - yy + zz];

    (u_axis, v_axis, n_axis)
}
