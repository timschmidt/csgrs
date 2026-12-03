//! Exact polynomial equations for contact at a selected planar arc endpoint.
//!
//! The sketch layer resolves handles, chooses endpoints and projects spatial operands into the
//! workplane. These expressions describe incidence and direction at the selected point.
//! The lowering chooses the equality or inequality for each expression.

use crate::symbolic::Expr;

/// Exact residual expressions for oriented contact of a planar arc with a line endpoint or cubic jet.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ArcTangentExprs {
    /// Original distance parameter. Squared incidence loses its sign, so replay also requires
    /// this scalar to be strictly positive.
    pub(crate) radius: Expr,
    /// Equation certifying that the selected arc endpoint lies on the retained
    /// radius circle.
    pub(crate) arc_endpoint_radius: Expr,
    /// Coordinate incidence rows between the supplied contact point and the
    /// selected arc endpoint.
    pub(crate) endpoint_incidence: [Expr; 2],
    /// Equation certifying that the radius vector is perpendicular to the
    /// supplied tangent direction.
    pub(crate) radius_perpendicular: Expr,
    /// Signed cross product of the radial vector and supplied tangent. Strict positivity
    /// selects the requested orientation and requires both vectors to be nonzero.
    pub(crate) orientation: Expr,
}

/// Exact residual expressions for retained 2D arc-cubic second-order contact.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ArcCubicSecondOrderContactExprs {
    /// Endpoint, radius, perpendicularity and orientation obligations for the first derivative.
    pub(crate) tangent: ArcTangentExprs,
    /// Exact second-order circle-contact row
    /// `B'(t).B'(t) + (B(t)-C).B''(t)`.
    pub(crate) second_order_contact: Expr,
}

/// Exact residual expressions for a retained 2D arc-arc tangency relation.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ArcArcTangentExprs {
    /// Original scalar radii in operand order. Each must be positive at the candidate.
    pub(crate) radii: [Expr; 2],
    /// Equations certifying that both selected arc endpoints lie on their
    /// retained radius circles.
    pub(crate) endpoint_radius: [Expr; 2],
    /// Coordinate incidence rows between the selected arc endpoints.
    pub(crate) endpoint_incidence: [Expr; 2],
    /// Equation certifying that the two radius vectors are collinear.
    pub(crate) radius_cross: Expr,
    /// Signed radial dot product. Strict positivity selects the requested same or opposite direction.
    pub(crate) radius_branch: Expr,
}

/// Compare the selected points and form the radial vector from center to arc endpoint.
/// Replay requires equal endpoints, positive radius, squared radial length equal to radius
/// squared, and zero radial dot product with the supplied tangent. The signed cross
/// product must be positive. A negative orientation sign selects the clockwise branch.
pub(crate) fn arc_tangent_exprs(
    center: &[Expr; 2],
    arc_endpoint: &[Expr; 2],
    radius: Expr,
    contact_point: &[Expr; 2],
    direction: &[Expr; 2],
    orientation_sign: i8,
) -> ArcTangentExprs {
    let radius_vector = [
        arc_endpoint[0].clone() - center[0].clone(),
        arc_endpoint[1].clone() - center[1].clone(),
    ];
    let endpoint_delta = [
        contact_point[0].clone() - arc_endpoint[0].clone(),
        contact_point[1].clone() - arc_endpoint[1].clone(),
    ];
    let orientation = cross2(&radius_vector, direction);
    let orientation = if orientation_sign < 0 {
        Expr::zero() - orientation
    } else {
        orientation
    };

    ArcTangentExprs {
        arc_endpoint_radius: squared_norm2(&radius_vector) - radius.clone() * radius.clone(),
        radius,
        endpoint_incidence: endpoint_delta,
        radius_perpendicular: dot2(&radius_vector, direction),
        orientation,
    }
}

/// Build exact rows for second-order contact between an arc endpoint and a
/// retained cubic Bezier evaluated at a retained parameter.
///
/// First-order contact comes from [`arc_tangent_exprs`]. The additional row differentiates the retained
/// circle incidence equation `|B(t)-C|^2 - r^2 == 0` twice:
///
/// `B'(t).B'(t) + (B(t)-C).B''(t) == 0`.
///
/// At a regular cubic parameter this equation matches the second derivative of circle
/// incidence. It can also vanish at a stationary parameter. The strict first-order orientation row excludes
/// a stationary derivative.
pub(crate) fn arc_cubic_second_order_contact_exprs(
    center: &[Expr; 2],
    arc_endpoint: &[Expr; 2],
    radius: Expr,
    cubic_point: &[Expr; 2],
    cubic_tangent: &[Expr; 2],
    cubic_second_derivative: &[Expr; 2],
    orientation_sign: i8,
) -> ArcCubicSecondOrderContactExprs {
    let tangent = arc_tangent_exprs(
        center,
        arc_endpoint,
        radius,
        cubic_point,
        cubic_tangent,
        orientation_sign,
    );
    let contact_radius_vector = [
        cubic_point[0].clone() - center[0].clone(),
        cubic_point[1].clone() - center[1].clone(),
    ];
    let speed_squared = dot2(cubic_tangent, cubic_tangent);
    let radial_acceleration = dot2(&contact_radius_vector, cubic_second_derivative);

    ArcCubicSecondOrderContactExprs {
        tangent,
        second_order_contact: speed_squared + radial_acceleration,
    }
}

/// Test incidence of both selected endpoints on circles of strictly positive radius and require
/// their coordinates to agree. A zero determinant makes the radial vectors collinear. A positive
/// dot product selects equally directed radii and a negative one selects opposite directions.
pub(crate) fn arc_arc_tangent_exprs(
    first_center: &[Expr; 2],
    first_endpoint: &[Expr; 2],
    first_radius: Expr,
    second_center: &[Expr; 2],
    second_endpoint: &[Expr; 2],
    second_radius: Expr,
    branch_sign: i8,
) -> ArcArcTangentExprs {
    let first_radius_vector = [
        first_endpoint[0].clone() - first_center[0].clone(),
        first_endpoint[1].clone() - first_center[1].clone(),
    ];
    let second_radius_vector = [
        second_endpoint[0].clone() - second_center[0].clone(),
        second_endpoint[1].clone() - second_center[1].clone(),
    ];
    let endpoint_delta = [
        first_endpoint[0].clone() - second_endpoint[0].clone(),
        first_endpoint[1].clone() - second_endpoint[1].clone(),
    ];
    let radius_dot = dot2(&first_radius_vector, &second_radius_vector);
    let radius_branch = if branch_sign < 0 {
        Expr::zero() - radius_dot
    } else {
        radius_dot
    };

    ArcArcTangentExprs {
        endpoint_radius: [
            squared_norm2(&first_radius_vector) - first_radius.clone() * first_radius.clone(),
            squared_norm2(&second_radius_vector) - second_radius.clone() * second_radius.clone(),
        ],
        radii: [first_radius, second_radius],
        endpoint_incidence: endpoint_delta,
        radius_cross: cross2(&first_radius_vector, &second_radius_vector),
        radius_branch,
    }
}

/// Form the unnormalized scalar product used to test perpendicularity or a selected radius branch.
fn dot2(a: &[Expr; 2], b: &[Expr; 2]) -> Expr {
    a[0].clone() * b[0].clone() + a[1].clone() * b[1].clone()
}

/// Return the signed planar determinant in operand order.
fn cross2(a: &[Expr; 2], b: &[Expr; 2]) -> Expr {
    a[0].clone() * b[1].clone() - a[1].clone() * b[0].clone()
}

/// Return squared Euclidean length for the endpoint-on-circle equation.
fn squared_norm2(direction: &[Expr; 2]) -> Expr {
    direction[0].clone() * direction[0].clone() + direction[1].clone() * direction[1].clone()
}
