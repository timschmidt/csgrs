//! Exact offset candidates for path planning.
//!
//! Offsetting is a candidate-generation stage in contour-parallel CAM and PCB
//! clearance planning. Lines translate along the chosen normal. Circular arcs
//! retain their center and change radius. Bézier samples retain differential
//! facts at one parameter. Contour joins, intersections and topology require
//! subsequent operations. Each local offset requires a certified nonnegative
//! distance under either policy.

use std::cmp::Ordering;

use hyperlimit::{Point2, PredicatePolicy, Sign, classify_real_sign, compare_reals};
use hyperreal::Real;

use crate::arc::{ArcDirection, CircularArc, CircularArcError, ExplicitCircularArc};
use crate::bezier::{BezierParameter, CubicBezier, HigherOrderBezier, QuadraticBezier};
use crate::segment::{Axis, LinePathSegment};

/// Side of a directed path segment to offset toward.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum OffsetSide {
    /// Offset to the left of the directed segment.
    Left,
    /// Offset to the right of the directed segment.
    Right,
}

/// One exact line-offset candidate.
#[derive(Clone, Debug, PartialEq)]
pub struct LineOffsetCandidate {
    /// Side used to construct this candidate.
    pub side: OffsetSide,
    /// Exact offset distance.
    pub distance: Real,
    /// Offset segment.
    pub segment: LinePathSegment,
}

/// Errors while constructing an exact offset candidate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineOffsetError {
    /// The source segment was not certified axis-aligned.
    NotAxisAligned,
    /// The source segment direction could not be certified.
    UnknownDirection,
    /// The distance has certified negative sign.
    NegativeDistance,
    /// The distance sign or the reconstructed segment could not be decided.
    PredicateUnresolved,
}

/// One exact circular-arc offset candidate.
#[derive(Clone, Debug, PartialEq)]
pub struct ArcOffsetCandidate {
    /// Side used to construct this candidate.
    pub side: OffsetSide,
    /// Exact offset distance.
    pub distance: Real,
    /// Offset cardinal arc.
    pub arc: CircularArc,
}

/// One exact explicit circular-arc offset candidate.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplicitArcOffsetCandidate {
    /// Side used to construct this candidate.
    pub side: OffsetSide,
    /// Exact offset distance.
    pub distance: Real,
    /// Offset explicit arc.
    pub arc: ExplicitCircularArc,
}

/// Errors while constructing an exact arc offset candidate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ArcOffsetError {
    /// The distance has certified negative sign.
    NegativeDistance,
    /// Inward offset would make the radius zero or negative.
    RadiusWouldCollapse,
    /// Exact endpoint radial scaling failed.
    EndpointScaleFailed,
    /// The resulting arc failed ordinary arc construction validation.
    InvalidArc(
        /// Validation failure reported by the reconstructed arc.
        CircularArcError,
    ),
    /// The distance, remaining radius or source endpoint evidence lacks a certificate.
    PredicateUnresolved,
}

/// One exact Bezier offset sample candidate.
///
/// Polynomial Bezier offsets are generally not polynomial Beziers. Following
/// Yap's exact-computation boundary and the staged offset approaches discussed
/// by Tiller-Hanson, Levien, and Blend2D/Yzerman, this candidate records the
/// exact local offset facts without pretending they form a completed offset
/// curve. Arrangement and fitting code can consume the retained point,
/// hodograph, normal, and speed facts; when `hyperreal` can exactly represent
/// the unit-normal division, `offset_point` is populated as an exact witness.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierOffsetSampleCandidate {
    /// Side used to construct this local candidate.
    pub side: OffsetSide,
    /// Exact source parameter.
    pub parameter: BezierParameter,
    /// Exact offset distance.
    pub distance: Real,
    /// Exact source point.
    pub point: Point2,
    /// Exact hodograph at the source point.
    pub tangent: Point2,
    /// Exact side normal. This vector is not unit-normalized.
    pub normal: Point2,
    /// Exact squared speed, equal to `tangent . tangent`.
    pub speed_squared: Real,
    /// Exact squared offset distance.
    pub offset_distance_squared: Real,
    /// The source point at certified zero distance, or the displaced point when normalization succeeds.
    pub offset_point: Option<Point2>,
}

/// Errors while constructing exact Bezier offset sample candidates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BezierOffsetError {
    /// The distance has certified negative sign.
    NegativeDistance,
    /// A certified comparison found nonpositive squared speed at a non-identity sample.
    DegenerateTangent,
    /// The distance sign or the sign of the squared speed was undecided.
    PredicateUnresolved,
}

/// Offset a certified axis-aligned line segment by an exact distance.
///
/// Zero distance retains an axis-aligned source, including a point segment.
/// Positive distance requires an ordered direction to select the normal.
/// Winding, gouge and clearance predicates are separate contour-level checks.
pub fn offset_axis_aligned_segment(
    segment: &LinePathSegment,
    distance: Real,
    side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<LineOffsetCandidate, LineOffsetError> {
    let policy = policy.certified_only();
    let identity = match classify_real_sign(&distance, policy).value() {
        Some(Sign::Negative) => return Err(LineOffsetError::NegativeDistance),
        Some(Sign::Zero) => true,
        Some(Sign::Positive) => false,
        None => return Err(LineOffsetError::PredicateUnresolved),
    };
    let axis = segment
        .facts()
        .axis_aligned
        .ok_or(LineOffsetError::NotAxisAligned)?;
    if identity {
        return Ok(LineOffsetCandidate {
            side,
            distance,
            segment: segment.clone(),
        });
    }
    let direction = segment_direction(segment, axis, policy)?;
    let (dx, dy) = normal_delta(axis, direction, side, distance.clone());
    let start = Point2::new(
        segment.start().x.clone() + dx.clone(),
        segment.start().y.clone() + dy.clone(),
    );
    let end = Point2::new(segment.end().x.clone() + dx, segment.end().y.clone() + dy);
    Ok(LineOffsetCandidate {
        side,
        distance,
        segment: LinePathSegment::new(start, end, policy)
            .map_err(|_| LineOffsetError::PredicateUnresolved)?,
    })
}

/// Offset a cardinal circular arc by an exact distance.
///
/// Left follows the tangent rotated counter-clockwise by a quarter turn.
/// This decreases the radius on counter-clockwise arcs and increases it on
/// clockwise arcs. Inward offsets require a positive remaining radius.
/// The returned arc retains its center, traversal and cardinal directions.
pub fn offset_cardinal_arc(
    arc: &CircularArc,
    distance: Real,
    side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<ArcOffsetCandidate, ArcOffsetError> {
    let policy = policy.certified_only();
    let radius = offset_radius(arc.radius(), arc.direction(), &distance, side, policy)?;
    let offset_arc = CircularArc::cardinal(
        arc.center().clone(),
        radius,
        arc.start_cardinal(),
        arc.end_cardinal(),
        arc.direction(),
        policy,
    )
    .map_err(ArcOffsetError::InvalidArc)?;
    Ok(ArcOffsetCandidate {
        side,
        distance,
        arc: offset_arc,
    })
}

/// Offset an explicit circular arc by an exact distance.
///
/// The new arc keeps the same center and angular endpoint directions. Endpoint
/// coordinates are rebuilt by scaling each retained radial vector by
/// `new_radius / old_radius`, then the explicit arc constructor replays the
/// circle equation under the supplied policy. The side convention and
/// inward radius guard match [`offset_cardinal_arc`]. Source endpoints and
/// the reconstructed arc both require certified incidence and chord decisions.
pub fn offset_explicit_arc(
    arc: &ExplicitCircularArc,
    distance: Real,
    side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<ExplicitArcOffsetCandidate, ArcOffsetError> {
    let policy = policy.certified_only();
    let radius = offset_radius(arc.radius(), arc.direction(), &distance, side, policy)?;
    if !arc.facts().has_certified_endpoints() {
        return Err(ArcOffsetError::PredicateUnresolved);
    }
    let scale =
        (radius.clone() / arc.radius().clone()).map_err(|_| ArcOffsetError::EndpointScaleFailed)?;
    let start = scaled_radial_point(arc.center(), arc.start(), &scale);
    let end = scaled_radial_point(arc.center(), arc.end(), &scale);
    let offset_arc = ExplicitCircularArc::new(
        arc.center().clone(),
        radius,
        start,
        end,
        arc.direction(),
        policy,
    )
    .map_err(ArcOffsetError::InvalidArc)?;
    Ok(ExplicitArcOffsetCandidate {
        side,
        distance,
        arc: offset_arc,
    })
}

/// Build an exact local offset sample for a quadratic Bezier.
///
/// The validated parameter selects a point and derivative on the source span.
/// A positive distance requires certified positive speed. Inspect
/// [`BezierOffsetSampleCandidate::offset_point`] for the normalized witness.
pub fn offset_quadratic_bezier_sample(
    curve: &QuadraticBezier,
    parameter: BezierParameter,
    distance: Real,
    side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<BezierOffsetSampleCandidate, BezierOffsetError> {
    let point = curve.eval(parameter);
    let tangent = curve.derivative(parameter);
    bezier_offset_sample_from_parts(point, tangent, parameter, distance, side, policy)
}

/// Build an exact local offset sample for a cubic Bezier.
///
/// The validated parameter selects a point and derivative on the source span.
/// A positive distance requires certified positive speed. Inspect
/// [`BezierOffsetSampleCandidate::offset_point`] for the normalized witness.
pub fn offset_cubic_bezier_sample(
    curve: &CubicBezier,
    parameter: BezierParameter,
    distance: Real,
    side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<BezierOffsetSampleCandidate, BezierOffsetError> {
    let point = curve.eval(parameter);
    let tangent = curve.derivative(parameter);
    bezier_offset_sample_from_parts(point, tangent, parameter, distance, side, policy)
}

/// Build an exact local offset sample for a quartic or quintic Bezier.
///
/// The validated parameter selects a point and derivative on the source span.
/// A positive distance requires certified positive speed. Inspect
/// [`BezierOffsetSampleCandidate::offset_point`] for the normalized witness.
pub fn offset_higher_order_bezier_sample(
    curve: &HigherOrderBezier,
    parameter: BezierParameter,
    distance: Real,
    side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<BezierOffsetSampleCandidate, BezierOffsetError> {
    let point = curve.eval(parameter);
    let tangent = curve.derivative(parameter);
    bezier_offset_sample_from_parts(point, tangent, parameter, distance, side, policy)
}

/// Compute the concentric radius selected by the oriented Euclidean normal.
/// Inward collapse and an undecided comparison have distinct outcomes.
fn offset_radius(
    radius: &Real,
    direction: ArcDirection,
    distance: &Real,
    side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<Real, ArcOffsetError> {
    match classify_real_sign(distance, policy).value() {
        Some(Sign::Negative) => return Err(ArcOffsetError::NegativeDistance),
        Some(Sign::Zero | Sign::Positive) => {}
        None => return Err(ArcOffsetError::PredicateUnresolved),
    }
    if matches!(
        (direction, side),
        (ArcDirection::Ccw, OffsetSide::Right) | (ArcDirection::Cw, OffsetSide::Left)
    ) {
        return Ok(radius + distance);
    }
    let remaining = radius - distance;
    match compare_reals(&remaining, &Real::zero(), policy).value() {
        Some(Ordering::Greater) => Ok(remaining),
        Some(Ordering::Equal | Ordering::Less) => Err(ArcOffsetError::RadiusWouldCollapse),
        None => Err(ArcOffsetError::PredicateUnresolved),
    }
}

/// Order the directed endpoints on the varying axis before choosing a normal.
fn segment_direction(
    segment: &LinePathSegment,
    axis: Axis,
    policy: PredicatePolicy,
) -> Result<Ordering, LineOffsetError> {
    let ordering = match axis {
        Axis::X => compare_reals(&segment.start().x, &segment.end().x, policy).value(),
        Axis::Y => compare_reals(&segment.start().y, &segment.end().y, policy).value(),
    };
    match ordering {
        Some(direction @ (Ordering::Less | Ordering::Greater)) => Ok(direction),
        Some(Ordering::Equal) | None => Err(LineOffsetError::UnknownDirection),
    }
}

/// Retain the differential and both squared magnitudes even when scalar
/// normalization cannot construct a point. Certified zero distance is an identity.
fn bezier_offset_sample_from_parts(
    point: Point2,
    tangent: Point2,
    parameter: BezierParameter,
    distance: Real,
    side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<BezierOffsetSampleCandidate, BezierOffsetError> {
    let policy = policy.certified_only();
    let identity = match classify_real_sign(&distance, policy).value() {
        Some(Sign::Negative) => return Err(BezierOffsetError::NegativeDistance),
        Some(Sign::Zero) => true,
        Some(Sign::Positive) => false,
        None => return Err(BezierOffsetError::PredicateUnresolved),
    };
    let speed_squared = Real::signed_product_sum(
        [true, true],
        [[&tangent.x, &tangent.x], [&tangent.y, &tangent.y]],
    );
    let normal = bezier_normal(&tangent, side);
    let offset_distance_squared = distance.clone() * distance.clone();
    let offset_point = if identity {
        Some(point.clone())
    } else {
        match compare_reals(&speed_squared, &Real::zero(), policy).value() {
            Some(Ordering::Greater) => {}
            Some(Ordering::Equal | Ordering::Less) => {
                return Err(BezierOffsetError::DegenerateTangent);
            }
            None => return Err(BezierOffsetError::PredicateUnresolved),
        }
        speed_squared
            .clone()
            .sqrt()
            .ok()
            .and_then(|speed| (distance.clone() / speed).ok())
            .map(|scale| {
                Point2::new(
                    point.x.clone() + normal.x.clone() * scale.clone(),
                    point.y.clone() + normal.y.clone() * scale,
                )
            })
    };
    Ok(BezierOffsetSampleCandidate {
        side,
        parameter,
        distance,
        point,
        tangent,
        normal,
        speed_squared,
        offset_distance_squared,
        offset_point,
    })
}

/// Rotate the tangent through a signed quarter turn, retaining its magnitude.
fn bezier_normal(tangent: &Point2, side: OffsetSide) -> Point2 {
    match side {
        OffsetSide::Left => Point2::new(-tangent.y.clone(), tangent.x.clone()),
        OffsetSide::Right => Point2::new(tangent.y.clone(), -tangent.x.clone()),
    }
}

/// Rebuild one explicit endpoint on its original ray from the center.
fn scaled_radial_point(center: &Point2, point: &Point2, scale: &Real) -> Point2 {
    Point2::new(
        center.x.clone() + (point.x.clone() - center.x.clone()) * scale.clone(),
        center.y.clone() + (point.y.clone() - center.y.clone()) * scale.clone(),
    )
}

/// Signed translation for a horizontal or vertical segment with ordered endpoints.
fn normal_delta(axis: Axis, direction: Ordering, side: OffsetSide, distance: Real) -> (Real, Real) {
    let zero = Real::zero();
    match (axis, direction, side) {
        (Axis::X, Ordering::Less, OffsetSide::Left)
        | (Axis::X, Ordering::Greater, OffsetSide::Right) => (zero, distance),
        (Axis::X, Ordering::Less, OffsetSide::Right)
        | (Axis::X, Ordering::Greater, OffsetSide::Left) => (zero, -distance),
        (Axis::Y, Ordering::Less, OffsetSide::Left)
        | (Axis::Y, Ordering::Greater, OffsetSide::Right) => (-distance, zero),
        (Axis::Y, Ordering::Less, OffsetSide::Right)
        | (Axis::Y, Ordering::Greater, OffsetSide::Left) => (distance, zero),
        (_, Ordering::Equal, _) => (zero, distance),
    }
}
