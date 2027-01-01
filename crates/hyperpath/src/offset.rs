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
use hyperreal::{Problem, Real};

use crate::arc::{ArcDirection, CircularArc, CircularArcError, ExplicitCircularArc};
use crate::bezier::{BezierParameter, CubicBezier, HigherOrderBezier, QuadraticBezier};
use crate::segment::{Axis, LinePathSegment};
use crate::tangent::tangent_norm_squared;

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
    /// The segment changes in both coordinates, even if the distance is zero.
    NotAxisAligned,
    /// A positive offset requires a normal, but both endpoint coordinates tie.
    DegenerateSegment,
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
    /// Computing the ratio of the positive radii failed.
    EndpointScaleFailed(
        /// Scalar error from dividing the new radius by the source radius.
        Problem,
    ),
    /// The resulting arc failed ordinary arc construction validation.
    InvalidArc(
        /// Validation failure reported by the reconstructed arc.
        CircularArcError,
    ),
    /// The distance, remaining radius or source endpoint evidence lacks a certificate.
    PredicateUnresolved,
}

impl std::fmt::Display for ArcOffsetError {
    /// Identify the failed distance, radial construction or certification step.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NegativeDistance => f.write_str("the arc offset distance is negative"),
            Self::RadiusWouldCollapse => f.write_str("the remaining radius would be nonpositive"),
            Self::EndpointScaleFailed(source) => write!(f, "cannot scale arc endpoints: {source}"),
            Self::InvalidArc(source) => write!(f, "cannot construct the offset arc: {source}"),
            Self::PredicateUnresolved => f.write_str("the arc offset lacks a required certificate"),
        }
    }
}

impl std::error::Error for ArcOffsetError {
    /// Expose the original division or construction error when available.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::EndpointScaleFailed(source) => Some(source),
            Self::InvalidArc(source) => Some(source),
            Self::NegativeDistance | Self::RadiusWouldCollapse | Self::PredicateUnresolved => None,
        }
    }
}

/// Exact differential data and the result of displacing one Bézier point.
///
/// Zero distance returns the source point even at a stationary parameter.
/// Otherwise both policies require proof of a nonzero tangent. If its squared
/// speed is unresolved, a single nonzero component suffices. Normalizing
/// after dividing by its magnitude gives a squared norm of at least one.
///
/// Inspect [`Self::offset_point`] before consuming displaced coordinates.
/// The original differential remains available if scalar arithmetic fails.
/// Precision limits on sign tests do not bound expression size, total work
/// or allocation. A single sample establishes no joins or global topology.
///
/// ```
/// use hyperlimit::{Point2, PredicatePolicy};
/// use hyperpath::{BezierParameter, OffsetSide, QuadraticBezier, offset_quadratic_bezier_sample};
///
/// let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
/// let curve = QuadraticBezier::new(p(0, 0), p(3, 4), p(6, 8));
/// let sample = offset_quadratic_bezier_sample(
///     &curve, BezierParameter::new(1, 2).unwrap(), 5.into(),
///     OffsetSide::Left, PredicatePolicy::STRICT,
/// ).unwrap();
/// assert_eq!(sample.normal, p(-8, 6));
/// assert_eq!(sample.offset_point?, p(-1, 7));
/// # Ok::<(), hyperreal::Problem>(())
/// ```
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
    /// The exact displaced point or the scalar error from rescaling,
    /// taking a square root or dividing by the speed. Zero distance
    /// bypasses all three operations.
    pub offset_point: Result<Point2, Problem>,
}

/// Errors while constructing exact Bezier offset sample candidates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BezierOffsetError {
    /// The distance has certified negative sign.
    NegativeDistance,
    /// A positive offset needs a direction but the derivative is certified zero.
    DegenerateTangent,
    /// The distance sign or regularity of the required tangent remains undecided.
    PredicateUnresolved,
}

/// Offset a certified axis-aligned line segment by an exact distance.
///
/// Zero distance retains an axis-aligned source, including a point segment.
/// For positive distance, the certified endpoint orders select the normal.
/// A tie on both axes returns [`LineOffsetError::DegenerateSegment`].
/// The translated segment must independently pass bounds construction.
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
    let [x, y] = segment.facts().endpoint_order;
    let direction = match axis {
        Axis::X => x,
        Axis::Y => y,
    };
    let (dx, dy) = normal_delta(axis, direction, side, distance.clone())?;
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
/// Certified zero distance preserves the original arc and its cached facts.
pub fn offset_cardinal_arc(
    arc: &CircularArc,
    distance: Real,
    side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<ArcOffsetCandidate, ArcOffsetError> {
    let policy = policy.certified_only();
    let radius = offset_radius(arc.radius(), arc.direction(), &distance, side, policy)?;
    let offset_arc = if let Some(radius) = radius {
        CircularArc::cardinal(
            arc.center().clone(),
            radius,
            arc.start_cardinal(),
            arc.end_cardinal(),
            arc.direction(),
            policy,
        )
        .map_err(ArcOffsetError::InvalidArc)?
    } else {
        arc.clone()
    };
    Ok(ArcOffsetCandidate {
        side,
        distance,
        arc: offset_arc,
    })
}

/// Offset an explicit circular arc by an exact distance.
///
/// Certified zero distance preserves the source and its admission receipts.
/// For positive distance the center and angular directions stay fixed. Endpoint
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
    let offset_arc = if let Some(radius) = radius {
        let scale =
            (radius.clone() / arc.radius().clone()).map_err(ArcOffsetError::EndpointScaleFailed)?;
        let start = scaled_radial_point(arc.center(), arc.start(), &scale);
        let end = scaled_radial_point(arc.center(), arc.end(), &scale);
        ExplicitCircularArc::new(
            arc.center().clone(),
            radius,
            start,
            end,
            arc.direction(),
            policy,
        )
        .map_err(ArcOffsetError::InvalidArc)?
    } else {
        arc.clone()
    };
    Ok(ExplicitArcOffsetCandidate {
        side,
        distance,
        arc: offset_arc,
    })
}

/// Build an exact local offset sample for a quadratic Bezier.
///
/// The validated parameter selects a point and derivative on the source span.
/// A negative distance, stationary tangent at positive distance or missing
/// proof returns [`BezierOffsetError`]. Check [`BezierOffsetSampleCandidate::offset_point`]
/// separately for the displaced point or a scalar failure.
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
/// A negative distance, stationary tangent at positive distance or missing
/// proof returns [`BezierOffsetError`]. Check [`BezierOffsetSampleCandidate::offset_point`]
/// separately for the displaced point or a scalar failure.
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
/// A negative distance, stationary tangent at positive distance or missing
/// proof returns [`BezierOffsetError`]. Check [`BezierOffsetSampleCandidate::offset_point`]
/// separately for the displaced point or a scalar failure.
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
/// Return `Ok(None)` only for certified zero distance. A nonzero step
/// supplies a new radius or fails before any endpoint is displaced.
fn offset_radius(
    radius: &Real,
    direction: ArcDirection,
    distance: &Real,
    side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<Option<Real>, ArcOffsetError> {
    match classify_real_sign(distance, policy).value() {
        Some(Sign::Negative) => return Err(ArcOffsetError::NegativeDistance),
        Some(Sign::Zero) => return Ok(None),
        Some(Sign::Positive) => {}
        None => return Err(ArcOffsetError::PredicateUnresolved),
    }
    if matches!(
        (direction, side),
        (ArcDirection::Ccw, OffsetSide::Right) | (ArcDirection::Cw, OffsetSide::Left)
    ) {
        return Ok(Some(radius + distance));
    }
    let remaining = radius - distance;
    match compare_reals(&remaining, &Real::zero(), policy).value() {
        Some(Ordering::Greater) => Ok(Some(remaining)),
        Some(Ordering::Equal | Ordering::Less) => Err(ArcOffsetError::RadiusWouldCollapse),
        None => Err(ArcOffsetError::PredicateUnresolved),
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
    let speed_squared = tangent_norm_squared(&tangent);
    let normal = bezier_normal(&tangent, side);
    let offset_distance_squared = distance.clone() * distance.clone();
    let offset_point = if identity {
        Ok(point.clone())
    } else {
        match compare_reals(&speed_squared, &Real::zero(), policy).value() {
            // A warm norm proof can succeed after component refinement.
            // Keep the exact axial displacement instead of rebuilding a
            // symbolic quotient of equal magnitudes.
            Some(Ordering::Greater)
                if speed_squared.exact_rational_ref().is_none()
                    && (normal.x.definitely_zero() || normal.y.definitely_zero())
                    && let Ok((component, sign)) = normal_component(&normal, policy) =>
            {
                rescaled_offset(&point, &normal, &distance, component, sign)
            }
            Some(Ordering::Greater) => speed_squared
                .clone()
                .sqrt()
                .and_then(|speed| distance.clone() / speed)
                .map(|scale| scaled_displacement(&point, &normal, scale)),
            Some(Ordering::Equal) => return Err(BezierOffsetError::DegenerateTangent),
            Some(Ordering::Less) => return Err(BezierOffsetError::PredicateUnresolved),
            None => {
                let (component, sign) = normal_component(&normal, policy)?;
                rescaled_offset(&point, &normal, &distance, component, sign)
            }
        }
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

/// For an undecided or symbolic axial norm, seek a nonzero component in
/// coordinate order. Only two certified zeros prove a stationary sample.
fn normal_component(
    normal: &Point2,
    policy: PredicatePolicy,
) -> Result<(Axis, Sign), BezierOffsetError> {
    let mut error = BezierOffsetError::DegenerateTangent;
    for (axis, value) in [(Axis::X, &normal.x), (Axis::Y, &normal.y)] {
        match classify_real_sign(value, policy).value() {
            Some(sign @ (Sign::Positive | Sign::Negative)) => return Ok((axis, sign)),
            Some(Sign::Zero) => {}
            None => error = BezierOffsetError::PredicateUnresolved,
        }
    }
    Err(error)
}

/// Divide the normal by the absolute value of a certified nonzero component.
/// One coordinate becomes ±1, so the rescaled squared length is at least one.
/// The positive divisor preserves the selected side. Propagate scalar failures.
fn rescaled_offset(
    point: &Point2,
    normal: &Point2,
    distance: &Real,
    component: Axis,
    sign: Sign,
) -> Result<Point2, Problem> {
    let (pivot, other) = match component {
        Axis::X => (&normal.x, &normal.y),
        Axis::Y => (&normal.y, &normal.x),
    };
    let (unit, magnitude) = if sign == Sign::Negative {
        (-Real::one(), -pivot.clone())
    } else {
        (Real::one(), pivot.clone())
    };
    let direction = |ratio| match component {
        Axis::X => Point2::new(unit, ratio),
        Axis::Y => Point2::new(ratio, unit),
    };
    if other.definitely_zero() {
        return Ok(scaled_displacement(
            point,
            &direction(Real::zero()),
            distance.clone(),
        ));
    }
    let direction = direction((other / magnitude)?);
    let length = Real::hypot2(&direction.x, &direction.y)?;
    Ok(scaled_displacement(point, &direction, (distance / length)?))
}

/// Add the scaled normal to the source coordinates without normalizing it again.
fn scaled_displacement(point: &Point2, normal: &Point2, scale: Real) -> Point2 {
    Point2::new(
        point.x.clone() + normal.x.clone() * scale.clone(),
        point.y.clone() + normal.y.clone() * scale,
    )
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

/// Rotate the certified traversal by a quarter turn and scale by the
/// positive distance. A point has no distinguished side.
fn normal_delta(
    axis: Axis,
    direction: Ordering,
    side: OffsetSide,
    distance: Real,
) -> Result<(Real, Real), LineOffsetError> {
    let zero = Real::zero();
    Ok(match (axis, direction, side) {
        (Axis::X, Ordering::Less, OffsetSide::Left)
        | (Axis::X, Ordering::Greater, OffsetSide::Right) => (zero, distance),
        (Axis::X, Ordering::Less, OffsetSide::Right)
        | (Axis::X, Ordering::Greater, OffsetSide::Left) => (zero, -distance),
        (Axis::Y, Ordering::Less, OffsetSide::Left)
        | (Axis::Y, Ordering::Greater, OffsetSide::Right) => (-distance, zero),
        (Axis::Y, Ordering::Less, OffsetSide::Right)
        | (Axis::Y, Ordering::Greater, OffsetSide::Left) => (distance, zero),
        (_, Ordering::Equal, _) => return Err(LineOffsetError::DegenerateSegment),
    })
}
