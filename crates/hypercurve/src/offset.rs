//! Native line/arc parallel primitives and exact offset options.
//!
//! Topology-producing offset and stroke operations belong to [`crate::CurveRegion2`].

use hyperreal::{Real, RealSign};

use crate::classify::{is_zero, real_sign};
use crate::segment::{CircularArc2, LineSeg2, Segment2};
use crate::{Classification, CurveContext, CurveError, CurveResult, Point2, UncertaintyReason};

/// Corner construction for an exact signed region offset.
///
/// The style applies to outward corner joins. Inward raw joins are allowed to
/// cross and are removed by the authoritative region regularization pass.
#[derive(Clone, Debug, PartialEq)]
pub enum OffsetCornerStyle2 {
    /// Follow the radius circle centered at the authored source vertex.
    Round,
    /// Connect the two exact parallel endpoints by a line segment.
    Bevel,
    /// Meet exact tangent supports when the dimensionless miter ratio does not
    /// exceed `limit`; otherwise fall back deterministically to [`Self::Bevel`].
    Miter {
        /// Largest permitted ratio of miter length to offset distance, including equality.
        limit: Real,
    },
}

/// Admit all round and bevel joins and nonnegative miter limits. A negative
/// limit is invalid and an unresolved sign preserves predicate uncertainty.
pub(crate) fn validate_offset_corner_style(
    style: &OffsetCornerStyle2,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    let OffsetCornerStyle2::Miter { limit } = style else {
        return Ok(Classification::Decided(()));
    };
    match real_sign(limit, policy) {
        Some(RealSign::Positive | RealSign::Zero) => Ok(Classification::Decided(())),
        Some(RealSign::Negative) => Err(CurveError::InvalidOffsetOptions),
        None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
}

/// Endpoint cap style for [`crate::CurveRegion2::stroke_path`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum OffsetCap {
    /// Connect left and right traces with circular arcs centered on endpoints.
    Round,
    /// Connect left and right traces directly at each endpoint.
    Butt,
    /// Extend each trace by one half-width along endpoint tangents before
    /// adding straight endpoint connectors.
    Square,
}

impl LineSeg2 {
    /// Returns the constant-distance segment on this segment's left side.
    ///
    /// The offset direction is the normalized left normal `(-dy, dx) / length`.
    /// A negative distance translates right. The result retains directed offset
    /// provenance for subsequent parallel operations. Refused endpoint, chord or
    /// history storage returns [`CurveError::StorageUnavailable`]. Normalization and segment
    /// construction can fail. A proved zero distance preserves the source
    /// endpoints and trim support once endpoint distinctness is known.
    /// Region operations handle joins and trimming.
    pub fn offset_left(&self, distance: Real) -> CurveResult<Self> {
        if is_zero(&distance, &CurveContext::STRICT) == Some(true) {
            if !self.endpoints_decided_distinct() {
                match crate::segment::points_equal(self.start(), self.end(), &CurveContext::STRICT)
                {
                    Some(true) => return Err(CurveError::ZeroLengthLine),
                    Some(false) => {}
                    None => {
                        // Normalization can still establish a nonzero displacement
                        // when the squared-distance predicate is inconclusive.
                        let (dx, dy) = self.delta();
                        unit_direction_for_delta(&dx, &dy)?;
                    }
                }
            }
            return self.zero_offset_after_distinct_endpoints();
        }
        let (dx, dy) = self.delta();
        let (unit_x, unit_y) = unit_direction_for_delta(&dx, &dy)?;
        let normal_x = -unit_y;
        let normal_y = unit_x;
        let offset_x = &normal_x * &distance;
        let offset_y = &normal_y * &distance;

        self.offset_between(
            Point2::try_new(
                self.start().x() + offset_x.clone(),
                self.start().y() + offset_y.clone(),
            )?,
            Point2::try_new(self.end().x() + offset_x, self.end().y() + offset_y)?,
            distance,
        )
    }
}

impl CircularArc2 {
    /// Ratio of the signed target radius to the source radius. Rotation direction
    /// determines the sign of the distance term; the caller classifies the ratio.
    pub(crate) fn left_offset_radius_scale(&self, distance: &Real) -> CurveResult<Real> {
        let radius = self.radius_squared().sqrt()?;
        if self.is_clockwise() {
            (&radius + distance) / radius
        } else {
            (&radius - distance) / radius
        }
        .map_err(Into::into)
    }

    /// Returns the constant-distance arc on this arc's left side.
    ///
    /// Counter-clockwise arcs have their left normal on the circle interior, so
    /// a positive offset decreases radius. Clockwise arcs have their left normal
    /// on the exterior, so a positive offset increases radius. A proved zero or
    /// negative radius scale returns [`crate::ExactCurveError::Blocked`] with
    /// reason [`UncertaintyReason::Unsupported`]. An undecided scale sign
    /// returns a blocker with reason [`UncertaintyReason::RealSign`].
    /// If storage for either scaled endpoint is refused, the offset
    /// is blocked with [`UncertaintyReason::StorageUnavailable`].
    /// At proved zero distance, a validated supporting circle
    /// retains the original sweep, parameter witnesses and endpoint handles.
    ///
    /// ```
    /// use hypercurve::{CircularArc2, CurveFamily2, CurveOperation2, ExactCurveError,
    ///                 Point2, Real, UncertaintyReason};
    ///
    /// let point = |x: i32, y: i32| Point2::new(x.into(), y.into());
    /// let arc = CircularArc2::from_bulge(point(0, 0), point(2, 0), Real::one())?;
    /// let outward = arc.offset_left((-1).into())?;
    /// assert_eq!(outward.start(), &point(-1, 0));
    /// assert_eq!(outward.end(), &point(3, 0));
    /// assert_eq!(outward.center(), arc.center());
    /// assert!(!outward.is_clockwise());
    ///
    /// for distance in [1, 2] {
    ///     let Err(ExactCurveError::Blocked(blocker)) = arc.offset_left(distance.into()) else {
    ///         panic!("expected a blocker for a nonpositive target radius");
    ///     };
    ///     assert_eq!(blocker.operation(), CurveOperation2::Offset);
    ///     assert_eq!(blocker.family(), Some(CurveFamily2::CircularArc));
    ///     assert_eq!(blocker.reason(), UncertaintyReason::Unsupported);
    /// }
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    pub fn offset_left(&self, distance: Real) -> crate::ExactCurveResult<Self> {
        self.offset_left_with_policy(distance, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Offset,
                    crate::CurveFamily2::CircularArc,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Offset,
                    crate::CurveFamily2::CircularArc,
                    value,
                )
            })
    }

    /// [`Self::offset_left`] under an explicit predicate policy.
    pub(crate) fn offset_left_with_policy(
        &self,
        distance: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        if is_zero(&distance, &CurveContext::STRICT) == Some(true) {
            return crate::ExactCurveError::classify_result(self.validate_circle_support(
                crate::CurveOperation2::Offset,
                crate::CurveFamily2::CircularArc,
                policy,
            ))
            .map(|support| support.map(|()| self.clone()));
        }
        let radius_scale = self.left_offset_radius_scale(&distance)?;

        match real_sign(&radius_scale, policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero | RealSign::Negative) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }

        let offset = Self::try_from_center_with_bulge(
            scale_from_center(self.start(), self.center(), &radius_scale)?,
            scale_from_center(self.end(), self.center(), &radius_scale)?,
            self.center().clone(),
            self.is_clockwise(),
            self.bulge(),
        )?;
        Ok(Classification::Decided(offset))
    }
}

impl Segment2 {
    /// Returns this segment's left-side primitive offset.
    ///
    /// A line uses the directed normal translation. An arc uses a concentric
    /// circle when its radius scale is positive. Collapse or reversal returns
    /// an unsupported blocker, and an undecided scale sign blocks the predicate.
    /// Refusal of endpoint storage blocks the offset for either primitive.
    pub fn offset_left(&self, distance: Real) -> crate::ExactCurveResult<Self> {
        self.offset_left_with_policy(distance, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(crate::CurveOperation2::Offset, cause)
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Offset, value)
            })
    }

    /// [`Self::offset_left`] under an explicit predicate policy.
    pub(crate) fn offset_left_with_policy(
        &self,
        distance: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        match self {
            Self::Line(line) => line
                .offset_left(distance)
                .map(Self::Line)
                .map(Classification::Decided),
            Self::Arc(arc) => arc
                .offset_left_with_policy(distance, policy)
                .map(|arc| arc.map(Segment2::Arc)),
        }
    }
}

/// Map the displacement from the fixed center to `scale` times that displacement.
/// Propagate refusal of the Cartesian result before constructing the arc.
fn scale_from_center(point: &Point2, center: &Point2, scale: &Real) -> CurveResult<Point2> {
    let radius = point.delta_from(center);
    Point2::try_new(
        center.x() + (&radius.0 * scale),
        center.y() + (&radius.1 * scale),
    )
}

/// Normalize a nonzero Cartesian displacement. Strict sign proofs can select an
/// axis or diagonal direction before the general squared-length construction.
/// Failure to prove a specialization falls through to [`Real::normalize2`].
/// This propagates scalar failures, including division by a proved zero
/// length. Exact radical components may defer graph storage until evaluation.
pub(crate) fn unit_direction_for_delta(dx: &Real, dy: &Real) -> CurveResult<(Real, Real)> {
    let policy = CurveContext::STRICT;
    let dx_sign = real_sign(dx, &policy);
    let dy_sign = real_sign(dy, &policy);
    // An axis-aligned delta's unit direction is its sign alone. Dividing a
    // radical coordinate by the square root of its own square would leave an
    // unsimplified expression equal to one that later identities cannot use.
    match (dx_sign, dy_sign) {
        (Some(RealSign::Zero), Some(sign @ (RealSign::Positive | RealSign::Negative)))
        | (Some(sign @ (RealSign::Positive | RealSign::Negative)), Some(RealSign::Zero)) => {
            let unit = if sign == RealSign::Positive {
                Real::one()
            } else {
                -Real::one()
            };
            return Ok(if dx_sign == Some(RealSign::Zero) {
                (Real::zero(), unit)
            } else {
                (unit, Real::zero())
            });
        }
        _ => {}
    }
    if is_zero(&(dx * dx - dy * dy), &policy) == Some(true)
        && matches!(dx_sign, Some(RealSign::Positive | RealSign::Negative))
        && matches!(dy_sign, Some(RealSign::Positive | RealSign::Negative))
    {
        let diagonal = (Real::from(2_i8).sqrt()? / Real::from(2_i8))?;
        let signed = |sign| match sign {
            Some(RealSign::Negative) => -diagonal.clone(),
            Some(RealSign::Positive) => diagonal.clone(),
            _ => unreachable!("nonzero diagonal component signs were certified"),
        };
        return Ok((signed(dx_sign), signed(dy_sign)));
    }
    Ok(Real::normalize2(dx, dy)?)
}

/// Intersect the infinite supporting lines. A zero determinant gives no unique
/// point, including coincident supports. An unresolved determinant preserves
/// uncertainty; the resulting parameters need not be inside either segment.
pub(crate) fn line_support_intersection(
    previous: &LineSeg2,
    next: &LineSeg2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Point2>>> {
    let (rx, ry) = previous.delta();
    let (sx, sy) = next.delta();
    let denominator = cross(&rx, &ry, &sx, &sy);

    match real_sign(&denominator, policy) {
        Some(RealSign::Zero) => Ok(Classification::Decided(None)),
        Some(RealSign::Positive | RealSign::Negative) => {
            let qmp = next.start().delta_from(previous.start());
            let numerator = cross(&qmp.0, &qmp.1, &sx, &sy);
            let t = numerator * denominator.inverse_ref_assuming_nonzero()?;
            Ok(Classification::Decided(Some(previous.point_at(t)?)))
        }
        None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
}

/// Signed determinant of two planar displacements.
fn cross(ax: &Real, ay: &Real, bx: &Real, by: &Real) -> Real {
    (ax * by) - (ay * bx)
}

/// The left offset grows the clockwise radius and shrinks the
/// counterclockwise radius. Each endpoint needs independent storage
/// through both the direct and segment entry points.
#[test]
fn arc_offset_endpoint_storage() {
    use crate::test_support::{assert_storage_blocker, point};
    use crate::{CurveFamily2, CurveOperation2, ExactCurveError};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for clockwise in [false, true] {
            let arc =
                CircularArc2::try_from_center(point(5, 4), point(1, 4), point(3, 4), clockwise)
                    .unwrap();
            let segment = Segment2::Arc(arc.clone());
            let offset = || {
                crate::evaluate_under(policy.predicate_policy(), || arc.offset_left(Real::one()))
                    .certified()
                    .unwrap()
            };
            let wrapped = || {
                crate::evaluate_under(policy.predicate_policy(), || {
                    segment.offset_left(Real::one())
                })
                .certified()
                .unwrap()
            };
            for skip in 0..2 {
                assert_eq!(
                    Point2::refuse_storage(skip, offset).unwrap_err(),
                    ExactCurveError::blocked(
                        CurveOperation2::Offset,
                        CurveFamily2::CircularArc,
                        UncertaintyReason::StorageUnavailable
                    )
                );
                assert_storage_blocker(
                    Point2::refuse_storage(skip, wrapped),
                    CurveOperation2::Offset,
                );
                let radius = if clockwise { 3 } else { 1 };
                let result = offset().unwrap();
                assert_eq!(result.start(), &point(3 + radius, 4));
                assert_eq!(result.end(), &point(3 - radius, 4));
                assert_eq!(result.center(), arc.center());
                assert_eq!(result.is_clockwise(), clockwise);
                assert_eq!(wrapped().unwrap(), Segment2::Arc(result));
            }
        }
    }
}
