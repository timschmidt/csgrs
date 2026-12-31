//! Polynomial Bezier curve primitives.
//!
//! The stored controls define a polynomial for all real parameters. A
//! segment uses the unit interval. Evaluation can extrapolate without
//! admitting the extrapolated point to the segment. Direct arithmetic
//! does not enforce a total resource limit. Fallible predicate queries
//! preserve denials from the shared work scope.

use hyperreal::{Real, RealSign, ZeroKnowledge};

use crate::storage;
use std::cmp::Ordering;
use triomphe::Arc;

use crate::classify::{compare_reals, is_zero};
use crate::{
    Aabb2, Classification, CurveContext, CurveResult, LineSeg2, Point2, Similarity2,
    UncertaintyReason,
};

/// An endpoint of a parametric Bezier segment.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BezierEndpoint {
    /// The endpoint at parameter `t = 0`.
    Start,
    /// The endpoint at parameter `t = 1`.
    End,
}

/// Exact first-derivative information at a Bezier endpoint.
///
/// The vector is the polynomial derivative at the endpoint: `degree *
/// (P1 - P0)` at the start or `degree * (Pn - Pn-1)` at the end. When this
/// vector is structurally zero, callers that need a geometric tangent should
/// continue to higher derivatives before making topology decisions. This
/// mirrors the endpoint-derivative treatment in the Bernstein and de Casteljau curve model.
#[derive(Clone, Debug, PartialEq)]
pub struct EndpointTangent2 {
    /// Horizontal derivative in increasing parameter order.
    dx: Real,
    /// Vertical derivative in increasing parameter order.
    dy: Real,
    /// Evidence recorded at construction, independent of later scalar refinements.
    zero_status: ZeroKnowledge,
}

impl EndpointTangent2 {
    /// Retain both components and classify the vector at construction.
    /// Two stored rationals need only their signs, with no allocation.
    /// Symbolic inputs can allocate while forming the squared norm and
    /// may leave the zero status unknown. No scalar refinement is requested.
    pub fn new(dx: Real, dy: Real) -> Self {
        let zero_status = crate::facts::vector_zero_status(&dx, &dy);
        Self {
            dx,
            dy,
            zero_status,
        }
    }

    /// Returns the derivative x component.
    pub const fn dx(&self) -> &Real {
        &self.dx
    }

    /// Returns the derivative y component.
    pub const fn dy(&self) -> &Real {
        &self.dy
    }

    /// Return stored zero evidence. A proved nonzero component suffices
    /// even when the other component leaves the squared norm unresolved.
    pub const fn zero_status(&self) -> ZeroKnowledge {
        self.zero_status
    }

    /// Transfer the vector and its evidence to the arrangement's tangent ordering.
    pub(crate) fn into_components(self) -> (Real, Real, ZeroKnowledge) {
        (self.dx, self.dy, self.zero_status)
    }
}

/// A polynomial quadratic Bezier segment with three exact control points.
///
/// The controls have Bernstein order. Repeated points and lower-degree
/// images are valid. Promotion from a line can also retain its support
/// and construction evidence. Equality compares only the three points.
#[derive(Clone, Debug)]
pub struct QuadraticBezier2 {
    /// Value at zero.
    start: Point2,
    /// Middle Bernstein coefficient, generally off the curve.
    control: Point2,
    /// Value at one.
    end: Point2,
    /// Optional proof of an affine line parameterization, independent of point equality.
    exact_line_image: Option<Arc<ExactQuadraticLineImage2>>,
}

/// Evidence retained when an affine line is promoted or restricted.
#[derive(Clone, Debug)]
struct ExactQuadraticLineImage2 {
    /// Directed image with any supporting line and offset provenance.
    line: LineSeg2,
    /// Nonempty set of certified endpoint contacts when available.
    parallel_tangent_contacts: Option<Arc<[BezierParallelLineTangentContact2]>>,
}

/// Refuse one line-image owner in a consumer without exposing the private
/// proof record or depending on a target-specific allocation size.
#[cfg(test)]
pub(crate) fn refuse_line_image<T>(skip: usize, query: impl FnOnce() -> T) -> T {
    storage::interrupt_owner::<ExactQuadraticLineImage2, _>(skip, None, query)
}

impl ExactQuadraticLineImage2 {
    /// Store a directed segment and all supplied endpoint witnesses.
    /// A refused slice or line owner drops the unpublished evidence.
    fn share(
        line: LineSeg2,
        contacts: impl IntoIterator<
            Item = BezierParallelLineTangentContact2,
            IntoIter: ExactSizeIterator,
        >,
    ) -> CurveResult<Arc<Self>> {
        let parallel_tangent_contacts = BezierParallelLineTangentContact2::share(contacts)?;
        storage::share(Self {
            line,
            parallel_tangent_contacts,
        })
    }
}

/// Construction certificate for a promoted line tangent to one retained
/// analytic parallel at a represented endpoint.
///
/// Miter legs are built directly along an offset span's limiting tangent. The
/// compact certificate keeps that exact fact after the leg is promoted to a
/// quadratic line image, avoiding later attempts to rediscover a rearranged
/// radical equality from materialized endpoint coordinates.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierParallelLineTangentContact2 {
    /// Exact normal parallel whose limiting tangent supports the promoted line.
    parallel: crate::BezierParallel2,
    /// Contact parameter in the parallel's source chart.
    parameter: Real,
    /// Incident end in the current line traversal.
    line_endpoint: BezierEndpoint,
    /// Whether the incident fragment runs opposite the stored parallel.
    parallel_fragment_reversed: bool,
}

impl BezierParallelLineTangentContact2 {
    /// Share the ordered contacts of a chord or promoted line. Empty input
    /// needs no owner. A refused slice or interrupted work publishes no prefix.
    pub(crate) fn share(
        contacts: impl IntoIterator<Item = Self, IntoIter: ExactSizeIterator>,
    ) -> CurveResult<Option<Arc<[Self]>>> {
        let contacts = contacts.into_iter();
        if contacts.len() == 0 {
            return Ok(None);
        }
        storage::require_slots(storage::share_slice(contacts)).map(Some)
    }

    /// Record a caller-proved contact. No tangency predicate is rerun.
    pub(crate) fn new(
        parallel: crate::BezierParallel2,
        parameter: Real,
        line_endpoint: BezierEndpoint,
        parallel_fragment_reversed: bool,
    ) -> Self {
        Self {
            parallel,
            parameter,
            line_endpoint,
            parallel_fragment_reversed,
        }
    }

    /// Borrow the parallel used to prove tangency.
    pub(crate) const fn parallel(&self) -> &crate::BezierParallel2 {
        &self.parallel
    }

    /// Borrow the original contact parameter, unchanged by traversal reversal.
    pub(crate) const fn parameter(&self) -> &Real {
        &self.parameter
    }

    /// Identify the line end at which this contact can be consumed.
    pub(crate) const fn line_endpoint(&self) -> BezierEndpoint {
        self.line_endpoint
    }

    /// Read the traversal flag used to orient the parallel tangent.
    pub(crate) const fn parallel_fragment_reversed(&self) -> bool {
        self.parallel_fragment_reversed
    }

    /// Exchange line ends and reverse fragment traversal while keeping the same contact point.
    pub(crate) fn reversed(&self) -> Self {
        Self {
            parallel: self.parallel.clone(),
            parameter: self.parameter.clone(),
            line_endpoint: match self.line_endpoint {
                BezierEndpoint::Start => BezierEndpoint::End,
                BezierEndpoint::End => BezierEndpoint::Start,
            },
            parallel_fragment_reversed: !self.parallel_fragment_reversed,
        }
    }

    /// Map the parallel while preserving its parameter and both traversal choices. Propagate transform errors.
    pub(crate) fn transform_similarity(&self, transform: &Similarity2) -> CurveResult<Self> {
        Ok(Self {
            parallel: self.parallel.transform_similarity(transform)?,
            parameter: self.parameter.clone(),
            line_endpoint: self.line_endpoint,
            parallel_fragment_reversed: self.parallel_fragment_reversed,
        })
    }
}

impl QuadraticBezier2 {
    /// Constructs a quadratic Bezier segment.
    pub const fn new(start: Point2, control: Point2, end: Point2) -> Self {
        Self {
            start,
            control,
            end,
            exact_line_image: None,
        }
    }

    /// Elevate an affine segment to a quadratic with the same parameter.
    ///
    /// The control at index one is the exact midpoint. Retain the directed
    /// support and any offset history for later incidence, restriction and
    /// reversal. This does not validate an unchecked segment.
    ///
    /// A refused midpoint or line owner returns
    /// [`crate::CurveError::StorageUnavailable`]. A denied work scope
    /// blocks the midpoint. Clones share the endpoint allocations.
    ///
    /// ```
    /// use hypercurve::{LineSeg2, Point2, QuadraticBezier2};
    /// let p = Point2::from_values;
    /// let line = LineSeg2::try_new(p(-2, 0), p(4, 6))?;
    /// let curve = QuadraticBezier2::from_line_segment(line)?;
    /// assert_eq!(curve.control(), &p(1, 3));
    /// # Ok::<(), hypercurve::CurveError>(())
    /// ```
    pub fn from_line_segment(line: LineSeg2) -> CurveResult<Self> {
        Self::from_line_and_contacts(line, [])
    }

    /// Promote a line with caller-certified endpoint tangencies in traversal
    /// order. Empty input needs no contact owner. Propagate interrupted
    /// contact storage or a refused proof before publishing any controls.
    pub(crate) fn from_line_and_contacts(
        line: LineSeg2,
        contacts: impl IntoIterator<
            Item = BezierParallelLineTangentContact2,
            IntoIter: ExactSizeIterator,
        >,
    ) -> CurveResult<Self> {
        let half = (Real::one() / Real::from(2_i8)).expect("two is a nonzero exact denominator");
        let control = line.point_at(half)?;
        Ok(Self {
            start: line.start().clone(),
            control,
            end: line.end().clone(),
            exact_line_image: Some(ExactQuadraticLineImage2::share(line, contacts)?),
        })
    }

    /// Borrow a retained affine line, without attempting a new collinearity proof.
    pub(crate) fn retained_exact_line_image(&self) -> Option<&LineSeg2> {
        self.exact_line_image
            .as_deref()
            .map(|evidence| &evidence.line)
    }

    /// Replaces endpoint expressions after the caller has certified equal
    /// values. The affine parameterization and its retained proofs are unchanged.
    pub(crate) fn with_equal_line_endpoints(
        &self,
        start: Point2,
        end: Point2,
    ) -> CurveResult<Self> {
        let exact_line_image = self
            .exact_line_image
            .as_ref()
            .map(|evidence| {
                storage::share(ExactQuadraticLineImage2 {
                    line: evidence.line.fragment_between_with_certified_direction(
                        start.clone(),
                        end.clone(),
                        false,
                    )?,
                    parallel_tangent_contacts: evidence.parallel_tangent_contacts.clone(),
                })
            })
            .transpose()?;
        Ok(Self {
            start,
            control: self.control.clone(),
            end,
            exact_line_image,
        })
    }

    /// Copy the witnesses at the surviving end of a split or extended line.
    /// Preserve their order and do not allocate for an end without contacts.
    pub(crate) fn line_contacts_at(
        &self,
        endpoint: BezierEndpoint,
    ) -> CurveResult<Vec<BezierParallelLineTangentContact2>> {
        let contacts = self
            .retained_parallel_line_tangent_contacts()
            .iter()
            .filter(|contact| contact.line_endpoint() == endpoint);
        let count = contacts.clone().count();
        if count == 0 {
            return Ok(Vec::new());
        }
        let mut retained = storage::require_slots(storage::workspace(count))?;
        retained.extend(contacts.cloned());
        Ok(retained)
    }

    /// Build an affine child from subdivision controls and surviving contacts.
    /// The parameter scale directs the line support. A proved collapse has
    /// only point controls. For an unresolved orientation, keep the controls
    /// and test their chord without certifying directed contacts. Interrupted
    /// work or refused proof storage must propagate to the split.
    pub(crate) fn with_retained_line_fragment(
        &self,
        start: Point2,
        control: Point2,
        end: Point2,
        parameter_scale: &Real,
        parallel_tangent_contacts: Vec<BezierParallelLineTangentContact2>,
    ) -> CurveResult<Self> {
        let source = self.retained_exact_line_image();
        let direction = parameter_scale
            .immediate_sign()
            .or_else(|| parameter_scale.structural_facts().sign)
            .or_else(|| crate::classify::real_sign(parameter_scale, &CurveContext::STRICT));
        storage::require_slots(crate::policy::poll_work())?;
        let mut parallel_tangent_contacts = parallel_tangent_contacts;
        match direction {
            Some(RealSign::Negative) => {
                for contact in &mut parallel_tangent_contacts {
                    // The retained original endpoint stays at the same end of
                    // this child, but its traversal now opposes the source.
                    contact.parallel_fragment_reversed = !contact.parallel_fragment_reversed;
                }
            }
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero) => return Ok(Self::new(start, control, end)),
            // The exact curve is still constructible; an unproved orientation
            // cannot authorize an oriented tangent certificate.
            None => parallel_tangent_contacts.clear(),
        }
        let line = match (source, direction) {
            (Some(source), Some(sign @ (RealSign::Positive | RealSign::Negative))) => source
                .fragment_between_with_certified_direction(
                    start.clone(),
                    end.clone(),
                    sign == RealSign::Negative,
                ),
            _ => LineSeg2::try_new(start.clone(), end.clone()),
        };
        let line = match line {
            Ok(line) => line,
            Err(crate::CurveError::ZeroLengthLine) => return Ok(Self::new(start, control, end)),
            Err(cause) => return Err(cause),
        };
        Ok(Self {
            start,
            control,
            end,
            exact_line_image: Some(ExactQuadraticLineImage2::share(
                line,
                parallel_tangent_contacts,
            )?),
        })
    }

    /// Return the retained incidence records or an empty slice when none are available.
    pub(crate) fn retained_parallel_line_tangent_contacts(
        &self,
    ) -> &[BezierParallelLineTangentContact2] {
        self.shared_line_contacts()
            .map_or(&[], |contacts| &**contacts)
    }

    /// Borrow the immutable witness owner for a change of storage chart
    /// that preserves both line endpoints and traversal.
    pub(crate) fn shared_line_contacts(&self) -> Option<&Arc<[BezierParallelLineTangentContact2]>> {
        self.exact_line_image
            .as_ref()?
            .parallel_tangent_contacts
            .as_ref()
    }

    /// Reverse controls, directed support and endpoint incidences. A
    /// refused contact slice or line image leaves the source unchanged.
    pub(crate) fn reversed_with_retained_provenance(&self) -> CurveResult<Self> {
        let Some(evidence) = self.exact_line_image.as_deref() else {
            return Ok(Self::new(
                self.end.clone(),
                self.control.clone(),
                self.start.clone(),
            ));
        };
        let contacts = BezierParallelLineTangentContact2::share(
            self.retained_parallel_line_tangent_contacts()
                .iter()
                .map(BezierParallelLineTangentContact2::reversed),
        )?;
        // Reverse the retained image itself: rebuilding it from the swapped
        // endpoints would drop its exact support and offset provenance, and a
        // fragment cut at algebraic points would then test parallelism
        // against its own wide endpoints.
        Ok(Self {
            start: self.end.clone(),
            control: self.control.clone(),
            end: self.start.clone(),
            exact_line_image: Some(storage::share(ExactQuadraticLineImage2 {
                line: evidence.line.reversed(),
                parallel_tangent_contacts: contacts,
            })?),
        })
    }

    /// Map controls, support and all retained contacts through the same similarity.
    /// Failure to map the line or a parallel aborts the whole transformation.
    pub(crate) fn transform_similarity_with_retained_provenance(
        &self,
        transform: &Similarity2,
    ) -> CurveResult<Self> {
        let image = |point: &Point2| Point2::try_from(transform.transform_point_coordinates(point));
        let points = [
            image(&self.start)?,
            image(&self.control)?,
            image(&self.end)?,
        ];
        let Some(evidence) = self.exact_line_image.as_deref() else {
            return Ok(Self::new(
                points[0].clone(),
                points[1].clone(),
                points[2].clone(),
            ));
        };
        let contacts = storage::require_slots(storage::collect_exact(
            evidence
                .parallel_tangent_contacts
                .as_deref()
                .unwrap_or_default()
                .iter()
                .map(|contact| contact.transform_similarity(transform)),
        )?)?;
        // Map the retained line itself. Reconstructing it from the trimmed
        // endpoints discards the source support and its exact direction.
        let line = evidence
            .line
            .map_points_between(points[0].clone(), points[2].clone(), image)?;
        Ok(Self {
            start: points[0].clone(),
            control: points[1].clone(),
            end: points[2].clone(),
            exact_line_image: Some(ExactQuadraticLineImage2::share(line, contacts)?),
        })
    }

    /// Apply the supplied two matrix rows and translation to all controls.
    /// A singular map can collapse the image to a point. Keep any promoted
    /// line unless it provably collapses. A refused point, mapped support or
    /// line-image owner returns [`crate::CurveError::StorageUnavailable`]. Drop parallel
    /// tangency records because a general affine map changes normal distances.
    #[allow(clippy::too_many_arguments)]
    pub fn transform_affine(
        &self,
        m00: &Real,
        m01: &Real,
        m10: &Real,
        m11: &Real,
        tx: &Real,
        ty: &Real,
    ) -> CurveResult<Self> {
        let point = |point: &Point2| point.affine_image([m00, m01, m10, m11, tx, ty]);
        let start = point(&self.start)?;
        let control = point(&self.control)?;
        let end = point(&self.end)?;
        let exact_line_image = if let Some(evidence) = &self.exact_line_image {
            match evidence
                .line
                .map_points_between(start.clone(), end.clone(), point)
            {
                Ok(line) => Some(storage::share(ExactQuadraticLineImage2 {
                    line,
                    parallel_tangent_contacts: None,
                })?),
                Err(crate::CurveError::ZeroLengthLine) => None,
                Err(cause) => return Err(cause),
            }
        } else {
            None
        };
        Ok(Self {
            start,
            control,
            end,
            exact_line_image,
        })
    }

    /// Solve the quadratic Bernstein equation through `point` at `t`.
    ///
    /// The interpolation constraint must be interior to the segment.
    /// Endpoints do not determine the middle control. Exterior parameters
    /// are also excluded, although [`Self::point_at`] can extrapolate.
    /// A proved domain violation gives a boundary blocker. An unresolved
    /// order, unavailable nonzero denominator proof or denied work scope
    /// can block interpolation. Refusal to store the middle control
    /// gives a storage blocker. The returned curve stores the controls
    /// without retaining a separate interpolation constraint.
    ///
    /// ```
    /// use hypercurve::{Point2, QuadraticBezier2, Real};
    /// let p = Point2::from_values;
    /// let half = (Real::one() / Real::from(2))?;
    /// let curve = QuadraticBezier2::interpolate_point_at_parameter(
    ///     p(0, 0), half.clone(), p(1, 1), p(2, 0),
    /// )?;
    /// assert_eq!(curve.control(), &p(1, 2));
    /// assert!(curve.contains_point_at_parameter(&p(1, 1), half)?);
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    pub fn interpolate_point_at_parameter(
        start: Point2,
        t: Real,
        point: Point2,
        end: Point2,
    ) -> crate::ExactCurveResult<Self> {
        use crate::{CurveFamily2, CurveOperation2, ExactCurveError};
        let operation = CurveOperation2::Interpolation;
        let family = CurveFamily2::QuadraticBezier;
        let result = crate::policy::classify_with_work(|| {
            if let Some(reason) =
                quadratic_interpolation_parameter_blocker(&t, &crate::policy::principal_context())
            {
                return Classification::Uncertain(reason);
            }
            decided!(crate::policy::decided_after_work(()));
            match Self::solve_interior_control(start, t, point, end) {
                Err(crate::CurveError::Scalar(hyperreal::Problem::UnknownZero)) => {
                    Classification::Uncertain(UncertaintyReason::RealSign)
                }
                result => Classification::Decided(result),
            }
        });
        ExactCurveError::decided_for(operation, family, result)?
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))
    }

    /// Solve each coordinate for the single unknown control with divisor
    /// `2(1−t)t`. The caller establishes the interior parameter. Scalar
    /// division must still accept the denominator representation.
    fn solve_interior_control(
        start: Point2,
        t: Real,
        point: Point2,
        end: Point2,
    ) -> CurveResult<Self> {
        let one_minus_t = Real::one() - &t;
        let start_weight = &one_minus_t * &one_minus_t;
        let end_weight = &t * &t;
        let denominator = (Real::from(2_i8) * &one_minus_t) * &t;

        let point_x = point.x();
        let point_y = point.y();
        let control_x = (((point_x - &(start.x() * &start_weight)) - &(end.x() * &end_weight))
            / denominator.clone())?;
        let control_y =
            (((point_y - &(start.y() * &start_weight)) - &(end.y() * &end_weight)) / denominator)?;
        Ok(Self::new(
            start,
            Point2::try_new(control_x, control_y)?,
            end,
        ))
    }

    /// Solve `B(1/2) = (start + 2 control + end) / 4` using the exact
    /// constant parameter. This arithmetic constructor performs no
    /// parameter classification or independent replay. Propagate scalar
    /// errors, denied work and any refusal to store the middle control.
    pub fn interpolate_midpoint(start: Point2, midpoint: Point2, end: Point2) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            let half = (Real::one() / Real::from(2_i8))?;
            Self::solve_interior_control(start, half, midpoint, end)
        })
    }

    /// Returns the start point.
    pub const fn start(&self) -> &Point2 {
        &self.start
    }

    /// Returns the single interior control point.
    pub const fn control(&self) -> &Point2 {
        &self.control
    }

    /// Returns the end point.
    pub const fn end(&self) -> &Point2 {
        &self.end
    }

    /// Returns the control points in polynomial order.
    pub fn control_points(&self) -> [&Point2; 3] {
        [&self.start, &self.control, &self.end]
    }

    /// Evaluate at any real `t`, extrapolating outside `[0, 1]`.
    ///
    /// Exact-rational parameters use the quadratic polynomial in Horner form,
    /// reducing multiplication count without introducing an approximate
    /// adapter. Other parameters retain the affine de Casteljau expression
    /// graph used by downstream exact predicates.
    ///
    /// A refused result allocation returns [`crate::CurveError::StorageUnavailable`].
    /// A denied work scope blocks evaluation or publication. The scope
    /// does not bound every allocation in scalar arithmetic.
    pub fn point_at(&self, t: Real) -> CurveResult<Point2> {
        crate::policy::curve_result_with_work(|| Point2::try_from(self.coordinates_at(t)))
    }

    /// Evaluate in the original chart without allocating intermediate
    /// points. Only the caller decides whether to store the final pair.
    fn coordinates_at(&self, t: Real) -> [Real; 2] {
        if t.exact_rational_ref().is_none() {
            let [_, cut, _] = self.subdivision_coordinates(&t, &(Real::one() - &t));
            return cut;
        }

        let two = Real::from(2);
        let x_linear = (self.control.x() - self.start.x()) * &two;
        let x_quadratic = self.start.x() - self.control.x() * &two + self.end.x();
        let y_linear = (self.control.y() - self.start.y()) * &two;
        let y_quadratic = self.start.y() - self.control.y() * &two + self.end.y();
        [
            self.start.x() + (x_linear + x_quadratic * &t) * &t,
            self.start.y() + (y_linear + y_quadratic * &t) * &t,
        ]
    }

    /// De Casteljau construction in the original chart, including
    /// extrapolation. Return the interior controls of the combined
    /// child polygons in traversal order with the common cut once.
    /// The caller supplies `1 − t` to reuse as the right chart scale.
    pub(super) fn subdivision_coordinates(&self, t: &Real, one_minus_t: &Real) -> [[Real; 2]; 3] {
        let left = self.start.affine_coordinates(&self.control, one_minus_t, t);
        let right = self.control.affine_coordinates(&self.end, one_minus_t, t);
        let cut = Point2::blend_coordinates(left.each_ref(), right.each_ref(), one_minus_t, t);
        [left, cut, right]
    }

    /// Classifies whether `point` equals this curve at parameter `t`.
    ///
    /// Compare the exact squared distance to zero at the supplied parameter,
    /// including outside the unit interval. This does not search for a
    /// parameter. An unresolved zero test, denied work or refused point storage
    /// returns a blocker.
    pub fn contains_point_at_parameter(
        &self,
        point: &Point2,
        t: Real,
    ) -> crate::ExactCurveResult<bool> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::QuadraticBezier,
            self.contains_point_at_parameter_with_policy(
                point,
                t,
                &crate::policy::principal_context(),
            ),
        )
    }

    /// [`Self::contains_point_at_parameter`] under an explicit predicate policy.
    pub(crate) fn contains_point_at_parameter_with_policy(
        &self,
        point: &Point2,
        t: Real,
        policy: &CurveContext,
    ) -> Classification<bool> {
        crate::policy::classify_with_work(|| {
            let value = decided!(
                self.point_at(t)
                    .map_or_else(crate::policy::projection_failure, Classification::Decided)
            );
            point_equals_at_parameter(value, point, policy)
        })
    }

    /// Returns a conservative convex-hull box for the control polygon.
    ///
    /// The box encloses the unit-interval image and can be loose. An
    /// unresolved strict comparison, denied work or a refused corner
    /// leaves it uncertain.
    pub fn control_hull_box(&self) -> Classification<Aabb2> {
        Aabb2::from_points(self.control_points())
    }

    /// Returns whether the endpoints are structurally known to coincide.
    pub fn endpoints_coincident_status(&self) -> ZeroKnowledge {
        self.start.distance_squared(&self.end).zero_status()
    }

    /// Returns exact first-derivative information at one endpoint.
    pub fn endpoint_tangent(&self, endpoint: BezierEndpoint) -> EndpointTangent2 {
        let two = Real::from(2_i8);
        let (dx, dy) = match endpoint {
            BezierEndpoint::Start => self.control.delta_from(&self.start),
            BezierEndpoint::End => self.end.delta_from(&self.control),
        };
        EndpointTangent2::new(&two * dx, &two * dy)
    }

    /// Returns conservative structural facts for exact predicate scheduling.
    pub fn structural_facts(&self) -> crate::Bezier2Facts {
        crate::facts::quadratic_bezier_facts(self)
    }
}

impl PartialEq for QuadraticBezier2 {
    /// Compare ordered points without consulting support or contact records.
    /// False includes unresolved coordinate equality.
    fn eq(&self, other: &Self) -> bool {
        self.start == other.start && self.control == other.control && self.end == other.end
    }
}

/// A polynomial cubic Bezier segment with four exact control points.
///
/// Only the four Bernstein controls are stored. They can coincide or
/// describe a lower-degree image. Equality compares them in order.
#[derive(Clone, Debug, PartialEq)]
pub struct CubicBezier2 {
    /// Value at parameter zero.
    start: Point2,
    /// Start plus one third of the initial derivative.
    control1: Point2,
    /// End minus one third of the final derivative.
    control2: Point2,
    /// Value at parameter one.
    end: Point2,
}

impl CubicBezier2 {
    /// Constructs a cubic Bezier segment.
    pub const fn new(start: Point2, control1: Point2, control2: Point2, end: Point2) -> Self {
        Self {
            start,
            control1,
            control2,
            end,
        }
    }

    /// Convert Hermite data to four Bernstein controls. Divide the two
    /// parameter derivatives by three, add the first to the start and
    /// subtract the second from the end. Zero derivatives are allowed.
    /// Scalar errors, denied work or refusal of either interior control
    /// stop construction. No unit normalization or derivative
    /// record is stored separately from the controls.
    pub fn interpolate_hermite(
        start: Point2,
        start_tangent: EndpointTangent2,
        end: Point2,
        end_tangent: EndpointTangent2,
    ) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            let three = Real::from(3_i8);
            let first_control_dx = (start_tangent.dx() / three.clone())?;
            let first_control_dy = (start_tangent.dy() / three.clone())?;
            let second_control_dx = (end_tangent.dx() / three.clone())?;
            let second_control_dy = (end_tangent.dy() / three)?;
            let control1 =
                Point2::try_new(start.x() + first_control_dx, start.y() + first_control_dy)?;
            let control2 = Point2::try_new(
                end.x() + (-second_control_dx),
                end.y() + (-second_control_dy),
            )?;
            Ok(Self::new(start, control1, control2, end))
        })
    }

    /// Returns the start point.
    pub const fn start(&self) -> &Point2 {
        &self.start
    }

    /// Returns the first interior control point.
    pub const fn control1(&self) -> &Point2 {
        &self.control1
    }

    /// Returns the second interior control point.
    pub const fn control2(&self) -> &Point2 {
        &self.control2
    }

    /// Returns the end point.
    pub const fn end(&self) -> &Point2 {
        &self.end
    }

    /// Returns the control points in polynomial order.
    pub fn control_points(&self) -> [&Point2; 4] {
        [&self.start, &self.control1, &self.control2, &self.end]
    }

    /// Evaluate at any real `t`, extrapolating outside `[0, 1]`.
    ///
    /// Exact-rational parameters evaluate shared Bernstein weights across both
    /// coordinates. Other parameters retain the de Casteljau expression graph
    /// used by downstream exact predicates. Both paths remain exact over
    /// [`Real`] inputs.
    ///
    /// A refused result allocation returns [`crate::CurveError::StorageUnavailable`].
    /// A denied work scope blocks evaluation or publication. The scope
    /// does not bound every allocation in scalar arithmetic.
    pub fn point_at(&self, t: Real) -> CurveResult<Point2> {
        crate::policy::curve_result_with_work(|| Point2::try_from(self.coordinates_at(t)))
    }

    /// Evaluate in the original chart without allocating intermediate
    /// points. Only the caller decides whether to store the final pair.
    fn coordinates_at(&self, t: Real) -> [Real; 2] {
        if t.exact_rational_ref().is_none() {
            let [_, _, cut, _, _] = self.subdivision_coordinates(&t);
            return cut;
        }

        let one_minus_t = Real::one() - &t;
        let one_minus_t_squared = &one_minus_t * &one_minus_t;
        let t_squared = &t * &t;
        let start_weight = &one_minus_t_squared * &one_minus_t;
        let control1_weight = (&one_minus_t_squared * &t) * Real::from(3);
        let control2_weight = (&one_minus_t * &t_squared) * Real::from(3);
        let end_weight = &t_squared * &t;
        let exact_coordinates = self.control_points().iter().all(|point| {
            point.x().exact_rational_ref().is_some() && point.y().exact_rational_ref().is_some()
        });
        if !exact_coordinates {
            return [
                self.start.x() * &start_weight
                    + self.control1.x() * &control1_weight
                    + self.control2.x() * &control2_weight
                    + self.end.x() * &end_weight,
                self.start.y() * &start_weight
                    + self.control1.y() * &control1_weight
                    + self.control2.y() * &control2_weight
                    + self.end.y() * &end_weight,
            ];
        }
        let evaluate_coordinate = |coordinates: [&Real; 4]| {
            Real::exact_rational_signed_product_sum_known_exact(
                [true; 4],
                [
                    [coordinates[0], &start_weight],
                    [coordinates[1], &control1_weight],
                    [coordinates[2], &control2_weight],
                    [coordinates[3], &end_weight],
                ],
            )
        };
        [
            evaluate_coordinate([
                self.start.x(),
                self.control1.x(),
                self.control2.x(),
                self.end.x(),
            ]),
            evaluate_coordinate([
                self.start.y(),
                self.control1.y(),
                self.control2.y(),
                self.end.y(),
            ]),
        ]
    }

    /// De Casteljau construction in the original chart, including
    /// extrapolation. Return the interior controls of the combined
    /// child polygons in traversal order with the common cut once.
    pub(super) fn subdivision_coordinates(&self, t: &Real) -> [[Real; 2]; 5] {
        let one_minus_t = Real::one() - t;
        let p01 = self
            .start
            .affine_coordinates(&self.control1, &one_minus_t, t);
        let p12 = self
            .control1
            .affine_coordinates(&self.control2, &one_minus_t, t);
        let p23 = self.control2.affine_coordinates(&self.end, &one_minus_t, t);
        let p012 = Point2::blend_coordinates(p01.each_ref(), p12.each_ref(), &one_minus_t, t);
        let p123 = Point2::blend_coordinates(p12.each_ref(), p23.each_ref(), &one_minus_t, t);
        let cut = Point2::blend_coordinates(p012.each_ref(), p123.each_ref(), &one_minus_t, t);
        [p01, p012, cut, p123, p23]
    }

    /// Test equality at the supplied parameter, including extrapolation.
    /// An unresolved squared-distance zero test, denied work or refused
    /// point storage returns a blocker. This does not search the segment for another parameter.
    pub fn contains_point_at_parameter(
        &self,
        point: &Point2,
        t: Real,
    ) -> crate::ExactCurveResult<bool> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::CubicBezier,
            self.contains_point_at_parameter_with_policy(
                point,
                t,
                &crate::policy::principal_context(),
            ),
        )
    }

    /// [`Self::contains_point_at_parameter`] under an explicit predicate policy.
    pub(crate) fn contains_point_at_parameter_with_policy(
        &self,
        point: &Point2,
        t: Real,
        policy: &CurveContext,
    ) -> Classification<bool> {
        crate::policy::classify_with_work(|| {
            let value = decided!(
                self.point_at(t)
                    .map_or_else(crate::policy::projection_failure, Classification::Decided)
            );
            point_equals_at_parameter(value, point, policy)
        })
    }

    /// Enclose the control polygon and unit-interval image. An unresolved
    /// strict comparison, denied work or a refused corner can block the bound.
    pub fn control_hull_box(&self) -> Classification<Aabb2> {
        Aabb2::from_points(self.control_points())
    }

    /// Returns whether the endpoints are structurally known to coincide.
    pub fn endpoints_coincident_status(&self) -> ZeroKnowledge {
        self.start.distance_squared(&self.end).zero_status()
    }

    /// Returns exact first-derivative information at one endpoint.
    pub fn endpoint_tangent(&self, endpoint: BezierEndpoint) -> EndpointTangent2 {
        let three = Real::from(3_i8);
        let (dx, dy) = match endpoint {
            BezierEndpoint::Start => self.control1.delta_from(&self.start),
            BezierEndpoint::End => self.end.delta_from(&self.control2),
        };
        EndpointTangent2::new(&three * dx, &three * dy)
    }

    /// Returns conservative structural facts for exact predicate scheduling.
    pub fn structural_facts(&self) -> crate::Bezier2Facts {
        crate::facts::cubic_bezier_facts(self)
    }
}

/// Test a polynomial or projected rational point against the query
/// using squared separation. The caller guards the work scope and owns
/// parameter validation or extrapolation.
pub(crate) fn point_equals_at_parameter(
    curve_point: Point2,
    point: &Point2,
    policy: &CurveContext,
) -> Classification<bool> {
    let distance_squared = curve_point.distance_squared(point);
    is_zero(&distance_squared, policy)
        .map(Classification::Decided)
        .unwrap_or(Classification::Uncertain(UncertaintyReason::RealSign))
}

/// Compare to zero and then one. Only strict interior membership admits
/// the interpolation solve. Preserve an unresolved ordering separately.
fn quadratic_interpolation_parameter_blocker(
    t: &Real,
    policy: &CurveContext,
) -> Option<UncertaintyReason> {
    let zero = Real::zero();
    let one = Real::one();
    let Some(lower) = compare_reals(t, &zero, policy) else {
        return Some(UncertaintyReason::Ordering);
    };
    let Some(upper) = compare_reals(t, &one, policy) else {
        return Some(UncertaintyReason::Ordering);
    };
    if !matches!(lower, Ordering::Greater) || !matches!(upper, Ordering::Less) {
        return Some(UncertaintyReason::Boundary);
    }
    None
}

/// Exercise directed support and parameter evidence through downstream consumers.
#[cfg(test)]
mod reversal_tests {
    use super::*;

    /// A native cache must never remember a failed promotion. The
    /// original line and the exact midpoint remain available on retry.
    #[test]
    fn line_promotion_cache_retry() {
        use crate::{Curve2, CurveFamily2, CurveOperation2, ExactCurveError, UncertaintyReason};
        let p = Point2::from_values;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let line = LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap();
            let promote = || QuadraticBezier2::from_line_segment(line.clone());
            assert_eq!(
                refuse_line_image(0, promote),
                Err(crate::CurveError::StorageUnavailable)
            );
            let q = promote().unwrap();
            assert_eq!(q.control(), &p(1, 0));
            assert_eq!(q.retained_exact_line_image(), Some(&line));
            let source = Curve2::try_from(line.clone()).unwrap();
            let query = || source.native_bezier_fragments_with_policy(&policy);
            assert_eq!(
                refuse_line_image(0, query).unwrap_err(),
                ExactCurveError::blocked(
                    CurveOperation2::NativeTopology,
                    CurveFamily2::Line,
                    UncertaintyReason::StorageUnavailable
                )
            );
            let pieces = crate::test_support::certified(query().unwrap());
            let [piece] = pieces else {
                panic!("expected one line span")
            };
            let crate::BezierSubcurve2::Quadratic(image) = piece.native_curve() else {
                panic!("expected a quadratic")
            };
            assert_eq!(image, &q);
            assert_eq!(image.retained_exact_line_image(), Some(&line));
            let cached = crate::test_support::certified(query().unwrap());
            assert!(std::ptr::eq(pieces, cached));
        }
    }

    /// Either half can need a new owner. Refusing it must not publish a
    /// pair with only its controls. Retry reuses the common source chord.
    #[test]
    fn line_promotion_split_retry() {
        let p = Point2::from_values;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let line = LineSeg2::try_new(p(0, 0), p(8, 4)).unwrap();
            let half = crate::test_support::ratio(1, 2);
            let q = QuadraticBezier2::from_line_segment(line.clone()).unwrap();
            let split = || q.split_at_exact(half.clone());
            assert_eq!(
                storage::interrupt_owner::<crate::segment::LineSupport2, _>(0, None, split),
                Err(crate::CurveError::StorageUnavailable)
            );
            for skip in 0..2 {
                assert_eq!(
                    refuse_line_image(skip, split),
                    Err(crate::CurveError::StorageUnavailable)
                );
            }
            crate::test_support::after_denial(|| {
                assert!(matches!(
                    split(),
                    Err(crate::CurveError::UncertainFiniteCurveProjection {
                        reason: crate::UncertaintyReason::BudgetExhausted
                    })
                ));
            });
            let result = crate::test_support::check_rational_dispatch((0, 16), || {
                crate::evaluate_under(policy.predicate_policy(), || {
                    let full = QuadraticBezier2::from_line_segment(line.clone()).unwrap();
                    (full, split().unwrap())
                })
            });
            let (full, (left, right)) = result.certified().unwrap();
            assert_eq!(full, q);
            assert_eq!(left.control(), &p(2, 1));
            assert_eq!(left.end(), &p(4, 2));
            assert_eq!(right.start(), left.end());
            assert_eq!(right.control(), &p(6, 3));
            for piece in [left, right] {
                let image = piece.retained_exact_line_image().unwrap();
                assert_eq!(
                    image.directed_support_delta(),
                    (Real::from(8), Real::from(4))
                );
                assert_eq!(image.start(), piece.start());
                assert_eq!(image.end(), piece.end());
            }
        }
    }

    /// A singular image can become a point. A refused line proof for
    /// an invertible image must instead interrupt construction and retry.
    #[test]
    fn affine_line_owner_retry() {
        let p = Point2::from_values;
        let line = LineSeg2::try_new(p(0, 0), p(8, 0)).unwrap();
        let cut = line.fragment_between_after_distinct_endpoints(
            p(2, 0),
            p(6, 0),
            line.fragment_support().unwrap(),
        );
        let curve = QuadraticBezier2::from_line_segment(cut).unwrap();
        let [zero, one, two] = [0, 1, 2].map(Real::from);
        let run = || curve.transform_affine(&two, &one, &zero, &one, &zero, &one);
        let shift = crate::Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            0.into(),
            1.into(),
        )
        .unwrap();
        let translate = || curve.transform_similarity_with_retained_provenance(&shift);
        for skip in 0..5 {
            for denied in [
                Point2::refuse_storage(skip, run),
                Point2::refuse_storage(skip, translate),
            ] {
                assert!(matches!(denied, Err(crate::CurveError::StorageUnavailable)));
            }
        }
        assert_eq!(translate().unwrap().start(), &p(2, 1));
        for result in [
            storage::interrupt_owner::<crate::segment::LineSupport2, _>(0, None, run),
            storage::interrupt_owner::<ExactQuadraticLineImage2, _>(0, None, run),
            storage::interrupt_owner::<ExactQuadraticLineImage2, _>(0, None, || {
                curve.reversed_with_retained_provenance()
            }),
        ] {
            assert!(matches!(result, Err(crate::CurveError::StorageUnavailable)));
        }
        let image = run().unwrap().reversed_with_retained_provenance().unwrap();
        let retained = image.retained_exact_line_image().unwrap();
        assert_eq!(retained.start(), &p(12, 1));
        assert_eq!(retained.end(), &p(4, 1));
        assert_eq!(
            retained.directed_support_delta(),
            (Real::from(-16), zero.clone())
        );
        let collapsed = curve
            .transform_affine(&zero, &zero, &zero, &one, &two, &one)
            .unwrap();
        assert!(collapsed.retained_exact_line_image().is_none());
        for point in collapsed.control_points() {
            assert_eq!(point, &p(2, 1));
        }
    }

    /// A zero-distance parallel must hand its next rational consumer the
    /// original directed line support, even for a trimmed algebraic fragment.
    #[test]
    fn zero_distance_parallel_keeps_directed_line_support_in_rational_form() {
        let diagonal = LineSeg2::try_new(
            Point2::new(0.into(), 0.into()),
            Point2::new(6.into(), 6.into()),
        )
        .unwrap();
        let a = Real::from(2).sqrt().unwrap();
        let b = Real::from(3).sqrt().unwrap();
        let start = Point2::new(a.clone(), a);
        let end = Point2::new(b.clone(), b);
        let fragment = diagonal.fragment_between_after_distinct_endpoints(
            start.clone(),
            end.clone(),
            diagonal.fragment_support().unwrap(),
        );
        let parallel = QuadraticBezier2::from_line_segment(fragment)
            .unwrap()
            .parallel_left(Real::zero())
            .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (curve, first, last, delta) in [
                (parallel.clone(), &start, &end, 6),
                (parallel.reversed().unwrap(), &end, &start, -6),
            ] {
                let Classification::Decided(Some(rational)) =
                    curve.exact_rational_parallel_component(&policy).unwrap()
                else {
                    panic!("expected the exact zero-distance component")
                };
                let line = rational
                    .retained_exact_line_image()
                    .expect("lost source line");
                assert!(line.has_retained_support());
                assert_eq!((line.start(), line.end()), (first, last));
                assert_eq!(line.directed_support_delta(), (delta.into(), delta.into()));
                assert_eq!(rational.degree(), 2);
                assert!(
                    rational
                        .weights()
                        .eq(&[Real::one(), Real::one(), Real::one()])
                );
            }
        }
    }

    /// Check both traversal choices under direct and reflected similarities and a shear.
    #[test]
    fn transforming_a_straight_fragment_keeps_its_exact_line_support() {
        let point = |x: i64, y: i64| Point2::new(Real::from(x), Real::from(y));
        let source = LineSeg2::try_new(point(0, 0), point(6, 6)).unwrap();
        let a = Real::from(2).sqrt().unwrap();
        let b = Real::from(3).sqrt().unwrap();
        let fragment = source.fragment_between_after_distinct_endpoints(
            Point2::new(a.clone(), a),
            Point2::new(b.clone(), b),
            source.fragment_support().unwrap(),
        );
        let curve = QuadraticBezier2::from_line_segment(fragment).unwrap();
        for entries in [
            [3, -4, 4, 3, 7, -2],
            [3, 4, 4, -3, 0, 1],
            [2, 1, 0, 3, 5, 7],
        ] {
            let [a, b, c, d, x, y] = entries.map(Real::from);
            for reversed in [false, true] {
                let curve = if reversed {
                    curve.reversed_with_retained_provenance().unwrap()
                } else {
                    curve.clone()
                };
                let mut images = vec![curve.transform_affine(&a, &b, &c, &d, &x, &y).unwrap()];
                let rational = crate::RationalBezier2::try_from_subcurve(
                    &crate::BezierSubcurve2::Quadratic(curve.clone()),
                )
                .unwrap();
                let map = || rational.transformed_affine([&a, &b, &c, &d, &x, &y]);
                let count = rational.affine_control_points().unwrap().unwrap().len();
                for skip in 0..4 + count {
                    assert!(matches!(
                        Point2::refuse_storage(skip, map),
                        Err(crate::CurveError::StorageUnavailable)
                    ));
                }
                let mut rational_images = vec![map().unwrap()];
                if let Ok(transform) = Similarity2::try_from_real_affine(
                    a.clone(),
                    b.clone(),
                    c.clone(),
                    d.clone(),
                    x.clone(),
                    y.clone(),
                ) {
                    images.push(
                        curve
                            .transform_similarity_with_retained_provenance(&transform)
                            .unwrap(),
                    );
                    rational_images.push(rational.transform_similarity(&transform).unwrap());
                }
                for line in images
                    .iter()
                    .map(|image| image.retained_exact_line_image().unwrap())
                    .chain(
                        rational_images
                            .iter()
                            .map(|image| image.retained_exact_line_image().unwrap()),
                    )
                {
                    assert!(line.has_retained_support());
                    let scale = Real::from(if reversed { -6 } else { 6 });
                    assert_eq!(
                        line.directed_support_delta(),
                        (&scale * (&a + &b), &scale * (&c + &d))
                    );
                }
            }
        }
    }

    /// A reversed subsegment still exposes the long source's opposite direction.
    #[test]
    fn reversing_a_straight_fragment_keeps_its_exact_line_support() {
        // A fragment cut from a longer line keeps that line as its exact
        // direction; reversal must carry the support, with the orientation
        // flipped, rather than rebuild an unsupported line from the endpoints.
        let point = |x: i64, y: i64| Point2::new(Real::from(x), Real::from(y));
        let source = LineSeg2::try_new(point(0, 0), point(6, 6)).unwrap();
        let fragment = source.fragment_between_after_distinct_endpoints(
            point(2, 2),
            point(4, 4),
            source.fragment_support().unwrap(),
        );
        let reversed = QuadraticBezier2::from_line_segment(fragment)
            .unwrap()
            .reversed_with_retained_provenance()
            .unwrap();
        let image = reversed.retained_exact_line_image().unwrap();

        assert!(image.has_retained_support());
        assert_eq!(image.start(), &point(4, 4));
        assert_eq!(image.end(), &point(2, 2));
        let (dx, dy) = image.directed_support_delta();
        assert_eq!((dx, dy), (Real::from(-6), Real::from(-6)));
    }
}

#[cfg(test)]
mod evaluation_tests;
