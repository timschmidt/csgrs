//! Retained polynomial B-spline carrier with policy-isolated exact caches.

use crate::bspline::{
    PolynomialBSplineCurve2, SpanParameterLocation, require_matching_span_points,
    select_span_indices,
};
use std::cmp::Ordering;
use triomphe::Arc;

use crate::bspline::PolynomialBSplineBezierExtraction2;
use crate::curve::curve_evaluation::with_parameter_signal;
use crate::policy::{
    PolicyEvaluationCache, resolve_cached_evaluation, resolve_certified_operation,
};
use crate::spline_periodic::expand_periodic_spline;
use crate::storage;
use crate::{
    BezierSubcurve2, Classification, CurveContext, CurveDerivative2, CurveError, CurveFamily2,
    CurveOperation2, CurveOutcome, CurveParameterSide2, ExactCurveError, ExactCurveResult,
    NurbsCurve2, Point2, RationalBezier2, Real, Similarity2, SplinePeriodicity2, UncertaintyReason,
};

/// Immutable polynomial source with its finite endpoint representation and reusable span
/// evaluators.
#[derive(Debug)]
struct PolynomialSplineData2 {
    /// Source degree, ordered planar controls, expanded knots and period.
    retained: PolynomialBSplineCurve2,
    /// Selects direct borrowing from clamped end controls or stored evaluation of unclamped
    /// ends.
    endpoints: SplineEndpoints2,
    /// Shared Boehm extraction with source knot intervals and policy-qualified results.
    decomposition: PolicyEvaluationCache<PolynomialBSplineBezierExtraction2>,
    /// Rational evaluators in extraction order for taking successive derivatives in local
    /// charts.
    rational_spans: PolicyEvaluationCache<Vec<RationalBezier2>>,
}

/// Storage for the finite images of the two active-domain endpoints.
#[derive(Debug)]
enum SplineEndpoints2 {
    /// Clamping makes the first and last authored controls the endpoint values.
    AuthoredControls,
    /// Keep the first and last Bézier images when the source is unclamped.
    Extracted {
        /// First extracted span evaluated at its local zero.
        start: Point2,
        /// Last extracted span evaluated at its local one.
        end: Point2,
    },
}

/// Exact polynomial B-spline with retained source identity and decomposition.
///
/// Clones share the retained control net and lazy Boehm decomposition. One
/// decided exact decomposition is retained together with any strict blocker,
/// so approximate-first evaluation cannot certify a later strict request.
///
/// Allocating the shared source after endpoint preparation can fail with a
/// [`UncertaintyReason::StorageUnavailable`] construction blocker. Shared
/// work is checked before that allocation and after seam validation. A
/// stopped scope blocks publication with [`UncertaintyReason::BudgetExhausted`].
/// Retry with fresh input vectors. These checks do not bound all storage
/// used by the input, endpoint extraction or scalar arithmetic.
///
/// Point and derivative queries on the active or wrapped chart poll the
/// original [`Real::abort`] signal before work and before returning, except
/// for parameters stored as exact rationals. An observed stop returns
/// [`ExactCurveError::Invalid`] with [`CurveError::Scalar`] and
/// `hyperreal::Problem::Cancelled`. Hold the signal until return and clear
/// it before retrying. These polls do not interrupt every inner operation.
/// Wrapping an open spline still fails with [`CurveError::CurveIsNotPeriodic`].
#[derive(Clone, Debug)]
pub struct PolynomialSplineCurve2 {
    /// Shared control net and caches, reused when the curve is cloned.
    data: Arc<PolynomialSplineData2>,
}

impl PolynomialSplineCurve2 {
    /// Constructs a polynomial B-spline of any positive degree.
    ///
    /// With degree `p` and `n > p` controls, supply `n + p + 1` nondecreasing
    /// knots and a positive-width active domain. Unresolved ordering blocks
    /// strict construction. An enclosing [`crate::provisional`] scope records
    /// any terminal predicate consumed during validation.
    pub fn try_new(
        degree: usize,
        control_points: Vec<Point2>,
        knots: Vec<Real>,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_new_with_policy(
            degree,
            control_points,
            knots,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_new`] under an explicit predicate policy.
    pub(crate) fn try_new_with_policy(
        degree: usize,
        control_points: Vec<Point2>,
        knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_certified_operation(policy, |attempt| {
            Self::try_new_raw(degree, control_points, knots, attempt)
        })
    }

    /// Validate an expanded nonperiodic spline and establish its active endpoint values.
    pub(crate) fn try_new_raw(
        degree: usize,
        control_points: Vec<Point2>,
        knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        Self::try_new_expanded_with_policy(
            degree,
            control_points,
            knots,
            SplinePeriodicity2::NonPeriodic,
            policy,
        )
    }

    /// Constructs a periodic polynomial B-spline from one period of controls and knots.
    ///
    /// For degree `p > 0` and `m > p` controls in one period, supply
    /// `m + 1` nondecreasing breaks. Repeated breaks are allowed. The
    /// last break must exceed the first. Construction repeats the first
    /// `p` controls, extends both ends of the break sequence and checks
    /// that the active endpoints coincide. A proved mismatch is a
    /// [`CurveError::PeriodicSplineSeamMismatch`]. Unresolved comparisons
    /// can block construction.
    pub fn try_new_periodic(
        degree: usize,
        control_points: Vec<Point2>,
        period_knots: Vec<Real>,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_new_periodic_with_policy(
            degree,
            control_points,
            period_knots,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_new_periodic`] under an explicit predicate policy.
    pub(crate) fn try_new_periodic_with_policy(
        degree: usize,
        control_points: Vec<Point2>,
        period_knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_certified_operation(policy, |attempt| {
            Self::try_new_periodic_raw(degree, control_points, period_knots, attempt)
        })
    }

    /// Repeat the initial controls and extend the knot sequence by the period, then validate
    /// the seam.
    pub(crate) fn try_new_periodic_raw(
        degree: usize,
        control_points: Vec<Point2>,
        period_knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let expansion = expand_periodic_spline(
            degree,
            control_points,
            period_knots,
            CurveFamily2::PolynomialBSpline,
            policy,
        )?;
        Self::try_new_expanded_with_policy(
            degree,
            expansion.control_points,
            expansion.knots,
            SplinePeriodicity2::Periodic {
                period: expansion.period,
            },
            policy,
        )
    }

    /// Validate the control and knot layout. Borrow clamped ends or evaluate the outermost
    /// spans, seeding certified extraction for later reuse. The source,
    /// endpoints and caches share a single fallible owner. Discard it if
    /// the periodic seam or the final work check fails.
    fn try_new_expanded_with_policy(
        degree: usize,
        control_points: Vec<Point2>,
        knots: Vec<Real>,
        periodicity: SplinePeriodicity2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let retained = exact_value(
            PolynomialBSplineCurve2::try_new(degree, control_points, knots, periodicity, policy),
            CurveOperation2::Construction,
        )?;
        let decomposition = PolicyEvaluationCache::new();
        let endpoints = if has_clamped_endpoints(
            retained.knots(),
            retained.degree(),
            retained.control_points().len(),
            policy,
            CurveOperation2::Construction,
        )? {
            SplineEndpoints2::AuthoredControls
        } else {
            let extraction = exact_value(
                retained.extract_bezier_spans(policy),
                CurveOperation2::Construction,
            )?;
            let start = extraction
                .spans()
                .first()
                .expect("validated spline has a positive span")
                .start()
                .clone();
            let end = extraction
                .spans()
                .last()
                .expect("validated spline has a positive span")
                .end()
                .clone();
            if !policy.permits_approximate_512() {
                decomposition.seed_certified(extraction);
            }
            SplineEndpoints2::Extracted { start, end }
        };
        let operation = CurveOperation2::Construction;
        let family = CurveFamily2::PolynomialBSpline;
        crate::curve::curve_operation_with_work(operation, Some(family), || {
            let data = crate::storage::share(PolynomialSplineData2 {
                retained,
                endpoints,
                decomposition,
                rational_spans: PolicyEvaluationCache::new(),
            })
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?;
            let curve = Self { data };
            curve.validate_periodic_seam(policy)?;
            Ok(curve)
        })
    }

    /// Reconstruct already expanded interchange data and validate its stated periodicity
    /// under strict predicates.
    #[cfg(feature = "svg")]
    pub(crate) fn try_new_expanded_with_periodicity(
        degree: usize,
        control_points: Vec<Point2>,
        knots: Vec<Real>,
        periodicity: SplinePeriodicity2,
    ) -> ExactCurveResult<Self> {
        Self::try_new_expanded_with_policy(
            degree,
            control_points,
            knots,
            periodicity,
            &CurveContext::STRICT,
        )
    }

    /// Polynomial degree of the retained B-spline basis, before span extraction.
    pub fn degree(&self) -> usize {
        self.data.retained.degree()
    }

    /// Borrow the retained net in traversal order. After [`Self::try_new_periodic`]
    /// the first `degree` controls also appear at the end for cyclic blending.
    pub fn control_points(&self) -> &[Point2] {
        self.data.retained.control_points()
    }

    /// Borrow all knots including repetitions and exterior knots.
    /// [`Self::try_new_periodic`] adds `degree` translated breaks at each end.
    pub fn knots(&self) -> &[Real] {
        self.data.retained.knots()
    }

    /// Closed active interval `[U[p], U[c]]` for zero-based knots `U`,
    /// degree `p` and retained control count `c`. For periodic input
    /// this runs from the first supplied break to the last.
    pub fn parameter_domain(&self) -> (&Real, &Real) {
        let knots = self.knots();
        (
            &knots[self.degree()],
            &knots[knots.len() - self.degree() - 1],
        )
    }

    /// Returns retained finite or periodic spline semantics.
    pub fn periodicity(&self) -> &SplinePeriodicity2 {
        self.data.retained.periodicity()
    }

    /// Returns the exact period when this spline is periodic.
    pub fn period(&self) -> Option<&Real> {
        self.periodicity().period()
    }

    /// Borrow the first active point. The clamped case uses the first
    /// control directly. Otherwise construction stores the first span's start.
    pub fn start(&self) -> &Point2 {
        match &self.data.endpoints {
            SplineEndpoints2::AuthoredControls => &self.data.retained.control_points()[0],
            SplineEndpoints2::Extracted { start, .. } => start,
        }
    }

    /// Borrow the last active point from the clamped net or the final
    /// extracted span. For a periodic chart it coincides with [`Self::start`].
    pub fn end(&self) -> &Point2 {
        match &self.data.endpoints {
            SplineEndpoints2::AuthoredControls => self
                .data
                .retained
                .control_points()
                .last()
                .expect("validated polynomial spline has controls"),
            SplineEndpoints2::Extracted { end, .. } => end,
        }
    }

    /// Refine through a unit-weight NURBS on the same knot domain.
    /// A saturated knot can leave the original source shared. Returning to
    /// polynomial controls requires proving every resulting weight is one.
    /// A refused conversion row or point blocks the insertion without
    /// modifying the source. Nested arithmetic has separate storage costs.
    pub fn insert_knot(&self, knot: Real) -> crate::ExactCurveResult<Self> {
        self.insert_knot_with_policy(knot, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::insert_knot`] under an explicit predicate policy.
    pub(crate) fn insert_knot_with_policy(
        &self,
        knot: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_certified_operation(policy, |attempt| self.insert_knot_raw(knot, attempt))
    }

    /// Refine the equivalent unit-weight NURBS and verify unit weights on return. Share the
    /// source when insertion leaves the control count unchanged.
    pub(crate) fn insert_knot_raw(
        &self,
        knot: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let operation = CurveOperation2::KnotInsertion;
        let source = self.as_unit_weight_nurbs(operation, policy)?;
        let knots = require_classification(storage::singleton(knot), operation)?;
        let refined = source
            .insert_knots_raw(knots, policy)
            .map_err(|error| remap_spline_family_operation(error, operation))?;
        if refined.homogeneous_controls().len() == self.control_points().len() {
            return Ok(self.clone());
        }
        Self::from_unit_weight_nurbs(refined, operation, policy)
    }

    /// Splits this polynomial spline exactly at a strict interior parameter.
    #[inline(always)]
    pub fn split_at(&self, parameter: Real) -> crate::ExactCurveResult<(Self, Self)> {
        self.split_at_with_policy(parameter, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::split_at`] under an explicit predicate policy.
    pub(crate) fn split_at_with_policy(
        &self,
        parameter: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<(Self, Self)>> {
        resolve_certified_operation(policy, |attempt| self.split_at_raw(parameter, attempt))
    }

    /// Use homogeneous subdivision at a strict interior parameter, then validate and return
    /// both polynomial children.
    pub(crate) fn split_at_raw(
        &self,
        parameter: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<(Self, Self)> {
        let (left, right) = self
            .as_unit_weight_nurbs(CurveOperation2::Subdivision, policy)?
            .split_at_raw(parameter, policy)
            .map_err(|error| remap_spline_family_operation(error, CurveOperation2::Subdivision))?;
        Ok((
            Self::from_unit_weight_nurbs(left, CurveOperation2::Subdivision, policy)?,
            Self::from_unit_weight_nurbs(right, CurveOperation2::Subdivision, policy)?,
        ))
    }

    /// Returns an exact polynomial subcurve over an ordered source range.
    /// A denied work scope blocks even a full-domain request with
    /// [`UncertaintyReason::BudgetExhausted`].
    #[inline(always)]
    pub fn subcurve(&self, start: Real, end: Real) -> crate::ExactCurveResult<Self> {
        self.subcurve_with_policy(start, end, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::subcurve`] under an explicit predicate policy.
    pub(crate) fn subcurve_with_policy(
        &self,
        start: Real,
        end: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        let (domain_start, domain_end) = self.parameter_domain();
        if &start == domain_start && &end == domain_end {
            require_classification(
                crate::policy::decided_after_work(()),
                CurveOperation2::Subdivision,
            )?;
            return Ok(CurveOutcome::new(
                self.clone(),
                crate::CurveCertainty::Certified,
            ));
        }
        resolve_certified_operation(policy, |attempt| self.subcurve_raw(start, end, attempt))
    }

    /// Trim the equivalent unit-weight NURBS and recover polynomial controls in the original
    /// parameter.
    pub(crate) fn subcurve_raw(
        &self,
        start: Real,
        end: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let subcurve = self
            .as_unit_weight_nurbs(CurveOperation2::Subdivision, policy)?
            .subcurve_raw(start, end, policy)
            .map_err(|error| remap_spline_family_operation(error, CurveOperation2::Subdivision))?;
        Self::from_unit_weight_nurbs(subcurve, CurveOperation2::Subdivision, policy)
    }

    /// Returns an exact finite subcurve with clamped endpoints.
    ///
    /// Periodic and unclamped polynomial splines are materialized in exact
    /// piecewise-Bézier B-spline form over the requested source interval.
    #[inline(always)]
    pub fn clamped_subcurve(&self, start: Real, end: Real) -> crate::ExactCurveResult<Self> {
        self.clamped_subcurve_with_policy(start, end, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::clamped_subcurve`] under an explicit predicate policy.
    pub(crate) fn clamped_subcurve_with_policy(
        &self,
        start: Real,
        end: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_certified_operation(policy, |attempt| {
            self.clamped_subcurve_raw(start, end, attempt)
        })
    }

    /// Reconstruct a finite clamped NURBS on the requested interval, then require all
    /// resulting weights to be one.
    pub(crate) fn clamped_subcurve_raw(
        &self,
        start: Real,
        end: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let subcurve = self
            .as_unit_weight_nurbs(CurveOperation2::Subdivision, policy)?
            .clamped_subcurve_raw(start, end, policy)
            .map_err(|error| remap_spline_family_operation(error, CurveOperation2::Subdivision))?;
        Self::from_unit_weight_nurbs(subcurve, CurveOperation2::Subdivision, policy)
    }

    /// Returns the same polynomial spline image with traversal direction reversed.
    ///
    /// The control net is reversed and the knot vector is reflected through
    /// the active domain midpoint. A refused control or knot buffer blocks
    /// reversal and leaves both original slices available for retry.
    pub fn reversed(&self) -> crate::ExactCurveResult<Self> {
        self.reversed_with_policy(&crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::reversed`] under an explicit predicate policy.
    pub(crate) fn reversed_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_certified_operation(policy, |attempt| self.reversed_raw(attempt))
    }

    /// Reverse the planar controls and reflect the expanded knots about the active-domain
    /// midpoint.
    pub(crate) fn reversed_raw(&self, policy: &CurveContext) -> ExactCurveResult<Self> {
        let (start, end) = self.parameter_domain();
        let knot_sum = start + end;
        let operation = CurveOperation2::Reversal;
        let mut control_points =
            require_classification(storage::copy(self.control_points()), operation)?;
        control_points.reverse();
        let mut knots = require_classification(storage::workspace(self.knots().len()), operation)?;
        knots.extend(self.knots().iter().rev().map(|knot| &knot_sum - knot));
        Self::try_new_expanded_with_policy(
            self.degree(),
            control_points,
            knots,
            self.periodicity().clone(),
            policy,
        )
        .map_err(|error| remap_spline_operation(error, CurveOperation2::Reversal))
    }

    /// Transform the retained controls and preserve knots and periodicity.
    /// If a point or either output row cannot be allocated, the transformed
    /// prefix is released and the source stays available for retry.
    pub fn transform_similarity(&self, transform: &Similarity2) -> crate::ExactCurveResult<Self> {
        self.transform_similarity_with_policy(transform, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::transform_similarity`] under an explicit predicate policy.
    pub(crate) fn transform_similarity_with_policy(
        &self,
        transform: &Similarity2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_certified_operation(policy, |attempt| {
            self.transform_similarity_raw(transform, attempt)
        })
    }

    /// Transform every control point and validate the result with the original knots and
    /// period.
    pub(crate) fn transform_similarity_raw(
        &self,
        transform: &Similarity2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let operation = CurveOperation2::Transformation;
        let controls = exact_value(
            storage::collect_exact(
                self.control_points()
                    .iter()
                    .map(|point| Point2::try_from(transform.transform_point_coordinates(point))),
            ),
            operation,
        )?;
        Self::try_new_expanded_with_policy(
            self.degree(),
            controls,
            require_classification(storage::copy(self.knots()), operation)?,
            self.periodicity().clone(),
            policy,
        )
        .map_err(|error| remap_spline_operation(error, CurveOperation2::Transformation))
    }

    /// Returns the shared exact Bezier decomposition and source intervals.
    #[cfg(test)]
    pub(crate) fn bezier_decomposition(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<&PolynomialBSplineBezierExtraction2>> {
        resolve_certified_operation(policy, |attempt| {
            self.bezier_decomposition_for_operation(attempt, CurveOperation2::BezierDecomposition)
        })
    }

    /// Borrow the extracted native spans, retaining any unresolved predicate in the
    /// classification.
    pub(crate) fn bezier_decomposition_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<&PolynomialBSplineBezierExtraction2>> {
        resolve_cached_evaluation(&self.data.decomposition, policy, |attempt| {
            map_classified_curve_result(
                self.data.retained.extract_bezier_spans(attempt),
                CurveOperation2::BezierDecomposition,
            )
        })
    }

    /// Require a decided extraction and attribute errors to its consuming operation.
    fn bezier_decomposition_for_operation(
        &self,
        policy: &CurveContext,
        operation: CurveOperation2,
    ) -> ExactCurveResult<&PolynomialBSplineBezierExtraction2> {
        require_classification(
            self.bezier_decomposition_with_policy(policy)
                .map_err(|error| remap_spline_operation(error, operation))?,
            operation,
        )
    }

    /// Evaluate on the closed [active interval](Self::parameter_domain).
    /// At a joint both one-sided points must agree. Use [`Self::point_at_side`]
    /// for a discontinuous knot or [`Self::point_at_wrapped`] to reduce an
    /// out-of-domain parameter on a periodic spline.
    pub fn point_at(&self, parameter: &Real) -> crate::ExactCurveResult<Point2> {
        self.point_at_with_policy(parameter, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::point_at`] under an explicit predicate policy.
    pub(crate) fn point_at_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Point2>> {
        self.point_at_side_with_policy(parameter, CurveParameterSide2::Automatic, policy)
    }

    /// Evaluates an exact point with explicit knot-boundary side policy.
    pub fn point_at_side(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
    ) -> crate::ExactCurveResult<Point2> {
        self.point_at_side_with_policy(parameter, side, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::point_at_side`] under an explicit predicate policy.
    pub(crate) fn point_at_side_with_policy(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Point2>> {
        resolve_certified_operation(policy, |attempt| {
            self.point_at_side_raw(parameter, side, attempt)
        })
    }

    /// Interpret both ends of a periodic domain as the seam. Use the requested one-sided
    /// value or require both positions to agree.
    pub(crate) fn point_at_side_raw(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Point2> {
        with_parameter_signal(parameter, CurveFamily2::PolynomialBSpline, || {
            self.point_on_domain(parameter, side, policy)
        })
    }

    /// Evaluate the position on the active domain after checking the
    /// original parameter signal. Resolve a seam against both chart ends.
    fn point_on_domain(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Point2> {
        if self.is_periodic_seam_parameter(parameter, policy)? {
            let (domain_start, domain_end) = self.parameter_domain();
            let left =
                self.point_at_canonical_side(domain_end, CurveParameterSide2::Left, policy)?;
            if side == CurveParameterSide2::Left {
                return Ok(left);
            }
            let right =
                self.point_at_canonical_side(domain_start, CurveParameterSide2::Right, policy)?;
            if side == CurveParameterSide2::Right {
                return Ok(right);
            }
            require_matching_span_points(&left, &right, CurveFamily2::PolynomialBSpline, policy)?;
            return Ok(left);
        }
        self.point_at_canonical_side(parameter, side, policy)
    }

    /// Evaluates a periodic spline at any exactly wrappable parameter.
    pub fn point_at_wrapped(&self, parameter: &Real) -> crate::ExactCurveResult<Point2> {
        self.point_at_wrapped_with_policy(parameter, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::point_at_wrapped`] under an explicit predicate policy.
    pub(crate) fn point_at_wrapped_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Point2>> {
        self.point_at_wrapped_side_with_policy(parameter, CurveParameterSide2::Automatic, policy)
    }

    /// Evaluates a periodic spline with explicit side selection at wrapped seams.
    pub fn point_at_wrapped_side(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
    ) -> crate::ExactCurveResult<Point2> {
        self.point_at_wrapped_side_with_policy(parameter, side, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::point_at_wrapped_side`] under an explicit predicate policy.
    pub(crate) fn point_at_wrapped_side_with_policy(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Point2>> {
        resolve_certified_operation(policy, |attempt| {
            self.point_at_wrapped_side_raw(parameter, side, attempt)
        })
    }

    /// Reduce the parameter modulo the period, preserving the side at a seam, then evaluate
    /// in the active domain.
    pub(crate) fn point_at_wrapped_side_raw(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Point2> {
        self.periodicity().evaluate_wrapped(
            parameter,
            self.parameter_domain(),
            side,
            CurveFamily2::PolynomialBSpline,
            policy,
            |wrapped| self.point_on_domain(wrapped, side, policy),
        )
    }

    /// Find the containing spans on the active chart. At their common knot return the
    /// requested one-sided point or compare both coordinates.
    fn point_at_canonical_side(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Point2> {
        let decomposition =
            self.bezier_decomposition_for_operation(policy, CurveOperation2::Evaluation)?;
        let (first, last) = select_span_indices(
            decomposition.intervals(),
            |(start, end)| (start, end),
            parameter,
            CurveFamily2::PolynomialBSpline,
            policy,
        )?;
        let first_interval = &decomposition.intervals()[first.index];
        let first_point = evaluate_span(
            &decomposition.native_spans()[first.index],
            &first_interval.0,
            &first_interval.1,
            parameter,
            first.location,
            policy,
        )?;
        if first.index == last.index || side == CurveParameterSide2::Left {
            return Ok(first_point);
        }
        let last_interval = &decomposition.intervals()[last.index];
        let last_point = evaluate_span(
            &decomposition.native_spans()[last.index],
            &last_interval.0,
            &last_interval.1,
            parameter,
            last.location,
            policy,
        )?;
        if side == CurveParameterSide2::Right {
            return Ok(last_point);
        }
        require_matching_span_points(
            &first_point,
            &last_point,
            CurveFamily2::PolynomialBSpline,
            policy,
        )?;
        Ok(first_point)
    }

    /// Evaluates the exact first derivative in the authored knot parameter.
    /// At an interior knot or periodic seam, the one-sided positions and first derivatives
    /// must agree. Use [`Self::derivative_at_side`] to request either one-sided value.
    pub fn derivative_at(&self, parameter: &Real) -> crate::ExactCurveResult<CurveDerivative2> {
        self.derivative_at_with_policy(parameter, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivative_at`] under an explicit predicate policy.
    pub(crate) fn derivative_at_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveDerivative2>> {
        self.derivative_at_side_with_policy(parameter, CurveParameterSide2::Automatic, policy)
    }

    /// Evaluates an exact first derivative with explicit knot-boundary side policy.
    pub fn derivative_at_side(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
    ) -> crate::ExactCurveResult<CurveDerivative2> {
        self.derivative_at_side_with_policy(parameter, side, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivative_at_side`] under an explicit predicate policy.
    pub(crate) fn derivative_at_side_with_policy(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveDerivative2>> {
        resolve_certified_operation(policy, |attempt| {
            let mut derivatives = self.derivatives_at_side_raw(parameter, 1, side, attempt)?;
            Ok(derivatives.pop().expect("one derivative requested"))
        })
    }

    /// Evaluates the first periodic derivative at any wrappable parameter.
    pub fn derivative_at_wrapped(
        &self,
        parameter: &Real,
    ) -> crate::ExactCurveResult<CurveDerivative2> {
        self.derivative_at_wrapped_with_policy(parameter, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivative_at_wrapped`] under an explicit predicate policy.
    pub(crate) fn derivative_at_wrapped_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveDerivative2>> {
        self.derivative_at_wrapped_side_with_policy(
            parameter,
            CurveParameterSide2::Automatic,
            policy,
        )
    }

    /// Evaluates the first periodic derivative with explicit seam-side selection.
    pub fn derivative_at_wrapped_side(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
    ) -> crate::ExactCurveResult<CurveDerivative2> {
        self.derivative_at_wrapped_side_with_policy(
            parameter,
            side,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivative_at_wrapped_side`] under an explicit predicate policy.
    pub(crate) fn derivative_at_wrapped_side_with_policy(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveDerivative2>> {
        resolve_certified_operation(policy, |attempt| {
            let mut derivatives =
                self.derivatives_at_wrapped_side_raw(parameter, 1, side, attempt)?;
            Ok(derivatives.pop().expect("one derivative requested"))
        })
    }

    /// Evaluates exact derivatives through `max_order` in the authored knot parameter.
    ///
    /// For a positive order at a joint, the one-sided positions and all derivatives through
    /// `max_order` must agree. Use [`Self::derivatives_at_side`] for a one-sided jet.
    ///
    /// The returned row starts with the first derivative. Order zero
    /// returns an empty row after parameter and span checks. If the
    /// evaluator list or derivative row cannot be reserved, evaluation
    /// stops with [`UncertaintyReason::StorageUnavailable`]. Clones can
    /// retry with the same source. Only a complete evaluator list can
    /// enter the shared cache.
    pub fn derivatives_at(
        &self,
        parameter: &Real,
        max_order: usize,
    ) -> crate::ExactCurveResult<Vec<CurveDerivative2>> {
        self.derivatives_at_with_policy(parameter, max_order, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivatives_at`] under an explicit predicate policy.
    pub(crate) fn derivatives_at_with_policy(
        &self,
        parameter: &Real,
        max_order: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Vec<CurveDerivative2>>> {
        self.derivatives_at_side_with_policy(
            parameter,
            max_order,
            CurveParameterSide2::Automatic,
            policy,
        )
    }

    /// Evaluates exact derivatives with explicit knot-boundary side policy.
    pub fn derivatives_at_side(
        &self,
        parameter: &Real,
        max_order: usize,
        side: CurveParameterSide2,
    ) -> crate::ExactCurveResult<Vec<CurveDerivative2>> {
        self.derivatives_at_side_with_policy(
            parameter,
            max_order,
            side,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivatives_at_side`] under an explicit predicate policy.
    pub(crate) fn derivatives_at_side_with_policy(
        &self,
        parameter: &Real,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Vec<CurveDerivative2>>> {
        resolve_certified_operation(policy, |attempt| {
            self.derivatives_at_side_raw(parameter, max_order, side, attempt)
        })
    }

    /// Evaluate in the authored parameter. At a periodic seam the left jet comes from the end
    /// of the period and the right jet from the start.
    pub(crate) fn derivatives_at_side_raw(
        &self,
        parameter: &Real,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveDerivative2>> {
        with_parameter_signal(parameter, CurveFamily2::PolynomialBSpline, || {
            self.derivatives_on_domain(parameter, max_order, side, policy)
        })
    }

    /// Evaluate the derivatives on the active domain after checking the
    /// original parameter signal. Resolve a seam against both chart ends.
    fn derivatives_on_domain(
        &self,
        parameter: &Real,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveDerivative2>> {
        if self.is_periodic_seam_parameter(parameter, policy)? {
            let (domain_start, domain_end) = self.parameter_domain();
            let left = self.derivatives_at_canonical_side(
                domain_end,
                max_order,
                CurveParameterSide2::Left,
                policy,
            )?;
            if side == CurveParameterSide2::Left {
                return Ok(left);
            }
            let right = self.derivatives_at_canonical_side(
                domain_start,
                max_order,
                CurveParameterSide2::Right,
                policy,
            )?;
            if side == CurveParameterSide2::Right {
                return Ok(right);
            }
            if max_order > 0 {
                require_matching_span_points(
                    self.end(),
                    self.start(),
                    CurveFamily2::PolynomialBSpline,
                    policy,
                )?;
            }
            return matching_spline_derivatives(left, right, policy);
        }
        self.derivatives_at_canonical_side(parameter, max_order, side, policy)
    }

    /// Evaluates periodic derivatives through `max_order` at any wrappable parameter.
    pub fn derivatives_at_wrapped(
        &self,
        parameter: &Real,
        max_order: usize,
    ) -> crate::ExactCurveResult<Vec<CurveDerivative2>> {
        self.derivatives_at_wrapped_with_policy(
            parameter,
            max_order,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivatives_at_wrapped`] under an explicit predicate policy.
    pub(crate) fn derivatives_at_wrapped_with_policy(
        &self,
        parameter: &Real,
        max_order: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Vec<CurveDerivative2>>> {
        self.derivatives_at_wrapped_side_with_policy(
            parameter,
            max_order,
            CurveParameterSide2::Automatic,
            policy,
        )
    }

    /// Evaluates periodic derivatives with explicit side selection at wrapped seams.
    pub fn derivatives_at_wrapped_side(
        &self,
        parameter: &Real,
        max_order: usize,
        side: CurveParameterSide2,
    ) -> crate::ExactCurveResult<Vec<CurveDerivative2>> {
        self.derivatives_at_wrapped_side_with_policy(
            parameter,
            max_order,
            side,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivatives_at_wrapped_side`] under an explicit predicate policy.
    pub(crate) fn derivatives_at_wrapped_side_with_policy(
        &self,
        parameter: &Real,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Vec<CurveDerivative2>>> {
        resolve_certified_operation(policy, |attempt| {
            self.derivatives_at_wrapped_side_raw(parameter, max_order, side, attempt)
        })
    }

    /// Reduce the parameter modulo the period before applying the ordinary side and
    /// derivative-order rules.
    pub(crate) fn derivatives_at_wrapped_side_raw(
        &self,
        parameter: &Real,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveDerivative2>> {
        self.periodicity().evaluate_wrapped(
            parameter,
            self.parameter_domain(),
            side,
            CurveFamily2::PolynomialBSpline,
            policy,
            |wrapped| self.derivatives_on_domain(wrapped, max_order, side, policy),
        )
    }

    /// Select the incident knot spans, return the requested one-sided jet, or verify that the
    /// two spans agree in position and through the requested positive derivative order.
    fn derivatives_at_canonical_side(
        &self,
        parameter: &Real,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveDerivative2>> {
        let decomposition =
            self.bezier_decomposition_for_operation(policy, CurveOperation2::Evaluation)?;
        let (first, last) = select_span_indices(
            decomposition.intervals(),
            |(start, end)| (start, end),
            parameter,
            CurveFamily2::PolynomialBSpline,
            policy,
        )?;
        let first_derivatives =
            self.derivatives_on_span(first.index, parameter, max_order, first.location, policy)?;
        if first.index == last.index || side == CurveParameterSide2::Left {
            return Ok(first_derivatives);
        }
        let last_derivatives =
            self.derivatives_on_span(last.index, parameter, max_order, last.location, policy)?;
        if side == CurveParameterSide2::Right {
            return Ok(last_derivatives);
        }
        if max_order > 0 {
            let spans = decomposition.native_spans();
            require_matching_span_points(
                spans[first.index].end(),
                spans[last.index].start(),
                CurveFamily2::PolynomialBSpline,
                policy,
            )?;
        }
        matching_spline_derivatives(first_derivatives, last_derivatives, policy)
    }

    /// Use the local rational derivative kernel, then multiply derivative k by the inverse
    /// knot-span width to the power k. Scale the checked derivative row
    /// in place and poll shared work before returning it.
    fn derivatives_on_span(
        &self,
        span_index: usize,
        parameter: &Real,
        max_order: usize,
        location: SpanParameterLocation,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveDerivative2>> {
        let interval = &self
            .bezier_decomposition_for_operation(policy, CurveOperation2::Evaluation)?
            .intervals()[span_index];
        let local = match location {
            SpanParameterLocation::Start => Real::zero(),
            SpanParameterLocation::End => Real::one(),
            SpanParameterLocation::Interior => local_span_parameter(interval, parameter)?,
        };
        let evaluator =
            &self.rational_spans_for_operation(policy, CurveOperation2::Evaluation)?[span_index];
        let mut derivatives = if max_order == 1 {
            let first = exact_classification(evaluator.derivative_at_classified(&local, policy))?;
            exact_classification(storage::singleton(first))?
        } else {
            exact_classification(evaluator.derivatives_at_classified(&local, max_order, policy))?
        };
        let inverse_width = (Real::one() / (&interval.1 - &interval.0)).map_err(|cause| {
            ExactCurveError::invalid(
                CurveOperation2::Evaluation,
                CurveFamily2::PolynomialBSpline,
                cause.into(),
            )
        })?;
        let mut scale = Real::one();
        for derivative in &mut derivatives {
            scale *= &inverse_width;
            *derivative = derivative.scaled(&scale);
        }
        exact_classification(crate::policy::decided_after_work(derivatives))
    }

    /// Borrow rational evaluators converted from each native span. Cache the list after the
    /// complete conversion succeeds.
    fn rational_spans_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<&[RationalBezier2]>> {
        Ok(
            match resolve_cached_evaluation(&self.data.rational_spans, policy, |attempt| {
                let decomposition = decided!(self.bezier_decomposition_with_policy(attempt)?, Ok);
                storage::collect_exact(decomposition.native_spans().iter().map(|span| {
                    crate::curve::rationalize_subcurve(span, CurveFamily2::PolynomialBSpline)
                }))
            })? {
                Classification::Decided(spans) => Classification::Decided(spans.as_slice()),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Require a decided rational evaluator list for the named consuming operation.
    fn rational_spans_for_operation(
        &self,
        policy: &CurveContext,
        operation: CurveOperation2,
    ) -> ExactCurveResult<&[RationalBezier2]> {
        require_classification(
            self.rational_spans_with_policy(policy)
                .map_err(|error| remap_spline_operation(error, operation))?,
            operation,
        )
    }

    /// Copy the retained chart with unit weights for homogeneous editing.
    /// Attribute a refused input row or a rejected lift to the requested edit.
    fn as_unit_weight_nurbs(
        &self,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<NurbsCurve2> {
        let count = self.control_points().len();
        let mut weights = require_classification(storage::workspace(count), operation)?;
        weights.resize(count, Real::one());
        NurbsCurve2::try_new_expanded_with_policy(
            self.degree(),
            require_classification(storage::copy(self.control_points()), operation)?,
            weights,
            require_classification(storage::copy(self.knots()), operation)?,
            self.periodicity().clone(),
            policy,
        )
        .map_err(|error| remap_spline_family_operation(error, operation))
    }

    /// Require each weight to equal one before using its coordinate numerators as polynomial
    /// controls.
    fn from_unit_weight_nurbs(
        curve: NurbsCurve2,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        for control in curve.homogeneous_controls() {
            match crate::classify::is_zero(&(control.weight() - Real::one()), policy) {
                Some(true) => {}
                Some(false) => {
                    return Err(ExactCurveError::invalid(
                        operation,
                        CurveFamily2::PolynomialBSpline,
                        CurveError::InvalidBSpline,
                    ));
                }
                None => {
                    return Err(ExactCurveError::blocked(
                        operation,
                        CurveFamily2::PolynomialBSpline,
                        UncertaintyReason::RealSign,
                    ));
                }
            }
        }
        let controls = exact_value(
            storage::collect_exact(
                curve
                    .homogeneous_controls()
                    .iter()
                    .map(|control| Point2::try_new(control.x().clone(), control.y().clone())),
            ),
            operation,
        )?;
        let result = Self::try_new_expanded_with_policy(
            curve.degree(),
            controls,
            require_classification(storage::copy(curve.knots()), operation)?,
            curve.periodicity().clone(),
            policy,
        );
        result.map_err(|error| remap_spline_operation(error, operation))
    }

    /// Compare the two finite endpoint coordinates for a periodic carrier. Report an invalid
    /// seam on proved mismatch or a blocker on unresolved equality.
    fn validate_periodic_seam(&self, policy: &CurveContext) -> ExactCurveResult<()> {
        if !self.periodicity().is_periodic() {
            return Ok(());
        }
        match (
            crate::classify::compare_reals(self.start().x(), self.end().x(), policy),
            crate::classify::compare_reals(self.start().y(), self.end().y(), policy),
        ) {
            (Some(Ordering::Equal), Some(Ordering::Equal)) => Ok(()),
            (Some(_), Some(_)) => Err(ExactCurveError::invalid(
                CurveOperation2::Construction,
                CurveFamily2::PolynomialBSpline,
                CurveError::PeriodicSplineSeamMismatch,
            )),
            _ => Err(ExactCurveError::blocked(
                CurveOperation2::Construction,
                CurveFamily2::PolynomialBSpline,
                UncertaintyReason::RealSign,
            )),
        }
    }

    /// Test either active endpoint on a periodic carrier. An unresolved comparison can block
    /// when neither endpoint has proved equal.
    fn is_periodic_seam_parameter(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<bool> {
        if !self.periodicity().is_periodic() {
            return Ok(false);
        }
        let (start, end) = self.parameter_domain();
        match (
            crate::classify::compare_reals(parameter, start, policy),
            crate::classify::compare_reals(parameter, end, policy),
        ) {
            (Some(Ordering::Equal), _) | (_, Some(Ordering::Equal)) => Ok(true),
            (Some(_), Some(_)) => Ok(false),
            _ => Err(ExactCurveError::blocked(
                CurveOperation2::Evaluation,
                CurveFamily2::PolynomialBSpline,
                UncertaintyReason::Ordering,
            )),
        }
    }
}

impl PartialEq for PolynomialSplineCurve2 {
    /// Compare the retained source control net, knots, periodicity and degree independently
    /// of derived caches.
    fn eq(&self, other: &Self) -> bool {
        self.data.retained == other.data.retained
    }
}

/// On the validated nondecreasing knot vector, compare each outer knot to its corresponding
/// active endpoint to test clamping at both ends.
fn has_clamped_endpoints(
    knots: &[Real],
    degree: usize,
    control_count: usize,
    policy: &CurveContext,
    operation: CurveOperation2,
) -> ExactCurveResult<bool> {
    match (
        crate::classify::compare_reals(&knots[0], &knots[degree], policy),
        crate::classify::compare_reals(
            knots.last().expect("validated spline has knots"),
            &knots[control_count],
            policy,
        ),
    ) {
        (Some(Ordering::Equal), Some(Ordering::Equal)) => Ok(true),
        (Some(_), Some(_)) => Ok(false),
        _ => Err(ExactCurveError::blocked(
            operation,
            CurveFamily2::PolynomialBSpline,
            UncertaintyReason::Ordering,
        )),
    }
}

/// Borrow the boundary value or evaluate the native span in its local unit chart, preserving
/// rational evaluation blockers.
fn evaluate_span(
    span: &BezierSubcurve2,
    start: &Real,
    end: &Real,
    parameter: &Real,
    location: SpanParameterLocation,
    policy: &CurveContext,
) -> ExactCurveResult<Point2> {
    match location {
        SpanParameterLocation::Start => return Ok(span.start().clone()),
        SpanParameterLocation::End => return Ok(span.end().clone()),
        SpanParameterLocation::Interior => {}
    }
    let local = ((parameter - start) / (end - start)).map_err(|cause| {
        ExactCurveError::invalid(
            CurveOperation2::Evaluation,
            CurveFamily2::PolynomialBSpline,
            cause.into(),
        )
    })?;
    match span {
        BezierSubcurve2::Quadratic(curve) => Ok(curve.point_at(local)),
        BezierSubcurve2::Cubic(curve) => Ok(curve.point_at(local)),
        BezierSubcurve2::RationalQuadratic(curve) => {
            match curve.point_at_with_policy(local, policy) {
                Classification::Decided(point) => Ok(point),
                Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    CurveFamily2::PolynomialBSpline,
                    reason,
                )),
            }
        }
        BezierSubcurve2::Rational(curve) => match curve.point_at_classified(&local, policy) {
            Classification::Decided(point) => Ok(point),
            Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                CurveOperation2::Evaluation,
                CurveFamily2::PolynomialBSpline,
                reason,
            )),
        },
    }
}

/// Map the authored parameter affinely to the local unit interval using the nonempty
/// knot-span width.
fn local_span_parameter(interval: &(Real, Real), parameter: &Real) -> ExactCurveResult<Real> {
    ((parameter - &interval.0) / (&interval.1 - &interval.0)).map_err(|cause| {
        ExactCurveError::invalid(
            CurveOperation2::Evaluation,
            CurveFamily2::PolynomialBSpline,
            cause.into(),
        )
    })
}

/// Require a decided derivative and attribute an unresolved predicate to polynomial spline
/// evaluation.
fn exact_classification<T>(classification: Classification<T>) -> ExactCurveResult<T> {
    match classification {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
            CurveOperation2::Evaluation,
            CurveFamily2::PolynomialBSpline,
            reason,
        )),
    }
}

/// Require equality of both coordinates for each one-sided derivative, reporting a boundary
/// blocker on a decided mismatch.
fn matching_spline_derivatives(
    first: Vec<CurveDerivative2>,
    second: Vec<CurveDerivative2>,
    policy: &CurveContext,
) -> ExactCurveResult<Vec<CurveDerivative2>> {
    debug_assert_eq!(first.len(), second.len());
    for (first_derivative, second_derivative) in first.iter().zip(&second) {
        match (
            crate::classify::compare_reals(first_derivative.dx(), second_derivative.dx(), policy),
            crate::classify::compare_reals(first_derivative.dy(), second_derivative.dy(), policy),
        ) {
            (Some(Ordering::Equal), Some(Ordering::Equal)) => {}
            (Some(_), Some(_)) => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    CurveFamily2::PolynomialBSpline,
                    UncertaintyReason::Boundary,
                ));
            }
            _ => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    CurveFamily2::PolynomialBSpline,
                    UncertaintyReason::RealSign,
                ));
            }
        }
    }
    Ok(first)
}

/// Require a decided construction or extraction, distinguishing invalid input from an
/// unresolved kernel predicate.
fn exact_value<T>(
    result: crate::CurveResult<Classification<T>>,
    operation: CurveOperation2,
) -> ExactCurveResult<T> {
    match result {
        Ok(Classification::Decided(value)) => Ok(value),
        Ok(Classification::Uncertain(reason)) => Err(ExactCurveError::blocked(
            operation,
            CurveFamily2::PolynomialBSpline,
            reason,
        )),
        Err(cause) => Err(ExactCurveError::invalid(
            operation,
            CurveFamily2::PolynomialBSpline,
            cause,
        )),
    }
}

/// Attribute kernel validation errors to the consuming polynomial spline operation and retain
/// the classification.
fn map_classified_curve_result<T>(
    result: crate::CurveResult<Classification<T>>,
    operation: CurveOperation2,
) -> ExactCurveResult<Classification<T>> {
    result.map_err(|cause| {
        ExactCurveError::invalid(operation, CurveFamily2::PolynomialBSpline, cause)
    })
}

/// Extract a decided value or attribute the predicate blocker to the specified operation.
fn require_classification<T>(
    classification: Classification<T>,
    operation: CurveOperation2,
) -> ExactCurveResult<T> {
    match classification {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
            operation,
            CurveFamily2::PolynomialBSpline,
            reason,
        )),
    }
}

/// Preserve the error cause and family while reporting the operation that requested the
/// result.
fn remap_spline_operation(error: ExactCurveError, operation: CurveOperation2) -> ExactCurveError {
    error.with_operation(operation)
}

/// Report an error from homogeneous editing under the polynomial spline family, retaining its
/// cause or blocker.
fn remap_spline_family_operation(
    error: ExactCurveError,
    operation: CurveOperation2,
) -> ExactCurveError {
    match error {
        ExactCurveError::Invalid { cause, .. } => {
            ExactCurveError::invalid(operation, CurveFamily2::PolynomialBSpline, cause)
        }
        ExactCurveError::Blocked(blocker) => {
            ExactCurveError::blocked(operation, CurveFamily2::PolynomialBSpline, blocker.reason())
        }
    }
}

/// Check the 64-bit footprint of the retained polynomial spline.
#[cfg(all(test, target_pointer_width = "64"))]
mod layout_tests {
    use super::{PolynomialSplineCurve2, PolynomialSplineData2};

    /// Guard the pointer-sized handle and its complete cache-bearing state.
    #[test]
    fn polynomial_spline_carrier_keeps_compact_policy_aware_storage() {
        assert_eq!(core::mem::size_of::<PolynomialSplineCurve2>(), 8);
        assert_eq!(core::mem::size_of::<PolynomialSplineData2>(), 288);
    }
}

/// Exercise spline construction, edits, periodic evaluation, source preservation and
/// policy-dependent reuse.
#[cfg(test)]
mod api_tests;

#[cfg(test)]
mod storage_tests;
