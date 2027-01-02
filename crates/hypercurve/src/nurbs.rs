//! Retained NURBS carrier with policy-isolated exact decomposition caches.

use crate::bspline::{
    RationalBSplineCurve2, SpanParameterLocation, knot_difference, parameter_difference,
    require_matching_span_points, select_span_indices,
};
use crate::{HomogeneousControl2, storage};
use std::sync::OnceLock;

use crate::bspline::{RationalBSplineBezierExtraction2, RationalBezierSpan2};
use crate::curve::curve_evaluation::with_parameter_signal;
use crate::policy::{
    BoundedPolicyResultCache, PolicyEvaluationCache, resolve_bounded_cached_result,
    resolve_cached_evaluation, resolve_certified_operation,
};
use crate::spline_periodic::expand_periodic_spline;
use crate::{
    BezierSubcurve2, Classification, CurveContext, CurveDerivative2, CurveError, CurveFamily2,
    CurveOperation2, CurveOutcome, CurveParameterSide2, ExactCurveError, ExactCurveResult, Point2,
    RationalBezier2, Real, Similarity2, SplinePeriodicity2, UncertaintyReason,
};

/// Maximum distinct insertion batches stored on one source curve.
const MAX_RETAINED_KNOT_REFINEMENTS: usize = 8;
/// Maximum knot-removal keys retained, including proved negative results.
const MAX_RETAINED_KNOT_REMOVALS: usize = 8;
/// Capacity of each target-degree cache, one for span lists and one for rebuilt splines.
const MAX_RETAINED_DEGREE_ELEVATIONS: usize = 8;

/// Immutable projective source, its finite active endpoints and the results shared by clones.
#[derive(Debug)]
struct NurbsData2 {
    /// Authoritative degree, homogeneous controls, knots and periodicity in the authored
    /// parameter.
    retained: RationalBSplineCurve2,
    /// Finite images at the active start and end, in traversal order.
    endpoints: [Point2; 2],
    /// Policy-aware extraction of the nonempty knot spans and their homogeneous Bézier controls.
    decomposition: PolicyEvaluationCache<RationalBSplineBezierExtraction2>,
    /// Policy-aware promotion of those spans to the representations consumed by topology.
    native_subcurves: PolicyEvaluationCache<Vec<BezierSubcurve2>>,
    /// Maps an ordered batch to its refined carrier. A saturated batch stores `None` so the
    /// source can be shared on replay without its cache owning a reference to itself.
    knot_refinements: BoundedPolicyResultCache<Vec<Real>, Option<NurbsCurve2>>,
    /// Maps one proposed knot to its inverse-insertion result, including a proved absence.
    knot_removals: BoundedPolicyResultCache<Real, Option<NurbsCurve2>>,
    /// Caches elevated local Bézier spans by requested degree for reuse during assembly.
    degree_elevations: BoundedPolicyResultCache<usize, NurbsDegreeElevation2>,
    /// Caches the assembled spline after restoring the original continuity at each joint.
    elevated_curves: BoundedPolicyResultCache<usize, NurbsCurve2>,
}

/// Exact rational B-spline/NURBS curve with shared lazy caches.
///
/// Clones share the same immutable source carrier and lazy exact caches. The
/// homogeneous Boehm decomposition and native-topology promotion retain one
/// decided exact value together with any strict blocker, so approximate-first
/// evaluation cannot certify a later strict request. The shared source uses
/// one checked allocation. Refusal blocks publication with
/// [`UncertaintyReason::StorageUnavailable`]. A denied work scope also
/// prevents publication after periodic seam validation.
///
/// Point and derivative queries on the active or wrapped chart poll the
/// original [`Real::abort`] signal before work and before returning, except
/// for parameters stored as exact rationals. An observed stop returns
/// [`ExactCurveError::Invalid`] with [`CurveError::Scalar`] and
/// `hyperreal::Problem::Cancelled`. Hold the signal until return and clear
/// it before retrying. These polls do not interrupt every inner operation.
/// Wrapping an open spline still fails with [`CurveError::CurveIsNotPeriodic`].
#[derive(Clone, Debug)]
pub struct NurbsCurve2 {
    /// Cloning this handle shares the unchanged control net, endpoints and evaluation caches.
    data: triomphe::Arc<NurbsData2>,
}

/// Clone-shared exact degree elevation of every NURBS knot span.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct NurbsDegreeElevation2 {
    /// Degree of every source span before elevation.
    source_degree: usize,
    /// Common degree of the resulting homogeneous Bézier spans.
    target_degree: usize,
    /// Positive-width spans in source order, each with its original parameter interval.
    spans: triomphe::Arc<[NurbsElevatedBezierSpan2]>,
}

/// One exact elevated rational Bezier span with its original knot interval.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct NurbsElevatedBezierSpan2 {
    /// Zero-based position in the source Bézier extraction, skipping zero-width knot intervals.
    span_index: usize,
    /// Authored knot at which the elevated span's local parameter is zero.
    parameter_start: Real,
    /// Authored knot at which the elevated span's local parameter is one.
    parameter_end: Real,
    /// Rational Bézier with elevated homogeneous coefficients and the original local parameter.
    curve: RationalBezier2,
}

impl NurbsCurve2 {
    /// Elevates every exact rational Bezier knot span to `target_degree`.
    ///
    /// The result retains the original knot intervals so callers can consume
    /// elevated homogeneous spans without changing the
    /// NURBS parameterization or inventing a less-continuous replacement knot
    /// vector. Equal requests and blockers are retained across clones.
    #[cfg(test)]
    pub(crate) fn degree_elevation(
        &self,
        target_degree: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<NurbsDegreeElevation2>> {
        resolve_certified_operation(policy, |attempt| {
            self.degree_elevation_with_policy(target_degree, attempt)
        })
    }

    /// Constructs a degree-one-or-higher NURBS curve over its active knot domain.
    ///
    /// For degree `p` and `n` affine controls, supply one nonzero weight per
    /// control and `n + p + 1` nondecreasing knots, with `n > p` and a
    /// positive-width active domain. Mixed weight signs can give interior poles.
    /// Indeterminate validation predicates block strict construction.
    /// A refused homogeneous net or required span extraction blocks construction
    /// with [`UncertaintyReason::StorageUnavailable`]. Clamped endpoints allow
    /// extraction to be deferred until a later operation needs the spans.
    /// An enclosing [`crate::provisional`] scope records any terminal decision.
    pub fn try_new(
        degree: usize,
        control_points: Vec<Point2>,
        weights: Vec<Real>,
        knots: Vec<Real>,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_new_with_policy(
            degree,
            control_points,
            weights,
            knots,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_new`] under an explicit predicate policy.
    pub(crate) fn try_new_with_policy(
        degree: usize,
        control_points: Vec<Point2>,
        weights: Vec<Real>,
        knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_certified_operation(policy, |attempt| {
            Self::try_new_raw(degree, control_points, weights, knots, attempt)
        })
    }

    /// Validate affine controls and weights against the expanded nonperiodic knot vector under the
    /// caller's policy.
    pub(crate) fn try_new_raw(
        degree: usize,
        control_points: Vec<Point2>,
        weights: Vec<Real>,
        knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        Self::try_new_expanded_with_policy(
            degree,
            control_points,
            weights,
            knots,
            SplinePeriodicity2::NonPeriodic,
            policy,
        )
    }

    /// Constructs a periodic NURBS from one period of controls and knot breaks.
    ///
    /// `period_knots` must contain exactly one more entry than the unique
    /// control count. Hypercurve extends the cyclic control and knot sequences
    /// using the first `degree` controls and weights and the adjacent periods'
    /// knot breaks. The supplied breaks
    /// must be nondecreasing and span a positive period. Construction checks
    /// finite endpoint coincidence at the seam under the active policy.
    pub fn try_new_periodic(
        degree: usize,
        control_points: Vec<Point2>,
        weights: Vec<Real>,
        period_knots: Vec<Real>,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_new_periodic_with_policy(
            degree,
            control_points,
            weights,
            period_knots,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_new_periodic`] under an explicit predicate policy.
    pub(crate) fn try_new_periodic_with_policy(
        degree: usize,
        control_points: Vec<Point2>,
        weights: Vec<Real>,
        period_knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_certified_operation(policy, |attempt| {
            Self::try_new_periodic_raw(degree, control_points, weights, period_knots, attempt)
        })
    }

    /// Extend one period of controls, weights and knots cyclically, then validate the active
    /// endpoints at the seam.
    pub(crate) fn try_new_periodic_raw(
        degree: usize,
        control_points: Vec<Point2>,
        mut weights: Vec<Real>,
        period_knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        if weights.len() != control_points.len() {
            return Err(ExactCurveError::invalid(
                CurveOperation2::Construction,
                CurveFamily2::Nurbs,
                CurveError::InvalidPeriodicSpline,
            ));
        }
        let expansion = expand_periodic_spline(
            degree,
            control_points,
            period_knots,
            CurveFamily2::Nurbs,
            policy,
        )?;
        ExactCurveError::decided_for(
            CurveOperation2::Construction,
            CurveFamily2::Nurbs,
            crate::storage::reserve_for_append(&mut weights, degree),
        )?;
        weights.extend_from_within(..degree);
        Self::try_new_expanded_with_policy(
            degree,
            expansion.control_points,
            weights,
            expansion.knots,
            SplinePeriodicity2::Periodic {
                period: expansion.period,
            },
            policy,
        )
    }

    /// Construct the rational B-spline from expanded affine data, then establish finite endpoints
    /// and any periodic seam.
    pub(crate) fn try_new_expanded_with_policy(
        degree: usize,
        control_points: Vec<Point2>,
        weights: Vec<Real>,
        knots: Vec<Real>,
        periodicity: SplinePeriodicity2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let retained = exact_value(
            RationalBSplineCurve2::try_new(
                degree,
                control_points,
                weights,
                knots,
                periodicity,
                policy,
            ),
            CurveOperation2::Construction,
        )?;
        Self::from_retained(retained, None, policy)
    }

    /// Constructs a NURBS with finite endpoints from homogeneous controls and knots.
    ///
    /// The knot vector is already expanded. Periodic inputs retain their exact
    /// period and must close at the active-domain seam. Interior zero weights
    /// remain valid coefficients; evaluation certifies the actual denominator.
    pub fn from_homogeneous_controls(
        degree: usize,
        controls: Vec<HomogeneousControl2>,
        knots: Vec<Real>,
        periodicity: SplinePeriodicity2,
    ) -> crate::ExactCurveResult<Self> {
        Self::from_homogeneous_controls_with_policy(
            degree,
            controls,
            knots,
            periodicity,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::from_homogeneous_controls`] under an explicit predicate policy.
    pub(crate) fn from_homogeneous_controls_with_policy(
        degree: usize,
        controls: Vec<HomogeneousControl2>,
        knots: Vec<Real>,
        periodicity: SplinePeriodicity2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_certified_operation(policy, |attempt| {
            Self::from_homogeneous_raw(degree, controls, knots, periodicity, attempt)
        })
    }

    /// Validate the expanded projective net and its endpoints without requiring every interior
    /// control to project.
    pub(crate) fn from_homogeneous_raw(
        degree: usize,
        controls: Vec<HomogeneousControl2>,
        knots: Vec<Real>,
        periodicity: SplinePeriodicity2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let retained = exact_value(
            RationalBSplineCurve2::from_homogeneous_controls(
                degree,
                controls,
                knots,
                periodicity,
                policy,
            ),
            CurveOperation2::Construction,
        )?;
        Self::from_retained(retained, None, policy)
    }

    /// Reuse preserved endpoints after a shape-preserving edit. Otherwise project clamped end
    /// controls or extract the first and last spans. Seed only certified extraction and check
    /// periodic closure before returning.
    fn from_retained(
        retained: RationalBSplineCurve2,
        preserved_endpoints: Option<(Point2, Point2)>,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let decomposition = PolicyEvaluationCache::new();
        let endpoints = if let Some((start, end)) = preserved_endpoints {
            [start, end]
        } else if has_clamped_endpoints(
            retained.knots(),
            retained.degree(),
            retained.homogeneous_controls().len(),
            policy,
            CurveOperation2::Construction,
        )? {
            require_classification(
                retained.project_endpoint_controls(policy),
                CurveOperation2::Construction,
            )?
        } else {
            let extraction = exact_value(
                retained.extract_bezier_spans(policy),
                CurveOperation2::Construction,
            )?;
            let start = extraction
                .spans()
                .first()
                .map(|span| span.curve().start())
                .expect("validated NURBS has a positive span")
                .clone();
            let end = extraction
                .spans()
                .last()
                .map(|span| span.curve().end())
                .expect("validated NURBS has a positive span")
                .clone();
            if !policy.permits_approximate_512() {
                decomposition.seed_certified(extraction);
            }
            [start, end]
        };
        let operation = CurveOperation2::Construction;
        let family = CurveFamily2::Nurbs;
        crate::curve::curve_operation_with_work(operation, Some(family), || {
            let data = storage::share(NurbsData2 {
                retained,
                endpoints,
                decomposition,
                native_subcurves: PolicyEvaluationCache::new(),
                knot_refinements: OnceLock::new(),
                knot_removals: OnceLock::new(),
                degree_elevations: OnceLock::new(),
                elevated_curves: OnceLock::new(),
            })
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?;
            let curve = Self { data };
            curve.validate_periodic_seam(policy)?;
            Ok(curve)
        })
    }

    /// Returns the rational polynomial degree.
    pub fn degree(&self) -> usize {
        self.data.retained.degree()
    }

    /// Borrow the authored controls or strictly project the homogeneous net.
    /// A proved zero weight gives `Ok(None)` even if the curve itself is
    /// finite. The homogeneous controls remain authoritative.
    ///
    /// An undecided division, work limit or refused allocation blocks
    /// classification with its original reason. Only complete views are
    /// cached, so failed projections can be retried on the same curve.
    pub fn affine_control_points(&self) -> ExactCurveResult<Option<&[Point2]>> {
        crate::rational_bezier_general::affine_control_view(
            crate::CurveFamily2::Nurbs,
            self.project_affine_controls(),
        )
    }

    /// Preserve resource stops when a primitive proof needs the affine net.
    pub(crate) fn project_affine_controls(&self) -> Classification<&[Point2]> {
        self.data.retained.project_affine_controls()
    }

    /// Returns the exact homogeneous de Boor control net.
    pub fn homogeneous_controls(&self) -> &[HomogeneousControl2] {
        self.data.retained.homogeneous_controls()
    }

    /// Borrow each weight directly from the homogeneous controls in knot order.
    ///
    /// This exact-size view needs no allocation or affine projection. It
    /// includes zero and negative weights on generated projective nets.
    /// A zero weight alone does not establish a pole of the curve.
    pub fn weights(&self) -> impl DoubleEndedIterator<Item = &Real> + ExactSizeIterator + Clone {
        self.homogeneous_controls()
            .iter()
            .map(HomogeneousControl2::weight)
    }

    /// Returns the exact knot vector.
    pub fn knots(&self) -> &[Real] {
        self.data.retained.knots()
    }

    /// Borrow the closed domain `[U[p], U[c]]` in the zero-based knot
    /// vector. Here `p` is the degree and `c` is the expanded control count.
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

    /// Returns the exact period when this NURBS is periodic.
    pub fn period(&self) -> Option<&Real> {
        self.periodicity().period()
    }

    /// Inserts one exact knot with homogeneous Boehm refinement.
    ///
    /// The curve image, parameterization, and endpoints are preserved. If an
    /// interior knot already has full Bezier multiplicity, this returns a clone
    /// sharing the original carrier and caches.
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
        let knots =
            require_classification(storage::singleton(knot), CurveOperation2::KnotInsertion)?;
        self.insert_knots_with_policy(knots, policy)
    }

    /// Inserts an ordered batch of exact knots in one homogeneous refinement pass.
    ///
    /// The working net stays homogeneous through final validation. Exact
    /// periodicity, endpoints, and parameterization are preserved. Repeated
    /// equal requests from any clone reuse a bounded retained result. An active work
    /// denial blocks even an empty batch or a previously completed insertion.
    /// Refusing request, working net, owner or cache storage blocks the
    /// operation without retaining a partial result. Retry on the same source.
    pub fn insert_knots(&self, knots: Vec<Real>) -> crate::ExactCurveResult<Self> {
        self.insert_knots_with_policy(knots, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::insert_knots`] under an explicit predicate policy.
    pub(crate) fn insert_knots_with_policy(
        &self,
        knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_certified_operation(policy, |attempt| self.insert_knots_raw(knots, attempt))
    }

    /// Return the source for an empty batch. Resolve other batches through the bounded, shared
    /// insertion cache.
    pub(crate) fn insert_knots_raw(
        &self,
        knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        if knots.is_empty() {
            require_classification(
                crate::policy::decided_after_work(()),
                CurveOperation2::KnotInsertion,
            )?;
            return Ok(self.clone());
        }
        resolve_bounded_cached_result(
            &self.data.knot_refinements,
            knots,
            MAX_RETAINED_KNOT_REFINEMENTS,
            policy,
            CurveOperation2::KnotInsertion,
            CurveFamily2::Nurbs,
            |retained_knots, attempt| {
                self.insert_knots_uncached_with_policy(retained_knots, attempt)
            },
        )
        .map(|refined| refined.unwrap_or_else(|| self.clone()))
    }

    /// Removes one exact interior knot occurrence when that preserves the curve.
    ///
    /// Removal is certified as the inverse of homogeneous Boehm insertion: the
    /// candidate control net is solved exactly, reinserted, and compared with
    /// every authored homogeneous control and knot. `None` means the requested
    /// knot is absent or is not exactly removable. Results are retained across
    /// clones, including negative results and geometric blockers. An active work denial
    /// blocks replay. Resource failures remain retryable.
    pub fn remove_knot(&self, knot: Real) -> crate::ExactCurveResult<Option<Self>> {
        self.remove_knot_with_policy(knot, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::remove_knot`] under an explicit predicate policy.
    pub(crate) fn remove_knot_with_policy(
        &self,
        knot: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Option<Self>>> {
        resolve_certified_operation(policy, |attempt| self.remove_knot_raw(knot, attempt))
    }

    /// Require a strict interior parameter, then look up or compute the result of exact inverse
    /// insertion.
    fn remove_knot_raw(&self, knot: Real, policy: &CurveContext) -> ExactCurveResult<Option<Self>> {
        resolve_bounded_cached_result(
            &self.data.knot_removals,
            knot,
            MAX_RETAINED_KNOT_REMOVALS,
            policy,
            CurveOperation2::KnotRemoval,
            CurveFamily2::Nurbs,
            |retained_knot, attempt| {
                validate_strict_interior(
                    self,
                    retained_knot,
                    CurveOperation2::KnotRemoval,
                    attempt,
                )?;
                self.remove_knot_uncached_with_policy(retained_knot.clone(), attempt)
            },
        )
    }

    /// Reject degree reduction and resolve the local elevated spans for this target degree and
    /// policy.
    fn degree_elevation_with_policy(
        &self,
        target_degree: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<NurbsDegreeElevation2> {
        if target_degree < self.degree() {
            return Err(ExactCurveError::invalid(
                CurveOperation2::DegreeElevation,
                CurveFamily2::Nurbs,
                CurveError::InvalidDegreeElevation,
            ));
        }
        resolve_bounded_cached_result(
            &self.data.degree_elevations,
            target_degree,
            MAX_RETAINED_DEGREE_ELEVATIONS,
            policy,
            CurveOperation2::DegreeElevation,
            CurveFamily2::Nurbs,
            |retained_degree, attempt| self.degree_elevation_uncached(*retained_degree, attempt),
        )
    }

    /// Returns an exact NURBS carrier elevated to `target_degree`.
    ///
    /// Every rational Bezier span is elevated homogeneously, adjacent span
    /// scales are aligned, and inverse knot insertion removes the extraction
    /// knots needed to restore the source continuity order. The resulting
    /// NURBS preserves the authored parameter domain, periodicity, source, and
    /// parameterized image. Clones share cached results under the evaluation
    /// policy. Refusal of the elevated span list, shared owner, control
    /// net, knot vector or removal schedule reports
    /// [`UncertaintyReason::StorageUnavailable`]. A retry can reuse
    /// completed spans without observing a partial spline. Each source span
    /// retains the intermediate degrees used to reach the target.
    pub fn elevated_to_degree(&self, target_degree: usize) -> crate::ExactCurveResult<Self> {
        self.elevated_to_degree_with_policy(target_degree, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::elevated_to_degree`] under an explicit predicate policy.
    pub(crate) fn elevated_to_degree_with_policy(
        &self,
        target_degree: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        if target_degree < self.degree() {
            return Err(ExactCurveError::invalid(
                CurveOperation2::DegreeElevation,
                CurveFamily2::Nurbs,
                CurveError::InvalidDegreeElevation,
            ));
        }
        resolve_certified_operation(policy, |attempt| {
            self.elevated_to_degree_raw(target_degree, attempt)
        })
    }

    /// Share the source at equal degree or retrieve the assembled elevated spline for the
    /// requested degree.
    fn elevated_to_degree_raw(
        &self,
        target_degree: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        if target_degree == self.degree() {
            require_classification(
                crate::policy::decided_after_work(()),
                CurveOperation2::DegreeElevation,
            )?;
            return Ok(self.clone());
        }
        resolve_bounded_cached_result(
            &self.data.elevated_curves,
            target_degree,
            MAX_RETAINED_DEGREE_ELEVATIONS,
            policy,
            CurveOperation2::DegreeElevation,
            CurveFamily2::Nurbs,
            |retained_degree, attempt| self.elevated_to_degree_uncached(*retained_degree, attempt),
        )
    }

    /// Elevate each extracted rational span on the unit interval and pair it with the original
    /// source knots.
    fn degree_elevation_uncached(
        &self,
        target_degree: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<NurbsDegreeElevation2> {
        let decomposition =
            self.bezier_decomposition_for_operation(policy, CurveOperation2::DegreeElevation)?;
        let operation = CurveOperation2::DegreeElevation;
        let spans = storage::collect_exact(decomposition.spans().iter().enumerate().map(
            |(span_index, source_span)| -> ExactCurveResult<_> {
                let curve = source_span
                    .curve()
                    .elevated_to_degree(target_degree)
                    .map_err(remap_degree_elevation_error)?;
                let (parameter_start, parameter_end) = source_span.knot_interval();
                Ok(NurbsElevatedBezierSpan2 {
                    span_index,
                    parameter_start: parameter_start.clone(),
                    parameter_end: parameter_end.clone(),
                    curve,
                })
            },
        ))?;
        let spans = require_classification(spans, operation)?;
        Ok(NurbsDegreeElevation2 {
            source_degree: self.degree(),
            target_degree,
            spans: require_classification(storage::share_slice(spans), operation)?,
        })
    }

    /// Checks the contiguous control and knot arrays needed before inverse knot
    /// removal. At degree `d`, `n` spans share a net of `n*d+1` controls plus one
    /// extra at each discontinuity. The knot vector adds `d+1` entries.
    fn check_elevated_net_capacity(
        &self,
        degree: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<()> {
        let max_controls = ((isize::MAX as usize) / size_of::<HomogeneousControl2>()).min(
            ((isize::MAX as usize) / size_of::<Real>()).saturating_sub(degree.saturating_add(1)),
        );
        // There are at most as many nonempty knot spans as source controls.
        // Ordinary targets therefore need no decomposition or knot decisions here.
        if self
            .homogeneous_controls()
            .len()
            .saturating_mul(degree.saturating_add(1))
            <= max_controls
        {
            return Ok(());
        }
        let unavailable = || {
            ExactCurveError::blocked(
                CurveOperation2::DegreeElevation,
                CurveFamily2::Nurbs,
                UncertaintyReason::StorageUnavailable,
            )
        };
        if degree >= max_controls {
            return Err(unavailable());
        }
        let spans = self
            .bezier_decomposition_for_operation(policy, CurveOperation2::DegreeElevation)?
            .spans();
        let minimum = spans.len().saturating_mul(degree).saturating_add(1);
        let mut extra = max_controls.checked_sub(minimum).ok_or_else(unavailable)?;
        if extra >= spans.len() - 1 {
            return Ok(());
        }
        for span in &spans[1..] {
            let multiplicity = require_classification(
                crate::bspline::knot_multiplicity(self.knots(), span.knot_interval().0, policy),
                CurveOperation2::DegreeElevation,
            )?;
            if multiplicity == self.degree() + 1 {
                extra = extra.checked_sub(1).ok_or_else(unavailable)?;
            }
        }
        Ok(())
    }

    /// Check assembly dimensions, join elevated spans and remove their excess knots. Required
    /// inverse insertions must all succeed.
    fn elevated_to_degree_uncached(
        &self,
        target_degree: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        self.check_elevated_net_capacity(target_degree, policy)?;
        let elevation = self.degree_elevation_with_policy(target_degree, policy)?;
        let spans = elevation
            .spans()
            .iter()
            .map(|span| (&span.parameter_start, &span.parameter_end, span.curve()));
        let (mut elevated, removable_knots) = self.assemble_spans(
            spans,
            target_degree,
            CurveOperation2::DegreeElevation,
            policy,
        )?;
        for (knot, removal_count) in removable_knots {
            for _ in 0..removal_count {
                elevated = elevated
                    .remove_knot_raw(knot.clone(), policy)
                    .map_err(|error| {
                        remap_nurbs_operation(error, CurveOperation2::DegreeElevation)
                    })?
                    .ok_or_else(|| {
                        ExactCurveError::invalid(
                            CurveOperation2::DegreeElevation,
                            CurveFamily2::Nurbs,
                            CurveError::InvalidDegreeElevation,
                        )
                    })?;
            }
        }
        Ok(elevated)
    }

    /// Assemble exact spans in increasing knot order, all at `degree`.
    /// Each continuous joint shares one control after aligning projective
    /// scales. Reserve this minimum net first, then check growth for jumps
    /// without moving multiplicity tests ahead of endpoint decisions.
    ///
    /// Elevation checks endpoint agreement, keeps periodicity and records
    /// the knot removals needed to restore the source continuity. Clamping
    /// keeps the Bézier break multiplicities on a nonperiodic chart.
    /// Refused buffers cannot publish a partial spline.
    fn assemble_spans<'a>(
        &self,
        mut spans: impl ExactSizeIterator<Item = (&'a Real, &'a Real, &'a RationalBezier2)>,
        degree: usize,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<(Self, Vec<(Real, usize)>)> {
        let elevating = operation == CurveOperation2::DegreeElevation;
        let count = spans.len();
        let (start, mut end, mut previous) = spans.next().ok_or_else(|| {
            ExactCurveError::invalid(operation, CurveFamily2::Nurbs, CurveError::InvalidBSpline)
        })?;
        let minimum = count.saturating_mul(degree).saturating_add(1);
        let mut controls = require_classification(storage::workspace(minimum), operation)?;
        controls.extend_from_slice(previous.homogeneous_controls());
        let mut knots = require_classification(
            storage::workspace(minimum.saturating_add(degree + 1)),
            operation,
        )?;
        knots.resize(degree + 1, start.clone());
        let mut removals = if elevating {
            require_classification(storage::workspace(count - 1), operation)?
        } else {
            Vec::new()
        };
        for (knot, next_end, curve) in spans {
            let multiplicity = require_classification(
                crate::bspline::knot_multiplicity(self.knots(), knot, policy),
                operation,
            )?;
            let discontinuous = multiplicity == self.degree() + 1;
            let next = curve.homogeneous_controls();
            let added = degree + usize::from(discontinuous);
            require_classification(storage::reserve_for_append(&mut controls, added), operation)?;
            if discontinuous {
                controls.extend_from_slice(next);
            } else {
                if elevating {
                    exact_points_equal(previous.end(), curve.start(), operation, policy)?;
                }
                let scale = (controls.last().expect("nonempty span").weight() / next[0].weight())
                    .map_err(|cause| {
                    ExactCurveError::invalid(operation, CurveFamily2::Nurbs, cause.into())
                })?;
                controls.extend(next.iter().skip(1).map(|control| control.scaled(&scale)));
            }
            require_classification(storage::reserve_for_append(&mut knots, added), operation)?;
            knots.extend(std::iter::repeat_n(knot.clone(), added));
            if elevating {
                removals.push((knot.clone(), self.degree().saturating_sub(multiplicity)));
            }
            previous = curve;
            end = next_end;
        }
        require_classification(
            storage::reserve_for_append(&mut knots, degree + 1),
            operation,
        )?;
        knots.extend(std::iter::repeat_n(end.clone(), degree + 1));
        let periodicity = if elevating {
            self.periodicity().clone()
        } else {
            SplinePeriodicity2::NonPeriodic
        };
        let curve = Self::from_homogeneous_raw(degree, controls, knots, periodicity, policy)
            .map_err(|error| remap_nurbs_operation(error, operation))?;
        Ok((curve, removals))
    }

    /// Preserve known endpoints during homogeneous insertion. Return `None` when every
    /// requested knot was already saturated and the caller can share the source.
    fn insert_knots_uncached_with_policy(
        &self,
        knots: &[Real],
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Self>> {
        let operation = CurveOperation2::KnotInsertion;
        let Some((retained, _)) =
            exact_value(self.data.retained.insert_knots(knots, policy), operation)?
        else {
            return Ok(None);
        };
        Self::from_retained(
            retained,
            Some((self.start().clone(), self.end().clone())),
            policy,
        )
        .map_err(|error| remap_nurbs_operation(error, operation))
        .map(Some)
    }

    /// Use the inverse insertion proof and carry the existing endpoints into a successfully
    /// reduced net.
    fn remove_knot_uncached_with_policy(
        &self,
        knot: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Self>> {
        let retained = exact_value(
            self.data.retained.remove_knot(knot, policy),
            CurveOperation2::KnotRemoval,
        )?;
        retained
            .map(|retained| {
                Self::from_retained(
                    retained,
                    Some((self.start().clone(), self.end().clone())),
                    policy,
                )
                .map_err(|error| remap_nurbs_operation(error, CurveOperation2::KnotRemoval))
            })
            .transpose()
    }

    /// Splits this NURBS exactly at a strict interior knot-domain parameter.
    /// Both nonperiodic children keep the original parameter scale. A
    /// discontinuous knot has distinct one-sided controls. Failure to store
    /// either child returns a subdivision error without publishing a prefix.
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

    /// Refine a strict interior parameter to Bézier multiplicity and form two nonperiodic
    /// children. At full discontinuity each child retains its own endpoint control.
    pub(crate) fn split_at_raw(
        &self,
        parameter: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<(Self, Self)> {
        validate_strict_interior_parameter(self, &parameter, policy)?;
        let operation = CurveOperation2::Subdivision;
        let degree = self.degree();
        let mut request = require_classification(storage::workspace(degree), operation)?;
        request.resize(degree, parameter.clone());
        let refined = self
            .insert_knots_raw(request, policy)
            .map_err(|error| remap_nurbs_operation(error, operation))?;

        // Keep the scan in source order. Only the boundaries of the
        // contiguous run are needed to select the two control nets.
        let ordering = || {
            ExactCurveError::blocked(operation, CurveFamily2::Nurbs, UncertaintyReason::Ordering)
        };
        let mut run = None;
        for (index, knot) in refined.knots().iter().enumerate() {
            if crate::classify::compare_reals(knot, &parameter, policy).ok_or_else(ordering)?
                == std::cmp::Ordering::Equal
            {
                let (_, end) = run.get_or_insert((index, index));
                if *end != index {
                    return Err(ordering());
                }
                *end += 1;
            }
        }
        let (first, end) = run.ok_or_else(ordering)?;
        if end - first != degree && end - first != degree + 1 {
            return Err(ordering());
        }
        // At multiplicity degree the two slices share one control. At
        // degree + 1 they meet without sharing a control.
        let right_start = end - 1 - degree;
        let child = |controls: &[HomogeneousControl2], prefix: &[Real], suffix: &[Real]| {
            // A child has controls.len() + degree + 1 knots. Its clamped
            // boundary replaces the whole equal run, including at a jump.
            let mut knots =
                require_classification(storage::workspace(controls.len() + degree + 1), operation)?;
            knots.extend_from_slice(prefix);
            knots.extend(std::iter::repeat_n(parameter.clone(), degree + 1));
            knots.extend_from_slice(suffix);
            Self::from_homogeneous_raw(
                degree,
                require_classification(storage::copy(controls), operation)?,
                knots,
                SplinePeriodicity2::NonPeriodic,
                policy,
            )
            .map_err(|error| remap_nurbs_operation(error, operation))
        };
        let controls = refined.homogeneous_controls();
        let left = child(&controls[..first], &refined.knots()[..first], &[])?;
        let right = child(&controls[right_start..], &[], &refined.knots()[end..])?;
        Ok((left, right))
    }

    /// Returns an exact NURBS subcurve over an ordered source-parameter range.
    ///
    /// A full-domain request can reuse the source. A proper trim preserves the
    /// original parameter values and reports an invalid range for reversed or equal limits.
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

    /// Keep the left child at the requested end, then the right child at the requested start.
    /// Reuse any uncut endpoint and keep the authored parameter values.
    pub(crate) fn subcurve_raw(
        &self,
        start: Real,
        end: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        validate_subcurve_range(self, &start, &end, policy)?;
        let (domain_start, domain_end) = self.parameter_domain();
        let starts_at_domain = crate::classify::compare_reals(&start, domain_start, policy)
            == Some(std::cmp::Ordering::Equal);
        let ends_at_domain = crate::classify::compare_reals(&end, domain_end, policy)
            == Some(std::cmp::Ordering::Equal);
        if starts_at_domain && ends_at_domain {
            return Ok(self.clone());
        }
        let through_end = if ends_at_domain {
            self.clone()
        } else {
            self.split_at_raw(end, policy)?.0
        };
        if starts_at_domain {
            Ok(through_end)
        } else {
            Ok(through_end.split_at_raw(start, policy)?.1)
        }
    }

    /// Returns an exact finite subcurve in clamped piecewise-Bézier NURBS form.
    ///
    /// This is the topology-ingestion form for a range cut from an unclamped or
    /// periodic carrier. It preserves the source parameter interval and exact
    /// rational image while replacing irrelevant exterior knots with clamped
    /// endpoints. Continuous spans share one endpoint control; fully repeated
    /// discontinuous knots preserve both one-sided controls and weights. No
    /// fitting, sampling, or endpoint-only reconstruction is involved.
    /// A refused control or knot row blocks subdivision with
    /// [`UncertaintyReason::StorageUnavailable`].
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

    /// Trim to the requested range, then retain an already clamped nonperiodic carrier or rebuild
    /// it from exact spans.
    pub(crate) fn clamped_subcurve_raw(
        &self,
        start: Real,
        end: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        validate_subcurve_range(self, &start, &end, policy)?;
        let subcurve = self.subcurve_raw(start, end, policy)?;
        if !subcurve.periodicity().is_periodic()
            && has_clamped_endpoints(
                subcurve.knots(),
                subcurve.degree(),
                subcurve.homogeneous_controls().len(),
                policy,
                CurveOperation2::Subdivision,
            )?
        {
            return Ok(subcurve);
        }
        subcurve.clamped_piecewise_bezier_form(policy)
    }

    /// Clamp the outer knots and assemble the extracted spans into a nonperiodic net, aligning
    /// projective scales only at continuous joints.
    fn clamped_piecewise_bezier_form(&self, policy: &CurveContext) -> ExactCurveResult<Self> {
        let decomposition =
            self.bezier_decomposition_for_operation(policy, CurveOperation2::Subdivision)?;
        let spans = decomposition.spans().iter().map(|span| {
            let (start, end) = span.knot_interval();
            (start, end, span.curve())
        });
        self.assemble_spans(spans, self.degree(), CurveOperation2::Subdivision, policy)
            .map(|(curve, _)| curve)
    }

    /// Returns the same NURBS image with traversal direction reversed.
    ///
    /// Controls and weights are reversed, while knots are reflected through
    /// the parameter-domain midpoint. The parameter domain is preserved exactly.
    /// Refusal of either output row reports [`UncertaintyReason::StorageUnavailable`].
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

    /// Reverse the homogeneous control order and reflect the knots about the active-domain
    /// midpoint before validating the new carrier.
    pub(crate) fn reversed_raw(&self, policy: &CurveContext) -> ExactCurveResult<Self> {
        let (start, end) = self.parameter_domain();
        let knot_sum = start + end;
        let operation = CurveOperation2::Reversal;
        let mut controls = require_classification(
            storage::workspace(self.homogeneous_controls().len()),
            operation,
        )?;
        controls.extend(self.homogeneous_controls().iter().rev().cloned());
        let mut knots = require_classification(storage::workspace(self.knots().len()), operation)?;
        knots.extend(
            self.knots()
                .iter()
                .rev()
                .map(|knot| knot_difference(&knot_sum, knot)),
        );
        Self::from_homogeneous_raw(
            self.degree(),
            controls,
            knots,
            self.periodicity().clone(),
            policy,
        )
        .map_err(|error| remap_nurbs_operation(error, CurveOperation2::Reversal))
    }

    /// Applies an exact planar similarity while retaining periodicity.
    /// Refusal of either output row reports [`UncertaintyReason::StorageUnavailable`].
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

    /// Apply the affine matrix to weighted coordinate numerators, multiplying translation by each
    /// weight. Keep the weights, knots and periodicity.
    pub(crate) fn transform_similarity_raw(
        &self,
        transform: &Similarity2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let (a, b, d, e, xoff, yoff) = transform.affine_components();
        let operation = CurveOperation2::Transformation;
        let mut controls = require_classification(
            storage::workspace(self.homogeneous_controls().len()),
            operation,
        )?;
        controls.extend(self.homogeneous_controls().iter().map(|control| {
            HomogeneousControl2::new(
                a * control.x() + b * control.y() + xoff * control.weight(),
                d * control.x() + e * control.y() + yoff * control.weight(),
                control.weight().clone(),
            )
        }));
        Self::from_homogeneous_raw(
            self.degree(),
            controls,
            require_classification(storage::copy(self.knots()), operation)?,
            self.periodicity().clone(),
            policy,
        )
        .map_err(|error| remap_nurbs_operation(error, CurveOperation2::Transformation))
    }

    /// Returns the exact active-domain start point.
    pub fn start(&self) -> &Point2 {
        &self.data.endpoints[0]
    }

    /// Returns the exact active-domain end point.
    pub fn end(&self) -> &Point2 {
        &self.data.endpoints[1]
    }

    /// Returns the shared exact homogeneous Bezier decomposition.
    #[cfg(test)]
    pub(crate) fn bezier_decomposition(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<&RationalBSplineBezierExtraction2>> {
        resolve_certified_operation(policy, |attempt| {
            self.bezier_decomposition_for_operation(attempt, CurveOperation2::BezierDecomposition)
        })
    }

    /// Borrow the policy-admissible exact extraction, preserving unresolved predicates as
    /// classified outcomes.
    pub(crate) fn bezier_decomposition_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<&RationalBSplineBezierExtraction2>> {
        resolve_cached_evaluation(&self.data.decomposition, policy, |attempt| {
            map_classified_curve_result(
                self.data.retained.extract_bezier_spans(attempt),
                CurveOperation2::BezierDecomposition,
            )
        })
    }

    /// Require a decided extraction and attribute validation failures or blockers to the consuming
    /// operation.
    fn bezier_decomposition_for_operation(
        &self,
        policy: &CurveContext,
        operation: CurveOperation2,
    ) -> ExactCurveResult<&RationalBSplineBezierExtraction2> {
        require_classification(
            self.bezier_decomposition_with_policy(policy)
                .map_err(|error| remap_nurbs_operation(error, operation))?,
            operation,
        )
    }

    /// Return the positive-width spans in knot order, each on its own local unit interval.
    ///
    /// A projectable quadratic can use the conic carrier. A projectable cubic
    /// with certified equal weights can use a polynomial cubic. All other
    /// spans, including rational lines, retain the general rational evaluator
    /// at their original degree. Unavailable span storage or a refused control
    /// projection returns a native topology blocker. A later call may reuse
    /// any previously completed decomposition.
    pub fn native_subcurves(&self) -> crate::ExactCurveResult<Vec<crate::CurveGeometry2>> {
        self.native_subcurves_with_policy(&crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::native_subcurves`] under an explicit predicate policy.
    pub(crate) fn native_subcurves_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Vec<crate::CurveGeometry2>>> {
        resolve_certified_operation(policy, |attempt| {
            let operation = CurveOperation2::NativeTopology;
            let spans = self.native_subcurves_for_operation(attempt, operation)?;
            let mut output =
                require_classification(crate::storage::workspace(spans.len()), operation)?;
            output.extend(
                spans
                    .iter()
                    .cloned()
                    .map(crate::CurveGeometry2::from_bezier),
            );
            Ok(output)
        })
    }

    /// Borrow the promoted span slice from the shared cache, propagating any unresolved
    /// decomposition predicate.
    pub(crate) fn native_subcurves_raw(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<&[BezierSubcurve2]>> {
        Ok(
            match resolve_cached_evaluation(&self.data.native_subcurves, policy, |attempt| {
                let decomposition = decided!(self.bezier_decomposition_with_policy(attempt)?, Ok);
                Ok(decomposition.native_beziers(attempt))
            })? {
                Classification::Decided(subcurves) => Classification::Decided(subcurves.as_slice()),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Require a decided native span slice and report errors in the calling operation.
    fn native_subcurves_for_operation(
        &self,
        policy: &CurveContext,
        operation: CurveOperation2,
    ) -> ExactCurveResult<&[BezierSubcurve2]> {
        require_classification(
            self.native_subcurves_raw(policy)
                .map_err(|error| remap_nurbs_operation(error, operation))?,
            operation,
        )
    }

    /// Evaluates the NURBS at an exact source-domain parameter.
    ///
    /// The exact homogeneous Bezier decomposition is retained on first use.
    /// Evaluation selects the source knot span and returns its affine point.
    /// An interior pole has no finite value. At an interior knot the two
    /// positions must agree, or the caller must select a side with [`Self::point_at_side`].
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

    /// Interpret both ends of a periodic domain as the seam. Use the requested one-sided value or
    /// require both positions to agree.
    pub(crate) fn point_at_side_raw(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Point2> {
        with_parameter_signal(parameter, CurveFamily2::Nurbs, || {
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
            require_matching_span_points(&left, &right, CurveFamily2::Nurbs, policy)?;
            return Ok(left);
        }
        self.point_at_canonical_side(parameter, side, policy)
    }

    /// Evaluates a periodic NURBS at any exactly wrappable parameter.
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

    /// Evaluates a periodic NURBS with explicit side selection at wrapped seams.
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

    /// Reduce the parameter modulo the period, preserving the side at a seam, then evaluate in the
    /// active domain.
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
            CurveFamily2::Nurbs,
            policy,
            |wrapped| self.point_on_domain(wrapped, side, policy),
        )
    }

    /// Find the containing spans on the active chart. At their common knot return the requested
    /// one-sided point or compare both coordinates.
    fn point_at_canonical_side(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Point2> {
        let decomposition =
            self.bezier_decomposition_for_operation(policy, CurveOperation2::Evaluation)?;
        let (first, last) = select_span_indices(
            decomposition.spans(),
            RationalBezierSpan2::knot_interval,
            parameter,
            CurveFamily2::Nurbs,
            policy,
        )?;
        let first_point = self.point_on_span(first.index, parameter, first.location, policy)?;
        if first.index == last.index || side == CurveParameterSide2::Left {
            return Ok(first_point);
        }
        let last_point = self.point_on_span(last.index, parameter, last.location, policy)?;
        if side == CurveParameterSide2::Right {
            return Ok(last_point);
        }
        require_matching_span_points(&first_point, &last_point, CurveFamily2::Nurbs, policy)?;
        Ok(first_point)
    }

    /// Reuse the projected endpoint at a span boundary. In the interior, map to the unit interval
    /// and evaluate the rational point under the supplied policy.
    fn point_on_span(
        &self,
        span_index: usize,
        parameter: &Real,
        location: SpanParameterLocation,
        policy: &CurveContext,
    ) -> ExactCurveResult<Point2> {
        let decomposition =
            self.bezier_decomposition_for_operation(policy, CurveOperation2::Evaluation)?;
        let span = &decomposition.spans()[span_index];
        let curve = span.curve();
        match location {
            SpanParameterLocation::Start => return Ok(curve.start().clone()),
            SpanParameterLocation::End => return Ok(curve.end().clone()),
            SpanParameterLocation::Interior => {}
        }
        let local = local_span_parameter(span, parameter)?;
        require_classification(
            curve.point_at_classified(&local, policy),
            CurveOperation2::Evaluation,
        )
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
    /// The returned vector stores orders `1..=max_order`. Each local rational
    /// Bezier derivative is scaled by the corresponding power of the inverse
    /// source-span width, preserving the authored NURBS parameterization.
    ///
    /// For a positive order at a joint, the one-sided positions and all derivatives through
    /// `max_order` must agree. Use [`Self::derivatives_at_side`] for a one-sided jet.
    /// A refused derivative row blocks evaluation with [`UncertaintyReason::StorageUnavailable`].
    /// A work stop observed after scaling blocks the entire row with
    /// [`UncertaintyReason::BudgetExhausted`]. Order zero returns an empty
    /// row after checking the parameter and selecting its spans.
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

    /// Evaluate in the authored parameter. At a periodic seam the left jet comes from the end of
    /// the period and the right jet from the start.
    pub(crate) fn derivatives_at_side_raw(
        &self,
        parameter: &Real,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveDerivative2>> {
        with_parameter_signal(parameter, CurveFamily2::Nurbs, || {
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
                    CurveFamily2::Nurbs,
                    policy,
                )?;
            }
            return matching_nurbs_derivatives(left, right, policy);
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
            CurveFamily2::Nurbs,
            policy,
            |wrapped| self.derivatives_on_domain(wrapped, max_order, side, policy),
        )
    }

    /// Select the incident knot spans, return the requested one-sided jet, or verify that the two
    /// spans agree in position and through the requested positive derivative order.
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
            decomposition.spans(),
            RationalBezierSpan2::knot_interval,
            parameter,
            CurveFamily2::Nurbs,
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
            let spans = decomposition.spans();
            require_matching_span_points(
                spans[first.index].curve().end(),
                spans[last.index].curve().start(),
                CurveFamily2::Nurbs,
                policy,
            )?;
        }
        matching_nurbs_derivatives(first_derivatives, last_derivatives, policy)
    }

    /// Use the local rational derivative kernel, then multiply derivative k by the inverse
    /// knot-span width to the power k. Poll shared work before returning
    /// even a one-element row whose allocation completed during cancellation.
    fn derivatives_on_span(
        &self,
        span_index: usize,
        parameter: &Real,
        max_order: usize,
        location: SpanParameterLocation,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveDerivative2>> {
        let decomposition =
            self.bezier_decomposition_for_operation(policy, CurveOperation2::Evaluation)?;
        let span = &decomposition.spans()[span_index];
        let local = match location {
            SpanParameterLocation::Start => Real::zero(),
            SpanParameterLocation::End => Real::one(),
            SpanParameterLocation::Interior => local_span_parameter(span, parameter)?,
        };
        let rational_span = span.curve();
        let mut local_derivatives = if max_order == 1 {
            let first = require_classification(
                rational_span.derivative_at_classified(&local, policy),
                CurveOperation2::Evaluation,
            )?;
            require_classification(storage::singleton(first), CurveOperation2::Evaluation)?
        } else {
            require_classification(
                rational_span.derivatives_at_classified(&local, max_order, policy),
                CurveOperation2::Evaluation,
            )?
        };
        let (start, end) = span.knot_interval();
        let inverse_width = (Real::one() / parameter_difference(end, start)).map_err(|cause| {
            ExactCurveError::invalid(
                CurveOperation2::Evaluation,
                CurveFamily2::Nurbs,
                cause.into(),
            )
        })?;
        let mut scale = Real::one();
        for derivative in &mut local_derivatives {
            scale *= &inverse_width;
            *derivative = derivative.scaled(&scale);
        }
        require_classification(
            crate::policy::decided_after_work(local_derivatives),
            CurveOperation2::Evaluation,
        )
    }

    /// Compare the two finite endpoint coordinates for a periodic carrier. Report an invalid seam
    /// on proved mismatch or a blocker on unresolved equality.
    fn validate_periodic_seam(&self, policy: &CurveContext) -> ExactCurveResult<()> {
        if !self.periodicity().is_periodic() {
            return Ok(());
        }
        match (
            crate::classify::compare_reals(self.start().x(), self.end().x(), policy),
            crate::classify::compare_reals(self.start().y(), self.end().y(), policy),
        ) {
            (Some(std::cmp::Ordering::Equal), Some(std::cmp::Ordering::Equal)) => Ok(()),
            (Some(_), Some(_)) => Err(ExactCurveError::invalid(
                CurveOperation2::Construction,
                CurveFamily2::Nurbs,
                CurveError::PeriodicSplineSeamMismatch,
            )),
            _ => Err(ExactCurveError::blocked(
                CurveOperation2::Construction,
                CurveFamily2::Nurbs,
                UncertaintyReason::RealSign,
            )),
        }
    }

    /// Test either active endpoint on a periodic carrier. An unresolved comparison can block when
    /// neither endpoint has proved equal.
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
            (Some(std::cmp::Ordering::Equal), _) | (_, Some(std::cmp::Ordering::Equal)) => Ok(true),
            (Some(_), Some(_)) => Ok(false),
            _ => Err(ExactCurveError::blocked(
                CurveOperation2::Evaluation,
                CurveFamily2::Nurbs,
                UncertaintyReason::Ordering,
            )),
        }
    }
}

impl PartialEq for NurbsCurve2 {
    /// Compare the stored rational spline definition. Cache contents and allocation identity do
    /// not participate.
    fn eq(&self, other: &Self) -> bool {
        self.data.retained == other.data.retained
    }
}

impl NurbsDegreeElevation2 {
    /// Returns the source NURBS degree.
    #[cfg(test)]
    pub(crate) const fn source_degree(&self) -> usize {
        self.source_degree
    }

    /// Returns the exact elevated degree shared by every span.
    #[cfg(test)]
    pub(crate) const fn target_degree(&self) -> usize {
        self.target_degree
    }

    /// Returns elevated spans in source knot order.
    pub fn spans(&self) -> &[NurbsElevatedBezierSpan2] {
        &self.spans
    }
}

impl NurbsElevatedBezierSpan2 {
    /// Returns the exact source knot interval.
    #[cfg(test)]
    pub(crate) fn parameter_interval(&self) -> (&Real, &Real) {
        (&self.parameter_start, &self.parameter_end)
    }

    /// Returns the exact elevated rational Bezier curve on local `[0, 1]`.
    pub const fn curve(&self) -> &RationalBezier2 {
        &self.curve
    }
}

/// Require a decided kernel value, keeping invalid inputs and unresolved predicates distinct in
/// the operation error.
fn exact_value<T>(
    result: crate::CurveResult<Classification<T>>,
    operation: CurveOperation2,
) -> ExactCurveResult<T> {
    match result {
        Ok(Classification::Decided(value)) => Ok(value),
        Ok(Classification::Uncertain(reason)) => Err(ExactCurveError::blocked(
            operation,
            CurveFamily2::Nurbs,
            reason,
        )),
        Err(cause) => Err(ExactCurveError::invalid(
            operation,
            CurveFamily2::Nurbs,
            cause,
        )),
    }
}

/// Attribute an invalid kernel input to this NURBS operation while preserving the returned
/// classification.
fn map_classified_curve_result<T>(
    result: crate::CurveResult<Classification<T>>,
    operation: CurveOperation2,
) -> ExactCurveResult<Classification<T>> {
    result.map_err(|cause| ExactCurveError::invalid(operation, CurveFamily2::Nurbs, cause))
}

/// Turn an unresolved classification into its typed blocker for the consuming NURBS operation.
fn require_classification<T>(
    classification: Classification<T>,
    operation: CurveOperation2,
) -> ExactCurveResult<T> {
    match classification {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
            operation,
            CurveFamily2::Nurbs,
            reason,
        )),
    }
}

/// Attribute a failed span operation to NURBS degree elevation, retaining its cause or uncertainty
/// reason.
fn remap_degree_elevation_error(error: ExactCurveError) -> ExactCurveError {
    match error {
        ExactCurveError::Invalid { cause, .. } => {
            ExactCurveError::invalid(CurveOperation2::DegreeElevation, CurveFamily2::Nurbs, cause)
        }
        ExactCurveError::Blocked(blocker) => ExactCurveError::blocked(
            CurveOperation2::DegreeElevation,
            CurveFamily2::Nurbs,
            blocker.reason(),
        ),
    }
}

/// Check that a proposed split lies strictly between the active endpoints.
fn validate_strict_interior_parameter(
    curve: &NurbsCurve2,
    parameter: &Real,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    validate_strict_interior(curve, parameter, CurveOperation2::Subdivision, policy)
}

/// Compare against both active endpoints. Return a parameter error outside the open interval and
/// an ordering blocker for unresolved comparisons.
fn validate_strict_interior(
    curve: &NurbsCurve2,
    parameter: &Real,
    operation: CurveOperation2,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    let (start, end) = curve.parameter_domain();
    match (
        crate::classify::compare_reals(start, parameter, policy),
        crate::classify::compare_reals(parameter, end, policy),
    ) {
        (Some(std::cmp::Ordering::Less), Some(std::cmp::Ordering::Less)) => Ok(()),
        (Some(_), Some(_)) => Err(ExactCurveError::invalid(
            operation,
            CurveFamily2::Nurbs,
            CurveError::InvalidCurveParameter,
        )),
        _ => Err(ExactCurveError::blocked(
            operation,
            CurveFamily2::Nurbs,
            UncertaintyReason::Ordering,
        )),
    }
}

/// On the validated nondecreasing knot vector, compare each outer knot to its corresponding active
/// endpoint to test clamping at both ends.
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
            knots.last().expect("validated NURBS has knots"),
            &knots[control_count],
            policy,
        ),
    ) {
        (Some(std::cmp::Ordering::Equal), Some(std::cmp::Ordering::Equal)) => Ok(true),
        (Some(_), Some(_)) => Ok(false),
        _ => Err(ExactCurveError::blocked(
            operation,
            CurveFamily2::Nurbs,
            UncertaintyReason::Ordering,
        )),
    }
}

/// Require an increasing nonempty trim within the closed active domain, allowing either original
/// endpoint.
fn validate_subcurve_range(
    curve: &NurbsCurve2,
    start: &Real,
    end: &Real,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    let (domain_start, domain_end) = curve.parameter_domain();
    match (
        crate::classify::compare_reals(domain_start, start, policy),
        crate::classify::compare_reals(start, end, policy),
        crate::classify::compare_reals(end, domain_end, policy),
    ) {
        (
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal),
            Some(std::cmp::Ordering::Less),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal),
        ) => Ok(()),
        (Some(_), Some(_), Some(_)) => Err(ExactCurveError::invalid(
            CurveOperation2::Subdivision,
            CurveFamily2::Nurbs,
            CurveError::InvalidCurveRange,
        )),
        _ => Err(ExactCurveError::blocked(
            CurveOperation2::Subdivision,
            CurveFamily2::Nurbs,
            UncertaintyReason::Ordering,
        )),
    }
}

/// Verify that adjacent elevated span endpoints coincide before sharing one homogeneous control.
fn exact_points_equal(
    first: &Point2,
    second: &Point2,
    operation: CurveOperation2,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    match (
        crate::classify::compare_reals(first.x(), second.x(), policy),
        crate::classify::compare_reals(first.y(), second.y(), policy),
    ) {
        (Some(std::cmp::Ordering::Equal), Some(std::cmp::Ordering::Equal)) => Ok(()),
        (Some(_), Some(_)) => Err(ExactCurveError::invalid(
            operation,
            CurveFamily2::Nurbs,
            CurveError::InvalidDegreeElevation,
        )),
        _ => Err(ExactCurveError::blocked(
            operation,
            CurveFamily2::Nurbs,
            UncertaintyReason::RealSign,
        )),
    }
}

/// Preserve the underlying error and family while attributing a failed nested operation to the
/// caller.
fn remap_nurbs_operation(error: ExactCurveError, operation: CurveOperation2) -> ExactCurveError {
    error.with_operation(operation)
}

/// Compare both coordinates through every requested order and return the first jet on agreement.
/// Differing values require an explicit side.
fn matching_nurbs_derivatives(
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
            (Some(std::cmp::Ordering::Equal), Some(std::cmp::Ordering::Equal)) => {}
            (Some(_), Some(_)) => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    CurveFamily2::Nurbs,
                    UncertaintyReason::Boundary,
                ));
            }
            _ => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    CurveFamily2::Nurbs,
                    UncertaintyReason::RealSign,
                ));
            }
        }
    }
    Ok(first)
}

/// Map the authored parameter affinely to the local unit interval using the nonempty knot-span
/// width. Compute the width before the displacement. A lower knot of
/// one permits both integer differences to reuse published values.
fn local_span_parameter(span: &RationalBezierSpan2, parameter: &Real) -> ExactCurveResult<Real> {
    let (start, end) = span.knot_interval();
    let width = parameter_difference(end, start);
    (parameter_difference(parameter, start) / width).map_err(|cause| {
        ExactCurveError::invalid(
            CurveOperation2::Evaluation,
            CurveFamily2::Nurbs,
            cause.into(),
        )
    })
}

/// Guard the 64-bit storage costs of the public handle and its shared state.
#[cfg(all(test, target_pointer_width = "64"))]
mod layout_tests {
    use super::{NurbsCurve2, NurbsData2};

    /// Check the pointer-sized handle and the size of the shared data including its cache slots.
    #[test]
    fn nurbs_carrier_keeps_compact_policy_aware_storage() {
        assert_eq!(core::mem::size_of::<NurbsCurve2>(), 8);
        assert_eq!(core::mem::size_of::<NurbsData2>(), 456);
    }
}

/// Exercise borrowing of the retained native representation across repeated topology requests.
#[cfg(test)]
mod native_span_cache_tests {
    use crate::{CurveContext, NurbsCurve2, Point2, Real};

    /// Require two successive strict queries to borrow the same two-span allocation.
    #[test]
    fn native_spans_are_promoted_once_and_borrowed() {
        let p = |x, y| Point2::new(Real::from(x), Real::from(y));
        let curve = NurbsCurve2::try_new_with_policy(
            3,
            vec![p(0, 0), p(1, 3), p(3, 3), p(5, 3), p(6, 0)],
            [1, 2, 4, 8, 16].map(Real::from).to_vec(),
            [0, 0, 0, 0, 1, 2, 2, 2, 2].map(Real::from).to_vec(),
            &CurveContext::STRICT,
        )
        .unwrap()
        .into_value();
        let first =
            crate::tests::decided(curve.native_subcurves_raw(&CurveContext::STRICT).unwrap());
        let second =
            crate::tests::decided(curve.native_subcurves_raw(&CurveContext::STRICT).unwrap());
        assert_eq!(first.len(), 2);
        assert!(std::ptr::eq(first, second));
    }
}

/// Exercise construction, side selection, periodic replay and exact edits through the modeling
/// API.
#[cfg(test)]
mod api_tests;

/// Exercise checked insertion, cache publication and child construction.
#[cfg(test)]
mod insertion_tests;
