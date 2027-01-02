//! Exact polynomial and rational B-spline span extraction.
//!
//! Private control-net definitions for the retained polynomial spline and NURBS
//! curves. Authored controls, weights, and knots remain exact [`Real`] data;
//! Boehm knot insertion produces replayable Bezier extraction evidence.

use std::cmp::Ordering;
use std::sync::OnceLock;

use crate::rational_bezier_general::{project_control_net, project_homogeneous};
use crate::{HomogeneousControl2, storage};

use hyperreal::Real;

use crate::classify::{compare_reals, is_zero};
use crate::{
    BezierSubcurve2, Classification, CubicBezier2, CurveContext, CurveError, CurveResult, Point2,
    QuadraticBezier2, RationalBezier2, RationalQuadraticBezier2, SplinePeriodicity2,
    UncertaintyReason,
};

/// Exact polynomial B-spline curve in the plane.
///
/// Extraction accepts any positive degree. Linear, quadratic, and cubic spans
/// use specialized polynomial carriers; higher-degree spans use exact general
/// Beziers with unit weights, without approximation or degree reduction.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PolynomialBSplineCurve2 {
    /// Polynomial degree shared by the active knot spans.
    degree: usize,
    /// Planar de Boor controls in the authored parameter order.
    control_points: Vec<Point2>,
    /// Expanded nondecreasing knots, including exterior knots and repetitions.
    knots: Vec<Real>,
    /// Finite-domain or periodic interpretation validated against the active knot width.
    periodicity: SplinePeriodicity2,
}

/// Exact Bezier extraction evidence for one polynomial B-spline.
///
/// The evidence keeps both the refined knot/control data and the emitted Bezier
/// spans so callers can audit the exact knot-insertion construction rather than
/// treating span conversion as an opaque adapter.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PolynomialBSplineBezierExtraction2 {
    /// Source degree before conversion to native Bézier representations.
    degree: usize,
    /// Planar control net after raising the active break multiplicities.
    refined_control_points: Vec<Point2>,
    /// Knot vector after the recorded Boehm insertions.
    refined_knots: Vec<Real>,
    /// One evaluable curve per positive knot interval, in traversal order.
    spans: Vec<BezierSubcurve2>,
    /// Global parameter interval paired with each locally parameterized span.
    intervals: Vec<(Real, Real)>,
    /// Number of effective insertions used to reach the extracted control net.
    inserted_knot_count: usize,
}

/// Exact rational B-spline/NURBS curve in the plane.
///
/// One homogeneous control net represents every positive degree. Knot insertion,
/// removal, and Bezier extraction preserve these coefficients directly, including
/// zero or mixed control weights. An affine control view is available only when
/// every control can be projected to a finite point.
#[derive(Clone, Debug)]
pub(crate) struct RationalBSplineCurve2 {
    /// Common homogeneous spline degree on the active domain.
    degree: usize,
    /// Authoritative weighted coordinate numerators and denominators in source order.
    homogeneous_controls: Vec<HomogeneousControl2>,
    /// Authored affine points or the first complete strictly certified projection.
    affine_control_points: OnceLock<Vec<Point2>>,
    /// Expanded knots defining the basis and the parameterization.
    knots: Vec<Real>,
    /// Finite-domain or periodic semantics carried into knot edits.
    periodicity: SplinePeriodicity2,
}

impl PartialEq for RationalBSplineCurve2 {
    /// Compare the defining degree, homogeneous net, knots and periodicity independently of
    /// cached projections.
    fn eq(&self, other: &Self) -> bool {
        self.degree == other.degree
            && self.homogeneous_controls == other.homogeneous_controls
            && self.knots == other.knots
            && self.periodicity == other.periodicity
    }
}

/// Exact rational Bezier extraction evidence for a retained NURBS curve.
///
/// The refined homogeneous control net and knot vector record exact insertion.
/// Each extracted span retains a shared rational Bezier evaluator and its source
/// knot interval; specialization to a conic or polynomial is optional.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RationalBSplineBezierExtraction2 {
    /// Original homogeneous degree shared by the extracted spans.
    degree: usize,
    /// Projective controls after refinement at all active breaks.
    refined_homogeneous_controls: Vec<HomogeneousControl2>,
    /// Expanded refined knots, including repeated breaks and inactive exterior knots.
    refined_knots: Vec<Real>,
    /// Locally parameterized rational spans with their source intervals.
    spans: Vec<RationalBezierSpan2>,
    /// Count of effective homogeneous knot insertions in this extraction.
    inserted_knot_count: usize,
}

/// One exact rational Bezier span extracted from a retained NURBS curve.
///
/// The evaluator owns homogeneous controls and reusable exact decisions. Its
/// local unit parameter maps to the retained source knot interval.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RationalBezierSpan2 {
    /// Shared rational evaluator over the local unit interval.
    curve: RationalBezier2,
    /// Authored parameter mapped to local zero.
    knot_start: Real,
    /// Authored parameter mapped to local one.
    knot_end: Real,
}

impl PolynomialBSplineCurve2 {
    /// Constructs a polynomial B-spline of any positive degree.
    ///
    /// The knot vector must be nondecreasing, have length
    /// `control_points.len() + degree + 1`, and define a positive active domain.
    /// Clamped and unclamped knot vectors use exact comparisons through `policy`.
    pub(crate) fn try_new(
        degree: usize,
        control_points: Vec<Point2>,
        knots: Vec<Real>,
        periodicity: SplinePeriodicity2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        validate_bspline_layout(degree, control_points.len(), knots.len())?;
        match validate_nondecreasing_knots(&knots, policy)? {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        if !has_positive_span(&knots, degree, control_points.len(), policy)? {
            return Err(CurveError::InvalidBSpline);
        }
        match validate_spline_periodicity(
            &knots,
            degree,
            control_points.len(),
            &periodicity,
            policy,
        )? {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        Ok(Classification::Decided(Self {
            degree,
            control_points,
            knots,
            periodicity,
        }))
    }

    /// Returns the polynomial degree.
    pub(crate) const fn degree(&self) -> usize {
        self.degree
    }

    /// Returns the retained control net.
    pub(crate) fn control_points(&self) -> &[Point2] {
        &self.control_points
    }

    /// Returns the retained knot vector.
    pub(crate) fn knots(&self) -> &[Real] {
        &self.knots
    }

    /// Returns the retained finite or periodic spline semantics.
    pub(crate) const fn periodicity(&self) -> &SplinePeriodicity2 {
        &self.periodicity
    }

    /// Extracts exact Bezier spans, preserving arbitrary polynomial degree.
    ///
    /// Each distinct interior knot is inserted until its multiplicity equals
    /// the spline degree.  The resulting control net can then be read in
    /// Bezier blocks over each nonzero knot span.  This is Boehm knot insertion
    /// used as an exact construction, not a numeric tessellation.
    /// A storage refusal discards all partial spans and their intervals.
    pub(crate) fn extract_bezier_spans(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<PolynomialBSplineBezierExtraction2>> {
        let mut refined = BSplineWorkingCurve {
            degree: self.degree,
            control_points: decided!(storage::copy(&self.control_points), Ok),
            knots: decided!(storage::copy(&self.knots), Ok),
            inserted_knot_count: 0,
        };
        match validate_nondecreasing_knots(&refined.knots, policy)? {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        let break_knots = decided!(
            distinct_bezier_break_knots(&refined.knots, self.degree, policy)?,
            Ok
        );
        for knot in break_knots {
            loop {
                let multiplicity = decided!(knot_multiplicity(&refined.knots, &knot, policy), Ok);
                if multiplicity >= self.degree {
                    break;
                }
                match refined.insert_knot(knot.clone(), policy)? {
                    Classification::Decided(()) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        }
        extract_refined_bezier_spans(refined, policy)
    }
}

impl PolynomialBSplineBezierExtraction2 {
    /// Returns the exact refined knot vector after knot insertion.
    #[cfg(test)]
    pub(crate) fn refined_knots(&self) -> &[Real] {
        &self.refined_knots
    }

    /// Materialize the public geometry variants for tests of span
    /// promotion. Production consumers borrow the native spans directly.
    #[cfg(test)]
    pub(crate) fn spans(&self) -> Vec<crate::CurveGeometry2> {
        self.spans
            .iter()
            .cloned()
            .map(crate::CurveGeometry2::from_bezier)
            .collect()
    }

    /// Borrow local Bézier spans in knot order without constructing public geometry handles.
    pub(crate) fn native_spans(&self) -> &[BezierSubcurve2] {
        &self.spans
    }

    /// Returns source knot intervals corresponding one-to-one with the spans.
    pub fn intervals(&self) -> &[(Real, Real)] {
        &self.intervals
    }

    /// Returns the source spline degree.
    #[cfg(test)]
    pub(crate) const fn degree(&self) -> usize {
        self.degree
    }

    /// Returns how many knots were inserted to produce the Bezier form.
    #[cfg(test)]
    pub(crate) const fn inserted_knot_count(&self) -> usize {
        self.inserted_knot_count
    }
}

impl RationalBSplineCurve2 {
    /// Constructs a rational B-spline/NURBS curve of degree one or higher.
    ///
    /// The control and weight arrays must have equal length, every authored
    /// weight must be certified nonzero, and the knot vector must be
    /// nondecreasing with `control_points.len() + degree + 1` entries. For
    /// controls at infinity, use [`Self::from_homogeneous_controls`].
    pub(crate) fn try_new(
        degree: usize,
        control_points: Vec<Point2>,
        weights: Vec<Real>,
        knots: Vec<Real>,
        periodicity: SplinePeriodicity2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        validate_bspline_layout(degree, control_points.len(), knots.len())?;
        if control_points.len() != weights.len() {
            return Err(CurveError::InvalidBSpline);
        }
        for weight in &weights {
            match is_zero(weight, policy) {
                Some(false) => {}
                Some(true) => return Err(CurveError::ZeroRationalBezierWeight),
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
        let controls = decided!(
            HomogeneousControl2::lift_affine_net(&control_points, &weights),
            Ok
        );
        Ok(
            Self::from_homogeneous_controls(degree, controls, knots, periodicity, policy)?.map(
                |curve| {
                    let _ = curve.affine_control_points.set(control_points);
                    curve
                },
            ),
        )
    }

    /// Retains exact homogeneous controls and the authored knot vector.
    /// Zero control weights do not imply a pole of the spline denominator.
    pub(crate) fn from_homogeneous_controls(
        degree: usize,
        controls: Vec<HomogeneousControl2>,
        knots: Vec<Real>,
        periodicity: SplinePeriodicity2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        validate_bspline_layout(degree, controls.len(), knots.len())?;
        match validate_nondecreasing_knots(&knots, policy)? {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        if !has_positive_span(&knots, degree, controls.len(), policy)? {
            return Err(CurveError::InvalidBSpline);
        }
        match validate_spline_periodicity(&knots, degree, controls.len(), &periodicity, policy)? {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        Ok(Classification::Decided(Self {
            degree,
            homogeneous_controls: controls,
            affine_control_points: OnceLock::new(),
            knots,
            periodicity,
        }))
    }

    /// Returns the retained polynomial degree.
    pub(crate) const fn degree(&self) -> usize {
        self.degree
    }

    /// Returns the authoritative homogeneous Bernstein/de Boor controls.
    pub(crate) fn homogeneous_controls(&self) -> &[HomogeneousControl2] {
        &self.homogeneous_controls
    }

    /// Project only the first and last homogeneous controls, or reuse their authored affine
    /// values. Clamping is the caller's justification for using these as spline endpoints.
    pub(crate) fn project_endpoint_controls(
        &self,
        policy: &CurveContext,
    ) -> Classification<[Point2; 2]> {
        if let Some(points) = self.affine_control_points.get() {
            return Classification::Decided([
                points[0].clone(),
                points.last().expect("validated controls").clone(),
            ]);
        }
        let first = &self.homogeneous_controls[0];
        let start = decided!(project_homogeneous(
            &first.weight,
            || [&first.x, &first.y],
            policy
        ));
        let last = self
            .homogeneous_controls
            .last()
            .expect("validated controls");
        project_homogeneous(&last.weight, || [&last.x, &last.y], policy).map(|end| [start, end])
    }

    /// Borrow or strictly project the de Boor net. Preserve the first
    /// failed projection or resource stop for geometric consumers.
    pub(crate) fn project_affine_controls(&self) -> Classification<&[Point2]> {
        project_control_net(&self.homogeneous_controls, &self.affine_control_points)
    }

    /// Returns the retained knot vector.
    pub(crate) fn knots(&self) -> &[Real] {
        &self.knots
    }

    /// Returns the retained finite or periodic spline semantics.
    pub(crate) const fn periodicity(&self) -> &SplinePeriodicity2 {
        &self.periodicity
    }

    /// Borrow the ordered request and validate the temporary homogeneous net once.
    /// Return the new net and effective count only when insertion changed the
    /// definition. An empty or saturated batch leaves ownership with the caller.
    pub(crate) fn insert_knots(
        &self,
        knots: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(Self, usize)>>> {
        if knots.is_empty() {
            return Ok(Classification::Decided(None));
        }
        let mut refined = HomogeneousBSplineWorkingCurve {
            degree: self.degree,
            controls: decided!(storage::copy(&self.homogeneous_controls), Ok),
            knots: decided!(storage::copy(&self.knots), Ok),
            inserted_knot_count: 0,
        };
        for knot in knots {
            match refined.insert_knot(knot.clone(), policy)? {
                Classification::Decided(()) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        if refined.inserted_knot_count == 0 {
            return Ok(Classification::Decided(None));
        }
        let inserted_knot_count = refined.inserted_knot_count;
        match Self::from_homogeneous_controls(
            self.degree,
            refined.controls,
            refined.knots,
            self.periodicity.clone(),
            policy,
        )? {
            Classification::Decided(curve) => {
                Ok(Classification::Decided(Some((curve, inserted_knot_count))))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Solve for a coarser homogeneous net, reinsert one occurrence, and compare the complete
    /// resulting net and knots. A proved failure to reproduce them yields no candidate.
    pub(crate) fn remove_knot(
        &self,
        knot: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Self>>> {
        let knot_index = match exact_knot_index(&self.knots, &knot, policy) {
            Classification::Decided(Some(index)) => index,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let mut coarse_knots = decided!(storage::copy(&self.knots), Ok);
        coarse_knots.remove(knot_index);
        let coarse_control_count = self.homogeneous_controls.len() - 1;
        let span = match find_insertion_span(
            &coarse_knots,
            self.degree,
            coarse_control_count,
            &knot,
            policy,
        ) {
            Classification::Decided(Some(span)) => span,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let multiplicity = decided!(knot_multiplicity(&coarse_knots, &knot, policy), Ok);
        if multiplicity >= self.degree {
            return Ok(Classification::Decided(None));
        }

        let fine_controls = &self.homogeneous_controls;
        let mut coarse_controls = decided!(storage::workspace(coarse_control_count), Ok);
        coarse_controls.resize(coarse_control_count, fine_controls[0].clone());
        let left_end = span - self.degree;
        coarse_controls[..=left_end].clone_from_slice(&fine_controls[..=left_end]);
        let blend_end = span - multiplicity;
        for index in left_end + 1..=blend_end {
            let denominator = &coarse_knots[index + self.degree] - &coarse_knots[index];
            let alpha = match (knot.clone() - &coarse_knots[index]) / denominator {
                Ok(alpha) => alpha,
                Err(_) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
            };
            coarse_controls[index] =
                coarse_controls[index - 1].inverse_lerp(&fine_controls[index], &alpha)?;
        }
        match coarse_controls[blend_end].exact_eq(&fine_controls[blend_end + 1], policy) {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        coarse_controls[blend_end + 1..].clone_from_slice(&fine_controls[blend_end + 2..]);

        let candidate = decided!(
            Self::from_homogeneous_controls(
                self.degree,
                coarse_controls,
                coarse_knots,
                self.periodicity.clone(),
                policy,
            )?,
            Ok
        );
        let replayed = match candidate.insert_knots(&[knot], policy)? {
            Classification::Decided(Some((curve, 1))) => curve,
            Classification::Decided(_) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        match rational_bspline_exact_eq(self, &replayed, policy) {
            Classification::Decided(true) => Ok(Classification::Decided(Some(candidate))),
            Classification::Decided(false) => Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Extracts retained rational Bezier spans by exact homogeneous knot insertion.
    ///
    /// Each distinct interior knot is inserted until its multiplicity equals
    /// the degree. The refined coefficients remain homogeneous; only the two
    /// endpoints of each emitted span must project to finite points.
    /// Storage refusal leaves the original knots and controls available for retry.
    pub(crate) fn extract_bezier_spans(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBSplineBezierExtraction2>> {
        let mut refined = HomogeneousBSplineWorkingCurve {
            degree: self.degree,
            controls: decided!(storage::copy(&self.homogeneous_controls), Ok),
            knots: decided!(storage::copy(&self.knots), Ok),
            inserted_knot_count: 0,
        };
        match validate_nondecreasing_knots(&refined.knots, policy)? {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        let break_knots = decided!(
            distinct_bezier_break_knots(&refined.knots, self.degree, policy)?,
            Ok
        );
        for knot in break_knots {
            loop {
                let multiplicity = decided!(knot_multiplicity(&refined.knots, &knot, policy), Ok);
                if multiplicity >= self.degree {
                    break;
                }
                match refined.insert_knot(knot.clone(), policy)? {
                    Classification::Decided(()) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        }
        extract_refined_rational_spans(refined, policy)
    }
}

impl RationalBSplineBezierExtraction2 {
    /// Returns the exact refined knot vector.
    #[cfg(test)]
    pub(crate) fn refined_knots(&self) -> &[Real] {
        &self.refined_knots
    }

    /// Returns exact rational Bezier spans in parameter order.
    pub fn spans(&self) -> &[RationalBezierSpan2] {
        &self.spans
    }

    /// Select a native representation for each positive-width interval.
    /// Refusal of the list or a projection discards all partial spans.
    pub(crate) fn native_beziers(
        &self,
        policy: &CurveContext,
    ) -> Classification<Vec<BezierSubcurve2>> {
        let mut spans = decided!(storage::workspace(self.spans.len()));
        for span in &self.spans {
            spans.push(decided!(span.native_bezier(policy)));
        }
        Classification::Decided(spans)
    }

    /// Returns the retained source degree.
    #[cfg(test)]
    pub(crate) const fn degree(&self) -> usize {
        self.degree
    }

    /// Returns the exact refined homogeneous control net.
    #[cfg(test)]
    pub(crate) fn refined_homogeneous_controls(&self) -> &[HomogeneousControl2] {
        &self.refined_homogeneous_controls
    }

    /// Returns exact native span geometry, sharing the general rational evaluator.
    #[cfg(test)]
    pub(crate) fn native_subcurves(&self, policy: &CurveContext) -> Vec<crate::CurveGeometry2> {
        self.spans
            .iter()
            .map(|span| span.native_subcurve(policy))
            .collect()
    }

    /// Returns the number of knots inserted during extraction.
    #[cfg(test)]
    pub(crate) const fn inserted_knot_count(&self) -> usize {
        self.inserted_knot_count
    }
}

impl RationalBezierSpan2 {
    /// Returns the exact homogeneous Bezier evaluator retained by this span.
    pub const fn curve(&self) -> &RationalBezier2 {
        &self.curve
    }

    /// Returns the source knot interval covered by this Bezier span.
    pub fn knot_interval(&self) -> (&Real, &Real) {
        (&self.knot_start, &self.knot_end)
    }

    /// Use projectable controls for a conic or an equal-weight cubic.
    /// Read weights directly from the retained homogeneous net. A control at
    /// infinity keeps the general evaluator, while resource refusal blocks.
    pub(crate) fn native_bezier(&self, policy: &CurveContext) -> Classification<BezierSubcurve2> {
        let strict = policy.strict_counterpart();
        if let Some(points) = decided!(crate::policy::optional_predicate(
            self.curve.project_affine_controls()
        )) {
            let controls = self.curve.homogeneous_controls();
            if self.curve.degree() == 2 {
                if let Ok(curve) = RationalQuadraticBezier2::try_new(
                    points[0].clone(),
                    points[1].clone(),
                    points[2].clone(),
                    controls[0].weight.clone(),
                    controls[1].weight.clone(),
                    controls[2].weight.clone(),
                ) {
                    return Classification::Decided(BezierSubcurve2::RationalQuadratic(curve));
                }
            } else if self.curve.degree() == 3
                && weights_are_all_equal(controls, &strict) == Classification::Decided(true)
            {
                return Classification::Decided(BezierSubcurve2::Cubic(CubicBezier2::new(
                    points[0].clone(),
                    points[1].clone(),
                    points[2].clone(),
                    points[3].clone(),
                )));
            }
        }
        Classification::Decided(BezierSubcurve2::Rational(self.curve.clone()))
    }

    /// Selects an exact polynomial/conic specialization when available.
    /// Every remaining span retains its original rational carrier and degree.
    #[cfg(test)]
    pub(crate) fn native_subcurve(&self, policy: &CurveContext) -> crate::CurveGeometry2 {
        crate::CurveGeometry2::from_bezier(crate::test_support::decided(self.native_bezier(policy)))
    }
}

/// A private copy of a planar control net under successive Boehm insertions.
#[derive(Clone, Debug)]
struct BSplineWorkingCurve {
    /// Fixed degree determining the local blend window.
    degree: usize,
    /// Refined planar controls, updated from right to left within a blend window.
    control_points: Vec<Point2>,
    /// Current expanded knots, including every effective insertion.
    knots: Vec<Real>,
    /// Count of inserted knots beyond the source knot vector.
    inserted_knot_count: usize,
}

/// Temporary homogeneous net for rational refinement, extraction and removal replay.
#[derive(Clone, Debug)]
struct HomogeneousBSplineWorkingCurve {
    /// Fixed degree of the projective basis.
    degree: usize,
    /// Weighted coordinates and weights interpolated together during insertion.
    controls: Vec<HomogeneousControl2>,
    /// Current expanded knot vector used to compute exact blend factors.
    knots: Vec<Real>,
    /// Number of effective insertions since copying the source net.
    inserted_knot_count: usize,
}

impl HomogeneousControl2 {
    /// Recover the other homogeneous control from a blend with nonzero
    /// factor t. For rational coordinates, reduce value − base·(1 − t)
    /// as a single signed product sum. In ordinary arithmetic this can
    /// publish the residual (for example 11/6) in an inline slot without
    /// linking it to the controls. Symbolic coordinates keep the ordered
    /// product and transient subtraction. Propagate division failures.
    fn inverse_lerp(&self, blended: &Self, t: &Real) -> CurveResult<Self> {
        let one_minus_t = Real::one() - t;
        let recover = |value: &Real, base: &Real| {
            let residual = if value.exact_rational_ref().is_some()
                && base.exact_rational_ref().is_some()
                && one_minus_t.exact_rational_ref().is_some()
            {
                Real::diff_of_products(value, &Real::one(), base, &one_minus_t)
            } else {
                let weighted = base * &one_minus_t;
                hyperreal::TransientArithmetic::ReuseOnly.run(|| value - &weighted)
            };
            residual / t.clone()
        };
        Ok(Self {
            x: recover(&blended.x, &self.x)?,
            y: recover(&blended.y, &self.y)?,
            weight: recover(&blended.weight, &self.weight)?,
        })
    }

    /// Compare all three homogeneous coefficients in order. Equality up to projective rescaling
    /// is insufficient for knot-removal replay.
    fn exact_eq(&self, other: &Self, policy: &CurveContext) -> Classification<bool> {
        for (first, second) in [
            (&self.x, &other.x),
            (&self.y, &other.y),
            (&self.weight, &other.weight),
        ] {
            match compare_reals(first, second, policy) {
                Some(Ordering::Equal) => {}
                Some(_) => return Classification::Decided(false),
                None => return Classification::Uncertain(UncertaintyReason::RealSign),
            }
        }
        Classification::Decided(true)
    }
}

/// Form one affine control for knot insertion or degree elevation.
/// A refused point owner releases both coordinate handles and stops
/// extraction. Scalar expressions have separate storage requirements.
fn blended_control(a: &Point2, b: &Point2, t: &Real) -> CurveResult<Point2> {
    Point2::try_from(a.affine_coordinates(b, &(Real::one() - t), t))
}

impl BSplineWorkingCurve {
    /// Raise a knot's multiplicity by one up to the degree, blending planar controls in reverse
    /// index order. Callers discard the working net on failure.
    fn insert_knot(
        &mut self,
        knot: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        let span = match find_insertion_span(
            &self.knots,
            self.degree,
            self.control_points.len(),
            &knot,
            policy,
        ) {
            Classification::Decided(Some(span)) => span,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let multiplicity = decided!(knot_multiplicity(&self.knots, &knot, policy), Ok);
        if multiplicity >= self.degree {
            return Ok(Classification::Decided(()));
        }

        let p = self.degree;
        let affected_start = span - p + 1;
        let affected_end = span - multiplicity;
        decided!(storage::reserve_for_append(&mut self.control_points, 1), Ok);
        decided!(storage::reserve_for_append(&mut self.knots, 1), Ok);
        self.control_points
            .insert(affected_end + 1, self.control_points[affected_end].clone());
        for i in (affected_start..=affected_end).rev() {
            let denominator = knot_difference(&self.knots[i + p], &self.knots[i]);
            let alpha = match knot_difference(&knot, &self.knots[i]) / denominator {
                Ok(alpha) => alpha,
                Err(_) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
            };
            self.control_points[i] =
                blended_control(&self.control_points[i - 1], &self.control_points[i], &alpha)?;
        }

        self.knots.insert(span + 1, knot);
        self.inserted_knot_count += 1;
        Ok(Classification::Decided(()))
    }
}

/// Subtract knots in the caller's mode except for an integer shifted
/// by −1. That shift can borrow a published predecessor but cannot
/// initialize a cold slot during refinement or reversal.
pub(crate) fn knot_difference(value: &Real, origin: &Real) -> Real {
    crate::point::coordinate_difference(value, origin, hyperreal::TransientArithmetic::ReuseOnly)
}

/// Form a displacement or width in an evaluation chart. Repeated
/// parameters need a stable small integer even on the first query.
/// Allow a cold slot to be filled unless the caller forbids it.
/// Refinement and reversal instead use [`knot_difference`].
pub(crate) fn parameter_difference(value: &Real, origin: &Real) -> Real {
    crate::point::coordinate_difference(
        value,
        origin,
        hyperreal::TransientArithmetic::InternIntegers,
    )
}

impl HomogeneousBSplineWorkingCurve {
    /// Perform the same Boehm refinement on all three homogeneous coordinates before projecting
    /// any point.
    fn insert_knot(
        &mut self,
        knot: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        let span =
            match find_insertion_span(&self.knots, self.degree, self.controls.len(), &knot, policy)
            {
                Classification::Decided(Some(span)) => span,
                Classification::Decided(None) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
        let multiplicity = decided!(knot_multiplicity(&self.knots, &knot, policy), Ok);
        if multiplicity >= self.degree {
            return Ok(Classification::Decided(()));
        }

        let p = self.degree;
        let affected_start = span - p + 1;
        let affected_end = span - multiplicity;
        decided!(storage::reserve_for_append(&mut self.controls, 1), Ok);
        decided!(storage::reserve_for_append(&mut self.knots, 1), Ok);
        self.controls
            .insert(affected_end + 1, self.controls[affected_end].clone());
        for i in (affected_start..=affected_end).rev() {
            let denominator = knot_difference(&self.knots[i + p], &self.knots[i]);
            let alpha = match knot_difference(&knot, &self.knots[i]) / denominator {
                Ok(alpha) => alpha,
                Err(_) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
            };
            self.controls[i] = self.controls[i - 1].lerp(&self.controls[i], &alpha);
        }

        self.knots.insert(span + 1, knot);
        self.inserted_knot_count += 1;
        Ok(Classification::Decided(()))
    }
}

/// Index and local position of an incident span in an ordered extraction.
#[derive(Clone, Copy)]
pub(crate) struct SelectedSpan {
    /// Index into the extracted list of positive-width spans.
    pub(crate) index: usize,
    /// Whether evaluation can reuse an endpoint or must compute a local parameter.
    pub(crate) location: SpanParameterLocation,
}

/// Location in a nonempty span, as established by comparison with its knot interval.
#[derive(Clone, Copy)]
pub(crate) enum SpanParameterLocation {
    /// The parameter equals the lower knot of this span.
    Start,
    /// The parameter lies strictly between this span's two knots.
    Interior,
    /// The parameter equals the upper knot of this span.
    End,
}

/// Require the two one-sided positions to agree before reporting an automatic
/// value or derivative at a knot. Distinct positions need a side even when
/// all requested derivatives coincide.
pub(crate) fn require_matching_span_points(
    left: &Point2,
    right: &Point2,
    family: crate::CurveFamily2,
    policy: &CurveContext,
) -> crate::ExactCurveResult<()> {
    let position = match (
        compare_reals(left.x(), right.x(), policy),
        compare_reals(left.y(), right.y(), policy),
    ) {
        (Some(Ordering::Equal), Some(Ordering::Equal)) => Classification::Decided(()),
        (Some(_), Some(_)) => Classification::Uncertain(UncertaintyReason::Boundary),
        _ => Classification::Uncertain(UncertaintyReason::RealSign),
    };
    crate::ExactCurveError::decided_for(
        crate::CurveOperation2::Evaluation,
        family,
        crate::policy::classification_after_work(position),
    )
}

/// Selects both incident spans from a certified, contiguous Bezier decomposition.
/// Extraction retains positive intervals in knot order. Their ends therefore
/// increase strictly, and each interior knot belongs to exactly two spans.
/// Reusing those facts avoids reclassifying every unrelated knot at evaluation.
pub(crate) fn select_span_indices<T>(
    spans: &[T],
    interval: impl Fn(&T) -> (&Real, &Real),
    parameter: &Real,
    family: crate::CurveFamily2,
    policy: &CurveContext,
) -> crate::ExactCurveResult<(SelectedSpan, SelectedSpan)> {
    let invalid = || {
        crate::ExactCurveError::invalid(
            crate::CurveOperation2::Evaluation,
            family,
            CurveError::InvalidCurveParameter,
        )
    };
    let compare = |left: &Real, right: &Real| {
        compare_reals(left, right, policy).ok_or_else(|| {
            crate::ExactCurveError::blocked(
                crate::CurveOperation2::Evaluation,
                family,
                UncertaintyReason::Ordering,
            )
        })
    };
    let (mut lower, mut upper) = (0, spans.len());
    let mut end_order = Ordering::Greater;
    while lower < upper {
        let middle = lower + (upper - lower) / 2;
        let order = compare(parameter, interval(&spans[middle]).1)?;
        if order == Ordering::Greater {
            lower = middle + 1;
        } else {
            upper = middle;
            end_order = order;
        }
    }
    if lower == spans.len() {
        return Err(invalid());
    }
    let location = if end_order == Ordering::Equal {
        SpanParameterLocation::End
    } else if lower == 0 {
        match compare(interval(&spans[0]).0, parameter)? {
            Ordering::Less => SpanParameterLocation::Interior,
            Ordering::Equal => SpanParameterLocation::Start,
            Ordering::Greater => return Err(invalid()),
        }
    } else {
        // The preceding end is below the parameter by the search invariant;
        // it is also this span's start by certified knot contiguity.
        SpanParameterLocation::Interior
    };
    let first = SelectedSpan {
        index: lower,
        location,
    };
    let last = if end_order == Ordering::Equal && lower + 1 < spans.len() {
        SelectedSpan {
            index: lower + 1,
            location: SpanParameterLocation::Start,
        }
    } else {
        first
    };
    Ok((first, last))
}

/// Require positive degree, at least degree plus one controls and exactly one order more knots
/// than controls. Reject overflow while checking dimensions.
fn validate_bspline_layout(
    degree: usize,
    control_count: usize,
    knot_count: usize,
) -> CurveResult<()> {
    let valid = degree.checked_add(1).is_some_and(|order| {
        degree > 0 && control_count >= order && control_count.checked_add(order) == Some(knot_count)
    });
    if valid {
        Ok(())
    } else {
        Err(CurveError::InvalidBSpline)
    }
}

/// Classify adjacent knots in order. Equal knots are allowed, descending knots invalidate the
/// layout, and an undecided comparison blocks it.
fn validate_nondecreasing_knots(
    knots: &[Real],
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    for pair in knots.windows(2) {
        match compare_reals(&pair[0], &pair[1], policy) {
            Some(Ordering::Less | Ordering::Equal) => {}
            Some(Ordering::Greater) => return Err(CurveError::InvalidBSpline),
            None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        }
    }
    Ok(Classification::Decided(()))
}

/// Search the active knot windows for a strictly increasing pair after nondecreasing order has
/// been validated.
fn has_positive_span(
    knots: &[Real],
    degree: usize,
    control_count: usize,
    policy: &CurveContext,
) -> CurveResult<bool> {
    for i in degree..control_count {
        if compare_reals(&knots[i], &knots[i + 1], policy) == Some(Ordering::Less) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// For a periodic carrier require a positive period equal to the active domain width. Seam
/// positions are checked by the spline carrier.
fn validate_spline_periodicity(
    knots: &[Real],
    degree: usize,
    control_count: usize,
    periodicity: &SplinePeriodicity2,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    let SplinePeriodicity2::Periodic { period } = periodicity else {
        return Ok(Classification::Decided(()));
    };
    match compare_reals(&Real::zero(), period, policy) {
        Some(Ordering::Less) => {}
        Some(_) => return Err(CurveError::InvalidPeriodicSpline),
        None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
    }
    let domain_width = parameter_difference(&knots[control_count], &knots[degree]);
    match compare_reals(&domain_width, period, policy) {
        Some(Ordering::Equal) => Ok(Classification::Decided(())),
        Some(_) => Err(CurveError::InvalidPeriodicSpline),
        None => Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
    }
}

/// Collect ordered distinct break values from both active endpoints and all intervening knots,
/// preserving any unresolved ordering.
fn distinct_bezier_break_knots(
    knots: &[Real],
    degree: usize,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<Real>>> {
    let mut result = Vec::new();
    for knot in &knots[degree..=knots.len() - degree - 1] {
        if let Some(last) = result.last() {
            match compare_reals(last, knot, policy) {
                Some(Ordering::Equal) => continue,
                Some(Ordering::Less) => {}
                Some(Ordering::Greater) => return Err(CurveError::InvalidBSpline),
                None => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
                }
            }
        }
        decided!(storage::push(&mut result, knot.clone()), Ok);
    }
    Ok(Classification::Decided(result))
}

/// Count consecutive equal knots as the difference between the upper and lower binary partition
/// indices.
pub(crate) fn knot_multiplicity(
    knots: &[Real],
    knot: &Real,
    policy: &CurveContext,
) -> Classification<usize> {
    let lower = decided!(knot_partition_point(knots, knot, false, policy));
    let upper = decided!(knot_partition_point(knots, knot, true, policy));
    Classification::Decided(upper - lower)
}

/// Compare every weight to the first under the supplied policy for the polynomial-cubic
/// specialization.
fn weights_are_all_equal(
    controls: &[HomogeneousControl2],
    policy: &CurveContext,
) -> Classification<bool> {
    let Some(first) = controls.first() else {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    };
    for control in &controls[1..] {
        match compare_reals(first.weight(), control.weight(), policy) {
            Some(Ordering::Equal) => {}
            Some(Ordering::Less | Ordering::Greater) => return Classification::Decided(false),
            None => return Classification::Uncertain(UncertaintyReason::Ordering),
        }
    }
    Classification::Decided(true)
}

/// Find the last usable span beginning at or before the proposed knot, with a separate rule for
/// insertion at the active end.
fn find_insertion_span(
    knots: &[Real],
    degree: usize,
    control_count: usize,
    knot: &Real,
    policy: &CurveContext,
) -> Classification<Option<usize>> {
    let n = control_count - 1;
    match compare_reals(knot, &knots[n + 1], policy) {
        Some(Ordering::Equal) => {
            return Classification::Decided(Some(if n + 1 < knots.len() - 1 { n + 1 } else { n }));
        }
        Some(Ordering::Less | Ordering::Greater) => {}
        None => return Classification::Uncertain(UncertaintyReason::Ordering),
    }
    let insertion = decided!(knot_partition_point(knots, knot, true, policy));
    let Some(span) = insertion.checked_sub(1) else {
        return Classification::Decided(None);
    };
    Classification::Decided((degree..=n).contains(&span).then_some(span))
}

/// Find the first knot greater than the query when including equal keys, or greater than or equal
/// to it otherwise. Unresolved ordering stops the search.
fn knot_partition_point(
    knots: &[Real],
    knot: &Real,
    include_equal: bool,
    policy: &CurveContext,
) -> Classification<usize> {
    let mut left = 0;
    let mut right = knots.len();
    while left < right {
        let middle = left + (right - left) / 2;
        match compare_reals(&knots[middle], knot, policy) {
            None => return Classification::Uncertain(UncertaintyReason::Ordering),
            Some(ordering) => match ordering {
                Ordering::Less => left = middle + 1,
                Ordering::Equal if include_equal => left = middle + 1,
                Ordering::Equal | Ordering::Greater => right = middle,
            },
        }
    }
    Classification::Decided(left)
}

/// Read a refined planar net in overlapping control blocks. Record each positive knot interval
/// alongside its native span, including linear and constant quadratic representations of
/// degree-one spans.
fn extract_refined_bezier_spans(
    refined: BSplineWorkingCurve,
    policy: &CurveContext,
) -> CurveResult<Classification<PolynomialBSplineBezierExtraction2>> {
    let mut spans = Vec::new();
    let mut intervals = Vec::new();
    let linear_half = if refined.degree == 1 {
        Some((Real::one() / Real::from(2_i8))?)
    } else {
        None
    };
    for knot_index in refined.degree..refined.control_points.len() {
        match compare_reals(
            &refined.knots[knot_index],
            &refined.knots[knot_index + 1],
            policy,
        ) {
            Some(Ordering::Less) => {}
            Some(Ordering::Equal) => continue,
            Some(Ordering::Greater) => return Err(CurveError::InvalidBSpline),
            None => {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
        }
        let start = knot_index - refined.degree;
        let controls = &refined.control_points[start..=knot_index];
        let span = match refined.degree {
            1 => {
                // Degree elevation preserves the affine source parameter.
                // Keep that construction proof so incidence and corner work
                // can use the line carrier without reconstructing its image.
                // A collapsed span remains a valid constant Bezier.
                let curve = match crate::LineSeg2::try_new(controls[0].clone(), controls[1].clone())
                {
                    Ok(line) => QuadraticBezier2::from_line_segment(line)?,
                    Err(CurveError::ZeroLengthLine) => QuadraticBezier2::new(
                        controls[0].clone(),
                        blended_control(
                            &controls[0],
                            &controls[1],
                            linear_half.as_ref().expect("linear elevation parameter"),
                        )?,
                        controls[1].clone(),
                    ),
                    Err(cause) => return Err(cause),
                };
                BezierSubcurve2::Quadratic(curve)
            }
            2 => BezierSubcurve2::Quadratic(QuadraticBezier2::new(
                controls[0].clone(),
                controls[1].clone(),
                controls[2].clone(),
            )),
            3 => BezierSubcurve2::Cubic(CubicBezier2::new(
                controls[0].clone(),
                controls[1].clone(),
                controls[2].clone(),
                controls[3].clone(),
            )),
            _ => {
                let points = decided!(storage::copy(controls), Ok);
                let mut weights = decided!(storage::workspace(controls.len()), Ok);
                weights.resize(controls.len(), Real::one());
                BezierSubcurve2::Rational(RationalBezier2::try_new(points, weights)?)
            }
        };
        decided!(storage::push(&mut spans, span), Ok);
        // The same positive knot window owns the geometry and its chart.
        decided!(
            storage::push(
                &mut intervals,
                (
                    refined.knots[knot_index].clone(),
                    refined.knots[knot_index + 1].clone(),
                )
            ),
            Ok
        );
    }
    Ok(Classification::Decided(
        PolynomialBSplineBezierExtraction2 {
            degree: refined.degree,
            refined_control_points: refined.control_points,
            refined_knots: refined.knots,
            spans,
            intervals,
            inserted_knot_count: refined.inserted_knot_count,
        },
    ))
}

/// Read homogeneous control windows at positive-width knots, reconstructing each rational span at
/// the source degree and retaining its global interval. Move the refined net
/// into the completed extraction. A refused window or span discards the whole attempt.
fn extract_refined_rational_spans(
    refined: HomogeneousBSplineWorkingCurve,
    policy: &CurveContext,
) -> CurveResult<Classification<RationalBSplineBezierExtraction2>> {
    let mut spans = Vec::new();
    for knot_index in refined.degree..refined.controls.len() {
        match compare_reals(
            &refined.knots[knot_index],
            &refined.knots[knot_index + 1],
            policy,
        ) {
            Some(Ordering::Less) => {}
            Some(Ordering::Equal) => continue,
            Some(Ordering::Greater) => return Err(CurveError::InvalidBSpline),
            None => {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
        }
        let start = knot_index - refined.degree;
        let curve = decided!(
            RationalBezier2::from_homogeneous_controls_with_policy(
                decided!(storage::copy(&refined.controls[start..=knot_index]), Ok),
                policy,
            )?,
            Ok
        );
        decided!(
            storage::push(
                &mut spans,
                RationalBezierSpan2 {
                    curve,
                    knot_start: refined.knots[knot_index].clone(),
                    knot_end: refined.knots[knot_index + 1].clone(),
                }
            ),
            Ok
        );
    }

    Ok(Classification::Decided(RationalBSplineBezierExtraction2 {
        degree: refined.degree,
        refined_homogeneous_controls: refined.controls,
        refined_knots: refined.knots,
        spans,
        inserted_knot_count: refined.inserted_knot_count,
    }))
}

/// Locate the first equal knot or prove absence by a complete scan, stopping on an unresolved
/// comparison.
fn exact_knot_index(
    knots: &[Real],
    knot: &Real,
    policy: &CurveContext,
) -> Classification<Option<usize>> {
    for (index, candidate) in knots.iter().enumerate() {
        match compare_reals(candidate, knot, policy) {
            Some(Ordering::Equal) => return Classification::Decided(Some(index)),
            Some(_) => {}
            None => return Classification::Uncertain(UncertaintyReason::Ordering),
        }
    }
    Classification::Decided(None)
}

/// Compare the representations required for inverse insertion, including dimensions, knots and
/// homogeneous coefficients.
fn rational_bspline_exact_eq(
    first: &RationalBSplineCurve2,
    second: &RationalBSplineCurve2,
    policy: &CurveContext,
) -> Classification<bool> {
    if first.degree != second.degree
        || first.homogeneous_controls.len() != second.homogeneous_controls.len()
        || first.knots.len() != second.knots.len()
        || first.periodicity != second.periodicity
    {
        return Classification::Decided(false);
    }
    for (first, second) in first.knots.iter().zip(&second.knots) {
        match compare_reals(first, second, policy) {
            Some(Ordering::Equal) => {}
            Some(_) => return Classification::Decided(false),
            None => return Classification::Uncertain(UncertaintyReason::Ordering),
        }
    }
    for (first, second) in first
        .homogeneous_controls
        .iter()
        .zip(&second.homogeneous_controls)
    {
        match first.exact_eq(second, policy) {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Classification::Decided(false),
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        }
    }
    Classification::Decided(true)
}

/// Check binary knot lookup against traversal and period validation through refinement.
#[cfg(test)]
mod tests {
    use super::*;

    /// Build an exact planar point from two small integer coordinates.
    fn point(x: i32, y: i32) -> Point2 {
        Point2::new(x.into(), y.into())
    }

    /// Supply the repeated controls used in the periodic insertion and period-validation
    /// fixtures.
    fn periodic_controls() -> Vec<Point2> {
        vec![
            point(0, 0),
            point(2, 0),
            point(2, 2),
            point(0, 2),
            point(0, 0),
            point(2, 0),
        ]
    }

    /// Supply the expanded unit-spaced knots defining the fixtures' active period.
    fn periodic_knots() -> Vec<Real> {
        (-2..=6).map(Real::from).collect()
    }

    use crate::storage::with_refused_workspace;
    use crate::test_support::{certified, decided, decided_ok, ratio};
    use crate::{
        CurveFamily2, CurveOperation2, ExactCurveError, NurbsCurve2, PolynomialSplineCurve2,
    };

    /// Only the rational coordinates can fuse a knot-removal residual.
    /// The x residual is 13/6 − 1/3 = 11/6. The symbolic y coordinate
    /// must still be recovered with the same nonzero blend factor.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn inverse_lerp_fuses_only_rational_residuals() {
        use hyperreal::dispatch_trace;

        let root = Real::from(2).sqrt().unwrap();
        let base = HomogeneousControl2::new(Real::one(), Real::zero(), Real::one());
        let blended = HomogeneousControl2::new(ratio(13, 6), root.clone(), Real::one());
        let t = ratio(2, 3);
        dispatch_trace::reset();
        let recovered = dispatch_trace::with_recording(|| base.inverse_lerp(&blended, &t)).unwrap();
        let trace = dispatch_trace::take_trace();
        assert_eq!(recovered.x(), &ratio(11, 4));
        assert_eq!(recovered.y(), &(ratio(3, 2) * root));
        assert_eq!(recovered.weight(), &Real::one());
        assert_eq!(
            trace.path_count("real", "product_sum", "diff-of-products-exact-rational"),
            2
        );
        assert_eq!(
            trace.path_count("real", "product_sum", "diff-of-products"),
            0
        );
    }

    /// The two planar nets used by selected line and weighted quadratic images
    /// must fail before publication. Retry recovers the original parameterization.
    #[test]
    fn affine_lift_storage_preserves_weights_and_validation() {
        for (xs, weights, midpoint) in [
            (vec![2, 4], vec![1, 1], 3),
            (vec![0, 2, 3], vec![2, 3, 4], 2),
        ] {
            let build = || {
                RationalBezier2::try_new(
                    xs.iter().map(|&x| point(x, 2 * x)).collect(),
                    weights.iter().copied().map(Real::from).collect(),
                )
            };
            let cause = with_refused_workspace(xs.len(), 0, build).unwrap_err();
            let op = CurveOperation2::Construction;
            let family = CurveFamily2::RationalBezier;
            assert_eq!(
                ExactCurveError::invalid(op, family, cause.clone()),
                ExactCurveError::blocked(op, family, UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(
                ExactCurveError::invalid_unattributed(op, cause),
                ExactCurveError::blocked_unattributed(op, UncertaintyReason::StorageUnavailable)
            );
            let curve = build().unwrap();
            assert_eq!(
                curve.point_at(&ratio(1, 2)).unwrap(),
                point(midpoint, 2 * midpoint)
            );
        }
        assert_eq!(
            RationalBezier2::try_new(vec![point(0, 0); 2], vec![Real::one()]).unwrap_err(),
            CurveError::InvalidRationalBezier
        );
        assert_eq!(
            RationalBezier2::try_new(vec![point(0, 0); 2], vec![Real::zero(); 2]).unwrap_err(),
            CurveError::ZeroRationalBezierWeight
        );
    }

    /// Deny the initial lift, working controls, knots, distinct breaks, span window
    /// and output list. A retry on the same source must retain the weighted chart.
    #[test]
    fn clamped_storage_refusal_never_publishes_an_empty_or_partial_cache() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let build = || {
                NurbsCurve2::try_new_with_policy(
                    2,
                    [0, 2, 3].map(|x| point(x, 2 * x)).to_vec(),
                    [2, 3, 4].map(Real::from).to_vec(),
                    [2, 2, 2, 6, 6, 6].map(Real::from).to_vec(),
                    &policy,
                )
            };
            let blocked = |op| {
                ExactCurveError::blocked(
                    op,
                    CurveFamily2::Nurbs,
                    UncertaintyReason::StorageUnavailable,
                )
            };
            assert_eq!(
                with_refused_workspace(3, 0, build).unwrap_err(),
                blocked(CurveOperation2::Construction)
            );
            let source = certified(build().unwrap());
            for (len, skip) in [(3, 0), (6, 0), (1, 0), (3, 1), (1, 1)] {
                let result =
                    with_refused_workspace(len, skip, || source.bezier_decomposition(&policy));
                assert_eq!(
                    result.unwrap_err(),
                    blocked(CurveOperation2::BezierDecomposition)
                );
            }
            let extraction = certified(source.bezier_decomposition(&policy).unwrap());
            let [span] = extraction.spans() else {
                panic!("one positive interval")
            };
            assert_eq!(span.knot_interval(), (&Real::from(2), &Real::from(6)));
            assert_eq!(
                span.curve().homogeneous_controls(),
                source.homogeneous_controls()
            );
            assert_eq!(span.curve().point_at(&ratio(1, 2)).unwrap(), point(2, 4));
            assert_eq!(source.point_at(&Real::from(4)).unwrap(), point(2, 4));
        }
    }

    /// Separate the cached native list, the strict affine projection and
    /// the caller's owned output. Retrying must recover the native conic.
    #[test]
    fn native_span_storage_refusal_keeps_the_weighted_quadratic() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = certified(
                NurbsCurve2::try_new_with_policy(
                    2,
                    [0, 2, 3].map(|x| point(x, 2 * x)).to_vec(),
                    [2, 3, 4].map(Real::from).to_vec(),
                    [2, 2, 2, 6, 6, 6].map(Real::from).to_vec(),
                    &policy,
                )
                .unwrap(),
            );
            let extraction = certified(source.bezier_decomposition(&policy).unwrap());
            let native = || source.native_subcurves_with_policy(&policy);
            for (len, skip) in [(1, 0), (3, 0), (1, 1)] {
                let result = with_refused_workspace(len, skip, native);
                assert_eq!(
                    result.unwrap_err(),
                    ExactCurveError::blocked(
                        CurveOperation2::NativeTopology,
                        CurveFamily2::Nurbs,
                        UncertaintyReason::StorageUnavailable
                    )
                );
                let cached = certified(source.bezier_decomposition(&policy).unwrap());
                assert!(std::ptr::eq(extraction, cached));
            }
            let curves = certified(native().unwrap());
            let [crate::CurveGeometry2::RationalQuadraticBezier(conic)] = curves.as_slice() else {
                panic!("expected one finite rational quadratic");
            };
            assert_eq!(conic.point_at(ratio(1, 2)).unwrap(), point(2, 4));
            assert_eq!(source.point_at(&Real::from(4)).unwrap(), point(2, 4));
        }
    }

    /// Interrupt Boehm insertion and the second span after the first was formed.
    /// Both nets must still reproduce the shared point at the interior knot.
    #[test]
    fn refinement_storage_refusals_leave_both_source_charts_reusable() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let net = || [0, 2, 4, 6].map(|x| point(x, -x)).to_vec();
            let knots = || [0, 0, 0, 1, 2, 2, 2].map(Real::from).to_vec();
            let rational = certified(
                NurbsCurve2::try_new_with_policy(2, net(), vec![Real::one(); 4], knots(), &policy)
                    .unwrap(),
            );
            let polynomial = certified(
                PolynomialSplineCurve2::try_new_with_policy(2, net(), knots(), &policy).unwrap(),
            );
            let blocked = |family| {
                ExactCurveError::blocked(
                    CurveOperation2::BezierDecomposition,
                    family,
                    UncertaintyReason::StorageUnavailable,
                )
            };
            for (len, skip) in [(4, 0), (7, 0), (1, 0), (1, 1), (1, 2), (1, 3)] {
                let denied =
                    with_refused_workspace(len, skip, || polynomial.bezier_decomposition(&policy));
                assert_eq!(
                    denied.unwrap_err(),
                    blocked(CurveFamily2::PolynomialBSpline)
                );
            }
            for (len, skip) in [(1, 1), (1, 2), (3, 1)] {
                let denied =
                    with_refused_workspace(len, skip, || rational.bezier_decomposition(&policy));
                assert_eq!(denied.unwrap_err(), blocked(CurveFamily2::Nurbs));
            }
            let a = certified(polynomial.bezier_decomposition(&policy).unwrap());
            let b = certified(rational.bezier_decomposition(&policy).unwrap());
            assert_eq!((a.inserted_knot_count(), b.inserted_knot_count()), (1, 1));
            assert_eq!((a.intervals().len(), b.spans().len()), (2, 2));
            assert_eq!(a.refined_knots(), b.refined_knots());
            assert_eq!(polynomial.point_at(&Real::one()).unwrap(), point(3, -3));
            assert_eq!(rational.point_at(&Real::one()).unwrap(), point(3, -3));
        }
    }

    /// An unclamped quadratic needs three Boehm blends to expose
    /// both endpoints. Refusing any one blocks the entire construction.
    /// A retry must recover the original active chart and both images.
    #[test]
    fn unclamped_point_owner_retry() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let build = || {
                PolynomialSplineCurve2::try_new_with_policy(
                    2,
                    vec![point(0, 0), point(2, 4), point(4, 4), point(6, 0)],
                    (0..=6).map(Real::from).collect(),
                    &policy,
                )
            };
            for skip in 0..3 {
                assert_eq!(
                    Point2::refuse_storage(skip, build).unwrap_err(),
                    ExactCurveError::blocked(
                        CurveOperation2::Construction,
                        CurveFamily2::PolynomialBSpline,
                        UncertaintyReason::StorageUnavailable
                    )
                );
            }
            // Both integer shifts must reuse published values. A private
            // predecessor here bypasses the point reservation checks.
            #[cfg(feature = "dispatch-trace")]
            let result = {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                let result = trace::with_recording(build);
                let events = trace::take_trace();
                assert_eq!(
                    events.path_count("rational", "unit-shift", "published-integer"),
                    2
                );
                result
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let result = build();
            let curve = certified(result.unwrap());
            assert_eq!(curve.parameter_domain(), (&Real::from(2), &Real::from(4)));
            assert_eq!(curve.start(), &point(1, 2));
            assert_eq!(curve.end(), &point(5, 2));
            assert_eq!(curve.point_at(&Real::from(3)).unwrap(), point(3, 4));
        }
    }

    /// Refusing either affine proof or any of the three midpoint
    /// owners must leave the degree-one spline's cache empty.
    /// The middle span is constant and needs no line evidence.
    #[test]
    fn linear_span_owner_retry() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = certified(
                PolynomialSplineCurve2::try_new_with_policy(
                    1,
                    [0, 2, 2, 6].map(|x| point(x, -x)).to_vec(),
                    [0, 0, 1, 2, 3, 3].map(Real::from).to_vec(),
                    &policy,
                )
                .unwrap(),
            );
            let query = || source.bezier_decomposition(&policy);
            for skip in 0..2 {
                assert_eq!(
                    crate::bezier::refuse_line_image(skip, query).unwrap_err(),
                    ExactCurveError::blocked(
                        CurveOperation2::BezierDecomposition,
                        CurveFamily2::PolynomialBSpline,
                        UncertaintyReason::StorageUnavailable
                    )
                );
            }
            for skip in 0..3 {
                assert_eq!(
                    Point2::refuse_storage(skip, query).unwrap_err(),
                    ExactCurveError::blocked(
                        CurveOperation2::BezierDecomposition,
                        CurveFamily2::PolynomialBSpline,
                        UncertaintyReason::StorageUnavailable
                    )
                );
            }
            let spans = certified(query().unwrap());
            assert_eq!(spans.native_spans().len(), 3);
            for (index, (a, b)) in [(0, 2), (2, 2), (2, 6)].into_iter().enumerate() {
                let BezierSubcurve2::Quadratic(q) = &spans.native_spans()[index] else {
                    panic!("expected degree elevation")
                };
                assert_eq!(q.start(), &point(a, -a));
                assert_eq!(q.end(), &point(b, -b));
                assert_eq!(q.control(), &point((a + b) / 2, -(a + b) / 2));
                assert_eq!(q.retained_exact_line_image().is_some(), a != b);
            }
            let cached = certified(query().unwrap());
            assert!(std::ptr::eq(spans, cached));
        }
    }

    /// Every quartic span needs affine points, unit weights and homogeneous
    /// triples. Its source parameter is global even after a denied promotion.
    #[test]
    fn quartic_storage_refusal_keeps_the_original_interval() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = certified(
                PolynomialSplineCurve2::try_new_with_policy(
                    4,
                    (0..5).map(|x| point(x, -x)).collect(),
                    [2, 2, 2, 2, 2, 6, 6, 6, 6, 6].map(Real::from).to_vec(),
                    &policy,
                )
                .unwrap(),
            );
            for skip in 1..=3 {
                let result =
                    with_refused_workspace(5, skip, || source.bezier_decomposition(&policy));
                assert_eq!(
                    result.unwrap_err(),
                    ExactCurveError::blocked(
                        CurveOperation2::BezierDecomposition,
                        CurveFamily2::PolynomialBSpline,
                        UncertaintyReason::StorageUnavailable
                    )
                );
            }
            let extraction = certified(source.bezier_decomposition(&policy).unwrap());
            assert_eq!(extraction.intervals(), &[(Real::from(2), Real::from(6))]);
            assert_eq!(source.point_at(&Real::from(3)).unwrap(), point(1, -1));
        }
    }

    /// Refuse each cyclic extension and both copies of the expanded net.
    /// Retry must still close at the midpoint of the first two controls.
    #[test]
    fn periodic_storage_refusal_preserves_the_seam() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let build = || {
                NurbsCurve2::try_new_periodic_with_policy(
                    2,
                    periodic_controls()[..4].to_vec(),
                    vec![Real::one(); 4],
                    (0..=4).map(Real::from).collect(),
                    &policy,
                )
            };
            for (len, skip) in [(2, 0), (9, 0), (2, 1), (6, 0), (6, 1), (9, 1)] {
                let denied = with_refused_workspace(len, skip, build);
                assert_eq!(
                    denied.unwrap_err(),
                    ExactCurveError::blocked(
                        CurveOperation2::Construction,
                        CurveFamily2::Nurbs,
                        UncertaintyReason::StorageUnavailable
                    )
                );
            }
            let source = certified(build().unwrap());
            assert_eq!(source.knots(), periodic_knots());
            assert_eq!(source.start(), &point(1, 0));
            assert_eq!(source.end(), &point(1, 0));
        }
    }

    /// Optional promotion may decline on geometry. A refused net must instead
    /// stop a proof search, including promotion of a native weighted quadratic.
    #[test]
    fn optional_lift_storage_refusal_precedes_geometric_fallback() {
        let span = BezierSubcurve2::RationalQuadratic(
            RationalQuadraticBezier2::try_new(
                point(0, 0),
                point(2, 4),
                point(3, 6),
                2.into(),
                3.into(),
                4.into(),
            )
            .unwrap(),
        );
        let lift = || RationalBezier2::optional_from_subcurve(&span);
        // Deny points, weights and the original homogeneous lift in turn.
        for skip in 0..3 {
            assert_eq!(
                with_refused_workspace(3, skip, lift),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        let curve = decided(lift()).unwrap();
        assert_eq!(curve.point_at(&ratio(1, 2)).unwrap(), point(2, 4));
    }

    /// Compare binary insertion and multiplicity against full scans on a large vector with
    /// repeated knots.
    #[test]
    fn binary_knot_search_matches_complete_scan_on_large_repeated_vectors() {
        let policy = CurveContext::STRICT;
        let mut state = 0x9e37_79b9_u64;
        for case in 0..128_usize {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            let knot_count = 16 + usize::try_from(state % 240).unwrap();
            let degree = 3_usize;
            let control_count = knot_count - degree - 1;
            let n = control_count - 1;
            let mut value = -8_i32;
            let mut knots = Vec::with_capacity(knot_count);
            for _ in 0..knot_count {
                state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1);
                value += i32::try_from(state % 3).unwrap();
                knots.push(Real::from(value));
            }

            for query_value in -10..=value + 2 {
                let query = Real::from(query_value);
                let expected_multiplicity = knots
                    .iter()
                    .filter(|existing| {
                        compare_reals(existing, &query, &policy) == Some(Ordering::Equal)
                    })
                    .count();
                assert_eq!(
                    decided(knot_multiplicity(&knots, &query, &policy)),
                    expected_multiplicity,
                    "case={case}; query={query_value}"
                );

                let expected_span =
                    if compare_reals(&query, &knots[n + 1], &policy) == Some(Ordering::Equal) {
                        Some(if n + 1 < knots.len() - 1 { n + 1 } else { n })
                    } else {
                        knots
                            .iter()
                            .position(|existing| {
                                compare_reals(existing, &query, &policy) == Some(Ordering::Greater)
                            })
                            .unwrap_or(knots.len())
                            .checked_sub(1)
                            .filter(|span| (degree..=n).contains(span))
                    };
                assert_eq!(
                    decided(find_insertion_span(
                        &knots,
                        degree,
                        control_count,
                        &query,
                        &policy,
                    )),
                    expected_span,
                    "case={case}; query={query_value}"
                );
            }
        }
    }

    /// Compare the exact period before and after a homogeneous knot insertion on the periodic
    /// fixture.
    #[test]
    fn retained_periodicity_survives_knot_insertion() {
        let policy = CurveContext::STRICT;
        let periodicity = SplinePeriodicity2::Periodic {
            period: Real::from(4),
        };
        let polynomial = decided(
            PolynomialBSplineCurve2::try_new(
                2,
                periodic_controls(),
                periodic_knots(),
                periodicity.clone(),
                &policy,
            )
            .unwrap(),
        );
        assert_eq!(polynomial.periodicity(), &periodicity);

        let rational = decided(
            RationalBSplineCurve2::try_new(
                2,
                periodic_controls(),
                vec![Real::one(); 6],
                periodic_knots(),
                periodicity.clone(),
                &policy,
            )
            .unwrap(),
        );
        let (inserted, inserted_count) =
            decided_ok(rational.insert_knots(&[r!(1 / 2)], &policy)).unwrap();
        assert_eq!(inserted_count, 1);
        assert_eq!(inserted.periodicity(), &periodicity);
    }

    /// Reject a positive period that disagrees with the width of the active source domain.
    #[test]
    fn retained_periodicity_rejects_a_period_different_from_the_active_domain() {
        let result = PolynomialBSplineCurve2::try_new(
            2,
            periodic_controls(),
            periodic_knots(),
            SplinePeriodicity2::Periodic {
                period: Real::from(5),
            },
            &CurveContext::STRICT,
        );
        assert_eq!(result.unwrap_err(), CurveError::InvalidPeriodicSpline);
    }
}

/// Exercise extraction, native span selection, refinement evidence and subsequent curve
/// evaluation.
#[cfg(test)]
mod decomposition_tests;
