//! Exact restrictions in an authored curve's parameter chart.

use super::*;
use crate::curve_support::CurveSupport2;
use crate::policy::{
    PolicyClassificationCache, classification_after_work, decided_after_work, optional_predicate,
    optional_specialization, poll_work, resolve_cached_classification,
};
use crate::{BezierSplitFragment2, CurveParameterRange2, UncertaintyReason};
use std::cmp::Ordering;

/// A flat restriction of one authored source. Repeated restrictions share
/// that source, its span preparation and the surviving endpoint witnesses.
#[derive(Debug)]
pub(super) struct CurveSourceRange2 {
    /// Untrimmed native source shared across nested restrictions.
    pub(super) source: Curve2,
    /// Selected ascending interval in the native source chart.
    pub(super) range: CurveParameterRange2,
    /// Ascending source order, independent of traversal.
    pub(super) endpoints: [CurvePoint2; 2],
    /// Traverse from the upper endpoint to the lower one when set.
    pub(super) reversed: bool,
    /// Evidence of range containment and one-sided endpoint agreement.
    validation: PolicyClassificationCache<()>,
    /// Reusable lowering of the selected interval to supported source spans.
    spans: PolicyEvaluationCache<Vec<CurveSourceSpan2>>,
}

impl PartialEq for CurveSourceRange2 {
    /// Compare source, selected interval and traversal. Endpoint and span caches are derived.
    fn eq(&self, other: &Self) -> bool {
        self.source == other.source && self.range == other.range && self.reversed == other.reversed
    }
}

/// One retained span and the affine map from its support parameter to the
/// complete authored source chart. A selected endpoint does not redefine it.
#[derive(Clone, Debug)]
pub(crate) struct CurveSourceSpan2 {
    /// The surviving support and its possibly restricted local domain.
    pub(crate) fragment: BezierSplitFragment2,
    /// Authored images of local zero and one, including independent knot expressions.
    source_chart: CurveSpanRange2,
    /// Exact provenance of a promoted materialized span, when available.
    native_lineage: Option<CurveParameterLineage2>,
}

impl CurveSourceSpan2 {
    /// Rebuild the curve with native lineage or its retained fragment evidence.
    /// Check work before reconstruction and before returning even a native
    /// span. Attribute refusal to the consuming operation and span.
    pub(crate) fn curve(&self, operation: CurveOperation2) -> ExactCurveResult<Curve2> {
        crate::policy::curve_result_with_work(|| match (&self.fragment, &self.native_lineage) {
            (BezierSplitFragment2::Materialized { curve, .. }, Some(lineage)) => {
                let data = CurveData2::new(
                    CurveCarrier2::Native(CurveGeometry2::from_bezier(curve.clone())),
                    Some(lineage.clone()),
                );
                crate::storage::share(data).map(|data| Curve2 { data })
            }
            _ => Curve2::from_borrowed_fragment(&self.fragment),
        })
        .map_err(|cause| {
            ExactCurveError::invalid(operation, Curve2::retained_family(&self.fragment), cause)
        })
    }

    /// Classify collapse under strict predicates. Distinct endpoints prove a
    /// nonconstant parallel. Coincident endpoints still require a support
    /// proof. Work or storage refusal ends the search at the failed proof.
    pub(crate) fn point_image(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<CurvePoint2>> {
        let strict = policy.strict_counterpart();
        let policy = &strict;
        let family = Curve2::retained_family(&self.fragment);
        decided(poll_work(), family)?;
        let support = CurveSupport2::from_fragment(&self.fragment);
        let result = match &support {
            CurveSupport2::Polynomial(branch) => {
                // A branch is a graph over a positive-length abscissa interval,
                // so it is never one point; an injective image keeps that. Every
                // map certified as an exact similarity (its original quotient
                // still authoritative) is injective. Other rational maps may
                // collapse the branch.
                if decided(optional_predicate(branch.certify_similarity_view()), family)?.is_some()
                    || decided(branch.has_injective_affine_view(), family)?
                {
                    Classification::Decided(None)
                } else {
                    // A continuous image whose two endpoints are certified
                    // distinct is not one point; coincident or undecided
                    // endpoints never establish a point image.
                    let curve = self.curve(CurveOperation2::Subdivision)?;
                    match policy
                        .strict_predicate_pass(|| curve.start().same_point(&curve.end(), policy))
                    {
                        Classification::Decided(false) => Classification::Decided(None),
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            Classification::Uncertain(reason)
                        }
                        _ => Classification::Uncertain(UncertaintyReason::Unsupported),
                    }
                }
            }
            CurveSupport2::Bezier(curve) => curve
                .point_image(policy)
                .map(|point| point.map(CurvePoint2::from)),
            CurveSupport2::Line(_) => Classification::Decided(None),
            CurveSupport2::Circle(circle) => {
                match crate::classify::is_zero(circle.semicircle().radial_distance(), policy) {
                    Some(false) => Classification::Decided(None),
                    Some(true) => circle
                        .semicircle()
                        .center_point_evidence(policy)
                        .map_err(|cause| subdivision_error(family, cause))?
                        .map(Some),
                    None => Classification::Uncertain(UncertaintyReason::RealSign),
                }
            }
            CurveSupport2::Parallel(parallel) => {
                let curve = self.curve(CurveOperation2::Subdivision)?;
                let same =
                    policy.strict_predicate_pass(|| curve.start().same_point(&curve.end(), policy));
                if decided(optional_predicate(same), family)? == Some(false) {
                    return Ok(None);
                }
                // Circle collapse has a direct homogeneous certificate and
                // does not need a reconstructed PH speed polynomial.
                let circle = parallel
                    .exact_circular_parallel_component(policy)
                    .map_err(|cause| subdivision_error(family, cause))?;
                let component =
                    if let Some(circle) = decided(optional_specialization(circle), family)? {
                        Some(circle)
                    } else {
                        let rational = parallel
                            .exact_rational_parallel_component_on_regular_range(
                                curve.parameter_domain(),
                                policy,
                            )
                            .map_err(|cause| subdivision_error(family, cause))?;
                        decided(optional_specialization(rational), family)?
                            .map(|component| component.curve().clone())
                    };
                match component {
                    Some(curve) => BezierSubcurve2::Rational(curve)
                        .point_image(policy)
                        .map(|point| point.map(CurvePoint2::from)),
                    None => parallel
                        .nonconstant_image_certificate(policy)
                        .map_err(|cause| subdivision_error(family, cause))?
                        .map(|()| None),
                }
            }
        };
        decided(classification_after_work(result), family)
    }

    /// Keep both authored endpoint expressions when publishing a span location.
    pub(crate) fn chart(&self) -> CurveSpanRange2 {
        self.source_chart.clone()
    }

    /// Derive coefficients for consumers that apply the local-to-authored affine map.
    pub(crate) fn source_affine(&self) -> (Real, &Real) {
        let (start, end) = self.source_chart.endpoints();
        (end - start, start)
    }
}

/// Attribute an invalid source or parameter to subdivision of the given family.
fn subdivision_error(family: CurveFamily2, cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(CurveOperation2::Subdivision, family, cause)
}

/// Publish a decided value or preserve the reason that subdivision was blocked.
fn decided<T>(value: Classification<T>, family: CurveFamily2) -> ExactCurveResult<T> {
    ExactCurveError::decided_for(CurveOperation2::Subdivision, family, value)
}

/// Order parameters by certified refinement and retain failures with their subdivision context.
fn compare(
    first: &CurveParameter2,
    second: &CurveParameter2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Ordering> {
    decided(
        first
            .cmp_by_refinement(second, policy)
            .map_err(|cause| subdivision_error(family, cause))?,
        family,
    )
}

impl Curve2 {
    /// Borrows a retained authored source, ascending range and traversal flag.
    ///
    /// Native curves and non-authored support fragments return `None`. Repeated
    /// source restrictions remain flat: the returned source is native, and the
    /// range is expressed in its original chart even for reversed traversal.
    pub fn source_restriction(&self) -> Option<(&Self, &CurveParameterRange2, bool)> {
        self.source_range()
            .map(|range| (&range.source, &range.range, range.reversed))
    }

    /// Restricts a curve without rebasing its parameter chart.
    ///
    /// Unlike scalar subdivision, scalar endpoints also retain the source
    /// chart. The range must be ascending and lie in the current domain;
    /// traversal follows `self`. All endpoint and containment evidence is
    /// reconstructed under strict predicates. Authored curves retain their
    /// source range. Generated supports reuse their retained restriction authority.
    /// A failed endpoint evaluation or refused range allocation blocks
    /// subdivision without changing the source or returning a partial curve.
    ///
    /// On an authored restriction, point queries reuse the stored endpoints.
    /// Derivatives there use the inward side in the ascending chart, even if
    /// traversal is reversed. Queries outside the range report
    /// [`CurveError::InvalidCurveParameter`] during [`CurveOperation2::Evaluation`].
    pub fn restrict_source(&self, range: CurveParameterRange2) -> ExactCurveResult<Self> {
        if self.retained_fragment().is_some() || self.polynomial_branch().is_some() {
            return self.subcurve_at_parameters(
                range.start().clone(),
                range.end().clone(),
                &CurveContext::STRICT,
            );
        }
        self.restrict_authored_source(
            range.start().clone(),
            range.end().clone(),
            &CurveContext::STRICT,
        )
    }

    /// Constructs a finite Bezier image in its original source chart.
    ///
    /// The oriented range may extend outside `[0, 1]` and may retain selected
    /// algebraic parameters. Rational denominators must be nonzero throughout
    /// this closed range; poles elsewhere on the support do not prevent
    /// construction. The source equations and endpoint evidence are retained
    /// without rebasing the control net or reconstructing selected scalars.
    ///
    /// The public parameter domain is ascending; the supplied range determines
    /// traversal. Use [`Self::subcurve`] to restrict an existing finite curve.
    ///
    /// Lines, circular arcs, and splines are not single Bezier sources and
    /// report an unsupported construction.
    pub fn try_from_bezier_range(
        source: CurveGeometry2,
        range: CurveParameterRange2,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_from_bezier_range_with_policy(source, range, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_from_bezier_range`] under an explicit predicate policy.
    pub(crate) fn try_from_bezier_range_with_policy(
        source: CurveGeometry2,
        range: CurveParameterRange2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        let family = source.family();
        let source = match source {
            CurveGeometry2::QuadraticBezier(curve) => BezierSubcurve2::Quadratic(curve),
            CurveGeometry2::CubicBezier(curve) => BezierSubcurve2::Cubic(curve),
            CurveGeometry2::RationalQuadraticBezier(curve) => {
                BezierSubcurve2::RationalQuadratic(curve)
            }
            CurveGeometry2::RationalBezier(curve) => BezierSubcurve2::Rational(curve),
            _ => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Construction,
                    family,
                    UncertaintyReason::Unsupported,
                ));
            }
        };
        resolve_certified_operation(policy, |attempt| {
            let support = CurveSupport2::Bezier(source);
            let family = support.family();
            let invalid =
                |cause| ExactCurveError::invalid(CurveOperation2::Construction, family, cause);
            let order = decided(
                range
                    .start()
                    .cmp_by_refinement(range.end(), attempt)
                    .map_err(invalid)?,
                family,
            )
            .map_err(|error| error.with_operation(CurveOperation2::Construction))?;
            let (range, reversed) = match order {
                Ordering::Less => (range, false),
                Ordering::Greater => (
                    CurveParameterRange2::new_validated(range.end().clone(), range.start().clone()),
                    true,
                ),
                Ordering::Equal => return Err(invalid(CurveError::InvalidCurveRange)),
            };
            let CurveSupport2::Bezier(source) = &support else {
                unreachable!()
            };
            let rational = if matches!(
                source,
                BezierSubcurve2::RationalQuadratic(_) | BezierSubcurve2::Rational(_)
            ) || range.as_bezier_parameters().is_none()
            {
                Some(RationalBezier2::try_from_subcurve(source).map_err(invalid)?)
            } else {
                None
            };
            if let Some(rational) = &rational {
                match rational.denominator_sign(&range) {
                    Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                    result => {
                        let reason = match result {
                            Classification::Uncertain(reason) => reason,
                            _ => UncertaintyReason::Boundary,
                        };
                        return Err(ExactCurveError::blocked(
                            CurveOperation2::Construction,
                            family,
                            reason,
                        ));
                    }
                }
            }
            let (support, endpoints) = if range.as_bezier_parameters().is_some() {
                (support, None)
            } else {
                let rational = rational.expect("selected Bezier evaluator");
                let point = |parameter| {
                    curve_evaluation::rational_point(&rational, parameter, family, attempt)
                        .map_err(|error| error.with_operation(CurveOperation2::Construction))
                };
                let endpoints = [point(range.start())?, point(range.end())?];
                // The selected points and their restricted support share the
                // same prepared homogeneous source and coefficient evidence.
                (
                    CurveSupport2::Bezier(BezierSubcurve2::Rational(rational)),
                    Some(endpoints),
                )
            };
            support
                .restrict_certified(range, endpoints, reversed, attempt)
                .and_then(Self::from_retained_fragment)
                .map_err(invalid)
        })
    }

    /// Prepares connected spans with their original public parameter charts.
    /// Native curves, selected restrictions and generated supports use the
    /// same shape. Cached authored restrictions remain borrowed. Reserve
    /// owned span tables before filling them. A refused polynomial branch
    /// box also stops publication. Cloning nested data can allocate separately.
    pub(crate) fn source_spans(
        &self,
        policy: &CurveContext,
        operation: CurveOperation2,
    ) -> ExactCurveResult<std::borrow::Cow<'_, [CurveSourceSpan2]>> {
        ExactCurveError::decided_for(
            operation,
            self.family(),
            self.source_span_table(policy, operation)?,
        )
    }

    /// Borrow a cached restriction or build the caller's span table.
    /// Keep projection errors on this operand. Return a refused table
    /// as a classification so a pair operation can name both operands.
    pub(crate) fn source_span_table(
        &self,
        policy: &CurveContext,
        operation: CurveOperation2,
    ) -> ExactCurveResult<Classification<std::borrow::Cow<'_, [CurveSourceSpan2]>>> {
        if let Some(spans) = self.restricted_source_spans(policy, operation)? {
            return Ok(Classification::Decided(std::borrow::Cow::Borrowed(spans)));
        }
        let spans = self.map_uncached_source_spans(policy, operation, std::convert::identity)?;
        Ok(spans.map(std::borrow::Cow::Owned))
    }

    /// Lower a curve without a cached range to its source spans. Project
    /// directly into the consumer's table so it need not retain an
    /// intermediate copy of every fragment. Preparation errors identify
    /// this curve. The caller attributes table refusal to its own operation.
    /// Check the reservation before calling the projector and stop after a
    /// cancelled projection, including the final span.
    pub(crate) fn map_uncached_source_spans<T>(
        &self,
        policy: &CurveContext,
        operation: CurveOperation2,
        map: impl Fn(CurveSourceSpan2) -> T,
    ) -> ExactCurveResult<Classification<Vec<T>>> {
        decided!(poll_work(), Ok);
        let reserve = |len| classification_after_work(crate::storage::workspace(len));
        let single = |fragment| {
            map(CurveSourceSpan2 {
                fragment,
                source_chart: CurveSpanRange2::from_endpoints(Real::zero(), Real::one()),
                native_lineage: None,
            })
        };
        if let Some(branch) = self.polynomial_branch() {
            let mut result = decided!(reserve(1), Ok);
            let fragment = decided!(BezierSplitFragment2::polynomial(branch.clone()), Ok);
            result.push(single(fragment));
            return Ok(decided_after_work(result));
        }
        if let Some(fragment) = self.retained_fragment() {
            let mut result = decided!(reserve(1), Ok);
            result.push(single(fragment.clone()));
            return Ok(decided_after_work(result));
        }
        let spans = self.native_bezier_fragments_for_operation(policy, operation)?;
        let mut result = decided!(reserve(spans.len()), Ok);
        for span in spans.iter() {
            decided!(poll_work(), Ok);
            result.push(map(CurveSourceSpan2 {
                fragment: BezierSplitFragment2::Materialized {
                    start: BezierParameter2::Exact(Real::zero()),
                    end: BezierParameter2::Exact(Real::one()),
                    curve: span.native_curve().clone(),
                },
                source_chart: span.span_range.clone(),
                native_lineage: Some(span.lineage.clone()),
            }));
        }
        Ok(decided_after_work(result))
    }

    /// Splits in this curve's public chart, retaining traversal and selected
    /// parameters. Repeated and endpoint cuts do not create empty pieces.
    /// Reserve each distinct cut before insertion and the full piece table
    /// before subdivision. A refused list never yields a partial split.
    /// Even an empty cut list needs a live scope to return the input.
    pub(crate) fn split_at_parameters(
        &self,
        parameters: impl IntoIterator<Item = CurveParameter2>,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<(CurveParameterRange2, Self)>> {
        let family = self.family();
        let domain = self.parameter_domain();
        decided(poll_work(), family)?;
        let mut cuts = Vec::<CurveParameter2>::new();
        'cut: for parameter in parameters {
            let parameter = self.subdivision_parameter(parameter);
            let start = compare(&parameter, domain.start(), family, policy)?;
            let end = compare(&parameter, domain.end(), family, policy)?;
            if start.is_lt() || end.is_gt() {
                return Err(subdivision_error(family, CurveError::InvalidCurveParameter));
            }
            if start.is_eq() || end.is_eq() {
                continue;
            }
            let mut index = cuts.len();
            while index > 0 {
                match compare(&parameter, &cuts[index - 1], family, policy)? {
                    Ordering::Less => index -= 1,
                    Ordering::Equal => continue 'cut,
                    Ordering::Greater => break,
                }
            }
            decided(crate::storage::reserve_for_append(&mut cuts, 1), family)?;
            cuts.insert(index, parameter);
        }
        decided(poll_work(), family)?;
        if cuts.is_empty() {
            return decided(
                classification_after_work(crate::storage::singleton((
                    domain.clone(),
                    self.clone(),
                ))),
                family,
            );
        }
        let count = cuts
            .len()
            .checked_add(1)
            .ok_or_else(|| subdivision_error(family, CurveError::StorageUnavailable))?;
        let mut pieces = decided(crate::storage::workspace(count), family)?;
        let mut start = domain.start().clone();
        for end in cuts
            .into_iter()
            .chain(std::iter::once(domain.end().clone()))
        {
            let range = CurveParameterRange2::new_validated(start.clone(), end.clone());
            pieces.push((
                range,
                self.subcurve_at_parameters(start, end.clone(), policy)?,
            ));
            start = end;
        }
        if self.source_traversal_is_reversed() {
            pieces.reverse();
        }
        decided(decided_after_work(pieces), family)
    }

    /// Return the stored traversal flag for a branch, restricted fragment or authored range.
    pub(crate) fn source_traversal_is_reversed(&self) -> bool {
        if let Some(branch) = self.polynomial_branch() {
            return branch.reversed;
        }
        self.source_range().map_or_else(
            || {
                self.retained_fragment()
                    .is_some_and(BezierSplitFragment2::source_is_reversed)
            },
            |range| range.reversed,
        )
    }

    /// Split at a strict interior parameter and return both pieces in traversal order.
    /// Direct native scalar cuts use the native splitter.
    pub(super) fn split_at_parameter(
        &self,
        parameter: CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<(Self, Self)> {
        if self.geometry().is_some()
            && let Some(BezierParameter2::Exact(parameter)) = parameter.as_bezier_parameter()
        {
            return self.split_at_raw(parameter.clone(), policy);
        }
        let parameter = self.subdivision_parameter(parameter);
        let domain = self.parameter_domain();
        let family = self.family();
        if compare(domain.start(), &parameter, family, policy)? != Ordering::Less
            || compare(&parameter, domain.end(), family, policy)? != Ordering::Less
        {
            return Err(subdivision_error(family, CurveError::InvalidCurveParameter));
        }
        let lower =
            self.subcurve_at_parameters(domain.start().clone(), parameter.clone(), policy)?;
        let upper = self.subcurve_at_parameters(parameter, domain.end().clone(), policy)?;
        Ok(if self.source_traversal_is_reversed() {
            (upper, lower)
        } else {
            (lower, upper)
        })
    }

    /// Restrict a polynomial branch, native chart or retained fragment. Selected
    /// fragment trims retain the inward one-sided endpoint evaluations.
    /// A polynomial restriction shares its map history but needs a fresh
    /// branch box and curve owner before the caller can use the interval.
    pub(super) fn subcurve_at_parameters(
        &self,
        start: CurveParameter2,
        end: CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        if let Some(branch) = self.polynomial_branch() {
            return branch
                .restricted(start, end, policy)
                .and_then(|branch| {
                    Self::from_polynomial_branch(branch, CurveOperation2::Subdivision)
                })
                .map_err(|error| error.with_operation(CurveOperation2::Subdivision));
        }

        if self.geometry().is_some()
            && let (Some(BezierParameter2::Exact(start)), Some(BezierParameter2::Exact(end))) =
                (start.as_bezier_parameter(), end.as_bezier_parameter())
        {
            return self.subcurve_raw(start.clone(), end.clone(), policy);
        }
        let Some(fragment) = self.retained_fragment() else {
            return self.restrict_authored_source(start, end, policy);
        };
        let start = self.subdivision_parameter(start);
        let end = self.subdivision_parameter(end);
        let domain = self.parameter_domain();
        let family = self.family();
        let start_order = compare(&start, domain.start(), family, policy)?;
        let end_order = compare(&end, domain.end(), family, policy)?;
        if start_order.is_lt()
            || end_order.is_gt()
            || compare(&start, &end, family, policy)? != Ordering::Less
        {
            return Err(subdivision_error(family, CurveError::InvalidCurveRange));
        }
        if start_order.is_eq() && end_order.is_eq() {
            return Ok(self.clone());
        }
        let start_point = self
            .point_at_parameter_with_policy(&start, CurveParameterSide2::Right, policy)
            .map_err(|error| error.with_operation(CurveOperation2::Subdivision))?;
        let end_point = self
            .point_at_parameter_with_policy(&end, CurveParameterSide2::Left, policy)
            .map_err(|error| error.with_operation(CurveOperation2::Subdivision))?;
        CurveSupport2::from_fragment(fragment)
            .restrict_certified(
                CurveParameterRange2::new_validated(start, end),
                Some([start_point, end_point]),
                fragment.source_is_reversed(),
                policy,
            )
            .and_then(Self::from_retained_fragment)
            .map_err(|cause| subdivision_error(family, cause))
    }

    /// Embed an exact scalar in the cusp-semicircle parameter type when cutting that support.
    fn subdivision_parameter(&self, parameter: CurveParameter2) -> CurveParameter2 {
        if matches!(
            self.retained_fragment(),
            Some(BezierSplitFragment2::AlgebraicCuspSemicircle(_))
        ) && let Some(BezierParameter2::Exact(value)) = parameter.as_bezier_parameter()
        {
            return CurveParameter2::from_algebraic_cusp(
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(value.clone()),
            );
        }
        parameter
    }

    /// Borrow the authored range record used for validation, lowering and public inspection.
    pub(super) fn source_range(&self) -> Option<&CurveSourceRange2> {
        match &self.data.carrier {
            CurveCarrier2::SourceRange(range) => Some(range),
            CurveCarrier2::Native(_)
            | CurveCarrier2::Restricted(_)
            | CurveCarrier2::Polynomial(_) => None,
        }
    }

    /// Require an ascending subinterval of the current chart. Share the native
    /// root, preserve traversal and record the endpoint evaluations from inside the interval.
    pub(super) fn restrict_authored_source(
        &self,
        start: CurveParameter2,
        end: CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        self.authored_subrange(start, end, policy)?
            .ok_or_else(|| subdivision_error(self.family(), CurveError::InvalidCurveRange))
    }

    /// Restrict an authored chart when it contains the selected interval.
    /// An endpoint strictly beyond the corresponding chart bound yields
    /// `None`, so a caller with an independently admitted exterior range can
    /// keep that carrier. Evaluate from the lower bound first. A refusal
    /// there must not start an upper-bound query on the same source.
    pub(crate) fn authored_subrange(
        &self,
        start: CurveParameter2,
        end: CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Self>> {
        let family = self.family();
        let domain = self.parameter_domain();
        let start_order = compare(&start, domain.start(), family, policy)?;
        let end_order = compare(&end, domain.end(), family, policy)?;
        if start_order.is_lt() || end_order.is_gt() {
            return Ok(None);
        }
        if compare(&start, &end, family, policy)? != Ordering::Less {
            return Err(subdivision_error(family, CurveError::InvalidCurveRange));
        }
        if start_order.is_eq() && end_order.is_eq() {
            return Ok(Some(self.clone()));
        }
        let (source, reversed) = self
            .source_range()
            .map_or((self, false), |range| (&range.source, range.reversed));
        debug_assert!(
            source.geometry().is_some(),
            "restrictions share an authored root"
        );
        let endpoint = |parameter, side| {
            self.point_at_parameter_with_policy(parameter, side, policy)
                .map_err(|error| error.with_operation(CurveOperation2::Subdivision))
        };
        let endpoints = [
            endpoint(&start, CurveParameterSide2::Right)?,
            endpoint(&end, CurveParameterSide2::Left)?,
        ];
        let validation = PolicyClassificationCache::new();
        if CurveContext::STRICT.accepts_retained_policy(policy.retained_object_policy()) {
            validation.certify(());
        }
        Self::from_source_range(CurveSourceRange2 {
            source: source.clone(),
            range: CurveParameterRange2::new_validated(start, end),
            endpoints,
            reversed,
            validation,
            spans: PolicyEvaluationCache::new(),
        })
        .map(Some)
    }

    /// Validate the authored range and flip traversal, reusing its ascending interval and endpoints.
    pub(super) fn reverse_source_range(&self, policy: &CurveContext) -> ExactCurveResult<Self> {
        let range = self.source_range().expect("source range");
        range.validate(policy)?;
        let validation = PolicyClassificationCache::new();
        if CurveContext::STRICT.accepts_retained_policy(policy.retained_object_policy()) {
            validation.certify(());
        }
        Self::from_source_range(CurveSourceRange2 {
            source: range.source.clone(),
            range: range.range.clone(),
            endpoints: range.endpoints.clone(),
            reversed: !range.reversed,
            validation,
            spans: PolicyEvaluationCache::new(),
        })
    }

    /// Apply a similarity to the authored source and rebuild its restriction with the original traversal.
    pub(super) fn transform_source_range(
        &self,
        transform: &Similarity2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let range = self.source_range().expect("source range");
        range.validate(policy)?;
        let source = range.source.transform_similarity_raw(transform, policy)?;
        let transformed = source.restrict_authored_source(
            range.range.start().clone(),
            range.range.end().clone(),
            policy,
        )?;
        if range.reversed {
            transformed.reverse_source_range(policy)
        } else {
            Ok(transformed)
        }
    }

    /// Install the complete range with fresh operation caches. Both the
    /// carrier box and the curve owner must be available before publication.
    fn from_source_range(range: CurveSourceRange2) -> ExactCurveResult<Self> {
        let family = range.source.family();
        let range = decided(crate::storage::boxed(range), family)?;
        let data = CurveData2::new(CurveCarrier2::SourceRange(range), None);
        crate::storage::proof_owner(data)
            .map(|data| Self { data })
            .map_err(|reason| {
                ExactCurveError::blocked(CurveOperation2::Subdivision, family, reason)
            })
    }

    /// Borrow the lowered spans of an authored range under a compatible policy.
    /// Other carriers yield no range view. Failures retain the requesting operation.
    pub(crate) fn restricted_source_spans(
        &self,
        policy: &CurveContext,
        operation: CurveOperation2,
    ) -> ExactCurveResult<Option<&[CurveSourceSpan2]>> {
        let Some(range) = self.source_range() else {
            return Ok(None);
        };
        let spans = resolve_cached_evaluation(&range.spans, policy, |attempt| {
            range.lower_spans(attempt).map(Classification::Decided)
        })
        .map_err(|error| error.with_operation(operation))?;
        match spans {
            Classification::Decided(spans) => Ok(Some(spans)),
            Classification::Uncertain(reason) => {
                Err(ExactCurveError::blocked(operation, self.family(), reason))
            }
        }
    }
}

impl CurveSourceRange2 {
    /// Check the original query across validation, both bound comparisons
    /// and the requested evaluation. At either boundary supply the retained
    /// point and the side inside the ascending interval, even after reversal.
    /// Attribute range failures to the evaluation that requested them.
    fn evaluate_at<T>(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
        evaluate: impl FnOnce(Option<(&CurvePoint2, CurveParameterSide2)>) -> ExactCurveResult<T>,
    ) -> ExactCurveResult<T> {
        let family = self.source.family();
        let query = || {
            self.validate(policy)?;
            let start = compare(parameter, self.range.start(), family, policy)?;
            let end = compare(parameter, self.range.end(), family, policy)?;
            if start.is_lt() || end.is_gt() {
                return Err(subdivision_error(family, CurveError::InvalidCurveParameter));
            }
            evaluate(if start.is_eq() {
                Some((&self.endpoints[0], CurveParameterSide2::Right))
            } else if end.is_eq() {
                Some((&self.endpoints[1], CurveParameterSide2::Left))
            } else {
                None
            })
        };
        match parameter.scalar() {
            Some(t) => curve_evaluation::with_parameter_signal(t, family, query),
            None => query(),
        }
        .map_err(|error| error.with_operation(CurveOperation2::Evaluation))
    }

    /// Reuse an endpoint witness or evaluate the interior in the source chart.
    pub(super) fn point_at(
        &self,
        parameter: &CurveParameter2,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePoint2> {
        self.evaluate_at(parameter, policy, |endpoint| match endpoint {
            Some((point, _)) => Ok(point.clone()),
            None => self
                .source
                .point_at_parameter_with_policy(parameter, side, policy),
        })
    }

    /// Differentiate in the original chart, using the inward side at either
    /// endpoint. Traversal reversal does not negate the chart derivatives.
    pub(super) fn derivatives_at(
        &self,
        parameter: &CurveParameter2,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<crate::CurveVector2>> {
        self.evaluate_at(parameter, policy, |endpoint| {
            let side = endpoint.map_or(side, |(_, inward)| inward);
            self.source
                .general_derivatives_at_side(parameter, max_order, side, policy)
        })
    }

    /// Check strict ordering and source-domain containment, then replay both
    /// one-sided endpoint witnesses unless compatible evidence is already cached.
    fn validate(&self, policy: &CurveContext) -> ExactCurveResult<()> {
        let family = self.source.family();
        let validation = resolve_cached_classification(&self.validation, policy, |attempt| {
            let domain = self.source.parameter_domain();
            if compare(self.range.start(), domain.start(), family, attempt)?.is_lt()
                || compare(self.range.end(), domain.end(), family, attempt)?.is_gt()
                || compare(self.range.start(), self.range.end(), family, attempt)? != Ordering::Less
            {
                return Err(subdivision_error(family, CurveError::InvalidCurveRange));
            }
            for (parameter, side, point) in [
                (
                    self.range.start(),
                    CurveParameterSide2::Right,
                    &self.endpoints[0],
                ),
                (
                    self.range.end(),
                    CurveParameterSide2::Left,
                    &self.endpoints[1],
                ),
            ] {
                let replay = self
                    .source
                    .point_at_parameter_with_policy(parameter, side, attempt)?;
                match replay.same_point(point, attempt) {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        return Err(subdivision_error(family, CurveError::InvalidCurveParameter));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            Ok(Classification::Decided(()))
        })?;
        decided(validation, family).map(|_| ())
    }

    /// Intersect the ascending restriction with each native span, carrying the original
    /// chart and selected endpoints. Reverse the pieces and their traversal as required.
    /// Grow the output only for retained spans. A refused append discards the
    /// prefix and leaves the cache unpopulated. An empty list blocks subdivision.
    fn lower_spans(&self, policy: &CurveContext) -> ExactCurveResult<Vec<CurveSourceSpan2>> {
        self.validate(policy)?;
        let family = self.source.family();
        let native = self
            .source
            .native_bezier_fragments_for_operation(policy, CurveOperation2::Subdivision)?;
        let mut spans = Vec::new();
        for native in native {
            let (chart_start, chart_end) = native.parameter_range();
            let chart_start_parameter = CurveParameter2::from(chart_start.clone());
            let chart_end_parameter = CurveParameter2::from(chart_end.clone());
            if compare(self.range.end(), &chart_start_parameter, family, policy)?
                != Ordering::Greater
                || compare(self.range.start(), &chart_end_parameter, family, policy)?
                    != Ordering::Less
            {
                continue;
            }
            let cuts_start =
                compare(self.range.start(), &chart_start_parameter, family, policy)?.is_gt();
            let cuts_end = compare(self.range.end(), &chart_end_parameter, family, policy)?.is_lt();
            let mut span = if !cuts_start && !cuts_end {
                CurveSourceSpan2 {
                    fragment: BezierSplitFragment2::Materialized {
                        start: BezierParameter2::Exact(Real::zero()),
                        end: BezierParameter2::Exact(Real::one()),
                        curve: native.native_curve().clone(),
                    },
                    source_chart: native.span_range.clone(),
                    native_lineage: Some(native.lineage.clone()),
                }
            } else {
                let inverse = (Real::one() / (chart_end - chart_start))
                    .map_err(|cause| subdivision_error(family, cause.into()))?;
                let local = |parameter: &CurveParameter2| {
                    decided(
                        parameter
                            .affine_image_unbounded(&inverse, &(-chart_start * &inverse), policy)
                            .map_err(|cause| subdivision_error(family, cause))?,
                        family,
                    )
                };
                let (native_start, native_end) = native.native_curve().endpoint_refs();
                let (start, start_point) = if cuts_start {
                    (local(self.range.start())?, self.endpoints[0].clone())
                } else {
                    (Real::zero().into(), CurvePoint2::from(native_start.clone()))
                };
                let (end, end_point) = if cuts_end {
                    (local(self.range.end())?, self.endpoints[1].clone())
                } else {
                    (Real::one().into(), CurvePoint2::from(native_end.clone()))
                };
                CurveSourceSpan2 {
                    fragment: CurveSupport2::Bezier(native.native_curve().clone())
                        .restrict_certified(
                            CurveParameterRange2::new_validated(start, end),
                            Some([start_point, end_point]),
                            false,
                            policy,
                        )
                        .map_err(|cause| subdivision_error(family, cause))?,
                    source_chart: native.span_range.clone(),
                    native_lineage: None,
                }
            };
            if self.reversed {
                if matches!(span.fragment, BezierSplitFragment2::Materialized { .. }) {
                    std::mem::swap(&mut span.source_chart.start, &mut span.source_chart.end);
                    span.native_lineage = span
                        .native_lineage
                        .as_ref()
                        .map(CurveParameterLineage2::reversed)
                        .transpose()
                        .map_err(|cause| subdivision_error(family, cause))?;
                }
                span.fragment = span
                    .fragment
                    .reversed()
                    .map_err(|cause| subdivision_error(family, cause))?;
            }
            decided(crate::storage::push(&mut spans, span), family)?;
        }
        if self.reversed {
            spans.reverse();
        }
        if spans.is_empty() {
            return Err(ExactCurveError::blocked(
                CurveOperation2::Subdivision,
                family,
                UncertaintyReason::Boundary,
            ));
        }
        decided(decided_after_work(spans), family)
    }
}

#[cfg(test)]
#[path = "curve_subdivision/tests.rs"]
mod tests;

#[cfg(test)]
#[path = "curve_subdivision/work_tests.rs"]
mod work_tests;
