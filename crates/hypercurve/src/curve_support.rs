//! Exact geometric supports shared by range restriction and arrangements.
//!
//! A support owns curve equations and their retained coefficient evidence.
//! Selected circles also carry chart and endpoint-tangency evidence. Active
//! ranges, traversal and region fill semantics belong to the caller; restricting
//! a support reuses its coefficient field and surviving endpoint evidence.

use crate::bezier_split::{
    BezierSelectedFiberFragment2, BezierSelectedFiberSource2, CurveParameterDomain2,
};
use crate::{
    Aabb2, BezierParallel2, BezierParameterRange2, BezierSplitFragment2, BezierSubcurve2,
    Classification, CurveContext, CurveDerivative2, CurveError, CurveFamily2, CurveParameterRange2,
    CurvePoint2, CurveResult, RationalBezier2, UncertaintyReason,
};

/// Equations and retained evidence used to evaluate and restrict an arrangement span.
#[derive(Clone, Debug)]
pub(crate) enum CurveSupport2 {
    /// Polynomial or rational span with its original parameterization.
    Bezier(
        /// Control data and any retained conic provenance.
        BezierSubcurve2,
    ),
    /// Signed normal parallel of an original Bézier source.
    Parallel(
        /// Source curve, offset distance and selected normal convention.
        BezierParallel2,
    ),
    /// Directed line with its exact finite endpoints and incidence evidence.
    Line(
        /// Point-ordered chord that owns the range parameters.
        crate::BezierAlgebraicChord2,
    ),
    /// Selected circular support with its source-normal frame.
    Circle(
        /// Fragment retaining angular endpoints, traversal and surviving contact relations.
        crate::BezierAlgebraicCuspSemicircleFragment2,
    ),
    /// A selected real branch of a polynomial equation with its image map.
    Polynomial(
        /// Branch carrying the selected domain and endpoint fibers.
        triomphe::Arc<crate::PolynomialCurveBranch2>,
    ),
}

/// Try the native hull only for a range proved inside its chart. On a
/// proper trim a pole elsewhere may invalidate the whole hull, so a
/// geometric decline permits a local proof. Preserve the original reason
/// on the full unit range and stop on resource failure on every range.
fn unit_chart_bounds(
    range: &CurveParameterRange2,
    policy: &CurveContext,
    compute: impl FnOnce() -> Classification<Aabb2>,
) -> Classification<Option<Aabb2>> {
    let unit = CurveParameterRange2::unit();
    if decided!(crate::policy::optional_coordinate_proof(
        CurveParameterDomain2::new(&unit, None).contains_finite_range(range, policy)
    )) != Some(true)
    {
        return Classification::Decided(None);
    }
    let bounds = compute();
    if range == &unit {
        crate::policy::classification_after_work(bounds).map(Some)
    } else {
        crate::policy::optional_predicate(bounds)
    }
}

/// Bounds a finite subrange using the native unit hull when possible. For an
/// exterior interval or a local pole-free subrange, bounds its restricted chart.
/// An unavailable enclosure leaves the broad-phase decision uncertain.
fn subcurve_certified_outer_bounds(
    curve: &BezierSubcurve2,
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> Classification<Aabb2> {
    if let Some(bounds) = decided!(unit_chart_bounds(range, policy, || {
        native_subcurve_outer_bounds(curve)
    })) {
        return Classification::Decided(bounds);
    }
    let discover = || -> CurveResult<Classification<Aabb2>> {
        let rational = RationalBezier2::try_from_subcurve(curve)?;
        let envelope = decided!(rational.finite_discovery_envelope(range, policy)?, Ok);
        let (start, end) = envelope
            .scalar_endpoints()
            .expect("a finite discovery envelope has represented bounds");
        Ok(
            match curve.subcurve_between_affine_exact(start, end, policy)? {
                Classification::Decided(curve) => native_subcurve_outer_bounds(&curve),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    };
    discover().unwrap_or_else(crate::policy::projection_failure)
}

/// Uses polynomial hulls or certified rational bounds on the native interval.
/// A retained circular conic can use its full disk box after a geometric decline.
fn native_subcurve_outer_bounds(curve: &BezierSubcurve2) -> Classification<Aabb2> {
    let bounds = match curve {
        BezierSubcurve2::Quadratic(curve) => curve.control_hull_box(),
        BezierSubcurve2::Cubic(curve) => curve.control_hull_box(),
        BezierSubcurve2::RationalQuadratic(curve) => curve.certified_bounds(),
        BezierSubcurve2::Rational(curve) => curve.certified_bounds_classified(),
    };
    let bounds = crate::policy::classification_after_work(bounds);
    if !matches!(bounds, Classification::Uncertain(reason) if !reason.is_resource_failure()) {
        return bounds;
    }
    let Some((_, circle)) = retained_circular_support(curve) else {
        return bounds;
    };
    // Mixed-weight major-circle charts are finite even though their rational
    // control hull is not convex. Retained circular provenance certifies the
    // complete image lies in this exact full-circle envelope, which is a
    // conservative broad-phase fallback when quotient-extremum isolation did
    // not produce a tighter box.
    let radius = match circle.radius_squared.clone().sqrt() {
        Ok(radius) => radius,
        Err(_) => return bounds,
    };
    Aabb2::from_point(circle.center.clone()).expanded_by(&radius)
}

/// Returns both the implicit quadratic coefficients and the shared circle definition
/// when the rational span retains both construction records.
pub(crate) fn retained_circular_support(
    curve: &BezierSubcurve2,
) -> Option<(
    &triomphe::Arc<[crate::Real; 6]>,
    &triomphe::Arc<crate::rational_bezier::RationalQuadraticCircle2>,
)> {
    let (implicit, circular) = match curve {
        BezierSubcurve2::RationalQuadratic(curve) => (
            curve.retained_implicit_quadratic_conic(),
            curve.retained_circular_conic(),
        ),
        BezierSubcurve2::Rational(curve) => (
            curve.retained_implicit_quadratic_conic(),
            curve.retained_circular_conic(),
        ),
        BezierSubcurve2::Quadratic(_) | BezierSubcurve2::Cubic(_) => return None,
    };
    Some((implicit?, circular?))
}

/// Identifies the native span family for restrictions and exact-operation diagnostics.
pub(crate) const fn subcurve_family(curve: &BezierSubcurve2) -> CurveFamily2 {
    match curve {
        BezierSubcurve2::Quadratic(_) => CurveFamily2::QuadraticBezier,
        BezierSubcurve2::Cubic(_) => CurveFamily2::CubicBezier,
        BezierSubcurve2::RationalQuadratic(_) => CurveFamily2::RationalQuadraticBezier,
        BezierSubcurve2::Rational(_) => CurveFamily2::RationalBezier,
    }
}

impl CurveSupport2 {
    /// Retain the original support field independently of region bookkeeping.
    /// A polynomial support shares the selected graph, including its domain
    /// and correlated endpoints. Copying the support preserves that owner.
    pub(crate) fn from_fragment(fragment: &BezierSplitFragment2) -> Self {
        match fragment {
            BezierSplitFragment2::Polynomial(branch) => Self::Polynomial(branch.clone()),
            BezierSplitFragment2::Materialized { curve, .. }
            | BezierSplitFragment2::RetainedBezier {
                source_curve: curve,
                ..
            } => Self::Bezier(curve.clone()),
            BezierSplitFragment2::AnalyticParallel(fragment) => {
                Self::Parallel(fragment.parallel().clone())
            }
            BezierSplitFragment2::AlgebraicChord(chord) => Self::Line(chord.clone()),
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
                Self::Circle(fragment.clone())
            }
            BezierSplitFragment2::SelectedFiber(fragment) => match fragment.source() {
                BezierSelectedFiberSource2::Rational(curve) => {
                    Self::Bezier(BezierSubcurve2::Rational(curve.clone()))
                }
                BezierSelectedFiberSource2::AnalyticParallel(parallel) => {
                    Self::Parallel(parallel.clone())
                }
            },
        }
    }

    /// Publishes a range whose strict order and membership in this support
    /// have already been certified by the calling operation.
    ///
    /// Endpoint images, when supplied, correspond to ascending source order
    /// and preserve the selected parameter-to-point relation. Ordinary Bezier,
    /// analytic, line and circle ranges retain lazy endpoint evaluators;
    /// selected-fiber ranges require their certified point images. Traversal
    /// is applied after restriction without changing the source chart.
    /// A refused polynomial branch owner blocks subdivision even when
    /// the endpoints have already been supplied.
    pub(crate) fn restrict_with_policy(
        &self,
        range: CurveParameterRange2,
        endpoint_images: Option<[CurvePoint2; 2]>,
        reversed: bool,
        policy: &CurveContext,
    ) -> crate::ExactCurveResult<BezierSplitFragment2> {
        if let Self::Polynomial(branch) = self {
            let mut restricted = match endpoint_images {
                Some(points) => branch.restricted_with_certified_endpoints(range, points),
                None => branch.restricted(range.start().clone(), range.end().clone(), policy)?,
            };
            if restricted.is_reversed() != reversed {
                restricted = restricted.reversed();
            }
            return crate::ExactCurveError::decided_for(
                crate::CurveOperation2::Subdivision,
                self.family(),
                BezierSplitFragment2::polynomial(restricted),
            );
        }
        self.restrict_certified(range, endpoint_images, reversed, policy)
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Subdivision,
                    self.family(),
                    cause,
                )
            })
    }

    /// Restricts an already selected support without evaluating a new
    /// polynomial fiber. Polynomial callers must provide both certified
    /// endpoint images; callers needing their evaluation use
    /// `restrict_with_policy` and preserve any resulting typed blocker.
    /// Even an unchanged chord or semicircle consumes its construction
    /// evidence. Incompatible policies, work refusals and failure to
    /// allocate a restricted branch or its endpoint evidence stop publication.
    /// Even the native identity interval requires a live work scope.
    pub(crate) fn restrict_certified(
        &self,
        range: CurveParameterRange2,
        endpoint_images: Option<[CurvePoint2; 2]>,
        reversed: bool,
        policy: &CurveContext,
    ) -> CurveResult<BezierSplitFragment2> {
        crate::policy::check_curve_work()?;
        if let Self::Polynomial(branch) = self {
            let points = endpoint_images.ok_or_else(|| {
                CurveError::Topology(
                    "a certified polynomial restriction requires its endpoint images".into(),
                )
            })?;
            let mut restricted = branch.restricted_with_certified_endpoints(range, points);
            if restricted.is_reversed() != reversed {
                restricted = restricted.reversed();
            }
            return crate::storage::require_slots(BezierSplitFragment2::polynomial(restricted));
        }
        let selected_source = match self {
            Self::Bezier(curve) if endpoint_images.is_some() => Some(
                BezierSelectedFiberSource2::Rational(RationalBezier2::try_from_subcurve(curve)?),
            ),
            Self::Parallel(parallel) if endpoint_images.is_some() => Some(
                BezierSelectedFiberSource2::AnalyticParallel(parallel.clone()),
            ),
            _ => None,
        };
        let fragment = if let Some(source) = selected_source {
            let [start_point, end_point] = endpoint_images.ok_or_else(|| {
                CurveError::Topology(
                    "a selected rational restriction requires its certified endpoint images".into(),
                )
            })?;
            BezierSplitFragment2::SelectedFiber(BezierSelectedFiberFragment2::new(
                source,
                range,
                start_point,
                end_point,
            ))
        } else {
            match self {
                Self::Polynomial(_) => unreachable!("polynomial restrictions are handled above"),
                Self::Bezier(curve) => {
                    let (Some(start), Some(end)) = (
                        range.start().as_bezier_parameter(),
                        range.end().as_bezier_parameter(),
                    ) else {
                        return Err(CurveError::Topology(
                            "a selected rational restriction requires its certified endpoint images".into(),
                        ));
                    };
                    if !reversed && range == CurveParameterRange2::unit() {
                        return Ok(BezierSplitFragment2::Materialized {
                            start: start.clone(),
                            end: end.clone(),
                            curve: curve.clone(),
                        });
                    }
                    BezierSplitFragment2::RetainedBezier {
                        reversed: false,
                        start: start.clone(),
                        end: end.clone(),
                        source_curve: curve.clone(),
                        start_image: crate::BezierAlgebraicEndpointImage2::for_boundary(
                            curve, start, policy,
                        )?,
                        end_image: crate::BezierAlgebraicEndpointImage2::for_boundary(
                            curve, end, policy,
                        )?,
                    }
                }
                Self::Parallel(parallel) => {
                    let (Some(start), Some(end)) = (
                        range.start().as_bezier_parameter(),
                        range.end().as_bezier_parameter(),
                    ) else {
                        return Err(CurveError::Topology(
                            "a selected analytic restriction requires its certified endpoint images".into(),
                        ));
                    };
                    BezierSplitFragment2::AnalyticParallel(
                        crate::BezierParallelFragment2::from_certified_range(
                            parallel.clone(),
                            BezierParameterRange2::new_validated(start.clone(), end.clone()),
                            false,
                        ),
                    )
                }
                Self::Line(chord) => {
                    let (Some(start), Some(end)) = (
                        range.start().as_algebraic_chord(),
                        range.end().as_algebraic_chord(),
                    ) else {
                        return Err(CurveError::InvalidCurveParameter);
                    };
                    if start.is_endpoint_of(chord, true) && end.is_endpoint_of(chord, false) {
                        chord.validate_policy(policy)?;
                        crate::policy::require_projection(chord.consume_policy(policy))?;
                        let fragment = BezierSplitFragment2::AlgebraicChord(chord.clone());
                        return if reversed {
                            fragment.reversed()
                        } else {
                            Ok(fragment)
                        };
                    }
                    BezierSplitFragment2::AlgebraicChord(
                        crate::BezierAlgebraicChord2::from_certified_ordered_parameter_range(
                            chord, start, end, policy,
                        )?,
                    )
                }
                Self::Circle(source) => {
                    let (Some(start), Some(end)) = (
                        range.start().as_algebraic_cusp(),
                        range.end().as_algebraic_cusp(),
                    ) else {
                        return Err(CurveError::InvalidCurveParameter);
                    };
                    return source
                        .restrict_certified(start, end, reversed, policy)
                        .map(BezierSplitFragment2::AlgebraicCuspSemicircle);
                }
            }
        };
        if reversed {
            fragment.reversed()
        } else {
            Ok(fragment)
        }
    }

    /// Geometric family attributed to this support in restriction and intersection diagnostics.
    pub(crate) const fn family(&self) -> CurveFamily2 {
        match self {
            Self::Polynomial(_) => CurveFamily2::ImplicitPolynomial,
            Self::Bezier(curve) => subcurve_family(curve),
            Self::Line(_) => CurveFamily2::Line,
            Self::Parallel(_) => CurveFamily2::AnalyticParallel,
            Self::Circle(_) => CurveFamily2::CircularArc,
        }
    }

    /// Borrows the native span after pair dispatch has selected a Bézier operand. Other variants panic.
    pub(crate) fn bezier(&self) -> &BezierSubcurve2 {
        match self {
            Self::Bezier(curve) => curve,
            Self::Parallel(_) => {
                unreachable!("parallel/rational dispatch requires a Bezier carrier")
            }
            Self::Line(_) | Self::Circle(_) | Self::Polynomial(_) => {
                unreachable!("cusp/rational dispatch requires a Bezier carrier")
            }
        }
    }

    /// Borrows the procedural support after dispatch has selected a parallel. Other variants panic.
    pub(crate) fn parallel(&self) -> &BezierParallel2 {
        match self {
            Self::Parallel(parallel) => parallel,
            Self::Bezier(_) => {
                unreachable!("analytic pair dispatch requires a parallel carrier")
            }
            Self::Line(_) | Self::Circle(_) | Self::Polynomial(_) => {
                unreachable!("cusp/parallel dispatch requires a parallel carrier")
            }
        }
    }

    /// Borrows the retained fragment after dispatch has selected a circle. Other variants panic.
    pub(crate) fn circle(&self) -> &crate::BezierAlgebraicCuspSemicircleFragment2 {
        match self {
            Self::Circle(fragment) => fragment,
            Self::Bezier(_) | Self::Parallel(_) | Self::Line(_) | Self::Polynomial(_) => {
                unreachable!("algebraic-cusp dispatch requires a cusp carrier")
            }
        }
    }

    /// Evaluates a scalar support coordinate when both point coordinates can be represented.
    /// The caller owns finite-span clipping. A selected graph point can
    /// lack a stored coordinate pair even at a rational parameter. Return
    /// Unsupported for that view and preserve a refused evaluation owner
    /// or an undecided predicate as its own uncertainty.
    pub(crate) fn point_at(
        &self,
        parameter: &crate::Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::Point2>> {
        match self {
            Self::Polynomial(branch) => Ok(
                match crate::ExactCurveError::classify_result(
                    crate::Curve2::from_shared_polynomial_branch(
                        branch,
                        crate::CurveOperation2::Evaluation,
                    )
                    .and_then(|curve| {
                        curve.point_at_with_policy(&parameter.clone().into(), policy)
                    }),
                )? {
                    Classification::Decided(point) => {
                        point.into_value().coordinates().cloned().map_or(
                            Classification::Uncertain(UncertaintyReason::Unsupported),
                            Classification::Decided,
                        )
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                },
            ),
            Self::Bezier(curve) => Ok(curve.point_at_affine_with_policy(parameter, policy)),
            Self::Parallel(parallel) => parallel.point_at_with_policy(parameter, policy),
            Self::Line(chord) => match chord.exact_line() {
                Some(line) => line
                    .point_at(parameter.clone())
                    .map(Classification::Decided),
                None => Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
            },
            Self::Circle(fragment) => {
                Ok(match fragment.semicircle().point_at(parameter, policy)? {
                    Classification::Decided(point) => point.exact_point(policy)?.map_or(
                        Classification::Uncertain(UncertaintyReason::Unsupported),
                        Classification::Decided,
                    ),
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                })
            }
        }
    }

    /// Evaluates the scalar-chart first derivative as two represented coordinates.
    /// Point-ordered lines require represented endpoints. This support-level query
    /// returns Unsupported for selected circles and joint graph derivatives
    /// without a represented pair. Failure to allocate a temporary curve
    /// for graph evaluation propagates before testing that view.
    pub(crate) fn derivative_at(
        &self,
        parameter: &crate::Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveDerivative2>> {
        match self {
            Self::Polynomial(branch) => Ok(
                match crate::ExactCurveError::classify_result(
                    crate::Curve2::from_shared_polynomial_branch(
                        branch,
                        crate::CurveOperation2::Evaluation,
                    )
                    .and_then(|curve| {
                        curve.derivative_at_with_policy(&parameter.clone().into(), policy)
                    }),
                )? {
                    Classification::Decided(vector) => {
                        vector.into_value().represented_coordinates().map_or(
                            Classification::Uncertain(UncertaintyReason::Unsupported),
                            |(dx, dy)| {
                                Classification::Decided(CurveDerivative2::new(
                                    dx.clone(),
                                    dy.clone(),
                                ))
                            },
                        )
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                },
            ),
            Self::Bezier(curve) => RationalBezier2::try_from_subcurve(curve)
                .map(|curve| curve.derivative_at_affine_classified(parameter, policy)),
            Self::Parallel(parallel) => parallel.derivative_at_with_policy(parameter, policy),
            Self::Line(chord) => match chord.exact_line() {
                Some(line) => Ok(Classification::Decided(CurveDerivative2::new(
                    line.end().x() - line.start().x(),
                    line.end().y() - line.start().y(),
                ))),
                None => Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
            },
            Self::Circle(_) => Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
        }
    }

    /// Bounds the active finite image. Native hulls only certify their unit
    /// chart. Exterior ranges use a pole-free represented enclosure.
    /// A selected circle requires its range qualification even when
    /// the box encloses its entire support. Work and storage failures
    /// block even a cached or optional proof.
    pub(crate) fn certified_outer_bounds(
        &self,
        range: &CurveParameterRange2,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> Classification<Aabb2> {
        crate::policy::classify_with_work(|| match self {
            Self::Polynomial(branch) => crate::ExactCurveError::classify_result(
                crate::Curve2::from_shared_polynomial_branch(
                    branch,
                    crate::CurveOperation2::Evaluation,
                )
                .and_then(|curve| curve.bounds().cloned()),
            )
            .unwrap_or_else(crate::policy::projection_failure),
            Self::Bezier(curve) => subcurve_certified_outer_bounds(curve, range, policy),
            Self::Parallel(parallel) => {
                if let Some(bounds) = decided!(unit_chart_bounds(range, policy, || {
                    parallel
                        .conservative_bounds()
                        .unwrap_or_else(crate::policy::projection_failure)
                })) {
                    return Classification::Decided(bounds);
                }
                let source = match parallel.source() {
                    crate::BezierParallelSource2::Quadratic(curve) => {
                        BezierSubcurve2::Quadratic(curve.clone())
                    }
                    crate::BezierParallelSource2::Cubic(curve) => {
                        BezierSubcurve2::Cubic(curve.clone())
                    }
                    crate::BezierParallelSource2::Rational(curve) => {
                        BezierSubcurve2::Rational(curve.clone())
                    }
                };
                let bounds = decided!(subcurve_certified_outer_bounds(&source, range, policy));
                bounds.expanded_by(&parallel.distance().abs())
            }
            Self::Line(chord) => chord
                .conservative_bounds_refined(refinement_steps, policy)
                .unwrap_or_else(crate::policy::projection_failure),
            Self::Circle(fragment) => {
                decided!(fragment.consume_policy(policy));
                fragment
                    .semicircle()
                    .conservative_bounds_refined(refinement_steps, policy)
                    .unwrap_or_else(crate::policy::projection_failure)
            }
        })
    }

    /// Checks whether the caller can skip self-incidence discovery on this range.
    /// Chords and selected semicircles rely on their admitted local charts.
    /// A graph branch requires containment and an injective image. Bézier and
    /// parallel certificates additionally require containment in the native unit chart.
    /// A geometric decline keeps self-incidence discovery enabled.
    /// A refused proof blocks discovery before it can be cached as a miss.
    pub(crate) fn certified_injective_image(
        &self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        use crate::policy::{decided_after_work, optional_coordinate_proof};
        decided!(decided_after_work(()));
        let contained = |domain| {
            optional_coordinate_proof(
                CurveParameterDomain2::new(domain, None)
                    .contains_finite_range(range, &policy.strict_counterpart()),
            )
        };
        if let Self::Polynomial(branch) = self {
            // A selected graph is injective in its source abscissa. Its
            // admitted similarities, including retained rational maps certified
            // as exact similarities, are invertible; a general image map needs
            // its own injectivity proof on the source domain rectangle, which
            // contains every source point, before suppressing self events.
            return decided_after_work(
                (decided!(crate::policy::optional_predicate(
                    branch.certify_similarity_view()
                ))
                .is_some()
                    || decided!(branch.has_injective_affine_view())
                    || decided!(branch.injective_image_orientation()).is_some()
                    || decided!(branch.has_injective_parameter_coordinate()))
                    && decided!(contained(branch.parameter_range())) == Some(true),
            );
        }
        if matches!(self, Self::Line(_) | Self::Circle(_)) {
            return Classification::Decided(true);
        }
        if decided!(contained(&CurveParameterRange2::unit())) != Some(true) {
            return Classification::Decided(false);
        }
        decided_after_work(match self {
            Self::Bezier(curve) => {
                decided!(optional_coordinate_proof(
                    curve.certified_injective_image(policy)
                )) == Some(true)
            }
            Self::Parallel(parallel) => {
                decided!(parallel.range_has_certified_injective_axis(range, policy))
                    || match decided!(optional_coordinate_proof(
                        parallel.exact_rational_parallel_component(policy)
                    ))
                    .flatten()
                    {
                        Some(curve) => decided!(curve.has_certified_injective_axis(policy)),
                        None => false,
                    }
            }
            Self::Line(_) | Self::Circle(_) | Self::Polynomial(_) => {
                unreachable!("injectivity handled above")
            }
        })
    }

    /// Returns a rational span for a Bézier or a recognized rational parallel.
    /// Other support variants remain with their own intersection owner.
    /// Work denial stops publication of both an exact component and a
    /// decision that no rational specialization is available.
    pub(crate) fn exact_rational_component(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<RationalBezier2>>> {
        crate::policy::classify_result_with_work(|| match self {
            Self::Bezier(curve) => RationalBezier2::try_from_subcurve(curve)
                .map(Some)
                .map(Classification::Decided),
            Self::Parallel(parallel) => parallel.exact_rational_parallel_component(policy),
            Self::Line(_) => Ok(Classification::Decided(None)),
            Self::Circle(_) => Ok(Classification::Decided(None)),
            Self::Polynomial(_) => Ok(Classification::Decided(None)),
        })
    }
}

#[cfg(test)]
mod bounds_tests;

/// Checks support-chart ownership, enclosures, singularities and transport across restrictions.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
        BezierParameterPolynomial, Curve2, CurveCertainty, Point2, QuadraticBezier2, Real,
    };

    use crate::test_support::{decided, decided_ok};

    /// Checks cubic parallels under affine reparameterization, reversal and homogeneous gauge changes.
    #[test]
    fn finite_parallel_derivatives_preserve_affine_charts_and_gauges() {
        let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
        // P(t)=(t²-1,t³-t), and its independently expanded chart P(4s-2).
        let source = crate::CubicBezier2::new(
            Point2::from_values(-1, 0),
            Point2::new((-1).into(), q(-1, 3)),
            Point2::new(q(-2, 3), q(-2, 3)),
            Point2::from_values(0, 0),
        );
        let chart = crate::CubicBezier2::new(
            Point2::from_values(3, -6),
            Point2::new(q(-7, 3), q(26, 3)),
            Point2::new(q(-7, 3), q(-26, 3)),
            Point2::from_values(3, 6),
        );
        let mut sources = vec![crate::BezierParallelSource2::Cubic(source.clone())];
        for gauge in [1, -3] {
            sources.push(crate::BezierParallelSource2::Rational(
                RationalBezier2::try_new(
                    source.control_points().into_iter().cloned().collect(),
                    vec![Real::from(gauge); 4],
                )
                .unwrap(),
            ));
        }
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for distance in [Real::zero(), q(1, 10)] {
                // Direct differentiation of the explicit offset gives these
                // values at t=±2 and t=0; no kernel derivative supplies them.
                let outer_scale = Real::one()
                    - ((Real::from(26) * &distance)
                        / (Real::from(137) * Real::from(137).sqrt().unwrap()))
                    .unwrap();
                let expected = [
                    (
                        -2,
                        -Real::from(4) * &outer_scale,
                        Real::from(11) * &outer_scale,
                    ),
                    (0, Real::zero(), Real::from(2) * &distance - Real::one()),
                    (
                        2,
                        Real::from(4) * &outer_scale,
                        Real::from(11) * &outer_scale,
                    ),
                ];
                let chart = CurveSupport2::Parallel(chart.parallel_left(distance.clone()).unwrap());
                assert_eq!(chart.family(), CurveFamily2::AnalyticParallel);
                for source in &sources {
                    let parallel =
                        BezierParallel2::from_source(source.clone(), distance.clone()).unwrap();
                    for reversed in [false, true] {
                        let support = CurveSupport2::Parallel(if reversed {
                            parallel.reversed().unwrap()
                        } else {
                            parallel.clone()
                        });
                        for (t, dx, dy) in &expected {
                            let parameter = Real::from(if reversed { 1 - t } else { *t });
                            let derivative = decided_ok(support.derivative_at(&parameter, &policy));
                            let point = decided_ok(support.point_at(&parameter, &policy));
                            let source_point = if *t == 0 {
                                Point2::from_values(-1, 0)
                            } else {
                                Point2::from_values(3, 3 * t)
                            };
                            let expected_point = if *t == 0 {
                                source_point.translated(distance.clone(), Real::zero())
                            } else {
                                let speed = Real::from(137).sqrt().unwrap();
                                source_point.translated(
                                    ((Real::from(-11) * &distance) / &speed).unwrap(),
                                    ((Real::from(2 * t) * &distance) / speed).unwrap(),
                                )
                            };
                            assert_eq!(
                                CurvePoint2::from(point)
                                    .same_point(&expected_point.into(), &policy),
                                Classification::Decided(true)
                            );
                            let factor = Real::from(if reversed { -1 } else { 1 });
                            for (actual, expected) in [(derivative.dx(), dx), (derivative.dy(), dy)]
                            {
                                assert_eq!(
                                    crate::classify::is_zero(
                                        &(actual - &factor * expected),
                                        &policy
                                    ),
                                    Some(true),
                                    "t={t}, reversed={reversed}, source={source:?}"
                                );
                            }
                            let chart_derivative =
                                decided_ok(chart.derivative_at(&q(t + 2, 4), &policy));
                            for (actual, expected) in
                                [(chart_derivative.dx(), dx), (chart_derivative.dy(), dy)]
                            {
                                assert_eq!(
                                    crate::classify::is_zero(
                                        &(actual - Real::from(4) * expected),
                                        &policy
                                    ),
                                    Some(true)
                                );
                            }
                        }
                    }
                }
            }
        }
    }

    /// Requires self-incidence discovery on the full parabola parallel and injectivity on three cusp-free ranges.
    #[test]
    fn parallel_injectivity_requires_regularity_on_the_requested_range() {
        let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
        // P(u)=(2u-1,(2u-1)^2) has a strictly increasing x coordinate.
        // Its distance-one left parallel visits (0,5/4) at the two
        // distinct parameters (2-sqrt(3))/4 and (2+sqrt(3))/4.
        let source = QuadraticBezier2::new(
            Point2::from_values(-1, 1),
            Point2::from_values(0, -1),
            Point2::from_values(1, 1),
        );
        let root = Real::from(3).sqrt().unwrap();
        let parameters = [
            ((Real::from(2) - &root) / Real::from(4)).unwrap(),
            ((Real::from(2) + root) / Real::from(4)).unwrap(),
        ];
        let expected = CurvePoint2::from(Point2::new(Real::zero(), q(5, 4)));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reversed in [false, true] {
                let parallel = source.parallel_left(Real::one()).unwrap();
                let parallel = if reversed {
                    parallel.reversed().unwrap()
                } else {
                    parallel
                };
                for parameter in &parameters {
                    let point = decided_ok(parallel.point_at_with_policy(parameter, &policy));
                    assert_eq!(
                        CurvePoint2::from(point).same_point(&expected, &policy),
                        Classification::Decided(true),
                    );
                }
                let support = CurveSupport2::Parallel(parallel);
                assert!(!decided(support.certified_injective_image(
                    &CurveParameterRange2::unit(),
                    &policy
                )));
                // Both exterior branches and the oppositely oriented middle
                // branch remain injective on their actual cusp-free ranges.
                for (lower, upper) in [(q(0, 1), q(1, 8)), (q(3, 8), q(5, 8)), (q(7, 8), q(1, 1))] {
                    let range = CurveParameterRange2::new_validated(lower.into(), upper.into());
                    assert!(decided(support.certified_injective_image(&range, &policy)));
                }
            }
            for distance in [Real::zero(), -Real::one()] {
                let support = CurveSupport2::Parallel(source.parallel_left(distance).unwrap());
                assert!(decided(support.certified_injective_image(
                    &CurveParameterRange2::unit(),
                    &policy
                )));
            }
        }
    }

    /// Checks vanishing derivatives at both isolated cusps and nonzero derivatives on the opposite sheet.
    #[test]
    fn finite_parallel_cusp_derivatives_retain_the_selected_normal_sheet() {
        let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
        // P(t)=(t,(t-2)²). The left parallel at distance one has two
        // exterior cusps; the right parallel has derivative 2P' there.
        let source = QuadraticBezier2::new(
            Point2::from_values(0, 4),
            Point2::new(q(1, 2), 2.into()),
            Point2::from_values(1, 1),
        );
        let range = CurveParameterRange2::new_validated(Real::one().into(), Real::from(3).into());
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let parallel = source.parallel_left(Real::one()).unwrap();
            let analysis = decided(
                parallel
                    .singularity_analysis_with_policy(&range, &policy)
                    .unwrap(),
            );
            assert!(analysis.source_is_regular());
            assert_eq!(analysis.parallel_cusps().len(), 2);
            let delta = ((Real::from(4).root_n(3).unwrap() - Real::one())
                .sqrt()
                .unwrap()
                / Real::from(2))
            .unwrap();
            for (cusp, expected) in analysis
                .parallel_cusps()
                .iter()
                .zip([Real::from(2) - &delta, Real::from(2) + delta])
            {
                // The isolated cusp stays a selected root; it equals the
                // independently derived radical exactly.
                assert_eq!(
                    crate::CurveParameter2::from(cusp.clone())
                        .same_value(&expected.clone().into(), &policy)
                        .unwrap(),
                    Classification::Decided(true)
                );
                let parameter = &expected;
                for reversed in [false, true] {
                    let (support, parameter) = if reversed {
                        (parallel.reversed().unwrap(), Real::one() - parameter)
                    } else {
                        (parallel.clone(), parameter.clone())
                    };
                    let derivative = decided(
                        CurveSupport2::Parallel(support)
                            .derivative_at(&parameter, &policy)
                            .unwrap(),
                    );
                    assert_eq!(derivative.zero_status(), hyperreal::ZeroKnowledge::Zero);
                }
                let other = CurveSupport2::Parallel(source.parallel_left(-Real::one()).unwrap());
                let derivative = decided_ok(other.derivative_at(parameter, &policy));
                assert_eq!(
                    crate::classify::is_zero(&(derivative.dx() - Real::from(2)), &policy),
                    Some(true)
                );
                assert_eq!(
                    crate::classify::is_zero(
                        &(derivative.dy() - Real::from(4) * (parameter - Real::from(2))),
                        &policy
                    ),
                    Some(true)
                );
            }
        }
    }

    /// Separates true rational poles from stationary source parameters, including the zero-distance case.
    #[test]
    fn parallel_source_tangents_exclude_poles_and_undefined_normals() {
        let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
        let rational = RationalBezier2::try_new(
            vec![Point2::from_values(0, 0), Point2::from_values(1, 1)],
            vec![Real::one(), -Real::one()],
        )
        .unwrap();
        let stationary = QuadraticBezier2::new(
            Point2::from_values(4, 0),
            Point2::from_values(2, 0),
            Point2::from_values(1, 0),
        );
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for distance in [Real::zero(), Real::one()] {
                let parallel = rational.parallel_left(distance.clone()).unwrap();
                assert_eq!(
                    parallel.source_point_at(&q(1, 2), &policy),
                    Classification::Uncertain(UncertaintyReason::Boundary)
                );
                assert_eq!(
                    parallel.source_tangent_at(&q(1, 2), &policy).unwrap(),
                    Classification::Uncertain(UncertaintyReason::Boundary)
                );
                let support = CurveSupport2::Parallel(parallel.clone());
                assert_eq!(
                    support.derivative_at(&q(1, 2), &policy).unwrap(),
                    Classification::Uncertain(UncertaintyReason::Boundary)
                );
                for t in [-1, 2] {
                    assert_eq!(
                        parallel.source_point_at(&Real::from(t), &policy),
                        Classification::Decided(Point2::new(q(-t, 1 - 2 * t), q(-t, 1 - 2 * t)))
                    );
                    assert_eq!(
                        parallel.source_tangent_at(&Real::from(t), &policy).unwrap(),
                        Classification::Decided((-Real::one(), -Real::one()))
                    );
                    let derivative = decided_ok(support.derivative_at(&Real::from(t), &policy));
                    assert_eq!(derivative.dx(), &q(-1, 9));
                    assert_eq!(derivative.dy(), &q(-1, 9));
                }
                let parallel = stationary.parallel_left(distance.clone()).unwrap();
                assert_eq!(
                    parallel.source_tangent_at(&Real::from(2), &policy).unwrap(),
                    Classification::Uncertain(UncertaintyReason::Boundary)
                );
                let derivative = CurveSupport2::Parallel(parallel)
                    .derivative_at(&Real::from(2), &policy)
                    .unwrap();
                if distance == Real::zero() {
                    assert_eq!(
                        decided(derivative).zero_status(),
                        hyperreal::ZeroKnowledge::Zero
                    );
                } else {
                    assert_eq!(
                        derivative,
                        Classification::Uncertain(UncertaintyReason::Boundary)
                    );
                }
            }
        }
    }

    /// Checks an interior representative of an exterior interval under each traversal.
    #[test]
    fn retained_parallel_representatives_use_their_finite_support_range() {
        let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
        let parallel = QuadraticBezier2::new(
            Point2::from_values(0, 0),
            Point2::new(q(1, 2), Real::zero()),
            Point2::from_values(1, 0),
        )
        .parallel_left(Real::one())
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reversed in [false, true] {
                // This straight parallel is regular on every finite range.
                let fragment = crate::BezierParallelFragment2::from_certified_range(
                    parallel.clone(),
                    BezierParameterRange2::new_validated(
                        BezierParameter2::Exact(Real::from(2)),
                        BezierParameter2::Exact(Real::from(4)),
                    ),
                    reversed,
                );
                let point = decided_ok(fragment.representative_point(&policy));
                assert_eq!(point.y(), &Real::one());
                assert_eq!(
                    crate::classify::compare_reals(point.x(), &Real::from(2), &policy),
                    Some(std::cmp::Ordering::Greater)
                );
                assert_eq!(
                    crate::classify::compare_reals(point.x(), &Real::from(4), &policy),
                    Some(std::cmp::Ordering::Less)
                );
            }
        }
    }

    /// Separates a unit-chart certificate from exterior loops, collapsed spans and retraced circle images.
    #[test]
    fn injectivity_certificates_own_their_domain_and_circle_chart() {
        let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let cubic = CurveSupport2::Bezier(BezierSubcurve2::Cubic(crate::CubicBezier2::new(
                Point2::from_values(-1, 0),
                Point2::new((-1).into(), q(-1, 3)),
                Point2::new(q(-2, 3), q(-2, 3)),
                Point2::from_values(0, 0),
            )));
            assert!(decided(cubic.certified_injective_image(
                &CurveParameterRange2::unit(),
                &policy
            )));
            for t in [-2, -1, 0, 1, 2] {
                let derivative = decided_ok(cubic.derivative_at(&Real::from(t), &policy));
                assert_eq!(derivative.dx(), &Real::from(2 * t));
                assert_eq!(derivative.dy(), &Real::from(3 * t * t - 1));
            }

            for (start, end) in [(-2, 2), (2, -2)] {
                let range = CurveParameterRange2::new_validated(
                    Real::from(start).into(),
                    Real::from(end).into(),
                );
                assert!(!decided(cubic.certified_injective_image(&range, &policy)));
            }
            let arc = crate::CircularArc2::try_from_center(
                Point2::from_values(1, 0),
                Point2::from_values(0, 1),
                Point2::from_values(0, 0),
                false,
            )
            .unwrap();
            let (implicit, circle) = crate::arc_bezier::circular_conic_provenance(&arc).unwrap();
            let quadratic = RationalBezier2::try_new(
                vec![
                    Point2::from_values(1, 0),
                    Point2::from_values(1, 1),
                    Point2::from_values(0, 1),
                ],
                vec![Real::one(), q(1, 2).sqrt().unwrap(), Real::one()],
            )
            .unwrap()
            .with_implicit_quadratic_conic(implicit, Some(circle));
            let elevated = BezierSubcurve2::Rational(quadratic.elevated_to_degree(5).unwrap());
            assert!(elevated.has_certified_injective_image(&policy));
            let collapsed = decided(
                quadratic
                    .subcurve_between_exact_with_policy(&q(1, 2), &q(1, 2), &policy)
                    .unwrap(),
            );
            assert!(collapsed.retained_circular_conic().is_some());
            assert!(!BezierSubcurve2::Rational(collapsed).has_certified_injective_image(&policy));
            // s=4t(1-t), C(s)=((1-s²)/(1+s²),2s/(1+s²)) retraces
            // a circular arc. Its genuine circle equation is not injectivity.
            let retraced = RationalBezier2::try_new(
                vec![
                    Point2::from_values(1, 0),
                    Point2::from_values(1, 2),
                    Point2::new(q(-5, 11), q(8, 11)),
                    Point2::from_values(1, 2),
                    Point2::from_values(1, 0),
                ],
                vec![Real::one(), Real::one(), q(11, 3), Real::one(), Real::one()],
            )
            .unwrap()
            .with_implicit_quadratic_conic(
                quadratic
                    .retained_implicit_quadratic_conic()
                    .unwrap()
                    .clone(),
                quadratic.retained_circular_conic().cloned(),
            );
            let retraced = BezierSubcurve2::Rational(retraced);
            assert!(!retraced.has_certified_injective_image(&policy));
            assert_eq!(
                retraced.point_at_with_policy(&q(1, 4), &policy),
                retraced.point_at_with_policy(&q(3, 4), &policy)
            );
        }
    }

    /// Encloses a parabola across its exterior minimum and the displaced samples on both parallels.
    #[test]
    fn exterior_bounds_include_interior_extrema_and_parallel_displacement() {
        let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
        // P(t) = (t, (t-2)^2) has its minimum outside the native unit chart.
        let source = QuadraticBezier2::new(
            Point2::from_values(0, 4),
            Point2::new(q(1, 2), 2.into()),
            Point2::from_values(1, 1),
        );
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (start, end) in [(1, 3), (3, 1)] {
                let range = CurveParameterRange2::new_validated(
                    Real::from(start).into(),
                    Real::from(end).into(),
                );
                for distance in [-1, 0, 1] {
                    let support = if distance == 0 {
                        CurveSupport2::Bezier(BezierSubcurve2::Quadratic(source.clone()))
                    } else {
                        CurveSupport2::Parallel(source.parallel_left(q(distance, 4)).unwrap())
                    };
                    let bounds = decided(support.certified_outer_bounds(&range, 0, &policy));
                    for n in 4..=12 {
                        let point = decided_ok(support.point_at(&q(n, 4), &policy));
                        assert_eq!(
                            bounds.contains_point_with_policy(&point, &policy),
                            Classification::Decided(true)
                        );
                    }
                }
            }
        }
    }

    /// Bounds restrictions on either side of a rational pole and rejects a range spanning it.
    #[test]
    fn finite_bounds_exclude_poles_elsewhere_in_the_native_chart() {
        let source = RationalBezier2::try_new(
            vec![Point2::from_values(0, 0), Point2::from_values(1, 1)],
            vec![Real::one(), -Real::one()],
        )
        .unwrap();
        assert!(matches!(
            source.certified_bounds_classified(),
            Classification::Uncertain(_)
        ));
        let supports = [
            CurveSupport2::Bezier(BezierSubcurve2::Rational(source.clone())),
            CurveSupport2::Parallel(source.parallel_left(Real::one()).unwrap()),
        ];
        let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
        for support in supports {
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                for (start, end) in [(q(0, 1), q(1, 4)), (q(3, 4), q(1, 1))] {
                    let range = CurveParameterRange2::new_validated(
                        start.clone().into(),
                        end.clone().into(),
                    );
                    let bounds = decided(support.certified_outer_bounds(&range, 0, &policy));
                    for parameter in [&start, &end] {
                        let point = decided_ok(support.point_at(parameter, &policy));
                        assert_eq!(
                            bounds.contains_point_with_policy(&point, &policy),
                            Classification::Decided(true)
                        );
                    }
                }
                let crossing_pole =
                    CurveParameterRange2::new_validated(q(1, 4).into(), q(3, 4).into());
                assert!(matches!(
                    support.certified_outer_bounds(&crossing_pole, 0, &policy),
                    Classification::Uncertain(_)
                ));
            }
        }
    }

    /// Checks lazy algebraic endpoints and source-chart evaluation under restriction and traversal reversal.
    #[test]
    fn certified_bezier_ranges_preserve_source_chart_and_traversal() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = QuadraticBezier2::new(
                Point2::from_values(0, 0),
                Point2::from_values(1, 0),
                Point2::from_values(2, 2),
            );
            let support = CurveSupport2::Bezier(BezierSubcurve2::Quadratic(source.clone()));
            let source = Curve2::try_from(source).unwrap();
            let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
            let polynomial = decided(
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    vec![(-1).into(), 0.into(), 2.into()],
                    &policy,
                )
                .unwrap(),
            );
            let interval = decided(
                BezierParameterInterval::try_new_with_policy(q(1, 2), Real::one(), &policy)
                    .unwrap(),
            );
            let root = decided(
                BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy)
                    .unwrap(),
            );
            for range in [
                CurveParameterRange2::unit(),
                CurveParameterRange2::new_validated(q(1, 4).into(), q(3, 4).into()),
                CurveParameterRange2::new_validated(
                    BezierParameter2::Algebraic(root.clone()).into(),
                    Real::one().into(),
                ),
            ] {
                for reversed in [false, true] {
                    let fragment = support
                        .restrict_certified(range.clone(), None, reversed, &policy)
                        .unwrap();
                    if let BezierSplitFragment2::RetainedBezier {
                        start_image,
                        end_image,
                        ..
                    } = &fragment
                    {
                        assert!(
                            start_image
                                .iter()
                                .chain(end_image)
                                .all(|image| image.is_lazy_first_order())
                        );
                    }
                    let curve = Curve2::from_retained_fragment(fragment).unwrap();
                    assert_eq!(curve.parameter_domain(), &range);
                    let midpoint = if range
                        .start()
                        .as_bezier_parameter()
                        .unwrap()
                        .scalar()
                        .is_some()
                    {
                        q(1, 2)
                    } else {
                        q(7, 8)
                    };
                    for parameter in [range.start().clone(), midpoint.into(), range.end().clone()] {
                        let actual = curve.point_at_with_policy(&parameter, &policy).unwrap();
                        let expected = source.point_at_with_policy(&parameter, &policy).unwrap();
                        assert_eq!(actual.certainty, CurveCertainty::Certified);
                        assert_eq!(expected.certainty, CurveCertainty::Certified);
                        assert_eq!(
                            actual.value.same_point(&expected.value, &policy),
                            Classification::Decided(true)
                        );
                    }
                    let (start, end) = if reversed {
                        (range.end(), range.start())
                    } else {
                        (range.start(), range.end())
                    };
                    for (point, parameter) in [(curve.start(), start), (curve.end(), end)] {
                        assert_eq!(
                            point.same_point(
                                &source
                                    .point_at_with_policy(parameter, &policy)
                                    .unwrap()
                                    .value,
                                &policy
                            ),
                            Classification::Decided(true)
                        );
                    }
                }
            }
        }
    }
}
