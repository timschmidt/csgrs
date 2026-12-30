//! Point evaluation in a curve's retained parameter chart.

use super::*;
use crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2;
use crate::policy::optional_predicate;
use crate::{BezierParallelSource2, BezierSplitFragment2, CurveParameterRange2, UncertaintyReason};
use std::cmp::Ordering;

/// Turn an unresolved evaluation predicate into a blocker on its originating family.
fn decided<T>(value: Classification<T>, family: CurveFamily2) -> ExactCurveResult<T> {
    match value {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
            CurveOperation2::Evaluation,
            family,
            reason,
        )),
    }
}

/// Preserve the original construction error while identifying the failed evaluation.
fn evaluation_error(family: CurveFamily2, cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(CurveOperation2::Evaluation, family, cause)
}

/// Poll a parameter without rational storage before work and before returning
/// either a value or a diagnostic. Range, seam and span comparisons can lose the
/// scalar cause, and a terminal predicate must not publish an interrupted
/// decision. Hold the request through return. Rational storage requires
/// no refinement of the parameter.
#[inline]
pub(crate) fn with_parameter_signal<T>(
    parameter: &Real,
    family: CurveFamily2,
    evaluate: impl FnOnce() -> ExactCurveResult<T>,
) -> ExactCurveResult<T> {
    let Some(signal) = parameter
        .abort_signal()
        .filter(|_| parameter.exact_rational_ref().is_none())
    else {
        return evaluate();
    };
    let check = || {
        if signal.load(std::sync::atomic::Ordering::Relaxed) {
            Err(evaluation_error(
                family,
                CurveError::Scalar(hyperreal::Problem::Cancelled),
            ))
        } else {
            Ok(())
        }
    };
    check()?;
    let result = evaluate();
    check()?;
    result
}

/// Return the directed endpoint difference and a zero tail for a validated
/// affine line parameter. Report output storage refusal before publication.
pub(super) fn line_derivatives(
    line: &LineSeg2,
    max_order: usize,
) -> ExactCurveResult<Vec<CurveVector2>> {
    let mut derivatives = Vec::new();
    derivatives.try_reserve_exact(max_order).map_err(|_| {
        ExactCurveError::blocked(
            CurveOperation2::Evaluation,
            CurveFamily2::Line,
            UncertaintyReason::StorageUnavailable,
        )
    })?;
    if max_order > 0 {
        let (dx, dy) = line.delta();
        derivatives.push(CurveVector2::represented(CurveDerivative2::new(dx, dy)));
        derivatives.resize_with(max_order, || {
            CurveVector2::represented(CurveDerivative2::new(Real::zero(), Real::zero()))
        });
    }
    Ok(derivatives)
}

impl Curve2 {
    /// Evaluate a native, restricted, implicit or generated curve in its public chart.
    /// Validate retained ranges and chord incidence, reuse exact endpoint witnesses
    /// across reversal and preserve unresolved predicates as evaluation blockers.
    pub(super) fn point_at_parameter_with_policy(
        &self,
        parameter: &CurveParameter2,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePoint2> {
        if let Some(branch) = self.polynomial_branch() {
            return branch.point_at(parameter, policy);
        }
        if let Some(range) = self.source_range() {
            return range.point_at(parameter, side, policy);
        }
        if self.geometry().is_some() {
            if let Some(BezierParameter2::Exact(parameter)) = parameter.as_bezier_parameter() {
                return self
                    .point_at_side_raw(parameter, side, policy)
                    .map(CurvePoint2::from);
            }
            return self.point_at_selected_native_parameter(parameter, side, policy);
        }

        let family = self.family();
        let fragment = self.retained_fragment().ok_or_else(|| {
            ExactCurveError::blocked(
                CurveOperation2::Evaluation,
                self.family(),
                UncertaintyReason::Unsupported,
            )
        })?;
        let scalar_circle_parameter;
        let parameter = if matches!(fragment, BezierSplitFragment2::AlgebraicCuspSemicircle(_))
            && let Some(BezierParameter2::Exact(value)) = parameter.as_bezier_parameter()
        {
            scalar_circle_parameter = CurveParameter2::from_algebraic_cusp(
                BezierAlgebraicCuspSemicircleParameter2::Exact(value.clone()),
            );
            &scalar_circle_parameter
        } else {
            parameter
        };
        let range = self.parameter_domain();
        let compare = |boundary| {
            decided(
                parameter
                    .cmp_by_refinement(boundary, policy)
                    .map_err(|cause| evaluation_error(family, cause))?,
                family,
            )
        };
        let start_order = compare(range.start())?;
        let end_order = compare(range.end())?;
        if start_order == Ordering::Less || end_order == Ordering::Greater {
            return Err(evaluation_error(family, CurveError::InvalidCurveParameter));
        }

        let reversed = match fragment {
            BezierSplitFragment2::Polynomial(branch) => return branch.point_at(parameter, policy),
            BezierSplitFragment2::RetainedBezier { reversed, .. } => *reversed,
            BezierSplitFragment2::AnalyticParallel(fragment) => fragment.is_reversed(),
            BezierSplitFragment2::SelectedFiber(fragment) => fragment.is_reversed(),
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
                fragment
                    .validate_policy(policy)
                    .map_err(|cause| evaluation_error(family, cause))?;
                fragment.is_reversed()
            }
            BezierSplitFragment2::AlgebraicChord(chord) => {
                chord
                    .validate_policy(policy)
                    .map_err(|cause| evaluation_error(family, cause))?;
                let local = parameter
                    .as_algebraic_chord()
                    .ok_or_else(|| evaluation_error(family, CurveError::InvalidCurveParameter))?;
                // A parameter certified on this identical finite chord
                // already owns incidence and domain membership. Parameters
                // transported from another chord still need the predicate.
                if local.is_endpoint_of(chord, true)
                    || local.is_endpoint_of(chord, false)
                    || local.is_certified_strict_interior_of(chord)
                {
                    return Ok(local.point().clone());
                }
                if !decided(
                    chord
                        .contains_point(local.point(), policy)
                        .map_err(|cause| evaluation_error(family, cause))?,
                    family,
                )? {
                    return Err(evaluation_error(family, CurveError::InvalidCurveParameter));
                }
                return Ok(local.point().clone());
            }
            BezierSplitFragment2::Materialized { .. } => unreachable!("native curve"),
        };

        // Endpoints retain the exact join witnesses accepted at construction.
        // The range is a source chart: reversing traversal does not negate or
        // rebuild a selected scalar to make it look like a new unit parameter.
        if start_order == Ordering::Equal || end_order == Ordering::Equal {
            return Ok(self.endpoint((start_order == Ordering::Equal) != reversed));
        }
        let point = match fragment {
            BezierSplitFragment2::Polynomial(branch) => return branch.point_at(parameter, policy),
            BezierSplitFragment2::RetainedBezier { source_curve, .. } => {
                let source = RationalBezier2::try_from_subcurve(source_curve)
                    .map_err(|cause| evaluation_error(family, cause))?;
                return rational_point(&source, parameter, family, policy);
            }
            BezierSplitFragment2::AnalyticParallel(fragment) => {
                parallel_point(fragment.parallel(), parameter, range, family, policy)?
            }
            BezierSplitFragment2::SelectedFiber(fragment) => {
                if let Some(source) = fragment.rational_curve() {
                    return rational_point(source, parameter, family, policy);
                }
                parallel_point(
                    fragment.analytic_parallel().expect("analytic source"),
                    parameter,
                    range,
                    family,
                    policy,
                )?
            }
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
                let local = parameter
                    .as_algebraic_cusp()
                    .filter(|_| !parameter.is_algebraic_cusp_complement())
                    .ok_or_else(|| evaluation_error(family, CurveError::InvalidCurveParameter))?;
                let evidence = if let Some(source) = local
                    .mapped_semicircle_carrier()
                    .filter(|source| *source != fragment.semicircle())
                {
                    local.concentric_offset_point_evidence(source, fragment.semicircle(), policy)
                } else {
                    local.coincident_point_evidence(fragment.semicircle(), policy)
                }
                .map_err(|cause| evaluation_error(family, cause))?;
                decided(evidence, family)?.ok_or_else(|| {
                    ExactCurveError::blocked(
                        CurveOperation2::Evaluation,
                        family,
                        UncertaintyReason::Unsupported,
                    )
                })?
            }
            BezierSplitFragment2::Materialized { .. } | BezierSplitFragment2::AlgebraicChord(_) => {
                unreachable!()
            }
        };
        Ok(point)
    }

    /// Derivatives of a generated carrier in its retained source chart.
    ///
    /// The public parameter of a generated carrier is its source chart, so no
    /// chain-rule factor applies. Rational sources evaluate every order at
    /// represented and selected parameters; analytic parallels give first
    /// derivatives at represented and selected source parameters, and exact
    /// chords their constant first derivative. Represented circle frames reuse
    /// rational chart derivatives in the original selected point field. Other
    /// carriers and orders report the unsupported capability rather than a guess.
    pub(super) fn retained_derivatives_at(
        &self,
        parameter: &CurveParameter2,
        max_order: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveVector2>> {
        let family = self.family();
        let unsupported = || {
            ExactCurveError::blocked(
                CurveOperation2::Evaluation,
                family,
                UncertaintyReason::Unsupported,
            )
        };
        let fragment = self.retained_fragment().ok_or_else(|| {
            ExactCurveError::blocked(
                CurveOperation2::Evaluation,
                self.family(),
                UncertaintyReason::Unsupported,
            )
        })?;
        if let BezierSplitFragment2::AlgebraicChord(chord) = fragment {
            chord
                .validate_policy(policy)
                .map_err(|cause| evaluation_error(family, cause))?;
            let line = chord.exact_line().ok_or_else(unsupported)?;
            if parameter.as_bezier_parameter().is_some() || parameter.is_retained_scalar() {
                // Represented chords also accept the normalized affine coordinate.
                let unit = CurveParameterRange2::unit();
                if !decided(
                    CurveParameterDomain2::new(&unit, None)
                        .contains_finite_parameter(parameter, policy)
                        .map_err(|cause| evaluation_error(family, cause))?,
                    family,
                )? {
                    return Err(evaluation_error(family, CurveError::InvalidCurveParameter));
                }
            } else {
                // Reuse the point evaluator's finite-domain and incidence proofs.
                self.point_at_parameter_with_policy(
                    parameter,
                    CurveParameterSide2::Automatic,
                    policy,
                )?;
            }
            return line_derivatives(&line, max_order);
        }
        let scalar_circle_parameter;
        let parameter = if matches!(fragment, BezierSplitFragment2::AlgebraicCuspSemicircle(_))
            && let Some(BezierParameter2::Exact(value)) = parameter.as_bezier_parameter()
        {
            scalar_circle_parameter = CurveParameter2::from_algebraic_cusp(
                BezierAlgebraicCuspSemicircleParameter2::Exact(value.clone()),
            );
            &scalar_circle_parameter
        } else {
            parameter
        };
        let range = self.parameter_domain();
        let compare = |boundary| {
            decided(
                parameter
                    .cmp_by_refinement(boundary, policy)
                    .map_err(|cause| evaluation_error(family, cause))?,
                family,
            )
        };
        if compare(range.start())? == Ordering::Less || compare(range.end())? == Ordering::Greater {
            return Err(evaluation_error(family, CurveError::InvalidCurveParameter));
        }
        let parallel = match fragment {
            BezierSplitFragment2::Polynomial(branch) => {
                return branch.derivatives_at(parameter, max_order, policy);
            }
            BezierSplitFragment2::RetainedBezier { source_curve, .. } => {
                let source = RationalBezier2::try_from_subcurve(source_curve)
                    .map_err(|cause| evaluation_error(family, cause))?;
                return rational_derivatives(&source, parameter, max_order, family, policy);
            }
            BezierSplitFragment2::SelectedFiber(fragment) => {
                if let Some(source) = fragment.rational_curve() {
                    return rational_derivatives(source, parameter, max_order, family, policy);
                }
                fragment.analytic_parallel().ok_or_else(unsupported)?
            }
            BezierSplitFragment2::AnalyticParallel(fragment) => fragment.parallel(),
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
                return fragment.derivatives_at_parameter(parameter, max_order, policy);
            }
            BezierSplitFragment2::Materialized { .. } | BezierSplitFragment2::AlgebraicChord(_) => {
                unreachable!("native curves and chords are handled above")
            }
        };
        if max_order != 1 {
            return Err(unsupported());
        }
        let Some(scalar) = parameter.scalar() else {
            return selected_parallel_derivative(parallel, parameter, family, policy);
        };
        let derivative = decided(
            parallel
                .derivative_at_with_policy(scalar, policy)
                .map_err(|cause| evaluation_error(family, cause))?,
            family,
        )?;
        derivative_vectors(
            std::iter::once(CurveVector2::represented(derivative)),
            family,
        )
    }

    /// Replays only the proved affine-form image of a native line. `None`
    /// leaves the caller's evaluator authoritative; it must not recursively
    /// dispatch through that evaluator again.
    fn line_affine_form_point(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<CurvePoint2>> {
        let family = self.family();
        if let Some(CurveGeometry2::Line(line)) = self.geometry()
            && let Some(form) = parameter.affine_form_source()
        {
            let strict = policy.strict_counterpart();
            let [a, b, c] = form.coefficients();
            let (dx, dy) = line.delta();
            // An inverse affine coordinate plus complete support incidence
            // proves that evaluating this line returns the original point.
            // Retain that point before unrelated coordinate fields are built.
            // A form with merely matching numeric bounds is insufficient.
            let image = if crate::classify::is_zero(
                &(Real::dot2_refs([a, b], [&dx, &dy]) - Real::one()),
                &strict,
            ) == Some(true)
                && crate::classify::is_zero(
                    &(Real::dot2_refs([a, b], [line.start().x(), line.start().y()]) + c),
                    &strict,
                ) == Some(true)
                && decided(
                    optional_predicate(
                        crate::bezier_offset::point_affine_form_order_to_real(
                            form.source(),
                            &(-&dy),
                            &dx,
                            &(-&dy * line.start().x() + &dx * line.start().y()),
                            &strict,
                        )
                        .map_err(|cause| evaluation_error(family, cause))?,
                    ),
                    family,
                )? == Some(Ordering::Equal)
            {
                Some(form.source().clone())
            } else if let crate::CurvePointData2::Polynomial(point) = &form.source().0 {
                // Canonical affine forms may refer to the point before a
                // similarity. Evaluate the line as an affine image of that
                // same joint fiber, retaining its defining relations for
                // comparison and replay. The denominator is identically one.
                let coordinate = |delta: &Real, start: &Real| {
                    let offset = delta * c + start;
                    let y = delta * b;
                    decided(
                        crate::storage::affine_grid(&(delta * a), &y, &offset),
                        family,
                    )
                };
                let map = crate::RationalMap2::new(
                    [
                        coordinate(&dx, line.start().x())?,
                        coordinate(&dy, line.start().y())?,
                    ],
                    decided(crate::storage::first_variable(&[Real::one()]), family)?,
                );
                Some(decided(point.mapped(map), family)?)
            } else {
                None
            };
            if let Some(image) = image {
                let in_domain = decided(
                    CurveParameterDomain2::new(self.parameter_domain(), None)
                        .contains_finite_parameter(parameter, &strict)
                        .map_err(|cause| evaluation_error(family, cause))?,
                    family,
                )?;
                if !in_domain {
                    return Err(evaluation_error(family, CurveError::InvalidCurveParameter));
                }
                return Ok(Some(image));
            }
        }
        Ok(None)
    }

    /// Locate a selected parameter in the native span sequence. Reuse proven line
    /// images, defer knot-side decisions to the authored curve and map interior
    /// parameters to the local unit evaluator. Reject out-of-domain selections.
    fn point_at_selected_native_parameter(
        &self,
        parameter: &CurveParameter2,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePoint2> {
        let family = self.family();
        if parameter.as_bezier_parameter().is_none() && !parameter.is_retained_scalar() {
            return Err(evaluation_error(family, CurveError::InvalidCurveParameter));
        }
        if let Some(image) = self.line_affine_form_point(parameter, policy)? {
            return Ok(image);
        }
        let fragments =
            self.native_bezier_fragments_for_operation(policy, CurveOperation2::Evaluation)?;
        for (fragment_index, fragment) in fragments.iter().enumerate() {
            let (start, end) = fragment.parameter_range();
            let compare = |boundary: &Real| {
                decided(
                    parameter
                        .cmp_by_refinement(&CurveParameter2::from(boundary.clone()), policy)
                        .map_err(|cause| evaluation_error(family, cause))?,
                    family,
                )
            };
            let start_order = compare(start)?;
            let end_order = compare(end)?;
            // At knots the authored evaluator owns multiplicity and side rules.
            if start_order == Ordering::Equal || end_order == Ordering::Equal {
                let knot = if start_order == Ordering::Equal {
                    start
                } else {
                    end
                };
                return self
                    .point_at_side_raw(knot, side, policy)
                    .map(CurvePoint2::from);
            }
            if start_order != Ordering::Greater || end_order != Ordering::Less {
                continue;
            }
            let scale = (Real::one() / (end - start))
                .map_err(|cause| evaluation_error(family, cause.into()))?;
            let local = decided(
                parameter
                    .affine_image_unbounded(&scale, &(-start * &scale), policy)
                    .map_err(|cause| evaluation_error(family, cause))?,
                family,
            )?;
            let source = &self
                .rational_evaluators_for_operation(policy, CurveOperation2::Evaluation)?
                [fragment_index];
            return rational_point(source, &local, family, policy);
        }
        Err(evaluation_error(family, CurveError::InvalidCurveParameter))
    }
}

/// Only a proved unit-domain selection authorizes a Bernstein or line
/// shortcut. An exterior or unresolved selection can use the original
/// rational evaluator. Work and storage refusals end the evaluation.
fn certified_unit_parameter(
    parameter: &CurveParameter2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<bool> {
    let membership = CurveParameterDomain2::new(&CurveParameterRange2::unit(), None)
        .contains_finite_parameter(parameter, policy)
        .map_err(|cause| evaluation_error(family, cause))?;
    Ok(decided(optional_predicate(membership), family)? == Some(true))
}

/// Require a nonzero rational denominator. A common weight sign suffices only on the
/// certified unit interval. Otherwise evaluate the original weight polynomial, rejecting
/// zero and blocking an undecided sign.
pub(super) fn validate_rational_point(
    source: &RationalBezier2,
    parameter: &CurveParameter2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    // Common-sign Bernstein weights already prove a nonzero denominator on
    // the closed unit span. Replaying its power polynomial in an unrelated
    // selected field can multiply refinement and coefficient costs even for
    // a quadratic NURBS span. The certificate says nothing about exterior
    // parameters, which must continue through the original polynomial proof.
    let strict = policy.strict_counterpart();
    if matches!(
        decided(optional_predicate(source.control_weight_sign()), family)?,
        Some(RealSign::Positive | RealSign::Negative)
    ) && certified_unit_parameter(parameter, family, &strict)?
    {
        return Ok(());
    }
    let basis = source
        .homogeneous_power_basis()
        .map_err(|cause| evaluation_error(family, cause))?;
    match decided(
        parameter
            .polynomial_sign(&basis.weight, policy)
            .map_err(|cause| evaluation_error(family, cause))?,
        family,
    )? {
        RealSign::Positive | RealSign::Negative => Ok(()),
        RealSign::Zero => Err(evaluation_error(family, CurveError::InvalidCurveParameter)),
    }
}

/// Evaluate a rational source after the caller checks the retained interval. Verify the
/// denominator even for extensions, preserve shared point images and use a zero-distance
/// parallel for supported local selections without a direct scalar chart.
pub(crate) fn rational_point(
    source: &RationalBezier2,
    parameter: &CurveParameter2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CurvePoint2> {
    validate_rational_point(source, parameter, family, policy)?;
    // A parameter-preserving line certificate transports the native line's
    // joint-point replay proof. Collinearity alone cannot justify this map.
    // Exterior parameters retain the rational evaluator's extension contract.
    if parameter.affine_form_source().is_some()
        && let Some(line) = source.exact_linear_parameterization_line()
        && certified_unit_parameter(parameter, family, policy)?
        && let Some(point) = Curve2::try_from(line)
            .map_err(|cause| evaluation_error(family, cause))?
            .line_affine_form_point(parameter, policy)?
    {
        return Ok(point);
    }
    if let Some(parameter) = parameter.as_polynomial_query() {
        return parameter.rational_point(source, policy);
    }
    if let Some(parameter) = parameter.as_bezier_parameter() {
        return match parameter {
            BezierParameter2::Exact(parameter) => {
                // The caller checked the retained range, which can extend
                // beyond the source's original unit chart. The denominator
                // proof above is the remaining affine evaluation condition.
                decided(source.point_at_affine_classified(parameter, policy), family)
                    .map(CurvePoint2::from)
            }
            BezierParameter2::Algebraic(parameter) => Ok(CurvePoint2::from(
                crate::RationalBezierAlgebraicPointImage2::from_parametric_source(
                    source.clone(),
                    parameter.clone(),
                    policy,
                )
                .map_err(|cause| evaluation_error(family, cause))?,
            )),
        };
    }
    let parallel = source
        .parallel_left(Real::zero())
        .map_err(|cause| evaluation_error(family, cause))?;
    crate::BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
        parallel,
        parameter,
        Real::zero(),
        policy,
    )
    .map(CurvePoint2::from)
    .ok_or_else(|| {
        ExactCurveError::blocked(
            CurveOperation2::Evaluation,
            family,
            UncertaintyReason::Unsupported,
        )
    })
}

/// Publish a complete derivative list in chart order. The callers supply
/// an exact-length map over a completed jet or a single parallel vector.
/// Refusal or cancellation discards the entire list.
pub(super) fn derivative_vectors(
    vectors: impl ExactSizeIterator<Item = CurveVector2>,
    family: CurveFamily2,
) -> ExactCurveResult<Vec<CurveVector2>> {
    decided(
        crate::policy::classify_with_work(|| {
            let mut result = decided!(crate::storage::workspace(vectors.len()));
            result.extend(vectors);
            Classification::Decided(result)
        }),
        family,
    )
}

/// First derivative of an analytic parallel at a selected source parameter.
///
/// The parallel shares its source's chart, and its derivative is the source
/// velocity scaled by the exact speed ratio whose sign the selected field
/// certifies. Other parameter families remain unsupported.
fn selected_parallel_derivative(
    parallel: &crate::BezierParallel2,
    parameter: &CurveParameter2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Vec<CurveVector2>> {
    let unsupported = || {
        ExactCurveError::blocked(
            CurveOperation2::Evaluation,
            family,
            UncertaintyReason::Unsupported,
        )
    };
    let Some(BezierParameter2::Algebraic(local)) = parameter.as_bezier_parameter() else {
        return Err(unsupported());
    };
    let source = match parallel.source() {
        crate::BezierParallelSource2::Quadratic(source) => {
            RationalBezier2::try_from_quadratic(source)
        }
        crate::BezierParallelSource2::Cubic(source) => {
            RationalBezier2::try_from_subcurve(&crate::BezierSubcurve2::Cubic(source.clone()))
        }
        crate::BezierParallelSource2::Rational(source) => Ok(source.clone()),
    }
    .map_err(|cause| evaluation_error(family, cause))?;
    validate_rational_point(&source, parameter, family, policy)?;
    let images = decided(
        source
            .derivatives_at_algebraic_parameter(local, 2, policy)
            .map_err(|cause| evaluation_error(family, cause))?,
        family,
    )?;
    let velocity = crate::BezierAlgebraicTangentVector2::from_image(&images[0]);
    let acceleration = crate::BezierAlgebraicTangentVector2::from_image(&images[1]);
    let ratio_sign = decided(
        crate::bezier_tangent_order::parallel_speed_ratio_sign(
            &velocity,
            &acceleration,
            parallel.distance(),
        ),
        family,
    )?;
    let derivative = decided(
        CurveVector2::selected_parallel(
            velocity,
            acceleration,
            parallel.distance().clone(),
            ratio_sign,
        ),
        family,
    )?;
    derivative_vectors(std::iter::once(derivative), family)
}

/// Compute derivatives through the requested order in source units after guarding the
/// denominator. Preserve the selected parameter field and report unsupported for
/// selections with no derivative evaluator.
fn rational_derivatives(
    source: &RationalBezier2,
    parameter: &CurveParameter2,
    max_order: usize,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Vec<CurveVector2>> {
    validate_rational_point(source, parameter, family, policy)?;
    if let Some(query) = parameter.as_polynomial_query() {
        return query.rational_derivatives(source, max_order, &Real::one(), policy);
    }
    if let Some(scalar) = parameter.scalar() {
        let derivatives = decided(
            source.derivatives_at_classified(scalar, max_order, policy),
            family,
        )?;
        return derivative_vectors(
            derivatives.into_iter().map(CurveVector2::represented),
            family,
        );
    }
    let Some(BezierParameter2::Algebraic(local)) = parameter.as_bezier_parameter() else {
        return Err(ExactCurveError::blocked(
            CurveOperation2::Evaluation,
            family,
            UncertaintyReason::Unsupported,
        ));
    };
    let images = decided(
        source
            .derivatives_at_algebraic_parameter(local, max_order, policy)
            .map_err(|cause| evaluation_error(family, cause))?,
        family,
    )?;
    derivative_vectors(
        images.iter().map(|image| {
            CurveVector2::selected(crate::BezierAlgebraicTangentVector2::from_image(image))
        }),
        family,
    )
}

/// Recover exact point evidence on the supplied regular interval, checking any rational
/// source denominator before consulting the parallel's branch and endpoint rules.
fn parallel_point(
    parallel: &BezierParallel2,
    parameter: &CurveParameter2,
    range: &CurveParameterRange2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CurvePoint2> {
    if let BezierParallelSource2::Rational(source) = parallel.source() {
        validate_rational_point(source, parameter, family, policy)?;
    }
    decided(
        parallel
            .point_evidence_on_regular_range(parameter, range, policy)
            .map_err(|cause| evaluation_error(family, cause))?,
        family,
    )
}

/// Exercise selected point and derivative evaluation across native charts, finite
/// domains, singular endpoints and spline knots.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        BezierAlgebraicChord2, BezierAlgebraicParameter2, BezierParallelFragment2,
        BezierParameterInterval, BezierParameterPolynomial, CurveCertainty,
    };

    /// Select `1/√2` strictly on `[1/2,1]` and retain its polynomial chart for
    /// evaluation.
    fn selected_half_root_two() -> CurveParameter2 {
        let policy = CurveContext::STRICT;
        let family = CurveFamily2::RationalBezier;
        let polynomial = decided(
            BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![-Real::one(), Real::zero(), Real::from(2)],
                &policy,
            )
            .unwrap(),
            family,
        )
        .unwrap();
        let interval = decided(
            BezierParameterInterval::try_new_with_policy(r!(1 / 2), Real::one(), &policy).unwrap(),
            family,
        )
        .unwrap();
        CurveParameter2::from(BezierParameter2::Algebraic(
            decided(
                BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy)
                    .unwrap(),
                family,
            )
            .unwrap(),
        ))
    }

    /// Require certified coincidence with independently supplied coordinates even under
    /// an approximate policy.
    fn assert_point(point: &CurvePoint2, expected: Point2, policy: &CurveContext) {
        let equality = point.coincides_with_with_policy(&CurvePoint2::from(expected), policy);
        assert_eq!(equality.certainty, CurveCertainty::Certified);
        assert_eq!(equality.value, Classification::Decided(true));
    }

    /// Reject the exterior pole at −1 despite positive Bernstein weights. Exercise a
    /// separate regular exterior interval in both traversal directions.
    #[test]
    fn positive_weights_do_not_authorize_an_exterior_rational_pole() {
        let source = RationalBezier2::try_new(
            vec![Point2::from_values(0, 0), Point2::from_values(1, 1)],
            vec![Real::one(), Real::from(2)],
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            // W(t)=1+t is strictly positive on [0,1], with a pole at -1.
            assert!(matches!(
                rational_point(
                    &source,
                    &Real::from(-1).into(),
                    CurveFamily2::RationalBezier,
                    &policy
                ),
                Err(ExactCurveError::Invalid {
                    cause: CurveError::InvalidCurveParameter,
                    ..
                })
            ));
            let regular = rational_point(
                &source,
                &Real::from(-2).into(),
                CurveFamily2::RationalBezier,
                &policy,
            )
            .unwrap();
            assert_point(&regular, Point2::from_values(4, 4), &policy);

            // A retained chart can be regular entirely outside [0,1]. Public
            // evaluation must use that finite range, including after reversal.
            let end = decided(
                selected_half_root_two()
                    .affine_image_unbounded(&r!(1 / 2), &Real::from(-2), &policy)
                    .unwrap(),
                CurveFamily2::RationalBezier,
            )
            .unwrap();
            let end_point =
                rational_point(&source, &end, CurveFamily2::RationalBezier, &policy).unwrap();
            let curve = Curve2::from_retained_fragment(BezierSplitFragment2::SelectedFiber(
                crate::bezier_split::BezierSelectedFiberFragment2::new(
                    crate::bezier_split::BezierSelectedFiberSource2::Rational(source.clone()),
                    CurveParameterRange2::new_validated(Real::from(-2).into(), end),
                    regular,
                    end_point,
                ),
            ))
            .unwrap();
            for curve in [
                curve.clone(),
                curve.reversed_with_policy(&policy).unwrap().value,
            ] {
                let point = curve
                    .point_at_with_policy(&r!(-7 / 4).into(), &policy)
                    .unwrap();
                let coordinate = r!(14 / 3);
                assert_point(
                    &point.value,
                    Point2::new(coordinate.clone(), coordinate),
                    &policy,
                );
                assert!(matches!(
                    curve.point_at_with_policy(&Real::from(-3).into(), &policy),
                    Err(ExactCurveError::Invalid {
                        cause: CurveError::InvalidCurveParameter,
                        ..
                    })
                ));
            }
        }
    }

    /// On the line x = 1/2 the ordinate u with 2u³ = 1 is the
    /// inverse line parameter. Refusal of the incidence grid must stop
    /// replay before a different map can replace the source witness.
    #[test]
    fn affine_line_incidence_refusal() {
        let point = crate::test_support::cube_root_half_point();
        let u = point.affine_form(r!(0), r!(1), r!(0)).parameter().unwrap();
        assert!(u.affine_form_source().is_some());
        let line =
            Curve2::try_from(LineSeg2::try_new(pt!(r!(1 / 2), 0), pt!(r!(1 / 2), 1)).unwrap())
                .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || line.point_at_with_policy(&u, &policy);
            let refused = crate::storage::refuse_workspace_for::<Vec<Real>, _>(2, query);
            crate::test_support::assert_storage_blocker(refused, CurveOperation2::Evaluation);
            let replay = crate::test_support::certified(query().unwrap());
            assert!(replay.shares_storage(&point));
            crate::test_support::assert_same_point(&replay, &point, &policy);
        }
    }

    /// Even a positive control net needs a unit-interval certificate.
    /// A refused endpoint comparison must not authorize a second proof.
    #[test]
    fn unit_range_refusal() {
        let source = crate::test_support::homogeneous_parabola();
        let family = CurveFamily2::RationalBezier;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let point = crate::test_support::cube_root_half_point();
            let u = point.affine_form(r!(0), r!(1), r!(0)).parameter().unwrap();
            let validate = || validate_rational_point(&source, &u, family, &policy);
            // Comparing 2u³ = 1 against a unit endpoint first retains the
            // base parameter. A warm selection would bypass this allocation.
            let refused = crate::storage::interrupt_owner::<BezierParameter2, _>(0, None, validate);
            crate::test_support::assert_storage_blocker(refused, CurveOperation2::Evaluation);
            validate().unwrap();
        }
    }

    /// The quadratic (2t,4t) and the first span of a cyclic linear
    /// spline have the same jet. Scalar, isolated and wrapped charts
    /// must all stop when the final vector list cannot be reserved.
    #[test]
    fn tangent_storage_native_rows() {
        let curve =
            Curve2::try_from(QuadraticBezier2::new(pt!(0, 0), pt!(1, 2), pt!(2, 4))).unwrap();
        let cyclic = Curve2::try_periodic_polynomial_bspline(
            1,
            vec![pt!(0, 0), pt!(2, 4), pt!(0, 4)],
            (0..=3).map(Real::from).collect(),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (source, at, wrapped) in [
                (&curve, CurveParameter2::from(r!(1 / 2)), false),
                (&curve, selected_half_root_two(), false),
                (&cyclic, CurveParameter2::from(r!(7 / 2)), true),
            ] {
                let query = || {
                    if wrapped {
                        source.derivatives_at_wrapped_with_policy(at.scalar().unwrap(), 2, &policy)
                    } else {
                        source.derivatives_at_with_policy(&at, 2, &policy)
                    }
                };
                let refused = crate::storage::refuse_workspace_for::<CurveVector2, _>(2, query);
                assert_eq!(
                    refused.as_ref().unwrap_err().family(),
                    Some(source.family())
                );
                crate::test_support::assert_storage_blocker(refused, CurveOperation2::Evaluation);
                let vectors = crate::test_support::certified(query().unwrap());
                assert_eq!(vectors.len(), 2);
                for (v, expected) in vectors.iter().zip([pt!(2, 4), pt!(0, 0)]) {
                    assert_point(&v.coordinate_image().unwrap(), expected, &policy);
                }
            }
        }
    }

    /// The affine chart (2t,4t) has constant first derivative and a
    /// zero second derivative, at both scalar and isolated parameters.
    /// Refusing the final vector row must not publish the completed prefix.
    #[test]
    fn tangent_storage_rational_row() {
        let source =
            RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 2), pt!(2, 4)], vec![Real::one(); 3])
                .unwrap();
        let family = CurveFamily2::RationalBezier;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for parameter in [CurveParameter2::from(r!(1 / 2)), selected_half_root_two()] {
                let jet = || rational_derivatives(&source, &parameter, 2, family, &policy);
                let refused = crate::storage::refuse_workspace_for::<CurveVector2, _>(2, jet);
                assert_eq!(refused.as_ref().unwrap_err().family(), Some(family));
                crate::test_support::assert_storage_blocker(refused, CurveOperation2::Evaluation);
                let vectors = jet().unwrap();
                assert_eq!(vectors.len(), 2);
                for (v, expected) in vectors.iter().zip([pt!(2, 4), pt!(0, 0)]) {
                    assert_point(&v.coordinate_image().unwrap(), expected, &policy);
                }
            }
        }
    }

    /// At t = 1/√2 the parabola (t,t²) has speed √3 and determinant
    /// two. The left parallel at four has ratio 1 − 8/(3√3) < 0.
    /// A missing vector or result row cannot become a stationary derivative.
    #[test]
    fn tangent_storage_parallel() {
        let source = QuadraticBezier2::new(
            Point2::from_values(0, 0),
            Point2::new(r!(1 / 2), Real::zero()),
            Point2::from_values(1, 1),
        );
        let parallel = source.parallel_left(r!(4)).unwrap();
        let parameter = selected_half_root_two();
        let family = CurveFamily2::AnalyticParallel;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || selected_parallel_derivative(&parallel, &parameter, family, &policy);
            for refused in [
                crate::storage::refuse_workspace_for::<Point2, _>(3, query),
                crate::storage::refuse_workspace_for::<Real, _>(3, query),
                crate::storage::refuse_box_for::<SelectedParallelVector2, _>(query),
                crate::storage::refuse_workspace_for::<CurveVector2, _>(1, query),
            ] {
                assert_eq!(refused.as_ref().unwrap_err().family(), Some(family));
                crate::test_support::assert_storage_blocker(refused, CurveOperation2::Evaluation);
            }
            let vectors = query().unwrap();
            let [v] = vectors.as_slice() else {
                panic!("one parallel derivative")
            };
            for axis in [crate::Axis2::X, crate::Axis2::Y] {
                assert_eq!(v.coordinate_sign(axis).unwrap(), RealSign::Negative);
            }
            assert_eq!(
                v.compare_linear_form(&r!(1), &r!(0), &r!(0)).unwrap(),
                Ordering::Less
            );
            let direction = v.direction_image().unwrap();
            assert_eq!(
                direction
                    .affine_form(r!(1), r!(0), r!(0))
                    .compare_to_real(&r!(-1))
                    .unwrap(),
                Ordering::Equal
            );
            assert_eq!(v.coordinate_image().unwrap_err().family(), Some(family));
        }
    }

    /// At the selected root 1/√2 certify the parabola point with ordinate 1/2 and reject
    /// the same root on a rational chart with vanishing denominator.
    #[test]
    fn selected_native_evaluation_preserves_exact_curve_images_and_rejects_poles() {
        let parameter = selected_half_root_two();
        let source = Curve2::try_from(QuadraticBezier2::new(
            Point2::from_values(0, 0),
            Point2::new(r!(1 / 2), Real::zero()),
            Point2::from_values(1, 1),
        ))
        .unwrap();
        let pole = Curve2::try_from(
            RationalBezier2::try_new(
                vec![
                    Point2::from_values(0, 0),
                    Point2::from_values(1, 2),
                    Point2::from_values(2, 3),
                ],
                vec![Real::one(), Real::one(), -Real::one()],
            )
            .unwrap(),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let point = source.point_at_with_policy(&parameter, &policy).unwrap();
            assert_eq!(point.certainty, CurveCertainty::Certified);
            assert_point(
                &point.value,
                Point2::new(
                    (Real::from(2).sqrt().unwrap() / Real::from(2)).unwrap(),
                    r!(1 / 2),
                ),
                &policy,
            );
            assert!(matches!(
                pole.point_at_with_policy(&parameter, &policy),
                Err(ExactCurveError::Invalid {
                    cause: CurveError::InvalidCurveParameter,
                    ..
                })
            ));
        }
    }

    /// Check the selected major-arc point against its local homogeneous evaluator and
    /// independently replay it with a represented public parameter.
    #[test]
    fn selected_major_arc_evaluation_keeps_the_full_authored_chart() {
        let parameter = selected_half_root_two();
        let represented = (Real::from(2).sqrt().unwrap() / Real::from(2)).unwrap();
        let arc = Curve2::try_from(
            CircularArc2::try_from_center(
                Point2::from_values(1, 0),
                Point2::new(r!(3 / 5), r!(4 / 5)),
                Point2::from_values(0, 0),
                true,
            )
            .unwrap(),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let point = arc.point_at_with_policy(&parameter, &policy).unwrap();
            assert_eq!(point.certainty, CurveCertainty::Certified);
            let spans = arc
                .native_bezier_fragments_for_operation(&policy, CurveOperation2::Evaluation)
                .unwrap();
            let (index, span) = spans
                .iter()
                .enumerate()
                .find(|(_, span)| {
                    let (start, end) = span.parameter_range();
                    crate::classify::compare_reals(start, &represented, &policy)
                        == Some(Ordering::Less)
                        && crate::classify::compare_reals(&represented, end, &policy)
                            == Some(Ordering::Less)
                })
                .unwrap();
            assert!(
                index > 0,
                "the query must cross an internal arc chart boundary"
            );
            let (start, end) = span.parameter_range();
            let local = ((&represented - start) / (end - start)).unwrap();
            let image = point.value.as_algebraic().unwrap();
            assert_eq!(
                BezierParameter2::Algebraic(image.retained_parameter().unwrap().clone())
                    .same_value(&BezierParameter2::Exact(local), &policy)
                    .unwrap(),
                Classification::Decided(true)
            );
            let source = RationalBezier2::try_from_subcurve(span.native_curve()).unwrap();
            let basis = source.homogeneous_power_basis().unwrap();
            assert_eq!(
                image.retained_coordinate_polynomials().unwrap(),
                Some((
                    basis.x_numerator.as_slice(),
                    basis.y_numerator.as_slice(),
                    basis.weight.as_slice()
                ))
            );
            // Rational chart partitioning also permits exact replay against
            // independently expanded scalar coordinates. The previous
            // square-root chart partition returned Unsupported here.
            let expanded = arc
                .point_at_with_policy(&represented.clone().into(), &policy)
                .unwrap();
            assert_eq!(expanded.certainty, CurveCertainty::Certified);
            let equality = point
                .value
                .coincides_with_with_policy(&expanded.value, &policy);
            assert_eq!(equality.certainty, CurveCertainty::Certified);
            assert_eq!(equality.value, Classification::Decided(true));
        }
    }

    /// Certify the cusp endpoint (0, 1/4) on its one-sided parallel branch and verify
    /// reuse of the retained witness after reversal.
    #[test]
    fn rational_cusp_endpoint_evaluation_retains_its_regular_branch_frame() {
        let third = r!(1 / 3);
        let two_thirds = &third * Real::from(2);
        let quarter = r!(1 / 4);
        let source = RationalBezier2::try_new(
            vec![
                Point2::from_values(1, -1),
                Point2::new(-third.clone(), Real::one()),
                Point2::new(-third, -Real::one()),
                Point2::from_values(1, 1),
            ],
            vec![Real::from(8), Real::from(4), Real::from(2), Real::one()],
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let parallel = BezierParallel2::from_source(
                BezierParallelSource2::Rational(source.clone()),
                quarter.clone(),
            )
            .unwrap();
            let fragment = BezierParallelFragment2::from_certified_range(
                parallel,
                BezierParameterRange2::new_validated(
                    BezierParameter2::Exact(two_thirds.clone()),
                    BezierParameter2::Exact(Real::one()),
                ),
                false,
            );
            let curve =
                Curve2::from_retained_fragment(BezierSplitFragment2::AnalyticParallel(fragment))
                    .unwrap();
            let expected = Point2::new(Real::zero(), quarter.clone());
            let point = curve
                .point_at_with_policy(curve.parameter_domain().start(), &policy)
                .unwrap();
            assert_eq!(point.certainty, CurveCertainty::Certified);
            assert_point(&point.value, expected.clone(), &policy);
            let reversed = curve.reversed_with_policy(&policy).unwrap().value;
            let point = reversed
                .point_at_with_policy(curve.parameter_domain().start(), &policy)
                .unwrap();
            assert_point(&point.value, expected, &policy);
            assert!(point.value.shares_storage(&reversed.end()));
        }
    }

    /// Rejects a point-ordered parameter from a parallel line for values and all requested derivative orders.
    #[test]
    fn point_order_from_a_parallel_chord_is_not_an_incident_parameter() {
        let policy = CurveContext::STRICT;
        let chord = |y| {
            decided(
                BezierAlgebraicChord2::try_new(
                    Point2::from_values(0, y).into(),
                    Point2::from_values(2, y).into(),
                    &policy,
                )
                .unwrap(),
                CurveFamily2::Line,
            )
            .unwrap()
        };
        let foreign = chord(1);
        let curve =
            Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicChord(chord(0))).unwrap();
        let parameter = CurveParameter2::from_algebraic_chord(foreign.start_parameter());
        assert!(curve.point_at_with_policy(&parameter, &policy).is_err());
        for order in [0, 1, 3] {
            assert!(matches!(
                curve.derivatives_at(&parameter, order),
                Err(ExactCurveError::Invalid {
                    family: Some(CurveFamily2::Line),
                    cause: CurveError::InvalidCurveParameter,
                    ..
                })
            ));
        }
    }

    /// Validates an affine chord's query before publishing a constant derivative or zero tail.
    #[test]
    fn represented_chord_derivatives_validate_the_affine_domain_and_output_size() {
        let chord = crate::test_support::decided_ok(BezierAlgebraicChord2::try_new(
            Point2::from_values(1, 2).into(),
            Point2::from_values(4, 6).into(),
            &CurveContext::STRICT,
        ));
        let curve = Curve2::try_from(chord).unwrap();
        for parameter in [
            curve.parameter_domain().end().clone(),
            Real::one().into(),
            selected_half_root_two(),
        ] {
            let derivatives = curve.derivatives_at(&parameter, 3).unwrap();
            assert_eq!(derivatives.len(), 3);
            for (vector, (x, y)) in derivatives.iter().zip([(3, 4), (0, 0), (0, 0)]) {
                assert_eq!(
                    vector.represented_coordinates().unwrap(),
                    (&Real::from(x), &Real::from(y))
                );
            }
            let error = curve.derivatives_at(&parameter, usize::MAX).unwrap_err();
            assert!(matches!(error, ExactCurveError::Blocked(blocker)
                if blocker.family() == Some(CurveFamily2::Line)
                    && blocker.reason() == UncertaintyReason::StorageUnavailable));
        }
        for outside in [-1, 2] {
            for order in [0, 1, 3] {
                assert!(matches!(
                    curve.derivatives_at(&Real::from(outside).into(), order),
                    Err(ExactCurveError::Invalid {
                        operation: CurveOperation2::Evaluation,
                        family: Some(CurveFamily2::Line),
                        cause: CurveError::InvalidCurveParameter,
                    })
                ));
            }
        }
    }

    /// Require repeated evaluation at the same algebraic root to share the cached image
    /// of the native rational evaluator.
    #[test]
    fn repeated_unit_chart_evaluation_reuses_selected_root_images() {
        let parameter = selected_half_root_two();
        let BezierParameter2::Algebraic(root) = parameter.as_bezier_parameter().unwrap() else {
            unreachable!();
        };
        let source = Curve2::try_from(QuadraticBezier2::new(
            Point2::from_values(0, 0),
            Point2::from_values(1, 0),
            Point2::from_values(2, 2),
        ))
        .unwrap();
        let policy = CurveContext::STRICT;
        let rational = &source
            .rational_evaluators_for_operation(&policy, CurveOperation2::Evaluation)
            .unwrap()[0];
        let cached = crate::tests::decided(
            rational
                .point_at_algebraic_parameter(root, &policy)
                .unwrap(),
        );
        for _ in 0..16 {
            let point = source
                .point_at_with_policy(&parameter, &policy)
                .unwrap()
                .value;
            let image =
                crate::test_support::decided(point.as_algebraic().unwrap().resolved(&policy))
                    .unwrap();
            assert!(image.shares_storage(&cached));
        }
    }

    /// Certify both strict coordinate inequalities for a selected point inside the unit
    /// segment while retaining the local field.
    #[test]
    fn selected_fiber_evaluation_keeps_a_local_field_beyond_global_projection_budget() {
        let policy = CurveContext::STRICT;
        let selected = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            r!(1 / 2),
            2,
            &policy,
        );
        let parameter = CurveParameter2::from_selected_fiber(selected);
        let curve = Curve2::try_from(
            LineSeg2::try_new(Point2::from_values(0, 0), Point2::from_values(1, 0)).unwrap(),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let point = curve.point_at_with_policy(&parameter, &policy).unwrap();
            assert_eq!(point.certainty, CurveCertainty::Certified);
            for (bound, expected) in [(0, Ordering::Greater), (1, Ordering::Less)] {
                let order = point
                    .value
                    .compare_coordinate_with_policy(
                        &Point2::from_values(bound, 0).into(),
                        crate::Axis2::X,
                        &policy,
                    )
                    .unwrap();
                assert_eq!(order.certainty, CurveCertainty::Certified);
                assert_eq!(order.value, Classification::Decided(expected));
            }
        }
    }

    /// A selected fiber inside a native affine line has the same constant
    /// velocity in either policy. Moving the selector beyond the segment
    /// must still fail even when no derivatives are requested.
    #[test]
    fn native_line_derivatives_at_a_selected_fiber_validate_the_interval() {
        let parameter = CurveParameter2::from_selected_fiber(
            crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
                r!(1 / 2),
                2,
                &CurveContext::STRICT,
            ),
        );
        let line = Curve2::try_from(
            LineSeg2::try_new(Point2::from_values(1, 2), Point2::from_values(4, 6)).unwrap(),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let result = line
                .derivatives_at_with_policy(&parameter, 3, &policy)
                .unwrap();
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert_eq!(result.value.len(), 3);
            for (d, (dx, dy)) in result.value.iter().zip([(3, 4), (0, 0), (0, 0)]) {
                assert_eq!(
                    d.represented_coordinates(),
                    Some((&Real::from(dx), &Real::from(dy)))
                );
            }
            let outside = parameter
                .affine_image(&Real::one(), &Real::from(2))
                .unwrap();
            assert!(matches!(
                line.derivatives_at_with_policy(&outside, 0, &policy),
                Err(ExactCurveError::Invalid {
                    operation: CurveOperation2::Evaluation,
                    family: Some(CurveFamily2::Line),
                    cause: CurveError::InvalidCurveParameter,
                })
            ));
            assert!(matches!(
                line.derivatives_at_with_policy(&parameter, usize::MAX, &policy),
                Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::StorageUnavailable
            ));
        }
    }

    /// At a selected jump knot require a boundary blocker without a side and certify
    /// abscissas 2 and 10 from the left and right respectively.
    #[test]
    fn selected_knot_evaluation_preserves_discontinuous_spline_side_rules() {
        let policy = CurveContext::STRICT;
        let BezierParameter2::Algebraic(root) = selected_half_root_two()
            .as_bezier_parameter()
            .unwrap()
            .clone()
        else {
            unreachable!();
        };
        let parameter = CurveParameter2::from_selected_fiber(
            crate::bezier_offset::exact_selected_fiber_parameter_for_test(
                root,
                Real::one(),
                &policy,
            ),
        );
        let curve = Curve2::try_from(
            crate::PolynomialSplineCurve2::try_new_with_policy(
                2,
                vec![
                    Point2::from_values(0, 0),
                    Point2::from_values(1, 1),
                    Point2::from_values(2, 0),
                    Point2::from_values(10, 0),
                    Point2::from_values(11, 1),
                    Point2::from_values(12, 0),
                ],
                vec![0, 0, 0, 1, 1, 1, 2, 2, 2]
                    .into_iter()
                    .map(Real::from)
                    .collect(),
                &policy,
            )
            .unwrap()
            .value,
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert!(matches!(curve.point_at_with_policy(&parameter, &policy),
                Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::Boundary));
            for (side, x) in [
                (CurveParameterSide2::Left, 2),
                (CurveParameterSide2::Right, 10),
            ] {
                let point = curve
                    .point_at_side_with_policy(&parameter, side, &policy)
                    .unwrap();
                assert_eq!(point.certainty, CurveCertainty::Certified);
                assert_point(&point.value, Point2::from_values(x, 0), &policy);
            }
        }
    }
}
