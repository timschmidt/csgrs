//! Place corner contacts and reconstruct the surviving traversal.
//!
//! A positive setback measures a chord from the original junction. Search
//! the permitted portions of the incident support and keep the exact point
//! alongside its chart coordinate. Zero keeps the incident endpoint visit,
//! including the last visit to a full circle's seam. A deferred circular
//! trim instead needs inversion of the actual contact for source lineage.
//!
//! Allocation refusal, unresolved placement and unsupported continuations
//! propagate to the caller before it can publish a set of alternatives.

use super::*;

#[cfg(test)]
#[path = "curve_corner_cuts/storage_tests.rs"]
mod storage_tests;

/// Compare two represented chart coordinates under the caller's policy. Attribute
/// unresolved order to the operation and original curve family.
pub(super) fn compare_corner_parameter(
    left: &Real,
    right: &Real,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<std::cmp::Ordering> {
    crate::classify::compare_reals(left, right, policy).ok_or_else(|| {
        ExactCurveError::blocked(operation, family, crate::UncertaintyReason::Ordering)
    })
}

/// Classify a scalar in the open unit interval as a trim. Only an incoming cut above one
/// or an outgoing cut below zero can extend the traversal. Exclude both endpoints.
pub(super) fn corner_parameter_placement(
    parameter: &Real,
    previous: bool,
    mode: CurveCornerMode2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CornerPlacement2>> {
    let zero_order = compare_corner_parameter(parameter, &Real::zero(), operation, family, policy)?;
    let one_order = compare_corner_parameter(parameter, &Real::one(), operation, family, policy)?;
    if zero_order == std::cmp::Ordering::Greater && one_order == std::cmp::Ordering::Less {
        return Ok(Some(CornerPlacement2::Trim));
    }
    if mode == CurveCornerMode2::TrimOrExtend
        && ((previous && one_order == std::cmp::Ordering::Greater)
            || (!previous && zero_order == std::cmp::Ordering::Less))
    {
        return Ok(Some(CornerPlacement2::Extension));
    }
    Ok(None)
}

/// Place a Bézier root by refining against zero and one. Admit strict trims and
/// permitted continuations at the incident end, preserving undecided order.
pub(super) fn bezier_corner_parameter_placement(
    parameter: &BezierParameter2,
    previous: bool,
    mode: CurveCornerMode2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CornerPlacement2>> {
    let zero = BezierParameter2::Exact(Real::zero());
    let one = BezierParameter2::Exact(Real::one());
    let compare = |boundary: &BezierParameter2| {
        parameter
            .cmp_by_refinement_with_policy(boundary, policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))
            .and_then(|result| match result {
                Classification::Decided(order) => Ok(order),
                Classification::Uncertain(reason) => {
                    Err(ExactCurveError::blocked(operation, family, reason))
                }
            })
    };
    let zero_order = compare(&zero)?;
    let one_order = compare(&one)?;
    if zero_order == std::cmp::Ordering::Greater && one_order == std::cmp::Ordering::Less {
        return Ok(Some(CornerPlacement2::Trim));
    }
    if mode == CurveCornerMode2::TrimOrExtend
        && ((previous && one_order == std::cmp::Ordering::Greater)
            || (!previous && zero_order == std::cmp::Ordering::Less))
    {
        return Ok(Some(CornerPlacement2::Extension));
    }
    Ok(None)
}

/// Compare a retained region parameter with the unit endpoints in its own field. Select
/// strict trims or outward extensions and leave endpoint ownership to the caller.
pub(super) fn curve_region_corner_parameter_placement(
    parameter: &CurveParameter2,
    previous: bool,
    mode: CurveCornerMode2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CornerPlacement2>> {
    let zero = CurveParameter2::from(BezierParameter2::Exact(Real::zero()));
    let one = CurveParameter2::from(BezierParameter2::Exact(Real::one()));
    let compare = |boundary: &CurveParameter2| {
        parameter
            .cmp_by_refinement(boundary, policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))
            .and_then(|result| match result {
                Classification::Decided(order) => Ok(order),
                Classification::Uncertain(reason) => {
                    Err(ExactCurveError::blocked(operation, family, reason))
                }
            })
    };
    let zero_order = compare(&zero)?;
    let one_order = compare(&one)?;
    if zero_order == std::cmp::Ordering::Greater && one_order == std::cmp::Ordering::Less {
        return Ok(Some(CornerPlacement2::Trim));
    }
    if mode == CurveCornerMode2::TrimOrExtend
        && ((previous && one_order == std::cmp::Ordering::Greater)
            || (!previous && zero_order == std::cmp::Ordering::Less))
    {
        return Ok(Some(CornerPlacement2::Extension));
    }
    Ok(None)
}

/// Evaluate a represented parameter on the original source or its signed parallel,
/// preserving invalid geometry and undecided predicates separately.
pub(super) fn decided_parallel_point(
    parallel: &BezierParallel2,
    parameter: &Real,
    source_point: bool,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Point2> {
    let point = if source_point {
        parallel.source_point_at(parameter, policy)
    } else {
        parallel
            .point_at_with_policy(parameter, policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
    };
    match point {
        Classification::Decided(point) => Ok(point),
        Classification::Uncertain(reason) => {
            Err(ExactCurveError::blocked(operation, family, reason))
        }
    }
}

/// Recover an exact source contact from a parallel's parameter. A procedural image
/// requires a proved nonzero denominator. Preserve poles, unresolved denominator
/// decisions and resource refusals at the calling operation.
pub(super) fn bezier_parallel_source_point_evidence(
    parallel: &BezierParallel2,
    parameter: &BezierParameter2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CurvePoint2> {
    if let Some(parameter) = parameter.scalar() {
        return match parallel.source_point_at(parameter, policy) {
            Classification::Decided(point) => Ok(point.into()),
            Classification::Uncertain(reason) => {
                Err(ExactCurveError::blocked(operation, family, reason))
            }
        };
    }
    let rational_source = bezier_parallel_rational_source(parallel, operation, family)?;
    match crate::rational_bezier_general::exact_contact_point_evidence(
        &rational_source,
        parameter,
        policy,
    )
    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
    {
        Classification::Decided(point) => return Ok(point),
        Classification::Uncertain(reason)
            if reason == crate::UncertaintyReason::Boundary || reason.is_resource_failure() =>
        {
            return Err(ExactCurveError::blocked(operation, family, reason));
        }
        Classification::Uncertain(_) => {}
    }
    // A procedural point can avoid projecting a selected coordinate, but
    // it still needs a nonzero denominator in the original source chart.
    curve_evaluation::validate_rational_point(
        &rational_source,
        &parameter.clone().into(),
        family,
        &policy.strict_counterpart(),
    )
    .map_err(|error| error.with_operation(operation))?;
    Ok(CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new(
        parallel
            .with_distance(Real::zero())
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?,
        parameter.clone(),
        policy,
    )))
}

/// Choose the source or offset contact at a retained parameter. Use direct source
/// evaluation for Bézier parameters and zero distance for other source selections.
pub(super) fn curve_region_parallel_point_evidence(
    parallel: &BezierParallel2,
    parameter: &CurveParameter2,
    source_point: bool,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CurvePoint2> {
    if source_point {
        if let Some(parameter) = parameter.as_bezier_parameter() {
            return bezier_parallel_source_point_evidence(
                parallel, parameter, operation, family, policy,
            );
        }
        return analytic_parallel_point_evidence(
            &parallel
                .with_distance(Real::zero())
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?,
            parameter,
            operation,
            family,
            policy,
        );
    }
    analytic_parallel_point_evidence(parallel, parameter, operation, family, policy)
}

/// Borrow the parallel's rational definition by cloning its handle, or promote
/// polynomial controls to a rational evaluator without changing the parameter.
pub(super) fn bezier_parallel_rational_source(
    parallel: &BezierParallel2,
    operation: CurveOperation2,
    family: CurveFamily2,
) -> ExactCurveResult<RationalBezier2> {
    match parallel.source() {
        crate::BezierParallelSource2::Quadratic(curve) => {
            RationalBezier2::try_from_subcurve(&BezierSubcurve2::Quadratic(curve.clone()))
        }
        crate::BezierParallelSource2::Cubic(curve) => {
            RationalBezier2::try_from_subcurve(&BezierSubcurve2::Cubic(curve.clone()))
        }
        crate::BezierParallelSource2::Rational(curve) => Ok(curve.clone()),
    }
    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))
}

/// Dispatch a chord setback to the prepared incident support. Pass the logical run flag
/// to cusp cuts so a contact beyond one fragment can still belong to the run.
#[allow(clippy::too_many_arguments)]
pub(super) fn corner_chamfer_cuts(
    carrier: ExactCornerCarrier2<'_>,
    setback: &Real,
    setback_sign: RealSign,
    previous: bool,
    mode: CurveCornerMode2,
    logical_run: bool,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CornerCuts2> {
    match carrier {
        ExactCornerCarrier2::Polynomial(branch) => polynomial_chamfer_cuts(
            branch,
            setback,
            setback_sign,
            previous,
            mode,
            operation,
            family,
            policy,
        ),
        ExactCornerCarrier2::Line(source) => line_chamfer_cuts(
            source,
            setback,
            setback_sign,
            previous,
            mode,
            operation,
            family,
            policy,
        ),
        ExactCornerCarrier2::PromotedLine(curve) => line_chamfer_cuts(
            curve
                .retained_exact_line_image()
                .expect("a promoted-line carrier retains its exact line image"),
            setback,
            setback_sign,
            previous,
            mode,
            operation,
            family,
            policy,
        ),
        ExactCornerCarrier2::Arc(arc) => arc_chamfer_cuts(
            ExactCornerArc2::Native(arc.clone()),
            setback,
            setback_sign,
            previous,
            mode,
            operation,
            family,
            policy,
        ),
        ExactCornerCarrier2::RetainedRationalArc(arc) => arc_chamfer_cuts(
            ExactCornerArc2::RetainedRational(arc),
            setback,
            setback_sign,
            previous,
            mode,
            operation,
            family,
            policy,
        ),
        ExactCornerCarrier2::Bezier(source) => bezier_chamfer_cuts(
            ExactCornerBezier2::Direct(source),
            setback,
            setback_sign,
            previous,
            mode,
            operation,
            family,
            policy,
        ),
        ExactCornerCarrier2::NativeBezierSpan(fragment) => bezier_chamfer_cuts(
            ExactCornerBezier2::NativeSpan(fragment),
            setback,
            setback_sign,
            previous,
            mode,
            operation,
            family,
            policy,
        ),
        ExactCornerCarrier2::AlgebraicChord(chord) => algebraic_chord_chamfer_cuts(
            chord,
            setback,
            setback_sign,
            previous,
            mode,
            operation,
            family,
            policy,
        ),
        ExactCornerCarrier2::AnalyticParallel(fragment) => analytic_parallel_chamfer_cuts(
            fragment,
            setback,
            setback_sign,
            previous,
            mode,
            operation,
            family,
            policy,
        ),
        ExactCornerCarrier2::SelectedFiber(fragment) => selected_fiber_chamfer_cuts(
            fragment,
            setback,
            setback_sign,
            previous,
            mode,
            operation,
            family,
            policy,
        ),
        ExactCornerCarrier2::AlgebraicCusp(fragment) => algebraic_cusp_chamfer_cuts(
            fragment,
            setback,
            setback_sign,
            previous,
            mode,
            logical_run,
            operation,
            family,
            policy,
        ),
    }
}

/// Intersect the selected polynomial branch with the setback circle and retain strict
/// interior contacts. Zero keeps the junction. A positive extension request blocks
/// because the finite branch supplies no continuation.
#[allow(clippy::too_many_arguments)]
fn polynomial_chamfer_cuts(
    branch: &crate::PolynomialCurveBranch2,
    setback: &Real,
    setback_sign: RealSign,
    previous: bool,
    mode: CurveCornerMode2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CornerCuts2> {
    let range = branch.parameter_range();
    let corner_parameter = if previous != branch.is_reversed() {
        range.end()
    } else {
        range.start()
    };
    let corner = branch.endpoint(!previous);
    let mut cuts = CornerCuts2::default();
    if setback_sign == RealSign::Zero {
        cuts.push(
            operation,
            family,
            CornerCut2 {
                parameter: Some(corner_parameter.clone()),
                point: corner,
                placement: CornerPlacement2::Corner,
            },
        )?;
        return Ok(cuts);
    }
    // A selected finite branch does not certify its continuation beyond the
    // authored domain. Do not publish only the trim subset of an extension solve.
    if mode == CurveCornerMode2::TrimOrExtend {
        return Err(ExactCurveError::blocked(
            operation,
            family,
            crate::UncertaintyReason::Unsupported,
        ));
    }
    for (parameter, point) in branch
        .selected_circle_sections(&corner, setback, policy)
        .map_err(|error| error.with_operation(operation))?
    {
        let lower = curve_corner_domain::parameter_order(
            &parameter,
            range.start(),
            operation,
            family,
            policy,
        )?;
        let upper = curve_corner_domain::parameter_order(
            &parameter,
            range.end(),
            operation,
            family,
            policy,
        )?;
        if lower.is_gt() && upper.is_lt() {
            cuts.push(
                operation,
                family,
                CornerCut2 {
                    parameter: Some(parameter),
                    point,
                    placement: CornerPlacement2::Trim,
                },
            )?;
        }
    }
    Ok(cuts)
}

/// Use the cusp's endpoint frame for chord setbacks, including the complementary chart.
/// A logical run may own an inward support cut beyond this fragment. Only explicit
/// permission enables an outward cut.
#[allow(clippy::too_many_arguments)]
pub(super) fn algebraic_cusp_chamfer_cuts(
    fragment: &crate::BezierAlgebraicCuspSemicircleFragment2,
    setback: &Real,
    setback_sign: RealSign,
    previous: bool,
    mode: CurveCornerMode2,
    logical_run: bool,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CornerCuts2> {
    fragment
        .validate_policy(policy)
        .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?;
    let start_endpoint = !previous;
    let corner_parameter = fragment.endpoint_parameter(start_endpoint).clone();
    let corner = match fragment
        .endpoint_point_evidence(start_endpoint, policy)
        .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
    {
        Classification::Decided(Some(point)) => point,
        Classification::Decided(None) => {
            return Err(ExactCurveError::blocked(
                operation,
                family,
                crate::UncertaintyReason::Unsupported,
            ));
        }
        Classification::Uncertain(reason) => {
            return Err(ExactCurveError::blocked(operation, family, reason));
        }
    };
    if setback_sign == RealSign::Zero {
        return Ok(CornerCuts2 {
            first: Some(CornerCut2 {
                parameter: Some(CurveParameter2::from_algebraic_cusp(corner_parameter)),
                point: corner,
                placement: CornerPlacement2::Corner,
            }),
            second: None,
            overflow: Vec::new(),
        });
    }
    let mut cuts = CornerCuts2::default();
    for (outward, placement) in [
        (false, CornerPlacement2::Trim),
        (true, CornerPlacement2::Extension),
    ] {
        if outward && mode != CurveCornerMode2::TrimOrExtend {
            continue;
        }
        let cut = match fragment
            .endpoint_chord_setback_cut(start_endpoint, setback, outward, policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
        {
            Classification::Decided(Some(cut)) => Some(cut),
            Classification::Decided(None) if logical_run && !outward => {
                match fragment
                    .endpoint_chord_setback_support_cut(start_endpoint, setback, policy)
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
                {
                    Classification::Decided(cut) => cut,
                    Classification::Uncertain(reason) => {
                        return Err(ExactCurveError::blocked(operation, family, reason));
                    }
                }
            }
            Classification::Decided(None) => None,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(operation, family, reason));
            }
        };
        let Some((parameter, point, complementary)) = cut else {
            continue;
        };
        let parameter = if complementary {
            CurveParameter2::from_algebraic_cusp_complement(parameter)
        } else {
            CurveParameter2::from_algebraic_cusp(parameter)
        };
        cuts.push(
            operation,
            family,
            CornerCut2 {
                parameter: Some(parameter),
                point,
                placement,
            },
        )?;
    }
    Ok(cuts)
}

/// Displace the exact chord endpoint along its unit tangent, testing the inward contact
/// and any authorized outward contact against the oriented chord domain.
#[allow(clippy::too_many_arguments)]
pub(super) fn algebraic_chord_chamfer_cuts(
    chord: &crate::BezierAlgebraicChord2,
    setback: &Real,
    setback_sign: RealSign,
    previous: bool,
    mode: CurveCornerMode2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CornerCuts2> {
    chord
        .validate_policy(policy)
        .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?;
    let corner_parameter = if previous {
        chord.end_parameter()
    } else {
        chord.start_parameter()
    };
    let corner = if previous { chord.end() } else { chord.start() };
    if setback_sign == RealSign::Zero {
        return Ok(CornerCuts2 {
            first: Some(CornerCut2 {
                parameter: Some(CurveParameter2::from_algebraic_chord(corner_parameter)),
                point: corner.clone(),
                placement: CornerPlacement2::Corner,
            }),
            second: None,
            overflow: Vec::new(),
        });
    }
    let interior_distance = if previous {
        -setback.clone()
    } else {
        setback.clone()
    };
    let mut cuts = CornerCuts2::default();
    let distances = if mode == CurveCornerMode2::TrimOrExtend {
        [Some(interior_distance.clone()), Some(-interior_distance)]
    } else {
        [Some(interior_distance), None]
    };
    for distance in distances.into_iter().flatten() {
        // Unit-tangent displacement is construction evidence for support
        // incidence. General endpoint fields remain separate behind one lazy
        // normalized expression; only finite-domain placement is a predicate.
        let point = match chord
            .endpoint_at_signed_tangent_distance(previous, distance, policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
        {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(operation, family, reason));
            }
        };
        if let Some(cut) = algebraic_chord_corner_cut_from_support_point(
            chord, point, previous, mode, operation, family, policy,
        )? {
            cuts.push(operation, family, cut)?;
        }
    }
    Ok(cuts)
}

/// Evaluate a scalar offset contact directly. For a selected parameter retain the
/// parallel and its parameter together, blocking unsupported point representations.
pub(super) fn analytic_parallel_point_evidence(
    parallel: &BezierParallel2,
    parameter: &CurveParameter2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CurvePoint2> {
    if let Some(parameter) = parameter
        .as_bezier_parameter()
        .and_then(BezierParameter2::scalar)
    {
        return decided_parallel_point(parallel, parameter, false, operation, family, policy)
            .map(Into::into);
    }
    crate::BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
        parallel.clone(),
        parameter,
        Real::zero(),
        policy,
    )
    .map(CurvePoint2::from)
    .ok_or_else(|| {
        ExactCurveError::blocked(operation, family, crate::UncertaintyReason::Unsupported)
    })
}

/// Compare the contact with both retained source bounds before applying the incident
/// traversal's trim and extension rules.
pub(super) fn retained_parallel_corner_parameter_placement(
    parameter: &CurveParameter2,
    fragment: &crate::BezierParallelFragment2,
    previous: bool,
    mode: CurveCornerMode2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CornerPlacement2>> {
    let compare = |boundary: &BezierParameter2| {
        parameter
            .cmp_by_refinement(&CurveParameter2::from(boundary.clone()), policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))
            .and_then(|ordering| match ordering {
                Classification::Decided(ordering) => Ok(ordering),
                Classification::Uncertain(reason) => {
                    Err(ExactCurveError::blocked(operation, family, reason))
                }
            })
    };
    let start_order = compare(fragment.range().start())?;
    let end_order = compare(fragment.range().end())?;
    Ok(retained_parallel_corner_orders_placement(
        start_order,
        end_order,
        fragment,
        previous,
        mode,
    ))
}

/// Classify a strict interior contact as a trim. Reversal exchanges the high and low
/// continuation rays. A boundary contact is excluded here.
pub(super) fn retained_parallel_corner_orders_placement(
    start_order: std::cmp::Ordering,
    end_order: std::cmp::Ordering,
    fragment: &crate::BezierParallelFragment2,
    previous: bool,
    mode: CurveCornerMode2,
) -> Option<CornerPlacement2> {
    if start_order.is_gt() && end_order.is_lt() {
        return Some(CornerPlacement2::Trim);
    }
    if mode != CurveCornerMode2::TrimOrExtend {
        return None;
    }
    let extends_toward_higher_parameter = previous != fragment.is_reversed();
    ((extends_toward_higher_parameter && end_order.is_gt())
        || (!extends_toward_higher_parameter && start_order.is_lt()))
    .then_some(CornerPlacement2::Extension)
}

/// Refine both endpoint comparisons in the selected chart, admitting strict interiors
/// and only the authorized continuation at the traversal's incident end.
#[allow(clippy::too_many_arguments)]
pub(super) fn selected_fiber_corner_parameter_placement(
    parameter: &CurveParameter2,
    fragment: &crate::bezier_split::BezierSelectedFiberFragment2,
    previous: bool,
    mode: CurveCornerMode2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CornerPlacement2>> {
    let compare = |boundary: &CurveParameter2| {
        parameter
            .cmp_by_refinement(boundary, policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))
            .and_then(|ordering| match ordering {
                Classification::Decided(ordering) => Ok(ordering),
                Classification::Uncertain(reason) => {
                    Err(ExactCurveError::blocked(operation, family, reason))
                }
            })
    };
    let start_order = compare(fragment.range().start())?;
    let end_order = compare(fragment.range().end())?;
    if start_order.is_gt() && end_order.is_lt() {
        return Ok(Some(CornerPlacement2::Trim));
    }
    if mode != CurveCornerMode2::TrimOrExtend {
        return Ok(None);
    }
    let extends_toward_higher_parameter = previous != fragment.is_reversed();
    Ok(((extends_toward_higher_parameter && end_order.is_gt())
        || (!extends_toward_higher_parameter && start_order.is_lt()))
    .then_some(CornerPlacement2::Extension))
}

/// Solve fixed chord distance from the selected corner on its own support, retaining
/// each allowed parameter with the corresponding analytic point.
#[allow(clippy::too_many_arguments)]
pub(super) fn selected_fiber_chamfer_cuts(
    fragment: &crate::bezier_split::BezierSelectedFiberFragment2,
    setback: &Real,
    setback_sign: RealSign,
    previous: bool,
    mode: CurveCornerMode2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CornerCuts2> {
    let corner_parameter = if previous != fragment.is_reversed() {
        fragment.range().end()
    } else {
        fragment.range().start()
    };
    let corner = if previous {
        fragment.end_point().clone()
    } else {
        fragment.start_point().clone()
    };
    if setback_sign == RealSign::Zero {
        return Ok(CornerCuts2 {
            first: Some(CornerCut2 {
                parameter: Some(corner_parameter.clone()),
                point: corner,
                placement: CornerPlacement2::Corner,
            }),
            second: None,
            overflow: Vec::new(),
        });
    }
    let parallel = fragment
        .parallel_carrier()
        .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?;
    let direction = if previous != fragment.is_reversed() {
        crate::BezierParameterRayDirection2::Increasing
    } else {
        crate::BezierParameterRayDirection2::Decreasing
    };
    let parameters = match parallel
        .fixed_distance_incidence(
            &parallel,
            corner_parameter,
            setback,
            fragment.range(),
            (mode == CurveCornerMode2::TrimOrExtend).then_some(direction),
            policy,
        )
        .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
    {
        Classification::Decided(parameters) => parameters,
        Classification::Uncertain(reason) => {
            return Err(ExactCurveError::blocked(operation, family, reason));
        }
    };
    let mut cuts = CornerCuts2::default();
    for parameter in parameters {
        let Some(placement) = selected_fiber_corner_parameter_placement(
            &parameter, fragment, previous, mode, operation, family, policy,
        )?
        else {
            continue;
        };
        let point =
            analytic_parallel_point_evidence(&parallel, &parameter, operation, family, policy)?;
        cuts.push(
            operation,
            family,
            CornerCut2 {
                parameter: Some(parameter),
                point,
                placement,
            },
        )?;
    }
    Ok(cuts)
}

/// Find fixed-distance contacts on a normal parallel in source units. Respect reversed
/// traversal when choosing the outward ray and keep zero setback at the junction.
#[allow(clippy::too_many_arguments)]
pub(super) fn analytic_parallel_chamfer_cuts(
    fragment: &crate::BezierParallelFragment2,
    setback: &Real,
    setback_sign: RealSign,
    previous: bool,
    mode: CurveCornerMode2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CornerCuts2> {
    let corner_parameter = match (previous, fragment.is_reversed()) {
        (true, false) | (false, true) => fragment.range().end(),
        (true, true) | (false, false) => fragment.range().start(),
    };
    let corner = analytic_parallel_point_evidence(
        fragment.parallel(),
        &corner_parameter.clone().into(),
        operation,
        family,
        policy,
    )?;
    if setback_sign == RealSign::Zero {
        return Ok(CornerCuts2 {
            first: Some(CornerCut2 {
                parameter: Some(CurveParameter2::from(corner_parameter.clone())),
                point: corner,
                placement: CornerPlacement2::Corner,
            }),
            second: None,
            overflow: Vec::new(),
        });
    }
    let direction = if previous != fragment.is_reversed() {
        crate::BezierParameterRayDirection2::Increasing
    } else {
        crate::BezierParameterRayDirection2::Decreasing
    };
    let parameters = match fragment
        .parallel()
        .fixed_distance_incidence(
            fragment.parallel(),
            &CurveParameter2::from(corner_parameter.clone()),
            setback,
            &crate::CurveParameterRange2::new_validated(
                fragment.range().start().clone().into(),
                fragment.range().end().clone().into(),
            ),
            (mode == CurveCornerMode2::TrimOrExtend).then_some(direction),
            policy,
        )
        .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
    {
        Classification::Decided(parameters) => parameters,
        Classification::Uncertain(reason) => {
            return Err(ExactCurveError::blocked(operation, family, reason));
        }
    };
    let mut cuts = CornerCuts2::default();
    for parameter in parameters {
        let Some(placement) = retained_parallel_corner_parameter_placement(
            &parameter, fragment, previous, mode, operation, family, policy,
        )?
        else {
            continue;
        };
        let point = analytic_parallel_point_evidence(
            fragment.parallel(),
            &parameter,
            operation,
            family,
            policy,
        )?;
        cuts.push(
            operation,
            family,
            CornerCut2 {
                parameter: Some(parameter),
                point,
                placement,
            },
        )?;
    }
    Ok(cuts)
}

/// Intersect the native span with the setback circle and optionally search the incident
/// exterior ray. Recover exact source points and map parameters back to the authored
/// chart.
#[allow(clippy::too_many_arguments)]
pub(super) fn bezier_chamfer_cuts(
    source: ExactCornerBezier2<'_>,
    setback: &Real,
    setback_sign: RealSign,
    previous: bool,
    mode: CurveCornerMode2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CornerCuts2> {
    let corner = source.corner(previous);
    if setback_sign == RealSign::Zero {
        return Ok(CornerCuts2 {
            first: Some(CornerCut2 {
                parameter: Some(source.curve_parameter(
                    &if previous { Real::one() } else { Real::zero() }.into(),
                    operation,
                    family,
                    policy,
                )?),
                point: corner.clone().into(),
                placement: CornerPlacement2::Corner,
            }),
            second: None,
            overflow: Vec::new(),
        });
    }

    let radius_squared = setback * setback;
    let parallel = exact_corner_bezier_parallel(source, Real::zero(), operation, family)?;
    let parameters = match parallel
        .source_circle_incidence(
            corner,
            &radius_squared,
            &crate::CurveParameterRange2::unit(),
            policy,
        )
        .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
    {
        Classification::Decided(parameters) => parameters,
        Classification::Uncertain(reason) => {
            return Err(ExactCurveError::blocked(operation, family, reason));
        }
    };
    let exterior = if mode == CurveCornerMode2::TrimOrExtend {
        let (anchor, direction) = if previous {
            (Real::one(), crate::BezierParameterRayDirection2::Increasing)
        } else {
            (
                Real::zero(),
                crate::BezierParameterRayDirection2::Decreasing,
            )
        };
        match parallel
            .source_circle_incidence_on_incident_ray(
                corner,
                &radius_squared,
                &anchor,
                direction,
                policy,
            )
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
        {
            Classification::Decided(parameters) => parameters,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(operation, family, reason));
            }
        }
    } else {
        Vec::new()
    };
    let mut cuts = CornerCuts2::default();
    for parameter in parameters.into_iter().chain(exterior) {
        let Some(placement) = bezier_corner_parameter_placement(
            &parameter, previous, mode, operation, family, policy,
        )?
        else {
            continue;
        };
        let point = bezier_parallel_source_point_evidence(
            &parallel, &parameter, operation, family, policy,
        )?;
        let parameter =
            Some(source.curve_parameter(&parameter.into(), operation, family, policy)?);
        cuts.push(
            operation,
            family,
            CornerCut2 {
                parameter,
                point,
                placement,
            },
        )?;
    }
    Ok(cuts)
}

/// Construct circular setbacks by circle incidence for represented corners or exact
/// radial rotation for selected corners. A diameter gives one point and larger chords
/// give none. Filter candidates by the incident sweep.
#[allow(clippy::too_many_arguments)]
pub(super) fn arc_chamfer_cuts(
    arc: ExactCornerArc2,
    setback: &Real,
    setback_sign: RealSign,
    previous: bool,
    mode: CurveCornerMode2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CornerCuts2> {
    let support = arc.support();
    support.validate_circle_support(operation, family, policy)?;
    let corner = match &arc {
        ExactCornerArc2::Native(_) => CurvePoint2::from(
            if previous {
                support.end()
            } else {
                support.start()
            }
            .clone(),
        ),
        ExactCornerArc2::RetainedRational(arc) => if previous {
            arc.fragment.end_point()
        } else {
            arc.fragment.start_point()
        }
        .clone(),
    };
    if setback_sign == RealSign::Zero {
        return Ok(CornerCuts2 {
            first: Some(CornerCut2 {
                parameter: Some(arc.corner_parameter(previous, operation, family, policy)?),
                point: corner.clone(),
                placement: CornerPlacement2::Corner,
            }),
            second: None,
            overflow: Vec::new(),
        });
    }

    let points = if let Some(corner) = corner.coordinates() {
        circular_setback_points(support, corner, setback, operation, family, policy)?
            .map(|point| point.map(CurvePoint2::from))
    } else {
        // A setback on a known circle is a rotation of the incident radius.
        // Keep the selected endpoint field instead of adjoining another root
        // merely to solve two circles that already share this radial frame.
        let cosine = Real::one()
            - (setback * setback / (Real::from(2) * support.radius_squared()))
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause.into()))?;
        let sine_squared = Real::one() - &cosine * &cosine;
        let sign = match crate::classify::real_sign(&sine_squared, policy) {
            Some(sign) => sign,
            None => {
                return Err(ExactCurveError::blocked(
                    operation,
                    family,
                    crate::UncertaintyReason::RealSign,
                ));
            }
        };
        if sign == RealSign::Negative {
            return Ok(CornerCuts2::default());
        }
        let sine = sine_squared
            .sqrt()
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause.into()))?;
        let rotate =
            |sine: Real| -> ExactCurveResult<CurvePoint2> {
                let center = support.center();
                let complement = Real::one() - &cosine;
                let transform = crate::Similarity2::try_from_real_affine(
                    cosine.clone(),
                    -&sine,
                    sine.clone(),
                    cosine.clone(),
                    center.x() * &complement + center.y() * &sine,
                    center.y() * complement - center.x() * sine,
                )
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?;
                Ok(crate::bezier_offset::BezierSimilarityPoint2::new(
                    corner.clone(),
                    transform,
                    policy,
                )
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
                .into())
            };
        [
            Some(rotate(sine.clone())?),
            if sign == RealSign::Zero {
                None
            } else {
                Some(rotate(-sine)?)
            },
        ]
    };
    let mut cuts = CornerCuts2::default();
    for point in points.into_iter().flatten() {
        let cut = match &arc {
            ExactCornerArc2::RetainedRational(arc) => {
                arc.cut_at_incident_point(point, previous, mode, false, operation, family, policy)?
            }
            ExactCornerArc2::Native(_) => arc_corner_cut_from_incident_point(
                &arc,
                point
                    .coordinates()
                    .expect("native circular setback")
                    .clone(),
                previous,
                mode,
                operation,
                family,
                policy,
            )?,
        };
        if let Some(cut) = cut {
            cuts.push(operation, family, cut)?
        }
    }
    Ok(cuts)
}

/// The circle relation owns these exact contact points. Chart inverses may
/// recover source parameters without constructing a second point authority.
pub(super) fn circular_setback_points(
    support: &CircularArc2,
    corner: &Point2,
    setback: &Real,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<[Option<Point2>; 2]> {
    let setback_squared = setback * setback;
    let relation = crate::intersect::circle_relation_from_supports(
        support.center(),
        support.radius_squared_ref(),
        corner,
        &setback_squared,
        policy,
    )
    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?;
    Ok(match relation {
        crate::CircleCircleRelation::Disjoint => [None, None],
        crate::CircleCircleRelation::Tangent { point } => [Some(point), None],
        crate::CircleCircleRelation::Secant {
            first_point,
            second_point,
        } => [Some(first_point), Some(second_point)],
        crate::CircleCircleRelation::Coincident => {
            return Err(ExactCurveError::blocked(
                operation,
                family,
                crate::UncertaintyReason::Unsupported,
            ));
        }
        crate::CircleCircleRelation::Uncertain { reason } => {
            return Err(ExactCurveError::blocked(operation, family, reason));
        }
    })
}

/// Place a known circular incidence using sweep membership and an interior fraction.
/// Require continuation through the original corner for extensions. Delegate retained
/// rational charts to their own inverse map.
#[allow(clippy::too_many_arguments)]
pub(super) fn arc_corner_cut_from_incident_point(
    arc: &ExactCornerArc2,
    point: Point2,
    previous: bool,
    mode: CurveCornerMode2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CornerCut2>> {
    if let ExactCornerArc2::RetainedRational(arc) = arc {
        return arc.cut_at_incident_point(
            point.into(),
            previous,
            mode,
            false,
            operation,
            family,
            policy,
        );
    }
    // The chamfer circle relation or fillet offset/contact construction has
    // already certified source-support incidence. Re-expanding the radical
    // construction through `contains_point` would ask Hyperreal to rediscover
    // that equality and can block STRICT on an otherwise exact square-root
    // representation. Only sweep membership is a new predicate here.
    let support = arc.support();
    match support.contains_sweep_point_with_policy(&point, policy) {
        Classification::Decided(true) => {
            let sweep_fraction = match support
                .sweep_fraction_for_incident_point(&point, policy)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
            {
                Classification::Decided(parameter) => parameter,
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(operation, family, reason));
                }
            };
            if corner_parameter_placement(
                &sweep_fraction,
                previous,
                CurveCornerMode2::TrimOnly,
                operation,
                family,
                policy,
            )? == Some(CornerPlacement2::Trim)
            {
                return Ok(Some(CornerCut2 {
                    parameter: exact_corner_parameter(sweep_fraction),
                    point: point.into(),
                    placement: CornerPlacement2::Trim,
                }));
            }
        }
        Classification::Decided(false) if mode == CurveCornerMode2::TrimOrExtend => {
            if arc_extension_contains_corner(support, &point, previous, operation, family, policy)?
            {
                return Ok(Some(CornerCut2 {
                    parameter: Some(arc.corner_parameter(previous, operation, family, policy)?),
                    point: point.into(),
                    placement: CornerPlacement2::Extension,
                }));
            }
        }
        Classification::Decided(false) => {}
        Classification::Uncertain(reason) => {
            return Err(ExactCurveError::blocked(operation, family, reason));
        }
    }
    Ok(None)
}

/// Apply fillet contact ownership to a point already on the circle. Distinguish endpoint
/// permissions, deferred junction markers and complementary sweep extensions. Keep
/// selected evidence for reconstruction.
pub(crate) fn arc_fillet_cut_from_incident_point(
    arc: &ExactCornerArc2,
    point: CurvePoint2,
    deferred_arc_contact: bool,
    previous: bool,
    domain: FilletContactDomain2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CornerCut2>> {
    if let ExactCornerArc2::RetainedRational(arc) = arc {
        return arc.cut_at_incident_point(
            point,
            previous,
            domain.mode(),
            matches!(domain, FilletContactDomain2::SourceChart(_)),
            CurveOperation2::Fillet,
            family,
            policy,
        );
    }
    use crate::segment::ArcSweepPointLocation2;

    let mode = domain.mode();
    let support = arc.support();
    match support
        .strict_incident_point_evidence_location(&point, policy)
        .map_err(|cause| ExactCurveError::invalid(CurveOperation2::Fillet, family, cause))?
    {
        Classification::Decided(ArcSweepPointLocation2::Interior) => {
            let parameter = if deferred_arc_contact {
                Some(arc.corner_parameter(previous, CurveOperation2::Fillet, family, policy)?)
            } else {
                None
            };
            Ok(Some(CornerCut2 {
                parameter,
                point,
                placement: CornerPlacement2::Trim,
            }))
        }
        Classification::Decided(ArcSweepPointLocation2::Endpoint) => {
            if matches!(domain, FilletContactDomain2::AuthoredCurve(_)) {
                return Ok(None);
            }
            let at_start = match point.same_point(&support.start().clone().into(), policy) {
                Classification::Decided(at_start) => at_start,
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        family,
                        reason,
                    ));
                }
            };
            let parameter: CurveParameter2 =
                if at_start { Real::zero() } else { Real::one() }.into();
            let corner = arc.corner_parameter(previous, CurveOperation2::Fillet, family, policy)?;
            let placement =
                domain.with_boundary_contact(None, &parameter, || corner, family, policy)?;
            Ok(placement.map(|placement| CornerCut2 {
                point,
                parameter: Some(parameter),
                placement,
            }))
        }
        Classification::Decided(ArcSweepPointLocation2::Outside)
            if mode == CurveCornerMode2::TrimOrExtend =>
        {
            // On-circle points outside the closed authored sweep lie in its
            // incident circular complement. Both authored endpoints were
            // excluded above, so no additional angular reconstruction is needed.
            Ok(Some(CornerCut2 {
                parameter: Some(arc.corner_parameter(
                    previous,
                    CurveOperation2::Fillet,
                    family,
                    policy,
                )?),
                point,
                placement: CornerPlacement2::Extension,
            }))
        }
        Classification::Decided(ArcSweepPointLocation2::Outside) => Ok(None),
        Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
            CurveOperation2::Fillet,
            family,
            reason,
        )),
    }
}

/// Validate the supporting circle before taking the exact square root of its stored
/// squared radius.
pub(super) fn exact_corner_arc_radius(
    arc: &CircularArc2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Real> {
    arc.validate_circle_support(operation, family, policy)?;
    arc.radius_squared()
        .sqrt()
        .map_err(|cause| ExactCurveError::invalid(operation, family, cause.into()))
}

/// Continue the previous arc to a certified contact or start the next
/// arc there. Preserve the directed circle and its incident conic. The
/// new sweep cannot inherit the original bulge or angular caches.
fn extended_corner_arc(
    arc: &CircularArc2,
    point: &Point2,
    previous: bool,
    operation: CurveOperation2,
    family: CurveFamily2,
) -> ExactCurveResult<CircularArc2> {
    let (start, end) = if previous {
        (arc.start(), point)
    } else {
        (point, arc.end())
    };
    let extended = CircularArc2::new_with_certified_radius(
        start.clone(),
        end.clone(),
        arc.center().clone(),
        arc.radius_squared(),
        arc.is_clockwise(),
        None,
    )
    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?;
    Ok(extended.with_retained_circular_conic(arc.retained_circular_conic().cloned()))
}

/// Check that extending to the proposed on-circle point in the existing sweep direction
/// passes through the old junction.
pub(super) fn arc_extension_contains_corner(
    arc: &CircularArc2,
    point: &Point2,
    previous: bool,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<bool> {
    let extended = extended_corner_arc(arc, point, previous, operation, family)?;
    let retained_corner = if previous { arc.end() } else { arc.start() };
    match extended.contains_sweep_point_with_policy(retained_corner, policy) {
        Classification::Decided(contains) => Ok(contains),
        Classification::Uncertain(reason) => {
            Err(ExactCurveError::blocked(operation, family, reason))
        }
    }
}

/// Divide positive setback by segment length to obtain the affine displacement. Keep
/// strict interior cuts and, when allowed, the opposite ray. Zero preserves the
/// junction.
#[allow(clippy::too_many_arguments)]
pub(super) fn line_chamfer_cuts(
    line: &LineSeg2,
    setback: &Real,
    setback_sign: RealSign,
    previous: bool,
    mode: CurveCornerMode2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CornerCuts2> {
    if setback_sign == RealSign::Zero {
        return Ok(CornerCuts2 {
            first: Some(CornerCut2 {
                parameter: exact_corner_parameter(if previous {
                    Real::one()
                } else {
                    Real::zero()
                }),
                point: if previous {
                    line.end().clone()
                } else {
                    line.start().clone()
                }
                .into(),
                placement: CornerPlacement2::Corner,
            }),
            second: None,
            overflow: Vec::new(),
        });
    }
    let (dx, dy) = line.delta();
    let (_, _, length) = line_unit_direction(&dx, &dy, operation, family, policy)?;
    let ratio = (setback / &length)
        .map_err(|cause| ExactCurveError::invalid(operation, family, cause.into()))?;
    let interior_parameter = if previous {
        Real::one() - &ratio
    } else {
        ratio.clone()
    };
    let mut cuts = CornerCuts2::default();
    let interior_after_zero = compare_corner_parameter(
        &interior_parameter,
        &Real::zero(),
        operation,
        family,
        policy,
    )?;
    let interior_before_one =
        compare_corner_parameter(&interior_parameter, &Real::one(), operation, family, policy)?;
    if interior_after_zero == std::cmp::Ordering::Greater
        && interior_before_one == std::cmp::Ordering::Less
    {
        cuts.push(
            operation,
            family,
            CornerCut2 {
                point: line
                    .point_at(interior_parameter.clone())
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
                    .into(),
                parameter: exact_corner_parameter(interior_parameter),
                placement: CornerPlacement2::Trim,
            },
        )?;
    }
    if mode == CurveCornerMode2::TrimOrExtend {
        let extension_parameter = if previous {
            Real::one() + ratio
        } else {
            -ratio
        };
        cuts.push(
            operation,
            family,
            CornerCut2 {
                point: line
                    .point_at(extension_parameter.clone())
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
                    .into(),
                parameter: exact_corner_parameter(extension_parameter),
                placement: CornerPlacement2::Extension,
            },
        )?;
    }
    Ok(cuts)
}

/// Reconstructed incident traversal before it is spliced into a path.
pub(super) enum MaterializedCornerSide2 {
    /// A single curve covers the surviving side.
    One(
        /// Trimmed, unchanged or extended incident curve.
        Curve2,
    ),
    /// The spline stays intact and a continued end span supplies the extra traversal.
    SplineExtension {
        /// Original spline in its authored knot domain.
        source: Curve2,
        /// Exact continuation of the incident span beyond its original knot interval.
        extension: Curve2,
        /// Place the extension after the incoming spline or before the outgoing spline.
        previous: bool,
    },
}

impl MaterializedCornerSide2 {
    /// Return the number of additional slots needed beyond the original incident curve.
    pub(super) const fn extra_curve_count(&self) -> usize {
        match self {
            Self::One(_) => 0,
            Self::SplineExtension { .. } => 1,
        }
    }

    /// Move this side into the output in traversal order, keeping a spline continuation
    /// next to the connector.
    pub(super) fn append_to(self, curves: &mut Vec<Curve2>) {
        match self {
            Self::One(curve) => curves.push(curve),
            Self::SplineExtension {
                source,
                extension,
                previous: true,
            } => curves.extend([source, extension]),
            Self::SplineExtension {
                source,
                extension,
                previous: false,
            } => curves.extend([extension, source]),
        }
    }
}

/// Ordered remainder of a single closed curve after both cuts at its seam, excluding the
/// new connector.
pub(super) enum MaterializedCornerBody2 {
    /// One interval suffices for the entire remainder.
    One(
        /// Traversal from the outgoing cut to the incoming cut.
        Curve2,
    ),
    /// A spline has one exterior continuation and a surviving original interval.
    Two(
        /// First piece, starting at the outgoing cut.
        Curve2,
        /// Second piece, ending at the incoming cut.
        Curve2,
    ),
    /// Both spline ends extend, with the original traversal between them.
    Three(
        /// Continuation before the first knot.
        Curve2,
        /// Original spline in its authored domain.
        Curve2,
        /// Continuation after the last knot.
        Curve2,
    ),
}

impl MaterializedCornerBody2 {
    /// Join the two reconstructed spline sides without duplicating the source. Requires
    /// at least one extension and the incoming and outgoing roles assigned at the seam.
    pub(super) fn from_spline_sides(
        next: MaterializedCornerSide2,
        previous: MaterializedCornerSide2,
    ) -> Self {
        match (next, previous) {
            (
                MaterializedCornerSide2::SplineExtension {
                    extension,
                    previous: false,
                    ..
                },
                MaterializedCornerSide2::One(previous),
            ) => Self::Two(extension, previous),
            (
                MaterializedCornerSide2::One(next),
                MaterializedCornerSide2::SplineExtension {
                    extension,
                    previous: true,
                    ..
                },
            ) => Self::Two(next, extension),
            (
                MaterializedCornerSide2::SplineExtension {
                    source,
                    extension: next_extension,
                    previous: false,
                },
                MaterializedCornerSide2::SplineExtension {
                    extension: previous_extension,
                    previous: true,
                    ..
                },
            ) => Self::Three(next_extension, source, previous_extension),
            _ => unreachable!("corner sides retain their incident traversal direction"),
        }
    }

    /// Count the slots needed for the remainder before inserting the seam connector.
    pub(super) const fn curve_count(&self) -> usize {
        match self {
            Self::One(_) => 1,
            Self::Two(_, _) => 2,
            Self::Three(_, _, _) => 3,
        }
    }

    /// Move the surviving pieces into the destination from the outgoing cut to the
    /// incoming cut.
    pub(super) fn append_to(self, curves: &mut Vec<Curve2>) {
        match self {
            Self::One(curve) => curves.push(curve),
            Self::Two(first, second) => curves.extend([first, second]),
            Self::Three(first, second, third) => curves.extend([first, second, third]),
        }
    }
}

/// Rebuild the traversal between the two cuts on a single curve. Join spline
/// continuations around the original chart, use affine Bézier extension where supported
/// and recover arc trim parameters from incidence.
pub(super) fn materialize_single_curve_corner_body(
    curve: &Curve2,
    previous: &CornerCut2,
    next: &CornerCut2,
    operation: CurveOperation2,
    policy: &CurveContext,
) -> ExactCurveResult<MaterializedCornerBody2> {
    if previous.placement == CornerPlacement2::Extension
        || next.placement == CornerPlacement2::Extension
    {
        if matches!(
            curve.geometry(),
            Some(CurveGeometry2::PolynomialBSpline(_)) | Some(CurveGeometry2::Nurbs(_))
        ) {
            return Ok(MaterializedCornerBody2::from_spline_sides(
                materialize_corner_side(curve, next, false, operation, policy)?,
                materialize_corner_side(curve, previous, true, operation, policy)?,
            ));
        }
        let start = next.exact_parameter().ok_or_else(|| {
            ExactCurveError::blocked(
                operation,
                curve.family(),
                crate::UncertaintyReason::Unsupported,
            )
        })?;
        let end = previous.exact_parameter().ok_or_else(|| {
            ExactCurveError::blocked(
                operation,
                curve.family(),
                crate::UncertaintyReason::Unsupported,
            )
        })?;
        return materialize_affine_corner_subcurve(curve, start, end, operation, policy)
            .map(MaterializedCornerBody2::One);
    }

    let parameter = |cut: &CornerCut2| {
        cut.exact_parameter().cloned().ok_or_else(|| {
            ExactCurveError::blocked(
                operation,
                curve.family(),
                crate::UncertaintyReason::Unsupported,
            )
        })
    };
    let (start, end) = if let Some(CurveGeometry2::CircularArc(arc)) = curve.geometry() {
        (
            materialized_arc_cut_parameter(curve, arc, next, operation, policy)?,
            materialized_arc_cut_parameter(curve, arc, previous, operation, policy)?,
        )
    } else {
        (parameter(next)?, parameter(previous)?)
    };
    curve
        .subcurve_raw(start, end, policy)
        .map_err(|error| remap_operation(error, operation))
        .map(MaterializedCornerBody2::One)
}

/// Keep a zero setback's incident parameter. On a full turn its point
/// alone would always invert to zero, losing the incoming visit at one.
/// For a trim, invert the certified Cartesian contact because a deferred
/// endpoint marker or angular fraction cannot supply rational lineage.
/// Missing coordinates or an undecided inverse block reconstruction.
pub(super) fn materialized_arc_cut_parameter(
    curve: &Curve2,
    arc: &CircularArc2,
    cut: &CornerCut2,
    operation: CurveOperation2,
    policy: &CurveContext,
) -> ExactCurveResult<Real> {
    if cut.placement == CornerPlacement2::Corner {
        return cut.exact_parameter().cloned().ok_or_else(|| {
            ExactCurveError::blocked(
                operation,
                curve.family(),
                crate::UncertaintyReason::Unsupported,
            )
        });
    }
    let point = cut.exact_point().ok_or_else(|| {
        ExactCurveError::blocked(
            operation,
            curve.family(),
            crate::UncertaintyReason::Unsupported,
        )
    })?;
    // Deferred circle contacts carry endpoint markers, not source parameters.
    // The certified point supplies the actual chart coordinate for lineage.
    match arc
        .parameter_at_incident_point(point, policy)
        .map_err(|cause| ExactCurveError::invalid(operation, curve.family(), cause))?
    {
        Classification::Decided(parameter) => Ok(parameter),
        Classification::Uncertain(reason) => {
            Err(ExactCurveError::blocked(operation, curve.family(), reason))
        }
    }
}

/// Represent an extended spline by its original traversal and a continuation of the
/// first or last native span. Require a represented cut and map its authored knot value
/// to local units.
pub(super) fn materialize_corner_side(
    curve: &Curve2,
    cut: &CornerCut2,
    previous: bool,
    operation: CurveOperation2,
    policy: &CurveContext,
) -> ExactCurveResult<MaterializedCornerSide2> {
    if cut.placement != CornerPlacement2::Extension
        || !matches!(
            curve.geometry(),
            Some(CurveGeometry2::PolynomialBSpline(_)) | Some(CurveGeometry2::Nurbs(_))
        )
    {
        return materialize_corner_cut(curve, cut, previous, operation, policy)
            .map(MaterializedCornerSide2::One);
    }

    let parameter = cut.exact_parameter().ok_or_else(|| {
        ExactCurveError::blocked(
            operation,
            curve.family(),
            crate::UncertaintyReason::Unsupported,
        )
    })?;
    cut.exact_point().ok_or_else(|| {
        ExactCurveError::blocked(
            operation,
            curve.family(),
            crate::UncertaintyReason::Unsupported,
        )
    })?;
    let fragments = curve.native_bezier_fragments_for_operation(policy, operation)?;
    let fragment = if previous {
        fragments.last()
    } else {
        fragments.first()
    }
    .ok_or_else(|| {
        ExactCurveError::invalid(
            operation,
            curve.family(),
            CurveError::Topology(
                "spline corner extension did not retain an incident native span".into(),
            ),
        )
    })?;
    let (span_start, span_end) = fragment.parameter_range();
    let local_parameter = ((parameter - span_start) / (span_end - span_start))
        .map_err(|cause| ExactCurveError::invalid(operation, curve.family(), cause.into()))?;
    let (start, end) = if previous {
        (Real::one(), local_parameter)
    } else {
        (local_parameter, Real::zero())
    };
    let extension = match fragment
        .native_curve()
        .subcurve_between_affine_exact(&start, &end, policy)
        .map_err(|cause| ExactCurveError::invalid(operation, curve.family(), cause))?
    {
        Classification::Decided(extension) => Curve2::try_from(extension)
            .map_err(|cause| ExactCurveError::invalid(operation, curve.family(), cause))?,
        Classification::Uncertain(reason) => {
            return Err(ExactCurveError::blocked(operation, curve.family(), reason));
        }
    };
    Ok(MaterializedCornerSide2::SplineExtension {
        source: curve.clone(),
        extension,
        previous,
    })
}

/// Materialize a direct polynomial or rational Bézier interval, including permitted
/// exterior parameters. Preserve a blocked restriction and reject unsupported native
/// families.
pub(super) fn materialize_affine_corner_subcurve(
    curve: &Curve2,
    start: &Real,
    end: &Real,
    operation: CurveOperation2,
    policy: &CurveContext,
) -> ExactCurveResult<Curve2> {
    let source = match curve.geometry() {
        Some(CurveGeometry2::QuadraticBezier(source)) => BezierSubcurve2::Quadratic(source.clone()),
        Some(CurveGeometry2::CubicBezier(source)) => BezierSubcurve2::Cubic(source.clone()),
        Some(CurveGeometry2::RationalQuadraticBezier(source)) => {
            BezierSubcurve2::RationalQuadratic(source.clone())
        }
        Some(CurveGeometry2::RationalBezier(source)) => BezierSubcurve2::Rational(source.clone()),
        _ => {
            return Err(ExactCurveError::blocked(
                operation,
                curve.family(),
                crate::UncertaintyReason::Unsupported,
            ));
        }
    };
    match source
        .subcurve_between_affine_exact(start, end, policy)
        .map_err(|cause| ExactCurveError::invalid(operation, curve.family(), cause))?
    {
        Classification::Decided(span) => Curve2::try_from(span)
            .map_err(|cause| ExactCurveError::invalid(operation, curve.family(), cause)),
        Classification::Uncertain(reason) => {
            Err(ExactCurveError::blocked(operation, curve.family(), reason))
        }
    }
}

/// Reconstruct one native side using the certified cut. Preserve the junction for zero
/// setback, retain circular incidence on trims and continue supported lines, circles or
/// affine Bézier charts for extensions.
pub(super) fn materialize_corner_cut(
    curve: &Curve2,
    cut: &CornerCut2,
    previous: bool,
    operation: CurveOperation2,
    policy: &CurveContext,
) -> ExactCurveResult<Curve2> {
    match cut.placement {
        CornerPlacement2::Trim => {
            if let Some(CurveGeometry2::CircularArc(arc)) = curve.geometry() {
                let point = cut.exact_point().ok_or_else(|| {
                    ExactCurveError::blocked(
                        operation,
                        curve.family(),
                        crate::UncertaintyReason::Unsupported,
                    )
                })?;
                // The carrier solver already certified the strict parameter
                // placement and the circle kernel certified `cut.point` on
                // the support. Retain that exact point as the fragment
                // endpoint instead of evaluating an algebraically equivalent
                // rational parameter and then asking path connectivity to
                // rediscover the equality.
                let parameter = materialized_arc_cut_parameter(curve, arc, cut, operation, policy)?;
                let domain = curve.native_parameter_domain()?;
                let (start, end) = if previous {
                    (domain.start().clone(), parameter)
                } else {
                    (parameter, domain.end().clone())
                };
                let lineage = curve
                    .lineage_subrange(&start, &end)
                    .map_err(|error| remap_operation(error, operation))?;
                let constructor = if arc.endpoints_on_stored_circle_are_certified() {
                    CircularArc2::new_with_certified_radius
                } else {
                    CircularArc2::new_unchecked_with_radius
                };
                let trimmed = if previous {
                    constructor(
                        arc.start().clone(),
                        point.clone(),
                        arc.center().clone(),
                        arc.radius_squared(),
                        arc.is_clockwise(),
                        None,
                    )
                } else {
                    constructor(
                        point.clone(),
                        arc.end().clone(),
                        arc.center().clone(),
                        arc.radius_squared(),
                        arc.is_clockwise(),
                        None,
                    )
                };
                let trimmed = trimmed
                    .map_err(|cause| {
                        crate::ExactCurveError::invalid(operation, curve.family(), cause)
                    })?
                    .with_retained_circular_conic(arc.retained_circular_conic().cloned());
                Curve2::from_geometry_with_lineage(CurveGeometry2::CircularArc(trimmed), lineage)
                    .map_err(|cause| ExactCurveError::invalid(operation, curve.family(), cause))
            } else {
                let parameter = cut.exact_parameter().ok_or_else(|| {
                    ExactCurveError::blocked(
                        operation,
                        curve.family(),
                        crate::UncertaintyReason::Unsupported,
                    )
                })?;
                let domain = curve.native_parameter_domain()?;
                let (start, end) = if previous {
                    (domain.start().clone(), parameter.clone())
                } else {
                    (parameter.clone(), domain.end().clone())
                };
                curve
                    .subcurve_raw(start, end, policy)
                    .map_err(|error| remap_operation(error, operation))
            }
        }
        CornerPlacement2::Corner => Ok(curve.clone()),
        CornerPlacement2::Extension => {
            let point = cut.exact_point().ok_or_else(|| {
                ExactCurveError::blocked(
                    operation,
                    curve.family(),
                    crate::UncertaintyReason::Unsupported,
                )
            })?;
            if let Some(line) = exact_linear_corner_line(curve) {
                // An outward contact continues the original traversal. The
                // opposite endpoint still owns its tangencies, while the
                // old junction is now strictly inside the extended segment.
                let (start, end, retained) = if previous {
                    (
                        line.start().clone(),
                        point.clone(),
                        crate::BezierEndpoint::Start,
                    )
                } else {
                    (
                        point.clone(),
                        line.end().clone(),
                        crate::BezierEndpoint::End,
                    )
                };
                let extended = line
                    .fragment_between_with_certified_direction(start, end, false)
                    .map_err(|cause| ExactCurveError::invalid(operation, curve.family(), cause))?;
                let Some(CurveGeometry2::QuadraticBezier(source)) = curve.geometry() else {
                    return Curve2::try_from(extended).map_err(|cause| {
                        ExactCurveError::invalid(operation, curve.family(), cause)
                    });
                };
                let invalid = |cause| ExactCurveError::invalid(operation, curve.family(), cause);
                let contacts = source.line_contacts_at(retained).map_err(invalid)?;
                QuadraticBezier2::from_line_and_contacts(extended, contacts)
                    .and_then(Curve2::try_from)
                    .map_err(invalid)
            } else if let Some(CurveGeometry2::CircularArc(arc)) = curve.geometry() {
                extended_corner_arc(arc, point, previous, operation, curve.family()).and_then(
                    |arc| {
                        Curve2::try_from(arc).map_err(|cause| {
                            ExactCurveError::invalid(operation, curve.family(), cause)
                        })
                    },
                )
            } else if let Some(arc) = retained_rational_arc_support(curve, operation, policy)? {
                extended_corner_arc(&arc, point, previous, operation, curve.family()).and_then(
                    |arc| {
                        Curve2::try_from(arc).map_err(|cause| {
                            ExactCurveError::invalid(operation, curve.family(), cause)
                        })
                    },
                )
            } else if let Some(parameter) = cut.exact_parameter() {
                let domain = curve.native_parameter_domain()?;
                let (start, end) = if previous {
                    (domain.start(), parameter)
                } else {
                    (parameter, domain.end())
                };
                materialize_affine_corner_subcurve(curve, start, end, operation, policy)
            } else {
                Err(ExactCurveError::blocked(
                    operation,
                    curve.family(),
                    crate::UncertaintyReason::Unsupported,
                ))
            }
        }
    }
}

/// Require decided internal joins and closing seam before a closed-path edit. Attribute
/// invalid joins or unresolved connectivity to the requested operation.
pub(super) fn certify_closed_path(
    path: &CurvePath2,
    operation: CurveOperation2,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    match validate_closed_curve_path_connectivity(path, policy)
        .map_err(|error| remap_operation(error, operation))?
    {
        Classification::Decided(()) => Ok(()),
        Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
            operation,
            path.data.curves[0].family(),
            reason,
        )),
    }
}

/// Check successive scalar bounds in chart order. The flag admits
/// equality at this bound. A proved violation settles invalidity even
/// if another comparison is undecided. Work refusal takes precedence.
fn validate_subdivision_bounds<'a>(
    bounds: impl IntoIterator<Item = (&'a Real, &'a Real, bool)>,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    let operation = CurveOperation2::Subdivision;
    let check_work = || ExactCurveError::decided_for(operation, family, crate::policy::poll_work());
    check_work()?;
    let mut unresolved = false;
    for (left, right, allow_equal) in bounds {
        let order = crate::classify::compare_reals(left, right, policy);
        check_work()?;
        match order {
            Some(order) if order.is_lt() || (allow_equal && order.is_eq()) => {}
            Some(_) => {
                return Err(ExactCurveError::invalid(
                    operation,
                    family,
                    CurveError::InvalidCurveParameter,
                ));
            }
            None => unresolved = true,
        }
    }
    if unresolved {
        return Err(ExactCurveError::blocked(
            operation,
            family,
            crate::UncertaintyReason::Ordering,
        ));
    }
    Ok(())
}

/// Require a strict interior split. Either endpoint invalidates the cut.
pub(super) fn validate_strict_split_parameter(
    domain_start: &Real,
    parameter: &Real,
    domain_end: &Real,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    validate_subdivision_bounds(
        [
            (domain_start, parameter, false),
            (parameter, domain_end, false),
        ],
        family,
        policy,
    )
}

/// Require a positive-length ascending restriction inside the closed source
/// domain. Unresolved order blocks a range that may still be admissible.
pub(super) fn validate_subcurve_range(
    domain_start: &Real,
    start: &Real,
    end: &Real,
    domain_end: &Real,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    validate_subdivision_bounds(
        [
            (domain_start, start, true),
            (start, end, false),
            (end, domain_end, true),
        ],
        family,
        policy,
    )
}

/// Verify the blockers and retained point images consumed by corner edits.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::UncertaintyReason;
    use crate::test_support::{
        after_denial, assert_same_point, point as p, sqrt_half_parameter,
        terminally_unresolved_zero,
    };

    /// Require both directions of a quarter-circle extension to retain
    /// the old junction inside the semicircle after an interrupted attempt.
    #[test]
    fn corner_arc_owner_retry() {
        let arc = CircularArc2::try_from_center(p(1, 0), p(0, 1), p(0, 0), false).unwrap();
        for (previous, point) in [(true, p(-1, 0)), (false, p(0, -1))] {
            let op = CurveOperation2::Chamfer;
            let family = CurveFamily2::CircularArc;
            let query = || {
                arc_extension_contains_corner(
                    &arc,
                    &point,
                    previous,
                    op,
                    family,
                    &CurveContext::STRICT,
                )
            };
            assert!(
                matches!(crate::storage::interrupt_owner::<crate::segment::CircularArcRetainedFacts2,_>(0,None,query),
                Err(ExactCurveError::Blocked(b)) if b.operation()==op && b.family()==Some(family)
                    && b.reason()==UncertaintyReason::StorageUnavailable)
            );
            assert!(query().unwrap());
        }
    }

    /// The source is (2t, 2t²). Even a warm root image cannot satisfy a
    /// refused operation. The retry must give (√2, 1) on the source.
    #[test]
    fn selected_source_contact_preserves_work_refusal() {
        let curve = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 2));
        let parallel = curve.parallel_left(Real::one()).unwrap();
        let parameter = BezierParameter2::Algebraic(sqrt_half_parameter());
        let family = CurveFamily2::QuadraticBezier;
        let expected = CurvePoint2::from(Point2::new(Real::from(2).sqrt().unwrap(), Real::one()));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for operation in [CurveOperation2::Chamfer, CurveOperation2::Fillet] {
                let contact = || {
                    bezier_parallel_source_point_evidence(
                        &parallel, &parameter, operation, family, &policy,
                    )
                };
                assert_same_point(&contact().unwrap(), &expected, &policy);
                after_denial(|| {
                    assert!(matches!(contact(), Err(ExactCurveError::Blocked(blocker))
                        if blocker.reason() == UncertaintyReason::BudgetExhausted
                            && blocker.operation() == operation
                            && blocker.family() == Some(family)));
                });
                assert_same_point(&contact().unwrap(), &expected, &policy);
            }
        }
    }

    /// At t = 1/√2 the weight polynomial 1 + (u − 2)t² is u/2.
    /// A known pole and an unresolved zero both prevent a finite image.
    #[test]
    fn selected_source_contact_requires_nonzero_denominator() {
        let parameter = BezierParameter2::Algebraic(sqrt_half_parameter());
        let policy = CurveContext::STRICT;
        let family = CurveFamily2::RationalBezier;
        for (u, known_pole) in [(Real::zero(), true), (terminally_unresolved_zero(), false)] {
            let source = RationalBezier2::try_new(
                vec![p(0, 0), p(1, 0), p(2, 2)],
                vec![Real::one(), Real::one(), u - Real::one()],
            )
            .unwrap();
            let Classification::Uncertain(reason) =
                crate::rational_bezier_general::exact_contact_point_evidence(
                    &source, &parameter, &policy,
                )
                .unwrap()
            else {
                panic!("a zero denominator cannot define a finite contact");
            };
            if known_pole {
                assert_eq!(reason, UncertaintyReason::Boundary);
            }
            let parallel = source.parallel_left(Real::zero()).unwrap();
            let operation = CurveOperation2::Chamfer;
            let evidence = bezier_parallel_source_point_evidence(
                &parallel, &parameter, operation, family, &policy,
            );
            assert!(
                matches!(evidence, Err(ExactCurveError::Blocked(blocker))
                if blocker.operation()==operation && blocker.family()==Some(family) && blocker.reason()==reason),
                "expected {reason:?} instead of a source point (known pole = {known_pole})"
            );
        }
    }

    /// Extending a signed offset through a chamfer must retain the same
    /// support and compose another offset in the current traversal.
    #[test]
    fn extended_chamfer_line_keeps_the_signed_offset() {
        check_line_extension(false);
    }

    /// A promoted line keeps the tangent at the surviving endpoint.
    /// The old corner becomes interior and cannot own an endpoint proof.
    #[test]
    fn extended_chamfer_quadratic_keeps_only_the_surviving_contact() {
        check_line_extension(true);
    }

    /// Extend (0, 1)→(4, 1) to (9, 1) and (4, 1)→(4, 6) back to
    /// (4, −5). Both setbacks exceed the respective finite lengths, so
    /// there is exactly one solution in either path direction.
    fn check_line_extension(promote: bool) {
        use crate::BezierEndpoint::{End, Start};
        use crate::bezier::BezierParallelLineTangentContact2 as Contact;
        use crate::test_support::{certified, scalar};
        let base = LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap();
        let offset = base.offset_left(Real::one()).unwrap();
        let first = if promote {
            let start = QuadraticBezier2::new(p(0, 1), p(2, 1), p(4, 3))
                .parallel_left(Real::zero())
                .unwrap();
            let end = QuadraticBezier2::new(p(0, 3), p(2, 1), p(4, 1))
                .parallel_left(Real::zero())
                .unwrap();
            Curve2::try_from(
                QuadraticBezier2::from_line_and_contacts(
                    offset.clone(),
                    vec![
                        Contact::new(start, Real::zero(), Start, false),
                        Contact::new(end, Real::one(), End, false),
                    ],
                )
                .unwrap(),
            )
            .unwrap()
        } else {
            Curve2::try_from(offset.clone()).unwrap()
        };
        let path = CurvePath2::try_new(vec![
            first,
            LineSeg2::try_new(p(4, 1), p(4, 6))
                .unwrap()
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reversed in [false, true] {
                let path = if reversed {
                    path.reversed().unwrap()
                } else {
                    path.clone()
                };
                let (incoming, outgoing) = if reversed { (6, 5) } else { (5, 6) };
                let extend = || {
                    path.chamfer_vertex_by_setbacks_with_policy(
                        1,
                        scalar(incoming),
                        scalar(outgoing),
                        CurveCornerMode2::TrimOrExtend,
                        &policy,
                    )
                };
                if promote {
                    for result in [
                        crate::storage::interrupt_workspace_for::<Contact, _>(1, 0, None, extend),
                        crate::storage::interrupt_owner::<[Contact], _>(0, None, extend),
                        crate::bezier::refuse_line_image(0, extend),
                    ] {
                        crate::test_support::assert_storage_blocker(
                            result,
                            CurveOperation2::Chamfer,
                        );
                    }
                }
                let solutions = certified(extend().unwrap());
                let CurveCornerSolutions2::Unique(result) = solutions else {
                    panic!("expected two extensions")
                };
                let [first, connector, last] = result.curves() else {
                    panic!("expected one connector")
                };
                let (a, b) = if reversed {
                    (p(4, -5), p(9, 1))
                } else {
                    (p(9, 1), p(4, -5))
                };
                assert_eq!(connector.start().coordinates(), Some(&a));
                assert_eq!(connector.end().coordinates(), Some(&b));
                let extended = if reversed { last } else { first };
                if promote {
                    let Some(CurveGeometry2::QuadraticBezier(curve)) = extended.geometry() else {
                        panic!("lost quadratic")
                    };
                    let [contact] = curve.retained_parallel_line_tangent_contacts() else {
                        panic!("expected one surviving tangent")
                    };
                    assert_eq!(contact.line_endpoint(), if reversed { End } else { Start });
                    assert_eq!(
                        contact.parallel().point_at(contact.parameter()).unwrap(),
                        p(0, 1)
                    );
                }
                let line = exact_linear_corner_line(extended).unwrap();
                assert!(line.shares_support_line(&offset));
                let repeated = line.offset_left(scalar(2)).unwrap();
                let expected = base
                    .offset_left(scalar(if reversed { -1 } else { 3 }))
                    .unwrap();
                assert_eq!(
                    repeated.retained_offset_relation(&expected, &policy),
                    Some(crate::segment::RetainedLineRelation2::Coincident)
                );
            }
        }
    }

    /// One impossible bound rejects a line restriction even when
    /// the opposite end cannot be ordered against its boundary.
    #[test]
    fn cut_regression_invalid_subcurve_bound() {
        let line = Curve2::try_from(LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap()).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (start, end) in [
                (-Real::one(), Real::one() + terminally_unresolved_zero()),
                (terminally_unresolved_zero(), Real::from(2)),
            ] {
                let result = line.subcurve_with_policy(start.into(), end.into(), &policy);
                assert!(
                    matches!(
                        result,
                        Err(ExactCurveError::Invalid {
                            operation: CurveOperation2::Subdivision,
                            family: Some(CurveFamily2::Line),
                            cause: CurveError::InvalidCurveParameter,
                        })
                    ),
                    "{result:?}"
                );
            }
        }
    }

    /// When every decided bound is valid, unresolved order remains a
    /// blocker. A proved lower violation needs no terminal upper comparison.
    #[test]
    fn cut_bounds_preserve_ordering_and_certainty() {
        let test = |start: Real, end: Real, policy: &CurveContext| {
            validate_subcurve_range(
                &Real::zero(),
                &start,
                &end,
                &Real::one(),
                CurveFamily2::Line,
                policy,
            )
        };
        assert!(
            matches!(test(terminally_unresolved_zero(), Real::one(), &CurveContext::STRICT),
            Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::Ordering)
        );
        let policy = CurveContext::APPROXIMATE_512;
        let outcome = crate::evaluate_under(policy.predicate_policy(), || {
            test(
                -Real::one(),
                Real::one() + terminally_unresolved_zero(),
                &policy,
            )
        });
        assert!(matches!(
            outcome.certified().unwrap(),
            Err(ExactCurveError::Invalid {
                cause: CurveError::InvalidCurveParameter,
                ..
            })
        ));
    }

    /// A diameter setback on one side and zero on the other retain the
    /// complementary half-turn, even when the seam is the incoming end.
    #[test]
    fn cut_regression_diameter_chamfer() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for clockwise in [false, true] {
                let arc =
                    CircularArc2::try_from_center(p(2, 0), p(2, 0), p(0, 0), clockwise).unwrap();
                let path = CurvePath2::try_new(vec![Curve2::try_from(arc).unwrap()]).unwrap();
                for (incoming, outgoing, sign) in [(0, 4, -1), (4, 0, 1)] {
                    let edit = path.chamfer_vertex_by_setbacks_with_policy(
                        0,
                        Real::from(incoming),
                        Real::from(outgoing),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    );
                    let CurveCornerSolutions2::Unique(result) =
                        crate::test_support::certified(edit.unwrap())
                    else {
                        panic!("the setback circle is tangent at the antipode")
                    };
                    let [connector, body] = result.curves() else {
                        panic!("one chord and one semicircle")
                    };
                    assert_eq!(connector.family(), CurveFamily2::Line);
                    assert_eq!(connector.start().coordinates(), Some(&p(-2 * sign, 0)));
                    assert_eq!(connector.end().coordinates(), Some(&p(2 * sign, 0)));
                    assert_eq!(body.start(), connector.end());
                    assert_eq!(body.end(), connector.start());
                    assert_eq!(body.family(), CurveFamily2::CircularArc);
                    let y = if clockwise { -2 * sign } else { 2 * sign };
                    let half = crate::test_support::ratio(1, 2).into();
                    let middle = crate::test_support::certified(
                        body.point_at_with_policy(&half, &policy).unwrap(),
                    );
                    assert_eq!(middle, CurvePoint2::from(p(0, y)));
                    let (first, second) = crate::test_support::certified(
                        body.split_at_with_policy(half, &policy).unwrap(),
                    );
                    assert_eq!(first.end(), middle);
                    assert_eq!(second.start(), middle);
                }
            }
        }
    }

    /// Even rational comparisons need permission to publish a split or restriction.
    #[test]
    fn cut_regression_range_refusal() {
        let family = CurveFamily2::Line;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let validate = || {
                [
                    validate_strict_split_parameter(
                        &Real::zero(),
                        &Real::one(),
                        &Real::from(2),
                        family,
                        &policy,
                    ),
                    validate_subcurve_range(
                        &Real::zero(),
                        &Real::zero(),
                        &Real::one(),
                        &Real::from(2),
                        family,
                        &policy,
                    ),
                ]
            };
            after_denial(|| {
                for result in validate() {
                    assert!(
                        matches!(result, Err(ExactCurveError::Blocked(b)) if b.operation()==CurveOperation2::Subdivision && b.family()==Some(family) && b.reason()==UncertaintyReason::BudgetExhausted)
                    );
                }
            });
            for result in validate() {
                result.unwrap();
            }
        }
    }
}
