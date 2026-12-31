//! Convert one closed curve path to the oriented primitive edges consumed by the wavefront.
//! One admitted path element supplies one source index. Merging collinear supports,
//! finding events and constructing the graph belong to the contour scheduler.

use super::{
    StraightSkeletonBlocker2, StraightSkeletonResult2, StraightSkeletonStage2,
    blocked_shape_preserving_evidence,
};
use crate::arc_bezier::{rational_bezier_circular_arc, rational_quadratic_circular_arc};
use crate::{
    BezierLineImageFitRelation, CircularArc2, Classification, Contour2, CurveContext, CurveFamily2,
    CurveGeometry2, CurvePath2, CurveResult, ExactCurveError, LineSeg2, Point2, Segment2,
    UncertaintyReason,
};

impl CurvePath2 {
    /// Construct the interior straight skeleton of a closed path reducible to
    /// lines and circular arcs. Generated edges may supply a strict
    /// [complete oriented segment proof](crate::Curve2::native_segment).
    /// Each graph support index still refers to the original path order.
    ///
    /// Authored higher-order line fits also need a continuous traversal in
    /// one direction. Retracing yields a self-contact blocker and a jump
    /// between adjacent spans is a disconnected-path error. Inspect
    /// [`StraightSkeletonResult2::blocker`] when a required reduction or
    /// wavefront event cannot be resolved.
    /// The temporary segment row reserves one slot per edge. Reservation
    /// failure returns a storage blocker before the contour is constructed.
    /// A denied work scope or cancellation blocks the query before
    /// construction or publication, including an empty result.
    pub fn straight_skeleton(&self) -> crate::ExactCurveResult<StraightSkeletonResult2> {
        crate::policy::curve_result_with_work(|| {
            self.straight_skeleton_with_policy(&crate::policy::principal_context())
        })
        .map_err(|cause| {
            ExactCurveError::invalid_unattributed(crate::CurveOperation2::StraightSkeleton, cause)
        })
    }

    /// Reduce edges in source order, then validate contour closure and schedule its events.
    pub(crate) fn straight_skeleton_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<StraightSkeletonResult2> {
        let source_edge_count = self.curves().len();
        let mut segments =
            crate::storage::require_slots(crate::storage::workspace(source_edge_count))?;
        for (curve_index, curve) in self.curves().iter().enumerate() {
            crate::policy::check_curve_work()?;
            let family = curve.family();
            let blocked = |blocker| {
                blocked_shape_preserving_evidence(
                    source_edge_count,
                    StraightSkeletonStage2::InputValidation,
                    blocker,
                )
            };
            let reduction = if let Some(geometry) = curve.geometry() {
                reduce_native_edge(geometry, policy)?
            } else {
                // This proof covers the selected domain and traversal, including reversal.
                // A second line fit on a rational evaluator could discard that evidence.
                match ExactCurveError::classify_result(curve.native_segment())? {
                    Classification::Decided(image) => {
                        Classification::Decided(Some(image.into_segment()))
                    }
                    Classification::Uncertain(UncertaintyReason::Unsupported) => {
                        Classification::Decided(None)
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                }
            };
            let segment = match reduction {
                Classification::Decided(Some(segment)) => segment,
                Classification::Decided(None) => {
                    return Ok(blocked(StraightSkeletonBlocker2::UnsupportedCurveFamily {
                        curve_index,
                        family,
                    }));
                }
                Classification::Uncertain(reason) => {
                    return Ok(blocked(
                        StraightSkeletonBlocker2::UncertainCurveFamilyReduction {
                            curve_index,
                            family,
                            reason,
                        },
                    ));
                }
            };
            if let Segment2::Line(line) = &segment
                && curve.geometry().is_some()
                && family != CurveFamily2::Line
            {
                match curve.fitted_line_has_simple_traversal(line, policy)? {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        return Ok(blocked(StraightSkeletonBlocker2::SelfContact));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(blocked(
                            StraightSkeletonBlocker2::UncertainCurveFamilyReduction {
                                curve_index,
                                family,
                                reason,
                            },
                        ));
                    }
                }
            }
            segments.push(segment);
        }
        Contour2::try_new(segments)?.straight_skeleton_with_policy(policy)
    }
}

/// Recover an oriented primitive candidate from directly stored geometry.
/// Higher-order line fits still require a traversal check on the original curve.
fn reduce_native_edge(
    geometry: &CurveGeometry2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Segment2>>> {
    let line_fit = |fit: BezierLineImageFitRelation| match fit {
        BezierLineImageFitRelation::Fit(fit) => Some(fit.line().clone()),
        BezierLineImageFitRelation::NotLine => None,
    };
    let line = match geometry {
        CurveGeometry2::Line(line) => {
            return Ok(Classification::Decided(Some(Segment2::Line(line.clone()))));
        }
        CurveGeometry2::CircularArc(arc) => {
            return Ok(Classification::Decided(Some(Segment2::Arc(arc.clone()))));
        }
        CurveGeometry2::QuadraticBezier(curve) => curve
            .fit_exact_line_image_with_policy(policy)?
            .map(line_fit),
        CurveGeometry2::CubicBezier(curve) => curve
            .fit_exact_line_image_with_policy(policy)?
            .map(line_fit),
        CurveGeometry2::RationalQuadraticBezier(curve) => {
            return line_or_circle(
                curve
                    .fit_exact_line_image_with_policy(policy)?
                    .map(line_fit),
                || rational_quadratic_circular_arc(curve, policy),
            );
        }
        CurveGeometry2::RationalBezier(curve) => {
            return line_or_circle(
                curve
                    .fit_exact_line_image_with_policy(policy)?
                    .map(line_fit),
                || rational_bezier_circular_arc(curve, policy),
            );
        }
        CurveGeometry2::PolynomialBSpline(spline) => control_net_line_image(
            spline.start(),
            spline.end(),
            spline.control_points(),
            None,
            policy,
        )?,
        CurveGeometry2::Nurbs(spline) => {
            let line = match decided!(
                crate::policy::optional_predicate(spline.project_affine_controls()),
                Ok
            ) {
                Some(controls) => control_net_line_image(
                    spline.start(),
                    spline.end(),
                    controls,
                    Some(spline.homogeneous_controls()),
                    policy,
                )?,
                None => Classification::Decided(None),
            };
            return line_or_circle(line, || nurbs_single_span_circular_arc(spline, policy));
        }
    };
    Ok(line.map(|line| line.map(Segment2::Line)))
}

/// Try a circular-conic proof after an absent or undecided line fit.
/// Preserve a resource stop and keep an undecided first fit if the second
/// test only establishes that the curve lacks a recognized circular image.
fn line_or_circle(
    line: Classification<Option<LineSeg2>>,
    circle: impl FnOnce() -> CurveResult<Classification<Option<CircularArc2>>>,
) -> CurveResult<Classification<Option<Segment2>>> {
    let undecided_line = match line {
        Classification::Decided(Some(line)) => {
            return Ok(Classification::Decided(Some(Segment2::Line(line))));
        }
        Classification::Decided(None) => None,
        Classification::Uncertain(reason) if reason.is_resource_failure() => {
            return Ok(Classification::Uncertain(reason));
        }
        Classification::Uncertain(reason) => Some(reason),
    };
    Ok(match circle()? {
        Classification::Decided(Some(arc)) => Classification::Decided(Some(Segment2::Arc(arc))),
        Classification::Decided(None) => match undecided_line {
            Some(reason) => Classification::Uncertain(reason),
            None => Classification::Decided(None),
        },
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    })
}

/// Try circular-conic recovery on a NURBS with exactly one extracted Bézier span.
/// Multiple spans give no single-span certificate. Failed decomposition retains its cause.
fn nurbs_single_span_circular_arc(
    curve: &crate::NurbsCurve2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<crate::CircularArc2>>> {
    let decomposition = decided!(
        ExactCurveError::classify_result(curve.bezier_decomposition_with_policy(policy))?,
        Ok
    );
    let decomposition = decided!(decomposition, Ok);
    let [span] = decomposition.spans() else {
        return Ok(Classification::Decided(None));
    };
    rational_bezier_circular_arc(span.curve(), policy)
}

/// Test the affine control hull against the closed endpoint segment. Rational controls
/// require weights of one nonzero sign. This geometric screen alone permits retracing
/// and gaps at full-multiplicity knots.
fn control_net_line_image(
    start: &Point2,
    end: &Point2,
    controls: &[Point2],
    homogeneous: Option<&[crate::HomogeneousControl2]>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<crate::LineSeg2>>> {
    if let Some(net) = homogeneous {
        let weights = net.iter().map(|control| control.weight());
        match crate::bezier_fit::weights_known_same_nonzero_sign(weights, policy) {
            Some(true) => {}
            Some(false) => return Ok(Classification::Decided(None)),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
    }
    let line = match crate::LineSeg2::try_new(start.clone(), end.clone()) {
        Ok(line) => line,
        Err(crate::CurveError::ZeroLengthLine) => return Ok(Classification::Decided(None)),
        Err(cause) => return Err(cause),
    };
    for control in controls {
        match line.contains_point_with_policy(control, policy) {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }
    Ok(Classification::Decided(Some(line)))
}

/// Resource stops terminate proof search even if a later fallback could return an image.
#[cfg(test)]
#[test]
fn resource_failure_stops_primitive_reduction() {
    for reason in [
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        let result = line_or_circle(Classification::Uncertain(reason), || {
            panic!("resource stop must end the search")
        })
        .unwrap();
        assert_eq!(result, Classification::Uncertain(reason));
    }
}

/// Both homogeneous nets trace (2t, 0) on the unit interval. Refusing
/// the table or any point must stop primitive search without caching a
/// prefix. A retry must recover the entire oriented endpoint segment.
#[cfg(test)]
#[test]
fn cold_line_projection() {
    use crate::bezier_offset::refuse_matching_row;
    use crate::test_support::{after_denial, point};
    use crate::{
        CancellationToken, HomogeneousControl2, NurbsCurve2, PredicatePolicy, RationalBezier2,
        SplinePeriodicity2, WorkBudget, WorkKind,
    };
    use hyperreal::Real;

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let controls =
            [0, 1, 2].map(|x| HomogeneousControl2::new(Real::from(x), Real::zero(), Real::one()));
        let spline = NurbsCurve2::from_homogeneous_controls(
            2,
            controls.to_vec(),
            [0, 0, 0, 1, 1, 1].map(Real::from).into(),
            SplinePeriodicity2::NonPeriodic,
        )
        .unwrap();
        let span = RationalBezier2::from_homogeneous_controls(controls.into()).unwrap();
        for input in [
            CurveGeometry2::Nurbs(spline),
            CurveGeometry2::RationalBezier(span),
        ] {
            let query = || reduce_native_edge(&input, &crate::policy::principal_context()).unwrap();
            let exhausted = Classification::Uncertain(UncertaintyReason::BudgetExhausted);
            let token = CancellationToken::new();
            let attempt = crate::evaluate_with_cancellable_budget(
                policy,
                WorkBudget::UNLIMITED,
                &token,
                || {
                    assert_eq!(
                        crate::storage::interrupt_workspace(3, 0, Some(token.clone()), query),
                        exhausted
                    );
                },
            );
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
            crate::evaluate_under(policy, || {
                let refused = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
                assert_eq!(crate::storage::with_refused_workspace(3, 0, query), refused);
                for skip in 0..3 {
                    assert_eq!(
                        refuse_matching_row::<(usize, [Real; 2]), _>(1, skip, query),
                        refused
                    );
                }
                let expected = Classification::Decided(Some(Segment2::Line(
                    LineSeg2::try_new(point(0, 0), point(2, 0)).unwrap(),
                )));
                #[cfg(feature = "dispatch-trace")]
                let query = || {
                    use hyperreal::dispatch_trace;
                    dispatch_trace::reset();
                    let result = dispatch_trace::with_recording(query);
                    let trace = dispatch_trace::take_trace();
                    // The spline tests all controls. The Bernstein hull
                    // test needs only the interior point and its box check.
                    let spline = matches!(input, CurveGeometry2::Nurbs(_));
                    assert_eq!(
                        trace.path_count(
                            "hyperlimit",
                            "orient2d",
                            "exact-word-rational-det2-filter"
                        ),
                        if spline { 3 } else { 1 }
                    );
                    assert_eq!(
                        trace.path_count(
                            "hyperlimit",
                            "point_in_ordered_aabb2_coordinates",
                            "exact-rational"
                        ),
                        u64::from(!spline)
                    );
                    assert_eq!(
                        trace.path_count(
                            "hyperlimit",
                            "resolve_real_sign_direct",
                            "structural-real-facts"
                        ),
                        3
                    );
                    result
                };
                assert_eq!(query(), expected);
                assert_eq!(query(), expected);
            })
            .certified()
            .unwrap();
            after_denial(|| assert_eq!(query(), exhausted));
        }
    }
}

/// Require the public scheduler and each event query to preserve an enclosing
/// refusal, even when all three source edges are already native lines.
#[test]
fn skeleton_queries_observe_shared_work() {
    use crate::test_support::{after_denial, triangle_path};
    use crate::{
        CancellationToken, PredicatePolicy, WorkBudget, WorkKind, evaluate_with_cancellable_budget,
    };

    let path = triangle_path(0, 4);
    let contour = Contour2::try_new(
        path.curves()
            .iter()
            .map(|edge| edge.native_segment().unwrap().into_segment())
            .collect(),
    )
    .unwrap();
    let denied = || {
        let errors = [
            path.straight_skeleton().err(),
            contour.straight_skeleton().err(),
            contour.straight_skeleton_vertex_trajectories().err(),
            contour.straight_skeleton_local_arc_events().err(),
            contour.straight_skeleton_splice_events().err(),
            contour.straight_skeleton_global_contact_events().err(),
        ];
        assert_eq!(
            errors.map(|error| matches!(error, Some(ExactCurveError::Blocked(b))
            if b.operation() == crate::CurveOperation2::StraightSkeleton
                && b.family().is_none() && b.reason() == UncertaintyReason::BudgetExhausted)),
            [true; 6]
        );
    };
    after_denial(denied);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let token = CancellationToken::new();
        let attempt =
            evaluate_with_cancellable_budget(policy, WorkBudget::UNLIMITED, &token, || {
                token.cancel();
                denied();
            });
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        crate::evaluate_under(policy, || {
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace;
                // Pin the predicate calls on the same triangle through
                // both entry points and the four separate predictions.
                dispatch_trace::reset();
                dispatch_trace::with_recording(|| {
                    path.straight_skeleton().unwrap();
                    assert_eq!(dispatch_trace::take_trace().layer_count("hyperlimit"), 24);
                    contour.straight_skeleton().unwrap();
                    assert_eq!(dispatch_trace::take_trace().layer_count("hyperlimit"), 24);
                    contour.straight_skeleton_vertex_trajectories().unwrap();
                    assert_eq!(dispatch_trace::take_trace().layer_count("hyperlimit"), 4);
                    contour.straight_skeleton_local_arc_events().unwrap();
                    assert_eq!(dispatch_trace::take_trace().layer_count("hyperlimit"), 4);
                    contour.straight_skeleton_splice_events().unwrap();
                    assert_eq!(dispatch_trace::take_trace().layer_count("hyperlimit"), 4);
                    contour.straight_skeleton_global_contact_events().unwrap();
                    assert_eq!(dispatch_trace::take_trace().layer_count("hyperlimit"), 25);
                });
            }
            assert_eq!(
                contour
                    .straight_skeleton_vertex_trajectories()
                    .unwrap()
                    .len(),
                3
            );
            assert!(
                contour
                    .straight_skeleton_local_arc_events()
                    .unwrap()
                    .is_empty()
            );
            assert_eq!(
                contour.straight_skeleton().unwrap().stage(),
                StraightSkeletonStage2::Complete
            );
        })
        .certified()
        .unwrap();
    }
}

/// Refuse the actual primitive row, then interrupt its reservation. Neither
/// attempt may publish a partial contour or poison a fresh triangle schedule.
#[test]
fn skeleton_path_reservation_is_fallible() {
    use crate::bezier_offset::refuse_matching_row;
    use crate::{
        CancellationToken, PredicatePolicy, WorkBudget, WorkKind, evaluate_with_cancellable_budget,
    };

    let path = crate::test_support::triangle_path(0, 4);
    let run = || path.straight_skeleton();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        crate::evaluate_under(policy, || {
            assert!(matches!(refuse_matching_row::<Segment2, _>(3, 0, run),
                Err(ExactCurveError::Blocked(b)) if b.operation() == crate::CurveOperation2::StraightSkeleton
                && b.family().is_none() && b.reason() == UncertaintyReason::StorageUnavailable));
        }).certified().unwrap();
        let token = CancellationToken::new();
        let attempt = evaluate_with_cancellable_budget(
            policy,
            WorkBudget::UNLIMITED,
            &token,
            || {
                assert!(
                    matches!(crate::storage::interrupt_workspace_for::<Segment2, _>(3, 0, Some(token.clone()), run),
                Err(ExactCurveError::Blocked(b)) if b.operation() == crate::CurveOperation2::StraightSkeleton
                && b.family().is_none() && b.reason() == UncertaintyReason::BudgetExhausted)
                );
            },
        );
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        let result = crate::evaluate_under(policy, run)
            .certified()
            .unwrap()
            .unwrap();
        assert_eq!(result.stage(), StraightSkeletonStage2::Complete);
        assert_eq!(result.source_edge_count(), 3);
        assert_eq!(result.blocker(), None);
        let graph = result.skeleton().unwrap();
        assert_eq!(graph.nodes().len(), 4);
        assert_eq!(graph.arcs().len(), 3);
        // The incenter is (r, r), with r = (4 + 4 - 4√2) / 2.
        let two = crate::Real::from(2);
        let radius = crate::Real::from(4) - two.clone() * two.sqrt().unwrap();
        let equals_radius = |value| {
            hyperlimit::compare_reals(value, &radius, PredicatePolicy::STRICT).value()
                == Some(std::cmp::Ordering::Equal)
        };
        assert!(equals_radius(graph.maximum_time()));
        let center = graph
            .nodes()
            .iter()
            .find(|node| equals_radius(node.time()))
            .unwrap();
        assert!(equals_radius(center.point().x()));
        assert!(equals_radius(center.point().y()));
    }
}
