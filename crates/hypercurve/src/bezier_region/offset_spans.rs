//! Exact offset spans from materialized, parallel and cusp sources.

use super::*;

/// Oriented boundary direction used to order incident curves and construct offset joins.
/// An endpoint whose coordinates live in a selected field can carry a tangent relation
/// with its source curve or an incident chord.
pub(crate) enum CurveTangent2 {
    /// Represented traversal direction. Its magnitude is arbitrary; metric
    /// constructions must request a certified unit direction explicitly.
    RepresentedDirection(
        /// Components (dx, dy) in traversal order.
        (Real, Real),
    ),
    /// Traversal tangent of an analytic parallel at an algebraic parameter.
    /// `source_direction` is the nonzero orientation relative to the
    /// parallel source's homogeneous tangent numerator.
    RetainedParallel {
        /// Parallel whose tangent is needed at the selected parameter.
        parallel: BezierParallel2,
        /// Incident boundary before this offset, used to recover the corner and its normal.
        source_parallel: BezierParallel2,
        /// Regular interval on that boundary for which the orientation was certified.
        source_range: CurveParameterRange2,
        /// Source parameter at the incident end, possibly an isolated real root.
        parameter: BezierParameter2,
        /// Original compact selected-fiber scalar, when this tangent came
        /// from a selected region fragment. Keeping its one-word authority
        /// avoids re-proving equality against the promoted global root.
        selected_source_parameter:
            Option<crate::bezier_offset::BezierAlgebraicSelectedFiberParameter2>,
        /// Sign relating the traversal to increasing source parameter after normal reversal.
        source_direction: RealSign,
    },
    /// The direction from the chord’s selected start to its selected end.
    AlgebraicChord(
        /// Chord whose endpoint order supplies the tangent sign.
        crate::BezierAlgebraicChord2,
    ),
    /// Traversal tangent obtained by turning the radius through a right angle.
    CircularPoint {
        /// Incident point on the circle, retained in its original representation.
        point: CurvePoint2,
        /// Circle relation supplying the exact center and any known tangencies.
        circle: triomphe::Arc<crate::rational_bezier::RationalQuadraticCircle2>,
        /// Select the clockwise quarter-turn of the radius when true.
        clockwise: bool,
    },
    /// Tangent retained in the selected circle chart when no Cartesian vector is available.
    SelectedCircularEndpoint {
        /// Source carrier before the concentric offset.  Smooth carrier
        /// switches can need its exact overlap map after the two offset
        /// endpoint images have moved into independent selected fields.
        source_fragment: crate::BezierAlgebraicCuspSemicircleFragment2,
        /// Selected circle fragment carrying the incident tangent.
        fragment: crate::BezierAlgebraicCuspSemicircleFragment2,
        /// Select the traversal start when true and the traversal end otherwise.
        at_start: bool,
    },
    /// Circle tangent at an endpoint with a certified relation to an incident chord.
    ChordContact {
        /// Selected circle fragment carrying the incident tangent.
        fragment: crate::BezierAlgebraicCuspSemicircleFragment2,
        /// Select the traversal start when true and the traversal end otherwise.
        at_start: bool,
        /// Directed chord used for the two tangent comparisons.
        chord: crate::BezierAlgebraicChord2,
        /// Sign of the oriented circle tangent crossed with the chord direction.
        circle_cross_chord: RealSign,
        /// Sign of their inner product when separately proved.
        circle_dot_chord: Option<RealSign>,
    },
}

impl CurveTangent2 {
    /// Rotate the radius according to traversal. Prefer the stored coordinates.
    /// For a selected point the caller may supply a contact already proved
    /// equal to it. Without either representation this route declines.
    pub(super) fn circular_direction(&self, witness: Option<&Point2>) -> Option<(Real, Real)> {
        let Self::CircularPoint {
            point,
            circle,
            clockwise,
        } = self
        else {
            return None;
        };
        let (x, y) = point.coordinates().or(witness)?.delta_from(&circle.center);
        Some(if *clockwise { (y, -x) } else { (-y, x) })
    }

    /// Return the represented circle point for a proved direction match
    /// with a retained parallel. Other pairs or missing evidence decline.
    /// Preserve refusal of the comparison for both tangent predicates.
    pub(super) fn circle_parallel_tangent_witness(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Classification<Option<Point2>> {
        match (self, other) {
            (
                Self::CircularPoint { point, circle, .. },
                Self::RetainedParallel {
                    parallel,
                    parameter,
                    ..
                },
            ) => circle.parallel_tangent_direction_witness(point, parallel, parameter, policy),
            _ => Classification::Decided(None),
        }
    }

    /// Retains a boundary's traversal direction in the same geometric chart
    /// used by offsets. No offset construction or coordinate projection is
    /// needed to compare endpoint directions in an arrangement.
    pub(crate) fn at_boundary_endpoint(
        fragment: &BezierSplitFragment2,
        at_start: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let (parallel, range, reversed) = match fragment {
            BezierSplitFragment2::Polynomial(_) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }

            BezierSplitFragment2::AlgebraicChord(chord) => {
                return Ok(Classification::Decided(Self::AlgebraicChord(chord.clone())));
            }
            BezierSplitFragment2::AlgebraicCuspSemicircle(circle) => {
                return Ok(
                    match selected_circle_endpoint_tangent(circle, circle, at_start, policy)? {
                        Classification::Decided(Some(tangent)) => Classification::Decided(tangent),
                        Classification::Decided(None) => {
                            Classification::Uncertain(UncertaintyReason::Unsupported)
                        }
                        Classification::Uncertain(reason) => Classification::Uncertain(reason),
                    },
                );
            }
            BezierSplitFragment2::Materialized { curve, .. } => {
                // A polynomial Bezier's endpoint derivative is n times its
                // first or last control difference; no power basis is needed.
                let polynomial_endpoint = |controls: &[&Point2]| {
                    let degree = Real::from(controls.len() as i64 - 1);
                    let (from, to) = if at_start {
                        (controls[0], controls[1])
                    } else {
                        (controls[controls.len() - 2], controls[controls.len() - 1])
                    };
                    crate::CurveDerivative2::new(
                        (to.x() - from.x()) * &degree,
                        (to.y() - from.y()) * &degree,
                    )
                };
                let derivative = match curve {
                    BezierSubcurve2::Quadratic(curve) => {
                        polynomial_endpoint(&curve.control_points())
                    }
                    BezierSubcurve2::Cubic(curve) => polynomial_endpoint(&curve.control_points()),
                    BezierSubcurve2::RationalQuadratic(_) | BezierSubcurve2::Rational(_) => {
                        let curve = RationalBezier2::try_from_subcurve(curve)?;
                        let parameter = if at_start { Real::zero() } else { Real::one() };
                        decided!(curve.derivative_at_classified(&parameter, policy), Ok)
                    }
                };
                if derivative.zero_status() != hyperreal::ZeroKnowledge::NonZero
                    && ![derivative.dx(), derivative.dy()]
                        .into_iter()
                        .any(|component| is_zero(component, policy) == Some(false))
                {
                    // Stationary endpoints require a one-sided higher-order
                    // direction. A zero derivative cannot order face branches.
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                return Ok(Classification::Decided(Self::RepresentedDirection((
                    derivative.dx().clone(),
                    derivative.dy().clone(),
                ))));
            }
            BezierSplitFragment2::RetainedBezier {
                source_curve,
                start,
                end,
                reversed,
                ..
            } => (
                RationalBezier2::try_from_subcurve(source_curve)?.parallel_left(Real::zero())?,
                CurveParameterRange2::from_bezier_range(BezierParameterRange2::new_validated(
                    start.clone(),
                    end.clone(),
                )),
                *reversed,
            ),
            BezierSplitFragment2::AnalyticParallel(fragment) => (
                fragment.parallel().clone(),
                CurveParameterRange2::from_bezier_range(fragment.range().clone()),
                fragment.is_reversed(),
            ),
            BezierSplitFragment2::SelectedFiber(fragment) => (
                fragment.parallel_carrier()?,
                fragment.range().clone(),
                fragment.is_reversed(),
            ),
        };
        let range = if matches!(fragment, BezierSplitFragment2::SelectedFiber(_)) {
            let analysis = decided!(
                parallel.singularity_analysis_with_policy(&range, policy)?,
                Ok
            );
            let mut ranges = decided!(analysis.regular_subranges(policy)?, Ok);
            if at_start != reversed {
                ranges.remove(0)
            } else {
                ranges
                    .pop()
                    .expect("a regular partition retains the source range")
            }
        } else {
            range
        };
        let scale = match retained_parallel_range_scale_sign(&parallel, &range, policy)? {
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Decided(scale) => scale,
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let parameter = if at_start != reversed {
            range.start()
        } else {
            range.end()
        };
        exact_parallel_region_endpoint_tangent(
            &parallel, &parallel, &range, parameter, scale, reversed, policy,
        )
    }

    /// Orders outgoing directions around an incoming traversal with its filled
    /// face on the left. Equal directions retain their higher-order ambiguity.
    /// A resource refusal on either ray takes precedence over a geometric
    /// decline on the other. Otherwise preserve the first unresolved reason.
    pub(crate) fn compare_filled_left_turn(
        &self,
        first: &Self,
        second: &Self,
        policy: &CurveContext,
    ) -> Classification<std::cmp::Ordering> {
        let half = |candidate| match curve_tangent_cross_sign(self, candidate, policy) {
            Classification::Decided(RealSign::Positive) => Classification::Decided((0_u8, false)),
            Classification::Decided(RealSign::Negative) => Classification::Decided((1, false)),
            Classification::Decided(RealSign::Zero) => {
                curve_tangents_are_opposite(self, candidate, policy)
                    .map(|opposite| (u8::from(opposite), true))
            }
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        };
        // Evaluate in traversal order. A geometric decline on the first ray
        // cannot hide a work or storage refusal on the second.
        let first_result = half(first);
        let second_result = half(second);
        decided!(crate::policy::decided_after_work(()));
        if let Classification::Uncertain(reason) = second_result
            && reason.is_resource_failure()
            && !first_result.is_resource_failure()
        {
            return Classification::Uncertain(reason);
        }
        let (first_half, first_collinear) = decided!(first_result);
        let (second_half, second_collinear) = decided!(second_result);
        if first_half != second_half {
            return Classification::Decided(first_half.cmp(&second_half));
        }
        // In either half, a ray parallel to the reference is the last in
        // clockwise order. Reuse that certified relation instead of joining
        // the two candidate fields to rediscover their determinant sign.
        // Two such rays in the same half have the same direction.
        if first_collinear || second_collinear {
            return Classification::Decided(first_collinear.cmp(&second_collinear));
        }
        crate::policy::classification_after_work(
            curve_tangent_cross_sign(first, second, policy).map(|sign| match sign {
                RealSign::Positive => std::cmp::Ordering::Greater,
                RealSign::Negative => std::cmp::Ordering::Less,
                RealSign::Zero => std::cmp::Ordering::Equal,
            }),
        )
    }
}

/// Identify tangent variants whose selected circular endpoint can accept a bevel transversality witness.
pub(super) fn exact_offset_tangent_is_selected_circle(tangent: &CurveTangent2) -> bool {
    matches!(
        tangent,
        CurveTangent2::SelectedCircularEndpoint { .. } | CurveTangent2::ChordContact { .. }
    )
}

/// Certifies one monotone bevel coordinate directly from incident tangent
/// component signs. Unit normalization preserves each component sign; when
/// the two signs differ, the corresponding normal-component difference has a
/// strict sign independent of either speed magnitude. The caller has
/// already checked the tangent policies for the turn. Lack of a chart
/// permits a general line proof, but resource refusal blocks the join.
pub(super) fn exact_offset_bevel_parameter_axis(
    previous: &CurveTangent2,
    next: &CurveTangent2,
    turn_sign: RealSign,
    distance_sign: RealSign,
    policy: &CurveContext,
) -> Classification<Option<(crate::Axis2, bool)>> {
    decided!(crate::policy::poll_work());
    let (CurveTangent2::AlgebraicChord(previous), CurveTangent2::AlgebraicChord(next)) =
        (previous, next)
    else {
        return Classification::Decided(None);
    };
    let component_difference = |first, second| match (first, second) {
        (RealSign::Negative, RealSign::Zero | RealSign::Positive)
        | (RealSign::Zero, RealSign::Positive) => Some(RealSign::Positive),
        (RealSign::Positive, RealSign::Zero | RealSign::Negative)
        | (RealSign::Zero, RealSign::Negative) => Some(RealSign::Negative),
        _ => None,
    };
    let mut resolved_signs = [(None, None); 2];
    for (axis_index, tangent_axis) in [crate::Axis2::X, crate::Axis2::Y].into_iter().enumerate() {
        let (previous_certified, next_certified) = (
            previous.certified_tangent_axis_sign(tangent_axis),
            next.certified_tangent_axis_sign(tangent_axis),
        );
        let component_sign =
            |chord: &crate::BezierAlgebraicChord2, certified: Option<RealSign>| match certified {
                Some(sign) => Classification::Decided(Some(sign)),
                None => crate::policy::optional_coordinate_proof(
                    chord.tangent_axis_sign(tangent_axis, policy),
                ),
            };
        let (Some(previous_sign), Some(next_sign)) = (
            decided!(component_sign(previous, previous_certified)),
            decided!(component_sign(next, next_certified)),
        ) else {
            continue;
        };
        resolved_signs[axis_index] = (Some(previous_sign), Some(next_sign));
        let difference = component_difference(previous_sign, next_sign);
        let Some(difference) = difference else {
            continue;
        };
        let (axis, normal_difference) = match tangent_axis {
            // N_y = T_x / |T|.
            crate::Axis2::X => (crate::Axis2::Y, difference),
            // N_x = -T_y / |T|.
            crate::Axis2::Y => (crate::Axis2::X, exact_sign_reverse(difference)),
        };
        let sign = exact_sign_product(distance_sign, normal_difference);
        if sign == RealSign::Zero {
            return Classification::Decided(None);
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "curve-region-exact-offset-bevel-axis",
            "separated-tangent-components",
        );
        return Classification::Decided(Some((axis, sign == RealSign::Positive)));
    }
    let [
        (Some(previous_x), Some(next_x)),
        (Some(previous_y), Some(next_y)),
    ] = resolved_signs
    else {
        return Classification::Decided(None);
    };
    if previous_x == next_x
        && previous_y == next_y
        && previous_x != RealSign::Zero
        && previous_y != RealSign::Zero
        && turn_sign != RealSign::Zero
    {
        // Both unit tangents lie in one open quadrant. That quadrant is
        // narrower than pi, so the cross sign fixes their angular order and
        // component monotonicity without comparing either normalized
        // magnitude: d(T_x)/d(theta)=-T_y.
        let difference_x = exact_sign_product(turn_sign, exact_sign_reverse(previous_y));
        let sign = exact_sign_product(distance_sign, difference_x);
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "curve-region-exact-offset-bevel-axis",
            "same-quadrant-turn",
        );
        return Classification::Decided(Some((crate::Axis2::Y, sign == RealSign::Positive)));
    }
    Classification::Decided(None)
}

/// Store the exact chord as a boundary piece, preserving both endpoint constructions.
pub(super) fn retained_chord_fragment(chord: crate::BezierAlgebraicChord2) -> BezierSplitFragment2 {
    BezierSplitFragment2::AlgebraicChord(chord)
}

/// Append a directed connector between distinct offset ends. Coincident ends need no piece.
/// Represented endpoints give a native line. Selected endpoints carry the available
/// axis, distinctness and circle-contact evidence into an algebraic chord.
/// A certified separation skips equality but still consumes both endpoint
/// selections. A refused selection or exhausted work scope appends nothing.
pub(super) fn append_exact_algebraic_line_join(
    fragments: &mut Vec<BezierSplitFragment2>,
    from: &crate::CurvePoint2,
    to: &crate::CurvePoint2,
    certified_direction: Option<BezierAlgebraicChordAxisDirection2>,
    certified_parameter_axis: Option<(crate::Axis2, bool)>,
    certified_distinct: bool,
    certified_circle_transverse_endpoints: [bool; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let endpoint_equality = if certified_direction.is_some()
        || certified_parameter_axis.is_some()
        || certified_distinct
    {
        // The certificate replaces the equality predicate, including
        // its usual endpoint checks. Replay the two images explicitly.
        decided!(from.validate_image(policy)?, Ok);
        decided!(to.validate_image(policy)?, Ok);
        Classification::Decided(false)
    } else {
        from.same_point(to, policy)
    };
    match crate::policy::classification_after_work(endpoint_equality) {
        Classification::Decided(true) => Ok(Classification::Decided(())),
        Classification::Decided(false) => {
            if let (Some(from), Some(to)) = (from.coordinates(), to.coordinates()) {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "curve-region-exact-line-join",
                    "represented-endpoints",
                );
                let line = LineSeg2::try_new(from.clone(), to.clone())?;
                decided!(crate::policy::decided_after_work(()), Ok);
                let curve = QuadraticBezier2::from_line_segment(line)?;
                return Ok(storage::push(
                    fragments,
                    materialized_offset_fragment(BezierSubcurve2::Quadratic(curve)),
                ));
            }
            let chord = if let Some(direction) = certified_direction {
                crate::BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
                    from.clone(),
                    to.clone(),
                    direction,
                    policy,
                )?
            } else if let Some((axis, coordinate_increases)) = certified_parameter_axis {
                crate::BezierAlgebraicChord2::from_certified_monotone_axis_endpoints(
                    from.clone(),
                    to.clone(),
                    axis,
                    coordinate_increases,
                    policy,
                )?
            } else {
                let chord = if certified_distinct {
                    crate::BezierAlgebraicChord2::try_new_from_certified_distinct_endpoints(
                        from.clone(),
                        to.clone(),
                        policy,
                    )?
                } else {
                    crate::BezierAlgebraicChord2::try_new(from.clone(), to.clone(), policy)?
                };
                decided!(chord, Ok)
            };
            let chord = chord.with_certified_circle_transverse_endpoints(
                certified_circle_transverse_endpoints,
            )?;
            decided!(crate::policy::decided_after_work(()), Ok);
            Ok(storage::push(fragments, retained_chord_fragment(chord)))
        }
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
    }
}

/// Differentiate at a represented parameter and apply traversal reversal. An isolated root
/// keeps its point and oriented circle so later predicates can use the radial relation.
pub(super) fn exact_circular_algebraic_endpoint_tangent(
    curve: &RationalBezier2,
    parameter: &BezierParameter2,
    point: &CurvePoint2,
    circle: &triomphe::Arc<crate::rational_bezier::RationalQuadraticCircle2>,
    clockwise: bool,
    reversed: bool,
    policy: &CurveContext,
) -> Classification<Option<CurveTangent2>> {
    match parameter {
        BezierParameter2::Exact(parameter) => curve
            .derivative_at_classified(parameter, policy)
            .map(|derivative| {
                let tangent = (derivative.dx().clone(), derivative.dy().clone());
                Some(CurveTangent2::RepresentedDirection(if reversed {
                    (-tangent.0, -tangent.1)
                } else {
                    tangent
                }))
            }),
        BezierParameter2::Algebraic(_) => {
            Classification::Decided(Some(CurveTangent2::CircularPoint {
                point: point.clone(),
                circle: triomphe::Arc::clone(circle),
                clockwise: clockwise != reversed,
            }))
        }
    }
}

/// Offset an interval with retained Bézier parameters. A recognized rational quadratic
/// circle transports the endpoints to its concentric image, including collapse to its
/// center. Other sources use the signed parallel on the same interval
/// and traversal. A work or storage refusal during recognition stops
/// both paths. Only publish a complete fragment and span list.
pub(super) fn exact_offset_spans_from_algebraic_endpoint_images(
    reversed: bool,
    start: &BezierParameter2,
    end: &BezierParameter2,
    source: &BezierSubcurve2,
    distance: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<ExactOffsetSpan2>>> {
    decided!(crate::policy::poll_work(), Ok);
    let general_offset = || {
        let parallel = retained_subcurve_parallel(source, Real::zero())?;
        let fragment = crate::BezierParallelFragment2::from_certified_range(
            parallel,
            BezierParameterRange2::new_validated(start.clone(), end.clone()),
            reversed,
        );
        exact_offset_spans_from_retained_parallel_fragment(
            RetainedParallelOffsetFragmentRef2::Analytic(&fragment),
            distance,
            policy,
        )
    };
    let BezierSubcurve2::RationalQuadratic(source_curve) = source else {
        return general_offset();
    };
    // Circular recognition selects a smaller native carrier, so it must be a
    // STRICT certificate.  An unresolved or noncircular conic simply rejoins
    // the complete analytic-parallel path below.
    let Some(source_arc) = decided!(
        crate::policy::optional_specialization(crate::arc_bezier::rational_quadratic_circular_arc(
            source_curve,
            &CurveContext::STRICT
        )?),
        Ok
    ) else {
        return general_offset();
    };
    let source_subcurve = BezierSubcurve2::RationalQuadratic(source_curve.clone());
    let source_rational = RationalBezier2::try_from_subcurve(&source_subcurve)?;
    let (traversal_start, traversal_end) = if reversed { (end, start) } else { (start, end) };
    let source_end = decided!(
        crate::rational_bezier_general::exact_contact_point_evidence(
            &source_rational,
            traversal_end,
            policy,
        )?,
        Ok
    );
    let carrier_distance = if reversed {
        -distance
    } else {
        distance.clone()
    };
    let radial_scale = source_arc.left_offset_radius_scale(&carrier_distance)?;
    let publish = |span| crate::policy::classify_with_work(|| crate::storage::singleton(span));
    match real_sign(&radial_scale, policy) {
        Some(RealSign::Zero) => {
            let center = CurvePoint2::from(source_arc.center().clone());
            return Ok(publish(ExactOffsetSpan2 {
                fragments: Vec::new(),
                source_end,
                offset_start: center.clone(),
                offset_end: center,
                start_tangent: None,
                end_tangent: None,
            }));
        }
        Some(RealSign::Positive | RealSign::Negative) => {}
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
    let scale_point = |point: &Point2| {
        let (x, y) = point.delta_from(source_arc.center());
        source_arc
            .center()
            .translated(&x * &radial_scale, &y * &radial_scale)
    };
    let offset_circle = crate::arc_bezier::concentric_image(&source_arc, &radial_scale)?;
    let implicit = offset_circle.implicit_coefficients()?;
    let offset_curve =
        crate::RationalQuadraticBezier2::try_new_with_common_weight_sign_and_implicit_conic(
            scale_point(source_curve.start()),
            scale_point(source_curve.control()),
            scale_point(source_curve.end()),
            source_curve.start_weight().clone(),
            source_curve.control_weight().clone(),
            source_curve.end_weight().clone(),
            source_curve.common_nonzero_weight_sign(policy),
            Some(implicit),
            Some(offset_circle.clone()),
        )?;
    let offset_subcurve = BezierSubcurve2::RationalQuadratic(offset_curve);
    let endpoint_image = |parameter: &BezierParameter2| -> CurveResult<_> {
        match parameter {
            BezierParameter2::Exact(_) => Ok(Classification::Decided(None)),
            BezierParameter2::Algebraic(parameter) => {
                BezierAlgebraicEndpointImage2::from_source_curve(
                    &offset_subcurve,
                    parameter,
                    policy,
                )
                .map(|image| image.map(Some))
            }
        }
    };
    let start_image = decided!(endpoint_image(start)?, Ok);
    let end_image = decided!(endpoint_image(end)?, Ok);
    let offset_rational = RationalBezier2::try_from_subcurve(&offset_subcurve)?;
    let offset_start = decided!(
        crate::rational_bezier_general::exact_contact_point_evidence(
            &offset_rational,
            traversal_start,
            policy,
        )?,
        Ok
    );
    let offset_end = decided!(
        crate::rational_bezier_general::exact_contact_point_evidence(
            &offset_rational,
            traversal_end,
            policy,
        )?,
        Ok
    );
    let start_tangent = decided!(
        exact_circular_algebraic_endpoint_tangent(
            &offset_rational,
            traversal_start,
            &offset_start,
            &offset_circle,
            source_arc.is_clockwise(),
            reversed,
            policy,
        ),
        Ok
    );
    let end_tangent = decided!(
        exact_circular_algebraic_endpoint_tangent(
            &offset_rational,
            traversal_end,
            &offset_end,
            &offset_circle,
            source_arc.is_clockwise(),
            reversed,
            policy,
        ),
        Ok
    );
    Ok(publish(ExactOffsetSpan2 {
        fragments: decided!(
            crate::storage::singleton(BezierSplitFragment2::RetainedBezier {
                reversed,
                start: start.clone(),
                end: end.clone(),
                source_curve: offset_subcurve,
                start_image,
                end_image,
            }),
            Ok
        ),
        source_end,
        offset_start,
        offset_end,
        start_tangent,
        end_tangent,
    }))
}

/// Prove a common offset point and codirected traversal before joining
/// adjacent branches. An ordinary geometric miss or an unavailable proof
/// leaves them separate. A refused comparison blocks the entire offset,
/// including when the caller permits a qualified terminal.
pub(super) fn offset_continues_smoothly(
    end: &CurvePoint2,
    start: &CurvePoint2,
    tangents: Option<(&CurveTangent2, &CurveTangent2)>,
    policy: &CurveContext,
) -> Classification<bool> {
    use crate::policy::{decided_after_work, optional_predicate};

    decided!(decided_after_work(()));
    policy.strict_predicate_pass(|| {
        if decided!(optional_predicate(end.same_point(start, policy))) != Some(true) {
            return Classification::Decided(false);
        }
        let Some((first, second)) = tangents else {
            return Classification::Decided(false);
        };
        if decided!(optional_predicate(curve_tangent_cross_sign(
            first, second, policy
        ))) != Some(RealSign::Zero)
        {
            return Classification::Decided(false);
        }
        optional_predicate(curve_tangents_are_opposite(first, second, policy))
            .map(|opposite| opposite == Some(false))
    })
}

/// Partition the unit chart at stationary source parameters and offset cusps. Keep
/// one-sided point and tangent evidence for each regular branch. Coalesce adjacent
/// spans only when their offset endpoints coincide and their tangents agree in direction.
/// A reversal at zero distance still separates the branches. Refused work
/// or storage for the partition, comparisons or merged fragments blocks
/// publication of every span in the run.
pub(super) fn exact_offset_spans_from_source_singular_parallel(
    curve: &BezierSubcurve2,
    parallel: &BezierParallel2,
    analysis: &crate::BezierParallelSingularityAnalysis2,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<ExactOffsetSpan2>>> {
    use crate::policy::decided_after_work;
    use crate::storage::{push, reserve, workspace};

    decided!(decided_after_work(()), Ok);
    let zero = BezierParameter2::Exact(Real::zero());
    let one = BezierParameter2::Exact(Real::one());
    let mut source_boundaries = decided!(workspace(analysis.source_singularities().len() + 2), Ok);
    source_boundaries.push((zero.clone(), false));
    for singularity in analysis.source_singularities() {
        let after_zero = decided!(
            singularity.cmp_by_refinement_with_policy(&zero, policy)?,
            Ok
        );
        let before_one = decided!(singularity.cmp_by_refinement_with_policy(&one, policy)?, Ok);
        match (after_zero, before_one) {
            (std::cmp::Ordering::Equal, _) => source_boundaries[0].1 = true,
            (_, std::cmp::Ordering::Equal) => {}
            (std::cmp::Ordering::Greater, std::cmp::Ordering::Less) => {
                if let Some((previous, _)) = source_boundaries.last() {
                    match singularity.cmp_by_refinement_with_policy(previous, policy)? {
                        Classification::Decided(std::cmp::Ordering::Greater) => {}
                        Classification::Decided(std::cmp::Ordering::Equal) => continue,
                        Classification::Decided(std::cmp::Ordering::Less) => {
                            return Err(CurveError::Topology(
                                "source singularities were not ordered".into(),
                            ));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                source_boundaries.push((singularity.clone(), true));
            }
            _ => {
                return Err(CurveError::Topology(
                    "source singularity escaped the unit parameter domain".into(),
                ));
            }
        }
    }
    let mut end_is_singular = false;
    for singularity in analysis.source_singularities() {
        if decided!(singularity.cmp_by_refinement_with_policy(&one, policy)?, Ok).is_eq() {
            end_is_singular = true;
            break;
        }
    }
    source_boundaries.push((one, end_is_singular));

    let source_rational = RationalBezier2::try_from_subcurve(curve)?;
    let mut spans = decided!(workspace(source_boundaries.len() - 1), Ok);
    for branch in source_boundaries.windows(2) {
        decided!(decided_after_work(()), Ok);
        let source_range =
            BezierParameterRange2::new_validated(branch[0].0.clone(), branch[1].0.clone());
        let mut boundaries = decided!(workspace(2), Ok);
        boundaries.push(branch[0].clone());
        for cusp in analysis.parallel_cusps() {
            let after_start =
                match cusp.cmp_by_refinement_with_policy(source_range.start(), policy)? {
                    Classification::Decided(order) => order.is_gt(),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
            let before_end = match cusp.cmp_by_refinement_with_policy(source_range.end(), policy)? {
                Classification::Decided(order) => order.is_lt(),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            if after_start && before_end {
                decided!(push(&mut boundaries, (cusp.clone(), false)), Ok);
            }
        }
        decided!(push(&mut boundaries, branch[1].clone()), Ok);
        // Only the two incident ranges determine the endpoint directions.
        let scale_at = |i: usize| -> CurveResult<Classification<RealSign>> {
            let range = BezierParameterRange2::new_validated(
                boundaries[i].0.clone(),
                boundaries[i + 1].0.clone(),
            );
            Ok(
                match parallel.regular_fragment_derivative_scale_sign(&range, policy)? {
                    Classification::Decided(RealSign::Zero) => {
                        Classification::Uncertain(UncertaintyReason::Boundary)
                    }
                    result => result,
                },
            )
        };
        let start_scale = decided!(scale_at(0)?, Ok);
        let end_scale = decided!(scale_at(boundaries.len() - 2)?, Ok);

        let endpoint = |parameter: &BezierParameter2,
                        singular: bool,
                        scale: RealSign|
         -> CurveResult<Classification<(CurvePoint2, CurveTangent2)>> {
            if singular {
                return parallel
                    .regular_source_point_and_tangent_support(
                        parallel,
                        &parameter.clone().into(),
                        &CurveParameterRange2::from_bezier_range(source_range.clone()),
                        scale,
                        policy,
                    )
                    .map(|frame| {
                        frame
                            .map(|(point, tangent)| (point, CurveTangent2::AlgebraicChord(tangent)))
                    });
            }
            let point = decided!(
                exact_parallel_point_evidence(parallel, parameter, policy)?,
                Ok
            );
            let Some(parameter) = parameter.scalar() else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            let tangent = match parallel.derivative_at_with_policy(parameter, policy)? {
                Classification::Decided(derivative) => CurveTangent2::RepresentedDirection((
                    derivative.dx().clone(),
                    derivative.dy().clone(),
                )),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            Ok(Classification::Decided((point, tangent)))
        };
        let (offset_start, start_tangent) = decided!(
            endpoint(source_range.start(), branch[0].1, start_scale)?,
            Ok
        );
        let (offset_end, end_tangent) =
            decided!(endpoint(source_range.end(), branch[1].1, end_scale)?, Ok);

        let mut endpoint_points = decided!(workspace(boundaries.len()), Ok);
        for (index, (parameter, singular)) in boundaries.iter().enumerate() {
            if index == 0 {
                endpoint_points.push(offset_start.clone());
            } else if index + 1 == boundaries.len() {
                endpoint_points.push(offset_end.clone());
            } else if *singular {
                return Err(CurveError::Topology(
                    "a source singularity remained inside one regular branch".into(),
                ));
            } else {
                match exact_parallel_point_evidence(parallel, parameter, policy)? {
                    Classification::Decided(point) => endpoint_points.push(point),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        }
        let mut fragments = decided!(workspace(boundaries.len() - 1), Ok);
        fragments.extend(boundaries.windows(2).zip(endpoint_points.windows(2)).map(
            |(parameters, points)| {
                if parameters[0].1 || parameters[1].1 {
                    BezierSplitFragment2::SelectedFiber(
                        crate::bezier_split::BezierSelectedFiberFragment2::new(
                            BezierSelectedFiberSource2::AnalyticParallel(parallel.clone()),
                            CurveParameterRange2::new_validated(
                                CurveParameter2::from(parameters[0].0.clone()),
                                CurveParameter2::from(parameters[1].0.clone()),
                            ),
                            points[0].clone(),
                            points[1].clone(),
                        ),
                    )
                } else {
                    BezierSplitFragment2::AnalyticParallel(
                        crate::BezierParallelFragment2::from_certified_range(
                            parallel.clone(),
                            BezierParameterRange2::new_validated(
                                parameters[0].0.clone(),
                                parameters[1].0.clone(),
                            ),
                            false,
                        ),
                    )
                }
            },
        ));
        let source_end = decided!(
            crate::rational_bezier_general::exact_contact_point_evidence(
                &source_rational,
                source_range.end(),
                policy,
            )?,
            Ok
        );
        spans.push(ExactOffsetSpan2 {
            fragments,
            source_end,
            offset_start,
            offset_end,
            start_tangent: Some(start_tangent),
            end_tangent: Some(end_tangent),
        });
    }
    // A stationary source parameter is not necessarily a geometric corner.
    // When both one-sided constructions prove the same offset endpoint and
    // codirected tangent, the common hodograph factor has preserved the normal
    // sheet. Keep the exact split fragments, but collapse their bookkeeping
    // into one span so stroke/offset composition does not Boolean two pieces of
    // one smooth band. Odd-multiplicity reversals have distinct nonzero-offset
    // endpoints (and opposite tangents at zero distance), so remain separate.
    let mut merged = decided!(workspace::<ExactOffsetSpan2>(spans.len()), Ok);
    for span in spans {
        if let Some(previous) = merged.last_mut()
            && decided!(
                offset_continues_smoothly(
                    &previous.offset_end,
                    &span.offset_start,
                    previous
                        .end_tangent
                        .as_ref()
                        .zip(span.start_tangent.as_ref()),
                    policy,
                ),
                Ok
            )
        {
            let fragments = &mut previous.fragments;
            decided!(
                reserve(span.fragments.len(), |count| fragments.try_reserve(count)),
                Ok
            );
            fragments.extend(span.fragments);
            previous.source_end = span.source_end;
            previous.offset_end = span.offset_end;
            previous.end_tangent = span.end_tangent;
        } else {
            merged.push(span);
        }
    }
    Ok(decided_after_work(merged))
}

/// Offset a complete Bézier chart to its traversal left. A line image requires a
/// traversal certificate before one directed line can supply its normal everywhere.
/// A directed circle has a concentric image. Other charts retain analytic parallels,
/// partitioned at source singularities and offset cusps as required.
/// A regular chart without interior cusps can instead supply a certified
/// rational offset. Geometric declines leave the analytic carrier available.
/// Work and storage refusals block the run before either form is published.
pub(super) fn exact_offset_spans_from_materialized_curve(
    curve: &BezierSubcurve2,
    distance: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<ExactOffsetSpan2>>> {
    use crate::policy::{decided_after_work, optional_specialization};
    use crate::storage::{singleton, workspace};

    decided!(decided_after_work(()), Ok);
    match materialized_native_subcurve_segment(curve, policy)? {
        Classification::Decided(Segment2::Line(line)) => {
            match native_fragments::line_chart_has_consistent_traversal(curve, policy)? {
                Classification::Decided(true) => {
                    let offset = Segment2::Line(line.offset_left(distance.clone())?);
                    let span = decided!(
                        exact_offset_span_from_native_segment(curve, &offset, policy)?,
                        Ok
                    );
                    return Ok(singleton(span));
                }
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Decided(false) | Classification::Uncertain(_) => {}
            }
        }
        Classification::Decided(Segment2::Arc(arc)) => {
            match crate::policy::classification_after_work(exact_offset_span_from_native_arc(
                curve, &arc, distance, policy,
            )?) {
                Classification::Decided(span) => return Ok(singleton(span)),
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(_) => {}
            }
        }
        Classification::Uncertain(reason) if reason.is_resource_failure() => {
            return Ok(Classification::Uncertain(reason));
        }
        Classification::Uncertain(_) => {}
    }

    let source = match curve {
        BezierSubcurve2::Quadratic(curve) => BezierParallelSource2::Quadratic(curve.clone()),
        BezierSubcurve2::Cubic(curve) => BezierParallelSource2::Cubic(curve.clone()),
        BezierSubcurve2::RationalQuadratic(curve) => {
            BezierParallelSource2::Rational(crate::RationalBezier2::try_from(curve)?)
        }
        BezierSubcurve2::Rational(curve) => BezierParallelSource2::Rational(curve.clone()),
    };
    let parallel = BezierParallel2::from_source(source, distance.clone())?;
    let analysis = decided!(
        parallel.singularity_analysis_with_policy(&CurveParameterRange2::unit(), policy)?,
        Ok
    );
    if !analysis.source_is_regular() {
        return exact_offset_spans_from_source_singular_parallel(
            curve, &parallel, &analysis, policy,
        );
    }

    let mut boundaries = decided!(workspace(analysis.parallel_cusps().len() + 2), Ok);
    boundaries.push(BezierParameter2::Exact(Real::zero()));
    let zero = BezierParameter2::Exact(Real::zero());
    let one = BezierParameter2::Exact(Real::one());
    for cusp in analysis.parallel_cusps() {
        let after_zero = decided!(cusp.cmp_by_refinement_with_policy(&zero, policy)?, Ok);
        let before_one = decided!(cusp.cmp_by_refinement_with_policy(&one, policy)?, Ok);
        if after_zero == std::cmp::Ordering::Greater && before_one == std::cmp::Ordering::Less {
            let order = cusp.cmp_by_refinement_with_policy(
                boundaries
                    .last()
                    .expect("parallel split inventory begins at zero"),
                policy,
            )?;
            match order {
                Classification::Decided(std::cmp::Ordering::Greater) => {
                    boundaries.push(cusp.clone());
                }
                Classification::Decided(std::cmp::Ordering::Equal) => {}
                Classification::Decided(std::cmp::Ordering::Less) => {
                    return Err(CurveError::Topology(
                        "parallel cusp isolators are not ordered".into(),
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
    }
    boundaries.push(one);

    let fragments = if boundaries.len() == 2
        && let Some(offset) = decided!(
            optional_specialization(
                parallel.exact_pythagorean_hodograph_offset_with_policy(policy)?
            ),
            Ok
        ) {
        let curve = BezierSubcurve2::Rational(offset.curve().clone());
        decided!(singleton(materialized_offset_fragment(curve)), Ok)
    } else {
        decided!(exact_parallel_fragments(&parallel, &boundaries, false), Ok)
    };
    let offset_start = decided!(parallel.point_at_with_policy(&Real::zero(), policy)?, Ok);
    let offset_end = decided!(parallel.point_at_with_policy(&Real::one(), policy)?, Ok);
    let start_tangent = match parallel.derivative_at_with_policy(&Real::zero(), policy)? {
        Classification::Decided(derivative) => (derivative.dx().clone(), derivative.dy().clone()),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let end_tangent = match parallel.derivative_at_with_policy(&Real::one(), policy)? {
        Classification::Decided(derivative) => (derivative.dx().clone(), derivative.dy().clone()),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    decided!(decided_after_work(()), Ok);
    Ok(singleton(ExactOffsetSpan2 {
        fragments,
        source_end: curve.end().clone().into(),
        offset_start: offset_start.into(),
        offset_end: offset_end.into(),
        start_tangent: Some(CurveTangent2::RepresentedDirection(start_tangent)),
        end_tangent: Some(CurveTangent2::RepresentedDirection(end_tangent)),
    }))
}

/// Scale each radius about the exact center using the signed left offset. Zero scale
/// produces a span at the center with no boundary pieces or endpoint tangents.
pub(super) fn exact_offset_span_from_native_arc(
    source: &BezierSubcurve2,
    arc: &CircularArc2,
    distance: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<ExactOffsetSpan2>> {
    let radius_scale = arc.left_offset_radius_scale(distance)?;
    match real_sign(&radius_scale, policy) {
        Some(RealSign::Zero) => {
            let center = CurvePoint2::from(arc.center().clone());
            Ok(Classification::Decided(ExactOffsetSpan2 {
                fragments: Vec::new(),
                source_end: source.end().clone().into(),
                offset_start: center.clone(),
                offset_end: center,
                start_tangent: None,
                end_tangent: None,
            }))
        }
        Some(RealSign::Positive | RealSign::Negative) => {
            let scale_point = |point: &Point2| {
                let (delta_x, delta_y) = point.delta_from(arc.center());
                arc.center()
                    .translated(&delta_x * &radius_scale, &delta_y * &radius_scale)
            };
            let offset = CircularArc2::try_from_center_with_bulge(
                scale_point(arc.start()),
                scale_point(arc.end()),
                arc.center().clone(),
                arc.is_clockwise(),
                arc.bulge(),
            )?
            .with_retained_circular_conic(Some(crate::arc_bezier::concentric_image(
                arc,
                &radius_scale,
            )?));
            exact_offset_span_from_native_segment(source, &Segment2::Arc(offset), policy)
        }
        None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
}

/// Offset a directed chord on its left. Represented endpoints use the native line.
/// Selected endpoints share the displacement construction and retain the chord direction.
/// Both paths require permission to reuse the source traversal. A native
/// line carries no chord policy of its own, so the operation records it here.
/// A refused fragment slot or cancellation withholds the complete span.
pub(super) fn exact_offset_span_from_algebraic_chord(
    chord: &crate::BezierAlgebraicChord2,
    distance: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<ExactOffsetSpan2>> {
    chord.validate_policy(policy)?;
    decided!(chord.consume_policy(policy), Ok);
    if let (Some(start), Some(end)) = (chord.start().coordinates(), chord.end().coordinates()) {
        // A normalized boundary can retain an ordinary represented line as a
        // chord. Keep its native offset, measurement, and output capabilities;
        // no selected coordinate or root is materialized by this branch.
        let line = LineSeg2::try_new(start.clone(), end.clone())?;
        let offset = Segment2::Line(line.offset_left(distance.clone())?);
        let source = BezierSubcurve2::Quadratic(QuadraticBezier2::from_line_segment(line)?);
        let span = exact_offset_span_from_native_segment(&source, &offset, policy)?;
        return Ok(crate::policy::classification_after_work(span));
    }
    // Selected endpoints keep the common normal-displacement authority;
    // expanding them into unrelated coordinate expressions loses that proof.
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "curve-region-exact-offset-span",
        "retained-oblique-algebraic-chord",
    );
    let offset_chord = chord.parallel_left_retained(distance.clone(), policy)?;
    let offset_start = offset_chord.start().clone();
    let offset_end = offset_chord.end().clone();
    Ok(crate::policy::decided_after_work(ExactOffsetSpan2 {
        fragments: decided!(
            storage::singleton(retained_chord_fragment(offset_chord)),
            Ok
        ),
        source_end: chord.end().clone(),
        offset_start,
        offset_end,
        start_tangent: Some(CurveTangent2::AlgebraicChord(chord.clone())),
        end_tangent: Some(CurveTangent2::AlgebraicChord(chord.clone())),
    }))
}

/// Resolve one traversal endpoint in its selected circle chart. An absent point
/// witness is reported as unsupported and predicate uncertainty keeps its reason.
pub(super) fn exact_algebraic_cusp_semicircle_endpoint(
    fragment: &crate::BezierAlgebraicCuspSemicircleFragment2,
    at_start: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<CurvePoint2>> {
    match fragment.endpoint_point_evidence(at_start, policy)? {
        Classification::Decided(Some(point)) => Ok(Classification::Decided(point)),
        Classification::Decided(None) => {
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        }
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
    }
}

/// Recover a concentric endpoint through a cardinal translation, a shared radial
/// construction or evaluation in the offset chart, in that order.
pub(super) fn exact_offset_algebraic_cusp_semicircle_endpoint(
    source: &crate::BezierAlgebraicCuspSemicircleFragment2,
    offset: &crate::BezierAlgebraicCuspSemicircleFragment2,
    source_endpoint: &CurvePoint2,
    at_start: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<CurvePoint2>> {
    match source.translated_cardinal_offset_endpoint(offset, at_start, source_endpoint, policy)? {
        Classification::Decided(Some(point)) => Ok(Classification::Decided(point)),
        Classification::Decided(None) => {
            match source.concentric_offset_endpoint_point_evidence(offset, at_start, policy)? {
                Classification::Decided(Some(point)) => Ok(Classification::Decided(point)),
                Classification::Decided(None) => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "curve-region-exact-offset-selected-circle-endpoint",
                        "general-evaluation",
                    );
                    exact_algebraic_cusp_semicircle_endpoint(offset, at_start, policy)
                }
                Classification::Uncertain(reason) => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "curve-region-exact-offset-selected-circle-endpoint",
                        "concentric-uncertain",
                    );
                    Ok(Classification::Uncertain(reason))
                }
            }
        }
        Classification::Uncertain(reason) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-exact-offset-selected-circle-endpoint",
                "cardinal-translation-uncertain",
            );
            Ok(Classification::Uncertain(reason))
        }
    }
}

/// Prefer the retained relation to an incident chord, then a represented tangent.
/// Otherwise keep the source and offset charts together at the selected endpoint.
pub(super) fn selected_circle_endpoint_tangent(
    source: &crate::BezierAlgebraicCuspSemicircleFragment2,
    offset: &crate::BezierAlgebraicCuspSemicircleFragment2,
    at_start: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<CurveTangent2>>> {
    match offset.endpoint_chord_tangent_relation(at_start, policy)? {
        Classification::Decided(Some((chord, circle_cross_chord, circle_dot_chord))) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-exact-offset-tangent",
                "selected-circle-chord-contact",
            );
            return Ok(Classification::Decided(Some(CurveTangent2::ChordContact {
                fragment: offset.clone(),
                at_start,
                chord,
                circle_cross_chord,
                circle_dot_chord,
            })));
        }
        Classification::Decided(None) => {}
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }
    let tangent = offset
        .represented_endpoint_tangent(at_start, policy)?
        .map(|tangent| {
            Some(tangent.map_or_else(
                || CurveTangent2::SelectedCircularEndpoint {
                    source_fragment: source.clone(),
                    fragment: offset.clone(),
                    at_start,
                },
                CurveTangent2::RepresentedDirection,
            ))
        });
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "curve-region-exact-offset-tangent",
        match &tangent {
            Classification::Decided(Some(CurveTangent2::SelectedCircularEndpoint { .. })) => {
                "retained-selected-circle-endpoint"
            }
            Classification::Decided(Some(_)) => "represented-selected-circle-endpoint",
            Classification::Decided(None) => {
                unreachable!("mapped tangents always retain a carrier")
            }
            Classification::Uncertain(_) => "uncertain-selected-circle-endpoint",
        },
    );
    Ok(tangent)
}

/// Offset a selected circular fragment and carry its source end, both offset ends
/// and their tangent evidence into the span used to construct adjacent joins.
/// Collapse leaves the center and no fragments. A noncollapsed arc needs
/// one fragment slot. Refusal or cancellation prevents publication.
pub(super) fn exact_offset_span_from_algebraic_cusp_semicircle(
    fragment: &crate::BezierAlgebraicCuspSemicircleFragment2,
    distance: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<ExactOffsetSpan2>> {
    decided!(crate::policy::poll_work(), Ok);
    let source_start = match exact_algebraic_cusp_semicircle_endpoint(fragment, true, policy)? {
        Classification::Decided(point) => point,
        Classification::Uncertain(reason) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-exact-offset-selected-circle-blocker",
                "source-start",
            );
            return Ok(Classification::Uncertain(reason));
        }
    };
    let source_end = match exact_algebraic_cusp_semicircle_endpoint(fragment, false, policy)? {
        Classification::Decided(point) => point,
        Classification::Uncertain(reason) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-exact-offset-selected-circle-blocker",
                "source-end",
            );
            return Ok(Classification::Uncertain(reason));
        }
    };
    let offset_fragment = match fragment.offset_left(distance, policy)? {
        Classification::Decided(Some(fragment)) => fragment,
        Classification::Decided(None) => {
            // Every parameter maps to the selected center at the exact radius
            // collapse.  Retain that point at both span boundaries and emit
            // no degenerate curve; adjacent parallels can then meet there and
            // the authoritative regularizer sees the lower-complexity loop.
            let center = decided!(fragment.semicircle().center_point_evidence(policy)?, Ok);
            return Ok(crate::policy::decided_after_work(ExactOffsetSpan2 {
                fragments: Vec::new(),
                source_end,
                offset_start: center.clone(),
                offset_end: center,
                start_tangent: None,
                end_tangent: None,
            }));
        }
        Classification::Uncertain(reason) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-exact-offset-selected-circle-blocker",
                "offset-carrier",
            );
            return Ok(Classification::Uncertain(reason));
        }
    };
    let offset_start = match exact_offset_algebraic_cusp_semicircle_endpoint(
        fragment,
        &offset_fragment,
        &source_start,
        true,
        policy,
    )? {
        Classification::Decided(point) => point,
        Classification::Uncertain(reason) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-exact-offset-selected-circle-blocker",
                "offset-start",
            );
            return Ok(Classification::Uncertain(reason));
        }
    };
    let offset_end = match exact_offset_algebraic_cusp_semicircle_endpoint(
        fragment,
        &offset_fragment,
        &source_end,
        false,
        policy,
    )? {
        Classification::Decided(point) => point,
        Classification::Uncertain(reason) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-exact-offset-selected-circle-blocker",
                "offset-end",
            );
            return Ok(Classification::Uncertain(reason));
        }
    };
    let start_tangent =
        match selected_circle_endpoint_tangent(fragment, &offset_fragment, true, policy)? {
            Classification::Decided(tangent) => tangent,
            Classification::Uncertain(reason) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "curve-region-exact-offset-selected-circle-blocker",
                    "start-tangent",
                );
                return Ok(Classification::Uncertain(reason));
            }
        };
    let end_tangent =
        match selected_circle_endpoint_tangent(fragment, &offset_fragment, false, policy)? {
            Classification::Decided(tangent) => tangent,
            Classification::Uncertain(reason) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "curve-region-exact-offset-selected-circle-blocker",
                    "end-tangent",
                );
                return Ok(Classification::Uncertain(reason));
            }
        };
    Ok(crate::policy::decided_after_work(ExactOffsetSpan2 {
        fragments: decided!(
            storage::singleton(BezierSplitFragment2::AlgebraicCuspSemicircle(
                offset_fragment
            )),
            Ok
        ),
        source_end,
        offset_start,
        offset_end,
        start_tangent,
        end_tangent,
    }))
}

/// Borrow the first parameter visited, accounting for reversal of the stored interval.
pub(super) fn analytic_parallel_traversal_start(
    fragment: &crate::BezierParallelFragment2,
) -> &BezierParameter2 {
    if fragment.is_reversed() {
        fragment.range().end()
    } else {
        fragment.range().start()
    }
}

/// Borrow the last parameter visited, accounting for reversal of the stored interval.
pub(super) fn analytic_parallel_traversal_end(
    fragment: &crate::BezierParallelFragment2,
) -> &BezierParameter2 {
    if fragment.is_reversed() {
        fragment.range().start()
    } else {
        fragment.range().end()
    }
}

/// Borrowed view of the two fragment representations accepted by repeated parallel offsets.
/// Copies and clones borrow the same fragment and endpoint evidence.
#[derive(Clone, Copy)]
pub(super) enum RetainedParallelOffsetFragmentRef2<'a> {
    /// Analytic parallel with exact or isolated Bézier parameters.
    Analytic(
        /// Borrow the fragment together with its finite parameter interval.
        &'a crate::BezierParallelFragment2,
    ),
    /// Rational or parallel source restricted by selected-fiber endpoints.
    Selected(
        /// Borrow the selected endpoints and their shared source.
        &'a crate::bezier_split::BezierSelectedFiberFragment2,
    ),
}

impl<'a> RetainedParallelOffsetFragmentRef2<'a> {
    /// Borrow the analytic parallel or selected-fiber variant for a common offset query.
    pub(super) fn from_fragment(fragment: &'a BezierSplitFragment2) -> Option<Self> {
        match fragment {
            BezierSplitFragment2::Polynomial(_) => None,

            BezierSplitFragment2::AnalyticParallel(fragment) => Some(Self::Analytic(fragment)),
            BezierSplitFragment2::SelectedFiber(fragment) => Some(Self::Selected(fragment)),
            BezierSplitFragment2::Materialized { .. }
            | BezierSplitFragment2::RetainedBezier { .. }
            | BezierSplitFragment2::AlgebraicChord(_)
            | BezierSplitFragment2::AlgebraicCuspSemicircle(_) => None,
        }
    }

    /// Return the supporting parallel. A selected rational source starts at displacement zero.
    /// Propagate refusal of the zero-distance carrier before consuming any range.
    pub(super) fn parallel(self) -> CurveResult<BezierParallel2> {
        match self {
            Self::Analytic(fragment) => Ok(fragment.parallel().clone()),
            Self::Selected(fragment) => fragment.parallel_carrier(),
        }
    }

    /// Return the source interval with its selected endpoints in increasing parameter order.
    pub(super) fn range(self) -> CurveParameterRange2 {
        match self {
            Self::Analytic(fragment) => {
                CurveParameterRange2::from_bezier_range(fragment.range().clone())
            }
            Self::Selected(fragment) => fragment.range().clone(),
        }
    }

    /// Report whether traversal runs from the upper parameter to the lower one.
    pub(super) fn is_reversed(self) -> bool {
        match self {
            Self::Analytic(fragment) => fragment.is_reversed(),
            Self::Selected(fragment) => fragment.is_reversed(),
        }
    }

    /// Compare stored source definitions for run coalescing. A zero-distance rational
    /// parallel can match the same rational source in a selected-fiber fragment.
    pub(super) fn same_carrier(self, other: Self) -> bool {
        match (self, other) {
            (Self::Analytic(first), Self::Analytic(second)) => {
                first.parallel() == second.parallel()
            }
            (Self::Selected(first), Self::Selected(second)) => first.source() == second.source(),
            (Self::Analytic(first), Self::Selected(second))
            | (Self::Selected(second), Self::Analytic(first)) => match second.source() {
                BezierSelectedFiberSource2::AnalyticParallel(parallel) => {
                    first.parallel() == parallel
                }
                BezierSelectedFiberSource2::Rational(curve) => {
                    first.parallel().distance() == &Real::zero()
                        && matches!(
                            first.parallel().source(),
                            BezierParallelSource2::Rational(source) if source == curve
                        )
                }
            },
        }
    }
}

/// Borrow an exact scalar already available on the parameter or its selected fiber.
pub(super) fn retained_parallel_represented_parameter(
    parameter: &CurveParameter2,
) -> Option<&Real> {
    parameter.scalar().or_else(|| {
        parameter
            .as_selected_fiber()
            .and_then(|parameter| parameter.represented_value())
    })
}

/// Select the first endpoint in traversal order with its source chart intact.
pub(super) fn retained_parallel_traversal_start(
    fragment: RetainedParallelOffsetFragmentRef2<'_>,
) -> CurveParameter2 {
    let range = fragment.range();
    if fragment.is_reversed() {
        range.end().clone()
    } else {
        range.start().clone()
    }
}

/// Select the last endpoint in traversal order with its source chart intact.
pub(super) fn retained_parallel_traversal_end(
    fragment: RetainedParallelOffsetFragmentRef2<'_>,
) -> CurveParameter2 {
    let range = fragment.range();
    if fragment.is_reversed() {
        range.start().clone()
    } else {
        range.end().clone()
    }
}

/// Use the original Bézier cuts or promote selected roots in increasing
/// parameter order. A geometric decline keeps the selected carrier available.
/// A denied promotion blocks both offset and corner construction.
pub(super) fn exact_retained_parallel_fragment(
    parallel: BezierParallel2,
    range: &CurveParameterRange2,
    reversed: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<crate::BezierParallelFragment2>>> {
    let promote = |parameter: &CurveParameter2| -> CurveResult<_> {
        if let Some(parameter) = parameter.as_bezier_parameter() {
            return Ok(crate::policy::decided_after_work(Some(parameter.clone())));
        }
        let Some(parameter) = parameter.as_selected_fiber() else {
            return Ok(crate::policy::decided_after_work(None));
        };
        Ok(crate::policy::optional_predicate(
            parameter.promoted_bezier_parameter(policy)?,
        ))
    };
    let Some(start) = decided!(promote(range.start())?, Ok) else {
        return Ok(Classification::Decided(None));
    };
    let Some(end) = decided!(promote(range.end())?, Ok) else {
        return Ok(Classification::Decided(None));
    };
    Ok(Classification::Decided(Some(
        crate::BezierParallelFragment2::from_certified_range(
            parallel,
            BezierParameterRange2::new_validated(start, end),
            reversed,
        ),
    )))
}

/// Evaluate a represented parameter or retain a point construction on the selected
/// parallel. Unsupported parameter carriers return a typed blocker.
pub(super) fn exact_parallel_region_point_evidence(
    parallel: &BezierParallel2,
    parameter: &CurveParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<CurvePoint2>> {
    if let Some(parameter) = parameter.as_bezier_parameter() {
        return exact_parallel_point_evidence(parallel, parameter, policy);
    }
    let Some(point) =
        crate::BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
            parallel.clone(),
            parameter,
            Real::zero(),
            policy,
        )
    else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    Ok(Classification::Decided(CurvePoint2::from(point)))
}

/// Orient the source tangent using the nonzero derivative scale and traversal.
/// Preserve a selected fiber alongside its promoted parameter when available. The
/// chord fallback anchors the unit tangent on the original boundary for round joins.
/// Only a geometric decline permits that fallback after a promotion attempt.
pub(super) fn exact_parallel_region_endpoint_tangent(
    parallel: &BezierParallel2,
    source_parallel: &BezierParallel2,
    source_range: &CurveParameterRange2,
    parameter: &CurveParameter2,
    scale: RealSign,
    reversed: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<CurveTangent2>> {
    debug_assert_ne!(scale, RealSign::Zero);
    let source_direction = if (scale == RealSign::Positive) != reversed {
        RealSign::Positive
    } else {
        RealSign::Negative
    };
    if let Some(parameter) = parameter.as_bezier_parameter() {
        return exact_parallel_endpoint_tangent(
            parallel,
            source_parallel,
            source_range,
            parameter,
            scale,
            reversed,
        );
    }
    if let Some(selected_source_parameter) = parameter.as_selected_fiber()
        && let Some(parameter) = decided!(
            crate::policy::optional_predicate(
                selected_source_parameter.promoted_bezier_parameter(policy)?
            ),
            Ok
        )
    {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "curve-region-exact-offset-tangent",
            "selected-fiber-retained-parallel",
        );
        return Ok(Classification::Decided(CurveTangent2::RetainedParallel {
            parallel: parallel.clone(),
            source_parallel: source_parallel.clone(),
            source_range: source_range.clone(),
            parameter,
            selected_source_parameter: Some(selected_source_parameter.clone()),
            source_direction,
        }));
    }
    // The tangent direction is shared by every signed parallel of one source,
    // but a round join is centered on the unoffset boundary point. Retaining
    // the composed parallel here would move that center by the offset a
    // second time when the chord-normal fallback constructs its circle.
    Ok(
        crate::BezierAlgebraicChord2::from_certified_retained_parallel_oriented_unit_tangent(
            source_parallel.clone(),
            parameter,
            source_direction,
            policy,
        )?
        .map(CurveTangent2::AlgebraicChord),
    )
}

/// Expose a retained Bézier interval as a zero-distance parallel for corner solving,
/// carrying its original parameter range and traversal.
pub(super) fn promoted_endpoint_image_corner_fragment(
    fragment: &BezierSplitFragment2,
    operation: CurveOperation2,
) -> ExactCurveResult<crate::BezierParallelFragment2> {
    let BezierSplitFragment2::RetainedBezier {
        reversed,
        start,
        end,
        source_curve: source,
        ..
    } = fragment
    else {
        return Err(ExactCurveError::blocked(
            operation,
            CurveFamily2::RationalBezier,
            UncertaintyReason::Unsupported,
        ));
    };
    // Endpoint-image fragments already carry a validated source interval and
    // first-order endpoint evidence. Re-enter corner editing as that source's
    // exact zero-distance parallel, so every later trim or extension uses the
    // same retained carrier instead of growing another endpoint-field engine.
    let parallel = retained_subcurve_parallel(source, Real::zero())
        .map_err(|cause| curve_region_edit_error(operation, cause))?;
    Ok(crate::BezierParallelFragment2::from_certified_range(
        parallel,
        BezierParameterRange2::new_validated(start.clone(), end.clone()),
        *reversed,
    ))
}

/// Promotes an algebraic-endpoint fragment whose complete image is a
/// certified line segment to the shared infinite affine-line carrier.
///
/// The endpoint images remain the finite chord boundaries while the retained
/// source fit supplies the complete support. This is the exact extension
/// authority for line-image endpoint fragments; nonlinear sources continue
/// through their analytic zero-distance parallel instead. A geometric
/// decline leaves that option open. A refused line proof blocks the
/// requested corner operation before any alternative is prepared.
pub(super) fn promoted_endpoint_image_corner_chord(
    fragment: &BezierSplitFragment2,
    operation: CurveOperation2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<crate::BezierAlgebraicChord2>> {
    let BezierSplitFragment2::RetainedBezier {
        source_curve: source,
        ..
    } = fragment
    else {
        return Ok(None);
    };
    let relation = subcurve_fit_exact_line_image(source, policy)
        .map_err(|cause| curve_region_edit_error(operation, cause))?;
    let Some(BezierLineImageFitRelation::Fit(fit)) = ExactCurveError::decided_for(
        operation,
        CurveFamily2::RationalBezier,
        crate::policy::optional_predicate(relation),
    )?
    else {
        return Ok(None);
    };
    let endpoint = |start_endpoint| -> ExactCurveResult<_> {
        match curve_fragment_endpoint_point(fragment, start_endpoint, policy)
            .map_err(|cause| curve_region_edit_error(operation, cause))?
        {
            Classification::Decided(Some(point)) => Ok(point),
            Classification::Decided(None) => Err(ExactCurveError::blocked(
                operation,
                CurveFamily2::RationalBezier,
                UncertaintyReason::Unsupported,
            )),
            Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                operation,
                CurveFamily2::RationalBezier,
                reason,
            )),
        }
    };
    let support = retained_algebraic_line_support(fit.line(), operation, policy)?;
    match support
        .chord_between_certified_support_points(endpoint(true)?, endpoint(false)?, policy)
        .map_err(|cause| curve_region_edit_error(operation, cause))?
    {
        Classification::Decided(Some(chord)) => Ok(Some(chord)),
        Classification::Decided(None) => Err(curve_region_edit_error(
            operation,
            CurveError::Topology(
                "an algebraic-endpoint line-image corner collapsed to one point".into(),
            ),
        )),
        Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
            operation,
            CurveFamily2::RationalBezier,
            reason,
        )),
    }
}

/// One admitted retained boundary fragment and the exact carrier evidence
/// shared by region chamfer and fillet solving.
///
/// Admission deliberately precedes algebraic promotion so design-value
/// validation keeps its public ordering (most notably a zero-radius fillet).
/// `prepare` then promotes at most once and owns that evidence through solving
/// and retained publication.
pub(crate) struct CornerCarrierPreparation2<'a> {
    /// Owned or borrowed modeling curve available for native corner dispatch.
    pub(super) top_level: Option<std::borrow::Cow<'a, Curve2>>,
    /// Incident boundary fragment when admission began from retained geometry.
    pub(super) fragment: Option<&'a BezierSplitFragment2>,
    /// Carrier recovered during preparation and reused by the corner solver.
    pub(super) evidence: CornerCarrierEvidence2,
    /// For a borrowed curve, choose the last restricted span at an incoming corner.
    pub(super) source_endpoint_is_end: bool,
    /// Derived scale and borrowed origin for a prepared restricted source.
    source_chart: Option<(Real, &'a Real)>,
}

/// Prepared supporting geometry for one side of a fillet or chamfer.
pub(super) enum CornerCarrierEvidence2 {
    /// Consult the original curve or fragment on demand.
    Source,
    /// Directed line segment with selected endpoint evidence.
    Chord(
        /// Promoted endpoint pair and its line construction.
        crate::BezierAlgebraicChord2,
    ),
    /// Analytic source and exact parameter interval used for solving.
    Parallel(
        /// Promoted source chart and retained interval.
        crate::BezierParallelFragment2,
    ),
    /// Retained rational arc with its native circle relation and source chart.
    Circular(
        /// Shared oriented arc defining the incident circular support.
        Shared<crate::curve::RetainedRationalCornerArc2>,
    ),
}

impl<'a> CornerCarrierPreparation2<'a> {
    /// Record the incident fragment before selecting a corner carrier.
    /// Materialized Béziers supply an owned modeling curve. A polynomial
    /// fragment lends the selected branch directly to the solver.
    /// Refused native storage blocks the requested edit before solving.
    pub(super) fn admit(
        fragment: &'a BezierSplitFragment2,
        operation: CurveOperation2,
    ) -> ExactCurveResult<Self> {
        let top_level = match fragment {
            BezierSplitFragment2::Polynomial(_) => None,
            BezierSplitFragment2::Materialized { curve, .. } => Some(std::borrow::Cow::Owned(
                Curve2::try_from(curve.clone()).map_err(|cause| {
                    ExactCurveError::invalid(operation, Curve2::retained_family(fragment), cause)
                })?,
            )),
            BezierSplitFragment2::RetainedBezier { .. }
            | BezierSplitFragment2::AlgebraicChord(_)
            | BezierSplitFragment2::AnalyticParallel(_)
            | BezierSplitFragment2::AlgebraicCuspSemicircle(_)
            | BezierSplitFragment2::SelectedFiber(_) => None,
        };
        Ok(Self {
            top_level,
            fragment: Some(fragment),
            evidence: CornerCarrierEvidence2::Source,
            source_endpoint_is_end: false,
            source_chart: None,
        })
    }

    /// Use retained fragment evidence when available. Otherwise borrow the modeling
    /// curve and remember which end of a source restriction meets the corner.
    pub(crate) fn from_curve(
        curve: &'a Curve2,
        previous: bool,
        operation: CurveOperation2,
    ) -> ExactCurveResult<Self> {
        if let Some(fragment) = curve.retained_fragment() {
            return Self::admit(fragment, operation);
        }
        Ok(Self {
            top_level: Some(std::borrow::Cow::Borrowed(curve)),
            fragment: None,
            evidence: CornerCarrierEvidence2::Source,
            source_endpoint_is_end: previous,
            source_chart: None,
        })
    }

    /// Use the borrowed graph's own family or the top-level curve family.
    /// Other retained fragments use the rational Bézier fallback.
    pub(super) fn family(&self) -> CurveFamily2 {
        if matches!(self.fragment, Some(BezierSplitFragment2::Polynomial(_))) {
            return CurveFamily2::ImplicitPolynomial;
        }
        self.top_level
            .as_ref()
            .map_or(CurveFamily2::RationalBezier, |curve| curve.family())
    }

    /// Select the incident restriction span and retain its affine chart. Recover circular,
    /// chord or parallel evidence where available for reuse during solving and publication.
    /// A denied endpoint promotion blocks the edit on the incident family.
    pub(crate) fn prepare(
        &mut self,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<()> {
        let source = match &self.top_level {
            Some(std::borrow::Cow::Borrowed(curve)) => Some(*curve),
            _ => None,
        };
        if let Some(source) = source
            && let Some(spans) = source.restricted_source_spans(policy, operation)?
        {
            let span = if self.source_endpoint_is_end {
                spans.last()
            } else {
                spans.first()
            }
            .expect("a source restriction contains a span");
            *self = Self::admit(&span.fragment, operation)?;
            self.source_chart = Some(span.source_affine());
        }
        if let Some(curve) = self.top_level.as_ref() {
            if let Some(crate::curve::ExactCornerCarrier2::RetainedRationalArc(arc)) =
                exact_corner_carrier(curve, self.source_endpoint_is_end, operation, policy)?
            {
                self.evidence = CornerCarrierEvidence2::Circular(arc);
            }
            return Ok(());
        }
        let fragment = self
            .fragment
            .expect("a nonnative corner retains its fragment");
        if matches!(fragment, BezierSplitFragment2::Polynomial(_)) {
            return Ok(());
        }
        if let Some(arc) =
            crate::curve::RetainedRationalCornerArc2::from_fragment(fragment, operation, policy)?
        {
            self.evidence = CornerCarrierEvidence2::Circular(arc);
            return Ok(());
        }
        match fragment {
            BezierSplitFragment2::Polynomial(_) => {}

            BezierSplitFragment2::RetainedBezier { .. } => {
                self.evidence = if let Some(chord) =
                    promoted_endpoint_image_corner_chord(fragment, operation, policy)?
                {
                    CornerCarrierEvidence2::Chord(chord)
                } else {
                    CornerCarrierEvidence2::Parallel(promoted_endpoint_image_corner_fragment(
                        fragment, operation,
                    )?)
                };
            }
            BezierSplitFragment2::SelectedFiber(fragment) => {
                let promoted = exact_retained_parallel_fragment(
                    fragment.parallel_carrier().map_err(|cause| {
                        ExactCurveError::invalid(operation, self.family(), cause)
                    })?,
                    fragment.range(),
                    fragment.is_reversed(),
                    policy,
                )
                .map_err(|cause| ExactCurveError::invalid(operation, self.family(), cause))?;
                if let Some(parallel) =
                    ExactCurveError::decided_for(operation, self.family(), promoted)?
                {
                    self.evidence = CornerCarrierEvidence2::Parallel(parallel);
                }
            }
            BezierSplitFragment2::AlgebraicChord(_)
            | BezierSplitFragment2::AnalyticParallel(_)
            | BezierSplitFragment2::AlgebraicCuspSemicircle(_) => {}
            BezierSplitFragment2::Materialized { .. } => {
                return Err(ExactCurveError::blocked(
                    operation,
                    self.family(),
                    UncertaintyReason::Unsupported,
                ));
            }
        }
        Ok(())
    }

    /// Borrow the prepared carrier or resolve the incident source on demand. Unsupported
    /// materialized or retained Bézier cases carry the caller’s operation in the blocker.
    pub(crate) fn exact_carrier(
        &self,
        previous: bool,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<crate::curve::ExactCornerCarrier2<'_>> {
        match &self.evidence {
            CornerCarrierEvidence2::Circular(arc) => {
                return Ok(crate::curve::ExactCornerCarrier2::RetainedRationalArc(
                    Shared::clone(arc),
                ));
            }
            CornerCarrierEvidence2::Chord(chord) => {
                return Ok(crate::curve::ExactCornerCarrier2::AlgebraicChord(chord));
            }
            CornerCarrierEvidence2::Parallel(parallel) => {
                return Ok(crate::curve::ExactCornerCarrier2::AnalyticParallel(
                    parallel,
                ));
            }
            CornerCarrierEvidence2::Source => {}
        }
        if let Some(curve) = self.top_level.as_ref() {
            return exact_corner_carrier(curve, previous, operation, policy)?.ok_or_else(|| {
                ExactCurveError::blocked(operation, self.family(), UncertaintyReason::Unsupported)
            });
        }
        let fragment = self
            .fragment
            .expect("a nonnative corner retains its fragment");
        match fragment {
            BezierSplitFragment2::Polynomial(branch) => {
                Ok(crate::curve::ExactCornerCarrier2::Polynomial(branch))
            }

            BezierSplitFragment2::AlgebraicChord(chord) => {
                Ok(crate::curve::ExactCornerCarrier2::AlgebraicChord(chord))
            }
            BezierSplitFragment2::AnalyticParallel(fragment) => Ok(
                crate::curve::ExactCornerCarrier2::AnalyticParallel(fragment),
            ),
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
                Ok(crate::curve::ExactCornerCarrier2::AlgebraicCusp(fragment))
            }
            BezierSplitFragment2::SelectedFiber(fragment) => {
                Ok(crate::curve::ExactCornerCarrier2::SelectedFiber(fragment))
            }
            BezierSplitFragment2::RetainedBezier { .. }
            | BezierSplitFragment2::Materialized { .. } => Err(ExactCurveError::blocked(
                operation,
                self.family(),
                UncertaintyReason::Unsupported,
            )),
        }
    }

    /// Borrow the parallel only when preparation retained one in the evidence record.
    pub(crate) fn promoted_parallel(&self) -> Option<&crate::BezierParallelFragment2> {
        match &self.evidence {
            CornerCarrierEvidence2::Parallel(parallel) => Some(parallel),
            _ => None,
        }
    }

    /// Borrow the prepared affine coefficients for publication in the authored chart.
    pub(crate) fn source_chart(&self) -> Option<(&Real, &Real)> {
        self.source_chart
            .as_ref()
            .map(|(scale, offset)| (scale, *offset))
    }
}

/// Evaluate the derivative scale at a strict interior scalar. On a regular range its
/// sign relates increasing parallel traversal to increasing source traversal.
pub(super) fn retained_parallel_range_scale_sign(
    parallel: &BezierParallel2,
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    let parameter = decided!(
        range
            .start()
            .strict_scalar_between_ordered(range.end(), policy)?,
        Ok
    );
    parallel.parallel_derivative_scale_sign(&parameter.into(), policy)
}

/// Reserve one span per regular input cell before composing in traversal
/// order. Only the last span inherits the selected exit point. Either a
/// refused reservation or an undecided cell prevents publication of the run.
pub(super) fn exact_offset_spans_from_retained_parallel_fragment(
    fragment: RetainedParallelOffsetFragmentRef2<'_>,
    distance: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<ExactOffsetSpan2>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let parallel = fragment.parallel()?;
    let range = fragment.range();
    let analysis = decided!(
        parallel.singularity_analysis_with_policy(&range, policy)?,
        Ok
    );
    let mut ranges = decided!(analysis.regular_subranges(policy)?, Ok);
    if fragment.is_reversed() {
        ranges.reverse();
    }
    let mut spans = decided!(crate::storage::workspace(ranges.len()), Ok);
    for (index, range) in ranges.iter().enumerate() {
        let source_end = match fragment {
            RetainedParallelOffsetFragmentRef2::Selected(fragment) if index + 1 == ranges.len() => {
                Some(fragment.end_point())
            }
            _ => None,
        };
        match exact_offset_span_from_regular_parallel_range(
            &parallel,
            range,
            fragment.is_reversed(),
            source_end,
            distance,
            policy,
        )? {
            Classification::Decided(span) => spans.push(span),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }
    Ok(crate::policy::decided_after_work(spans))
}

/// Add the signed distance when traversal agrees with increasing source
/// motion and subtract it otherwise. New cusp cuts split the output inside
/// this span. Join tangents stay anchored on the input boundary.
///
/// At zero total distance the source image needs no normal. Recover a
/// stationary endpoint frame when available, preserving resource refusals
/// even for that optional proof. Reserve the fragment list before assembly
/// and reuse the adjacent selected endpoint in increasing parameter order.
pub(super) fn exact_offset_span_from_regular_parallel_range(
    parallel: &BezierParallel2,
    range: &CurveParameterRange2,
    reversed: bool,
    source_end: Option<&CurvePoint2>,
    distance: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<ExactOffsetSpan2>> {
    let source_scale = match retained_parallel_range_scale_sign(parallel, range, policy)? {
        Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
        Classification::Decided(RealSign::Zero) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let traversal_agrees_with_source = (source_scale == RealSign::Positive) != reversed;
    let composed_distance = if traversal_agrees_with_source {
        parallel.distance() + distance
    } else {
        parallel.distance() - distance
    };
    let composed = parallel.with_distance(composed_distance)?;
    let composed_distance_sign = decided!(
        crate::classify::classified_real_sign(composed.distance(), policy),
        Ok
    );
    let zero = composed_distance_sign == RealSign::Zero;
    let mut source_endpoints = [None, None];
    let analysis = composed.singularity_analysis_with_policy(range, policy);
    let analysis = if zero {
        decided!(crate::policy::optional_coordinate_proof(analysis), Ok)
    } else {
        Some(decided!(analysis?, Ok))
    };
    let ranges = if let Some(analysis) = analysis {
        for singularity in analysis.source_singularities() {
            let parameter = CurveParameter2::from(singularity.clone());
            let compare = |cut| -> CurveResult<_> {
                let order = parameter.cmp_by_refinement(cut, policy);
                if zero {
                    Ok(crate::policy::optional_coordinate_proof(order))
                } else {
                    Ok(order?.map(Some))
                }
            };
            let Some(after_start) = decided!(compare(range.start())?, Ok) else {
                continue;
            };
            let Some(before_end) = decided!(compare(range.end())?, Ok) else {
                continue;
            };
            if after_start.is_eq() {
                source_endpoints[0] = Some(singularity.clone());
            } else if before_end.is_eq() {
                source_endpoints[1] = Some(singularity.clone());
            } else if after_start.is_gt() && before_end.is_lt() && !zero {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
        }
        decided!(analysis.regular_subranges(policy)?, Ok)
    } else {
        decided!(crate::storage::singleton(range.clone()), Ok)
    };
    let (start_index, end_index) = if reversed { (1, 0) } else { (0, 1) };
    let endpoint = |index: usize,
                    scale: RealSign|
     -> CurveResult<Classification<(CurvePoint2, CurveTangent2)>> {
        if let Some(parameter) = &source_endpoints[index] {
            let direction = if reversed {
                match scale {
                    RealSign::Positive => RealSign::Negative,
                    RealSign::Negative => RealSign::Positive,
                    RealSign::Zero => unreachable!(),
                }
            } else {
                scale
            };
            // The point belongs to the new offset, but a join's tangent support
            // remains anchored at the original region corner.
            let limit = composed.regular_source_point_and_tangent_support(
                parallel,
                &parameter.clone().into(),
                range,
                direction,
                policy,
            );
            let limit = if zero {
                decided!(crate::policy::optional_coordinate_proof(limit), Ok)
            } else {
                Some(decided!(limit?, Ok))
            };
            if let Some((point, tangent)) = limit {
                return Ok(Classification::Decided((
                    point,
                    CurveTangent2::AlgebraicChord(tangent),
                )));
            }
        }
        let parameter = if index == 0 {
            range.start()
        } else {
            range.end()
        };
        let point = decided!(
            exact_parallel_region_point_evidence(&composed, parameter, policy)?,
            Ok
        );
        Ok(exact_parallel_region_endpoint_tangent(
            &composed, parallel, range, parameter, scale, reversed, policy,
        )?
        .map(|tangent| (point, tangent)))
    };
    // Join tangents belong to the unoffset corner. On this regular source
    // range the boundary keeps one derivative-scale sign; the composed
    // parallel's sign can differ beside a boundary cusp, where the offset
    // crosses the curvature radius, and must not orient the corner.
    let (offset_start, start_tangent) = decided!(endpoint(start_index, source_scale)?, Ok);
    let (offset_end, end_tangent) = decided!(endpoint(end_index, source_scale)?, Ok);
    let source_end = if let Some(point) = source_end {
        point.clone()
    } else if source_endpoints[end_index].is_some()
        && let CurveTangent2::AlgebraicChord(tangent) = &end_tangent
    {
        tangent.start().clone()
    } else {
        let parameter = if end_index == 0 {
            range.start()
        } else {
            range.end()
        };
        decided!(
            exact_parallel_region_point_evidence(parallel, parameter, policy)?,
            Ok
        )
    };

    let mut fragments = decided!(crate::storage::workspace(ranges.len()), Ok);
    let (lower, upper) = if reversed {
        (&offset_end, &offset_start)
    } else {
        (&offset_start, &offset_end)
    };
    for (index, range) in ranges.iter().enumerate() {
        let last = index + 1 == ranges.len();
        let has_source_limit = (index == 0 && source_endpoints[0].is_some())
            || (last && source_endpoints[1].is_some());
        if !has_source_limit
            && let Some(fragment) = decided!(
                exact_retained_parallel_fragment(composed.clone(), range, reversed, policy)?,
                Ok
            )
        {
            fragments.push(BezierSplitFragment2::AnalyticParallel(fragment));
        } else {
            // Cells are still increasing here. A reversed piece enters at
            // its upper cut, which is the next cell's lower cut.
            let start = match fragments.last() {
                None => lower.clone(),
                Some(BezierSplitFragment2::SelectedFiber(previous)) => if reversed {
                    previous.start_point()
                } else {
                    previous.end_point()
                }
                .clone(),
                Some(_) => decided!(
                    exact_parallel_region_point_evidence(&composed, range.start(), policy)?,
                    Ok
                ),
            };
            let end = if last {
                upper.clone()
            } else {
                decided!(
                    exact_parallel_region_point_evidence(&composed, range.end(), policy)?,
                    Ok
                )
            };
            let selected = crate::bezier_split::BezierSelectedFiberFragment2::new(
                BezierSelectedFiberSource2::AnalyticParallel(composed.clone()),
                range.clone(),
                start,
                end,
            );
            fragments.push(BezierSplitFragment2::SelectedFiber(if reversed {
                selected.reversed()
            } else {
                selected
            }));
        }
    }
    if reversed {
        fragments.reverse();
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "curve-region-exact-offset-span",
        "retained-region-parameter",
    );
    Ok(crate::policy::decided_after_work(ExactOffsetSpan2 {
        fragments,
        source_end,
        offset_start,
        offset_end,
        start_tangent: Some(start_tangent),
        end_tangent: Some(end_tangent),
    }))
}

/// Coalesces one traversal-contiguous retained-parallel run whose only
/// non-represented boundaries are internal arrangement partitions.
///
/// Analytic-parallel and selected-fiber fragments share this authority. A
/// Boolean or self-contact split does not create a geometric corner, so a run
/// with one carrier and traversal is recovered between represented outer
/// endpoints only when its entire interior is certified regular. Cusps and
/// source singularities remain span boundaries, even without a sign change.
/// An inconclusive regularity proof leaves the pieces separate. Work or
/// storage denial stops the run before any shorter prefix can be consumed.
pub(super) fn coalesced_retained_parallel_offset_run(
    fragments: &[BezierSplitFragment2],
    first_index: usize,
    maximum_run_length: usize,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<(crate::BezierParallelFragment2, usize)>>> {
    if fragments.is_empty() || maximum_run_length == 0 {
        return Ok(Classification::Decided(None));
    }
    let Some(first) = fragments
        .get(first_index % fragments.len())
        .and_then(RetainedParallelOffsetFragmentRef2::from_fragment)
    else {
        return Ok(Classification::Decided(None));
    };
    let parallel = first.parallel()?;
    if retained_parallel_represented_parameter(&retained_parallel_traversal_start(first)).is_none()
    {
        return Ok(Classification::Decided(None));
    }
    let mut last = first;
    for step in 1..maximum_run_length.min(fragments.len()) {
        let next_index = (first_index + step) % fragments.len();
        let Some(next) = RetainedParallelOffsetFragmentRef2::from_fragment(&fragments[next_index])
        else {
            break;
        };
        if !first.same_carrier(next) || first.is_reversed() != next.is_reversed() {
            break;
        }
        match retained_parallel_traversal_end(last)
            .cmp_by_refinement(&retained_parallel_traversal_start(next), policy)?
        {
            Classification::Decided(std::cmp::Ordering::Equal) => {}
            Classification::Decided(std::cmp::Ordering::Less | std::cmp::Ordering::Greater) => {
                break;
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        last = next;
        let traversal_end = retained_parallel_traversal_end(last);
        if retained_parallel_represented_parameter(&traversal_end).is_some() {
            let first_range = first.range();
            let last_range = last.range();
            let (start, end) = if first.is_reversed() {
                (last_range.start(), first_range.end())
            } else {
                (first_range.start(), last_range.end())
            };
            let range = CurveParameterRange2::new_validated(start.clone(), end.clone());
            let Some(analysis) = decided!(
                crate::policy::optional_predicate(
                    parallel.singularity_analysis_with_policy(&range, policy)?
                ),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            let cells = decided!(
                crate::policy::optional_predicate(analysis.regular_subranges(policy)?),
                Ok
            );
            if !matches!(cells, Some(ranges) if ranges.len()==1) {
                return Ok(Classification::Decided(None));
            }
            let start = retained_parallel_represented_parameter(start)
                .expect("the coalesced retained-parallel start is represented")
                .clone();
            let end = retained_parallel_represented_parameter(end)
                .expect("the coalesced retained-parallel end is represented")
                .clone();
            return Ok(Classification::Decided(Some((
                crate::BezierParallelFragment2::from_certified_range(
                    parallel,
                    BezierParameterRange2::new_validated(
                        BezierParameter2::Exact(start),
                        BezierParameter2::Exact(end),
                    ),
                    first.is_reversed(),
                ),
                step + 1,
            ))));
        }
    }
    Ok(Classification::Decided(None))
}

/// Coalesces one traversal-contiguous selected-circle run before offsetting.
///
/// Boolean arrangements may split a regular circular carrier at a mapped
/// contact that is not a geometric corner. Keeping that partition through the
/// unary arrangement repeats correlated parameter proofs and constructs two
/// identical concentric carriers. The fragment authority accepts only the
/// same carrier and traversal with a shared cut or equality admitted by
/// the active policy. Retain both input qualifications and any terminal
/// decision. A geometric decline ends the run. A policy, storage or
/// work failure stops the offset before publishing a shorter run.
pub(super) fn coalesced_algebraic_circle_offset_run(
    fragments: &[BezierSplitFragment2],
    first_index: usize,
    maximum_run_length: usize,
    policy: &CurveContext,
) -> CurveResult<Option<(crate::BezierAlgebraicCuspSemicircleFragment2, usize)>> {
    if fragments.is_empty() || maximum_run_length == 0 {
        return Ok(None);
    }
    let Some(BezierSplitFragment2::AlgebraicCuspSemicircle(first)) =
        fragments.get(first_index % fragments.len())
    else {
        return Ok(None);
    };
    let mut coalesced = first.clone();
    let mut consumed = 1;
    while consumed < maximum_run_length.min(fragments.len()) {
        let Some(BezierSplitFragment2::AlgebraicCuspSemicircle(next)) =
            fragments.get((first_index + consumed) % fragments.len())
        else {
            break;
        };
        let Some(merged) = coalesced.coalesced_with_next(next, policy)? else {
            break;
        };
        coalesced = merged;
        consumed += 1;
    }
    Ok((consumed > 1).then_some((coalesced, consumed)))
}

/// Evaluate an exact scalar directly. Keep the parallel and an isolated root together
/// when the point is selected algebraically.
pub(super) fn exact_parallel_point_evidence(
    parallel: &BezierParallel2,
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<CurvePoint2>> {
    if let Some(parameter) = parameter.scalar() {
        return Ok(parallel
            .point_at_with_policy(parameter, policy)?
            .map(Into::into));
    }
    Ok(Classification::Decided(CurvePoint2::from(
        crate::BezierAnalyticParallelPoint2::new(parallel.clone(), parameter.clone(), policy),
    )))
}

/// Record the tangent at a Bézier parameter along with the original regular range.
/// Its orientation combines the nonzero derivative scale with traversal reversal.
pub(super) fn exact_parallel_endpoint_tangent(
    parallel: &BezierParallel2,
    source_parallel: &BezierParallel2,
    source_range: &CurveParameterRange2,
    parameter: &BezierParameter2,
    scale: RealSign,
    reversed: bool,
) -> CurveResult<Classification<CurveTangent2>> {
    debug_assert_ne!(scale, RealSign::Zero);
    let source_direction = if (scale == RealSign::Positive) != reversed {
        RealSign::Positive
    } else {
        RealSign::Negative
    };
    Ok(Classification::Decided(CurveTangent2::RetainedParallel {
        parallel: parallel.clone(),
        source_parallel: source_parallel.clone(),
        source_range: source_range.clone(),
        parameter: parameter.clone(),
        selected_source_parameter: None,
        source_direction,
    }))
}

/// Make one analytic parallel fragment per adjacent pair of ordered boundaries.
/// Reverse both traversal and fragment order when requested. A slice
/// with fewer than two cuts has no intervals. Refuse the complete list
/// if its workspace is unavailable or work has been denied.
pub(super) fn exact_parallel_fragments(
    parallel: &BezierParallel2,
    boundaries: &[BezierParameter2],
    reversed: bool,
) -> Classification<Vec<BezierSplitFragment2>> {
    decided!(crate::policy::decided_after_work(()));
    let mut fragments = decided!(crate::storage::workspace(
        boundaries.len().saturating_sub(1)
    ));
    fragments.extend(boundaries.windows(2).map(|pair| {
        BezierSplitFragment2::AnalyticParallel(
            crate::BezierParallelFragment2::from_certified_range(
                parallel.clone(),
                BezierParameterRange2::new_validated(pair[0].clone(), pair[1].clone()),
                reversed,
            ),
        )
    }));
    if reversed {
        fragments.reverse();
    }
    crate::policy::decided_after_work(fragments)
}

/// Wrap a materialized offset curve in its local closed unit parameter interval.
pub(super) fn materialized_offset_fragment(curve: BezierSubcurve2) -> BezierSplitFragment2 {
    BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve,
    }
}

/// Publish a native line as an affine quadratic or decompose a directed arc into
/// rational quadratic pieces. Preserve the original source end for join construction.
/// Refused fragment storage blocks the entire native span.
pub(super) fn exact_offset_span_from_native_segment(
    source: &BezierSubcurve2,
    offset: &Segment2,
    policy: &CurveContext,
) -> CurveResult<Classification<ExactOffsetSpan2>> {
    let (fragments, start_tangent, end_tangent) = match offset {
        Segment2::Line(line) => {
            let tangent = line.delta();
            let curve =
                BezierSubcurve2::Quadratic(QuadraticBezier2::from_line_segment(line.clone())?);
            let fragments = decided!(
                crate::storage::singleton(materialized_offset_fragment(curve)),
                Ok
            );
            (fragments, tangent.clone(), tangent)
        }
        Segment2::Arc(arc) => {
            let decomposition = match arc.rational_bezier_decomposition_raw(policy) {
                Ok(Classification::Decided(decomposition)) => decomposition,
                Ok(Classification::Uncertain(reason)) => {
                    return Ok(Classification::Uncertain(reason));
                }
                Err(ExactCurveError::Invalid { cause, .. }) => return Err(cause),
                Err(ExactCurveError::Blocked(blocker)) => {
                    return Ok(Classification::Uncertain(blocker.reason()));
                }
            };
            let mut fragments =
                decided!(crate::storage::workspace(decomposition.spans().len()), Ok);
            fragments.extend(decomposition.spans().iter().map(|span| {
                materialized_offset_fragment(BezierSubcurve2::RationalQuadratic(
                    span.curve().clone(),
                ))
            }));
            (
                fragments,
                native_segment_endpoint_tangent(offset, true),
                native_segment_endpoint_tangent(offset, false),
            )
        }
    };
    let endpoint_tangent = |point: &Point2, represented| {
        if let Segment2::Arc(arc) = offset
            && let Some(circle) = arc.retained_circular_conic()
            && circle.tangent_contacts.is_some()
        {
            CurveTangent2::CircularPoint {
                point: point.clone().into(),
                circle: triomphe::Arc::clone(circle),
                clockwise: arc.is_clockwise(),
            }
        } else {
            CurveTangent2::RepresentedDirection(represented)
        }
    };
    Ok(Classification::Decided(ExactOffsetSpan2 {
        fragments,
        source_end: source.end().clone().into(),
        offset_start: offset.start().clone().into(),
        offset_end: offset.end().clone().into(),
        start_tangent: Some(endpoint_tangent(offset.start(), start_tangent)),
        end_tangent: Some(endpoint_tangent(offset.end(), end_tangent)),
    }))
}

/// Offset one source fragment or a certified contiguous run of a shared carrier.
/// Return the number of input fragments consumed along with the resulting spans.
pub(super) fn exact_offset_span_from_source_run(
    source_fragments: &[BezierSplitFragment2],
    fragment_index: usize,
    remaining: usize,
    distance: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<(Vec<ExactOffsetSpan2>, usize)>> {
    let single = |span: CurveResult<Classification<ExactOffsetSpan2>>| -> CurveResult<_> {
        Ok(crate::storage::singleton(decided!(span?, Ok)))
    };
    let fragment = &source_fragments[fragment_index];
    let mut consumed = 1;
    let offset = match fragment {
        BezierSplitFragment2::Polynomial(_) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }

        BezierSplitFragment2::Materialized { curve, .. } => {
            exact_offset_spans_from_materialized_curve(curve, distance, policy)
        }
        BezierSplitFragment2::AnalyticParallel(_) | BezierSplitFragment2::SelectedFiber(_) => {
            match coalesced_retained_parallel_offset_run(
                source_fragments,
                fragment_index,
                remaining,
                policy,
            )? {
                Classification::Decided(Some((coalesced, run_length))) => {
                    consumed = run_length;
                    exact_offset_spans_from_retained_parallel_fragment(
                        RetainedParallelOffsetFragmentRef2::Analytic(&coalesced),
                        distance,
                        policy,
                    )
                }
                Classification::Decided(None) => {
                    exact_offset_spans_from_retained_parallel_fragment(
                        RetainedParallelOffsetFragmentRef2::from_fragment(fragment)
                            .expect("the retained-parallel match arm owns its view"),
                        distance,
                        policy,
                    )
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        BezierSplitFragment2::AlgebraicChord(chord) => single(
            exact_offset_span_from_algebraic_chord(chord, distance, policy),
        ),
        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
            match coalesced_algebraic_circle_offset_run(
                source_fragments,
                fragment_index,
                remaining,
                policy,
            )? {
                Some((coalesced, run_length)) => {
                    consumed = run_length;
                    single(exact_offset_span_from_algebraic_cusp_semicircle(
                        &coalesced, distance, policy,
                    ))
                }
                None => single(exact_offset_span_from_algebraic_cusp_semicircle(
                    fragment, distance, policy,
                )),
            }
        }
        BezierSplitFragment2::RetainedBezier {
            reversed,
            start,
            end,
            source_curve,
            ..
        } => exact_offset_spans_from_algebraic_endpoint_images(
            *reversed,
            start,
            end,
            source_curve,
            distance,
            policy,
        ),
    }?;
    Ok(offset.map(|span| (span, consumed)))
}

/// Walk the boundary cyclically from a represented cut when one is needed for
/// coalescing. Charge each consumed input run to its first output span.
/// Reserve the entire run before appending any of its branches. Refusal
/// blocks the whole loop, including any earlier completed runs.
pub(super) fn exact_offset_span_runs_from_boundary_loop(
    boundary_loop: &CurveRegionBoundaryLoop2,
    distance: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<(ExactOffsetSpan2, usize)>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let source_fragments = boundary_loop.fragments();
    let processing_start = match source_fragments
        .first()
        .and_then(RetainedParallelOffsetFragmentRef2::from_fragment)
    {
        Some(first)
            if retained_parallel_represented_parameter(&retained_parallel_traversal_start(
                first,
            ))
            .is_none() =>
        {
            source_fragments
                .iter()
                .position(|fragment| {
                    RetainedParallelOffsetFragmentRef2::from_fragment(fragment).is_some_and(
                        |candidate| {
                            retained_parallel_represented_parameter(
                                &retained_parallel_traversal_start(candidate),
                            )
                            .is_some()
                        },
                    )
                })
                .unwrap_or(0)
        }
        _ if matches!(
            source_fragments.first(),
            Some(BezierSplitFragment2::AlgebraicCuspSemicircle(first))
                if !first.traversal_start_parameter_is_exact()
        ) =>
        {
            source_fragments
                .iter()
                .position(|fragment| {
                    matches!(
                        fragment,
                        BezierSplitFragment2::AlgebraicCuspSemicircle(candidate)
                            if candidate.traversal_start_parameter_is_exact()
                    )
                })
                .unwrap_or(0)
        }
        _ => 0,
    };
    let mut runs = decided!(crate::storage::workspace(boundary_loop.len()), Ok);
    let mut processed = 0;
    while processed < source_fragments.len() {
        let fragment_index = (processing_start + processed) % source_fragments.len();
        let (spans, consumed) = match exact_offset_span_from_source_run(
            source_fragments,
            fragment_index,
            source_fragments.len() - processed,
            distance,
            policy,
        )? {
            Classification::Decided(span) => span,
            Classification::Uncertain(reason) => {
                #[cfg(feature = "dispatch-trace")]
                {
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "curve-region-exact-offset-blocker",
                        "span",
                    );
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "curve-region-exact-offset-span-blocker",
                        match &source_fragments[fragment_index] {
                            BezierSplitFragment2::Polynomial(_) => "polynomial",

                            BezierSplitFragment2::Materialized { .. } => "materialized",
                            BezierSplitFragment2::AnalyticParallel(_) => "analytic-parallel",
                            BezierSplitFragment2::SelectedFiber(_) => "selected-fiber",
                            BezierSplitFragment2::AlgebraicChord(_) => "algebraic-chord",
                            BezierSplitFragment2::AlgebraicCuspSemicircle(_) => {
                                "algebraic-cusp-semicircle"
                            }
                            BezierSplitFragment2::RetainedBezier { .. } => {
                                "algebraic-endpoint-images"
                            }
                        },
                    );
                }
                return Ok(Classification::Uncertain(reason));
            }
        };
        decided!(
            crate::storage::reserve_for_append(&mut runs, spans.len()),
            Ok
        );
        for (branch_index, span) in spans.into_iter().enumerate() {
            runs.push((span, if branch_index == 0 { consumed } else { 0 }));
        }
        processed += consumed;
    }
    Ok(crate::policy::decided_after_work(runs))
}

/// Use the directed line displacement or rotate the selected circle radius according to traversal.
pub(super) fn native_segment_endpoint_tangent(segment: &Segment2, start: bool) -> (Real, Real) {
    match segment {
        Segment2::Line(line) => line.delta(),
        Segment2::Arc(arc) => {
            let point = if start { arc.start() } else { arc.end() };
            let (rx, ry) = point.delta_from(arc.center());
            if arc.is_clockwise() {
                (ry, -rx)
            } else {
                (-ry, rx)
            }
        }
    }
}

/// Join consecutive offset spans using their incident directions and signed distance.
/// An outer turn uses the requested round, bevel or limited miter join. An inward turn
/// uses the intersection of the offset tangents through the inner miter construction.
/// At radius collapse, equal ends already meet. Distinct ends require
/// a certified outer turn and round style when a tangent is absent.
pub(super) fn append_exact_offset_join(
    fragments: &mut Vec<BezierSplitFragment2>,
    previous: &ExactOffsetSpan2,
    next: &ExactOffsetSpan2,
    distance: &Real,
    style: &OffsetCornerStyle2,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let tangents = previous
        .end_tangent
        .as_ref()
        .zip(next.start_tangent.as_ref());
    let turn_sign = match tangents {
        Some((previous_tangent, next_tangent)) => {
            match curve_tangent_cross_sign(previous_tangent, next_tangent, policy) {
                Classification::Decided(sign) => Some(sign),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        None => None,
    };
    // A smooth carrier switch owns stronger pair evidence than two separately
    // materialized endpoint images. Consume that tangent/overlap proof first:
    // under APPROXIMATE_512, asking the generic point predicate first could
    // unnecessarily spend the terminal equality policy on an exactly smooth
    // join. Opposite or unresolved parallel tangents retain the point test.
    let mut tangents_opposite = None;
    if turn_sign == Some(RealSign::Zero)
        && let Some((previous_tangent, next_tangent)) = tangents
    {
        match curve_tangents_are_opposite(previous_tangent, next_tangent, policy) {
            Classification::Decided(false) => {
                // Boundary-loop construction already certified a shared
                // source vertex. Equal signed offsets along equal oriented
                // normals therefore share the exact offset vertex even when
                // the images inhabit independent selected fields.
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "curve-region-exact-offset-join",
                    "smooth-source-overlap",
                );
                return Ok(Classification::Decided(()));
            }
            Classification::Decided(true) => {
                tangents_opposite = Some(true);
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "curve-region-exact-offset-join",
                    "opposite-source-overlap",
                );
            }
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(_) => {}
        }
    }
    if turn_sign.is_none_or(|sign| sign == RealSign::Zero) {
        match previous.offset_end.same_point(&next.offset_start, policy) {
            Classification::Decided(true) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "curve-region-exact-offset-join",
                    "shared-endpoint",
                );
                return Ok(Classification::Decided(()));
            }
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "curve-region-exact-offset-join",
                    "endpoint-equality-uncertain",
                );
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    let Some((previous_tangent, next_tangent)) = tangents else {
        // A collapsed circle has no offset tangent. For a strict outer
        // turn the radii select the minor arc without that tangent. A
        // collinear or unresolved pair cannot certify this sweep.
        if matches!(style, OffsetCornerStyle2::Round)
            && let Some(turn) = decided!(offset_end_source_turn(previous, next, policy)?, Ok)
        {
            let Some(side) = real_sign(distance, policy) else {
                return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
            };
            if exact_sign_product(turn, side) == RealSign::Negative {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "curve-region-exact-offset-join",
                    "collapsed-round-outer",
                );
                return append_exact_round_join(
                    fragments,
                    previous,
                    next,
                    distance,
                    crate::arc_bezier::ArcSweepKind::Minor,
                    policy,
                );
            }
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "curve-region-exact-offset-join",
            "missing-tangent",
        );
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let turn_sign = turn_sign.expect("retained tangent pair has one exact cross sign");
    let distance_sign = match real_sign(distance, policy) {
        Some(sign) => sign,
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    };
    let inward = exact_sign_product(turn_sign, distance_sign) == RealSign::Positive;
    #[cfg(feature = "dispatch-trace")]
    if inward {
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "curve-region-exact-offset-inner-join-tangents",
            match (previous_tangent, next_tangent) {
                (
                    CurveTangent2::RepresentedDirection(_),
                    CurveTangent2::RepresentedDirection(_),
                ) => "vector-vector",
                (CurveTangent2::RepresentedDirection(_), CurveTangent2::ChordContact { .. }) => {
                    "vector-chord-contact"
                }
                (CurveTangent2::ChordContact { .. }, CurveTangent2::RepresentedDirection(_)) => {
                    "chord-contact-vector"
                }
                (
                    CurveTangent2::SelectedCircularEndpoint { .. },
                    CurveTangent2::SelectedCircularEndpoint { .. },
                ) => "selected-circle-selected-circle",
                (
                    CurveTangent2::SelectedCircularEndpoint { .. },
                    CurveTangent2::RepresentedDirection(_),
                ) => "selected-circle-vector",
                (
                    CurveTangent2::RepresentedDirection(_),
                    CurveTangent2::SelectedCircularEndpoint { .. },
                ) => "vector-selected-circle",
                (CurveTangent2::AlgebraicChord(_), CurveTangent2::AlgebraicChord(_)) => {
                    "algebraic-chord-algebraic-chord"
                }
                (CurveTangent2::AlgebraicChord(_), CurveTangent2::RepresentedDirection(_)) => {
                    "algebraic-chord-vector"
                }
                (CurveTangent2::RepresentedDirection(_), CurveTangent2::AlgebraicChord(_)) => {
                    "vector-algebraic-chord"
                }
                _ => "other-retained-pair",
            },
        );
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "curve-region-exact-offset-join",
        match (style, inward) {
            (OffsetCornerStyle2::Round, false) => "round-outer",
            (OffsetCornerStyle2::Bevel, false) => "bevel-outer",
            (OffsetCornerStyle2::Miter { .. }, false) => "miter-outer",
            (OffsetCornerStyle2::Round, true) => "round-inner-miter",
            (OffsetCornerStyle2::Bevel, true) => "bevel-inner-miter",
            (OffsetCornerStyle2::Miter { .. }, true) => "miter-inner",
        },
    );
    match style {
        OffsetCornerStyle2::Round if !inward => {
            let opposite = match tangents_opposite {
                Some(opposite) => opposite,
                None => decided!(
                    curve_tangents_are_opposite(previous_tangent, next_tangent, policy),
                    Ok
                ),
            };
            append_exact_round_join(
                fragments,
                previous,
                next,
                distance,
                if opposite {
                    crate::arc_bezier::ArcSweepKind::Semicircle
                } else {
                    crate::arc_bezier::ArcSweepKind::Minor
                },
                policy,
            )
        }
        OffsetCornerStyle2::Bevel if !inward => append_exact_algebraic_line_join(
            fragments,
            &previous.offset_end,
            &next.offset_start,
            None,
            decided!(
                exact_offset_bevel_parameter_axis(
                    previous_tangent,
                    next_tangent,
                    turn_sign,
                    distance_sign,
                    policy,
                ),
                Ok
            ),
            turn_sign != RealSign::Zero,
            // For a nonzero turn, the difference of the two unit normals
            // cannot be parallel to either endpoint tangent. Thus this bevel
            // is strictly transverse to every selected-circle endpoint it
            // joins, independent of the represented offset distance.
            if turn_sign == RealSign::Zero {
                [false; 2]
            } else {
                [
                    exact_offset_tangent_is_selected_circle(previous_tangent),
                    exact_offset_tangent_is_selected_circle(next_tangent),
                ]
            },
            policy,
        ),
        OffsetCornerStyle2::Miter { limit } if !inward => append_exact_miter_join(
            fragments,
            previous,
            next,
            distance,
            Some(limit),
            turn_sign,
            distance_sign,
            policy,
        ),
        OffsetCornerStyle2::Round
        | OffsetCornerStyle2::Bevel
        | OffsetCornerStyle2::Miter { .. } => append_exact_miter_join(
            fragments,
            previous,
            next,
            distance,
            None,
            turn_sign,
            distance_sign,
            policy,
        ),
    }
}
