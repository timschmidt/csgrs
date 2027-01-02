//! Intersect a finite directed chord with a rational Bézier span.
//! A zero of the homogeneous line equation establishes support incidence
//! only after the denominator check. Finite clipping, orientation and
//! ownership of previously reported visits are separate decisions.
//! A retraced point can have several distinct source parameters.

use super::*;

/// Read an optional source frame or tangent-line proof. An unsupported view or
/// undecided geometric predicate permits another chart. Preserve invalid inputs
/// and resource refusals from either the projection or the predicate.
fn optional_support_evidence<T>(
    attempt: CurveResult<Classification<Option<T>>>,
) -> CurveResult<Classification<Option<T>>> {
    let proof = match attempt {
        Ok(proof) => proof,
        Err(CurveError::Blocked { reason }) => Classification::Uncertain(reason),
        Err(CurveError::UnsupportedFiniteCurveProjection { .. }) => Classification::Decided(None),
        Err(error) => return Err(error),
    };
    Ok(crate::policy::optional_specialization(proof))
}

/// A retained frame can report a resource failure on either channel. A missing
/// chart permits another proof, while a policy mismatch remains an error.
#[cfg(test)]
#[test]
fn optional_chord_support_preserves_projection_outcomes() {
    for reason in [
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        let expected = Ok(Classification::<Option<()>>::Uncertain(reason));
        assert_eq!(
            optional_support_evidence(Ok(Classification::Uncertain(reason))),
            expected
        );
        assert_eq!(
            optional_support_evidence(Err(CurveError::Blocked { reason })),
            expected
        );
    }
    assert_eq!(
        optional_support_evidence::<()>(Ok(Classification::Uncertain(UncertaintyReason::RealSign))),
        Ok(Classification::Decided(None))
    );
    assert_eq!(
        optional_support_evidence::<()>(Err(CurveError::IncompatiblePredicatePolicy)),
        Err(CurveError::IncompatiblePredicatePolicy)
    );
}

impl BezierAlgebraicChord2 {
    /// Express the rational span's homogeneous coordinates, line incidence and
    /// tangent cross product in a common recursive quadratic field. A trimmed
    /// chord can reuse its source support and traversal while its own endpoints
    /// remain authoritative for clipping. A missing endpoint frame can decline
    /// the construction. For an exact line, generate both signed polynomials
    /// directly in their reserved field rows, padding absent powers with zero.
    /// A work or storage refusal ends preparation. The polynomials still
    /// require root selection and replay.
    pub(in crate::bezier_offset) fn recursive_projective_rational_system(
        &self,
        source: &RationalBezier2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveProjectiveChordRationalSystem2>>> {
        self.validate_policy(policy)?;
        decided!(self.consume_policy(policy), Ok);
        // Boolean clipping can replace one finite endpoint with a correlated
        // contact while preserving the exact authored supporting line in the
        // chord's source chain. Incidence depends only on that line, so import
        // its oldest (and therefore smallest-field) endpoints first. The
        // current endpoints remain authoritative for finite clipping through
        // `parameter_at_certified_point`; they need not share an eager
        // primitive field merely to reject the usual interior candidate.
        let (support, support_reversed) = self.smallest_incidence_support();
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
            let kind = |point: &CurvePoint2| match point {
                CurvePoint2(CurvePointData2::Polynomial(_)) => "polynomial",
                CurvePoint2(CurvePointData2::RationalImage(_)) => "rational-image",
                CurvePoint2(CurvePointData2::Exact(_)) => "exact",
                CurvePoint2(CurvePointData2::Algebraic(_)) => "algebraic",
                CurvePoint2(CurvePointData2::AlgebraicChordPair(_)) => "chord-pair",
                CurvePoint2(CurvePointData2::AlgebraicCuspChord(_)) => "cusp-chord",
                CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_)) => "cusp-derived",
                CurvePoint2(CurvePointData2::AlgebraicChordParallel(_)) => "chord-parallel",
                CurvePoint2(CurvePointData2::AnalyticParallel(_)) => "analytic-parallel",
                CurvePoint2(CurvePointData2::Similarity(_) | CurvePointData2::Endpoint(_)) => {
                    "similarity"
                }
            };
            eprintln!(
                "recursive chord/rational support finite=[{},{}] support=[{},{}] has-source={}",
                kind(self.start()),
                kind(self.end()),
                kind(support.start()),
                kind(support.end()),
                self.data.source.is_some(),
            );
        }
        let retained_tangent_line = if triomphe::Arc::ptr_eq(&self.data, &support.data) {
            None
        } else {
            match (support.start(), support.end()) {
                (
                    CurvePoint2(CurvePointData2::AnalyticParallel(start)),
                    CurvePoint2(CurvePointData2::AnalyticParallel(end)),
                ) => decided!(
                    optional_support_evidence(start.recursive_tangent_line_to(end, policy))?,
                    Ok
                ),
                _ => None,
            }
        };
        let retained_frame = if triomphe::Arc::ptr_eq(&self.data, &support.data)
            || retained_tangent_line.is_some()
        {
            None
        } else {
            decided!(
                optional_support_evidence(
                    support.recursive_projective_endpoints_with_direction(policy)
                )?,
                Ok
            )
        };
        let (
            support_line,
            support_anchor,
            direction_endpoints,
            start,
            end,
            _uses_retained_support_incidence,
        ) = if let Some(line) = retained_tangent_line {
            let line = if support_reversed {
                let negative = Real::from(-1_i8);
                BezierRecursiveQuadraticProjectivePoint2 {
                    x: decided!(Classification::from(line.x.scale(&negative)), Ok),
                    y: decided!(Classification::from(line.y.scale(&negative)), Ok),
                    denominator: decided!(
                        Classification::from(line.denominator.scale(&negative)),
                        Ok
                    ),
                }
            } else {
                line
            };
            (Some(line), None, None, None, None, true)
        } else if let Some(frame) = retained_frame {
            let support_anchor = frame.displaced[usize::from(support_reversed)].clone();
            let direction_endpoints = if support_reversed {
                [
                    frame.direction_endpoints[1].clone(),
                    frame.direction_endpoints[0].clone(),
                ]
            } else {
                frame.direction_endpoints
            };
            (
                None,
                Some(support_anchor),
                Some(direction_endpoints),
                None,
                None,
                true,
            )
        } else {
            let [start, end] = match crate::policy::classification_after_work(
                self.recursive_projective_endpoints(policy)?,
            ) {
                Classification::Decided(Some(points)) => points,
                Classification::Decided(None) => {
                    #[cfg(test)]
                    if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                        eprintln!("recursive chord/rational system stage=endpoints-unavailable");
                    }
                    return Ok(Classification::Decided(None));
                }
                Classification::Uncertain(reason) => {
                    #[cfg(test)]
                    if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                        eprintln!(
                            "recursive chord/rational system stage=endpoints reason={reason:?}"
                        );
                    }
                    return Ok(Classification::Uncertain(reason));
                }
            };
            (
                None,
                Some(start.clone()),
                Some([start.clone(), end.clone()]),
                Some(start),
                Some(end),
                false,
            )
        };
        if _uses_retained_support_incidence {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-rational-kernel",
                "retained-support-incidence",
            );
        }
        let field = support_line
            .as_ref()
            .map(|line| line.denominator.field())
            .or_else(|| {
                support_anchor
                    .as_ref()
                    .map(|anchor| anchor.denominator.field())
            })
            .expect("a recursive chord support retains a line or anchor");
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
            eprintln!(
                "recursive chord/rational system stage=endpoints-complete field-depth={} finite-depth={:?} retained-support-incidence={_uses_retained_support_incidence}",
                field.extension_depth(),
                start
                    .as_ref()
                    .map(|point| point.denominator.field().extension_depth()),
            );
        }
        let source_power = source.homogeneous_power_basis()?;
        let source_weight_sign = decided!(
            crate::policy::optional_predicate(
                source.denominator_sign(&crate::CurveParameterRange2::unit())
            ),
            Ok
        );
        let [tangent_power_x, tangent_power_y] =
            rational_parametric_tangent_numerator(source_power)?;
        let constant_coordinate = self.constant_axis_coordinate(
            match self.data.parameter_axis.axis {
                Axis2::X => Axis2::Y,
                Axis2::Y => Axis2::X,
            },
            policy,
        )?;
        let exact_support_line = self.strict_provenance_support_line(policy)?;
        let chord_axis_direction_sign = if self.data.parameter_axis.coordinate_increases {
            RealSign::Positive
        } else {
            RealSign::Negative
        };
        let chord_cross_perpendicular_factor_sign = match self.data.parameter_axis.axis {
            Axis2::X => chord_axis_direction_sign,
            Axis2::Y => product_sign(chord_axis_direction_sign, RealSign::Negative),
        };
        let exact_line_cross_perpendicular_factor_sign = exact_support_line
            .as_ref()
            .and_then(|line| {
                let (line_x, line_y) = line.delta();
                real_sign(
                    match self.data.parameter_axis.axis {
                        Axis2::X => &line_x,
                        Axis2::Y => &line_y,
                    },
                    &policy.strict_counterpart(),
                )
            })
            .filter(|sign| *sign != RealSign::Zero)
            .map(|sign| match self.data.parameter_axis.axis {
                Axis2::X => sign,
                Axis2::Y => product_sign(sign, RealSign::Negative),
            });
        let uses_direct_axis_incidence =
            exact_support_line.is_none() && constant_coordinate.is_some();
        let affine_preimage_incidence_factor_sign = if exact_support_line.is_some() {
            exact_line_cross_perpendicular_factor_sign
        } else if uses_direct_axis_incidence {
            Some(RealSign::Positive)
        } else {
            Some(chord_cross_perpendicular_factor_sign)
        };
        let tangent_from_incidence_derivative_sign = if uses_direct_axis_incidence {
            Some(chord_cross_perpendicular_factor_sign)
        } else {
            Some(RealSign::Positive)
        };
        let Some(assembled) = decided!(
            optional_recursive_image((|| {
                let real = |coefficients: &[Real]| {
                    recursive_quadratic_real_polynomial(&field, coefficients.iter().cloned())
                };
                let canonical_real = |value: Real| {
                    value
                        .exact_rational_normal_form()
                        .map(Real::new)
                        .unwrap_or(value)
                };
                let subtract = |first: &[RecursiveQuadraticValue],
                                second: &[RecursiveQuadraticValue]| {
                    recursive_quadratic_polynomial_combine(first, second, true)
                };
                let add = |first: &[RecursiveQuadraticValue],
                           second: &[RecursiveQuadraticValue]| {
                    recursive_quadratic_polynomial_combine(first, second, false)
                };
                let scale = |polynomial: &[RecursiveQuadraticValue],
                             value: &RecursiveQuadraticValue| {
                    recursive_quadratic_polynomial_scale(polynomial, value)
                };
                let source_x = decided!(real(&source_power.x_numerator), Ok);
                let source_y = decided!(real(&source_power.y_numerator), Ok);
                let source_weight = decided!(real(&source_power.weight), Ok);
                let tangent_x = decided!(real(&tangent_power_x), Ok);
                let tangent_y = decided!(real(&tangent_power_y), Ok);
                let direction = direction_endpoints
                    .as_ref()
                    .map(|endpoints| endpoints[1].difference_numerators(&endpoints[0]))
                    .transpose()?;
                let incidence = if let Some(line) = exact_support_line.as_ref() {
                    let (line_x, line_y) = line.delta();
                    let constant = Real::diff_of_products(
                        &line_y,
                        line.start().x(),
                        &line_x,
                        line.start().y(),
                    );
                    let zero = Real::zero();
                    let x = &source_power.x_numerator;
                    let y = &source_power.y_numerator;
                    let weight = &source_power.weight;
                    let coefficients = (0..x.len().max(y.len()).max(weight.len())).map(|index| {
                        canonical_real(Real::signed_product_sum(
                            [true, false, true],
                            [
                                [&line_x, y.get(index).unwrap_or(&zero)],
                                [&line_y, x.get(index).unwrap_or(&zero)],
                                [&constant, weight.get(index).unwrap_or(&zero)],
                            ],
                        ))
                    });
                    decided!(
                        recursive_quadratic_real_polynomial(&field, coefficients),
                        Ok
                    )
                } else if let Some(line) = support_line.as_ref() {
                    add(
                        &add(&scale(&source_x, &line.x)?, &scale(&source_y, &line.y)?)?,
                        &scale(&source_weight, &line.denominator)?,
                    )?
                } else {
                    let (direction_x, direction_y, _) =
                        direction.as_ref().ok_or(UncertaintyReason::Unsupported)?;
                    let support_start = support_anchor
                        .as_ref()
                        .ok_or(UncertaintyReason::Unsupported)?;
                    let point_delta_x = subtract(
                        &scale(&source_x, &support_start.denominator)?,
                        &scale(&source_weight, &support_start.x)?,
                    )?;
                    let point_delta_y = subtract(
                        &scale(&source_y, &support_start.denominator)?,
                        &scale(&source_weight, &support_start.y)?,
                    )?;
                    match (self.data.parameter_axis.axis, constant_coordinate.as_ref()) {
                        (Axis2::X, Some(constant_y)) => subtract(
                            &source_y,
                            &recursive_quadratic_polynomial_scale_real(&source_weight, constant_y)?,
                        )?,
                        (Axis2::Y, Some(constant_x)) => subtract(
                            &source_x,
                            &recursive_quadratic_polynomial_scale_real(&source_weight, constant_x)?,
                        )?,
                        _ => subtract(
                            &scale(&point_delta_y, direction_x)?,
                            &scale(&point_delta_x, direction_y)?,
                        )?,
                    }
                };
                let tangent_cross = if let Some(line) = exact_support_line.as_ref() {
                    let (line_x, line_y) = line.delta();
                    let zero = Real::zero();
                    let coefficients =
                        (0..tangent_power_x.len().max(tangent_power_y.len())).map(|index| {
                            canonical_real(Real::diff_of_products(
                                &line_x,
                                tangent_power_y.get(index).unwrap_or(&zero),
                                &line_y,
                                tangent_power_x.get(index).unwrap_or(&zero),
                            ))
                        });
                    decided!(
                        recursive_quadratic_real_polynomial(&field, coefficients),
                        Ok
                    )
                } else if let Some(line) = support_line.as_ref() {
                    add(&scale(&tangent_x, &line.x)?, &scale(&tangent_y, &line.y)?)?
                } else {
                    let (direction_x, direction_y, _) =
                        direction.as_ref().ok_or(UncertaintyReason::Unsupported)?;
                    subtract(
                        &scale(&tangent_y, direction_x)?,
                        &scale(&tangent_x, direction_y)?,
                    )?
                };
                Ok(Classification::Decided((
                    source_x,
                    source_y,
                    source_weight,
                    incidence,
                    tangent_cross,
                )))
            })()),
            Ok
        ) else {
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                eprintln!("recursive chord/rational system stage=polynomial-assembly");
            }
            return Ok(crate::policy::classification_after_work(
                Classification::Uncertain(UncertaintyReason::Unsupported),
            ));
        };
        let (source_x, source_y, source_weight, incidence, tangent_cross) = decided!(assembled, Ok);
        Ok(crate::policy::classification_after_work(
            Classification::Decided(Some(BezierRecursiveProjectiveChordRationalSystem2 {
                field,
                start,
                end,
                source_x,
                source_y,
                source_weight,
                source_weight_sign,
                incidence,
                tangent_cross,
                affine_preimage_incidence_factor_sign,
                tangent_from_incidence_derivative_sign,
            })),
        ))
    }

    /// Solve chord incidence over the source’s retained rational range, replay
    /// candidate points and tangents, and clip them to the finite chord. The
    /// optional exclusion identifies a source parameter already handled by the
    /// caller. For incidence of degree at most two, opposite nonzero signs
    /// at zero and one prove a unique simple crossing. The sign at one gives
    /// the derivative sign there. Denominator and axis signs recover the cross
    /// product sign. Higher degrees require isolation even with opposite endpoint
    /// signs. A missing system can decline this path. A failed clipping proof
    /// retains its typed blocker. Reserve one slot per candidate before
    /// replay. Refusal or cancellation discards the entire list.
    pub(in crate::bezier_offset) fn recursive_projective_rational_intersections(
        &self,
        source: &RationalBezier2,
        range: &CurveParameterRange2,
        excluded_source_parameter: Option<&CurveParameter2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierAlgebraicChordRationalIntersections2>>> {
        /// Attribute a failed replay stage in the trace and return its original reason.
        macro_rules! recursive_rational_uncertain {
            ($stage:literal, $reason:expr) => {{
                #[cfg(test)]
                if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                    eprintln!(
                        "algebraic chord/rational blocker stage={} reason={:?} selects-approximate={} permits-approximate={}",
                        $stage,
                        $reason,
                        policy.selects_approximate_512(),
                        policy.permits_approximate_512(),
                    );
                }
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-chord-rational-blocker",
                    $stage,
                );
                return Ok(crate::policy::classification_after_work(Classification::Uncertain($reason)));
            }};
        }
        let system = match self.recursive_projective_rational_system(source, policy)? {
            Classification::Decided(Some(system)) => system,
            Classification::Decided(None) => {
                #[cfg(test)]
                if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                    eprintln!(
                        "algebraic chord/rational blocker stage=system-unavailable selects-approximate={} permits-approximate={}",
                        policy.selects_approximate_512(),
                        policy.permits_approximate_512(),
                    );
                }
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-chord-rational-blocker",
                    "system-unavailable",
                );
                return Ok(Classification::Decided(None));
            }
            Classification::Uncertain(reason) => {
                recursive_rational_uncertain!("system", reason);
            }
        };
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
            eprintln!(
                "algebraic chord/rational stage=system-complete incidence-degree={} field-depth={}",
                system.incidence.len().saturating_sub(1),
                system.field.extension_depth(),
            );
        }
        let unit_domain = range == &CurveParameterRange2::unit();
        let strict_unit_crossing = if unit_domain {
            decided!(
                recursive_quadratic_polynomial_strict_unit_crossing(
                    &system.field,
                    &system.incidence
                ),
                Ok
            )
        } else {
            None
        };
        let mut certified_endpoint_roots = [false; 2];
        let (strict_unit_crossing, geometric_no_roots) = if !unit_domain
            || strict_unit_crossing.is_some()
        {
            (strict_unit_crossing, false)
        } else {
            use crate::policy::{classification_after_work, optional_predicate};
            let geometric_crossing = policy.bounded_exact_predicate_pass(|| -> CurveResult<
                Classification<(Option<BezierRecursiveQuadraticUnitCrossing2>, bool)>,
            > {
                let (predicate_chord, predicate_reversed) = self.smallest_incidence_support();
                let no_proof = Classification::Decided((None, false));
                let Some(predicate) = decided!(optional_predicate(
                    BezierAlgebraicChordSupportPredicate2::try_new(predicate_chord, policy)?
                ), Ok) else {
                    return Ok(no_proof);
                };
                let point_side = |point: Point2| -> CurveResult<Classification<Option<RealSign>>> {
                    let side = predicate.oriented_side(&CurvePoint2::from(point), policy)?;
                    Ok(optional_predicate(side.map(|side| match side {
                        crate::classify::LineSide::Left => RealSign::Positive,
                        crate::classify::LineSide::Right => RealSign::Negative,
                        crate::classify::LineSide::On => RealSign::Zero,
                    })))
                };
                let start_side = decided!(point_side(source.start().clone())?, Ok);
                let end_side = decided!(point_side(source.end().clone())?, Ok);
                // A finite endpoint on the supporting line is an incidence
                // root regardless of the other endpoint's sign or the signs
                // of the homogeneous controls. Mixed-weight major conics
                // retain this proof even when a convex-hull test is invalid.
                certified_endpoint_roots = [
                    start_side == Some(RealSign::Zero),
                    end_side == Some(RealSign::Zero),
                ];
                let (Some(weight_sign), Some(side_to_incidence_sign)) = (
                    system.source_weight_sign,
                    system.tangent_from_incidence_derivative_sign,
                ) else {
                    return Ok(no_proof);
                };
                let incidence_factor = product_sign(
                    product_sign(weight_sign, side_to_incidence_sign),
                    if predicate_reversed {
                        RealSign::Negative
                    } else {
                        RealSign::Positive
                    },
                );
                let point_sign = |point: Point2| -> CurveResult<Classification<Option<RealSign>>> {
                    Ok(point_side(point)?.map(|side| side.map(|s| product_sign(incidence_factor, s))))
                };
                let start_sign = start_side.map(|side| product_sign(incidence_factor, side));
                let end_sign = end_side.map(|side| product_sign(incidence_factor, side));
                #[cfg(test)]
                if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                    eprintln!(
                        "algebraic chord/rational geometric crossing stage=endpoints start={start_sign:?} end={end_sign:?} weight={weight_sign:?} side-factor={side_to_incidence_sign:?}"
                    );
                }
                let (Some(start_sign), Some(end_sign)) = (start_sign, end_sign) else {
                    return Ok(no_proof);
                };
                // Opposite endpoint signs prove one unit root only when the
                // incidence has degree at most two. Higher-degree curves can
                // cross three or more times and need complete root isolation.
                if system.incidence.len() <= 3
                    && strict_signs_are_opposite(Some(start_sign), Some(end_sign))
                {
                    let mut lower = Real::zero();
                    let mut upper = Real::one();
                    let mut lower_sign = start_sign;
                    for _ in 0..12 {
                        let midpoint = ((&lower + &upper) / Real::from(2_i8))?;
                        let Some(point) = decided!(optional_predicate(source.point_at_classified(&midpoint, policy)), Ok) else {
                            break;
                        };
                        let Some(midpoint_sign) = decided!(point_sign(point)?, Ok) else {
                            break;
                        };
                        match midpoint_sign {
                            RealSign::Zero => {
                                lower = midpoint.clone();
                                upper = midpoint;
                                break;
                            }
                            sign if sign == lower_sign => {
                                lower = midpoint;
                                lower_sign = sign;
                            }
                            _ => upper = midpoint,
                        }
                    }
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "algebraic-chord-rational-crossing",
                        "geometric-endpoint-sides",
                    );
                    return Ok(Classification::Decided((
                        Some(BezierRecursiveQuadraticUnitCrossing2 {
                            start_sign,
                            end_sign,
                            leading_sign: None,
                            lower,
                            upper,
                        }),
                        false,
                    )));
                }
                let uniform_control_sign = match (start_sign, end_sign) {
                    (RealSign::Positive, RealSign::Positive) => RealSign::Positive,
                    (RealSign::Negative, RealSign::Negative) => RealSign::Negative,
                    _ => return Ok(no_proof),
                };
                // A pole-free denominator can still have Bernstein weights of
                // opposite signs. A common strict sign certifies that the
                // affine control hull encloses the rational image.
                if decided!(optional_predicate(source.control_weight_sign()), Ok).is_none() {
                    return Ok(no_proof);
                }
                let mut control_hull_is_disjoint = true;
                let Some(controls) = decided!(crate::policy::optional_predicate(source.project_affine_controls()), Ok) else { return Ok(no_proof); };
                let interior_control_count = controls.len().saturating_sub(2);
                for (_index, control) in controls.iter()
                    .enumerate()
                    .skip(1)
                    .take(interior_control_count)
                {
                    let sign = decided!(point_sign(control.clone())?, Ok);
                    #[cfg(test)]
                    if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                        eprintln!(
                            "algebraic chord/rational geometric crossing stage=control index={_index} sign={sign:?}"
                        );
                    }
                    match sign {
                        Some(sign) if sign == uniform_control_sign || sign == RealSign::Zero => {}
                        _ => {
                            control_hull_is_disjoint = false;
                            break;
                        }
                    }
                }
                // Every interior Bernstein basis function is nonnegative on the
                // closed unit interval, while the endpoint basis functions are
                // strictly positive in its interior. Strict same-sign endpoint
                // coefficients and same-sign-or-zero interior coefficients
                // therefore certify that the incidence has no unit root.
                if control_hull_is_disjoint {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "algebraic-chord-rational-crossing",
                        "geometric-control-hull-disjoint",
                    );
                    return Ok(Classification::Decided((None, true)));
                }
                Ok(no_proof)
            })?;
            let geometric_crossing = decided!(classification_after_work(geometric_crossing), Ok);
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                eprintln!(
                    "algebraic chord/rational stage=geometric-crossing result={} ",
                    geometric_crossing.0.is_some(),
                );
            }
            geometric_crossing
        };
        if geometric_no_roots {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-rational-kernel",
                "geometric-control-hull-disjoint",
            );
            return Ok(Classification::Decided(Some(
                BezierAlgebraicChordRationalIntersections2::Contacts(Vec::new()),
            )));
        }
        // Opposite certified endpoint signs are already an exact witness that
        // this incidence is not the zero polynomial. Reuse that witness rather
        // than signing every coefficient in a potentially deep retained field.
        let identically_zero = if strict_unit_crossing.is_some() {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-rational-collinearity",
                "strict-unit-crossing-nonzero",
            );
            Classification::Decided(false)
        } else {
            recursive_quadratic_polynomial_is_identically_zero(&system.incidence, policy)?
        };
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
            eprintln!(
                "algebraic chord/rational stage=collinearity-complete result={identically_zero:?}"
            );
        }
        if decided!(crate::policy::optional_predicate(identically_zero), Ok) == Some(true) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-rational-kernel",
                "collinear-before-projection",
            );
            let intersections = self.collinear_rational_intersections(
                source,
                range,
                excluded_source_parameter,
                policy,
            )?;
            return Ok(crate::policy::classification_after_work(
                intersections.map(Some),
            ));
        }
        let (candidates, strict_unit_crossing) = match system.parameters(
            range,
            strict_unit_crossing,
            certified_endpoint_roots,
            excluded_source_parameter,
            policy,
        )? {
            Classification::Decided(parameters) => parameters,
            Classification::Uncertain(reason) => {
                recursive_rational_uncertain!("parameter-isolation", reason);
            }
        };
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
            eprintln!(
                "algebraic chord/rational stage=parameters-complete candidates={} strict-unit-crossing={}",
                candidates.len(),
                strict_unit_crossing.is_some(),
            );
        }
        let mut contacts = decided!(
            crate::policy::classification_after_work(crate::storage::workspace(candidates.len())),
            Ok
        );
        for candidate in candidates {
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                eprintln!("algebraic chord/rational stage=candidate-begin");
            }
            if let Some(excluded) = excluded_source_parameter {
                match candidate.cmp_by_refinement(excluded, policy)? {
                    Classification::Decided(std::cmp::Ordering::Equal) => continue,
                    Classification::Decided(_) => {}
                    Classification::Uncertain(reason) => {
                        recursive_rational_uncertain!("excluded-parameter-order", reason);
                    }
                }
            }
            let parameter_order = |endpoint: &BezierRecursiveQuadraticProjectivePoint2| ->
             CurveResult<Classification<Option<std::cmp::Ordering>>> {
                if let Some(crossing) = strict_unit_crossing.as_ref() {
                    let affine = system.affine_parameter_axis_order(
                        endpoint,
                        self.data.parameter_axis.axis,
                        crossing,
                    );
                    let affine = optional_recursive_image(affine);
                    if !matches!(affine, Classification::Decided(None)) {
                        return Ok(affine);
                    }
                }
                if unit_domain {
                    return system.parameter_hull_axis_order(
                        source, &candidate, endpoint, self.data.parameter_axis.axis,
                    );
                }
                Ok(Classification::Decided(None))
            };
            let start_parameter_order = match system.start.as_ref() {
                Some(start) => decided!(parameter_order(start)?, Ok),
                None => None,
            };
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                eprintln!(
                    "algebraic chord/rational stage=start-parameter-order order={start_parameter_order:?}"
                );
            }
            let end_parameter_order = match system.end.as_ref() {
                Some(end) => decided!(parameter_order(end)?, Ok),
                None => None,
            };
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                eprintln!(
                    "algebraic chord/rational stage=end-parameter-order order={end_parameter_order:?}"
                );
            }
            let chord_location = match (start_parameter_order, end_parameter_order) {
                (Some(start_order), Some(end_order)) => {
                    let (start_order, end_order) = if self.data.parameter_axis.coordinate_increases
                    {
                        (start_order, end_order)
                    } else {
                        (start_order.reverse(), end_order.reverse())
                    };
                    match (start_order, end_order) {
                        (std::cmp::Ordering::Equal, _) => {
                            BezierRecursiveChordContactLocation2::Start
                        }
                        (_, std::cmp::Ordering::Equal) => BezierRecursiveChordContactLocation2::End,
                        (std::cmp::Ordering::Greater, std::cmp::Ordering::Less) => {
                            BezierRecursiveChordContactLocation2::Interior
                        }
                        _ => continue,
                    }
                }
                _ => {
                    // The native parameter hull is the hot finite-domain
                    // authority.  Only an overlapping endpoint falls back to
                    // the chord's canonical retained-point classifier; this
                    // avoids adjoining the selected root merely to create a
                    // transient Cartesian target point.
                    #[cfg(test)]
                    if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                        eprintln!("algebraic chord/rational stage=finite-point-begin");
                    }
                    let point = match rational_point_evidence_at_region_parameter(
                        source, &candidate, policy,
                    )? {
                        Classification::Decided(point) => point,
                        Classification::Uncertain(reason) => {
                            recursive_rational_uncertain!("finite-point-evidence", reason);
                        }
                    };
                    #[cfg(test)]
                    if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                        eprintln!("algebraic chord/rational stage=finite-parameter-begin");
                    }
                    // Strict outward axis separation is the cheapest complete
                    // finite-domain certificate. Overlapping boxes next
                    // consume construction-owned endpoint identity in a
                    // bounded pass; only both declines reach the complete
                    // retained-point comparison.
                    let bounds = policy.bounded_exact_predicate_pass(|| {
                        self.parameter_at_certified_support_point_by_local_evidence(
                            point.clone(),
                            policy,
                        )
                    })?;
                    #[cfg(test)]
                    if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                        eprintln!(
                            "algebraic chord/rational stage=finite-parameter-bounds result={bounds:?}"
                        );
                    }
                    let parameter = match bounds {
                        Classification::Decided(parameter) => parameter,
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            recursive_rational_uncertain!("finite-chord-parameter", reason);
                        }
                        Classification::Uncertain(_) => {
                            let bounded = policy.bounded_exact_predicate_pass(|| {
                                self.parameter_at_certified_point(point.clone(), policy)
                            })?;
                            match bounded {
                                Classification::Decided(parameter) => parameter,
                                Classification::Uncertain(reason)
                                    if reason.is_resource_failure() =>
                                {
                                    recursive_rational_uncertain!("finite-chord-parameter", reason);
                                }
                                Classification::Uncertain(_) => {
                                    match self.parameter_at_certified_point(point, policy)? {
                                        Classification::Decided(parameter) => parameter,
                                        Classification::Uncertain(reason) => {
                                            recursive_rational_uncertain!(
                                                "finite-chord-parameter",
                                                reason
                                            );
                                        }
                                    }
                                }
                            }
                        }
                    };
                    let Some(parameter) = parameter else {
                        continue;
                    };
                    match parameter.data {
                        BezierAlgebraicChordParameterStorage2::Endpoint {
                            at_end: false, ..
                        } => BezierRecursiveChordContactLocation2::Start,
                        BezierAlgebraicChordParameterStorage2::Endpoint {
                            at_end: true, ..
                        } => BezierRecursiveChordContactLocation2::End,
                        BezierAlgebraicChordParameterStorage2::Interior(_) => {
                            BezierRecursiveChordContactLocation2::Interior
                        }
                    }
                }
            };
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                eprintln!(
                    "algebraic chord/rational stage=location-complete location={chord_location:?}"
                );
            }
            let tangent_cross_sign =
                if let (Some(crossing), Some(weight_sign), Some(incidence_factor_sign)) = (
                    strict_unit_crossing.as_ref(),
                    system.source_weight_sign,
                    system.tangent_from_incidence_derivative_sign,
                ) {
                    // At a simple line-incidence root, differentiating the
                    // homogeneous incidence gives the rational tangent cross
                    // multiplied only by the target weight and positive chord
                    // projective factors. A unique strict unit crossing has
                    // derivative sign equal to its right-end sign.
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "algebraic-chord-rational-tangent",
                        "unit-crossing-derivative",
                    );
                    product_sign(
                        product_sign(crossing.end_sign, weight_sign),
                        incidence_factor_sign,
                    )
                } else {
                    match policy.strict_predicate_pass(|| {
                        recursive_projective_polynomial_sign_at_parameter(
                            &system.field,
                            &system.tangent_cross,
                            &candidate,
                            policy,
                        )
                    })? {
                        Classification::Decided(sign) => sign,
                        Classification::Uncertain(reason) => {
                            recursive_rational_uncertain!("tangent-cross", reason);
                        }
                    }
                };
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                eprintln!(
                    "algebraic chord/rational stage=tangent-complete sign={tangent_cross_sign:?}"
                );
            }
            let other_parameter = candidate.with_chord_rational_tangent_identity(
                self.clone(),
                source.clone(),
                tangent_cross_sign,
                chord_location,
            )?;
            let point_evidence = match rational_point_evidence_at_region_parameter(
                source,
                &other_parameter,
                policy,
            )? {
                Classification::Decided(point) => point,
                Classification::Uncertain(reason) => {
                    recursive_rational_uncertain!("point-evidence", reason);
                }
            };
            let chord_parameter = match chord_location {
                BezierRecursiveChordContactLocation2::Start => self.start_parameter(),
                BezierRecursiveChordContactLocation2::End => self.end_parameter(),
                BezierRecursiveChordContactLocation2::Interior => {
                    self.parameter_at_certified_interior_point(point_evidence.clone())?
                }
            };
            contacts.push(BezierAlgebraicChordRationalContact2 {
                chord_parameter,
                other_parameter,
                point: point_evidence,
                tangent_cross_sign,
            });
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                eprintln!("algebraic chord/rational stage=candidate-complete");
            }
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-chord-rational-kernel",
            "recursive-projective",
        );
        Ok(crate::policy::classification_after_work(
            Classification::Decided(Some(BezierAlgebraicChordRationalIntersections2::Contacts(
                contacts,
            ))),
        ))
    }

    /// Discharges a caller-owned endpoint contact on a pole-free conic span.
    /// The line incidence has a numerator of degree at most two. Its strict
    /// sign immediately inside the owned endpoint and at the opposite endpoint
    /// agrees only if there is no second root. A further simple root would
    /// reverse that sign; a further even root would require degree at least
    /// three. A double root at the owned endpoint itself is permitted.
    ///
    /// The caller must first certify that the whole finite range is pole-free.
    /// This sufficient proof uses local point bounds and the existing tangent
    /// certificate. A geometric decline leaves full isolation to the caller.
    /// A work or storage refusal ends the attempt, including a failure to
    /// retain the opposite endpoint or the zero-distance tangent source.
    /// A decided false leaves the remaining root count open.
    pub(in crate::bezier_offset) fn rational_endpoint_contact_is_complete(
        &self,
        source: &RationalBezier2,
        range: &CurveParameterRange2,
        owned: &CurveParameter2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        use crate::policy::optional_predicate;

        let attempt =
            policy.bounded_exact_predicate_pass(|| -> CurveResult<Classification<bool>> {
                let power = source.homogeneous_power_basis()?;
                if [&power.x_numerator, &power.y_numerator, &power.weight]
                    .into_iter()
                    .any(|coefficients| {
                        coefficients
                            .iter()
                            .skip(3)
                            .any(|coefficient| coefficient.zero_status() != ZeroKnowledge::Zero)
                    })
                {
                    return Ok(Classification::Decided(false));
                }
                let other = if decided!(
                    optional_predicate(owned.cmp_by_refinement(range.start(), policy)?),
                    Ok
                ) == Some(std::cmp::Ordering::Equal)
                {
                    range.end()
                } else if decided!(
                    optional_predicate(owned.cmp_by_refinement(range.end(), policy)?),
                    Ok
                ) == Some(std::cmp::Ordering::Equal)
                {
                    range.start()
                } else {
                    return Ok(Classification::Decided(false));
                };
                // Retain the refined authorities themselves: a bounded order
                // query intentionally declines a stored isolator that still
                // touches the other endpoint. Reusing the tighter envelopes
                // also certifies the subsequent interior sample's order.
                let (Some(owned), Some(other)) = (
                    decided!(
                        optional_predicate(owned.refined_for_finite_envelope(4, policy)?),
                        Ok
                    ),
                    decided!(
                        optional_predicate(other.refined_for_finite_envelope(4, policy)?),
                        Ok
                    ),
                ) else {
                    return Ok(Classification::Decided(false));
                };
                let direction = match decided!(other.cmp_by_refinement(&owned, policy)?, Ok) {
                    std::cmp::Ordering::Less => RealSign::Negative,
                    std::cmp::Ordering::Greater => RealSign::Positive,
                    _ => return Ok(Classification::Decided(false)),
                };
                let point = decided!(
                    rational_point_evidence_at_region_parameter(source, &other, policy)?,
                    Ok
                );
                let side = match decided!(
                    self.strict_oriented_side_by_local_interval_refinement(&point, policy)?,
                    Ok
                ) {
                    crate::classify::LineSide::Left => RealSign::Positive,
                    crate::classify::LineSide::Right => RealSign::Negative,
                    _ => return Ok(Classification::Decided(false)),
                };
                let parallel = source.parallel_left(Real::zero())?;
                let refined_range = CurveParameterRange2::new_validated(other, owned.clone());
                let interior = decided!(refined_range.strict_interior_scalar(policy)?, Ok);
                let terminal = CurveParameterRange2::new_validated(
                    BezierParameter2::Exact(interior).into(),
                    owned,
                );
                let tangent = decided!(
                    self.parallel_tangent_cross_sign_on_region_range(&parallel, &terminal, policy)?,
                    Ok
                );
                Ok(Classification::Decided(
                    tangent != RealSign::Zero && side == product_sign(tangent, direction),
                ))
            });
        let proof = attempt.unwrap_or_else(crate::policy::projection_failure);
        optional_predicate(proof).map(|complete| complete.unwrap_or(false))
    }

    /// Discovers exact incidence evidence covering the finite source range.
    /// Unit-domain fast paths may retain wider certified components; consumers
    /// clip their contacts and correspondences to the active operand domains.
    /// An excluded parameter names an already-certified contact owned by the caller.
    /// A refused contact list or stopped replay returns uncertainty even when
    /// clipping would have removed every remaining root.
    pub(crate) fn rational_intersections(
        &self,
        source: &RationalBezier2,
        range: &CurveParameterRange2,
        excluded_source_parameter: Option<&CurveParameter2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicChordRationalIntersections2>> {
        self.validate_policy(policy)?;
        decided!(self.consume_policy(policy), Ok);
        let unit = CurveParameterRange2::unit();
        let unit_covers_range = CurveParameterDomain2::new(&unit, None)
            .contains_finite_range(range, &policy.strict_counterpart())?;
        let finite_unit_source = decided!(crate::policy::optional_predicate(unit_covers_range), Ok)
            == Some(true)
            && matches!(
                decided!(
                    crate::policy::optional_predicate(source.denominator_sign(&unit)),
                    Ok
                ),
                Some(RealSign::Positive | RealSign::Negative)
            );
        if !finite_unit_source {
            match polynomial_is_nonzero_on_parameter_range(
                &source.homogeneous_power_basis()?.weight,
                range,
                &policy.strict_counterpart(),
            )? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        if let Some(owned) = excluded_source_parameter
            && decided!(
                self.rational_endpoint_contact_is_complete(source, range, owned, policy),
                Ok
            )
        {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-rational-kernel",
                "conic-owned-endpoint-complete",
            );
            return Ok(Classification::Decided(
                BezierAlgebraicChordRationalIntersections2::Contacts(Vec::new()),
            ));
        }
        if !finite_unit_source {
            return Ok(
                match self.recursive_projective_rational_intersections(
                    source,
                    range,
                    excluded_source_parameter,
                    policy,
                )? {
                    Classification::Decided(Some(intersections)) => {
                        Classification::Decided(intersections)
                    }
                    Classification::Decided(None) => {
                        Classification::Uncertain(UncertaintyReason::Unsupported)
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                },
            );
        }
        if excluded_source_parameter.is_none()
            && let Some(intersections) = decided!(
                self.exact_linear_rational_intersections(source, policy)?,
                Ok
            )
        {
            return Ok(Classification::Decided(intersections));
        }
        // A represented parameter can still contain arbitrary exact values.
        // Reuse its certified incidence as a polynomial factor before circle
        // reconstruction asks a freshly solved point to prove endpoint equality.
        if excluded_source_parameter
            .and_then(CurveParameter2::scalar)
            .is_some()
            && let Some(intersections) = decided!(
                crate::policy::optional_specialization(policy.strict_predicate_pass(|| {
                    self.recursive_projective_rational_intersections(
                        source,
                        range,
                        excluded_source_parameter,
                        policy,
                    )
                })?),
                Ok
            )
        {
            return Ok(Classification::Decided(intersections));
        }
        // Diagonal fiber deflation needs a univariate algebraic root. Other
        // retained locations still participate in general contact ownership.
        let selected =
            match excluded_source_parameter.and_then(CurveParameter2::as_bezier_parameter) {
                Some(BezierParameter2::Algebraic(parameter)) => Some(parameter.clone()),
                None if excluded_source_parameter.is_none() => {
                    decided!(
                        crate::policy::optional_specialization(
                            self.algebraic_endpoint_parameter(policy)?
                        ),
                        Ok
                    )
                }
                Some(BezierParameter2::Exact(_)) | None => None,
            };
        if let Some(parameter) = selected {
            match self.source_related_intersections(
                source,
                &parameter,
                excluded_source_parameter.is_none(),
                policy,
            )? {
                Classification::Decided(
                    BezierAlgebraicChordRationalIntersections2::NotSourceRelated
                    | BezierAlgebraicChordRationalIntersections2::DegenerateProjection,
                )
                | Classification::Uncertain(UncertaintyReason::Unsupported) => {}
                intersections => return Ok(intersections),
            }
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record("hypercurve", "algebraic-chord-pair", "general-rational");
        if let Some(line) = self.support_line(policy)? {
            if let Some(intersections) = decided!(
                crate::policy::classify_resource_errors(
                    self.exact_line_retained_circle_intersections(
                        &line,
                        source,
                        excluded_source_parameter,
                        policy,
                    )
                )?,
                Ok
            ) {
                return Ok(Classification::Decided(intersections));
            }
            let line_relation = source.relation_to_line_with_contacts(&line, policy);
            let line_contacts = match line_relation {
                Classification::Decided(
                    BezierLineContactRelation::ControlHullDisjoint { .. }
                    | BezierLineContactRelation::NoContact,
                ) => Vec::new(),
                Classification::Decided(BezierLineContactRelation::OnSupportingLine) => {
                    return self.collinear_rational_intersections(
                        source,
                        &unit,
                        excluded_source_parameter,
                        policy,
                    );
                }
                Classification::Decided(BezierLineContactRelation::Contacts { contacts }) => {
                    contacts
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let mut tangent_sign = source.line_contact_tangent_signs(&line, policy);
            let mut contacts = decided!(
                crate::policy::classification_after_work(crate::storage::workspace(
                    line_contacts.len()
                )),
                Ok
            );
            for contact in line_contacts {
                let source_parameter = contact.parameter().clone();
                if let Some(excluded) = excluded_source_parameter {
                    match excluded.cmp_by_refinement(&source_parameter.clone().into(), policy)? {
                        Classification::Decided(std::cmp::Ordering::Equal) => continue,
                        Classification::Decided(_) => {}
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                let point = decided!(
                    rational_point_evidence_at_parameter(source, &source_parameter, policy,)?,
                    Ok
                );
                let chord_parameter =
                    match self.parameter_at_certified_point(point.clone(), policy)? {
                        Classification::Decided(Some(parameter)) => parameter,
                        Classification::Decided(None) => continue,
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    };
                let tangent_cross_sign = decided!(tangent_sign(&contact)?, Ok);
                contacts.push(BezierAlgebraicChordRationalContact2 {
                    chord_parameter,
                    other_parameter: CurveParameter2::from(source_parameter),
                    point,
                    tangent_cross_sign,
                });
            }
            return Ok(crate::policy::decided_after_work(
                BezierAlgebraicChordRationalIntersections2::Contacts(contacts),
            ));
        }
        match self.recursive_projective_rational_intersections(
            source,
            &CurveParameterRange2::unit(),
            excluded_source_parameter,
            policy,
        )? {
            Classification::Decided(Some(intersections)) => {
                Ok(Classification::Decided(intersections))
            }
            Classification::Decided(None) => {
                Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Reuses finite chord replay when the rational source has the identical
    /// normalized affine parameter. Preserve isolated endpoints and oriented
    /// overlaps. Adjacency belongs to the region consumer. Reserve a single
    /// result slot only for a nonempty intersection. A geometric decline
    /// permits general incidence. Work or storage refusal ends this attempt.
    pub(crate) fn exact_linear_rational_intersections(
        &self,
        source: &RationalBezier2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierAlgebraicChordRationalIntersections2>>> {
        use crate::policy::{optional_predicate, optional_specialization};

        let line = Classification::Decided(source.exact_linear_parameterization_line());
        let Some(line) = decided!(optional_specialization(line), Ok) else {
            return Ok(Classification::Decided(None));
        };
        let chord = Self::try_new(
            line.start().clone().into(),
            line.end().clone().into(),
            policy,
        )?;
        let Some(chord) = decided!(optional_predicate(chord), Ok) else {
            return Ok(Classification::Decided(None));
        };
        let one_sided = policy
            .strict_predicate_pass(|| self.is_strictly_one_sided_of_exact_line(&line, policy))?;
        if decided!(optional_predicate(one_sided), Ok) == Some(true) {
            return Ok(Classification::Decided(Some(
                BezierAlgebraicChordRationalIntersections2::Contacts(Vec::new()),
            )));
        }
        let intersections = self.chord_intersections(&chord, policy)?;
        let Some(intersections) = decided!(optional_predicate(intersections), Ok) else {
            return Ok(Classification::Decided(None));
        };
        let retained = match intersections {
            BezierAlgebraicChordPairIntersection2::Disjoint => {
                BezierAlgebraicChordRationalIntersections2::Contacts(Vec::new())
            }
            BezierAlgebraicChordPairIntersection2::Contact(contact) => {
                let mut retained = decided!(crate::storage::workspace(1), Ok);
                let parameter = contact
                    .second_parameter
                    .exact_line_curve_parameter(policy)?;
                let Some(parameter) = decided!(optional_predicate(parameter), Ok) else {
                    return Ok(Classification::Decided(None));
                };
                let parameter = if let Some(parameter) = parameter.as_recursive_projective() {
                    // This contact owns the same tangent and finite-domain
                    // evidence as general rational replay. Keep it with the
                    // selected scalar so later corner operations can reuse
                    // the proof. A pre-existing specialized identity needs
                    // its complete kernel; never overwrite that evidence.
                    if parameter.data.identity.is_some() {
                        return Ok(Classification::Decided(None));
                    }
                    let location = if contact.first_parameter.is_endpoint_of(self, true) {
                        BezierRecursiveChordContactLocation2::Start
                    } else if contact.first_parameter.is_endpoint_of(self, false) {
                        BezierRecursiveChordContactLocation2::End
                    } else {
                        BezierRecursiveChordContactLocation2::Interior
                    };
                    CurveParameter2::from_recursive_projective(
                        parameter.clone().with_chord_rational_tangent_identity(
                            self.clone(),
                            source.clone(),
                            contact.tangent_cross_sign,
                            location,
                        )?,
                    )
                } else {
                    parameter
                };
                retained.push(BezierAlgebraicChordRationalContact2 {
                    chord_parameter: contact.first_parameter,
                    other_parameter: parameter,
                    point: contact.point,
                    tangent_cross_sign: contact.tangent_cross_sign,
                });
                BezierAlgebraicChordRationalIntersections2::Contacts(retained)
            }
            BezierAlgebraicChordPairIntersection2::Overlap(overlap) => {
                let mut retained = decided!(crate::storage::workspace(1), Ok);
                let mut parameters = [None, None];
                for (index, parameter) in overlap.second_range.iter().enumerate() {
                    let mapped = parameter.exact_line_curve_parameter(policy)?;
                    let Some(mapped) = decided!(optional_predicate(mapped), Ok) else {
                        return Ok(Classification::Decided(None));
                    };
                    parameters[index] = Some(mapped);
                }
                let [start, end] = parameters.map(|p| p.expect("two overlap boundaries"));
                retained.push(BezierAlgebraicChordRationalOverlap2 {
                    chord: self.clone(),
                    source: source.clone(),
                    chord_range: overlap.first_range,
                    source_range: CurveParameterRange2::new_validated(start, end),
                    orientation: overlap.orientation,
                });
                BezierAlgebraicChordRationalIntersections2::Overlaps(retained)
            }
        };
        Ok(Classification::Decided(Some(retained)))
    }
}

/// With P(t)=(2t,t²) and chord direction (2,−2), the signed determinant
/// is 2t²+4t. The caller owns the only unit contact at zero. Refusing
/// either record of either parallel must stop both the local proof and
/// the outer query before it can report an empty remainder.
#[cfg(test)]
#[test]
fn conic_owned_endpoint_storage() {
    use crate::storage::interrupt_owner;
    use crate::test_support::{check_rational_dispatch, decided_ok};
    use UncertaintyReason::StorageUnavailable;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source =
            RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 0), pt!(2, 1)], vec![r!(1); 3])
                .unwrap();
        let chord = decided_ok(BezierAlgebraicChord2::try_new(
            pt!(0, 0).into(),
            pt!(2, -2).into(),
            &policy,
        ));
        let range = CurveParameterRange2::unit();
        let owned = range.start();
        let proof = || chord.rational_endpoint_contact_is_complete(&source, &range, owned, &policy);
        let query = || chord.rational_intersections(&source, &range, Some(owned), &policy);
        for skip in 0..2 {
            for denied in [
                interrupt_owner::<BezierParallelSourceData2, _>(skip, None, proof),
                interrupt_owner::<BezierParallelData2, _>(skip, None, proof),
            ] {
                assert_eq!(denied, Classification::Uncertain(StorageUnavailable));
            }
            for denied in [
                interrupt_owner::<BezierParallelSourceData2, _>(skip, None, query),
                interrupt_owner::<BezierParallelData2, _>(skip, None, query),
            ] {
                assert!(matches!(
                    denied,
                    Ok(Classification::Uncertain(StorageUnavailable))
                ));
            }
        }
        assert_eq!(proof(), Classification::Decided(true));
        assert!(
            matches!(decided_ok(check_rational_dispatch((11,40), query)),
                BezierAlgebraicChordRationalIntersections2::Contacts(contacts) if contacts.is_empty()
            )
        );
    }
}
