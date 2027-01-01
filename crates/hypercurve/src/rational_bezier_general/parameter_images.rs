//! Exact parameter images between rational Bezier charts.
//!
//! Overlap correspondences, conic parameter maps and rational map image
//! polynomials name one curve's parameter on another curve's chart without
//! materializing a global projection unless a candidate requires it.

use super::*;
use crate::policy::{
    classification_after_work, optional_coordinate_proof, optional_predicate, polynomial_proof,
};

/// Construct the full unit-to-unit overlap after image equality has been established. Both
/// endpoints are included and reversal exchanges the second range endpoints.
pub(super) fn complete_rational_bezier_image_overlap(
    reversed: bool,
) -> Classification<RationalBezierSharedComponentReplay> {
    Classification::Decided(RationalBezierSharedComponentReplay::Overlap(
        RationalBezierIntersectionOverlap2 {
            first_range: BezierParameterRange2::from_exact(Real::zero(), Real::one()),
            second_range: if reversed {
                BezierParameterRange2::from_exact(Real::one(), Real::zero())
            } else {
                BezierParameterRange2::from_exact(Real::zero(), Real::one())
            },
            orientation: if reversed {
                CurveOverlapOrientation2::Reversed
            } else {
                CurveOverlapOrientation2::Same
            },
            endpoint_inclusion: [true, true],
        },
    ))
}

/// Apply the endpoint-preserving or endpoint-exchanging fractional linear correspondence in
/// the requested direction, restricted to the target range.
pub(super) fn endpoint_projective_parameter_image(
    parameter: &BezierParameter2,
    second_to_first_scale: &Real,
    reversed: bool,
    first_to_second: bool,
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    let (numerator, denominator) = endpoint_projective_parameter_coefficients(
        second_to_first_scale,
        reversed,
        first_to_second,
    );
    projective_parameter_image(parameter, &numerator, &denominator, range, policy)
}

/// Return ascending linear numerator and denominator coefficients for the endpoint chart
/// change. The endpoint-exchanging map is its own inverse.
pub(super) fn endpoint_projective_parameter_coefficients(
    second_to_first_scale: &Real,
    reversed: bool,
    first_to_second: bool,
) -> ([Real; 2], [Real; 2]) {
    let one = Real::one();
    let zero = Real::zero();
    match (reversed, first_to_second) {
        (false, true) => (
            [zero, one.clone()],
            [second_to_first_scale.clone(), &one - second_to_first_scale],
        ),
        (false, false) => (
            [Real::zero(), second_to_first_scale.clone()],
            [one.clone(), second_to_first_scale - &one],
        ),
        (true, _) => (
            [
                second_to_first_scale.clone(),
                -second_to_first_scale.clone(),
            ],
            [second_to_first_scale.clone(), &one - second_to_first_scale],
        ),
    }
}

/// Transport a selected parameter between two retained ranges, clipping to the destination.
/// Without scalar range endpoints this construction reports unsupported.
pub(super) fn range_projective_parameter_image(
    parameter: &BezierParameter2,
    first_range: &BezierParameterRange2,
    second_range: &BezierParameterRange2,
    second_to_first_scale: &Real,
    reversed: bool,
    first_to_second: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    let Some((numerator, denominator)) = range_projective_parameter_coefficients(
        first_range,
        second_range,
        second_to_first_scale,
        reversed,
        first_to_second,
    ) else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let target_range = if first_to_second {
        second_range
    } else {
        first_range
    };
    projective_parameter_image(
        parameter,
        &numerator,
        &denominator,
        &CurveParameterRange2::from_bezier_range(target_range.clone()),
        policy,
    )
}

/// Conjugate the chart map by the two affine range changes. Exchange target endpoints for
/// reversed traversal and invert the fractional linear pair for reverse transport.
pub(super) fn range_projective_parameter_coefficients(
    first_range: &BezierParameterRange2,
    second_range: &BezierParameterRange2,
    second_to_first_scale: &Real,
    reversed: bool,
    first_to_second: bool,
) -> Option<([Real; 2], [Real; 2])> {
    let (Some(first_start), Some(first_end)) =
        (first_range.start().scalar(), first_range.end().scalar())
    else {
        return None;
    };
    let (second_start, second_end) = if reversed {
        (second_range.end().scalar(), second_range.start().scalar())
    } else {
        (second_range.start().scalar(), second_range.end().scalar())
    };
    let (Some(second_start), Some(second_end)) = (second_start, second_end) else {
        return None;
    };
    let second_span = second_end - second_start;
    let denominator = [
        second_to_first_scale * first_end - first_start,
        Real::one() - second_to_first_scale,
    ];
    let aligned_numerator = if reversed {
        [second_to_first_scale * first_end, -second_to_first_scale]
    } else {
        [-first_start.clone(), Real::one()]
    };
    let numerator = [
        second_start * &denominator[0] + &second_span * &aligned_numerator[0],
        second_start * &denominator[1] + second_span * &aligned_numerator[1],
    ];
    Some(if first_to_second {
        (numerator, denominator)
    } else {
        let inverse_numerator = [numerator[0].clone(), -denominator[0].clone()];
        let inverse_denominator = [-numerator[1].clone(), denominator[1].clone()];
        (inverse_numerator, inverse_denominator)
    })
}

/// Compute the projective image, test finite membership in the destination range, then
/// promote an admitted image to a Bézier parameter.
pub(super) fn projective_parameter_image(
    parameter: &BezierParameter2,
    numerator: &[Real; 2],
    denominator: &[Real; 2],
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    let mapped = decided!(
        CurveParameter2::from(parameter.clone()).projective_image_unbounded(
            numerator,
            denominator,
            policy,
        )?,
        Ok
    );
    match CurveParameterDomain2::new(range, None).contains_finite_parameter(&mapped, policy)? {
        Classification::Decided(true) => mapped
            .promoted_bezier_parameter_complete(policy)
            .map(|result| result.map(Some)),
        Classification::Decided(false) => Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
    }
}

/// Recover a corresponding parameter on a known shared component using conic coordinates, a
/// polynomial graph, point incidence or a certified injective axis. Forward unresolved
/// decisions when these routes cannot select a parameter.
pub(super) fn overlap_parameter_on_curve(
    source: &RationalBezier2,
    target: &RationalBezier2,
    source_parameter: &BezierParameter2,
    mut unresolved: Option<UncertaintyReason>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    if let Some(reason) = unresolved.filter(|reason| reason.is_resource_failure()) {
        return Ok(Classification::Uncertain(reason));
    }
    let target_is_conic = if quadratic_conic_parameter_frame(target).is_some() {
        match target.implicit_quadratic_conic(policy) {
            Classification::Decided(Some(_)) => true,
            Classification::Decided(None) => false,
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => {
                unresolved = Some(reason);
                false
            }
        }
    } else {
        false
    };
    if target_is_conic {
        match conic_parameter_map(target, source, policy)? {
            Classification::Decided(parameter_map) => {
                let root = parameter_root_representation(source_parameter, policy)?;
                match conic_parameter_candidate(
                    &root.polynomial_coefficients,
                    (&parameter_map.primary.0, &parameter_map.primary.1),
                    policy,
                )? {
                    Classification::Decided(primary) => {
                        return conic_parameter_from_curve_parameter(
                            &parameter_map,
                            &primary,
                            &root.polynomial_coefficients,
                            source_parameter,
                            false,
                            policy,
                        );
                    }
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    Classification::Uncertain(reason) => unresolved = Some(reason),
                }
            }
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => unresolved = Some(reason),
        }
    }

    for axis in [Axis2::X, Axis2::Y] {
        let graph = match target.polynomial_graph(axis, policy)? {
            Classification::Decided(Some(graph)) => graph,
            Classification::Decided(None) => continue,
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => {
                unresolved = Some(reason);
                continue;
            }
        };
        let basis = source.homogeneous_power_basis()?;
        let (numerator, denominator) = decided!(graph.parameter_map(basis), Ok);
        let root = parameter_root_representation(source_parameter, policy)?;
        let candidate = match conic_parameter_candidate(
            &root.polynomial_coefficients,
            (&numerator, &denominator),
            policy,
        )? {
            Classification::Decided(candidate) => candidate,
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => {
                unresolved = Some(reason);
                continue;
            }
        };
        return conic_parameter_from_candidates(&[candidate], source_parameter, policy);
    }

    if let Some(parameter) = source_parameter.scalar() {
        match source.point_at_classified(parameter, policy) {
            Classification::Decided(point) => {
                return Ok(unique_point_incidence_parameter(target, &point, policy));
            }
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => unresolved = Some(reason),
        }
    }
    for axis in [Axis2::X, Axis2::Y] {
        if !decided!(target.has_certified_injective_axis_on(axis, policy), Ok) {
            continue;
        }
        match overlap_parameter_through_injective_axis(
            source,
            target,
            source_parameter,
            axis,
            policy,
        )? {
            Classification::Decided(parameter) => {
                return Ok(Classification::Decided(parameter));
            }
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => unresolved = Some(reason),
        }
    }
    Ok(Classification::Uncertain(
        unresolved.unwrap_or(UncertaintyReason::Unsupported),
    ))
}

/// Map the source to the chosen coordinate and isolate its target preimages on the unit
/// interval. The caller supplies injectivity. Recheck coordinates to remove conjugates and
/// detect competing matches. A comparison refusal stops the search even
/// when a previous candidate matched.
pub(super) fn overlap_parameter_through_injective_axis(
    source: &RationalBezier2,
    target: &RationalBezier2,
    source_parameter: &BezierParameter2,
    axis: Axis2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    let source_basis = source.homogeneous_power_basis()?;
    let source_coordinate = match axis {
        Axis2::X => &source_basis.x_numerator,
        Axis2::Y => &source_basis.y_numerator,
    };
    let source_root = parameter_root_representation(source_parameter, policy)?;
    let coordinate_image = hypersolve::transform_algebraic_root_rational_image(
        &source_root,
        source_coordinate,
        &source_basis.weight,
        policy.predicate_policy(),
    );
    if coordinate_image.status != AlgebraicRootRationalImageStatus::Transformed {
        return Ok(Classification::Uncertain(rational_image_blocker(
            &coordinate_image.status,
        )));
    }
    let Some(coordinate_image) = coordinate_image.representation.as_ref() else {
        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
    };

    let target_basis = target.homogeneous_power_basis()?;
    let target_coordinate = match axis {
        Axis2::X => &target_basis.x_numerator,
        Axis2::Y => &target_basis.y_numerator,
    };
    let (preimage_coefficients, _) = decided!(
        rational_map_preimage_polynomial(
            &coordinate_image.polynomial_coefficients,
            target_coordinate,
            &target_basis.weight,
        ),
        Ok
    );
    let polynomial = match BezierParameterPolynomial::try_new_power_basis_with_policy(
        preimage_coefficients,
        policy,
    ) {
        Ok(Classification::Decided(polynomial)) => polynomial,
        Ok(Classification::Uncertain(reason)) => {
            return Ok(Classification::Uncertain(reason));
        }
        Err(CurveError::InvalidBezierPolynomial) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        Err(error) => return Err(error),
    };
    let parameters = decided!(
        polynomial.isolate_unit_interval_roots_with_policy(policy)?,
        Ok
    );
    let mut matched = None;
    let mut unresolved = false;
    for parameter in parameters {
        let Some(replay) = target.candidate_point_replay(&parameter, policy)? else {
            unresolved = true;
            continue;
        };
        let candidate_coordinate = match axis {
            Axis2::X => &replay.x,
            Axis2::Y => &replay.y,
        };
        match decided!(
            algebraic_coordinates_equal(coordinate_image, candidate_coordinate, policy),
            Ok
        ) {
            Some(true) if matched.is_none() => matched = Some(parameter),
            Some(true) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
            Some(false) => {}
            None => unresolved = true,
        }
    }
    if let Some(parameter) = matched {
        return match parameter.promote_represented_exact_point_with_policy(policy)? {
            Classification::Decided(parameter) => Ok(Classification::Decided(Some(parameter))),
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        };
    }
    Ok(if unresolved {
        Classification::Uncertain(UncertaintyReason::Predicate)
    } else {
        Classification::Decided(None)
    })
}

/// Form the ascending coefficients of both DⁿP(N/D) and Dⁿ. Graph
/// containment uses both sides and root isolation uses the numerator.
/// Keep the original denominator guard even after cancellation.
/// Empty input has no degree. A refused row withholds both outputs.
pub(super) fn rational_map_preimage_polynomial(
    image_polynomial: &[Real],
    numerator: &[Real],
    denominator: &[Real],
) -> Classification<(Vec<Real>, Vec<Real>)> {
    let Some(degree) = image_polynomial.len().checked_sub(1) else {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    };
    let numerator_powers = decided!(power_polynomial_sequence(numerator, degree));
    let mut denominator_powers = decided!(power_polynomial_sequence(denominator, degree));
    let mut preimage = decided!(crate::storage::singleton(Real::zero()));
    for (power, coefficient) in image_polynomial.iter().enumerate() {
        decided!(decided_after_work(()));
        let term = decided!(quotient::product(
            &numerator_powers[power],
            &denominator_powers[degree - power],
        ));
        decided!(quotient::extend(&mut preimage, term.len()));
        add_scaled_power_polynomial(&mut preimage, &term, coefficient);
    }
    let weight = denominator_powers
        .pop()
        .expect("the sequence includes the zeroth power");
    decided_after_work((preimage, weight))
}

/// Homogeneous conic coordinates and a primary rational parameter map for one source curve in
/// the conic control frame.
pub(super) struct ConicParameterMap2 {
    /// Localized numerator and denominator of the primary conic chart.
    pub(super) primary: (Vec<Real>, Vec<Real>),
    /// Three homogeneous coordinate polynomials for evaluating alternative charts at a
    /// primary pole.
    pub(super) coordinates: [Vec<Real>; 3],
    /// Origin of the conic parameter chart used to localize the homogeneous map.
    pub(super) range_start: Real,
    /// Signed chart width used when converting a source parameter to local coordinates.
    pub(super) range_span: Real,
}

/// One rational chart over a fixed defining polynomial, with lazy image and quotient-ring
/// evidence shared across its selected source roots.
pub(super) struct ConicParameterCandidate2 {
    /// Retained solver map for constructing an image or excluding a target interval.
    pub(super) map: AlgebraicRootRationalMap,
    /// Image equations and isolators for the source row owned by the map.
    pub(super) cache: ConicImageCache2,
}

/// Proofs shared by selections of one source polynomial under a fixed
/// rational chart. A different equation needs an independent cache even
/// if its isolating interval overlaps a previous one.
#[derive(Default)]
pub(super) struct ConicImageCache2 {
    /// A completed equation for the candidate images before selecting a root.
    pub(super) image_polynomial: OnceLock<BezierParameterPolynomial>,
    /// A completed unit-root inventory, possibly empty. A failed isolation
    /// leaves this slot available for another attempt with more resources.
    pub(super) image_parameters: OnceLock<Vec<BezierParameter2>>,
    /// Optional multiplication matrices for the numerator and denominator in the source
    /// quotient ring.
    pub(super) quotient_matrices: OnceLock<Option<QuotientRingRationalMapMatrices>>,
    /// Global determinant coefficients materialized when the local Bernstein test certifies a
    /// single root.
    pub(super) quotient_power: OnceLock<Vec<Real>>,
}

/// Reuse completed chart evidence in every scope. For a cold slot,
/// keep budgeted work in the current selection only. This also lets
/// successive refinement attempts share a newly constructed determinant.
fn chart_proof_slot<'a, T>(shared: &'a OnceLock<T>, local: &'a OnceLock<T>) -> &'a OnceLock<T> {
    if hypersolve::work_budget::is_active() && shared.get().is_none() {
        local
    } else {
        shared
    }
}

/// Use the nondegenerate homogeneous control triangle to express the source curve in conic
/// coordinates. Retained source controls require the original chart origin and width.
/// Decline an absent, singular or undecided frame. Withhold the entire map if any
/// coordinate, intermediate or localized row cannot be reserved.
pub(super) fn conic_parameter_map(
    conic: &RationalBezier2,
    curve: &RationalBezier2,
    policy: &CurveContext,
) -> CurveResult<Classification<ConicParameterMap2>> {
    crate::policy::classify_result_with_work(|| {
        let Some((controls, uses_source_parameters)) = quadratic_conic_parameter_frame(conic)
        else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let first = homogeneous_control_vector(&controls[0]);
        let middle = homogeneous_control_vector(&controls[1]);
        let last = homogeneous_control_vector(&controls[2]);
        let lambda_0 = cross3(&middle, &last);
        if is_zero(&dot3(&first, &lambda_0), policy) != Some(false) {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        let lambda_1 = cross3(&last, &first);
        let lambda_2 = cross3(&first, &middle);
        let basis = curve.homogeneous_power_basis()?;
        let coordinate_0 = decided!(homogeneous_linear_form(basis, &lambda_0), Ok);
        let coordinate_1 = decided!(homogeneous_linear_form(basis, &lambda_1), Ok);
        let coordinate_2 = decided!(homogeneous_linear_form(basis, &lambda_2), Ok);
        let two = Real::from(2_i8);
        let twice_coordinate_2 = decided!(scale_power_polynomial(&coordinate_2, &two), Ok);
        let coordinate_sum = decided!(
            add_power_polynomials(
                &decided!(add_power_polynomials(&coordinate_0, &coordinate_1), Ok),
                &coordinate_2,
            ),
            Ok
        );
        let right_numerator = decided!(
            add_power_polynomials(&coordinate_1, &twice_coordinate_2),
            Ok
        );
        let (range_start, span) = if uses_source_parameters {
            let range = conic.source_parameter_range();
            (range.start().clone(), range.end() - range.start())
        } else {
            // The current controls already use local parameters, including after
            // reversal or subdivision. Keep both primary and fallback maps local.
            (Real::zero(), Real::one())
        };
        let primary = decided!(
            local_parameter_map(
                &right_numerator,
                &decided!(scale_power_polynomial(&coordinate_sum, &two), Ok),
                &range_start,
                &span,
            ),
            Ok
        );
        Ok(Classification::Decided(ConicParameterMap2 {
            primary,
            coordinates: [coordinate_0, coordinate_1, coordinate_2],
            range_start,
            range_span: span,
        }))
    })
}

/// Try the primary conic chart, then localize two alternative charts when needed. A certified
/// disjoint primary image excludes an algebraic parameter from the target range.
/// A resource failure terminates the search even if a previous chart had a pole.
pub(super) fn conic_parameter_from_curve_parameter(
    parameter_map: &ConicParameterMap2,
    primary_candidate: &ConicParameterCandidate2,
    source_polynomial: &[Real],
    curve_parameter: &BezierParameter2,
    prefer_exact_image_polynomial: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    if prefer_exact_image_polynomial {
        match real_coefficient_rational_image_parameter(curve_parameter, primary_candidate, policy)?
        {
            Classification::Decided(Some(parameter)) => {
                return Ok(Classification::Decided(Some(parameter)));
            }
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Decided(None) | Classification::Uncertain(_) => {}
        }
    }
    let primary = conic_parameter_from_candidates(
        std::slice::from_ref(primary_candidate),
        curve_parameter,
        policy,
    )?;
    let primary_absent = match primary {
        Classification::Decided(Some(parameter)) => {
            return Ok(Classification::Decided(Some(parameter)));
        }
        // For an algebraic source, the retained image route reports `None`
        // only after proving the primary image is disjoint from the target
        // interval. Every nonsingular conic chart represents the same
        // parameter, so rebuilding the two fallback charts cannot recover an
        // in-range value. Exact-source evaluation also uses `None` for a
        // chart pole and must retain the fallback search below.
        Classification::Decided(None) if curve_parameter.scalar().is_none() => {
            return Ok(Classification::Decided(None));
        }
        Classification::Decided(None) => true,
        Classification::Uncertain(reason) if reason.is_resource_failure() => {
            return Ok(Classification::Uncertain(reason));
        }
        Classification::Uncertain(_) => false,
    };

    let [coordinate_0, coordinate_1, coordinate_2] = &parameter_map.coordinates;
    let two = Real::from(2_i8);
    let twice_coordinate_0 = decided!(scale_power_polynomial(coordinate_0, &two), Ok);
    let twice_coordinate_2 = decided!(scale_power_polynomial(coordinate_2, &two), Ok);
    let fallback_candidate_polynomials = [
        decided!(
            local_parameter_map(
                coordinate_1,
                &decided!(add_power_polynomials(&twice_coordinate_0, coordinate_1), Ok),
                &parameter_map.range_start,
                &parameter_map.range_span,
            ),
            Ok
        ),
        decided!(
            local_parameter_map(
                &twice_coordinate_2,
                &decided!(add_power_polynomials(coordinate_1, &twice_coordinate_2), Ok),
                &parameter_map.range_start,
                &parameter_map.range_span,
            ),
            Ok
        ),
    ];
    let mut fallback_candidates = decided!(
        crate::storage::workspace(fallback_candidate_polynomials.len()),
        Ok
    );
    for (numerator, denominator) in &fallback_candidate_polynomials {
        match conic_parameter_candidate(source_polynomial, (numerator, denominator), policy)? {
            Classification::Decided(candidate) => fallback_candidates.push(candidate),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    match conic_parameter_from_candidates(&fallback_candidates, curve_parameter, policy)? {
        Classification::Decided(Some(parameter)) => Ok(Classification::Decided(Some(parameter))),
        Classification::Decided(None) => Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) if primary_absent && !reason.is_resource_failure() => {
            Ok(Classification::Decided(None))
        }
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
    }
}

/// Search strict chart images for a finite unit parameter. Exact-source poles leave other
/// charts available. Algebraic selections try progressively refined direct images before the
/// general image-root search. A resource failure stops both schedules before
/// another chart can replace the blocker with a value or an absence claim.
pub(super) fn conic_parameter_from_candidates(
    candidates: &[ConicParameterCandidate2],
    curve_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    // A conic parameter is retained construction evidence. Exhaust every
    // exact map and image-root path under STRICT; APPROXIMATE_512 may still
    // resolve later equality predicates, but it cannot select this scalar.
    let strict = policy.strict_counterpart();
    if curve_parameter.scalar().is_some() {
        // An implicit conic can meet the other curve's projective extension at
        // a parameter where one rational chart has a zero denominator. Try
        // every chart and treat a chart's exact pole as absence, not global
        // predicate uncertainty.
        let mut uncertain = None;
        for candidate in candidates {
            match real_coefficient_rational_image_parameter(curve_parameter, candidate, &strict)? {
                Classification::Decided(Some(parameter)) => {
                    return Ok(Classification::Decided(Some(parameter)));
                }
                Classification::Decided(None) => {}
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(reason) => uncertain = Some(reason),
            }
        }
        return Ok(uncertain.map_or(Classification::Decided(None), Classification::Uncertain));
    }

    let refinement_steps = [2, 4, 8, 16, 32, 64, 128];
    let mut certified_absent: Vec<bool> = decided!(crate::storage::defaults(candidates.len()), Ok);
    let mut refinement = BezierParameterRefinement2::new(curve_parameter, &strict);
    for max_refinement_steps in refinement_steps {
        let refined_curve_parameter = decided!(refinement.refine_to(max_refinement_steps)?, Ok);
        let root = parameter_root_representation(refined_curve_parameter, &strict)?;
        for (candidate_index, candidate) in candidates.iter().enumerate() {
            if certified_absent[candidate_index] {
                continue;
            }
            match rational_image_parameter(&root, candidate, &strict)? {
                Classification::Decided(Some(parameter)) => {
                    return Ok(Classification::Decided(Some(parameter)));
                }
                Classification::Decided(None) => certified_absent[candidate_index] = true,
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(_) => {}
            }
        }
        if certified_absent.iter().all(|absent| *absent) {
            return Ok(Classification::Decided(None));
        }
    }

    // The direct retained-root transform above is only an allocation-saving
    // schedule. Each unresolved chart now enters the one complete global
    // image authority exactly once; that authority owns all further source
    // refinement and correlated image-root selection.
    let mut uncertainty = None;
    for (candidate_index, candidate) in candidates.iter().enumerate() {
        if certified_absent[candidate_index] {
            continue;
        }
        match real_coefficient_rational_image_parameter(curve_parameter, candidate, &strict)? {
            Classification::Decided(Some(parameter)) => {
                return Ok(Classification::Decided(Some(parameter)));
            }
            Classification::Decided(None) => certified_absent[candidate_index] = true,
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => uncertainty = Some(reason),
        }
    }
    Ok(if certified_absent.iter().all(|absent| *absent) {
        Classification::Decided(None)
    } else {
        Classification::Uncertain(uncertainty.unwrap_or(UncertaintyReason::Predicate))
    })
}

/// Build an equation for the finite images before selecting any root.
/// An unavailable quotient norm permits interpolation. A refused row or
/// interrupted proof must stop before fallback or cache publication.
pub(super) fn rational_map_image_polynomial(
    source_polynomial: &[Real],
    numerator: &[Real],
    denominator: &[Real],
    policy: &CurveContext,
) -> Classification<Option<BezierParameterPolynomial>> {
    if let Some(coefficients) = decided!(quotient_ring_rational_map_image_polynomial(
        source_polynomial,
        numerator,
        denominator,
        policy,
    )) && let Some(polynomial) = decided!(optional_coordinate_proof(
        BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, policy)
    )) {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "conic-rational-image-fallback",
            "quotient-ring-resultant",
        );
        return Classification::Decided(Some(polynomial));
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "conic-rational-image-fallback",
        "sampled-bareiss-resultant",
    );
    let width = numerator.len().max(denominator.len());
    if source_polynomial.is_empty() || width == 0 {
        return Classification::Decided(None);
    }
    let mut samples = decided!(crate::storage::workspace(source_polynomial.len()));
    let mut relation = decided!(crate::storage::workspace(width));
    for sample in 0..source_polynomial.len() {
        decided!(decided_after_work(()));
        let value = Real::from(sample as u64);
        relation.clear();
        relation.extend(denominator.iter().map(|coefficient| coefficient * &value));
        relation.resize_with(width, Real::zero);
        for (index, coefficient) in relation.iter_mut().enumerate() {
            *coefficient = numerator.get(index).cloned().unwrap_or_else(Real::zero) - &*coefficient;
        }
        let report = match resultant_univariate_polynomials(
            source_polynomial,
            &relation,
            RATIONAL_INTERSECTION_RESULTANT_PRECISION,
        ) {
            Ok(report) => report,
            Err(hypersolve::UnivariateResultantError::StorageUnavailable) => {
                return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
            }
            Err(_) => return decided_after_work(None),
        };
        // Cancellation of high powers changes the trimmed resultant's
        // scale. Every node must use the same nominal relation degree.
        let Some(resultant) = report.into_resultant_with_right_degree(width - 1) else {
            return decided_after_work(None);
        };
        samples.push(resultant);
    }
    let coefficients =
        decided!(hypersolve::curve_resultant::interpolate_integer_node_samples(&samples));
    optional_coordinate_proof(BezierParameterPolynomial::try_new_power_basis_with_policy(
        coefficients,
        policy,
    ))
}

/// Trim det(M_N−y M_D) under the supplied policy. A missing norm or
/// unresolved degree permits the sampled route. Preserve resource failures.
pub(super) fn quotient_ring_rational_map_image_polynomial(
    source: &[Real],
    numerator: &[Real],
    denominator: &[Real],
    policy: &CurveContext,
) -> Classification<Option<Vec<Real>>> {
    let Some(matrices) = decided!(classification_after_work(polynomial_proof(
        quotient_ring_rational_map_matrices(source, numerator, denominator)
    ))) else {
        return Classification::Decided(None);
    };
    let Some(power) = decided!(determinant_linear_power_polynomial(&matrices)) else {
        return Classification::Decided(None);
    };
    optional_predicate(trim_power_polynomial(power, policy))
}

/// Expand det(A−yB) over column subsets using row-major square inputs.
/// A malformed pencil or an unsupported mask width declines the method.
/// Reserve the 2ⁿ table and each partial polynomial before use.
fn determinant_linear_power_polynomial(
    matrices: &QuotientRingRationalMapMatrices,
) -> Classification<Option<Vec<Real>>> {
    let degree = matrices.degree;
    let constants = &matrices.numerator;
    let negative_linear_coefficients = &matrices.denominator;
    if degree >= usize::BITS as usize
        || constants.len() != degree * degree
        || negative_linear_coefficients.len() != degree * degree
    {
        return Classification::Decided(None);
    }
    // The determinant of multiplication by n(x) - y*d(x) in R[x]/(source)
    // is its exact norm, hence the required resultant up to one nonzero scale.
    // Subset expansion visits each partial column set once and keeps the matrix
    // entries as linear polynomials in y.
    let state_count = 1_usize << degree;
    let mut partials = decided!(crate::storage::defaults(state_count));
    partials[0] = Some(decided!(crate::storage::singleton(Real::one())));
    for mask in 0..state_count {
        decided!(crate::policy::poll_work());
        let row = mask.count_ones() as usize;
        if row == degree {
            continue;
        }
        let Some(partial) = partials[mask].take() else {
            continue;
        };
        for column in 0..degree {
            let column_bit = 1_usize << column;
            if mask & column_bit != 0 {
                continue;
            }
            let entry_index = row * degree + column;
            let negative = (mask >> (column + 1)).count_ones() % 2 != 0;
            let slot = &mut partials[mask | column_bit];
            let next = if let Some(next) = slot {
                next
            } else {
                let mut coefficients = decided!(crate::storage::workspace(partial.len() + 1));
                coefficients.resize(partial.len() + 1, Real::zero());
                slot.insert(coefficients)
            };
            for (power, coefficient) in partial.iter().enumerate() {
                let constant = coefficient * &constants[entry_index];
                let linear = coefficient * &negative_linear_coefficients[entry_index];
                if negative {
                    next[power] -= constant;
                    next[power + 1] += linear;
                } else {
                    next[power] += constant;
                    next[power + 1] -= linear;
                }
            }
        }
    }
    decided_after_work(partials.pop().flatten())
}

/// For quotient degree at most six, refine the source and test rational enclosures with local
/// Bernstein signs. A single variation with nonzero endpoint signs selects one root. Outer
/// None leaves the general image search available.
pub(super) fn locally_certified_rational_image_parameter(
    source_parameter: &BezierParameter2,
    map: &AlgebraicRootRationalMap,
    cache: &ConicImageCache2,
    policy: &CurveContext,
) -> CurveResult<Option<Classification<Option<BezierParameter2>>>> {
    let local_quotient_matrices = OnceLock::new();
    let quotient_matrices_slot =
        chart_proof_slot(&cache.quotient_matrices, &local_quotient_matrices);
    let matrices = if let Some(matrices) = quotient_matrices_slot.get() {
        matrices
    } else {
        let BezierParameter2::Algebraic(source) = source_parameter else {
            return Ok(None);
        };
        let matrices =
            match classification_after_work(polynomial_proof(quotient_ring_rational_map_matrices(
                source.polynomial().coefficients(),
                map.numerator_coefficients(),
                map.denominator_coefficients(),
            ))) {
                Classification::Decided(matrices) => matrices,
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            };
        quotient_matrices_slot.get_or_init(|| matrices)
    };
    let Some(matrices) = matrices else {
        return Ok(None);
    };
    // Interval subset expansion is exponential in the quotient degree and
    // repeatedly reduces widening dyadic rationals. Above degree six the
    // shared exact determinant/image-root authority is both smaller-work and
    // complete, so do not attempt this local accelerator first.
    if matrices.degree > 6 {
        return Ok(None);
    }
    let local_quotient_power = OnceLock::new();
    let quotient_power_slot = chart_proof_slot(&cache.quotient_power, &local_quotient_power);
    let mut refinement = BezierParameterRefinement2::new(source_parameter, policy);
    for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256] {
        let refined = match refinement.refine_to(refinement_steps)? {
            Classification::Decided(parameter) => parameter,
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
            Classification::Uncertain(_) => return Ok(None),
        };
        let source_interval = match refined.known_interval_with_policy(policy)? {
            Classification::Decided(interval) => RealInterval {
                lower: interval.start().clone(),
                upper: interval.end().clone(),
            },
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
            Classification::Uncertain(_) => continue,
        };
        let Some(image_interval) = evaluate_rational_map_interval(
            map.numerator_coefficients(),
            map.denominator_coefficients(),
            &source_interval,
        ) else {
            continue;
        };
        if compare_reals(&image_interval.upper, &Real::zero(), policy) == Some(Ordering::Less)
            || compare_reals(&image_interval.lower, &Real::one(), policy) == Some(Ordering::Greater)
        {
            return Ok(Some(Classification::Decided(None)));
        }
        if !matches!(
            compare_reals(&image_interval.lower, &Real::zero(), policy),
            Some(Ordering::Greater | Ordering::Equal)
        ) || !matches!(
            compare_reals(&image_interval.upper, &Real::one(), policy),
            Some(Ordering::Less | Ordering::Equal)
        ) || compare_reals(&image_interval.lower, &image_interval.upper, policy)
            != Some(Ordering::Less)
        {
            continue;
        }

        let enclosure_precision = match refinement_steps {
            0..=4 => -4,
            5..=8 => -6,
            9..=16 => -8,
            17..=32 => -12,
            33..=64 => -16,
            65..=128 => -24,
            _ => -32,
        };
        let Some(lower_enclosure) = image_interval
            .lower
            .certified_rational_interval(enclosure_precision)
        else {
            continue;
        };
        let Some(upper_enclosure) = image_interval
            .upper
            .certified_rational_interval(enclosure_precision)
        else {
            continue;
        };
        let lower = if lower_enclosure[0] < HyperRational::zero() {
            HyperRational::zero()
        } else {
            lower_enclosure[0].clone()
        };
        let upper = if upper_enclosure[1] > HyperRational::one() {
            HyperRational::one()
        } else {
            upper_enclosure[1].clone()
        };
        if lower >= upper {
            continue;
        }

        // Localize `det(M_N - u M_D)` to the rational target enclosure and
        // propagate certified dyadic coefficient intervals through the small
        // determinant. This avoids first materializing a combinatorial `Real`
        // expression merely to ask for the signs of its Bernstein controls.
        let mut certificate = None;
        for precision in [-16, -32, -64, -128, -256, -512] {
            match classification_after_work(polynomial_proof(
                determinant_local_bernstein_signs_from_enclosures(
                    matrices, &lower, &upper, precision,
                ),
            )) {
                Classification::Decided(Some(signs)) => {
                    certificate = Some(signs);
                    break;
                }
                Classification::Decided(None) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            }
        }
        let Some((signs, _leading_power_sign)) = certificate else {
            continue;
        };
        let first_sign = signs[0];
        let last_sign = signs[signs.len() - 1];
        if first_sign == RealSign::Zero || last_sign == RealSign::Zero {
            continue;
        }
        let mut previous = None;
        let mut variations = 0_usize;
        for sign in signs {
            if sign == RealSign::Zero {
                continue;
            }
            if previous.is_some_and(|previous| previous != sign) {
                variations += 1;
            }
            previous = Some(sign);
        }
        if variations != 1 {
            continue;
        }

        let interval = match BezierParameterInterval::try_new_with_policy(
            Real::new(lower),
            Real::new(upper),
            policy,
        )? {
            Classification::Decided(interval) => interval,
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
            Classification::Uncertain(_) => continue,
        };
        let global_power = if let Some(power) = quotient_power_slot.get() {
            power
        } else {
            match determinant_linear_power_polynomial(matrices) {
                Classification::Decided(Some(power)) => quotient_power_slot.get_or_init(|| power),
                Classification::Decided(None) => continue,
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            }
        };
        let Some(parameter) = BezierAlgebraicParameter2::from_certified_simple_power_basis(
            crate::storage::require_slots(crate::storage::copy(global_power))?,
            interval,
        )?
        else {
            continue;
        };
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "conic-rational-image-fallback",
            "local-bernstein-resultant",
        );
        return Ok(Some(Classification::Decided(Some(
            BezierParameter2::Algebraic(parameter),
        ))));
    }
    Ok(None)
}

/// Select the finite unit image under strict policy. After the local certificate path,
/// isolate all unit roots of the image equation and refine competing candidates. A proved
/// pole or out-of-range image gives no parameter. The doubling schedule can exceed the
/// initial 64 steps. A different source equation uses fresh local proofs.
/// Poll before scalar or cached shortcuts and before publication.
/// Scoped requests can reuse completed evidence. New eliminants and
/// root inventories stay local until the request finishes and are then dropped.
pub(super) fn real_coefficient_rational_image_parameter(
    source_parameter: &BezierParameter2,
    candidate: &ConicParameterCandidate2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    crate::policy::classify_result_with_work(|| {
        let strict = policy.strict_counterpart();
        let map = &candidate.map;
        if let Some(source) = source_parameter.scalar() {
            let numerator = Real::eval_poly(map.numerator_coefficients(), source);
            let denominator = Real::eval_poly(map.denominator_coefficients(), source);
            match is_zero(&denominator, &strict) {
                Some(true) => return Ok(Classification::Decided(None)),
                Some(false) => {}
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            };
            let value = (numerator / denominator)?;
            return match in_closed_unit_interval(&value, &strict) {
                Some(true) => Ok(Classification::Decided(Some(BezierParameter2::Exact(
                    value,
                )))),
                Some(false) => Ok(Classification::Decided(None)),
                None => Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
            };
        }

        let BezierParameter2::Algebraic(source_algebraic) = source_parameter else {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        };
        select_chart_image(
            source_parameter,
            source_algebraic.polynomial().coefficients(),
            candidate,
            strict,
        )
    })
}

/// Try a local Bernstein certificate before isolating and separating
/// the unit roots of the full image equation. Share evidence only for
/// matching defining rows. An undecided denominator never establishes
/// that the selected source is a pole.
fn select_chart_image(
    source_parameter: &BezierParameter2,
    equation: &[Real],
    candidate: &ConicParameterCandidate2,
    strict: CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    let map = &candidate.map;
    let temporary;
    let cache = if equation == map.source_polynomial_coefficients() {
        &candidate.cache
    } else {
        temporary = ConicImageCache2::default();
        &temporary
    };
    if let Some(result) =
        locally_certified_rational_image_parameter(source_parameter, map, cache, &strict)?
    {
        return Ok(result);
    }
    let local_image_polynomial = OnceLock::new();
    let image_polynomial_slot = chart_proof_slot(&cache.image_polynomial, &local_image_polynomial);
    let image_polynomial = if let Some(polynomial) = image_polynomial_slot.get() {
        polynomial
    } else {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "conic-rational-image-fallback",
            "construct-image-polynomial",
        );
        let polynomial = decided!(
            classification_after_work(rational_map_image_polynomial(
                equation,
                map.numerator_coefficients(),
                map.denominator_coefficients(),
                &strict,
            )),
            Ok
        );
        let Some(polynomial) = polynomial else {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        };
        image_polynomial_slot.get_or_init(|| polynomial)
    };
    let local_image_parameters = OnceLock::new();
    let image_parameters_slot = chart_proof_slot(&cache.image_parameters, &local_image_parameters);
    let image_parameters = if let Some(parameters) = image_parameters_slot.get() {
        parameters
    } else {
        let parameters = decided!(
            crate::policy::classification_after_work(
                image_polynomial.isolate_unit_interval_roots_with_policy(&strict)?
            ),
            Ok
        );
        image_parameters_slot.get_or_init(|| parameters)
    };
    if image_parameters.is_empty() {
        return Ok(Classification::Decided(None));
    }

    let mut refinement = BezierParameterRefinement2::new(source_parameter, &strict);
    let mut image_refinements = decided!(crate::storage::workspace(image_parameters.len()), Ok);
    image_refinements.extend(
        image_parameters
            .iter()
            .map(|parameter| BezierParameterRefinement2::new(parameter, &strict)),
    );
    let mut refinement_steps = 0_usize;
    let mut denominator_sign = None;
    let mut excluded_endpoints = [false; 2];
    loop {
        decided!(crate::policy::poll_work(), Ok);
        let refined = decided!(refinement.refine_to(refinement_steps)?, Ok);
        let source_interval = match refined.known_interval_with_policy(&strict)? {
            Classification::Decided(interval) => RealInterval {
                lower: interval.start().clone(),
                upper: interval.end().clone(),
            },
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let image_interval = evaluate_rational_map_interval(
            map.numerator_coefficients(),
            map.denominator_coefficients(),
            &source_interval,
        );
        if let Some(image_interval) = image_interval {
            if compare_reals(&image_interval.upper, &Real::zero(), &strict) == Some(Ordering::Less)
                || compare_reals(&image_interval.lower, &Real::one(), &strict)
                    == Some(Ordering::Greater)
            {
                return Ok(Classification::Decided(None));
            }

            let inside = [
                matches!(
                    compare_reals(&image_interval.lower, &Real::zero(), &strict),
                    Some(Ordering::Greater | Ordering::Equal)
                ),
                matches!(
                    compare_reals(&image_interval.upper, &Real::one(), &strict),
                    Some(Ordering::Less | Ordering::Equal)
                ),
            ];
            // This root inventory is complete on the unit interval. Once the
            // image enclosure lies there, a single possible owner identifies
            // the image. A scalar witness must not hide another overlapping
            // algebraic root merely because its carrier has a wider interval.
            if inside == [true; 2] {
                let mut possible = None;
                for refinement in &mut image_refinements {
                    let parameter = decided!(refinement.refine_to(0)?, Ok);
                    if !image_parameter_may_meet_map_interval(parameter, &image_interval, &strict) {
                        continue;
                    }
                    // A deflated isolator may still cover another image root.
                    // Refine possible competitors as well as the source.
                    let steps = if parameter.scalar().is_some() {
                        0
                    } else {
                        refinement_steps.saturating_sub(64)
                    };
                    let parameter = decided!(refinement.refine_to(steps)?, Ok);
                    if image_parameter_may_meet_map_interval(parameter, &image_interval, &strict) {
                        if possible.is_some() {
                            possible = None;
                            break;
                        }
                        possible = Some(parameter);
                    }
                }
                if let Some(parameter) = possible {
                    return Ok(Classification::Decided(Some(parameter.clone())));
                }
            } else if refinement_steps >= 64 {
                // An exact endpoint can straddle the unit boundary forever.
                // The map enclosure already proves a nonzero denominator;
                // replay N=0 or N-D=0 at the retained source to own that point.
                for endpoint in 0..2 {
                    if inside[endpoint] || excluded_endpoints[endpoint] {
                        continue;
                    }
                    let difference;
                    let coefficients = if endpoint == 0 {
                        map.numerator_coefficients()
                    } else {
                        difference = decided!(
                            subtract_power_polynomials(
                                map.numerator_coefficients(),
                                map.denominator_coefficients(),
                            ),
                            Ok
                        );
                        &difference
                    };
                    match signed_coefficients_at_parameter(coefficients, source_parameter, &strict)?
                    {
                        Classification::Decided(RealSign::Zero) => {
                            return Ok(Classification::Decided(Some(BezierParameter2::Exact(
                                Real::from(endpoint as i8),
                            ))));
                        }
                        Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                            excluded_endpoints[endpoint] = true
                        }
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Classification::Uncertain(reason));
                        }
                        Classification::Uncertain(_) => {}
                    }
                }
            }
        }
        let next = next_rational_image_refinement(refinement_steps)?;
        if next > 64 {
            if denominator_sign.is_none() {
                denominator_sign = Some(signed_coefficients_at_parameter(
                    map.denominator_coefficients(),
                    source_parameter,
                    &strict,
                )?);
            }
            match denominator_sign
                .as_ref()
                .expect("the denominator sign was retained")
            {
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Decided(None));
                }
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(*reason)),
            }
            #[cfg(feature = "dispatch-trace")]
            if refinement_steps <= 64 {
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "conic-rational-image-separation",
                    "unbounded-cold-continuation",
                );
            }
        }
        refinement_steps = next;
    }
}

/// Keep the candidate unless its known interval is strictly disjoint from the map enclosure.
/// Touching or undecided bounds remain candidates.
pub(super) fn image_parameter_may_meet_map_interval(
    parameter: &BezierParameter2,
    image_interval: &RealInterval,
    policy: &CurveContext,
) -> bool {
    // Both a retained isolator and a learned scalar enclose the same root.
    // Only certified disjointness excludes a candidate; an unavailable
    // comparison must remain possible while the source enclosure refines.
    let Ok(Classification::Decided(interval)) = parameter.known_interval_with_policy(policy) else {
        return true;
    };
    !matches!(
        compare_reals(interval.end(), &image_interval.lower, policy),
        Some(Ordering::Less)
    ) && !matches!(
        compare_reals(&image_interval.upper, interval.start(), policy),
        Some(Ordering::Less)
    )
}

/// Start at two steps and double subsequent requests with checked arithmetic. An
/// unrepresentable depth returns a topology error.
pub(super) fn next_rational_image_refinement(current: usize) -> CurveResult<usize> {
    if current == 0 {
        Ok(2)
    } else {
        current.checked_mul(2).ok_or_else(|| {
            CurveError::Topology("conic rational-image refinement depth overflow".into())
        })
    }
}

/// Encloses a rational map `numerator / denominator` over a parameter
/// interval. Enclosures use only certified STRICT order decisions; the
/// consuming predicate applies the caller's policy.
pub(super) fn evaluate_rational_map_interval(
    numerator: &[Real],
    denominator: &[Real],
    parameter: &RealInterval,
) -> Option<RealInterval> {
    RealInterval::evaluate_power_basis(numerator, parameter)?
        .divide(&RealInterval::evaluate_power_basis(denominator, parameter)?)
}

/// Retains the exact affine contact point or its construction blocker.
/// An undefined point must not be confused with absent contact evidence.
pub(crate) fn exact_contact_point_evidence(
    curve: &RationalBezier2,
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<CurvePoint2>> {
    match parameter {
        BezierParameter2::Exact(parameter) => Ok(curve
            .point_at_affine_classified(parameter, policy)
            .map(CurvePoint2::from)),
        BezierParameter2::Algebraic(parameter) => Ok(curve
            .point_at_algebraic_parameter(parameter, policy)?
            .map(CurvePoint2::from)),
    }
}

/// Test whether the target is the map image of this source. Scalar sources require a nonzero
/// denominator. Represented sources use target bounds for exclusion before coordinate
/// equality. A refused comparison preserves the work or storage blocker.
pub(crate) fn rational_parameter_image_matches(
    source: &BezierParameter2,
    target: &BezierParameter2,
    numerator: &[Real],
    denominator: &[Real],
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    crate::policy::classify_result_with_work(|| match source {
        BezierParameter2::Exact(source) => {
            let denominator = Real::eval_poly(denominator, source);
            match real_sign(&denominator, policy) {
                Some(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Some(RealSign::Positive | RealSign::Negative) => {}
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
            let image =
                Real::eval_poly(numerator, source) * denominator.inverse_ref_assuming_nonzero()?;
            BezierParameter2::Exact(image).same_value(target, policy)
        }
        BezierParameter2::Algebraic(source) => {
            let candidate = decided!(
                conic_parameter_candidate(
                    source.polynomial().coefficients(),
                    (numerator, denominator),
                    policy,
                )?,
                Ok
            );
            {
                let target_interval = decided!(target.known_interval_with_policy(policy)?, Ok);
                let evidence = candidate.map.transform_in_interval(
                    &parameter_representation(source, policy)?,
                    &AlgebraicPolynomialValueInterval {
                        lower: target_interval.start().clone(),
                        upper: target_interval.end().clone(),
                    },
                );
                if evidence.status == AlgebraicRootRationalImageStatus::ImageIntervalDisjoint {
                    return Ok(Classification::Decided(false));
                }
                if evidence.status != AlgebraicRootRationalImageStatus::Transformed {
                    return Ok(Classification::Uncertain(rational_image_blocker(
                        &evidence.status,
                    )));
                }
                let Some(image) = evidence.representation.as_ref() else {
                    return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                };
                Ok(decided!(
                    algebraic_coordinates_equal(
                        image,
                        &parameter_root_representation(target, policy)?,
                        policy,
                    ),
                    Ok
                )
                .map_or(
                    Classification::Uncertain(UncertaintyReason::Predicate),
                    Classification::Decided,
                ))
            }
        }
    })
}

/// Borrow a single chart for one operation. An algebraic source polynomial
/// can share the normalized quotient computation across isolators. Each root
/// still needs its own image selection and the original denominator guard.
pub(crate) struct RationalParameterImageMap2<'a> {
    /// Authored numerator and denominator shared by every call on this map.
    pub(super) coefficients: (&'a [Real], &'a [Real]),
    /// Cached normalized chart for each structurally matching source polynomial.
    pub(super) candidates: Vec<ConicParameterCandidate2>,
    /// Requested policy for parameter evaluation and permitted fallback decisions.
    pub(super) policy: CurveContext,
}

impl<'a> RationalParameterImageMap2<'a> {
    /// Retain the rational map and policy with an empty cache of source charts.
    pub(crate) fn new(
        numerator: &'a [Real],
        denominator: &'a [Real],
        policy: &CurveContext,
    ) -> Self {
        Self {
            coefficients: (numerator, denominator),
            candidates: Vec::new(),
            policy: *policy,
        }
    }

    /// Map to the closed unit interval. Scalar evaluation tries strict decisions first.
    /// Represented inputs share a chart by defining polynomial and select the image under
    /// strict policy. A refused cache key or entry leaves prior charts usable.
    /// Resource failures never trigger a second attempt under a weaker policy.
    pub(crate) fn image(
        &mut self,
        source: &BezierParameter2,
    ) -> CurveResult<Classification<Option<BezierParameter2>>> {
        let strict_policy = self.policy.strict_counterpart();
        if let Some(source) = source.scalar() {
            let strict = exact_rational_parameter_image(
                source,
                self.coefficients.0,
                self.coefficients.1,
                true,
                &strict_policy,
            )?;
            if strict.is_decided()
                || strict.is_resource_failure()
                || !self.policy.permits_approximate_512()
            {
                return Ok(strict);
            }
            return exact_rational_parameter_image(
                source,
                self.coefficients.0,
                self.coefficients.1,
                true,
                &self.policy,
            );
        }
        let BezierParameter2::Algebraic(source) = source else {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        };
        let source_polynomial = source.polynomial().coefficients();
        let candidate_index = if let Some(index) = self.candidates.iter().position(|candidate| {
            candidate.map.source_polynomial_coefficients() == source_polynomial
        }) {
            index
        } else {
            let candidate = decided!(
                conic_parameter_candidate(source_polynomial, self.coefficients, &strict_policy,)?,
                Ok
            );
            decided!(
                crate::storage::reserve_for_append(&mut self.candidates, 1),
                Ok
            );
            decided!(decided_after_work(()), Ok);
            self.candidates.push(candidate);
            self.candidates.len() - 1
        };
        real_coefficient_rational_image_parameter(
            &BezierParameter2::Algebraic(source.clone()),
            &self.candidates[candidate_index],
            &strict_policy,
        )
    }

    /// Maps to any finite affine parameter. The caller owns the projective
    /// cell and placement checks. Unlike [`Self::image`], this does not clip
    /// the image to the authored unit segment.
    pub(crate) fn image_unbounded(
        &self,
        source: &BezierParameter2,
    ) -> CurveResult<Classification<Option<BezierParameter2>>> {
        let strict_policy = self.policy.strict_counterpart();
        let strict = rational_parameter_image_unbounded(
            source,
            self.coefficients.0,
            self.coefficients.1,
            &strict_policy,
        )?;
        if strict.is_decided()
            || strict.is_resource_failure()
            || !self.policy.permits_approximate_512()
        {
            return Ok(strict);
        }
        rational_parameter_image_unbounded(
            source,
            self.coefficients.0,
            self.coefficients.1,
            &self.policy,
        )
    }
}

/// Evaluate numerator and denominator at the scalar source. A denominator classified as
/// zero under the supplied policy gives no finite parameter. Optional unit-range checks
/// consume that policy too, including its permitted terminal decisions.
/// Check the active work scope before evaluation and before returning a classification.
pub(super) fn exact_rational_parameter_image(
    source: &Real,
    numerator: &[Real],
    denominator: &[Real],
    unit_domain: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    crate::policy::classify_result_with_work(|| {
        let denominator_value = Real::eval_poly(denominator, source);
        match real_sign(&denominator_value, policy) {
            Some(RealSign::Positive | RealSign::Negative) => {}
            Some(RealSign::Zero) => return Ok(Classification::Decided(None)),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let value = Real::eval_poly(numerator, source)
            * denominator_value.inverse_ref_assuming_nonzero()?;
        if !unit_domain {
            return Ok(Classification::Decided(Some(BezierParameter2::Exact(
                value,
            ))));
        }
        match in_closed_unit_interval(&value, policy) {
            Some(true) => Ok(Classification::Decided(Some(BezierParameter2::Exact(
                value,
            )))),
            Some(false) => Ok(Classification::Decided(None)),
            None => Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        }
    })
}

/// Map a scalar or selected algebraic parameter to the finite affine line. Keep the authored
/// pole check while allowing values outside the unit interval. Report denied
/// work and refused equation storage on the same classification channel as
/// the rational image proof.
pub(super) fn rational_parameter_image_unbounded(
    source: &BezierParameter2,
    numerator: &[Real],
    denominator: &[Real],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    decided!(decided_after_work(()), Ok);
    let BezierParameter2::Algebraic(source) = source else {
        return exact_rational_parameter_image(
            source
                .scalar()
                .expect("a non-algebraic Bezier parameter is exact"),
            numerator,
            denominator,
            false,
            policy,
        );
    };
    let root = match parameter_representation(source, policy) {
        Err(CurveError::UncertainFiniteCurveProjection { reason }) => {
            return Ok(Classification::Uncertain(reason));
        }
        Err(CurveError::StorageUnavailable) => {
            return Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
        }
        result => result?,
    };
    let evidence = hypersolve::transform_algebraic_root_rational_image(
        &root,
        numerator,
        denominator,
        policy.predicate_policy(),
    );
    if evidence.status == AlgebraicRootRationalImageStatus::CertifiedZeroDenominator {
        return Ok(Classification::Decided(None));
    }
    if evidence.status != AlgebraicRootRationalImageStatus::Transformed {
        return Ok(Classification::Uncertain(rational_image_blocker(
            &evidence.status,
        )));
    }
    let Some(representation) = evidence.representation.as_ref() else {
        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
    };
    BezierParameter2::from_algebraic_root_representation_unbounded(representation, policy)
        .map(|parameter| parameter.map(Some))
}

/// Trim the map under strict policy. Divide by a common nonzero coefficient only when all
/// normalized coefficients acquire rational payloads. Refusal while copying or
/// normalizing the borrowed chart blocks construction. The solver map owns
/// the three admitted rows, including the key for the empty image cache.
pub(super) fn conic_parameter_candidate(
    source_polynomial: &[Real],
    candidate: (&[Real], &[Real]),
    policy: &CurveContext,
) -> CurveResult<Classification<ConicParameterCandidate2>> {
    let strict = policy.strict_counterpart();
    let mut numerator = decided!(
        trim_power_polynomial(decided!(crate::storage::copy(candidate.0), Ok), &strict),
        Ok
    );
    let mut denominator = decided!(
        trim_power_polynomial(decided!(crate::storage::copy(candidate.1), Ok), &strict),
        Ok
    );
    if numerator
        .iter()
        .chain(&denominator)
        .any(|coefficient| coefficient.exact_rational_ref().is_none())
        && let Some(scale) = numerator
            .iter()
            .chain(&denominator)
            .find(|coefficient| is_zero(coefficient, &strict) == Some(false))
            .cloned()
    {
        let normalized_numerator = decided!(
            crate::storage::collect_exact(
                numerator
                    .iter()
                    .map(|coefficient| coefficient.clone() / scale.clone())
            )?,
            Ok
        );
        let normalized_denominator = decided!(
            crate::storage::collect_exact(
                denominator
                    .iter()
                    .map(|coefficient| coefficient.clone() / scale.clone())
            )?,
            Ok
        );
        if normalized_numerator
            .iter()
            .chain(&normalized_denominator)
            .all(|coefficient| coefficient.exact_rational_ref().is_some())
        {
            numerator = normalized_numerator;
            denominator = normalized_denominator;
        }
    }
    let equation = decided!(crate::storage::copy(source_polynomial), Ok);
    Ok(decided_after_work(ConicParameterCandidate2 {
        map: AlgebraicRootRationalMap::new(
            equation,
            numerator,
            denominator,
            strict.predicate_policy(),
        ),
        cache: ConicImageCache2::default(),
    }))
}

/// Translate an unsuccessful component image after the caller has handled its
/// domain-specific outcomes, including a pole or an image outside its target.
fn rational_image_blocker(status: &AlgebraicRootRationalImageStatus) -> UncertaintyReason {
    match status {
        AlgebraicRootRationalImageStatus::StorageUnavailable => {
            UncertaintyReason::StorageUnavailable
        }
        AlgebraicRootRationalImageStatus::BudgetExhausted => UncertaintyReason::BudgetExhausted,
        AlgebraicRootRationalImageStatus::UnsupportedScalarRepresentation => {
            UncertaintyReason::Unsupported
        }
        _ => UncertaintyReason::Predicate,
    }
}

/// Restrict a retained conic parameter image to the closed unit interval.
/// A certified disjoint image has no parameter. Unsupported scalar storage
/// and exhausted construction work remain distinct from unresolved ordering.
pub(super) fn rational_image_parameter(
    source: &AlgebraicRootRepresentation,
    candidate: &ConicParameterCandidate2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    let zero = Real::zero();
    let one = Real::one();
    let evidence = candidate.map.transform_in_interval(
        source,
        &AlgebraicPolynomialValueInterval {
            lower: zero.clone(),
            upper: one.clone(),
        },
    );
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "conic-rational-image",
        match evidence.status {
            AlgebraicRootRationalImageStatus::Transformed => "transformed",
            AlgebraicRootRationalImageStatus::ImageIntervalDisjoint => "interval-disjoint",
            AlgebraicRootRationalImageStatus::InvalidTargetInterval => "invalid-target-interval",
            AlgebraicRootRationalImageStatus::InvalidEvidence => "invalid-evidence",
            AlgebraicRootRationalImageStatus::InvalidNumeratorPolynomial => "invalid-numerator",
            AlgebraicRootRationalImageStatus::InvalidDenominatorPolynomial => "invalid-denominator",
            AlgebraicRootRationalImageStatus::CertifiedZeroDenominator => "zero-denominator",
            AlgebraicRootRationalImageStatus::DenominatorMayContainZero => {
                "denominator-may-contain-zero"
            }
            AlgebraicRootRationalImageStatus::NumeratorImageFailed => "numerator-image-failed",
            AlgebraicRootRationalImageStatus::DenominatorImageFailed => "denominator-image-failed",
            AlgebraicRootRationalImageStatus::QuotientConstructionFailed => {
                "quotient-construction-failed"
            }
            AlgebraicRootRationalImageStatus::InvalidTransformedEvidence => {
                "invalid-transformed-evidence"
            }
            AlgebraicRootRationalImageStatus::UnsupportedScalarRepresentation => {
                "unsupported-scalar-representation"
            }
            AlgebraicRootRationalImageStatus::Undecided => "undecided",
            AlgebraicRootRationalImageStatus::StorageUnavailable => "storage-unavailable",
            AlgebraicRootRationalImageStatus::BudgetExhausted => "budget-exhausted",
        },
    );
    if evidence.status == AlgebraicRootRationalImageStatus::ImageIntervalDisjoint {
        return Ok(Classification::Decided(None));
    }
    if evidence.status != AlgebraicRootRationalImageStatus::Transformed {
        return Ok(Classification::Uncertain(rational_image_blocker(
            &evidence.status,
        )));
    }
    let Some(representation) = evidence.representation.as_ref() else {
        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
    };
    let lower_zero = compare_reals(&representation.interval.lower, &zero, policy);
    let upper_zero = compare_reals(&representation.interval.upper, &zero, policy);
    let lower_one = compare_reals(&representation.interval.lower, &one, policy);
    let upper_one = compare_reals(&representation.interval.upper, &one, policy);
    let (Some(lower_zero), Some(upper_zero), Some(lower_one), Some(upper_one)) =
        (lower_zero, upper_zero, lower_one, upper_one)
    else {
        return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
    };
    if upper_zero == Ordering::Less || lower_one == Ordering::Greater {
        return Ok(Classification::Decided(None));
    }
    if lower_zero == Ordering::Less || upper_one == Ordering::Greater {
        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
    }
    match BezierParameter2::from_algebraic_root_representation(representation, policy) {
        Ok(Classification::Decided(parameter)) => Ok(Classification::Decided(Some(parameter))),
        Ok(Classification::Uncertain(reason)) => Ok(Classification::Uncertain(reason)),
        Err(CurveError::InvalidBezierParameter) => {
            Ok(Classification::Uncertain(UncertaintyReason::Predicate))
        }
        Err(error) => Err(error),
    }
}

/// Verify scoped chart evidence and retry on the original selected root.
#[cfg(test)]
mod tests {
    use super::*;
    /// The identity chart preserves the positive root of 2t²−1. An
    /// earlier denial must prevent a scalar or cached image from escaping
    /// inside the callback. Reuse the same chart after the scope exits.
    #[test]
    fn quotient_image_respects_a_denied_scope() {
        use crate::test_support::{decided_ok, sqrt_half_parameter};
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let root = sqrt_half_parameter();
            let candidate = decided_ok(conic_parameter_candidate(
                root.polynomial().coefficients(),
                (&[Real::zero(), Real::one()], &[Real::one()]),
                &policy,
            ));
            let algebraic = BezierParameter2::Algebraic(root);
            let scalar =
                BezierParameter2::Exact((Real::one() / Real::from(2)).unwrap().sqrt().unwrap());
            for source in [&algebraic, &scalar] {
                let run = || real_coefficient_rational_image_parameter(source, &candidate, &policy);
                let image = decided_ok(run()).unwrap();
                assert!(decided_ok(image.same_value(source, &policy)));
                let denied = with_budget(WorkBudget::ZERO, || {
                    let _ = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
                    assert_eq!(
                        run().unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
                assert_eq!(
                    denied.result.unwrap_err().kind(),
                    WorkKind::AlgebraicPromotion
                );
                let retry = decided_ok(run()).unwrap();
                assert!(decided_ok(retry.same_value(source, &policy)));
            }
        }
    }

    /// A scoped chart may read existing proofs but cannot retain new
    /// matrix, determinant, image equation or root inventory entries.
    /// Exercise the local and general paths, then reuse unscoped evidence.
    #[test]
    fn quotient_chart_keeps_scoped_proofs_local() {
        use crate::test_support::{decided_ok, sqrt_half_parameter};
        use hypersolve::work_budget::{WorkBudget, with_budget};
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for local in [true, false] {
                let root = sqrt_half_parameter();
                let candidate = decided_ok(conic_parameter_candidate(
                    root.polynomial().coefficients(),
                    (&[Real::zero(), Real::one()], &[Real::one()]),
                    &policy,
                ));
                let cache = &candidate.cache;
                if !local {
                    assert!(cache.quotient_matrices.set(None).is_ok());
                }
                let source = BezierParameter2::Algebraic(root);
                let run =
                    || real_coefficient_rational_image_parameter(&source, &candidate, &policy);
                let scoped = with_budget(WorkBudget::UNLIMITED, run).result.unwrap();
                let image = decided_ok(scoped).unwrap();
                assert!(decided_ok(image.same_value(&source, &policy)));
                assert_eq!(cache.quotient_matrices.get().is_none(), local);
                assert!(cache.quotient_power.get().is_none());
                assert!(cache.image_polynomial.get().is_none());
                assert!(cache.image_parameters.get().is_none());
                let image = decided_ok(run()).unwrap();
                assert!(decided_ok(image.same_value(&source, &policy)));
                if local {
                    assert!(cache.quotient_matrices.get().unwrap().is_some());
                    assert!(cache.quotient_power.get().is_some());
                } else {
                    assert!(cache.image_polynomial.get().is_some());
                    assert!(cache.image_parameters.get().is_some());
                }
                let retry =
                    decided_ok(with_budget(WorkBudget::UNLIMITED, run).result.unwrap()).unwrap();
                assert!(decided_ok(retry.same_value(&source, &policy)));
            }
        }
    }
}
