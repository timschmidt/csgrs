//! Exact represented coordinates, ratios, tensor images and circle
//! predicates built from selected algebraic roots.

use super::*;

/// Apply both affine rows of the similarity to the selected point, including
/// translation. Publish the pair only when both coordinate constructions decide.
pub(super) fn represented_similarity_point(
    point: &[AlgebraicRootRepresentation; 2],
    transform: &Similarity2,
) -> Classification<[AlgebraicRootRepresentation; 2]> {
    let (a, b, d, e, xoff, yoff) = transform.affine_components();
    let x = represented_affine_coordinate(&[(&point[0], a), (&point[1], b)], xoff);
    let y = represented_affine_coordinate(&[(&point[0], d), (&point[1], e)], yoff);
    x.zip(y).map(|(x, y)| [x, y])
}

/// Apply the linear part of the similarity to a vector, scaling both output
/// components by the supplied exact factor. Translation has no effect here.
pub(super) fn represented_similarity_vector(
    vector: &[AlgebraicRootRepresentation; 2],
    transform: &Similarity2,
    output_scale: &Real,
) -> Classification<[AlgebraicRootRepresentation; 2]> {
    let (a, b, d, e, _, _) = transform.affine_components();
    let [a, b, d, e] = [a, b, d, e].map(|coefficient| coefficient * output_scale);
    let x = represented_affine_coordinate(&[(&vector[0], &a), (&vector[1], &b)], &Real::zero());
    let y = represented_affine_coordinate(&[(&vector[0], &d), (&vector[1], &e)], &Real::zero());
    x.zip(y).map(|(x, y)| [x, y])
}

/// Recover a Cartesian contact over one selected discriminant radical R.
/// Each numerator is a + bR. Both coordinates use the same denominator,
/// selected source tuple and radical sheet. A failure in either coordinate
/// prevents publishing the point.
pub(super) fn represented_contact_point(
    numerators: [(&DenseTensorPolynomial, &DenseTensorPolynomial); 2],
    denominator: (&DenseTensorPolynomial, &DenseTensorPolynomial),
    discriminant: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    signed_radical: &AlgebraicRootRepresentation,
) -> Classification<[AlgebraicRootRepresentation; 2]> {
    let [x, y] = numerators.map(|(retained, candidate)| {
        represented_tensor_nested_ratio(
            retained,
            candidate,
            denominator.0,
            denominator.1,
            discriminant,
            sources,
            signed_radical,
        )
    });
    x.zip(y).map(|(x, y)| [x, y])
}

/// Enclose a point in the Cartesian product of its two coordinate isolators.
/// Replay local evidence, then request optional strict refinement. The original
/// certified bounds suffice when refinement makes no progress within the admitted work.
/// Denied work or storage on either axis stops the query before
/// publishing a Cartesian box.
pub(super) fn represented_point_bounds_refined(
    x: &AlgebraicRootRepresentation,
    y: &AlgebraicRootRepresentation,
    refinement_steps: usize,
) -> Classification<Aabb2> {
    decided!(crate::policy::classification_after_work(
        Classification::Decided(())
    ));
    if !x.has_valid_local_evidence() || !y.has_valid_local_evidence() {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }
    let x = decided!(refine_source_bounds(x, refinement_steps));
    let y = decided!(refine_source_bounds(y, refinement_steps));
    decided!(crate::policy::classification_after_work(
        Classification::Decided(())
    ));
    Classification::Decided(Aabb2::new_unchecked(
        Point2::new(x.interval.lower, y.interval.lower),
        Point2::new(x.interval.upper, y.interval.upper),
    ))
}

/// Classify an on-circle tensor contact against an oriented semicircle. The
/// retained and signed radical terms share a denominator and source tuple.
/// A negative oriented cross excludes the contact. At zero cross, the dot
/// selects an endpoint. An interior contact uses cross / (r² + dot + cross).
/// A zero diameter vector at a purported nonzero contact is a topology error.
/// Strict sign queries propagate resource failures before selecting a branch.
#[allow(clippy::too_many_arguments)]
pub(super) fn represented_tensor_circle_contact_location_parameter(
    unit_radial: &[DenseTensorPolynomial; 2],
    radial_retained: &[DenseTensorPolynomial; 2],
    radial_candidate: &[DenseTensorPolynomial; 2],
    common_denominator: &DenseTensorPolynomial,
    discriminant: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    signed_radical: &AlgebraicRootRepresentation,
    signed_radius: &Real,
    turn: &Real,
    radius_squared: &Real,
) -> CurveResult<
    Classification<
        Option<(
            BezierAlgebraicCuspSemicircleContactLocation2,
            BezierParameter2,
        )>,
    >,
> {
    let dot = |first: &[DenseTensorPolynomial; 2], second: &[DenseTensorPolynomial; 2]| {
        first[0]
            .multiply(&second[0])?
            .add(&first[1].multiply(&second[1])?)
    };
    let cross = |first: &[DenseTensorPolynomial; 2], second: &[DenseTensorPolynomial; 2]| {
        first[0]
            .multiply(&second[1])?
            .subtract(&first[1].multiply(&second[0])?)
    };
    let Some((dot_retained, dot_candidate, cross_retained, cross_candidate)) = (|| {
        let dot_retained = dot(unit_radial, radial_retained)?.scale(signed_radius)?;
        let dot_candidate = dot(unit_radial, radial_candidate)?.scale(signed_radius)?;
        let cross_scale = signed_radius * turn;
        let cross_retained = cross(unit_radial, radial_retained)?.scale(&cross_scale)?;
        let cross_candidate = cross(unit_radial, radial_candidate)?.scale(&cross_scale)?;
        Some((dot_retained, dot_candidate, cross_retained, cross_candidate))
    })() else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let rank = sources.len() + 1;
    let Some(zero) =
        DenseTensorPolynomial::from_axis_polynomial(rank, 0, std::slice::from_ref(&Real::zero()))
    else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let dot_value = represented_tensor_nested_ratio(
        &dot_retained,
        &dot_candidate,
        common_denominator,
        &zero,
        discriminant,
        sources,
        signed_radical,
    );
    let cross_value = represented_tensor_nested_ratio(
        &cross_retained,
        &cross_candidate,
        common_denominator,
        &zero,
        discriminant,
        sources,
        signed_radical,
    );
    let (dot_value, cross_value) = decided!(dot_value.zip(cross_value), Ok);
    let cross_sign = decided!(
        represented_policy_sign(&cross_value, &CurveContext::STRICT),
        Ok
    );
    if cross_sign == RealSign::Negative {
        return Ok(Classification::Decided(None));
    }
    if cross_sign == RealSign::Zero {
        let dot_sign = decided!(
            represented_policy_sign(&dot_value, &CurveContext::STRICT),
            Ok
        );
        return match dot_sign {
            RealSign::Positive => Ok(Classification::Decided(Some((
                BezierAlgebraicCuspSemicircleContactLocation2::Start,
                BezierParameter2::Exact(Real::zero()),
            )))),
            RealSign::Negative => Ok(Classification::Decided(Some((
                BezierAlgebraicCuspSemicircleContactLocation2::End,
                BezierParameter2::Exact(Real::one()),
            )))),
            RealSign::Zero => Err(CurveError::Topology(
                "a represented nonzero circle contact had zero diameter coordinates".into(),
            )),
        };
    }
    let radial_complement = decided!(
        represented_affine_coordinate(&[(&dot_value, &Real::one())], radius_squared),
        Ok
    );
    if decided!(
        represented_policy_sign(&radial_complement, &CurveContext::STRICT),
        Ok
    ) != RealSign::Positive
    {
        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
    }
    let Some((parameter_denominator_retained, parameter_denominator_candidate)) = (|| {
        Some((
            common_denominator
                .scale(radius_squared)?
                .add(&dot_retained)?
                .add(&cross_retained)?,
            dot_candidate.add(&cross_candidate)?,
        ))
    })() else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let parameter = decided!(
        represented_tensor_nested_ratio(
            &cross_retained,
            &cross_candidate,
            &parameter_denominator_retained,
            &parameter_denominator_candidate,
            discriminant,
            sources,
            signed_radical,
        ),
        Ok
    );
    let parameter = decided!(
        represented_strict_interior_bezier_parameter(&parameter)?,
        Ok
    );
    Ok(Classification::Decided(Some((
        BezierAlgebraicCuspSemicircleContactLocation2::Interior,
        parameter,
    ))))
}

/// Converts a root already proved to lie strictly between zero and one into a
/// Bezier parameter. A tensor image may initially isolate that root in a wider
/// rational interval; intersecting the isolator with the unit interval keeps
/// the same singleton root and avoids treating harmless bracket slack as an
/// invalid parameter. Check work before replay and use a fallible copy
/// for a changed isolator. A refused row leaves the source unchanged.
pub(super) fn represented_strict_interior_bezier_parameter(
    representation: &AlgebraicRootRepresentation,
) -> CurveResult<Classification<BezierParameter2>> {
    decided!(crate::policy::poll_work(), Ok);
    if representation.exact_point_witness().is_some() {
        return BezierParameter2::from_algebraic_root_representation(
            representation,
            &CurveContext::STRICT,
        );
    }
    if !representation.has_valid_local_evidence() {
        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
    }
    let mut clipped = decided!(
        coefficient_storage(hypersolve::copy_represented_root(representation)),
        Ok
    );
    let zero = Real::zero();
    let one = Real::one();
    match compare_reals(&clipped.interval.lower, &zero, &CurveContext::STRICT) {
        Some(std::cmp::Ordering::Less) => clipped.interval.lower = zero,
        Some(_) => {}
        None => return Ok(Classification::Uncertain(UncertaintyReason::Predicate)),
    }
    match compare_reals(&clipped.interval.upper, &one, &CurveContext::STRICT) {
        Some(std::cmp::Ordering::Greater) => clipped.interval.upper = one,
        Some(_) => {}
        None => return Ok(Classification::Uncertain(UncertaintyReason::Predicate)),
    }
    BezierParameter2::from_algebraic_root_representation(&clipped, &CurveContext::STRICT)
}

/// Recover the location and parameter of an on-circle point from scaled dot
/// and oriented cross coordinates. Interior recovery certifies positive
/// r² + dot and positive denominator before constructing the selected ratio.
/// A negative cross lies outside this half. A zero cross uses the dot sign
/// to select start or end, with two zero coordinates reported as inconsistent.
/// A resource stop in a strict sign query precludes contact classification.
pub(super) fn represented_circle_contact_location_parameter_from_dot_cross(
    dot: AlgebraicRootRepresentation,
    oriented_cross: AlgebraicRootRepresentation,
    radius_squared: &Real,
) -> CurveResult<
    Classification<
        Option<(
            BezierAlgebraicCuspSemicircleContactLocation2,
            BezierParameter2,
        )>,
    >,
> {
    let cross_sign = decided!(
        represented_policy_sign(&oriented_cross, &CurveContext::STRICT),
        Ok
    );
    if cross_sign == RealSign::Negative {
        return Ok(Classification::Decided(None));
    }
    if cross_sign == RealSign::Zero {
        let dot_sign = decided!(represented_policy_sign(&dot, &CurveContext::STRICT), Ok);
        return match dot_sign {
            RealSign::Positive => Ok(Classification::Decided(Some((
                BezierAlgebraicCuspSemicircleContactLocation2::Start,
                BezierParameter2::Exact(Real::zero()),
            )))),
            RealSign::Negative => Ok(Classification::Decided(Some((
                BezierAlgebraicCuspSemicircleContactLocation2::End,
                BezierParameter2::Exact(Real::one()),
            )))),
            RealSign::Zero => Err(CurveError::Topology(
                "a represented nonzero circle contact had zero diameter coordinates".into(),
            )),
        };
    }
    let radial_complement = decided!(
        represented_affine_coordinate(&[(&dot, &Real::one())], radius_squared),
        Ok
    );
    if decided!(
        represented_policy_sign(&radial_complement, &CurveContext::STRICT),
        Ok
    ) != RealSign::Positive
    {
        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
    }
    let denominator = decided!(
        represented_affine_coordinate(
            &[(&dot, &Real::one()), (&oriented_cross, &Real::one())],
            radius_squared,
        ),
        Ok
    );
    if decided!(
        represented_policy_sign(&denominator, &CurveContext::STRICT),
        Ok
    ) != RealSign::Positive
    {
        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
    }
    let parameter = decided!(represented_ratio(&oriented_cross, &denominator), Ok);
    let parameter = decided!(
        represented_strict_interior_bezier_parameter(&parameter)?,
        Ok
    );
    Ok(Classification::Decided(Some((
        BezierAlgebraicCuspSemicircleContactLocation2::Interior,
        parameter,
    ))))
}

/// Sign denominator · signed_radius · dot − radial_coefficient · radius²,
/// where dot projects the center-to-contact vector onto the frame’s unit
/// radial. Reuse the owning cache’s coordinate for this parameter and policy,
/// or construct it from the selected curve point. The final sign follows policy.
pub(super) fn represented_circle_diameter_predicate_sign(
    frame: &BezierRepresentedSelectedRadialCircleFrame2,
    curve: &RationalBezier2,
    curve_parameter: &BezierParameter2,
    radial_coefficient: &Real,
    parameter_denominator: &Real,
    cache: &BezierAlgebraicCuspSemicircleParameterCache2,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    let dot = if let Some(dot) =
        cache.cached_represented_diameter_coordinate(curve_parameter, policy)
    {
        dot
    } else {
        let point = decided!(
            rational_point_evidence_at_parameter(curve, curve_parameter, policy)?,
            Ok
        );
        let point = decided!(represented_point_evidence_coordinates(&point, policy)?, Ok);
        let difference = |point: &AlgebraicRootRepresentation,
                          center: &AlgebraicRootRepresentation| {
            represented_affine_coordinate(
                &[(point, &Real::one()), (center, &Real::from(-1_i8))],
                &Real::zero(),
            )
        };
        let (dx, dy) = decided!(
            difference(&point[0], &frame.center[0]).zip(difference(&point[1], &frame.center[1])),
            Ok
        );
        let dot = match represented_vector_dot_cross(&frame.unit_radial, &[dx, dy]) {
            Classification::Decided([dot, _]) => dot,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        cache.retain_represented_diameter_coordinate(
            curve_parameter.clone(),
            dot.clone(),
            policy,
        )?;
        dot
    };
    let diameter_scale = parameter_denominator * &frame.signed_radius;
    let radius_squared = &frame.signed_radius * &frame.signed_radius;
    let predicate = decided!(
        represented_affine_coordinate(
            &[(&dot, &diameter_scale)],
            &(-radial_coefficient * radius_squared),
        ),
        Ok
    );
    Ok(represented_policy_sign(&predicate, policy))
}

/// Materializes dot and cross for two scaled unit circle radials while
/// retaining their circle correlation. Independently eliminated coordinates
/// can still certify an orthogonal signed permutation exactly. The
/// orientation-preserving permutations reduce to `(+-scale_product, 0)` or
/// `(0, +-scale_product)` without inventing independent coordinate sheets.
/// The frame supplies unit length. A refused rotation proof stops before
/// the general tensor products or any endpoint fallback.
pub(super) fn represented_scaled_unit_radial_dot_cross(
    first: &[AlgebraicRootRepresentation; 2],
    second: &[AlgebraicRootRepresentation; 2],
    scale_product: &Real,
) -> Classification<[AlgebraicRootRepresentation; 2]> {
    if let Some(turn) = decided!(represented_quarter_turns(first, second)) {
        let components = match turn {
            QuarterTurns::Zero => [scale_product.clone(), Real::zero()],
            QuarterTurns::Two => [-scale_product, Real::zero()],
            QuarterTurns::One => [Real::zero(), scale_product.clone()],
            QuarterTurns::Three => [Real::zero(), -scale_product],
        };
        return Classification::Decided([
            decided!(coefficient_storage(
                AlgebraicRootRepresentation::from_exact_value(&components[0])
            )),
            decided!(coefficient_storage(
                AlgebraicRootRepresentation::from_exact_value(&components[1])
            )),
        ]);
    }
    match represented_vector_dot_cross(first, second) {
        Classification::Decided([dot, cross]) => {
            let dot = represented_affine_coordinate(&[(&dot, scale_product)], &Real::zero());
            let cross = represented_affine_coordinate(&[(&cross, scale_product)], &Real::zero());
            dot.zip(cross).map(|(dot, cross)| [dot, cross])
        }
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    }
}

/// Project an exact contact radial onto the frame radial and its oriented
/// perpendicular. Scale both products by the signed radius and the cross
/// by the traversal turn. Retain both selected coordinates on success.
pub(super) fn represented_circle_dot_cross_from_exact_radial(
    frame: &BezierRepresentedSelectedRadialCircleFrame2,
    contact_radial: &[Real; 2],
    turn: &Real,
) -> Classification<[AlgebraicRootRepresentation; 2]> {
    let x_scale = &frame.signed_radius * contact_radial[0].clone();
    let y_scale = &frame.signed_radius * contact_radial[1].clone();
    let dot = represented_affine_coordinate(
        &[
            (&frame.unit_radial[0], &x_scale),
            (&frame.unit_radial[1], &y_scale),
        ],
        &Real::zero(),
    );
    let cross_x_scale = &frame.signed_radius * contact_radial[1].clone();
    let cross_y_scale = -(&frame.signed_radius * contact_radial[0].clone());
    let cross = represented_affine_coordinate(
        &[
            (&frame.unit_radial[0], &cross_x_scale),
            (&frame.unit_radial[1], &cross_y_scale),
        ],
        &Real::zero(),
    );
    let (dot, cross) = decided!(dot.zip(cross));
    let oriented_cross = decided!(represented_affine_coordinate(
        &[(&cross, turn)],
        &Real::zero()
    ));
    Classification::Decided([dot, oriented_cross])
}

/// Bound the linear expression in the signed radius times the two unit
/// radial coordinates. Try 0, 2, 4 and 8 refinement steps. Return a strict
/// sign from a one-sided enclosure or zero from an exact zero box. Invalid
/// local evidence and inconclusive bounds decline the filter. A reached shared
/// work limit terminates the query, including when the old box still encloses the root.
/// A refused coordinate copy stops before testing the enclosure.
pub(super) fn represented_exact_radial_linear_sign(
    frame: &BezierRepresentedSelectedRadialCircleFrame2,
    x_scale: &Real,
    y_scale: &Real,
    offset: &Real,
) -> Classification<Option<RealSign>> {
    decided!(crate::policy::classification_after_work(
        Classification::Decided(())
    ));
    if !frame
        .unit_radial
        .iter()
        .all(AlgebraicRootRepresentation::has_valid_local_evidence)
    {
        return Classification::Decided(None);
    }
    let x_scale = x_scale * &frame.signed_radius;
    let y_scale = y_scale * &frame.signed_radius;
    for refinement_steps in [0, 2, 4, 8] {
        let x = decided!(refine_source_bounds(
            &frame.unit_radial[0],
            refinement_steps
        ));
        let y = decided!(refine_source_bounds(
            &frame.unit_radial[1],
            refinement_steps
        ));
        decided!(crate::policy::classification_after_work(
            Classification::Decided(())
        ));
        let interval = |source: &AlgebraicRootRepresentation, scale: &Real| {
            RealInterval {
                lower: source.interval.lower.clone(),
                upper: source.interval.upper.clone(),
            }
            .multiply(&RealInterval {
                lower: scale.clone(),
                upper: scale.clone(),
            })
        };
        let Some(x_term) = interval(&x, &x_scale) else {
            return Classification::Decided(None);
        };
        let Some(y_term) = interval(&y, &y_scale) else {
            return Classification::Decided(None);
        };
        let value = RealInterval {
            lower: offset.clone(),
            upper: offset.clone(),
        }
        .add(&x_term)
        .add(&y_term);
        if compare_reals(&value.upper, &Real::zero(), &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Less)
        {
            return Classification::Decided(Some(RealSign::Negative));
        }
        if compare_reals(&value.lower, &Real::zero(), &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Greater)
        {
            return Classification::Decided(Some(RealSign::Positive));
        }
        if value.lower == Real::zero() && value.upper == Real::zero() {
            return Classification::Decided(Some(RealSign::Zero));
        }
    }
    Classification::Decided(None)
}

/// Locate an on-circle radial by an inexpensive oriented-cross enclosure.
/// If that filter cannot distinguish an endpoint, construct the two selected
/// products and use their semicircle parameter proof before dropping the parameter.
pub(super) fn represented_circle_contact_location_from_exact_radial(
    frame: &BezierRepresentedSelectedRadialCircleFrame2,
    contact_radial: &[Real; 2],
    radius_squared: &Real,
    turn: &Real,
) -> CurveResult<Classification<Option<BezierAlgebraicCuspSemicircleContactLocation2>>> {
    let cross_x = &contact_radial[1] * turn;
    let cross_y = -(&contact_radial[0] * turn);
    match decided!(
        represented_exact_radial_linear_sign(frame, &cross_x, &cross_y, &Real::zero()),
        Ok
    ) {
        Some(RealSign::Positive) => {
            return Ok(Classification::Decided(Some(
                BezierAlgebraicCuspSemicircleContactLocation2::Interior,
            )));
        }
        Some(RealSign::Negative) => return Ok(Classification::Decided(None)),
        Some(RealSign::Zero) | None => {}
    }
    let [dot, cross] = decided!(
        represented_circle_dot_cross_from_exact_radial(frame, contact_radial, turn),
        Ok
    );
    Ok(
        represented_circle_contact_location_parameter_from_dot_cross(dot, cross, radius_squared)?
            .map(|contact| contact.map(|(location, _)| location)),
    )
}

/// Clipping the wide bracket for (1 − 8t³)² needs a separate
/// coefficient row. Refusing it cannot change the original selector.
/// Retry must still recover t = 1/2 with its repeated root.
#[cfg(test)]
#[test]
fn admission_regression_interior_clip() {
    use crate::test_support::{after_denial, decided_ok, ratio, repeated_half_root};
    let source = repeated_half_root();
    let original = source.clone();
    let import = || represented_strict_interior_bezier_parameter(&source);
    after_denial(|| {
        assert_eq!(
            import(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        );
    });
    assert_eq!(
        crate::bezier_offset::refuse_matching_row::<Real, _>(7, 0, import),
        Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable
        ))
    );
    assert_eq!(source, original);
    let parameter = decided_ok(import());
    assert_eq!(
        decided_ok(parameter.cmp_by_refinement_with_policy(
            &BezierParameter2::Exact(ratio(1, 2)),
            &CurveContext::STRICT
        )),
        std::cmp::Ordering::Equal
    );
}
