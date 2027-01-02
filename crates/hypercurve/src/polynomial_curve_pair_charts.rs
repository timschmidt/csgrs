//! Relative similarities retain both selected source parameters.
use super::*;
use crate::bezier_split::CurveParameterDomain2;
use hypersolve::bivariate_arithmetic::bivariate_scale;

/// Bidirectional correspondence between two selected graph charts on a common closed subarc.
#[derive(Clone, Debug)]
pub(crate) struct PolynomialPairCorrespondence2 {
    /// Original branches used to evaluate a world point and recover its parameter in the other chart.
    curves: [Curve2; 2],
    /// Paired parameter intervals whose corresponding ends describe the same world points.
    ranges: [CurveParameterRange2; 2],
}

impl PolynomialPairCorrespondence2 {
    /// Evaluate in the starting chart and locate the point on the opposite branch.
    /// Return no parameter outside either retained range and propagate unavailable predicates.
    pub(crate) fn map_parameter(
        &self,
        parameter: &CurveParameter2,
        forward: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        let from = usize::from(!forward);
        let to = 1 - from;
        ExactCurveError::classify_result((|| {
            if !decided(
                CurveParameterDomain2::new(&self.ranges[from], None)
                    .contains_finite_parameter(parameter, policy)
                    .map_err(invalid)?,
            )? {
                return Ok(None);
            }
            let point = self.curves[from]
                .point_at_with_policy(parameter, policy)?
                .into_value();
            let value = branch(&self.curves[to]).point_parameter(&point, policy)?;
            match value {
                Some(value)
                    if decided(
                        CurveParameterDomain2::new(&self.ranges[to], None)
                            .contains_finite_parameter(&value, policy)
                            .map_err(invalid)?,
                    )? =>
                {
                    Ok(Some(value))
                }
                _ => Ok(None),
            }
        })())
    }

    /// Intersect both trims through forward and inverse parameter transport on the selected overlap.
    pub(crate) fn clipped_ranges(
        &self,
        first: &CurveParameterRange2,
        second: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(CurveParameterRange2, CurveParameterRange2)>>> {
        crate::bezier_split::clip_corresponding_parameter_ranges(
            &self.ranges[0],
            &self.ranges[1],
            first,
            second,
            policy,
            |p| self.map_parameter(p, true, policy),
            |p| self.map_parameter(p, false, policy),
        )
    }
}

/// Borrow the implicit branch selected by the polynomial-pair dispatcher.
fn branch(curve: &Curve2) -> &PolynomialCurveBranch2 {
    curve.polynomial_branch().expect("selected polynomial pair")
}
/// Use the unit similarity for a world chart. Its coefficients are exact,
/// but a denied work scope still prevents constructing the map.
fn identity() -> ExactCurveResult<Similarity2> {
    Similarity2::try_from_real_affine(1.into(), 0.into(), 0.into(), 1.into(), 0.into(), 0.into())
        .map_err(invalid)
}
/// Compose a polynomial with the exact similarity and take the numerator of its unit-denominator form.
fn pullback(
    polynomial: &BivariatePolynomial,
    map: &Similarity2,
) -> ExactCurveResult<BivariatePolynomial> {
    let map = decided(crate::RationalMap2::from_similarity(map))?;
    let weight = decided(crate::storage::first_variable(&[Real::one()]))?;
    decided(map.pullback(polynomial, &weight)).map(|(numerator, _)| numerator)
}
/// Record a parameter in the single graph span with the identity local chart.
fn location(parameter: CurveParameter2) -> CurveLocation2 {
    CurveLocation2 {
        span_index: 0,
        span_range: CurveSpanRange2::from_affine_chart(&Real::one(), &Real::zero()),
        local_parameter: parameter,
    }
}

/// Recover the second chart's ordinate partial by applying the second
/// column of the inverse linear map to the pulled-back gradient. Keep
/// the determinant in the first chart. Refusing either partial or the
/// sum discards all forms before the caller can reuse them.
fn relative_tangent_forms(
    supports: &[BivariatePolynomial; 2],
    both_shared: bool,
    inverse_relative: &Similarity2,
) -> ExactCurveResult<TangentForms> {
    let mut forms = TangentForms::new(&supports[0], &supports[1], both_shared)?;
    let (_, bb, _, bd, _, _) = inverse_relative.affine_components();
    let ordinate = || {
        let x = bivariate_scale(
            supports[1].partial_derivative(CurveResultantParameter::First)?,
            bb,
        );
        let y = bivariate_scale(
            supports[1].partial_derivative(CurveResultantParameter::Second)?,
            bd,
        );
        x.sum(&y)
    };
    forms.second_y = pair_storage(crate::storage::coefficient_storage(ordinate()))?;
    Ok(forms)
}

/// Intersect graph charts when their relative similarity has six provably rational coefficients.
/// Return no dispatch result for retained rational maps or unavailable coefficient normal forms.
/// A resultant supplies candidates. Common components additionally require transported endpoint cuts
/// and branch selection on each intervening interval. Both retained curves determine contact parameters
/// and traversal contributes to the reported tangent sign. Both charts remain
/// available for inversion. A refused grid, cut list or shared map stops
/// the whole pair. Coverage tests read the accepted overlap ranges directly.
pub(super) fn intersect(
    first: &Curve2,
    second: &Curve2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CurveIntersectionResult2>> {
    let (a, b) = (branch(first), branch(second));
    if !a.rational_maps().is_empty() || !b.rational_maps().is_empty() {
        return Ok(None);
    }
    let a_image = a.image_transform().cloned().map_or_else(identity, Ok)?;
    let b_image = b.image_transform().cloned().map_or_else(identity, Ok)?;
    let relative = a_image.then(&b_image.inverse().map_err(invalid)?);
    let (aa, ab, ac, ad, ax, ay) = relative.affine_components();
    let normalized =
        [aa, ab, ac, ad, ax, ay].map(|value| value.exact_rational_normal_form().map(Real::new));
    let [Some(aa), Some(ab), Some(ac), Some(ad), Some(ax), Some(ay)] = normalized else {
        return Ok(None);
    };
    // This is a proved rational query view. The original image definitions
    // and their shared dependencies remain on both retained operands.
    let relative = Similarity2::try_from_real_affine(aa, ab, ac, ad, ax, ay).map_err(invalid)?;
    let inverse_relative = relative.inverse().map_err(invalid)?;
    let inverse_world = a_image.inverse().map_err(invalid)?;
    let original = [
        pair_storage(crate::storage::copy_bivariate(
            a.topology().graph_equation(),
        ))?,
        pullback(b.topology().graph_equation(), &relative)?,
    ];
    let supports;
    let coefficients = resultant(&original)?;
    let shared = polynomial_is_zero(&coefficients, policy)?;
    let mut both_shared = false;
    let candidates;
    if shared {
        let components = decided(
            hypersolve::bivariate_components::extract_bivariate_system_components(
                original,
                CurveIntersectionResultantConfig::default(),
            ),
        )?;
        let support = components
            .support
            .ok_or_else(|| blocked(UncertaintyReason::Unsupported))?;
        let a_shared = a.selects_component(&support, policy)?;
        let b_shared = b.selects_component(&pullback(&support, &inverse_relative)?, policy)?;
        both_shared = a_shared && b_shared;
        candidates = if both_shared {
            Vec::new()
        } else {
            a.section_abscissas(resultant(&components.residual_equations)?)?
        };
        supports = selected_supports(support, components.residual_equations, a_shared, b_shared)?;
    } else {
        supports = original;
        candidates = a.section_abscissas(coefficients)?;
    }
    let [low, high] = decided(
        first
            .parameter_domain()
            .ordered_endpoints(policy)
            .map_err(invalid)?,
    )?;
    // A graph chart is injective and regular in its open slab. Common selected
    // arcs can enter/leave one another only through an endpoint. Transport all
    // endpoints before testing the intervening connected intervals.
    let mut cuts = Vec::new();
    if shared {
        // At most two native ends and two transported ends.
        cuts = pair_storage(crate::storage::workspace(4))?;
        cuts.extend([low.clone(), high.clone()]);
        for parameter in [
            second.parameter_domain().start(),
            second.parameter_domain().end(),
        ] {
            let point = second.point_at_with_policy(parameter, policy)?.into_value();
            if let Some(value) = a.point_parameter(&point, policy)? {
                insert(&mut cuts, value, policy)?;
            }
        }
    }
    let mut overlaps = Vec::new();
    if both_shared {
        for ends in cuts.windows(2) {
            let sample = CurveParameter2::from(decided(
                ends[0]
                    .strict_scalar_between_ordered(&ends[1], policy)
                    .map_err(invalid)?,
            )?);
            let point = first.point_at_with_policy(&sample, policy)?.into_value();
            if b.point_parameter(&point, policy)?.is_none() {
                continue;
            }
            let transport = |end: &CurveParameter2| {
                let point = first.point_at_with_policy(end, policy)?.into_value();
                b.point_parameter(&point, policy)?.ok_or_else(|| {
                    invalid(CurveError::Topology(
                        "a closed common arc lost its endpoint".into(),
                    ))
                })
            };
            let second_ends = [transport(&ends[0])?, transport(&ends[1])?];
            let increasing = order(&second_ends[0], &second_ends[1], policy)?;
            if increasing.is_eq() {
                return Err(invalid(CurveError::Topology(
                    "injective common charts have collapsed parameter transport".into(),
                )));
            }
            let (start, end) = if first.source_traversal_is_reversed() {
                (1, 0)
            } else {
                (0, 1)
            };
            let first_range =
                CurveParameterRange2::new_validated(ends[start].clone(), ends[end].clone());
            let second_range = CurveParameterRange2::new_validated(
                second_ends[start].clone(),
                second_ends[end].clone(),
            );
            let same = increasing.is_lt()
                ^ first.source_traversal_is_reversed()
                ^ second.source_traversal_is_reversed();
            let families = [first.family(), second.family()];
            let source = CurveOverlapCorrespondence2::share_source(
                PolynomialPairCorrespondence2 {
                    curves: [first.clone(), second.clone()],
                    ranges: [first_range.clone(), second_range.clone()],
                },
                CurveOperation2::Intersection,
                families,
            )?;
            append_intersection_entries(
                families,
                &mut overlaps,
                [CurveIntersectionOverlap2 {
                    first_span_index: 0,
                    second_span_index: 0,
                    first_range,
                    second_range,
                    orientation: if same {
                        CurveOverlapOrientation2::Same
                    } else {
                        CurveOverlapOrientation2::Reversed
                    },
                    endpoint_inclusion: [true, true],
                    parameter_correspondence: CurveOverlapCorrespondence2::PolynomialPair(source),
                }],
            )?;
        }
    }
    let mut retained = Vec::new();
    for value in candidates.into_iter().chain(cuts) {
        if order(&value, low, policy)?.is_lt() || order(&value, high, policy)?.is_gt() {
            continue;
        }
        insert(&mut retained, value, policy)?;
    }
    let forms = once_cell::unsync::OnceCell::new();
    let mut contacts = Vec::new();
    for value in retained {
        let mut on_overlap = false;
        for overlap in &overlaps {
            let range = overlap.first_range();
            let (low, high) = if first.source_traversal_is_reversed() {
                (range.end(), range.start())
            } else {
                (range.start(), range.end())
            };
            if !order(&value, low, policy)?.is_lt() && !order(&value, high, policy)?.is_gt() {
                on_overlap = true;
                break;
            }
        }
        if on_overlap {
            continue;
        }
        let first_parameter = local_parameter(first, &value, policy)?;
        let point = first
            .point_at_with_policy(&first_parameter, policy)?
            .into_value();
        let Some(second_parameter) = b.point_parameter(&point, policy)? else {
            continue;
        };
        let source = CurvePoint2::from(
            crate::bezier_offset::BezierSimilarityPoint2::new(
                point.clone(),
                inverse_world.clone(),
                policy,
            )
            .map_err(invalid)?,
        );
        let forms = forms.get_or_try_init(|| {
            relative_tangent_forms(&supports, both_shared, &inverse_relative)
        })?;
        let tangent_cross_sign = forms.cross(&source, policy)?.map(|sign| {
            if a_image.reverses_orientation()
                ^ relative.reverses_orientation()
                ^ first.source_traversal_is_reversed()
                ^ second.source_traversal_is_reversed()
            {
                negate(sign)
            } else {
                sign
            }
        });
        append_intersection_entries(
            [first.family(), second.family()],
            &mut contacts,
            [CurveIntersectionContact2 {
                first: location(first_parameter),
                second: location(second_parameter),
                point,
                certified_transverse: tangent_cross_sign.is_some_and(|s| s != RealSign::Zero),
                tangent_cross_sign,
            }],
        )?;
    }
    Ok(Some(publish_complete_intersection(
        [first.family(), second.family()],
        1,
        contacts,
        overlaps,
    )?))
}

/// Retaining a new cut can need storage. Equal cuts require no growth,
/// and a refused insertion must leave all earlier parameters intact.
#[test]
fn ordered_cut_growth_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut values = vec![CurveParameter2::from(Real::one())];
        let denied = crate::storage::interrupt_growth::<CurveParameter2, _>(0, None, || {
            insert(&mut values, Real::one().into(), &policy).unwrap();
            insert(&mut values, Real::zero().into(), &policy)
        });
        assert_eq!(
            denied.unwrap_err(),
            span_pair_storage_error([CurveFamily2::ImplicitPolynomial; 2])
        );
        assert_eq!(values, [CurveParameter2::from(Real::one())]);
        insert(&mut values, Real::zero().into(), &policy).unwrap();
        assert_eq!(
            values,
            [CurveParameter2::from(Real::zero()), Real::one().into()]
        );
    }
}

/// A world-coordinate branch still needs a certified identity.
#[test]
fn relative_chart_identity_stops_on_work_denial() {
    let curve = crate::test_support::polynomial_diagonal();
    let attempt = || intersect(&curve, &curve, &CurveContext::STRICT);
    crate::test_support::after_denial(|| {
        assert!(matches!(attempt(),Err(ExactCurveError::Blocked(b))
            if b.reason()==UncertaintyReason::BudgetExhausted && b.family()==Some(curve.family())));
    });
    assert!(attempt().unwrap().is_some());
}

/// A quarter turn sends the second ordinate direction to (1,0).
/// The pulled-back equation 2y+x⁵ therefore contributes 5x⁴. After the
/// two original gradients, refuse each new partial and the six-row sum.
#[test]
fn relative_tangent_grid_retry() {
    use crate::bezier_offset::refuse_matching_row;
    use crate::test_support::{bivariate, check_rational_dispatch};
    let supports = [
        bivariate(&[&[0, 1], &[], &[], &[], &[], &[1]]),
        bivariate(&[&[0, 2], &[], &[], &[], &[], &[1]]),
    ];
    let inverse = Similarity2::try_from_real_affine(
        0.into(),
        1.into(),
        (-1).into(),
        0.into(),
        0.into(),
        0.into(),
    )
    .unwrap();
    let query = || relative_tangent_forms(&supports, false, &inverse).map(|v| v.second_y);
    for (rows, skip) in [(5, 2), (6, 2), (6, 3)] {
        assert_eq!(
            refuse_matching_row::<Vec<Real>, _>(rows, skip, query),
            Err(span_pair_storage_error(
                [CurveFamily2::ImplicitPolynomial; 2]
            ))
        );
    }
    let expected = bivariate(&[&[0], &[0], &[0], &[0], &[5], &[0]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let value = crate::evaluate_under(policy.predicate_policy(), || {
            check_rational_dispatch((0, 8), query)
        })
        .certified()
        .unwrap()
        .unwrap();
        assert_eq!(value, expected);
    }
}
