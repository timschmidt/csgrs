//! Native rational preimages retain the query's selected coefficient field.
use super::*;
use crate::bezier_split::CurveParameterDomain2;
use crate::curve_point::CurvePointData2;
use crate::polynomial_point::PolynomialPoint2;
use crate::storage;
use crate::{BezierParallelSource2, CurveFamily2, CurveParameterRange2, CurveParameterSet2};

/// Each point or interval in a source span and the inclusion of its lower and upper ends.
pub(super) type SpanPreimages = Vec<(CurveParameterSet2, [bool; 2])>;
use hyperreal::RealSign;
use hypersolve::BivariatePolynomial;

/// Preserve the intersection operation when a predicate leaves a candidate undecided.
fn decide<T>(value: Classification<T>) -> ExactCurveResult<T> {
    ExactCurveError::decided(CurveOperation2::Intersection, value)
}

/// Recover the original parameter from a certified native parallel point, including a resolved endpoint,
/// when the signed distance proves zero and the rational source matches.
fn retained_zero_distance_parameter(
    source: &RationalBezier2,
    point: &CurvePoint2,
) -> Classification<Option<CurveParameter2>> {
    use crate::policy::{decided_after_work, optional_coordinate_proof, optional_predicate};
    let resolved;
    let point = if let CurvePointData2::Endpoint(endpoint) = &point.0 {
        let Some(image) = decided!(optional_coordinate_proof(
            endpoint.resolve(&CurveContext::STRICT)
        ))
        .flatten() else {
            return Classification::Decided(None);
        };
        resolved = image;
        &resolved
    } else {
        point
    };
    let CurvePointData2::AnalyticParallel(image) = &point.0 else {
        return decided_after_work(None);
    };
    let Some((parallel, parameter)) = image.native_parallel_evaluation() else {
        return decided_after_work(None);
    };
    let BezierParallelSource2::Rational(original) = parallel.source() else {
        return decided_after_work(None);
    };
    decided_after_work(
        (source == original
            && decided!(optional_predicate(parallel.strict_distance_is_zero())) == Some(true))
        .then_some(parameter),
    )
}

/// Use a unique retained visit only if the source is defined and injective on the unit chart and both
/// the query parameter and requested range lie in that chart. Missing evidence permits general root
/// isolation, while a resource refusal stops the inverse query.
fn retained_injective_preimages(
    source: &RationalBezier2,
    range: &CurveParameterRange2,
    point: &CurvePoint2,
) -> Classification<Option<SpanPreimages>> {
    use crate::policy::{optional_coordinate_proof, optional_predicate};
    let Some(parameter) = decided!(retained_zero_distance_parameter(source, point)) else {
        return Classification::Decided(None);
    };
    let strict = &CurveContext::STRICT;
    let unit = CurveParameterRange2::unit();
    let unit_domain = CurveParameterDomain2::new(&unit, None);
    if decided!(optional_coordinate_proof(
        unit_domain.contains_finite_range(range, strict)
    )) != Some(true)
        || decided!(optional_coordinate_proof(
            unit_domain.contains_finite_parameter(&parameter, strict)
        )) != Some(true)
        || !matches!(
            decided!(optional_predicate(source.denominator_sign(&unit))),
            Some(RealSign::Positive | RealSign::Negative)
        )
        || !decided!(source.has_certified_injective_axis(strict))
    {
        return Classification::Decided(None);
    }
    match decided!(optional_coordinate_proof(
        CurveParameterDomain2::new(range, None).contains_finite_parameter(&parameter, strict),
    )) {
        Some(true) => {
            storage::singleton((CurveParameterSet2::Single(parameter), [true; 2])).map(Some)
        }
        Some(false) => Classification::Decided(Some(Vec::new())),
        None => Classification::Decided(None),
    }
}

/// Complete local preimages, with open ends at original denominator zeros.
/// Roots of one original coordinate equation are complete candidates; the
/// second equation, original denominator and active range validate each one.
pub(super) fn parameters(
    source: &RationalBezier2,
    range: &CurveParameterRange2,
    point: &CurvePoint2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<SpanPreimages> {
    if let Some(preimages) = ExactCurveError::decided_for(
        CurveOperation2::Intersection,
        family,
        retained_injective_preimages(source, range, point),
    )? {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "rational-span-inverse",
            "retained-injective-source",
        );
        return Ok(preimages);
    }
    parameters_with_map(source, range, point, family, policy, None)
}

/// Invert a rational image of the finite source range while retaining both the source and map denominator guards.
pub(super) fn mapped_parameters(
    source: &RationalBezier2,
    range: &CurveParameterRange2,
    point: &CurvePoint2,
    family: CurveFamily2,
    policy: &CurveContext,
    map: &crate::RationalMap2,
) -> ExactCurveResult<SpanPreimages> {
    parameters_with_map(source, range, point, family, policy, Some(map))
}

/// Compose one numerator or guard with the univariate homogeneous source chart.
/// The caller supplies a common degree covering all three map coordinates.
fn mapped_coordinate(
    polynomial: &BivariatePolynomial,
    [x, y, w]: [&BivariatePolynomial; 3],
    degree: usize,
    family: CurveFamily2,
) -> ExactCurveResult<Vec<Real>> {
    ExactCurveError::decided_for(
        CurveOperation2::Intersection,
        family,
        crate::storage::compose_column(polynomial, [x, y, w], degree),
    )
}

/// Isolate candidates from one coordinate and replay them against both coordinates on the original range.
/// If both equations vanish identically, split the defined range at its denominator roots.
/// Refusing a coefficient table, guard root, interval or isolated visit
/// blocks the intersection before any prefix can escape.
fn parameters_with_map(
    source: &RationalBezier2,
    range: &CurveParameterRange2,
    point: &CurvePoint2,
    family: CurveFamily2,
    policy: &CurveContext,
    map: Option<&crate::RationalMap2>,
) -> ExactCurveResult<SpanPreimages> {
    let invalid = |cause| ExactCurveError::invalid(CurveOperation2::Intersection, family, cause);
    let basis = source.homogeneous_power_basis().map_err(invalid)?;
    let mapped = map
        .map(|map| {
            let polynomials = [
                &map.numerators()[0],
                &map.numerators()[1],
                map.denominator(),
            ];
            let degree = location_decision(
                family,
                crate::rational_map::common_homogeneous_degree(&polynomials),
            )?;
            let lift = |values| {
                ExactCurveError::decided_for(
                    CurveOperation2::Intersection,
                    family,
                    crate::storage::first_variable(values),
                )
            };
            let x = lift(&basis.x_numerator)?;
            let y = lift(&basis.y_numerator)?;
            let w = lift(&basis.weight)?;
            let compose = |p| mapped_coordinate(p, [&x, &y, &w], degree, family);
            Ok::<_, ExactCurveError>([
                compose(polynomials[0])?,
                compose(polynomials[1])?,
                compose(polynomials[2])?,
            ])
        })
        .transpose()?;
    let (coordinates, weight) = match &mapped {
        Some(values) => (
            [values[0].as_slice(), values[1].as_slice()],
            values[2].as_slice(),
        ),
        None => (
            [basis.x_numerator.as_slice(), basis.y_numerator.as_slice()],
            basis.weight.as_slice(),
        ),
    };

    let (_, bounds) = decide(
        CurveParameterDomain2::new(range, None)
            .finite_envelope(policy)
            .map_err(invalid)?,
    )?;
    let form = |grid| {
        let numerator = location_decision(family, grid)?;
        let unit = location_decision(family, storage::first_variable(&[Real::one()]))?;
        point.rational_form(numerator, unit)
    };
    let coefficient_forms = |coordinate: &[Real], axis| {
        let terms = (0..coordinate.len().max(weight.len())).map(|i| {
            let c = coordinate.get(i).cloned().unwrap_or_else(Real::zero);
            let w = -weight.get(i).cloned().unwrap_or_else(Real::zero);
            // Keep the original two-row x and two-column y layouts.
            form(if axis == 0 {
                storage::first_variable(&[c, w])
            } else {
                storage::bivariate_rows(std::iter::once([c, w].as_slice()))
            })
        });
        location_decision(family, storage::collect_exact(terms)?)
    };
    let mut candidates = None;
    for (axis, coordinate) in coordinates.into_iter().enumerate() {
        if let Some(roots) = PolynomialPoint2::selected_root_candidates(
            coefficient_forms(coordinate, axis)?,
            [bounds[0].clone(), bounds[1].clone()],
            hypersolve::AlgebraicFiberRootIsolationConfig::default(),
            policy,
        )? {
            candidates = Some(roots);
            break;
        }
    }
    let Some(candidates) = candidates else {
        // Identically vanishing equations describe the entire defined domain,
        // including all punctures of the ORIGINAL source and map guards.
        let mut holes: Vec<CurveParameter2> = Vec::new();
        for guard in [Some(basis.weight.as_slice()), map.map(|_| weight)]
            .into_iter()
            .flatten()
        {
            if crate::curve::polynomial_is_zero(guard, policy)? {
                return if guard == basis.weight.as_slice() {
                    Err(invalid(CurveError::ZeroRationalPointDenominator))
                } else {
                    Ok(Vec::new())
                };
            }
            let terms = guard
                .iter()
                .map(|c| form(storage::first_variable(std::slice::from_ref(c))));
            let coefficients = location_decision(family, storage::collect_exact(terms)?)?;
            let roots = PolynomialPoint2::selected_root_candidates(
                coefficients,
                [bounds[0].clone(), bounds[1].clone()],
                hypersolve::AlgebraicFiberRootIsolationConfig::default(),
                policy,
            )?
            .expect("a nonzero guard has isolated roots");
            for root in roots {
                let parameter = decide(
                    crate::bezier_offset::point_affine_form_parameter(
                        &root,
                        &[Real::one(), Real::zero(), Real::zero()],
                        policy,
                    )
                    .map_err(invalid)?,
                )?;
                if !decide(
                    CurveParameterDomain2::new(range, None)
                        .contains_finite_parameter(&parameter, policy)
                        .map_err(invalid)?,
                )? {
                    continue;
                }
                let mut index = 0;
                while index < holes.len()
                    && decide(
                        holes[index]
                            .cmp_by_refinement(&parameter, policy)
                            .map_err(invalid)?,
                    )?
                    .is_lt()
                {
                    index += 1;
                }
                if index == holes.len()
                    || !decide(
                        holes[index]
                            .cmp_by_refinement(&parameter, policy)
                            .map_err(invalid)?,
                    )?
                    .is_eq()
                {
                    location_decision(family, storage::insert(&mut holes, index, parameter))?;
                }
            }
        }
        let [start, end] = decide(range.ordered_endpoints(policy).map_err(invalid)?)?;
        let mut previous = start.clone();
        let mut included = true;
        let mut components = Vec::new();
        for hole in holes {
            if !decide(previous.cmp_by_refinement(&hole, policy).map_err(invalid)?)?.is_eq() {
                location_decision(
                    family,
                    storage::push(
                        &mut components,
                        (
                            CurveParameterSet2::Range(CurveParameterRange2::new_validated(
                                previous,
                                hole.clone(),
                            )),
                            [included, false],
                        ),
                    ),
                )?;
            }
            previous = hole;
            included = false;
        }
        if !decide(previous.cmp_by_refinement(end, policy).map_err(invalid)?)?.is_eq() {
            location_decision(
                family,
                storage::push(
                    &mut components,
                    (
                        CurveParameterSet2::Range(CurveParameterRange2::new_validated(
                            previous,
                            end.clone(),
                        )),
                        [included, true],
                    ),
                ),
            )?;
        }
        return Ok(components);
    };
    let mut parameters = Vec::new();
    for root in candidates {
        let mut parameter = decide(
            crate::bezier_offset::point_affine_form_parameter(
                &root,
                &[Real::one(), Real::zero(), Real::zero()],
                policy,
            )
            .map_err(invalid)?,
        )?;
        if !decide(
            CurveParameterDomain2::new(range, None)
                .contains_finite_parameter(&parameter, policy)
                .map_err(invalid)?,
        )? {
            continue;
        }
        let mut defined = true;
        for guard in [Some(basis.weight.as_slice()), map.map(|_| weight)]
            .into_iter()
            .flatten()
        {
            defined &= decide(parameter.polynomial_sign(guard, policy).map_err(invalid)?)?
                != RealSign::Zero;
        }
        if !defined {
            continue;
        } // Original source and map poles stay excluded.
        for endpoint in [range.start(), range.end()] {
            if decide(
                parameter
                    .cmp_by_refinement(endpoint, policy)
                    .map_err(invalid)?,
            )?
            .is_eq()
            {
                parameter = endpoint.clone();
                break;
            }
        }
        let mut evaluated =
            crate::curve::curve_evaluation::rational_point(source, &parameter, family, policy)?;
        if let Some(map) = map {
            evaluated = evaluated.rational_image_with_policy(map, policy)?;
        }
        if decide(evaluated.same_point(point, policy))? {
            location_decision(
                family,
                storage::push(
                    &mut parameters,
                    (CurveParameterSet2::Single(parameter), [true; 2]),
                ),
            )?;
        }
    }
    Ok(parameters)
}

#[cfg(test)]
mod tests {
    //! Checked dimensions at the map-to-source substitution boundary.
    use super::*;

    /// A power table of length usize::MAX + 1 fails before a refinement is requested.
    #[test]
    fn mapped_coordinate_reports_unrepresentable_storage() {
        let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
        let attempt =
            hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, || {
                mapped_coordinate(&one, [&one; 3], usize::MAX, CurveFamily2::RationalBezier)
            });
        assert_eq!(
            (attempt.usage.refinements, attempt.usage.promotions),
            (0, 0)
        );
        let result = attempt.result.unwrap();
        assert!(matches!(result, Err(ExactCurveError::Blocked(blocker))
            if blocker.reason() == UncertaintyReason::StorageUnavailable));
    }

    /// Substituting x=t keeps 1+t⁶. Refusing its final column must not
    /// return an empty preimage or discard a surviving second variable.
    #[test]
    fn mapped_column_retry() {
        use crate::test_support::{bivariate, decided};
        let x = decided(crate::storage::first_variable(&[0.into(), 1.into()]));
        let one = bivariate(&[&[1]]);
        let f = bivariate(&[&[1], &[], &[], &[], &[], &[], &[1]]);
        let map = || mapped_coordinate(&f, [&x, &one, &one], 6, CurveFamily2::RationalBezier);
        assert!(
            matches!(crate::storage::with_refused_workspace(7,0,map),Err(ExactCurveError::Blocked(blocker)) if blocker.reason()==UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(map().unwrap(), [1, 0, 0, 0, 0, 0, 1].map(Real::from));
        let y = bivariate(&[&[0, 1]]);
        assert!(
            matches!(mapped_coordinate(&x,[&y,&one,&one],1,CurveFamily2::RationalBezier), Err(ExactCurveError::Blocked(blocker)) if blocker.reason()==UncertaintyReason::Unsupported)
        );
    }
}
