//! Selected graph guard domains and consuming operations.
use super::*;

/// Map every defined source point to (2, 3), retaining every zero of the supplied denominator.
fn constant_map_with_guard(guard: BivariatePolynomial) -> RationalMap2 {
    use hypersolve::bivariate_arithmetic::bivariate_scale;
    RationalMap2::new(
        [
            bivariate_scale(guard.clone(), &2.into()),
            bivariate_scale(guard.clone(), &3.into()),
        ],
        guard,
    )
}
/// Select the positive square-root graph through (1/4, 1/2), optionally adjoining the separate y = 2 support.
fn sqrt_branch_with_components(extra: bool) -> Curve2 {
    let equation = p(vec![vec![0, 0, 1], vec![-1]]);
    let equation = if extra {
        hypersolve::bivariate_arithmetic::bivariate_multiply(&equation, &p(vec![vec![-2, 1]]))
    } else {
        equation
    };
    let candidates = branches(
        equation,
        [Real::zero(), Real::one()],
        [Real::zero(), 3.into()],
    );
    let point: CurvePoint2 = Point2::new(q(1, 4), q(1, 2)).into();
    candidates
        .into_iter()
        .find(|curve| {
            curve
                .point_at(&q(1, 4).into())
                .unwrap()
                .coincides_with(&point)
                .unwrap()
        })
        .unwrap()
}

/// Check five original shared-section queries and their certified visit counts under both policies.
#[test]
fn implicit_shared_sections_preserve_original_five_case_census() {
    use support::IntoCertified;
    let alpha: CurveParameter2 = hypercurve::BezierParameterPolynomial::try_new_power_basis(
        [1, -3, 1].map(Real::from).to_vec(),
    )
    .unwrap()
    .isolate_unit_interval_roots()
    .unwrap()[0]
        .clone()
        .into();
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        support::under(&policy, || -> hypercurve::ExactCurveResult<()> {
            #[cfg(feature = "dispatch-trace")]
            let _recording = hyperreal::dispatch_trace::recording_scope();
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let source = branches(
                p(vec![vec![0, 0, 1], vec![-1]]),
                [0.into(), 1.into()],
                [0.into(), 1.into()],
            )
            .remove(0);
            let shared = sqrt_branch_with_components(true);
            for (curve, d, expected) in [
                (&source, p(vec![vec![-1], vec![2]]), vec![q(1, 2).into()]),
                (&source, p(vec![vec![-1, 2]]), vec![q(1, 4).into()]),
                (
                    &source,
                    p(vec![vec![0, 1], vec![-1]]),
                    vec![Real::zero().into(), Real::one().into()],
                ),
                (&source, p(vec![vec![-1, 1], vec![1]]), vec![alpha.clone()]),
                (&shared, p(vec![vec![-2, 1]]), vec![]),
            ] {
                let squared = hypersolve::bivariate_arithmetic::bivariate_multiply(&d, &d);
                let map = RationalMap2::new([d, squared], p(vec![vec![1]]));
                let actual = locations(curve, &map, &Point2::from_values(0, 0).into());
                assert_eq!(actual.len(), expected.len());
                for (actual, expected) in actual.iter().zip(&expected) {
                    assert_eq!(actual.compare(expected).unwrap(), Ordering::Equal);
                }
            }
            #[cfg(feature = "dispatch-trace")]
            assert_eq!(
                hyperreal::dispatch_trace::take()
                    .iter()
                    .filter(|entry| {
                        entry.layer == "hypercurve"
                            && entry.operation == "polynomial-section"
                            && entry.path == "reuse-zero-projection"
                    })
                    .map(|entry| entry.count)
                    .sum::<u64>(),
                1,
                "the shared-component retry must reuse its checked ordinary projection"
            );
            Ok(())
        })
        .unwrap()
        .into_certified();
    }
}

/// Keep isolated and repeated roots on the selected graph while enforcing the original denominator.
#[test]
fn implicit_unselected_common_support_retains_isolated_contacts_and_original_guards() {
    use hypersolve::bivariate_arithmetic::bivariate_multiply;
    use support::IntoCertified;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        support::under(&policy, || -> hypercurve::ExactCurveResult<()> {
            let source = sqrt_branch_with_components(true);
            let query = Point2::from_values(0, 0).into();
            let common = p(vec![vec![-2, 1]]);
            for (section, expected) in [
                (p(vec![vec![-1], vec![2]]), vec![q(1, 2).into()]),
                (
                    p(vec![vec![0, 1], vec![-1]]),
                    vec![Real::zero().into(), Real::one().into()],
                ),
                // A double zero is still one location; it is not an overlap.
                (p(vec![vec![1], vec![-4], vec![4]]), vec![q(1, 2).into()]),
            ] {
                let d = bivariate_multiply(&common, &section);
                let square = bivariate_multiply(&d, &d);
                let map = RationalMap2::new([d.clone(), square.clone()], p(vec![vec![1]]));
                for curve in [source.clone(), source.reversed()?] {
                    let actual = locations(&curve, &map, &query);
                    assert_eq!(actual.len(), expected.len());
                    for (actual, expected) in actual.iter().zip(&expected) {
                        assert_eq!(actual.compare(expected).unwrap(), Ordering::Equal);
                    }
                }
                // A zero of the original denominator remains excluded even
                // when both image numerators vanish at the same parameter.
                let guarded = RationalMap2::new([d, square], section);
                assert!(locations(&source, &guarded, &query).is_empty());
            }
            Ok(())
        })
        .unwrap()
        .into_certified();
    }
}

/// Locate the contact with an independently selected square root and exclude it after a disjoint trim.
#[test]
fn implicit_shared_sections_accept_independent_algebraic_query_fields_and_retained_maps() {
    use support::IntoCertified;
    // a=1/sqrt(2) is selected independently of the source decomposition.
    let alpha: CurveParameter2 = hypercurve::BezierParameterPolynomial::try_new_power_basis(
        [-1, 0, 2].map(Real::from).to_vec(),
    )
    .unwrap()
    .isolate_unit_interval_roots()
    .unwrap()[0]
        .clone()
        .into();
    let query = monomials(2, 1, 2).point_at(&alpha).unwrap();
    assert!(query.coordinates().is_none());
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        support::under(&policy, || -> hypercurve::ExactCurveResult<()> {
            // F=(y²-x)(2y²-1), with an unselected y=a component.
            let f = hypersolve::bivariate_arithmetic::bivariate_multiply(
                &p(vec![vec![0, 0, 1], vec![-1]]),
                &p(vec![vec![-1, 0, 2]]),
            );
            let source = branches(f, [0.into(), 1.into()], [0.into(), 1.into()])
                .into_iter()
                .find(|curve| {
                    curve.point_at(&q(1, 4).into()).is_ok_and(|p| {
                        p.coincides_with(&Point2::new(q(1, 4), q(1, 2)).into())
                            .unwrap()
                    })
                })
                .unwrap();
            let map = RationalMap2::new(
                [p(vec![vec![0, 1]]), p(vec![vec![0, 0, 1]])],
                p(vec![vec![1]]),
            );
            let actual = locations(&source, &map, &query);
            assert_eq!(actual.len(), 1);
            assert_eq!(actual[0].compare(&q(1, 2).into()).unwrap(), Ordering::Equal);
            let image = source.rational_image(&map)?;
            let CurvePointLocations2::Locations(visits) = image.point_locations(&query)? else {
                panic!("one selected endpoint contact")
            };
            assert_eq!(visits.len(), 1);
            let parameter = visits[0].parameter()?;
            assert_eq!(parameter.compare(&q(1, 2).into()).unwrap(), Ordering::Equal);
            assert!(image.point_at(&parameter)?.coincides_with(&query)?);
            let trim = source
                .subcurve(Real::zero().into(), q(1, 4).into())?
                .reversed()?;
            assert!(locations(&trim, &map, &query).is_empty());
            Ok(())
        })
        .unwrap()
        .into_certified();
    }
}

/// Recover the endpoint shared with an independently isolated degree-five ordinate.
#[test]
fn implicit_shared_sections_keep_independent_quintic_endpoint_incidence() {
    use support::IntoCertified;
    // g(a)=0 is irreducible: its reciprocal is Eisenstein at 2.
    let coefficients = [-1, 2, 2, 2, 2, 2];
    let alpha: CurveParameter2 = hypercurve::BezierParameterPolynomial::try_new_power_basis(
        coefficients.map(Real::from).to_vec(),
    )
    .unwrap()
    .isolate_unit_interval_roots()
    .unwrap()[0]
        .clone()
        .into();
    let query = monomials(2, 1, 2).point_at(&alpha).unwrap();
    assert!(query.coordinates().is_none());
    // Writing g(a)=E(a²)+a*O(a²), E²-t*O² gives this independent
    // polynomial for t=a². It is strictly decreasing on [0,1].
    let expected: CurveParameter2 = hypercurve::BezierParameterPolynomial::try_new_power_basis(
        [1, -8, -8, -4, -4, -4].map(Real::from).to_vec(),
    )
    .unwrap()
    .isolate_unit_interval_roots()
    .unwrap()[0]
        .clone()
        .into();
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        support::under(&policy, || -> hypercurve::ExactCurveResult<()> {
            let f = hypersolve::bivariate_arithmetic::bivariate_multiply(
                &p(vec![vec![0, 0, 1], vec![-1]]),
                &p(vec![coefficients.to_vec()]),
            );
            let source = branches(f, [0.into(), 1.into()], [0.into(), 1.into()])
                .into_iter()
                .find(|curve| {
                    curve.point_at(&q(1, 100).into()).is_ok_and(|p| {
                        p.coincides_with(&Point2::new(q(1, 100), q(1, 10)).into())
                            .unwrap()
                    })
                })
                .unwrap();
            let map = RationalMap2::new(
                [p(vec![vec![0, 1]]), p(vec![vec![0, 0, 1]])],
                p(vec![vec![1]]),
            );
            let actual = locations(&source, &map, &query);
            assert_eq!(actual.len(), 1);
            assert_eq!(actual[0].compare(&expected).unwrap(), Ordering::Equal);
            let point = source.point_at(&actual[0])?;
            assert!(point.coordinates().is_none());
            assert!(point.rational_image(&map)?.coincides_with(&query)?);
            let CurvePointLocations2::Locations(visits) =
                source.rational_image(&map)?.point_locations(&query)?
            else {
                panic!("one selected quintic endpoint")
            };
            assert_eq!(visits.len(), 1);
            assert_eq!(
                visits[0].parameter()?.compare(&expected).unwrap(),
                Ordering::Equal
            );
            Ok(())
        })
        .unwrap()
        .into_certified();
    }
}

/// Distinguish zero work, cancellation, certified absence after retry and an invalid zero denominator.
#[test]
fn implicit_shared_section_budgets_cancellation_and_retry_keep_empty_success_distinct() {
    let source = sqrt_branch_with_components(true);
    let d = p(vec![vec![-2, 1]]);
    let map = RationalMap2::new(
        [
            d.clone(),
            hypersolve::bivariate_arithmetic::bivariate_multiply(&d, &d),
        ],
        p(vec![vec![1]]),
    );
    let query = Point2::from_values(0, 0).into();
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
        hypercurve::PredicatePolicy::STRICT,
    ] {
        let refused =
            hypercurve::evaluate_with_budget(policy, hypercurve::WorkBudget::ZERO, || {
                source.rational_image_point_locations(&map, &query)
            });
        let exhausted = refused.result.unwrap_err();
        assert_eq!(exhausted.limit(), 0);
        assert!(exhausted.requested() > 0);
        let token = hypercurve::CancellationToken::new();
        token.cancel();
        let cancelled = hypercurve::evaluate_with_cancellable_budget(
            policy,
            hypercurve::WorkBudget::UNLIMITED,
            &token,
            || source.rational_image_point_locations(&map, &query),
        );
        assert_eq!(
            cancelled.result.unwrap_err().kind(),
            hypercurve::WorkKind::Cancellation
        );
        let retry = hypercurve::evaluate_with_budget(
            policy,
            hypercurve::WorkBudget {
                promotions: 100_000,
                refinements: 1_000_000,
            },
            || source.rational_image_point_locations(&map, &query),
        );
        let outcome = retry.result.unwrap();
        assert!(
            matches!(outcome.certified().unwrap().unwrap(), CurvePointLocations2::Locations(points) if points.is_empty())
        );
        assert!(matches!(
            source.rational_image_point_locations(
                &RationalMap2::new([d.clone(), d.clone()], p(vec![])),
                &query
            ),
            Err(hypercurve::ExactCurveError::Invalid { .. })
        ));
    }
}

/// Require an explicit unsupported outcome for a continuous shared section lacking a parameter correspondence.
#[test]
fn implicit_selected_continuous_sections_require_a_correspondence() {
    // The new finite-candidate projection must never turn a selected common
    // support into an empty finite section. General continuous sections remain
    // an explicit implementation gap until a domain correspondence is carried.
    let f = hypersolve::bivariate_arithmetic::bivariate_multiply(
        &p(vec![vec![0, 0, 1], vec![-1]]),
        &p(vec![vec![-2, 1]]),
    );
    let source = branches(f, [0.into(), 1.into()], [0.into(), 3.into()])
        .into_iter()
        .find(|curve| {
            curve.point_at(&q(1, 4).into()).is_ok_and(|p| {
                p.coincides_with(&Point2::new(q(1, 4), 2.into()).into())
                    .unwrap()
            })
        })
        .unwrap();
    let d = p(vec![vec![-2, 1]]);
    let map = RationalMap2::new(
        [
            d.clone(),
            hypersolve::bivariate_arithmetic::bivariate_multiply(&d, &d),
        ],
        p(vec![vec![1]]),
    );
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let result = support::under(&policy, || {
            source.rational_image_point_locations(&map, &Point2::from_values(0, 0).into())
        });
        assert!(
            matches!(result, Err(hypercurve::ExactCurveError::Blocked(blocker)) if blocker.reason() == hypercurve::UncertaintyReason::Unsupported)
        );
    }
}

/// Preserve the original 1+x denominator for the identity on this chart.
#[cfg(feature = "svg")]
fn guarded_identity() -> RationalMap2 {
    RationalMap2::new(
        [
            p(vec![vec![], vec![1], vec![1]]),
            p(vec![vec![0, 1], vec![0, 1]]),
        ],
        p(vec![vec![1], vec![1]]),
    )
}

/// Map the selected graph into coordinates (X, Y) = (x+y, y).
#[cfg(feature = "svg")]
fn shear() -> RationalMap2 {
    RationalMap2::new(
        [p(vec![vec![0, 1], vec![1]]), p(vec![vec![0, 1]])],
        p(vec![vec![1]]),
    )
}

/// Store a selected point as the start of a directed horizontal unit segment for native replay.
#[cfg(feature = "svg")]
fn translated_path(start: CurvePoint2) -> hypercurve::CurvePath2 {
    let end = start
        .rational_image(&RationalMap2::new(
            [p(vec![vec![1], vec![1]]), p(vec![vec![0, 1]])],
            p(vec![vec![1]]),
        ))
        .unwrap();
    hypercurve::CurvePath2::try_new(vec![Curve2::try_line(start, end).unwrap()]).unwrap()
}

/// Identify the positive square root after the shear by its defining relations at abscissa t.
#[cfg(feature = "svg")]
fn assert_sheared_point(point: &CurvePoint2, t: &Real) {
    for numerator in [p(vec![vec![0, -1], vec![1]]), p(vec![vec![0, 0, 1]])] {
        assert_eq!(
            point
                .rational_form(numerator, p(vec![vec![1]]))
                .unwrap()
                .compare_to_real(t)
                .unwrap(),
            Ordering::Equal
        );
    }
    assert_eq!(
        point
            .affine_form(0.into(), 1.into(), 0.into())
            .compare_to_real(&Real::zero())
            .unwrap(),
        Ordering::Greater
    );
}

/// Verify the saved chart, ordered original map definitions and both directed trim endpoints.
#[cfg(feature = "svg")]
fn assert_replayed_source(source: &Curve2, equation: BivariatePolynomial, maps: &[RationalMap2]) {
    let branch = source.polynomial_branch().unwrap();
    let difference = hypersolve::bivariate_arithmetic::bivariate_subtract(
        branch.topology().equation(),
        &equation,
    );
    assert!(
        difference
            .coefficients
            .iter()
            .flatten()
            .all(Real::definitely_zero)
    );
    assert_eq!(branch.rational_maps(), maps);
    let (start, end) = source.parameter_endpoints();
    for (parameter, point, t) in [
        (start, source.start(), q(3, 4)),
        (end, source.end(), q(1, 4)),
    ] {
        assert_eq!(
            parameter.compare(&t.clone().into()).unwrap(),
            Ordering::Equal
        );
        assert_sheared_point(&point, &t);
    }
}

/// Recover the unique finite section on the reversed positive graph from a fresh native replay.
#[cfg(feature = "svg")]
#[test]
fn implicit_shared_sections_replay_cold_after_affine_mapping_trimming_and_reversal() {
    /// Optional path to a saved native document for standalone diagnostic replay.
    const INPUT: &str = "HYPERCURVE_IMPLICIT_SHARED_SECTION_REPLAY";
    /// Query the sheared shared section using its equation and square as coordinates.
    fn map() -> RationalMap2 {
        // The retained shear is (X,Y)=(x+y,y). Thus the original
        // (y-2)(2x-1) pulls forward to (Y-2)(2X-2Y-1).
        let d = hypersolve::bivariate_arithmetic::bivariate_multiply(
            &p(vec![vec![-2, 1]]),
            &p(vec![vec![-1, -2], vec![2]]),
        );
        let square = hypersolve::bivariate_arithmetic::bivariate_multiply(&d, &d);
        RationalMap2::new([d, square], p(vec![vec![1]]))
    }
    /// Consume the reconstructed geometry and then check deterministic native serialization.
    fn verify(text: &str) {
        use support::IntoCertified;
        let geometry = hypercurve::import_svg_document(text).unwrap();
        let source = &geometry.paths()[0].curves()[0];
        let equation = p(vec![vec![0, 0, -2, 1], vec![2, -1]]);
        assert_replayed_source(source, equation, &[shear()]);
        let retained = translated_line::translated_line_start(&geometry.paths()[1].curves()[0]);
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            support::under(&policy, || -> hypercurve::ExactCurveResult<()> {
                let actual = locations(source, &map(), &Point2::from_values(0, 0).into());
                assert_eq!(actual.len(), 1);
                assert_eq!(actual[0].compare(&q(1, 2).into()).unwrap(), Ordering::Equal);
                let point = source.point_at(&actual[0])?;
                assert!(point.coincides_with(&retained)?);
                assert_sheared_point(&point, &q(1, 2));
                let CurvePointLocations2::Locations(visits) = source.point_locations(&retained)?
                else {
                    panic!("one retained source visit")
                };
                assert_eq!(visits.len(), 1);
                assert_eq!(
                    visits[0].parameter()?.compare(&actual[0]).unwrap(),
                    Ordering::Equal
                );
                Ok(())
            })
            .unwrap()
            .into_certified();
        }
        assert_eq!(hypercurve::export_svg_document(&geometry).unwrap(), text);
    }
    if let Some(path) = std::env::var_os(INPUT) {
        verify(&std::fs::read_to_string(path).unwrap());
        return;
    }
    svg_replay::in_fresh_process(
        "implicit_map_components::implicit_shared_sections_replay_cold_after_affine_mapping_trimming_and_reversal",
        || {
            let source = sqrt_branch_with_components(true)
                .rational_image(&shear())
                .unwrap()
                .subcurve(q(1, 4).into(), q(3, 4).into())
                .unwrap()
                .reversed()
                .unwrap();
            let parameter = locations(&source, &map(), &Point2::from_values(0, 0).into()).remove(0);
            let point = source.point_at(&parameter).unwrap();
            let geometry = hypercurve::SvgGeometry2::new(
                hypercurve::CurveRegion2::empty(),
                vec![],
                vec![
                    hypercurve::CurvePath2::try_new(vec![source]).unwrap(),
                    translated_path(point),
                ],
            );
            let text = hypercurve::export_svg_document(&geometry).unwrap();
            verify(&text);
            text
        },
        verify,
    );
}
/// Consume a retained interval and selected point while preserving the canceled pole through restriction.
#[test]
fn implicit_constant_images_keep_canceled_poles_and_selected_source_points() {
    use support::IntoCertified;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let source = sqrt_branch_with_components(false);
        let query = selected_constant_query();
        assert!(query.coordinates().is_none());
        let map = constant_map_with_guard(p(vec![vec![-1], vec![2]]));
        let result = support::under(&policy, || {
            source.rational_image_point_locations(&map, &query)
        })
        .unwrap()
        .into_certified();
        let expected = [
            (Real::zero().into(), q(1, 2).into(), [true, false]),
            (q(1, 2).into(), Real::one().into(), [false, true]),
        ];
        assert_components(result.clone(), &expected);
        let CurvePointLocations2::Components(parts) = &result else {
            unreachable!()
        };
        for (parameter, expected) in [
            (Real::zero(), true),
            (q(1, 4), true),
            (q(1, 2), false),
            (q(3, 4), true),
            (Real::one(), true),
        ] {
            assert_eq!(
                parts
                    .iter()
                    .any(|c| c.contains_parameter(&parameter.clone().into()).unwrap()),
                expected
            );
        }
        let retained = source
            .point_at_component(&parts[0], &q(1, 4).into())
            .unwrap();
        assert!(retained.coordinates().is_none());
        assert!(
            retained
                .coincides_with(&Point2::new(q(1, 4), q(1, 2)).into())
                .unwrap()
        );
        assert!(
            source
                .point_at_component(&parts[0], &q(1, 2).into())
                .is_err()
        );
        assert_components(
            source.intersect_point_locations(&result, &result).unwrap(),
            &expected,
        );
        assert_components(
            source
                .reversed()
                .unwrap()
                .rational_image_point_locations(&map, &query)
                .unwrap(),
            &expected,
        );
        assert_components(
            source
                .subcurve(q(1, 4).into(), q(3, 4).into())
                .unwrap()
                .rational_image_point_locations(&map, &query)
                .unwrap(),
            &[
                (q(1, 4).into(), q(1, 2).into(), [true, false]),
                (q(1, 2).into(), q(3, 4).into(), [false, true]),
            ],
        );
        let absent: CurvePoint2 = Point2::from_values(2, 4).into();
        assert!(
            matches!(source.rational_image_point_locations(&map,&absent).unwrap(),CurvePointLocations2::Locations(points) if points.is_empty())
        );
    }
}
/// Exclude ordinate-guard roots, including repeated roots and roots at the chart endpoints.
#[test]
fn implicit_guard_census_handles_ordinates_algebraic_roots_and_endpoints() {
    let source = sqrt_branch_with_components(false);
    let query = selected_constant_query();
    let mixed: CurveParameter2 = hypercurve::BezierParameterPolynomial::try_new_power_basis(
        [1, -3, 1].map(Real::from).to_vec(),
    )
    .unwrap()
    .isolate_unit_interval_roots()
    .unwrap()[0]
        .clone()
        .into();
    for (guard, root) in [
        (p(vec![vec![-1, 2]]), q(1, 4).into()),
        (p(vec![vec![-1, 1], vec![1]]), mixed),
    ] {
        let map = constant_map_with_guard(guard);
        assert_components(
            source.rational_image_point_locations(&map, &query).unwrap(),
            &[
                (Real::zero().into(), root.clone(), [true, false]),
                (root, Real::one().into(), [false, true]),
            ],
        );
    }
    let map = constant_map_with_guard(p(vec![vec![0, 1], vec![-1]]));
    assert_components(
        source.rational_image_point_locations(&map, &query).unwrap(),
        &[(Real::zero().into(), Real::one().into(), [false, false])],
    );
    let repeated = constant_map_with_guard(p(vec![vec![1], vec![-4], vec![4]]));
    assert_components(
        source
            .rational_image_point_locations(&repeated, &query)
            .unwrap(),
        &[
            (Real::zero().into(), q(1, 2).into(), [true, false]),
            (q(1, 2).into(), Real::one().into(), [false, true]),
        ],
    );
}
/// Compare an everywhere-undefined selected branch with a guard vanishing on another component.
#[test]
fn implicit_guard_shared_factors_distinguish_selected_and_unselected_components() {
    let source = sqrt_branch_with_components(true);
    let query = selected_constant_query();
    let unselected = p(vec![vec![-2, 1]]);
    let map = constant_map_with_guard(unselected.clone());
    assert!(matches!(
        source.rational_image_point_locations(&map, &query).unwrap(),
        CurvePointLocations2::EntireCurve
    ));
    let mixed = hypersolve::bivariate_arithmetic::bivariate_multiply(
        &unselected,
        &p(vec![vec![-1], vec![2]]),
    );
    assert_components(
        source
            .rational_image_point_locations(&constant_map_with_guard(mixed), &query)
            .unwrap(),
        &[
            (Real::zero().into(), q(1, 2).into(), [true, false]),
            (q(1, 2).into(), Real::one().into(), [false, true]),
        ],
    );
    let selected = p(vec![vec![0, 0, 1], vec![-1]]);
    for guard in [
        selected.clone(),
        hypersolve::bivariate_arithmetic::bivariate_multiply(&selected, &unselected),
    ] {
        assert!(
            matches!(source.rational_image_point_locations(&constant_map_with_guard(guard),&query).unwrap(),CurvePointLocations2::Locations(points) if points.is_empty())
        );
    }
    assert!(matches!(
        source.rational_image_point_locations(&constant_map_with_guard(p(vec![])), &query),
        Err(hypercurve::ExactCurveError::Invalid { .. })
    ));
}

/// Recover the excluded abscissa 1/512 on y⁹ = x after retrying with sufficient work.
#[test]
fn implicit_constant_guard_census_admits_degree_nine_and_recovers_from_budgets() {
    let mut equation = vec![vec![Real::zero(); 10], vec![Real::from(-1)]];
    equation[0][9] = Real::one();
    let topology = decompose_bivariate_curve(
        &BivariatePolynomial::new(equation),
        &BivariateCurveDomain {
            first: [Real::zero(), Real::one()],
            second: [Real::zero(), Real::one()],
        },
        BivariateTopologyConfig {
            max_axis_degree: 10,
            max_projection_degree: 512,
            ..Default::default()
        },
    )
    .unwrap();
    let source = PolynomialCurveSet2::from_topology(topology, Default::default())
        .unwrap()
        .curves()[0]
        .clone();
    let query = selected_constant_query();
    let map = constant_map_with_guard(p(vec![vec![-1, 2]]));
    let expected = [
        (Real::zero().into(), q(1, 512).into(), [true, false]),
        (q(1, 512).into(), Real::one().into(), [false, true]),
    ];
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
        hypercurve::PredicatePolicy::STRICT,
    ] {
        let refused =
            hypercurve::evaluate_with_budget(policy, hypercurve::WorkBudget::ZERO, || {
                source.rational_image_point_locations(&map, &query)
            });
        let exhausted = refused.result.unwrap_err();
        assert_eq!(exhausted.limit(), 0);
        assert!(exhausted.requested() > 0);
        let retry = hypercurve::evaluate_with_budget(
            policy,
            hypercurve::WorkBudget {
                promotions: 100_000,
                refinements: 1_000_000,
            },
            || source.rational_image_point_locations(&map, &query),
        );
        let outcome = retry.result.unwrap();
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
        assert_components(outcome.certified().unwrap().unwrap(), &expected);
    }
}

/// Use independently isolated cubic and quintic ordinates to verify mapped loci and reject opposite signs.
#[test]
fn implicit_constant_images_keep_independent_irrational_values() {
    use support::IntoCertified;
    // Keep the original reducible degree-five selector and its cubic real
    // root. The second selector has an Eisenstein-at-two reciprocal, so its
    // selected ordinate has field degree five. Source and line-query roots
    // are selected independently without stored Real coordinates.
    for coefficients in [[-1, 1, 0, 0, 0, 1], [-1, 2, 2, 2, 2, 2]] {
        let source = branches(
            p(vec![coefficients.to_vec()]),
            [Real::zero(), Real::one()],
            [Real::zero(), Real::one()],
        )
        .remove(0);
        let parameter: CurveParameter2 =
            hypercurve::BezierParameterPolynomial::try_new_power_basis(
                coefficients.map(Real::from).to_vec(),
            )
            .unwrap()
            .isolate_unit_interval_roots()
            .unwrap()[0]
                .clone()
                .into();
        let independent = |x: Real, sign: i32| {
            Curve2::try_from(
                LineSeg2::try_new(
                    Point2::new(x.clone(), Real::zero()),
                    Point2::new(x, sign.into()),
                )
                .unwrap(),
            )
            .unwrap()
            .point_at(&parameter)
            .unwrap()
        };
        let query = independent(2.into(), 1);
        let absent = independent(2.into(), -1);
        assert!(query.coordinates().is_none());
        assert!(absent.coordinates().is_none());
        let map = RationalMap2::new(
            [p(vec![vec![-2], vec![4]]), p(vec![vec![0, -1], vec![0, 2]])],
            p(vec![vec![-1], vec![2]]),
        );
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            let locus = support::under(&policy, || -> hypercurve::ExactCurveResult<_> {
            let locus = source.rational_image_point_locations(&map, &query)?;
            let CurvePointLocations2::Components(parts) = &locus else { panic!("two punctured intervals") };
            assert_eq!(parts.len(), 2);
            let value = source.point_at_component(&parts[0], &q(1, 4).into())?;
            assert!(value.coordinates().is_none());
            assert!(value.coincides_with(&independent(q(1, 4), 1))?);
            assert!(value.rational_image(&map)?.coincides_with(&query)?);
            let CurvePointLocations2::Locations(visits) = source.point_locations(&value)? else { panic!("one source visit") };
            assert_eq!(visits.len(), 1);
            assert_eq!(visits[0].parameter()?.compare(&q(1, 4).into()).unwrap(), Ordering::Equal);
            assert!(matches!(source.rational_image_point_locations(&map, &absent)?, CurvePointLocations2::Locations(points) if points.is_empty()));
            Ok(locus)
        }).unwrap().into_certified();
            assert_components(
                locus,
                &[
                    (Real::zero().into(), q(1, 2).into(), [true, false]),
                    (q(1, 2).into(), Real::one().into(), [false, true]),
                ],
            );
        }
    }
}

/// Recover both half-open intervals, their selected point and the ordered map definitions after native replay.
#[cfg(feature = "svg")]
#[test]
fn implicit_punctured_loci_replay_cold_and_consume_retained_map_domains() {
    /// Optional path to a saved native document for standalone diagnostic replay.
    const INPUT: &str = "HYPERCURVE_IMPLICIT_PUNCTURED_LOCUS_REPLAY";
    /// Consume the reconstructed geometry and then check deterministic native serialization.
    fn verify(text: &str) {
        let geometry = hypercurve::import_svg_document(text).unwrap();
        let source = &geometry.paths()[0].curves()[0];
        assert_replayed_source(
            source,
            p(vec![vec![0, 0, 1], vec![-1]]),
            &[guarded_identity(), shear()],
        );
        let query = translated_line::translated_line_start(&geometry.paths()[1].curves()[0]);
        assert!(
            query
                .coincides_with(&Point2::from_values(2, 3).into())
                .unwrap()
        );
        let retained = translated_line::translated_line_start(&geometry.paths()[2].curves()[0]);
        assert_sheared_point(&retained, &q(3, 8));
        let map = constant_map_with_guard(p(vec![vec![-1, -2], vec![2]]));
        let result = source.rational_image_point_locations(&map, &query).unwrap();
        assert_components(
            result.clone(),
            &[
                (q(1, 4).into(), q(1, 2).into(), [true, false]),
                (q(1, 2).into(), q(3, 4).into(), [false, true]),
            ],
        );
        let CurvePointLocations2::Components(parts) = &result else {
            unreachable!()
        };
        for part in parts {
            assert!(matches!(
                source.point_at_component(part, &q(1, 2).into()),
                Err(hypercurve::ExactCurveError::Invalid {
                    cause: hypercurve::CurveError::InvalidCurveParameter,
                    ..
                })
            ));
        }
        let value = source
            .point_at_component(&parts[0], &q(3, 8).into())
            .unwrap();
        assert!(value.coincides_with(&retained).unwrap());
        let located = source.point_locations(&value).unwrap();
        let CurvePointLocations2::Locations(points) =
            source.intersect_point_locations(&result, &located).unwrap()
        else {
            panic!("one retained visit")
        };
        assert_eq!(points.len(), 1);
        assert_eq!(
            points[0]
                .parameter()
                .unwrap()
                .compare(&q(3, 8).into())
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(hypercurve::export_svg_document(&geometry).unwrap(), text);
    }
    if let Some(path) = std::env::var_os(INPUT) {
        verify(&std::fs::read_to_string(path).unwrap());
        return;
    }
    svg_replay::in_fresh_process(
        "implicit_map_components::implicit_punctured_loci_replay_cold_and_consume_retained_map_domains",
        || {
            // Identity with original nonzero guard 1+x, then a shear. The query guard
            // 2(X-Y)-1 must be pulled back to original x, retaining the earlier guard.
            let source = sqrt_branch_with_components(false)
                .rational_image(&guarded_identity())
                .unwrap()
                .rational_image(&shear())
                .unwrap()
                .subcurve(q(1, 4).into(), q(3, 4).into())
                .unwrap()
                .reversed()
                .unwrap();
            let query = selected_constant_query();
            let map = constant_map_with_guard(p(vec![vec![-1, -2], vec![2]]));
            let CurvePointLocations2::Components(parts) =
                source.rational_image_point_locations(&map, &query).unwrap()
            else {
                panic!("two intervals")
            };
            let point = source
                .point_at_component(&parts[0], &q(3, 8).into())
                .unwrap();
            let geometry = hypercurve::SvgGeometry2::new(
                hypercurve::CurveRegion2::empty(),
                vec![],
                vec![
                    hypercurve::CurvePath2::try_new(vec![source]).unwrap(),
                    translated_path(query),
                    translated_path(point),
                ],
            );
            let text = hypercurve::export_svg_document(&geometry).unwrap();
            verify(&text);
            text
        },
        verify,
    );
}
