//! The graph keeps its own source fiber on whole columns. A resource
//! refusal cannot remove roots, manufacture a nonconstant image or
//! turn a failed proof into a different geometric case.

use super::*;
use crate::bezier_offset::refuse_matching_row as refuse;
use crate::test_support::{assert_same_point, bivariate, point};

/// Include the whole graph of y = x⁶ and its endpoint ordinates.
fn graph() -> BivariateCurveTopology {
    decompose_bivariate_curve(
        &bivariate(&[&[0, 1], &[], &[], &[], &[], &[], &[-1]]),
        &BivariateCurveDomain {
            first: [(-1).into(), 1.into()],
            second: [(-1).into(), 2.into()],
        },
        Default::default(),
    )
    .unwrap()
}

/// The map (xF,F) vanishes everywhere on F = y − x⁶ = 0.
/// Its first derivative in direction (Fy,−Fx) is F itself.
fn constant() -> crate::RationalMap2 {
    crate::RationalMap2::new(
        [
            bivariate(&[&[], &[0, 1], &[], &[], &[], &[], &[], &[-1]]),
            bivariate(&[&[0, 1], &[], &[], &[], &[], &[], &[-1]]),
        ],
        bivariate(&[&[1]]),
    )
}

/// A refused row aborts the original operation, even after earlier
/// events, coordinates or candidate roots have been checked.
#[track_caller]
fn storage_failure<T: std::fmt::Debug>(result: ExactCurveResult<T>, operation: CurveOperation2) {
    assert!(
        matches!(
            &result,
            Err(ExactCurveError::Blocked(b))
                if b.reason() == UncertaintyReason::StorageUnavailable
                    && b.operation() == operation
        ),
        "{result:?}"
    );
}

/// On x(y−x)=0 the full fiber at x=0 contains every y. The two
/// diagonal pieces must reconstruct exactly the event y=0. The
/// column belongs to its own chart, including after source replay.
#[test]
fn residual_endpoint_on_whole_column() {
    let equation = bivariate(&[&[], &[0, 1], &[-1]]);
    let domain = BivariateCurveDomain {
        first: [(-1).into(), 1.into()],
        second: [(-2).into(), 2.into()],
    };
    let topology = decompose_bivariate_curve(&equation, &domain, Default::default()).unwrap();
    let set = PolynomialCurveSet2::from_topology(topology, Default::default()).unwrap();
    assert!(set.isolated_points().is_empty());
    assert!(set.curves().len() > 2);
    let map = crate::RationalMap2::new(
        [bivariate(&[&[], &[1]]), bivariate(&[&[0, 1], &[], &[1]])],
        bivariate(&[&[1]]),
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (slab, start) in [(0, false), (1, true)] {
            let curve = set.graph_branch(slab, 0).unwrap();
            let image = curve.rational_image(&map).unwrap();
            for input in [curve, &image] {
                let branch = input.polynomial_branch().unwrap();
                let source = branch.source_branch(&policy).unwrap();
                assert!(source.shares_source(branch));
                assert!(source.is_source_image());
                let endpoint = source.endpoint(start);
                let crate::CurvePointDefinition2::PolynomialFiber {
                    equation: residual, ..
                } = endpoint.definition().unwrap()
                else {
                    panic!("missing event fiber")
                };
                assert_eq!(&residual, branch.fiber_equation());
                assert_same_point(&endpoint, &point(0, 0).into(), &policy);
                assert_same_point(
                    &endpoint.definition().unwrap().into_point().unwrap(),
                    &endpoint,
                    &policy,
                );
                let cut = source
                    .source_point_in_range(&Real::zero().into(), &policy)
                    .unwrap();
                assert_same_point(&cut, &endpoint, &policy);
            }
        }
    }
    assert_eq!(set.topology().equation(), &equation);
}

/// Refuse the event table, its defining grid and the incidence table.
/// Retry with the original solver topology and evaluate the vertex.
#[test]
fn graph_import_rows() {
    let topology = graph();
    let count = topology.events().len();
    let import = |topology| PolynomialCurveSet2::from_topology(topology, Default::default());
    let a = topology.clone();
    let b = topology.clone();
    let c = topology.clone();
    for result in [
        refuse::<(CurveParameter2, Vec<CurvePoint2>), _>(count, 0, || import(a)),
        refuse::<Vec<Real>, _>(7, 0, || import(b)),
        refuse::<Vec<bool>, _>(count, 0, || import(c)),
    ] {
        storage_failure(result, CurveOperation2::Construction);
        let set = import(topology.clone()).unwrap();
        assert_eq!(set.curves().len(), 1);
        assert!(set.isolated_points().is_empty());
        let branch = set.graph_branch(0, 0).unwrap();
        assert_same_point(
            &branch.point_at(&Real::zero().into()).unwrap(),
            &point(0, 0).into(),
            &CurveContext::STRICT,
        );
    }
}

/// At the right event the first and second chart derivatives of
/// (x,x⁶) are (1,6) and (0,30). Refuse the six rows of Fx before
/// publishing either vector, then retry on the same selected graph.
#[test]
fn derivative_rows() {
    let set = PolynomialCurveSet2::from_topology(graph(), Default::default()).unwrap();
    let curve = &set.curves()[0];
    let end = Real::one().into();
    let jet = || curve.derivatives_at(&end, 2);
    storage_failure(
        refuse::<Vec<Real>, _>(6, 0, jet),
        CurveOperation2::Evaluation,
    );
    let vectors = jet().unwrap();
    assert_eq!(vectors.len(), 2);
    for (vector, expected) in vectors.iter().zip([point(1, 6), point(0, 30)]) {
        assert_same_point(
            &vector.coordinate_image().unwrap(),
            &expected.into(),
            &CurveContext::STRICT,
        );
    }
}

/// x⁴(x²−1) has exactly three distinct roots in the closed source
/// interval. A refused primitive row must never become a predicate decline.
#[test]
fn repeated_section() {
    let set = PolynomialCurveSet2::from_topology(graph(), Default::default()).unwrap();
    let branch = set.curves()[0].polynomial_branch().unwrap();
    let row = || [0, 0, 0, 0, -1, 0, 1].map(Real::from).to_vec();
    let polynomial = row();
    storage_failure(
        refuse::<&hyperreal::Rational, _>(7, 0, || branch.section_abscissas(polynomial)),
        CurveOperation2::Evaluation,
    );
    for skip in 0..4 {
        let polynomial = row();
        storage_failure(
            refuse::<num::BigInt, _>(7, skip, || branch.section_abscissas(polynomial)),
            CurveOperation2::Evaluation,
        );
    }
    let roots = branch.section_abscissas(row()).unwrap();
    assert_eq!(roots.len(), 3);
    for (root, x) in roots.iter().zip([-1, 0, 1]) {
        assert_eq!(
            root.compare(&Real::from(x).into()).unwrap(),
            Ordering::Equal
        );
        let actual = set.curves()[0].point_at(root).unwrap();
        assert_same_point(&actual, &point(x, x * x).into(), &CurveContext::STRICT);
    }
    assert!(
        branch
            .section_abscissas(vec![Real::one()])
            .unwrap()
            .is_empty()
    );
    assert_eq!(
        branch.section_abscissas(vec![Real::zero()]),
        Err(blocked(UncertaintyReason::Unsupported))
    );
}

/// Refuse each seven-row allocation through both derivatives, the
/// products, coordinate copy and both divisibility checks. Only a
/// mathematical decline permits a nonconstant image on retry.
#[test]
fn constant_tangent_rows() {
    let set = PolynomialCurveSet2::from_topology(graph(), Default::default()).unwrap();
    let branch = set.curves()[0].polynomial_branch().unwrap();
    let map = constant();
    for skip in 0..10 {
        storage_failure(
            refuse::<Vec<Real>, _>(7, skip, || branch.certifies_constant_image(Some(&map))),
            CurveOperation2::Evaluation,
        );
        assert_eq!(branch.certifies_constant_image(Some(&map)), Ok(true));
    }
    assert_eq!(branch.certifies_constant_image(None), Ok(false));
    let image = set.curves()[0].rational_image(&map).unwrap();
    assert_eq!(
        image
            .polynomial_branch()
            .unwrap()
            .certifies_constant_image(None),
        Ok(true)
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let visits = branch
            .mapped_point_locations(&point(0, 0).into(), &map, &policy)
            .unwrap();
        assert!(matches!(visits, CurvePointLocations2::EntireCurve));
    }
}

/// A failed extension cannot mutate a retained map or remove its
/// original guards. Applying (3−x, 2y+1) twice gives (x,4y+3).
#[test]
fn image_list() {
    let set = PolynomialCurveSet2::from_topology(graph(), Default::default()).unwrap();
    let curve = &set.curves()[0];
    let map = crate::RationalMap2::from_affine(&[-1, 0, 0, 2, 3, 1].map(Real::from));
    storage_failure(
        refuse::<crate::RationalMap2, _>(1, 0, || curve.rational_image(&map)),
        CurveOperation2::Evaluation,
    );
    let once = curve.rational_image(&map).unwrap();
    storage_failure(
        refuse::<crate::RationalMap2, _>(2, 0, || once.rational_image(&map)),
        CurveOperation2::Evaluation,
    );
    assert_eq!(
        once.polynomial_branch().unwrap().rational_maps(),
        std::slice::from_ref(&map)
    );
    let twice = once.rational_image(&map).unwrap();
    for x in [-1, 0, 1] {
        let actual = twice.point_at(&Real::from(x).into()).unwrap();
        assert_same_point(
            &actual,
            &point(x, 4 * x * x + 3).into(),
            &CurveContext::STRICT,
        );
    }
}

/// Pin the exact scalar dispatch of the warmed parent
/// fixtures under both policies, including the original map order.
#[cfg(feature = "dispatch-trace")]
#[test]
fn section_dispatch() {
    use hyperreal::dispatch_trace;
    let topology = graph();
    let import =
        || PolynomialCurveSet2::from_topology(topology.clone(), Default::default()).unwrap();
    let set = import();
    let curve = &set.curves()[0];
    let branch = curve.polynomial_branch().unwrap();
    let polynomial = [0, 0, 0, 0, -1, 0, 1].map(Real::from).to_vec();
    let map = constant();
    let affine = crate::RationalMap2::from_affine(&[-1, 0, 0, 2, 3, 1].map(Real::from));
    for policy in [
        hyperlimit::PredicatePolicy::STRICT,
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    ] {
        let check = |operation: &dyn Fn(), zeros, ones, products| {
            crate::evaluate_under(policy, operation)
                .certified()
                .unwrap();
            dispatch_trace::reset();
            let output =
                dispatch_trace::with_recording(|| crate::evaluate_under(policy, operation));
            let trace = dispatch_trace::take_trace();
            assert!(output.is_certified());
            assert_eq!(trace.correlation_summary().approximation_events, 0);
            assert_eq!(trace.path_count("real", "constructor", "zero"), zeros);
            assert_eq!(trace.path_count("real", "constructor", "one"), ones);
            assert_eq!(trace.path_count("real", "mul", "exact-rational"), products);
        };
        let mirror = reflection();
        let domain = crate::Aabb2::new_unchecked(point(0, -1), point(1, 2));
        let image = curve.rational_image(&mirror).unwrap();
        let mapped = image.polynomial_branch().unwrap();
        let guard = punctured();
        check(
            &|| assert!(mirror.certify_injective_orientation_on(&domain).unwrap()),
            1943,
            11,
            1616,
        );
        check(
            &|| drop(crate::test_support::decided(mapped.certify_affine_view())),
            20,
            2,
            18,
        );
        check(
            &|| drop(crate::test_support::decided(mapped.certify_similarity_view()).unwrap()),
            12,
            0,
            12,
        );
        check(
            &|| {
                drop(
                    branch
                        .constant_mapped_point_locations(
                            &point(0, 0).into(),
                            &guard,
                            &CurveContext::STRICT,
                        )
                        .unwrap(),
                )
            },
            688,
            125,
            541,
        );
        check(&|| drop(import()), 54, 14, 16);
        check(
            &|| drop(branch.section_abscissas(polynomial.clone()).unwrap()),
            45,
            6,
            23,
        );
        check(
            &|| {
                drop(
                    curve
                        .rational_image(&affine)
                        .unwrap()
                        .rational_image(&affine)
                        .unwrap(),
                )
            },
            69,
            14,
            84,
        );
        check(
            &|| assert!(branch.certifies_constant_image(Some(&map)).unwrap()),
            138,
            6,
            51,
        );
    }
}

/// Reflection with a retained, nonconstant positive guard.
fn reflection() -> crate::RationalMap2 {
    crate::RationalMap2::new(
        [
            bivariate(&[&[], &[-128], &[], &[], &[], &[], &[], &[-1]]),
            bivariate(&[&[0, 128], &[], &[], &[], &[], &[], &[0, 1]]),
        ],
        bivariate(&[&[128], &[], &[], &[], &[], &[], &[1]]),
    )
}
/// The zero map excludes precisely x = ±1/2 on the sextic graph.
fn punctured() -> crate::RationalMap2 {
    crate::RationalMap2::new(
        [bivariate(&[&[0]]), bivariate(&[&[0]])],
        bivariate(&[&[-1], &[], &[], &[], &[], &[], &[64]]),
    )
}

/// On the symmetric box the determinant interval includes zero.
/// Exact division still gives (−x,y). Reapply the map and check that
/// the two reversals cancel without losing either denominator.
#[test]
fn guarded_reflection() {
    let set = PolynomialCurveSet2::from_topology(graph(), Default::default()).unwrap();
    let curve = &set.curves()[0];
    let map = reflection();
    let domain = crate::Aabb2::new_unchecked(point(-1, -1), point(1, 2));
    assert_eq!(
        curve.polynomial_branch().unwrap().certify_similarity_view(),
        Classification::Decided(None)
    );
    let proof = || map.certify_injective_orientation_on(&domain);
    for (rows, count) in [(7, 4), (8, 1), (13, 12), (25, 3)] {
        for skip in 0..count {
            storage_failure(
                refuse::<Vec<Real>, _>(rows, skip, proof),
                CurveOperation2::Construction,
            );
        }
        assert_eq!(proof(), Ok(true));
    }
    // The enclosure declined. Refuse the first rational copy in
    // the fallback before any affine quotient can be consumed.
    storage_failure(
        crate::storage::with_refused_workspace(8, 0, proof),
        CurveOperation2::Construction,
    );
    map.certify_injective_on(&domain).unwrap();
    let image = curve.rational_image(&map).unwrap();
    let branch = image.polynomial_branch().unwrap();
    let support = crate::curve_support::CurveSupport2::Polynomial(Box::new(branch.clone()));
    let injective =
        || support.certified_injective_image(image.parameter_domain(), &CurveContext::STRICT);
    for skip in 0..3 {
        let failure = UncertaintyReason::StorageUnavailable;
        assert_eq!(
            refuse::<Vec<Real>, _>(7, skip, || branch.certify_affine_view()),
            Classification::Uncertain(failure)
        );
        assert_eq!(
            refuse::<Vec<Real>, _>(7, skip, || branch.certify_similarity_view()),
            Classification::Uncertain(failure)
        );
        assert_eq!(
            refuse::<Vec<Real>, _>(7, skip, injective),
            Classification::Uncertain(failure)
        );
    }
    assert_eq!(
        refuse::<Vec<Real>, _>(8, 0, || branch.certify_affine_view()),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        refuse::<Vec<Real>, _>(25, 2, || branch.injective_image_orientation()),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    crate::test_support::after_denial(|| {
        assert_eq!(
            branch.certify_similarity_view(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
        assert_eq!(
            branch.certify_affine_view(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
        assert_eq!(
            branch.injective_image_orientation(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(injective(), Classification::Decided(true));
    assert_eq!(
        branch.certify_affine_view(),
        Classification::Decided([-1, 0, 0, 1, 0, 0].map(Real::from))
    );
    assert!(
        crate::test_support::decided(branch.certify_similarity_view())
            .unwrap()
            .reverses_orientation()
    );
    assert_eq!(
        branch.injective_image_orientation(),
        Classification::Decided(Some(true))
    );
    let first = image.start();
    storage_failure(
        refuse::<Vec<Real>, _>(8, 0, || {
            branch.point_parameters(&first, &CurveContext::STRICT)
        }),
        CurveOperation2::Evaluation,
    );
    assert_eq!(
        branch
            .point_parameters(&first, &CurveContext::STRICT)
            .unwrap()
            .unwrap()
            .len(),
        1
    );
    assert_eq!(map.propagated_bounds(&domain).unwrap(), domain);
    storage_failure(
        refuse::<Vec<Real>, _>(8, 0, || map.propagated_bounds(&domain)),
        CurveOperation2::Construction,
    );
    let twice = image.rational_image(&map).unwrap();
    let twice_branch = twice.polynomial_branch().unwrap();
    assert!(matches!(
        twice_branch.certify_similarity_view(),
        Classification::Decided(Some(_))
    ));
    assert_eq!(twice_branch.rational_maps(), &[map.clone(), map]);
    assert_eq!(
        twice_branch.injective_image_orientation(),
        Classification::Decided(Some(false))
    );
    let x = crate::test_support::ratio(1, 2);
    let y = crate::test_support::ratio(1, 64);
    for (input, expected) in [(&image, -&x), (&twice, x.clone())] {
        let actual = input.point_at(&x.clone().into()).unwrap();
        assert_same_point(
            &actual,
            &crate::Point2::new(expected, y.clone()).into(),
            &CurveContext::STRICT,
        );
    }
    // The quotient is the identity, but the original weight x vanishes on the box.
    let excluded = crate::RationalMap2::new(
        [bivariate(&[&[], &[], &[1]]), bivariate(&[&[], &[0, 1]])],
        bivariate(&[&[], &[1]]),
    );
    assert!(
        matches!(excluded.certify_injective_on(&domain),Err(ExactCurveError::Blocked(b)) if b.reason()==UncertaintyReason::Unsupported)
    );
}

/// Preserve both original holes when a constant image has a sixth-degree
/// denominator. Every open end must survive refusal and a fresh census.
#[test]
fn punctured_constant() {
    let set = PolynomialCurveSet2::from_topology(graph(), Default::default()).unwrap();
    let branch = set.curves()[0].polynomial_branch().unwrap();
    let guard = punctured();
    let origin = point(0, 0).into();
    let locate = || branch.constant_mapped_point_locations(&origin, &guard, &CurveContext::STRICT);
    storage_failure(
        refuse::<Vec<Real>, _>(7, 0, locate),
        CurveOperation2::Evaluation,
    );
    // Twelve earlier seven-integer rows share the first zero list's
    // layout on x86_64. On WASI the list has a distinct layout.
    use std::alloc::Layout;
    let collision = Layout::new::<[num::BigInt; 7]>() == Layout::new::<[CurveParameter2; 4]>();
    storage_failure(
        refuse::<CurveParameter2, _>(4, if collision { 12 } else { 0 }, locate),
        CurveOperation2::Evaluation,
    );
    storage_failure(
        refuse::<crate::CurveLocationComponent2, _>(4, 0, locate),
        CurveOperation2::Evaluation,
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let CurvePointLocations2::Components(parts) = branch
            .mapped_point_locations(&origin, &guard, &policy)
            .unwrap()
        else {
            panic!("lost punctures")
        };
        assert_eq!(parts.len(), 3);
        for (part, (lo, hi)) in parts.iter().zip([(-2, -1), (-1, 1), (1, 2)]) {
            let crate::CurveParameterSet2::Range(range) = part.parameters().unwrap() else {
                panic!("missing interval")
            };
            assert_eq!(part.endpoint_inclusion(), [lo == -2, hi == 2]);
            for (end, n) in [(range.start(), lo), (range.end(), hi)] {
                assert_eq!(
                    end.compare(&crate::test_support::ratio(n, 2).into())
                        .unwrap(),
                    Ordering::Equal
                );
            }
        }
    }
}
