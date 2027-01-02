//! Check failure and retry at each transfer from an offset proof
//! to a fitted span, a connected path or a retained source receipt.

use super::*;
use crate::test_support::{assert_same_point, decided_ok};
use crate::{CurveCertainty, CurveParallelFidelityMetric2};

/// Use the public error channel so that a failed push cannot turn into
/// a partial success or a claim about the shape of the source.
#[track_caller]
fn refused<T>(value: ExactCurveResult<T>) {
    assert!(matches!(value, Err(ExactCurveError::Blocked(blocker))
        if blocker.operation() == CurveOperation2::Offset
            && blocker.reason() == UncertaintyReason::StorageUnavailable));
}

/// Every exact family contributes one receipt. Check its unit chart,
/// zero bound and provenance on the original path after refusal.
#[test]
fn exact_receipt_slots() {
    let line = LineSeg2::try_new(pt!(0, 0), pt!(2, 0)).unwrap();
    let chord = Curve2::try_line(pt!(0, 0).into(), pt!(2, 0).into()).unwrap();
    let arc = crate::CircularArc2::try_from_center(pt!(2, 0), pt!(0, 2), pt!(0, 0), false).unwrap();
    let cubic = CubicBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 1), pt!(2, 3));
    let rational =
        RationalQuadraticBezier2::try_new(pt!(1, 0), pt!(1, 1), pt!(0, 1), r!(1), r!(1), r!(2))
            .unwrap();
    let options = BezierParallelVerificationOptions::try_new(r!(1 / 20), 12).unwrap();
    for (source, start) in [
        (
            Curve2::try_from(line).unwrap(),
            Point2::new(r!(0), r!(1 / 2)),
        ),
        (chord, Point2::new(r!(0), r!(1 / 2))),
        (
            Curve2::try_from(arc).unwrap(),
            Point2::new(r!(3 / 2), r!(0)),
        ),
        (
            Curve2::try_from(cubic).unwrap(),
            Point2::new(r!(0), r!(1 / 2)),
        ),
        (
            Curve2::try_from(rational).unwrap(),
            Point2::new(r!(1 / 2), r!(0)),
        ),
    ] {
        let path = CurvePath2::try_new(vec![source]).unwrap();
        let query = || path.approximate_parallel_blend2d_certified(r!(1 / 2), &options);
        refused(crate::storage::with_refused_workspace(1, 0, query));
        let retry = query().unwrap();
        assert_eq!(retry.output_curve_count(), 1);
        assert_eq!(retry.exact_source_curve_count(), 1);
        assert_eq!(retry.approximated_source_curve_count(), 0);
        assert_eq!(retry.verification_leaf_count(), 0);
        assert_eq!(retry.max_parallel_error(), &r!(1 / 20));
        let piece = &retry.path().curves()[0];
        assert_same_point(&piece.start(), &start.into(), &CurveContext::STRICT);
        let receipt = piece.parallel_fidelity().unwrap();
        assert_eq!(receipt.source_curve_index(), 0);
        assert_eq!(
            receipt.source_curve().geometry(),
            path.curves()[0].geometry()
        );
        assert_eq!(receipt.construction_source_range().start(), &r!(0));
        assert_eq!(receipt.construction_source_range().end(), &r!(1));
        assert_eq!(receipt.construction_certainty(), CurveCertainty::Certified);
        assert_eq!(receipt.metric(), CurveParallelFidelityMetric2::ExactImage);
        assert_eq!(receipt.error_bound(), r!(0));
        assert_eq!(receipt.verification_leaf_count(), 0);
        assert!(
            receipt
                .source_parameter_at(&r!(1 / 2).into())
                .unwrap()
                .is_none()
        );
    }
}

/// Identity on a polynomial returns one span. Identity on an entire
/// path retains the input and its previous receipts without fitting.
#[test]
fn unchanged_polynomial_storage() {
    let quadratic = QuadraticBezier2::new(pt!(0, 0), pt!(0, 0), pt!(1, 0));
    let cubic = CubicBezier2::new(pt!(0, 0), pt!(0, 0), pt!(1, 0), pt!(1, 0));
    let options = BezierParallelVerificationOptions::try_new(r!(1 / 20), 2).unwrap();
    for is_cubic in [false, true] {
        let query = || {
            if is_cubic {
                cubic.approximate_parallel_blend2d_certified(r!(0), &options)
            } else {
                quadratic.approximate_parallel_blend2d_certified(r!(0), &options)
            }
        };
        refused(crate::storage::with_refused_workspace(1, 0, query));
        let retry = query().unwrap();
        assert_eq!(retry.verification_leaf_count(), 1);
        assert_eq!(retry.construction_maximum_depth(), 0);
        let [span] = retry.spans() else {
            panic!("one identity span")
        };
        assert_eq!(span.source_start(), &r!(0));
        assert_eq!(span.source_end(), &r!(1));
        let expected: BezierParallelApproximationCurve2 = if is_cubic {
            cubic.clone().into()
        } else {
            quadratic.clone().into()
        };
        assert_eq!(span.approximation().curve(), &expected);
    }
}

/// For (t,t²) the squared cusp equation at distance −√2 still
/// selects t=1/2 as a candidate. Its sign rules it out. Denial in
/// the verifier's root inventory must not trigger subdivision.
#[test]
fn quadratic_verification_refusal() {
    let source = QuadraticBezier2::new(pt!(0, 0), Point2::new(r!(1 / 2), r!(0)), pt!(1, 1));
    let options = BezierParallelVerificationOptions::try_new(r!(8), 4).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            source.approximate_parallel_blend2d_certified_with_policy(
                -r!(2).sqrt().unwrap(),
                &options,
                &policy,
            )
        };
        for skip in 0..2 {
            assert!(matches!(
                crate::storage::with_refused_workspace(1, skip, query),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
        }
        let fit = decided_ok(query());
        assert_eq!(fit.spans().len(), 1);
        assert_eq!(fit.construction_maximum_depth(), 0);
    }
}

/// A straight cubic and its exact quadratic reduction both have unit
/// tangent direction (1,0). Each needs one accepted span with one leaf.
/// Denial must leave the trace empty, including its accounting.
#[test]
fn accepted_span_storage() {
    let cubic = CubicBezier2::new(pt!(0, 0), pt!(2, 0), pt!(4, 0), pt!(6, 0));
    let quadratic = QuadraticBezier2::new(pt!(0, 0), pt!(3, 0), pt!(6, 0));
    let options = BezierParallelVerificationOptions::try_new(r!(1 / 20), 2).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for family in 0..3 {
            let mut trace = ParallelPathConstructionTrace::default();
            let query = |trace: &mut ParallelPathConstructionTrace| match family {
                0 => construct_quadratic_parallel_spans(
                    quadratic.clone(),
                    &r!(1),
                    &options,
                    &policy,
                    trace,
                ),
                _ => construct_cubic_parallel_spans(
                    cubic.clone(),
                    (family == 2).then(|| quadratic.clone()),
                    &r!(1),
                    &options,
                    &policy,
                    trace,
                ),
            };
            assert!(matches!(
                crate::storage::with_refused_workspace(1, 0, || query(&mut trace)),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            assert!(trace.spans.is_empty());
            assert_eq!(trace.verification_leaf_count, 0);
            assert!(matches!(
                crate::storage::interrupt_growth::<CertifiedBezierParallelSpan2, _>(
                    0,
                    None,
                    || query(&mut trace)
                ),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            assert!(trace.spans.is_empty());
            assert_eq!(trace.verification_leaf_count, 0);
            decided_ok(query(&mut trace));
            assert_eq!(trace.spans.len(), 1);
            assert_eq!(trace.verification_leaf_count, 1);
            let curve = trace.spans[0].approximation().curve();
            match curve {
                BezierParallelApproximationCurve2::Quadratic(q) => {
                    assert_eq!(q.control(), &pt!(3, 1))
                }
                BezierParallelApproximationCurve2::Cubic(c) => assert_eq!(c.end(), &pt!(6, 1)),
            }
        }
    }
}

/// A multi-span quadratic is appended after an exact line. Refusing the
/// whole fitted run must leave its predecessor and leaf count untouched.
/// On retry the receipts cover contiguous intervals of the original chart.
#[test]
fn fitted_run_storage() {
    let quadratic = QuadraticBezier2::new(pt!(0, 0), pt!(1, 1), pt!(2, 0));
    let line = LineSeg2::try_new(pt!(-1, -1), pt!(0, 0)).unwrap();
    let path = CurvePath2::try_new(vec![
        line.clone().try_into().unwrap(),
        quadratic.clone().try_into().unwrap(),
    ])
    .unwrap();
    let options = BezierParallelVerificationOptions::try_new(r!(1 / 100), 16).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let fitted = decided_ok(
            quadratic.approximate_parallel_blend2d_certified_with_policy(
                r!(1 / 4),
                &options,
                &policy,
            ),
        );
        let count = fitted.spans().len();
        assert!(count >= 2);
        let source = crate::storage::share(ParallelFidelitySource2 {
            construction: crate::storage::share(ParallelFidelityConstruction2 {
                path: path.clone(),
                distance: r!(1 / 4),
                max_verification_depth: options.max_depth(),
                qualified: std::sync::OnceLock::new(),
            })
            .unwrap(),
            index: 1,
        })
        .unwrap();
        let first = Curve2::try_from(line.offset_left(r!(1 / 4)).unwrap()).unwrap();
        let mut output = vec![first.clone()];
        let mut leaves = 0;
        let append = |output: &mut Vec<Curve2>, leaves: &mut usize| {
            append_polynomial_parallel(
                quadratic.parallel_left(r!(1 / 4)).unwrap(),
                || Ok(Classification::Decided(fitted.clone())),
                &policy,
                output,
                leaves,
                &source,
            )
        };
        assert!(matches!(
            crate::storage::with_refused_workspace(count, 0, || append(&mut output, &mut leaves)),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        assert_eq!(output.len(), 1);
        assert_eq!(output[0].geometry(), first.geometry());
        assert_eq!(leaves, 0);
        let mut full = usize::MAX;
        assert!(matches!(
            append(&mut output, &mut full),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        assert_eq!(full, usize::MAX);
        assert_eq!(output.len(), 1);
        assert!(!decided_ok(append(&mut output, &mut leaves)));
        assert_eq!(output.len(), count + 1);
        assert_eq!(leaves, fitted.verification_leaf_count());
        // A failed construction has no source yet. A refusal after the
        // line, including on the final fit, must name the quadratic.
        use crate::storage::interrupt_owner;
        let build = || {
            path.approximate_parallel_blend2d_certified_with_policy(r!(1 / 4), &options, &policy)
        };
        assert_eq!(
            interrupt_owner::<ParallelFidelityConstruction2, _>(0, None, build).unwrap_err(),
            ExactCurveError::blocked_unattributed(
                CurveOperation2::Offset,
                UncertaintyReason::StorageUnavailable
            )
        );
        for (index, denied) in [
            (
                0,
                interrupt_owner::<ParallelFidelitySource2, _>(0, None, build),
            ),
            (
                0,
                interrupt_owner::<ParallelFidelityReceipt2, _>(0, None, build),
            ),
            (
                1,
                interrupt_owner::<ParallelFidelitySource2, _>(1, None, build),
            ),
            (
                1,
                interrupt_owner::<ParallelFidelityReceipt2, _>(count, None, build),
            ),
        ] {
            assert_eq!(
                denied.unwrap_err(),
                ExactCurveError::blocked(
                    CurveOperation2::Offset,
                    path.curves()[index].family(),
                    UncertaintyReason::StorageUnavailable
                )
            );
        }
        let retry = build().unwrap();
        let retry = crate::test_support::decided(retry);
        assert_eq!(retry.source_curve_count(), 2);
        assert_eq!(retry.output_curve_count(), count + 1);
        assert_eq!(retry.exact_source_curve_count(), 1);
        assert_eq!(retry.approximated_source_curve_count(), 1);
        assert_eq!(retry.verification_leaf_count(), leaves);
        let identity = retry
            .path()
            .approximate_parallel_blend2d_certified(r!(0), &options)
            .unwrap();
        assert_eq!(identity.max_parallel_error(), &r!(0));
        assert_eq!(identity.verification_leaf_count(), 0);
        assert_eq!(identity.output_curve_count(), count + 1);
        let mut next = r!(0);
        for piece in &identity.path().curves()[1..] {
            let receipt = piece.parallel_fidelity().unwrap();
            assert_eq!(
                receipt.metric(),
                CurveParallelFidelityMetric2::SameParameterEuclidean
            );
            assert_eq!(receipt.source_curve_index(), 1);
            assert_eq!(receipt.error_bound(), r!(1 / 100));
            let range = receipt.construction_source_range();
            assert_eq!(range.start(), &next);
            next = range.end().clone();
            let reversed = piece.reversed().unwrap();
            let mapped = reversed
                .parallel_fidelity()
                .unwrap()
                .source_parameter_at(&r!(0).into())
                .unwrap()
                .unwrap();
            assert_eq!(
                mapped.compare(&next.clone().into()).unwrap(),
                std::cmp::Ordering::Equal
            );
        }
        assert_eq!(next, r!(1));
    }
}

/// Elevate (t,t²) to a cubic without changing the curve. A rejected
/// squared cusp candidate must still be isolated in the verifier.
/// Refusal there cannot select the other construction method.
#[test]
fn cubic_verification_refusal() {
    let source = CubicBezier2::new(
        pt!(0, 0),
        Point2::new(r!(1 / 3), r!(0)),
        Point2::new(r!(2 / 3), r!(1 / 3)),
        pt!(1, 1),
    );
    let reduced = QuadraticBezier2::new(pt!(0, 0), Point2::new(r!(1 / 2), r!(0)), pt!(1, 1));
    let distance = -r!(2).sqrt().unwrap();
    let options = BezierParallelVerificationOptions::try_new(r!(8), 4).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reduction in [false, true] {
            let mut trace = ParallelPathConstructionTrace::default();
            let query = |trace: &mut ParallelPathConstructionTrace| {
                construct_cubic_parallel_spans(
                    source.clone(),
                    reduction.then(|| reduced.clone()),
                    &distance,
                    &options,
                    &policy,
                    trace,
                )
            };
            assert!(matches!(
                crate::storage::with_refused_workspace(1, 0, || query(&mut trace)),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            assert!(trace.spans.is_empty());
            assert_eq!(trace.verification_leaf_count, 0);
            decided_ok(query(&mut trace));
            assert_eq!(trace.spans.len(), 1);
            assert_eq!(trace.maximum_depth, usize::from(reduction));
            assert_eq!(
                matches!(
                    trace.spans[0].approximation().curve(),
                    BezierParallelApproximationCurve2::Quadratic(_)
                ),
                reduction
            );
        }
    }
}

/// A scalar precision cutoff can decline an individual cubic candidate.
/// Denied shared work and explicit cancellation still stop the fitter,
/// even if a fresh candidate could otherwise be verified.
#[test]
fn cubic_fallback_reasons() {
    use hyperreal::Problem;
    assert!(matches!(
        optional_cubic_fit::<()>(Err(CurveError::Scalar(Problem::Cancelled))),
        Err(CurveError::Scalar(Problem::Cancelled))
    ));
    let cutoff = || optional_cubic_fit::<()>(Err(CurveError::Scalar(Problem::Exhausted)));
    assert_eq!(decided_ok(cutoff()), None);
    crate::test_support::after_denial(|| {
        assert_eq!(
            cutoff().unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(decided_ok(cutoff()), None);
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        assert_eq!(
            optional_cubic_fit::<()>(Ok(Classification::Uncertain(reason))).unwrap(),
            Classification::Uncertain(reason)
        );
    }
    assert_eq!(
        decided_ok(optional_cubic_fit::<()>(Ok(Classification::Uncertain(
            UncertaintyReason::Boundary
        )))),
        None
    );
    assert_eq!(
        decided_ok(optional_cubic_fit::<()>(Err(CurveError::Scalar(
            Problem::UnknownZero
        )))),
        None
    );
}

/// A closed source requires a joined seam. An open source can have
/// an unresolved output seam, but neither seam may lose a refusal.
#[test]
fn seam_and_junction_reasons() {
    use Classification::{Decided, Uncertain};
    use UncertaintyReason::{Boundary, BudgetExhausted, StorageUnavailable, Unsupported};
    let line = |x: i32| {
        Curve2::try_from(
            LineSeg2::try_new(Point2::from_values(x, 0), Point2::from_values(x + 1, 0)).unwrap(),
        )
        .unwrap()
    };
    let connected = [line(0), line(1)];
    assert_eq!(verify_parallel_junctions(&connected), Decided(()));
    assert_eq!(
        verify_parallel_junctions(&[line(0), line(2)]),
        Uncertain(Unsupported)
    );
    crate::test_support::after_denial(|| {
        assert_eq!(
            verify_parallel_junctions(&connected),
            Uncertain(BudgetExhausted)
        );
        assert_eq!(verify_parallel_junctions(&[]), Uncertain(BudgetExhausted));
        assert_eq!(
            verify_parallel_closure(Decided(false), Decided(false)),
            Uncertain(BudgetExhausted)
        );
    });
    assert_eq!(
        verify_parallel_closure(Decided(true), Decided(false)),
        Uncertain(Unsupported)
    );
    assert_eq!(
        verify_parallel_closure(Decided(true), Decided(true)),
        Decided(())
    );
    assert_eq!(
        verify_parallel_closure(Decided(false), Uncertain(Boundary)),
        Decided(())
    );
    assert_eq!(
        verify_parallel_closure(Decided(true), Uncertain(Boundary)),
        Uncertain(Boundary)
    );
    for reason in [StorageUnavailable, BudgetExhausted] {
        for other in [Decided(true), Decided(false), Uncertain(Boundary)] {
            assert_eq!(
                verify_parallel_closure(other, Uncertain(reason)),
                Uncertain(reason)
            );
            assert_eq!(
                verify_parallel_closure(Uncertain(reason), other),
                Uncertain(reason)
            );
        }
    }
    assert_eq!(
        verify_parallel_closure(Uncertain(StorageUnavailable), Uncertain(BudgetExhausted)),
        Uncertain(BudgetExhausted)
    );
}

/// Seed a verifier at its final count slot so a one-leaf proof
/// exercises both sides of the storage-width boundary on every target.
#[test]
fn verifier_leaf_width() {
    let options = BezierParallelVerificationOptions::try_new(r!(1), 1).unwrap();
    let source =
        PolynomialBezierNode2::Quadratic(QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0)));
    let mut trace = ParallelVerificationTrace {
        leaf_count: usize::MAX - 1,
        ..Default::default()
    };
    let query = |trace: &mut ParallelVerificationTrace| {
        verify_parallel_node(
            source.clone(),
            source.clone(),
            None,
            &options,
            &CurveContext::STRICT,
            0,
            trace,
        )
    };
    decided_ok(query(&mut trace));
    assert_eq!(trace.leaf_count, usize::MAX);
    assert_eq!(
        query(&mut trace).unwrap(),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(trace.leaf_count, usize::MAX);
    assert!(!trace.depth_limit_reached);
}

/// For H=(1,2t), a unit left offset has K=−2 and S=1+4t².
/// Retain the high zero in K and all seven coefficients of K²−S³
/// on either parameter axis. Retry the same carrier after table refusal.
#[test]
fn cusp_storage_on_both_axes() {
    use crate::storage::refuse_workspace_for;
    let source = QuadraticBezier2::new(
        Point2::from_values(0, 0),
        Point2::new(r!(1 / 2), r!(0)),
        Point2::from_values(1, 1),
    );
    let parallel = source.parallel_left(r!(1)).unwrap();
    let differential = parallel.differential().unwrap();
    let weighted =
        || parallel_signed_curvature_polynomial(differential, Some(&[r!(1), r!(1)]), &r!(1));
    for width in [3, 4] {
        assert_eq!(
            refuse_workspace_for::<Real, _>(width, weighted),
            Err(CurveError::StorageUnavailable)
        );
    }
    assert_eq!(weighted().unwrap(), [-2, -4, -2, 0].map(Real::from));
    let residual = || parallel_cusp_residual(&[r!(-2), r!(0)], &[r!(1), r!(0), r!(4)]);
    for width in [3, 7] {
        assert_eq!(
            refuse_workspace_for::<Real, _>(width, residual),
            Err(CurveError::StorageUnavailable)
        );
    }
    for axis in [
        CurveResultantParameter::First,
        CurveResultantParameter::Second,
    ] {
        let query = || parallel.derivative_scale_polynomials(axis, RealSign::Negative, None);
        let height = if axis == CurveResultantParameter::First {
            7
        } else {
            1
        };
        assert!(matches!(
            refuse_workspace_for::<Vec<Real>, _>(height, query),
            Err(CurveError::StorageUnavailable)
        ));
        #[cfg(feature = "dispatch-trace")]
        let result = {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            let value = trace::with_recording(query).unwrap();
            let record = trace::take_trace();
            assert_eq!(record.path_count("real", "mul", "exact-rational"), 45);
            assert_eq!(record.path_count("real", "constructor", "zero"), 41);
            assert_eq!(record.correlation_summary().approximation_events, 0);
            value
        };
        #[cfg(not(feature = "dispatch-trace"))]
        let result = query().unwrap();
        let lift = |values: &[i32]| match axis {
            CurveResultantParameter::First => values
                .iter()
                .map(|x| vec![Real::from(*x)])
                .collect::<Vec<_>>(),
            CurveResultantParameter::Second => {
                vec![values.iter().copied().map(Real::from).collect()]
            }
        };
        assert_eq!(result.speed_squared.coefficients, lift(&[1, 0, 4]));
        assert_eq!(result.signed_curvature.coefficients, lift(&[-2, 0]));
        assert_eq!(
            result.cusp_norm.coefficients,
            lift(&[3, 0, -12, 0, -48, 0, -64])
        );
    }
}

/// Solve S=1 for K=−1 before restricting the source interval.
/// The positive sheet contributes no candidates. Refusing the last
/// root allocation cannot turn a pair into a singleton.
#[test]
fn quadratic_cusp_storage() {
    use crate::storage::interrupt_workspace_for;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (s, roots) in [
            (&[r!(0), r!(1)][..], vec![r!(1)]),
            (&[r!(1), r!(0), r!(1)], vec![r!(0)]),
            (&[r!(0), r!(0), r!(1)], vec![r!(-1), r!(1)]),
        ] {
            let query = || exact_quadratic_parallel_cusp_candidates(s, &[r!(-1)], &policy);
            let skip = usize::from(roots.len() == 1);
            assert_eq!(
                interrupt_workspace_for::<Real, _>(roots.len(), skip, None, query),
                Err(CurveError::StorageUnavailable)
            );
            assert_eq!(query(), Ok(Some(roots)));
            assert_eq!(
                exact_quadratic_parallel_cusp_candidates(s, &[r!(1)], &policy),
                Ok(Some(vec![]))
            );
        }
        assert_eq!(
            exact_quadratic_parallel_cusp_candidates(&[], &[r!(-1)], &policy),
            Ok(Some(vec![]))
        );
    }
}

/// The cleared equation is ((1+t)−2z)²(1+t²)−36. Check each
/// row across the z axis, including zeros above the degree of 4S.
#[test]
fn frame_equation_storage() {
    use crate::storage::{interrupt_workspace_for, refuse_workspace_for};
    let query = || {
        polynomial_unit_frame_coordinate_relation(
            &[r!(1), r!(1)],
            &[r!(2)],
            &[r!(3)],
            &[r!(1), r!(0), r!(1)],
        )
    };
    assert!(matches!(
        refuse_workspace_for::<Vec<Real>, _>(5, query),
        Err(CurveError::StorageUnavailable)
    ));
    // The translated square and W²S each reserve three coefficients
    // before the grid is constructed.
    let expected = [[-35, -4, 4], [2, -4, 0], [2, -4, 4], [2, -4, 0], [1, 0, 0]];
    for slot in 0..5 {
        assert!(matches!(
            interrupt_workspace_for::<Real, _>(3, slot + 2, None, query),
            Err(CurveError::StorageUnavailable)
        ));
    }
    let result = query().unwrap();
    assert_eq!(result.coefficients.len(), expected.len());
    for (actual, row) in result.coefficients.iter().zip(expected) {
        assert_eq!(*actual, row.map(Real::from));
    }
}

/// At t=1/2 a distance of √2 gives a cusp. Add an exact
/// angle-addition zero to force the bounded predicate to request
/// the quadratic proof. Its refusal must block the derivative.
#[test]
fn cusp_derivative_storage() {
    let source = QuadraticBezier2::new(pt!(0, 0), Point2::new(r!(1 / 2), r!(0)), pt!(1, 1));
    let distance = r!(2).sqrt().unwrap() + crate::test_support::terminally_unresolved_zero();
    let parallel = source.parallel_left(distance.clone()).unwrap();
    parallel.differential().unwrap();
    let expected = r!(1) + ((&distance * r!(-2)) / (r!(2) * r!(2).sqrt().unwrap())).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || parallel.derivative_at_with_policy(&r!(1 / 2), &policy);
        assert!(matches!(
            crate::storage::refuse_workspace_for::<Real, _>(3, query),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let derivative = decided_ok(query());
        assert_eq!(derivative.dx(), &expected);
        assert_eq!(derivative.dy(), &expected);
    }
}

/// Both control rows and every yD−N row must survive before an
/// algebraic parameter can be mapped back to the unit chart.
#[test]
fn power_and_incidence_storage() {
    use crate::storage::{interrupt_workspace_for, refuse_workspace_for};
    let source = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 1));
    let controls = || polynomial_control_power_basis(&source.control_points());
    for skip in 0..2 {
        assert_eq!(
            interrupt_workspace_for::<Real, _>(3, skip, None, controls),
            Err(CurveError::StorageUnavailable)
        );
    }
    let (x, y) = controls().unwrap();
    assert_eq!(x, [r!(0), r!(2), r!(0)]);
    assert_eq!(y, [r!(0), r!(0), r!(1)]);
    let root = BezierParameter2::Algebraic(crate::test_support::strict_parameter(
        vec![r!(-1), r!(0), r!(2)],
        r!(0),
        r!(1),
    ));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || selected_rational_parameter_image(&y, &[r!(1)], &root, &policy);
        assert!(matches!(
            refuse_workspace_for::<Vec<Real>, _>(3, query),
            Err(CurveError::StorageUnavailable)
        ));
        for skip in 0..3 {
            assert!(matches!(
                interrupt_workspace_for::<Real, _>(2, skip, None, query),
                Err(CurveError::StorageUnavailable)
            ));
        }
        let image = crate::test_support::decided(query().unwrap().unwrap()).unwrap();
        assert_eq!(
            decided_ok(
                image.cmp_by_refinement_with_policy(&BezierParameter2::Exact(r!(1 / 2)), &policy)
            ),
            std::cmp::Ordering::Equal
        );
    }
}

/// A refused speed certificate leaves both caches vacant. The
/// distance-specific owner can fail after the source proof succeeds.
#[test]
fn ph_certificate_storage() {
    use crate::storage::interrupt_owner;
    let line = LineSeg2::try_new(pt!(0, 0), pt!(2, 0)).unwrap();
    let source = QuadraticBezier2::from_line_segment(line).unwrap();
    let parallel = source.parallel_left(r!(1)).unwrap();
    let query = || parallel.exact_pythagorean_hodograph_offset();
    refused(interrupt_owner::<BezierParameterPolynomial, _>(
        0, None, query,
    ));
    assert!(parallel.data.source.unit_ph_speed.get().is_none());
    assert!(parallel.data.certified_ph_offset.get().is_none());
    refused(interrupt_owner::<CertifiedPythagoreanHodographOffset2, _>(
        0, None, query,
    ));
    assert!(matches!(
        parallel.data.source.unit_ph_speed.get(),
        Some(Some(_))
    ));
    assert!(parallel.data.certified_ph_offset.get().is_none());
    let result = query().unwrap().unwrap();
    assert_eq!(result.speed_polynomial(), &[r!(2)]);
    assert_eq!(result.curve().start(), &pt!(0, 1));
    assert_eq!(result.curve().end(), &pt!(2, 1));
    assert_eq!(query().unwrap(), Some(result));
}

/// The cubic (3t−t³,3t²) has speed 3+3t². Each coordinate
/// needs six coefficients for its product with the speed and
/// again after adding the normal term. Only the speed may be cached
/// if any one of these rows is refused.
#[test]
fn ph_numerator_storage() {
    let source = CubicBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 1), pt!(2, 3));
    let parallel = source.parallel_left(r!(1)).unwrap();
    let query = || parallel.exact_pythagorean_hodograph_offset();
    for skip in 0..4 {
        refused(crate::storage::interrupt_workspace_for::<Real, _>(
            6, skip, None, query,
        ));
        assert!(matches!(
            parallel.data.source.unit_ph_speed.get(),
            Some(Some(_))
        ));
        assert!(parallel.data.certified_ph_offset.get().is_none());
    }
    let result = query().unwrap().unwrap();
    assert_eq!(result.speed_polynomial(), &[r!(3), r!(0), r!(3)]);
    assert_eq!(result.curve().start(), &pt!(0, 1));
    assert_eq!(result.curve().end(), &pt!(1, 3));
    assert_eq!(result.rational_degree(), 5);
}

/// Two constant quadratics exactly two units apart never satisfy a
/// one-unit tube. The first rejected branch can be much deeper than
/// the native call stack. SVG replay also needs its cutoff diagnostic.
#[test]
fn deep_parallel_verification() {
    let point = |y: i32| {
        let p = Point2::new(r!(0), Real::from(y));
        QuadraticBezier2::new(p.clone(), p.clone(), p)
    };
    let parallel = point(0).parallel_left(r!(0)).unwrap();
    let options = BezierParallelVerificationOptions::try_new(r!(1), 1024).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let verify = |candidate: QuadraticBezier2| {
            parallel
                .verify_polynomial_candidate_with_depth_diagnostic(
                    candidate.into(),
                    &options,
                    &policy,
                )
                .unwrap()
        };
        assert_eq!(
            verify(point(2)),
            (
                Classification::Uncertain(UncertaintyReason::Unsupported),
                true
            )
        );
        let (Classification::Decided(retry), false) = verify(point(1)) else {
            panic!("the inclusive tube contains its boundary");
        };
        assert_eq!((retry.maximum_depth(), retry.leaf_count()), (0, 1));
    }
}

/// Exercise only the adaptive builder, bypassing public regularity
/// admission. A stationary source forces every attempted fit to decline
/// without spending the verifier's separate depth allowance.
fn deep_rejected_fit(cubic: bool) {
    let options = BezierParallelVerificationOptions::try_new(r!(1), 512).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut trace = ParallelPathConstructionTrace::default();
        let answer = if cubic {
            construct_cubic_parallel_spans(
                CubicBezier2::new(pt!(0, 0), pt!(0, 0), pt!(0, 0), pt!(0, 0)),
                None,
                &r!(1),
                &options,
                &policy,
                &mut trace,
            )
        } else {
            construct_quadratic_parallel_spans(
                QuadraticBezier2::new(pt!(0, 0), pt!(0, 0), pt!(0, 0)),
                &r!(1),
                &options,
                &policy,
                &mut trace,
            )
        };
        assert_eq!(
            answer.unwrap(),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
        assert_eq!(trace.maximum_depth, options.max_depth());
        assert_eq!(trace.verification_leaf_count, 0);
        assert!(trace.spans.is_empty());
    }
}

/// The quadratic builder must reach its configured cutoff without
/// exhausting the process stack or committing a tentative span.
#[test]
fn deep_quadratic_fit() {
    deep_rejected_fit(false);
}

/// Each cubic split tries a reduced quadratic before retrying the
/// original family. Both attempts share one construction depth.
#[test]
fn deep_cubic_fit() {
    deep_rejected_fit(true);
}

/// For Q(t) = (0,t) against the origin, the quadratic derivative
/// controls both have length one. A tolerance of 9/8 admits the left
/// half and both right quarters, with equality on the last leaf.
#[test]
fn asymmetric_parallel_verification() {
    let source = QuadraticBezier2::new(pt!(0, 0), pt!(0, 0), pt!(0, 0));
    let candidate = QuadraticBezier2::new(pt!(0, 0), Point2::new(r!(0), r!(1 / 2)), pt!(0, 1));
    let parallel = source.parallel_left(r!(0)).unwrap();
    let options = BezierParallelVerificationOptions::try_new(r!(9 / 8), 2).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            parallel
                .verify_polynomial_candidate_with_depth_diagnostic(
                    candidate.clone().into(),
                    &options,
                    &policy,
                )
                .unwrap()
        };
        #[cfg(feature = "dispatch-trace")]
        let result = {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            let result = trace::with_recording(query);
            let counts = trace::take_trace();
            assert_eq!(counts.path_count("real", "mul", "exact-rational"), 188);
            assert_eq!(counts.path_count("real", "constructor", "zero"), 148);
            assert_eq!(counts.correlation_summary().approximation_events, 0);
            result
        };
        #[cfg(not(feature = "dispatch-trace"))]
        let result = query();
        let (Classification::Decided(proof), false) = result else {
            panic!("the final leaf meets the tolerance");
        };
        assert_eq!((proof.leaf_count(), proof.maximum_depth()), (3, 2));
        assert_eq!(proof.error_bound(), &r!(9 / 8));
        assert_eq!(proof.curve(), &candidate.clone().into());
    }
}

/// The zero-offset line and its degree elevation agree pointwise.
/// All derivative rows, including the elevated row and final difference,
/// must be available before the proof can publish a leaf.
#[test]
fn parallel_derivative_storage() {
    let q = QuadraticBezier2::new(pt!(0, 0), pt!(3, 0), pt!(6, 0));
    let c = CubicBezier2::new(pt!(0, 0), pt!(2, 0), pt!(4, 0), pt!(6, 0));
    let options = BezierParallelVerificationOptions::try_new(r!(1), 1).unwrap();
    for (parallel, candidate) in [
        (
            q.parallel_left(r!(0)).unwrap(),
            BezierParallelApproximationCurve2::from(c.clone()),
        ),
        (c.parallel_left(r!(0)).unwrap(), q.clone().into()),
    ] {
        let verify = || parallel.verify_polynomial_candidate(candidate.clone(), &options);
        // The lower-degree derivative needs two controls. Both the
        // higher derivative and the elevated lower row need three.
        for (len, skip) in [(2, 0), (3, 0), (3, 1)] {
            refused(crate::storage::interrupt_workspace_for::<(Real, Real), _>(
                len, skip, None, verify,
            ));
        }
        let proof = verify().unwrap();
        assert_eq!(proof.leaf_count(), 1);
        assert_eq!(proof.curve(), &candidate);
    }
    let offset = q.parallel_left(r!(1)).unwrap();
    let shifted = QuadraticBezier2::new(pt!(0, 1), pt!(3, 1), pt!(6, 1));
    let verify = || offset.verify_polynomial_candidate(shifted.clone().into(), &options);
    for (len, skip) in [(2, 0), (2, 1), (1, 0), (2, 2)] {
        refused(crate::storage::interrupt_workspace_for::<(Real, Real), _>(
            len, skip, None, verify,
        ));
    }
    assert_eq!(verify().unwrap().leaf_count(), 1);
}

/// Refuse the first and a later growth of the verifier's pending
/// siblings. Cancellation during growth must stop before the next
/// cell, without changing a resource failure into a depth cutoff.
#[test]
fn pending_parallel_siblings() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    /// Right sibling with both local control nets and their common depth.
    type Pending = ((PolynomialBezierNode2, PolynomialBezierNode2), usize);
    let source = QuadraticBezier2::new(pt!(0, 0), pt!(0, 0), pt!(0, 0));
    let candidate = QuadraticBezier2::new(pt!(0, 2), pt!(0, 2), pt!(0, 2));
    let parallel = source.parallel_left(r!(0)).unwrap();
    let options = BezierParallelVerificationOptions::try_new(r!(1), 32).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            parallel
                .verify_polynomial_candidate_with_depth_diagnostic(
                    candidate.clone().into(),
                    &options,
                    &policy,
                )
                .unwrap()
        };
        for skip in [0, 1] {
            assert_eq!(
                crate::storage::interrupt_growth::<Pending, _>(skip, None, query),
                (
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable),
                    false
                )
            );
            let token = CancellationToken::new();
            let mut checked = false;
            let run = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                assert_eq!(
                    crate::storage::interrupt_growth::<Pending, _>(
                        skip,
                        Some(token.clone()),
                        query
                    ),
                    (
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted),
                        false
                    )
                );
                checked = true;
            });
            assert!(checked);
            assert_eq!(run.result.unwrap_err().kind(), WorkKind::Cancellation);
        }
        assert_eq!(
            query(),
            (
                Classification::Uncertain(UncertaintyReason::Unsupported),
                true
            )
        );
    }
}
