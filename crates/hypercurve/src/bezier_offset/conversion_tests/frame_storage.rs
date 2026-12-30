//! Refuse coefficient rows and owners in selected circle construction.
//! Each retry reuses the same source and the same quadratic selection.

use super::*;
use crate::storage::{interrupt_owner, interrupt_workspace_for};
use crate::test_support::{after_denial, decided_ok};

/// For a constant frame the first fourteen one-slot rows make the
/// homogeneous expression and its three copies. The next three enter
/// coordinate reduction. A refused reduction must not publish the
/// retained expression as a fallback.
#[test]
fn point_reduction_refusal() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle(&policy);
        let frame = circle.data.frame.rational_required().unwrap();
        let query = || frame.point_image_at_parallel_distance(&r!(1), &policy);
        for skip in 0..17 {
            assert!(
                matches!(
                    interrupt_workspace_for::<Real, _>(1, skip, None, query),
                    Err(CurveError::StorageUnavailable)
                ),
                "row {skip}"
            );
        }
        after_denial(|| {
            assert!(matches!(
                query(),
                Err(CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::BudgetExhausted
                })
            ))
        });
        let image = query().unwrap();
        assert_eq!(image.exact_point(&policy).unwrap(), Some(pt!(1, 0)));
        assert_eq!(
            image.parameter().polynomial_coefficients,
            frame.data.parameter.polynomial().coefficients()
        );
        let tangent = || frame.tangent_image_from_frame_scales(&r!(3), &r!(4), &r!(1), &policy);
        for skip in 0..7 {
            assert!(matches!(
                interrupt_workspace_for::<Real, _>(1, skip, None, tangent),
                Err(CurveError::StorageUnavailable)
            ));
        }
        let derivative = decided_ok(tangent());
        assert_eq!(
            derivative.coordinate_polynomials(),
            (&[r!(3)][..], &[r!(4)][..], &[r!(1)][..])
        );
    }
}

/// Add five times the positive x direction to the origin (2+3t,0)
/// without losing the term above the normal's degree.
#[test]
fn displaced_numerators() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle =
            synthetic_independent_unit_cusp_semicircle_with_center_x(vec![r!(2), r!(3)], &policy);
        let query = || {
            circle
                .data
                .frame
                .point_numerators_at_parallel_distance(&r!(5))
                .unwrap()
        };
        #[cfg(feature = "dispatch-trace")]
        let value = {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            let value = trace::with_recording(query);
            let record = trace::take_trace();
            assert_eq!(record.path_count("real", "mul", "exact-rational"), 2);
            assert_eq!(record.path_count("real", "constructor", "zero"), 2);
            assert_eq!(record.correlation_summary().approximation_events, 0);
            value
        };
        #[cfg(not(feature = "dispatch-trace"))]
        let value = query();
        assert_eq!(value, (vec![r!(7), r!(3)], vec![r!(0)]));
    }
}

/// A reversal and the opposite half exchange diameter endpoints, but
/// only the reversal changes traversal. Each chart owns a fresh cache.
#[test]
fn half_owners() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle(&policy);
        let reverse = || circle.reversed();
        let other = || circle.complementary_half();
        let scale = || circle.scaled_radial_distance(&r!(2), &policy);
        for result in [
            interrupt_owner::<BezierAlgebraicCuspSemicircleData2, _>(0, None, reverse),
            interrupt_owner::<BezierAlgebraicCuspSemicircleData2, _>(0, None, other),
        ] {
            assert_eq!(result.unwrap_err(), CurveError::StorageUnavailable);
        }
        assert_eq!(
            interrupt_owner::<BezierAlgebraicCuspSemicircleData2, _>(0, None, scale).unwrap_err(),
            CurveError::StorageUnavailable
        );
        let reversed = reverse().unwrap();
        let complementary = other().unwrap();
        assert!(reversed.is_clockwise());
        assert!(!complementary.is_clockwise());
        for half in [&reversed, &complementary] {
            assert!(circle.data.frame.shares_storage(&half.data.frame));
            assert!(!triomphe::Arc::ptr_eq(&circle.data, &half.data));
            assert!(circle.shares_structural_supporting_circle(half));
            assert_eq!(
                half.start_point_image(&policy).unwrap(),
                circle.end_point_image(&policy).unwrap()
            );
        }
        let scaled = decided_ok(scale()).unwrap();
        assert_eq!(scaled.radial_distance(), &r!(2));
        assert_eq!(circle.radial_distance(), &r!(1));
        assert_eq!(complementary.complementary_half().unwrap(), circle);
    }
}

/// Transform C=(1,0) with a reflection and scale of two followed by
/// translation (5,−7). The diameter starting on the positive x axis
/// must then start at (1,−7) and end at (5,−7).
#[test]
fn direct_frame_transform() {
    let transform =
        Similarity2::try_from_real_affine(r!(-2), r!(0), r!(0), r!(2), r!(5), r!(-7)).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let original = synthetic_independent_unit_cusp_semicircle(&policy);
        let center = CurvePoint2::from(original.start_point_image(&policy).unwrap());
        let construct = || {
            BezierAlgebraicCuspSemicircle2::from_retained_center_and_certified_unit_normal(
                &center,
                (r!(1), r!(0)),
                r!(1),
                false,
                &policy,
            )
        };
        for failure in [
            interrupt_owner::<(Real, Real), _>(0, None, construct),
            interrupt_owner::<BezierParallelAlgebraicCuspFrameData2, _>(0, None, construct),
            interrupt_owner::<BezierAlgebraicCuspSemicircleData2, _>(0, None, construct),
        ] {
            assert_eq!(failure.unwrap_err(), CurveError::StorageUnavailable);
        }
        let circle = decided_ok(construct()).unwrap();
        let query = || circle.transform_similarity(&transform);
        for failure in [
            interrupt_owner::<(Real, Real), _>(0, None, query),
            interrupt_owner::<BezierParallelAlgebraicCuspFrameData2, _>(0, None, query),
            interrupt_owner::<BezierAlgebraicCuspSemicircleData2, _>(0, None, query),
        ] {
            assert_eq!(failure.unwrap_err(), CurveError::StorageUnavailable);
        }
        let transformed = query().unwrap();
        assert!(transformed.is_clockwise());
        assert_eq!(transformed.radial_distance(), &r!(-2));
        assert_eq!(transformed.cusp_parameter(), circle.cusp_parameter());
        assert_eq!(
            transformed
                .start_point_image(&policy)
                .unwrap()
                .exact_point(&policy)
                .unwrap(),
            Some(pt!(1, -7))
        );
        assert_eq!(
            transformed
                .end_point_image(&policy)
                .unwrap()
                .exact_point(&policy)
                .unwrap(),
            Some(pt!(5, -7))
        );
    }
}

/// Reject the two direction owners independently of the outer chart.
/// Both horizontal sources retain the upward normal after retry.
#[test]
fn selected_normal_owners() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let anchor = chord_builders::horizontal(0, 2);
        let chord = || {
            BezierAlgebraicCuspSemicircle2::from_retained_center_and_chord_normal(
                pt!(3, -2).into(),
                anchor.clone(),
                r!(1),
                false,
                &policy,
            )
        };
        assert_eq!(
            interrupt_owner::<BezierSelectedChordNormalFrameData2, _>(0, None, chord).unwrap_err(),
            CurveError::StorageUnavailable
        );
        let circle = decided_ok(chord()).unwrap();
        assert_eq!(decided_ok(circle.exact_center(&policy)), Some(pt!(3, -2)));

        let (source, _) = selected_fiber_rational_quarter(true, &policy);
        let frame = source.data.frame.parallel_normal().unwrap();
        let parallel = || {
            BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                frame.center_support.clone(),
                frame.center_parameter.clone(),
                r!(1),
                false,
                &policy,
            )
        };
        assert_eq!(
            interrupt_owner::<BezierSelectedParallelNormalFrameData2, _>(0, None, parallel)
                .unwrap_err(),
            CurveError::StorageUnavailable
        );
        assert_eq!(decided_ok(parallel()).unwrap(), source);
    }
}
