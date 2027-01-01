//! Quadrant selection, axis conventions and cancellation for atan, atan2 and atanh.

use hyperreal::{Problem, Rational, Real};

/// Build the zero identity sin²(e) + cos²(e) − 1 while retaining its unresolved sign.
fn opaque_zero() -> Real {
    Real::e().sin().powi(2.into()).unwrap() + Real::e().cos().powi(2.into()).unwrap() - Real::one()
}

#[test]
/// On the right half-plane compare with atan(y/x) for three positive denominators and repeat after warming.
fn positive_x_does_not_require_a_y_sign() {
    let y = opaque_zero();
    assert_eq!(
        y.certified_sign_until(Real::DEFAULT_COMPARISON_FLOOR)
            .sign(),
        None
    );
    for x in [Real::one(), Real::pi(), Real::one() + &y] {
        let expected = (y.clone() / &x).unwrap().atan().unwrap();
        let actual = y.clone().atan2(x.clone()).unwrap();
        assert_eq!(
            (actual.clone() - &expected).exact_rational_normal_form(),
            Some(Rational::zero())
        );
        #[cfg(feature = "serde")]
        assert_eq!(actual.to_json(), expected.to_json());
        assert_eq!(y.clone().atan2(x).unwrap(), actual);
    }
}

#[test]
/// Use zero and its ±10^-1000 perturbations to separate quadrant ambiguity from right-half-plane evaluation.
fn unresolved_y_on_the_left_or_origin_keeps_typed_exhaustion() {
    for y in [
        opaque_zero(),
        opaque_zero() + "1e-1000".parse::<Real>().unwrap(),
        opaque_zero() - "1e-1000".parse::<Real>().unwrap(),
    ] {
        assert_eq!(
            y.certified_sign_until(Real::DEFAULT_COMPARISON_FLOOR)
                .sign(),
            None
        );
        assert_eq!(y.clone().atan2(-Real::one()), Err(Problem::Exhausted));
        assert_eq!(y.clone().atan2(Real::zero()), Err(Problem::Exhausted));
        let actual = y.clone().atan2(Real::one()).unwrap();
        let expected = y.atan().unwrap();
        assert_eq!(
            (actual - expected).exact_rational_normal_form(),
            Some(Rational::zero())
        );
    }
}

#[test]
/// Check nine integer points against the defining quadrant formulas, including the origin convention atan2(0,0) = 0.
fn previous_axes_and_quadrants_retain_their_exact_forms() {
    for y in [-3_i32, 0, 3] {
        for x in [-2, 0, 2] {
            let expected = if x == 0 {
                (Real::from(y.signum()) * Real::pi() / Real::from(2)).unwrap()
            } else if y == 0 && x < 0 {
                Real::pi()
            } else {
                let base = (Real::from(y) / Real::from(x)).unwrap().atan().unwrap();
                if x > 0 {
                    base
                } else {
                    base + Real::from(y.signum()) * Real::pi()
                }
            };
            let actual = Real::from(y).atan2(Real::from(x)).unwrap();
            assert_eq!(actual, expected);
            #[cfg(feature = "serde")]
            assert_eq!(actual.to_json(), expected.to_json());
        }
    }
}

#[test]
/// Require exact axis angles after the sign of an opaque coordinate separates from zero.
fn axes_with_refinement_proven_signs_keep_exact_pi_multiples() {
    let half = (Real::one() / Real::from(2)).unwrap();
    for sign in [-1, 1] {
        let y = opaque_zero() + Real::from(sign) * &half;
        assert_eq!(y.structural_facts().sign, None);
        let expected = (Real::from(sign) * Real::pi() / Real::from(2)).unwrap();
        assert_eq!(y.atan2(Real::zero()).unwrap(), expected);
    }
    let x = opaque_zero() - half;
    assert_eq!(x.structural_facts().sign, None);
    assert_eq!(Real::zero().atan2(x).unwrap(), Real::pi());
}

#[test]
/// Enclose atan2(0,1) across mixed precisions, then stop and retry concurrent reads of the same graph.
fn retained_opaque_argument_keeps_abort_and_precision_semantics() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let signal = Arc::new(AtomicBool::new(false));
    let mut y = opaque_zero();
    y.abort(signal.clone());
    let value = y.atan2(Real::one()).unwrap();
    let mut previous: Option<[Rational; 2]> = None;
    for bits in [32, 512, 64, 256] {
        let current = value.certified_rational_interval(-bits).unwrap();
        assert!(current[0] <= Rational::zero() && Rational::zero() <= current[1]);
        if let Some(old) = previous {
            assert!(old[0] <= current[1] && current[0] <= old[1]);
        }
        previous = Some(current);
    }
    signal.store(true, Ordering::Relaxed);
    assert!(value.certified_rational_interval(-1024).is_none());
    signal.store(false, Ordering::Relaxed);
    std::thread::scope(|scope| {
        for bits in [32, 128, 256, 512] {
            let value = &value;
            scope.spawn(move || {
                let [lo, hi] = value.certified_rational_interval(-bits).unwrap();
                assert!(lo <= Rational::zero() && Rational::zero() <= hi);
            });
        }
    });
}

#[test]
/// Bound the deviation from signed π/2 by 2^-128 when x is opaque zero and y is a unit.
fn known_nonzero_y_reuses_computable_half_angle_when_x_is_unresolved() {
    for sign in [-1, 1] {
        let value = Real::from(sign).atan2(opaque_zero()).unwrap();
        let expected = (Real::from(sign) * Real::pi() / Real::from(2)).unwrap();
        let [lo, hi] = (value - expected)
            .certified_rational_interval(-160)
            .unwrap();
        let bound = Rational::fraction(1, 2).unwrap().powi(128.into()).unwrap();
        assert!(lo >= -bound.clone() && hi <= bound);
    }
}

#[test]
/// Separate ±10^-320 and check the branch correction on the negative x-axis side.
fn original_small_offsets_keep_certified_left_quadrants() {
    for sign in [-1, 1] {
        let y = opaque_zero() + Real::from(sign) * "1e-320".parse::<Real>().unwrap();
        assert_eq!(
            y.certified_sign_until(Real::DEFAULT_COMPARISON_FLOOR)
                .sign(),
            Some(if sign > 0 {
                hyperreal::RealSign::Positive
            } else {
                hyperreal::RealSign::Negative
            })
        );
        let expected = (-y.clone()).atan().unwrap() + Real::from(sign) * Real::pi();
        let actual = y.atan2(-Real::one()).unwrap();
        assert_eq!(
            (actual - expected).exact_rational_normal_form(),
            Some(Rational::zero())
        );
    }
}

#[test]
/// Check inherited stops and compatible retry enclosures for deferred atan and atan2 on cold and warm inputs.
fn deferred_atan_keeps_input_cancellation_cold_and_after_warming() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    for warm in [false, true] {
        let signal = Arc::new(AtomicBool::new(!warm));
        let mut input = Real::e().sin();
        input.abort(signal.clone());
        let values = [
            input.clone().atan().unwrap(),
            input.atan2(Real::one()).unwrap(),
        ];
        if warm {
            for value in &values {
                assert!(value.certified_rational_interval(-128).is_some());
            }
        }
        signal.store(true, Ordering::Relaxed);
        for value in &values {
            assert!(value.certified_rational_interval(-512).is_none());
        }
        signal.store(false, Ordering::Relaxed);
        let expected = Real::e()
            .sin()
            .atan()
            .unwrap()
            .certified_rational_interval(-512)
            .unwrap();
        for value in values {
            let actual = value.certified_rational_interval(-512).unwrap();
            assert!(actual[0] <= expected[1] && expected[0] <= actual[1]);
        }
    }
}

/// A pending stop must reach a nonrational result before and after warming.
/// On retry check an independent open interval and overlap at higher precision.
fn check_stop_and_retry(value: Real, stop: &std::sync::atomic::AtomicBool, lo: i32, hi: i32) {
    use std::sync::atomic::Ordering;
    let mut previous: Option<[Rational; 2]> = None;
    for precision in [-96, -192] {
        stop.store(true, Ordering::Relaxed);
        assert!(value.certified_rational_interval(precision).is_none());
        assert!(value.cached_rational_interval(-96).is_none());
        stop.store(false, Ordering::Relaxed);
        let bounds = value.certified_rational_interval(precision).unwrap();
        assert!(Rational::from(lo) < bounds[0] && bounds[0] <= bounds[1]);
        assert!(bounds[1] < Rational::from(hi));
        if let Some(old) = previous {
            assert!(old[0] <= bounds[1] && bounds[0] <= old[1]);
        }
        previous = Some(bounds);
    }
}

/// Exact π/4, the reciprocal reduction at 2 and a rational deferred atan
/// all require refinement even though the source coordinate is rational.
#[test]
fn atan_reductions_retain_cancellation() {
    for (mut input, lower) in [
        (Real::one(), 0),
        (Real::from(2), 1),
        ("0.5".parse().unwrap(), 0),
    ] {
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        input.abort(stop.clone());
        check_stop_and_retry(input.atan().unwrap(), &stop, lower, lower + 1);
    }
}

/// Exercise the half-log, asinh(1), endpoint-adjacent and general log-ratio
/// forms. All arguments lie in (0,tanh(2)).
#[test]
fn atanh_reductions_retain_cancellation() {
    let half: Real = "0.5".parse().unwrap();
    for mut input in [
        half.clone(),
        half.clone().sqrt().unwrap(),
        "0.9".parse().unwrap(),
        opaque_zero() + half,
    ] {
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        input.abort(stop.clone());
        check_stop_and_retry(input.atanh().unwrap(), &stop, 0, 2);
    }
}

/// Check the horizontal coordinate alone, the vertical coordinate alone and
/// one shared flag across both operands. The angle lies between 0 and π/2.
#[test]
fn atan2_reductions_retain_cancellation() {
    for (horizontal, vertical) in [(true, false), (false, true), (true, true)] {
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let mut x = "0.5".parse::<Real>().unwrap().sqrt().unwrap();
        let mut y = Real::one();
        if horizontal {
            x.abort(stop.clone());
        }
        if vertical {
            y.abort(stop.clone());
        }
        check_stop_and_retry(y.atan2(x).unwrap(), &stop, 0, 2);
    }
}

/// A recognized axis and a half-angle reduction with unresolved x both
/// return π/2 for these inputs. Each must keep the coordinate's flag.
#[test]
fn atan2_axis_and_half_angle_stop_and_retry() {
    for mut x in [Real::zero(), opaque_zero()] {
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        x.abort(stop.clone());
        check_stop_and_retry(Real::one().atan2(x).unwrap(), &stop, 1, 2);
    }
}

/// Distinct controllers cannot be collapsed into one new flag. In particular
/// a horizontal flag must not replace the deferred vertical kernel's flag.
#[test]
fn atan2_distinct_flags_preserve_the_deferred_vertical_signal() {
    let mut y = Real::e().sin();
    let mut x = Real::one();
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    y.abort(stop.clone());
    x.abort(std::sync::Arc::new(std::sync::atomic::AtomicBool::new(
        false,
    )));
    check_stop_and_retry(y.atan2(x).unwrap(), &stop, 0, 1);
}

/// The signal transfer must leave each selected exact or deferred scalar
/// route intact. Count the inner reduced atan as well as its outer call.
#[cfg(feature = "dispatch-trace")]
#[test]
fn cancellation_preserves_inverse_tangent_dispatch() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    let mut unit = Real::one();
    let mut two = Real::from(2);
    let mut root = "0.5".parse::<Real>().unwrap().sqrt().unwrap();
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    for input in [&mut unit, &mut two, &mut root] {
        input.abort(stop.clone());
    }
    reset();
    with_recording(|| {
        unit.clone().atan2(unit).unwrap();
        two.atan().unwrap();
        root.atanh().unwrap();
    });
    let trace = take_trace();
    for (operation, path) in [
        ("atan2", "quadrant-right"),
        ("atan", "exact-special-form"),
        ("atan", "rational-reciprocal-form"),
        ("atan", "generic-computable"),
        ("atanh", "sqrt-half-asinh-one"),
    ] {
        assert_eq!(trace.path_count("real", operation, path), 1);
    }
    assert_eq!(trace.operation_count("real", "atan"), 3);
    assert_eq!(trace.operation_count("real", "atan2"), 1);
    assert_eq!(trace.operation_count("real", "atanh"), 1);
}

/// Neither sign is structural here. A first search can miss both. Retry
/// on the same graph must use a newly separated y even when x stays opaque.
/// For x = ±10^-1500 and y = ±10^-100, the angular distance from signed
/// π/2 is atan(10^-1400), smaller than 2^-128.
#[test]
fn refined_ordinate_selects_the_half_angle_across_the_vertical_axis() {
    use hyperreal::{Computable, RealSign};
    for sign in [-1, 1] {
        let y = opaque_zero() + Real::from(sign) * "1e-100".parse::<Real>().unwrap();
        assert_eq!(y.structural_facts().sign, None);
        let unit_circle_error = Computable::e()
            .sin()
            .square()
            .add(Computable::e().cos().square())
            .add(Computable::one().negate());
        let ordinate = unit_circle_error.clone().add(Computable::rational(
            if sign > 0 { "1e-100" } else { "-1e-100" }.parse().unwrap(),
        ));
        assert_eq!(ordinate.structural_facts().sign, None);
        let abscissa = unit_circle_error.add(Computable::rational("1e-1500".parse().unwrap()));
        assert!(ordinate.clone().atan2(abscissa.clone(), -64).is_none());
        let floor = Real::DEFAULT_COMPARISON_FLOOR;
        assert_eq!(abscissa.sign_until(floor), None);
        let angle = ordinate.clone().atan2(abscissa, floor).unwrap();
        assert_eq!(
            ordinate.sign_until(floor),
            Some(if sign > 0 {
                RealSign::Positive
            } else {
                RealSign::Negative
            })
        );
        let half_pi = Computable::pi().approx(-159);
        let error = angle.approx(-160) - half_pi * sign;
        assert!(error >= (-3).into() && error <= 3.into());

        let expected = (Real::from(sign) * Real::pi() / Real::from(2)).unwrap();
        let bound = Rational::fraction(1, 2).unwrap().powi(128.into()).unwrap();
        for dx in ["1e-1500", "-1e-1500"] {
            let x = opaque_zero() + dx.parse::<Real>().unwrap();
            assert_eq!(x.refine_sign_until(floor), None);
            let actual = y.clone().atan2(x).unwrap();
            let delta = actual - &expected;
            let [lo, hi] = delta.certified_rational_interval(-160).unwrap();
            assert!(lo >= -bound.clone() && hi <= bound);
            // With t = |x/y|, integrating 1/(1+s²) gives t/2 < atan(t) < t.
            // Refine beyond the construction floor to reject an axis snap
            // and check which side of the vertical the retained angle lies on.
            let displacement = if dx.starts_with('-') == (sign > 0) {
                delta
            } else {
                -delta
            };
            let [lo, hi] = displacement.certified_rational_interval(-4800).unwrap();
            let t: Rational = "1e-1400".parse().unwrap();
            assert!(lo > &t / Rational::from(2));
            assert!(hi < t * Rational::from(2));
        }
    }
}

/// Without proof that y is nonzero the half-angle denominator may vanish.
/// Keep a refusal at an unresolved origin, including an exactly zero ordinate.
#[test]
fn unresolved_abscissa_requires_a_nonzero_ordinate() {
    for y in [
        Real::zero(),
        opaque_zero(),
        opaque_zero() + "1e-1500".parse::<Real>().unwrap(),
    ] {
        assert_eq!(y.atan2(opaque_zero()), Err(Problem::Exhausted));
    }
}

/// The refined vertical sign selects exactly one continuous half-angle
/// branch. A missing proof must never take either signed branch.
#[cfg(feature = "dispatch-trace")]
#[test]
fn half_angle_dispatch_requires_nonzero_evidence() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    for (dy, branch) in [
        ("1e-100", Some("half-angle-positive-y")),
        ("-1e-100", Some("half-angle-negative-y")),
        ("1e-1500", None),
    ] {
        let x = opaque_zero();
        let y = opaque_zero() + dy.parse::<Real>().unwrap();
        assert_eq!(y.structural_facts().sign, None);
        reset();
        let result = with_recording(|| y.atan2(x));
        let trace = take_trace();
        assert_eq!(trace.operation_count("real", "atan2"), 0);
        assert_eq!(
            trace.operation_count("computable", "atan2"),
            u64::from(branch.is_some())
        );
        if let Some(path) = branch {
            result.unwrap();
            assert_eq!(trace.path_count("computable", "atan2", path), 1);
        } else {
            assert_eq!(result, Err(Problem::Exhausted));
        }
    }
}

/// For a = 2 + √2 and r = √a, 1/(1+r) + (1-r)/(a-1) is exactly zero.
/// Exercise the origin and both vertical directions when the zero
/// abscissa requires proof. A zero ordinate on the cut selects +π.
#[test]
fn algebraic_zero_after_refinement_selects_exact_axes() {
    use hyperreal::Computable;
    let a = Real::from(2) + Real::from(2).sqrt().unwrap();
    let r = a.clone().sqrt().unwrap();
    let zero = (Real::one() / (&r + Real::one())).unwrap()
        + ((Real::one() - r) / (a - Real::one())).unwrap();
    assert_eq!(zero.structural_facts().sign, None);
    assert_eq!(Real::zero().atan2(zero).unwrap(), Real::zero());

    let algebraic_zero = || {
        let two = Computable::rational(2.into());
        let a = two.clone().sqrt().add(two);
        let r = a.clone().sqrt();
        let direct = r.clone().add(Computable::one()).inverse();
        let numerator = Computable::one().add(r.negate());
        let denominator = a.add(Computable::one().negate());
        let value = direct.add(numerator.multiply(denominator.inverse()));
        assert_eq!(value.structural_facts().sign, None);
        value
    };
    let floor = Computable::DEFAULT_ATAN2_FLOOR;
    let half_pi =
        Computable::pi().multiply(Computable::rational(Rational::fraction(1, 2).unwrap()));
    for (y, x, expected) in [
        (Computable::zero(), algebraic_zero(), Computable::zero()),
        (Computable::one(), algebraic_zero(), half_pi.clone()),
        (
            Computable::one().negate(),
            algebraic_zero(),
            half_pi.clone().negate(),
        ),
        (
            Computable::one().negate(),
            Computable::zero(),
            half_pi.negate(),
        ),
        (
            algebraic_zero(),
            Computable::one().negate(),
            Computable::pi(),
        ),
    ] {
        let angle = y.atan2(x, floor).unwrap();
        assert_eq!(
            angle.add(expected.negate()).sign_until(floor),
            Some(hyperreal::RealSign::Zero)
        );
    }
}
