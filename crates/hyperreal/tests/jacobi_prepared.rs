//! Check joint evaluation of sn, cn, dn and Jacobi epsilon. Compare separate
//! calls, exact shared identities and endpoint forms, then exercise parameter
//! admission and cancellation during refinement.

use hyperreal::{Rational, Real};
/// Shared twenty-two scalar recipes for combined-output equivalence and relation checks.
#[path = "support/representations.rs"]
mod representations;

/// Compare four combined outputs with separate calls across 22 scalar recipes and three parameters.
/// Require exact zero residuals and, with serde enabled, identical JSON definitions.
/// This proves the tested value/representation agreement, not identical cancellation
/// attachments, allocation counts or performance.
#[test]
fn combined_outputs_preserve_separate_values_and_serialized_definitions() {
    for case in representations::optimized_certificate_representatives() {
        assert_eq!(
            case.value.detailed_facts().symbolic.kind,
            case.public_kind,
            "{}",
            case.certificate
        );
        for text in ["0.5", "-3", "0"] {
            let parameter: Real = text.parse().unwrap();
            let argument = case.value.clone();
            let (s, c, d, e) = argument.clone().jacobi_sncndn_epsilon(&parameter).unwrap();
            let (ss, cc, dd) = argument.clone().jacobi_sncndn(&parameter).unwrap();
            let ee = argument.jacobi_epsilon(&parameter).unwrap();
            for (actual, expected) in [s, c, d, e].into_iter().zip([ss, cc, dd, ee]) {
                #[cfg(feature = "serde")]
                assert_eq!(
                    actual.to_json(),
                    expected.to_json(),
                    "{} / {text}",
                    case.certificate
                );
                assert_eq!(
                    (actual - expected).exact_rational_normal_form(),
                    Some(Rational::zero())
                );
            }
        }
    }
}

/// Unwrap a valid fixture's combined result into sn/cn/dn/epsilon order.
/// Admission or construction failure panics rather than substituting partial outputs.
fn outputs(argument: Real, parameter: &Real) -> [Real; 4] {
    let (s, c, d, e) = argument.jacobi_sncndn_epsilon(parameter).unwrap();
    [s, c, d, e]
}

/// Require shared square identities, positive dn and epsilon-to-inverse-E-to-F recovery for 44 cases.
/// Each of 22 scalar recipes supplies two signed symbolic parameters; exact rational
/// normal forms check the retained equations without numerical tolerance.
#[test]
fn shared_outputs_keep_exact_relations_with_symbolic_parameters() {
    for case in representations::optimized_certificate_representatives() {
        assert_eq!(case.value.detailed_facts().symbolic.kind, case.public_kind);
        let small = (&case.value / (Real::from(4) * (&case.value + Real::one()))).unwrap();
        for m in [small.clone(), -small] {
            let [s, c, d, e] = outputs(case.value.clone(), &m);
            assert_eq!(
                (&s * &s + &c * &c).exact_rational_normal_form(),
                Some(Rational::one())
            );
            assert_eq!(
                (&d * &d + &m * (&s * &s)).exact_rational_normal_form(),
                Some(Rational::one())
            );
            let recovered = e.inverse_elliptic_e(&m).unwrap().elliptic_f(&m).unwrap();
            assert_eq!(
                (recovered - &case.value).exact_rational_normal_form(),
                Some(Rational::zero())
            );
            assert_eq!(
                d.certified_sign_until(0).sign(),
                Some(hyperreal::RealSign::Positive)
            );
        }
    }
}

/// Check eight signed/huge quarter multiples at three parameters against separate calls and n*E_complete.
/// All four residuals must reduce exactly to zero, with JSON agreement under serde.
/// The epsilon relation is checked independently of pairwise wrapper agreement.
#[test]
fn zero_and_quarter_points_preserve_existing_endpoint_forms() {
    for m in ["0.5".parse().unwrap(), Real::from(-3), Real::zero()] {
        let k = Real::elliptic_k(&m).unwrap();
        let complete = Real::elliptic_e_complete(&m).unwrap();
        for n in [
            "0",
            "-3",
            "-2",
            "-1",
            "1",
            "2",
            "3",
            "1000000000000000000000000000001",
        ] {
            let n: Real = n.parse().unwrap();
            let argument = &n * &k;
            let actual = outputs(argument.clone(), &m);
            let (s, c, d) = argument.clone().jacobi_sncndn(&m).unwrap();
            let expected = [s, c, d, argument.jacobi_epsilon(&m).unwrap()];
            for (a, b) in actual.iter().zip(&expected) {
                #[cfg(feature = "serde")]
                assert_eq!(a.to_json(), b.to_json());
                assert_eq!((a - b).exact_rational_normal_form(), Some(Rational::zero()));
            }
            assert_eq!(
                (&actual[3] - &n * &complete).exact_rational_normal_form(),
                Some(Rational::zero())
            );
        }
    }
}

/// Check invalid/unproved parameter failures before zero shortcuts and four opaque-zero outputs.
/// Require NotANumber for m=1,2, Exhausted for an unresolved boundary parameter,
/// and residual enclosures within 2^-128 at m=1/2 for an unrecognized zero input.
#[test]
fn shared_validation_precedes_zero_and_retains_unknown_domain_failures() {
    for parameter in [Real::one(), Real::from(2)] {
        assert_eq!(
            Real::zero().jacobi_sncndn_epsilon(&parameter),
            Err(hyperreal::Problem::NotANumber)
        );
    }
    let zero = Real::e().sin().powi(2.into()).unwrap() + Real::e().cos().powi(2.into()).unwrap()
        - Real::one();
    assert_eq!(
        Real::zero().jacobi_sncndn_epsilon(&(Real::one() - &zero)),
        Err(hyperreal::Problem::Exhausted)
    );
    let values = outputs(zero, &"0.5".parse().unwrap());
    let bound = Rational::fraction(1, 2).unwrap().powi(128.into()).unwrap();
    for (value, expected) in
        values
            .into_iter()
            .zip([Real::zero(), Real::one(), Real::one(), Real::zero()])
    {
        let [lo, hi] = (value - expected)
            .certified_rational_interval(-144)
            .unwrap();
        assert!(lo >= -bound.clone() && hi <= bound);
    }
}

/// Check mixed-precision overlap and an inherited input flag for all four ordinary shared outputs.
/// At sin(e)|-3, asserting the input flag rejects -512 requests; clearing it permits
/// four concurrent readers and later -128 requests. This does not cover exact
/// endpoint carrier recovery, require nested enclosures or measure stop latency.
#[test]
fn shared_amplitude_preserves_precision_order_cancellation_and_concurrency() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let signal = Arc::new(AtomicBool::new(false));
    let mut argument = Real::e().sin();
    argument.abort(signal.clone());
    let values = outputs(argument, &Real::from(-3));
    for value in &values {
        let mut previous: Option<[Rational; 2]> = None;
        for bits in [32, 256, 64, 128] {
            let current = value.certified_rational_interval(-bits).unwrap();
            if let Some(old) = previous {
                assert!(old[0] <= current[1] && current[0] <= old[1]);
            }
            previous = Some(current);
        }
    }
    signal.store(true, Ordering::Relaxed);
    for value in &values {
        assert!(value.certified_rational_interval(-512).is_none());
    }
    signal.store(false, Ordering::Relaxed);
    std::thread::scope(|scope| {
        for value in &values {
            scope.spawn(move || assert!(value.certified_rational_interval(-512).is_some()));
        }
    });
    for value in &values {
        assert!(value.certified_rational_interval(-128).is_some());
    }
}

/// For m=3/4 and u=K, separate epsilon used to lose the flag at π/2
/// recovery. Both evaluations must stop and retry with the exact E(m).
#[test]
fn separate_and_shared_epsilon_keep_the_stop_flag() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let m: Real = representations::fraction(3, 4);
    let mut u = Real::elliptic_k(&m).unwrap();
    let stop = Arc::new(AtomicBool::new(false));
    u.abort(stop.clone());
    let expected = Real::elliptic_e_complete(&m).unwrap();
    let [_, _, _, shared] = outputs(u.clone(), &m);
    let separate = u.jacobi_epsilon(&m).unwrap();
    for bits in [64, 160] {
        stop.store(true, Ordering::Relaxed);
        assert!(shared.certified_rational_interval(-bits).is_none());
        assert!(separate.certified_rational_interval(-bits).is_none());
        stop.store(false, Ordering::Relaxed);
        for value in [&shared, &separate] {
            assert_eq!(
                (value - &expected).exact_rational_normal_form(),
                Some(Rational::zero())
            );
            let [lo, hi] = value.certified_rational_interval(-bits).unwrap();
            assert!(lo > Rational::one() && hi < Rational::from(2));
        }
    }
}

/// The argument flag takes precedence over the parameter flag. Exercise
/// both APIs at zero, at K where dn=√2 for m=-1, and in the circular case.
/// Exact rational results keep the flag for subsequent computations.
#[test]
fn jacobi_endpoints_keep_the_stop_flag() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    for m in [Real::from(-1), Real::zero()] {
        for input in [Real::zero(), Real::elliptic_k(&m).unwrap()] {
            for attach_input in [true, false] {
                let mut u = input.clone();
                let mut parameter = m.clone();
                let argument_stop = Arc::new(AtomicBool::new(false));
                let parameter_stop = Arc::new(AtomicBool::new(false));
                parameter.abort(parameter_stop.clone());
                if attach_input {
                    u.abort(argument_stop.clone());
                }
                let stop = if attach_input {
                    &argument_stop
                } else {
                    &parameter_stop
                };
                let shared = outputs(u.clone(), &parameter);
                let (sn, cn, dn) = u.clone().jacobi_sncndn(&parameter).unwrap();
                let separate = [sn, cn, dn, u.jacobi_epsilon(&parameter).unwrap()];
                for (a, b) in shared.into_iter().zip(separate) {
                    #[cfg(feature = "serde")]
                    assert_eq!(a.to_json(), b.to_json());
                    for value in [a, b] {
                        assert!(value.abort_signal().is_some_and(|s| Arc::ptr_eq(s, stop)));
                        stop.store(true, Ordering::Relaxed);
                        assert_eq!(
                            value.certified_rational_interval(-96).is_some(),
                            value.exact_rational().is_some()
                        );
                        stop.store(false, Ordering::Relaxed);
                        assert!(value.certified_rational_interval(-96).is_some());
                    }
                }
            }
        }
    }
}

/// At K(-1), retain one parameter logarithm for shared evaluation and
/// three for separate evaluation. Both use the exact trigonometric paths.
#[cfg(feature = "dispatch-trace")]
#[test]
fn shared_quarter_signal_preserves_dispatch() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    let m = Real::from(-1);
    let mut k = Real::elliptic_k(&m).unwrap();
    k.abort(std::sync::Arc::new(std::sync::atomic::AtomicBool::new(
        false,
    )));
    for shared in [true, false] {
        reset();
        with_recording(|| {
            if shared {
                outputs(k.clone(), &m);
            } else {
                k.clone().jacobi_sncndn(&m).unwrap();
                k.clone().jacobi_epsilon(&m).unwrap();
            }
        });
        let trace = take_trace();
        assert_eq!(
            trace.path_count("real", "ln", "rational-shared-log"),
            if shared { 1 } else { 3 }
        );
        for (operation, path) in [
            ("sin", "pi-rational-special-form"),
            ("cos", "pi-rational-exact-table"),
            ("sqrt", "rational-sqrt-special-form"),
        ] {
            assert_eq!(trace.path_count("real", operation, path), 1);
        }
        assert_eq!(trace.operation_count("computable", "inverse_legendre"), 0);
    }
}
