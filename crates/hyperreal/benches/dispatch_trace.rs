//! Sample Hyperreal dispatch paths for a fixed scalar workload catalogue.
//!
//! This standalone runner requires `dispatch-trace`; it performs no Criterion
//! measurement and does not update `benchmarks.md`. Non-option command-line
//! arguments are case-sensitive row-name substrings combined with OR. No filters
//! means all rows, including when only flags such as `--test` are supplied.
//!
//! A matched closure runs once with current-thread recording enabled, after
//! clearing counters. Arithmetic caches survive resets, earlier rows and prepared
//! inputs. Filtering can therefore change later traces. Some preparation executes
//! even for excluded rows. Samples without dispatch labels are omitted, including
//! rational-counter-only samples; retained rows are sorted by name for reporting.
//!
//! Results and counts are diagnostic, not asserted mathematical expectations or
//! coverage certificates. Many calls unwrap errors; approximation and sign floors
//! are not total-work limits, and no cancellation/timeout policy is installed.
//! Only benchmark mode publishes a nonempty report in the current directory.
//! Set `HYPERREAL_SKIP_BENCHMARK_REPORTS` to sample without replacing it.
use std::collections::BTreeMap;
use std::env;
use std::hint::black_box;
use std::ops::Neg;
use std::path::Path;

use hyperreal::{Computable, Rational, Real};
use num::{BigInt, BigUint};

/// Run a matching sample once and retain its nonempty current-thread dispatch snapshot.
///
/// An empty filter list accepts all names; otherwise any case-sensitive substring
/// match suffices. A rejected sample is never invoked and existing counters are
/// untouched. For an accepted row, reset both dispatch/rational counters, record
/// the closure, then take and clear the snapshot. Reset does not clear value caches.
/// Worker-thread activity is not merged into the calling thread's trace.
///
/// A sample with no dispatch labels is discarded even if rational counters changed.
/// An accepted nonempty snapshot replaces an existing row of the same name; an
/// empty snapshot leaves an earlier entry intact. Panics propagate without inserting
/// a row; the recording guard restores its prior state, but taking the trace is
/// then skipped. Progress goes to stderr; reported path count is the number of
/// label tuples, not the sum of their event counts.
fn trace_row(
    rows: &mut BTreeMap<String, hyperreal::dispatch_trace::TraceSnapshot>,
    filters: &[String],
    name: impl Into<String>,
    sample: impl FnOnce(),
) {
    let name = name.into();
    if !filters.is_empty() && !filters.iter().any(|filter| name.contains(filter)) {
        return;
    }

    eprintln!("trace start: {name}");
    hyperreal::dispatch_trace::reset();
    hyperreal::dispatch_trace::with_recording(|| {
        sample();
    });
    let trace = hyperreal::dispatch_trace::take_trace();
    if !trace.dispatch.is_empty() {
        eprintln!("trace done:  {name} ({} paths)", trace.dispatch.len());
        rows.insert(name, trace);
    } else {
        eprintln!("trace done:  {name} (0 paths)");
    }
}

/// Import a finite binary64 fixture exactly, panicking on NaN or infinity.
///
/// The represented value is the binary number, not the ideal decimal spelling;
/// for example `0.1_f64` is not the rational one-tenth.
fn real_from_f64(value: f64) -> Real {
    Real::try_from(value).expect("finite f64 imports exactly")
}

/// Construct an exact signed word-sized fixture ratio; a zero denominator panics.
fn rational(numerator: i64, denominator: u64) -> Rational {
    Rational::fraction(numerator, denominator).unwrap()
}

/// Construct `whole - numerator/denominator` for negative wholes, otherwise their sum.
///
/// The fractional numerator must fit `i64` and the denominator must be nonzero,
/// or construction panics. Zero selects the nonnegative branch; all arithmetic
/// preserves the rational value without a floating conversion.
fn mixed_rational(whole: i64, numerator: u64, denominator: u64) -> Rational {
    let fraction = Rational::fraction(
        i64::try_from(numerator).expect("small numerator fits i64"),
        denominator,
    )
    .unwrap();
    if whole < 0 {
        Rational::new(whole) - fraction
    } else {
        Rational::new(whole) + fraction
    }
}

/// Construct an exact arbitrary-size ratio, panicking on a zero denominator.
///
/// Integer allocation and normalization have no local work or memory cap.
fn rational_big(numerator: BigInt, denominator: BigUint) -> Rational {
    Rational::from_bigint_fraction(numerator, denominator).unwrap()
}

/// Retain an exact rational fixture as a computable source for native dispatch sampling.
fn computable(rational: Rational) -> Computable {
    Computable::rational(rational)
}

/// Return exact `10^-12` for stable-function and small-argument samples.
fn tiny() -> Rational {
    Rational::fraction(1, 1_000_000_000_000_u64).unwrap()
}

/// Return exact `1 - 10^-6` for endpoint-neighbor and cancellation samples.
fn near_one() -> Rational {
    Rational::fraction(999_999, 1_000_000).unwrap()
}

/// Return exact `1 + 10^-12` for acosh near its real-domain boundary.
fn one_plus_tiny() -> Rational {
    Rational::one() + tiny()
}

/// Construct exact `2^512*pi + 7/5` for symbolic argument-reduction traces.
fn huge_pi_plus_offset() -> Computable {
    Computable::pi()
        .multiply(computable(Rational::from_bigint(BigInt::from(1_u8) << 512)))
        .add(computable(rational(7, 5)))
}

/// Construct exact `pi/2 - 2^-40` for a tangent argument just below a pole.
fn near_half_pi() -> Computable {
    let offset = rational_big(BigInt::from(1_u8), BigUint::from(1_u8) << 40);
    Computable::pi()
        .multiply(computable(rational(1, 2)))
        .add(computable(offset).negate())
}

/// Build exact `pi * (7/8)^depth` by repeated native multiplications.
///
/// The source recipe may normalize during construction, so `depth` counts loop
/// iterations rather than guaranteeing that many retained graph nodes. No explicit
/// approximation is requested; work and coefficient growth are not locally capped.
fn deep_scaled_product_chain(depth: usize) -> Computable {
    let scale = computable(Rational::fraction(7, 8).unwrap());
    let mut value = Computable::pi();
    for _ in 0..depth {
        value = value.multiply(scale.clone());
    }
    value
}

/// Build exact `(pi + 1/1024) * (7/8)^depth` after warming the unscaled source.
///
/// The preliminary `approx(-16)` is unconditional, including at depth zero, and
/// its integer is discarded without validation. If the helper runs in a recording
/// scope, that warmup is included in its trace. Subsequent multiplication can
/// normalize structure; there is no whole-construction resource bound.
fn perturbed_scaled_product_chain(depth: usize) -> Computable {
    let scale = computable(Rational::fraction(7, 8).unwrap());
    let epsilon = computable(Rational::fraction(1, 1024).unwrap());
    let mut value = Computable::pi().add(epsilon);
    value.approx(-16);
    for _ in 0..depth {
        value = value.multiply(scale.clone());
    }
    value
}

/// Build exact `pi * 2^-depth` through repeated multiplications by one-half.
///
/// Native simplification may compact the result, so depth is a construction count,
/// not a graph-size promise. The helper itself requests no approximation.
fn deep_half_product_chain(depth: usize) -> Computable {
    let half = computable(Rational::fraction(1, 2).unwrap());
    let mut value = Computable::pi();
    for _ in 0..depth {
        value = value.multiply(half.clone());
    }
    value
}

/// Construct `exp(1-pi)` to sample positive-result inference independently of child sign.
///
/// The argument is mathematically negative. Its historical "unknown sign" name
/// is a workload label, not an assertion about current structural facts or caches.
/// The expression is constructed here without an explicit approximation request.
fn exp_unknown_sign_arg_chain() -> Computable {
    Computable::one().add(Computable::pi().negate()).exp()
}

/// Construct exact `pi^2 - (29/21)*e` for the zero-floor sign-query sample.
///
/// The helper supplies the expression, without asserting which sign-deciding path
/// or certificate the consumer will use.
fn mixed_pi_e_filter_expression() -> Computable {
    Computable::pi()
        .square()
        .add(Computable::e().multiply(computable(-Rational::fraction(29, 21).unwrap())))
}

/// Construct exact `pi - 103993/33102` for coarse and refined sign-query samples.
///
/// The nearby rational creates cancellation. The helper does not assert that a
/// particular precision floor is inconclusive; cached facts may change dispatch.
fn near_pi_filter_expression() -> Computable {
    Computable::pi().add(computable(-Rational::fraction(103_993, 33_102).unwrap()))
}

/// Construct `sin(1/3) - 1095149352672539061/3347087722986034159` exactly.
///
/// This near-cancellation fixture samples a bounded sign query. "Unsupported" is
/// a historical label, not a claim that the current implementation must reject
/// or fail to decide this expression.
fn unsupported_sin_difference_expression() -> Computable {
    let one_third = rational(1, 3);
    let near_sine = rational(1_095_149_352_672_539_061_i64, 3_347_087_722_986_034_159_u64);
    computable(one_third).sin().add(computable(-near_sine))
}

/// Request the real degree-th root of an exact rational for algebraic fixtures.
///
/// A zero denominator or any `root_n` error panics through unwrap. The admitted
/// root domain and branch follow `Real::root_n`; this helper imposes no additional
/// work budget and does not replace the root by a floating approximation.
fn algebraic_root(numerator: i64, denominator: u64, degree: u32) -> Real {
    Real::new(rational(numerator, denominator))
        .root_n(degree)
        .unwrap()
}

/// Construct the first Ramanujan zero-identity fixture using real roots.
///
/// The exact expression is `3*sqrt(cbrt(5)-cbrt(4)) -
/// (cbrt(2)+cbrt(20)-cbrt(25))`. Its consumer samples sign refinement at -2048
/// without asserting zero. Root errors panic; constructing a named identity does
/// not itself establish that the implementation has proved the cancellation.
fn ramanujan_one_identity() -> Real {
    Real::from(3_i32)
        * (algebraic_root(5, 1, 3) - algebraic_root(4, 1, 3))
            .sqrt()
            .unwrap()
        - (algebraic_root(2, 1, 3) + algebraic_root(20, 1, 3) - algebraic_root(25, 1, 3))
}

/// Construct the second Ramanujan zero-identity fixture using real cube roots.
///
/// The exact expression is `cbrt(cbrt(2)-1) -
/// (cbrt(1/9)-cbrt(2/9)+cbrt(4/9))`. The later sign query's result is unchecked;
/// any root-construction error panics.
fn ramanujan_two_identity() -> Real {
    (algebraic_root(2, 1, 3) - Real::one()).root_n(3).unwrap()
        - (algebraic_root(1, 9, 3) - algebraic_root(2, 9, 3) + algebraic_root(4, 9, 3))
}

/// Construct the Many Digits C10 zero-identity fixture with selected real roots.
///
/// Writing `r = 2^(1/5)`, the expression is
/// `cbrt(7+r-5*r^3) + r^2 - r - 1`. It exercises nested algebraic cancellation,
/// without asserting the eventual sign outcome. Root-construction errors panic.
fn many_digits_c10_identity() -> Real {
    let fifth_root_two = algebraic_root(2, 1, 5);
    (Real::from(7_i32) + fifth_root_two.clone() - Real::from(5_i32) * algebraic_root(8, 1, 5))
        .root_n(3)
        .unwrap()
        + algebraic_root(4, 1, 5)
        - fifth_root_two
        - Real::one()
}

/// Construct exact `2^(1/8) - 1199025932245/2^40` for close algebraic sign sampling.
///
/// The subtraction retains the selected real root and exact dyadic; it is not a
/// rounded replacement of the root. The later -64 sign query is not asserted.
fn eighth_root_near_dyadic() -> Real {
    algebraic_root(2, 1, 8) - Real::new(rational(1_199_025_932_245_i64, 1_u64 << 40))
}

/// Record operation construction and one approximation of a prepared source if selected.
///
/// The input and any clone were constructed before this call; only `op(input)`
/// and `approx(precision)` run inside the recorded closure. Shared source caches
/// can retain earlier work. The returned scaled integer is discarded without an
/// oracle or cancellation-status check. Precision is an absolute binary scale,
/// not a relative-accuracy promise or a bound on total computation.
fn trace_computable_approx(
    rows: &mut BTreeMap<String, hyperreal::dispatch_trace::TraceSnapshot>,
    filters: &[String],
    name: impl Into<String>,
    input: Computable,
    precision: i32,
    op: impl FnOnce(Computable) -> Computable,
) {
    trace_row(rows, filters, name, || {
        black_box(op(input).approx(precision));
    });
}

/// Visit the fixed catalogue in source order and collect selected nonempty snapshots.
///
/// The catalogue exercises exact and binary64-imported `Real` construction,
/// arithmetic, symbolic roots, stable/geometry/scientific helpers, dot products,
/// computable sign/comparison queries, historical offenders and transcendental
/// approximations. The final trig and inverse-trig groups request precision -96;
/// the inverse-hyperbolic group requests -128. Historical names do not assert
/// particular outcomes, fallback paths or current algorithmic limitations.
///
/// Most per-row preparation occurs inside its closure, but cached sign fixtures
/// and the final adversarial inputs are prepared unconditionally outside filtering
/// and recording. A filter that matches no rows still performs this setup.
/// The exp-cached-probe row instead includes both initial evaluation and reuse
/// inside one recording scope. Prior samples and shared constants can warm caches;
/// subset and full-run counts need not match. Returned map order is lexical,
/// independent of execution order. Samples with empty dispatch are absent.
///
/// Fallible calls often unwrap; sign, comparison and approximation results are
/// black-boxed without exact expectations or count assertions. This runner supplies
/// neither a completion guarantee nor a numerical correctness oracle.
fn collect_rows(filters: &[String]) -> BTreeMap<String, hyperreal::dispatch_trace::TraceSnapshot> {
    let mut rows = BTreeMap::new();

    trace_row(&mut rows, filters, "real/constants", || {
        black_box(Real::zero());
        black_box(Real::one());
        black_box(Real::pi());
        black_box(Real::tau());
        black_box(Real::e());
    });
    trace_row(&mut rows, filters, "real/arithmetic/exact", || {
        let lhs = Real::from(3);
        let rhs = Real::from(7);
        black_box(&lhs + &rhs);
        black_box(&lhs - &rhs);
        black_box(&lhs * &rhs);
        black_box((&lhs / &rhs).unwrap());
    });
    trace_row(
        &mut rows,
        filters,
        "real/pow/small_integer_exponent",
        || {
            let base = Real::new(rational(7, 5));
            let exponent = Real::from(17);
            black_box(base.pow(exponent).unwrap());
        },
    );
    trace_row(&mut rows, filters, "real/powi_i64/exact_17", || {
        let base = Real::new(rational(7, 5));
        black_box(base.powi_i64(17).unwrap());
    });
    trace_row(&mut rows, filters, "real/pow/symbolic_negative_one", || {
        black_box(Real::pi().powi(BigInt::from(-1_i8)).unwrap());
        black_box(Real::e().powi(BigInt::from(-1_i8)).unwrap());
    });
    trace_row(
        &mut rows,
        filters,
        "real/div/div_const_product_sqrt",
        || {
            let lhs = Real::pi() * Real::e() * Real::new(Rational::new(2)).sqrt().unwrap();
            let rhs = Real::e() * Real::new(Rational::new(3)).sqrt().unwrap();
            black_box((&lhs / &rhs).unwrap());
        },
    );
    trace_row(
        &mut rows,
        filters,
        "real/div/const_product_sqrt_over_e",
        || {
            let lhs = Real::pi() * Real::e() * Real::new(Rational::new(2)).sqrt().unwrap();
            black_box((&lhs / &Real::e()).unwrap());
        },
    );
    trace_row(
        &mut rows,
        filters,
        "real/div/sqrt_two_over_sqrt_three",
        || {
            let lhs = Real::new(Rational::new(2)).sqrt().unwrap();
            let rhs = Real::new(Rational::new(3)).sqrt().unwrap();
            black_box((&lhs / &rhs).unwrap());
        },
    );
    trace_row(&mut rows, filters, "real/div/div_const_products", || {
        black_box((&Real::e() / &Real::pi()).unwrap());
        black_box((&Real::pi() / &Real::e()).unwrap());
    });
    trace_row(
        &mut rows,
        filters,
        "real/div/rational_over_symbolic",
        || {
            black_box((&Real::one() / &Real::pi()).unwrap());
            black_box((&Real::new(Rational::new(2)) / &Real::e()).unwrap());
        },
    );
    trace_row(&mut rows, filters, "real/inverse/inverse_generic", || {
        let value = Real::new(Rational::fraction(7, 13).unwrap());
        black_box(value.inverse().unwrap());
        let irrational = Real::new(Rational::fraction(2, 1).unwrap()).sqrt().unwrap();
        black_box(irrational.clone().inverse().unwrap());
        black_box(irrational.inverse_ref().unwrap());
    });
    trace_row(&mut rows, filters, "real/trig/general", || {
        let x = real_from_f64(1.23456789);
        black_box(x.clone().sin());
        black_box(x.clone().cos());
        black_box(x.clone().tan().unwrap());
    });
    trace_row(&mut rows, filters, "real/trig/large", || {
        let x = real_from_f64(1.0e30);
        black_box(x.clone().sin());
        black_box(x.clone().cos());
    });
    trace_row(&mut rows, filters, "real/trig/large-exact-rational", || {
        let million = Real::from(1_000_000_i32);
        let e30 = Real::new(Rational::new(10).powi(BigInt::from(30)).unwrap());
        black_box(million.clone().sin());
        black_box(million.clone().cos());
        black_box(million.tan().unwrap());
        black_box(e30.clone().sin());
        black_box(e30.clone().cos());
        black_box(e30.tan().unwrap());
    });
    trace_row(&mut rows, filters, "real/inverse_trig", || {
        let tiny = real_from_f64(1.0e-12);
        let near_one = real_from_f64(0.999999);
        black_box(tiny.clone().asin().unwrap());
        black_box(tiny.clone().acos().unwrap());
        black_box(tiny.clone().atanh().unwrap());
        black_box(near_one.clone().asin().unwrap());
        black_box(near_one.clone().acos().unwrap());
    });
    trace_row(&mut rows, filters, "real/inverse_trig/exact", || {
        let half = Real::new(Rational::fraction(1, 2).unwrap());
        let sqrt_half = Real::new(Rational::new(2)).sqrt().unwrap()
            * Real::new(Rational::fraction(1, 2).unwrap());
        black_box(half.clone().asin().unwrap());
        black_box(half.acos().unwrap());
        black_box(sqrt_half.clone().asin().unwrap());
        black_box(sqrt_half.acos().unwrap());
    });
    trace_row(&mut rows, filters, "real/inverse_trig/mid-domain", || {
        let mid = real_from_f64(0.7);
        black_box(mid.clone().asin().unwrap());
        black_box(mid.clone().acos().unwrap());
        black_box(mid.clone().atan().unwrap());
        black_box(mid.atanh().unwrap());
    });
    trace_row(&mut rows, filters, "real/hyperbolic_log_exp", || {
        let x = real_from_f64(1.25);
        black_box(x.clone().exp().unwrap());
        black_box(x.clone().ln().unwrap());
        black_box(x.clone().asinh().unwrap());
        black_box(x.clone().acosh().unwrap());
    });
    trace_row(&mut rows, filters, "real/forward_hyperbolic/small", || {
        let half = Real::new(Rational::fraction(1, 2).unwrap());
        black_box(half.clone().sinh().unwrap());
        black_box(half.clone().cosh().unwrap());
        black_box(half.tanh().unwrap());
    });
    trace_row(&mut rows, filters, "real/forward_hyperbolic/large", || {
        let twenty = Real::from(20_i32);
        let minus_twenty = Real::from(-20_i32);
        for value in [twenty, minus_twenty] {
            black_box(value.clone().sinh().unwrap().to_f64_lossy());
            black_box(value.clone().cosh().unwrap().to_f64_lossy());
            black_box(value.tanh().unwrap().to_f64_lossy());
        }
    });
    trace_row(&mut rows, filters, "real/log/scaled_e", || {
        let scaled_e = Real::from(2) * Real::e();
        black_box(scaled_e.ln().unwrap());
    });
    trace_row(
        &mut rows,
        filters,
        "real/inverse_hyperbolic/exact_rational",
        || {
            let half = Real::new(Rational::fraction(1, 2).unwrap());
            let near_one = Real::new(Rational::fraction(9, 10).unwrap());
            black_box(half.clone().asinh().unwrap());
            black_box((-half.clone()).asinh().unwrap());
            black_box(Real::new(Rational::new(1_000_000)).asinh().unwrap());
            black_box(half.clone().atanh().unwrap());
            black_box((-half).atanh().unwrap());
            black_box(near_one.atanh().unwrap());
        },
    );
    trace_row(&mut rows, filters, "real/inverse_hyperbolic/sqrt", || {
        let sqrt_half = Real::new(Rational::new(2)).sqrt().unwrap()
            * Real::new(Rational::fraction(1, 2).unwrap());
        let sqrt_two = Real::new(Rational::new(2)).sqrt().unwrap();
        black_box(sqrt_two.acosh().unwrap());
        black_box(sqrt_half.atanh().unwrap());
    });
    trace_row(&mut rows, filters, "real/sqrt_scaled_rational", || {
        black_box(Real::new(Rational::new(18)).sqrt().unwrap());
    });
    trace_row(
        &mut rows,
        filters,
        "real/sqrt_oversized_rational_fallback",
        || {
            let radicand =
                Rational::from_bigint((BigInt::from(1_u8) << 5_001_usize) + BigInt::from(3_u8));
            black_box(Real::new(radicand).sqrt().unwrap());
        },
    );
    trace_row(&mut rows, filters, "real/sqrt_scaled_exp", || {
        let value = Real::new(Rational::new(18)) * Real::new(Rational::new(2)).exp().unwrap();
        black_box(value.sqrt().unwrap());
    });
    trace_row(&mut rows, filters, "real/root_n/direct_degree5", || {
        black_box(algebraic_root(17, 1, 5));
    });
    trace_row(&mut rows, filters, "real/root_n/direct_degree9", || {
        black_box(algebraic_root(17, 1, 9));
    });
    trace_row(&mut rows, filters, "real/root_n/fallback_degree10", || {
        black_box(algebraic_root(17, 1, 10));
    });
    trace_row(
        &mut rows,
        filters,
        "real/pow_rational/direct_degree5",
        || {
            black_box(Real::from(17_i32).pow_rational(rational(2, 5)).unwrap());
        },
    );
    trace_row(&mut rows, filters, "real/structural_queries", || {
        let pi_minus_three = Real::pi() - Real::from(3);
        black_box(pi_minus_three.zero_status());
        black_box(pi_minus_three.structural_facts());
    });
    trace_row(&mut rows, filters, "real/stable_scalar_substrate", || {
        let tiny = Real::new(tiny());
        let near_one = Real::new(near_one());
        black_box(tiny.clone().ln_1p().unwrap());
        black_box(tiny.clone().ln_1m().unwrap());
        black_box(tiny.clone().expm1());
        black_box(Real::from(64_i32).softplus().unwrap());
        black_box(Real::from(-64_i32).softplus().unwrap());
        black_box(Real::logaddexp(&Real::from(64_i32), &tiny).unwrap());
        black_box(Real::logsubexp(&Real::one(), &near_one).unwrap());
        black_box(Real::from(64_i32).sigmoid().unwrap());
        black_box(near_one.logit().unwrap());
        black_box(tiny.clone().sqrt1pm1().unwrap());
        black_box(tiny.sqrt1m1().unwrap());
        black_box(Real::from(-27_i32).cbrt().unwrap());
        black_box(Real::from(81_i32).root_n(4).unwrap());
        black_box(
            Real::from(-8_i32)
                .pow_rational(Rational::fraction(1, 3).unwrap())
                .unwrap(),
        );
        black_box(Real::new(rational(7, 3)).floor_certified().unwrap());
        black_box(
            Real::new(rational(-17, 5))
                .rem_euclid_certified(&Real::from(3_i32))
                .unwrap(),
        );
    });
    trace_row(
        &mut rows,
        filters,
        "real/geometry_polynomial_substrate",
        || {
            let tiny = Real::new(tiny());
            let half = Real::new(rational(1, 2));
            black_box(Real::new(rational(1, 6)).sin_pi());
            black_box(Real::new(rational(1, 4)).cos_pi());
            black_box(Real::new(rational(1, 3)).tan_pi().unwrap());
            black_box(Real::zero().sinc().unwrap());
            black_box(tiny.clone().sinc().unwrap());
            black_box(half.clone().sinc_pi().unwrap());
            black_box(tiny.clone().cosc().unwrap());
            black_box(Real::zero().atan2(-Real::one()).unwrap());
            black_box(Real::one().atan2(-Real::one()).unwrap());
            black_box(Real::hypot2(&Real::from(3_i32), &Real::from(4_i32)).unwrap());
            black_box(
                Real::hypot3(&Real::from(2_i32), &Real::from(3_i32), &Real::from(6_i32)).unwrap(),
            );
            black_box(Real::hypot_minus(&Real::from(1_000_000_i32), &tiny).unwrap());
            black_box(Real::mul_add(&Real::zero(), &Real::pi(), &Real::e()));
            let left = vec![Real::pi(), Real::e(), Real::from(7_i32), Real::from(11_i32)];
            let right = vec![Real::from(2_i32), Real::pi(), Real::e(), Real::from(13_i32)];
            black_box(Real::sum_products(&left, &right).unwrap());
            black_box(Real::diff_of_products(
                &Real::new(rational(10_000_001, 10_000_000)),
                &Real::new(rational(9_999_999, 10_000_000)),
                &Real::one(),
                &Real::one(),
            ));
            let coeffs = vec![
                Real::from(5_i32),
                Real::new(rational(-7, 3)),
                Real::pi(),
                Real::from(11_i32),
                Real::new(rational(13, 17)),
            ];
            let den = vec![
                Real::one(),
                Real::new(rational(1, 5)),
                Real::new(rational(1, 7)),
            ];
            black_box(Real::eval_poly(&coeffs, &half));
            black_box(Real::eval_rational_poly(&coeffs, &den, &half).unwrap());
        },
    );
    trace_row(
        &mut rows,
        filters,
        "real/normal_scientific_substrate",
        || {
            let zero = Real::zero();
            let one = Real::one();
            let half = Real::new(rational(1, 2));
            let two = Real::from(2_i32);
            let three = Real::from(3_i32);
            let tail = Real::from(6_i32);
            let gamma_half = Real::new(rational(1, 2));
            let gamma_three_half = Real::new(rational(3, 2));
            black_box(zero.clone().erfc());
            black_box(tail.clone().erfcx().unwrap());
            black_box(tail.clone().normal_sf().unwrap());
            black_box(tail.clone().pnorm_upper().unwrap());
            black_box((-tail.clone()).log_pnorm().unwrap());
            black_box(tail.clone().log_normal_sf().unwrap());
            black_box(tail.clone().log_dnorm().unwrap());
            black_box(
                Real::normal_interval(
                    &Real::new(rational(1, 10)),
                    &Real::new(rational(100_000_001, 1_000_000_000)),
                )
                .unwrap(),
            );
            black_box(half.clone().erfinv().unwrap());
            black_box(Real::new(rational(1, 1_000_000)).erfcinv().unwrap());
            black_box(Real::new(rational(1, 1_000_000)).qnorm_upper().unwrap());
            black_box(
                tail.clone()
                    .normal_pdf(&Real::from(2_i32), &Real::new(rational(3, 2)))
                    .unwrap(),
            );
            black_box(
                tail.clone()
                    .normal_survival(&Real::from(2_i32), &Real::new(rational(3, 2)))
                    .unwrap(),
            );
            black_box(tail.clone().normal_mills().unwrap());
            black_box(tail.normal_hazard().unwrap());
            black_box(Real::hermite_probabilists(8, &two));
            black_box(two.clone().dnorm_derivative(4).unwrap());
            black_box(Real::standard_normal_moment(12));
            black_box(Real::normal_interval_moment(&zero, &one, 3).unwrap());
            black_box(Real::truncated_normal_mean(&zero, &one).unwrap());
            black_box(Real::from(8_i32).gamma().unwrap());
            black_box(gamma_half.clone().gamma().unwrap());
            black_box(gamma_three_half.clone().lgamma().unwrap());
            black_box(Real::beta(&two, &three).unwrap());
            black_box(Real::ln_beta(&gamma_half, &gamma_three_half).unwrap());
            black_box(Real::regularized_beta(&two, &three, &half).unwrap());
            black_box(Real::regularized_beta_q(&two, &three, &half).unwrap());
            black_box(Real::regularized_gamma_p(&gamma_three_half, &one).unwrap());
            black_box(Real::regularized_gamma_q(&three, &one).unwrap());
            black_box(Real::chi_square_sf(&two, 5).unwrap());
        },
    );
    trace_row(
        &mut rows,
        filters,
        "real/dot_product/dot3_dense_symbolic",
        || {
            let left = [
                Real::pi() * Real::new(Rational::new(3)),
                Real::e() * Real::new(Rational::new(5)),
                Real::pi() * Real::new(Rational::new(7)),
            ];
            let right = [
                Real::e() * Real::new(Rational::new(11)),
                Real::pi() * Real::new(Rational::new(13)),
                Real::e() * Real::new(Rational::new(17)),
            ];
            black_box(Real::dot3_refs(
                [&left[0], &left[1], &left[2]],
                [&right[0], &right[1], &right[2]],
            ));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "real/dot_product/active_dot3_dense_symbolic",
        || {
            let left = [
                Real::pi() * Real::new(Rational::new(3)),
                Real::e() * Real::new(Rational::new(5)),
                Real::pi() * Real::new(Rational::new(7)),
            ];
            let right = [
                Real::e() * Real::new(Rational::new(11)),
                Real::pi() * Real::new(Rational::new(13)),
                Real::e() * Real::new(Rational::new(17)),
            ];
            black_box(Real::active_dot3_refs(
                [&left[0], &left[1], &left[2]],
                [&right[0], &right[1], &right[2]],
            ));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "real/dot_product/dot3_mixed_structural",
        || {
            let left = [Real::one(), Real::zero(), Real::from(2_i32)];
            let right = [
                Real::pi(),
                Real::from(2_i32),
                Real::e() * Real::new(Rational::fraction(3, 5).unwrap()),
            ];
            black_box(Real::dot3_refs(
                [&left[0], &left[1], &left[2]],
                [&right[0], &right[1], &right[2]],
            ));
        },
    );
    trace_row(&mut rows, filters, "real/dot_product/dot3_all_zero", || {
        let left = [Real::zero(), Real::zero(), Real::zero()];
        let right = [Real::pi(), Real::e(), Real::from(2_i32)];
        black_box(Real::dot3_refs(
            [&left[0], &left[1], &left[2]],
            [&right[0], &right[1], &right[2]],
        ));
    });
    trace_row(
        &mut rows,
        filters,
        "real/dot_product/dot4_dense_symbolic",
        || {
            let left = [
                Real::pi() * Real::new(Rational::new(3)),
                Real::e() * Real::new(Rational::new(5)),
                Real::pi() * Real::new(Rational::new(7)),
                Real::new(Rational::new(11)),
            ];
            let right = [
                Real::e() * Real::new(Rational::new(13)),
                Real::pi() * Real::new(Rational::new(17)),
                Real::e() * Real::new(Rational::new(19)),
                Real::new(Rational::new(23)),
            ];
            black_box(Real::dot4_refs(
                [&left[0], &left[1], &left[2], &left[3]],
                [&right[0], &right[1], &right[2], &right[3]],
            ));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "real/dot_product/active_dot4_dense_symbolic",
        || {
            let left = [
                Real::pi() * Real::new(Rational::new(3)),
                Real::e() * Real::new(Rational::new(5)),
                Real::pi() * Real::new(Rational::new(7)),
                Real::new(Rational::new(11)),
            ];
            let right = [
                Real::e() * Real::new(Rational::new(13)),
                Real::pi() * Real::new(Rational::new(17)),
                Real::e() * Real::new(Rational::new(19)),
                Real::new(Rational::new(23)),
            ];
            black_box(Real::active_dot4_refs(
                [&left[0], &left[1], &left[2], &left[3]],
                [&right[0], &right[1], &right[2], &right[3]],
            ));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "real/dot_product/dot4_mixed_structural",
        || {
            let left = [
                Real::one(),
                Real::zero(),
                Real::from(2_i32),
                Real::e() * Real::new(Rational::fraction(3, 5).unwrap()),
            ];
            let right = [Real::pi(), Real::from(2_i32), Real::one(), Real::zero()];
            black_box(Real::dot4_refs(
                [&left[0], &left[1], &left[2], &left[3]],
                [&right[0], &right[1], &right[2], &right[3]],
            ));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/deep_scaled_product_floor_2000",
        || {
            black_box(deep_scaled_product_chain(200).sign_until(-2000));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/perturbed_scaled_product_floor_2000",
        || {
            black_box(perturbed_scaled_product_chain(200).sign_until(-2000));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/pi_minus_one_floor_2000",
        || {
            let value = Computable::pi().add(Computable::one().negate());
            black_box(value.sign_until(-2000));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/pi_minus_one_floor_128",
        || {
            let value = Computable::pi().add(Computable::one().negate());
            black_box(value.sign_until(-128));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/deep_scaled_product_floor_128",
        || {
            black_box(deep_scaled_product_chain(200).sign_until(-128));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/mixed_pi_e_floor_0",
        || {
            black_box(mixed_pi_e_filter_expression().sign_until(0));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/near_pi_floor_64",
        || {
            black_box(near_pi_filter_expression().sign_until(-64));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/near_pi_floor_0_inconclusive",
        || {
            black_box(near_pi_filter_expression().sign_until(0));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/unsupported_sin_floor_64",
        || {
            black_box(unsupported_sin_difference_expression().sign_until(-64));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "real/sign_until/eighth_root_near_dyadic_floor_64",
        || {
            black_box(eighth_root_near_dyadic().refine_sign_until(-64));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "real/sign_until/ramanujan_one_zero_floor_2048",
        || {
            black_box(ramanujan_one_identity().refine_sign_until(-2_048));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "real/sign_until/ramanujan_two_zero_floor_2048",
        || {
            black_box(ramanujan_two_identity().refine_sign_until(-2_048));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "real/sign_until/many_digits_c10_zero_floor_2048",
        || {
            black_box(many_digits_c10_identity().refine_sign_until(-2_048));
        },
    );
    let cached_scaled_product = {
        let value = deep_scaled_product_chain(200);
        let _ = value.sign_until(-2000);
        value
    };
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/deep_scaled_product_cached",
        || {
            black_box(cached_scaled_product.sign_until(-2000));
        },
    );
    let cached_half_product = {
        let value = deep_half_product_chain(200);
        let _ = value.sign_until(-2000);
        value
    };
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/deep_half_product_cached",
        || {
            black_box(cached_half_product.sign_until(-2000));
        },
    );
    let pi_minus_one_cached = {
        let value = Computable::pi().add(Computable::one().negate());
        let _ = value.sign_until(-2000);
        value
    };
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/pi_minus_one_cached",
        || {
            black_box(pi_minus_one_cached.sign_until(-2000));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/exp_unknown_sign_arg_floor_2000",
        || {
            black_box(exp_unknown_sign_arg_chain().sign_until(-2000));
        },
    );
    let exp_unknown_sign_arg_cached = {
        let value = exp_unknown_sign_arg_chain();
        let _ = value.sign_until(-2000);
        value
    };
    trace_row(
        &mut rows,
        filters,
        "computable/sign_until/exp_unknown_sign_arg_cached",
        || {
            black_box(exp_unknown_sign_arg_cached.sign_until(-2000));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/compare/opposite_sign",
        || {
            let minus_pi = Computable::pi().negate();
            let pi = Computable::pi();
            black_box(minus_pi.try_compare_to(&pi));
            black_box(pi.try_compare_to(&minus_pi));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/compare/exact_msd_gap",
        || {
            let base = Computable::pi();
            let huge = base
                .clone()
                .multiply(Computable::rational(Rational::from_bigint(
                    BigInt::from(1_u8) << 200,
                )));
            black_box(huge.try_compare_to(&base));
            black_box(base.try_compare_to(&huge));
            black_box(huge.negate().try_compare_to(&base.negate()));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/compare/exact_rational",
        || {
            let lhs = Computable::rational(rational(3, 7));
            let rhs = Computable::rational(rational(2, 7));
            black_box(rhs.try_compare_to(&lhs));
            black_box(lhs.try_compare_to(&rhs));
            black_box(lhs.try_compare_to(&lhs));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/compare_absolute/exact_rational",
        || {
            let lhs = Computable::rational(rational(3, 7));
            let rhs = Computable::rational(rational(2, 7));
            black_box(rhs.compare_absolute(&lhs, -40));
            black_box(lhs.compare_absolute(&rhs, -40));
            black_box(lhs.compare_absolute(&lhs, -40));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/compare_absolute/exact_rational_same_numerator",
        || {
            let numerator: BigInt = BigInt::from(1_u8) << 130;
            let lhs = Computable::rational(
                Rational::from_bigint_fraction(numerator.clone(), BigUint::from(8_u8)).unwrap(),
            );
            let rhs = Computable::rational(
                Rational::from_bigint_fraction(-numerator, BigUint::from(10_u8)).unwrap(),
            );
            black_box(lhs.compare_absolute(&rhs, -40));
            black_box(rhs.compare_absolute(&lhs, -40));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/compare_absolute/exact_msd_gap",
        || {
            let base = Computable::pi();
            let huge = base
                .clone()
                .multiply(Computable::rational(Rational::from_bigint(
                    BigInt::from(1_u8) << 200,
                )));
            black_box(huge.compare_absolute(&base, -40));
            black_box(base.compare_absolute(&huge, -40));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/compare_absolute/dominant_add",
        || {
            let tiny = Computable::rational(Rational::fraction(1, 1_000_000).unwrap());
            let dominant = Computable::pi().add(tiny.clone());
            black_box(dominant.compare_absolute(&Computable::pi(), -40));
            black_box(Computable::pi().compare_absolute(&dominant, -40));
        },
    );
    trace_row(&mut rows, filters, "computable/constants", || {
        black_box(Computable::pi());
        black_box(Computable::tau());
        black_box(Computable::e());
    });
    trace_row(&mut rows, filters, "computable/trig", || {
        let x = Computable::rational(Rational::try_from(1.23456789_f64).unwrap());
        black_box(x.clone().sin().approx(-96));
        black_box(x.clone().cos().approx(-96));
    });
    trace_row(&mut rows, filters, "computable/trig/large", || {
        let x = Computable::rational(Rational::try_from(1.0e30_f64).unwrap());
        black_box(x.clone().sin().approx(-96));
        black_box(x.clone().cos().approx(-96));
    });
    trace_row(
        &mut rows,
        filters,
        "computable/trig/large-exact-rational",
        || {
            let million = Computable::rational(Rational::new(1_000_000));
            let e30 = Computable::rational(Rational::new(10).powi(BigInt::from(30)).unwrap());
            black_box(million.clone().sin().approx(-96));
            black_box(million.clone().cos().approx(-96));
            black_box(million.tan().approx(-96));
            black_box(e30.clone().sin().approx(-96));
            black_box(e30.clone().cos().approx(-96));
            black_box(e30.tan().approx(-96));
        },
    );
    trace_row(&mut rows, filters, "computable/inverse_trig", || {
        let x = Computable::rational(Rational::try_from(1.0e-12_f64).unwrap());
        black_box(x.clone().asin().approx(-96));
        black_box(x.clone().acos().approx(-96));
        black_box(x.clone().atanh().approx(-96));
    });
    trace_row(
        &mut rows,
        filters,
        "computable/inverse_trig/mid-domain",
        || {
            let x = Computable::rational(Rational::try_from(0.7_f64).unwrap());
            black_box(x.clone().asin().approx(-96));
            black_box(x.clone().acos().approx(-96));
            black_box(x.clone().atan().approx(-96));
            black_box(x.atanh().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/basic_transcendentals",
        || {
            black_box(computable(rational(7, 5)).exp().approx(-128));
            black_box(computable(rational(11, 7)).ln().approx(-128));
            black_box(computable(Rational::new(1024)).ln().approx(-128));
            black_box(
                computable(rational_big(
                    BigInt::from(1_u8),
                    BigUint::from(1_u8) << 1024,
                ))
                .ln()
                .approx(-128),
            );
            black_box(computable(Rational::new(2)).sqrt().approx(-128));
        },
    );
    trace_row(&mut rows, filters, "computable/exp_large_rational", || {
        black_box(computable(Rational::new(128)).exp().approx(-96));
    });
    trace_row(&mut rows, filters, "computable/exp_cached_probe", || {
        let input = computable(rational(7, 5));
        let cached = input.exp();
        let _ = cached.approx(-96);
        black_box(cached.approx(-96));
    });
    trace_row(&mut rows, filters, "computable/ln_smooth_rational", || {
        black_box(computable(rational(45, 14)).ln().approx(-128));
    });
    trace_row(
        &mut rows,
        filters,
        "computable/sqrt_squarefree_rational",
        || {
            black_box(computable(Rational::new(12)).sqrt().approx(-128));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/ln_nonsmooth_rational",
        || {
            black_box(computable(rational(11, 13)).ln().approx(-128));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/ln_square_plus_one_promoted_generated_677_222",
        || {
            let value = computable(rational(677, 222));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/ln_generated_10732_pos_6_6_137",
        || {
            let value = computable(mixed_rational(6, 6, 137));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/ln_generated_14947_pos_3_11_222",
        || {
            let value = computable(mixed_rational(3, 11, 222));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/ln_generated_11497_pos_1_137_564",
        || {
            let value = computable(mixed_rational(1, 137, 564));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/ln_generated_9862_neg_1_221_492",
        || {
            let value = computable(mixed_rational(-1, 221, 492));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/ln_generated_9457_neg_3_23_90",
        || {
            let value = computable(mixed_rational(-3, 23, 90));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/ln_generated_15472_neg_3_13_50",
        || {
            let value = computable(mixed_rational(-3, 13, 50));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/ln_generated_18352_neg_1_133_500",
        || {
            let value = computable(mixed_rational(-1, 133, 500));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/ln_generated_11317_neg_8_21_53",
        || {
            let value = computable(mixed_rational(-8, 21, 53));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/ln_generated_7447_pos_1_53_76",
        || {
            let value = computable(mixed_rational(1, 53, 76));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/ln_generated_7642_neg_1_25_36",
        || {
            let value = computable(mixed_rational(-1, 25, 36));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/ln_generated_14377_neg_1_189_764",
        || {
            let value = computable(mixed_rational(-1, 189, 764));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/ln_generated_16417_pos_41_241",
        || {
            let value = computable(rational(41, 241));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/ln_generated_17797_pos_1_328_503",
        || {
            let value = computable(mixed_rational(1, 328, 503));
            black_box(value.square().add(Computable::one()).ln().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/atan_generated_10704_pos_1_371_412",
        || {
            black_box(computable(mixed_rational(1, 371, 412)).atan().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/atan_generated_11034_pos_1_367_518",
        || {
            black_box(computable(mixed_rational(1, 367, 518)).atan().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/tan_generated_17496_pos_3_190_219",
        || {
            black_box(computable(mixed_rational(3, 190, 219)).tan().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/tan_generated_13446_neg_5_15_187",
        || {
            black_box(computable(mixed_rational(-5, 15, 187)).tan().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/tan_generated_9591_neg_3_125_127",
        || {
            black_box(computable(mixed_rational(-3, 125, 127)).tan().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/tan_generated_16806_pos_5_3_22",
        || {
            black_box(computable(mixed_rational(5, 3, 22)).tan().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/tan_generated_11841_neg_5_2_17",
        || {
            black_box(computable(mixed_rational(-5, 2, 17)).tan().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/tan_generated_14421_pos_5_25_47",
        || {
            black_box(computable(mixed_rational(5, 25, 47)).tan().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/tan_generated_13866_neg_5_1_2",
        || {
            black_box(computable(mixed_rational(-5, 1, 2)).tan().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/tan_generated_15891_neg_5_23_33",
        || {
            black_box(computable(mixed_rational(-5, 23, 33)).tan().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/tan_generated_18666_pos_5_15_17",
        || {
            black_box(computable(mixed_rational(5, 15, 17)).tan().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/tan_generated_9231_neg_7_5_6",
        || {
            black_box(computable(mixed_rational(-7, 5, 6)).tan().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/cos_generated_9365_pos_7_14_139",
        || {
            black_box(computable(mixed_rational(7, 14, 139)).cos().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/cos_generated_16610_pos_7_4_19",
        || {
            black_box(computable(mixed_rational(7, 4, 19)).cos().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/sin_generated_10834_pos_4_34_61",
        || {
            black_box(computable(mixed_rational(4, 34, 61)).sin().approx(-96));
        },
    );
    trace_row(
        &mut rows,
        filters,
        "computable/promoted_library_slow/sin_generated_11359_pos_4_66_139",
        || {
            black_box(computable(mixed_rational(4, 66, 139)).sin().approx(-96));
        },
    );
    let trig_p = -96;
    let tiny_input = computable(tiny());
    let medium_input = computable(rational(7, 5));
    let f64_input = computable(Rational::try_from(1.23456789_f64).unwrap());
    let million_input = computable(Rational::new(1_000_000));
    let e30_input = computable(Rational::from_bigint(BigInt::from(10_u8).pow(30)));
    let huge_pi_input = huge_pi_plus_offset();
    let near_pole_input = near_half_pi();
    let trig_promoted_tan = computable(rational(604, 125));
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/sin_tiny",
        tiny_input.clone(),
        trig_p,
        Computable::sin,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/cos_tiny",
        tiny_input.clone(),
        trig_p,
        Computable::cos,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/tan_tiny",
        tiny_input,
        trig_p,
        Computable::tan,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/sin_medium",
        medium_input.clone(),
        trig_p,
        Computable::sin,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/cos_medium",
        medium_input.clone(),
        trig_p,
        Computable::cos,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/tan_medium",
        medium_input,
        trig_p,
        Computable::tan,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/sin_f64_exact",
        f64_input.clone(),
        trig_p,
        Computable::sin,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/cos_f64_exact",
        f64_input,
        trig_p,
        Computable::cos,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/sin_1e6",
        million_input.clone(),
        trig_p,
        Computable::sin,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/cos_1e6",
        million_input.clone(),
        trig_p,
        Computable::cos,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/tan_1e6",
        million_input,
        trig_p,
        Computable::tan,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/sin_1e30",
        e30_input.clone(),
        trig_p,
        Computable::sin,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/cos_1e30",
        e30_input.clone(),
        trig_p,
        Computable::cos,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/tan_1e30",
        e30_input,
        trig_p,
        Computable::tan,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/sin_huge_pi_plus_offset",
        huge_pi_input.clone(),
        trig_p,
        Computable::sin,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/cos_huge_pi_plus_offset",
        huge_pi_input.clone(),
        trig_p,
        Computable::cos,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/tan_huge_pi_plus_offset",
        huge_pi_input,
        trig_p,
        Computable::tan,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/tan_near_half_pi",
        near_pole_input,
        trig_p,
        Computable::tan,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/trig_adversarial/tan_promoted_generated_604_125",
        trig_promoted_tan,
        trig_p,
        Computable::tan,
    );
    let inverse_zero = computable(Rational::zero());
    let inverse_tiny = computable(tiny());
    let inverse_mid = computable(rational(7, 10));
    let inverse_near_one = computable(near_one());
    let inverse_near_minus_one = computable(near_one().neg());
    let inverse_large = computable(Rational::new(8));
    let inverse_huge = computable(Rational::from_bigint(BigInt::from(10_u8).pow(30)));
    let inverse_generated_positive = computable(rational(783, 412));
    let inverse_generated_negative = computable(rational(-32, 19));
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/asin_zero",
        inverse_zero.clone(),
        trig_p,
        Computable::asin,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/acos_zero",
        inverse_zero.clone(),
        trig_p,
        Computable::acos,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/atan_zero",
        inverse_zero,
        trig_p,
        Computable::atan,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/asin_tiny",
        inverse_tiny.clone(),
        trig_p,
        Computable::asin,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/acos_tiny",
        inverse_tiny.clone(),
        trig_p,
        Computable::acos,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/atan_tiny",
        inverse_tiny,
        trig_p,
        Computable::atan,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/asin_mid",
        inverse_mid.clone(),
        trig_p,
        Computable::asin,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/acos_mid",
        inverse_mid.clone(),
        trig_p,
        Computable::acos,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/atan_mid",
        inverse_mid,
        trig_p,
        Computable::atan,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/asin_near_one",
        inverse_near_one.clone(),
        trig_p,
        Computable::asin,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/acos_near_one",
        inverse_near_one,
        trig_p,
        Computable::acos,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/asin_near_minus_one",
        inverse_near_minus_one.clone(),
        trig_p,
        Computable::asin,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/acos_near_minus_one",
        inverse_near_minus_one,
        trig_p,
        Computable::acos,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/atan_large",
        inverse_large,
        trig_p,
        Computable::atan,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/atan_generated_783_412",
        inverse_generated_positive,
        trig_p,
        Computable::atan,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/atan_generated_minus_32_19",
        inverse_generated_negative,
        trig_p,
        Computable::atan,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_trig_adversarial/atan_huge",
        inverse_huge,
        trig_p,
        Computable::atan,
    );
    let hyper_p = -128;
    let hyper_tiny = computable(tiny());
    let hyper_mid = computable(rational(1, 2));
    let hyper_large = computable(Rational::new(1_000_000));
    let hyper_large_negative = computable(Rational::new(-1_000_000));
    let hyper_one_plus_tiny = computable(one_plus_tiny());
    let hyper_sqrt_two = computable(Rational::new(2)).sqrt();
    let hyper_two = computable(Rational::new(2));
    let hyper_near_one = computable(near_one());
    let hyper_near_minus_one = computable(near_one().neg());
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_hyperbolic_adversarial/asinh_tiny",
        hyper_tiny.clone(),
        hyper_p,
        Computable::asinh,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_hyperbolic_adversarial/asinh_mid",
        hyper_mid.clone(),
        hyper_p,
        Computable::asinh,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_hyperbolic_adversarial/asinh_large",
        hyper_large.clone(),
        hyper_p,
        Computable::asinh,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_hyperbolic_adversarial/asinh_large_negative",
        hyper_large_negative,
        hyper_p,
        Computable::asinh,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_hyperbolic_adversarial/acosh_one_plus_tiny",
        hyper_one_plus_tiny,
        hyper_p,
        Computable::acosh,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_hyperbolic_adversarial/acosh_sqrt_two",
        hyper_sqrt_two,
        hyper_p,
        Computable::acosh,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_hyperbolic_adversarial/acosh_two",
        hyper_two,
        hyper_p,
        Computable::acosh,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_hyperbolic_adversarial/acosh_large",
        hyper_large,
        hyper_p,
        Computable::acosh,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_hyperbolic_adversarial/atanh_tiny",
        hyper_tiny,
        hyper_p,
        Computable::atanh,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_hyperbolic_adversarial/atanh_mid",
        hyper_mid,
        hyper_p,
        Computable::atanh,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_hyperbolic_adversarial/atanh_near_one",
        hyper_near_one,
        hyper_p,
        Computable::atanh,
    );
    trace_computable_approx(
        &mut rows,
        filters,
        "computable/inverse_hyperbolic_adversarial/atanh_near_minus_one",
        hyper_near_minus_one,
        hyper_p,
        Computable::atanh,
    );

    rows
}

/// Stage the selected diagnostic rows beside `dispatch_trace.md` and replace it
/// only after a successful write. A filtered run replaces the whole file.
///
/// Buffer the whole report, order rows by the supplied map, and write
/// correlation summaries plus raw dispatch tuples in
/// the snapshot's vector order. Rational detail is projected to the summary's
/// temporary/reduction/GCD totals; not every retained rational statistic is emitted.
/// Labels are inserted without Markdown escaping.
///
/// Reject an empty selection and propagate publication failures. No validation
/// of trace provenance, outcomes, completeness or count totals is performed.
fn write_report(
    rows: &BTreeMap<String, hyperreal::dispatch_trace::TraceSnapshot>,
) -> std::io::Result<()> {
    if rows.is_empty() {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidInput,
            "no dispatch trace samples",
        ));
    }
    let mut out = String::new();
    out.push_str("# Hyperreal Dispatch Trace\n\n");
    out.push_str("Generated by running `cargo bench --bench dispatch_trace --features dispatch-trace`. This runner samples dispatch paths directly and does not execute Criterion timing loops or update `benchmarks.md`. Pass row-name substrings after `--` to trace a subset, for example `cargo bench --bench dispatch_trace --features dispatch-trace -- computable/trig_adversarial/sin_1e30`.\n\n");
    out.push_str("## Correlation Summary\n\n");
    out.push_str("This table groups raw trace labels into Yap-aligned diagnostic buckets so scalar, predicate, and linear-algebra reports can be compared without losing raw path detail.\n\n");
    out.push_str("| Trace Row | Dispatch | Predicate | Linear Algebra | Object Facts | Scalar Facts | Detailed Facts | Unknown Facts | Rational Kinds | Sign/Zero Queries | Exact Reducers | Approximation | Approx Starts | Approx Cache | Refinement | Predicate Stages | Cache | Fallback/Abort | Rational Temps | Rational Reductions | Rational GCDs |\n");
    out.push_str("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |\n");
    for (row, trace) in rows {
        let summary = trace.correlation_summary();
        out.push_str(&format!(
            "| `{}` | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} |\n",
            row,
            summary.dispatch_events,
            summary.predicate_events,
            summary.linear_algebra_events,
            summary.object_fact_events,
            summary.scalar_fact_events,
            summary.detailed_fact_events,
            summary.unknown_fact_events,
            summary.exact_rational_kind_events,
            summary.sign_or_zero_query_events,
            summary.exact_reducer_events,
            summary.approximation_events,
            summary.approximation_start_events,
            summary.approximation_cache_events,
            summary.refinement_events,
            summary.predicate_decision_stage_events,
            summary.cache_events,
            summary.fallback_or_abort_events,
            summary.rational_temporaries,
            summary.rational_reductions,
            summary.rational_gcds
        ));
    }
    out.push('\n');

    out.push_str("## Dispatch Paths\n\n");
    out.push_str("| Trace Row | Layer | Operation | Path | Count |\n");
    out.push_str("| --- | --- | --- | --- | ---: |\n");
    for (row, trace) in rows {
        for count in &trace.dispatch {
            out.push_str(&format!(
                "| `{}` | `{}` | `{}` | `{}` | {} |\n",
                row, count.layer, count.operation, count.path, count.count
            ));
        }
    }

    perf_atlas::benchmark_report::write_snapshot(Path::new("dispatch_trace.md"), &out)
}

/// Read substring filters, collect trace samples and request a report write.
///
/// Discard empty arguments and all arguments starting with `-`; combine remaining
/// strings with OR. There is no exact-match mode. `--test` alone samples
/// the full catalogue without writing. Non-Unicode arguments can panic
/// in `env::args`. Progress and the final row count go to stderr.
///
/// Publication requires `--bench`, no `--test`, `--list` or `--help`, and an
/// absent skip variable. Only a successful write earns the update message.
/// Sample panics propagate. There is no timeout or cancellation handler.
fn main() -> std::io::Result<()> {
    let filters: Vec<String> = env::args()
        .skip(1)
        .filter(|arg| !arg.is_empty() && !arg.starts_with('-'))
        .collect();
    if filters.is_empty() {
        eprintln!("dispatch trace filters: <all rows>");
    } else {
        eprintln!("dispatch trace filters: {}", filters.join(", "));
    }

    let rows = collect_rows(&filters);
    if env::var_os("HYPERREAL_SKIP_BENCHMARK_REPORTS").is_some()
        || perf_atlas::benchmark_report::metadata_only_invocation()
    {
        eprintln!("sampled {} trace rows without writing a report", rows.len());
        return Ok(());
    }
    write_report(&rows)?;
    eprintln!("updated dispatch_trace.md from {} trace rows", rows.len());
    Ok(())
}
