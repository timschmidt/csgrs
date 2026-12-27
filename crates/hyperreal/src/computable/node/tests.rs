#[cfg(test)]
/// Native computable-real regression fixtures with access to private constructors and facts.
/// Cover exact retained identities, approximation error, range/domain guards, cache
/// histories, shared graphs and selected representation/resource boundaries.
/// Helpers distinguish integer sample comparisons from structural or exact-sign
/// assertions; selected numeric corpora also use directed MPFR references.
///
/// Raw nodes intentionally bypass constructor facts for named regression cases;
/// they are not a public admission API. Finite successful cases and explicit
/// recognizer declines do not establish universal scalar completeness, absence of
/// refinement, or total-resource bounds. Tests can share constant caches even when
/// their result graphs are freshly constructed. This cfg(test) module is omitted
/// from ordinary library Rustdoc; a test-enabled documentation build is needed to
/// render these private fixture items, and function-local helpers need separate
/// inspection.
mod tests {
    use super::*;
    use num::Signed;
    use num::bigint::BigUint;
    use std::mem::size_of;

    /// Laurent recognition must cover both signs of every i16 certificate exponent.
    /// Its own wider boundary still declines checked overflow, never wrapping a
    /// power or publishing a false cancellation.
    #[test]
    fn laurent_powers_cover_reciprocal_certificates_without_wrapping() {
        let positive =
            PiLaurentPolynomial::monomial(32768, RadicalCoefficient::rational(Rational::one()));
        let negative = positive.clone().inverse_monomial().unwrap();
        assert_eq!(negative.terms[0].0, -32768);
        let product = positive.multiply(negative).unwrap();
        assert_eq!(product.terms.len(), 1);
        assert_eq!(product.terms[0].0, 0);
        assert_eq!(product.terms[0].1.rational, Rational::one());
        let minimum =
            PiLaurentPolynomial::monomial(i32::MIN, RadicalCoefficient::rational(Rational::one()));
        assert!(minimum.inverse_monomial().is_none());
        let maximum =
            PiLaurentPolynomial::monomial(i32::MAX, RadicalCoefficient::rational(Rational::one()));
        let one_power =
            PiLaurentPolynomial::monomial(1, RadicalCoefficient::rational(Rational::one()));
        assert!(maximum.multiply(one_power).is_none());
    }

    #[test]
    /// Require acos(1/2)=pi/3 and acos(-1/2)=2pi/3 to remain exactly composable.
    ///
    /// Cold sources and sources warmed at -64 must cancel their expected pi multiple
    /// as an exact rational zero. In the warm branch, result requests -16, -128, -16
    /// exercise refinement and reuse before each cancellation. The complementary
    /// plane/circle-contact expression pi/2-acos(x) must likewise cancel +/-pi/6;
    /// this is a scalar composition witness, not a BREP topology test.
    fn acos_rational_halves_preserve_exact_pi_composition() {
        for (numerator, third_multiple) in [(1, 1), (-1, 2)] {
            let argument = Rational::fraction(numerator, 2).unwrap();
            let expected = pi_times(Rational::fraction(third_multiple, 3).unwrap());
            for warm in [false, true] {
                let source = Computable::rational(argument.clone());
                if warm {
                    let _ = source.approx(-64);
                }
                let actual = source.acos();
                for precision in [-16, -128, -16] {
                    if warm {
                        let _ = actual.approx(precision);
                    }
                    assert_eq!(
                        actual
                            .clone()
                            .add(expected.clone().negate())
                            .exact_rational(),
                        Some(Rational::zero()),
                    );
                }
                // BREP's plane/circle contact parameter must compose with the
                // retained angular endpoint without refinement.
                let contact = Computable::pi().shift_right(1).add(actual.negate());
                let endpoint =
                    pi_times(Rational::fraction(if numerator > 0 { 1 } else { -1 }, 6).unwrap());
                assert_eq!(
                    contact.add(endpoint.negate()).exact_rational(),
                    Some(Rational::zero()),
                );
            }
        }
    }

    /// Check asin or asinh at both signs of 1/16 at 192,000 binary fractional bits.
    ///
    /// `asin` chooses the function; `generic` constructs its raw prescaled child
    /// node instead of using the rational constructor. The precision exercises
    /// recurrence coefficients beyond the old signed-32-bit product boundary.
    /// MPFR receives each dyadic input exactly at 192,256 bits and rounds the
    /// function down and up. Require that entire reference interval to fit within
    /// one output unit of the returned center; this does not require correct rounding.
    ///
    /// Each call runs two expensive high-precision evaluations and arranges MPFR
    /// thread-cache cleanup. It imposes no in-test time, work or allocation limit,
    /// and does not directly assert an iteration count or a dispatch trace.
    fn check_inverse_series_wide_coefficients(asin: bool, generic: bool) {
        use rug::{Float, Integer, Rational as Q, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();
        // At this precision, x=1/16 needs more than 23,170 recurrence steps.
        // The next squared coefficient exceeds i32::MAX. Check both signs
        // and both representations against a precision-matched, directed oracle.
        let bits = 192_000;
        for sign in [-1, 1] {
            let q = Q::from((sign, 16));
            let mut lo = Float::with_val(bits + 256, &q);
            assert_eq!(lo.to_rational().unwrap(), q);
            let mut hi = lo.clone();
            if asin {
                lo.asin_round(Round::Down);
                hi.asin_round(Round::Up);
            } else {
                lo.asinh_round(Round::Down);
                hi.asinh_round(Round::Up);
            }
            let input = Computable::rational(Rational::fraction(sign, 16).unwrap());
            let value = if generic {
                let kind = if asin {
                    Approximation::PrescaledAsin(input)
                } else {
                    Approximation::PrescaledAsinh(input)
                };
                Computable {
                    internal: Arc::new(Node::new(
                        kind,
                        BoundCache::Invalid,
                        ExactSignCache::Invalid,
                    )),
                    signal: None,
                }
            } else if asin {
                input.asin()
            } else {
                input.asinh()
            };
            let actual = value.approx(-(bits as i32));
            let unit = Q::from((1, Integer::from(1) << bits));
            let center = Q::from(Integer::from_str_radix(&actual.to_string(), 10).unwrap()) * &unit;
            assert!(
                Q::from(&center - &unit) <= lo.to_rational().unwrap()
                    && Q::from(&center + &unit) >= hi.to_rational().unwrap(),
                "asin={asin}, generic={generic}, sign={sign} at {bits} bits"
            );
        }
    }

    #[test]
    /// Exercise the rational asin construction at +/-1/16 beyond the old coefficient width.
    ///
    /// Use the shared 192,000-bit directed-enclosure witness, including both signs;
    /// no dispatch-count assertion is made.
    fn asin_rational_series_wide_coefficients() {
        check_inverse_series_wide_coefficients(true, false);
    }

    #[test]
    /// Exercise raw prescaled asin nodes at +/-1/16 beyond the old coefficient width.
    ///
    /// Use the shared 192,000-bit directed-enclosure witness with initially invalid
    /// sign and bound facts, rather than relying on rational-constructor selection.
    fn asin_computable_series_wide_coefficients() {
        check_inverse_series_wide_coefficients(true, true);
    }

    #[test]
    /// Exercise rational asinh at +/-1/16 beyond the old coefficient width.
    ///
    /// The shared 192,000-bit directed-enclosure witness covers alternating series
    /// magnitudes and the constructor's negative-input symmetry path.
    fn asinh_rational_series_wide_coefficients() {
        check_inverse_series_wide_coefficients(false, false);
    }

    #[test]
    /// Exercise raw prescaled asinh nodes at +/-1/16 beyond the old coefficient width.
    ///
    /// The shared 192,000-bit directed-enclosure witness supplies each signed input
    /// directly to the generic kernel, with no initial sign or bound certificate.
    fn asinh_computable_series_wide_coefficients() {
        check_inverse_series_wide_coefficients(false, true);
    }

    #[test]
    /// Check public ln_1p on eight exact residuals spanning -255/256 through 1000.
    ///
    /// These admitted inputs include the 1/2 boundary and values requiring range
    /// reduction. Each checked Real result is folded and queried at 0, 1, -1, -32,
    /// -128 and -8. Its center plus/minus 2^p must contain the entire 512-bit directed
    /// MPFR interval for ln(1+x), including coarse requests and a later coarse reuse.
    /// The dyadic or integral oracle input is asserted exact.
    fn log1p_domain_guard_covers_public_residuals_outside_the_series_range() {
        use rug::{Float, Integer, Rational as Q, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();
        for q in [
            Q::from((-255, 256)),
            Q::from((-3, 4)),
            Q::from((1, 2)),
            Q::from((3, 4)),
            Q::from(1),
            Q::from(2),
            Q::from(10),
            Q::from(1000),
        ] {
            let mut lo = Float::with_val(512, &q);
            assert_eq!(lo.to_rational().unwrap(), q);
            let mut hi = lo.clone();
            lo.ln_1p_round(Round::Down);
            hi.ln_1p_round(Round::Up);
            let lo = lo.to_rational().unwrap();
            let hi = hi.to_rational().unwrap();
            let value = crate::Real::from(q.to_string().parse::<Rational>().unwrap())
                .ln_1p()
                .unwrap()
                .fold();
            for p in [0_i32, 1, -1, -32, -128, -8] {
                let a = Integer::from_str_radix(&value.approx(p).to_string(), 10).unwrap();
                let unit = if p > 0 {
                    Q::from(Integer::from(1) << p)
                } else {
                    Q::from((1, Integer::from(1) << -p))
                };
                let center = Q::from(a) * &unit;
                assert!(
                    Q::from(&center - &unit) <= lo && Q::from(&center + &unit) >= hi,
                    "ln1p({q}) at {p}"
                );
            }
        }
    }

    #[test]
    /// Check log1p's working-sample guard near both signed half-range boundaries.
    ///
    /// For four output/working precision pairs, enumerate 17 quarter-unit offsets
    /// and three candidate roundings, retaining only samples within one unit of
    /// the exact residual. Install each on an opaque add-zero child with unknown
    /// facts, then evaluate ln_1p at the scheduled precision and -256. All 624
    /// output enclosures must contain a 1024-bit directed MPFR reference interval.
    /// This finite grid covers the admitted roundings generated here, not every
    /// possible input, working precision or cache state.
    fn log1p_domain_guard_rechecks_every_working_sample_boundary_rounding() {
        use rug::{Float, Integer, Rational as Q, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();
        let mut checks = 0;
        for (p, s) in [(0_i32, -12_i32), (-1, -12), (-32, -45), (-128, -143)] {
            let threshold = Integer::from(1) << (-s - 1);
            for delta in -8_i32..=8 {
                for negative in [false, true] {
                    let q = Q::from((threshold.clone() * 4 + delta, Integer::from(1) << (-s + 2)));
                    let q = if negative { -q } else { q };
                    let base = threshold.clone() + delta.div_euclid(4);
                    let base = if negative { -base } else { base };
                    for rounding in -1..=1 {
                        let sample: Integer = base.clone() + rounding;
                        let sample_unit = Q::from((1, Integer::from(1) << -s));
                        if (Q::from(sample.clone()) * &sample_unit - &q).abs() > sample_unit {
                            continue;
                        }
                        let input = Computable {
                            internal: Arc::new(Node::new(
                                Approximation::Add(
                                    Computable::rational(q.to_string().parse().unwrap()),
                                    Computable::zero(),
                                ),
                                BoundCache::Valid(BoundInfo::Unknown),
                                ExactSignCache::Unknown,
                            )),
                            signal: None,
                        };
                        input
                            .internal
                            .store_cache_value(s, sample.to_string().parse().unwrap());
                        let value = input.ln_1p();
                        let mut lo = Float::with_val(1024, &q);
                        assert_eq!(lo.to_rational().unwrap(), q);
                        let mut hi = lo.clone();
                        lo.ln_1p_round(Round::Down);
                        hi.ln_1p_round(Round::Up);
                        let lo = lo.to_rational().unwrap();
                        let hi = hi.to_rational().unwrap();
                        for precision in [p, -256] {
                            let unit = Q::from((1, Integer::from(1) << -precision));
                            let a =
                                Integer::from_str_radix(&value.approx(precision).to_string(), 10)
                                    .unwrap();
                            let center = Q::from(a) * &unit;
                            assert!(
                                Q::from(&center - &unit) <= lo && Q::from(&center + &unit) >= hi,
                                "q={q}, p={precision}, sample={sample}"
                            );
                            checks += 1;
                        }
                    }
                }
            }
        }
        assert_eq!(checks, 624);
    }

    #[test]
    /// Check ln_1p for tiny, near-minus-one and large residuals across four scales.
    ///
    /// For b=8,64,256,1024, use +/-2^-b, 2^-b-1 and 2^b. Compare cold inputs and
    /// inputs prewarmed at -256, then query seven coarse/fine/reused precisions
    /// through -512. Each of the 224 center-plus/minus-unit enclosures must contain
    /// the 4096-bit directed MPFR interval, whose input is asserted exact.
    /// These finite scale and history cases do not establish arbitrary-exponent
    /// resource bounds or exercise the invalid endpoint -1.
    fn log1p_domain_guard_covers_extreme_scales_and_cache_histories() {
        use rug::{Float, Integer, Rational as Q, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();
        let mut checks = 0;
        for bits in [8_i32, 64, 256, 1024] {
            let tiny = Q::from((1, Integer::from(1) << bits));
            for q in [
                tiny.clone(),
                -tiny.clone(),
                tiny - Q::from(1),
                Q::from(Integer::from(1) << bits),
            ] {
                let mut lo = Float::with_val(4096, &q);
                assert_eq!(lo.to_rational().unwrap(), q);
                let mut hi = lo.clone();
                lo.ln_1p_round(Round::Down);
                hi.ln_1p_round(Round::Up);
                let lo = lo.to_rational().unwrap();
                let hi = hi.to_rational().unwrap();
                for warm in [false, true] {
                    let input = Computable::rational(q.to_string().parse().unwrap());
                    if warm {
                        let _ = input.approx(-256);
                    }
                    let value = input.ln_1p();
                    for p in [0_i32, 1, -1, -32, -128, -512, -8] {
                        let unit = if p > 0 {
                            Q::from(Integer::from(1) << p)
                        } else {
                            Q::from((1, Integer::from(1) << -p))
                        };
                        let a = Integer::from_str_radix(&value.approx(p).to_string(), 10).unwrap();
                        let center = Q::from(a) * &unit;
                        assert!(
                            Q::from(&center - &unit) <= lo && Q::from(&center + &unit) >= hi,
                            "q={q}, p={p}, warm={warm}"
                        );
                        checks += 1;
                    }
                }
            }
        }
        assert_eq!(checks, 224);
    }

    #[test]
    /// Keep ln_1p(sqrt(1000)) lazy and its aborted first request unpublished.
    ///
    /// Assert that construction and an already-signalled -128 request leave both
    /// source and result approximation caches empty. Clear the same flag and require
    /// a positive completed sample. The retry checks its sign, not a directed error
    /// bound; this is entry cancellation, not an interruption during series work.
    fn log1p_domain_guard_preserves_abort_and_lazy_construction() {
        use std::sync::atomic::{AtomicBool, Ordering};
        let input = Computable::rational(Rational::from(1000)).sqrt();
        assert!(input.cached().is_none());
        let value = input.clone().ln_1p();
        assert!(input.cached().is_none());
        assert!(value.cached().is_none());
        let signal = Arc::new(AtomicBool::new(true));
        let _ = value.approx_signal(&Some(signal.clone()), -128);
        assert!(value.cached().is_none());
        assert!(input.cached().is_none());
        signal.store(false, Ordering::Relaxed);
        assert!(value.approx_signal(&Some(signal), -128) > BigInt::zero());
    }

    #[test]
    /// Compare checked and opaque ln_1p paths on the dyadic grid n/64, -63<=n<=256.
    ///
    /// The public Real path and an add-zero node with unknown facts each receive five
    /// requests, including repeated -8 after -128. Require all 3200 output intervals
    /// to contain their 512-bit directed MPFR reference. These small dyadic inputs
    /// are exactly representable at the oracle precision. Agreement with the
    /// independent enclosure, rather than agreement between the two paths alone,
    /// is the numerical witness.
    fn log1p_domain_guard_matches_a_public_and_opaque_residual_grid() {
        use rug::{Float, Integer, Rational as Q, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();
        let mut checks = 0;
        for numerator in -63_i32..=256 {
            let q = Q::from((numerator, 64));
            let mut lo = Float::with_val(512, &q);
            let mut hi = lo.clone();
            lo.ln_1p_round(Round::Down);
            hi.ln_1p_round(Round::Up);
            let lo = lo.to_rational().unwrap();
            let hi = hi.to_rational().unwrap();
            for opaque in [false, true] {
                let r: Rational = q.to_string().parse().unwrap();
                let value = if opaque {
                    Computable {
                        internal: Arc::new(Node::new(
                            Approximation::Add(Computable::rational(r), Computable::zero()),
                            BoundCache::Valid(BoundInfo::Unknown),
                            ExactSignCache::Unknown,
                        )),
                        signal: None,
                    }
                    .ln_1p()
                } else {
                    crate::Real::from(r).ln_1p().unwrap().fold()
                };
                for p in [0_i32, -8, -32, -128, -8] {
                    let unit = Q::from((1, Integer::from(1) << -p));
                    let a = Integer::from_str_radix(&value.approx(p).to_string(), 10).unwrap();
                    let center = Q::from(a) * &unit;
                    assert!(
                        Q::from(&center - &unit) <= lo && Q::from(&center + &unit) >= hi,
                        "q={q}, p={p}, opaque={opaque}"
                    );
                    checks += 1;
                }
            }
        }
        assert_eq!(checks, 3200);
    }

    #[test]
    /// Check log1p on sums whose retained planning magnitude can understate their size.
    ///
    /// Build sqrt(5)/64 plus n copies of sqrt(7)/2048 for n=0,64,256,740,4096,
    /// with both signs except the inadmissible negative 4096 case. Directed sqrt
    /// bounds and rational interval arithmetic enclose each source; assert its
    /// lower bound exceeds -1 before applying monotone ln_1p with outward rounding.
    /// Cold and -256-prewarmed inputs give 90 checks at five precisions against
    /// 2048-bit reference intervals. The test checks output error, not the exact
    /// planning hint or selected dispatch path.
    fn log1p_domain_guard_does_not_trust_estimated_sum_magnitudes() {
        use rug::{Float, Integer, Rational as Q, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();
        let root = |n| {
            let mut lo = Float::with_val(2048, n);
            let mut hi = lo.clone();
            lo.sqrt_round(Round::Down);
            hi.sqrt_round(Round::Up);
            (lo.to_rational().unwrap(), hi.to_rational().unwrap())
        };
        let (a, b) = root(5);
        let (c, d) = root(7);
        let mut checks = 0;
        for count in [0, 64, 256, 740, 4096] {
            for negative in [false, true] {
                if negative && count > 740 {
                    continue;
                }
                let lo: Q = a.clone() / 64 + c.clone() * count / 2048;
                let hi: Q = b.clone() / 64 + d.clone() * count / 2048;
                let (lo, hi) = if negative { (-hi, -lo) } else { (lo, hi) };
                assert!(lo > -1);
                let mut lo = Float::with_val_round(2048, lo, Round::Down).0;
                let mut hi = Float::with_val_round(2048, hi, Round::Up).0;
                lo.ln_1p_round(Round::Down);
                hi.ln_1p_round(Round::Up);
                let lo = lo.to_rational().unwrap();
                let hi = hi.to_rational().unwrap();
                for warm in [false, true] {
                    let mut input = Computable::rational(Rational::from(5))
                        .sqrt()
                        .shift_right(6);
                    let term = Computable::rational(Rational::from(7))
                        .sqrt()
                        .shift_right(11);
                    for _ in 0..count {
                        input = input.add(term.clone());
                    }
                    if negative {
                        input = input.negate();
                    }
                    if warm {
                        let _ = input.approx(-256);
                    }
                    let value = input.ln_1p();
                    for p in [0_i32, -32, -128, -256, -8] {
                        let unit = Q::from((1, Integer::from(1) << -p));
                        let a = Integer::from_str_radix(&value.approx(p).to_string(), 10).unwrap();
                        let center = Q::from(a) * &unit;
                        assert!(
                            Q::from(&center - &unit) <= lo && Q::from(&center + &unit) >= hi,
                            "terms={count}, negative={negative}, warm={warm}, p={p}"
                        );
                        checks += 1;
                    }
                }
            }
        }
        assert_eq!(checks, 90);
    }

    #[test]
    #[cfg(feature = "serde")]
    /// Replay four admitted log1p residuals through serde JSON and compare with ln(1+x).
    ///
    /// For -255/256, -1/2, 1/2 and 1000, decode a fresh Computable graph and compare
    /// five precision requests with a separately constructed native logarithm.
    /// Allow a difference of two integer output units, accounting for both
    /// approximations. This is same-process semantic replay evidence, not an
    /// independent oracle, a canonical-byte check or a fresh-process cache test.
    fn log1p_domain_guard_survives_serialization() {
        for q in [
            Rational::fraction(-255, 256).unwrap(),
            Rational::fraction(-1, 2).unwrap(),
            Rational::fraction(1, 2).unwrap(),
            Rational::from(1000),
        ] {
            let value = Computable::rational(q.clone()).ln_1p();
            let encoded = serde_json::to_string(&value).unwrap();
            let decoded: Computable = serde_json::from_str(&encoded).unwrap();
            let reference = Computable::rational(q + Rational::one()).ln();
            for p in [0, 1, -32, -128, -8] {
                assert_close(decoded.clone(), reference.clone(), p, 2);
            }
        }
    }

    #[test]
    /// Keep the unknown-sign source 4*sin(100) out of a directly selected atan series.
    ///
    /// Check that no exact sign is initially retained, reject a PrescaledAtan root
    /// before evaluating the historically divergent schedule, and require a negative
    /// -64 result. This witnesses dispatch shape and sign, not a full error bound
    /// or a general termination budget.
    fn atan_reduction_rejects_large_negative_rough_inputs() {
        let input = Computable::rational(Rational::from(100))
            .sin()
            .multiply(Computable::rational(Rational::from(4)));
        assert_eq!(input.exact_sign(), None);
        let reduced = input.atan_reduced();
        // Fail promptly on the old dispatch instead of running its divergent series.
        assert!(!matches!(
            reduced.internal.approximation,
            Approximation::PrescaledAtan(_)
        ));
        let value = reduced.approx(-64);
        assert!(value.sign() == Sign::Minus);
    }

    #[test]
    /// Reject an estimated small binade as proof of atan's direct series domain.
    ///
    /// The sum sqrt(5)/8+32*sqrt(7)/64 retains a planning exponent below -1 without
    /// a known magnitude certificate. Require a non-PrescaledAtan root and a positive
    /// -64 sample. These assertions distinguish an estimate from a certificate;
    /// they do not compare the computed angle with an independent enclosure.
    fn atan_reduction_does_not_certify_domain_from_an_estimated_magnitude() {
        let mut input = Computable::rational(Rational::from(5))
            .sqrt()
            .shift_right(3);
        let term = Computable::rational(Rational::from(7))
            .sqrt()
            .shift_right(6);
        for _ in 0..32 {
            input = input.add(term.clone());
        }
        let bound = input.cheap_bound();
        assert!(bound.planning_msd().flatten().unwrap() < -1);
        assert_eq!(bound.known_msd(), None);
        let reduced = input.atan_reduced();
        assert!(!matches!(
            reduced.internal.approximation,
            Approximation::PrescaledAtan(_)
        ));
        assert!(reduced.approx(-64).sign() == Sign::Plus);
    }

    #[test]
    /// Require sign evidence in addition to a large magnitude for atan's reciprocal rule.
    ///
    /// Directed 256-bit sine bounds prove -65 < 128*sin(100) < -64, justifying
    /// binary magnitude six. Install that exact magnitude with deliberately unknown
    /// sign, then require a negative -32 result. The reference certifies the injected
    /// input bound; the result assertion checks sign only, not the full angle error.
    fn atan_reduction_requires_a_positive_sign_for_large_reciprocal_shortcut() {
        use rug::{Float, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();
        let mut lower = Float::with_val(256, 100);
        let mut upper = lower.clone();
        lower.sin_round(Round::Down);
        upper.sin_round(Round::Up);
        lower *= 128;
        upper *= 128;
        assert!(lower > -65 && upper < -64);
        let input = Computable::rational(Rational::from(100))
            .sin()
            .multiply(Computable::rational(Rational::from(128)));
        // This valid magnitude certificate intentionally leaves the sign unknown.
        // -65 < 128*sin(100) < -64, hence its exact binary magnitude is six.
        input
            .internal
            .facts
            .set_bound(BoundCache::Valid(BoundInfo::NonZero {
                sign: None,
                msd: Some(6),
                exact_msd: true,
            }));
        input
            .internal
            .facts
            .replace_exact_sign(ExactSignCache::Unknown);
        assert!(input.atan_reduced().approx(-32).sign() == Sign::Minus);
    }

    #[test]
    /// Check atan reduction on 291 dyadics around the +/-1/2 scheduling boundary.
    ///
    /// For n/256, -145<=n<=145, retain each of three candidate -4 cache integers
    /// whose error is at most one unit, on an add-zero node with unknown facts.
    /// A directly selected PrescaledAtan must imply |x|<=1/2. At four requested
    /// precisions, require the output interval to contain the 512-bit directed
    /// MPFR atan interval. The finite candidate enumeration includes endpoint error
    /// bounds; it is not an exhaustive statement about arbitrary cache histories.
    fn atan_reduction_boundary_accepts_every_valid_coarse_cache_rounding() {
        use rug::{Float, Integer, Rational as Q, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();
        for numerator in -145_i32..=145 {
            let q = Q::from((numerator, 256));
            let mut lower = Float::with_val(512, &q);
            let mut upper = lower.clone();
            lower.atan_round(Round::Down);
            upper.atan_round(Round::Up);
            let lower = lower.to_rational().unwrap();
            let upper = upper.to_rational().unwrap();
            for rounding in -1..=1 {
                let coarse = numerator.div_euclid(16) + rounding;
                if (Q::from(coarse) - q.clone() * 16_i32).abs() > 1 {
                    continue;
                }
                let input = Computable {
                    internal: Arc::new(Node::new(
                        Approximation::Add(
                            Computable::rational(
                                Rational::fraction(i64::from(numerator), 256).unwrap(),
                            ),
                            Computable::zero(),
                        ),
                        BoundCache::Valid(BoundInfo::Unknown),
                        ExactSignCache::Unknown,
                    )),
                    signal: None,
                };
                assert!((Q::from(coarse) - q.clone() * 16_i32).abs() <= 1);
                input.internal.store_cache_value(-4, BigInt::from(coarse));
                let reduced = input.atan_reduced();
                if matches!(
                    reduced.internal.approximation,
                    Approximation::PrescaledAtan(_)
                ) {
                    assert!(q.clone().abs() <= Q::from((1, 2)));
                }
                for precision in [0_i32, -32, -128, -8] {
                    let scale = Integer::from(1) << -precision;
                    let a = Integer::from_str_radix(&reduced.approx(precision).to_string(), 10)
                        .unwrap();
                    let center = Q::from((a, scale.clone()));
                    let radius = Q::from((1, scale));
                    assert!(Q::from(&center - &radius) <= lower);
                    assert!(Q::from(&center + &radius) >= upper);
                }
            }
        }
    }

    #[test]
    /// Leave an aborted atan(4*sin(100)) result uncached and permit a later retry.
    ///
    /// Start with the explicit flag set, request -128, and assert no result cache
    /// was published. Clear the flag and require a negative -128 sample. This checks
    /// entry cancellation and retry sign, without asserting child-cache state,
    /// in-flight interruption, or an independently bounded angle error.
    fn atan_reduction_aborted_evaluation_does_not_poison_the_cache() {
        use std::sync::atomic::{AtomicBool, Ordering};
        let input = Computable::rational(Rational::from(100))
            .sin()
            .multiply(Computable::rational(Rational::from(4)));
        let value = input.atan();
        let signal = Arc::new(AtomicBool::new(true));
        let _ = value.approx_signal(&Some(signal.clone()), -128);
        assert!(value.cached().is_none());
        signal.store(false, Ordering::Relaxed);
        assert!(value.approx_signal(&Some(signal), -128).sign() == Sign::Minus);
    }

    /// Check asin or atanh on a signed radical sum whose magnitude estimate is too small.
    ///
    /// The positive source is sqrt(5)/64+740*sqrt(7)/2048. Directed 512-bit root
    /// bounds and exact rational interval arithmetic place it strictly between zero
    /// and one. Its retained planning exponent is at most -4 but is not a certified
    /// magnitude. `asin` chooses the function; `raw_prescaled` bypasses the constructor
    /// with a raw series tag and invalid initial facts to model legacy scheduling.
    ///
    /// For each sign, outward conversion and monotonic function evaluation supply a
    /// reference interval. Require its containment in the returned center plus/minus
    /// 2^p at five precisions, including coarse requests and reuse after refinement.
    /// This qualifies admitted function inputs outside the tiny-series range; it does
    /// not test invalid inputs or require a particular result tag or dispatch count.
    fn check_inverse_series_domain(asin: bool, raw_prescaled: bool) {
        use rug::{Float, Integer, Rational as Q, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();
        let root = |n| {
            let mut lo = Float::with_val(512, n);
            let mut hi = lo.clone();
            lo.sqrt_round(Round::Down);
            hi.sqrt_round(Round::Up);
            (lo.to_rational().unwrap(), hi.to_rational().unwrap())
        };
        let (a, b) = root(5);
        let (c, d) = root(7);
        let lower: Q = a / 64 + c * 740 / 2048;
        let upper: Q = b / 64 + d * 740 / 2048;
        assert!(lower > 0 && upper < 1);
        for negative in [false, true] {
            let (lo, hi) = if negative {
                (-upper.clone(), -lower.clone())
            } else {
                (lower.clone(), upper.clone())
            };
            let mut lo = Float::with_val_round(512, lo, Round::Down).0;
            let mut hi = Float::with_val_round(512, hi, Round::Up).0;
            if asin {
                lo.asin_round(Round::Down);
                hi.asin_round(Round::Up);
            } else {
                lo.atanh_round(Round::Down);
                hi.atanh_round(Round::Up);
            }
            let lo = lo.to_rational().unwrap();
            let hi = hi.to_rational().unwrap();
            let mut input = Computable::rational(Rational::from(5))
                .sqrt()
                .shift_right(6);
            let term = Computable::rational(Rational::from(7))
                .sqrt()
                .shift_right(11);
            for _ in 0..740 {
                input = input.add(term.clone());
            }
            assert!(input.cheap_bound().planning_msd().flatten().unwrap() <= -4);
            assert_eq!(input.cheap_bound().known_msd(), None);
            if negative {
                input = input.negate();
            }
            let result = if raw_prescaled {
                // Older public construction could serialize this invalid series
                // choice. The approximation boundary must recheck its domain.
                let kind = if asin {
                    Approximation::PrescaledAsin(input)
                } else {
                    Approximation::PrescaledAtanh(input)
                };
                Computable {
                    internal: Arc::new(Node::new(
                        kind,
                        BoundCache::Invalid,
                        ExactSignCache::Invalid,
                    )),
                    signal: None,
                }
            } else if asin {
                input.asin()
            } else {
                input.atanh()
            };
            // A prescaled node is allowed as a lazy schedule, but its kernel
            // must not consume this inexact planning hint as a certificate.
            for precision in [-32_i32, 1, 0, -160, -8] {
                let value =
                    Integer::from_str_radix(&result.approx(precision).to_string(), 10).unwrap();
                let unit = if precision > 0 {
                    Q::from(Integer::from(1) << precision)
                } else {
                    Q::from((1, Integer::from(1) << -precision))
                };
                let center = Q::from(value) * &unit;
                assert!(
                    Q::from(&center - &unit) <= lo && Q::from(&center + &unit) >= hi,
                    "asin={asin}, raw={raw_prescaled}, negative={negative}, precision={precision}"
                );
            }
        }
    }

    #[test]
    /// Check native asin construction on the radical sum with an uncertified tiny estimate.
    ///
    /// Use the shared domain witness for both signs and five precision requests;
    /// the independent enclosure checks output accuracy rather than forbidding a
    /// prescaled node whose evaluator can recheck its range.
    fn asin_series_domain_rejects_estimated_magnitudes() {
        check_inverse_series_domain(true, false);
    }

    #[test]
    /// Check native atanh construction on the radical sum with an uncertified tiny estimate.
    ///
    /// Use the shared directed-domain witness for both signs and five requests,
    /// including coarse output where an unjustified small-input zero would fail.
    fn atanh_series_domain_rejects_estimated_magnitudes() {
        check_inverse_series_domain(false, false);
    }

    #[test]
    /// Check raw asin series tags on the radical sum outside the tiny-series range.
    ///
    /// The shared witness supplies both signs directly with invalid initial facts;
    /// its directed enclosures require evaluation to handle the admitted input
    /// without treating the stored schedule as a range certificate.
    fn asin_series_domain_rechecks_prescaled_nodes() {
        check_inverse_series_domain(true, true);
    }

    #[test]
    /// Check raw atanh series tags on the radical sum outside the tiny-series range.
    ///
    /// The shared witness tests both signs through coarse, fine and reused requests.
    /// The represented input stays inside (-1,1), even though its stored tiny-series
    /// schedule needs range checking and reduction.
    fn atanh_series_domain_rechecks_prescaled_nodes() {
        check_inverse_series_domain(false, true);
    }

    #[test]
    /// Check asin/atanh range guards on 2047 dyadics strictly between -1 and one.
    ///
    /// For n/1024, -1023<=n<=1023, enumerate the admissible integers among three
    /// candidate -8 cache roundings on an opaque add-zero child with unknown facts.
    /// If the coarse scheduling predicate accepts, require |x|<=1/8. Then install a
    /// raw prescaled function tag and make five requests from coarse through -128
    /// and back to -8. All 46050 returned one-unit intervals must contain their
    /// 512-bit directed MPFR reference intervals. Exact dyadic oracle inputs need
    /// no rounding at that precision; this finite enumeration is not a proof for
    /// all cache states or an invalid-domain test.
    fn inverse_series_domain_boundary_accepts_valid_cache_roundings() {
        use rug::{Float, Integer, Rational as Q, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();
        let mut checks = 0;
        for numerator in -1023_i32..=1023 {
            let q = Q::from((numerator, 1024));
            for asin in [false, true] {
                let mut lo = Float::with_val(512, &q);
                let mut hi = lo.clone();
                if asin {
                    lo.asin_round(Round::Down);
                    hi.asin_round(Round::Up);
                } else {
                    lo.atanh_round(Round::Down);
                    hi.atanh_round(Round::Up);
                }
                let lo = lo.to_rational().unwrap();
                let hi = hi.to_rational().unwrap();
                for rounding in -1..=1 {
                    let coarse = numerator.div_euclid(4) + rounding;
                    if (Q::from(coarse) - q.clone() * 256_i32).abs() > 1 {
                        continue;
                    }
                    // Opaque exact input with every legal rounding at the
                    // domain probe, including both one-unit endpoint errors.
                    let input = Computable {
                        internal: Arc::new(Node::new(
                            Approximation::Add(
                                Computable::rational(
                                    Rational::fraction(i64::from(numerator), 1024).unwrap(),
                                ),
                                Computable::zero(),
                            ),
                            BoundCache::Valid(BoundInfo::Unknown),
                            ExactSignCache::Unknown,
                        )),
                        signal: None,
                    };
                    input.internal.store_cache_value(-8, BigInt::from(coarse));
                    if input.inverse_series_argument_is_small(&None) {
                        assert!(q.clone().abs() <= Q::from((1, 8)));
                    }
                    let kind = if asin {
                        Approximation::PrescaledAsin(input)
                    } else {
                        Approximation::PrescaledAtanh(input)
                    };
                    let result = Computable {
                        internal: Arc::new(Node::new(
                            kind,
                            BoundCache::Invalid,
                            ExactSignCache::Invalid,
                        )),
                        signal: None,
                    };
                    // Cold coarse request, then refinement and cache reuse.
                    for precision in [1_i32, 0, -32, -128, -8] {
                        let value =
                            Integer::from_str_radix(&result.approx(precision).to_string(), 10)
                                .unwrap();
                        let unit = if precision > 0 {
                            Q::from(Integer::from(1) << precision)
                        } else {
                            Q::from((1, Integer::from(1) << -precision))
                        };
                        let center = Q::from(value) * &unit;
                        assert!(
                            Q::from(&center - &unit) <= lo && Q::from(&center + &unit) >= hi,
                            "asin={asin}, n={numerator}, coarse={coarse}, p={precision}"
                        );
                        checks += 1;
                    }
                }
            }
        }
        assert_eq!(checks, 46050);
    }

    #[test]
    /// Keep entry-cancelled asin/atanh of 255/256 uncached and permit a completed retry.
    ///
    /// Use raw prescaled tags with invalid facts. A signalled -128 request must
    /// leave the result cache empty; after clearing the same flag, require a
    /// positive sample and a populated cache. This checks publication and retry
    /// sign, not an independent error bound or interruption during kernel work.
    fn inverse_series_domain_abort_does_not_publish_an_approximation() {
        use std::sync::atomic::{AtomicBool, Ordering};
        for asin in [false, true] {
            let input = Computable::rational(Rational::fraction(255, 256).unwrap());
            let kind = if asin {
                Approximation::PrescaledAsin(input)
            } else {
                Approximation::PrescaledAtanh(input)
            };
            let result = Computable {
                internal: Arc::new(Node::new(
                    kind,
                    BoundCache::Invalid,
                    ExactSignCache::Invalid,
                )),
                signal: None,
            };
            let signal = Arc::new(AtomicBool::new(true));
            let _ = result.approx_signal(&Some(signal.clone()), -128);
            assert!(result.cached().is_none());
            signal.store(false, Ordering::Relaxed);
            assert!(result.approx_signal(&Some(signal), -128) > BigInt::zero());
            assert!(result.cached().is_some());
        }
    }

    #[test]
    /// Check both inverse-series kernels at signed one-eighth working-sample boundaries.
    ///
    /// Four output/operand precision pairs include the evaluator's guard bits.
    /// For 17 quarter-unit offsets about each boundary, retain the admissible
    /// members of three candidate cache roundings, then query raw asin and atanh
    /// tags with unknown child facts. Require 624 output intervals to contain the
    /// 1024-bit directed MPFR intervals; each exact dyadic oracle input is asserted
    /// unchanged on conversion. Coverage is limited to these generated samples and
    /// precision pairs, rather than every possible working precision or history.
    fn inverse_series_domain_checks_every_working_sample_boundary_rounding() {
        use rug::{Float, Integer, Rational as Q, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();
        let mut checks = 0;
        // These pairs include the kernels' iteration/rounding guard bits.
        for (precision, operand_precision) in
            [(0_i32, -12_i32), (-1, -13), (-32, -46), (-128, -144)]
        {
            let threshold = Integer::from(1) << (-operand_precision - 3);
            for delta in -8_i32..=8 {
                for negative in [false, true] {
                    let q = Q::from((
                        threshold.clone() * 4 + delta,
                        Integer::from(1) << (-operand_precision + 2),
                    ));
                    let q = if negative { -q } else { q };
                    let base = threshold.clone() + delta.div_euclid(4);
                    let base = if negative { -base } else { base };
                    for rounding in -1..=1 {
                        let sample: Integer = base.clone() + rounding;
                        let sample_unit = Q::from((1, Integer::from(1) << -operand_precision));
                        if (Q::from(sample.clone()) * &sample_unit - &q).abs() > sample_unit {
                            continue;
                        }
                        for asin in [false, true] {
                            let input = Computable {
                                internal: Arc::new(Node::new(
                                    Approximation::Add(
                                        Computable::rational(q.to_string().parse().unwrap()),
                                        Computable::zero(),
                                    ),
                                    BoundCache::Valid(BoundInfo::Unknown),
                                    ExactSignCache::Unknown,
                                )),
                                signal: None,
                            };
                            input.internal.store_cache_value(
                                operand_precision,
                                sample.to_string().parse().unwrap(),
                            );
                            let kind = if asin {
                                Approximation::PrescaledAsin(input)
                            } else {
                                Approximation::PrescaledAtanh(input)
                            };
                            let result = Computable {
                                internal: Arc::new(Node::new(
                                    kind,
                                    BoundCache::Invalid,
                                    ExactSignCache::Invalid,
                                )),
                                signal: None,
                            };
                            let mut lo = Float::with_val(1024, &q);
                            assert_eq!(lo.to_rational().unwrap(), q);
                            let mut hi = lo.clone();
                            if asin {
                                lo.asin_round(Round::Down);
                                hi.asin_round(Round::Up);
                            } else {
                                lo.atanh_round(Round::Down);
                                hi.atanh_round(Round::Up);
                            }
                            let unit = Q::from((1, Integer::from(1) << -precision));
                            let value =
                                Integer::from_str_radix(&result.approx(precision).to_string(), 10)
                                    .unwrap();
                            let center = Q::from(value) * &unit;
                            assert!(Q::from(&center - &unit) <= lo.to_rational().unwrap());
                            assert!(Q::from(&center + &unit) >= hi.to_rational().unwrap());
                            checks += 1;
                        }
                    }
                }
            }
        }
        assert_eq!(checks, 624);
    }

    #[test]
    #[cfg(feature = "serde")]
    /// Replay raw asin/atanh series tags for +/-31/256 and +/-255/256 through JSON.
    ///
    /// The inputs lie inside the function domains but span both sides of the tiny
    /// series threshold. Compare each decoded graph with native construction at
    /// five precisions, permitting two integer units for two approximations. This
    /// same-process comparison exercises current replay of legacy-shaped tags;
    /// it neither imports a historical byte fixture nor uses an independent oracle,
    /// fresh process or deterministic-serialization assertion.
    fn inverse_series_domain_survives_legacy_serialization() {
        for asin in [false, true] {
            for numerator in [-255, -31, 31, 255] {
                let input = Computable::rational(Rational::fraction(numerator, 256).unwrap());
                let expected = if asin {
                    input.clone().asin()
                } else {
                    input.clone().atanh()
                };
                let kind = if asin {
                    Approximation::PrescaledAsin(input)
                } else {
                    Approximation::PrescaledAtanh(input)
                };
                let result = Computable {
                    internal: Arc::new(Node::new(
                        kind,
                        BoundCache::Invalid,
                        ExactSignCache::Invalid,
                    )),
                    signal: None,
                };
                let encoded = serde_json::to_string(&result).unwrap();
                let decoded: Computable = serde_json::from_str(&encoded).unwrap();
                for p in [1, 0, -32, -128, -8] {
                    assert_close(decoded.clone(), expected.clone(), p, 2);
                }
            }
        }
    }

    #[test]
    /// Check raw sqrt(Square(q)) against the exact absolute value of 35 rationals.
    ///
    /// Bypass constructor folding with invalid initial facts for seven numerators
    /// and five positive denominators. Eleven requests, from precision 64 through
    /// -2048 and back to zero, must differ from |q| in output units by at most one.
    /// The intermediate square must remain uncached, witnessing fused absolute-value
    /// evaluation. Exact Rug rational arithmetic supplies the independent expected
    /// value; this is a finite accuracy/history witness, not an allocation count.
    fn sqrt_square_raw_nodes_preserve_exact_prefix_bounds_and_history() {
        use rug::{Integer, Rational as RugRational};

        let raw = |kind| Computable {
            internal: Arc::new(Node::new(
                kind,
                BoundCache::Invalid,
                ExactSignCache::Invalid,
            )),
            signal: None,
        };
        for numerator in [-65_i64, -17, -1, 0, 1, 17, 65] {
            for denominator in [1_u64, 2, 3, 16, 257] {
                let q = Rational::fraction(numerator, denominator).unwrap();
                let leaf = Computable::rational(q);
                let squared = raw(Approximation::Square(leaf.clone()));
                let value = raw(Approximation::Sqrt(squared.clone()));
                for precision in [64, 1, 0, -1, -8, -59, -128, -512, -2048, -16, 0] {
                    let actual =
                        Integer::from_str_radix(&value.approx(precision).to_string(), 10).unwrap();
                    let mut expected = RugRational::from((numerator.unsigned_abs(), denominator));
                    if precision < 0 {
                        expected *= Integer::from(1) << -precision;
                    } else {
                        expected /= Integer::from(1) << precision;
                    }
                    assert!((RugRational::from(actual) - expected).abs() <= 1);
                }
                // The fused evaluator never materializes the squared approximation.
                assert!(squared.cached().is_none());
            }
        }
    }

    #[test]
    /// Exercise fused sqrt(x^2) for x=sin(1/8)-1/2 with no retained exact sign.
    ///
    /// After native square/sqrt construction, an entry-cancelled -256 request must
    /// leave result and square caches empty. The retry must equal the absolute
    /// value of the child's retained -256 integer, while the square stays uncached.
    /// This checks child precision, fusion and publication; it does not count child
    /// calls or independently verify the sine approximation's error.
    fn sqrt_square_unresolved_sign_reuses_one_child_and_does_not_cache_aborts() {
        use std::sync::atomic::{AtomicBool, Ordering};
        let x = Computable::rational(Rational::fraction(1, 8).unwrap())
            .sin()
            .add(Computable::rational(Rational::fraction(-1, 2).unwrap()));
        assert_eq!(x.exact_sign(), None);
        let squared = x.clone().square();
        let value = squared.clone().sqrt();
        let signal = Arc::new(AtomicBool::new(true));
        let _ = value.approx_signal(&Some(signal.clone()), -256);
        assert!(value.cached().is_none());
        assert!(squared.cached().is_none());
        signal.store(false, Ordering::Relaxed);
        let actual = value.approx_signal(&Some(signal), -256);
        let (precision, child) = x.cached().expect("child approximation retained");
        assert_eq!(precision, -256);
        assert_eq!(actual, child.abs());
        assert!(squared.cached().is_none());
    }

    #[test]
    /// Check native and raw exponential schedules on rational grids and large integers.
    ///
    /// Native construction covers n/d in [-8,8] for d=3,7. Eleven integers through
    /// +/-10000 cover both native and raw PrescaledExp paths; six raw inputs near
    /// +/-1/2 cover the series boundary. The local helper checks fresh result graphs
    /// and forward/reverse precision histories against 16384-bit directed MPFR
    /// bounds, with a nearest-rounded final error comparison. This finite corpus
    /// qualifies range reduction and reuse, without a global work or memory bound.
    fn exp_constructor_and_deferred_kernel_match_directed_mpfr() {
        use rug::{Float, Integer, Rational as RugRational, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();

        /// Compare exp(input) at each requested precision using three result-graph histories.
        ///
        /// `raw` bypasses constructor reduction with a positive-sign PrescaledExp node;
        /// otherwise use native exp. Convert the exact Rational to Rug rational data,
        /// then round input and monotone exp outward at 16384 bits. That precision is
        /// chosen for this caller's e^10000 cases at absolute precision -256, not for
        /// unrestricted input magnitudes or precision requests.
        ///
        /// Build a fresh result for every request, then reuse separate results in forward
        /// and reverse order. Shared underlying constants can still have warm caches.
        /// After scaling the oracle endpoints into output units, require both absolute
        /// differences from the sample to be at most one. Integer conversion and those
        /// subtractions use nearest-rounded Float operations; this assertion is not an
        /// exact-rational containment check or a correct-rounding promise. The fixture
        /// caller registers MPFR cleanup; this helper adds no independent resource cap.
        fn check(input: Rational, raw: bool, precisions: &[Precision]) {
            // Includes e^10000 at absolute 256-bit accuracy, so 2048 relative
            // oracle bits would be insufficient for these largest inputs.
            let oracle_bits = 16_384;
            let mut numerator =
                Integer::from_str_radix(&input.numerator().to_string(), 10).unwrap();
            if input.sign() == Sign::Minus {
                numerator = -numerator;
            }
            let oracle = RugRational::from((
                numerator,
                Integer::from_str_radix(&input.denominator().to_string(), 10).unwrap(),
            ));
            let mut lower = Float::with_val_round(oracle_bits, &oracle, Round::Down).0;
            let mut upper = Float::with_val_round(oracle_bits, &oracle, Round::Up).0;
            lower.exp_round(Round::Down);
            upper.exp_round(Round::Up);
            let make = || {
                let input = Computable::rational(input.clone());
                if raw {
                    Computable {
                        internal: Arc::new(Node::new(
                            Approximation::PrescaledExp(input),
                            BoundCache::Invalid,
                            ExactSignCache::Valid(Sign::Plus),
                        )),
                        signal: None,
                    }
                } else {
                    input.exp()
                }
            };
            let compare = |value: &Computable, precision: Precision| {
                let actual = value.approx(precision);
                let actual = Float::with_val(
                    oracle_bits,
                    Integer::from_str_radix(&actual.to_string(), 10).unwrap(),
                );
                let mut low = lower.clone();
                let mut high = upper.clone();
                low >>= precision;
                high >>= precision;
                assert!(
                    Float::with_val(oracle_bits, &actual - low).abs() <= 1
                        && Float::with_val(oracle_bits, &actual - high).abs() <= 1,
                    "exp({input}), raw={raw}, precision={precision} violates one-unit bound"
                );
            };
            // Cold requests cannot be masked by a high-precision cache.
            for &precision in precisions {
                compare(&make(), precision);
            }
            let ascending = make();
            for &precision in precisions {
                compare(&ascending, precision);
            }
            let descending = make();
            for &precision in precisions.iter().rev() {
                compare(&descending, precision);
            }
        }

        let precisions = [4, 1, 0, -1, -8, -64, -256];
        for denominator in [3_u64, 7] {
            for numerator in -(8 * denominator as i64)..=8 * denominator as i64 {
                check(
                    Rational::fraction(numerator, denominator).unwrap(),
                    false,
                    &precisions,
                );
            }
        }
        for numerator in [-10_000, -4_096, -17, -7, -1, 0, 1, 7, 17, 4_096, 10_000] {
            for raw in [false, true] {
                check(Rational::new(numerator), raw, &[4, 1, -64, -256]);
            }
        }
        for numerator in [-9, -8, -7, 7, 8, 9] {
            check(
                Rational::fraction(numerator, 16).unwrap(),
                true,
                &precisions,
            );
        }
    }

    #[test]
    /// Check exp on pi, sqrt(2), pi+sqrt(2) and 1/pi at six precisions.
    ///
    /// Directed 2048-bit constants, root and arithmetic operations enclose each
    /// source; reciprocal endpoints are reversed before monotone exp is applied
    /// outward. Rebuild exp from clones of each shared source for every request.
    /// Both scaled reference endpoints must differ from the result by at most one
    /// under nearest-rounded Float subtraction. This witnesses those finite source
    /// compositions, not exact-rational containment, cache isolation or dispatch counts.
    fn exp_of_shared_and_inexact_magnitude_nodes_matches_directed_mpfr() {
        use rug::{
            Float, Integer,
            float::{Constant, Round},
        };
        crate::mpfr_test::cleanup_on_thread_exit();
        let bits = 2048;
        let pi_low = Float::with_val_round(bits, Constant::Pi, Round::Down).0;
        let pi_high = Float::with_val_round(bits, Constant::Pi, Round::Up).0;
        let mut root_low = Float::with_val(bits, 2);
        let mut root_high = root_low.clone();
        root_low.sqrt_round(Round::Down);
        root_high.sqrt_round(Round::Up);
        for (input, mut low, mut high) in [
            (Computable::pi(), pi_low.clone(), pi_high.clone()),
            (
                Computable::integer(BigInt::from(2)).sqrt(),
                root_low.clone(),
                root_high.clone(),
            ),
            (
                Computable::pi().add(Computable::integer(BigInt::from(2)).sqrt()),
                Float::with_val_round(bits, &pi_low + &root_low, Round::Down).0,
                Float::with_val_round(bits, &pi_high + &root_high, Round::Up).0,
            ),
            (
                Computable::pi().inverse(),
                Float::with_val_round(bits, 1 / &pi_high, Round::Down).0,
                Float::with_val_round(bits, 1 / &pi_low, Round::Up).0,
            ),
        ] {
            low.exp_round(Round::Down);
            high.exp_round(Round::Up);
            for precision in [4, 1, 0, -1, -64, -256] {
                let actual = input.clone().exp().approx(precision);
                let actual = Float::with_val(
                    bits,
                    Integer::from_str_radix(&actual.to_string(), 10).unwrap(),
                );
                let mut lower = low.clone();
                let mut upper = high.clone();
                lower >>= precision;
                upper >>= precision;
                assert!(
                    Float::with_val(bits, &actual - lower).abs() <= 1
                        && Float::with_val(bits, &actual - upper).abs() <= 1,
                    "composite exponential exceeds one unit at {precision}"
                );
            }
        }
    }

    #[test]
    /// Reject publication of an entry-cancelled raw exp(7/2), then retry its reduction.
    ///
    /// The stopped -128 request returns the zero placeholder and leaves no result
    /// cache. After clearing the flag, require equality with the native exp sample
    /// and a populated cache. This compares two implementation paths; zero here is
    /// an abort placeholder, not the value of exp(7/2), and no independent oracle or
    /// mid-evaluation interruption is exercised.
    fn deferred_exp_does_not_cache_an_aborted_range_check() {
        use std::sync::atomic::{AtomicBool, Ordering as AtomicOrdering};
        let input = Computable::rational(Rational::fraction(7, 2).unwrap());
        let value = input.clone().prescaled_exp();
        let stopped = Arc::new(AtomicBool::new(true));
        assert!(value.approx_signal(&Some(stopped.clone()), -128).is_zero());
        assert!(value.cached().is_none());
        stopped.store(false, AtomicOrdering::Relaxed);
        assert_eq!(
            value.approx_signal(&Some(stopped), -128),
            input.exp().approx(-128),
        );
        assert!(value.cached().is_some());
    }

    #[test]
    /// Distinguish an exact cached small binade from a small planning estimate for exp.
    ///
    /// After fact planning, 1/4 passes the cheap range filter while pi does not.
    /// The small value 1/(8*(pi+1)) has a planning exponent at most -2 but still
    /// fails that sufficient filter. False does not certify a large argument, and
    /// this fixture checks scheduling evidence without evaluating an exponential.
    fn exp_range_filter_requires_exact_cached_magnitude() {
        let small = Computable::rational(Rational::fraction(1, 4).unwrap());
        small.planning_sign_and_msd();
        assert!(small.exp_argument_is_known_small());
        assert!(!Computable::pi().exp_argument_is_known_small());
        let small_inexact = Computable::pi()
            .add(Computable::one())
            .inverse()
            .shift_left(-3);
        let (_, estimate) = small_inexact.planning_sign_and_msd();
        assert!(estimate.flatten().unwrap() <= -2);
        assert!(!small_inexact.exp_argument_is_known_small());
    }

    #[test]
    /// Check exact integer ordering through the default optional comparison entry point.
    ///
    /// Require 6>5, 5<6 and 4<6 as definite results. These distinct rational leaves
    /// exercise basic ordering; this fixture does not test equality, unresolved
    /// comparisons, cancellation, the fallback precision floor or dispatch counts.
    fn compare() {
        let six: BigInt = "6".parse().unwrap();
        let five: BigInt = "5".parse().unwrap();
        let four: BigInt = "4".parse().unwrap();
        let six = Computable::integer(six.clone());
        let five = Computable::integer(five.clone());
        let four = Computable::integer(four.clone());

        assert_eq!(six.try_compare_to(&five), Some(Ordering::Greater));
        assert_eq!(five.try_compare_to(&six), Some(Ordering::Less));
        assert_eq!(four.try_compare_to(&six), Some(Ordering::Less));
    }

    #[test]
    /// Check the filter's stored pi/e endpoint literals against 256-bit MPFR samples.
    ///
    /// Convert each binary64 endpoint exactly and require strict inclusion of the
    /// nearest-rounded pi or exp(1) reference. These are high-precision sample
    /// comparisons, not directed transcendental reference intervals. Separately
    /// check six powers of two at overflow, the largest finite power, the normal/
    /// subnormal transition, the smallest subnormal and underflow to zero; exact
    /// bit patterns qualify the threshold builder at those boundaries.
    fn binary64_filter_constant_enclosures_cover_mpfr_values() {
        use rug::{Float, float::Constant};
        crate::mpfr_test::cleanup_on_thread_exit();

        let pi = Float::with_val(256, Constant::Pi);
        let pi_lower = Float::with_val(256, f64::from_bits(0x4009_21fb_5444_2d17));
        let pi_upper = Float::with_val(256, f64::from_bits(0x4009_21fb_5444_2d19));
        assert!(pi_lower < pi && pi < pi_upper);

        let e = Float::with_val(256, 1).exp();
        let e_lower = Float::with_val(256, f64::from_bits(0x4005_bf0a_8b14_5768));
        let e_upper = Float::with_val(256, f64::from_bits(0x4005_bf0a_8b14_576a));
        assert!(e_lower < e && e < e_upper);

        assert_eq!(Binary64Interval::power_of_two(1_024), f64::INFINITY);
        assert_eq!(
            Binary64Interval::power_of_two(1_023).to_bits(),
            0x7fe0_0000_0000_0000
        );
        assert_eq!(
            Binary64Interval::power_of_two(-1_022).to_bits(),
            1_u64 << 52
        );
        assert_eq!(
            Binary64Interval::power_of_two(-1_023).to_bits(),
            1_u64 << 51
        );
        assert_eq!(Binary64Interval::power_of_two(-1_074).to_bits(), 1);
        assert_eq!(Binary64Interval::power_of_two(-1_075).to_bits(), 0);
    }

    #[test]
    /// Exercise raw square-root evaluation across seed thresholds, scales and near-squares.
    ///
    /// Bypass constructor folding with a fresh Sqrt node and invalid facts for each
    /// request. Use n*2^e for n=2,3,5,17 and seven e values from -601 through 601,
    /// at 21 precisions computed as e/2 minus a digit count (integer division
    /// truncates toward zero). Also test n^2+delta*2^-256 for n=1,2,17 and
    /// delta=-1,0,1 at ten precisions. These produce 678 output comparisons.
    ///
    /// The helper closure encloses the exact rational and its root with directed
    /// 2048-bit MPFR operations. It scales both endpoints into output units and
    /// checks distances at most one using nearest-rounded Float subtraction. This
    /// is not an exact rational containment assertion or a correct-rounding test,
    /// and does not count seed dispatches or establish arbitrary-scale resource bounds.
    fn demand_sized_sqrt_seeds_match_directed_mpfr() {
        use rug::{Float, Integer, Rational as RugRational, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();

        let check = |numerator: BigInt, denominator: BigUint, precisions: &[i32]| {
            let exact = Rational::from_bigint_fraction(numerator.clone(), denominator.clone())
                .expect("positive denominator");
            let oracle = RugRational::from((
                Integer::from_str_radix(&numerator.to_string(), 10).unwrap(),
                Integer::from_str_radix(&denominator.to_string(), 10).unwrap(),
            ));
            let mut lower = Float::with_val_round(2_048, &oracle, Round::Down).0;
            let mut upper = Float::with_val_round(2_048, &oracle, Round::Up).0;
            lower.sqrt_round(Round::Down);
            upper.sqrt_round(Round::Up);
            for &precision in precisions {
                // Bypass symbolic square folding to exercise the numeric seed,
                // including exact squares and values near a rounding boundary.
                let root = Computable {
                    internal: Arc::new(Node::new(
                        Approximation::Sqrt(Computable::rational(exact.clone())),
                        BoundCache::Invalid,
                        ExactSignCache::Invalid,
                    )),
                    signal: None,
                };
                let actual = root.approx(precision);
                let actual = Float::with_val(
                    2_048,
                    Integer::from_str_radix(&actual.to_string(), 10).unwrap(),
                );
                let mut low = lower.clone();
                let mut high = upper.clone();
                low >>= precision;
                high >>= precision;
                assert!(
                    Float::with_val(2_048, &actual - low).abs() <= 1
                        && Float::with_val(2_048, &actual - high).abs() <= 1,
                    "sqrt({exact:?}) exceeds one ulp at precision {precision}"
                );
            }
        };

        for exponent in [-601_i32, -600, -80, 0, 80, 600, 601] {
            let precisions = [
                0, 1, 16, 32, 56, 57, 58, 59, 60, 61, 63, 64, 95, 96, 97, 128, 139, 140, 141, 256,
                1_024,
            ]
            .map(|digits| exponent / 2 - digits);
            for n in [2_u32, 3, 5, 17] {
                let mut numerator = BigInt::from(n);
                let mut denominator = BigUint::one();
                if exponent >= 0 {
                    numerator <<= exponent as usize;
                } else {
                    denominator <<= (-exponent) as usize;
                }
                check(numerator, denominator, &precisions);
            }
        }
        let denominator = BigUint::one() << 256_usize;
        for n in [1_u32, 2, 17] {
            for delta in [-1_i32, 0, 1] {
                let numerator = (BigInt::from(n * n) << 256_usize) + delta;
                check(
                    numerator,
                    denominator.clone(),
                    &[0, -16, -56, -59, -60, -64, -96, -128, -140, -256],
                );
            }
        }
    }

    #[test]
    /// Compare retained nonnegative roots of degrees 3 through the native maximum with MPFR.
    ///
    /// For each degree, cover four positive integers at eight precisions, five
    /// positive fractions at six precisions and four dyadic scales through 2^+/-2048
    /// at four precisions. The integer cases also assert the retained NthRoot tag
    /// and stored degree. Requests reuse each root, rather than rebuilding for every
    /// precision; the current maximum nine gives 546 approximation comparisons.
    ///
    /// MPFR precision includes 256 guard bits and, for large dyadics, the root's
    /// magnitude. Division, root evaluation and the final integer reference use
    /// nearest rounding. Permit a difference of one integer output unit from that
    /// reference; this is not directed endpoint containment or correct rounding of
    /// the exact root. Negative inputs, invalid degrees and extreme i32 precision
    /// fallbacks are outside this fixture.
    fn direct_nth_root_approximations_match_mpfr() {
        use rug::{Float, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();

        for degree in 3_u32..=Computable::MAX_DIRECT_NTH_ROOT_DEGREE {
            for radicand in [2_i64, 3, 17, 257] {
                let root = Computable::integer(BigInt::from(radicand)).nth_root(degree);
                assert!(matches!(
                    &root.internal.approximation,
                    Approximation::NthRoot(_, stored_degree) if *stored_degree == degree
                ));
                for precision in [4_i32, 0, -1, -7, -31, -64, -255, -1_024] {
                    let actual = root.approx(precision);
                    let oracle_precision = u32::try_from(precision.saturating_neg())
                        .unwrap_or_default()
                        .saturating_add(256);
                    let mut oracle = Float::with_val(oracle_precision, radicand).root(degree);
                    oracle <<= precision.saturating_neg();
                    let expected = oracle
                        .to_integer_round(Round::Nearest)
                        .expect("finite positive nth-root oracle")
                        .0
                        .to_string()
                        .parse::<BigInt>()
                        .expect("MPFR integer parses as BigInt");
                    let error = (&actual - expected).abs();
                    assert!(
                        error <= BigInt::one(),
                        "root({radicand}, {degree}) at {precision} differs by {error} ulps"
                    );
                }
            }

            for (numerator, denominator) in [(1_i64, 257_u64), (1, 3), (2, 3), (17, 19), (257, 3)] {
                let root =
                    Computable::rational(Rational::fraction(numerator, denominator).unwrap())
                        .nth_root(degree);
                for precision in [4_i32, 0, -7, -31, -128, -511] {
                    let actual = root.approx(precision);
                    let oracle_precision = u32::try_from(precision.saturating_neg())
                        .unwrap_or_default()
                        .saturating_add(256);
                    let mut oracle = Float::with_val(oracle_precision, numerator);
                    oracle /= denominator;
                    oracle.root_mut(degree);
                    oracle <<= precision.saturating_neg();
                    let expected = oracle
                        .to_integer_round(Round::Nearest)
                        .expect("finite positive rational nth-root oracle")
                        .0
                        .to_string()
                        .parse::<BigInt>()
                        .expect("MPFR integer parses as BigInt");
                    let error = (&actual - expected).abs();
                    assert!(
                        error <= BigInt::one(),
                        "root({numerator}/{denominator}, {degree}) at {precision} differs by {error} ulps"
                    );
                }
            }

            for exponent in [-2_048_i32, -257, 257, 2_048] {
                let radicand = if exponent >= 0 {
                    Rational::from_bigint(BigInt::one() << exponent as usize)
                } else {
                    Rational::from_bigint_fraction(
                        BigInt::one(),
                        BigUint::one() << exponent.unsigned_abs() as usize,
                    )
                    .unwrap()
                };
                let root = Computable::rational(radicand).nth_root(degree);
                for precision in [32_i32, 0, -127, -1_024] {
                    let actual = root.approx(precision);
                    let oracle_precision = u32::try_from(precision.saturating_neg())
                        .unwrap_or_default()
                        .saturating_add(exponent.max(0) as u32 / degree)
                        .saturating_add(256);
                    let mut oracle = Float::with_val(oracle_precision, 1);
                    if exponent >= 0 {
                        oracle <<= exponent as u32;
                    } else {
                        oracle >>= exponent.unsigned_abs();
                    }
                    oracle.root_mut(degree);
                    oracle <<= precision.saturating_neg();
                    let expected = oracle
                        .to_integer_round(Round::Nearest)
                        .expect("finite dyadic nth-root oracle")
                        .0
                        .to_string()
                        .parse::<BigInt>()
                        .expect("MPFR integer parses as BigInt");
                    let error = (&actual - expected).abs();
                    assert!(
                        error <= BigInt::one(),
                        "root(2^{exponent}, {degree}) at {precision} differs by {error} ulps"
                    );
                }
            }
        }
    }

    /// Build the retained native nth root of an exact positive fixture fraction.
    ///
    /// Callers supply numerator>0, denominator>0 and degree in the native 3..=9
    /// range. Fraction construction is exact and unwraps validation; the native
    /// root constructor has a debug degree assertion, not a typed admission result.
    /// This helper neither proves the caller's domain nor bounds later evaluation.
    fn positive_rational_nth_root(numerator: i64, denominator: u64, degree: u32) -> Computable {
        Computable::rational(Rational::fraction(numerator, denominator).unwrap()).nth_root(degree)
    }

    #[test]
    /// Qualify three retained radical zero identities and their separation thresholds.
    ///
    /// The cases encode 3*sqrt(cbrt(5)-cbrt(4))=cbrt(2)+cbrt(20)-cbrt(25),
    /// cbrt(cbrt(2)-1)=cbrt(1/9)-cbrt(2/9)+cbrt(4/9), and, for u=root_5(2),
    /// cbrt(7+u-5*u^3)=1+u-u^2. Roots use the admitted nonnegative real branch.
    ///
    /// Require metadata exponents 85, 376 and 70 respectively. Floor zero must
    /// remain unresolved; floor -2048 must certify zero with a retained sample of
    /// magnitude at most one and precision coarser than -512. The exact identities
    /// and separation argument justify zero, not numerical smallness alone. This
    /// fixture asserts specific metadata and stopping evidence, not a universal
    /// algebraic decision procedure, work budget or dispatch trace.
    fn algebraic_separation_bounds_certify_archived_radical_identities() {
        let cbrt2 = positive_rational_nth_root(2, 1, 3);
        let cbrt4 = positive_rational_nth_root(4, 1, 3);
        let cbrt5 = positive_rational_nth_root(5, 1, 3);
        let cbrt20 = positive_rational_nth_root(20, 1, 3);
        let cbrt25 = positive_rational_nth_root(25, 1, 3);
        let first = cbrt5
            .add(cbrt4.negate())
            .sqrt()
            .multiply(Computable::integer(BigInt::from(3_u8)))
            .add(cbrt2.add(cbrt20).add(cbrt25.negate()).negate());

        let second_left = positive_rational_nth_root(2, 1, 3)
            .add(Computable::integer(BigInt::from(-1_i8)))
            .nth_root(3);
        let second_right = positive_rational_nth_root(1, 9, 3)
            .add(positive_rational_nth_root(2, 9, 3).negate())
            .add(positive_rational_nth_root(4, 9, 3));
        let second = second_left.add(second_right.negate());

        let fifth2 = positive_rational_nth_root(2, 1, 5);
        let c10_inner = Computable::integer(BigInt::from(7_u8))
            .add(fifth2.clone())
            .add(
                positive_rational_nth_root(8, 1, 5)
                    .multiply(Computable::integer(BigInt::from(-5_i8))),
            );
        let c10 = c10_inner
            .nth_root(3)
            .add(positive_rational_nth_root(4, 1, 5))
            .add(fifth2.negate())
            .add(Computable::integer(BigInt::from(-1_i8)));

        for (name, expected_bound, value) in [
            ("ramanujan-1", 85_u64, first),
            ("ramanujan-2", 376, second),
            ("c10", 70, c10),
        ] {
            let bound = value
                .algebraic_separation_bound_bits()
                .unwrap_or_else(|| panic!("{name} should have bounded algebraic metadata"));
            assert_eq!(bound, expected_bound);
            assert!(
                bound <= 2_046,
                "{name} bound {bound} should fit the public floor"
            );
            assert_eq!(
                value.sign_until(0),
                None,
                "{name} should need exact certification"
            );
            assert_eq!(
                value.sign_until(-2_048),
                Some(RealSign::Zero),
                "{name} should certify exact zero"
            );
            let (precision, approximation) = value
                .internal
                .cache_snapshot()
                .expect("zero certificate retains its final approximation");
            assert!(approximation.abs() <= BigInt::one());
            assert!(
                precision > -512,
                "{name} should stop at its separation threshold, got {precision}"
            );
        }
    }

    #[test]
    /// Check exact root-power reconstruction and tiny signed perturbations on a fixed grid.
    ///
    /// For native degrees 3..=9 and five positive fractions a/b with a<=17,b<=256,
    /// build the public Real root, multiply degree copies and subtract its source.
    /// Require the folded identity's separation exponent B to satisfy
    /// B<=8*n*(n+1)+(n-1) and B+2<=1024, then certify zero at floor -1024.
    /// Fresh identities shifted by +/-2^-600 must not certify zero at floor -64
    /// and must have the corresponding sign at -1024. The first assertion only
    /// excludes Zero; it does not require Unknown or check the sign at that floor.
    /// Despite the name, this is deterministic finite coverage, not randomized fuzzing.
    fn fractional_root_reconstruction_fuzz_precision_and_nonzero_controls() {
        for degree in 3..=Computable::MAX_DIRECT_NTH_ROOT_DEGREE {
            for (numerator, denominator) in [(1, 92), (1, 129), (1, 256), (17, 255), (17, 256)] {
                let identity = || {
                    let radicand =
                        crate::Real::new(Rational::fraction(numerator, denominator).unwrap());
                    let root = radicand.clone().root_n(degree).unwrap();
                    ((0..degree).fold(crate::Real::one(), |product, _| product * root.clone())
                        - radicand)
                        .fold()
                };
                let zero = identity();
                let bound = zero.algebraic_separation_bound_bits().unwrap();
                // A shared degree-n root of a/b, a <= 17 and b <= 256,
                // has denominator/conjugate log bounds <= 8. Multiplying n
                // copies and subtracting a/b gives this norm-separation bound.
                let worst_bound =
                    8 * u64::from(degree) * u64::from(degree + 1) + u64::from(degree - 1);
                assert!(
                    bound <= worst_bound && bound + 2 <= 1_024,
                    "{numerator}/{denominator}, degree={degree}, bound={bound}"
                );
                assert_eq!(zero.sign_until(-1_024), Some(RealSign::Zero));
                for (sign, expected) in [(-1, RealSign::Negative), (1, RealSign::Positive)] {
                    let delta = Rational::from_bigint_fraction(
                        BigInt::from(sign),
                        BigUint::one() << 600_usize,
                    )
                    .unwrap();
                    let nonzero = identity().add(Computable::rational(delta));
                    assert_ne!(nonzero.sign_until(-64), Some(RealSign::Zero));
                    assert_eq!(
                        nonzero.sign_until(-1_024),
                        Some(expected),
                        "{numerator}/{denominator}, degree={degree}, perturbation={sign}"
                    );
                }
            }
        }
    }

    #[test]
    /// Check dependent radical recipes, nonzero controls and a reciprocal identity.
    ///
    /// For each degree n=3..=9, compare 2*root_n(2)^(n-1)*root_n(3) with
    /// root_n(3*2^(2*n-1)). Perturb the shared identity by +/-2^-256 and require
    /// the corresponding signs at -512; then certify the identity as zero at its
    /// computed separation floor -(B+2). Also require root_5(17)^-1*root_5(17)-1
    /// to certify zero and pi-3 to decline algebraic separation metadata.
    /// These assertions exercise dependency consumption; they do not inspect a
    /// minimal field basis, generator count or the dispatch path used for each proof.
    fn algebraic_generator_dependencies_and_perturbations_are_exact() {
        let dyadic = |power: usize| {
            Rational::from_bigint_fraction(BigInt::one(), BigUint::one() << power).unwrap()
        };

        for degree in 3_u32..=Computable::MAX_DIRECT_NTH_ROOT_DEGREE {
            let first = Computable::rational(Rational::new(2)).nth_root(degree);
            let second = Computable::rational(Rational::new(3)).nth_root(degree);
            let mut radicand = Rational::one();
            let mut expected = Computable::one();
            for _ in 0..degree.saturating_sub(1) {
                radicand *= Rational::new(2);
                expected = expected.multiply(first.clone());
            }
            radicand *= Rational::new(3);
            expected = expected.multiply(second);
            for _ in 0..degree {
                radicand *= Rational::new(2);
            }
            expected = expected.multiply(Computable::rational(Rational::new(2)));

            let dependent = Computable::rational(radicand).nth_root(degree);
            let identity = expected.add(dependent.negate());
            let positive = identity.clone().add(Computable::rational(dyadic(256)));
            let negative = identity
                .clone()
                .add(Computable::rational(dyadic(256).neg()));

            assert_eq!(positive.sign_until(-512), Some(RealSign::Positive));
            assert_eq!(negative.sign_until(-512), Some(RealSign::Negative));
            let bound = identity
                .algebraic_separation_bound_bits()
                .expect("generated radical identity should have a finite bound");
            let floor = -i32::try_from(bound + 2).expect("bounded test precision");
            assert_eq!(
                identity.sign_until(floor),
                Some(RealSign::Zero),
                "degree {degree}, bound {bound}"
            );
        }

        let root = Computable::rational(Rational::new(17)).nth_root(5);
        let reciprocal_identity = root
            .clone()
            .inverse()
            .multiply(root)
            .add(Computable::integer(BigInt::from(-1_i8)));
        assert_eq!(reciprocal_identity.sign_until(-512), Some(RealSign::Zero));

        assert!(
            Computable::pi()
                .add(Computable::rational(Rational::new(-3)))
                .algebraic_separation_bound_bits()
                .is_none()
        );
    }

    #[test]
    /// Check generator-count and traversal-visit refusals in optional separation metadata.
    ///
    /// Sixteen distinct prime square roots must fit the generator and product-degree
    /// limits. Inserting a seventeenth into a disposable clone must return None;
    /// this does not assert rollback of the mutated clone. A raw chain of 257
    /// negations must also decline the 256-visit metadata traversal. Neither result
    /// is a zero proof or typed total-resource exhaustion. The fixture does not
    /// independently cross the product-degree, coefficient/log or memory limits.
    fn algebraic_separation_resource_caps_fail_closed() {
        let primes = [
            2_i64, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59,
        ];
        let mut metadata = AlgebraicSeparation::rational(&Rational::one()).expect("unit metadata");
        for prime in &primes[..AlgebraicSeparation::MAX_GENERATORS] {
            let root = Computable::rational(Rational::new(*prime)).sqrt();
            metadata
                .insert_generator(root, 2)
                .expect("sixteen quadratic generators fit both caps");
        }
        assert_eq!(
            metadata.generators.len(),
            AlgebraicSeparation::MAX_GENERATORS
        );
        assert!(
            metadata
                .clone()
                .insert_generator(Computable::rational(Rational::new(primes[16])).sqrt(), 2,)
                .is_none(),
            "a seventeenth generator must fail closed"
        );

        let mut too_deep = Computable::one();
        for _ in 0..257 {
            too_deep = Computable {
                internal: Arc::new(Node::new(
                    Approximation::Negate(too_deep),
                    BoundCache::Invalid,
                    ExactSignCache::Invalid,
                )),
                signal: None,
            };
        }
        assert!(too_deep.algebraic_separation_bound_bits().is_none());
    }

    #[test]
    /// Check binary64 sign filtering at caller floors and on a deterministic expression corpus.
    ///
    /// Require pi-103993/33102 to decline at floor zero and prove positive at -64;
    /// pi^2-(29/21)*e must prove positive at zero. Three arithmetic/linear-form
    /// wrappers must agree with separated -256 samples. A 40-product expression
    /// must decline the fixed-visit filter.
    ///
    /// A fixed wrapping generator supplies 10000 rational forms a*pi+b*e+c with
    /// numerators in [-200,200] and denominators 1..=97. At floors 0,-16,-64,
    /// compare only successful filter results with the native -256 sample's sign;
    /// nonzero decisions also require sample magnitude above one. Declines are
    /// skipped, no success count is asserted, and a zero sample alone is not an
    /// independent zero certificate. This is finite consistency coverage using the
    /// native approximation path, not an independent oracle for every generated form.
    fn binary64_filter_respects_floor_and_matches_fine_certified_signs() {
        let near_pi = Computable::pi().add(Computable::rational(
            -Rational::fraction(103_993, 33_102).unwrap(),
        ));
        assert_eq!(near_pi.binary64_filter_sign_until(0), None);
        assert_eq!(near_pi.binary64_filter_sign_until(-64), Some(Sign::Plus));

        let matrix_like = Computable::pi().square().add(
            Computable::e().multiply(Computable::rational(-Rational::fraction(29, 21).unwrap())),
        );
        assert_eq!(matrix_like.binary64_filter_sign_until(0), Some(Sign::Plus));

        let supported_wrappers = [
            Computable::pi()
                .add(Computable::one())
                .inverse()
                .shift_left(4)
                .negate(),
            Computable::e()
                .add(Computable::rational(Rational::new(-3)))
                .square(),
            Computable::linear_combination3(
                [Computable::pi(), Computable::e(), Computable::one()],
                [
                    Rational::new(2),
                    Rational::new(-1),
                    Rational::fraction(1, 3).unwrap(),
                ],
            ),
        ];
        for (index, value) in supported_wrappers.into_iter().enumerate() {
            let filtered = value
                .binary64_filter_sign_until(-64)
                .unwrap_or_else(|| panic!("supported wrapper {index} should be separated"));
            let approximation = value.approx(-256);
            assert!(approximation.abs() > BigInt::one());
            assert_eq!(filtered, approximation.sign());
        }

        let mut over_budget = Computable::e();
        for _ in 0..40 {
            over_budget = over_budget.multiply(Computable::pi());
        }
        assert_eq!(over_budget.binary64_filter_sign_until(0), None);

        let mut state = 0x7d31_9a5b_4c27_18e3_u64;
        for _ in 0..10_000 {
            let mut next = || {
                state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                state
            };
            let coefficient = |bits: u64, denominator_bits: u64| {
                let numerator = i64::try_from(bits % 401).unwrap() - 200;
                let denominator = denominator_bits % 97 + 1;
                Rational::fraction(numerator, denominator).unwrap()
            };
            let a = coefficient(next(), next());
            let b = coefficient(next(), next());
            let c = coefficient(next(), next());
            let value = Computable::pi()
                .multiply(Computable::rational(a))
                .add(Computable::e().multiply(Computable::rational(b)))
                .add(Computable::rational(c));

            for floor in [0, -16, -64] {
                let Some(filtered) = value.binary64_filter_sign_until(floor) else {
                    continue;
                };
                let approximation = value.approx(-256);
                assert!(
                    approximation.abs() > BigInt::one() || filtered == Sign::NoSign,
                    "fine approximation should separate every filtered nonzero value"
                );
                assert_eq!(filtered, approximation.sign());
            }
        }
    }

    #[test]
    /// Check signed integer comparison at absolute-tolerance exponent zero.
    ///
    /// Require 6>5, 4<6 and 5=5. Exact rational leaves supply these decisions;
    /// this does not make Equal from a general approximate comparison an exact
    /// equality certificate or test comparison of absolute magnitudes.
    fn bigger() {
        let six: BigInt = "6".parse().unwrap();
        let five: BigInt = "5".parse().unwrap();
        let four: BigInt = "4".parse().unwrap();
        let a = Computable::integer(six.clone());
        let b = Computable::integer(five.clone());
        assert_eq!(a.compare_absolute(&b, 0), Ordering::Greater);
        let c = Computable::integer(four.clone());
        assert_eq!(c.compare_absolute(&a, 0), Ordering::Less);
        assert_eq!(b.compare_absolute(&b, 0), Ordering::Equal);
    }

    #[test]
    /// Check that the floor-shift helper maps integer two to one at exponent -1.
    ///
    /// This exactly divisible positive case does not exercise negative rounding,
    /// large shifts, overflow planning or allocation limits.
    fn shifted() {
        let one = BigInt::one();
        let two = &one + &one;
        assert_eq!(one, shift(two, -1));
    }

    #[test]
    /// Check integer nine at binary precision exponents 0,1,2,3 without a node cache.
    ///
    /// The expected integers are 9,5,2,1, including the positive half-way tie 9/2
    /// rounded upward. Direct integer evaluation must leave the numerical cache
    /// empty; these literals do not impose correct rounding on generic expressions.
    fn prec() {
        let nine: BigInt = "9".parse().unwrap();
        let five: BigInt = "5".parse().unwrap();
        let two: BigInt = "2".parse().unwrap();
        let one = BigInt::one();
        let a = Computable::integer(nine.clone());
        assert_eq!(nine, a.approx(0));
        assert_eq!(five, a.approx(1));
        assert_eq!(two, a.approx(2));
        assert_eq!(one, a.approx(3));
        assert!(a.internal.cache_snapshot().is_none());
    }

    #[test]
    /// Check fixed pi samples and retention of the finest requested precision.
    ///
    /// Require 402 at -7, then 3,6,13 at 0,-1,-2, with a shared cache no coarser
    /// than -7. Prior tests may already have warmed the process-wide constant;
    /// this is a literal/reuse witness, not an isolated cold-cache test.
    fn prec_pi() {
        let three: BigInt = "3".parse().unwrap();
        let six: BigInt = "6".parse().unwrap();
        let thirteen: BigInt = "13".parse().unwrap();
        let four_zero_two: BigInt = "402".parse().unwrap();
        let a = Computable::pi();
        assert_eq!(four_zero_two, a.approx(-7));
        assert_eq!(three, a.approx(0));
        assert_eq!(six, a.approx(-1));
        assert_eq!(thirteen, a.approx(-2));
        assert!(a.cached().is_some_and(|(precision, _)| precision <= -7));
    }

    #[test]
    /// Keep rational zero/one on Int(0) and One with immediate zero/sign facts.
    ///
    /// Require Zero/NonZero and exact zero/positive signs without requesting digits.
    /// The fixture asserts representation and facts, not a dispatch count or an
    /// allocation bound for the constructor.
    fn rational_zero_and_one_use_dedicated_nodes() {
        let zero = Computable::rational(Rational::zero());
        let one = Computable::rational(Rational::one());

        // These identities are pervasive in higher-level constructors. Keep
        // them on the dedicated nodes so structural facts are available without
        // forcing the generic Ratio approximation path.
        assert!(
            matches!(&zero.internal.approximation, Approximation::Int(value) if value.is_zero())
        );
        assert!(matches!(&one.internal.approximation, Approximation::One));
        assert_eq!(zero.zero_status(), ZeroKnowledge::Zero);
        assert_eq!(one.zero_status(), ZeroKnowledge::NonZero);
        assert_eq!(zero.exact_sign(), Some(Sign::NoSign));
        assert_eq!(one.exact_sign(), Some(Sign::Plus));
    }

    #[test]
    /// Check that cloning pi+1 shares the same Arc-backed expression node.
    ///
    /// Both wrappers must return the same -32 sample. Pointer identity witnesses
    /// this clone's sharing, not mathematical equality of independently allocated
    /// graphs or immutability of the node's interior caches.
    fn clones_share_immutable_expression_nodes() {
        let value = Computable::pi().add(Computable::one());
        let clone = value.clone();

        assert!(Arc::ptr_eq(&value.internal, &clone.internal));
        assert_eq!(value.approx(-32), clone.approx(-32));
    }

    #[test]
    /// Check exact root binades for 2,3,5,7 and their reciprocals.
    ///
    /// Wrap each rational with the retained square-root constructor and require the
    /// expected most-significant-bit exponent with exact_msd=true. Reciprocal cases
    /// include negative odd radicand exponents, where halving needs floor division.
    /// These eight fact assertions do not request numerical approximations.
    fn rational_square_roots_retain_exact_magnitude_facts() {
        // Include negative odd exponents: truncating division would place
        // sqrt(1/2) in the binade starting at one instead of one half.
        for (numerator, denominator, msd) in [
            (2, 1, 0),
            (3, 1, 0),
            (5, 1, 1),
            (7, 1, 1),
            (1, 2, -1),
            (1, 3, -1),
            (1, 5, -2),
            (1, 7, -2),
        ] {
            let radicand = Rational::fraction(numerator, denominator).unwrap();
            let root = Computable::sqrt_squarefree_rational(radicand);
            assert_eq!(
                root.structural_facts().magnitude,
                Some(MagnitudeBits {
                    msd,
                    exact_msd: true
                }),
                "sqrt({numerator}/{denominator})",
            );
        }
    }

    #[test]
    /// Compile-check Send and Sync for Computable, Rational and Real.
    ///
    /// Instantiate the local trait-bound helper for all three types. Successful
    /// compilation establishes those Rust trait bounds, not numerical cache
    /// correctness under every thread interleaving.
    fn computable_is_send_and_sync() {
        /// Require both thread-transfer and shared-reference thread-safety traits for T.
        ///
        /// The empty body makes this a compile-time bound witness for the enclosing
        /// test's three scalar types; it performs no runtime concurrency exercise.
        fn assert_send_sync<T: Send + Sync>() {}

        assert_send_sync::<Computable>();
        assert_send_sync::<Rational>();
        assert_send_sync::<crate::Real>();
    }

    #[test]
    /// Refine six clones of exp(sin(7*pi/3)) concurrently through precision -192.
    ///
    /// Compare each result with a rescaled -192 sample from a separately constructed
    /// expression, allowing one integer unit. After joining all scoped workers,
    /// require the shared result cache to be at least as fine as -192. Shared
    /// constants may already be warm. This finite schedule uses the native evaluator
    /// as its reference and does not prove race freedom or independent error bounds.
    fn cloned_expression_can_be_refined_concurrently() {
        let expression = || {
            Computable::pi()
                .multiply(Computable::rational(Rational::fraction(7, 3).unwrap()))
                .sin()
                .exp()
        };
        let expected = expression().approx(-192);
        let value = expression();

        std::thread::scope(|scope| {
            for precision in [-32, -64, -96, -128, -160, -192] {
                let clone = value.clone();
                let expected = expected.clone();
                scope.spawn(move || {
                    let actual = clone.approx(precision);
                    let expected = scale(expected, -192 - precision);
                    assert!((actual - expected).abs() <= BigInt::one());
                });
            }
        });

        assert!(matches!(value.internal.cache_snapshot(), Some((p, _)) if p <= -192));
    }

    #[test]
    /// Leave an entry-cancelled atan(1/5) request unpublished in its node cache.
    ///
    /// Use the integral-atan recipe with an already-set explicit flag at -128.
    /// The returned placeholder is discarded. No clone reads it and no retry or
    /// mid-evaluation cancellation is exercised by this fixture.
    fn aborted_approximation_is_not_shared_through_cache() {
        use std::sync::atomic::AtomicBool;

        let value = Computable::prescaled_atan(BigInt::from(5));
        let signal = Some(Arc::new(AtomicBool::new(true)));
        let _ = value.approx_signal(&signal, -128);

        assert!(value.internal.cache_snapshot().is_none());
    }

    #[test]
    /// Enforce inline layout ceilings for five native representation types on this target.
    ///
    /// Require Computable<=16, Approximation<=40, Node<=56, BoundCache<=12 and
    /// ExactSignCache<=1 bytes. These size_of checks exclude heap allocations,
    /// shared graph retention and allocator overhead; they are neither whole-object
    /// memory measurements nor stable cross-platform ABI guarantees.
    fn layout_sizes() {
        assert!(
            size_of::<Computable>() <= 16,
            "Computable grew to {} bytes",
            size_of::<Computable>()
        );
        assert!(
            size_of::<Approximation>() <= 40,
            "Approximation grew to {} bytes",
            size_of::<Approximation>()
        );
        assert!(
            size_of::<Node>() <= 56,
            "shared expression node grew to {} bytes",
            size_of::<Node>()
        );
        assert!(
            size_of::<BoundCache>() <= 12,
            "BoundCache grew to {} bytes",
            size_of::<BoundCache>()
        );
        assert!(
            size_of::<ExactSignCache>() <= 1,
            "ExactSignCache grew to {} bytes",
            size_of::<ExactSignCache>()
        );
    }

    #[test]
    /// Qualify certified sinc/cosc continuations on 135 fixed and generated dyadic inputs.
    ///
    /// Seven explicit cases include zero, +/-1/2 and +/-639/1024; a fixed xorshift
    /// sequence adds 128 values n/1024 with -500<=n<=500. Both constructors must
    /// accept every case. Nine reused precision requests through -1024 compare with
    /// nearest-rounded MPFR references within one integer unit, totaling 2430
    /// comparisons. At zero use the analytic limits sinc(0)=1 and cosc(0)=1/2.
    /// These are rounded sample comparisons, not directed error enclosures.
    ///
    /// Also require sinc to decline input one and preserve the exact Arc identity of
    /// an attached, unset abort flag for input 1/2. This checks signal transport,
    /// not cancellation responsiveness. The finite corpus is deterministic and does
    /// not cover every input accepted by the sufficient small-angle predicate.
    fn certified_small_angle_quotients_match_mpfr() {
        use rug::{Float, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();

        /// Round a finite MPFR reference scaled by 2^-precision to a BigInt.
        ///
        /// Use saturating negation for the shift and MPFR nearest integer rounding,
        /// then convert through decimal text. The caller's small fixture precisions
        /// avoid saturation. Nonfinite references or failed integer parsing panic;
        /// this returns one rounded sample, not a directed interval or error receipt.
        fn rounded_scaled(mut value: Float, precision: Precision) -> BigInt {
            value <<= precision.saturating_neg();
            value
                .to_integer_round(Round::Nearest)
                .expect("finite small-angle oracle")
                .0
                .to_string()
                .parse()
                .expect("MPFR integer parses as BigInt")
        }

        let mut state = 0x6a09_e667_f3bc_c909_u64;
        let mut inputs = vec![
            (0_i64, 1_u64),
            (-1, 2),
            (1, 2),
            (-255, 512),
            (255, 512),
            (-639, 1_024),
            (639, 1_024),
        ];
        for _ in 0..128 {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            let numerator = i64::try_from(state % 1_001).unwrap() - 500;
            inputs.push((numerator, 1_024));
        }

        for (numerator, denominator) in inputs {
            let argument = Computable::rational(
                Rational::fraction(numerator, denominator).expect("nonzero denominator"),
            );
            let sinc = argument
                .clone()
                .sinc_small_if_certified()
                .expect("test input is within the certified small-angle window");
            let cosc = argument
                .cosc_small_if_certified()
                .expect("test input is within the certified small-angle window");

            for precision in [4_i32, 1, 0, -1, -7, -31, -128, -511, -1_024] {
                let oracle_precision = precision
                    .saturating_neg()
                    .unsigned_abs()
                    .saturating_add(256);
                let mut x = Float::with_val(oracle_precision, numerator);
                x /= denominator;

                let sinc_oracle = if numerator == 0 {
                    Float::with_val(oracle_precision, 1)
                } else {
                    let mut value = x.clone().sin();
                    value /= &x;
                    value
                };
                let cosc_oracle = if numerator == 0 {
                    Float::with_val(oracle_precision, 0.5)
                } else {
                    let mut value = Float::with_val(oracle_precision, 1);
                    value -= x.clone().cos();
                    let mut square = x.clone();
                    square.square_mut();
                    value /= square;
                    value
                };

                let expected_sinc = rounded_scaled(sinc_oracle, precision);
                let expected_cosc = rounded_scaled(cosc_oracle, precision);
                let sinc_error = (sinc.approx(precision) - expected_sinc).abs();
                let cosc_error = (cosc.approx(precision) - expected_cosc).abs();
                assert!(
                    sinc_error <= BigInt::one(),
                    "sinc({numerator}/{denominator}) at {precision} differs by {sinc_error} ulps"
                );
                assert!(
                    cosc_error <= BigInt::one(),
                    "cosc({numerator}/{denominator}) at {precision} differs by {cosc_error} ulps"
                );
            }
        }

        assert!(
            Computable::rational(Rational::new(1))
                .sinc_small_if_certified()
                .is_none(),
            "the local series must reject an uncertified large argument"
        );

        use std::sync::{Arc, atomic::AtomicBool};
        let signal = Arc::new(AtomicBool::new(false));
        let mut signaled = Computable::rational(Rational::fraction(1, 2).unwrap());
        signaled.abort(Arc::clone(&signal));
        let continued = signaled
            .sinc_small_if_certified()
            .expect("a signaled small input remains certified");
        assert!(
            continued
                .signal
                .as_ref()
                .is_some_and(|attached| Arc::ptr_eq(attached, &signal)),
            "the removable quotient must retain its caller's abort signal"
        );
    }

    #[test]
    /// Check atan(1/5) literals at binary precisions -10 and -20.
    ///
    /// The integral-atan payload is a reciprocal denominator, not the argument five.
    /// Require integer samples 202 and 206984 while reusing the same node; these
    /// fixed samples are not a universal correct-rounding contract.
    fn prec_atan_5() {
        let five: BigInt = "5".parse().unwrap();
        let atan_5 = Computable::prescaled_atan(five);
        let two_zero_two: BigInt = "202".parse().unwrap();
        assert_eq!(two_zero_two, atan_5.approx(-10));
        let at_twenty: BigInt = "206984".parse().unwrap();
        assert_eq!(at_twenty, atan_5.approx(-20));
    }

    #[test]
    /// Check atan(1/239) literals at binary precisions -10 and -20.
    ///
    /// Require samples 4 and 4387 from one integral-atan node, exercising a Machin
    /// pi component and refinement. This is finite literal evidence only.
    fn prec_atan_239() {
        let two_three_nine: BigInt = "239".parse().unwrap();
        let atan_239 = Computable::prescaled_atan(two_three_nine);
        let four: BigInt = "4".parse().unwrap();
        assert_eq!(four, atan_239.approx(-10));
        let at_twenty: BigInt = "4387".parse().unwrap();
        assert_eq!(at_twenty, atan_239.approx(-20));
    }

    #[test]
    /// Check exact integer binades for 1,3,5,7,8 using the magnitude query at -4.
    ///
    /// Require exponents 0,1,2,2,3. These exact positive leaves do not exercise an
    /// unresolved or zero result, or justify treating every cache-derived exponent
    /// from this API as an exact binade.
    fn msd() {
        let one: BigInt = "1".parse().unwrap();
        let a = Computable::integer(one.clone());
        assert_eq!(Some(0), a.msd(-4));
        let three: BigInt = "3".parse().unwrap();
        let d = Computable::integer(three.clone());
        assert_eq!(Some(1), d.msd(-4));
        let five: BigInt = "5".parse().unwrap();
        let e = Computable::integer(five.clone());
        assert_eq!(Some(2), e.msd(-4));
        let seven: BigInt = "7".parse().unwrap();
        let f = Computable::integer(seven.clone());
        assert_eq!(Some(2), f.msd(-4));
        let eight: BigInt = "8".parse().unwrap();
        let g = Computable::integer(eight.clone());
        assert_eq!(Some(3), g.msd(-4));
    }

    #[test]
    /// Check iterative magnitude results for one, pi and exp(5).
    ///
    /// Require exponents 0,1,7 respectively. These separated positive examples do
    /// not exercise an unresolved search. Proved zero has its own success outcome.
    fn scientific_msd() {
        let one = Computable::one();
        assert_eq!(one.scientific_msd(128), Ok(Some(0)));
        assert_eq!(Computable::zero().scientific_msd(128), Ok(None));
        let pi = Computable::pi();
        assert_eq!(pi.scientific_msd(128), Ok(Some(1)));
        let five = Rational::new(5);
        let e = Computable::exp_rational(five);
        assert_eq!(e.scientific_msd(128), Ok(Some(7)));
    }

    #[test]
    /// Check that a fresh e wrapper observes the process-wide constant cache.
    ///
    /// Request -32 through one wrapper and require a second to see precision at
    /// least that fine. Pre-existing warmer data is allowed; the fixture does not
    /// count evaluations, require a cold start or measure saved work.
    fn e_constant_cache_is_shared() {
        let e = Computable::e_constant();
        let _ = e.approx(-32);

        let cached = Computable::e_constant()
            .cached()
            .expect("e cache should be shared across instances");
        assert!(cached.0 <= -32);
    }

    #[test]
    /// Require exp of rational one to retain the shared E constant representation.
    ///
    /// This constructor-tag assertion does not evaluate e or inspect its cache.
    fn exp_one_uses_dedicated_e_constant() {
        let e = Computable::rational(Rational::one()).exp();
        assert!(matches!(
            &e.internal.approximation,
            Approximation::Constant(SharedConstant::E)
        ));
    }

    #[test]
    /// Check that a fresh pi wrapper observes the process-wide constant cache.
    ///
    /// Request -32 through one wrapper and require a second to see precision at
    /// least that fine. Pre-existing warmer data is allowed; the fixture does not
    /// count evaluations, require a cold start or measure saved work.
    fn pi_cache_is_shared() {
        let pi = Computable::pi();
        let _ = pi.approx(-32);

        let cached = Computable::pi()
            .cached()
            .expect("pi cache should be shared across instances");
        assert!(cached.0 <= -32);
    }

    #[test]
    /// Check that a fresh tau wrapper observes the process-wide constant cache.
    ///
    /// Request -32 through one wrapper and require a second to see precision at
    /// least that fine. Pre-existing warmer data is allowed; the fixture does not
    /// count evaluations, require a cold start or measure saved work.
    fn tau_cache_is_shared() {
        let tau = Computable::tau();
        let _ = tau.approx(-32);

        let cached = Computable::tau()
            .cached()
            .expect("tau cache should be shared across instances");
        assert!(cached.0 <= -32);
    }

    #[test]
    /// Check tau/pi scaled-sample agreement after warming pi to -64.
    ///
    /// In a joined worker thread, require tau at -32 to equal pi at -33, a tau
    /// cache at least as fine as -32, and an identical repeated tau request.
    /// The worker shares process-wide caches, so it does not establish a cold tau
    /// slot or count whether the companion cache actually supplied this result.
    fn tau_cache_reuses_warmed_pi_cache() {
        std::thread::spawn(|| {
            let pi = Computable::pi();
            let _ = pi.approx(-64);

            let tau_appr = Computable::tau().approx(-32);
            let pi_scaled_as_tau = Computable::pi().approx(-33);
            assert_eq!(tau_appr, pi_scaled_as_tau);

            let cached = Computable::tau()
                .cached()
                .expect("tau cache should be filled from pi cache");
            assert!(cached.0 <= -32);
            assert_eq!(Computable::tau().approx(-32), tau_appr);
        })
        .join()
        .expect("tau cache test thread should finish");
    }

    #[test]
    /// Check pi/tau scaled-sample agreement after warming tau to -65.
    ///
    /// In a joined worker, require pi at -64 to equal tau at -63, a pi cache at
    /// least as fine as -64, and identical repeated pi output. Existing process-wide
    /// pi data remains possible; the fixture asserts consistency and retained state,
    /// not an exclusive companion-cache dispatch or work count.
    fn pi_cache_reuses_warmed_tau_cache() {
        std::thread::spawn(|| {
            let tau = Computable::tau();
            let _ = tau.approx(-65);

            let pi_appr = Computable::pi().approx(-64);
            let tau_scaled_as_pi = Computable::tau().approx(-63);
            assert_eq!(pi_appr, tau_scaled_as_pi);

            let cached = Computable::pi()
                .cached()
                .expect("pi cache should be filled from tau cache");
            assert!(cached.0 <= -64);
            assert_eq!(Computable::pi().approx(-64), pi_appr);
        })
        .join()
        .expect("pi cache test thread should finish");
    }

    #[test]
    /// Check publication of a pi approximation from one joined thread to another.
    ///
    /// A producer requests -384; a later consumer must observe a cache at least
    /// that fine before its own request, then return the identical sample. The
    /// threads execute sequentially and may inherit warmer process-wide data.
    /// This proves the tested visibility/reuse state, not overlapping-thread race
    /// freedom or a measured reduction in evaluation work.
    fn shared_constant_cache_reuses_work_across_threads() {
        let expected = std::thread::spawn(|| Computable::pi().approx(-384))
            .join()
            .expect("constant producer thread should finish");
        let (cached, actual) =
            std::thread::spawn(|| (Computable::pi().cached(), Computable::pi().approx(-384)))
                .join()
                .expect("constant consumer thread should finish");

        assert!(cached.is_some_and(|(precision, _)| precision <= -384));
        assert_eq!(actual, expected);
    }

    #[test]
    /// Check that a fresh ln(2) wrapper observes the process-wide constant cache.
    ///
    /// Request -32 through one wrapper and require a second to see precision at
    /// least that fine. Pre-existing warmer data is allowed; the fixture does not
    /// count evaluations, require a cold start or measure saved work.
    fn ln_constant_cache_is_shared() {
        let ln2 = Computable::ln_constant(2).unwrap();
        let _ = ln2.approx(-32);

        let cached = Computable::ln_constant(2)
            .unwrap()
            .cached()
            .expect("ln constant cache should be shared across instances");
        assert!(cached.0 <= -32);
    }

    #[test]
    /// Check the negative integer half-way rounding case after native negation.
    ///
    /// Negating fifteen and requesting precision one must return -7, rounding
    /// -15/2 toward positive infinity at the tie. This is one integer-leaf case,
    /// not a rounding rule for all computable expressions.
    fn negate() {
        let fifteen: BigInt = "15".parse().unwrap();
        let a = Computable::integer(fifteen.clone());
        let b = Computable::negate(a);
        let answer: BigInt = "-7".parse().unwrap();
        assert_eq!(answer, b.approx(1));
    }

    #[test]
    /// Check four times atan(1/5), with the exact scale on the left.
    ///
    /// Require sample 809 at precision -10. The integral-atan payload is denominator
    /// five. This literal case checks the chosen operand order without asserting
    /// an internal multiplication tag, dispatch count or general correct rounding.
    fn multiply() {
        let four: BigInt = "4".parse().unwrap();
        let five: BigInt = "5".parse().unwrap();
        let a = Computable::integer(four);
        let b = Computable::prescaled_atan(five);
        let m = Computable::multiply(a, b);
        let answer: BigInt = "809".parse().unwrap();
        assert_eq!(answer, m.approx(-10));
    }

    #[test]
    /// Check four times atan(1/5), with the exact scale on the right.
    ///
    /// Require sample 809 at precision -10. The integral-atan payload is denominator
    /// five. This literal case checks the chosen operand order without asserting
    /// an internal multiplication tag, dispatch count or general correct rounding.
    fn multiply_opposite() {
        let four: BigInt = "4".parse().unwrap();
        let five: BigInt = "5".parse().unwrap();
        let a = Computable::integer(four);
        let b = Computable::prescaled_atan(five);
        let m = Computable::multiply(b, a);
        let answer: BigInt = "809".parse().unwrap();
        assert_eq!(answer, m.approx(-10));
    }

    #[test]
    /// Check six integer samples of the exact fraction 1/6 through precision -9.
    ///
    /// At precisions 0,-1,-2,-3,-6,-9 require 0,0,0,1,10,85. These samples follow
    /// the rational kernel's truncation at this positive input, rather than a
    /// nearest-integer promise; the one-unit error contract still applies.
    fn rational() {
        let sixth: Rational = "1/6".parse().unwrap();
        let c = Computable::rational(sixth);
        let zero = BigInt::zero();
        let one = BigInt::one();
        let ten: BigInt = "10".parse().unwrap();
        let eighty_five: BigInt = "85".parse().unwrap();
        assert_eq!(zero, c.approx(0));
        assert_eq!(zero, c.approx(-1));
        assert_eq!(zero, c.approx(-2));
        assert_eq!(one, c.approx(-3));
        assert_eq!(ten, c.approx(-6));
        assert_eq!(eighty_five, c.approx(-9));
    }

    #[test]
    /// Check a raw PrescaledLn node for residual zero at coarse precision 100.
    ///
    /// Its meaning is ln(1+0), not ln(0). Start without cached sign/magnitude facts
    /// or an attached signal and require a zero sample at this one request.
    fn scaled_ln1() {
        let zero = Computable::integer(BigInt::zero());
        let ln = Computable {
            internal: Arc::new(Node::new(
                Approximation::PrescaledLn(zero),
                BoundCache::Invalid,
                ExactSignCache::Invalid,
            )),
            signal: None,
        };
        let zero = BigInt::zero();
        assert_eq!(zero, ln.approx(100));
    }

    #[test]
    /// Check the raw ln(1+x) kernel for exact decimal residual 0.4=2/5.
    ///
    /// Construct PrescaledLn with invalid facts and require sample five at -4,
    /// representing ln(7/5) in sixteenth units. Decimal parsing is exact here.
    fn scaled_ln1_4() {
        let zero_4: Rational = "0.4".parse().unwrap();
        let rational = Computable::rational(zero_4);
        let ln = Computable {
            internal: Arc::new(Node::new(
                Approximation::PrescaledLn(rational),
                BoundCache::Invalid,
                ExactSignCache::Invalid,
            )),
            signal: None,
        };
        let five: BigInt = "5".parse().unwrap();
        assert_eq!(five, ln.approx(-4));
    }

    #[test]
    /// Check a fixed -40 sample of the natural logarithm of integer five.
    ///
    /// Require 1769595698905 from the native constructor/evaluator. This finite
    /// literal witness is not a universal correctly rounded logarithm contract.
    fn ln() {
        let five: BigInt = "5".parse().unwrap();
        let integer = Computable::integer(five);
        let ln = Computable::ln(integer);
        let correct: BigInt = "1769595698905".parse().unwrap();
        assert_eq!(ln.approx(-40), correct);
    }

    #[test]
    /// Compare ln(exp(7/5)) with its exact rational source at precision -40.
    ///
    /// Allow two integer units between the two native samples. This qualifies
    /// composition consistency, not structural equality or an independent oracle.
    fn exp_and_ln_round_trip() {
        let seven_fifths = Computable::rational(Rational::fraction(7, 5).unwrap());
        assert_close(seven_fifths.clone().exp().ln(), seven_fifths, -40, 2);
    }

    #[test]
    /// Check sampled endpoint identities for exp(0), ln(1), sin(0), cos(0) and tan(0).
    ///
    /// Require zero integer difference from one or zero at -40. Despite the test
    /// name, these assertions do not inspect exact rational metadata or retained
    /// tags, and one matching approximation is not a general exact-equality proof.
    fn exact_transcendental_identities() {
        let zero = Computable::rational(Rational::zero());
        let one = Computable::rational(Rational::one());
        assert_close(zero.clone().exp(), one.clone(), -40, 0);
        assert_close(one.ln(), zero.clone(), -40, 0);
        assert_close(zero.clone().sin(), zero.clone(), -40, 0);
        assert_close(zero.clone().cos(), Computable::one(), -40, 0);
        assert_close(zero.tan(), Computable::rational(Rational::zero()), -40, 0);
    }

    #[test]
    /// Require definite order for -pi<pi and 7/8<9/10.
    ///
    /// These opposite-sign and rational cases qualify the comparison result;
    /// the fixture does not assert which shortcut ran or count refinement work.
    fn compare_to_uses_exact_sign_and_rational_shortcuts() {
        let minus_pi = Computable::pi().negate();
        let pi = Computable::pi();
        assert_eq!(minus_pi.try_compare_to(&pi), Some(Ordering::Less));

        let left = Computable::rational(Rational::fraction(7, 8).unwrap());
        let right = Computable::rational(Rational::fraction(9, 10).unwrap());
        assert_eq!(left.try_compare_to(&right), Some(Ordering::Less));
    }

    #[test]
    /// Require exact comparison equality for pi with itself and two rational 3/7 leaves.
    ///
    /// The cases cover self-identity and separately constructed exact values,
    /// not arbitrary equivalence of distinct symbolic expression graphs.
    fn try_compare_to_handles_identical_symbolic_values() {
        let pi = Computable::pi();
        assert_eq!(pi.try_compare_to(&pi), Some(Ordering::Equal));

        let left = Computable::rational(Rational::fraction(3, 7).unwrap());
        let right = Computable::rational(Rational::fraction(3, 7).unwrap());
        assert_eq!(left.try_compare_to(&right), Some(Ordering::Equal));
    }

    #[test]
    /// Order pi and 2^200*pi in both directions and after negating both operands.
    ///
    /// Warm pi at -16 before constructing the scaled value. Require the reversed
    /// ordering for negatives; no dispatch count or absence-of-refinement assertion
    /// establishes that a particular magnitude shortcut supplied the result.
    fn compare_to_uses_exact_msd_gap_shortcut() {
        let base = Computable::pi();
        base.approx(-16);
        let huge = base
            .clone()
            .multiply(Computable::rational(Rational::from_bigint(
                BigInt::from(1_u8) << 200,
            )));
        assert_eq!(huge.try_compare_to(&base), Some(Ordering::Greater));
        assert_eq!(base.try_compare_to(&huge), Some(Ordering::Less));

        let minus_base = base.negate();
        let minus_huge = huge.negate();
        assert_eq!(minus_huge.try_compare_to(&minus_base), Some(Ordering::Less));
        assert_eq!(
            minus_base.try_compare_to(&minus_huge),
            Some(Ordering::Greater)
        );
    }

    #[test]
    /// Compare a clone of pi*e+7/13 as exactly equal to its shared source.
    ///
    /// Assert Arc identity before the comparison. This witnesses clone-based
    /// structural equality, not an independent algebraic equivalence procedure.
    fn compare_to_accepts_clone_shared_composite_expression() {
        let expression = Computable::pi()
            .multiply(Computable::e())
            .add(Computable::rational(Rational::fraction(7, 13).unwrap()));
        let shared = expression.clone();

        assert!(Arc::ptr_eq(&expression.internal, &shared.internal));
        assert_eq!(expression.try_compare_to(&shared), Some(Ordering::Equal));
    }

    #[test]
    /// Order zero below 1/1024 and -7/8 below 9/10 at tolerance exponent -40.
    ///
    /// The inputs are exact rational leaves. The test asserts signed ordering,
    /// not a dispatch trace or the interpretation of Equal on unresolved inputs.
    fn compare_absolute_uses_exact_shortcuts() {
        let zero = Computable::rational(Rational::zero());
        let tiny = Computable::rational(Rational::fraction(1, 1024).unwrap());
        assert_eq!(zero.compare_absolute(&tiny, -40), Ordering::Less);

        let left = Computable::rational(Rational::fraction(-7, 8).unwrap());
        let right = Computable::rational(Rational::fraction(9, 10).unwrap());
        assert_eq!(left.compare_absolute(&right, -40), Ordering::Less);
    }

    #[test]
    /// Check six signed orders among One, zero and rational +/-100/3 at tolerance -40.
    ///
    /// The mixed leaf kinds must respect sign rather than absolute magnitude.
    /// Both directions are checked for each selected pair; representation-specific
    /// shortcut counts and general approximate equality are not asserted.
    fn compare_absolute_orders_mixed_exact_leaf_kinds_by_signed_value() {
        let one = Computable::one();
        let negative_large =
            Computable::rational(Rational::fraction(-100, 3).expect("three is nonzero"));
        let positive_large =
            Computable::rational(Rational::fraction(100, 3).expect("three is nonzero"));
        let zero = Computable::rational(Rational::zero());

        // `One` versus `Ratio` reaches the general exact-rational shortcut
        // rather than the same-kind leaf shortcut.
        assert_eq!(
            one.compare_absolute(&negative_large, -40),
            Ordering::Greater
        );
        assert_eq!(negative_large.compare_absolute(&one, -40), Ordering::Less);
        assert_eq!(
            zero.compare_absolute(&negative_large, -40),
            Ordering::Greater
        );
        assert_eq!(negative_large.compare_absolute(&zero, -40), Ordering::Less);
        assert_eq!(zero.compare_absolute(&positive_large, -40), Ordering::Less);
        assert_eq!(
            positive_large.compare_absolute(&zero, -40),
            Ordering::Greater
        );
    }

    #[test]
    /// Order zero against +/-pi in both directions at tolerance exponent -16.
    ///
    /// Require signed-value order; compare_absolute names absolute tolerance,
    /// not an instruction to compare the operands' absolute magnitudes.
    fn compare_absolute_orders_zero_and_signed_irrationals_by_value() {
        let zero = Computable::zero();
        let pi = Computable::pi();
        let minus_pi = pi.clone().negate();

        assert_eq!(zero.compare_absolute(&minus_pi, -16), Ordering::Greater);
        assert_eq!(minus_pi.compare_absolute(&zero, -16), Ordering::Less);
        assert_eq!(zero.compare_absolute(&pi, -16), Ordering::Less);
        assert_eq!(pi.compare_absolute(&zero, -16), Ordering::Greater);
    }

    #[test]
    /// Order base+delta against its shared base for base=+/-pi and delta=+/-1.
    ///
    /// Both comparison directions must follow the perturbation sign independently
    /// of the base sign. These eight results do not assert an internal proof path.
    fn compare_to_orders_structurally_shared_signed_perturbations() {
        let cases = [
            (Computable::pi(), Computable::one(), Ordering::Greater),
            (Computable::pi(), Computable::one().negate(), Ordering::Less),
            (
                Computable::pi().negate(),
                Computable::one(),
                Ordering::Greater,
            ),
            (
                Computable::pi().negate(),
                Computable::one().negate(),
                Ordering::Less,
            ),
        ];

        for (base, perturbation, expected) in cases {
            let perturbed = base.clone().add(perturbation);
            assert_eq!(
                perturbed.try_compare_to(&base),
                Some(expected),
                "perturbed value should be ordered by the signed perturbation"
            );
            assert_eq!(
                base.try_compare_to(&perturbed),
                Some(expected.reverse()),
                "reverse comparison should reverse the signed perturbation"
            );
        }
    }

    #[test]
    /// Order pi+/-2^-100 against the shared pi source with requested floor -16.
    ///
    /// Require both directions to retain the exact perturbation sign despite its
    /// scale below the numerical request floor. The fixture does not measure child
    /// precision, cache history or the dispatch path used to obtain that evidence.
    fn compare_to_retains_exact_perturbation_sign_below_refinement_floor() {
        let base = Computable::pi();
        let tiny = Computable::rational(
            Rational::new(2)
                .powi(BigInt::from(-100))
                .expect("two is nonzero"),
        );
        let above = base.clone().add(tiny.clone());
        let below = base.clone().add(tiny.negate());

        assert_eq!(
            above.try_compare_to_until(&base, -16),
            Some(Ordering::Greater)
        );
        assert_eq!(base.try_compare_to_until(&above, -16), Some(Ordering::Less));
        assert_eq!(below.try_compare_to_until(&base, -16), Some(Ordering::Less));
        assert_eq!(
            base.try_compare_to_until(&below, -16),
            Some(Ordering::Greater)
        );
    }

    #[test]
    /// Compare the bounded cascade with separated native samples for 17 exact expressions.
    ///
    /// Enumerate all ordered pairs of zero, signed unit/pi/e/sqrt(2), four pi
    /// shifts, signed atan(1/3) and signed reciprocal pi. The local -256 evaluator
    /// supplies an order only when sample separation exceeds two units; otherwise
    /// skip the pair. Require the -128 comparison to match every supplied order.
    ///
    /// Reference evaluation warms these same operands before the comparison, so
    /// finer cached evidence is available. This is finite consistency coverage,
    /// not an independent oracle, an equality test for skipped pairs, a cold-cache
    /// floor test or an assertion of the number of successful comparisons.
    fn certified_compare_cascade_matches_separated_full_evaluation_corpus() {
        /// Return a strict order only when two completed samples are more than two units apart.
        ///
        /// Evaluate left then right at the supplied precision. Each approximation may
        /// err by one unit, so a gap exceeding two certifies strict separation on their
        /// admitted domains. Otherwise return None, never Equal. The caller supplies
        /// valid manageable precision and uninterrupted operands; this helper adds no
        /// cancellation receipt or work limit and warms both operands' caches.
        fn evaluated_order(
            left: &Computable,
            right: &Computable,
            precision: Precision,
        ) -> Option<Ordering> {
            let left = left.approx(precision);
            let right = right.approx(precision);
            let error_width = BigInt::from(2_u8);
            if left > &right + &error_width {
                Some(Ordering::Greater)
            } else if right > left + error_width {
                Some(Ordering::Less)
            } else {
                None
            }
        }

        let pi = Computable::pi();
        let e = Computable::e();
        let root_two = Computable::rational(Rational::new(2)).sqrt();
        let atan_third = Computable::rational(Rational::fraction(1, 3).unwrap()).atan();
        let values = [
            Computable::zero(),
            Computable::one(),
            Computable::one().negate(),
            pi.clone(),
            pi.clone().negate(),
            e.clone(),
            e.negate(),
            root_two.clone(),
            root_two.negate(),
            pi.clone().add(Computable::one()),
            pi.clone().add(Computable::one().negate()),
            pi.clone().negate().add(Computable::one()),
            pi.clone().negate().add(Computable::one().negate()),
            atan_third.clone(),
            atan_third.negate(),
            pi.clone().inverse(),
            pi.inverse().negate(),
        ];

        for left in &values {
            for right in &values {
                let Some(expected) = evaluated_order(left, right, -256) else {
                    continue;
                };
                assert_eq!(
                    left.try_compare_to_until(right, -128),
                    Some(expected),
                    "certified comparison disagreed with separated evaluation"
                );
            }
        }
    }

    #[test]
    /// Order positive pi and 2^200*pi in both directions at tolerance -40.
    ///
    /// Warm pi at -16 first. The asserted results are consistent with a magnitude
    /// gap, but the fixture does not inspect dispatch or further refinement.
    fn compare_absolute_uses_exact_msd_gap_shortcut() {
        let base = Computable::pi();
        base.approx(-16);
        let huge = base
            .clone()
            .multiply(Computable::rational(Rational::from_bigint(
                BigInt::from(1_u8) << 200,
            )));
        assert_eq!(huge.compare_absolute(&base, -40), Ordering::Greater);
        assert_eq!(base.compare_absolute(&huge, -40), Ordering::Less);
    }

    #[test]
    /// Require -8<-1/8 when wrappers retain exact binades but deliberately unknown signs.
    ///
    /// Wrap both rationals with raw zero-offset nodes carrying magnitude metadata,
    /// then compare in both directions at floor zero. This prevents interpreting
    /// unsigned magnitude order as signed numeric order; it does not identify the
    /// fallback proof path or assert a final cache state.
    fn unsigned_magnitude_facts_do_not_determine_signed_order() {
        /// Wrap a fixture value in Offset(value,0) with exact binade metadata and unknown sign.
        ///
        /// The caller must prove the value is nonzero and has the supplied msd. Store
        /// that assertion directly, set the exact-sign cache to Unknown, and attach no
        /// signal. This test helper does not validate its injected certificate.
        fn with_unsigned_magnitude(value: Computable, msd: Precision) -> Computable {
            Computable {
                internal: Arc::new(Node::new(
                    Approximation::Offset(value, 0),
                    BoundCache::Valid(BoundInfo::NonZero {
                        sign: None,
                        msd: Some(msd),
                        exact_msd: true,
                    }),
                    ExactSignCache::Unknown,
                )),
                signal: None,
            }
        }

        let large_negative = with_unsigned_magnitude(Computable::rational(Rational::new(-8)), 3);
        let small_negative =
            with_unsigned_magnitude(Computable::rational(Rational::fraction(-1, 8).unwrap()), -3);

        assert_eq!(
            large_negative.try_compare_to_until(&small_negative, 0),
            Some(Ordering::Less)
        );
        assert_eq!(
            small_negative.try_compare_to_until(&large_negative, 0),
            Some(Ordering::Greater)
        );
    }

    #[test]
    /// Keep a warmed pi-pi cancellation zero after multiplication by pi.
    ///
    /// Request -128 before multiplication and require a zero -128 product sample.
    /// The assertion does not inspect whether construction already folded the sum
    /// or retained a cache, nor independently prove zero from the final sample.
    fn warmed_zero_sum_product_stays_zero() {
        let zero = Computable::pi().add(Computable::pi().negate());
        zero.approx(-128);
        let product = zero.multiply(Computable::pi());
        assert_eq!(product.approx(-128), BigInt::zero());
    }

    #[test]
    /// Compare exp(11/10)*exp(-11/10) with one at precision -40.
    ///
    /// Allow two integer units between native samples. This is a defined-domain
    /// composition witness, not a structural identity or independent error oracle.
    fn exp_negative_is_inverse() {
        let eleven_tenths = Computable::rational(Rational::fraction(11, 10).unwrap());
        let product = eleven_tenths
            .clone()
            .exp()
            .multiply(eleven_tenths.negate().exp());
        assert_close(product, Computable::one(), -40, 2);
    }

    #[test]
    /// Compare ln(exp(1/2)) with one-half near the exponential series scheduling boundary.
    ///
    /// Allow two integer units at -40; no node tag or range-reduction dispatch is
    /// asserted, and both sides use the native evaluator.
    fn exp_near_prescaled_limit_round_trip() {
        let half = Computable::rational(Rational::fraction(1, 2).unwrap());
        assert_close(half.clone().exp().ln(), half, -40, 2);
    }

    #[test]
    /// Compare exp(200*ln(2)+7/20) with 2^200*exp(7/20) at precision -80.
    ///
    /// The exact reduction identity supplies the expected composition; permit two
    /// integer units between native samples. This test does not measure reduction
    /// work or prove which construction path was selected.
    fn exp_large_argument_reduces_by_ln2() {
        let exponent = BigInt::from(200);
        let offset = Computable::rational(Rational::fraction(7, 20).unwrap());
        let value = Computable::ln2()
            .multiply(Computable::integer(exponent.clone()))
            .add(offset.clone());
        let expected = offset.exp().shift_left(200);

        assert_close(value.exp(), expected, -80, 2);
    }

    #[test]
    /// Compare positive integer exponentials with explicit ln(2) reduction.
    ///
    /// Cover every exponent 2..=256 at -40 and 2,13,128,256 at -128, for 259
    /// comparisons. The helper checks two native constructions within two integer
    /// units, not an independent reference or the optimized path's dispatch count.
    fn bounded_integer_exp_matches_ln2_reduction() {
        /// Compare native exp(exponent) with a constructed residual exponential times 2^k.
        ///
        /// For this caller's positive exponents 2..=256, require ln(2) reduction at
        /// probe precision -4 within 64 corrections, and require its integer multiple
        /// to fit i32. Build PrescaledExp(residual), shift by that multiple, and bound
        /// the integer sample difference by two. Failed reduction/conversion panics;
        /// these finite fixtures do not promise reduction or bounded work for every input.
        fn compare(exponent: i32, precision: Precision) {
            let input = Computable::rational(Rational::new(i64::from(exponent)));
            let optimized = input.clone().exp();
            let (reduced, multiple) = input
                .reduce_by_divisor(&Computable::ln2(), -4, 64, &None)
                .expect("bounded integer has an ln2 reduction");
            let reference = reduced.prescaled_exp().shift_left(
                multiple
                    .try_into()
                    .expect("bounded integer reduction fits i32"),
            );
            let optimized = optimized.approx(precision);
            let reference = reference.approx(precision);
            let error = (&optimized - &reference).abs();
            assert!(
                error <= BigInt::from(2),
                "exp({exponent}) at {precision}: optimized {optimized}, reference {reference}, error {error}"
            );
        }

        for exponent in 2..=256 {
            compare(exponent, -40);
        }
        for exponent in [2, 13, 128, 256] {
            compare(exponent, -128);
        }
    }

    #[test]
    /// Check exponential construction tags on either side of the retained integer-power limit.
    ///
    /// Require exp(256) to have a Square outer node and exp(257) to have an Offset
    /// whose child is PrescaledExp. This inspects graph shape without evaluating
    /// samples or asserting a performance benefit.
    fn integer_exp_uses_binary_power_only_through_the_retained_limit() {
        let at_limit = Computable::rational(Rational::new(256)).exp();
        assert!(matches!(
            &at_limit.internal.approximation,
            Approximation::Square(_)
        ));

        let above_limit = Computable::rational(Rational::new(257)).exp();
        assert!(matches!(
            &above_limit.internal.approximation,
            Approximation::Offset(child, _)
                if matches!(&child.internal.approximation, Approximation::PrescaledExp(_))
        ));
    }

    #[test]
    /// Require the -32 sample of cos(0) to equal 2^32, representing exact one.
    ///
    /// The fixture checks the returned integer, not a retained symbolic tag.
    fn cos_zero() {
        let zero = Computable::rational(Rational::zero());
        let cos = zero.cos();
        let correct: BigInt = "4294967296".parse().unwrap();
        assert_eq!(cos.approx(-32), correct);
    }

    #[test]
    /// Require the fixed -32 sample 2320580734 for cos(1 radian).
    ///
    /// This is a finite literal regression, not a universal correct-rounding claim.
    fn cos_one() {
        let one = Computable::one();
        let cos = one.cos();
        let correct: BigInt = "2320580734".parse().unwrap();
        assert_eq!(cos.approx(-32), correct);
    }

    /// Compare one native approximation with a decimal integer fixture in output units.
    ///
    /// Evaluate c at p, parse the expected integer and require absolute difference
    /// at most max_error. Callers supply a nonnegative tolerance, admitted expression
    /// and manageable precision. Parse/inequality failures panic. The decimal is a
    /// fixture sample, not an exact represented real or an independently derived bound.
    fn assert_approx(c: Computable, p: Precision, expected: &str, max_error: i32) {
        let actual = c.approx(p);
        let expected: BigInt = expected.parse().unwrap();
        let error = (&actual - &expected).abs();
        let max_error = BigInt::from(max_error);
        assert!(
            error <= max_error,
            "actual {actual}, expected {expected}, error {error}"
        );
    }

    /// Compare two native approximation integers at one binary precision.
    ///
    /// Evaluate left before right and require their absolute integer difference to
    /// be at most max_error. Callers supply nonnegative tolerance and admitted,
    /// uninterrupted operands at manageable precision. Failure panics; the helper
    /// neither supplies an independent oracle nor proves mathematical equality,
    /// even when the observed difference is zero.
    fn assert_close(left: Computable, right: Computable, p: Precision, max_error: i32) {
        let left = left.approx(p);
        let right = right.approx(p);
        let error = (&left - &right).abs();
        let max_error = BigInt::from(max_error);
        assert!(
            error <= max_error,
            "left {left}, right {right}, error {error}"
        );
    }

    /// Construct the exact expression r*pi for a fixture rational coefficient.
    ///
    /// Reuse the shared pi constructor and native multiplication, allowing their
    /// normal simplifications and cache behavior. This helper does not approximate
    /// the coefficient or impose a separate evaluation budget.
    fn pi_times(r: Rational) -> Computable {
        Computable::pi().multiply(Computable::rational(r))
    }

    /// Construct cos(pi/2-c), the sine identity used as a native reference path.
    ///
    /// Use an exact half-pi coefficient, native subtraction and cosine. The identity
    /// holds for defined real c; agreement with this construction is not independent
    /// of the scalar kernel or its shared constants.
    fn shifted_cos_sin(c: Computable) -> Computable {
        pi_times(Rational::fraction(1, 2).unwrap())
            .add(c.negate())
            .cos()
    }

    #[test]
    /// Check sin(1/5) against a stored integer sample at precision -32 within
    /// one unit, and require the zero input to sample as zero. The nonzero
    /// assertion is a finite approximation fixture, not an exact-value test.
    fn sin_small_arguments() {
        let one_fifth = Computable::rational(Rational::fraction(1, 5).unwrap());
        assert_approx(one_fifth.sin(), -32, "853278278", 1);

        let zero = Computable::rational(Rational::zero());
        assert_eq!(BigInt::zero(), zero.sin().approx(-32));
    }

    #[test]
    /// Check sin(3) at precision -32 within one integer unit of its stored
    /// fixture, exercising a rational argument beyond the small-angle range.
    /// No particular reduction node or dispatch count is asserted.
    fn sin_medium_arguments() {
        let three: BigInt = "3".parse().unwrap();
        let three = Computable::integer(three);
        assert_approx(three.sin(), -32, "606105819", 1);
    }

    #[test]
    /// Compare sine/cosine complements and odd/even symmetry for four exact
    /// rational inputs at precision -96, allowing two integer units per comparison.
    /// The f64 input denotes its exact binary value, not the displayed decimal.
    /// These sixteen native comparisons check consistency, not independent accuracy
    /// or a particular direct/reduced dispatch path.
    fn sin_cos_direct_medium_exact_rationals_match_reduced_forms() {
        for rational in [
            Rational::fraction(6, 5).unwrap(),
            Rational::fraction(7, 5).unwrap(),
            Rational::fraction(47, 32).unwrap(),
            Rational::try_from(1.23456789_f64).unwrap(),
        ] {
            let value = Computable::rational(rational);
            let complement =
                pi_times(Rational::fraction(1, 2).unwrap()).add(value.clone().negate());

            assert_close(value.clone().sin(), complement.clone().cos(), -96, 2);
            assert_close(value.clone().cos(), complement.sin(), -96, 2);
            assert_close(
                value.clone().negate().sin(),
                value.clone().sin().negate(),
                -96,
                2,
            );
            assert_close(value.clone().negate().cos(), value.cos(), -96, 2);
        }
    }

    #[test]
    /// Compare owned rational sine, cosine and tangent constructors with their
    /// generic Computable paths on five inputs from -1/5 through 1,000,000.
    /// At precision -80 allow eight units for sine/cosine and sixteen for tangent.
    /// All fifteen comparisons share the native implementation; they neither
    /// supply an independent oracle nor assert dispatch or allocation counts.
    fn owned_rational_trig_helpers_match_generic_paths() {
        for rational in [
            Rational::fraction(-1, 5).unwrap(),
            Rational::fraction(1, 5).unwrap(),
            Rational::fraction(6, 5).unwrap(),
            Rational::fraction(7, 5).unwrap(),
            Rational::new(1_000_000),
        ] {
            let generic = Computable::rational(rational.clone());

            assert_close(
                Computable::sin_rational(rational.clone()),
                generic.clone().sin(),
                -80,
                8,
            );
            assert_close(
                Computable::cos_rational(rational.clone()),
                generic.clone().cos(),
                -80,
                8,
            );
            assert_close(Computable::tan_rational(rational), generic.tan(), -80, 16);
        }
    }

    #[test]
    /// Check sin(123) at precision -32 within one unit of its stored integer
    /// fixture. This finite large-argument reduction case does not qualify
    /// arbitrary argument size or bound reduction work.
    fn sin_large_arguments() {
        let one_two_three: BigInt = "123".parse().unwrap();
        let one_two_three = Computable::integer(one_two_three);
        assert_approx(one_two_three.sin(), -32, "-1975270452", 1);
    }

    #[test]
    /// Check sin(-3/5) at precision -32 within one integer unit of the stored
    /// negative fixture, retaining the sign through native sine evaluation.
    fn sin_negative_arguments() {
        let negative_three_fifths = Computable::rational(Rational::fraction(-3, 5).unwrap());
        assert_approx(negative_three_fifths.sin(), -32, "-2425120957", 1);
    }

    #[test]
    /// Check sin(pi+1/64) and sin(2*pi-1/64) against the same negative sample
    /// at precision -32 within one unit. Both equal -sin(1/64); the fixtures
    /// exercise signed reduction near two different multiples of pi.
    fn sin_near_pi_multiples() {
        let epsilon = Computable::rational(Rational::fraction(1, 64).unwrap());
        let pi_plus_epsilon = Computable::pi().add(epsilon.clone());
        let two_pi_minus_epsilon = pi_times(Rational::new(2)).add(epsilon.clone().negate());

        assert_approx(pi_plus_epsilon.sin(), -32, "-67106133", 1);
        assert_approx(two_pi_minus_epsilon.sin(), -32, "-67106133", 1);
    }

    #[test]
    /// Check sine on both sides of pi/2 at exact displacement 1/64.
    /// Both values equal cos(1/64) and must agree with the stored precision -32
    /// integer fixture within one unit; no exact scalar equality is asserted.
    fn sin_near_half_pi() {
        let epsilon = Computable::rational(Rational::fraction(1, 64).unwrap());
        let half_pi = pi_times(Rational::fraction(1, 2).unwrap());
        let half_pi_plus_epsilon = half_pi.clone().add(epsilon.clone());
        let half_pi_minus_epsilon = half_pi.add(epsilon.negate());

        assert_approx(half_pi_plus_epsilon.sin(), -32, "4294443019", 1);
        assert_approx(half_pi_minus_epsilon.sin(), -32, "4294443019", 1);
    }

    #[test]
    /// Compare sin(x) with cos(pi/2-x) for six rational arguments and five
    /// rational multiples of pi. Each precision -40 sample pair may differ by
    /// one unit. The eleven checks compare native constructions, rather than
    /// independently certifying their common value or their internal graph shape.
    fn sin_matches_shifted_cos_identity() {
        for r in ["-12", "-3/5", "0", "1/5", "3", "123"] {
            let r: Rational = r.parse().unwrap();
            let c = Computable::rational(r);
            assert_close(c.clone().sin(), shifted_cos_sin(c), -40, 1);
        }

        for r in ["-7/3", "-1/2", "1/2", "2", "41/6"] {
            let r: Rational = r.parse().unwrap();
            let c = pi_times(r);
            assert_close(c.clone().sin(), shifted_cos_sin(c), -40, 1);
        }
    }

    #[test]
    /// Check principal asin at +/-7/10 and acos at 7/10 against three stored
    /// precision -40 samples, each within two integer units. These are admitted
    /// interior inputs; the fixture does not test domain-error handling.
    fn inverse_trig_computable_kernels_approximate_expected_values() {
        let value = Computable::rational(Rational::fraction(7, 10).unwrap());
        let negative_value = Computable::rational(Rational::fraction(-7, 10).unwrap());

        assert_approx(value.clone().asin(), -40, "852558563672", 2);
        assert_approx(negative_value.asin(), -40, "-852558563672", 2);
        assert_approx(value.acos(), -40, "874550262507", 2);
    }

    #[test]
    /// Check asin, acos and atanh at the interior rationals 1/10^12 and
    /// 999999/1000000. Six stored samples allow two units: tiny asin/atanh use
    /// precision -80 and the remaining cases use -40. Despite the fixture name,
    /// neither an exact endpoint nor an invalid inverse-function input is tested.
    fn endpoint_inverse_trig_computable_kernels_approximate_expected_values() {
        let tiny = Computable::rational(Rational::fraction(1, 1_000_000_000_000).unwrap());
        let near_one = Computable::rational(Rational::fraction(999_999, 1_000_000).unwrap());

        assert_approx(tiny.clone().asin(), -80, "1208925819615", 2);
        assert_approx(tiny.clone().acos(), -40, "1727108826178", 2);
        assert_approx(tiny.atanh(), -80, "1208925819615", 2);
        assert_approx(near_one.clone().asin(), -40, "1725553881793", 2);
        assert_approx(near_one.clone().acos(), -40, "1554944386", 2);
        assert_approx(near_one.atanh(), -40, "7976218668587", 2);
    }

    #[test]
    /// Require ten signed interior rationals to retain their original payload
    /// in AsinRational, then compare with the sign-adjusted acos complement.
    /// Four precisions from -16 through -256 give forty comparisons with a
    /// two-unit allowance. The tag checks establish retained representation;
    /// the native complement comparisons establish finite numerical consistency.
    fn signed_rational_asin_deferred_node_matches_acos_complement() {
        for input in [
            Rational::fraction(-999_999, 1_000_000).unwrap(),
            Rational::fraction(-7, 8).unwrap(),
            Rational::fraction(-7, 10).unwrap(),
            Rational::fraction(-3, 10).unwrap(),
            Rational::fraction(-1, 8).unwrap(),
            Rational::fraction(1, 8).unwrap(),
            Rational::fraction(3, 10).unwrap(),
            Rational::fraction(7, 10).unwrap(),
            Rational::fraction(7, 8).unwrap(),
            Rational::fraction(999_999, 1_000_000).unwrap(),
        ] {
            let direct = Computable::rational(input.clone()).asin();
            assert!(matches!(
                &direct.internal.approximation,
                Approximation::AsinRational(stored) if stored == &input
            ));

            let sign = input.sign();
            let magnitude = if sign == Sign::Minus { -input } else { input };
            let complement = Computable::pi()
                .shift_right(1)
                .add(Computable::rational(magnitude).acos().negate());
            let reference = if sign == Sign::Minus {
                complement.negate()
            } else {
                complement
            };

            for precision in [-16, -40, -96, -256] {
                assert_close(direct.clone(), reference.clone(), precision, 2);
            }
        }
    }

    #[test]
    /// Require asin(sqrt(2)*2^-20) to select PrescaledAsin and compare its
    /// precision -80 sample with the deferred native arcsine construction within
    /// four units. This is one nonrational dispatch and consistency witness,
    /// not an independent enclosure or a universal small-argument guarantee.
    fn tiny_non_rational_asin_uses_prescaled_series() {
        let tiny = Computable::rational(Rational::new(2))
            .sqrt()
            .shift_left(-20);
        let result = tiny.clone().asin();

        assert!(matches!(
            &result.internal.approximation,
            Approximation::PrescaledAsin(_)
        ));
        assert_close(result, Computable::asin_deferred(tiny), -80, 4);
    }

    #[test]
    /// Require atanh(sqrt(2)*2^-20) to select PrescaledAtanh and compare its
    /// precision -80 sample with the direct deferred native construction within
    /// four units. This admits a valid interior nonrational argument and checks
    /// one representation choice plus numerical consistency.
    fn tiny_non_rational_atanh_uses_prescaled_series() {
        let tiny = Computable::rational(Rational::new(2))
            .sqrt()
            .shift_left(-20);
        let result = tiny.clone().atanh();

        assert!(matches!(
            &result.internal.approximation,
            Approximation::PrescaledAtanh(_)
        ));
        assert_close(result, Computable::atanh_direct_deferred(tiny), -80, 4);
    }

    #[test]
    /// Check six stored precision -40 samples for asinh(+/-1/2), acosh(2),
    /// acosh(sqrt(2)) and atanh(+/-1/2), allowing two integer units each.
    /// All inputs satisfy their real domains; these fixtures cover values and
    /// signs without qualifying invalid inputs or general resource behavior.
    fn inverse_hyperbolic_computable_kernels_approximate_expected_values() {
        let half = Computable::rational(Rational::fraction(1, 2).unwrap());
        let negative_half = Computable::rational(Rational::fraction(-1, 2).unwrap());
        let two = Computable::rational(Rational::new(2));

        assert_approx(half.clone().asinh(), -40, "529097997076", 2);
        assert_approx(negative_half.clone().asinh(), -40, "-529097997076", 2);
        assert_approx(two.acosh(), -40, "1448010520960", 2);
        assert_approx(
            Computable::rational(Rational::new(2)).sqrt().acosh(),
            -40,
            "969080507343",
            2,
        );
        assert_approx(half.atanh(), -40, "603968492904", 2);
        assert_approx(negative_half.atanh(), -40, "-603968492904", 2);
    }

    #[test]
    /// Require AsinhRational at 1/4 and a different node kind at 1/2 and 3/4.
    /// Also check asinh(3/4)=ln(2) at precision -40 within two integer units.
    /// The three tags witness the intended boundary choice at these inputs;
    /// they are not an exhaustive characterization of series dispatch.
    fn asinh_uses_series_only_below_the_half_boundary() {
        let quarter = Computable::rational(Rational::fraction(1, 4).unwrap()).asinh();
        let half = Computable::rational(Rational::fraction(1, 2).unwrap()).asinh();
        let three_quarters = Computable::rational(Rational::fraction(3, 4).unwrap()).asinh();

        assert!(matches!(
            &quarter.internal.approximation,
            Approximation::AsinhRational(_)
        ));
        assert!(!matches!(
            &half.internal.approximation,
            Approximation::AsinhRational(_)
        ));
        assert!(!matches!(
            &three_quarters.internal.approximation,
            Approximation::AsinhRational(_)
        ));
        assert_approx(three_quarters, -40, "762123384786", 2);
    }

    #[test]
    /// Perform 5,000 additions of one starting from one, then require the
    /// precision-zero integer sample 5001. Constructors can fold these exact
    /// inputs, so this loop does not assert a 5,000-node retained graph,
    /// measure stack depth, or prove arbitrary graph traversal is nonrecursive.
    fn deep_add_chain_approximates_without_recursive_walk() {
        let mut value = Computable::one();
        for _ in 0..5000 {
            value = value.add(Computable::one());
        }

        assert_eq!(value.approx(0), BigInt::from(5001));
    }

    #[test]
    /// Perform 5,000 multiplications by one and require the precision-zero
    /// sample one. Identity simplification is available throughout; this is a
    /// repeated-construction value regression, not a retained-depth or stack bound.
    fn deep_multiply_chain_of_ones_stays_exact() {
        let mut value = Computable::one();
        for _ in 0..5000 {
            value = value.multiply(Computable::one());
        }

        assert_eq!(value.approx(0), BigInt::from(1));
    }

    #[test]
    /// Multiply pi by one 5,000 times and compare with pi at precision -40
    /// within two integer units. Identity simplification may reuse the operand;
    /// the assertions do not measure graph depth, allocation, or stack usage.
    fn deep_multiply_chain_by_one_preserves_irrational() {
        let mut value = Computable::pi();
        for _ in 0..5000 {
            value = value.multiply(Computable::one());
        }

        assert_close(value, Computable::pi(), -40, 2);
    }

    #[test]
    /// Require the binary magnitude exponent -2 for 1/3 with query floor -4.
    /// The exact inequality 2^-2 <= 1/3 < 2^-1 supplies the expected binade;
    /// this fixture does not assert the internal proof path or work count.
    fn rational_msd_exact_for_small_fraction() {
        let third = Computable::rational(Rational::fraction(1, 3).unwrap());
        assert_eq!(third.msd(-4), Some(-2));
    }

    #[test]
    /// Compare three successive multiplications of pi by 7/8 with
    /// (343/512)*pi at precision -60 within two units. The rational identity
    /// is exact; the assertion checks samples without inspecting factor folding
    /// or retained graph size.
    fn multiply_combines_exact_scales() {
        let scale = Computable::rational(Rational::fraction(7, 8).unwrap());
        let combined = Computable::pi()
            .multiply(scale.clone())
            .multiply(scale.clone())
            .multiply(scale);
        let expected =
            Computable::pi().multiply(Computable::rational(Rational::fraction(343, 512).unwrap()));
        assert_close(combined, expected, -60, 2);
    }

    #[test]
    /// Compare ((7/8)*pi)^2 with (49/64)*pi^2 at precision -60 within two
    /// integer units. This checks numerical agreement of equivalent exact
    /// constructions, without asserting scale-node reuse or allocation identity.
    fn square_of_scaled_irrational_reuses_exact_scale() {
        let scaled =
            Computable::pi().multiply(Computable::rational(Rational::fraction(7, 8).unwrap()));
        let expected = Computable::pi()
            .square()
            .multiply(Computable::rational(Rational::fraction(49, 64).unwrap()));
        assert_close(scaled.square(), expected, -60, 2);
    }

    #[test]
    /// Require the reciprocal of 1/3 to have positive sign with floor zero
    /// and binary magnitude exponent 1 with floor -4. The reciprocal is exactly
    /// 3; these result assertions do not count refinements or inspect its graph.
    fn inverse_of_exact_fraction_has_structural_bound() {
        let third = Computable::rational(Rational::fraction(1, 3).unwrap());
        let inverse = third.inverse();
        assert_eq!(inverse.sign_until(0), Some(RealSign::Positive));
        assert_eq!(inverse.msd(-4), Some(1));
    }

    #[test]
    /// Warm pi at precision -16, then distinguish the planning estimate zero
    /// for (7/8)*pi from its queried binary magnitude exponent one.
    /// Compare its reciprocal and the negated reciprocal of (-7/8)*pi with
    /// (8/7)/pi at precision -60 within two units. The planning estimate is
    /// not an exact-binade claim, and no absence of refinement is asserted.
    fn inverse_of_scaled_irrational_uses_structural_msd() {
        let scale = Rational::fraction(7, 8).unwrap();
        let base = Computable::pi();
        base.approx(-16);
        let value = base.multiply(Computable::rational(scale.clone()));
        assert_eq!(value.planning_msd(), Some(Some(0)));
        assert_eq!(value.msd(-4), Some(1));
        let inverse = value.inverse();
        let expected = Computable::pi()
            .inverse()
            .multiply(Computable::rational(scale.inverse().unwrap()));
        assert_close(inverse, expected, -60, 2);

        let negative_scale = Rational::fraction(-7, 8).unwrap();
        let negative_value = Computable::pi().multiply(Computable::rational(negative_scale));
        let normalized = negative_value.inverse().negate();
        let expected = Computable::pi()
            .inverse()
            .multiply(Computable::rational(Rational::fraction(8, 7).unwrap()));
        assert_close(normalized, expected, -60, 2);
    }

    #[test]
    /// Require (-3/8)^2=9/64 to have positive sign with floor zero and binary
    /// magnitude exponent -3 with floor -4. These finite fact-query results
    /// do not assert which cached or structural proof supplied them.
    fn square_of_negative_fraction_has_structural_bound() {
        let value = Computable::rational(Rational::fraction(-3, 8).unwrap()).square();
        assert_eq!(value.sign_until(0), Some(RealSign::Positive));
        assert_eq!(value.msd(-4), Some(-3));
    }

    #[test]
    /// Require sqrt(((7/8)*pi)^2) to be positive with binary magnitude
    /// exponent one, then compare it with (7/8)*pi at precision -60 within
    /// two units. Positivity selects the expected principal square root;
    /// the fixture does not inspect rewrite structure or refinement counts.
    fn sqrt_of_scaled_square_tracks_structural_msd() {
        let value = Computable::pi()
            .multiply(Computable::rational(Rational::fraction(7, 8).unwrap()))
            .square()
            .sqrt();
        let expected =
            Computable::pi().multiply(Computable::rational(Rational::fraction(7, 8).unwrap()));
        assert_eq!(value.sign_until(0), Some(RealSign::Positive));
        assert_eq!(value.msd(-4), Some(1));
        assert_close(value, expected, -60, 2);
    }

    #[test]
    /// Require sqrt((-3/8)^2) and +3/8 to have identical precision -8 samples.
    /// The positive reference checks the principal-root sign; equality of these
    /// samples alone is not a general exact scalar equality procedure.
    fn sqrt_of_square_of_negative_value_returns_absolute_value() {
        let value = Computable::rational(Rational::fraction(-3, 8).unwrap())
            .square()
            .sqrt();
        assert_eq!(
            value.approx(-8),
            Computable::rational(Rational::fraction(3, 8).unwrap()).approx(-8)
        );
    }

    #[test]
    /// Compare twice-negated pi with pi at precision -60 within two units.
    /// Although the name targets a constructor simplification, the assertion
    /// checks numerical agreement and does not inspect the resulting node kind.
    fn double_negate_collapses_at_construction() {
        let value = Computable::pi().negate().negate();
        assert_close(value, Computable::pi(), -60, 2);
    }

    #[test]
    /// Warm pi at precision -16 and compare its double reciprocal with the
    /// original value at -60 within two units. The nonzero input makes the
    /// identity valid; no graph-collapse or allocation-identity assertion is made.
    fn inverse_of_inverse_of_nonzero_value_collapses_at_construction() {
        let base = Computable::pi();
        base.approx(-16);
        let value = base.clone().inverse().inverse();
        assert_close(value, base, -60, 2);
    }

    #[test]
    /// Compare 1/x^2 with (1/x)^2 for x=(7/8)*pi at precision -60 within
    /// two units. The selected input is nonzero, and the assertion checks
    /// sample agreement rather than the constructor's retained graph shape.
    fn inverse_of_square_of_nonzero_value_collapses_at_construction() {
        let base =
            Computable::pi().multiply(Computable::rational(Rational::fraction(7, 8).unwrap()));
        let value = base.clone().square().inverse();
        let expected = base.inverse().square();
        assert_close(value, expected, -60, 2);
    }

    #[test]
    /// Compare pi scaled by 2^5 and then 2^-3 with pi scaled by 2^2,
    /// at precision -60 within two units. These small exponents admit exact
    /// composition; the test does not inspect offset collapse or exercise
    /// exponent overflow.
    fn nested_offsets_collapse_at_construction() {
        let value = Computable::pi().shift_left(5).shift_right(3);
        let expected = Computable::pi().shift_left(2);
        assert_close(value, expected, -60, 2);
    }

    #[test]
    /// Require nested offsets to retain the original shared child when adding
    /// +1 to i32::MAX or -1 to i32::MIN cannot fit one exponent. Undo each
    /// outer shift and an affine offset composition, requiring structural recovery
    /// of the original base and no cached sample on the recovered node.
    /// The sin(1) base is not evaluated at these extreme scales; this tests
    /// construction and cancellation, not safe evaluation at arbitrary precision.
    fn affine_offset_scaling_keeps_extreme_binary_exponents_exact() {
        let atom = Computable::one().sin();
        for (inner, outer) in [(i32::MAX, 1), (i32::MIN, -1)] {
            let base = atom.clone().shift_left(inner);
            let shifted = base.clone().shift_left(outer);
            assert!(matches!(&shifted.internal.approximation,
                Approximation::Offset(child, shift) if *shift == outer
                    && Arc::ptr_eq(&child.internal, &base.internal)));
            assert!(Computable::internal_structural_eq(
                &shifted.shift_left(-outer),
                &base,
            ));
            let affine = base.clone().add(Computable::one()).shift_left(outer);
            let offset = Computable::power_of_two_rational(outer).unwrap().add_one();
            let recovered = affine
                .add(Computable::one())
                .add(Computable::rational(-offset))
                .shift_left(-outer);
            assert!(Computable::internal_structural_eq(&recovered, &base));
            assert!(recovered.cached().is_none());
        }
    }

    #[test]
    /// Exercise 144 scaled affine sums over sin(1), requiring exact extracted
    /// scale/offset coefficients, the same structural base, an empty result sample
    /// cache and certified cancellation against the expected expression.
    /// Separately require an Add to retain both operand allocations, a shared
    /// three-visit extraction budget, and recognizer decline for insufficient
    /// budgets, extreme shifts and an oversized scale. Decline is not inequality
    /// or a total-resource certificate. A final distinct-base case compares
    /// samples only, at precision -128 within two units.
    fn affine_offsets_preserve_shared_bases_through_exact_scaling() {
        let atom = Computable::one().sin();
        let left_offset = Rational::fraction(-5, 8).unwrap();
        let right_offset = Rational::fraction(-3, 8).unwrap();
        let scales = [
            Rational::one(),
            Rational::new(-1),
            Rational::new(-3),
            Rational::fraction(7, 11).unwrap(),
            Rational::fraction(-1, 1024).unwrap(),
            Rational::new(1024),
        ];
        for left_scale in &scales {
            for right_scale in &scales {
                for left_reversed in [false, true] {
                    for right_reversed in [false, true] {
                        let affine = |offset: &Rational, scale: &Rational, reversed| {
                            let offset = Computable::rational(offset.clone());
                            let sum = if reversed {
                                offset.add(atom.clone())
                            } else {
                                atom.clone().add(offset)
                            };
                            sum.multiply_rational(scale.clone())
                        };
                        let actual = affine(&left_offset, left_scale, left_reversed).add(affine(
                            &right_offset,
                            right_scale,
                            right_reversed,
                        ));
                        let expected = atom
                            .clone()
                            .multiply_rational(left_scale + right_scale)
                            .add(Computable::rational(
                                &left_offset * left_scale + &right_offset * right_scale,
                            ));
                        let (base, scale, offset) = actual.rational_offset_parts(&mut 8).unwrap();
                        assert!(Computable::internal_structural_eq(base, &atom));
                        assert_eq!(scale, left_scale + right_scale);
                        assert_eq!(
                            offset,
                            &left_offset * left_scale + &right_offset * right_scale
                        );
                        assert!(actual.cached().is_none(), "folding must not approximate");
                        let cancelled = actual.add(expected.negate());
                        assert_eq!(cancelled.sign_until(0), Some(RealSign::Zero));
                    }
                }
            }
        }
        // Merely constructing the sum must retain its shared operands, even
        // though a later cancellation can expose their common affine base.
        let lower = atom.clone().add(Computable::rational(left_offset.clone()));
        let upper = atom.clone().add(Computable::rational(right_offset.clone()));
        let sum = lower.clone().add(upper.clone());
        assert!(
            matches!(&sum.internal.approximation, Approximation::Add(left, right)
            if Arc::ptr_eq(&left.internal, &lower.internal)
                && Arc::ptr_eq(&right.internal, &upper.internal))
        );
        assert!(sum.rational_offset_parts(&mut 2).is_none());
        let mut budget = 3;
        assert!(sum.rational_offset_parts(&mut budget).is_some());
        assert_eq!(budget, 0, "both branches share one traversal budget");
        let affine = atom
            .clone()
            .add(Computable::rational(left_offset.clone()))
            .multiply_rational(Rational::fraction(-7, 11).unwrap());
        assert!(affine.rational_offset_parts(&mut 0).is_none());
        assert!(affine.rational_offset_parts(&mut 1).is_none());
        assert!(affine.rational_offset_parts(&mut 8).is_some());
        assert!(
            affine
                .clone()
                .shift_left(i32::MAX)
                .rational_offset_parts(&mut 8)
                .is_none()
        );
        assert!(
            affine
                .clone()
                .shift_left(i32::MIN)
                .rational_offset_parts(&mut 8)
                .is_none()
        );
        let large_scale = Rational::from_bigint((BigInt::one() << 8192_usize) + BigInt::one());
        assert!(
            affine
                .multiply_rational(large_scale)
                .rational_offset_parts(&mut 8)
                .is_none()
        );

        // Different symbolic bases must not be merged merely because the
        // rational offsets and scales agree.
        let distinct = Computable::rational(Rational::new(2)).sin();
        let actual = atom
            .clone()
            .add(Computable::rational(left_offset.clone()))
            .add(
                distinct
                    .clone()
                    .add(Computable::rational(right_offset.clone())),
            );
        let expected = atom
            .add(distinct)
            .add(Computable::rational(left_offset + right_offset));
        assert_close(actual, expected, -128, 2);
    }

    #[test]
    /// Compare (-pi)^2 with pi^2 at precision -60 within two integer units.
    /// This checks the sign-normalization identity numerically; despite its name,
    /// the fixture does not inspect constructor collapse or retained node kinds.
    fn square_of_negative_value_collapses_to_square_of_positive_value() {
        let value = Computable::pi().negate().square();
        let expected = Computable::pi().square();
        assert_close(value, expected, -60, 2);
    }

    #[test]
    /// Warm pi at precision -16, then compare 1/(-pi) with -(1/pi) at -60
    /// within two units. The nonzero input admits reciprocal sign normalization;
    /// no graph-shape or refinement-count assertion accompanies the comparison.
    fn inverse_of_negative_nonzero_value_normalizes_sign() {
        let base = Computable::pi();
        base.approx(-16);
        let value = base.clone().negate().inverse();
        let expected = base.inverse().negate();
        assert_close(value, expected, -60, 2);
    }

    #[test]
    /// Compare pi*(-1) with -pi at precision -60 within two integer units.
    /// The identity motivates a constructor rewrite, but this fixture checks
    /// numerical agreement rather than the resulting node kind.
    fn multiply_by_negative_one_collapses_to_negate() {
        let minus_one = Computable::rational(Rational::one().neg());
        let value = Computable::pi().multiply(minus_one);
        let expected = Computable::pi().negate();
        assert_close(value, expected, -60, 2);
    }

    #[test]
    /// Compare pi*(1/8) with pi shifted right by three bits at precision -60
    /// within two units. This witnesses exact binary scaling numerically without
    /// inspecting whether multiplication actually became an Offset node.
    fn multiply_by_power_of_two_fraction_collapses_to_shift() {
        let value =
            Computable::pi().multiply(Computable::rational(Rational::fraction(1, 8).unwrap()));
        let expected = Computable::pi().shift_right(3);
        assert_close(value, expected, -60, 2);
    }

    #[test]
    /// Compare pi*(-1/8) with the negation of pi shifted right by three bits,
    /// at precision -60 within two units. The assertion checks the signed scaling
    /// identity without requiring particular Negate or Offset node tags.
    fn multiply_by_negative_power_of_two_fraction_collapses_to_shift_and_negate() {
        let value =
            Computable::pi().multiply(Computable::rational(Rational::fraction(-1, 8).unwrap()));
        let expected = Computable::pi().shift_right(3).negate();
        assert_close(value, expected, -60, 2);
    }

    #[test]
    /// Compare (8*pi)^2 with pi^2 scaled by 2^6 at precision -60 within
    /// two integer units. This finite identity check does not inspect the rewrite
    /// or exercise overflow of the doubled binary exponent.
    fn square_of_power_of_two_scaled_value_collapses_to_shifted_square() {
        let value = Computable::pi()
            .multiply(Computable::rational(Rational::new(8)))
            .square();
        let expected = Computable::pi().square().shift_left(6);
        assert_close(value, expected, -60, 2);
    }

    #[test]
    /// Compare sqrt(((7/8)*pi)^2) with (7/8)*pi at precision -60 within
    /// two units. Positivity determines the principal root; the assertion does
    /// not establish that the constructor returned an existing node.
    fn sqrt_of_exactly_scaled_square_collapses_at_construction() {
        let value = Computable::pi()
            .multiply(Computable::rational(Rational::fraction(7, 8).unwrap()))
            .square()
            .sqrt();
        let expected =
            Computable::pi().multiply(Computable::rational(Rational::fraction(7, 8).unwrap()));
        assert_close(value, expected, -60, 2);
    }

    #[test]
    /// Require identical precision -60 samples for sqrt(49/64) and 7/8,
    /// using zero allowance. The expected principal root is rational and exactly
    /// representable at this binary precision; the test does not query an exact
    /// rational projection or prove equality from samples in general.
    fn sqrt_of_exact_rational_square_is_exact() {
        let value = Computable::rational(Rational::fraction(49, 64).unwrap()).sqrt();
        let expected = Computable::rational(Rational::fraction(7, 8).unwrap());
        assert_close(value, expected, -60, 0);
    }

    #[test]
    /// Compare sqrt(12) with twice the shared sqrt(3) construction at precision
    /// -60 within two units. This checks the positive-root identity numerically,
    /// without asserting allocation identity or actual shared-constant reuse.
    fn sqrt_squarefree_two_three_reuses_shared_constants() {
        let sqrt_twelve = Computable::rational(Rational::new(12)).sqrt();
        let expected = Computable::sqrt_constant(3)
            .unwrap()
            .multiply(Computable::rational(Rational::new(2)));
        assert_close(sqrt_twelve, expected, -60, 2);
    }

    #[test]
    /// Build two sqrt(2) handles and oppositely signed, binary-scaled products,
    /// then require exact_sign to certify their sum as zero. The construction
    /// calls are separate but may share native constants; no distinct allocation
    /// or numerical approximation is required by the assertion.
    fn independently_expanded_quadratic_products_cancel_exactly() {
        let left_sqrt = Computable::sqrt_rational(Rational::new(2));
        let right_sqrt = Computable::sqrt_rational(Rational::new(2));
        let positive = left_sqrt
            .clone()
            .multiply(right_sqrt.clone().shift_left(1))
            .shift_right(1);
        let negative = left_sqrt
            .multiply(right_sqrt.shift_left(1).negate())
            .shift_right(1);
        assert_eq!(positive.add(negative).exact_sign(), Some(Sign::NoSign));
    }

    #[test]
    /// Require oppositely signed products of sqrt(2) and 2*sqrt(2), each
    /// scaled by 1/2, to expose exact rational zero when added. This checks
    /// recoverable rational cancellation, beyond agreement of approximate samples.
    fn sign_normalization_exposes_scaled_product_cancellation() {
        let left = Computable::sqrt_rational(Rational::new(2));
        let right = Computable::sqrt_rational(Rational::new(2)).shift_left(1);
        let positive = left.clone().multiply(right.clone()).shift_right(1);
        let negative = left.multiply(right.negate()).shift_right(1);
        let sum = positive.add(negative);
        assert_eq!(sum.exact_rational(), Some(Rational::zero()));
    }

    #[test]
    /// Compare sqrt(2)^2 with 2 at precision -60 within two integer units.
    /// The positive radicand admits the identity; the fixture does not inspect
    /// whether construction eliminated the square and square-root nodes.
    fn square_of_sqrt_of_positive_value_collapses_at_construction() {
        let value = Computable::rational(Rational::new(2)).sqrt().square();
        let expected = Computable::rational(Rational::new(2));
        assert_close(value, expected, -60, 2);
    }

    #[test]
    /// Warm pi at precision -16, then compare 1/(2^5*pi) with 2^-5/pi
    /// at -60 within two units. This valid nonzero reciprocal identity checks
    /// sample agreement without inspecting the offset/inverse rewrite.
    fn inverse_of_shifted_nonzero_value_collapses_to_shifted_inverse() {
        let base = Computable::pi();
        base.approx(-16);
        let value = base.clone().shift_left(5).inverse();
        let expected = base.inverse().shift_right(5);
        assert_close(value, expected, -60, 2);
    }

    #[test]
    /// Require zero to expose zero sign/status and exact rational availability,
    /// with no magnitude exponent. Require -7/8 to expose negative/nonzero facts,
    /// exact rational availability and the exact binary magnitude exponent -1.
    /// These assertions check all four fields for the two selected snapshots.
    fn structural_facts_for_exact_rationals() {
        let zero = Computable::rational(Rational::zero()).structural_facts();
        assert_eq!(zero.sign, Some(RealSign::Zero));
        assert_eq!(zero.zero, ZeroKnowledge::Zero);
        assert!(zero.exact_rational);
        assert_eq!(zero.magnitude, None);

        let negative = Computable::rational(Rational::fraction(-7, 8).unwrap()).structural_facts();
        assert_eq!(negative.sign, Some(RealSign::Negative));
        assert_eq!(negative.zero, ZeroKnowledge::NonZero);
        assert!(negative.exact_rational);
        assert_eq!(
            negative.magnitude,
            Some(MagnitudeBits {
                msd: -1,
                exact_msd: true,
            })
        );
    }

    #[test]
    /// Require pi to expose positive/nonzero facts, no directly available exact
    /// rational representation, and exact binary magnitude exponent one.
    /// The snapshot assertions do not measure cache activity or traversal work.
    fn structural_facts_for_shared_constant() {
        let facts = Computable::pi().structural_facts();
        assert_eq!(facts.sign, Some(RealSign::Positive));
        assert_eq!(facts.zero, ZeroKnowledge::NonZero);
        assert!(!facts.exact_rational);
        assert_eq!(
            facts.magnitude,
            Some(MagnitudeBits {
                msd: 1,
                exact_msd: true,
            })
        );
    }

    #[test]
    /// Require signed nonzero facts and exact magnitude exponents for pi-3,
    /// 3-pi and 2*pi-6: respectively positive/-3, negative/-3 and positive/-2.
    /// Also require pi-3 to have positive sign at floor zero. These assertions
    /// exercise constant-offset certificates without counting refinement calls.
    fn structural_facts_for_constant_rational_offset_certificates() {
        let pi_minus_three = Computable::pi().add(Computable::rational(Rational::new(-3)));
        let facts = pi_minus_three.structural_facts();
        assert_eq!(facts.sign, Some(RealSign::Positive));
        assert_eq!(facts.zero, ZeroKnowledge::NonZero);
        assert_eq!(
            facts.magnitude,
            Some(MagnitudeBits {
                msd: -3,
                exact_msd: true,
            })
        );
        assert_eq!(pi_minus_three.sign_until(0), Some(RealSign::Positive));

        let three_minus_pi = Computable::rational(Rational::new(3)).add(Computable::pi().negate());
        let facts = three_minus_pi.structural_facts();
        assert_eq!(facts.sign, Some(RealSign::Negative));
        assert_eq!(facts.zero, ZeroKnowledge::NonZero);
        assert_eq!(
            facts.magnitude,
            Some(MagnitudeBits {
                msd: -3,
                exact_msd: true,
            })
        );

        let two_pi_minus_six = Computable::pi()
            .shift_left(1)
            .add(Computable::rational(Rational::new(-6)));
        let facts = two_pi_minus_six.structural_facts();
        assert_eq!(facts.sign, Some(RealSign::Positive));
        assert_eq!(facts.zero, ZeroKnowledge::NonZero);
        assert_eq!(
            facts.magnitude,
            Some(MagnitudeBits {
                msd: -2,
                exact_msd: true,
            })
        );
    }

    #[test]
    /// Check Zero for rational zero and NonZero for -7/8, pi and pi-22/7.
    /// These inputs admit structural nonzero proofs. The test checks returned
    /// statuses; it does not instrument refinement or require empty caches.
    fn zero_status_uses_structural_facts_without_refinement() {
        assert_eq!(
            Computable::rational(Rational::zero()).zero_status(),
            ZeroKnowledge::Zero
        );
        assert_eq!(
            Computable::rational(Rational::fraction(-7, 8).unwrap()).zero_status(),
            ZeroKnowledge::NonZero
        );
        assert_eq!(Computable::pi().zero_status(), ZeroKnowledge::NonZero);

        let near_pi =
            Computable::pi().add(Computable::rational(Rational::fraction(-22, 7).unwrap()));
        assert_eq!(near_pi.zero_status(), ZeroKnowledge::NonZero);
    }

    #[test]
    /// Require pi-3 to have positive sign with floors zero and -8.
    /// Its structural certificate permits the coarse answer; these two successful
    /// queries do not test an undecided floor boundary or count internal precision.
    fn sign_until_respects_precision_floor() {
        let near_pi = Computable::pi().add(Computable::rational(Rational::new(-3)));

        assert_eq!(near_pi.sign_until(0), Some(RealSign::Positive));
        assert_eq!(near_pi.sign_until(-8), Some(RealSign::Positive));
    }

    #[test]
    /// Require -(1/((-7/8)*pi)) to have positive sign with floor zero.
    /// The nonzero construction preserves sign evidence; the assertion does not
    /// instrument approximation calls or establish a general no-refinement bound.
    fn sign_until_uses_structural_bounds_without_refinement() {
        let value = Computable::pi()
            .multiply(Computable::rational(Rational::fraction(-7, 8).unwrap()))
            .inverse()
            .negate();

        assert_eq!(value.sign_until(0), Some(RealSign::Positive));
    }

    #[test]
    /// Require 8-1/8=63/8 to have positive sign with floor zero and binary
    /// magnitude exponent two with floor -4. The rational sum can fold exactly;
    /// these result checks do not isolate a general dominant-term proof path.
    fn add_with_dominant_term_has_structural_bound() {
        let value = Computable::integer(BigInt::from(8))
            .add(Computable::rational(Rational::fraction(-1, 8).unwrap()));
        assert_eq!(value.sign_until(0), Some(RealSign::Positive));
        assert_eq!(value.msd(-4), Some(2));
    }

    #[test]
    /// Require 1/2-(3/8)*sqrt(2) to be nonzero and negative at sign floor -64.
    /// The exact comparison 1/4 < 9/32 proves the negative radical term has
    /// larger magnitude; the fixture checks sign/zero facts, not sample closeness.
    fn opposite_sign_quadratic_surd_is_certified_nonzero() {
        let half = Computable::rational(Rational::fraction(1, 2).unwrap());
        let negative_radical = Computable::rational(Rational::new(2))
            .sqrt()
            .multiply_rational(Rational::fraction(-3, 8).unwrap());
        let sum = half.add(negative_radical);

        assert_eq!(sum.zero_status(), ZeroKnowledge::NonZero);
        assert_eq!(sum.sign_until(-64), Some(RealSign::Negative));
    }

    #[test]
    /// Require the tolerance comparison of pi+2^-200 with pi at exponent -128
    /// to return Equal. Their exact values differ, so this result means the
    /// comparison did not separate the perturbation; it does not authorize
    /// removing the term from the represented expression.
    fn add_ignores_tiny_term_at_target_precision() {
        let big = Computable::pi();
        let tiny = Computable::rational(
            Rational::from_bigint_fraction(BigInt::from(1), BigUint::from(1_u8) << 200).unwrap(),
        );
        assert_eq!(
            big.clone().add(tiny).compare_absolute(&big, -128),
            Ordering::Equal
        );
    }

    #[test]
    /// Subtract the shared pi base from pi-2^-200 and compare the residual
    /// with -2^-200 at tolerance exponent -180. This checks the cancellation
    /// path's result; compare_absolute can use exact rational evidence even below
    /// its tolerance, while Equal is not a general exact-equality certificate.
    fn add_does_not_ignore_tiny_opposite_sign_term() {
        let big = Computable::pi();
        let tiny = Computable::rational(
            Rational::from_bigint_fraction(BigInt::from(-1), BigUint::from(1_u8) << 200).unwrap(),
        );
        let sum = big.clone().add(tiny.clone());
        let delta = sum.add(big.negate());
        assert_eq!(delta.compare_absolute(&tiny, -180), Ordering::Equal);
    }

    #[test]
    /// Apply x -> -(1/((-7/8)*x)) 2,000 times to warmed pi, then require
    /// positive sign at floor zero and agreement with pi at -60 within two units.
    /// The transform is the involution 8/(7*x) on nonzero inputs; an even count
    /// returns pi. Constructor simplification means iteration count alone does
    /// not establish retained depth, stack usage or a total-resource bound.
    fn deep_structural_bound_chain() {
        let scale = Computable::rational(Rational::fraction(-7, 8).unwrap());
        let mut value = Computable::pi();
        value.approx(-16);
        for _ in 0..2000 {
            value = value.multiply(scale.clone()).inverse().negate();
        }
        assert_eq!(value.sign_until(0), Some(RealSign::Positive));
        assert_close(value, Computable::pi(), -60, 2);
    }

    #[test]
    /// Double a shared exp(pi)-100 expression through 128 additions and require
    /// cheap_bound to return Unknown. This guards completion of a repeated-sharing
    /// workload while preserving conservative facts; it does not assert visit
    /// counts, retained node count or a bound on total traversal work.
    fn structural_bound_walk_reuses_shared_dag_subtrees() {
        // `exp(pi) - 100` has no cheap structural bound. Repeatedly sharing it
        // under addition makes the logical expression tree exponential while
        // the immutable DAG remains tiny. The nonrecursive bound walk must
        // cache each completed node so the second edge reuses the first proof.
        let mut value = Computable::pi()
            .exp()
            .add(Computable::integer(BigInt::from(-100)));
        for _ in 0..128 {
            value = value.clone().add(value);
        }

        assert_eq!(value.cheap_bound(), BoundInfo::Unknown);
    }

    #[test]
    /// Construct two matching shared exp(pi)-100 graphs and one exp(pi)-101
    /// graph, each doubled through 128 additions. Require structural equality
    /// for the matching pair and inequality for the differing constants.
    /// The finite shared-graph regression does not instrument visits or prove
    /// that each pair was visited exactly once.
    fn structural_equality_visits_shared_dag_pairs_once() {
        let mut left = Computable::pi()
            .exp()
            .add(Computable::integer(BigInt::from(-100)));
        let mut right = Computable::pi()
            .exp()
            .add(Computable::integer(BigInt::from(-100)));
        let mut different = Computable::pi()
            .exp()
            .add(Computable::integer(BigInt::from(-101)));
        for _ in 0..128 {
            left = left.clone().add(left);
            right = right.clone().add(right);
            different = different.clone().add(different);
        }

        assert!(Computable::internal_structural_eq(&left, &right));
        assert!(!Computable::internal_structural_eq(&left, &different));
    }

    #[test]
    /// Compare sine, cosine and tangent at 2^200*pi+7/5 with the corresponding
    /// functions at 7/5. The exact even pi multiple preserves all three values.
    /// Require tolerance-comparison Equal at -80 for sine/cosine and -72 for
    /// tangent; these native consistency checks do not count reduction work.
    fn huge_trig_arguments_reduce_correctly() {
        let huge_multiple = BigInt::from(1_u8) << 200;
        let offset = Computable::rational(Rational::fraction(7, 5).unwrap());
        let huge = Computable::pi()
            .multiply(Computable::integer(huge_multiple))
            .add(offset.clone());

        assert_eq!(
            huge.clone()
                .sin()
                .compare_absolute(&offset.clone().sin(), -80),
            Ordering::Equal
        );
        assert_eq!(
            huge.clone()
                .cos()
                .compare_absolute(&offset.clone().cos(), -80),
            Ordering::Equal
        );
        assert_eq!(
            huge.tan().compare_absolute(&offset.tan(), -72),
            Ordering::Equal
        );
    }

    #[test]
    /// Check sine, cosine and tangent of the exact integer 1,000,000 against
    /// three stored precision -32 samples, allowing eight integer units each.
    /// The expected signs distinguish their quadrants without a dispatch assertion
    /// or a guarantee for arbitrary large rational inputs.
    fn exact_large_rational_trig_uses_correct_quadrant() {
        let million = Computable::rational(Rational::new(1_000_000));

        assert_approx(million.clone().sin(), -32, "-1503210646", 8);
        assert_approx(million.clone().cos(), -32, "4023319752", 8);
        assert_approx(million.tan(), -32, "-1604704811", 8);
    }

    #[test]
    /// Check sine, cosine and tangent of exact 10^30 at precision -72.
    /// Stored samples allow eight units for sine/cosine and sixteen for tangent;
    /// these finite reduction fixtures check values and signs, not reduction cost.
    fn exact_huge_rational_trig_uses_correct_quadrant() {
        let huge = Rational::new(10).powi(BigInt::from(30)).unwrap();
        let direct = Computable::rational(huge.clone());

        assert_approx(direct.clone().sin(), -72, "-425565037129932206620", 8);
        assert_approx(direct.clone().cos(), -72, "-4703152091704373381319", 8);
        assert_approx(direct.tan(), -72, "427303652622316740317", 16);
    }

    #[test]
    /// Check sine, cosine and tangent of exact 6^(6^6), a 120,605-bit integer.
    /// At precision -128 allow eight units from the stored sine/cosine samples
    /// and sixteen for tangent. This large reduction workload targets shared-pi
    /// reuse, but its assertions do not count pi evaluations or prove a single
    /// high-precision pass, despite the fixture name.
    fn many_digits_exact_integer_trig_uses_one_high_precision_pi_pass() {
        // Many Digits C08: the exact argument has 120,605 bits. Besides being
        // a useful quadrant oracle, this crosses the cache-aware reduction
        // threshold so the quotient estimate warms pi deeply enough for the
        // final residual instead of immediately recomputing pi.
        let argument = BigInt::from(6_u8).pow(6_u32.pow(6));
        let direct = Computable::integer(argument);

        assert_approx(
            direct.clone().sin(),
            -128,
            "324613637756746780497943680818791265673",
            8,
        );
        assert_approx(
            direct.clone().cos(),
            -128,
            "-102068973834597634010659370575740411979",
            8,
        );
        assert_approx(
            direct.tan(),
            -128,
            "-1082212280978570270357125515810836172498",
            16,
        );
    }

    #[test]
    /// Check tan(1/5) and tan(7/5) against stored precision -32 samples,
    /// allowing two integer units each. Both exact rational arguments avoid
    /// half-pi poles and exercise small and near-half-pi evaluation ranges.
    fn tan_small_and_medium_arguments() {
        let one_fifth = Computable::rational(Rational::fraction(1, 5).unwrap());
        assert_approx(one_fifth.tan(), -32, "870632973", 2);

        let seven_fifths = Computable::rational(Rational::fraction(7, 5).unwrap());
        assert_approx(seven_fifths.tan(), -32, "24901720944", 2);
    }

    #[test]
    /// Check tan(pi/2-1/64)=cot(1/64) against its stored precision -32
    /// sample within eight units. The exact displacement avoids the pole;
    /// this fixture does not exercise evaluation at an undefined tangent input.
    fn tan_near_half_pi() {
        let epsilon = Computable::rational(Rational::fraction(1, 64).unwrap());
        let near_half_pi = pi_times(Rational::fraction(1, 2).unwrap()).add(epsilon.negate());
        assert_approx(near_half_pi.tan(), -32, "274855536959", 8);
    }

    #[test]
    /// Require ln(sqrt(pi)) to produce the stored integer 629321910077
    /// at precision -40. This fixes one composed native sample; equality to
    /// that integer is not exact equality of the underlying transcendental value.
    fn ln_sqrt_pi() {
        let pi = Computable::pi();
        let sqrt = Computable::sqrt(pi);
        let ln = Computable::ln(sqrt);
        let correct: BigInt = "629321910077".parse().unwrap();
        assert_eq!(ln.approx(-40), correct);
    }

    #[test]
    /// Compare ln(1024) with 10*ln(2) at precision -40 within two units.
    /// The positive rational input admits exact power-of-two range reduction;
    /// this assertion checks samples without inspecting the resulting graph.
    fn ln_large_power_of_two() {
        let value = Computable::rational(Rational::new(1024));
        let ten = Computable::rational(Rational::new(10));
        assert_close(value.ln(), ten.multiply(Computable::ln2()), -40, 2);
    }

    #[test]
    /// Compare ln(1/1024) with -10*ln(2) at precision -40 within two units.
    /// The exact positive dyadic input checks the sign of binary log scaling,
    /// without asserting shared-node identity or a specific reduction path.
    fn ln_tiny_power_of_two() {
        let denominator = BigUint::from(1_u8) << 10;
        let value = Computable::rational(
            Rational::from_bigint_fraction(BigInt::from(1), denominator).unwrap(),
        );
        let ten = Computable::rational(Rational::new(10));
        assert_close(value.ln(), ten.multiply(Computable::ln2()).negate(), -40, 2);
    }

    #[test]
    /// Compare ln(3/1024) with ln(3)-10*ln(2) at precision -40 within two
    /// integer units. Both constructions retain exact positive rational data;
    /// this is a native identity consistency check rather than an external oracle.
    fn ln_exact_binary_scaled_rational() {
        let denominator = BigUint::from(1_u8) << 10;
        let value = Computable::rational(
            Rational::from_bigint_fraction(BigInt::from(3), denominator).unwrap(),
        );
        let expected = Computable::rational(Rational::new(3))
            .ln()
            .add(Computable::rational(Rational::new(-10)).multiply(Computable::ln2()));
        assert_close(value.ln(), expected, -40, 2);
    }

    #[test]
    /// Compare ln(45/14) with 2*ln(3)+ln(5)-ln(2)-ln(7), built from the
    /// shared prime-log constructors. Require precision -50 samples within three
    /// units. The factorization motivates reuse, but the test does not inspect
    /// allocation sharing or which constants the first construction retains.
    fn ln_smooth_rational_reuses_shared_prime_logs() {
        let value = Computable::rational(Rational::fraction(45, 14).unwrap());
        let expected = Computable::ln_constant(3)
            .unwrap()
            .multiply(Computable::rational(Rational::new(2)))
            .add(Computable::ln_constant(5).unwrap())
            .add(Computable::ln_constant(2).unwrap().negate())
            .add(Computable::ln_constant(7).unwrap().negate());
        assert_close(value.ln(), expected, -50, 3);
    }

    #[test]
    /// Compare sqrt(2)^2 with exact 2 at precision -40 within two units.
    /// The positive radicand admits the identity; construction may simplify it,
    /// so the test does not require both numerical kernels to run.
    fn sqrt_square_round_trip() {
        let two = Computable::rational(Rational::new(2));
        let sqrt_two = two.clone().sqrt();
        assert_close(sqrt_two.square(), two, -40, 2);
    }

    #[test]
    /// Compare exp(ln(47/32)) with the original positive rational at precision
    /// -40 within two units. This finite round trip targets a log range boundary;
    /// it neither independently certifies both kernels nor asserts their dispatch.
    fn ln_near_prescaled_limit_round_trip() {
        let value = Computable::rational(Rational::fraction(47, 32).unwrap());
        assert_close(value.clone().ln().exp(), value, -40, 2);
    }

    #[test]
    /// Compare erf(0) with zero at precision -160, and erf(1/2), erf(1),
    /// erfc(1) and erfcx(1) with stored decimal rational approximants at -90.
    /// Each sample pair allows two units. The finite decimals are reference
    /// approximations, not claims that these transcendental values are rational.
    fn erf_known_values() {
        assert_close(Computable::zero().erf(), Computable::zero(), -160, 2);
        assert_close(
            Computable::rational(Rational::fraction(1, 2).unwrap()).erf(),
            Computable::rational(
                "0.5204998778130465376827466538919645287364"
                    .parse()
                    .unwrap(),
            ),
            -90,
            2,
        );
        assert_close(
            Computable::one().erf(),
            Computable::rational(
                "0.8427007929497148693412206350826092592960"
                    .parse()
                    .unwrap(),
            ),
            -90,
            2,
        );
        assert_close(
            Computable::one().erfc(),
            Computable::rational(
                "0.1572992070502851306587793649173907407040"
                    .parse()
                    .unwrap(),
            ),
            -90,
            2,
        );
        assert_close(
            Computable::one().erfcx(),
            Computable::rational(
                "0.4275835761558070044107503444905151808202"
                    .parse()
                    .unwrap(),
            ),
            -90,
            2,
        );
    }

    #[test]
    /// Check seven standard-normal quantities against stored decimal rational
    /// approximants at precision -120 within two units: density at zero, CDF
    /// and survival at one, mass from zero to one, and log CDF, log survival
    /// and log density at zero. These selected finite references do not qualify
    /// general tails or treat the decimals as exact distribution values.
    fn normal_density_and_cdf_known_values() {
        assert_close(
            Computable::zero().dnorm(),
            Computable::rational(
                "0.39894228040143267793994605993438186847585863"
                    .parse()
                    .unwrap(),
            ),
            -120,
            2,
        );
        assert_close(
            Computable::one().pnorm(),
            Computable::rational(
                "0.8413447460685429485852325456320379224779"
                    .parse()
                    .unwrap(),
            ),
            -120,
            2,
        );
        assert_close(
            Computable::one().normal_sf(),
            Computable::rational(
                "0.1586552539314570514147674543679620775221"
                    .parse()
                    .unwrap(),
            ),
            -120,
            2,
        );
        assert_close(
            Computable::normal_interval(Computable::zero(), Computable::one()),
            Computable::rational(
                "0.3413447460685429485852325456320379224779"
                    .parse()
                    .unwrap(),
            ),
            -120,
            2,
        );
        assert_close(
            Computable::zero().log_pnorm(),
            Computable::rational(
                "-0.6931471805599453094172321214581765680755"
                    .parse()
                    .unwrap(),
            ),
            -120,
            2,
        );
        assert_close(
            Computable::zero().log_normal_sf(),
            Computable::rational(
                "-0.6931471805599453094172321214581765680755"
                    .parse()
                    .unwrap(),
            ),
            -120,
            2,
        );
        assert_close(
            Computable::zero().log_dnorm(),
            Computable::rational(
                "-0.9189385332046727417803297364056176398614"
                    .parse()
                    .unwrap(),
            ),
            -120,
            2,
        );
    }

    #[test]
    /// Require positive exact signs for erfc(1), erfcx(1), normal survival at
    /// one and mass from zero to one; require zero for equal interval endpoints.
    /// Also require negative signs for log CDF, log survival and log density at
    /// one. The eight assertions inspect sign facts without numerical samples.
    fn normal_tail_nodes_have_structural_signs() {
        let x = Computable::one();
        assert_eq!(x.clone().erfc().exact_sign(), Some(Sign::Plus));
        assert_eq!(x.clone().erfcx().exact_sign(), Some(Sign::Plus));
        assert_eq!(x.clone().normal_sf().exact_sign(), Some(Sign::Plus));
        assert_eq!(
            Computable::normal_interval(Computable::zero(), Computable::one()).exact_sign(),
            Some(Sign::Plus)
        );
        assert_eq!(
            Computable::normal_interval(Computable::one(), Computable::one()).exact_sign(),
            Some(Sign::NoSign)
        );
        assert_eq!(x.clone().log_pnorm().exact_sign(), Some(Sign::Minus));
        assert_eq!(x.clone().log_normal_sf().exact_sign(), Some(Sign::Minus));
        assert_eq!(x.log_dnorm().exact_sign(), Some(Sign::Minus));
    }

    #[test]
    /// Reconstruct one as sqrt(2)*sqrt(2)/2 without a direct rational projection.
    /// The raw positive-acos node must sample as zero while exact_sign stays
    /// unknown, even though the inverse-trig linear recognizer proves zero;
    /// its bounded comparison with zero still declines. Native acos normalization
    /// must instead certify zero and compare equal. Equal reconstructed normal
    /// interval endpoints must also yield zero, while reversing zero and one
    /// yields a negative signed CDF difference. This is in-memory construction
    /// replay, not a serialized or fresh-process replay test.
    fn exact_endpoint_replays_do_not_gain_nonzero_certificates() {
        let root_two = Computable::sqrt_rational(Rational::new(2));
        let replayed_one = root_two
            .clone()
            .multiply(root_two)
            .multiply_rational(Rational::fraction(1, 2).unwrap());
        assert_eq!(replayed_one.exact_rational(), None);

        let raw_acos = Computable::acos_positive(replayed_one.clone());
        assert_eq!(raw_acos.approx(-96), BigInt::zero());
        assert_eq!(raw_acos.exact_sign(), None);
        assert_eq!(raw_acos.inverse_trig_linear_sign(), Some(Sign::NoSign));
        assert_eq!(
            raw_acos.try_compare_to_until(&Computable::zero(), -64),
            None
        );

        let normalized_acos = replayed_one.clone().acos();
        assert_eq!(normalized_acos.exact_sign(), Some(Sign::NoSign));
        assert_eq!(
            normalized_acos.try_compare_to(&Computable::zero()),
            Some(Ordering::Equal)
        );

        let interval = Computable::normal_interval(replayed_one, Computable::one());
        assert_eq!(interval.approx(-96), BigInt::zero());
        assert_eq!(interval.exact_sign(), Some(Sign::NoSign));

        let reversed = Computable::normal_interval(Computable::one(), Computable::zero());
        assert_eq!(reversed.exact_sign(), Some(Sign::Minus));
    }

    #[test]
    /// Require expm1 at +/-1/1,000,000 to preserve the argument's exact sign.
    /// Compare the positive result with a stored decimal rational approximant at
    /// precision -120 within two units, exercising a small nonzero residual
    /// without claiming that its decimal reference is the exact exponential.
    fn expm1_preserves_small_argument_and_sign() {
        let tiny = Computable::rational(Rational::fraction(1, 1_000_000).unwrap());
        assert_eq!(tiny.clone().expm1().exact_sign(), Some(Sign::Plus));
        assert_eq!(
            tiny.clone().negate().expm1().exact_sign(),
            Some(Sign::Minus)
        );
        assert_close(
            tiny.expm1(),
            Computable::rational("0.0000010000005000001666667083333416667".parse().unwrap()),
            -120,
            2,
        );
    }

    #[test]
    /// Check expm1 on 177 input cases using fresh results and forward/reverse
    /// precision histories: rational grids in [-8,8], integers through +/-10000,
    /// six arguments around +/-1/2 and +/-2^-512. The 3,648 sample checks use
    /// 16384-bit outward MPFR expm1 bounds with nearest-rounded final error
    /// comparisons. Fresh result nodes may still use shared constant caches;
    /// this finite corpus does not supply a total-resource or correct-rounding
    /// contract.
    fn expm1_range_guard_and_cache_orders_match_directed_mpfr() {
        use rug::{Float, Integer, Rational as RugRational, float::Round};
        crate::mpfr_test::cleanup_on_thread_exit();

        /// Check one exact rational input at each requested precision in three histories.
        /// Round the input and monotone expm1 outward at 16384 bits, evaluating expm1
        /// directly so tiny residuals are not lost by subtracting one from rounded exp.
        /// For each result require both scaled endpoint differences to be at most one.
        /// Integer conversion and final subtraction use nearest-rounded Float operations;
        /// this is not exact-rational enclosure arithmetic or a rounding-mode guarantee.
        ///
        /// Build a fresh result for each request, then reuse separate results in the
        /// supplied and reversed precision orders. Shared constants may already be warm.
        /// The precision allocation covers this caller's inputs through +/-10000 and
        /// requests through -1024, not arbitrary magnitudes. The caller registers MPFR
        /// cleanup; this helper adds no separate work, memory or cancellation limit.
        fn check(input: Rational, precisions: &[Precision]) {
            // e^10000 needs over 14,000 integer bits before absolute guards.
            let bits = 16_384;
            let mut numerator =
                Integer::from_str_radix(&input.numerator().to_string(), 10).unwrap();
            if input.sign() == Sign::Minus {
                numerator = -numerator;
            }
            let oracle = RugRational::from((
                numerator,
                Integer::from_str_radix(&input.denominator().to_string(), 10).unwrap(),
            ));
            let mut low = Float::with_val_round(bits, &oracle, Round::Down).0;
            let mut high = Float::with_val_round(bits, &oracle, Round::Up).0;
            // Evaluate expm1 directly: subtracting one from a rounded exp
            // would erase the tiny inputs this kernel is intended to preserve.
            low.exp_m1_round(Round::Down);
            high.exp_m1_round(Round::Up);
            let make = || Computable::rational(input.clone()).expm1();
            let compare = |value: &Computable, precision: Precision| {
                let actual = value.approx(precision);
                let actual = Float::with_val(
                    bits,
                    Integer::from_str_radix(&actual.to_string(), 10).unwrap(),
                );
                let mut lower = low.clone();
                let mut upper = high.clone();
                lower >>= precision;
                upper >>= precision;
                assert!(
                    Float::with_val(bits, &actual - lower).abs() <= 1
                        && Float::with_val(bits, &actual - upper).abs() <= 1,
                    "expm1({input}), precision={precision} violates one-unit bound"
                );
            };
            for &precision in precisions {
                compare(&make(), precision);
            }
            let ascending = make();
            for &precision in precisions {
                compare(&ascending, precision);
            }
            let descending = make();
            for &precision in precisions.iter().rev() {
                compare(&descending, precision);
            }
        }

        let precisions = [4, 1, 0, -1, -8, -64, -256];
        for denominator in [3_u64, 7] {
            for numerator in -(8 * denominator as i64)..=8 * denominator as i64 {
                check(
                    Rational::fraction(numerator, denominator).unwrap(),
                    &precisions,
                );
            }
        }
        for numerator in [-10_000, -4_096, -17, 0, 17, 4_096, 10_000] {
            check(Rational::new(numerator), &[4, 1, -64, -256]);
        }
        for numerator in [-9, -8, -7, 7, 8, 9] {
            check(Rational::fraction(numerator, 16).unwrap(), &precisions);
        }
        for sign in [-1, 1] {
            check(
                Rational::from_bigint_fraction(BigInt::from(sign), BigUint::one() << 512).unwrap(),
                &[1, 0, -511, -512, -513, -1024],
            );
        }
    }

    #[test]
    /// At precision one, require expm1(-32) to return zero using retained
    /// negative sign evidence while leaving its input sample cache empty.
    /// Then bypass constructor facts for -32 and 3/2: evaluation must populate
    /// the input cache and return respectively zero or one of the allowed integers
    /// 1 and 2. The raw-node cases test initially unknown range evidence;
    /// they do not perform serialization or assert a fixed refinement count.
    fn expm1_coarse_shortcut_requires_a_proven_range() {
        let negative = Computable::rational(Rational::new(-32));
        let value = negative.clone().expm1();
        assert_eq!(negative.immediate_sign(), Some(RealSign::Negative));
        assert!(value.approx(1).is_zero());
        assert!(
            negative.cached().is_none(),
            "retained sign needs no evaluation"
        );

        for (numerator, denominator) in [(-32, 1), (3, 2)] {
            // Bypass constructor sign analysis to exercise inconclusive facts,
            // as can also occur when a serialized node is first evaluated.
            let input = Computable {
                internal: Arc::new(Node::new(
                    Approximation::Ratio(Rational::fraction(numerator, denominator).unwrap()),
                    BoundCache::Invalid,
                    ExactSignCache::Invalid,
                )),
                signal: None,
            };
            assert_eq!(input.immediate_sign(), None);
            let value = Computable {
                internal: Arc::new(Node::new(
                    Approximation::Expm1(input.clone()),
                    BoundCache::Invalid,
                    ExactSignCache::Invalid,
                )),
                signal: None,
            };
            let actual = value.approx(1);
            if numerator < 0 {
                assert!(actual.is_zero());
            } else {
                assert!(actual == BigInt::from(1) || actual == BigInt::from(2));
            }
            assert!(input.cached().is_some(), "unknown range must be checked");
        }
    }

    #[test]
    /// Construct the CDF at exact two and compare its quantile with two at
    /// precision -120 within two units, supplying a seed derived from 1.9999_f64.
    /// The seed is only a hint. Retained native CDF identities can recover the
    /// rational inverse before numerical search, so this round trip does not
    /// require Newton iteration or independently certify the CDF implementation.
    fn normal_quantile_inverts_cdf() {
        let two = Computable::rational(Rational::new(2));
        let p = two.clone().pnorm();
        let seed = BigInt::from((1.9999_f64 * f64::from(1_u32 << 13)).round() as i64);
        let q = Computable::normal_quantile(p, seed, -13);
        assert_close(q, two, -120, 2);
    }

    #[test]
    /// Require exact integer addition 3+5 to sample as 256 at precision -5.
    /// The output integer represents eight in units of 2^-5; this is a finite
    /// leaf-arithmetic check, not a general approximate-addition error proof.
    fn add() {
        let three: BigInt = "3".parse().unwrap();
        let five: BigInt = "5".parse().unwrap();
        let a = Computable::integer(three);
        let b = Computable::integer(five);
        let c = Computable::add(a, b);
        let answer: BigInt = "256".parse().unwrap();
        assert_eq!(answer, c.approx(-5));
    }

    #[test]
    /// Cancel a shared pi term from three nested sum arrangements containing
    /// 2^-5000. Require each result to match the tiny term structurally and
    /// retain a positive exact sign, so cancellation preserves a residual far
    /// below ordinary display precision without using sample agreement.
    fn add_cancels_structurally_shared_term_across_nested_sum() {
        let tiny = Computable::rational(
            Rational::from_bigint_fraction(BigInt::one(), BigUint::one() << 5000_usize).unwrap(),
        );
        let pi = Computable::pi();

        for reduced in [
            pi.clone().add(tiny.clone()).add(pi.clone().negate()),
            pi.clone().negate().add(tiny.clone().add(pi.clone())),
            tiny.clone().add(pi.clone()).add(pi.negate()),
        ] {
            assert!(Computable::internal_structural_eq(&reduced, &tiny));
            assert_eq!(reduced.exact_sign(), Some(Sign::Plus));
        }
    }

    #[test]
    /// Require both orders of (sqrt(2)+sqrt(3))-(sqrt(3)+sqrt(2)) to expose
    /// exact rational zero and zero sign. A nearby unequal pair leaves -sqrt(2)
    /// and must be negative. These cases guard recognition of commuted pairs
    /// without asserting general canonical reordering or a dispatch count.
    fn add_cancels_a_commuted_exact_pair_without_general_reordering() {
        let root_two = Computable::sqrt_rational(Rational::new(2));
        let root_three = Computable::sqrt_rational(Rational::new(3));
        let forward = root_two.clone().add(root_three.clone());
        let reverse = root_three.clone().add(root_two.clone());

        for zero in [
            forward.clone().add(reverse.clone().negate()),
            reverse.negate().add(forward),
        ] {
            assert_eq!(zero.exact_rational(), Some(Rational::zero()));
            assert_eq!(zero.exact_sign(), Some(Sign::NoSign));
        }

        let nonzero = root_two.clone().add(Computable::one()).add(
            Computable::one()
                .add(root_two.multiply_rational(Rational::new(2)))
                .negate(),
        );
        assert_eq!(nonzero.exact_sign(), Some(Sign::Minus));
    }

    #[test]
    /// Require two nested arrangements of -sqrt(5) and cancelling +/-3
    /// constants to recover the original root expression structurally.
    /// The assertion checks retained structure, not only its numerical value.
    fn add_folds_rational_terms_across_nested_sum() {
        let root_five = Computable::sqrt_rational(Rational::new(5)).negate();
        for reduced in [
            Computable::integer(BigInt::from(-3))
                .add(root_five.clone())
                .add(Computable::integer(BigInt::from(3))),
            Computable::integer(BigInt::from(3))
                .add(root_five.clone().add(Computable::integer(BigInt::from(-3)))),
        ] {
            assert!(Computable::internal_structural_eq(&reduced, &root_five));
        }
    }

    #[test]
    /// Require zero signs for (4-2*sqrt(2))*sqrt(2)+4-4*sqrt(2) and
    /// 1/(1+sqrt(2))+1-sqrt(2). The defining square relation and the nonzero
    /// conjugate denominator prove both identities; the fixture checks exact-sign
    /// recognition without specifying which internal proof path succeeds.
    fn exact_sign_reduces_quadratic_surd_field_identities() {
        let root_two = Computable::sqrt_rational(Rational::new(2));
        let collapse_distance = Computable::rational(Rational::new(4))
            .add(root_two.clone().multiply_rational(Rational::new(-2)));
        let expanded_zero = collapse_distance
            .multiply(root_two.clone())
            .add(Computable::rational(Rational::new(4)))
            .add(root_two.clone().multiply_rational(Rational::new(-4)));
        assert_eq!(expanded_zero.exact_sign(), Some(Sign::NoSign));

        let conjugate_zero = Computable::one()
            .add(root_two.clone())
            .inverse()
            .add(Computable::one())
            .add(root_two.negate());
        assert_eq!(conjugate_zero.exact_sign(), Some(Sign::NoSign));
    }

    #[test]
    /// Require sqrt(2)-1 to have positive exact sign and sqrt(2)-2 negative
    /// exact sign. The inequalities 1 < sqrt(2) < 2 provide independent expected
    /// orders for these nonzero quadratic-surd expressions.
    fn exact_sign_orders_nonzero_quadratic_surds() {
        let root_two = Computable::sqrt_rational(Rational::new(2));
        let positive = root_two
            .clone()
            .add(Computable::rational(Rational::new(-1)));
        let negative = root_two.add(Computable::rational(Rational::new(-2)));

        assert_eq!(positive.exact_sign(), Some(Sign::Plus));
        assert_eq!(negative.exact_sign(), Some(Sign::Minus));
    }

    #[test]
    /// Use the negative argument sqrt(2)-2 to make -2*atan(argument) positive.
    /// With a subtracted pi/8, require a positive -64 sample and exact_sign,
    /// while the inverse-trig linear helper declines. With added pi/8, require
    /// both sign queries to prove positive. The opposed case is sampled first,
    /// so this fixture does not establish a cold exact-sign decision path.
    fn inverse_atan_linear_sign_includes_the_argument_sign() {
        let negative_argument = Computable::sqrt_rational(Rational::new(2))
            .add(Computable::rational(Rational::new(-2)));
        assert_eq!(negative_argument.exact_sign(), Some(Sign::Minus));

        let positive_atan_term = negative_argument
            .atan()
            .multiply_rational(Rational::new(-2));
        let opposed = positive_atan_term
            .clone()
            .add(Computable::pi().multiply_rational(Rational::fraction(-1, 8).unwrap()));

        assert!(opposed.approx(-64) > BigInt::zero());
        assert_eq!(opposed.inverse_trig_linear_sign(), None);
        assert_eq!(opposed.exact_sign(), Some(Sign::Plus));

        let aligned = positive_atan_term
            .add(Computable::pi().multiply_rational(Rational::fraction(1, 8).unwrap()));
        assert_eq!(aligned.inverse_trig_linear_sign(), Some(Sign::Plus));
        assert_eq!(aligned.exact_sign(), Some(Sign::Plus));
    }

    #[test]
    /// Cancel shared pi and inverse-pi factors around atan(sqrt(15)) in two
    /// product nestings. Require both results to reuse the original argument
    /// node allocation, a stronger assertion than structural or numeric equality.
    fn shared_pi_reciprocals_cancel_across_a_product() {
        let argument = Computable::sqrt_rational(Rational::new(15)).atan();

        let right_nested =
            Computable::pi().multiply(argument.clone().multiply(Computable::pi_inverse_constant()));
        let left_nested = Computable::pi_inverse_constant()
            .multiply(argument.clone())
            .multiply(Computable::pi());

        assert!(Arc::ptr_eq(&right_nested.internal, &argument.internal));
        assert!(Arc::ptr_eq(&left_nested.internal, &argument.internal));
    }

    #[test]
    /// Reconstruct pi/2-atan(1/sqrt(15)) through a normalized inverse-pi
    /// expression. Require positive complement orientation and the original
    /// atan input allocation from the recognizer, preserving reusable argument
    /// identity through the surrounding arithmetic.
    fn normalized_half_pi_complement_retains_its_atan_argument() {
        let argument = Computable::sqrt_rational(Rational::new(15))
            .inverse()
            .atan();
        let normalized = Computable::one().add(
            argument
                .clone()
                .multiply(Computable::pi_inverse_constant())
                .shift_left(1)
                .negate(),
        );
        let angle = Computable::pi().multiply(normalized).shift_right(1);

        let (orientation, retained) = angle
            .signed_half_pi_minus_atan_argument()
            .expect("pi/2 - atan argument must remain structurally available");
        assert_eq!(orientation, Sign::Plus);
        let expected = argument
            .atan_argument()
            .expect("the test expression is an atan node");
        assert!(Arc::ptr_eq(&retained.internal, &expected.internal));
    }

    #[test]
    /// Require atan(sqrt(3)) and atan(1/sqrt(3)) to match pi/3 and pi/6
    /// structurally. Positive roots select the principal anchors; these assertions
    /// check exact retained expressions without numerical approximation.
    fn quadratic_surd_atan_anchors_survive_computable_composition() {
        let root_three = Computable::sqrt_rational(Rational::new(3));
        let inverse_root_three = root_three.clone().inverse();
        let third_pi =
            Computable::pi().multiply_rational(Rational::fraction(1, 3).expect("three is nonzero"));
        let sixth_pi =
            Computable::pi().multiply_rational(Rational::fraction(1, 6).expect("six is nonzero"));

        assert!(Computable::internal_structural_eq(
            &root_three.atan(),
            &third_pi,
        ));
        assert!(Computable::internal_structural_eq(
            &inverse_root_three.atan(),
            &sixth_pi,
        ));
    }

    #[test]
    /// Retain the 3/4 argument in pi-atan(3/4), then subtract pi/2 twice.
    /// Before and after reduction require no coordinate swap and structural
    /// argument preservation; the other returned orientation signs are ignored.
    /// The reduced sine and cosine must structurally equal -3/5 and 4/5.
    /// This is an in-memory composition replay, not a serialization test.
    fn integer_pi_atan_replay_survives_nested_half_pi_cancellation() {
        let argument = Computable::rational(Rational::fraction(3, 4).expect("four is nonzero"));
        let atan = argument.clone().atan();
        let angle = atan.negate().add(Computable::pi());
        let (swap, _, _, retained) = angle
            .quarter_turn_plus_or_minus_atan_argument()
            .expect("pi minus atan must retain its inverse-trig argument");
        assert!(!swap);
        assert!(Computable::internal_structural_eq(&retained, &argument));

        let half_pi = Computable::pi().shift_right(1);
        let reduced = angle.add(half_pi.clone().negate()).add(half_pi.negate());
        let (swap, _, _, retained) = reduced
            .quarter_turn_plus_or_minus_atan_argument()
            .expect("nested half-pi cancellation must retain its inverse-trig argument");
        assert!(!swap);
        assert!(Computable::internal_structural_eq(&retained, &argument));
        assert!(Computable::internal_structural_eq(
            &reduced.clone().sin(),
            &Computable::rational(Rational::fraction(-3, 5).expect("five is nonzero")),
        ));
        assert!(Computable::internal_structural_eq(
            &reduced.cos(),
            &Computable::rational(Rational::fraction(4, 5).expect("five is nonzero")),
        ));
    }

    #[test]
    /// Check exact agreement of independently assembled scalar parameter recipes.
    /// The first pair must expose pi coefficient 1/3 and cancel to rational zero.
    /// A shifted sqrt(2) reciprocal product must project to one and give -pi/4
    /// under atan after negation. Further shared-offset quadratic recipes and
    /// nested pi/atan recipes must also cancel through depth-48 Laurent projection.
    /// These are scalar identity witnesses for reconstruction, not geometry/topology
    /// or serialized-replay tests; every reciprocal in the fixtures is defined.
    fn pi_laurent_arithmetic_canonicalizes_nested_parameter_replay() {
        let pi = Computable::pi();
        let pi_squared = pi.clone().multiply(pi.clone());
        let one_third = Rational::fraction(1, 3).expect("three is nonzero");
        let third_pi = pi.clone().multiply_rational(one_third.clone());
        let domain_parameter = pi.clone().multiply(
            third_pi
                .clone()
                .multiply(pi.clone())
                .multiply(pi_squared.clone().inverse()),
        );
        let pi_minus_one = pi.clone().add(Computable::rational(Rational::new(-1)));
        let contact_parameter = pi
            .clone()
            .multiply(
                pi_minus_one
                    .clone()
                    .add(third_pi.negate())
                    .multiply(pi)
                    .multiply(pi_squared.inverse()),
            )
            .negate()
            .add(pi_minus_one);

        assert_eq!(
            domain_parameter.pi_rational_multiple(),
            Some(one_third.clone())
        );
        assert_eq!(contact_parameter.pi_rational_multiple(), Some(one_third));
        assert_eq!(
            contact_parameter
                .add(domain_parameter.negate())
                .bounded_laurent_rational(48),
            Some(Rational::zero())
        );

        let root_two = Computable::sqrt_rational(Rational::new(2));
        assert_eq!(
            root_two
                .clone()
                .shift_right(2)
                .multiply(root_two.clone().inverse().shift_left(2))
                .bounded_laurent_rational(48),
            Some(Rational::one())
        );
        assert!(Computable::internal_structural_eq(
            &root_two
                .clone()
                .shift_right(2)
                .multiply(root_two.clone().inverse().shift_left(2))
                .negate()
                .atan(),
            &Computable::pi().shift_right(2).negate()
        ));
        let root_two_over_pi = Computable::pi_inverse_constant().multiply(root_two.clone());
        let shared_offset =
            root_two
                .clone()
                .multiply_rational(Rational::new(3))
                .add(Computable::rational(
                    Rational::fraction(1, 2).expect("two is nonzero"),
                ));
        let contact_parameter = root_two
            .clone()
            .shift_left(2)
            .add(shared_offset.clone().negate())
            .multiply(Computable::pi())
            .multiply(root_two_over_pi.clone())
            .multiply_rational(Rational::fraction(1, 4).expect("four is nonzero"));
        let domain_parameter = root_two
            .shift_left(1)
            .add(shared_offset.negate())
            .multiply(Computable::pi())
            .multiply(root_two_over_pi)
            .shift_right(2)
            .add(Computable::one());

        assert_eq!(
            contact_parameter
                .add(domain_parameter.negate())
                .bounded_laurent_rational(48),
            Some(Rational::zero())
        );

        let pi = Computable::pi();
        let pi_squared = pi.clone().multiply(pi.clone());
        let angle = Computable::sqrt_rational(Rational::new(2))
            .add(Computable::one())
            .atan();
        let shifted_angle = angle.add(pi.clone());
        let contact_parameter = pi
            .clone()
            .add(shifted_angle.clone().negate())
            .multiply(pi.clone())
            .multiply(pi_squared.clone().inverse())
            .multiply(pi.clone())
            .negate()
            .add(pi.clone());
        let domain_parameter = pi
            .clone()
            .shift_right(1)
            .add(shifted_angle.negate())
            .multiply(pi.clone())
            .multiply(pi_squared.inverse())
            .multiply(pi.clone())
            .negate()
            .add(pi.shift_right(1));

        assert_eq!(
            contact_parameter
                .add(domain_parameter.negate())
                .bounded_laurent_rational(48),
            Some(Rational::zero())
        );
    }

    #[test]
    /// Build thirty raw graphs with unknown sign facts: three symbolic zero
    /// forms plus five rational residuals, at each of depth budgets 48 and 64.
    /// A zero-budget query must decline without publishing a sign; a successful
    /// projection must retain the exact sign for the original and its clone,
    /// answer sign_until(0), and leave the root sample cache empty.
    /// A difference of distinct atan atoms must decline rational projection and
    /// retain unknown sign before a separate -128 sign query proves negative.
    /// These recognizer outcomes are not total-resource exhaustion certificates.
    fn rational_normal_form_retains_only_successful_sign_proofs() {
        let opaque = |approximation| Computable {
            internal: Arc::new(Node::new(
                approximation,
                BoundCache::Invalid,
                ExactSignCache::Unknown,
            )),
            signal: None,
        };
        let pi = Computable::pi();
        let root = Computable::sqrt_rational(Rational::new(5));
        let atom = Computable::rational(Rational::fraction(3, 4).unwrap()).atan();
        let tiny = Rational::from_bigint_fraction(BigInt::one(), BigUint::one() << 2_000).unwrap();
        for budget in [48, 64] {
            for zero in [
                Approximation::Add(pi.clone(), pi.clone().negate()),
                Approximation::Add(
                    opaque(Approximation::Square(root.clone())),
                    Computable::rational(Rational::new(-5)),
                ),
                Approximation::Add(atom.clone(), atom.clone().negate()),
            ] {
                let zero = opaque(zero);
                for expected in [
                    Rational::zero(),
                    Rational::fraction(7, 9).unwrap(),
                    Rational::fraction(-7, 9).unwrap(),
                    tiny.clone(),
                    -tiny.clone(),
                ] {
                    let value = opaque(Approximation::Add(
                        zero.clone(),
                        Computable::rational(expected.clone()),
                    ));
                    let shared = value.clone();
                    assert_eq!(value.immediate_sign(), None);
                    // Exhausting a proof budget must not manufacture a fact.
                    assert_eq!(value.bounded_laurent_rational(0), None);
                    assert_eq!(value.immediate_sign(), None);
                    assert_eq!(
                        value.bounded_laurent_rational(budget),
                        Some(expected.clone()),
                    );
                    let sign = public_sign(expected.sign());
                    assert_eq!(value.immediate_sign(), Some(sign));
                    assert_eq!(shared.immediate_sign(), Some(sign));
                    assert_eq!(value.sign_until(0), Some(sign));
                    assert!(
                        value.cached().is_none(),
                        "a symbolic proof must not approximate"
                    );
                }
            }
        }
        let different_atom = Computable::rational(Rational::fraction(4, 5).unwrap()).atan();
        let unresolved = opaque(Approximation::Add(atom, different_atom.negate()));
        assert_eq!(unresolved.bounded_laurent_rational(64), None);
        assert_eq!(unresolved.immediate_sign(), None);
        assert!(unresolved.cached().is_none());
        assert_eq!(unresolved.sign_until(-128), Some(RealSign::Negative));
    }

    #[test]
    /// Build a balanced sum of 1,024 distinct atan(n/4099) inputs for
    /// n=2 through 1025 and require depth-48 rational projection to decline.
    /// The result alone does not identify whether a visit limit or surviving
    /// opaque terms caused refusal, and it is not a typed resource-exhaustion test.
    fn pi_laurent_normal_form_declines_wide_opaque_expression_dags() {
        let denominator = Rational::new(4_099);
        let mut layer = (2..1_026)
            .map(|numerator| {
                Computable::rational(Rational::new(numerator) / denominator.clone()).atan()
            })
            .collect::<Vec<_>>();
        while layer.len() > 1 {
            let mut next = Vec::with_capacity(layer.len().div_ceil(2));
            let mut values = layer.into_iter();
            while let Some(left) = values.next() {
                next.push(match values.next() {
                    Some(right) => left.add(right),
                    None => left,
                });
            }
            layer = next;
        }
        let expression = layer.pop().expect("the balanced expression is nonempty");

        assert!(expression.bounded_laurent_rational(48).is_none());
    }

    #[test]
    /// Check integer scaling of ten at exponents zero, -2 and +2, yielding
    /// 10, 3 and 40. The negative exponent rounds the exact halfway value 5/2
    /// toward positive infinity; the other two results are exact shifts.
    fn scale_up() {
        let ten: BigInt = "10".parse().unwrap();
        let three: BigInt = "3".parse().unwrap();
        assert_eq!(ten, scale(ten.clone(), 0));
        let a = scale(ten.clone(), -2);
        assert_eq!(three, a);
        let forty: BigInt = "40".parse().unwrap();
        let b = scale(ten.clone(), 2);
        assert_eq!(forty, b);
    }

    #[test]
    /// Require precision -37 samples -1, 0 and 1 to yield Unknown bounds.
    /// Samples -2 and 2 must instead retain their negative/positive signs and
    /// magnitude hint -36 with exact_msd=false. The fixture preserves the
    /// conservative unit-boundary rule and the qualification of inferred magnitude;
    /// it supplies samples directly rather than validating their source.
    fn approximation_bounds_preserve_the_unit_error_boundary() {
        for value in [-1, 0, 1] {
            assert_eq!(
                Computable::bound_from_approx(-37, &BigInt::from(value)),
                BoundInfo::Unknown
            );
        }

        assert_eq!(
            Computable::bound_from_approx(-37, &BigInt::from(-2)),
            BoundInfo::NonZero {
                sign: Some(Sign::Minus),
                msd: Some(-36),
                exact_msd: false,
            }
        );
        assert_eq!(
            Computable::bound_from_approx(-37, &BigInt::from(2)),
            BoundInfo::NonZero {
                sign: Some(Sign::Plus),
                msd: Some(-36),
                exact_msd: false,
            }
        );
    }

    #[test]
    /// Offer pi the valid sample 50 at precision -4 and require its existing
    /// exact magnitude bound to remain unchanged. Shared pi may already have a
    /// finer sample, so the test does not require the numerical cache entry to
    /// be replaced; it specifically checks preservation of exact bound evidence.
    fn approximation_cache_does_not_weaken_exact_structural_bound() {
        let value = Computable::pi();
        let exact_bound = value.internal.facts.bound();

        value.store_cache_value(&None, -4, BigInt::from(50));

        assert_eq!(value.internal.facts.bound(), exact_bound);
        assert!(matches!(
            exact_bound,
            BoundCache::Valid(BoundInfo::NonZero {
                exact_msd: true,
                ..
            })
        ));
    }

    #[test]
    /// Require atan(1/4) and asinh(1/4) to have magnitude exponent -3
    /// with query floor -128. Both values lie strictly between 1/8 and 1/4;
    /// the fixture checks the final binades without counting refinement steps
    /// or requiring a particular initial cache state.
    fn msd_refines_ambiguous_unit_approximations_at_binary_boundaries() {
        for value in [
            Computable::rational(Rational::fraction(1, 4).unwrap()).atan(),
            Computable::rational(Rational::fraction(1, 4).unwrap()).asinh(),
        ] {
            assert_eq!(value.msd(-128), Some(-3));
        }
    }
}

#[test]
/// Require the inverse-trig/pi presence flag on atan(3/4)+1 to stay true
/// across a cheap_bound query. This guards retention of node metadata when
/// bounds are queried; it neither checks the returned bound nor forces a
/// particular cache transition or absence of prior cached evidence.
fn inverse_trig_presence_survives_bound_cache_updates() {
    let angle = Computable::rational(Rational::fraction(3, 4).unwrap()).atan();
    let expression = angle.add(Computable::one());

    assert!(expression.internal.contains_inverse_trig_or_pi());
    let _ = expression.cheap_bound();
    assert!(expression.internal.contains_inverse_trig_or_pi());
}
