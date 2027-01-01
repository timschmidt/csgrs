/// Recognized constant + pi*pi_coefficient + atan_coefficient*atan(argument).
/// All coefficients are exact rationals; at most one structurally recognized
/// principal-atan argument is retained. A zero coefficient may keep its argument.
/// This query form assumes defined operands and is not a domain validator.
/// Clone copies coefficients and shares the Computable argument and its facts.
#[derive(Clone)]
struct PiAtanLinearForm {
    /// Exact rational offset, which quarter-turn recognition requires to be zero.
    constant: Rational,
    /// Exact coefficient of pi, not the represented angle itself.
    pi: Rational,
    /// Exact multiplier of the retained principal arctangent; it may be zero.
    atan: Rational,
    /// Retained atan operand; absent only when no operand is needed by the form.
    argument: Option<Computable>,
}

/// Test retained inverse-angle comparisons, quarter turns and diagonal rotations.
/// Raw reconstruction, refusal/retry, and optional same-process serde replay exercise
/// the retained angle without sampling its root. These tests do not build a geometric
/// pcurve or establish fresh-process replay or universal recognition completeness.
#[cfg(test)]
mod quarter_turn_atan_tests {
    use super::*;

    /// Build an unreduced expression with invalid bound evidence, Unknown exact sign and no signal.
    /// This exposes the reconstruction path instead of constructor simplifications;
    /// fixture authors supply defined operands, since the helper does not validate domains.
    fn raw(approximation: Approximation) -> Computable {
        Computable {
            internal: Arc::new(Node::new(
                approximation,
                BoundCache::Invalid,
                ExactSignCache::Unknown,
            )),
            signal: None,
        }
    }

    /// A DAG of 55 additions has 2^55 paths to a single angle. The
    /// projection must visit shared states once it leaves the small
    /// traversal, retaining both edges and their exact multiplicity.
    #[test]
    fn direct_angle_shared_doubling() {
        let expected = Rational::new(1_i64 << 55);
        for pi in [true, false] {
            let mut angle = if pi {
                Computable::pi()
            } else {
                raw(Approximation::AtanRational(
                    Rational::fraction(3, 4).unwrap(),
                ))
            };
            for _ in 0..55 {
                angle = raw(Approximation::Add(angle.clone(), angle));
            }
            if pi {
                assert_eq!(
                    angle.retained_pi_rational_multiple(56),
                    Some(expected.clone())
                );
                assert_eq!(
                    angle
                        .pi_atan_linear_form(56, AngleUse::Identity)
                        .unwrap()
                        .pi,
                    expected
                );
                assert_eq!(
                    angle
                        .pi_acos_linear_form(56, AngleUse::Identity)
                        .unwrap()
                        .pi,
                    expected
                );
                assert_eq!(angle.pi_atan_terms_form(56).unwrap().pi, expected);
            } else {
                assert_eq!(
                    angle
                        .pi_atan_linear_form(56, AngleUse::Identity)
                        .unwrap()
                        .atan,
                    expected
                );
                assert_eq!(
                    angle
                        .pi_acos_linear_form(56, AngleUse::Identity)
                        .unwrap()
                        .acos,
                    -expected.clone()
                );
                assert_eq!(angle.pi_atan_terms_form(56).unwrap().terms[0].1, expected);
            }
            assert!(angle.pi_atan_linear_form(55, AngleUse::Identity).is_none());
            assert!(angle.cached().is_none());
        }
    }

    /// Build 127 distinct nodes of depth seven, with no shared
    /// children. This reaches the memo threshold independently of
    /// the shortcut for adding a node to itself.
    fn direct_angle_prefix() -> Computable {
        let mut level: Vec<_> = (0..64)
            .map(|_| raw(Approximation::Constant(SharedConstant::Pi)))
            .collect();
        while level.len() > 1 {
            level = level
                .as_chunks::<2>()
                .0
                .iter()
                .map(|pair| raw(Approximation::Add(pair[0].clone(), pair[1].clone())))
                .collect();
        }
        level.pop().unwrap()
    }

    /// Each new sum shares two distinct earlier sums. At index 55,
    /// F(55) is the exact π coefficient. The paths to a given node
    /// can have different lengths and never use identical siblings.
    #[test]
    fn direct_angle_fibonacci_sharing() {
        let mut a = raw(Approximation::Constant(SharedConstant::Pi));
        let mut b = raw(Approximation::Constant(SharedConstant::Pi));
        for _ in 3..=55 {
            (a, b) = (b.clone(), raw(Approximation::Add(b, a)));
        }
        assert_eq!(
            b.retained_pi_rational_multiple(54),
            Some(Rational::new(139_583_862_445_i64))
        );
        assert!(b.retained_pi_rational_multiple(53).is_none());
        assert!(b.cached().is_none());
    }

    /// A warm shallow expansion of the shared child must not sidestep
    /// the additional negations on the right. The same walk with one more
    /// level proves cancellation. A separate query can retry freely.
    #[test]
    fn direct_angle_depth_is_per_path() {
        let mut doubles = Computable::pi();
        for _ in 0..10 {
            doubles = raw(Approximation::Add(doubles.clone(), doubles));
        }
        for (prefix, expected) in [(doubles, 1024), (direct_angle_prefix(), 64)] {
            let shared = raw(Approximation::Negate(Computable::pi()));
            let left = raw(Approximation::Add(prefix, shared.clone()));
            let mut deep = shared;
            for _ in 0..11 {
                deep = raw(Approximation::Negate(deep));
            }
            let total = raw(Approximation::Add(left, deep));
            assert_eq!(total.retained_pi_rational_multiple(13), None);
            assert_eq!(
                total.retained_pi_rational_multiple(14),
                Some(Rational::new(expected))
            );
            assert_eq!(total.retained_pi_rational_multiple(13), None);
            assert!(total.cached().is_none());
        }
    }

    /// Every shared triple contributes twice with positive sign and
    /// once with negative sign. Test the principal tangent equality,
    /// order of distinct operands and the one-argument restriction.
    #[test]
    fn direct_angle_nested_dot_products() {
        let mut a = raw(Approximation::AtanRational(Rational::one()));
        for _ in 0..24 {
            a = Computable::linear_combination3(
                [a.clone(), a.clone(), a],
                [Rational::one(), Rational::one(), Rational::new(-1)],
            );
        }
        assert!(a.pi_atan_linear_form(32, AngleUse::Identity).is_none());
        let b = raw(Approximation::AtanRational(HALF_RATIONAL.clone()));
        let difference = raw(Approximation::Add(a.clone(), b.negate()));
        assert_eq!(difference.sign_until(0), Some(RealSign::Positive));
        assert!(difference.pi_atan_linear_form(32, AngleUse::Sign).is_none());
        let delta = raw(Approximation::Add(
            a.clone(),
            Computable::pi().multiply_rational(Rational::fraction(-1, 4).unwrap()),
        ));
        assert_eq!(delta.sign_until(0), Some(RealSign::Zero));
        assert!(delta.cached().is_none());
        assert!(a.cached().is_none());
    }

    /// The sign projection must inspect a zero-weight lane and decline
    /// an unrecognized leaf or a wide shift without expanding it.
    /// An earlier shared visit outside the dot uses a different guard.
    #[test]
    fn direct_angle_dot_shift_and_leaf_guards() {
        let dot = |other| {
            Computable::linear_combination3(
                [Computable::pi(), Computable::pi(), other],
                [Rational::one(), Rational::new(-1), Rational::zero()],
            )
        };
        for term in [
            Computable::sqrt_constant(2).unwrap(),
            raw(Approximation::Offset(Computable::pi(), i32::MAX)),
            raw(Approximation::Offset(Computable::pi(), i32::MIN)),
        ] {
            let value = dot(term);
            assert!(value.inverse_trig_linear_sign().is_none());
            assert!(value.cached().is_none());
        }
        let mut doubles = Computable::pi();
        for _ in 0..9 {
            doubles = raw(Approximation::Add(doubles.clone(), doubles));
        }
        for prefix in [doubles, direct_angle_prefix()] {
            let wide = raw(Approximation::Offset(Computable::pi(), 256));
            let left = raw(Approximation::Add(prefix, wide.clone()));
            let sum = raw(Approximation::Add(left, dot(wide.clone())));
            assert!(sum.pi_atan_terms_form(32).is_none());
        }
    }

    /// Certify the original and binary-scaled complementary dots once
    /// each. Reuse each sign without further projection or sampling.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn direct_angle_dot_dispatch() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        let asin = |n| {
            raw(Approximation::AsinRational(
                Rational::fraction(n, 5).unwrap(),
            ))
        };
        let angles = || [asin(3), asin(4), Computable::pi()];
        for lanes in [
            angles(),
            angles().map(|a| raw(Approximation::Offset(a, -600))),
        ] {
            let dot = Computable::linear_combination3(
                lanes,
                [Rational::one(), Rational::one(), -HALF_RATIONAL.clone()],
            );
            for count in [1, 0] {
                reset();
                assert_eq!(with_recording(|| dot.sign_until(0)), Some(RealSign::Zero));
                let trace = take_trace();
                assert_eq!(
                    trace.path_count("computable", "sign_until", "exact-sign-cache"),
                    1
                );
                assert_eq!(
                    trace.path_count("computable", "sign_until", "precision-refinement"),
                    0
                );
                assert_eq!(
                    trace.path_count("computable", "direct_angle", "dot"),
                    count * 3
                );
                assert!(dot.cached().is_none());
            }
        }
    }

    /// The same positive binary scale on every retained lane leaves
    /// the 3–4–5 complementary identity and its signed perturbations
    /// unchanged, even at the extreme representable shift counts.
    #[test]
    fn direct_angle_common_dot_shift() {
        for n in [256, -600, i32::MIN, i32::MAX] {
            for (numerator, sign) in [(1, Sign::Plus), (-1, Sign::NoSign), (-5, Sign::Minus)] {
                let asin = |x| {
                    raw(Approximation::AsinRational(
                        Rational::fraction(x, 5).unwrap(),
                    ))
                };
                let dot = Computable::linear_combination3(
                    [asin(3), asin(4), Computable::pi()].map(|a| raw(Approximation::Offset(a, n))),
                    [
                        Rational::one(),
                        Rational::one(),
                        Rational::fraction(numerator, 2).unwrap(),
                    ],
                );
                assert_eq!(dot.inverse_trig_linear_sign(), Some(sign), "shift {n}");
                assert!(dot.cached().is_none());
            }
        }
    }

    /// Compare atan(1) with π/4 at an extreme scale without constructing
    /// the scale itself. Two full turns must still change the sign.
    #[test]
    fn direct_angle_common_atan_shift() {
        for n in [i32::MIN, i32::MAX] {
            let shift = |x| raw(Approximation::Offset(x, n));
            for (weight, sign) in [
                (-1, RealSign::Zero),
                (-9, RealSign::Negative),
                (7, RealSign::Positive),
            ] {
                let atan = raw(Approximation::AtanRational(Rational::one()));
                let pi = Computable::pi().multiply_rational(Rational::fraction(weight, 4).unwrap());
                let sum = raw(Approximation::Add(shift(atan), shift(pi)));
                assert!(sum.inverse_trig_linear_sign().is_some());
                assert_eq!(sum.sign_until(0), Some(sign));
                assert!(sum.cached().is_none());
            }
        }
    }

    /// A one-bit difference between huge binary exponents is a factor
    /// of two. Preserve it through a shared dot lane, including the
    /// negative exponent boundary where direct negation would overflow.
    #[test]
    fn direct_angle_relative_shift() {
        for n in [i32::MIN, -601, 256, i32::MAX - 1] {
            let a = raw(Approximation::Offset(Computable::pi(), n));
            let b = raw(Approximation::Offset(Computable::pi(), n + 1));
            for (copies, expected) in [(1, Sign::Plus), (2, Sign::NoSign), (3, Sign::Minus)] {
                let dot = Computable::linear_combination3(
                    [a.clone(), b.clone(), a.clone()],
                    [
                        Rational::new(-1),
                        Rational::one(),
                        Rational::new(1 - copies),
                    ],
                );
                assert_eq!(dot.inverse_trig_linear_sign(), Some(expected));
            }
        }
    }

    /// Two nested shifts can exceed the stored exponent range. Check
    /// both sides of the dot alignment limit and that identity queries
    /// still recover the full weight of an ordinary shifted π.
    #[test]
    fn direct_angle_nested_shift_boundary() {
        for n in [i32::MIN, i32::MAX] {
            let lane = |gap| {
                let inner = raw(Approximation::Offset(Computable::pi(), n));
                raw(Approximation::Offset(inner, n - n.signum() * gap))
            };
            for gap in [255, 256] {
                let dot = Computable::linear_combination3(
                    [lane(0), lane(gap), lane(0)],
                    [Rational::one(), Rational::new(-1), Rational::zero()],
                );
                let expected = if n > 0 { Sign::Plus } else { Sign::Minus };
                assert_eq!(
                    dot.inverse_trig_linear_sign(),
                    (gap == 255).then_some(expected)
                );
                assert!(dot.cached().is_none());
            }
        }
        let angle = raw(Approximation::Offset(Computable::pi(), -600));
        let weight = Rational::new(2).powi((-600).into()).unwrap();
        assert_eq!(angle.retained_pi_rational_multiple(2), Some(weight));
    }

    /// Machin's identity gives 4 atan(1/5) − atan(1/239) = π/4.
    /// Preserve signs under non-dyadic scaling and full turns. The
    /// integer rotations must also carry through the vertical axis.
    #[test]
    fn direct_angle_machin_winding() {
        let atan = |d| {
            raw(Approximation::AtanRational(
                Rational::fraction(1, d).unwrap(),
            ))
        };
        for denominator in [1, 7, 101] {
            for (pi, expected) in [
                (-1, RealSign::Zero),
                (-9, RealSign::Negative),
                (7, RealSign::Positive),
            ] {
                let sum = Computable::linear_combination3(
                    [atan(5), atan(239), Computable::pi()],
                    [16, -4, pi].map(|n| Rational::fraction(n, denominator).unwrap()),
                );
                assert!(sum.inverse_trig_linear_sign().is_some());
                assert_eq!(sum.sign_until(0), Some(expected));
                assert!(sum.cached().is_none());
            }
        }
    }

    /// The positive principal angles for 1/2 and 1/3 sum to π/4
    /// by the tangent addition formula. Monotonicity orders perturbations
    /// of the second operand even when below the refinement floor.
    #[test]
    fn direct_angle_rational_sum_order() {
        let atan = |q| raw(Approximation::AtanRational(q));
        for (side, sign) in [
            (0, RealSign::Zero),
            (1, RealSign::Positive),
            (-1, RealSign::Negative),
        ] {
            let delta = Rational::new(side) * Rational::new(2).powi((-600).into()).unwrap();
            let sum = raw(Approximation::Add(
                atan(HALF_RATIONAL.clone()),
                atan(Rational::fraction(1, 3).unwrap() + delta),
            ));
            let pi = Computable::pi().multiply_rational(Rational::fraction(-1, 4).unwrap());
            let angle = raw(Approximation::Add(sum, pi));
            assert!(angle.inverse_trig_linear_sign().is_some());
            assert_eq!(angle.sign_until(0), Some(sign));
            assert!(angle.cached().is_none());
        }
    }

    /// Keep the original left-associated failure at the depth limit.
    /// Balanced pairs atan(x) + atan(−x) give zero for 256 distinct
    /// rational arguments. One more argument exceeds the rotation limit.
    #[test]
    fn direct_angle_distinct_width_and_depth() {
        let atan = |n, d| {
            raw(Approximation::AtanRational(
                Rational::fraction(n, d).unwrap(),
            ))
        };
        let plus = |a, b| raw(Approximation::Add(a, b));
        let deep = (3..34).fold(atan(1, 2), |sum, d| plus(sum, atan(1, d)));
        let deep = plus(deep, Computable::pi());
        assert!(deep.pi_atan_terms_form(32).is_none());
        assert_eq!(deep.pi_atan_terms_form(33).unwrap().terms.len(), 32);
        let mut row: Vec<_> = (2..130).map(|d| plus(atan(1, d), atan(-1, d))).collect();
        while row.len() > 1 {
            let (pairs, tail) = row.as_chunks::<2>();
            assert!(tail.is_empty());
            row = pairs
                .iter()
                .map(|p| plus(p[0].clone(), p[1].clone()))
                .collect();
        }
        let sum = row.pop().unwrap();
        let over = plus(sum.clone(), atan(1, 130));
        let projection = over.pi_atan_terms_form(32).unwrap();
        assert_eq!(projection.terms.len(), 257);
        assert_eq!(AtanRotation::linear_sign(projection), None);
        assert!(over.cached().is_none());
        assert_eq!(sum.inverse_trig_linear_sign(), Some(Sign::NoSign));
        assert_eq!(sum.sign_until(0), Some(RealSign::Zero));
        assert!(sum.cached().is_none());
    }

    /// Limit weight clearing independently of the rotation's weight
    /// and tangent limits. A refused form cannot hide a constant, an
    /// unrecognized operand or the sign of a later valid query.
    #[test]
    fn direct_angle_rotation_limits() {
        let form = |q, argument| PiAtanTermsForm {
            constant: Rational::zero(),
            pi: Rational::new(-1),
            terms: vec![(argument, q)],
        };
        let pow = |n: i32| Rational::new(2).powi(n.into()).unwrap();
        for q in [pow(257), pow(4096), pow(-4096)] {
            assert_eq!(AtanRotation::linear_sign(form(q, Computable::one())), None);
        }
        for argument in [
            Computable::sqrt_constant(2).unwrap(),
            Computable::rational(pow(4096)),
        ] {
            assert_eq!(
                AtanRotation::linear_sign(form(Rational::one(), argument)),
                None
            );
        }
        let valid = form(Rational::new(4), Computable::one());
        let mut shifted = valid.clone();
        shifted.constant = Rational::one();
        assert_eq!(AtanRotation::linear_sign(shifted), None);
        assert_eq!(AtanRotation::linear_sign(valid), Some(Sign::NoSign));
    }

    /// A cold π/4 identity requires one unwrapped rotation. A warm
    /// sign query uses its certificate without a second integer row.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn direct_angle_rotation_dispatch() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        let atan = |d| {
            raw(Approximation::AtanRational(
                Rational::fraction(1, d).unwrap(),
            ))
        };
        let dot = Computable::linear_combination3(
            [atan(2), atan(3), Computable::pi()],
            [Rational::new(4), Rational::new(4), Rational::new(-1)],
        );
        for count in [1, 0] {
            reset();
            assert_eq!(with_recording(|| dot.sign_until(0)), Some(RealSign::Zero));
            let trace = take_trace();
            assert_eq!(
                trace.path_count("computable", "inverse_trig_linear_sign", "atan-rotation"),
                count
            );
            assert_eq!(
                trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
                count
            );
            assert_eq!(
                trace.path_count("computable", "sign_until", "precision-refinement"),
                0
            );
            assert!(dot.cached().is_none());
        }
    }

    /// The trig reader still needs an atan term, rational π weight
    /// and bounded halving depth. Sign queries can clear a common
    /// positive denominator without constructing any half angles.
    #[test]
    fn direct_angle_rotation_proof_boundaries() {
        let atan = raw(Approximation::AtanRational(Rational::one()));
        let pi = Computable::pi();
        let mixed = raw(Approximation::Multiply(
            pi.clone(),
            Computable::sqrt_constant(2).unwrap(),
        ));
        let product = raw(Approximation::Multiply(pi.clone(), pi.clone()));
        for other in [Computable::one(), pi.square(), product, mixed] {
            assert!(AtanRotation::from_angle(&other).is_none());
        }
        let mut deep = atan.clone();
        for _ in 0..AtanRotation::MAX_DEPTH {
            deep = raw(Approximation::Negate(deep));
        }
        assert!(AtanRotation::bounded_argument(&deep).is_none());
        let depth = RADICAL_TOWER_MAX_GENERATORS as i32 + 1;
        let small = raw(Approximation::Offset(atan, -depth));
        assert!(AtanRotation::from_angle(&small).is_none());
        let quarter = raw(Approximation::Offset(Computable::pi(), -depth - 2));
        let sum = raw(Approximation::Add(small, quarter.negate()));
        assert_eq!(sum.sign_until(0), Some(RealSign::Zero));
        assert!(sum.cached().is_none());
    }

    /// Native arcsine retains rational arguments at half and one. Prove
    /// the principal identities before sampling and reuse them for checked
    /// reciprocal admission, including after serialization strips the cache.
    #[test]
    fn asin_retained_principal_equalities() {
        for (numerator, denominator, sixths) in [(1, 2, 1), (-1, 2, -1), (1, 1, 3), (-1, 1, -3)] {
            let x = Computable::rational(Rational::fraction(numerator, denominator).unwrap());
            let delta = x
                .asin()
                .add(Computable::pi().multiply_rational(Rational::fraction(-sixths, 6).unwrap()));
            assert_eq!(delta.sign_until(0), Some(RealSign::Zero));
            assert!(delta.cached().is_none());
            #[cfg(feature = "serde")]
            let delta: Computable =
                serde_json::from_str(&serde_json::to_string(&delta).unwrap()).unwrap();
            assert!(matches!(
                delta.clone().inverse_until(-16),
                Err(crate::Problem::DivideByZero)
            ));
            assert!(delta.cached().is_none());
        }
    }

    /// Multiplication by pi and its reciprocal hides the acos term from
    /// the direct reader. The Laurent reader must recover the same ordering
    /// around pi/2, with both signs of a nonunit rational multiplier.
    #[test]
    fn acos_retained_scaled_half_turn_order() {
        for (n, side) in [(-1, Sign::Plus), (0, Sign::NoSign), (1, Sign::Minus)] {
            let x = Computable::rational(Rational::fraction(n, 5).unwrap());
            let angle = raw(Approximation::AsinDeferred(x)).negate();
            let acos = raw(Approximation::Add(Computable::pi().shift_right(1), angle));
            let wrapped = raw(Approximation::Multiply(
                raw(Approximation::Multiply(acos.clone(), Computable::pi())),
                Computable::pi_inverse_constant(),
            ));
            assert!(
                wrapped
                    .pi_acos_linear_form(32, AngleUse::Identity)
                    .is_none()
            );
            for value in [acos, wrapped] {
                for k in [3, -3] {
                    let delta = raw(Approximation::Add(
                        value
                            .clone()
                            .multiply_rational(Rational::fraction(k, 5).unwrap()),
                        Computable::pi().multiply_rational(Rational::fraction(-k, 10).unwrap()),
                    ));
                    assert_eq!(delta.exact_sign(), Some(if k > 0 { side } else { -side }));
                    assert!(delta.cached().is_none());
                }
            }
        }
    }

    /// Compare acos(x) to π/3, π/4 and π/6 and their reflections.
    /// Form x from the positive square root of 1/4, 1/2 or 3/4,
    /// reflect as needed and perturb by ±2⁻⁶⁰⁰. Strict decrease fixes
    /// both neighboring signs independently of the angle recognizer.
    #[test]
    fn acos_retained_principal_neighbors() {
        for (square, denominator) in [(1, 3), (2, 4), (3, 6)] {
            let root = Computable::sqrt_rational(Rational::fraction(square, 4).unwrap());
            for reflected in [false, true] {
                let q = Rational::fraction(1, denominator).unwrap();
                let (base, q) = if reflected {
                    (root.clone().negate(), Rational::one() - q)
                } else {
                    (root.clone(), q)
                };
                for (step, side) in [(-1, Sign::Plus), (0, Sign::NoSign), (1, Sign::Minus)] {
                    let x = raw(Approximation::Add(
                        base.clone(),
                        Computable::rational(Rational::new(step)).shift_right(600),
                    ));
                    let angle = if reflected {
                        Computable::pi()
                            .shift_right(1)
                            .add(Computable::asin_deferred(x).negate())
                    } else {
                        Computable::acos_positive(x)
                    };
                    for scale in [5, -5] {
                        let b = Rational::new(scale);
                        let delta = angle
                            .clone()
                            .multiply_rational(b.clone())
                            .add(Computable::pi().multiply_rational(-&q * b));
                        let expected = Some(if scale > 0 { side } else { -side });
                        assert_eq!(delta.exact_sign(), expected);
                        assert!(delta.cached().is_none());
                        let _ = delta.approx(-64);
                        assert_eq!(delta.exact_sign(), expected);
                    }
                }
            }
        }
    }

    /// Preserve equality at the closed endpoint π. A larger comparison
    /// angle strictly dominates, while an unlisted interior turn or a
    /// rational offset must leave the optional recognizer undecided.
    #[test]
    fn acos_retained_range_and_refusals() {
        let x = raw(Approximation::Negate(Computable::one()));
        let endpoint = Computable::pi()
            .shift_right(1)
            .add(Computable::asin_deferred(x).negate());
        for (n, expected) in [(1, Sign::NoSign), (2, Sign::Minus)] {
            let delta = endpoint
                .clone()
                .add(Computable::pi().multiply_rational(Rational::new(-n)));
            assert_eq!(delta.inverse_trig_linear_sign(), Some(expected));
            assert!(delta.cached().is_none());
        }
        let angle = Computable::acos_positive(Computable::rational(HALF_RATIONAL.clone()));
        for other in [
            Computable::pi().multiply_rational(Rational::fraction(-1, 5).unwrap()),
            Computable::pi()
                .multiply_rational(Rational::fraction(-1, 3).unwrap())
                .add(Computable::one().shift_right(600)),
        ] {
            let delta = angle.clone().add(other);
            assert_eq!(delta.inverse_trig_linear_sign(), None);
            assert!(delta.cached().is_none());
        }
    }

    /// A zero coefficient removes the need to sign the argument at
    /// all. Aligned π and acos terms also decide immediately. Two
    /// independent radicals in the cosine residual exceed this proof.
    #[test]
    fn acos_retained_cancellation_and_mixed_radicals() {
        let x = Computable::sqrt_constant(2).unwrap().shift_right(1);
        let angle = Computable::acos_positive(x);
        let zero = raw(Approximation::Add(angle.clone(), angle.clone().negate()));
        assert_eq!(zero.inverse_trig_linear_sign(), Some(Sign::NoSign));
        for term in [zero, angle.clone()] {
            let sum = raw(Approximation::Add(term, Computable::pi()));
            assert_eq!(sum.inverse_trig_linear_sign(), Some(Sign::Plus));
            assert!(sum.cached().is_none());
        }
        let mixed =
            angle.add(Computable::pi().multiply_rational(Rational::fraction(-1, 6).unwrap()));
        assert_eq!(mixed.inverse_trig_linear_sign(), None);
        assert!(mixed.cached().is_none());
    }

    /// Recover the π term after cancellation of shared factors, even
    /// when it survives Laurent expansion. Reject a surviving radical,
    /// a π² term and a π coefficient that still contains an angle.
    #[test]
    fn acos_retained_laurent_projection_preserves_only_linear_terms() {
        let angle = raw(Approximation::AcosNegativeRational(HALF_RATIONAL.clone()));
        let product = raw(Approximation::Multiply(angle.clone(), Computable::pi()));
        let wrapped = raw(Approximation::Multiply(
            product.clone(),
            Computable::pi_inverse_constant(),
        ));
        let expected = Computable::pi().multiply_rational(Rational::fraction(-2, 3).unwrap());
        let delta = raw(Approximation::Add(wrapped, expected));
        assert!(delta.pi_acos_linear_form(32, AngleUse::Identity).is_none());
        assert!(delta.pi_acos_laurent_form(1).is_none());
        assert_eq!(delta.exact_sign(), Some(Sign::NoSign));
        assert!(delta.cached().is_none());
        for term in [
            Computable::sqrt_constant(2).unwrap(),
            Computable::pi().square(),
            product,
        ] {
            let sum = raw(Approximation::Add(angle.clone(), term));
            assert!(sum.pi_acos_laurent_form(32).is_none());
            assert!(sum.inverse_trig_linear_sign().is_none());
            assert!(sum.cached().is_none());
        }
    }

    /// A single remaining atan inherits its coefficient's orientation.
    /// With two opposing arguments the strict principal range proves
    /// π − atan(2) − atan(3) positive even at the sum-of-bounds threshold.
    #[test]
    fn atan_retained_term_cancellation_and_strict_dominance() {
        let a = Computable::atan_rational_deferred(Rational::new(2));
        let b = Computable::atan_rational_deferred(Rational::new(3));
        let sum = raw(Approximation::Add(a.clone().negate(), b.clone().negate()));
        let remaining = raw(Approximation::Add(sum.clone(), b));
        let dominated = raw(Approximation::Add(sum, Computable::pi()));
        for (angle, sign) in [(remaining, Sign::Minus), (dominated, Sign::Plus)] {
            assert_eq!(angle.inverse_trig_linear_sign(), Some(sign));
            assert!(angle.cached().is_none());
        }
    }

    /// Certify the inverse-sine identity once. The repeated public sign
    /// query must use the shared proof without rebuilding the comparison.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn asin_retained_comparison_is_cached() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        let delta = Computable::rational(HALF_RATIONAL.clone())
            .asin()
            .add(Computable::pi().multiply_rational(Rational::fraction(-1, 6).unwrap()));
        for count in [1, 0] {
            reset();
            assert_eq!(with_recording(|| delta.sign_until(0)), Some(RealSign::Zero));
            let trace = take_trace();
            assert_eq!(
                trace.path_count("computable", "inverse_trig_linear_sign", "acos-order"),
                count
            );
            assert_eq!(
                trace.path_count("computable", "sign_until", "exact-sign-cache"),
                1
            );
            assert_eq!(
                trace.path_count("computable", "sign_until", "precision-refinement"),
                0
            );
        }
    }

    /// Recover sin=-4/5 and cos=-3/5 from a reconstructed angle a-pi, with a=atan(4/3).
    /// The raw interpolation uses q=(pi-2*pi)/(2*pi)=-1/2 and must leave both queried
    /// angle and q unsampled. With serde enabled, an in-process JSON round trip must
    /// recover the same rational coordinates without sampling the replayed angle.
    #[test]
    fn reconstructed_periodic_interpolation_retains_exact_trigonometry() {
        // Splitting and replaying a periodic pcurve retains this expression:
        // q = (pi - 2*pi)/(2*pi), a*(1+q) - (a-2*pi)*q = a-pi.
        // Build its uncached representation, without constructor reduction.
        let a = Computable::rational(Rational::fraction(4, 3).unwrap()).atan();
        let pi = Computable::pi();
        let q = raw(Approximation::Multiply(
            raw(Approximation::Add(
                pi.clone(),
                pi.clone().shift_left(1).negate(),
            )),
            Computable::pi_inverse_constant().shift_right(1),
        ));
        assert!(q.exact_rational().is_none());
        let angle = raw(Approximation::Add(
            raw(Approximation::Multiply(
                a.clone(),
                raw(Approximation::Add(Computable::one(), q.clone())),
            )),
            raw(Approximation::Multiply(
                raw(Approximation::Add(a, pi.shift_left(1).negate())),
                q.clone(),
            ))
            .negate(),
        ));
        assert!(angle.cached().is_none());
        assert_eq!(
            angle.clone().sin().exact_rational(),
            Some(Rational::fraction(-4, 5).unwrap())
        );
        assert_eq!(
            angle.clone().cos().exact_rational(),
            Some(Rational::fraction(-3, 5).unwrap())
        );
        assert!(angle.cached().is_none());
        assert!(q.cached().is_none());
        #[cfg(feature = "serde")]
        {
            let serialized = serde_json::to_string(&angle).unwrap();
            let replay: Computable = serde_json::from_str(&serialized).unwrap();
            assert_eq!(
                replay.clone().sin().exact_rational(),
                Some(Rational::fraction(-4, 5).unwrap())
            );
            assert_eq!(
                replay.clone().cos().exact_rational(),
                Some(Rational::fraction(-3, 5).unwrap())
            );
            assert!(replay.cached().is_none());
        }
    }

    /// Check atan(±4/3)+k*pi/2 for all integers k from -9 through 9.
    /// Rotate the independent 3-4-5 coordinates by k modulo four and require exact
    /// rational sine/cosine values while the angle root stays unsampled (38 cases).
    #[test]
    fn direct_computable_quarter_turns_keep_exact_rational_coordinates() {
        for numerator in [-4, 4] {
            let argument = Computable::rational(Rational::fraction(numerator, 3).unwrap());
            for turns in -9_i64..=9 {
                let angle = argument
                    .clone()
                    .atan()
                    .add(Computable::pi().multiply_rational(Rational::fraction(turns, 2).unwrap()));
                let s = Rational::fraction(numerator, 5).unwrap();
                let c = Rational::fraction(3, 5).unwrap();
                let (s, c) = match turns.rem_euclid(4) {
                    0 => (s, c),
                    1 => (c, -s),
                    2 => (-s, -c),
                    _ => (-c, s),
                };
                assert!(angle.cached().is_none());
                assert_eq!(angle.clone().sin().exact_rational(), Some(s));
                assert_eq!(angle.clone().cos().exact_rational(), Some(c));
                assert!(angle.cached().is_none());
            }
        }
    }

    /// Require five unsupported quarter-turn forms to decline without sampling the root.
    /// Cases retain a pi/3 shift, a 10^-12 offset, doubled atan multiplicity, an
    /// irrational atan scale, or two distinct atan arguments. None is a recognition
    /// refusal, not proof that the expression lacks exact trigonometric values.
    #[test]
    fn quarter_turn_recognizer_does_not_admit_other_angles_or_discard_offsets() {
        let atan = Computable::rational(Rational::fraction(4, 3).unwrap()).atan();
        let quarter = atan.clone().add(Computable::pi().shift_right(1));
        for value in [
            atan.clone()
                .add(Computable::pi().multiply_rational(Rational::fraction(1, 3).unwrap())),
            quarter.clone().add(Computable::rational(
                Rational::fraction(1, 1_000_000_000_000).unwrap(),
            )),
            quarter.shift_left(1),
            raw(Approximation::Multiply(
                atan.clone(),
                Computable::sqrt_rational(Rational::new(2)),
            )),
            atan.add(Computable::rational(Rational::fraction(5, 12).unwrap()).atan()),
        ] {
            assert!(value.cached().is_none());
            assert!(value.quarter_turn_plus_or_minus_atan_argument().is_none());
            assert!(value.cached().is_none());
        }
    }

    /// Preserve a 10^-12 coefficient perturbation and retry an exact reconstructed quarter turn.
    /// The perturbed angle must decline; depth-entry budgets zero and one fail on the
    /// unperturbed form, whose later ordinary recognition succeeds without sampling.
    /// This checks refusal/retry, not a total-work bound or negative cached evidence.
    #[test]
    fn unrecognized_or_exhausted_coefficients_do_not_invent_quarter_turns() {
        let atan = Computable::rational(Rational::fraction(4, 3).unwrap()).atan();
        let ratio = raw(Approximation::Multiply(
            Computable::pi(),
            Computable::pi_inverse_constant().shift_right(1),
        ));
        let tiny = Computable::rational(Rational::fraction(1, 1_000_000_000_000).unwrap());
        let off_quarter = raw(Approximation::Add(
            atan.clone(),
            raw(Approximation::Multiply(
                raw(Approximation::Add(ratio.clone(), tiny)),
                Computable::pi(),
            )),
        ));
        assert!(
            off_quarter
                .quarter_turn_plus_or_minus_atan_argument()
                .is_none()
        );
        assert!(off_quarter.cached().is_none());
        let quarter = raw(Approximation::Add(
            atan,
            raw(Approximation::Multiply(ratio, Computable::pi())),
        ));
        assert!(quarter.pi_atan_linear_form(0, AngleUse::Identity).is_none());
        assert!(quarter.pi_atan_linear_form(1, AngleUse::Identity).is_none());
        // A smaller unsuccessful search must not poison the later certificate.
        assert!(quarter.quarter_turn_plus_or_minus_atan_argument().is_some());
        assert!(quarter.cached().is_none());
    }

    /// Recognize atan(4/3)+pi/4 after a zero-budget attempt declines.
    /// Require positive sine, negative cosine and exact squared values 49/50 and 1/50
    /// via bounded Laurent proofs. The generated values need not be rational leaves;
    /// the original angle must remain unsampled.
    #[test]
    fn diagonal_rotation_reuses_exact_coefficients_without_refinement() {
        let atan = Computable::rational(Rational::fraction(4, 3).unwrap()).atan();
        let angle = raw(Approximation::Add(atan, Computable::pi().shift_right(2)));
        assert!(angle.pi_atan_linear_form(0, AngleUse::Identity).is_none());
        assert!(angle.diagonal_turn_plus_or_minus_atan_argument().is_some());
        let sine = angle.clone().sin();
        let cosine = angle.clone().cos();
        assert_eq!(sine.exact_sign(), Some(Sign::Plus));
        assert_eq!(cosine.exact_sign(), Some(Sign::Minus));
        // These are composed quadratic values, not rational leaves. Require
        // the exact value certificate, without claiming leaf representation.
        assert_eq!(
            sine.square().bounded_laurent_rational(64),
            Some(Rational::fraction(49, 50).unwrap())
        );
        assert_eq!(
            cosine.square().bounded_laurent_rational(64),
            Some(Rational::fraction(1, 50).unwrap())
        );
        assert!(angle.cached().is_none());
    }

    /// Decline five forms outside the odd-pi/4, unit-atan recognizer while retaining unsampled roots.
    /// Keep a 10^-12 offset, doubled atan multiplicity, pi/3 and pi/2 shifts, and a
    /// second distinct atan argument explicit. A quarter turn belongs to another recognizer.
    #[test]
    fn diagonal_rotation_never_discards_offsets_or_changes_atan_multiplicity() {
        let atan = Computable::rational(Rational::fraction(4, 3).unwrap()).atan();
        let diagonal = atan.clone().add(Computable::pi().shift_right(2));
        for value in [
            diagonal.clone().add(Computable::rational(
                Rational::fraction(1, 1_000_000_000_000).unwrap(),
            )),
            diagonal.shift_left(1),
            atan.clone()
                .add(Computable::pi().multiply_rational(Rational::fraction(1, 3).unwrap())),
            atan.clone().add(Computable::pi().shift_right(1)),
            atan.add(Computable::rational(Rational::fraction(5, 12).unwrap()).atan()),
        ] {
            assert!(value.diagonal_turn_plus_or_minus_atan_argument().is_none());
            assert!(value.cached().is_none());
        }
    }
}

/// Check optional Laurent reconstruction's success/refusal without sampling the queried root.
/// This fixture distinguishes a covered radical polynomial from a surviving opaque sine;
/// semantic equality and evidence-retention consumers have separate tests.
#[cfg(test)]
mod pi_laurent_compaction_node_tests {
    use super::*;

    /// Require compaction of (pi+sqrt(13))²-pi² and refusal of sin(7)+sqrt(13).
    /// Both roots stay unsampled before and after the call. The test checks admission
    /// and cache state, not the reconstructed value's equality by itself.
    #[test]
    fn compact_pi_laurent_uses_no_approximation_for_success_or_failure() {
        let root = Computable::sqrt_rational(Rational::from(13));
        let binomial = Computable::pi().add(root.clone());
        let covered = binomial.square().add(Computable::pi().square().negate());
        let opaque = Computable::rational(Rational::from(7)).sin().add(root);
        for (value, supported) in [(covered, true), (opaque, false)] {
            assert!(value.cached().is_none());
            assert_eq!(value.compact_pi_laurent().is_some(), supported);
            assert!(value.cached().is_none());
        }
    }
}

/// Recognized rational offset plus rational multiples of pi and one principal acos.
/// The optional retained argument must already be admitted in [-1,1]. Complementary
/// nonnegative rational arguments may share this form through their exact unit-circle
/// relation. Clone copies coefficients and shares the argument; it adds no domain proof.
#[derive(Clone)]
struct PiAcosLinearForm {
    /// Exact rational offset independent of the inverse angle and pi.
    constant: Rational,
    /// Exact rational coefficient of pi, including complementary-angle adjustments.
    pi: Rational,
    /// Exact coefficient of the retained principal acos, possibly zero.
    acos: Rational,
    /// Retained acos operand; zero coefficients may still retain an argument.
    argument: Option<Computable>,
}

/// Rational offset and pi coefficient with a linear list of principal arctangent terms.
/// Distinct structurally recognized operands remain separate for sign/order deductions.
/// This is not a minimal transcendence basis or a general atan addition formula.
/// Clone copies the list and coefficients while sharing its Computable operands.
#[derive(Clone)]
struct PiAtanTermsForm {
    /// Exact rational offset used by the sign recognizer.
    constant: Rational,
    /// Exact rational multiplier of pi.
    pi: Rational,
    /// Pairs of retained atan operand and rational multiplier; scaling may leave zero multipliers.
    terms: Vec<(Computable, Rational)>,
}

// A bounded recognition form for exact rational combinations of positive
// rational square roots and opaque linear atoms. Independent radicals retain
// their identities instead of turning their entire sum into one opaque atom.
/// Exact rational linear combination of principal rational roots and opaque scalar atoms.
/// Root entries hold (radicand, multiplier); atom entries hold (value, multiplier).
/// Operands must already be defined and roots nonnegative. Square extraction is
/// partial, so distinct stored radicals need not be algebraically independent.
/// Clone copies vectors and rationals while sharing opaque nodes and retained facts.
#[derive(Clone)]
struct RadicalCoefficient {
    /// Exact root-free and atom-free summand.
    rational: Rational,
    /// Nonzero coefficients keyed by retained radicands; normally at most eight, without full factorization.
    radicals: Vec<(Rational, Rational)>,
    /// Opaque value/coefficient pairs merged by structural recognition; no local atom-count cap.
    atoms: Vec<(Computable, Rational)>,
}

/// Optional exact coefficient arithmetic with restricted nonlinear combinations.
/// None declines this representation; it is not a typed domain/resource diagnosis.
/// These helpers neither poll cancellation nor impose a coefficient-bit or total-work limit.
impl RadicalCoefficient {
    // Bounds optional symbolic recognition, never the underlying exact DAG.
    /// Maximum distinct retained radical entries accepted by insertion; not a bound on opaque atoms.
    const MAX_RADICAL_TERMS: usize = 8;

    /// Create a coefficient containing only the exact rational summand, including canonical zero.
    fn rational(value: Rational) -> Self {
        Self {
            rational: value,
            radicals: Vec::new(),
            atoms: Vec::new(),
        }
    }

    /// Represent value*sqrt(radicand), requiring a nonnegative rational radicand.
    /// Reuse retained partial square extraction, absorb its scale and fold residual one
    /// or a zero multiplier into the rational part. This does not fully factor every radicand.
    fn radical(value: Rational, radicand: Rational) -> Self {
        let (scale, radicand) = radicand.extract_square_reduced_retained();
        let value = value * scale;
        if radicand.is_one() || value.sign() == Sign::NoSign {
            return Self::rational(value);
        }
        Self {
            rational: Rational::zero(),
            radicals: vec![(radicand, value)],
            atoms: Vec::new(),
        }
    }

    /// Retain an already-defined scalar as one opaque atom with coefficient one.
    /// No rational/zero recognition or domain validation is attempted here.
    fn atom(value: Computable) -> Self {
        Self {
            rational: Rational::zero(),
            radicals: Vec::new(),
            atoms: vec![(value, Rational::one())],
        }
    }

    /// Recognize the empty exact form: zero rational part and no radical or atom entries.
    /// False means this stored form is not empty, not proof that its scalar value is nonzero.
    fn is_zero(&self) -> bool {
        self.rational.sign() == Sign::NoSign && self.radicals.is_empty() && self.atoms.is_empty()
    }

    /// Merge a normalized radical term by exact radicand equality, dropping zero coefficients.
    /// Residual one contributes to the rational part; other radicands are not reduced here.
    /// At eight distinct entries a new key returns None without mutation, while existing
    /// keys can still cancel. Callers maintain the cap and fold zero radicands beforehand.
    fn insert_radical(&mut self, radicand: Rational, coefficient: Rational) -> Option<()> {
        if coefficient.sign() == Sign::NoSign {
            return Some(());
        }
        if radicand.is_one() {
            self.rational = &self.rational + coefficient;
            return Some(());
        }
        if let Some(index) = self
            .radicals
            .iter()
            .position(|(candidate, _)| *candidate == radicand)
        {
            self.radicals[index].1 = &self.radicals[index].1 + coefficient;
            if self.radicals[index].1.sign() == Sign::NoSign {
                self.radicals.remove(index);
            }
        } else {
            if self.radicals.len() == Self::MAX_RADICAL_TERMS {
                return None;
            }
            self.radicals.push((radicand, coefficient));
        }
        Some(())
    }

    /// Merge a linear atom by internal structural equality and drop a cancelled coefficient.
    /// A zero input coefficient is ignored. Distinct but mathematically equal opaque
    /// values need not merge; this method has no separate atom-count limit.
    fn insert_atom(&mut self, atom: Computable, coefficient: Rational) {
        if coefficient.sign() == Sign::NoSign {
            return;
        }
        if let Some(index) = self
            .atoms
            .iter()
            .position(|(candidate, _)| Computable::internal_structural_eq(candidate, &atom))
        {
            self.atoms[index].1 = &self.atoms[index].1 + coefficient;
            if self.atoms[index].1.sign() == Sign::NoSign {
                self.atoms.remove(index);
            }
        } else {
            self.atoms.push((atom, coefficient));
        }
    }

    /// Consume two coefficients, merging rationals, radicals and then opaque atoms in order.
    /// Decline if an intermediate radical insertion exceeds its cap, even if a later term
    /// could cancel it. Partial local work is discarded with the consumed value on None.
    fn add(mut self, other: Self) -> Option<Self> {
        self.rational = self.rational + other.rational;
        for (radicand, coefficient) in other.radicals {
            self.insert_radical(radicand, coefficient)?;
        }
        for (atom, coefficient) in other.atoms {
            self.insert_atom(atom, coefficient);
        }
        Some(self)
    }

    /// Multiply every summand by an exact rational, removing zero radical/atom entries.
    /// Scaling by zero produces the empty coefficient form. No domain validation is added.
    fn scale_in_place(&mut self, scale: &Rational) {
        self.rational *= scale;
        for (_, coefficient) in &mut self.radicals {
            *coefficient *= scale;
        }
        for (_, coefficient) in &mut self.atoms {
            *coefficient *= scale;
        }
        self.radicals
            .retain(|(_, coefficient)| coefficient.sign() != Sign::NoSign);
        self.atoms
            .retain(|(_, coefficient)| coefficient.sign() != Sign::NoSign);
    }

    /// Distribute supported products, using equal-root squares and partial square extraction.
    /// Rational factors may scale opaque atoms, but atom*atom and atom*radical products
    /// decline before expansion. Intermediate radical-cap failures also decline;
    /// None does not imply the exact product is undefined or lacks another representation.
    fn multiply(self, other: &Self) -> Option<Self> {
        if (!self.atoms.is_empty() && (!other.radicals.is_empty() || !other.atoms.is_empty()))
            || (!other.atoms.is_empty() && !self.radicals.is_empty())
        {
            return None;
        }
        let mut result = Self::rational(&self.rational * &other.rational);
        for (radicand, coefficient) in &self.radicals {
            result.insert_radical(radicand.clone(), coefficient * &other.rational)?;
        }
        for (radicand, coefficient) in &other.radicals {
            result.insert_radical(radicand.clone(), coefficient * &self.rational)?;
        }
        for (left, left_coefficient) in self.radicals {
            for (right, right_coefficient) in &other.radicals {
                let coefficient = &left_coefficient * right_coefficient;
                if left == *right {
                    result.rational = result.rational + coefficient * &left;
                } else {
                    let (scale, radicand) = (&left * right).extract_square_reduced_retained();
                    result.insert_radical(radicand, coefficient * scale)?;
                }
            }
        }
        for (atom, coefficient) in self.atoms {
            result.insert_atom(atom, coefficient * &other.rational);
        }
        for (atom, coefficient) in &other.atoms {
            result.insert_atom(atom.clone(), coefficient * &self.rational);
        }
        Some(result)
    }

    /// Invert a nonzero rational or an atom-free single-radical form using its conjugate norm.
    /// For a+b*sqrt(d), require invertible rational norm a²-b²*d, then return
    /// (a-b*sqrt(d))/norm. Atoms, multiple radicals and zero norm decline; zero norm
    /// alone is not a proof that the original value is zero. Caller domain assumptions persist.
    fn inverse(self) -> Option<Self> {
        if !self.atoms.is_empty() {
            return None;
        }
        match self.radicals.as_slice() {
            [] => Some(Self::rational(self.rational.inverse().ok()?)),
            [(radicand, coefficient)] => {
                let norm = &self.rational * &self.rational - coefficient * coefficient * radicand;
                let inverse_norm = norm.inverse().ok()?;
                Some(Self {
                    rational: self.rational * &inverse_norm,
                    radicals: vec![(radicand.clone(), -coefficient * inverse_norm)],
                    atoms: Vec::new(),
                })
            }
            _ => None,
        }
    }
}

/// Sorted finite sum of pi^power times restricted exact RadicalCoefficient values.
/// Powers are signed i32 and distinct, covering reciprocals of every signed-i16
/// named pi exponent; structurally empty coefficients are omitted.
/// The empty vector denotes zero. This bounded recognition form does not replace
/// the source DAG or prove independence of opaque atoms; Clone copies coefficient
/// storage while retaining shared opaque dependencies.
#[derive(Clone)]
struct PiLaurentPolynomial {
    /// Increasing signed powers paired with nonempty coefficients; normal insertion admits at most eight.
    terms: Vec<(i32, RadicalCoefficient)>,
}

// This normal form is a bounded recognition fast path, not an exactness
// authority. A depth limit alone still permits exponential traversal of a
// wide, mostly unshared arithmetic DAG before the query returns `None`.
// Bound aggregate node visits as well; callers retain their ordinary exact
// representation when this recognition budget is exhausted.
/// Limit charged uncached node visits in one Laurent recognition query to 512.
/// Shared-node memo hits bypass the charge; recursive depth is a separate input.
/// Coefficient arithmetic, allocations and structural comparisons are not fully
/// metered by this count, and exhaustion can leave an exact opaque remainder.
const MAX_PI_LAURENT_NORMAL_FORM_NODES: usize = 512;

/// Preserve sorted Laurent terms with checked exponents and restricted coefficient arithmetic.
/// Optional failure keeps the source DAG authoritative; these helpers do not poll
/// cancellation or provide total-work, coefficient-growth or memory accounting.
impl PiLaurentPolynomial {
    /// Maximum distinct pi powers admitted during insertion, including intermediate expansion.
    const MAX_TERMS: usize = 8;

    /// Create one term at any representable signed power, or the empty polynomial for structural zero.
    /// The coefficient is trusted to satisfy its own domain/storage invariants.
    fn monomial(power: i32, coefficient: RadicalCoefficient) -> Self {
        Self {
            terms: (!coefficient.is_zero())
                .then_some((power, coefficient))
                .into_iter()
                .collect(),
        }
    }

    /// Insert in increasing power order or merge an existing coefficient, removing structural zero.
    /// Decline a ninth distinct power or failed coefficient addition. The receiver stays
    /// unchanged on either failure because a matching coefficient is cloned before merging.
    fn insert(&mut self, power: i32, coefficient: RadicalCoefficient) -> Option<()> {
        if coefficient.is_zero() {
            return Some(());
        }
        match self
            .terms
            .binary_search_by_key(&power, |(candidate, _)| *candidate)
        {
            Ok(index) => {
                let sum = self.terms[index].1.clone().add(coefficient)?;
                if sum.is_zero() {
                    self.terms.remove(index);
                } else {
                    self.terms[index].1 = sum;
                }
            }
            Err(index) => {
                if self.terms.len() == Self::MAX_TERMS {
                    return None;
                }
                self.terms.insert(index, (power, coefficient));
            }
        }
        Some(())
    }

    /// Consume and merge terms in the right operand's stored order, preserving sorted powers.
    /// An intermediate term/coefficient cap can decline before later cancellations;
    /// partial changes are confined to the consumed local value.
    fn add(mut self, other: Self) -> Option<Self> {
        for (power, coefficient) in other.terms {
            self.insert(power, coefficient)?;
        }
        Some(self)
    }

    /// Scale every coefficient by an exact rational, clearing the polynomial for scale zero.
    /// For admitted nonzero coefficients, a nonzero rational scale preserves stored powers.
    fn scaled(mut self, scale: Rational) -> Self {
        if scale.sign() == Sign::NoSign {
            self.terms.clear();
            return self;
        }
        for (_, coefficient) in &mut self.terms {
            coefficient.scale_in_place(&scale);
        }
        self
    }

    /// Convolve term pairs with checked i32 exponent sums and restricted coefficient products.
    /// Decline exponent overflow, unsupported products or intermediate term/radical caps.
    /// A single right term consumes each left coefficient once, preserving insertion
    /// order; other products clone it per right term. Empty factors yield empty output.
    fn multiply(self, other: Self) -> Option<Self> {
        let mut product = Self { terms: Vec::new() };
        if let [(right_power, right_coefficient)] = other.terms.as_slice() {
            // Each owned left coefficient is consumed exactly once when the
            // right polynomial has one term. Preserve the ordinary insertion
            // order and all recognition limits without copying its vectors.
            for (left_power, left_coefficient) in self.terms {
                product.insert(
                    left_power.checked_add(*right_power)?,
                    left_coefficient.multiply(right_coefficient)?,
                )?;
            }
            return Some(product);
        }
        for (left_power, left_coefficient) in self.terms {
            for (right_power, right_coefficient) in &other.terms {
                product.insert(
                    left_power.checked_add(*right_power)?,
                    left_coefficient.clone().multiply(right_coefficient)?,
                )?;
            }
        }
        Some(product)
    }

    /// Invert exactly one term by checked exponent negation and coefficient inversion.
    /// Empty or multi-term polynomials, i32::MIN exponents and unrecognized coefficient
    /// inverses decline; this is not a general rational-function inversion algorithm.
    fn inverse_monomial(mut self) -> Option<Self> {
        if self.terms.len() != 1 {
            return None;
        }
        let (power, coefficient) = self.terms.pop()?;
        Some(Self::monomial(power.checked_neg()?, coefficient.inverse()?))
    }
}

/// Combine linear atan evidence without evaluating inverse functions or polling cancellation.
/// Structural matching and rational arithmetic have no independent list-size or work cap.
impl PiAtanTermsForm {
    /// Multiply the offset, pi multiplier and every atan coefficient by the rational scale.
    /// Retain the operand list even when coefficients become zero; add performs pruning.
    fn scaled(mut self, scale: Rational) -> Self {
        self.constant *= &scale;
        self.pi *= &scale;
        for (_, coefficient) in &mut self.terms {
            *coefficient *= &scale;
        }
        self
    }

    /// Merge structurally matching atan operands, add offset/pi coefficients and remove zero terms.
    /// Preserve existing order, appending new operands. Equality is structural recognition,
    /// not a decision procedure for all mathematically equal arctangents.
    fn add(mut self, other: Self) -> Self {
        self.constant = self.constant + other.constant;
        self.pi = self.pi + other.pi;
        for (argument, coefficient) in other.terms {
            if let Some((_, existing)) = self
                .terms
                .iter_mut()
                .find(|(candidate, _)| Computable::internal_structural_eq(candidate, &argument))
            {
                *existing = existing.clone() + coefficient;
            } else {
                self.terms.push((argument, coefficient));
            }
        }
        self.terms
            .retain(|(_, coefficient)| coefficient.sign() != Sign::NoSign);
        self
    }
}

/// Combine a single principal-acos basis with exact rational scaling and complementary angles.
/// Inputs must already satisfy their real domains; no approximation or cancellation poll occurs.
impl PiAcosLinearForm {
    /// Scale all rational coefficients while retaining the optional argument, even at zero scale.
    fn scaled(mut self, scale: Rational) -> Self {
        self.constant *= &scale;
        self.pi *= &scale;
        self.acos *= scale;
        self
    }

    /// Merge the same structural acos operand or convert a nonnegative rational complement.
    /// For distinct arguments a,b, require a,b>=0 and a²+b²=1, then substitute
    /// acos(b)=pi/2-acos(a) and retain a. Signs are essential to select the principal
    /// branches. Unsupported distinct arguments decline even if a coefficient is zero;
    /// the result may retain an argument whose final coefficient cancels.
    fn add(self, mut other: Self) -> Option<Self> {
        let argument = match (&self.argument, &other.argument) {
            (Some(left), Some(right)) if !Computable::internal_structural_eq(left, right) => {
                // In the first quadrant complementary sine/cosine arguments
                // give acos(a)+acos(b)=pi/2. The exact unit-circle equation
                // and both signs are necessary; squares alone lose the branch.
                let a = left.exact_rational()?;
                let b = right.exact_rational()?;
                if a.sign() == Sign::Minus
                    || b.sign() == Sign::Minus
                    || &a * &a + &b * &b != Rational::one()
                {
                    return None;
                }
                other.pi =
                    other.pi + &other.acos * Rational::fraction(1, 2).expect("two is nonzero");
                other.acos = -other.acos;
                Some(left.clone())
            }
            (Some(argument), _) | (_, Some(argument)) => Some(argument.clone()),
            (None, None) => None,
        };
        Some(Self {
            constant: self.constant + other.constant,
            pi: self.pi + other.pi,
            acos: self.acos + other.acos,
            argument,
        })
    }
}

/// For qπ + x (or qπ − x when reflected), return the coordinate swap
/// and the signs multiplying the resulting sine and cosine coordinates.
/// Require 2q integral. Integer q only needs its parity. For odd 2q the
/// sine sign is sin(qπ), and reflection negates the sine of x before the
/// swap. This exact coefficient test does no argument evaluation.
fn quarter_turn_signs(pi: &Rational, reflected: bool) -> Option<(bool, Sign, Sign)> {
    if let Some(multiple) = pi.integer_magnitude() {
        let cosine = if multiple.bit(0) {
            Sign::Minus
        } else {
            Sign::Plus
        };
        return Some((false, if reflected { -cosine } else { cosine }, cosine));
    }
    let doubled = pi * Rational::new(2);
    let turns = doubled.integer_magnitude()?;
    let sine = if turns.bit(1) ^ (pi.sign() == Sign::Minus) {
        Sign::Minus
    } else {
        Sign::Plus
    };
    Some((true, sine, if reflected { sine } else { -sine }))
}

/// Combine a single principal-atan basis and extract exact quarter-turn coordinate permutations.
/// Defined operands are a precondition; these helpers do not refine or poll cancellation.
impl PiAtanLinearForm {
    /// Recognize k*pi/2 ± atan(x), returning (swap, sine_sign, cosine_sign, x).
    /// Require zero rational offset, atan coefficient ±1 and an existing operand.
    /// For even k, signs multiply sin(atan(x)) and cos(atan(x)); for odd k, swap those
    /// base coordinates first. Exact parity handles negative turns without reducing x.
    /// Other coefficients/turns decline, rather than being rounded to a supported angle.
    fn quarter_turn_parts(self) -> Option<(bool, Sign, Sign, Computable)> {
        if self.constant.sign() != Sign::NoSign
            || (!self.atan.is_one() && !self.atan.is_minus_one())
        {
            return None;
        }
        let (swap, sine, cosine) = quarter_turn_signs(&self.pi, self.atan.is_minus_one())?;
        Some((swap, sine, cosine, self.argument?))
    }

    /// Scale the rational offset, pi and atan coefficients without dropping the retained argument.
    fn scaled(mut self, scale: Rational) -> Self {
        self.constant *= &scale;
        self.pi *= &scale;
        self.atan *= scale;
        self
    }

    /// Add coefficients only when retained atan arguments match structurally or one is absent.
    /// Different arguments decline even with zero multipliers. Cancellation may leave a
    /// zero atan coefficient with its original operand still present.
    fn add(self, other: Self) -> Option<Self> {
        let argument = match (&self.argument, &other.argument) {
            (Some(left), Some(right)) if !Computable::internal_structural_eq(left, right) => {
                return None;
            }
            (Some(argument), _) | (_, Some(argument)) => Some(argument.clone()),
            (None, None) => None,
        };
        Some(Self {
            constant: self.constant + other.constant,
            pi: self.pi + other.pi,
            atan: self.atan + other.atan,
            argument,
        })
    }
}

/// Sign queries may inspect retained dot products. Constructor and
/// rotation queries keep their existing direct and Laurent precedence.
#[derive(Clone, Copy, PartialEq, Eq)]
enum AngleUse {
    /// Recover an identity for use in another expression.
    Identity,
    /// Prove a sign without changing the retained recipe.
    Sign,
}

/// One direct angle form times a strictly positive power of two.
/// Only sign queries can leave a scale outstanding. In particular
/// these weights are never reduced modulo a full turn.
#[derive(Clone)]
struct WeightedAngle<F> {
    /// Coefficients before applying the outstanding binary scale.
    form: F,
    /// Sum of deferred wide shifts along a path, including nested offsets.
    shift: i64,
    /// Limit alignment after a dot product or an unnegatable exponent.
    guarded: bool,
}

/// Propagate common scales through an ordered linear combination.
impl<F> WeightedAngle<F> {
    /// Apply a rational coefficient without disturbing the binary factor.
    fn scaled(mut self, q: Rational, scale: impl Fn(F, Rational) -> F) -> Self {
        self.form = scale(self.form, q);
        self
    }

    /// Apply only the residual shift after extracting a shared factor.
    /// Use the existing rational shift operation in representable steps.
    /// As with ordinary offsets, allocation can grow with the shift.
    fn expanded(mut self, scale: impl Fn(F, Rational) -> F) -> Option<F> {
        while self.shift != 0 {
            let step = self.shift.clamp(-i64::from(i32::MAX), i64::from(i32::MAX)) as i32;
            self.form = scale(self.form, Computable::power_of_two_rational(step)?);
            self.shift -= i64::from(step);
        }
        Some(self.form)
    }

    /// Keep the exponent closest to zero between the two powers.
    /// For like signs only the difference needs expansion. For
    /// opposite signs neither operand grows beyond its original scale.
    /// Check the gap before expanding either guarded scale, even for
    /// a zero lane.
    #[inline]
    fn combine(
        self,
        other: Self,
        add: impl Fn(F, F) -> Option<F>,
        scale: impl Fn(F, Rational) -> F + Copy,
    ) -> Option<Self> {
        let guarded = self.guarded || other.guarded;
        if self.shift == other.shift {
            return Some(Self {
                form: add(self.form, other.form)?,
                shift: self.shift,
                guarded,
            });
        }
        let mut left = self;
        let mut right = other;
        if guarded && left.shift.abs_diff(right.shift) >= AtanRotation::MAX_WEIGHT_BITS {
            return None;
        }
        let shift = 0_i64.clamp(left.shift.min(right.shift), left.shift.max(right.shift));
        left.shift -= shift;
        right.shift -= shift;
        Some(Self {
            form: add(left.expanded(scale)?, right.expanded(scale)?)?,
            shift,
            guarded: guarded && shift != 0,
        })
    }
}

/// Temporary direct projection of a defined angle. The form F determines
/// the admissible leaves, exact scaling and ordered addition. Each walk
/// belongs to one root, one interpretation and one query.
struct AngleWalk<F> {
    /// Permit retained three-term sums only when deciding signs.
    purpose: AngleUse,
    /// Once a dot product is reached, avoid expanding extreme binary
    /// offsets in its children and in the remainder of this new path.
    saw_dot: bool,
    /// Delay reference-count checks and memo storage on small inputs.
    visits: usize,
    /// Successful shared subexpressions keyed by live node, depth and shift guard.
    /// Operands remain borrowed from the input throughout the query.
    shared: std::collections::HashMap<(*const Node, usize, bool), WeightedAngle<F>>,
}

/// Preserve grouping, including the first retained operand used for
/// complementary acos arguments. Allocation identity can only save work.
impl<F: Clone> AngleWalk<F> {
    /// Begin with no allocated table or retained proofs.
    fn new(purpose: AngleUse) -> Self {
        Self {
            purpose,
            saw_dot: false,
            visits: 0,
            shared: std::collections::HashMap::new(),
        }
    }

    /// Return exact identity coefficients or a sign-equivalent form.
    /// Only at the root can the common positive multiplier be omitted.
    fn read(
        &mut self,
        value: &Computable,
        depth: usize,
        leaf: impl Fn(&Computable) -> Option<F> + Copy,
        add: impl Fn(F, F) -> Option<F> + Copy,
        scale: impl Fn(F, Rational) -> F + Copy,
    ) -> Option<F> {
        Some(self.project(value, depth, leaf, add, scale)?.form)
    }

    /// Visit the left branch first, using either exact rational factor
    /// of a product in left-to-right preference order. Inspect all three
    /// dot lanes, even at zero weight. Decline unsupported leaves and
    /// exhausted depth without publishing a partial result.
    ///
    /// When both addition edges share a child and the shift guard stays
    /// unchanged, reuse the first form immediately. After 64 visits,
    /// also reuse completed forms for other shared nodes at the
    /// same remaining depth and guard. A hit still contributes once per edge.
    /// Depth limits recursion only. The table, coefficients, structural
    /// comparisons and nested helpers have no aggregate resource cap.
    fn project(
        &mut self,
        value: &Computable,
        depth: usize,
        leaf: impl Fn(&Computable) -> Option<F> + Copy,
        add: impl Fn(F, F) -> Option<F> + Copy,
        scale: impl Fn(F, Rational) -> F + Copy,
    ) -> Option<WeightedAngle<F>> {
        let next = depth.checked_sub(1)?;
        let shared = self.visits >= 64 && Arc::strong_count(&value.internal) > 1;
        let key = (Arc::as_ptr(&value.internal), depth, self.saw_dot);
        if shared && let Some(form) = self.shared.get(&key) {
            return Some(form.clone());
        }
        self.visits = self.visits.saturating_add(1);
        let mut child = |node: &Computable| self.project(node, next, leaf, add, scale);
        let form = match &value.internal.approximation {
            Approximation::Add(a, b) => {
                let left = child(a)?;
                // Both edges have the same depth. Reuse the left
                // projection only if the shift guard also stayed fixed.
                if Arc::ptr_eq(&a.internal, &b.internal) && self.saw_dot == key.2 {
                    WeightedAngle {
                        form: add(left.form.clone(), left.form)?,
                        ..left
                    }
                } else {
                    left.combine(self.project(b, next, leaf, add, scale)?, add, scale)?
                }
            }
            Approximation::Negate(a) => child(a)?.scaled(Rational::new(-1), scale),
            Approximation::Offset(a, n) => {
                let mut part = child(a)?;
                if self.purpose == AngleUse::Sign
                    && u64::from(n.unsigned_abs()) >= AtanRotation::MAX_WEIGHT_BITS
                {
                    part.shift = part.shift.checked_add(i64::from(*n))?;
                    part.guarded =
                        part.shift != 0 && (part.guarded || self.saw_dot || *n == i32::MIN);
                    part
                } else {
                    part.scaled(Computable::power_of_two_rational(*n)?, scale)
                }
            }
            Approximation::Multiply(a, b) => {
                if let Some(q) = a.exact_rational() {
                    child(b)?.scaled(q, scale)
                } else {
                    let q = b.exact_rational()?;
                    child(a)?.scaled(q, scale)
                }
            }
            Approximation::LinearCombination3(dot) => {
                if self.purpose == AngleUse::Identity {
                    return None;
                }
                self.saw_dot = true;
                crate::trace_dispatch!("computable", "direct_angle", "dot");
                let mut lane = |i: usize| {
                    let form = self.project(&dot.coefficients[i], next, leaf, add, scale)?;
                    Some(form.scaled(dot.values[i].clone(), scale))
                };
                lane(0)?
                    .combine(lane(1)?, add, scale)?
                    .combine(lane(2)?, add, scale)?
            }
            _ => WeightedAngle {
                form: leaf(value)?,
                shift: 0,
                guarded: false,
            },
        };
        if shared {
            self.shared.insert(key, form.clone());
        }
        Some(form)
    }
}

/// Native exact-expression construction, retained algebraic/angle recognition and probability recipes.
/// These methods operate on already-defined finite real operands, with additional
/// nonzero, nonnegative or probability-domain preconditions where stated. Native
/// infallible constructors are not substitutes for checked Real admission: cancellation
/// or zero factors can discard unvalidated raw subgraphs, and inverse zero is not
/// rejected here. Optional forms distinguish recognition success from refusal.
///
/// Simplifications preserve exact definitions and selected structural facts under
/// those preconditions; they need not produce one canonical storage shape. Newly
/// allocated wrappers commonly start with no outer abort signal, while identity
/// returns can keep an existing handle. Nested work and numerical evaluation have
/// no single total-work/memory limit; individual method docs describe the local guards.
impl Computable {
    /// Recognize a restricted Laurent form using the supplied depth budget and 512 node charges.
    /// Start with no shared-node memo; unsupported subexpressions may survive as exact
    /// opaque atoms. None is a recognition refusal, not a proof of irrationality or
    /// invalidity. Operands must already be defined; this query is not a domain validator
    /// and neither approximates nor polls the signal. The counters are not total resource bounds.
    fn pi_laurent_polynomial(&self, budget: usize) -> Option<PiLaurentPolynomial> {
        let mut memo = None;
        let mut remaining_work = MAX_PI_LAURENT_NORMAL_FORM_NODES;
        self.pi_laurent_polynomial_with_memo(budget, &mut remaining_work, &mut memo)
    }

    /// Recursively retain exact rational, shared-constant, radical and opaque-atom structure.
    /// Use a query-local allocation-keyed memo only for shared nodes; a hit returns before
    /// depth/work checks. Otherwise charge one visit, then descend with depth minus one.
    /// Inverse trig leaves remain atoms; supported arithmetic expands within coefficient
    /// and exponent limits. After expansion fails, a product of structurally equal x
    /// and 1/x can still become one when the divisor retains a nonzero sign. Charge
    /// one additional visit for that proof; structural comparison has its own work
    /// outside the visit counter. This query retains the source graph and controls.
    /// Other failures become opaque atoms, so a successful form need not be fully
    /// expanded or fit reconstruction's envelope.
    ///
    /// Nonnegative rational sqrt arguments can become radical coefficients. Inverses
    /// expand only for admitted monomials with a recognized coefficient inverse;
    /// unrecognized inverses can remain opaque. Later structural cancellation assumes
    /// all original operands are defined, rather than independently validating them.
    /// Memo entries include the current query's result, potentially an opaque fallback;
    /// no failed recognition is stored as a persistent negative mathematical fact.
    fn pi_laurent_polynomial_with_memo(
        &self,
        budget: usize,
        remaining_work: &mut usize,
        memo: &mut Option<Vec<(usize, Option<PiLaurentPolynomial>)>>,
    ) -> Option<PiLaurentPolynomial> {
        let key = Arc::as_ptr(&self.internal) as usize;
        let shared = Arc::strong_count(&self.internal) > 1;
        if shared
            && let Some((_, value)) = memo
                .as_ref()
                .and_then(|memo| memo.iter().find(|(candidate, _)| *candidate == key))
        {
            return value.clone();
        }
        if budget == 0 || *remaining_work == 0 {
            return None;
        }
        *remaining_work -= 1;
        let result = if let Some(rational) = self.exact_rational() {
            Some(PiLaurentPolynomial::monomial(
                0,
                RadicalCoefficient::rational(rational),
            ))
        } else if let Some(polynomial) = match self.shared_constant_kind() {
            Some(SharedConstant::Pi) => Some(PiLaurentPolynomial::monomial(
                1,
                RadicalCoefficient::rational(Rational::one()),
            )),
            Some(SharedConstant::InvPi) => Some(PiLaurentPolynomial::monomial(
                -1,
                RadicalCoefficient::rational(Rational::one()),
            )),
            Some(SharedConstant::Tau) => Some(PiLaurentPolynomial::monomial(
                1,
                RadicalCoefficient::rational(Rational::new(2)),
            )),
            Some(SharedConstant::Sqrt2) => Some(PiLaurentPolynomial::monomial(
                0,
                RadicalCoefficient::radical(Rational::one(), Rational::new(2)),
            )),
            Some(SharedConstant::Sqrt3) => Some(PiLaurentPolynomial::monomial(
                0,
                RadicalCoefficient::radical(Rational::one(), Rational::new(3)),
            )),
            _ => None,
        } {
            Some(polynomial)
        } else if self.atan_argument().is_some()
            || self.asin_argument().is_some()
            || self.acos_argument().is_some()
        {
            Some(PiLaurentPolynomial::monomial(
                0,
                RadicalCoefficient::atom(self.clone()),
            ))
        } else {
            let expanded = (|| match &self.internal.approximation {
                Approximation::Add(left, right) => left
                    .pi_laurent_polynomial_with_memo(budget - 1, remaining_work, memo)?
                    .add(right.pi_laurent_polynomial_with_memo(
                        budget - 1,
                        remaining_work,
                        memo,
                    )?),
                Approximation::Multiply(left, right) => left
                    .pi_laurent_polynomial_with_memo(budget - 1, remaining_work, memo)?
                    .multiply(right.pi_laurent_polynomial_with_memo(
                        budget - 1,
                        remaining_work,
                        memo,
                    )?),
                Approximation::Negate(child) => Some(
                    child
                        .pi_laurent_polynomial_with_memo(budget - 1, remaining_work, memo)?
                        .scaled(Rational::new(-1)),
                ),
                Approximation::Offset(child, shift) => Some(
                    child
                        .pi_laurent_polynomial_with_memo(budget - 1, remaining_work, memo)?
                        .scaled(Self::power_of_two_rational(*shift)?),
                ),
                Approximation::Inverse(child) => child
                    .pi_laurent_polynomial_with_memo(budget - 1, remaining_work, memo)?
                    .inverse_monomial(),
                Approximation::Square(child) => {
                    let child =
                        child.pi_laurent_polynomial_with_memo(budget - 1, remaining_work, memo)?;
                    child.clone().multiply(child)
                }
                Approximation::Sqrt(child) => {
                    let child =
                        child.pi_laurent_polynomial_with_memo(budget - 1, remaining_work, memo)?;
                    let radicand = match child.terms.as_slice() {
                        [] => Rational::zero(),
                        [(0, coefficient)]
                            if coefficient.radicals.is_empty() && coefficient.atoms.is_empty() =>
                        {
                            coefficient.rational.clone()
                        }
                        _ => return None,
                    };
                    if radicand.sign() == Sign::Minus {
                        return None;
                    }
                    Some(PiLaurentPolynomial::monomial(
                        0,
                        RadicalCoefficient::radical(Rational::one(), radicand),
                    ))
                }
                Approximation::LinearCombination3(combination) => {
                    let mut sum = PiLaurentPolynomial::monomial(
                        0,
                        RadicalCoefficient::rational(Rational::zero()),
                    );
                    for (coefficient, value) in combination
                        .coefficients
                        .iter()
                        .zip(combination.values.iter())
                    {
                        sum = sum.add(
                            coefficient
                                .pi_laurent_polynomial_with_memo(budget - 1, remaining_work, memo)?
                                .scaled(value.clone()),
                        )?;
                    }
                    Some(sum)
                }
                _ => None,
            })();
            expanded.or_else(|| {
                // A coefficient containing opaque factors may prevent Laurent
                // expansion even when the complete factors are x and 1/x. Use
                // their retained nonzero relation without changing either graph.
                // This proof does not perform the graph-discarding constructor
                // rewrite, whose separate guard must preserve descendant controls.
                if *remaining_work > 0
                    && let Approximation::Multiply(left, right) = &self.internal.approximation
                {
                    for (value, inverse) in [(left, right), (right, left)] {
                        if let Approximation::Inverse(divisor) = &inverse.internal.approximation
                            && matches!(
                                divisor.immediate_sign(),
                                Some(RealSign::Positive | RealSign::Negative)
                            )
                            && Self::internal_structural_eq(value, divisor)
                        {
                            *remaining_work -= 1;
                            crate::trace_dispatch!(
                                "computable",
                                "normal_form",
                                "laurent-reciprocal-product"
                            );
                            return Some(PiLaurentPolynomial::monomial(
                                0,
                                RadicalCoefficient::rational(Rational::one()),
                            ));
                        }
                    }
                }
                Some(PiLaurentPolynomial::monomial(
                    0,
                    RadicalCoefficient::atom(self.clone()),
                ))
            })
        };
        if shared {
            memo.get_or_insert_with(|| Vec::with_capacity(8))
                .push((key, result.clone()));
        }
        result
    }

    /// Return a rational only when the optional Laurent form is empty or purely rational at power zero.
    /// On success retain its exact sign in the shared root facts; do not change the source
    /// representation or retain the rational value itself here. None leaves no negative
    /// proof and may reflect limits or a surviving radical/atom/power. Defined input
    /// operands are required; this recognizer does not certify arbitrary imported domains.
    /// For example, a raw inverse-zero expression minus itself can cancel here and
    /// publish zero; callers must validate domains before invoking this proof path.
    pub(crate) fn bounded_laurent_rational(&self, budget: usize) -> Option<Rational> {
        let polynomial = self.pi_laurent_polynomial(budget)?;
        let rational = match polynomial.terms.as_slice() {
            [] => Some(Rational::zero()),
            [(0, coefficient)]
                if coefficient.radicals.is_empty() && coefficient.atoms.is_empty() =>
            {
                Some(coefficient.rational.clone())
            }
            _ => None,
        }?;
        // A successful symbolic proof remains valid for every clone. Retain
        // its sign so later predicates do not rebuild the same normal form.
        self.internal
            .facts
            .replace_exact_sign(ExactSignCache::Valid(rational.sign()));
        Some(rational)
    }

    /// Reconstruct a depth-64 recognized Laurent form only when no opaque atoms survive.
    /// Build exact rational/root coefficients and signed pi powers by repeated squaring,
    /// then add terms. An empty polynomial reconstructs scalar zero. Preserve an already
    /// valid root sign and the original outer abort signal.
    ///
    /// None means recognition or reconstruction eligibility declined, leaving the original
    /// value available. No numerical refinement or signal poll occurs, but construction
    /// can allocate and reuse/store exact facts. The depth/node/term limits do not bound
    /// all coefficient work or retained memory; defined source operands remain a prerequisite.
    pub(crate) fn compact_pi_laurent(&self) -> Option<Self> {
        let polynomial = self.pi_laurent_polynomial(64)?;
        // Rebuild only coefficients in the admitted rational/radical basis.
        // An opaque remainder may hide an arbitrarily large graph, including
        // one left opaque after the recognition budget was exhausted.
        if polynomial
            .terms
            .iter()
            .any(|(_, coefficient)| !coefficient.atoms.is_empty())
        {
            return None;
        }
        let mut result = Self::zero();
        for (power, coefficient) in polynomial.terms {
            let mut value = Self::rational(coefficient.rational);
            for (radicand, scale) in coefficient.radicals {
                value = value.add(Self::sqrt_rational(radicand).multiply_rational(scale));
            }
            let mut exponent = power.unsigned_abs();
            let mut factor = if power < 0 {
                Self::pi_inverse_constant()
            } else {
                Self::pi()
            };
            while exponent != 0 {
                if exponent & 1 != 0 {
                    value = value.multiply(factor.clone());
                }
                exponent >>= 1;
                if exponent != 0 {
                    factor = factor.square();
                }
            }
            result = result.add(value);
        }
        // Reconstruction proves value equality, so an already certified sign
        // remains valid. Losing it could turn a later low-budget predicate
        // into Unknown even though the original expression decided exactly.
        if let ExactSignCache::Valid(sign) = self.internal.facts.exact_sign() {
            result
                .internal
                .facts
                .replace_exact_sign(ExactSignCache::Valid(sign));
        }
        result.signal = self.signal.clone();
        Some(result)
    }

    /// Extract one directly retained shared factor through negation and binary scaling.
    /// Return r only for recognized self=factor*r: a direct constant gives one, and a
    /// product with a direct constant child gives the other child. Do not search nested
    /// products or sums. Multiplication uses this to cancel pi with its reciprocal.
    /// Defined source operands are required; this is not domain validation.
    /// There is no explicit recursion/work limit or signal poll; offset arithmetic and
    /// allocation must remain admissible. A directly returned child retains its own
    /// signal; reconstructed wrappers need not transport the outer signal or become
    /// rational leaves, even when their exact value is rational.
    fn without_scaled_shared_factor(&self, factor: SharedConstant) -> Option<Computable> {
        if self.shared_constant_kind() == Some(factor) {
            return Some(Self::one());
        }
        match &self.internal.approximation {
            Approximation::Multiply(left, right) => {
                if left.shared_constant_kind() == Some(factor) {
                    return Some(right.clone());
                }
                if right.shared_constant_kind() == Some(factor) {
                    return Some(left.clone());
                }
            }
            Approximation::Negate(child) => {
                return child
                    .without_scaled_shared_factor(factor)
                    .map(Computable::negate);
            }
            Approximation::Offset(child, shift) => {
                return child
                    .without_scaled_shared_factor(factor)
                    .map(|remainder| remainder.shift_left(*shift));
            }
            _ => {}
        }
        None
    }

    /// Recognize a rational offset plus rational multiples of pi and one principal atan.
    /// At positive depth, try rational metadata, direct pi and retained atan operands,
    /// including Add, Negate, Offset and products with an exact-rational child.
    /// Sign queries also admit three-term sums and factor out common wide binary shifts.
    /// Distinct atan operands must merge structurally; multiplication prefers the left
    /// rational scale. Unsupported forms or depth zero decline without refinement.
    /// Budget limits recursive depth, not aggregate visits, coefficient growth or nested
    /// helper work. Defined operands and admissible offset shifts are preconditions;
    /// this optional reader adds no cancellation poll or independent domain validation.
    fn pi_atan_linear_form(&self, budget: usize, purpose: AngleUse) -> Option<PiAtanLinearForm> {
        AngleWalk::new(purpose).read(
            self,
            budget,
            Self::pi_atan_linear_leaf,
            PiAtanLinearForm::add,
            PiAtanLinearForm::scaled,
        )
    }

    /// Admit an exact rational, π or one retained atan operand.
    /// Unsupported leaves decline without numerical refinement.
    fn pi_atan_linear_leaf(&self) -> Option<PiAtanLinearForm> {
        if let Some(rational) = self.exact_rational() {
            return Some(PiAtanLinearForm {
                constant: rational,
                pi: Rational::zero(),
                atan: Rational::zero(),
                argument: None,
            });
        }
        if self.shared_constant_kind() == Some(SharedConstant::Pi) {
            return Some(PiAtanLinearForm {
                constant: Rational::zero(),
                pi: Rational::one(),
                atan: Rational::zero(),
                argument: None,
            });
        }
        if let Some(argument) = self.atan_argument() {
            return Some(PiAtanLinearForm {
                constant: Rational::zero(),
                pi: Rational::zero(),
                atan: Rational::one(),
                argument: Some(argument),
            });
        }
        None
    }

    /// Recognize orientation*pi/2-atan(x), with orientation exactly ±1, at depth 32.
    /// Require zero rational offset and atan coefficient -1, returning the orientation
    /// and retained operand. This reader alone does not require x to have that sign
    /// and does not prove the resulting angle lies on a reciprocal atan's principal branch.
    fn half_pi_minus_atan_argument(&self) -> Option<(Sign, Computable)> {
        let form = self.pi_atan_linear_form(32, AngleUse::Identity)?;
        if form.constant.sign() != Sign::NoSign || !form.atan.is_minus_one() {
            return None;
        }
        let orientation = if form.pi == Rational::fraction(1, 2).expect("two is nonzero") {
            Sign::Plus
        } else if form.pi == Rational::fraction(-1, 2).expect("two is nonzero") {
            Sign::Minus
        } else {
            return None;
        };
        Some((orientation, form.argument?))
    }

    /// Recognize orientation*pi/2-atan(x) only when x has the same proved nonzero sign.
    /// Return the orientation and retained operand, establishing the principal identity
    /// atan(1/x) without evaluating the angle. A missing sign or structural form declines;
    /// the underlying depth-32 reader and exact-sign helpers are not a total-work budget.
    pub(crate) fn signed_half_pi_minus_atan_argument(&self) -> Option<(Sign, Computable)> {
        let (orientation, argument) = self.half_pi_minus_atan_argument()?;
        (argument.exact_sign()? == orientation).then_some((orientation, argument))
    }

    /// Recover (swap, sine_sign, cosine_sign, x) for recognized k*pi/2 ± atan(x).
    /// Signs multiply the original atan(x) coordinates, after swapping them when requested.
    /// Try direct linear recognition before Laurent recovery, each with depth 64.
    /// Disable pure-pi anchor recovery on this entry point to retain Real's established
    /// recognition path; None does not deny an exact trig identity. Defined inputs and
    /// the underlying resource preconditions remain required; no approximation is used.
    pub(crate) fn quarter_turn_plus_or_minus_atan_argument(
        &self,
    ) -> Option<(bool, Sign, Sign, Computable)> {
        // Real already has canonical rational-pi trig forms. Preserve that
        // consumer's established argument recognition and representation path.
        self.pi_atan_trig_argument(false)
    }

    /// Try the direct atan linear form, then its Laurent recovery, both at depth 64.
    /// For a recovered form, quarter_turn_parts supplies the signed coordinate mapping.
    /// If requested, a zero-offset pure-pi form with no retained argument first uses the
    /// finite AtanPiAnchor table and returns an unswapped mapping. Failure of that anchor
    /// lookup returns None. A retained zero-coefficient argument does not qualify as pure pi.
    /// The fallback runs when direct form construction fails, not when later projection
    /// of an already recognized form fails. No signal poll or numerical refinement occurs.
    fn pi_atan_trig_argument(
        &self,
        recover_pi_anchor: bool,
    ) -> Option<(bool, Sign, Sign, Computable)> {
        let form = self
            .pi_atan_linear_form(64, AngleUse::Identity)
            .or_else(|| self.pi_atan_laurent_form(64))?;
        if recover_pi_anchor
            && form.constant.sign() == Sign::NoSign
            && form.atan.is_zero()
            && form.argument.is_none()
        {
            let (sine_sign, cosine_sign, argument) = AtanPiAnchor::periodic_trig_argument(form.pi)?;
            return Some((false, sine_sign, cosine_sign, argument));
        }
        form.quarter_turn_parts()
    }

    /// Recognize k*pi/4 ± atan(x) for odd integer k, returning three signs and x.
    /// The tuple contains the signs of sin(k*pi/4), cos(k*pi/4), and the atan multiplier;
    /// the first two diagonal components each have magnitude 1/sqrt(2). Consumers use
    /// these signs in exact angle-addition formulas, not as signs of the final coordinates.
    /// Require zero rational offset and atan coefficient ±1; even k belongs to the
    /// separate quarter-turn recognizer. Try direct then Laurent forms at depth 64.
    /// None covers unsupported structure or limits, not disproved identities. Defined
    /// operands, fitting offset arithmetic and nested resource assumptions still apply.
    pub(crate) fn diagonal_turn_plus_or_minus_atan_argument(
        &self,
    ) -> Option<(Sign, Sign, Sign, Computable)> {
        let form = self
            .pi_atan_linear_form(64, AngleUse::Identity)
            .or_else(|| self.pi_atan_laurent_form(64))?;
        if form.constant.sign() != Sign::NoSign
            || (!form.atan.is_one() && !form.atan.is_minus_one())
        {
            return None;
        }
        let quadrupled = &form.pi * Rational::new(4);
        let turns = quadrupled.integer_magnitude()?;
        if !turns.bit(0) {
            return None;
        }
        let sine_sign = if turns.bit(2) ^ (form.pi.sign() == Sign::Minus) {
            Sign::Minus
        } else {
            Sign::Plus
        };
        let cosine_sign = if turns.bit(1) ^ turns.bit(2) {
            Sign::Minus
        } else {
            Sign::Plus
        };
        Some((sine_sign, cosine_sign, form.atan.sign(), form.argument?))
    }

    /// Recover one atan basis after cancelling recognized pi-Laurent arithmetic.
    /// First require inverse-trig/pi family metadata. Admit rational power-zero terms,
    /// power-zero atoms readable as atan operands, and atom-free rational pi terms at
    /// power one. Radical coefficients, other powers and unmergeable atan operands decline.
    /// The supplied depth reaches the shared node-limited Laurent recognizer; it is not
    /// a total-work cap. Existing domain assumptions apply to opaque cancellations;
    /// this reader neither refines nor stores a new root sign.
    fn pi_atan_laurent_form(&self, budget: usize) -> Option<PiAtanLinearForm> {
        if !self.internal.contains_inverse_trig_or_pi() {
            return None;
        }
        // Reconstructed angular interpolation can retain rational scales such
        // as (pi-2*pi)/(2*pi). Normalize the complete angle once, only after
        // the cheap trigonometric recognizer fails. Reuse the existing bounded
        // Laurent certificate instead of searching at each scalar addition.
        let polynomial = self.pi_laurent_polynomial(budget)?;
        let mut form = PiAtanLinearForm {
            constant: Rational::zero(),
            pi: Rational::zero(),
            atan: Rational::zero(),
            argument: None,
        };
        for (power, coefficient) in polynomial.terms {
            if !coefficient.radicals.is_empty() {
                return None;
            }
            match power {
                0 => {
                    form.constant = form.constant + coefficient.rational;
                    for (atom, scale) in coefficient.atoms {
                        form = form.add(PiAtanLinearForm {
                            constant: Rational::zero(),
                            pi: Rational::zero(),
                            atan: scale,
                            argument: Some(atom.atan_argument()?),
                        })?;
                    }
                }
                1 if coefficient.atoms.is_empty() => form.pi = form.pi + coefficient.rational,
                _ => return None,
            }
        }
        Some(form)
    }

    /// Recognize a rational offset plus rational multiples of pi and one principal acos.
    /// At positive depth, try rational metadata and pi, then atan, asin, the stored
    /// negative-rational acos complement, and other acos operands before arithmetic.
    /// For atan(t), require rational or pure-quadratic t and a rational exact root
    /// s=sqrt(t²/(1+t²)); use sign(t)*(pi/2-acos(s)), taking positive orientation at zero.
    /// A recognized atan whose conversion fails declines immediately, without trying
    /// later families. For asin, use pi/2-acos(x), with the reflected formula for an
    /// exact negative rational x. The complement tag stores acos(-r)=pi-acos(r).
    ///
    /// Recurse through Add, Negate, Offset and exact-rational products. Sign
    /// queries also admit guarded three-term sums and may omit a common
    /// positive power of two. Form addition
    /// may use the nonnegative rational unit-circle complement relation. Principal
    /// real domains must already be admitted. Depth bounds do not meter aggregate or
    /// nested work, rational size or allocations, and no signal poll occurs here.
    fn pi_acos_linear_form(&self, budget: usize, purpose: AngleUse) -> Option<PiAcosLinearForm> {
        AngleWalk::new(purpose).read(
            self,
            budget,
            Self::pi_acos_linear_leaf,
            PiAcosLinearForm::add,
            PiAcosLinearForm::scaled,
        )
    }

    /// Admit an exact rational, π or one retained acos operand or a principal-angle conversion.
    /// Unsupported leaves decline without numerical refinement.
    fn pi_acos_linear_leaf(&self) -> Option<PiAcosLinearForm> {
        if let Some(rational) = self.exact_rational() {
            return Some(PiAcosLinearForm {
                constant: rational,
                pi: Rational::zero(),
                acos: Rational::zero(),
                argument: None,
            });
        }
        if self.shared_constant_kind() == Some(SharedConstant::Pi) {
            return Some(PiAcosLinearForm {
                constant: Rational::zero(),
                pi: Rational::one(),
                acos: Rational::zero(),
                argument: None,
            });
        }
        if let Some(argument) = self.atan_argument() {
            // atan(t) has the sign of t and lies strictly between -pi/2 and
            // pi/2. Its sine has squared magnitude t^2/(1+t^2). Admit this
            // cross-family form only when that positive root is exactly
            // rational, including pure quadratic tangents. No root is fitted.
            let (sign, square) = if let Some(value) = argument.exact_rational() {
                (value.sign(), &value * &value)
            } else {
                let (scale, radicand) = argument.exact_pure_quadratic_surd()?;
                (scale.sign(), &scale * &scale * radicand)
            };
            let denominator = Rational::one() + &square;
            let sine = (square / denominator).perfect_nth_root(2)?;
            let orientation = if sign == Sign::Minus {
                Rational::new(-1)
            } else {
                Rational::one()
            };
            return Some(PiAcosLinearForm {
                constant: Rational::zero(),
                pi: orientation.clone() * Rational::fraction(1, 2).expect("two is nonzero"),
                acos: -orientation,
                argument: Some(Self::rational(sine)),
            });
        }
        if let Some(argument) = self.asin_argument() {
            if let Some(rational) = argument.exact_rational()
                && rational.sign() == Sign::Minus
            {
                return Some(PiAcosLinearForm {
                    constant: Rational::zero(),
                    pi: Rational::fraction(-1, 2).expect("two is nonzero"),
                    acos: Rational::one(),
                    argument: Some(Self::rational(-rational)),
                });
            }
            return Some(PiAcosLinearForm {
                constant: Rational::zero(),
                pi: Rational::fraction(1, 2).expect("two is nonzero"),
                acos: Rational::new(-1),
                argument: Some(argument),
            });
        }
        if let Approximation::AcosNegativeRational(magnitude) = &self.internal.approximation {
            return Some(PiAcosLinearForm {
                constant: Rational::zero(),
                pi: Rational::one(),
                acos: Rational::new(-1),
                argument: Some(Self::rational(magnitude.clone())),
            });
        }
        if let Some(argument) = self.acos_argument() {
            return Some(PiAcosLinearForm {
                constant: Rational::zero(),
                pi: Rational::zero(),
                acos: Rational::one(),
                argument: Some(argument),
            });
        }
        None
    }

    /// Project recognized Laurent arithmetic back into one principal-acos linear basis.
    /// Require positive depth and inverse-trig/pi metadata, then admit rational power-zero
    /// terms, inverse-angle atoms convertible at depth minus one, and atom-free rational
    /// power-one terms. Decline radicals, other powers or incompatible arguments.
    /// Atom conversion has its own recursive work within that depth; the outer Laurent
    /// node counter is not a total budget. Domain validity remains a caller prerequisite.
    fn pi_acos_laurent_form(&self, budget: usize) -> Option<PiAcosLinearForm> {
        if budget == 0 || !self.internal.contains_inverse_trig_or_pi() {
            return None;
        }
        // Replay may retain an angle inside cancelling pi factors. Project
        // once through the existing bounded Laurent authority, then interpret
        // only rational scales, pi, and admitted inverse-angle atoms.
        let polynomial = self.pi_laurent_polynomial(budget)?;
        let mut form = PiAcosLinearForm {
            constant: Rational::zero(),
            pi: Rational::zero(),
            acos: Rational::zero(),
            argument: None,
        };
        for (power, coefficient) in polynomial.terms {
            if !coefficient.radicals.is_empty() {
                return None;
            }
            match power {
                0 => {
                    form.constant = form.constant + coefficient.rational;
                    for (atom, scale) in coefficient.atoms {
                        form = form.add(
                            atom.pi_acos_linear_form(budget - 1, AngleUse::Identity)?
                                .scaled(scale),
                        )?;
                    }
                }
                1 if coefficient.atoms.is_empty() => form.pi = form.pi + coefficient.rational,
                _ => return None,
            }
        }
        Some(form)
    }

    /// Collect rational offset/pi terms and a linear list of retained principal-atan operands.
    /// Follow the direct linear reader's rational/pi/atan precedence and supported
    /// Add, Negate, Offset, rational products and guarded three-term sums. Preserve distinct arguments
    /// for later sign deductions up to a common positive power of two.
    /// Addition merges structural matches.
    /// Depth zero or an unsupported branch declines. Depth does not cap list size,
    /// aggregate traversal or coefficient work, and this reader does not poll cancellation.
    fn pi_atan_terms_form(&self, budget: usize) -> Option<PiAtanTermsForm> {
        AngleWalk::new(AngleUse::Sign).read(
            self,
            budget,
            Self::pi_atan_terms_leaf,
            |a: PiAtanTermsForm, b| Some(a.add(b)),
            PiAtanTermsForm::scaled,
        )
    }

    /// Admit an exact rational, π or one entry in the ordered atan list.
    /// Unsupported leaves decline without numerical refinement.
    fn pi_atan_terms_leaf(&self) -> Option<PiAtanTermsForm> {
        if let Some(rational) = self.exact_rational() {
            return Some(PiAtanTermsForm {
                constant: rational,
                pi: Rational::zero(),
                terms: Vec::new(),
            });
        }
        if self.shared_constant_kind() == Some(SharedConstant::Pi) {
            return Some(PiAtanTermsForm {
                constant: Rational::zero(),
                pi: Rational::one(),
                terms: Vec::new(),
            });
        }
        if let Some(argument) = self.atan_argument() {
            return Some(PiAtanTermsForm {
                constant: Rational::zero(),
                pi: Rational::zero(),
                terms: vec![(argument, Rational::one())],
            });
        }
        None
    }

    /// Recognize orientation*(acos(x)-pi/2), with orientation exactly ±1, at depth 32.
    /// Require a zero rational offset and matching opposite pi/acos coefficients.
    /// Return the coefficient orientation and operand; orientation is not the sign of
    /// the resulting angle, and no sign restriction on x is imposed. The principal
    /// acos domain must already be valid. This entry point uses no Laurent fallback.
    pub(crate) fn signed_acos_minus_half_pi_argument(&self) -> Option<(Sign, Computable)> {
        let form = self.pi_acos_linear_form(32, AngleUse::Identity)?;
        if form.constant.sign() != Sign::NoSign {
            return None;
        }
        let half = Rational::fraction(1, 2).expect("two is nonzero");
        let orientation = if form.acos.is_one() && form.pi == -half.clone() {
            Sign::Plus
        } else if form.acos.is_minus_one() && form.pi == half {
            Sign::Minus
        } else {
            return None;
        };
        Some((orientation, form.argument?))
    }

    /// Return the rational remainder when two admitted inverse-angle linear forms cancel.
    /// Require inverse-trig/pi metadata on at least one operand, then try paired direct
    /// atan forms before paired acos forms, each at depth 32. Success requires both pi
    /// and inverse-angle coefficients to vanish after merging; no Laurent recovery or
    /// numerical refinement is attempted. None is recognition failure, not inequality;
    /// this helper does not independently validate domains or publish a root sign.
    fn collapsed_inverse_trig_linear_sum(&self, other: &Computable) -> Option<Rational> {
        if !self.internal.contains_inverse_trig_or_pi()
            && !other.internal.contains_inverse_trig_or_pi()
        {
            return None;
        }
        if let (Some(left), Some(right)) = (
            self.pi_atan_linear_form(32, AngleUse::Identity),
            other.pi_atan_linear_form(32, AngleUse::Identity),
        ) && let Some(form) = left.add(right)
            && form.pi.sign() == Sign::NoSign
            && form.atan.sign() == Sign::NoSign
        {
            return Some(form.constant);
        }
        if let (Some(left), Some(right)) = (
            self.pi_acos_linear_form(32, AngleUse::Identity),
            other.pi_acos_linear_form(32, AngleUse::Identity),
        ) && let Some(form) = left.add(right)
            && form.pi.sign() == Sign::NoSign
            && form.acos.sign() == Sign::NoSign
        {
            return Some(form.constant);
        }
        None
    }

    /// Prove selected signs using principal inverse-angle ranges and retained argument signs.
    /// Direct readers can factor out a common binary scale at shifts of
    /// magnitude 256 or more. The sign is homogeneous in all coefficients,
    /// including the constant. Never use periodic reduction for ordering.
    /// Deferred shifts at least 256 bits apart under the dot guard decline.
    /// For zero-offset forms, try the atan-term list, a single atan basis,
    /// an unwrapped rational rotation, then direct or Laurent acos bases at
    /// depth 32. Atan cases include exact cancellation,
    /// monotonicity for opposite equal coefficients, aligned signs, and pi dominance.
    /// For one opposing atan and π term, compare the argument against a
    /// recognized principal tangent when the difference projects to a
    /// rational plus at most one radical. The atan multiplier orients the sign.
    /// For rational arguments, [rotation](AtanRotation::linear_sign) also
    /// recognizes weighted sums, including equality across distinct operands.
    /// For a nonzero pi coefficient,
    /// 2*abs(pi_coefficient)>=sum(abs(atan_coefficients)) gives a strict sign because
    /// abs(atan(x))<pi/2 for every finite x. Acos cases use its nonnegative principal
    /// range and both endpoints. For opposing coefficients write the angle
    /// as b(acos(x) − qπ). Above q=1 the difference is negative. At q=1/2
    /// use the opposite sign of x. For q in {1/6, 1/4, 1/3, 2/3, 3/4,
    /// 5/6, 1}, require the bounded quadratic projection to sign
    /// cos(qπ) − x. Every comparison includes the sign of b.
    ///
    /// Return a proved Sign or None, which means this search did not decide. Some
    /// required missing argument signs end the search early; do not infer that every
    /// later rule ran. Defined real operands are assumed: the endpoint check alone
    /// is not validation of the full acos domain. Nested exact-sign/arithmetic helpers
    /// may reuse or retain facts, but this method does not publish the queried sign
    /// itself, numerically refine, or impose a total-work/cancellation contract.
    pub(crate) fn inverse_trig_linear_sign(&self) -> Option<Sign> {
        let product_sign = |left: Sign, right: Sign| match (left, right) {
            (Sign::NoSign, _) | (_, Sign::NoSign) => Sign::NoSign,
            (Sign::Plus, Sign::Plus) | (Sign::Minus, Sign::Minus) => Sign::Plus,
            _ => Sign::Minus,
        };
        let atan_term_sign = |argument: &Computable, coefficient: &Rational| {
            argument
                .exact_sign()
                .map(|argument_sign| product_sign(coefficient.sign(), argument_sign))
        };
        let magnitude = |value: &Rational| {
            if value.sign() == Sign::Minus {
                -value.clone()
            } else {
                value.clone()
            }
        };

        let terms = self
            .pi_atan_terms_form(32)
            .filter(|form| form.constant.is_zero());
        if let Some(form) = &terms {
            if form.pi.sign() == Sign::NoSign && form.terms.is_empty() {
                return Some(Sign::NoSign);
            }
            if form.pi.sign() == Sign::NoSign && form.terms.len() == 1 {
                return Some(product_sign(
                    form.terms[0].1.sign(),
                    form.terms[0].0.exact_sign()?,
                ));
            }
            if form.pi.sign() == Sign::NoSign
                && form.terms.len() == 2
                && form.terms[0].1 == -form.terms[1].1.clone()
            {
                let argument_order = form.terms[0]
                    .0
                    .clone()
                    .add(form.terms[1].0.clone().negate())
                    .exact_sign()?;
                return Some(product_sign(form.terms[0].1.sign(), argument_order));
            }
            let pi_sign = form.pi.sign();
            if pi_sign != Sign::NoSign {
                let terms_follow_pi =
                    form.terms
                        .iter()
                        .try_fold(true, |all_follow, (argument, coefficient)| {
                            if !all_follow {
                                return Some(false);
                            }
                            atan_term_sign(argument, coefficient)
                                .map(|term_sign| term_sign == Sign::NoSign || term_sign == pi_sign)
                        });
                if terms_follow_pi == Some(true) {
                    return Some(pi_sign);
                }
            }
            let atan_bound = form
                .terms
                .iter()
                .fold(Rational::zero(), |sum, (_, coefficient)| {
                    sum + magnitude(coefficient)
                });
            if pi_sign != Sign::NoSign && magnitude(&form.pi) * Rational::new(2) >= atan_bound {
                return Some(pi_sign);
            }
        }

        if let Some(form) = self.pi_atan_linear_form(32, AngleUse::Sign)
            && form.constant.sign() == Sign::NoSign
        {
            if form.pi.sign() == Sign::NoSign {
                return Some(product_sign(form.atan.sign(), form.argument?.exact_sign()?));
            }
            if form.atan.sign() == Sign::NoSign {
                return Some(form.pi.sign());
            }
            let atan_sign = form
                .argument
                .as_ref()
                .and_then(|argument| atan_term_sign(argument, &form.atan));
            if atan_sign == Some(Sign::NoSign) || atan_sign == Some(form.pi.sign()) {
                return Some(form.pi.sign());
            }
            if magnitude(&form.pi) * Rational::new(2) >= magnitude(&form.atan) {
                return Some(form.pi.sign());
            }
            // For q = -pi_coefficient / atan_coefficient in (-1/2, 1/2),
            // strict monotonicity gives sign(atan(x) - qπ) = sign(x - tan(qπ)).
            // Use the bounded surd projection directly, without recursively
            // asking the full sign cascade about a synthetic difference.
            if let Some(argument) = form.argument
                && let Ok(q) = form.pi.neg().checked_div(&form.atan)
                && let Some(tangent) = AtanPiAnchor::principal_tangent(q)
                && let Some(side) = argument.add(tangent.negate()).exact_quadratic_surd_sign()
            {
                crate::trace_dispatch!("computable", "inverse_trig_linear_sign", "atan-tangent");
                return Some(product_sign(form.atan.sign(), side));
            }
        }

        if let Some(sign) = terms.and_then(AtanRotation::linear_sign) {
            crate::trace_dispatch!("computable", "inverse_trig_linear_sign", "atan-rotation");
            return Some(sign);
        }

        if let Some(form) = self
            .pi_acos_linear_form(32, AngleUse::Sign)
            .or_else(|| self.pi_acos_laurent_form(32))
            && form.constant.sign() == Sign::NoSign
        {
            if form.acos.is_zero() {
                return Some(form.pi.sign());
            }
            if form.pi.is_zero() {
                let endpoint_distance = Self::one().add(form.argument?.negate()).exact_sign()?;
                return match endpoint_distance {
                    Sign::Plus => Some(form.acos.sign()),
                    Sign::NoSign => Some(Sign::NoSign),
                    Sign::Minus => None,
                };
            }
            if form.pi.sign() == form.acos.sign() {
                return Some(form.pi.sign());
            }
            // Opposite coefficients give q > 0. On [0, π], cosine
            // reverses order, including equality at the closed endpoints.
            // Beyond π the π term strictly dominates without any reduction.
            let q = (-form.pi).checked_div(&form.acos).ok()?;
            let argument = form.argument?;
            let side = if q > Rational::one() {
                Sign::Minus
            } else if q == *HALF_RATIONAL {
                -argument.exact_sign()?
            } else {
                let cosine = if q.is_one() {
                    Self::one().negate()
                } else if q > *HALF_RATIONAL {
                    AtanPiAnchor::from_positive_turn(&(Rational::one() - q))?
                        .cosine()
                        .negate()
                } else {
                    AtanPiAnchor::from_positive_turn(&q)?.cosine()
                };
                cosine.add(argument.negate()).exact_quadratic_surd_sign()?
            };
            crate::trace_dispatch!("computable", "inverse_trig_linear_sign", "acos-order");
            return Some(product_sign(form.acos.sign(), side));
        }
        None
    }

    /// Recover an exact rational r for a recognized value r*pi.
    /// Try retained linear pi structure at depth 32 before depth-48 Laurent projection.
    /// Zero is admitted by the Laurent path even when the direct reader has no pi leaf.
    /// None does not prove a non-pi value; defined source operands, admissible shifts
    /// and the underlying resource restrictions remain required. No refinement occurs.
    pub(crate) fn pi_rational_multiple(&self) -> Option<Rational> {
        self.retained_pi_rational_multiple(32)
            .or_else(|| self.pi_laurent_rational_multiple())
    }

    /// Project a depth-48 Laurent form only if empty or a purely rational coefficient at power one.
    /// Return zero for an empty form and the pi coefficient otherwise. Surviving atoms,
    /// radicals or any other powers decline; no new root sign is stored here. Opaque
    /// cancellation still assumes defined operands and the recognizer's resource contract.
    fn pi_laurent_rational_multiple(&self) -> Option<Rational> {
        let polynomial = self.pi_laurent_polynomial(48)?;
        match polynomial.terms.as_slice() {
            [] => Some(Rational::zero()),
            [(1, coefficient)]
                if coefficient.radicals.is_empty() && coefficient.atoms.is_empty() =>
            {
                Some(coefficient.rational.clone())
            }
            _ => None,
        }
    }

    /// Read direct pi through rational products, negation, binary scaling and addition.
    /// Require positive remaining depth at every visited node; try the left rational
    /// factor before the right. Pure rational leaves, including zero, decline this
    /// route. The returned coefficient is exact for admitted operands and shifts.
    /// Large traversals reuse shared forms at equal depth. Depth alone does
    /// not bound total work or coefficient size. No signal poll occurs.
    fn retained_pi_rational_multiple(&self, budget: usize) -> Option<Rational> {
        AngleWalk::new(AngleUse::Identity).read(
            self,
            budget,
            |v| (v.shared_constant_kind() == Some(SharedConstant::Pi)).then(Rational::one),
            |a, b| Some(a + b),
            |a, q| a * q,
        )
    }

    /// Recover (r, scale) from a stored scale*sin(pi*r) with 0<r<1/2.
    /// The base must be PrescaledSin with a recognized rational-pi argument; only
    /// negation, binary scaling and exact-rational products are peeled. Neither the
    /// name nor this reader normalizes arbitrary periodic angles or cosine tags.
    /// The strict interval establishes 0<sin(pi*r)<1 for subsequent sign bounds.
    /// Wrapper recursion has no explicit depth/work limit or cancellation poll; nested
    /// pi recognition and power-of-two allocation retain their own restrictions.
    fn canonical_sin_pi_term(&self) -> Option<(Rational, Rational)> {
        match &self.internal.approximation {
            Approximation::PrescaledSin(argument) => {
                let argument = argument.pi_rational_multiple()?;
                (argument.sign() == Sign::Plus
                    && argument < Rational::fraction(1, 2).expect("two is nonzero"))
                .then(|| (argument, Rational::one()))
            }
            Approximation::Negate(child) => {
                let (argument, scale) = child.canonical_sin_pi_term()?;
                Some((argument, scale.neg()))
            }
            Approximation::Offset(child, shift) => {
                let (argument, scale) = child.canonical_sin_pi_term()?;
                Some((argument, scale * Self::power_of_two_rational(*shift)?))
            }
            Approximation::Multiply(left, right) => {
                if let Some(scale) = left.exact_rational() {
                    let (argument, inner_scale) = right.canonical_sin_pi_term()?;
                    return Some((argument, scale * inner_scale));
                }
                if let Some(scale) = right.exact_rational() {
                    let (argument, inner_scale) = left.canonical_sin_pi_term()?;
                    return Some((argument, scale * inner_scale));
                }
                None
            }
            _ => None,
        }
    }

    /// Use the strict range 0<sin(pi*r)<1 to sign rational+scale*sin(pi*r).
    /// Recognize the canonical sine term, then compare its rational interval endpoints
    /// rational and rational+scale. A nonzero scale can give a strict sign even when
    /// one endpoint is zero, because the sine range is open; zero scale returns the
    /// rational sign. Opposite endpoint signs decline. This is a sufficient bound,
    /// not an exact sine evaluation, and it neither validates arbitrary domains nor
    /// publishes a sign itself; the addition constructor may retain the returned proof.
    fn sin_pi_rational_sum_sign(&self, rational: &Rational) -> Option<Sign> {
        let (_, scale) = self.canonical_sin_pi_term()?;
        let endpoint = rational + &scale;
        match scale.sign() {
            Sign::Plus if rational.sign() != Sign::Minus => Some(Sign::Plus),
            Sign::Plus if endpoint.sign() != Sign::Plus => Some(Sign::Minus),
            Sign::Minus if rational.sign() != Sign::Plus => Some(Sign::Minus),
            Sign::Minus if endpoint.sign() != Sign::Minus => Some(Sign::Plus),
            Sign::NoSign => Some(rational.sign()),
            Sign::Plus | Sign::Minus => None,
        }
    }

    /// Construct the additive inverse of a defined real, simplifying exact leaves and signs.
    /// Fold rational values, remove a direct double negation, and absorb a negative
    /// rational factor before allocating Negate. A generic node flips a valid cached
    /// sign, starts with invalid magnitude evidence and has no outer abort signal.
    /// Returning or rebuilding a child can preserve different controls; there is no
    /// general signal-inheritance promise or independent work/cancellation limit.
    pub fn negate(self) -> Computable {
        if let Some(rational) = self.exact_rational() {
            // Keep exact leaves exact; a Negate node would hide cheap rational
            // sign/MSD facts.
            return Self::rational(rational.neg());
        }
        if let Approximation::Negate(child) = &self.internal.approximation {
            // Double negation cancels at construction time so exact sign walks
            // and approximation stacks stay shallow.
            return child.clone();
        }
        if let Approximation::Multiply(left, right) = &self.internal.approximation {
            if let Some(scale) = left.exact_rational()
                && scale.sign() == Sign::Minus
            {
                crate::trace_dispatch!("computable", "negate", "exact-scale-fold");
                return right.clone().multiply_rational(scale.neg());
            }
            if let Some(scale) = right.exact_rational()
                && scale.sign() == Sign::Minus
            {
                crate::trace_dispatch!("computable", "negate", "exact-scale-fold");
                return left.clone().multiply_rational(scale.neg());
            }
        }
        let exact_sign = match self.internal.facts.exact_sign() {
            // Preserve known exact signs for the cheap sign-first path in
            // predicates; this avoids a recursive sign walk on first query.
            ExactSignCache::Valid(sign) => ExactSignCache::Valid(negate_sign(sign)),
            _ => ExactSignCache::Invalid,
        };
        Self {
            internal: Arc::new(Node::new(
                Approximation::Negate(self),
                BoundCache::Invalid,
                exact_sign,
            )),
            signal: None,
        }
    }

    /// Construct a reciprocal after proving this defined operand is nonzero.
    ///
    /// Consult retained sign and magnitude evidence first. When it leaves zero
    /// undecided, [`Self::sign_until`] can refine to the requested outer binary
    /// precision floor. A proved zero returns [`crate::Problem::DivideByZero`].
    /// Missing nonzero evidence returns [`crate::Problem::UnknownZero`] and
    /// permits a later attempt with a finer floor.
    ///
    /// An asserted root abort flag observed during admission returns
    /// [`crate::Problem::Cancelled`]. Keep that flag asserted until the request
    /// finishes, and keep child evaluations valid for the request. Success
    /// preserves an attached root flag on the result. Input subexpressions must
    /// already satisfy their own domains. The floor bounds outer sign refinement
    /// and leaves total work, allocation and child precision unbounded.
    ///
    /// ```
    /// use hyperreal::{Computable, Problem};
    /// assert!(matches!(Computable::zero().inverse_until(-64), Err(Problem::DivideByZero)));
    /// let inverse = Computable::one().inverse_until(-64)?;
    /// assert_eq!(inverse.approx(-4), 16.into());
    /// # Ok::<(), Problem>(())
    /// ```
    pub fn inverse_until(self, min_precision: Precision) -> Result<Self, crate::Problem> {
        if should_stop(&self.signal) {
            return Err(crate::Problem::Cancelled);
        }
        let nonzero = match self.zero_status() {
            ZeroKnowledge::Zero => Some(false),
            ZeroKnowledge::NonZero => Some(true),
            ZeroKnowledge::Unknown => self.sign_until(min_precision).map(|s| s != RealSign::Zero),
        };
        if should_stop(&self.signal) {
            return Err(crate::Problem::Cancelled);
        }
        match nonzero {
            Some(false) => Err(crate::Problem::DivideByZero),
            None => Err(crate::Problem::UnknownZero),
            Some(true) => {
                let signal = self.signal.clone();
                let mut result = self.inverse();
                if should_stop(&signal) {
                    return Err(crate::Problem::Cancelled);
                }
                if let Some(signal) = signal {
                    result.abort(signal);
                }
                Ok(result)
            }
        }
    }

    /// Construct a reciprocal, requiring an already-defined nonzero operand.
    /// Reuse the shared pi/inverse-pi constants and exact rational inverses. Peel
    /// negation, binary scales, rational factors, double inverses and squares only
    /// with the implemented nonzero-sign guards; exponent negation must fit before
    /// moving an offset. Otherwise retain an Inverse node with any valid nonzero sign,
    /// invalid magnitude evidence and no outer abort signal.
    ///
    /// A zero input can retain an invalid Inverse(0) expression. Its reciprocal
    /// bound supplies no sign or zero certificate. Sampling a proved zero divisor panics. Use [`Self::inverse_until`] for checked admission and
    /// a typed division-by-zero error. Unresolved sign alone cannot establish a domain error.
    /// Nested recognition/evaluation has no new total-work or allocation budget.
    pub fn inverse(self) -> Computable {
        if self.shared_constant_kind() == Some(SharedConstant::Pi) {
            crate::trace_dispatch!("computable", "inverse", "shared-pi");
            return Self::pi_inverse_constant();
        }
        if self.shared_constant_kind() == Some(SharedConstant::InvPi) {
            crate::trace_dispatch!("computable", "inverse", "shared-inv-pi");
            return Self::pi();
        }
        if let Some(rational) = self.exact_rational()
            && let Ok(inverse) = rational.inverse()
        {
            // Exact rational reciprocals stay exact; this is common in BLAS
            // division by scalar constants.
            return Self::rational(inverse);
        }
        if let Approximation::Negate(child) = &self.internal.approximation
            && child.exact_sign().is_some_and(|sign| sign != Sign::NoSign)
        {
            // 1/(-x) = -(1/x). The nonzero sign guard avoids manufacturing a
            // reciprocal of a value that may be zero.
            return child.clone().inverse().negate();
        }
        if let Approximation::Offset(child, n) = &self.internal.approximation
            && let Some(inverse_offset) = n.checked_neg()
            && child.exact_sign().is_some_and(|sign| sign != Sign::NoSign)
        {
            // 1/(x*2^n) = (1/x)*2^-n, preserving the cheap binary scale.
            // Keep the inverse node below when the new exponent does not fit.
            return child.clone().inverse().shift_left(inverse_offset);
        }
        if let Approximation::Multiply(left, right) = &self.internal.approximation {
            if let Some(scale) = left.exact_rational()
                && let Ok(inverse_scale) = scale.inverse()
                && right.exact_sign().is_some_and(|sign| sign != Sign::NoSign)
            {
                // 1/(q*x) = (1/q)/x. Peeling the exact scale lets chains like
                // negate(inverse(x * -7/8)) collapse every other step instead
                // of building deep multiply/inverse/negate stacks.
                return right.clone().inverse().multiply_rational(inverse_scale);
            }
            if let Some(scale) = right.exact_rational()
                && let Ok(inverse_scale) = scale.inverse()
                && left.exact_sign().is_some_and(|sign| sign != Sign::NoSign)
            {
                return left.clone().inverse().multiply_rational(inverse_scale);
            }
        }
        if let Approximation::Inverse(child) = &self.internal.approximation
            && child.exact_sign().is_some_and(|sign| sign != Sign::NoSign)
        {
            // Inverse of inverse collapses only when the inner value is
            // structurally nonzero.
            return child.clone();
        }
        if let Approximation::Square(child) = &self.internal.approximation
            && child.exact_sign().is_some_and(|sign| sign != Sign::NoSign)
        {
            crate::trace_dispatch!("computable", "inverse", "square-of-inverse");
            return child.clone().inverse().square();
        }
        let exact_sign = match self.internal.facts.exact_sign() {
            // Reciprocal preserves sign for structurally nonzero values and lets
            // sign queries remain structural through inverse chains.
            ExactSignCache::Valid(sign) if sign != Sign::NoSign => ExactSignCache::Valid(sign),
            _ => ExactSignCache::Invalid,
        };
        Self {
            internal: Arc::new(Node::new(
                Approximation::Inverse(self),
                BoundCache::Invalid,
                exact_sign,
            )),
            signal: None,
        }
    }

    /// Represent self*2^n exactly for a signed binary exponent, without materializing 2^n.
    /// Zero shift returns the original handle. Move scaling inside negation and combine
    /// nested offsets only when their exponent sum fits i32; otherwise retain both.
    /// A new Offset copies an already-valid sign, invalidates magnitude evidence and
    /// starts without an outer signal. Even scaled rational leaves may remain offsets.
    /// Construction preserving extreme exponents does not make every later precision
    /// translation safe: evaluation arithmetic and allocations retain their own limits.
    pub(crate) fn shift_left(self, n: i32) -> Self {
        if n == 0 {
            return self;
        }
        if let Approximation::Negate(child) = &self.internal.approximation {
            // Keep the sign outside an exact binary scale so independently
            // expanded products retain the common unsigned expression.
            return child.clone().shift_left(n).negate();
        }
        if let Approximation::Offset(child, inner) = &self.internal.approximation
            && let Some(combined) = inner.checked_add(n)
        {
            // Combine nested binary offsets rather than growing a chain of
            // wrappers, but retain both when their exact sum does not fit.
            return child.clone().shift_left(combined);
        }
        // Exact sign is unchanged by binary scaling when the inner sign is
        // already proven; this makes compare/sign predicates avoid descending
        // into a one-step structural walk on hot paths.
        let exact_sign = match self.internal.facts.exact_sign() {
            ExactSignCache::Valid(sign) => ExactSignCache::Valid(sign),
            _ => ExactSignCache::Invalid,
        };
        Self {
            internal: Arc::new(Node::new(
                Approximation::Offset(self, n),
                BoundCache::Invalid,
                exact_sign,
            )),
            signal: None,
        }
    }

    /// Scale by 2^-n without allocating the power. At i32::MIN the
    /// opposite exponent needs two offsets. Keep the exact sum and
    /// let shift_left combine it with existing scales where possible.
    fn shift_right(self, n: i32) -> Self {
        match n.checked_neg() {
            Some(shift) => self.shift_left(shift),
            None => self.shift_left(i32::MAX).shift_left(1),
        }
    }

    /// Construct self² for a defined real, retaining useful exact structure.
    /// Fold rational values and negations; collapse sqrt(x)² only with nonnegative
    /// radicand evidence. Move binary scales outside only when doubling their exponent
    /// fits, and square rational factors separately. Otherwise allocate Square, mapping
    /// valid zero/nonzero signs to zero/positive and leaving magnitude evidence invalid.
    /// A generic wrapper has no outer signal; child-return paths follow the child's
    /// controls. These are sufficient rewrites, not domain validation or a total-work bound.
    pub fn square(self) -> Self {
        if let Some(rational) = self.exact_rational() {
            // Exact rationals can square without approximation or expression growth.
            return Self::rational(rational.clone() * rational);
        }
        if let Approximation::Negate(child) = &self.internal.approximation {
            // (-x)^2 is x^2; dropping the negate avoids an extra node in repeated products.
            return child.clone().square();
        }
        if let Approximation::Sqrt(child) = &self.internal.approximation {
            match child.exact_sign() {
                // sqrt(x)^2 can collapse only when x is structurally known nonnegative.
                Some(Sign::Plus) | Some(Sign::NoSign) => return child.clone(),
                _ => {}
            }
        }
        if let Approximation::Offset(child, n) = &self.internal.approximation
            && let Some(squared_offset) = n.checked_mul(2)
        {
            // (x * 2^n)^2 is x^2 * 2^(2n); keeping powers of two as offsets is much
            // cheaper than multiplying by an exact rational scale. Retain the
            // square node below when the doubled exponent does not fit.
            return child.clone().square().shift_left(squared_offset);
        }
        if let Approximation::Multiply(left, right) = &self.internal.approximation {
            if let Some(scale) = left.exact_rational() {
                // Peel exact scales out of products before squaring symbolic factors.
                return right
                    .clone()
                    .square()
                    .multiply(Self::rational(scale.clone() * scale));
            }
            if let Some(scale) = right.exact_rational() {
                return left
                    .clone()
                    .square()
                    .multiply(Self::rational(scale.clone() * scale));
            }
        }
        let exact_sign = match self.internal.facts.exact_sign() {
            // Squared values are nonnegative when defined; structural zero is
            // preserved as exact zero.
            ExactSignCache::Valid(Sign::NoSign) => ExactSignCache::Valid(Sign::NoSign),
            ExactSignCache::Valid(Sign::Plus) | ExactSignCache::Valid(Sign::Minus) => {
                ExactSignCache::Valid(Sign::Plus)
            }
            _ => ExactSignCache::Invalid,
        };
        Self {
            internal: Arc::new(Node::new(
                Approximation::Square(self),
                BoundCache::Invalid,
                exact_sign,
            )),
            signal: None,
        }
    }

    /// Multiply defined real operands using the established structural rewrite order.
    /// Try shared reciprocals, square quotients and Jacobi products before sign peeling
    /// and selected pi/inverse-pi cancellations. Then handle zero and ±1, derive sign
    /// facts, recognize binary scales, fold rational products and combine adjacent
    /// rational factors. Binary-scale handling precedes general rational folding, so
    /// an exact rational product can remain an Offset instead of a rational leaf.
    ///
    /// Zero annihilation can discard the other graph without validating its domain.
    /// A generic Multiply stores a sign only from available exact evidence, invalid
    /// magnitude evidence and no outer abort signal. Identity returns preserve the
    /// chosen operand's controls; other rewrites need not transport both input signals.
    /// There is no aggregate construction-work, coefficient-size or cancellation limit.
    pub fn multiply(self, other: Computable) -> Computable {
        if let Some(result) = self.shared_reciprocal_product(&other) {
            crate::trace_dispatch!("computable", "multiply", "shared-reciprocal-product");
            return result;
        }
        if let Some(result) = self.shared_square_quotient(&other) {
            crate::trace_dispatch!("computable", "multiply", "shared-square-quotient");
            return result;
        }
        if self.jacobi_square_product(&other) {
            return self.square();
        }
        if let Approximation::Negate(child) = &self.internal.approximation {
            return child.clone().multiply(other).negate();
        }
        if let Approximation::Negate(child) = &other.internal.approximation {
            return self.multiply(child.clone()).negate();
        }
        match self.shared_constant_kind() {
            Some(SharedConstant::Pi) => {
                if let Approximation::Add(left, right) = &other.internal.approximation {
                    if let Some(remainder) =
                        left.without_scaled_shared_factor(SharedConstant::InvPi)
                    {
                        return remainder.add(self.multiply(right.clone()));
                    }
                    if let Some(remainder) =
                        right.without_scaled_shared_factor(SharedConstant::InvPi)
                    {
                        return self.multiply(left.clone()).add(remainder);
                    }
                }
                if let Some(remainder) = other.without_scaled_shared_factor(SharedConstant::InvPi) {
                    return remainder;
                }
            }
            Some(SharedConstant::InvPi) => {
                if let Some(remainder) = other.without_scaled_shared_factor(SharedConstant::Pi) {
                    return remainder;
                }
            }
            _ => {}
        }
        match other.shared_constant_kind() {
            Some(SharedConstant::Pi) => {
                if let Approximation::Add(left, right) = &self.internal.approximation {
                    if let Some(remainder) =
                        left.without_scaled_shared_factor(SharedConstant::InvPi)
                    {
                        return remainder.add(other.multiply(right.clone()));
                    }
                    if let Some(remainder) =
                        right.without_scaled_shared_factor(SharedConstant::InvPi)
                    {
                        return other.multiply(left.clone()).add(remainder);
                    }
                }
                if let Some(remainder) = self.without_scaled_shared_factor(SharedConstant::InvPi) {
                    return remainder;
                }
            }
            Some(SharedConstant::InvPi) => {
                if let Some(remainder) = self.without_scaled_shared_factor(SharedConstant::Pi) {
                    return remainder;
                }
            }
            _ => {}
        }
        let left_exact = self.exact_rational();
        let right_exact = other.exact_rational();

        if matches!(left_exact.as_ref(), Some(r) if r.sign() == Sign::NoSign)
            || matches!(right_exact.as_ref(), Some(r) if r.sign() == Sign::NoSign)
        {
            // Zero annihilates without preserving the other expression tree.
            return Self::zero();
        }
        if matches!(left_exact.as_ref(), Some(r) if r.is_one()) {
            // Multiplication by +/-1 stays as identity/negate so downstream exact-sign
            // queries still see the original structure.
            return other;
        }
        if matches!(right_exact.as_ref(), Some(r) if r.is_one()) {
            return self;
        }
        if matches!(left_exact.as_ref(), Some(r) if r.is_minus_one()) {
            return other.negate();
        }
        if matches!(right_exact.as_ref(), Some(r) if r.is_minus_one()) {
            return self.negate();
        }
        let exact_sign = {
            let left_sign = left_exact.as_ref().map(Rational::sign).or_else(|| {
                match self.internal.facts.exact_sign() {
                    ExactSignCache::Valid(sign) => Some(sign),
                    _ => None,
                }
            });
            let right_sign = right_exact.as_ref().map(Rational::sign).or_else(|| {
                match other.internal.facts.exact_sign() {
                    ExactSignCache::Valid(sign) => Some(sign),
                    _ => None,
                }
            });
            match (left_sign, right_sign) {
                (Some(Sign::NoSign), Some(_)) | (Some(_), Some(Sign::NoSign)) => {
                    ExactSignCache::Valid(Sign::NoSign)
                }
                (Some(left), Some(right)) => ExactSignCache::Valid(if left == right {
                    Sign::Plus
                } else {
                    Sign::Minus
                }),
                _ => ExactSignCache::Invalid,
            }
        };
        if let Some((shift, sign)) = left_exact.as_ref().and_then(Rational::power_of_two_shift) {
            // Dyadic scales are represented as binary offsets, avoiding generic multiply
            // evaluation during approximation.
            let shifted = other.shift_left(shift);
            return if sign == Sign::Minus {
                shifted.negate()
            } else {
                shifted
            };
        }
        if let Some((shift, sign)) = right_exact.as_ref().and_then(Rational::power_of_two_shift) {
            let shifted = self.shift_left(shift);
            return if sign == Sign::Minus {
                shifted.negate()
            } else {
                shifted
            };
        }
        if let (Some(left), Some(right)) = (left_exact.as_ref(), right_exact.as_ref()) {
            // Collapse purely exact products immediately.
            return Self::rational(left.clone() * right.clone());
        }
        if let Some(scale) = left_exact.as_ref()
            && let Approximation::Multiply(inner_left, inner_right) = &other.internal.approximation
        {
            if let Some(inner_scale) = inner_left.exact_rational() {
                // Combine adjacent exact scales so factored symbolic products stay shallow.
                return inner_right
                    .clone()
                    .multiply(Self::rational(scale.clone() * inner_scale));
            }
            if let Some(inner_scale) = inner_right.exact_rational() {
                return inner_left
                    .clone()
                    .multiply(Self::rational(scale.clone() * inner_scale));
            }
        }
        if let Some(scale) = right_exact.as_ref()
            && let Approximation::Multiply(inner_left, inner_right) = &self.internal.approximation
        {
            if let Some(inner_scale) = inner_left.exact_rational() {
                return inner_right
                    .clone()
                    .multiply(Self::rational(scale.clone() * inner_scale));
            }
            if let Some(inner_scale) = inner_right.exact_rational() {
                return inner_left
                    .clone()
                    .multiply(Self::rational(scale.clone() * inner_scale));
            }
        }
        Self {
            internal: Arc::new(Node::new(
                Approximation::Multiply(self, other),
                BoundCache::Invalid,
                exact_sign,
            )),
            signal: None,
        }
    }

    /// Retain the ordered sum `coefficients[i]*values[i]` for exactly three terms.
    /// Box the computable coefficients and exact rational weights together for Real's
    /// mixed dot-product path, avoiding a separate multiplication/addition graph per term.
    /// Do not simplify zero weights or establish domains/signs here; initial bound/sign
    /// facts are invalid and the outer signal is unset. Evaluation can skip zero-weight
    /// children and requires representable nonzero weight magnitudes and derived
    /// precisions; it has no local total-work bound or general raw-domain validation.
    pub(crate) fn linear_combination3(
        coefficients: [Computable; 3],
        values: [Rational; 3],
    ) -> Computable {
        Self {
            internal: Arc::new(Node::new(
                Approximation::LinearCombination3(Box::new(LinearCombination3 {
                    coefficients,
                    values,
                })),
                BoundCache::Invalid,
                ExactSignCache::Invalid,
            )),
            signal: None,
        }
    }

    /// Scale a defined scalar by an exact rational, folding exact leaves before binary scales.
    /// Zero returns a fresh zero; exact rational self folds immediately, then ±1,
    /// powers of two and nested rational factors take their dedicated paths. This
    /// precedence differs from multiply and can give different exact storage shapes.
    /// A remaining product stores the rational first, propagates a valid cached sign,
    /// and starts with invalid magnitude evidence and no outer signal. Identity returns
    /// can preserve the source handle. Zero scaling does not validate discarded graphs;
    /// coefficient arithmetic and recursive factor peeling have no total-work budget.
    pub(crate) fn multiply_rational(self, scale: Rational) -> Computable {
        if scale.sign() == Sign::NoSign {
            // Multiplying by zero drops the expression tree, including any
            // pending expensive approximation work.
            return Self::zero();
        }
        if let Some(value) = self.exact_rational() {
            // Exact symbolic leaves and exact-rational factors collapse directly.
            // This preserves cheap structural facts for chained scaling in
            // `fold_ref` and avoids building a new Multiply node.
            return Self::rational(value * scale);
        }
        if scale.is_one() {
            return self;
        }
        if scale.is_minus_one() {
            return self.negate();
        }
        if let Some((shift, sign)) = scale.power_of_two_shift() {
            // The borrowed Real fold path calls this often; recognize dyadic
            // scales before building a generic Multiply node.
            let shifted = self.shift_left(shift);
            return if sign == Sign::Minus {
                shifted.negate()
            } else {
                shifted
            };
        }
        if let Approximation::Multiply(left, right) = &self.internal.approximation {
            // Peel and combine exact rational factors from existing multiply
            // nodes so repeated scalar rebalances stay shallow.
            if let Some(inner_scale) = left.exact_rational() {
                return right.clone().multiply_rational(inner_scale.clone() * scale);
            }
            if let Some(inner_scale) = right.exact_rational() {
                return left.clone().multiply_rational(inner_scale.clone() * scale);
            }
        }
        let scale_sign = scale.sign();
        let exact_sign = match (self.internal.facts.exact_sign(), scale_sign) {
            (ExactSignCache::Valid(Sign::NoSign), _) => ExactSignCache::Valid(Sign::NoSign),
            (ExactSignCache::Valid(Sign::Plus), Sign::Plus) => ExactSignCache::Valid(Sign::Plus),
            (ExactSignCache::Valid(Sign::Plus), Sign::Minus) => ExactSignCache::Valid(Sign::Minus),
            (ExactSignCache::Valid(Sign::Minus), Sign::Plus) => ExactSignCache::Valid(Sign::Minus),
            (ExactSignCache::Valid(Sign::Minus), Sign::Minus) => ExactSignCache::Valid(Sign::Plus),
            _ => ExactSignCache::Invalid,
        };
        Self {
            internal: Arc::new(Node::new(
                Approximation::Multiply(Self::rational(scale), self),
                BoundCache::Invalid,
                exact_sign,
            )),
            signal: None,
        }
    }

    // Expose an exact affine offset only when cancellation needs it. Keep
    // ordinary sums and their shared approximation caches intact. Bound the
    // total traversal and scale materialization; never approximate here.
    /// Borrow a base and exact (scale, offset) with self=base*scale+offset when recognized.
    /// Charge one shared traversal unit per call, including failed branches. An Add
    /// with a rational child supplies its other child as the base; otherwise both Add
    /// branches must reduce to structurally matching bases. Peel negation, offsets
    /// with abs(shift)<=4096, and products with a rational scale of at most 4097 bits
    /// in numerator and denominator. There is no general leaf-as-base fallback.
    ///
    /// Direct rational offsets and accumulated scale/offset arithmetic are not bounded
    /// by that per-wrapper size check. None leaves spent budget spent and means this
    /// recognizer declined, not inequality. No approximation or signal poll occurs;
    /// source domains and the nested structural/arithmetic helpers remain prerequisites.
    fn rational_offset_parts(&self, budget: &mut usize) -> Option<(&Self, Rational, Rational)> {
        *budget = budget.checked_sub(1)?;
        let (child, scale) = match &self.internal.approximation {
            Approximation::Add(left, right) => {
                if let Some(offset) = left.exact_rational() {
                    return Some((right, Rational::one(), offset));
                }
                if let Some(offset) = right.exact_rational() {
                    return Some((left, Rational::one(), offset));
                }
                let (left, left_scale, left_offset) = left.rational_offset_parts(budget)?;
                let (right, right_scale, right_offset) = right.rational_offset_parts(budget)?;
                return Self::internal_structural_eq(left, right)
                    .then(|| (left, left_scale + right_scale, left_offset + right_offset));
            }
            Approximation::Negate(child) => (child, Rational::new(-1)),
            Approximation::Offset(child, shift) if shift.unsigned_abs() <= 4096 => {
                (child, Self::power_of_two_rational(*shift)?)
            }
            Approximation::Multiply(left, right) => {
                if let Some(scale) = left.exact_rational() {
                    (right, scale)
                } else {
                    (left, right.exact_rational()?)
                }
            }
            _ => return None,
        };
        if scale.numerator().bits().max(scale.denominator().bits()) > 4097 {
            return None;
        }
        let (base, coefficient, offset) = child.rational_offset_parts(budget)?;
        Some((base, coefficient * &scale, offset * scale))
    }

    /// Add defined real operands, preserving the existing proof and rewrite precedence.
    /// Try Jacobi identities, direct/commuted-pair cancellation and inverse-angle collapse;
    /// then rational affine-offset folding, nested and affine cancellation, zero/one
    /// identities and exact rational sums. Equality recognizers are sufficient structural
    /// proofs, not general algebraic equality decisions. They may discard matched raw
    /// subgraphs, so undefined inputs must be excluded before calling this constructor.
    ///
    /// A generic Add retains an available shared-constant/rational magnitude bound and
    /// chooses sign evidence from that bound, cached child signs, then a canonical-sine
    /// interval proof. Otherwise facts remain invalid. New wrappers have no outer
    /// signal; returning a surviving operand retains its own controls. Affine probes
    /// use local eight-visit budgets, not a bound on all nested arithmetic, comparison,
    /// allocation or construction work. This method adds no cancellation outcome.
    ///
    /// A retained sum can still have a provable sign. For instance,
    /// principal asin(1/2) equals π/6. The comparison can use the exact
    /// cosine of π/3 even when construction leaves both terms in place.
    ///
    /// ```
    /// use hyperreal::{Computable, Rational, RealSign};
    /// let half = Computable::rational(Rational::fraction(1, 2).unwrap());
    /// let sixth = Computable::rational(Rational::fraction(1, 6).unwrap());
    /// let delta = half.asin().add(Computable::pi().multiply(sixth).negate());
    /// assert_eq!(delta.sign_until(0), Some(RealSign::Zero));
    /// ```
    #[allow(clippy::should_implement_trait)]
    pub fn add(self, other: Computable) -> Computable {
        if let Some(value) = self.jacobi_square_sum(&other) {
            return value;
        }
        /// Sufficient equality check for cancelling affine expressions around a shared base.
        /// Independently allow eight visits per side; require equal rational offsets, or
        /// zero offset when only one side decomposes. Compare bases directly for equal
        /// scales, otherwise rebuild exact rational-scaled bases and compare structurally.
        /// False includes unrecognized/exhausted forms, not proved inequality. Temporary
        /// construction and nested comparisons are not fully metered by those budgets.
        fn affine_offset_eq(left: &Computable, right: &Computable) -> bool {
            let left_parts = left.rational_offset_parts(&mut 8);
            let right_parts = right.rational_offset_parts(&mut 8);
            let (left, left_scale, right, right_scale) = match (left_parts, right_parts) {
                (
                    Some((left, left_scale, left_offset)),
                    Some((right, right_scale, right_offset)),
                ) if left_offset == right_offset => (left, left_scale, right, right_scale),
                (Some((base, scale, offset)), None) if offset.sign() == Sign::NoSign => {
                    (base, scale, right, Rational::one())
                }
                (None, Some((base, scale, offset))) if offset.sign() == Sign::NoSign => {
                    (left, Rational::one(), base, scale)
                }
                _ => return false,
            };
            if left_scale == right_scale {
                Computable::internal_structural_eq(left, right)
            } else {
                Computable::internal_structural_eq(
                    &left.clone().multiply_rational(left_scale),
                    &right.clone().multiply_rational(right_scale),
                )
            }
        }

        /// Recognize two immediate Add nodes with their children exchanged.
        /// Check left-first against right-second, then left-second against right-first,
        /// short-circuiting structural comparisons. This supports cancellation without
        /// general flattening/reordering; false does not establish different scalar values.
        fn commuted_add_pair_eq(left: &Computable, right: &Computable) -> bool {
            matches!(
                (&left.internal.approximation, &right.internal.approximation),
                (
                    Approximation::Add(left_first, left_second),
                    Approximation::Add(right_first, right_second),
                ) if Computable::internal_structural_eq(left_first, right_second)
                    && Computable::internal_structural_eq(left_second, right_first)
            )
        }

        if let Approximation::Negate(cancelled) = &other.internal.approximation {
            if Self::internal_structural_eq(&self, cancelled) {
                crate::trace_dispatch!("computable", "add", "direct-cancellation");
                return Self::zero();
            }
            if commuted_add_pair_eq(&self, cancelled) {
                crate::trace_dispatch!("computable", "add", "commuted-pair-cancellation");
                return Self::zero();
            }
        }
        if let Approximation::Negate(cancelled) = &self.internal.approximation {
            if Self::internal_structural_eq(cancelled, &other) {
                crate::trace_dispatch!("computable", "add", "direct-cancellation");
                return Self::zero();
            }
            if commuted_add_pair_eq(cancelled, &other) {
                crate::trace_dispatch!("computable", "add", "commuted-pair-cancellation");
                return Self::zero();
            }
        }
        if let Some(rational) = self.collapsed_inverse_trig_linear_sum(&other) {
            crate::trace_dispatch!("computable", "add", "inverse-trig-linear-collapse");
            return Self::rational(rational);
        }
        let left_exact = self.exact_rational();
        let right_exact = other.exact_rational();
        if let Some(rational) = &right_exact
            && let Some((base, scale, offset)) = self.rational_offset_parts(&mut 8)
        {
            crate::trace_dispatch!("computable", "add", "rational-offset-fold");
            return base
                .clone()
                .multiply_rational(scale)
                .add(Self::rational(offset + rational));
        }
        if let Some(rational) = &left_exact
            && let Some((base, scale, offset)) = other.rational_offset_parts(&mut 8)
        {
            crate::trace_dispatch!("computable", "add", "rational-offset-fold");
            return base
                .clone()
                .multiply_rational(scale)
                .add(Self::rational(offset + rational));
        }
        if let Approximation::Add(left, right) = &self.internal.approximation
            && let Approximation::Negate(cancelled) = &other.internal.approximation
        {
            if Self::internal_structural_eq(left, cancelled) {
                crate::trace_dispatch!("computable", "add", "nested-left-cancellation");
                return right.clone();
            }
            if Self::internal_structural_eq(right, cancelled) {
                crate::trace_dispatch!("computable", "add", "nested-right-cancellation");
                return left.clone();
            }
        }
        if let Approximation::Negate(cancelled) = &self.internal.approximation
            && let Approximation::Add(left, right) = &other.internal.approximation
        {
            if Self::internal_structural_eq(cancelled, left) {
                crate::trace_dispatch!("computable", "add", "nested-left-cancellation");
                return right.clone();
            }
            if Self::internal_structural_eq(cancelled, right) {
                crate::trace_dispatch!("computable", "add", "nested-right-cancellation");
                return left.clone();
            }
        }

        let cancelled_pair = match (&self.internal.approximation, &other.internal.approximation) {
            (_, Approximation::Negate(cancelled)) => Some((&self, cancelled)),
            (Approximation::Negate(cancelled), _) => Some((&other, cancelled)),
            _ => None,
        };
        if cancelled_pair.is_some_and(|(left, right)| affine_offset_eq(left, right)) {
            crate::trace_dispatch!("computable", "add", "affine-offset-cancellation");
            return Self::zero();
        }

        if matches!(left_exact.as_ref(), Some(r) if r.sign() == Sign::NoSign) {
            // Exact zero leaves are common after symbolic cancellation; avoid
            // wrapping the surviving operand in an Add node.
            return other;
        }
        if matches!(right_exact.as_ref(), Some(r) if r.sign() == Sign::NoSign) {
            // Symmetric exact-zero fast path for borrowed and owned additions.
            return self;
        }
        if matches!(right_exact.as_ref(), Some(r) if r.is_one())
            && let Some(left) = left_exact.as_ref()
        {
            return Self::rational(left.add_one());
        }
        if matches!(left_exact.as_ref(), Some(r) if r.is_one())
            && let Some(right) = right_exact.as_ref()
        {
            return Self::rational(right.add_one());
        }
        if let (Some(left), Some(right)) = (left_exact.as_ref(), right_exact.as_ref()) {
            // Fold exact leaf sums immediately so rational imports and parsed
            // dyadics stay outside the approximation graph.
            return Self::rational(left.clone() + right.clone());
        }
        let certified_bound = if let Some(rational) = right_exact.as_ref()
            && let Some(term) = self.shared_constant_term()
        {
            Self::constant_rational_sum_bound(&term, rational)
        } else if let Some(rational) = left_exact.as_ref()
            && let Some(term) = other.shared_constant_term()
        {
            Self::constant_rational_sum_bound(&term, rational)
        } else {
            BoundInfo::Unknown
        };
        // Store any c*K+q certificate directly on the Add node. The arithmetic
        // still falls back to a generic sum, but structural sign/fact queries
        // can answer from the certificate.
        let child_sign = {
            let left_sign = left_exact.as_ref().map(Rational::sign).or_else(|| {
                match self.internal.facts.exact_sign() {
                    ExactSignCache::Valid(sign) => Some(sign),
                    _ => None,
                }
            });
            let right_sign = right_exact.as_ref().map(Rational::sign).or_else(|| {
                match other.internal.facts.exact_sign() {
                    ExactSignCache::Valid(sign) => Some(sign),
                    _ => None,
                }
            });
            match (left_sign, right_sign) {
                (Some(Sign::NoSign), Some(sign)) | (Some(sign), Some(Sign::NoSign)) => Some(sign),
                (Some(Sign::Plus), Some(Sign::Plus)) => Some(Sign::Plus),
                (Some(Sign::Minus), Some(Sign::Minus)) => Some(Sign::Minus),
                _ => None,
            }
        };
        let certified_sign = certified_bound.known_sign().or(child_sign);
        let certified_sign = certified_sign
            .or_else(|| {
                right_exact
                    .as_ref()
                    .and_then(|rational| self.sin_pi_rational_sum_sign(rational))
            })
            .or_else(|| {
                left_exact
                    .as_ref()
                    .and_then(|rational| other.sin_pi_rational_sum_sign(rational))
            });
        Self {
            internal: Arc::new(Node::new(
                Approximation::Add(self, other),
                if certified_bound == BoundInfo::Unknown {
                    BoundCache::Invalid
                } else {
                    BoundCache::Valid(certified_bound)
                },
                match certified_sign {
                    Some(sign) => ExactSignCache::Valid(sign),
                    None => ExactSignCache::Invalid,
                },
            )),
            signal: None,
        }
    }

    /// Construct an exact arbitrary-size integer, reusing the one constructor for n=1.
    /// Other inputs retain an Int node with initially invalid bound/sign evidence and
    /// no outer signal; exact integer queries can derive their facts later. This method
    /// imposes no input-bit or allocation budget.
    pub(crate) fn integer(n: BigInt) -> Self {
        if n == *signed::ONE {
            return Self::one();
        }
        Self {
            internal: Arc::new(Node::new(
                Approximation::Int(n),
                BoundCache::Invalid,
                ExactSignCache::Invalid,
            )),
            signal: None,
        }
    }

    /// Construct erf(x) for a defined finite real x using an auxiliary odd-series graph.
    /// An exact rational zero returns zero. Otherwise combine S(x), exp(-x²) and
    /// 2/sqrt(pi), where S(x)=sqrt(pi)*exp(x²)*erf(x)/2 is the retained ErfSeries value.
    /// The exponential constructor can approximate while selecting its reduction;
    /// this composite constructor is not uniformly lazy or a total-work budget.
    /// Its series can have large intermediates and unchecked precision/counter overflow
    /// during evaluation. Newly built wrappers do not promise inheritance of x's
    /// outer abort signal; the exact graph remains authoritative until approximation.
    pub fn erf(self) -> Computable {
        if let Some(rational) = self.exact_rational()
            && rational.sign() == Sign::NoSign
        {
            return Self::zero();
        }
        let series = Self {
            internal: Arc::new(Node::new(
                Approximation::ErfSeries(self.clone()),
                BoundCache::Invalid,
                ExactSignCache::Invalid,
            )),
            signal: None,
        };
        let gaussian = self.square().negate().exp();
        let two_over_sqrt_pi = Self::pi().sqrt().inverse().shift_left(1);
        two_over_sqrt_pi.multiply(gaussian).multiply(series)
    }

    /// Retain erfc(x)=1-erf(x) for an admitted finite real, returning one at exact zero.
    /// A nonzero/unknown input gets an Erfc node with proved positive sign, invalid
    /// magnitude evidence and no outer signal. Evaluation uses the exact complement
    /// graph, not a dedicated tail asymptotic, so tiny tails can require substantial
    /// refinement and inherit the erf kernel's resource/precision limitations.
    pub fn erfc(self) -> Computable {
        if let Some(rational) = self.exact_rational()
            && rational.sign() == Sign::NoSign
        {
            return Self::one();
        }
        Self {
            internal: Arc::new(Node::new(
                Approximation::Erfc(self),
                BoundCache::Invalid,
                ExactSignCache::Valid(Sign::Plus),
            )),
            signal: None,
        }
    }

    /// Construct exp(x²)*erfc(x) for an admitted finite real, returning one at exact zero.
    /// This is an exact composition, not a separate scaled-tail kernel. Exponential
    /// construction may refine to choose a reduction; large intermediate values and
    /// later precision arithmetic have no additional budget. The composed result does
    /// not promise to retain the source wrapper's outer abort signal.
    pub fn erfcx(self) -> Computable {
        if let Some(rational) = self.exact_rational()
            && rational.sign() == Sign::NoSign
        {
            return Self::one();
        }
        self.clone().square().exp().multiply(self.erfc())
    }

    /// Construct the standard normal CDF Phi(x)=(1+erf(x/sqrt(2)))/2 for finite real x.
    /// Return exact one half for a recognized rational zero. Prefer the shared sqrt(2)
    /// constructor, with an exact square-root fallback. Retain the arithmetic definition
    /// rather than a rounded probability; nested erf/exponential construction can refine.
    /// No practical input window or total-work budget is enforced here, and outer abort
    /// inheritance is not guaranteed. Checked Real entry points apply their own rules.
    pub fn pnorm(self) -> Computable {
        if let Some(rational) = self.exact_rational()
            && rational.sign() == Sign::NoSign
        {
            return Self::rational(HALF_RATIONAL.clone());
        }
        let sqrt2 = Self::sqrt_constant(2).unwrap_or_else(|| Self::integer(BigInt::from(2)).sqrt());
        let z = self.multiply(sqrt2.inverse());
        Self::one().add(z.erf()).shift_right(1)
    }

    /// Construct the standard normal density exp(-x²/2)/sqrt(2*pi) for a defined finite x.
    /// The result is mathematically positive. Nested square/root/exponential and product
    /// constructors determine representation, facts and signals; construction may refine
    /// for exponential reduction. This composite adds no input window, work/memory cap
    /// or general promise to carry the source wrapper's abort signal.
    pub fn dnorm(self) -> Computable {
        let neg_half_x_sq = self.square().shift_right(1).negate();
        let sqrt_2pi = Self::pi().shift_left(1).sqrt();
        neg_half_x_sq.exp().multiply(sqrt_2pi.inverse())
    }

    /// Retain the standard normal survival probability 1-Phi(x) for a defined finite x.
    /// Exact rational zero returns one half. Otherwise create NormalSf with a positive
    /// sign fact, invalid magnitude evidence and no outer signal. Evaluation uses
    /// Phi(-x), not subtraction of rounded probabilities, while inheriting the CDF
    /// implementation's precision/work limits rather than imposing a local tail budget.
    pub fn normal_sf(self) -> Computable {
        if let Some(rational) = self.exact_rational()
            && rational.sign() == Sign::NoSign
        {
            return Self::rational(HALF_RATIONAL.clone());
        }
        Self {
            internal: Arc::new(Node::new(
                Approximation::NormalSf(self),
                BoundCache::Invalid,
                ExactSignCache::Valid(Sign::Plus),
            )),
            signal: None,
        }
    }

    /// Construct the signed CDF difference Phi(hi)-Phi(lo) for defined finite endpoints.
    /// For lo<=hi it is interval probability mass; reversed endpoints yield a negative
    /// value and are not rejected by this native API. Structural endpoint equality
    /// returns zero first. Otherwise query both endpoints' depth-48 Laurent rational
    /// forms, lower then upper, even when the lower projection declines. Proven rational
    /// order gives a zero/positive/negative result or sign fact; unresolved order leaves
    /// sign evidence invalid. These projections may retain endpoint sign facts.
    ///
    /// A remaining NormalInterval node retains both endpoints with invalid magnitude
    /// evidence and no outer signal. Its evaluator composes two CDFs, without separate
    /// tail bounds or total-work accounting. Raw domain errors can be hidden by equality
    /// shortcuts; checked admission and resource policy belong to callers.
    pub fn normal_interval(lo: Computable, hi: Computable) -> Computable {
        if Computable::internal_structural_eq(&lo, &hi) {
            return Self::zero();
        }
        let exact_order = lo
            .bounded_laurent_rational(48)
            .zip(hi.bounded_laurent_rational(48))
            .map(|(lo, hi)| {
                lo.partial_cmp(&hi)
                    .expect("exact rational ordering is total")
            });
        if exact_order == Some(Ordering::Equal) {
            return Self::zero();
        }
        let exact_sign = match exact_order {
            Some(Ordering::Less) => ExactSignCache::Valid(Sign::Plus),
            Some(Ordering::Greater) => ExactSignCache::Valid(Sign::Minus),
            Some(Ordering::Equal) => unreachable!("equal exact endpoints returned above"),
            None => ExactSignCache::Invalid,
        };
        Self {
            internal: Arc::new(Node::new(
                Approximation::NormalInterval { lo, hi },
                BoundCache::Invalid,
                exact_sign,
            )),
            signal: None,
        }
    }

    /// Retain ln(Phi(x)) for a defined finite real x, with a proved negative sign.
    /// Allocate LogPnorm with invalid magnitude evidence and no outer signal, without
    /// special-casing zero. Evaluation composes the exact CDF and logarithm; it is not
    /// a dedicated log-tail expansion and adds no independent work or precision contract.
    pub fn log_pnorm(self) -> Computable {
        Self {
            internal: Arc::new(Node::new(
                Approximation::LogPnorm(self),
                BoundCache::Invalid,
                ExactSignCache::Valid(Sign::Minus),
            )),
            signal: None,
        }
    }

    /// Retain ln(1-Phi(x)) for a defined finite real x, with a proved negative sign.
    /// Allocate LogNormalSf with invalid magnitude evidence and no outer signal.
    /// Evaluation takes the logarithm of the retained exact survival probability,
    /// not a rounded float; tiny tails still inherit the nested evaluation costs and limits.
    pub fn log_normal_sf(self) -> Computable {
        Self {
            internal: Arc::new(Node::new(
                Approximation::LogNormalSf(self),
                BoundCache::Invalid,
                ExactSignCache::Valid(Sign::Minus),
            )),
            signal: None,
        }
    }

    /// Retain the analytic normal log density -x²/2-ln(2*pi)/2 for a defined finite x.
    /// Allocate LogDnorm with a negative sign fact, invalid magnitude evidence and no
    /// outer signal. Evaluation uses that analytic identity rather than first forming
    /// an exponentially small density; no new total-work or precision bound is supplied.
    pub fn log_dnorm(self) -> Computable {
        Self {
            internal: Arc::new(Node::new(
                Approximation::LogDnorm(self),
                BoundCache::Invalid,
                ExactSignCache::Valid(Sign::Minus),
            )),
            signal: None,
        }
    }

    /// Construct the standard normal quantile for a defined probability strictly inside (0,1).
    /// The integer seed times 2^seed_prec is an evaluation hint, not a certified root.
    /// A retained rational CDF-inverse identity returns a rational immediately; otherwise
    /// box p, the seed and its binary exponent for safeguarded Newton/monotone search.
    /// Numerical enclosures, not the seed, certify completed evaluations.
    ///
    /// This infallible constructor assumes probability admission and returns no typed
    /// error for endpoints or invalid raw graphs. Generic initial bound/sign evidence
    /// is invalid, and the outer signal is unset on both generic and exact paths.
    /// Retaining p does not automatically inherit its signal. Evaluation has no new
    /// total-work/heap-byte limit, and extreme output precision can overflow unchecked
    /// integer arithmetic. Real entry points apply their own admission and practical-window rules.
    pub fn normal_quantile(p: Computable, seed: BigInt, seed_prec: Precision) -> Computable {
        if let Some(exact) = p.exact_normal_quantile() {
            return Self::rational(exact);
        }
        Self {
            internal: Arc::new(Node::new(
                Approximation::NormalQuantile(Box::new(NormalQuantileData { p, seed, seed_prec })),
                BoundCache::Invalid,
                ExactSignCache::Invalid,
            )),
            signal: None,
        }
    }

    /// Attach or replace this wrapper's shared atomic abort flag for future ordinary evaluations.
    /// Change only self.signal, without mutating the expression, invalidating caches or
    /// recursively changing child/previous-clone attachments. Later clones share this
    /// flag; toggling it affects wrappers holding that same Arc. A separately supplied
    /// approx_signal argument overrides this attachment for that request.
    /// This setter neither cancels synchronously nor returns a completion receipt:
    /// exact/cache shortcuts and constructor paths need not poll, and new arithmetic
    /// wrappers do not uniformly inherit it. Interrupted approximations must be handled
    /// under their own incomplete-result contract before being treated as certified.
    pub fn abort(&mut self, s: Signal) {
        self.signal = Some(s);
    }
}
