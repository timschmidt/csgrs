//! Enclosure and sign contracts of recursive quadratic coefficient fields.
//!
//! Expected signs come from independently built `Real` closed forms under
//! STRICT predicates, or from equalities known by construction (for example
//! `2*sqrt(2) == sqrt(8)` and `sqrt(c^2) == c` for positive `c`). Values over
//! `2^(1/3)` that still use that axis have no compact witness, so they
//! exercise the dense interval, norm and projected-zero authorities.

/// Exact tower fixtures, strict scalar oracles and policy observation used by these sign tests.
#[path = "support/recursive_quadratic.rs"]
#[allow(dead_code)]
mod support;

use hyperreal::{Real, RealSign};
use hypersolve::SelectedAlgebraContext;
use hypersolve::classification::{Classification, UncertaintyReason};
use hypersolve::recursive_quadratic_field::*;
use hypersolve::{AlgebraicRootRepresentation, AlgebraicRootValidationStatus};
use support::*;

/// A rank-one base over `c = 2^(1/3)` with the given speed polynomials.
fn cube_field(first: &[Real], second: &[Real]) -> RecursiveQuadraticField {
    support::decided(RecursiveQuadraticField::base(
        vec![cube_root_two()],
        axis_tensor(first),
        axis_tensor(second),
    ))
    .expect("rank-one speeds")
}

/// The selected axis value `c`.
fn cube(field: &RecursiveQuadraticField) -> RecursiveQuadraticValue {
    decided(field.retained_root_value(&cube_root_two())).expect("axis")
}

/// `2*sqrt2 - sqrt8` over the cube-root tuple: zero by construction, with
/// no coefficientwise stored cancellation. The source axis cancels exactly.
fn hidden_zero(field: &RecursiveQuadraticField) -> RecursiveQuadraticValue {
    let first = axis_value(
        field,
        &[real(0), real(1)],
        &[real(2)],
        &[real(0)],
        &[real(0)],
    )
    .unwrap();
    let second = axis_value(
        field,
        &[real(0), real(1)],
        &[real(0)],
        &[real(1)],
        &[real(0)],
    )
    .unwrap();
    first.subtract(&second).unwrap()
}

/// `F(sqrt(c^2))` and its generator minus `c`, a hidden zero in an extension.
fn hidden_extension_zero() -> (RecursiveQuadraticField, RecursiveQuadraticValue) {
    let field = cube_field(&[real(1)], &[real(1)]);
    let c = cube(&field);
    let extension = field.extension(c.square().unwrap()).unwrap();
    let value = extension
        .element(
            c.scale(&real(-1)).unwrap(),
            field.constant(real(1)).unwrap(),
        )
        .unwrap();
    (extension, value)
}

/// Compare intervals at zero, four and 32 refinements to a closed-form nested radical and check exact singleton replay.
#[test]
fn tower_enclosures_cover_the_closed_form_at_three_refinement_depths() {
    let tower = Tower::new();
    let value = tower
        .second
        .element(
            generator(&tower.first).scale(&real(-2)).unwrap(),
            tower.first.constant(real(3)).unwrap(),
        )
        .unwrap();
    let expected = real(-2) * Tower::first_closed_form() + real(3) * Tower::second_closed_form();
    for steps in [0, 4, 32] {
        assert_encloses(&value.interval(steps, None).unwrap(), &expected);
        assert_encloses(&value.interval(steps, Some(-64)).unwrap(), &expected);
    }
    // Over a witnessed tuple the retained replay is an exact point.
    let point = value
        .interval_over_source_box(&[], Some(-64), true)
        .unwrap();
    assert_real_eq(&point.lower, &expected);
    assert_real_eq(&point.upper, &expected);
    let lifted = tower
        .second
        .lift(&int_value(&tower.base, [1, 1, 0, 0]))
        .unwrap();
    assert_encloses(
        &lifted.interval_over_source_box(&[], None, false).unwrap(),
        &(real(1) + root_of(2)),
    );
}

/// Enclose c+3√2−√c at two refinement depths and check the narrower bracket, source rank and cached point witnesses.
#[test]
fn intervals_over_unwitnessed_axes_refine_and_shrink() {
    let field = cube_field(&[real(2)], &[real(0), real(1)]);
    // c + 3*sqrt2 - sqrt(c)
    let value = axis_value(
        &field,
        &[real(0), real(1)],
        &[real(3)],
        &[real(-1)],
        &[real(0)],
    )
    .unwrap();
    let c = cube_root_two_real();
    let expected = &c + real(3) * root_of(2) - sqrt(c.clone());
    let coarse = value.interval(0, None).unwrap();
    let fine = value.interval(64, None).unwrap();
    assert_encloses(&coarse, &expected);
    assert_encloses(&fine, &expected);
    assert_real_lt(
        &(&fine.upper - &fine.lower),
        &(&coarse.upper - &coarse.lower),
    );
    // A box whose length differs from the tuple is refused.
    assert_eq!(
        value
            .interval_over_source_box(&[], Some(-64), true)
            .unwrap_err(),
        UncertaintyReason::Unsupported
    );
    let box_sources = vec![cube_root_two()];
    assert_encloses(
        &value
            .interval_over_source_box(&box_sources, Some(-64), true)
            .unwrap(),
        &expected,
    );
    assert_eq!(
        value.sign_over_source_box(&box_sources),
        Classification::Decided(strict_sign(&expected))
    );
    // The tuple caches its refinement; its debug form names its axes.
    let base = base_arc(&field);
    let refined = base.source_box(8).unwrap();
    assert_eq!(refined.len(), 1);
    assert_encloses(
        &hypersolve::RealInterval {
            lower: refined[0].interval.lower.clone(),
            upper: refined[0].interval.upper.clone(),
        },
        &c,
    );
    assert_real_lt(
        &(&refined[0].interval.upper - &refined[0].interval.lower),
        &real(1),
    );
    assert!(format!("{base:?}").contains("axes: 1"));
    // A witnessed source becomes an exact point box.
    let witnessed = support::decided(RecursiveQuadraticField::base(
        vec![sqrt_two_root()],
        constant_tensor(1, real(1)),
        constant_tensor(1, real(1)),
    ))
    .unwrap();
    let sources = base_arc(&witnessed).source_box(4).unwrap();
    assert_real_eq(sources[0].exact_point_witness().unwrap(), &root_of(2));
    assert!(
        base_arc(&quadratic_base(2, 3))
            .source_box(4)
            .unwrap()
            .is_empty()
    );
}

/// A negative extension radicand blocks the generator enclosure while a constant in the same tower remains real.
#[test]
fn intervals_decline_imaginary_extension_radicands() {
    // `extension` leaves radicand positivity to its caller. A deliberately
    // negative radicand must fail closed: no real enclosure or sign.
    let base = quadratic_base(2, 3);
    let imaginary = base.extension(int_value(&base, [-1, 0, 0, 0])).unwrap();
    let root = generator(&imaginary);
    assert!(matches!(
        root.interval(4, None),
        Err(hypersolve::classification::UncertaintyReason::Unsupported)
    ));
    assert_eq!(
        root.sign_with_nonzero_certificate().unwrap(),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    );
    assert_eq!(
        root.bounded_interval_sign(0..=16),
        Classification::Decided(None)
    );
    // The rational part alone still has an enclosure.
    assert_encloses(
        &imaginary
            .constant(real(4))
            .unwrap()
            .interval(4, None)
            .unwrap(),
        &real(4),
    );
}

/// Separate the cubic root from two nearby rationals and distinguish an unscheduled refinement count from an exact zero witness.
#[test]
fn bounded_intervals_certify_separated_signs_and_singleton_zero() {
    let field = cube_field(&[real(2)], &[real(3)]);
    let c = cube_root_two_real();
    // c - 5/4 > 0 since 2 > (5/4)^3 = 125/64.
    let above = cube(&field)
        .subtract(&field.constant(fraction(5, 4)).unwrap())
        .unwrap();
    assert_eq!(
        strict_sign(&(&c - fraction(5, 4))),
        Some(RealSign::Positive)
    );
    assert_eq!(
        above.bounded_interval_sign(0..=64),
        Classification::Decided(Some(RealSign::Positive))
    );
    // One is outside the scheduled refinement counts.
    assert_eq!(
        above.bounded_interval_sign(1..=1),
        Classification::Decided(None)
    );
    assert_eq!(
        above.bounded_or_exact_real_witness_sign(),
        Classification::Decided(Some(RealSign::Positive))
    );
    // c - 13/10 < 0.
    let below = cube(&field)
        .subtract(&field.constant(fraction(13, 10)).unwrap())
        .unwrap();
    assert_eq!(
        strict_sign(&(&c - fraction(13, 10))),
        Some(RealSign::Negative)
    );
    assert_eq!(
        below.bounded_or_exact_real_witness_sign(),
        Classification::Decided(Some(RealSign::Negative))
    );
    // The unused source axis cancels, exposing the exact zero witness.
    let zero = hidden_zero(&field_with_dependent_speeds());
    assert!(matches!(
        zero.bounded_interval_sign(0..=16),
        Classification::Decided(None | Some(RealSign::Zero))
    ));
    assert_eq!(
        zero.exact_real_witness_sign_through(-128),
        Classification::Decided(Some(RealSign::Zero))
    );
    // A structural zero is decided without refinement.
    let stored = field.constant(Real::zero()).unwrap();
    assert_eq!(
        stored.bounded_interval_sign(0..=0),
        Classification::Decided(Some(RealSign::Zero))
    );
    assert_eq!(
        stored.bounded_or_exact_real_witness_sign(),
        Classification::Decided(Some(RealSign::Zero))
    );
}

/// Use radicands two and eight over the cubic axis so the second speed is twice the first.
fn field_with_dependent_speeds() -> RecursiveQuadraticField {
    cube_field(&[real(2)], &[real(8)])
}

/// Use √8 = 2√2 to check all three signs and require an unresolved scalar replay for the cubic coordinate.
#[test]
fn exact_witness_signs_decide_zero_and_nonzero_values() {
    // Speeds 2 and 8 make 2*sqrt2 - sqrt8 a hidden zero with exact witnesses.
    let field = quadratic_base(2, 8);
    let zero = int_value(&field, [0, 2, -1, 0]);
    assert!(!zero.is_structurally_zero());
    assert_eq!(
        zero.exact_real_witness_sign_through(-64),
        Classification::Decided(Some(RealSign::Zero))
    );
    assert_eq!(
        zero.bounded_or_exact_real_witness_sign(),
        Classification::Decided(Some(RealSign::Zero))
    );
    assert_sign(zero.sign(&TestContext::strict()), RealSign::Zero);
    let positive = int_value(&field, [0, 3, -1, 0]);
    assert_eq!(
        positive.exact_real_witness_sign_through(-64),
        Classification::Decided(Some(RealSign::Positive))
    );
    assert_eq!(
        int_value(&field, [0, 1, -1, 0]).exact_real_witness_sign_through(-64),
        Classification::Decided(Some(RealSign::Negative))
    );
    // No witness, no answer.
    let unwitnessed = cube(&cube_field(&[real(1)], &[real(1)]));
    assert_eq!(
        unwitnessed.exact_real_witness_sign_through(-64),
        Classification::Decided(None)
    );
}

/// Sign the fourth root of 1+√2 against two rational thresholds under both policies.
#[test]
fn signs_of_transverse_values_match_closed_forms() {
    let policy = TestContext::strict();
    let tower = Tower::new();
    // g2 - 6/5 > 0 and g2 - 5/4 < 0 since g2 = (1 + sqrt2)^(1/4) ~ 1.2465.
    let g2 = generator(&tower.second);
    for (offset, expected) in [
        (fraction(6, 5), RealSign::Positive),
        (fraction(5, 4), RealSign::Negative),
    ] {
        assert_eq!(
            strict_sign(&(Tower::second_closed_form() - &offset)),
            Some(expected)
        );
        let value = g2
            .subtract(&tower.second.constant(offset).unwrap())
            .unwrap();
        assert_sign(value.sign(&policy), expected);
        assert_sign(value.sign(&TestContext::approximate()), expected);
    }
    let field = cube_field(&[real(2)], &[real(3)]);
    let value = cube(&field)
        .subtract(&field.constant(fraction(5, 4)).unwrap())
        .unwrap();
    assert_sign(value.sign(&policy), RealSign::Positive);
    assert_sign(
        field.constant(Real::zero()).unwrap().sign(&policy),
        RealSign::Zero,
    );
}

/// Recover 2√2−√8 as zero after the unused cubic axis cancels, including a warmed approximate context with no terminal consumption.
#[test]
fn hidden_base_zeros_are_decided_exactly() {
    let policy = TestContext::strict();
    let field = field_with_dependent_speeds();
    let zero = hidden_zero(&field);
    assert!(!zero.is_structurally_zero());
    assert_value(&zero, &real(0));
    assert!(zero.field().same_field(&field));
    assert_sign(zero.sign(&policy), RealSign::Zero);
    // An approximate context first completes the strict replay; no
    // approximation may be consumed for an exactly decidable zero.
    let approximate = TestContext::approximate();
    assert_sign(zero.sign(&approximate), RealSign::Zero);
    assert_eq!(approximate.approximations(), 0);
    // The projected-norm fallback certifies the same zero.
    assert_sign(
        zero.sign_with_projected_zero_fallback(&policy),
        RealSign::Zero,
    );
    // A bounded pass may decline, but never guesses a nonzero sign.
    assert_zero_or_undecided(policy.bounded_exact_predicate_pass(|| zero.sign(&policy)));
}

/// Decide c(2√2−√8) with its source dependency intact and no compact scalar witness.
#[test]
fn hidden_base_zeros_with_used_source_axes_retain_exact_sign_fallback() {
    let field = field_with_dependent_speeds();
    // 2*c*sqrt(2) - c*sqrt(8) is zero, but both coefficients still use c.
    let zero = hidden_zero(&field).multiply(&cube(&field)).unwrap();
    assert!(!zero.is_structurally_zero());
    assert!(zero.exact_real_value_with_retained_witnesses().is_none());
    assert!(zero.cached_real_witness().is_none());
    let mut blocked = RecursiveQuadraticOrderedFieldContext {
        field: field.clone(),
        policy: TestContext::approximate().with_authority(RootAuthority::StorageUnavailable),
    };
    assert!(matches!(
        hypersolve::OrderedFieldPolynomialContext::sign(&mut blocked, &zero),
        Err(RecursiveQuadraticOrderedFieldError::Uncertain(
            UncertaintyReason::StorageUnavailable
        ))
    ));
    assert!(blocked.policy.root_queries() > 0);
    assert_eq!(blocked.policy.approximations(), 0);
    let policy = TestContext::strict();
    assert_sign(zero.sign(&policy), RealSign::Zero);
    assert_sign(
        zero.sign_with_projected_zero_fallback(&policy),
        RealSign::Zero,
    );
    assert!(zero.field().same_field(&field));
}

/// Select √(c²) = c for positive c and compare the general and projected-norm zero decisions.
#[test]
fn hidden_extension_zeros_are_decided_by_their_magnitude() {
    let policy = TestContext::strict();
    let (_, zero) = hidden_extension_zero();
    assert!(!zero.is_structurally_zero());
    assert!(zero.exact_real_value_with_retained_witnesses().is_none());
    assert_sign(zero.sign(&policy), RealSign::Zero);
    assert_sign(
        zero.sign_with_projected_zero_fallback(&policy),
        RealSign::Zero,
    );
    // A bounded pass may decline the hidden zero, never misclassify it.
    assert_zero_or_undecided(policy.bounded_exact_predicate_pass(|| zero.sign(&policy)));
}

/// Separate √(c²)−c shifted by ±1/1000 and verify that projected-zero replay declines those nonzero inputs.
#[test]
fn hidden_zero_extension_values_sign_their_nonzero_neighbours() {
    let policy = TestContext::strict();
    let (extension, zero) = hidden_extension_zero();
    // sqrt(c^2) - c + 1/1000 > 0 and sqrt(c^2) - c - 1/1000 < 0.
    for (offset, expected) in [
        (fraction(1, 1000), RealSign::Positive),
        (fraction(-1, 1000), RealSign::Negative),
    ] {
        let value = zero.add(&extension.constant(offset).unwrap()).unwrap();
        assert_sign(value.sign(&policy), expected);
        assert_eq!(
            value.sign_with_projected_zero_fallback(&policy).unwrap(),
            Classification::Uncertain(UncertaintyReason::RealSign)
        );
        assert_sign(value.sign_with_nonzero_certificate(), expected);
        assert_sign(
            value.sign_with_nonzero_certificate_over_source_box(&[cube_root_two()]),
            expected,
        );
    }
}

/// Nonvanishing does not authorize a sign after a work refusal. The retained
/// tuple and a caller-supplied isolator must both remain usable on retry.
#[test]
fn nonzero_certificates_preserve_refinement_denial() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, consume, with_budget, with_cancellable_budget,
    };
    let refused = Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    for supplied in [false, true] {
        let field = cube_field(&[real(1)], &[real(1)]);
        let sources = [cube_root_two()];
        let c = cube(&field);
        let query = |value: &RecursiveQuadraticValue| {
            if supplied {
                value.sign_with_nonzero_certificate_over_source_box(&sources)
            } else {
                value.sign_with_nonzero_certificate()
            }
        };
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert_eq!(query(&c).unwrap(), refused);
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);

        // The original isolator (1, 2) already proves c positive. Only the
        // retained path requests bisections before inspecting its first enclosure.
        let cold = with_budget(WorkBudget::ZERO, || {
            let result = query(&c).unwrap();
            if !supplied {
                assert_eq!(result, refused);
            }
            result
        });
        if supplied {
            assert_eq!(
                cold.result.unwrap(),
                Classification::Decided(RealSign::Positive)
            );
        } else {
            assert_eq!(cold.result.unwrap_err().kind(), WorkKind::RootRefinement);
        }

        // 2 < (63/50)³, so the selected difference is strictly negative.
        let value = c
            .subtract(&field.constant(fraction(63, 50)).unwrap())
            .unwrap();
        let denied = with_budget(
            WorkBudget {
                refinements: 1,
                promotions: 0,
            },
            || {
                assert_eq!(query(&value).unwrap(), refused);
            },
        );
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(denied.usage.refinements, 1);
        assert_sign(query(&value), RealSign::Negative);
        let token = CancellationToken::new();
        token.cancel();
        let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(query(&value).unwrap(), refused);
        });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
    }
}

/// Compare c with 63/50 using independent nonvanishing, including fallback after invalid source status.
#[test]
fn nonzero_certificates_refine_until_separation() {
    let field = cube_field(&[real(1)], &[real(1)]);
    // c - 63/50 is about -7.9e-5 (1.26^3 = 2.000376 > 2), close enough to
    // need several refinements; the expected sign is the STRICT closed form.
    let c = cube_root_two_real();
    let offset = fraction(63, 50);
    let expected = strict_sign(&(&c - &offset)).unwrap();
    let value = cube(&field)
        .subtract(&field.constant(offset).unwrap())
        .unwrap();
    assert_sign(value.sign_with_nonzero_certificate(), expected);
    assert_sign(
        value.sign_with_nonzero_certificate_over_source_box(&[cube_root_two()]),
        expected,
    );
    // An invalid source box falls back to the tuple's own refinement.
    let mut invalid = cube_root_two();
    invalid.validation.status = AlgebraicRootValidationStatus::InvalidInterval;
    assert_sign(
        value.sign_with_nonzero_certificate_over_source_box(&[invalid.clone()]),
        expected,
    );
    assert_eq!(
        value.sign_over_progressively_refined_source_box(&[invalid], 0..=512, true),
        Classification::Decided(None)
    );
    assert_eq!(
        value.sign_over_progressively_refined_source_box(&[cube_root_two()], 0..=512, false),
        Classification::Decided(Some(expected))
    );
    assert_eq!(
        value.sign_over_progressively_refined_source_box(&[cube_root_two()], 3..=3, false),
        Classification::Decided(None)
    );
}

/// Compare four affine radical sums over the witnessed base with independently constructed scalar signs.
#[test]
fn affine_positive_root_signs_use_exact_witnesses() {
    let policy = TestContext::strict();
    let field = quadratic_base(2, 3);
    // retained + radical*sqrt(radicand) over Q(sqrt2, sqrt3).
    for (retained, radical, radicand) in [
        ([1, 0, 0, 0], [1, 0, 0, 0], [2, 0, 0, 0]),
        ([-2, 0, 0, 0], [1, 0, 0, 0], [3, 0, 0, 0]),
        ([0, 1, 0, 0], [-1, 0, 0, 0], [2, 0, 0, 0]),
        ([3, 0, 0, 0], [0, 0, -1, 0], [3, 0, 0, 0]),
    ] {
        let expected = base_closed_form(2, 3, retained)
            + base_closed_form(2, 3, radical) * sqrt(base_closed_form(2, 3, radicand));
        assert_sign(
            RecursiveQuadraticValue::affine_positive_root_sign(
                &int_value(&field, retained),
                &int_value(&field, radical),
                &int_value(&field, radicand),
                None,
                None,
                &policy,
            ),
            strict_sign(&expected).unwrap(),
        );
    }
}

/// Compare c−√(3/2), √2−c and 1+c√2 at the selected cubic coordinate.
#[test]
fn affine_positive_root_signs_over_unwitnessed_axes() {
    let policy = TestContext::strict();
    let field = cube_field(&[real(1)], &[real(1)]);
    let c = cube(&field);
    let c_real = cube_root_two_real();
    let constant = |value: Real| field.constant(value).unwrap();
    // Expected signs are STRICT signs of the closed forms in c = 2^(1/3).
    for (retained, radical, radicand, closed) in [
        (
            c.clone(),
            constant(real(-1)),
            constant(fraction(3, 2)),
            &c_real - sqrt(fraction(3, 2)),
        ),
        (
            c.scale(&real(-1)).unwrap(),
            constant(real(1)),
            constant(real(2)),
            -&c_real + root_of(2),
        ),
        (
            constant(real(1)),
            c.clone(),
            constant(real(2)),
            real(1) + &c_real * root_of(2),
        ),
    ] {
        assert_sign(
            RecursiveQuadraticValue::affine_positive_root_sign(
                &retained, &radical, &radicand, None, None, &policy,
            ),
            strict_sign(&closed).unwrap(),
        );
    }
}

/// Prove √(c²)−c vanishes with each combination of supplied term signs and with hidden zero coefficients.
#[test]
fn affine_positive_root_signs_of_hidden_zeros_use_the_squared_magnitude() {
    let policy = TestContext::strict();
    let field = cube_field(&[real(1)], &[real(1)]);
    let c = cube(&field);
    let minus_c = c.scale(&real(-1)).unwrap();
    let one = field.constant(real(1)).unwrap();
    let c_squared = c.square().unwrap();
    // -c + 1*sqrt(c^2) = 0 by construction, with opposite term signs and a
    // structurally zero magnitude c^2 - c^2.
    for (retained_sign, radical_sign) in [
        (None, None),
        (Some(RealSign::Negative), None),
        (None, Some(RealSign::Positive)),
        (Some(RealSign::Negative), Some(RealSign::Positive)),
    ] {
        let sign = policy
            .bounded_exact_predicate_pass(|| {
                RecursiveQuadraticValue::affine_positive_root_sign(
                    &minus_c,
                    &one,
                    &c_squared,
                    retained_sign,
                    radical_sign,
                    &policy,
                )
            })
            .unwrap();
        assert_eq!(sign, Classification::Decided(RealSign::Zero));
    }
    // Supplied (true) zero term signs decide without any magnitude.
    let dependent = field_with_dependent_speeds();
    let zero = hidden_zero(&dependent);
    let two = dependent.constant(real(2)).unwrap();
    assert_sign(
        policy.bounded_exact_predicate_pass(|| {
            RecursiveQuadraticValue::affine_positive_root_sign(
                &zero,
                &zero,
                &two,
                Some(RealSign::Zero),
                Some(RealSign::Zero),
                &policy,
            )
        }),
        RealSign::Zero,
    );
}

/// Check bounded and complete decisions on the hidden zero sum under strict and approximate policies.
#[test]
fn affine_positive_root_signs_of_undecidable_terms_follow_the_policy() {
    let field = field_with_dependent_speeds();
    let zero = hidden_zero(&field);
    let two = field.constant(real(2)).unwrap();
    // 0 + 0*sqrt(2): a bounded pass may decline, never misclassify.
    let strict = TestContext::strict();
    assert_zero_or_undecided(strict.bounded_exact_predicate_pass(|| {
        RecursiveQuadraticValue::affine_positive_root_sign(&zero, &zero, &two, None, None, &strict)
    }));
    // The complete strict pass signs each term exactly.
    assert_sign(
        RecursiveQuadraticValue::affine_positive_root_sign(&zero, &zero, &two, None, None, &strict),
        RealSign::Zero,
    );
    // The same algebraic proof succeeds before any terminal is needed.
    let approximate = TestContext::approximate();
    assert_sign(
        RecursiveQuadraticValue::affine_positive_root_sign(
            &zero,
            &zero,
            &two,
            None,
            None,
            &approximate,
        ),
        RealSign::Zero,
    );
    assert_eq!(approximate.approximations(), 0);
}

/// Verify a nested radical cancellation and a positive nested sum using factored closed forms over a witnessed base.
#[test]
fn nested_positive_root_affine_signs_use_factored_witnesses() {
    let policy = TestContext::strict();
    let field = quadratic_base(2, 3);
    let value = |parts| int_value(&field, parts);
    // sqrt2 * (1 + 1*sqrt2) - (sqrt2 + 2) = 0.
    assert_sign(
        RecursiveQuadraticValue::nested_positive_root_affine_sign(
            &value([1, 0, 0, 0]),
            &value([1, 0, 0, 0]),
            &value([2, 0, 0, 0]),
            &value([-2, -1, 0, 0]),
            &value([2, 0, 0, 0]),
            None,
            None,
            None,
            &policy,
        ),
        RealSign::Zero,
    );
    // sqrt3 * (1 - sqrt2) + 1 = 1 - sqrt3*(sqrt2 - 1) > 0.
    let expected = root_of(3) * (real(1) - root_of(2)) + real(1);
    assert_sign(
        RecursiveQuadraticValue::nested_positive_root_affine_sign(
            &value([1, 0, 0, 0]),
            &value([-1, 0, 0, 0]),
            &value([2, 0, 0, 0]),
            &value([1, 0, 0, 0]),
            &value([3, 0, 0, 0]),
            None,
            None,
            None,
            &policy,
        ),
        strict_sign(&expected).unwrap(),
    );
}

/// Exercise agreement, opposing magnitudes and vanishing terms with affine functions of the unwitnessed cubic coordinate.
#[test]
fn nested_positive_root_affine_signs_over_unwitnessed_axes() {
    let policy = TestContext::strict();
    let field = cube_field(&[real(1)], &[real(1)]);
    let c_real = cube_root_two_real();
    // Each input is `a + b*c` with rational `a, b`, authored directly; the
    // expected sign is the STRICT sign of the same closed form in `Real`.
    let affine = |[a, b]: [Real; 2]| {
        let closed = &a + &b * &c_real;
        let value = axis_value(&field, &[a, b], &[real(0)], &[real(0)], &[real(0)]).unwrap();
        (value, closed)
    };
    let pair = |a: i64, b: i64| [real(a), real(b)];
    // sqrt(outer) * (retained + radical*sqrt(inner)) + constant.
    let cases = [
        // c + sqrt2 > 0 and constant 1 > 0 agree.
        [pair(0, 1), pair(1, 0), pair(2, 0), pair(1, 0), pair(1, 0)],
        // sqrt(1) * (c + sqrt2) - 1 > 0: opposite signs, positive magnitude.
        [pair(0, 1), pair(1, 0), pair(2, 0), pair(-1, 0), pair(1, 0)],
        // sqrt(1/4) * (c + sqrt2) - 3 < 0: opposite signs, negative magnitude.
        [
            pair(0, 1),
            pair(1, 0),
            pair(2, 0),
            pair(-3, 0),
            [fraction(1, 4), real(0)],
        ],
        // A zero constant defers to the inner sign: sqrt2 * (c - sqrt2) < 0.
        [pair(0, 1), pair(-1, 0), pair(2, 0), pair(0, 0), pair(2, 0)],
        // A zero inner affine term defers to the constant -c.
        [pair(0, 0), pair(0, 0), pair(2, 0), pair(0, -1), pair(3, 0)],
    ];
    for [retained, radical, inner, offset, outer] in cases {
        let (retained, retained_real) = affine(retained);
        let (radical, radical_real) = affine(radical);
        let (inner, inner_real) = affine(inner);
        let (offset, offset_real) = affine(offset);
        let (outer, outer_real) = affine(outer);
        let expected =
            sqrt(outer_real) * (retained_real + radical_real * sqrt(inner_real)) + offset_real;
        assert_sign(
            RecursiveQuadraticValue::nested_positive_root_affine_sign(
                &retained, &radical, &inner, &offset, &outer, None, None, None, &policy,
            ),
            strict_sign(&expected).unwrap(),
        );
    }
}

/// Use known component signs in the comparison with ten and exercise bounded replay when the inner expression vanishes.
#[test]
fn nested_positive_root_affine_signs_accept_proved_component_signs() {
    let policy = TestContext::strict();
    let field = cube_field(&[real(1)], &[real(1)]);
    let c = cube(&field);
    let constant = |value: Real| field.constant(value).unwrap();
    // c + sqrt2 > 0 with an opposing constant -10: magnitude negative.
    assert_sign(
        RecursiveQuadraticValue::nested_positive_root_affine_sign(
            &c,
            &constant(real(1)),
            &constant(real(2)),
            &constant(real(-10)),
            &constant(real(1)),
            Some(RealSign::Positive),
            Some(RealSign::Positive),
            Some(RealSign::Negative),
            &policy,
        ),
        RealSign::Negative,
    );
    assert_eq!(
        strict_sign(&(cube_root_two_real() + root_of(2) - real(10))),
        Some(RealSign::Negative)
    );
    // A hidden-zero inner term: sqrt2 * (0 + 0*sqrt2) + 2 > 0. A bounded
    // pass may decline the inner zero, never misclassify the sum.
    let dependent = field_with_dependent_speeds();
    let zero = hidden_zero(&dependent);
    let two = dependent.constant(real(2)).unwrap();
    assert_sign_or_undecided(
        policy.bounded_exact_predicate_pass(|| {
            RecursiveQuadraticValue::nested_positive_root_affine_sign(
                &zero, &zero, &two, &two, &two, None, None, None, &policy,
            )
        }),
        RealSign::Positive,
    );
}

/// Require the zero-specific fallback to decline 1+√2 and to decide 2√2−√8.
#[test]
fn projected_zero_fallback_declines_a_nonzero_norm_and_decides_a_hidden_zero() {
    let policy = TestContext::strict();
    let field = quadratic_base(2, 3);
    let nonzero = int_value(&field, [1, 1, 0, 0]);
    assert_eq!(
        nonzero.sign_with_projected_zero_fallback(&policy).unwrap(),
        Classification::Uncertain(UncertaintyReason::RealSign)
    );
    let zero = int_value(&quadratic_base(2, 8), [0, 2, -1, 0]);
    assert_sign(
        zero.sign_with_projected_zero_fallback(&policy),
        RealSign::Zero,
    );
}

/// Cancelling during either component of −c + √(c²) stops the sheet replay
/// even if the callback returns a sign. A fresh scope can reuse the zero norm.
#[test]
fn projected_zero_replay_observes_component_cancellation() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let policy = TestContext::strict();
    let (_, zero) = hidden_extension_zero();
    let sources = [cube_root_two()];
    for stop in 1..=2 {
        let token = CancellationToken::new();
        let mut calls = 0;
        let outcome = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let sign = zero
                .sign_at_projected_zero(&sources, &policy, &mut |value| {
                    let proved = value.sign(&policy)?;
                    calls += 1;
                    if calls == stop {
                        token.cancel();
                    }
                    Ok(proved)
                })
                .unwrap();
            assert_eq!(
                sign,
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(calls, stop);
        assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::Cancellation);
    }
    assert_sign(
        zero.sign_at_projected_zero(&sources, &policy, &mut |v| v.sign(&policy)),
        RealSign::Zero,
    );
}

/// Distinguish the two radical signs at a zero norm and preserve uncertainty from a component callback.
#[test]
fn sign_at_projected_zero_replays_the_authored_sheet() {
    let policy = TestContext::strict();
    let (_, zero) = hidden_extension_zero();
    let sources = vec![cube_root_two()];
    let mut component = |value: &RecursiveQuadraticValue| value.sign(&policy);
    assert_sign(
        zero.sign_at_projected_zero(&sources, &policy, &mut component),
        RealSign::Zero,
    );
    // The conjugate sheet -c - sqrt(c^2) is nonzero: equal component signs.
    let (extension, _) = hidden_extension_zero();
    let field = extension.retained_base().clone();
    let base = RecursiveQuadraticField::Base(field);
    let c = cube(&base);
    let conjugate = extension
        .element(
            c.scale(&real(-1)).unwrap(),
            base.constant(real(-1)).unwrap(),
        )
        .unwrap();
    assert_sign(
        conjugate.sign_at_projected_zero(&sources, &policy, &mut component),
        RealSign::Negative,
    );
    // An undecided component keeps the replay undecided.
    let mut undecided = |_: &RecursiveQuadraticValue| -> Result<_, TestError> {
        Ok(Classification::Uncertain(UncertaintyReason::Predicate))
    };
    assert_eq!(
        zero.sign_at_projected_zero(&sources, &policy, &mut undecided)
            .unwrap(),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
}

/// Import √5 as an exact point and order the retained coordinate against 9/4.
#[test]
fn exact_value_sources_carry_their_witness() {
    // A representation passed through `from_exact_value` keeps its witness.
    let point = AlgebraicRootRepresentation::from_exact_value(&root_of(5)).unwrap();
    let field = support::decided(RecursiveQuadraticField::base(
        vec![point.clone()],
        constant_tensor(1, real(1)),
        constant_tensor(1, real(1)),
    ))
    .unwrap();
    let axis = decided(field.retained_root_value(&point)).unwrap();
    assert_value(&axis, &root_of(5));
    assert_sign(
        axis.subtract(&field.constant(fraction(9, 4)).unwrap())
            .unwrap()
            .sign(&TestContext::strict()),
        RealSign::Negative,
    );
}

/// `u` as a constant value: zero, but undecidable under STRICT.
fn undecidable_value(field: &RecursiveQuadraticField) -> RecursiveQuadraticValue {
    field.constant(undecidable_zero()).unwrap()
}

/// Track strict uncertainty and approximate terminal consumption for a trigonometric identity in a base and its extension.
#[test]
fn undecidable_values_stay_undecided_unless_approximation_is_consumed() {
    let field = quadratic_base(2, 3);
    let value = undecidable_value(&field);
    let strict = TestContext::strict();
    assert!(value.sign(&strict).unwrap().is_uncertain());
    assert_eq!(
        strict
            .bounded_exact_predicate_pass(|| value.sign(&strict))
            .unwrap(),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
    // u is zero, so the approximate terminal's answer is correct, and its
    // consumption is recorded rather than silently certified.
    let approximate = TestContext::approximate();
    assert_sign(value.sign(&approximate), RealSign::Zero);
    assert!(approximate.approximations() > 0);
    // An extension value u + u*sqrt(2) stays undecided at its retained part.
    let extension = field.extension(field.constant(real(2)).unwrap()).unwrap();
    let lifted = extension.element(value.clone(), value).unwrap();
    assert!(lifted.sign(&strict).unwrap().is_uncertain());
}

/// Check a denested coefficient with an exact zero certificate despite its nonzero storage representation.
#[test]
fn denested_coefficient_certifies_zero_without_a_stored_rational_zero() {
    let field = quadratic_base(2, 3);
    let value = base_value(&field, [denested_zero(), real(0), real(0), real(0)]);
    assert!(!value.is_coefficientwise_stored_zero());
    assert!(value.is_structurally_zero());
    assert_sign(value.sign(&TestContext::strict()), RealSign::Zero);
}

/// Separate hidden zero coefficients from undecidable coefficients and an undecidable squared magnitude.
#[test]
fn extension_signs_combine_exactly_signed_components() {
    let strict = TestContext::strict();
    let field = field_with_dependent_speeds();
    let zero = hidden_zero(&field);
    let extension = field.extension(field.constant(real(2)).unwrap()).unwrap();
    // 0 + 0*sqrt2 with hidden zeros in both parts.
    let both = extension.element(zero.clone(), zero.clone()).unwrap();
    assert_sign(both.sign(&strict), RealSign::Zero);
    // 0 + u*sqrt2: the radical part is undecidable.
    let undecided = extension.element(zero, undecidable_value(&field)).unwrap();
    assert!(undecided.sign(&strict).unwrap().is_uncertain());
    // -c + sqrt(c^2 + u) = 0, but its magnitude -u is undecidable.
    let cube_field = cube_field(&[real(1)], &[real(1)]);
    let c = cube(&cube_field);
    let radicand = c
        .square()
        .unwrap()
        .add(&undecidable_value(&cube_field))
        .unwrap();
    let extension = cube_field.extension(radicand).unwrap();
    let value = extension
        .element(
            c.scale(&real(-1)).unwrap(),
            cube_field.constant(real(1)).unwrap(),
        )
        .unwrap();
    assert!(value.sign(&strict).unwrap().is_uncertain());
}

/// Resolve a small positive separation at the cube root of two with a second source axis and compare cold and warmed bounded passes.
#[test]
fn sign_of_values_needing_deeper_refinement_over_two_axes() {
    let field = support::decided(RecursiveQuadraticField::base(
        vec![cube_root_two(), cube_root_three()],
        constant_tensor(2, real(1)),
        constant_tensor(2, real(1)),
    ))
    .unwrap();
    let c = decided(field.retained_root_value(&cube_root_two())).unwrap();
    // 2^(1/3) - 1.2599210 ~ 5e-8: separated only after deeper refinement.
    let offset = fraction(12_599_210, 10_000_000);
    let expected = strict_sign(&(cube_root_two_real() - &offset)).unwrap();
    let value = c.subtract(&field.constant(offset).unwrap()).unwrap();
    assert_eq!(
        value.bounded_interval_sign(0..=16),
        Classification::Decided(None)
    );
    // A bounded pass over two unwitnessed axes may decline.
    let strict = TestContext::strict();
    assert_sign_or_undecided(
        strict.bounded_exact_predicate_pass(|| value.sign(&strict)),
        expected,
    );
    assert_sign(value.sign(&strict), expected);
    // Later bounded passes, which may reuse the tuple's retained deeper
    // refinement, still agree with the certified sign.
    assert_sign_or_undecided(
        strict.bounded_exact_predicate_pass(|| value.sign(&strict)),
        expected,
    );
}

/// Exercise unresolved retained, radical and magnitude terms and require a receipt when approximation decides the magnitude.
#[test]
fn affine_positive_root_signs_of_undecidable_terms() {
    let strict = TestContext::strict();
    let rank_zero = quadratic_base(2, 3);
    let u = undecidable_value(&rank_zero);
    let two = rank_zero.constant(real(2)).unwrap();
    // u + u*sqrt2: the retained term is undecidable.
    assert!(
        RecursiveQuadraticValue::affine_positive_root_sign(&u, &u, &two, None, None, &strict)
            .unwrap()
            .is_uncertain()
    );
    // 0 + u*sqrt2 over the cube-root tuple: the radical term is undecidable.
    let field = field_with_dependent_speeds();
    let zero = hidden_zero(&field);
    let u = undecidable_value(&field);
    let two = field.constant(real(2)).unwrap();
    assert!(
        RecursiveQuadraticValue::affine_positive_root_sign(&zero, &u, &two, None, None, &strict)
            .unwrap()
            .is_uncertain()
    );
    // -c + sqrt(c^2 + u): opposite separated terms, undecidable magnitude.
    let cube_field = cube_field(&[real(1)], &[real(1)]);
    let c = cube(&cube_field);
    let minus_c = c.scale(&real(-1)).unwrap();
    let one = cube_field.constant(real(1)).unwrap();
    let radicand = c
        .square()
        .unwrap()
        .add(&undecidable_value(&cube_field))
        .unwrap();
    assert!(
        RecursiveQuadraticValue::affine_positive_root_sign(
            &minus_c, &one, &radicand, None, None, &strict,
        )
        .unwrap()
        .is_uncertain()
    );
    let approximate = TestContext::approximate();
    assert_sign(
        RecursiveQuadraticValue::affine_positive_root_sign(
            &minus_c,
            &one,
            &radicand,
            None,
            None,
            &approximate,
        ),
        RealSign::Zero,
    );
    assert_eq!(approximate.approximations(), 1);
    // A bounded pass over witnessed transverse terms still decides.
    let rational = quadratic_base(2, 3);
    let sign = strict
        .bounded_exact_predicate_pass(|| {
            RecursiveQuadraticValue::affine_positive_root_sign(
                &int_value(&rational, [-1, 0, 0, 0]),
                &int_value(&rational, [1, 0, 0, 0]),
                &int_value(&rational, [3, 0, 0, 0]),
                None,
                None,
                &strict,
            )
        })
        .unwrap();
    assert_eq!(sign, Classification::Decided(RealSign::Positive));
}

/// Exercise unresolved inner and outer terms, a recorded approximate zero and bounded separation of a positive control.
#[test]
fn nested_positive_root_affine_signs_of_undecidable_terms() {
    let strict = TestContext::strict();
    let field = quadratic_base(2, 3);
    let u = undecidable_value(&field);
    let two = field.constant(real(2)).unwrap();
    // sqrt2 * (u + u*sqrt2) + u is zero; STRICT cannot decide it.
    assert!(
        RecursiveQuadraticValue::nested_positive_root_affine_sign(
            &u, &u, &two, &u, &two, None, None, None, &strict,
        )
        .unwrap()
        .is_uncertain()
    );
    let approximate = TestContext::approximate();
    assert_sign(
        RecursiveQuadraticValue::nested_positive_root_affine_sign(
            &u,
            &u,
            &two,
            &u,
            &two,
            None,
            None,
            None,
            &approximate,
        ),
        RealSign::Zero,
    );
    assert_eq!(approximate.approximations(), 1);
    // A witnessed transverse value decides inside a bounded pass.
    let one = field.constant(real(1)).unwrap();
    let sign = strict
        .bounded_exact_predicate_pass(|| {
            RecursiveQuadraticValue::nested_positive_root_affine_sign(
                &one, &one, &two, &one, &two, None, None, None, &strict,
            )
        })
        .unwrap();
    assert_eq!(sign, Classification::Decided(RealSign::Positive));
    // Over the cube-root tuple: c + sqrt2 > 0 with an undecidable constant.
    let cube_field = cube_field(&[real(1)], &[real(1)]);
    let c = cube(&cube_field);
    assert!(
        RecursiveQuadraticValue::nested_positive_root_affine_sign(
            &c,
            &cube_field.constant(real(1)).unwrap(),
            &cube_field.constant(real(2)).unwrap(),
            &undecidable_value(&cube_field),
            &cube_field.constant(real(1)).unwrap(),
            None,
            None,
            None,
            &strict,
        )
        .unwrap()
        .is_uncertain()
    );
}

/// Check cancellation of c+√2 against its additive inverse while the selected cubic axis is still used.
#[test]
fn nested_positive_root_affine_signs_of_exact_cancellations() {
    let strict = TestContext::strict();
    // Speeds 2 and 3 over c: sqrt(1) * (c + 1*sqrt2) - (c + sqrt2) = 0.
    let field = cube_field(&[real(2)], &[real(3)]);
    let c = cube(&field);
    let minus_sum = axis_value(
        &field,
        &[real(0), real(-1)],
        &[real(-1)],
        &[real(0)],
        &[real(0)],
    )
    .unwrap();
    assert_sign(
        RecursiveQuadraticValue::nested_positive_root_affine_sign(
            &c,
            &field.constant(real(1)).unwrap(),
            &field.constant(real(2)).unwrap(),
            &minus_sum,
            &field.constant(real(1)).unwrap(),
            None,
            None,
            None,
            &strict,
        ),
        RealSign::Zero,
    );
}

/// Descend a zero norm through two levels and distinguish authored positive, negative and zero values from their conjugate roots.
#[test]
fn projected_zero_replay_follows_magnitudes_down_the_tower() {
    let policy = TestContext::strict();
    // E = F(sqrt(c^2)): g = c on the authored sheet and -c on its conjugate.
    let field = cube_field(&[real(1)], &[real(1)]);
    let c = cube(&field);
    let extension = field.extension(c.square().unwrap()).unwrap();
    let g = generator(&extension);
    let lifted_c = extension.lift(&c).unwrap();
    let g_plus_c = g.add(&lifted_c).unwrap();
    let constant = |value: i64| extension.constant(real(value)).unwrap();
    let c_real = cube_root_two_real();
    let sources = vec![cube_root_two()];
    let mut component = |value: &RecursiveQuadraticValue| value.sign(&policy);
    // With s = a^2 -+ (g + c), a^2 - s = +-(g + c) vanishes on the conjugate
    // sheet, so the full norm of a - sqrt(s) is zero while its authored
    // value is not.
    for (a, s, expected) in [
        // 2 - sqrt(4 - 2c) > 0: opposite terms, positive magnitude 2c.
        (
            2,
            constant(4).subtract(&g_plus_c).unwrap(),
            real(2) - sqrt(real(4) - real(2) * &c_real),
        ),
        // 1 - sqrt(1 + 2c) < 0: opposite terms, negative magnitude -2c.
        (
            1,
            constant(1).add(&g_plus_c).unwrap(),
            real(1) - sqrt(real(1) + real(2) * &c_real),
        ),
    ] {
        let outer = extension.extension(s).unwrap();
        let value = outer.element(constant(a), constant(-1)).unwrap();
        let expected = strict_sign(&expected).unwrap();
        assert_sign(
            value.sign_at_projected_zero(&sources, &policy, &mut component),
            expected,
        );
        assert_sign(value.sign(&policy), expected);
    }
    // Both components zero: z + z*sqrt(2) with z = g - c.
    let z = g.subtract(&lifted_c).unwrap();
    let outer = extension.extension(constant(2)).unwrap();
    let both = outer.element(z.clone(), z).unwrap();
    assert_sign(
        both.sign_at_projected_zero(&sources, &policy, &mut component),
        RealSign::Zero,
    );
    // Inside a bounded pass the components fall back to their own
    // projected-zero certificates.
    let bounded = policy
        .bounded_exact_predicate_pass(|| both.sign_with_projected_zero_fallback(&policy))
        .unwrap();
    assert_eq!(bounded, Classification::Decided(RealSign::Zero));
    // An undecided radical component keeps the replay undecided.
    let mut calls = 0;
    let mut second_undecided = |value: &RecursiveQuadraticValue| {
        calls += 1;
        if calls == 1 {
            value.sign(&policy)
        } else {
            Ok(Classification::Uncertain(UncertaintyReason::Predicate))
        }
    };
    let (_, zero) = hidden_extension_zero();
    assert_eq!(
        zero.sign_at_projected_zero(&sources, &policy, &mut second_undecided)
            .unwrap(),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
}

/// Compare c−4/3 on the selected cube root of two with the opposite sign it
/// would have at the cube root of three. Also replay c through x(x³−2).
#[test]
fn supplied_boxes_must_select_the_values_own_ordered_roots() {
    let field = cube_field(&[real(1)], &[real(1)]);
    let value = cube(&field)
        .subtract(&field.constant(fraction(4, 3)).unwrap())
        .unwrap();
    // 2 < (4/3)^3 = 64/27 < 3.
    let foreign = [cube_root_three()];
    for witnesses in [false, true] {
        assert_eq!(
            value.sign_over_progressively_refined_source_box(&foreign, 0..=64, witnesses),
            Classification::Decided(None)
        );
        assert_eq!(
            value
                .interval_over_source_box(&foreign, None, witnesses)
                .unwrap_err(),
            UncertaintyReason::Unsupported
        );
    }
    for sources in [&foreign[..], &[][..]] {
        assert_sign(
            value.sign_with_nonzero_certificate_over_source_box(sources),
            RealSign::Negative,
        );
    }

    let alternative = selected_root(
        vec![real(0), real(-2), real(0), real(0), real(1)],
        fraction(5, 4),
        fraction(13, 10),
        33,
    )
    .expect("the quartic has one root in the cubic isolator");
    assert_eq!(
        value.sign_over_source_box(&[alternative]),
        Classification::Decided(Some(RealSign::Negative))
    );
    let tuple = vec![cube_root_two(), cube_root_three()];
    let two_axis = support::decided(RecursiveQuadraticField::base(
        tuple.clone(),
        constant_tensor(2, real(1)),
        constant_tensor(2, real(1)),
    ))
    .unwrap();
    let constant = two_axis.constant(real(1)).unwrap();
    let mut swapped = tuple.clone();
    swapped.reverse();
    assert_eq!(
        constant
            .interval_over_source_box(&swapped, None, true)
            .unwrap_err(),
        UncertaintyReason::Unsupported
    );
    assert_encloses(
        &constant
            .interval_over_source_box(&tuple, None, true)
            .unwrap(),
        &real(1),
    );
    let (_, zero) = hidden_extension_zero();
    assert_eq!(
        zero.sign_at_projected_zero(&foreign, &TestContext::strict(), &mut |_| -> Result<
            _,
            TestError,
        > {
            panic!("a foreign tuple cannot justify replaying the projected norm")
        })
        .unwrap(),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    );
}

/// A point at one cannot certify x−1=0 for the selected cube root of two.
/// Check the exact test authority before it evaluates a stale point witness.
#[test]
fn fixture_root_query_replays_a_point_before_substitution() {
    let mut stale = cube_root_two();
    stale.interval.exact_root = Some(real(1));
    let context = TestContext::strict();
    assert!(
        context
            .univariate_sign_at_root(&[real(-1), real(1)], &stale)
            .unwrap()
            .is_uncertain()
    );
    assert_sign(
        context.univariate_sign_at_root(&[real(-1), real(1)], &cube_root_two()),
        RealSign::Positive,
    );
}

/// A scalar stored over 8,192 singleton axes has only one coefficient.
/// Replaying a cold or cached witness must fit the ordinary test stack.
#[test]
fn singleton_axis_replay() {
    let rank = 8192;
    let root = AlgebraicRootRepresentation::from_exact_value(&real(2)).unwrap();
    let field = decided(RecursiveQuadraticField::base(
        vec![root; rank],
        constant_tensor(rank, real(2)),
        constant_tensor(rank, real(3)),
    ))
    .unwrap();
    let value = field.constant(real(-7)).unwrap();
    assert_real_eq(&value.compute_exact_real_witness().unwrap(), &real(-7));
    assert_value(&value, &real(-7));
    assert_eq!(value.cached_real_witness(), Some(&real(-7)));
}

/// A cancelled proof cannot publish a structural zero, a compact affine
/// sign or a nested sum. No approximate terminal may be consumed.
#[test]
fn cancelled_quadratic_shortcuts() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let field = quadratic_base(2, 3);
    let zero = field.constant(real(0)).unwrap();
    let one = field.constant(real(1)).unwrap();
    for policy in [TestContext::strict(), TestContext::approximate()] {
        let query = || {
            [
                zero.bounded_or_exact_real_witness_sign(),
                one.bounded_interval_sign(1..=1),
                one.exact_real_witness_sign_through(-128),
                RecursiveQuadraticValue::affine_positive_root_sign(
                    &one, &one, &one, None, None, &policy,
                )
                .unwrap()
                .map(Some),
                RecursiveQuadraticValue::nested_positive_root_affine_sign(
                    &one, &one, &one, &one, &one, None, None, None, &policy,
                )
                .unwrap()
                .map(Some),
            ]
        };
        let token = CancellationToken::new();
        token.cancel();
        let attempt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                query(),
                [Classification::Uncertain(UncertaintyReason::BudgetExhausted); 5]
            );
        });
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        let positive = Classification::Decided(Some(RealSign::Positive));
        assert_eq!(
            query(),
            [
                Classification::Decided(Some(RealSign::Zero)),
                Classification::Decided(None),
                positive,
                positive,
                positive
            ]
        );
        assert_eq!(policy.approximations(), 0);
    }
}

/// c(2√2−√8) vanishes exactly at c = ∛2. Its strict component proof
/// must precede a terminal zero and any refused root query must stop the sum.
#[test]
fn affine_replays_before_approximation() {
    let field = field_with_dependent_speeds();
    let zero = hidden_zero(&field).multiply(&cube(&field)).unwrap();
    let one = field.constant(real(1)).unwrap();
    let stored = field.constant(real(0)).unwrap();
    for nested in [false, true] {
        let query = |ctx| {
            if nested {
                RecursiveQuadraticValue::nested_positive_root_affine_sign(
                    &zero, &stored, &one, &one, &one, None, None, None, ctx,
                )
            } else {
                RecursiveQuadraticValue::affine_positive_root_sign(
                    &zero, &stored, &one, None, None, ctx,
                )
            }
        };
        let blocked = TestContext::approximate().with_authority(RootAuthority::StorageUnavailable);
        assert_eq!(
            query(&blocked).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert!(blocked.root_queries() > 0);
        assert_eq!(blocked.approximations(), 0);
        let exact = TestContext::approximate();
        assert_sign(
            query(&exact),
            if nested {
                RealSign::Positive
            } else {
                RealSign::Zero
            },
        );
        assert_eq!(exact.approximations(), 0);
    }
}

/// c(2√2−√8) + 2⁻²⁰⁴⁸ is positive. The outer scale 2²⁰⁴⁸
/// makes it one, so subtraction of 1/2 must leave a positive sign.
#[test]
fn nested_scaling_preserves_inner_sign() {
    let field = field_with_dependent_speeds();
    let zero = hidden_zero(&field).multiply(&cube(&field)).unwrap();
    let tiny = field.constant(real(2).powi_i64(-2048).unwrap()).unwrap();
    let retained = zero.add(&tiny).unwrap();
    let one = field.constant(real(1)).unwrap();
    let outer = field.constant(real(2).powi_i64(4096).unwrap()).unwrap();
    let stored = field.constant(real(0)).unwrap();
    let offset = field.constant(fraction(-1, 2)).unwrap();
    for policy in [TestContext::strict(), TestContext::approximate()] {
        assert_sign(
            RecursiveQuadraticValue::nested_positive_root_affine_sign(
                &retained, &stored, &one, &offset, &outer, None, None, None, &policy,
            ),
            RealSign::Positive,
        );
        assert_eq!(policy.approximations(), 0);
    }
}

/// The strict inner query cannot prove the trigonometric zero. Its
/// complete sum with ±1 separates before the approximate terminal.
#[test]
fn nested_terminal_tests_the_complete_sum() {
    let field = quadratic_base(2, 3);
    let u = undecidable_value(&field);
    let one = field.constant(real(1)).unwrap();
    let context = TestContext::approximate();
    for (n, expected) in [(-1, RealSign::Negative), (1, RealSign::Positive)] {
        let constant = field.constant(real(n)).unwrap();
        assert_sign(
            RecursiveQuadraticValue::nested_positive_root_affine_sign(
                &u, &u, &one, &constant, &one, None, None, None, &context,
            ),
            expected,
        );
        assert_eq!(context.approximations(), 0);
    }
}

/// Compact radical sums each need one scalar replay. Comparing ∛2
/// with √2 instead separates on the second bisection without a norm.
#[cfg(feature = "dispatch-trace")]
#[test]
fn quadratic_sign_dispatch() {
    use hyperreal::dispatch_trace as trace;
    let field = quadratic_base(2, 3);
    let one = field.constant(real(1)).unwrap();
    let two = field.constant(real(2)).unwrap();
    let strict = TestContext::strict();
    let permitted = TestContext::approximate();
    trace::reset();
    assert_sign(
        trace::with_recording(|| {
            RecursiveQuadraticValue::affine_positive_root_sign(
                &one, &one, &two, None, None, &strict,
            )
        }),
        RealSign::Positive,
    );
    let affine = trace::take_trace();
    assert_eq!(
        affine.path_count(
            "hypersolve",
            "recursive-affine-positive-root-sign",
            "compact-real-witness"
        ),
        1
    );
    assert_eq!(affine.operation_count("real", "mul"), 1);
    trace::reset();
    assert_sign(
        trace::with_recording(|| {
            RecursiveQuadraticValue::nested_positive_root_affine_sign(
                &one, &one, &two, &one, &two, None, None, None, &permitted,
            )
        }),
        RealSign::Positive,
    );
    let nested = trace::take_trace();
    assert_eq!(
        nested.path_count(
            "hypersolve",
            "recursive-nested-positive-root-sign",
            "factored-compact-real"
        ),
        1
    );
    assert_eq!(nested.operation_count("real", "mul"), 2);
    assert_eq!(permitted.approximations(), 0);
    let base = cube_field(&[real(1)], &[real(1)]);
    let c = cube(&base);
    let minus = base.constant(real(-1)).unwrap();
    let positive = base.constant(real(2)).unwrap();
    trace::reset();
    assert_sign(
        trace::with_recording(|| {
            RecursiveQuadraticValue::affine_positive_root_sign(
                &c, &minus, &positive, None, None, &strict,
            )
        }),
        RealSign::Negative,
    );
    let interval = trace::take_trace();
    assert_eq!(
        interval.path_count(
            "hypersolve",
            "recursive-affine-positive-root-sign",
            "combined-interval"
        ),
        1
    );
    assert_eq!(
        interval.path_count("hypersolve", "represented-root-refinement", "advance"),
        2
    );
    assert_eq!(interval.path_count("real", "mul", "exact-rational"), 12);
}

/// A selected cubic root is irrational. Its difference from a nearby
/// dyadic has nonzero norm, even if 512 bisections cannot separate it.
/// The zero-specific fallback needs a certified norm before sheet replay.
#[test]
fn projected_norm_requires_certification() {
    let reference = cube_field(&[real(2)], &[real(3)]);
    let refined = base_arc(&reference).source_box(640).unwrap();
    let lower = &refined[0].interval.lower;
    assert_real_lt(&(lower * lower * lower), &real(2));
    let field = cube_field(&[real(2)], &[real(3)]);
    let value = cube(&field)
        .subtract(&field.constant(lower.clone()).unwrap())
        .unwrap();
    let context = TestContext::approximate().with_authority(RootAuthority::Undecided);
    let proof = value.sign_with_projected_zero_fallback(&context).unwrap();
    assert_eq!(
        proof,
        Classification::Uncertain(UncertaintyReason::RealSign)
    );
    assert_eq!(context.approximations(), 0);
    assert_sign(value.sign(&TestContext::strict()), RealSign::Positive);
}

/// Component signs select the authored sheet. Both callbacks see a
/// strict pass, and terminal permission returns to the caller afterward.
#[test]
fn projected_zero_callbacks_are_strict() {
    use hypersolve::ApproximationPolicy;
    let (_, zero) = hidden_extension_zero();
    let context = TestContext::approximate();
    let mut calls = 0;
    let result = zero.sign_at_projected_zero(&[cube_root_two()], &context, &mut |term| {
        assert!(!context.permits_approximate_512());
        calls += 1;
        term.sign(&context)
    });
    assert_sign(result, RealSign::Zero);
    assert_eq!(calls, 2);
    assert!(context.permits_approximate_512());
    assert_eq!(context.approximations(), 0);
    assert_sign(
        zero.sign_with_projected_zero_fallback(&context),
        RealSign::Zero,
    );
    assert_eq!(context.approximations(), 0);
}
