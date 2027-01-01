//! Foreign-base embeddings, base-preserving rebases, ordered-field
//! arithmetic and polynomial projection over recursive quadratic fields.
//!
//! Every mapped value is checked against an independently built `Real`
//! closed form, an exact algebraic identity (such as `root^2 == radicand`),
//! or a certified enclosure of the closed form.

/// Shared source-root fixtures, policy contexts and closed-form comparison helpers.
#[path = "support/recursive_quadratic.rs"]
#[allow(dead_code)]
mod support;

/// Independent dense tensor evaluation at an exact source and free parameter.
#[path = "support/represented_roots.rs"]
mod represented_roots;

use std::cmp::Ordering;
use triomphe::Arc;

use hyperreal::{Real, RealSign};
use hypersolve::classification::{Classification, UncertaintyReason};
use hypersolve::recursive_quadratic_field::*;
use hypersolve::{
    DenseTensorPolynomial, OrderedFieldPolynomialContext, OrderedFieldRootIsolationConfig,
    OrderedFieldRootIsolationStatus, RealInterval, SelectedAlgebraContext,
    isolate_ordered_field_polynomial_roots, ordered_field_sign_at_selected_root,
};
use support::*;

/// Retain the positive square root of two as the sole axis with squared speeds 2 and 3.
fn sqrt_two_base() -> RecursiveQuadraticField {
    support::decided(RecursiveQuadraticField::base(
        vec![sqrt_two_root()],
        constant_tensor(1, real(2)),
        constant_tensor(1, real(3)),
    ))
    .unwrap()
}

/// Adjoin the positive square root of one plus the selected axis to the fixture base.
fn sqrt_two_tower() -> (RecursiveQuadraticField, RecursiveQuadraticField) {
    let base = sqrt_two_base();
    let x = decided(base.retained_root_value(&sqrt_two_root())).unwrap();
    let radicand = x.add(&base.constant(real(1)).unwrap()).unwrap();
    let extension = base.extension(radicand).unwrap();
    (base, extension)
}

/// A rank-two base over `(2^(1/3), sqrt2)`.
fn pair_base(
    first: DenseTensorPolynomial,
    second: DenseTensorPolynomial,
) -> RecursiveQuadraticField {
    support::decided(RecursiveQuadraticField::base(
        vec![cube_root_two(), sqrt_two_root()],
        first,
        second,
    ))
    .unwrap()
}

/// A rank-one base over `c = 2^(1/3)` with the given squared-speed polynomials.
fn cube_field(first: &[Real], second: &[Real]) -> RecursiveQuadraticField {
    support::decided(RecursiveQuadraticField::base(
        vec![cube_root_two()],
        axis_tensor(first),
        axis_tensor(second),
    ))
    .unwrap()
}

/// `x*sqrt(A) + sqrt(B) + sqrt(A)*sqrt(B)` over `sqrt_two_base()`, whose
/// closed form is `2 + sqrt3 + sqrt6`.
fn mixed_value(base: &RecursiveQuadraticField) -> RecursiveQuadraticValue {
    axis_value(
        base,
        &[real(0)],
        &[real(0), real(1)],
        &[real(1)],
        &[real(1)],
    )
    .unwrap()
}

/// Independent value of the mixed expression at the selected positive roots.
fn mixed_closed_form() -> Real {
    real(2) + root_of(3) + root_of(6)
}

/// Copy two already ordered endpoints into a closed interval for the root query.
fn enclosure(lower: &Real, upper: &Real) -> RealInterval {
    RealInterval {
        lower: lower.clone(),
        upper: upper.clone(),
    }
}

/// Map both speed roots and the original generator into the enlarged tuple and compare a mixed value to its closed form.
#[test]
fn foreign_embeddings_scale_constant_speeds_and_adjoin_generators() {
    let policy = TestContext::strict();
    let (source_base, source) = sqrt_two_tower();
    let target = pair_base(constant_tensor(2, real(8)), constant_tensor(2, real(3)));
    let Classification::Decided(Some((joined, embedding))) =
        recursive_embed_foreign_field(&source, vec![1], target.clone(), &policy).unwrap()
    else {
        panic!("the source tower embeds");
    };
    assert!(Arc::ptr_eq(&base_arc(&joined), &base_arc(&target)));
    assert_eq!(joined.extension_depth(), 1);
    assert_eq!(embedding.axes(), vec![1]);
    assert_eq!(embedding.extensions().len(), 1);
    // sqrt(2) = sqrt(1/4) * sqrt(8) and sqrt(3) = sqrt(3/8) * sqrt(8).
    assert_value(embedding.first_root(), &root_of(2));
    assert_value(embedding.second_root(), &root_of(3));

    let value = source
        .element(
            mixed_value(&source_base),
            source_base.constant(real(3)).unwrap(),
        )
        .unwrap();
    let expected = mixed_closed_form() + real(3) * Tower::first_closed_form();
    assert_value(&value, &expected);
    let mapped = embedding.value(&value, &joined).unwrap();
    assert!(mapped.field().same_field(&joined));
    assert_value(&mapped, &expected);
    let polynomial = embedding
        .base_polynomial(&axis_tensor(&[real(1), real(1)]))
        .unwrap();
    assert_value(&polynomial, &(real(1) + root_of(2)));

    // Values outside the embedded source are refused.
    assert!(matches!(
        embedding.value(&int_value(&quadratic_base(2, 3), [1, 0, 0, 0]), &joined),
        Err(UncertaintyReason::Unsupported)
    ));
    let (_, other) = sqrt_two_tower();
    assert!(matches!(
        embedding.value(&generator(&other), &joined),
        Err(UncertaintyReason::Unsupported)
    ));
}

/// Require the image of the positive root of one plus the shared axis to reuse the existing target extension.
#[test]
fn foreign_embeddings_reuse_an_existing_equal_generator() {
    let policy = TestContext::strict();
    let (_, source) = sqrt_two_tower();
    let target = pair_base(constant_tensor(2, real(2)), constant_tensor(2, real(3)));
    let y = decided(target.retained_root_value(&sqrt_two_root())).unwrap();
    let existing = target
        .extension(y.add(&target.constant(real(1)).unwrap()).unwrap())
        .unwrap();
    let Classification::Decided(Some((joined, embedding))) =
        recursive_embed_foreign_field(&source, vec![1], existing.clone(), &policy).unwrap()
    else {
        panic!("the source tower embeds");
    };
    assert!(joined.same_field(&existing));
    assert!(Arc::ptr_eq(
        embedding.extensions()[0].target(),
        &extension_arc(&existing)
    ));
    let image = embedding.value(&generator(&source), &joined).unwrap();
    assert!(
        image
            .subtract(&generator(&existing))
            .unwrap()
            .is_structurally_zero()
    );
}

/// Cancel twice the square root of two against the square root of eight before deciding generator identity.
#[test]
fn foreign_embeddings_prove_equal_generators_stored_differently() {
    let policy = TestContext::strict();
    // Source over c = 2^(1/3) with sqrt(1 + c); speeds 2 and 8.
    let source_base = support::decided(RecursiveQuadraticField::base(
        vec![cube_root_two()],
        constant_tensor(1, real(2)),
        constant_tensor(1, real(8)),
    ))
    .unwrap();
    let c = decided(source_base.retained_root_value(&cube_root_two())).unwrap();
    let source = source_base
        .extension(c.add(&source_base.constant(real(1)).unwrap()).unwrap())
        .unwrap();
    // The target already holds sqrt(1 + c + 2*sqrt2 - sqrt8) = sqrt(1 + c).
    let target = support::decided(RecursiveQuadraticField::base(
        vec![cube_root_two()],
        constant_tensor(1, real(2)),
        constant_tensor(1, real(8)),
    ))
    .unwrap();
    let disguised = axis_value(
        &target,
        &[real(1), real(1)],
        &[real(2)],
        &[real(-1)],
        &[real(0)],
    )
    .unwrap();
    let existing = target.extension(disguised).unwrap();
    let Classification::Decided(Some((joined, embedding))) =
        recursive_embed_foreign_field(&source, vec![0], existing.clone(), &policy).unwrap()
    else {
        panic!("the source tower embeds");
    };
    assert!(joined.same_field(&existing));
    assert!(Arc::ptr_eq(
        embedding.extensions()[0].target(),
        &extension_arc(&existing)
    ));
}

/// Keep the existing square root of five and verify the independently adjoined source generator.
#[test]
fn foreign_embeddings_adjoin_generators_distinct_from_existing_ones() {
    let policy = TestContext::strict();
    let (_, source) = sqrt_two_tower();
    let target = pair_base(constant_tensor(2, real(2)), constant_tensor(2, real(3)));
    let existing = target.extension(target.constant(real(5)).unwrap()).unwrap();
    let Classification::Decided(Some((joined, embedding))) =
        recursive_embed_foreign_field(&source, vec![1], existing.clone(), &policy).unwrap()
    else {
        panic!("the source tower embeds");
    };
    assert_eq!(joined.extension_depth(), 2);
    let image = embedding.value(&generator(&source), &joined).unwrap();
    assert_value(&image, &Tower::first_closed_form());
    let preserved = joined.lift(&generator(&existing)).unwrap();
    assert_value(&preserved, &root_of(5));
}

/// Embed the positive square root of a polynomial square and a constant radical without growing the target tower.
#[test]
fn foreign_embeddings_select_polynomial_and_constant_roots() {
    let policy = TestContext::strict();
    // Source speeds (1 + c)^2 and 2; target speeds 1 + c^2 and c share no
    // positive scale with them.
    let source = cube_field(&[real(1), real(2), real(1)], &[real(2)]);
    let target = cube_field(&[real(1), real(0), real(1)], &[real(0), real(1)]);
    let Classification::Decided(Some((joined, embedding))) =
        recursive_embed_foreign_field(&source, vec![0], target.clone(), &policy).unwrap()
    else {
        panic!("the source base embeds");
    };
    assert!(joined.same_field(&target));
    let c = cube_root_two_real();
    // first_root = 1 + c: its square is the source speed and it is positive.
    let speed = recursive_quadratic_rational_value(
        &base_arc(&target),
        axis_tensor(&[real(1), real(2), real(1)]),
    )
    .unwrap();
    assert!(
        embedding
            .first_root()
            .square()
            .unwrap()
            .subtract(&speed)
            .unwrap()
            .is_structurally_zero()
    );
    assert_encloses(
        &embedding.first_root().interval(16, None).unwrap(),
        &(real(1) + &c),
    );
    assert_value(embedding.second_root(), &root_of(2));
    // sqrt(A) + sqrt(B) maps to (1 + c) + sqrt2.
    let value = axis_value(&source, &[real(0)], &[real(1)], &[real(1)], &[real(0)]).unwrap();
    let mapped = embedding.value(&value, &joined).unwrap();
    assert_encloses(
        &mapped.interval(16, None).unwrap(),
        &(real(1) + &c + root_of(2)),
    );
}

/// Adjoin the square root of the cubic axis once and reuse it for a second speed with four times the radicand.
#[test]
fn foreign_embeddings_adjoin_irrational_speed_roots_and_reuse_prior_ones() {
    let policy = TestContext::strict();
    // Source speeds c and 4c; target speeds 1 + c^2 and c^2.
    let source = cube_field(&[real(0), real(1)], &[real(0), real(4)]);
    let target = cube_field(&[real(1), real(0), real(1)], &[real(0), real(0), real(1)]);
    let Classification::Decided(Some((joined, embedding))) =
        recursive_embed_foreign_field(&source, vec![0], target.clone(), &policy).unwrap()
    else {
        panic!("the source base embeds");
    };
    // sqrt(c) is adjoined once; sqrt(4c) = 2*sqrt(c) reuses it.
    assert_eq!(joined.extension_depth(), 1);
    let c = joined.lift(&cube(&target)).unwrap();
    let first = joined.lift(embedding.first_root()).unwrap();
    let second = joined.lift(embedding.second_root()).unwrap();
    assert!(
        first
            .square()
            .unwrap()
            .subtract(&c)
            .unwrap()
            .is_structurally_zero()
    );
    assert!(
        second
            .subtract(&first.scale(&real(2)).unwrap())
            .unwrap()
            .is_structurally_zero()
    );
    assert_encloses(
        &first.interval(16, None).unwrap(),
        &sqrt(cube_root_two_real()),
    );

    // A field that already holds sqrt(c) reuses its authored generator.
    let existing = target.extension(cube(&target)).unwrap();
    let Classification::Decided(Some((reused, _))) =
        recursive_embed_foreign_field(&source, vec![0], existing.clone(), &policy).unwrap()
    else {
        panic!("the source base embeds");
    };
    assert!(reused.same_field(&existing));
}

/// Retrieve the selected real cube root of two from a fixture that retains that axis.
fn cube(field: &RecursiveQuadraticField) -> RecursiveQuadraticValue {
    decided(field.retained_root_value(&cube_root_two())).unwrap()
}

/// Distinguish the invariant error for a negative radicand from absence for an invalid axis map.
#[test]
fn foreign_embeddings_reject_negative_speeds_and_malformed_axes() {
    let policy = TestContext::strict();
    // -c has no positive square root.
    let source = cube_field(&[real(0), real(-1)], &[real(1)]);
    let target = cube_field(&[real(1), real(0), real(1)], &[real(0), real(0), real(1)]);
    assert!(matches!(
        recursive_embed_foreign_field(&source, vec![0], target.clone(), &policy),
        Err(TestError::Field(_))
    ));
    // An axis map whose length differs from the source rank, and one that
    // names an axis outside the target tuple.
    let positive = cube_field(&[real(1)], &[real(1)]);
    assert!(matches!(
        recursive_embed_foreign_field(&positive, vec![], target.clone(), &policy).unwrap(),
        Classification::Decided(None)
    ));
    assert!(matches!(
        recursive_embed_foreign_field(&positive, vec![3], target.clone(), &policy).unwrap(),
        Classification::Decided(None)
    ));
}

/// Drop precisely the terms containing the zero speed radical when evaluating the mapped expression.
#[test]
fn foreign_embeddings_map_a_zero_speed_to_zero() {
    let policy = TestContext::strict();
    let source = quadratic_base(0, 3);
    let target = quadratic_base(2, 3);
    let Classification::Decided(Some((joined, embedding))) =
        recursive_embed_foreign_field(&source, Vec::new(), target.clone(), &policy).unwrap()
    else {
        panic!("the source base embeds");
    };
    assert!(joined.same_field(&target));
    assert!(embedding.first_root().is_coefficientwise_stored_zero());
    assert_value(embedding.second_root(), &root_of(3));
    let mapped = embedding
        .value(&int_value(&source, [1, 5, 1, 7]), &joined)
        .unwrap();
    assert_value(&mapped, &(real(1) + root_of(3)));
}

/// Check the positive scaling identities for both an earlier foreign root and a native speed root.
#[test]
fn foreign_base_roots_scale_prior_generators() {
    let policy = TestContext::strict();
    let target = cube_field(&[real(1), real(0), real(1)], &[real(0), real(0), real(1)]);
    let base = base_arc(&target);
    let prior_polynomial = axis_tensor(&[real(0), real(1)]);
    let (field, prior) =
        decided(target.speed_root(&prior_polynomial, None, &policy).unwrap()).unwrap();
    let (same, root) = decided(
        field
            .speed_root(&axis_tensor(&[real(0), real(9)]), Some(&prior), &policy)
            .unwrap(),
    )
    .unwrap();
    assert!(same.same_field(&field));
    assert!(
        root.value()
            .subtract(&prior.value().scale(&real(3)).unwrap())
            .unwrap()
            .is_structurally_zero()
    );
    // A constant multiple of a target speed reuses that base generator.
    let (_, scaled) = decided(
        target
            .speed_root(&axis_tensor(&[real(4), real(0), real(4)]), None, &policy)
            .unwrap(),
    )
    .unwrap();
    let scaled = scaled.value();
    let generator = decided(recursive_quadratic_base_generator(&base, true));
    assert!(
        scaled
            .subtract(&generator.scale(&real(2)).unwrap())
            .unwrap()
            .is_structurally_zero()
    );
}

/// A base-only rebase validates its axis map before reporting success.
/// The valid map must also transport the original dense value into the enlarged tuple.
#[test]
fn base_only_rebase_checks_axes_before_publishing_a_field() {
    let source = sqrt_two_base();
    let target = pair_base(constant_tensor(2, real(2)), constant_tensor(2, real(3)));
    for invalid in [&[][..], &[2], &[usize::MAX]] {
        assert!(
            decided(source.rebase(base_arc(&target), invalid.to_vec())).is_none(),
            "invalid axis map {invalid:?}"
        );
    }
    let (rebased, map) = decided(source.rebase(base_arc(&target), vec![1])).unwrap();
    assert!(rebased.same_field(&target));
    assert!(map.extensions().is_empty());
    let mapped = map.value(&mixed_value(&source)).unwrap();
    assert!(mapped.field().same_field(&rebased));
    assert_value(&mapped, &mixed_closed_form());
}

/// Map a radical extension into the second axis of a larger tuple and reject missing generator maps or unrelated sources.
#[test]
fn base_preserving_rebases_carry_values_into_a_larger_tuple() {
    let (source_base, source) = sqrt_two_tower();
    let target = pair_base(constant_tensor(2, real(2)), constant_tensor(2, real(3)));
    let (rebased, map) = decided(source.rebase(base_arc(&target), vec![1])).unwrap();
    assert!(Arc::ptr_eq(map.source_base(), &base_arc(&source_base)));
    assert!(Arc::ptr_eq(&base_arc(&rebased), &base_arc(&target)));
    assert_eq!(map.extensions().len(), 1);
    let value = source
        .element(
            mixed_value(&source_base),
            source_base.constant(real(3)).unwrap(),
        )
        .unwrap();
    let mapped = map.value(&value).unwrap();
    assert!(mapped.field().same_field(&rebased));
    assert_value(
        &mapped,
        &(mixed_closed_form() + real(3) * Tower::first_closed_form()),
    );

    assert!(decided(source.rebase(base_arc(&target), vec![0, 1])).is_none());
    let foreign = int_value(&quadratic_base(2, 3), [1, 0, 0, 0]);
    assert!(matches!(
        map.value(&foreign),
        Err(UncertaintyReason::Unsupported)
    ));
    let (_, base_only) = decided(source_base.rebase(base_arc(&target), vec![1])).unwrap();
    assert!(matches!(
        base_only.value(&value),
        Err(UncertaintyReason::Unsupported)
    ));
}

/// Use the fixture field as the coefficient domain for strict ordered-field queries.
fn ordered_context(
    field: &RecursiveQuadraticField,
) -> RecursiveQuadraticOrderedFieldContext<TestContext> {
    RecursiveQuadraticOrderedFieldContext {
        field: field.clone(),
        policy: TestContext::strict(),
    }
}

/// Check closed-form tower arithmetic, foreign-field errors, sign decisions, scale normalization and the bounded remainder allowance.
#[test]
fn ordered_field_context_arithmetic_is_exact_and_typed() {
    let tower = Tower::new();
    let mut context = ordered_context(&tower.first);
    let g = generator(&tower.first);
    let three_halves = context.constant(&fraction(3, 2)).unwrap();
    assert_value(&three_halves, &fraction(3, 2));
    let g_closed = Tower::first_closed_form();
    assert_value(
        &context.add(&g, &three_halves).unwrap(),
        &(&g_closed + fraction(3, 2)),
    );
    assert_value(
        &context.multiply(&g, &three_halves).unwrap(),
        &(&g_closed * fraction(3, 2)),
    );
    assert_value(
        &context.scale(&g, &real(-4)).unwrap(),
        &(&g_closed * real(-4)),
    );
    let foreign = generator(&Tower::new().first);
    assert!(matches!(
        context.add(&g, &foreign),
        Err(RecursiveQuadraticOrderedFieldError::Context(
            TestError::Field(_)
        ))
    ));
    assert!(matches!(
        context.multiply(&g, &foreign),
        Err(RecursiveQuadraticOrderedFieldError::Context(
            TestError::Field(_)
        ))
    ));
    // Signs: g ~ 1.5538 lies between 3/2 and 8/5.
    let below = g.subtract(&three_halves).unwrap();
    let above = g
        .subtract(&context.constant(&fraction(8, 5)).unwrap())
        .unwrap();
    assert_eq!(
        strict_sign(&(&g_closed - fraction(3, 2))),
        Some(RealSign::Positive)
    );
    assert_eq!(
        strict_sign(&(&g_closed - fraction(8, 5))),
        Some(RealSign::Negative)
    );
    assert_eq!(context.sign(&below).unwrap(), Ordering::Greater);
    assert_eq!(context.sign(&above).unwrap(), Ordering::Less);
    let zero = context.constant(&Real::zero()).unwrap();
    assert_eq!(context.sign(&zero).unwrap(), Ordering::Equal);
    assert_eq!(
        context.sign_if_separated(&zero).unwrap(),
        Some(Ordering::Equal)
    );
    assert_eq!(
        context.sign_if_separated(&below).unwrap(),
        Some(Ordering::Greater)
    );
    assert_eq!(
        context.sign_if_separated(&above).unwrap(),
        Some(Ordering::Less)
    );
    // Normalization removes the common positive factor 2.
    let mut coefficients = vec![
        g.scale(&real(6)).unwrap(),
        context.constant(&real(4)).unwrap(),
    ];
    context.normalize_positive_scale(&mut coefficients).unwrap();
    assert_value(&coefficients[0], &(&g_closed * real(3)));
    assert_value(&coefficients[1], &real(2));
    // Only a bounded pass limits remainder eliminations.
    assert_eq!(context.remainder_elimination_budget(), None);
    let policy = TestContext::strict();
    let bounded = RecursiveQuadraticOrderedFieldContext {
        field: tower.first.clone(),
        policy,
    };
    let budget = bounded
        .policy
        .bounded_exact_predicate_pass(|| bounded.remainder_elimination_budget());
    assert_eq!(budget, Some(10));
}

/// Require a typed uncertain sign when the coefficient has no decided sign.
#[test]
fn ordered_field_context_reports_undecidable_coefficients() {
    let field = quadratic_base(2, 3);
    let mut context = ordered_context(&field);
    let undecided = base_value(&field, [undecidable_zero(), real(0), real(0), real(0)]);
    assert!(matches!(
        context.sign(&undecided),
        Err(RecursiveQuadraticOrderedFieldError::Uncertain(reason)) if !reason.is_resource_failure()
    ));
}

/// A stored zero and a separated positive constant are cheap to order even
/// with zero work units. Once a charge is refused, neither sign interface
/// may publish that ordering. The same values remain usable on retry.
#[test]
fn refused_ordered_field_coefficient_signs_remain_retryable() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let field = quadratic_base(2, 3);
    let mut context = ordered_context(&field);
    for (scalar, order) in [(0, Ordering::Equal), (3, Ordering::Greater)] {
        let value = field.constant(real(scalar)).unwrap();
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert!(matches!(
                context.sign(&value),
                Err(RecursiveQuadraticOrderedFieldError::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
            assert!(matches!(
                context.sign_if_separated(&value),
                Err(RecursiveQuadraticOrderedFieldError::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        with_budget(WorkBudget::ZERO, || {
            assert_eq!(context.sign(&value).unwrap(), order);
            assert_eq!(context.sign_if_separated(&value).unwrap(), Some(order));
        })
        .result
        .unwrap();
    }
}

/// Compare the selected fourth root against two rational bounds and check both signed roots against the isolated intervals.
#[test]
fn ordered_field_selected_root_queries_over_a_tower() {
    let tower = Tower::new();
    let mut context = ordered_context(&tower.first);
    let g = generator(&tower.first);
    let zero = tower.first.constant(Real::zero()).unwrap();
    let one = tower.first.constant(Real::one()).unwrap();
    // t^2 - g has the roots +-g2 with g2 = (1 + sqrt2)^(1/4) ~ 1.2465.
    let defining = vec![g.scale(&real(-1)).unwrap(), zero.clone(), one.clone()];
    let interval = hypersolve::IsolatedRootInterval {
        lower: real(1),
        upper: real(2),
        exact_root: None,
        distinct_root_count: 1,
    };
    let g2 = Tower::second_closed_form();
    for (offset, closed_sign, expected) in [
        (fraction(5, 4), RealSign::Negative, Ordering::Less),
        (fraction(6, 5), RealSign::Positive, Ordering::Greater),
    ] {
        assert_eq!(strict_sign(&(&g2 - &offset)), Some(closed_sign));
        let predicate = vec![tower.first.constant(-offset).unwrap(), one.clone()];
        assert_eq!(
            ordered_field_sign_at_selected_root(&defining, &predicate, &interval, &mut context)
                .unwrap(),
            Some(expected)
        );
    }
    let report = isolate_ordered_field_polynomial_roots(
        defining,
        &real(-2),
        &real(2),
        OrderedFieldRootIsolationConfig::default(),
        &mut context,
    )
    .unwrap();
    assert_eq!(report.status, OrderedFieldRootIsolationStatus::Isolated);
    assert_eq!(report.intervals.len(), 2);
    let mut roots = [-g2.clone(), g2];
    roots.sort_by(|left, right| {
        if strict_sign(&(left - right)) == Some(RealSign::Negative) {
            Ordering::Less
        } else {
            Ordering::Greater
        }
    });
    for (interval, root) in report.intervals.iter().zip(&roots) {
        assert_encloses(&enclosure(&interval.lower, &interval.upper), root);
    }
}

/// A lone speed radical can vanish at the selected tuple. Its multiple then
/// vanishes at every free parameter, including values where the multiplier is nonzero.
#[test]
fn projection_retains_zeros_of_a_lone_speed_radical() {
    for (first, second, term) in [(0, 3, 1), (2, 0, 2), (0, 3, 3), (2, 0, 3)] {
        let field = quadratic_base(first, second);
        let mut parts = [0; 4];
        parts[term] = 1;
        let coefficient = int_value(&field, parts);
        let (_, projected) = recursive_quadratic_polynomial_projection(&[
            coefficient.scale(&real(-2)).unwrap(),
            coefficient,
        ])
        .unwrap();
        assert!(
            projected
                .coefficients()
                .iter()
                .all(|c| strict_sign(c) == Some(RealSign::Zero))
        );
    }
    // The radicand c³ - 2 vanishes only after applying the selected cubic relation.
    let field = cube_field(&[real(-2), real(0), real(0), real(1)], &[real(3)]);
    let speed = decided(recursive_quadratic_base_generator(&base_arc(&field), true));
    let (_, projected) = recursive_quadratic_polynomial_projection(&[speed]).unwrap();
    assert!(
        projected
            .coefficients()
            .iter()
            .all(|c| strict_sign(c) == Some(RealSign::Zero))
    );
}

/// Positive nonconstant speed factors preserve the lone zero of a linear multiplier.
#[test]
fn projection_preserves_the_free_parameter_zero_with_nonconstant_speeds() {
    let field = support::decided(RecursiveQuadraticField::base(
        vec![sqrt_two_root()],
        axis_tensor(&[real(1), real(1)]),
        axis_tensor(&[real(2), real(1)]),
    ))
    .unwrap();
    for term in 1..=3 {
        let mut parts = [0; 4];
        parts[term] = 1;
        let [a, b, c, d] = parts.map(|n| [real(n)]);
        let speed = axis_value(&field, &a, &b, &c, &d).unwrap();
        let (_, projected) =
            recursive_quadratic_polynomial_projection(&[speed.scale(&real(-2)).unwrap(), speed])
                .unwrap();
        assert_eq!(projected.dimensions()[1], 2);
        let evaluate = |t| represented_roots::evaluate_tensor(&projected, &[root_of(2), real(t)]);
        assert_real_eq(&evaluate(2), &real(0));
        assert!(matches!(
            strict_sign(&evaluate(0)),
            Some(RealSign::Negative | RealSign::Positive)
        ));
    }
}

/// A nonzero linear polynomial that vanishes at the supplied root has exactly that zero.
fn assert_linear_root(projection: &DenseTensorPolynomial, root: &Real) {
    assert_eq!(projection.dimensions(), &[2]);
    assert!(matches!(
        strict_sign(&projection.coefficients()[1]),
        Some(RealSign::Negative | RealSign::Positive)
    ));
    assert_real_eq(
        &Real::eval_poly(projection.coefficients(), root),
        &Real::zero(),
    );
}

/// Verify that projected single-component polynomials retain their selected linear zeros.
#[test]
fn projections_drop_vanishing_generator_components() {
    let tower = Tower::new();
    let g = generator(&tower.first);
    let zero = tower.first.constant(Real::zero()).unwrap();
    // g*(t - 2) + 0*t^2: the trailing zero is dropped and only the radical
    // part survives, so the projection is t - 2.
    let (_, projection) =
        recursive_quadratic_polynomial_projection(&[g.scale(&real(-2)).unwrap(), g.clone(), zero])
            .unwrap();

    assert_linear_root(&projection, &real(2));
    // Lifted base coefficients carry no radical part: t - 3.
    let (_, projection) = recursive_quadratic_polynomial_projection(&[
        tower.first.constant(real(-3)).unwrap(),
        tower.first.constant(real(1)).unwrap(),
    ])
    .unwrap();

    assert_linear_root(&projection, &real(3));
    // Base coefficients supported on one radical component each.
    for (parts, root) in [
        ([[0, -1, 0, 0], [0, 1, 0, 0]], real(1)),
        ([[0, 0, -4, 0], [0, 0, 2, 0]], real(2)),
        ([[0, 0, 0, 3], [0, 0, 0, 1]], real(-3)),
    ] {
        let (_, projection) = recursive_quadratic_polynomial_projection(
            &parts.map(|parts| int_value(&tower.base, parts)),
        )
        .unwrap();

        assert_linear_root(&projection, &root);
    }
}

/// Retain real-sign uncertainty when a leading term, valuation or square coefficient is unresolved.
#[test]
fn polynomial_square_roots_report_undecidable_coefficients() {
    let policy = TestContext::strict();
    let undecided = undecidable_zero();
    for coefficients in [
        // An undecidable leading coefficient.
        vec![real(1), undecided.clone()],
        // An undecidable valuation coefficient.
        vec![undecided.clone(), real(0), real(1)],
        // (1 + t)^2 perturbed by an undecidable leading term.
        vec![real(1), real(2), real(1) + &undecided],
    ] {
        assert_eq!(
            polynomial_square_root(&coefficients, &policy).unwrap(),
            Classification::Uncertain(UncertaintyReason::RealSign)
        );
    }
}

/// Exercise both policies when the candidate radicands differ by an undecidable zero.
#[test]
fn joins_with_undecidable_radicand_equality_stay_undecided() {
    let field = quadratic_base(2, 3);
    let first = field.extension(field.constant(real(2)).unwrap()).unwrap();
    let second = field
        .extension(base_value(
            &field,
            [real(2) + undecidable_zero(), real(0), real(0), real(0)],
        ))
        .unwrap();
    let strict = TestContext::strict();
    assert!(first.joined_with(&second, &strict).unwrap().is_uncertain());
    // Generator identity is exact evidence: an approximate context must not
    // consume its terminal to merge the generators.
    let approximate = TestContext::approximate();
    assert!(
        first
            .joined_with(&second, &approximate)
            .unwrap()
            .is_uncertain()
    );
    assert_eq!(approximate.approximations(), 0);
}

#[test]
/// An unresolved denominator stays unresolved even when the comparison itself could use a terminal.
fn projective_scalars_with_undecidable_denominators_stay_undecided() {
    let field = quadratic_base(2, 3);
    let scalar = RecursiveQuadraticProjectiveScalar {
        numerator: field.constant(real(1)).unwrap(),
        denominator: base_value(&field, [undecidable_zero(), real(0), real(0), real(0)]),
    };
    for policy in [TestContext::strict(), TestContext::approximate()] {
        assert!(scalar.represented_value(&policy).unwrap().is_uncertain());
        assert!(
            scalar
                .order_to_real(&real(0), &policy)
                .unwrap()
                .is_uncertain()
        );
        assert_eq!(policy.approximations(), 0);
    }
    assert!(matches!(
        scalar.interval(4),
        Err(hypersolve::classification::UncertaintyReason::Unsupported)
    ));
    assert!(scalar.exact_real_value().is_none());
}

/// Validate the selected quotient of a quadratic and cubic root sum by its polynomial and isolating interval.
#[test]
fn projective_scalars_over_mixed_witness_tuples_publish_their_value() {
    let policy = TestContext::strict();
    let field = support::decided(RecursiveQuadraticField::base(
        vec![sqrt_two_root(), cube_root_two()],
        constant_tensor(2, real(1)),
        constant_tensor(2, real(1)),
    ))
    .unwrap();
    // (sqrt2 + c) / 2 with only the sqrt2 axis witnessed.
    let x = decided(field.retained_root_value(&sqrt_two_root())).unwrap();
    let c = decided(field.retained_root_value(&cube_root_two())).unwrap();
    let scalar = RecursiveQuadraticProjectiveScalar {
        numerator: x.add(&c).unwrap(),
        denominator: field.constant(real(2)).unwrap(),
    };
    let expected = ((root_of(2) + cube_root_two_real()) / real(2)).unwrap();
    let Classification::Decided(represented) = scalar.represented_value(&policy).unwrap() else {
        panic!("the projected image is representable");
    };
    assert_eq!(
        hypersolve::validate_algebraic_root_representation(
            &represented,
            hyperlimit::PredicatePolicy::STRICT
        )
        .status,
        hypersolve::AlgebraicRootValidationStatus::Valid
    );
    assert_real_eq(
        &Real::eval_poly(&represented.polynomial_coefficients, &expected),
        &Real::zero(),
    );
    assert_encloses(
        &enclosure(&represented.interval.lower, &represented.interval.upper),
        &expected,
    );
}

/// Construct an invalid negative radicand and check that its quotient cannot produce a decided real root.
#[test]
fn projective_scalars_with_imaginary_numerators_publish_no_real_value() {
    let policy = TestContext::strict();
    let base = quadratic_base(2, 3);
    let imaginary = base.extension(base.constant(real(-1)).unwrap()).unwrap();
    let scalar = RecursiveQuadraticProjectiveScalar {
        numerator: generator(&imaginary),
        denominator: imaginary.constant(real(2)).unwrap(),
    };
    // i/2 has no real value, so no decided real root may be published.
    assert!(!matches!(
        scalar.represented_value(&policy),
        Ok(Classification::Decided(_))
    ));
}

/// Keep the original square root of five while transporting both levels of the source radical tower.
#[test]
fn foreign_embeddings_of_deep_towers_skip_shallower_candidates() {
    let policy = TestContext::strict();
    // Source: sqrt(1 + x) and then sqrt(sqrt(1 + x)) over x = sqrt2.
    let (_, first) = sqrt_two_tower();
    let source = first.extension(generator(&first)).unwrap();
    let target = pair_base(constant_tensor(2, real(2)), constant_tensor(2, real(3)));
    let existing = target.extension(target.constant(real(5)).unwrap()).unwrap();
    let Classification::Decided(Some((joined, embedding))) =
        recursive_embed_foreign_field(&source, vec![1], existing.clone(), &policy).unwrap()
    else {
        panic!("the source tower embeds");
    };
    // sqrt5, then both source generators.
    assert_eq!(joined.extension_depth(), 3);
    assert_eq!(embedding.extensions().len(), 2);
    let image = embedding.value(&generator(&source), &joined).unwrap();
    assert_value(&image, &Tower::second_closed_form());
    assert_value(&joined.lift(&generator(&existing)).unwrap(), &root_of(5));
}

/// Require exact evidence to identify foreign generators under both query policies.
#[test]
fn foreign_embeddings_with_undecidable_generator_equality_stay_undecided() {
    let policy = TestContext::strict();
    let source_base = sqrt_two_base();
    let source = source_base
        .extension(source_base.constant(real(2) + undecidable_zero()).unwrap())
        .unwrap();
    let target = pair_base(constant_tensor(2, real(2)), constant_tensor(2, real(3)));
    let existing = target.extension(target.constant(real(2)).unwrap()).unwrap();
    assert!(
        recursive_embed_foreign_field(&source, vec![1], existing.clone(), &policy)
            .unwrap()
            .is_uncertain()
    );
    // Generator identity is exact evidence under either query policy.
    let approximate = TestContext::approximate();
    assert!(
        recursive_embed_foreign_field(&source, vec![1], existing, &approximate)
            .unwrap()
            .is_uncertain()
    );
    assert_eq!(approximate.approximations(), 0);
}

/// Propagate uncertainty from either speed radicand before publishing an embedding.
#[test]
fn foreign_embeddings_with_undecidable_speed_signs_stay_undecided() {
    let policy = TestContext::strict();
    let target = cube_field(&[real(1), real(0), real(1)], &[real(0), real(0), real(1)]);
    // u*c has an undecidable sign, so no positive root can be selected.
    let undecided = cube_field(&[real(0), undecidable_zero()], &[real(1)]);
    assert!(
        recursive_embed_foreign_field(&undecided, vec![0], target.clone(), &policy)
            .unwrap()
            .is_uncertain()
    );
    let second = cube_field(&[real(1)], &[real(0), undecidable_zero()]);
    assert!(
        recursive_embed_foreign_field(&second, vec![0], target, &policy)
            .unwrap()
            .is_uncertain()
    );
}

/// Require the positive root of a square whose authored polynomial factor evaluates negative.
#[test]
fn foreign_base_roots_select_the_positive_polynomial_sheet() {
    let policy = TestContext::strict();
    let target = cube_field(&[real(1), real(0), real(1)], &[real(0), real(0), real(1)]);
    // (1 - c)^2 has the polynomial root 1 - c < 0; the positive root is c - 1.
    let speed = axis_tensor(&[real(1), real(-2), real(1)]);
    let (field, proof) = decided(target.speed_root(&speed, None, &policy).unwrap()).unwrap();
    let root = proof.value();
    assert!(field.same_field(&target));
    let square = recursive_quadratic_rational_value(&base_arc(&target), speed).unwrap();
    assert!(
        root.square()
            .unwrap()
            .subtract(&square)
            .unwrap()
            .is_structurally_zero()
    );
    assert_encloses(
        &root.interval(16, None).unwrap(),
        &(cube_root_two_real() - real(1)),
    );
    assert_sign(root.sign(&policy), RealSign::Positive);
}

/// Require reuse in a complete pass and permit a bounded pass to decline without adjoining a duplicate.
#[test]
fn joins_in_a_bounded_pass_certify_hidden_generator_equality() {
    let policy = TestContext::strict();
    // E = F(sqrt(c^2)); sqrt(1 + g) and sqrt(1 + c) are the same root.
    let field = cube_field(&[real(1)], &[real(1)]);
    let c = cube(&field);
    let extension = field.extension(c.square().unwrap()).unwrap();
    let one = extension.constant(real(1)).unwrap();
    let first = extension
        .extension(generator(&extension).add(&one).unwrap())
        .unwrap();
    let second = extension
        .extension(extension.lift(&c).unwrap().add(&one).unwrap())
        .unwrap();
    for bounded in [false, true] {
        let joined = if bounded {
            policy.bounded_exact_predicate_pass(|| first.joined_with(&second, &policy))
        } else {
            first.joined_with(&second, &policy)
        }
        .unwrap();
        match joined {
            Classification::Decided(Some((joined, embeddings))) => {
                assert!(joined.same_field(&first));
                assert!(Arc::ptr_eq(embeddings[0].target(), &extension_arc(&first)));
            }
            Classification::Decided(None) => panic!("equal generators must join"),
            // Only a bounded pass may decline; it never adjoins a second
            // copy of the same root.
            Classification::Uncertain(reason) => {
                assert!(bounded, "a complete pass declined: {reason:?}");
            }
        }
    }
}

/// Compare cheap and complete sign decisions for two radical cancellations with different scalar witnesses.
#[test]
fn ordered_field_context_separates_exact_witness_zeros() {
    let field = quadratic_base(2, 8);
    let mut context = ordered_context(&field);
    // 2*sqrt2 - sqrt8 has no stored cancellation but an exact zero witness.
    let zero = int_value(&field, [0, 2, -1, 0]);
    assert_eq!(
        context.sign_if_separated(&zero).unwrap(),
        Some(Ordering::Equal)
    );
    // The cheap route may certify this cancellation or defer to the complete pass.
    let cube_field = support::decided(RecursiveQuadraticField::base(
        vec![cube_root_two()],
        constant_tensor(1, real(2)),
        constant_tensor(1, real(8)),
    ))
    .unwrap();
    let hidden = axis_value(
        &cube_field,
        &[real(0), real(1)],
        &[real(2)],
        &[real(-1)],
        &[real(0)],
    )
    .unwrap()
    .subtract(&cube(&cube_field))
    .unwrap();
    let mut context = ordered_context(&cube_field);
    assert!(matches!(
        context.sign_if_separated(&hidden).unwrap(),
        None | Some(Ordering::Equal)
    ));
    assert_eq!(context.sign(&hidden).unwrap(), Ordering::Equal);
}

/// An in-range index can substitute ∛2 for √2 while preserving tensor shape.
#[test]
fn map_integrity_rebase_checks_the_selected_coordinate() {
    let source = sqrt_two_base();
    let target = pair_base(constant_tensor(2, real(2)), constant_tensor(2, real(3)));
    assert!(decided(source.rebase(base_arc(&target), vec![0])).is_none());
}

/// Matching roots do not justify replacing either of the two speed radicals.
#[test]
fn map_integrity_rebase_checks_both_speeds() {
    let source = sqrt_two_base();
    for (a, b) in [(5, 3), (2, 5)] {
        let target = pair_base(constant_tensor(2, real(a)), constant_tensor(2, real(b)));
        assert!(decided(source.rebase(base_arc(&target), vec![1])).is_none());
    }
}

/// A foreign tower may change its speed basis but cannot change the selected root.
#[test]
fn map_integrity_foreign_checks_the_selected_coordinate() {
    let source = sqrt_two_base();
    let target = pair_base(constant_tensor(2, real(2)), constant_tensor(2, real(3)));
    for policy in [TestContext::strict(), TestContext::approximate()] {
        assert!(matches!(
            recursive_embed_foreign_field(&source, vec![0], target.clone(), &policy).unwrap(),
            Classification::Decided(None)
        ));
        assert_eq!(policy.approximations(), 0);
    }
}

/// Replacing the selected speed after construction must not turn √2 into √3.
#[test]
fn map_integrity_foreign_cannot_swap_roots() {
    let source = sqrt_two_base();
    let target = pair_base(constant_tensor(2, real(2)), constant_tensor(2, real(3)));
    let Classification::Decided(Some((field, map))) =
        recursive_embed_foreign_field(&source, vec![1], target.clone(), &TestContext::strict())
            .unwrap()
    else {
        panic!("expected map")
    };
    let mut copy = [map.first_root().clone(), map.second_root().clone()];
    copy.swap(0, 1);
    assert_value(&copy[0], &root_of(3));
    assert_value(&copy[1], &root_of(2));
    let first = axis_value(&source, &[real(0)], &[real(1)], &[real(0)], &[real(0)]).unwrap();
    assert_value(&map.value(&first, &field).unwrap(), &root_of(2));
}

/// Identifying repeated coordinates sends xy to x². At the selected
/// positive square root of two the reduced grid is [2, 0].
#[test]
fn map_integrity_repeated_axes_preserve_reduced_speeds_and_products() {
    let source = decided(RecursiveQuadraticField::base(
        vec![sqrt_two_root(), sqrt_two_root()],
        DenseTensorPolynomial::try_new(vec![2, 2], [0, 0, 0, 1].map(real).into()).unwrap(),
        constant_tensor(2, real(3)),
    ))
    .unwrap();
    let image = |n| {
        decided(RecursiveQuadraticField::base(
            vec![sqrt_two_root()],
            axis_tensor(&[real(n), real(0)]),
            constant_tensor(1, real(3)),
        ))
        .unwrap()
    };
    let target = image(2);
    let speed = RecursiveQuadraticValue::from_base(
        base_arc(&source),
        hypersolve::radical_expression::TwoSquareRootExpression {
            rational: constant_tensor(2, real(0)),
            first: constant_tensor(2, real(1)),
            second: constant_tensor(2, real(0)),
            product: constant_tensor(2, real(0)),
        },
    )
    .unwrap();
    assert!(decided(source.rebase(base_arc(&image(3)), vec![0, 0])).is_none());
    let (_, map) = decided(source.rebase(base_arc(&target), vec![0, 0])).unwrap();
    assert_eq!(map.axes(), [0, 0]);
    let value = map.value(&speed).unwrap();
    assert_value(&value, &root_of(2));
    assert_value(&value.square().unwrap(), &real(2));
}

/// Identical labels cannot redirect the positive square root to its
/// negative conjugate. Identical values cannot substitute another origin.
#[test]
fn map_integrity_rejects_conjugates_and_relabelled_copies() {
    let source = sqrt_two_base();
    let negative = selected_root(vec![real(-2), real(0), real(1)], real(-2), real(-1), 1).unwrap();
    let mut relabelled = sqrt_two_root();
    relabelled.interval_index += 1;
    for other in [negative, relabelled] {
        let target = decided(RecursiveQuadraticField::base(
            vec![other],
            constant_tensor(1, real(2)),
            constant_tensor(1, real(3)),
        ))
        .unwrap();
        assert!(decided(source.rebase(base_arc(&target), vec![0])).is_none());
        assert!(
            decided(
                recursive_embed_foreign_field(&source, vec![0], target, &TestContext::strict())
                    .unwrap()
            )
            .is_none()
        );
    }
}

/// Stop even a trivial identity map in a cancelled scope. A new
/// attempt must still accept the same two source and target handles.
#[test]
fn map_integrity_cancelled_maps_remain_retryable() {
    use hypersolve::work_budget::{CancellationToken, WorkBudget, with_cancellable_budget};
    let token = CancellationToken::new();
    token.cancel();
    let source = sqrt_two_base();
    let target = sqrt_two_base();
    let rebase = || source.rebase(base_arc(&target), vec![0]);
    let foreign = || {
        recursive_embed_foreign_field(&source, vec![0], target.clone(), &TestContext::strict())
            .unwrap()
    };
    let speed = || {
        target
            .speed_root(&constant_tensor(1, real(2)), None, &TestContext::strict())
            .unwrap()
    };
    let stopped = with_cancellable_budget(WorkBudget::ZERO, &token, || {
        assert!(matches!(
            speed(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        ));
        assert!(matches!(
            rebase(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        ));
        assert!(matches!(
            foreign(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        ));
    });
    assert!(stopped.result.is_err());
    assert!(decided(rebase()).is_some());
    assert!(decided(foreign()).is_some());
    assert!(decided(speed()).is_some());
}

/// A speed selected on one cubic tuple cannot stand in for a root
/// on an independently allocated tuple. A descendant of the original
/// field can reuse its positive root even after another generator.
#[test]
fn foreign_speed_integrity_requires_the_positive_prior() {
    for policy in [TestContext::strict(), TestContext::approximate()] {
        let target = cube_field(&[real(1)], &[real(1)]);
        let speed = axis_tensor(&[real(0), real(1)]);
        let (tower, root) = decided(target.speed_root(&speed, None, &policy).unwrap()).unwrap();
        let negative = root.value().scale(&real(-1)).unwrap();
        assert_sign(negative.sign(&policy), RealSign::Negative);
        let other = cube_field(&[real(1)], &[real(1)]);
        let nine = axis_tensor(&[real(0), real(9)]);
        for incompatible in [&target, &other] {
            assert!(
                decided(
                    incompatible
                        .speed_root(&nine, Some(&root), &policy)
                        .unwrap()
                )
                .is_none()
            );
        }
        let deep = tower.extension(tower.constant(real(3)).unwrap()).unwrap();
        let (same, image) = decided(deep.speed_root(&nine, Some(&root), &policy).unwrap()).unwrap();
        assert!(same.same_field(&deep));
        let image = image.value();
        assert!(same.lift(image).is_ok());
        assert!(
            image
                .subtract(&root.value().scale(&real(3)).unwrap())
                .unwrap()
                .is_structurally_zero()
        );
        assert!(
            image
                .add(&negative.scale(&real(3)).unwrap())
                .unwrap()
                .is_structurally_zero()
        );
        assert_sign(image.sign(&policy), RealSign::Positive);
        assert_eq!(policy.approximations(), 0);
    }
}

/// A base-speed image belongs to the requesting tower even when
/// another live base stores identical selections and both speeds.
#[test]
fn foreign_speed_integrity_keeps_the_target_base() {
    let target = sqrt_two_base();
    let other = sqrt_two_base();
    let policy = TestContext::strict();
    let square = constant_tensor(1, real(2));
    let (field, root) = decided(target.speed_root(&square, None, &policy).unwrap()).unwrap();
    assert!(field.same_field(&target));
    assert!(
        other.lift(root.value()).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
    assert_value(&field.lift(root.value()).unwrap(), &root_of(2));
    assert!(decided(other.speed_root(&square, Some(&root), &policy).unwrap()).is_none());
    assert!(
        decided(
            field
                .speed_root(&constant_tensor(0, real(2)), None, &policy)
                .unwrap()
        )
        .is_none()
    );
}

/// Even a constant polynomial must establish membership before an
/// identically-zero report can be used as a selected-root certificate.
#[test]
fn coefficient_owner_is_checked_before_isolation_discards_a_zero() {
    let field = sqrt_two_base();
    let foreign = sqrt_two_base();
    let zero = foreign.constant(real(0)).unwrap();
    let isolate = |value, context: &mut RecursiveQuadraticOrderedFieldContext<_>| {
        isolate_ordered_field_polynomial_roots(
            vec![value],
            &real(-1),
            &real(1),
            OrderedFieldRootIsolationConfig::default(),
            context,
        )
    };
    let mut context = ordered_context(&field);
    assert!(matches!(
        isolate(zero.clone(), &mut context),
        Err(RecursiveQuadraticOrderedFieldError::Context(
            TestError::Field(_)
        ))
    ));
    let (_, map) = decided(foreign.rebase(base_arc(&field), vec![0])).unwrap();
    let mapped = map.value(&zero).unwrap();
    assert_eq!(
        isolate(mapped, &mut context).unwrap().status,
        OrderedFieldRootIsolationStatus::IdenticallyZero
    );
}

/// An ancestor and a separately built isomorphic tower both require
/// transport. Even two compatible operands cannot change the context.
#[test]
fn coefficient_owner_is_checked_before_arithmetic_and_signs() {
    use hypersolve::work_budget::{CancellationToken, WorkBudget, with_cancellable_budget};
    let tower = Tower::new();
    for policy in [TestContext::strict(), TestContext::approximate()] {
        let mut context = RecursiveQuadraticOrderedFieldContext {
            field: tower.first.clone(),
            policy,
        };
        for other in [&tower.base, &Tower::new().first] {
            let value = other.constant(real(4)).unwrap();
            let local = context.constant(&real(6)).unwrap();
            let mut row = [local.clone(), value.clone()];
            for result in [
                context.copy_coefficient(&value).map(drop),
                context.add(&value, &value).map(drop),
                context.multiply(&value, &value).map(drop),
                context.scale(&value, &real(0)).map(drop),
                context.normalize_positive_scale(&mut row),
                context.sign(&value).map(drop),
                context.sign_if_separated(&value).map(drop),
            ] {
                assert!(matches!(
                    result,
                    Err(RecursiveQuadraticOrderedFieldError::Context(
                        TestError::Field(_)
                    ))
                ));
            }
            assert!(local.shares_storage(&row[0]));
            assert!(value.shares_storage(&row[1]));
            let token = CancellationToken::new();
            token.cancel();
            let stopped = with_cancellable_budget(WorkBudget::ZERO, &token, || {
                assert!(matches!(
                    context.sign(&value),
                    Err(RecursiveQuadraticOrderedFieldError::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            });
            assert!(stopped.result.is_err());
        }
        let lifted = tower
            .first
            .lift(&tower.base.constant(real(4)).unwrap())
            .unwrap();
        assert_eq!(context.sign(&lifted).unwrap(), Ordering::Greater);
        assert_eq!(context.policy.approximations(), 0);
    }
}

/// A cancelled map cannot report a missing coordinate, incompatible
/// polynomial or unrelated value. An active retry can distinguish them.
#[test]
fn map_integrity_stopped_mismatches_are_retryable() {
    use hypersolve::work_budget::{CancellationToken, WorkBudget, with_cancellable_budget};
    let source = sqrt_two_base();
    let target = sqrt_two_base();
    let (_, map) = decided(source.rebase(base_arc(&target), vec![0])).unwrap();
    let (_, foreign) = decided(
        recursive_embed_foreign_field(&source, vec![0], target.clone(), &TestContext::strict())
            .unwrap(),
    )
    .unwrap();
    let wrong = target.constant(real(1)).unwrap();
    let scalar = constant_tensor(0, real(1));
    let attempt = || {
        [
            map.value(&wrong).unwrap_err(),
            foreign.value(&wrong, &target).unwrap_err(),
            foreign.base_polynomial(&scalar).unwrap_err(),
        ]
    };
    let missing = || source.rebase_over_sources(vec![], vec![0]);
    let token = CancellationToken::new();
    token.cancel();
    let stopped = with_cancellable_budget(WorkBudget::ZERO, &token, || {
        assert_eq!(attempt(), [UncertaintyReason::BudgetExhausted; 3]);
        assert!(matches!(
            missing(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        ));
    });
    assert!(stopped.result.is_err());
    assert_eq!(attempt(), [UncertaintyReason::Unsupported; 3]);
    assert!(decided(missing()).is_none());
}

/// A rejected owner must reach neither an interval filter nor a scalar
/// sign proof. Check both routes on a positive, directly decidable value.
#[cfg(feature = "dispatch-trace")]
#[test]
fn coefficient_owner_rejection_performs_no_scalar_dispatch() {
    use hyperreal::dispatch_trace;
    let mut context = ordered_context(&quadratic_base(2, 3));
    let foreign = quadratic_base(2, 3).constant(real(1)).unwrap();
    dispatch_trace::reset();
    let (full, cheap) = dispatch_trace::with_recording(|| {
        (context.sign(&foreign), context.sign_if_separated(&foreign))
    });
    assert!(dispatch_trace::take().is_empty());
    assert!(full.is_err() && cheap.is_err());
}

/// Represent 3(1 + g)(1 + h) with a shared left pair, the same three
/// on the right radical edge and an independently constructed right
/// constant. All three uses must share one image without merging the fourth.
#[test]
fn shared_transport_keeps_cross_branch_coefficients() {
    for policy in [TestContext::strict(), TestContext::approximate()] {
        let source = Tower::new();
        let three = source.base.constant(real(3)).unwrap();
        let left = source.first.element(three.clone(), three.clone()).unwrap();
        let right = source
            .first
            .element(source.base.constant(real(3)).unwrap(), three)
            .unwrap();
        let value = source.second.element(left, right).unwrap();
        let expected = real(3)
            * (real(1) + Tower::first_closed_form())
            * (real(1) + Tower::second_closed_form());
        assert_value(&value, &expected);
        let check = |image: RecursiveQuadraticValue, field: &RecursiveQuadraticField, factor| {
            assert!(image.field().same_field(field));
            let (a, b) = image.extension_coefficients().unwrap();
            let (aa, ab) = a.extension_coefficients().unwrap();
            let (ba, bb) = b.extension_coefficients().unwrap();
            assert!(aa.shares_storage(ab));
            assert!(aa.shares_storage(bb));
            assert!(!aa.shares_storage(ba));
            assert_value(&image, &(&expected * real(factor)));
            assert_sign(image.sign(&policy), RealSign::Positive);
        };
        let target = quadratic_base(2, 3);
        let (equivalent, pairs) = source
            .second
            .rebased_to_equivalent_base(base_arc(&target))
            .unwrap();
        check(
            value
                .rebased_to_equivalent_base(base_arc(&target), &pairs)
                .unwrap(),
            &equivalent,
            1,
        );
        check(
            equivalent.embed_value(&value, &pairs).unwrap(),
            &equivalent,
            1,
        );
        let (rebased, map) = decided(source.second.rebase(base_arc(&target), vec![])).unwrap();
        check(map.value(&value).unwrap(), &rebased, 1);
        let (joined, map) = decided(
            recursive_embed_foreign_field(&source.second, vec![], target, &policy).unwrap(),
        )
        .unwrap();
        check(map.value(&value, &joined).unwrap(), &joined, 1);
        check(value.scale(&real(2)).unwrap(), &source.second, 2);
        assert_eq!(policy.approximations(), 0);
    }
}

/// Two independent extensions above a shared parent use the same positive
/// roots. A join must keep a repeated parent coefficient shared on replay.
#[test]
fn shared_transport_join_reuses_the_mapped_parent() {
    let source = Tower::new();
    let target = Tower::over(source.base.clone());
    let parent = generator(&source.first);
    let value = source.second.element(parent.clone(), parent).unwrap();
    let (joined, pairs) = decided(
        target
            .second
            .joined_with(&source.second, &TestContext::strict())
            .unwrap(),
    )
    .unwrap();
    let image = joined.embed_value(&value, &pairs).unwrap();
    assert!(image.field().same_field(&target.second));
    let (a, b) = image.extension_coefficients().unwrap();
    assert!(a.shares_storage(b));
    assert_value(
        &image,
        &(Tower::first_closed_form() * (real(1) + Tower::second_closed_form())),
    );
}

/// Each generator has a positive defining square by induction. Scale
/// a long shared chain on a small stack and recover its exact leaf.
/// Build and drop both graphs on the caller's ordinary test stack.
#[cfg(not(target_arch = "wasm32"))]
#[test]
fn shared_transport_bounded_traversal_stack() {
    let mut field = quadratic_base(2, 3);
    let mut value = field.constant(real(3)).unwrap();
    for _ in 0..256 {
        field = field.extension(value.clone()).unwrap();
        value = field.element(value.clone(), value).unwrap();
    }
    let scaled = std::thread::scope(|scope| {
        std::thread::Builder::new()
            .stack_size(128 * 1024)
            .spawn_scoped(scope, || value.scale(&real(-2)).unwrap())
            .unwrap()
            .join()
            .unwrap()
    });
    assert!(scaled.field().same_field(&field));
    let mut node = &scaled;
    for _ in 0..256 {
        let (a, b) = node.extension_coefficients().unwrap();
        assert!(a.shares_storage(b));
        node = a;
    }
    assert_value(node, &real(-6));
}

/// One shared coefficient needs one product per call. Use fresh
/// rational owners to distinguish the initial multiplication from
/// a cache hit on retry. Axis transport visits four base terms.
#[cfg(feature = "dispatch-trace")]
#[test]
fn shared_transport_dispatch_visits_the_base_once() {
    use hyperreal::dispatch_trace as trace;
    let mut source = quadratic_base(2, 3);
    let mut value = source.constant(real(100_003)).unwrap();
    for p in [5, 7, 11, 13, 17, 19, 23, 29, 31, 37] {
        source = source.extension(source.constant(real(p)).unwrap()).unwrap();
        value = source.element(value.clone(), value).unwrap();
    }
    let target = quadratic_base(2, 3);
    let (_, map) = decided(source.rebase(base_arc(&target), vec![])).unwrap();
    let factor = real(100_019);
    trace::reset();
    let scaled = trace::with_recording(|| value.scale(&factor)).unwrap();
    let counts = trace::take_trace();
    assert_eq!(counts.path_count("real", "mul", "exact-rational"), 1);
    assert_eq!(counts.path_count("rational", "mul", "word-sized"), 1);
    let retry = trace::with_recording(|| value.scale(&factor)).unwrap();
    let counts = trace::take_trace();
    assert_eq!(counts.path_count("real", "mul", "exact-rational"), 1);
    assert_eq!(counts.path_count("rational", "mul", "retained-product"), 1);
    trace::reset();
    let mapped = trace::with_recording(|| map.value(&value)).unwrap();
    let counts = trace::take_trace();
    assert_eq!(counts.path_count("real", "add", "exact-rational-assign"), 4);
    assert_eq!(counts.path_count("real", "constructor", "zero"), 7);
    for (mut node, expected) in [
        (&scaled, 100_003 * 100_019),
        (&retry, 100_003 * 100_019),
        (&mapped, 100_003),
    ] {
        for _ in 0..10 {
            let (a, b) = node.extension_coefficients().unwrap();
            assert!(a.shares_storage(b));
            node = a;
        }
        assert_value(node, &real(expected));
    }
}
