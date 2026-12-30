//! Resource failures while joining selected axes and replaying their coefficients.

use super::*;

/// The union of two unrelated roots needs a two-entry tuple before any
/// embedding. Refusing that allocation must leave the original fields usable.
#[test]
fn source_union_join_refusal() {
    use hypersolve::{
        AlgebraicRootRepresentation, recursive_quadratic_field::RecursiveQuadraticField,
        selected_polynomial_field::SelectedPolynomialField,
    };
    let native = |source| {
        let unit = support::constant(1, Real::one());
        let field = support::decided(RecursiveQuadraticField::base(
            vec![source],
            unit.clone(),
            unit,
        ))
        .unwrap();
        let root = support::decided(field.retained_root_value(&field.retained_base().sources()[0]))
            .unwrap();
        (
            SelectedPolynomialField::from_recursive(field).unwrap(),
            root,
        )
    };
    let (first, cube) = native(support::cbrt2());
    let (second, square) = native(sqrt2());
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let join = || first.joined_with(&second, &policy).unwrap();
        assert_eq!(
            support::uncertain(refuse_row::<AlgebraicRootRepresentation, _>(2, join)),
            UncertaintyReason::StorageUnavailable
        );
        let joined = support::decided(join());
        assert_eq!(policy.policy.observed.get(), 0);
        assert!(joined.field().parent().is_none());
        let a = joined.embed_recursive(&cube).unwrap();
        let b = joined.embed_recursive(&square).unwrap();
        assert!(a.field().same_field(&b.field()));
        let square_value = b.square().unwrap();
        let two = a.field().constant(2.into()).unwrap();
        for power in [a.square().unwrap().multiply(&a).unwrap(), square_value] {
            assert_eq!(
                power.subtract(&two).unwrap().sign(&policy).unwrap(),
                Classification::Decided(RealSign::Zero)
            );
        }
        assert_eq!(policy.policy.observed.get(), 0);
    }
}

/// The two repeated axes stay distinct in the input, while the union
/// indexes both through the first occurrence. Refuse every output row.
#[test]
fn source_union_maps_retry_and_preserve_repetitions() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    use hypersolve::{
        AlgebraicRootRepresentation, recursive_quadratic_field::recursive_quadratic_source_union,
    };
    let first = [support::cbrt2(), sqrt2(), support::cbrt2()];
    let second = [support::negative_sqrt2(), sqrt2()];
    let join = || recursive_quadratic_source_union(&first, &second);
    for failure in [
        refuse_row::<AlgebraicRootRepresentation, _>(5, join),
        refuse_row::<usize, _>(3, join),
        refuse_row::<usize, _>(2, join),
    ] {
        assert_eq!(
            support::uncertain(failure),
            UncertaintyReason::StorageUnavailable
        );
    }
    // ∛2 has no quadratic witness. The retained source must own all
    // four coefficients, even when no second tuple is supplied.
    let single = || recursive_quadratic_source_union(&first[..1], &[]);
    assert_eq!(
        support::uncertain(refuse_final_row::<Real, _>(4, single)),
        UncertaintyReason::StorageUnavailable
    );
    let (retry, axes, empty) = support::decided(single());
    assert_eq!(retry, first[..1]);
    assert_eq!(axes, [0]);
    assert!(empty.is_empty());
    let token = CancellationToken::new();
    token.cancel();
    let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        assert_eq!(
            support::uncertain(join()),
            UncertaintyReason::BudgetExhausted
        );
    });
    assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
    let (sources, left, right) = support::decided(join());
    assert_eq!(left, [0, 1, 0]);
    assert_eq!(right, [2, 1]);
    assert_eq!(sources.len(), 3);
    assert_eq!(sources[0], first[0]);
    support::assert_equal(sources[1].exact_point_witness().unwrap(), &support::sqrt(2));
    support::assert_equal(
        sources[2].exact_point_witness().unwrap(),
        &-support::sqrt(2),
    );
    assert_eq!(
        support::decided(recursive_quadratic_source_union(&[], &[])),
        (vec![], vec![], vec![])
    );
}

/// A retained lookup must distinguish an absent axis from a refused tuple
/// or index map. Neither failure may consume or replace the tower.
#[test]
fn source_union_retained_lookup_refusal() {
    use hypersolve::{
        AlgebraicRootRepresentation, recursive_quadratic_field::RecursiveQuadraticField,
    };
    let unit = support::constant(1, Real::one());
    let field = support::decided(RecursiveQuadraticField::base(
        vec![sqrt2()],
        unit.clone(),
        unit,
    ))
    .unwrap();
    let tower = field.extension(field.constant(3.into()).unwrap()).unwrap();
    let source = sqrt2();
    let run = || tower.retained_root_value(&source);
    for failed in [
        refuse_row::<AlgebraicRootRepresentation, _>(2, run),
        refuse_matching_row::<usize, _>(1, 0, run),
        refuse_matching_row::<usize, _>(1, 1, run),
    ] {
        assert_eq!(
            support::uncertain(failed),
            UncertaintyReason::StorageUnavailable
        );
    }
    assert!(support::decided(tower.retained_root_value(&support::negative_sqrt2())).is_none());
    let root = support::decided(run()).unwrap();
    assert!(root.field().same_field(&tower));
    assert_eq!(
        root.sign(&Context::strict()).unwrap(),
        Classification::Decided(RealSign::Positive)
    );
    assert!(
        root.square()
            .unwrap()
            .subtract(&tower.constant(2.into()).unwrap())
            .unwrap()
            .is_structurally_zero()
    );
}

/// If one copy of √2 keeps the old bracket while the other acquires a
/// point witness, structural equality would split one selected axis in two.
#[test]
fn source_union_compaction_refusal_cannot_split_equal_axes() {
    use hypersolve::recursive_quadratic_field::recursive_quadratic_source_union;
    let row = [sqrt2()];
    let run = || recursive_quadratic_source_union(&row, &row);
    for skip in 0..2 {
        assert_eq!(
            support::uncertain(refuse_matching_row::<Real, _>(3, skip, run)),
            UncertaintyReason::StorageUnavailable
        );
    }
    let (sources, first, second) = support::decided(run());
    assert_eq!(sources.len(), 1);
    assert_eq!(first, [0]);
    assert_eq!(second, first);
}

/// Preserve the original equation, including its trailing zeros, when
/// retrying both root selection and the subsequent transport of its row.
#[test]
fn source_union_replays_interrupted_selection_and_join() {
    use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
    use hypersolve::selected_polynomial_field::{SelectedPolynomialField, SelectedPolynomialValue};
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let unit = support::tensor(&[], vec![Real::one()]);
    let base = SelectedPolynomialField::from_recursive(
        support::decided(RecursiveQuadraticField::base(
            Vec::new(),
            unit.clone(),
            unit,
        ))
        .unwrap(),
    )
    .unwrap();
    let relation = |n: i32| {
        let mut row = vec![base.constant(Real::zero()).unwrap(); 11];
        row[0] = base.constant(Real::from(-n)).unwrap();
        row[2] = base.constant(Real::one()).unwrap();
        row
    };
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let select = |row| base.select(row, 1.into(), 2.into(), &policy).unwrap();
        let row = relation(3);
        let failed = with_budget(WorkBudget::UNLIMITED, || {
            refuse_row::<SelectedPolynomialValue, _>(11, || select(row))
        });
        assert_eq!(failed.usage.promotions, 0);
        assert_eq!(
            support::uncertain(failed.result.unwrap()),
            UncertaintyReason::StorageUnavailable
        );
        let first = support::decided(select(relation(2)));
        let second = support::decided(select(relation(3)));
        let join = || first.joined_with(&second, &policy).unwrap();
        for skip in 0..2 {
            assert_eq!(
                support::uncertain(refuse_matching_row::<SelectedPolynomialValue, _>(
                    11, skip, join
                )),
                UncertaintyReason::StorageUnavailable
            );
        }
        let joined = support::decided(join());
        assert_eq!(joined.field().defining_polynomial().unwrap().len(), 11);
        let image = joined.embed(&second.generator().unwrap()).unwrap();
        let square = image.multiply(&image).unwrap();
        let difference = square
            .subtract(&joined.field().constant(3.into()).unwrap())
            .unwrap();
        assert_eq!(
            image.sign(&policy).unwrap(),
            Classification::Decided(RealSign::Positive)
        );
        assert_eq!(
            difference.sign(&policy).unwrap(),
            Classification::Decided(RealSign::Zero)
        );
        assert_eq!(policy.policy.observed.get(), 0);
    }
}

/// Both half-open isolators own ∛2 but neither contains the other. After
/// retaining the first cubic, refuse the common-root proof's coefficient
/// copy. A refused comparison must not silently publish a second axis.
#[test]
fn source_union_intersection_proof_retries_without_splitting_the_axis() {
    use hypersolve::recursive_quadratic_field::recursive_quadratic_source_union;
    let cubic = [-2, 0, 0, 1];
    let first = [support::root(&cubic, 1.into(), support::q(3, 2))];
    let second = [support::root(&cubic, support::q(5, 4), 2.into())];
    for (a, b) in [(&first, &second), (&second, &first)] {
        let join = || recursive_quadratic_source_union(a, b);
        assert_eq!(
            support::uncertain(refuse_matching_row::<Real, _>(4, 1, join)),
            UncertaintyReason::StorageUnavailable
        );
        let (axes, left, right) = support::decided(join());
        assert_eq!(&axes, a);
        assert_eq!(left, [0]);
        assert_eq!(right, left);
    }
}

/// A refused common-root count must not produce an unchecked map or
/// decided absence. Both map constructors can prove the overlap on retry.
#[test]
fn source_union_embedding_refusal_preserves_the_proof_obligation() {
    use hypersolve::recursive_quadratic_field::{
        RecursiveQuadraticField, recursive_embed_foreign_field,
    };
    let base = |lo, hi| {
        let unit = support::constant(1, Real::one());
        support::decided(RecursiveQuadraticField::base(
            vec![support::root(&[-2, 0, 0, 1], lo, hi)],
            unit.clone(),
            unit,
        ))
        .unwrap()
    };
    let source = base(1.into(), support::q(3, 2));
    let target = base(support::q(5, 4), 2.into());
    let rebase = || source.rebase(target.retained_base().clone(), vec![0]);
    let policy = Context::new(support::Mode::Approximate, support::Authority::Defer, false);
    let foreign =
        || recursive_embed_foreign_field(&source, vec![0], target.clone(), &policy).unwrap();
    assert_eq!(
        support::uncertain(refuse_matching_row::<Real, _>(4, 0, rebase)),
        UncertaintyReason::StorageUnavailable
    );
    assert_eq!(
        support::uncertain(refuse_matching_row::<Real, _>(4, 0, foreign)),
        UncertaintyReason::StorageUnavailable
    );
    assert!(support::decided(rebase()).is_some());
    assert!(support::decided(foreign()).is_some());
    assert_eq!(policy.policy.observed.get(), 0);
}

/// Refusing the retained square's coefficient row stops speed selection.
/// A fresh call selects the nonnegative value on the same tuple.
#[test]
fn foreign_speed_integrity_retries_after_a_refused_square_copy() {
    use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
    let unit = support::constant(1, Real::one());
    let base = support::decided(RecursiveQuadraticField::base(
        vec![support::cbrt2()],
        unit.clone(),
        unit,
    ))
    .unwrap();
    let square = support::tensor(&[2], vec![Real::zero(), Real::one()]);
    let policy = Context::new(support::Mode::Strict, support::Authority::Defer, false);
    let select = || base.speed_root(&square, None, &policy).unwrap();
    assert_eq!(
        support::uncertain(refuse_row::<Real, _>(2, select)),
        UncertaintyReason::StorageUnavailable
    );
    let (field, root) = support::decided(select()).unwrap();
    assert!(field.lift(root.value()).is_ok());
    assert_eq!(
        support::decided(root.value().sign(&policy).unwrap()),
        RealSign::Positive
    );
}

/// A failed scale copy or padded subtraction must not look like a
/// nonproportional pair. The input rows stay intact for exact retry.
#[test]
fn dense_scale_retries_after_workspace_refusal() {
    use hypersolve::recursive_quadratic_field::dense_positive_square_root_scale;
    let reference = support::tensor(&[3], ints(&[1, 2, 3]));
    let value = support::tensor(&[4], ints(&[4, 8, 12, 0]));
    let scale = || dense_positive_square_root_scale(&value, &reference);
    for length in [3, 4] {
        assert_eq!(
            support::uncertain(refuse_row::<Real, _>(length, scale)),
            UncertaintyReason::StorageUnavailable
        );
        assert_eq!(support::decided(scale()), Some(Real::from(2)));
    }
}

/// Refuse the recovered root and then the convolution, separately.
/// Neither refusal permits publishing the answer before exact replay.
#[test]
fn polynomial_square_root_retries_after_workspace_refusal() {
    use hypersolve::recursive_quadratic_field::polynomial_square_root;
    let policy = Context::new(support::Mode::Strict, support::Authority::Defer, false);
    let square = ints(&[1, 2, 1]);
    let prove = || polynomial_square_root(&square, &policy).unwrap();
    for length in [2, 3] {
        assert_eq!(
            support::uncertain(refuse_row::<Real, _>(length, prove)),
            UncertaintyReason::StorageUnavailable
        );
        assert_eq!(support::decided(prove()), Some(ints(&[1, 1])));
    }
}

/// With u³ = 2, the positive root of (1 + u)² belongs to the base.
/// Refuse the first padded proportionality residual, then the candidate
/// root row. Neither case may silently select a fresh generator.
#[test]
fn speed_root_stops_after_refused_optional_proofs() {
    use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
    let unit = support::constant(1, Real::one());
    let base = support::decided(RecursiveQuadraticField::base(
        vec![support::cbrt2()],
        unit.clone(),
        unit,
    ))
    .unwrap();
    let square = support::tensor(&[3], ints(&[1, 2, 1]));
    let policy = Context::new(support::Mode::Strict, support::Authority::Defer, false);
    let select = || base.speed_root(&square, None, &policy).unwrap();
    for (length, skip) in [(3, 1), (2, 0)] {
        assert_eq!(
            support::uncertain(refuse_matching_row::<Real, _>(length, skip, select)),
            UncertaintyReason::StorageUnavailable
        );
        let (field, root) = support::decided(select()).unwrap();
        assert!(field.same_field(&base));
        assert_eq!(
            support::decided(root.value().sign(&policy).unwrap()),
            RealSign::Positive
        );
        let expected = hypersolve::recursive_quadratic_field::recursive_quadratic_rational_value(
            base.retained_base(),
            support::tensor(&[2], ints(&[1, 1])),
        )
        .unwrap();
        assert!(
            root.value()
                .subtract(&expected)
                .unwrap()
                .is_structurally_zero()
        );
    }
}

/// The tower already contains √u for u³ = 2. Losing the last two-term
/// comparison row must stop selection before another copy is adjoined.
#[test]
fn retained_generator_comparison_refusal_cannot_extend_the_tower() {
    use hypersolve::recursive_quadratic_field::{
        RecursiveQuadraticField, recursive_quadratic_rational_value,
    };
    let unit = support::constant(1, Real::one());
    let base = support::decided(RecursiveQuadraticField::base(
        vec![support::cbrt2()],
        unit.clone(),
        unit,
    ))
    .unwrap();
    let square = support::tensor(&[2], ints(&[0, 1]));
    let u = recursive_quadratic_rational_value(base.retained_base(), square.clone()).unwrap();
    let tower = base.extension(u.clone()).unwrap();
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let select = || tower.speed_root(&square, None, &policy).unwrap();
        let refused = refuse_final_row::<Real, _>(2, select);
        if let Classification::Decided(Some((field, _))) = &refused {
            panic!(
                "refused comparison published a tower of depth {}",
                field.extension_depth()
            );
        }
        assert_eq!(
            support::uncertain(refused),
            UncertaintyReason::StorageUnavailable
        );
        let (field, root) = support::decided(select()).unwrap();
        assert!(field.same_field(&tower));
        assert!(root.value().field().same_field(&tower));
        assert!(
            root.value()
                .square()
                .unwrap()
                .subtract(&tower.lift(&u).unwrap())
                .unwrap()
                .is_structurally_zero()
        );
        assert_eq!(
            support::decided(root.value().sign(&policy).unwrap()),
            RealSign::Positive
        );
        assert_eq!(policy.policy.observed.get(), 0);
    }
}

/// A base radical has four singleton coefficient rows, each with its
/// own shape. Refuse each in both orientations and verify the selected
/// defining equation on retry.
#[test]
fn base_generator_refuses_each_rank_and_coefficient_row() {
    use hypersolve::recursive_quadratic_field::{
        RecursiveQuadraticField, recursive_quadratic_base_generator,
    };
    let base = support::decided(RecursiveQuadraticField::base(
        vec![support::cbrt2()],
        support::constant(1, Real::from(2)),
        support::constant(1, Real::from(3)),
    ))
    .unwrap();
    let handle = base.retained_base();
    for (first, expected) in [(true, 2), (false, 3)] {
        let create = || recursive_quadratic_base_generator(handle, first);
        for row in 0..4 {
            assert_eq!(
                support::uncertain(refuse_matching_row::<usize, _>(1, row, create)),
                UncertaintyReason::StorageUnavailable
            );
            assert_eq!(
                support::uncertain(refuse_matching_row::<Real, _>(1, row, create)),
                UncertaintyReason::StorageUnavailable
            );
        }
        let generator = support::decided(create());
        let square = base.constant(Real::from(expected)).unwrap();
        assert!(
            generator
                .square()
                .unwrap()
                .subtract(&square)
                .unwrap()
                .is_structurally_zero()
        );
    }
}

/// The top generator needs both a zero and a unit from the parent.
/// Neither the first nor the final refused row can become a missing root.
#[test]
fn retained_generator_retries_both_extension_coefficients() {
    use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
    let unit = support::constant(1, Real::one());
    let base = support::decided(RecursiveQuadraticField::base(
        vec![support::cbrt2()],
        unit.clone(),
        unit,
    ))
    .unwrap();
    let square = base.constant(Real::from(5)).unwrap();
    let tower = base.extension(square.clone()).unwrap();
    let create = || tower.extension_generator();
    let lookup = || tower.retained_positive_square_root(&square);
    for refused in [
        refuse_row::<Real, _>(1, create),
        refuse_final_row::<Real, _>(1, create),
        refuse_row::<usize, _>(1, lookup),
        refuse_final_row::<Real, _>(1, lookup),
    ] {
        assert_eq!(
            support::uncertain(refused),
            UncertaintyReason::StorageUnavailable
        );
    }
    let expected = tower.lift(&square).unwrap();
    for root in [
        support::decided(create()).unwrap(),
        support::decided(lookup()).unwrap(),
    ] {
        assert!(root.field().same_field(&tower));
        assert!(
            root.square()
                .unwrap()
                .subtract(&expected)
                .unwrap()
                .is_structurally_zero()
        );
    }
}

/// A refused final coefficient cannot turn zero or a proportional
/// speed into an inapplicable input. Both retry in the original base.
#[test]
fn base_generator_speed_output_refusals() {
    use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
    let unit = support::constant(1, Real::one());
    let base = support::decided(RecursiveQuadraticField::base(
        vec![support::cbrt2()],
        unit.clone(),
        unit,
    ))
    .unwrap();
    let policy = Context::new(support::Mode::Strict, support::Authority::Defer, false);
    for (n, sign) in [(0, RealSign::Zero), (4, RealSign::Positive)] {
        let square = support::constant(1, Real::from(n));
        let select = || base.speed_root(&square, None, &policy).unwrap();
        assert_eq!(
            support::uncertain(refuse_final_row::<Real, _>(1, select)),
            UncertaintyReason::StorageUnavailable
        );
        let (field, root) = support::decided(select()).unwrap();
        assert!(base.same_field(&field));
        assert_eq!(support::decided(root.value().sign(&policy).unwrap()), sign);
        assert!(
            root.value()
                .square()
                .unwrap()
                .subtract(&base.constant(Real::from(n)).unwrap())
                .unwrap()
                .is_structurally_zero()
        );
    }
}

/// After finding the source, refusing the linear power row still means
/// the lookup was interrupted. It cannot make the retained axis absent.
#[test]
fn source_union_import_refusal_after_matching_the_axis() {
    use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
    let unit = support::constant(1, Real::one());
    let source = support::cbrt2();
    let base = support::decided(RecursiveQuadraticField::base(
        vec![source.clone()],
        unit.clone(),
        unit,
    ))
    .unwrap();
    let field = base
        .extension(base.constant(Real::from(3)).unwrap())
        .unwrap();
    let import = || field.retained_root_value(&source);
    for refused in [
        refuse_final_row::<Real, _>(2, import),
        refuse_final_row::<Real, _>(1, import),
        refuse_final_row::<usize, _>(1, import),
    ] {
        assert_eq!(
            support::uncertain(refused),
            UncertaintyReason::StorageUnavailable
        );
    }
    let x = support::decided(import()).unwrap();
    assert!(x.field().same_field(&field));
    let cube = x.square().unwrap().multiply(&x).unwrap();
    assert!(
        cube.subtract(&field.constant(Real::from(2)).unwrap())
            .unwrap()
            .is_structurally_zero()
    );
    assert_eq!(
        support::decided(x.sign(&Context::strict()).unwrap()),
        RealSign::Positive
    );
}

/// At x = √2 the padded squared speed x²−1 reduces to one. Either
/// speed can require storage for both axis substitution and its remainder.
/// Joining an independent cube root must keep refusals distinct from a
/// missing embedding, then preserve the positive root on retry.
#[test]
fn source_union_speed_remainders_retry() {
    use hypersolve::{
        recursive_quadratic_field::RecursiveQuadraticField,
        selected_polynomial_field::SelectedPolynomialField,
        work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget},
    };
    let unit = support::constant(1, Real::one());
    let other = SelectedPolynomialField::from_recursive(
        support::decided(RecursiveQuadraticField::base(
            vec![support::cbrt2()],
            unit.clone(),
            unit.clone(),
        ))
        .unwrap(),
    )
    .unwrap();
    let mut coefficients = vec![Real::zero(); 13];
    coefficients[0] = Real::from(-1);
    coefficients[2] = Real::one();
    let speed = on_axis(1, 0, coefficients);
    for (first, second) in [(speed.clone(), unit.clone()), (unit, speed)] {
        let x = sqrt2();
        let base = support::decided(RecursiveQuadraticField::base(
            vec![x.clone()],
            first,
            second,
        ))
        .unwrap();
        let root = support::decided(base.retained_root_value(&x)).unwrap();
        let field = SelectedPolynomialField::from_recursive(base).unwrap();
        for mode in [support::Mode::Strict, support::Mode::Approximate] {
            let policy = Context::new(mode, support::Authority::Defer, false);
            let join = || field.joined_with(&other, &policy).unwrap();
            for skip in 0..4 {
                assert_eq!(
                    support::uncertain(refuse_matching_row::<Real, _>(13, skip, join)),
                    UncertaintyReason::StorageUnavailable
                );
            }
            let token = CancellationToken::new();
            let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                WATCH.set(Some(Layout::array::<Real>(13).unwrap()));
                CANCEL_ON_WATCH.set(Some(token.clone()));
                assert_eq!(
                    support::uncertain(join()),
                    UncertaintyReason::BudgetExhausted
                );
                assert!(WATCH.take().is_none());
                assert!(CANCEL_ON_WATCH.take().is_none());
            });
            assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
            let joined = support::decided(join());
            let value = joined.embed_recursive(&root).unwrap();
            assert_eq!(
                support::decided(value.sign(&policy).unwrap()),
                RealSign::Positive
            );
            let two = value.field().constant(2.into()).unwrap();
            let residual = value.square().unwrap().subtract(&two).unwrap();
            assert_eq!(
                support::decided(residual.sign(&policy).unwrap()),
                RealSign::Zero
            );
            assert_eq!(policy.policy.observed.get(), 0);
        }
    }
}

/// Two axes selecting √2 can share the second target axis. Their product
/// becomes x² = 2 there. A missing, out-of-range or differently selected
/// coordinate cannot supply the same correspondence.
#[test]
fn source_union_rebase_identifies_only_equal_selections() {
    use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
    let square =
        hypersolve::DenseTensorPolynomial::try_new(vec![2, 2], ints(&[0, 0, 0, 1])).unwrap();
    let field = support::decided(RecursiveQuadraticField::base(
        vec![sqrt2(), sqrt2()],
        square,
        support::constant(2, Real::one()),
    ))
    .unwrap();
    let rebase =
        |axes| support::decided(field.rebase_over_sources(vec![support::cbrt2(), sqrt2()], axes));
    for axes in [vec![1], vec![1, 2], vec![0, 1]] {
        assert!(rebase(axes).is_none());
    }
    let (_, map) = rebase(vec![1, 1]).unwrap();
    assert_eq!(map.axes(), &[1, 1]);
    let speed = map.target_base().first_speed_squared();
    assert_eq!(speed.dimensions(), &[1, 2]);
    assert_eq!(speed.coefficients(), ints(&[2, 0]));
}

/// The axes x and y select the same positive seventh root of two.
/// Mapping x⁶y⁶ to one axis requires a 13-term row and its division
/// fiber. A refusal at either step must not erase the selection. The
/// exact remainder is 2x⁵, including when transported through a join.
#[test]
fn folded_axis_coefficients_retry() {
    use hypersolve::recursive_quadratic_field::{
        RecursiveQuadraticField, recursive_embed_foreign_field, recursive_quadratic_rational_value,
    };
    use hypersolve::selected_polynomial_field::SelectedPolynomialArithmeticError;
    use hypersolve::selected_polynomial_field::SelectedPolynomialField;
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let x = support::root(&[-2, 0, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    let base = |axes| {
        let unit = support::constant(axes, Real::one());
        support::decided(RecursiveQuadraticField::base(
            vec![x.clone(); axes],
            unit.clone(),
            unit,
        ))
        .unwrap()
    };
    let source = base(2);
    let target = base(1);
    let mut terms = vec![Real::zero(); 49];
    terms[48] = Real::one();
    let polynomial = hypersolve::DenseTensorPolynomial::try_new(vec![7, 7], terms).unwrap();
    let value = recursive_quadratic_rational_value(source.retained_base(), polynomial).unwrap();
    let (rebased, map) =
        support::decided(source.rebase(target.retained_base().clone(), vec![0, 0])).unwrap();
    let first = SelectedPolynomialField::from_recursive(source.clone()).unwrap();
    let second = SelectedPolynomialField::from_recursive(target.clone()).unwrap();
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let (joined, foreign) = support::decided(
            recursive_embed_foreign_field(&source, vec![0, 0], target.clone(), &policy).unwrap(),
        )
        .unwrap();
        let native = support::decided(first.joined_with(&second, &policy).unwrap());

        let imported = first.import_recursive(&value).unwrap();
        let rebase = || map.value(&value);
        let transport = || foreign.value(&value, &joined);
        let embed = || native.embed_recursive(&value);
        for skip in 0..2 {
            let reason = UncertaintyReason::StorageUnavailable;
            assert_eq!(
                refuse_matching_row::<Real, _>(13, skip, rebase).unwrap_err(),
                reason
            );
            assert_eq!(
                refuse_matching_row::<Real, _>(13, skip, transport).unwrap_err(),
                reason
            );
            let failure = SelectedPolynomialArithmeticError::Uncertain(reason);
            assert_eq!(
                refuse_matching_row::<Real, _>(13, skip, embed).unwrap_err(),
                failure
            );
            assert_eq!(
                refuse_matching_row::<Real, _>(13, skip, || native.embed(&imported)).unwrap_err(),
                failure
            );
        }
        let token = CancellationToken::new();
        let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            WATCH.set(Some(Layout::array::<Real>(13).unwrap()));
            CANCEL_ON_WATCH.set(Some(token.clone()));
            assert_eq!(
                embed().unwrap_err(),
                SelectedPolynomialArithmeticError::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert!(WATCH.take().is_none());
            assert!(CANCEL_ON_WATCH.take().is_none());
        });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert!(rebased.same_field(&target));
        assert_eq!(
            foreign
                .base_polynomial(&support::constant(1, Real::one()))
                .unwrap_err(),
            UncertaintyReason::Unsupported
        );
        let maps: [&dyn Fn() -> hypersolve::recursive_quadratic_field::RecursiveQuadraticValue; 3] =
            [&|| rebase().unwrap(), &|| transport().unwrap(), &|| {
                embed().unwrap()
            }];
        for (query, _zeros) in maps.into_iter().zip([70, 101, 70]) {
            #[cfg(feature = "dispatch-trace")]
            let result = {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                let value = trace::with_recording(query);
                let paths = trace::take_trace();
                assert_eq!(paths.path_count("real", "constructor", "zero"), _zeros);
                assert_eq!(
                    paths.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    1
                );
                assert_eq!(paths.correlation_summary().approximation_events, 0);
                value
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let result = query();
            let result_field = result.field();
            let base = result_field.retained_base();
            assert_eq!(base.sources(), std::slice::from_ref(&x));
            let expected =
                recursive_quadratic_rational_value(base, on_axis(1, 0, ints(&[0, 0, 0, 0, 0, 2])))
                    .unwrap();
            assert!(result.subtract(&expected).unwrap().is_structurally_zero());
            assert_eq!(
                support::decided(result.sign(&policy).unwrap()),
                RealSign::Positive
            );
        }
        let replay = native.embed(&imported).unwrap();
        let direct = native.field().import_recursive(&embed().unwrap()).unwrap();
        assert_eq!(
            support::decided(replay.subtract(&direct).unwrap().sign(&policy).unwrap()),
            RealSign::Zero
        );
        assert_eq!(policy.policy.observed.get(), 0);
    }
}
