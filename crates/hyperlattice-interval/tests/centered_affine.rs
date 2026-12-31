//! Translated offset sources composed before projection through static and bounded chains.
//!
//! Explicit expectations cover cancellation, offset-space restriction, zero-dimensional
//! sources, extreme scalar representations and shared dyadic resource accounting.

#![cfg(any(
    feature = "fixed",
    feature = "rational",
    feature = "dyadic",
    feature = "float-enclosure"
))]
#[cfg(feature = "float-enclosure")]
#[path = "support/ieee.rs"]
mod ieee;
#[cfg(all(feature = "fixed", feature = "serde"))]
#[path = "support/replay.rs"]
mod replay;
use hyperlattice_interval::{
    AffineChain, AffineMap, AffineSource, CenteredVector, IntervalArithmetic, IntervalMatrix,
    IntervalVector,
};
#[cfg(any(feature = "fixed", feature = "dyadic", feature = "float-enclosure"))]
use hyperlattice_interval::{IntervalLatticeError, hyperinterval::IntervalError};

#[cfg(all(feature = "fixed", feature = "serde"))]
#[test]
/// Replay an overflowing translated source in a fresh process, then cancel its image.
/// The child checks source encoding identity, builds duplicate/difference maps and
/// round-trips that nested image locally before projecting exact zero. The parent
/// checks malformed center/domain encodings, both empty representations and units.
/// A readable marker bypasses spawn; clear it for a parent run. The parent requires a successful
/// child and a receipt for the original translated source.
fn translated_replay_revalidates_and_preserves_cancellation() {
    use hyperlattice_interval::{TranslatedBox, hyperinterval::FixedInterval};
    /// Whole-unit i64 backend whose maximum-centered radius-one source cannot project.
    type I = FixedInterval<i64, 0>;
    /// Fully qualified child test filter used in the completion receipt.
    const CASE: &str = "translated_replay_revalidates_and_preserves_cancellation";
    /// Translated-source JSON payload and child-branch marker, not cached projection data.
    const KEY: &str = "HYPERLATTICE_TRANSLATED_REPLAY";
    let p = |v| I::point(v).unwrap();
    if let Ok(payload) = std::env::var(KEY) {
        let source: TranslatedBox<I, 1> = serde_json::from_str(&payload).unwrap();
        assert_eq!(serde_json::to_string(&source).unwrap(), payload);
        assert_eq!(
            source.enclosure(&mut ()),
            Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
        );
        let image = AffineMap::new(
            IntervalMatrix::new([[p(1)], [p(1)]]).unwrap(),
            IntervalVector::new([p(0), p(0)]).unwrap(),
        )
        .unwrap()
        .image(source);
        let image = AffineMap::new(
            IntervalMatrix::new([[p(1), p(-1)]]).unwrap(),
            IntervalVector::new([p(0)]).unwrap(),
        )
        .unwrap()
        .image(image);
        let encoded = serde_json::to_string(&image).unwrap();
        let replayed: hyperlattice_interval::AffineImage<
            I,
            hyperlattice_interval::AffineImage<I, TranslatedBox<I, 1>, 2, 1>,
            1,
            2,
        > = serde_json::from_str(&encoded).unwrap();
        assert_eq!(
            replayed.enclosure(&mut ()).unwrap(),
            IntervalVector::new([p(0)]).unwrap()
        );
        replay::confirm(CASE, KEY, &payload);
        return;
    }
    let source = CenteredVector::new(
        IntervalVector::new([p(i64::MAX)]).unwrap(),
        IntervalVector::new([p(1)]).unwrap(),
    )
    .unwrap()
    .affine_source(&mut ())
    .unwrap();
    replay::run(CASE, &[(KEY, serde_json::to_string(&source).unwrap())]);
    for text in [
        "[null,[[0,0]]]",
        "[[[0,1]],null]",
        "[[[0,1]],[[-1,1]]]",
        "[[[0,0]],[[1,-1]]]",
        "[[[0,0]],[]]",
    ] {
        assert!(
            serde_json::from_str::<TranslatedBox<I, 1>>(text).is_err(),
            "{text}"
        );
    }
    let empty: TranslatedBox<I, 1> = serde_json::from_str("[null,null]").unwrap();
    assert!(empty.is_empty());
    let retained: TranslatedBox<I, 1> = serde_json::from_str("[[[9,9]],null]").unwrap();
    assert!(retained.is_empty() && retained.center().is_some());
    let constant_map = AffineMap::new(
        IntervalMatrix::new([[p(0)]]).unwrap(),
        IntervalVector::new([p(7)]).unwrap(),
    )
    .unwrap();
    for source in [empty, retained] {
        let image = constant_map.image(source);
        assert!(image.parameter_domain().is_empty());
        assert_eq!(
            image.enclosure(&mut ()).unwrap(),
            IntervalVector::empty().unwrap()
        );
    }
    let unit: TranslatedBox<I, 0> = serde_json::from_str("[[],[]]").unwrap();
    assert!(unit.enclosure(&mut ()).unwrap().is_singleton());
    assert!(
        serde_json::from_str::<TranslatedBox<FixedInterval<i32, 32>, 0>>("[null,null]").is_err()
    );
}

/// Check 153 integer center/radius sources with independent affine expectations.
/// Validate offset bounds and restriction to `[0,1]`, then duplicate with unequal
/// translations and subtract to get one. Three retained maps `x -> 2*x+1` give 15,
/// including after nonempty parameter restriction; empty restriction stays empty.
/// Also check centerless empty sources and maps from a zero-dimensional unit.
/// Each query obtains a fresh context; budget composition has separate witnesses.
fn corpus<I: IntervalArithmetic + PartialEq + core::fmt::Debug>(
    scalar: impl Fn(i32, i32) -> I,
    mut context: impl FnMut() -> I::Context,
) {
    for c in -8..=8 {
        for r in 0..=8 {
            let form = CenteredVector::new(
                IntervalVector::new([scalar(c, c)]).unwrap(),
                IntervalVector::new([scalar(r, r)]).unwrap(),
            )
            .unwrap();
            let source = form.affine_source(&mut context()).unwrap();
            assert_eq!(source.center(), form.center());
            assert_eq!(
                AffineSource::parameter_domain(&source),
                &IntervalVector::new([scalar(-r, r)]).unwrap()
            );
            assert_eq!(
                AffineSource::enclosure(&source, &mut context()).unwrap(),
                IntervalVector::new([scalar(c - r, c + r)]).unwrap()
            );
            let restriction = IntervalVector::new([scalar(0, 1)]).unwrap();
            let selected = source
                .restrict_parameters(&restriction, &mut context())
                .unwrap();
            assert_eq!(
                selected.enclosure(&mut context()).unwrap(),
                IntervalVector::new([scalar(c, c + r.min(1))]).unwrap()
            );
            let duplicate = AffineMap::new(
                IntervalMatrix::new([[scalar(1, 1)], [scalar(1, 1)]]).unwrap(),
                IntervalVector::new([scalar(1, 1), scalar(0, 0)]).unwrap(),
            )
            .unwrap();
            let difference = AffineMap::new(
                IntervalMatrix::new([[scalar(1, 1), scalar(-1, -1)]]).unwrap(),
                IntervalVector::new([scalar(0, 0)]).unwrap(),
            )
            .unwrap();
            let image = difference.image(duplicate.image(source));
            assert_eq!(
                image.enclosure(&mut context()).unwrap(),
                IntervalVector::new([scalar(1, 1)]).unwrap()
            );
            let mut chain = AffineChain::<_, _, 1, 3>::new(image);
            for _ in 0..3 {
                chain
                    .push(
                        AffineMap::new(
                            IntervalMatrix::new([[scalar(2, 2)]]).unwrap(),
                            IntervalVector::new([scalar(1, 1)]).unwrap(),
                        )
                        .unwrap(),
                    )
                    .unwrap();
            }
            assert_eq!(
                chain.enclosure(&mut context()).unwrap(),
                IntervalVector::new([scalar(15, 15)]).unwrap()
            );
            assert_eq!(
                chain
                    .restrict_parameters(&restriction, &mut context())
                    .unwrap()
                    .enclosure(&mut context())
                    .unwrap(),
                IntervalVector::new([scalar(15, 15)]).unwrap()
            );
            let empty = chain
                .restrict_parameters(&IntervalVector::empty().unwrap(), &mut context())
                .unwrap();
            assert!(empty.is_empty());
            assert!(empty.enclosure(&mut context()).unwrap().is_empty());
        }
    }
    let empty = CenteredVector::<I, 1>::empty()
        .unwrap()
        .affine_source(&mut context())
        .unwrap();
    assert!(empty.is_empty() && empty.center().is_none());
    assert!(empty.enclosure(&mut context()).unwrap().is_empty());
    assert!(
        empty
            .restrict_parameters(
                &IntervalVector::new([scalar(0, 0)]).unwrap(),
                &mut context()
            )
            .unwrap()
            .is_empty()
    );
    let unit = CenteredVector::new(
        IntervalVector::<I, 0>::new([]).unwrap(),
        IntervalVector::new([]).unwrap(),
    )
    .unwrap()
    .affine_source(&mut context())
    .unwrap();
    assert!(!unit.is_empty());
    assert!(unit.enclosure(&mut context()).unwrap().is_singleton());
    let image = AffineMap::new(
        IntervalMatrix::<I, 2, 0>::new([[], []]).unwrap(),
        IntervalVector::new([scalar(3, 3), scalar(5, 5)]).unwrap(),
    )
    .unwrap()
    .image(unit);
    assert_eq!(
        image.enclosure(&mut context()).unwrap(),
        IntervalVector::new([scalar(3, 3), scalar(5, 5)]).unwrap()
    );
}

#[cfg(feature = "fixed")]
#[test]
/// Run both fixed corpora and rescale definitions whose absolute endpoint one cannot fit.
/// Highest valid fixed scales admit half-centered, half-radius definitions and
/// translated offsets without constructing one. Multiplication by one half makes
/// the final projection representable although the original projection overflows.
fn fixed_sources_and_overflowing_original_bounds() {
    use hyperlattice_interval::hyperinterval::FixedInterval;
    corpus(
        |a, b| FixedInterval::<i32, 8>::new(a << 8, b << 8).unwrap(),
        || (),
    );
    corpus(
        |a, b| FixedInterval::<i64, 32>::new(i64::from(a) << 32, i64::from(b) << 32).unwrap(),
        || (),
    );
    /// Instantiate the no-representable-one witness for one signed endpoint/scale pair.
    /// The raw half value represents 1/2, and the exact final image is `[0,1/2]`.
    macro_rules! narrow {
        ($int:ty,$frac:literal) => {{
            /// Fixed family selected by the enclosing highest-scale macro invocation.
            type I = FixedInterval<$int, $frac>;
            let half = 1 << ($frac - 1);
            let form = CenteredVector::new(
                IntervalVector::new([I::point(half).unwrap()]).unwrap(),
                IntervalVector::new([I::point(half).unwrap()]).unwrap(),
            )
            .unwrap();
            assert_eq!(
                form.enclosure(&mut ()),
                Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
            );
            assert_eq!(I::one(), Err(IntervalError::Overflow));
            let source = form.affine_source(&mut ()).unwrap();
            assert_eq!(
                source.enclosure(&mut ()),
                Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
            );
            let image = AffineMap::new(
                IntervalMatrix::new([[I::point(half).unwrap()]]).unwrap(),
                IntervalVector::new([I::point(0).unwrap()]).unwrap(),
            )
            .unwrap()
            .image(source);
            assert_eq!(
                image.enclosure(&mut ()).unwrap().lanes().unwrap()[0].bounds(),
                Some((0, half))
            );
        }};
    }
    // Half-scale multiplication rounds the translation and offset contributions
    // separately. Both raw endpoint neighbors are observable on the public map.
    /// Signed grid whose least positive value has raw numerator one.
    type Fine = FixedInterval<i32, 31>;
    let one_raw = IntervalVector::new([Fine::point(1).unwrap()]).unwrap();
    let odd = CenteredVector::new(one_raw, one_raw)
        .unwrap()
        .affine_source(&mut ())
        .unwrap();
    let half_scale = AffineMap::new(
        IntervalMatrix::new([[Fine::point(1 << 30).unwrap()]]).unwrap(),
        IntervalVector::new([Fine::point(0).unwrap()]).unwrap(),
    )
    .unwrap();
    assert_eq!(
        half_scale
            .image(odd)
            .enclosure(&mut ())
            .unwrap()
            .lanes()
            .unwrap()[0]
            .bounds(),
        Some((-1, 2))
    );
    narrow!(i32, 31);
    narrow!(i64, 63);
}

#[cfg(feature = "rational")]
#[test]
/// Run the translated-source corpus with exact rational arithmetic.
fn rational_sources() {
    use hyperlattice_interval::hyperinterval::RationalInterval;
    corpus(
        |a, b| RationalInterval::new(a.into(), b.into()).unwrap(),
        || (),
    );
}

#[cfg(feature = "float-enclosure")]
#[test]
/// Run both IEEE corpora, then cancel a duplicated overflowing f64 source to zero.
/// The authored form and duplicated image overflow on projection. Their retained maps
/// compose before endpoint evaluation. An unqualified receiver exercises an
/// entry-free affine image and its empty offset restriction.
fn ieee_sources_and_cancelled_overflow() {
    use hyperlattice_interval::hyperinterval::{F32Enclosure, F64Enclosure};
    if !ieee::qualified() {
        /// The zero-dimensional translation and its offset restriction require no finite IEEE scalar.
        fn check_unit<I: IntervalArithmetic<Context = ()> + core::fmt::Debug + PartialEq>() {
            let unit = IntervalVector::<I, 0>::new([]).unwrap();
            let source = CenteredVector::new(unit.clone(), unit.clone())
                .unwrap()
                .affine_source(&mut ())
                .unwrap();
            let image = AffineMap::new(IntervalMatrix::new([]).unwrap(), unit.clone())
                .unwrap()
                .image(source);
            assert_eq!(image.enclosure(&mut ()).unwrap(), unit);
            let restricted = image
                .restrict_parameters(&IntervalVector::empty().unwrap(), &mut ())
                .unwrap();
            assert!(restricted.enclosure(&mut ()).unwrap().is_empty());
        }
        check_unit::<F32Enclosure>();
        check_unit::<F64Enclosure>();
        return;
    }
    corpus(|a, b| F32Enclosure::new(a as f32, b as f32).unwrap(), || ());
    corpus(
        |a, b| F64Enclosure::new(f64::from(a), f64::from(b)).unwrap(),
        || (),
    );
    /// Binary64 enclosure backend for maximum-magnitude retained cancellation.
    type I = F64Enclosure;
    let p = |x| I::point(x).unwrap();
    let form = CenteredVector::new(
        IntervalVector::new([p(f64::MAX)]).unwrap(),
        IntervalVector::new([p(f64::MAX)]).unwrap(),
    )
    .unwrap();
    assert_eq!(
        form.enclosure(&mut ()),
        Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
    );
    let source = form.affine_source(&mut ()).unwrap();
    let duplicate = AffineMap::new(
        IntervalMatrix::new([[p(1.0)], [p(1.0)]]).unwrap(),
        IntervalVector::new([p(0.0), p(0.0)]).unwrap(),
    )
    .unwrap()
    .image(source);
    assert_eq!(
        duplicate.enclosure(&mut ()),
        Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
    );
    let difference = AffineMap::new(
        IntervalMatrix::new([[p(1.0), p(-1.0)]]).unwrap(),
        IntervalVector::new([p(0.0)]).unwrap(),
    )
    .unwrap()
    .image(duplicate);
    assert_eq!(
        difference.enclosure(&mut ()).unwrap().lanes().unwrap()[0],
        p(0.0)
    );
}

#[cfg(feature = "dyadic")]
#[test]
/// Exercise offset construction at the minimum exponent and mapped-image budget retry.
/// For each measured workload, every smaller work allowance fails without changing
/// the source, while exact measured work succeeds. Literal offset and image bounds
/// supply the geometry expectations independently of the measured work count.
fn dyadic_sources_and_shared_retry() {
    use hyperlattice_interval::hyperinterval::{DyadicBudget, DyadicInterval as I};
    corpus(
        |a, b| I::new(a.into(), b.into(), 0).unwrap(),
        || DyadicBudget::new(128, 1_000_000),
    );
    let form = CenteredVector::new(
        IntervalVector::new([I::point(1.into(), i32::MIN).unwrap()]).unwrap(),
        IntervalVector::new([I::point(1.into(), i32::MIN).unwrap()]).unwrap(),
    )
    .unwrap();
    let before = form.clone();
    let mut ample = DyadicBudget::new(128, 10000);
    let source = form.affine_source(&mut ample).unwrap();
    let cost = 10000 - ample.remaining_work();
    assert!(cost > 0);
    for work in 0..cost {
        assert_eq!(
            form.affine_source(&mut DyadicBudget::new(128, work)),
            Err(IntervalLatticeError::Scalar(IntervalError::WorkExhausted))
        );
        assert_eq!(form, before);
    }
    assert_eq!(
        form.affine_source(&mut DyadicBudget::new(128, cost))
            .unwrap(),
        source
    );
    assert_eq!(
        source.parameter_domain().lanes().unwrap()[0],
        I::new((-1).into(), 1.into(), i32::MIN).unwrap()
    );
    assert_eq!(
        source
            .enclosure(&mut DyadicBudget::new(128, 10000))
            .unwrap()
            .lanes()
            .unwrap()[0],
        I::new(0.into(), 2.into(), i32::MIN).unwrap()
    );
    let point = |x: i32| I::point(x.into(), 0).unwrap();
    let form = CenteredVector::new(
        IntervalVector::new([point(1)]).unwrap(),
        IntervalVector::new([point(1)]).unwrap(),
    )
    .unwrap();
    let source = form
        .affine_source(&mut DyadicBudget::new(128, 10000))
        .unwrap();
    let image = AffineMap::new(
        IntervalMatrix::new([[point(2)]]).unwrap(),
        IntervalVector::new([point(1)]).unwrap(),
    )
    .unwrap()
    .image(source);
    let before = image.clone();
    let mut ample = DyadicBudget::new(128, 10000);
    let result = image.enclosure(&mut ample).unwrap();
    let cost = 10000 - ample.remaining_work();
    assert_eq!(
        result,
        IntervalVector::new([I::new(1.into(), 5.into(), 0).unwrap()]).unwrap()
    );
    for work in 0..cost {
        assert_eq!(
            image.enclosure(&mut DyadicBudget::new(128, work)),
            Err(IntervalLatticeError::Scalar(IntervalError::WorkExhausted))
        );
        assert_eq!(image, before);
    }
    assert_eq!(
        image.enclosure(&mut DyadicBudget::new(128, cost)).unwrap(),
        result
    );
}

#[cfg(feature = "dyadic")]
#[test]
/// Check zero-centered radius transport at five exponents, including both i32 limits.
/// Authored projection, translated projection, retained identity and subsequent sum
/// must preserve exact literal scaled bounds without unnecessary zero alignment.
fn dyadic_zero_centers_and_extreme_scale_accumulators() {
    use hyperlattice_interval::hyperinterval::{DyadicBudget, DyadicInterval as I};
    let point = |v: i32, e| I::point(v.into(), e).unwrap();
    let budget = || DyadicBudget::new(64, 10000);
    for exponent in [i32::MIN, -1000, 0, 1000, i32::MAX] {
        let form = CenteredVector::new(
            IntervalVector::new([point(0, 0), point(0, 0)]).unwrap(),
            IntervalVector::new([point(1, exponent), point(3, exponent)]).unwrap(),
        )
        .unwrap();
        let expected = IntervalVector::new([
            I::new((-1).into(), 1.into(), exponent).unwrap(),
            I::new((-3).into(), 3.into(), exponent).unwrap(),
        ])
        .unwrap();
        assert_eq!(form.enclosure(&mut budget()).unwrap(), expected);
        let source = form.affine_source(&mut budget()).unwrap();
        assert_eq!(source.enclosure(&mut budget()).unwrap(), expected);
        let identity = AffineMap::new(
            IntervalMatrix::new([[point(1, 0), point(0, 0)], [point(0, 0), point(1, 0)]]).unwrap(),
            IntervalVector::new([point(0, 0), point(0, 0)]).unwrap(),
        )
        .unwrap();
        let image = identity.image(source);
        assert_eq!(image.enclosure(&mut budget()).unwrap(), expected);
        let sum = AffineMap::new(
            IntervalMatrix::new([[point(1, 0), point(1, 0)]]).unwrap(),
            IntervalVector::new([point(0, 0)]).unwrap(),
        )
        .unwrap()
        .image(image);
        assert_eq!(
            sum.enclosure(&mut budget()).unwrap(),
            IntervalVector::new([I::new((-4).into(), 4.into(), exponent).unwrap(),]).unwrap()
        );
    }
}

/// Project a retained zero-dimensional source through a rectangular map at the
/// exact cost of one translation copy. Empty offset restrictions still win first.
#[cfg(feature = "dyadic")]
#[test]
fn translated_unit_projects_with_one_copy() {
    use hyperlattice_interval::hyperinterval::{DyadicBudget, DyadicInterval as I};
    let unit = IntervalVector::<I, 0>::new([]).unwrap();
    let source = CenteredVector::new(unit.clone(), unit)
        .unwrap()
        .affine_source(&mut DyadicBudget::new(0, 0))
        .unwrap();
    let translation = IntervalVector::new([I::point(127.into(), i32::MIN).unwrap()]).unwrap();
    let map = AffineMap::new(IntervalMatrix::new([[]]).unwrap(), translation.clone()).unwrap();
    let image = map.image(source);
    assert_eq!(
        image.enclosure(&mut DyadicBudget::new(7, 13)),
        Err(IntervalLatticeError::Scalar(IntervalError::WorkExhausted))
    );
    let mut exact = DyadicBudget::new(7, 14);
    assert_eq!(image.enclosure(&mut exact).unwrap(), translation);
    assert_eq!(exact.remaining_work(), 0);
    let empty_image = image
        .restrict_parameters(
            &IntervalVector::empty().unwrap(),
            &mut DyadicBudget::new(7, 100),
        )
        .unwrap();
    assert!(
        empty_image
            .enclosure(&mut DyadicBudget::new(0, 0))
            .unwrap()
            .is_empty()
    );
}

/// Restriction spends work intersecting offsets before copying the center.
/// Even disjoint offsets retain that center. Check every smaller budget,
/// then project the exact retry and reuse the unrestricted source.
#[cfg(feature = "dyadic")]
#[test]
fn translated_restriction_accounts_for_empty_and_retained_offsets() {
    use hyperlattice_interval::hyperinterval::{DyadicBudget, DyadicInterval as I};
    let interval =
        |a: i32, b: i32| IntervalVector::new([I::new(a.into(), b.into(), 0).unwrap()]).unwrap();
    let center = interval(5, 5);
    let source = CenteredVector::new(center.clone(), interval(2, 2))
        .unwrap()
        .affine_source(&mut DyadicBudget::new(128, 10000))
        .unwrap();
    let empty = IntervalVector::empty().unwrap();
    for (restriction, offsets, projected) in [
        (interval(1, 4), interval(1, 2), interval(6, 7)),
        (interval(3, 4), empty.clone(), empty.clone()),
        (empty.clone(), empty.clone(), empty),
    ] {
        let mut ample = DyadicBudget::new(128, 10000);
        let selected = source
            .restrict_parameters(&restriction, &mut ample)
            .unwrap();
        let cost = 10000 - ample.remaining_work();
        assert!(cost > 0);
        for work in 0..cost {
            assert_eq!(
                source.restrict_parameters(&restriction, &mut DyadicBudget::new(128, work)),
                Err(IntervalLatticeError::Scalar(IntervalError::WorkExhausted))
            );
        }
        let mut exact = DyadicBudget::new(128, cost);
        let retry = source
            .restrict_parameters(&restriction, &mut exact)
            .unwrap();
        assert_eq!(exact.remaining_work(), 0);
        assert_eq!(retry, selected);
        assert_eq!(retry.center(), Some(&center));
        assert_eq!(retry.parameter_domain(), &offsets);
        assert_eq!(retry.enclosure(&mut ample).unwrap(), projected);
        assert_eq!(source.enclosure(&mut ample).unwrap(), interval(3, 7));
    }
}
