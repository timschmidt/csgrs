//! Finite Cartesian algebra witnesses with independent integer endpoint expectations.
//!
//! Small-grid and seeded rectangular cases exercise the admitted scalar families,
//! output reuse, emptiness, ordering-visible failures and dyadic budget sharing.
//! These are finite tests, not general closure proofs or resource benchmarks.
//! Context factories deliberately provide fresh state for separate assertions;
//! the budget tests below separately exercise sharing within a composite operation.

#![cfg(any(
    feature = "fixed",
    feature = "rational",
    feature = "dyadic",
    feature = "float-enclosure"
))]
use hyperlattice_interval::{IntervalArithmetic, IntervalMatrix, IntervalVector};
#[cfg(feature = "float-enclosure")]
#[path = "support/ieee.rs"]
mod ieee;

/// Enumerate independent endpoint choices to bound a sum of products with i64 arithmetic.
///
/// The fixtures pass equal-length slices with at most three lanes and small ordered
/// i32 endpoints. Each variable occurs in one product, so the multilinear expression
/// attains extrema at corners. No interval arithmetic determines the expectation.
/// The empty dot gives (0,0). This exponential helper does not validate arbitrary
/// lengths, mask-shift bounds or integer overflow; final bounds must fit i32.
fn dot_bounds(a: &[(i32, i32)], b: &[(i32, i32)]) -> (i32, i32) {
    let mut result = (i64::MAX, i64::MIN);
    for mask in 0..(1_usize << (2 * a.len())) {
        let mut sum = 0_i64;
        for i in 0..a.len() {
            let x = if mask & (1 << i) == 0 { a[i].0 } else { a[i].1 };
            let y = if mask & (1 << (a.len() + i)) == 0 {
                b[i].0
            } else {
                b[i].1
            };
            sum += i64::from(x) * i64::from(y);
        }
        result = (result.0.min(sum), result.1.max(sum));
    }
    (result.0.try_into().unwrap(), result.1.try_into().unwrap())
}

/// Exercise exact Cartesian results on a finite small-integer grid for one scalar backend.
///
/// The scalar callback must represent the supplied inclusive integer endpoints exactly;
/// the context factory supplies independent state for each queried operation. Six scalar
/// ranges give 6^4 two-lane dot cases; each also checks matrix/row-column products.
/// All 81 point matrices with entries in -1..=1 combine with 36 two-coordinate boxes.
/// Independent corner bounds check affine outputs and their subsequent reuse. Scaling,
/// relations, transpose and zero-dimensional units have separate assertions. These
/// integer fixtures require exact representability, not merely outward containment.
fn exact_products<I: IntervalArithmetic + core::fmt::Debug + PartialEq>(
    scalar: impl Fn(i32, i32) -> I,
    mut context: impl FnMut() -> I::Context,
) {
    let inner = IntervalVector::new([scalar(-1, 1), scalar(2, 3)]).unwrap();
    let outer = IntervalVector::new([scalar(-2, 2), scalar(1, 4)]).unwrap();
    assert!(inner.interior_subset_of(&outer, &mut context()).unwrap());
    assert!(!outer.subset_of(&inner, &mut context()).unwrap());
    assert_eq!(inner.intersection(&outer, &mut context()).unwrap(), inner);
    assert_eq!(inner.hull(&outer, &mut context()).unwrap(), outer);
    let difference = outer.sub(&inner, &mut context()).unwrap();
    assert_eq!(difference.lanes(), Some(&[scalar(-3, 3), scalar(-2, 2)]));
    let m = IntervalMatrix::new([inner.into_lanes().unwrap()]).unwrap();
    let n = IntervalMatrix::new([outer.into_lanes().unwrap()]).unwrap();
    assert!(m.subset_of(&n, &mut context()).unwrap());
    assert!(m.interior_subset_of(&n, &mut context()).unwrap());
    assert!(!n.subset_of(&m, &mut context()).unwrap());
    assert_eq!(m.hull(&n, &mut context()).unwrap(), n);
    assert_eq!(m.intersection(&n, &mut context()).unwrap(), m);
    assert_eq!(
        n.sub(&m, &mut context()).unwrap().into_rows(),
        Some([difference.into_lanes().unwrap()])
    );
    let unit = IntervalMatrix::<I, 0, 2>::new([]).unwrap();
    assert!(unit.interior_subset_of(&unit, &mut context()).unwrap());
    assert_eq!(unit.into_rows(), Some([]));
    let ranges = [(-1, -1), (-1, 0), (-1, 1), (0, 0), (0, 1), (1, 1)];
    // Independent corner enumeration for each scaled coordinate, including
    // signed scalars and a scalar interval shared between coordinates.
    for a in ranges {
        for scale in ranges {
            let vector = IntervalVector::new([scalar(a.0, a.1), scalar(-a.1, -a.0)]).unwrap();
            let expected = [
                dot_bounds(&[a], &[scale]),
                dot_bounds(&[(-a.1, -a.0)], &[scale]),
            ];
            assert_eq!(
                vector
                    .scale(&scalar(scale.0, scale.1), &mut context())
                    .unwrap()
                    .into_lanes(),
                Some(expected.map(|(lo, hi)| scalar(lo, hi)))
            );
            assert!(
                vector
                    .scale(&I::empty().unwrap(), &mut context())
                    .unwrap()
                    .is_empty()
            );
        }
    }
    let unit = IntervalVector::<I, 0>::new([]).unwrap();
    assert_eq!(unit.scale(&scalar(-1, 1), &mut context()).unwrap(), unit);
    assert!(
        unit.scale(&I::empty().unwrap(), &mut context())
            .unwrap()
            .is_empty()
    );
    // Exhaust every two-lane dot product over this finite endpoint domain.
    for a0 in ranges {
        for a1 in ranges {
            for b0 in ranges {
                for b1 in ranges {
                    let a = IntervalVector::new([scalar(a0.0, a0.1), scalar(a1.0, a1.1)]).unwrap();
                    let b = IntervalVector::new([scalar(b0.0, b0.1), scalar(b1.0, b1.1)]).unwrap();
                    let expected = dot_bounds(&[a0, a1], &[b0, b1]);
                    assert_eq!(
                        a.dot(&b, &mut context()).unwrap(),
                        scalar(expected.0, expected.1)
                    );
                    let left = IntervalMatrix::new([
                        a.clone().into_lanes().unwrap(),
                        b.clone().into_lanes().unwrap(),
                    ])
                    .unwrap();
                    let right = IntervalMatrix::new([
                        [scalar(b0.0, b0.1), scalar(a0.0, a0.1)],
                        [scalar(b1.0, b1.1), scalar(a1.0, a1.1)],
                    ])
                    .unwrap();
                    let left_bounds = [[a0, a1], [b0, b1]];
                    let columns = [[b0, b1], [a0, a1]];
                    let expected_matrix = core::array::from_fn(|r| {
                        core::array::from_fn(|c| {
                            let bounds = dot_bounds(&left_bounds[r], &columns[c]);
                            scalar(bounds.0, bounds.1)
                        })
                    });
                    assert_eq!(
                        left.mul_matrix(&right, &mut context()).unwrap().rows(),
                        Some(&expected_matrix)
                    );
                    let row = IntervalMatrix::new([a.into_lanes().unwrap()]).unwrap();
                    let column = IntervalMatrix::new(b.into_lanes().unwrap().map(|x| [x])).unwrap();
                    let product = row.mul_matrix(&column, &mut context()).unwrap();
                    assert_eq!(
                        product.rows().unwrap()[0][0],
                        scalar(expected.0, expected.1)
                    );
                }
            }
        }
    }
    // Every 2x2 point matrix and every 2D input box on the same endpoint grid.
    for a in -1..=1 {
        for b in -1..=1 {
            for c in -1..=1 {
                for d in -1..=1 {
                    let matrix = IntervalMatrix::new([
                        [scalar(a, a), scalar(b, b)],
                        [scalar(c, c), scalar(d, d)],
                    ])
                    .unwrap();
                    for x in ranges {
                        for y in ranges {
                            let vector =
                                IntervalVector::new([scalar(x.0, x.1), scalar(y.0, y.1)]).unwrap();
                            let shift =
                                IntervalVector::new([scalar(2, 2), scalar(-3, -3)]).unwrap();
                            let output = matrix
                                .affine_enclosure(&vector, &shift, &mut context())
                                .unwrap();
                            let e0 = dot_bounds(&[(a, a), (b, b)], &[x, y]);
                            let e1 = dot_bounds(&[(c, c), (d, d)], &[x, y]);
                            assert_eq!(
                                output.lanes().unwrap(),
                                &[scalar(e0.0 + 2, e0.1 + 2), scalar(e1.0 - 3, e1.1 - 3)]
                            );
                            let restored = matrix
                                .transpose(&mut context())
                                .unwrap()
                                .transpose(&mut context())
                                .unwrap();
                            assert_eq!(restored, matrix);
                            // Consume generated output in another product, with independently
                            // computed expectations for its declared Cartesian enclosure.
                            let next = matrix.mul_vector(&output, &mut context()).unwrap();
                            let input = [(e0.0 + 2, e0.1 + 2), (e1.0 - 3, e1.1 - 3)];
                            let n0 = dot_bounds(&[(a, a), (b, b)], &input);
                            let n1 = dot_bounds(&[(c, c), (d, d)], &input);
                            assert_eq!(
                                next.lanes().unwrap(),
                                &[scalar(n0.0, n0.1), scalar(n1.0, n1.1)]
                            );
                        }
                    }
                }
            }
        }
    }
}

#[cfg(feature = "fixed")]
#[test]
/// Run the finite exact-product corpus for both signed fixed families at integer scale.
/// No fractional rounding is expected; the unit arithmetic context has no work budget.
fn exhaustive_fixed_exact_oracles() {
    exact_products(
        |a, b| hyperlattice_interval::hyperinterval::FixedInterval::<i32, 0>::new(a, b).unwrap(),
        || (),
    );
    exact_products(
        |a, b| {
            hyperlattice_interval::hyperinterval::FixedInterval::<i64, 0>::new(a.into(), b.into())
                .unwrap()
        },
        || (),
    );
}

#[cfg(feature = "rational")]
#[test]
/// Run the small-grid corpus with exact rational endpoints and independent integer bounds.
/// The unit context imposes no work or allocation limit on arbitrary-precision arithmetic.
fn exhaustive_rational_exact_oracles() {
    exact_products(
        |a, b| {
            hyperlattice_interval::hyperinterval::RationalInterval::new(a.into(), b.into()).unwrap()
        },
        || (),
    );
}

#[cfg(feature = "dyadic")]
#[test]
/// Run the small-grid dyadic corpus with 256-bit / 1,000,000-work-unit query budgets.
/// Each operation gets fresh state; the scalar products inside it must share that state.
fn exhaustive_dyadic_exact_oracles() {
    use hyperlattice_interval::hyperinterval::{DyadicBudget, DyadicInterval};
    exact_products(
        |a, b| DyadicInterval::new(a.into(), b.into(), 0).unwrap(),
        || DyadicBudget::new(256, 1_000_000),
    );
}

#[cfg(feature = "float-enclosure")]
#[test]
/// Run the finite integer corpus for f32 and f64 certified enclosures without slack.
/// All small integer values and results are exactly representable. Off the qualified
/// targets, a zero-dimensional unit exists but its dot product requires a scalar zero.
fn exhaustive_strict_float_exact_oracles() {
    use hyperlattice_interval::IntervalLatticeError;
    use hyperlattice_interval::hyperinterval::{F32Enclosure, F64Enclosure, IntervalError};
    if !ieee::qualified() {
        let f = IntervalVector::<F32Enclosure, 0>::new([]).unwrap();
        let d = IntervalVector::<F64Enclosure, 0>::new([]).unwrap();
        let error = IntervalLatticeError::Scalar(IntervalError::UnqualifiedEnvironment);
        assert_eq!(f.dot(&f, &mut ()), Err(error));
        assert_eq!(d.dot(&d, &mut ()), Err(error));
        return;
    }
    exact_products(|a, b| F32Enclosure::new(a as f32, b as f32).unwrap(), || ());
    exact_products(|a, b| F64Enclosure::new(a.into(), b.into()).unwrap(), || ());
}

#[cfg(feature = "fixed")]
/// Quarter-grid fixed-point checks for rounding, canonical sets and local errors.
mod fixed {
    use super::*;
    use hyperlattice_interval::hyperinterval::{FixedInterval, IntervalError};
    use hyperlattice_interval::{BoxN, IntervalLatticeError};
    /// Signed 32-bit scalar intervals with two fractional bits (one grid unit is 1/4).
    type I = FixedInterval<i32, 2>;
    /// Construct a quarter-grid interval from raw signed endpoint numerators.
    /// The fixture supplies ordered bounds; invalid construction panics through unwrap.
    fn i(a: i32, b: i32) -> I {
        I::new(a, b).unwrap()
    }

    #[test]
    /// Check outward quarter-grid dot products and distinct product/sum overflow paths.
    ///
    /// Enumerates 15^4 pairs of two-lane boxes. Independent raw integer corner sums must
    /// lie inside the separately rounded product sum, with less than two grid units of
    /// slack at either endpoint. Additional witnesses check identity multiplication,
    /// wrapped scalar causes/Display, and a local index error without a nested source.
    fn fractional_products_are_outward_and_overflow_is_typed() {
        let ranges: Vec<_> = (-2..=2)
            .flat_map(|a| (a..=2).map(move |b| (a, b)))
            .collect();
        for a in &ranges {
            for b in &ranges {
                for c in &ranges {
                    for d in &ranges {
                        let x = IntervalVector::new([i(a.0, a.1), i(b.0, b.1)]).unwrap();
                        let y = IntervalVector::new([i(c.0, c.1), i(d.0, d.1)]).unwrap();
                        let (lo, hi) = x.dot(&y, &mut ()).unwrap().bounds().unwrap();
                        let oracle = dot_bounds(&[*a, *b], &[*c, *d]);
                        assert!(lo * 4 <= oracle.0 && hi * 4 >= oracle.1);
                        // Two separately rounded products: at most two grid units of slack.
                        assert!(oracle.0 - lo * 4 < 8 && hi * 4 - oracle.1 < 8);
                        let first = dot_bounds(&[*a], &[*c]);
                        let second = dot_bounds(&[*b], &[*d]);
                        // Each raw product is on the sixteenth grid. Round each
                        // independently to quarters before summing, as the public dot does.
                        assert_eq!(lo, first.0.div_euclid(4) + second.0.div_euclid(4));
                        assert_eq!(hi, -(-first.1).div_euclid(4) - (-second.1).div_euclid(4));
                    }
                }
            }
        }
        let huge = IntervalVector::new([i(i32::MAX, i32::MAX)]).unwrap();
        let two = IntervalVector::new([i(8, 8)]).unwrap();
        assert_eq!(
            huge.dot(&two, &mut ()),
            Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
        );
        let identity = IntervalMatrix::new([[i(4, 4)]]).unwrap();
        assert_eq!(identity.mul_vector(&huge, &mut ()).unwrap(), huge);
        // Addition overflow after a representable product must also propagate.
        let huge_two = IntervalVector::new([i(i32::MAX, i32::MAX); 2]).unwrap();
        let ones = IntervalVector::new([i(4, 4); 2]).unwrap();
        let error = huge_two.dot(&ones, &mut ()).unwrap_err();
        assert_eq!(error, IntervalLatticeError::Scalar(IntervalError::Overflow));
        use core::error::Error;
        assert_eq!(
            error.source().unwrap().to_string(),
            "interval endpoint overflow"
        );
        assert_eq!(
            error.to_string(),
            "interval arithmetic failed: interval endpoint overflow"
        );
        let bad_index = identity.row(1, &mut ()).unwrap_err();
        assert!(bad_index.source().is_none());
        assert_eq!(bad_index.to_string(), "index 1 is outside dimension 1");
    }

    #[test]
    /// Distinguish empty from zero-dimensional units and reject invalid fixed scales.
    /// Checks scalar zero versus empty dot images, empty lanes, inclusion identities and
    /// a 2-by-0 times 0-by-3 product of zeros. Invalid families reject even with no entries.
    fn canonical_empty_unit_and_invalid_families() {
        let unit = IntervalVector::<I, 0>::new([]).unwrap();
        let empty = IntervalVector::<I, 0>::empty().unwrap();
        assert!(unit.is_singleton() && !unit.is_empty());
        assert!(empty.is_empty() && !empty.is_singleton());
        assert!(unit.interior_subset_of(&unit, &mut ()).unwrap());
        assert_eq!(unit.dot(&unit, &mut ()).unwrap(), i(0, 0));
        assert!(empty.dot(&unit, &mut ()).unwrap().is_empty());
        assert!(empty.subset_of(&unit, &mut ()).unwrap());
        assert!(!unit.subset_of(&empty, &mut ()).unwrap());
        let mixed = IntervalVector::new([I::empty().unwrap(), i(1, 3)]).unwrap();
        assert_eq!(mixed, BoxN::<I, 2>::empty().unwrap());
        let a = IntervalMatrix::<I, 2, 0>::new([[], []]).unwrap();
        let b = IntervalMatrix::<I, 0, 3>::new([]).unwrap();
        let product = a.mul_matrix(&b, &mut ()).unwrap();
        assert_eq!(product.rows(), Some(&[[i(0, 0); 3]; 2]));
        assert!(
            a.mul_matrix::<3>(&IntervalMatrix::empty().unwrap(), &mut ())
                .unwrap()
                .is_empty()
        );
        assert!(IntervalVector::<FixedInterval<i32, 32>, 0>::new([]).is_err());
        assert!(IntervalVector::<FixedInterval<i64, 64>, 0>::empty().is_err());
        assert!(IntervalMatrix::<FixedInterval<i32, 32>, 0, 4>::new([]).is_err());
        assert!(IntervalMatrix::<FixedInterval<i32, 32>, 3, 0>::empty().is_err());
    }

    #[test]
    /// Check exact quarter-grid relations, projections and absorbing-empty operations.
    /// Exercises both hull identities, disjoint intersection, typed row/column bounds,
    /// transpose and matrix/vector reuse. An empty affine translation avoids an otherwise
    /// overflowing product; this is an empty-domain rule, not suppression of arbitrary errors.
    fn relations_projections_and_empty_shortcuts() {
        let a = IntervalVector::new([i(-4, 4), i(0, 8)]).unwrap();
        let b = IntervalVector::new([i(-2, 2), i(2, 6)]).unwrap();
        assert!(b.interior_subset_of(&a, &mut ()).unwrap());
        assert!(!a.interior_subset_of(&a, &mut ()).unwrap());
        assert_eq!(a.hull(&b, &mut ()).unwrap(), a);
        assert_eq!(a.intersection(&b, &mut ()).unwrap(), b);
        let disjoint = IntervalVector::new([i(5, 6), i(2, 3)]).unwrap();
        let empty = a.intersection(&disjoint, &mut ()).unwrap();
        assert!(empty.is_empty());
        assert_eq!(empty.hull(&a, &mut ()).unwrap(), a);
        assert_eq!(a.hull(&empty, &mut ()).unwrap(), a);
        assert!(empty.hull(&empty, &mut ()).unwrap().is_empty());
        assert!(a.add(&empty, &mut ()).unwrap().is_empty());
        assert!(empty.sub(&a, &mut ()).unwrap().is_empty());
        assert_eq!(
            a.sub(&b, &mut ()).unwrap().lanes(),
            Some(&[i(-6, 6), i(-6, 6)])
        );
        let m = IntervalMatrix::new([a.into_lanes().unwrap(), b.into_lanes().unwrap()]).unwrap();
        assert_eq!(m.row(1, &mut ()).unwrap(), b);
        assert_eq!(
            m.column(0, &mut ()).unwrap().lanes(),
            Some(&[i(-4, 4), i(-2, 2)])
        );
        let e = IntervalMatrix::<I, 2, 2>::empty().unwrap();
        assert!(e.row(0, &mut ()).unwrap().is_empty());
        assert!(e.column(0, &mut ()).unwrap().is_empty());
        assert_eq!(
            e.row(2, &mut ()),
            Err(IntervalLatticeError::IndexOutOfBounds {
                index: 2,
                dimension: 2
            })
        );
        assert_eq!(
            m.column(2, &mut ()),
            Err(IntervalLatticeError::IndexOutOfBounds {
                index: 2,
                dimension: 2
            })
        );
        assert!(e.transpose(&mut ()).unwrap().is_empty());
        assert_eq!(m.hull(&e, &mut ()).unwrap(), m);
        assert_eq!(e.hull(&m, &mut ()).unwrap(), m);
        assert!(e.hull(&e, &mut ()).unwrap().is_empty());
        assert!(e.subset_of(&m, &mut ()).unwrap());
        assert!(e.interior_subset_of(&m, &mut ()).unwrap());
        assert!(!m.subset_of(&e, &mut ()).unwrap());
        assert!(!m.interior_subset_of(&m, &mut ()).unwrap());
        assert_eq!(m.intersection(&m, &mut ()).unwrap(), m);
        assert!(m.intersection(&e, &mut ()).unwrap().is_empty());
        assert!(m.add(&e, &mut ()).unwrap().is_empty());
        let zero = IntervalMatrix::new([[i(0, 0); 2]; 2]).unwrap();
        assert_eq!(m.sub(&zero, &mut ()).unwrap(), m);
        assert_eq!(m.add(&zero, &mut ()).unwrap(), m);
        assert!(m.mul_vector(&empty, &mut ()).unwrap().is_empty());
        let huge = IntervalMatrix::new([[i(i32::MAX, i32::MAX)]]).unwrap();
        let two = IntervalVector::new([i(8, 8)]).unwrap();
        assert!(
            huge.affine_enclosure(&two, &IntervalVector::empty().unwrap(), &mut ())
                .unwrap()
                .is_empty()
        );
    }
}

#[cfg(feature = "dyadic")]
#[test]
/// Show that matrix rows and accounted copies share a caller's dyadic budget.
///
/// Measure one row's work, then give the whole matrix only that allowance and require
/// WorkExhausted. A fresh larger budget yields the independent literal result (-17,146).
/// Transpose/projections/hulls and other operations reject zero work; a small size cap
/// also fails. Retrying unchanged operands succeeds. This checks deterministic budget
/// units and typed failures, not wall time, allocation bytes or cancellation.
fn shared_budget_copies_exhaustion_and_retry() {
    use hyperlattice_interval::IntervalLatticeError;
    use hyperlattice_interval::hyperinterval::{DyadicBudget, DyadicInterval as I, IntervalError};
    let i = |n: i32| I::point(n.into(), 0).unwrap();
    let a = IntervalMatrix::new([[i(2), i(-3)], [i(5), i(7)]]).unwrap();
    let x = IntervalVector::new([i(11), i(13)]).unwrap();
    let mut one_row_budget = DyadicBudget::new(256, 1_000_000);
    let row = IntervalVector::new([i(2), i(-3)]).unwrap();
    row.dot(&x, &mut one_row_budget).unwrap();
    let spent = 1_000_000 - one_row_budget.remaining_work();
    let mut insufficient = DyadicBudget::new(256, spent);
    assert_eq!(
        a.mul_vector(&x, &mut insufficient),
        Err(IntervalLatticeError::Scalar(IntervalError::WorkExhausted))
    );
    let result = a
        .mul_vector(&x, &mut DyadicBudget::new(256, 1_000_000))
        .unwrap();
    assert_eq!(result.lanes(), Some(&[i(-17), i(146)]));
    assert_eq!(
        a.transpose(&mut DyadicBudget::new(256, 0)),
        Err(IntervalLatticeError::Scalar(IntervalError::WorkExhausted))
    );
    assert!(a.row(0, &mut DyadicBudget::new(256, 0)).is_err());
    assert!(a.column(0, &mut DyadicBudget::new(256, 0)).is_err());
    assert!(
        a.hull(
            &IntervalMatrix::empty().unwrap(),
            &mut DyadicBudget::new(256, 0)
        )
        .is_err()
    );
    assert!(
        x.hull(
            &IntervalVector::empty().unwrap(),
            &mut DyadicBudget::new(256, 0)
        )
        .is_err()
    );
    for error in [
        a.mul_matrix(&a, &mut DyadicBudget::new(256, 0))
            .unwrap_err(),
        a.hull(&a, &mut DyadicBudget::new(256, 0)).unwrap_err(),
        a.intersection(&a, &mut DyadicBudget::new(256, 0))
            .unwrap_err(),
        a.subset_of(&a, &mut DyadicBudget::new(256, 0)).unwrap_err(),
        x.hull(&x, &mut DyadicBudget::new(256, 0)).unwrap_err(),
        x.intersection(&x, &mut DyadicBudget::new(256, 0))
            .unwrap_err(),
        x.subset_of(&x, &mut DyadicBudget::new(256, 0)).unwrap_err(),
        a.affine_enclosure(&x, &x, &mut DyadicBudget::new(256, 0))
            .unwrap_err(),
    ] {
        assert_eq!(
            error,
            IntervalLatticeError::Scalar(IntervalError::WorkExhausted)
        );
    }
    assert!(
        a.mul_vector(&x, &mut DyadicBudget::new(1, 1_000_000))
            .is_err()
    );
    assert_eq!(
        a.mul_vector(&x, &mut DyadicBudget::new(256, 1_000_000))
            .unwrap(),
        result
    );
}

#[cfg(feature = "dyadic")]
/// Scaling an empty product never visits a coordinate. With no coordinates,
/// a nonempty scalar preserves the unit product while an empty scalar erases it.
#[test]
fn empty_scale_preserves_empty_and_distinguishes_the_unit_product() {
    use hyperlattice_interval::hyperinterval::{DyadicBudget, DyadicInterval as I};
    let mut budget = DyadicBudget::new(0, 0);
    let scalar = I::point(5.into(), 0).unwrap();
    let empty = IntervalVector::<I, 2>::empty().unwrap();
    assert_eq!(empty.scale(&scalar, &mut budget).unwrap(), empty);
    let unit = IntervalVector::<I, 0>::new([]).unwrap();
    let void = IntervalVector::<I, 0>::empty().unwrap();
    assert_eq!(unit.scale(&scalar, &mut budget).unwrap(), unit);
    assert_eq!(unit.scale(&I::empty(), &mut budget).unwrap(), void);
    assert_eq!(void.scale(&scalar, &mut budget).unwrap(), void);
    assert_ne!(unit, void);
}

#[cfg(feature = "dyadic")]
#[test]
/// Check exact work-boundary behavior for a two-coordinate dyadic scaling fixture.
/// Measured work completes with zero remaining; one fewer unit fails and a fresh larger
/// budget reproduces the result. Extreme endpoint products give the independent
/// lane bounds [-9/4, 3/2] and [-21/8, 7/4].
fn vector_scale_shares_work_across_coordinates_and_retries() {
    use hyperlattice_interval::IntervalLatticeError;
    use hyperlattice_interval::hyperinterval::{DyadicBudget, DyadicInterval as I, IntervalError};
    let x = IntervalVector::new([
        I::new((-2).into(), 3.into(), -1).unwrap(),
        I::new(4.into(), 7.into(), -2).unwrap(),
    ])
    .unwrap();
    let scalar = I::new((-3).into(), 2.into(), -1).unwrap();
    let mut measured = DyadicBudget::new(256, 1_000_000);
    let expected = x.scale(&scalar, &mut measured).unwrap();
    assert_eq!(
        expected.lanes(),
        Some(&[
            I::new((-9).into(), 6.into(), -2).unwrap(),
            I::new((-21).into(), 14.into(), -3).unwrap(),
        ])
    );
    let work = 1_000_000 - measured.remaining_work();
    let mut exact = DyadicBudget::new(256, work);
    assert_eq!(x.scale(&scalar, &mut exact).unwrap(), expected);
    assert_eq!(exact.remaining_work(), 0);
    assert_eq!(
        x.scale(&scalar, &mut DyadicBudget::new(256, work - 1)),
        Err(IntervalLatticeError::Scalar(IntervalError::WorkExhausted))
    );
    assert_eq!(
        x.scale(&scalar, &mut DyadicBudget::new(256, 1_000_000))
            .unwrap(),
        expected
    );
}

/// Check 512 deterministic 2-by-3 times 3-by-2 products and downstream vector use.
///
/// A fixed xorshift seed generates small inclusive integer ranges with explicit zero
/// lanes. Corner enumeration independently bounds each dot; column projections and
/// signed-diagonal reuse must match. Clone verifies retained values, not serialization.
/// The scalar callback must preserve integer endpoints exactly and each query gets
/// fresh context. Zero output/shared dimensions and empty operands are also checked;
/// the seeded sample is neither an exhaustive domain nor an external fuzz campaign.
fn rectangular_products_and_composition<I: IntervalArithmetic + core::fmt::Debug + PartialEq>(
    scalar: impl Fn(i32, i32) -> I,
    mut context: impl FnMut() -> I::Context,
) {
    let mut seed = 0x1234_87ab_c992_u64;
    for case in 0..512 {
        let mut range = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            if seed.is_multiple_of(3) {
                (0, 0)
            } else {
                let a = (seed % 7) as i32 - 3;
                (a, a + ((seed >> 16) % 4) as i32)
            }
        };
        let aa: [[(i32, i32); 3]; 2] = core::array::from_fn(|_| core::array::from_fn(|_| range()));
        let bb: [[(i32, i32); 2]; 3] = core::array::from_fn(|_| core::array::from_fn(|_| range()));
        let a = IntervalMatrix::new(aa.map(|row| row.map(|(a, b)| scalar(a, b)))).unwrap();
        let b = IntervalMatrix::new(bb.map(|row| row.map(|(a, b)| scalar(a, b)))).unwrap();
        let expected = IntervalMatrix::new(core::array::from_fn(|r| {
            core::array::from_fn(|k| {
                let col = bb.map(|row| row[k]);
                let (lo, hi) = dot_bounds(&aa[r], &col);
                scalar(lo, hi)
            })
        }))
        .unwrap();
        let actual = a.mul_matrix(&b, &mut context()).unwrap();
        assert_eq!(actual, expected, "case {case}");
        let rebuilt = a.clone();
        assert_eq!(rebuilt.mul_matrix(&b, &mut context()).unwrap(), actual);
        for column in 0..2 {
            let v = b.column(column, &mut context()).unwrap();
            let actual = a.mul_vector(&v, &mut context()).unwrap();
            assert_eq!(actual, expected.column(column, &mut context()).unwrap());
            // Consume generated output, with independent signed-diagonal bounds.
            let next =
                IntervalMatrix::new([[scalar(1, 1), scalar(0, 0)], [scalar(0, 0), scalar(-1, -1)]])
                    .unwrap();
            let col = bb.map(|row| row[column]);
            let (lo0, hi0) = dot_bounds(&aa[0], &col);
            let (lo1, hi1) = dot_bounds(&aa[1], &col);
            let transformed = IntervalVector::new([scalar(lo0, hi0), scalar(-hi1, -lo1)]).unwrap();
            assert_eq!(
                next.mul_vector(&actual, &mut context()).unwrap(),
                transformed,
                "composed case {case}, column {column}"
            );
        }
    }
    let unit = IntervalMatrix::<I, 2, 0>::new([[], []]).unwrap();
    let unit_vector = IntervalVector::<I, 0>::new([]).unwrap();
    assert_eq!(
        unit.mul_vector(&unit_vector, &mut context())
            .unwrap()
            .lanes(),
        Some(&[scalar(0, 0), scalar(0, 0)])
    );
    let zero_rows = IntervalMatrix::<I, 0, 2>::new([]).unwrap();
    let vector = IntervalVector::new([scalar(1, 1), scalar(2, 2)]).unwrap();
    assert_eq!(
        zero_rows
            .mul_vector(&vector, &mut context())
            .unwrap()
            .lanes(),
        Some(&[])
    );
    let empty = IntervalMatrix::<I, 2, 2>::empty().unwrap();
    assert!(
        empty
            .mul_vector(&vector, &mut context())
            .unwrap()
            .is_empty()
    );
    assert!(empty.mul_matrix(&empty, &mut context()).unwrap().is_empty());
    assert!(
        unit.mul_vector(&IntervalVector::empty().unwrap(), &mut context())
            .unwrap()
            .is_empty()
    );
}

#[cfg(feature = "fixed")]
#[test]
/// Run rectangular composition for i32 integer and i64 sixteen-fractional-bit storage.
/// The latter callback shifts integer endpoints exactly; this corpus does not round them.
fn rectangular_fixed_products() {
    use hyperlattice_interval::hyperinterval::FixedInterval;
    rectangular_products_and_composition(|a, b| FixedInterval::<i32, 0>::new(a, b).unwrap(), || ());
    rectangular_products_and_composition(
        |a, b| FixedInterval::<i64, 16>::new(i64::from(a) << 16, i64::from(b) << 16).unwrap(),
        || (),
    );
}
#[cfg(feature = "float-enclosure")]
#[test]
/// Check both rectangular corpora on qualified targets. Otherwise a 2×0 by 0×3
/// product must report the scalar environment failure for its first output zero.
fn rectangular_ieee_products() {
    use hyperlattice_interval::IntervalLatticeError;
    use hyperlattice_interval::hyperinterval::{F32Enclosure, F64Enclosure, IntervalError};
    if ieee::qualified() {
        rectangular_products_and_composition(
            |a, b| F32Enclosure::new(a as f32, b as f32).unwrap(),
            || (),
        );
        rectangular_products_and_composition(
            |a, b| F64Enclosure::new(f64::from(a), f64::from(b)).unwrap(),
            || (),
        );
    } else {
        let error = IntervalLatticeError::Scalar(IntervalError::UnqualifiedEnvironment);
        let f = IntervalMatrix::<F32Enclosure, 2, 0>::new([[], []]).unwrap();
        let d = IntervalMatrix::<F64Enclosure, 2, 0>::new([[], []]).unwrap();
        assert_eq!(
            f.mul_matrix::<3>(&IntervalMatrix::new([]).unwrap(), &mut ()),
            Err(error)
        );
        assert_eq!(
            d.mul_matrix::<3>(&IntervalMatrix::new([]).unwrap(), &mut ()),
            Err(error)
        );
    }
}
#[cfg(feature = "rational")]
#[test]
/// Run the deterministic rectangular corpus with exact rational interval endpoints.
/// Independent integer corner expectations are converted only at the comparison edge.
fn rectangular_rational_products() {
    use hyperlattice_interval::hyperinterval::RationalInterval;
    rectangular_products_and_composition(
        |a, b| RationalInterval::new(a.into(), b.into()).unwrap(),
        || (),
    );
}
#[cfg(feature = "dyadic")]
#[test]
/// Run the rectangular corpus with fresh 1024-bit / 10,000,000-work-unit query budgets.
/// Nested scalar work shares each budget; these allowances are not timing measurements.
fn rectangular_dyadic_products() {
    use hyperlattice_interval::hyperinterval::{DyadicBudget, DyadicInterval};
    rectangular_products_and_composition(
        |a, b| DyadicInterval::new(a.into(), b.into(), 0).unwrap(),
        || DyadicBudget::new(1024, 10_000_000),
    );
}

#[cfg(feature = "dyadic")]
#[test]
/// Disjoint first coordinates decide both inclusion queries. Intersection still
/// visits the next coordinate before canonicalizing the empty product. Reversing
/// the lanes must surface the size failure first, even for the Boolean queries.
fn ordered_relations_stop_before_unaffordable_lanes() {
    use hyperlattice_interval::IntervalLatticeError;
    use hyperlattice_interval::hyperinterval::{DyadicBudget, DyadicInterval as I, IntervalError};
    let point = |n: i32| I::point(n.into(), 0).unwrap();
    let source = [point(1), point(257)];
    let target = [point(3), point(257)];
    let small = || DyadicBudget::new(8, 1_000);
    let failure = IntervalLatticeError::Scalar(IntervalError::SizeExhausted);
    for reversed in [false, true] {
        let mut a = source.clone();
        let mut b = target.clone();
        if reversed {
            a.reverse();
            b.reverse();
        }
        let m = IntervalMatrix::new(a.clone().map(|x| [x])).unwrap();
        let n = IntervalMatrix::new(b.clone().map(|x| [x])).unwrap();
        let x = IntervalVector::new(a).unwrap();
        let y = IntervalVector::new(b).unwrap();
        let expected = if reversed { Err(failure) } else { Ok(false) };
        assert_eq!(x.subset_of(&y, &mut small()), expected);
        assert_eq!(m.subset_of(&n, &mut small()), expected);
        assert_eq!(x.interior_subset_of(&y, &mut small()), expected);
        assert_eq!(m.interior_subset_of(&n, &mut small()), expected);
        assert_eq!(x.intersection(&y, &mut small()), Err(failure));
        assert_eq!(m.intersection(&n, &mut small()), Err(failure));
        let mut retry = DyadicBudget::new(32, 1_000);
        assert!(x.intersection(&y, &mut retry).unwrap().is_empty());
        assert!(m.intersection(&n, &mut retry).unwrap().is_empty());
        assert!(!x.subset_of(&y, &mut retry).unwrap());
        assert!(!m.interior_subset_of(&n, &mut retry).unwrap());
    }
}
