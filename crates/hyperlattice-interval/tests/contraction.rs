//! Primitive boundary cases for identity subtraction and norm contraction margins.
//!
//! Literal endpoint assertions distinguish valid empty/unit products, unavailable
//! constants, intermediate overflow and outward IEEE evidence at the zero boundary.

#![cfg(any(feature = "fixed", feature = "float-enclosure", feature = "dyadic"))]
#[cfg(feature = "float-enclosure")]
#[path = "support/ieee.rs"]
mod ieee;
#[cfg(feature = "fixed")]
use hyperlattice_interval::IntervalArithmetic;
use hyperlattice_interval::hyperinterval::IntervalError;
use hyperlattice_interval::{IntervalLatticeError, IntervalMatrix};

#[cfg(feature = "dyadic")]
#[test]
/// A zero-dimensional margin returns the backend constant one. A nonempty
/// off-diagonal entry of Id-A requires only reflection on its own grid.
fn dyadic_constants_and_reflections_use_their_native_budgets() {
    use hyperlattice_interval::hyperinterval::{DyadicBudget, DyadicInterval as I};
    let unit = IntervalMatrix::<I, 0, 0>::new([]).unwrap();
    let one = I::point(1.into(), 0).unwrap();
    let mut zero_budget = DyadicBudget::new(0, 0);
    assert_eq!(unit.identity_minus(&mut zero_budget).unwrap(), unit);
    assert_eq!(unit.contraction_margin_one(&mut zero_budget).unwrap(), one);
    assert_eq!(
        unit.contraction_margin_infinity(&mut zero_budget).unwrap(),
        one
    );
    let zero = I::point(0.into(), 0).unwrap();
    let entry = I::new((-127).into(), 3.into(), i32::MIN).unwrap();
    let reflection = I::new((-3).into(), 127.into(), i32::MIN).unwrap();
    let matrix =
        IntervalMatrix::new([[one.clone(), entry.clone()], [zero.clone(), one.clone()]]).unwrap();
    let expected = IntervalMatrix::new([[zero.clone(), reflection], [zero.clone(), zero]]).unwrap();
    assert_eq!(
        matrix.identity_minus(&mut DyadicBudget::new(6, 1000)),
        Err(IntervalLatticeError::Scalar(IntervalError::SizeExhausted))
    );
    assert_eq!(
        matrix
            .identity_minus(&mut DyadicBudget::new(7, 1000))
            .unwrap(),
        expected
    );
    assert_eq!(
        expected
            .identity_minus(&mut DyadicBudget::new(7, 1000))
            .unwrap(),
        matrix
    );
}

#[cfg(feature = "fixed")]
#[test]
/// Check real-one representability, invalid scales and subtraction overflow.
/// Empty inputs bypass one construction; unit identity subtraction needs no one,
/// but its contraction margin does. A later off-diagonal overflow leaves the
/// source unchanged even after an earlier entry could have succeeded.
fn fixed_constants_extremes_and_unit_products() {
    use hyperlattice_interval::hyperinterval::FixedInterval;
    /// Instantiate the highest valid signed fixed scale for i32 or i64.
    /// Real one is unavailable at these scales; empty and unit expectations expose
    /// which operations construct it before attempting arithmetic.
    macro_rules! highest_scale {
        ($i:ty) => {{
            assert_eq!(<$i>::one(), Err(IntervalError::Overflow));
            let m = IntervalMatrix::new([[<$i>::point(1).unwrap()]]).unwrap();
            assert_eq!(
                m.identity_minus(&mut ()),
                Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
            );
            for result in [
                m.contraction_margin_one(&mut ()),
                m.contraction_margin_infinity(&mut ()),
            ] {
                assert_eq!(
                    result,
                    Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
                );
            }
            let empty = IntervalMatrix::<$i, 1, 1>::empty().unwrap();
            assert!(empty.identity_minus(&mut ()).unwrap().is_empty());
            assert!(empty.contraction_margin_one(&mut ()).unwrap().is_empty());
            assert!(
                empty
                    .contraction_margin_infinity(&mut ())
                    .unwrap()
                    .is_empty()
            );
            let unit = IntervalMatrix::<$i, 0, 0>::new([]).unwrap();
            assert_eq!(unit.identity_minus(&mut ()).unwrap(), unit);
            assert_eq!(
                unit.contraction_margin_one(&mut ()),
                Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
            );
        }};
    }
    highest_scale!(FixedInterval<i32, 31>);
    highest_scale!(FixedInterval<i64, 63>);
    assert_eq!(
        FixedInterval::<i32, 32>::one(),
        Err(IntervalError::InvalidScale)
    );
    assert_eq!(
        FixedInterval::<i64, 64>::one(),
        Err(IntervalError::InvalidScale)
    );
    /// Whole-unit fixed backend whose minimum raw entry cannot be negated.
    type I = FixedInterval<i32, 0>;
    let m = IntervalMatrix::new([[I::point(i32::MIN).unwrap()]]).unwrap();
    assert_eq!(
        m.identity_minus(&mut ()),
        Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
    );
    assert_eq!(
        m.contraction_margin_infinity(&mut ()),
        Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
    );
    // A later off-diagonal subtraction fails after successful earlier entries.
    let m = IntervalMatrix::new([
        [I::point(1).unwrap(), I::point(i32::MIN).unwrap()],
        [I::point(0).unwrap(); 2],
    ])
    .unwrap();
    assert_eq!(
        m.identity_minus(&mut ()),
        Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
    );
    assert_eq!(m.rows().unwrap()[0][0], I::point(1).unwrap());
}

#[cfg(feature = "float-enclosure")]
#[test]
/// Keep subnormal terms in remainders and outward norm margins for both IEEE types.
/// A row with entries one and a positive tiny value has exact margin -tiny, but
/// sequential outward arithmetic can also include zero. Neither enclosure is
/// converted into a strict-contraction status; large intermediate norms can fail.
fn subnormal_tails_and_boundary_margins_are_not_rounded_to_proofs() {
    use hyperlattice_interval::hyperinterval::{F32Enclosure, F64Enclosure};
    if !ieee::qualified() {
        /// A unit remainder has no entries, but its margin needs finite scalar one.
        fn check<
            I: hyperlattice_interval::IntervalArithmetic<Context = ()> + core::fmt::Debug + PartialEq,
        >() {
            let unit = IntervalMatrix::<I, 0, 0>::new([]).unwrap();
            assert_eq!(unit.identity_minus(&mut ()).unwrap(), unit);
            for margin in [
                IntervalMatrix::contraction_margin_one,
                IntervalMatrix::contraction_margin_infinity,
            ] {
                assert_eq!(
                    margin(&unit, &mut ()),
                    Err(IntervalError::UnqualifiedEnvironment.into())
                );
                assert!(
                    margin(&IntervalMatrix::empty().unwrap(), &mut ())
                        .unwrap()
                        .is_empty()
                );
            }
        }
        check::<F32Enclosure>();
        check::<F64Enclosure>();
        return;
    }
    /// Instantiate matching IEEE interval/scalar types and their adjacent-value checks.
    /// Use representable neighbors of one and the least positive subnormal to make
    /// outward rounding, exact zero margins and overflow independently observable.
    macro_rules! case {
        ($i:ty, $f:ty) => {{
            let p = |x| <$i>::point(x).unwrap();
            let tiny = <$f>::from_bits(1);
            let below_one = <$f>::from_bits((1.0 as $f).to_bits() - 1);
            let above_one = <$f>::from_bits((1.0 as $f).to_bits() + 1);
            let m = IntervalMatrix::new([[p(tiny)]]).unwrap();
            let expected = <$i>::new(below_one, 1.).unwrap();
            assert_eq!(
                m.identity_minus(&mut ()).unwrap().rows().unwrap()[0][0],
                expected
            );
            assert_eq!(m.contraction_margin_one(&mut ()).unwrap(), expected);
            assert_eq!(m.contraction_margin_infinity(&mut ()).unwrap(), expected);
            let m = IntervalMatrix::new([[p(-tiny)]]).unwrap();
            assert_eq!(
                m.identity_minus(&mut ()).unwrap().rows().unwrap()[0][0],
                <$i>::new(1., above_one).unwrap()
            );
            let m = IntervalMatrix::new([[p(1.)]]).unwrap();
            assert_eq!(m.contraction_margin_one(&mut ()).unwrap(), p(0.));
            let m = IntervalMatrix::new([[p(1.), p(tiny)], [p(0.), p(0.)]]).unwrap();
            // The exact margin is -tiny. Sequential outward norm/subtraction
            // includes zero and must never turn it into strict contraction.
            let result = m.contraction_margin_infinity(&mut ()).unwrap();
            assert!(p(-tiny).subset_of(&result));
            assert!(p(0.).subset_of(&result));
            let m = IntervalMatrix::new([[p(<$f>::MAX); 2]; 2]).unwrap();
            assert_eq!(
                m.contraction_margin_one(&mut ()),
                Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
            );
        }};
    }
    case!(F32Enclosure, f32);
    case!(F64Enclosure, f64);
}
