//! Refuse coefficient storage independently of scalar arithmetic.

use super::*;
use hypersolve::OrderedFieldPolynomialContext;
use hypersolve::ordered_field_resultant::{
    BoundedOrderedFieldResultantError as Error, OrderedFieldResultantConfig as Config,
    resultant_bivariate_ordered_field as resultant,
    resultant_bivariate_perturbation_ordered_field as perturbation,
};
use std::cmp::Ordering;

/// Keep coefficient rows distinguishable from scalar and matrix scratch.
#[repr(align(128))]
#[derive(Clone, Debug, PartialEq)]
struct Term(
    /// Exact scalar carried by this coefficient.
    Real,
);

/// Compare under the requested policy and require a certified sign.
struct Field(
    /// Policy for all admission and degree checks in one attempt.
    PredicatePolicy,
);

impl OrderedFieldPolynomialContext<Term> for Field {
    /// A fixture failure is distinct from a solver workspace refusal.
    type Error = &'static str;
    /// Caller scratch does not count as field arithmetic.
    fn storage_error(_: std::collections::TryReserveError) -> Self::Error {
        "field storage"
    }
    /// A stopped work scope supplies no coefficient proof.
    fn work_error(_: hypersolve::work_budget::BudgetExceeded) -> Self::Error {
        "work exhausted"
    }
    /// Copy an exact scalar without invoking a sign or product callback.
    fn copy_coefficient(&mut self, value: &Term) -> Result<Term, Self::Error> {
        Ok(value.clone())
    }
    /// Embed a scalar without changing its value.
    fn constant(&mut self, value: &Real) -> Result<Term, Self::Error> {
        Ok(Term(value.clone()))
    }
    /// Add the represented coefficients exactly.
    fn add(&mut self, a: &Term, b: &Term) -> Result<Term, Self::Error> {
        Ok(Term(&a.0 + &b.0))
    }
    /// Multiply the represented coefficients exactly.
    fn multiply(&mut self, a: &Term, b: &Term) -> Result<Term, Self::Error> {
        Ok(Term(&a.0 * &b.0))
    }
    /// Apply the exact rational scale of a determinant step.
    fn scale(&mut self, a: &Term, scale: &Real) -> Result<Term, Self::Error> {
        Ok(Term(&a.0 * scale))
    }
    /// Preserve the actual determinant, including its magnitude.
    fn normalize_positive_scale(&mut self, _: &mut [Term]) -> Result<(), Self::Error> {
        panic!("unexpected projective normalization")
    }
    /// Only a proved sign may remove a leading term.
    fn sign(&mut self, a: &Term) -> Result<Ordering, Self::Error> {
        match hyperlimit::compare_reals(&a.0, &Real::zero(), self.0) {
            hyperlimit::PredicateOutcome::Decided {
                value,
                certainty: hyperlimit::Certainty::Exact,
                ..
            } => Ok(value),
            _ => Err("uncertified sign"),
        }
    }
    /// Use the same exact comparison when the matrix can skip a zero.
    fn sign_if_separated(&mut self, a: &Term) -> Result<Option<Ordering>, Self::Error> {
        self.sign(a).map(Some)
    }
}

/// Convert ascending integer coefficients without trimming zeros.
fn grid(rows: &[&[i64]]) -> Vec<Vec<Term>> {
    rows.iter()
        .map(|row| ints(row).into_iter().map(Term).collect())
        .collect()
}

/// The final singleton is the only coefficient allocation on two empty
/// inputs. Cancellation there must withhold the mathematical zero.
#[test]
fn cancelled_resultant_zero() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let token = CancellationToken::new();
    let run = || {
        resultant(
            &[],
            &[],
            Config::default(),
            &mut Field(PredicatePolicy::STRICT),
        )
    };
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        WATCH.set(Some(Layout::array::<Term>(1).unwrap()));
        CANCEL_ON_WATCH.set(Some(token.clone()));
        let result = run();
        assert!(WATCH.take().is_none());
        assert!(CANCEL_ON_WATCH.take().is_none());
        assert!(matches!(result, Err(Error::BudgetExhausted)), "{result:?}");
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    let retry = run().unwrap();
    assert_eq!(retry.coefficient_operations, 1);
    assert_eq!(retry.coefficients, [Term(Real::zero())]);
}

/// The ordered signs and products must agree before and after retry.
/// The shared counter also excludes approximate terminals.
#[cfg(feature = "dispatch-trace")]
fn dispatch<T>(run: impl FnOnce() -> T, [zeros, ones, comparisons, products]: [u64; 4]) {
    let trace = check_quotient_dispatch(run, 0, zeros, ones);
    assert_eq!(
        trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
        comparisons
    );
    assert_eq!(trace.path_count("real", "mul", "exact-rational"), products);
}

/// Cover the zero, constant, linear, Bézout and Sylvester routes.
/// Evaluate y²−x against y−2, y²−1 and y³−1 by their roots. These
/// give 4−x, (1−x)² and 1−x³, including determinant signs.
#[test]
fn ordinary_resultant_rows() {
    let square: &[&[i64]] = &[&[0, 0, 1], &[-1]];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (f, g, expected, calls, counts) in [
            (grid(&[]), grid(&[]), &[0][..], 1, [1, 0, 0, 0]),
            (
                grid(&[&[2], &[1]]),
                grid(&[&[1, 0, 1]]),
                &[4, 4, 1],
                24,
                [10, 6, 10, 12],
            ),
            (
                grid(square),
                grid(&[&[-2, 1]]),
                &[4, -1],
                27,
                [12, 7, 12, 13],
            ),
            (
                grid(square),
                grid(&[&[-1, 0, 1]]),
                &[1, -2, 1],
                53,
                [28, 9, 15, 30],
            ),
            (
                grid(square),
                grid(&[&[-1, 0, 0, 1]]),
                &[1, 0, 0, -1],
                581,
                [285, 13, 16, 364],
            ),
        ] {
            let run = || resultant(&f, &g, Config::default(), &mut Field(policy));
            assert!(matches!(
                refuse_row::<Term, _>(1, run),
                Err(Error::StorageUnavailable)
            ));
            if g.first().is_some_and(|row| row.len() == 3) && f[0].len() == 1 {
                // The two coefficients of 2+x move into exponentiation.
                let layout = Layout::array::<Term>(2).unwrap();
                WATCH.set(Some(layout));
                run().unwrap();
                assert_eq!(WATCH.take(), Some(layout));
            }
            let retry = run().unwrap();
            assert_eq!(retry.coefficient_operations, calls);
            assert_eq!(retry.coefficients, grid(&[expected])[0]);
            #[cfg(feature = "dispatch-trace")]
            dispatch(|| run().unwrap(), counts);
            #[cfg(not(feature = "dispatch-trace"))]
            let _ = counts;
        }
    }
}

/// A missing constant still needs its own z row. For F=(y²−x)(y−2)
/// and P=y−2, the first surviving coefficient of z((2−z)²−x) is 4−x.
/// For identical y−x inputs only z survives. Refuse a later copy too.
#[test]
fn perturbation_rows() {
    let line: &[&[i64]] = &[&[0, 1], &[-1]];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (f, g, expected, counts) in [
            (grid(&[&[]]), grid(&[]), None, [4, 2, 2, 2]),
            (
                grid(&[&[0, 0, -2, 1], &[2, -1]]),
                grid(&[&[-2, 1]]),
                Some((66, &[4, -1][..])),
                [22, 10, 18, 39],
            ),
            (
                grid(line),
                grid(line),
                Some((37, &[1][..])),
                [16, 8, 14, 19],
            ),
        ] {
            let run = || perturbation(&f, &g, Config::default(), &mut Field(policy));
            assert!(matches!(
                refuse_row::<Term, _>(1, run),
                Err(Error::StorageUnavailable)
            ));
            if expected.is_some() {
                assert!(matches!(
                    refuse_matching_row::<Term, _>(1, 6, run),
                    Err(Error::StorageUnavailable)
                ));
                assert!(matches!(
                    refuse_final_row::<Term, _>(1, run),
                    Err(Error::StorageUnavailable)
                ));
            }
            let retry = run().unwrap();
            if let Some((calls, row)) = expected {
                let report = retry.unwrap();
                assert_eq!(report.first_nonzero_power, 1);
                assert_eq!(report.coefficient_operations, calls);
                assert_eq!(report.coefficients, grid(&[row])[0]);
            } else {
                assert!(retry.is_none());
            }
            #[cfg(feature = "dispatch-trace")]
            dispatch(|| run().unwrap(), counts);
            #[cfg(not(feature = "dispatch-trace"))]
            let _ = counts;
        }
    }
}

/// A zero second input has no degree. Adding z gives it degree zero,
/// so the same cubic needs nine nominal matrix entries before the shortcut.
/// For F = 3(y−1)²(y−x), Res(F, 2(y−1)+z) = 3z²(2x−2+z).
#[test]
fn perturbation_admits_the_lifted_degrees_and_preserves_scale() {
    let cubic = grid(&[&[0, 3, -6, 3], &[-3, 6, -3]]);
    let zero = grid(&[&[0, 0, 0, 0, 0]]);
    let linear = grid(&[&[-2, 2, 0]]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut field = Field(policy);
        let config = |max_matrix_entries| Config {
            max_matrix_entries,
            ..Config::default()
        };
        let ordinary = resultant(&cubic, &zero, config(0), &mut field).unwrap();
        assert_eq!(ordinary.coefficients, [Term(Real::zero())]);
        assert!(
            perturbation(&zero, &cubic, config(0), &mut field)
                .unwrap()
                .is_none()
        );
        for (second, required, power, expected) in
            [(&zero, 9, 3, &[1][..]), (&linear, 16, 2, &[-6, 6][..])]
        {
            let limit = required - 1;
            assert!(matches!(
                perturbation(&cubic, second, config(limit), &mut field),
                Err(Error::MatrixLimit { required: need, limit: cap })
                    if (need, cap) == (required, limit)
            ));
            let result = perturbation(&cubic, second, config(required), &mut field)
                .unwrap()
                .unwrap();
            assert_eq!(result.first_nonzero_power, power);
            assert_eq!(result.coefficients, grid(&[expected])[0]);
        }
    }
}
