//! Resultants retain exact selected coefficient fields and typed resource limits.

/// Share the selected-field fixture constructors and certainty-tracking policies.
#[path = "support/recursive_quadratic.rs"]
#[allow(dead_code)]
mod support;

use hyperreal::{Real, RealSign};
use hypersolve::OrderedFieldPolynomialContext;
use hypersolve::classification::Classification;
use hypersolve::ordered_field_resultant::{
    BoundedOrderedFieldResultantError as Error, OrderedFieldResultantConfig as Config,
    resultant_bivariate_ordered_field as resultant,
    resultant_bivariate_perturbation_ordered_field as perturbation,
};
use hypersolve::selected_polynomial_field::SelectedPolynomialContext;
use std::cmp::Ordering;
use support::*;

/// Use exact scalar arithmetic with an optional sign failure for bounded elimination.
struct Scalars {
    /// Return a coefficient error on sign requests when set.
    fail: bool,
}

/// Check the first nonzero perturbation coefficient for separated, common and zero operands.
#[test]
fn formal_perturbation_separates_common_support_from_isolated_contacts() {
    let mut field = Scalars { fail: false };
    // F=(y²-x)(y-2). P=y-2. Res(F,P+z)=z*((2-z)²-x).
    let f = p(&[&[0, 0, -2, 1], &[2, -1]]);
    let g = p(&[&[-2, 1]]);
    let report = perturbation(&f, &g, Config::default(), &mut field)
        .unwrap()
        .unwrap();
    assert_eq!(report.first_nonzero_power, 1);
    assert_eq!(report.coefficients, vec![Real::from(4), Real::from(-1)]);
    // The selected noncommon support y²=x has no contact for x in [0,1].
    // The projection still retains the actual common-support crossing x=4.
    assert!(report.coefficient_operations > 0);
    // With no common support, the zeroth coefficient is the ordinary resultant.
    let f = p(&[&[0, 0, 1], &[-1]]);
    let report = perturbation(&f, &g, Config::default(), &mut field)
        .unwrap()
        .unwrap();
    assert_eq!(report.first_nonzero_power, 0);
    assert_eq!(report.coefficients, vec![Real::from(4), Real::from(-1)]);
    // Every root is common when P=0, including repeated roots of F.
    let report = perturbation(&f, &[], Config::default(), &mut field)
        .unwrap()
        .unwrap();
    assert_eq!(report.first_nonzero_power, 2);
    assert_eq!(report.coefficients, vec![Real::one()]);
    assert!(
        perturbation(&[], &g, Config::default(), &mut field)
            .unwrap()
            .is_none()
    );
}

/// Check the degree-drop fiber at x = 0 and the order-two term from a repeated common root.
#[test]
fn perturbation_preserves_degree_drop_boundary_and_repeated_common_support() {
    let mut field = Scalars { fail: false };
    // F=(xy-1)(y-x), P=x(xy-1). The common root 1/x escapes
    // at x=0, while the retained branch y=x has a genuine contact there.
    // Res(F,P+z)=x*z*(x³-x+z), so its first coefficient is x⁴-x².
    let report = perturbation(
        &p(&[&[0, -1], &[1, 0, 1], &[0, -1]]),
        &p(&[&[], &[-1], &[0, 1]]),
        Config::default(),
        &mut field,
    )
    .unwrap()
    .unwrap();
    assert_eq!(report.first_nonzero_power, 1);
    assert_eq!(
        report.coefficients,
        vec![0, 0, -1, 0, 1]
            .into_iter()
            .map(Real::from)
            .collect::<Vec<_>>()
    );
    // F=(y-2)², P=y-2: common-root multiplicity belongs to F.
    let report = perturbation(
        &p(&[&[4, -4, 1]]),
        &p(&[&[-2, 1]]),
        Config::default(),
        &mut field,
    )
    .unwrap()
    .unwrap();
    assert_eq!(report.first_nonzero_power, 2);
    assert_eq!(report.coefficients, vec![Real::one()]);
}

/// Verify single and double common factors and their residual projections through degree 13.
#[test]
fn perturbation_retains_multiple_common_factors_and_arbitrary_source_degree() {
    use hypersolve::{BivariatePolynomial, bivariate_arithmetic::bivariate_multiply};
    let mut field = Scalars { fail: false };
    for degree in [1_usize, 2, 5, 13] {
        let mut source = p(&[&[], &[-1]]);
        source[0].resize(degree + 1, Real::zero());
        source[0][degree] = Real::one();
        let common = BivariatePolynomial::new(p(&[&[-2, 1]]));
        let f = bivariate_multiply(&BivariatePolynomial::new(source), &common);
        let result = perturbation(
            &f.coefficients,
            &common.coefficients,
            Config::default(),
            &mut field,
        )
        .unwrap()
        .unwrap();
        assert_eq!(result.first_nonzero_power, 1);
        let sign = if degree.is_multiple_of(2) {
            Real::one()
        } else {
            Real::from(-1)
        };
        assert_eq!(
            result.coefficients,
            vec![Real::from(1_u64 << degree) * &sign, -sign]
        );
    }
    let common = BivariatePolynomial::new(p(&[&[6, -5, 1]])); // (y-2)(y-3)
    let f = bivariate_multiply(&BivariatePolynomial::new(p(&[&[0, 0, 1], &[-1]])), &common);
    let result = perturbation(
        &f.coefficients,
        &common.coefficients,
        Config::default(),
        &mut field,
    )
    .unwrap()
    .unwrap();
    assert_eq!(result.first_nonzero_power, 2);
    assert_eq!(
        result.coefficients,
        vec![36, -13, 1]
            .into_iter()
            .map(Real::from)
            .collect::<Vec<_>>()
    );
    // Equal eliminated degrees exercise the shared Bezout determinant.
    let result = perturbation(
        &p(&[&[0, -2, 1], &[2, -1]]),
        &p(&[&[-2, -1, 1]]),
        Config::default(),
        &mut field,
    )
    .unwrap()
    .unwrap();
    assert_eq!(result.first_nonzero_power, 1);
    assert_eq!(
        result.coefficients,
        vec![-2, -1, 1]
            .into_iter()
            .map(Real::from)
            .collect::<Vec<_>>()
    );
}

/// Check the exact callback threshold, matrix limit, field refusal and retry.
#[test]
fn perturbation_counts_inner_field_work_and_retries_after_exhaustion() {
    let f = p(&[&[0, 0, -2, 1], &[2, -1]]);
    let g = p(&[&[-2, 1]]);
    let mut field = Scalars { fail: false };
    let report = perturbation(&f, &g, Config::default(), &mut field)
        .unwrap()
        .unwrap();
    for limit in [0, report.coefficient_operations - 1] {
        assert!(
            matches!(perturbation(&f, &g, Config { max_coefficient_operations: limit, ..Config::default() }, &mut field), Err(Error::OperationLimit { limit: actual }) if actual == limit)
        );
    }
    let retry = perturbation(
        &f,
        &g,
        Config {
            max_coefficient_operations: report.coefficient_operations,
            ..Config::default()
        },
        &mut field,
    )
    .unwrap()
    .unwrap();
    assert_eq!(retry.first_nonzero_power, report.first_nonzero_power);
    assert_eq!(retry.coefficients, report.coefficients);
    assert_eq!(retry.coefficient_operations, report.coefficient_operations);
    assert!(matches!(
        perturbation(
            &f,
            &g,
            Config {
                max_matrix_entries: 0,
                ..Config::default()
            },
            &mut field
        ),
        Err(Error::MatrixLimit {
            required: 16,
            limit: 0
        })
    ));
    field.fail = true;
    assert!(matches!(
        perturbation(&f, &g, Config::default(), &mut field),
        Err(Error::Coefficient("coefficient authority"))
    ));
}

/// Check the coefficients a² and −1 over a selected quintic without consuming approximation.
#[test]
fn perturbation_retains_an_independently_selected_irreducible_quintic_field() {
    for policy in [TestContext::strict(), TestContext::approximate()] {
        let base = selected_base();
        // The reciprocal polynomial is Eisenstein at 2, so the selected
        // coefficient has field degree five, beyond a quadratic-tower shortcut.
        let coefficients = [-1, 2, 2, 2, 2, 2]
            .map(|n| base.constant(n.into()).unwrap())
            .to_vec();
        let Classification::Decided(field) = base
            .select(coefficients, 0.into(), 1.into(), &policy)
            .unwrap()
        else {
            panic!("one exact selected root")
        };
        let a = field.generator().unwrap();
        let c = |n| field.constant(Real::from(n)).unwrap();
        let f = vec![
            vec![c(0), c(0), a.scale(&(-1).into()).unwrap(), c(1)],
            vec![a.clone(), c(-1)],
        ];
        let g = vec![vec![a.scale(&(-1).into()).unwrap(), c(1)]];
        let mut context = SelectedPolynomialContext {
            field: field.clone(),
            policy: &policy,
        };
        let result = perturbation(&f, &g, Config::default(), &mut context)
            .unwrap()
            .unwrap();
        assert_eq!(result.first_nonzero_power, 1);
        assert_eq!(result.coefficients.len(), 2);
        for difference in [
            result.coefficients[0]
                .subtract(&a.multiply(&a).unwrap())
                .unwrap(),
            result.coefficients[1].add(&c(1)).unwrap(),
        ] {
            assert_eq!(
                difference.sign(&policy).unwrap(),
                Classification::Decided(RealSign::Zero)
            );
        }
        assert_eq!(policy.approximations(), 0);
    }
}

/// Count arithmetic and sign calls, excluding storage copies. Cancel inside one call.
struct CancellingScalars {
    /// Underlying scalar operations with configurable sign failure.
    inner: Scalars,
    /// Token shared with the enclosing computation.
    token: hypersolve::work_budget::CancellationToken,
    /// Number of charged operations entered so far.
    calls: usize,
    /// One-based charged operation that signals cancellation.
    at: usize,
}
impl CancellingScalars {
    /// Refuse work after a stop so a missed poll produces a distinct field error.
    /// The triggering operation itself delegates normally.
    fn tick(&mut self) -> Result<(), &'static str> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err("late operation");
        }
        self.calls += 1;
        if self.calls == self.at {
            self.token.cancel();
        }
        Ok(())
    }
}
impl OrderedFieldPolynomialContext<Real> for CancellingScalars {
    /// Propagate the wrapped scalar fixture diagnostic.
    type Error = &'static str;
    /// Distinguish workspace refusal from injected operation failures.
    fn storage_error(_: std::collections::TryReserveError) -> Self::Error {
        "storage unavailable"
    }
    /// A stopped work scope supplies no coefficient proof.
    fn work_error(_: hypersolve::work_budget::BudgetExceeded) -> Self::Error {
        "work exhausted"
    }
    /// Retain a coefficient without triggering arithmetic or cancellation hooks.
    fn copy_coefficient(&mut self, value: &Real) -> Result<Real, Self::Error> {
        Ok(value.clone())
    }
    /// Count an embedding before delegating it.
    fn constant(&mut self, v: &Real) -> Result<Real, Self::Error> {
        self.tick()?;
        self.inner.constant(v)
    }
    /// Count an addition before delegating it.
    fn add(&mut self, a: &Real, b: &Real) -> Result<Real, Self::Error> {
        self.tick()?;
        self.inner.add(a, b)
    }
    /// Count a product before delegating it.
    fn multiply(&mut self, a: &Real, b: &Real) -> Result<Real, Self::Error> {
        self.tick()?;
        self.inner.multiply(a, b)
    }
    /// Count an exact scaling before delegating it.
    fn scale(&mut self, a: &Real, b: &Real) -> Result<Real, Self::Error> {
        self.tick()?;
        self.inner.scale(a, b)
    }
    /// Count a full sign probe before delegating it.
    fn sign(&mut self, a: &Real) -> Result<Ordering, Self::Error> {
        self.tick()?;
        self.inner.sign(a)
    }
    /// Count a separated-sign probe before delegating it.
    fn sign_if_separated(&mut self, a: &Real) -> Result<Option<Ordering>, Self::Error> {
        self.tick()?;
        self.inner.sign_if_separated(a)
    }
    /// Fail the test if elimination attempts projective normalization.
    fn normalize_positive_scale(&mut self, _: &mut [Real]) -> Result<(), Self::Error> {
        panic!("retain actual coefficients")
    }
}

/// Cancel on each charged callback in the direct engine. No later field
/// refusal may replace that cancellation. These grids cover zero output,
/// padding before an authored term, overlapping products and Bézout sums.
#[test]
fn direct_resultant_stops_before_the_next_field_call() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    use hypersolve::{
        CurveResultantParameter as Axis, OrderedFieldResultantError,
        ordered_field_resultant_bivariate as direct,
    };

    let y = p(&[&[0, 1]]);
    let sparse = p(&[&[], &[1, 1]]);
    let quadratic = p(&[&[1, 2, 1], &[1, 1]]);
    for (f, g) in [
        (&y, &Vec::new()),
        (&sparse, &y),
        (&sparse, &sparse),
        (&quadratic, &quadratic),
    ] {
        for axis in [Axis::First, Axis::Second] {
            let mut field = CancellingScalars {
                inner: Scalars { fail: false },
                token: CancellationToken::new(),
                calls: 0,
                at: usize::MAX,
            };
            let expected = direct(f, g, axis, &mut field).unwrap();
            let calls = field.calls;
            assert!(calls > 0);
            for at in 1..=calls {
                let token = CancellationToken::new();
                field.token = token.clone();
                field.calls = 0;
                field.at = at;
                let outcome = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                    let result = direct(f, g, axis, &mut field);
                    assert!(
                        matches!(result, Err(OrderedFieldResultantError::BudgetExhausted)),
                        "{axis:?} callback {at}/{calls}: {result:?}"
                    );
                });
                assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::Cancellation);
                assert_eq!(field.calls, at);
            }
            field.calls = 0;
            field.at = usize::MAX;
            assert_eq!(direct(f, g, axis, &mut field).unwrap(), expected);
            assert_eq!(field.calls, calls);
        }
    }
}

/// A field error returned by the cancelling call itself remains authoritative.
#[test]
fn direct_resultant_preserves_the_cancelling_callbacks_own_error() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    use hypersolve::{
        CurveResultantParameter, OrderedFieldResultantError, ordered_field_resultant_bivariate,
    };
    let token = CancellationToken::new();
    let mut field = CancellingScalars {
        inner: Scalars { fail: true },
        token: token.clone(),
        calls: 0,
        at: 2,
    };
    let outcome = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        let result = ordered_field_resultant_bivariate(
            &p(&[&[1]]),
            &[],
            CurveResultantParameter::First,
            &mut field,
        );
        assert!(matches!(
            result,
            Err(OrderedFieldResultantError::Context("coefficient authority"))
        ));
    });
    assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(field.calls, 2);
}

/// Observe cancellation during arithmetic and final scanning, then reproduce the unbudgeted polynomial on retry.
#[test]
fn perturbation_does_not_publish_after_cancellation_in_the_final_coefficient_scan() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let f = p(&[&[0, 0, -2, 1], &[2, -1]]);
    let g = p(&[&[-2, 1]]);
    let complete = perturbation(&f, &g, Config::default(), &mut Scalars { fail: false })
        .unwrap()
        .unwrap();
    for at in [10, complete.coefficient_operations] {
        let token = CancellationToken::new();
        let mut field = CancellingScalars {
            inner: Scalars { fail: false },
            token: token.clone(),
            calls: 0,
            at,
        };
        let mut declined = false;
        let outcome = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let result = perturbation(&f, &g, Config::default(), &mut field);
            declined = matches!(result, Err(Error::BudgetExhausted));
            result
        });
        assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert!(
            declined,
            "the inner API must decline before publishing a completed polynomial"
        );
    }
    let retry = perturbation(&f, &g, Config::default(), &mut Scalars { fail: false })
        .unwrap()
        .unwrap();
    assert_eq!(retry.first_nonzero_power, complete.first_nonzero_power);
    assert_eq!(
        retry.coefficient_operations,
        complete.coefficient_operations
    );
    assert_eq!(retry.coefficients, complete.coefficients);
}
impl OrderedFieldPolynomialContext<Real> for Scalars {
    /// Report a deliberately refused sign or an unresolved scalar comparison.
    type Error = &'static str;
    /// Distinguish workspace refusal from injected operation failures.
    fn storage_error(_: std::collections::TryReserveError) -> Self::Error {
        "storage unavailable"
    }
    /// A stopped work scope supplies no coefficient proof.
    fn work_error(_: hypersolve::work_budget::BudgetExceeded) -> Self::Error {
        "work exhausted"
    }
    /// Retain a coefficient without triggering arithmetic or cancellation hooks.
    fn copy_coefficient(&mut self, value: &Real) -> Result<Real, Self::Error> {
        Ok(value.clone())
    }
    /// Embed by retaining the original exact scalar.
    fn constant(&mut self, value: &Real) -> Result<Real, Self::Error> {
        Ok(value.clone())
    }
    /// Add the two exact scalar coefficients.
    fn add(&mut self, a: &Real, b: &Real) -> Result<Real, Self::Error> {
        Ok(a + b)
    }
    /// Multiply the two exact scalar coefficients.
    fn multiply(&mut self, a: &Real, b: &Real) -> Result<Real, Self::Error> {
        Ok(a * b)
    }
    /// Multiply by the supplied exact scalar.
    fn scale(&mut self, value: &Real, scale: &Real) -> Result<Real, Self::Error> {
        Ok(value * scale)
    }
    /// Refuse when configured, otherwise compare the exact coefficient with zero.
    fn sign(&mut self, value: &Real) -> Result<Ordering, Self::Error> {
        if self.fail {
            Err("coefficient authority")
        } else {
            value
                .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .ok_or("undecided")
        }
    }
    /// Use the full scalar comparison for the separated-sign fixture hook.
    fn sign_if_separated(&mut self, value: &Real) -> Result<Option<Ordering>, Self::Error> {
        self.sign(value).map(Some)
    }
    /// Fail the test if a determinant calculation discards a common scale.
    fn normalize_positive_scale(&mut self, _: &mut [Real]) -> Result<(), Self::Error> {
        panic!("a determinant must retain actual coefficient values")
    }
}
/// Embed ragged integer rows in the exact scalar coefficient grid.
fn p(rows: &[&[i32]]) -> Vec<Vec<Real>> {
    rows.iter()
        .map(|r| r.iter().copied().map(Real::from).collect())
        .collect()
}

/// Check determinant sign, leading scales, zero inputs and constant powers against explicit resultants.
#[test]
fn exact_resultant_values_degeneracies_and_orientation() {
    let mut field = Scalars { fail: false };
    // Res_y(y³-x,y²-1)=(1-x)(-1-x)=x²-1.
    let f = p(&[&[0, 0, 0, 1], &[-1]]);
    let g = p(&[&[-1, 0, 1]]);
    let result = resultant(&f, &g, Config::default(), &mut field).unwrap();
    assert_eq!(result.coefficients, p(&[&[-1, 0, 1]])[0]);
    // Leading coefficient factors belong to the determinant too:
    // Res_y(2y-x,3y-1)=3x-2, without projective normalization.
    assert_eq!(
        resultant(
            &p(&[&[0, 2], &[-1]]),
            &p(&[&[-1, 3]]),
            Config::default(),
            &mut field,
        )
        .unwrap()
        .coefficients,
        vec![Real::from(-2), Real::from(3)]
    );
    // Reversing two odd-degree operands negates the actual determinant.
    let f = p(&[&[0, 1], &[-1]]);
    let g = p(&[&[-2, 1]]);
    assert_eq!(
        resultant(&f, &g, Config::default(), &mut field)
            .unwrap()
            .coefficients,
        vec![Real::from(-2), Real::one()]
    );
    assert_eq!(
        resultant(&g, &f, Config::default(), &mut field)
            .unwrap()
            .coefficients,
        vec![Real::from(2), Real::from(-1)]
    );
    let common = resultant(&f, &f, Config::default(), &mut field).unwrap();
    assert_eq!(common.coefficients, vec![Real::zero()]);
    assert_eq!(
        resultant(&[], &g, Config::default(), &mut field)
            .unwrap()
            .coefficients,
        vec![Real::zero()]
    );
    assert_eq!(
        resultant(&p(&[&[3]]), &p(&[&[2]]), Config::default(), &mut field)
            .unwrap()
            .coefficients,
        vec![Real::one()]
    );
    // Degree thirteen is an ordinary input, not a fixed low-degree family.
    let mut first = vec![vec![Real::zero(); 14], vec![Real::from(-1)]];
    first[0][13] = Real::one();
    assert_eq!(
        resultant(&first, &g, Config::default(), &mut field)
            .unwrap()
            .coefficients,
        vec![Real::from(-8192), Real::one()]
    );
    // A constant in y can still be a polynomial in retained x.
    assert_eq!(
        resultant(
            &p(&[&[0], &[1]]),
            &p(&[&[1, 0, 1]]),
            Config::default(),
            &mut field
        )
        .unwrap()
        .coefficients,
        vec![Real::zero(), Real::zero(), Real::one()]
    );
}

/// Distinguish matrix, callback and field errors and replay at the precise successful call count.
#[test]
fn resource_and_coefficient_failures_never_become_partial_polynomials() {
    let f = p(&[&[0, 1], &[-1]]);
    let g = p(&[&[-2, 1]]);
    let mut field = Scalars { fail: false };
    assert!(matches!(
        resultant(
            &f,
            &g,
            Config {
                max_coefficient_operations: 0,
                ..Config::default()
            },
            &mut field
        ),
        Err(Error::OperationLimit { limit: 0 })
    ));
    assert!(matches!(
        resultant(
            &f,
            &g,
            Config {
                max_matrix_entries: 0,
                ..Config::default()
            },
            &mut field
        ),
        Err(Error::MatrixLimit {
            required: 4,
            limit: 0
        })
    ));
    field.fail = true;
    assert!(matches!(
        resultant(&f, &g, Config::default(), &mut field),
        Err(Error::Coefficient("coefficient authority"))
    ));
    field.fail = false;
    let result = resultant(&f, &g, Config::default(), &mut field).unwrap();
    assert_eq!(result.coefficients, vec![Real::from(-2), Real::one()]);
    assert!(result.coefficient_operations > 0);
    let exact_budget = Config {
        max_coefficient_operations: result.coefficient_operations,
        ..Config::default()
    };
    let retry = resultant(&f, &g, exact_budget, &mut field).unwrap();
    assert_eq!(retry.coefficients, result.coefficients);
    assert_eq!(retry.coefficient_operations, result.coefficient_operations);
    assert!(matches!(
        resultant(
            &f,
            &g,
            Config {
                max_coefficient_operations: result.coefficient_operations - 1,
                ..Config::default()
            },
            &mut field
        ),
        Err(Error::OperationLimit { .. })
    ));
}

/// Verify x² − a when the degree-five selector has a cubic real factor.
/// The remaining quadratic has negative discriminant, so this fixture
/// exercises a reducible presentation of a degree-three field.
#[test]
fn reducible_quintic_retains_the_selected_cubic_coefficient() {
    let base = selected_base();
    let policy = TestContext::strict();
    let values = [-1, 1, 0, 0, 0, 1]
        .map(|n| base.constant(n.into()).unwrap())
        .to_vec();
    let Classification::Decided(field) = base.select(values, 0.into(), 1.into(), &policy).unwrap()
    else {
        panic!("one selected quintic root")
    };
    let a = field.generator().unwrap();
    let c = |n| field.constant(Real::from(n)).unwrap();
    // t⁵ + t − 1 = (t² − t + 1)(t³ + t² − 1).
    let square = a.multiply(&a).unwrap();
    let cubic = square.multiply(&a).unwrap().add(&square).unwrap();
    assert_sign(cubic.subtract(&c(1)).unwrap().sign(&policy), RealSign::Zero);
    let f = vec![vec![c(0), c(1)], vec![c(0)], vec![c(-1)]];
    let g = vec![vec![a.scale(&Real::from(-1)).unwrap(), c(1)]];
    let mut context = SelectedPolynomialContext {
        field: field.clone(),
        policy: &policy,
    };
    let result = resultant(&f, &g, Config::default(), &mut context).unwrap();
    assert_eq!(result.coefficients.len(), 3);
    let zero = |value: &hypersolve::selected_polynomial_field::SelectedPolynomialValue| {
        assert_eq!(
            value.sign(&policy).unwrap(),
            Classification::Decided(RealSign::Zero)
        )
    };
    zero(&result.coefficients[0].add(&a).unwrap());
    zero(&result.coefficients[1]);
    zero(&result.coefficients[2].subtract(&c(1)).unwrap());
    assert_eq!(policy.approximations(), 0);
}

/// Use the GCD of two exponents to predict the binomial coefficients, signs and repeated factors.
#[test]
fn power_resultants_preserve_all_factors_and_their_multiplicities() {
    let mut field = Scalars { fail: false };
    for m in 1_usize..=5 {
        for n in 1_usize..=5 {
            // Res_y(y^m-x,y^n-1)=(-1)^m(1-x^(n/gcd(m,n)))^gcd(m,n).
            let (mut a, mut b) = (m, n);
            while b != 0 {
                (a, b) = (b, a % b);
            }
            let common = a;
            let stride = n / common;
            let mut f = vec![vec![Real::zero(); m + 1], vec![Real::from(-1)]];
            f[0][m] = Real::one();
            let mut g = vec![vec![Real::zero(); n + 1]];
            g[0][0] = Real::from(-1);
            g[0][n] = Real::one();
            let mut expected = vec![Real::zero(); n + 1];
            let mut choose = 1_i32;
            for j in 0..=common {
                expected[j * stride] = Real::from(if (m + j).is_multiple_of(2) {
                    choose
                } else {
                    -choose
                });
                if j < common {
                    choose =
                        choose * i32::try_from(common - j).unwrap() / i32::try_from(j + 1).unwrap();
                }
            }
            assert_eq!(
                resultant(&f, &g, Config::default(), &mut field)
                    .unwrap()
                    .coefficients,
                expected,
                "degrees {m}, {n}"
            );
        }
    }
}

/// Cancellation in the last degree probe precedes the matrix admission decision.
#[test]
fn matrix_admission_preserves_cancellation_from_the_last_coefficient() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let token = CancellationToken::new();
    let mut field = CancellingScalars {
        inner: Scalars { fail: false },
        token: token.clone(),
        calls: 0,
        at: 4,
    };
    let y = p(&[&[0, 1]]);
    let config = Config {
        max_matrix_entries: 0,
        ..Config::default()
    };
    let outcome = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        let result = resultant(&y, &y, config, &mut field);
        assert!(matches!(result, Err(Error::BudgetExhausted)), "{result:?}");
    });
    assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(field.calls, 4);
    assert!(matches!(
        resultant(&y, &y, config, &mut field),
        Err(Error::MatrixLimit {
            required: 4,
            limit: 0
        })
    ));
    assert_eq!(
        resultant(&y, &y, Config::default(), &mut field)
            .unwrap()
            .coefficients,
        [Real::zero()]
    );
}
