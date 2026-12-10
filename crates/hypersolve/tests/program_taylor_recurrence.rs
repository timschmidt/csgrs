#![cfg(feature = "taylor-model")]
//! Integral remainders bounded by interval Taylor-mode recurrences.
use hyperinterval::{DyadicBudget, DyadicInterval};
use hyperreal::Real;
use hypersolve::{
    Expr, SymbolId,
    expression_program::{
        CoefficientProgram, ExpressionBudget, ExpressionError, ExpressionProgram, TaylorError,
        TaylorModel, TaylorRequest,
    },
};
/// Fresh graph budget for compiling the source or computing and replaying coefficients.
fn g() -> ExpressionBudget {
    ExpressionBudget::new(1_000_000, 100_000_000)
}
/// Fresh scalar budget for dyadic enclosures and comparisons.
fn a() -> DyadicBudget {
    DyadicBudget::new(16384, 1_000_000_000_000)
}
/// Closed interval made by scaling the integer bounds by a common power of two.
fn d(l: i64, u: i64, e: i32) -> DyadicInterval {
    DyadicInterval::new(l.into(), u.into(), e).unwrap()
}
/// Reference the fixture variable with this identifier.
fn s(id: u32) -> Expr {
    Expr::anonymous_symbol(SymbolId(id))
}
/// Compile a single scalar output and construct its Lagrange model on the given box.
fn build(
    expr: Expr,
    variables: &[u32],
    center: Vec<DyadicInterval>,
    domain: Vec<DyadicInterval>,
    order: usize,
    precision: i32,
) -> TaylorModel {
    let ids: Vec<_> = variables.iter().map(|&v| SymbolId(v)).collect();
    ExpressionProgram::compile(&[expr], &ids, &mut g())
        .unwrap()
        .taylor_model(
            TaylorRequest {
                center,
                domain,
                order,
                precision,
            },
            &mut g(),
            &mut a(),
        )
        .unwrap()
}
/// Expand at zero over the quarter-radius interval with grid exponent −64.
fn quarter(expr: Expr, order: usize) -> TaylorModel {
    build(expr, &[7], vec![d(0, 0, 0)], vec![d(-1, 1, -2)], order, -64)
}
/// Test containment in the symmetric interval of radius two to the given power.
fn within(value: &DyadicInterval, exponent: i32) -> bool {
    value.subset_of(&d(-1, 1, exponent), &mut a()).unwrap()
}
/// Check sampled overlap with the natural source and partial-formula enclosures computed at grid −80.
fn sound_at(model: &TaylorModel, points: &[Vec<DyadicInterval>]) {
    for point in points {
        let got = model.enclose_on(point, &mut g(), &mut a()).unwrap();
        let truth = model
            .source()
            .eval_dyadic(point, -80, &mut g(), &mut a())
            .unwrap();
        assert_eq!(got.len(), model.source().definition().outputs.len());
        assert_eq!(got.len(), truth.len());
        for (got, truth) in got.iter().zip(&truth) {
            assert!(
                !got.intersection(truth, &mut a()).unwrap().is_empty(),
                "{point:?}: {got:?} misses {truth:?}"
            );
        }
        // Each degree-(n+1) bound contains the exact normalized partial at xi.
        let partials = formulas(model)
            .program()
            .eval_dyadic(point, -80, &mut g(), &mut a())
            .unwrap();
        let outputs = model.source().definition().outputs.len();
        for term in model.remainder_terms() {
            let exact = &partials[outputs + term.request_index()];
            let bound = term.coefficient_bound();
            assert!(
                !bound.intersection(exact, &mut a()).unwrap().is_empty(),
                "{point:?}: {bound:?} misses {exact:?}"
            );
        }
    }
}
/// Regenerate the partial formulas and check their request order against the retained model.
fn formulas(model: &TaylorModel) -> CoefficientProgram {
    let program = model.coefficient_program(&mut g()).unwrap();
    assert_eq!(program.requests(), model.coefficient_requests());
    program
}
/// Require identical rational coefficients where available. Otherwise bound their difference using grid −80.
fn exact_at_center(model: &TaylorModel) {
    let program = formulas(model);
    let center: Vec<_> = model
        .request()
        .center
        .iter()
        .map(|c| Real::new(c.to_rational(&mut a()).unwrap().lower().unwrap().clone()))
        .collect();
    let values = program.program().eval_real(&center, &mut g()).unwrap();
    let outputs = model.source().definition().outputs.len();
    for term in model.terms() {
        let formula = &values[outputs + term.request_index()];
        let got = term.coefficient();
        match (got.exact_rational(), formula.exact_rational()) {
            (Some(got), Some(formula)) => assert_eq!(got, formula),
            _ => {
                let enclose = |v: &Real| DyadicInterval::from_real(v, -80, &mut a()).unwrap();
                let (got, formula) = (enclose(got), enclose(formula));
                let difference = got.sub(&formula, &mut a()).unwrap();
                assert!(within(&difference, -70), "{got:?} vs {formula:?}");
            }
        }
    }
}
/// Nine dyadic samples in the closed quarter-radius interval, including both endpoints.
fn samples() -> Vec<Vec<DyadicInterval>> {
    [-8, -6, -3, -1, 0, 1, 3, 5, 8]
        .iter()
        .map(|&k| vec![d(k, k, -5)])
        .collect()
}

/// Splitting a bivariate monomial into two ordered factors gives four
/// nonnegative exponents. There are C(6 + 4, 4) = 210 splits through degree
/// six, the remainder degree of an order-five Lagrange model.
#[test]
fn bivariate_remainder_checks_the_whole_convolution_table() {
    let source =
        ExpressionProgram::compile(&[s(0) * s(1)], &[SymbolId(0), SymbolId(1)], &mut g()).unwrap();
    let build = |limit| {
        source.taylor_model(
            TaylorRequest {
                center: vec![d(0, 0, 0); 2],
                domain: vec![d(-1, 1, 0); 2],
                order: 5,
                precision: -64,
            },
            &mut ExpressionBudget::new(limit, 100_000),
            &mut a(),
        )
    };
    assert!(matches!(
        build(209),
        Err(TaylorError::Expression(ExpressionError::SizeExhausted))
    ));
    let model = build(210).unwrap();
    assert_eq!(
        model
            .enclose_on(&[d(-1, -1, -2), d(1, 1, -1)], &mut g(), &mut a())
            .unwrap(),
        vec![d(-1, -1, -3)]
    );
}

#[test]
/// Check the width thresholds, sampled consistency and center coefficients for fourteen sixth-order models.
fn every_primitive_has_a_tight_and_sound_high_order_remainder() {
    let x = || s(7);
    let one = || Expr::int(1);
    let two = || Expr::int(2);
    // Natural evaluation of the repeatedly differentiated reciprocal partial
    // gave widths near 2e26 at order 6 here; the recurrence gives about 1.2e-3.
    // Each threshold is within a factor two of the attained enclosure.
    let cases = [
        (one() / (one() + x()), -10),
        ((two() + x()).ln(), -22),
        ((two() + x()).log10(), -23),
        ((one() + x()).sqrt(), -17),
        (x().asin(), -16),
        (x().acos(), -16),
        (x().atanh(), -14),
        ((x() + two()).acosh(), -13),
        (x().sin() * x().cos(), -20),
        ((x() * x() + x()).sin(), -15),
        ((two() + x() * x()).ln(), -18),
        (-(x() - x() * x()) / (Expr::int(3) - x()), -22),
        ((one() + x()).powi(5), -60),
        // Composition through certified power images, not a quotient
        // recurrence on the wide cube, keeps this near the natural bound.
        ((one() + x()).powi(-3), -4),
    ];
    for (index, (expr, exponent)) in cases.into_iter().enumerate() {
        let model = quarter(expr, 6);
        assert!(
            within(&model.remainder()[0], exponent),
            "case {index}: {:?}",
            model.remainder()
        );
        sound_at(&model, &samples());
        exact_at_center(&model);
    }
}

#[test]
/// Compare off-origin recurrence and generated-formula coefficients for univariate and bivariate sources.
fn exact_center_coefficients_match_generated_formulas_off_zero() {
    // At center 1/8 most coefficients are irrational (ln(17/8), sin(1/8),...).
    let x = || s(7);
    let one = || Expr::int(1);
    let two = || Expr::int(2);
    let cases = [
        one() / (one() + x()),
        (two() + x()).ln(),
        (two() + x()).log10(),
        (one() + x()).sqrt(),
        x().asin(),
        x().acos(),
        x().atanh(),
        (x() + two()).acosh(),
        x().sin() * x().cos(),
        (x() * x() + x()).sin(),
        (one() + x()).powi(-3),
        (one() + x()).powi(5) - x().cos() / (two() + x().sin()),
    ];
    for expr in cases {
        // Order zero keeps only the center value; its series has no unit slot.
        let constant = build(
            expr.clone(),
            &[7],
            vec![d(1, 1, -3)],
            vec![d(0, 1, -2)],
            0,
            -64,
        );
        exact_at_center(&constant);
        assert_eq!(constant.terms().len(), 1);
        let model = build(expr, &[7], vec![d(1, 1, -3)], vec![d(0, 1, -2)], 5, -64);
        exact_at_center(&model);
        sound_at(
            &model,
            &[vec![d(0, 0, 0)], vec![d(1, 1, -3)], vec![d(1, 1, -2)]],
        );
    }
    let expr = s(7) / (s(8) + Expr::int(2)) + (s(7) * s(8)).sin() + (s(8) + Expr::int(3)).ln();
    let model = build(
        expr,
        &[7, 8],
        vec![d(1, 1, -3), d(-1, 1, -3).midpoint(&mut a()).unwrap()],
        vec![d(0, 1, -2), d(-1, 1, -2)],
        4,
        -64,
    );
    exact_at_center(&model);
}

/// Form fifteen Cartesian samples on the bivariate quarter-radius square.
fn points() -> Vec<Vec<DyadicInterval>> {
    [-8, -3, 0, 5, 8]
        .iter()
        .flat_map(|&i| [-8, 2, 8].map(|j| vec![d(i, i, -5), d(j, j, -5)]))
        .collect()
}
#[test]
/// Check tightening across orders and mixed derivatives on quotient and logarithmic sources.
fn bivariate_partials_that_natural_evaluation_could_not_bound_are_enclosed() {
    // Generated partials of x/(2+y) previously failed with a zero-containing
    // widened denominator at every order; the model now builds and tightens.
    let expr = || s(7) / (s(8) + Expr::int(2)) + (s(7) * s(8)).sin();
    let square = || vec![d(-1, 1, -2), d(-1, 1, -2)];
    let mut previous = None;
    for order in [2, 4, 6] {
        let model = build(expr(), &[7, 8], vec![d(0, 0, 0); 2], square(), order, -64);
        let remainder = model.remainder()[0].clone();
        if let Some(previous) = previous {
            assert!(remainder.subset_of(&previous, &mut a()).unwrap());
        }
        sound_at(&model, &points());
        exact_at_center(&model);
        previous = Some(remainder);
    }
    let model = build(expr(), &[7, 8], vec![d(0, 0, 0); 2], square(), 6, -64);
    assert!(
        within(&model.remainder()[0], -16),
        "{:?}",
        model.remainder()
    );
    // Mixed chain-rule weights along either axis of a nonlinear argument.
    let log = (Expr::int(2) + s(7) * s(8) + s(8) * s(8)).ln();
    let model = build(log, &[7, 8], vec![d(0, 0, 0); 2], square(), 4, -64);
    assert!(
        within(&model.remainder()[0], -10),
        "{:?}",
        model.remainder()
    );
    sound_at(&model, &points());
}

#[test]
/// Check that the square-root model completes on the coarse grid and tightens on the fine grid.
fn coarse_grids_fall_back_to_natural_partial_bounds() {
    // On the quarter grid the recurrence's rounded x*x on [3/8, 1/2] reaches
    // zero, so the square-root recurrence would divide by an enclosure of
    // zero; natural evaluation of the generated partials still applies.
    let root = || (s(7) * s(7)).sqrt();
    let coarse = build(root(), &[7], vec![d(1, 1, -1)], vec![d(3, 4, -3)], 1, -2);
    let fine = build(root(), &[7], vec![d(1, 1, -1)], vec![d(3, 4, -3)], 1, -64);
    assert!(!coarse.remainder_terms().is_empty());
    assert!(!within(&coarse.remainder()[0], -1));
    assert!(within(&fine.remainder()[0], -5), "{:?}", fine.remainder());
    let points: Vec<_> = [6, 7, 8].iter().map(|&k| vec![d(k, k, -4)]).collect();
    sound_at(&coarse, &points);
    sound_at(&fine, &points);
}

/// The second centered coefficient of x^p at one is p(p−1)/2 even when p−1 exceeds the signed exponent carrier.
#[test]
fn minimum_power_retains_exact_center_coefficients() {
    let point = vec![d(1, 1, 0)];
    let model = build(s(7).powi(i64::MIN), &[7], point.clone(), point, 2, -64);
    let p = hyperreal::Rational::from(i64::MIN);
    let expected = &p * &(&p - &hyperreal::Rational::from(1)) / hyperreal::Rational::from(2);
    let terms = model.terms();
    assert_eq!(terms.len(), 3);
    let second = &terms[2];
    assert_eq!(
        model.coefficient_requests()[second.request_index()].powers,
        [(SymbolId(7), 2)]
    );
    assert_eq!(second.coefficient().exact_rational_ref(), Some(&expected));
}
