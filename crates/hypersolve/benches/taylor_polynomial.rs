//! Completed polynomial-map proofs from an existing seed versus fresh differentiation.
//! Both paths retain exact coefficients and certify the same function/domain/order.
//! Polynomial cases have identical ranges. The nonlinear case has an explicit
//! common width limit; its distinct certified widths are printed, not hidden.
use criterion::Criterion;
use hyperinterval::{DyadicBudget, DyadicInterval};
use hyperreal::{Rational, Real};
use hypersolve::{
    Expr, SymbolId,
    expression_program::{
        ExpressionBudget, ExpressionProgram, TaylorModel, TaylorPolynomialModel, TaylorRequest,
    },
};
use std::{hint::black_box, sync::Arc};
/// Start a fresh graph budget for each model or program construction.
fn graph() -> ExpressionBudget {
    ExpressionBudget::new(1_000_000, 100_000_000)
}
/// Start a fresh budget for dyadic enclosure work at up to 16,384 bits.
fn arithmetic() -> DyadicBudget {
    DyadicBudget::new(16384, 1_000_000_000_000)
}
/// Build a closed box component from integer endpoints on one binary grid.
fn d(l: i64, u: i64, e: i32) -> DyadicInterval {
    DyadicInterval::new(l.into(), u.into(), e).unwrap()
}
/// A prepared scalar model, a polynomial in its output, and an independent direct expression.
struct Case {
    /// Criterion group suffix naming the compared computation.
    name: &'static str,
    /// Inner certificate prepared outside the timed substitution.
    seed: Arc<TaylorModel>,
    /// One-variable polynomial applied to the ordered seed output.
    map: ExpressionProgram,
    /// Direct expression for the composite as a function of the source variable.
    native: ExpressionProgram,
    /// Shared expansion center, input box, degree and enclosure grid.
    request: TaylorRequest,
    /// Expected constant, linear and quadratic coefficients around the chosen center.
    coefficients: [Real; 3],
    /// Attained minimum and maximum of the composite on its input box.
    extrema: [Rational; 2],
    /// Exact dyadic image for either polynomial fixture. The reciprocal square uses a width limit.
    exact_range: Option<DyadicInterval>,
}
/// Prepare a centered quadratic, a product with cancelling square roots, and a squared reciprocal.
fn cases() -> Vec<Case> {
    let x = Expr::anonymous_symbol(SymbolId(7));
    let u = Expr::anonymous_symbol(SymbolId(9));
    let root = Real::from(2).sqrt().unwrap();
    let f = Expr::int(1) / (Expr::int(1) - x.clone());
    let definitions = [
        (
            "centered_logistic",
            x.clone(),
            u.clone() * (Expr::int(1) - u.clone()),
            x.clone() * (Expr::int(1) - x.clone()),
            d(1, 1, -1),
            d(0, 1, 0),
            [
                Real::from(Rational::from(1) / Rational::from(4)),
                Real::zero(),
                Real::from(-1),
            ],
            [Rational::from(0), Rational::from(1) / Rational::from(4)],
            Some(d(0, 1, -2)),
        ),
        (
            "algebraic_product",
            x.clone() + Expr::real(root.clone()),
            u.clone() * (u.clone() - Expr::real(Real::from(2) * root)),
            x.clone() * x.clone() - Expr::int(2),
            d(0, 0, 0),
            d(-1, 1, 0),
            [Real::from(-2), Real::zero(), Real::one()],
            [Rational::from(-2), Rational::from(-1)],
            Some(d(-2, -1, 0)),
        ),
        (
            "reciprocal_square",
            f.clone(),
            u.clone() * u,
            f.clone() * f,
            d(0, 0, 0),
            d(-1, 1, -4),
            [Real::one(), Real::from(2), Real::from(3)],
            [
                Rational::from(256) / Rational::from(289),
                Rational::from(256) / Rational::from(225),
            ],
            None,
        ),
    ];
    definitions
        .into_iter()
        .map(
            |(name, seed, map, native, center, domain, coefficients, extrema, exact_range)| {
                let request = TaylorRequest {
                    center: vec![center],
                    domain: vec![domain],
                    order: 2,
                    precision: -64,
                };
                let seed =
                    ExpressionProgram::compile(&[seed], &[SymbolId(7)], &mut graph()).unwrap();
                let seed = Arc::new(
                    seed.taylor_model(request.clone(), &mut graph(), &mut arithmetic())
                        .unwrap(),
                );
                Case {
                    name,
                    seed,
                    map: ExpressionProgram::compile(&[map], &[SymbolId(9)], &mut graph()).unwrap(),
                    native: ExpressionProgram::compile(&[native], &[SymbolId(7)], &mut graph())
                        .unwrap(),
                    request,
                    coefficients,
                    extrema,
                    exact_range,
                }
            },
        )
        .collect()
}
/// Check all three coefficients and containment of both extrema on both paths. Require the exact polynomial image or a width of at most one half for the reciprocal square.
fn validate(case: &Case) {
    let reused = TaylorPolynomialModel::new(
        case.seed.clone(),
        case.map.clone(),
        &mut graph(),
        &mut arithmetic(),
    )
    .unwrap();
    let rebuilt = case
        .native
        .taylor_model(case.request.clone(), &mut graph(), &mut arithmetic())
        .unwrap();
    for (degree, expected) in case.coefficients.iter().enumerate() {
        let powers = if degree == 0 {
            vec![]
        } else {
            vec![(SymbolId(7), degree)]
        };
        assert_eq!(reused.terms(0).unwrap().get(&powers), Some(expected));
        let term = rebuilt
            .terms()
            .iter()
            .find(|t| rebuilt.coefficient_requests()[t.request_index()].powers == powers)
            .unwrap();
        assert_eq!(term.coefficient(), expected);
    }
    for bounds in [reused.range(), rebuilt.image()] {
        assert_eq!(bounds.len(), 1);
        let exact = bounds[0].to_rational(&mut arithmetic()).unwrap();
        for endpoint in &case.extrema {
            assert!(exact.contains_point(endpoint));
        }
        if let Some(expected) = &case.exact_range {
            assert_eq!(&bounds[0], expected);
        } else {
            assert!(
                exact.upper().unwrap() - exact.lower().unwrap()
                    <= Rational::from(1) / Rational::from(2)
            );
        }
    }
    eprintln!(
        "COMPLETED {} reused={:?} rebuilt={:?}",
        case.name,
        reused.range(),
        rebuilt.image()
    );
}
/// Time certified substitution from the prepared seed and direct differentiation after both pass validation.
fn benchmarks(c: &mut Criterion) {
    for case in cases() {
        validate(&case);
        let mut group = c.benchmark_group(format!("taylor_polynomial/{}", case.name));
        group.bench_function("reuse", |b| {
            b.iter(|| {
                drop(black_box(
                    TaylorPolynomialModel::new(
                        black_box(case.seed.clone()),
                        black_box(case.map.clone()),
                        &mut graph(),
                        &mut arithmetic(),
                    )
                    .unwrap(),
                ))
            })
        });
        group.bench_function("redifferentiate", |b| {
            b.iter(|| {
                drop(black_box(
                    black_box(&case.native)
                        .taylor_model(
                            black_box(case.request.clone()),
                            &mut graph(),
                            &mut arithmetic(),
                        )
                        .unwrap(),
                ))
            })
        });
        group.finish();
    }
}
/// Run the polynomial workloads using the Criterion command-line configuration.
pub fn benches() {
    let mut criterion = Criterion::default().configure_from_args();
    benchmarks(&mut criterion);
}

/// Run the registered groups and emit Criterion's final summary.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
