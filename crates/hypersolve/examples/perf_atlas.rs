//! Performance atlas for Hypersolve: exact univariate polynomial algebra and
//! root isolation, resultants and elimination, algebraic-number arithmetic,
//! exact linear algebra, candidate and interval certification, expression
//! programs, Taylor models and work budgets, swept across polynomial degree,
//! coefficient size, root separation, dimension, expression size, Taylor order
//! and domain width. Run through `scripts/perf-atlas/run.sh`, or directly:
//! `cargo run --release -p hypersolve --all-features --example perf_atlas -- --out atlas.json`.
//!
//! Every polynomial is stored with ascending coefficients. Inputs are built
//! in setup callbacks. Timed callbacks include the conversions or analysis named
//! by each series. Graph, arithmetic and refinement limits can stop a point.
//! A completed proposal or modular filter has only its documented evidence.
#[path = "../benches/support/solve_checks.rs"]
mod solve_checks;

use std::sync::Arc;

use hyperinterval::{DyadicBudget, DyadicInterval};
use hyperreal::{Rational, Real};
use hypersolve::expression_program::{
    CoefficientRequest, ExpressionBudget, ExpressionProgram, TaylorAffineMap, TaylorAffineModel,
    TaylorAffineRow, TaylorError, TaylorModel, TaylorNoiseModel, TaylorPolynomialError,
    TaylorPolynomialModel, TaylorRequest,
};
use hypersolve::work_budget::{
    CancellationToken, WorkBudget, with_budget, with_cancellable_budget,
};
use hypersolve::{
    AffineKrawczykStatus, AlgebraicRootAffineTransformStatus, AlgebraicRootArithmeticOp,
    AlgebraicRootArithmeticStatus, AlgebraicRootBinaryTransformStatus,
    AlgebraicRootComparisonStatus, AlgebraicRootMobiusTransformStatus,
    AlgebraicRootPolynomialEvaluationStatus, AlgebraicRootPolynomialImageStatus,
    AlgebraicRootRefinementComparisonConfig, AlgebraicRootRepresentation,
    AlgebraicRootRepresentationStatus, AlgebraicRootSquareRootStatus, BernsteinRootCountStatus,
    BernsteinSubdivisionConfig, BernsteinSubdivisionStatus, BivariatePolynomial, Constraint,
    ConvergenceReason, CurveIntersectionResultantConfig, CurveIntersectionResultantStatus,
    CurveResultantParameter, DenseLinearBackend, DescartesRootCountStatus, ExactAffineRankStatus,
    Expr, IntervalBoxCertificationPackage, IntervalBoxCertificationStatus, IsolatedRootInterval,
    IsolatedRootRefinementStatus, LinearBackend, ModularCoprimality,
    MultivariateQuadraticKrawczykStatus, PolynomialParametricCurve2, PredicatePolicy, Problem,
    ProposalEngineKind, RootIsolationConfig, RootIsolationStatus, SimplexProjectionStatus,
    SolverConfig, SolverState, SparseResidualTerm, SymbolId, TrivariateConstraintResultantStatus,
    TrivariatePolynomial, TrivariatePolynomialAxis, UnivariateSturmSequence, VariableBall,
    analyze_exact_affine_rank, arithmetic_algebraic_root_representations,
    certify_affine_krawczyk_box, certify_candidate, certify_interval_box_candidate,
    certify_multivariate_quadratic_krawczyk_box,
    compare_algebraic_root_representations_by_difference,
    compare_algebraic_root_representations_with_refinement,
    compose_univariate_polynomial_linear_fractional, context_from_problem,
    count_bernstein_univariate_polynomial_interval_expr,
    count_descartes_univariate_polynomial_expr, determinant_bareiss,
    divide_univariate_polynomial_exact, evaluate_polynomial_at_algebraic_root,
    greatest_common_divisor_univariate_polynomials_exact, isolate_univariate_polynomial_expr,
    isolate_univariate_polynomial_expr_with_config,
    polynomial_has_one_distinct_root_in_open_interval, project_origin_onto_simplex,
    prove_univariate_nonnegativity, refine_isolated_univariate_polynomial_interval,
    refine_source_bounds, replay_sparse_linear_residuals, represent_univariate_algebraic_roots,
    resultant_bivariate_polynomial_system, resultant_parametric_curve_intersection,
    resultant_trivariate_polynomial_univariate_constraint, resultant_univariate_polynomials,
    run_proposal, sign_at_selected_root, solve_dense_linear_system_bareiss,
    solve_sparse_linear_system_bareiss, solve_sparse_linear_system_bareiss_minimum_degree,
    solve_sparse_linear_system_bareiss_pattern_preserving, square_free_part,
    square_root_algebraic_root_representation,
    subdivide_bernstein_univariate_polynomial_interval_expr,
    subresultant_chain_univariate_polynomials, transform_algebraic_root_affine,
    transform_algebraic_root_mobius, transform_algebraic_root_polynomial_image,
    transform_algebraic_roots_binary, univariate_polynomials_modular_coprimality,
};
use num::bigint::Sign;
use num::{BigInt, BigUint};
use perf_atlas::{Atlas, Rng, ladder, powers_of_two};

/// Heap accounting for `--resources` runs; only this atlas binary installs it.
#[global_allocator]
static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;

/// Flat program size for resource atlases: nodes, longest input path from an
/// output to a leaf, and the largest stored constant in bits.
fn program_shape(program: &ExpressionProgram) -> Option<perf_atlas::Shape> {
    use hypersolve::expression_program::ExpressionNode;
    let nodes = &program.definition().nodes;
    let mut depth = vec![0u64; nodes.len()];
    let mut bits = 0;
    for (index, node) in nodes.iter().enumerate() {
        depth[index] = match node {
            ExpressionNode::Constant(value) => {
                bits = bits.max(
                    perf_atlas::Shape::from_scalars(
                        [value],
                        1 << 16,
                        perf_atlas::ScalarNodes::Maximum,
                    )?
                    .bits,
                );
                0
            }
            ExpressionNode::Variable(_) => 0,
            ExpressionNode::Unary { input, .. } => depth[*input] + 1,
            ExpressionNode::Binary { left, right, .. } => depth[*left].max(depth[*right]) + 1,
        };
    }
    Some(perf_atlas::Shape {
        nodes: nodes.len() as u64,
        depth: program
            .definition()
            .outputs
            .iter()
            .map(|&o| depth[o])
            .max()
            .unwrap_or(0),
        bits,
    })
}

/// Maximum scalar shape across exact outputs, omitted if the bounded traversal cannot finish.
fn reals_shape(values: &[Real]) -> Option<perf_atlas::Shape> {
    perf_atlas::Shape::from_scalars(values, 1 << 20, perf_atlas::ScalarNodes::Maximum)
}

/// The crate's default exact-comparison policy: certified stages first, with
/// bounded approximate refinement to 512 bits.
const POLICY: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;
/// Refinement floor for exact Real sign decisions in linear algebra.
const MIN_PRECISION: i32 = -256;

// ---------------------------------------------------------------- scalars ---

/// Lift a signed fixture integer into an exact scalar.
fn int(n: i64) -> Real {
    Real::new(Rational::new(n))
}

/// Build a reduced exact ratio. All callers supply a positive denominator.
fn frac(n: i64, d: u64) -> Real {
    Real::new(Rational::fraction(n, d).expect("nonzero denominator"))
}

/// `n / 2^k` exactly.
fn dyadic_real(n: i64, k: u32) -> Real {
    Real::new(
        Rational::from_bigint_fraction(BigInt::from(n), BigUint::from(1u8) << k as usize)
            .expect("nonzero denominator"),
    )
}

/// A random nonzero signed integer with exactly `bits` magnitude bits.
fn big(rng: &mut Rng, bits: u32) -> BigInt {
    let sign = if rng.coin() { Sign::Minus } else { Sign::Plus };
    BigInt::from_biguint(sign, BigUint::new(rng.limbs(bits)))
}

/// Preserve every magnitude bit when lifting an integer coefficient into the solver.
fn big_real(value: BigInt) -> Real {
    Real::new(Rational::from_bigint(value))
}

/// A random signed integer coefficient of `bits` bits.
fn rand_int(rng: &mut Rng, bits: u32) -> Real {
    big_real(big(rng, bits))
}

/// Draw a numerator with at least one magnitude bit and a denominator with at least two.
/// Both use the requested width above those minima. Reduction may shorten either component.
fn rand_rational(rng: &mut Rng, bits: u32) -> Real {
    let numerator = big(rng, bits);
    let denominator = BigUint::new(rng.limbs(bits.max(2)));
    Real::new(Rational::from_bigint_fraction(numerator, denominator).expect("nonzero"))
}

/// Construct the positive exact square root shared by quadratic-field fixtures.
fn sqrt2() -> Real {
    int(2).sqrt().expect("positive radicand")
}

/// Enclose the ordered integer endpoints multiplied by the same binary power.
fn d(lower: i64, upper: i64, exponent: i32) -> DyadicInterval {
    DyadicInterval::new(lower.into(), upper.into(), exponent).expect("ordered dyadic interval")
}

/// Start one expression stage with ten million structural entries and one billion work units.
fn graph() -> ExpressionBudget {
    ExpressionBudget::new(10_000_000, 1_000_000_000)
}

/// Start a dyadic stage with a 2^22-bit magnitude cap and 2^62 work units.
fn arithmetic() -> DyadicBudget {
    DyadicBudget::new(1 << 22, 1 << 62)
}

// ------------------------------------------------------------ polynomials ---

/// Convolve two nonempty ascending integer coefficient vectors without narrowing the product.
fn imul(a: &[BigInt], b: &[BigInt]) -> Vec<BigInt> {
    let mut out = vec![BigInt::from(0); a.len() + b.len() - 1];
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            out[i + j] += x * y;
        }
    }
    out
}

/// Product of linear factors `q x - p`, given as `(q, p)`.
fn from_factors(factors: &[(BigInt, BigInt)]) -> Vec<BigInt> {
    factors.iter().fold(vec![BigInt::from(1)], |acc, (q, p)| {
        imul(&acc, &[-p.clone(), q.clone()])
    })
}

/// Lift an ascending integer polynomial coefficient by coefficient, preserving zero terms.
fn reals(coefficients: &[BigInt]) -> Vec<Real> {
    coefficients.iter().cloned().map(big_real).collect()
}

/// Convolve two nonempty scalar polynomials without requiring rational coefficients.
fn rmul(a: &[Real], b: &[Real]) -> Vec<Real> {
    let mut out = vec![Real::zero(); a.len() + b.len() - 1];
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            out[i + j] = out[i + j].clone() + x.clone() * y;
        }
    }
    out
}

/// Wilkinson's polynomial with roots `1..=degree`.
fn wilkinson(degree: usize) -> Vec<BigInt> {
    let factors: Vec<_> = (1..=degree as i64)
        .map(|i| (BigInt::from(1), BigInt::from(i)))
        .collect();
    from_factors(&factors)
}

/// Mignotte's polynomial `x^d - 2 (a x - 1)^2`: two real roots within about
/// `a^(-(d+2)/2)` of `1/a`, the classical separation stress case.
fn mignotte(degree: usize, a: impl Into<BigInt>) -> Vec<BigInt> {
    assert!(degree >= 2);
    let a = a.into();
    let mut out = vec![BigInt::from(0); degree + 1];
    out[0] = BigInt::from(-2);
    out[1] = BigInt::from(4) * &a;
    out[2] = BigInt::from(-2) * &a * &a;
    out[degree] += BigInt::from(1);
    out
}

/// Set the degree-eight cluster coefficient to exactly 2^k at every plotted magnitude.
fn mignotte_cluster(k: u32) -> Vec<BigInt> {
    mignotte(8, BigInt::from(1) << k)
}

/// Roots `1/2` and `1/2 + 2^-k`, plus `-1, ..., -(degree - 2)`.
fn close_pair(degree: usize, k: u32) -> Vec<BigInt> {
    assert!(degree >= 2 && k >= 1);
    let two_k = BigInt::from(1) << k as usize;
    let mut factors = vec![
        (BigInt::from(2), BigInt::from(1)),
        (two_k.clone(), (&two_k >> 1) + 1),
    ];
    for i in 1..=(degree - 2) as i64 {
        factors.push((BigInt::from(1), BigInt::from(-i)));
    }
    from_factors(&factors)
}

/// Draw a nonzero signed integer for every power through the requested degree.
fn dense_int(rng: &mut Rng, degree: usize, bits: u32) -> Vec<Real> {
    (0..=degree).map(|_| rand_int(rng, bits)).collect()
}

/// Draw a nonzero rational at every power, including the leading coefficient.
fn dense_rational(rng: &mut Rng, degree: usize, bits: u32) -> Vec<Real> {
    (0..=degree).map(|_| rand_rational(rng, bits)).collect()
}

/// Build p²q at exactly the requested degree (at least two), allowing a constant cofactor.
fn repeated_factor_polynomial(degree: usize, rng: &mut Rng) -> Vec<Real> {
    let p = dense_int(rng, (degree / 4).max(1), 16);
    let q = dense_int(rng, degree - 2 * (p.len() - 1), 16);
    rmul(&rmul(&p, &p), &q)
}

/// Build q²+1 on an even-degree axis, optionally with a double root at 1/3.
fn nonnegative_polynomial(degree: usize, touching: bool, rng: &mut Rng) -> Vec<Real> {
    let q = dense_int(rng, degree / 2 - usize::from(touching), 16);
    let mut positive = rmul(&q, &q);
    positive[0] += Real::one();
    if touching {
        let factor = [frac(-1, 3), Real::one()];
        rmul(&rmul(&factor, &factor), &positive)
    } else {
        positive
    }
}

/// Construct the monic polynomial `x^degree - c` for positive degree.
fn radical(degree: usize, c: i64) -> Vec<Real> {
    let mut out = vec![Real::zero(); degree + 1];
    out[0] = int(-c);
    out[degree] = Real::one();
    out
}

/// Construct ascending coefficients during fixture setup, using the supplied deterministic stream when needed.
type MakePoly = fn(&mut Rng) -> Vec<Real>;
/// Construct the same ascending polynomial on every invocation.
type FixedPoly = fn() -> Vec<Real>;

/// Polynomial degrees: geometric, with intermediate steps so that a cliff
/// does not overshoot the single-call ceiling by a large factor.
const DEGREES: [f64; 10] = [2.0, 4.0, 8.0, 16.0, 24.0, 32.0, 48.0, 64.0, 96.0, 128.0];

/// Named input families used by the isolation and root-count degree sweeps.
const POLY_KINDS: [&str; 4] = [
    "dense 32-bit",
    "rational 16-bit",
    "Wilkinson",
    "Mignotte a=16",
];

/// Construct a named degree sweep fixture. Sparse and clustered families require degree at least two.
fn poly(kind: &str, degree: usize, rng: &mut Rng) -> Vec<Real> {
    match kind {
        "dense 32-bit" => dense_int(rng, degree, 32),
        "rational 16-bit" => dense_rational(rng, degree, 16),
        "Wilkinson" => reals(&wilkinson(degree)),
        "Mignotte a=16" => reals(&mignotte(degree, 16)),
        "sparse trinomial" => {
            assert!(degree >= 2);
            let mut out = vec![Real::zero(); degree + 1];
            out[0] = rand_int(rng, 32);
            out[degree / 2] = rand_int(rng, 32);
            out[degree] = rand_int(rng, 32);
            out
        }
        other => unreachable!("unknown polynomial kind {other}"),
    }
}

/// A random polynomial of random kind, degree in `1..=max_degree`.
fn fuzz_poly(max_degree: f64, rng: &mut Rng) -> Vec<Real> {
    let degree = rng.range(1, max_degree as i64) as usize;
    match rng.below(5) {
        0 => {
            let bits = rng.range(1, 128) as u32;
            dense_int(rng, degree, bits)
        }
        1 => {
            let bits = rng.range(1, 32) as u32;
            dense_rational(rng, degree, bits)
        }
        2 => reals(&wilkinson(degree)),
        3 if degree >= 2 => reals(&mignotte(degree, rng.range(2, 64))),
        _ if degree >= 2 => poly("sparse trinomial", degree, rng),
        _ => dense_int(rng, 1, 32),
    }
}

/// Build a sum of coefficient-weighted powers, omitting structural zeros and preserving an empty sum as zero.
fn poly_expr(coefficients: &[Real], x: &Expr) -> Expr {
    let mut terms = coefficients
        .iter()
        .enumerate()
        .filter(|(_, c)| !c.definitely_zero())
        .map(|(i, c)| {
            if i == 0 {
                Expr::real(c.clone())
            } else {
                Expr::Mul(
                    Box::new(Expr::real(c.clone())),
                    Box::new(x.clone().powi(i as i64)),
                )
            }
        });
    let first = terms.next().unwrap_or_else(Expr::zero);
    terms.fold(first, |acc, term| Expr::Add(Box::new(acc), Box::new(term)))
}

/// One univariate equality row `p(x) = 0` in its own problem.
struct Univariate {
    /// Owns the symbol binding and the active equality used for extraction.
    problem: Problem,
    /// Residual passed to the row-specific isolation and counting APIs.
    expr: Expr,
}

/// Bind the source polynomial to the sole variable in equality row zero.
fn univariate(coefficients: Vec<Real>) -> Univariate {
    let mut problem = Problem::default();
    let variable = problem.add_variable("x", Real::zero());
    let x = Expr::symbol(SymbolId(variable.0), "x");
    let expr = poly_expr(&coefficients, &x);
    problem.add_constraint(Constraint::equality("p", expr.clone()));
    Univariate { problem, expr }
}

/// Keep the native status as the failure reason when a workload misses its declared outcome.
fn completed<S: PartialEq>(status: S, accepted: &[S]) -> Result<(), S> {
    if accepted.contains(&status) {
        Ok(())
    } else {
        Err(status)
    }
}

/// Accept all completed isolation outcomes, including the empty real locus.
/// Preserve the solver status when isolation could not complete.
fn isolation_complete(status: RootIsolationStatus) -> Result<(), RootIsolationStatus> {
    completed(
        status,
        &[
            RootIsolationStatus::Isolated,
            RootIsolationStatus::MultipleRoot,
            RootIsolationStatus::NoRealRoots,
        ],
    )
}

/// Isolate the single equality under the atlas policy and retain its completion status.
fn isolate(u: &Univariate) -> Result<(), RootIsolationStatus> {
    isolation_complete(isolate_univariate_polynomial_expr(0, &u.expr, &u.problem, POLICY).status)
}

/// Select the indexed certified root from setup. A rootless input or a refused
/// isolation must reach the report before the timed refinement can start.
fn refinement_input(coefficients: &[Real], index: usize) -> Result<IsolatedRootInterval, String> {
    let u = univariate(coefficients.to_vec());
    let report = isolate_univariate_polynomial_expr(0, &u.expr, &u.problem, POLICY);
    isolation_complete(report.status).map_err(|status| format!("setup isolation: {status:?}"))?;
    report
        .intervals
        .into_iter()
        .nth(index)
        .ok_or_else(|| format!("setup: no real root at index {index}"))
}

/// Select the last represented real root, preserving a rootless row or a representation refusal.
fn top_root(
    coefficients: Vec<Real>,
) -> Result<AlgebraicRootRepresentation, AlgebraicRootRepresentationStatus> {
    let u = univariate(coefficients);
    let mut report = represent_univariate_algebraic_roots(
        &u.problem.analyze(),
        RootIsolationConfig {
            policy: POLICY,
            ..RootIsolationConfig::default()
        },
    )
    .pop()
    .expect("one active polynomial equality");
    completed(
        report.status,
        &[AlgebraicRootRepresentationStatus::Represented],
    )?;
    report
        .roots
        .pop()
        .ok_or(AlgebraicRootRepresentationStatus::InvalidEvidence)
}

/// Bisection steps applied to operand roots before algebraic-number
/// operations, so that unrefined isolating intervals (which can straddle zero
/// or overlap a resultant's other roots) are not what is measured.
const REFINEMENT_STEPS: usize = 32;

/// Request up to [`REFINEMENT_STEPS`] bisections of the largest real root.
/// Fixed fixtures must complete setup. An exact point needs no bisection.
/// Random inputs report isolation and refinement failures separately.
fn refined_root(coefficients: Vec<Real>) -> AlgebraicRootRepresentation {
    match refine_source_bounds(
        &top_root(coefficients).expect("fixture has a real root"),
        REFINEMENT_STEPS,
    ) {
        hypersolve::classification::Classification::Decided(root) => root,
        hypersolve::classification::Classification::Uncertain(reason) => {
            panic!("fixture refinement failed: {reason:?}")
        }
    }
}

// --------------------------------------------------------- bivariate etc. ---

/// Fill monomials of total degree at most the requested limit in a square coefficient grid.
fn bivariate_dense(
    rng: &mut Rng,
    degree: usize,
    coefficient: impl Fn(&mut Rng) -> Real,
) -> BivariatePolynomial {
    let mut grid = vec![vec![Real::zero(); degree + 1]; degree + 1];
    for (i, row) in grid.iter_mut().enumerate() {
        for (j, entry) in row.iter_mut().enumerate() {
            if i + j <= degree {
                *entry = coefficient(rng);
            }
        }
    }
    BivariatePolynomial::new(grid)
}

/// Convolve both power indices of two nonempty rectangular coefficient grids for exact-division fixtures.
fn bivariate_mul(a: &BivariatePolynomial, b: &BivariatePolynomial) -> BivariatePolynomial {
    let (ar, ac) = (a.coefficients.len(), a.coefficients[0].len());
    let (br, bc) = (b.coefficients.len(), b.coefficients[0].len());
    let mut out = vec![vec![Real::zero(); ac + bc - 1]; ar + br - 1];
    for i in 0..ar {
        for j in 0..ac {
            for k in 0..br {
                for l in 0..bc {
                    out[i + k][j + l] = out[i + k][j + l].clone()
                        + a.coefficients[i][j].clone() * &b.coefficients[k][l];
                }
            }
        }
    }
    BivariatePolynomial::new(out)
}

/// Allow resultant degree through 65,536 while retaining the package’s other default limits.
fn resultant_config() -> CurveIntersectionResultantConfig {
    CurveIntersectionResultantConfig {
        max_resultant_degree: 1 << 16,
        ..CurveIntersectionResultantConfig::default()
    }
}

/// Draw a square matrix of independent entries in the named integer, rational or quadratic field.
fn matrix(kind: &str, n: usize, bits: u32, rng: &mut Rng) -> Vec<Vec<Real>> {
    let root = sqrt2();
    (0..n)
        .map(|_| {
            (0..n)
                .map(|_| match kind {
                    "integer" => rand_int(rng, bits),
                    "rational" => rand_rational(rng, bits),
                    "√2 field" => rand_int(rng, bits) + rand_int(rng, bits) * &root,
                    other => unreachable!("unknown matrix kind {other}"),
                })
                .collect()
        })
        .collect()
}

/// Tridiagonal, diagonally dominant sparse system with a known rational
/// solution.
fn tridiagonal(
    n: usize,
    rational: bool,
    rng: &mut Rng,
) -> (Vec<SparseResidualTerm>, Vec<Real>, Vec<Real>) {
    let entry = |rng: &mut Rng| {
        if rational {
            rand_rational(rng, 8)
        } else {
            rand_int(rng, 8)
        }
    };
    let mut terms = Vec::new();
    for row in 0..n {
        for column in row.saturating_sub(1)..(row + 2).min(n) {
            let coefficient = if row == column {
                int(1024) + entry(rng)
            } else {
                entry(rng)
            };
            terms.push(SparseResidualTerm {
                row,
                column,
                coefficient,
            });
        }
    }
    let solution: Vec<Real> = (0..n).map(|i| frac(i as i64 + 1, 3)).collect();
    let mut rhs = vec![Real::zero(); n];
    for term in &terms {
        rhs[term.row] = rhs[term.row].clone() + term.coefficient.clone() * &solution[term.column];
    }
    (terms, rhs, solution)
}

/// `n` coupled quadratic equations `x_i^2 + x_{i+1} = r_i^2 + r_{i+1}` with an
/// exact root `r`; every variable starts at `r_i + offset`.
fn quadratic_system(
    n: usize,
    root_kind: &str,
    offset: &Real,
) -> (Problem, Vec<SymbolId>, Vec<Real>) {
    let roots: Vec<Real> = (0..n)
        .map(|i| match root_kind {
            "√2" => sqrt2() + frac(i as i64, (2 * n) as u64),
            _ => frac((2 * n + i) as i64, (2 * n) as u64),
        })
        .collect();
    let mut problem = Problem::default();
    let symbols: Vec<SymbolId> = (0..n)
        .map(|i| {
            SymbolId(
                problem
                    .add_variable(format!("x{i}"), roots[i].clone() + offset)
                    .0,
            )
        })
        .collect();
    for i in 0..n {
        let j = (i + 1) % n;
        let xi = Expr::symbol(symbols[i], format!("x{i}"));
        let xj = Expr::symbol(symbols[j], format!("x{j}"));
        let constant = roots[i].clone() * &roots[i] + &roots[j];
        problem.add_constraint(Constraint::equality(
            format!("q{i}"),
            xi.powi(2) + xj - Expr::real(constant),
        ));
    }
    (problem, symbols, roots)
}

/// Start with a strictly diagonally dominant matrix and exact right-hand side `A r`.
/// The deficient series keeps floor(n/2) independent rows and duplicates them,
/// using a zero row when n = 1.
fn affine_system(
    n: usize,
    rank_deficient: bool,
    offset: &Real,
    rng: &mut Rng,
) -> (Problem, Vec<SymbolId>) {
    let mut problem = Problem::default();
    let symbols: Vec<SymbolId> = (0..n)
        .map(|i| {
            SymbolId(
                problem
                    .add_variable(format!("x{i}"), frac(i as i64 + 1, 3) + offset)
                    .0,
            )
        })
        .collect();
    let mut rows: Vec<Vec<i64>> = (0..n)
        .map(|i| {
            (0..n)
                .map(|j| {
                    if i == j {
                        8 * n as i64
                    } else {
                        rng.range(-4, 4)
                    }
                })
                .collect()
        })
        .collect();
    if rank_deficient && n == 1 {
        rows[0][0] = 0;
    } else if rank_deficient {
        for i in n / 2..n {
            rows[i] = rows[i - n / 2].clone();
        }
    }
    for (i, row) in rows.iter().enumerate() {
        let mut expr = Expr::zero();
        let mut constant = Real::zero();
        for (j, &a) in row.iter().enumerate() {
            expr = Expr::Add(
                Box::new(expr),
                Box::new(Expr::Mul(
                    Box::new(Expr::int(a)),
                    Box::new(Expr::symbol(symbols[j], format!("x{j}"))),
                )),
            );
            constant += int(a) * frac(j as i64 + 1, 3);
        }
        problem.add_constraint(Constraint::equality(
            format!("a{i}"),
            expr - Expr::real(constant),
        ));
    }
    (problem, symbols)
}

/// Attach the common radius to each symbol in binding order for interval certification.
fn balls(symbols: &[SymbolId], radius: &Real) -> Vec<VariableBall> {
    symbols
        .iter()
        .map(|&symbol| VariableBall {
            symbol,
            radius: radius.clone(),
        })
        .collect()
}

// ------------------------------------------------------------ expressions ---

/// Expression families shared across compilation, evaluation and differentiation.
const EXPR_KINDS: [&str; 4] = [
    "Horner chain",
    "balanced sum of products",
    "transcendental chain",
    "multivariate quadratic",
];

/// Refer to the indexed input slot of a small atlas expression.
fn var(i: usize) -> Expr {
    Expr::anonymous_symbol(SymbolId(i as u32))
}

/// Build an unsimplified binary sum in the source expression tree.
fn add(a: Expr, b: Expr) -> Expr {
    Expr::Add(Box::new(a), Box::new(b))
}

/// Build an unsimplified binary product in the source expression tree.
fn mul(a: Expr, b: Expr) -> Expr {
    Expr::Mul(Box::new(a), Box::new(b))
}

/// Recursively sum contiguous halves of the leaves. The empty sum is zero.
fn balanced_sum(leaves: &[Expr]) -> Expr {
    match leaves {
        [] => Expr::zero(),
        [one] => one.clone(),
        _ => {
            let (left, right) = leaves.split_at(leaves.len() / 2);
            add(balanced_sum(left), balanced_sum(right))
        }
    }
}

/// Build a source and ordered variables for `size` construction steps. Each family adds its own number of operations per step.
fn expression(kind: &str, size: usize) -> (Expr, Vec<SymbolId>) {
    match kind {
        "Horner chain" => {
            let mut e = Expr::int(1);
            for i in 0..size {
                e = add(mul(e, var(0)), Expr::int(i as i64 % 7 - 3));
            }
            (e, vec![SymbolId(0)])
        }
        "balanced sum of products" => {
            let leaves: Vec<Expr> = (0..size.max(1))
                .map(|i| mul(var(i % 4), var((i + 1) % 4)))
                .collect();
            (
                balanced_sum(&leaves),
                (0..4).map(|i| SymbolId(i as u32)).collect(),
            )
        }
        "transcendental chain" => {
            let mut e = var(0);
            for i in 0..size {
                e = match i % 3 {
                    0 => e.sin(),
                    1 => add(e.cos(), Expr::int(2)),
                    _ => add(e.powi(2), Expr::int(1)).sqrt(),
                };
            }
            (e, vec![SymbolId(0)])
        }
        "multivariate quadratic" => {
            let n = size.max(1);
            let leaves: Vec<Expr> = (0..n)
                .map(|i| add(mul(var(i), var((i + 1) % n)), mul(var(i), var(i))))
                .collect();
            (
                balanced_sum(&leaves),
                (0..n).map(|i| SymbolId(i as u32)).collect(),
            )
        }
        other => unreachable!("unknown expression kind {other}"),
    }
}

/// Compile one of the predefined source families with its ordered bindings during setup.
fn program(kind: &str, size: usize) -> ExpressionProgram {
    let (e, variables) = expression(kind, size);
    ExpressionProgram::compile(&[e], &variables, &mut graph()).expect("compiles")
}

/// Exact sample point `x_i = (i + 1) / 3`.
fn values(count: usize) -> Vec<Real> {
    (0..count).map(|i| frac(i as i64 + 1, 3)).collect()
}

/// Dyadic boxes `[(i+1)/4, (i+1)/4 + 2^-width]`.
fn boxes(count: usize, width: u32) -> Vec<DyadicInterval> {
    (0..count)
        .map(|i| {
            let e = width as i32 + 2;
            let lower = (i as i64 + 1) << width;
            d(lower, lower + 4, -e)
        })
        .collect()
}

// ------------------------------------------------------------------ Taylor ---

/// Univariate model sources with polynomial, reciprocal, radical and transcendental behavior.
const TAYLOR_KINDS: [&str; 4] = ["1/(1−x)", "sin(x)·cos(x)", "sqrt(2+x)", "(1+x)^8 expanded"];

/// Build a single-variable source, retaining the reciprocal guard and principal square-root branch where applicable.
fn taylor_source(kind: &str) -> Expr {
    let x = var(0);
    match kind {
        "1/(1−x)" => Expr::int(1) / (Expr::int(1) - x),
        "sin(x)·cos(x)" => mul(x.clone().sin(), x.cos()),
        "sqrt(2+x)" => add(Expr::int(2), x).sqrt(),
        "(1+x)^8 expanded" => {
            let binomial = [1, 8, 28, 56, 70, 56, 28, 8, 1];
            let mut e = Expr::int(1);
            for c in binomial.iter().rev().skip(1) {
                e = add(mul(e, var(0)), Expr::int(*c));
            }
            e
        }
        other => unreachable!("unknown Taylor kind {other}"),
    }
}

/// Compile one Taylor source against variable zero under a fresh graph budget.
fn taylor_program(kind: &str) -> ExpressionProgram {
    ExpressionProgram::compile(&[taylor_source(kind)], &[SymbolId(0)], &mut graph())
        .expect("compiles")
}

/// Order-`order` request centered at 0 on `[-2^-k, 2^-k]` in `n` variables.
fn taylor_request(n: usize, order: usize, k: i32) -> TaylorRequest {
    TaylorRequest {
        center: vec![d(0, 0, 0); n],
        domain: vec![d(-1, 1, -k); n],
        order,
        precision: -64,
    }
}

/// Build the requested certified model and retain the graph, domain or arithmetic refusal for the atlas.
fn taylor_model(
    program: &ExpressionProgram,
    request: TaylorRequest,
) -> Result<TaylorModel, TaylorError> {
    program.taylor_model(request, &mut graph(), &mut arithmetic())
}

/// `m` outputs `sin(x + j) * x` of one variable, order 2 on `[-1/16, 1/16]`.
fn multi_output_model(m: usize) -> Arc<TaylorModel> {
    let sources: Vec<Expr> = (0..m)
        .map(|j| mul(add(var(0), Expr::int(j as i64)).sin(), var(0)))
        .collect();
    let program =
        ExpressionProgram::compile(&sources, &[SymbolId(0)], &mut graph()).expect("compiles");
    Arc::new(taylor_model(&program, taylor_request(1, 2, 4)).expect("model"))
}

/// Draw a dense integer observation map with inclusive coefficients and offsets from −8 through 8.
fn affine_map(inputs: usize, outputs: usize, rng: &mut Rng) -> TaylorAffineMap {
    TaylorAffineMap {
        input_count: inputs,
        rows: (0..outputs)
            .map(|_| TaylorAffineRow {
                coefficients: (0..inputs).map(|_| int(rng.range(-8, 8))).collect(),
                offset: int(rng.range(-8, 8)),
            })
            .collect(),
    }
}

/// Run the selected solver series and publish the atlas through the shared command-line harness.
fn main() {
    let mut atlas = Atlas::from_args("hypersolve");
    univariate_operations(&mut atlas);
    polynomial_algebra(&mut atlas);
    algebraic_numbers(&mut atlas);
    elimination(&mut atlas);
    linear_algebra(&mut atlas);
    certification(&mut atlas);
    expression_programs(&mut atlas);
    taylor_models(&mut atlas);
    work_budgets(&mut atlas);
    atlas.finish();
}

/// Measure isolation, counting and refinement, including clustered roots and decided negative predicates.
fn univariate_operations(atlas: &mut Atlas) {
    let degrees = DEGREES.to_vec();
    let group = "univariate roots";

    atlas.operation(
        group,
        "isolate real roots",
        "polynomial degree",
        "Sturm isolation of every distinct real root of one exact polynomial row, including extraction from the expression tree and square-free reduction. Wilkinson has huge coefficients and well-separated roots; Mignotte has two roots separated on the scale of 16^(-(d+2)/2).",
    );
    for kind in POLY_KINDS {
        atlas.sweep(
            kind,
            &degrees,
            |m, rng| univariate(poly(kind, m as usize, rng)),
            isolate,
        );
    }
    atlas.fuzz(
        "mixed kinds, degree ≤ m",
        &powers_of_two(1, 6),
        |m, rng| univariate(fuzz_poly(m, rng)),
        isolate,
    );
    atlas.grid(
        "dense integer",
        ("polynomial degree", &powers_of_two(1, 6)),
        ("coefficient bits", &powers_of_two(0, 10)),
        |degree, bits, rng| univariate(dense_int(rng, degree as usize, bits as u32)),
        isolate,
    );

    atlas.operation(
        group,
        "isolate by root separation",
        "negative log2 of root gap (gap = 2^-k)",
        "Sturm isolation of a polynomial with roots 1/2 and 1/2 + 2^-k (plus well-separated roots -1, -2, ... up to the degree). Bisection depth grows with k.",
    );
    let separations = powers_of_two(0, 10);
    for degree in [2usize, 8, 32] {
        atlas.sweep(
            &format!("degree {degree}"),
            &separations,
            |k, _| univariate(reals(&close_pair(degree, k as u32))),
            isolate,
        );
    }
    atlas.operation(
        group,
        "isolate Mignotte cluster",
        "coefficient exponent k (a = 2^k)",
        "Isolates the roots of x^8 − 2(a x − 1)^2 as the exact integer a grows.",
    );
    atlas.sweep(
        "Mignotte degree 8, a = 2^k",
        &powers_of_two(0, 7),
        |k, _| univariate(reals(&mignotte_cluster(k as u32))),
        isolate,
    );

    atlas.operation(
        group,
        "Sturm chain construction",
        "polynomial degree",
        "Builds the exact fraction-free Sturm sequence of p and p'.",
    );
    for kind in POLY_KINDS {
        atlas.sweep(
            kind,
            &degrees,
            |m, rng| poly(kind, m as usize, rng),
            |p| UnivariateSturmSequence::from_coefficients(p, POLICY),
        );
    }

    atlas.operation(
        group,
        "Sturm root count",
        "polynomial degree",
        "Counts distinct roots in (-2^80, 2^80] with a prebuilt Sturm chain (sign variations at both endpoints).",
    );
    let bound = Real::new(Rational::from_bigint(BigInt::from(1) << 80usize));
    for kind in POLY_KINDS {
        let (lower, upper) = (-bound.clone(), bound.clone());
        atlas.sweep(
            kind,
            &powers_of_two(1, 6),
            |m, rng| {
                UnivariateSturmSequence::from_coefficients(&poly(kind, m as usize, rng), POLICY)
            },
            move |chain| {
                chain
                    .as_ref()
                    .map_err(|&error| error)
                    .and_then(|c| c.root_count(&lower, &upper, POLICY))
            },
        );
    }

    atlas.operation(
        group,
        "Descartes sign bound",
        "polynomial degree",
        "Descartes' rule of signs on p(x) and p(-x): positive/negative root bounds from one expression row.",
    );
    for kind in POLY_KINDS {
        atlas.sweep(
            kind,
            &degrees,
            |m, rng| univariate(poly(kind, m as usize, rng)),
            |u| {
                completed(
                    count_descartes_univariate_polynomial_expr(0, &u.expr, &u.problem, POLICY)
                        .status,
                    &[DescartesRootCountStatus::Counted],
                )
            },
        );
    }

    atlas.operation(
        group,
        "Bernstein root bound",
        "polynomial degree",
        "Exact conversion to Bernstein form on [-(d+1), d+1] and sign-variation bound.",
    );
    for kind in POLY_KINDS {
        atlas.sweep(
            kind,
            &degrees,
            |m, rng| (univariate(poly(kind, m as usize, rng)), int(m as i64 + 1)),
            |(u, r)| {
                completed(
                    count_bernstein_univariate_polynomial_interval_expr(
                        0,
                        &u.expr,
                        &u.problem,
                        -r.clone(),
                        r.clone(),
                        POLICY,
                    )
                    .status,
                    &[BernsteinRootCountStatus::Counted],
                )
            },
        );
    }

    atlas.operation(
        group,
        "Bernstein subdivision",
        "polynomial degree",
        "Recursive Bernstein bisection on [-(d+1), d+1] to depth 96. Fails (depth limit) when two roots are closer than the depth resolves, e.g. Mignotte at high degree.",
    );
    for kind in POLY_KINDS {
        atlas.sweep(
            kind,
            &powers_of_two(1, 6),
            |m, rng| (univariate(poly(kind, m as usize, rng)), int(m as i64 + 1)),
            |(u, r)| {
                completed(
                    subdivide_bernstein_univariate_polynomial_interval_expr(
                        0,
                        &u.expr,
                        &u.problem,
                        -r.clone(),
                        r.clone(),
                        BernsteinSubdivisionConfig {
                            policy: POLICY,
                            max_depth: 96,
                        },
                    )
                    .status,
                    &[BernsteinSubdivisionStatus::Completed],
                )
            },
        );
    }

    atlas.operation(
        group,
        "refine isolated root",
        "bisection steps",
        "Validates one isolating interval and bisects it the given number of times, keeping exactly one root (Sturm counts or endpoint signs).",
    );
    let refine_kinds: [(&str, MakePoly); 4] = [
        ("√2 (x²−2)", |_| radical(2, 2)),
        ("∛3 (x³−3)", |_| radical(3, 3)),
        ("Mignotte deg 8 cluster root", |_| reals(&mignotte(8, 16))),
        ("dense deg 16, 32-bit", |rng| dense_int(rng, 16, 32)),
    ];
    for (kind, make_poly) in refine_kinds {
        atlas.sweep(
            kind,
            &powers_of_two(0, 10),
            |m, rng| {
                let coefficients = make_poly(rng);
                let interval =
                    refinement_input(&coefficients, usize::from(kind.starts_with("Mignotte")));
                (coefficients, interval, m as usize)
            },
            |(p, interval, steps)| {
                let report = refine_isolated_univariate_polynomial_interval(
                    p,
                    interval.as_ref().map_err(Clone::clone)?,
                    RootIsolationConfig {
                        policy: POLICY,
                        max_interval_width: None,
                        max_refinement_steps: *steps,
                    },
                );
                match report.status {
                    IsolatedRootRefinementStatus::Refined
                    | IsolatedRootRefinementStatus::ExactRoot => Ok(()),
                    other => Err(format!("refinement: {other:?}")),
                }
            },
        );
    }

    atlas.operation(
        group,
        "square-free part",
        "polynomial degree",
        "p / gcd(p, p') by exact polynomial gcd and division.",
    );
    let square_free_kinds = [
        "random dense 32-bit",
        "p²·q (dense)",
        "Wilkinson² (all double)",
    ];
    for kind in square_free_kinds {
        atlas.sweep(
            kind,
            &degrees,
            |m, rng| {
                let degree = m as usize;
                match kind {
                    "random dense 32-bit" => dense_int(rng, degree, 32),
                    "p²·q (dense)" => repeated_factor_polynomial(degree, rng),
                    _ => {
                        let w = wilkinson((degree / 2).max(1));
                        reals(&imul(&w, &w))
                    }
                }
            },
            |p| square_free_part(p.clone(), POLICY),
        );
    }

    atlas.operation(
        group,
        "nonnegativity certificate",
        "polynomial degree",
        "Decides p ≥ 0 on a closed interval with a Sturm chain and inward Taylor signs. Both proved answers count as success.",
    );
    let nonneg_kinds = [
        "q² + 1 on [-2, 2] (true)",
        "(x − 1/3)²·(q² + 1) (touching)",
        "Wilkinson on [0, d+1] (false)",
    ];
    for kind in nonneg_kinds {
        atlas.sweep(
            kind,
            &degrees,
            |m, rng| {
                let degree = m as usize;
                match kind {
                    "q² + 1 on [-2, 2] (true)" => {
                        (nonnegative_polynomial(degree, false, rng), int(-2), int(2))
                    }
                    "(x − 1/3)²·(q² + 1) (touching)" => {
                        (nonnegative_polynomial(degree, true, rng), int(-2), int(2))
                    }
                    _ => (
                        reals(&wilkinson(degree)),
                        Real::zero(),
                        int(degree as i64 + 1),
                    ),
                }
            },
            |(p, lower, upper)| prove_univariate_nonnegativity(p, lower, upper, POLICY),
        );
    }

    atlas.operation(
        group,
        "one root in open interval",
        "polynomial degree",
        "Decides whether exactly one distinct root lies in an open interval (endpoint signs, monotonicity, Bernstein, then Sturm). Either proved answer counts as success.",
    );
    let one_root_kinds = [
        "x^d − 2 on (1, 2) (yes)",
        "Mignotte a=16 on (0, 1/8) (two roots)",
        "Wilkinson on (1/2, 3/2) (yes)",
    ];
    for kind in one_root_kinds {
        atlas.sweep(
            kind,
            &degrees,
            |m, _| {
                let degree = m as usize;
                match kind {
                    "x^d − 2 on (1, 2) (yes)" => (radical(degree, 2), int(1), int(2)),
                    "Mignotte a=16 on (0, 1/8) (two roots)" => {
                        (reals(&mignotte(degree, 16)), Real::zero(), frac(1, 8))
                    }
                    _ => (reals(&wilkinson(degree)), frac(1, 2), frac(3, 2)),
                }
            },
            |(p, lower, upper)| {
                polynomial_has_one_distinct_root_in_open_interval(p, lower, upper, POLICY)
            },
        );
    }
}

/// Count only a completed polynomial proof as a successful sample.
/// Keep resource errors separate from an ordinary decline in the atlas.
fn polynomial_outcome<T, E>(proof: Result<Option<T>, E>) -> Result<T, Option<E>> {
    proof.map_err(Some)?.ok_or(None)
}

/// Measure exact polynomial reduction, elimination and composition across degree and coefficient-size sweeps.
fn polynomial_algebra(atlas: &mut Atlas) {
    let degrees = DEGREES.to_vec();
    let group = "polynomial algebra";

    atlas.operation(
        group,
        "exact division",
        "dividend degree",
        "Exact univariate division a·b / b with deg a = deg b = d/2.",
    );
    for kind in ["integer 32-bit", "rational 16-bit", "Wilkinson / half"] {
        atlas.sweep(
            kind,
            &degrees,
            |m, rng| {
                let half = (m as usize / 2).max(1);
                match kind {
                    "integer 32-bit" => {
                        let (a, b) = (dense_int(rng, half, 32), dense_int(rng, half, 32));
                        (rmul(&a, &b), b)
                    }
                    "rational 16-bit" => {
                        let (a, b) = (dense_rational(rng, half, 16), dense_rational(rng, half, 16));
                        (rmul(&a, &b), b)
                    }
                    _ => {
                        let w = wilkinson(2 * half);
                        let factors: Vec<_> = (1..=half as i64)
                            .map(|i| (BigInt::from(1), BigInt::from(i)))
                            .collect();
                        (reals(&w), reals(&from_factors(&factors)))
                    }
                }
            },
            |(a, b)| polynomial_outcome(divide_univariate_polynomial_exact(a, b)),
        );
    }

    atlas.operation(
        group,
        "exact gcd",
        "operand degree",
        "Exact univariate gcd of two polynomials of degree d.",
    );
    for kind in [
        "independent dense 32-bit",
        "shared factor deg d/2 (integer)",
        "shared factor deg d/2 (rational)",
    ] {
        atlas.sweep(
            kind,
            &degrees,
            |m, rng| shared_factor_pair(kind, m as usize, rng),
            |(a, b)| polynomial_outcome(greatest_common_divisor_univariate_polynomials_exact(a, b)),
        );
    }
    atlas.fuzz(
        "random pair, degree ≤ m",
        &powers_of_two(1, 6),
        |m, rng| (fuzz_poly(m, rng), fuzz_poly(m, rng)),
        |(a, b)| polynomial_outcome(greatest_common_divisor_univariate_polynomials_exact(a, b)),
    );

    atlas.operation(
        group,
        "modular coprimality",
        "operand degree",
        "Modular-image coprimality filter; success requires a coprimality certificate. CommonFactorLikely and Inconclusive retain their native status.",
    );
    for kind in [
        "independent dense 32-bit",
        "shared factor deg d/2 (integer)",
    ] {
        atlas.sweep(
            kind,
            &degrees,
            |m, rng| shared_factor_pair(kind, m as usize, rng),
            |(a, b)| {
                completed(
                    univariate_polynomials_modular_coprimality(a, b),
                    &[ModularCoprimality::Coprime],
                )
            },
        );
    }

    atlas.operation(
        group,
        "resultant",
        "operand degree",
        "Exact Sylvester resultant of two degree-d polynomials.",
    );
    let resultant_kinds = [
        "integer 8-bit",
        "integer 64-bit",
        "rational 16-bit",
        "shared root (zero)",
    ];
    for kind in resultant_kinds {
        atlas.sweep(
            kind,
            &degrees,
            |m, rng| resultant_pair(kind, m as usize, rng),
            |(a, b)| resultant_univariate_polynomials(a, b, MIN_PRECISION).map(|r| r.resultant),
        );
    }
    atlas.fuzz(
        "random pair, degree ≤ m",
        &powers_of_two(1, 6),
        |m, rng| (fuzz_poly(m, rng), fuzz_poly(m, rng)),
        |(a, b)| resultant_univariate_polynomials(a, b, MIN_PRECISION).map(|r| r.resultant),
    );
    atlas.grid(
        "dense integer",
        ("operand degree", &powers_of_two(1, 6)),
        ("coefficient bits", &powers_of_two(0, 10)),
        |degree, bits, rng| {
            (
                dense_int(rng, degree as usize, bits as u32),
                dense_int(rng, degree as usize, bits as u32),
            )
        },
        |(a, b)| resultant_univariate_polynomials(a, b, MIN_PRECISION).map(|r| r.resultant),
    );

    atlas.operation(
        group,
        "subresultant chain",
        "operand degree",
        "Full exact subresultant chain of two degree-d polynomials.",
    );
    for kind in resultant_kinds {
        atlas.sweep(
            kind,
            &[2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 10.0, 12.0, 14.0, 16.0],
            |m, rng| resultant_pair(kind, m as usize, rng),
            |(a, b)| {
                subresultant_chain_univariate_polynomials(a, b, MIN_PRECISION)
                    .map(|r| r.last_nonzero_degree)
            },
        );
    }

    atlas.operation(
        group,
        "linear-fractional composition",
        "polynomial degree",
        "(cx + d)^n · p((ax + b)/(cx + d)) with a, b, c, d = 3, 1, 2, 5.",
    );
    for kind in ["dense 32-bit", "rational 16-bit", "Wilkinson"] {
        atlas.sweep(
            kind,
            &degrees,
            |m, rng| poly(kind, m as usize, rng),
            |p| {
                polynomial_outcome(compose_univariate_polynomial_linear_fractional(
                    p,
                    &int(3),
                    &int(1),
                    &int(2),
                    &int(5),
                    POLICY,
                ))
            },
        );
    }
}

/// Generate independent operands or multiply both cofactors by one shared integer or rational polynomial.
fn shared_factor_pair(kind: &str, degree: usize, rng: &mut Rng) -> (Vec<Real>, Vec<Real>) {
    let half = (degree / 2).max(1);
    match kind {
        "independent dense 32-bit" => (dense_int(rng, degree, 32), dense_int(rng, degree, 32)),
        "shared factor deg d/2 (integer)" => {
            let g = dense_int(rng, half, 16);
            (
                rmul(&g, &dense_int(rng, half, 16)),
                rmul(&g, &dense_int(rng, half, 16)),
            )
        }
        _ => {
            let g = dense_rational(rng, half, 8);
            (
                rmul(&g, &dense_rational(rng, half, 8)),
                rmul(&g, &dense_rational(rng, half, 8)),
            )
        }
    }
}

/// Generate independent operands or enforce a common integer root for the zero-resultant workload.
fn resultant_pair(kind: &str, degree: usize, rng: &mut Rng) -> (Vec<Real>, Vec<Real>) {
    match kind {
        "integer 8-bit" => (dense_int(rng, degree, 8), dense_int(rng, degree, 8)),
        "integer 64-bit" => (dense_int(rng, degree, 64), dense_int(rng, degree, 64)),
        "rational 16-bit" => (
            dense_rational(rng, degree, 16),
            dense_rational(rng, degree, 16),
        ),
        _ => {
            let root = [int(-rng.range(1, 9)), Real::one()];
            let (a, b) = (
                dense_int(rng, degree.saturating_sub(1).max(1), 16),
                dense_int(rng, degree.saturating_sub(1).max(1), 16),
            );
            (rmul(&root, &a), rmul(&root, &b))
        }
    }
}

/// Measure comparisons, arithmetic and images of represented roots with their original defining data.
fn algebraic_numbers(atlas: &mut Atlas) {
    let group = "algebraic numbers";

    atlas.operation(
        group,
        "compare close roots",
        "radicand difference exponent k (difference = 2^-k)",
        "Orders the positive roots of x^n − 2 and x^n − (2 + 2^-k) by alternating interval refinement (up to 4096 rounds of 8 bisections), or by the sign of their difference.",
    );
    for (kind, n, by_difference) in [
        ("quadratic", 2usize, false),
        ("cubic", 3, false),
        ("quintic", 5, false),
        ("cubic, difference method", 3, true),
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 9),
            |k, _| {
                let mut shifted = radical(n, 2);
                shifted[0] = -(int(2) + dyadic_real(1, k as u32));
                (
                    top_root(radical(n, 2)).expect("positive radicand"),
                    top_root(shifted).expect("positive shifted radicand"),
                )
            },
            |(left, right)| {
                let config = AlgebraicRootRefinementComparisonConfig {
                    policy: POLICY,
                    max_refinement_rounds: 4096,
                    steps_per_round: 8,
                };
                let status = if by_difference {
                    compare_algebraic_root_representations_by_difference(left, right, config)
                        .comparison
                        .status
                } else {
                    compare_algebraic_root_representations_with_refinement(left, right, config)
                        .comparison
                        .status
                };
                completed(status, &[AlgebraicRootComparisonStatus::Compared])
            },
        );
    }

    atlas.operation(
        group,
        "root arithmetic",
        "defining degree n (operands x^n − 2, x^n − 3)",
        "Exact arithmetic on two represented roots (operands with up to 32 setup bisections); the result's defining polynomial has degree up to n², built by resultants. The report retains the arithmetic status when the package cannot construct the result.",
    );
    let degrees = ladder(1, 8, 8);
    for (kind, op) in [
        ("add", AlgebraicRootArithmeticOp::Add),
        ("subtract", AlgebraicRootArithmeticOp::Subtract),
        ("multiply", AlgebraicRootArithmeticOp::Multiply),
        ("divide", AlgebraicRootArithmeticOp::Divide),
    ] {
        atlas.sweep(
            kind,
            &degrees,
            |m, _| {
                (
                    refined_root(radical(m as usize, 2)),
                    refined_root(radical(m as usize, 3)),
                )
            },
            move |(left, right)| {
                completed(
                    arithmetic_algebraic_root_representations(left, Some(right), op, POLICY).status,
                    &[
                        AlgebraicRootArithmeticStatus::ComputedExactRationalWitness,
                        AlgebraicRootArithmeticStatus::ComputedExactRealWitness,
                        AlgebraicRootArithmeticStatus::ComputedRepresentation,
                    ],
                )
            },
        );
    }
    atlas.fuzz(
        "add/multiply, random monic roots of degree ≤ m",
        &ladder(1, 6, 6),
        |m, rng| {
            let root = |rng: &mut Rng| {
                let degree = rng.range(1, m as i64) as usize;
                let mut p = dense_int(rng, degree, 8);
                p[degree] = Real::one();
                top_root(p)
                    .map_err(|status| format!("{status:?}"))
                    .and_then(|r| match refine_source_bounds(&r, REFINEMENT_STEPS) {
                        hypersolve::classification::Classification::Decided(root) => Ok(root),
                        hypersolve::classification::Classification::Uncertain(reason) => {
                            Err(format!("refinement: {reason:?}"))
                        }
                    })
            };
            let op = if rng.coin() {
                AlgebraicRootArithmeticOp::Add
            } else {
                AlgebraicRootArithmeticOp::Multiply
            };
            (root(rng), root(rng), op)
        },
        |(left, right, op)| {
            let left = left
                .as_ref()
                .map_err(|s| format!("left operand setup: {s}"))?;
            let right = right
                .as_ref()
                .map_err(|s| format!("right operand setup: {s}"))?;
            completed(
                arithmetic_algebraic_root_representations(left, Some(right), *op, POLICY).status,
                &[
                    AlgebraicRootArithmeticStatus::ComputedExactRationalWitness,
                    AlgebraicRootArithmeticStatus::ComputedExactRealWitness,
                    AlgebraicRootArithmeticStatus::ComputedRepresentation,
                ],
            )
            .map_err(|s| format!("{s:?}"))
        },
    );

    atlas.operation(
        group,
        "binary root transform",
        "defining degree n (operands x^n − 2, x^n − 3)",
        "Resultant-based image of two represented roots (with up to 32 setup bisections) under +/×, with image isolation and validation. The package reports its degree limit when reached.",
    );
    for (kind, op) in [
        ("add", AlgebraicRootArithmeticOp::Add),
        ("multiply", AlgebraicRootArithmeticOp::Multiply),
    ] {
        atlas.sweep(
            kind,
            &degrees,
            |m, _| {
                (
                    refined_root(radical(m as usize, 2)),
                    refined_root(radical(m as usize, 3)),
                )
            },
            move |(left, right)| {
                completed(
                    transform_algebraic_roots_binary(left, right, op, POLICY).status,
                    &[AlgebraicRootBinaryTransformStatus::Transformed],
                )
            },
        );
    }

    atlas.operation(
        group,
        "square root of a root",
        "defining degree n",
        "Represents the positive square root of a represented positive root (with up to 32 setup bisections). n = 1 is the exact rational point 3.",
    );
    for (kind, first_power) in [("x^n − 3", 0), ("x^n − x − 1", 1)] {
        atlas.sweep(
            kind,
            &powers_of_two(first_power, 6),
            |m, _| {
                let n = m as usize;
                let mut p = radical(n, 3);
                if kind == "x^n − x − 1" {
                    p = radical(n, 1);
                    p[1] = int(-1);
                }
                refined_root(p)
            },
            |root| {
                completed(
                    square_root_algebraic_root_representation(root, 1).status,
                    &[AlgebraicRootSquareRootStatus::Transformed],
                )
            },
        );
    }

    let root_kinds: [(&str, FixedPoly); 3] = [
        ("√2", || radical(2, 2)),
        ("∛2", || radical(3, 2)),
        ("root of x^8 − x − 1", || {
            let mut p = radical(8, 1);
            p[1] = int(-1);
            p
        }),
    ];

    atlas.operation(
        group,
        "evaluate polynomial at root",
        "evaluated polynomial degree",
        "Sign/enclosure of a random 16-bit polynomial at a represented root with up to 32 setup bisections (exact witness or certified interval).",
    );
    for (kind, defining) in root_kinds {
        atlas.sweep(
            kind,
            &powers_of_two(1, 7),
            |m, rng| (refined_root(defining()), dense_int(rng, m as usize, 16)),
            |(root, p)| {
                completed(
                    evaluate_polynomial_at_algebraic_root(root, p, POLICY).status,
                    &[
                        AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRationalWitness,
                        AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRealWitness,
                        AlgebraicRootPolynomialEvaluationStatus::IntervalCertifiedPositive,
                        AlgebraicRootPolynomialEvaluationStatus::IntervalCertifiedNegative,
                    ],
                )
            },
        );
    }

    atlas.operation(
        group,
        "sign at selected root",
        "predicate degree",
        "Exact sign of a predicate polynomial at the root selected by an isolating interval (gcd/remainder sequence).",
    );
    for (kind, defining) in root_kinds {
        atlas.sweep(
            kind,
            &powers_of_two(1, 7),
            |m, rng| {
                let root = refined_root(defining());
                (
                    root.polynomial_coefficients.clone(),
                    dense_int(rng, m as usize, 16),
                    root.interval,
                )
            },
            |(defining, predicate, interval)| {
                polynomial_outcome(sign_at_selected_root(defining, predicate, interval))
            },
        );
    }
    atlas.sweep(
        "∛2, vanishing predicate",
        &powers_of_two(2, 7),
        |m, rng| {
            let root = refined_root(radical(3, 2));
            let predicate = rmul(
                &root.polynomial_coefficients,
                &dense_int(
                    rng,
                    m as usize - (root.polynomial_coefficients.len() - 1),
                    16,
                ),
            );
            (
                root.polynomial_coefficients.clone(),
                predicate,
                root.interval,
            )
        },
        |(defining, predicate, interval)| {
            polynomial_outcome(sign_at_selected_root(defining, predicate, interval))
        },
    );

    atlas.operation(
        group,
        "polynomial image of root",
        "image polynomial degree",
        "Represents q(α) for a random 8-bit q and a pre-refined root α: resultant elimination, image isolation and validation. Larger image degrees exceed the bounded resultant package (genuine UnsupportedDegree).",
    );
    for (kind, defining) in root_kinds {
        atlas.sweep(
            kind,
            &ladder(1, 16, 8),
            |m, rng| (refined_root(defining()), dense_int(rng, m as usize, 8)),
            |(root, image)| {
                completed(
                    transform_algebraic_root_polynomial_image(root, image, POLICY).status,
                    &[AlgebraicRootPolynomialImageStatus::Transformed],
                )
            },
        );
    }

    atlas.operation(
        group,
        "affine and Möbius transforms",
        "defining degree n (root of x^n − 2)",
        "Represents 3α/2 + 1/3 (affine) or (3α + 1)/(2α + 5) (Möbius) for a represented root α.",
    );
    for kind in ["affine", "Möbius"] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 6),
            |m, _| refined_root(radical(m as usize, 2)),
            move |root| {
                if kind == "affine" {
                    completed(
                        transform_algebraic_root_affine(root, frac(3, 2), frac(1, 3), POLICY)
                            .status,
                        &[AlgebraicRootAffineTransformStatus::Transformed],
                    )
                    .map_err(|e| format!("{e:?}"))
                } else {
                    completed(
                        transform_algebraic_root_mobius(
                            root,
                            int(3),
                            int(1),
                            int(2),
                            int(5),
                            POLICY,
                        )
                        .status,
                        &[AlgebraicRootMobiusTransformStatus::Transformed],
                    )
                    .map_err(|e| format!("{e:?}"))
                }
            },
        );
    }
}

/// Measure bivariate, parametric and constrained trivariate elimination and exact bivariate division.
fn elimination(atlas: &mut Atlas) {
    let group = "elimination";
    let degrees = [
        1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 10.0, 12.0, 14.0, 16.0,
    ];

    atlas.operation(
        group,
        "bivariate system resultant",
        "total degree of each equation",
        "Eliminates y from two dense bivariate polynomials (resultant degree up to d²) by exact sampling and interpolation.",
    );
    for kind in [
        "dense 8-bit",
        "dense 64-bit",
        "rational 8-bit",
        "sparse x^d + y^d − 2, y^d − x − 1",
    ] {
        atlas.sweep(
            kind,
            &degrees,
            |m, rng| bivariate_pair(kind, m as usize, 0, rng),
            |(f, g)| {
                completed(
                    resultant_bivariate_polynomial_system(
                        f,
                        g,
                        CurveResultantParameter::First,
                        resultant_config(),
                    )
                    .status,
                    &[CurveIntersectionResultantStatus::Constructed],
                )
            },
        );
    }
    atlas.grid(
        "dense integer",
        ("total degree", &[1.0, 2.0, 3.0, 4.0, 6.0, 8.0]),
        ("coefficient bits", &powers_of_two(0, 8)),
        |degree, bits, rng| bivariate_pair("dense", degree as usize, bits as u32, rng),
        |(f, g)| {
            completed(
                resultant_bivariate_polynomial_system(
                    f,
                    g,
                    CurveResultantParameter::First,
                    resultant_config(),
                )
                .status,
                &[CurveIntersectionResultantStatus::Constructed],
            )
        },
    );

    atlas.operation(
        group,
        "parametric curve intersection",
        "curve degree",
        "Implicit resultant in one curve's parameter for two polynomial parametric plane curves.",
    );
    for (kind, bits, rational) in [
        ("8-bit", 8u32, false),
        ("64-bit", 64, false),
        ("rational 8-bit", 8, true),
    ] {
        atlas.sweep(
            kind,
            &ladder(1, 16, 7),
            |m, rng| {
                let n = m as usize;
                let curve = |rng: &mut Rng| {
                    let mut c = || {
                        if rational {
                            dense_rational(rng, n, bits)
                        } else {
                            dense_int(rng, n, bits)
                        }
                    };
                    let x = c();
                    PolynomialParametricCurve2::new(x, c())
                };
                (curve(rng), curve(rng))
            },
            |(a, b)| {
                completed(
                    resultant_parametric_curve_intersection(
                        a,
                        b,
                        CurveResultantParameter::First,
                        resultant_config(),
                    )
                    .status,
                    &[CurveIntersectionResultantStatus::Constructed],
                )
            },
        );
    }

    atlas.operation(
        group,
        "bivariate exact division",
        "factor total degree",
        "Exact division f·g / g of dense bivariate polynomials.",
    );
    for (kind, bits) in [("integer 8-bit", 8u32), ("integer 64-bit", 64)] {
        atlas.sweep(
            kind,
            &degrees,
            |m, rng| {
                let f = bivariate_dense(rng, m as usize, |rng| rand_int(rng, bits));
                let g = bivariate_dense(rng, m as usize, |rng| rand_int(rng, bits));
                (bivariate_mul(&f, &g), g)
            },
            |(product, g)| match product.exact_quotient(g) {
                hypersolve::classification::Classification::Decided(value) => Ok(value),
                hypersolve::classification::Classification::Uncertain(reason) => Err(reason),
            },
        );
    }

    atlas.operation(
        group,
        "trivariate resultant under constraint",
        "degree per variable",
        "Eliminates the third variable of a dense trivariate polynomial against a univariate constraint on it.",
    );
    for kind in [
        "dense 8-bit, constraint z^n − 2",
        "dense 8-bit, random constraint",
    ] {
        atlas.sweep(
            kind,
            &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            |m, rng| {
                let n = m as usize;
                let tensor = (0..=n)
                    .map(|_| (0..=n).map(|_| dense_int(rng, n, 8)).collect())
                    .collect();
                let constraint = if kind.contains("z^n") {
                    radical(n, 2)
                } else {
                    dense_int(rng, n, 8)
                };
                (TrivariatePolynomial::new(tensor), constraint)
            },
            |(polynomial, constraint)| {
                completed(
                    resultant_trivariate_polynomial_univariate_constraint(
                        polynomial,
                        constraint,
                        TrivariatePolynomialAxis::Third,
                        resultant_config(),
                    )
                    .status,
                    &[TrivariateConstraintResultantStatus::Constructed],
                )
            },
        );
    }
}

/// Generate two dense triangular grids or the sparse pair selected for the elimination sweep.
fn bivariate_pair(
    kind: &str,
    degree: usize,
    grid_bits: u32,
    rng: &mut Rng,
) -> (BivariatePolynomial, BivariatePolynomial) {
    let mut pair = |coefficient: &dyn Fn(&mut Rng) -> Real| {
        (
            bivariate_dense(rng, degree, coefficient),
            bivariate_dense(rng, degree, coefficient),
        )
    };
    match kind {
        "dense" => pair(&|rng| rand_int(rng, grid_bits)),
        "dense 8-bit" => pair(&|rng| rand_int(rng, 8)),
        "dense 64-bit" => pair(&|rng| rand_int(rng, 64)),
        "rational 8-bit" => pair(&|rng| rand_rational(rng, 8)),
        _ => {
            let mut f = vec![vec![Real::zero(); degree + 1]; degree + 1];
            f[degree][0] = Real::one();
            f[0][degree] = Real::one();
            f[0][0] = int(-2);
            let mut g = vec![vec![Real::zero(); degree + 1]; degree + 1];
            g[0][degree] = Real::one();
            g[1.min(degree)][0] = int(-1);
            g[0][0] = g[0][0].clone() - Real::one();
            (BivariatePolynomial::new(f), BivariatePolynomial::new(g))
        }
    }
}

/// Require a zero residual in every sparse row and preserve assembly or sign failures.
fn replay_candidate(
    n: usize,
    terms: &[SparseResidualTerm],
    rhs: &[Real],
    x: &[Real],
) -> Result<(), String> {
    let replay = replay_sparse_linear_residuals(n, n, terms, rhs, x, MIN_PRECISION)
        .map_err(|e| format!("{e:?}"))?;
    solve_checks::sparse_replay(&replay, n).map_err(String::from)
}

/// Return a candidate only if the solve and the residual replay both
/// stayed certified. Keep solver diagnostics on failure.
fn dense_solve(matrix: &[Vec<Real>], rhs: &[Real]) -> Result<Vec<Real>, String> {
    let report = solve_dense_linear_system_bareiss(matrix, rhs, MIN_PRECISION, POLICY)
        .map_err(|error| format!("{error:?}"))?;
    solve_checks::dense(&report, matrix.len())?;
    Ok(report.solution)
}

/// Measure the selected tridiagonal solve through acceptance of the
/// planted rational solution. Check each strategy's own replay evidence.
fn sparse_solve(
    kind: &str,
    terms: &[SparseResidualTerm],
    rhs: &[Real],
    expected: &[Real],
) -> Result<(), String> {
    let n = expected.len();
    match kind {
        "general" => {
            let report = solve_sparse_linear_system_bareiss(n, n, terms, rhs, MIN_PRECISION)
                .map_err(|error| format!("{error:?}"))?;
            solve_checks::general(&report, expected)
        }
        "pattern-preserving" => {
            let report = solve_sparse_linear_system_bareiss_pattern_preserving(
                n,
                n,
                terms,
                rhs,
                MIN_PRECISION,
            )
            .map_err(|error| format!("{error:?}"))?;
            solve_checks::authored(&report, expected)
        }
        "minimum-degree" => {
            let report =
                solve_sparse_linear_system_bareiss_minimum_degree(n, n, terms, rhs, MIN_PRECISION)
                    .map_err(|error| format!("{error:?}"))?;
            solve_checks::reordered(&report, expected)
        }
        other => unreachable!("unknown sparse strategy {other}"),
    }
    .map_err(String::from)
}

/// Measure dense and sparse exact solves, residual replay, simplex projection and a floating proposal step.
fn linear_algebra(atlas: &mut Atlas) {
    let group = "linear algebra";
    let dims = [
        1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 24.0, 32.0, 48.0, 64.0,
    ];
    let kinds = [
        ("integer 8-bit", "integer", 8u32),
        ("integer 64-bit", "integer", 64),
        ("rational 8-bit", "rational", 8),
        ("√2 field, 4-bit", "√2 field", 4),
    ];

    atlas.operation(
        group,
        "Bareiss determinant",
        "matrix dimension",
        "Fraction-free exact determinant of a dense random matrix.",
    );
    for (kind, entries, bits) in kinds {
        atlas.sweep(
            kind,
            &dims,
            |m, rng| matrix(entries, m as usize, bits, rng),
            |a| determinant_bareiss(a, MIN_PRECISION).map(|r| r.determinant),
        );
    }
    atlas.fuzz(
        "integer, random dimension ≤ m and bits",
        &[2.0, 4.0, 8.0, 16.0, 32.0],
        |m, rng| {
            let n = rng.range(1, m as i64) as usize;
            let bits = rng.range(1, 128) as u32;
            matrix("integer", n, bits, rng)
        },
        |a| determinant_bareiss(a, MIN_PRECISION).map(|r| r.determinant),
    );
    atlas.grid(
        "integer",
        ("matrix dimension", &[2.0, 4.0, 8.0, 16.0, 32.0, 64.0]),
        ("entry bits", &powers_of_two(0, 10)),
        |n, bits, rng| matrix("integer", n as usize, bits as u32, rng),
        |a| determinant_bareiss(a, MIN_PRECISION).map(|r| r.determinant),
    );

    atlas.operation(
        group,
        "dense Bareiss solve",
        "matrix dimension",
        "Solve A x = b with Cramer numerators. Require certified decisions and a zero residual in every row.",
    );
    for (kind, entries, bits) in kinds {
        atlas.sweep(
            kind,
            &dims,
            |m, rng| {
                let n = m as usize;
                let a = matrix(entries, n, bits, rng);
                let b: Vec<Real> = (0..n).map(|_| rand_int(rng, bits)).collect();
                (a, b)
            },
            |(a, b)| dense_solve(a, b),
        );
    }

    atlas.operation(
        group,
        "sparse Bareiss solve",
        "system dimension (tridiagonal)",
        "Three sparse strategies must recover the planted rational solution and pass all residual replays.",
    );
    for kind in ["general", "pattern-preserving", "minimum-degree"] {
        atlas.sweep(
            kind,
            &powers_of_two(1, 8),
            |m, rng| tridiagonal(m as usize, false, rng),
            move |(terms, rhs, expected)| sparse_solve(kind, terms, rhs, expected),
        );
    }

    atlas.operation(
        group,
        "sparse residual replay",
        "system dimension (tridiagonal)",
        "Exact replay of A x − b for a candidate that solves the system exactly.",
    );
    for (kind, rational) in [("integer", false), ("rational", true)] {
        atlas.sweep(
            kind,
            &powers_of_two(1, 12),
            |m, rng| {
                let n = m as usize;
                let (terms, rhs, solution) = tridiagonal(n, rational, rng);
                (n, terms, rhs, solution)
            },
            |(n, terms, rhs, x)| replay_candidate(*n, terms, rhs, x),
        );
    }

    atlas.operation(
        group,
        "f64 damped normal step",
        "matrix dimension",
        "Lossy dense f64 damped normal-equation proposal step (Levenberg damping 1e-9).",
    );
    for kind in ["random shifted diagonal", "Hilbert (ill-conditioned)"] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 8),
            |m, rng| {
                let n = m as usize;
                let jacobian: Vec<Vec<f64>> = (0..n)
                    .map(|i| {
                        (0..n)
                            .map(|j| {
                                if kind.starts_with("Hilbert") {
                                    1.0 / (i + j + 1) as f64
                                } else if i == j {
                                    4.0 + rng.unit()
                                } else {
                                    rng.unit() - 0.5
                                }
                            })
                            .collect()
                    })
                    .collect();
                let residuals: Vec<f64> = (0..n).map(|_| rng.unit()).collect();
                (jacobian, residuals)
            },
            |(jacobian, residuals)| {
                DenseLinearBackend
                    .solve_damped_normal(jacobian, residuals, 1e-9)
                    .map(|(step, _)| step)
            },
        );
    }

    atlas.operation(
        group,
        "simplex projection",
        "ambient dimension (n + 1 vertices)",
        "Certified closest point of a simplex to the origin by exact face enumeration (the package admits at most 8 vertices).",
    );
    for (kind, rational) in [("integer 8-bit", false), ("rational 8-bit", true)] {
        atlas.sweep(
            kind,
            &ladder(1, 7, 7),
            |m, rng| {
                let n = m as usize;
                (0..=n)
                    .map(|_| {
                        (0..n)
                            .map(|_| {
                                if rational {
                                    rand_rational(rng, 8)
                                } else {
                                    rand_int(rng, 8)
                                }
                            })
                            .collect::<Vec<_>>()
                    })
                    .collect::<Vec<_>>()
            },
            |vertices| {
                let report = project_origin_onto_simplex(vertices).map_err(|e| format!("{e:?}"))?;
                completed(report.status, &[SimplexProjectionStatus::Certified])
                    .map_err(|e| format!("{e:?}"))
            },
        );
    }
}

/// Check the ranks promised by the atlas generator. Its strictly diagonally
/// dominant matrix has independent rows. The deficient family repeats the
/// first floor(n/2) rows, with a zero row at n = 1.
fn check_planted_rank(problem: &Problem, deficient: bool) -> Result<(), String> {
    let n = problem.variables.len();
    let rank = if deficient { n / 2 } else { n };
    let report = analyze_exact_affine_rank(&problem.analyze(), MIN_PRECISION);
    completed(report.status, &[ExactAffineRankStatus::Certified]).map_err(|e| format!("{e:?}"))?;
    let ranks = (
        report.coefficient_rank,
        report.augmented_rank,
        report.degrees_of_freedom,
    );
    if ranks != (Some(rank), Some(rank), Some(n - rank)) {
        return Err(format!(
            "expected rank {rank} in both matrices and nullity {}, got {ranks:?}",
            n - rank
        ));
    }
    Ok(())
}

/// Measure candidate and box decisions, rank analysis and numerical solver termination for planted systems.
fn certification(atlas: &mut Atlas) {
    let group = "certification";
    let dims = [1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0, 24.0, 32.0];

    atlas.operation(
        group,
        "candidate certification",
        "number of variables",
        "Structural analysis plus exact residual replay of n coupled quadratics at a candidate. Success means decided: all satisfied or a certified violation.",
    );
    for (kind, root, offset) in [
        ("rational root", "rational", Real::zero()),
        ("√2-shifted root", "√2", Real::zero()),
        ("rational, off by 2^-64", "rational", dyadic_real(1, 64)),
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 8),
            |m, _| quadratic_system(m as usize, root, &offset).0,
            |problem| {
                let analysis = problem.analyze();
                let report = certify_candidate(&analysis, &context_from_problem(problem));
                if report.all_satisfied() || report.has_certified_violation() {
                    Ok(())
                } else {
                    Err("candidate certification undecided")
                }
            },
        );
    }

    atlas.operation(
        group,
        "quadratic Krawczyk box",
        "number of variables",
        "Interval Krawczyk existence/uniqueness test for n coupled quadratics on a box around a candidate offset by 1/64. The wider box tests whether the package can still certify contraction.",
    );
    for (kind, root, radius) in [
        ("rational, radius 1/16", "rational", frac(1, 16)),
        ("√2-shifted, radius 1/16", "√2", frac(1, 16)),
        ("rational, radius 1/2", "rational", frac(1, 2)),
    ] {
        atlas.sweep(
            kind,
            &dims,
            |m, _| {
                let (problem, symbols, _) = quadratic_system(m as usize, root, &frac(1, 64));
                (problem, balls(&symbols, &radius))
            },
            |(problem, balls)| {
                let analysis = problem.analyze();
                completed(
                    certify_multivariate_quadratic_krawczyk_box(
                        &analysis,
                        &context_from_problem(problem),
                        balls,
                        POLICY,
                    )
                    .status(),
                    &[MultivariateQuadraticKrawczykStatus::CertifiedUniqueRoot],
                )
            },
        );
    }

    atlas.operation(
        group,
        "interval box certification",
        "number of variables",
        "Interval-box residual certification with the retained multivariate-quadratic enclosure package. Success means decided. The centered and displaced boxes exercise enclosures containing and excluding zero.",
    );
    for (kind, root, offset) in [
        ("rational, box excludes root", "rational", frac(1, 2)),
        ("√2-shifted, box excludes root", "√2", frac(1, 2)),
        ("rational, box around root", "rational", frac(1, 64)),
    ] {
        atlas.sweep(
            kind,
            &dims,
            |m, _| {
                let (problem, symbols, _) = quadratic_system(m as usize, root, &offset);
                (problem, balls(&symbols, &frac(1, 16)))
            },
            |(problem, balls)| {
                let analysis = problem.analyze();
                let status = certify_interval_box_candidate(
                    &analysis,
                    &context_from_problem(problem),
                    balls.to_vec(),
                    IntervalBoxCertificationPackage::MultivariateQuadratic,
                    POLICY,
                )
                .status();
                completed(
                    status,
                    &[
                        IntervalBoxCertificationStatus::Certified,
                        IntervalBoxCertificationStatus::Violation,
                    ],
                )
            },
        );
    }

    atlas.operation(
        group,
        "affine Krawczyk box",
        "number of variables",
        "Krawczyk test for a diagonally dominant affine system on a box of radius 1/4 around a candidate offset by 1/64.",
    );
    atlas.sweep(
        "dense diagonally dominant",
        &dims,
        |m, rng| {
            let (problem, symbols) = affine_system(m as usize, false, &frac(1, 64), rng);
            (problem, balls(&symbols, &frac(1, 4)))
        },
        |(problem, balls)| {
            let analysis = problem.analyze();
            completed(
                certify_affine_krawczyk_box(
                    &analysis,
                    &context_from_problem(problem),
                    balls,
                    POLICY,
                )
                .status(),
                &[AffineKrawczykStatus::CertifiedUniqueRoot],
            )
        },
    );

    atlas.operation(
        group,
        "exact affine rank",
        "number of variables",
        "Require the planted coefficient and augmented ranks and homogeneous nullity of a consistent rational system.",
    );
    for (kind, deficient) in [("full rank", false), ("rank n/2 (duplicated rows)", true)] {
        // Keep every original duplicated-row size and extend to the full-rank endpoint.
        let deficient_dims = [
            1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 12.0, 16.0, 24.0, 32.0,
        ];
        atlas.sweep(
            kind,
            if deficient {
                &deficient_dims[..]
            } else {
                &dims[..]
            },
            |m, rng| affine_system(m as usize, deficient, &Real::zero(), rng).0,
            |problem| check_planted_rank(problem, deficient),
        );
    }

    atlas.operation(
        group,
        "nonlinear proposal solve",
        "number of variables",
        "Lossy f64 proposal iteration (up to 64 steps) for n coupled quadratics started 1/8 from a rational root, including exact residual evaluation each step. Success requires numerical convergence. Other stops report the solver termination reason.",
    );
    for (kind, engine) in [
        (
            "damped least squares",
            ProposalEngineKind::DampedLeastSquares,
        ),
        ("dogleg", ProposalEngineKind::Dogleg),
        ("BFGS", ProposalEngineKind::Bfgs),
        (
            "seeded damped least squares",
            ProposalEngineKind::SeededDampedLeastSquares,
        ),
    ] {
        atlas.sweep(
            kind,
            &[1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0],
            |m, _| quadratic_system(m as usize, "rational", &frac(1, 8)).0,
            move |problem| nonlinear_proposal(problem, engine),
        );
    }
}

/// Run the nonlinear atlas workload with its fixed 64-iteration allowance.
fn nonlinear_proposal(
    problem: &Problem,
    engine: ProposalEngineKind,
) -> Result<(), ConvergenceReason> {
    let report = run_proposal(SolverState {
        problem: problem.clone(),
        config: SolverConfig {
            max_iterations: 64,
            proposal_engine: engine,
            ..Default::default()
        },
    });
    match report.reason {
        ConvergenceReason::Converged => Ok(()),
        reason => Err(reason),
    }
}

/// Measure compilation, replay, evaluation and differentiation with setup and output diagnostics around each timed call.
fn expression_programs(atlas: &mut Atlas) {
    let group = "expression programs";
    let sizes = powers_of_two(0, 11);

    atlas.operation(
        group,
        "compile",
        "expression construction steps",
        "Compiles one source expression tree into a flat validated program (includes source traversal and deduplication).",
    );
    for kind in EXPR_KINDS {
        atlas.sweep(
            kind,
            &sizes,
            |m, _| expression(kind, m as usize),
            |(e, variables)| {
                perf_atlas::Shaped::new(
                    ExpressionProgram::compile(std::slice::from_ref(e), variables, &mut graph()),
                    |r| r.as_ref().ok().and_then(program_shape),
                )
            },
        );
    }

    atlas.operation(
        group,
        "replay definition",
        "expression construction steps",
        "Validates and rebuilds a program from its owned definition (includes cloning the definition).",
    );
    for kind in EXPR_KINDS {
        atlas.sweep(
            kind,
            &sizes,
            |m, _| program(kind, m as usize),
            |p| {
                perf_atlas::Shaped::new(
                    ExpressionProgram::from_definition(p.definition().clone(), &mut graph()),
                    |r| r.as_ref().ok().and_then(program_shape),
                )
            },
        );
    }

    atlas.operation(
        group,
        "evaluate exact (Real)",
        "expression construction steps",
        "Exact Real evaluation at x_i = (i+1)/3. Transcendental results stay symbolic/lazy; rational Horner values grow by ~1.6 bits per step.",
    );
    for kind in EXPR_KINDS {
        atlas.sweep(
            kind,
            &sizes,
            |m, _| {
                let p = program(kind, m as usize);
                let v = values(p.definition().variables.len());
                (p, v)
            },
            |(p, v)| {
                perf_atlas::Shaped::new(p.eval_real(v, &mut graph()), |r| {
                    r.as_ref().ok().and_then(|values| reals_shape(values))
                })
            },
        );
    }
    atlas.fuzz(
        "random kind and size ≤ m",
        &powers_of_two(2, 6),
        |m, rng| {
            let kind = EXPR_KINDS[rng.below(4) as usize];
            let p = program(kind, rng.range(1, m as i64) as usize);
            let v = values(p.definition().variables.len());
            (p, v)
        },
        |(p, v)| {
            perf_atlas::Shaped::new(p.eval_real(v, &mut graph()), |r| {
                r.as_ref().ok().and_then(|values| reals_shape(values))
            })
        },
    );

    atlas.operation(
        group,
        "evaluate tree (Expr::eval_real)",
        "expression construction steps",
        "Recursive exact evaluation of the source tree with a hash-map binding, for comparison with program evaluation.",
    );
    for kind in EXPR_KINDS {
        atlas.sweep(
            kind,
            &sizes,
            |m, _| {
                let (e, variables) = expression(kind, m as usize);
                let bindings = variables
                    .iter()
                    .copied()
                    .zip(values(variables.len()))
                    .collect();
                (e, bindings)
            },
            |(e, bindings): &(Expr, std::collections::HashMap<SymbolId, Real>)| {
                e.eval_real(bindings)
            },
        );
    }

    atlas.operation(
        group,
        "evaluate dyadic interval",
        "expression construction steps",
        "Certified dyadic interval image on boxes of width 2^-20 at output precision 2^-64.",
    );
    for kind in EXPR_KINDS {
        atlas.sweep(
            kind,
            &sizes,
            |m, _| {
                let p = program(kind, m as usize);
                let b = boxes(p.definition().variables.len(), 20);
                (p, b)
            },
            |(p, b)| p.eval_dyadic(b, -64, &mut graph(), &mut arithmetic()),
        );
    }

    atlas.operation(
        group,
        "dyadic evaluation by domain width",
        "log2 of inverse box width (width 2^-k)",
        "Certified dyadic image of fixed expressions as the input box narrows; wide boxes expose dependency blow-up and domain failures.",
    );
    for (kind, source, size) in [
        ("Horner chain, 32 steps", "Horner chain", 32usize),
        ("transcendental chain, 16 steps", "transcendental chain", 16),
        (
            "multivariate quadratic, 16 variables",
            "multivariate quadratic",
            16,
        ),
    ] {
        atlas.sweep(
            kind,
            &(0..=12).map(|k| f64::from(k * 4)).collect::<Vec<_>>(),
            |k, _| {
                let p = program(source, size);
                let b = boxes(p.definition().variables.len(), k as u32);
                (p, b)
            },
            |(p, b)| p.eval_dyadic(b, -64, &mut graph(), &mut arithmetic()),
        );
    }

    atlas.operation(
        group,
        "float proposal estimate",
        "expression construction steps",
        "Lossy f64 evaluation of a prepared float-proposal schedule.",
    );
    for kind in EXPR_KINDS {
        atlas.sweep(
            kind,
            &sizes,
            |m, _| {
                let p = program(kind, m as usize);
                let args: Vec<f64> = (0..p.definition().variables.len())
                    .map(|i| (i as f64 + 1.0) / 3.0)
                    .collect();
                (
                    p.float_proposal(&mut graph()).expect("float proposal"),
                    args,
                )
            },
            |(proposal, args)| proposal.estimate(args, &mut graph()),
        );
    }

    atlas.operation(
        group,
        "symbolic derivative (Expr)",
        "expression construction steps",
        "Expr::derivative with respect to the first variable (tree rewriting with local simplification).",
    );
    for kind in EXPR_KINDS {
        atlas.sweep(
            kind,
            &powers_of_two(0, 9),
            |m, _| expression(kind, m as usize).0,
            |e| Some(e.derivative(SymbolId(0))),
        );
    }

    let jacobian_kinds = ["x_i x_{i+1} + x_i", "Σ_j x_i x_j", "sin(x_i)·x_{i+1}"];
    let jacobian_source = |kind: &str, n: usize| -> ExpressionProgram {
        let sources: Vec<Expr> = (0..n)
            .map(|i| match kind {
                "x_i x_{i+1} + x_i" => add(mul(var(i), var((i + 1) % n)), var(i)),
                "Σ_j x_i x_j" => {
                    balanced_sum(&(0..n).map(|j| mul(var(i), var(j))).collect::<Vec<_>>())
                }
                _ => mul(var(i).sin(), var((i + 1) % n)),
            })
            .collect();
        let variables: Vec<SymbolId> = (0..n).map(|i| SymbolId(i as u32)).collect();
        ExpressionProgram::compile(&sources, &variables, &mut graph()).expect("compiles")
    };
    let jacobian_dims = powers_of_two(0, 6);

    atlas.operation(
        group,
        "Jacobian program",
        "number of variables and outputs",
        "Builds the symbolic Jacobian program of n outputs in n variables.",
    );
    for kind in jacobian_kinds {
        atlas.sweep(
            kind,
            &jacobian_dims,
            |m, _| {
                let p = jacobian_source(kind, m as usize);
                let variables = p.definition().variables.clone();
                (p, variables)
            },
            |(p, variables)| {
                perf_atlas::Shaped::new(p.jacobian(variables, &mut graph()), |r| {
                    r.as_ref().ok().and_then(|j| program_shape(j.program()))
                })
            },
        );
    }

    atlas.operation(
        group,
        "regular Jacobian enclosure",
        "number of variables and outputs",
        "Certified C1-regularity proof plus dyadic enclosure of all Jacobian entries on a box of width 2^-10.",
    );
    for kind in jacobian_kinds {
        atlas.sweep(
            kind,
            &jacobian_dims,
            |m, _| {
                let p = jacobian_source(kind, m as usize);
                let variables = p.definition().variables.clone();
                let jacobian = p.jacobian(&variables, &mut graph()).expect("jacobian");
                (jacobian, boxes(variables.len(), 10))
            },
            |(jacobian, b)| jacobian.enclose_regular(b, -64, &mut graph(), &mut arithmetic()),
        );
    }

    atlas.operation(
        group,
        "program composition",
        "outer expression construction steps",
        "Composes an outer one-variable program with one output of an inner program, as a shared flat DAG.",
    );
    for (kind, outer_kind) in [
        ("Horner outer ∘ (x + sin y)", "Horner chain"),
        ("transcendental outer ∘ (x + sin y)", "transcendental chain"),
    ] {
        atlas.sweep(
            kind,
            &sizes,
            |m, _| {
                let outer = program(outer_kind, m as usize);
                let inner = ExpressionProgram::compile(
                    &[add(var(0), var(1).sin())],
                    &[SymbolId(0), SymbolId(1)],
                    &mut graph(),
                )
                .expect("compiles");
                (outer, inner)
            },
            |(outer, inner)| {
                perf_atlas::Shaped::new(outer.compose(inner, &[0], &mut graph()), |r| {
                    r.as_ref().ok().and_then(|c| program_shape(c.program()))
                })
            },
        );
    }
}

/// Measure coefficient programs, certified models, enclosure and composition as order, width or dimension varies.
fn taylor_models(atlas: &mut Atlas) {
    let group = "Taylor models";
    let orders = [
        1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 20.0, 24.0, 32.0,
    ];

    atlas.operation(
        group,
        "Taylor coefficient program",
        "Taylor order",
        "Builds the program computing every exact coefficient up to the order (repeated symbolic differentiation).",
    );
    for kind in TAYLOR_KINDS {
        atlas.sweep(
            kind,
            &orders,
            |m, _| {
                let requests: Vec<CoefficientRequest> = (0..=m as usize)
                    .map(|k| CoefficientRequest {
                        output: 0,
                        powers: if k == 0 {
                            vec![]
                        } else {
                            vec![(SymbolId(0), k)]
                        },
                    })
                    .collect();
                (taylor_program(kind), requests)
            },
            |(p, requests)| {
                perf_atlas::Shaped::new(p.coefficients(requests, &mut graph()), |r| {
                    r.as_ref().ok().and_then(|c| program_shape(c.program()))
                })
            },
        );
    }

    atlas.operation(
        group,
        "Taylor model by order",
        "Taylor order",
        "Certified univariate Taylor model (exact coefficients plus dyadic remainder) on [-1/16, 1/16]. Higher derivatives can introduce denominator enclosures containing zero. A refused point retains the Taylor error.",
    );
    for kind in TAYLOR_KINDS {
        atlas.sweep(
            kind,
            &orders,
            |m, _| (taylor_program(kind), taylor_request(1, m as usize, 4)),
            |(p, request)| taylor_model(p, request.clone()),
        );
    }
    atlas.fuzz(
        "random kind, order ≤ m, width 2^-k random",
        &[2.0, 4.0, 8.0, 16.0],
        |m, rng| {
            let kind = TAYLOR_KINDS[rng.below(4) as usize];
            let request =
                taylor_request(1, rng.range(1, m as i64) as usize, rng.range(1, 20) as i32);
            (taylor_program(kind), request)
        },
        |(p, request)| taylor_model(p, request.clone()),
    );
    atlas.grid(
        "sin(x)·cos(x)",
        ("Taylor order", &[1.0, 2.0, 4.0, 8.0, 16.0]),
        (
            "log2 of inverse domain radius",
            &[0.0, 2.0, 4.0, 8.0, 16.0, 32.0],
        ),
        |order, k, _| {
            (
                taylor_program("sin(x)·cos(x)"),
                taylor_request(1, order as usize, k as i32),
            )
        },
        |(p, request)| taylor_model(p, request.clone()),
    );

    atlas.operation(
        group,
        "Taylor model by domain width",
        "log2 of inverse domain radius (domain [-2^-k, 2^-k])",
        "Order-4 Taylor model as the domain narrows. 1/(1−x) on [-1, 1] contains its pole and is refused.",
    );
    for kind in TAYLOR_KINDS {
        atlas.sweep(
            kind,
            &(0..=10).map(|k| f64::from(k * 4)).collect::<Vec<_>>(),
            |k, _| (taylor_program(kind), taylor_request(1, 4, k as i32)),
            |(p, request)| taylor_model(p, request.clone()),
        );
    }

    atlas.operation(
        group,
        "multivariate Taylor model",
        "number of variables",
        "Taylor model of one output Σ sin(x_i)·x_{i+1} in n variables on [-1/16, 1/16]^n; term count grows like C(n + order, order).",
    );
    for order in [1usize, 2, 3, 4] {
        atlas.sweep(
            &format!("order {order}"),
            &[1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0],
            |m, _| {
                let n = m as usize;
                let source = balanced_sum(
                    &(0..n)
                        .map(|i| mul(var(i).sin(), var((i + 1) % n)))
                        .collect::<Vec<_>>(),
                );
                let variables: Vec<SymbolId> = (0..n).map(|i| SymbolId(i as u32)).collect();
                let p = ExpressionProgram::compile(&[source], &variables, &mut graph())
                    .expect("compiles");
                (p, taylor_request(n, order, 4))
            },
            |(p, request)| taylor_model(p, request.clone()),
        );
    }

    atlas.operation(
        group,
        "Taylor enclosure on subdomain",
        "Taylor order",
        "Encloses a prebuilt univariate Taylor model on the subdomain [0, 2^-5].",
    );
    for kind in TAYLOR_KINDS {
        atlas.sweep(
            kind,
            &orders[..9],
            |m, _| taylor_model(&taylor_program(kind), taylor_request(1, m as usize, 4)),
            |model| {
                // A missing model means its construction was refused.
                model.as_ref().map_err(Clone::clone)?.enclose_on(
                    &[d(0, 1, -5)],
                    &mut graph(),
                    &mut arithmetic(),
                )
            },
        );
    }

    atlas.operation(
        group,
        "Taylor affine model",
        "number of model outputs",
        "Applies a random integer affine map to an m-output order-2 Taylor model (exact coefficient combination plus remainder propagation).",
    );
    let outputs = [1.0, 2.0, 4.0, 8.0, 16.0, 32.0];
    atlas.sweep(
        "square map",
        &outputs,
        |m, rng| {
            let m = m as usize;
            (multi_output_model(m), affine_map(m, m, rng))
        },
        |(model, map)| {
            TaylorAffineModel::new(model.clone(), map.clone(), &mut graph(), &mut arithmetic())
        },
    );
    atlas.sweep(
        "one observation row",
        &outputs,
        |m, rng| {
            let m = m as usize;
            (multi_output_model(m), affine_map(m, 1, rng))
        },
        |(model, map)| {
            TaylorAffineModel::new(model.clone(), map.clone(), &mut graph(), &mut arithmetic())
        },
    );

    atlas.operation(
        group,
        "Taylor noise model",
        "number of model outputs",
        "Prepares a noise-symbol model (one retained noise term) from an m-output affine Taylor model, or encloses one observation with a prepared model.",
    );
    let affine_source = |m: usize, rng: &mut Rng| {
        Arc::new(
            TaylorAffineModel::new(
                multi_output_model(m),
                affine_map(m, m, rng),
                &mut graph(),
                &mut arithmetic(),
            )
            .expect("affine model"),
        )
    };
    atlas.sweep(
        "prepare",
        &outputs,
        |m, rng| affine_source(m as usize, rng),
        |source| TaylorNoiseModel::new(source.clone(), 1, &mut graph(), &mut arithmetic()),
    );
    atlas.sweep(
        "enclose one observation (prepared)",
        &outputs,
        |m, rng| {
            let m = m as usize;
            let source = affine_source(m, rng);
            let model = TaylorNoiseModel::new(source, 1, &mut graph(), &mut arithmetic())
                .expect("noise model");
            (model, affine_map(m, 1, rng))
        },
        |(model, map)| model.enclose(map, &mut graph(), &mut arithmetic()),
    );

    atlas.operation(
        group,
        "Taylor polynomial map",
        "map polynomial degree",
        "Pushes a prebuilt Taylor model of 1/(1−x) through a polynomial map u ↦ Horner(u) of growing degree (truncated products with remainder bounds).",
    );
    for order in [2usize, 4, 8] {
        atlas.sweep(
            &format!("seed order {order}"),
            &ladder(1, 16, 7),
            |m, _| {
                let seed = Arc::new(
                    taylor_model(&taylor_program("1/(1−x)"), taylor_request(1, order, 4))
                        .expect("seed model"),
                );
                (seed, program("Horner chain", m as usize))
            },
            |(seed, map)| {
                TaylorPolynomialModel::new(
                    seed.clone(),
                    map.clone(),
                    &mut graph(),
                    &mut arithmetic(),
                )
            },
        );
    }

    atlas.operation(
        group,
        "Taylor model composition",
        "Taylor order",
        "Composes an outer Taylor model (centered at 1 on [7/8, 9/8]) with an inner model on [-1/16, 1/16], reusing both certificates.",
    );
    for (kind, inner, outer) in [
        (
            "1/(2+u) ∘ (1 + x/2)",
            add(Expr::int(1), var(0) / Expr::int(2)),
            Expr::int(1) / add(Expr::int(2), var(1)),
        ),
        (
            "sqrt(1+u) ∘ (1 + x/2)",
            add(Expr::int(1), var(0) / Expr::int(2)),
            add(Expr::int(1), var(1)).sqrt(),
        ),
        (
            "sin(u) ∘ 1/(1−x)",
            Expr::int(1) / (Expr::int(1) - var(0)),
            var(1).sin(),
        ),
    ] {
        atlas.sweep(
            kind,
            &[1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0],
            |m, _| {
                let order = m as usize;
                let inner_program = ExpressionProgram::compile(
                    std::slice::from_ref(&inner),
                    &[SymbolId(0)],
                    &mut graph(),
                )
                .expect("compiles");
                let outer_program = ExpressionProgram::compile(
                    std::slice::from_ref(&outer),
                    &[SymbolId(1)],
                    &mut graph(),
                )
                .expect("compiles");
                let inner_model = taylor_model(&inner_program, taylor_request(1, order, 4))?;
                let outer_model = taylor_model(
                    &outer_program,
                    TaylorRequest {
                        center: vec![d(1, 1, 0)],
                        domain: vec![d(7, 9, -3)],
                        order,
                        precision: -64,
                    },
                )?;
                Ok::<_, TaylorError>((Arc::new(inner_model), Arc::new(outer_model)))
            },
            |models| {
                // A missing model means the outer or inner construction was refused.
                let (inner, outer) = models
                    .as_ref()
                    .map_err(|e| TaylorPolynomialError::Taylor(e.clone()))?;
                inner
                    .clone()
                    .compose(outer.clone(), &mut graph(), &mut arithmetic())
            },
        );
    }
}

/// Require the promised width on every positive-width root enclosure. The solver
/// also stops at its step cap, even when that leaves a wider certified interval.
fn budgeted_isolation(u: &Univariate, units: usize, steps: usize) -> Result<(), String> {
    let width = dyadic_real(1, 32);
    let report = with_budget(
        WorkBudget {
            refinements: units,
            ..WorkBudget::UNLIMITED
        },
        || {
            isolate_univariate_polynomial_expr_with_config(
                0,
                &u.expr,
                &u.problem,
                RootIsolationConfig {
                    policy: POLICY,
                    max_interval_width: Some(width.clone()),
                    max_refinement_steps: steps,
                },
            )
        },
    )
    .result
    .map_err(|error| format!("{error:?}"))?;
    isolation_complete(report.status).map_err(|error| format!("{error:?}"))?;
    if report.intervals.iter().all(|i| {
        i.exact_root.is_some()
            || (&i.upper - &i.lower)
                .certified_cmp_until(&width, Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .is_some_and(std::cmp::Ordering::is_le)
    }) {
        Ok(())
    } else {
        Err("requested root width was not reached".into())
    }
}

/// Compare monitored and unmonitored isolation and sweep root-refinement allowances at fixed target width.
fn work_budgets(atlas: &mut Atlas) {
    let group = "work budgets";

    atlas.operation(
        group,
        "isolation under a refinement budget",
        "admitted root-refinement units",
        "Isolates and refines every root to width 2^-32 inside with_budget. A denied refinement retains its budget receipt. The 64-step cap can leave an interval wider than requested.",
    );
    let budget_kinds: [(&str, FixedPoly); 3] = [
        ("Mignotte deg 16, a=16", || reals(&mignotte(16, 16))),
        ("close pair 2^-64, deg 8", || reals(&close_pair(8, 64))),
        ("Wilkinson 24", || reals(&wilkinson(24))),
    ];
    for (kind, make_poly) in budget_kinds {
        atlas.sweep(
            kind,
            &powers_of_two(0, 14),
            |m, _| (univariate(make_poly()), m as usize),
            |(u, units)| budgeted_isolation(u, *units, 64),
        );
    }

    atlas.operation(
        group,
        "budget scope overhead",
        "polynomial degree",
        "The same dense 32-bit isolation with no budget scope, an unlimited budget scope, and a cancellable unlimited scope.",
    );
    let common_seed = atlas.rng("budget scope overhead", "dense 32-bit");
    for kind in ["no scope", "unlimited budget", "cancellable"] {
        atlas.sweep(
            kind,
            &powers_of_two(1, 6),
            |m, _| {
                (
                    univariate(dense_int(&mut common_seed.clone(), m as usize, 32)),
                    CancellationToken::new(),
                )
            },
            move |(u, token)| match kind {
                "no scope" => isolate(u).map_err(|e| format!("{e:?}")),
                "unlimited budget" => with_budget(WorkBudget::UNLIMITED, || isolate(u))
                    .result
                    .map_err(|e| format!("{e:?}"))
                    .and_then(|r| r.map_err(|e| format!("{e:?}"))),
                _ => with_cancellable_budget(WorkBudget::UNLIMITED, token, || isolate(u))
                    .result
                    .map_err(|e| format!("{e:?}"))
                    .and_then(|r| r.map_err(|e| format!("{e:?}"))),
            },
        );
    }
}

#[cfg(test)]
#[path = "perf_atlas/tests.rs"]
mod tests;
