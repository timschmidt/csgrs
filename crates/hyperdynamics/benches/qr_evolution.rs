//! Complete fixed-chart and automatic QR flows, including preparation and source projections.
//! Set `QR_EVOLUTION_ITERATIONS` to a positive count for four warmups per method
//! followed by checked, timed runs. Leave it unset for Criterion sampling.
use criterion::{Criterion, black_box};
use std::num::NonZeroUsize;

#[path = "support/iterations.rs"]
mod iterations;
use hyperdynamics::field::{
    EnclosureBudget, EnclosurePolicy, ExpressionField, FieldDefinition,
    coordinates::{
        CoordinateField,
        qr_evolution::{QrEvolution, QrEvolutionOptions, QrEvolutionStatus},
    },
    evolution::{EvolutionOptions, EvolutionRequest},
    taylor_flow::evolution::{FlowTaylorEvolution, FlowTaylorEvolutionStatus},
};
use hyperinterval::{DyadicBudget, DyadicInterval};
use hyperlattice_interval::BoxN;
use hyperreal::{Rational, Real};
use hypersolve::{
    Expr, SymbolId,
    expression_program::{CoordinateChange, ExpressionBudget, ExpressionProgram},
};
#[path = "../tests/support/flow_oracles.rs"]
/// Independent exact series brackets for the rotating line.
mod flow_oracles;
/// Source binding for the first state coordinate.
const X: SymbolId = SymbolId(0);
/// Source binding for the second state coordinate.
const Y: SymbolId = SymbolId(1);
/// Time binding, placed between state coordinates in the compiled program.
const T: SymbolId = SymbolId(2);
/// Construct a dyadic interval for a fixture state, horizon or step cap.
fn d(a: i64, b: i64, e: i32) -> DyadicInterval {
    DyadicInterval::new(a.into(), b.into(), e).unwrap()
}
/// Give each integration its own default enclosure budget.
fn budget() -> EnclosureBudget {
    EnclosureBudget::new(EnclosurePolicy::default())
}
/// Use a separate wide budget to check endpoint widths in exact rational arithmetic.
fn arithmetic() -> DyadicBudget {
    DyadicBudget::new(16384, 1_000_000_000_000)
}
/// One chart and request shared between methods, with analytic source bounds.
struct Fixture {
    /// Criterion group and timing-row label.
    name: &'static str,
    /// Certified starting coordinate system for both methods.
    chart: CoordinateField<2>,
    /// Initial native box and integration horizon.
    request: EvolutionRequest<2>,
    /// Frame-window and native-step controls for the QR branch.
    options: QrEvolutionOptions,
    /// Rational brackets containing both analytic source-coordinate extrema.
    expected: [(Rational, Rational); 2],
    /// Strict rational upper bound on each measured endpoint width.
    width_limit: Rational,
}
/// Build an identity chart with two 3/4 windows and native steps capped at 1/16.
fn fixture(
    name: &'static str,
    outputs: Vec<Expr>,
    initial: [DyadicInterval; 2],
    expected: [(Rational, Rational); 2],
    width_limit: Rational,
) -> Fixture {
    let source = ExpressionProgram::compile(
        &outputs,
        &[Y, T, X],
        &mut ExpressionBudget::new(1_000_000, 100_000_000),
    )
    .unwrap();
    let field = ExpressionField::<2>::from_definition(
        FieldDefinition {
            source: source.definition().clone(),
            time: T,
            state: vec![X, Y],
        },
        &mut budget(),
    )
    .unwrap();
    let a = vec![
        vec![Real::one(), Real::zero()],
        vec![Real::zero(), Real::one()],
    ];
    let chart = field
        .in_coordinates(
            CoordinateChange {
                variables: vec![X, Y],
                to_source: a.clone(),
                from_source: a,
                origin: vec![Real::zero(); 2],
            },
            &mut budget(),
        )
        .unwrap();
    Fixture {
        name,
        chart,
        request: EvolutionRequest {
            start: d(0, 0, 0),
            end: d(3, 3, -1),
            initial: BoxN::new(initial).unwrap(),
        },
        options: QrEvolutionOptions {
            window: d(3, 3, -2),
            maximum_windows: 2,
            taylor_order: Some(3),
            native: EvolutionOptions {
                maximum_step: Some(d(1, 1, -4)),
                ..Default::default()
            },
            ..Default::default()
        },
        expected,
        width_limit,
    }
}
/// Generate a translated interval, rotating uncertain line and tilted linear equilibrium.
fn fixtures() -> Vec<Fixture> {
    let p = |a: i64, b: i64| (Rational::from(a), Rational::from(b));
    let t = Rational::from(3) / Rational::from(2);
    let cos = flow_oracles::alternating_trig(&t, false);
    let sin = flow_oracles::alternating_trig(&t, true);
    assert!(cos.0.is_positive() && sin.0.is_positive());
    let mut result = vec![
        fixture(
            "constant",
            vec![Expr::int(2), Expr::int(1)],
            [d(-1, 1, 0), d(0, 0, 0)],
            [
                p(2, 4),
                (
                    Rational::from(3) / Rational::from(2),
                    Rational::from(3) / Rational::from(2),
                ),
            ],
            Rational::from(3),
        ),
        // For initial x in [-1,1], y=0, exact solution is (x*cos(t),x*sin(t)).
        // Independent exact alternating-series outer bounds cover both extremal
        // source points and therefore the complete line-segment input image.
        fixture(
            "rotation_uncertainty",
            vec![-Expr::anonymous_symbol(Y), Expr::anonymous_symbol(X)],
            [d(-1, 1, 0), d(0, 0, 0)],
            [(-&cos.1, cos.1), (-&sin.1, sin.1)],
            Rational::from(10),
        ),
    ];
    let q = |n: i64| Expr::real(Real::from(Rational::from(n) / Rational::from(25)));
    let x = Expr::anonymous_symbol(X);
    let y = Expr::anonymous_symbol(Y);
    // Zero is the exact equilibrium. The tilted Jacobian has a larger infinity
    // norm in the original frame; selected QR frames certify longer Picard steps.
    let mut tilted = fixture(
        "tilted_equilibrium",
        vec![q(7) * x.clone() + q(24) * y.clone(), q(24) * x + q(-7) * y],
        [d(0, 0, 0), d(0, 0, 0)],
        [p(0, 0), p(0, 0)],
        Rational::from(1) / Rational::from(1_i64 << 48),
    );
    tilted.request.end = d(7, 7, -2);
    tilted.options.window = d(7, 7, -3);
    tilted.options.native.maximum_step = Some(d(7, 7, -3));
    result.push(tilted);
    result
}
/// Retain the fixed-chart proof and its source projections through the measured operation.
struct FixedRun {
    /// Complete unchanging-chart Taylor evolution.
    native: FlowTaylorEvolution<2>,
    /// Initial box projected into source coordinates.
    initial: BoxN<DyadicInterval, 2>,
    /// Source-coordinate tube and endpoint for every certified native segment.
    source: Vec<(BoxN<DyadicInterval, 2>, BoxN<DyadicInterval, 2>)>,
}
/// Prepare third-order Taylor coefficients, integrate in the initial chart and project each segment.
fn fixed(f: &Fixture) -> FixedRun {
    let mut b = budget();
    let initial = f
        .chart
        .source_enclosure(&f.request.initial, &mut b)
        .unwrap();
    let p = f.chart.transformed_field().flow_taylor(3, &mut b).unwrap();
    let native = p.integrate(f.request.clone(), f.options.native.clone(), &mut b);
    assert!(
        matches!(native.status(), FlowTaylorEvolutionStatus::Completed),
        "{:?}",
        native.status()
    );
    let source = native
        .segments()
        .map(|s| {
            (
                f.chart.source_enclosure(s.tube(), &mut b).unwrap(),
                f.chart.source_enclosure(s.end_enclosure(), &mut b).unwrap(),
            )
        })
        .collect();
    FixedRun {
        native,
        initial,
        source,
    }
}
/// Integrate under the configured QR schedule and require whole-horizon completion.
fn selected(f: &Fixture) -> QrEvolution<2> {
    let r = f
        .chart
        .integrate_qr(f.request.clone(), f.options.clone(), &mut budget());
    assert!(
        matches!(r.status(), QrEvolutionStatus::Completed),
        "{:?}",
        r.status()
    );
    r
}
/// Require both analytic extrema in each endpoint lane and enforce the fixture width ceiling.
fn check(f: &Fixture, end: &BoxN<DyadicInterval, 2>) -> Vec<Rational> {
    end.lanes()
        .unwrap()
        .iter()
        .zip(&f.expected)
        .map(|(x, (lo, hi))| {
            let q = x.to_rational(&mut arithmetic()).unwrap();
            assert!(q.contains_point(lo));
            assert!(q.contains_point(hi));
            let width = q.width().unwrap();
            assert!(width < f.width_limit);
            width
        })
        .collect()
}
/// Verify both methods before timing, then check and drop each complete timed result.
fn run(c: &mut Criterion, iterations: Option<NonZeroUsize>) {
    for f in fixtures() {
        let a = fixed(&f);
        let b = selected(&f);
        assert_eq!(a.native.reached_time(), &f.request.end);
        assert_eq!(b.reached_time(), &f.request.end);
        assert_eq!(a.initial, f.request.initial);
        assert_eq!(b.windows().len(), 2);
        let aw = check(&f, &a.source.last().unwrap().1);
        let bw = check(&f, b.source_end_enclosure().unwrap());
        eprintln!(
            "COMPLETED {} fixed_widths={:?} qr_widths={:?}",
            f.name,
            aw.iter()
                .map(Rational::to_f64_enclosure)
                .collect::<Vec<_>>(),
            bw.iter()
                .map(Rational::to_f64_enclosure)
                .collect::<Vec<_>>()
        );
        if let Some(iterations) = iterations {
            for mode in ["fixed", "qr"] {
                for _ in 0..4 {
                    if mode == "fixed" {
                        drop(black_box(fixed(&f)));
                    } else {
                        drop(black_box(selected(&f)));
                    }
                }
                let start = std::time::Instant::now();
                for _ in 0..iterations.get() {
                    if mode == "fixed" {
                        let r = fixed(&f);
                        check(&f, &r.source.last().unwrap().1);
                        drop(black_box(r));
                    } else {
                        let r = selected(&f);
                        check(&f, r.source_end_enclosure().unwrap());
                        drop(black_box(r));
                    }
                }
                println!(
                    "TIME {} {mode} iterations={iterations} ns_per_operation={}",
                    f.name,
                    start.elapsed().as_nanos() / iterations.get() as u128
                );
            }
        } else {
            let mut g = c.benchmark_group(f.name);
            g.bench_function("fixed", |b| {
                b.iter(|| {
                    let r = fixed(black_box(&f));
                    check(&f, &r.source.last().unwrap().1);
                    drop(black_box(r));
                })
            });
            g.bench_function("qr", |b| {
                b.iter(|| {
                    let r = selected(black_box(&f));
                    check(&f, r.source_end_enclosure().unwrap());
                    drop(black_box(r));
                })
            });
            g.finish();
        }
    }
}
/// Run the three fixture pairs using the selected timing mode and Criterion command line.
pub fn benches() {
    let iterations =
        iterations::manual_iterations(std::env::var_os("QR_EVOLUTION_ITERATIONS").as_deref())
            .unwrap_or_else(|message| {
                eprintln!("{message}");
                std::process::exit(2);
            });
    run(&mut Criterion::default().configure_from_args(), iterations);
}

/// Emit Criterion’s final summary after the fixture group completes.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
