//! Check exact chart coefficients and interruption of their construction.

use super::*;
use crate::test_support::{after_denial, check_rational_dispatch, decided, decided_ok};

/// With unit weights this frame has determinant one and homogeneous
/// coordinates (1−t)², 2t(1−t), t². Warm only the input power basis.
fn arch() -> RationalBezier2 {
    let curve =
        RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 0), pt!(1, 1)], vec![r!(1); 3]).unwrap();
    curve.homogeneous_power_basis().unwrap();
    curve
}

/// Refusal and cancellation must stop inside the request, even if the
/// caller ignores the outer budget receipt. Retry the same input after each.
fn interrupt<T>(
    len: usize,
    slots: std::ops::Range<usize>,
    query: impl Fn() -> Classification<T>,
    verify: impl Fn(T),
) {
    use crate::storage::interrupt_workspace_for;
    for skip in slots {
        assert!(matches!(
            interrupt_workspace_for::<Real, _>(len, skip, None, &query),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        let token = crate::CancellationToken::new();
        let stopped = hypersolve::work_budget::with_cancellable_budget(
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                assert!(matches!(
                    interrupt_workspace_for::<Real, _>(len, skip, Some(token.clone()), &query),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ));
            },
        );
        assert_eq!(
            stopped.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        verify(decided(query()));
    }
}

/// Both the dual coordinates and chart rows retain the high degree
/// slots, even though the primary map reduces to t.
fn verify_identity(map: ConicParameterMap2) {
    assert_eq!(
        map.coordinates,
        [
            vec![r!(1), r!(-2), r!(1)],
            vec![r!(0), r!(2), r!(-2)],
            vec![r!(0), r!(0), r!(1)]
        ]
    );
    assert_eq!(
        map.primary,
        (vec![r!(0), r!(2), r!(0)], vec![r!(2), r!(0), r!(0)])
    );
    assert_eq!((map.range_start, map.range_span), (r!(0), r!(1)));
}

/// Three forms, two doubles, three sums and three localization rows.
#[test]
fn primary_chart_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let curve = arch();
        let run = || conic_parameter_map(&curve, &curve, &policy).unwrap();
        verify_identity(decided(check_rational_dispatch((0, 69), run)));
        interrupt(3, 0..11, run, verify_identity);
    }
}

/// A denied request cannot use the warm basis to publish a new chart.
#[test]
fn primary_chart_denial() {
    let curve = arch();
    let run = || conic_parameter_map(&curve, &curve, &CurveContext::STRICT).unwrap();
    after_denial(|| {
        assert!(matches!(
            run(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        ))
    });
    verify_identity(decided(check_rational_dispatch((0, 69), run)));
}

/// At t=1 the left chart t(1−t)/(1−t) has a pole. The right
/// chart maps the selected endpoint to one. A storage failure during
/// fallback must never turn into the primary chart's absence.
#[test]
fn alternate_chart_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let curve = arch();
        let map = decided_ok(conic_parameter_map(&curve, &curve, &policy));
        let equation = [r!(-1), r!(1)];
        let left = decided_ok(conic_parameter_candidate(
            &equation,
            (&[r!(0), r!(1), r!(-1)], &[r!(1), r!(-1)]),
            &policy,
        ));
        let endpoint = BezierParameter2::Exact(r!(1));
        let run = || {
            conic_parameter_from_curve_parameter(&map, &left, &equation, &endpoint, false, &policy)
                .unwrap()
        };
        let verify = |image| assert_eq!(image, Some(endpoint.clone()));
        verify(decided(check_rational_dispatch((0, 24), run)));
        interrupt(3, 0..14, run, verify);
    }
}

/// The initial constant term is needed even for a zero residual.
/// The quadratic has X²+2XY+Y²−4YW identically zero.
#[test]
fn implicit_accumulator_storage() {
    let curve = arch();
    let equation = [r!(1), r!(2), r!(1), r!(0), r!(-4), r!(0)];
    let run = || substitute_implicit_conic(&equation, curve.homogeneous_power_basis().unwrap());
    interrupt(1, 0..1, run, |row| assert_eq!(row, vec![r!(0); 5]));
    assert_eq!(
        decided(check_rational_dispatch((0, 84), run)),
        vec![r!(0); 5]
    );
}

/// A missing polynomial denotes zero when normalizing a chart.
#[test]
fn empty_chart_storage() {
    let run = || trim_power_polynomial(Vec::new(), &CurveContext::STRICT);
    interrupt(1, 0..1, run, |row| assert_eq!(row, vec![r!(0)]));
}

/// For X=2t and Y=2t², the inverse graph map has numerator 2t
/// and constant denominator two. The cleared identity must be exact.
#[test]
fn graph_chart_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parabola =
            RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 0), pt!(2, 2)], vec![r!(1); 3])
                .unwrap();
        let graph = decided_ok(parabola.polynomial_graph(Axis2::X, &policy)).unwrap();
        let basis = parabola.homogeneous_power_basis().unwrap();
        let run = || graph.contains_curve(&parabola, &policy).unwrap();
        assert!(decided(run()));
        assert!(decided(check_rational_dispatch((0, 94), run)));
        interrupt(3, 0..3, run, |inside| assert!(inside));
        assert_eq!(
            decided(graph.parameter_map(basis)),
            (vec![r!(0), r!(2), r!(0)], vec![r!(2), r!(0), r!(0)])
        );
    }
}

/// Preserve high zeros, an empty coordinate and a genuine pole at one.
/// Reversal of the source range changes the denominator sign.
#[test]
fn ragged_chart_rows() {
    let curve = RationalParametricCurve2::new(vec![r!(3)], vec![], vec![r!(1), r!(-1), r!(0)]);
    let form = || homogeneous_linear_form(&curve, &[r!(1), r!(2), r!(-3)]);
    interrupt(3, 0..1, form, |row| {
        assert_eq!(row, vec![r!(0), r!(3), r!(0)])
    });
    let map = || local_parameter_map(&curve.x_numerator, &curve.weight, &r!(2), &r!(-2));
    interrupt(3, 0..3, map, |pair| {
        assert_eq!(
            pair,
            (vec![r!(1), r!(2), r!(0)], vec![r!(-2), r!(2), r!(0)])
        )
    });
    assert_eq!(
        decided(add_power_polynomials(&curve.x_numerator, &curve.weight)),
        vec![r!(4), r!(-1), r!(0)]
    );
    let empty = RationalParametricCurve2::new(vec![], vec![], vec![]);
    assert_eq!(
        decided(homogeneous_linear_form(&empty, &[r!(1), r!(2), r!(3)])),
        vec![r!(0)]
    );
}

/// For u=(2−t)/(1+t), the four cells of the correspondence are
/// −2,1,1,1. Neither a refused inner row nor a missing outer grid
/// permits removing candidates from the intersection report.
#[test]
fn residual_chart_storage() {
    let run = || correspondence_grid(&[r!(2), r!(-1)], &[r!(1), r!(1)]);
    let verify = |grid: BivariatePolynomial| {
        assert_eq!(
            grid.coefficients,
            vec![vec![r!(-2), r!(1)], vec![r!(1), r!(1)]]
        )
    };
    interrupt(2, 0..2, run, verify);
    assert_eq!(
        crate::storage::refuse_workspace_for::<Vec<Real>, _>(2, run),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    verify(decided(run()));
}

/// A horizontal line has constant dependent coordinate three and
/// the quadratic has y = t². Both use x = 2t. Keep the line's
/// explicit zero slope and the full degree of the parabola on retry.
#[test]
fn graph_coefficient_storage() {
    let line = RationalBezier2::try_new(vec![pt!(0, 3), pt!(2, 3)], vec![r!(1); 2]).unwrap();
    let parabola =
        RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 0), pt!(2, 1)], vec![r!(1); 3]).unwrap();
    parabola.homogeneous_power_basis().unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (curve, coefficients) in [
            (&line, vec![r!(3), r!(0)]),
            (&parabola, vec![r!(0), r!(0), r!(1)]),
        ] {
            let query = || curve.polynomial_graph(Axis2::X, &policy).unwrap();
            let check = |g: Option<PolynomialGraph2>| {
                let g = g.unwrap();
                assert_eq!((g.origin, g.scale), (r!(0), r!(2)));
                assert_eq!(g.dependent, coefficients);
            };
            check(decided(query()));
            interrupt(coefficients.len(), 0..1, query, check);
        }
    }
}
