//! Taylor-mode ODE coefficients `x_(k+1) = [f(t, x)]_k / (k + 1)` over boxes.
#![cfg(feature = "taylor-model")]
use hyperinterval::{DyadicBudget, DyadicInterval};
use hypersolve::{
    Expr, SymbolId,
    expression_program::{
        ExpressionBudget, ExpressionError, ExpressionProgram, OdeBinding, TaylorError,
    },
};
/// Start a fresh structural entry and work budget for a fixture operation.
fn g() -> ExpressionBudget {
    ExpressionBudget::new(1_000_000, 100_000_000)
}
/// Start a fresh dyadic precision and work budget for a scalar calculation.
fn a() -> DyadicBudget {
    DyadicBudget::new(16384, 1_000_000_000_000)
}
/// Construct the closed interval with integer endpoints scaled by the given power of two.
fn d(l: i64, u: i64, e: i32) -> DyadicInterval {
    DyadicInterval::new(l.into(), u.into(), e).unwrap()
}
/// Refer to the variable with this identifier in a fixture expression.
fn s(id: u32) -> Expr {
    Expr::anonymous_symbol(SymbolId(id))
}
/// Compile the ordered derivative outputs with the specified binding-slot order.
fn program(outputs: &[Expr], variables: &[u32]) -> ExpressionProgram {
    let ids: Vec<_> = variables.iter().map(|&v| SymbolId(v)).collect();
    ExpressionProgram::compile(outputs, &ids, &mut g()).unwrap()
}
/// Evaluate at grid −64 and check the complete row and degree counts whenever a table is returned.
fn series(
    program: &ExpressionProgram,
    bindings: &[OdeBinding],
    start: DyadicInterval,
    initial: &[DyadicInterval],
    degree: usize,
) -> Option<Vec<Vec<DyadicInterval>>> {
    let result = program
        .ode_taylor_coefficients(bindings, &start, initial, degree, -64, &mut g(), &mut a())
        .unwrap();
    if let Some(rows) = &result {
        assert_eq!(rows.len(), initial.len());
        for row in rows {
            assert_eq!(row.len(), degree + 1);
        }
    }
    result
}
/// Require containment of the exact rational witness and a width of at most 2⁻⁶⁰.
fn tight(enclosure: &DyadicInterval, numerator: i64, denominator: i64) {
    let q = enclosure.to_rational(&mut a()).unwrap();
    let value = hyperreal::Rational::from(numerator) / hyperreal::Rational::from(denominator);
    assert!(q.contains_point(&value), "{enclosure:?} lacks {value}");
    assert!(
        enclosure
            .width(&mut a())
            .unwrap()
            .subset_of(&d(0, 1, -60), &mut a())
            .unwrap(),
        "{enclosure:?}"
    );
}

#[test]
/// Check point-start coefficients against independent rational expectations for four differential systems.
fn point_series_match_closed_form_solutions() {
    use OdeBinding::{State, Time};
    // (x, y)' = (y, -x) from (1, 0): x = cos t, y = -sin t.
    let rotation = program(&[s(2), -s(1)], &[1, 2]);
    let x = series(
        &rotation,
        &[State(0), State(1)],
        d(0, 0, 0),
        &[d(1, 1, 0), d(0, 0, 0)],
        5,
    )
    .unwrap();
    for (got, (n, m)) in x[0]
        .iter()
        .zip([(1, 1), (0, 1), (-1, 2), (0, 1), (1, 24), (0, 1)])
    {
        tight(got, n, m);
    }
    for (got, (n, m)) in x[1]
        .iter()
        .zip([(0, 1), (-1, 1), (0, 1), (1, 6), (0, 1), (-1, 120)])
    {
        tight(got, n, m);
    }
    // x' = x^2 from 1: x = 1/(1 - t), every coefficient one.
    let riccati = program(&[s(1) * s(1)], &[1]);
    for got in &series(&riccati, &[State(0)], d(0, 0, 0), &[d(1, 1, 0)], 6).unwrap()[0] {
        tight(got, 1, 1);
    }
    // x' = t x from x(0) = 1: x = exp(t^2/2). Bindings follow the program's
    // own slot order (state first here). This first expansion starts at zero.
    let growth = program(&[s(9) * s(1)], &[1, 9]);
    let x = series(&growth, &[State(0), Time], d(0, 0, 0), &[d(1, 1, 0)], 4).unwrap();
    for (got, (n, m)) in x[0].iter().zip([(1, 1), (0, 1), (1, 2), (0, 1), (1, 8)]) {
        tight(got, n, m);
    }
    // From t = 1 with x(1) = 1: x = exp((t^2 - 1)/2), so x' = 1, x''/2 = 1,
    // x'''/6 = 2/3.
    let x = series(&growth, &[State(0), Time], d(1, 1, 0), &[d(1, 1, 0)], 3).unwrap();
    for (got, (n, m)) in x[0].iter().zip([(1, 1), (1, 1), (1, 1), (2, 3)]) {
        tight(got, n, m);
    }
    // Transcendental and guarded primitives: x' = sin(x) + ln(1 + t) at (0, 0)
    // has x_1 = 0 and x_2 = [cos(x) x' + 1/(1+t)]_0 / 2 = 1/2. Then
    // [sin x]_2 = x_2 = 1/2 and [ln(1+t)]_2 = -1/2 cancel, so x_3 = 0, while
    // x_4 = ([sin x]_3 + [ln(1+t)]_3) / 4 = (x_3 + 1/3) / 4 = 1/12.
    let mixed = program(&[s(1).sin() + (Expr::int(1) + s(9)).ln()], &[1, 9]);
    let x = series(&mixed, &[State(0), Time], d(0, 0, 0), &[d(0, 0, 0)], 4).unwrap();
    for (got, (n, m)) in x[0].iter().zip([(0, 1), (0, 1), (1, 2), (0, 1), (1, 12)]) {
        tight(got, n, m);
    }
}

#[test]
/// Check independent Riccati coefficients at both initial endpoints and time-dependent corner inclusions.
fn box_coefficients_contain_every_corner_solution() {
    use OdeBinding::State;
    // x' = x^2: x_k = x0^(k+1) for each initial value x0 in [1/2, 1].
    let riccati = program(&[s(1) * s(1)], &[1]);
    let x = series(&riccati, &[State(0)], d(0, 0, 0), &[d(1, 2, -1)], 4).unwrap();
    for (k, got) in x[0].iter().enumerate() {
        let q = got.to_rational(&mut a()).unwrap();
        for x0 in [1, 2] {
            let base = hyperreal::Rational::from(x0) / hyperreal::Rational::from(2);
            let mut power = base.clone();
            for _ in 0..k {
                power *= base.clone();
            }
            let expected = if k == 0 { base.clone() } else { power };
            assert!(q.contains_point(&expected), "degree {k}: {got:?}");
        }
    }
    // An interval start (a remainder evaluation over a time interval) contains
    // the point-start values of a time-dependent field.
    let growth = program(&[s(9) * s(1)], &[1, 9]);
    let bindings = [State(0), OdeBinding::Time];
    let wide = series(&growth, &bindings, d(0, 1, -2), &[d(1, 2, -1)], 3).unwrap();
    for start in [d(0, 0, 0), d(1, 1, -2)] {
        for initial in [d(1, 1, -1), d(1, 1, 0)] {
            let point = series(&growth, &bindings, start.clone(), &[initial], 3).unwrap();
            for (wide, point) in wide[0].iter().zip(&point[0]) {
                assert!(
                    point.subset_of(wide, &mut a()).unwrap(),
                    "{point:?} {wide:?}"
                );
            }
        }
    }
}

/// At x = 1 both fields admit the constant trajectory x(t) = 1. Its first
/// coefficient uses the finite field value. The higher derivative formula
/// needs a denominator that vanishes at the same endpoint.
#[test]
fn first_ode_coefficient_uses_inverse_function_value_at_its_boundary() {
    let initial = [d(1, 1, 0)];
    let time = d(0, 0, 0);
    for (field, outside) in [(s(1).acos(), 2), (s(1).acosh(), 0)] {
        let rhs = program(&[field], &[1]);
        let coefficients = |state: &[DyadicInterval], degree| {
            series(&rhs, &[OdeBinding::State(0)], time.clone(), state, degree)
        };
        assert_eq!(
            coefficients(&initial, 1),
            Some(vec![vec![d(1, 1, 0), d(0, 0, 0)]])
        );
        assert_eq!(coefficients(&initial, 2), None);
        assert_eq!(coefficients(&[d(outside, outside, 0)], 1), None);
    }
}

#[test]
/// Exercise guard refusal, empty inputs, degree zero, binding counts and invalid state indices.
fn unavailable_recurrences_and_invalid_shapes_are_distinct() {
    use OdeBinding::{State, Time};
    // sqrt(x) with x reaching zero: the square-root recurrence would divide by
    // an enclosure of zero, so the coefficients are unavailable, not an error.
    let root = program(&[s(1).sqrt()], &[1]);
    assert!(series(&root, &[State(0)], d(0, 0, 0), &[d(0, 1, 0)], 2).is_none());
    assert!(series(&root, &[State(0)], d(0, 0, 0), &[d(1, 2, 0)], 2).is_some());
    // Empty boxes publish nothing.
    let rotation = program(&[s(2), -s(1)], &[1, 2]);
    let empty = DyadicInterval::empty();
    assert!(
        series(
            &rotation,
            &[State(0), State(1)],
            empty.clone(),
            &vec![d(0, 0, 0); 2],
            2
        )
        .is_none()
    );
    assert!(
        series(
            &rotation,
            &[State(0), State(1)],
            d(0, 0, 0),
            &[empty, d(0, 0, 0)],
            2
        )
        .is_none()
    );
    // Degree zero is the initial box itself.
    let zero = series(
        &rotation,
        &[State(0), State(1)],
        d(0, 0, 0),
        &[d(1, 1, 0), d(0, 0, 0)],
        0,
    )
    .unwrap();
    assert_eq!(zero, vec![vec![d(1, 1, 0)], vec![d(0, 0, 0)]]);
    let call = |bindings: &[OdeBinding], initial: &[DyadicInterval]| {
        rotation.ode_taylor_coefficients(bindings, &d(0, 0, 0), initial, 2, -64, &mut g(), &mut a())
    };
    assert!(matches!(
        call(&[State(0)], &vec![d(0, 0, 0); 2]),
        Err(TaylorError::Expression(_))
    ));
    assert!(matches!(
        call(&[State(0), State(1)], &[d(0, 0, 0)]),
        Err(TaylorError::OdeShape {
            outputs: 2,
            state: 1,
            lane: None
        })
    ));
    assert!(matches!(
        call(&[State(0), State(2)], &vec![d(0, 0, 0); 2]),
        Err(TaylorError::OdeShape { lane: Some(2), .. })
    ));
    assert!(
        call(&[Time, State(1)], &vec![d(0, 0, 0); 2])
            .unwrap()
            .is_some()
    );
}

/// Returning degree zero still visits and copies every initial lane.
#[test]
fn initial_coefficient_rows_require_graph_work() {
    let rhs = program(&[Expr::int(1), Expr::int(1)], &[]);
    let initial = [d(2, 2, 0), d(3, 3, 0)];
    let call = |graph: &mut ExpressionBudget| {
        rhs.ode_taylor_coefficients(&[], &d(0, 0, 0), &initial, 0, -64, graph, &mut a())
    };
    assert!(matches!(
        call(&mut ExpressionBudget::new(100, 0)),
        Err(TaylorError::Expression(ExpressionError::WorkExhausted))
    ));
    assert_eq!(
        call(&mut g()).unwrap().unwrap(),
        vec![vec![initial[0].clone()], vec![initial[1].clone()]]
    );
}

/// Ten copies of the same derivative share a graph node but produce thirty coefficient slots.
#[test]
fn repeated_ode_outputs_respect_result_entry_limit_and_retry() {
    let rhs = program(&vec![Expr::int(1); 10], &[]);
    let initial = vec![d(0, 0, 0); 10];
    let call = |limit| {
        rhs.ode_taylor_coefficients(
            &[],
            &d(0, 0, 0),
            &initial,
            2,
            -64,
            &mut ExpressionBudget::new(limit, 100_000),
            &mut a(),
        )
    };
    assert!(matches!(
        call(12),
        Err(TaylorError::Expression(ExpressionError::SizeExhausted))
    ));
    assert!(matches!(
        call(29),
        Err(TaylorError::Expression(ExpressionError::SizeExhausted))
    ));
    assert_eq!(
        call(30).unwrap().unwrap(),
        vec![vec![d(0, 0, 0), d(1, 1, 0), d(0, 0, 0)]; 10]
    );
}

/// The degree-five step retains 1 + 2 + 3 + 4 + 5 convolution pairs. For
/// x′ = x² starting at one, the solution 1/(1 − t) has every coefficient one.
#[test]
fn ode_convolution_table_obeys_the_entry_limit_across_rows() {
    let rhs = program(&[s(1) * s(1)], &[1]);
    let call = |limit| {
        rhs.ode_taylor_coefficients(
            &[OdeBinding::State(0)],
            &d(0, 0, 0),
            &[d(1, 1, 0)],
            5,
            -64,
            &mut ExpressionBudget::new(limit, 100_000),
            &mut a(),
        )
    };
    assert!(matches!(
        call(14),
        Err(TaylorError::Expression(ExpressionError::SizeExhausted))
    ));
    assert_eq!(call(15).unwrap(), Some(vec![vec![d(1, 1, 0); 6]]));
}

/// Four reachable nodes need twelve coefficients at the third step. The
/// unused constant and repeated output allocate no additional coefficient
/// rows. Both lanes integrate x′ = 8t from their respective initial values.
#[test]
fn reachable_ode_nodes_share_series_across_repeated_outputs() {
    use hypersolve::expression_program::{BinaryOperation, ExpressionNode};
    let mut definition = program(&[s(0)], &[0]).definition().clone();
    for input in 0..3 {
        definition.nodes.push(ExpressionNode::Binary {
            operation: BinaryOperation::Add,
            left: input,
            right: input,
        });
    }
    definition.nodes.push(ExpressionNode::Constant(0.into()));
    definition.outputs = vec![3, 3];
    let rhs = ExpressionProgram::from_definition(definition, &mut g()).unwrap();
    let call = |limit| {
        rhs.ode_taylor_coefficients(
            &[OdeBinding::Time],
            &d(0, 0, 0),
            &[d(0, 0, 0), d(1, 1, 0)],
            3,
            -64,
            &mut ExpressionBudget::new(limit, 100_000),
            &mut a(),
        )
    };
    let denied = call(11);
    assert!(
        matches!(
            denied,
            Err(TaylorError::Expression(ExpressionError::SizeExhausted))
        ),
        "{denied:?}"
    );
    let zero = d(0, 0, 0);
    assert_eq!(
        call(12).unwrap(),
        Some(vec![
            vec![zero.clone(), zero.clone(), d(4, 4, 0), zero.clone()],
            vec![d(1, 1, 0), zero.clone(), d(4, 4, 0), zero],
        ])
    );
}

/// The zero-dimensional system has no coefficient entries at any order.
#[test]
fn empty_ode_system_needs_no_degree_table() {
    let rhs = program(&[], &[]);
    let result = rhs
        .ode_taylor_coefficients(
            &[],
            &d(0, 0, 0),
            &[],
            usize::MAX,
            -64,
            &mut ExpressionBudget::new(0, 0),
            &mut a(),
        )
        .unwrap();
    assert_eq!(result, Some(vec![]));
    assert!(
        rhs.ode_taylor_coefficients(
            &[],
            &DyadicInterval::empty(),
            &[],
            usize::MAX,
            -64,
            &mut ExpressionBudget::new(0, 0),
            &mut a(),
        )
        .unwrap()
        .is_none()
    );
}

/// Repeated time bindings allocate independent series in the ODE substitution table.
#[test]
fn ode_binding_series_respect_the_entry_limit() {
    let variables: Vec<_> = (0..10).collect();
    let rhs = program(&[s(9)], &variables);
    let bindings = [OdeBinding::Time; 10];
    let call = |limit| {
        rhs.ode_taylor_coefficients(
            &bindings,
            &d(1, 1, 0),
            &[d(0, 0, 0)],
            3,
            -64,
            &mut ExpressionBudget::new(limit, 100_000),
            &mut a(),
        )
    };
    assert!(matches!(
        call(14),
        Err(TaylorError::Expression(ExpressionError::SizeExhausted))
    ));
    // x' = 1 + elapsed time, so x = elapsed time + elapsed time squared / 2.
    assert_eq!(
        call(100).unwrap().unwrap(),
        vec![vec![d(0, 0, 0), d(1, 1, 0), d(1, 1, -1), d(0, 0, 0)]]
    );
}

/// For x' = x^p at a = ±1 the third normalized derivative is
/// p(2p−1) a^(3p−2) / 6. Its sign includes the parity of the original exponent.
#[test]
fn minimum_integer_power_preserves_the_ode_coefficient() {
    use hyperreal::Rational;
    for exponent in [i64::MIN, i64::MIN + 1] {
        let rhs = program(&[s(1).powi(exponent)], &[1]);
        for initial in [-1, 1] {
            let x = series(
                &rhs,
                &[OdeBinding::State(0)],
                d(0, 0, 0),
                &[d(initial, initial, 0)],
                3,
            )
            .unwrap();
            let first = if exponent % 2 == 0 { 1 } else { initial };
            tight(&x[0][0], initial, 1);
            tight(&x[0][1], first, 1);
            tight(&x[0][2], exponent, 2 * initial);
            let p = Rational::from(exponent);
            let third = &p * &(Rational::from(2) * p.clone() - Rational::from(1))
                / Rational::from(6 * first);
            assert!(
                x[0][3]
                    .to_rational(&mut a())
                    .unwrap()
                    .contains_point(&third)
            );
        }
        assert!(series(&rhs, &[OdeBinding::State(0)], d(0, 0, 0), &[d(0, 0, 0)], 3).is_none());
    }
}
