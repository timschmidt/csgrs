#![cfg(feature = "taylor-model")]
//! The mean-value remainder for order-one Taylor models encloses the function
//! at every sampled point, reuses the regular Jacobian, and is refused at
//! other orders.
use hyperinterval::{DyadicBudget, DyadicInterval};
use hyperreal::{Rational, Real};
use hypersolve::{
    Expr, SymbolId,
    expression_program::{
        ExpressionBudget, ExpressionProgram, TaylorError, TaylorRemainder, TaylorRequest,
    },
};

/// Start a fresh structural entry and work budget for this program or model.
fn graph() -> ExpressionBudget {
    ExpressionBudget::new(100_000, 10_000_000)
}
/// Start a fresh dyadic precision and work budget.
fn scalar() -> DyadicBudget {
    DyadicBudget::new(16384, 1_000_000_000_000)
}
/// Construct an exact closed interval with both endpoints on the indicated binary grid.
fn d(a: i64, b: i64, e: i32) -> DyadicInterval {
    DyadicInterval::new(a.into(), b.into(), e).unwrap()
}

/// Compile the two outputs xy + sin(x) and x² − y in binding order (x,y).
fn source() -> ExpressionProgram {
    let (x, y) = (SymbolId(1), SymbolId(2));
    let (u, v) = (Expr::anonymous_symbol(x), Expr::anonymous_symbol(y));
    ExpressionProgram::compile(
        &[u.clone() * v.clone() + u.clone().sin(), u.clone() * u - v],
        &[x, y],
        &mut graph(),
    )
    .unwrap()
}

/// x in [0, 1/2], y in [1/4, 3/4], centred at (1/4, 1/2).
fn request(order: usize) -> TaylorRequest {
    TaylorRequest {
        center: vec![d(1, 1, -2), d(1, 1, -1)],
        domain: vec![d(0, 2, -2), d(1, 3, -2)],
        order,
        precision: -64,
    }
}

/// Convert a finite fixture width to binary64 for the positivity check and printed comparison.
fn width(value: &DyadicInterval) -> f64 {
    let w = value.width(&mut scalar()).unwrap();
    let (m, e) = w.upper().unwrap();
    m.to_string().parse::<f64>().unwrap() * 2f64.powi(e)
}

#[test]
/// Compare the two centered polynomials and check each mean-value image on the 25 dyadic grid points.
fn mean_value_models_enclose_sampled_values_and_reuse_the_jacobian() {
    let program = source();
    let model = program
        .taylor_model_with(
            request(1),
            TaylorRemainder::MeanValue,
            &mut graph(),
            &mut scalar(),
        )
        .unwrap();
    let lagrange = program
        .taylor_model(request(1), &mut graph(), &mut scalar())
        .unwrap();
    // Same exact polynomial; only the remainder form differs.
    assert_eq!(model.terms().len(), lagrange.terms().len());
    for (a, b) in model.terms().iter().zip(lagrange.terms()) {
        assert_eq!(
            model.coefficient_requests()[a.request_index()],
            lagrange.coefficient_requests()[b.request_index()]
        );
        assert_eq!(a.coefficient(), b.coefficient());
    }
    // One remainder term per first-order coefficient, each keyed by it.
    assert_eq!(model.remainder_terms().len(), 4);
    let mut keys = std::collections::BTreeSet::new();
    for term in model.remainder_terms() {
        let request = &model.coefficient_requests()[term.request_index()];
        assert_eq!(request.powers.len(), 1);
        assert_eq!(request.powers[0].1, 1);
        keys.insert((request.output, request.powers[0].0));
    }
    assert_eq!(
        keys,
        [
            (0, SymbolId(1)),
            (0, SymbolId(2)),
            (1, SymbolId(1)),
            (1, SymbolId(2))
        ]
        .into()
    );
    for i in 0..=4_i64 {
        for j in 0..=4_i64 {
            let (px, py) = (d(i, i, -3), d(2 + j, 2 + j, -3));
            let image = model
                .enclose_on(&[px.clone(), py.clone()], &mut graph(), &mut scalar())
                .unwrap();
            let point = [
                Real::new(Rational::fraction(i, 8).unwrap()),
                Real::new(Rational::fraction(2 + j, 8).unwrap()),
            ];
            let exact = program.eval_real(&point, &mut graph()).unwrap();
            assert_eq!(image.len(), 2);
            assert_eq!(exact.len(), 2);
            for (value, enclosure) in exact.iter().zip(&image) {
                let tight = DyadicInterval::from_real(value, -80, &mut scalar()).unwrap();
                assert!(
                    tight.subset_of(enclosure, &mut scalar()).unwrap(),
                    "({i}, {j}) escapes {enclosure:?}"
                );
            }
        }
    }
    // Both remainders are of second order; record their widths.
    for (mean, lagr) in model.remainder().iter().zip(lagrange.remainder()) {
        let (m, l) = (width(mean), width(lagr));
        assert!(m.is_finite() && l.is_finite() && m > 0.0);
        eprintln!("remainder width: mean value {m:.4e}, Lagrange {l:.4e}");
    }
}

#[test]
/// Orders zero and two must both return an error carrying the rejected order.
fn mean_value_remainder_is_refused_outside_order_one() {
    for order in [0, 2] {
        assert!(matches!(
            source().taylor_model_with(
                request(order),
                TaylorRemainder::MeanValue,
                &mut graph(),
                &mut scalar()
            ),
            Err(TaylorError::RemainderOrder { order: o }) if o == order
        ));
    }
}

/// Build the two-output fixture with the chosen remainder and a fresh pair of budgets.
fn model(
    request: TaylorRequest,
    form: TaylorRemainder,
) -> hypersolve::expression_program::TaylorModel {
    source()
        .taylor_model_with(request, form, &mut graph(), &mut scalar())
        .unwrap()
}

#[test]
/// On the narrow box the retained terms and remainder come from the mean-value computation alone.
fn adaptive_keeps_the_mean_value_form_on_narrow_domains() {
    // x in 1/4 +- 2^-12, y in 1/2 +- 2^-12: the remainder is second order in
    // the width, far below the first-order polynomial range.
    let narrow = TaylorRequest {
        center: vec![d(1, 1, -2), d(1, 1, -1)],
        domain: vec![d(1023, 1025, -12), d(2047, 2049, -12)],
        order: 1,
        precision: -64,
    };
    let adaptive = model(narrow.clone(), TaylorRemainder::Adaptive);
    assert!(!adaptive.remainder_terms().is_empty());
    assert!(
        adaptive
            .remainder_terms()
            .iter()
            .all(|term| term.kind() == TaylorRemainder::MeanValue)
    );
    let mean = model(narrow.clone(), TaylorRemainder::MeanValue);
    assert_eq!(adaptive.remainder(), mean.remainder());
    // For x² − y the exact remainder is (x − c_x)². The mean-value
    // calculation multiplies two intervals of half-width 2h and h.
    let lagrange = model(narrow, TaylorRemainder::Lagrange);
    assert_eq!(lagrange.remainder()[1], d(0, 1, -24));
    assert_eq!(adaptive.remainder()[1], d(-1, 1, -23));
}

#[test]
/// On the wide first-order box each output keeps the intersection of its two remainder bounds.
fn adaptive_intersects_both_forms_on_wide_domains_and_is_never_wider_than_lagrange() {
    let adaptive = model(request(1), TaylorRemainder::Adaptive);
    let lagrange = model(request(1), TaylorRemainder::Lagrange);
    let kinds = |m: &hypersolve::expression_program::TaylorModel, k| {
        m.remainder_terms().iter().filter(|t| t.kind() == k).count()
    };
    assert!(kinds(&adaptive, TaylorRemainder::MeanValue) > 0);
    assert_eq!(
        kinds(&adaptive, TaylorRemainder::Lagrange),
        lagrange.remainder_terms().len()
    );
    assert!(
        lagrange
            .remainder_terms()
            .iter()
            .all(|term| term.kind() == TaylorRemainder::Lagrange)
    );
    let mean = model(request(1), TaylorRemainder::MeanValue);
    assert_eq!(adaptive.remainder().len(), 2);
    for (i, (a, l)) in adaptive
        .remainder()
        .iter()
        .zip(lagrange.remainder())
        .enumerate()
    {
        assert_eq!(
            a,
            &mean.remainder()[i].intersection(l, &mut scalar()).unwrap()
        );
        assert!(
            a.subset_of(l, &mut scalar()).unwrap(),
            "{a:?} not within {l:?}"
        );
    }
    // Order two has no mean-value form, so adaptive is exactly Lagrange.
    let second = model(request(2), TaylorRemainder::Adaptive);
    assert_eq!(
        second.remainder(),
        model(request(2), TaylorRemainder::Lagrange).remainder()
    );
}

/// For x² about one on `[0, 2]`, the Jacobian deviation spans `[−2, 2]` and the normalized second derivative is one.
#[test]
fn coefficient_bound_has_the_meaning_of_its_remainder_kind() {
    let id = SymbolId(1);
    let x = Expr::anonymous_symbol(id);
    let square = ExpressionProgram::compile(&[x.clone() * x], &[id], &mut graph()).unwrap();
    let request = TaylorRequest {
        center: vec![d(1, 1, 0)],
        domain: vec![d(0, 2, 0)],
        order: 1,
        precision: -64,
    };
    for (kind, degree, expected) in [
        (TaylorRemainder::MeanValue, 1, d(-2, 2, 0)),
        (TaylorRemainder::Lagrange, 2, d(1, 1, 0)),
    ] {
        let model = square
            .taylor_model_with(request.clone(), kind, &mut graph(), &mut scalar())
            .unwrap();
        let [term] = model.remainder_terms() else {
            panic!("expected one remainder term")
        };
        assert_eq!(term.kind(), kind);
        let spec = &model.coefficient_requests()[term.request_index()];
        assert_eq!(spec.output, 0);
        assert_eq!(spec.powers, [(id, degree)]);
        assert_eq!(term.coefficient_bound(), &expected);
    }
}

/// A returned model carries the construction inputs needed to reproduce its remainder bounds.
#[test]
fn replay_uses_the_original_remainder_selection() {
    let mut empty = request(1);
    empty.domain[0] = DyadicInterval::empty();
    for input in [request(1), empty] {
        for form in [
            TaylorRemainder::Lagrange,
            TaylorRemainder::MeanValue,
            TaylorRemainder::Adaptive,
        ] {
            let original = model(input.clone(), form);
            assert_eq!(original.remainder_form(), form);
            let rebuilt = original
                .source()
                .taylor_model_with(
                    original.request().clone(),
                    original.remainder_form(),
                    &mut graph(),
                    &mut scalar(),
                )
                .unwrap();
            assert_eq!(rebuilt.remainder(), original.remainder());
            assert_eq!(rebuilt.image(), original.image());
            assert_eq!(rebuilt.remainder_form(), form);
        }
    }
}

/// At the inclusive one-sixteenth threshold, x² uses only the mean-value remainder.
#[test]
fn square_distinguishes_adaptive_width_from_lagrange_at_the_threshold() {
    let id = SymbolId(1);
    let x = Expr::anonymous_symbol(id);
    let square = ExpressionProgram::compile(&[x.clone() * x], &[id], &mut graph()).unwrap();
    for k in [6, 4, 3] {
        let unit = 1_i64 << k;
        let request = TaylorRequest {
            center: vec![d(1, 1, 0)],
            domain: vec![d(unit - 1, unit + 1, -k)],
            order: 1,
            precision: -64,
        };
        let build = |form| {
            square
                .taylor_model_with(request.clone(), form, &mut graph(), &mut scalar())
                .unwrap()
        };
        let adaptive = build(TaylorRemainder::Adaptive);
        let lagrange = build(TaylorRemainder::Lagrange);
        // For x = 1 + u, the true remainder is u². The mean-value
        // form multiplies the derivative deviation 2u by an independent u.
        let squared = d(0, 1, -2 * k);
        let mean = d(-2, 2, -2 * k);
        assert_eq!(lagrange.remainder(), std::slice::from_ref(&squared));
        assert_eq!(
            build(TaylorRemainder::MeanValue).remainder(),
            std::slice::from_ref(&mean)
        );
        let uses_lagrange = adaptive
            .remainder_terms()
            .iter()
            .any(|term| term.kind() == TaylorRemainder::Lagrange);
        assert_eq!(uses_lagrange, k < 4);
        assert_eq!(adaptive.remainder(), &[if k < 4 { squared } else { mean }]);
    }
}
