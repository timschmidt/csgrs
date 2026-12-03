//! Polynomial maps over a Taylor enclosure of a vector field with reordered program bindings.

#![cfg(feature = "taylor-polynomial")]
use hyperdynamics::field::{
    EnclosedVectorField, EnclosureBudget, EnclosurePolicy, ExpressionField, FieldDefinition,
    taylor::FieldTaylorRequest,
};
use hyperinterval::{DyadicBudget, DyadicInterval};
use hyperlattice_interval::BoxN;
use hypersolve::{
    Expr, SymbolId,
    expression_program::{ExpressionBudget, ExpressionProgram, TaylorPolynomialModel},
};
use std::sync::Arc;

/// Construct the closed dyadic interval whose integer endpoints are scaled by two to the given exponent.
fn dyadic(l: i64, u: i64, e: i32) -> DyadicInterval {
    DyadicInterval::new(l.into(), u.into(), e).unwrap()
}

/// Start a fresh field enclosure budget with the default policy.
fn budget() -> EnclosureBudget {
    EnclosureBudget::new(EnclosurePolicy::default())
}

/// Multiply the dependent outputs x and 1−x on the unit interval. Check field identity,
/// source slot order, the exact maximum at x = 1/2 and the range of the generated square.
#[test]
fn field_output_products_retain_correlation_and_original_time_state_binding() {
    let (t, x, y) = (SymbolId(10), SymbolId(20), SymbolId(30));
    let variable = Expr::anonymous_symbol(x);
    let source = ExpressionProgram::compile(
        &[variable.clone(), Expr::int(1) - variable],
        &[y, t, x],
        &mut ExpressionBudget::new(100_000, 10_000_000),
    )
    .unwrap();
    let field = ExpressionField::<2>::from_definition(
        FieldDefinition {
            source: source.definition().clone(),
            time: t,
            state: vec![x, y],
        },
        &mut budget(),
    )
    .unwrap();
    let model = field
        .taylor_model(
            FieldTaylorRequest {
                time: dyadic(0, 1, 0),
                state: BoxN::new([dyadic(0, 1, 0), dyadic(-2, 2, 0)]).unwrap(),
                order: 2,
            },
            &mut budget(),
        )
        .unwrap();
    let native = Arc::new(model.model().unwrap().clone());
    let (u, v) = (
        Expr::anonymous_symbol(SymbolId(1)),
        Expr::anonymous_symbol(SymbolId(2)),
    );
    let mut graph = ExpressionBudget::new(100_000, 10_000_000);
    let mut arithmetic = DyadicBudget::new(16384, 1_000_000_000);
    let map =
        ExpressionProgram::compile(&[u * v], &[SymbolId(1), SymbolId(2)], &mut graph).unwrap();
    let product = TaylorPolynomialModel::new(native, map, &mut graph, &mut arithmetic).unwrap();
    assert_eq!(model.identity(), field.identity());
    assert_eq!(
        product.source().source().definition(),
        field.identity().source()
    );
    assert_eq!(
        product.source().request().domain,
        vec![dyadic(-2, 2, 0), dyadic(0, 1, 0), dyadic(0, 1, 0)]
    );
    assert_eq!(product.range(), &[dyadic(0, 1, -2)]);
    let independent = model.image().lanes().unwrap()[0]
        .mul(&model.image().lanes().unwrap()[1], &mut arithmetic)
        .unwrap();
    assert_eq!(independent, dyadic(0, 1, 0));
    let point = product
        .enclose_on(
            &[dyadic(0, 0, 0), dyadic(1, 1, -1), dyadic(1, 1, -1)],
            &mut graph,
            &mut arithmetic,
        )
        .unwrap();
    assert_eq!(point.bounds(), &[dyadic(1, 1, -2)]);
    let u = Expr::anonymous_symbol(SymbolId(1));
    let square = ExpressionProgram::compile(&[u.clone() * u], &[SymbolId(1)], &mut graph).unwrap();
    let squared = product
        .transform(square, &mut graph, &mut arithmetic)
        .unwrap();
    assert_eq!(squared.range(), &[dyadic(0, 1, -4)]);
}
