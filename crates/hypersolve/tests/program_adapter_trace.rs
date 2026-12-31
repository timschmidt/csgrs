//! Compare strict chart proofs, graph transformations and proposal work on a shared field.
//! Run alone so that other tests cannot populate shared rational caches.
#![cfg(all(
    feature = "dispatch-trace",
    feature = "serde",
    feature = "coordinate-transition",
    feature = "qr-coordinates",
    feature = "float-proposal-program"
))]

use hyperlimit::{PredicatePolicy, classify_real_sign};
use hyperreal::{Real, dispatch_trace};
use hypersolve::{
    Expr, SymbolId,
    expression_program::{
        AffineParameterization, CoordinateChange, ExpressionBudget, ExpressionProgram,
        QrCoordinateRequest,
    },
};
use std::fmt::Write;

/// At (2,3) the shear and translation give (6,2). Applying the inverse
/// shear to the field (8,4) yields (4,4). The second field substitutes
/// 1+2x for x and scales by two, giving (26,10) on that pair.
/// The separate QR frame has columns (3,4)/5 and (-4,3)/5.
fn snapshot() -> (String, String) {
    let mut summary = String::new();
    let mut details = String::new();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut budget = ExpressionBudget::new(10000, 100000);
        let variables = [SymbolId(8), SymbolId(3)];
        let x = Expr::symbol(variables[0], "x");
        let y = Expr::anonymous_symbol(variables[1]);
        let field =
            ExpressionProgram::compile(&[x.clone() + y.clone(), x - y], &variables, &mut budget)
                .unwrap();
        dispatch_trace::reset();
        let (affine, chart, frame, transition, composition, exact, estimates, rotated, signs) =
            dispatch_trace::with_recording(|| {
                let affine = field
                    .reparameterize(
                        AffineParameterization {
                            variable: variables[0],
                            offset: 1.into(),
                            scale: 2.into(),
                        },
                        &mut budget,
                    )
                    .unwrap();
                let chart = field
                    .change_coordinates(
                        CoordinateChange {
                            variables: variables.to_vec(),
                            to_source: vec![vec![1.into(), 1.into()], vec![0.into(), 1.into()]],
                            from_source: vec![
                                vec![1.into(), (-1).into()],
                                vec![0.into(), 1.into()],
                            ],
                            origin: vec![1.into(), (-1).into()],
                        },
                        &mut budget,
                    )
                    .unwrap();
                let frame = field
                    .qr_coordinates(
                        QrCoordinateRequest {
                            variables: variables.to_vec(),
                            basis: vec![vec![3.into(), (-4).into()], vec![4.into(), 3.into()]],
                            origin: vec![0.into(), 0.into()],
                        },
                        &mut budget,
                    )
                    .unwrap();
                let transition = chart
                    .transition_to(frame.coordinates(), &mut budget)
                    .unwrap();
                let composition = affine
                    .program()
                    .compose(chart.program(), &[1, 0], &mut budget)
                    .unwrap();
                let inputs = [Real::from(2), Real::from(3)];
                let exact = composition
                    .program()
                    .eval_real(&inputs, &mut budget)
                    .unwrap();
                let estimates = composition
                    .program()
                    .float_proposal(&mut budget)
                    .unwrap()
                    .estimate(&[2., 3.], &mut budget)
                    .unwrap();
                let rotated = transition
                    .program()
                    .eval_real(&inputs, &mut budget)
                    .unwrap();
                let signs: Vec<_> = exact
                    .iter()
                    .chain(&rotated)
                    .map(|v| classify_real_sign(v, policy))
                    .collect();
                (
                    affine,
                    chart,
                    frame,
                    transition,
                    composition,
                    exact,
                    estimates,
                    rotated,
                    signs,
                )
            });
        let trace = dispatch_trace::take_trace();
        assert_eq!(exact, [4, 4, 26, 10].map(Real::from));
        assert_eq!(estimates, [4., 4., 26., 10.]);
        assert_eq!(
            rotated,
            [26, -18].map(|n| (Real::from(n) / Real::from(5)).unwrap())
        );
        let data = serde_json::to_string(&(
            field.definition(),
            affine.parameterization(),
            affine.program().definition(),
            chart.change(),
            chart.program().definition(),
            frame.request(),
            frame.upper(),
            frame.coordinates().program().definition(),
            transition.program().definition(),
            composition.bindings(),
            composition.program().definition(),
            exact,
            estimates,
            rotated,
        ))
        .unwrap();
        let receipts = (
            chart.inverse_evidence(),
            frame.norm_evidence(),
            frame.coordinates().inverse_evidence(),
            frame.reconstruction_evidence(),
            signs,
        );
        let row = format!("{data};receipts={receipts:?}");
        let hash = row.bytes().fold(0xcbf29ce484222325u64, |h, b| {
            (h ^ u64::from(b)).wrapping_mul(0x100000001b3)
        });
        writeln!(
            summary,
            "policy={policy:?};work={};bytes={};fnv1a={hash:016x};trace={trace:?}",
            100000 - budget.remaining_work(),
            row.len()
        )
        .unwrap();
        writeln!(details, "policy={policy:?};{row}").unwrap();
    }
    (summary, details)
}

/// Every dispatch count, proof receipt and serialized graph contributes to the comparison.
#[test]
fn chart_composition_preserves_work_values_and_dispatch() {
    assert_eq!(snapshot().0, include_str!("support/adapter_trace.txt"));
}
