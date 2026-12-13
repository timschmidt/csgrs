//! Integer oracles for nonlinear field transport and constant-velocity evolution in a translated shear.
use hyperdynamics::field::{
    EnclosedVectorField, EnclosureBudget, EnclosurePolicy, ExpressionField, FieldDefinition,
    coordinates::{
        CoordinateEvolutionStatus, CoordinateField, CoordinateFieldDefinition, CoordinateStatus,
    },
    evolution::{EvolutionOptions, EvolutionRequest},
    picard::PicardProposal,
};
use hyperinterval::DyadicInterval;
use hyperlattice_interval::BoxN;
use hyperreal::Real;
use hypersolve::{
    Expr, SymbolId,
    expression_program::{
        CoordinateChange, CoordinateError, ExpressionBudget, ExpressionError, ExpressionProgram,
    },
};

/// Start a fresh allowance for each independent field construction or enclosure check.
fn enclosure_budget() -> EnclosureBudget {
    EnclosureBudget::new(EnclosurePolicy::default())
}
/// Use the same expression entry and work limits for compilation, replay and measurement.
fn expression_budget() -> ExpressionBudget {
    ExpressionBudget::new(1_000_000, 100_000_000)
}
/// Build a closed exact interval from ordered integer endpoints.
fn interval(lower: i64, upper: i64) -> DyadicInterval {
    DyadicInterval::new(lower.into(), upper.into(), 0).unwrap()
}
/// First state coordinate in both the original field and the transformed field.
const X: SymbolId = SymbolId(0);
/// Second state coordinate, deliberately bound first in the expression program.
const Y: SymbolId = SymbolId(1);
/// Time binding, held fixed by the spatial chart.
const T: SymbolId = SymbolId(2);
/// Compile the given two-component velocity in Y, time, X binding order and declare X, Y state order.
fn definition(outputs: &[Expr]) -> FieldDefinition {
    FieldDefinition {
        source: ExpressionProgram::compile(outputs, &[Y, T, X], &mut expression_budget())
            .unwrap()
            .definition()
            .clone(),
        time: T,
        state: vec![X, Y],
    }
}
/// Decode shear, translation, chart point, time and source velocity from eight bytes.
pub(crate) fn check(data: [u8; 8]) {
    let [k, c, e, a, b, t, p, q] = data.map(|byte| i64::from(byte % 17) - 8);
    let x = c + a + k * b;
    let y = e + b;
    let change = CoordinateChange {
        variables: vec![X, Y],
        to_source: vec![vec![1.into(), k.into()], vec![0.into(), 1.into()]],
        from_source: vec![vec![1.into(), (-k).into()], vec![0.into(), 1.into()]],
        origin: vec![c.into(), e.into()],
    };
    let sx = Expr::anonymous_symbol(X);
    let sy = Expr::anonymous_symbol(Y);
    let original = definition(&[
        sx.clone().powi(2) + sy.clone() + Expr::anonymous_symbol(T),
        sy.powi(2) - sx,
    ]);
    let source =
        ExpressionProgram::from_definition(original.source.clone(), &mut expression_budget())
            .unwrap();
    let chart = source
        .change_coordinates(change.clone(), &mut expression_budget())
        .unwrap();
    let source_dy = y * y - x;
    let velocity = [x * x + y + t - k * source_dy, source_dy];
    assert_eq!(
        chart
            .program()
            .eval_real(&[b.into(), t.into(), a.into()], &mut expression_budget())
            .unwrap(),
        velocity.map(Real::from)
    );
    let jac = chart
        .program()
        .jacobian(&[X, Y], &mut expression_budget())
        .unwrap();
    let expected = [
        velocity[0],
        velocity[1],
        2 * x + k,
        -1,
        2 * k * x + 1 - 2 * k * y + k * k,
        2 * y - k,
    ]
    .map(Real::from);
    assert_eq!(
        jac.program()
            .eval_real(&[b.into(), t.into(), a.into()], &mut expression_budget())
            .unwrap(),
        expected
    );
    let mut invalid = change.clone();
    invalid.from_source[0][0] = 2.into();
    assert!(matches!(
        source.change_coordinates(invalid, &mut expression_budget()),
        Err(CoordinateError::NotInverse {
            row: 0,
            column: 0,
            ..
        })
    ));
    let mut measured = expression_budget();
    source
        .change_coordinates(change.clone(), &mut measured)
        .unwrap();
    let work = expression_budget().remaining_work() - measured.remaining_work();
    let mut short = ExpressionBudget::new(1_000_000, work - 1);
    assert!(matches!(
        source.change_coordinates(change.clone(), &mut short),
        Err(CoordinateError::Expression(ExpressionError::WorkExhausted))
    ));
    let mut exact = ExpressionBudget::new(1_000_000, work);
    source
        .change_coordinates(change.clone(), &mut exact)
        .unwrap();
    assert_eq!(exact.remaining_work(), 0);
    let field = ExpressionField::<2>::from_definition(original, &mut enclosure_budget())
        .unwrap()
        .in_coordinates(change.clone(), &mut enclosure_budget())
        .unwrap();
    let value = field
        .transformed_field()
        .image(
            &interval(t, t),
            &BoxN::new([interval(a, a), interval(b, b)]).unwrap(),
            &mut enclosure_budget(),
        )
        .unwrap();
    assert_eq!(value.lanes(), Some(&velocity.map(|v| interval(v, v))));
    let replay = CoordinateFieldDefinition {
        source: definition(&[Expr::int(p), Expr::int(q)]),
        change,
    };
    let encoded = serde_json::to_vec(&replay).unwrap();
    let field = CoordinateField::<2>::from_definition(
        serde_json::from_slice(&encoded).unwrap(),
        &mut enclosure_budget(),
    )
    .unwrap();
    // In chart coordinates A^-1 maps the constant source velocity (p, q) to (p-kq, q).
    let da = p - k * q;
    let proof = field.certify_step(
        PicardProposal {
            start: interval(0, 0),
            end: interval(1, 1),
            initial: BoxN::new([interval(a, a), interval(b, b)]).unwrap(),
            candidate: BoxN::new([
                interval(a.min(a + da), a.max(a + da)),
                interval(b.min(b + q), b.max(b + q)),
            ])
            .unwrap(),
        },
        &mut enclosure_budget(),
    );
    assert!(matches!(proof.status(), CoordinateStatus::Certified));
    assert_eq!(
        proof.source_end_enclosure().unwrap().lanes(),
        Some(&[interval(x + p, x + p), interval(y + q, y + q)])
    );
    let steps = 1 + i64::from(data[0] % 4);
    let evolution = field.integrate(
        EvolutionRequest {
            start: interval(0, 0),
            end: interval(steps, steps),
            initial: BoxN::new([interval(a, a), interval(b, b)]).unwrap(),
        },
        EvolutionOptions {
            maximum_step: Some(interval(1, 1)),
            ..EvolutionOptions::default()
        },
        &mut enclosure_budget(),
    );
    assert!(matches!(
        evolution.status(),
        CoordinateEvolutionStatus::Completed
    ));
    assert_eq!(evolution.segments().len(), steps as usize);
    for (index, segment) in evolution.segments().enumerate() {
        let t = i64::try_from(index + 1).unwrap();
        assert_eq!(
            segment.source_end_enclosure().lanes(),
            Some(&[
                interval(x + t * p, x + t * p),
                interval(y + t * q, y + t * q)
            ])
        );
        assert_eq!(
            segment.native().end_enclosure().unwrap().lanes(),
            Some(&[
                interval(a + t * da, a + t * da),
                interval(b + t * q, b + t * q)
            ])
        );
    }
}
