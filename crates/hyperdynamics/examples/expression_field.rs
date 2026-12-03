//! An owned time-dependent field, verified steps and bounded horizon integration.
use hyperdynamics::field::{
    EnclosedVectorField, EnclosureBudget, EnclosurePolicy, ExpressionField, FieldDefinition,
    clock::ClockStatus,
    evolution::{EvolutionOptions, EvolutionRequest, EvolutionStatus},
    picard::{PicardProposal, PicardStatus},
};
use hyperinterval::DyadicInterval;
use hyperlattice_interval::BoxN;
use hyperreal::Rational;
use hypersolve::{
    Expr, SymbolId,
    expression_program::{ExpressionBudget, ExpressionProgram},
};
/// Make an exact closed interval with integer endpoints.
fn d(a: i64, b: i64) -> DyadicInterval {
    DyadicInterval::new(a.into(), b.into(), 0).unwrap()
}
/// Evaluate the forced oscillator and its Jacobian, compose two certified steps and integrate dyadic and rational horizons.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let [time, x, v] = [SymbolId(0), SymbolId(1), SymbolId(2)];
    let source = ExpressionProgram::compile(
        &[
            Expr::anonymous_symbol(v),
            -Expr::anonymous_symbol(x) + Expr::anonymous_symbol(time),
        ],
        &[v, time, x],
        &mut ExpressionBudget::new(100, 1000),
    )?;
    let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
    let field = ExpressionField::<2>::from_definition(
        FieldDefinition {
            source: source.definition().clone(),
            time,
            state: vec![x, v],
        },
        &mut budget,
    )?;
    let state = BoxN::new([d(1, 2), d(-1, 1)])?;
    let image = field.image(&d(0, 1), &state, &mut budget)?;
    let jacobian = field.jacobian(&d(0, 1), &state, &mut budget)?;
    assert_eq!(image.lanes(), Some(&[d(-1, 1), d(-2, 0)]));
    assert_eq!(
        jacobian.rows(),
        Some(&[[d(0, 0), d(1, 1)], [d(-1, -1), d(0, 0)]])
    );
    assert_eq!(
        jacobian
            .mul_vector(
                &state,
                &mut hyperinterval::DyadicBudget::new(16384, 1_000_000_000)
            )?
            .lanes(),
        Some(&[d(-1, 1), d(-2, -1)])
    );
    println!("field: ([-1,1], [-2,0]); state Jacobian: [[0,1], [-1,0]]");
    let quarter = DyadicInterval::point(1.into(), -2)?;
    let first = field.certify_step(
        PicardProposal {
            start: d(0, 0),
            end: quarter.clone(),
            initial: BoxN::new([d(1, 1), d(0, 0)])?,
            candidate: BoxN::new([d(0, 2), d(-1, 1)])?,
        },
        &mut budget,
    );
    assert!(matches!(first.status(), PicardStatus::Certified));
    assert_eq!(
        first.end_enclosure().unwrap().lanes(),
        Some(&[
            DyadicInterval::new(3.into(), 5.into(), -2)?,
            DyadicInterval::new((-8).into(), 1.into(), -4)?,
        ])
    );
    let second = field.certify_step(
        PicardProposal {
            start: quarter,
            end: DyadicInterval::point(1.into(), -1)?,
            initial: first.end_enclosure().unwrap().clone(),
            candidate: BoxN::new([d(0, 2), d(-1, 1)])?,
        },
        &mut budget,
    );
    assert!(matches!(second.status(), PicardStatus::Certified));
    println!(
        "two certified steps reach exact time 1/2 with endpoint {:?}",
        second.end_enclosure()
    );
    let horizon = field.integrate(
        EvolutionRequest {
            start: d(0, 0),
            end: DyadicInterval::point(5.into(), -3)?,
            initial: BoxN::new([d(1, 1), d(0, 0)])?,
        },
        EvolutionOptions {
            maximum_step: Some(DyadicInterval::point(1.into(), -2)?),
            ..Default::default()
        },
        &mut budget,
    );
    assert!(matches!(horizon.status(), EvolutionStatus::Completed));
    assert_eq!(
        horizon.reached_time(),
        &DyadicInterval::point(5.into(), -3)?
    );
    println!(
        "{} certified segments reach exact time 5/8; {} attempts retained; endpoint {:?}",
        horizon.segments().len(),
        horizon.attempts().len(),
        horizon.end_enclosure()
    );
    let physical = field.on_time_span(
        Rational::fraction(1, 3)?,
        Rational::fraction(2, 3)?,
        &mut budget,
    )?;
    let rational_horizon = physical.integrate(
        BoxN::new([d(1, 1), d(0, 0)])?,
        EvolutionOptions {
            // One quarter of the normalized clock is 1/12 physical time here.
            maximum_step: Some(DyadicInterval::point(1.into(), -2)?),
            ..Default::default()
        },
        &mut budget,
    );
    assert!(matches!(rational_horizon.status(), ClockStatus::Completed));
    assert_eq!(rational_horizon.reached_time(), &Rational::fraction(2, 3)?);
    println!(
        "{} certified physical segments reach exact rational time 2/3; endpoint {:?}",
        rational_horizon.segments().len(),
        rational_horizon.end_enclosure()
    );
    Ok(())
}
