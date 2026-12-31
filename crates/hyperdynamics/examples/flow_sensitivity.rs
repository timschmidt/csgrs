//! Certified sensitivity of a pendulum to its release angle and speed.
//!
//! θ'' = -sin θ, written as θ' = ω, ω' = -sin θ, released near θ = 1/2 rad at
//! rest. The evolution encloses every trajectory from the initial box; the
//! sensitivity encloses the derivative of the final state with respect to the
//! initial state along all of them. The flow is Hamiltonian, so Liouville's
//! theorem says the derivative preserves phase-space area: its determinant is
//! exactly 1. The example checks that the certified determinant contains 1.
use std::sync::Arc;

use hyperdynamics::field::{
    EnclosureBudget, EnclosurePolicy, ExpressionField, FieldDefinition,
    evolution::{EvolutionOptions, EvolutionRequest},
    sensitivity::SensitivityOptions,
};
use hyperinterval::{DyadicBudget, DyadicInterval};
use hyperlattice_interval::BoxN;
use hypersolve::{
    Expr, SymbolId,
    expression_program::{ExpressionBudget, ExpressionProgram},
};

/// Print both integer mantissas and their common power of two. Every digit
/// belongs to the certified enclosure, including when the endpoints differ
/// beyond binary64 precision. The empty set has no endpoints.
fn show(x: &DyadicInterval) -> String {
    match x.bounds() {
        Some((lo, hi, 0)) => format!("[{lo}, {hi}]"),
        Some((lo, hi, exponent)) => format!("[{lo}, {hi}] × 2^{exponent}"),
        None => "∅".into(),
    }
}

/// Integrate the release box for one second and derive the endpoint Jacobian
/// from its certified Picard segments. Print the state, derivative and
/// determinant enclosures. Propagate construction, completion or budget
/// failures, and assert that the exact determinant interval contains one.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let [time, theta, omega] = [SymbolId(0), SymbolId(1), SymbolId(2)];
    let source = ExpressionProgram::compile(
        &[
            Expr::anonymous_symbol(omega),
            -Expr::anonymous_symbol(theta).sin(),
        ],
        &[theta, omega, time],
        &mut ExpressionBudget::new(10_000, 1_000_000),
    )?;
    let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
    let field = ExpressionField::<2>::from_definition(
        FieldDefinition {
            source: source.definition().clone(),
            time,
            state: vec![theta, omega],
        },
        &mut budget,
    )?;
    // Release angle 1/2 ± 2^-12 rad, speed 0 ± 2^-12 rad/s, for one second in
    // steps capped at 2^-8 s. Reaching the horizon in the default allowance
    // of 256 segments requires every step to succeed at that duration.
    let request = EvolutionRequest {
        start: DyadicInterval::point(0.into(), 0)?,
        end: DyadicInterval::point(1.into(), 0)?,
        initial: BoxN::new([
            DyadicInterval::new(2047.into(), 2049.into(), -12)?,
            DyadicInterval::new((-1).into(), 1.into(), -12)?,
        ])?,
    };
    let options = EvolutionOptions {
        maximum_step: Some(DyadicInterval::point(1.into(), -8)?),
        ..Default::default()
    };
    let evolution = Arc::new(field.integrate(request, options, &mut budget));
    let end = evolution
        .end_enclosure()
        .ok_or("the evolution did not complete")?;
    let sensitivity = evolution.sensitivity(SensitivityOptions::default(), &mut budget)?;
    let s = sensitivity
        .end_matrix()
        .and_then(|m| m.rows())
        .ok_or("no whole-horizon derivative")?;

    let lanes = end.lanes().expect("nonempty endpoint");
    println!("certified segments: {}", sensitivity.steps().len());
    println!("θ(1) in {}", show(&lanes[0]));
    println!("ω(1) in {}", show(&lanes[1]));
    println!("∂θ(1)/∂θ0 in {}", show(&s[0][0]));
    println!("∂θ(1)/∂ω0 in {}", show(&s[0][1]));
    println!("∂ω(1)/∂θ0 in {}", show(&s[1][0]));
    println!("∂ω(1)/∂ω0 in {}", show(&s[1][1]));

    let mut scalar = DyadicBudget::new(16_384, 1_000_000_000);
    let determinant = s[0][0]
        .mul(&s[1][1], &mut scalar)?
        .sub(&s[0][1].mul(&s[1][0], &mut scalar)?, &mut scalar)?;
    println!("det ∂x(1)/∂x0 in {}", show(&determinant));
    let one = DyadicInterval::point(1.into(), 0)?;
    assert!(
        one.subset_of(&determinant, &mut scalar)?,
        "Liouville's theorem: the certified determinant must contain 1"
    );
    println!("contains 1, as phase-space area conservation requires");
    Ok(())
}

/// Exercise the example's printed enclosure at magnitudes lost by decimal and binary rounding.
#[cfg(test)]
mod tests {
    use super::*;

    /// Both sub-decimal endpoints and adjacent large mantissas must remain distinguishable.
    #[test]
    fn display_preserves_the_exact_endpoints() {
        let tiny = DyadicInterval::new((-1).into(), 1.into(), -48).unwrap();
        assert_eq!(show(&tiny), "[-1, 1] × 2^-48");
        let large =
            DyadicInterval::new((1_i64 << 53).into(), ((1_i64 << 53) + 1).into(), 0).unwrap();
        assert_eq!(show(&large), "[9007199254740992, 9007199254740993]");
        assert_eq!(show(&DyadicInterval::empty()), "∅");
    }
}
