//! Construct the same analysis, dense solve and sparse replay inputs
//! for the timing and allocation measurements. Setup runs outside both.

use hyperreal::Real;
use hypersolve::{Constraint, Expr, Problem, SparseResidualTerm, SymbolId};

#[path = "../../tests/support/real_cases.rs"]
mod real_cases;

/// Check the expected class and public kind before measuring a coefficient.
/// Labels identify exact recipes, not all possible expressions of a kind.
pub(super) fn coefficients() -> impl Iterator<Item = (&'static str, Real)> {
    let cases = real_cases::representation_cases();
    assert_eq!(
        cases.len(),
        22,
        "update the Real representation measurements"
    );
    cases.into_iter().map(|case| {
        assert!(case.matches_certificate(), "representation recipe drifted");
        assert_eq!(case.value.detailed_facts().symbolic.kind, case.public_kind);
        (case.certificate, case.value)
    })
}

/// Bind x to the coefficient and constrain x − value, its square and its sine to zero.
pub(super) fn representation_problem(value: &Real) -> Problem {
    let mut problem = Problem::default();
    let variable = problem.add_variable("x", value.clone());
    let symbol = SymbolId(variable.0);
    let delta = || Expr::symbol(symbol, "x") - Expr::real(value.clone());
    problem.add_constraint(Constraint::equality("affine", delta()));
    problem.add_constraint(Constraint::equality("quadratic", delta() * delta()));
    problem.add_constraint(Constraint::equality("non-polynomial", delta().sin()));
    problem
}

/// Two representations of diag(value, 1) with the same exact right-hand side.
pub(super) struct DiagonalSystem {
    /// Both complete rows for dense elimination.
    pub matrix: Vec<Vec<Real>>,
    /// Exactly the two nonzero entries for strict sparse replay.
    pub terms: [SparseResidualTerm; 2],
    /// Reuse the coefficient in the product so strict replay retains its source.
    pub rhs: Vec<Real>,
    /// The planted solution (2, 3), independent of the coefficient.
    pub candidate: [Real; 2],
}

impl DiagonalSystem {
    /// Use a nonzero fixture value so the planted solution is unique.
    pub(super) fn new(value: &Real) -> Self {
        let matrix = vec![
            vec![value.clone(), Real::zero()],
            vec![Real::zero(), Real::one()],
        ];
        let rhs = vec![value * Real::from(2), Real::from(3)];
        let terms = [
            SparseResidualTerm {
                row: 0,
                column: 0,
                coefficient: value.clone(),
            },
            SparseResidualTerm {
                row: 1,
                column: 1,
                coefficient: Real::one(),
            },
        ];
        Self {
            matrix,
            terms,
            rhs,
            candidate: [Real::from(2), Real::from(3)],
        }
    }
}
