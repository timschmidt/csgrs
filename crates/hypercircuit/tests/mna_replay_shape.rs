//! A circuit needs one balance equation per unknown, including after editing public matrix data.

use hypercircuit::{AcMnaSystem, CircuitError, LinearMnaSystem, MnaUnknown, NetId, Phasor, Real};

/// Supply missing and extra equations, short and long rows, and mismatched right-hand sides.
/// Zero coefficients make every truncated dot product zero, exposing false replay acceptance.
fn malformed_shapes() -> impl Iterator<Item = (Vec<Vec<Real>>, Vec<Real>)> {
    [
        (vec![], vec![]),
        (vec![vec![Real::zero()]; 2], vec![Real::zero(); 2]),
        (vec![vec![]], vec![Real::zero()]),
        (vec![vec![Real::zero(); 2]], vec![Real::zero()]),
        (vec![vec![Real::zero()]], vec![]),
        (vec![vec![Real::zero()]], vec![Real::zero(); 2]),
    ]
    .into_iter()
}

/// The real circuit replay and solve must agree on the required square shape.
#[test]
fn real_replay_rejects_incomplete_or_extra_equations() {
    let mut system = LinearMnaSystem::from_stamps(vec![NetId::new("v").unwrap()], &[]).unwrap();
    for (matrix, rhs) in malformed_shapes() {
        system.matrix = matrix;
        system.rhs = rhs;
        assert_eq!(
            system.replay_candidate(&[Real::one()]),
            Err(CircuitError::CandidateLengthMismatch)
        );
        assert_eq!(
            system.solve_exact(),
            Err(CircuitError::CandidateLengthMismatch)
        );
    }
    system.matrix = vec![vec![Real::one()]];
    system.rhs = vec![Real::one()];
    assert!(system.replay_candidate(&[Real::one()]).unwrap().accepted);
    assert_eq!(system.solve_exact().unwrap().candidate, [Real::one()]);
}

/// A missing equation or column cannot certify a phasor with a nonzero imaginary component.
#[test]
fn complex_replay_checks_every_row_and_column_before_classification() {
    let candidate = Phasor::new(Real::one(), Real::from(-2));
    let mut system = AcMnaSystem {
        angular_frequency: Real::one(),
        unknowns: vec![MnaUnknown::NetVoltage(NetId::new("v").unwrap())],
        matrix: vec![],
        rhs: vec![],
        stamps: vec![],
    };
    for (matrix, rhs) in malformed_shapes() {
        system.matrix = matrix
            .into_iter()
            .map(|row| row.into_iter().map(Phasor::real).collect())
            .collect();
        system.rhs = rhs.into_iter().map(Phasor::real).collect();
        assert_eq!(
            system.replay_candidate(std::slice::from_ref(&candidate)),
            Err(CircuitError::CandidateLengthMismatch)
        );
        assert_eq!(
            system.solve_exact(),
            Err(CircuitError::CandidateLengthMismatch)
        );
    }
    system.matrix = vec![vec![Phasor::real(Real::one())]];
    system.rhs = vec![candidate.clone()];
    assert!(
        system
            .replay_candidate(std::slice::from_ref(&candidate))
            .unwrap()
            .accepted
    );
    assert_eq!(system.solve_exact().unwrap().candidate, [candidate]);
}

/// The empty circuit does have the empty solution in both scalar families.
#[test]
fn zero_unknowns_and_zero_equations_replay_the_empty_solution() {
    let real = LinearMnaSystem::from_stamps(vec![], &[]).unwrap();
    let complex = AcMnaSystem {
        angular_frequency: Real::one(),
        unknowns: vec![],
        matrix: vec![],
        rhs: vec![],
        stamps: vec![],
    };
    assert!(real.replay_candidate(&[]).unwrap().accepted);
    assert!(complex.replay_candidate(&[]).unwrap().accepted);
    assert!(real.solve_exact().unwrap().candidate.is_empty());
    assert!(complex.solve_exact().unwrap().candidate.is_empty());
}

/// A denied solver budget blocks both real MNA entry points and preserves the
/// original receipt. The same empty circuit remains solvable in a fresh scope.
#[test]
fn real_mna_preserves_work_denial_and_retry() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let system = LinearMnaSystem::from_stamps(vec![], &[]).unwrap();
    let denied = with_budget(WorkBudget::ZERO, || {
        let receipt = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
        for err in [
            system.replay_candidate(&[]).unwrap_err(),
            system.solve_exact().unwrap_err(),
        ] {
            assert_eq!(err, CircuitError::WorkDenied(receipt));
            assert!(
                std::error::Error::source(&err)
                    .unwrap()
                    .downcast_ref::<hypersolve::work_budget::BudgetExceeded>()
                    == Some(&receipt)
            );
        }
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    with_budget(WorkBudget::ZERO, || {
        assert!(system.solve_exact().unwrap().replay.accepted)
    })
    .result
    .unwrap();
}
