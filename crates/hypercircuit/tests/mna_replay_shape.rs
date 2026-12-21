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

/// With an identity matrix both residuals vanish for [1, 2], even
/// when a public edit has bound the two columns to one unknown.
/// A voltage and a branch current may legitimately share a label.
#[test]
fn edited_columns_require_distinct_mna_identities_before_solve_and_replay() {
    use hypercircuit::BranchId;

    let net = MnaUnknown::NetVoltage(NetId::new("node").unwrap());
    let branch = MnaUnknown::BranchCurrent(BranchId::new("node").unwrap());
    let valid = vec![net.clone(), branch.clone()];
    let mut real = LinearMnaSystem {
        unknowns: valid.clone(),
        matrix: vec![
            vec![Real::one(), Real::zero()],
            vec![Real::zero(), Real::one()],
        ],
        rhs: vec![Real::one(), Real::from(2)],
    };
    let mut ac = AcMnaSystem {
        angular_frequency: Real::one(),
        unknowns: valid.clone(),
        matrix: real
            .matrix
            .iter()
            .map(|row| row.iter().cloned().map(Phasor::real).collect())
            .collect(),
        rhs: vec![
            Phasor::real(Real::one()),
            Phasor::new(Real::from(2), Real::from(-1)),
        ],
        stamps: vec![],
    };
    #[cfg(feature = "dispatch-trace")]
    {
        // The identity check must leave scalar work unchanged on valid systems.
        use hyperreal::dispatch_trace::{recording_scope, reset, snapshot_trace};
        let counts = |run: &dyn Fn() -> bool| {
            reset();
            let _recording = recording_scope();
            assert!(run());
            let summary = snapshot_trace().correlation_summary();
            assert_eq!(summary.approximation_events, 0);
            assert_eq!(summary.unknown_fact_events, 0);
            (summary.dispatch_events, summary.sign_or_zero_query_events)
        };
        assert_eq!(
            counts(&|| real.replay_candidate(&real.rhs).unwrap().accepted),
            (25, 11)
        );
        assert_eq!(
            counts(&|| real.solve_exact().unwrap().replay.accepted),
            (38, 17)
        );
        assert_eq!(
            counts(&|| ac.replay_candidate(&ac.rhs).unwrap().accepted),
            (83, 21)
        );
        assert_eq!(
            counts(&|| ac.solve_exact().unwrap().replay.accepted),
            (200, 44)
        );
    }
    for duplicate in [net, branch] {
        real.unknowns.fill(duplicate.clone());
        ac.unknowns.fill(duplicate);
        assert_eq!(
            real.replay_candidate(&real.rhs),
            Err(CircuitError::DuplicateUnknown)
        );
        assert_eq!(real.solve_exact(), Err(CircuitError::DuplicateUnknown));
        assert_eq!(
            ac.replay_candidate(&ac.rhs),
            Err(CircuitError::DuplicateUnknown)
        );
        assert_eq!(ac.solve_exact(), Err(CircuitError::DuplicateUnknown));
        real.unknowns.clone_from(&valid);
        ac.unknowns.clone_from(&valid);
        assert!(real.replay_candidate(&real.rhs).unwrap().accepted);
        assert!(ac.replay_candidate(&ac.rhs).unwrap().accepted);
        assert_eq!(real.solve_exact().unwrap().candidate, real.rhs);
        assert_eq!(ac.solve_exact().unwrap().candidate, ac.rhs);
    }
}

/// Shape errors and a prior denial take precedence. In a fresh scope
/// nonadjacent aliases fail even for equal values and a singular matrix.
#[test]
fn column_identity_is_checked_after_shape_and_denial_but_before_pivots() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

    let net = |name| MnaUnknown::NetVoltage(NetId::new(name).unwrap());
    let mut real = LinearMnaSystem {
        unknowns: vec![net("z"), net("a"), net("z")],
        matrix: vec![vec![Real::zero(); 3]; 3],
        rhs: vec![Real::zero(); 3],
    };
    let mut ac = AcMnaSystem {
        angular_frequency: Real::one(),
        unknowns: real.unknowns.clone(),
        matrix: vec![vec![Phasor::zero(); 3]; 3],
        rhs: vec![Phasor::zero(); 3],
        stamps: vec![],
    };
    assert_eq!(
        real.replay_candidate(&[]),
        Err(CircuitError::CandidateLengthMismatch)
    );
    assert_eq!(
        ac.replay_candidate(&[]),
        Err(CircuitError::CandidateLengthMismatch)
    );
    real.matrix[2].pop();
    ac.matrix[2].pop();
    let errors = |real: &LinearMnaSystem, ac: &AcMnaSystem| {
        [
            real.replay_candidate(&real.rhs).unwrap_err(),
            real.solve_exact().unwrap_err(),
            ac.replay_candidate(&ac.rhs).unwrap_err(),
            ac.solve_exact().unwrap_err(),
        ]
    };
    assert_eq!(
        errors(&real, &ac),
        std::array::from_fn(|_| CircuitError::CandidateLengthMismatch)
    );
    real.matrix[2].push(Real::zero());
    ac.matrix[2].push(Phasor::zero());
    let denied = with_budget(WorkBudget::ZERO, || {
        let receipt = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
        assert_eq!(
            errors(&real, &ac),
            std::array::from_fn(|_| CircuitError::WorkDenied(receipt))
        );
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    assert_eq!(
        errors(&real, &ac),
        std::array::from_fn(|_| CircuitError::DuplicateUnknown)
    );
    real.unknowns[2] = net("m");
    ac.unknowns[2] = net("m");
    assert!(real.replay_candidate(&real.rhs).unwrap().accepted);
    assert!(ac.replay_candidate(&ac.rhs).unwrap().accepted);
}
