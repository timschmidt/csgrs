//! Distinguish rewrite ambiguity, undecided offsets and contradictions in exact equality classes.

use hyperreal::Real;
use hypersolve::{
    EqualitySubstitution, EvaluationContext, SymbolId, apply_equality_substitution_classes,
    equality_substitution_classes, validate_equality_substitutions,
};

/// Retain the originating row and orient the edge as left = right + offset.
fn edge(row: usize, left: u32, right: u32, offset: Real) -> EqualitySubstitution {
    EqualitySubstitution {
        constraint_index: row,
        left: SymbolId(left),
        right: SymbolId(right),
        offset,
    }
}

/// Alternative right-hand symbols can define a consistent class. A diamond also has a
/// non-tree equation whose offset must agree with the path through the other branch.
#[test]
fn all_edges_constrain_offsets_independently_of_rewrite_orientation() {
    for perturbation in [0, 1, -1] {
        let equations = [
            edge(10, 0, 1, 2.into()),
            edge(20, 0, 2, 5.into()),
            edge(30, 1, 3, 7.into()),
            edge(40, 2, 3, (4 + perturbation).into()),
        ];
        for orientation in 0..16 {
            for reversed in [false, true] {
                let mut edges = equations.clone();
                for (i, edge) in edges.iter_mut().enumerate() {
                    if orientation & (1 << i) != 0 {
                        std::mem::swap(&mut edge.left, &mut edge.right);
                        edge.offset = -edge.offset.clone();
                    }
                }
                if reversed {
                    edges.reverse();
                }
                let validation = validate_equality_substitutions(&edges);
                assert!(!validation.is_acyclic_rewrite_graph());
                assert_eq!(validation.has_inconsistency(), perturbation != 0);
                let result = equality_substitution_classes(&edges);
                if perturbation == 0 {
                    let classes = result.unwrap();
                    assert_eq!(classes.len(), 1);
                    let mut ctx = EvaluationContext::default();
                    ctx.bind(SymbolId(3), 1.into());
                    let applied = apply_equality_substitution_classes(&mut ctx, &classes);
                    assert!(applied.all_consistent());
                    assert_eq!(applied.applied_bindings, 4);
                    for (index, value) in [10, 8, 5, 1].into_iter().enumerate() {
                        assert_eq!(ctx.bindings()[&SymbolId(index as u32)], Real::from(value));
                    }
                } else {
                    assert_eq!(result.unwrap_err(), validation);
                    if orientation == 0 {
                        assert!(validation.problems.iter().any(|issue| matches!(issue,
                            hypersolve::EqualitySubstitutionProblem::ConflictingOffset {
                                constraint_index, required, implied
                            } if [10, 20, 30, 40].contains(constraint_index)
                                && [Real::one(), -Real::one()].contains(&(required - implied))
                        )));
                    }
                }
            }
        }
    }
}

/// Scalar equality for different retained expressions must use a mathematical decision.
#[test]
fn class_application_preserves_an_equivalent_bound_value() {
    let angle = Real::e();
    let sine = angle.clone().sin();
    let cosine = angle.cos();
    let one = &sine * &sine + &cosine * &cosine;
    let classes = equality_substitution_classes(&[edge(1, 0, 1, 0.into())]).unwrap();
    let mut ctx = EvaluationContext::default();
    ctx.bind(SymbolId(0), Real::one());
    ctx.bind(SymbolId(1), one.clone());
    let applied = apply_equality_substitution_classes(&mut ctx, &classes);
    assert!(applied.all_consistent());
    assert_eq!(applied.applied_bindings, 2);
    assert_eq!(ctx.bindings()[&SymbolId(1)], one);
}

/// Exact sine addition supplies the mathematical zero. If strict scalar replay cannot
/// prove it, a self edge, cycle or pair of bindings must never become a proved conflict.
#[test]
fn unresolved_identity_cannot_certify_a_contradiction() {
    let e = Real::e();
    let one = Real::one();
    let zero =
        (e.clone() + one.clone()).sin() - e.clone().sin() * one.clone().cos() - e.cos() * one.sin();
    for edges in [
        vec![edge(1, 0, 0, zero.clone())],
        vec![edge(1, 0, 1, zero.clone()), edge(2, 1, 0, 0.into())],
        vec![edge(1, 0, 1, zero.clone()), edge(2, 0, 1, 0.into())],
    ] {
        let validation = validate_equality_substitutions(&edges);
        assert!(!validation.has_inconsistency());
        assert!(validation.has_undecided_offsets());
        assert_eq!(
            equality_substitution_classes(&edges).unwrap_err(),
            validation
        );
    }
    let classes = equality_substitution_classes(&[edge(1, 0, 1, 0.into())]).unwrap();
    let mut ctx = EvaluationContext::default();
    ctx.bind(SymbolId(0), Real::zero());
    ctx.bind(SymbolId(1), zero.clone());
    let before = ctx.generation();
    let report = apply_equality_substitution_classes(&mut ctx, &classes);
    assert_eq!(report.inconsistent_classes, 0);
    assert_eq!(report.undecided_classes, 1);
    assert_eq!(report.applied_bindings, 0);
    assert!(!report.all_consistent());
    assert_eq!(ctx.generation(), before);
    assert_eq!(ctx.bindings()[&SymbolId(1)], zero);
}

/// Under x = y, x - y + c has exactly the sign of c for every choice of x.
/// Check each source comparison separately so opposite counting errors cannot cancel.
#[test]
fn eliminated_constants_obey_the_source_relation() {
    use hypersolve::{
        Constraint, ConstraintKind, Expr, Problem, certify_candidate,
        eliminate_affine_rows_with_substitution_classes,
    };

    let classes = equality_substitution_classes(&[edge(1, 0, 1, 0.into())]).unwrap();
    for (kind, accepted) in [
        (ConstraintKind::Equality, [false, true, false]),
        (ConstraintKind::Soft, [false, true, false]),
        (ConstraintKind::LessOrEqual, [true, true, false]),
        (ConstraintKind::GreaterOrEqual, [false, true, true]),
        (ConstraintKind::GreaterThan, [false, false, true]),
    ] {
        for (c, satisfies) in [-1, 0, 1].into_iter().zip(accepted) {
            let mut problem = Problem::default();
            problem.add_variable("x", Real::zero());
            problem.add_variable("y", Real::zero());
            let residual =
                Expr::symbol(SymbolId(0), "x") - Expr::symbol(SymbolId(1), "y") + Expr::int(c);
            let mut constraint = Constraint::equality("comparison", residual);
            constraint.kind = kind;
            problem.add_constraint(constraint);
            let mut literal = Problem::default();
            let mut row = Constraint::equality("constant comparison", Expr::int(c));
            row.kind = kind;
            literal.add_constraint(row);
            let block = hypersolve::SolverBlock::new(&literal.analyze());
            assert_eq!(block.facts().constant_row_count, 1);
            assert_eq!(
                block.facts().has_exact_constant_contradiction(),
                !satisfies,
                "literal {c} with {kind:?}"
            );
            use hypersolve::SolverBlockRowKind;
            let expected = match (satisfies, c) {
                (false, _) => SolverBlockRowKind::ConstantCertifiedContradiction,
                (true, 0) => SolverBlockRowKind::ConstantCertifiedZero,
                (true, _) => SolverBlockRowKind::ConstantSatisfiedInequality,
            };
            assert_eq!(block.rows()[0].kind, expected);
            assert!(expected.is_direct());
            assert!(!expected.needs_nonlinear_proposal());
            let analysis = problem.analyze();
            let report = eliminate_affine_rows_with_substitution_classes(&analysis, &classes);
            let mut ctx = EvaluationContext::default();
            ctx.bind(SymbolId(0), 7.into());
            ctx.bind(SymbolId(1), 7.into());
            assert_eq!(
                certify_candidate(&analysis, &ctx).certified_satisfied_rows,
                usize::from(satisfies)
            );
            assert_eq!(
                report.reduced_satisfied_constant_rows,
                usize::from(satisfies)
            );
            assert_eq!(report.reduced_zero_rows, usize::from(c == 0));
            assert_eq!(
                report.reduced_contradiction_rows,
                usize::from(!satisfies),
                "{kind:?}, c = {c}"
            );
        }
    }
}
