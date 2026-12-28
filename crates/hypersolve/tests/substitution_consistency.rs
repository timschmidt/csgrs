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
                    assert_eq!(classes.components().len(), 1);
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

/// The shared y connects both equations even when the only anchor x appears
/// in the last edge. Both consumers must use x - z = 3 in either order.
#[test]
fn substitution_joint_validation_connects_both_consumers() {
    use hypersolve::{Constraint, Expr, Problem, eliminate_affine_rows_with_substitution_classes};

    let mut problem = Problem::default();
    for name in ["x", "y", "z"] {
        problem.add_variable(name, Real::zero());
    }
    let x = Expr::anonymous_symbol(SymbolId(0));
    let z = Expr::anonymous_symbol(SymbolId(2));
    problem.add_constraint(Constraint::equality("xz", x - z - Expr::int(3)));
    let analysis = problem.analyze();
    let mut equations = [edge(0, 0, 1, 1.into()), edge(1, 1, 2, 2.into())];
    for _ in 0..2 {
        let classes = equality_substitution_classes(&equations).unwrap();
        let [class] = classes.components() else {
            panic!("the shared symbol must join both edges");
        };
        assert_eq!(class.representative, SymbolId(0));
        assert_eq!(class.members.len(), 3);
        let mut ctx = EvaluationContext::default();
        ctx.bind(SymbolId(0), 10.into());
        let report = apply_equality_substitution_classes(&mut ctx, &classes);
        assert!(report.all_consistent());
        assert_eq!(report.skipped_classes, 0);
        assert_eq!(report.applied_bindings, 3);
        for (index, expected) in [10, 9, 7].into_iter().enumerate() {
            assert_eq!(
                ctx.bindings()[&SymbolId(index as u32)],
                Real::from(expected)
            );
        }
        let reduced = eliminate_affine_rows_with_substitution_classes(&analysis, &classes);
        assert_eq!(reduced.reduced_variable_rows, 0);
        assert_eq!(reduced.reduced_zero_rows, 1);
        assert_eq!(reduced.reduced_satisfied_constant_rows, 1);
        assert_eq!(reduced.reduced_contradiction_rows, 0);
        assert!(reduced.rows[0].coefficients.is_empty());
        assert_eq!(reduced.rows[0].constant, Real::zero());
        equations.reverse();
    }
}

/// Concatenating the source edges must expose both conflicting offsets.
/// The separate ordered assignment pass deliberately lets the last write win.
#[test]
fn substitution_conflict_prevents_publication_in_either_order() {
    use hypersolve::apply_ordered_substitutions;

    let mut equations = [edge(0, 0, 1, 1.into()), edge(1, 0, 1, 2.into())];
    for last in [2, 1] {
        let conflict = equality_substitution_classes(&equations).unwrap_err();
        assert!(conflict.has_inconsistency());
        assert!(!conflict.has_undecided_offsets());
        let mut ctx = EvaluationContext::default();
        assert_eq!(apply_ordered_substitutions(&mut ctx, &equations), 0);
        ctx.bind(SymbolId(1), Real::zero());
        assert_eq!(apply_ordered_substitutions(&mut ctx, &equations), 2);
        assert_eq!(ctx.bindings()[&SymbolId(0)], Real::from(last));
        equations.reverse();
    }
}

#[cfg(feature = "dispatch-trace")]
#[path = "support/replay_binary.rs"]
mod replay_binary;
#[cfg(feature = "dispatch-trace")]
#[path = "support/replay_record.rs"]
mod replay_record;

/// Joint validation, binding replay and elimination of x = y + 1 retain
/// the scalar dispatch costs of the original single-component path.
#[cfg(feature = "dispatch-trace")]
#[test]
fn substitution_component_dispatch_counts() {
    use hyperreal::dispatch_trace::{self, RationalTraceStats};
    use hypersolve::{Constraint, Expr, Problem, eliminate_affine_rows_with_substitution_classes};

    // Small integers retain arithmetic history across tests. Use a cold
    // process so the two first observations are independent of test order.
    let child_flag = "HYPERSOLVE_SUBSTITUTION_TRACE_CHILD";
    let receipt = "checked cold substitution dispatch";
    if std::env::var_os(child_flag).is_none() {
        let case = "substitution_component_dispatch_counts";
        let child = std::process::Command::new(replay_binary::path().unwrap())
            .args(["--exact", case, "--nocapture"])
            .env(child_flag, "1")
            .output()
            .unwrap();
        let stdout = String::from_utf8(child.stdout).unwrap();
        assert!(
            child.status.success(),
            "{stdout}\n{}",
            String::from_utf8_lossy(&child.stderr)
        );
        assert_eq!(
            replay_record::unique(&stdout, case, receipt),
            Some(receipt),
            "{stdout}"
        );
        return;
    }
    let check = |temporaries, paths: &[(&str, &str, &str, u64)]| {
        let trace = dispatch_trace::take_trace();
        assert_eq!(trace.dispatch.len(), paths.len(), "{trace:?}");
        for &(layer, operation, path, count) in paths {
            assert_eq!(trace.path_count(layer, operation, path), count, "{trace:?}");
        }
        assert_eq!(
            trace.rational,
            RationalTraceStats {
                temporary_rationals: temporaries,
                ..Default::default()
            }
        );
    };
    let equations = [edge(0, 0, 1, 1.into())];
    let mut problem = Problem::default();
    problem.add_variable("x", Real::zero());
    problem.add_variable("y", Real::zero());
    let x = Expr::anonymous_symbol(SymbolId(0));
    let y = Expr::anonymous_symbol(SymbolId(1));
    problem.add_constraint(Constraint::equality("xy", x - y - Expr::int(1)));
    let analysis = problem.analyze();
    let mut ctx = EvaluationContext::default();
    ctx.bind(SymbolId(0), Real::from(2));

    dispatch_trace::reset();
    let classes =
        dispatch_trace::with_recording(|| equality_substitution_classes(&equations).unwrap());
    check(
        2,
        &[
            ("real", "add", "same-symbolic-basis", 1),
            ("real", "constructor", "rational", 1),
            ("real", "constructor", "zero", 1),
        ],
    );
    dispatch_trace::reset();
    let applied =
        dispatch_trace::with_recording(|| apply_equality_substitution_classes(&mut ctx, &classes));
    assert_eq!(applied.applied_bindings, 2);
    check(
        1,
        &[
            ("rational", "add", "word-sized", 1),
            ("rational", "arithmetic-reuse", "first-observation", 2),
            ("rational", "word-result", "unit", 1),
            ("real", "add", "same-symbolic-basis", 1),
            ("real", "constructor", "rational", 2),
            ("real", "sub", "same-symbolic-basis", 1),
        ],
    );
    dispatch_trace::reset();
    let reduced = dispatch_trace::with_recording(|| {
        eliminate_affine_rows_with_substitution_classes(&analysis, &classes)
    });
    assert_eq!(reduced.reduced_zero_rows, 1);
    check(
        9,
        &[
            ("real", "add", "exact-rational-assign", 2),
            ("real", "add", "same-symbolic-basis", 2),
            ("real", "constructor", "rational", 3),
            ("real", "constructor", "zero", 5),
            ("real", "mul", "exact-rational", 2),
            ("real", "structural_facts", "exact-rational", 4),
        ],
    );
    println!("{receipt}");
}
