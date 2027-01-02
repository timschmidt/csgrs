//! Candidate domains and branch selection for ordinary and oriented line-pair angles.

use hypersolve::{
    SketchConstraintHandle, SketchSolveProblem, certify_candidate, context_from_problem,
};

/// Build two independent ordered pairs with a shared origin. Spatial lines retain a
/// nonzero height so a zero XY direction can still be a regular 3D segment.
fn angles(
    directions: [(i32, i32); 4],
    oriented: bool,
    projected: bool,
) -> (SketchSolveProblem, SketchConstraintHandle) {
    let mut s = SketchSolveProblem::new();
    let names = ["a", "b", "c", "d"];
    let entries: [_; 4] = std::array::from_fn(|i| (names[i], directions[i]));
    let h = if projected {
        assert!(oriented);
        let origin = s.add_point3d("origin", 0.into(), 0.into(), 0.into());
        let normal = s.add_normal3d("q", 1.into(), 0.into(), 0.into(), 0.into());
        let plane = s.add_workplane("XY", origin, normal);
        let [a, b, c, d] = entries.map(|(n, (x, y))| {
            let p = s.add_point3d(n, x.into(), y.into(), 1.into());
            s.add_line_segment3(format!("line {n}"), origin, p)
        });
        s.add_projected_equal_oriented_angle_lines3("angle", plane, a, b, c, d)
    } else {
        let origin = s.add_point2d("origin", 0.into(), 0.into());
        let [a, b, c, d] = entries.map(|(n, (x, y))| {
            let p = s.add_point2d(n, x.into(), y.into());
            s.add_line_segment2(format!("line {n}"), origin, p)
        });
        if oriented {
            s.add_equal_oriented_angle_lines2("angle", a, b, c, d)
        } else {
            s.add_equal_angle_lines2("angle", a, b, c, d)
        }
    };
    (s, h)
}

/// Squared cosines coincide at 45° and 135°, and at 0° and 180°. Ordinary
/// angle equality admits reflection and right angles and rejects both supplements.
#[test]
fn ordinary_angle_certifies_equality_on_the_full_principal_interval() {
    for (b, d, expected) in [
        ((1, 1), (-1, 1), false),
        ((1, 0), (-1, 0), false),
        ((1, 1), (2, -2), true),
        ((-1, 1), (-2, -2), true),
        ((0, 1), (0, -2), true),
        ((-1, 0), (-2, 0), true),
    ] {
        let (s, _) = angles([(1, 0), b, (3, 0), d], false, false);
        let report = hypersolve::certify_sketch_construction(&s);
        assert_eq!(report.is_certified(), expected, "{b:?}, {d:?}");
        assert_eq!(
            report.residual_replay().certified_violation_rows,
            usize::from(!expected)
        );
    }
}

/// Rebind one regular direction to zero at a time and retry the original
/// candidate. The squared-cosine or collinearity equation alone
/// would accept every collapsed operand.
#[test]
fn each_measured_direction_must_survive_candidate_rebinding() {
    for (oriented, projected) in [(false, false), (true, false), (true, true)] {
        let (s, h) = angles([(1, 0), (0, 1), (1, 0), (0, 1)], oriented, projected);
        let lowering = s.lower_to_problem();
        let ctx = context_from_problem(&lowering.problem);
        let analysis = lowering.problem.analyze();
        for (index, name) in ["a.x", "b.y", "c.x", "d.y"].into_iter().enumerate() {
            let p = lowering
                .problem
                .variables
                .iter()
                .find(|v| v.name == name)
                .unwrap();
            let mut candidate = ctx.clone();
            candidate.bind(p.symbol, 0.into());
            let replay = certify_candidate(&analysis, &candidate);
            let row = if oriented {
                1 + usize::from(projected)
            } else {
                2 + index
            };
            assert_eq!(
                replay.certified_violation_rows, 1,
                "{name}, oriented={oriented}, projected={projected}"
            );
            assert!(replay.rows[row].status.is_certified_violation());
            assert_eq!(replay.certified_satisfied_rows + 1, replay.rows.len());
            assert_eq!(lowering.rows[row].constraint, h);
            assert!(certify_candidate(&analysis, &ctx).all_satisfied());
        }
    }
}

/// A projected line normal to XY has no measured direction, even at construction.
#[test]
fn unit_frame_does_not_certify_an_angle_with_a_normal_operand() {
    let (s, _) = angles([(1, 0), (0, 1), (0, 0), (0, 1)], true, true);
    let report = hypersolve::certify_sketch_construction(&s);
    assert!(!report.is_certified());
    assert!(
        report.residual_replay().rows[2]
            .status
            .is_certified_violation()
    );
}

/// Each exact form follows the lowering order and carries the same source and strategy.
/// The ordinary angle's inverse-cosine form remains at index one for proposal consumers.
#[test]
fn retained_forms_expose_the_angle_domain_proofs() {
    use hypersolve::{
        ConstraintKind, SketchResidualFormKind as Form, SketchResidualFormRole as Role,
    };
    for (oriented, projected) in [(false, false), (true, false), (true, true)] {
        let (s, h) = angles([(1, 0), (0, 1), (1, 0), (0, 1)], oriented, projected);
        let lowering = s.lower_to_problem();
        let forms = s.residual_forms_for_constraint(h).forms;
        let proposals: Vec<_> = forms
            .iter()
            .filter(|f| f.role == Role::ProposalOnly)
            .collect();
        assert_eq!(proposals.len(), usize::from(!oriented));
        if !oriented {
            assert_eq!(forms[1].kind, Form::TrueAngleProposal);
            assert_eq!(forms[1].role, Role::ProposalOnly);
            assert_eq!(forms[1].strategy, None);
        }
        let proofs: Vec<_> = forms
            .iter()
            .filter(|f| f.role == Role::ExactProof)
            .collect();
        assert_eq!(proofs.len(), lowering.rows.len());
        for (proof, source) in proofs.into_iter().zip(lowering.rows) {
            let row = &lowering.problem.constraints[source.residual_index.unwrap()];
            assert_eq!(source.constraint, h);
            assert_eq!(proof.residual, row.residual);
            assert_eq!(proof.strategy, source.strategy);
            match proof.kind {
                Form::NonnegativeAngleDotProduct => {
                    assert_eq!(row.kind, ConstraintKind::GreaterOrEqual)
                }
                Form::PositiveDirectionLengthSquared
                | Form::ProjectedOrientedAngleSameBranchPredicate
                | Form::OrientedAngleSameBranchPredicate => {
                    assert_eq!(row.kind, ConstraintKind::GreaterThan)
                }
                _ => assert_eq!(row.kind, ConstraintKind::Equality),
            }
        }
    }
}

/// Check the angle-vector branch at the horizontal and vertical axes, in XY and
/// after projection. In particular a half-turn has a defined angle even with zero sine.
#[test]
fn oriented_angles_retain_turn_direction_and_accept_half_turns() {
    for projected in [false, true] {
        for (b, d, violations) in [
            ((0, 1), (0, -3), 1),
            ((-1, 0), (-3, 0), 0),
            ((1, 0), (-3, 0), 1),
            ((-1, -1), (-2, -2), 0),
            ((-1, -1), (-2, 2), 2),
        ] {
            let (s, _) = angles([(1, 0), b, (2, 0), d], true, projected);
            let report = hypersolve::certify_sketch_construction(&s);
            assert_eq!(report.is_certified(), violations == 0, "{b:?}, {d:?}");
            assert_eq!(
                report.residual_replay().certified_violation_rows,
                violations
            );
        }
    }
}

/// The principal-angle proposal has a division domain. Rebinding a direction
/// to zero leaves its polynomial proof rows evaluable and violates its guard.
#[test]
fn principal_angle_proposal_replays_its_original_denominator() {
    use hyperreal::{Problem, Real};
    use hypersolve::{ExprEvalError, SketchResidualFormKind, SketchResidualFormRole};

    let (sketch, handle) = angles([(1, 0), (0, 2), (3, 0), (4, 0)], false, false);
    let forms = sketch.residual_forms_for_constraint(handle).forms;
    let proposal = forms
        .iter()
        .find(|f| f.kind == SketchResidualFormKind::TrueAngleProposal)
        .unwrap();
    let lowering = sketch.lower_to_problem();
    let mut candidate = context_from_problem(&lowering.problem);
    let difference = proposal.residual.eval_real(candidate.bindings()).unwrap();
    assert_eq!(difference, (Real::pi() / Real::from(2)).unwrap());
    let symbol = lowering
        .problem
        .variables
        .iter()
        .find(|v| v.name == "b.y")
        .unwrap()
        .symbol;
    candidate.bind(symbol, Real::zero());
    assert!(matches!(
        proposal.residual.eval_real(candidate.bindings()),
        Err(ExprEvalError::Hyperreal(Problem::DivideByZero))
    ));
    let proofs = forms
        .iter()
        .filter(|f| f.role == SketchResidualFormRole::ExactProof)
        .map(|f| f.residual.eval_real(candidate.bindings()).unwrap())
        .collect::<Vec<_>>();
    assert_eq!(proofs, [0, 0, 1, 0, 9, 16].map(Real::from));
}

/// The unit quaternion ±(½,½,½,½) sends U to world Y and V to world Z.
/// Normal displacements disappear and the ordered right turns have signed product ±210.
#[test]
fn projected_turn_uses_the_rotated_frame_at_the_candidate() {
    use hyperreal::Real;
    for sign in [-1, 1] {
        let mut sketch = SketchSolveProblem::new();
        let origin = sketch.add_point3d("frame origin", 11.into(), 13.into(), 17.into());
        let half = (Real::from(sign) / Real::from(2)).unwrap();
        let q = sketch.add_normal3d("q", half.clone(), half.clone(), half.clone(), half);
        let plane = sketch.add_workplane("YZ", origin, q);
        let start = sketch.add_point3d("line origin", 0.into(), 0.into(), 0.into());
        let [a, b, c, d] = [
            ("a", 1, 2, 0),
            ("b", 2, 0, 3),
            ("c", 3, 0, 5),
            ("d", 4, -7, 0),
        ]
        .map(|(name, x, y, z)| {
            let end = sketch.add_point3d(name, x.into(), y.into(), z.into());
            sketch.add_line_segment3(format!("line {name}"), start, end)
        });
        let h = sketch.add_projected_equal_oriented_angle_lines3("turn", plane, a, b, c, d);
        let forms = sketch.residual_forms_for_constraint(h).forms;
        let lowering = sketch.lower_to_problem();
        let analysis = lowering.problem.analyze();
        let mut candidate = context_from_problem(&lowering.problem);
        let y = lowering
            .problem
            .variables
            .iter()
            .find(|v| v.name == "d.y")
            .unwrap()
            .symbol;
        for (ordinate, product) in [(-7, 210), (7, -210), (0, 0), (-7, 210)] {
            candidate.bind(y, Real::from(ordinate));
            let values = forms
                .iter()
                .map(|f| f.residual.eval_real(candidate.bindings()).unwrap())
                .collect::<Vec<_>>();
            assert_eq!(values, [0, 0, product].map(Real::from));
            assert_eq!(
                certify_candidate(&analysis, &candidate).all_satisfied(),
                product > 0
            );
        }
    }
}

/// The ordered angle vectors are (−2, −11) and (−7, −11). Their
/// determinant changes sign when the pairs exchange places. The product
/// selecting the branch and the lengths guarding each direction stay positive.
#[test]
fn oblique_angle_residuals_preserve_operand_order_and_scale() {
    use hypersolve::{ConstraintKind, SketchResidualFormRole};
    let [a, b, c, d] = [(1, 2), (4, -3), (-2, 1), (5, 3)];
    for (directions, sign, lengths) in [
        ([a, b, c, d], 1, [5, 25, 5, 34]),
        ([c, d, a, b], -1, [5, 34, 5, 25]),
    ] {
        for (oriented, projected) in [(false, false), (true, false), (true, true)] {
            let (sketch, h) = angles(directions, oriented, projected);
            let lowering = sketch.lower_to_problem();
            let context = context_from_problem(&lowering.problem);
            let replay = certify_candidate(&lowering.problem.analyze(), &context);
            let forms = sketch.residual_forms_for_constraint(h).forms;
            let proofs: Vec<_> = forms
                .iter()
                .filter(|f| f.role == SketchResidualFormRole::ExactProof)
                .collect();
            let mut expected = if oriented {
                vec![-55 * sign, 135]
            } else {
                // 4 × 170 − 49 × 125 is the cleared difference of squared cosines.
                vec![-5445 * sign, 14]
            };
            if projected {
                expected.insert(0, 0);
            }
            if !oriented {
                expected.extend(lengths);
            }
            assert_eq!(proofs.len(), expected.len());
            assert_eq!(replay.rows.len(), expected.len());
            for (i, value) in expected.into_iter().enumerate() {
                let row = &replay.rows[i];
                let equality = i <= usize::from(projected);
                assert_eq!(
                    proofs[i].residual.eval_real(context.bindings()).unwrap(),
                    hyperreal::Real::from(value)
                );
                assert_eq!(row.kind == ConstraintKind::Equality, equality);
                assert_eq!(
                    row.signed_residual,
                    Some(if equality { value } else { -value }.into())
                );
                assert_eq!(
                    row.status.is_certified_violation(),
                    i == usize::from(projected)
                );
            }
            assert_eq!(replay.certified_satisfied_rows + 1, replay.rows.len());
        }
    }
}
