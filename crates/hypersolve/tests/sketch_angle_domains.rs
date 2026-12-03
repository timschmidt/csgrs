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
            report.residual_replay.certified_violation_rows,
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
        report.residual_replay.rows[2]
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
            assert_eq!(report.residual_replay.certified_violation_rows, violations);
        }
    }
}
