//! Candidate replay of signed radii, closed arc sectors and their workplane projections.

use hypersolve::{
    SketchArcPointSweep::{self, *},
    SketchConstraintHandle, SketchSolveProblem, certify_candidate, context_from_problem,
};

/// Build a radius-five arc starting at (5, 0). Projected queries live seven units
/// above a translated XY workplane and have the same in-plane displacement.
fn incidence(
    projected: bool,
    end: (i32, i32),
    point: (i32, i32),
    sweep: SketchArcPointSweep,
) -> (SketchSolveProblem, SketchConstraintHandle) {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", 0.into(), 0.into());
    let start = sketch.add_point2d("start", 5.into(), 0.into());
    let end = sketch.add_point2d("end", end.0.into(), end.1.into());
    let radius = sketch.add_distance("radius", 5.into());
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let handle = if projected {
        let origin = sketch.add_point3d("origin", 1.into(), 2.into(), 3.into());
        let normal = sketch.add_normal3d("normal", 1.into(), 0.into(), 0.into(), 0.into());
        let plane = sketch.add_workplane("plane", origin, normal);
        let p = sketch.add_point3d("p", (point.0 + 1).into(), (point.1 + 2).into(), 10.into());
        sketch.add_projected_point_on_arc3("on arc", plane, p, arc, sweep)
    } else {
        let p = sketch.add_point2d("p", point.0.into(), point.1.into());
        sketch.add_point_on_arc2("on arc", p, arc, sweep)
    };
    (sketch, handle)
}

/// Rebind only the source radius, then collapse the whole arc at the fixed start.
/// Each candidate must fail the strict radius guard and the original candidate must retry.
#[test]
fn selected_arc_requires_a_positive_candidate_radius() {
    for projected in [false, true] {
        for sweep in [
            CounterClockwiseMinor,
            ClockwiseMinor,
            CounterClockwiseMajorAfterStart,
            CounterClockwiseMajorBeforeEnd,
            ClockwiseMajorAfterStart,
            ClockwiseMajorBeforeEnd,
        ] {
            // With antipodal endpoints the start lies in every selected closed semicircle.
            let (sketch, h) = incidence(projected, (-5, 0), (5, 0), sweep);
            let lower = sketch.lower_to_problem();
            let analysis = lower.problem.analyze();
            let original = context_from_problem(&lower.problem);
            let forms = sketch.residual_forms_for_constraint(h).forms;
            assert!(certify_candidate(&analysis, &original).all_satisfied());
            for radius in [-5, 0] {
                let mut changed = original.clone();
                for v in &lower.problem.variables {
                    match v.name.as_str() {
                        "radius.value" => changed.bind(v.symbol, radius.into()),
                        "center.x" | "end.x" if radius == 0 => changed.bind(v.symbol, 5.into()),
                        "end.y" if radius == 0 => changed.bind(v.symbol, 0.into()),
                        _ => continue,
                    };
                }
                let result = certify_candidate(&analysis, &changed);
                assert_eq!(
                    result.certified_violation_rows, 1,
                    "{projected}, {sweep:?}, {radius}"
                );
                let i = result
                    .rows
                    .iter()
                    .position(|row| row.status.is_certified_violation())
                    .unwrap();
                assert_eq!(
                    forms[i].kind,
                    hypersolve::SketchResidualFormKind::PositiveArcRadius
                );
                assert_eq!(
                    lower.problem.constraints[i].kind,
                    hypersolve::ConstraintKind::GreaterThan
                );
                assert_eq!(result.certified_satisfied_rows + 1, result.rows.len());
            }
            assert!(certify_candidate(&analysis, &original).all_satisfied());
            assert_eq!(forms.len(), lower.rows.len());
            for (form, row) in forms.iter().zip(&lower.rows) {
                assert_eq!(row.constraint, h);
                assert_eq!(
                    form.residual,
                    lower.problem.constraints[row.residual_index.unwrap()].residual
                );
                assert_eq!(form.strategy, row.strategy);
                assert_eq!(form.role, hypersolve::SketchResidualFormRole::ExactProof);
            }
        }
    }
}

/// Coincident positive-radius endpoints select a zero minor angle. Its antipode
/// also makes every original cross product zero, but has the opposite radial direction.
#[test]
fn coincident_minor_endpoints_exclude_the_antipode() {
    for projected in [false, true] {
        for sweep in [CounterClockwiseMinor, ClockwiseMinor] {
            for (x, belongs) in [(-5, false), (5, true)] {
                let (sketch, _) = incidence(projected, (5, 0), (x, 0), sweep);
                let result = hypersolve::certify_sketch_construction(&sketch);
                assert_eq!(
                    result.status(),
                    hypersolve::SketchConstructionCertificateStatus::InvalidPreflight
                );
                assert_eq!(result.residual_replay().all_satisfied(), belongs);
                assert_eq!(
                    result.residual_replay().certified_violation_rows,
                    usize::from(!belongs)
                );
            }
        }
    }
}

/// Walk eight exact points around the circle in counterclockwise order. The masks
/// independently select the closed minor arc or the requested major-arc semicircle.
#[test]
fn each_branch_preserves_closed_boundaries_and_its_selected_sector() {
    let points = [
        (5, 0),
        (3, 4),
        (0, 5),
        (-3, 4),
        (-5, 0),
        (-3, -4),
        (0, -5),
        (3, -4),
    ];
    for projected in [false, true] {
        for (sweep, end, mask) in [
            (CounterClockwiseMinor, (0, 5), 0b0000_0111_u8),
            (ClockwiseMinor, (0, -5), 0b1100_0001),
            (CounterClockwiseMinor, (-3, 4), 0b0000_1111),
            (ClockwiseMinor, (-3, -4), 0b1110_0001),
            (CounterClockwiseMinor, (-5, 0), 0b0001_1111),
            (ClockwiseMinor, (-5, 0), 0b1111_0001),
            (CounterClockwiseMajorAfterStart, (-5, 0), 0b0001_1111),
            (CounterClockwiseMajorBeforeEnd, (-5, 0), 0b0001_1111),
            (ClockwiseMajorAfterStart, (-5, 0), 0b1111_0001),
            (ClockwiseMajorBeforeEnd, (-5, 0), 0b1111_0001),
            (CounterClockwiseMajorAfterStart, (0, -5), 0b0001_1111),
            (CounterClockwiseMajorBeforeEnd, (0, -5), 0b0111_1100),
            (ClockwiseMajorAfterStart, (0, 5), 0b1111_0001),
            (ClockwiseMajorBeforeEnd, (0, 5), 0b0111_1100),
            (CounterClockwiseMajorAfterStart, (5, 0), 0b0001_1111),
            (CounterClockwiseMajorBeforeEnd, (5, 0), 0b1111_0001),
            (ClockwiseMajorAfterStart, (5, 0), 0b1111_0001),
            (ClockwiseMajorBeforeEnd, (5, 0), 0b0001_1111),
        ] {
            for (i, point) in points.into_iter().enumerate() {
                let (sketch, _) = incidence(projected, end, point, sweep);
                let lower = sketch.lower_to_problem();
                let result = certify_candidate(
                    &lower.problem.analyze(),
                    &context_from_problem(&lower.problem),
                );
                assert_eq!(
                    result.all_satisfied(),
                    mask & (1 << i) != 0,
                    "{projected}, {sweep:?}, {point:?}"
                );
                assert_eq!(
                    result.certified_satisfied_rows + result.certified_violation_rows,
                    result.rows.len()
                );
            }
        }
    }
}

/// Place a point at the top of a radius-√2 arc through (1,1) and (−1,1).
/// A half-turn about X reverses the spatial query's Y coordinate in the workplane.
#[test]
fn algebraic_radius_certifies_in_a_rotated_plane_only_with_its_positive_sign() {
    let r = hyperreal::Real::from(2).sqrt().unwrap();
    for projected in [false, true] {
        for positive in [true, false] {
            let mut s = SketchSolveProblem::new();
            let center = s.add_point2d("center", 0.into(), 0.into());
            let start = s.add_point2d("start", 1.into(), 1.into());
            let end = s.add_point2d("end", (-1).into(), 1.into());
            let radius = s.add_distance("radius", if positive { r.clone() } else { -r.clone() });
            let arc = s.add_arc_of_circle2("arc", center, start, end, radius);
            if projected {
                let origin = s.add_point3d("origin", 0.into(), 0.into(), 0.into());
                let q = s.add_normal3d("half-turn", 0.into(), 1.into(), 0.into(), 0.into());
                let plane = s.add_workplane("plane", origin, q);
                let point = s.add_point3d("p", 0.into(), -r.clone(), 9.into());
                s.add_projected_point_on_arc3("on arc", plane, point, arc, CounterClockwiseMinor);
            } else {
                let point = s.add_point2d("p", 0.into(), r.clone());
                s.add_point_on_arc2("on arc", point, arc, CounterClockwiseMinor);
            }
            let certificate = hypersolve::certify_sketch_construction(&s);
            let replay = certificate.residual_replay();
            assert_eq!(replay.all_satisfied(), positive);
            assert_eq!(replay.certified_violation_rows, usize::from(!positive));
            assert_eq!(
                certificate.status(),
                if positive {
                    hypersolve::SketchConstructionCertificateStatus::Certified
                } else {
                    hypersolve::SketchConstructionCertificateStatus::ReplayRejected
                }
            );
        }
    }
}

/// A 270° sweep covers two closed semicircles that overlap for 90°.
/// Mirror the entire fixture to switch traversal. Both traversals must
/// produce the same signed sector values, including at the two antipodes.
#[test]
fn major_sectors_overlap_and_require_the_selected_traversal() {
    use hypersolve::SketchResidualFormKind::{
        ArcIncidencePointBranchPredicate, ProjectedArcIncidencePointBranchPredicate,
    };
    for projected in [false, true] {
        for (sign, after, before) in [
            (
                1,
                CounterClockwiseMajorAfterStart,
                CounterClockwiseMajorBeforeEnd,
            ),
            (-1, ClockwiseMajorAfterStart, ClockwiseMajorBeforeEnd),
        ] {
            // Endpoint, query, signed sweep, after-start and before-end determinants.
            for (end_y, (x, y), sweep, after_value, before_value) in [
                (-5, (3, 4), 25, 20, -15),
                (-5, (0, 5), 25, 25, 0),
                (-5, (-3, 4), 25, 20, 15),
                (-5, (-5, 0), 25, 0, 25),
                (-5, (-3, -4), 25, -20, 15),
                (-5, (3, -4), 25, -20, -15),
                // The point passes both sector tests but the endpoints select a minor sweep.
                (5, (3, 4), -25, 20, 15),
            ] {
                for (selector, sector) in [(after, after_value), (before, before_value)] {
                    let (sketch, h) =
                        incidence(projected, (0, sign * end_y), (x, sign * y), selector);
                    let lower = sketch.lower_to_problem();
                    let context = context_from_problem(&lower.problem);
                    let replay = certify_candidate(&lower.problem.analyze(), &context);
                    let forms = sketch.residual_forms_for_constraint(h).forms;
                    let offset = usize::from(projected);
                    assert_eq!(forms.len(), offset + 6);
                    assert_eq!(replay.rows.len(), forms.len());
                    assert_eq!(
                        forms[offset + 4].kind,
                        if projected {
                            ProjectedArcIncidencePointBranchPredicate
                        } else {
                            ArcIncidencePointBranchPredicate
                        }
                    );
                    for (i, expected) in [(offset + 3, sweep), (offset + 4, sector)] {
                        assert_eq!(
                            forms[i].residual.eval_real(context.bindings()).unwrap(),
                            hyperreal::Real::from(expected)
                        );
                        assert_eq!(
                            replay.rows[i].kind,
                            hypersolve::ConstraintKind::GreaterOrEqual
                        );
                        assert_eq!(replay.rows[i].signed_residual, Some((-expected).into()));
                        assert_eq!(replay.rows[i].status.is_certified_violation(), expected < 0);
                    }
                    assert_eq!(replay.all_satisfied(), sweep >= 0 && sector >= 0);
                    assert_eq!(
                        replay.certified_satisfied_rows + replay.certified_violation_rows,
                        forms.len()
                    );
                }
            }
        }
    }
}
