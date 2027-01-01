//! Exact lengths and candidate-dependent radius and orientation guards for circular sweeps.

use hyperreal::Real;
use hypersolve::{
    CertifiedCandidateStatus, ConstraintKind, SketchArcLengthSweep, SketchResidualFormKind,
    SketchSolveProblem, certify_candidate, certify_sketch_construction, context_from_problem,
};

/// At antipodal endpoints both selected sweep sizes are π. Flipping the radius
/// sign preserves every squared equation. Only the original radius rules it out.
#[test]
fn arc_length_replay_rechecks_the_unsquared_radius() {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", 0.into(), 0.into());
    let start = sketch.add_point2d("start", 2.into(), 0.into());
    let end = sketch.add_point2d("end", (-2).into(), 0.into());
    let radius = sketch.add_distance("r", 2.into());
    let arc = sketch.add_arc_of_circle2("semicircle", center, start, end, radius);
    let length = Real::from(2) * Real::pi();
    let tip = sketch.add_point2d("tip", length.clone(), 0.into());
    let segment = sketch.add_line_segment2("segment", center, tip);
    let origin = sketch.add_point3d("origin", 0.into(), 0.into(), 0.into());
    let axis = sketch.add_normal3d("normal", 1.into(), 0.into(), 0.into(), 0.into());
    let plane = sketch.add_workplane("XY", origin, axis);
    let tip3 = sketch.add_point3d("spatial tip", length, 0.into(), 9.into());
    let spatial = sketch.add_line_segment3("spatial segment", origin, tip3);
    let handles = [
        sketch.add_equal_line_arc_length2("minor", segment, arc),
        sketch.add_equal_line_arc_sweep_length2(
            "major",
            segment,
            arc,
            SketchArcLengthSweep::ClockwiseMajor,
        ),
        sketch.add_projected_equal_line_arc_sweep_length3(
            "projected",
            plane,
            spatial,
            arc,
            SketchArcLengthSweep::CounterClockwiseMinor,
        ),
    ];

    let construction = certify_sketch_construction(&sketch);
    assert!(construction.is_certified());
    let lowered = construction.lowering();
    let initial = context_from_problem(&lowered.problem);
    let analysis = lowered.problem.analyze();
    let symbol = lowered
        .problem
        .variables
        .iter()
        .find(|v| v.name == "r.value")
        .unwrap()
        .symbol;
    let mut rebound = initial.clone();
    rebound.bind(symbol, (-2).into());
    let replay = certify_candidate(&analysis, &rebound);
    assert!(!replay.all_satisfied());
    for handle in handles {
        let rows: Vec<_> = lowered
            .rows
            .iter()
            .filter(|row| row.constraint == handle)
            .collect();
        let (guard, previous) = rows.split_last().unwrap();
        let forms = sketch.residual_forms_for_constraint(handle).forms;
        assert_eq!(forms.len(), rows.len());
        let form = forms.last().unwrap();
        assert_eq!(form.kind, SketchResidualFormKind::PositiveArcRadius);
        assert_eq!(form.strategy, guard.strategy);
        let index = guard.residual_index.unwrap();
        assert_eq!(
            lowered.problem.constraints[index].kind,
            ConstraintKind::GreaterThan
        );
        assert_eq!(form.residual, lowered.problem.constraints[index].residual);
        assert_eq!(
            form.residual.eval_real(rebound.bindings()).unwrap(),
            Real::from(-2)
        );
        assert!(matches!(
            replay.rows[index].status,
            CertifiedCandidateStatus::CertifiedViolation { .. }
        ));
        assert!(previous.iter().all(|r| {
            replay.rows[r.residual_index.unwrap()]
                .status
                .is_certified_satisfied()
        }));
    }
    assert!(certify_candidate(&analysis, &initial).all_satisfied());
}

/// For a regular circle with coincident endpoint vectors, the minor sweep has
/// zero length and the major sweep has length 2πr. A zero segment is valid for
/// the former. These are candidate rows independent of sketch degeneracy preflight.
#[test]
fn coincident_endpoints_keep_zero_and_full_turn_sweeps() {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", 0.into(), 0.into());
    let start = sketch.add_point2d("start", 3.into(), 0.into());
    let radius = sketch.add_distance("radius", 3.into());
    let arc = sketch.add_arc_of_circle2("arc", center, start, start, radius);
    let zero = sketch.add_line_segment2("zero", center, center);
    let tip = sketch.add_point2d("tip", Real::from(6) * Real::pi(), 0.into());
    let full = sketch.add_line_segment2("full turn", center, tip);
    sketch.add_equal_line_arc_length2("minor", zero, arc);
    for (sweep, line) in [
        (SketchArcLengthSweep::CounterClockwiseMinor, zero),
        (SketchArcLengthSweep::ClockwiseMinor, zero),
        (SketchArcLengthSweep::CounterClockwiseMajor, full),
        (SketchArcLengthSweep::ClockwiseMajor, full),
    ] {
        sketch.add_equal_line_arc_sweep_length2("selected sweep", line, arc, sweep);
    }
    let lowered = sketch.lower_to_problem();
    let initial = context_from_problem(&lowered.problem);
    assert!(certify_candidate(&lowered.problem.analyze(), &initial).all_satisfied());

    let mut collapsed = initial;
    for name in ["radius.value", "start.x", "tip.x"] {
        let variable = lowered
            .problem
            .variables
            .iter()
            .find(|v| v.name == name)
            .unwrap();
        collapsed.bind(variable.symbol, 0.into());
    }
    let replay = certify_candidate(&lowered.problem.analyze(), &collapsed);
    assert!(!replay.all_satisfied());
    for constraint in sketch.constraints() {
        let guard = lowered
            .rows
            .iter()
            .rfind(|r| r.constraint == constraint.handle)
            .unwrap();
        assert!(matches!(
            replay.rows[guard.residual_index.unwrap()].status,
            CertifiedCandidateStatus::CertifiedViolation {
                sign: hyperreal::RealSign::Zero,
                ..
            }
        ));
    }
}

/// Replay selected sweep rows after changing only their endpoint bindings.
#[path = "support/sketch_contact.rs"]
mod sketch_contact;

/// Reversing the endpoints of a quarter circle preserves both possible lengths
/// and changes only the orientation row. The spatial segment also has a normal
/// component that contributes nothing to its projected length.
#[test]
fn reversing_quarter_circle_endpoints_flips_only_the_sweep_guard() {
    use SketchArcLengthSweep::*;

    for (sweep, positive_cross, quarter_turns) in [
        (CounterClockwiseMinor, true, 1),
        (ClockwiseMinor, false, 1),
        (CounterClockwiseMajor, false, 3),
        (ClockwiseMajor, true, 3),
    ] {
        assert_eq!(sweep.requires_nonnegative_cross(), positive_cross);
        for projected in [false, true] {
            let mut sketch = SketchSolveProblem::new();
            let center = sketch.add_point2d("center", 0.into(), 0.into());
            let (a, b) = if positive_cross {
                ((3, 4), (-4, 3))
            } else {
                ((-4, 3), (3, 4))
            };
            let start = sketch.add_point2d("start", a.0.into(), a.1.into());
            let end = sketch.add_point2d("end", b.0.into(), b.1.into());
            let radius = sketch.add_distance("radius", 5.into());
            let arc = sketch.add_arc_of_circle2("circle", center, start, end, radius);
            let length = Real::pi()
                * Real::new(hyperreal::Rational::fraction(5 * quarter_turns, 2).unwrap());
            let handle = if projected {
                let origin = sketch.add_point3d("origin", 0.into(), 0.into(), 0.into());
                // The cyclic axis permutation sends local U, V, N to world Y, Z, X.
                let half = Real::new(hyperreal::Rational::fraction(1, 2).unwrap());
                let frame =
                    sketch.add_normal3d("frame", half.clone(), half.clone(), half.clone(), half);
                let plane = sketch.add_workplane("YZ", origin, frame);
                let tip = sketch.add_point3d("tip", 12.into(), length, 0.into());
                let segment = sketch.add_line_segment3("segment", origin, tip);
                sketch.add_projected_equal_line_arc_sweep_length3(
                    "length", plane, segment, arc, sweep,
                )
            } else {
                let tip = sketch.add_point2d("tip", length, 0.into());
                let segment = sketch.add_line_segment2("segment", center, tip);
                sketch.add_equal_line_arc_sweep_length2("length", segment, arc, sweep)
            };
            sketch_contact::check_replay(
                &sketch,
                handle,
                &[
                    ("start.x", b.0),
                    ("start.y", b.1),
                    ("end.x", a.0),
                    ("end.y", a.1),
                ],
                &[2 + usize::from(projected)],
            );
        }
    }
}

/// At radius √3 the upper endpoints (±√3/2, 3/2) have principal angles π/3 and 2π/3.
/// The clockwise major sweeps complete the corresponding turn. Reuse each lowering
/// with the complementary segment length and require exactly the length equation to fail.
#[test]
fn algebraic_radius_preserves_acute_obtuse_and_major_lengths() {
    let radius = Real::from(3).sqrt().unwrap();
    let half_radius = (radius.clone() / Real::from(2)).unwrap();
    let sixth_turn_length = (radius.clone() * Real::pi() / Real::from(3)).unwrap();
    for (end_x, thirds) in [(half_radius.clone(), 1), (-half_radius, 2)] {
        for (sweep, units, other_units) in [
            (
                SketchArcLengthSweep::CounterClockwiseMinor,
                thirds,
                6 - thirds,
            ),
            (SketchArcLengthSweep::ClockwiseMajor, 6 - thirds, thirds),
        ] {
            let mut sketch = SketchSolveProblem::new();
            let center = sketch.add_point2d("center", 0.into(), 0.into());
            let start = sketch.add_point2d("start", radius.clone(), 0.into());
            let end = sketch.add_point2d(
                "end",
                end_x.clone(),
                (Real::from(3) / Real::from(2)).unwrap(),
            );
            let r = sketch.add_distance("radius", radius.clone());
            let arc = sketch.add_arc_of_circle2("arc", center, start, end, r);
            let length = sixth_turn_length.clone() * Real::from(units);
            let tip = sketch.add_point2d("tip", length, 0.into());
            let line = sketch.add_line_segment2("length", center, tip);
            let handle = sketch.add_equal_line_arc_sweep_length2("sweep", line, arc, sweep);
            let lowering = sketch.lower_to_problem();
            let analysis = lowering.problem.analyze();
            let initial = context_from_problem(&lowering.problem);
            let report = certify_candidate(&analysis, &initial);
            assert!(
                report.all_satisfied(),
                "{sweep:?} at {thirds}π/3: {:?}",
                report.rows
            );
            let forms = sketch.residual_forms_for_constraint(handle);
            assert_eq!(forms.forms.len(), 5);
            assert_eq!(
                forms.forms[2]
                    .residual
                    .eval_real(initial.bindings())
                    .unwrap(),
                radius.clone() * Real::new(hyperreal::Rational::fraction(3, 2).unwrap())
            );
            assert_eq!(
                forms.forms[3]
                    .residual
                    .eval_real(initial.bindings())
                    .unwrap()
                    .certified_sign_until(-128)
                    .sign(),
                Some(hyperreal::RealSign::Zero)
            );
            let mut changed = initial.clone();
            let x = lowering
                .problem
                .variables
                .iter()
                .find(|v| v.name == "tip.x")
                .unwrap()
                .symbol;
            changed.bind(x, sixth_turn_length.clone() * Real::from(other_units));
            let replay = certify_candidate(&analysis, &changed);
            assert_eq!(replay.certified_satisfied_rows, 4);
            assert_eq!(replay.certified_violation_rows, 1);
            let expected_sign = if other_units > units {
                hyperreal::RealSign::Positive
            } else {
                hyperreal::RealSign::Negative
            };
            assert!(
                matches!(replay.rows[3].status, CertifiedCandidateStatus::CertifiedViolation { sign, .. } if sign == expected_sign)
            );
            assert!(certify_candidate(&analysis, &initial).all_satisfied());
        }
    }
}
