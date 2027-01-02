//! Negative controls for the sketch workloads in the certification benchmark.
//! Start with real solver reports so a guard cannot pass by rejecting every input.

#[path = "../benches/support/sketch_checks.rs"]
mod sketch_checks;

use hypersolve::{
    PredicatePolicy, SketchConstraintHandle, SketchEntityHandle, SketchSolveProblem,
    SketchWorkplaneFrameStatus, lift_sketch_point2_to_workplane3_with_policy,
    project_sketch_point3_to_workplane2_with_policy, replay_sketch_compatibility_fixture,
    sketch_compatibility_fixtures,
};
use sketch_checks::{SketchCase, check_catalog, check_lift, check_replay};

/// Sixteen independent 3–4–5 triangles each supply one proof and one proposal.
fn distances() -> SketchCase {
    let mut sketch = SketchSolveProblem::new();
    for i in 0..16 {
        let a = sketch.add_point2d("a", i.into(), 0.into());
        let b = sketch.add_point2d("b", (i + 3).into(), 4.into());
        let d = sketch.add_distance("d", 5.into());
        sketch.add_point_point_distance(format!("distance {i}"), a, b, d);
    }
    SketchCase::new(sketch, &[1])
}

/// An empty list passes the universal generation check but loses all sixteen rows.
#[test]
#[cfg_attr(panic = "unwind", should_panic(expected = "missing lowering rows"))]
fn reject_vacuous_lowering() {
    let case = distances();
    let mut report = case.sketch.lower_to_problem();
    case.check_lowering("distance", &report);
    report.rows.clear();
    report.problem.constraints.clear();
    assert!(report.all_generated());
    #[cfg(panic = "unwind")]
    case.check_lowering("distance", &report);
}

/// A successful setup extraction cannot cover a stale handle in a later repetition.
#[test]
#[cfg_attr(panic = "unwind", should_panic(expected = "wrong residual handle"))]
fn reject_stale_extraction() {
    let case = distances();
    let source = &case.sketch.constraints()[0];
    let good = case.sketch.residual_forms_for_constraint(source.handle);
    case.check_forms("distance", source, &good);
    let stale = case
        .sketch
        .residual_forms_for_constraint(SketchConstraintHandle(u32::MAX));
    assert!(stale.forms.is_empty());
    #[cfg(panic = "unwind")]
    case.check_forms("distance", source, &stale);
}

/// A surviving polynomial alone cannot stand in for the timed proof and proposal pair.
#[test]
#[cfg_attr(panic = "unwind", should_panic(expected = "incomplete forms"))]
fn reject_partial_extraction() {
    let case = distances();
    let source = &case.sketch.constraints()[0];
    let mut report = case.sketch.residual_forms_for_constraint(source.handle);
    case.check_forms("distance", source, &report);
    report.forms.truncate(1);
    assert_eq!(report.forms.len(), 1);
    #[cfg(panic = "unwind")]
    case.check_forms("distance", source, &report);
}

/// Keep all three coordinate rows while violating just the last coincidence.
#[test]
#[cfg_attr(panic = "unwind", should_panic(expected = "uncertified sketch replay"))]
fn reject_violated_coincidence() {
    let mut fixtures = sketch_compatibility_fixtures();
    check_catalog(&fixtures);
    for fixture in &fixtures {
        check_replay(fixture, &replay_sketch_compatibility_fixture(fixture));
    }
    let fixture = &mut fixtures[2];
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point3d("a", 1.into(), 2.into(), 3.into());
    let b = sketch.add_point3d("b", 1.into(), 2.into(), 4.into());
    sketch.add_points_coincident("free 3d coincidence", a, b);
    fixture.sketch = sketch;
    let report = replay_sketch_compatibility_fixture(fixture);
    assert_eq!(report.certification.certified_violation_rows, 1);
    #[cfg(panic = "unwind")]
    check_replay(fixture, &report);
}

/// Project a point seven units off the plane, then lift its UV coordinates.
/// Both policies must discard the height and retain point inputs on frame failure.
#[test]
fn projection_and_frame_failure_preserve_distinct_evidence() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", 10.into(), 20.into(), 30.into());
    let normal = sketch.add_normal3d("normal", 1.into(), 0.into(), 0.into(), 0.into());
    let plane = sketch.add_workplane("plane", origin, normal);
    let point = sketch.add_point3d("off plane", 13.into(), 33.into(), 37.into());
    let stale = SketchEntityHandle(u32::MAX);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let projection =
            project_sketch_point3_to_workplane2_with_policy(&sketch, plane, point, policy);
        assert!(projection.status.is_certified());
        let [u, v] = projection.projected_coordinates.unwrap();
        assert_eq!((&u, &v), (&3.into(), &13.into()));
        let uv = sketch.add_point2d("projection", u, v);
        let lift = lift_sketch_point2_to_workplane3_with_policy(&sketch, plane, uv, policy);
        check_lift(plane, uv, &[13.into(), 33.into(), 30.into()], &lift);
        let failed = lift_sketch_point2_to_workplane3_with_policy(&sketch, stale, uv, policy);
        assert_eq!(
            failed.status,
            SketchWorkplaneFrameStatus::MissingEntity { handle: stale }
        );
        assert_eq!(failed.point_coordinates, Some([3.into(), 13.into()]));
        assert!(failed.lifted_coordinates.is_none());
    }
}

/// A missing point takes priority over a missing frame and cannot count as a lift.
#[test]
#[cfg_attr(panic = "unwind", should_panic(expected = "uncertified lift"))]
fn reject_missing_point() {
    let plane = SketchEntityHandle(0);
    let point = SketchEntityHandle(u32::MAX);
    let report =
        hypersolve::lift_sketch_point2_to_workplane3(&SketchSolveProblem::new(), plane, point);
    assert_eq!(
        report.status,
        SketchWorkplaneFrameStatus::MissingEntity { handle: point }
    );
    assert!(report.point_coordinates.is_none());
    #[cfg(panic = "unwind")]
    check_lift(plane, point, &[10.into(), 36.into(), 30.into()], &report);
}

/// Swapping both roles and strategies preserves their counts while assigning
/// a solver row to the square-root proposal.
#[test]
#[cfg_attr(panic = "unwind", should_panic(expected = "wrong form role"))]
fn reject_swapped_proof_and_proposal() {
    let case = distances();
    let source = &case.sketch.constraints()[0];
    let mut report = case.sketch.residual_forms_for_constraint(source.handle);
    case.check_forms("distance", source, &report);
    let (first, rest) = report.forms.split_at_mut(1);
    std::mem::swap(&mut first[0].role, &mut rest[0].role);
    std::mem::swap(&mut first[0].strategy, &mut rest[0].strategy);
    #[cfg(panic = "unwind")]
    case.check_forms("distance", source, &report);
}

/// Preserve row counts and source handles while changing the last distance
/// equality into an upper bound. The comparison changes even at exact contact.
#[test]
#[cfg_attr(panic = "unwind", should_panic(expected = "wrong comparison"))]
fn reject_changed_comparison() {
    let case = distances();
    let mut report = case.sketch.lower_to_problem();
    case.check_lowering("distance", &report);
    report.problem.constraints[15].kind = hypersolve::ConstraintKind::LessOrEqual;
    #[cfg(panic = "unwind")]
    case.check_lowering("distance", &report);
}
