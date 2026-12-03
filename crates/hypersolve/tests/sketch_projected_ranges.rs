//! Reference validation, exact metric bounds and structural sign diagnostics for projected sketch constraints.
use hyperreal::Real;
use hypersolve::{
    SketchConstraintHandle, SketchConstructionCertificateStatus, SketchEntityHandle,
    SketchGeneratedRowStatus, SketchResidualFormsStatus, SketchRoundTripMetadata,
    SketchRoundTripRole, SketchSolveProblem, certify_sketch_construction,
};

/// Exercise the same operand choices in real lowering, form extraction and construction replay.
/// The independent coincident-point constraint provides two satisfied active rows.
fn check_range(
    add: impl Fn(
        &mut SketchSolveProblem,
        SketchEntityHandle,
        SketchEntityHandle,
        SketchEntityHandle,
    ) -> SketchConstraintHandle,
) {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point3d("start", Real::zero(), Real::zero(), Real::zero());
    let b = sketch.add_point3d("end", Real::one(), Real::zero(), Real::zero());
    let line = sketch.add_line_segment3("line", a, b);
    let unit = sketch.add_normal3d(
        "normal",
        Real::one(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
    );
    let frame = sketch.add_workplane("frame", a, unit);
    let anchor = sketch.add_point2d("anchor", Real::zero(), Real::zero());
    sketch.add_points_coincident("identity", anchor, anchor);

    let valid = add(&mut sketch, frame, b, line);
    let report = certify_sketch_construction(&sketch);
    assert_eq!(
        report.status,
        SketchConstructionCertificateStatus::Certified
    );
    assert!(!report.lowering.all_generated());
    assert_eq!(report.residual_replay.rows.len(), 2);
    let row = report
        .lowering
        .rows
        .iter()
        .find(|r| r.constraint == valid)
        .unwrap();
    assert_eq!(row.status, SketchGeneratedRowStatus::ReferenceOnly);
    assert_eq!(row.residual_index, None);
    let forms = sketch.residual_forms_for_constraint(valid);
    assert!(forms.forms.is_empty() && forms.diagnostics.is_empty());
    assert_eq!(forms.status, SketchResidualFormsStatus::ReferenceOnly);

    let missing = SketchEntityHandle(999);
    let stale = add(&mut sketch, frame, missing, missing);
    let wrong = add(&mut sketch, line, b, line);
    let report = certify_sketch_construction(&sketch);
    assert_eq!(
        report.status,
        SketchConstructionCertificateStatus::LoweringIncomplete
    );
    assert_eq!(report.residual_replay.rows.len(), 2);
    for (handle, expected) in [
        (stale, SketchGeneratedRowStatus::MissingEntity(missing)),
        (
            wrong,
            SketchGeneratedRowStatus::WrongEntityKind {
                handle: line,
                expected: "workplane",
            },
        ),
    ] {
        let rows = report
            .lowering
            .rows
            .iter()
            .filter(|r| r.constraint == handle)
            .collect::<Vec<_>>();
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].status, expected);
        assert_eq!(rows[0].residual_index, None);
        let forms = sketch.residual_forms_for_constraint(handle);
        assert_eq!(forms.status, SketchResidualFormsStatus::InvalidInputs);
        assert!(forms.forms.is_empty());
        assert_eq!(forms.diagnostics, vec![rows[0].clone()]);
        // An explicitly displayed reference is intentionally exempt from evaluation.
        assert!(sketch.set_constraint_metadata(
            handle,
            SketchRoundTripMetadata {
                role: SketchRoundTripRole::ReferenceDimension,
                ..Default::default()
            }
        ));
    }
    assert!(certify_sketch_construction(&sketch).is_certified());

    let broken_frame = sketch.add_workplane("stale origin", missing, unit);
    let stale_origin = add(&mut sketch, broken_frame, b, line);
    let lowering = sketch.lower_to_problem();
    let row = lowering
        .rows
        .iter()
        .find(|row| row.constraint == stale_origin)
        .unwrap();
    assert_eq!(row.status, SketchGeneratedRowStatus::MissingEntity(missing));
    let forms = sketch.residual_forms_for_constraint(stale_origin);
    assert_eq!(forms.status, SketchResidualFormsStatus::InvalidInputs);
    assert_eq!(forms.diagnostics, vec![row.clone()]);
}

/// Both spatial point references belong to the point-pair relation even when its range is unrestricted.
#[test]
fn unrestricted_projected_point_distance_keeps_references() {
    check_range(|sketch, frame, point, _| {
        sketch.add_projected_point_point_distance_range("pair", frame, point, point, None, None)
    });
}

/// The line and point must exist before the unrestricted point-line relation can be retained.
#[test]
fn unrestricted_projected_point_line_distance_keeps_references() {
    check_range(|sketch, frame, point, line| {
        sketch.add_projected_point_line_distance_range("point-line", frame, point, line, None, None)
    });
}

/// A valid line contributes no inequalities for an unrestricted projected length.
#[test]
fn unrestricted_projected_line_length_keeps_references() {
    check_range(|sketch, frame, _, line| {
        sketch.add_projected_line_length_range3("length", frame, line, None, None)
    });
}

/// Beyond a segment endpoint, the projected distance range still measures the infinite
/// supporting line. The spatial normal displacement drops out of this metric.
#[test]
fn projected_distance_range_uses_the_supporting_line() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point3d("origin", 0.into(), 0.into(), 0.into());
    let b = sketch.add_point3d("endpoint", 1.into(), 0.into(), 0.into());
    let p = sketch.add_point3d("query", 3.into(), 2.into(), 8.into());
    let line = sketch.add_line_segment3("segment", a, b);
    let normal = sketch.add_normal3d("unit quaternion", 1.into(), 0.into(), 0.into(), 0.into());
    let frame = sketch.add_workplane("XY", a, normal);
    // The foot (3,0) lies beyond b. The projected segment distance squared is 8;
    // the projected supporting-line distance squared is 4.
    let range = sketch.add_projected_point_line_distance_range(
        "inclusive",
        frame,
        p,
        line,
        Some(2.into()),
        Some(2.into()),
    );
    let lowering = sketch.lower_to_problem();
    let kinds: Vec<_> = lowering
        .problem
        .constraints
        .iter()
        .map(|row| row.kind)
        .collect();
    assert_eq!(
        kinds,
        [
            hypersolve::ConstraintKind::Equality,
            hypersolve::ConstraintKind::GreaterOrEqual,
            hypersolve::ConstraintKind::LessOrEqual,
            hypersolve::ConstraintKind::GreaterThan
        ]
    );
    let forms = sketch.residual_forms_for_constraint(range);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 4);
    assert!(certify_sketch_construction(&sketch).is_certified());
    sketch.add_projected_point_line_distance_range(
        "too close",
        frame,
        p,
        line,
        None,
        Some(1.into()),
    );
    let rejected = certify_sketch_construction(&sketch);
    assert_eq!(
        rejected.status,
        SketchConstructionCertificateStatus::ReplayRejected
    );
    assert_eq!(rejected.residual_replay.certified_violation_rows, 1);
}

include!("support/hidden_positive.rs");

/// A positive coefficient can lack a structural sign certificate. Keep that outcome
/// distinct from a proved negative bound across ordinary ranges and projected metrics.
#[test]
fn unresolved_metric_bounds_preserve_the_lowering_diagnostic() {
    let hidden = hidden_positive();
    assert_eq!(hidden.structural_facts().sign, None);
    for (bound, expected) in [
        (hidden, SketchGeneratedRowStatus::UnresolvedExactBound),
        (Real::from(-1), SketchGeneratedRowStatus::InvalidExactBound),
    ] {
        let mut sketch = SketchSolveProblem::new();
        let a = sketch.add_point3d("a", 0.into(), 0.into(), 0.into());
        let b = sketch.add_point3d("b", 1.into(), 0.into(), 0.into());
        let line = sketch.add_line_segment3("line", a, b);
        let q = sketch.add_normal3d("normal", 1.into(), 0.into(), 0.into(), 0.into());
        let frame = sketch.add_workplane("XY", a, q);
        let handles = [
            sketch.add_point_point_distance_range("spatial pair", a, b, Some(bound.clone()), None),
            sketch.add_projected_point_point_distance_range(
                "pair",
                frame,
                a,
                b,
                Some(bound.clone()),
                None,
            ),
            sketch.add_projected_point_line_distance_range(
                "point-line",
                frame,
                a,
                line,
                None,
                Some(bound.clone()),
            ),
            sketch.add_projected_line_length_range3(
                "length",
                frame,
                line,
                Some(bound.clone()),
                None,
            ),
            sketch.add_projected_point_distance_ratio3(
                "pair ratio",
                frame,
                (a, b),
                (a, b),
                bound.clone(),
                1.into(),
            ),
            sketch.add_projected_length_ratio_lines3(
                "line ratio",
                frame,
                line,
                line,
                1.into(),
                bound,
            ),
        ];
        let lowering = sketch.lower_to_problem();
        assert!(lowering.problem.constraints.is_empty());
        assert_eq!(lowering.rows.len(), handles.len());
        for (handle, row) in handles.into_iter().zip(lowering.rows) {
            assert_eq!(row.constraint, handle);
            assert_eq!(row.status, expected);
            assert_eq!(row.residual_index, None);
            let report = sketch.residual_forms_for_constraint(handle);
            assert!(report.forms.is_empty());
            assert_eq!(report.diagnostics, [row]);
            if expected == SketchGeneratedRowStatus::UnresolvedExactBound {
                assert_eq!(
                    report.status,
                    SketchResidualFormsStatus::UnresolvedExactBound
                );
            } else {
                assert_eq!(report.status, SketchResidualFormsStatus::InvalidInputs);
            }
        }
    }
}

/// Positive endpoints can each pass the sign check while their relative order still
/// requires refinement. Report the pair, preserving validation before operand lookup.
#[test]
fn unresolved_endpoint_order_identifies_the_pair_before_geometry_lookup() {
    let lower = Real::pi();
    let upper = Real::from(hyperreal::Rational::fraction(103_993, 33_102).unwrap());
    for bound in [&lower, &upper] {
        assert_eq!(
            bound.structural_facts().sign,
            Some(hyperreal::RealSign::Positive)
        );
    }
    assert_eq!(
        (upper.clone() - lower.clone()).structural_facts().sign,
        None
    );
    let mut sketch = SketchSolveProblem::new();
    let missing = SketchEntityHandle(999);
    let handle = sketch.add_projected_point_point_distance_range(
        "separation",
        missing,
        missing,
        missing,
        Some(lower),
        Some(upper),
    );
    let report = sketch.residual_forms_for_constraint(handle);
    assert_eq!(
        report.status,
        SketchResidualFormsStatus::UnresolvedExactBound
    );
    assert!(report.forms.is_empty());
    let lowering = sketch.lower_to_problem();
    assert!(lowering.problem.constraints.is_empty());
    assert_eq!(report.diagnostics, lowering.rows);
    assert_eq!(report.diagnostics.len(), 1);
    assert_eq!(report.diagnostics[0].name, "separation");
    assert_eq!(report.diagnostics[0].constraint, handle);
    assert_eq!(
        report.diagnostics[0].status,
        SketchGeneratedRowStatus::UnresolvedExactBound
    );
}
