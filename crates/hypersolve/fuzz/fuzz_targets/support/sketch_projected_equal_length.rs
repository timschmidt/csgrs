//! Compare two translated segments with identical XY displacement while varying
//! their changes in height. Both projected lengths agree, even
//! when their spatial lengths differ.

use hyperreal::Real;
use hypersolve::{
    CertifiedCandidateStatus, SketchResidualFormKind, SketchResidualFormsStatus,
    SketchResidualStrategy, SketchSolveProblem, certify_candidate, context_from_problem,
};

/// Compare two translated segments with identical XY displacement while varying
/// their changes in height. Both projected lengths agree, even
/// when their spatial lengths differ.
pub(super) fn check((data, tail): (&[u8; 18], &[u8])) {
    let value = |index: usize| i64::from(i16::from_le_bytes([data[index], data[index + 1]]));
    let ax = value(0);
    let ay = value(2);
    let bx = value(4);
    let by = value(6);
    let dx = value(8);
    let dy = value(10);
    let az = value(12);
    let bz = value(14);
    let normal_offset = value(16);
    // Preserve the opposed offsets of the original 18-byte corpus. Longer
    // packets can give B an independent normal displacement.
    let second_offset = tail
        .first_chunk()
        .map_or(-normal_offset, |pair| i64::from(i16::from_le_bytes(*pair)));

    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", Real::from(0), Real::from(0), Real::from(0));
    let normal = sketch.add_normal3d(
        "normal",
        Real::from(1),
        Real::from(0),
        Real::from(0),
        Real::from(0),
    );
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a0 = sketch.add_point3d("a0", Real::from(ax), Real::from(ay), Real::from(az));
    let a1 = sketch.add_point3d(
        "a1",
        Real::from(ax + dx),
        Real::from(ay + dy),
        Real::from(az + normal_offset),
    );
    let b0 = sketch.add_point3d("b0", Real::from(bx), Real::from(by), Real::from(bz));
    let b1 = sketch.add_point3d(
        "b1",
        Real::from(bx + dx),
        Real::from(by + dy),
        Real::from(bz + second_offset),
    );
    let a = sketch.add_line_segment3("a", a0, a1);
    let b = sketch.add_line_segment3("b", b0, b1);
    let handle =
        sketch.add_projected_equal_length_lines3("projected equal length", workplane, a, b);

    let lowered = sketch.lower_to_problem();
    assert!(lowered.all_generated());
    assert_eq!(lowered.problem.constraints.len(), 2);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        lowered.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineLengthEquality)
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 2);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedLineLengthEqualityPolynomial
    );
}
