//! Check selected endpoint incidence, radial collinearity and branch for two positive-radius arcs.

use hyperreal::Real;
use hypersolve::{
    CertifiedCandidateStatus, SketchArcEndpoint, SketchArcTangencyBranch, SketchGeneratedRowStatus,
    SketchResidualStrategy, SketchSolveProblem, certify_candidate, context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Check both endpoint radii, shared coordinates and the signed radial
/// branch. Moving the second endpoint by a diameter keeps it on its
/// circle but puts both radii in the same direction.
pub(super) fn check(data: &[u8; 10]) {
    let mode = data[0] % 7;
    let cx = coordinate(data, 1);
    let cy = coordinate(data, 3);
    let radius = i64::from(data[5] % 16) + 1;
    let wrong_shift = i64::from(data[6] % 7) + 1;

    let mut sketch = SketchSolveProblem::new();
    let first_center = sketch.add_point2d("first center", Real::from(cx), Real::from(cy));
    let shared = sketch.add_point2d("shared", Real::from(cx + radius), Real::from(cy));
    let first_end = sketch.add_point2d("first end", Real::from(cx), Real::from(cy + radius));
    let first_radius = sketch.add_distance("first radius", Real::from(radius));
    let first =
        sketch.add_arc_of_circle2("first arc", first_center, shared, first_end, first_radius);
    let second_center = match mode {
        2 => sketch.add_point2d(
            "skew center",
            Real::from(cx + radius),
            Real::from(cy + radius),
        ),
        _ => sketch.add_point2d("second center", Real::from(cx + 2 * radius), Real::from(cy)),
    };
    let second_start = if mode == 3 {
        sketch.add_point2d(
            "wrong shared",
            Real::from(cx + radius + wrong_shift),
            Real::from(cy),
        )
    } else {
        shared
    };
    let second_end = sketch.add_point2d(
        "second end",
        Real::from(cx + 2 * radius),
        Real::from(cy + radius),
    );
    let second_radius = sketch.add_distance(
        "second radius",
        Real::from(if mode == 4 {
            radius + wrong_shift
        } else {
            radius
        }),
    );
    let second = sketch.add_arc_of_circle2(
        "second arc",
        second_center,
        second_start,
        second_end,
        second_radius,
    );
    let point2 = sketch.add_point2d("point2", Real::from(cx), Real::from(cy));

    if mode == 5 {
        sketch.add_arc_arc_tangent2(
            "wrong first arc",
            point2,
            SketchArcEndpoint::Start,
            second,
            SketchArcEndpoint::Start,
            SketchArcTangencyBranch::OppositeRadiusDirection,
        );
        let lowered = sketch.lower_to_problem();
        assert_eq!(lowered.problem.constraints.len(), 0);
        assert!(matches!(
            lowered.rows[0].status,
            SketchGeneratedRowStatus::WrongEntityKind { .. }
        ));
        return;
    }

    let branch = if mode == 1 {
        SketchArcTangencyBranch::SameRadiusDirection
    } else {
        SketchArcTangencyBranch::OppositeRadiusDirection
    };
    sketch.add_arc_arc_tangent2(
        "arc arc tangent",
        first,
        SketchArcEndpoint::Start,
        second,
        SketchArcEndpoint::Start,
        branch,
    );
    let lowered = sketch.lower_to_problem();
    assert_eq!(lowered.problem.constraints.len(), 8);
    assert!(lowered.rows.iter().all(|row| {
        row.status == SketchGeneratedRowStatus::Generated
            && row.strategy == Some(SketchResidualStrategy::ArcArcTangent)
    }));
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    check_rows(
        &certification,
        8,
        match mode {
            0 | 6 => &[],
            1 => &[5],
            2 => &[4, 5],
            3 if wrong_shift == 2 * radius => &[2, 5],
            3 if wrong_shift >= radius => &[1, 2, 5],
            3 => &[1, 2],
            4 => &[1],
            _ => unreachable!(),
        },
    );

    if mode == 1 {
        assert!(matches!(
            certification.rows[5].status,
            CertifiedCandidateStatus::CertifiedViolation { .. }
        ));
    }
}
