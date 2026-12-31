//! Check spatial reflection across a translated XY plane with exact integer offsets.

use hyperreal::Real;
use hypersolve::{
    CertifiedCandidateStatus, SketchGeneratedRowStatus, SketchResidualStrategy, SketchSolveProblem,
    certify_candidate, context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Reflect two points across z = z₀. Test the unit quaternion separately
/// from the midpoint and cross product, then displace both x and z of
/// one point to violate the midpoint and y component of the cross product.
pub(super) fn check(data: &[u8; 11]) {
    let mode = data[0] % 5;
    let x = coordinate(data, 1);
    let y = coordinate(data, 3);
    let z0 = coordinate(data, 5);
    let offset = coordinate(data, 7);
    let wrong_shift = i64::from(data[9] % 7) + 1;

    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", Real::from(0), Real::from(0), Real::from(z0));
    let normal = if mode == 1 {
        sketch.add_normal3d(
            "nonunit",
            Real::from(2),
            Real::from(0),
            Real::from(0),
            Real::from(0),
        )
    } else {
        sketch.add_normal3d(
            "normal",
            Real::from(1),
            Real::from(0),
            Real::from(0),
            Real::from(0),
        )
    };
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a = sketch.add_point3d("a", Real::from(x), Real::from(y), Real::from(z0 + offset));
    let b_z = if mode == 4 {
        z0 - offset + wrong_shift
    } else {
        z0 - offset
    };
    let b_x = if mode == 4 { x + wrong_shift } else { x };
    let b = sketch.add_point3d("b", Real::from(b_x), Real::from(y), Real::from(b_z));
    let point2 = sketch.add_point2d("point2", Real::from(x), Real::from(y));

    match mode {
        2 => {
            sketch.add_symmetric_workplane3("wrong workplane", a, b, point2);
            let lowered = sketch.lower_to_problem();
            assert_eq!(lowered.problem.constraints.len(), 0);
            assert!(matches!(
                lowered.rows[0].status,
                SketchGeneratedRowStatus::WrongEntityKind { .. }
            ));
        }
        3 => {
            sketch.add_symmetric_workplane3("wrong point", point2, b, workplane);
            let lowered = sketch.lower_to_problem();
            assert_eq!(lowered.problem.constraints.len(), 0);
            assert!(matches!(
                lowered.rows[0].status,
                SketchGeneratedRowStatus::WrongEntityKind { .. }
            ));
        }
        _ => {
            sketch.add_symmetric_workplane3("workplane symmetry", a, b, workplane);
            let lowered = sketch.lower_to_problem();
            assert_eq!(lowered.problem.constraints.len(), 5);
            assert_eq!(
                lowered.rows[0].strategy,
                Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
            );
            assert!(lowered.rows[1..].iter().all(|row| {
                row.status == SketchGeneratedRowStatus::Generated
                    && row.strategy == Some(SketchResidualStrategy::WorkplaneSymmetryPolynomial)
            }));
            let certification = certify_candidate(
                &lowered.problem.analyze(),
                &context_from_problem(&lowered.problem),
            );
            check_rows(
                &certification,
                5,
                match mode {
                    0 => &[],
                    1 => &[0],
                    4 => &[1, 3],
                    _ => unreachable!(),
                },
            );
            if mode == 1 {
                assert!(matches!(
                    certification.rows[0].status,
                    CertifiedCandidateStatus::CertifiedViolation { .. }
                ));
            }
        }
    }
}
