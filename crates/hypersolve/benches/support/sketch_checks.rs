//! Acceptance checks shared by the sketch timings and their negative controls.
//!
//! Each lowering workload repeats a short source sequence sixteen times. Its
//! arities count solver equations and guards. Proposal expressions belong only
//! to form extraction. Neither operation decides whether the candidate solves
//! the sketch.

#[path = "../../tests/support/sketch_comparison.rs"]
mod sketch_comparison;

use hyperreal::Real;
use hypersolve::{
    ConstraintKind, SketchCompatibilityFixture, SketchCompatibilityFixtureKind,
    SketchCompatibilityReplayReport, SketchConstraint, SketchConstraintKind, SketchEntityHandle,
    SketchGeneratedRowStatus, SketchLoweringReport, SketchResidualFormRole,
    SketchResidualFormsReport, SketchResidualFormsStatus, SketchResidualStrategy,
    SketchSolveProblem, SketchWorkplanePointLiftReport,
};

/// A prepared sketch and the number of proof rows per constraint in one repeated group.
pub(super) struct SketchCase {
    /// Retained input shared by lowering, extraction and any separate diagnostics.
    pub sketch: SketchSolveProblem,
    /// Expected multiplicities in source order, including inequality guards.
    arities: &'static [usize],
    /// Solver comparisons and strategies in proof order, prepared outside the timing loop.
    proofs: Vec<(ConstraintKind, SketchResidualStrategy)>,
}

impl SketchCase {
    /// Extract the expected solver rows once for each source. The fixture
    /// supplies independent arities. Form kinds determine which comparison
    /// applies, including whether a zero residual satisfies an inequality.
    pub fn new(sketch: SketchSolveProblem, arities: &'static [usize]) -> Self {
        let mut case = Self {
            sketch,
            arities,
            proofs: Vec::new(),
        };
        for source in case.sketch.constraints() {
            let forms = case.sketch.residual_forms_for_constraint(source.handle);
            case.check_forms(&source.name, source, &forms);
            for form in forms.forms {
                if let Some(kind) = sketch_comparison::comparison(form.kind) {
                    case.proofs
                        .push((kind, form.strategy.expect("proof strategy")));
                }
            }
        }
        case
    }

    /// Reject an empty or truncated workload even if all surviving rows succeeded.
    /// Each generated row must connect the original handle to the corresponding
    /// solver constraint and retain its activation, label, comparison and strategy.
    pub fn check_lowering(&self, name: &str, report: &SketchLoweringReport) {
        let sources = self.sketch.constraints();
        assert!(
            !self.arities.is_empty() && self.arities.iter().all(|&n| n > 0),
            "{name}"
        );
        assert_eq!(sources.len(), 16 * self.arities.len(), "{name}");
        assert_eq!(
            report.problem.variables.len(),
            self.sketch.parameters().len(),
            "{name}"
        );
        let count = 16 * self.arities.iter().sum::<usize>();
        assert_eq!(report.rows.len(), count, "{name}: missing lowering rows");
        assert_eq!(report.problem.constraints.len(), count, "{name}");
        assert_eq!(self.proofs.len(), count, "{name}");
        let mut index = 0;
        for (source, &arity) in sources.iter().zip(self.arities.iter().cycle()) {
            for _ in 0..arity {
                let row = &report.rows[index];
                let constraint = &report.problem.constraints[index];
                assert_eq!(row.status, SketchGeneratedRowStatus::Generated, "{name}");
                assert_eq!(row.constraint, source.handle, "{name}");
                assert_eq!(row.residual_index, Some(index), "{name}");
                assert_eq!(row.name, constraint.name, "{name}");
                assert_eq!(constraint.active, source.active, "{name}");
                let (kind, strategy) = self.proofs[index];
                assert_eq!(
                    constraint.kind, kind,
                    "{name}: wrong comparison at row {index}"
                );
                assert_eq!(
                    row.strategy,
                    Some(strategy),
                    "{name}: wrong strategy at row {index}"
                );
                index += 1;
            }
        }
    }

    /// Require each source's proof rows and its separate proposal expressions.
    /// Signed point-to-line distance exposes both orientations to the proposer.
    pub fn check_forms(
        &self,
        name: &str,
        source: &SketchConstraint,
        report: &SketchResidualFormsReport,
    ) {
        use SketchConstraintKind::*;
        assert_eq!(
            report.constraint, source.handle,
            "{name}: wrong residual handle"
        );
        assert_eq!(
            report.status,
            SketchResidualFormsStatus::Generated,
            "{name}"
        );
        assert!(report.diagnostics.is_empty(), "{name}");
        let proofs = self.arities[source.handle.0 as usize % self.arities.len()];
        let proposals = match source.kind {
            PointPointDistance { .. }
            | ProjectedPointPointDistance { .. }
            | PointOnCircle { .. }
            | EqualAngleLines2 { .. } => 1,
            PointLineDistance2 { .. } | ProjectedPointLineDistance { .. } => 2,
            _ => 0,
        };
        assert_eq!(
            report.forms.len(),
            proofs + proposals,
            "{name}: incomplete forms"
        );
        let mut proof_count = 0;
        for form in &report.forms {
            let proof = form.role == SketchResidualFormRole::ExactProof;
            assert_eq!(
                proof,
                sketch_comparison::comparison(form.kind).is_some(),
                "{name}: wrong form role for {:?}",
                form.kind
            );
            assert_eq!(proof, form.strategy.is_some(), "{name}: proof strategy");
            proof_count += usize::from(proof);
        }
        assert_eq!(proof_count, proofs, "{name}");
    }
}

/// The identity frame translates each UV point by (10, 20, 30). Reject an
/// unresolved point or frame even when a different point has the same coordinates.
pub(super) fn check_lift(
    plane: SketchEntityHandle,
    point: SketchEntityHandle,
    expected: &[Real; 3],
    report: &SketchWorkplanePointLiftReport,
) {
    assert_eq!((report.workplane, report.point), (plane, point));
    assert!(
        report.status.is_certified(),
        "uncertified lift: {:?}",
        report.status
    );
    assert_eq!(report.lifted_coordinates.as_ref(), Some(expected));
}

/// Keep the timed workload fixed even if a builder drops a fixture or revises
/// its own expected count. The entity-only case has no proof obligations.
pub(super) fn check_catalog(fixtures: &[SketchCompatibilityFixture]) {
    use SketchCompatibilityFixtureKind::*;
    let expected = [
        ("entity_coverage", EntityCoverage, 0),
        ("constraint_coverage_2d", ConstraintCoverage2D, 7),
        ("free_3d_point_coincidence", Free3DPointCoincidence, 3),
        ("workplane_symmetry_3d", WorkplaneSymmetry3D, 5),
        ("arc_line_tangent_2d", ArcLineTangent2D, 6),
        ("oriented_angle_2d", OrientedAngle2D, 2),
    ];
    assert_eq!(fixtures.len(), expected.len(), "incomplete sketch catalog");
    for (fixture, entry) in fixtures.iter().zip(expected) {
        assert_eq!(
            (fixture.name, fixture.kind, fixture.expected_generated_rows),
            entry
        );
    }
}

/// Require the complete active replay for each built-in fixture. The general
/// replay API also supports edited sketches with deliberately inactive rows.
pub(super) fn check_replay(
    fixture: &SketchCompatibilityFixture,
    report: &SketchCompatibilityReplayReport,
) {
    assert_eq!((report.name, report.kind), (fixture.name, fixture.kind));
    assert_eq!(
        report.certification.rows.len(),
        fixture.expected_generated_rows,
        "{}",
        fixture.name
    );
    assert!(
        report.is_certified_fixture(fixture.expected_generated_rows),
        "{}: uncertified sketch replay",
        fixture.name
    );
}
