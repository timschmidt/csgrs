//! Hyper-authored examples of the public sketch entity and constraint vocabulary.
//!
//! Each catalog entry builds a retained sketch. Replay lowers its constraints and checks the
//! initial scalar bindings. The entity-only entry has no residuals. Its replay checks the
//! empty row set, while geometry assertions belong to the carrier-specific tests.

use crate::certification::{CandidateCertificationReport, certify_candidate};
use crate::eval::context_from_problem;
use crate::sketch::{
    SketchArcEndpoint, SketchEntityKind, SketchGeneratedRowStatus, SketchLineEndpoint,
    SketchLoweringReport, SketchSolveProblem, SketchTangentOrientation,
};
use crate::sketch_builders::{angle, distance, incidence, orientation, symmetry, tangency};

/// Catalog discriminator retained in replay reports so consumers can identify
/// which sketch construction produced the rows.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchCompatibilityFixtureKind {
    /// Retains every currently modeled public entity carrier without requiring
    /// residual rows.
    EntityCoverage,
    /// Combines planar point coincidence, distance, horizontal, vertical and point-on-circle rows.
    ConstraintCoverage2D,
    /// Covers free-3D point coincidence lowering and exact replay.
    Free3DPointCoincidence,
    /// Covers retained 3D workplane symmetry lowering and exact replay.
    WorkplaneSymmetry3D,
    /// Covers retained 2D arc-line tangent endpoint/orientation lowering.
    ArcLineTangent2D,
    /// Covers retained oriented 2D angle branch lowering.
    OrientedAngle2D,
}

/// An authored sketch and the expected size of its lowering. The built-in
/// catalog uses Hyper-authored data and records its origin in `source`.
#[derive(Clone, Debug)]
pub struct SketchCompatibilityFixture {
    /// Stable fixture name.
    pub name: &'static str,
    /// Construction exercised by this entry.
    pub kind: SketchCompatibilityFixtureKind,
    /// Human-readable source/reference label.
    pub source: &'static str,
    /// Sketch model built through public APIs.
    pub sketch: SketchSolveProblem,
    /// Expected number of generated rows, including inactive ones. One sketch
    /// constraint can contribute several rows.
    pub expected_generated_rows: usize,
}

/// Lowering and candidate evidence for one fixture at its initial parameter values.
#[derive(Clone, Debug)]
pub struct SketchCompatibilityReplayReport {
    /// Stable label copied from the input fixture.
    pub name: &'static str,
    /// Catalog discriminator copied from the input fixture.
    pub kind: SketchCompatibilityFixtureKind,
    /// Generated solver problem and the source mapping or diagnostic for each attempted row.
    pub lowering: SketchLoweringReport,
    /// Per-active-row results, including violations, bounded unknowns and evaluation failures.
    pub certification: CandidateCertificationReport,
}

impl SketchCompatibilityReplayReport {
    /// Check generated row indices against the lowered problem and match each active
    /// constraint, in source order, to a satisfied replay row with its label and kind.
    /// A nonempty fixture requires at least one active proof. The entity-only fixture
    /// accepts an empty lowering and replay with zero counts. Each proof needs its
    /// signed residual and a verdict consistent with its relation and recorded sign. After
    /// changing expressions or candidate bindings, replay the fixture to obtain fresh proofs.
    pub fn is_certified_fixture(&self, expected_generated_rows: usize) -> bool {
        let constraints = &self.lowering.problem.constraints;
        if self.lowering.rows.len() != expected_generated_rows
            || constraints.len() != expected_generated_rows
            || (expected_generated_rows > 0 && self.certification.rows.is_empty())
            || !self.certification.satisfaction_counts_match()
        {
            return false;
        }
        let mut proofs = self.certification.rows.iter();
        for (index, (row, constraint)) in self.lowering.rows.iter().zip(constraints).enumerate() {
            if row.status != SketchGeneratedRowStatus::Generated
                || row.residual_index != Some(index)
                || row.name != constraint.name
            {
                return false;
            }
            if constraint.active
                && !proofs.next().is_some_and(|proof| {
                    proof.constraint_index == index
                        && proof.name.as_ref() == constraint.name
                        && proof.kind == constraint.kind
                        && proof.certified_satisfaction() == Some(true)
                })
            {
                return false;
            }
        }
        proofs.next().is_none()
    }
}

/// Construct fresh, independently editable copies of the six built-in sketches.
pub fn sketch_compatibility_fixtures() -> Vec<SketchCompatibilityFixture> {
    vec![
        entity_coverage_fixture(),
        constraint_coverage_2d_fixture(),
        free_3d_point_coincidence_fixture(),
        workplane_symmetry_3d_fixture(),
        arc_line_tangent_2d_fixture(),
        oriented_angle_2d_fixture(),
    ]
}

/// Lower the sketch and replay its initial bindings with [`certify_candidate`].
/// The report retains failed and undecided rows. Use
/// [`SketchCompatibilityReplayReport::is_certified_fixture`] with the expected count
/// to check acceptance.
pub fn replay_sketch_compatibility_fixture(
    fixture: &SketchCompatibilityFixture,
) -> SketchCompatibilityReplayReport {
    let lowering = fixture.sketch.lower_to_problem();
    let certification = {
        let analysis = lowering.problem.analyze();
        let context = context_from_problem(&lowering.problem);
        certify_candidate(&analysis, &context)
    };
    SketchCompatibilityReplayReport {
        name: fixture.name,
        kind: fixture.kind,
        lowering,
        certification,
    }
}

/// Retain one of every entity kind in an unconstrained sketch, including both spatial curves.
fn entity_coverage_fixture() -> SketchCompatibilityFixture {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", 0.into(), 0.into(), 0.into());
    let normal = sketch.add_normal3d("normal", 1.into(), 0.into(), 0.into(), 0.into());
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let p0 = sketch.add_point2d("p0", 0.into(), 0.into());
    let p1 = sketch.add_point2d("p1", 1.into(), 0.into());
    let p2 = sketch.add_point2d("p2", 2.into(), 1.into());
    let p3 = sketch.add_point2d("p3", 3.into(), 1.into());
    let radius = sketch.add_distance("radius", 1.into());
    let line = sketch.add_line_segment2("line", p0, p1);
    let circle = sketch.add_circle2("circle", p0, radius);
    let arc_end = sketch.add_point2d("arc end", 0.into(), 1.into());
    let arc = sketch.add_arc_of_circle2("arc", p0, p1, arc_end, radius);
    let cubic = sketch.add_cubic2("cubic", p0, p1, p2, p3);
    let normal2 = sketch.add_normal2d("direction", 1.into(), 0.into());
    let a = sketch.add_point3d("a", 1.into(), 0.into(), 0.into());
    let b = sketch.add_point3d("b", 1.into(), 1.into(), 0.into());
    let c = sketch.add_point3d("c", 1.into(), 1.into(), 1.into());
    sketch.add_line_segment3("spatial line", origin, c);
    sketch.add_cubic3("spatial cubic", origin, a, b, c);

    debug_assert!(matches!(
        &sketch.entities()[workplane.0 as usize].kind,
        SketchEntityKind::Workplane(_)
    ));
    debug_assert!(matches!(
        &sketch.entities()[line.0 as usize].kind,
        SketchEntityKind::LineSegment2(_)
    ));
    debug_assert!(matches!(
        &sketch.entities()[circle.0 as usize].kind,
        SketchEntityKind::Circle2(_)
    ));
    debug_assert!(matches!(
        &sketch.entities()[arc.0 as usize].kind,
        SketchEntityKind::ArcOfCircle2(_)
    ));
    debug_assert!(matches!(
        &sketch.entities()[cubic.0 as usize].kind,
        SketchEntityKind::Cubic2(_)
    ));
    debug_assert!(matches!(
        &sketch.entities()[normal2.0 as usize].kind,
        SketchEntityKind::Normal2D(_)
    ));

    SketchCompatibilityFixture {
        name: "entity_coverage",
        kind: SketchCompatibilityFixtureKind::EntityCoverage,
        source: "Hyper-authored SolveSpaceLib public entity vocabulary fixture",
        sketch,
        expected_generated_rows: 0,
    }
}

/// Build a radius-five circle, two perpendicular axis segments and five satisfied constraints.
fn constraint_coverage_2d_fixture() -> SketchCompatibilityFixture {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", 0.into(), 0.into());
    let on_x = sketch.add_point2d("on_x", 5.into(), 0.into());
    let on_y = sketch.add_point2d("on_y", 0.into(), 5.into());
    let radius = sketch.add_distance("five", 5.into());
    let horizontal = sketch.add_line_segment2("horizontal", origin, on_x);
    let vertical = sketch.add_line_segment2("vertical", origin, on_y);
    let circle = sketch.add_circle2("circle", origin, radius);

    incidence::points_coincident(&mut sketch, "origin coincident", origin, origin);
    distance::point_point_distance(&mut sketch, "horizontal length", origin, on_x, radius);
    orientation::horizontal(&mut sketch, "horizontal line", horizontal);
    orientation::vertical(&mut sketch, "vertical line", vertical);
    incidence::point_on_circle(&mut sketch, "point on circle", on_x, circle);

    SketchCompatibilityFixture {
        name: "constraint_coverage_2d",
        kind: SketchCompatibilityFixtureKind::ConstraintCoverage2D,
        source: "Hyper-authored 2D SolveSpace-style constraint fixture",
        sketch,
        expected_generated_rows: 7,
    }
}

/// Require three coordinate equalities between separately authored points at (1, 2, 3).
fn free_3d_point_coincidence_fixture() -> SketchCompatibilityFixture {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point3d("a", 1.into(), 2.into(), 3.into());
    let b = sketch.add_point3d("b", 1.into(), 2.into(), 3.into());
    incidence::points_coincident(&mut sketch, "free 3d coincidence", a, b);

    SketchCompatibilityFixture {
        name: "free_3d_point_coincidence",
        kind: SketchCompatibilityFixtureKind::Free3DPointCoincidence,
        source: "Hyper-authored free-3D point coincidence fixture",
        sketch,
        expected_generated_rows: 3,
    }
}

/// Reflect two spatial points at opposite heights across the identity XY workplane.
fn workplane_symmetry_3d_fixture() -> SketchCompatibilityFixture {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", 0.into(), 0.into(), 0.into());
    let normal = sketch.add_normal3d("normal", 1.into(), 0.into(), 0.into(), 0.into());
    let workplane = sketch.add_workplane("xy", origin, normal);
    let top = sketch.add_point3d("top", 2.into(), 3.into(), 5.into());
    let bottom = sketch.add_point3d("bottom", 2.into(), 3.into(), (-5).into());
    symmetry::symmetric_workplane3(&mut sketch, "xy workplane symmetry", top, bottom, workplane);

    SketchCompatibilityFixture {
        name: "workplane_symmetry_3d",
        kind: SketchCompatibilityFixtureKind::WorkplaneSymmetry3D,
        source: "Hyper-authored 3D workplane symmetry fixture",
        sketch,
        expected_generated_rows: 5,
    }
}

/// Select the start of the radius-five arc and the upward line tangent for counterclockwise contact.
fn arc_line_tangent_2d_fixture() -> SketchCompatibilityFixture {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", 0.into(), 0.into());
    let start = sketch.add_point2d("start", 5.into(), 0.into());
    let end = sketch.add_point2d("end", 0.into(), 5.into());
    let radius = sketch.add_distance("radius", 5.into());
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let tangent_end = sketch.add_point2d("tangent_end", 5.into(), 3.into());
    let tangent = sketch.add_line_segment2("tangent", start, tangent_end);
    tangency::arc_line_tangent2(
        &mut sketch,
        "arc line tangent",
        arc,
        SketchArcEndpoint::Start,
        tangent,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::CounterClockwise,
    );

    SketchCompatibilityFixture {
        name: "arc_line_tangent_2d",
        kind: SketchCompatibilityFixtureKind::ArcLineTangent2D,
        source: "Hyper-authored 2D arc-line tangent fixture",
        sketch,
        expected_generated_rows: 6,
    }
}

/// Compare two translated positive quarter turns with unequal segment lengths.
fn oriented_angle_2d_fixture() -> SketchCompatibilityFixture {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", 0.into(), 0.into());
    let x = sketch.add_point2d("x", 4.into(), 0.into());
    let y = sketch.add_point2d("y", 0.into(), 4.into());
    let shifted_origin = sketch.add_point2d("shifted_origin", 7.into(), 3.into());
    let shifted_x = sketch.add_point2d("shifted_x", 13.into(), 3.into());
    let shifted_y = sketch.add_point2d("shifted_y", 7.into(), 9.into());
    let first_a = sketch.add_line_segment2("first_a", origin, x);
    let first_b = sketch.add_line_segment2("first_b", origin, y);
    let second_a = sketch.add_line_segment2("second_a", shifted_origin, shifted_x);
    let second_b = sketch.add_line_segment2("second_b", shifted_origin, shifted_y);
    angle::equal_oriented_angle_lines2(
        &mut sketch,
        "oriented angle",
        first_a,
        first_b,
        second_a,
        second_b,
    );

    SketchCompatibilityFixture {
        name: "oriented_angle_2d",
        kind: SketchCompatibilityFixtureKind::OrientedAngle2D,
        source: "Hyper-authored 2D oriented angle fixture",
        sketch,
        expected_generated_rows: 2,
    }
}
