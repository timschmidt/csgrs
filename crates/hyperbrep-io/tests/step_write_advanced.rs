//! Public advanced STEP export fixtures covering exact charts, composition and typed refusals.

use hyperbrep::{OperationContext, Real, WorkBudget, builder};
use hyperbrep_io::step::{
    ImportLimits, StepBody, StepFile, StepReadOptions, StepWriteOptions, write_advanced,
};

/// Shared graph, chart and Boolean acceptance cases used by the advanced writer fixtures.
#[allow(dead_code)]
#[path = "support/analytic_export.rs"]
mod analytic;

/// Exercise native analytic scaling through export in exact units and selected reimport.
#[test]
fn native_analytic_scaling_exports_and_reimports_in_exact_units() {
    analytic::scaled_units();
}

/// Check unwrapped closed and partial circle intervals, reversal and supplied pcurve maps.
#[test]
fn closed_partial_reversed_and_supplied_pcurves_keep_exact_maps() {
    analytic::imported_circles();
}
/// Verify source correspondence after frame changes, subdivision and reflection.
#[test]
fn oblique_and_radical_frames_survive_subdivision_translation_and_reflection() {
    analytic::frames_and_edits();
}
/// Check bounds, explicit oriented edge uses and charts on sheared planar faces with holes.
#[test]
fn planar_holes_and_sheared_charts_preserve_explicit_topology() {
    analytic::planar_holes();
}
/// Check separate solid occurrences and nearby features across exact output unit conversion.
#[test]
fn output_units_occurrences_and_near_coincidence_remain_exact() {
    analytic::units_and_occurrences();
}
/// Use reimported results for Boolean composition, canonical empty results and recovery.
#[test]
fn construction_export_reimport_boolean_empty_and_recovery_compose() {
    analytic::composition();
}
/// Require typed refusals for unsupported carriers and values outside the writer’s encoding domain.
#[test]
fn unsupported_and_nonrepresentable_geometry_fails_without_partial_output() {
    analytic::failures_and_recovery();
}
/// Check inclusive entity, output and directed-use limits and deterministic retry.
#[test]
fn inclusive_output_limits_are_typed_and_retryable() {
    analytic::limits();
}

/// Verify the reconstructed cylindrical solid has volume 175π and deterministic native replay.
#[test]
fn exact_cylinder_exports_reimports_and_remains_consumable() {
    let context = OperationContext::strict(WorkBudget {
        refinements: 10_000,
        promotions: 1000,
    });
    let source = builder::cylinder(Real::from(5), Real::from(7)).unwrap();
    let output = write_advanced(
        &[StepBody {
            solid: source.bodies().next().unwrap(),
            name: "native cylinder",
        }],
        &StepWriteOptions::new("cylinder.step", "2026-10-16T00:00:00"),
        &context,
    )
    .result
    .unwrap()
    .unwrap();
    let file = StepFile::read(output.text().as_bytes(), &StepReadOptions::default()).unwrap();
    let imported = file
        .import_representation(output.representation(), &ImportLimits::default(), &context)
        .result
        .unwrap()
        .unwrap();
    assert_eq!(imported.bodies().len(), 1);
    assert_eq!(
        (imported.bodies()[0].solid().volume().unwrap() - Real::from(175) * Real::pi())
            .exact_rational_normal_form(),
        Some(hyperreal::Rational::zero())
    );
    let native = imported.bodies()[0].model().to_json().unwrap();
    let replay = hyperbrep::RawModel::from_json(&native, &hyperbrep::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(replay.to_json().unwrap(), native);
}
