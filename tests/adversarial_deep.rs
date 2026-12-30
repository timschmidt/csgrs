//! Short transform/Boolean and sampled-profile/extrusion composition regressions.
//! Assertions establish nonemptiness and, for the box chain, positive X extent.

use csgrs::{
    curve,
    solid::{self, SolidExt},
};
use hyperlattice::Real;
use hyperlimit::PredicatePolicy;

/// Imports a finite fixture float as its exact binary value, panicking on invalid input.
fn r(value: f64) -> Real {
    Real::try_from(value).expect("test values must be finite")
}

#[test]
/// Accumulates three translated, quarter-turn box copies and checks nonempty output with X extent.
/// The fixed three-step case supplies neither a general depth bound nor an independent set oracle.
fn repeated_boolean_and_transform_sequence_stays_nonempty() {
    let base = solid::center(&solid::cube(r(1.0)).expect("valid primitive fixture"))
        .expect("valid modeling fixture");
    let mut acc = base.clone();

    for i in 0..3 {
        let shift = r(i as f64) * r(0.18);
        let part = solid::rotate(
            &base
                .translated(shift, r(0.0), r(0.0))
                .expect("valid transform fixture"),
            r(0.0),
            r(90.0) * r(i as f64),
            r(0.0),
        )
        .expect("valid transform fixture");
        acc = acc.try_union(&part).expect("certified union");
    }

    assert!(!acc.triangles.is_empty());
    let bounds = solid::bounding_box(&acc)
        .expect("decidable fixture bounds")
        .expect("nonempty fixture");
    assert_eq!(
        hyperlimit::compare_reals(&bounds.maxs.x, &bounds.mins.x, PredicatePolicy::STRICT)
            .value(),
        Some(std::cmp::Ordering::Greater)
    );
}

#[test]
/// Consumes the union of a rectangle and translated 32-chord circle in a strict extrusion.
/// Requires nonempty triangles; the circle is a sampled polygon, not an analytic disk.
fn native_curve_boolean_outputs_can_be_extruded() {
    let left = curve::rectangle(r(2.0), r(1.0), csgrs::GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid planar fixture");
    let right = curve::transformed(
        &curve::circle(r(0.75), 32, csgrs::GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture"),
        &hyperlattice::Matrix4::affine_translation([r(1.0), r(0.5), r(0.0)]),
        csgrs::GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified)
    .expect("valid planar transform fixture");
    let region = left
        .boolean_region(&right, hypercurve::BooleanOp::Union)
        .expect("curve union");
    let mesh = curve::try_extrude(&region, r(0.4), csgrs::GeometryContext::STRICT)
        .expect("extrude")
        .into_value();

    assert!(!mesh.triangles.is_empty());
}
