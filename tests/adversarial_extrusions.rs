//! Fixed rectangular extrusion, segmented revolution, straight sweep and triangular loft witnesses.
//! Native face and edge checks concern the resulting meshes, not analytic-source fidelity.

use csgrs::{GeometryCertainty, GeometryContext, curve, errors::ValidationError, solid};
use hyperlattice::{Point3, Real, Vector3};
use hyperlimit::PredicatePolicy;
use hypermesh::MeshContext;

/// Strict policy shared by the post-construction face and edge predicates.
const CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::STRICT);

/// Requires unique nondegenerate faces and one oppositely directed pair per geometric edge.
/// Short-circuits on the first false predicate and panics on undecided/errors.
/// Despite its name, this does not inspect vertex links, self-intersection or source fidelity.
fn is_exact_solid(mesh: &hypermesh::TriangleMesh) -> bool {
    mesh.has_unique_nondegenerate_triangles(&CONTEXT)
        .expect("strict mesh predicate")
        .into_value()
        && mesh
            .has_paired_geometric_edges(&CONTEXT)
            .expect("strict mesh predicate")
            .into_value()
}

/// Imports the exact binary value of a finite fixture float, panicking otherwise.
fn r(value: f64) -> Real {
    Real::try_from(value).expect("test values must be finite")
}

/// Builds a native point from three independently exact finite-float imports.
fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

/// Reject zero Z before the empty-source shortcut. A downward oblique
/// displacement of the rectangle must retain all eight exact prism corners.
#[test]
fn rectangular_extrusion_distinguishes_invalid_empty_and_nonempty() {
    let rectangle = curve::rectangle(r(2.0), r(1.0), GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    let empty = curve::empty();
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for source in [&rectangle, &empty] {
            for result in [
                curve::try_extrude(source, Real::zero(), context),
                curve::try_extrude_vector(
                    source,
                    Vector3::from_xyz(r(1.0), r(-1.0), Real::zero()),
                    context,
                ),
            ] {
                assert_eq!(
                    result.unwrap_err(),
                    ValidationError::ZeroParameter {
                        name: "extrusion direction Z component"
                    }
                );
            }
        }
        let direction = Vector3::from_xyz(r(1.0), r(-1.0), r(-1.0));
        let collapsed = curve::try_extrude_vector(&empty, direction.clone(), context).unwrap();
        assert_eq!(collapsed.certainty, GeometryCertainty::Certified);
        assert_eq!(collapsed.value, solid::empty());
        let prism = curve::try_extrude_vector(&rectangle, direction, context).unwrap();
        assert_eq!(prism.certainty, GeometryCertainty::Certified);
        assert!(is_exact_solid(&prism.value));
        assert!(!prism.value.triangles.is_empty());
        for corner in [
            p3(0.0, 0.0, 0.0),
            p3(2.0, 0.0, 0.0),
            p3(2.0, 1.0, 0.0),
            p3(0.0, 1.0, 0.0),
            p3(1.0, -1.0, -1.0),
            p3(3.0, -1.0, -1.0),
            p3(3.0, 0.0, -1.0),
            p3(1.0, 0.0, -1.0),
        ] {
            assert!(prism.value.positions.contains(&corner));
        }
    }
}

#[test]
/// Checks nonempty validated meshes from a 270-degree/24-step square revolution,
/// a two-point straight square sweep and a loft between two corresponding triangles.
/// Local construction receipts are extracted without separate certainty assertions.
fn loft_revolve_and_sweep_accept_native_hyperreal_geometry() {
    let revolved = curve::revolve(
        &curve::square(r(1.0), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture"),
        r(270.0),
        24,
        GeometryContext::STRICT,
    )
    .expect("revolve")
    .into_value();
    assert!(!revolved.triangles.is_empty());
    assert!(is_exact_solid(&revolved));

    let path = vec![p3(0.0, 0.0, 0.0), p3(0.0, 0.0, 0.9)];
    let swept = curve::try_sweep(
        &curve::square(r(0.08), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture"),
        &path,
        GeometryContext::STRICT,
    )
    .expect("sweep")
    .into_value();
    assert!(!swept.triangles.is_empty());
    assert!(is_exact_solid(&swept));

    let bottom = vec![p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(0.0, 1.0, 0.0)];
    let top = vec![p3(0.0, 0.0, 0.5), p3(0.8, 0.0, 0.5), p3(0.0, 0.8, 0.5)];
    let lofted = solid::loft(&[bottom, top]).expect("loft");
    assert!(!lofted.triangles.is_empty());
    assert!(is_exact_solid(&lofted));
}
