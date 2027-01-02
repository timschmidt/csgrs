//! Follow a completed planar construction into finite profiles, triangles
//! and a unit extrusion. The session accumulates predicate certainty.
//! Neither finite coordinates nor mesh validation prove curve fidelity.

use crate::{checked_mesh, validate_triangle_mesh};
use csgrs::{
    Csg, GeometryCertainty, GeometryContext, GeometryOutcome, curve, errors::ValidationError,
};
use hypercurve::CurveRegion2;
use hyperlattice::Real;
use hypermesh::TriangleMesh;

/// Check every projected coordinate, including holes. Projection errors
/// on nonempty curves do not suppress the independent mesh queries.
fn check_projection(region: &CurveRegion2, session: &Csg) {
    let result = curve::finite_profiles(region, session.context());
    if region.is_empty() {
        assert!(session.record(result.expect("empty projection")).is_empty());
        return;
    }
    let Ok(outcome) = result else { return };
    let profiles = session.record(outcome);
    for ring in profiles.iter().flat_map(|profile| {
        std::iter::once(profile.material().points())
            .chain(profile.holes().iter().map(|hole| hole.points()))
    }) {
        for point in ring {
            assert!(point[0].is_finite());
            assert!(point[1].is_finite());
        }
    }
}

/// Require empty buffers on an empty region. A nonempty source can fail
/// profile admission or meshing. Check successful triangles in the XY
/// plane without requiring a closed solid or inferring set equality.
pub fn check_triangulation(region: &CurveRegion2, session: &Csg) {
    let result = curve::triangulate(region, session.context());
    let outcome = match result {
        Err(_) if !region.is_empty() => return,
        other => other.expect("empty triangulation"),
    };
    let mesh = checked_mesh(outcome, session);
    if region.is_empty() {
        assert!(mesh.positions.is_empty() && mesh.triangles.is_empty());
    }
    validate_triangle_mesh(&mesh, false);
    for point in mesh.positions.iter() {
        assert_eq!(point.z, Real::zero());
    }
}

/// Record the source receipt and exercise each consumer on the native
/// region. A nonempty input can decline extrusion, returning `None`.
/// An empty one must reject zero height and yield a canonical empty mesh
/// at unit height. Return the extrusion so tests can reuse it. The session
/// keeps earlier qualifications separate from local mesh history.
pub fn check_region(
    source: GeometryOutcome<CurveRegion2>,
    session: &Csg,
) -> Option<TriangleMesh> {
    let context = session.context();
    let region = session.record(source);
    check_projection(&region, session);
    check_triangulation(&region, session);
    if context == GeometryContext::STRICT {
        assert_eq!(session.certainty(), GeometryCertainty::Certified);
    }
    if region.is_empty() {
        assert_eq!(
            curve::try_extrude(&region, Real::zero(), context).unwrap_err(),
            ValidationError::ZeroParameter {
                name: "extrusion direction Z component"
            }
        );
    }
    let result = curve::try_extrude(&region, Real::one(), context);
    let outcome = match result {
        Err(_) if !region.is_empty() => return None,
        other => other.expect("unit extrusion of an empty region"),
    };
    let mesh = checked_mesh(outcome, session);
    if region.is_empty() {
        assert!(mesh.positions.is_empty() && mesh.triangles.is_empty());
    } else {
        assert!(!mesh.triangles.is_empty());
    }
    validate_triangle_mesh(&mesh, true);
    Some(mesh)
}

/// Catalog tags 0 and 31 with a zero first dimension previously bypassed
/// extrusion. Reuse the empty solid in union, then repeat with a Boolean
/// empty result and a positive rectangle as a control.
#[test]
fn empty_profiles_reach_the_solid_consumer() {
    use csgrs::solid;
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let session = Csg::new(context);
        let rectangle = curve::rectangle(1, 2, context).unwrap();
        let removed = curve::boolean(
            &rectangle.value,
            &rectangle.value,
            hypercurve::BooleanOp::Difference,
            context,
        )
        .unwrap();
        let prism = check_region(rectangle, &session).unwrap();
        assert!(!prism.triangles.is_empty());
        for empty in [curve::rectangle(0, 2, context).unwrap(), removed] {
            assert!(empty.value.is_empty());
            let mesh = check_region(empty, &session).unwrap();
            let restored = checked_mesh(
                solid::boolean_with_context(
                    &mesh,
                    &prism,
                    hypermesh::BooleanOp::Union,
                    context,
                )
                .unwrap(),
                &session,
            );
            // Regularization can renumber the vertices and rotate a face.
            crate::downstream_workloads::assert_certified_paired_edges(
                &restored,
                "empty union",
            );
            crate::downstream_workloads::assert_exact_profile(&restored, "empty union");
            assert_eq!(
                crate::downstream_workloads::six_volume(&restored),
                Real::from(12)
            );
            assert!(crate::downstream_workloads::same_triangle_rows(
                &prism, &restored
            ));
        }
        assert_eq!(session.certainty(), GeometryCertainty::Certified);
    }
}

/// The terminal is needed to select zero width. Later certified work on
/// the empty region must not upgrade that decision or seed strict reuse.
#[test]
fn empty_consumers_retain_the_constructor_receipt() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let zero =
        crate::uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
    let session = Csg::new(GeometryContext::APPROXIMATE_512);
    let source = curve::rectangle(zero.clone(), 2, session.context()).unwrap();
    assert!(source.value.is_empty());
    assert_eq!(source.certainty, GeometryCertainty::Approximate512Consumed);
    let mesh = check_region(source, &session).unwrap();
    assert!(mesh.positions.is_empty() && mesh.triangles.is_empty());
    assert_eq!(session.certainty(), GeometryCertainty::Approximate512Consumed);
    assert!(curve::rectangle(zero, 2, GeometryContext::STRICT).is_err());
}
