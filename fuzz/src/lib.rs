//! Fixtures and assertions shared by the root fuzz binaries. The checks
//! inspect completed results. Source fidelity and the completeness of
//! operations that decline require separate evidence.

pub mod export;
pub mod input;
pub mod program;

use csgrs::{GeometryCertainty, GeometryContext, GeometryOutcome};
use hyperlattice::Real;
use hyperlimit::PredicatePolicy;
use hypermesh::{MeshCertainty, MeshContext, TriangleMesh};

/// Fixed strict policy for geometric uniqueness and optional edge-pairing checks.
const MESH_CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::STRICT);

/// Asserts valid indices, finite exact coordinates and unique nondegenerate triangles.
/// With `require_closed_solid`, additionally checks exact geometric edge pairing
/// for nonempty triangle lists; empty output skips that check. Native errors,
/// including undecided validation, panic through `expect`. Require certified local receipts.
/// These checks do not establish intended volume, global non-self-intersection,
/// analytic fidelity or the full regularized-set semantics of a Boolean result.
pub fn validate_triangle_mesh(mesh: &TriangleMesh, require_closed_solid: bool) {
    assert_mesh_rows(mesh);
    let unique = mesh
        .has_unique_nondegenerate_triangles(&MESH_CONTEXT)
        .expect("strict exact triangle validation must decide");
    assert_eq!(unique.certainty, MeshCertainty::Certified);
    assert!(
        unique.value,
        "mesh materialized duplicate or degenerate exact triangle geometry"
    );
    if require_closed_solid && !mesh.triangles.is_empty() {
        let closed = mesh
            .has_paired_geometric_edges(&MESH_CONTEXT)
            .expect("strict geometric edge pairing must decide");
        assert_eq!(closed.certainty, MeshCertainty::Certified);
        assert!(
            closed.value,
            "solid constructor produced invalid faces or unpaired geometric edges"
        );
    }
}

/// Check index addressability and the native finite-coordinate contract.
/// Real's finiteness query is structural and does not force scalar evaluation.
pub fn assert_mesh_rows(mesh: &TriangleMesh) {
    for triangle in mesh.triangles.iter() {
        assert!(
            triangle
                .indices()
                .into_iter()
                .all(|i| i < mesh.positions.len())
        );
    }
    for position in mesh.positions.iter() {
        assert!(position.x.is_finite());
        assert!(position.y.is_finite());
        assert!(position.z.is_finite());
    }
}

/// Require certified local decisions under strict policy. Under either policy
/// a consumed terminal must appear in the mesh history. A certified local
/// result may still carry earlier qualifications or sampled geometry.
pub fn checked_mesh(
    outcome: GeometryOutcome<TriangleMesh>,
    context: GeometryContext,
) -> TriangleMesh {
    if context == GeometryContext::STRICT {
        assert_eq!(outcome.certainty, GeometryCertainty::Certified);
    }
    if outcome.certainty == GeometryCertainty::Approximate512Consumed {
        assert!(
            outcome
                .value
                .construction_evidence()
                .approximate_512_consumed()
        );
    }
    outcome.value
}

/// Inspect a completed planar triangulation, including the empty case. The
/// strict triangle checks cover local geometry only. They cannot prove that
/// projected chords represent the original region without loss.
pub fn check_triangulation(outcome: GeometryOutcome<TriangleMesh>, context: GeometryContext) {
    let mesh = checked_mesh(outcome, context);
    validate_triangle_mesh(&mesh, false);
    for point in mesh.positions.iter() {
        assert_eq!(point.z, Real::zero());
    }
}

/// Build the second Boolean operand from a positive rational width and
/// height. Its footprint spans the width and half that width. This fixture
/// must produce a certified nonempty prism, including at the decoder floor.
pub fn rectangular_prism(width: Real, height: Real) -> TriangleMesh {
    let depth = (width.clone() / Real::from(2_u8)).expect("two is nonzero");
    let footprint = csgrs::curve::rectangle(width, depth, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("positive rectangle");
    let context = GeometryContext::STRICT;
    let prism = csgrs::curve::try_extrude(&footprint, height, context)
        .expect("positive rectangular extrusion");
    let mesh = checked_mesh(prism, context);
    assert!(!mesh.triangles.is_empty());
    mesh
}

/// A zero numerator is raised to one millionth before either dimension
/// reaches the constructor. Even the half-width must survive exactly.
#[test]
fn smallest_boolean_prism_keeps_all_eight_corners() {
    use hyperlattice::Point3;
    let size = (Real::one() / Real::from(1_000_000_u64)).unwrap();
    let depth = (Real::one() / Real::from(2_000_000_u64)).unwrap();
    let mesh = rectangular_prism(size.clone(), size.clone());
    validate_triangle_mesh(&mesh, true);
    for x in [Real::zero(), size.clone()] {
        for y in [Real::zero(), depth.clone()] {
            for z in [Real::zero(), size.clone()] {
                assert!(mesh.positions.contains(&Point3::new(x.clone(), y.clone(), z)));
            }
        }
    }
}
