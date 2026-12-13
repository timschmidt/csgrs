//! Mass, inertia, orientation and density admission through the public physics API.

use hyperphysics::{
    BodyId, BodyKind, ClosedTriangleMesh3, ExactBody3, ExactFixture3, ExactMaterial, FixtureId,
    MaterialId, PhysicsError, PhysicsShape3, Real, Triangle3, Vector3,
};
use hyperreal::Rational;
use proptest::prelude::*;

/// Exact signed integer for scalar fixture quantities.
fn r(value: i32) -> Real {
    value.into()
}

/// Exact fraction with a nonzero fixture denominator.
fn q(numerator: i64, denominator: u64) -> Real {
    Real::new(Rational::fraction(numerator, denominator).unwrap())
}

#[path = "support/tetrahedron.rs"]
mod tetrahedron;
use tetrahedron::{tetra_mesh, v};

#[test]
/// Compare unit simplex moments, centroid and orientation with closed-form rationals.
fn tetrahedron_mass_properties_are_exact_rationals() {
    let report = tetra_mesh(1).uniform_density_mass_properties(r(1)).unwrap();

    assert_eq!(report.volume, q(1, 6));
    assert_eq!(report.mass, q(1, 6));
    assert_eq!(
        report.center_of_mass,
        Vector3::new([q(1, 4), q(1, 4), q(1, 4)])
    );
    assert_eq!(report.inertia_about_origin.xx, q(1, 30));
    assert_eq!(report.inertia_about_origin.yy, q(1, 30));
    assert_eq!(report.inertia_about_origin.zz, q(1, 30));
    assert_eq!(report.inertia_about_origin.xy, q(-1, 120));
    assert_eq!(report.inertia_about_center_of_mass.xx, q(1, 80));
    assert_eq!(report.inertia_about_center_of_mass.xy, q(1, 480));
    assert_eq!(report.certificate.triangle_count, 4);
    assert_eq!(
        report.certificate.construction,
        hypermesh::ConstructionEvidence::UNTRACKED
    );
    assert!(!report.certificate.orientation_was_negative);
}

#[test]
/// Reverse all faces and verify oriented volume, physical mass and the normalized centroid.
fn inward_orientation_is_reported_but_volume_stays_physical() {
    let o = v(0, 0, 0);
    let x = v(1, 0, 0);
    let y = v(0, 1, 0);
    let z = v(0, 0, 1);
    let inward = ClosedTriangleMesh3::new(vec![
        Triangle3::new([o.clone(), y.clone(), z.clone()]),
        Triangle3::new([o.clone(), z.clone(), x.clone()]),
        Triangle3::new([o, x.clone(), y.clone()]),
        Triangle3::new([x, z, y]),
    ])
    .unwrap();

    let report = inward.uniform_density_mass_properties(r(2)).unwrap();

    assert_eq!(report.signed_volume, q(-1, 6));
    assert_eq!(report.volume, q(1, 6));
    assert_eq!(report.mass, q(1, 3));
    assert_eq!(
        report.center_of_mass,
        Vector3::new([q(1, 4), q(1, 4), q(1, 4)])
    );
    assert!(report.certificate.orientation_was_negative);
}

#[test]
/// Check certified zero density and an identically zero signed volume as separate failures.
fn invalid_density_and_zero_volume_are_rejected() {
    assert_eq!(
        ExactMaterial::new(MaterialId::new("bad").unwrap(), "bad", r(0)).unwrap_err(),
        PhysicsError::NonPositiveDensity
    );

    let flat = ClosedTriangleMesh3::new(vec![Triangle3::new([v(0, 0, 0), v(1, 0, 0), v(0, 1, 0)])])
        .unwrap();
    assert_eq!(
        flat.uniform_density_mass_properties(r(1)).unwrap_err(),
        PhysicsError::ZeroVolume
    );
}

/// A positive perturbation of the sine addition identity lies below the strict
/// sign refinement floor. All density consumers must preserve the undecided sign.
#[test]
fn unresolved_positive_density_is_distinct_from_nonpositive_density() {
    let identity = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    let density = identity + Real::new("1e-700".parse().unwrap());
    let outcome = hyperlimit::classify_real_sign(&density, hyperlimit::PredicatePolicy::STRICT);
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } = outcome else {
        panic!("expected an unresolved strict density sign, got {outcome:?}");
    };
    let mesh = tetra_mesh(1);
    let native = mesh.to_hypermesh_exact().unwrap();
    for refusal in [
        ExactMaterial::new(MaterialId::new("m").unwrap(), "m", density.clone()).unwrap_err(),
        mesh.uniform_density_mass_properties(density.clone())
            .unwrap_err(),
        hyperphysics::triangle_mesh_uniform_density_mass_properties(&native, density.clone())
            .unwrap_err(),
        hyperphysics::FluidMaterial::new("f", density, Real::zero()).unwrap_err(),
    ] {
        assert_eq!(refusal, PhysicsError::UndecidedDensity { needed, stage });
    }
}

#[test]
/// Recover the attached native shape and material from the constructed dynamic body.
fn body_fixture_boundary_keeps_shape_and_material_without_engine_adapter() {
    let material = ExactMaterial::new(MaterialId::new("steel").unwrap(), "Steel", r(7850)).unwrap();
    let shape = PhysicsShape3::closed_triangle_mesh(tetra_mesh(1));
    let fixture = ExactFixture3::new(FixtureId::new("tetra").unwrap(), shape, material.clone());
    let body = ExactBody3::new(
        BodyId::new("body").unwrap(),
        BodyKind::Dynamic,
        vec![fixture],
    );

    assert_eq!(body.kind(), BodyKind::Dynamic);
    assert_eq!(body.fixtures()[0].material(), &material);
    match body.fixtures()[0].shape() {
        PhysicsShape3::ClosedTriangleMesh(mesh) => assert_eq!(mesh.triangle_count(), 4),
        other => panic!("expected closed triangle mesh fixture, got {other:?}"),
    }
}

proptest! {
    #[test]
    /// Check cubic volume and linear centroid scaling for integer side lengths 1 through 15.
    fn scaled_axis_tetrahedra_have_exact_cubic_volume_and_linear_centroid(scale in 1_i32..16) {
        let report = tetra_mesh(scale).uniform_density_mass_properties(r(1)).unwrap();
        let cube = i64::from(scale).pow(3);

        prop_assert_eq!(report.volume, q(cube, 6));
        prop_assert_eq!(
            report.center_of_mass,
            Vector3::new([q(i64::from(scale), 4), q(i64::from(scale), 4), q(i64::from(scale), 4)])
        );
        prop_assert_eq!(report.certificate.triangle_count, 4);
    }
}

#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

/// Reject native position or index table allocation before publishing a mesh.
/// Reusing the same facets must preserve their orientation, coordinates and mass.
#[test]
fn facet_conversion_preserves_storage_failures_and_retries() {
    use std::alloc::Layout;
    use std::collections::TryReserveError;
    use std::error::Error;
    let mesh = tetra_mesh(1);
    let count = mesh.triangle_count();
    for (layout, expected) in [
        (
            Layout::array::<hypermesh::Point3>(3 * count).unwrap(),
            "physics facet positions",
        ),
        (
            Layout::array::<hypermesh::Triangle>(count).unwrap(),
            "physics facet triangles",
        ),
    ] {
        let error =
            test_allocation::refuse(Some(layout), 0, || mesh.to_hypermesh_exact()).unwrap_err();
        assert!(
            matches!(&error, hypermesh::HypermeshError::ReservationFailed { operation, .. } if *operation == expected)
        );
        assert!(error.source().unwrap().is::<TryReserveError>());
        let native = mesh.to_hypermesh_exact().unwrap();
        assert_eq!(native.positions.len(), 3 * count);
        assert_eq!(native.triangles.len(), count);
        for (i, facet) in mesh.triangles().iter().enumerate() {
            let base = 3 * i;
            assert_eq!(native.triangles[i].indices(), [base, base + 1, base + 2]);
            for (p, v) in native.positions[base..base + 3]
                .iter()
                .zip(facet.vertices())
            {
                assert_eq!((&p.x, &p.y, &p.z), (&v[0], &v[1], &v[2]));
            }
        }
        assert_eq!(
            hyperphysics::triangle_mesh_uniform_density_mass_properties(&native, Real::one())
                .unwrap()
                .signed_volume,
            q(1, 6)
        );
    }
}

/// A native cache miss must integrate one facet at a time. Deny a staging array
/// the size of the four expanded faces and compare every physical integral.
#[test]
fn native_mass_integration_does_not_allocate_an_expanded_facet_table() {
    let facets = tetra_mesh(1);
    let expected = facets.uniform_density_mass_properties(r(3)).unwrap();
    let native = facets.to_hypermesh_exact().unwrap();
    let staging = std::alloc::Layout::array::<Triangle3>(facets.triangle_count()).unwrap();
    let (report, refused) = test_allocation::try_refuse(Some(staging), 0, || {
        hyperphysics::triangle_mesh_uniform_density_mass_properties(&native, r(3))
    });
    assert_eq!(refused, None);
    assert_eq!(report.unwrap(), expected);
}

/// Pin scalar dispatch for a fresh native integration and its retained-report replay.
#[cfg(feature = "dispatch-trace")]
#[test]
fn native_mass_cache_miss_and_hit_keep_their_scalar_work() {
    let native = tetra_mesh(1).to_hypermesh_exact().unwrap();
    let density = r(5);
    for (signs, predicates, linear_algebra) in [(2, 1, 23), (0, 0, 0)] {
        hyperreal::dispatch_trace::reset();
        let scope = hyperreal::dispatch_trace::recording_scope();
        let report =
            hyperphysics::triangle_mesh_uniform_density_mass_properties(&native, density.clone())
                .unwrap();
        drop(scope);
        let trace = hyperreal::dispatch_trace::snapshot_trace();
        let counts = trace.correlation_summary();
        assert_eq!(
            trace.path_count("real", "certified_sign_until", "structural-facts"),
            signs
        );
        assert_eq!(counts.predicate_events, predicates);
        assert_eq!(counts.linear_algebra_events, linear_algebra);
        assert_eq!(counts.approximation_events, 0);
        if signs == 0 {
            assert_eq!(counts.dispatch_events, 0);
        }
        assert_eq!(report.mass, q(5, 6));
    }
}

/// Index and nonempty checks precede density admission, including a bad final row.
#[test]
fn native_mass_checks_all_indices_before_density() {
    let mut mesh = tetra_mesh(1).to_hypermesh_exact().unwrap();
    std::sync::Arc::make_mut(&mut mesh.triangles)
        .last_mut()
        .unwrap()
        .v2 = mesh.positions.len();
    assert_eq!(
        hyperphysics::triangle_mesh_uniform_density_mass_properties(&mesh, Real::zero())
            .unwrap_err(),
        PhysicsError::TriangleIndexOutOfBounds,
    );
    let empty = hypermesh::TriangleMesh::new(Vec::new(), Vec::new());
    assert_eq!(
        hyperphysics::triangle_mesh_uniform_density_mass_properties(&empty, Real::zero())
            .unwrap_err(),
        PhysicsError::EmptyTriangleMesh,
    );
}
