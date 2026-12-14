//! Check public parameter admission against strict predicate receipts.

use hyperphysics::{
    ContactMaterial, ElectromagneticMaterial, FluidMaterial, PhotochemicalConcentrations,
    PhysicsError, ReactionDiffusionState, Real, ThermalMaterial,
};

/// A vanishing sine-addition identity plus an exact positive perturbation below
/// the strict refinement floor. It is mathematically inside both open bounds.
fn interior_near_zero() -> Real {
    let zero = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    zero + Real::new("1e-700".parse().unwrap())
}

/// Both sign guards must distinguish unresolved positive inputs from invalid data.
#[test]
fn shared_material_sign_guards_preserve_uncertainty() {
    let x = interior_near_zero();
    let outcome = hyperlimit::classify_real_sign(&x, hyperlimit::PredicatePolicy::STRICT);
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } = outcome else {
        panic!("expected unresolved sign, got {outcome:?}")
    };
    for (actual, parameter) in [
        (
            ThermalMaterial::new("thermal", x.clone()).unwrap_err(),
            "conductivity",
        ),
        (
            ElectromagneticMaterial::new("EM", x.clone(), Real::one(), Real::zero()).unwrap_err(),
            "permittivity",
        ),
        (
            FluidMaterial::new("fluid", Real::one(), x).unwrap_err(),
            "viscosity",
        ),
    ] {
        assert_eq!(
            actual,
            PhysicsError::UndecidedParameter {
                parameter,
                needed,
                stage
            }
        );
    }
}

/// Fractions strictly inside either endpoint can still require refinement.
#[test]
fn fraction_bounds_preserve_uncertainty() {
    let near_zero = interior_near_zero();
    for (value, bound) in [
        (near_zero.clone(), Real::zero()),
        (Real::one() - near_zero, Real::one()),
    ] {
        let outcome =
            hyperlimit::compare_reals(&value, &bound, hyperlimit::PredicatePolicy::STRICT);
        let hyperlimit::PredicateOutcome::Unknown { needed, stage } = outcome else {
            panic!("expected unresolved endpoint, got {outcome:?}")
        };
        let concentrations =
            PhotochemicalConcentrations::new(Real::one(), Real::one(), Real::zero(), Real::zero())
                .unwrap();
        let state = ReactionDiffusionState::new(
            "process",
            concentrations,
            value.clone(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::one(),
        );
        assert_eq!(
            state.unwrap_err(),
            PhysicsError::UndecidedParameter {
                parameter: "monomer_conversion",
                needed,
                stage
            }
        );
        assert_eq!(
            ContactMaterial::new("contact", Real::one(), value).unwrap_err(),
            PhysicsError::UndecidedParameter {
                parameter: "restitution",
                needed,
                stage
            }
        );
    }
}

/// A nonzero tangent component proves ray validity even when the normal component's sign is unresolved.
#[test]
fn on_plane_origin_does_not_require_direction_dot_sign() {
    use hyperphysics::{
        OpticalInterface3, OpticalMedium, OpticalRay3, Plane3, Ray3, RayInterfaceClassification,
        RayPlaneClassification, Vector3,
    };
    let origin = Vector3::zero();
    let normal = Vector3::new([Real::one(), Real::zero(), Real::zero()]);
    let direction = Vector3::new([
        interior_near_zero(),
        Real::new("1e-700".parse().unwrap()),
        Real::zero(),
    ]);
    let air = OpticalMedium::new("air", Real::one(), Real::zero()).unwrap();
    let interface = OpticalInterface3 {
        point: origin.clone(),
        normal: normal.clone(),
        positive_medium: air.clone(),
        negative_medium: air,
    };
    let ray = OpticalRay3 {
        origin: origin.clone(),
        direction: direction.clone(),
    };
    assert_eq!(
        interface.classify_ray(&ray).unwrap(),
        RayInterfaceClassification::OnInterface
    );
    let report = Plane3::new(origin.clone(), normal)
        .classify_ray(&Ray3::new(origin, direction))
        .unwrap();
    assert_eq!(report.classification, RayPlaneClassification::OriginOnPlane);
    assert_eq!(report.parameter, Some(Real::zero()));
}

/// Preserve the native strict receipt for unresolved vector validity, plane side or incidence.
#[test]
fn plane_queries_identify_the_unresolved_operand() {
    use hyperphysics::{Plane3, Ray3, Vector3};
    let x = interior_near_zero();
    let zero = Vector3::zero();
    let axis = Vector3::new([Real::one(), Real::zero(), Real::zero()]);
    let uncertain = Vector3::new([x.clone(), Real::zero(), Real::zero()]);
    let valid = Vector3::new([x.clone(), Real::one(), Real::zero()]);
    let plane = Plane3::new(zero.clone(), axis.clone());
    let ambiguous_plane = Plane3::new(zero.clone(), uncertain.clone());
    let outcome = hyperlimit::compare_reals(&x, &Real::zero(), hyperlimit::PredicatePolicy::STRICT);
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } = outcome else {
        panic!("expected unresolved comparison, got {outcome:?}");
    };
    for (error, parameter) in [
        (
            ambiguous_plane.classify_point(&zero).unwrap_err(),
            "plane_normal",
        ),
        (
            ambiguous_plane
                .classify_ray(&Ray3::new(zero.clone(), axis.clone()))
                .unwrap_err(),
            "plane_normal",
        ),
        (
            plane
                .classify_ray(&Ray3::new(zero, uncertain.clone()))
                .unwrap_err(),
            "ray_direction",
        ),
        (
            plane
                .classify_ray(&Ray3::new(uncertain, axis.clone()))
                .unwrap_err(),
            "origin_plane_numerator",
        ),
        (
            plane.classify_ray(&Ray3::new(axis, valid)).unwrap_err(),
            "direction_dot_normal",
        ),
    ] {
        assert_eq!(
            error,
            PhysicsError::UndecidedParameter {
                parameter,
                needed,
                stage
            }
        );
    }
}

/// An unresolved structural sign leaves the exact residual available for inspection.
#[test]
fn unresolved_residual_is_distinct_from_failed_evaluation() {
    use hyperphysics::{DiagnosticStatus, HypersolveResidualReplayReport};
    use hypersolve::{Constraint, Expr, Problem};
    let value = interior_near_zero();
    let mut problem = Problem::default();
    problem.add_constraint(Constraint::equality(
        "small positive",
        Expr::real(value.clone()),
    ));
    let report = HypersolveResidualReplayReport::replay(&problem).unwrap();
    assert_eq!(report.residuals[0].value, value);
    assert_eq!(report.residuals[0].sign, None);
    assert_eq!(report.status, DiagnosticStatus::BoundedUnknown);
    assert!(!report.all_residuals_zero());
}

/// The oriented axis tetrahedron has volume equal to the height for base legs 2 and 3.
/// Unresolved orientation must preserve the requested binary floor before publishing any integrals.
#[test]
fn triangle_list_volume_retains_sign_precision() {
    use hyperphysics::{ClosedTriangleMesh3, Triangle3, Vector3};
    let o = Vector3::zero();
    let x = Vector3::new([2.into(), 0.into(), 0.into()]);
    let y = Vector3::new([0.into(), 3.into(), 0.into()]);
    let height = interior_near_zero();
    let z = Vector3::new([0.into(), 0.into(), height.clone()]);
    let faces = vec![
        Triangle3::new([o.clone(), z.clone(), y.clone()]),
        Triangle3::new([o.clone(), x.clone(), z.clone()]),
        Triangle3::new([o, y.clone(), x.clone()]),
        Triangle3::new([x, y, z]),
    ];
    let min_precision = hyperlimit::PredicatePolicy::MAX_REFINEMENT_PRECISION;
    assert_eq!(
        height.certified_sign_until(min_precision),
        hyperreal::CertifiedRealSign::Unknown { min_precision }
    );
    let mesh = ClosedTriangleMesh3::new(faces).unwrap();
    assert_eq!(
        mesh.uniform_density_mass_properties(Real::one())
            .unwrap_err(),
        PhysicsError::UnknownSignedVolume { min_precision }
    );
}

/// Unseparated but mathematically ordered endpoints retain the strict comparison receipt.
#[test]
fn interval_admission_preserves_unresolved_bound_order() {
    let lo = Real::zero();
    let hi = interior_near_zero();
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } =
        hyperlimit::compare_reals(&lo, &hi, hyperlimit::PredicatePolicy::STRICT)
    else {
        panic!("expected unresolved order");
    };
    assert_eq!(
        hyperphysics::PropertyValue::interval(lo, hi).unwrap_err(),
        PhysicsError::UndecidedParameter {
            parameter: "property_interval_bounds",
            needed,
            stage
        }
    );
}

/// The triangle's normal is (-h, 0, 1). Its last coordinate proves it nonzero
/// even when strict refinement cannot separate the small positive height h from zero.
#[test]
fn triangle_partial_normal_has_a_nonzero_witness() {
    use hyperphysics::{Triangle3, TrianglePointClassification, Vector3};
    let a = Vector3::zero();
    let b = Vector3::new([1.into(), 0.into(), interior_near_zero()]);
    let c = Vector3::new([0.into(), 1.into(), 0.into()]);
    for vertices in [[a.clone(), b.clone(), c.clone()], [a.clone(), c, b]] {
        let triangle = Triangle3::new(vertices);
        let at_corner = triangle.classify_point(&a).unwrap();
        assert_eq!(
            at_corner.classification,
            TrianglePointClassification::Boundary
        );
        assert_eq!(
            at_corner.edge_signs,
            Some([
                hyperreal::RealSign::Zero,
                hyperreal::RealSign::Positive,
                hyperreal::RealSign::Zero
            ])
        );
        let above = triangle
            .classify_point(&Vector3::new([0.into(), 0.into(), 1.into()]))
            .unwrap();
        assert_eq!(above.classification, TrianglePointClassification::OffPlane);
        assert_eq!(above.edge_signs, None);
    }
}

/// Label the endpoint whose side is unresolved, including when its partner is on
/// the plane. Point and triangle queries must also retain the native strict receipt.
#[test]
fn plane_and_triangle_queries_retain_required_sign_receipts() {
    use hyperphysics::{Plane3, Segment3, Triangle3, Vector3};
    let h = interior_near_zero();
    let o = Vector3::zero();
    let x = Vector3::new([1.into(), 0.into(), 0.into()]);
    let y = Vector3::new([0.into(), 1.into(), 0.into()]);
    let tiny = Vector3::new([0.into(), 0.into(), h.clone()]);
    let normal = Vector3::new([0.into(), 0.into(), 1.into()]);
    let plane = Plane3::new(o.clone(), normal);
    let triangle = Triangle3::new([o.clone(), x.clone(), y]);
    let thin = Triangle3::new([o.clone(), x, tiny.clone()]);
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } =
        hyperlimit::compare_reals(&h, &Real::zero(), hyperlimit::PredicatePolicy::STRICT)
    else {
        panic!("expected unresolved sign")
    };
    for (result, parameter) in [
        (
            plane.classify_point(&tiny).unwrap_err(),
            "point_plane_numerator",
        ),
        (
            plane
                .classify_segment(&Segment3::new(tiny.clone(), o.clone()))
                .unwrap_err(),
            "start_plane_numerator",
        ),
        (
            plane
                .classify_segment(&Segment3::new(o.clone(), tiny.clone()))
                .unwrap_err(),
            "end_plane_numerator",
        ),
        (
            triangle.classify_point(&tiny).unwrap_err(),
            "triangle_plane_numerator",
        ),
        (
            triangle
                .classify_point(&Vector3::new([2.into(), h.clone(), 0.into()]))
                .unwrap_err(),
            "triangle_edge_ab",
        ),
        (
            triangle
                .classify_point(&Vector3::new([
                    Real::from(1) - h.clone(),
                    0.into(),
                    0.into(),
                ]))
                .unwrap_err(),
            "triangle_edge_bc",
        ),
        (
            triangle
                .classify_point(&Vector3::new([h, 2.into(), 0.into()]))
                .unwrap_err(),
            "triangle_edge_ca",
        ),
        (thin.classify_point(&o).unwrap_err(), "triangle_normal"),
    ] {
        assert_eq!(
            result,
            PhysicsError::UndecidedParameter {
                parameter,
                needed,
                stage
            }
        );
    }
}
