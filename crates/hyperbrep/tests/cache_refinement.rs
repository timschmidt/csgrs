//! Strict enclosure queries across cache misses, scalar refinement and shared revisions.

use std::cmp::Ordering;

use hyperbrep::{
    Aabb, Curve3, GeometryError, ModelBuilder, Point3, Real, STRICT_PREDICATES, Surface,
    SurfaceBounds,
};
use hyperlimit::compare_reals;

/// Use a positive separation smaller than the initial refinement envelope.
/// After an explicit sign proof, retry all three queries and check their corners.
#[test]
fn bounds_retry_after_scalar_evidence_strengthens() {
    // The expressions stay exact. Their positive separation is initially below
    // the strict predicate's refinement budget; explicit later refinement proves it.
    let tiny: Real = "1e-2000".parse().unwrap();
    let first = Real::zero();
    let second = (Real::pi() + &tiny + &tiny).exp().unwrap() - (Real::pi() + tiny).exp().unwrap();
    assert_eq!(
        compare_reals(&first, &second, STRICT_PREDICATES).value(),
        None
    );
    let start = Point3::new(first.clone(), Real::zero(), Real::zero());
    let end = Point3::new(second.clone(), Real::one(), Real::zero());
    let curve =
        Curve3::rational_bezier(vec![start.clone(), end.clone()], vec![Real::one(); 2]).unwrap();
    let surface = Surface::rational_bezier(
        vec![
            vec![start.clone(), end.clone()],
            vec![
                Point3::new(first.clone(), Real::zero(), Real::one()),
                Point3::new(second.clone(), Real::one(), Real::one()),
            ],
        ],
        vec![vec![Real::one(); 2]; 2],
    )
    .unwrap();
    let mut builder = ModelBuilder::new();
    builder.vertex((start.clone()).into()).unwrap();
    builder.vertex((end.clone()).into()).unwrap();
    let model = builder.finish().unwrap();
    for error in [
        curve.bounds().unwrap_err(),
        surface.bounds().unwrap_err(),
        model.bounds().unwrap_err(),
    ] {
        assert!(matches!(error, GeometryError::PredicateUnresolved { .. }));
    }
    assert_eq!(
        second.refine_sign_until(-8192),
        Some(hyperreal::RealSign::Positive)
    );
    assert_eq!(
        compare_reals(&first, &second, STRICT_PREDICATES).value(),
        Some(Ordering::Less)
    );
    let retried = [
        curve.bounds().is_ok(),
        surface.bounds().is_ok(),
        model.bounds().is_ok(),
    ];
    assert_eq!(
        retried, [true; 3],
        "temporary errors must not freeze bounds"
    );

    let expected_curve = Aabb::new(start.clone(), end.clone());
    let expected_surface = Aabb::new(start, Point3::new(second, Real::one(), Real::one()));
    assert_eq!(curve.bounds().unwrap(), expected_curve);
    let SurfaceBounds::Bounded(surface_bounds) = surface.bounds().unwrap() else {
        panic!("finite control net must be bounded");
    };
    assert_eq!(*surface_bounds, expected_surface);
    assert_eq!(model.bounds().unwrap(), Some(expected_curve.clone()));

    // Shared successful caches retain the same certified endpoints.
    assert_eq!(curve.clone().bounds().unwrap(), expected_curve);
    let SurfaceBounds::Bounded(cloned_bounds) = surface.clone().bounds().unwrap() else {
        panic!("shared finite control net must be bounded");
    };
    assert_eq!(*cloned_bounds, expected_surface);
    assert_eq!(model.clone().bounds().unwrap(), Some(expected_curve));
}

/// A whole spherical sheet has no boundary edges. An unused surface in the
/// same staging arena must not enlarge its box before or after native replay.
#[test]
fn model_bounds_include_a_boundaryless_sheet_and_exclude_unused_surfaces() {
    let mut builder = ModelBuilder::new();
    let sphere = |x, radius| {
        Surface::sphere(
            Point3::new(Real::from(x), 0.into(), 0.into()),
            hyperbrep::Vector3::x(),
            hyperbrep::Vector3::y(),
            hyperbrep::Vector3::z(),
            Real::from(radius),
        )
        .unwrap()
    };
    builder.surface(sphere(100, 4)).unwrap();
    let surface = builder.surface(sphere(2, 1)).unwrap();
    let face = builder
        .whole_face(&surface, hyperbrep::Orientation::Forward)
        .unwrap();
    builder.shell(&[face]).unwrap();
    let model = builder.finish().unwrap();
    let replay = hyperbrep::RawModel::from_json(
        &model.to_json().unwrap(),
        &hyperbrep::ArchiveLimits::default(),
    )
    .unwrap()
    .validate()
    .unwrap();
    for revision in [&model, &replay] {
        assert_eq!(revision.counts().vertices, 0);
        assert_eq!(revision.counts().solids, 0);
        let bounds = revision.bounds().unwrap().unwrap();
        assert_eq!(bounds.mins, Point3::new(1.into(), (-1).into(), (-1).into()));
        assert_eq!(bounds.maxs, Point3::new(3.into(), 1.into(), 1.into()));
    }
}
