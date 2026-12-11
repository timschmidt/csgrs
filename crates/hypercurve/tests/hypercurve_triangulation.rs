//! Finite-ring admission and triangulation of projected material with owned holes.
#![cfg(feature = "triangulation")]
use hypercurve::{
    BulgeVertex2, Contour2, CurveError, CurveRegion2, ExactCurveError, FiniteProjectionOptions,
    Point2, Real, triangulate_finite_rings,
};

/// Lift a fixture integer to its exact scalar.
fn r(value: i32) -> Real {
    Real::from(value)
}

/// Build an exact fixture point from integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Construct the four straight sides of a counterclockwise axis-aligned rectangle.
fn rectangle(min_x: i32, min_y: i32, max_x: i32, max_y: i32) -> Contour2 {
    Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(p(min_x, min_y), r(0)),
        BulgeVertex2::new(p(max_x, min_y), r(0)),
        BulgeVertex2::new(p(max_x, max_y), r(0)),
        BulgeVertex2::new(p(min_x, max_y), r(0)),
    ])
    .unwrap()
}

/// Sum signed triangle areas in the finite fixture coordinates.
fn signed_area(triangles: &[[[f64; 2]; 3]]) -> f64 {
    triangles
        .iter()
        .map(|tri| {
            let [a, b, c] = *tri;
            0.5 * ((a[0] * b[1] - b[0] * a[1])
                + (b[0] * c[1] - c[0] * b[1])
                + (c[0] * a[1] - a[0] * c[1]))
        })
        .sum()
}

#[test]
/// A repeated closing vertex contributes no triangle to a four-corner rectangle.
fn triangulate_finite_rings_normalizes_repeated_closing_vertex() {
    let outer = [[0.0, 0.0], [4.0, 0.0], [4.0, 3.0], [0.0, 3.0], [0.0, 0.0]];

    let triangles = triangulate_finite_rings(&outer, &[]).unwrap();

    assert_eq!(triangles.len(), 2);
    assert!((signed_area(&triangles).abs() - 12.0).abs() < 1.0e-9);
}

#[test]
/// Adjacent duplicate vertices leave the expected triangle count and signed-area magnitude.
fn triangulate_finite_rings_normalizes_adjacent_duplicate_vertices() {
    let outer = [
        [0.0, 0.0],
        [0.0, 0.0],
        [4.0, 0.0],
        [4.0, 3.0],
        [0.0, 3.0],
        [0.0, 0.0],
    ];

    let triangles = triangulate_finite_rings(&outer, &[]).unwrap();

    assert_eq!(triangles.len(), 2);
    assert!((signed_area(&triangles).abs() - 12.0).abs() < 1.0e-9);
}

#[test]
/// A NaN coordinate fails before the ring can enter Hypertri.
fn triangulate_finite_rings_rejects_nonfinite_before_normalization() {
    let outer = [[0.0, 0.0], [f64::NAN, 0.0], [1.0, 1.0]];

    assert!(matches!(
        triangulate_finite_rings(&outer, &[]).unwrap_err(),
        ExactCurveError::Invalid {
            cause: CurveError::NonFiniteProjectionPoint,
            ..
        }
    ));
}

/// A hole outside a triangular material has no visible bridge. Retain the native rejection.
#[test]
fn exterior_hole_preserves_hypertri_error_source() {
    use std::error::Error;
    let shell = [[0., 0.], [3., 0.], [0., 3.]];
    let hole = [[10., 10.], [11., 10.], [10., 11.]];
    let error = triangulate_finite_rings(&shell, &[&hole]).unwrap_err();
    assert_eq!(error.operation(), hypercurve::CurveOperation2::Subdivision);
    let cause = error
        .source()
        .unwrap()
        .downcast_ref::<CurveError>()
        .unwrap();
    assert_eq!(
        cause
            .source()
            .and_then(|source| source.downcast_ref::<hypertri::Error>()),
        Some(&hypertri::Error::InvalidInput {
            reason: "hole cannot be connected by a visible bridge"
        }),
    );
}

/// Materialize the eight positive faces of a clockwise rectangular shell with a hole.
#[test]
fn clockwise_rectangular_shell_preserves_positive_triangle_orientation() {
    let shell = [[0., 0.], [0., 6.], [8., 6.], [8., 0.]];
    let hole = [[2., 2.], [2., 4.], [6., 4.], [6., 2.]];
    let triangles = triangulate_finite_rings(&shell, &[&hole]).unwrap();
    assert_eq!(triangles.len(), 8);
    for triangle in &triangles {
        assert!(signed_area(std::slice::from_ref(triangle)) > 0.0);
    }
    assert_eq!(signed_area(&triangles), 40.0);
}

/// When finite normalization retains the rings, preserve Hypertri's geometric refusal.
#[test]
fn zero_signed_area_material_cannot_hide_a_surviving_hole() {
    let bowtie = [[0., 0.], [4., 4.], [0., 4.], [4., 0.]];
    let hole = [[1., 1.], [2., 1.], [1., 2.]];
    assert!(triangulate_finite_rings(&bowtie, &[]).unwrap().is_empty());
    assert!(matches!(
        triangulate_finite_rings(&bowtie, &[&hole]),
        Err(ExactCurveError::Invalid {
            cause: CurveError::Triangulation(hypertri::Error::InvalidInput {
                reason: "holes require a nondegenerate exterior ring"
            }),
            ..
        })
    ));
}

#[test]
/// A ring that collapses to one point has empty triangulation.
fn triangulate_finite_rings_ignores_all_duplicate_rings() {
    let outer = [[0.0, 0.0], [0.0, 0.0], [0.0, 0.0]];

    assert!(triangulate_finite_rings(&outer, &[]).unwrap().is_empty());
}

#[test]
/// With no material boundary, validate every candidate hole before publishing an empty result.
fn empty_material_cannot_hide_an_invalid_or_unowned_hole() {
    let collapsed = [[0.0, 0.0]; 3];
    let triangle = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]];
    let repeated = [triangle[0], triangle[1], triangle[0], triangle[2]];
    for material in [&[][..], &collapsed] {
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            let attempt = |hole: &[[f64; 2]]| {
                hypercurve::evaluate_under(policy, || {
                    triangulate_finite_rings(material, &[&collapsed, hole])
                })
                .certified()
                .expect("finite ring admission uses exact coordinate equality")
            };
            assert_eq!(attempt(&collapsed), Ok(Vec::new()));
            for invalid in [f64::NAN, f64::INFINITY] {
                assert!(matches!(
                    attempt(&[[invalid, 0.0]]),
                    Err(ExactCurveError::Invalid {
                        cause: CurveError::NonFiniteProjectionPoint,
                        ..
                    })
                ));
            }
            assert!(matches!(
                attempt(&triangle),
                Err(ExactCurveError::Invalid {
                    cause: CurveError::HoleWithoutMaterial,
                    ..
                })
            ));
            assert!(matches!(
                attempt(&repeated),
                Err(ExactCurveError::Invalid {
                    operation: hypercurve::CurveOperation2::Subdivision,
                    cause: CurveError::Topology(_),
                    ..
                })
            ));
        }
    }
}

#[test]
/// A repeated nonadjacent vertex fails admission in either ring role.
fn triangulate_finite_rings_rejects_nonadjacent_repeated_vertices() {
    let repeated_material = [[0.0, 0.0], [4.0, 0.0], [0.0, 0.0], [0.0, 4.0]];
    assert!(matches!(
        triangulate_finite_rings(&repeated_material, &[]),
        Err(ExactCurveError::Invalid {
            cause: CurveError::Topology(_),
            ..
        })
    ));

    let material = [[0.0, 0.0], [6.0, 0.0], [6.0, 6.0], [0.0, 6.0]];
    let repeated_hole = [[1.0, 1.0], [2.0, 1.0], [1.0, 1.0], [1.0, 2.0]];
    assert!(matches!(
        triangulate_finite_rings(&material, &[&repeated_hole]),
        Err(ExactCurveError::Invalid {
            cause: CurveError::Topology(_),
            ..
        })
    ));
}

#[test]
/// Project two rectangles and check hole ownership and the resulting finite triangle area.
fn finite_region_profile_triangulates_material_with_owned_hole() {
    let region = CurveRegion2::try_from_native_contours(
        vec![rectangle(0, 0, 6, 6)],
        vec![rectangle(2, 2, 4, 4)],
    )
    .unwrap();
    let profiles = region
        .project_to_finite_profiles(&FiniteProjectionOptions::try_new(1.0e-3).unwrap())
        .unwrap();

    assert_eq!(profiles.len(), 1);
    assert_eq!(profiles[0].holes().len(), 1);

    let triangles = profiles[0].triangulate().unwrap();
    assert!(!triangles.is_empty());
    assert!((signed_area(&triangles).abs() - 32.0).abs() < 1.0e-9);
}
