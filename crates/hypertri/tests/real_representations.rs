//! Exercise Hypertri with translations from Hyperreal’s finite certificate inventory.
//!
//! Hyperreal exposes eight public structural kinds, but its optimized scalar
//! representation currently has 22 finite certificate classes. These tests
//! retain one constructor for every class and deliberately fail when that
//! inventory changes without a corresponding triangulation fixture.

/// Construct an opaque identity that reaches the policy terminal.
#[path = "../src/test_uncertainty.rs"]
mod test_uncertainty;

use hyperreal::{Real, StructuralKind};
/// Hyperreal's canonical positive scalar recipes and expected structural categories.
#[path = "../../hyperreal/tests/support/representations.rs"]
mod representations;
use hypertri::{Point2, PredicatePolicy, TriangulationContext};
use representations::optimized_certificate_representatives as representation_cases;

/// Require certified decisions for the opaque-boundary control.
const STRICT: TriangulationContext = TriangulationContext::new(PredicatePolicy::STRICT);
/// Permit terminal decisions for representation and topology fixtures.
const APPROX: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// Index all public categories in the coverage bitmap, requiring an explicit slot for every variant.
fn structural_kind_index(kind: StructuralKind) -> usize {
    match kind {
        StructuralKind::ExactRational => 0,
        StructuralKind::PiLike => 1,
        StructuralKind::ExpLike => 2,
        StructuralKind::SqrtLike => 3,
        StructuralKind::LogLike => 4,
        StructuralKind::TrigExact => 5,
        StructuralKind::ProductConstant => 6,
        StructuralKind::ComputableOpaque => 7,
    }
}

#[cfg(any(feature = "earcut", feature = "cdt", feature = "runtime-select"))]
/// Preserve independent symbolic translations of an integer planar site.
fn translated_point(tx: &Real, ty: &Real, x: i64, y: i64) -> Point2 {
    Point2::new(tx + Real::from(x), ty + Real::from(y))
}

#[cfg(any(feature = "earcut", feature = "cdt", feature = "runtime-select"))]
/// Build the four vertices of a side-four square in counterclockwise order.
fn translated_square(tx: &Real, ty: &Real) -> Vec<Point2> {
    vec![
        translated_point(tx, ty, 0, 0),
        translated_point(tx, ty, 4, 0),
        translated_point(tx, ty, 4, 4),
        translated_point(tx, ty, 0, 4),
    ]
}

#[cfg(any(feature = "earcut", all(feature = "runtime-select", feature = "cdt")))]
/// Index checks shared with the representation fixtures and the topology fuzzer.
#[path = "support/triangle_indices.rs"]
mod triangle_indices;
#[cfg(any(feature = "earcut", all(feature = "runtime-select", feature = "cdt")))]
use triangle_indices::assert_triangle_indices;

#[test]
/// Require 22 scalar recipes and exercise each expected public structural category.
fn finite_real_certificate_inventory_is_current() {
    let cases = representation_cases();
    assert_eq!(
        cases.len(),
        22,
        "update the private Real certificate matrix"
    );

    let mut observed_kinds = [false; 8];
    for case in cases {
        let actual = case.value.detailed_facts().symbolic.kind;
        assert_eq!(
            actual, case.public_kind,
            "{} recipe drifted",
            case.certificate
        );
        observed_kinds[structural_kind_index(actual)] = true;
    }
    assert_eq!(observed_kinds, [true; 8], "missing public Real kind");
}

#[cfg(feature = "earcut")]
#[test]
/// Check Earcut indices and emitted-triangle counts for the square at each scalar translation.
fn every_real_certificate_crosses_earcut_and_diagnostics() {
    for case in representation_cases() {
        let vertices = translated_square(&case.value, &case.value);
        let report = hypertri::earcut_report(&APPROX, &vertices, &[])
            .unwrap_or_else(|error| panic!("{} earcut failed: {error}", case.certificate))
            .value;
        assert_triangle_indices(&report.triangles, vertices.len(), 2);
        assert_eq!(
            report.diagnostics.emitted_triangles, 2,
            "{}",
            case.certificate
        );
    }
}

#[cfg(feature = "cdt")]
#[test]
/// Validate ordinary and spatial triangulations, protected hull diagonals and a crossing with an inserted site.
fn every_real_certificate_crosses_delaunay_and_cdt_surfaces() {
    use hypertri::Constraint;

    for case in representation_cases() {
        let tx = &case.value;
        let ty = &case.value;
        let points = vec![
            translated_point(tx, ty, 0, 0),
            translated_point(tx, ty, 4, 0),
            translated_point(tx, ty, 4, 3),
            translated_point(tx, ty, 0, 3),
            translated_point(tx, ty, 1, 1),
        ];

        for triangulation in [
            hypertri::cdt::delaunay(&APPROX, &points)
                .unwrap_or_else(|error| panic!("{} Delaunay failed: {error}", case.certificate))
                .value,
            hypertri::cdt::delaunay_spatial(&APPROX, &points)
                .unwrap_or_else(|error| {
                    panic!("{} spatial Delaunay failed: {error}", case.certificate)
                })
                .value,
        ] {
            assert_eq!(triangulation.points().len(), points.len());
            assert_eq!(triangulation.triangles().len(), 4);
            triangulation
                .validate(&APPROX)
                .unwrap_or_else(|error| panic!("{} validation failed: {error}", case.certificate));
        }

        let crossing = vec![
            translated_point(tx, ty, 0, 0),
            translated_point(tx, ty, 4, 3),
            translated_point(tx, ty, 0, 3),
            translated_point(tx, ty, 4, 0),
        ];
        let constraints = [Constraint::new(0, 1), Constraint::new(2, 3)];
        let triangulation = hypertri::cdt::constrained_delaunay(&APPROX, &crossing, &constraints)
            .unwrap_or_else(|error| panic!("{} crossing CDT failed: {error}", case.certificate))
            .value;
        assert_eq!(triangulation.points().len(), 5, "{}", case.certificate);
        assert_eq!(triangulation.constraints(), constraints);
        assert_eq!(triangulation.constraint_edges().len(), 4);
        triangulation.validate(&APPROX).unwrap();
        triangulation
            .validate_unconstrained_edges_are_delaunay(&APPROX)
            .unwrap();

        let square = translated_square(tx, ty);
        let diagonal = [Constraint::new(0, 2)];
        let quality = hypertri::cdt::constrained_delaunay_convex_hull(&APPROX, &square, &diagonal)
            .unwrap_or_else(|error| panic!("{} convex-hull CDT failed: {error}", case.certificate))
            .value;
        assert_eq!(quality.triangles().len(), 2);
        quality.validate(&APPROX).unwrap();
        quality
            .validate_unconstrained_edges_are_delaunay(&APPROX)
            .unwrap();

        let topology =
            hypertri::cdt::constrained_triangulation_convex_hull(&APPROX, &square, &diagonal)
                .unwrap_or_else(|error| {
                    panic!("{} topology-only CDT failed: {error}", case.certificate)
                })
                .value;
        assert_eq!(topology.len(), 2);
    }
}

#[cfg(feature = "nd")]
#[test]
/// Construct and validate a three-dimensional complex for five translated sites per recipe.
fn every_real_certificate_crosses_nd_delaunay_and_validation() {
    use hypertri::PointD;

    for case in representation_cases() {
        let t = &case.value;
        let point = |x, y, z| {
            PointD::new(vec![
                t + Real::from(x),
                t + Real::from(y),
                t + Real::from(z),
            ])
        };
        let points = vec![
            point(0, 0, 0),
            point(2, 0, 0),
            point(0, 2, 0),
            point(0, 0, 2),
            point(1, 1, 1),
        ];
        let complex = hypertri::nd::delaunay_complex(&APPROX, &points)
            .unwrap_or_else(|error| panic!("{} N-D Delaunay failed: {error}", case.certificate))
            .value;
        assert_eq!(complex.dimension(), 3);
        assert_eq!(complex.points().len(), points.len());
        assert!(!complex.cells().is_empty());
        complex
            .validate(&APPROX)
            .unwrap_or_else(|error| panic!("{} N-D validation failed: {error}", case.certificate));
    }
}

#[cfg(all(feature = "runtime-select", any(feature = "earcut", feature = "cdt")))]
#[test]
/// Compare plain and reported runtime triangles, retained input facts and malformed hole admission.
fn every_real_certificate_crosses_runtime_selection() {
    use hypertri::{PolygonInput, TriangulationOptions};

    for case in representation_cases() {
        let input = PolygonInput::new(translated_square(&case.value, &case.value), Vec::new());
        let outcome =
            hypertri::triangulate_polygon(&APPROX, &input, TriangulationOptions::default())
                .unwrap_or_else(|error| {
                    panic!("{} runtime dispatch failed: {error}", case.certificate)
                });
        assert_triangle_indices(&outcome.value, input.vertices().len(), 2);

        let reported = hypertri::triangulate_polygon_with_report(
            &APPROX,
            &input,
            TriangulationOptions::default(),
        )
        .unwrap();
        assert_eq!(reported.value.0, outcome.value);
        assert_eq!(reported.value.1.facts, *input.facts());
    }

    let zero = Real::zero();
    let invalid = PolygonInput::new(translated_square(&zero, &zero), vec![3, 2]);
    assert!(
        hypertri::triangulate_polygon(&APPROX, &invalid, TriangulationOptions::default()).is_err()
    );
}

#[cfg(all(
    feature = "runtime-select",
    not(any(feature = "earcut", feature = "cdt"))
))]
#[test]
/// Check the unsupported-algorithm error from all three runtime forms when neither executor is built.
fn every_real_certificate_reaches_runtime_selection_without_an_executor() {
    use hypertri::{Error, PolygonInput, TriangulationOptions};

    for case in representation_cases() {
        let input = PolygonInput::new(translated_square(&case.value, &case.value), Vec::new());
        let expected = Error::UnsupportedFeature {
            feature: "compiled polygon triangulation algorithm",
        };
        assert_eq!(
            hypertri::triangulate_polygon(&APPROX, &input, TriangulationOptions::default())
                .unwrap_err(),
            expected,
            "{}",
            case.certificate
        );
        assert_eq!(
            hypertri::triangulate_polygon_with_report(
                &APPROX,
                &input,
                TriangulationOptions::default(),
            )
            .unwrap_err(),
            expected,
            "{}",
            case.certificate
        );
        assert_eq!(
            hypertri::runtime::triangulate_polygon_points(
                &APPROX,
                input.vertices(),
                input.hole_indices(),
                TriangulationOptions::default(),
            )
            .unwrap_err(),
            expected,
            "{}",
            case.certificate
        );
    }
}

#[cfg(all(feature = "earcut", feature = "cdt"))]
#[test]
/// Exercise independent x and y translations in all 484 combinations through Earcut and Delaunay.
fn every_ordered_pair_of_real_certificates_crosses_planar_topology() {
    let cases = representation_cases();
    let mut exercised = 0;

    for left in &cases {
        for right in &cases {
            let context = format!("{} with {}", left.certificate, right.certificate);
            let square = translated_square(&left.value, &right.value);
            let triangles = hypertri::earcut(&APPROX, &square, &[])
                .unwrap_or_else(|error| panic!("{context} earcut failed: {error}"))
                .value;
            assert_triangle_indices(&triangles, square.len(), 2);

            let triangle = vec![
                translated_point(&left.value, &right.value, 0, 0),
                translated_point(&left.value, &right.value, 3, 0),
                translated_point(&left.value, &right.value, 0, 2),
            ];
            let triangulation = hypertri::cdt::delaunay(&APPROX, &triangle)
                .unwrap_or_else(|error| panic!("{context} Delaunay failed: {error}"))
                .value;
            assert_eq!(triangulation.triangles().len(), 1, "{context}");
            triangulation.validate(&APPROX).unwrap();
            exercised += 1;
        }
    }

    assert_eq!(exercised, 22 * 22);
}

#[cfg(feature = "serde")]
#[test]
/// Check each exact wire tag, the restored public kind, and the entire decoder tag inventory.
fn serialized_certificate_tags_make_the_private_inventory_drift_detecting() {
    let cases = representation_cases();
    for case in &cases {
        let json: serde_json::Value =
            serde_json::from_str(&case.value.to_json()).expect("valid serialized Real");
        let class = json
            .get("class")
            .expect("serialized Real retains its certificate");
        let class_name = match class {
            serde_json::Value::String(name) => name.as_str(),
            serde_json::Value::Object(fields) if fields.len() == 1 => fields
                .keys()
                .next()
                .expect("single-variant object has one key"),
            _ => panic!(
                "unexpected serialized class for {}: {class}",
                case.certificate
            ),
        };
        assert_eq!(class_name, case.certificate, "certificate recipe drifted");

        let restored = Real::from_json(&case.value.to_json()).expect("valid Real JSON");
        assert_eq!(
            restored.detailed_facts().symbolic.kind,
            case.public_kind,
            "{} round trip",
            case.certificate
        );
    }

    // An unrecognized tag makes Serde report the complete list, including new
    // classes that have no fixture yet. Compare whole names in either order.
    let mut probe: serde_json::Value = serde_json::from_str(&Real::one().to_json()).unwrap();
    probe["class"] = "__hypertri_real_class_probe__".into();
    let error = serde_json::from_value::<Real>(probe)
        .unwrap_err()
        .to_string();
    let (_, inventory) = error
        .split_once("expected one of ")
        .expect("Serde class inventory");
    let mut reported: Vec<_> = inventory.split(", ").collect();
    let mut expected: Vec<_> = cases
        .iter()
        .map(|case| format!("`{}`", case.certificate))
        .collect();
    reported.sort_unstable();
    expected.sort_unstable();
    assert_eq!(reported, expected, "private Real class inventory drifted");
}

#[test]
/// A symbolic duplicate needs the terminal comparison. Earcut can
/// remove a closing endpoint. Point-set insertion rejects duplicates
/// in both planar schedules and the dynamic-dimensional oracle.
fn unresolved_opaque_terminal_form_still_crosses_policy_boundary() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let left = Real::from(3)
        + test_uncertainty::terminal_zero(
            (&sine * &sine + &cosine * &cosine + Real::from(2)) - Real::from(3),
        );
    let right = Real::from(3);
    let vertices = [
        Point2::new(left.clone(), Real::zero()),
        Point2::new(&left + Real::one(), Real::zero()),
        Point2::new(&left + Real::one(), Real::one()),
        Point2::new(left, Real::one()),
        Point2::new(right, Real::zero()),
    ];

    #[cfg(feature = "earcut")]
    {
        assert!(matches!(
            hypertri::earcut(&STRICT, &vertices, &[]),
            Err(hypertri::Error::PredicateUndecided { .. })
        ));
        let outcome = hypertri::earcut(&APPROX, &vertices, &[]).unwrap();
        assert_eq!(
            outcome.certainty,
            hypertri::TriangulationCertainty::Approximate512Consumed
        );
        assert_triangle_indices(&outcome.value, vertices.len(), 2);
    }

    #[cfg(feature = "cdt")]
    for build in [hypertri::cdt::delaunay, hypertri::cdt::delaunay_spatial] {
        for context in [STRICT, APPROX, STRICT] {
            let error = build(&context, &vertices).unwrap_err();
            if context.predicate_policy() == PredicatePolicy::STRICT {
                assert!(matches!(
                    error,
                    hypertri::Error::PredicateUndecided {
                        predicate: "point2_equal",
                        ..
                    }
                ));
            } else {
                assert_eq!(
                    error,
                    hypertri::Error::InvalidInput {
                        reason: "duplicate points are not supported"
                    }
                );
            }
        }
    }
    #[cfg(feature = "nd")]
    {
        let sites = vertices
            .each_ref()
            .map(|p| hypertri::PointD::new(vec![p.x.clone(), p.y.clone()]));
        for context in [STRICT, APPROX, STRICT] {
            let error = hypertri::nd::delaunay_complex(&context, &sites).unwrap_err();
            if context == STRICT {
                assert!(matches!(
                    error,
                    hypertri::Error::PredicateUndecided {
                        predicate: "D-dimensional point equality",
                        refinement: Some(_)
                    }
                ));
            } else {
                assert_eq!(
                    error,
                    hypertri::Error::InvalidInput {
                        reason: "duplicate D-dimensional points are not supported"
                    }
                );
            }
        }
    }
    #[cfg(not(any(feature = "earcut", feature = "cdt")))]
    {
        assert!(
            hyperlimit::point2_equal(&vertices[0], &vertices[4], STRICT.predicate_policy())
                .value()
                .is_none()
        );
        assert!(matches!(
            hyperlimit::point2_equal(&vertices[0], &vertices[4], APPROX.predicate_policy()),
            hyperlimit::PredicateOutcome::Decided {
                value: true,
                certainty: hyperlimit::Certainty::Approximate,
                ..
            }
        ));
    }
}
