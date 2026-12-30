//! Boolean context/receipt transport for rational, unresolved-contact and sampled-drill fixtures.
//! Structural result agreement, local certainty, edge validation and projected-volume checks
//! are distinct witnesses; binary64 volume tolerances are not exact set-equivalence proofs.

#[path = "support/uncertainty.rs"]
/// Proved Pythagorean control and independent unresolved sine-addition zero.
mod uncertainty;

use csgrs::{
    GeometryCertainty, GeometryContext, GeometryOutcome, Real, TriangleMesh,
    solid::{self, SolidExt},
};
use hypermesh::{BooleanOp, HypermeshError, HypermeshResult};

/// Dispatches all four mesh Booleans through explicit-context extension methods, retaining outcomes.
fn with_context(
    left: &TriangleMesh,
    right: &TriangleMesh,
    operation: BooleanOp,
    context: GeometryContext,
) -> HypermeshResult<GeometryOutcome<TriangleMesh>> {
    match operation {
        BooleanOp::Union => left.try_union_with_context(right, context),
        BooleanOp::Difference => left.try_difference_with_context(right, context),
        BooleanOp::Intersection => left.try_intersection_with_context(right, context),
        BooleanOp::SymmetricDifference => left.try_xor_with_context(right, context),
    }
}

/// Dispatches the corresponding ordinary strict methods, which return geometry without a local receipt.
fn strict(
    left: &TriangleMesh,
    right: &TriangleMesh,
    operation: BooleanOp,
) -> HypermeshResult<TriangleMesh> {
    match operation {
        BooleanOp::Union => left.try_union(right),
        BooleanOp::Difference => left.try_difference(right),
        BooleanOp::Intersection => left.try_intersection(right),
        BooleanOp::SymmetricDifference => left.try_xor(right),
    }
}

/// Rounds each exact triangle triple product to nearest binary64, divides by six and sums signed volumes.
/// Requires valid indices and a certified finite result by precision −256. Sums can still round.
fn signed_volume(mesh: &TriangleMesh) -> f64 {
    mesh.triangles
        .iter()
        .map(|triangle| {
            let [a, b, c] = triangle
                .indices()
                .map(|index| mesh.positions[index].clone().to_vector());
            a.dot(&b.cross(&c)).to_f64_rounded(-256).unwrap() / 6.0
        })
        .sum()
}

#[test]
/// Checks four overlapping-box Booleans against strict wrapper results and independent projected volumes.
/// Both policies must report certified outcomes, pass geometric edge validation and agree with the
/// free-function dispatcher. Volume errors are compared to `1e-10` rather than exact equality.
fn rational_booleans_stay_certified_with_either_context() {
    let left = solid::cube(Real::from(2)).expect("valid primitive fixture");
    let right = left
        .translated(Real::one(), Real::zero(), Real::zero())
        .expect("valid transform fixture");

    for (operation, volume) in [
        (BooleanOp::Union, 12.0),
        (BooleanOp::Difference, 4.0),
        (BooleanOp::Intersection, 4.0),
        (BooleanOp::SymmetricDifference, 8.0),
    ] {
        let legacy = strict(&left, &right, operation).unwrap();
        for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            let outcome = with_context(&left, &right, operation, context).unwrap();
            assert_eq!(outcome.certainty, GeometryCertainty::Certified);
            assert_eq!(outcome.value, legacy);
            assert!((signed_volume(&outcome.value) - volume).abs() < 1e-10);
            assert!(
                outcome
                    .value
                    .has_paired_geometric_edges(&context.mesh_context())
                    .unwrap()
                    .into_value()
            );
            assert_eq!(
                solid::boolean_with_context(&left, &right, operation, context).unwrap(),
                outcome
            );
        }
    }
}

#[test]
/// Places adjacent boxes using an unresolved exact-zero contact and exercises every Boolean.
/// Requires strict failure, a qualified approximate outcome with the expected projected volume,
/// then strict failures through both wrappers; intersection must have no triangles.
fn every_boolean_reports_approximation_without_affecting_later_strict_calls() {
    // The two boxes share a face, but the trigonometric identity at that face
    // needs the terminal policy to decide equality.
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let unresolved_zero =
        uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
    let left = solid::cube(Real::one())
        .expect("valid primitive fixture")
        .translated(&sine - &Real::one(), Real::zero(), Real::zero())
        .expect("valid transform fixture");
    let right = solid::cube(Real::one())
        .expect("valid primitive fixture")
        .translated(sine + unresolved_zero, Real::zero(), Real::zero())
        .expect("valid transform fixture");

    for (operation, volume) in [
        (BooleanOp::Union, 2.0),
        (BooleanOp::Difference, 1.0),
        (BooleanOp::Intersection, 0.0),
        (BooleanOp::SymmetricDifference, 2.0),
    ] {
        assert!(matches!(
            strict(&left, &right, operation),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
        let outcome =
            with_context(&left, &right, operation, GeometryContext::APPROXIMATE_512).unwrap();
        assert_eq!(outcome.certainty, GeometryCertainty::Approximate512Consumed);
        assert!((signed_volume(&outcome.value) - volume).abs() < 1e-10);
        if operation == BooleanOp::Intersection {
            assert!(outcome.value.triangles.is_empty());
        }
        assert!(matches!(
            with_context(&left, &right, operation, GeometryContext::STRICT),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
        assert!(matches!(
            strict(&left, &right, operation),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
    }
}

#[test]
/// Requires the exact bad-index diagnostic from each explicit-context Boolean under both policies.
/// The malformed carrier is the left operand; operand reversal is not exercised here.
fn context_booleans_preserve_input_errors() {
    let invalid = TriangleMesh::new(
        vec![hyperlattice::Point3::origin()],
        vec![hypermesh::Triangle::new(0, 1, 2)],
    );
    let cube = solid::cube(Real::one()).expect("valid primitive fixture");
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for operation in [
            BooleanOp::Union,
            BooleanOp::Difference,
            BooleanOp::Intersection,
            BooleanOp::SymmetricDifference,
        ] {
            assert_eq!(
                with_context(&invalid, &cube, operation, context).unwrap_err(),
                HypermeshError::VertexIndexOutOfBounds {
                    index: 1,
                    vertex_count: 1,
                }
            );
        }
    }
}

#[test]
/// Drills a box with a 16-sided sampled cylinder and compares projected volume to the polygonal formula.
/// Checks certified approximate-policy execution, edge pairing and repeated strict result equality;
/// the `1e-9` volume bound does not assert fidelity to an analytic circular cylinder.
fn drill_cylinder_completes_certifiably_with_either_context() {
    let body = solid::cuboid(Real::from(12), Real::from(12), Real::from(4))
        .expect("valid primitive fixture");
    let drill = solid::cylinder(Real::from(2), Real::from(6), 16)
        .expect("valid primitive fixture")
        .translated(Real::from(6), Real::from(6), Real::from(-1))
        .expect("valid transform fixture");
    let strict = body.try_difference(&drill).unwrap();
    assert!(!strict.triangles.is_empty());
    let outcome = body
        .try_difference_with_context(&drill, GeometryContext::APPROXIMATE_512)
        .unwrap();
    assert_eq!(outcome.certainty, GeometryCertainty::Certified);
    assert!(!outcome.value.triangles.is_empty());
    assert!(
        outcome
            .value
            .has_paired_geometric_edges(&GeometryContext::APPROXIMATE_512.mesh_context())
            .unwrap()
            .into_value()
    );
    let expected_volume = 12.0 * 12.0 * 4.0
        - 4.0 * (16.0 / 2.0) * 2.0_f64.powi(2) * (std::f64::consts::TAU / 16.0).sin();
    assert!((signed_volume(&outcome.value) - expected_volume).abs() < 1e-9);
    let repeated = body
        .try_difference_with_context(&drill, GeometryContext::STRICT)
        .unwrap();
    assert_eq!(repeated.certainty, GeometryCertainty::Certified);
    assert_eq!(repeated.value, strict);
}
