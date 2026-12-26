//! Check the authored curve and scalar families in the mixed-geometry benchmark
//! and exercise the native Boolean operations on its source and rotated cells.

/// Use the same native cell generator and memory-tier workload as the benchmark.
#[path = "../benches/common/pathological.rs"]
mod pathological_fixture;
/// Evaluate the fixture under an explicit strict policy.
mod support;
use support::IntoCertified;

#[path = "support/boolean_membership.rs"]
mod boolean_membership;
#[path = "support/boolean_results.rs"]
mod boolean_results;
use boolean_results::{BOOLEAN_OPERATIONS, check_locations};

use std::collections::HashSet;
use std::num::NonZeroUsize;

use hypercurve::RegionPointLocation::{Boundary, Inside, Outside};
use hypercurve::{CurveFamily2, CurveRegionBooleanResults2, Point2, PredicatePolicy};
use pathological_fixture::build_native_cell;
use pathological_fixture::{CrossSuiteDataset, MemoryTier, NativeDataset};

/// Check the eight source-path families, the named scalar samples and the rotated boundary.
#[test]
fn pathological_cell_covers_every_curve_and_real_representation_family() {
    let cell = build_native_cell(0);
    let families = cell
        .source_path
        .curves()
        .iter()
        .map(|curve| curve.family())
        .collect::<HashSet<_>>();
    assert_eq!(
        families,
        HashSet::from([
            CurveFamily2::Line,
            CurveFamily2::CircularArc,
            CurveFamily2::QuadraticBezier,
            CurveFamily2::CubicBezier,
            CurveFamily2::RationalQuadraticBezier,
            CurveFamily2::RationalBezier,
            CurveFamily2::PolynomialBSpline,
            CurveFamily2::Nurbs,
        ])
    );

    let representation_names = cell
        .representations
        .iter()
        .map(|sample| sample.name)
        .collect::<HashSet<_>>();
    assert_eq!(representation_names.len(), cell.representations.len());
    for required in [
        "small_integer_rational",
        "fraction_rational",
        "multi_limb_integer_rational",
        "multi_limb_fraction_rational",
        "f32_dyadic_rational",
        "f64_dyadic_rational",
        "pi",
        "pi_power",
        "pi_inverse",
        "exp_rational",
        "pi_exp",
        "pi_inverse_exp",
        "constant_product",
        "constant_offset",
        "square_root",
        "pi_square_root",
        "constant_product_square_root",
        "natural_logarithm",
        "logarithm_affine",
        "logarithm_product",
        "log10",
        "log2",
        "sin_pi_rational",
        "tan_pi_rational",
        "opaque_computable",
    ] {
        assert!(
            representation_names.contains(required),
            "missing {required}"
        );
    }

    assert_eq!(cell.source.len(), 1);
    assert_eq!(cell.rotated.len(), 1);
    assert_ne!(cell.source_path.start(), cell.rotated_path.start());
}

/// In the first grid row each source contains the open rectangle
/// `(0,64) × (0,16)` and lies in `[0,64] × [−4,20]` in local coordinates.
/// The semicircle has radius four and the positive-weight Bézier and
/// spline spans stay in their control hulls. Inverse rotation about
/// (32,8) after subtracting (1/3,1/7) takes (32,8) and (47,28) inside
/// the open rectangle. It takes the other probes above y = 20.
/// Check all four membership combinations and the left boundary.
fn check_native_cell(index: usize, batch: &CurveRegionBooleanResults2) {
    assert!(index < 1024);
    let origin = i64::try_from(index).unwrap() * 96;
    for op in BOOLEAN_OPERATIONS {
        assert!(!batch.region(op).is_empty(), "cell {index}, {op:?}");
    }
    for (x, y, left, right) in [
        (32, 8, Inside, Inside),
        (4, 8, Inside, Outside),
        (47, 28, Outside, Inside),
        (4, 28, Outside, Outside),
        (0, 8, Boundary, Outside),
    ] {
        let point = Point2::new((origin + x).into(), y.into());
        let expected = boolean_membership::expected_locations(left, right).unwrap();
        check_locations(batch, &point, expected)
            .unwrap_or_else(|error| panic!("cell {index}, local ({x}, {y}): {error}"));
    }
}

/// Cell zero admits all four native Boolean results and all four polygonal projection operations.
#[test]
fn pathological_cell_reaches_curved_intersections_and_decidable_polygon_booleans() {
    let cell = build_native_cell(0);
    let policy = PredicatePolicy::STRICT;
    {
        let evidence =
            crate::support::under(&policy, || cell.source.intersect_boundaries(&cell.rotated))
                .expect("all-family intersections are evidenceable")
                .into_certified();
        assert!(evidence.blockers().is_empty());
        let results = crate::support::under(&policy, || cell.source.boolean_regions(&cell.rotated))
            .expect("all-family immediate curved Booleans are decided")
            .into_certified();
        assert!(results.authored_carrier_pair_count() > 0);
        assert!(results.candidate_carrier_pair_count() > 0);
        assert!(
            results.topology_point_classification_count() < results.topology_fragment_count(),
            "certified interior transversal contacts should reuse adjacent fragment classification"
        );
        check_native_cell(0, &results);
    }

    for operation in BOOLEAN_OPERATIONS {
        let projected = crate::support::under(&policy, || {
            cell.source_projection
                .boolean_region(&cell.rotated_projection, operation)
        })
        .expect("projected cell zero has a regularized result")
        .into_certified();
        assert!(!projected.is_empty(), "{operation:?}");
    }
}

/// Cell two keeps π as a conic weight through native intersection and four Boolean selections.
#[test]
fn pathological_pi_weight_conic_decides_native_booleans_without_projection() {
    // Cell two assigns the exact transcendental value pi to both authored
    // rational-quadratic weights. Its conic/cubic contacts formerly reached
    // root isolation but blocked while forcing the Real-coefficient roots
    // through the rational-coefficient algebraic-number image package.
    let cell = build_native_cell(2);
    let policy = PredicatePolicy::STRICT;
    let evidence =
        crate::support::under(&policy, || cell.source.intersect_boundaries(&cell.rotated))
            .expect("pi-weight conic/cubic intersections retain exact evidence")
            .into_certified();
    assert!(evidence.blockers().is_empty(), "{:#?}", evidence.blockers());

    let results = crate::support::under(&policy, || cell.source.boolean_regions(&cell.rotated))
        .expect("pi-weight all-family pair completes immediate exact Booleans")
        .into_certified();
    check_native_cell(2, &results);
}

/// The two benchmark consumers can cap a large tier without changing the tier label.
#[test]
fn native_and_cross_suite_benchmarks_honor_the_explicit_cell_limit() {
    let limit = Some(NonZeroUsize::MIN);
    let tier = MemoryTier::Gib1;
    let native = NativeDataset::build(tier, limit);
    let sampled = CrossSuiteDataset::build(tier, limit);
    assert_eq!(native.tier, tier);
    assert_eq!(sampled.tier, tier);
    assert_eq!(native.cells.len(), 1);
    assert_eq!(sampled.cells.len(), 1);
}

/// The uncapped 100 MiB tier has 67 cells. Each must complete the native intersection query
/// and certify the four Boolean selections at independent local probes.
/// These probes distinguish operations without proving the whole boundary.
#[test]
fn full_pathological_native_workload_decides_all_268_exact_booleans() {
    let dataset = NativeDataset::build(MemoryTier::Mib100, None);
    let policy = PredicatePolicy::STRICT;
    let mut decided = 0_usize;

    for (cell_index, cell) in dataset.cells.iter().enumerate() {
        let evidence =
            crate::support::under(&policy, || cell.source.intersect_boundaries(&cell.rotated))
                .unwrap_or_else(|error| {
                    panic!("pathological cell {cell_index} failed exact intersections: {error}")
                })
                .into_certified();
        assert!(
            evidence.blockers().is_empty(),
            "pathological cell {cell_index} retained blockers: {:#?}",
            evidence.blockers()
        );

        let results = crate::support::under(&policy, || cell.source.boolean_regions(&cell.rotated))
            .unwrap_or_else(|error| {
                panic!("pathological cell {cell_index} immediate Booleans failed: {error}")
            })
            .into_certified();
        check_native_cell(cell_index, &results);
        decided += BOOLEAN_OPERATIONS.len();
    }

    assert_eq!(dataset.cells.len(), 67);
    assert_eq!(decided, 268);
}
