//! Independent area and grid witnesses for both copper balance rules.

use super::coverage_regressions::{remote, strip};
use super::tests::{region, square};
use super::*;
use crate::geometry::regions_to_profile;
use crate::scalar::scalar;

/// Review a pair on a four-unit grid with an inclusive ratio limit of three.
fn local(a: PcbRegion, b: PcbRegion, minimum: &str) -> Vec<Violation> {
    local_copper_density_readiness(
        &[("A".into(), a), ("B".into(), b)],
        &4.into(),
        &3.into(),
        &scalar(minimum),
    )
}

/// Require exactly one local warning and its ordered sparse and dense layers.
fn warning<'a>(rows: &'a [Violation], layers: [&str; 2]) -> &'a Violation {
    assert_eq!(rows.len(), 1, "{rows:?}");
    assert_eq!(rows[0].check, "local-copper-density-readiness", "{rows:?}");
    assert_eq!(rows[0].severity, Severity::Warning);
    assert_eq!(rows[0].layers, layers);
    &rows[0]
}

/// Two identical one-unit strips fill only one quarter of the window.
/// Warming the retained report must not change the regularized measure.
#[test]
fn repeated_flashes_cannot_hide_imbalance() {
    let land = strip(0., 1.);
    let pair = regions_to_profile(&[&land, &land], None).unwrap();
    assert_eq!(pair.try_to_multipolygon().unwrap().0.len(), 2);
    let rows = local(pair, strip(0., 4.), "0.001");
    let row = warning(&rows, ["A", "B"]);
    assert!(row.message.as_ref().unwrap().contains("4.000"));
    assert_eq!(row.total_area, 16.);
    assert_eq!(row.locations, [[0., 0.]]);
}

/// Overlap contributes once. The two strips together occupy 5/16 of
/// the window and therefore exceed the factor-three cutoff against a full fill.
#[test]
fn overlapping_flashes_cannot_hide_imbalance() {
    let pair = regions_to_profile(&[&strip(0., 1.), &strip(0.25, 1.)], None).unwrap();
    let rows = local(pair, strip(0., 4.), "0.001");
    assert!(
        warning(&rows, ["A", "B"])
            .message
            .as_ref()
            .unwrap()
            .contains("3.200")
    );
}

/// A square frame fills eight cells completely and leaves its center
/// empty. Equal full cells cannot mask the single void.
#[test]
fn hole_remains_local() {
    let board = region("B", vec![square(0., 0., 12., 12.)]);
    let hole = region("H", vec![square(4., 4., 8., 8.)]);
    let frame = difference_for_check(&board, &hole, "fixture", vec!["B".into()]).unwrap();
    let rows = local(frame, board, "0.001");
    let row = warning(&rows, ["A", "B"]);
    assert_eq!(row.locations, [[6., 6.]]);
    assert_eq!(row.total_area, 16.);
}

/// Zero is a valid cutoff. The smaller final cell has width one and
/// height four. A positive fill over zero exceeds any finite ratio.
#[test]
fn uncovered_partial_cell() {
    let rows = local(strip(0., 4.), strip(0.5, 5.), "0");
    let row = warning(&rows, ["A", "B"]);
    assert_eq!(row.locations, [[2.5, 0.]]);
    assert_eq!(row.total_area, 4.);
    assert!(row.message.as_ref().unwrap().contains("unbounded"));
}

/// A square-unit cutoff must never serve as a dimensionless density.
/// The area-four strip passes a cutoff of two and the density ratio is four.
#[test]
fn area_is_not_a_density_floor() {
    warning(&local(strip(0., 1.), strip(0., 4.), "2"), ["A", "B"]);
}

/// A report is unnecessary for equality, even outside binary64 range.
#[test]
fn native_match_without_projection() {
    assert!(local(remote(), remote(), "0").is_empty());
}

/// A failed source must block comparison, even opposite a good layer.
#[test]
fn construction_failure_is_not_zero() {
    let rows = local(
        strip(0., 1.).with_exact_construction_error("failed"),
        strip(0., 4.),
        "0",
    );
    assert_eq!(rows.len(), 1);
    assert_eq!(rows[0].check, "geometry-uncertainty");
}

/// Both rules require a strict decision at the ratio boundary.
#[test]
fn unknown_ratio_limit_never_clears_a_window() {
    let layers = [("A".into(), strip(0., 1.)), ("B".into(), strip(0., 4.))];
    let limit = scalar("4") + crate::test_support::terminal_zero(0.into());
    for rows in [
        copper_balance(&layers, &limit, &0.into()),
        local_copper_density_readiness(&layers, &4.into(), &limit, &0.into()),
    ] {
        assert_eq!(rows.len(), 1, "{rows:?}");
        assert_eq!(rows[0].check, "geometry-uncertainty");
    }
}

/// The grid bisects a radius-one disk. Each covered half has area π/2
/// inside a full area-sixteen cell, for a ratio of 32/π.
#[test]
fn bisect_a_native_disk() {
    let disk = PcbRegion::new(
        crate::geometry::circle_region(&[4.into(), 0.into()], &1.into()).unwrap(),
        None,
    );
    let rows = local(disk, strip(4., 8.), "0");
    assert_eq!(rows.len(), 2, "{rows:?}");
    for (index, row) in rows.iter().enumerate() {
        let row = warning(std::slice::from_ref(row), ["A", "B"]);
        assert_eq!(row.locations, [[2. + 4. * index as f64, 0.]]);
        assert!(row.message.as_ref().unwrap().contains("10.186"), "{row:?}");
    }
}

/// The hypotenuse runs from (0,4) to (8,0). Areas under it in the
/// two aligned cells are twelve and four. Shifting the reference down
/// two units exposes a second triangle of area four in an area-eight cell.
#[test]
fn clip_the_triangle_instead_of_spreading_its_area() {
    let contour = LineString(vec![
        Coord { x: 0., y: 0. },
        Coord { x: 8., y: 0. },
        Coord { x: 0., y: 4. },
        Coord { x: 0., y: 0. },
    ]);
    let triangle = region("A", vec![Polygon::new(contour, Vec::new())]);
    let full = region("B", vec![square(0., 0., 8., 4.)]);
    let aligned = local(triangle.clone(), full, "0");
    let hit = warning(&aligned, ["A", "B"]);
    assert_eq!(hit.locations, [[6., 2.]]);
    assert!(hit.message.as_ref().unwrap().contains("4.000"));

    let rows = local(triangle, strip(4., 8.), "0");
    assert_eq!(rows.len(), 2, "{rows:?}");
    let upper = warning(&rows[1..], ["B", "A"]);
    assert_eq!(upper.locations, [[2., 3.]]);
    assert_eq!(upper.total_area, 8.);
    assert!(upper.message.as_ref().unwrap().contains("unbounded"));
    let hit = warning(&rows[..1], ["A", "B"]);
    assert_eq!(hit.locations, [[6., 0.]]);
    assert!(hit.message.as_ref().unwrap().contains("4.000"));
}

/// Zero-width disables the rule. An unresolved width cannot certify that exit.
#[test]
fn disable_only_on_decided_width() {
    let layers = [("A".into(), strip(0., 1.)), ("B".into(), strip(0., 4.))];
    let run = |side| local_copper_density_readiness(&layers, &side, &3.into(), &0.into());
    assert!(run(0.into()).is_empty());
    assert!(run((-1).into()).is_empty());
    let rows = run(crate::test_support::terminal_zero(0.into()));
    assert_eq!(rows.len(), 1);
    assert_eq!(rows[0].check, "geometry-uncertainty");
}

/// At a half-window gap the ratio test is strict. Input order breaks
/// equal extrema, first for sparse and last for dense.
#[test]
fn half_gap_and_exact_ratio_boundary() {
    let layers = [
        ("A".into(), strip(0., 2.)),
        ("B".into(), strip(0., 4.)),
        ("C".into(), strip(0., 2.)),
        ("D".into(), strip(0., 4.)),
    ];
    let run = |limit| local_copper_density_readiness(&layers, &4.into(), &limit, &0.into());
    assert!(run(2.into()).is_empty());
    warning(&run(scalar("1.999999999999999999999")), ["A", "D"]);
    let rows = copper_balance(&layers, &1.into(), &0.into());
    assert_eq!(rows.len(), 1);
    assert_eq!(rows[0].layers, ["A", "B"]);
    assert!(copper_balance(&layers, &2.into(), &0.into()).is_empty());
}

/// Every selected component and each cell must strictly exceed the cutoff.
/// Two sub-threshold authored halves can jointly qualify after regularization.
#[test]
fn select_the_union_before_clipping() {
    let a = regions_to_profile(&[&strip(-0.25, 0.5), &strip(0.25, 0.5)], None).unwrap();
    let b = strip(0., 4.);
    warning(&local(a.clone(), b.clone(), "2"), ["A", "B"]);
    assert!(local(a, b, "4").is_empty());
    assert!(local(strip(0., 4.), strip(0.5, 5.), "4").is_empty());
}

/// Skip an enormous empty gap. Both distant cells need reports that fail
/// independently. A nearby warning must survive with its own coordinates.
#[test]
fn sparse_grid_retains_independent_projection_failures() {
    let remote = PcbRegion::new(
        crate::geometry::rectangle_region(
            &[scalar("1e400") + scalar("2"), 0.into()],
            &[8.into(), 4.into()],
            &0.into(),
        )
        .unwrap(),
        None,
    );
    let rows = local(strip(0., 4.), remote, "0");
    assert_eq!(rows.len(), 3, "{rows:?}");
    assert_eq!(warning(&rows[..1], ["B", "A"]).locations, [[0., 0.]]);
    for row in &rows[1..] {
        assert_eq!(row.check, "geometry-uncertainty");
        assert_eq!(row.subjects[0].kind, "density-window");
        assert!(row.message.as_ref().unwrap().contains("finite report"));
    }
    assert_ne!(rows[1].id, rows[2].id);
    assert_ne!(rows[1].evidence_id, rows[2].evidence_id);
}

/// A cell of width four at 10^20 has just one representable display X.
/// A collapsed box cannot stand in for the window in a spatial finding.
#[test]
fn reject_a_collapsed_report() {
    let land = |width| {
        PcbRegion::new(
            crate::geometry::rectangle_region(
                &[scalar("1e20"), 0.into()],
                &[width, 4.into()],
                &0.into(),
            )
            .unwrap(),
            None,
        )
    };
    let rows = local(land(1.into()), land(4.into()), "0");
    assert_eq!(rows.len(), 1);
    assert_eq!(rows[0].check, "geometry-uncertainty");
    assert!(rows[0].message.as_ref().unwrap().contains("display area"));
}

/// Warm components and successful native area queries still obey shared
/// work denial. Reusing the same owners in a fresh scope reproduces both
/// warnings, including under an approximate outer policy.
#[test]
fn warm_density_obeys_shared_denial_and_retry() {
    let layers = [("A".into(), strip(0., 1.)), ("B".into(), strip(0., 4.))];
    let run = || {
        [
            copper_balance(&layers, &3.into(), &0.into()),
            local_copper_density_readiness(&layers, &4.into(), &3.into(), &0.into()),
        ]
    };
    let warm = run();
    assert_eq!(warm[0].len(), 1);
    assert_eq!(warm[0][0].check, "copper-balance-readiness");
    warning(&warm[1], ["A", "B"]);
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for rows in run() {
                assert_eq!(rows.len(), 1);
                assert_eq!(rows[0].check, "geometry-uncertainty");
            }
        },
    );
    assert!(denied.result.is_err());
    let expected = serde_json::to_vec(&warm).unwrap();
    assert_eq!(expected, serde_json::to_vec(&run()).unwrap());
    let retry = hypercurve::evaluate_under(hyperlimit::PredicatePolicy::APPROXIMATE_512, run)
        .certified()
        .unwrap();
    assert_eq!(expected, serde_json::to_vec(&retry).unwrap());
}

/// Empty copper cannot supply a positive denominator even when the
/// caller passes a negative area cutoff. Compare the two real fills.
#[test]
fn empty_layer_never_supplies_a_global_denominator() {
    let layers = [
        ("empty".into(), crate::geometry::empty_profile(None)),
        ("A".into(), strip(0., 1.)),
        ("B".into(), strip(0., 4.)),
    ];
    let rows = copper_balance(&layers, &3.into(), &(-1).into());
    assert_eq!(rows.len(), 1);
    assert_eq!(rows[0].check, "copper-balance-readiness");
    assert_eq!(rows[0].layers, ["A", "B"]);
}

/// None of the 160,000 full cells can exceed the area gate. The same
/// geometric exclusion must not hide an invalid copper source.
#[test]
fn exclude_the_whole_grid_only_after_validation() {
    let run = |top| {
        local_copper_density_readiness(
            &[("A".into(), top), ("B".into(), strip(0., 4.))],
            &scalar("0.01"),
            &3.into(),
            &scalar("0.0001"),
        )
    };
    let land = strip(0., 1.);
    assert!(run(land.clone()).is_empty());
    let rows = run(land.with_exact_construction_error("bad source"));
    assert_eq!(rows.len(), 1);
    assert_eq!(rows[0].check, "geometry-uncertainty");
}

/// Compare full copper against a central quarter-width strip inside
/// a single trimmed window. Supply the side in the native scalar domain
/// so a width beyond the binary64 range is still an admissible input.
fn trimmed_window(left: f64, right: f64, height: f64, side: Scalar) -> Vec<Violation> {
    let narrow = square(left * 0.25, 0., right * 0.25, height);
    let full = square(left, 0., right, height);
    let layers = [
        ("A".into(), region("A", vec![narrow])),
        ("B".into(), region("B", vec![full])),
    ];
    local_copper_density_readiness(&layers, &side, &3.into(), &0.into())
}

/// The width 2^1024 overflows by itself, but multiplication by the
/// clipped height of one half gives a finite report and a centered marker.
#[test]
fn density_window_survives_width_overflow() {
    let edge = 2_f64.powi(1023);
    let side = Scalar::try_from(edge).unwrap() * Scalar::from(2);
    let rows = trimmed_window(-edge, edge, 0.5, side);
    let row = warning(&rows, ["A", "B"]);
    assert_eq!(row.total_area, edge);
    assert_eq!(row.locations, [[0., 0.25]]);
    assert_eq!(
        row.polygons[0].exterior,
        [
            [-edge, 0.],
            [edge, 0.],
            [edge, 0.5],
            [-edge, 0.5],
            [-edge, 0.]
        ]
    );
}

/// The width is halfway between 1 and its successor. Multiplying by
/// 3/2 first moves the product three quarters of an ulp above 1.5.
#[test]
fn density_window_rounds_once() {
    let left = -2_f64.powi(-53);
    let rows = trimmed_window(left, 1., 1.5, 2.into());
    let row = warning(&rows, ["A", "B"]);
    let expected = 1.5 + f64::EPSILON;
    assert_eq!(row.polygons[0].area, expected);
    assert_eq!(row.total_area, expected);
    assert_eq!(row.polygons[0].exterior[0], [left, 0.]);
    assert!(row.message.as_deref().unwrap().contains("4.000"));
}

/// A width of three at 2^53 projects to four. Classify by the
/// native 3:3/4 fill and publish the area of the emitted rectangle.
#[test]
fn density_window_uses_projected_corners_after_the_native_decision() {
    let left = 2_f64.powi(53);
    let center = Scalar::try_from(left).unwrap() + scalar("1.5");
    let land = |width| {
        PcbRegion::new(
            crate::geometry::rectangle_region(
                &[center.clone(), scalar("0.5")],
                &[width, 1.into()],
                &0.into(),
            )
            .unwrap(),
            None,
        )
    };
    let layers = [
        ("A".into(), land(scalar("0.75"))),
        ("B".into(), land(3.into())),
    ];
    let run = |limit| local_copper_density_readiness(&layers, &4.into(), &limit, &0.into());
    assert!(run(4.into()).is_empty());
    let rows = run(3.into());
    let row = warning(&rows, ["A", "B"]);
    assert_eq!(row.locations, [[left + 2., 0.5]]);
    assert_eq!(row.polygons[0].exterior[0], [left, 0.]);
    assert_eq!(row.polygons[0].exterior[2], [left + 4., 1.]);
    assert_eq!(row.total_area, 4.);
}

/// Underflow at an even tie and genuine overflow both prevent a
/// positive finite spatial warning. Neither case erases the cell.
#[test]
fn density_window_preserves_unrepresentable_area_failures() {
    for (edge, height) in [(f64::from_bits(4), 0.0625), (2_f64.powi(1023), 2.)] {
        let rows = trimmed_window(
            -edge,
            edge,
            height,
            Scalar::try_from(edge).unwrap() * Scalar::from(2) + Scalar::one(),
        );
        assert_eq!(rows.len(), 1);
        let row = &rows[0];
        assert_eq!(row.check, "geometry-uncertainty");
        assert_eq!(row.severity, Severity::Error);
        assert_eq!(row.layers, ["A", "B"]);
        assert_eq!(row.subjects[0].kind, "density-window");
        assert_eq!(row.subjects[0].id, "0,0");
        assert!(row.polygons.is_empty() && row.locations.is_empty());
        assert!(
            row.message
                .as_deref()
                .unwrap()
                .contains("density-window-report")
        );
    }
}
