//! Compare public geometry calls on shared fixtures. Rows retain each
//! implementation's own numeric model, output representation and guarantees.
//! See ../COMPARATIVE_BENCHMARKS.md for selection, checks and interpretation.

/// Shared timing and completion checks, also exercised by integration tests.
#[path = "../benches/common/comparative_runner.rs"]
mod comparative_runner;
use crate::support::IntoCertified;
use comparative_runner::{Runner, completed};

/// Observe predicate receipts on the principal API under the requested policy.
#[path = "../tests/support/mod.rs"]
mod support;
use hypercurve::CurveFamily2;
/// Native mixed-family cells and their common finite projections.
#[path = "../benches/common/pathological.rs"]
mod pathological_fixture;

use std::env;
use std::hint::black_box;

use cavalier_contours::polyline::{
    BooleanOp as CavalierBooleanOp, PlineSource, PlineSourceMut, Polyline,
};
use curvo::prelude::{
    CurveOffsetOption as CurvoCurveOffsetOption, Interpolation as _, Intersects as _,
    NurbsCurve2D as CurvoNurbsCurve2D, Offset as CurvoOffset, Split as _,
};
use geo::{BooleanOps as _, Coord, LineString, Polygon};
use hypercurve::{
    BezierAlgebraicParameter2, BezierParameterInterval, BezierParameterPolynomial, CurvePoint2,
    Similarity2,
};
use hypercurve::{
    BezierParallelVerificationOptions, BooleanOp, BulgeVertex2, Contour2, CubicBezier2, Curve2,
    CurveIntersectionResult2, CurvePath2, CurveRegion2, CurveRegionLoopRole, FillRule, LineSeg2,
    NurbsCurve2, OffsetCornerStyle2, Point2, PredicatePolicy, RationalBezier2, Real,
};
use i_overlay::core::fill_rule::FillRule as OverlayFillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::float::single::SingleFloatOverlay;
use nalgebra::{Point2 as NalgebraPoint2, Point3};

use pathological_fixture::{CrossSuiteDataset, MemoryTier, selected_tiers};

/// Set selections shared by the adapters. Each engine retains its own
/// fill, precision and output normalization conventions.
#[derive(Clone, Copy)]
enum CommonBooleanOp {
    /// Keep material from either operand.
    Union,
    /// Keep material common to both operands.
    Intersection,
    /// Remove the second operand from the first.
    Difference,
    /// Keep material belonging to exactly one operand.
    Xor,
}

impl CommonBooleanOp {
    /// Preserve operand order when selecting the native region operation.
    const fn hypercurve(self) -> BooleanOp {
        match self {
            Self::Union => BooleanOp::Union,
            Self::Intersection => BooleanOp::Intersection,
            Self::Difference => BooleanOp::Difference,
            Self::Xor => BooleanOp::Xor,
        }
    }
}

/// Embed a finite binary64 fixture coordinate exactly. Nonfinite input panics.
fn real(value: f64) -> Real {
    Real::try_from(value).expect("finite benchmark coordinate")
}

/// Connect the supplied vertices cyclically with zero bulges. Invalid
/// line contours fail during fixture setup.
fn hypercurve_contour(points: &[[f64; 2]]) -> Contour2 {
    let vertices = points
        .iter()
        .map(|point| {
            BulgeVertex2::new(
                Point2::new(real(point[0]), real(point[1])),
                Real::from(0_i8),
            )
        })
        .collect::<Vec<_>>();
    Contour2::from_bulge_vertices(&vertices).expect("valid hypercurve benchmark contour")
}

/// Assign one signed bulge to each outgoing edge, including the closing
/// edge. Reject mismatched lengths and invalid circular or linear spans.
fn hypercurve_line_arc_contour(points: &[[f64; 2]], bulges: &[f64]) -> Contour2 {
    assert_eq!(points.len(), bulges.len());
    let vertices = points
        .iter()
        .zip(bulges)
        .map(|(point, bulge)| {
            BulgeVertex2::new(Point2::new(real(point[0]), real(point[1])), real(*bulge))
        })
        .collect::<Vec<_>>();
    Contour2::from_bulge_vertices(&vertices).expect("valid line/arc benchmark contour")
}

/// Admit a single straight-sided material contour for the Boolean fixture.
/// Invalid geometry aborts setup before a row can be timed.
fn hypercurve_region(points: &[[f64; 2]]) -> CurveRegion2 {
    CurveRegion2::try_from_native_material_contours(vec![hypercurve_contour(points)])
        .expect("valid unified hypercurve benchmark region")
}

/// Build a closed binary64 peer contour with one bulge per outgoing edge.
/// Omitting bulges makes every edge straight.
fn cavalier_polyline(points: &[[f64; 2]], bulges: Option<&[f64]>) -> Polyline<f64> {
    if let Some(values) = bulges {
        assert_eq!(points.len(), values.len());
    }
    let mut polyline = Polyline::new_closed();
    for (index, point) in points.iter().enumerate() {
        polyline.add(
            point[0],
            point[1],
            bulges.map_or(0.0, |values| values[index]),
        );
    }
    polyline
}

/// Close a nonempty binary64 ring by repeating its first vertex. These
/// fixtures have no authored holes and omit the closing copy on input.
fn geo_polygon(points: &[[f64; 2]]) -> Polygon<f64> {
    let mut coordinates = points
        .iter()
        .map(|point| Coord {
            x: point[0],
            y: point[1],
        })
        .collect::<Vec<_>>();
    coordinates.push(coordinates[0]);
    Polygon::new(LineString::new(coordinates), Vec::new())
}

/// Run one certified region selection and count all retained fragments.
/// The count can be zero on a successful empty result.
fn hypercurve_boolean_result_size(
    first: &CurveRegion2,
    second: &CurveRegion2,
    operation: CommonBooleanOp,
    policy: &PredicatePolicy,
) -> usize {
    let operation = operation.hypercurve();
    let result = crate::support::under(policy, || first.boolean_region(second, operation))
        .expect("hypercurve boolean benchmark completes")
        .into_certified();
    region_weight(&result)
}

/// Count all vertices on both positive and negative output polylines.
fn cavalier_boolean_result_size(
    first: &Polyline<f64>,
    second: &Polyline<f64>,
    operation: CommonBooleanOp,
) -> usize {
    let operation = match operation {
        CommonBooleanOp::Union => CavalierBooleanOp::Or,
        CommonBooleanOp::Intersection => CavalierBooleanOp::And,
        CommonBooleanOp::Difference => CavalierBooleanOp::Not,
        CommonBooleanOp::Xor => CavalierBooleanOp::Xor,
    };
    let result = first.boolean(second, operation);
    result
        .pos_plines
        .iter()
        .chain(result.neg_plines.iter())
        .map(|result| result.pline.vertex_count())
        .sum()
}

/// Apply even-odd clipping directly to binary64 rings and count vertices
/// across every returned shape and contour.
fn ioverlay_boolean_result_size(
    first: &Vec<[f64; 2]>,
    second: &Vec<[f64; 2]>,
    operation: CommonBooleanOp,
) -> usize {
    let operation = match operation {
        CommonBooleanOp::Union => OverlayRule::Union,
        CommonBooleanOp::Intersection => OverlayRule::Intersect,
        CommonBooleanOp::Difference => OverlayRule::Difference,
        CommonBooleanOp::Xor => OverlayRule::Xor,
    };
    first
        .overlay(second, operation, OverlayFillRule::EvenOdd)
        .iter()
        .flatten()
        .map(Vec::len)
        .sum()
}

/// Count exterior and interior coordinates, including Geo’s closing copies.
fn geo_boolean_result_size(
    first: &Polygon<f64>,
    second: &Polygon<f64>,
    operation: CommonBooleanOp,
) -> usize {
    let result = match operation {
        CommonBooleanOp::Union => first.union(second),
        CommonBooleanOp::Intersection => first.intersection(second),
        CommonBooleanOp::Difference => first.difference(second),
        CommonBooleanOp::Xor => first.xor(second),
    };
    result
        .iter()
        .map(|polygon| {
            polygon.exterior().0.len()
                + polygon
                    .interiors()
                    .iter()
                    .map(|ring| ring.0.len())
                    .sum::<usize>()
        })
        .sum()
}

/// Prepare a pair of simple rings and check for a boundary in all four
/// adapters before timing selected rows. Counts can differ across adapters.
fn benchmark_boolean_case(
    runner: &mut Runner,
    name: &str,
    first_points: Vec<[f64; 2]>,
    second_points: Vec<[f64; 2]>,
    operation: CommonBooleanOp,
) {
    if !runner.group_enabled(name) {
        return;
    }
    let hypercurve_first = hypercurve_region(&first_points);
    let hypercurve_second = hypercurve_region(&second_points);
    let cavalier_first = cavalier_polyline(&first_points, None);
    let cavalier_second = cavalier_polyline(&second_points, None);
    let geo_first = geo_polygon(&first_points);
    let geo_second = geo_polygon(&second_points);
    let policy = PredicatePolicy::STRICT;

    let hypercurve_result_size =
        hypercurve_boolean_result_size(&hypercurve_first, &hypercurve_second, operation, &policy);
    assert_ne!(
        hypercurve_result_size, 0,
        "hypercurve {name} fixture must produce a boundary",
    );
    assert_ne!(
        cavalier_boolean_result_size(&cavalier_first, &cavalier_second, operation),
        0,
        "cavalier_contours {name} fixture must produce a boundary",
    );
    assert_ne!(
        ioverlay_boolean_result_size(&first_points, &second_points, operation),
        0,
        "i_overlay {name} fixture must produce a boundary",
    );
    assert_ne!(
        geo_boolean_result_size(&geo_first, &geo_second, operation),
        0,
        "geo {name} fixture must produce a boundary",
    );

    runner.measure(name, "hypercurve", || {
        hypercurve_boolean_result_size(
            black_box(&hypercurve_first),
            black_box(&hypercurve_second),
            operation,
            &policy,
        )
    });
    runner.measure(name, "cavalier_contours", || {
        cavalier_boolean_result_size(
            black_box(&cavalier_first),
            black_box(&cavalier_second),
            operation,
        )
    });
    runner.measure(name, "i_overlay", || {
        ioverlay_boolean_result_size(
            black_box(&first_points),
            black_box(&second_points),
            operation,
        )
    });
    runner.measure(name, "geo", || {
        geo_boolean_result_size(black_box(&geo_first), black_box(&geo_second), operation)
    });
}

/// Alternate outer and inner radii around an even number of binary64 angles.
/// The open vertex list omits the duplicate closing point. Odd counts panic.
fn star_polygon(
    vertex_count: usize,
    center_x: f64,
    center_y: f64,
    outer_radius: f64,
    inner_radius: f64,
    rotation: f64,
) -> Vec<[f64; 2]> {
    assert_eq!(vertex_count % 2, 0);
    (0..vertex_count)
        .map(|index| {
            let angle = rotation + std::f64::consts::TAU * index as f64 / vertex_count as f64;
            let radius = if index % 2 == 0 {
                outer_radius
            } else {
                inner_radius
            };
            [
                center_x + radius * angle.cos(),
                center_y + radius * angle.sin(),
            ]
        })
        .collect()
}

/// Union overlapping rectangles and intersect three sizes of star pairs.
/// All adapters receive the same finite coordinates at each size.
fn benchmark_polygon_booleans(runner: &mut Runner) {
    benchmark_boolean_case(
        runner,
        "polygon_boolean/rectangles_union",
        vec![[0.0, 0.0], [400.0, 0.0], [400.0, 300.0], [0.0, 300.0]],
        vec![
            [200.0, -100.0],
            [600.0, -100.0],
            [600.0, 200.0],
            [200.0, 200.0],
        ],
        CommonBooleanOp::Union,
    );
    benchmark_boolean_case(
        runner,
        "polygon_boolean/star64_intersection",
        star_polygon(64, 0.0, 0.0, 100.0, 72.0, 0.0),
        star_polygon(64, 18.0, 7.0, 96.0, 68.0, std::f64::consts::PI / 64.0),
        CommonBooleanOp::Intersection,
    );
    benchmark_boolean_case(
        runner,
        "polygon_boolean/star256_intersection",
        star_polygon(256, 0.0, 0.0, 100.0, 72.0, 0.0),
        star_polygon(256, 18.0, 7.0, 96.0, 68.0, std::f64::consts::PI / 256.0),
        CommonBooleanOp::Intersection,
    );
    benchmark_boolean_case(
        runner,
        "polygon_boolean/star1024_intersection",
        star_polygon(1024, 0.0, 0.0, 100.0, 72.0, 0.0),
        star_polygon(1024, 18.0, 7.0, 96.0, 68.0, std::f64::consts::PI / 1024.0),
        CommonBooleanOp::Intersection,
    );
}

/// Compare one four-result region batch with four separate binary64 calls
/// on horizontally shifted capsules with two semicircular ends.
fn benchmark_line_arc_boolean(runner: &mut Runner) {
    let name = "line_arc_boolean/capsules_all_four";
    if !runner.group_enabled(name) {
        return;
    }
    let first_points = vec![[-3.0, -2.0], [3.0, -2.0], [3.0, 2.0], [-3.0, 2.0]];
    let second_points = vec![[-1.0, -2.0], [5.0, -2.0], [5.0, 2.0], [-1.0, 2.0]];
    let bulges = vec![0.0, 1.0, 0.0, 1.0];
    let policy = PredicatePolicy::STRICT;
    let first = crate::support::under(&policy, || {
        CurveRegion2::try_from_native_material_contours(vec![hypercurve_line_arc_contour(
            &first_points,
            &bulges,
        )])
    })
    .expect("valid first exact capsule")
    .into_certified();
    let second = crate::support::under(&policy, || {
        CurveRegion2::try_from_native_material_contours(vec![hypercurve_line_arc_contour(
            &second_points,
            &bulges,
        )])
    })
    .expect("valid second exact capsule")
    .into_certified();
    let cavalier_first = cavalier_polyline(&first_points, Some(&bulges));
    let cavalier_second = cavalier_polyline(&second_points, Some(&bulges));
    let operations = [
        CommonBooleanOp::Union,
        CommonBooleanOp::Intersection,
        CommonBooleanOp::Difference,
        CommonBooleanOp::Xor,
    ];

    runner.measure(name, "hypercurve_exact_batch", || {
        batch_weight(&first, black_box(&second))
    });
    runner.measure(name, "cavalier_four_calls", || {
        operations
            .into_iter()
            .map(|operation| {
                cavalier_boolean_result_size(
                    black_box(&cavalier_first),
                    black_box(&cavalier_second),
                    operation,
                )
            })
            .sum()
    });
}

/// Erode a capsule by five units. The oriented polyline uses the opposite
/// distance sign to the filled region. Both must survive the inward offset.
fn benchmark_contour_offset(runner: &mut Runner) {
    if !runner.group_enabled("line_arc_offset/capsule_inward") {
        return;
    }
    let points = vec![[-50.0, -20.0], [50.0, -20.0], [50.0, 20.0], [-50.0, 20.0]];
    let bulges = vec![0.0, 1.0, 0.0, 1.0];
    let hypercurve_contour = hypercurve_line_arc_contour(&points, &bulges);
    let cavalier_contour = cavalier_polyline(&points, Some(&bulges));
    let policy = PredicatePolicy::STRICT;
    let distance = -real(5.0);
    let hypercurve_region = crate::support::under(&policy, || {
        CurveRegion2::try_from_native_material_contours(vec![hypercurve_contour])
    })
    .expect("valid hypercurve capsule region")
    .into_certified();

    let hypercurve_offset = crate::support::under(&policy, || {
        hypercurve_region.offset(distance.clone(), &OffsetCornerStyle2::Round)
    })
    .expect("hypercurve capsule offset completes");
    assert!(!hypercurve_offset.into_certified().is_empty());
    assert!(!cavalier_contour.parallel_offset(5.0).is_empty());

    let name = "line_arc_offset/capsule_inward";
    runner.measure(name, "hypercurve", || {
        let result = crate::support::under(&policy, || {
            hypercurve_region.offset(distance.clone(), &OffsetCornerStyle2::Round)
        })
        .expect("hypercurve capsule offset completes");
        result
            .into_certified()
            .boundary_loops()
            .iter()
            .map(|boundary| boundary.len())
            .sum::<usize>()
    });
    runner.measure(name, "cavalier_contours", || {
        cavalier_contour
            .parallel_offset(black_box(5.0))
            .iter()
            .map(PlineSource::vertex_count)
            .sum()
    });
}

/// Sum retained boundary fragments across all components and holes.
/// An empty regularized region contributes zero.
fn region_weight(region: &CurveRegion2) -> usize {
    region
        .boundary_loops()
        .iter()
        .map(|boundary| boundary.len())
        .sum()
}

/// Consume every output of one shared Boolean arrangement.
fn batch_weight(first: &CurveRegion2, second: &CurveRegion2) -> usize {
    let results = completed(crate::support::under(&PredicatePolicy::STRICT, || {
        first.boolean_regions(second)
    }));
    [
        results.union(),
        results.intersection(),
        results.difference(),
        results.xor(),
    ]
    .into_iter()
    .map(region_weight)
    .sum()
}

/// Require complete intersection evidence even on a timed replay.
/// The extra unit distinguishes complete disjointness from no work in one call.
fn evidence_weight(first: &CurveRegion2, second: &CurveRegion2) -> usize {
    let result = completed(crate::support::under(&PredicatePolicy::STRICT, || {
        first.intersect_boundaries(second)
    }));
    assert!(
        result.is_complete(),
        "incomplete region intersection: {:?}",
        result.blockers()
    );
    result.contacts().len() + result.overlaps().len() + 1
}

/// Share the positive root of x² = 1/2 between the right endpoints of
/// a unit-height rectangle. Reuse its selected chords through offsets,
/// contact queries, Boolean batches, transforms and further clipping.
/// Cavalier starts from a binary64 width and uses its own join convention.
/// The oblique pair has a rigidly equivalent unrotated floating counterpart.
fn benchmark_algebraic_round_offset(runner: &mut Runner) {
    let offset_name = "algebraic_round_offset/rectangle";
    let reoffset_name = "algebraic_round_offset/retained_circle_reentry";
    let cusp_chord_reoffset_name = "algebraic_round_offset/cusp_chord_boundary_bevel_reoffset";
    let oblique_cusp_chord_name = "algebraic_round_boolean/oblique_cusp_chord_bevel_reoffset";
    let chord_pair_transform_name = "algebraic_chord_pair/affine_transform_offset";
    let boolean_name = "algebraic_round_boolean/translated_rectangle";
    let reentry_name = "algebraic_round_boolean/correlated_endpoint_reentry";
    let shared_chord_name = "algebraic_round_boolean/shared_chord_circle_order";
    let shared_chord_reentry_name = "algebraic_round_boolean/shared_chord_line_reentry";
    let shared_chord_collinear_reentry_name =
        "algebraic_round_boolean/shared_chord_collinear_reentry";
    if !runner.group_enabled(offset_name)
        && !runner.group_enabled(reoffset_name)
        && !runner.group_enabled(cusp_chord_reoffset_name)
        && !runner.group_enabled(oblique_cusp_chord_name)
        && !runner.group_enabled(chord_pair_transform_name)
        && !runner.group_enabled(boolean_name)
        && !runner.group_enabled(reentry_name)
        && !runner.group_enabled(shared_chord_name)
        && !runner.group_enabled(shared_chord_reentry_name)
        && !runner.group_enabled(shared_chord_collinear_reentry_name)
    {
        return;
    }
    let policy = PredicatePolicy::STRICT;
    let half = (Real::one() / Real::from(2_u8)).expect("exact benchmark half");
    let polynomial = crate::support::under(&policy, || {
        BezierParameterPolynomial::try_new_power_basis(vec![-half, Real::zero(), Real::one()])
    })
    .expect("valid benchmark parameter polynomial")
    .into_certified();
    let interval = crate::support::under(&policy, || {
        BezierParameterInterval::try_new(Real::zero(), Real::one())
    })
    .expect("valid benchmark parameter interval")
    .into_certified();
    let parameter = crate::support::under(&policy, || {
        BezierAlgebraicParameter2::try_isolate(polynomial, interval)
    })
    .expect("valid benchmark parameter isolator")
    .into_certified();
    let horizontal = |height: Real| {
        RationalBezier2::try_new(
            vec![
                Point2::new(Real::zero(), height.clone()),
                Point2::new(Real::one(), height),
            ],
            vec![Real::one(); 2],
        )
        .expect("valid benchmark line image")
    };
    let selected = |curve: RationalBezier2| {
        crate::support::under(&policy, || {
            Curve2::try_from(curve)
                .unwrap()
                .point_at(&hypercurve::CurveParameter2::from(
                    hypercurve::BezierParameter2::Algebraic(parameter.clone()),
                ))
        })
        .expect("selected benchmark endpoint")
        .into_certified()
    };
    let bottom_right = selected(horizontal(Real::zero()));
    let top_right = selected(horizontal(Real::one()));
    let bottom_left = CurvePoint2::from(Point2::new(Real::zero(), Real::zero()));
    let top_left = CurvePoint2::from(Point2::new(Real::zero(), Real::one()));
    let chord = |start, end| {
        crate::support::under(&policy, || Curve2::try_line(start, end))
            .expect("valid benchmark chord")
            .into_certified()
    };
    let boundary = crate::support::under(&policy, || {
        CurvePath2::try_new(vec![
            chord(bottom_left.clone(), bottom_right.clone()),
            chord(bottom_right, top_right.clone()),
            chord(top_right, top_left.clone()),
            chord(top_left, bottom_left),
        ])
    })
    .expect("closed benchmark boundary")
    .into_certified();
    let hypercurve = crate::support::under(&policy, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[boundary],
            &[CurveRegionLoopRole::Material],
            &[FillRule::NonZero],
        )
    })
    .expect("valid benchmark region")
    .into_certified();
    let cavalier = cavalier_polyline(
        &[
            [0.0, 0.0],
            [std::f64::consts::FRAC_1_SQRT_2, 0.0],
            [std::f64::consts::FRAC_1_SQRT_2, 1.0],
            [0.0, 1.0],
        ],
        None,
    );
    let distance = (Real::one() / Real::from(10_u8)).expect("exact benchmark distance");
    let round = OffsetCornerStyle2::Round;
    let miter = OffsetCornerStyle2::Miter {
        limit: Real::from(2_u8),
    };
    assert_eq!(
        crate::support::under(&policy, || hypercurve.offset(distance.clone(), &round))
            .expect("exact algebraic round offset completes")
            .into_certified()
            .boundary_loops()
            .len(),
        1,
    );
    assert!(!cavalier.parallel_offset(-0.1).is_empty());

    if runner.group_enabled(offset_name) {
        runner.measure(offset_name, "hypercurve_exact_round", || {
            crate::support::under(&policy, || hypercurve.offset(distance.clone(), &round))
                .expect("exact algebraic round offset completes")
                .into_certified()
                .boundary_loops()
                .iter()
                .map(|boundary| boundary.len())
                .sum()
        });
        runner.measure(offset_name, "hypercurve_exact_miter", || {
            crate::support::under(&policy, || hypercurve.offset(distance.clone(), &miter))
                .expect("exact algebraic miter offset completes")
                .into_certified()
                .boundary_loops()
                .iter()
                .map(|boundary| boundary.len())
                .sum()
        });
        runner.measure(offset_name, "cavalier_f64", || {
            cavalier
                .parallel_offset(black_box(-0.1))
                .iter()
                .map(PlineSource::vertex_count)
                .sum()
        });
    }

    if runner.group_enabled(reoffset_name) {
        let rounded =
            crate::support::under(&policy, || hypercurve.offset(distance.clone(), &round))
                .expect("selected-circle benchmark source completes")
                .into_certified();
        let expansion =
            (Real::one() / Real::from(20_u8)).expect("exact re-offset expansion distance");
        let past_collapse =
            -(Real::from(3_u8) / Real::from(20_u8)).expect("exact past-collapse distance");
        let expand = || {
            region_weight(&completed(crate::support::under(&policy, || {
                rounded.offset(expansion.clone(), &round)
            })))
        };
        let erode = || {
            region_weight(&completed(crate::support::under(&policy, || {
                rounded.offset(past_collapse.clone(), &round)
            })))
        };
        expand();
        erode();

        let mut cavalier_rounded = cavalier.parallel_offset(-0.1);
        assert_eq!(cavalier_rounded.len(), 1);
        let cavalier_rounded = cavalier_rounded.pop().unwrap();

        runner.measure(reoffset_name, "hypercurve_exact_expand", expand);
        runner.measure(reoffset_name, "cavalier_f64_expand", || {
            cavalier_rounded
                .parallel_offset(black_box(-0.05))
                .iter()
                .map(PlineSource::vertex_count)
                .sum()
        });
        runner.measure(reoffset_name, "hypercurve_exact_past_collapse", erode);
        runner.measure(reoffset_name, "cavalier_f64_past_collapse", || {
            cavalier_rounded
                .parallel_offset(black_box(0.15))
                .iter()
                .map(PlineSource::vertex_count)
                .sum()
        });
    }

    if runner.group_enabled(cusp_chord_reoffset_name) {
        let radius = (Real::one() / Real::from(20_u8)).expect("exact cusp/chord benchmark radius");
        let first = crate::support::under(&policy, || hypercurve.offset(radius.clone(), &round))
            .expect("first cusp/chord benchmark round offset completes")
            .into_certified();
        let translation = Similarity2::try_from_real_affine(
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            radius,
            (Real::one() / Real::from(40_u8)).expect("exact cusp/chord benchmark translation"),
        )
        .expect("valid cusp/chord benchmark translation");
        let second = crate::support::under(&policy, || first.transform_similarity(&translation))
            .expect("translated cusp/chord benchmark region remains exact")
            .into_certified();
        let intersection = crate::support::under(&policy, || first.boolean_regions(&second))
            .expect("cusp/chord benchmark Boolean completes")
            .into_certified()
            .intersection()
            .clone();
        let reoffset_distance =
            (Real::one() / Real::from(100_u8)).expect("exact cusp/chord re-offset distance");
        let bevel = OffsetCornerStyle2::Bevel;
        let reoffset = || {
            region_weight(&completed(crate::support::under(&policy, || {
                intersection.offset(reoffset_distance.clone(), &bevel)
            })))
        };
        reoffset();

        let mut cavalier_first = cavalier.parallel_offset(-0.05);
        assert_eq!(cavalier_first.len(), 1);
        let cavalier_first = cavalier_first.pop().unwrap();
        let mut cavalier_second = cavalier_first.clone();
        cavalier_second.translate_mut(0.05, 0.025);
        let cavalier_intersection =
            cavalier_first.boolean(&cavalier_second, CavalierBooleanOp::And);
        assert_eq!(cavalier_intersection.pos_plines.len(), 1);
        assert!(cavalier_intersection.neg_plines.is_empty());
        let cavalier_intersection = cavalier_intersection.pos_plines[0].pline.clone();

        runner.measure(
            cusp_chord_reoffset_name,
            "hypercurve_exact_reoffset",
            reoffset,
        );
        runner.measure(cusp_chord_reoffset_name, "cavalier_f64_reoffset", || {
            cavalier_intersection
                .parallel_offset(black_box(-0.01))
                .iter()
                .map(PlineSource::vertex_count)
                .sum()
        });
    }

    if runner.group_enabled(oblique_cusp_chord_name) {
        let radius = (Real::one() / Real::from(20_u8)).expect("exact oblique benchmark radius");
        let rounded = crate::support::under(&policy, || hypercurve.offset(radius, &round))
            .expect("oblique benchmark round offset completes")
            .into_certified();
        let rotation = Similarity2::try_from_real_affine(
            (Real::from(3_u8) / Real::from(5_u8)).expect("exact rotation cosine"),
            -(Real::from(4_u8) / Real::from(5_u8)).expect("exact rotation sine"),
            (Real::from(4_u8) / Real::from(5_u8)).expect("exact rotation sine"),
            (Real::from(3_u8) / Real::from(5_u8)).expect("exact rotation cosine"),
            Real::zero(),
            Real::zero(),
        )
        .expect("valid exact oblique benchmark rotation");
        let first = crate::support::under(&policy, || rounded.transform_similarity(&rotation))
            .expect("oblique benchmark rotation remains exact")
            .into_certified();
        let translated_in_rotated_frame = Similarity2::try_from_real_affine(
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            (Real::one() / Real::from(100_u8)).expect("exact rotated-frame x translation"),
            (Real::from(11_u8) / Real::from(200_u8)).expect("exact rotated-frame y translation"),
        )
        .expect("valid exact rotated-frame translation");
        let second = crate::support::under(&policy, || {
            first.transform_similarity(&translated_in_rotated_frame)
        })
        .expect("translated oblique benchmark operand remains exact")
        .into_certified();
        let reoffset_distance =
            (Real::one() / Real::from(500_u16)).expect("exact oblique re-offset distance");
        let bevel = OffsetCornerStyle2::Bevel;
        let evidence = || evidence_weight(&first, &second);
        let batch = || batch_weight(&first, &second);
        let reoffset = || {
            let result = completed(crate::support::under(&policy, || {
                first.boolean_regions(&second)
            }));
            region_weight(&completed(crate::support::under(&policy, || {
                result
                    .intersection()
                    .offset(reoffset_distance.clone(), &bevel)
            })))
        };
        evidence();
        batch();
        reoffset();

        let mut cavalier_first = cavalier.parallel_offset(-0.05);
        assert_eq!(cavalier_first.len(), 1);
        let cavalier_first = cavalier_first.pop().unwrap();
        let mut cavalier_second = cavalier_first.clone();
        // This unrotated pair is rigidly equivalent to the Hypercurve pair:
        // R(0.05, 0.025) = (0.01, 0.055). Binary64 has no selected-field
        // representation whose cost would depend on preserving that frame.
        cavalier_second.translate_mut(0.05, 0.025);
        let cavalier_intersection =
            cavalier_first.boolean(&cavalier_second, CavalierBooleanOp::And);
        assert_eq!(cavalier_intersection.pos_plines.len(), 1);
        assert!(cavalier_intersection.neg_plines.is_empty());

        runner.measure(
            oblique_cusp_chord_name,
            "hypercurve_exact_evidence",
            evidence,
        );
        runner.measure(
            oblique_cusp_chord_name,
            "hypercurve_exact_four_booleans",
            batch,
        );
        runner.measure(
            oblique_cusp_chord_name,
            "hypercurve_exact_boolean_reoffset",
            reoffset,
        );
        runner.measure(oblique_cusp_chord_name, "cavalier_f64_intersection", || {
            cavalier_boolean_result_size(
                black_box(&cavalier_first),
                black_box(&cavalier_second),
                CommonBooleanOp::Intersection,
            )
        });
        runner.measure(oblique_cusp_chord_name, "cavalier_f64_four_calls", || {
            [
                CommonBooleanOp::Union,
                CommonBooleanOp::Intersection,
                CommonBooleanOp::Difference,
                CommonBooleanOp::Xor,
            ]
            .into_iter()
            .map(|operation| {
                cavalier_boolean_result_size(
                    black_box(&cavalier_first),
                    black_box(&cavalier_second),
                    operation,
                )
            })
            .sum()
        });
        runner.measure(
            oblique_cusp_chord_name,
            "cavalier_f64_boolean_reoffset",
            || {
                let intersection = cavalier_first.boolean(&cavalier_second, CavalierBooleanOp::And);
                intersection
                    .pos_plines
                    .iter()
                    .flat_map(|polyline| polyline.pline.parallel_offset(black_box(-0.002)))
                    .map(|polyline| polyline.vertex_count())
                    .sum()
            },
        );
    }

    if runner.group_enabled(chord_pair_transform_name) {
        let quarter =
            (Real::one() / Real::from(4_u8)).expect("exact chord-pair benchmark translation");
        let shifted = crate::support::under(&policy, || {
            hypercurve.transform_affine(
                &Real::one(),
                &Real::zero(),
                &Real::zero(),
                &Real::one(),
                &quarter,
                &quarter,
            )
        })
        .expect("translated chord-pair benchmark operand remains exact")
        .into_certified();
        let exact_intersection =
            crate::support::under(&policy, || hypercurve.boolean_regions(&shifted))
                .expect("chord-pair benchmark intersection completes")
                .into_certified()
                .intersection()
                .clone();
        let selected_endpoint_count = exact_intersection
            .boundary_loops()
            .iter()
            .flat_map(|boundary| boundary.curves().expect("exact boundary curves"))
            .filter_map(|curve| {
                (curve.family() == CurveFamily2::Line).then_some(
                    usize::from(curve.start().coordinates().is_none())
                        + usize::from(curve.end().coordinates().is_none()),
                )
            })
            .sum::<usize>();
        assert!(selected_endpoint_count >= 2);

        let transformed_region = || {
            crate::support::under(&policy, || {
                exact_intersection.transform_affine(
                    &Real::zero(),
                    &Real::one(),
                    &Real::one(),
                    &Real::zero(),
                    &Real::from(2_i8),
                    &Real::from(-3_i8),
                )
            })
        };
        let transform = || region_weight(&completed(transformed_region()));
        let transform_offset = || {
            let transformed = completed(transformed_region());
            region_weight(&completed(crate::support::under(&policy, || {
                transformed.offset(
                    (Real::one() / Real::from(20_u8))
                        .expect("exact transformed chord-pair offset distance"),
                    &miter,
                )
            })))
        };
        transform();
        transform_offset();

        let mut cavalier_shifted = cavalier.clone();
        cavalier_shifted.translate_mut(0.25, 0.25);
        let cavalier_intersection_result =
            cavalier.boolean(&cavalier_shifted, CavalierBooleanOp::And);
        assert_eq!(cavalier_intersection_result.pos_plines.len(), 1);
        assert!(cavalier_intersection_result.neg_plines.is_empty());
        let cavalier_intersection = cavalier_intersection_result.pos_plines[0].pline.clone();

        runner.measure(
            chord_pair_transform_name,
            "hypercurve_exact_transform",
            transform,
        );
        runner.measure(
            chord_pair_transform_name,
            "hypercurve_exact_transform_offset",
            transform_offset,
        );
        runner.measure(
            chord_pair_transform_name,
            "cavalier_f64_transform_offset",
            || {
                let mut transformed = cavalier_intersection.clone();
                for index in 0..transformed.vertex_count() {
                    let vertex = transformed.at(index);
                    transformed.set(index, vertex.y + 2.0, vertex.x - 3.0, -vertex.bulge);
                }
                transformed
                    .parallel_offset(black_box(0.05))
                    .iter()
                    .map(PlineSource::vertex_count)
                    .sum()
            },
        );
    }

    if runner.group_enabled(shared_chord_name)
        || runner.group_enabled(shared_chord_reentry_name)
        || runner.group_enabled(shared_chord_collinear_reentry_name)
    {
        let rounded = crate::support::under(&policy, || {
            hypercurve.offset(
                (Real::one() / Real::from(20_u8)).expect("exact shared-chord radius"),
                &round,
            )
        })
        .expect("shared-chord round offset completes")
        .into_certified();
        let tall = crate::support::under(&policy, || {
            hypercurve.transform_affine(
                &Real::one(),
                &Real::zero(),
                &Real::zero(),
                &Real::from(3_u8),
                &Real::zero(),
                &Real::from(-1_i8),
            )
        })
        .expect("shared-chord cutter transform completes")
        .into_certified();
        let cutter = crate::support::under(&policy, || {
            tall.offset(
                (Real::one() / Real::from(40_u8)).expect("exact shared-chord distance"),
                &miter,
            )
        })
        .expect("shared-chord cutter offset completes")
        .into_certified();
        let evidence = || evidence_weight(&rounded, &cutter);
        let batch = || batch_weight(&rounded, &cutter);
        evidence();
        batch();

        let mut cavalier_rounded = cavalier.parallel_offset(-0.05);
        assert_eq!(cavalier_rounded.len(), 1);
        let cavalier_rounded = cavalier_rounded.pop().unwrap();
        let cavalier_tall = cavalier_polyline(
            &[
                [0.0, -1.0],
                [std::f64::consts::FRAC_1_SQRT_2, -1.0],
                [std::f64::consts::FRAC_1_SQRT_2, 2.0],
                [0.0, 2.0],
            ],
            None,
        );
        let mut cavalier_cutters = cavalier_tall.parallel_offset(-0.025);
        assert_eq!(cavalier_cutters.len(), 1);
        let cavalier_cutter = cavalier_cutters.pop().unwrap();
        let operations = [
            CommonBooleanOp::Union,
            CommonBooleanOp::Intersection,
            CommonBooleanOp::Difference,
            CommonBooleanOp::Xor,
        ];

        runner.measure(shared_chord_name, "hypercurve_exact_evidence", evidence);
        runner.measure(shared_chord_name, "hypercurve_exact_all_four", batch);
        runner.measure(shared_chord_name, "cavalier_f64_four_calls", || {
            operations
                .into_iter()
                .map(|operation| {
                    cavalier_boolean_result_size(
                        black_box(&cavalier_rounded),
                        black_box(&cavalier_cutter),
                        operation,
                    )
                })
                .sum()
        });

        if runner.group_enabled(shared_chord_reentry_name) {
            let exact_intersection =
                crate::support::under(&policy, || rounded.boolean_regions(&cutter))
                    .expect("shared-chord Boolean batch completes before re-entry")
                    .into_certified()
                    .intersection()
                    .clone();
            let replay_clip = crate::support::under(&policy, || {
                CurveRegion2::try_from_native_material_contours(vec![hypercurve_contour(&[
                    [-1.0, 0.0],
                    [2.0, 0.0],
                    [2.0, 2.0],
                    [-1.0, 2.0],
                ])])
            })
            .expect("valid exact shared-chord replay clip")
            .into_certified();
            let evidence = || evidence_weight(&exact_intersection, &replay_clip);
            let batch = || batch_weight(&exact_intersection, &replay_clip);
            evidence();
            batch();

            let cavalier_intersection_result =
                cavalier_rounded.boolean(&cavalier_cutter, CavalierBooleanOp::And);
            assert_eq!(cavalier_intersection_result.pos_plines.len(), 1);
            assert!(cavalier_intersection_result.neg_plines.is_empty());
            let cavalier_intersection = cavalier_intersection_result.pos_plines[0].pline.clone();
            let cavalier_replay_clip =
                cavalier_polyline(&[[-1.0, 0.0], [2.0, 0.0], [2.0, 2.0], [-1.0, 2.0]], None);

            runner.measure(
                shared_chord_reentry_name,
                "hypercurve_exact_evidence",
                evidence,
            );
            runner.measure(
                shared_chord_reentry_name,
                "hypercurve_exact_all_four",
                batch,
            );
            runner.measure(shared_chord_reentry_name, "cavalier_f64_four_calls", || {
                operations
                    .into_iter()
                    .map(|operation| {
                        cavalier_boolean_result_size(
                            black_box(&cavalier_intersection),
                            black_box(&cavalier_replay_clip),
                            operation,
                        )
                    })
                    .sum()
            });
        }

        if runner.group_enabled(shared_chord_collinear_reentry_name) {
            let wide = crate::support::under(&policy, || {
                hypercurve.transform_affine(
                    &Real::from(4_u8),
                    &Real::zero(),
                    &Real::zero(),
                    &(Real::from(7_u8) / Real::from(10_u8)).expect("exact wide-cutter y scale"),
                    &(Real::one() / Real::from(10_u8)).expect("exact wide-cutter x translation"),
                    &(Real::from(3_u8) / Real::from(10_u8))
                        .expect("exact wide-cutter y translation"),
                )
            })
            .expect("exact wide-cutter transform completes")
            .into_certified();
            let wide_cutter = crate::support::under(&policy, || {
                wide.offset(
                    (Real::one() / Real::from(40_u8)).expect("exact wide-cutter offset distance"),
                    &miter,
                )
            })
            .expect("exact wide-cutter offset completes")
            .into_certified();
            let exact_intersection =
                crate::support::under(&policy, || rounded.boolean_regions(&wide_cutter))
                    .expect("exact-support cutter Boolean completes before collinear re-entry")
                    .into_certified()
                    .intersection()
                    .clone();
            let zero = Real::zero();
            let one = Real::one();
            let minus_one = -one.clone();
            let top =
                (Real::from(41_u8) / Real::from(40_u8)).expect("exact shared-chord top support");
            let collinear_clip_contour = Contour2::from_bulge_vertices(&[
                BulgeVertex2::new(Point2::new(minus_one.clone(), zero.clone()), zero.clone()),
                BulgeVertex2::new(Point2::new(one.clone(), zero.clone()), zero.clone()),
                BulgeVertex2::new(Point2::new(one, top.clone()), zero.clone()),
                BulgeVertex2::new(Point2::new(minus_one, top), zero),
            ])
            .expect("valid exact shared-chord collinear contour");
            let replay_clip = crate::support::under(&policy, || {
                CurveRegion2::try_from_native_material_contours(vec![collinear_clip_contour])
            })
            .expect("valid exact shared-chord collinear replay clip")
            .into_certified();
            let evidence = || evidence_weight(&exact_intersection, &replay_clip);
            let batch = || batch_weight(&exact_intersection, &replay_clip);
            evidence();
            batch();

            let cavalier_wide = cavalier_polyline(
                &[
                    [0.1, 0.3],
                    [4.0 * std::f64::consts::FRAC_1_SQRT_2 + 0.1, 0.3],
                    [4.0 * std::f64::consts::FRAC_1_SQRT_2 + 0.1, 1.0],
                    [0.1, 1.0],
                ],
                None,
            );
            let mut cavalier_wide_cutters = cavalier_wide.parallel_offset(-0.025);
            assert_eq!(cavalier_wide_cutters.len(), 1);
            let cavalier_wide_cutter = cavalier_wide_cutters.pop().unwrap();
            let cavalier_intersection_result =
                cavalier_rounded.boolean(&cavalier_wide_cutter, CavalierBooleanOp::And);
            assert_eq!(cavalier_intersection_result.pos_plines.len(), 1);
            assert!(cavalier_intersection_result.neg_plines.is_empty());
            let cavalier_intersection = cavalier_intersection_result.pos_plines[0].pline.clone();
            let cavalier_replay_clip = cavalier_polyline(
                &[[-1.0, 0.0], [1.0, 0.0], [1.0, 1.025], [-1.0, 1.025]],
                None,
            );

            runner.measure(
                shared_chord_collinear_reentry_name,
                "hypercurve_exact_evidence",
                evidence,
            );
            runner.measure(
                shared_chord_collinear_reentry_name,
                "hypercurve_exact_all_four",
                batch,
            );
            runner.measure(
                shared_chord_collinear_reentry_name,
                "cavalier_f64_four_calls",
                || {
                    operations
                        .into_iter()
                        .map(|operation| {
                            cavalier_boolean_result_size(
                                black_box(&cavalier_intersection),
                                black_box(&cavalier_replay_clip),
                                operation,
                            )
                        })
                        .sum()
                },
            );
        }
    }

    if runner.group_enabled(boolean_name) || runner.group_enabled(reentry_name) {
        let exact_first = crate::support::under(&policy, || hypercurve.offset(distance, &round))
            .expect("exact algebraic round offset completes")
            .into_certified();
        let translation = Similarity2::try_from_real_affine(
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            (Real::one() / Real::from(20_u8)).expect("exact benchmark translation"),
            (Real::one() / Real::from(40_u8)).expect("exact benchmark translation"),
        )
        .expect("valid benchmark translation");
        let exact_second =
            crate::support::under(&policy, || exact_first.transform_similarity(&translation))
                .expect("selected round region translation completes")
                .into_certified();

        let mut cavalier_offset = cavalier.parallel_offset(-0.1);
        assert_eq!(cavalier_offset.len(), 1);
        let cavalier_first = cavalier_offset.pop().unwrap();
        let mut cavalier_second = cavalier_first.clone();
        cavalier_second.translate_mut(0.05, 0.025);
        let operations = [
            CommonBooleanOp::Union,
            CommonBooleanOp::Intersection,
            CommonBooleanOp::Difference,
            CommonBooleanOp::Xor,
        ];

        if runner.group_enabled(boolean_name) {
            let evidence = || evidence_weight(&exact_first, &exact_second);
            let batch = || batch_weight(&exact_first, &exact_second);
            evidence();
            runner.measure(boolean_name, "hypercurve_exact_intersection", evidence);
            runner.measure(boolean_name, "hypercurve_exact_all_four", batch);
            runner.measure(boolean_name, "cavalier_f64_four_calls", || {
                operations
                    .into_iter()
                    .map(|operation| {
                        cavalier_boolean_result_size(
                            black_box(&cavalier_first),
                            black_box(&cavalier_second),
                            operation,
                        )
                    })
                    .sum()
            });
        }

        if runner.group_enabled(reentry_name) {
            let reentry_distance =
                (Real::one() / Real::from(20_u8)).expect("exact re-entry distance");
            let reentry_first =
                crate::support::under(&policy, || hypercurve.offset(reentry_distance, &round))
                    .expect("first re-entry round offset completes")
                    .into_certified();
            let reentry_second =
                crate::support::under(&policy, || reentry_first.transform_similarity(&translation))
                    .expect("second re-entry round region translation completes")
                    .into_certified();
            let exact_intersection =
                crate::support::under(&policy, || reentry_first.boolean_regions(&reentry_second))
                    .expect("first selected round Boolean batch completes")
                    .into_certified()
                    .intersection()
                    .clone();
            let exact_third = crate::support::under(&policy, || {
                reentry_second.transform_similarity(&translation)
            })
            .expect("third selected round region translation completes")
            .into_certified();
            let evidence = || evidence_weight(&exact_intersection, &exact_third);
            let batch = || batch_weight(&exact_intersection, &exact_third);
            let intersection = || {
                region_weight(&completed(crate::support::under(&policy, || {
                    exact_intersection.boolean_region(&exact_third, BooleanOp::Intersection)
                })))
            };
            batch();
            evidence();
            intersection();
            let mut cavalier_reentry_offset = cavalier.parallel_offset(-0.05);
            assert_eq!(cavalier_reentry_offset.len(), 1);
            let cavalier_reentry_first = cavalier_reentry_offset.pop().unwrap();
            let mut cavalier_reentry_second = cavalier_reentry_first.clone();
            cavalier_reentry_second.translate_mut(0.05, 0.025);
            let cavalier_intersection_result =
                cavalier_reentry_first.boolean(&cavalier_reentry_second, CavalierBooleanOp::And);
            assert_eq!(cavalier_intersection_result.pos_plines.len(), 1);
            assert!(cavalier_intersection_result.neg_plines.is_empty());
            let cavalier_intersection = cavalier_intersection_result.pos_plines[0].pline.clone();
            let mut cavalier_third = cavalier_reentry_second.clone();
            cavalier_third.translate_mut(0.05, 0.025);

            runner.measure(reentry_name, "hypercurve_exact_evidence", evidence);
            runner.measure(reentry_name, "hypercurve_exact_intersection", intersection);
            runner.measure(reentry_name, "hypercurve_exact_all_four", batch);
            runner.measure(reentry_name, "cavalier_f64_four_calls", || {
                operations
                    .into_iter()
                    .map(|operation| {
                        cavalier_boolean_result_size(
                            black_box(&cavalier_intersection),
                            black_box(&cavalier_third),
                            operation,
                        )
                    })
                    .sum()
            });
        }
    }
}

/// Erode a two-unit neck by 1.5 units per side. Before timing require two
/// loops from the mitered region offset and two peer polylines.
fn benchmark_orthogonal_neck_split(runner: &mut Runner) {
    let name = "orthogonal_offset/neck_split";
    if !runner.group_enabled(name) {
        return;
    }
    let points = vec![
        [0.0, 0.0],
        [4.0, 0.0],
        [4.0, 1.0],
        [8.0, 1.0],
        [8.0, 0.0],
        [12.0, 0.0],
        [12.0, 4.0],
        [8.0, 4.0],
        [8.0, 3.0],
        [4.0, 3.0],
        [4.0, 4.0],
        [0.0, 4.0],
    ];
    let policy = PredicatePolicy::STRICT;
    let hypercurve = crate::support::under(&policy, || {
        CurveRegion2::try_from_native_material_contours(vec![hypercurve_contour(&points)])
    })
    .expect("hypercurve dumbbell fixture must remain exact")
    .into_certified();
    let style = OffsetCornerStyle2::Miter {
        limit: Real::from(2_u8),
    };
    let cavalier = cavalier_polyline(&points, None);
    assert_eq!(
        crate::support::under(&policy, || hypercurve.offset(real(-1.5), &style))
            .expect("hypercurve dumbbell erosion must split")
            .into_certified()
            .boundary_loops()
            .len(),
        2,
    );
    assert_eq!(cavalier.parallel_offset(1.5).len(), 2);

    runner.measure(name, "hypercurve_curve_region", || {
        crate::support::under(&policy, || hypercurve.offset(real(-1.5), black_box(&style)))
            .expect("hypercurve dumbbell erosion must split")
            .into_certified()
            .boundary_loops()
            .iter()
            .map(|boundary| boundary.len())
            .sum()
    });
    runner.measure(name, "cavalier_contours", || {
        cavalier
            .parallel_offset(black_box(1.5))
            .iter()
            .map(PlineSource::vertex_count)
            .sum()
    });
}

/// Compare a verified approximation of the open cubic parallel with a
/// heuristic peer offset. Hypercurve checks the binary64 tolerance 0.05
/// with depth limit 14. Certification concerns the approximation bound.
fn benchmark_bezier_offset(runner: &mut Runner) {
    if !runner.group_enabled("bezier_offset/open_cubic") {
        return;
    }
    let policy = PredicatePolicy::STRICT;
    let controls = [[0.0, 0.0], [1.0, 2.0], [2.0, 1.0], [4.0, 0.0]];
    let source = CubicBezier2::new(
        Point2::new(real(0.0), real(0.0)),
        Point2::new(real(1.0), real(2.0)),
        Point2::new(real(2.0), real(1.0)),
        Point2::new(real(4.0), real(0.0)),
    );
    let verification = completed(crate::support::under(&policy, || {
        BezierParallelVerificationOptions::try_new(real(0.05), 14)
    }));
    let distance = real(0.1);
    let curvo_curve = CurvoNurbsCurve2D::<f64>::try_new(
        3,
        controls
            .iter()
            .map(|point| Point3::new(point[0], point[1], 1.0))
            .collect(),
        vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
    )
    .expect("valid curvo cubic fixture");
    let curvo_options = CurvoCurveOffsetOption::default()
        .with_distance(-0.1)
        .with_normal_tolerance(0.05)
        .with_knot_tolerance(0.05);

    let parallel = || {
        completed(crate::support::under(&policy, || {
            source.approximate_parallel_blend2d_certified(distance.clone(), &verification)
        }))
    };
    parallel();
    assert!(curvo_curve.offset(curvo_options.clone()).is_ok());

    let name = "bezier_offset/open_cubic";
    runner.measure(name, "hypercurve_certified", || parallel().spans().len());
    runner.measure(name, "curvo_heuristic", || {
        curvo_curve
            .offset(curvo_options.clone())
            .expect("curvo cubic offset completes")
            .iter()
            .map(|compound| compound.spans().len())
            .sum()
    });
}

/// Return the number of isolated contacts only for complete certified
/// evidence. Any overlap or blocker invalidates this fixture.
fn exact_curve_contact_count(result: crate::support::Outcome<CurveIntersectionResult2>) -> usize {
    let result = result.into_certified();
    assert!(
        result.is_complete() && result.overlaps().is_empty(),
        "isolated-loop benchmark did not produce a complete contact set"
    );
    result.contacts().len()
}

/// Check a single crossing on a weighted cubic and on its disjoint outer
/// pieces cut at binary64 0.49 and 0.51. Only the pair has a peer row.
/// Closing by a line must give two loops after region regularization.
fn benchmark_rational_bezier_self_contact_case(
    runner: &mut Runner,
    name: &str,
    controls: &[[f64; 2]; 4],
    weights: &[f64; 4],
) {
    if !runner.group_enabled(name) {
        return;
    }

    let policy = PredicatePolicy::STRICT;
    let hypercurve_curve = RationalBezier2::try_new(
        controls
            .iter()
            .map(|point| Point2::new(real(point[0]), real(point[1])))
            .collect(),
        weights.iter().copied().map(real).collect(),
    )
    .expect("valid exact self-contact fixture");
    let curvo_curve = CurvoNurbsCurve2D::<f64>::try_new(
        3,
        controls
            .iter()
            .zip(weights)
            .map(|(point, weight)| Point3::new(point[0] * weight, point[1] * weight, *weight))
            .collect(),
        vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
    )
    .expect("valid finite self-contact fixture");
    let raw_region = crate::support::under(&policy, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[CurvePath2::try_new(vec![
                Curve2::try_from(hypercurve_curve.clone()).unwrap(),
                Curve2::try_from(
                    LineSeg2::try_new(
                        Point2::new(real(controls[3][0]), real(controls[3][1])),
                        Point2::new(real(controls[0][0]), real(controls[0][1])),
                    )
                    .expect("self-contact fixture closes with a nondegenerate line"),
                )
                .unwrap(),
            ])
            .expect("self-contact benchmark path is connected")],
            &[CurveRegionLoopRole::Material],
            &[FillRule::NonZero],
        )
    })
    .expect("self-contact benchmark region is valid")
    .into_certified();

    // Curvo has no whole-carrier self-contact operation. Give both pairwise
    // solvers the same disjoint outer parameter ranges, which retain the loop
    // crossing while excluding the artificial shared endpoint introduced by
    // a single midpoint split. Fixture construction stays outside timing.
    let lower_cut = real(0.49);
    let upper_cut = real(0.51);
    let hypercurve_carrier = Curve2::try_from(hypercurve_curve.clone()).unwrap();
    let (hypercurve_left, _) = completed(crate::support::under(&policy, || {
        hypercurve_curve.split_at_exact(&lower_cut)
    }));
    let (_, hypercurve_right) = completed(crate::support::under(&policy, || {
        hypercurve_curve.split_at_exact(&upper_cut)
    }));
    let (hypercurve_left, hypercurve_right) = (
        Curve2::try_from(hypercurve_left).unwrap(),
        Curve2::try_from(hypercurve_right).unwrap(),
    );
    let (curvo_left, _) = curvo_curve
        .try_split(0.49)
        .expect("finite lower benchmark split completes");
    let (_, curvo_right) = curvo_curve
        .try_split(0.51)
        .expect("finite upper benchmark split completes");

    assert_eq!(
        exact_curve_contact_count(
            crate::support::under(&policy, || hypercurve_carrier.self_intersections())
                .expect("exact whole-carrier self contact completes"),
        ),
        1,
    );
    assert_eq!(
        exact_curve_contact_count(
            crate::support::under(&policy, || hypercurve_left
                .intersect_curve(&hypercurve_right))
            .expect("exact disjoint-pair contact completes"),
        ),
        1,
    );
    assert_eq!(
        curvo_left
            .find_intersection(&curvo_right, None)
            .expect("finite disjoint-pair contact completes")
            .len(),
        1,
    );
    assert_eq!(
        crate::support::under(&policy, || raw_region.regularized_region())
            .expect("exact region regularization completes")
            .into_certified()
            .boundary_loops()
            .len(),
        2,
    );

    runner.measure(name, "hypercurve_exact_self", || {
        exact_curve_contact_count(
            crate::support::under(black_box(&policy), || {
                hypercurve_carrier.self_intersections()
            })
            .expect("exact whole-carrier self contact replays"),
        )
    });
    runner.measure(name, "hypercurve_exact_pair", || {
        exact_curve_contact_count(
            crate::support::under(black_box(&policy), || {
                hypercurve_left.intersect_curve(black_box(&hypercurve_right))
            })
            .expect("exact disjoint-pair contact replays"),
        )
    });
    runner.measure(name, "hypercurve_exact_region", || {
        crate::support::under(black_box(&policy), || raw_region.regularized_region())
            .expect("exact region regularization replays")
            .into_certified()
            .boundary_loops()
            .iter()
            .map(|boundary| boundary.len())
            .sum()
    });
    runner.measure(name, "curvo_f64_pair", || {
        curvo_left
            .find_intersection(black_box(&curvo_right), None)
            .expect("finite disjoint-pair contact replays")
            .len()
    });
}

/// Replay the same cubic image with unit weights and the projective
/// weight progression 1, 2, 4, 8. The parameterizations differ.
fn benchmark_rational_bezier_self_contacts(runner: &mut Runner) {
    let controls = [[9.0, 0.0], [-7.0, 3.0], [-7.0, -10.0], [9.0, 9.0]];
    benchmark_rational_bezier_self_contact_case(
        runner,
        "rational_bezier_self_contact/polynomial_cubic",
        &controls,
        &[1.0; 4],
    );
    benchmark_rational_bezier_self_contact_case(
        runner,
        "rational_bezier_self_contact/projective_cubic",
        &controls,
        &[1.0, 2.0, 4.0, 8.0],
    );
}

/// Compare finite projections at three parameters to within 1e-12 per
/// coordinate. Each call consumes a point and returns its cycling index.
/// Warm-up and calibration advance the index too.
fn benchmark_nurbs_evaluation(runner: &mut Runner) {
    if !runner.group_enabled("nurbs_evaluation/rational_cubic_three_parameters") {
        return;
    }
    let control_points = [[0.0, 0.0], [1.0, 3.0], [3.0, 3.0], [5.0, 3.0], [6.0, 0.0]];
    let weights = [1.0, 2.0, 4.0, 8.0, 16.0];
    let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0];
    let parameters = [0.25, 0.75, 1.5];

    let hypercurve_curve = NurbsCurve2::try_new(
        3,
        control_points
            .iter()
            .map(|point| Point2::new(real(point[0]), real(point[1])))
            .collect(),
        weights.iter().copied().map(real).collect(),
        knots.iter().copied().map(real).collect(),
    )
    .expect("valid hypercurve NURBS fixture");
    let curvo_curve = CurvoNurbsCurve2D::<f64>::try_new(
        3,
        control_points
            .iter()
            .zip(weights)
            .map(|(point, weight)| Point3::new(point[0] * weight, point[1] * weight, weight))
            .collect(),
        knots.to_vec(),
    )
    .expect("valid curvo NURBS fixture");
    let hypercurve_parameters = parameters.map(real);

    for (hypercurve_parameter, curvo_parameter) in
        hypercurve_parameters.iter().zip(parameters.iter().copied())
    {
        let hypercurve_point = hypercurve_curve
            .point_at(hypercurve_parameter)
            .expect("hypercurve NURBS fixture evaluates");
        let curvo_point = curvo_curve.point_at(curvo_parameter);
        let x = hypercurve_point.x().to_f64_lossy().unwrap();
        let y = hypercurve_point.y().to_f64_lossy().unwrap();
        assert!((x - curvo_point.x).abs() < 1.0e-12);
        assert!((y - curvo_point.y).abs() < 1.0e-12);
    }

    let name = "nurbs_evaluation/rational_cubic_three_parameters";
    let mut hypercurve_index = 0_usize;
    runner.measure(name, "hypercurve", || {
        let index = hypercurve_index % hypercurve_parameters.len();
        hypercurve_index += 1;
        black_box(
            hypercurve_curve
                .point_at(black_box(&hypercurve_parameters[index]))
                .expect("hypercurve NURBS fixture evaluates"),
        );
        index
    });
    let mut curvo_index = 0_usize;
    runner.measure(name, "curvo", || {
        let index = curvo_index % parameters.len();
        curvo_index += 1;
        black_box(curvo_curve.point_at(black_box(parameters[index])));
        index
    });
}

/// Interpolate four collinear points with a quadratic. Before timing, check
/// the control counts and each solver's interior knot in its own arithmetic.
fn benchmark_nurbs_interpolation(runner: &mut Runner) {
    let name = "nurbs_interpolation/chord_length_collinear_degree_2";
    if !runner.group_enabled(name) {
        return;
    }

    // Both solvers start with integer chords of lengths 1, 4 and 9.
    // Normalization gives 1/14 and 5/14, which Curvo rounds in binary64
    // before averaging them to form the interior knot.
    let coordinates = [[0.0, 0.0], [1.0, 0.0], [5.0, 0.0], [14.0, 0.0]];
    let hypercurve_points = coordinates
        .iter()
        .map(|point| Point2::new(real(point[0]), real(point[1])))
        .collect::<Vec<_>>();
    let curvo_points = coordinates
        .iter()
        .map(|point| NalgebraPoint2::new(point[0], point[1]))
        .collect::<Vec<_>>();

    let exact = NurbsCurve2::interpolate_chord_length(2, hypercurve_points.clone())
        .expect("exact chord-length interpolation is certified");
    let numeric = CurvoNurbsCurve2D::<f64>::interpolate(&curvo_points, 2)
        .expect("finite chord-length interpolation completes");
    assert_eq!(
        exact.homogeneous_controls().len(),
        numeric.control_points().len()
    );
    assert_eq!(&exact.knots()[3] * Real::from(14), Real::from(3));
    let rounded_average = (1.0_f64 / 14.0 + 5.0 / 14.0) / 2.0;
    assert_eq!(numeric.knots()[3], rounded_average);
    assert_ne!(real(numeric.knots()[3]), exact.knots()[3]);

    runner.measure(name, "hypercurve_exact_strict_certified", || {
        black_box(
            NurbsCurve2::interpolate_chord_length(2, hypercurve_points.clone())
                .expect("exact chord-length interpolation remains certified"),
        )
        .homogeneous_controls()
        .len()
    });
    runner.measure(name, "curvo_f64_numeric", || {
        black_box(
            CurvoNurbsCurve2D::<f64>::interpolate(&curvo_points, 2)
                .expect("finite chord-length interpolation remains solvable"),
        )
        .control_points()
        .len()
    });
}

/// Replay retained refinement at 0.5 and 1.5 and elevation to degree six.
/// The floating peer recomputes edits, cloning the curve for knot insertion.
fn benchmark_nurbs_editing(runner: &mut Runner) {
    let refinement_name = "nurbs_editing/retained_batch_refinement";
    let elevation_name = "nurbs_editing/retained_degree_elevation";
    if !runner.group_enabled(refinement_name) && !runner.group_enabled(elevation_name) {
        return;
    }

    let control_points = [[0.0, 0.0], [1.0, 3.0], [3.0, 3.0], [5.0, 3.0], [6.0, 0.0]];
    let weights = [1.0, 2.0, 4.0, 8.0, 16.0];
    let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0];
    let hypercurve_curve = NurbsCurve2::try_new(
        3,
        control_points
            .iter()
            .map(|point| Point2::new(real(point[0]), real(point[1])))
            .collect(),
        weights.iter().copied().map(real).collect(),
        knots.iter().copied().map(real).collect(),
    )
    .expect("valid exact NURBS edit fixture");
    let curvo_curve = CurvoNurbsCurve2D::<f64>::try_new(
        3,
        control_points
            .iter()
            .zip(weights)
            .map(|(point, weight)| Point3::new(point[0] * weight, point[1] * weight, weight))
            .collect(),
        knots.to_vec(),
    )
    .expect("valid finite NURBS edit fixture");

    if runner.group_enabled(refinement_name) {
        let refined = hypercurve_curve
            .insert_knots(vec![real(0.5), real(1.5)])
            .expect("exact retained refinement fixture is valid");
        assert_eq!(refined.homogeneous_controls().len(), 7);
        runner.measure(refinement_name, "hypercurve_exact_retained", || {
            black_box(
                hypercurve_curve
                    .insert_knots(vec![real(0.5), real(1.5)])
                    .expect("exact retained refinement replays"),
            )
            .homogeneous_controls()
            .len()
        });
        runner.measure(refinement_name, "curvo_f64_recomputed", || {
            let mut curve = curvo_curve.clone();
            curve
                .try_refine_knot(vec![0.5, 1.5])
                .expect("finite refinement fixture remains valid");
            black_box(curve).control_points().len()
        });
    }

    if runner.group_enabled(elevation_name) {
        let elevated = hypercurve_curve
            .elevated_to_degree(6)
            .expect("exact retained elevation fixture is valid");
        assert_eq!(elevated.degree(), 6);
        runner.measure(elevation_name, "hypercurve_exact_retained", || {
            black_box(
                hypercurve_curve
                    .elevated_to_degree(6)
                    .expect("exact retained elevation replays"),
            )
            .degree()
        });
        runner.measure(elevation_name, "curvo_f64_recomputed", || {
            black_box(
                curvo_curve
                    .try_elevate_degree(6)
                    .expect("finite degree elevation fixture remains valid"),
            )
            .degree()
        });
    }
}

/// Run selected polygon implementations on binary64 samples of the same cell
/// pairs as the native tier, applying the benchmark's optional cell cap.
fn benchmark_pathological_cross_suite(runner: &mut Runner) {
    if env::var_os("HYPERCURVE_COMPARE_PATHOLOGICAL_TIERS").is_none() {
        println!(
            "pathological cross-suite tiers disabled; set HYPERCURVE_COMPARE_PATHOLOGICAL_TIERS=100mb,500mb,1gb or all"
        );
        return;
    }

    for tier in selected_tiers(
        "HYPERCURVE_COMPARE_PATHOLOGICAL_TIERS",
        &[MemoryTier::Mib100],
    ) {
        let dataset = CrossSuiteDataset::build(tier, pathological_fixture::benchmark_cell_limit());
        println!(
            "pathological cross-suite fixture {}: cells={}, allocated neutral coordinates={:.1} MiB",
            tier.name(),
            dataset.cells.len(),
            dataset.allocated_coordinate_bytes as f64 / (1024.0 * 1024.0),
        );
        assert_eq!(dataset.tier, tier);

        for operation in [
            CommonBooleanOp::Union,
            CommonBooleanOp::Intersection,
            CommonBooleanOp::Difference,
            CommonBooleanOp::Xor,
        ] {
            let operation_name = match operation {
                CommonBooleanOp::Union => "union",
                CommonBooleanOp::Intersection => "intersection",
                CommonBooleanOp::Difference => "difference",
                CommonBooleanOp::Xor => "xor",
            };
            let group = format!("pathological_{}/{operation_name}", tier.name());

            let hypercurve_cells = dataset
                .cells
                .iter()
                .map(|cell| {
                    (
                        hypercurve_region(&cell.source),
                        hypercurve_region(&cell.rotated),
                    )
                })
                .collect::<Vec<_>>();
            let policy = PredicatePolicy::STRICT;
            runner.measure(&group, "hypercurve_flattened", || {
                hypercurve_cells
                    .iter()
                    .map(|(source, rotated)| {
                        hypercurve_boolean_result_size(source, rotated, operation, &policy)
                    })
                    .sum()
            });
            drop(hypercurve_cells);

            let cavalier_cells = dataset
                .cells
                .iter()
                .map(|cell| {
                    (
                        cavalier_polyline(&cell.source, None),
                        cavalier_polyline(&cell.rotated, None),
                    )
                })
                .collect::<Vec<_>>();
            runner.measure(&group, "cavalier_contours", || {
                cavalier_cells
                    .iter()
                    .map(|(source, rotated)| {
                        cavalier_boolean_result_size(source, rotated, operation)
                    })
                    .sum()
            });
            drop(cavalier_cells);

            runner.measure(&group, "i_overlay", || {
                dataset
                    .cells
                    .iter()
                    .map(|cell| {
                        ioverlay_boolean_result_size(&cell.source, &cell.rotated, operation)
                    })
                    .sum()
            });

            let geo_cells = dataset
                .cells
                .iter()
                .map(|cell| (geo_polygon(&cell.source), geo_polygon(&cell.rotated)))
                .collect::<Vec<_>>();
            runner.measure(&group, "geo", || {
                geo_cells
                    .iter()
                    .map(|(source, rotated)| geo_boolean_result_size(source, rotated, operation))
                    .sum()
            });
        }
    }
}

/// Run the serial suite, ignoring missing or non-Unicode environment values.
/// The optional tier selector is read separately by the pathological fixture.
fn main() {
    Runner::run(
        |name| env::var(name).ok(),
        |runner| {
            benchmark_polygon_booleans(runner);
            benchmark_line_arc_boolean(runner);
            benchmark_contour_offset(runner);
            benchmark_algebraic_round_offset(runner);
            benchmark_orthogonal_neck_split(runner);
            benchmark_bezier_offset(runner);
            benchmark_rational_bezier_self_contacts(runner);
            benchmark_nurbs_evaluation(runner);
            benchmark_nurbs_interpolation(runner);
            benchmark_nurbs_editing(runner);
            benchmark_pathological_cross_suite(runner);
        },
    );
}
