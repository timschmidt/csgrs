//! Profile-construction and curve-consumption timings for the authored fixture catalog.
//!
//! Native exact carriers and sampled profile constructors retain their individual
//! API contracts. Counts fingerprint output size, not geometric equality or source
//! fidelity. Compound constructors select `APPROXIMATE_512` and discard their local
//! receipts; this executable does not certify the resulting workload as exact.
//! The shared harness times each closure including counting and output destruction,
//! reuses process caches, and controls filtering/repetition through environment settings.

/// Shared CSV timing, selection and repetition controls for this executable.
#[path = "../support/harness.rs"]
mod support;

use std::hint::black_box;

use csgrs::{GeometryContext, Real, curve};
use hypercurve::{CurvePath2, CurveRegion2, FiniteProjectionOptions, Point2};
use hyperlattice::Matrix4;
use support::{Config, Measurement, print_header};

/// Times region construction and destruction, reporting one work unit per region.
/// Output size is contour count; the checksum shifts that count by 32 bits. The
/// historical wire count is always zero because the callback returns a filled region.
/// No area, topology, receipt or boundary-equivalence assertion is performed here.
fn run_profile(
    config: &Config,
    case: &str,
    iterations: usize,
    mut build: impl FnMut() -> CurveRegion2,
) {
    config.run("profile_primitives", "constructor", case, iterations, || {
        let profile = black_box(build());
        let contours = profile.len();
        let wires = 0;
        Measurement::new(
            1,
            (contours + wires) as u64,
            ((contours as u64) << 32) ^ wires as u64,
        )
    });
}

/// Times path construction and destruction with curve-piece count as size/checksum.
/// One invocation is one work unit, irrespective of control count or curve degree;
/// callback failures/panics propagate rather than becoming a measurement row.
fn run_path(
    config: &Config,
    case: &str,
    iterations: usize,
    mut build: impl FnMut() -> CurvePath2,
) {
    config.run("profile_primitives", "constructor", case, iterations, || {
        let path = black_box(build());
        Measurement::new(1, path.curves().len() as u64, path.curves().len() as u64)
    });
}

/// Unwraps a compound constructor for timing, discarding its local certainty receipt.
/// Panics on any construction error; retained region data is not independently validated.
fn compound_region(
    result: Result<csgrs::GeometryOutcome<CurveRegion2>, csgrs::errors::ValidationError>,
) -> CurveRegion2 {
    result.expect("compound curve Boolean").into_value()
}

/// Runs the fixed constructor catalog, Hilbert clipping and three curve-consumer cases.
/// Constructor fixtures are built inside their timed closures; the final projection,
/// extrusion and union reuse sources prepared outside those timers. Projection uses
/// a `1e-3` finite-polyline tolerance. Extrusion selects strict policy then discards
/// its receipt. The final union combines a closed cubic with a disjoint square;
/// its historical `curved_line_arc_union` label does not imply a circular-arc input.
/// Expected successes are unwrapped, so any error aborts the remaining benchmark.
fn main() {
    print_header();
    let config = Config::from_env();
    let polygon = [
        [Real::from(0), Real::from(0)],
        [Real::from(4), Real::from(0)],
        [Real::from(2), Real::from(3)],
    ];
    let polygon_points = [
        Point2::new(Real::from(0), Real::from(0)),
        Point2::new(Real::from(4), Real::from(0)),
        Point2::new(Real::from(2), Real::from(3)),
    ];
    let bezier_control = [
        [Real::from(0), Real::from(0)],
        [Real::from(1), Real::from(2)],
        [Real::from(2), Real::from(2)],
        [Real::from(3), Real::from(0)],
    ];

    run_profile(&config, "rectangle", 64, || {
        curve::rectangle(Real::from(12), Real::from(8), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture")
    });
    run_profile(&config, "square", 64, || {
        curve::square(Real::from(8), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture")
    });
    run_profile(&config, "circle", 16, || {
        curve::circle(Real::from(4), 24, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture")
    });
    run_profile(&config, "right_triangle", 64, || {
        curve::right_triangle(Real::from(6), Real::from(4), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture")
    });
    run_profile(&config, "polygon", 64, || {
        curve::polygon(&polygon, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture")
    });
    run_profile(&config, "polygon_points", 64, || {
        curve::polygon_points(&polygon_points, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture")
    });
    run_profile(&config, "ellipse", 16, || {
        curve::ellipse(Real::from(8), Real::from(4), 24, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture")
    });
    run_profile(&config, "regular_ngon", 16, || {
        curve::regular_ngon(7, Real::from(4), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture")
    });
    run_profile(&config, "arrow", 64, || {
        curve::arrow(
            Real::from(6),
            Real::from(2),
            Real::from(3),
            Real::from(4),
            GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid sampled profile fixture")
    });
    run_profile(&config, "trapezoid", 64, || {
        curve::trapezoid(
            Real::from(4),
            Real::from(8),
            Real::from(4),
            Real::from(2),
            GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid sampled profile fixture")
    });
    run_profile(&config, "rounded_rectangle", 8, || {
        curve::rounded_rectangle(
            Real::from(12_u8),
            Real::from(8_u8),
            Real::from(2_u8),
            8,
            GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid planar fixture")
    });
    run_profile(&config, "star", 16, || {
        curve::star(
            12,
            Real::from(8_u8),
            Real::from(4_u8),
            GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid sampled profile fixture")
    });
    run_profile(&config, "teardrop", 8, || {
        curve::teardrop(Real::from(6), Real::from(10), 24, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid sampled profile fixture")
    });
    run_profile(&config, "egg", 8, || {
        curve::egg(Real::from(6), Real::from(10), 24, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid sampled profile fixture")
    });
    run_profile(&config, "squircle", 4, || {
        curve::squircle(Real::from(8), Real::from(6), 24, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid sampled profile fixture")
    });
    run_profile(&config, "keyhole", 4, || {
        compound_region(curve::keyhole(
            Real::from(4),
            Real::from(2),
            Real::from(6),
            24,
            GeometryContext::APPROXIMATE_512,
        ))
    });
    run_profile(&config, "reuleaux", 2, || {
        compound_region(curve::reuleaux(
            3,
            Real::from(6),
            24,
            GeometryContext::APPROXIMATE_512,
        ))
    });
    run_profile(&config, "ring", 4, || {
        compound_region(curve::ring(
            Real::from(6),
            Real::from(2),
            24,
            GeometryContext::APPROXIMATE_512,
        ))
    });
    run_profile(&config, "pie_slice", 8, || {
        curve::pie_slice(
            Real::from(4),
            Real::from(10),
            Real::from(100),
            12,
            GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid sampled profile fixture")
    });
    run_profile(&config, "supershape", 4, || {
        curve::supershape(
            Real::from(1),
            Real::from(1),
            Real::from(5),
            Real::from(2),
            Real::from(2),
            Real::from(2),
            32,
            GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid sampled profile fixture")
    });
    run_profile(&config, "circle_with_keyway", 2, || {
        compound_region(curve::circle_with_keyway(
            Real::from(6),
            24,
            Real::from(2),
            Real::from(2),
            GeometryContext::APPROXIMATE_512,
        ))
    });
    run_profile(&config, "circle_with_flat", 2, || {
        compound_region(curve::circle_with_flat(
            Real::from(6),
            24,
            Real::from(2),
            GeometryContext::APPROXIMATE_512,
        ))
    });
    run_profile(&config, "circle_with_two_flats", 2, || {
        compound_region(curve::circle_with_two_flats(
            Real::from(6),
            24,
            Real::from(2),
            GeometryContext::APPROXIMATE_512,
        ))
    });
    run_path(&config, "bezier", 8, || {
        curve::bezier_path(&bezier_control, GeometryContext::STRICT)
            .expect("open Bezier path")
            .value
    });
    run_path(&config, "bspline", 8, || {
        curve::bspline_path(&bezier_control, 3, GeometryContext::STRICT)
            .expect("open B-spline path")
            .value
    });
    run_profile(&config, "heart", 4, || {
        curve::heart(Real::from(8), Real::from(8), 32, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid sampled profile fixture")
    });
    run_profile(&config, "crescent", 2, || {
        compound_region(curve::crescent(
            Real::from(6),
            Real::from(4),
            Real::from(3),
            24,
            GeometryContext::APPROXIMATE_512,
        ))
    });
    run_profile(&config, "involute_gear", 1, || {
        curve::involute_gear(
            Real::from(2_u8),
            20,
            Real::from(20_u8),
            Real::zero(),
            Real::zero(),
            4,
            GeometryContext::STRICT,
        )
        .expect("valid sampled mechanical fixture")
        .value
    });
    run_profile(&config, "cycloidal_gear", 1, || {
        curve::cycloidal_gear(
            Real::from(2),
            12,
            Real::from(2),
            Real::zero(),
            4,
            GeometryContext::STRICT,
        )
        .expect("valid sampled mechanical fixture")
        .value
    });
    run_profile(&config, "involute_rack", 2, || {
        curve::involute_rack(
            Real::from(2),
            4,
            Real::from(20),
            Real::zero(),
            Real::zero(),
            GeometryContext::STRICT,
        )
        .expect("valid sampled mechanical fixture")
        .value
    });
    run_profile(&config, "cycloidal_rack", 2, || {
        curve::cycloidal_rack(Real::from(2), 4, Real::zero(), 8, GeometryContext::STRICT)
            .expect("valid sampled mechanical fixture")
            .value
    });
    run_profile(&config, "airfoil_naca4", 4, || {
        curve::airfoil_naca4(
            Real::from(2_u8),
            Real::from(4_u8),
            Real::from(12_u8),
            Real::from(20_u8),
            80,
            GeometryContext::STRICT,
        )
        .expect("valid sampled mechanical fixture")
        .value
    });
    config.run(
        "profile_primitives",
        "constructor",
        "hilbert_curve",
        8,
        || {
            let strings = curve::hilbert_strings(
                &curve::square(Real::from(8), GeometryContext::STRICT)
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .expect("valid planar fixture"),
                3,
                Real::from(1),
                GeometryContext::STRICT,
            )
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("exact Hilbert strings in a square");
            Measurement::new(1, strings.len() as u64, strings.len() as u64)
        },
    );

    let cubic_wire = curve::bezier_path(&bezier_control, GeometryContext::STRICT)
        .expect("open cubic Bezier path")
        .value;
    let projection = FiniteProjectionOptions::try_new(1.0e-3)
        .expect("positive finite projection tolerance");
    config.run(
        "profile_curves",
        "finite_projection",
        "cubic_bezier",
        8,
        || {
            let polyline = black_box(&cubic_wire)
                .project_to_finite_polyline(&projection)
                .expect("finite Bezier projection");
            let points = polyline.points().len();
            Measurement::new(1, points as u64, points as u64)
        },
    );
    let closed_control = [
        [Real::from(0), Real::from(0)],
        [Real::from(4), Real::from(0)],
        [Real::from(4), Real::from(4)],
        [Real::from(0), Real::from(0)],
    ];
    let curved_region = curve::bezier_region(&closed_control, GeometryContext::STRICT)
        .expect("closed Bezier region")
        .value;
    config.run("profile_curves", "extrusion", "cubic_region", 4, || {
        let mesh = curve::try_extrude(
            black_box(&curved_region),
            Real::from(2),
            csgrs::GeometryContext::STRICT,
        )
        .expect("extrusion")
        .into_value();
        Measurement::new(1, mesh.triangles.len() as u64, mesh.triangles.len() as u64)
    });

    let disjoint = curve::transformed(
        &curve::square(Real::from(2), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture"),
        &Matrix4::affine_translation([Real::from(10), Real::zero(), Real::zero()]),
        csgrs::GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified)
    .expect("valid planar transform fixture");
    config.run(
        "profile_curves",
        "boolean",
        "curved_line_arc_union",
        4,
        || {
            let result = black_box(
                curved_region
                    .boolean_region(&disjoint, hypercurve::BooleanOp::Union)
                    .unwrap(),
            );
            Measurement::new(1, result.len() as u64, result.len() as u64)
        },
    );
}
