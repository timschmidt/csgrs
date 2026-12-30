//! Timed HyperBREP workloads for exact geometry, topology and derived outputs.

use std::hint::black_box;
use std::time::Instant;

use hyperbrep::{
    Curve3, Direction, Model, Point3, RawModel, Real, STRICT_PREDICATES, SolidPointLocation,
    Surface, SurfaceIntersectionOperand, SurfaceSurfaceIntersection, Vector3, boolean, builder,
};
use hypercurve::{
    CircularArc2, Curve2, CurvePath2, LineSeg2, Point2 as CurvePoint2, QuadraticBezier2,
};
use hyperlimit::{Certainty, PredicateOutcome, compare_reals};

/// Embed integer fixture positions exactly in model coordinates.
fn point(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(Real::from(x), Real::from(y), Real::from(z))
}

/// Take the edge’s end vertex when the loop traverses it in reverse, otherwise take
/// its start.
fn directed_start(edge_use: hyperbrep::EdgeUseRef<'_>) -> hyperbrep::VertexRef<'_> {
    let edge = edge_use.edge();
    match edge_use.direction() {
        Direction::Forward => edge.start(),
        Direction::Reversed => edge.end(),
    }
}

/// Borrow the fixture solid after requiring exactly one in the model.
fn only_solid(model: &Model) -> hyperbrep::SolidRef<'_> {
    assert_eq!(model.counts().solids, 1, "fixture requires one solid");
    model.solids().next().expect("one fixture solid")
}

/// Require certified equality with the independent area or volume formula.
/// Report the predicate outcome on failure, including any unresolved stage.
#[track_caller]
fn assert_measure(actual: &Real, expected: &Real) {
    let outcome = compare_reals(actual, expected, STRICT_PREDICATES);
    assert!(
        matches!(
            outcome,
            PredicateOutcome::Decided {
                value: std::cmp::Ordering::Equal,
                certainty: Certainty::Exact | Certainty::Filtered,
                ..
            }
        ),
        "measure comparison failed: {outcome:?}"
    );
}

/// Report ownership type sizes and time fixed groups of construction, query,
/// intersection and Boolean operations. Failed expectations abort the run. Checksums
/// count successful checks or output elements. They do not establish geometric
/// equality. The chordal workloads materialize lossy output with exact vertices.
fn main() {
    println!(
        "ownership_layout_bytes: Model={} VertexRef={} SolidRef={} VertexKey={} BodySet={}",
        std::mem::size_of::<Model>(),
        std::mem::size_of::<hyperbrep::VertexRef<'_>>(),
        std::mem::size_of::<hyperbrep::SolidRef<'_>>(),
        std::mem::size_of::<hyperbrep::VertexKey>(),
        std::mem::size_of::<hyperbrep::BodySet>(),
    );
    /// Build and query each cuboid, cylinder and sphere this many times.
    const ITERATIONS: usize = 1_000;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..ITERATIONS {
        let model_selection =
            builder::cuboid(black_box(point(-2, -3, -5)), black_box(point(7, 11, 13)))
                .expect("benchmark cuboid");
        let model = model_selection.model();
        let solid = model_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let volume = only_solid(model).volume().expect("benchmark volume");
        assert_measure(&volume, &Real::from(2_268));
        assert_eq!(
            solid
                .classify_point(&point(0, 0, 0))
                .expect("benchmark classification"),
            SolidPointLocation::Inside
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "planar_kernel/cuboid_build_measure_classify: {ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / ITERATIONS as u32,
    );

    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..ITERATIONS {
        let model_selection = builder::cylinder(black_box(Real::from(2)), black_box(Real::from(3)))
            .expect("benchmark cylinder");
        let model = model_selection.model();
        let solid = model_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let volume = only_solid(model).volume().expect("benchmark volume");
        assert_measure(&volume, &(Real::from(12) * Real::pi()));
        assert_eq!(
            solid
                .classify_point(&point(0, 0, 1))
                .expect("benchmark classification"),
            SolidPointLocation::Inside
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "analytic_kernel/cylinder_build_measure_classify: {ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / ITERATIONS as u32,
    );

    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..ITERATIONS {
        let model_selection = builder::sphere(black_box(Real::from(3))).expect("benchmark sphere");
        let model = model_selection.model();
        let solid = model_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let volume = only_solid(model).volume().expect("benchmark volume");
        assert_measure(&volume, &(Real::from(36) * Real::pi()));
        assert_eq!(
            solid
                .classify_point(&point(0, 0, 0))
                .expect("benchmark classification"),
            SolidPointLocation::Inside
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "analytic_kernel/sphere_build_measure_classify: {ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / ITERATIONS as u32,
    );

    /// Repeat frustum construction, volume comparison and interior classification.
    const FRUSTUM_ITERATIONS: usize = 100;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..FRUSTUM_ITERATIONS {
        let model_selection = builder::cone_frustum(
            black_box(Real::from(2)),
            black_box(Real::one()),
            black_box(Real::from(3)),
        )
        .expect("benchmark cone frustum");
        let model = model_selection.model();
        let solid = model_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let volume = only_solid(model).volume().expect("benchmark volume");
        assert_measure(&volume, &(Real::from(7) * Real::pi()));
        assert_eq!(
            solid
                .classify_point(&point(0, 0, 1))
                .expect("benchmark classification"),
            SolidPointLocation::Inside
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "analytic_kernel/cone_frustum_build_measure_classify: {FRUSTUM_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / FRUSTUM_ITERATIONS as u32,
    );

    /// Measure the native ring torus separately from its profile revolution equivalent.
    const TORUS_ITERATIONS: usize = 250;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TORUS_ITERATIONS {
        let model_selection = builder::torus(black_box(Real::from(3)), black_box(Real::one()))
            .expect("benchmark torus");
        let model = model_selection.model();
        let solid = model_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let volume = only_solid(model).volume().expect("benchmark volume");
        assert_measure(&volume, &(Real::from(6) * Real::pi() * Real::pi()));
        assert_eq!(
            solid
                .classify_point(&point(3, 0, 0))
                .expect("benchmark classification"),
            SolidPointLocation::Inside
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "analytic_kernel/torus_build_measure_classify: {TORUS_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TORUS_ITERATIONS as u32,
    );

    /// Revolve a rectangle away from the axis and check the annular solid.
    const REVOLUTION_ITERATIONS: usize = 100;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..REVOLUTION_ITERATIONS {
        let profile = [
            hyperbrep::Point2::new(Real::one(), Real::zero()),
            hyperbrep::Point2::new(Real::from(3), Real::zero()),
            hyperbrep::Point2::new(Real::from(3), Real::from(2)),
            hyperbrep::Point2::new(Real::one(), Real::from(2)),
        ];
        let model_selection = builder::revolve(black_box(&profile)).expect("benchmark revolution");
        let model = model_selection.model();
        let solid = model_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let volume = only_solid(model).volume().expect("benchmark volume");
        assert_measure(&volume, &(Real::from(16) * Real::pi()));
        assert_eq!(
            solid
                .classify_point(&point(2, 0, 1))
                .expect("benchmark classification"),
            SolidPointLocation::Inside
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "analytic_kernel/revolve_build_measure_classify: {REVOLUTION_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / REVOLUTION_ITERATIONS as u32,
    );

    /// Build the circular profile from two semicircles on each revolution.
    const CURVED_REVOLUTION_ITERATIONS: usize = 100;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..CURVED_REVOLUTION_ITERATIONS {
        let center = hypercurve::Point2::new(Real::from(3), Real::zero());
        let profile = hypercurve::Contour2::try_new(vec![
            hypercurve::Segment2::Arc(
                hypercurve::CircularArc2::try_from_center(
                    hypercurve::Point2::new(Real::from(4), Real::zero()),
                    hypercurve::Point2::new(Real::from(2), Real::zero()),
                    center.clone(),
                    false,
                )
                .expect("benchmark upper profile arc"),
            ),
            hypercurve::Segment2::Arc(
                hypercurve::CircularArc2::try_from_center(
                    hypercurve::Point2::new(Real::from(2), Real::zero()),
                    hypercurve::Point2::new(Real::from(4), Real::zero()),
                    center,
                    false,
                )
                .expect("benchmark lower profile arc"),
            ),
        ])
        .expect("benchmark profile contour");
        let model_selection =
            builder::revolve_contour(black_box(&profile)).expect("benchmark curved revolution");
        let model = model_selection.model();
        let solid = model_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let volume = only_solid(model).volume().expect("benchmark volume");
        assert_measure(&volume, &(Real::from(6) * Real::pi() * Real::pi()));
        assert_eq!(
            solid
                .classify_point(&point(3, 0, 0))
                .expect("benchmark classification"),
            SolidPointLocation::Inside
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "analytic_kernel/two_semicircle_revolution_build_measure_classify: {CURVED_REVOLUTION_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / CURVED_REVOLUTION_ITERATIONS as u32,
    );

    /// Sweep the rectangle along a slanted line in a scaled section frame.
    const SWEEP_ITERATIONS: usize = 250;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SWEEP_ITERATIONS {
        let profile = [
            hyperbrep::Point2::new(Real::zero(), Real::zero()),
            hyperbrep::Point2::new(Real::from(2), Real::zero()),
            hyperbrep::Point2::new(Real::from(2), Real::from(3)),
            hyperbrep::Point2::new(Real::zero(), Real::from(3)),
        ];
        let model_selection = builder::sweep(
            black_box(&profile),
            Point3::origin(),
            hyperbrep::Vector3::from_xyz(Real::from(2), Real::zero(), Real::zero()),
            hyperbrep::Vector3::from_xyz(Real::zero(), Real::from(3), Real::zero()),
            hyperbrep::Vector3::from_xyz(Real::one(), Real::zero(), Real::from(4)),
        )
        .expect("benchmark linear sweep");
        let model = model_selection.model();
        let solid = model_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let volume = only_solid(model).volume().expect("benchmark volume");
        assert_measure(&volume, &Real::from(144));
        assert_eq!(
            solid
                .classify_point(&Point3::new(
                    (Real::from(5) / Real::from(2)).unwrap(),
                    Real::from(3),
                    Real::from(2),
                ))
                .expect("benchmark classification"),
            SolidPointLocation::Inside
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "analytic_kernel/linear_sweep_build_measure_classify: {SWEEP_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SWEEP_ITERATIONS as u32,
    );

    /// Run each of the fixed-frame rational sweep and moving-frame taper loops.
    const CURVED_SWEEP_ITERATIONS: usize = 100;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..CURVED_SWEEP_ITERATIONS {
        let profile = [
            hyperbrep::Point2::new(Real::zero(), Real::zero()),
            hyperbrep::Point2::new(Real::from(2), Real::zero()),
            hyperbrep::Point2::new(Real::from(2), Real::from(2)),
            hyperbrep::Point2::new(Real::zero(), Real::from(2)),
        ];
        let path = Curve3::rational_bezier(
            vec![point(0, 0, 0), point(1, 0, 1), point(0, 0, 4)],
            vec![Real::one(), Real::from(2), Real::from(3)],
        )
        .expect("benchmark curved sweep path");
        let model_selection = builder::sweep_curve(
            black_box(&profile),
            Vector3::x(),
            Vector3::y(),
            black_box(path),
        )
        .expect("benchmark curved sweep");
        let model = model_selection.model();
        let solid = model_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let volume = only_solid(model).volume().expect("benchmark volume");
        assert_measure(&volume, &Real::from(16));
        assert_eq!(
            solid
                .classify_point(&Point3::new(
                    (Real::from(3) / Real::from(2)).unwrap(),
                    Real::one(),
                    Real::from(2),
                ))
                .expect("benchmark classification"),
            SolidPointLocation::Inside
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/fixed_frame_curved_sweep_build_measure_classify: {CURVED_SWEEP_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / CURVED_SWEEP_ITERATIONS as u32,
    );

    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..CURVED_SWEEP_ITERATIONS {
        let profile = [
            hyperbrep::Point2::new(Real::zero(), Real::zero()),
            hyperbrep::Point2::new(Real::from(2), Real::zero()),
            hyperbrep::Point2::new(Real::from(2), Real::from(2)),
            hyperbrep::Point2::new(Real::zero(), Real::from(2)),
        ];
        let frame = hyperbrep::RationalBezierSweepFrame::try_new(
            vec![point(0, 0, 0), point(0, 0, 3)],
            vec![
                Vector3::x(),
                Vector3::from_xyz(Real::from(2), Real::zero(), Real::zero()),
            ],
            vec![
                Vector3::y(),
                Vector3::from_xyz(Real::zero(), Real::from(2), Real::zero()),
            ],
            vec![Real::one(), Real::one()],
        )
        .expect("benchmark moving sweep frame");
        let model_selection = builder::sweep_moving_frame(black_box(&profile), black_box(frame))
            .expect("benchmark moving-frame sweep");
        let model = model_selection.model();
        let solid = model_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let volume = only_solid(model).volume().expect("benchmark volume");
        assert_measure(&volume, &Real::from(28));
        assert_eq!(
            solid
                .classify_point(&Point3::new(
                    (Real::from(3) / Real::from(2)).unwrap(),
                    (Real::from(3) / Real::from(2)).unwrap(),
                    (Real::from(3) / Real::from(2)).unwrap(),
                ))
                .expect("benchmark classification"),
            SolidPointLocation::Inside
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/moving_frame_taper_build_measure_classify: {CURVED_SWEEP_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / CURVED_SWEEP_ITERATIONS as u32,
    );

    /// Build each two-section loft, first homothetic and then with a bilinear wall.
    const LOFT_ITERATIONS: usize = 250;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..LOFT_ITERATIONS {
        let sections = [
            hyperbrep::LoftSection {
                profile: vec![
                    hyperbrep::Point2::new(Real::zero(), Real::zero()),
                    hyperbrep::Point2::new(Real::from(2), Real::zero()),
                    hyperbrep::Point2::new(Real::from(2), Real::from(2)),
                    hyperbrep::Point2::new(Real::zero(), Real::from(2)),
                ],
                z: Real::zero(),
            },
            hyperbrep::LoftSection {
                profile: vec![
                    hyperbrep::Point2::new(Real::one(), Real::one()),
                    hyperbrep::Point2::new(Real::from(5), Real::one()),
                    hyperbrep::Point2::new(Real::from(5), Real::from(5)),
                    hyperbrep::Point2::new(Real::one(), Real::from(5)),
                ],
                z: Real::from(3),
            },
        ];
        let model_selection = builder::loft(black_box(&sections)).expect("benchmark loft");
        let model = model_selection.model();
        let solid = model_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let volume = only_solid(model).volume().expect("benchmark volume");
        assert_measure(&volume, &Real::from(28));
        assert_eq!(
            solid
                .classify_point(&point(2, 2, 1))
                .expect("benchmark classification"),
            SolidPointLocation::Inside
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "analytic_kernel/homothetic_loft_build_measure_classify: {LOFT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / LOFT_ITERATIONS as u32,
    );

    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..LOFT_ITERATIONS {
        let sections = [
            hyperbrep::LoftSection {
                profile: vec![
                    hyperbrep::Point2::new(Real::zero(), Real::zero()),
                    hyperbrep::Point2::new(Real::from(2), Real::zero()),
                    hyperbrep::Point2::new(Real::from(2), Real::from(2)),
                    hyperbrep::Point2::new(Real::zero(), Real::from(2)),
                ],
                z: Real::zero(),
            },
            hyperbrep::LoftSection {
                profile: vec![
                    hyperbrep::Point2::new(Real::one(), Real::one()),
                    hyperbrep::Point2::new(Real::from(5), Real::one()),
                    hyperbrep::Point2::new(Real::from(4), Real::from(5)),
                    hyperbrep::Point2::new(Real::one(), Real::from(5)),
                ],
                z: Real::from(3),
            },
        ];
        let model_selection =
            builder::loft(black_box(&sections)).expect("benchmark convex corresponding loft");
        let model = model_selection.model();
        let solid = model_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let volume = only_solid(model).volume().expect("benchmark volume");
        assert_measure(&volume, &(Real::from(51) / Real::from(2)).unwrap());
        assert_eq!(
            solid
                .classify_point(&Point3::new(
                    Real::one(),
                    Real::one(),
                    (Real::from(3) / Real::from(2)).unwrap(),
                ))
                .expect("benchmark classification"),
            SolidPointLocation::Inside
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/convex_corresponding_bilinear_loft_build_measure_classify: {LOFT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / LOFT_ITERATIONS as u32,
    );

    /// Rebuild the three-section loft and classify a point at the middle section.
    const MULTI_LOFT_ITERATIONS: usize = 100;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..MULTI_LOFT_ITERATIONS {
        let sections = [
            hyperbrep::LoftSection {
                profile: vec![
                    hyperbrep::Point2::new(Real::zero(), Real::zero()),
                    hyperbrep::Point2::new(Real::from(2), Real::zero()),
                    hyperbrep::Point2::new(Real::from(2), Real::from(2)),
                    hyperbrep::Point2::new(Real::zero(), Real::from(2)),
                ],
                z: Real::zero(),
            },
            hyperbrep::LoftSection {
                profile: vec![
                    hyperbrep::Point2::new(Real::one(), Real::one()),
                    hyperbrep::Point2::new(Real::from(5), Real::one()),
                    hyperbrep::Point2::new(Real::from(5), Real::from(5)),
                    hyperbrep::Point2::new(Real::one(), Real::from(5)),
                ],
                z: Real::from(2),
            },
            hyperbrep::LoftSection {
                profile: vec![
                    hyperbrep::Point2::new(Real::zero(), Real::zero()),
                    hyperbrep::Point2::new(Real::from(6), Real::zero()),
                    hyperbrep::Point2::new(Real::from(6), Real::from(3)),
                    hyperbrep::Point2::new(Real::zero(), Real::from(3)),
                ],
                z: Real::from(5),
            },
        ];
        let model_selection =
            builder::loft(black_box(&sections)).expect("benchmark multi-section loft");
        let model = model_selection.model();
        let solid = model_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let volume = only_solid(model).volume().expect("benchmark volume");
        assert_measure(&volume, &(Real::from(212) / Real::from(3)).unwrap());
        assert_eq!(
            solid
                .classify_point(&point(2, 2, 2))
                .expect("benchmark seam classification"),
            SolidPointLocation::Inside
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/multi_section_c0_loft_build_measure_classify: {MULTI_LOFT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / MULTI_LOFT_ITERATIONS as u32,
    );

    /// Repeat each split, partition or cap replacement from the same source model.
    const EDIT_ITERATIONS: usize = 250;
    let edit_source_selection =
        builder::cuboid(point(0, 0, 0), point(2, 2, 2)).expect("benchmark edit source");
    let edit_source = edit_source_selection.model();
    let edge = edit_source.edges().next().expect("cuboid has edges");
    let edge_midpoint = ((edge.domain().start().try_real().expect("native trim")
        + edge.domain().end().try_real().expect("native trim"))
        / Real::from(2))
    .expect("two is nonzero");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..EDIT_ITERATIONS {
        let edited_change = edge
            .split(black_box(edge_midpoint.clone().into()))
            .expect("benchmark edge split");
        let edited = edited_change.model();
        assert_measure(
            &only_solid(edited).volume().expect("edited volume"),
            &Real::from(8),
        );
        checksum += 1;
        black_box(edited);
    }
    let elapsed = started.elapsed();
    println!(
        "editing_kernel/cuboid_edge_split_revalidate: {EDIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / EDIT_ITERATIONS as u32,
    );

    let face = edit_source.faces().nth(1).expect("cuboid has top cap");
    let outer = face.outer().expect("top cap is trimmed");
    let uses = outer.edge_uses().collect::<Vec<_>>();
    let start = directed_start(uses[0]);
    let end = directed_start(uses[2]);
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..EDIT_ITERATIONS {
        let edited_change = face
            .split(black_box(start), black_box(end))
            .expect("benchmark face split");
        let edited = edited_change.model();
        assert_measure(
            &only_solid(edited).volume().expect("edited volume"),
            &Real::from(8),
        );
        checksum += 1;
        black_box(edited);
    }
    let elapsed = started.elapsed();
    println!(
        "editing_kernel/cuboid_face_split_revalidate: {EDIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / EDIT_ITERATIONS as u32,
    );

    let edge_midpoint = |use_id: hyperbrep::EdgeUseRef<'_>| {
        let edge = use_id.edge();
        let parameter = ((edge.domain().start().try_real().expect("native trim")
            + edge.domain().end().try_real().expect("native trim"))
            / Real::from(2))
        .expect("two is nonzero");
        edge.curve()
            .point_at(&parameter.into())
            .expect("edge midpoint evaluates")
            .try_coordinates()
            .expect("authored midpoint has coordinates")
            .clone()
    };
    let trace =
        Curve3::line(edge_midpoint(uses[0]), edge_midpoint(uses[2])).expect("planar split trace");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..EDIT_ITERATIONS {
        let edited_change = face
            .split_by_curve(black_box(&trace))
            .expect("benchmark curve-driven face split");
        let edited = edited_change.model();
        assert_measure(
            &only_solid(edited).volume().expect("edited volume"),
            &Real::from(8),
        );
        checksum += 1;
        black_box(edited);
    }
    let elapsed = started.elapsed();
    println!(
        "editing_kernel/cuboid_curve_face_split_revalidate: {EDIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / EDIT_ITERATIONS as u32,
    );

    let directed_point = |use_id: hyperbrep::EdgeUseRef<'_>, numerator: i32| {
        let edge_use = use_id;
        let edge = edge_use.edge();
        let fraction =
            (Real::from(numerator) / Real::from(3)).expect("three is a nonzero denominator");
        let span = edge.domain().end().try_real().expect("native trim")
            - edge.domain().start().try_real().expect("native trim");
        let offset = span * fraction;
        let parameter = match edge_use.direction() {
            Direction::Forward => edge.domain().start().try_real().expect("native trim") + offset,
            Direction::Reversed => edge.domain().end().try_real().expect("native trim") - offset,
        };
        edge.curve()
            .point_at(&parameter.into())
            .expect("directed edge fraction evaluates")
            .try_coordinates()
            .expect("authored edge fraction has coordinates")
            .clone()
    };
    let trace_at = |numerator: i32| {
        Curve3::line(
            directed_point(uses[0], numerator),
            directed_point(uses[2], 3 - numerator),
        )
        .expect("opposite edge fractions define a split trace")
    };
    let traces = [trace_at(2), trace_at(1)];
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..EDIT_ITERATIONS {
        let edited_change = face
            .split_by_curves(black_box(&traces))
            .expect("benchmark deterministic multi-trace face partition");
        let edited = edited_change.model();
        let partition = edited_change.details();
        checksum += partition.faces().len();
        assert_measure(
            &only_solid(edited).volume().expect("partitioned volume"),
            &Real::from(8),
        );
        black_box(edited);
    }
    let elapsed = started.elapsed();
    println!(
        "editing_kernel/cuboid_multi_trace_face_partition_revalidate: {EDIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / EDIT_ITERATIONS as u32,
    );

    let vertex_point = |use_id| {
        directed_start(use_id)
            .point()
            .try_coordinates()
            .expect("authored vertex")
            .clone()
    };
    let crossing_traces = [
        Curve3::line(vertex_point(uses[0]), vertex_point(uses[2])).expect("first cap diagonal"),
        Curve3::line(vertex_point(uses[1]), vertex_point(uses[3])).expect("second cap diagonal"),
    ];
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..EDIT_ITERATIONS {
        let edited_change = face
            .split_by_curves(black_box(&crossing_traces))
            .expect("benchmark exact crossing-trace arrangement");
        let edited = edited_change.model();
        let partition = edited_change.details();
        checksum += partition.faces().len();
        assert_measure(
            &only_solid(edited).volume().expect("arranged volume"),
            &Real::from(8),
        );
        black_box(edited);
    }
    let elapsed = started.elapsed();
    println!(
        "editing_kernel/cuboid_crossing_trace_arrangement_revalidate: {EDIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / EDIT_ITERATIONS as u32,
    );

    let tensor_cap_source_selection =
        builder::cuboid(point(0, 0, 0), point(1, 1, 1)).expect("tensor-cap benchmark source");
    let tensor_cap_source = tensor_cap_source_selection.model();
    let tensor_cap_surface = tensor_cap_source
        .faces()
        .find_map(|face| {
            let surface = face.surface();
            let origin = surface
                .point_at(&{
                    let uv = &hyperbrep::Point2::new(Real::zero(), Real::zero());
                    hypercurve::Point2::new(uv.x.clone(), uv.y.clone()).into()
                })
                .map(|point| {
                    point
                        .try_coordinates()
                        .expect("represented surface fixture")
                        .clone()
                })
                .ok()?;
            (surface.kind() == hyperbrep::SurfaceKind::Plane
                && compare_reals(&origin.z, &Real::one(), STRICT_PREDICATES).value()
                    == Some(std::cmp::Ordering::Equal))
            .then_some(face.surface())
        })
        .expect("unit cuboid has an upper plane");
    let tensor_cap = Surface::rational_bezier(
        vec![
            vec![point(0, 0, 1), point(1, 0, 1)],
            vec![point(0, 1, 1), point(1, 1, 1)],
        ],
        vec![vec![Real::one(), Real::one()]; 2],
    )
    .expect("benchmark affine tensor cap");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..EDIT_ITERATIONS {
        let mut edit = tensor_cap_source.edit();
        edit.replace_surface(tensor_cap_surface, black_box(tensor_cap.clone()))
            .expect("benchmark cap replacement");
        let edited = edit.commit().expect("benchmark tensor-cap certificate");
        assert_measure(
            &only_solid(&edited).volume().expect("tensor-cap volume"),
            &Real::one(),
        );
        checksum += 1;
        black_box(edited);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/affine_tensor_cap_revalidate_measure: {EDIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / EDIT_ITERATIONS as u32,
    );

    /// Repeat each patch, path, stitching or intersection workload separately.
    /// A single section query may return more than one branch.
    const SPLINE_ITERATIONS: usize = 500;
    let controls = vec![
        vec![point(0, 0, 0), point(1, 0, 1), point(2, 0, 0)],
        vec![point(0, 1, 1), point(1, 1, 2), point(2, 1, 1)],
        vec![point(0, 2, 0), point(1, 2, 1), point(2, 2, 0)],
    ];
    let weights = vec![
        vec![Real::one(), Real::from(2), Real::one()],
        vec![Real::one(), Real::from(3), Real::one()],
        vec![Real::one(), Real::from(2), Real::one()],
    ];
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let model =
            builder::rational_bezier_patch(black_box(controls.clone()), black_box(weights.clone()))
                .expect("benchmark rational Bézier patch")
                .into_model();
        checksum += model.counts().faces;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/rational_bezier_patch_build_validate: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    let knots = vec![
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::one(),
        Real::one(),
        Real::one(),
    ];
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let model = builder::nurbs_patch(
            2,
            2,
            black_box(controls.clone()),
            black_box(weights.clone()),
            black_box(knots.clone()),
            black_box(knots.clone()),
        )
        .expect("benchmark NURBS patch")
        .into_model();
        checksum += model.counts().faces;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/nurbs_patch_build_validate: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    let curve_point = |x, y| CurvePoint2::new(Real::from(x), Real::from(y));
    let line = |x0, y0, x1, y1| {
        Curve2::try_from(
            LineSeg2::try_new(curve_point(x0, y0), curve_point(x1, y1))
                .expect("benchmark planar line"),
        )
        .unwrap()
    };
    let planar_outer = CurvePath2::try_new(vec![
        Curve2::try_nurbs(
            2,
            vec![curve_point(0, 0), curve_point(2, 0), curve_point(4, 0)],
            vec![Real::one(), Real::from(2), Real::from(3)],
            vec![
                Real::from(2),
                Real::from(2),
                Real::from(2),
                Real::from(5),
                Real::from(5),
                Real::from(5),
            ],
        )
        .expect("benchmark planar NURBS boundary"),
        line(4, 0, 4, 4),
        line(4, 4, 0, 4),
        line(0, 4, 0, 0),
    ])
    .expect("benchmark planar outer path");
    let planar_hole = CurvePath2::try_new(vec![
        line(1, 1, 2, 1),
        line(2, 1, 2, 2),
        line(2, 2, 1, 2),
        line(1, 2, 1, 1),
    ])
    .expect("benchmark planar hole path");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let model_selection = builder::planar_face(
            black_box(&planar_outer),
            black_box(std::slice::from_ref(&planar_hole)),
            black_box(point(5, -2, 7)),
            black_box(Vector3::from_xyz(Real::from(2), Real::zero(), Real::zero())),
            black_box(Vector3::from_xyz(Real::one(), Real::from(3), Real::zero())),
        )
        .expect("benchmark exact planar face");
        let model = model_selection.model();
        let face = model_selection.faces().next().expect("one selected entity");
        let area = face
            .area()
            .expect("benchmark exact planar spline region area");
        assert_measure(&area, &Real::from(90));
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/nurbs_planar_face_build_exact_area: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let model_selection = builder::extrude_path_region(
            black_box(&planar_outer),
            black_box(std::slice::from_ref(&planar_hole)),
            black_box(-Real::one()),
            black_box(Real::from(2)),
        )
        .expect("benchmark exact path extrusion");
        let model = model_selection.model();
        let volume = only_solid(model)
            .volume()
            .expect("benchmark exact path extrusion volume");
        assert_measure(&volume, &Real::from(45));
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/nurbs_path_extrusion_build_exact_volume: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    let extrusion_profile = Curve3::nurbs(
        2,
        vec![point(0, 0, 0), point(2, 1, 0), point(0, 2, 0)],
        vec![Real::one(), Real::from(2), Real::from(3)],
        vec![
            Real::from(2),
            Real::from(2),
            Real::from(2),
            Real::from(5),
            Real::from(5),
            Real::from(5),
        ],
    )
    .expect("benchmark planar NURBS extrusion profile");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let model_selection = builder::extrusion_patch(
            black_box(extrusion_profile.clone()),
            black_box(Vector3::x()),
            black_box(-Real::one()),
            black_box(Real::from(2)),
        )
        .expect("benchmark exact extrusion patch");
        let model = model_selection.model();
        let face = model_selection.faces().next().expect("one selected entity");
        let area = face
            .area()
            .expect("benchmark exact planar spline extrusion area");
        assert_measure(&area, &Real::from(6));
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/nurbs_extrusion_patch_build_exact_area: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    let revolution_profile = Curve3::nurbs(
        2,
        vec![point(2, 0, 0), point(3, 0, 1), point(4, 0, 2)],
        vec![Real::one(), Real::from(2), Real::from(3)],
        vec![
            Real::from(2),
            Real::from(2),
            Real::from(2),
            Real::from(5),
            Real::from(5),
            Real::from(5),
        ],
    )
    .expect("benchmark NURBS revolution profile");
    let quarter = (Real::pi() / Real::from(2)).expect("two is nonzero");
    let expected_revolution_area = Real::from(3)
        * Real::pi()
        * Real::from(2)
            .sqrt()
            .expect("positive integer has an exact square root expression");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let model_selection = builder::revolution_patch(
            black_box(revolution_profile.clone()),
            black_box(Point3::origin()),
            black_box(Vector3::z()),
            black_box(Real::zero()),
            black_box(quarter.clone()),
        )
        .expect("benchmark exact revolution patch");
        let model = model_selection.model();
        let face = model_selection.faces().next().expect("one selected entity");
        let area = face
            .area()
            .expect("benchmark exact rational line-image revolution area");
        assert_measure(&area, &expected_revolution_area);
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/nurbs_revolution_patch_build_exact_area: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    /// Time pairs of area queries, one on each prebuilt tensor face.
    const TENSOR_AREA_ITERATIONS: usize = 1_000;
    let affine_controls = vec![
        vec![point(0, 0, 0), point(2, 0, 0), point(4, 0, 0)],
        vec![point(0, 3, 0), point(2, 3, 0), point(4, 3, 0)],
        vec![point(0, 6, 0), point(2, 6, 0), point(4, 6, 0)],
    ];
    let separable_weights = vec![
        vec![Real::from(2), Real::from(4), Real::from(6)],
        vec![Real::from(5), Real::from(10), Real::from(15)],
        vec![Real::from(7), Real::from(14), Real::from(21)],
    ];
    let affine_bezier_selection =
        builder::rational_bezier_patch(affine_controls.clone(), separable_weights.clone())
            .expect("benchmark separably parameterized Bézier patch");
    let affine_bezier_face = affine_bezier_selection
        .faces()
        .next()
        .expect("one selected entity");
    let native_knots = vec![
        Real::from(2),
        Real::from(2),
        Real::from(2),
        Real::from(5),
        Real::from(5),
        Real::from(5),
    ];
    let affine_nurbs_selection = builder::nurbs_patch(
        2,
        2,
        affine_controls,
        separable_weights,
        native_knots.clone(),
        native_knots,
    )
    .expect("benchmark separably parameterized NURBS patch");
    let affine_nurbs_face = affine_nurbs_selection
        .faces()
        .next()
        .expect("one selected entity");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_AREA_ITERATIONS {
        for face in [affine_bezier_face, affine_nurbs_face] {
            let area = black_box(face).area().expect("benchmark exact tensor area");
            assert_measure(&area, &Real::from(24));
            checksum += 1;
            black_box(area);
        }
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/separable_affine_tensor_exact_area: {TENSOR_AREA_ITERATIONS} paired iterations in {elapsed:?} ({:?}/pair), checksum={checksum}",
        elapsed / TENSOR_AREA_ITERATIONS as u32,
    );

    let stitched_specs = vec![
        hyperbrep::TensorPatch::RationalBezier {
            control_points: vec![
                vec![point(0, 0, 0), point(1, 0, 0)],
                vec![point(0, 1, 0), point(1, 1, 1)],
            ],
            weights: vec![
                vec![Real::one(), Real::one()],
                vec![Real::one(), Real::from(2)],
            ],
        },
        hyperbrep::TensorPatch::RationalBezier {
            control_points: vec![
                vec![point(1, 0, 0), point(2, 0, 0)],
                vec![point(1, 1, 1), point(2, 1, 0)],
            ],
            weights: vec![
                vec![Real::from(3), Real::one()],
                vec![Real::from(6), Real::one()],
            ],
        },
    ];
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let model_selection = builder::tensor_patch_shell(black_box(stitched_specs.clone()))
            .expect("benchmark stitched tensor shell");
        let model = model_selection.model();
        let faces = model_selection.faces();
        checksum += faces.len();
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/projectively_stitched_tensor_patch_shell: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    #[cfg(feature = "tessellation")]
    {
        /// Approximate each face separately. Source incidence is certified only at vertices.
        const CHORDAL_ITERATIONS: usize = 100;
        let model_selection = builder::tensor_patch_shell(stitched_specs.clone())
            .expect("benchmark chordal source shell");
        let faces = model_selection.faces().collect::<Vec<_>>();
        let policy = hyperbrep::tessellation::ChordalApproximationPolicy::uniform(
            std::num::NonZeroUsize::new(4).expect("nonzero boundary subdivision"),
            3,
        );
        let started = Instant::now();
        let mut checksum = 0_usize;
        for _ in 0..CHORDAL_ITERATIONS {
            let artifact = hyperbrep::tessellation::approximate_face_chordally(
                black_box(faces[0]),
                black_box(policy),
            )
            .expect("benchmark explicit chordal face output");
            assert_eq!(
                artifact.source_relation(),
                hyperbrep::tessellation::ChordalSourceRelation::ExactAtVerticesOnly
            );
            assert!(!artifact.triangles().is_empty());
            checksum += artifact.triangles().len();
            black_box(artifact);
        }
        let elapsed = started.elapsed();
        println!(
            "derived_output/face_exact_vertex_chordal_approximation: {CHORDAL_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
            elapsed / CHORDAL_ITERATIONS as u32,
        );

        let analytic_selection =
            builder::cylinder(Real::from(2), Real::from(3)).expect("benchmark analytic source");
        let analytic_solid = analytic_selection
            .bodies()
            .next()
            .expect("one selected entity");
        let face = analytic_solid
            .outer()
            .faces()
            .next()
            .expect("benchmark analytic face");
        let started = Instant::now();
        let mut checksum = 0_usize;
        for _ in 0..CHORDAL_ITERATIONS {
            let artifact = hyperbrep::tessellation::approximate_face_chordally(
                black_box(face),
                black_box(policy),
            )
            .expect("benchmark curved-trim analytic chordal output");
            assert_eq!(
                artifact.source_relation(),
                hyperbrep::tessellation::ChordalSourceRelation::ExactAtVerticesOnly
            );
            assert!(!artifact.triangles().is_empty());
            checksum += artifact.triangles().len();
            black_box(artifact);
        }
        let elapsed = started.elapsed();
        println!(
            "derived_output/analytic_face_exact_vertex_chordal_approximation: {CHORDAL_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
            elapsed / CHORDAL_ITERATIONS as u32,
        );
    }

    let linear_tensor = Surface::rational_bezier(
        vec![
            vec![point(0, 0, 0), point(1, 2, 0), point(2, 0, 0)],
            vec![point(0, 0, 2), point(1, 2, 2), point(2, 0, 2)],
        ],
        vec![
            vec![Real::one(), Real::from(2), Real::one()],
            vec![Real::one(), Real::from(2), Real::one()],
        ],
    )
    .expect("benchmark linear tensor surface");
    let iso_plane =
        Surface::plane(point(0, 0, 1), Vector3::x(), Vector3::y()).expect("benchmark iso plane");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let SurfaceSurfaceIntersection::Curve(curve) = black_box(&linear_tensor)
            .intersect_surface(black_box(&iso_plane))
            .expect("benchmark exact tensor iso-curve intersection")
        else {
            panic!("linear tensor plane intersection must retain one curve");
        };
        checksum += 1;
        black_box(curve);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/linear_tensor_plane_iso_curve_intersection: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    let curved_translation_tensor = Surface::rational_bezier(
        vec![
            vec![point(0, 0, 0), point(2, 0, 0)],
            vec![point(0, 2, 1), point(2, 2, 1)],
            vec![point(0, 2, 2), point(2, 2, 2)],
        ],
        vec![
            vec![Real::one(), Real::one()],
            vec![Real::from(2), Real::from(2)],
            vec![Real::from(3), Real::from(3)],
        ],
    )
    .expect("benchmark curved translation tensor");
    let oblique_plane = Surface::plane(
        point(2, 0, 0),
        Vector3::y(),
        Vector3::from_xyz(Real::one(), Real::zero(), -Real::one()),
    )
    .expect("benchmark oblique plane");
    let midpoint = (Real::one() / Real::from(2)).expect("exact benchmark midpoint");
    let midpoint_parameter = hyperbrep::Parameter::from(midpoint.clone());
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let SurfaceSurfaceIntersection::Curve(curve) = black_box(&curved_translation_tensor)
            .intersect_surface(black_box(&oblique_plane))
            .expect("benchmark exact non-isoparametric tensor section")
        else {
            panic!("curved translation tensor must retain one exact section");
        };
        let pcurve = curve
            .second_pcurve()
            .materialize()
            .expect("benchmark exact rational graph pcurve");
        black_box(curve.curve().point_at(black_box(&midpoint_parameter)))
            .expect("benchmark exact section evaluation");
        checksum += 1;
        black_box(pcurve);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/curved_translation_tensor_plane_noniso_intersection: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    let rational_bilinear_tensor = Surface::rational_bezier(
        vec![
            vec![point(0, 0, 0), point(2, 0, 0)],
            vec![point(0, 2, 0), point(2, 2, 1)],
        ],
        vec![
            vec![Real::one(), Real::from(2)],
            vec![Real::from(3), Real::from(4)],
        ],
    )
    .expect("benchmark weighted rational bilinear tensor");
    let bilinear_plane = Surface::plane(
        point(1, 0, 0),
        Vector3::y(),
        Vector3::from_xyz(Real::from(2), Real::zero(), -Real::one()),
    )
    .expect("benchmark bilinear section plane");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let SurfaceSurfaceIntersection::Curve(curve) = black_box(&rational_bilinear_tensor)
            .intersect_surface(black_box(&bilinear_plane))
            .expect("benchmark exact weighted bilinear section")
        else {
            panic!("weighted bilinear tensor must retain one exact section");
        };
        black_box(curve.curve().point_at(black_box(&midpoint_parameter)))
            .expect("benchmark exact rational-quartic section evaluation");
        black_box(
            curve
                .first_pcurve()
                .point_at(black_box(&midpoint_parameter)),
        )
        .expect("benchmark exact rational-quadratic graph evaluation");
        checksum += 1;
        black_box(curve);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/rational_bilinear_tensor_plane_rational_quartic_intersection: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    let native_nurbs_bilinear_tensor = Surface::nurbs(
        1,
        1,
        vec![
            vec![point(0, 0, 0), point(2, 0, 0)],
            vec![point(0, 2, 0), point(2, 2, 1)],
        ],
        vec![
            vec![Real::one(), Real::from(2)],
            vec![Real::from(3), Real::from(4)],
        ],
        vec![Real::from(2), Real::from(2), Real::from(5), Real::from(5)],
        vec![Real::from(-3), Real::from(-3), Real::from(7), Real::from(7)],
    )
    .expect("benchmark native-domain weighted NURBS bilinear tensor");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let SurfaceSurfaceIntersection::Curve(curve) = black_box(&native_nurbs_bilinear_tensor)
            .intersect_surface(black_box(&bilinear_plane))
            .expect("benchmark exact native-domain weighted bilinear section")
        else {
            panic!("weighted NURBS bilinear tensor must retain one exact section");
        };
        black_box(curve.curve().point_at(black_box(&midpoint_parameter)))
            .expect("benchmark exact native rational-quartic section evaluation");
        black_box(
            curve
                .first_pcurve()
                .point_at(black_box(&midpoint_parameter)),
        )
        .expect("benchmark exact native rational-quadratic graph evaluation");
        checksum += 1;
        black_box(curve);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/native_nurbs_bilinear_plane_rational_quartic_intersection: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    let fraction = |numerator: i32, denominator: i32| {
        (Real::from(numerator) / Real::from(denominator)).expect("benchmark rational denominator")
    };
    let pole_branch_tensor = Surface::rational_bezier(
        vec![
            vec![
                Point3::new(Real::zero(), Real::zero(), fraction(3, 16)),
                Point3::new(Real::from(2), Real::zero(), fraction(-5, 32)),
            ],
            vec![
                Point3::new(Real::zero(), Real::from(2), fraction(-5, 48)),
                Point3::new(Real::from(2), Real::from(2), fraction(3, 64)),
            ],
        ],
        vec![
            vec![Real::one(), Real::from(2)],
            vec![Real::from(3), Real::from(4)],
        ],
    )
    .expect("benchmark weighted rational bilinear pole tensor");
    let pole_plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y())
        .expect("benchmark bilinear pole plane");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let SurfaceSurfaceIntersection::Curves(branches) = black_box(&pole_branch_tensor)
            .intersect_surface(black_box(&pole_plane))
            .expect("benchmark exact bounded bilinear pole branches")
        else {
            panic!("weighted bilinear pole tensor must retain two exact branches");
        };
        assert_eq!(branches.len(), 2);
        for branch in &branches {
            black_box(branch.curve().point_at(black_box(&midpoint_parameter)))
                .expect("benchmark bounded rational-quartic branch evaluation");
            black_box(
                branch
                    .first_pcurve()
                    .point_at(black_box(&midpoint_parameter)),
            )
            .expect("benchmark bounded rational-quadratic branch evaluation");
            checksum += 1;
        }
        black_box(branches);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/rational_bilinear_tensor_plane_two_pole_branches: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    let contained_tensor = Surface::rational_bezier(
        vec![
            vec![point(0, 0, 0), point(2, 0, 0)],
            vec![point(0, 2, 0), point(2, 2, 0)],
        ],
        vec![
            vec![Real::one(), Real::from(2)],
            vec![Real::from(3), Real::from(4)],
        ],
    )
    .expect("benchmark plane-contained weighted bilinear tensor");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::Second) =
            black_box(&pole_plane)
                .intersect_surface(black_box(&contained_tensor))
                .expect("benchmark exact bounded tensor containment")
        else {
            panic!("planar weighted tensor must retain its exact contained-surface relation");
        };
        checksum += 1;
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/rational_bilinear_tensor_plane_complete_containment: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    let contained_patch_selection = builder::rational_bezier_patch(
        vec![
            vec![point(0, 0, 0), point(2, 0, 0)],
            vec![point(0, 2, 0), point(2, 2, 0)],
        ],
        vec![
            vec![Real::one(), Real::from(2)],
            vec![Real::from(3), Real::from(4)],
        ],
    )
    .expect("benchmark contained tensor face");
    let contained_face = contained_patch_selection
        .faces()
        .next()
        .expect("one selected entity");
    let partial_outline = CurvePath2::try_new(vec![
        Curve2::try_from(
            LineSeg2::try_new(
                CurvePoint2::new(Real::one(), -Real::one()),
                CurvePoint2::new(Real::from(3), -Real::one()),
            )
            .expect("benchmark partial plane edge"),
        )
        .unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(
                CurvePoint2::new(Real::from(3), -Real::one()),
                CurvePoint2::new(Real::from(3), Real::from(3)),
            )
            .expect("benchmark partial plane edge"),
        )
        .unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(
                CurvePoint2::new(Real::from(3), Real::from(3)),
                CurvePoint2::new(Real::one(), Real::from(3)),
            )
            .expect("benchmark partial plane edge"),
        )
        .unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(
                CurvePoint2::new(Real::one(), Real::from(3)),
                CurvePoint2::new(Real::one(), -Real::one()),
            )
            .expect("benchmark partial plane edge"),
        )
        .unwrap(),
    ])
    .expect("benchmark partial plane outline");
    let partial_plane_selection = builder::planar_face(
        &partial_outline,
        &[],
        point(0, 0, 0),
        Vector3::from_xyz(Real::one(), Real::zero(), Real::zero()),
        Vector3::from_xyz(Real::zero(), Real::one(), Real::zero()),
    )
    .expect("benchmark partial plane face");
    let partial_face = partial_plane_selection
        .faces()
        .next()
        .expect("one selected entity");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPLINE_ITERATIONS {
        let pair = boolean::intersect_faces(black_box(contained_face), black_box(partial_face))
            .expect("benchmark exact contained-face trim")
            .expect("benchmark overlapping contained faces");
        let boolean::FacePairTrim::SurfaceRegion { region, .. } = pair.details().trim() else {
            panic!("partial tensor/plane faces must retain an exact surface region");
        };
        assert!(!region.is_empty());
        checksum += 1;
        black_box(pair);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/rational_bilinear_tensor_plane_partial_face_region: {SPLINE_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPLINE_ITERATIONS as u32,
    );

    /// Repeat each section and split, or partition using precomputed crossing traces.
    const TENSOR_GRAPH_SPLIT_ITERATIONS: usize = 100;
    let graph_patch_selection = builder::rational_bezier_patch(
        vec![
            vec![point(0, 0, 0), point(2, 0, 0)],
            vec![point(0, 2, 1), point(2, 2, 1)],
            vec![point(0, 2, 2), point(2, 2, 2)],
        ],
        vec![
            vec![Real::one(), Real::one()],
            vec![Real::from(2), Real::from(2)],
            vec![Real::from(3), Real::from(3)],
        ],
    )
    .expect("benchmark graph tensor patch");
    let graph_face = graph_patch_selection
        .faces()
        .next()
        .expect("one selected entity");
    let graph_surface = graph_face.surface();
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_GRAPH_SPLIT_ITERATIONS {
        let SurfaceSurfaceIntersection::Curve(curve) = black_box(graph_surface)
            .intersect_surface(black_box(&oblique_plane))
            .expect("benchmark exact graph tensor section")
        else {
            panic!("graph tensor must retain one exact section");
        };
        let split_change = graph_face
            .split_by_surface_curve(&curve, SurfaceIntersectionOperand::First)
            .expect("benchmark non-isoparametric tensor face split");
        let split = split_change.model();
        assert_eq!(split.counts().faces, 2);
        checksum += split.counts().faces;
        black_box(split);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/noniso_tensor_face_intersection_and_validated_split: {TENSOR_GRAPH_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_GRAPH_SPLIT_ITERATIONS as u32,
    );

    let nurbs_graph_patch_selection = builder::nurbs_patch(
        1,
        2,
        vec![
            vec![point(0, 0, 0), point(2, 0, 0)],
            vec![point(0, 2, 1), point(2, 2, 1)],
            vec![point(0, 2, 2), point(2, 2, 2)],
        ],
        vec![
            vec![Real::one(), Real::one()],
            vec![Real::from(2), Real::from(2)],
            vec![Real::from(3), Real::from(3)],
        ],
        vec![Real::zero(), Real::zero(), Real::one(), Real::one()],
        vec![
            Real::from(2),
            Real::from(2),
            Real::from(2),
            Real::from(5),
            Real::from(5),
            Real::from(5),
        ],
    )
    .expect("benchmark NURBS graph tensor patch");
    let nurbs_graph_face = nurbs_graph_patch_selection
        .faces()
        .next()
        .expect("one selected entity");
    let nurbs_graph_surface = nurbs_graph_face.surface();
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_GRAPH_SPLIT_ITERATIONS {
        let SurfaceSurfaceIntersection::Curve(curve) = black_box(nurbs_graph_surface)
            .intersect_surface(black_box(&oblique_plane))
            .expect("benchmark exact NURBS graph tensor section")
        else {
            panic!("NURBS graph tensor must retain one exact section");
        };
        let split_change = nurbs_graph_face
            .split_by_surface_curve(&curve, SurfaceIntersectionOperand::First)
            .expect("benchmark non-isoparametric NURBS tensor face split");
        let split = split_change.model();
        assert_eq!(split.counts().faces, 2);
        checksum += split.counts().faces;
        black_box(split);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/noniso_nurbs_tensor_face_intersection_and_validated_split: {TENSOR_GRAPH_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_GRAPH_SPLIT_ITERATIONS as u32,
    );

    let v_nurbs_graph_patch_selection = builder::nurbs_patch(
        2,
        1,
        vec![
            vec![point(0, 0, 0), point(1, 2, 0), point(2, 2, 0)],
            vec![point(0, 0, 2), point(1, 2, 2), point(2, 2, 2)],
        ],
        vec![
            vec![Real::one(), Real::from(2), Real::from(3)],
            vec![Real::one(), Real::from(2), Real::from(3)],
        ],
        vec![
            Real::from(2),
            Real::from(2),
            Real::from(2),
            Real::from(5),
            Real::from(5),
            Real::from(5),
        ],
        vec![Real::from(7), Real::from(7), Real::from(11), Real::from(11)],
    )
    .expect("benchmark v-linear NURBS graph tensor patch");
    let v_nurbs_graph_face = v_nurbs_graph_patch_selection
        .faces()
        .next()
        .expect("one selected entity");
    let v_nurbs_graph_surface = v_nurbs_graph_face.surface();
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_GRAPH_SPLIT_ITERATIONS {
        let SurfaceSurfaceIntersection::Curve(curve) = black_box(v_nurbs_graph_surface)
            .intersect_surface(black_box(&oblique_plane))
            .expect("benchmark exact v-linear NURBS graph tensor section")
        else {
            panic!("v-linear NURBS graph tensor must retain one exact section");
        };
        let split_change = v_nurbs_graph_face
            .split_by_surface_curve(&curve, SurfaceIntersectionOperand::First)
            .expect("benchmark non-isoparametric v-linear NURBS tensor face split");
        let split = split_change.model();
        assert_eq!(split.counts().faces, 2);
        checksum += split.counts().faces;
        black_box(split);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/noniso_v_nurbs_tensor_face_intersection_and_validated_split: {TENSOR_GRAPH_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_GRAPH_SPLIT_ITERATIONS as u32,
    );

    let multi_span_graph_patch_selection = builder::nurbs_patch(
        1,
        2,
        vec![
            vec![point(0, 0, 0), point(2, 0, 0)],
            vec![point(0, 2, 1), point(2, 2, 1)],
            vec![point(0, 3, 1), point(2, 3, 1)],
            vec![point(0, 1, 2), point(2, 1, 2)],
        ],
        vec![
            vec![Real::one(), Real::one()],
            vec![Real::from(2), Real::from(2)],
            vec![Real::from(3), Real::from(3)],
            vec![Real::one(), Real::one()],
        ],
        vec![Real::from(7), Real::from(7), Real::from(11), Real::from(11)],
        vec![
            Real::from(2),
            Real::from(2),
            Real::from(2),
            Real::from(3),
            Real::from(5),
            Real::from(5),
            Real::from(5),
        ],
    )
    .expect("benchmark multi-span NURBS graph tensor patch");
    let multi_span_graph_face = multi_span_graph_patch_selection
        .faces()
        .next()
        .expect("one selected entity");
    let multi_span_graph_surface = multi_span_graph_face.surface();
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_GRAPH_SPLIT_ITERATIONS {
        let SurfaceSurfaceIntersection::Curve(curve) = black_box(multi_span_graph_surface)
            .intersect_surface(black_box(&oblique_plane))
            .expect("benchmark exact multi-span NURBS graph tensor section")
        else {
            panic!("multi-span NURBS graph tensor must retain one exact section");
        };
        let split_change = multi_span_graph_face
            .split_by_surface_curve(&curve, SurfaceIntersectionOperand::First)
            .expect("benchmark non-isoparametric multi-span NURBS tensor face split");
        let split = split_change.model();
        assert_eq!(split.counts().faces, 2);
        checksum += split.counts().faces;
        black_box(split);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/noniso_multi_span_nurbs_tensor_face_intersection_and_validated_split: {TENSOR_GRAPH_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_GRAPH_SPLIT_ITERATIONS as u32,
    );

    let partial_graph_patch_selection = builder::nurbs_patch(
        1,
        1,
        vec![
            vec![point(0, 0, 3), point(2, 0, 3)],
            vec![point(0, 1, 1), point(2, 1, 1)],
            vec![point(0, 2, 3), point(2, 2, 3)],
            vec![point(0, 3, 1), point(2, 3, 1)],
            vec![point(0, 4, 3), point(2, 4, 3)],
        ],
        vec![vec![Real::one(), Real::one()]; 5],
        vec![Real::from(7), Real::from(7), Real::from(11), Real::from(11)],
        vec![
            Real::from(2),
            Real::from(2),
            Real::from(3),
            Real::from(4),
            Real::from(5),
            Real::from(6),
            Real::from(6),
        ],
    )
    .expect("benchmark partially bounded NURBS graph tensor patch");
    let partial_graph_face = partial_graph_patch_selection
        .faces()
        .next()
        .expect("one selected entity");
    let partial_graph_surface = partial_graph_face.surface();
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_GRAPH_SPLIT_ITERATIONS {
        let SurfaceSurfaceIntersection::Curves(curves) = black_box(partial_graph_surface)
            .intersect_surface(black_box(&oblique_plane))
            .expect("benchmark exact partially bounded NURBS graph tensor sections")
        else {
            panic!("partial NURBS graph tensor must retain disjoint exact sections");
        };
        assert_eq!(curves.len(), 2);
        let partitioned_change = partial_graph_face
            .split_by_surface_curves(&curves, SurfaceIntersectionOperand::First)
            .expect("benchmark partially bounded NURBS tensor face partition");
        let partitioned = partitioned_change.model();
        let partition = partitioned_change.details();
        assert_eq!(partition.faces().len(), curves.len() + 1);
        checksum += curves.len() + partitioned.counts().faces;
        black_box(partitioned);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/partial_noniso_nurbs_tensor_intersection_and_validated_partition: {TENSOR_GRAPH_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_GRAPH_SPLIT_ITERATIONS as u32,
    );

    let crossing_patch_selection = builder::rational_bezier_patch(
        vec![
            vec![point(0, 0, 0), point(2, 0, 0)],
            vec![point(0, 2, 0), point(2, 2, 0)],
        ],
        vec![vec![Real::one(), Real::one()]; 2],
    )
    .expect("benchmark crossing tensor patch");
    let crossing_face = crossing_patch_selection
        .faces()
        .next()
        .expect("one selected entity");
    let crossing_surface = crossing_face.surface();
    let x_plane = Surface::plane(point(1, 0, 0), Vector3::y(), Vector3::z())
        .expect("benchmark x selection plane");
    let y_plane = Surface::plane(point(0, 1, 0), Vector3::x(), Vector3::z())
        .expect("benchmark y selection plane");
    let SurfaceSurfaceIntersection::Curve(x_trace) = crossing_surface
        .intersect_surface(&x_plane)
        .expect("benchmark x tensor trace")
    else {
        panic!("x selection must retain one tensor trace");
    };
    let SurfaceSurfaceIntersection::Curve(y_trace) = crossing_surface
        .intersect_surface(&y_plane)
        .expect("benchmark y tensor trace")
    else {
        panic!("y selection must retain one tensor trace");
    };
    let crossing_traces = [*x_trace, *y_trace];
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_GRAPH_SPLIT_ITERATIONS {
        let partitioned_change = crossing_face
            .split_by_surface_curves(
                black_box(&crossing_traces),
                SurfaceIntersectionOperand::First,
            )
            .expect("benchmark exact crossing tensor partition");
        let partitioned = partitioned_change.model();
        let partition = partitioned_change.details();
        assert_eq!(partition.faces().len(), 4);
        checksum += partitioned.counts().faces;
        black_box(partitioned);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/crossing_tensor_pcurve_arrangement_and_validated_partition: {TENSOR_GRAPH_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_GRAPH_SPLIT_ITERATIONS as u32,
    );

    /// Repeat the trimmed section transfer and each inverse-chart partition,
    /// including cuts between the outer wire and holes.
    const TENSOR_SPLIT_ITERATIONS: usize = 100;
    let tensor_patch_selection = builder::rational_bezier_patch(
        vec![
            vec![point(0, 0, 0), point(1, 2, 0), point(2, 0, 0)],
            vec![point(0, 0, 2), point(1, 2, 2), point(2, 0, 2)],
        ],
        vec![
            vec![Real::one(), Real::from(2), Real::one()],
            vec![Real::one(), Real::from(2), Real::one()],
        ],
    )
    .expect("benchmark tensor patch");
    let tensor_face = tensor_patch_selection
        .faces()
        .next()
        .expect("one selected entity");
    let tensor_cutter_selection =
        builder::cuboid(point(-1, -1, 1), point(3, 3, 2)).expect("benchmark tensor cutter");
    let tensor_cutter_solid = tensor_cutter_selection
        .bodies()
        .next()
        .expect("one selected entity");
    let tensor_plane_face = tensor_cutter_solid
        .outer()
        .faces()
        .next()
        .expect("benchmark cutter face");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_SPLIT_ITERATIONS {
        let pair = boolean::intersect_faces(black_box(tensor_face), black_box(tensor_plane_face))
            .expect("benchmark tensor face intersection")
            .expect("benchmark tensor faces meet");
        let boolean::FacePairTrim::SurfaceCurveFragments(fragments) = pair.details().trim() else {
            panic!("benchmark tensor face trim must retain one native fragment");
        };
        assert_eq!(fragments.len(), 1);
        let split_change = tensor_face
            .split_by_surface_curve(&fragments[0], SurfaceIntersectionOperand::First)
            .expect("benchmark tensor face transfer");
        let split = split_change.model();
        assert_eq!(split.counts().faces, 2);
        checksum += split.counts().faces;
        black_box(split);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/tensor_face_intersection_and_validated_split: {TENSOR_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_SPLIT_ITERATIONS as u32,
    );

    let affine_tensor_selection = builder::rational_bezier_patch(
        vec![
            vec![point(0, 0, 1), point(1, 0, 1)],
            vec![point(0, 1, 1), point(1, 1, 1)],
        ],
        vec![vec![Real::one(), Real::one()]; 2],
    )
    .expect("benchmark affine tensor patch");
    let affine_tensor_face = affine_tensor_selection
        .faces()
        .next()
        .expect("one selected entity");
    let affine_tensor_surface = affine_tensor_face.surface();
    let half = (Real::one() / Real::from(2)).expect("two is nonzero");
    let boundary_support = Surface::plane(
        Point3::new(half.clone(), Real::zero(), Real::one()),
        Vector3::y(),
        Vector3::z(),
    )
    .expect("benchmark boundary support plane");
    let SurfaceSurfaceIntersection::Curve(boundary_trace) = affine_tensor_surface
        .intersect_surface(&boundary_support)
        .expect("benchmark inverse tensor pcurve")
    else {
        panic!("affine tensor boundary support must retain one exact trace");
    };
    let boundary_trace = [*boundary_trace];
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_SPLIT_ITERATIONS {
        let partitioned_change = affine_tensor_face
            .split_by_surface_curves(
                black_box(&boundary_trace),
                SurfaceIntersectionOperand::First,
            )
            .expect("benchmark affine tensor boundary partition");
        let partitioned = partitioned_change.model();
        let partition = partitioned_change.details();
        assert_eq!(partition.faces().len(), 2);
        checksum += partitioned.counts().faces;
        black_box(partitioned);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/affine_tensor_inverse_pcurve_boundary_partition: {TENSOR_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_SPLIT_ITERATIONS as u32,
    );

    let quarter = (Real::one() / Real::from(4)).expect("four is nonzero");
    let three_quarters = (Real::from(3) / Real::from(4)).expect("four is nonzero");
    let curve_start = CurvePoint2::new(Real::zero(), quarter.clone());
    let curve_end = CurvePoint2::new(Real::one(), three_quarters.clone());
    let curved_region = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            curve_start.clone(),
            CurvePoint2::new(half.clone(), Real::zero()),
            curve_end.clone(),
        ))
        .unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(curve_end, CurvePoint2::new(Real::one(), Real::from(2)))
                .expect("benchmark curved region right edge"),
        )
        .unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(
                CurvePoint2::new(Real::one(), Real::from(2)),
                CurvePoint2::new(Real::zero(), Real::from(2)),
            )
            .expect("benchmark curved region upper edge"),
        )
        .unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(CurvePoint2::new(Real::zero(), Real::from(2)), curve_start)
                .expect("benchmark curved region left edge"),
        )
        .unwrap(),
    ])
    .expect("benchmark curved region");
    let curved_plane_selection = builder::planar_face(
        &curved_region,
        &[],
        point(0, 0, 1),
        Vector3::x(),
        Vector3::y(),
    )
    .expect("benchmark curved plane region");
    let curved_plane_face = curved_plane_selection
        .faces()
        .next()
        .expect("one selected entity");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_SPLIT_ITERATIONS {
        let partitioned_change = boolean::partition_contained_face_by_plane_region(
            black_box(affine_tensor_face),
            black_box(curved_plane_face),
        )
        .expect("benchmark exact curved contained-region partition")
        .expect("benchmark curved boundary is represented");
        let partitioned = partitioned_change.model();
        let partition = partitioned_change.details();
        assert_eq!(partition.faces().len(), 2);
        checksum += partitioned.counts().faces;
        black_box(partitioned);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/curved_affine_tensor_inverse_pcurve_partition: {TENSOR_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_SPLIT_ITERATIONS as u32,
    );

    let projective_tensor_selection = builder::rational_bezier_patch(
        vec![
            vec![point(0, 0, 1), point(1, 0, 1)],
            vec![point(0, 1, 1), point(1, 1, 1)],
        ],
        vec![
            vec![Real::one(), Real::from(2)],
            vec![Real::from(3), Real::from(6)],
        ],
    )
    .expect("benchmark projectively reparameterized affine tensor");
    let projective_tensor_face = projective_tensor_selection
        .faces()
        .next()
        .expect("one selected entity");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_SPLIT_ITERATIONS {
        let partitioned_change = boolean::partition_contained_face_by_plane_region(
            black_box(projective_tensor_face),
            black_box(curved_plane_face),
        )
        .expect("benchmark exact Möbius contained-region partition")
        .expect("benchmark Möbius inverse boundary is represented");
        let partitioned = partitioned_change.model();
        let partition = partitioned_change.details();
        assert_eq!(partition.faces().len(), 2);
        checksum += partitioned.counts().faces;
        black_box(partitioned);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/mobius_affine_tensor_inverse_pcurve_partition: {TENSOR_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_SPLIT_ITERATIONS as u32,
    );

    let native_projective_tensor_selection = builder::nurbs_patch(
        1,
        1,
        vec![
            vec![point(0, 0, 1), point(1, 0, 1)],
            vec![point(0, 1, 1), point(1, 1, 1)],
        ],
        vec![
            vec![Real::one(), Real::from(2)],
            vec![Real::from(3), Real::from(6)],
        ],
        vec![Real::from(2), Real::from(2), Real::from(5), Real::from(5)],
        vec![Real::from(-3), Real::from(-3), Real::from(7), Real::from(7)],
    )
    .expect("benchmark native-domain projective NURBS tensor");
    let native_projective_tensor_face = native_projective_tensor_selection
        .faces()
        .next()
        .expect("one selected entity");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_SPLIT_ITERATIONS {
        let partitioned_change = boolean::partition_contained_face_by_plane_region(
            black_box(native_projective_tensor_face),
            black_box(curved_plane_face),
        )
        .expect("benchmark exact native-domain Möbius contained-region partition")
        .expect("benchmark native-domain Möbius inverse boundary is represented");
        let partitioned = partitioned_change.model();
        let partition = partitioned_change.details();
        assert_eq!(partition.faces().len(), 2);
        checksum += partitioned.counts().faces;
        black_box(partitioned);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/native_nurbs_mobius_inverse_pcurve_partition: {TENSOR_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_SPLIT_ITERATIONS as u32,
    );

    let circle_center = CurvePoint2::new(half.clone(), half.clone());
    let circle_right = CurvePoint2::new(&half + &quarter, half.clone());
    let circle_left = CurvePoint2::new(&half - &quarter, half.clone());
    let upper = CircularArc2::try_from_center(
        circle_right.clone(),
        circle_left.clone(),
        circle_center.clone(),
        false,
    )
    .expect("benchmark upper semicircle");
    let lower = CircularArc2::try_from_center(circle_left, circle_right, circle_center, false)
        .expect("benchmark lower semicircle");
    assert!(
        upper
            .contains_point(&CurvePoint2::new(half.clone(), three_quarters.clone()))
            .expect("upper incidence")
    );
    assert!(
        lower
            .contains_point(&CurvePoint2::new(half.clone(), quarter.clone()))
            .expect("lower incidence")
    );
    let circular_region = CurvePath2::try_new(vec![
        Curve2::try_from(upper).unwrap(),
        Curve2::try_from(lower).unwrap(),
    ])
    .expect("benchmark circular region");
    let circular_plane_selection = builder::planar_face(
        &circular_region,
        &[],
        point(0, 0, 1),
        Vector3::x(),
        Vector3::y(),
    )
    .expect("benchmark circular plane region");
    let circular_plane_face = circular_plane_selection
        .faces()
        .next()
        .expect("one selected entity");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_SPLIT_ITERATIONS {
        let partitioned_change = boolean::partition_contained_face_by_plane_region(
            black_box(affine_tensor_face),
            black_box(circular_plane_face),
        )
        .expect("benchmark exact circular contained-region partition")
        .expect("benchmark circular boundary is represented");
        let partitioned = partitioned_change.model();
        let partition = partitioned_change.details();
        assert_eq!(partition.faces().len(), 2);
        checksum += partitioned.counts().faces;
        black_box(partitioned);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/circular_affine_tensor_inverse_pcurve_partition: {TENSOR_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_SPLIT_ITERATIONS as u32,
    );

    let mixed_start = CurvePoint2::new(quarter.clone(), half.clone());
    let mixed_end = CurvePoint2::new(three_quarters.clone(), half.clone());
    let mixed_region = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            mixed_start.clone(),
            CurvePoint2::new(half.clone(), three_quarters.clone()),
            mixed_end.clone(),
        ))
        .unwrap(),
        Curve2::try_nurbs(
            3,
            vec![
                mixed_end,
                CurvePoint2::new(
                    (Real::from(2) / Real::from(3)).expect("three is nonzero"),
                    quarter.clone(),
                ),
                CurvePoint2::new(
                    (Real::one() / Real::from(3)).expect("three is nonzero"),
                    quarter.clone(),
                ),
                mixed_start,
            ],
            vec![Real::one(), Real::from(2), Real::from(2), Real::one()],
            vec![
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::one(),
                Real::one(),
                Real::one(),
                Real::one(),
            ],
        )
        .expect("benchmark exact NURBS half-loop"),
    ])
    .expect("benchmark mixed spline region");
    let mixed_plane_selection = builder::planar_face(
        &mixed_region,
        &[],
        point(0, 0, 1),
        Vector3::x(),
        Vector3::y(),
    )
    .expect("benchmark mixed spline plane region");
    let mixed_plane_face = mixed_plane_selection
        .faces()
        .next()
        .expect("one selected entity");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_SPLIT_ITERATIONS {
        let partitioned_change = boolean::partition_contained_face_by_plane_region(
            black_box(affine_tensor_face),
            black_box(mixed_plane_face),
        )
        .expect("benchmark exact mixed spline contained-region partition")
        .expect("benchmark mixed spline boundary is represented");
        let partitioned = partitioned_change.model();
        let partition = partitioned_change.details();
        assert_eq!(partition.faces().len(), 2);
        checksum += partitioned.counts().faces;
        black_box(partitioned);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/mixed_spline_affine_tensor_inverse_pcurve_partition: {TENSOR_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_SPLIT_ITERATIONS as u32,
    );

    let outer = [
        hyperbrep::Point2::new(Real::zero(), Real::zero()),
        hyperbrep::Point2::new(Real::one(), Real::zero()),
        hyperbrep::Point2::new(Real::one(), Real::one()),
        hyperbrep::Point2::new(Real::zero(), Real::one()),
    ];
    let hole = vec![
        hyperbrep::Point2::new(quarter.clone(), quarter.clone()),
        hyperbrep::Point2::new(three_quarters.clone(), quarter.clone()),
        hyperbrep::Point2::new(three_quarters.clone(), three_quarters.clone()),
        hyperbrep::Point2::new(quarter.clone(), three_quarters.clone()),
    ];
    let holed_source_selection =
        builder::extrude_region(&outer, &[hole], Real::zero(), Real::one())
            .expect("benchmark holed extrusion");
    let holed_source = holed_source_selection.model();
    let holed_solid = holed_source_selection
        .bodies()
        .next()
        .expect("one selected entity");
    let holed_face = holed_solid
        .outer()
        .faces()
        .nth(1)
        .expect("fixture face exists");
    let holed_surface_id = holed_face.surface();
    let holed_tensor_surface = Surface::rational_bezier(
        vec![
            vec![point(0, 0, 1), point(1, 0, 1)],
            vec![point(0, 1, 1), point(1, 1, 1)],
        ],
        vec![vec![Real::one(), Real::one()]; 2],
    )
    .expect("benchmark holed tensor surface");
    let mut edit = holed_source.edit();
    edit.replace_surface(holed_surface_id, holed_tensor_surface.clone())
        .expect("benchmark holed tensor replacement");
    let holed_tensor = edit.commit().expect("benchmark certified holed tensor");
    let holed_face = only_solid(&holed_tensor)
        .outer()
        .faces()
        .nth(1)
        .expect("edited tensor cap");
    assert_eq!(
        holed_face.surface().kind(),
        hyperbrep::SurfaceKind::RationalBezier
    );
    let SurfaceSurfaceIntersection::Curve(holed_trace) = holed_tensor_surface
        .intersect_surface(&boundary_support)
        .expect("benchmark holed inverse tensor pcurve")
    else {
        panic!("holed affine tensor boundary support must retain one exact trace");
    };
    let holed_traces = [
        holed_trace
            .subcurve(&Real::zero(), &quarter)
            .expect("benchmark lower bridge"),
        holed_trace
            .subcurve(&three_quarters, &Real::one())
            .expect("benchmark upper bridge"),
    ];
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_SPLIT_ITERATIONS {
        let partitioned_change = holed_face
            .split_by_surface_curves(black_box(&holed_traces), SurfaceIntersectionOperand::First)
            .expect("benchmark paired tensor bridges");
        let partitioned = partitioned_change.model();
        let partition = partitioned_change.details();
        assert_eq!(partition.faces().len(), 2);
        assert_measure(
            &only_solid(partitioned)
                .volume()
                .expect("benchmark holed tensor volume"),
            &(Real::from(3) / Real::from(4)).expect("four is nonzero"),
        );
        checksum += partitioned.counts().faces;
        black_box(partitioned);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/holed_affine_tensor_paired_bridge_partition: {TENSOR_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_SPLIT_ITERATIONS as u32,
    );

    let eighth = (Real::one() / Real::from(8)).expect("eight is nonzero");
    let three_eighths = (Real::from(3) / Real::from(8)).expect("eight is nonzero");
    let five_eighths = (Real::from(5) / Real::from(8)).expect("eight is nonzero");
    let seven_eighths = (Real::from(7) / Real::from(8)).expect("eight is nonzero");
    let threaded_holes = [
        vec![
            hyperbrep::Point2::new(quarter.clone(), eighth.clone()),
            hyperbrep::Point2::new(three_quarters.clone(), eighth.clone()),
            hyperbrep::Point2::new(three_quarters.clone(), three_eighths.clone()),
            hyperbrep::Point2::new(quarter.clone(), three_eighths.clone()),
        ],
        vec![
            hyperbrep::Point2::new(quarter.clone(), five_eighths.clone()),
            hyperbrep::Point2::new(three_quarters.clone(), five_eighths.clone()),
            hyperbrep::Point2::new(three_quarters.clone(), seven_eighths.clone()),
            hyperbrep::Point2::new(quarter.clone(), seven_eighths.clone()),
        ],
    ];
    let threaded_source_selection =
        builder::extrude_region(&outer, &threaded_holes, Real::zero(), Real::one())
            .expect("benchmark two-hole extrusion");
    let threaded_source = threaded_source_selection.model();
    let threaded_solid = threaded_source_selection
        .bodies()
        .next()
        .expect("one selected entity");
    let threaded_face = threaded_solid
        .outer()
        .faces()
        .nth(1)
        .expect("fixture face exists");
    let threaded_surface_id = threaded_face.surface();
    let threaded_tensor_surface = Surface::rational_bezier(
        vec![
            vec![point(0, 0, 1), point(1, 0, 1)],
            vec![point(0, 1, 1), point(1, 1, 1)],
        ],
        vec![vec![Real::one(), Real::one()]; 2],
    )
    .expect("benchmark two-hole tensor surface");
    let mut edit = threaded_source.edit();
    edit.replace_surface(threaded_surface_id, threaded_tensor_surface.clone())
        .expect("benchmark two-hole tensor replacement");
    let threaded_tensor = edit.commit().expect("benchmark certified two-hole tensor");
    let threaded_face = only_solid(&threaded_tensor)
        .outer()
        .faces()
        .nth(1)
        .expect("edited tensor cap");
    assert_eq!(
        threaded_face.surface().kind(),
        hyperbrep::SurfaceKind::RationalBezier
    );
    let SurfaceSurfaceIntersection::Curve(threaded_trace) = threaded_tensor_surface
        .intersect_surface(&boundary_support)
        .expect("benchmark threaded inverse tensor pcurve")
    else {
        panic!("threaded affine tensor support must retain one exact trace");
    };
    let threaded_traces = [
        threaded_trace
            .subcurve(&Real::zero(), &eighth)
            .expect("benchmark first bridge"),
        threaded_trace
            .subcurve(&three_eighths, &five_eighths)
            .expect("benchmark middle bridge"),
        threaded_trace
            .subcurve(&seven_eighths, &Real::one())
            .expect("benchmark last bridge"),
    ];
    let threaded_source_wires = threaded_tensor.counts().wires;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..TENSOR_SPLIT_ITERATIONS {
        let partitioned_change = threaded_face
            .split_by_surface_curves(
                black_box(&threaded_traces),
                SurfaceIntersectionOperand::First,
            )
            .expect("benchmark multi-hole bridge cycle");
        let partitioned = partitioned_change.model();
        let partition = partitioned_change.details();
        assert_eq!(partition.faces().len(), 2);
        assert_eq!(partitioned.counts().wires + 1, threaded_source_wires);
        assert_measure(
            &only_solid(partitioned)
                .volume()
                .expect("benchmark threaded tensor volume"),
            &(Real::from(3) / Real::from(4)).expect("four is nonzero"),
        );
        checksum += partitioned.counts().faces;
        black_box(partitioned);
    }
    let elapsed = started.elapsed();
    println!(
        "spline_kernel/multi_hole_affine_tensor_bridge_cycle_partition: {TENSOR_SPLIT_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / TENSOR_SPLIT_ITERATIONS as u32,
    );

    /// Repeat each graph, retained partition, selection and disjoint union workload.
    const BOOLEAN_ITERATIONS: usize = 250;
    let first_box_selection =
        builder::cuboid(point(0, 0, 0), point(2, 2, 2)).expect("first graph cuboid");
    let first_box = first_box_selection.model();
    let second_box_selection =
        builder::cuboid(point(3, 0, 0), point(4, 1, 1)).expect("second graph cuboid");
    let second_box = second_box_selection.model();
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..BOOLEAN_ITERATIONS {
        let graph = boolean::intersection_graph(only_solid(first_box), only_solid(second_box))
            .expect("benchmark disjoint intersection graph");
        assert_eq!(graph.candidate_pairs(), 36);
        assert_eq!(graph.broad_phase_rejections(), 36);
        checksum += graph.broad_phase_rejections();
        black_box(graph);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/disjoint_cuboid_intersection_graph: {BOOLEAN_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / BOOLEAN_ITERATIONS as u32,
    );

    let overlapping_box_selection =
        builder::cuboid(point(1, 1, 0), point(3, 3, 2)).expect("overlapping graph cuboid");
    let overlapping_box = overlapping_box_selection.model();
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..BOOLEAN_ITERATIONS {
        let graph = boolean::intersection_graph(only_solid(first_box), only_solid(overlapping_box))
            .expect("benchmark intersecting planar graph");
        checksum += graph
            .intersections()
            .filter_map(|pair| match pair.trim() {
                boolean::FacePairTrim::CurveFragments(fragments) => Some(fragments.len()),
                boolean::FacePairTrim::SurfaceCurveFragments(fragments) => Some(fragments.len()),
                boolean::FacePairTrim::Components {
                    surface_curve_fragments,
                    ..
                } => Some(surface_curve_fragments.len()),
                boolean::FacePairTrim::NotAvailable
                | boolean::FacePairTrim::CompleteCarrier
                | boolean::FacePairTrim::CoincidentFaces { .. }
                | boolean::FacePairTrim::SurfaceRegion { .. }
                | boolean::FacePairTrim::PointContact(_)
                | boolean::FacePairTrim::NoContact
                | boolean::FacePairTrim::PlanarBoundaryContact { .. }
                | boolean::FacePairTrim::NoCurveInterior
                | boolean::FacePairTrim::Unresolved(_) => None,
            })
            .sum::<usize>();
        black_box(graph);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/overlapping_cuboid_trimmed_intersection_graph: {BOOLEAN_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / BOOLEAN_ITERATIONS as u32,
    );

    let graph = boolean::intersection_graph(only_solid(first_box), only_solid(overlapping_box))
        .expect("benchmark retained intersecting planar graph");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..BOOLEAN_ITERATIONS {
        let result = black_box(&graph)
            .partition_first_planar_faces()
            .expect("benchmark retained-graph planar partitions");
        let partitioned = result.model();
        checksum += result
            .partitions()
            .map(|partition| partition.faces().len())
            .sum::<usize>();
        assert_measure(
            &only_solid(partitioned)
                .volume()
                .expect("partitioned graph volume"),
            &Real::from(8),
        );
        black_box(partitioned);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/retained_graph_planar_face_partition: {BOOLEAN_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / BOOLEAN_ITERATIONS as u32,
    );

    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..BOOLEAN_ITERATIONS {
        let selected = black_box(&graph)
            .select_first_faces(boolean::BooleanOperation::Intersection)
            .expect("benchmark exact planar fragment selection");
        checksum += selected
            .faces()
            .filter(|face| face.action() == boolean::FaceSelectionAction::Keep)
            .count();
        assert_eq!(selected.partitioned().partitions().len(), 4);
        assert_measure(
            &only_solid(selected.partitioned().model())
                .volume()
                .expect("selected model volume"),
            &Real::from(8),
        );
        black_box(selected);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/retained_graph_planar_face_classify_select: {BOOLEAN_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / BOOLEAN_ITERATIONS as u32,
    );

    /// Stitch a union from the same retained graph of two overlapping boxes.
    const PLANAR_STITCH_ITERATIONS: usize = 50;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..PLANAR_STITCH_ITERATIONS {
        let result_bodies = black_box(&graph)
            .stitch_selected_faces(boolean::BooleanOperation::Union)
            .expect("benchmark exact planar selected-face stitching");
        assert!(
            result_bodies.len() == 1,
            "overlapping cuboid union must stitch one solid"
        );
        let model = result_bodies.model();
        checksum += model.counts().faces;
        black_box(only_solid(model).volume().expect("stitched planar volume"));
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/retained_graph_planar_face_stitch_union: {PLANAR_STITCH_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / PLANAR_STITCH_ITERATIONS as u32,
    );

    /// Intersect the box with its translated and rotated copy on every pass.
    const SKEW_PLANAR_ITERATIONS: usize = 25;
    let three_fifths = (Real::from(3) / Real::from(5)).expect("three fifths");
    let four_fifths = (Real::from(4) / Real::from(5)).expect("four fifths");
    let half = (Real::one() / Real::from(2)).expect("one half");
    let skew = hyperbrep::Matrix4::from_affine(
        [
            [Real::one(), Real::zero(), Real::zero()],
            [Real::zero(), three_fifths.clone(), -four_fifths.clone()],
            [Real::zero(), four_fifths, three_fifths],
        ],
        [half.clone(), half.clone(), half],
    );
    let skew_box = first_box.transformed(&skew).expect("benchmark skew cuboid");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SKEW_PLANAR_ITERATIONS {
        let result_bodies = boolean::intersection(
            &hyperbrep::BodySet::from_solid(only_solid(first_box)),
            &hyperbrep::BodySet::from_solid(only_solid(&skew_box)),
        )
        .expect("benchmark skew convex planar intersection");
        assert!(
            result_bodies.len() == 1,
            "skew cuboid intersection must be one solid"
        );
        let model = result_bodies.model();
        checksum += model.counts().faces;
        black_box(only_solid(model).volume().expect("skew convex volume"));
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/skew_cuboid_convex_intersection: {SKEW_PLANAR_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SKEW_PLANAR_ITERATIONS as u32,
    );

    /// Subtract the crossing skew box and measure the single remainder.
    const SKEW_GENERAL_ITERATIONS: usize = 10;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SKEW_GENERAL_ITERATIONS {
        let result_bodies = boolean::difference(
            &hyperbrep::BodySet::from_solid(only_solid(first_box)),
            &hyperbrep::BodySet::from_solid(only_solid(&skew_box)),
        )
        .expect("benchmark skew general planar difference");
        assert!(
            result_bodies.len() == 1,
            "generic skew cuboid difference must be one solid"
        );
        let model = result_bodies.model();
        checksum += model.counts().faces;
        black_box(only_solid(model).volume().expect("skew difference volume"));
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/skew_cuboid_general_difference: {SKEW_GENERAL_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SKEW_GENERAL_ITERATIONS as u32,
    );

    /// Subtract the fully enclosed skew box and measure the solid with a cavity.
    const SKEW_VOID_ITERATIONS: usize = 10;
    let void_inner_selection =
        builder::cuboid(point(0, 0, 0), point(1, 1, 1)).expect("benchmark void cuboid");
    let void_inner = void_inner_selection.model();
    let fraction = |numerator: i32| {
        (Real::from(numerator) / Real::from(25)).expect("nonzero benchmark denominator")
    };
    let void_transform = hyperbrep::Matrix4::from_affine(
        [
            [fraction(9), fraction(-12), fraction(20)],
            [fraction(20), fraction(15), Real::zero()],
            [fraction(-12), fraction(16), fraction(15)],
        ],
        [fraction(16), fraction(5), fraction(13)],
    );
    let void_inner = void_inner
        .transformed(&void_transform)
        .expect("benchmark skew void transform");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SKEW_VOID_ITERATIONS {
        let result_bodies = boolean::difference(
            &hyperbrep::BodySet::from_solid(only_solid(first_box)),
            &hyperbrep::BodySet::from_solid(only_solid(&void_inner)),
        )
        .expect("benchmark contained skew planar void difference");
        assert!(
            result_bodies.len() == 1,
            "contained skew cuboid must produce one void solid"
        );
        let model = result_bodies.model();
        checksum += model.counts().faces;
        black_box(only_solid(model).volume().expect("skew void volume"));
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/skew_cuboid_general_void_difference: {SKEW_VOID_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SKEW_VOID_ITERATIONS as u32,
    );

    let graph_sphere_selection = builder::sphere(Real::from(2)).expect("graph sphere");
    let graph_sphere = graph_sphere_selection.model();
    let conic_box_selection =
        builder::cuboid(point(1, 1, -3), point(3, 3, 3)).expect("conic trim box");
    let conic_box = conic_box_selection.model();
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..BOOLEAN_ITERATIONS {
        let graph = boolean::intersection_graph(only_solid(graph_sphere), only_solid(conic_box))
            .expect("benchmark planar conic trim graph");
        checksum += graph.trimmed_curve_fragments();
        black_box(graph);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/sphere_planar_conic_trim_graph: {BOOLEAN_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / BOOLEAN_ITERATIONS as u32,
    );

    let first_selection = builder::sphere(Real::one()).expect("first Boolean sphere");
    let first = first_selection.model();
    let second_selection = builder::sphere(Real::one()).expect("second Boolean sphere");
    let second = second_selection.model();
    let second = second
        .transformed(&hyperbrep::Matrix4::affine_translation([
            Real::from(5),
            Real::zero(),
            Real::zero(),
        ]))
        .expect("translate second Boolean sphere");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..BOOLEAN_ITERATIONS {
        let result_bodies = boolean::union(
            &hyperbrep::BodySet::from_solid(only_solid(first)),
            &hyperbrep::BodySet::from_solid(only_solid(&second)),
        )
        .expect("benchmark disjoint Boolean");
        assert_eq!(
            result_bodies.len(),
            2,
            "disjoint sphere union must retain two solids"
        );
        let model = result_bodies.model();
        let solids = result_bodies.bodies();
        checksum += solids.len();
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/disjoint_sphere_union_remap_validate: {BOOLEAN_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / BOOLEAN_ITERATIONS as u32,
    );

    /// Construct and measure the lens of two overlapping unit spheres.
    const SPHERE_PAIR_ITERATIONS: usize = 100;
    let overlapping = first
        .transformed(&hyperbrep::Matrix4::affine_translation([
            Real::one(),
            Real::zero(),
            Real::zero(),
        ]))
        .expect("translate overlapping Boolean sphere");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..SPHERE_PAIR_ITERATIONS {
        let result_bodies = boolean::intersection(
            &hyperbrep::BodySet::from_solid(only_solid(first)),
            &hyperbrep::BodySet::from_solid(only_solid(&overlapping)),
        )
        .expect("benchmark partial sphere intersection");
        assert!(
            result_bodies.len() == 1,
            "partial sphere intersection must retain one solid"
        );
        let model = result_bodies.model();
        checksum += model.counts().faces;
        black_box(only_solid(model).volume().expect("sphere lens volume"));
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/partial_sphere_intersection_build_measure: {SPHERE_PAIR_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / SPHERE_PAIR_ITERATIONS as u32,
    );

    /// Cut an interior interval from the reoriented cylinder and sum both volumes.
    const CYLINDER_INTERVAL_ITERATIONS: usize = 100;
    let orient = |offset: i32| {
        hyperbrep::Matrix4::from_affine(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [Real::from(offset), Real::zero(), Real::zero()],
        )
    };
    let interval_selection =
        builder::cylinder(Real::from(2), Real::from(4)).expect("interval cylinder");
    let interval = interval_selection.model();
    let interval = interval
        .transformed(&orient(10))
        .expect("orient interval cylinder");
    let cut_selection =
        builder::cylinder(Real::from(2), Real::one()).expect("interval cut cylinder");
    let cut = cut_selection.model();
    let cut = cut
        .transformed(&orient(11))
        .expect("orient interval cut cylinder");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..CYLINDER_INTERVAL_ITERATIONS {
        let result_bodies = boolean::difference(
            &hyperbrep::BodySet::from_solid(only_solid(&interval)),
            &hyperbrep::BodySet::from_solid(only_solid(&cut)),
        )
        .expect("benchmark oriented cylinder interval difference");
        assert_eq!(
            result_bodies.len(),
            2,
            "interior cylinder interval cut must return two solids"
        );
        let model = result_bodies.model();
        let solids = result_bodies.bodies();
        checksum += solids.len();
        black_box(
            solids
                .map(|solid| solid.volume().expect("interval volume"))
                .fold(Real::zero(), |sum, volume| sum + volume),
        );
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/oriented_cylinder_interval_cut_build_measure: {CYLINDER_INTERVAL_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / CYLINDER_INTERVAL_ITERATIONS as u32,
    );

    /// Cut the frustum along its taper and sum both surviving interval volumes.
    const FRUSTUM_INTERVAL_ITERATIONS: usize = 25;
    let frustum_selection =
        builder::cone_frustum(Real::from(4), Real::one(), Real::from(3)).expect("interval frustum");
    let frustum = frustum_selection.model();
    let frustum_cut_selection = builder::cone_frustum(Real::from(3), Real::from(2), Real::one())
        .expect("interval frustum cut");
    let frustum_cut = frustum_cut_selection.model();
    let frustum_cut = frustum_cut
        .transformed(&hyperbrep::Matrix4::affine_translation([
            Real::zero(),
            Real::zero(),
            Real::one(),
        ]))
        .expect("place interval frustum cut");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..FRUSTUM_INTERVAL_ITERATIONS {
        let result_bodies = boolean::difference(
            &hyperbrep::BodySet::from_solid(only_solid(frustum)),
            &hyperbrep::BodySet::from_solid(only_solid(&frustum_cut)),
        )
        .expect("benchmark cone-frustum interval difference");
        assert_eq!(
            result_bodies.len(),
            2,
            "interior frustum interval cut must return two solids"
        );
        let model = result_bodies.model();
        let solids = result_bodies.bodies();
        checksum += solids.len();
        black_box(
            solids
                .map(|solid| solid.volume().expect("frustum interval volume"))
                .fold(Real::zero(), |sum, volume| sum + volume),
        );
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/cone_frustum_interval_cut_build_measure: {FRUSTUM_INTERVAL_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / FRUSTUM_INTERVAL_ITERATIONS as u32,
    );

    /// Include strict half-volume comparison, JSON size check and validated replay.
    const AXIAL_FRUSTUM_ITERATIONS: usize = 10;
    let diagonal =
        (Real::one() / Real::from(2).sqrt().expect("sqrt two")).expect("inverse sqrt two");
    let axial_frame = hyperbrep::Matrix4::from_affine(
        [
            [diagonal.clone(), -diagonal.clone(), Real::zero()],
            [diagonal.clone(), diagonal, Real::zero()],
            [Real::zero(), Real::zero(), Real::one()],
        ],
        [Real::zero(), Real::zero(), Real::zero()],
    );
    let axial_frustum = frustum
        .transformed(&axial_frame)
        .expect("rotate frustum parameter frame");
    let axial_cutter_selection =
        builder::cuboid(point(0, -5, -1), point(5, 5, 4)).expect("axial frustum cutter");
    let axial_cutter = axial_cutter_selection.model();
    let expected_axial_volume =
        (Real::from(21) * Real::pi() / Real::from(2)).expect("half-frustum volume");
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..AXIAL_FRUSTUM_ITERATIONS {
        let result_bodies = boolean::intersection(
            &hyperbrep::BodySet::from_solid(only_solid(black_box(&axial_frustum))),
            &hyperbrep::BodySet::from_solid(only_solid(black_box(axial_cutter))),
        )
        .expect("benchmark axial half-frustum intersection");
        assert!(
            result_bodies.len() == 1,
            "axial frustum cut must retain one solid"
        );
        let model = result_bodies.model();
        assert_measure(
            &only_solid(model).volume().expect("half-frustum volume"),
            &expected_axial_volume,
        );
        let json = model.to_json().expect("half-frustum JSON");
        assert!(
            json.len() < 100_000,
            "mixed-shell planar pcurves must remain canonical"
        );
        let decoded = RawModel::from_json(&json, &hyperbrep::ArchiveLimits::default())
            .expect("parse half-frustum JSON")
            .validate()
            .expect("revalidate half-frustum JSON");
        checksum += decoded.counts().faces;
        black_box(decoded);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/axial_half_frustum_build_measure_replay: {AXIAL_FRUSTUM_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / AXIAL_FRUSTUM_ITERATIONS as u32,
    );

    /// Subtract the smaller coaxial annulus and verify the remaining volume.
    const REVOLUTION_BOOLEAN_ITERATIONS: usize = 25;
    let first_profile = [
        hyperbrep::Point2::new(Real::one(), Real::zero()),
        hyperbrep::Point2::new(Real::from(5), Real::zero()),
        hyperbrep::Point2::new(Real::from(5), Real::from(4)),
        hyperbrep::Point2::new(Real::one(), Real::from(4)),
    ];
    let second_profile = [
        hyperbrep::Point2::new(Real::from(2), Real::one()),
        hyperbrep::Point2::new(Real::from(3), Real::one()),
        hyperbrep::Point2::new(Real::from(3), Real::from(2)),
        hyperbrep::Point2::new(Real::from(2), Real::from(2)),
    ];
    let first_selection = builder::revolve(&first_profile).expect("benchmark revolution outer");
    let first = first_selection.model();
    let second_selection = builder::revolve(&second_profile).expect("benchmark revolution cavity");
    let second = second_selection.model();
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..REVOLUTION_BOOLEAN_ITERATIONS {
        let result = boolean::difference(
            &hyperbrep::BodySet::from_solid(only_solid(black_box(first))),
            &hyperbrep::BodySet::from_solid(only_solid(black_box(second))),
        )
        .expect("benchmark coaxial revolution difference");
        let result_bodies = result;
        assert!(
            result_bodies.len() == 1,
            "contained revolution cut is connected"
        );
        let model = result_bodies.model();
        assert_measure(
            &only_solid(model).volume().expect("revolution cut volume"),
            &(Real::from(91) * Real::pi()),
        );
        checksum += 1;
        black_box(model);
    }
    let elapsed = started.elapsed();
    println!(
        "boolean_kernel/coaxial_revolution_cavity_build_measure: {REVOLUTION_BOOLEAN_ITERATIONS} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / REVOLUTION_BOOLEAN_ITERATIONS as u32,
    );
}
