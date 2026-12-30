//! Verify that validated geometry reaches the public selection in order,
//! or returns the original storage failure without publishing a prefix.
use super::*;
use crate::reservation::with_refused_reservation;
use crate::{BodySet, Matrix4, SheetSet, builder};

mod sweep;

/// Two rows with a collinear middle control in the horizontal direction.
/// The affine patch has area six on either parameter chart.
fn net(x: i32) -> Vec<Vec<Point3>> {
    vec![
        vec![p(x, 0, 0), p(x + 1, 0, 0), p(x + 2, 0, 0)],
        vec![p(x, 3, 0), p(x + 1, 3, 0), p(x + 2, 3, 0)],
    ]
}

/// Apply a common homogeneous scale on one side of a shared edge.
fn weights(w: i32) -> Vec<Vec<Real>> {
    vec![vec![r(w); 3]; 2]
}

/// Clamped quadratic horizontal chart over [2, 5].
fn u() -> Vec<Real> {
    [2, 2, 2, 5, 5, 5].map(r).to_vec()
}

/// Clamped linear vertical chart over [−1, 3].
fn v() -> Vec<Real> {
    [-1, -1, 3, 3].map(r).to_vec()
}

/// Stitch two adjacent rectangles. Their common side has weight
/// one on the first patch and three on the second.
fn sheets(spline: bool) -> Result<SheetSet, ConstructionError> {
    builder::tensor_patch_shell(
        [0, 2]
            .map(|x| {
                let control_points = net(x);
                let weights = weights(x + 1);
                if spline {
                    TensorPatch::Nurbs {
                        u_degree: 2,
                        v_degree: 1,
                        control_points,
                        weights,
                        u_knots: u(),
                        v_knots: v(),
                    }
                } else {
                    TensorPatch::RationalBezier {
                        control_points,
                        weights,
                    }
                }
            })
            .into(),
    )
}

/// Two disjoint 2 × 3 × 2 prisms in increasing x order.
fn batch() -> Result<BodySet, ConstructionError> {
    let regions = [0, 4].map(|x| {
        (
            vec![p2(x, 0), p2(x + 2, 0), p2(x + 2, 3), p2(x, 3)],
            Vec::new(),
        )
    });
    builder::extrude_regions(&regions, r(0), r(2))
}

/// Require the nested numeric cause, then repeat the public call.
#[track_caller]
fn retry<T, R>(skip: usize, run: impl Fn() -> Result<R, ConstructionError>) -> R {
    assert!(matches!(
        with_refused_reservation::<T, _>(skip, &run),
        Err(ConstructionError::Build(BuildError::Geometry(
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        )))
    ));
    run().unwrap()
}

/// Even a single returned ID needs storage. Check both selection
/// families and retain input validation before publication.
#[test]
fn publication_singleton_retry() {
    let ball = retry::<SolidId, _>(0, || builder::sphere(r(3)));
    assert_eq!(
        ball.bodies().next().unwrap().volume().unwrap(),
        r(36) * Real::pi()
    );
    // Shell membership, final wire owners and public selection all store face IDs.
    let run = || builder::rational_bezier_patch(net(0), weights(1));
    let Err(ConstructionError::Validation(report)) = with_refused_reservation::<FaceId, _>(1, run)
    else {
        panic!("wire owners must fail during model validation");
    };
    assert_eq!(
        report.errors(),
        &[BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        ))]
    );
    for skip in [0, 2] {
        let sheet = retry::<FaceId, _>(skip, run);
        assert_eq!(sheet.faces().next().unwrap().area().unwrap(), r(6));
    }
    assert!(matches!(
        builder::rational_bezier_patch(vec![], vec![]),
        Err(ConstructionError::Build(BuildError::Geometry(
            GeometryError::InvalidControlNetShape
        )))
    ));
}

/// All five multi-body entry points return IDs owned by the finished
/// arena. Check the cross section and the annulus of radii one and three.
#[test]
fn publication_batch_retry() {
    let pair = retry::<SolidId, _>(0, batch);
    assert_eq!(pair.len(), 2);
    for (body, x) in pair.bodies().zip([1, 5]) {
        assert_eq!(body.volume().unwrap(), r(12));
        assert_eq!(
            body.classify_point(&p(x, 1, 1)).unwrap(),
            SolidPointLocation::Inside
        );
    }
    let contour = contour_from_profile(&[p2(1, 0), p2(3, 0), p2(3, 3), p2(1, 3)]).unwrap();
    let path = curve_path_from_contour(&contour).unwrap();
    let region = CurveRegion2::try_from_boundary_paths(
        std::slice::from_ref(&path),
        hypercurve::FillRule::EvenOdd,
    )
    .unwrap();
    for body in [
        retry::<SolidId, _>(0, || {
            builder::extrude_contour_regions(&[(contour.clone(), Vec::new())], r(0), r(2))
        }),
        retry::<SolidId, _>(0, || {
            builder::extrude_path_regions(&[(path.clone(), Vec::new())], r(0), r(2))
        }),
        retry::<SolidId, _>(0, || builder::extrude_curve_region(&region, r(0), r(2))),
    ] {
        assert_eq!(body.len(), 1);
        assert_eq!(body.bodies().next().unwrap().volume().unwrap(), r(12));
    }
    let ring = retry::<SolidId, _>(0, || builder::revolve_curve_region(&region));
    assert_eq!(
        ring.bodies().next().unwrap().volume().unwrap(),
        r(24) * Real::pi()
    );
    assert!(
        builder::extrude_regions(&[], r(0), r(1))
            .unwrap()
            .is_empty()
    );
    assert!(matches!(
        builder::extrude_regions(&[], r(1), r(1)),
        Err(ConstructionError::InvalidBounds(Axis::Z))
    ));
}

/// Failure after carrying a complete revision through translation must
/// not widen a body selection or consume the original sheet order.
#[test]
fn publication_transform_retry() {
    let shift = Matrix4::affine_translation([r(10), r(0), r(0)]);
    let pair = batch().unwrap();
    let one = BodySet::from_solid(pair.bodies().nth(1).unwrap());
    let original = pair.model().to_json().unwrap();
    let run = || one.transformed(&shift);
    assert_eq!(
        with_refused_reservation::<SolidId, _>(0, run).unwrap_err(),
        GeometryError::Numeric(hyperreal::Problem::Exhausted)
    );
    let moved = run().unwrap();
    assert_eq!(pair.model().to_json().unwrap(), original);
    assert_eq!(moved.model().solids().len(), 2);
    assert_eq!(moved.len(), 1);
    let selected = moved.bodies().next().unwrap();
    assert_eq!(selected.index(), 1);
    assert_eq!(
        selected.classify_point(&p(15, 1, 1)).unwrap(),
        SolidPointLocation::Inside
    );
    assert_eq!(
        selected.classify_point(&p(11, 1, 1)).unwrap(),
        SolidPointLocation::Outside
    );
    let sheet = sheets(true).unwrap();
    let original = sheet.model().to_json().unwrap();
    let run = || sheet.transformed(&shift);
    assert_eq!(
        with_refused_reservation::<FaceId, _>(0, run).unwrap_err(),
        GeometryError::Numeric(hyperreal::Problem::Exhausted)
    );
    assert_eq!(sheet.model().to_json().unwrap(), original);
    let moved = run().unwrap();
    assert!(moved.faces().map(|face| face.index()).eq([0, 1]));
    for (face, x) in moved.faces().zip([10, 12]) {
        assert_eq!(
            face.surface().geometry().evaluate_real(&p2(2, -1)).unwrap(),
            p(x, 0, 0)
        );
    }
}

/// Refuse both the shell and selection lists. A retry preserves
/// the projective seam and the two authored face slots.
#[test]
fn publication_sheet_retry() {
    for spline in [false, true] {
        for skip in 0..2 {
            let sheet = retry::<FaceId, _>(skip, || sheets(spline));
            assert!(sheet.faces().map(|face| face.index()).eq([0, 1]));
            let model = sheet.model();
            assert_eq!(model.edges().len(), 7);
            let mut shared = model.edges().filter(|edge| edge.uses().len() == 2);
            let edge = shared.next().unwrap();
            assert!(shared.next().is_none());
            assert_ne!(
                edge.uses().next().unwrap().direction(),
                edge.uses().nth(1).unwrap().direction()
            );
            let archive = model.to_json().unwrap();
            let replay = crate::RawModel::from_json(&archive, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(replay.to_json().unwrap(), archive);
        }
    }
}

/// Refuse each boundary's controls, weights and knots in turn. Native
/// chart order also applies on the two sides traversed backwards.
#[test]
fn publication_boundary_retry() {
    let surface = Surface::nurbs(2, 1, net(0), weights(3), u(), v()).unwrap();
    let run = || surface.tensor_boundaries();
    for skip in 0..4 {
        assert_eq!(
            with_refused_reservation::<Point3, _>(skip, run).unwrap_err(),
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        );
    }
    for skip in 0..8 {
        assert_eq!(
            with_refused_reservation::<Real, _>(skip, run).unwrap_err(),
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        );
    }
    let [bottom, top]: [_; 2] = net(0).try_into().unwrap();
    let right = vec![p(2, 0, 0), p(2, 3, 0)];
    let left = vec![p(0, 0, 0), p(0, 3, 0)];
    for (edge, (degree, knots, points)) in run().unwrap().iter().zip([
        (2, u(), bottom),
        (1, v(), right),
        (2, u(), top),
        (1, v(), left),
    ]) {
        let curve = edge.nurbs_geometry().unwrap();
        assert_eq!(curve.degree, degree);
        assert_eq!(curve.knots, knots);
        assert_eq!(curve.control_points, points);
        assert_eq!(curve.weights, vec![r(3); points.len()]);
    }
    for sheet in [
        retry::<RectangularPatch, _>(0, || sheets(true)),
        retry::<(Point3, VertexId), _>(0, || sheets(true)),
        retry::<StitchedTensorEdge, _>(0, || sheets(true)),
    ] {
        assert_eq!(sheet.model().edges().len(), 7);
        assert_eq!(sheet.faces().len(), 2);
    }
}

/// Pin the parent comparison and scalar construction paths and native
/// bytes on warmed construction, transfer, replay and transform calls.
#[cfg(feature = "dispatch-trace")]
#[test]
fn publication_dispatch() {
    use hypercurve::PredicatePolicy;
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy, || {
            let check = |run: &dyn Fn() -> crate::Model, count, certified, zeros, ones| {
                let warm = run();
                dispatch_trace::reset();
                let model = dispatch_trace::with_recording(run);
                let trace = dispatch_trace::take_trace();
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    count
                );
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
                    certified
                );
                assert_eq!(trace.path_count("real", "constructor", "zero"), zeros);
                assert_eq!(trace.path_count("real", "constructor", "one"), ones);
                assert_eq!(model.to_json().unwrap(), warm.to_json().unwrap());
            };
            check(
                &|| {
                    builder::rational_bezier_patch(net(0), weights(1))
                        .unwrap()
                        .into_model()
                },
                319,
                0,
                369,
                137,
            );
            check(
                &|| {
                    builder::nurbs_patch(2, 1, net(0), weights(1), u(), v())
                        .unwrap()
                        .into_model()
                },
                527,
                0,
                2459,
                603,
            );
            check(&|| sheets(false).unwrap().into_model(), 673, 0, 690, 271);
            check(&|| sheets(true).unwrap().into_model(), 1087, 0, 4812, 1195);
            check(&|| batch().unwrap().into_model(), 1413, 0, 3518, 416);
            let shift = Matrix4::affine_translation([r(10), r(0), r(0)]);
            let subset = BodySet::from_solid(batch().unwrap().bodies().nth(1).unwrap());
            let sheet = sheets(true).unwrap();
            check(
                &|| subset.transformed(&shift).unwrap().into_model(),
                65,
                0,
                182,
                103,
            );
            check(
                &|| sheet.transformed(&shift).unwrap().into_model(),
                125,
                0,
                90,
                67,
            );
            check(&|| builder::sphere(r(3)).unwrap().into_model(), 8, 1, 14, 4);
            let cavity = || {
                builder::sphere_with_voids(
                    r(5),
                    &[SphereVoid {
                        center: Point3::origin(),
                        radius: r(1),
                    }],
                )
                .unwrap()
                .into_model()
            };
            check(&cavity, 18, 2, 32, 9);
            let archive = cavity().to_json().unwrap();
            check(
                &|| {
                    crate::RawModel::from_json(&archive, &crate::ArchiveLimits::default())
                        .unwrap()
                        .validate()
                        .unwrap()
                },
                18,
                2,
                14,
                2,
            );
            // All 65 sheet faces share the same four spatial edges.
            check(
                &|| {
                    builder::tensor_patch_shell(
                        (0..65)
                            .map(|_| TensorPatch::RationalBezier {
                                control_points: net(0),
                                weights: weights(1),
                            })
                            .collect(),
                    )
                    .unwrap()
                    .into_model()
                },
                22539,
                0,
                23985,
                8905,
            );
        })
        .certified()
        .unwrap();
    }
}

/// Fail the initial topology array of the stated length, even when
/// admission later allocates another table with the same ID type.
#[track_caller]
fn retry_buffer<T, R>(
    count: usize,
    skip: usize,
    run: impl Fn() -> Result<R, ConstructionError>,
) -> R {
    assert!(matches!(
        crate::reservation::with_refused_layout::<T, _>(Some(count), skip, &run),
        Err(ConstructionError::Build(BuildError::Geometry(
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        )))
    ));
    run().unwrap()
}

/// Compare shell order, closed edge incidence and an independent
/// volume after a failed construction and native replay.
fn check_shell(body: BodySet, faces: usize, voids: usize, volume: Real) {
    let archive = body.model().to_json().unwrap();
    let replay = crate::RawModel::from_json(&archive, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(replay.to_json().unwrap(), archive);
    for model in [body.model(), &replay] {
        assert_eq!(model.solids().len(), 1);
        let solid = model.solids().next().unwrap();
        assert_eq!(solid.voids().len(), voids);
        for (index, shell) in std::iter::once(solid.outer())
            .chain(solid.voids())
            .enumerate()
        {
            assert_eq!(shell.index(), index);
            assert!(
                shell
                    .faces()
                    .map(|face| face.index())
                    .eq(index * faces..(index + 1) * faces)
            );
        }
        assert!(model.edges().all(|edge| edge.uses().len() == 2));
        assert_eq!(
            hyperlimit::compare_reals(&solid.volume().unwrap(), &volume, crate::STRICT_PREDICATES)
                .value(),
            Some(std::cmp::Ordering::Equal)
        );
    }
}

/// Cap order and quarter turns survive a refused shell list.
/// The three volumes follow from the circular cross sections.
#[test]
fn shell_storage_round_solids() {
    let pi = Real::pi();
    check_shell(
        retry_buffer::<FaceId, _>(6, 0, || builder::cylinder(r(2), r(4))),
        6,
        0,
        r(16) * &pi,
    );
    check_shell(
        retry_buffer::<FaceId, _>(6, 0, || builder::cone_frustum(r(5), r(2), r(6))),
        6,
        0,
        r(78) * &pi,
    );
    check_shell(
        retry_buffer::<FaceId, _>(16, 0, || builder::torus(r(5), r(2))),
        16,
        0,
        r(40) * &pi * pi,
    );
}

/// An enclosed cavity has its own shell. Check refusal before and
/// during its construction and at the first shared planar edge.
#[test]
fn shell_storage_cavity() {
    let run = || {
        builder::extrude_with_voids(
            &[p2(1, 1), p2(5, 1), p2(5, 5), p2(1, 5)],
            r(0),
            r(4),
            &[ExtrusionVoid {
                profile: vec![p2(2, 2), p2(4, 2), p2(4, 4), p2(2, 4)],
                z_min: r(1),
                z_max: r(3),
            }],
        )
    };
    #[cfg(feature = "dispatch-trace")]
    check_shell_dispatch(run, 1838, 0, Some(1164), None);
    for body in [
        retry_buffer::<crate::ShellId, _>(1, 0, run),
        retry_buffer::<FaceId, _>(6, 0, run),
        retry_buffer::<FaceId, _>(6, 1, run),
        retry::<((usize, usize), EdgeId), _>(0, run),
        retry_buffer::<EdgeUseId, _>(4, 0, run),
        retry_buffer::<VertexId, _>(8, 0, run),
    ] {
        check_shell(body, 6, 1, r(56));
    }
}

/// Extrusion and sweep keep a through hole in both caps. The
/// two-span loft instead has four walls per interval and no hole.
#[test]
fn shell_storage_caps() {
    let outer = [p2(1, 1), p2(5, 1), p2(5, 5), p2(1, 5)];
    let holes = [vec![p2(2, 2), p2(4, 2), p2(4, 4), p2(2, 4)]];
    let path = |points: &[Point2]| {
        curve_path_from_contour(&contour_from_profile(points).unwrap()).unwrap()
    };
    let extrude = || builder::extrude_path_region(&path(&outer), &[path(&holes[0])], r(0), r(4));
    let sweep = || {
        builder::sweep_curve_region(
            &outer,
            &holes,
            Vector3::x(),
            Vector3::y(),
            Curve3::rational_bezier(
                vec![p(0, 0, 0), p(1, 0, 1), p(0, 0, 4)],
                vec![r(1), r(2), r(3)],
            )
            .unwrap(),
        )
    };
    for run in [&extrude as &dyn Fn() -> _, &sweep] {
        for body in [
            retry_buffer::<FaceId, _>(10, 0, run),
            retry_buffer::<crate::WireId, _>(1, 0, run),
            retry_buffer::<crate::WireId, _>(1, 1, run),
        ] {
            for cap in body.model().faces().take(2) {
                assert_eq!(cap.inner().len(), 1);
            }
            check_shell(body, 10, 0, r(48));
        }
    }
    let sections = [0, 1, 4].map(|z| LoftSection {
        z: r(z),
        profile: outer.to_vec(),
    });
    check_shell(
        retry_buffer::<FaceId, _>(10, 0, || builder::loft(&sections)),
        10,
        0,
        r(64),
    );
}

/// Each positive-radius square turns through four quarters per
/// side. Removing the inner square leaves area twelve at radius
/// three. All three representations must retain the inward shell.
#[test]
fn shell_storage_revolutions() {
    let outer = [p2(1, 1), p2(5, 1), p2(5, 5), p2(1, 5)];
    let holes = [vec![p2(2, 2), p2(4, 2), p2(4, 4), p2(2, 4)]];
    let native = contour_from_profile(&outer).unwrap();
    let hole = contour_from_profile(&holes[0]).unwrap();
    let path = curve_path_from_contour(&native).unwrap();
    let inner = curve_path_from_contour(&hole).unwrap();
    let polygon = || builder::revolve_region(&outer, &holes);
    let contour = || builder::revolve_contour_region(&native, std::slice::from_ref(&hole));
    let curved = || builder::revolve_path_region(&path, std::slice::from_ref(&inner));
    #[cfg(feature = "dispatch-trace")]
    {
        check_shell_dispatch(polygon, 8922, 4760, None, None);
        check_shell_dispatch(contour, 8948, 4760, None, None);
        check_shell_dispatch(curved, 8988, 4760, None, None);
    }
    for run in [&polygon as &dyn Fn() -> _, &contour, &curved] {
        for body in [
            retry_buffer::<crate::ShellId, _>(1, 0, run),
            retry_buffer::<FaceId, _>(16, 1, run),
            retry_buffer::<EdgeId, _>(16, 0, run),
            retry_buffer::<EdgeId, _>(16, 1, run),
        ] {
            check_shell(body, 16, 1, r(72) * Real::pi());
        }
    }
}

/// Retain the exterior and hole as separate wires on an open sheet.
#[test]
fn shell_storage_planar_sheet() {
    let square = |lo, hi| {
        curve_path_from_contour(
            &contour_from_profile(&[p2(lo, lo), p2(hi, lo), p2(hi, hi), p2(lo, hi)]).unwrap(),
        )
        .unwrap()
    };
    let run = || {
        builder::planar_face(
            &square(1, 5),
            &[square(2, 4)],
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
        )
    };
    for sheet in [
        retry_buffer::<FaceId, _>(1, 0, run),
        retry_buffer::<crate::WireId, _>(1, 0, run),
        retry_buffer::<EdgeUseId, _>(4, 1, run),
    ] {
        let face = sheet.faces().next().unwrap();
        assert_eq!(face.inner().len(), 1);
        assert_eq!(face.area().unwrap(), r(12));
        assert_eq!(sheet.model().solids().len(), 0);
    }
}

/// Warm the exact shell and compare full model bytes in both contexts.
/// Check the comparison paths separately, including the scalar work
/// affected by the ordering of projected planar vertices.
#[cfg(feature = "dispatch-trace")]
fn check_shell_dispatch(
    run: impl Fn() -> Result<BodySet, ConstructionError>,
    rational: u64,
    certified: u64,
    dyadic: Option<u64>,
    unit_constructors: Option<u64>,
) {
    use hypercurve::PredicatePolicy;
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy, || {
            let warm = run().unwrap();
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(&run).unwrap();
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                rational
            );
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
                certified
            );
            if let Some(expected) = unit_constructors {
                assert_eq!(trace.path_count("real", "constructor", "one"), expected);
            }
            if let Some(expected) = dyadic {
                assert_eq!(
                    trace.path_count("rational", "comparison", "dyadic-borrowed-digits"),
                    expected
                );
            }
            assert_eq!(
                warm.model().to_json().unwrap(),
                result.model().to_json().unwrap()
            );
        })
        .certified()
        .unwrap();
    }
}

/// Reject overflow in the wall and quarter counts before allocating.
/// The largest representable multiple of four still fits the index space.
#[test]
fn shell_storage_overflow() {
    let range = GeometryError::Numeric(hyperreal::Problem::OutOfRange);
    assert_eq!(shell_faces(usize::MAX - 1), Err(range.clone()));
    assert_eq!(shell_faces(usize::MAX - 2), Err(range.clone()));
    assert_eq!(revolution::quarter_count(usize::MAX / 4 + 1), Err(range));
    assert_eq!(
        revolution::quarter_count(usize::MAX / 4),
        Ok(usize::MAX - 3)
    );
}

/// A clockwise even-odd square must keep its fill rule when made
/// counterclockwise. Check both the reversed segment staging array
/// and the later path conversion. Neither failure mutates the input.
#[test]
fn shell_storage_contour_orientation() {
    let clockwise = contour_from_profile(&[p2(0, 0), p2(0, 2), p2(2, 2), p2(2, 0)]).unwrap();
    let source = Contour2::try_new_with_fill_rule(
        clockwise.segments().to_vec(),
        hypercurve::FillRule::EvenOdd,
    )
    .unwrap();
    let normalized = normalize_contour(&source, true).unwrap();
    assert_eq!(normalized.fill_rule(), source.fill_rule());
    assert_eq!(normalized.signed_area().unwrap(), Some(r(4)));
    let run = || builder::extrude_contour(&source, r(0), r(3));
    for body in [
        retry_buffer::<Segment2, _>(4, 0, run),
        retry_buffer::<Curve2, _>(4, 0, run),
    ] {
        check_shell(body, 6, 0, r(12));
    }
    assert_eq!(source.signed_area().unwrap(), Some(r(-4)));
}

/// The first span translates a rectangle, the next rotates it by a
/// quarter turn. At height fraction t the latter scales area by
/// (1−t)² + t². Each span is three units high, giving 60 + 40.
fn mixed_loft_sections() -> [LoftSection; 3] {
    [0, 1, 2].map(|i| LoftSection {
        z: r(3 * i),
        profile: [(-5, -1), (5, -1), (5, 1), (-5, 1)]
            .map(|(x, y)| if i == 2 { p2(i - y, x) } else { p2(i + x, y) })
            .to_vec(),
    })
}

/// Lose neither the last profile nor the last span on a refused table.
/// A retry must still retain both wall families and the interior seam.
#[test]
fn loft_storage_profiles() {
    let sections = mixed_loft_sections();
    let run = || builder::loft(&sections);
    #[cfg(feature = "dispatch-trace")]
    check_shell_dispatch(run, 1758, 0, Some(8), Some(550));
    for body in [
        retry_buffer::<Vec<Point2>, _>(3, 0, run),
        retry_buffer::<Option<Real>, _>(2, 0, run),
        retry_buffer::<Point2, _>(4, 2, run),
        retry_buffer::<Segment2, _>(4, 2, run),
    ] {
        assert_eq!(
            body.model()
                .solids()
                .next()
                .unwrap()
                .classify_point(&p(1, 0, 3))
                .unwrap(),
            crate::SolidPointLocation::Inside
        );
        check_shell(body, 10, 0, r(100));
    }
}

/// Both rows of every bilinear wall must store their own controls
/// and unit weights. Refuse the final wall before publication.
#[test]
fn loft_storage_walls() {
    let sections = mixed_loft_sections();
    let run = || builder::loft(&sections);
    for body in [
        retry_buffer::<Vec<Point3>, _>(2, 3, run),
        retry_buffer::<Vec<Real>, _>(2, 3, run),
        retry_buffer::<Point3, _>(2, 7, run),
        retry_buffer::<Real, _>(2, 7, run),
    ] {
        check_shell(body, 10, 0, r(100));
    }
}

/// Heights precede profile validation. Every profile is normalized
/// before comparing counts, and the first failed span needs no scale
/// table. A retry after refusal must still report a later bad span.
#[test]
fn loft_storage_error_order() {
    let mut sections = mixed_loft_sections();
    sections[1].profile.pop();
    sections[2].profile.clear();
    sections[2].z = r(3);
    assert_eq!(
        builder::loft(&sections).unwrap_err(),
        ConstructionError::InvalidBounds(Axis::Z)
    );
    sections[2].z = r(6);
    assert_eq!(
        builder::loft(&sections).unwrap_err(),
        ConstructionError::ProfileTooSmall
    );
    sections[2] = mixed_loft_sections()[2].clone();
    assert_eq!(
        builder::loft(&sections).unwrap_err(),
        ConstructionError::IncompatibleLoftSections
    );
    let mut sections = mixed_loft_sections();
    sections[2].profile = sections[1].profile.clone();
    sections[2].profile.rotate_left(2);
    // Both calls would reserve the same one-slot table. Only the
    // valid first span reaches that reservation.
    let exhausted = ConstructionError::Build(BuildError::Geometry(GeometryError::Numeric(
        hyperreal::Problem::Exhausted,
    )));
    let first = crate::reservation::with_refused_layout::<Option<Real>, _>(Some(1), 0, || {
        assert_eq!(
            builder::loft(&sections[1..]).unwrap_err(),
            ConstructionError::IncompatibleLoftSections
        );
        builder::loft(&sections[..2])
    });
    assert_eq!(first.unwrap_err(), exhausted);
    let both = crate::reservation::with_refused_layout::<Option<Real>, _>(Some(2), 0, || {
        builder::loft(&sections)
    });
    assert_eq!(both.unwrap_err(), exhausted);
    assert_eq!(
        builder::loft(&sections).unwrap_err(),
        ConstructionError::IncompatibleLoftSections
    );
}

/// Reuse a clockwise polygon across a failed through-hole extrusion
/// and revolution. The same point order gives opposite hole winding
/// for the two constructions. Neither operation may mutate the input.
#[test]
fn loft_storage_shared_polygons() {
    let outer = [p2(1, 5), p2(5, 5), p2(5, 1), p2(1, 1)];
    let holes = [vec![p2(2, 2), p2(4, 2), p2(4, 4), p2(2, 4)]];
    let original = (outer.clone(), holes.clone());
    let prism = || builder::extrude_region(&outer, &holes, r(0), r(4));
    let revolution = || builder::revolve_region(&outer, &holes);
    check_shell(retry_buffer::<Vec<Point2>, _>(2, 0, prism), 10, 0, r(48));
    check_shell(retry_buffer::<Contour2, _>(1, 0, prism), 10, 0, r(48));
    check_shell(
        retry_buffer::<Vec<Point2>, _>(1, 0, revolution),
        16,
        1,
        r(72) * Real::pi(),
    );
    assert_eq!((outer, holes), original);
}

/// A cap with a through hole needs two closed walks. Denying the
/// incidence map must neither fill the hole nor publish a partial shell.
#[test]
fn prism_storage_caps() {
    let outer = [p2(1, 1), p2(5, 1), p2(5, 5), p2(1, 5)];
    let holes = [vec![p2(2, 2), p2(4, 2), p2(4, 4), p2(2, 4)]];
    let run = || builder::extrude_region(&outer, &holes, r(0), r(4));
    #[cfg(feature = "dispatch-trace")]
    check_shell_dispatch(run, 1339, 0, Some(10), Some(497));
    for body in [
        retry::<(EdgeId, Option<EdgeUseId>), _>(0, run),
        retry::<(VertexId, EdgeUseId), _>(0, run),
        retry::<(VertexId, Vec<EdgeId>), _>(0, run),
        retry::<Vec<usize>, _>(0, run),
        retry::<std::collections::HashSet<EdgeId>, _>(0, run),
    ] {
        assert_eq!(
            body.model()
                .solids()
                .next()
                .unwrap()
                .classify_point(&p(3, 3, 2))
                .unwrap(),
            crate::SolidPointLocation::Outside
        );
        check_shell(body, 10, 0, r(48));
    }
}

/// The cap evidence is reconstructed during native validation. A
/// failed connector table must survive as the original build error.
#[test]
fn prism_storage_replay() {
    let archive = builder::cylinder(r(2), r(4))
        .unwrap()
        .model()
        .to_json()
        .unwrap();
    let replay = || {
        crate::RawModel::from_json(&archive, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
    };
    let error = with_refused_reservation::<(VertexId, Vec<EdgeId>), _>(0, replay).unwrap_err();
    let crate::PersistenceError::Validation(report) = error else {
        panic!("{error:?}")
    };
    assert_eq!(
        report.errors(),
        &[BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        ))]
    );
    let restored = replay().unwrap();
    assert_eq!(restored.to_json().unwrap(), archive);
    let actual = restored.solids().next().unwrap().volume().unwrap();
    assert_eq!(
        hyperlimit::compare_reals(&actual, &(r(16) * Real::pi()), crate::STRICT_PREDICATES).value(),
        Some(std::cmp::Ordering::Equal)
    );
}

/// Deny the final top hole's index and point arrays, then the
/// corresponding hole path during whole-model proof reconstruction.
#[test]
fn prism_storage_holes() {
    let square = |lo, hi| vec![p2(lo, lo), p2(hi, lo), p2(hi, hi), p2(lo, hi)];
    let outer = square(0, 10);
    let holes = [square(1, 3), square(5, 8)];
    let run = || builder::extrude_region(&outer, &holes, r(-1), r(1));
    for body in [
        retry_buffer::<usize, _>(4, 5, run),
        retry_buffer::<CurvePoint2, _>(4, 5, run),
    ] {
        check_shell(body, 14, 0, r(174));
    }
    let failure = with_refused_reservation::<CurvePath2, _>(0, run).unwrap_err();
    let ConstructionError::Validation(report) = failure else {
        panic!("{failure:?}")
    };
    assert_eq!(
        report.errors(),
        &[BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        ))]
    );
    check_shell(run().unwrap(), 14, 0, r(174));
}

/// After a refused pair table, retain two disjoint unit balls as
/// cavities in a radius-five sphere. Their centers stay outside material.
#[test]
fn cavity_storage_spheres() {
    let voids = [-2, 2].map(|x| SphereVoid {
        center: p(x, 0, 0),
        radius: r(1),
    });
    let run = || builder::sphere_with_voids(r(5), &voids);
    #[cfg(feature = "dispatch-trace")]
    check_shell_dispatch(run, 29, 3, None, None);
    let body = retry_buffer::<(crate::ShellId, Point3, Real), _>(2, 0, run);
    for void in voids {
        assert_eq!(
            body.bodies()
                .next()
                .unwrap()
                .classify_point(&void.center)
                .unwrap(),
            SolidPointLocation::Outside
        );
    }
    check_shell(body, 1, 2, r(164) * Real::pi());
}

/// Two inward boxes share a footprint but have a unit gap in z.
/// Refuse the two classifications, the bounds table and each box's
/// extrema list independently. Retry the same staged shells.
#[test]
fn cavity_storage_planar() {
    use crate::reservation::with_refused_layout;
    let outer = [p2(0, 0), p2(10, 0), p2(10, 10), p2(0, 10)];
    let voids = [1, 4].map(|z| ExtrusionVoid {
        profile: vec![p2(2, 2), p2(4, 2), p2(4, 4), p2(2, 4)],
        z_min: r(z),
        z_max: r(z + 2),
    });
    let run = || builder::extrude_with_voids(&outer, r(0), r(10), &voids);
    #[cfg(feature = "dispatch-trace")]
    check_shell_dispatch(run, 3134, 0, Some(500), None);
    let body = retry_buffer::<Option<hyperlattice::Aabb>, _>(2, 0, run);
    let (model, id) = extrude_with_voids(&outer, r(0), r(10), &voids).unwrap();
    let solid = model.solid(id).unwrap();
    let mut staged = ArenaModelBuilder::new();
    model.append_to_builder(&mut staged).unwrap();
    let certify = || staged.certify_void_shell_nesting(solid.outer(), solid.voids());
    for skip in 0..4 {
        assert_eq!(
            with_refused_layout::<VertexId, _>(Some(8), skip, certify),
            Err(BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
        certify().unwrap();
    }
    check_shell(body, 6, 2, r(984));
}

/// Project all eight vertices and twelve edges of a box into the
/// half disk. Four vertical edges collapse in projection. Refusal
/// of either ordered list or the image map must leave the box usable.
#[test]
fn cavity_storage_projection() {
    use crate::reservation::with_refused_layout;
    let (model, id) = extrude_contour(&upper_half_disk(5), r(0), r(10)).unwrap();
    let outer = model.solid(id).unwrap().outer();
    let mut staged = ArenaModelBuilder::new();
    model.append_to_builder(&mut staged).unwrap();
    let inner = add_normalized_extrusion_shell(
        &mut staged,
        &[vec![p2(0, 3), p2(2, 3), p2(2, 4), p2(0, 4)]],
        r(2),
        r(8),
        ShellDirection::Inward,
    )
    .unwrap();
    let certify = || staged.certify_void_shell_nesting(outer, &[inner]);
    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace;
        certify().unwrap();
        dispatch_trace::reset();
        dispatch_trace::with_recording(certify).unwrap();
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            247
        );
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
            116
        );
    }
    for refused in [
        with_refused_layout::<VertexId, _>(Some(8), 0, certify),
        with_refused_reservation::<(VertexId, CurvePoint2), _>(0, certify),
        with_refused_layout::<EdgeId, _>(Some(12), 0, certify),
    ] {
        assert_eq!(
            refused,
            Err(BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
    }
    certify().unwrap();
}

/// Extrusion, plane lifting and revolution each own one spatial net.
/// Deny each row separately and check that the retry preserves the
/// ordered controls, nonuniform weights and original knot interval.
#[test]
fn nurbs_lift_rows() {
    let curve = Curve2::try_nurbs(
        2,
        [(2, 0), (4, 1), (3, 2)]
            .map(|(x, y)| CurvePoint2::new(r(x), r(y)))
            .to_vec(),
        [1, 3, 2].map(r).to_vec(),
        u(),
    )
    .unwrap();
    let plane = Surface::plane(p(0, 0, 5), Vector3::x(), Vector3::y()).unwrap();
    for mode in 0..3 {
        let lift = || match mode {
            0 => spatial_extrusion_curve(&curve, &r(5)),
            1 => lift_planar_pcurve(&curve, &plane),
            _ => spatial_revolution_curve(&curve, &r(0)).map(|(curve, _)| curve),
        };
        for result in [
            retry_buffer::<Point3, _>(3, 0, lift),
            retry_buffer::<Real, _>(3, 0, lift),
            retry_buffer::<Real, _>(6, 0, lift),
        ] {
            let spline = result.nurbs_geometry().unwrap();
            let points = if mode == 2 {
                [p(2, 0, 0), p(4, 0, 1), p(3, 0, 2)]
            } else {
                [p(2, 0, 5), p(4, 1, 5), p(3, 2, 5)]
            };
            assert_eq!(spline.control_points, points);
            assert_eq!(spline.weights, [1, 3, 2].map(r));
            assert_eq!(spline.knots, u());
        }
    }
}

/// A refused affine row or point owner must remain a planar storage
/// error. Each lift retries on the same net and preserves weights and
/// the original knot chart, including when the view is already cached.
#[test]
fn lift_refused_affine_projection() {
    use hypercurve::{
        CurveFamily2, CurveOperation2, ExactCurveError, HomogeneousControl2, NurbsCurve2,
        SplinePeriodicity2, UncertaintyReason,
    };
    use std::alloc::Layout;
    let plane = Surface::plane(p(0, 0, 5), Vector3::x(), Vector3::y()).unwrap();
    for spline in [false, true] {
        for mode in 0..3 {
            let controls = [(2, 0, 1), (12, 3, 3), (6, 4, 2)]
                .map(|(x, y, w)| HomogeneousControl2::new(r(x), r(y), r(w)))
                .to_vec();
            let (curve, family) = if spline {
                (
                    Curve2::try_from(
                        NurbsCurve2::from_homogeneous_controls(
                            2,
                            controls,
                            u(),
                            SplinePeriodicity2::NonPeriodic,
                        )
                        .unwrap(),
                    )
                    .unwrap(),
                    CurveFamily2::Nurbs,
                )
            } else {
                (
                    Curve2::try_from(
                        hypercurve::RationalBezier2::from_homogeneous_controls(controls).unwrap(),
                    )
                    .unwrap(),
                    CurveFamily2::RationalBezier,
                )
            };
            let lift = || match mode {
                0 => spatial_extrusion_curve(&curve, &r(5)),
                1 => lift_planar_pcurve(&curve, &plane),
                _ => spatial_revolution_curve(&curve, &r(0)).map(|(c, _)| c),
            };
            let row = Layout::array::<CurvePoint2>(3).unwrap();
            let owner = Layout::new::<(usize, [Real; 2])>();
            for (layout, skip) in [(row, 0), (owner, 0), (owner, 1), (owner, 2)] {
                let error = crate::test_allocation::refuse(Some(layout), skip, lift).unwrap_err();
                let ConstructionError::Build(BuildError::Geometry(GeometryError::PlanarCurve(
                    ExactCurveError::Blocked(blocker),
                ))) = error
                else {
                    panic!("lost projection failure: {error:?}")
                };
                assert_eq!(blocker.operation(), CurveOperation2::Classification);
                assert_eq!(blocker.family(), Some(family));
                assert_eq!(blocker.reason(), UncertaintyReason::StorageUnavailable);
            }
            for complete in [
                lift().unwrap(),
                retry_buffer::<Point3, _>(3, 0, lift),
                retry_buffer::<Real, _>(3, 0, lift),
            ] {
                let (points, weights) = if spline {
                    let net = complete.nurbs_geometry().unwrap();
                    assert_eq!(net.knots, u());
                    (net.control_points, net.weights)
                } else {
                    let net = complete.rational_bezier_geometry().unwrap();
                    (net.control_points, net.weights)
                };
                let expected = if mode == 2 {
                    [p(2, 0, 0), p(4, 0, 1), p(3, 0, 2)]
                } else {
                    [p(2, 0, 5), p(4, 1, 5), p(3, 2, 5)]
                };
                assert_eq!(points, expected);
                assert_eq!(weights, [1, 3, 2].map(r));
            }
        }
    }
}

/// A periodic quadratic needs a complete row of four native charts before
/// the revolution can use it. Refusal must leave the periodic profile intact.
#[test]
fn periodic_profile_publication_retry() {
    let controls = [(3, 0), (5, 0), (5, 2), (3, 2)]
        .map(|(x, y)| CurvePoint2::new(r(x), r(y)))
        .to_vec();
    let curve =
        Curve2::try_periodic_polynomial_bspline(2, controls, (0..=4).map(r).collect()).unwrap();
    let path = CurvePath2::try_new(vec![curve]).unwrap();
    let run =
        || partition_periodic_curve_path(&path, ConstructionError::UnsupportedRevolutionProfile);
    assert_eq!(
        with_refused_reservation::<Curve2, _>(0, run).unwrap_err(),
        ConstructionError::Build(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    );
    assert!(path.curves()[0].is_periodic());
    let result = run().unwrap();
    assert_eq!(result.curves().len(), 4);
    assert!(result.curves().iter().all(|c| !c.is_periodic()));
    for i in 0..4 {
        assert_eq!(
            result.curves()[i].end(),
            result.curves()[(i + 1) % 4].start()
        );
    }
}
