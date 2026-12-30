//! Disjoint plane/tensor sources remain disjoint after exact native replay.
#[path = "support/model_replay.rs"]
mod model_replay;

use hyperbrep::*;

/// Represent half a signed integer exactly for the quadratic control net.
fn half(value: i32) -> Real {
    (Real::from(value) / Real::from(2)).unwrap()
}

/// Build a unit-weight graph patch with quadratic Bernstein heights in u, constant across v.
fn graph(heights: [Real; 3]) -> Surface {
    let points = (0..3)
        .map(|j| {
            (0..3)
                .map(|i| Point3::new(half(i), half(j), heights[i as usize].clone()))
                .collect()
        })
        .collect();
    Surface::rational_bezier(points, vec![vec![Real::one(); 3]; 3]).unwrap()
}

/// Require exactly two surfaces and a successful empty intersection in both operand orders.
fn check_model(model: &Model) {
    let surfaces = model.surfaces().map(|s| s.geometry()).collect::<Vec<_>>();
    assert_eq!(surfaces.len(), 2);
    assert!(matches!(
        surfaces[0].intersect_surface(surfaces[1]).unwrap(),
        SurfaceSurfaceIntersection::None
    ));
    assert!(matches!(
        surfaces[1].intersect_surface(surfaces[0]).unwrap(),
        SurfaceSurfaceIntersection::None
    ));
}

/// Check disjointness and deterministic serialization before and after an invertible affine map.
fn check_archive(archive: &str) {
    let model = RawModel::from_json(archive, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    check_model(&model);
    assert_eq!(model.to_json().unwrap(), archive);
    // This nonsingular affine map preserves disjointness, without assuming it
    // commutes with any Euclidean offset operation.
    let transform = Matrix4::from_row_major([
        1.into(),
        1.into(),
        0.into(),
        2.into(),
        0.into(),
        2.into(),
        0.into(),
        (-1).into(),
        1.into(),
        0.into(),
        1.into(),
        3.into(),
        0.into(),
        0.into(),
        0.into(),
        1.into(),
    ]);
    let transformed = model.transformed(&transform).unwrap();
    check_model(&transformed);
    let bytes = transformed.to_json().unwrap();
    let replayed = RawModel::from_json(&bytes, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    check_model(&replayed);
    assert_eq!(replayed.to_json().unwrap(), bytes);
}

/// Prove disjointness in the authored frame and serialize both original operands.
fn disjoint_archive(surface: Surface) -> String {
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    assert!(matches!(
        plane.intersect_surface(&surface).unwrap(),
        SurfaceSurfaceIntersection::None
    ));
    assert!(matches!(
        surface.intersect_surface(&plane).unwrap(),
        SurfaceSurfaceIntersection::None
    ));
    let mut builder = ModelBuilder::new();
    builder.surface(surface).unwrap();
    builder.surface(plane).unwrap();
    let model = builder.finish().unwrap();
    model.to_json().unwrap()
}

/// As in other model receivers, an empty value selects stdin and a
/// nonempty value names an archive file.
const CHILD: &str = "HYPERBREP_EMPTY_AXIS_SECTION_CHILD";
/// Exact libtest filter shared by the stdin and file senders.
const CASE: &str = "empty_axis_sections_replay_in_a_fresh_process_and_intersect_again";

/// Replay each strictly signed graph in its own process and intersect the restored surfaces again.
#[test]
fn empty_axis_sections_replay_in_a_fresh_process_and_intersect_again() {
    let receiving = std::env::var_os(CHILD).is_some();
    // The three Bernstein nets represent u²+1, u−3 and (u−2)² on [0,1].
    // Each new receiver consumes only one archive.
    for heights in [
        [1.into(), 1.into(), 2.into()],
        [(-3).into(), half(-5), (-2).into()],
        [4.into(), 2.into(), 1.into()],
    ] {
        model_replay::in_both(
            CASE,
            CHILD,
            || disjoint_archive(graph(heights)),
            check_archive,
        );
        if receiving {
            return;
        }
    }
}

/// The common process selector must identify a native archive by path
/// and return the same confirmation as a document received on stdin.
#[test]
fn empty_section_archive_path() {
    use std::io::Write;
    let path = std::env::temp_dir().join(format!(
        "hyperbrep-empty-section-{}.json",
        std::process::id()
    ));
    let archive = disjoint_archive(graph([1.into(), 1.into(), 2.into()]));
    let file = std::fs::File::create_new(&path).unwrap();
    let replay = std::panic::catch_unwind(|| {
        let mut output = file;
        output.write_all(archive.as_bytes()).unwrap();
        drop(output);
        model_replay::send(CASE, CHILD, path.to_str().unwrap(), "");
    });
    std::fs::remove_file(path).unwrap();
    if let Err(error) = replay {
        std::panic::resume_unwind(error);
    }
}

/// A translated quadratic spline on two unequal spans. In the first local
/// chart the height above the nearer ruling limit is
/// `gap + (2t−1)²/(1+2t(1−t))`. The second span stays at `gap+1`.
/// Reflect the ruling or exchange knot axes without changing that minimum.
fn translated_patch(transpose: bool, upper: bool, gap: &Real) -> Surface {
    let axis = [-2, -2, 7, 7].map(Real::from).to_vec();
    let knots = [2, 2, 2, 4, 4, 7, 7, 7].map(Real::from).to_vec();
    let (cols, rows) = if transpose { (5, 2) } else { (2, 5) };
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for row in 0..rows {
        let mut positions = Vec::new();
        let mut row_weights = Vec::new();
        for col in 0..cols {
            let (x, i) = if transpose { (row, col) } else { (col, row) };
            let distance = if upper { 1 - x } else { x };
            let height = if i == 1 { half(-1) } else { Real::one() };
            positions.push(Point3::new(
                x.into(),
                i.into(),
                height + gap + Real::from(distance),
            ));
            row_weights.push(if i == 1 { 2.into() } else { Real::one() });
        }
        points.push(positions);
        weights.push(row_weights);
    }
    if transpose {
        Surface::nurbs(2, 1, points, weights, knots, axis)
    } else {
        Surface::nurbs(1, 2, points, weights, axis, knots)
    }
    .unwrap()
}

/// Control heights straddle the cutting plane in both cases. A positive
/// gap leaves an empty section while zero leaves exactly the tangent point.
#[test]
fn translated_clearance_and_contact() {
    let gap = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    for transpose in [false, true] {
        for upper in [false, true] {
            let clear = translated_patch(transpose, upper, &gap);
            let tangent = translated_patch(transpose, upper, &Real::zero());
            let expected = Point3::new(i32::from(upper).into(), 1.into(), 0.into()).into();
            for policy in [
                hypercurve::PredicatePolicy::STRICT,
                hypercurve::PredicatePolicy::APPROXIMATE_512,
            ] {
                hypercurve::evaluate_under(policy, || {
                    for (a, b) in [(&plane, &tangent), (&tangent, &plane)] {
                        let SurfaceSurfaceIntersection::Point(hit) =
                            a.intersect_surface(b).unwrap()
                        else {
                            panic!("one tangent point")
                        };
                        assert!(hit.coincides_with(&expected).unwrap());
                    }
                    for (a, b) in [(&plane, &clear), (&clear, &plane)] {
                        assert!(matches!(
                            a.intersect_surface(b).unwrap(),
                            SurfaceSurfaceIntersection::None
                        ));
                    }
                })
                .certified()
                .unwrap();
            }
        }
    }
}

/// Preserve disjointness when the chart is rebuilt in a new process,
/// transformed and decoded a second time.
#[test]
fn translated_clearance_replay() {
    model_replay::in_both(
        "translated_clearance_replay",
        "HYPERBREP_TRANSLATED_CLEARANCE_CHILD",
        || {
            disjoint_archive(translated_patch(
                true,
                true,
                &(half(1) / Real::from(2)).unwrap(),
            ))
        },
        check_archive,
    );
}
