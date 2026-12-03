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
fn graph_archive(heights: [Real; 3]) -> String {
    let surface = graph(heights);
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

/// Replay each strictly signed graph in its own process and intersect the restored surfaces again.
#[test]
fn empty_axis_sections_replay_in_a_fresh_process_and_intersect_again() {
    /// External callers may still supply a native JSON document inline.
    const CHILD: &str = "HYPERBREP_EMPTY_AXIS_SECTION_CHILD";
    /// Complete libtest name used by the archive receiver.
    const CASE: &str = "empty_axis_sections_replay_in_a_fresh_process_and_intersect_again";
    let input = std::env::var_os(CHILD);
    if let Some(document) = input.as_ref().filter(|document| !document.is_empty()) {
        check_archive(document.to_str().expect("native JSON must be UTF-8"));
        return;
    }
    // The three Bernstein nets represent u²+1, u−3 and (u−2)² on [0,1].
    // Each new receiver consumes just the one archive sent to its stdin.
    for heights in [
        [1.into(), 1.into(), 2.into()],
        [(-3).into(), half(-5), (-2).into()],
        [4.into(), 2.into(), 1.into()],
    ] {
        model_replay::in_both(CASE, CHILD, || graph_archive(heights), check_archive);
        if input.is_some() {
            return;
        }
    }
}
