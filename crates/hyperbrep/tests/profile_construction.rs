//! Profile admission through the public contour, curve path and polygon builders.

use hyperbrep::*;
use hypercurve::{CircularArc2, Contour2, Curve2, CurvePath2, LineSeg2, Point2 as UV, Segment2};

/// One complete radius-r circle, starting at its rightmost point.
fn circle(x: i32, r: i32, clockwise: bool) -> (Contour2, CurvePath2) {
    let seam = UV::from_values(x + r, 0);
    let arc = CircularArc2::try_from_center(seam.clone(), seam, UV::from_values(x, 0), clockwise)
        .unwrap();
    (
        Contour2::try_new(vec![Segment2::Arc(arc.clone())]).unwrap(),
        CurvePath2::try_new(vec![Curve2::try_from(arc).unwrap()]).unwrap(),
    )
}

/// Check the analytic volume and radial samples before and after replay.
/// Return the validated archive model for further operations.
fn check(body: BodySet, expected: Real, samples: &[(i32, SolidPointLocation)]) -> Model {
    let text = body.model().to_json().unwrap();
    let cold = RawModel::from_json(&text, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(cold.to_json().unwrap(), text);
    for model in [body.model(), &cold] {
        let solid = model.solids().next().unwrap();
        assert_eq!(
            hyperlimit::compare_reals(&solid.volume().unwrap(), &expected, STRICT_PREDICATES)
                .value(),
            Some(std::cmp::Ordering::Equal)
        );
        for &(x, location) in samples {
            assert_eq!(
                solid
                    .classify_point(&Point3::new(x.into(), 0.into(), 0.into()))
                    .unwrap(),
                location
            );
        }
    }
    cold
}

/// A full arc forms a disk with no additional closing chord.
#[test]
fn full_circle_contour_extrudes_in_either_direction() {
    use SolidPointLocation::*;
    for clockwise in [false, true] {
        let (contour, _) = circle(0, 2, clockwise);
        check(
            builder::extrude_contour(&contour, (-1).into(), 1.into()).unwrap(),
            Real::from(8) * Real::pi(),
            &[(0, Inside), (2, Boundary), (3, Outside)],
        );
    }
}

/// A complete line-free meridian gives a ring of major radius three.
#[test]
fn full_circle_contour_revolves_in_either_direction() {
    use SolidPointLocation::*;
    for clockwise in [false, true] {
        let (contour, _) = circle(3, 1, clockwise);
        check(
            builder::revolve_contour(&contour).unwrap(),
            Real::from(6) * Real::pi() * Real::pi(),
            &[(0, Outside), (2, Boundary), (3, Inside), (4, Boundary)],
        );
    }
}

/// Keep both concentric full arcs when constructing a genus-one prism.
#[test]
fn full_circle_paths_extrude_an_annulus() {
    use SolidPointLocation::*;
    let (_, a) = circle(0, 3, true);
    let (_, b) = circle(0, 1, false);
    check(
        builder::extrude_path_region(&a, &[b], (-1).into(), 1.into()).unwrap(),
        Real::from(16) * Real::pi(),
        &[(0, Outside), (1, Boundary), (2, Inside), (3, Boundary)],
    );
}

/// The grid misses the material between radii 995 and 1000. Check both
/// cap witnesses by squared radius, including a rotated inner seam, then
/// stitch the contained annulus and verify its bore and volume after replay.
/// Reuse it as a cutter and require reversed ownership of every wall and cap.
#[test]
fn thin_annulus_supplies_interior_face_witnesses() {
    use SolidPointLocation::*;
    use boolean::{BooleanOperation, FaceSelectionAction};
    let (_, outer) = circle(0, 1000, false);
    let container = builder::cuboid(
        Point3::new((-1001).into(), (-1001).into(), (-2).into()),
        Point3::new(1001.into(), 1001.into(), 2.into()),
    )
    .unwrap();
    for seam in [UV::from_values(995, 0), UV::from_values(597, 796)] {
        let inner = CurvePath2::try_new(vec![
            Curve2::try_from(
                CircularArc2::try_from_center(seam.clone(), seam, UV::from_values(0, 0), true)
                    .unwrap(),
            )
            .unwrap(),
        ])
        .unwrap();
        let ring = builder::extrude_path_region(&outer, &[inner], (-1).into(), 1.into()).unwrap();
        let graph = boolean::intersection_graph(
            ring.bodies().next().unwrap(),
            container.bodies().next().unwrap(),
        )
        .unwrap();
        let selection = graph
            .select_first_faces(BooleanOperation::Intersection)
            .unwrap();
        let mut caps = 0;
        for classified in selection.faces() {
            assert_eq!(classified.location(), Inside);
            assert_eq!(classified.action(), FaceSelectionAction::Keep);
            if classified.face().inner().len() == 1 {
                caps += 1;
                let p = classified.witness();
                let r2 = &p.x * &p.x + &p.y * &p.y;
                for (bound, order) in [
                    (995 * 995, std::cmp::Ordering::Greater),
                    (1000 * 1000, std::cmp::Ordering::Less),
                ] {
                    assert_eq!(
                        hyperlimit::compare_reals(&r2, &Real::from(bound), STRICT_PREDICATES)
                            .value(),
                        Some(order)
                    );
                }
            }
        }
        assert_eq!(caps, 2);
        let stitched = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap();
        assert_eq!(stitched.len(), 1);
        let cold = check(
            stitched,
            Real::from(19_950) * Real::pi(),
            &[
                (0, Outside),
                (995, Boundary),
                (997, Inside),
                (1000, Boundary),
                (1001, Outside),
            ],
        );
        let reverse = boolean::intersection_graph(
            container.bodies().next().unwrap(),
            cold.solids().next().unwrap(),
        )
        .unwrap()
        .select_second_faces(BooleanOperation::Difference)
        .unwrap();
        assert_eq!(reverse.faces().len(), cold.faces().len());
        assert!(
            reverse
                .faces()
                .all(|f| f.action() == FaceSelectionAction::KeepReversed)
        );
    }
}

/// Require the same exact ring when the complete meridian enters as a path.
#[test]
fn full_circle_path_revolves() {
    use SolidPointLocation::*;
    let (_, a) = circle(3, 1, false);
    check(
        builder::revolve_path(&a).unwrap(),
        Real::from(6) * Real::pi() * Real::pi(),
        &[(0, Outside), (2, Boundary), (3, Inside), (4, Boundary)],
    );
}

/// Batch builders preserve separate, ordered solids even where their interiors overlap.
#[test]
fn overlapping_extrusions_preserve_input_order() {
    let mut polygons = Vec::new();
    let mut contours = Vec::new();
    let mut paths = Vec::new();
    for (a, b) in [(2, 5), (0, 4)] {
        let vertices = [(a, 0), (b, 0), (b, 2), (a, 2)];
        let points = vertices.map(|(x, y)| UV::from_values(x, y));
        let lines = (0..4)
            .map(|i| LineSeg2::try_new(points[i].clone(), points[(i + 1) % 4].clone()).unwrap())
            .collect::<Vec<_>>();
        polygons.push((
            vertices
                .map(|(x, y)| Point2::new(x.into(), y.into()))
                .to_vec(),
            Vec::new(),
        ));
        contours.push((
            Contour2::try_new(lines.iter().cloned().map(Segment2::Line).collect()).unwrap(),
            Vec::new(),
        ));
        paths.push((
            CurvePath2::try_new(
                lines
                    .into_iter()
                    .map(|span| Curve2::try_from(span).unwrap())
                    .collect(),
            )
            .unwrap(),
            Vec::new(),
        ));
    }
    for set in [
        builder::extrude_regions(&polygons, 0.into(), 2.into()).unwrap(),
        builder::extrude_contour_regions(&contours, 0.into(), 2.into()).unwrap(),
        builder::extrude_path_regions(&paths, 0.into(), 2.into()).unwrap(),
    ] {
        assert_eq!(set.len(), 2);
        for (body, volume) in set.bodies().zip([12, 16]) {
            assert_eq!(body.volume().unwrap(), Real::from(volume));
            assert_eq!(
                body.classify_point(&Point3::new(3.into(), 1.into(), 1.into()))
                    .unwrap(),
                SolidPointLocation::Inside
            );
        }
    }
}

/// Replay the tube around a circular cavity and the two complete
/// circular rims of an annular extrusion, each with reversed input.
#[test]
fn full_circle_contours_keep_cavities_and_through_holes() {
    use SolidPointLocation::*;
    let (outer, _) = circle(4, 2, true);
    let (inner, _) = circle(4, 1, false);
    let ring = builder::revolve_contour_region(&outer, std::slice::from_ref(&inner)).unwrap();
    let tube =
        builder::extrude_contour_regions(&[(outer, vec![inner])], (-1).into(), 1.into()).unwrap();
    for set in [&ring, &tube] {
        let point = Point3::new((Real::from(5) / Real::from(2)).unwrap(), 0.into(), 0.into());
        assert_eq!(
            set.bodies().next().unwrap().classify_point(&point).unwrap(),
            Inside
        );
    }
    check(
        ring,
        Real::from(24) * Real::pi() * Real::pi(),
        &[
            (0, Outside),
            (2, Boundary),
            (3, Boundary),
            (4, Outside),
            (6, Boundary),
        ],
    );
    check(
        tube,
        Real::from(6) * Real::pi(),
        &[
            (0, Outside),
            (2, Boundary),
            (3, Boundary),
            (4, Outside),
            (6, Boundary),
        ],
    );
}

/// A lone arc is valid only if it closes. A circular meridian
/// through the axis is singular even with a positive seam radius.
#[test]
fn circular_profiles_require_closure_and_axis_clearance() {
    use hypercurve::{CurveString2, FillRule};
    for x in [0, 1] {
        let (outer, path) = circle(x, 1, false);
        assert_eq!(
            builder::revolve_contour(&outer).unwrap_err(),
            ConstructionError::ProfileCrossesRevolutionAxis
        );
        assert_eq!(
            builder::revolve_path(&path).unwrap_err(),
            ConstructionError::ProfileCrossesRevolutionAxis
        );
    }
    let arc = CircularArc2::try_from_center(
        UV::from_values(4, 0),
        UV::from_values(3, 1),
        UV::from_values(3, 0),
        false,
    )
    .unwrap();
    let open = Contour2::new_unchecked(
        CurveString2::try_new(vec![Segment2::Arc(arc)]).unwrap(),
        FillRule::NonZero,
    );
    for failure in [
        builder::revolve_contour(&open),
        builder::extrude_contour(&open, 0.into(), 1.into()),
    ] {
        assert!(
            matches!(
                failure,
                Err(ConstructionError::Build(BuildError::Geometry(
                    GeometryError::PlanarCurve(hypercurve::ExactCurveError::Invalid {
                        cause: hypercurve::CurveError::DisconnectedCurveString,
                        ..
                    })
                )))
            ),
            "{:?}",
            failure.err()
        );
    }
}

/// Subdivide a closed meridian and revalidate the two incident faces.
#[test]
fn full_circle_meridian_survives_a_split() {
    use SolidPointLocation::*;
    let (profile, _) = circle(3, 1, false);
    let ring = builder::revolve_contour(&profile).unwrap();
    assert_eq!(ring.model().counts().faces, 4);
    let seam = ring
        .model()
        .edges()
        .find(|edge| edge.start() == edge.end())
        .unwrap();
    let split = seam.split(Real::pi().into()).unwrap().into_model();
    let subdivided = BodySet::from_solid(split.solids().next().unwrap());
    check(
        subdivided,
        Real::from(6) * Real::pi() * Real::pi(),
        &[(0, Outside), (2, Boundary), (3, Inside), (4, Boundary)],
    );
}

/// The same profile errors serve several constructors. Diagnostics
/// must not tell a revolution or loft caller that an extrusion failed.
#[test]
fn profile_errors_apply_across_builders() {
    use ConstructionError::*;
    let short = builder::revolve(&[
        Point2::new(2.into(), 0.into()),
        Point2::new(2.into(), 1.into()),
    ])
    .unwrap_err();
    assert_eq!(short, ProfileTooSmall);
    for error in [
        short,
        DegenerateProfile,
        SelfIntersectingProfile,
        HoleOutside,
        IntersectingProfiles,
        NestedHoles,
    ] {
        assert!(!error.to_string().contains("extrusion"), "{error}");
    }
}
