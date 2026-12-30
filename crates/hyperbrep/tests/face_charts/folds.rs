//! Test folds using holes in the revolution's own parameter chart.

use super::{chart_square, sector_boundary};
use hyperbrep::{
    ArchiveLimits, Curve3, Direction, ModelBuilder, Orientation, ParameterCorrespondence,
    ParameterRange, Pcurve, Point3, RawModel, Real, Surface, SurfaceIntersectionOperand, Vector3,
    WireKey,
    boolean::{self, FacePairTrim},
    builder,
};
use hypercurve::{BooleanOp, CurveRegion2, CurveRegionLoopRole, FillRule, LineSeg2, Point2};

/// Coordinates on the positive x ray after u quarter turns about z.
fn radial_point(u: i32, radius: i32) -> Point3 {
    let (x, y) = [(1, 0), (0, 1), (-1, 0), (0, -1)][u.rem_euclid(4) as usize];
    Point3::new((x * radius).into(), (y * radius).into(), 0.into())
}

/// The radius is 1 + v up to the native knot v = 4 and 9 − v thereafter.
fn meridian(u: i32) -> Curve3 {
    Curve3::nurbs(
        1,
        [1, 5, 1].map(|radius| radial_point(u, radius)).to_vec(),
        vec![Real::one(); 3],
        [0, 0, 4, 8, 8].map(Real::from).to_vec(),
    )
    .unwrap()
}

/// Lift an orthogonal UV loop in quarter turns and native profile units.
/// Each pcurve runs from 0 to 1. Its affine map follows the directed
/// portion of the spatial curve, whose domain always increases.
fn chart_wire(model: &mut ModelBuilder, corners: &[(i32, i32)]) -> WireKey {
    let angle = |u| (Real::pi() * Real::from(u) / Real::from(2)).unwrap();
    let radius = |v: i32| 5 - (4 - v).abs();
    let vertices: Vec<_> = corners
        .iter()
        .map(|&(u, v)| model.vertex(radial_point(u, radius(v)).into()).unwrap())
        .collect();
    let mut uses = Vec::new();
    for (i, &(u, v)) in corners.iter().enumerate() {
        let j = (i + 1) % corners.len();
        let (s, t) = corners[j];
        let (a, b, direction) = if (u, v) < (s, t) {
            (i, j, Direction::Forward)
        } else {
            (j, i, Direction::Reversed)
        };
        let (curve, lo, hi) = if u == s {
            (meridian(u), Real::from(v.min(t)), Real::from(v.max(t)))
        } else {
            assert_eq!(v, t);
            let (lo, hi) = (angle(u.min(s)), angle(u.max(s)));
            let arc = Curve3::circle_arc(
                Point3::origin(),
                Vector3::x(),
                Vector3::y(),
                radius(v).into(),
                lo.clone(),
                hi.clone(),
            )
            .unwrap();
            (arc, lo, hi)
        };
        let domain = ParameterRange::new(lo.clone().into(), hi.clone().into()).unwrap();
        let curve = model.curve(curve).unwrap();
        let edge = model
            .edge(&vertices[a], &vertices[b], &curve, domain)
            .unwrap();
        let line = LineSeg2::try_new(
            Point2::new(angle(u), v.into()),
            Point2::new(angle(s), t.into()),
        )
        .unwrap();
        let pcurve = model.pcurve(Pcurve::new(line.try_into().unwrap())).unwrap();
        let (from, to) = if a == i { (lo, hi) } else { (hi, lo) };
        let map = ParameterCorrespondence::affine(to - &from, from).unwrap();
        uses.push(model.edge_use(&edge, direction, &pcurve, map).unwrap());
    }
    model.wire(&uses).unwrap()
}

/// The first branch fills three quadrants except for a sector between
/// radii 2 and 4 in the second quadrant. A narrower returning branch
/// can fill some or all of that gap. Check the complete image and the part
/// inside the original opening in both operand orders after native replay.
fn check_fold(width: i32, end: i32, gap_outer: i32) {
    let mut model = ModelBuilder::new();
    let surface = model
        .surface(Surface::revolution(meridian(0), Point3::origin(), Vector3::z()).unwrap())
        .unwrap();
    let outer = chart_wire(
        &mut model,
        &[(0, 0), (3, 0), (3, 4), (width, 4), (width, end), (0, end)],
    );
    let inner = chart_wire(&mut model, &[(1, 1), (1, 3), (2, 3), (2, 1)]);
    let face = model
        .face(&surface, Orientation::Forward, &outer, &[inner])
        .unwrap();
    model.shell(&[face]).unwrap();
    let json = model.finish().unwrap().to_json().unwrap();
    let replay = RawModel::from_json(&json, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(replay.to_json().unwrap(), json);
    let face = replay.faces().next().unwrap();
    assert_eq!(face.inner().len(), 1);
    let plane = builder::planar_face(
        &chart_square(-6, 6),
        &[],
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let plane = plane.faces().next().unwrap();
    let sector =
        |corners: [(i32, i32); 4]| sector_boundary(corners.map(|(x, y)| Point2::from_values(x, y)));
    let mut paths = vec![sector([(1, 0), (5, 0), (0, -5), (0, -1)])];
    if gap_outer > 2 {
        paths.push(sector([(0, 2), (0, gap_outer), (-gap_outer, 0), (-2, 0)]));
    }
    let expected = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &paths,
        &[CurveRegionLoopRole::Material, CurveRegionLoopRole::Hole][..paths.len()],
        &[FillRule::NonZero; 2][..paths.len()],
    )
    .unwrap();
    use SurfaceIntersectionOperand::{First, Second};
    for (a, b, side) in [(face, plane, Second), (plane, face, First)] {
        let pair = boolean::intersect_faces(a, b).unwrap().unwrap();
        let FacePairTrim::SurfaceRegion {
            parameterized_on,
            region,
            covers_contained_face: true,
        } = pair.details().trim()
        else {
            panic!("expected the full planar image of the folded face")
        };
        assert_eq!(*parameterized_on, side);
        assert_eq!(region.boundary_loops().len(), paths.len());
        let ranges: &[(i32, i32)] = if gap_outer == 2 {
            &[(1, 5)]
        } else {
            &[(1, 2), (gap_outer, 5)]
        };
        check_radial_trim(region, (-6, 8), ranges, false);
        assert!(
            region
                .boolean_region(&expected, BooleanOp::Xor)
                .unwrap()
                .is_empty()
        );
    }
    // This unit square lies at 5 ≤ r² ≤ 13, strictly inside the original hole.
    if gap_outer == 4 {
        let probe = builder::planar_face(
            &chart_square(0, 1),
            &[],
            Point3::new((-2).into(), 2.into(), 0.into()),
            Vector3::x(),
            Vector3::y(),
        )
        .unwrap();
        let probe = probe.faces().next().unwrap();
        for (a, b) in [(face, probe), (probe, face)] {
            let pair = boolean::intersect_faces(a, b).unwrap().unwrap();
            assert!(matches!(pair.details().trim(), FacePairTrim::NoContact));
        }
    }
    let gap = sector([(0, 2), (0, 4), (-4, 0), (-2, 0)]);
    let cutter =
        builder::planar_face(&gap, &[], Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let cutter = cutter.faces().next().unwrap();
    for (a, b, side) in [(face, cutter, Second), (cutter, face, First)] {
        let pair = boolean::intersect_faces(a, b).unwrap().unwrap();
        if gap_outer == 4 {
            let FacePairTrim::PlanarBoundaryContact {
                parameterized_on,
                boundary,
            } = pair.details().trim()
            else {
                panic!("expected only the four sides of the opening")
            };
            assert_eq!(*parameterized_on, side);
            check_rim(boundary, side);
        } else {
            let FacePairTrim::SurfaceRegion {
                parameterized_on,
                region,
                covers_contained_face: false,
            } = pair.details().trim()
            else {
                panic!("expected only the refilled part of the opening")
            };
            assert_eq!(*parameterized_on, side);
            let restored = sector([(0, gap_outer), (0, 4), (-4, 0), (-gap_outer, 0)]);
            let expected =
                CurveRegion2::try_from_boundary_paths(&[restored], FillRule::NonZero).unwrap();
            assert!(
                region
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
        }
    }
}

/// The segment from the origin to a point at distance ten has radius 10t.
/// Trace each endpoint back to the line and its material or hole arc.
/// The innermost arc bounds a hole only for a complete annulus.
fn check_radial_trim(
    region: &CurveRegion2,
    (x, y): (i32, i32),
    ranges: &[(i32, i32)],
    annular: bool,
) {
    use hypercurve::{
        Curve2,
        CurveRegionBoundaryKind2::{Hole, Material},
    };
    assert_eq!(x * x + y * y, 100);
    let ray = Curve2::try_from(
        LineSeg2::try_new(Point2::from_values(0, 0), Point2::from_values(x, y)).unwrap(),
    )
    .unwrap();
    let pieces = ray.trim_inside_region_with_parameters(region).unwrap();
    assert_eq!(pieces.len(), ranges.len());
    for (piece, &(lo, hi)) in pieces.iter().zip(ranges) {
        let range = piece.parameter_range().unwrap();
        for (radius, parameter, contacts) in [
            (lo, range.start(), piece.start_boundary_contacts()),
            (hi, range.end(), piece.end_boundary_contacts()),
        ] {
            let expected = (Real::from(radius) / Real::from(10)).unwrap();
            assert!(parameter.compare(&expected.into()).unwrap().is_eq());
            let [contact] = contacts else {
                panic!("expected one arc at radius {radius}")
            };
            assert_eq!(
                contact.kind(),
                if radius == 5 || (radius == 1 && !annular) {
                    Material
                } else {
                    Hole
                }
            );
            let point = contact
                .carrier()
                .curve()
                .point_at(contact.boundary_parameter())
                .unwrap();
            assert!(
                point
                    .coincides_with(&ray.point_at(parameter).unwrap())
                    .unwrap()
            );
        }
    }
}

/// In the absence of any refill, all four edges of the cutting sector
/// coincide with the hole, traversed oppositely. The reported parameters
/// evaluate on the carriers in the common plane chart.
fn check_rim(
    boundary: &hypercurve::BoundaryIntersectionResult2,
    plane: SurfaceIntersectionOperand,
) {
    use hypercurve::{CurveOverlapOrientation2, CurveRegionBooleanOperand2};
    assert!(boundary.is_complete());
    assert_eq!(boundary.overlaps().len(), 4);
    let mut seen = [[false; 4]; 2];
    let plane_first = plane == SurfaceIntersectionOperand::First;
    for shared in boundary.overlaps() {
        let spans = shared.overlap();
        assert!(spans.includes_start() && spans.includes_end());
        assert_eq!(spans.orientation(), CurveOverlapOrientation2::Reversed);
        for (i, (carrier, operand)) in [
            (shared.first(), CurveRegionBooleanOperand2::First),
            (shared.second(), CurveRegionBooleanOperand2::Second),
        ]
        .into_iter()
        .enumerate()
        {
            assert_eq!(carrier.operand(), operand);
            let on_plane = (i == 0) == plane_first;
            assert_eq!(carrier.loop_index(), usize::from(!on_plane));
            seen[i][carrier.fragment_index()] = true;
        }
        for (x, y) in [
            (spans.first_range().start(), spans.second_range().start()),
            (spans.first_range().end(), spans.second_range().end()),
        ] {
            let first = shared.first().curve().point_at(x).unwrap();
            let second = shared.second().curve().point_at(y).unwrap();
            assert!(first.coincides_with(&second).unwrap());
        }
    }
    assert_eq!(seen, [[true; 4]; 2]);
    for contact in boundary.contacts() {
        let first = contact
            .first()
            .curve()
            .point_at(contact.first_parameter())
            .unwrap();
        let second = contact
            .second()
            .curve()
            .point_at(contact.second_parameter())
            .unwrap();
        assert!(first.coincides_with(&second).unwrap());
    }
}

/// A return ending at π/2 cannot fill material strictly in quadrant two.
#[test]
fn fold_beside_chart_hole() {
    check_fold(1, 7, 4);
}

/// A return reaching π down to radius 3 leaves the gap from 2 to 3.
#[test]
fn fold_across_half_chart_hole() {
    check_fold(2, 6, 3);
}

/// Returning to radius 2 leaves no gap despite the inner wire.
#[test]
fn fold_across_whole_chart_hole() {
    check_fold(2, 7, 2);
}

/// Two disjoint UV holes straddle the positive x ray. Their radial images
/// are (2,4) and (3,4). Only their intersection is absent from both sheets.
/// Starting at π, extra quarter turns restore the lower then upper quadrant.
#[test]
fn paired_holes_across_the_angular_seam() {
    use hypercurve::{CircularArc2, CurvePath2};
    let circle = |radius: i32| {
        let seam = Point2::from_values(radius, 0);
        let arc =
            CircularArc2::try_from_center(seam.clone(), seam, Point2::from_values(0, 0), false)
                .unwrap();
        CurvePath2::try_new(vec![arc.try_into().unwrap()]).unwrap()
    };
    let plane = builder::planar_face(
        &chart_square(-6, 6),
        &[],
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let plane = plane.faces().next().unwrap();
    for end in [6, 8, 9] {
        let mut model = ModelBuilder::new();
        let surface = model
            .surface(Surface::revolution(meridian(0), Point3::origin(), Vector3::z()).unwrap())
            .unwrap();
        let mid = (2 + end) / 2;
        let outer = chart_wire(
            &mut model,
            &[
                (2, 0),
                (mid, 0),
                (end, 0),
                (end, 4),
                (end, 8),
                (mid, 8),
                (2, 8),
                (2, 4),
            ],
        );
        let first = chart_wire(&mut model, &[(3, 1), (3, 3), (5, 3), (5, 1)]);
        let second = chart_wire(&mut model, &[(3, 5), (3, 6), (5, 6), (5, 5)]);
        let face = model
            .face(&surface, Orientation::Forward, &outer, &[first, second])
            .unwrap();
        model.shell(&[face]).unwrap();
        let json = model.finish().unwrap().to_json().unwrap();
        let replay = RawModel::from_json(&json, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(replay.to_json().unwrap(), json);
        let face = replay.faces().next().unwrap();
        assert_eq!(face.inner().len(), 2);

        let mut paths = vec![circle(5), circle(1)];
        if end < 9 {
            let start = if end == 6 {
                [(0, -3), (0, -4)]
            } else {
                [(3, 0), (4, 0)]
            };
            paths.push(sector_boundary(
                [start[0], start[1], (0, 4), (0, 3)].map(|(x, y)| Point2::from_values(x, y)),
            ));
        }
        use CurveRegionLoopRole::{Hole, Material};
        let expected = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &paths,
            &[Material, Hole, Hole][..paths.len()],
            &[FillRule::NonZero; 3][..paths.len()],
        )
        .unwrap();
        use SurfaceIntersectionOperand::{First, Second};
        for (a, b, side) in [(face, plane, Second), (plane, face, First)] {
            let pair = boolean::intersect_faces(a, b).unwrap().unwrap();
            let FacePairTrim::SurfaceRegion {
                parameterized_on,
                region,
                covers_contained_face: true,
            } = pair.details().trim()
            else {
                panic!("expected an annulus for end {end}")
            };
            assert_eq!(*parameterized_on, side);
            assert_eq!(region.boundary_loops().len(), paths.len());
            assert!(
                region
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            for (y, open) in [(-6, end < 8), (6, end < 9)] {
                let ranges: &[(i32, i32)] = if open { &[(1, 3), (4, 5)] } else { &[(1, 5)] };
                check_radial_trim(region, (8, y), ranges, true);
            }
        }
    }
}
