//! Closed contacts between a plane and a trimmed revolution chart.

use super::*;
use crate::boolean_kernel::{FacePairTrim, intersect_faces};

/// A square in z = 0 with enough room for every test orbit.
fn square() -> (ArenaModel, FaceId) {
    let corners = [(-4, -4), (4, -4), (4, 4), (-4, 4)].map(|(x, y)| CurvePoint2::new(r(x), r(y)));
    let path = CurvePath2::try_new(
        (0..4)
            .map(|i| {
                Curve2::try_from(
                    LineSeg2::try_new(corners[i].clone(), corners[(i + 1) % 4].clone()).unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap();
    planar_face(&path, &[], p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap()
}

/// Author ordinary affine edge uses without assuming the axis clearance
/// required by the convenience constructor. Restrict only the face chart.
fn chart(profile: Curve3, lo: Real, hi: Real) -> (ArenaModel, FaceId) {
    let surface = Surface::revolution(profile, Point3::origin(), Vector3::z()).unwrap();
    let start = (Real::pi() / r(2)).unwrap();
    let end = Real::pi();
    let boundaries = [
        surface
            .revolution_latitude_curve(&lo, start.clone(), end.clone())
            .unwrap(),
        surface
            .revolution_meridian_curve(&end)
            .unwrap()
            .subcurve(&lo, &hi)
            .unwrap(),
        surface
            .revolution_latitude_curve(&hi, start.clone(), end.clone())
            .unwrap(),
        surface
            .revolution_meridian_curve(&start)
            .unwrap()
            .subcurve(&lo, &hi)
            .unwrap(),
    ];
    build_rectangular_face_patch(surface, boundaries, start, end, lo, hi).unwrap()
}

/// The meridian (2t − 1, 0, 2t − 1) reaches the origin exactly at t = 1/2.
/// Neither end of the angular interval is a seam representative.
#[test]
fn revolution_axis_contact_uses_the_retained_profile_interval() {
    let (plane, sheet) = square();
    let profile = Curve3::line(p(-1, 0, -1), p(1, 0, 1)).unwrap();
    for (hi, retained) in [(r(1), true), ((r(1) / r(4)).unwrap(), false)] {
        let (model, face) = chart(profile.clone(), r(0), hi);
        for (a, b, c, d) in [(&model, face, &plane, sheet), (&plane, sheet, &model, face)] {
            let pair = intersect_faces(a, b, c, d).unwrap().unwrap();
            match pair.trim() {
                FacePairTrim::PointContact(point) if retained => {
                    assert_eq!(point, &Point3::origin())
                }
                FacePairTrim::NoContact if !retained => {}
                other => panic!("unexpected axis trim {other:?}"),
            }
        }
    }
}

/// The segment (1, t, 0), −1 ≤ t ≤ 1, sweeps a quarter turn. Both
/// halves cover (3/4, 3/4) with opposite orientations. Its two preimages
/// have t = ±sqrt(1/8). The inner circle has radius one. At radius
/// sec(a) the covered angles run from −a to π/2 + a, so integrating
/// over 0 ≤ a ≤ π/4 gives 3π/4 − 1.
#[test]
fn coplanar_revolution_keeps_the_double_covered_interior() {
    let (plane, sheet) = square();
    let profile = Curve3::line(p(1, -1, 0), p(1, 1, 0)).unwrap();
    let (model, face) = revolution_patch(
        profile,
        Point3::origin(),
        Vector3::z(),
        r(0),
        (Real::pi() / r(2)).unwrap(),
    )
    .unwrap();
    for (a, b, c, d) in [(&model, face, &plane, sheet), (&plane, sheet, &model, face)] {
        let pair = intersect_faces(a, b, c, d).unwrap().unwrap();
        let FacePairTrim::SurfaceRegion {
            region,
            covers_contained_face: true,
            ..
        } = pair.trim()
        else {
            panic!("expected complete image")
        };
        for (n, expected) in [
            (3, hypercurve::RegionPointLocation::Inside),
            (2, hypercurve::RegionPointLocation::Outside),
            (4, hypercurve::RegionPointLocation::Boundary),
        ] {
            let x = (r(n) / r(4)).unwrap();
            assert_eq!(
                region
                    .classify_point(&CurvePoint2::new(x.clone(), x).into())
                    .unwrap(),
                expected
            );
        }
        assert_eq!(
            compare_reals(
                &region.filled_area().unwrap().unwrap(),
                &((r(3) * Real::pi() / r(4)).unwrap() - r(1)),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
    }
}

/// A cubic meridian with x = z = 2t³ − 1 crosses the axis at a selected
/// root. Keep the source evidence in the pair even though its spatial
/// location follows directly from the cutting plane and the axis.
#[test]
fn selected_revolution_axis_contact_keeps_profile_evidence() {
    let (plane, sheet) = square();
    let profile =
        Curve3::rational_bezier([-1, -1, -1, 1].map(|x| p(x, 0, x)).to_vec(), vec![r(1); 4])
            .unwrap();
    let (model, face) = chart(profile, r(0), r(1));
    let denied = crate::OperationContext::strict(crate::WorkBudget::ZERO)
        .evaluate(|| intersect_faces(&model, face, &plane, sheet));
    assert_eq!(denied.result.unwrap_err().limit(), 0);
    for (a, b, c, d) in [(&model, face, &plane, sheet), (&plane, sheet, &model, face)] {
        let pair = intersect_faces(a, b, c, d).unwrap().unwrap();
        let crate::boolean_kernel::FacePairRelation::Exact(
            crate::SurfaceSurfaceIntersection::Point(point),
        ) = pair.relation()
        else {
            panic!("expected selected point")
        };
        let (_, parameter) = point.curve_source().unwrap();
        assert!(parameter.try_real().is_none());
        let FacePairTrim::PointContact(contact) = pair.trim() else {
            panic!("expected axis contact")
        };
        assert_eq!(contact, &Point3::origin());
        assert!(point.coincides_with(&contact.into()).unwrap());
    }
}

/// The two opposite rays sweep disjoint quarter disks apart from
/// their common center. Neither half has a nonzero inner latitude.
#[test]
fn planar_sweep_across_the_axis_omits_collapsed_latitudes() {
    assert_opposite_sectors(Curve3::line(p(-1, 0, 0), p(1, 0, 0)).unwrap());
}

/// x = t² + t − 1 crosses the axis at (√5 − 1)/2. This root belongs
/// to the common factor of x² and its derivative.
#[test]
fn selected_axis_turn_omits_collapsed_latitudes() {
    let middle = Point3::new((r(-1) / r(2)).unwrap(), r(0), r(0));
    assert_opposite_sectors(
        Curve3::rational_bezier(vec![p(-1, 0, 0), middle, p(1, 0, 0)], vec![r(1); 3]).unwrap(),
    );
}

/// Check the combined area and the two occupied and two empty quadrants
/// of the sweep from π/2 to π for a signed radius growing from −1 to 1.
fn assert_opposite_sectors(profile: Curve3) {
    let (plane, sheet) = square();
    let (model, face) = chart(profile, r(0), r(1));
    let pair = intersect_faces(&model, face, &plane, sheet)
        .unwrap()
        .unwrap();
    let FacePairTrim::SurfaceRegion {
        region,
        covers_contained_face: true,
        ..
    } = pair.trim()
    else {
        panic!("expected both sectors")
    };
    assert_eq!(
        compare_reals(
            &region.filled_area().unwrap().unwrap(),
            &(Real::pi() / r(2)).unwrap(),
            crate::STRICT_PREDICATES
        )
        .value(),
        Some(std::cmp::Ordering::Equal)
    );
    for (x, y, expected) in [(-1, 1, true), (1, -1, true), (1, 1, false), (-1, -1, false)] {
        let point = CurvePoint2::new((r(x) / r(2)).unwrap(), (r(y) / r(2)).unwrap());
        assert_eq!(
            region.classify_point(&point.into()).unwrap(),
            if expected {
                hypercurve::RegionPointLocation::Inside
            } else {
                hypercurve::RegionPointLocation::Outside
            }
        );
    }
}

/// x = z = (4t − 1)(4t − 3) visits the origin twice. The trim
/// retains only the later visit at three quarters.
#[test]
fn repeated_axis_visit_keeps_a_retained_preimage() {
    let (plane, sheet) = square();
    let profile =
        Curve3::rational_bezier([3, -5, 3].map(|x| p(x, 0, x)).to_vec(), vec![r(1); 3]).unwrap();
    let (model, face) = chart(profile, (r(1) / r(2)).unwrap(), r(1));
    let pair = intersect_faces(&model, face, &plane, sheet)
        .unwrap()
        .unwrap();
    assert!(
        matches!(pair.trim(), FacePairTrim::PointContact(point) if point == &Point3::origin()),
        "{:?}",
        pair.trim()
    );
}

/// z = (4t − 1)(4t − 3) vanishes at x = 4t − 1 equal to zero
/// and two. Keep the isolated point and the trimmed orbit together.
#[test]
fn mixed_axis_and_circle_section() {
    let (plane, sheet) = square();
    let profile =
        Curve3::rational_bezier(vec![p(-1, 0, 3), p(1, 0, -5), p(3, 0, 3)], vec![r(1); 3]).unwrap();
    let (model, face) = chart(profile, r(0), r(1));
    for (a, b, c, d) in [(&model, face, &plane, sheet), (&plane, sheet, &model, face)] {
        let pair = intersect_faces(a, b, c, d).unwrap().unwrap();
        let FacePairTrim::Components {
            point_contacts,
            surface_curve_fragments,
        } = pair.trim()
        else {
            panic!("unexpected section {:?}", pair.trim())
        };
        assert_eq!(point_contacts, &[Point3::origin()]);
        assert_eq!(surface_curve_fragments.len(), 1);
        let arc = surface_curve_fragments[0].curve();
        assert_eq!(arc.start().unwrap(), p(0, 2, 0));
        assert_eq!(arc.end().unwrap(), p(-2, 0, 0));
    }
}

/// The right half of the unit circle about (2, 0) has squared radius
/// 5 + 4 cos(v). Both halves sweep over (−2, 2) in the second quadrant,
/// and neither reaches (−1, 1).
#[test]
fn circular_profile_turns_at_the_outer_radius() {
    let (plane, sheet) = square();
    let half = (Real::pi() / r(2)).unwrap();
    let profile = Curve3::circle_arc(
        p(2, 0, 0),
        Vector3::x(),
        Vector3::y(),
        r(1),
        -&half,
        half.clone(),
    )
    .unwrap();
    let (model, face) = chart(profile, -&half, half);
    let pair = intersect_faces(&model, face, &plane, sheet)
        .unwrap()
        .unwrap();
    let FacePairTrim::SurfaceRegion {
        region,
        covers_contained_face: true,
        ..
    } = pair.trim()
    else {
        panic!("expected planar sweep")
    };
    for (n, expected) in [
        (2, hypercurve::RegionPointLocation::Inside),
        (1, hypercurve::RegionPointLocation::Outside),
    ] {
        assert_eq!(
            region
                .classify_point(&CurvePoint2::new(r(-n), r(n)).into())
                .unwrap(),
            expected
        );
    }
}

/// Reparameterizing the cubic of radii 8, 14, 2, 10 by 2t/(1+t)
/// keeps its two interior turns. Scale by 1/4 to fit the square.
/// The last sheet must extend the preceding union out to radius 5/2.
/// Refusing any sheet must discard the partial region.
#[test]
fn recovered_sheet_storage_retry() {
    use crate::reservation::{with_refused_layout, with_refused_reservation};
    let (plane, sheet) = square();
    let profile = Curve3::rational_bezier(
        [8, 14, 2, 10]
            .map(|x| Point3::new((r(x) / r(4)).unwrap(), r(0), r(0)))
            .to_vec(),
        [1, 2, 4, 8].map(r).to_vec(),
    )
    .unwrap();
    let (model, face) = revolution_patch(
        profile,
        Point3::origin(),
        Vector3::z(),
        r(0),
        (Real::pi() / r(2)).unwrap(),
    )
    .unwrap();
    let run = || intersect_faces(&model, face, &plane, sheet);
    let source = model.to_json().unwrap();
    let check = |error| {
        assert!(
            matches!(
                error,
                crate::BooleanError::Geometry(GeometryError::Numeric(
                    hyperreal::Problem::Exhausted
                ))
            ),
            "{error:?}"
        )
    };
    let surface = model.surface(model.face(face).unwrap().surface()).unwrap();
    let range = crate::ParameterRange::new(r(0).into(), r(1).into()).unwrap();
    let cuts = || surface.planar_revolution_cuts(&range);
    // After six degree-six Bernstein products, each selected turn uses
    // an eleven-coefficient residual, seven numerator controls and the
    // two power expansions for denominator and axis deflation.
    for skip in 0..2 {
        let first = 6 + 3 * skip;
        for (len, index) in [(11, skip), (7, first), (7, first + 1), (7, first + 2)] {
            assert!(matches!(
                with_refused_layout::<Real, _>(Some(len), index, cuts),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            ));
        }
    }
    assert!(cuts().unwrap().unwrap().recovered_turn);
    check(with_refused_reservation::<(&Real, &Real, &Real), _>(0, run).unwrap_err());
    for sheet_index in 0..3 {
        check(with_refused_layout::<Curve3, _>(Some(4), sheet_index, run).unwrap_err());
        check(with_refused_layout::<Curve2, _>(Some(4), sheet_index, run).unwrap_err());
    }
    assert_eq!(model.to_json().unwrap(), source);
    let pair = run().unwrap().unwrap();
    #[cfg(feature = "dispatch-trace")]
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        use hyperreal::dispatch_trace;
        dispatch_trace::reset();
        let measured = hypercurve::evaluate_under(policy, || dispatch_trace::with_recording(run));
        let counts = dispatch_trace::take_trace();
        assert!(matches!(
            measured.certified().unwrap().unwrap().unwrap().trim(),
            FacePairTrim::SurfaceRegion {
                covers_contained_face: true,
                ..
            }
        ));
        assert_eq!(
            counts.path_count("hyperlimit", "compare_reals", "exact-rational"),
            1154
        );
        assert_eq!(
            counts.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
            1491
        );
    }
    let FacePairTrim::SurfaceRegion {
        region,
        covers_contained_face: true,
        ..
    } = pair.trim()
    else {
        panic!("expected a complete quarter annulus")
    };
    let inner = ((r(3050) - r(192) * r(6).sqrt().unwrap()) / r(1444)).unwrap();
    let expected = (Real::pi() * ((r(25) / r(4)).unwrap() - &inner * &inner) / r(4)).unwrap();
    assert_eq!(
        compare_reals(
            &region.filled_area().unwrap().unwrap(),
            &expected,
            crate::STRICT_PREDICATES
        )
        .value(),
        Some(std::cmp::Ordering::Equal)
    );
    use hypercurve::RegionPointLocation::{Boundary, Inside, Outside};
    for (x, y, location) in [
        (5, 5, Outside),
        (6, 6, Inside),
        (7, 7, Inside),
        (6, 8, Boundary),
        (8, 8, Outside),
    ] {
        let p = CurvePoint2::new((r(x) / r(4)).unwrap(), (r(y) / r(4)).unwrap());
        assert_eq!(region.classify_point(&p.into()).unwrap(), location);
    }
}
