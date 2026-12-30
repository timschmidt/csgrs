//! Storage refusal, deterministic traversal and cold replay of native meridians.

use super::*;

/// The second quarter has an extra meridian cut. A missing cell,
/// overlap or unsupported half-turn face must still decline the proof.
#[test]
fn revolution_storage_uneven_quarters() {
    let q = (Real::pi() / Real::from(2)).unwrap();
    let u = [0, 1, 2, 3, 4].map(|n| Real::from(n) * &q);
    let v = [0, 1, 2].map(Real::from);
    let tile = |a: usize, b: usize, c: usize, d: usize| {
        (u[a].clone(), u[b].clone(), v[c].clone(), v[d].clone())
    };
    let tiles = vec![
        tile(0, 1, 0, 2),
        tile(1, 2, 0, 1),
        tile(1, 2, 1, 2),
        tile(2, 3, 0, 2),
        tile(3, 4, 0, 2),
    ];
    let check = |cells| covers_native_turn(&u, &v, &q, cells);
    assert_eq!(
        crate::reservation::with_refused_layout::<u8, _>(Some(2), 0, || check(tiles.clone())),
        Err(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    );
    assert!(check(tiles.clone()).unwrap());
    let mut gap = tiles.clone();
    gap.remove(1);
    assert!(!check(gap).unwrap());
    let mut overlap = tiles.clone();
    overlap[1] = tile(1, 2, 0, 2);
    assert!(!check(overlap).unwrap());
    let mut wide = tiles;
    wide.truncate(3);
    wide.push(tile(2, 4, 0, 2));
    assert!(!check(wide).unwrap());
}

/// A pair of annular caps yields opposite directed radial segments.
/// Deny the output and each pair of radii before checking the traversal.
#[test]
fn revolution_storage_caps() {
    use crate::reservation::with_refused_layout;
    let circle = |radius| {
        let start = CurvePoint2::from_values(radius, 0);
        let arc = CircularArc2::try_from_center(
            start.clone(),
            start,
            CurvePoint2::from_values(0, 0),
            false,
        )
        .unwrap();
        Contour2::try_new(vec![Segment2::Arc(arc)]).unwrap()
    };
    let (model, _) = crate::construction::extrude_contour_regions(
        &[(circle(4), vec![circle(2)])],
        Real::one(),
        Real::from(2),
    )
    .unwrap();
    let mut builder = ArenaModelBuilder::new();
    let ids = model.append_to_builder(&mut builder).unwrap();
    let shell = builder.solids[ids[0].index()].outer;
    let faces = &builder.shells[shell.index()].faces;
    let recover = || {
        builder.certified_revolution_planar_profile_segments(
            faces,
            &Point3::origin(),
            &Vector3::z(),
        )
    };
    let exhausted = BuildError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted));
    assert_eq!(
        with_refused_layout::<Segment2, _>(Some(2), 0, recover).unwrap_err(),
        exhausted
    );
    for skip in 0..2 {
        assert_eq!(
            with_refused_layout::<Real, _>(Some(2), skip, recover).unwrap_err(),
            exhausted
        );
    }
    let caps = recover().unwrap().unwrap();
    assert_eq!(caps.len(), 2);
    for (a, b, z) in [(2, 4, 1), (4, 2, 2)] {
        let edge = LineSeg2::try_new(
            CurvePoint2::from_values(a, z),
            CurvePoint2::from_values(b, z),
        )
        .unwrap();
        assert!(caps.contains(&Segment2::Line(edge)));
    }
}

/// A meridian rectangle covers four quarters at one axial interval
/// per surface. Refuse each native table before publishing the profile.
/// A fresh proof on the same shell must retain the original traversal.
#[test]
fn revolution_storage_native_tables() {
    use crate::reservation::{with_refused_layout, with_refused_reservation};
    let (model, solid) = crate::construction::revolve(&rectangle(2, 4, 1, 2)).unwrap();
    let mut builder = ArenaModelBuilder::new();
    let ids = model.append_to_builder(&mut builder).unwrap();
    let shell = builder.solids[ids[0].index()].outer;
    let prove = || builder.certified_revolution_shell(shell);
    #[cfg(feature = "dispatch-trace")]
    check_revolution_dispatch(prove, 487, 476);
    let denied = || prove().err();
    let exhausted = Some(BuildError::Geometry(GeometryError::Numeric(
        hyperreal::Problem::Exhausted,
    )));
    assert_eq!(
        with_refused_reservation::<(SurfaceId, usize), _>(0, denied),
        exhausted
    );
    assert_eq!(
        with_refused_layout::<(Real, Real, Real, Real), _>(Some(4), 0, denied),
        exhausted
    );
    for skip in 0..2 {
        assert_eq!(
            with_refused_layout::<Real, _>(Some(8), skip, denied),
            exhausted
        );
        assert_eq!(
            with_refused_layout::<Curve2, _>(Some(4), skip, denied),
            exhausted
        );
    }
    assert_eq!(with_refused_layout::<u8, _>(Some(1), 0, denied), exhausted);
    // Four faces on each of four carriers, then the closed contour.
    for skip in [0, 16] {
        assert_eq!(
            with_refused_layout::<Segment2, _>(Some(4), skip, denied),
            exhausted
        );
    }
    let expected = model.certified_revolution_profile(solid).unwrap();
    let retry = prove().unwrap().unwrap();
    assert_eq!(
        retry.profile.as_curve_path().unwrap().curves(),
        expected.profile.as_curve_path().unwrap().curves()
    );
    let faces = &mut builder.shells[shell.index()].faces;
    faces[1] = faces[0];
    assert!(builder.certified_revolution_shell(shell).unwrap().is_none());
}

/// Refusal of the quarter masks must reach construction and untrusted
/// replay. Repeating both operations preserves the same 12π annulus.
#[test]
fn revolution_storage_archive_retry() {
    use crate::reservation::with_refused_layout;
    let profile = rectangle(2, 4, 1, 2);
    let build = || crate::builder::revolve(&profile);
    let error = BuildError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted));
    assert_eq!(
        with_refused_layout::<u8, _>(Some(1), 0, build).unwrap_err(),
        crate::ConstructionError::Build(error.clone())
    );
    let body = build().unwrap();
    let archive = body.model().to_json().unwrap();
    let replay = || {
        crate::RawModel::from_json(&archive, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
    };
    assert_eq!(
        with_refused_layout::<u8, _>(Some(1), 0, replay).unwrap_err(),
        crate::PersistenceError::Build(error)
    );
    let recovered = replay().unwrap();
    assert_eq!(recovered.to_json().unwrap(), archive);
    let volume = recovered.solids().next().unwrap().volume().unwrap();
    assert!(real_values_equal(&volume, &(Real::from(12) * Real::pi())).unwrap());
}

#[test]
/// Compare the entire ordered polygon or spline profile across fresh
/// imports, independently of deterministic archive bytes.
fn cold_revolution_admission_preserves_profile_source_order() {
    let p = |x, y| CurvePoint2::from_values(x, y);
    let polygon = crate::construction::revolve(
        &[(4, -3), (6, -3), (6, 3), (4, 3)].map(|(x, y)| crate::Point2::new(x.into(), y.into())),
    )
    .unwrap();
    let spline = CurvePath2::try_new(vec![
        Curve2::try_from(LineSeg2::try_new(p(2, 0), p(4, 0)).unwrap()).unwrap(),
        Curve2::try_nurbs(
            2,
            vec![p(4, 0), p(5, 1), p(4, 2)],
            vec![Real::one(); 3],
            vec![0.into(), 0.into(), 0.into(), 1.into(), 1.into(), 1.into()],
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(4, 2), p(2, 2)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(2, 2), p(2, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    let spline = crate::construction::revolve_path(&spline).unwrap();
    // The spline has three projected controls. Refusing them must
    // not select a polygonal substitute or drop a side of the loop.
    let mut builder = ArenaModelBuilder::new();
    let ids = spline.0.append_to_builder(&mut builder).unwrap();
    let shell = builder.solids[ids[0].index()].outer;
    let recover = || builder.certified_revolution_shell(shell);
    assert_eq!(
        crate::reservation::with_refused_layout::<CurvePoint2, _>(Some(3), 0, recover).err(),
        Some(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    );
    assert!(recover().unwrap().is_some());
    // Promotion of the native rectangle requires four curve slots.
    // Refusing those slots must leave the cached meridian reusable.
    assert_eq!(
        crate::reservation::with_refused_layout::<Curve2, _>(Some(4), 0, || {
            polygon
                .0
                .certified_revolution_profile(polygon.1)
                .unwrap()
                .profile
                .as_curve_path()
        })
        .unwrap_err(),
        GeometryError::Numeric(hyperreal::Problem::Exhausted)
    );
    for (model, solid) in [polygon, spline] {
        let source = model.to_json().unwrap();
        let expected = model
            .certified_revolution_profile(solid)
            .unwrap()
            .profile
            .as_curve_path()
            .unwrap();
        // A fresh admission gets independent map seeds. A later Boolean
        // must see the same retained source sequence on every admission.
        for _ in 0..32 {
            let cold = crate::persistence::ImportedModel::from_json(
                &source,
                &crate::ArchiveLimits::default(),
            )
            .unwrap()
            .validate()
            .unwrap();
            let profile = cold
                .certified_revolution_profile(solid)
                .unwrap()
                .profile
                .as_curve_path()
                .unwrap();
            assert_eq!(profile.curves(), expected.curves());
            assert_eq!(cold.to_json().unwrap(), source);
        }
    }
}

/// Counterclockwise meridian rectangle in radius and axial height.
fn rectangle(lo: i32, hi: i32, bottom: i32, top: i32) -> Vec<Point2> {
    [(lo, bottom), (hi, bottom), (hi, top), (lo, top)]
        .map(|(x, y)| Point2::new(x.into(), y.into()))
        .to_vec()
}

/// Check both the transient nesting proof and the retained query
/// profiles. The two removed annuli have total volume 32π.
#[test]
fn cavity_storage_revolutions() {
    use crate::ConstructionError;
    use crate::reservation::{with_refused_layout, with_refused_reservation};
    let outer = rectangle(1, 7, 0, 6);
    let holes = [rectangle(2, 3, 2, 4), rectangle(5, 6, 2, 4)];
    let run = || crate::builder::revolve_region(&outer, &holes);
    let exhausted = BuildError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted));
    assert_eq!(
        with_refused_layout::<(ShellId, CertifiedRevolutionBoundary), _>(Some(2), 0, run)
            .unwrap_err(),
        ConstructionError::Build(exhausted.clone())
    );
    let ConstructionError::Validation(report) =
        with_refused_reservation::<CertifiedRevolutionBoundary, _>(0, run).unwrap_err()
    else {
        panic!("retained profiles are reconstructed during validation")
    };
    assert_eq!(report.errors(), std::slice::from_ref(&exhausted));
    let body = run().unwrap();
    let archive = body.model().to_json().unwrap();
    let reload = || {
        crate::RawModel::from_json(&archive, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
    };
    assert_eq!(
        with_refused_layout::<(ShellId, CertifiedRevolutionBoundary), _>(Some(2), 0, reload)
            .unwrap_err(),
        crate::PersistenceError::Build(exhausted.clone())
    );
    let Err(crate::PersistenceError::Validation(report)) =
        with_refused_reservation::<CertifiedRevolutionBoundary, _>(0, reload)
    else {
        panic!("archive validation must reconstruct retained cavity profiles")
    };
    assert_eq!(report.errors(), &[exhausted]);
    let replay = reload().unwrap();
    assert_eq!(replay.to_json().unwrap(), archive);
    for model in [body.model(), &replay] {
        let solid = model.solids().next().unwrap();
        assert_eq!(solid.voids().len(), 2);
        assert_eq!(solid.volume().unwrap(), Real::from(256) * Real::pi());
        for (twice_x, expected) in [
            (5, SolidPointLocation::Outside),
            (8, SolidPointLocation::Inside),
            (11, SolidPointLocation::Outside),
        ] {
            let point = Point3::new(
                (Real::from(twice_x) / Real::from(2)).unwrap(),
                Real::zero(),
                Real::from(3),
            );
            assert_eq!(solid.classify_point(&point).unwrap(), expected);
        }
    }
}

/// Grow past the first four retained profiles. The fifth annulus
/// must survive retry with all four predecessors and their order.
#[test]
fn cavity_storage_revolution_growth() {
    use crate::reservation::with_refused_reservation;
    let outer = rectangle(1, 12, 0, 6);
    let holes = [2, 4, 6, 8, 10].map(|lo| rectangle(lo, lo + 1, 2, 4));
    let run = || crate::builder::revolve_region(&outer, &holes);
    let Err(crate::ConstructionError::Validation(report)) =
        with_refused_reservation::<CertifiedRevolutionBoundary, _>(1, run)
    else {
        panic!("growth must report the failed validation")
    };
    assert_eq!(
        report.errors(),
        &[BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        ))]
    );
    let body = run().unwrap();
    let solid = body.bodies().next().unwrap();
    assert!(solid.voids().map(|s| s.index()).eq(1..=5));
    assert_eq!(solid.volume().unwrap(), Real::from(728) * Real::pi());
}
