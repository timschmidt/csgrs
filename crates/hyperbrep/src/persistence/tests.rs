//! Exercise exact replay and typed rejection through the internal arena builder.

use hyperlimit::{compare_reals, point3_equal};

use super::*;
use crate::Point2;
use crate::construction::{self as builder, ExtrusionVoid};

/// Embed three integer coordinates as an exact spatial fixture point.
fn p(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(Real::from(x), Real::from(y), Real::from(z))
}

/// Check deterministic writes, equal arena counts, strict equality of cuboid volumes and
/// byte-stable validated replay.
#[test]
fn cuboid_json_is_deterministic_and_revalidates_exactly() {
    let (model, solid) = builder::cuboid(p(-2, -3, -5), p(7, 11, 13)).unwrap();
    let json = model.to_json().unwrap();
    assert_eq!(json, model.to_json().unwrap());
    let rebuilt = ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(rebuilt.counts(), model.counts());
    assert_eq!(
        compare_reals(
            &rebuilt.solid_volume(solid).unwrap(),
            &model.solid_volume(solid).unwrap(),
            crate::STRICT_PREDICATES
        )
        .value(),
        Some(std::cmp::Ordering::Equal)
    );
    assert_eq!(rebuilt.to_json().unwrap(), json);
}

/// Upper unit semicircle with a projective middle control of weight zero.
fn semicircle() -> RationalBezier2 {
    let controls = vec![
        hypercurve::HomogeneousControl2::new(Real::one(), Real::zero(), Real::one()),
        hypercurve::HomogeneousControl2::new(Real::zero(), Real::one(), Real::zero()),
        hypercurve::HomogeneousControl2::new(-Real::one(), Real::zero(), Real::one()),
    ];
    let hypercurve::Classification::Decided(curve) =
        crate::error::classified(RationalBezier2::from_homogeneous_controls(controls)).unwrap()
    else {
        panic!("the semicircle endpoints must be finite");
    };
    curve
}

/// Keep a semicircle’s zero-weight middle control in homogeneous form and require identical
/// archive bytes after reconstruction.
#[test]
fn rational_pcurve_persistence_retains_infinite_homogeneous_controls() {
    let curve = semicircle();
    let mut builder = ArenaModelBuilder::new();
    let id = builder
        .pcurve(Pcurve::new(Curve2::try_from(curve.clone()).unwrap()))
        .unwrap();
    let model = builder.finish().unwrap();
    refuse_archive_array::<[Real; 3]>(&model, 3, 0);
    #[cfg(feature = "dispatch-trace")]
    check_archive_dispatch(&model, 0, 0, 0);
    let json = model.to_json().unwrap();
    let rebuilt = ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    let Some(CurveGeometry2::RationalBezier(restored)) =
        rebuilt.pcurve(id).unwrap().curve().geometry()
    else {
        panic!("persistence must retain the rational carrier");
    };
    assert_eq!(
        restored.homogeneous_controls(),
        curve.homogeneous_controls()
    );
    assert!(restored.affine_control_points().unwrap().is_none());
    assert_eq!(rebuilt.to_json().unwrap(), json);
}

/// Compare homogeneous controls, knot charts and periodicity for an open quadratic and a
/// periodic spline. Check one wrapped evaluation and deterministic replay.
#[test]
fn homogeneous_nurbs_pcurve_persistence_retains_controls_and_periodicity() {
    use hypercurve::{HomogeneousControl2, NurbsCurve2, SplinePeriodicity2};
    let r = Real::from;
    let finite = NurbsCurve2::from_homogeneous_controls(
        2,
        vec![
            HomogeneousControl2::new(Real::one(), Real::zero(), Real::one()),
            HomogeneousControl2::new(Real::zero(), Real::one(), Real::zero()),
            HomogeneousControl2::new(-Real::one(), Real::zero(), Real::one()),
        ],
        vec![
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            Real::one(),
            Real::one(),
        ],
        SplinePeriodicity2::NonPeriodic,
    )
    .unwrap();
    let periodic = NurbsCurve2::try_new_periodic(
        2,
        vec![
            curve_point2([r(0), r(0)]),
            curve_point2([r(4), r(0)]),
            curve_point2([r(4), r(4)]),
            curve_point2([r(0), r(4)]),
        ],
        vec![r(1), r(2), r(3), r(4)],
        (0..=4).map(r).collect(),
    )
    .unwrap();
    assert!(finite.affine_control_points().unwrap().is_none());
    for source in [finite, periodic] {
        let mut builder = ArenaModelBuilder::new();
        let id = builder
            .pcurve(Pcurve::new(Curve2::try_from(source.clone()).unwrap()))
            .unwrap();
        let model = builder.finish().unwrap();
        refuse_archive_array::<[Real; 3]>(&model, source.homogeneous_controls().len(), 0);
        refuse_archive_array::<Real>(&model, source.knots().len(), 0);
        #[cfg(feature = "dispatch-trace")]
        check_archive_dispatch(&model, 0, 0, 0);
        let json = model.to_json().unwrap();
        let rebuilt = ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        let Some(CurveGeometry2::Nurbs(restored)) = rebuilt.pcurve(id).unwrap().curve().geometry()
        else {
            panic!("persistence must retain the NURBS carrier");
        };
        assert_eq!(
            restored.homogeneous_controls(),
            source.homogeneous_controls()
        );
        assert_eq!(restored.knots(), source.knots());
        assert_eq!(restored.periodicity(), source.periodicity());
        assert_eq!(restored.parameter_domain(), source.parameter_domain());
        if source.periodicity().is_periodic() {
            assert_eq!(
                restored.point_at_wrapped(&r(5)).unwrap(),
                source.point_at(&r(1)).unwrap()
            );
        }
        assert_eq!(rebuilt.to_json().unwrap(), json);
    }
}

/// Offset the unit semicircle inward by one quarter, then traverse
/// the same support in decreasing source parameter order.
fn reversed_parallel() -> Curve2 {
    use hypercurve::{
        BezierParallel2, BezierParallelSource2, BezierParameter2, BezierParameterRange2,
    };
    Curve2::try_analytic_parallel(
        BezierParallel2::from_source(
            BezierParallelSource2::Rational(semicircle()),
            (Real::one() / Real::from(4)).unwrap(),
        )
        .unwrap(),
        BezierParameterRange2::try_new(
            BezierParameter2::Exact(Real::one()),
            BezierParameter2::Exact(Real::zero()),
        )
        .unwrap(),
    )
    .unwrap()
}

/// The parallel and the restricted first half of its source both need
/// homogeneous storage. Recover their distinct radii and reversed endpoints.
#[test]
fn reversed_planar_sources_retry() {
    let half = (Real::one() / Real::from(2)).unwrap();
    let radius = (Real::from(3) / Real::from(4)).unwrap();
    let range =
        hypercurve::CurveParameterRange2::try_new(Real::zero().into(), half.into()).unwrap();
    let restricted = Curve2::try_from(semicircle())
        .unwrap()
        .restrict_source(range)
        .unwrap()
        .reversed()
        .unwrap();
    let mut builder = ArenaModelBuilder::new();
    let offset = builder.pcurve(Pcurve::new(reversed_parallel())).unwrap();
    let trim = builder.pcurve(Pcurve::new(restricted)).unwrap();
    let model = builder.finish().unwrap();
    for skip in 0..2 {
        refuse_archive_array::<[Real; 3]>(&model, 3, skip);
    }
    #[cfg(feature = "dispatch-trace")]
    check_archive_dispatch(&model, 0, 0, 0);
    let json = model.to_json().unwrap();
    let rebuilt = ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    let offset = rebuilt.pcurve(offset).unwrap().curve();
    let trim = rebuilt.pcurve(trim).unwrap().curve();
    assert!(offset.analytic_parallel().is_some());
    assert!(trim.source_restriction().is_some());
    for (point, x, y) in [
        (offset.start(), -radius.clone(), Real::zero()),
        (offset.end(), radius, Real::zero()),
        (trim.start(), Real::zero(), Real::one()),
        (trim.end(), Real::one(), Real::zero()),
    ] {
        assert!(
            point
                .coincides_with(&CurvePoint2::new(x, y).into())
                .unwrap()
        );
    }
    assert_eq!(rebuilt.to_json().unwrap(), json);
}

/// Retain a quintic-selected chord endpoint on both the rational arc
/// and its parallel. Refusing the source controls must leave the
/// original selection available to replay and evaluate again.
#[test]
fn selected_planar_controls_retry() {
    for source in [Curve2::try_from(semicircle()).unwrap(), reversed_parallel()] {
        let point = source.point_at(&selection::quintic_root().into()).unwrap();
        assert!(point.coordinates().is_none());
        let chord = Curve2::try_line(point.clone(), CurvePoint2::from_values(3, 0).into()).unwrap();
        let mut builder = ArenaModelBuilder::new();
        let id = builder.pcurve(Pcurve::new(chord)).unwrap();
        let model = builder.finish().unwrap();
        refuse_archive_array::<[Real; 3]>(&model, 3, 0);
        #[cfg(feature = "dispatch-trace")]
        check_archive_dispatch(
            &model,
            0,
            0,
            if source.analytic_parallel().is_some() {
                3
            } else {
                0
            },
        );
        let json = model.to_json().unwrap();
        let loaded = ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        let start = loaded.pcurve(id).unwrap().curve().start();
        assert!(start.coordinates().is_none());
        assert!(start.coincides_with(&point).unwrap());
        assert_eq!(loaded.to_json().unwrap(), json);
    }
}

/// Let an unknown vertex index pass decoding and require a typed reference error during model
/// reconstruction.
#[test]
fn raw_import_rejects_invalid_references_during_validation() {
    let (model, _) = builder::cuboid(p(0, 0, 0), p(1, 1, 1)).unwrap();
    let mut raw: serde_json::Value = serde_json::from_str(&model.to_json().unwrap()).unwrap();
    raw["edges"][0]["start"] = serde_json::Value::from(999_u64);
    let json = serde_json::to_string(&raw).unwrap();
    assert!(matches!(
        ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate(),
        Err(PersistenceError::Build(BuildError::InvalidReference { .. }))
    ));
}

/// Admit 512 nested arrays in an ignored field under the default syntax limits. This checks
/// parsing without constructing nested geometry.
#[test]
fn raw_import_handles_deep_untrusted_json_on_a_growing_stack() {
    let mut json = String::from(
        r#"{"version":17,"selection":{"parameters":[],"point_sources":[],"pcurve_sources":[],"polynomial_sources":[]},"vertices":[],"curves":[],"pcurves":[],"surfaces":[],"edges":[],"edge_uses":[],"wires":[],"faces":[],"shells":[],"solids":[],"ignored":"#,
    );
    for _ in 0..512 {
        json.push('[');
    }
    json.push('0');
    for _ in 0..512 {
        json.push(']');
    }
    json.push('}');
    ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
        .expect("deep untrusted JSON must use the growing stack adapter");
}

/// Refuse the enclosed shell index, then recover one cavity and volume
/// 98 for a side-five cube with a side-three void on the same model.
#[test]
fn void_shells_round_trip_through_untrusted_exact_persistence() {
    let outer = [
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(Real::from(5), Real::zero()),
        Point2::new(Real::from(5), Real::from(5)),
        Point2::new(Real::zero(), Real::from(5)),
    ];
    let cavity = ExtrusionVoid {
        profile: vec![
            Point2::new(Real::one(), Real::one()),
            Point2::new(Real::from(4), Real::one()),
            Point2::new(Real::from(4), Real::from(4)),
            Point2::new(Real::one(), Real::from(4)),
        ],
        z_min: Real::one(),
        z_max: Real::from(4),
    };
    let (model, solid) =
        builder::extrude_with_voids(&outer, Real::zero(), Real::from(5), &[cavity]).unwrap();
    #[cfg(feature = "dispatch-trace")]
    check_archive_dispatch(&model, 48, 96, 0);
    refuse_archive_array::<usize>(&model, 1, 0);
    let json = model.to_json().unwrap();
    let rebuilt = ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(rebuilt.solid(solid).unwrap().voids().len(), 1);
    assert_eq!(
        compare_reals(
            &rebuilt.solid_volume(solid).unwrap(),
            &Real::from(98),
            crate::STRICT_PREDICATES
        )
        .value(),
        Some(std::cmp::Ordering::Equal)
    );
    assert_eq!(rebuilt.to_json().unwrap(), json);
}

/// Check kinds, spatial start positions and stable bytes for five spatial carriers, nine
/// surface families and a circular pcurve.
#[test]
fn spatial_primitives_splines_and_surface_families_round_trip() {
    let mut builder = ArenaModelBuilder::new();
    let line = Curve3::line(p(0, 0, 0), p(1, 2, 3)).unwrap();
    let rational = Curve3::rational_bezier(
        vec![p(0, 0, 0), p(1, 2, 0), p(3, 1, 0)],
        vec![Real::one(), Real::from(2), Real::one()],
    )
    .unwrap();
    let nurbs = Curve3::nurbs(
        2,
        vec![p(0, 0, 0), p(1, 2, 0), p(3, 1, 0)],
        vec![Real::one(), Real::from(2), Real::one()],
        vec![
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            Real::one(),
            Real::one(),
        ],
    )
    .unwrap();
    let half_pi = (Real::pi() / Real::from(2)).unwrap();
    let circle = Curve3::circle_arc(
        p(0, 0, 0),
        Vector3::x(),
        Vector3::y(),
        Real::from(2),
        Real::zero(),
        half_pi.clone(),
    )
    .unwrap()
    .reversed()
    .unwrap();
    let ellipse = Curve3::ellipse_arc(
        p(1, 2, 3),
        Vector3::x(),
        Vector3::y(),
        Real::from(3),
        Real::from(2),
        Real::zero(),
        half_pi,
    )
    .unwrap();
    let curves = [line.clone(), rational, nurbs, circle, ellipse];
    for curve in curves {
        builder.curve(curve).unwrap();
    }

    let profile = Curve3::line(p(2, 0, -1), p(3, 0, 1)).unwrap();
    let control_points = vec![vec![p(0, 0, 0), p(1, 0, 0)], vec![p(0, 1, 1), p(1, 1, 1)]];
    let weights = vec![
        vec![Real::one(), Real::from(2)],
        vec![Real::from(3), Real::one()],
    ];
    let knots = vec![Real::zero(), Real::zero(), Real::one(), Real::one()];
    let quarter_pi = (Real::pi() / Real::from(4)).unwrap();
    let surfaces = [
        Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap(),
        Surface::cylinder(
            p(0, 0, 0),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            Real::from(2),
        )
        .unwrap(),
        Surface::sphere(
            p(1, 2, 3),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            Real::from(4),
        )
        .unwrap(),
        Surface::cone(
            p(0, 0, 0),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            quarter_pi,
        )
        .unwrap(),
        Surface::torus(
            p(0, 0, 0),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            Real::from(5),
            Real::from(2),
        )
        .unwrap(),
        Surface::extrusion(profile.clone(), Vector3::z()).unwrap(),
        Surface::revolution(profile, p(0, 0, 0), Vector3::z()).unwrap(),
        Surface::rational_bezier(control_points.clone(), weights.clone()).unwrap(),
        Surface::nurbs(1, 1, control_points, weights, knots.clone(), knots).unwrap(),
    ];
    for surface in surfaces {
        builder.surface(surface).unwrap();
    }
    let arc = CircularArc2::try_from_center(
        CurvePoint2::new(Real::one(), Real::zero()),
        CurvePoint2::new(Real::zero(), Real::one()),
        CurvePoint2::new(Real::zero(), Real::zero()),
        false,
    )
    .unwrap();
    builder
        .pcurve(Pcurve::new(Curve2::try_from(arc).unwrap()))
        .unwrap();

    let model = builder.finish().unwrap();
    let json = model.to_json().unwrap();
    let rebuilt = ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(rebuilt.counts(), model.counts());
    assert_eq!(
        rebuilt
            .curves()
            .map(|(_, curve)| curve.kind())
            .collect::<Vec<_>>(),
        model
            .curves()
            .map(|(_, curve)| curve.kind())
            .collect::<Vec<_>>()
    );
    assert_eq!(
        rebuilt
            .surfaces()
            .map(|(_, surface)| surface.kind())
            .collect::<Vec<_>>(),
        model
            .surfaces()
            .map(|(_, surface)| surface.kind())
            .collect::<Vec<_>>()
    );
    for ((_, original), (_, decoded)) in model.curves().zip(rebuilt.curves()) {
        assert_eq!(
            point3_equal(
                &original
                    .evaluate_real(original.domain().represented_start().unwrap())
                    .unwrap(),
                &decoded
                    .evaluate_real(decoded.domain().represented_start().unwrap())
                    .unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(true)
        );
    }
    assert_eq!(rebuilt.to_json().unwrap(), json);
}

/// Reject a zero angular traversal sign on an archived spatial circle as an invalid parameter
/// domain.
#[test]
fn raw_import_revalidates_nonplanar_geometry_fields() {
    let mut builder = ArenaModelBuilder::new();
    builder
        .curve(
            Curve3::circle_arc(
                p(0, 0, 0),
                Vector3::x(),
                Vector3::y(),
                Real::one(),
                Real::zero(),
                Real::pi(),
            )
            .unwrap(),
        )
        .unwrap();
    let model = builder.finish().unwrap();
    let mut raw: serde_json::Value = serde_json::from_str(&model.to_json().unwrap()).unwrap();
    raw["curves"][0]["EllipseArc"]["direction"] = serde_json::Value::from(0);
    let json = serde_json::to_string(&raw).unwrap();
    assert!(matches!(
        ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate(),
        Err(PersistenceError::Build(BuildError::Geometry(
            GeometryError::InvalidParameterDomain
        )))
    ));
}

/// Recognize unsupported versions 14, 16 and 8 even when the rest of the model record is
/// absent.
#[test]
fn format_envelope_rejects_old_versions_before_decoding_their_schema() {
    assert!(matches!(
        ImportedModel::from_json(r#"{"version":14}"#, &crate::ArchiveLimits::default()),
        Err(PersistenceError::UnsupportedVersion(14))
    ));
    // Version 17 adds selected points on chord parameter domains; version-16 readers and archives
    // are not adapted.
    assert!(matches!(
        ImportedModel::from_json(r#"{"version":16}"#, &crate::ArchiveLimits::default()),
        Err(PersistenceError::UnsupportedVersion(16))
    ));
    assert!(matches!(
        ImportedModel::from_json(r#"{"version":8}"#, &crate::ArchiveLimits::default()),
        Err(PersistenceError::UnsupportedVersion(8))
    ));
}

/// Require the archive encoder to discard its partial record on a denied
/// allocation and retain the exact numeric cause through the build error.
pub(super) fn refuse_archive_array<T>(model: &ArenaModel, count: usize, skip: usize) {
    let error = crate::reservation::with_refused_layout::<T, _>(Some(count), skip, || {
        model.to_raw().unwrap_err()
    });
    assert_eq!(
        error,
        PersistenceError::Build(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    );
}

/// Check both policies against the exact comparison count and the
/// number of constructors for each of zero and one. Bare nets need
/// neither. The diagonal contributes two of each constant, and each
/// full line edge compares both bounds and builds four of each.
/// Selected parallel images can also inspect zero scales during export.
#[cfg(feature = "dispatch-trace")]
pub(super) fn check_archive_dispatch(
    model: &ArenaModel,
    comparisons: u64,
    constants: u64,
    zero_scales: u64,
) {
    use hyperreal::dispatch_trace as trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        hypercurve::evaluate_under(policy, || {
            trace::reset();
            trace::with_recording(|| model.to_raw()).unwrap();
            let snapshot = trace::take_trace();
            assert_eq!(
                snapshot.path_count("hyperlimit", "compare_reals", "exact-rational"),
                comparisons
            );
            assert_eq!(
                snapshot.path_count("real", "constructor", "zero"),
                constants
            );
            assert_eq!(snapshot.path_count("real", "constructor", "one"), constants);
            assert_eq!(
                snapshot.path_count("real", "zero_status", "zero-scale"),
                zero_scales
            );
            assert_eq!(
                snapshot.dispatch.len(),
                usize::from(comparisons != 0)
                    + 2 * usize::from(constants != 0)
                    + usize::from(zero_scales != 0)
            );
        })
        .certified()
        .unwrap();
    }
}

/// Write a weighted quadratic and its reparameterization both directly and
/// as sweep profiles. The control at (5, 3, 0) has twice the endpoint
/// weight, so the midpoint of the represented arc is (5, 2, 0).
#[test]
fn spline_archive_storage_retry() {
    let mut builder = ArenaModelBuilder::new();
    let controls = || vec![p(2, 0, 0), p(5, 3, 0), p(8, 0, 0)];
    let weights = || [1, 2, 1].map(Real::from).to_vec();
    let bezier = Curve3::rational_bezier(controls(), weights()).unwrap();
    let nurbs = Curve3::nurbs(
        2,
        controls(),
        weights(),
        [2, 2, 2, 6, 6, 6].map(Real::from).to_vec(),
    )
    .unwrap();
    let a = builder.curve(bezier.clone()).unwrap();
    let b = builder.curve(nurbs.clone()).unwrap();
    let mut transform = crate::Matrix4::identity();
    transform.0[0][3] = Real::from(4);
    let affine = Curve3::affine_image(nurbs, transform).unwrap();
    let sweep = builder
        .surface(Surface::extrusion(affine, Vector3::z()).unwrap())
        .unwrap();
    let turn = builder
        .surface(Surface::revolution(bezier, Point3::origin(), Vector3::z()).unwrap())
        .unwrap();
    let model = builder.finish().unwrap();
    #[cfg(feature = "dispatch-trace")]
    check_archive_dispatch(&model, 0, 0, 0);
    refuse_archive_array::<RawCurve3>(&model, 2, 0);
    refuse_archive_array::<RawSurface>(&model, 2, 0);
    for skip in 0..4 {
        refuse_archive_array::<[Real; 3]>(&model, 3, skip);
        refuse_archive_array::<Real>(&model, 3, skip);
    }
    for skip in 0..2 {
        refuse_archive_array::<Real>(&model, 6, skip);
    }
    let archive = model.to_raw().unwrap();
    let json = archive.to_json().unwrap();
    let loaded = archive.validate().unwrap();
    let half = (Real::one() / Real::from(2)).unwrap();
    assert_eq!(
        loaded.curve(a).unwrap().evaluate_real(&half).unwrap(),
        p(5, 2, 0)
    );
    assert_eq!(
        loaded.curve(b).unwrap().evaluate_real(&4.into()).unwrap(),
        p(5, 2, 0)
    );
    assert_eq!(
        loaded
            .surface(sweep)
            .unwrap()
            .evaluate_real(&Point2::new(4.into(), 7.into()))
            .unwrap(),
        p(9, 2, 7)
    );
    assert_eq!(
        loaded
            .surface(turn)
            .unwrap()
            .evaluate_real(&Point2::new(Real::zero(), half))
            .unwrap(),
        p(5, 2, 0)
    );
    assert_eq!(loaded.to_json().unwrap(), json);
}

/// Refuse the second row and each outer array, including an inline patch
/// under a tensor image. Distinct u and v knots detect swapped axes.
#[test]
fn tensor_archive_storage_retry() {
    let mut builder = ArenaModelBuilder::new();
    let controls = || {
        vec![
            vec![p(0, 0, 0), p(2, 0, 0), p(4, 0, 0)],
            vec![p(0, 4, 0), p(2, 4, 4), p(4, 4, 0)],
        ]
    };
    let weights = || vec![vec![Real::one(); 3]; 2];
    let patch = Surface::rational_bezier(controls(), weights()).unwrap();
    let a = builder.surface(patch.clone()).unwrap();
    let b = builder
        .surface(
            Surface::nurbs(
                2,
                1,
                controls(),
                weights(),
                [2, 2, 2, 6, 6, 6].map(Real::from).to_vec(),
                [5, 5, 9, 9].map(Real::from).to_vec(),
            )
            .unwrap(),
        )
        .unwrap();
    let diagonal = LineSeg2::try_new(
        CurvePoint2::from_values(0, 0),
        CurvePoint2::from_values(1, 1),
    )
    .unwrap();
    let image = builder
        .curve(Curve3::tensor_image(patch, diagonal.try_into().unwrap()).unwrap())
        .unwrap();
    let model = builder.finish().unwrap();
    #[cfg(feature = "dispatch-trace")]
    check_archive_dispatch(&model, 0, 2, 0);
    for skip in 0..3 {
        refuse_archive_array::<Vec<[Real; 3]>>(&model, 2, skip);
        refuse_archive_array::<Vec<Real>>(&model, 2, skip);
        refuse_archive_array::<[Real; 3]>(&model, 3, 2 * skip + 1);
        refuse_archive_array::<Real>(&model, 3, 2 * skip + 1);
    }
    refuse_archive_array::<Real>(&model, 6, 0);
    refuse_archive_array::<Real>(&model, 4, 0);
    let json = model.to_json().unwrap();
    let loaded = ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    let half = (Real::one() / Real::from(2)).unwrap();
    let center = Point2::new(half.clone(), half.clone());
    let expected = p(2, 2, 1);
    assert_eq!(
        loaded.surface(a).unwrap().evaluate_real(&center).unwrap(),
        expected
    );
    assert_eq!(
        loaded
            .surface(b)
            .unwrap()
            .evaluate_real(&Point2::new(4.into(), 7.into()))
            .unwrap(),
        expected
    );
    assert_eq!(
        loaded.curve(image).unwrap().evaluate_real(&half).unwrap(),
        expected
    );
    assert_eq!(loaded.to_json().unwrap(), json);
}

/// Refuse every arena table, both endpoint staging arrays and each
/// boundary list. A retry must recover the original bytes and unit cube.
#[test]
fn save_table_retry() {
    let (model, solid) = builder::cuboid(p(0, 0, 0), p(1, 1, 1)).unwrap();
    let json = model.to_json().unwrap();
    #[cfg(feature = "dispatch-trace")]
    check_archive_dispatch(&model, 24, 48, 0);
    refuse_archive_array::<RawVertex>(&model, 8, 0);
    refuse_archive_array::<RawCurve3>(&model, 12, 0);
    refuse_archive_array::<bool>(&model, 8, 0);
    refuse_archive_array::<RawPcurve>(&model, 24, 0);
    refuse_archive_array::<usize>(&model, 24, 0);
    refuse_archive_array::<RawSurface>(&model, 6, 0);
    refuse_archive_array::<RawEdge>(&model, 12, 0);
    refuse_archive_array::<RawEdgeUse>(&model, 24, 0);
    refuse_archive_array::<RawWire>(&model, 6, 0);
    for wire in 0..6 {
        refuse_archive_array::<usize>(&model, 4, wire);
    }
    refuse_archive_array::<RawFace>(&model, 6, 0);
    refuse_archive_array::<Vec<usize>>(&model, 1, 0);
    refuse_archive_array::<usize>(&model, 6, 0);
    refuse_archive_array::<RawSolid>(&model, 1, 0);
    let saved = model.to_raw().unwrap();
    assert_eq!(saved.to_json().unwrap(), json);
    let loaded = saved.validate().unwrap();
    assert_eq!(loaded.counts(), model.counts());
    assert_eq!(loaded.solid_volume(solid).unwrap(), Real::one());
    assert_eq!(loaded.to_json().unwrap(), json);
}

/// Deny each cap's two inner wire IDs independently. Both through-holes
/// must survive retry and remove (4 + 9) × 2 from the volume.
#[test]
fn save_inner_wires_retry() {
    let square = |lo, hi| {
        [(lo, lo), (hi, lo), (hi, hi), (lo, hi)]
            .map(|(x, y)| Point2::new(Real::from(x), Real::from(y)))
            .to_vec()
    };
    let (model, solid) = builder::extrude_region(
        &square(0, 10),
        &[square(1, 3), square(5, 8)],
        Real::from(-1),
        Real::one(),
    )
    .unwrap();
    #[cfg(feature = "dispatch-trace")]
    check_archive_dispatch(&model, 72, 144, 0);
    for cap in 0..2 {
        refuse_archive_array::<usize>(&model, 2, cap);
    }
    let json = model.to_json().unwrap();
    let loaded = ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(
        loaded.faces().filter(|(_, f)| f.inner().len() == 2).count(),
        2
    );
    assert_eq!(loaded.solid_volume(solid).unwrap(), Real::from(174));
    assert_eq!(loaded.to_json().unwrap(), json);
}

/// A refusal while staging model curves or decoding a topology list must
/// keep the numeric cause. Reload the same bytes and recover unit volume.
#[test]
fn reload_table_retry() {
    let (model, solid) = builder::cuboid(p(0, 0, 0), p(1, 1, 1)).unwrap();
    let json = model.to_json().unwrap();
    let read = || ImportedModel::from_json(&json, &crate::ArchiveLimits::default()).unwrap();
    let denied = || read().validate().err();
    for error in [
        crate::reservation::with_refused_layout::<Curve3, _>(Some(12), 0, denied),
        crate::reservation::with_refused_layout::<EdgeUseId, _>(Some(4), 0, denied),
        crate::reservation::with_refused_layout::<FaceId, _>(Some(6), 0, denied),
    ] {
        assert_eq!(
            error,
            Some(PersistenceError::from(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
    }
    let loaded = read().validate().unwrap();
    assert_eq!(loaded.solid_volume(solid).unwrap(), Real::one());
    assert_eq!(loaded.to_json().unwrap(), json);
}

/// Both profile validations must run before the sweep frame check.
/// The native weights and knots can move through both without copying.
#[test]
fn reload_sweep_storage() {
    let mut builder = ArenaModelBuilder::new();
    let controls = || vec![p(2, 0, 0), p(6, 0, 4)];
    let weights = || vec![Real::one(), Real::from(3)];
    let bezier = Curve3::rational_bezier(controls(), weights()).unwrap();
    let spline = Curve3::nurbs(
        1,
        controls(),
        weights(),
        [2, 2, 6, 6].map(Real::from).into(),
    )
    .unwrap();
    let wall = builder
        .surface(Surface::extrusion(bezier, Vector3::y()).unwrap())
        .unwrap();
    let turn = builder
        .surface(Surface::revolution(spline, Point3::origin(), Vector3::z()).unwrap())
        .unwrap();
    let model = builder.finish().unwrap();
    let raw = model.to_raw().unwrap();
    let json = raw.to_json().unwrap();
    let [
        RawSurface::Extrusion { profile: a, .. },
        RawSurface::Revolution { profile: b, .. },
    ] = raw.data.surfaces.as_slice()
    else {
        panic!("missing sweeps")
    };
    let RawCurve3::RationalBezier { weights: first, .. } = a.as_ref() else {
        unreachable!()
    };
    let RawCurve3::Nurbs {
        weights: second,
        knots,
        ..
    } = b.as_ref()
    else {
        unreachable!()
    };
    let storage = [first.as_ptr(), second.as_ptr(), knots.as_ptr()];
    let mut invalid = raw.clone();
    let RawSurface::Revolution { profile, axis, .. } = &mut invalid.data.surfaces[1] else {
        unreachable!()
    };
    *axis = [0, 0, 0].map(Real::from);
    let RawCurve3::Nurbs { weights, .. } = profile.as_mut() else {
        unreachable!()
    };
    weights[0] = Real::zero();
    assert_eq!(
        invalid.validate().unwrap_err(),
        PersistenceError::from(GeometryError::InvalidWeight)
    );
    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace as trace;
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            hypercurve::evaluate_under(policy, || {
                let input = raw.clone();
                trace::reset();
                trace::with_recording(|| input.validate()).unwrap();
                let snapshot = trace::take_trace();
                assert_eq!(
                    snapshot.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    28
                );
                assert_eq!(snapshot.operation_count("hyperlimit", "compare_reals"), 28);
            })
            .certified()
            .unwrap();
        }
    }
    let loaded = raw.validate().unwrap();
    let wall = loaded.surface(wall).unwrap();
    let turn = loaded.surface(turn).unwrap();
    assert_eq!(
        wall.evaluate_real(&Point2::new(
            (Real::one() / Real::from(2)).unwrap(),
            7.into()
        ))
        .unwrap(),
        p(5, 7, 3)
    );
    assert_eq!(
        turn.evaluate_real(&Point2::new(0.into(), 4.into()))
            .unwrap(),
        p(5, 0, 3)
    );
    assert_eq!(loaded.to_json().unwrap(), json);
    let SurfaceGeometry::Extrusion(wall) = wall.geometry() else {
        unreachable!()
    };
    let SurfaceGeometry::Revolution(turn) = turn.geometry() else {
        unreachable!()
    };
    // Exporting a shared profile must leave the retained surface usable.
    let shared = Curve3::from_exact_data(turn.profile.clone().into_exact_data().unwrap()).unwrap();
    assert_eq!(shared.evaluate_real(&4.into()).unwrap(), p(5, 0, 3));
    assert_eq!(loaded.to_json().unwrap(), json);
    let CurveGeometry3::RationalBezier(first) = wall.profile.geometry() else {
        unreachable!()
    };
    let CurveGeometry3::Nurbs(second) = turn.profile.geometry() else {
        unreachable!()
    };
    assert_eq!(
        [
            first.weights.as_ptr(),
            second.weights.as_ptr(),
            second.knots.as_ptr()
        ],
        storage
    );
}

/// Spare capacity from a growing JSON array must not survive both
/// validations. Refuse each replacement independently, then reload a
/// clamped NURBS with five controls and seven knots.
#[test]
fn reload_spare_capacity_retry() {
    let mut builder = ArenaModelBuilder::new();
    let curve = Curve3::nurbs(
        1,
        (0..5).map(|i| p(1 + i, 0, i)).collect(),
        vec![Real::one(); 5],
        [0, 0, 1, 2, 3, 4, 4].map(Real::from).into(),
    )
    .unwrap();
    let id = builder
        .surface(Surface::extrusion(curve, Vector3::y()).unwrap())
        .unwrap();
    let json = builder.finish().unwrap().to_json().unwrap();
    let read = || {
        let mut raw = ImportedModel::from_json(&json, &crate::ArchiveLimits::default()).unwrap();
        let RawSurface::Extrusion { profile, .. } = &mut raw.data.surfaces[0] else {
            unreachable!()
        };
        let RawCurve3::Nurbs {
            control_points,
            weights,
            knots,
            ..
        } = profile.as_mut()
        else {
            unreachable!()
        };
        control_points.reserve(8);
        weights.reserve(8);
        knots.reserve(8);
        raw
    };
    let denied = || read().validate().err();
    for error in [
        crate::reservation::with_refused_layout::<Point3, _>(Some(5), 0, denied),
        crate::reservation::with_refused_layout::<Real, _>(Some(5), 0, denied),
        crate::reservation::with_refused_layout::<Real, _>(Some(7), 0, denied),
    ] {
        assert_eq!(
            error,
            Some(PersistenceError::from(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
    }
    let loaded = read().validate().unwrap();
    let wall = loaded.surface(id).unwrap();
    assert_eq!(
        wall.evaluate_real(&Point2::new(2.into(), 7.into()))
            .unwrap(),
        p(3, 7, 2)
    );
    let SurfaceGeometry::Extrusion(wall) = wall.geometry() else {
        unreachable!()
    };
    let CurveGeometry3::Nurbs(profile) = wall.profile.geometry() else {
        unreachable!()
    };
    assert_eq!(
        [
            profile.control_points.capacity(),
            profile.weights.capacity(),
            profile.knots.capacity()
        ],
        [5, 5, 7]
    );
    assert_eq!(loaded.to_json().unwrap(), json);
}
