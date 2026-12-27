//! Sweep progress, frame area and shared chart coverage during construction and replay.

use super::*;
use crate::geometry::{SweepProgress, certified_straight_sweep_image, certified_sweep_progress};
use crate::reservation::with_refused_layout;

/// On the z axis the heights `[0,13,1,14]` give the positive speed
/// 150(t−1/2)² + 3/2. The control dip requires a Sturm check. Refuse
/// the height, binomial, derivative and ascending power arrays in turn.
#[test]
fn sweep_storage_progress() {
    let controls = [0, 13, 1, 14].map(|z| p(0, 0, z));
    let weights = [r(1), r(1), r(1), r(1)];
    let run = || certified_sweep_progress(&controls, &weights, &Vector3::z());
    for (count, skip) in [(4, 0), (3, 0), (4, 1), (6, 0), (6, 1)] {
        assert_eq!(
            with_refused_layout::<Real, _>(Some(count), skip, run),
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(run().unwrap(), Some(SweepProgress::Monotone));
    }
    let backwards = [0, 12, -1, 11].map(|z| p(0, 0, z));
    assert_eq!(
        certified_sweep_progress(&backwards, &weights, &Vector3::z()).unwrap(),
        None
    );
    assert_eq!(
        certified_straight_sweep_image(&backwards, &weights, &Vector3::z()).unwrap(),
        None
    );
}

/// A stationary midpoint rules out regular progress but preserves a
/// straight, one-to-one image. Retry must return the original normalized
/// control values even when the source starts above the origin.
#[test]
fn sweep_storage_stationary() {
    let controls = [3, 8, 3, 8].map(|z| p(0, 0, z));
    let weights = [r(1), r(1), r(1), r(1)];
    let run = || certified_straight_sweep_image(&controls, &weights, &Vector3::z());
    assert_eq!(
        certified_sweep_progress(&controls, &weights, &Vector3::z()).unwrap(),
        None
    );
    for (count, skip) in [(4, 0), (3, 0), (4, 1), (6, 0), (6, 1)] {
        assert_eq!(
            with_refused_layout::<Real, _>(Some(count), skip, run),
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(run().unwrap().unwrap(), [r(0), r(1), r(0), r(1)]);
    }
}

/// Sweep a unit square along a translated cubic with a dipping height
/// polygon. The area stays one at every height between zero and fourteen.
fn dipping_sweep() -> Result<BodySet, ConstructionError> {
    let path = Curve3::rational_bezier(
        vec![p(0, 0, 0), p(1, 0, 13), p(-1, 0, 1), p(0, 0, 14)],
        vec![r(1); 4],
    )?;
    builder::sweep_curve(
        &[p2(0, 0), p2(1, 0), p2(1, 1), p2(0, 1)],
        Vector3::x(),
        Vector3::y(),
        path,
    )
}

/// A refused degree-six frame product or degree-five power conversion
/// prevents publication. On retry the exact closed body survives replay.
#[test]
fn sweep_storage_construction() {
    #[cfg(feature = "dispatch-trace")]
    check_shell_dispatch(dipping_sweep, 2017, 0, None, Some(964));
    for (count, skip) in [(7, 0), (6, 0), (6, 1)] {
        check_shell(
            retry_buffer::<Real, _>(count, skip, dipping_sweep),
            6,
            0,
            r(14),
        );
    }
}

/// Refuse the reconstructed section determinant while validating an archive.
/// A missing certificate must not be substituted for the original storage error.
#[test]
fn sweep_storage_replay() {
    let archive = dipping_sweep().unwrap().model().to_json().unwrap();
    let replay = || {
        crate::RawModel::from_json(&archive, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
    };
    let exhausted = crate::PersistenceError::Build(BuildError::Geometry(GeometryError::Numeric(
        hyperreal::Problem::Exhausted,
    )));
    for error in [
        with_refused_layout::<Real, _>(Some(7), 0, replay).unwrap_err(),
        with_refused_layout::<Vector3, _>(Some(4), 0, replay).unwrap_err(),
        with_refused_layout::<Vector3, _>(Some(4), 1, replay).unwrap_err(),
    ] {
        assert_eq!(error, exhausted);
    }
    let restored = replay().unwrap();
    assert_eq!(restored.to_json().unwrap(), archive);
    assert_eq!(restored.solids().next().unwrap().volume().unwrap(), r(14));
}

/// Refuse the last wall's control and weight grids. A straight path
/// with a stationary midpoint instead stores two directed pcurves.
#[test]
fn sweep_storage_walls() {
    check_shell(
        retry_buffer::<Vec<Point3>, _>(4, 3, dipping_sweep),
        6,
        0,
        r(14),
    );
    check_shell(
        retry_buffer::<Vec<Real>, _>(4, 3, dipping_sweep),
        6,
        0,
        r(14),
    );
    let stationary = || {
        let path =
            Curve3::rational_bezier([3, 8, 3, 8].map(|z| p(0, 0, z)).to_vec(), vec![r(1); 4])?;
        builder::sweep_curve(
            &[p2(0, 0), p2(1, 0), p2(1, 1), p2(0, 1)],
            Vector3::x(),
            Vector3::y(),
            path,
        )
    };
    #[cfg(feature = "dispatch-trace")]
    check_shell_dispatch(stationary, 1084, 0, None, Some(1130));
    for skip in [0, 1] {
        check_shell(
            retry_buffer::<CurvePoint2, _>(4, skip, stationary),
            6,
            0,
            r(5),
        );
    }
}

/// Losing the curve-to-edge grouping during solid admission must stop
/// replay, even if the shell could also match a simpler sweep family.
#[test]
fn sweep_storage_chain_replay() {
    let archive = dipping_sweep().unwrap().model().to_json().unwrap();
    let replay = || {
        crate::RawModel::from_json(&archive, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
    };
    assert_eq!(
        with_refused_reservation::<(crate::EdgeId, Real, Real), _>(0, replay).unwrap_err(),
        crate::PersistenceError::Build(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    );
    let restored = replay().unwrap();
    assert_eq!(restored.to_json().unwrap(), archive);
    assert_eq!(restored.solids().next().unwrap().volume().unwrap(), r(14));
}

/// The native cylinder also uses the four-side proof. Refuse a pcurve
/// table, side chain, coordinate box and grid rectangle separately.
/// Reloading a fresh copy must recover the radius-two, height-four solid.
#[test]
fn sweep_storage_cylinder_replay() {
    let run = || builder::cylinder(r(2), r(4));
    #[cfg(feature = "dispatch-trace")]
    check_shell_dispatch(run, 914, 676, Some(265), Some(381));
    let archive = run().unwrap().model().to_json().unwrap();
    let replay = || {
        crate::RawModel::from_json(&archive, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
    };
    for error in [
        with_refused_reservation::<hypercurve::LineSeg2, _>(0, replay).unwrap_err(),
        with_refused_reservation::<(&Real, &Real), _>(0, replay).unwrap_err(),
        with_refused_reservation::<[Real; 4], _>(0, replay).unwrap_err(),
        with_refused_reservation::<[usize; 4], _>(0, replay).unwrap_err(),
    ] {
        assert_eq!(
            error,
            crate::PersistenceError::Build(BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
    }
    let restored = replay().unwrap();
    assert_eq!(restored.to_json().unwrap(), archive);
    let volume = restored.solids().next().unwrap().volume().unwrap();
    assert_eq!(
        hyperlimit::compare_reals(&volume, &(r(16) * Real::pi()), crate::STRICT_PREDICATES).value(),
        Some(std::cmp::Ordering::Equal)
    );
}
