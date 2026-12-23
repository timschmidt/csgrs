//! Verify refusal and exact recovery of common-chart sweep Booleans.

use super::*;
use crate::reservation::with_refused_layout;
use crate::{BuildError, Point2};

/// Corners of an axis-aligned integer square in positive order.
fn square(a: i32, b: i32) -> [Point2; 4] {
    [(a, a), (b, a), (b, b), (a, b)].map(|(x, y)| Point2::new(x.into(), y.into()))
}

/// The same caps can bound different paths. Matching exterior motion
/// and equal area can also hide a displaced bore.
#[test]
fn shared_cap_sweep_requires_motion_and_all_holes() {
    let sweep = |bow: i32, hole: i32| {
        let path = Curve3::rational_bezier(
            vec![
                Point3::origin(),
                Point3::new(bow.into(), 0.into(), 1.into()),
                Point3::new(0.into(), 0.into(), 2.into()),
            ],
            vec![Real::one(); 3],
        )
        .unwrap();
        crate::construction::sweep_curve_region(
            &square(0, 5),
            &[square(hole, hole + 1).to_vec()],
            Vector3::x(),
            Vector3::y(),
            path,
        )
        .unwrap()
    };
    let (model, id) = sweep(1, 1);
    for (other, other_id) in [sweep(-1, 1), sweep(1, 3)] {
        assert!(
            sweep_interval_boolean(&model, id, &other, other_id, BooleanOp::Difference)
                .unwrap()
                .is_none()
        );
    }
    let (copy, copy_id) = sweep(1, 1);
    assert!(matches!(
        sweep_interval_boolean(&model, id, &copy, copy_id, BooleanOp::Difference).unwrap(),
        Some(ArenaBooleanResult::Empty)
    ));
}

/// A 5 × 5 section with two unit holes. The origin moves along
/// x = 2t(1−t), z = 4t. Each unit of height encloses volume 23.
fn perforated() -> (ArenaModel, SolidId) {
    let path = Curve3::rational_bezier(
        vec![
            Point3::origin(),
            Point3::new(1.into(), 0.into(), 2.into()),
            Point3::new(0.into(), 0.into(), 4.into()),
        ],
        vec![Real::one(); 3],
    )
    .unwrap();
    crate::construction::sweep_curve_region(
        &square(0, 5),
        &[square(1, 2).to_vec(), square(3, 4).to_vec()],
        Vector3::x(),
        Vector3::y(),
        path,
    )
    .unwrap()
}

/// Reconstruct exactly the central half of a sweep on its original wall chart.
fn middle(model: &ArenaModel, id: SolidId) -> Result<(ArenaModel, SolidId), ConstructionError> {
    let source = model
        .sweep_wall(id)
        .unwrap()
        .iso_curve(crate::SurfaceIsoAxis::V, &Real::zero())?;
    let section = model.translation_section(id, &source)?.unwrap();
    let quarter = (Real::one() / Real::from(4)).unwrap();
    crate::construction::sweep_translation_interval(
        &section,
        &source,
        quarter.clone(),
        Real::one() - quarter,
    )
}

/// Refuse the comparison rings and unmatched-hole list. The next
/// difference must return both ends in increasing source parameter order.
#[test]
fn clipped_sweep_section_retry() {
    let (full, id) = perforated();
    let (cut, other) = middle(&full, id).unwrap();
    let run = || sweep_interval_boolean(&full, id, &cut, other, BooleanOp::Difference);
    let before = (full.to_json().unwrap(), cut.to_json().unwrap());
    for error in [
        with_refused_layout::<Vec<Vector3>, _>(Some(2), 0, run).unwrap_err(),
        with_refused_layout::<Vector3, _>(Some(4), 0, run).unwrap_err(),
        with_refused_layout::<Vector3, _>(Some(4), 5, run).unwrap_err(),
    ] {
        assert!(matches!(
            error,
            BooleanError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        ));
    }
    assert_eq!((full.to_json().unwrap(), cut.to_json().unwrap()), before);
    let Some(ArenaBooleanResult::Solids { model, solids }) = run().unwrap() else {
        panic!("expected separated ends")
    };
    assert_eq!(solids.len(), 2);
    for (i, solid) in solids.iter().copied().enumerate() {
        assert_eq!(model.solid_volume(solid).unwrap(), Real::from(23));
        let z = (Real::from([1, 7][i]) / Real::from(2)).unwrap();
        assert_eq!(
            model
                .classify_point(solid, &Point3::new(3.into(), 1.into(), z))
                .unwrap(),
            SolidPointLocation::Inside
        );
    }
    assert!(matches!(
        sweep_interval_boolean(&model, solids[0], &model, solids[1], BooleanOp::Union).unwrap(),
        Some(ArenaBooleanResult::Solids { solids, .. }) if solids.len() == 2
    ));
}

/// Both full and trimmed controls are needed. Recover the same chart
/// and through-holes on a fresh native validation after the refusals.
#[test]
fn clipped_sweep_rebuild_retry() {
    let (full, id) = perforated();
    let run = || middle(&full, id);
    for error in [
        with_refused_layout::<Vec<Point2>, _>(Some(2), 0, run).unwrap_err(),
        with_refused_layout::<Point2, _>(Some(4), 2, run).unwrap_err(),
        with_refused_layout::<Point3, _>(Some(3), 0, run).unwrap_err(),
        with_refused_layout::<Point3, _>(Some(3), 1, run).unwrap_err(),
        with_refused_layout::<Point3, _>(Some(3), 2, run).unwrap_err(),
        with_refused_layout::<Point3, _>(Some(3), 3, run).unwrap_err(),
        with_refused_layout::<Real, _>(Some(3), 1, run).unwrap_err(),
        with_refused_layout::<Real, _>(Some(3), 3, run).unwrap_err(),
        with_refused_layout::<Vector3, _>(Some(3), 0, run).unwrap_err(),
        with_refused_layout::<Vector3, _>(Some(3), 1, run).unwrap_err(),
    ] {
        assert_eq!(
            error,
            ConstructionError::Build(BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
    }
    let (model, solid) = run().unwrap();
    assert_eq!(model.solid_volume(solid).unwrap(), Real::from(46));
    let json = model.to_json().unwrap();
    let copy = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(copy.to_json().unwrap(), json);
    assert!(matches!(
        sweep_interval_boolean(&model, solid, &copy, solid, BooleanOp::Difference).unwrap(),
        Some(ArenaBooleanResult::Empty)
    ));
}

/// Publish a replayed operand and cut it with a slab to obtain the
/// shared source chart through the public face partition route.
fn clipped_operands() -> (crate::BodySet, crate::BodySet) {
    let bytes = perforated().0.to_json().unwrap();
    let model = crate::RawModel::from_json(&bytes, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    let full = crate::BodySet::from_solid(model.solids().next().unwrap());
    let slab = crate::builder::cuboid(
        Point3::new((-2).into(), (-2).into(), 1.into()),
        Point3::new(8.into(), 8.into(), 3.into()),
    )
    .unwrap();
    let cut = crate::boolean::intersection(&full, &slab).unwrap();
    (full, cut)
}

/// Fail on the hole array for each reconstructed interval in turn.
/// Even after building the lower end the public API must reject the
/// entire difference. A fresh attempt must rejoin to the original set.
#[test]
fn clipped_sweep_public_retry() {
    let (full, cut) = clipped_operands();
    let run = || crate::boolean::difference(&full, &cut);
    for skip in [0, 1] {
        assert!(matches!(
            with_refused_layout::<Vec<Point2>, _>(Some(2), skip, run),
            Err(BooleanError::Construction(ConstructionError::Build(
                BuildError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            )))
        ));
    }
    let ends = run().unwrap();
    assert_eq!(ends.len(), 2);
    let joined = crate::boolean::union(&ends, &cut).unwrap();
    assert!(
        crate::boolean::symmetric_difference(&joined, &full)
            .unwrap()
            .is_empty()
    );
}

/// Pin public interval operations against the warmed pre-change dispatch
/// traces. Include a split, a positive gap, touching ends and a proper
/// overlap, then test the same component assembly on three other families.
#[cfg(feature = "dispatch-trace")]
#[test]
fn clipped_sweep_interval_dispatch() {
    use crate::{BodySet, Matrix4, boolean, builder};
    use hypercurve::PredicatePolicy;
    use hyperreal::dispatch_trace;

    let check = |a: &BodySet, b: &BodySet, operation, rational, certified, ones| {
        let run = || boolean::boolean(a, b, operation).unwrap();
        let warm = run();
        dispatch_trace::reset();
        let result = dispatch_trace::with_recording(run);
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            rational
        );
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
            certified
        );
        assert_eq!(trace.path_count("real", "constructor", "one"), ones);
        assert_eq!(
            warm.model().to_json().unwrap(),
            result.model().to_json().unwrap()
        );
        result
    };
    let shift = |body: BodySet| {
        body.transformed(&Matrix4::affine_translation([0.into(), 0.into(), 1.into()]))
            .unwrap()
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy, || {
            use BooleanOperation::{Difference, Intersection, Union};
            let (full, cut) = clipped_operands();
            let ends = check(&full, &cut, Difference, 19500, 0, 7775);
            let mut pieces = ends.bodies().map(BodySet::from_solid);
            let a = pieces.next().unwrap();
            let b = pieces.next().unwrap();
            let low = check(&a, &cut, Union, 9542, 0, 3798);
            let high = boolean::union(&cut, &b).unwrap();
            check(&a, &b, Union, 2218, 0, 269);
            check(&low, &high, Intersection, 11375, 0, 5194);

            let slab = |bottom: i32, top: i32| {
                builder::cuboid(
                    Point3::new(0.into(), 0.into(), bottom.into()),
                    Point3::new(2.into(), 2.into(), top.into()),
                )
                .unwrap()
            };
            check(&slab(0, 5), &slab(1, 3), Difference, 12911, 0, 15350);
            check(
                &builder::cylinder(2.into(), 4.into()).unwrap(),
                &shift(builder::cylinder(2.into(), 2.into()).unwrap()),
                Difference,
                2332,
                1582,
                1002,
            );
            check(
                &builder::cone_frustum(5.into(), 1.into(), 4.into()).unwrap(),
                &shift(builder::cone_frustum(4.into(), 2.into(), 2.into()).unwrap()),
                Difference,
                1090,
                1536,
                968,
            );
        })
        .certified()
        .unwrap();
    }
}
