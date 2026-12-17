//! Fixed-frame curve sweeps with affine and nonaffine monotone progress.
//!
//! Expected sets come from closed forms that do not use the sweep kernel: a
//! straight prism, or the inverse of the progress polynomial together with the
//! lateral path offset at that parameter.

use hyperbrep::*;
use std::cmp::Ordering;

/// Form an exact rational fixture coordinate. A zero denominator panics.
fn q(numerator: i64, denominator: i64) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Keep all three represented coordinates, including algebraic wall positions.
fn point(x: Real, y: Real, z: Real) -> Point3 {
    Point3::new(x, y, z)
}

/// Interpret the controls as `(x, z)` in the plane `y = 0` and give each unit weight.
/// Invalid control lists fail the fixture.
fn bezier(controls: &[(Real, Real)]) -> Curve3 {
    Curve3::rational_bezier(
        controls
            .iter()
            .map(|(x, z)| point(x.clone(), Real::zero(), z.clone()))
            .collect(),
        vec![Real::one(); controls.len()],
    )
    .unwrap()
}

/// Use the given heights as Bézier controls along the z axis. Intermediate heights
/// need not lie on the traversed segment.
fn vertical(levels: &[Real]) -> Curve3 {
    bezier(
        &levels
            .iter()
            .map(|level| (Real::zero(), level.clone()))
            .collect::<Vec<_>>(),
    )
}

/// Embed integer profile vertices exactly in the supplied traversal order.
fn polygon(points: &[(i64, i64)]) -> Vec<Point2> {
    points
        .iter()
        .map(|(x, y)| Point2::new((*x).into(), (*y).into()))
        .collect()
}

/// Require strict scalar comparison to decide the order or fail the fixture.
fn order(left: &Real, right: &Real) -> Ordering {
    hyperlimit::compare_reals(left, right, hyperlimit::PredicatePolicy::STRICT)
        .value()
        .unwrap()
}

/// Require strict equality of the represented values across different expressions.
fn assert_exact(actual: &Real, expected: &Real) {
    assert_eq!(order(actual, expected), Ordering::Equal);
}

/// Borrow the selected solid after checking that the result contains exactly one.
fn body(set: &BodySet) -> SolidRef<'_> {
    assert_eq!(set.len(), 1);
    set.bodies().next().unwrap()
}

/// Sum the selected solids’ volumes, counting any shared material once per solid.
fn volume(set: &BodySet) -> Real {
    set.bodies()
        .fold(Real::zero(), |sum, solid| sum + solid.volume().unwrap())
}

/// Read the backing model under the default archive limits, validate it and require
/// byte-identical JSON on reserialization.
fn replay(set: &BodySet) -> Model {
    let json = set.model().to_json().unwrap();
    let model = RawModel::from_json(&json, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(model.to_json().unwrap(), json);
    model
}

/// Classify a coordinate against `[0, width]`, marking both endpoints as boundary.
fn interval_location(value: &Real, width: &Real) -> SolidPointLocation {
    match (order(value, &Real::zero()), order(value, width)) {
        (Ordering::Less, _) | (_, Ordering::Greater) => SolidPointLocation::Outside,
        (Ordering::Equal, _) | (_, Ordering::Equal) => SolidPointLocation::Boundary,
        _ => SolidPointLocation::Inside,
    }
}

/// Intersect three constraints. Any exclusion wins, then any boundary contact,
/// leaving only three strict interiors inside.
fn combine(locations: [SolidPointLocation; 3]) -> SolidPointLocation {
    if locations.contains(&SolidPointLocation::Outside) {
        SolidPointLocation::Outside
    } else if locations.contains(&SolidPointLocation::Boundary) {
        SolidPointLocation::Boundary
    } else {
        SolidPointLocation::Inside
    }
}

/// The triangle `x, y > 0, x + y < 2` swept straight through `0 < z < 1`.
fn triangle_prism_location(sample: &Point3) -> SolidPointLocation {
    let diagonal = Real::from(2) - &sample.x - &sample.y;
    let triangle = combine([
        interval_location(&sample.x, &Real::from(4)),
        interval_location(&sample.y, &Real::from(4)),
        interval_location(&diagonal, &Real::from(4)),
    ]);
    combine([
        triangle,
        interval_location(&sample.z, &Real::one()),
        SolidPointLocation::Inside,
    ])
}

/// Unit square sections at the lateral `offset` of a path in the plane y = 0.
fn shifted_square_location(sample: &Point3, offset: &Real) -> SolidPointLocation {
    combine([
        interval_location(&(&sample.x - offset), &Real::one()),
        interval_location(&sample.y, &Real::one()),
        interval_location(&sample.z, &Real::one()),
    ])
}

/// x = t², z = (t + t²)/2: the parameter of level z is (√(1 + 8z) - 1)/2.
fn quadratic_lateral_offset(level: &Real) -> Real {
    let root =
        ((Real::one() + Real::from(8) * level).sqrt().unwrap() - Real::one()) / Real::from(2);
    let root = root.unwrap();
    &root * &root
}

/// Sweep along `x = t²`, `z = (t + t²)/2` for `0 ≤ t ≤ 1` in the xz plane.
fn quadratic_lateral_path() -> Curve3 {
    bezier(&[
        (Real::zero(), Real::zero()),
        (Real::zero(), q(1, 4)),
        (Real::one(), Real::one()),
    ])
}

/// Probe both walls at offsets `1/4` and `(3 − √5)/2`, the caps and points beyond the
/// height range.
fn quadratic_lateral_samples() -> Vec<Point3> {
    let half = q(1, 2);
    let irrational_offset = quadratic_lateral_offset(&half);
    let mut samples = Vec::new();
    for x in [q(3, 4), q(1, 4), q(1, 8), q(5, 4), q(51, 40)] {
        samples.push(point(x, half.clone(), q(3, 8)));
    }
    // At z = 1/2 the section starts at (3 - √5)/2, an irrational offset.
    for x in [
        q(38, 100),
        q(39, 100),
        irrational_offset.clone(),
        irrational_offset.clone() + Real::one(),
        q(138, 100),
        q(139, 100),
    ] {
        samples.push(point(x, half.clone(), half.clone()));
    }
    samples.push(point(Real::zero(), half.clone(), Real::zero()));
    samples.push(point(q(1, 2), half.clone(), Real::zero()));
    samples.push(point(q(3, 2), half.clone(), Real::one()));
    samples.push(point(q(3, 2), half.clone(), q(101, 100)));
    samples.push(point(q(1, 2), half.clone(), -q(1, 100)));
    samples
}

/// Exclude heights outside `[0, 1]` before inverting the progress law to locate the
/// sample in its translated unit square.
fn quadratic_lateral_expected(sample: &Point3) -> SolidPointLocation {
    let level = &sample.z;
    if order(level, &Real::zero()) == Ordering::Less
        || order(level, &Real::one()) == Ordering::Greater
    {
        return SolidPointLocation::Outside;
    }
    shifted_square_location(sample, &quadratic_lateral_offset(level))
}

/// Check that different progress laws give the same triangular prism of volume two.
/// Compare bounds with the affine sweep and check point locations against
/// the closed form both before and after replay.
#[test]
fn equivalent_progress_parameterizations_sweep_one_prism() {
    let profile = polygon(&[(0, 0), (2, 0), (0, 2)]);
    let affine = vertical(&[Real::zero(), Real::one()]);
    let paths = [
        affine.clone(),
        // z = t written with an elevated degree.
        vertical(&[Real::zero(), q(1, 2), Real::one()]),
        // z = (t + t²)/2 and its exact degree elevation.
        vertical(&[Real::zero(), q(1, 4), Real::one()]),
        vertical(&[Real::zero(), q(1, 6), q(1, 2), Real::one()]),
        // z = (2t - t²)/(1 + 2t - 2t²), a rational monotone progress.
        Curve3::rational_bezier(
            vec![
                point(Real::zero(), Real::zero(), Real::zero()),
                point(Real::zero(), Real::zero(), q(1, 2)),
                point(Real::zero(), Real::zero(), Real::one()),
            ],
            vec![Real::one(), Real::from(2), Real::one()],
        )
        .unwrap(),
    ];
    let reference = builder::sweep_curve(&profile, Vector3::x(), Vector3::y(), affine).unwrap();
    let reference_bounds = reference.model().bounds().unwrap().unwrap();
    let mut samples = Vec::new();
    for z in [
        -q(1, 10),
        Real::zero(),
        q(1, 3),
        q(1, 2),
        Real::one(),
        q(11, 10),
    ] {
        for (x, y) in [
            (q(1, 2), q(1, 2)),
            (Real::zero(), q(1, 2)),
            (Real::one(), Real::one()),
            (q(3, 2), q(1, 4)),
            (q(3, 2), q(1, 2)),
            (-q(1, 10), q(1, 2)),
        ] {
            samples.push(point(x, y, z.clone()));
        }
    }
    for path in paths {
        let swept = builder::sweep_curve(&profile, Vector3::x(), Vector3::y(), path).unwrap();
        let solid = body(&swept);
        assert_exact(&solid.volume().unwrap(), &Real::from(2));
        let bounds = swept.model().bounds().unwrap().unwrap();
        for (actual, expected) in [
            (&bounds.mins.x, &reference_bounds.mins.x),
            (&bounds.mins.y, &reference_bounds.mins.y),
            (&bounds.mins.z, &reference_bounds.mins.z),
            (&bounds.maxs.x, &reference_bounds.maxs.x),
            (&bounds.maxs.y, &reference_bounds.maxs.y),
            (&bounds.maxs.z, &reference_bounds.maxs.z),
        ] {
            assert_exact(actual, expected);
        }
        let replayed = replay(&swept);
        let replayed_solid = replayed.solids().next().unwrap();
        assert_exact(&replayed_solid.volume().unwrap(), &Real::from(2));
        for sample in &samples {
            let expected = triangle_prism_location(sample);
            assert_eq!(
                solid.classify_point(sample).unwrap(),
                expected,
                "{sample:?}"
            );
            assert_eq!(replayed_solid.classify_point(sample).unwrap(), expected);
            assert_eq!(body(&reference).classify_point(sample).unwrap(), expected);
        }
    }
}

/// Require unit volume for the quadratic path and its cubic degree elevation.
/// Check the shifted square sections before and after replay.
#[test]
fn monotone_progress_keeps_lateral_sections() {
    let square = polygon(&[(0, 0), (1, 0), (1, 1), (0, 1)]);
    let elevated = bezier(&[
        (Real::zero(), Real::zero()),
        (Real::zero(), q(1, 6)),
        (q(1, 3), q(1, 2)),
        (Real::one(), Real::one()),
    ]);
    for path in [quadratic_lateral_path(), elevated] {
        let swept = builder::sweep_curve(&square, Vector3::x(), Vector3::y(), path).unwrap();
        let solid = body(&swept);
        assert_exact(&solid.volume().unwrap(), &Real::one());
        let replayed = replay(&swept);
        let replayed_solid = replayed.solids().next().unwrap();
        for sample in quadratic_lateral_samples() {
            let expected = quadratic_lateral_expected(&sample);
            assert_eq!(
                solid.classify_point(&sample).unwrap(),
                expected,
                "{sample:?}"
            );
            assert_eq!(replayed_solid.classify_point(&sample).unwrap(), expected);
        }
    }
}

/// Test the cubic progress law at half height by comparing progress at candidate wall
/// parameters with `1/2`. This avoids solving the cubic in the reference calculation.
#[test]
fn selected_progress_roots_classify_sections() {
    // x = t², z = (t + t³)/2. At z = 1/2 the parameter is the real root of
    // t³ + t - 1, so the section offset t² has no stored scalar.
    let path = bezier(&[
        (Real::zero(), Real::zero()),
        (Real::zero(), q(1, 6)),
        (q(1, 3), q(1, 3)),
        (Real::one(), Real::one()),
    ]);
    let square = polygon(&[(0, 0), (1, 0), (1, 1), (0, 1)]);
    let swept = builder::sweep_curve(&square, Vector3::x(), Vector3::y(), path).unwrap();
    let replayed = replay(&swept);
    let level = q(1, 2);
    // For 0 < s, s < t* exactly when (s + s³)/2 < 1/2, so x < t*² exactly
    // when g(√x) < 1/2. This oracle never forms t*.
    let below_offset = |x: &Real| {
        let root = x.clone().sqrt().unwrap();
        let progress = ((&root + &root * &root * &root) / Real::from(2)).unwrap();
        order(&progress, &level) == Ordering::Less
    };
    assert_exact(&body(&swept).volume().unwrap(), &Real::one());
    for x in [
        q(46, 100),
        q(47, 100),
        q(146, 100),
        q(147, 100),
        q(1, 10),
        q(19, 10),
    ] {
        let beyond_far_side =
            order(&x, &Real::one()) == Ordering::Greater && !below_offset(&(&x - Real::one()));
        let expected = if below_offset(&x) || beyond_far_side {
            SolidPointLocation::Outside
        } else {
            SolidPointLocation::Inside
        };
        let sample = point(x, q(1, 2), level.clone());
        assert_eq!(
            body(&swept).classify_point(&sample).unwrap(),
            expected,
            "{sample:?}"
        );
        assert_eq!(
            replayed
                .solids()
                .next()
                .unwrap()
                .classify_point(&sample)
                .unwrap(),
            expected
        );
    }
    // Profile edges parallel to the path's lateral motion still decide.
    let boundary = point(q(1, 2), Real::zero(), level.clone());
    assert_eq!(
        body(&swept).classify_point(&boundary).unwrap(),
        SolidPointLocation::Boundary
    );
}

/// Require volume `7/25` despite a dip in the control polygon. Distinguish actual
/// backtracking from a stationary point on a straight sweep.
#[test]
fn bernstein_inconclusive_progress_is_decided_by_sturm() {
    let square = polygon(&[(0, 0), (1, 0), (1, 1), (0, 1)]);
    // z = (t - 1/2)³ + 3t/100 + 1/8: z' = 3(t - 1/2)² + 3/100 > 0, but the
    // control polygon dips and the degree-5 derivative form has a negative
    // interior coefficient, so only the exact root count proves it.
    let dipping = vertical(&[Real::zero(), q(13, 50), q(1, 50), q(7, 25)]);
    let swept = builder::sweep_curve(&square, Vector3::x(), Vector3::y(), dipping).unwrap();
    let solid = body(&swept);
    assert_exact(&solid.volume().unwrap(), &q(7, 25));
    for (sample, expected) in [
        (
            point(q(1, 2), q(1, 2), q(7, 50)),
            SolidPointLocation::Inside,
        ),
        (
            point(q(1, 2), q(1, 2), q(7, 25)),
            SolidPointLocation::Boundary,
        ),
        (
            point(q(1, 2), q(1, 2), q(3, 10)),
            SolidPointLocation::Outside,
        ),
        (
            point(Real::one(), q(1, 2), q(1, 10)),
            SolidPointLocation::Boundary,
        ),
    ] {
        assert_eq!(solid.classify_point(&sample).unwrap(), expected);
    }

    for (levels, reason) in [
        // z' = 3((t - 1/2)² - 1/100) is negative near t = 1/2 although the
        // endpoints rise: the sweep would retrace its own sections.
        (
            vec![Real::zero(), q(6, 25), -q(1, 50), q(11, 50)],
            "interior backtracking",
        ),
        // z = 2t - 3t²/2 descends after t = 2/3.
        (vec![Real::zero(), Real::one(), q(1, 2)], "backtracking end"),
        // These original stationary witnesses now take the straight-image
        // path with regular planar charts, rather than the rate certificate.
        (
            vec![Real::zero(), Real::zero(), Real::one()],
            "stationary start",
        ),
        (
            vec![Real::zero(), q(1, 4), Real::zero(), q(1, 4)],
            "stationary interior",
        ),
    ] {
        let outcome = builder::sweep_curve(&square, Vector3::x(), Vector3::y(), vertical(&levels));
        if reason.starts_with("stationary") {
            let swept = outcome.expect("stationary straight image has regular planar charts");
            let height = levels.last().unwrap();
            assert_exact(&volume(&swept), height);
            assert_eq!(
                body(&swept)
                    .classify_point(&point(q(1, 2), q(1, 2), (height / Real::from(2)).unwrap()))
                    .unwrap(),
                SolidPointLocation::Inside
            );
        } else {
            assert_eq!(
                outcome.unwrap_err(),
                ConstructionError::NonMonotoneSweepPath,
                "{reason}"
            );
        }
    }
}

/// Keep the same nonaffine origins while varying the frame. Require the fixed frame
/// to succeed and the tapered sweep to report `NonMonotoneSweepPath`.
#[test]
fn monotone_progress_requires_a_fixed_frame() {
    let square = polygon(&[(0, 0), (1, 0), (1, 1), (0, 1)]);
    let origins = vec![
        point(Real::zero(), Real::zero(), Real::zero()),
        point(Real::zero(), Real::zero(), q(1, 4)),
        point(Real::zero(), Real::zero(), Real::one()),
    ];
    let fixed = RationalBezierSweepFrame::try_new(
        origins.clone(),
        vec![Vector3::x(); 3],
        vec![Vector3::y(); 3],
        vec![Real::one(); 3],
    )
    .unwrap();
    assert_exact(
        &volume(&builder::sweep_moving_frame(&square, fixed).unwrap()),
        &Real::one(),
    );
    let tapered = RationalBezierSweepFrame::try_new(
        origins,
        vec![
            Vector3::x(),
            Vector3::x(),
            Vector3::from_xyz(Real::from(2), Real::zero(), Real::zero()),
        ],
        vec![Vector3::y(); 3],
        vec![Real::one(); 3],
    )
    .unwrap();
    assert_eq!(
        builder::sweep_moving_frame(&square, tapered).unwrap_err(),
        ConstructionError::NonMonotoneSweepPath
    );
}

/// Check volume twelve and probe the translated hole and its walls at height `3/8`,
/// including after native replay.
#[test]
fn monotone_region_sweeps_keep_holes() {
    let outer = polygon(&[(0, 0), (4, 0), (4, 4), (0, 4)]);
    let hole = polygon(&[(1, 1), (3, 1), (3, 3), (1, 3)]);
    let swept = builder::sweep_curve_region(
        &outer,
        &[hole],
        Vector3::x(),
        Vector3::y(),
        quadratic_lateral_path(),
    )
    .unwrap();
    let solid = body(&swept);
    assert_exact(&solid.volume().unwrap(), &Real::from(12));
    let replayed = replay(&swept);
    let replayed_solid = replayed.solids().next().unwrap();
    assert_exact(&replayed_solid.volume().unwrap(), &Real::from(12));
    let level = q(3, 8);
    // The section at z = 3/8 is shifted by 1/4.
    for (x, y, expected) in [
        (q(9, 4), Real::from(2), SolidPointLocation::Outside),
        (q(3, 4), Real::from(2), SolidPointLocation::Inside),
        (q(5, 4), Real::from(2), SolidPointLocation::Boundary),
        (q(13, 4), Real::from(2), SolidPointLocation::Boundary),
        (q(15, 4), Real::from(2), SolidPointLocation::Inside),
        (q(17, 4), Real::from(2), SolidPointLocation::Boundary),
        (q(1, 8), Real::from(2), SolidPointLocation::Outside),
    ] {
        let sample = point(x, y, level.clone());
        assert_eq!(
            solid.classify_point(&sample).unwrap(),
            expected,
            "{sample:?}"
        );
        assert_eq!(
            replayed_solid.classify_point(&sample).unwrap(),
            expected,
            "after replay at {sample:?}"
        );
    }
}

/// Compare reversed traversal with swapped frames and check volume scaling and point
/// locations for transformed and reauthored sweeps.
#[test]
fn reversed_traversal_and_affine_images_preserve_monotone_sweeps() {
    let square = polygon(&[(0, 0), (1, 0), (1, 1), (0, 1)]);
    let forward = builder::sweep_curve(
        &square,
        Vector3::x(),
        Vector3::y(),
        quadratic_lateral_path(),
    )
    .unwrap();
    // The same set traversed from the top: the swapped frame keeps the
    // section orientation and the symmetric profile.
    let reversed = builder::sweep_curve(
        &square,
        Vector3::y(),
        Vector3::x(),
        bezier(&[
            (Real::one(), Real::one()),
            (Real::zero(), q(1, 4)),
            (Real::zero(), Real::zero()),
        ]),
    )
    .unwrap();
    assert_exact(&volume(&reversed), &Real::one());
    for sample in quadratic_lateral_samples() {
        let expected = quadratic_lateral_expected(&sample);
        assert_eq!(body(&reversed).classify_point(&sample).unwrap(), expected);
    }

    // Shear and nonuniform scale, then a reflection, applied to the model
    // and to the authored inputs give the same set: T(sweep) = sweep(T).
    let shear = Matrix4::from_row_major([
        Real::from(2),
        Real::zero(),
        q(1, 2),
        Real::one(),
        Real::zero(),
        Real::from(3),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        q(1, 3),
        Real::from(4),
        -Real::one(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::one(),
    ]);
    let reflection = Matrix4::affine_nonuniform_scale([-Real::one(), Real::one(), Real::one()]);
    let reflected_shear = Matrix4::from_row_major([
        -Real::from(2),
        Real::zero(),
        -q(1, 2),
        -Real::one(),
        Real::zero(),
        Real::from(3),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        q(1, 3),
        Real::from(4),
        -Real::one(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::one(),
    ]);
    for transform in [shear, reflection, reflected_shear] {
        let moved = forward.transformed(&transform).unwrap();
        let direction = |vector: Vector3| transform.transform_direction3(&vector);
        let image_path = || {
            Curve3::rational_bezier(
                [
                    point(Real::zero(), Real::zero(), Real::zero()),
                    point(Real::zero(), Real::zero(), q(1, 4)),
                    point(Real::one(), Real::zero(), Real::one()),
                ]
                .iter()
                .map(|control| transform.transform_point3(control).unwrap())
                .collect(),
                vec![Real::one(); 3],
            )
            .unwrap()
        };
        let authored = builder::sweep_curve(
            &square,
            direction(Vector3::x()),
            direction(Vector3::y()),
            image_path(),
        );
        let determinant = transform.determinant().abs();
        assert_exact(&volume(&moved), &determinant);
        let authored = match authored {
            Ok(authored) => Some(authored),
            // A reflected frame reverses section orientation; the swapped
            // frame authors the same set.
            Err(ConstructionError::NonMonotoneSweepPath) => Some(
                builder::sweep_curve(
                    &square,
                    direction(Vector3::y()),
                    direction(Vector3::x()),
                    image_path(),
                )
                .unwrap(),
            ),
            Err(error) => panic!("{error:?}"),
        };
        let authored = authored.unwrap();
        assert_exact(&volume(&authored), &determinant);
        for sample in quadratic_lateral_samples() {
            let expected = quadratic_lateral_expected(&sample);
            let image = transform.transform_point3(&sample).unwrap();
            assert_eq!(body(&moved).classify_point(&image).unwrap(), expected);
            assert_eq!(body(&authored).classify_point(&image).unwrap(), expected);
        }
    }
}

/// Pair the laterally shifting square with a box that restricts only its height.
/// The cut parameters involve √3 and √7, independent of the √5 at half height.
fn sweep_and_slab() -> (BodySet, BodySet) {
    let square = polygon(&[(0, 0), (1, 0), (1, 1), (0, 1)]);
    let swept = builder::sweep_curve(
        &square,
        Vector3::x(),
        Vector3::y(),
        quadratic_lateral_path(),
    )
    .unwrap();
    (swept, cap_slab())
}

/// Keep the full unit square, including its lateral motion, at each
/// height between the two transverse cutting planes.
fn cap_slab() -> BodySet {
    builder::cuboid(
        point(-Real::from(2), -Real::from(2), q(1, 4)),
        point(Real::from(3), Real::from(3), q(3, 4)),
    )
    .unwrap()
}

/// Recombine all three pieces in both orders. Internal cap interiors must
/// disappear and every lateral section must still follow the authored law.
fn check_reunion(source: BodySet, slab: BodySet, offset: fn(&Real) -> Real, middle_z: Real) {
    let middle = boolean::intersection(&source, &slab).unwrap();
    let ends = boolean::difference(&source, &slab).unwrap();
    assert_eq!((middle.len(), ends.len()), (1, 2));
    let clipped = replay(&middle);
    let middle = BodySet::from_solid(clipped.solids().next().unwrap());
    for (first, second, policy) in [
        (&middle, &ends, hypercurve::PredicatePolicy::STRICT),
        (&ends, &middle, hypercurve::PredicatePolicy::APPROXIMATE_512),
    ] {
        let receipt = hypercurve::evaluate_under(policy, || boolean::union(first, second));
        assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
        let joined = receipt.into_unverified().unwrap();
        assert_exact(&body(&joined).volume().unwrap(), &Real::one());
        let model = replay(&joined);
        let restored = BodySet::from_solid(model.solids().next().unwrap());
        // The two irrational cuts cancel completely. Preserve the
        // rational control representation for the next intersection.
        let connectors = model
            .curves()
            .filter_map(|curve| curve.geometry().rational_bezier_geometry())
            .collect::<Vec<_>>();
        assert_eq!(connectors.len(), 4);
        for connector in connectors {
            let [start, mid, end] = connector.control_points else {
                panic!("expected a quadratic connector")
            };
            for control in [start, mid, end] {
                for coordinate in [&control.x, &control.y, &control.z] {
                    assert!(coordinate.exact_rational_ref().is_some());
                }
            }
            assert_exact(&start.z, &Real::zero());
            assert_exact(&mid.z, &middle_z);
            assert_exact(&end.z, &Real::one());
            assert_exact(&mid.x, &start.x);
            assert_exact(&end.x, &(&start.x + Real::one()));
            assert_exact(&mid.y, &start.y);
            assert_exact(&end.y, &start.y);
            for weight in connector.weights {
                assert_exact(weight, &Real::one());
            }
        }
        let recut = boolean::intersection(&restored, &slab).unwrap();
        assert_exact(&body(&recut).volume().unwrap(), &q(1, 2));
        assert!(
            boolean::symmetric_difference(&recut, &middle)
                .unwrap()
                .is_empty()
        );
        for level in [q(1, 8), q(1, 4), q(1, 2), q(3, 4), q(7, 8)] {
            let left = offset(&level);
            for x in [-q(1, 8), Real::zero(), q(1, 2), Real::one(), q(9, 8)] {
                let sample = point(&left + x, q(1, 2), level.clone());
                let expected = shifted_square_location(&sample, &left);
                for set in [&joined, &restored] {
                    assert_eq!(body(set).classify_point(&sample).unwrap(), expected);
                }
            }
        }
        assert!(
            boolean::symmetric_difference(&restored, &source)
                .unwrap()
                .is_empty()
        );
    }
}

/// The affine height law gives rational trim parameters on the curved walls.
#[test]
fn affine_sweep_cap_cut_reunion() {
    let slab = cap_slab();
    let source = builder::sweep_curve(
        &polygon(&[(0, 0), (1, 0), (1, 1), (0, 1)]),
        Vector3::x(),
        Vector3::y(),
        bezier(&[
            (0.into(), 0.into()),
            (0.into(), q(1, 2)),
            (1.into(), 1.into()),
        ]),
    )
    .unwrap();
    check_reunion(source, slab, |z| z * z, q(1, 2));
}

/// Nonaffine progress locates both cut planes at irrational parameters.
#[test]
fn monotone_sweep_cap_cut_reunion() {
    let (source, slab) = sweep_and_slab();
    check_reunion(source, slab, quadratic_lateral_offset, q(1, 4));
}

/// Cut out the slab between heights `1/4` and `3/4`. Require half the volume in the
/// middle and half in the two ends. Both walls must still decide after replay.
#[test]
fn monotone_sweep_cap_cuts_compose_with_booleans() {
    let (swept, slab) = sweep_and_slab();
    let middle = boolean::intersection(&swept, &slab).unwrap();
    let ends = boolean::difference(&swept, &slab).unwrap();
    assert_eq!(middle.len(), 1);
    assert_eq!(ends.len(), 2);
    assert_exact(&volume(&middle), &q(1, 2));
    assert_exact(&volume(&ends), &q(1, 2));
    let replayed_middle = replay(&middle);
    let replayed_ends = replay(&ends);
    let locate = |model: &Model, sample: &Point3| {
        let mut location = SolidPointLocation::Outside;
        for solid in model.solids() {
            match solid.classify_point(sample)? {
                SolidPointLocation::Inside => return Ok(SolidPointLocation::Inside),
                SolidPointLocation::Boundary => location = SolidPointLocation::Boundary,
                SolidPointLocation::Outside => {}
            }
        }
        Ok::<_, QueryError>(location)
    };
    for sample in quadratic_lateral_samples() {
        let expected = quadratic_lateral_expected(&sample);
        let in_slab = interval_location(&(&sample.z - q(1, 4)), &q(1, 2));
        let middle_expected = combine([expected, in_slab, SolidPointLocation::Inside]);
        assert_eq!(
            locate(middle.model(), &sample).unwrap(),
            middle_expected,
            "{sample:?}"
        );
        assert_eq!(
            locate(&replayed_middle, &sample).unwrap(),
            middle_expected,
            "replayed middle at {sample:?}"
        );
        if in_slab == SolidPointLocation::Outside {
            assert_eq!(locate(ends.model(), &sample).unwrap(), expected);
            assert_eq!(locate(&replayed_ends, &sample).unwrap(), expected);
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
#[path = "support/model_replay.rs"]
mod model_replay;

/// Reload the clipped path without construction caches. Distinguish the two
/// irrational walls from nearby material and air, then reflect the solid.
#[cfg(not(target_arch = "wasm32"))]
#[test]
fn clipped_sweep_walls_replay_in_a_fresh_process() {
    model_replay::in_both(
        "clipped_sweep_walls_replay_in_a_fresh_process",
        "CSGRS_CLIPPED_SWEEP",
        || {
            let (swept, slab) = sweep_and_slab();
            boolean::intersection(&swept, &slab)
                .unwrap()
                .model()
                .to_json()
                .unwrap()
        },
        |text| {
            let model = RawModel::from_json(text, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            let half = q(1, 2);
            let left = ((Real::from(3) - Real::from(5).sqrt().unwrap()) / Real::from(2)).unwrap();
            let gap: Real = "1e-24".parse().unwrap();
            let reflection =
                Matrix4::affine_nonuniform_scale([-Real::one(), Real::one(), Real::one()]);
            let reflected = model.transformed(&reflection).unwrap();
            let solid = model.solids().next().unwrap();
            let mirror = reflected.solids().next().unwrap();
            let right = &left + Real::one();
            for policy in [
                hypercurve::PredicatePolicy::STRICT,
                hypercurve::PredicatePolicy::APPROXIMATE_512,
            ] {
                let receipt = hypercurve::evaluate_under(policy, || {
                    for wall in [&left, &right] {
                        for x in [wall.clone(), wall - &gap, wall + &gap] {
                            let sample = point(x, half.clone(), half.clone());
                            let expected = shifted_square_location(&sample, &left);
                            assert_eq!(solid.classify_point(&sample).unwrap(), expected);
                            let image = reflection.transform_point3(&sample).unwrap();
                            assert_eq!(mirror.classify_point(&image).unwrap(), expected);
                        }
                    }
                });
                assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
            }
            assert_eq!(model.to_json().unwrap(), text);
        },
    );
}

/// Clip the holed section to half its height. At the irrational offset,
/// both reunion orders must preserve the hole walls and exclude the
/// center of the bore. Replay the middle and one reunited solid.
#[test]
fn clipped_sweep_preserves_irrational_hole_walls() {
    let outer = polygon(&[(0, 0), (4, 0), (4, 4), (0, 4)]);
    let hole = polygon(&[(1, 1), (3, 1), (3, 3), (1, 3)]);
    let swept = builder::sweep_curve_region(
        &outer,
        &[hole],
        Vector3::x(),
        Vector3::y(),
        quadratic_lateral_path(),
    )
    .unwrap();
    let slab = builder::cuboid(
        point(-Real::one(), -Real::one(), q(1, 4)),
        point(6.into(), 6.into(), q(3, 4)),
    )
    .unwrap();
    let middle = boolean::intersection(&swept, &slab).unwrap();
    let ends = boolean::difference(&swept, &middle).unwrap();
    let joined = boolean::union(&ends, &middle).unwrap();
    let reverse = boolean::union(&middle, &ends).unwrap();
    assert_exact(&body(&reverse).volume().unwrap(), &Real::from(12));
    assert!(
        boolean::symmetric_difference(&swept, &reverse)
            .unwrap()
            .is_empty()
    );
    let rejoined = replay(&joined);
    let restored = rejoined.solids().next().unwrap();
    assert_exact(&restored.volume().unwrap(), &Real::from(12));
    assert!(
        boolean::symmetric_difference(&swept, &joined)
            .unwrap()
            .is_empty()
    );
    let model = replay(&middle);
    let offset = quadratic_lateral_offset(&q(1, 2));
    for solid in [body(&middle), model.solids().next().unwrap()] {
        assert_exact(&solid.volume().unwrap(), &Real::from(6));
    }
    for solid in [
        body(&middle),
        model.solids().next().unwrap(),
        restored,
        body(&reverse),
    ] {
        for (x, expected) in [
            (Real::zero(), SolidPointLocation::Boundary),
            (q(1, 2), SolidPointLocation::Inside),
            (Real::one(), SolidPointLocation::Boundary),
            (Real::from(2), SolidPointLocation::Outside),
            (Real::from(3), SolidPointLocation::Boundary),
            (q(7, 2), SolidPointLocation::Inside),
            (Real::from(4), SolidPointLocation::Boundary),
        ] {
            let sample = point(&offset + x, 2.into(), q(1, 2));
            assert_eq!(solid.classify_point(&sample).unwrap(), expected);
        }
    }
}

/// In a fresh process subtract the clipped solid from the original, then
/// rejoin each end separately. The overlapping three-quarter sweeps select
/// exactly the middle. The two removed end caps carry no material volume.
#[cfg(not(target_arch = "wasm32"))]
#[test]
fn replayed_sweep_interval_booleans() {
    model_replay::in_both(
        "replayed_sweep_interval_booleans",
        "CSGRS_SWEEP_INTERVAL",
        || {
            let (swept, slab) = sweep_and_slab();
            boolean::intersection(&swept, &slab)
                .unwrap()
                .model()
                .to_json()
                .unwrap()
        },
        |text| {
            let model = RawModel::from_json(text, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            let middle = BodySet::from_solid(model.solids().next().unwrap());
            let (swept, _) = sweep_and_slab();
            let ends = boolean::difference(&swept, &middle).unwrap();
            assert_eq!(ends.len(), 2);
            let mut pieces = ends.bodies().map(BodySet::from_solid);
            let a = pieces.next().unwrap();
            let b = pieces.next().unwrap();
            let separate = boolean::union(&a, &b).unwrap();
            assert_eq!(separate.len(), 2);
            assert_exact(&volume(&separate), &q(1, 2));
            for end in [&a, &b] {
                assert_exact(&volume(end), &q(1, 4));
                assert!(boolean::intersection(&middle, end).unwrap().is_empty());
                assert_exact(
                    &volume(&boolean::difference(end, &middle).unwrap()),
                    &q(1, 4),
                );
            }
            let left = boolean::union(&a, &middle).unwrap();
            let right = boolean::union(&middle, &b).unwrap();
            for part in [&left, &right] {
                assert_exact(&body(part).volume().unwrap(), &q(3, 4));
            }
            let reloaded = replay(&left);
            let left = BodySet::from_solid(reloaded.solids().next().unwrap());
            let overlap = boolean::intersection(&left, &right).unwrap();
            assert_exact(&body(&overlap).volume().unwrap(), &q(1, 2));
            for (z, expected) in [
                (q(1, 8), SolidPointLocation::Outside),
                (q(1, 4), SolidPointLocation::Boundary),
                (q(1, 2), SolidPointLocation::Inside),
                (q(3, 4), SolidPointLocation::Boundary),
                (q(7, 8), SolidPointLocation::Outside),
            ] {
                let sample = point(quadratic_lateral_offset(&z) + q(1, 2), q(1, 2), z);
                assert_eq!(body(&overlap).classify_point(&sample).unwrap(), expected);
            }
            for (first, second, end) in [(&left, &right, &a), (&right, &left, &b)] {
                let remainder = boolean::difference(first, second).unwrap();
                assert_exact(&body(&remainder).volume().unwrap(), &q(1, 4));
                assert!(
                    boolean::symmetric_difference(&remainder, end)
                        .unwrap()
                        .is_empty()
                );
            }
            let joined = boolean::union(&left, &right).unwrap();
            assert_exact(&body(&joined).volume().unwrap(), &Real::one());
            assert!(
                boolean::symmetric_difference(&swept, &joined)
                    .unwrap()
                    .is_empty()
            );
        },
    );
}
