//! Check materialized convex boundaries in an exact rational chart and compare
//! indexed mesh rows across repeated calls in the same input order.
use hypermesh::{MeshCertainty, MeshContext, Point3, PredicatePolicy, Real, TriangleMesh};
use hyperreal::Rational;

/// Embed an integer exactly as a source coordinate or common translation.
fn r(n: i64) -> Real {
    Real::from(n)
}

/// Undo the common translation on all three axes. Every fixture coordinate must
/// then have an exact rational normal form, including after Boolean materialization.
fn rational_points(points: &[Point3], shift: &Real) -> Vec<[Rational; 3]> {
    points
        .iter()
        .map(|p| {
            [&p.x, &p.y, &p.z].map(|c| {
                (c - shift)
                    .exact_rational_normal_form()
                    .expect("rational source chart")
            })
        })
        .collect()
}

/// Oriented sixfold tetrahedron volume in the translated chart. A positive
/// sign places the test point outside the oriented supporting face.
fn determinant(
    a: &[Rational; 3],
    b: &[Rational; 3],
    c: &[Rational; 3],
    p: &[Rational; 3],
) -> Rational {
    let ab: [_; 3] = std::array::from_fn(|i| &b[i] - &a[i]);
    let ac: [_; 3] = std::array::from_fn(|i| &c[i] - &a[i]);
    let ap: [_; 3] = std::array::from_fn(|i| &p[i] - &a[i]);
    (&ab[1] * &ac[2] - &ab[2] * &ac[1]) * &ap[0]
        + (&ab[2] * &ac[0] - &ab[0] * &ac[2]) * &ap[1]
        + (&ab[0] * &ac[1] - &ab[1] * &ac[0]) * &ap[2]
}

/// Check compact indexed closure, certified PWN validation, source membership,
/// known extremes and a supporting outward halfspace for every triangle.
fn check_set(
    input: &[Point3],
    hull: &TriangleMesh,
    corners: &[Point3],
    shift: &Real,
    context: &MeshContext,
) -> Result<(), &'static str> {
    if hull.validate_closed_pwn(context).unwrap().certainty != MeshCertainty::Certified {
        return Err("hull closure must be certified");
    }
    // The first call can consume the constructor's PWN fact. Rebuild
    // from the same rows to recheck nondegeneracy and edge balance.
    let rebuilt = TriangleMesh::new(hull.positions.to_vec(), hull.triangles.to_vec());
    if rebuilt.validate_closed_pwn(context).unwrap().certainty != MeshCertainty::Certified {
        return Err("rebuilt hull closure must be certified");
    }
    if !hull.positions.iter().all(|p| input.contains(p)) {
        return Err("no rounded or invented hull coordinates");
    }
    if !corners.iter().all(|p| hull.positions.contains(p)) {
        return Err("every independently known extreme point remains");
    }
    if !hull.has_paired_indexed_edges().unwrap() {
        return Err("each hull edge occurs once in each direction");
    }
    let referenced = hull
        .triangles
        .iter()
        .flat_map(|triangle| triangle.indices())
        .collect::<std::collections::BTreeSet<_>>();
    if referenced.len() != hull.positions.len() {
        return Err("each hull position occurs on the boundary");
    }
    let source = rational_points(input, shift);
    let output = rational_points(&hull.positions, shift);
    if output
        .iter()
        .collect::<std::collections::HashSet<_>>()
        .len()
        != output.len()
    {
        return Err("each geometric position occurs once");
    }
    for face in hull.triangles.iter() {
        let [a, b, c] = face.indices().map(|i| &output[i]);
        if source.iter().any(|p| determinant(a, b, c, p).is_positive()) {
            return Err("every source point lies in every outward halfspace");
        }
    }
    Ok(())
}

/// A constructed hull carries a valid-PWN fact. The independent set check
/// must exercise the face predicates even when that fact is already cached.
#[cfg(feature = "dispatch-trace")]
#[test]
fn hull_oracle_rechecks_cached_faces() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        let (input, corners) = cloud(false, &r(0), 0);
        let hull = hypermesh::convex_hull(&context, &input).unwrap().value;
        reset();
        with_recording(|| hull.validate_closed_pwn(&context)).unwrap();
        assert_eq!(take_trace().operation_count("hyperlimit", "orient2d"), 0);
        reset();
        with_recording(|| check_set(&input, &hull, &corners, &r(0), &context)).unwrap();
        assert_eq!(
            take_trace().operation_count("hyperlimit", "orient2d"),
            u64::try_from(hull.triangles.len()).unwrap()
        );
    }
}

/// A second copy of the same closed shell passes all oriented halfspace checks.
#[test]
fn hull_oracle_rejects_doubled_boundary() {
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let (input, corners) = cloud(false, &r(0), 0);
    let hull = hypermesh::convex_hull(&context, &input).unwrap().value;
    let mut triangles = hull.triangles.to_vec();
    triangles.extend_from_slice(&hull.triangles);
    let doubled = TriangleMesh::new(hull.positions.to_vec(), triangles);
    assert_eq!(
        check_set(&input, &doubled, &corners, &r(0), &context),
        Err("each hull edge occurs once in each direction")
    );
}

/// Two copies with independent indices pass indexed edge pairing but occupy
/// the same geometric boundary twice.
#[test]
fn hull_oracle_rejects_duplicate_geometric_positions() {
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let (input, corners) = cloud(false, &r(0), 0);
    let hull = hypermesh::convex_hull(&context, &input).unwrap().value;
    let mut positions = hull.positions.to_vec();
    let offset = positions.len();
    positions.extend_from_slice(&hull.positions);
    let mut triangles = hull.triangles.to_vec();
    triangles.extend(hull.triangles.iter().map(|triangle| {
        let [a, b, c] = triangle.indices();
        hypermesh::Triangle::new(a + offset, b + offset, c + offset)
    }));
    let doubled = TriangleMesh::new(positions, triangles);
    assert_eq!(
        check_set(&input, &doubled, &corners, &r(0), &context),
        Err("each geometric position occurs once")
    );
}

/// A compact boundary must reference even a position that belongs to the source cloud.
#[test]
fn hull_oracle_rejects_unused_source_position() {
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let (input, corners) = cloud(false, &r(0), 0);
    let hull = hypermesh::convex_hull(&context, &input).unwrap().value;
    let mut positions = hull.positions.to_vec();
    positions.push(Point3::new(r(0), r(0), r(0)));
    let extra = TriangleMesh::new(positions, hull.triangles.to_vec());
    assert_eq!(
        check_set(&input, &extra, &corners, &r(0), &context),
        Err("each hull position occurs on the boundary")
    );
}

/// Build 30 rational unit-sphere extremes or eight cube corners, add a center,
/// a duplicate and (for the cube) face centers. Translate all axes equally and
/// return the known extremes separately from the permuted inputs.
fn cloud(sphere: bool, shift: &Real, permutation: usize) -> (Vec<Point3>, Vec<Point3>) {
    let mut points = Vec::new();
    if sphere {
        // All 30 points have norm one; their own tangent plane proves each
        // extreme independently of the hull algorithm.
        for zero in 0..3 {
            for swap in [false, true] {
                for a in [-3, 3] {
                    for b in [-4, 4] {
                        let mut p = [r(0), r(0), r(0)];
                        p[(zero + 1) % 3] = (r(if swap { b } else { a }) / r(5)).unwrap();
                        p[(zero + 2) % 3] = (r(if swap { a } else { b }) / r(5)).unwrap();
                        points.push(Point3::new(p[0].clone(), p[1].clone(), p[2].clone()));
                    }
                }
            }
        }
        for axis in 0..3 {
            for sign in [-1, 1] {
                let mut p = [r(0), r(0), r(0)];
                p[axis] = r(sign);
                points.push(Point3::new(p[0].clone(), p[1].clone(), p[2].clone()));
            }
        }
    } else {
        for x in [-1, 1] {
            for y in [-1, 1] {
                for z in [-1, 1] {
                    points.push(Point3::new(r(x), r(y), r(z)));
                }
            }
        }
    }
    for p in &mut points {
        p.x += shift;
        p.y += shift;
        p.z += shift;
    }
    let corners = points.clone();
    points.push(Point3::new(shift.clone(), shift.clone(), shift.clone()));
    if !sphere {
        for axis in 0..3 {
            for sign in [-1, 1] {
                let mut p = [shift.clone(), shift.clone(), shift.clone()];
                p[axis] += r(sign);
                points.push(Point3::new(p[0].clone(), p[1].clone(), p[2].clone()));
            }
        }
    }
    points.push(points[2].clone());
    match permutation {
        1 => points.reverse(),
        2 => points.rotate_left(3),
        _ => {}
    }
    (points, corners)
}

/// Compare three public hull entry points and fixed-order reruns after warming
/// coordinate approximations. Check the set separately for each input order.
#[test]
fn cospherical_and_coplanar_hulls_replay_in_each_fixed_input_order() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        for sphere in [false, true] {
            for shift in [r(0), r(2).sqrt().unwrap()] {
                for permutation in 0..3 {
                    let (input, corners) = cloud(sphere, &shift, permutation);
                    let first = hypermesh::convex_hull(&context, &input).unwrap();
                    assert_eq!(first.certainty, MeshCertainty::Certified);
                    check_set(&input, &first.value, &corners, &shift, &context).unwrap();
                    let ids = (0..input.len())
                        .map(|i| {
                            let n = (i as u64) * 5;
                            [n, n + 1, n + 2, n + 3, n + 4]
                        })
                        .collect::<Vec<_>>();
                    for next in [
                        hypermesh::convex_hull_with_coplanar_groups(&context, &input, &[]).unwrap(),
                        hypermesh::convex_hull_with_retained_facts(&context, &input, &[], &ids)
                            .unwrap(),
                    ] {
                        assert_eq!(next.certainty, first.certainty);
                        assert!(next.value == first.value, "public hull entry points differ");
                    }
                    for points in [&input, input.clone().as_slice()] {
                        for p in points {
                            for c in [&p.x, &p.y, &p.z] {
                                let _ = c.to_f64_lossy();
                            }
                        }
                        let next = hypermesh::convex_hull(&context, points).unwrap();
                        assert_eq!(next.certainty, first.certainty);
                        assert!(
                            next.value == first.value,
                            "fixed-input rows changed after warming/cloning"
                        );
                    }
                }
            }
        }
    }
}

/// Before translation the first four cube corners lie on x = −1 and form two vertical
/// generators of x² + y² = 2. Supply each certificate separately so no
/// stronger fact masks the one under test. Use only the duplicate corner in the plane group
/// to check membership transfer through deduplication.
#[test]
fn retained_coplanarity_preserves_the_complete_cube() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        for shift in [r(0), r(2).sqrt().unwrap()] {
            let (_, corners) = cloud(false, &shift, 0);
            let mut input = corners.clone();
            input.push(corners[0].clone());
            let reference = hypermesh::convex_hull(&context, &input).unwrap();
            assert_eq!(reference.certainty, MeshCertainty::Certified);
            // IDs in each coordinate column are distinct except the declared
            // vertical pairs. Surface IDs are unique in the axis-only case.
            let mut axes = Vec::new();
            let mut generators = Vec::new();
            for i in 0..u64::try_from(input.len()).unwrap() {
                let pair = i / 2;
                axes.push([pair, pair, i, i, i]);
                generators.push([i, i, i, 0, pair]);
            }
            let group = [vec![8, 1, 2, 3]];
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace::{reset, take_trace, with_recording};

                // Only the fourth point requires a spatial orientation.
                // The fifth duplicates the first and owns its group membership.
                let mut plane = input[..4].to_vec();
                plane.push(input[8].clone());
                let trace = |groups: &[Vec<usize>], ids: Option<&[[u64; 5]]>| {
                    reset();
                    let result = with_recording(|| match ids {
                        Some(ids) => hypermesh::convex_hull_with_retained_facts(
                            &context, &plane, groups, ids,
                        ),
                        None => {
                            hypermesh::convex_hull_with_coplanar_groups(&context, &plane, groups)
                        }
                    });
                    assert_eq!(
                        result.unwrap_err(),
                        hypermesh::HypermeshError::DegeneratePointSet
                    );
                    take_trace().operation_count("hyperlimit", "orient3d")
                };
                assert_eq!(trace(&[], None), 1);
                assert_eq!(trace(&[vec![4, 1, 2, 3]], None), 0);
                assert_eq!(trace(&[], Some(&axes[..5])), 0);
                assert_eq!(trace(&[], Some(&generators[..5])), 0);
            }
            for outcome in [
                hypermesh::convex_hull_with_coplanar_groups(&context, &input, &group),
                hypermesh::convex_hull_with_retained_facts(&context, &input, &[], &axes),
                hypermesh::convex_hull_with_retained_facts(&context, &input, &[], &generators),
            ] {
                let hull = outcome.unwrap();
                assert_eq!(hull.certainty, reference.certainty);
                assert_eq!(
                    hull.value.construction_evidence(),
                    reference.value.construction_evidence()
                );
                assert!(
                    hull.value == reference.value,
                    "a true incidence changed hull rows"
                );
                check_set(&input, &hull.value, &corners, &shift, &context).unwrap();
            }
        }
    }
}

/// Intersect the unit-sphere hull with its enclosing cube, convert the single
/// bounded output, then use its vertices as hull input and check both boundaries.
#[test]
fn hull_output_continues_through_a_boolean_and_another_hull() {
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let (input, corners) = cloud(true, &r(0), 0);
    let hull = hypermesh::convex_hull(&context, &input).unwrap();
    let (box_points, _) = cloud(false, &r(0), 0);
    let enclosing = hypermesh::convex_hull(&context, &box_points).unwrap();
    assert_eq!(hull.certainty, MeshCertainty::Certified);
    assert_eq!(enclosing.certainty, MeshCertainty::Certified);
    let result = hypermesh::boolean(
        &context,
        &[hull.value.as_ref(), enclosing.value.as_ref()],
        hypermesh::BooleanProgram::Operation(hypermesh::BooleanOp::Intersection),
    )
    .unwrap();
    assert_eq!(result.certainty, MeshCertainty::Certified);
    let intersection = TriangleMesh::try_from(result.value).unwrap();
    // Unit-sphere points lie in [-1,1]^3. The independent halfspace oracle
    // and every known extreme point prove the intended convex intersection.
    check_set(&input, &intersection, &corners, &r(0), &context).unwrap();
    let next = hypermesh::convex_hull(&context, &intersection.positions).unwrap();
    assert_eq!(next.certainty, MeshCertainty::Certified);
    check_set(&input, &next.value, &corners, &r(0), &context).unwrap();
}

/// Exercise exact distinct vertices at scales that stress binary64 scheduling,
/// from underflow through overflow. Check support planes and repeated row order.
#[test]
fn rounded_or_unavailable_scheduling_keys_do_not_merge_exact_vertices() {
    let context = MeshContext::new(PredicatePolicy::STRICT);
    for exponent in [-1100, -600, 60, 1100] {
        let scale = Real::from(2).powi(exponent.into()).unwrap();
        let input = vec![
            Point3::new(r(0), r(0), r(0)),
            Point3::new(scale.clone(), r(0), r(0)),
            Point3::new(r(0), scale.clone(), r(0)),
            Point3::new(r(0), r(0), scale.clone()),
            Point3::new(scale.clone(), scale.clone(), scale.clone()),
            Point3::new(scale.clone(), -scale, r(0)),
        ];
        let first = hypermesh::convex_hull(&context, &input).unwrap();
        assert_eq!(first.certainty, MeshCertainty::Certified);
        check_set(&input, &first.value, &input, &r(0), &context).unwrap();
        let next = hypermesh::convex_hull(&context, &input).unwrap();
        assert_eq!(next.certainty, first.certainty);
        assert!(next.value == first.value);
    }
}
