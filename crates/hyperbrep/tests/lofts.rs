//! A quarter turn gives a nonplanar bilinear wall with two inequivalent
//! triangle fans. Neither diagonal belongs to the loft definition.

use hyperbrep::*;
use serde_json::Value;
use std::cmp::Ordering;

/// Turn the long axis of a centered rectangle by a signed quarter turn
/// every three units. The third section retains the half-turn indexing.
fn twisted(turn: i32, count: usize) -> BodySet {
    let sections = (0..count)
        .map(|i| LoftSection {
            z: Real::from(3 * i as i32),
            profile: [(-5, -1), (5, -1), (5, 1), (-5, 1)]
                .map(|(x, y)| {
                    let (x, y) = match i {
                        0 => (x, y),
                        1 => (-turn * y, turn * x),
                        2 => (-x, -y),
                        _ => unreachable!(),
                    };
                    Point2::new(x.into(), y.into())
                })
                .to_vec(),
        })
        .collect::<Vec<_>>();
    builder::loft(&sections).unwrap()
}

/// At fraction t the section map is (1-t)I + tR for a quarter turn R.
/// Its determinant is (1-t)² + t², so the integrated area times height
/// is 20 × (2/3) × 3 per span. Probe the first wall at half height and
/// distinguish an interior seam from the final cap.
fn check(model: &Model, turn: i32, count: usize, scale: i32) {
    let solid = model.solids().next().unwrap();
    let expected = Real::from(40 * (count as i32 - 1) * scale.abs().pow(3));
    assert_eq!(
        hyperlimit::compare_reals(&solid.volume().unwrap(), &expected, STRICT_PREDICATES).value(),
        Some(Ordering::Equal)
    );
    let half = |n: i32| (Real::from(n) / Real::from(2)).unwrap();
    for (y, location) in [
        (0, SolidPointLocation::Inside),
        (1, SolidPointLocation::Boundary),
        (2, SolidPointLocation::Outside),
    ] {
        let point = Point3::new(
            half(-turn * y * scale),
            half(y * scale.abs()),
            half(3 * scale.abs()),
        );
        assert_eq!(solid.classify_point(&point).unwrap(), location);
    }
    let seam = Point3::new(0.into(), 0.into(), (3 * scale.abs()).into());
    assert_eq!(
        solid.classify_point(&seam).unwrap(),
        if count == 2 {
            SolidPointLocation::Boundary
        } else {
            SolidPointLocation::Inside
        }
    );
}

/// Construct both handed twists, then check the reflected, scaled model
/// both with its transported proof and with a freshly reconstructed proof.
#[test]
fn quarter_turns_preserve_outward_orientation() {
    for count in [2, 3] {
        for turn in [1, -1] {
            let body = twisted(turn, count);
            check(body.model(), turn, count, 1);
            let moved = body
                .model()
                .transformed(&Matrix4::affine_nonuniform_scale([
                    (-2).into(),
                    2.into(),
                    2.into(),
                ]))
                .unwrap();
            check(&moved, turn, count, -2);
            let json = moved.to_json().unwrap();
            let restored = RawModel::from_json(&json, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            check(&restored, turn, count, -2);
            assert_eq!(restored.to_json().unwrap(), json);
        }
    }
}

/// Start every side loop one use later without changing its traversal.
/// This switches the diagonal a vertex fan would choose.
fn rotated_wires(count: usize) -> Value {
    let mut data: Value =
        serde_json::from_str(&twisted(-1, count).model().to_json().unwrap()).unwrap();
    for wire in &mut data["wires"].as_array_mut().unwrap()[2..] {
        wire["edge_uses"].as_array_mut().unwrap().rotate_left(1);
    }
    data
}

/// An arbitrary first edge use cannot change the material side.
#[test]
fn rotating_side_wires_keeps_the_same_solid() {
    for count in [2, 3] {
        let data = rotated_wires(count);
        let restored = RawModel::from_json(&data.to_string(), &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        check(&restored, -1, count, 1);
    }
}

/// Change the spatial height while preserving the chart and traversal.
/// The plane axes lie in xy, so only their origins need to move.
fn change_height(data: &mut Value, factor: i32) {
    let change = |point: &mut Value| {
        let height: Real = serde_json::from_value(point[2].take()).unwrap();
        point[2] = serde_json::to_value(height * Real::from(factor)).unwrap();
    };
    for vertex in data["vertices"].as_array_mut().unwrap() {
        change(&mut vertex["Coordinates"]);
    }
    for curve in data["curves"].as_array_mut().unwrap() {
        for endpoint in ["start", "end"] {
            change(&mut curve["Line"][endpoint]);
        }
    }
    for surface in data["surfaces"].as_array_mut().unwrap() {
        if let Some(plane) = surface.get_mut("Plane") {
            change(&mut plane["origin"]);
        } else {
            for row in surface["RationalBezier"]["control_points"]
                .as_array_mut()
                .unwrap()
            {
                for point in row.as_array_mut().unwrap() {
                    change(point);
                }
            }
        }
    }
}

/// The same diagonal can hide an inward shell after a height reflection
/// with no winding correction. Reject it before publishing any solid.
#[test]
fn inward_twist_cannot_hide_behind_outward_triangle_fans() {
    for count in [2, 3] {
        let mut data = rotated_wires(count);
        change_height(&mut data, -1);
        let result = RawModel::from_json(&data.to_string(), &ArchiveLimits::default())
            .unwrap()
            .validate();
        assert!(
            matches!(
                result,
                Err(PersistenceError::Build(BuildError::InwardSolidShell(_)))
            ),
            "expected inward shell, got {:?}",
            result.err()
        );
    }
}

/// Flattening the two caps destroys the inverse height coordinate.
#[test]
fn coplanar_caps_have_no_solid_volume() {
    let mut data = rotated_wires(2);
    change_height(&mut data, 0);
    let result = RawModel::from_json(&data.to_string(), &ArchiveLimits::default())
        .unwrap()
        .validate();
    assert!(
        matches!(
            result,
            Err(PersistenceError::Build(BuildError::DegenerateShellVolume(
                _
            )))
        ),
        "expected collapsed shell, got {:?}",
        result.err()
    );
}

/// Pin exact comparisons through admission, volume and inverse section
/// classification under both caller policies. Topology stays strict.
#[cfg(feature = "dispatch-trace")]
#[test]
fn loft_admission_and_query_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        for (count, expected) in [(2, 1322), (3, 2414)] {
            dispatch_trace::reset();
            let receipt = hypercurve::evaluate_under(policy, || {
                dispatch_trace::with_recording(|| {
                    let body = twisted(1, count);
                    check(body.model(), 1, count, 1);
                });
                let trace = dispatch_trace::take_trace();
                trace.path_count("hyperlimit", "compare_reals", "exact-rational")
            });
            assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
            assert_eq!(receipt.into_unverified(), expected);
        }
    }
}

/// Stretch a square with the matrix [(-2, -e), (1, -2)] then
/// interpolate back. The first span's determinant is (1-3t)² + e t².
fn narrow_sections(e: &Real) -> [LoftSection; 3] {
    let corners = [(-3, -3), (3, -3), (3, 3), (-3, 3)];
    let square = corners
        .map(|(x, y)| Point2::new(x.into(), y.into()))
        .to_vec();
    [
        LoftSection {
            profile: square.clone(),
            z: 0.into(),
        },
        LoftSection {
            profile: corners
                .map(|(x, y)| {
                    Point2::new(Real::from(-2 * x) - e * Real::from(y), (x - 2 * y).into())
                })
                .to_vec(),
            z: 3.into(),
        },
        LoftSection {
            profile: square,
            z: 6.into(),
        },
    ]
}

/// Each corner turns positively even when the two rings turn past
/// a right angle relative to one another. At z = 1 the section is
/// [-e, e] × [-1, 1]. Its integral over the span is 36(3 + e).
#[test]
fn negative_mixed_turn_keeps_strictly_convex_sections() {
    for e in [
        Real::one(),
        (Real::one() / Real::from(1_000_000_000_000i64)).unwrap(),
    ] {
        let sections = narrow_sections(&e);
        for n in [2, 3] {
            let body = builder::loft(&sections[..n]).unwrap();
            let json = body.model().to_json().unwrap();
            let restored = RawModel::from_json(&json, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(restored.to_json().unwrap(), json);
            for model in [body.model(), &restored] {
                let solid = model.solids().next().unwrap();
                assert_eq!(
                    solid.volume().unwrap(),
                    Real::from(if n == 2 { 36 } else { 72 }) * (Real::from(3) + &e)
                );
                use SolidPointLocation::*;
                for z in [1, 5].into_iter().take(n - 1) {
                    for (k, expected) in [(0, Inside), (1, Boundary), (2, Outside)] {
                        assert_eq!(
                            solid
                                .classify_point(&Point3::new(
                                    &e * Real::from(k),
                                    0.into(),
                                    z.into()
                                ))
                                .unwrap(),
                            expected
                        );
                    }
                }
            }
        }
    }
}

/// An isolated flattening and a transient reversal fail even with
/// strictly convex endpoints and a positive average area.
#[test]
fn mixed_turn_rejects_interior_flattening_and_fold() {
    for e in [
        Real::zero(),
        (-Real::one() / Real::from(1_000_000_000_000i64)).unwrap(),
    ] {
        let sections = narrow_sections(&e);
        for n in [2, 3] {
            assert_eq!(
                builder::loft(&sections[..n]).unwrap_err(),
                ConstructionError::IncompatibleLoftSections
            );
        }
    }
}
