//! Exact moving-frame sweeps whose walls bow between parallel caps.
//! Admission must follow the oriented motion and the selected spatial
//! and parameter-space intervals on each connector.

use hyperbrep::*;
use serde_json::Value;
use std::cmp::Ordering;

/// Map (x, y) to (x, y + 2s t x + 2t(1-t), 4t), where s is the
/// shear control. The section determinant is one throughout.
fn frame(shear: i32) -> RationalBezierSweepFrame {
    RationalBezierSweepFrame::try_new(
        vec![
            Point3::origin(),
            Point3::new(0.into(), 1.into(), 2.into()),
            Point3::new(0.into(), 0.into(), 4.into()),
        ],
        [0, shear, 2 * shear]
            .map(|j| Vector3::from_xyz(1.into(), j.into(), 0.into()))
            .to_vec(),
        vec![Vector3::y(); 3],
        vec![Real::one(); 3],
    )
    .unwrap()
}

/// Center a counterclockwise rectangle on the frame origin.
fn rect(w: i32, h: i32) -> Vec<Point2> {
    [(-w, -h), (w, -h), (w, h), (-w, h)]
        .map(|(x, y)| Point2::new(x.into(), y.into()))
        .to_vec()
}

/// Probe one unscaled section with x = 1 at t = 1/2 and both
/// cap planes. A hole removes the centered 2 by 2 rectangle.
fn check(model: &Model, w: i32, h: i32, shear: i32, hole: bool) {
    let solid = model.solids().next().unwrap();
    let expected = Real::from(16 * (w * h - i32::from(hole)));
    assert_eq!(
        hyperlimit::compare_reals(&solid.volume().unwrap(), &expected, STRICT_PREDICATES).value(),
        Some(Ordering::Equal)
    );
    let half = |n: i32| (Real::from(n) / Real::from(2)).unwrap();
    for (x, y, expected) in [
        (
            0,
            0,
            if hole {
                SolidPointLocation::Outside
            } else {
                SolidPointLocation::Inside
            },
        ),
        (
            1,
            0,
            if hole {
                SolidPointLocation::Boundary
            } else {
                SolidPointLocation::Inside
            },
        ),
        (1, h, SolidPointLocation::Boundary),
        (1, h + 1, SolidPointLocation::Outside),
        (w, 0, SolidPointLocation::Boundary),
    ] {
        let p = Point3::new(x.into(), half(2 * (y + shear * x) + 1), 2.into());
        assert_eq!(solid.classify_point(&p).unwrap(), expected);
    }
    for (z, location) in [
        (-1, SolidPointLocation::Outside),
        (0, SolidPointLocation::Boundary),
        (4, SolidPointLocation::Boundary),
        (5, SolidPointLocation::Outside),
    ] {
        let p = Point3::new(2.into(), (z * shear).into(), z.into());
        assert_eq!(solid.classify_point(&p).unwrap(), location);
    }
}

/// Cross the raw admission boundary and check deterministic serialization
/// independently of the geometric expectations.
fn replay(data: &Value) -> Model {
    let model = RawModel::from_json(&data.to_string(), &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(
        serde_json::from_str::<Value>(&model.to_json().unwrap()).unwrap(),
        *data
    );
    model
}

/// Both zero and negative chord-fan volumes can occur for an outward
/// sweep. Starting every side loop one edge later changes that surrogate.
#[test]
fn shear_keeps_outward_orientation_across_wire_rotations() {
    for (w, h, shear, hole) in [
        (3, 1, 1, false),
        (5, 1, 1, false),
        (5, 1, -1, false),
        (10, 2, 2, true),
    ] {
        let shape = if hole {
            builder::sweep_moving_frame_region(&rect(w, h), &[rect(1, 1)], frame(shear))
        } else {
            builder::sweep_moving_frame(&rect(w, h), frame(shear))
        }
        .unwrap();
        check(shape.model(), w, h, shear, hole);
        let mut data: Value = serde_json::from_str(&shape.model().to_json().unwrap()).unwrap();
        for _ in 0..4 {
            check(&replay(&data), w, h, shear, hole);
            // Each cap has one loop per profile contour.
            let cap_wires = if hole { 4 } else { 2 };
            for wire in &mut data["wires"].as_array_mut().unwrap()[cap_wires..] {
                wire["edge_uses"].as_array_mut().unwrap().rotate_left(1);
            }
        }
    }
}

/// Keep both caps and the represented solid fixed. Encode selected
/// carriers on a longer quadratic parameterized by t = 2r - 1/2.
/// The retained interval is then r in [1/4, 3/4]. The spatial edge
/// parameter and the wall's second chart coordinate are independent.
fn trimmed(extend_edges: bool, extend_walls: bool, shear: i32) -> Value {
    let original = builder::sweep_moving_frame(&rect(5, 1), frame(shear)).unwrap();
    let half = |n: i32| (Real::from(n) / Real::from(2)).unwrap();
    let full = RationalBezierSweepFrame::try_new(
        [(-3, -2), (5, 2), (-3, 6)]
            .map(|(y, z)| Point3::new(0.into(), half(y), z.into()))
            .to_vec(),
        [-shear, shear, 3 * shear]
            .map(|j| Vector3::from_xyz(1.into(), j.into(), 0.into()))
            .to_vec(),
        vec![Vector3::y(); 3],
        vec![Real::one(); 3],
    )
    .unwrap();
    let extended = builder::sweep_moving_frame(&rect(5, 1), full).unwrap();
    let archive =
        |body: &BodySet| serde_json::from_str::<Value>(&body.model().to_json().unwrap()).unwrap();
    let mut data = archive(&original);
    let source = archive(&extended);
    let quarter = |n: i32| (Real::from(n) / Real::from(4)).unwrap();
    let mut connectors = Vec::new();
    for (index, edge) in data["edges"].as_array().unwrap().iter().enumerate() {
        let curve = edge["curve"].as_u64().unwrap() as usize;
        if data["curves"][curve].get("RationalBezier").is_some() {
            connectors.push((index, curve));
        }
    }
    assert_eq!(connectors.len(), 4);
    if extend_edges {
        for &(index, curve) in &connectors {
            data["curves"][curve] = source["curves"][curve].clone();
            for (bound, n) in [1, 3].into_iter().enumerate() {
                data["edges"][index]["domain"][bound]["Scalar"] =
                    serde_json::to_value(quarter(n)).unwrap();
            }
        }
        for usage in data["edge_uses"].as_array_mut().unwrap() {
            if connectors
                .iter()
                .any(|(index, _)| usage["edge"].as_u64().unwrap() as usize == *index)
            {
                let reversed = usage["direction"] == "Reversed";
                let map = &mut usage["parameter_correspondence"]["Affine"];
                map["scale"] = serde_json::to_value(half(if reversed { -1 } else { 1 })).unwrap();
                map["offset"] =
                    serde_json::to_value(quarter(if reversed { 3 } else { 1 })).unwrap();
            }
        }
    }
    if extend_walls {
        for (index, surface) in data["surfaces"]
            .as_array_mut()
            .unwrap()
            .iter_mut()
            .enumerate()
        {
            if surface.get("RationalBezier").is_some() {
                *surface = source["surfaces"][index].clone();
            }
        }
        // The first eight pcurves belong to the two planar caps.
        for pcurve in &mut data["pcurves"].as_array_mut().unwrap()[8..] {
            for endpoint in ["start", "end"] {
                let y = &mut pcurve["Line"][endpoint][1];
                let v: Real = serde_json::from_value(y.take()).unwrap();
                *y = serde_json::to_value(quarter(1) + v * half(1)).unwrap();
            }
        }
    }
    data
}

/// The unrestricted quadratic extends two units beyond each cap.
/// Neither the extra volume nor the extra material belongs to this body.
#[test]
fn selected_connector_interval_bounds_volume_and_material() {
    for shear in [0, -1] {
        let data = trimmed(true, true, shear);
        let model = replay(&data);
        check(&model, 5, 1, shear, false);
        let image = model
            .transformed(&Matrix4::affine_nonuniform_scale([
                (-2).into(),
                2.into(),
                2.into(),
            ]))
            .unwrap();
        let json = image.to_json().unwrap();
        let restored = replay(&serde_json::from_str(&json).unwrap());
        for moved in [&image, &restored] {
            let solid = moved.solids().next().unwrap();
            assert_eq!(
                hyperlimit::compare_reals(
                    &solid.volume().unwrap(),
                    &Real::from(640),
                    STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            assert_eq!(
                solid
                    .classify_point(&Point3::new(0.into(), 0.into(), (-2).into()))
                    .unwrap(),
                SolidPointLocation::Outside
            );
        }
    }
}

/// Restricting only the edge or only the tensor must select the
/// same wall. The two parameter intervals need separate tiling proofs.
#[test]
fn edge_and_wall_intervals_can_differ() {
    for (edge, wall) in [(false, true), (true, false)] {
        let data = trimmed(edge, wall, 0);
        check(&replay(&data), 5, 1, 0, false);
    }
}

/// Split the restricted trajectory in its spatial source chart.
/// Its two children must tile the selected interval on cold replay.
#[test]
fn selected_connector_survives_subdivision() {
    for (edge, wall) in [(true, true), (true, false), (false, true)] {
        let model = replay(&trimmed(edge, wall, -1));
        let path = model
            .edges()
            .find(|e| e.curve().kind() == Curve3Kind::RationalBezier)
            .unwrap();
        let split = path
            .split((Real::from(3) / Real::from(8)).unwrap().into())
            .unwrap();
        check(split.model(), 5, 1, -1, false);
        let data = serde_json::from_str(&split.model().to_json().unwrap()).unwrap();
        check(&replay(&data), 5, 1, -1, false);
    }
}

/// An inconsistent connector endpoint must fail before material or
/// volume can be queried. Its unmodified archive remains reusable.
#[test]
fn inconsistent_spatial_trim_is_rejected() {
    let data = trimmed(true, true, 0);
    let mut damaged = data.clone();
    let id = data["edges"]
        .as_array()
        .unwrap()
        .iter()
        .position(|e| {
            data["curves"][e["curve"].as_u64().unwrap() as usize]
                .get("RationalBezier")
                .is_some()
        })
        .unwrap();
    damaged["edges"][id]["domain"][1]["Scalar"] = serde_json::to_value(Real::one()).unwrap();
    let err = RawModel::from_json(&damaged.to_string(), &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap_err();
    assert!(
        matches!(
            err,
            PersistenceError::Build(BuildError::EdgeEndpointMismatch {
                endpoint: Endpoint::End
            })
        ),
        "{err:?}"
    );
    check(&replay(&data), 5, 1, 0, false);
}

/// Record strict comparison work for a complete path and a trimmed
/// one under both ambient policies, excluding fixture preparation.
#[cfg(feature = "dispatch-trace")]
#[test]
fn moving_sweep_admission_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        for trim in [false, true] {
            let data = trimmed(trim, trim, -1);
            dispatch_trace::reset();
            let receipt = hypercurve::evaluate_under(policy, || {
                dispatch_trace::with_recording(|| check(&replay(&data), 5, 1, -1, false));
                dispatch_trace::take_trace().path_count(
                    "hyperlimit",
                    "compare_reals",
                    "exact-rational",
                )
            });
            assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
            assert_eq!(receipt.into_unverified(), if trim { 2708 } else { 1972 });
        }
    }
}

/// Interpolate the identity and the matrix with rows (-m, -e), (1, -m).
/// The area factor is (1 - (1 + m)t)² + e t², at height 3t.
fn turning_frame(m: i32, e: Real) -> Result<RationalBezierSweepFrame, ConstructionError> {
    RationalBezierSweepFrame::try_new(
        vec![Point3::origin(), Point3::new(0.into(), 0.into(), 3.into())],
        vec![
            Vector3::x(),
            Vector3::from_xyz((-m).into(), 1.into(), 0.into()),
        ],
        vec![Vector3::y(), Vector3::from_xyz(-e, (-m).into(), 0.into())],
        vec![Real::from(7); 2],
    )
}

/// A zero middle coefficient and positive ends give a positive
/// determinant on the entire closed interval.
#[test]
fn zero_interior_area_control_keeps_the_sweep_regular() {
    let frame = turning_frame(0, Real::one()).unwrap();
    let body = builder::sweep_moving_frame(&rect(1, 1), frame).unwrap();
    assert_eq!(
        body.bodies().next().unwrap().volume().unwrap(),
        Real::from(8)
    );
}

/// A negative middle Bernstein coefficient still permits a regular
/// sweep through a narrow positive section. At height one the two
/// profile coordinates map to (-e y/3, x/3).
#[test]
fn negative_area_control_preserves_a_thin_swept_hole() {
    let e = (Real::one() / Real::from(1_000_000_000_000i64)).unwrap();
    let frame = turning_frame(2, e.clone()).unwrap();
    let body = builder::sweep_moving_frame_region(&rect(2, 2), &[rect(1, 1)], frame).unwrap();
    let model = replay(&serde_json::from_str(&body.model().to_json().unwrap()).unwrap());
    let solid = model.solids().next().unwrap();
    assert_eq!(
        solid.volume().unwrap(),
        Real::from(12) * (Real::from(3) + &e)
    );
    use SolidPointLocation::*;
    for (k, expected) in [
        (0, Outside),
        (2, Boundary),
        (3, Inside),
        (4, Boundary),
        (5, Outside),
    ] {
        let p = Point3::new(
            (&e * Real::from(k) / Real::from(6)).unwrap(),
            0.into(),
            1.into(),
        );
        assert_eq!(solid.classify_point(&p).unwrap(), expected);
    }
}

/// Positive endpoint values can hide a double root at 1/3 or
/// two simple roots enclosing a narrow interval of reversed material.
#[test]
fn interior_frame_collapse_and_reversal_are_rejected() {
    for e in [
        Real::zero(),
        (-Real::one() / Real::from(1_000_000_000_000i64)).unwrap(),
    ] {
        assert_eq!(
            turning_frame(2, e).unwrap_err(),
            ConstructionError::NonPositiveSweepFrameArea
        );
    }
}

#[cfg(not(target_arch = "wasm32"))]
#[path = "support/model_replay.rs"]
mod model_replay;

/// Use the quadratic axes (1-2t, t²) and (-e t², 1-2t).
/// Their determinant is (1-2t)² + e t⁴, with negative middle
/// Bernstein coefficient. At e = 0 the section collapses at t = 1/2.
fn quadratic_frame(e: i32) -> Result<RationalBezierSweepFrame, ConstructionError> {
    RationalBezierSweepFrame::try_new(
        [0, 3, 6]
            .map(|z| Point3::new(0.into(), 0.into(), z.into()))
            .to_vec(),
        vec![
            Vector3::x(),
            Vector3::zero(),
            Vector3::from_xyz((-1).into(), 1.into(), 0.into()),
        ],
        vec![
            Vector3::y(),
            Vector3::zero(),
            Vector3::from_xyz((-e).into(), (-1).into(), 0.into()),
        ],
        vec![Real::one(); 3],
    )
}

/// At height 3 the section is a square of half width 1/4. The
/// mean area scale is 1/3 + 1/5. Check a reflected image as well.
fn verify_quartic(json: &str) {
    let model = RawModel::from_json(json, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(model.to_json().unwrap(), json);
    let image = model
        .transformed(&Matrix4::affine_nonuniform_scale([
            (-2).into(),
            3.into(),
            1.into(),
        ]))
        .unwrap();
    for (body, sx, det) in [(&model, 1, 1), (&image, -2, 6)] {
        let solid = body.solids().next().unwrap();
        assert_eq!(
            solid.volume().unwrap(),
            (Real::from(64 * det) / Real::from(5)).unwrap()
        );
        use SolidPointLocation::*;
        for (i, loc) in [(0, Inside), (1, Boundary), (2, Outside)] {
            let x = (Real::from(i * sx) / Real::from(4)).unwrap();
            assert_eq!(
                solid
                    .classify_point(&Point3::new(x, 0.into(), 3.into()))
                    .unwrap(),
                loc
            );
        }
    }
}

/// Exercise the root count under either ambient policy. Its exact
/// polynomial arithmetic does not consume refinements or promotions.
#[test]
fn quartic_area_requires_a_root_free_interval() {
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let receipt = hypercurve::evaluate_under(policy, || {
            let attempt = OperationContext::strict(WorkBudget {
                refinements: 0,
                promotions: 0,
            })
            .evaluate(|| quadratic_frame(1));
            let frame = attempt.result.unwrap().unwrap();
            let body = builder::sweep_moving_frame(&rect(1, 1), frame).unwrap();
            verify_quartic(&body.model().to_json().unwrap());
            assert_eq!(
                quadratic_frame(0).unwrap_err(),
                ConstructionError::NonPositiveSweepFrameArea
            );
        });
        assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
    }
}

/// Recover the section proof from the cap and connector records in
/// another process before applying the reflected transform.
#[cfg(not(target_arch = "wasm32"))]
#[test]
fn quartic_frame_replays_in_a_fresh_process() {
    model_replay::in_both(
        "quartic_frame_replays_in_a_fresh_process",
        "CSGRS_QUARTIC_FRAME",
        || {
            builder::sweep_moving_frame(&rect(1, 1), quadratic_frame(1).unwrap())
                .unwrap()
                .model()
                .to_json()
                .unwrap()
        },
        verify_quartic,
    );
}
