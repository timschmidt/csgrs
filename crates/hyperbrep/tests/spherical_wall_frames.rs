//! Replay exact sphere/cylinder Boolean shells with independent wall charts.
use hyperbrep::*;
use serde_json::{Value, json};

/// On alternating wall faces replace (x,y,z) by (y,x,−z) and raise the
/// cylinder origin by seven. Reversing both chart directions preserves
/// outward orientation. Keep the spatial edges, maps and trims fixed.
fn change_wall_frames(model: &Model, first: bool) -> Value {
    let mut raw: Value = serde_json::from_str(&model.to_json().unwrap()).unwrap();
    let surfaces = raw["surfaces"].as_array_mut().unwrap();
    let source = surfaces
        .iter()
        .position(|s| s.get("Cylinder").is_some())
        .unwrap();
    let alternate = surfaces.len();
    let mut shifted = surfaces[source].clone();
    let cylinder = &mut shifted["Cylinder"];
    let r = Real::from;
    let original: Real = serde_json::from_value(cylinder["origin"][2].clone()).unwrap();
    cylinder["origin"][2] = json!(original + r(7));
    cylinder["x"] = json!([r(0), r(1), r(0)]);
    cylinder["y"] = json!([r(1), r(0), r(0)]);
    cylinder["axis"] = json!([r(0), r(0), r(-1)]);
    surfaces.push(shifted);
    let index = |id: &Value| usize::try_from(id.as_u64().unwrap()).unwrap();
    let mut wall = 0;
    for i in 0..raw["faces"].as_array().unwrap().len() {
        let face = &mut raw["faces"][i];
        if face["surface"] != source {
            continue;
        }
        let change = (wall % 2 == 0) == first;
        wall += 1;
        if !change {
            continue;
        }
        face["surface"] = json!(alternate);
        let wire = index(&face["outer"]);
        let uses = raw["wires"][wire]["edge_uses"].as_array().unwrap().clone();
        for usage in uses {
            let pcurve = index(&raw["edge_uses"][index(&usage)]["pcurve"]);
            let line = &mut raw["pcurves"][pcurve]["Line"];
            for endpoint in ["start", "end"] {
                let [u, v]: [Real; 2] = serde_json::from_value(line[endpoint].clone()).unwrap();
                line[endpoint] = json!([
                    (Real::pi() / r(2)).unwrap() - u + Real::tau() * r(3),
                    r(7) - v
                ]);
            }
        }
    }
    assert!(wall >= 4);
    raw
}

/// Compare exact real values without requiring identical expression trees.
fn equal_volume(model: &Model, expected: &Real) {
    let actual = model
        .solids()
        .map(|s| s.volume().unwrap())
        .fold(Real::zero(), |a, b| a + b);
    assert_eq!(
        hyperlimit::compare_reals(&actual, expected, STRICT_PREDICATES).value(),
        Some(std::cmp::Ordering::Equal)
    );
}

/// A probe can belong to at most one of the disjoint components.
fn location(model: &Model, x: Real, z: Real) -> SolidPointLocation {
    let point = Point3::new(x, 0.into(), z);
    let mut hits = model
        .solids()
        .map(|s| s.classify_point(&point).unwrap())
        .filter(|&v| v != SolidPointLocation::Outside);
    let first = hits.next().unwrap_or(SolidPointLocation::Outside);
    assert_eq!(hits.next(), None);
    first
}

/// The cylinder runs from zero or −4 to four. On the positive side the
/// common cross section has squared radius four up to √5, then 9−z²
/// up to three. Integrating yields (54−10√5)π/3 for that half.
fn check_walls(centered: bool) {
    use SolidPointLocation::*;
    let r = Real::from;
    let sphere = builder::sphere(r(3)).unwrap();
    let height = if centered { 8 } else { 4 };
    let cylinder = builder::cylinder(r(2), r(height)).unwrap();
    let cylinder = if centered {
        cylinder
            .transformed(&Matrix4::affine_translation([r(0), r(0), r(-4)]))
            .unwrap()
    } else {
        cylinder
    };
    let h = r(5).sqrt().unwrap();
    let common = ((r(54) - r(10) * &h) * Real::pi() / r(3)).unwrap() * r(height / 4);
    let ball = r(36) * Real::pi();
    let tube = r(4 * height) * Real::pi();
    for (name, body, volume, states, components) in [
        (
            "intersection",
            boolean::intersection(&sphere, &cylinder),
            common.clone(),
            [Inside, Outside, Outside, Boundary],
            1,
        ),
        (
            "union",
            boolean::union(&sphere, &cylinder),
            &ball + &tube - &common,
            [Inside, Inside, Inside, Inside],
            1,
        ),
        (
            "sphere difference",
            boolean::difference(&sphere, &cylinder),
            &ball - &common,
            [Outside, Inside, Outside, Outside],
            1,
        ),
        (
            "cylinder difference",
            boolean::difference(&cylinder, &sphere),
            &tube - &common,
            [Outside, Outside, Inside, Boundary],
            if centered { 2 } else { 1 },
        ),
    ] {
        let body = body.unwrap();
        for first in [false, true] {
            let raw = change_wall_frames(body.model(), first);
            let model = RawModel::from_json(&raw.to_string(), &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap_or_else(|e| panic!("{name}, reversed first wall {first}: {e:?}"));
            assert_eq!(model.counts().solids, components);
            equal_volume(&model, &volume);
            // The first three probes lie in both operands, only the ball
            // and only the cylinder. The fourth is the ball's upper pole.
            for ((x, z), expected) in [(0, 2), (5, 2), (0, 7), (0, 6)].into_iter().zip(states) {
                assert_eq!(
                    location(&model, (r(x) / r(2)).unwrap(), (r(z) / r(2)).unwrap()),
                    expected,
                    "{name} ({x}/2,{z}/2)"
                );
            }
            assert_eq!(location(&model, r(4), r(1)), Outside);
            assert_eq!(location(&model, r(2), h.clone()), Boundary);
            if centered {
                assert_eq!(location(&model, r(2), -h.clone()), Boundary);
                assert_eq!(location(&model, r(0), (-r(7) / r(2)).unwrap()), states[2]);
            } else {
                assert_eq!(location(&model, r(0), r(-1)), states[1]);
            }
            let text = model.to_json().unwrap();
            let replay = RawModel::from_json(&text, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(replay.to_json().unwrap(), text);
            equal_volume(&replay, &volume);
        }
    }
}

/// One cap and one disk with both choices of the wall reference axis.
#[test]
fn spherical_caps_accept_both_wall_reference_axes() {
    check_walls(false);
}

/// Two latitudes, including disjoint end walls and both component solids.
#[test]
fn two_latitudes_accept_both_wall_reference_axes() {
    check_walls(true);
}

/// Construct an intersection with an opposed first wall for cold replay
/// and for independent damage to the second chart.
fn capped_intersection() -> Value {
    let sphere = builder::sphere(3.into()).unwrap();
    let cylinder = builder::cylinder(2.into(), 4.into()).unwrap();
    change_wall_frames(
        boolean::intersection(&sphere, &cylinder).unwrap().model(),
        true,
    )
}

/// A nearby wall with the wrong radius cannot inherit the original rim.
#[test]
fn damaged_wall_fails_without_poisoning_retry() {
    let raw = capped_intersection();
    let mut bad = raw.clone();
    let tiny = (Real::one() / Real::from(1_000_000_000_000i64)).unwrap();
    bad["surfaces"].as_array_mut().unwrap().last_mut().unwrap()["Cylinder"]["radius"] =
        json!(Real::from(2) + tiny);
    let load = |input: &Value| {
        RawModel::from_json(&input.to_string(), &ArchiveLimits::default())
            .unwrap()
            .validate()
    };
    let error = load(&bad).unwrap_err();
    assert!(
        matches!(
            error,
            PersistenceError::Build(BuildError::EdgeUseSupportMismatch)
        ),
        "{error:?}"
    );
    let model = load(&raw).unwrap();
    assert_eq!(
        location(&model, 2.into(), 1.into()),
        SolidPointLocation::Boundary
    );
}

#[cfg(not(target_arch = "wasm32"))]
#[path = "support/model_replay.rs"]
mod model_replay;

/// Verify the changed chart in a fresh process, reflect the model
/// across the equator and recheck the reflected wall after replay.
#[cfg(not(target_arch = "wasm32"))]
#[test]
fn cold_cap_replay_and_reflection() {
    model_replay::in_both(
        "cold_cap_replay_and_reflection",
        "HYPERBREP_WALL_CHART_RECEIVER",
        || capped_intersection().to_string(),
        |text| {
            let load = |text: &str| {
                RawModel::from_json(text, &ArchiveLimits::default())
                    .unwrap()
                    .validate()
                    .unwrap()
            };
            let model = load(text);
            let reflected = model
                .transformed(&Matrix4::affine_nonuniform_scale([
                    1.into(),
                    1.into(),
                    (-1).into(),
                ]))
                .unwrap();
            let cold = load(&reflected.to_json().unwrap());
            let x = Real::from(2);
            let tiny = (Real::one() / Real::from(1_000_000_000_000i64)).unwrap();
            for (radius, state) in [
                (&x - &tiny, SolidPointLocation::Inside),
                (x.clone(), SolidPointLocation::Boundary),
                (&x + &tiny, SolidPointLocation::Outside),
            ] {
                assert_eq!(location(&cold, radius, (-1).into()), state);
            }
            equal_volume(&cold, &model.solids().next().unwrap().volume().unwrap());
        },
    );
}

/// Pin real comparisons for the original common-frame cap and two-ended
/// union. Record only archive admission, measurement and reserialization.
#[cfg(feature = "dispatch-trace")]
#[test]
fn common_frame_replay_keeps_exact_comparisons() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let receipt = hypercurve::evaluate_under(policy, || {
            let sphere = builder::sphere(3.into()).unwrap();
            let short = builder::cylinder(2.into(), 4.into()).unwrap();
            let long = builder::cylinder(2.into(), 8.into())
                .unwrap()
                .transformed(&Matrix4::affine_translation([
                    0.into(),
                    0.into(),
                    (-4).into(),
                ]))
                .unwrap();
            for (body, certified, rational) in [
                (boolean::intersection(&sphere, &short), 765, 417),
                (boolean::union(&sphere, &long), 1607, 733),
            ] {
                let text = body.unwrap().model().to_json().unwrap();
                dispatch_trace::reset();
                dispatch_trace::with_recording(|| {
                    let model = RawModel::from_json(&text, &ArchiveLimits::default())
                        .unwrap()
                        .validate()
                        .unwrap();
                    for solid in model.solids() {
                        solid.volume().unwrap();
                    }
                    assert_eq!(model.to_json().unwrap(), text);
                });
                let trace = dispatch_trace::take_trace();
                let count = |path| trace.path_count("hyperlimit", "compare_reals", path);
                assert_eq!(count("certified-real-ordering"), certified);
                assert_eq!(count("exact-rational"), rational);
            }
        });
        assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
    }
}
