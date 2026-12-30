//! Replay partitioned spheres and sphere/cylinder shells in independent charts.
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
        map_wire(&mut raw, wire, |u, v| {
            [
                (Real::pi() / r(2)).unwrap() - u + Real::tau() * r(3),
                r(7) - v,
            ]
        });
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
    equal_measure(&actual, expected);
}

/// Check a measured area or volume with strict mathematical equality.
fn equal_measure(actual: &Real, expected: &Real) {
    assert_eq!(
        hyperlimit::compare_reals(actual, expected, STRICT_PREDICATES).value(),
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

/// Pin real comparisons for the original common-frame caps, band,
/// cylinder intersection and two-ended union. Record only archive
/// admission, measurement and reserialization.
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
                (
                    boolean::intersection(&sphere, &short).unwrap().into_model(),
                    765,
                    417,
                ),
                (
                    boolean::union(&sphere, &long).unwrap().into_model(),
                    1607,
                    733,
                ),
                (partitioned_ball(false), 172, 69),
                (partitioned_ball(true), 261, 122),
                (clipped_ball(), 654, 566),
            ] {
                let text = body.to_json().unwrap();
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

/// Split a radius-five ball at z=3 alone or z=−4 and 3, retaining
/// every face. These non-symmetric cuts detect swapped band bounds.
fn partitioned_ball(band: bool) -> Model {
    let ball = builder::sphere(5.into()).unwrap();
    let z = if band { -4 } else { -6 };
    let slab = builder::cuboid(
        Point3::new((-6).into(), (-6).into(), z.into()),
        Point3::new(6.into(), 6.into(), 3.into()),
    )
    .unwrap();
    let graph =
        boolean::intersection_graph(ball.bodies().next().unwrap(), slab.bodies().next().unwrap())
            .unwrap();
    let result = graph.partition_first_faces().unwrap().into_model();
    assert_eq!(result.faces().count(), if band { 3 } else { 2 });
    result
}

/// Re-express both endpoints of each linear pcurve in one wire.
/// The correspondence to its spatial edge is unchanged.
fn map_wire(raw: &mut Value, wire: usize, map: impl Fn(Real, Real) -> [Real; 2]) {
    let uses: Vec<usize> = serde_json::from_value(raw["wires"][wire]["edge_uses"].clone()).unwrap();
    for usage in uses {
        let pcurve = index(&raw["edge_uses"][usage]["pcurve"]);
        let line = &mut raw["pcurves"][pcurve]["Line"];
        for endpoint in ["start", "end"] {
            let [u, v]: [Real; 2] = serde_json::from_value(line[endpoint].clone()).unwrap();
            line[endpoint] = json!(map(u, v));
        }
    }
}

/// Read an archive index without truncating on 32-bit targets.
fn index(id: &Value) -> usize {
    usize::try_from(id.as_u64().unwrap()).unwrap()
}

/// Move one spherical face to a new frame. With the same pole take
/// (y,−x,z), with opposite poles (y,x,−z). Both preserve orientation.
/// A reversed band exchanges its lower and upper wires.
fn change_poles(raw: &mut Value, face: usize, reverse: bool) {
    let source = index(&raw["faces"][face]["surface"]);
    let mut carrier = raw["surfaces"][source].clone();
    let sphere = &mut carrier["Sphere"];
    let negate = |axis: &Value| {
        let v: [Real; 3] = serde_json::from_value(axis.clone()).unwrap();
        json!(v.map(|x| -x))
    };
    let x = sphere["x"].clone();
    sphere["x"] = sphere["y"].clone();
    if reverse {
        sphere["y"] = x;
        sphere["axis"] = negate(&sphere["axis"]);
    } else {
        sphere["y"] = negate(&x);
    }
    let dest = raw["surfaces"].as_array().unwrap().len();
    raw["surfaces"].as_array_mut().unwrap().push(carrier);
    let record = &mut raw["faces"][face];
    record["surface"] = json!(dest);
    let outer = index(&record["outer"]);
    let inner = record["inner"].get(0).map(index);
    if let Some(top) = inner
        && reverse
    {
        record["outer"] = json!(top);
        record["inner"][0] = json!(outer);
    }
    for wire in [Some(outer), inner].into_iter().flatten() {
        map_wire(raw, wire, |u, v| {
            let phase = (Real::pi() / Real::from(2)).unwrap();
            if reverse {
                [phase - u + Real::tau(), -v]
            } else {
                [u - phase - Real::tau(), v]
            }
        });
    }
}

/// The same public archive admission used after deserializing a model.
fn replay_chart(raw: &Value) -> Result<Model, PersistenceError> {
    RawModel::from_json(&raw.to_string(), &ArchiveLimits::default())?.validate()
}

/// The two cap areas and any intervening band sum to 4πR².
/// The probes include the two poles and both possible trim circles.
fn check_ball(model: &Model) {
    use SolidPointLocation::*;
    let r = Real::from;
    assert_eq!(model.counts().solids, 1);
    equal_volume(model, &(r(500) * Real::pi() / r(3)).unwrap());
    let area = model
        .faces()
        .map(|f| f.area().unwrap())
        .fold(Real::zero(), |a, b| a + b);
    equal_measure(&area, &(r(100) * Real::pi()));
    for (x, z, expected) in [
        (0, -5, Boundary),
        (0, 5, Boundary),
        (4, 3, Boundary),
        (3, -4, Boundary),
        (3, 3, Inside),
        (4, -4, Outside),
    ] {
        assert_eq!(location(model, r(x), r(z)), expected);
    }
}

/// A change to any single cap or band must preserve the complete ball.
/// Rotate the face order to use each chart as the shell reference.
#[test]
fn independent_sphere_charts() {
    for band in [false, true] {
        let ball = partitioned_ball(band);
        let data: Value = serde_json::from_str(&ball.to_json().unwrap()).unwrap();
        for face in 0..ball.faces().count() {
            for reverse in [false, true] {
                let mut raw = data.clone();
                change_poles(&mut raw, face, reverse);
                for _ in 0..ball.faces().count() {
                    let model = replay_chart(&raw).unwrap_or_else(|e| {
                        panic!("band={band} face={face} reverse={reverse}: {e:?}")
                    });
                    check_ball(&model);
                    let bytes = model.to_json().unwrap();
                    assert_eq!(
                        replay_chart(&serde_json::from_str(&bytes).unwrap())
                            .unwrap()
                            .to_json()
                            .unwrap(),
                        bytes
                    );
                    raw["shells"][0].as_array_mut().unwrap().rotate_left(1);
                }
            }
        }
    }
}

/// Clip a radius-five sphere by a radius-three cylinder extending
/// past both poles. Their common rims are at z=±4.
fn clipped_ball() -> Model {
    let ball = builder::sphere(5.into()).unwrap();
    let tube = builder::cylinder(3.into(), 12.into())
        .unwrap()
        .transformed(&Matrix4::affine_translation([
            0.into(),
            0.into(),
            (-6).into(),
        ]))
        .unwrap();
    boolean::intersection(&ball, &tube).unwrap().into_model()
}

/// Two caps of height one plus the central cylinder give
/// 2π(5−1/3) + 72π = 244π/3, with either pole as reference.
#[test]
fn independent_sphere_charts_with_walls() {
    use SolidPointLocation::*;
    let lens = clipped_ball();
    for first in [true, false] {
        let data = change_wall_frames(&lens, first);
        let mut count = 0;
        for (face, record) in data["faces"].as_array().unwrap().iter().enumerate() {
            if data["surfaces"][index(&record["surface"])]
                .get("Sphere")
                .is_none()
            {
                continue;
            }
            count += 1;
            let mut raw = data.clone();
            change_poles(&mut raw, face, true);
            let model = replay_chart(&raw).unwrap();
            equal_volume(
                &model,
                &(Real::from(244) * Real::pi() / Real::from(3)).unwrap(),
            );
            for (x, z, expected) in [
                (0, 0, Inside),
                (3, 4, Boundary),
                (3, -4, Boundary),
                (4, 0, Outside),
                (0, -5, Boundary),
                (1, 5, Outside),
            ] {
                assert_eq!(location(&model, x.into(), z.into()), expected);
            }
        }
        assert_eq!(count, 2);
    }
}

/// Reversing an entire band's chart requires exchanging the boundary
/// roles. A chart with the old wire order is invalid even on a sphere
/// whose spatial edges and edge correspondences still match.
#[test]
fn reversed_band_requires_ordered_trims() {
    let mut raw: Value = serde_json::from_str(&partitioned_ball(true).to_json().unwrap()).unwrap();
    let band = raw["faces"]
        .as_array()
        .unwrap()
        .iter()
        .position(|f| f["inner"].get(0).is_some())
        .unwrap();
    let original = raw["faces"][band].clone();
    change_poles(&mut raw, band, true);
    let mut bad = raw.clone();
    for field in ["outer", "inner"] {
        bad["faces"][band][field] = original[field].clone();
    }
    let error = replay_chart(&bad).unwrap_err();
    assert!(
        matches!(
            error,
            PersistenceError::Build(BuildError::InvalidSphericalTrim(_))
        ),
        "{error:?}"
    );
    let text = raw.to_string();
    let mut limits = ArchiveLimits {
        input_bytes: text.len() - 1,
        ..ArchiveLimits::default()
    };
    assert!(matches!(
        RawModel::from_json(&text, &limits),
        Err(PersistenceError::ResourceLimit(ArchiveLimitExceeded {
            resource: ArchiveResource::InputBytes,
            ..
        }))
    ));
    limits.input_bytes = text.len();
    check_ball(
        &RawModel::from_json(&text, &limits)
            .unwrap()
            .validate()
            .unwrap(),
    );
}

/// Reverse the partition into a void by exchanging the two opposite
/// wire traversals of each rim. A concentric radius-six sphere bounds
/// the material. The radius-five version has no strict clearance.
#[test]
fn mixed_poles_on_a_reversed_void() {
    use SolidPointLocation::*;
    for band in [false, true] {
        let mut raw: Value =
            serde_json::from_str(&partitioned_ball(band).to_json().unwrap()).unwrap();
        let wires = raw["wires"].as_array_mut().unwrap();
        // The partitioner emits the two traversals of each rim together.
        assert_eq!(wires.len(), if band { 4 } else { 2 });
        let (pairs, remainder) = wires.as_chunks_mut::<2>();
        assert!(remainder.is_empty());
        for pair in pairs {
            pair.swap(0, 1);
        }
        for face in raw["faces"].as_array_mut().unwrap() {
            face["orientation"] = json!("Reversed");
        }
        change_poles(&mut raw, 0, true);
        let surface = raw["surfaces"].as_array().unwrap().len();
        let outer = raw["surfaces"][0].clone();
        raw["surfaces"].as_array_mut().unwrap().push(outer);
        let faces = raw["faces"].as_array_mut().unwrap();
        let id = faces.len();
        faces.push(json!({"surface":surface,"orientation":"Forward","outer":null,"inner":[]}));
        raw["shells"].as_array_mut().unwrap().push(json!([id]));
        raw["solids"] = json!([{"outer":1,"voids":[0]}]);
        let error = replay_chart(&raw).unwrap_err();
        assert!(
            matches!(
                error,
                PersistenceError::Build(BuildError::VoidShellOutside(_))
            ),
            "{error:?}"
        );
        raw["surfaces"][surface]["Sphere"]["radius"] = json!(Real::from(6));
        let model = replay_chart(&raw).unwrap();
        equal_volume(
            &model,
            &(Real::from(364) * Real::pi() / Real::from(3)).unwrap(),
        );
        assert_eq!(location(&model, 0.into(), 0.into()), Outside);
        assert_eq!(location(&model, 4.into(), 3.into()), Boundary);
        assert_eq!(location(&model, 4.into(), 4.into()), Inside);
        assert_eq!(location(&model, 0.into(), 6.into()), Boundary);
        let face = if band {
            band_face(&model)
        } else {
            large_cap(&model)
        };
        let split = latitude_cut(face, 0, SurfaceIntersectionOperand::First).unwrap();
        let replay =
            replay_chart(&serde_json::from_str(&split.model().to_json().unwrap()).unwrap())
                .unwrap();
        equal_volume(
            &replay,
            &(Real::from(364) * Real::pi() / Real::from(3)).unwrap(),
        );
        assert_eq!(location(&replay, 5.into(), 0.into()), Boundary);
    }
}

/// Start in a fresh process with one changed cap and band. Reflect
/// across the equator, subtract a unit ball and verify both boundaries.
#[cfg(not(target_arch = "wasm32"))]
#[test]
fn cold_polar_chart_subtraction() {
    model_replay::in_both(
        "cold_polar_chart_subtraction",
        "HYPERBREP_POLAR_RECEIVER",
        || {
            let mut raw: Value =
                serde_json::from_str(&partitioned_ball(true).to_json().unwrap()).unwrap();
            change_poles(&mut raw, 0, true);
            change_poles(&mut raw, 1, false);
            raw.to_string()
        },
        |text| {
            let model = RawModel::from_json(text, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            let reflected = model
                .transformed(&Matrix4::affine_nonuniform_scale([
                    1.into(),
                    1.into(),
                    (-1).into(),
                ]))
                .unwrap();
            check_ball(&reflected);
            let ball = BodySet::from_solid(reflected.solids().next().unwrap());
            let cut = boolean::difference(&ball, &builder::sphere(1.into()).unwrap()).unwrap();
            let cold =
                RawModel::from_json(&cut.model().to_json().unwrap(), &ArchiveLimits::default())
                    .unwrap()
                    .validate()
                    .unwrap();
            equal_volume(
                &cold,
                &(Real::from(496) * Real::pi() / Real::from(3)).unwrap(),
            );
            use SolidPointLocation::*;
            for (x, expected) in [
                (0, Outside),
                (1, Boundary),
                (2, Inside),
                (5, Boundary),
                (6, Outside),
            ] {
                assert_eq!(location(&cold, x.into(), 0.into()), expected);
            }
        },
    );
}

/// The z=3 rim belongs to radius-five spheres centered at z=0 and
/// z=6. Moving one cap to the other sphere keeps all the same edges
/// but produces a lens or a union. Each lens cap has height two and
/// volume 4π(5−2/3), so neither result has the original ball volume.
#[test]
fn a_shared_rim_does_not_prove_coincident_spheres() {
    use SolidPointLocation::*;
    let data: Value = serde_json::from_str(&partitioned_ball(false).to_json().unwrap()).unwrap();
    let mut seen = [false; 2];
    for face in 0..2 {
        let mut raw = data.clone();
        change_poles(&mut raw, face, false);
        let cap = &raw["faces"][face];
        let wire = index(&cap["outer"]);
        let surface = index(&cap["surface"]);
        let uses = raw["wires"][wire]["edge_uses"].as_array().unwrap();
        let line = &raw["pcurves"][index(&raw["edge_uses"][index(&uses[0])]["pcurve"])]["Line"];
        let u = |key: &str| serde_json::from_value::<Real>(line[key][0].clone()).unwrap();
        let upper = hyperlimit::compare_reals(&u("end"), &u("start"), STRICT_PREDICATES)
            .value()
            .unwrap()
            == std::cmp::Ordering::Greater;
        seen[usize::from(upper)] = true;
        raw["surfaces"][surface]["Sphere"]["center"][2] = json!(Real::from(6));
        map_wire(&mut raw, wire, |u, v| [u, -v]);
        let model = replay_chart(&raw).unwrap();
        let numerator = if upper { 896 } else { 104 };
        equal_volume(
            &model,
            &(Real::from(numerator) * Real::pi() / Real::from(3)).unwrap(),
        );
        assert_eq!(location(&model, 4.into(), 3.into()), Boundary);
        assert_eq!(location(&model, 0.into(), 3.into()), Inside);
        for z in [0, 6] {
            assert_eq!(
                location(&model, 0.into(), z.into()),
                if upper { Inside } else { Outside }
            );
        }
    }
    assert_eq!(seen, [true, true]);
}

/// Obtain a full latitude with the chart of the selected face, even
/// when the sphere is the second intersection operand.
fn latitude_cut(
    face: FaceRef<'_>,
    z: i32,
    operand: SurfaceIntersectionOperand,
) -> Result<SurfaceCurveFaceSplit, TopologyEditError> {
    let trace = latitude_trace(face.surface().geometry(), z, operand);
    face.split_by_surface_curve(&trace, operand)
}

/// Retain both exact charts so that a trace can be checked against
/// a different face or consumed as a boundary during a partition.
fn latitude_trace(
    sphere: &Surface,
    z: i32,
    operand: SurfaceIntersectionOperand,
) -> SurfaceIntersectionCurve {
    let plane = Surface::plane(
        Point3::new(0.into(), 0.into(), z.into()),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let section = match operand {
        SurfaceIntersectionOperand::First => sphere.intersect_surface(&plane),
        SurfaceIntersectionOperand::Second => plane.intersect_surface(sphere),
    }
    .unwrap();
    let SurfaceSurfaceIntersection::Curve(trace) = section else {
        panic!("expected one axial circle at height {z}");
    };
    *trace
}

/// Select the spherical strip, excluding the planar disks and polar caps.
fn band_face(model: &Model) -> FaceRef<'_> {
    model
        .faces()
        .find(|f| f.surface().kind() == SurfaceKind::Sphere && f.inner().len() == 1)
        .unwrap()
}

/// Select the radius-five cap below z = 3 even when it bounds a void.
fn large_cap(model: &Model) -> FaceRef<'_> {
    model
        .faces()
        .find(|f| {
            hyperlimit::compare_reals(
                &f.area().unwrap(),
                &(Real::from(80) * Real::pi()),
                STRICT_PREDICATES,
            )
            .value()
                == Some(std::cmp::Ordering::Equal)
        })
        .unwrap()
}

/// Cut the seven-unit strip at the equator, then cut the northern
/// descendant again. A spherical strip of height h has area 2πRh.
#[test]
fn split_latitude_inside_a_band() {
    use SurfaceIntersectionOperand::*;
    let model = partitioned_ball(true);
    let face = band_face(&model);
    let before = model.to_json().unwrap();
    assert!(matches!(
        latitude_cut(face, 4, First),
        Err(TopologyEditError::ClosedFaceSplitNotInMaterial { .. })
    ));
    let split = latitude_cut(face, 0, First).unwrap();
    assert_eq!(model.to_json().unwrap(), before);
    let cut = split.details().closed().unwrap();
    assert_eq!(
        cut.first_face().outer().unwrap().index(),
        face.outer().unwrap().index()
    );
    assert_eq!(
        cut.second_face().inner().next().unwrap().index(),
        face.inner().next().unwrap().index()
    );
    assert_eq!(cut.first_face().inner().next(), Some(cut.first_wire()));
    assert_eq!(cut.second_face().outer(), Some(cut.second_wire()));
    for (a, b) in cut
        .first_edge_uses()
        .into_iter()
        .zip(cut.second_edge_uses().into_iter().rev())
    {
        assert_eq!(a.edge(), b.edge());
        assert_ne!(a.direction(), b.direction());
        assert_eq!(a.edge().uses().len(), 2);
    }
    equal_measure(
        &cut.first_face().area().unwrap(),
        &(Real::from(40) * Real::pi()),
    );
    equal_measure(
        &cut.second_face().area().unwrap(),
        &(Real::from(30) * Real::pi()),
    );
    check_ball(split.model());
    assert!(matches!(
        latitude_cut(cut.second_face(), -1, Second),
        Err(TopologyEditError::ClosedFaceSplitNotInMaterial { .. })
    ));
    let again = latitude_cut(cut.second_face(), 1, Second).unwrap();
    assert_eq!(again.model().faces().count(), 5);
    check_ball(again.model());
    check_ball(
        &replay_chart(&serde_json::from_str(&again.model().to_json().unwrap()).unwrap()).unwrap(),
    );
}

/// The same latitude must split the curved wall of the slab intersection.
/// Integrating π(25 − z²) from −4 to 3 gives 434π/3.
#[test]
fn split_latitude_between_disks() {
    let ball = builder::sphere(5.into()).unwrap();
    let slab = builder::cuboid(
        Point3::new((-6).into(), (-6).into(), (-4).into()),
        Point3::new(6.into(), 6.into(), 3.into()),
    )
    .unwrap();
    let clipped = boolean::intersection(&ball, &slab).unwrap();
    let split = latitude_cut(
        band_face(clipped.model()),
        0,
        SurfaceIntersectionOperand::Second,
    )
    .unwrap();
    assert_eq!(split.model().faces().count(), 4);
    let json = split.model().to_json().unwrap();
    let replay = RawModel::from_json(&json, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(replay.to_json().unwrap(), json);
    let expected = (Real::from(434) * Real::pi() / Real::from(3)).unwrap();
    let mut raw: Value = serde_json::from_str(&json).unwrap();
    change_poles(
        &mut raw,
        split.details().closed().unwrap().first_face().index(),
        true,
    );
    raw["shells"][0].as_array_mut().unwrap().reverse();
    let flipped = replay_chart(&raw).unwrap();
    for model in [split.model(), &replay, &flipped] {
        equal_volume(model, &expected);
        assert_eq!(
            location(model, 0.into(), (-4).into()),
            SolidPointLocation::Boundary
        );
        assert_eq!(
            location(model, 0.into(), 3.into()),
            SolidPointLocation::Boundary
        );
        assert_eq!(
            location(model, 0.into(), 4.into()),
            SolidPointLocation::Outside
        );
    }
}

/// A cylinder of radius three meets the sphere at ±4. Its wall
/// bounds a bore or two protruding ends. Subdivision leaves both
/// walls and the chosen material side unchanged.
#[test]
fn split_latitude_against_cylinder_walls() {
    let ball = builder::sphere(5.into()).unwrap();
    let tube = builder::cylinder(3.into(), 12.into())
        .unwrap()
        .transformed(&Matrix4::affine_translation([
            0.into(),
            0.into(),
            (-6).into(),
        ]))
        .unwrap();
    for (body, numerator, axis) in [
        (
            boolean::difference(&ball, &tube).unwrap(),
            256,
            SolidPointLocation::Outside,
        ),
        (
            boolean::union(&ball, &tube).unwrap(),
            580,
            SolidPointLocation::Inside,
        ),
    ] {
        let cut = latitude_cut(
            band_face(body.model()),
            0,
            SurfaceIntersectionOperand::First,
        )
        .unwrap();
        let raw: Value = serde_json::from_str(&cut.model().to_json().unwrap()).unwrap();
        let cold = replay_chart(&raw).unwrap();
        equal_volume(
            &cold,
            &(Real::from(numerator) * Real::pi() / Real::from(3)).unwrap(),
        );
        assert_eq!(location(&cold, 0.into(), 0.into()), axis);
        assert_eq!(
            location(&cold, 3.into(), 4.into()),
            SolidPointLocation::Boundary
        );
    }
}

/// The cap above z = −4 covers the entire ball except a cap of
/// height one. Its plane disk remains the only end after two cuts.
#[test]
fn split_latitude_above_one_disk() {
    let ball = builder::sphere(5.into()).unwrap();
    let slab = builder::cuboid(
        Point3::new((-6).into(), (-6).into(), (-4).into()),
        Point3::new(6.into(), 6.into(), 6.into()),
    )
    .unwrap();
    let body = boolean::intersection(&ball, &slab).unwrap();
    let cap = body
        .model()
        .faces()
        .find(|face| face.surface().kind() == SurfaceKind::Sphere)
        .unwrap();
    let first = latitude_cut(cap, 3, SurfaceIntersectionOperand::First).unwrap();
    let again = latitude_cut(
        band_face(first.model()),
        0,
        SurfaceIntersectionOperand::Second,
    )
    .unwrap();
    for model in [first.model(), again.model()] {
        let cold = replay_chart(&serde_json::from_str(&model.to_json().unwrap()).unwrap()).unwrap();
        equal_volume(&cold, &(Real::from(162) * Real::pi()));
        assert_eq!(
            location(&cold, 0.into(), (-4).into()),
            SolidPointLocation::Boundary
        );
        assert_eq!(
            location(&cold, 0.into(), 5.into()),
            SolidPointLocation::Boundary
        );
    }
}

/// The cylinder ends inside the ball on one side. Its remaining
/// spherical cap extends from z = 3 to the pole at z = 5.
#[test]
fn split_latitude_above_cylinder() {
    let ball = builder::sphere(5.into()).unwrap();
    let cylinder = builder::cylinder(4.into(), 6.into()).unwrap();
    let body = boolean::intersection(&ball, &cylinder).unwrap();
    let cap = body
        .model()
        .faces()
        .find(|face| face.surface().kind() == SurfaceKind::Sphere)
        .unwrap();
    let first = latitude_cut(cap, 4, SurfaceIntersectionOperand::Second).unwrap();
    let cold =
        replay_chart(&serde_json::from_str(&first.model().to_json().unwrap()).unwrap()).unwrap();
    equal_volume(
        &cold,
        &(Real::from(196) * Real::pi() / Real::from(3)).unwrap(),
    );
}

/// The second sphere's chart runs backwards along the retained circle.
/// Both the lower cap and the band contain the z = 1 rim.
#[test]
fn split_latitude_with_mirrored_longitude() {
    let other = Surface::sphere(
        Point3::new(0.into(), 0.into(), 2.into()),
        Vector3::x(),
        -Vector3::y(),
        -Vector3::z(),
        5.into(),
    )
    .unwrap();
    for band in [false, true] {
        let model = partitioned_ball(band);
        let face = if band {
            band_face(&model)
        } else {
            large_cap(&model)
        };
        let SurfaceSurfaceIntersection::Curve(trace) =
            other.intersect_surface(face.surface().geometry()).unwrap()
        else {
            panic!("expected a complete latitude")
        };
        let split = face
            .split_by_surface_curve(&trace, SurfaceIntersectionOperand::Second)
            .unwrap();
        let cut = split.details().closed().unwrap();
        equal_measure(
            &cut.second_face().area().unwrap(),
            &(Real::from(20) * Real::pi()),
        );
        check_ball(
            &replay_chart(&serde_json::from_str(&split.model().to_json().unwrap()).unwrap())
                .unwrap(),
        );
    }
}

/// Fresh validation must recover all bands from the archive. Reflect
/// the reloaded sphere and split an interior band one more time.
#[cfg(not(target_arch = "wasm32"))]
#[test]
fn split_latitude_fresh_replay() {
    model_replay::in_both(
        "split_latitude_fresh_replay",
        "HYPERBREP_LATITUDE_RECEIVER",
        || {
            let source = partitioned_ball(true);
            latitude_cut(band_face(&source), 0, SurfaceIntersectionOperand::First)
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
            assert_eq!(model.to_json().unwrap(), text);
            let moved = model
                .transformed(&Matrix4::affine_nonuniform_scale([
                    (-1).into(),
                    1.into(),
                    1.into(),
                ]))
                .unwrap();
            let lower = moved
                .faces()
                .find(|face| {
                    face.inner().len() == 1
                        && hyperlimit::compare_reals(
                            &face.area().unwrap(),
                            &(Real::from(40) * Real::pi()),
                            STRICT_PREDICATES,
                        )
                        .value()
                            == Some(std::cmp::Ordering::Equal)
                })
                .unwrap();
            let cut = latitude_cut(lower, -3, SurfaceIntersectionOperand::First).unwrap();
            assert_eq!(cut.model().faces().count(), 5);
            check_ball(cut.model());
        },
    );
}

/// Measure a complete equator cut, native archive round trip and
/// exact volume query. The strict edit must certify under either policy.
#[cfg(feature = "dispatch-trace")]
#[test]
fn split_latitude_dispatch() {
    use hyperreal::dispatch_trace;
    let source = partitioned_ball(true);
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let receipt = hypercurve::evaluate_under(policy, || {
            dispatch_trace::reset();
            let volume = dispatch_trace::with_recording(|| {
                let cut = latitude_cut(band_face(&source), 0, SurfaceIntersectionOperand::Second)
                    .unwrap();
                let json = cut.model().to_json().unwrap();
                let replay = RawModel::from_json(&json, &ArchiveLimits::default())
                    .unwrap()
                    .validate()
                    .unwrap();
                assert_eq!(replay.to_json().unwrap(), json);
                replay.solids().next().unwrap().volume().unwrap()
            });
            let trace = dispatch_trace::take_trace();
            let count = |path| trace.path_count("hyperlimit", "compare_reals", path);
            assert_eq!(count("certified-real-ordering"), 600);
            assert_eq!(count("exact-rational"), 275);
            volume
        });
        equal_measure(
            &receipt.certified().unwrap(),
            &(Real::from(500) * Real::pi() / Real::from(3)).unwrap(),
        );
    }
}

/// Radius-five sphere and coaxial radius-four cylinder crossing at ±3.
fn polar_operands() -> (BodySet, BodySet) {
    let ball = builder::sphere(5.into()).unwrap();
    let tube = builder::cylinder(4.into(), 12.into())
        .unwrap()
        .transformed(&Matrix4::affine_translation([
            0.into(),
            0.into(),
            (-6).into(),
        ]))
        .unwrap();
    (ball, tube)
}

/// Find a polar end by its original rim height, independent of shell order.
fn end_at(model: &Model, height: i32) -> FaceRef<'_> {
    model
        .faces()
        .find(|face| {
            if face.surface().kind() != SurfaceKind::Sphere || face.inner().len() != 0 {
                return false;
            }
            let edge = face.outer().unwrap().edge_uses().next().unwrap().edge();
            let z = &edge.start().point().try_coordinates().unwrap().z;
            hyperlimit::compare_reals(z, &Real::from(height), STRICT_PREDICATES).value()
                == Some(std::cmp::Ordering::Equal)
        })
        .unwrap()
}

/// Both ends left by cylinder minus sphere have an inward cap.
/// Removing the 392π/3 intersection from 192π leaves 184π/3.
#[test]
fn subdivided_poles_in_cylinder_ends() {
    use SolidPointLocation::*;
    let (ball, tube) = polar_operands();
    let mut model = boolean::difference(&tube, &ball).unwrap().into_model();
    for sign in [-1, 1] {
        let cap = end_at(&model, sign * 3);
        let split = latitude_cut(cap, sign * 4, SurfaceIntersectionOperand::First).unwrap();
        let text = split.model().to_json().unwrap();
        model = RawModel::from_json(&text, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(model.to_json().unwrap(), text);
        assert_eq!(model.solids().count(), 2);
        equal_volume(
            &model,
            &(Real::from(184) * Real::pi() / Real::from(3)).unwrap(),
        );
        for (x, z, expected) in [
            (0, 0, Outside),
            (3, 4, Boundary),
            (3, -4, Boundary),
            (3, 5, Inside),
            (0, -5, Boundary),
        ] {
            assert_eq!(location(&model, x.into(), z.into()), expected);
        }
    }
}

/// A radius-four wall between z = ±3 encloses 96π. The two
/// spherical ends each add 52π/3, even when cut into smaller faces.
#[test]
fn subdivided_poles_on_a_cylinder() {
    use SolidPointLocation::*;
    let (ball, tube) = polar_operands();
    let mut model = boolean::intersection(&ball, &tube).unwrap().into_model();
    for sign in [-1, 1] {
        let cap = end_at(&model, sign * 3);
        let split = latitude_cut(cap, sign * 4, SurfaceIntersectionOperand::Second).unwrap();
        let mut raw = if sign < 0 {
            change_wall_frames(split.model(), true)
        } else {
            serde_json::from_str(&split.model().to_json().unwrap()).unwrap()
        };
        change_poles(&mut raw, band_face(split.model()).index(), true);
        raw["shells"][0].as_array_mut().unwrap().reverse();
        model = replay_chart(&raw).unwrap();
        equal_volume(
            &model,
            &(Real::from(392) * Real::pi() / Real::from(3)).unwrap(),
        );
        for (x, z, expected) in [
            (0, 0, Inside),
            (5, 0, Outside),
            (4, 3, Boundary),
            (3, -4, Boundary),
            (0, 5, Boundary),
        ] {
            assert_eq!(location(&model, x.into(), z.into()), expected);
        }
    }
}

/// Equal balls sharing the radius-four latitude at z = 3.
fn intersecting_balls() -> (BodySet, BodySet) {
    let ball = builder::sphere(5.into()).unwrap();
    let other = ball
        .transformed(&Matrix4::affine_translation([0.into(), 0.into(), 6.into()]))
        .unwrap();
    (ball, other)
}

/// The two radius-five balls at z = 0 and z = 6 overlap in two
/// caps of height two. Each contributes 52π/3 to the intersection.
#[test]
fn subdivided_poles_on_two_spheres() {
    use SolidPointLocation::*;
    let (ball, other) = intersecting_balls();
    for (body, cuts, numerator, states) in [
        (
            boolean::intersection(&ball, &other).unwrap(),
            [4, 2],
            104,
            [Outside, Inside, Outside],
        ),
        (
            boolean::union(&ball, &other).unwrap(),
            [0, 6],
            896,
            [Inside, Inside, Inside],
        ),
        (
            boolean::difference(&ball, &other).unwrap(),
            [0, 2],
            396,
            [Inside, Outside, Outside],
        ),
    ] {
        let mut model = body.into_model();
        for (i, z) in cuts.into_iter().enumerate() {
            let cap = model.faces().nth(i).unwrap();
            let split = latitude_cut(cap, z, SurfaceIntersectionOperand::First).unwrap();
            let mut raw: Value = serde_json::from_str(&split.model().to_json().unwrap()).unwrap();
            change_poles(&mut raw, band_face(split.model()).index(), true);
            raw["shells"][0].as_array_mut().unwrap().reverse();
            model = replay_chart(&raw).unwrap();
            equal_volume(
                &model,
                &(Real::from(numerator) * Real::pi() / Real::from(3)).unwrap(),
            );
            assert_eq!(location(&model, 4.into(), 3.into()), Boundary);
            for (z, state) in [0, 3, 6].into_iter().zip(states) {
                assert_eq!(location(&model, 0.into(), z.into()), state);
            }
        }
    }
}

/// After a fresh load and reflection, divide the other side of the lens
/// and verify that the original overlap still has its two axial poles.
#[cfg(not(target_arch = "wasm32"))]
#[test]
fn subdivided_poles_fresh_replay() {
    model_replay::in_both(
        "subdivided_poles_fresh_replay",
        "HYPERBREP_POLAR_RECEIVER",
        || {
            let (a, b) = intersecting_balls();
            let lens = boolean::intersection(&a, &b).unwrap();
            let cap = lens.model().faces().next().unwrap();
            latitude_cut(cap, 4, SurfaceIntersectionOperand::First)
                .unwrap()
                .model()
                .to_json()
                .unwrap()
        },
        |text| {
            let lens = RawModel::from_json(text, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(lens.to_json().unwrap(), text);
            let moved = lens
                .transformed(&Matrix4::affine_nonuniform_scale([
                    1.into(),
                    1.into(),
                    (-1).into(),
                ]))
                .unwrap();
            let cap = moved.faces().nth(1).unwrap();
            let cut = latitude_cut(cap, -2, SurfaceIntersectionOperand::Second).unwrap();
            let model =
                replay_chart(&serde_json::from_str(&cut.model().to_json().unwrap()).unwrap())
                    .unwrap();
            equal_volume(
                &model,
                &(Real::from(104) * Real::pi() / Real::from(3)).unwrap(),
            );
            for z in [-1, -5] {
                assert_eq!(
                    location(&model, 0.into(), z.into()),
                    SolidPointLocation::Boundary
                );
            }
        },
    );
}

/// Count comparisons through a cut, archive transfer and volume query.
/// Both ambient policies must certify the lens and oriented difference.
/// The latter needs one latitude comparison to exclude the opposite
/// longitude lift before constructing translated lines.
#[cfg(feature = "dispatch-trace")]
#[test]
fn subdivided_poles_dispatch() {
    use hyperreal::dispatch_trace;
    let (a, b) = intersecting_balls();
    for (body, index, z, numerator, orderings, rationals) in [
        (boolean::intersection(&a, &b).unwrap(), 0, 4, 104, 649, 244),
        (boolean::difference(&a, &b).unwrap(), 1, 2, 396, 648, 241),
    ] {
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            let result = hypercurve::evaluate_under(policy, || {
                dispatch_trace::reset();
                let volume = dispatch_trace::with_recording(|| {
                    let cap = body.model().faces().nth(index).unwrap();
                    let cut = latitude_cut(cap, z, SurfaceIntersectionOperand::First).unwrap();
                    let text = cut.model().to_json().unwrap();
                    let cold = RawModel::from_json(&text, &ArchiveLimits::default())
                        .unwrap()
                        .validate()
                        .unwrap();
                    assert_eq!(cold.to_json().unwrap(), text);
                    cold.solids().next().unwrap().volume().unwrap()
                });
                let trace = dispatch_trace::take_trace();
                let count = |path| trace.path_count("hyperlimit", "compare_reals", path);
                assert_eq!(count("certified-real-ordering"), orderings);
                assert_eq!(count("exact-rational"), rationals);
                volume
            });
            equal_measure(
                &result.certified().unwrap(),
                &(Real::from(numerator) * Real::pi() / Real::from(3)).unwrap(),
            );
        }
    }
}

/// A complete rim stays a boundary when its own longitude chart
/// crosses the seam of a new intersection at a different phase.
#[test]
fn retained_rim_in_shifted_charts() {
    use SurfaceIntersectionOperand::*;
    let source = partitioned_ball(true);
    let data: Value = serde_json::from_str(&source.to_json().unwrap()).unwrap();
    let face_index = band_face(&source).index();
    for reverse in [false, true] {
        let mut raw = data.clone();
        change_poles(&mut raw, face_index, reverse);
        for wire in [
            raw["faces"][face_index]["outer"].clone(),
            raw["faces"][face_index]["inner"][0].clone(),
        ] {
            let turns = if reverse { 1_000_000 } else { -1_000_000 };
            map_wire(&mut raw, index(&wire), |u, v| {
                [u + Real::from(turns) * Real::tau(), v]
            });
        }
        let model = replay_chart(&raw).unwrap();
        let face = band_face(&model);
        for (z, operand) in [(-4, First), (3, Second)] {
            let trace = latitude_trace(face.surface().geometry(), z, operand);
            let result = face
                .split_by_surface_curves(std::slice::from_ref(&trace), operand)
                .unwrap();
            assert_eq!(result.model().to_json().unwrap(), model.to_json().unwrap());
            let record = result.details().traces().next().unwrap();
            assert_eq!(record.splits().len(), 0);
            let boundary = record.boundary().unwrap();
            assert_eq!(boundary.operand(), operand);
            // The seam bisects one half-circle. The other runs
            // continuously between the first and last quarter turns.
            let parts = boundary.overlaps().collect::<Vec<_>>();
            assert_eq!(parts.len(), 3);
            assert_eq!(parts[0].edge_use(), parts[2].edge_use());
            assert_ne!(parts[0].edge_use(), parts[1].edge_use());
            let ascending = (z == -4) != reverse;
            for (part, (lo, hi, b0, b1)) in
                parts.iter().zip([(0, 1, 1, 2), (1, 3, 0, 2), (3, 4, 0, 1)])
            {
                let fraction = |n, d| (Real::from(n) / Real::from(d)).unwrap();
                equal_measure(part.trace_range().start(), &fraction(lo, 4));
                equal_measure(part.trace_range().end(), &fraction(hi, 4));
                let directed = |n| fraction(if ascending { n } else { 2 - n }, 2);
                equal_measure(part.boundary_range().start(), &directed(b0));
                equal_measure(part.boundary_range().end(), &directed(b1));
                assert!(part.native_overlap().is_none());
            }
            // A reversed half of the trace remains a boundary even
            // when its longitude interval straddles the authored seam.
            let half = trace
                .subcurve(&Real::zero(), &Real::pi())
                .unwrap()
                .reversed()
                .unwrap();
            let restricted = face.split_by_surface_curves(&[half], operand).unwrap();
            let partial = restricted
                .details()
                .traces()
                .next()
                .unwrap()
                .boundary()
                .unwrap();
            assert_eq!(partial.overlaps().len(), 2);
            assert_eq!(
                restricted.model().to_json().unwrap(),
                model.to_json().unwrap()
            );
            assert!(matches!(
                face.split_by_surface_curve(&trace, operand),
                Err(TopologyEditError::DegenerateFaceSplit)
            ));
        }
    }
}

/// Translating the sphere moves the circle. Rotating only the frame
/// preserves the circle but changes its pointwise parameter map. Neither
/// proof transfers. An independently reloaded matching chart still works.
#[test]
fn retained_rim_on_foreign_sphere() {
    let source = partitioned_ball(true);
    let translated = Surface::sphere(
        Point3::new(1.into(), 0.into(), 0.into()),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        5.into(),
    )
    .unwrap();
    let rotated = Surface::sphere(
        Point3::origin(),
        Vector3::y(),
        -Vector3::x(),
        Vector3::z(),
        5.into(),
    )
    .unwrap();
    let before = source.to_json().unwrap();
    let face = band_face(&source);
    let independent = replay_chart(&serde_json::from_str(&before).unwrap()).unwrap();
    for operand in [
        SurfaceIntersectionOperand::First,
        SurfaceIntersectionOperand::Second,
    ] {
        for foreign in [&translated, &rotated] {
            let trace = latitude_trace(foreign, 0, operand);
            for curve in [&trace, &trace.reversed().unwrap()] {
                let result = face.split_by_surface_curve(curve, operand);
                assert!(
                    matches!(result, Err(TopologyEditError::Validation(ref report)) if matches!(report.errors(),[BuildError::EdgeUseSupportMismatch])),
                    "{:?}",
                    result.as_ref().err()
                );
                assert!(
                    face.split_by_surface_curves(std::slice::from_ref(curve), operand)
                        .is_err()
                );
            }
        }
        // Replaying the same geometry creates a new carrier. A valid
        // trace must still pass via complete image validation.
        let trace = latitude_trace(band_face(&independent).surface().geometry(), 0, operand);
        let cut = face.split_by_surface_curve(&trace, operand).unwrap();
        assert_eq!(cut.model().faces().count(), 4);
        check_ball(cut.model());
    }
    assert_eq!(source.to_json().unwrap(), before);
}

/// Reload an independently rephased cap with a split rim. A second
/// cut creates an equatorial band, whose lower or upper edge can be
/// split again without changing either face's exact image.
#[test]
fn shifted_cap_after_edge_subdivision() {
    use SurfaceIntersectionOperand::*;
    let source = partitioned_ball(false);
    let cap = large_cap(&source);
    let input = source.to_json().unwrap();
    for reverse in [false, true] {
        let mut raw: Value = serde_json::from_str(&input).unwrap();
        change_poles(&mut raw, cap.index(), reverse);
        let changed = replay_chart(&raw).unwrap();
        let rim = large_cap(&changed)
            .outer()
            .unwrap()
            .edge_uses()
            .next()
            .unwrap()
            .edge();
        let third = |edge: EdgeRef<'_>| {
            let lo = edge.domain().start().try_real().unwrap();
            let hi = edge.domain().end().try_real().unwrap();
            let t = lo + ((hi - lo) / Real::from(3)).unwrap();
            let split = edge.split(t.clone().into()).unwrap();
            let point = edge.curve().geometry().point_at(&t.into()).unwrap();
            assert!(
                point
                    .coincides_with(split.details().vertex().point())
                    .unwrap()
            );
            assert_eq!(split.details().edge_uses().len(), 2);
            let archive = split.model().to_json().unwrap();
            let cold = RawModel::from_json(&archive, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(cold.to_json().unwrap(), archive);
            check_ball(&cold);
            cold
        };
        let cold = third(rim);
        let cut = latitude_cut(large_cap(&cold), 0, Second).unwrap();
        let divided =
            replay_chart(&serde_json::from_str(&cut.model().to_json().unwrap()).unwrap()).unwrap();
        let belt = band_face(&divided);
        equal_measure(&belt.area().unwrap(), &(Real::from(30) * Real::pi()));
        let equator = [belt.outer().unwrap(), belt.inner().next().unwrap()]
            .into_iter()
            .find(|wire| wire.edge_uses().len() == 2)
            .unwrap();
        let split = third(equator.edge_uses().next().unwrap().edge());
        let band = band_face(&split);
        assert_eq!(band.outer().unwrap().edge_uses().len(), 3);
        assert_eq!(band.inner().next().unwrap().edge_uses().len(), 3);
        let trace = latitude_trace(band.surface().geometry(), 3, First);
        let result = band.split_by_surface_curves(&[trace], First).unwrap();
        assert_eq!(result.model().to_json().unwrap(), split.to_json().unwrap());
        let next = latitude_cut(band, 1, First).unwrap();
        check_ball(next.model());
        check_ball(
            &replay_chart(&serde_json::from_str(&next.model().to_json().unwrap()).unwrap())
                .unwrap(),
        );
    }
    assert_eq!(input, source.to_json().unwrap());
}

/// Pin the comparison paths through a first equator and an interior planar
/// circle, including native replay and exact volume on the reconstructed solid.
#[cfg(feature = "dispatch-trace")]
#[test]
fn closed_cut_dispatch() {
    use hyperreal::dispatch_trace;
    let (ball, _) = polar_operands();
    let block = builder::cuboid(
        Point3::new((-8).into(), (-8).into(), (-4).into()),
        Point3::new(8.into(), 8.into(), 0.into()),
    )
    .unwrap();
    for (source, planar, orderings, rationals, expected) in [
        (
            ball.model(),
            false,
            233,
            152,
            (Real::from(500) * Real::pi() / Real::from(3)).unwrap(),
        ),
        (block.model(), true, 185, 1151, Real::from(1024)),
    ] {
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            let result = hypercurve::evaluate_under(policy, || {
                dispatch_trace::reset();
                let volume = dispatch_trace::with_recording(|| {
                    let cut = if planar {
                        let face = source
                            .faces()
                            .find(|f| {
                                f.surface().geometry().plane_origin().unwrap().z == Real::zero()
                            })
                            .unwrap();
                        let sphere = Surface::sphere(
                            Point3::origin(),
                            Vector3::x(),
                            Vector3::y(),
                            Vector3::z(),
                            5.into(),
                        )
                        .unwrap();
                        let SurfaceSurfaceIntersection::Curve(section) = face
                            .surface()
                            .geometry()
                            .intersect_surface(&sphere)
                            .unwrap()
                        else {
                            panic!("expected a circular section")
                        };
                        face.split_by_surface_curve(&section, SurfaceIntersectionOperand::First)
                    } else {
                        latitude_cut(
                            source.faces().next().unwrap(),
                            0,
                            SurfaceIntersectionOperand::First,
                        )
                    }
                    .unwrap();
                    let text = cut.model().to_json().unwrap();
                    let cold = RawModel::from_json(&text, &ArchiveLimits::default())
                        .unwrap()
                        .validate()
                        .unwrap();
                    assert_eq!(cold.to_json().unwrap(), text);
                    cold.solids().next().unwrap().volume().unwrap()
                });
                let trace = dispatch_trace::take_trace();
                let count = |path| trace.path_count("hyperlimit", "compare_reals", path);
                assert_eq!(count("certified-real-ordering"), orderings);
                assert_eq!(count("exact-rational"), rationals);
                volume
            });
            equal_measure(&result.certified().unwrap(), &expected);
        }
    }
}
