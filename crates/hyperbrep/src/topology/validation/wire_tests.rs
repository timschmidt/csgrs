//! Exact simplicity, area and archive replay for planar circular wires and chords.

use crate::error::refusals::{Query, check};
use crate::topology::*;

/// A radius-two semicircle and its chord have area 2π. Preserve
/// refusals before trying a second simplicity proof, then retry and replay.
fn check_arc_proof(query: Query) {
    let build = || {
        native_sheet(vec![
            arc(2, 0, 2),
            Curve3::line(point(-2, 0), point(2, 0)).unwrap(),
        ])
    };
    check(query, build, |error| {
        let BuildError::Geometry(error) = error else {
            panic!("{error:?}")
        };
        error
    });
    replay_area(&build().unwrap(), &(Real::from(2) * Real::pi()));
}

/// The total sweep test cannot fall back after a resource refusal.
#[test]
fn planar_refusal_at_arc_sweep() {
    check_arc_proof(Query::Sweep);
}

/// Incidence with a chord endpoint also requires a completed query.
#[test]
fn planar_refusal_at_arc_incidence() {
    check_arc_proof(Query::Arc);
}

/// Embed an integer point in the xy support plane.
fn point(x: i32, y: i32) -> Point3 {
    Point3::new(x.into(), y.into(), Real::zero())
}

/// Stage directed edges, materialized pcurves and their parameter correspondences
/// in one planar sheet, then return its first construction or validation failure.
fn native_sheet(curves: Vec<Curve3>) -> Result<ArenaModel, BuildError> {
    let plane = Surface::plane(point(0, 0), Vector3::x(), Vector3::y())?;
    let mut builder = ArenaModelBuilder::new();
    let surface = builder.surface(plane.clone())?;
    let wire = native_wire(&mut builder, &plane, &curves)?;
    let face = builder.face(surface, Orientation::Forward, wire, vec![])?;
    builder.shell(vec![face])?;
    builder.finish().map_err(|report| report.errors[0].clone())
}

/// Stage one directed wire on the supplied plane using native edge domains.
fn native_wire(
    builder: &mut ArenaModelBuilder,
    plane: &Surface,
    curves: &[Curve3],
) -> Result<WireId, BuildError> {
    let vertices = curves
        .iter()
        .map(|curve| builder.vertex(curve.start()?.into()))
        .collect::<Result<Vec<_>, BuildError>>()?;
    let mut uses = Vec::new();
    for (i, curve) in curves.iter().enumerate() {
        let id = builder.curve(curve.clone())?;
        let edge = builder.edge(
            vertices[i],
            vertices[(i + 1) % vertices.len()],
            id,
            curve.domain().clone(),
        )?;
        let trace = SurfaceIntersectionCurve::on_plane(curve.clone(), plane)?;
        let materialized = trace.first_pcurve().materialize()?;
        let correspondence = match materialized.correspondence() {
            SurfacePcurveCorrespondence::Affine { scale, offset } => {
                ParameterCorrespondence::affine(scale.clone(), offset.clone())?
            }
            SurfacePcurveCorrespondence::AngularSweep { .. } => {
                ParameterCorrespondence::angular_sweep()
            }
        };
        let pcurve = builder.pcurve(Pcurve::new(materialized.curve().clone()))?;
        uses.push(builder.edge_use(edge, Direction::Forward, pcurve, correspondence)?);
    }
    builder.wire(uses)
}

/// Trace a counterclockwise circle between integer multiples of a quarter turn.
fn arc(radius: i32, first_quarter: i32, last_quarter: i32) -> Curve3 {
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    Curve3::circle_arc(
        point(0, 0),
        Vector3::x(),
        Vector3::y(),
        radius.into(),
        &quarter * Real::from(first_quarter),
        quarter * Real::from(last_quarter),
    )
    .unwrap()
}

/// Check the exact face area before and after validation and verify deterministic re-encoding.
fn replay_area(model: &ArenaModel, expected: &Real) {
    let json = model.to_json().unwrap();
    let replay =
        crate::persistence::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
    assert_eq!(replay.to_json().unwrap(), json);
    for model in [model, &replay] {
        let face = model.faces().next().unwrap().0;
        assert_eq!(
            compare_reals(
                &model.face_area(face).unwrap(),
                expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
    }
}

/// Join two concentric semicircles with radial segments and verify the half-annulus area.
#[test]
fn circular_wire_specialization_falls_back_for_distinct_supports() {
    let model = native_sheet(vec![
        arc(7, 0, 1),
        arc(7, 1, 2),
        Curve3::line(point(-7, 0), point(-3, 0)).unwrap(),
        arc(3, 1, 2).reversed().unwrap(),
        arc(3, 0, 1).reversed().unwrap(),
        Curve3::line(point(3, 0), point(7, 0)).unwrap(),
    ])
    .unwrap();
    replay_area(&model, &(Real::from(20) * Real::pi()));
}

/// Admit a simple exterior polyline and reject its self-crossing permutation.
#[test]
fn circular_wire_specialization_falls_back_for_exterior_chords() {
    let model = native_sheet(vec![
        arc(2, 0, 1),
        arc(2, 1, 2),
        Curve3::line(point(-2, 0), point(-3, -3)).unwrap(),
        Curve3::line(point(-3, -3), point(3, -3)).unwrap(),
        Curve3::line(point(3, -3), point(2, 0)).unwrap(),
    ])
    .unwrap();
    replay_area(&model, &(Real::from(15) + Real::from(2) * Real::pi()));
    let crossing = native_sheet(vec![
        arc(2, 0, 1),
        arc(2, 1, 2),
        Curve3::line(point(-2, 0), point(3, -3)).unwrap(),
        Curve3::line(point(3, -3), point(-3, -3)).unwrap(),
        Curve3::line(point(-3, -3), point(2, 0)).unwrap(),
    ]);
    assert!(
        matches!(crossing, Err(BuildError::SelfIntersectingWire(_))),
        "{crossing:?}"
    );
}

/// Certify the positive area between a small-radius arc and its closing chord.
#[test]
fn circular_segment_area_preserves_its_certified_sign() {
    let radius = (Real::one() / Real::from(20)).unwrap();
    let start = (Real::pi() / Real::from(6)).unwrap();
    let middle = (Real::pi() / Real::from(2)).unwrap();
    let end = Real::from(5) * &start;
    let first = Curve3::circle_arc(
        point(0, 0),
        Vector3::x(),
        Vector3::y(),
        radius.clone(),
        start,
        middle.clone(),
    )
    .unwrap();
    let second =
        Curve3::circle_arc(point(0, 0), Vector3::x(), Vector3::y(), radius, middle, end).unwrap();
    let chord = Curve3::line(second.end().unwrap(), first.start().unwrap()).unwrap();
    let model = native_sheet(vec![first, second, chord]).unwrap();
    let expected = (Real::pi() / Real::from(1200)).unwrap()
        - (Real::from(3).sqrt().unwrap() / Real::from(1600)).unwrap();
    replay_area(&model, &expected);
}

/// Admit a two-edge loop bounded by a thirty-degree arc and its chord.
#[test]
fn single_circular_arc_and_chord_is_simple() {
    let angle = (Real::pi() / Real::from(6)).unwrap();
    let arc = Curve3::circle_arc(
        point(0, 0),
        Vector3::x(),
        Vector3::y(),
        Real::one(),
        Real::zero(),
        angle,
    )
    .unwrap();
    let chord = Curve3::line(arc.end().unwrap(), arc.start().unwrap()).unwrap();
    let model = native_sheet(vec![arc, chord]).unwrap();
    replay_area(
        &model,
        &((Real::pi() / Real::from(12)).unwrap() - (Real::one() / Real::from(4)).unwrap()),
    );
}

/// Split an arc in its angular chart and recover the original segment area on replay.
#[test]
fn circular_segment_area_replays_split_angular_source() {
    let angle = (Real::pi() / Real::from(6)).unwrap();
    let arc = Curve3::circle_arc(
        point(0, 0),
        Vector3::x(),
        Vector3::y(),
        Real::one(),
        Real::zero(),
        angle.clone(),
    )
    .unwrap();
    let second = Curve3::circle_arc(
        point(0, 0),
        Vector3::x(),
        Vector3::y(),
        Real::one(),
        angle.clone(),
        Real::from(2) * &angle,
    )
    .unwrap();
    let chord = Curve3::line(second.end().unwrap(), arc.start().unwrap()).unwrap();
    let model = native_sheet(vec![arc, second, chord]).unwrap();
    let expected = (Real::pi() / Real::from(6)).unwrap()
        - (Real::from(3).sqrt().unwrap() / Real::from(4)).unwrap();
    replay_area(&model, &expected);
    let first = model.edges().next().unwrap().0;
    let (split, _) = model
        .split_edge(first, (angle / Real::from(2)).unwrap().into())
        .unwrap();
    replay_area(&split, &expected);
}

/// Retain circular-segment area through a tilted irrational similarity,
/// angular subdivision and a second rational rescaling.
#[test]
fn split_circular_segment_area_survives_irrational_similarities() {
    let center = point(5, 0);
    let sixth = (Real::pi() / Real::from(6)).unwrap();
    let cuts = [
        Real::from(5) * &sixth,
        Real::pi(),
        Real::from(9) * &sixth,
        Real::tau(),
        Real::from(13) * &sixth,
    ];
    let mut curves = cuts
        .windows(2)
        .map(|range| {
            Curve3::circle_arc(
                center.clone(),
                Vector3::x(),
                Vector3::y(),
                Real::from(2),
                range[0].clone(),
                range[1].clone(),
            )
            .unwrap()
        })
        .collect::<Vec<_>>();
    curves.push(
        Curve3::line(
            curves.last().unwrap().end().unwrap(),
            curves[0].start().unwrap(),
        )
        .unwrap(),
    );
    let model = native_sheet(curves).unwrap();
    let expected = Real::from(8) * &sixth * Real::from(2) + Real::from(3).sqrt().unwrap();
    replay_area(&model, &expected);
    let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
    let map = |scale: Real| {
        Matrix4::from_row_major([
            Real::zero(),
            Real::zero(),
            scale.clone(),
            Real::from(3),
            q(-3, 5) * &scale,
            q(-4, 5) * &scale,
            Real::zero(),
            Real::from(-2),
            q(-4, 5) * &scale,
            q(3, 5) * &scale,
            Real::zero(),
            Real::from(7),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::one(),
        ])
    };
    let transformed = model
        .transformed(&map(Real::from(2).sqrt().unwrap()))
        .unwrap();
    replay_area(&transformed, &(&expected * Real::from(2)));
    let first = transformed.edges().next().unwrap().0;
    let (split, _) = transformed
        .split_edge(first, (q(11, 2) * sixth).into())
        .unwrap();
    replay_area(&split, &(&expected * Real::from(2)));
    let final_model = split.transformed(&map(q(1, 1000))).unwrap();
    replay_area(&final_model, &(expected * q(2, 1_000_000)));
}

/// A thin quadratic lens has two distinct branches. An unresolved planar pair
/// must preserve the failure to certify them instead of reporting a crossing.
#[test]
fn undecided_wire_simplicity_retains_its_pair_blocker() {
    let height = unresolved_positive_difference();
    let lens = |h| {
        vec![
            Curve3::line(point(0, 0), point(2, 0)).unwrap(),
            Curve3::rational_bezier(
                vec![
                    point(2, 0),
                    Point3::new(Real::one(), h, Real::zero()),
                    point(0, 0),
                ],
                vec![Real::one(); 3],
            )
            .unwrap(),
        ]
    };
    for split_base in [false, true] {
        let mut curves = lens(height.clone());
        if split_base {
            curves.splice(
                0..1,
                [
                    Curve3::line(point(0, 0), point(1, 0)).unwrap(),
                    Curve3::line(point(1, 0), point(2, 0)).unwrap(),
                ],
            );
        }
        let error = native_sheet(curves).unwrap_err();
        let BuildError::IncompleteWireIntersection {
            wires,
            curves,
            blocker,
        } = error
        else {
            panic!("thin lens returned {error:?}");
        };
        assert_eq!(wires.map(WireId::index), [0, 0]);
        assert_eq!(curves, [0, if split_base { 2 } else { 1 }]);
        assert_eq!(
            (blocker.first_span_index(), blocker.second_span_index()),
            (0, 0)
        );
        assert_eq!(
            blocker.kind(),
            &hypercurve::CurveIntersectionPairBlockerKind2::Uncertain(
                hypercurve::UncertaintyReason::RealSign
            )
        );
    }
    replay_area(
        &native_sheet(lens(Real::one())).unwrap(),
        &(Real::from(2) / Real::from(3)).unwrap(),
    );
}

/// A hole's quadratic lower boundary comes close to the bottom of a rectangle.
/// Query the actual staged wires, retaining incomplete intersection evidence.
#[test]
fn undecided_nesting_retains_its_pair_blocker() {
    let height = unresolved_positive_difference();
    let mut builder = ArenaModelBuilder::new();
    let plane = Surface::plane(point(0, 0), Vector3::x(), Vector3::y()).unwrap();
    let corners = [point(0, 0), point(4, 0), point(4, 4), point(0, 4)];
    let outer_curves = (0..4)
        .map(|i| Curve3::line(corners[i].clone(), corners[(i + 1) % 4].clone()).unwrap())
        .collect::<Vec<_>>();
    let outer = native_wire(&mut builder, &plane, &outer_curves).unwrap();
    let inner_curves = vec![
        Curve3::line(point(1, 1), point(1, 2)).unwrap(),
        Curve3::line(point(1, 2), point(3, 2)).unwrap(),
        Curve3::line(point(3, 2), point(3, 1)).unwrap(),
        Curve3::rational_bezier(
            vec![
                point(3, 1),
                Point3::new(2.into(), height - Real::one(), 0.into()),
                point(1, 1),
            ],
            vec![Real::one(); 3],
        )
        .unwrap(),
    ];
    let inner = native_wire(&mut builder, &plane, &inner_curves).unwrap();
    let relation = builder
        .build_wire_curve_path(outer)
        .unwrap()
        .intersect_path(&builder.build_wire_curve_path(inner).unwrap())
        .unwrap();
    assert!(
        !relation.is_complete() && relation.contacts().is_empty(),
        "{relation:?}"
    );
    let pair = &relation.blockers()[0];
    assert_eq!(
        [pair.first_curve_index(), pair.second_curve_index()],
        [0, 3]
    );
    let expected = Err(BuildError::IncompleteWireIntersection {
        wires: [outer, inner],
        curves: [0, 3],
        blocker: pair.blocker().clone(),
    });
    assert_eq!(builder.validate_wire_nesting(outer, &[inner]), expected);

    // With both wires inside a larger rectangle, the same blocked span pair
    // is reached during the hole-to-hole pass.
    let corners = [point(-1, -1), point(5, -1), point(5, 5), point(-1, 5)];
    let enclosing = (0..4)
        .map(|i| Curve3::line(corners[i].clone(), corners[(i + 1) % 4].clone()).unwrap())
        .collect::<Vec<_>>();
    let enclosing = native_wire(&mut builder, &plane, &enclosing).unwrap();
    assert_eq!(
        builder.validate_wire_nesting(enclosing, &[outer, inner]),
        expected
    );
}

/// The chord meets this returning cubic only at its ends. Its own interior
/// visits (6,6) twice, at t = 1/3 and t = 2/3.
#[test]
fn a_self_crossing_inside_one_cubic_invalidates_its_wire() {
    let cubic = Curve3::rational_bezier(
        vec![point(12, 0), point(-1, 9), point(13, 9), point(0, 0)],
        vec![Real::one(); 4],
    )
    .unwrap();
    for n in [1, 2] {
        let t = (Real::from(n) / Real::from(3)).unwrap().into();
        assert_eq!(
            cubic.point_at(&t).unwrap().try_coordinates(),
            Some(&point(6, 6))
        );
    }
    let chord = Curve3::line(point(0, 0), point(12, 0)).unwrap();
    let result = native_sheet(vec![chord.clone(), cubic]).map(|_| ());
    assert!(
        matches!(result, Err(BuildError::SelfIntersectingWire(_))),
        "{result:?}"
    );

    // x = 12(1-t), y = 27t(1-t) enclose exactly 54 square units.
    let simple = Curve3::rational_bezier(
        vec![point(12, 0), point(8, 9), point(4, 9), point(0, 0)],
        vec![Real::one(); 4],
    )
    .unwrap();
    replay_area(&native_sheet(vec![chord, simple]).unwrap(), &Real::from(54));
}

/// A rational arc returns to the left chart side. The straight return path
/// can close on either side of the arc, reversing the material winding.
#[test]
fn same_side_tensor_trim_orientation_follows_the_return_path() {
    let patch = Surface::rational_bezier(
        vec![
            vec![point(0, 0), point(1, 0)],
            vec![point(0, 1), point(1, 1)],
        ],
        vec![vec![Real::one(); 2]; 2],
    )
    .unwrap();
    let uv = |x: i32, y: i32| {
        CurvePoint2::new(
            (Real::from(x) / Real::from(4)).unwrap(),
            (Real::from(y) / Real::from(4)).unwrap(),
        )
    };
    let arc = Curve2::try_from(
        RationalBezier2::try_new(
            vec![uv(0, 1), uv(1, 1), uv(1, 2), uv(1, 3), uv(0, 3)],
            vec![
                Real::one(),
                Real::one(),
                Real::one(),
                Real::one(),
                Real::from(2),
            ],
        )
        .unwrap(),
    )
    .unwrap();
    for right_return in [true, false] {
        let mut path = vec![arc.clone()];
        let corners = if right_return {
            vec![uv(0, 3), uv(2, 3), uv(2, 1), uv(0, 1)]
        } else {
            vec![uv(0, 3), uv(0, 1)]
        };
        path.extend(corners.windows(2).map(|ends| {
            Curve2::try_from(LineSeg2::try_new(ends[0].clone(), ends[1].clone()).unwrap()).unwrap()
        }));
        for reversed in [false, true] {
            let mut curves = path.clone();
            if reversed {
                curves = curves.iter().rev().map(|c| c.reversed().unwrap()).collect();
            }
            let mut builder = ArenaModelBuilder::new();
            let surface = builder.surface(patch.clone()).unwrap();
            let vertices: Vec<_> = curves
                .iter()
                .map(|c| builder.vertex(patch.point_at(&c.start()).unwrap()).unwrap())
                .collect();
            let mut uses = Vec::new();
            for (i, source) in curves.into_iter().enumerate() {
                let spatial = Curve3::tensor_image(patch.clone(), source.clone()).unwrap();
                let domain = spatial.domain().clone();
                let curve = builder.curve(spatial).unwrap();
                let edge = builder
                    .edge(
                        vertices[i],
                        vertices[(i + 1) % vertices.len()],
                        curve,
                        domain,
                    )
                    .unwrap();
                let pcurve = builder.pcurve(Pcurve::new(source)).unwrap();
                uses.push(
                    builder
                        .edge_use(
                            edge,
                            Direction::Forward,
                            pcurve,
                            ParameterCorrespondence::identity(),
                        )
                        .unwrap(),
                );
            }
            let wire = builder.wire(uses).unwrap();
            let (correct, incorrect) = if right_return != reversed {
                (Orientation::Reversed, Orientation::Forward)
            } else {
                (Orientation::Forward, Orientation::Reversed)
            };
            assert_eq!(
                builder.face(surface, incorrect, wire, vec![]),
                Err(BuildError::InconsistentWireOrientation(wire))
            );
            let face = builder.face(surface, correct, wire, vec![]).unwrap();
            builder.shell(vec![face]).unwrap();
            let json = builder.finish().unwrap().to_json().unwrap();
            let cold = crate::persistence::ImportedModel::from_json(
                &json,
                &crate::ArchiveLimits::default(),
            )
            .unwrap()
            .validate()
            .unwrap();
            assert_eq!(cold.to_json().unwrap(), json);
        }
    }
}

/// Join two unit-weight quadratics at their shared middle control
/// using a double knot at parameter one.
fn quadratic_pair(points: [Point3; 5]) -> Curve3 {
    Curve3::nurbs(
        2,
        points.into(),
        vec![Real::one(); 5],
        [0, 0, 0, 1, 1, 2, 2, 2].map(Real::from).to_vec(),
    )
    .unwrap()
}

/// Trace two quadratic spans from (4,0) to (0,1). A small positive
/// height lifts the first span above its chord or puts the second
/// span's minimum just above the base.
fn mixed_spline_loop(returns: bool, height: Real) -> Vec<Curve3> {
    let (a, b, c) = if returns {
        (
            Point3::new(3.into(), height, 0.into()),
            point(2, 0),
            point(1, 1),
        )
    } else {
        (
            point(3, 1),
            point(2, 1),
            Point3::new(1.into(), height - Real::one(), 0.into()),
        )
    };
    vec![
        Curve3::line(point(0, 0), point(4, 0)).unwrap(),
        quadratic_pair([point(4, 0), a, b, c, point(0, 1)]),
        Curve3::line(point(0, 1), point(0, 0)).unwrap(),
    ]
}

/// The base and spline have one known contact and one unresolved pair.
/// Move them across the closing seam and exchange their operand order.
/// A visit at the interior knot proves self-contact. A visit at the
/// designated endpoint leaves the span blocker in its original charts.
#[test]
fn adjacent_return_with_unresolved_span() {
    for returns in [false, true] {
        for reverse in [false, true] {
            let mut curves = mixed_spline_loop(returns, unresolved_positive_difference());
            if reverse {
                curves = curves.iter().rev().map(|c| c.reversed().unwrap()).collect();
            }
            for _ in 0..3 {
                let mut builder = ArenaModelBuilder::new();
                let plane = Surface::plane(point(0, 0), Vector3::x(), Vector3::y()).unwrap();
                let wire = native_wire(&mut builder, &plane, &curves).unwrap();
                let path = builder.build_wire_curve_path(wire).unwrap();
                let spline = curves
                    .iter()
                    .position(|c| c.kind() == Curve3Kind::Nurbs)
                    .unwrap();
                let line = (spline + if reverse { 1 } else { 2 }) % 3;
                let (a, b) = (spline.min(line), spline.max(line));
                let report = path.curves()[a].intersect_curve(&path.curves()[b]).unwrap();
                assert!(report.overlaps().is_empty() && report.parameter_components().is_empty());
                let [contact] = report.contacts() else {
                    panic!("expected one certified contact")
                };
                let [blocker] = report.blockers() else {
                    panic!("expected one blocked span pair")
                };
                let (base_at, spline_at, base_span, spline_span) = if line < spline {
                    (
                        contact.first(),
                        contact.second(),
                        blocker.first_span_index(),
                        blocker.second_span_index(),
                    )
                } else {
                    (
                        contact.second(),
                        contact.first(),
                        blocker.second_span_index(),
                        blocker.first_span_index(),
                    )
                };
                let (u, v) = if returns {
                    ((Real::one() / Real::from(2)).unwrap(), Real::one())
                } else if reverse {
                    (Real::zero(), Real::from(2))
                } else {
                    (Real::one(), Real::zero())
                };
                assert_eq!(base_at.parameter().unwrap().scalar(), Some(&u));
                assert_eq!(spline_at.parameter().unwrap().scalar(), Some(&v));
                assert_eq!(base_span, 0);
                assert_eq!(spline_span, usize::from(returns == reverse));
                assert_eq!(
                    blocker.kind(),
                    &hypercurve::CurveIntersectionPairBlockerKind2::Uncertain(
                        hypercurve::UncertaintyReason::RealSign
                    )
                );
                let expected = if returns {
                    BuildError::SelfIntersectingWire(wire)
                } else {
                    BuildError::IncompleteWireIntersection {
                        wires: [wire, wire],
                        curves: [a, b],
                        blocker: blocker.clone(),
                    }
                };
                for policy in [
                    hypercurve::PredicatePolicy::STRICT,
                    hypercurve::PredicatePolicy::APPROXIMATE_512,
                ] {
                    let outcome = hypercurve::evaluate_under(policy, || {
                        native_sheet(curves.clone()).unwrap_err()
                    });
                    assert_eq!(outcome.certified().unwrap(), expected);
                }
                assert_eq!(builder.validate_curve_path_simplicity(wire), Err(expected));
                curves.rotate_left(1);
            }
        }
    }
    // At height one each span has width two and mean ordinate 2/3.
    let simple = native_sheet(mixed_spline_loop(false, Real::one())).unwrap();
    replay_area(&simple, &(Real::from(8) / Real::from(3)).unwrap());
}

/// Two opposed quadratics approach the outer rectangle at their midpoints.
/// With a lower ceiling the sides cross it, even though the bottom pair
/// remains unresolved. Without a crossing the first blocked pair wins.
#[test]
fn nesting_contact_and_blocker_order() {
    let mut builder = ArenaModelBuilder::new();
    let plane = Surface::plane(point(0, 0), Vector3::x(), Vector3::y()).unwrap();
    let h = unresolved_positive_difference();
    let arch = |from, to, y| {
        Curve3::rational_bezier(
            vec![from, Point3::new(2.into(), y, 0.into()), to],
            vec![Real::one(); 3],
        )
        .unwrap()
    };
    let inner = native_wire(
        &mut builder,
        &plane,
        &[
            Curve3::line(point(1, 1), point(1, 3)).unwrap(),
            arch(point(1, 3), point(3, 3), Real::from(5) - &h),
            Curve3::line(point(3, 3), point(3, 1)).unwrap(),
            arch(point(3, 1), point(1, 1), h - Real::one()),
        ],
    )
    .unwrap();
    for top in [4, 2] {
        let corners = [point(0, 0), point(4, 0), point(4, top), point(0, top)];
        let mut sides = (0..4)
            .map(|i| Curve3::line(corners[i].clone(), corners[(i + 1) % 4].clone()).unwrap())
            .collect::<Vec<_>>();
        for bottom in [0, 2] {
            let outer = native_wire(&mut builder, &plane, &sides).unwrap();
            let relation = builder
                .build_wire_curve_path(outer)
                .unwrap()
                .intersect_path(&builder.build_wire_curve_path(inner).unwrap())
                .unwrap();
            let indices = relation
                .blockers()
                .iter()
                .map(|b| [b.first_curve_index(), b.second_curve_index()])
                .collect::<Vec<_>>();
            let expected = if top == 2 {
                assert_eq!(relation.contacts().len(), 2);
                assert_eq!(indices, [[bottom, 3]]);
                let contacts = relation
                    .contacts()
                    .iter()
                    .map(|c| [c.first_curve_index(), c.second_curve_index()])
                    .collect::<Vec<_>>();
                assert_eq!(contacts, [[2 - bottom, 0], [2 - bottom, 2]]);
                BuildError::IntersectingFaceWires {
                    first: outer,
                    second: inner,
                }
            } else {
                assert!(relation.contacts().is_empty());
                assert_eq!(
                    indices,
                    if bottom == 0 {
                        [[0, 3], [2, 1]]
                    } else {
                        [[0, 1], [2, 3]]
                    }
                );
                BuildError::IncompleteWireIntersection {
                    wires: [outer, inner],
                    curves: indices[0],
                    blocker: relation.blockers()[0].blocker().clone(),
                }
            };
            assert_eq!(
                builder.validate_wire_nesting(outer, &[inner]),
                Err(expected)
            );
            sides.rotate_left(2);
        }
    }
}

/// A failed path reservation must leave both the staged wire and
/// its ownership available for a second face construction.
#[test]
fn wire_path_reservation_retry() {
    let mut builder = ArenaModelBuilder::new();
    let plane = Surface::plane(point(0, 0), Vector3::x(), Vector3::y()).unwrap();
    let surface = builder.surface(plane.clone()).unwrap();
    let curves = mixed_spline_loop(false, Real::one());
    let wire = native_wire(&mut builder, &plane, &curves).unwrap();
    let mut build = || builder.face(surface, Orientation::Forward, wire, vec![]);
    let result = crate::reservation::with_refused_reservation::<Curve2, _>(0, &mut build);
    assert_eq!(
        result,
        Err(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    );
    let face = build().unwrap();
    builder.shell(vec![face]).unwrap();
    replay_area(
        &builder.finish().unwrap(),
        &(Real::from(8) / Real::from(3)).unwrap(),
    );
}

/// The upper semicircle meets the first span and comes arbitrarily
/// close to the second. Isolated contacts cannot certify coverage.
#[test]
fn boundary_mixed_evidence() {
    let h = unresolved_positive_difference();
    let spline = quadratic_pair([
        point(4, -1),
        point(3, -5),
        point(2, 1),
        Point3::new(1.into(), h - Real::one(), 0.into()),
        point(0, 1),
    ]);
    let plane = Surface::plane(point(0, 0), Vector3::x(), Vector3::y()).unwrap();
    let trace = SurfaceIntersectionCurve::on_plane(
        Curve3::circle_arc(
            point(1, -2),
            Vector3::x(),
            Vector3::y(),
            2.into(),
            Real::zero(),
            Real::pi(),
        )
        .unwrap(),
        &plane,
    )
    .unwrap();
    let other = SurfaceIntersectionCurve::on_plane(spline.clone(), &plane).unwrap();
    let report = trace
        .first_pcurve()
        .materialize()
        .unwrap()
        .curve()
        .intersect_curve(other.first_pcurve().materialize().unwrap().curve())
        .unwrap();
    assert_eq!(report.contacts().len(), 1);
    assert_eq!(report.contacts()[0].second().span_index(), 0);
    assert!(report.overlaps().is_empty() && report.parameter_components().is_empty());
    assert_eq!(report.blockers().len(), 2);
    for (i, blocker) in report.blockers().iter().enumerate() {
        assert_eq!(
            (blocker.first_span_index(), blocker.second_span_index()),
            (i, 1)
        );
        assert_eq!(
            blocker.kind(),
            &hypercurve::CurveIntersectionPairBlockerKind2::Uncertain(
                hypercurve::UncertaintyReason::RealSign
            )
        );
    }
    let model = native_sheet(vec![
        spline,
        Curve3::line(point(0, 1), point(0, -6)).unwrap(),
        Curve3::line(point(0, -6), point(4, -6)).unwrap(),
        Curve3::line(point(4, -6), point(4, -1)).unwrap(),
    ])
    .unwrap();
    let face = model.faces().next().unwrap().0;
    assert!(
        model
            .retained_surface_trace_on_boundary(face, &trace, SurfaceIntersectionOperand::First)
            .unwrap()
            .is_none()
    );
    assert!(!report.is_complete());

    // On a larger sheet neither trace is a boundary. The same pair of
    // pcurves must carry its undecided sign through partition selection.
    let sheet = native_sheet(vec![
        Curve3::line(point(-2, -8), point(6, -8)).unwrap(),
        Curve3::line(point(6, -8), point(6, 2)).unwrap(),
        Curve3::line(point(6, 2), point(-2, 2)).unwrap(),
        Curve3::line(point(-2, 2), point(-2, -8)).unwrap(),
    ])
    .unwrap();
    let face = sheet.faces().next().unwrap().0;
    let first = SurfaceIntersectionOperand::First;
    for pair in [[trace.clone(), other.clone()], [other, trace]] {
        let failure = sheet
            .split_face_by_surface_curves(face, &pair, first)
            .unwrap_err();
        assert_eq!(
            failure,
            TopologyEditError::Geometry(GeometryError::PlanarClassificationUnresolved(
                hypercurve::UncertaintyReason::RealSign
            ))
        );
    }
}

/// A line followed by a spline needs a second segment attempt after
/// coalescing. Only the geometric refusal permits the exact path fallback.
#[test]
fn contour_reassembly_storage_retry() {
    use crate::reservation::with_refused_reservation;
    let mut builder = ArenaModelBuilder::new();
    let plane = Surface::plane(point(0, 0), Vector3::x(), Vector3::y()).unwrap();
    let wire = native_wire(&mut builder, &plane, &mixed_spline_loop(false, Real::one())).unwrap();
    let run = || builder.build_wire_contour(wire);
    let error = GeometryError::Numeric(hyperreal::Problem::Exhausted);
    assert_eq!(
        with_refused_reservation::<Segment2, _>(1, run).unwrap_err(),
        BuildError::Geometry(error.clone())
    );
    assert_eq!(
        run().unwrap_err(),
        BuildError::Geometry(GeometryError::UnsupportedPcurveContour)
    );
    let surface = builder.surface(plane).unwrap();
    let face = builder
        .face(surface, Orientation::Forward, wire, vec![])
        .unwrap();
    builder.shell(vec![face]).unwrap();
    let model = builder.finish().unwrap();
    let run = || model.face_contours(face);
    assert_eq!(
        with_refused_reservation::<Segment2, _>(1, run).unwrap_err(),
        error
    );
    assert_eq!(run().unwrap_err(), GeometryError::UnsupportedPcurveContour);
    assert_eq!(model.face_curve_paths(face).unwrap()[0].curves().len(), 3);
    replay_area(&model, &(Real::from(8) / Real::from(3)).unwrap());
}
