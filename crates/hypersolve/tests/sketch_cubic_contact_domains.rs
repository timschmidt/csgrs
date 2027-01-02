//! Candidate-domain regressions for oriented cubic tangency, G2 and parametric C2.

/// Reuse the original projected G2 packet and its construction oracle.
#[path = "../fuzz/fuzz_targets/support/projected_cubic_g2.rs"]
mod projected_cubic_g2;

/// Compare candidate violations with the retained proof forms and retry the original bindings.
#[path = "support/sketch_contact.rs"]
mod sketch_contact;

use hypersolve::{SketchEntityHandle, SketchLineEndpoint, SketchSolveProblem};
use sketch_contact::check_replay;

/// Make an XY workplane through the origin with the identity frame.
fn xy(s: &mut SketchSolveProblem) -> SketchEntityHandle {
    let origin = s.add_point3d("origin", 0.into(), 0.into(), 0.into());
    let normal = s.add_normal3d("q", 1.into(), 0.into(), 0.into(), 0.into());
    s.add_workplane("XY", origin, normal)
}

/// At t = 0 the planar velocity is (3,0). Spatial controls also move in Z,
/// so collapsing the XY velocity leaves a regular spatial curve.
fn cubic(s: &mut SketchSolveProblem, name: &str, spatial: bool) -> SketchEntityHandle {
    let [a, b, c, d] = [0, 1, 2, 3].map(|x: i32| {
        let n = format!("{name}{x}");
        if spatial {
            s.add_point3d(n, x.into(), 0.into(), x.into())
        } else {
            s.add_point2d(n, x.into(), 0.into())
        }
    });
    if spatial {
        s.add_cubic3(name, a, b, c, d)
    } else {
        s.add_cubic2(name, a, b, c, d)
    }
}

/// Measure from the selected line endpoint toward the other for either storage
/// order. The cubic x(t) = 3t keeps its positive derivative at t = 1 and also
/// admits contact at x = 6 for an unrestricted parameter t = 2.
#[test]
fn cubic_line_requires_both_measured_directions() {
    use SketchLineEndpoint::{End, Start};
    for (spatial_line, spatial_cubic) in [(false, false), (true, false), (true, true)] {
        for selected in [Start, End] {
            let mut s = SketchSolveProblem::new();
            let a = cubic(&mut s, "a", spatial_cubic);
            let t = s.add_parameter("t", 0.into());
            let [p, q] = [("p", 0_i32), ("end", 1)].map(|(name, x)| {
                if spatial_line {
                    s.add_point3d(name, x.into(), 0.into(), x.into())
                } else {
                    s.add_point2d(name, x.into(), 0.into())
                }
            });
            let (first, last) = if selected == Start { (p, q) } else { (q, p) };
            let h = if spatial_line {
                let plane = xy(&mut s);
                let l = s.add_line_segment3("line", first, last);
                if spatial_cubic {
                    s.add_projected_cubic_curve_line_tangent3("contact", plane, a, t, l, selected)
                } else {
                    s.add_projected_cubic_line_tangent3("contact", plane, a, t, l, selected)
                }
            } else {
                let l = s.add_line_segment2("line", first, last);
                s.add_cubic_line_tangent2("contact", a, t, l, selected)
            };
            check_replay(&s, h, &[("t", 2), ("p.x", 6), ("end.x", 7)], &[]);
            for name in ["a1.x", "end.x"] {
                for x in [0, -1] {
                    check_replay(&s, h, &[(name, x)], &[3 + usize::from(spatial_line)]);
                }
            }
            // At t = 1 the cubic still points along +x for either line selector.
            check_replay(&s, h, &[("t", 1), ("p.x", 3), ("end.x", 4)], &[]);
        }
    }
}

/// Equal zero curvature is defined for the two straight regular jets. Vanishing
/// speed invalidates G1 and G2 even when all denominator-cleared equations vanish.
#[test]
fn cubic_pairs_require_regular_oriented_tangents_for_g1_and_g2() {
    for spatial in [false, true] {
        for g2 in [false, true] {
            let mut s = SketchSolveProblem::new();
            let a = cubic(&mut s, "a", spatial);
            let b = cubic(&mut s, "b", spatial);
            let t = s.add_parameter("t", 0.into());
            let h = match (spatial, g2) {
                (true, true) => {
                    let p = xy(&mut s);
                    s.add_projected_cubic_curve_cubic_curve_g2_continuity3("contact", p, a, t, b, t)
                }
                (true, false) => {
                    let p = xy(&mut s);
                    s.add_projected_cubic_curve_cubic_curve_tangent3("contact", p, a, t, b, t)
                }
                (false, true) => s.add_cubic_cubic_g2_continuity2("contact", a, t, b, t),
                (false, false) => s.add_cubic_cubic_tangent2("contact", a, t, b, t),
            };
            let orientation = 3 + usize::from(spatial);
            for name in ["a1.x", "b1.x"] {
                for x in [0, -1] {
                    check_replay(&s, h, &[(name, x)], &[orientation]);
                }
            }
            if g2 {
                check_replay(&s, h, &[("a2.y", 1), ("b2.y", -1)], &[orientation + 2]);
            }
        }
    }
}

/// The projected polynomials 3t and 9+3u meet at x=6 for t=2 and u=−1.
/// Both finite spans exclude that contact, for opposite parameter bounds.
#[test]
fn projected_cubic_tangency_replays_both_parameters_outside_their_spans() {
    let mut s = SketchSolveProblem::new();
    let plane = xy(&mut s);
    let first = cubic(&mut s, "a", true);
    let [a, b, c, d] =
        [9, 10, 11, 12].map(|x: i32| s.add_point3d(format!("b{x}"), x.into(), 0.into(), 20.into()));
    let second = s.add_cubic3("b", a, b, c, d);
    let t = s.add_parameter("t", 2.into());
    let u = s.add_parameter("u", (-1).into());
    let contact = s.add_projected_cubic_curve_cubic_curve_tangent3(
        "projected contact",
        plane,
        first,
        t,
        second,
        u,
    );
    check_replay(&s, contact, &[], &[]);
    check_replay(&s, contact, &[("t", 1)], &[1]);
    check_replay(&s, contact, &[("u", 0)], &[1]);

    let first_range = s.add_parameter_range("first span", t, Some(0.into()), Some(1.into()));
    let second_range = s.add_parameter_range("second span", u, Some(0.into()), Some(1.into()));
    let lowering = s.lower_to_problem();
    let context = hypersolve::context_from_problem(&lowering.problem);
    let replay = hypersolve::certify_candidate(&lowering.problem.analyze(), &context);
    assert_eq!(replay.certified_satisfied_rows, 7);
    assert_eq!(replay.certified_violation_rows, 2);
    for (index, range) in [(6, first_range), (7, second_range)] {
        let row = &lowering.rows[index];
        assert_eq!(row.constraint, range);
        assert!(
            replay.rows[row.residual_index.unwrap()]
                .status
                .is_certified_violation()
        );
    }
}

/// C2 compares the two parameterized jets. Equal stationary jets with nonzero
/// acceleration satisfy its coordinate equations in XY and in projection.
#[test]
fn equal_stationary_jets_admit_parametric_c2() {
    for spatial in [false, true] {
        let mut s = SketchSolveProblem::new();
        let a = cubic(&mut s, "a", spatial);
        let b = cubic(&mut s, "b", spatial);
        let t = s.add_parameter("t", 0.into());
        let h = if spatial {
            let plane = xy(&mut s);
            s.add_projected_cubic_curve_cubic_curve_c2_continuity3("join", plane, a, t, b, t)
        } else {
            s.add_cubic_cubic_c2_continuity2("join", a, t, b, t)
        };
        check_replay(&s, h, &[("a1.x", 0), ("b1.x", 0)], &[]);
    }
}

/// Both jets have velocity (3, 0) and signed curvature 2/3. Adding (6, 0)
/// to one acceleration preserves G2 and violates exactly the x acceleration row of C2.
#[test]
fn tangential_acceleration_can_differ_at_equal_contact_speed() {
    for spatial in [false, true] {
        for g2 in [false, true] {
            let mut s = SketchSolveProblem::new();
            let a = cubic(&mut s, "a", spatial);
            let b = cubic(&mut s, "b", spatial);
            let t = s.add_parameter("t", 0.into());
            let contact = match (spatial, g2) {
                (false, true) => s.add_cubic_cubic_g2_continuity2("g2", a, t, b, t),
                (false, false) => s.add_cubic_cubic_c2_continuity2("c2", a, t, b, t),
                (true, true) => {
                    let plane = xy(&mut s);
                    s.add_projected_cubic_curve_cubic_curve_g2_continuity3("g2", plane, a, t, b, t)
                }
                (true, false) => {
                    let plane = xy(&mut s);
                    s.add_projected_cubic_curve_cubic_curve_c2_continuity3("c2", plane, a, t, b, t)
                }
            };
            let failed = [4 + usize::from(spatial)];
            check_replay(
                &s,
                contact,
                &[("a2.y", 1), ("b2.y", 1), ("b2.x", 3)],
                if g2 { &[] } else { &failed },
            );
        }
    }
}

/// The nonconstant cubic x(t) = 3t(2t−1)² returns to the origin at t = 1/2.
/// Its zero velocity makes curvature undefined even though both curvature numerators vanish.
#[test]
fn interior_stationary_point_cannot_certify_a_g2_construction() {
    let mut s = SketchSolveProblem::new();
    let [p, q, r, u] =
        [0_i32, 1, -2, 3].map(|x| s.add_point2d(format!("p{x}"), x.into(), 0.into()));
    let a = s.add_cubic2("fold", p, q, r, u);
    let b = cubic(&mut s, "b", false);
    let half = hyperreal::Rational::from(1) / hyperreal::Rational::from(2);
    let t = s.add_parameter("t", half.into());
    let zero = s.add_parameter("zero", 0.into());
    s.add_cubic_cubic_g2_continuity2("join", a, t, b, zero);
    let certificate = hypersolve::certify_sketch_construction(&s);
    assert_eq!(
        certificate.status(),
        hypersolve::SketchConstructionCertificateStatus::ReplayRejected
    );
    let replay = certificate.residual_replay();
    assert_eq!(replay.certified_violation_rows, 1);
    assert_eq!(replay.certified_satisfied_rows, 5);
    assert!(matches!(
        replay.rows[3].status,
        hypersolve::CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// Reproduce the projected G2 fuzz packet with a vertical unit control step.
/// Moving the next control along the line changes speed while preserving zero curvature.
#[test]
fn projected_vertical_g2_allows_positive_changes_of_speed() {
    // Original fuzz packet with mode 2, dx = 0, dy = 1 and a unit displacement.
    let mut packet = [0; 30];
    packet[0] = 2;
    packet[11] = 4;
    packet[12] = 5;
    projected_cubic_g2::check_packet(&packet);
    let mut s = SketchSolveProblem::new();
    let plane = xy(&mut s);
    let [a, b, c, join, e, f, g] = [0_i32, 1, 2, 3, 4, 5, 6]
        .map(|y| s.add_point3d(format!("p{y}"), 0.into(), y.into(), 0.into()));
    let first = s.add_cubic3("first", a, b, c, join);
    let second = s.add_cubic3("second", join, e, f, g);
    let one = s.add_parameter("one", 1.into());
    let zero = s.add_parameter("zero", 0.into());
    let h = s.add_projected_cubic_curve_cubic_curve_g2_continuity3(
        "join", plane, first, one, second, zero,
    );
    check_replay(&s, h, &[("p4.y", 5)], &[]);
    check_replay(&s, h, &[("p4.y", 3)], &[4]);
    check_replay(&s, h, &[("p4.y", 2)], &[4]);
    check_replay(&s, h, &[("p4.x", 1)], &[3, 5]);
}

/// At zero, B(t) = (3t, 3t²) and B(2t) have the same nonzero signed curvature.
/// Their parameter velocities and accelerations differ by factors of two and four.
#[test]
fn speed_rescaling_preserves_curved_g2_but_changes_c2() {
    for spatial in [false, true] {
        let mut s = SketchSolveProblem::new();
        let mut parabola = |scale: i32| {
            let name = format!("parabola{scale}");
            let [a, b, c, d] = [(0, 0), (1, 0), (2, 1), (3, 3)].map(|(x, y)| {
                let label = format!("{name}.{x}");
                if spatial {
                    s.add_point3d(
                        label,
                        (x * scale).into(),
                        (y * scale * scale).into(),
                        (x + scale).into(),
                    )
                } else {
                    s.add_point2d(label, (x * scale).into(), (y * scale * scale).into())
                }
            });
            if spatial {
                s.add_cubic3(name, a, b, c, d)
            } else {
                s.add_cubic2(name, a, b, c, d)
            }
        };
        let a = parabola(1);
        let b = parabola(2);
        let t = s.add_parameter("t", 0.into());
        let (g2, c2) = if spatial {
            let plane = xy(&mut s);
            (
                s.add_projected_cubic_curve_cubic_curve_g2_continuity3("g2", plane, a, t, b, t),
                s.add_projected_cubic_curve_cubic_curve_c2_continuity3("c2", plane, a, t, b, t),
            )
        } else {
            (
                s.add_cubic_cubic_g2_continuity2("g2", a, t, b, t),
                s.add_cubic_cubic_c2_continuity2("c2", a, t, b, t),
            )
        };
        let lowering = s.lower_to_problem();
        let ctx = hypersolve::context_from_problem(&lowering.problem);
        for (handle, expected) in [(g2, [0, 0, 0, 18, 0, 2592]), (c2, [0, 0, -3, 0, 0, -18])] {
            let forms = s.residual_forms_for_constraint(handle).forms;
            let values: Vec<_> = forms[usize::from(spatial)..]
                .iter()
                .map(|form| form.residual.eval_real(ctx.bindings()).unwrap())
                .collect();
            assert_eq!(values, expected.map(hyperreal::Real::from));
        }
        let replay = hypersolve::certify_candidate(&lowering.problem.analyze(), &ctx);
        let rejected: Vec<_> = replay
            .rows
            .iter()
            .filter(|row| row.status.is_certified_violation())
            .map(|row| row.constraint_index)
            .collect();
        let c2_start = 6 + 2 * usize::from(spatial);
        assert_eq!(rejected, [c2_start + 2, c2_start + 5]);
        assert_eq!(replay.certified_satisfied_rows, replay.rows.len() - 2);
    }
}

/// The polynomials 3t and 9+6u meet at t=2 and u=−1/2 with velocities
/// three and six. Check the signed dot product and rebind each parameter separately.
#[test]
fn planar_cubic_tangency_accepts_different_speeds_outside_both_spans() {
    let mut sketch = SketchSolveProblem::new();
    let first = cubic(&mut sketch, "first", false);
    let [a, b, c, d] =
        [9_i32, 11, 13, 15].map(|x| sketch.add_point2d(format!("b{x}"), x.into(), 0.into()));
    let second = sketch.add_cubic2("second", a, b, c, d);
    let t = sketch.add_parameter("t", 2.into());
    let u = sketch.add_parameter(
        "u",
        (hyperreal::Rational::from(-1) / hyperreal::Rational::from(2)).into(),
    );
    let handle = sketch.add_cubic_cubic_tangent2("join", first, t, second, u);
    let problem = sketch.lower_to_problem();
    let context = hypersolve::context_from_problem(&problem.problem);
    let forms = sketch.residual_forms_for_constraint(handle).forms;
    let values: Vec<_> = forms
        .iter()
        .map(|form| form.residual.eval_real(context.bindings()).unwrap())
        .collect();
    assert_eq!(values, [0, 0, 0, 18].map(hyperreal::Real::from));
    check_replay(&sketch, handle, &[("t", 1)], &[0]);
    check_replay(&sketch, handle, &[("u", 0)], &[0]);
}

/// Compare P(t) = (3t, 3t²) and Q(u) = P(3 + su) + (0, 3k(1 + su)²)
/// at t = 2 and u = −1/s. Both parameters lie outside the finite spans.
/// For the spatial case the frame maps YZ to the measured plane, dropping
/// the extra X coordinate. Return G1, G2 and C2 handles in that order.
fn polynomial_contacts(
    spatial: bool,
    scale: i64,
    bend: i64,
) -> (SketchSolveProblem, [hypersolve::SketchConstraintHandle; 3]) {
    let mut sketch = SketchSolveProblem::new();
    let mut curve = |name: &str, controls: [(i64, i64); 4]| {
        let [a, b, c, d] = controls.map(|(x, y)| {
            let label = format!("{name}{x}");
            if spatial {
                sketch.add_point3d(label, (x * x).into(), x.into(), y.into())
            } else {
                sketch.add_point2d(label, x.into(), y.into())
            }
        });
        if spatial {
            sketch.add_cubic3(name, a, b, c, d)
        } else {
            sketch.add_cubic2(name, a, b, c, d)
        }
    };
    let p = curve("p", [(0, 0), (1, 0), (2, 1), (3, 3)]);
    // Q's y coefficients in ascending powers of u.
    let a = 27 + 3 * bend;
    let b = (18 + 6 * bend) * scale;
    let c = 3 * (1 + bend) * scale.pow(2);
    let q = curve(
        "q",
        [
            (9, a),
            (9 + scale, a + b / 3),
            (9 + 2 * scale, a + (2 * b + c) / 3),
            (9 + 3 * scale, a + b + c),
        ],
    );
    let t = sketch.add_parameter("t", 2.into());
    let u = sketch.add_parameter(
        "u",
        hyperreal::Rational::fraction(-1, scale as u64)
            .unwrap()
            .into(),
    );
    let contacts = if spatial {
        let origin = sketch.add_point3d("origin", 0.into(), 0.into(), 0.into());
        let h = hyperreal::Real::from(hyperreal::Rational::fraction(1, 2).unwrap());
        let normal = sketch.add_normal3d("frame", h.clone(), h.clone(), h.clone(), h);
        let plane = sketch.add_workplane("YZ", origin, normal);
        [
            sketch.add_projected_cubic_curve_cubic_curve_tangent3("g1", plane, p, t, q, u),
            sketch.add_projected_cubic_curve_cubic_curve_g2_continuity3("g2", plane, p, t, q, u),
            sketch.add_projected_cubic_curve_cubic_curve_c2_continuity3("c2", plane, p, t, q, u),
        ]
    } else {
        [
            sketch.add_cubic_cubic_tangent2("g1", p, t, q, u),
            sketch.add_cubic_cubic_g2_continuity2("g2", p, t, q, u),
            sketch.add_cubic_cubic_c2_continuity2("c2", p, t, q, u),
        ]
    };
    (sketch, contacts)
}

/// At contact the first velocity is (3, 12) and the second is s times that
/// vector. The vertical accelerations are 6 and 6s²(1 + k), so k = −2
/// reverses curvature while preserving its magnitude.
#[test]
fn independent_parameters_separate_tangency_curvature_and_parametric_contact() {
    use hypersolve::ConstraintKind::{Equality, GreaterOrEqual, GreaterThan};
    for spatial in [false, true] {
        for scale in [1_i64, 2] {
            for bend in [-2_i64, -1, 0, 1] {
                let (sketch, [g1, g2, c2]) = polynomial_contacts(spatial, scale, bend);
                let lowering = sketch.lower_to_problem();
                let context = hypersolve::context_from_problem(&lowering.problem);
                let replay = hypersolve::certify_candidate(&lowering.problem.analyze(), &context);
                let dot = 153 * scale;
                let sign = 18_i64.pow(2) * scale.pow(3) * (1 + bend);
                let magnitude =
                    18_i64.pow(2) * (153 * scale.pow(2)).pow(3) * (1 - (1 + bend).pow(2));
                let velocity = 3 * (1 - scale);
                let acceleration = 6 * (1 - scale.pow(2) * (1 + bend));
                let mut index = 0;
                for (handle, expected) in [
                    (g1, &[0, 0, 0, dot][..]),
                    (g2, &[0, 0, 0, dot, magnitude, sign]),
                    (c2, &[0, 0, velocity, 4 * velocity, 0, acceleration]),
                ] {
                    let forms = sketch.residual_forms_for_constraint(handle).forms;
                    let frame = usize::from(spatial);
                    assert_eq!(forms.len(), expected.len() + frame);
                    for (i, form) in forms.iter().enumerate() {
                        let raw = if i < frame { 0 } else { expected[i - frame] };
                        let (kind, signed, valid) = if handle != c2 && i == frame + 3 {
                            (GreaterThan, -raw, raw > 0)
                        } else if handle == g2 && i == frame + 5 {
                            (GreaterOrEqual, -raw, raw >= 0)
                        } else {
                            (Equality, raw, raw == 0)
                        };
                        let row = &replay.rows[index];
                        assert_eq!(lowering.rows[index].constraint, handle);
                        assert_eq!(
                            form.residual.eval_real(context.bindings()).unwrap(),
                            hyperreal::Real::from(raw)
                        );
                        assert_eq!(row.kind, kind);
                        assert_eq!(row.signed_residual, Some(signed.into()));
                        assert_eq!(row.status.is_certified_satisfied(), valid);
                        assert_eq!(row.status.is_certified_violation(), !valid);
                        index += 1;
                    }
                }
                assert_eq!(index, replay.rows.len());
                assert_eq!(replay.all_satisfied(), scale == 1 && bend == 0);
            }
        }
    }
}
