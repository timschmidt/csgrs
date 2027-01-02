//! Exact contact domains for circular arcs paired with cubic jets or another selected arc.

#[path = "support/sketch_contact.rs"]
mod sketch_contact;

use hypersolve::{
    SketchArcEndpoint::{self, End, Start},
    SketchArcTangencyBranch, SketchConstraintHandle, SketchSolveProblem,
    SketchTangentOrientation::{self, Clockwise, CounterClockwise},
};
use sketch_contact::check_replay;

/// Controls with velocity (0,6) and radial acceleration −6 at parameter zero.
/// At radius six the speed and acceleration terms in the contact equation cancel.
const REGULAR: [(i32, i32); 4] = [(6, 0), (6, 2), (5, 4), (3, 6)];

/// Compare a planar cubic or its XY projection with the selected arc endpoint
/// at (6,0). Successive integer heights give the spatial velocity a nonzero
/// normal component.
fn cubic_contact(
    projected: bool,
    second_order: bool,
    endpoint: SketchArcEndpoint,
    controls: [(i32, i32); 4],
    parameter: hyperreal::Real,
    orientation: SketchTangentOrientation,
) -> (SketchSolveProblem, SketchConstraintHandle) {
    let mut s = SketchSolveProblem::new();
    let center = s.add_point2d("center", 0.into(), 0.into());
    let contact = s.add_point2d("contact point", 6.into(), 0.into());
    let other = s.add_point2d("other point", 0.into(), 6.into());
    let radius = s.add_distance("radius", 6.into());
    let (start, end) = match endpoint {
        Start => (contact, other),
        End => (other, contact),
    };
    let arc = s.add_arc_of_circle2("arc", center, start, end, radius);
    let t = s.add_parameter("t", parameter);
    let coords = [0_i32, 1, 2, 3].map(|z| {
        let (x, y) = controls[z as usize];
        (format!("p{z}"), x, y, z)
    });
    let handle = if projected {
        let [a, b, c, d] =
            coords.map(|(n, x, y, z)| s.add_point3d(n, x.into(), y.into(), z.into()));
        let cubic = s.add_cubic3("cubic", a, b, c, d);
        let origin = s.add_point3d("origin", 0.into(), 0.into(), 0.into());
        let normal = s.add_normal3d("q", 1.into(), 0.into(), 0.into(), 0.into());
        let plane = s.add_workplane("XY", origin, normal);
        if second_order {
            s.add_projected_arc_cubic_curve_second_order_contact3(
                "contact",
                plane,
                arc,
                endpoint,
                cubic,
                t,
                orientation,
            )
        } else {
            s.add_projected_arc_cubic_curve_tangent3(
                "contact",
                plane,
                arc,
                endpoint,
                cubic,
                t,
                orientation,
            )
        }
    } else {
        let [a, b, c, d] = coords.map(|(n, x, y, _)| s.add_point2d(n, x.into(), y.into()));
        let cubic = s.add_cubic2("cubic", a, b, c, d);
        if second_order {
            s.add_arc_cubic_second_order_contact2("contact", arc, endpoint, cubic, t, orientation)
        } else {
            s.add_arc_cubic_tangent2("contact", arc, endpoint, cubic, t, orientation)
        }
    };
    (s, handle)
}

/// A stationary planar jet can satisfy even the second derivative equation. An unchanged
/// spatial Z derivative cannot supply an orientation to the workplane projection.
#[test]
fn cubic_contact_requires_regular_velocity_in_the_measured_coordinates() {
    for projected in [false, true] {
        for second in [false, true] {
            let (s, h) = cubic_contact(
                projected,
                second,
                Start,
                REGULAR,
                0.into(),
                CounterClockwise,
            );
            let orientation = 4 + usize::from(projected);
            check_replay(&s, h, &[("p1.y", 0), ("p2.x", 6)], &[orientation]);
            check_replay(&s, h, &[("p1.y", -2)], &[orientation]);
            if second {
                check_replay(&s, h, &[("p2.x", 6)], &[orientation + 1]);
            }
        }
    }
}

/// At t = 1/2, y(t) = 3t(2t−1)² returns to zero with zero velocity.
/// The normal velocity of the spatial curve survives this stationary projection.
#[test]
fn construction_rejects_interior_stationary_contact() {
    let controls = [(6, 0), (6, 1), (6, -2), (6, 3)];
    for projected in [false, true] {
        for second in [false, true] {
            let half = hyperreal::Rational::from(1) / hyperreal::Rational::from(2);
            let (s, _) = cubic_contact(
                projected,
                second,
                Start,
                controls,
                half.into(),
                CounterClockwise,
            );
            let certificate = hypersolve::certify_sketch_construction(&s);
            assert_eq!(
                certificate.status(),
                hypersolve::SketchConstructionCertificateStatus::ReplayRejected
            );
            let statuses = certificate.residual_replay();
            assert_eq!(statuses.certified_violation_rows, 1);
            assert_eq!(statuses.certified_satisfied_rows + 1, statuses.rows.len());
            assert!(matches!(
                statuses.rows[4 + usize::from(projected)].status,
                hypersolve::CertifiedCandidateStatus::CertifiedViolation { .. }
            ));
        }
    }
}

/// Reflect the regular controls across the radial axis. Radial acceleration is unchanged
/// and the reversed derivative now satisfies clockwise contact at either order.
#[test]
fn reflected_cubic_certifies_clockwise_contact() {
    let controls = REGULAR.map(|(x, y)| (x, -y));
    for projected in [false, true] {
        for second in [false, true] {
            let (s, h) = cubic_contact(projected, second, Start, controls, 0.into(), Clockwise);
            check_replay(&s, h, &[], &[]);
            check_replay(&s, h, &[("p1.y", 2)], &[4 + usize::from(projected)]);
        }
    }
}

/// Reversing the control net puts contact at t = 1 with velocity (0, −6)
/// and acceleration (−6, 0). Changing P₂.y to −2 reverses the measured
/// velocity without changing the radial acceleration or the contact point.
#[test]
fn cubic_contact_uses_increasing_parameter_at_the_final_control() {
    let mut reversed = REGULAR;
    reversed.reverse();
    for projected in [false, true] {
        for second in [false, true] {
            for endpoint in [Start, End] {
                let (s, h) =
                    cubic_contact(projected, second, endpoint, reversed, 1.into(), Clockwise);
                check_replay(&s, h, &[("p2.y", -2)], &[4 + usize::from(projected)]);
            }
        }
    }
}

/// The tangent line B(t) = (6,3t−6) reaches the selected endpoint at t = 2.
/// Adding the finite span rejects the candidate on the upper range row alone.
#[test]
fn planar_arc_cubic_tangency_accepts_polynomial_extension_until_span_is_requested() {
    let controls = [(6, -6), (6, -5), (6, -4), (6, -3)];
    let (mut sketch, contact) =
        cubic_contact(false, false, Start, controls, 2.into(), CounterClockwise);
    check_replay(&sketch, contact, &[], &[]);
    check_replay(&sketch, contact, &[("t", 1)], &[2]);

    let t = sketch
        .parameters()
        .iter()
        .find(|p| p.name == "t")
        .unwrap()
        .handle;
    let range = sketch.add_parameter_range("cubic span", t, Some(0.into()), Some(1.into()));
    let lowering = sketch.lower_to_problem();
    let replay = hypersolve::certify_candidate(
        &lowering.problem.analyze(),
        &hypersolve::context_from_problem(&lowering.problem),
    );
    assert_eq!(replay.certified_satisfied_rows, 7);
    assert_eq!(replay.certified_violation_rows, 1);
    let upper = &lowering.rows[7];
    assert_eq!(upper.constraint, range);
    assert!(
        replay.rows[upper.residual_index.unwrap()]
            .status
            .is_certified_violation()
    );
}

/// Squared circle incidence alone admits the negative of the chosen radius.
#[test]
fn cubic_contact_checks_the_unsquared_radius() {
    for projected in [false, true] {
        for second in [false, true] {
            let (s, h) = cubic_contact(
                projected,
                second,
                Start,
                REGULAR,
                0.into(),
                CounterClockwise,
            );
            let radius = 5 + usize::from(projected) + usize::from(second);
            check_replay(&s, h, &[("radius.value", -6)], &[radius]);
        }
    }
}

/// Compare internal and external contacts at (6,0). Each source radius must be positive,
/// and shrinking either radius vector to zero makes the selected branch meaningless.
#[test]
fn arc_arc_contact_checks_both_radius_parameters_and_the_selected_branch() {
    for (cx, branch) in [
        (4, SketchArcTangencyBranch::SameRadiusDirection),
        (8, SketchArcTangencyBranch::OppositeRadiusDirection),
    ] {
        let mut s = SketchSolveProblem::new();
        let a = s.add_point2d("a", 0.into(), 0.into());
        let b = s.add_point2d("b", cx.into(), 0.into());
        let point = s.add_point2d("point", 6.into(), 0.into());
        let end_a = s.add_point2d("end a", 0.into(), 6.into());
        let end_b = s.add_point2d("end b", cx.into(), 2.into());
        let ra = s.add_distance("ra", 6.into());
        let rb = s.add_distance("rb", 2.into());
        let first = s.add_arc_of_circle2("first", a, point, end_a, ra);
        let second = s.add_arc_of_circle2("second", b, point, end_b, rb);
        let h = s.add_arc_arc_tangent2("contact", first, Start, second, Start, branch);
        check_replay(&s, h, &[("ra.value", -6)], &[6]);
        check_replay(&s, h, &[("rb.value", -2)], &[7]);
        check_replay(&s, h, &[("a.x", 6), ("ra.value", 0)], &[5, 6]);
        check_replay(&s, h, &[("b.x", 6), ("rb.value", 0)], &[5, 7]);
        check_replay(&s, h, &[("b.x", 12 - cx)], &[5]);
        if branch == SketchArcTangencyBranch::SameRadiusDirection {
            // Coincident supports have the same regular radial direction at the shared endpoint.
            check_replay(
                &s,
                h,
                &[("b.x", 0), ("rb.value", 6), ("end b.x", 0), ("end b.y", 6)],
                &[],
            );
        }
    }
}

/// Select two distinct point handles at (3,4). Moving the second point to its
/// antipode preserves both radii and collinearity but breaks coincidence and the branch.
#[test]
fn arc_arc_contact_uses_only_the_two_selected_endpoints() {
    for (first_endpoint, second_endpoint) in
        [(Start, Start), (Start, End), (End, Start), (End, End)]
    {
        let mut sketch = SketchSolveProblem::new();
        let a = sketch.add_point2d("center a", 0.into(), 0.into());
        let b = sketch.add_point2d("center b", 6.into(), 8.into());
        let p = sketch.add_point2d("p", 3.into(), 4.into());
        let q = sketch.add_point2d("q", 3.into(), 4.into());
        let remote_a = sketch.add_point2d("remote a", (-4).into(), 3.into());
        let remote_b = sketch.add_point2d("remote b", 10.into(), 5.into());
        let radius = sketch.add_distance("r", 5.into());
        let (p0, p1) = if first_endpoint == Start {
            (p, remote_a)
        } else {
            (remote_a, p)
        };
        let (q0, q1) = if second_endpoint == Start {
            (q, remote_b)
        } else {
            (remote_b, q)
        };
        let first = sketch.add_arc_of_circle2("first", a, p0, p1, radius);
        let second = sketch.add_arc_of_circle2("second", b, q0, q1, radius);
        let h = sketch.add_arc_arc_tangent2(
            "contact",
            first,
            first_endpoint,
            second,
            second_endpoint,
            SketchArcTangencyBranch::OppositeRadiusDirection,
        );
        check_replay(&sketch, h, &[("remote a.x", 4), ("remote b.y", 11)], &[]);
        check_replay(&sketch, h, &[("q.x", 9), ("q.y", 12)], &[2, 3, 5]);
    }
}

/// For B(t) = (6−3(t−2)², 6(t−2)), the supporting circle has regular second-order
/// contact at t = 2. At t = 1, the cubic and selected arc endpoint have different radii.
#[test]
fn second_order_rows_use_the_cubic_acceleration_at_the_candidate_parameter() {
    let controls = [(-6, -12), (-2, -10), (1, -8), (3, -6)];
    for projected in [false, true] {
        let (sketch, handle) =
            cubic_contact(projected, true, Start, controls, 2.into(), CounterClockwise);
        let lowered = sketch.lower_to_problem();
        let t = lowered
            .problem
            .variables
            .iter()
            .find(|v| v.name == "t")
            .unwrap()
            .symbol;
        let mut candidate = hypersolve::context_from_problem(&lowered.problem);
        let forms = sketch.residual_forms_for_constraint(handle).forms;
        for (parameter, expected) in [
            (2, [0, 0, 0, 0, 36, 0, 6]),
            (1, [0, -3, -6, 36, 36, 54, 6]),
            (2, [0, 0, 0, 0, 36, 0, 6]),
        ] {
            candidate.bind(t, parameter.into());
            let actual: Vec<_> = forms[usize::from(projected)..]
                .iter()
                .map(|form| form.residual.eval_real(candidate.bindings()).unwrap())
                .collect();
            assert_eq!(actual, expected.map(hyperreal::Real::from));
        }
        check_replay(
            &sketch,
            handle,
            &[("t", 1)],
            &[1, 2, 3, 5].map(|i| i + usize::from(projected)),
        );
    }
}

/// Scaling the regular fixture's parameter by ±2 gives squared speed 144 and
/// radial dot product −144 at t = 0. Moving P₂ in x changes only the acceleration
/// term. Moving P₃ leaves the position and both derivatives at t = 0 unchanged.
#[test]
fn second_order_contact_uses_the_speed_of_the_reparameterized_cubic() {
    for projected in [false, true] {
        for (sign, orientation) in [(1, CounterClockwise), (-1, Clockwise)] {
            let controls = [(6, 0), (6, 4 * sign), (2, 8 * sign), (-6, 12 * sign)];
            let (sketch, handle) =
                cubic_contact(projected, true, Start, controls, 0.into(), orientation);
            check_replay(&sketch, handle, &[("p3.x", 19)], &[]);
            check_replay(
                &sketch,
                handle,
                &[("p2.x", 6)],
                &[5 + usize::from(projected)],
            );
            let lowered = sketch.lower_to_problem();
            let mut context = hypersolve::context_from_problem(&lowered.problem);
            let p2x = lowered
                .problem
                .variables
                .iter()
                .find(|v| v.name == "p2.x")
                .unwrap()
                .symbol;
            context.bind(p2x, 6.into());
            let forms = sketch.residual_forms_for_constraint(handle).forms;
            let row = &forms[5 + usize::from(projected)].residual;
            assert_eq!(
                row.eval_real(context.bindings()).unwrap(),
                hyperreal::Real::from(144)
            );
        }
    }
}
