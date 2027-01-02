//! Compare planar and projected cubic incidence against the power curve (3t, t³).
use hypersolve::{
    SketchParameterDomain, SketchSolveProblem, certify_candidate, context_from_problem,
    preflight_sketch_parameter_domains,
};

#[path = "support/sketch_contact.rs"]
mod sketch_contact;

/// In a translated frame rotated half a turn about X, world Y runs opposite
/// local V. Each spatial control has a different normal displacement.
/// At t = 1/2 the query remains at the local origin, exposing the signs
/// of both incidence rows. At t = 2 only an explicit range rejects the extension.
#[test]
fn polynomial_extension_and_segment_replay_are_distinct() {
    for (projected, spatial_controls) in [(false, false), (true, false), (true, true)] {
        let mut s = SketchSolveProblem::new();
        let [a, b, c, d] = [0_i32, 1, 2, 3].map(|i| {
            let y = i32::from(i == 3);
            let name = format!("control{i}");
            if spatial_controls {
                s.add_point3d(name, (10 + i).into(), (20 - y).into(), (30 + i).into())
            } else {
                s.add_point2d(name, i.into(), y.into())
            }
        });
        let t = s.add_parameter("t", 0.into());
        assert!(s.add_parameter_domain(
            t,
            SketchParameterDomain::Bounded {
                lower: Some(0.into()),
                upper: Some(1.into())
            }
        ));
        let h = if projected {
            let o = s.add_point3d("origin", 10.into(), 20.into(), 30.into());
            let q = s.add_normal3d("frame", 0.into(), 1.into(), 0.into(), 0.into());
            let plane = s.add_workplane("plane", o, q);
            let p = s.add_point3d("p", 10.into(), 20.into(), 100.into());
            if spatial_controls {
                let curve = s.add_cubic3("space", a, b, c, d);
                s.add_projected_point_on_cubic_curve3("incidence", plane, p, curve, t)
            } else {
                let curve = s.add_cubic2("plane curve", a, b, c, d);
                s.add_projected_point_on_cubic3("incidence", plane, p, curve, t)
            }
        } else {
            let p = s.add_point2d("p", 0.into(), 0.into());
            let curve = s.add_cubic2("plane curve", a, b, c, d);
            s.add_point_on_cubic2("incidence", p, curve, t)
        };
        assert!(preflight_sketch_parameter_domains(&s).all_certified_valid());
        let x = if projected { 16 } else { 6 };
        let y = if projected { 12 } else { 8 };
        let outside = [("t", 2), ("p.x", x), ("p.y", y)];
        sketch_contact::check_replay(&s, h, &outside, &[]);
        sketch_contact::check_replay(
            &s,
            h,
            &[("t", 2), ("p.x", x), ("p.y", y + 1)],
            &[1 + usize::from(projected)],
        );
        let range = s.add_parameter_range("segment", t, Some(0.into()), Some(1.into()));
        let lowering = s.lower_to_problem();
        let mut bindings = context_from_problem(&lowering.problem);
        let analysis = lowering.problem.analyze();
        let parameter = lowering
            .problem
            .variables
            .iter()
            .find(|v| v.name == "t")
            .unwrap();
        bindings.bind(
            parameter.symbol,
            hyperreal::Rational::fraction(1, 2).unwrap().into(),
        );
        let middle = certify_candidate(&analysis, &bindings);
        assert_eq!(middle.certified_violation_rows, 2);
        assert_eq!(middle.certified_satisfied_rows + 2, middle.rows.len());
        let forms = s.residual_forms_for_constraint(h).forms;
        for (axis, (n, d)) in [(-3, 2), (-1, 8)].into_iter().enumerate() {
            let i = usize::from(projected) + axis;
            let expected = hyperreal::Real::from(hyperreal::Rational::fraction(n, d).unwrap());
            assert_eq!(lowering.rows[i].constraint, h);
            assert_eq!(
                forms[i].residual.eval_real(bindings.bindings()).unwrap(),
                expected
            );
            assert_eq!(middle.rows[i].signed_residual.as_ref(), Some(&expected));
        }
        for (name, value) in outside {
            let variable = lowering
                .problem
                .variables
                .iter()
                .find(|v| v.name == name)
                .unwrap();
            bindings.bind(variable.symbol, value.into());
        }
        let replay = certify_candidate(&analysis, &bindings);
        assert_eq!(replay.certified_violation_rows, 1);
        assert_eq!(replay.rows.len(), replay.certified_satisfied_rows + 1);
        let upper = lowering.rows.last().unwrap();
        assert_eq!(upper.constraint, range);
        assert!(
            replay.rows[upper.residual_index.unwrap()]
                .status
                .is_certified_violation()
        );
    }
}
