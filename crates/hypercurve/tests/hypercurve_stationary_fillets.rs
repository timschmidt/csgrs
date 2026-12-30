//! Stationary contacts retain the tangent of the side that survives a fillet.
//! Circles and comparison regions below are independently constructed.

/// Policy scopes and certified-result assertions shared with other integration tests.
mod support;
/// One-sided tangent and normal selection for regular, stationary and cusped Bézier charts.
mod contacts {
    use hypercurve::{
        Classification, CubicBezier2, Curve2, CurveCertainty, CurveCornerMode2, CurveFillet2,
        CurveFilletContact2, CurvePath2, ExactCurveError, LineSeg2, Point2, PredicatePolicy,
        QuadraticBezier2, RationalBezier2, Real,
    };
    /// Forms an exact rational fixture coordinate. Every denominator used here is nonzero.
    fn q(n: i64, d: i64) -> Real {
        (Real::from(n) / Real::from(d)).unwrap()
    }
    /// Pairs exact coordinates for the Bézier controls and independently specified circle
    /// contacts.
    fn point(x: Real, y: Real) -> Point2 {
        Point2::new(x, y)
    }
    /// Builds the regular parabola (t,t²), its stationary chart (t²,t⁴), or the cusp (t²,t³) on
    /// `[0, 1]`.
    fn source(kind: u8) -> Curve2 {
        match kind {
            0 => QuadraticBezier2::new(
                Point2::from_values(0, 0),
                point(q(1, 2), Real::zero()),
                Point2::from_values(1, 1),
            )
            .try_into()
            .unwrap(),
            1 => RationalBezier2::try_new(
                vec![
                    Point2::from_values(0, 0),
                    Point2::from_values(0, 0),
                    point(q(1, 6), Real::zero()),
                    point(q(1, 2), Real::zero()),
                    Point2::from_values(1, 1),
                ],
                vec![Real::one(); 5],
            )
            .unwrap()
            .try_into()
            .unwrap(),
            2 => CubicBezier2::new(
                Point2::from_values(0, 0),
                Point2::from_values(0, 0),
                point(q(1, 3), Real::zero()),
                Point2::from_values(1, 1),
            )
            .try_into()
            .unwrap(),
            _ => unreachable!(),
        }
    }
    /// Requires one certified tangent circle at the chosen center and checks both oriented
    /// contacts against rational coordinates.
    fn check_mode(
        kind: u8,
        policy: PredicatePolicy,
        reversed: bool,
        mode: CurveCornerMode2,
        quadratic_line: bool,
    ) {
        // Kind 0 is (t,t^2), kind 1 is the same image (t^2,t^4), and
        // kind 2 is the one-sided cusp (t^2,t^3). Both stationary charts have
        // the exact right-hand tangent +x at their authored start.
        let (radius, cx, cy, x, y) = if kind == 2 {
            (q(5, 8), q(5, 8), q(-3, 8), q(1, 4), q(1, 8))
        } else {
            (q(15, 16), q(15, 16), q(-39, 64), q(3, 8), q(9, 64))
        };
        let contact0 = point(Real::zero(), cy.clone());
        let contact1 = point(x, y);
        // Independently fixed rational circle: horizontal radial at the line
        // contact, and a (3,4,5) normal at the curved contact.
        let mut request = CurveFillet2::new(radius);
        request.center = Some(point(cx, cy).into());
        let line: Curve2 = if quadratic_line {
            QuadraticBezier2::new(
                Point2::from_values(0, -2),
                Point2::from_values(0, -1),
                Point2::from_values(0, 0),
            )
            .try_into()
            .unwrap()
        } else {
            LineSeg2::try_new(Point2::from_values(0, -2), Point2::from_values(0, 0))
                .unwrap()
                .try_into()
                .unwrap()
        };
        let path = CurvePath2::try_new(vec![line, source(kind)]).unwrap();
        let path = if reversed {
            crate::support::under(&policy, || path.reversed())
                .unwrap()
                .into_value()
        } else {
            path
        };
        let (contact0, contact1) = if reversed {
            (contact1, contact0)
        } else {
            (contact0, contact1)
        };
        let outcome = match crate::support::under(&policy, || path.fillet_vertex(1, &request, mode))
        {
            Ok(outcome) => outcome,
            Err(ExactCurveError::Blocked(blocker)) => {
                eprintln!("blocked {:?}", blocker.reason());
                panic!("a rational tangent circle is independently known")
            }
            Err(_) => panic!("unexpected corner-input error"),
        };
        assert!(outcome.certainty == CurveCertainty::Certified);
        let solutions = outcome.into_value();
        eprintln!(
            "candidate_count={} no_solution={:?}",
            solutions.candidate_count(),
            solutions.no_solution_reason()
        );
        assert_eq!(solutions.candidate_count(), 1);
        let solution = solutions.into_solutions().pop().unwrap();
        assert_eq!(solution.curves().len(), 3);
        let arc = &solution.curves()[1];
        let first = crate::support::under_outcome_classification(&policy, || {
            arc.start().coincides_with(&contact0.into())
        });
        let second = crate::support::under_outcome_classification(&policy, || {
            arc.end().coincides_with(&contact1.into())
        });
        assert!(
            first.certainty == CurveCertainty::Certified
                && first.value == Classification::Decided(true)
        );
        assert!(
            second.certainty == CurveCertainty::Certified
                && second.value == Classification::Decided(true)
        );
    }
    /// Runs the forward segment-to-curve fixture under both corner modes.
    fn check(kind: u8, policy: PredicatePolicy) {
        check_reversed(kind, policy, false)
    }
    /// Checks the prescribed rational circle on the stationary chart (t²,t⁴) on the reversed
    /// path under strict predicates.
    #[test]
    fn stationary_reparameterization_reversed_strict() {
        check_reversed(1, PredicatePolicy::STRICT, true)
    }
    /// Checks the prescribed rational circle on the stationary chart (t²,t⁴) on the reversed
    /// path under the 512-bit approximation policy.
    #[test]
    fn stationary_reparameterization_reversed_approximate() {
        check_reversed(1, PredicatePolicy::APPROXIMATE_512, true)
    }
    /// Checks the prescribed rational circle adjoining the one-sided cusp (t²,t³) on the
    /// reversed path under strict predicates.
    #[test]
    fn one_sided_cusp_reversed_strict() {
        check_reversed(2, PredicatePolicy::STRICT, true)
    }
    /// Checks the prescribed rational circle adjoining the one-sided cusp (t²,t³) on the
    /// reversed path under the 512-bit approximation policy.
    #[test]
    fn one_sided_cusp_reversed_approximate() {
        check_reversed(2, PredicatePolicy::APPROXIMATE_512, true)
    }
    /// Checks the segment and regular parabola contacts of the prescribed rational circle under
    /// strict predicates.
    #[test]
    fn regular_parabola_strict() {
        check(0, PredicatePolicy::STRICT)
    }
    /// Checks the prescribed rational circle on the stationary chart (t²,t⁴) under strict
    /// predicates.
    #[test]
    fn stationary_reparameterization_strict() {
        check(1, PredicatePolicy::STRICT)
    }
    /// Checks the prescribed rational circle adjoining the one-sided cusp (t²,t³) under strict
    /// predicates.
    #[test]
    fn one_sided_cusp_strict() {
        check(2, PredicatePolicy::STRICT)
    }
    /// Checks the segment and regular parabola contacts of the prescribed rational circle under
    /// the 512-bit approximation policy.
    #[test]
    fn regular_parabola_approximate() {
        check(0, PredicatePolicy::APPROXIMATE_512)
    }
    /// Checks the prescribed rational circle on the stationary chart (t²,t⁴) under the 512-bit
    /// approximation policy.
    #[test]
    fn stationary_reparameterization_approximate() {
        check(1, PredicatePolicy::APPROXIMATE_512)
    }
    /// Checks the prescribed rational circle adjoining the one-sided cusp (t²,t³) under the
    /// 512-bit approximation policy.
    #[test]
    fn one_sided_cusp_approximate() {
        check(2, PredicatePolicy::APPROXIMATE_512)
    }

    /// Checks both rational circle contacts with a straight quadratic, for the stationary
    /// parabola and the cusp in both traversals under strict predicates.
    #[test]
    fn quadratic_line_preserves_stationary_contacts_strict() {
        for kind in [1, 2] {
            for reversed in [false, true] {
                for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                    check_mode(kind, PredicatePolicy::STRICT, reversed, mode, true);
                }
            }
        }
    }

    /// Checks both rational circle contacts with a straight quadratic, for the stationary
    /// parabola and the cusp in both traversals under the 512-bit approximation policy.
    #[test]
    fn quadratic_line_preserves_stationary_contacts_approximate() {
        for kind in [1, 2] {
            for reversed in [false, true] {
                for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                    check_mode(kind, PredicatePolicy::APPROXIMATE_512, reversed, mode, true);
                }
            }
        }
    }

    /// Selects the retained side of an interior cusp with a center, contact, or both. Checks
    /// both ends of the unique unit fillet in path order.
    fn interior_stationary_contact_mode(
        policy: PredicatePolicy,
        reversed: bool,
        mode: CurveCornerMode2,
        quadratic_line: bool,
        constraint: u8,
    ) {
        // C(t)=(t^2,t^3), -1<=t<=1, with public t=2*u-1. The
        // previous retained branch has tangent -x at u=1/2, although C'=0.
        let source = CubicBezier2::new(
            Point2::from_values(1, -1),
            point(q(-1, 3), Real::one()),
            point(q(-1, 3), -Real::one()),
            Point2::from_values(1, 1),
        );
        let next: Curve2 = if quadratic_line {
            QuadraticBezier2::new(
                Point2::from_values(1, 1),
                point(-Real::one(), q(-1, 2)),
                Point2::from_values(-3, -2),
            )
            .try_into()
            .unwrap()
        } else {
            LineSeg2::try_new(Point2::from_values(1, 1), Point2::from_values(-3, -2))
                .unwrap()
                .try_into()
                .unwrap()
        };
        let path = CurvePath2::try_new(vec![source.try_into().unwrap(), next]).unwrap();
        let mut request = CurveFillet2::new(Real::one());
        if constraint < 3 {
            request.center = Some(Point2::from_values(0, -1).into());
        }
        request.contacts[usize::from(reversed)] = match constraint {
            0 | 3 => Some(CurveFilletContact2::Parameter(q(1, 2).into())),
            1 => Some(CurveFilletContact2::Point(Point2::from_values(0, 0).into())),
            2 => None,
            _ => unreachable!(),
        };
        let path = if reversed {
            crate::support::under(&policy, || path.reversed())
                .unwrap()
                .into_value()
        } else {
            path
        };
        let outcome = match crate::support::under(&policy, || path.fillet_vertex(1, &request, mode))
        {
            Ok(outcome) => outcome,
            Err(ExactCurveError::Blocked(blocker)) => {
                eprintln!("blocked {:?}", blocker.reason());
                panic!("one-sided contact has a rational normal and tangent circle")
            }
            Err(_) => panic!("unexpected interior-contact input error"),
        };
        assert!(outcome.certainty == CurveCertainty::Certified);
        let solutions = outcome.into_value();
        eprintln!(
            "candidate_count={} no_solution={:?}",
            solutions.candidate_count(),
            solutions.no_solution_reason()
        );
        assert_eq!(solutions.candidate_count(), 1);
        let solution = solutions.into_solutions().pop().unwrap();
        assert_eq!(solution.curves().len(), 3);
        let arc = &solution.curves()[1];
        let contacts = [Point2::from_values(0, 0), point(q(-3, 5), q(-1, 5))];
        let first = crate::support::under_outcome_classification(&policy, || {
            arc.start()
                .coincides_with(&contacts[usize::from(reversed)].clone().into())
        });
        let second = crate::support::under_outcome_classification(&policy, || {
            arc.end()
                .coincides_with(&contacts[usize::from(!reversed)].clone().into())
        });
        assert!(
            first.certainty == CurveCertainty::Certified
                && first.value == Classification::Decided(true)
        );
        assert!(
            second.certainty == CurveCertainty::Certified
                && second.value == Classification::Decided(true)
        );
    }
    /// Exercises the forward unit-circle contact at the selected interior cusp parameter.
    fn interior_stationary_contact(policy: PredicatePolicy) {
        interior_stationary_contact_reversed(policy, false)
    }
    /// Checks the two oriented arc endpoints for a cusp contact at the middle parameter on the
    /// reversed path under strict predicates.
    #[test]
    fn interior_stationary_contact_reversed_strict() {
        interior_stationary_contact_reversed(PredicatePolicy::STRICT, true)
    }
    /// Checks the two oriented arc endpoints for a cusp contact at the middle parameter on the
    /// reversed path under the 512-bit approximation policy.
    #[test]
    fn interior_stationary_contact_reversed_approximate() {
        interior_stationary_contact_reversed(PredicatePolicy::APPROXIMATE_512, true)
    }
    /// Checks the two oriented arc endpoints for a cusp contact at the middle parameter under
    /// strict predicates.
    #[test]
    fn interior_stationary_contact_strict() {
        interior_stationary_contact(PredicatePolicy::STRICT)
    }
    /// Checks the two oriented arc endpoints for a cusp contact at the middle parameter under
    /// the 512-bit approximation policy.
    #[test]
    fn interior_stationary_contact_approximate() {
        interior_stationary_contact(PredicatePolicy::APPROXIMATE_512)
    }

    /// Requires zero candidates for the center on the opposite normal at the cusp, with an
    /// interior contact on the incident line.
    fn opposite_stationary_sheet_mode(
        policy: PredicatePolicy,
        reversed: bool,
        mode: CurveCornerMode2,
        quadratic_line: bool,
    ) {
        // C(t)=(t²,t³), -1<=t<=2. At u=1/3 the retained previous
        // branch approaches the origin in direction -x. The circle centered at
        // (0,1) has the opposite source normal there. Its other contact is the
        // strictly interior point (-4/5,8/5) on the line, so endpoint rejection
        // cannot substitute for the missing normal-sheet decision.
        let curve = CubicBezier2::new(
            Point2::from_values(1, -1),
            Point2::from_values(-1, 2),
            Point2::from_values(0, -4),
            Point2::from_values(4, 8),
        );
        let line: Curve2 = if quadratic_line {
            QuadraticBezier2::new(
                Point2::from_values(4, 8),
                Point2::from_values(1, 4),
                Point2::from_values(-2, 0),
            )
            .try_into()
            .unwrap()
        } else {
            LineSeg2::try_new(Point2::from_values(4, 8), Point2::from_values(-2, 0))
                .unwrap()
                .try_into()
                .unwrap()
        };
        let path = CurvePath2::try_new(vec![curve.try_into().unwrap(), line]).unwrap();
        let path = if reversed {
            crate::support::under(&policy, || path.reversed())
                .unwrap()
                .into_value()
        } else {
            path
        };
        let mut request = CurveFillet2::new(Real::one());
        request.center = Some(Point2::from_values(0, 1).into());
        request.contacts[usize::from(reversed)] = Some(CurveFilletContact2::Parameter(
            if reversed { q(2, 3) } else { q(1, 3) }.into(),
        ));
        let outcome = crate::support::under(&policy, || path.fillet_vertex(1, &request, mode))
            .unwrap_or_else(|_| panic!("opposite one-sided normal must be decidable"));
        assert!(outcome.certainty == CurveCertainty::Certified);
        assert_eq!(outcome.into_value().candidate_count(), 0);
    }
    /// Checks certified rejection of the circle centered on the opposite cusp normal under
    /// strict predicates.
    #[test]
    fn opposite_stationary_sheet_strict() {
        opposite_stationary_sheet(PredicatePolicy::STRICT, false)
    }
    /// Checks certified rejection of the circle centered on the opposite cusp normal under the
    /// 512-bit approximation policy.
    #[test]
    fn opposite_stationary_sheet_approximate() {
        opposite_stationary_sheet(PredicatePolicy::APPROXIMATE_512, false)
    }
    /// Checks certified rejection of the circle centered on the opposite cusp normal on the
    /// reversed path under strict predicates.
    #[test]
    fn opposite_stationary_sheet_reversed_strict() {
        opposite_stationary_sheet(PredicatePolicy::STRICT, true)
    }
    /// Checks certified rejection of the circle centered on the opposite cusp normal on the
    /// reversed path under the 512-bit approximation policy.
    #[test]
    fn opposite_stationary_sheet_reversed_approximate() {
        opposite_stationary_sheet(PredicatePolicy::APPROXIMATE_512, true)
    }

    /// Exercises both corner modes with the selected traversal and a segment incident to the
    /// Bézier source.
    fn check_reversed(kind: u8, policy: PredicatePolicy, reversed: bool) {
        for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
            check_mode(kind, policy, reversed, mode, false)
        }
    }
    /// Checks all four center/contact constraints with a straight quadratic in both traversals
    /// and corner modes.
    fn quadratic_line_interior_contacts(policy: PredicatePolicy) {
        for reversed in [false, true] {
            for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                for constraint in 0..4 {
                    interior_stationary_contact_mode(policy, reversed, mode, true, constraint);
                }
            }
        }
    }
    /// Exercises rejection of the opposite normal with the incident line encoded as a quadratic
    /// in both traversals and modes.
    fn quadratic_line_opposite_sheet(policy: PredicatePolicy) {
        for reversed in [false, true] {
            for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                opposite_stationary_sheet_mode(policy, reversed, mode, true);
            }
        }
    }
    /// Checks the unique cusp fillet with a straight quadratic for each center/contact
    /// constraint under strict predicates.
    #[test]
    fn quadratic_line_interior_contacts_strict() {
        quadratic_line_interior_contacts(PredicatePolicy::STRICT);
    }
    /// Checks the unique cusp fillet with a straight quadratic for each center/contact
    /// constraint under the 512-bit approximation policy.
    #[test]
    fn quadratic_line_interior_contacts_approximate() {
        quadratic_line_interior_contacts(PredicatePolicy::APPROXIMATE_512);
    }
    /// Checks rejection of the inadmissible cusp normal against a straight quadratic under
    /// strict predicates.
    #[test]
    fn quadratic_line_opposite_sheet_strict() {
        quadratic_line_opposite_sheet(PredicatePolicy::STRICT);
    }
    /// Checks rejection of the inadmissible cusp normal against a straight quadratic under the
    /// 512-bit approximation policy.
    #[test]
    fn quadratic_line_opposite_sheet_approximate() {
        quadratic_line_opposite_sheet(PredicatePolicy::APPROXIMATE_512);
    }

    /// Checks the cusp parameter with a primitive segment and fixed center under both corner
    /// modes.
    fn interior_stationary_contact_reversed(policy: PredicatePolicy, reversed: bool) {
        for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
            interior_stationary_contact_mode(policy, reversed, mode, false, 0)
        }
    }
    /// Checks the inadmissible normal for one traversal with a primitive line under both corner
    /// modes.
    fn opposite_stationary_sheet(policy: PredicatePolicy, reversed: bool) {
        for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
            opposite_stationary_sheet_mode(policy, reversed, mode, false)
        }
    }
}
/// Filled-set witnesses for reconstructing and offsetting a path after a stationary fillet.
mod composition {
    use hypercurve::{
        BooleanOp, CircularArc2, CubicBezier2, Curve2, CurveCertainty, CurveCornerMode2,
        CurveFillet2, CurveFilletContact2, CurvePath2, CurveRegion2, CurveRegionLoopRole, FillRule,
        LineSeg2, OffsetCornerStyle2, Point2, PredicatePolicy, Real,
    };
    /// Forms an exact rational fixture coordinate. Every denominator used here is nonzero.
    fn q(n: i64, d: i64) -> Real {
        (Real::from(n) / Real::from(d)).unwrap()
    }
    /// Lifts integer boundary vertices into the exact plane.
    fn p(x: i64, y: i64) -> Point2 {
        Point2::from_values(x, y)
    }
    /// Constructs an oriented edge between distinct fixture vertices.
    fn line(a: Point2, b: Point2) -> Curve2 {
        LineSeg2::try_new(a, b).unwrap().try_into().unwrap()
    }
    /// Admits a closed path as a nonzero-winding material loop and requires certified region
    /// topology.
    fn region(path: CurvePath2, policy: &PredicatePolicy) -> CurveRegion2 {
        let result = crate::support::under(policy, || {
            CurveRegion2::try_from_boundary_paths_with_loop_semantics(
                &[path],
                &[CurveRegionLoopRole::Material],
                &[FillRule::NonZero],
            )
        })
        .unwrap_or_else(|_| panic!("exact fillet path must enter region topology"));
        assert!(result.certainty == CurveCertainty::Certified);
        result.into_value()
    }
    /// Builds the filleted region and its independent boundary from a trimmed cubic, a known
    /// circular arc and two segments.
    fn regions(policy: PredicatePolicy) -> (CurveRegion2, CurveRegion2) {
        let source = CubicBezier2::new(
            p(1, -1),
            Point2::new(q(-1, 3), Real::one()),
            Point2::new(q(-1, 3), -Real::one()),
            p(1, 1),
        );
        let path = CurvePath2::try_new(vec![source.try_into().unwrap(), line(p(1, 1), p(-3, -2))])
            .unwrap();
        let mut request = CurveFillet2::new(Real::one());
        request.center = Some(p(0, -1).into());
        request.contacts[0] = Some(CurveFilletContact2::Parameter(q(1, 2).into()));
        let outcome = crate::support::under(&policy, || {
            path.fillet_vertex(1, &request, CurveCornerMode2::TrimOnly)
        })
        .unwrap_or_else(|_| panic!("stationary fillet must close"));
        assert!(outcome.certainty == CurveCertainty::Certified);
        let solution = outcome.into_value().into_solutions().pop().unwrap();
        let mut curves = solution.curves().to_vec();
        curves.push(line(p(-3, -2), p(1, -1)));
        let actual = region(CurvePath2::try_new(curves).unwrap(), &policy);
        let contact = Point2::new(q(-3, 5), q(-1, 5));
        let expected = region(
            CurvePath2::try_new(vec![
                CubicBezier2::new(
                    p(1, -1),
                    Point2::new(q(1, 3), Real::zero()),
                    p(0, 0),
                    p(0, 0),
                )
                .try_into()
                .unwrap(),
                CircularArc2::try_from_center(p(0, 0), contact.clone(), p(0, -1), false)
                    .unwrap()
                    .try_into()
                    .unwrap(),
                line(contact, p(-3, -2)),
                line(p(-3, -2), p(1, -1)),
            ])
            .unwrap(),
            &policy,
        );
        (actual, expected)
    }
    /// Requires the regularized symmetric difference of the two exact regions to be certified
    /// empty.
    fn compare(actual: &CurveRegion2, expected: &CurveRegion2, policy: &PredicatePolicy) {
        let xor = crate::support::under(policy, || actual.boolean_region(expected, BooleanOp::Xor))
            .unwrap_or_else(|_| panic!("independent exact regions must compare"));
        assert!(xor.certainty == CurveCertainty::Certified);
        assert!(xor.value.is_empty());
    }
    /// Checks equality of the filled sets before and after extracting and readmitting the
    /// single boundary path.
    fn topology(policy: PredicatePolicy) {
        let (actual, expected) = regions(policy);
        compare(&actual, &expected, &policy);
        let paths = crate::support::under(&policy, || actual.boundary_paths()).unwrap();
        assert!(paths.certainty == CurveCertainty::Certified);
        let paths = paths.value;
        assert_eq!(paths.len(), 1);
        compare(&region(paths[0].clone(), &policy), &expected, &policy);
    }
    /// Applies a round offset of 1/20 to each independently authored region and compares the
    /// resulting sets.
    fn offset(policy: PredicatePolicy) {
        let (actual, expected) = regions(policy);
        let offset = |region: &CurveRegion2| {
            let outcome = crate::support::under(&policy, || {
                region.offset(q(1, 20), &OffsetCornerStyle2::Round)
            })
            .unwrap_or_else(|_| panic!("offset of stationary fillet must close"));
            assert!(outcome.certainty == CurveCertainty::Certified);
            outcome.into_value()
        };
        compare(&offset(&actual), &offset(&expected), &policy);
    }
    /// Checks certified filled-set equality before and after reconstructing the stationary
    /// fillet boundary under strict predicates.
    #[test]
    fn stationary_fillet_region_strict() {
        topology(PredicatePolicy::STRICT)
    }
    /// Checks certified filled-set equality before and after reconstructing the stationary
    /// fillet boundary under the 512-bit approximation policy.
    #[test]
    fn stationary_fillet_region_approximate() {
        topology(PredicatePolicy::APPROXIMATE_512)
    }
    /// Checks certified equality of round offsets from the generated and independently authored
    /// regions under strict predicates.
    #[test]
    fn stationary_fillet_offset_strict() {
        offset(PredicatePolicy::STRICT)
    }
    /// Checks certified equality of round offsets from the generated and independently authored
    /// regions under the 512-bit approximation policy.
    #[test]
    fn stationary_fillet_offset_approximate() {
        offset(PredicatePolicy::APPROXIMATE_512)
    }
}
/// Stationary contacts transported by an algebraic similarity with irrational coefficients.
mod exact_scalars {
    use hypercurve::{
        Classification, CubicBezier2, CurveCertainty, CurveCornerMode2, CurveFillet2,
        CurveFilletContact2, CurvePath2, LineSeg2, Point2, PredicatePolicy, Real,
    };
    /// Forms an exact rational fixture coordinate. Every denominator used here is nonzero.
    fn q(n: i64, d: i64) -> Real {
        (Real::from(n) / Real::from(d)).unwrap()
    }
    /// Transports both contacts by a rotated √2 similarity with translation (√3,√5) and checks
    /// them in both traversals and corner modes.
    fn check(policy: PredicatePolicy) {
        let scale = Real::from(2).sqrt().unwrap();
        let tx = Real::from(3).sqrt().unwrap();
        let ty = Real::from(5).sqrt().unwrap();
        let a = &scale * q(3, 5);
        let b = &scale * q(4, 5);
        let point = |x: Real, y: Real| Point2::new(&tx + &a * &x - &b * &y, &ty + &b * x + &a * y);
        for reversed in [false, true] {
            for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                let source = CubicBezier2::new(
                    point(Real::one(), -Real::one()),
                    point(q(-1, 3), Real::one()),
                    point(q(-1, 3), -Real::one()),
                    point(Real::one(), Real::one()),
                );
                let line = LineSeg2::try_new(
                    point(Real::one(), Real::one()),
                    point(Real::from(-3), Real::from(-2)),
                )
                .unwrap();
                let path =
                    CurvePath2::try_new(vec![source.try_into().unwrap(), line.try_into().unwrap()])
                        .unwrap();
                let path = if reversed {
                    crate::support::under(&policy, || path.reversed())
                        .unwrap()
                        .into_value()
                } else {
                    path
                };
                let mut request = CurveFillet2::new(scale.clone());
                request.center = Some(point(Real::zero(), -Real::one()).into());
                request.contacts[usize::from(reversed)] =
                    Some(CurveFilletContact2::Parameter(q(1, 2).into()));
                let outcome =
                    crate::support::under(&policy, || path.fillet_vertex(1, &request, mode))
                        .unwrap_or_else(|_| {
                            panic!("one-sided exact frames must not require rational coefficients")
                        });
                assert!(outcome.certainty == CurveCertainty::Certified);
                let solutions = outcome.into_value();
                assert_eq!(solutions.candidate_count(), 1);
                let solution = solutions.into_solutions().pop().unwrap();
                assert_eq!(solution.curves().len(), 3);
                let arc = &solution.curves()[1];
                let contacts = [point(Real::zero(), Real::zero()), point(q(-3, 5), q(-1, 5))];
                for (actual, expected) in [
                    (arc.start(), &contacts[usize::from(reversed)]),
                    (arc.end(), &contacts[usize::from(!reversed)]),
                ] {
                    let result = crate::support::under_outcome_classification(&policy, || {
                        actual.coincides_with(&expected.clone().into())
                    });
                    assert!(
                        result.certainty == CurveCertainty::Certified
                            && result.value == Classification::Decided(true)
                    );
                }
            }
        }
    }
    /// Checks both fillet endpoints after an irrational similarity in both path directions
    /// under strict predicates.
    #[test]
    fn stationary_contact_exact_scalars_strict() {
        check(PredicatePolicy::STRICT)
    }
    /// Checks both fillet endpoints after an irrational similarity in both path directions
    /// under the 512-bit approximation policy.
    #[test]
    fn stationary_contact_exact_scalars_approximate() {
        check(PredicatePolicy::APPROXIMATE_512)
    }
}

/// Fillets of a restricted analytic parallel whose source is stationary outside the retained interval.
mod retained_domains {
    use hypercurve::{
        BezierParameter2, BezierParameterRange2, Classification, CubicBezier2, Curve2,
        CurveCertainty, CurveCornerMode2, CurveFillet2, CurvePath2, LineSeg2, Point2,
        PredicatePolicy, Real,
    };
    /// Forms an exact rational fixture coordinate. Every denominator used here is nonzero.
    fn q(n: i64, d: i64) -> Real {
        (Real::from(n) / Real::from(d)).unwrap()
    }
    use crate::support::decided;
    /// Fits a circle at t=1/2 on the retained interval `[1/4, 1]` and checks its curved contact
    /// against the signed source normal.
    fn check_case(policy: PredicatePolicy, nonzero: bool, reversed: bool, mode: CurveCornerMode2) {
        let source = CubicBezier2::new(
            Point2::from_values(0, 0),
            Point2::from_values(0, 0),
            Point2::new(q(1, 3), Real::zero()),
            Point2::from_values(1, 1),
        );
        let distance = if nonzero { q(1, 8) } else { Real::zero() };
        let parallel = source.parallel_left(distance.clone()).unwrap();
        let start = decided(
            crate::support::under_classified_result(&policy, || parallel.point_at(&q(1, 4)))
                .unwrap(),
        );
        // At t=1/2 the primitive tangent is (4/5,3/5). The clockwise
        // fillet center must be start.x+r horizontally from its vertical line,
        // and C(1/2)+(distance-r)*(-3/5,4/5) on the source normal.
        let radius = ((q(1, 4) - q(3, 5) * &distance - start.x()) / q(2, 5)).unwrap();
        let center = Point2::new(
            start.x() + &radius,
            q(1, 8) + q(4, 5) * (&distance - &radius),
        );
        let contact = Point2::new(
            q(1, 4) - q(3, 5) * distance.clone(),
            q(1, 8) + q(4, 5) * distance,
        );
        let range = decided(
            crate::support::under_classified_result(&policy, || {
                BezierParameterRange2::try_new(
                    BezierParameter2::Exact(q(1, 4)),
                    BezierParameter2::Exact(Real::one()),
                )
            })
            .unwrap(),
        );
        let fragment =
            crate::support::under(&policy, || Curve2::try_analytic_parallel(parallel, range))
                .unwrap()
                .into_value();
        let line =
            LineSeg2::try_new(Point2::new(start.x().clone(), Real::from(-2)), start).unwrap();
        let path = CurvePath2::try_new(vec![line.try_into().unwrap(), fragment]).unwrap();
        let path = if reversed {
            crate::support::under(&policy, || path.reversed())
                .unwrap()
                .into_value()
        } else {
            path
        };
        let mut request = CurveFillet2::new(radius);
        request.center = Some(center.into());
        let result = crate::support::under(&policy, || path.fillet_vertex(1, &request, mode))
            .unwrap_or_else(|_| {
                panic!(
                    "stationarity outside the retained source range cannot reject its exact fillet"
                )
            });
        assert!(result.certainty == CurveCertainty::Certified);
        let solutions = result.into_value();
        assert_eq!(solutions.candidate_count(), 1);
        let solution = solutions.into_solutions().pop().unwrap();
        let arc = &solution.curves()[1];
        let endpoint = if reversed { arc.start() } else { arc.end() };
        let result = crate::support::under_outcome_classification(&policy, || {
            endpoint.coincides_with(&contact.into())
        });
        assert!(
            result.certainty == CurveCertainty::Certified
                && result.value == Classification::Decided(true)
        );
    }
    /// Checks the interior tangent circle on a restricted zero-distance source parallel under
    /// strict predicates.
    #[test]
    fn retained_regular_source_range_strict() {
        check(PredicatePolicy::STRICT, false)
    }
    /// Checks the interior tangent circle on a restricted zero-distance source parallel under
    /// the 512-bit approximation policy.
    #[test]
    fn retained_regular_source_range_approximate() {
        check(PredicatePolicy::APPROXIMATE_512, false)
    }
    /// Checks the interior tangent circle on a restricted source parallel at distance 1/8 under
    /// strict predicates.
    #[test]
    fn retained_nonzero_parallel_range_strict() {
        check(PredicatePolicy::STRICT, true)
    }
    /// Checks the interior tangent circle on a restricted source parallel at distance 1/8 under
    /// the 512-bit approximation policy.
    #[test]
    fn retained_nonzero_parallel_range_approximate() {
        check(PredicatePolicy::APPROXIMATE_512, true)
    }

    /// Checks the selected zero or 1/8 offset in both path directions with each corner mode.
    fn check(policy: PredicatePolicy, nonzero: bool) {
        for reversed in [false, true] {
            for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                check_case(policy, nonzero, reversed, mode)
            }
        }
    }
}
