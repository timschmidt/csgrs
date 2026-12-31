//! Full-carrier intersections, parallel constraints and the open future time window.

use super::*;

/// Check the three-support solver against exact contact times and points for mixed triples and
/// triples of circles.
#[test]
fn exact_three_support_solver_handles_two_and_three_circle_events() {
    let policy = CurveContext::STRICT;
    let first_circle = ShapePreservingSupport2::Circle {
        center: Point2::new(r(-2), r(0)),
        signed_radius: r(3),
    };
    let second_circle = ShapePreservingSupport2::Circle {
        center: Point2::new(r(0), r(-3)),
        signed_radius: r(4),
    };
    let line = ShapePreservingSupport2::Line {
        normal_x: r(1),
        normal_y: r(0),
        constant: r(-1),
    };
    let third_circle = ShapePreservingSupport2::Circle {
        center: Point2::new(r(2), r(0)),
        signed_radius: r(3),
    };
    for supports in [
        vec![first_circle.clone(), second_circle.clone(), line],
        vec![first_circle, second_circle, third_circle],
    ] {
        let Ok(events) =
            three_support_events(&supports, RealSign::Positive, &Real::zero(), &policy).unwrap()
        else {
            panic!("support triple must have one certified future event");
        };
        assert!(!events.is_empty());
        assert_eq!(events[0], (r(1), Point2::new(r(0), r(0))));
    }
    let parallel_lines = vec![
        ShapePreservingSupport2::Line {
            normal_x: r(0),
            normal_y: r(-1),
            constant: r(0),
        },
        ShapePreservingSupport2::Circle {
            center: Point2::new(r(0), r(0)),
            signed_radius: r(4),
        },
        ShapePreservingSupport2::Line {
            normal_x: r(0),
            normal_y: r(1),
            constant: r(-3),
        },
    ];
    let events = three_support_events(&parallel_lines, RealSign::Positive, &Real::zero(), &policy)
        .unwrap()
        .unwrap();
    let time = (r(3) / r(2)).unwrap();
    assert_eq!(
        events,
        vec![
            (time.clone(), Point2::new(r(2), -(r(3) / r(2)).unwrap()),),
            (time, Point2::new(r(-2), -(r(3) / r(2)).unwrap())),
        ]
    );
}

/// Check exact terminal contacts for line–circle and circle–circle pairs, including the
/// time-one contact at the origin.
#[test]
fn exact_curved_pair_solver_handles_line_and_circle_tangencies() {
    let policy = CurveContext::STRICT;
    let line = ShapePreservingSupport2::Line {
        normal_x: r(0),
        normal_y: r(-1),
        constant: r(0),
    };
    let circle = ShapePreservingSupport2::Circle {
        center: Point2::new(r(0), r(0)),
        signed_radius: r(1),
    };
    let Ok(Some((time, point))) = shape_preserving_pair_terminal_event(
        0,
        1,
        &line,
        &circle,
        RealSign::Positive,
        &Real::zero(),
        &policy,
    )
    .unwrap() else {
        panic!("line/circle pair must reach exact tangency");
    };
    let half = (r(1) / r(2)).unwrap();
    assert_eq!(time, half);
    assert_eq!(point, Point2::new(r(0), -half));

    for orientation in [RealSign::Positive, RealSign::Negative] {
        let signed_radius = if orientation == RealSign::Positive {
            r(2)
        } else {
            r(-2)
        };
        let first = ShapePreservingSupport2::Circle {
            center: Point2::new(r(-1), r(0)),
            signed_radius: signed_radius.clone(),
        };
        let second = ShapePreservingSupport2::Circle {
            center: Point2::new(r(1), r(0)),
            signed_radius,
        };
        let Ok(Some((time, point))) = shape_preserving_pair_terminal_event(
            0,
            1,
            &first,
            &second,
            orientation,
            &Real::zero(),
            &policy,
        )
        .unwrap() else {
            panic!("circle pair must reach exact external tangency");
        };
        assert_eq!(time, r(1));
        assert_eq!(point, Point2::new(r(0), r(0)));
        let tangencies = support_pair_future_tangencies(
            &source_support(0, first),
            &source_support(1, second),
            orientation,
            &Real::zero(),
            &policy,
        )
        .unwrap()
        .unwrap();
        assert_eq!(tangencies, vec![(r(1), Point2::new(r(0), r(0)))]);
    }
}

/// A stationary coordinate whose separation is undecided cannot rule out a
/// collision. The same holds when the relative velocity is undecided.
#[test]
fn unresolved_collision_coordinate_cannot_exclude_contact() {
    let hidden = crate::test_support::terminally_unresolved_zero();
    for (origin, velocity) in [(hidden.clone(), Real::zero()), (Real::one(), hidden)] {
        assert!(matches!(
            solve_collision_coordinate(&origin, &velocity, &CurveContext::STRICT).unwrap(),
            CollisionCoordinate::Uncertain
        ));
    }
}

/// Concentric circles and circles whose center separation cannot be signed
/// need different scheduling diagnostics even if the exact centers coincide.
#[test]
fn circle_tangencies_preserve_undecided_center_separation() {
    let circle = |x| ShapePreservingSupport2::Circle {
        center: Point2::new(x, Real::zero()),
        signed_radius: Real::from(2),
    };
    for (x, expected) in [
        (
            Real::zero(),
            StraightSkeletonBlocker2::DegenerateSimultaneousEvents,
        ),
        (
            crate::test_support::terminally_unresolved_zero(),
            StraightSkeletonBlocker2::UncertainWavefrontRelation,
        ),
    ] {
        let first = circle(Real::zero());
        let second = circle(x);
        let terminal = shape_preserving_pair_terminal_event(
            0,
            1,
            &first,
            &second,
            RealSign::Positive,
            &Real::zero(),
            &CurveContext::STRICT,
        )
        .unwrap();
        assert_eq!(terminal.unwrap_err(), expected);
        let tangencies = support_pair_future_tangencies(
            &source_support(0, first),
            &source_support(1, second),
            RealSign::Positive,
            &Real::zero(),
            &CurveContext::STRICT,
        )
        .unwrap();
        assert_eq!(tangencies.unwrap_err(), expected);
    }
}

/// Reversing traversal changes both signed radii and their rates. Two
/// generated caps still meet at time four. The same zero-radius intercept
/// on an authored support requires a collapse, even in the second argument.
#[test]
fn circle_pair_at_apex_preserves_authored_and_nested_splice_provenance() {
    let source = StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 17 };
    let splice = StraightSkeletonSupportProvenance2::SpliceArc {
        splice_node: 8,
        left_source_edge: 2,
        right_source_edge: 3,
    };
    let nested = StraightSkeletonSupportProvenance2::SupportSpliceArc {
        splice_node: 12,
        left: Box::new(source.clone()),
        right: Box::new(splice.clone()),
    };
    for (orientation, intercept) in [(RealSign::Positive, 1), (RealSign::Negative, -1)] {
        let cap = |x, provenance| ShapePreservingSupportRecord2 {
            geometry: ShapePreservingSupport2::Circle {
                center: Point2::from_values(x, 0),
                signed_radius: r(intercept),
            },
            provenance,
        };
        let left = cap(-3, splice.clone());
        for origin in [&source, &nested] {
            let right = cap(3, origin.clone());
            for (a, b) in [(&left, &right), (&right, &left)] {
                let result =
                    support_pair_future_tangencies(a, b, orientation, &r(1), &CurveContext::STRICT)
                        .unwrap();
                if origin == &source {
                    assert_eq!(
                        result.unwrap_err(),
                        StraightSkeletonBlocker2::CircularRadiusCollapseRequired {
                            source_edge: 17
                        }
                    );
                } else {
                    assert_eq!(result.unwrap(), [(r(4), Point2::from_values(0, 0))]);
                }
            }
        }
    }
}

/// Axis-aligned moving carriers have independently known contacts in every input order.
/// Times on the current wavefront are excluded even for a simultaneous pair of points.
#[test]
fn parallel_spatial_constraints_preserve_future_contacts_in_every_order() {
    let line = |x, y, c| ShapePreservingSupport2::Line {
        normal_x: r(x),
        normal_y: r(y),
        constant: r(c),
    };
    let circle = |x, radius| ShapePreservingSupport2::Circle {
        center: Point2::new(r(x), r(0)),
        signed_radius: r(radius),
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (supports, orientation, time, points) in [
            (
                [line(1, 0, 0), line(-1, 0, -4), line(0, 1, 0)],
                RealSign::Positive,
                2,
                vec![(2, 2)],
            ),
            (
                [line(1, 0, 0), circle(1, 5), circle(4, 6)],
                RealSign::Positive,
                1,
                vec![(1, -4), (1, 4)],
            ),
            (
                [line(1, 0, 0), circle(3, 3), circle(-2, 4)],
                RealSign::Positive,
                1,
                vec![(1, 0)],
            ),
            (
                [circle(0, 5), circle(3, 5), circle(-3, 5)],
                RealSign::Positive,
                1,
                vec![],
            ),
            (
                [circle(0, -5), circle(3, -6), circle(-3, -6)],
                RealSign::Negative,
                1,
                vec![(0, -4), (0, 4)],
            ),
            (
                [circle(0, 5), circle(0, -3), circle(3, 6)],
                RealSign::Positive,
                1,
                vec![(0, -4), (0, 4)],
            ),
            (
                [line(0, 1, 0), line(0, 1, 1), line(0, -1, -4)],
                RealSign::Positive,
                2,
                vec![],
            ),
            (
                [circle(0, 5), circle(0, 3), circle(0, 7)],
                RealSign::Positive,
                4,
                vec![],
            ),
        ] {
            for order in [
                [0, 1, 2],
                [0, 2, 1],
                [1, 0, 2],
                [1, 2, 0],
                [2, 0, 1],
                [2, 1, 0],
            ] {
                let triple = order.map(|i| supports[i].clone());
                for current in [0, time, time + 1] {
                    let events = three_support_events(&triple, orientation, &r(current), &policy)
                        .unwrap()
                        .unwrap_or_else(|e| panic!("{triple:?} at {current}: {e:?}"));
                    assert_eq!(events.len(), if current < time { points.len() } else { 0 });
                    if current < time {
                        for &(x, y) in &points {
                            assert!(events.contains(&(r(time), Point2::new(r(x), r(y)))));
                        }
                    }
                }
            }
        }
    }
}

/// At time two the opposed lines coincide along their whole length, and the
/// concentric circles share a full circumference. Only future contacts block.
#[test]
fn nonisolated_parallel_contacts_expire_at_the_current_wavefront() {
    let line = |nx, c| ShapePreservingSupport2::Line {
        normal_x: r(nx),
        normal_y: r(0),
        constant: r(c),
    };
    let circle = |radius| ShapePreservingSupport2::Circle {
        center: Point2::new(r(0), r(0)),
        signed_radius: r(radius),
    };
    for supports in [
        [line(1, 0), line(-1, -4), line(1, 0)],
        [circle(3), circle(1), circle(3)],
    ] {
        for current in [0, 2, 3] {
            let events = three_support_events(
                &supports,
                RealSign::Positive,
                &r(current),
                &CurveContext::STRICT,
            )
            .unwrap();
            if current < 2 {
                assert_eq!(
                    events.unwrap_err(),
                    StraightSkeletonBlocker2::DegenerateSimultaneousEvents
                );
            } else {
                assert!(events.unwrap().is_empty());
            }
        }
    }
}

/// The lines x = t and x = 4 - t can meet only at time two, as can concentric
/// carriers with squared radii (1 - t)² and (3 - t)². An undecidable third
/// carrier leaves future contact open before two. At or after two every
/// permutation must exclude a common future event.
#[test]
fn an_expired_pair_excludes_uncertain_parallel_triple_contacts() {
    let line = |nx, constant| ShapePreservingSupport2::Line {
        normal_x: r(nx),
        normal_y: r(0),
        constant,
    };
    let hidden = crate::test_support::terminally_unresolved_zero();
    let pivot = line(1, r(0));
    let opposite = line(-1, r(-4));
    let circle = |signed_radius| ShapePreservingSupport2::Circle {
        center: Point2::new(r(0), r(0)),
        signed_radius,
    };
    // From the indicated carrier both pair equations have unique times.
    // The other pivots leave one pair's coincidence undecided.
    for (supports, two_unique_times_from) in [
        (
            [pivot.clone(), opposite.clone(), line(1, hidden.clone())],
            1,
        ),
        ([pivot, opposite, line(-1, r(-4) + &hidden)], 0),
        ([circle(r(1)), circle(r(3)), circle(r(1) + hidden)], 1),
    ] {
        for order in [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ] {
            let triple = order.map(|i| supports[i].clone());
            for current in [0, 2, 3] {
                let events = three_support_events(
                    &triple,
                    RealSign::Positive,
                    &r(current),
                    &CurveContext::STRICT,
                )
                .unwrap();
                if current < 2 {
                    let expected = if order[0] == two_unique_times_from {
                        StraightSkeletonBlocker2::UncertainEventOrdering
                    } else {
                        StraightSkeletonBlocker2::UncertainWavefrontRelation
                    };
                    assert_eq!(events.unwrap_err(), expected, "{triple:?}");
                } else {
                    assert!(
                        events
                            .unwrap_or_else(|blocker| panic!(
                                "{triple:?} at {current}: {blocker:?}"
                            ))
                            .is_empty()
                    );
                }
            }
        }
    }
}

/// A fixed-time contact with unresolved separation from the current time
/// cannot be published or certified as a historical event.
#[test]
fn parallel_support_contact_preserves_uncertain_time_order() {
    let line = |x, y, c| ShapePreservingSupport2::Line {
        normal_x: r(x),
        normal_y: r(y),
        constant: r(c),
    };
    let supports = [line(1, 0, 0), line(-1, 0, -4), line(0, 1, 0)];
    let current_time = r(2) + crate::test_support::terminally_unresolved_zero();
    let result = three_support_events(
        &supports,
        RealSign::Positive,
        &current_time,
        &CurveContext::STRICT,
    )
    .unwrap();
    assert_eq!(
        result.unwrap_err(),
        StraightSkeletonBlocker2::UncertainEventOrdering
    );
}

/// Two representations of the same moving line give the same future tangency.
/// The shared circle has radius 4 - t, so its rightmost point meets x = t at t = 2.
#[test]
fn equivalent_moving_lines_keep_the_circle_tangency() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let constant = &sine * &sine + &cosine * &cosine - r(1);
    assert_ne!(constant, r(0));
    let line = |constant| ShapePreservingSupport2::Line {
        normal_x: r(1),
        normal_y: r(0),
        constant,
    };
    let supports = [
        line(r(0)),
        line(constant),
        ShapePreservingSupport2::Circle {
            center: Point2::new(r(0), r(0)),
            signed_radius: r(4),
        },
    ];
    let events = three_support_events(&supports, RealSign::Positive, &r(0), &CurveContext::STRICT)
        .unwrap()
        .unwrap();
    assert_eq!(events, [(r(2), Point2::new(r(2), r(0)))]);
}

/// Parallel lines and concentric circles can be disjoint or share a whole
/// support. Two zero-radius circles instead share just their center.
#[test]
fn fixed_time_pairs_distinguish_disjoint_coincident_and_collapsed_supports() {
    let line = |normal, constant| ShapePreservingSupport2::Line {
        normal_x: r(normal),
        normal_y: r(0),
        constant: r(constant),
    };
    let circle = |radius| ShapePreservingSupport2::Circle {
        center: Point2::new(r(2), r(3)),
        signed_radius: r(radius),
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let at = |first, second, time| {
            support_pair_points_at_time(&first, &second, RealSign::Positive, &r(time), &policy)
                .unwrap()
        };
        assert!(at(line(1, 0), line(-1, -4), 1).unwrap().is_empty());
        for (first, second) in [
            (line(1, 0), line(-1, -4)),
            (line(1, 0), line(1, 0)),
            (circle(3), circle(1)),
        ] {
            assert_eq!(
                at(first, second, 2),
                Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents)
            );
        }
        assert!(at(circle(3), circle(1), 1).unwrap().is_empty());
        assert_eq!(
            at(circle(2), circle(2), 2).unwrap(),
            vec![Point2::new(r(2), r(3))]
        );
    }
}

/// A circle with an undecided lifetime cannot be dropped from the event window.
#[test]
fn circle_lifetime_requires_a_decided_future_time() {
    let policy = &CurveContext::STRICT;
    let hidden = crate::test_support::terminally_unresolved_zero();
    assert_eq!(
        positive_collapse_time(&hidden, policy),
        Classification::Uncertain(crate::UncertaintyReason::RealSign)
    );
    for time in [r(-1), r(0)] {
        assert_eq!(
            positive_collapse_time(&time, policy),
            Classification::Decided(None)
        );
    }
    let time = r(2);
    assert_eq!(
        positive_collapse_time(&time, policy),
        Classification::Decided(Some(&time))
    );
}
