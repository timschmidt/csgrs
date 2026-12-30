//! Regression fixtures for line-wavefront event graphs and circular-arc seam trajectories.
//! Polygon inputs use exactly representable dyadics, including edges of irrational length.
//! Graph incidence, source provenance, positive event time and interior location are checked
//! separately. A translated circle also checks the implicit equation and affine time directly.
#[path = "support/scalars.rs"]
mod scalars;

use hypercurve::{
    CircularArc2, Contour2, ContourPointLocation, Curve2, CurvePath2, LineSeg2, Point2,
    RationalBezier2, Segment2, StraightSkeleton2, StraightSkeletonBlocker2,
    StraightSkeletonNodeKind2, StraightSkeletonTrajectoryGeometry2, provisional,
};
use hyperreal::{Real, RealSign};

/// Close the tested bottom edge from (0,0) to (4,0) with three ordinary square edges.
fn square_with_bottom(bottom: Curve2) -> CurvePath2 {
    let corners = [(4, 0), (4, 4), (0, 4), (0, 0)].map(|(x, y)| Point2::from_values(x, y));
    let mut edges = vec![bottom];
    edges.extend(corners.windows(2).map(|p| {
        Curve2::try_from(LineSeg2::try_new(p[0].clone(), p[1].clone()).unwrap()).unwrap()
    }));
    CurvePath2::try_new(edges).unwrap()
}

/// Piecewise-linear splines go from 0 to 3, back to 1, then to 4. The
/// weighted cubic also reverses: its x values at 1/3 and 2/3 are 388/153
/// and 224/153. Their endpoint segment alone would give an ordinary square.
#[test]
fn line_image_skeleton_preserves_traversal() {
    let points = |xs: [i32; 4]| xs.map(|x| Point2::from_values(x, 0)).to_vec();
    let knots = [0, 0, 1, 2, 3, 3].map(Real::from).to_vec();
    let cubic =
        RationalBezier2::try_new(points([0, 4, 0, 4]), [1, 8, 8, 1].map(Real::from).to_vec())
            .unwrap();
    assert!(matches!(
        cubic.fit_exact_line_image().unwrap(),
        hypercurve::BezierLineImageFitRelation::Fit(_)
    ));
    for (thirds, numerator) in [(1, 388), (2, 224)] {
        let point = cubic
            .point_at(&(Real::from(thirds) / Real::from(3)).unwrap())
            .unwrap();
        assert_eq!(
            point.x(),
            &(Real::from(numerator) / Real::from(153)).unwrap()
        );
    }
    for bottom in [
        Curve2::try_polynomial_bspline(1, points([0, 3, 1, 4]), knots.clone()).unwrap(),
        Curve2::try_nurbs(1, points([0, 3, 1, 4]), vec![Real::one(); 4], knots).unwrap(),
        Curve2::try_from(cubic).unwrap(),
    ] {
        let path = square_with_bottom(bottom);
        let result = path.straight_skeleton().unwrap();
        assert_eq!(
            result.blocker(),
            Some(&StraightSkeletonBlocker2::SelfContact)
        );
        assert!(result.skeleton().is_none());
        assert_eq!(
            path.reversed().unwrap().straight_skeleton().unwrap(),
            result
        );
        assert_eq!(
            provisional(|| path.straight_skeleton())
                .certified()
                .unwrap()
                .unwrap(),
            result
        );
    }

    // With all weights one, the same cubic has derivative 12(1 − 2t)².
    let bottom = RationalBezier2::try_new(points([0, 4, 0, 4]), vec![Real::one(); 4]).unwrap();
    let expected = square_with_bottom(
        Curve2::try_from(
            LineSeg2::try_new(Point2::from_values(0, 0), Point2::from_values(4, 0)).unwrap(),
        )
        .unwrap(),
    );
    assert_eq!(
        square_with_bottom(bottom.try_into().unwrap())
            .straight_skeleton()
            .unwrap(),
        expected.straight_skeleton().unwrap()
    );
}

/// Reuse rigorously oriented generated edges. Both the middle of a longer
/// line and a left parallel of a line at y=-1 bound the same four-unit square.
#[test]
fn retained_square_edges_keep_source_indices_and_collapse_time() {
    use hypercurve::{
        BezierParameter2, BezierParameterRange2, CurveParameterRange2, QuadraticBezier2,
    };
    let point = Point2::from_values;
    let whole = Curve2::try_from(LineSeg2::try_new(point(-2, 0), point(6, 0)).unwrap()).unwrap();
    let quarter = (Real::one() / Real::from(4)).unwrap();
    let trim = whole
        .restrict_source(
            CurveParameterRange2::try_new(
                quarter.clone().into(),
                (Real::from(3) * &quarter).into(),
            )
            .unwrap(),
        )
        .unwrap();
    let source = QuadraticBezier2::new(point(0, -1), point(2, -1), point(4, -1));
    let parallel = Curve2::try_analytic_parallel(
        source.parallel_left(Real::one()).unwrap(),
        BezierParameterRange2::try_new(
            BezierParameter2::Exact(Real::zero()),
            BezierParameter2::Exact(Real::one()),
        )
        .unwrap(),
    )
    .unwrap();
    for edge in [trim, parallel] {
        assert!(edge.geometry().is_none());
        let path = square_with_bottom(edge);
        for path in [path.clone(), path.reversed().unwrap()] {
            for result in [
                path.straight_skeleton(),
                provisional(|| path.straight_skeleton())
                    .certified()
                    .unwrap(),
            ] {
                let evidence = result.unwrap();
                let graph = evidence
                    .skeleton()
                    .expect("a certified complete line image bounds the square");
                assert_eq!(graph.maximum_time(), &Real::from(2));
                assert_eq!(graph.source_edge_count(), 4);
                assert_eq!(graph.arcs().len(), 4);
                assert_eq!(graph.nodes().len(), 5);
                for node in graph.nodes() {
                    if let StraightSkeletonNodeKind2::SourceVertex { source_vertex } = node.kind() {
                        assert_eq!(node.time(), &Real::zero());
                        assert!(
                            path.curves()[*source_vertex]
                                .start()
                                .coincides_with(&node.point().clone().into())
                                .unwrap()
                        );
                    } else {
                        assert_eq!(node.point(), &point(2, 2));
                        assert_eq!(node.time(), &Real::from(2));
                    }
                }
            }
        }
    }
}

/// Select the first quarter of a disk rim and close it by its chord.
/// A circle segment of radius one and chord distance 1/sqrt(2) from the
/// center has inradius (1 - 1/sqrt(2))/2.
#[test]
fn retained_quarter_arc_keeps_the_selected_sweep() {
    use hypercurve::CurveParameterRange2;
    let east = Point2::from_values(1, 0);
    let north = Point2::from_values(0, 1);
    let center = Point2::from_values(0, 0);
    let circle = Curve2::try_from(
        CircularArc2::try_from_center(east.clone(), east.clone(), center, false).unwrap(),
    )
    .unwrap();
    let trim = circle
        .restrict_source(
            CurveParameterRange2::try_new(
                Real::zero().into(),
                (Real::one() / Real::from(4)).unwrap().into(),
            )
            .unwrap(),
        )
        .unwrap();
    assert!(trim.geometry().is_none());
    let path = CurvePath2::try_new(vec![
        trim,
        LineSeg2::try_new(north, east).unwrap().try_into().unwrap(),
    ])
    .unwrap();
    let expected = ((Real::from(2) - Real::from(2).sqrt().unwrap()) / Real::from(4)).unwrap();
    for path in [path.clone(), path.reversed().unwrap()] {
        let evidence = path.straight_skeleton().unwrap();
        let graph = evidence
            .skeleton()
            .expect("strictly proved quarter-circle image");
        assert_eq!(
            hyperlimit::compare_reals(
                graph.maximum_time(),
                &expected,
                hypercurve::PredicatePolicy::STRICT
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
        assert_eq!(graph.source_edge_count(), 2);
        assert_eq!(graph.arcs().len(), 2);
    }
}

/// A source restriction of a bowed edge cannot use the line between its endpoints.
#[test]
fn retained_bowed_span_identifies_the_unavailable_wavefront() {
    use hypercurve::{CurveFamily2, CurveParameterRange2, QuadraticBezier2};
    let source = Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(0, 0),
        Point2::from_values(2, 4),
        Point2::from_values(4, 0),
    ))
    .unwrap();
    let quarter = (Real::one() / Real::from(4)).unwrap();
    let trim = source
        .restrict_source(
            CurveParameterRange2::try_new(quarter.clone().into(), (Real::from(3) * quarter).into())
                .unwrap(),
        )
        .unwrap();
    let chord = Curve2::try_line(trim.start(), trim.end()).unwrap();
    let path = CurvePath2::try_new(vec![chord, trim.reversed().unwrap()]).unwrap();
    let evidence = path.straight_skeleton().unwrap();
    assert_eq!(
        evidence.blocker(),
        Some(&StraightSkeletonBlocker2::UnsupportedCurveFamily {
            curve_index: 1,
            family: CurveFamily2::QuadraticBezier
        })
    );
    assert!(evidence.skeleton().is_none());
}
/// A full-multiplicity knot may separate two closed spans. A gap from 1
/// to 3 on the fitted chord makes the source unsuitable as one contour edge.
#[test]
fn line_image_skeleton_checks_both_sides_of_a_knot() {
    for (middle, connected) in [(3, false), (1, true)] {
        let controls = [0, 1, middle, 4]
            .map(|x| Point2::from_values(x, 0))
            .to_vec();
        let knots = [0, 0, 1, 1, 2, 2].map(Real::from).to_vec();
        for bottom in [
            Curve2::try_nurbs(1, controls.clone(), vec![Real::one(); 4], knots.clone()).unwrap(),
            Curve2::try_polynomial_bspline(1, controls.clone(), knots.clone()).unwrap(),
        ] {
            let result = square_with_bottom(bottom).straight_skeleton();
            if connected {
                assert!(result.unwrap().skeleton().is_some());
            } else {
                assert!(
                    matches!(
                        result,
                        Err(hypercurve::ExactCurveError::Invalid {
                            operation: hypercurve::CurveOperation2::StraightSkeleton,
                            cause: hypercurve::CurveError::DisconnectedCurvePath,
                            ..
                        })
                    ),
                    "{result:?}"
                );
            }
        }
    }
}

/// The disk shortcut needs a complete turn, and each wavefront junction needs
/// two incident source endpoints. Check outer closure and internal adjacency independently.
#[test]
fn skeleton_rejects_open_and_disconnected_unchecked_contours() {
    use hypercurve::{CurveError, CurveOperation2, CurveString2, ExactCurveError, FillRule};

    let arc = |start, end| {
        Segment2::Arc(
            CircularArc2::try_from_center(start, end, Point2::from_values(0, 0), false).unwrap(),
        )
    };
    let east = Point2::from_values(1, 0);
    let north = Point2::from_values(0, 1);
    let west = Point2::from_values(-1, 0);
    let quarter = arc(east.clone(), north);
    for (segments, cause) in [
        (vec![quarter.clone()], CurveError::DisconnectedCurveString),
        (
            vec![quarter, arc(west, east)],
            CurveError::DisconnectedCurveString,
        ),
        (vec![], CurveError::EmptyCurveString),
    ] {
        let contour =
            Contour2::new_unchecked(CurveString2::new_unchecked(segments), FillRule::NonZero);
        let check = || {
            assert_eq!(contour.signed_area(), Err(cause.clone()));
            assert_eq!(contour.signed_x_first_moment(), Err(cause.clone()));
            assert!(matches!(contour.merge_adjacent_collinear_lines(),
                Err(ExactCurveError::Invalid { operation: CurveOperation2::Construction, cause: ref error, .. })
                    if error == &cause));
            for result in [
                contour.straight_skeleton().map(|_| ()),
                contour.straight_skeleton_vertex_trajectories().map(|_| ()),
                contour.straight_skeleton_local_arc_events().map(|_| ()),
                contour.straight_skeleton_splice_events().map(|_| ()),
                contour
                    .straight_skeleton_global_contact_events()
                    .map(|_| ()),
            ] {
                assert_eq!(
                    result,
                    Err(ExactCurveError::Invalid {
                        operation: CurveOperation2::StraightSkeleton,
                        family: None,
                        cause: cause.clone(),
                    })
                );
            }
        };
        check();
        provisional(check).certified().unwrap();
    }
}

/// A mathematically closed last join still needs an exact proof. Replacing
/// the unresolved expression with the proved endpoint admits the same triangle.
#[test]
fn unchecked_skeleton_distinguishes_an_undecided_join() {
    use hypercurve::{
        CurveError, CurveOperation2, CurveString2, ExactCurveError, FillRule, UncertaintyReason,
    };

    let triangle = |last| {
        let points = [
            Point2::from_values(0, 0),
            Point2::from_values(2, 0),
            Point2::from_values(0, 2),
            Point2::new(last, Real::zero()),
        ];
        points
            .windows(2)
            .map(|p| Segment2::Line(LineSeg2::try_new(p[0].clone(), p[1].clone()).unwrap()))
            .collect()
    };
    let uncertain = Contour2::new_unchecked(
        CurveString2::new_unchecked(triangle(scalars::terminally_unresolved_zero())),
        FillRule::NonZero,
    );
    let check = || {
        assert_eq!(
            uncertain.signed_area(),
            Err(CurveError::AmbiguousCurveStringConnection)
        );
        for result in [
            uncertain.straight_skeleton().map(|_| ()),
            uncertain
                .straight_skeleton_global_contact_events()
                .map(|_| ()),
        ] {
            assert!(matches!(result, Err(ExactCurveError::Blocked(b))
                if b.operation() == CurveOperation2::StraightSkeleton && b.reason() == UncertaintyReason::RealSign));
        }
    };
    check();
    provisional(check).certified().unwrap();
    let segments = triangle(Real::zero());
    let checked = Contour2::try_new(segments.clone()).unwrap();
    let unchecked =
        Contour2::new_unchecked(CurveString2::new_unchecked(segments), FillRule::NonZero);
    assert_eq!(unchecked.signed_area().unwrap(), Some(Real::from(2)));
    assert_eq!(
        unchecked.signed_x_first_moment().unwrap(),
        Some((Real::from(4) / Real::from(3)).unwrap())
    );
    let skeleton = checked.straight_skeleton().unwrap();
    assert!(skeleton.skeleton().is_some());
    assert_eq!(unchecked.straight_skeleton().unwrap(), skeleton);
}

/// A smooth join between two arcs on the same circle follows its original radius.
/// Check the implicit line away from the origin and its unit-speed inward time.
#[test]
fn cocircular_seams_select_radial_trajectories() {
    let center = Point2::from_values(1, 2);
    for clockwise in [false, true] {
        let ends = [Point2::from_values(7, 10), Point2::from_values(-5, -6)];
        let contour = Contour2::try_new(
            (0..2)
                .map(|i| {
                    Segment2::Arc(
                        CircularArc2::try_from_center(
                            ends[i].clone(),
                            ends[1 - i].clone(),
                            center.clone(),
                            clockwise,
                        )
                        .unwrap(),
                    )
                })
                .collect(),
        )
        .unwrap();
        let paths = contour.straight_skeleton_vertex_trajectories().unwrap();
        assert_eq!(
            provisional(|| contour.straight_skeleton_vertex_trajectories())
                .certified()
                .expect("rational radial motion is certified")
                .unwrap(),
            paths
        );
        assert_eq!(paths.len(), 2);
        for (i, path) in paths.iter().enumerate() {
            assert_eq!(path.start(), &ends[i]);
            assert_eq!(
                (path.left_source_edge(), path.right_source_edge()),
                (1 - i, i)
            );
            let StraightSkeletonTrajectoryGeometry2::Line { x, y, constant } = path.geometry()
            else {
                panic!("a smooth seam must move on a radius");
            };
            let residual = |p: &Point2| x * p.x() + y * p.y() + constant;
            assert_eq!(residual(&center), Real::zero());
            assert_eq!(residual(path.start()), Real::zero());
            assert_ne!(residual(&Point2::from_values(-7, 8)), Real::zero());
            let time = path.affine_time().expect("radial time coordinate");
            assert_eq!(time.evaluate(path.start()), Real::zero());
            assert_eq!(time.evaluate(&center), Real::from(10));
            let halfway = if i == 0 {
                Point2::from_values(4, 6)
            } else {
                Point2::from_values(-2, -2)
            };
            assert_eq!(time.evaluate(&halfway), Real::from(5));
        }
    }
}

/// The clockwise arcs of an inward notch expand as material recedes. Positive
/// time at its smooth join therefore points away from the center.
#[test]
fn cocircular_notch_seam_moves_outward() {
    let center = Point2::from_values(0, 0);
    let left = Point2::from_values(-10, 0);
    let seam = Point2::from_values(0, 10);
    let right = Point2::from_values(10, 0);
    let upper_right = Point2::from_values(10, 20);
    let upper_left = Point2::from_values(-10, 20);
    let arc =
        |a, b| Segment2::Arc(CircularArc2::try_from_center(a, b, center.clone(), true).unwrap());
    let line = |a, b| Segment2::Line(LineSeg2::try_new(a, b).unwrap());
    let contour = Contour2::try_new(vec![
        arc(left.clone(), seam.clone()),
        arc(seam.clone(), right.clone()),
        line(right, upper_right.clone()),
        line(upper_right, upper_left.clone()),
        line(upper_left, left),
    ])
    .unwrap();
    let paths = contour.straight_skeleton_vertex_trajectories().unwrap();
    let path = &paths[1];
    assert_eq!(path.start(), &seam);
    let time = path.affine_time().unwrap();
    assert_eq!(time.evaluate(&seam), Real::zero());
    assert_eq!(time.evaluate(&Point2::from_values(0, 12)), Real::from(2));
}

/// Require completion in strict and provisional execution, including certification of the latter.
fn skeleton(contour: &Contour2) -> StraightSkeleton2 {
    let strict = contour.straight_skeleton().expect("no error");
    assert_eq!(strict.blocker(), None, "{contour:?}");
    let approximate = provisional(|| contour.straight_skeleton())
        .certified()
        .expect("the fixture needs no approximate terminal")
        .expect("no error");
    assert_eq!(approximate.blocker(), None, "{contour:?}");
    strict.into_skeleton().expect("complete")
}

/// Obtain a finite display coordinate for the independent binary64 cross-check.
fn approx(value: &Real) -> f64 {
    value.to_f64_lossy().expect("finite")
}

/// Even-odd point-in-polygon test on the f64 ring.
fn inside(ring: &[[f64; 2]], x: f64, y: f64) -> bool {
    let mut odd = false;
    for i in 0..ring.len() {
        let [ax, ay] = ring[i];
        let [bx, by] = ring[(i + 1) % ring.len()];
        if (ay > y) != (by > y) && x < ax + (y - ay) * (bx - ax) / (by - ay) {
            odd = !odd;
        }
    }
    odd
}

/// A simple n-gon whose events are all distinct has n source vertices and
/// n - 2 event nodes joined by 2n - 3 arcs into a tree, with every event
/// node strictly inside the polygon.
fn assert_generic_skeleton(ring: &[[f64; 2]]) {
    let graph = assert_tree(ring);
    let n = ring.len();
    assert_eq!(graph.nodes().len(), 2 * n - 2, "{ring:?}");
}

/// The skeleton is one tree (connected, no cycle) whose event nodes lie
/// strictly inside the polygon.
fn assert_tree(ring: &[[f64; 2]]) -> StraightSkeleton2 {
    let contour = Contour2::from_finite_ring(ring).expect("valid ring");
    let graph = skeleton(&contour);
    let mut seen = vec![false; ring.len()];
    assert_eq!(graph.arcs().len() + 1, graph.nodes().len(), "{ring:?}");
    let mut parent: Vec<usize> = (0..graph.nodes().len()).collect();
    /// Follow component links to the representative used by the cycle check.
    fn root(parent: &[usize], mut node: usize) -> usize {
        while parent[node] != node {
            node = parent[node];
        }
        node
    }
    for arc in graph.arcs() {
        let (a, b) = (
            root(&parent, arc.start_node()),
            root(&parent, arc.end_node()),
        );
        assert_ne!(a, b, "cycle in the skeleton of {ring:?}");
        parent[a] = b;
    }
    for node in graph.nodes() {
        if let StraightSkeletonNodeKind2::SourceVertex { source_vertex } = node.kind() {
            assert!(!seen[*source_vertex]);
            seen[*source_vertex] = true;
            assert_eq!(node.time(), &Real::zero());
            assert_eq!(node.point(), contour.segments()[*source_vertex].start());
            continue;
        }
        assert_eq!(
            node.time().refine_sign_until(-512),
            Some(RealSign::Positive)
        );
        assert_eq!(
            contour.classify_point(node.point()).unwrap(),
            ContourPointLocation::Inside
        );
        let (x, y) = (approx(node.point().x()), approx(node.point().y()));
        assert!(inside(ring, x, y), "event node ({x}, {y}) outside {ring:?}");
    }
    assert!(seen.into_iter().all(|present| present));
    graph
}

/// Exercise the reported radical triangles, quadrilateral and pentagon with distinct events.
#[test]
fn reported_polygons_complete_exactly() {
    for ring in [
        &[[0.0, 0.0], [1.0, 0.0], [0.0, 2.0]][..],
        &[[0.0, 0.0], [2.0, 1.0], [0.0, 3.0]],
        &[[0.0, 0.0], [10.0, 0.0], [11.0, 7.0], [1.0, 9.0]],
        &[
            [0.0, 0.0],
            [10.0, 0.0],
            [13.0, 6.0],
            [5.0, 11.0],
            [-2.0, 5.0],
        ],
    ] {
        assert_generic_skeleton(ring);
    }
}

/// Check convex rings with distinct edge lengths, dyadic vertices and translated coordinates.
#[test]
fn general_convex_footprints_complete_exactly() {
    for ring in [
        // Every edge length is a distinct radical.
        &[
            [0.0, 0.0],
            [7.0, 2.0],
            [9.0, 8.0],
            [3.0, 11.0],
            [-2.0, 6.0],
            [-1.0, 2.0],
        ][..],
        &[
            [0.0, 0.0],
            [12.5, 0.5],
            [14.25, 9.0],
            [6.0, 13.75],
            [-1.5, 8.0],
        ],
        &[
            [100.0, 200.0],
            [131.0, 197.0],
            [142.0, 223.0],
            [118.0, 241.0],
            [97.0, 229.0],
            [93.0, 211.0],
        ],
    ] {
        assert_generic_skeleton(ring);
    }
}

/// Check tree incidence and containment through the reflex events of four concave footprints.
#[test]
fn concave_footprints_with_split_events_complete_as_trees() {
    for ring in [
        &[
            [0.0, 0.0],
            [10.0, 1.0],
            [9.0, 5.0],
            [5.0, 4.0],
            [4.0, 10.0],
            [-1.0, 9.0],
        ][..],
        &[
            [0.0, 0.0],
            [12.0, 1.0],
            [11.0, 9.0],
            [6.0, 5.0],
            [1.0, 10.0],
        ],
        &[
            [0.0, 0.0],
            [11.0, 1.0],
            [10.0, 10.0],
            [7.0, 9.0],
            [7.5, 3.5],
            [3.0, 3.0],
            [2.0, 10.0],
            [-1.0, 9.0],
        ],
        &[
            [0.0, 0.0],
            [6.0, 1.0],
            [7.0, 4.0],
            [9.0, 0.5],
            [14.0, 2.0],
            [13.0, 9.0],
            [7.0, 6.0],
            [1.0, 10.0],
        ],
    ] {
        assert_generic_skeleton(ring);
    }
}

/// Uniform-width shapes collapse everywhere at once. A final ridge can pass
/// through a multi-way vertex event, which must split it rather than be
/// bridged by a direct ridge that would close a cycle.
#[test]
fn fully_simultaneous_collapses_stay_trees() {
    for ring in [
        // T: stem x in [3, 5], bar y in [6, 8].
        &[
            [3.0, 0.0],
            [5.0, 0.0],
            [5.0, 6.0],
            [8.0, 6.0],
            [8.0, 8.0],
            [0.0, 8.0],
            [0.0, 6.0],
            [3.0, 6.0],
        ][..],
        // Plus sign of arm width 2.
        &[
            [3.0, 0.0],
            [5.0, 0.0],
            [5.0, 3.0],
            [8.0, 3.0],
            [8.0, 5.0],
            [5.0, 5.0],
            [5.0, 8.0],
            [3.0, 8.0],
            [3.0, 5.0],
            [0.0, 5.0],
            [0.0, 3.0],
            [3.0, 3.0],
        ],
        // H of stroke width 2.
        &[
            [0.0, 0.0],
            [2.0, 0.0],
            [2.0, 3.0],
            [6.0, 3.0],
            [6.0, 0.0],
            [8.0, 0.0],
            [8.0, 8.0],
            [6.0, 8.0],
            [6.0, 5.0],
            [2.0, 5.0],
            [2.0, 8.0],
            [0.0, 8.0],
        ],
    ] {
        assert_tree(ring);
    }
}

/// A translated four-by-two rectangle collapses at time one onto the segment
/// from (2, 1) to (4, 1). One corner represents its unit translation independently.
#[test]
fn equivalent_rectangle_coordinates_keep_one_terminal_ridge() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let one = &sine * &sine + &cosine * &cosine;
    assert_ne!(one, Real::one());
    let corners = [
        Point2::new(one, Real::zero()),
        Point2::from_values(5, 0),
        Point2::from_values(5, 2),
        Point2::from_values(1, 2),
    ];
    for corners in [
        corners.clone(),
        [
            corners[3].clone(),
            corners[2].clone(),
            corners[1].clone(),
            corners[0].clone(),
        ],
    ] {
        let contour = Contour2::try_new(
            (0..4)
                .map(|i| {
                    Segment2::Line(
                        LineSeg2::try_new(corners[i].clone(), corners[(i + 1) % 4].clone())
                            .unwrap(),
                    )
                })
                .collect(),
        )
        .unwrap();
        let graph = skeleton(&contour);
        assert_eq!(graph.nodes().len(), 6);
        assert_eq!(graph.arcs().len(), 5);
        let ridges: Vec<_> = graph
            .arcs()
            .iter()
            .filter(|arc| {
                matches!(
                    arc.kind(),
                    hypercurve::StraightSkeletonArcKind2::TerminalRidge
                )
            })
            .collect();
        assert_eq!(ridges.len(), 1);
        let ridge = ridges[0];
        let ends = [ridge.start_node(), ridge.end_node()].map(|index| &graph.nodes()[index]);
        for (x, source_edge) in [(2, 3), (4, 1)] {
            let expected = hypercurve::CurvePoint2::from(Point2::from_values(x, 1));
            let node = ends
                .iter()
                .find(|node| {
                    expected
                        .coincides_with(&node.point().clone().into())
                        .unwrap()
                })
                .unwrap();
            assert_eq!(
                (node.time() - Real::one()).exact_rational_normal_form(),
                Some(hyperreal::Rational::zero())
            );
            assert_eq!(
                node.kind(),
                &StraightSkeletonNodeKind2::EdgeEvent {
                    collapsed_source_edges: vec![source_edge]
                }
            );
        }
    }
}
