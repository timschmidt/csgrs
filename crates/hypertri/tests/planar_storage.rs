//! Public planar construction under one-shot allocation refusal.
//!
//! Most fixtures use small integers to isolate the triangulator's
//! tables. The closed rational triangle also checks that a stop flag
//! cannot force scalar refinement during a retained line query.
#![cfg(any(feature = "cdt", all(feature = "f64-interop", feature = "earcut")))]

#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

#[cfg(all(feature = "cdt", feature = "f64-interop"))]
use hypertri::Constraint;
#[cfg(feature = "cdt")]
use hypertri::Point2;
use hypertri::{
    Error, PredicatePolicy, TriangulationCertainty, TriangulationContext, TriangulationOutcome,
};
use test_allocation::{refuse, try_refuse};

/// Exercise the exact and terminal-enabled policies on the same sources.
const CONTEXTS: [TriangulationContext; 2] = [
    TriangulationContext::new(PredicatePolicy::STRICT),
    TriangulationContext::new(PredicatePolicy::APPROXIMATE_512),
];

/// Counterclockwise sites with a deterministic cocircular diagonal.
const SQUARE: [[f64; 2]; 4] = [[0., 0.], [4., 0.], [4., 4.], [0., 4.]];

/// Check the operation and original allocator cause before retrying.
fn check_cause(error: Error, expected: &str) {
    assert!(
        matches!(&error, Error::ReservationFailed { operation, .. } if *operation == expected),
        "{error:?}"
    );
    assert!(
        std::error::Error::source(&error)
            .unwrap()
            .is::<std::collections::TryReserveError>()
    );
}

/// Fail each successive request, requiring the same certified mesh
/// on every retry. A final armed run checks for unexpected allocations.
fn sweep<T: std::fmt::Debug + PartialEq>(
    operations: &[&str],
    run: impl Fn() -> hypertri::Result<TriangulationOutcome<T>>,
) -> T {
    let expected = run().unwrap();
    assert_eq!(expected.certainty, TriangulationCertainty::Certified);
    for (i, operation) in operations.iter().enumerate() {
        check_cause(refuse(None, i, &run).unwrap_err(), operation);
        assert_eq!(run().unwrap(), expected);
    }
    let (last, refused) = try_refuse(None, operations.len(), run);
    assert!(refused.is_none());
    assert_eq!(last.unwrap(), expected);
    expected.value
}

/// Ensure every adapter checks the last coordinate before allocating,
/// including when the preceding sites would need wide dyadic storage.
#[cfg(feature = "f64-interop")]
#[test]
fn nonfinite_sites_precede_storage_and_invalid_constraints() {
    for context in CONTEXTS {
        for value in [f64::NAN, f64::NEG_INFINITY, f64::INFINITY] {
            let points = [[f64::MAX, 0.], [2., 1.], [0., value]];
            let ((), refused) = try_refuse(None, 0, || {
                let error = Error::InvalidInput {
                    reason: "f64 coordinates must be finite",
                };
                #[cfg(feature = "earcut")]
                assert_eq!(
                    hypertri::f64::earcut(&context, &points, &[]).unwrap_err(),
                    error
                );
                #[cfg(feature = "cdt")]
                {
                    for build in [hypertri::f64::delaunay, hypertri::f64::delaunay_spatial] {
                        assert_eq!(build(&context, &points).unwrap_err(), error);
                    }
                    assert_eq!(
                        hypertri::f64::constrained_delaunay(
                            &context,
                            &points,
                            &[Constraint::new(3, 0)]
                        )
                        .unwrap_err(),
                        error
                    );
                }
            });
            assert!(refused.is_none());
        }
    }
}

/// The lifted square needs one site table and five clipping buffers.
#[cfg(all(feature = "earcut", feature = "f64-interop"))]
#[test]
fn binary64_earcut_storage() {
    for context in CONTEXTS {
        let indices = sweep(
            &[
                "lift binary64 sites",
                "open polygon ring",
                "clip polygon ears",
                "prepare polygon turns",
                "index polygon boundary",
                "count triangle edges",
            ],
            || hypertri::f64::earcut(&context, &SQUARE, &[]),
        );
        assert_eq!(indices, [3, 0, 1, 1, 2, 3]);
    }
}

/// Borrowed sites require one retained copy. The four containment
/// candidates need no separate index buffers. Check the two faces
/// independently of the retries and revalidate the constructed mesh.
#[cfg(feature = "cdt")]
#[test]
fn direct_delaunay_storage() {
    let points = SQUARE.map(|[x, y]| Point2::new((x as i32).into(), (y as i32).into()));
    for context in CONTEXTS {
        for build in [hypertri::cdt::delaunay, hypertri::cdt::delaunay_spatial] {
            let mesh = sweep(
                &[
                    "project rational sites",
                    "retain triangulation sites",
                    "store direct Delaunay faces",
                ],
                || build(&context, &points),
            );
            assert_eq!(mesh.points(), points);
            assert_eq!(mesh.triangles(), [[0, 1, 2], [0, 2, 3]]);
            assert_eq!(
                mesh.validate(&context).unwrap().certainty,
                TriangulationCertainty::Certified
            );
        }
    }
}

/// Both insertion schedules and empty constraints must consume the
/// lifted table directly. A protected diagonal needs separate original
/// and planarized edge buffers, with no polygon cycle to recognize.
#[cfg(all(feature = "cdt", feature = "f64-interop"))]
#[test]
fn lifted_delaunay_storage() {
    for context in CONTEXTS {
        let direct = [
            "lift binary64 sites",
            "project rational sites",
            "store direct Delaunay faces",
        ];
        for build in [hypertri::f64::delaunay, hypertri::f64::delaunay_spatial] {
            let mesh = sweep(&direct, || build(&context, &SQUARE));
            assert_eq!(mesh.triangles(), [[0, 1, 2], [0, 2, 3]]);
        }
        let unconstrained = sweep(&direct, || {
            hypertri::f64::constrained_delaunay(&context, &SQUARE, &[])
        });
        assert_eq!(unconstrained.triangles(), [[0, 1, 2], [0, 2, 3]]);
        let build =
            |edges: &[Constraint]| hypertri::f64::constrained_delaunay(&context, &SQUARE, edges);
        for (edge, reason) in [
            (Constraint::new(1, 1), "constraint endpoints must differ"),
            (Constraint::new(0, 4), "constraint index out of bounds"),
        ] {
            let (result, refused) = try_refuse(None, 0, || build(&[edge]));
            assert!(refused.is_none());
            assert_eq!(result.unwrap_err(), Error::InvalidInput { reason });
        }
        let diagonal = [Constraint::new(2, 0)];
        let mesh = sweep(
            &[
                "lift binary64 sites",
                "project rational sites",
                "project rational sites",
                "project rational sites",
                "collect sites on constraint",
                "append split constraint",
                "project rational sites",
                "store direct Delaunay faces",
                "retain planar constraints",
                "retain source constraints",
            ],
            || build(&diagonal),
        );
        assert_eq!(mesh.constraints(), diagonal);
        assert_eq!(mesh.constraint_edges(), [Constraint::new(0, 2)]);
        assert_eq!(mesh.triangles(), [[0, 1, 2], [0, 2, 3]]);
        assert_eq!(
            mesh.validate(&context).unwrap().certainty,
            TriangulationCertainty::Certified
        );
    }
}

/// Explicit closure compacts once. An open walk can borrow sites until
/// the hull needs its own table. Both paths publish caller indices.
/// The closed triangle with a flagged rational must use the same table
/// reservations as the closed square.
#[cfg(all(feature = "cdt", feature = "runtime-select"))]
#[test]
fn runtime_cdt_storage() {
    use hypertri::{PolygonInput, PolygonTriangulationAlgorithm, TriangulationOptions};
    let options = TriangulationOptions {
        algorithm: PolygonTriangulationAlgorithm::ConstrainedDelaunay,
        ..Default::default()
    };
    for context in CONTEXTS {
        for closed in [false, true] {
            let mut vertices = SQUARE
                .map(|[x, y]| Point2::new((x as i32).into(), (y as i32).into()))
                .to_vec();
            if closed {
                vertices.push(vertices[0].clone());
            }
            let input = PolygonInput::new(vertices, vec![]);
            let mut ops = vec!["map polygon source indices", "assemble polygon constraints"];
            if closed {
                ops.push("compact polygon sites");
            }
            ops.extend(["project rational sites", "project rational sites"]);
            if !closed {
                ops.push("retain triangulation sites");
            }
            ops.extend([
                "retain planar constraints",
                "store direct Delaunay faces",
                "retain source constraints",
                "label polygon components",
                "record polygon boundary sides",
                "index triangle edge uses",
                "publish polygon triangles",
            ]);
            let indices = sweep(&ops, || {
                hypertri::runtime::triangulate_polygon_points(
                    &context,
                    input.vertices(),
                    &[],
                    options,
                )
            });
            assert_eq!(indices, [0, 1, 2, 0, 2, 3]);
            let owned = sweep(&ops, || {
                hypertri::triangulate_polygon(&context, &input, options)
            });
            assert_eq!(owned, indices);
            if closed {
                // A stopped 1/3 previously rebuilt its graph twice after
                // compaction, adding ten infallible allocations. The height
                // forces the rational filter beyond the i128 shortcut.
                let mut third = hyperreal::Real::from(hyperreal::Rational::fraction(1, 3).unwrap());
                third.abort(std::sync::Arc::new(std::sync::atomic::AtomicBool::new(
                    true,
                )));
                let triangle = [
                    Point2::new(0.into(), 0.into()),
                    Point2::new(third, 0.into()),
                    Point2::new(0.into(), u128::MAX.into()),
                    Point2::new(0.into(), 0.into()),
                ];
                let faces = sweep(&ops, || {
                    hypertri::runtime::triangulate_polygon_points(&context, &triangle, &[], options)
                });
                assert_eq!(faces, [0, 1, 2]);
            }
            ops.push("retain polygon ring facts");
            let (reported, report) = sweep(&ops, || {
                hypertri::triangulate_polygon_with_report(&context, &input, options)
            });
            assert_eq!(reported, indices);
            assert_eq!(report.algorithm, options.algorithm);
            assert_eq!(&report.facts, input.facts());
        }
    }
}

/// The diagonal tie uses two lifted determinants and no extra
/// orientation or comparison decisions for the storage changes.
#[cfg(all(feature = "cdt", feature = "dispatch-trace"))]
#[test]
fn square_dispatch_is_stable() {
    use hyperreal::dispatch_trace as trace;
    let points = SQUARE.map(|[x, y]| Point2::new((x as i32).into(), (y as i32).into()));
    let check = |run: &dyn Fn()| {
        trace::reset();
        trace::with_recording(run);
        let counts = trace::take_trace();
        assert_eq!(
            counts.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
            22
        );
        assert_eq!(
            counts.path_count("hyperlimit", "exact_incircle2d", "rational-det3-lifted"),
            2
        );
        assert_eq!(counts.layer_count("hyperlimit"), 24);
    };
    for context in CONTEXTS {
        check(&|| {
            hypertri::cdt::delaunay(&context, &points).unwrap();
        });
        #[cfg(feature = "f64-interop")]
        for build in [hypertri::f64::delaunay, hypertri::f64::delaunay_spatial] {
            check(&|| {
                build(&context, &SQUARE).unwrap();
            });
        }
        #[cfg(feature = "runtime-select")]
        check(&|| {
            let options = hypertri::TriangulationOptions {
                algorithm: hypertri::PolygonTriangulationAlgorithm::ConstrainedDelaunay,
                ..Default::default()
            };
            hypertri::runtime::triangulate_polygon_points(&context, &points, &[], options).unwrap();
        });
    }
}

/// Opening a constrained square as a polygon must fail honestly at
/// every step, including legalization and the final topology audit.
#[cfg(all(feature = "cdt", feature = "f64-interop", feature = "earcut"))]
#[test]
fn closed_constraints_storage() {
    let boundary = [0, 1, 2, 3].map(|i| Constraint::new(i, (i + 1) % 4));
    for context in CONTEXTS {
        let mesh = sweep(
            &[
                "lift binary64 sites",
                "project rational sites",
                "project rational sites",
                "project rational sites",
                "collect sites on constraint",
                "append split constraint",
                "project rational sites",
                "index constraint neighbors",
                "walk constraint cycle",
                "collect constraint cycles",
                "flatten constraint sites",
                "map constraint sites",
                "open polygon ring",
                "clip polygon ears",
                "prepare polygon turns",
                "index polygon boundary",
                "count triangle edges",
                "remap polygon faces",
                "scan triangle neighbors",
                "retain source constraints",
                "check triangle uniqueness",
                "index triangle edge uses",
            ],
            || hypertri::f64::constrained_delaunay(&context, &SQUARE, &boundary),
        );
        assert_eq!(mesh.constraints(), boundary);
        assert_eq!(mesh.triangles(), [[3, 0, 1], [1, 2, 3]]);
        assert_eq!(
            mesh.validate_unconstrained_edges_are_delaunay(&context)
                .unwrap()
                .certainty,
            TriangulationCertainty::Certified
        );
    }
}

/// A proper crossing grows the four-site table before the fifth site
/// can be committed. Retry must produce the exact common midpoint and
/// four protected subsegments with the original constraints intact.
#[cfg(all(feature = "cdt", feature = "f64-interop"))]
#[test]
fn crossing_growth_preserves_source_sites() {
    let diagonals = [Constraint::new(0, 2), Constraint::new(1, 3)];
    for context in CONTEXTS {
        let build = || hypertri::f64::constrained_delaunay(&context, &SQUARE, &diagonals);
        let growth = std::alloc::Layout::array::<Point2>(8).unwrap();
        check_cause(
            refuse(Some(growth), 0, build).unwrap_err(),
            "append constraint intersection",
        );
        let outcome = build().unwrap();
        assert_eq!(outcome.certainty, TriangulationCertainty::Certified);
        let mesh = outcome.value;
        assert_eq!(mesh.constraints(), diagonals);
        assert_eq!(mesh.points().len(), 5);
        assert_eq!(mesh.points()[4], Point2::new(2.into(), 2.into()));
        assert_eq!(mesh.constraint_edges().len(), 4);
        for i in 0..4 {
            assert!(
                mesh.constraint_edges()
                    .iter()
                    .any(|&edge| edge == Constraint::new(i, 4) || edge == Constraint::new(4, i))
            );
        }
        assert_eq!(
            mesh.validate(&context).unwrap().certainty,
            TriangulationCertainty::Certified
        );
    }
}

/// Integer sites shared by the storage and dispatch regressions.
#[cfg(feature = "cdt")]
fn fan_sites() -> [Point2; 5] {
    [(0, 0), (4, 0), (4, 4), (0, 4), (2, 2)].map(|(x, y)| Point2::new(x.into(), y.into()))
}

/// The counterclockwise square and its center have a unique four-face
/// fan. Each insertion schedule publishes it in a different stable order.
/// Refuse triangulator storage by layout to avoid scalar arithmetic.
#[cfg(feature = "cdt")]
#[test]
fn incremental_fan_storage() {
    use hypertri::cdt::{delaunay, delaunay_spatial};
    use std::alloc::Layout;
    let points = fan_sites();
    for context in CONTEXTS {
        for spatial in [false, true] {
            let build = || {
                if spatial {
                    delaunay_spatial(&context, &points)
                } else {
                    delaunay(&context, &points)
                }
            };
            let expected = build().unwrap();
            assert_eq!(expected.certainty, TriangulationCertainty::Certified);
            assert_eq!(expected.value.points(), points);
            let faces = if spatial {
                [[3, 0, 4], [4, 0, 1], [3, 4, 2], [4, 1, 2]]
            } else {
                [[0, 1, 4], [3, 0, 4], [1, 2, 4], [2, 3, 4]]
            };
            assert_eq!(expected.value.triangles(), faces);
            let check = |layout, skip, op| {
                check_cause(refuse(Some(layout), skip, build).unwrap_err(), op);
                assert_eq!(build().unwrap(), expected);
            };
            if spatial {
                check(
                    Layout::array::<usize>(5).unwrap(),
                    0,
                    "schedule spatial insertion",
                );
            }
            check(
                Layout::array::<[usize; 3]>(11).unwrap(),
                0,
                "store incremental faces",
            );
            let marks = Layout::array::<bool>(9).unwrap();
            check(marks, 0, "mark cavity faces");
            check(marks, 1, "track face visits");
            check(
                Layout::array::<[Option<usize>; 3]>(9).unwrap(),
                0,
                "link triangle neighbors",
            );
            for slots in [16, 32] {
                check(
                    Layout::array::<[usize; 3]>(slots).unwrap(),
                    0,
                    "index neighboring edges",
                );
            }
            // The first four directed edges and eight stack indices
            // share a layout. Account for the projection if it matches.
            let edges = Layout::array::<[usize; 2]>(4).unwrap();
            let skip = usize::from(edges == Layout::array::<[f64; 2]>(4).unwrap());
            check(edges, skip, "trace cavity boundary");
            if !spatial {
                check(edges, skip + 1, "schedule cavity visits");
            }
            sweep(
                &[
                    "check triangle uniqueness",
                    "index triangle edge uses",
                    "mark hull sites",
                    "connect hull faces",
                    "link hull boundary",
                    "walk hull boundary",
                    "project rational sites",
                    "project rational sites",
                    "collect embedding edges",
                    "project rational sites",
                    "project rational sites",
                ],
                || expected.value.validate(&context),
            );
        }
    }
}

/// An incomplete hull requires a second enclosing triangle. Refusing
/// storage on that attempt must never publish the first incomplete mesh.
#[cfg(feature = "cdt")]
#[test]
fn hull_retry_storage() {
    let points = [
        (-905, 756),
        (-1490, 702),
        (-1611, 691),
        (-2273, -576),
        (-385, -1400),
    ]
    .map(|(x, y)| Point2::new(x.into(), y.into()));
    for context in CONTEXTS {
        let build = || hypertri::cdt::delaunay(&context, &points);
        let layout = std::alloc::Layout::array::<[usize; 3]>(11).unwrap();
        check_cause(
            refuse(Some(layout), 1, build).unwrap_err(),
            "store incremental faces",
        );
        let result = build().unwrap();
        assert_eq!(result.certainty, TriangulationCertainty::Certified);
        assert_eq!(result.value.points(), points);
        assert_eq!(
            result.value.triangles(),
            [[1, 0, 2], [0, 1, 3], [1, 2, 3], [0, 3, 4]]
        );
        result.value.validate(&context).unwrap();
    }
}

/// Auditing a split pair of diagonals checks the reported keys and
/// independently reconstructs their union from the original segments.
#[cfg(feature = "cdt")]
#[test]
fn protected_record_storage() {
    use hypertri::Constraint;
    let points = [(0, 0), (4, 0), (4, 4), (0, 4)].map(|(x, y)| Point2::new(x.into(), y.into()));
    let diagonals = [Constraint::new(0, 2), Constraint::new(1, 3)];
    for context in CONTEXTS {
        let mesh = hypertri::cdt::constrained_delaunay(&context, &points, &diagonals)
            .unwrap()
            .value;
        let ops = [
            "check triangle uniqueness",
            "index triangle edge uses",
            "project rational sites",
            "project rational sites",
            "collect embedding edges",
            "project rational sites",
            "project rational sites",
            "index protected edges",
            "project rational sites",
            "project rational sites",
            "collect sites on constraint",
            "append split constraint",
            "index protected edges",
        ];
        sweep(&ops, || mesh.validate(&context));
        sweep(&ops, || {
            mesh.validate_unconstrained_edges_are_delaunay(&context)
        });
    }
}

/// Pin the order-sensitive filter and exact fallback counts for the
/// square with a central site. Rechecking the mesh uses its own evaluator.
#[cfg(all(feature = "cdt", feature = "dispatch-trace"))]
#[test]
fn incremental_fan_dispatch() {
    use hyperreal::dispatch_trace as trace;
    let points = fan_sites();
    for context in CONTEXTS {
        for spatial in [false, true] {
            trace::reset();
            let mesh = trace::with_recording(|| {
                if spatial {
                    hypertri::cdt::delaunay_spatial(&context, &points)
                } else {
                    hypertri::cdt::delaunay(&context, &points)
                }
            })
            .unwrap()
            .value;
            let counts = trace::take_trace();
            let (comparisons, lifted, circles, turns) = if spatial {
                (27, 1, 21, 44)
            } else {
                (17, 2, 19, 40)
            };
            assert_eq!(
                counts.path_count("hyperlimit", "compare_reals", "exact-rational"),
                comparisons
            );
            assert_eq!(
                counts.path_count("hyperlimit", "exact_incircle2d", "rational-det3-lifted"),
                lifted
            );
            assert_eq!(
                counts.path_count(
                    "hyperlimit",
                    "incircle2d",
                    "certified-real-incircle2d-filter"
                ),
                circles
            );
            assert_eq!(
                counts.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
                turns
            );
            assert_eq!(
                counts.path_count("hyperlimit", "orient2d", "exact-word-rational-det2-filter"),
                1
            );
            assert_eq!(
                counts.layer_count("hyperlimit"),
                comparisons + lifted + circles + turns + 1
            );
            trace::reset();
            trace::with_recording(|| mesh.validate(&context)).unwrap();
            let counts = trace::take_trace();
            assert_eq!(
                counts.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
                20
            );
            assert_eq!(
                counts.path_count(
                    "hyperlimit",
                    "incircle2d",
                    "certified-real-incircle2d-filter"
                ),
                4
            );
            assert_eq!(counts.layer_count("hyperlimit"), 24);
        }
    }
}

/// A protected long diagonal crosses several faces of the initial
/// octagon fan. The queue then chooses the least admissible diagonals
/// on each side without consuming any empty-circle decisions.
#[cfg(feature = "cdt")]
#[test]
fn corridor_storage_and_dispatch() {
    let points = [
        (0, 0),
        (4, 0),
        (7, 2),
        (7, 5),
        (4, 7),
        (0, 7),
        (-2, 5),
        (-2, 2),
    ]
    .map(|(x, y)| Point2::new(x.into(), y.into()));
    let segment = [hypertri::Constraint::new(0, 4)];
    for context in CONTEXTS {
        let build =
            || hypertri::cdt::constrained_triangulation_convex_hull(&context, &points, &segment);
        let faces = sweep(
            &[
                "project rational sites",
                "project rational sites",
                "project rational sites",
                "project rational sites",
                "order hull sites",
                "merge hull order",
                "trace upper hull",
                "store hull faces",
                "index triangle edge uses",
                "mark hull sites",
                "connect hull faces",
                "link hull boundary",
                "walk hull boundary",
                "project rational sites",
                "project rational sites",
                "index incident triangles",
                "link triangle neighbors",
                "index neighboring edges",
                "walk incident faces",
                "trace constraint corridor",
                "trace constraint corridor",
                "mark corridor faces",
                "trace constraint corridor",
                "collect corridor sites",
                "rebuild corridor faces",
                "clip corridor side",
                "clip corridor side",
                "stage patch boundary",
                "stage patch boundary",
                "stage patch edge uses",
                "stage patch neighbors",
                "stage reciprocal links",
                "protect triangulation edge",
                "queue triangulation edge",
                "queue triangulation edge",
                "copy protected edges",
                "scan triangle neighbors",
                "protect triangulation edge",
                "protect triangulation edge",
                "protect triangulation edge",
                "project rational sites",
                "project rational sites",
                "check triangle uniqueness",
                "index triangle edge uses",
                "mark hull sites",
                "connect hull faces",
                "link hull boundary",
                "walk hull boundary",
            ],
            build,
        );
        assert_eq!(
            faces,
            [
                [0, 4, 5],
                [0, 1, 2],
                [0, 2, 3],
                [3, 4, 0],
                [0, 5, 6],
                [6, 7, 0]
            ]
        );
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            assert_eq!(trace::with_recording(build).unwrap().value, faces);
            let counts = trace::take_trace();
            assert_eq!(
                counts.path_count("hyperlimit", "compare_reals", "exact-rational"),
                18
            );
            assert_eq!(
                counts.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
                105
            );
            assert_eq!(counts.layer_count("hyperlimit"), 123);
        }
    }
}

/// Ten interior sites in a row activate retained adjacency. Both
/// extreme sites and every consecutive interval on that row must be
/// present in the two fans of the completed enclosing triangle.
#[cfg(feature = "cdt")]
#[test]
fn retained_hull_storage() {
    let mut points = vec![(0, 0), (12, 0), (0, 12)];
    points.extend((1..=10).map(|i| (i, 1)));
    let points = points
        .into_iter()
        .map(|(x, y)| Point2::new(x.into(), y.into()))
        .collect::<Vec<_>>();
    let mut ops = vec!["project rational sites"; 6];
    ops.push("store hull faces");
    let walk = [
        "link triangle neighbors",
        "index neighboring edges",
        "track face visits",
    ];
    for _ in 0..6 {
        ops.extend(walk);
    }
    ops.push("index incident triangles");
    ops.extend(walk);
    ops.extend([
        "stage patch boundary",
        "stage patch edge uses",
        "stage patch neighbors",
        "stage reciprocal links",
        "append patch neighbors",
        "track face visits",
    ]);
    ops.extend(["project rational sites"; 3]);
    ops.extend(["queue triangulation edge"; 5]);
    ops.extend(["scan triangle neighbors", "protect triangulation edge"]);
    ops.extend(["project rational sites"; 3]);
    ops.extend(["protect triangulation edge"; 4]);
    ops.extend([
        "check triangle uniqueness",
        "index triangle edge uses",
        "mark hull sites",
        "connect hull faces",
        "link hull boundary",
        "walk hull boundary",
    ]);
    let mut expected = vec![[0, 1, 12], [1, 2, 12], [2, 0, 3]];
    for i in 3..12 {
        expected.extend([[2, i, i + 1], [i + 1, i, 0]]);
    }
    for context in CONTEXTS {
        let build = || hypertri::cdt::constrained_triangulation_convex_hull(&context, &points, &[]);
        assert_eq!(sweep(&ops, build), expected);
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            assert_eq!(trace::with_recording(build).unwrap().value, expected);
            let counts = trace::take_trace();
            assert_eq!(
                counts.path_count("hyperlimit", "compare_reals", "exact-rational"),
                216
            );
            assert_eq!(
                counts.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
                882
            );
            assert_eq!(
                counts.path_count("hyperlimit", "orient2d", "exact-word-rational-det2-filter"),
                444
            );
            assert_eq!(counts.layer_count("hyperlimit"), 1542);
        }
    }
}
