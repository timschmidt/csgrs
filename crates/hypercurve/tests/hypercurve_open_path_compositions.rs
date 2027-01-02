//! Exercise open paths built from eight authored curve families.
//!
//! Corner edits, reversal and translation update the path. A trim query
//! checks retained endpoints against the closed rectangle. A stroke query
//! checks every path vertex inside the round caps and body together, then
//! rebuilds the boundary and compares filled sets by XOR. Both queries
//! leave the current path unchanged. A separate regression consumes a trim.
//!
//! The generated sequences require certified strict results. A blocked
//! operation fails the case. A corner with no trim-only solution leaves
//! the path unchanged.

#[path = "support/cube_point.rs"]
mod cube_point;
mod support;

#[cfg(feature = "svg")]
#[path = "support/replay.rs"]
mod replay;
use hypercurve::{
    BooleanOp, CircularArc2, Classification, CubicBezier2, Curve2, CurveCornerMode2, CurveFillet2,
    CurvePath2, CurvePoint2, CurveRegion2, CurveRegionLoopRole, FillRule, LineSeg2, OffsetCap,
    OffsetCornerStyle2, Point2, PredicatePolicy, QuadraticBezier2, RationalBezier2,
    RationalQuadraticBezier2, Real, RegionPointLocation,
};
use proptest::prelude::*;
use proptest::test_runner::{FileFailurePersistence, TestCaseError};
use support::IntoCertified;

/// Requires certified predicates for the stateful modeling and verification steps.
const STRICT: PredicatePolicy = PredicatePolicy::STRICT;

/// Embeds a signed generator coordinate as an exact scalar.
fn integer(value: i16) -> Real {
    Real::from(value)
}

/// Scales a fixture integer by a positive denominator without binary rounding.
fn fraction(numerator: i16, denominator: i16) -> Real {
    (integer(numerator) / integer(denominator)).expect("generated denominator is positive")
}

/// Constructs an authored point from signed integer coordinates.
fn point(x: i16, y: i16) -> Point2 {
    Point2::new(integer(x), integer(y))
}

/// Places a control at numerator/6 along the chord, then adds a signed vertical bow.
fn affine_control(start: &Point2, end: &Point2, numerator: i16, outward: i16) -> Point2 {
    let parameter = fraction(numerator, 6);
    Point2::new(
        start.x() + &((end.x() - start.x()) * &parameter),
        start.y() + &((end.y() - start.y()) * parameter) + integer(outward),
    )
}

/// Returns the two knots of a single cubic span, each repeated four times.
fn clamped_cubic_knots() -> Vec<Real> {
    [0, 0, 0, 0, 1, 1, 1, 1]
        .into_iter()
        .map(Real::from)
        .collect()
}

/// Decode the family modulo eight. Lines ignore the bow, arcs use a
/// signed bulge of `outward / 4` and the other spans shift their interior
/// controls vertically by `outward`. Only rational Béziers and NURBS
/// use the supplied interior weight. Invalid fixtures fail construction.
fn family_edge(family: u8, start: Point2, end: Point2, outward: i16, weight: &Real) -> Curve2 {
    let first = affine_control(&start, &end, 2, outward);
    let second = affine_control(&start, &end, 4, outward);
    let middle = affine_control(&start, &end, 3, outward);
    match family % 8 {
        0 => Curve2::try_from(LineSeg2::try_new(start, end).unwrap()).unwrap(),
        1 => Curve2::try_from(CircularArc2::from_bulge(start, end, fraction(outward, 4)).unwrap())
            .unwrap(),
        2 => Curve2::try_from(QuadraticBezier2::new(start, middle, end)).unwrap(),
        3 => Curve2::try_from(CubicBezier2::new(start, first, second, end)).unwrap(),
        4 => Curve2::try_from(
            RationalQuadraticBezier2::try_new(
                start,
                middle,
                end,
                Real::one(),
                weight.clone(),
                Real::one(),
            )
            .unwrap(),
        )
        .unwrap(),
        5 => Curve2::try_from(
            RationalBezier2::try_new(
                vec![start, first, second, end],
                vec![Real::one(), weight.clone(), weight.clone(), Real::one()],
            )
            .unwrap(),
        )
        .unwrap(),
        6 => Curve2::try_polynomial_bspline(
            3,
            vec![start, first, second, end],
            clamped_cubic_knots(),
        )
        .unwrap(),
        _ => Curve2::try_nurbs(
            3,
            vec![start, first, second, end],
            vec![Real::one(), weight.clone(), weight.clone(), Real::one()],
            clamped_cubic_knots(),
        )
        .unwrap(),
    }
}

/// One authored piece specified relative to the preceding vertex.
#[derive(Clone, Debug)]
struct Edge {
    /// Curve constructor index, interpreted modulo eight.
    family: u8,
    /// Horizontal endpoint displacement.
    dx: i16,
    /// Vertical endpoint displacement.
    dy: i16,
    /// Signed vertical control displacement, or four times the circular bulge.
    outward: i16,
}

/// Starting vertex, directed edges and shared rational weight for one generated path.
#[derive(Clone, Debug)]
struct Seed {
    /// Initial abscissa.
    x: i16,
    /// Initial ordinate.
    y: i16,
    /// Path pieces in traversal order.
    edges: Vec<Edge>,
    /// Three times the inner control weight for rational spans.
    weight_numerator: i16,
}

/// Accumulates displacement from the start vertex. Generated vertices advance
/// in x and adjacent pieces receive the same authored endpoint.
fn seed_path(seed: &Seed) -> CurvePath2 {
    let weight = fraction(seed.weight_numerator, 3);
    let (mut x, mut y) = (seed.x, seed.y);
    let curves = seed
        .edges
        .iter()
        .map(|edge| {
            let start = point(x, y);
            x += edge.dx;
            y += edge.dy;
            family_edge(edge.family, start, point(x, y), edge.outward, &weight)
        })
        .collect();
    CurvePath2::try_new(curves).unwrap()
}

/// A closed axis-aligned trimming region.
fn trim_region(x: i16, y: i16, width: i16, height: i16) -> CurveRegion2 {
    let (max_x, max_y) = (x + width, y + height);
    let corners = [
        point(x, y),
        point(max_x, y),
        point(max_x, max_y),
        point(x, max_y),
    ];
    let curves = (0..4)
        .map(|index| {
            Curve2::try_from(
                LineSeg2::try_new(corners[index].clone(), corners[(index + 1) % 4].clone())
                    .unwrap(),
            )
            .unwrap()
        })
        .collect();
    CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[CurvePath2::try_new(curves).unwrap()],
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .unwrap()
}

/// A generated operation on the current open path or a query of its region geometry.
#[derive(Clone, Debug)]
enum Step {
    /// Applies the first available trim-only circular fillet.
    Fillet(
        /// Interior vertex selector.
        usize,
        /// Radius in quarter units.
        i16,
    ),
    /// Applies the first available trim-only chord-setback chamfer.
    Chamfer(
        /// Interior vertex selector.
        usize,
        /// Setback on each incident edge in quarter units.
        i16,
    ),
    /// Reverses the traversal and checks the original endpoints.
    Reverse,
    /// Translates the current path without changing its traversal.
    Translate(
        /// Horizontal shift in half units.
        i16,
        /// Vertical shift in half units.
        i16,
    ),
    /// Checks endpoints of fragments inside a rectangular region.
    Trim(
        /// Left x coordinate.
        i16,
        /// Bottom y coordinate.
        i16,
        /// Width.
        i16,
        /// Height.
        i16,
    ),
    /// Checks a round-capped stroke of the current path.
    Stroke(
        /// Half-width in quarter units.
        i16,
        /// Join selector modulo three for round, bevel or miter.
        u8,
    ),
}

/// Preserves the operation label and typed error text when an exact fixture operation fails.
fn required<T>(label: &str, result: hypercurve::ExactCurveResult<T>) -> Result<T, TestCaseError> {
    result
        .map_err(|error| TestCaseError::fail(format!("{label}: required exact operation: {error}")))
}

/// Requires a decided coincidence under strict predicates, including for points with selected coordinates.
fn same_point(
    label: &str,
    actual: &CurvePoint2,
    expected: &CurvePoint2,
) -> Result<(), TestCaseError> {
    let equal = required(
        label,
        Ok(crate::support::under_outcome_classification(
            &STRICT,
            || actual.coincides_with(expected),
        )),
    )?;
    prop_assert_eq!(
        equal.into_certified(),
        Classification::Decided(true),
        "{}: expected coincident points",
        label
    );
    Ok(())
}

/// Checks both translation components, including when a selected endpoint has no scalar coordinates.
fn check_translation(
    label: &str,
    before: &CurvePoint2,
    after: &CurvePoint2,
    dx: &Real,
    dy: &Real,
) -> Result<(), TestCaseError> {
    if let Some(point) = before.coordinates() {
        let expected = Point2::new(point.x() + dx, point.y() + dy);
        return same_point(label, after, &expected.into());
    }
    for (a, b, shift) in [(1, 0, dx), (0, 1, dy)] {
        let expected = before.affine_form(a.into(), b.into(), shift.clone());
        let actual = after.affine_form(a.into(), b.into(), Real::zero());
        let order = required(label, support::under(&STRICT, || actual.compare(&expected)))?
            .into_certified();
        prop_assert_eq!(
            order,
            std::cmp::Ordering::Equal,
            "{}: translated coordinate",
            label
        );
    }
    Ok(())
}

/// A selected ordinate must move even when the abscissa was translated correctly.
#[test]
fn translation_checks_both_coordinates_of_a_selected_endpoint() {
    use hypercurve::CurvePointDefinition2;
    let point = cube_point::cube_point(2);
    assert!(point.coordinates().is_none());
    let translated = CurvePointDefinition2::Similarity {
        source: point.clone(),
        transform: hypercurve::Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            3.into(),
            (-2).into(),
        )
        .unwrap(),
    }
    .into_point()
    .unwrap();
    check_translation("translated", &point, &translated, &3.into(), &(-2).into()).unwrap();
    assert!(check_translation("wrong y", &point, &translated, &3.into(), &Real::zero()).is_err());
}

/// Classifies a selected point in the current region and attaches the step label on failure.
fn region_location(
    label: &str,
    region: &CurveRegion2,
    point: &CurvePoint2,
) -> Result<RegionPointLocation, TestCaseError> {
    let location = crate::support::under(&STRICT, || region.classify_point(point))
        .map_err(|error| TestCaseError::fail(format!("{label}: classification failed: {error}")))?
        .into_certified();
    Ok(location)
}

/// Rebuilds nonempty regions from oriented boundary paths and checks their XOR with the original is empty.
fn assert_round_trip(label: &str, region: &CurveRegion2) -> Result<(), TestCaseError> {
    if region.is_empty() {
        return Ok(());
    }
    let paths = required(
        label,
        crate::support::under(&STRICT, || region.boundary_paths()),
    )?
    .into_certified();
    let rebuilt = required(
        label,
        crate::support::under(&STRICT, || {
            CurveRegion2::try_from_boundary_paths(&paths, FillRule::NonZero)
        }),
    )?
    .into_certified();
    let difference = required(
        label,
        crate::support::under(&STRICT, || rebuilt.boolean_region(region, BooleanOp::Xor)),
    )?;
    prop_assert!(
        difference.into_certified().is_empty(),
        "{label}: exported stroke boundary rebuilt a different set"
    );
    Ok(())
}

/// Lists the initial endpoint followed by each oriented piece end in traversal order.
fn path_vertices(path: &CurvePath2) -> Vec<CurvePoint2> {
    let mut vertices = vec![path.start()];
    vertices.extend(path.curves().iter().map(Curve2::end));
    vertices
}

/// Carries corner edits, reversal and translation forward. Trim and stroke queries check the current path.
fn run_sequence(seed: &Seed, steps: &[Step]) -> Result<(), TestCaseError> {
    let mut path = seed_path(seed);
    if std::env::var_os("HYPERCURVE_OPEN_PATH_TRACE").is_some() {
        eprintln!("CASE seed={seed:?} steps={steps:?}");
    }
    for (index, step) in steps.iter().enumerate() {
        let label = format!("step {index} {step:?}");
        let started = std::time::Instant::now();
        let (start, end) = (path.start(), path.end());
        match *step {
            Step::Fillet(vertex, radius) => {
                let vertex = 1 + vertex % path.curves().len().saturating_sub(1).max(1);
                if vertex >= path.curves().len() {
                    continue;
                }
                let solutions = required(
                    &label,
                    crate::support::under(&STRICT, || {
                        path.fillet_vertex(
                            vertex,
                            &CurveFillet2::new(fraction(radius, 4)),
                            CurveCornerMode2::TrimOnly,
                        )
                    }),
                )?
                .into_certified();
                if let Some(filleted) = solutions.into_solutions().into_iter().next() {
                    same_point(&label, &filleted.start(), &start)?;
                    same_point(&label, &filleted.end(), &end)?;
                    path = filleted;
                }
            }
            Step::Chamfer(vertex, setback) => {
                let vertex = 1 + vertex % path.curves().len().saturating_sub(1).max(1);
                if vertex >= path.curves().len() {
                    continue;
                }
                let setback = fraction(setback, 4);
                let solutions = required(
                    &label,
                    crate::support::under(&STRICT, || {
                        path.chamfer_vertex_by_setbacks(
                            vertex,
                            setback.clone(),
                            setback,
                            CurveCornerMode2::TrimOnly,
                        )
                    }),
                )?
                .into_certified();
                if let Some(chamfered) = solutions.into_solutions().into_iter().next() {
                    same_point(&label, &chamfered.start(), &start)?;
                    same_point(&label, &chamfered.end(), &end)?;
                    path = chamfered;
                }
            }
            Step::Reverse => {
                let reversed =
                    required(&label, crate::support::under(&STRICT, || path.reversed()))?
                        .into_certified();
                same_point(&label, &reversed.start(), &end)?;
                same_point(&label, &reversed.end(), &start)?;
                let restored = required(
                    &label,
                    crate::support::under(&STRICT, || reversed.reversed()),
                )?
                .into_certified();
                same_point(&label, &restored.start(), &start)?;
                same_point(&label, &restored.end(), &end)?;
                path = reversed;
            }
            Step::Translate(x, y) => {
                let (dx, dy) = (fraction(x, 2), fraction(y, 2));
                let translation = hypercurve::Similarity2::try_from_real_affine(
                    Real::one(),
                    Real::zero(),
                    Real::zero(),
                    Real::one(),
                    dx.clone(),
                    dy.clone(),
                )
                .unwrap();
                let translated = required(
                    &label,
                    crate::support::under(&STRICT, || path.transform_similarity(&translation)),
                )?
                .into_certified();
                for (before, after) in [(&start, translated.start()), (&end, translated.end())] {
                    check_translation(&label, before, &after, &dx, &dy)?;
                }
                path = translated;
            }
            Step::Trim(x, y, width, height) => {
                let region = trim_region(x, y, width, height);
                let trims = required(
                    &label,
                    crate::support::under(&STRICT, || path.trim_inside_region(&region)),
                )?
                .into_certified();
                for trim in &trims {
                    for fragment in trim.fragments() {
                        let curve = fragment.trim_fragment().curve();
                        for endpoint in [curve.start(), curve.end()] {
                            let location = region_location(&label, &region, &endpoint)?;
                            prop_assert!(
                                location != RegionPointLocation::Outside,
                                "{}: trimmed piece left its region",
                                label
                            );
                        }
                    }
                }
            }
            Step::Stroke(half_width, corner) => {
                let corner = match corner % 3 {
                    0 => OffsetCornerStyle2::Round,
                    1 => OffsetCornerStyle2::Bevel,
                    _ => OffsetCornerStyle2::Miter { limit: integer(4) },
                };
                let stroke = required(
                    &label,
                    crate::support::under(&STRICT, || {
                        CurveRegion2::stroke_path(
                            &path,
                            fraction(half_width, 4),
                            &corner,
                            OffsetCap::Round,
                        )
                    }),
                )?
                .into_certified();
                for vertex in path_vertices(&path) {
                    let location = region_location(&label, &stroke, &vertex)?;
                    prop_assert_eq!(
                        location,
                        RegionPointLocation::Inside,
                        "{}: a path vertex left its round-capped stroke",
                        label
                    );
                }
                assert_round_trip(&label, &stroke)?;
            }
        }
        for pair in path.curves().windows(2) {
            same_point(&label, &pair[0].end(), &pair[1].start())?;
        }
        if std::env::var_os("HYPERCURVE_OPEN_PATH_TRACE").is_some() {
            eprintln!("TRACE {label}: {:?}", started.elapsed());
        }
    }
    Ok(())
}

/// Generate a positive horizontal displacement and a nonzero bow argument even for lines.
fn edge() -> impl Strategy<Value = Edge> {
    (0_u8..8, 3_i16..9, -6_i16..=6, -2_i16..=2)
        .prop_filter("an edge bows by a nonzero amount", |(_, _, _, outward)| {
            *outward != 0
        })
        .prop_map(|(family, dx, dy, outward)| Edge {
            family,
            dx,
            dy,
            outward,
        })
}

/// Generates two to four edges, an integer start and a shared positive rational weight.
fn seed() -> impl Strategy<Value = Seed> {
    (
        -8_i16..=8,
        -8_i16..=8,
        prop::collection::vec(edge(), 2..=4),
        1_i16..=6,
    )
        .prop_map(|(x, y, edges, weight_numerator)| Seed {
            x,
            y,
            edges,
            weight_numerator,
        })
}

/// Chooses a corner edit, rigid motion, trim query or stroke query with bounded integer arguments.
fn step() -> impl Strategy<Value = Step> {
    prop_oneof![
        (0_usize..4, 1_i16..=4).prop_map(|(vertex, radius)| Step::Fillet(vertex, radius)),
        (0_usize..4, 1_i16..=4).prop_map(|(vertex, setback)| Step::Chamfer(vertex, setback)),
        Just(Step::Reverse),
        (-6_i16..=6, -6_i16..=6).prop_map(|(x, y)| Step::Translate(x, y)),
        (-10_i16..=6, -10_i16..=6, 4_i16..=16, 4_i16..=16)
            .prop_map(|(x, y, width, height)| Step::Trim(x, y, width, height)),
        (1_i16..=3, 0_u8..3).prop_map(|(half_width, corner)| Step::Stroke(half_width, corner)),
    ]
}

/// The regular suite replays a fixed seed so it is deterministic; setting
/// HYPERCURVE_OPEN_PATH_CASES explores that many random cases.
fn config() -> ProptestConfig {
    let requested = std::env::var("HYPERCURVE_OPEN_PATH_CASES")
        .ok()
        .map(|value| value.parse::<u32>().expect("case count"));
    ProptestConfig {
        cases: requested.unwrap_or(6),
        rng_seed: if requested.is_some() {
            proptest::test_runner::RngSeed::Random
        } else {
            proptest::test_runner::RngSeed::Fixed(0x6f_70_65_6e)
        },
        max_shrink_iters: 256,
        failure_persistence: if requested.is_some() {
            None
        } else {
            Some(Box::new(FileFailurePersistence::WithSource(
                "proptest-regressions",
            )))
        },
        ..ProptestConfig::default()
    }
}

proptest! {
    #![proptest_config(config())]

    /// Generated open-path sequences satisfy independent exact oracles.
    #[test]
    fn open_path_sequences_satisfy_independent_oracles(
        seed in seed(),
        steps in prop::collection::vec(step(), 1..=4),
    ) {
        run_sequence(&seed, &steps)?;
    }
}

/// Filleting the same vertex twice. The first fillet makes the vertex a
/// tangent junction between the trimmed rational cubic and the fillet arc;
/// the second request locates candidate contacts on the radius-offset
/// support through point-incidence signs. Their two-radical leaves are
/// univariate in one selected source, certified nonzero modulo a prime, and
/// signed by refining the source until an interval enclosure separates.
/// With wide coefficients (up to 64,000 bits) those enclosures took longer
/// than forty minutes in normalized rational arithmetic; over integer
/// common denominators the case completes in three to five minutes.
#[test]
#[ignore = "slow: refilleting a filleted vertex takes about three minutes"]
fn refilleting_a_filleted_vertex_completes() {
    let seed = Seed {
        x: -7,
        y: 5,
        edges: vec![
            Edge {
                family: 5,
                dx: 5,
                dy: -3,
                outward: -2,
            },
            Edge {
                family: 0,
                dx: 6,
                dy: 2,
                outward: -2,
            },
            Edge {
                family: 6,
                dx: 6,
                dy: -6,
                outward: -1,
            },
        ],
        weight_numerator: 1,
    };
    run_sequence(&seed, &[Step::Fillet(0, 4), Step::Fillet(0, 4)]).unwrap();
}

/// Stroking a line followed by a sharply curved rational quadratic. Near the
/// curve's start its curvature radius is smaller than the half-width, so the
/// concave-side offset runs against its source there. Inner and outer joins
/// follow the source turn, read from the offset ends about the shared vertex,
/// so the outer side keeps its join and the vertex stays inside the stroke.
#[test]
fn stroke_keeps_the_outer_join_at_a_high_curvature_vertex() {
    let seed = Seed {
        x: 0,
        y: 0,
        edges: vec![
            Edge {
                family: 0,
                dx: 3,
                dy: 0,
                outward: 1,
            },
            Edge {
                family: 4,
                dx: 3,
                dy: 0,
                outward: -1,
            },
        ],
        weight_numerator: 1,
    };
    for corner in 0..3 {
        run_sequence(&seed, &[Step::Stroke(2, corner)]).unwrap();
    }
}

/// Stroking a filleted line/arc path whose half-width equals the fillet
/// radius. The fillet arc's concave offset collapses to its center, which the
/// adjacent line's offset end reaches exactly. The trimmed line runs along an
/// axis to a radical contact, so its offset normal must be the exact axis
/// unit vector; dividing the radical length by the square root of its own
/// square left an expression equal to one that no exact zero test could use.
#[test]
fn stroke_of_a_fillet_at_its_radius_completes() {
    let seed = Seed {
        x: 0,
        y: 0,
        edges: vec![
            Edge {
                family: 0,
                dx: 3,
                dy: 0,
                outward: -1,
            },
            Edge {
                family: 1,
                dx: 3,
                dy: -1,
                outward: -1,
            },
        ],
        weight_numerator: 1,
    };
    run_sequence(&seed, &[Step::Fillet(0, 1), Step::Stroke(1, 0)]).unwrap();
}

/// A miter stroke of a four-edge line/arc/rational-cubic/NURBS path. The
/// stroke completes, and rebuilding its exported boundary pairs a rational
/// Bezier with a quadratic piece whose relation needs a sign over nested
/// radical coordinates; the exact iterated square-root tower sign decides it.
/// The round trip takes about two minutes.
#[test]
#[ignore = "slow: the mixed-family miter stroke round trip takes about two minutes"]
fn mixed_family_miter_stroke_round_trips() {
    let seed = Seed {
        x: 0,
        y: 0,
        edges: vec![
            Edge {
                family: 0,
                dx: 6,
                dy: 1,
                outward: 2,
            },
            Edge {
                family: 1,
                dx: 8,
                dy: 1,
                outward: -1,
            },
            Edge {
                family: 5,
                dx: 4,
                dy: 3,
                outward: 1,
            },
            Edge {
                family: 7,
                dx: 4,
                dy: 1,
                outward: 1,
            },
        ],
        weight_numerator: 5,
    };
    run_sequence(&seed, &[Step::Stroke(2, 2)]).unwrap();
}

/// Stroking a filleted line/parabola path. The fillet arc against the
/// parabola is a generated algebraic circle carrier with no native Bezier
/// image; the stroke offsets the path's retained fragments, as a region
/// offset does, instead of requiring native Bezier spans.
#[test]
fn stroke_of_a_generated_fillet_arc_completes() {
    let seed = Seed {
        x: 0,
        y: 0,
        edges: vec![
            Edge {
                family: 0,
                dx: 3,
                dy: 0,
                outward: -1,
            },
            Edge {
                family: 2,
                dx: 3,
                dy: 0,
                outward: 1,
            },
        ],
        weight_numerator: 1,
    };
    run_sequence(&seed, &[Step::Fillet(0, 1), Step::Stroke(1, 0)]).unwrap();
}

/// A round stroke of a chamfered line/arc path. Rebuilding the exported
/// boundary pairs an offset line, cut at irrational parameters, with the
/// join arc it meets. The split shares the junction's representative point
/// between both pieces and keeps the line's source support, so the line/arc
/// kernel proves the incidence structurally and decides the tangency along
/// the exact source direction.
#[test]
fn chamfered_line_arc_stroke_round_trips() {
    let seed = Seed {
        x: 0,
        y: 0,
        edges: vec![
            Edge {
                family: 0,
                dx: 3,
                dy: 0,
                outward: 1,
            },
            Edge {
                family: 1,
                dx: 5,
                dy: 0,
                outward: -1,
            },
        ],
        weight_numerator: 1,
    };
    run_sequence(&seed, &[Step::Chamfer(0, 1), Step::Stroke(1, 0)]).unwrap();
}

/// The two rational quadratic arcs of the original cancellation and coefficient-growth workload.
fn filleted_ellipse_seed() -> Seed {
    Seed {
        x: 3,
        y: 8,
        edges: vec![
            Edge {
                family: 4,
                dx: 6,
                dy: -1,
                outward: -1,
            },
            Edge {
                family: 4,
                dx: 6,
                dy: 0,
                outward: -2,
            },
        ],
        weight_numerator: 2,
    }
}

/// Checks the conic discriminant and the control weights of both authored NURBS sources.
#[test]
fn hard_corner_seeds_retain_their_authored_weights_and_conic_kind() {
    use hypercurve::{CurveGeometry2, RationalQuadraticConicKind};
    let ellipses = seed_path(&filleted_ellipse_seed());
    assert_eq!(ellipses.curves().len(), 2);
    for (curve, twice_area) in ellipses.curves().iter().zip([-6, -12]) {
        let Some(CurveGeometry2::RationalQuadraticBezier(conic)) = curve.geometry() else {
            panic!("expected an authored rational quadratic")
        };
        let [start, middle, end] = conic.weights();
        let (dx, dy) = conic.end().delta_from(conic.start());
        let (cx, cy) = conic.control().delta_from(conic.start());
        assert_eq!(
            Real::diff_of_products(&dx, &cy, &dy, &cx),
            Real::from(twice_area)
        );
        assert_eq!(start, &Real::one());
        assert_eq!(end, &Real::one());
        assert_eq!(middle, &fraction(2, 3));
        assert_eq!(middle * middle - start * end, fraction(-5, 9));
        assert_eq!(
            conic.conic_kind().unwrap(),
            RationalQuadraticConicKind::EllipseLike
        );
    }
    let nurbs = seed_path(&filleted_nurbs_seed());
    assert_eq!(nurbs.curves().len(), 2);
    for curve in nurbs.curves() {
        let Some(CurveGeometry2::Nurbs(spline)) = curve.geometry() else {
            panic!("expected an authored NURBS")
        };
        assert!(spline.weights().eq(&[1, 2, 2, 1].map(Real::from)));
    }
}

/// A bevel stroke of a filleted pair of elliptic arcs (two weight-2/3
/// rational quadratics). The stroke alone completes in about 24 s. After the
/// fillet trims both arcs at algebraic tangency parameters, the
/// stroke's tangent junctions and its join chord/parallel pairs are
/// certified, but regularizing its bands then isolates a selected
/// cusp-semicircle/parallel fiber through a local Sturm sequence that did
/// not finish within fifteen minutes.
#[test]
#[ignore = "open: selected cusp-semicircle/parallel fiber isolation is too slow for fillet-trimmed elliptic arcs"]
fn bevel_stroke_of_a_filleted_ellipse_pair_completes() {
    let seed = filleted_ellipse_seed();
    run_sequence(&seed, &[Step::Fillet(2, 2), Step::Stroke(3, 1)]).unwrap();
}

/// A round stroke of an arc followed by a line. The exported offset line
/// meets the round join arc tangentially; both pieces share the junction's
/// representative point and the line keeps its exact source direction, so
/// the rebuild decides that tangency without a nested-radical zero test.
#[test]
fn arc_line_round_stroke_round_trips() {
    let seed = Seed {
        x: 0,
        y: 0,
        edges: vec![
            Edge {
                family: 1,
                dx: 3,
                dy: 1,
                outward: 1,
            },
            Edge {
                family: 0,
                dx: 4,
                dy: -1,
                outward: 1,
            },
        ],
        weight_numerator: 1,
    };
    run_sequence(&seed, &[Step::Stroke(1, 0)]).unwrap();
}

/// A miter stroke of a cubic/rational-cubic/rational-cubic/arc path. The
/// parallel/parallel intersection projections form rational resultants of
/// degree up to 214; their square-free parts isolate with Bernstein
/// subdivision instead of Sturm sequences, which never finished. The stroke
/// and its boundary round trip complete in about three minutes, mostly
/// forming those resultants and certifying which of their roots are
/// rational.
#[test]
#[ignore = "slow: high-degree parallel/parallel resultants take about three minutes"]
fn mixed_cubic_arc_miter_stroke_completes() {
    let seed = Seed {
        x: -2,
        y: 1,
        edges: vec![
            Edge {
                family: 3,
                dx: 5,
                dy: -4,
                outward: -1,
            },
            Edge {
                family: 5,
                dx: 3,
                dy: 3,
                outward: -1,
            },
            Edge {
                family: 5,
                dx: 7,
                dy: -1,
                outward: 2,
            },
            Edge {
                family: 1,
                dx: 6,
                dy: 5,
                outward: 1,
            },
        ],
        weight_numerator: 5,
    };
    run_sequence(&seed, &[Step::Stroke(3, 2)]).unwrap();
}

/// A bevel stroke of a chamfered NURBS/B-spline/rational-quadratic/cubic
/// path. Rebuilding its exported boundary pairs an algebraic chord with a
/// parallel carrier; `parallel_tangent_cross_sign_on_region_range` refines a
/// recursive projective parameter whose defining sign is evaluated in a
/// recursive quadratic tower through algebraic tensor images and Sturm
/// refinement, which did not finish within fourteen minutes.
#[test]
#[ignore = "open: chord/parallel tangent sign over a recursive quadratic tower is too slow"]
fn chamfered_spline_bevel_stroke_round_trips() {
    let seed = Seed {
        x: 1,
        y: -5,
        edges: vec![
            Edge {
                family: 7,
                dx: 5,
                dy: -3,
                outward: -2,
            },
            Edge {
                family: 6,
                dx: 8,
                dy: -1,
                outward: -1,
            },
            Edge {
                family: 4,
                dx: 3,
                dy: 6,
                outward: 2,
            },
            Edge {
                family: 3,
                dx: 8,
                dy: 4,
                outward: 2,
            },
        ],
        weight_numerator: 2,
    };
    run_sequence(&seed, &[Step::Chamfer(2, 2), Step::Stroke(2, 1)]).unwrap();
}

/// A miter stroke of a filleted rational-cubic/arc path (inner weight 2). The
/// offset spans meet the fillet's tangency at a selected-fiber parameter.
/// Promoting it to a Bezier parameter (endpoint tangents, span fragments,
/// recursive support lines) forms a high-degree bivariate resultant, and its
/// square-free reduction runs a Euclidean GCD over radical coefficients;
/// keeping the selected-fiber form instead moves the cost into repeated
/// local-field refinements. The stroke did not finish within ten minutes.
#[test]
#[ignore = "open: selected-fiber fillet tangency in a high-weight rational stroke is too slow"]
fn miter_stroke_of_a_filleted_heavy_rational_cubic_completes() {
    let seed = Seed {
        x: -1,
        y: 1,
        edges: vec![
            Edge {
                family: 5,
                dx: 8,
                dy: 2,
                outward: 1,
            },
            Edge {
                family: 1,
                dx: 3,
                dy: 5,
                outward: 1,
            },
        ],
        weight_numerator: 6,
    };
    run_sequence(
        &seed,
        &[Step::Reverse, Step::Fillet(3, 2), Step::Stroke(2, 2)],
    )
    .unwrap();
}

/// Reuses the four-piece fixture whose selected cubic chamfer vertex must lie inside the bevel stroke.
fn chamfered_cubic_line_seed() -> Seed {
    Seed {
        x: 0,
        y: 0,
        edges: vec![
            Edge {
                family: 3,
                dx: 4,
                dy: -5,
                outward: -1,
            },
            Edge {
                family: 0,
                dx: 5,
                dy: -4,
                outward: -2,
            },
            Edge {
                family: 5,
                dx: 6,
                dy: 2,
                outward: 2,
            },
            Edge {
                family: 0,
                dx: 4,
                dy: -6,
                outward: 2,
            },
        ],
        weight_numerator: 2,
    }
}

/// A chamfer cut on a cubic is an algebraic vertex; the bevel stroke's
/// boundary beside it contains straight parallel pieces cut at algebraic
/// parameters. Locating that vertex classifies those pieces through their
/// retained rational parallel component instead of declining for want of
/// explicit endpoints.
#[test]
fn bevel_stroke_contains_an_algebraic_chamfer_vertex() {
    let seed = chamfered_cubic_line_seed();
    let path = seed_path(&seed);
    let chamfered = path
        .chamfer_vertex_by_setbacks(
            1,
            fraction(1, 4),
            fraction(1, 4),
            CurveCornerMode2::TrimOnly,
        )
        .unwrap()
        .into_solutions()
        .into_iter()
        .next()
        .expect("the cubic/line vertex admits a setback chamfer");
    let stroke = CurveRegion2::stroke_path(
        &chamfered,
        fraction(2, 4),
        &OffsetCornerStyle2::Bevel,
        OffsetCap::Round,
    )
    .unwrap();
    for vertex in path_vertices(&chamfered) {
        assert_eq!(
            region_location("chamfered stroke", &stroke, &vertex).unwrap(),
            RegionPointLocation::Inside
        );
    }
}

/// The same chamfered bevel stroke through the harness, including its
/// boundary round trip. Rebuilding that boundary runs the recursive
/// chord/parallel incidence system over a recursive quadratic tower and does
/// not finish within minutes.
#[test]
#[ignore = "open: chord/parallel incidence over a recursive quadratic tower is too slow"]
fn chamfered_cubic_line_bevel_stroke_round_trips() {
    run_sequence(
        &chamfered_cubic_line_seed(),
        &[Step::Chamfer(3, 1), Step::Stroke(2, 1)],
    )
    .unwrap();
}

/// A round stroke of a filleted rational-cubic/NURBS/NURBS path (inner weight 5/3).
/// The fillet itself takes about five minutes. The stroke's tangent
/// junctions and join chord/parallel endpoints are certified, but the stroke
/// then did not finish within twenty-five minutes.
#[test]
#[ignore = "open: a filleted heavy NURBS round stroke is too slow"]
fn round_stroke_of_a_filleted_heavy_nurbs_path_completes() {
    let seed = Seed {
        x: 2,
        y: 4,
        edges: vec![
            Edge {
                family: 5,
                dx: 7,
                dy: 6,
                outward: 2,
            },
            Edge {
                family: 7,
                dx: 4,
                dy: 5,
                outward: 2,
            },
            Edge {
                family: 7,
                dx: 3,
                dy: -1,
                outward: -1,
            },
        ],
        weight_numerator: 5,
    };
    run_sequence(&seed, &[Step::Fillet(3, 2), Step::Stroke(3, 0)]).unwrap();
}

/// A bevel stroke of a chamfered quadratic/quadratic/rational-quadratic path
/// (inner weight 1/3). Rebuilding its exported boundary runs the
/// recursive chord/parallel system, whose local candidates are filtered by
/// `parameter_is_in_ordered_range`. A candidate equal to a range endpoint
/// was once compared by refining both recursive projective parameters, and
/// did not finish within forty minutes. Equal local polynomial roots are now
/// ordered by one defining sign, and a range endpoint keeps its proof of
/// equality with the degree-192 eliminant root that the system projects.
/// That proof is a remainder of the eliminant by the local root's degree-6
/// tower relation, computed along the eliminant's Horner sequence.
#[test]
#[ignore = "slow: the chamfered quadratic bevel stroke round trip takes about fifteen seconds"]
fn chamfered_quadratic_bevel_stroke_round_trips() {
    let seed = Seed {
        x: 2,
        y: 5,
        edges: vec![
            Edge {
                family: 2,
                dx: 7,
                dy: 0,
                outward: 2,
            },
            Edge {
                family: 2,
                dx: 4,
                dy: -3,
                outward: -1,
            },
            Edge {
                family: 4,
                dx: 7,
                dy: 6,
                outward: -1,
            },
        ],
        weight_numerator: 1,
    };
    run_sequence(
        &seed,
        &[
            Step::Translate(3, -5),
            Step::Translate(-2, -1),
            Step::Chamfer(2, 3),
            Step::Stroke(3, 1),
        ],
    )
    .unwrap();
}

/// A miter stroke of a chamfered rational-quadratic/NURBS path (inner weight 4/3).
/// Regularizing the stroke's bands pairs a join chord with a parallel; the
/// recursive chord/parallel kernel projects its selected dense system onto
/// the last axis through quotient-ring fiber resultants (Bareiss
/// determinants of integer polynomial matrices), which did not finish
/// within fourteen minutes.
#[test]
#[ignore = "open: recursive chord/parallel dense projection is too slow"]
fn chamfered_rational_nurbs_miter_stroke_completes() {
    let seed = Seed {
        x: 8,
        y: -6,
        edges: vec![
            Edge {
                family: 4,
                dx: 4,
                dy: 4,
                outward: 2,
            },
            Edge {
                family: 7,
                dx: 6,
                dy: 6,
                outward: -1,
            },
        ],
        weight_numerator: 4,
    };
    run_sequence(&seed, &[Step::Chamfer(2, 3), Step::Stroke(2, 2)]).unwrap();
}

/// Query a rectangular trim, then chamfer the original arc/cubic/rational
/// cubic path (inner weight 5/3) and stroke it with bevel joins.
/// A bevel triangle edge overlaps half of a segment band's end
/// cap in reverse; ordering a cap point along that edge must relate two
/// collinear chords with different monotone parameter axes, which once
/// misordered the point and left a dangling cap edge. Band regularization
/// now completes, and rebuilding the stroke region then spends its time in
/// recursive quadratic tower refinement of chord/parallel tangent signs.
#[test]
#[ignore = "open: recursive tower refinement while rebuilding the stroke region"]
fn trim_query_then_chamfered_arc_cubic_bevel_stroke_completes() {
    let seed = Seed {
        x: 0,
        y: 0,
        edges: vec![
            Edge {
                family: 1,
                dx: 8,
                dy: 3,
                outward: -2,
            },
            Edge {
                family: 3,
                dx: 5,
                dy: 6,
                outward: 1,
            },
            Edge {
                family: 5,
                dx: 3,
                dy: 3,
                outward: 1,
            },
        ],
        weight_numerator: 5,
    };
    run_sequence(
        &seed,
        &[
            Step::Trim(4, -4, 13, 8),
            Step::Chamfer(1, 2),
            Step::Stroke(1, 1),
        ],
    )
    .unwrap();
}

/// Checks a round stroke, fillets the original path,
/// then checks a bevel stroke of that fillet. The second stroke proves analytic
/// parallel points equal through recursive quadratic field signs and
/// algebraic tensor images; it did not finish within fourteen minutes.
#[test]
#[ignore = "open: point equality over recursive quadratic fields in a repeated stroke is too slow"]
fn stroke_fillet_stroke_of_a_cubic_arc_path_completes() {
    let seed = Seed {
        x: -6,
        y: -4,
        edges: vec![
            Edge {
                family: 3,
                dx: 8,
                dy: -5,
                outward: -1,
            },
            Edge {
                family: 1,
                dx: 8,
                dy: -5,
                outward: -1,
            },
        ],
        weight_numerator: 5,
    };
    run_sequence(
        &seed,
        &[Step::Stroke(2, 0), Step::Fillet(1, 2), Step::Stroke(2, 1)],
    )
    .unwrap();
}

/// Authored clamped cubic NURBS pair with inner weight two and opposite vertical bows.
fn filleted_nurbs_seed() -> Seed {
    Seed {
        x: -3,
        y: 4,
        edges: vec![
            Edge {
                family: 7,
                dx: 5,
                dy: 3,
                outward: -2,
            },
            Edge {
                family: 7,
                dx: 8,
                dy: -2,
                outward: 1,
            },
        ],
        weight_numerator: 6,
    }
}

/// The seed numerator six gives inner weights two. At t = 1/2 the
/// weighted Bernstein coefficients are proportional to [1, 6, 6, 1],
/// so each chord midpoint moves vertically by 6/7 of its control bow.
/// Check both exact images after native SVG replay under each policy.
#[cfg(feature = "svg")]
#[test]
fn nurbs_fillet_sources_replay_their_weighted_midpoints() {
    use hypercurve::{
        CurveCertainty, SvgError, SvgGeometry2, export_svg_document, import_svg_document,
    };

    for policy in [STRICT, PredicatePolicy::APPROXIMATE_512] {
        let outcome = support::under(&policy, || {
            let path = seed_path(&filleted_nurbs_seed());
            let geometry = SvgGeometry2::new(CurveRegion2::empty(), Vec::new(), vec![path]);
            let document = export_svg_document(&geometry)?;
            let replay = import_svg_document(&document)?;
            assert!(replay.region().is_empty() && replay.wires().is_empty());
            let [path] = replay.paths() else {
                panic!("expected the authored pair in a single stroke");
            };
            let expected = [
                Point2::new(fraction(-1, 2), fraction(53, 14)),
                Point2::new(integer(6), fraction(48, 7)),
            ];
            assert_eq!(path.curves().len(), expected.len());
            for (span, midpoint) in path.curves().iter().zip(expected) {
                assert_eq!(span.family(), hypercurve::CurveFamily2::Nurbs);
                let image = span.point_at(&fraction(1, 2).into()).unwrap();
                assert!(image.coincides_with(&midpoint.into()).unwrap());
            }
            assert_eq!(export_svg_document(&replay)?, document);
            Ok::<_, SvgError>(())
        })
        .unwrap();
        assert_eq!(outcome.certainty, CurveCertainty::Certified);
    }
}

/// A round stroke of a filleted NURBS/NURBS path (inner weight 2). Regularizing
/// the stroke bands isolates the round join's selected-fiber intersections
/// with the neighbouring parallel; the fillet's tangent junction leaves a
/// double root that Bernstein subdivision cannot separate, and the local
/// Sturm fallback did not finish within fourteen minutes.
#[test]
#[ignore = "open: tangent-junction double root in selected cusp-semicircle/parallel isolation"]
fn round_stroke_of_a_filleted_nurbs_pair_completes() {
    let seed = filleted_nurbs_seed();
    run_sequence(&seed, &[Step::Fillet(1, 2), Step::Stroke(1, 0)]).unwrap();
}

/// The two source spans of the original hard stroke fixture are strictly
/// x-increasing. Their generated fillet retains the authored contact chart.
#[test]
fn nurbs_fillet_contacts_reuse_the_exact_authored_inverse() {
    use hypercurve::{
        CurveCertainty, CurveCornerSolutions2, CurveFamily2, CurvePointLocations2, WorkBudget,
        evaluate_with_budget,
    };
    use std::cmp::Ordering;

    let seed = filleted_nurbs_seed();
    let generated = support::under(&STRICT, || {
        let path = seed_path(&seed);
        let solutions = path.fillet_vertex(
            1,
            &CurveFillet2::new(fraction(1, 2)),
            CurveCornerMode2::TrimOnly,
        )?;
        let CurveCornerSolutions2::Unique(filleted) = solutions else {
            panic!("expected the unique independently established trim-only fillet");
        };
        let mut arcs = filleted
            .curves()
            .iter()
            .filter(|curve| curve.family() == CurveFamily2::CircularArc);
        let first = arcs.next().expect("the generated fillet has a circle");
        let last = arcs.next_back().unwrap_or(first);
        Ok::<_, hypercurve::ExactCurveError>((path, [first.start(), last.end()]))
    })
    .unwrap();
    assert_eq!(generated.certainty, CurveCertainty::Certified);
    let (path, contacts) = generated.into_value();

    // Independent rational enclosures of the original selected parameters.
    let bounds = [[987_178_i64, 987_181_i64], [16_792, 16_795]];
    assert_eq!(path.curves().len(), contacts.len());
    for ((source, contact), [lower, upper]) in path.curves().iter().zip(contacts).zip(bounds) {
        let [span] = source.native_bezier_fragments().unwrap() else {
            panic!("this authored NURBS curve has one span");
        };
        assert!(span.has_certified_injective_axis().unwrap());
        for policy in [STRICT, PredicatePolicy::APPROXIMATE_512] {
            let result = evaluate_with_budget(
                policy,
                WorkBudget {
                    refinements: 64,
                    promotions: 0,
                },
                || source.point_locations(&contact),
            );
            assert_eq!(result.usage.promotions, 0);
            let provisional = result.result.expect("reuse the retained inverse proof");
            assert_eq!(provisional.certainty(), CurveCertainty::Certified);
            let CurvePointLocations2::Locations(locations) =
                provisional.certified().unwrap().unwrap()
            else {
                panic!("the contact has a finite inverse on its original span");
            };
            let [location] = locations.as_slice() else {
                panic!("the injective original span has one visit");
            };
            let parameter = location.parameter().unwrap();
            for (bound, order) in [(lower, Ordering::Greater), (upper, Ordering::Less)] {
                let bound = (Real::from(bound) / Real::from(1_000_000)).unwrap();
                assert_eq!(parameter.compare(&bound.into()).unwrap(), order);
            }
            assert!(
                source
                    .point_at(&parameter)
                    .unwrap()
                    .coincides_with(&contact)
                    .unwrap()
            );
        }
    }
}

/// Fillets a vertex, round-strokes the path wider than the fillet radius,
/// rebuilds the stroke from its exported boundary, reverses that boundary,
/// fillets the inner corner left where the inner offsets meet, and erodes
/// the result. Each generation consumes the previous exact output.
fn fillet_stroke_rebuild_reverse_refillet_erode(seed: &Seed) -> Result<(), TestCaseError> {
    let path = seed_path(seed);
    let (start, end) = (path.start(), path.end());
    let filleted = required(
        "fillet",
        crate::support::under(&STRICT, || {
            path.fillet_vertex(
                1,
                &CurveFillet2::new(fraction(1, 4)),
                CurveCornerMode2::TrimOnly,
            )
        }),
    )?
    .into_certified()
    .into_solutions()
    .into_iter()
    .next()
    .ok_or_else(|| TestCaseError::fail("the authored corner admits a fillet"))?;
    same_point("fillet", &filleted.start(), &start)?;
    same_point("fillet", &filleted.end(), &end)?;
    let stroke = required(
        "stroke",
        crate::support::under(&STRICT, || {
            CurveRegion2::stroke_path(
                &filleted,
                fraction(1, 2),
                &OffsetCornerStyle2::Round,
                OffsetCap::Round,
            )
        }),
    )?
    .into_certified();
    for vertex in path_vertices(&filleted) {
        prop_assert_eq!(
            region_location("stroke", &stroke, &vertex)?,
            RegionPointLocation::Inside
        );
    }
    assert_round_trip("stroke", &stroke)?;
    let boundary = required(
        "boundary",
        crate::support::under(&STRICT, || stroke.boundary_paths()),
    )?
    .into_certified();
    let mut reversed = Vec::with_capacity(boundary.len());
    for path in &boundary {
        reversed.push(
            required(
                "reverse",
                crate::support::under(&STRICT, || path.reversed()),
            )?
            .into_certified(),
        );
    }
    let rebuilt = required(
        "reversed boundary",
        crate::support::under(&STRICT, || {
            CurveRegion2::try_from_boundary_paths(&reversed, FillRule::NonZero)
        }),
    )?
    .into_certified();
    let difference = required(
        "reversed boundary",
        crate::support::under(&STRICT, || rebuilt.boolean_region(&stroke, BooleanOp::Xor)),
    )?;
    prop_assert!(
        difference.into_certified().is_empty(),
        "a reversed boundary rebuilt a different set"
    );
    // The fillet radius is smaller than the half-width, so the inner
    // offsets meet at a corner of the boundary. Every other junction is
    // tangent and admits no trimming fillet.
    let [outline] = reversed.as_slice() else {
        return Err(TestCaseError::fail("the stroke has one boundary loop"));
    };
    let mut refilleted = Vec::new();
    for vertex in 1..outline.curves().len() {
        let solutions = required(
            "second fillet",
            crate::support::under(&STRICT, || {
                outline.fillet_vertex(
                    vertex,
                    &CurveFillet2::new(fraction(1, 8)),
                    CurveCornerMode2::TrimOnly,
                )
            }),
        )?
        .into_certified()
        .into_solutions();
        for solution in &solutions {
            same_point("second fillet", &solution.start(), &outline.start())?;
            same_point("second fillet", &solution.end(), &outline.end())?;
        }
        refilleted.extend(solutions);
    }
    let [refilleted] = refilleted.as_slice() else {
        return Err(TestCaseError::fail(
            "exactly the inner corner admits a second fillet",
        ));
    };
    let refilleted = required(
        "refilleted region",
        crate::support::under(&STRICT, || {
            CurveRegion2::try_from_boundary_paths(
                std::slice::from_ref(refilleted),
                FillRule::NonZero,
            )
        }),
    )?
    .into_certified();
    // The inner corner is reflex, so its fillet only adds material.
    let removed = required(
        "refilleted region",
        crate::support::under(&STRICT, || {
            stroke.boolean_region(&refilleted, BooleanOp::Difference)
        }),
    )?;
    prop_assert!(
        removed.into_certified().is_empty(),
        "the second fillet removed material"
    );
    let added = required(
        "refilleted region",
        crate::support::under(&STRICT, || {
            refilleted.boolean_region(&stroke, BooleanOp::Difference)
        }),
    )?;
    prop_assert!(
        !added.into_certified().is_empty(),
        "the second fillet left the corner"
    );
    let eroded = required(
        "erosion",
        crate::support::under(&STRICT, || {
            refilleted.offset(-fraction(1, 16), &OffsetCornerStyle2::Round)
        }),
    )?
    .into_certified();
    prop_assert!(!eroded.is_empty(), "a thin erosion kept material");
    // Both fixtures end at (9, 0) with forward tangent (5, -3). The east
    // ray crosses the untouched round cap at radii 1/2 and 7/16 before
    // and after erosion. The inner-corner edit is remote from that cap.
    for (distance, expected) in [
        (fraction(3, 8), RegionPointLocation::Inside),
        (fraction(7, 16), RegionPointLocation::Boundary),
        (fraction(15, 32), RegionPointLocation::Outside),
    ] {
        let probe = Point2::new(integer(9) + distance, Real::zero()).into();
        prop_assert_eq!(
            region_location("refilleted cap", &refilleted, &probe)?,
            RegionPointLocation::Inside
        );
        prop_assert_eq!(region_location("eroded cap", &eroded, &probe)?, expected);
    }
    let outside = required(
        "erosion",
        crate::support::under(&STRICT, || {
            eroded.boolean_region(&refilleted, BooleanOp::Difference)
        }),
    )?;
    prop_assert!(
        outside.into_certified().is_empty(),
        "the erosion left its region"
    );
    Ok(())
}

/// A filleted line/line corner through round stroke, boundary
/// reconstruction, reversal, a second fillet and erosion.
#[test]
fn round_stroke_boundary_of_a_filleted_line_corner_refillets_and_erodes() {
    fillet_stroke_rebuild_reverse_refillet_erode(&corner_seed(0)).unwrap();
}

/// The arc/line counterpart preserves generated contacts and signed support
/// relations through round stroke, reconstruction, reversal, refillet and erosion.
#[test]
fn round_stroke_boundary_of_a_filleted_arc_corner_refillets_and_erodes() {
    fillet_stroke_rebuild_reverse_refillet_erode(&corner_seed(1)).unwrap();
}

/// A corner whose first edge has the given family, followed by a line.
fn corner_seed(first: u8) -> Seed {
    Seed {
        x: 0,
        y: 0,
        edges: vec![
            Edge {
                family: first,
                dx: 4,
                dy: 3,
                outward: 1,
            },
            Edge {
                family: 0,
                dx: 5,
                dy: -3,
                outward: 1,
            },
        ],
        weight_numerator: 1,
    }
}

/// Clip (0,0) → (4,3) → (9,0) to 2 ≤ x ≤ 7. The cuts are at 1/2 and
/// 3/5 on different lines. Only the two outside ends touch the rectangle.
/// Reverse the retained run and chamfer its interior vertex. The new
/// traversal must still start and finish at the two exact cuts.
#[test]
fn reversed_trim_keeps_both_cuts_through_a_chamfer() {
    let source = seed_path(&corner_seed(0));
    let rectangle = trim_region(2, -1, 5, 5);
    for policy in [STRICT, PredicatePolicy::APPROXIMATE_512] {
        support::under(&policy, || {
            let runs = source.trim_inside_region(&rectangle)?;
            let [run] = runs.as_slice() else {
                panic!("one connected portion of the path");
            };
            let [first, second] = run.fragments() else {
                panic!("one fragment per source edge");
            };
            assert_eq!(
                (first.source_curve_index(), second.source_curve_index()),
                (0, 1)
            );
            let (a, b) = (first.trim_fragment(), second.trim_fragment());
            for (piece, start, end) in [
                (a, fraction(1, 2), Real::one()),
                (b, Real::zero(), fraction(3, 5)),
            ] {
                assert_eq!(piece.span_index(), 0);
                let range = piece.parameter_range()?;
                assert!(range.start().compare(&start.into())?.is_eq());
                assert!(range.end().compare(&end.into())?.is_eq());
            }
            assert_eq!(a.start_boundary_contacts().len(), 1);
            assert!(a.end_boundary_contacts().is_empty());
            assert!(b.start_boundary_contacts().is_empty());
            assert_eq!(b.end_boundary_contacts().len(), 1);
            let joint = point(4, 3).into();
            assert!(a.curve().end().coincides_with(&joint)?);
            assert!(b.curve().start().coincides_with(&joint)?);
            let clipped = CurvePath2::try_new(vec![a.curve().clone(), b.curve().clone()]).unwrap();
            let reversed = clipped.reversed()?;
            let hypercurve::CurveCornerSolutions2::Unique(edited) = reversed
                .chamfer_vertex_by_setbacks(
                    1,
                    fraction(1, 4),
                    fraction(1, 4),
                    CurveCornerMode2::TrimOnly,
                )?
            else {
                panic!("one chamfer across the retained lines");
            };
            assert_eq!(edited.curves().len(), 3);
            let right = Point2::new(integer(7), fraction(6, 5)).into();
            let left = Point2::new(integer(2), fraction(3, 2)).into();
            assert!(edited.start().coincides_with(&right)?);
            assert!(edited.end().coincides_with(&left)?);
            Ok::<_, hypercurve::ExactCurveError>(())
        })
        .unwrap()
        .into_certified();
    }
}

/// Stop between the exact fillet and its bevel stroke without needing a
/// concurrent worker. The stroke must report the denied offset internally,
/// and the caller must receive cancellation before any region can escape.
#[test]
fn cancellation_between_fillet_and_bevel_stroke() {
    use hypercurve::{
        CancellationToken, CurveOperation2, ExactCurveError, UncertaintyReason, WorkBudget,
        WorkKind, evaluate_with_cancellable_budget,
    };
    let path = seed_path(&filleted_ellipse_seed());
    let fillet = path
        .fillet_vertex(
            1,
            &CurveFillet2::new(fraction(1, 2)),
            CurveCornerMode2::TrimOnly,
        )
        .unwrap()
        .into_solutions()
        .into_iter()
        .next()
        .unwrap();
    assert_eq!(fillet.curves().len(), 3);
    let token = CancellationToken::new();
    let stopped = evaluate_with_cancellable_budget(STRICT, WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        let error = CurveRegion2::stroke_path(
            &fillet,
            fraction(3, 4),
            &OffsetCornerStyle2::Bevel,
            OffsetCap::Round,
        )
        .unwrap_err();
        assert!(matches!(error, ExactCurveError::Blocked(blocker)
            if blocker.operation() == CurveOperation2::Offset
            && blocker.reason() == UncertaintyReason::BudgetExhausted));
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(stopped.usage, hypercurve::WorkUsage::default());
    same_point("start after cancellation", &fillet.start(), &path.start()).unwrap();
    same_point("end after cancellation", &fillet.end(), &path.end()).unwrap();
}

/// Interrupt the bevel stroke of the filleted elliptic arcs on a worker.
/// During band regularization, tensor products, pseudo-quotient matrices
/// and Bareiss determinants can spend minutes on a single sign. Their
/// cancellation polls run between steps even when no unit is charged.
/// Bound the wait for a reply, then join the worker to check cleanup.
#[cfg(not(all(
    target_arch = "wasm32",
    target_os = "wasi",
    target_env = "p1",
    not(target_feature = "atomics")
)))]
#[test]
fn cancellation_stops_the_stalled_filleted_ellipse_bevel_stroke() {
    use std::sync::mpsc;
    use std::time::{Duration, Instant};

    let token = hypercurve::CancellationToken::new();
    let (sender, receiver) = mpsc::channel();
    let worker = {
        let token = token.clone();
        std::thread::Builder::new()
            .stack_size(256 << 20)
            .spawn(move || {
                let seed = filleted_ellipse_seed();
                let outcome = hypercurve::evaluate_with_cancellable_budget(
                    STRICT,
                    hypercurve::WorkBudget::UNLIMITED,
                    &token,
                    || run_sequence(&seed, &[Step::Fillet(2, 2), Step::Stroke(3, 1)]).is_ok(),
                );
                let _ = sender.send((
                    outcome.result.map(|value| value.into_unverified()),
                    Instant::now(),
                ));
            })
            .unwrap()
    };
    // Release replies take well under a second. Without checkpoints in those
    // loops the same request took 21 s at this point, and never returned
    // within twenty minutes when issued after one minute.
    let bound = Duration::from_secs(if cfg!(debug_assertions) { 60 } else { 10 });
    std::thread::sleep(Duration::from_secs(3));
    let cancelled = Instant::now();
    token.cancel();
    let (result, finished) = receiver
        .recv_timeout(bound)
        .expect("the stroke did not observe cancellation within its bound");
    worker.join().expect("stroke worker failed during cleanup");
    eprintln!(
        "cancellation latency {:?}",
        finished.saturating_duration_since(cancelled)
    );
    assert_eq!(
        result.unwrap_err().kind(),
        hypercurve::WorkKind::Cancellation
    );
}

/// A coefficient bit limit stops the same stalled stroke deterministically:
/// its dense two-radical signs build Bareiss and tensor coefficients of
/// thousands of bits, and the first one above 1,024 bits fails the scope with
/// `CoefficientGrowth` instead of being used.
#[test]
fn coefficient_bit_limit_stops_the_stalled_filleted_ellipse_bevel_stroke() {
    let seed = filleted_ellipse_seed();
    let outcome = hypersolve::work_budget::with_coefficient_bit_limit(1024, || {
        hypercurve::evaluate_under(STRICT, || {
            run_sequence(&seed, &[Step::Fillet(2, 2), Step::Stroke(3, 1)]).is_ok()
        })
    });
    let exceeded = outcome.result.unwrap_err();
    assert_eq!(exceeded.kind(), hypercurve::WorkKind::CoefficientGrowth);
    assert_eq!(exceeded.limit(), 1024);
    assert!(exceeded.requested() > 1024);
}

/// Constructs the authored pair and its unique trim-only radius-1/2 fillet under the requested policy.
#[cfg(feature = "svg")]
fn nurbs_replay_paths(requested_policy: PredicatePolicy) -> (CurvePath2, CurvePath2) {
    use hypercurve::{CurveCertainty, CurveCornerSolutions2};
    let constructed = support::under(&requested_policy, || {
        let path = seed_path(&filleted_nurbs_seed());
        let CurveCornerSolutions2::Unique(fillet) = path.fillet_vertex(
            1,
            &CurveFillet2::new(fraction(1, 2)),
            CurveCornerMode2::TrimOnly,
        )?
        else {
            panic!("one independently proved exact fillet");
        };
        Ok::<_, hypercurve::ExactCurveError>((path, fillet))
    })
    .unwrap();
    assert_eq!(constructed.certainty, CurveCertainty::Certified);
    constructed.into_value()
}

/// Recovers both fillet contacts on the two authored NURBS, within the original rational
/// isolators and with no algebraic promotion under either requested policy.
#[cfg(feature = "svg")]
fn verify_replayed_nurbs_contacts(path: &CurvePath2, contacts: [CurvePoint2; 2]) {
    use hypercurve::{CurveCertainty, CurvePointLocations2, WorkBudget, evaluate_with_budget};
    use std::cmp::Ordering;
    let [previous, next] = path.curves() else {
        panic!("expected both authored NURBS spans")
    };
    assert_eq!(previous.family(), hypercurve::CurveFamily2::Nurbs);
    assert_eq!(next.family(), hypercurve::CurveFamily2::Nurbs);
    let bounds = [[987_178_i64, 987_181_i64], [16_792, 16_795]];
    for ((source, contact), [lower, upper]) in
        [previous, next].into_iter().zip(contacts).zip(bounds)
    {
        for policy in [STRICT, PredicatePolicy::APPROXIMATE_512] {
            let result = evaluate_with_budget(
                policy,
                WorkBudget {
                    refinements: 64,
                    promotions: 0,
                },
                || source.point_locations(&contact),
            );
            assert_eq!(result.usage.promotions, 0);
            let value = result.result.expect("replayed retained contact inverse");
            assert_eq!(value.certainty(), CurveCertainty::Certified);
            let CurvePointLocations2::Locations(locations) = value.certified().unwrap().unwrap()
            else {
                panic!("an injective authored source has a finite replayed contact");
            };
            let [location] = locations.as_slice() else {
                panic!("exactly one authored inverse");
            };
            let parameter = location.parameter().unwrap();
            for (bound, order) in [(lower, Ordering::Greater), (upper, Ordering::Less)] {
                let bound = (Real::from(bound) / Real::from(1_000_000)).unwrap();
                assert_eq!(parameter.compare(&bound.into()).unwrap(), order);
            }
            assert!(
                source
                    .point_at(&parameter)
                    .unwrap()
                    .coincides_with(&contact)
                    .unwrap()
            );
        }
    }
}

/// A path missing the outgoing span cannot establish the inverse of its contact.
#[cfg(feature = "svg")]
#[test]
#[should_panic(expected = "expected both authored NURBS spans")]
fn fillet_contact_replay_rejects_a_missing_authored_span() {
    let path = seed_path(&filleted_nurbs_seed());
    let first = &path.curves()[0];
    let parameter = (Real::from(987_180) / Real::from(1_000_000)).unwrap();
    let contact = first.point_at(&parameter.into()).unwrap();
    let truncated = CurvePath2::try_new(vec![first.clone()]).unwrap();
    verify_replayed_nurbs_contacts(&truncated, [contact, path.end()]);
}

/// Replays both generated NURBS trims, including a reversed source chart,
/// before recovering their contacts on the authored spans in a fresh process.
#[cfg(feature = "svg")]
#[test]
fn generated_nurbs_rational_trims_replay_before_exact_inverse_location() {
    use hypercurve::{CurveCertainty, SvgGeometry2, export_svg_document, import_svg_document};
    let verify = |text: &str| {
        let imported = support::under(&STRICT, || import_svg_document(text))
            .expect("replay the retained authored and generated paths");
        assert_eq!(imported.certainty, CurveCertainty::Certified);
        let replayed = imported.into_value();
        let [path, previous, next_reversed] = replayed.paths() else {
            panic!("replay the original path and both generated trims");
        };
        let [previous] = previous.curves() else {
            panic!("one previous trim");
        };
        let [next_reversed] = next_reversed.curves() else {
            panic!("one reversed next trim");
        };
        assert!(previous.start().coincides_with(&path.start()).unwrap());
        assert!(next_reversed.start().coincides_with(&path.end()).unwrap());
        let contacts = [previous.end(), next_reversed.end()];
        verify_replayed_nurbs_contacts(path, contacts);
        assert_eq!(export_svg_document(&replayed).unwrap(), text);
    };
    if let Some(path) = std::env::var_os("HYPERCURVE_SELECTED_RATIONAL_NURBS_REPLAY_INPUT") {
        verify(&std::fs::read_to_string(path).unwrap());
        return;
    }
    replay::in_fresh_process(
        "generated_nurbs_rational_trims_replay_before_exact_inverse_location",
        || {
            let (path, fillet) = nurbs_replay_paths(STRICT);
            let first = fillet.curves().first().unwrap().clone();
            let last = fillet.curves().last().unwrap().reversed().unwrap();
            let previous = CurvePath2::try_new(vec![first]).unwrap();
            let next_reversed = CurvePath2::try_new(vec![last]).unwrap();
            let geometry = SvgGeometry2::new(
                CurveRegion2::empty(),
                Vec::new(),
                vec![path, previous, next_reversed],
            );
            export_svg_document(&geometry)
                .expect("native export of the exact generated rational trims")
        },
        verify,
    );
}

/// Rechecks the strict native fillet, both inverse locations and hidden native paths after replay.
#[cfg(feature = "svg")]
#[test]
fn generated_nurbs_fillet_replays_before_exact_inverse_location() {
    generated_nurbs_fillet_replay_under(
        STRICT,
        "generated_nurbs_fillet_replays_before_exact_inverse_location",
        "CSGRS_NATIVE_NURBS_REPLAY_FILE",
        "CSGRS_NATIVE_NURBS_REPLAY_CHILD",
    );
}

/// Requires certified geometry when the parent and receiver request the approximate policy.
#[cfg(feature = "svg")]
#[test]
fn generated_nurbs_fillet_replays_under_requested_approximate_policy() {
    generated_nurbs_fillet_replay_under(
        PredicatePolicy::APPROXIMATE_512,
        "generated_nurbs_fillet_replays_under_requested_approximate_policy",
        "CSGRS_APPROXIMATE_NURBS_REPLAY_FILE",
        "CSGRS_APPROXIMATE_NURBS_REPLAY_CHILD",
    );
}

/// Streams normal replays and preserves explicit file capture and direct receiver modes.
#[cfg(feature = "svg")]
fn generated_nurbs_fillet_replay_under(
    requested_policy: PredicatePolicy,
    replay_test: &str,
    file_key: &str,
    child_key: &str,
) {
    use hypercurve::{
        CurveCertainty, CurveFamily2, SvgGeometry2, export_svg_document, import_svg_document,
    };
    let verify = |text: &str| {
        let imported = support::under(&requested_policy, || import_svg_document(text))
            .expect("replay the retained authored and generated paths");
        assert_eq!(imported.certainty, CurveCertainty::Certified);
        let replayed = imported.into_value();
        let [path, fillet] = replayed.paths() else {
            panic!("replay authored path and generated fillet");
        };
        let mut arcs = fillet
            .curves()
            .iter()
            .filter(|arc| arc.family() == CurveFamily2::CircularArc);
        let first = arcs.next().expect("the replayed fillet retains a circle");
        let last = arcs.next_back().unwrap_or(first);
        let contacts = [first.start(), last.end()];
        eprintln!("REPLAYED_PATHS");
        verify_replayed_nurbs_contacts(path, contacts);
        eprintln!("REPLAYED_INVERSES");
        assert_eq!(export_svg_document(&replayed).unwrap(), text);
        eprintln!("REPLAYED_BYTES");
        let mut native_count = 0;
        for suffix in text.split(" data-hypercurve-path=\"").skip(1) {
            let extension = suffix.split('"').next().unwrap();
            let hidden = format!(
                r#"<svg><path visibility="hidden" data-hypercurve-path="{extension}" d="X"/></svg>"#
            );
            let selected = support::under(&requested_policy, || import_svg_document(&hidden))
                .expect("validate generated native path before hidden selection");
            assert_eq!(selected.certainty, CurveCertainty::Certified);
            assert!(selected.into_value().is_empty());
            native_count += 1;
        }
        assert_eq!(native_count, 2);
        eprintln!("VALIDATED_HIDDEN_NATIVE_PATHS");
    };
    let supplied = std::env::var_os(file_key);
    if std::env::var_os(child_key).is_some() {
        let file = supplied.map(std::path::PathBuf::from).unwrap_or_else(|| {
            std::env::temp_dir().join(format!(
                "hypercurve-{replay_test}-{}.svg",
                std::process::id()
            ))
        });
        verify(&std::fs::read_to_string(file).unwrap());
        return;
    }
    replay::in_fresh_process(
        replay_test,
        || {
            let (path, fillet) = nurbs_replay_paths(requested_policy);
            eprintln!("GENERATED_FILLET");
            let geometry = SvgGeometry2::new(CurveRegion2::empty(), Vec::new(), vec![path, fillet]);
            let text = export_svg_document(&geometry).expect("native export of exact NURBS fillet");
            if let Some(file) = supplied {
                std::fs::write(file, &text).unwrap();
            }
            eprintln!("EXPORTED_PATHS");
            text
        },
        verify,
    );
}
