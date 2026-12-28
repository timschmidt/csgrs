//! Historical binary-coordinate fixtures for distance and contact.
//!
//! The ring walk compares the supplied straight edges exhaustively,
//! including holes. It knows nothing about curve sources or regularized
//! unions. Native segment metrics keep exact binary inputs through
//! minimization. Only the final fixture magnitude is rounded. Infinity
//! for a missing pair and false for a nonfinite intersection input are
//! test conventions. Production uses the fallible native queries.

use crate::geometry::{Coord, MultiPolygon, RuleGeometryProvenance, SourceGridFacts};
use crate::{PREDICATE_POLICY, Scalar};
use hypercurve::{LineSeg2, Segment2};
use hyperlimit::{CircleSegmentRelation, Point2, SegmentIntersection, classify_circle_segment2};

/// Lift both coordinates as exact dyadics. Grid metadata never rescales
/// a binary input. A nonfinite component prevents construction.
fn lift_coord(coord: Coord<f64>, provenance: RuleGeometryProvenance) -> Option<Point2> {
    Some(Point2::new(
        provenance.lift_f64(coord.x)?,
        provenance.lift_f64(coord.y)?,
    ))
}

/// Test a closed distance limit independently of the segment metric.
/// For disjoint planar spans a closest pair includes an endpoint.
/// A failed lift, invalid radius, refused sign or shared denial yields `None`. A
/// decided endpoint hit suffices despite another undecided endpoint.
fn segment_segments_within_threshold_with_grid(
    a_start: Coord<f64>,
    a_end: Coord<f64>,
    b_start: Coord<f64>,
    b_end: Coord<f64>,
    threshold: &Scalar,
    grid: SourceGridFacts,
) -> Option<bool> {
    let provenance = RuleGeometryProvenance::new("exact-clearance-threshold", grid);
    let a = lift_coord(a_start, provenance)?;
    let b = lift_coord(a_end, provenance)?;
    let c = lift_coord(b_start, provenance)?;
    let d = lift_coord(b_end, provenance)?;
    if super::compare_metrics(threshold, &Scalar::zero())
        .ok()?
        .is_lt()
    {
        return Some(false);
    }
    let result = crate::operations::evaluate("fixture-clearance", None, || {
        let unresolved =
            || crate::operations::failure("fixture-clearance", None, "undecided contact");
        let contact = hyperlimit::classify_segment_intersection(&a, &b, &c, &d, PREDICATE_POLICY)
            .value()
            .ok_or_else(unresolved)?;
        if !matches!(contact, SegmentIntersection::Disjoint) {
            return Ok(true);
        }
        let squared = threshold * threshold;
        crate::checks::measurements::any_match(
            [(&a, &c, &d), (&b, &c, &d), (&c, &a, &b), (&d, &a, &b)],
            |(point, start, end)| {
                classify_circle_segment2(point, &squared, start, end, PREDICATE_POLICY)
                    .map_err(|err| crate::operations::failure("fixture-clearance", None, err))?
                    .value()
                    .map(|relation| relation != CircleSegmentRelation::Disjoint)
                    .ok_or_else(unresolved)
            },
        )
    });
    result.ok()
}

/// Convert a finite vertex for native point or segment measurements.
fn vertex(coord: Coord<f64>, provenance: RuleGeometryProvenance) -> Option<hypercurve::Point2> {
    let point = lift_coord(coord, provenance)?;
    Some(hypercurve::Point2::new(point.x, point.y))
}

/// Retain coincident endpoints. The metric contract treats a zero-length
/// unchecked line as a singleton and never divides by its squared length.
fn line(
    start: Coord<f64>,
    end: Coord<f64>,
    provenance: RuleGeometryProvenance,
) -> Option<Segment2> {
    Some(Segment2::Line(LineSeg2::new_unchecked(
        vertex(start, provenance)?,
        vertex(end, provenance)?,
    )))
}

/// Evaluate the exact squared metric under STRICT and round only its root.
/// Empty inputs and overflow use infinity. A failed proof fails the test.
fn magnitude(measure: impl FnOnce() -> Option<Scalar>) -> f64 {
    crate::operations::evaluate("fixture-distance", None, || {
        Ok(measure()
            .and_then(|d| {
                d.sqrt()
                    .expect("nonnegative squared distance")
                    .to_f64_lossy()
            })
            .unwrap_or(f64::INFINITY))
    })
    .expect("strict fixture metric")
}

/// Enumerate every finite edge of every supplied ring without inferring
/// closure, material ownership or hidden seams from the drawing.
fn edges(
    polygons: &MultiPolygon<f64>,
    grid: SourceGridFacts,
) -> impl Iterator<Item = Segment2> + '_ {
    let provenance = RuleGeometryProvenance::new("fixture-ring", grid);
    polygons
        .0
        .iter()
        .flat_map(|polygon| std::iter::once(polygon.exterior()).chain(polygon.interiors()))
        .flat_map(|ring| ring.0.windows(2))
        .filter_map(move |pair| line(pair[0], pair[1], provenance))
}

/// Use the primitive binary input convention for both sets of rings.
fn polygon_boundary_distance(left: &MultiPolygon<f64>, right: &MultiPolygon<f64>) -> f64 {
    polygon_boundary_distance_with_grid(left, right, SourceGridFacts::PRIMITIVE_FLOAT_EDGE)
}

/// Select the smallest squared distance over the Cartesian product of
/// supplied edges before rounding. An empty product yields infinity.
fn polygon_boundary_distance_with_grid(
    left: &MultiPolygon<f64>,
    right: &MultiPolygon<f64>,
    grid: SourceGridFacts,
) -> f64 {
    magnitude(|| {
        let right = edges(right, grid).collect::<Vec<_>>();
        let pairs = edges(left, grid).flat_map(|a| {
            right.iter().map(move |b| {
                Ok(Some((
                    (),
                    a.distance_squared(b).expect("finite segment pair"),
                )))
            })
        });
        super::minimum_metric(pairs)
            .expect("ordered finite gaps")
            .map(|(_, d)| d)
    })
}

/// Measure a pair of closed dyadic spans, including crossings and overlaps.
fn segment_distance(
    a_start: Coord<f64>,
    a_end: Coord<f64>,
    b_start: Coord<f64>,
    b_end: Coord<f64>,
) -> f64 {
    let provenance =
        RuleGeometryProvenance::new("fixture-segment", SourceGridFacts::PRIMITIVE_FLOAT_EDGE);
    magnitude(|| {
        let a = line(a_start, a_end, provenance)?;
        let b = line(b_start, b_end, provenance)?;
        Some(a.distance_squared(&b).expect("finite segment pair"))
    })
}

/// Let native projection choose the foot, an endpoint or the singleton
/// before any rounding of lengths or coordinates.
fn point_segment_distance(point: Coord<f64>, start: Coord<f64>, end: Coord<f64>) -> f64 {
    let provenance =
        RuleGeometryProvenance::new("fixture-foot", SourceGridFacts::PRIMITIVE_FLOAT_EDGE);
    magnitude(|| {
        let segment = line(start, end, provenance)?;
        let point = vertex(point, provenance)?;
        Some(
            segment
                .point_distance_squared(&point)
                .expect("finite point and segment"),
        )
    })
}

/// Use the strict intersection predicate at zero reach. The legacy
/// Boolean rejects nonfinite input. A refused finite proof fails the test.
fn segments_intersect(a: Coord<f64>, b: Coord<f64>, c: Coord<f64>, d: Coord<f64>) -> bool {
    if [a, b, c, d]
        .iter()
        .any(|p| !p.x.is_finite() || !p.y.is_finite())
    {
        return false;
    }
    segment_segments_within_threshold_with_grid(
        a,
        b,
        c,
        d,
        &Scalar::zero(),
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
    .expect("decided finite intersection")
}

/// Historical sentinels, exact closed contacts and projection extremes.
mod tests {
    use crate::geometry::{Coord, LineString, MultiPolygon, Polygon};

    use crate::geometry::{SourceGridFacts, SourceUnit};

    use super::{
        point_segment_distance, polygon_boundary_distance, polygon_boundary_distance_with_grid,
        segment_distance, segment_segments_within_threshold_with_grid, segments_intersect,
    };

    use super::super::square;

    /// A shared endpoint has zero separation on closed spans.
    #[test]
    fn segment_distance_reports_zero_for_endpoint_touch() {
        let left = [Coord { x: 0.0, y: 0.0 }, Coord { x: 2.0, y: 0.0 }];
        let right = [Coord { x: 2.0, y: 0.0 }, Coord { x: 2.0, y: 2.0 }];

        assert_eq!(segment_distance(left[0], left[1], right[0], right[1]), 0.0);
    }

    /// Unit vertical separation remains the minimum along parallel segments.
    #[test]
    fn segment_distance_is_expected_for_parallel_lines() {
        let left = [Coord { x: 0.0, y: 0.0 }, Coord { x: 2.0, y: 0.0 }];
        let right = [Coord { x: 0.0, y: 1.0 }, Coord { x: 2.0, y: 1.0 }];

        assert!((segment_distance(left[0], left[1], right[0], right[1]) - 1.0).abs() < 1.0e-9);
    }

    /// The perpendicular foot lies strictly between the endpoints.
    #[test]
    fn point_segment_distance_uses_projection_for_internal_foot() {
        let point = Coord { x: 1.0, y: 1.0 };
        let start = Coord { x: 0.0, y: 0.0 };
        let end = Coord { x: 2.0, y: 0.0 };

        assert!((point_segment_distance(point, start, end) - 1.0).abs() < 1.0e-12);
    }

    /// A singleton segment measures the distance to its one endpoint.
    #[test]
    fn point_segment_distance_falls_back_to_endpoint_for_degenerate_segment() {
        let point = Coord { x: 1.0, y: 2.0 };
        let endpoint = Coord { x: 3.0, y: 4.0 };

        assert_eq!(
            point_segment_distance(point, endpoint, endpoint),
            ((-2.0f64).powi(2) + (-2.0f64).powi(2)).sqrt()
        );
    }

    /// An endpoint still lies on a span whose squared length underflows in binary64.
    #[test]
    fn point_segment_distance_keeps_tiny_nonzero_segment_distinct_from_point() {
        let point = Coord {
            x: 1.0e-200,
            y: 0.0,
        };
        let start = Coord { x: 0.0, y: 0.0 };
        let end = Coord {
            x: 1.0e-200,
            y: 0.0,
        };

        assert_eq!(point_segment_distance(point, start, end), 0.0);
    }

    /// Distinguish overlapping and separated collinear intervals.
    #[test]
    fn segments_intersect_uses_exact_closed_segment_topology() {
        assert!(segments_intersect(
            Coord { x: 0.0, y: 0.0 },
            Coord { x: 2.0, y: 0.0 },
            Coord { x: 1.0, y: 0.0 },
            Coord { x: 3.0, y: 0.0 }
        ));
        assert!(!segments_intersect(
            Coord { x: 0.0, y: 0.0 },
            Coord { x: 2.0, y: 0.0 },
            Coord { x: 3.0, y: 0.0 },
            Coord { x: 4.0, y: 0.0 }
        ));
    }

    /// Adjacent unit squares share an edge.
    #[test]
    fn polygon_boundary_distance_reports_touching_polygons_as_zero() {
        let left = MultiPolygon(vec![square(0.0, 0.0, 1.0)]);
        let right = MultiPolygon(vec![square(1.0, 0.0, 1.0)]);

        assert_eq!(polygon_boundary_distance(&left, &right), 0.0);
    }

    /// Gerber grid metadata preserves the shared edge of the supplied binary coordinates.
    #[test]
    fn polygon_boundary_distance_accepts_retained_source_grid_provenance() {
        let left = MultiPolygon(vec![square(0.0, 0.0, 1.0)]);
        let right = MultiPolygon(vec![square(1.0, 0.0, 1.0)]);
        let grid = SourceGridFacts::source_grid(SourceUnit::Gerber, 1_000_000);

        assert_eq!(
            polygon_boundary_distance_with_grid(&left, &right, grid),
            0.0
        );
    }

    /// Subtract the unit side from the three-unit vertical spacing.
    #[test]
    fn polygon_boundary_distance_reports_separated_polygons_by_expected_gap() {
        let left = MultiPolygon(vec![square(0.0, 0.0, 1.0)]);
        let right = MultiPolygon(vec![square(0.0, 3.0, 1.0)]);

        assert_eq!(polygon_boundary_distance(&left, &right), 2.0);
    }

    /// The inner square coincides with the hole boundary even with matching ring winding.
    #[test]
    fn polygon_boundary_distance_considers_hole_boundaries() {
        let outer = LineString(vec![
            Coord { x: 0.0, y: 0.0 },
            Coord { x: 4.0, y: 0.0 },
            Coord { x: 4.0, y: 4.0 },
            Coord { x: 0.0, y: 4.0 },
            Coord { x: 0.0, y: 0.0 },
        ]);
        let hole = LineString(vec![
            Coord { x: 1.5, y: 1.5 },
            Coord { x: 2.5, y: 1.5 },
            Coord { x: 2.5, y: 2.5 },
            Coord { x: 1.5, y: 2.5 },
            Coord { x: 1.5, y: 1.5 },
        ]);
        let with_hole = Polygon::new(outer, vec![hole]);
        let point_polygon = MultiPolygon(vec![with_hole]);

        let touch_hole = MultiPolygon(vec![Polygon::new(
            LineString(vec![
                Coord { x: 1.5, y: 1.5 },
                Coord { x: 2.5, y: 1.5 },
                Coord { x: 2.5, y: 2.5 },
                Coord { x: 1.5, y: 2.5 },
                Coord { x: 1.5, y: 1.5 },
            ]),
            Vec::new(),
        )]);

        assert_eq!(polygon_boundary_distance(&point_polygon, &touch_hole), 0.0);
    }

    /// An empty ring set retains the historical positive infinity sentinel.
    #[test]
    fn polygon_boundary_distance_of_empty_geometry_is_infinite() {
        let left = MultiPolygon(vec![]);
        let right = MultiPolygon(vec![square(0.0, 0.0, 1.0)]);

        assert!(polygon_boundary_distance(&left, &right).is_infinite());
    }

    /// A positive-length common interval gives zero distance.
    #[test]
    fn segment_distance_reports_zero_for_overlapping_collinear_segments() {
        let left = [Coord { x: 0.0, y: 0.0 }, Coord { x: 3.0, y: 0.0 }];
        let right = [Coord { x: 1.0, y: 0.0 }, Coord { x: 5.0, y: 0.0 }];

        assert_eq!(segment_distance(left[0], left[1], right[0], right[1]), 0.0);
    }

    /// A shared endpoint counts as a closed intersection.
    #[test]
    fn segments_intersect_treats_touching_endpoints_as_intersection() {
        let left = [Coord { x: 0.0, y: 0.0 }, Coord { x: 2.0, y: 2.0 }];
        let right = [Coord { x: 2.0, y: 2.0 }, Coord { x: 4.0, y: 0.0 }];

        assert!(segments_intersect(left[0], left[1], right[0], right[1]));
    }

    /// A hole on either side leaves the common exterior distance unchanged.
    #[test]
    fn polygon_boundary_distance_is_symmetric_for_hole_and_outer_inputs() {
        let outer = square(0.0, 0.0, 2.0);
        let inner = square(0.25, 0.25, 0.5);
        let with_hole = MultiPolygon(vec![Polygon::new(
            outer.exterior().clone(),
            vec![inner.exterior().clone()],
        )]);

        let outer_multi = MultiPolygon(vec![outer.clone()]);
        assert_eq!(
            polygon_boundary_distance(&outer_multi, &with_hole),
            polygon_boundary_distance(&with_hole, &MultiPolygon(vec![outer]))
        );
    }

    /// The historical distance adapter maps a NaN endpoint to infinity.
    #[test]
    fn segment_distance_with_non_finite_endpoints_is_infinite() {
        let left = [
            Coord {
                x: f64::NAN,
                y: 0.0,
            },
            Coord { x: 1.0, y: 0.0 },
        ];
        let right = [Coord { x: 0.0, y: 0.0 }, Coord { x: 1.0, y: 1.0 }];

        assert!(segment_distance(left[0], left[1], right[0], right[1]).is_infinite());
    }

    /// An infinite x coordinate leaves no available projected segment.
    #[test]
    fn point_segment_distance_with_non_finite_endpoint_is_infinite() {
        assert!(
            point_segment_distance(
                Coord { x: 0.0, y: 0.0 },
                Coord {
                    x: f64::INFINITY,
                    y: 1.0
                },
                Coord { x: 1.0, y: 1.0 }
            )
            .is_infinite()
        );
    }

    /// The historical Boolean adapter rejects segments with NaN coordinates.
    #[test]
    fn segments_intersect_with_non_finite_inputs_returns_false() {
        assert!(!segments_intersect(
            Coord {
                x: f64::NAN,
                y: 0.0
            },
            Coord { x: 1.0, y: 1.0 },
            Coord { x: 0.0, y: 1.0 },
            Coord { x: 1.0, y: 0.0 }
        ));
    }

    /// A gap below the former tolerance remains strictly positive.
    #[test]
    fn segment_distance_does_not_zero_parallel_traces_inside_old_epsilon() {
        let left = [Coord { x: 0.0, y: 0.0 }, Coord { x: 1.0, y: 0.0 }];
        let right = [Coord { x: 0.0, y: 5.0e-13 }, Coord { x: 1.0, y: 5.0e-13 }];

        let measured = segment_distance(left[0], left[1], right[0], right[1]);
        assert!(measured > 0.0);
        assert!((measured - 5.0e-13).abs() <= f64::EPSILON);
    }

    /// A gap of two to the minus forty meets its exact limit but exceeds its predecessor.
    #[test]
    fn segment_threshold_predicate_certifies_exact_dyadic_boundary() {
        let gap = 2.0_f64.powi(-40);
        let left = [Coord { x: 0.0, y: 0.0 }, Coord { x: 1.0, y: 0.0 }];
        let right = [Coord { x: 0.0, y: gap }, Coord { x: 1.0, y: gap }];
        let threshold = crate::Scalar::try_from(gap).expect("finite dyadic threshold");
        let below = crate::Scalar::try_from(gap.next_down()).expect("finite dyadic threshold");

        assert_eq!(
            segment_segments_within_threshold_with_grid(
                left[0],
                left[1],
                right[0],
                right[1],
                &threshold,
                SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
            ),
            Some(true)
        );
        assert_eq!(
            segment_segments_within_threshold_with_grid(
                left[0],
                left[1],
                right[0],
                right[1],
                &below,
                SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
            ),
            Some(false)
        );
    }

    /// Shallow segments meeting at their midpoints have zero distance.
    #[test]
    fn segment_distance_still_zeroes_tiny_exact_crossing() {
        let left = [Coord { x: 0.0, y: 0.0 }, Coord { x: 1.0, y: 1.0e-13 }];
        let right = [Coord { x: 0.0, y: 1.0e-13 }, Coord { x: 1.0, y: 0.0 }];

        assert_eq!(segment_distance(left[0], left[1], right[0], right[1]), 0.0);
    }

    /// A polygon with no finite edges leaves no pair to measure.
    #[test]
    fn polygon_boundary_distance_skips_invalid_coordinates_as_no_geometry_overlap() {
        let invalid = Polygon::new(
            LineString(vec![
                Coord {
                    x: f64::NAN,
                    y: 0.0,
                },
                Coord {
                    x: f64::NAN,
                    y: 1.0,
                },
                Coord {
                    x: f64::NAN,
                    y: 1.0,
                },
                Coord {
                    x: f64::NAN,
                    y: 0.0,
                },
            ]),
            Vec::new(),
        );

        assert!(
            polygon_boundary_distance(
                &MultiPolygon(vec![invalid]),
                &MultiPolygon(vec![square(0.0, 0.0, 1.0)])
            )
            .is_infinite()
        );
    }

    /// A crossing does not put two closed segments at negative distance.
    #[test]
    fn crossing_rejects_negative_threshold() {
        let a = Coord { x: 0., y: 0. };
        let b = Coord { x: 2., y: 2. };
        let c = Coord { x: 0., y: 2. };
        let d = Coord { x: 2., y: 0. };
        let close = |r: &crate::Scalar| {
            segment_segments_within_threshold_with_grid(
                a,
                b,
                c,
                d,
                r,
                SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
            )
        };
        assert_eq!(close(&(-crate::Scalar::one())), Some(false));
        assert_eq!(close(&crate::Scalar::zero()), Some(true));
        assert_eq!(
            close(&crate::test_support::terminal_zero(crate::Scalar::zero())),
            None
        );
    }

    /// Shared denial cannot publish a warm overlap at certified zero.
    /// A separate unresolved sign blocks even the coincident spans.
    #[test]
    fn overlap_requires_available_work() {
        let zero = crate::Scalar::zero();
        let a = Coord { x: 0., y: 0. };
        let b = Coord { x: 2., y: 0. };
        let close = || {
            segment_segments_within_threshold_with_grid(
                a,
                b,
                a,
                b,
                &zero,
                SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
            )
        };
        assert_eq!(close(), Some(true));
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                assert_eq!(close(), None);
            },
        );
        assert!(denied.result.is_err());
        assert_eq!(close(), Some(true));
        assert_eq!(
            segment_segments_within_threshold_with_grid(
                a,
                b,
                a,
                b,
                &crate::test_support::terminal_zero(crate::Scalar::zero()),
                SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
            ),
            None
        );
    }

    /// The square of the gap underflows even though the gap is representable.
    #[test]
    fn subnormal_square_keeps_positive_gap() {
        let gap = 1e-200;
        let a = Coord { x: 0., y: 0. };
        let b = Coord { x: gap, y: 0. };
        let c = Coord { x: 0., y: gap };
        let d = Coord { x: gap, y: gap };
        assert_eq!(segment_distance(a, b, c, d), gap);
        assert_eq!(
            point_segment_distance(
                Coord {
                    x: gap / 2.,
                    y: gap
                },
                a,
                b
            ),
            gap
        );
        assert_eq!(point_segment_distance(b, a, a), gap);
    }

    /// The horizontal projection is interior even when its squared length overflows.
    #[test]
    fn wide_segment_has_finite_foot() {
        let point = Coord { x: 1e200, y: 3. };
        let a = Coord { x: 0., y: 0. };
        let b = Coord { x: 2e200, y: 0. };
        assert_eq!(point_segment_distance(point, a, b), 3.);
        assert_eq!(point_segment_distance(point, b, a), 3.);
    }
}
