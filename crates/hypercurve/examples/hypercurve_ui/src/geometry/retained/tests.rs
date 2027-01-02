//! Exact-source replay, display sampling and invalidation at the editor boundary.

use super::super::*;
use hypercurve::RegionPointLocation;
use std::f64::consts::PI;

/// Build an exact rational fixture coordinate with a nonzero denominator.
fn fraction(numerator: i64, denominator: i64) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Construct a four-line loop in lower-left, lower-right, upper-right, upper-left order.
fn rectangle(left: Real, bottom: Real, right: Real, top: Real) -> CurvePath2 {
    let points = [
        Point2::new(left.clone(), bottom.clone()),
        Point2::new(right.clone(), bottom),
        Point2::new(right, top.clone()),
        Point2::new(left, top),
    ];
    CurvePath2::try_new(
        (0..4)
            .map(|i| {
                LineSeg2::try_new(points[i].clone(), points[(i + 1) % 4].clone())
                    .unwrap()
                    .try_into()
                    .unwrap()
            })
            .collect(),
    )
    .unwrap()
}

/// Construct a unit-height rectangle extending 2⁻⁶⁰ beyond one, and a point halfway into that extension.
fn narrow_extension() -> (CurveRegion2, Point2) {
    let small = fraction(1, 1_i64 << 60);
    let path = rectangle(
        Real::zero(),
        Real::zero(),
        Real::one() + &small,
        Real::one(),
    );
    let source = CurveRegion2::try_from_boundary_paths(&[path], FillRule::NonZero).unwrap();
    let point = Point2::new(
        Real::one() + (&small / Real::from(2)).unwrap(),
        fraction(1, 2),
    );
    (source, point)
}

/// Exercise an exact sub-ulp extension through segmentation, region reconstruction and intersection.
/// Serializing only the editor coordinates loses the extension.
#[test]
fn preview_and_segmented_display_keep_geometry_beyond_f64_resolution() {
    let (source, point) = narrow_extension();
    let display = Shape::from_curve_region(&source).unwrap().unwrap();
    let container = CurveRegion2::try_from_boundary_paths(
        &[rectangle(
            Real::from(-1),
            Real::from(-1),
            Real::from(2),
            Real::from(2),
        )],
        FillRule::NonZero,
    )
    .unwrap();
    let container = Shape::from_curve_region(&container).unwrap().unwrap();
    for displayed in [display.clone(), display.segmented_for_display().unwrap()] {
        let round_trip = displayed.to_curve_region().unwrap();
        assert_eq!(round_trip, source);
        assert_eq!(
            round_trip.classify_point(&point.clone().into()).unwrap(),
            RegionPointLocation::Inside
        );
        let rebuilt = Shape::from_materials(displayed.materials.clone())
            .to_curve_region()
            .unwrap();
        assert_eq!(
            rebuilt.classify_point(&point.clone().into()).unwrap(),
            RegionPointLocation::Inside
        );
        assert_eq!(
            rebuilt.filled_area().unwrap(),
            source.filled_area().unwrap()
        );
        let intersection = displayed
            .boolean(&container, BooleanMode::Intersection)
            .unwrap();
        assert_eq!(
            intersection
                .to_curve_region()
                .unwrap()
                .classify_point(&point.clone().into())
                .unwrap(),
            RegionPointLocation::Inside
        );
    }
    let encoded = serde_json::to_value(&display).unwrap();
    assert!(encoded.get("retained").is_none());
    assert!(encoded["materials"][0].get("retained").is_none());
    // JSON is the existing finite authoring format, not an exact result archive.
    let authored: Shape = serde_json::from_value(encoded).unwrap();
    assert_eq!(
        authored
            .to_curve_region()
            .unwrap()
            .classify_point(&point.into())
            .unwrap(),
        RegionPointLocation::Outside
    );
}

/// Moving a shared handle authors a new filled area and leaves the unedited clone reusable.
#[test]
fn an_editor_handle_change_replaces_the_retained_source() {
    let (source, _) = narrow_extension();
    let mut display = Shape::from_curve_region(&source).unwrap().unwrap();
    let untouched = display.clone();
    display.materials[0].set_handle(0, -1.0, 0.0);
    let edited = display.to_curve_region().unwrap();
    assert_eq!(edited.filled_area().unwrap(), Some(fraction(3, 2)));
    assert_eq!(untouched.to_curve_region().unwrap(), source);
    assert_ne!(edited, source);
}

/// A directly edited seam reopens the path. A nonfinite control must fail conversion.
#[test]
fn direct_control_changes_cannot_reuse_a_stale_region_or_path() {
    let (source, _) = narrow_extension();
    let display = Shape::from_curve_region(&source).unwrap().unwrap();
    let mut disconnected = display.clone();
    disconnected.materials[0].curve_data[0].set_handle(0, -2.0, 0.0);
    assert!(disconnected.to_curve_region().is_err());
    let edited_path = disconnected.materials[0].to_curve_path().unwrap();
    assert_eq!(edited_path.start(), Point2::from_values(-2, 0).into());
    assert_ne!(edited_path.start(), edited_path.end());
    let mut nonfinite = display;
    nonfinite.materials[0].curve_data[0].set_handle(0, f64::NAN, 0.0);
    assert!(
        nonfinite
            .to_curve_region()
            .unwrap_err()
            .contains("must be finite")
    );
    assert!(
        nonfinite.materials[0]
            .to_curve_path()
            .unwrap_err()
            .contains("must be finite")
    );
}

/// Moving the inner loop into the material bin fills its former hole on reconstruction.
#[test]
fn changing_loop_roles_invalidates_the_retained_region() {
    let paths = [
        rectangle(Real::zero(), Real::zero(), Real::from(4), Real::from(4)),
        rectangle(Real::one(), Real::one(), Real::from(3), Real::from(3)),
    ];
    let source = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &paths,
        &[CurveRegionLoopRole::Material, CurveRegionLoopRole::Hole],
        &[FillRule::NonZero; 2],
    )
    .unwrap();
    let mut display = Shape::from_curve_region(&source).unwrap().unwrap();
    let point = Point2::from_values(2, 2);
    assert_eq!(
        display
            .to_curve_region()
            .unwrap()
            .classify_point(&point.clone().into())
            .unwrap(),
        RegionPointLocation::Outside
    );
    display.materials.append(&mut display.holes);
    assert_eq!(
        display
            .to_curve_region()
            .unwrap()
            .classify_point(&point.into())
            .unwrap(),
        RegionPointLocation::Inside
    );
}

/// All three exact converters reject an unedited display-only boundary, including after sampling.
#[test]
fn projection_without_an_exact_path_cannot_reenter_topology() {
    let (source, _) = narrow_extension();
    let mut display = Shape::from_curve_region(&source).unwrap().unwrap();
    let polyline = &mut display.materials[0];
    polyline.retain_path(None);
    for projected in [polyline.clone(), polyline.to_sampled_polyline(0.2).unwrap()] {
        assert!(
            projected
                .to_curve_path()
                .unwrap_err()
                .contains("no reusable exact path")
        );
        assert!(
            projected
                .to_contour()
                .unwrap_err()
                .contains("no reusable exact path")
        );
        assert!(
            projected
                .to_curve_string()
                .unwrap_err()
                .contains("no reusable exact path")
        );
    }
    // An actual edit authors new finite geometry and invalidates the projection.
    polyline.set_handle(0, -1.0, 0.0);
    assert!(polyline.to_curve_path().is_ok());
}

/// The last bulge on an open wire has no outgoing edge. Its first bulge must
/// still produce a native semicircle in both the wire and path interfaces.
#[test]
fn open_bulge_records_preserve_the_arc_without_a_closing_edge() {
    let mut wire = Polyline::new();
    wire.add(0.0, 0.0, 1.0);
    wire.add(2.0, 0.0, -0.5);
    let native = wire.to_curve_string().unwrap();
    let [Segment2::Arc(expected)] = native.segments() else {
        panic!("the first unit bulge describes one semicircle");
    };
    let path = wire.to_curve_path().unwrap();
    assert_eq!(
        path.curves(),
        &[Curve2::try_from(expected.clone()).unwrap()]
    );
    assert_ne!(path.start(), path.end());
}

/// The authored lens has quadratic supports. Only a general path can carry
/// those supports, including after the editor draws their sampled outlines.
#[test]
fn authored_lens_keeps_quadratics_across_display_sampling() {
    let lens = quadratic_lens(0.0, 0.0, 1.0, true);
    let exact = lens.to_curve_path().unwrap();
    for displayed in [lens.clone(), lens.to_sampled_polyline(0.04).unwrap()] {
        assert_eq!(displayed.to_curve_path().unwrap(), exact);
        assert!(displayed.to_contour().is_err());
        assert!(displayed.to_curve_string().is_err());
    }
}

/// A bulge-one authored arc and its straight closing edge remain two native
/// segments when consumed by contour operations or the segmented display.
#[test]
fn authored_arc_and_chord_stay_native_in_segment_conversions() {
    let a = Vertex::new(0.0, 0.0, 0.0);
    let b = Vertex::new(2.0, 0.0, 0.0);
    let boundary = Polyline::from_curve_data(
        vec![
            CurvePrimitive::CircularArc {
                start: a,
                end: b,
                bulge: 1.0,
            },
            CurvePrimitive::Line { start: b, end: a },
        ],
        true,
    );
    let native = Polyline::closed(&[(0.0, 0.0, 1.0), (2.0, 0.0, 0.0)])
        .to_contour()
        .unwrap();
    for displayed in [
        boundary.clone(),
        boundary.to_sampled_polyline(0.04).unwrap(),
    ] {
        assert_eq!(
            displayed.to_contour().unwrap().segments(),
            native.segments()
        );
        assert_eq!(
            displayed.to_curve_string().unwrap().segments(),
            native.segments()
        );
    }
}

/// The native segment display rounds both abscissae to one. Reusing the wire
/// must recover the distinct exact endpoints and their original order.
#[test]
fn segment_display_preserves_sub_ulp_endpoints() {
    let line = LineSeg2::try_new(
        Point2::from_values(1, 0),
        Point2::new(Real::one() + fraction(1, 1_i64 << 60), Real::zero()),
    )
    .unwrap();
    let segment = Segment2::Line(line);
    let display = Polyline::from_segments(std::slice::from_ref(&segment), false).unwrap();
    assert_eq!(display.vertex_data[0].x, display.vertex_data[1].x);
    assert_eq!(display.to_curve_string().unwrap().segments(), &[segment]);
}

/// A clockwise rectangle narrower than one display ulp has zero displayed
/// area. Both retained-path and loop-only evidence must distinguish its sides.
#[test]
fn loop_role_uses_exact_traversal_when_display_area_vanishes() {
    let path = rectangle(
        Real::one(),
        Real::zero(),
        Real::one() + fraction(1, 1_i64 << 60),
        Real::one(),
    )
    .reversed()
    .unwrap();
    let display = Polyline::from_curve_path(&path, true).unwrap();
    assert_eq!(display.signed_area_estimate().unwrap(), 0.0);
    let outer = rectangle(Real::zero(), Real::from(-1), Real::from(2), Real::from(2));
    let region = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[outer, path],
        &[CurveRegionLoopRole::Material, CurveRegionLoopRole::Hole],
        &[FillRule::NonZero; 2],
    )
    .unwrap();
    let hole = region
        .loop_roles()
        .unwrap()
        .iter()
        .position(|role| *role == CurveRegionLoopRole::Hole)
        .unwrap();
    let path = region.boundary_paths().unwrap()[hole].clone();
    let boundary = &region.boundary_loops()[hole];
    assert_eq!(
        boundary.signed_area().unwrap(),
        Some(-fraction(1, 1_i64 << 60))
    );

    for source in [Some(path), None] {
        for (side, expected) in [
            (false, CurveRegionLoopRole::Material),
            (true, CurveRegionLoopRole::Hole),
        ] {
            assert_eq!(
                super::role_from_material_side(source.as_ref(), boundary, side).unwrap(),
                Some(expected)
            );
        }
    }
}

/// A refused algebraic root refinement must reach the UI with its operation
/// and resource reason intact. A fresh strict comparison still resolves.
#[test]
fn view_fallback_preserves_root_refinement_refusal() {
    use hypercurve::{
        BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
        BezierParameterPolynomial, PredicatePolicy, UncertaintyReason, WorkBudget,
        evaluate_with_budget,
    };
    let polynomial = BezierParameterPolynomial::try_new_power_basis(
        [-1, 0, 2].into_iter().map(Real::from).collect(),
    )
    .unwrap();
    let interval = BezierParameterInterval::try_new(fraction(2, 3), fraction(3, 4)).unwrap();
    let root = BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(polynomial, interval).unwrap(),
    );
    let near = BezierParameter2::Exact(fraction(353553, 500000));
    let attempt = evaluate_with_budget(PredicatePolicy::STRICT, WorkBudget::ZERO, || {
        let error = near.cmp_by_refinement(&root).unwrap_err();
        assert!(
            matches!(&error, hypercurve::ExactCurveError::Blocked(b) if b.reason() == UncertaintyReason::BudgetExhausted)
        );
        assert_eq!(
            classified::<std::cmp::Ordering>(Err(error.clone())),
            Err(error)
        );
    });
    assert!(attempt.result.is_err());
    assert_eq!(
        near.cmp_by_refinement(&root).unwrap(),
        std::cmp::Ordering::Less
    );
}

/// An empty exact region has an empty boundary. Failure to project a nonempty
/// operation result must reach the offset or stroke consumer as an error.
#[test]
fn missing_display_shape_cannot_be_published_as_empty_boundary() {
    assert_eq!(
        required_region_display(None).unwrap_err(),
        "the exact region has no resolved boundary display"
    );
    assert!(
        required_region_display(Some(Shape::default()))
            .unwrap()
            .into_polylines()
            .is_empty()
    );
}

/// Sampling a disconnected edit must propagate the connectivity error while
/// an unchanged display-only projection stays drawable.
#[test]
fn segmented_display_propagates_invalid_authored_connectivity() {
    let line = |a, b| CurvePrimitive::Line {
        start: Vertex::new(a, 0.0, 0.0),
        end: Vertex::new(b, 0.0, 0.0),
    };
    let boundary = Polyline::from_curve_data(vec![line(0.0, 1.0), line(2.0, 0.0)], true);
    let error = boundary.to_curve_path().unwrap_err();
    assert_eq!(
        Shape::from_materials(vec![boundary])
            .segmented_for_display()
            .unwrap_err(),
        error
    );
}

/// Dragging a shared seam preserves coincident endpoints but leaves a distinct
/// control closer than the display sampling tolerance at its authored position.
#[test]
fn editing_a_seam_preserves_a_nearby_distinct_control() {
    let a = Vertex::new(0.0, 0.0, 0.0);
    let b = Vertex::new(1.0, 1.0, 0.0);
    let control = Vertex::new(2.0_f64.powi(-30), 0.0, 0.0);
    let mut wire = Polyline::from_curve_data(
        vec![
            CurvePrimitive::QuadraticBezier {
                start: a,
                control,
                end: b,
            },
            CurvePrimitive::Line { start: b, end: a },
        ],
        true,
    );
    wire.set_handle(0, -1.0, 0.0);
    assert_eq!(wire.handle(0), Some(Vertex::new(-1.0, 0.0, 0.0)));
    assert_eq!(wire.handle(4), wire.handle(0));
    assert_eq!(wire.handle(1), Some(control));
    assert!(wire.to_curve_path().is_ok());
}

/// The circular arc's signed bulge is stored separately from its endpoint
/// handles and must pass the same finite-input check before shape conversion.
#[test]
fn circular_arc_validation_checks_the_authored_bulge() {
    for bulge in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let wire = Polyline::from_curve_data(
            vec![CurvePrimitive::CircularArc {
                start: Vertex::new(0.0, 0.0, 0.0),
                end: Vertex::new(1.0, 0.0, 0.0),
                bulge,
            }],
            false,
        );
        assert!(wire.validate_finite().unwrap_err().contains("bulge"));
        assert!(wire.to_curve_path().is_err());
    }
}

/// A unit left offset collapses the second segment's unit semicircle. The
/// successful offset of the first straight edge cannot stand for the whole wire.
#[test]
fn raw_offset_reports_an_unrepresentable_arc_after_a_valid_line() {
    let mut wire = Polyline::new();
    wire.add(-1.0, 0.0, 0.0);
    wire.add(0.0, 0.0, 1.0);
    wire.add(2.0, 0.0, 0.0);
    let segments = wire.to_curve_string().unwrap().into_segments();
    let error = segments[1].offset_left(Real::one()).unwrap_err();
    assert!(
        matches!(&error, hypercurve::ExactCurveError::Blocked(blocker)
        if blocker.reason() == hypercurve::UncertaintyReason::Unsupported)
    );
    assert_eq!(
        wire.raw_offset_segments(1.0).unwrap_err(),
        error.to_string()
    );
    let retry = wire.raw_offset_segments(0.0).unwrap();
    let replayed: Vec<_> = retry
        .iter()
        .flat_map(|wire| wire.to_curve_string().unwrap().into_segments())
        .collect();
    let [Segment2::Line(line), Segment2::Arc(arc)] = replayed.as_slice() else {
        panic!("the retry must retain both native pieces");
    };
    assert_eq!(
        (line.start(), line.end()),
        (&Point2::from_values(-1, 0), &Point2::from_values(0, 0))
    );
    assert_eq!(arc.center(), &Point2::from_values(1, 0));
    assert_eq!(
        arc.bulge().map(|view| view.value().into_owned()),
        Some(Real::one())
    );
    // The line's zero offset records its source and signed distance.
    let expected: Vec<_> = segments
        .iter()
        .map(|s| s.offset_left(Real::zero()).unwrap())
        .collect();
    assert_eq!(replayed, expected);
}

/// A blocked segment pair cannot supply an empty intersection overlay. Keep
/// the segment indices and distinguish storage refusal from geometric uncertainty.
#[test]
fn intersection_overlay_reports_an_unresolved_segment_pair() {
    use hypercurve::{ContourUncertainIntersection, SegmentKind, UncertaintyReason};
    for reason in [
        UncertaintyReason::Predicate,
        UncertaintyReason::StorageUnavailable,
    ] {
        let events = ContourIntersectionSet::new(vec![ContourIntersection::Uncertain(
            ContourUncertainIntersection {
                a_segment_index: 3,
                b_segment_index: 7,
                a_segment_kind: SegmentKind::Line,
                b_segment_kind: SegmentKind::Arc,
                reason,
            },
        )])
        .unwrap();
        let message = display_intersection_events(&events).unwrap_err();
        assert!(message.contains("3 and 7"));
        assert!(message.contains(&format!("{reason:?}")));
    }
    let empty = ContourIntersectionSet::new(Vec::new()).unwrap();
    assert_eq!(
        display_intersection_events(&empty).unwrap(),
        (vec![], vec![])
    );
}

/// A clockwise unit square translated beyond binary64 unit spacing still has
/// its exterior on the left. The round expansion reaches each quarter-unit
/// tangency. Two zero-distance steps preserve the exact unit area. A unit
/// contraction stops repetition at a reusable empty region. Two eighth-unit
/// contractions leave squares with side lengths three quarters and one half.
#[test]
fn exact_offset_uses_source_orientation_when_preview_collapses() {
    let base = Real::from(1_i64 << 55);
    let path = rectangle(base.clone(), Real::zero(), &base + Real::one(), Real::one())
        .reversed()
        .unwrap();
    let wire = Polyline::from_curve_path(&path, true).unwrap();
    assert_eq!(wire.signed_area_estimate().unwrap(), 0.0);
    let outward = wire.left_offset_region(0.25).unwrap();
    assert_eq!(outward.boundary_loops().len(), 1);
    let curves = outward.boundary_loops()[0].curves().unwrap();
    assert_eq!(curves.len(), 8);
    let quarter = fraction(1, 4);
    for (x, y) in [
        (-&quarter, Real::zero()),
        (-&quarter, Real::one()),
        (Real::zero(), -&quarter),
        (Real::one(), -&quarter),
        (Real::one() + &quarter, Real::zero()),
        (Real::one() + &quarter, Real::one()),
        (Real::zero(), Real::one() + &quarter),
        (Real::one(), Real::one() + &quarter),
    ] {
        let point = Point2::new(&base + x, y).into();
        assert!(
            curves
                .iter()
                .any(|curve| curve.start().coincides_with(&point) == Ok(true))
        );
    }
    let identity_steps = wire.display_offsets(0.0, 2).unwrap();
    assert_eq!(identity_steps.len(), 2);
    for step in identity_steps {
        let region = step.to_curve_region().unwrap();
        assert_eq!(region.boundary_loops().len(), 1);
        assert_eq!(region.filled_area().unwrap(), Some(Real::one()));
    }
    let steps = wire.display_offsets(-0.125, 2).unwrap();
    assert_eq!(steps.len(), 2);
    for (step, expected) in steps.iter().zip([fraction(9, 16), fraction(1, 4)]) {
        let region = step.to_curve_region().unwrap();
        assert_eq!(region.boundary_loops().len(), 1);
        assert_eq!(region.filled_area().unwrap(), Some(expected));
    }
    let collapsed = wire.display_offsets(-1.0, 3).unwrap();
    assert_eq!(collapsed.len(), 1);
    assert!(collapsed[0].to_curve_region().unwrap().is_empty());
    assert!(
        wire.hypercurve_offset(-1.0)
            .unwrap()
            .to_curve_region()
            .unwrap()
            .is_empty()
    );
}

/// A closed square stroke encloses a hole. Reusing the compound outline under
/// the strict policy places one probe in the stroke and another in its hole.
#[test]
fn closed_outline_preserves_its_hole_for_exact_queries() {
    let square = Polyline::closed(&[(0., 0., 0.), (8., 0., 0.), (8., 8., 0.), (0., 8., 0.)]);
    let shape = square.outline(1.0, OffsetCap::Round).unwrap();
    assert_eq!((shape.materials.len(), shape.holes.len()), (1, 1));
    let region = shape.to_curve_region().unwrap();
    for (x, location) in [
        (0, RegionPointLocation::Inside),
        (4, RegionPointLocation::Outside),
    ] {
        assert_eq!(
            region
                .classify_point(&Point2::from_values(x, 4).into())
                .unwrap(),
            location
        );
    }
}

/// Import a clockwise material and a counterclockwise marked hole using the
/// authored roles. Both paths retain an endpoint beyond binary64 resolution.
#[test]
fn marked_loop_import_preserves_roles_and_exact_paths() {
    let delta = fraction(1, 1_i64 << 60);
    let outer = rectangle(
        Real::zero(),
        Real::zero(),
        Real::from(4) + &delta,
        Real::from(4),
    )
    .reversed()
    .unwrap();
    let inner = rectangle(
        Real::one(),
        Real::one(),
        Real::from(3) + &delta,
        Real::from(3),
    );
    let material = Polyline::from_curve_path(&outer, true).unwrap();
    let hole = Polyline::from_curve_path(&inner, true)
        .unwrap()
        .marked_hole();
    let shape = Shape::from_marked_loops(vec![hole, material]);
    assert_eq!((shape.materials.len(), shape.holes.len()), (1, 1));
    let region = shape.to_curve_region().unwrap();
    let half_delta = (&delta / Real::from(2)).unwrap();
    for (x, expected) in [
        (Real::from(4) + &half_delta, RegionPointLocation::Inside),
        (Real::from(3) + &half_delta, RegionPointLocation::Outside),
    ] {
        assert_eq!(
            region
                .classify_point(&Point2::new(x, Real::from(2)).into())
                .unwrap(),
            expected
        );
    }
}

/// The shape bins override stale editor markers when flattening loops for import.
#[test]
fn flattened_loops_keep_their_assigned_roles() {
    let outer = rectangle(Real::zero(), Real::zero(), Real::from(4), Real::from(4));
    let inner = rectangle(Real::one(), Real::one(), Real::from(3), Real::from(3));
    let shape = Shape {
        materials: vec![
            Polyline::from_curve_path(&outer, true)
                .unwrap()
                .marked_hole(),
        ],
        holes: vec![Polyline::from_curve_path(&inner, true).unwrap()],
        source: RegionSource::Authored,
    };
    let rebuilt = Shape::from_marked_loops(shape.into_polylines());
    assert_eq!(rebuilt.materials[0].to_curve_path().unwrap(), outer);
    assert_eq!(rebuilt.holes[0].to_curve_path().unwrap(), inner);
}

/// The editor must project the directed coefficient after reversal,
/// even when the exact arc still borrows the original positive source.
#[test]
fn directed_bulge_reverses_in_the_editor() {
    let arc = hypercurve::CircularArc2::from_bulge(
        Point2::from_values(1, 0),
        Point2::from_values(4, 0),
        fraction(7, 11),
    )
    .unwrap();
    let reversed = arc.reversed().unwrap();
    for (source, expected) in [(&arc, 7.0 / 11.0), (&reversed, -7.0 / 11.0)] {
        let [curve, vertices] = arc_displays(source, false);
        let CurvePrimitive::CircularArc { bulge, .. } = curve.curve_data[0] else {
            panic!()
        };
        assert_eq!(bulge, expected);
        assert_eq!(vertices[0].bulge, expected);
    }
}

/// A failed control projection must leave the retained path untouched.
/// Clearing the same signal permits a fresh projection of that path.
#[test]
fn stopped_editor_coordinate_cannot_become_zero() {
    use std::sync::atomic::{AtomicBool, Ordering};
    let signal = Arc::new(AtomicBool::new(false));
    let mut x = Real::from(9).sin();
    x.abort(signal.clone());
    let expected = x.to_f64_rounded(-128).unwrap();
    let path = rectangle(x, Real::zero(), Real::from(3), Real::one());
    signal.store(true, Ordering::Relaxed);
    let error = Polyline::from_curve_path(&path, true).unwrap_err();
    assert!(matches!(
        error,
        hypercurve::ExactCurveError::Invalid {
            operation: hypercurve::CurveOperation2::Evaluation,
            family: Some(_),
            cause: hypercurve::CurveError::Scalar(_),
        }
    ));
    assert!(error.to_string().contains("cancelled"));
    signal.store(false, Ordering::Relaxed);
    let display = Polyline::from_curve_path(&path, true).unwrap();
    assert_eq!(display.curve_data[0].handles().next().unwrap().x, expected);
    assert_eq!(display.to_curve_path().unwrap(), path);
}

/// Both native segment vertices and retained controls require a finite
/// projection, even when the input is an exact integer.
#[test]
fn oversized_editor_coordinate_cannot_become_infinity() {
    let endpoint = Point2::new(Real::from(2).powi_i64(1024).unwrap(), Real::zero());
    let line = LineSeg2::try_new(Point2::new(Real::zero(), Real::zero()), endpoint).unwrap();
    let path = CurvePath2::try_new(vec![line.clone().try_into().unwrap()]).unwrap();
    assert!(matches!(
        Polyline::from_curve_path(&path, false),
        Err(hypercurve::ExactCurveError::Invalid {
            cause: hypercurve::CurveError::NonFiniteProjectionPoint,
            ..
        })
    ));
    assert!(Polyline::from_segments(&[Segment2::Line(line)], false).is_err());
}

/// The final point can refuse projection after earlier samples succeeded.
/// A fresh call still includes both endpoints and the interior parameter.
#[test]
fn bezier_samples_require_the_last_projection() {
    let flag = Arc::new(std::sync::atomic::AtomicBool::new(true));
    let mut endpoint = Real::pi();
    endpoint.abort(flag.clone());
    let sample = || {
        sample_bezier_vertices(2, |t| {
            let y = if t == Real::one() {
                endpoint.clone()
            } else {
                Real::zero()
            };
            Ok(Point2::new(t, y))
        })
    };
    assert!(sample().unwrap_err().contains("Cancelled"));
    flag.store(false, std::sync::atomic::Ordering::Relaxed);
    assert_eq!(
        sample().unwrap(),
        [
            Vertex::new(0.0, 0.0, 0.0),
            Vertex::new(0.5, 0.0, 0.0),
            Vertex::new(1.0, PI, 0.0),
        ]
    );
}

/// Exercise both import routes without deriving an angle from rounded radii.
/// The exact path must survive with its original number of segments.
fn arc_displays(arc: &CircularArc2, closed: bool) -> [Polyline; 2] {
    let path = CurvePath2::try_new(vec![arc.clone().try_into().unwrap()]).unwrap();
    let displays = [
        Polyline::from_curve_path(&path, closed).unwrap(),
        Polyline::from_segments(&[Segment2::Arc(arc.clone())], closed).unwrap(),
    ];
    for display in &displays {
        assert_eq!(display.to_curve_path().unwrap(), path);
    }
    displays
}

/// The left radius vanishes if projected before translation. Clockwise
/// traversal to the top still covers exactly one quarter turn.
#[test]
fn arc_display_recovers_a_radius_below_the_coordinate_spacing() {
    let x = Real::from(1_i64 << 60);
    let arc = CircularArc2::try_from_center(
        Point2::new(&x - Real::one(), Real::zero()),
        Point2::new(x.clone(), Real::one()),
        Point2::new(x, Real::zero()),
        true,
    )
    .unwrap();
    for (arc, sign) in [(arc.clone(), -1.0), (arc.reversed().unwrap(), 1.0)] {
        let [curve, vertices] = arc_displays(&arc, false);
        let CurvePrimitive::CircularArc { bulge, .. } = curve.curve_data[0] else {
            panic!()
        };
        let expected = sign * (2.0_f64.sqrt() - 1.0);
        for b in [bulge, vertices[0].bulge] {
            assert!((b - expected).abs() <= f64::EPSILON, "{b} vs {expected}");
        }
    }
}

/// A near-full turn rounds to tau in binary64. The exact chord
/// still determines a large finite CAD bulge, including on reversal.
#[test]
fn arc_display_keeps_a_major_sweep_beyond_binary64_angle_resolution() {
    let b = 1_i64 << 60;
    let source = CircularArc2::from_bulge(
        Point2::from_values(0, 0),
        Point2::from_values(4, 0),
        Real::from(b),
    )
    .unwrap();
    let arc = CircularArc2::try_from_center(
        source.start().clone(),
        source.end().clone(),
        source.center().clone(),
        false,
    )
    .unwrap();
    assert!(arc.bulge().is_none());
    for (arc, expected) in [(arc.clone(), b), (arc.reversed().unwrap(), -b)] {
        let [curve, vertices] = arc_displays(&arc, false);
        let CurvePrimitive::CircularArc { bulge, .. } = curve.curve_data[0] else {
            panic!()
        };
        assert_eq!(bulge, expected as f64);
        assert_eq!(vertices[0].bulge, bulge);
    }
}

/// A full traversal cannot be stored in one finite bulge. Emit two
/// semicircles for editing and retain the one-edge kernel path.
/// JSON reauthors the two controls on the same circle in this dyadic fixture.
#[test]
fn arc_display_splits_a_full_turn_at_the_antipode() {
    for clockwise in [true, false] {
        let arc = CircularArc2::try_from_center(
            Point2::from_values(5, 4),
            Point2::from_values(5, 4),
            Point2::from_values(2, 4),
            clockwise,
        )
        .unwrap();
        let [curve, vertices] = arc_displays(&arc, true);
        let b = if clockwise { -1.0 } else { 1.0 };
        assert_eq!(curve.curve_data.len(), 2);
        assert_eq!(
            vertices.vertex_data,
            [Vertex::new(5., 4., b), Vertex::new(-1., 4., b)]
        );
        for (i, piece) in curve.curve_data.iter().enumerate() {
            let CurvePrimitive::CircularArc { start, end, bulge } = piece else {
                panic!()
            };
            assert_eq!(
                (*bulge, start.x, end.x),
                (b, vertices[i].x, vertices[1 - i].x)
            );
        }
        for display in [curve, vertices] {
            assert!((display.signed_area_estimate().unwrap() - b * 9.0 * PI).abs() < 0.2);
            let json = serde_json::to_string(&display).unwrap();
            let replay: Polyline = serde_json::from_str(&json).unwrap();
            assert!(replay.retained_path().unwrap().is_none());
            let rebuilt = replay.to_curve_path().unwrap();
            assert_eq!(rebuilt.curves().len(), 2);
            for edge in rebuilt.curves() {
                let Some(CurveGeometry2::CircularArc(half)) = edge.geometry() else {
                    panic!()
                };
                assert_eq!(half.center(), arc.center());
                assert_eq!(half.radius_squared_ref(), arc.radius_squared_ref());
                assert_eq!(half.is_clockwise(), clockwise);
            }
        }
    }
}

/// A short chord can carry a major sweep. A long chord can make a
/// small coefficient visibly curved. The midpoint lies one signed
/// sagitta below the chord, and the final sample is the supplied end.
#[test]
fn arc_display_samples_extreme_chord_and_bulge_scales() {
    for (length, magnitude) in [
        (2.0_f64.powi(-599), 2.0_f64.powi(600)),
        (2.0_f64.powi(61), 2.0_f64.powi(-60)),
    ] {
        for sign in [1., -1.] {
            let source = CircularArc2::from_bulge(
                Point2::from_values(0, 0),
                Point2::new(Real::try_from(length).unwrap(), Real::zero()),
                Real::try_from(sign * magnitude).unwrap(),
            )
            .unwrap();
            for display in arc_displays(&source, false) {
                let points = display.plot_samples(PI).unwrap();
                assert_eq!(points.first(), Some(&[0., 0.]));
                assert_eq!(points.len(), 5);
                assert_eq!(points[2], [length / 2., -sign]);
                assert_eq!(points.last(), Some(&[length, 0.]));
            }
        }
    }
}

/// Finite antipodes can differ by more than f64::MAX. Keep the
/// center and half chord finite for a representable semicircle.
#[test]
fn arc_display_samples_an_overflowing_diameter() {
    let r = Real::from(2).powi_i64(1023).unwrap();
    let source = CircularArc2::try_from_center(
        Point2::new(-&r, Real::zero()),
        Point2::new(r, Real::zero()),
        Point2::from_values(0, 0),
        false,
    )
    .unwrap();
    for display in arc_displays(&source, false) {
        let points = display.plot_samples(PI).unwrap();
        assert_eq!(points[2], [0., -2.0_f64.powi(1023)]);
    }
}

/// A near-full arc spans a visible half unit in y even when both
/// x coordinates round to one. Its exact endpoints remain distinct.
#[test]
fn arc_display_keeps_a_visible_sagitta_when_endpoints_round_together() {
    let source = CircularArc2::from_bulge(
        Point2::from_values(1, 0),
        Point2::new(Real::one() + fraction(1, 1_i64 << 60), Real::zero()),
        Real::from(1_i64 << 60),
    )
    .unwrap();
    for arc in [source.clone(), source.reversed().unwrap()] {
        let [curve, vertices] = arc_displays(&arc, false);
        assert_eq!(curve.curve_data.len(), 2);
        assert_eq!(vertices.vertex_data.len(), 3);
        assert_eq!((vertices[1].x, vertices[1].y), (1., -0.5));
        for display in [curve, vertices] {
            let samples = display.plot_samples(0.2).unwrap();
            assert!(samples.contains(&[1., -0.5]));
            assert_eq!(samples.first(), Some(&[1., 0.]));
            assert_eq!(samples.last(), Some(&[1., 0.]));
        }
    }
}

/// The least subnormal coefficient still produces a normal sagitta
/// on this large chord. Do not halve the coefficient before scaling.
#[test]
fn arc_display_retains_the_smallest_binary64_bulge() {
    let mut samples = Vec::new();
    append_segment_samples(
        &mut samples,
        Vertex::new(0., 0., f64::from_bits(1)),
        Vertex::new(2.0_f64.powi(1023), 0., 0.),
        PI,
    );
    assert_eq!(samples[1][1], -2.0_f64.powi(-52));
}

/// Author the same three Cartesian controls for all projective scale and
/// denominator tests. The midpoint is (1, 2/3) for weights proportional to (1, 2, 1).
fn weighted_path([a, b, c]: [Real; 3]) -> CurvePath2 {
    let span = RationalQuadraticBezier2::try_new(
        Point2::from_values(0, 0),
        Point2::from_values(1, 1),
        Point2::from_values(2, 0),
        a,
        b,
        c,
    )
    .unwrap();
    CurvePath2::try_new(vec![span.try_into().unwrap()]).unwrap()
}

/// A common scale cancels before Cartesian evaluation. Both the retained
/// source and a freshly decoded wire must support the next operation.
#[test]
fn weight_projection_preserves_common_scales_through_sharing() {
    for exponent in [-1200, 1200] {
        for sign in [-1, 1] {
            let a = Real::from(2).powi_i64(exponent).unwrap() * Real::from(sign);
            let path = weighted_path([a.clone(), &a * Real::from(2), a]);
            let display = Polyline::from_curve_path(&path, false).unwrap();
            assert_eq!(display.to_curve_path().unwrap(), path);
            let shared: Polyline =
                serde_json::from_str(&serde_json::to_string(&display).unwrap()).unwrap();
            for wire in [display, shared] {
                let samples = wire.plot_samples(0.1).unwrap();
                assert_eq!(samples.len(), 25);
                assert_eq!(samples[12], [1.0, 2.0 / 3.0]);
                let rebuilt = wire.to_curve_path().unwrap();
                let round_trip = Polyline::from_curve_path(&rebuilt, false).unwrap();
                assert_eq!(round_trip.curve_data, wire.curve_data);
            }
        }
    }
}

/// Rounding can create a zero of W at 1/2 or hide two roots by rounding
/// 1 + 2⁻⁵³ down to one. Neither chart may be published as usable controls.
#[test]
fn weight_projection_cannot_create_or_erase_denominator_zeros() {
    let half_ulp = fraction(1, 1_i64 << 53);
    for weights in [
        [
            Real::one(),
            fraction(1, 1_i64 << 60) - Real::one(),
            Real::one(),
        ],
        [
            Real::one(),
            -(&half_ulp + Real::one()),
            Real::one() + &half_ulp + half_ulp,
        ],
        [
            Real::one(),
            Real::from(2).powi_i64(-2400).unwrap(),
            Real::one(),
        ],
    ] {
        assert!(Polyline::from_curve_path(&weighted_path(weights), false).is_err());
    }
}

/// Identical position does not couple an interior control to a seam.
/// The two endpoints of a single closed primitive are one joint.
#[test]
fn handle_edits_keep_coincident_controls_independent() {
    let a = Vertex::new(0., 0., 0.);
    let b = Vertex::new(1., 2., 0.);
    let wire = Polyline::from_curve_data(
        vec![CurvePrimitive::CubicBezier {
            start: a,
            control1: a,
            control2: b,
            end: a,
        }],
        true,
    );
    let moved = Vertex::new(-1., 1., 0.);
    for index in [0, 3] {
        let mut copy = wire.clone();
        copy.set_handle(index, moved.x, moved.y);
        assert_eq!(copy.handles().collect::<Vec<_>>(), [moved, a, b, moved]);
        copy.validate_editor_record(true).unwrap();
    }
    let mut copy = wire;
    copy.set_handle(1, moved.x, moved.y);
    assert_eq!(copy.handles().collect::<Vec<_>>(), [a, moved, b, a]);
    copy.validate_editor_record(true).unwrap();
}

/// An open wire can revisit its start, even at its final endpoint.
/// Neither the two visits nor the two ends are welded.
#[test]
fn handle_edits_follow_path_incidence_at_repeated_vertices() {
    let a = Vertex::new(0., 0., 0.);
    let b = Vertex::new(1., 2., 0.);
    let c = Vertex::new(-2., 1., 0.);
    let wire = Polyline::from_curve_data(
        vec![
            CurvePrimitive::Line { start: a, end: b },
            CurvePrimitive::Line { start: b, end: a },
            CurvePrimitive::Line { start: a, end: c },
            CurvePrimitive::Line { start: c, end: a },
        ],
        false,
    );
    let p = Vertex::new(3., 4., 0.);
    for i in [3, 4] {
        let mut copy = wire.clone();
        copy.set_handle(i, p.x, p.y);
        assert_eq!(copy.handles().collect::<Vec<_>>(), [a, b, b, p, p, c, c, a]);
        copy.validate_editor_record(false).unwrap();
    }
    let mut copy = wire.clone();
    copy.set_handle(0, p.x, p.y);
    assert_eq!(copy.handles().collect::<Vec<_>>(), [p, b, b, a, a, c, c, a]);
    copy.set_handle(7, -1.0, -1.0);
    assert_eq!(copy.handle(0), Some(p));
    assert_eq!(copy.handle(7), Some(Vertex::new(-1., -1., 0.)));
    copy.validate_editor_record(false).unwrap();
}

/// Validate both sides of the closing joint before replacing any
/// record, including the outgoing bulge on the final vertex.
#[test]
fn handle_edits_validate_both_incident_spans_before_commit() {
    let a = Vertex::new(0., 0., 0.);
    let b = Vertex::new(1., 0., 0.);
    let c = Vertex::new(0., 2., 0.);
    let explicit = Polyline::from_curve_data(
        vec![
            CurvePrimitive::Line { start: a, end: b },
            CurvePrimitive::Line { start: b, end: c },
            CurvePrimitive::CircularArc {
                start: c,
                end: a,
                bulge: 0.5,
            },
        ],
        true,
    );
    let bulge = Polyline::closed(&[(0., 0., 0.), (1., 0., 0.), (0., 2., 0.5)]);
    for original in [explicit, bulge] {
        original.validate_editor_record(true).unwrap();
        let mut wire = original.clone();
        for (index, x, y) in [
            (0, 1., 0.),
            (0, 0., 2.),
            (0, f64::INFINITY, 1.),
            (0, 2., f64::NAN),
            (usize::MAX, 1., 1.),
        ] {
            assert!(wire.drag_handle(index, x, y).is_err());
            assert_eq!(wire, original);
        }
        wire.drag_handle(0, -2., 1.).unwrap();
        wire.validate_editor_record(true).unwrap();
        let mut draft = original;
        draft.set_handle(0, -2., 1.);
        assert_eq!(wire, draft);
        assert_eq!(wire.to_contour().unwrap().segments().len(), 3);
    }
}

/// A clockwise hole thinner than one ulp loses its signed area on
/// screen. Its sampled role cannot authorize a region, even when each
/// path remains available for a caller supplying explicit roles.
#[test]
fn sampled_roles_cannot_become_exact() {
    let outer = rectangle(Real::zero(), Real::from(-1), Real::from(2), Real::from(2));
    let width = fraction(1, 1_i64 << 60);
    let inner = rectangle(Real::one(), Real::zero(), Real::one() + &width, Real::one())
        .reversed()
        .unwrap();
    let outer = Polyline::from_curve_path(&outer, true).unwrap();
    let inner = Polyline::from_curve_path(&inner, true).unwrap();
    assert_eq!(inner.signed_area_estimate().unwrap(), 0.0);
    let preview = Shape::from_display_winding(vec![outer.clone(), inner.clone()]).unwrap();
    assert_eq!((preview.materials.len(), preview.holes.len()), (2, 0));
    assert_eq!(
        preview.materials[1].to_curve_path().unwrap(),
        inner.to_curve_path().unwrap()
    );
    for mut shape in [preview.clone(), preview.segmented_for_display().unwrap()] {
        assert!(
            shape
                .to_curve_region()
                .unwrap_err()
                .contains("sampled winding")
        );
        shape.materials[0].drag_handle(1, 3., -1.).unwrap();
        assert!(
            shape
                .to_curve_region()
                .unwrap_err()
                .contains("sampled winding")
        );
        assert!(
            shape
                .boolean(&Shape::default(), BooleanMode::Union)
                .is_err()
        );
    }
    let authored = Shape::from_marked_loops(vec![outer, inner.marked_hole()]);
    let region = authored.to_curve_region().unwrap();
    assert_eq!(region.filled_area().unwrap(), Some(Real::from(6) - width));
}

/// A segmented rectangle has four editable vertices. Closing it a
/// second time would create a zero edge after a drag or a JSON import.
#[test]
fn sampled_loop_has_one_seam_vertex() {
    let path = rectangle(Real::zero(), Real::zero(), Real::from(4), Real::from(2));
    let source = Polyline::from_curve_path(&path, true)
        .unwrap()
        .marked_hole();
    let mut sampled = source.to_sampled_polyline(0.04).unwrap();
    assert_eq!(sampled.to_curve_path().unwrap(), path);
    assert!(sampled.is_hole);
    sampled.validate_editor_record(true).unwrap();
    assert_eq!(sampled.handle_count(), 4);
    let json = serde_json::to_string(&sampled).unwrap();
    let wire: Polyline = serde_json::from_str(&json).unwrap();
    assert_eq!(wire.to_contour().unwrap().segments().len(), 4);
    sampled.drag_handle(1, 5., 0.).unwrap();
    let edited = sampled.to_curve_path().unwrap();
    assert_eq!(edited.curves().len(), 4);
    assert_eq!(edited.curves()[0].end(), Point2::from_values(5, 0).into());
    assert_eq!(source.to_curve_path().unwrap(), path);

    let open = Polyline::from_curve_path(&path, false).unwrap();
    let sampled = open.to_sampled_polyline(0.04).unwrap();
    assert_eq!(sampled.handle_count(), 5);
    assert_eq!(sampled.handle(0), sampled.handle(4));
    sampled.validate_editor_record(false).unwrap();
}

/// A cancelled Boolean must not start a second intersection search just
/// to decorate its error. A fresh request still resolves the overlap.
#[test]
fn cancelled_boolean_skips_diagnostic_search() {
    use hypercurve::{
        CancellationToken, CurveOperation2, ExactCurveError, PredicatePolicy, UncertaintyReason,
        WorkBudget, WorkKind, evaluate_with_cancellable_budget,
    };
    let square = |x: i32| {
        let path = rectangle(
            Real::from(x),
            Real::zero(),
            Real::from(x + 2),
            Real::from(2),
        );
        CurveRegion2::try_from_boundary_paths(&[path], FillRule::NonZero).unwrap()
    };
    let (a, b) = (square(0), square(1));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let token = CancellationToken::new();
        let mut checked = false;
        let attempt =
            evaluate_with_cancellable_budget(policy, WorkBudget::UNLIMITED, &token, || {
                token.cancel();
                let error = a.boolean_region(&b, HBooleanOp::Intersection).unwrap_err();
                assert!(matches!(&error, ExactCurveError::Blocked(blocker)
                if blocker.operation() == CurveOperation2::Boolean
                && blocker.reason() == UncertaintyReason::BudgetExhausted));
                let message =
                    boolean_diagnostic(&error, || panic!("diagnostic search after cancellation"));
                assert_eq!(message, error.to_string());
                checked = true;
            });
        assert!(checked);
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        let retry = hypercurve::evaluate_under(policy, || {
            a.boolean_region(&b, HBooleanOp::Intersection).unwrap()
        })
        .certified()
        .unwrap();
        assert_eq!(retry.filled_area().unwrap(), Some(Real::from(2)));
    }
}

/// Cyclic bulge storage omits the final endpoint. A request to close
/// the wire must not discard an exact endpoint just because it rounds
/// to the same vertex as the start.
#[test]
fn cyclic_segment_projection_checks_the_exact_seam() {
    let a = Point2::from_values(1, 0);
    let b = Point2::from_values(2, 0);
    let c = Point2::new(Real::one() + fraction(1, 1_i64 << 60), Real::zero());
    let line = |a, b| Segment2::Line(LineSeg2::try_new(a, b).unwrap());
    let mut edges = [line(a.clone(), b.clone()), line(b.clone(), c)];
    let open = Polyline::from_segments(&edges, false).unwrap();
    assert_eq!(open.vertex_data.first(), open.vertex_data.last());
    assert_eq!(open.to_curve_string().unwrap().segments(), &edges);
    assert!(Polyline::from_segments(&edges, true).is_err());
    edges[1] = line(b, a);
    let closed = Polyline::from_segments(&edges, true).unwrap();
    assert_eq!(closed.handle_count(), 2);
    assert_eq!(closed.to_contour().unwrap().segments(), &edges);
}

/// Disjoint operands produce a reusable empty display. Sampling the
/// result still permits a union that recovers the original operand.
#[test]
fn empty_boolean_display_remains_an_operand() {
    let square = |x: i32| {
        let path = rectangle(x.into(), 0.into(), (x + 1).into(), 1.into());
        Shape::from_materials(vec![Polyline::from_curve_path(&path, true).unwrap()])
    };
    let a = square(0);
    let empty = a.boolean(&square(2), BooleanMode::Intersection).unwrap();
    for shape in [empty.clone(), empty.segmented_for_display().unwrap()] {
        assert!(shape.materials.is_empty() && shape.holes.is_empty());
        assert!(shape.to_curve_region().unwrap().is_empty());
        let recovered = shape.boolean(&a, BooleanMode::Union).unwrap();
        assert_eq!(
            recovered.to_curve_region().unwrap(),
            a.to_curve_region().unwrap()
        );
    }
}
