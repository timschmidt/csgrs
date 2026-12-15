//! Split lines and quadratic Béziers at certified cross-family contacts.
//!
//! Parameters can be arbitrary retained real roots. A line has one
//! breakpoint per point, while a curve can revisit that same point at
//! different parameters. The cell graph schedules only the resulting
//! fragments. Callers supply any required splits between two lines or
//! between two curves. This layer selects no filled region.

use std::cmp::Ordering;

use hyperlimit::{Point2, PredicatePolicy, compare_reals, point2_equal};
use hyperreal::{Real, RealExactSetFacts};

use crate::bezier::QuadraticBezier;
use crate::bezier_arrangement::{
    LineQuadraticBezierIntersection, LineQuadraticBezierIntersectionClass,
    LineQuadraticBezierIntersectionReport, eval_quadratic_at_real, intersect_line_quadratic_bezier,
};
use crate::curve_cell::{
    CurveArrangementCellError, CurveArrangementCellGraph, build_line_quadratic_cell_graph,
};
use crate::segment::LinePathSegment;

/// Errors that prevent a trusted line/quadratic-Bezier split schedule.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineQuadraticBezierArrangementError {
    /// A retained line segment is degenerate and cannot carry an ordered split set.
    DegenerateLine {
        /// Index of the collapsed input segment.
        line: usize,
    },
    /// Exact comparison of line split parameters was undecidable.
    UndecidableLineOrder {
        /// Input segment whose projected parameters could not be ordered.
        line: usize,
    },
    /// Exact comparison of Bezier split parameters was undecidable.
    UndecidableBezierOrder {
        /// Input curve whose source parameters could not be ordered.
        curve: usize,
    },
    /// The same geometric point could not be de-duplicated exactly.
    UndecidablePointEquality,
    /// Exact tangent ordering of incident mixed line/quadratic fragments was undecidable.
    UndecidableCellOrder {
        /// Index in the partially assembled vertex list.
        vertex: usize,
    },
    /// Exact polynomial Green-integral area replay was unavailable for a retained cell edge.
    UndecidableCellArea {
        /// Graph edge at the start of the affected walk.
        edge: usize,
    },
}

/// One line/curve decision, including disjoint and unresolved pairs.
#[derive(Clone, Debug, PartialEq)]
pub struct LineQuadraticBezierArrangementEvent {
    /// Line segment index.
    pub line: usize,
    /// Quadratic Bezier index.
    pub curve: usize,
    /// Class after the scheduler has checked overlap connectivity and order.
    pub class: LineQuadraticBezierIntersectionClass,
    /// The scheduler can downgrade the class to `Unknown` while retaining
    /// candidate witnesses. Such candidates supply no new breakpoints.
    pub intersection: LineQuadraticBezierIntersectionReport,
}

/// Exact breakpoint on one arranged quadratic Bezier.
#[derive(Clone, Debug, PartialEq)]
pub struct QuadraticBezierRealBreakpoint {
    /// Quadratic Bezier index.
    pub curve: usize,
    /// Exact source parameter in `[0, 1]`.
    pub parameter: Real,
    /// Exact point image at `parameter`.
    pub point: Point2,
}

/// Exact line breakpoint used by the mixed line/quadratic-Bezier scheduler.
#[derive(Clone, Debug, PartialEq)]
pub struct MixedLineArrangementBreakpoint {
    /// Line segment index.
    pub line: usize,
    /// Exact point on the retained line segment.
    pub point: Point2,
    /// Numerator of the retained parameter `dot(point-start, end-start) / |end-start|^2`.
    pub parameter_numerator: Real,
    /// Positive denominator of the retained line parameter.
    pub parameter_denominator: Real,
}

/// Exact retained line fragment induced by mixed line/quadratic-Bezier events.
#[derive(Clone, Debug, PartialEq)]
pub struct MixedLineArrangementFragment {
    /// Source line segment index.
    pub source_line: usize,
    /// Fragment start witness.
    pub start: MixedLineArrangementBreakpoint,
    /// Fragment end witness.
    pub end: MixedLineArrangementBreakpoint,
    /// Retained exact line fragment.
    pub segment: LinePathSegment,
}

/// Exact quadratic Bezier fragment induced by mixed line/quadratic-Bezier events.
#[derive(Clone, Debug, PartialEq)]
pub struct QuadraticBezierRealFragment {
    /// Source quadratic Bezier index.
    pub source_curve: usize,
    /// Fragment start witness.
    pub start: QuadraticBezierRealBreakpoint,
    /// Fragment end witness.
    pub end: QuadraticBezierRealBreakpoint,
    /// Retained exact quadratic sub-curve.
    pub curve: QuadraticBezier,
}

/// Cached exact facts for a mixed line/quadratic-Bezier arrangement schedule.
#[derive(Clone, Debug, PartialEq)]
pub struct LineQuadraticBezierArrangementFacts {
    /// Exact-set facts across retained line endpoints and Bezier controls.
    pub input_exact: RealExactSetFacts,
    /// Exact-set facts across emitted line and Bezier fragment controls.
    pub fragment_exact: RealExactSetFacts,
}

/// Retained mixed line/quadratic-Bezier arrangement schedule and cell graph.
///
/// The report promotes exact event witnesses from
/// [`crate::bezier_arrangement::intersect_line_quadratic_bezier`] into split fragments on
/// both participating source families. Unlike
/// [`crate::bezier_arrangement::arrange_quadratic_beziers`], Bezier
/// breakpoints here are arbitrary exact [`Real`] roots, so secants at
/// irrational parameters can still become retained quadratic sub-curves. The
/// sub-curves are reconstructed from exact endpoint and derivative data via de
/// Casteljau's affine restriction identities, then scheduled into a retained
/// curve cell graph whose line and quadratic edges are ordered by exact
/// tangents and whose nonzero face walks replay exact Green-integral area.
///
/// This is an exact object package: uncertain line/Bezier relations
/// remain explicit `Unknown` events and never create topology. Certified
/// events are replayed into ordered line and curve parameters before fragments
/// are emitted.
#[derive(Clone, Debug, PartialEq)]
pub struct LineQuadraticBezierArrangementReport {
    /// Retained input line segments.
    pub lines: Vec<LinePathSegment>,
    /// Retained input quadratic Beziers.
    pub curves: Vec<QuadraticBezier>,
    /// Certified or unknown pairwise events.
    pub events: Vec<LineQuadraticBezierArrangementEvent>,
    /// Sorted line breakpoints induced by line endpoints and certified events.
    pub line_breakpoints: Vec<Vec<MixedLineArrangementBreakpoint>>,
    /// Sorted Bezier breakpoints induced by curve endpoints and certified events.
    pub bezier_breakpoints: Vec<Vec<QuadraticBezierRealBreakpoint>>,
    /// Positive-length line fragments.
    pub line_fragments: Vec<MixedLineArrangementFragment>,
    /// Restrictions with positive parameter width. A constant curve can
    /// still have zero geometric length and a retracing piece can have
    /// coincident endpoints.
    pub bezier_fragments: Vec<QuadraticBezierRealFragment>,
    /// Graph of the split fragments. Any `Unknown` pair suppresses the
    /// entire graph. Check the events before interpreting an empty graph.
    pub cell_graph: CurveArrangementCellGraph,
    /// Cached exact facts for the retained schedule.
    pub facts: LineQuadraticBezierArrangementFacts,
}

/// Test every line against every quadratic in line-major order.
/// Both policies require certified decisions. Empty slices are valid.
/// With one family absent the other keeps just its endpoint breakpoints.
///
/// A collapsed line is an error even with no curves. An undecided
/// intersection or failed overlap replay contributes an `Unknown` event
/// and suppresses the graph. Other failed insertions, ordering or cell
/// construction return an indexed error where available. Each source
/// checks all pairs of breakpoints before sorting. The policy limits
/// predicate precision and imposes no aggregate work or storage quota.
pub fn arrange_line_segments_with_quadratic_beziers(
    lines: &[LinePathSegment],
    curves: &[QuadraticBezier],
    policy: PredicatePolicy,
) -> Result<LineQuadraticBezierArrangementReport, LineQuadraticBezierArrangementError> {
    let policy = policy.certified_only();
    reject_degenerate_lines(lines, policy)?;
    let mut line_breakpoints = seed_line_breakpoints(lines);
    let mut bezier_breakpoints = seed_bezier_breakpoints(curves);
    let mut events = Vec::new();

    for (line_index, line) in lines.iter().enumerate() {
        for (curve_index, curve) in curves.iter().enumerate() {
            let mut intersection = intersect_line_quadratic_bezier(line, curve, policy);
            if intersection.class != LineQuadraticBezierIntersectionClass::Unknown {
                let mut candidate_line = line_breakpoints[line_index].clone();
                let mut candidate_bezier = bezier_breakpoints[curve_index].clone();
                let mut insertion_error = None;
                for event in &intersection.intersections {
                    if let Err(error) = insert_line_breakpoint(
                        &mut candidate_line,
                        line_index,
                        line,
                        event.point.clone(),
                        policy,
                    ) {
                        insertion_error = Some(error);
                        break;
                    }
                    if let Err(error) =
                        insert_bezier_breakpoint(&mut candidate_bezier, curve_index, event, policy)
                    {
                        insertion_error = Some(error);
                        break;
                    }
                }
                let overlap_connectivity_uncertain = intersection.class
                    == LineQuadraticBezierIntersectionClass::Overlap
                    && candidate_line.iter().any(|line_point| {
                        candidate_bezier.iter().any(|bezier_point| {
                            point2_equal(&line_point.point, &bezier_point.point, policy)
                                .value()
                                .is_none()
                        })
                    });
                let overlap_order_uncertain = intersection.class
                    == LineQuadraticBezierIntersectionClass::Overlap
                    && intersection
                        .intersections
                        .iter()
                        .enumerate()
                        .any(|(left, event)| {
                            intersection.intersections[left + 1..].iter().any(|other| {
                                compare_reals(&event.parameter, &other.parameter, policy)
                                    .value()
                                    .is_none()
                            })
                        });
                let overlap_image_uncertain = intersection.class
                    == LineQuadraticBezierIntersectionClass::Overlap
                    && intersection.intersections.iter().any(|event| {
                        point2_equal(
                            &eval_quadratic_at_real(curve, &event.parameter),
                            &event.point,
                            policy,
                        )
                        .value()
                            != Some(true)
                    });
                if intersection.class == LineQuadraticBezierIntersectionClass::Overlap
                    && (insertion_error.is_some()
                        || overlap_connectivity_uncertain
                        || overlap_order_uncertain
                        || overlap_image_uncertain)
                {
                    intersection.class = LineQuadraticBezierIntersectionClass::Unknown;
                } else if let Some(error) = insertion_error {
                    return Err(error);
                } else {
                    line_breakpoints[line_index] = candidate_line;
                    bezier_breakpoints[curve_index] = candidate_bezier;
                }
            }
            events.push(LineQuadraticBezierArrangementEvent {
                line: line_index,
                curve: curve_index,
                class: intersection.class,
                intersection,
            });
        }
    }

    sort_and_dedup_line_breakpoints(&mut line_breakpoints, policy)?;
    sort_and_dedup_bezier_breakpoints(&mut bezier_breakpoints, policy)?;
    let line_fragments = build_line_fragments(&line_breakpoints, policy)?;
    let bezier_fragments = build_bezier_fragments(&bezier_breakpoints, curves, policy)?;
    let cell_graph = if events
        .iter()
        .any(|event| event.class == LineQuadraticBezierIntersectionClass::Unknown)
    {
        CurveArrangementCellGraph::empty()
    } else {
        build_line_quadratic_cell_graph(&line_fragments, &bezier_fragments, policy)
            .map_err(line_quadratic_error_from_curve_cell_error)?
    };
    let facts = LineQuadraticBezierArrangementFacts {
        input_exact: input_exact_facts(lines, curves),
        fragment_exact: fragment_exact_facts(&line_fragments, &bezier_fragments),
    };

    Ok(LineQuadraticBezierArrangementReport {
        lines: lines.to_vec(),
        curves: curves.to_vec(),
        events,
        line_breakpoints,
        bezier_breakpoints,
        line_fragments,
        bezier_fragments,
        cell_graph,
        facts,
    })
}

/// Preserve the failing graph index when translating cell assembly errors.
fn line_quadratic_error_from_curve_cell_error(
    error: CurveArrangementCellError,
) -> LineQuadraticBezierArrangementError {
    match error {
        CurveArrangementCellError::UndecidablePointEquality => {
            LineQuadraticBezierArrangementError::UndecidablePointEquality
        }
        CurveArrangementCellError::UndecidableCellOrder { vertex } => {
            LineQuadraticBezierArrangementError::UndecidableCellOrder { vertex }
        }
        CurveArrangementCellError::UndecidableCellArea { edge } => {
            LineQuadraticBezierArrangementError::UndecidableCellArea { edge }
        }
    }
}

/// Reject the first segment with a structural collapse or a proved zero
/// squared length. An unresolved length still faces the parameter order checks.
fn reject_degenerate_lines(
    lines: &[LinePathSegment],
    policy: PredicatePolicy,
) -> Result<(), LineQuadraticBezierArrangementError> {
    for (index, line) in lines.iter().enumerate() {
        if line.facts().known_degenerate == Some(true)
            || compare_reals(&line.length_squared(), &Real::zero(), policy).value()
                == Some(Ordering::Equal)
        {
            return Err(LineQuadraticBezierArrangementError::DegenerateLine { line: index });
        }
    }
    Ok(())
}

/// Project both endpoints of each segment in its original traversal.
fn seed_line_breakpoints(lines: &[LinePathSegment]) -> Vec<Vec<MixedLineArrangementBreakpoint>> {
    lines
        .iter()
        .enumerate()
        .map(|(line_index, line)| {
            vec![
                line_breakpoint(line_index, line, line.start().clone()),
                line_breakpoint(line_index, line, line.end().clone()),
            ]
        })
        .collect()
}

/// Keep parameters zero and one even when both endpoints have the same image.
fn seed_bezier_breakpoints(curves: &[QuadraticBezier]) -> Vec<Vec<QuadraticBezierRealBreakpoint>> {
    curves
        .iter()
        .enumerate()
        .map(|(curve_index, curve)| {
            vec![
                QuadraticBezierRealBreakpoint {
                    curve: curve_index,
                    parameter: Real::zero(),
                    point: curve.start().clone(),
                },
                QuadraticBezierRealBreakpoint {
                    curve: curve_index,
                    parameter: Real::one(),
                    point: curve.end().clone(),
                },
            ]
        })
        .collect()
}

/// Insert one projected point unless it already occurs on this line.
/// Refuse undecided equality before adding a new breakpoint.
fn insert_line_breakpoint(
    breakpoints: &mut Vec<MixedLineArrangementBreakpoint>,
    line_index: usize,
    line: &LinePathSegment,
    point: Point2,
    policy: PredicatePolicy,
) -> Result<(), LineQuadraticBezierArrangementError> {
    for existing in breakpoints.iter() {
        match point2_equal(&existing.point, &point, policy).value() {
            Some(true) => return Ok(()),
            Some(false) => {}
            None => return Err(LineQuadraticBezierArrangementError::UndecidablePointEquality),
        }
    }
    breakpoints.push(line_breakpoint(line_index, line, point));
    Ok(())
}

/// Deduplicate by source parameter so two visits to one point survive.
/// An unresolved parameter comparison blocks this insertion.
fn insert_bezier_breakpoint(
    breakpoints: &mut Vec<QuadraticBezierRealBreakpoint>,
    curve_index: usize,
    event: &LineQuadraticBezierIntersection,
    policy: PredicatePolicy,
) -> Result<(), LineQuadraticBezierArrangementError> {
    for existing in breakpoints.iter() {
        match compare_reals(&existing.parameter, &event.parameter, policy).value() {
            Some(Ordering::Equal) => return Ok(()),
            Some(Ordering::Less | Ordering::Greater) => {}
            None => {
                return Err(
                    LineQuadraticBezierArrangementError::UndecidableBezierOrder {
                        curve: curve_index,
                    },
                );
            }
        }
    }
    breakpoints.push(QuadraticBezierRealBreakpoint {
        curve: curve_index,
        parameter: event.parameter.clone(),
        point: event.point.clone(),
    });
    Ok(())
}

/// Store the unnormalized dot product and squared segment length.
/// The caller establishes incidence before projection.
fn line_breakpoint(
    line_index: usize,
    line: &LinePathSegment,
    point: Point2,
) -> MixedLineArrangementBreakpoint {
    let dx = line.end().x.clone() - line.start().x.clone();
    let dy = line.end().y.clone() - line.start().y.clone();
    let px = point.x.clone() - line.start().x.clone();
    let py = point.y.clone() - line.start().y.clone();
    let parameter_numerator = px * dx.clone() + py * dy.clone();
    let parameter_denominator = dx.clone() * dx + dy.clone() * dy;
    MixedLineArrangementBreakpoint {
        line: line_index,
        point,
        parameter_numerator,
        parameter_denominator,
    }
}

/// Order projected positions within each line and keep the first witness
/// for each equal parameter. The preflight checks all pairs before sorting.
fn sort_and_dedup_line_breakpoints(
    breakpoints: &mut [Vec<MixedLineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<(), LineQuadraticBezierArrangementError> {
    for (line_index, points) in breakpoints.iter_mut().enumerate() {
        certify_line_orders(points, line_index, policy)?;
        points.sort_by(|left, right| {
            compare_line_parameters(left, right, policy)
                .expect("line breakpoint order was certified before sorting")
        });
        let mut deduped: Vec<MixedLineArrangementBreakpoint> = Vec::new();
        for point in points.drain(..) {
            if let Some(last) = deduped.last() {
                match compare_line_parameters(last, &point, policy) {
                    Some(Ordering::Equal) => continue,
                    Some(Ordering::Less | Ordering::Greater) => {}
                    None => unreachable!("line breakpoint order was certified before sorting"),
                }
            }
            deduped.push(point);
        }
        *points = deduped;
    }
    Ok(())
}

/// Require a decision on every pair of positions, including equal positions.
/// Return the source index of the first line with an unresolved pair.
fn certify_line_orders(
    points: &[MixedLineArrangementBreakpoint],
    line_index: usize,
    policy: PredicatePolicy,
) -> Result<(), LineQuadraticBezierArrangementError> {
    for left in 0..points.len() {
        for right in (left + 1)..points.len() {
            compare_line_parameters(&points[left], &points[right], policy).ok_or(
                LineQuadraticBezierArrangementError::UndecidableLineOrder { line: line_index },
            )?;
        }
    }
    Ok(())
}

/// Compare two projected parameters by cross multiplication. Both
/// segments must be nondegenerate so the denominators are positive.
pub(crate) fn compare_line_parameters(
    left: &MixedLineArrangementBreakpoint,
    right: &MixedLineArrangementBreakpoint,
    policy: PredicatePolicy,
) -> Option<Ordering> {
    compare_reals(
        &(left.parameter_numerator.clone() * right.parameter_denominator.clone()),
        &(right.parameter_numerator.clone() * left.parameter_denominator.clone()),
        policy,
    )
    .value()
}

/// Order curve visits in increasing source parameter and retain the first
/// witness of each tie. Repeated point images can remain distinct.
fn sort_and_dedup_bezier_breakpoints(
    breakpoints: &mut [Vec<QuadraticBezierRealBreakpoint>],
    policy: PredicatePolicy,
) -> Result<(), LineQuadraticBezierArrangementError> {
    for (curve_index, points) in breakpoints.iter_mut().enumerate() {
        certify_bezier_orders(points, curve_index, policy)?;
        points.sort_by(|left, right| {
            compare_reals(&left.parameter, &right.parameter, policy)
                .value()
                .expect("Bezier breakpoint order was certified before sorting")
        });
        let mut deduped: Vec<QuadraticBezierRealBreakpoint> = Vec::new();
        for point in points.drain(..) {
            if let Some(last) = deduped.last() {
                match compare_reals(&last.parameter, &point.parameter, policy).value() {
                    Some(Ordering::Equal) => continue,
                    Some(Ordering::Less | Ordering::Greater) => {}
                    None => {
                        return Err(
                            LineQuadraticBezierArrangementError::UndecidableBezierOrder {
                                curve: curve_index,
                            },
                        );
                    }
                }
            }
            deduped.push(point);
        }
        *points = deduped;
    }
    Ok(())
}

/// Check all parameter pairs before sorting and identify the affected
/// source curve if any ordering remains undecided.
fn certify_bezier_orders(
    points: &[QuadraticBezierRealBreakpoint],
    curve_index: usize,
    policy: PredicatePolicy,
) -> Result<(), LineQuadraticBezierArrangementError> {
    for left in 0..points.len() {
        for right in (left + 1)..points.len() {
            compare_reals(&points[left].parameter, &points[right].parameter, policy)
                .value()
                .ok_or(
                    LineQuadraticBezierArrangementError::UndecidableBezierOrder {
                        curve: curve_index,
                    },
                )?;
        }
    }
    Ok(())
}

/// Join adjacent distinct projections. Rebuild certified bounds for each
/// segment and surface an undecided coordinate order as a point failure.
fn build_line_fragments(
    breakpoints: &[Vec<MixedLineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<Vec<MixedLineArrangementFragment>, LineQuadraticBezierArrangementError> {
    let mut fragments = Vec::new();
    for points in breakpoints {
        for window in points.windows(2) {
            if compare_line_parameters(&window[0], &window[1], policy) == Some(Ordering::Equal) {
                continue;
            }
            fragments.push(MixedLineArrangementFragment {
                source_line: window[0].line,
                start: window[0].clone(),
                end: window[1].clone(),
                segment: LinePathSegment::new(
                    window[0].point.clone(),
                    window[1].point.clone(),
                    policy,
                )
                .map_err(|_| LineQuadraticBezierArrangementError::UndecidablePointEquality)?,
            });
        }
    }
    Ok(fragments)
}

/// Restrict each original curve to successive distinct parameter visits.
/// An undecided comparison identifies the source curve and stops assembly.
fn build_bezier_fragments(
    breakpoints: &[Vec<QuadraticBezierRealBreakpoint>],
    curves: &[QuadraticBezier],
    policy: PredicatePolicy,
) -> Result<Vec<QuadraticBezierRealFragment>, LineQuadraticBezierArrangementError> {
    let mut fragments = Vec::new();
    for points in breakpoints {
        for window in points.windows(2) {
            match compare_reals(&window[0].parameter, &window[1].parameter, policy).value() {
                Some(Ordering::Equal) => continue,
                Some(Ordering::Less | Ordering::Greater) => {}
                None => {
                    return Err(
                        LineQuadraticBezierArrangementError::UndecidableBezierOrder {
                            curve: window[0].curve,
                        },
                    );
                }
            }
            let source = &curves[window[0].curve];
            fragments.push(QuadraticBezierRealFragment {
                source_curve: window[0].curve,
                start: window[0].clone(),
                end: window[1].clone(),
                curve: quadratic_subcurve_real(source, &window[0].parameter, &window[1].parameter),
            });
        }
    }
    Ok(fragments)
}

/// Restrict B to B(start + u (end − start)) on the unit interval.
/// The first derivative fixes the new control as B(start) plus half
/// the scaled derivative. Both limits are already ordered and in range.
fn quadratic_subcurve_real(curve: &QuadraticBezier, start: &Real, end: &Real) -> QuadraticBezier {
    let start_point = eval_quadratic_at_real(curve, start);
    let end_point = eval_quadratic_at_real(curve, end);
    let delta = end.clone() - start.clone();
    let derivative = derivative_quadratic_real(curve, start);
    let half = Real::from(2);
    let control = Point2::new(
        start_point.x.clone() + (delta.clone() * derivative.x / half.clone()).expect("nonzero two"),
        start_point.y.clone() + (delta * derivative.y / half).expect("nonzero two"),
    );
    QuadraticBezier::new(start_point, control, end_point)
}

/// Interpolate the two doubled control differences at the source parameter.
fn derivative_quadratic_real(curve: &QuadraticBezier, parameter: &Real) -> Point2 {
    let one_minus_t = Real::one() - parameter.clone();
    let start_weight = Real::from(2) * one_minus_t;
    let end_weight = Real::from(2) * parameter.clone();
    Point2::new(
        (curve.control().x.clone() - curve.start().x.clone()) * start_weight.clone()
            + (curve.end().x.clone() - curve.control().x.clone()) * end_weight.clone(),
        (curve.control().y.clone() - curve.start().y.clone()) * start_weight
            + (curve.end().y.clone() - curve.control().y.clone()) * end_weight,
    )
}

/// Aggregate scalar representation facts for all authored endpoints and controls.
fn input_exact_facts(lines: &[LinePathSegment], curves: &[QuadraticBezier]) -> RealExactSetFacts {
    let mut values = Vec::new();
    for line in lines {
        values.extend([
            &line.start().x,
            &line.start().y,
            &line.end().x,
            &line.end().y,
        ]);
    }
    for curve in curves {
        values.extend([
            &curve.start().x,
            &curve.start().y,
            &curve.control().x,
            &curve.control().y,
            &curve.end().x,
            &curve.end().y,
        ]);
    }
    Real::exact_set_facts(values)
}

/// Aggregate emitted coordinates separately because algebraic splitting
/// can change the scalar representations even for rational inputs.
fn fragment_exact_facts(
    lines: &[MixedLineArrangementFragment],
    curves: &[QuadraticBezierRealFragment],
) -> RealExactSetFacts {
    let mut values = Vec::new();
    for fragment in lines {
        values.extend([
            &fragment.segment.start().x,
            &fragment.segment.start().y,
            &fragment.segment.end().x,
            &fragment.segment.end().y,
        ]);
    }
    for fragment in curves {
        values.extend([
            &fragment.curve.start().x,
            &fragment.curve.start().y,
            &fragment.curve.control().x,
            &fragment.curve.control().y,
            &fragment.curve.end().x,
            &fragment.curve.end().y,
        ]);
    }
    Real::exact_set_facts(values)
}
