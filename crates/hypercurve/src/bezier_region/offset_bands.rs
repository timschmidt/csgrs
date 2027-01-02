//! Build material between opposite parallels and at outer corners.
//! A stroke unions these bands and any caps. A region offset combines
//! the regularized bands with the original filled set in one Boolean.

use super::*;

mod junction;
pub(super) use junction::*;

/// Append the radial segment between certified distinct ends, optionally
/// split at a represented source vertex strictly inside the segment.
/// The caller reserves one slot per leg. A selected end without independent
/// coordinates stays on a chord. Discard the local chain if either leg fails.
fn append_connector(
    fragments: &mut Vec<BezierSplitFragment2>,
    from: &CurvePoint2,
    vertex: Option<&CurvePoint2>,
    to: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    let mut leg = |a: &CurvePoint2, b: &CurvePoint2| {
        append_exact_algebraic_line_join(fragments, a, b, None, None, true, [false; 2], policy)
    };
    if let Some(vertex) = vertex {
        decided!(leg(from, vertex)?, Ok);
        leg(vertex, to)
    } else {
        leg(from, to)
    }
}

/// Follow the opposite parallel, connect its end to the requested
/// parallel, traverse that parallel backwards and close at the start.
/// A collapsed side contributes its point but no boundary fragment.
///
/// At a certified transverse corner the connector runs between
/// `V - d N` and `V + d N`. Split at the known midpoint V only for
/// two nonempty sides and three represented points. Two collinear
/// algebraic chords would lose evidence of continuation through V.
/// Reserve every fragment before copying or reversing a side. If
/// storage, work, endpoint validation or reversal fails, discard the
/// chain without changing either source span.
pub(super) fn exact_offset_span_band_loop(
    opposite: &ExactOffsetSpan2,
    span: &ExactOffsetSpan2,
    start_vertex: Option<&CurvePoint2>,
    end_vertex: Option<&CurvePoint2>,
    policy: &CurveContext,
) -> CurveResult<Classification<CurveRegionBoundaryLoop2>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let represented = |points: [&CurvePoint2; 3]| {
        !opposite.fragments.is_empty()
            && !span.fragments.is_empty()
            && points
                .into_iter()
                .all(|point| point.coordinates().is_some())
    };
    let start_vertex = start_vertex
        .filter(|vertex| represented([&span.offset_start, vertex, &opposite.offset_start]));
    let end_vertex =
        end_vertex.filter(|vertex| represented([&opposite.offset_end, vertex, &span.offset_end]));
    let count = opposite
        .fragments
        .len()
        .saturating_add(span.fragments.len())
        .saturating_add(
            2 + usize::from(start_vertex.is_some()) + usize::from(end_vertex.is_some()),
        );
    let mut fragments = decided!(
        crate::policy::classification_after_work(storage::workspace(count)),
        Ok
    );
    fragments.extend(opposite.fragments.iter().cloned());
    decided!(
        append_connector(
            &mut fragments,
            &opposite.offset_end,
            end_vertex,
            &span.offset_end,
            policy
        )?,
        Ok
    );
    for fragment in span.fragments.iter().rev() {
        fragments.push(fragment.reversed()?);
    }
    decided!(
        append_connector(
            &mut fragments,
            &span.offset_start,
            start_vertex,
            &opposite.offset_start,
            policy
        )?,
        Ok
    );
    CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(fragments, None, policy)
        .map(Classification::Decided)
}

/// Close a connected nonempty outer join with two radial segments at the
/// source vertex. The caller supplies the join in traversal order. An empty
/// join has no sector. Reserve both radial legs and the whole join together
/// so refusal or cancellation cannot publish an open boundary.
pub(super) fn exact_offset_corner_band_loop(
    source_vertex: &CurvePoint2,
    previous_offset_end: &CurvePoint2,
    join_fragments: Vec<BezierSplitFragment2>,
    next_offset_start: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<CurveRegionBoundaryLoop2>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    if join_fragments.is_empty() {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    }
    let mut fragments = decided!(
        crate::policy::classification_after_work(storage::workspace(
            join_fragments.len().saturating_add(2)
        )),
        Ok
    );
    decided!(
        append_connector(
            &mut fragments,
            source_vertex,
            None,
            previous_offset_end,
            policy
        )?,
        Ok
    );
    fragments.extend(join_fragments);
    decided!(
        append_connector(
            &mut fragments,
            next_offset_start,
            None,
            source_vertex,
            policy
        )?,
        Ok
    );
    CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(fragments, None, policy)
        .map(Classification::Decided)
}

/// Offset each successive source run once, stopping at the open end.
/// A run may consume several fragments of one carrier or split into
/// multiple spans. Stop on the first blocked or invalid construction.
/// Reserve each complete run before appending it to the path. A storage
/// or work refusal prevents publication of the accumulated prefix.
pub(super) fn exact_offset_span_runs_from_open_path(
    source_fragments: &[BezierSplitFragment2],
    distance: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<ExactOffsetSpan2>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let mut spans = decided!(crate::storage::workspace(source_fragments.len()), Ok);
    let mut processed = 0;
    while processed < source_fragments.len() {
        let (run, consumed) = decided!(
            exact_offset_span_from_source_run(
                source_fragments,
                processed,
                source_fragments.len() - processed,
                distance,
                policy,
            )?,
            Ok
        );
        decided!(
            crate::storage::reserve_for_append(&mut spans, run.len()),
            Ok
        );
        spans.extend(run);
        processed += consumed;
    }
    Ok(crate::policy::decided_after_work(spans))
}

/// Build only the sector missing from adjacent span bands. Inner corners
/// and joins with no additional pieces need no loop. A returned loop
/// includes the side to mark as filled during regularization. Propagate
/// blocked tangent, join and connector decisions without skipping a sector.
pub(super) fn exact_offset_corner_band(
    previous: &ExactOffsetSpan2,
    next: &ExactOffsetSpan2,
    distance: &Real,
    style: &OffsetCornerStyle2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<(CurveRegionBoundaryLoop2, bool)>>> {
    let (inner_join, filled_side_is_left) = decided!(
        exact_offset_join_band_semantics(previous, next, distance, policy)?,
        Ok
    );
    if inner_join {
        return Ok(Classification::Decided(None));
    }

    let mut join_fragments = Vec::new();
    match append_exact_offset_join(&mut join_fragments, previous, next, distance, style, policy)? {
        Classification::Decided(()) => {}
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }
    if join_fragments.is_empty() {
        return Ok(Classification::Decided(None));
    }
    exact_offset_corner_band_loop(
        &previous.source_end,
        &previous.offset_end,
        join_fragments,
        &next.offset_start,
        policy,
    )
    .map(|loop_| loop_.map(|loop_| Some((loop_, filled_side_is_left))))
}

/// Material loops and their traversal-relative filled sides, kept in
/// lockstep for the signed arrangement. No partial collection escapes
/// an offset or stroke that cannot build every required band.
#[derive(Default)]
pub(super) struct OffsetBands {
    /// Each entry is a complete closed boundary in construction order.
    boundary_loops: Vec<CurveRegionBoundaryLoop2>,
    /// Entry i is true when loop i carries material on its left.
    filled_sides_are_left: Vec<bool>,
}

impl OffsetBands {
    /// Reserve the stroke's upper bound on spans, corners and caps.
    /// Either refusal drops both rows before the first loop is built.
    pub(super) fn for_stroke(count: usize) -> Classification<Self> {
        crate::policy::classify_with_work(|| {
            let boundary_loops = decided!(crate::policy::classification_after_work(
                storage::workspace(count)
            ));
            let filled_sides_are_left = decided!(storage::workspace(count));
            Classification::Decided(Self {
                boundary_loops,
                filled_sides_are_left,
            })
        })
    }

    /// Grow both rows before appending either entry. Region bands are
    /// discovered incrementally. Even cancellation during growth of the
    /// second row leaves the existing loop and side pairs intact.
    pub(super) fn push(
        &mut self,
        boundary: CurveRegionBoundaryLoop2,
        filled_left: bool,
    ) -> Classification<()> {
        decided!(crate::policy::decided_after_work(()));
        decided!(crate::policy::classification_after_work(
            storage::reserve_for_append(&mut self.boundary_loops, 1)
        ));
        decided!(crate::policy::classification_after_work(
            storage::reserve_for_append(&mut self.filled_sides_are_left, 1)
        ));
        self.boundary_loops.push(boundary);
        self.filled_sides_are_left.push(filled_left);
        Classification::Decided(())
    }

    /// Whether any span, sector or cap has contributed material.
    pub(super) fn is_empty(&self) -> bool {
        self.boundary_loops.is_empty()
    }

    /// Combine complete material loops under nonzero winding. Reject empty
    /// or inconsistent input and propagate a refused role, fill rule, side
    /// certificate or arrangement as an offset failure.
    pub(super) fn regularized(self, policy: &CurveContext) -> ExactCurveResult<CurveRegion2> {
        let Self {
            boundary_loops,
            filled_sides_are_left,
        } = self;
        if boundary_loops.is_empty() || boundary_loops.len() != filled_sides_are_left.len() {
            return Err(curve_region_edit_error(
                CurveOperation2::Offset,
                CurveError::Topology("exact offset produced inconsistent boundary bands".into()),
            ));
        }
        let band_count = boundary_loops.len();
        let mut band = CurveRegion2::new(boundary_loops)
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
        {
            let offset_error = |cause| curve_region_edit_error(CurveOperation2::Offset, cause);
            let data = band.data_mut_for_construction().map_err(offset_error)?;
            data.certified_loop_roles = Some(
                shared_loop_roles(std::iter::repeat_n(
                    CurveRegionLoopRole::Material,
                    band_count,
                ))
                .map_err(offset_error)?,
            );
            data.state = CurveRegionState2::Authored(ExactCurveError::decided(
                CurveOperation2::Offset,
                storage::share_slice(std::iter::repeat_n(FillRule::NonZero, band_count)),
            )?);
        }
        band = band
            .with_certified_filled_side_is_left(filled_sides_are_left)
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
        band.regularized_region_raw(policy)
            .map_err(|error| error.with_operation(CurveOperation2::Offset))
    }
}

/// Build the full disk at a path endpoint from opposite horizontal
/// radii and two counterclockwise semicircles. Union with the stroke
/// absorbs the inward half. A zero radius cannot define this cap.
/// Reserve both halves before handing them to the contour validator.
/// Storage failure blocks the offset without returning a partial cap.
pub(super) fn exact_round_path_cap_band(
    center: &Point2,
    distance: &Real,
    policy: &CurveContext,
) -> ExactCurveResult<CurveRegionBoundaryLoop2> {
    let positive = center.translated(distance.clone(), Real::zero());
    let negative = center.translated(-distance.clone(), Real::zero());
    let first =
        CircularArc2::try_from_center(positive.clone(), negative.clone(), center.clone(), false)
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
    let second = CircularArc2::try_from_center(negative, positive, center.clone(), false)
        .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
    let mut segments = ExactCurveError::decided(
        CurveOperation2::Offset,
        crate::policy::classification_after_work(crate::storage::workspace(2)),
    )?;
    segments.extend([Segment2::Arc(first), Segment2::Arc(second)]);
    let contour = Contour2::try_new_with_fill_rule(segments, FillRule::NonZero)
        .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
    curve_region_boundary_loop_from_native_material_contour(contour, policy)
        .map_err(|error| error.with_operation(CurveOperation2::Offset))
}

/// Normalize the first nonvanishing one-sided derivative through the
/// source degree. At the terminal endpoint an even order reverses the
/// incoming direction. Require a scalar parameter and source geometry.
/// Return boundary uncertainty when every tested derivative vanishes.
/// The caller supplies a connected nonempty path for a square cap.
/// A missing scalar chart or native geometry declines the construction.
pub(super) fn exact_path_endpoint_unit_tangent(
    path: &CurvePath2,
    at_start: bool,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<(Real, Real)>> {
    let curve = if at_start {
        &path.curves()[0]
    } else {
        path.curves().last().expect("a curve path is nonempty")
    };
    let parameter = if at_start {
        curve.parameter_domain().start()
    } else {
        curve.parameter_domain().end()
    };
    let Some(parameter) = parameter.scalar() else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let max_order = match curve.geometry() {
        None => return Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
        Some(CurveGeometry2::Line(_)) | Some(CurveGeometry2::CircularArc(_)) => 1,
        Some(CurveGeometry2::QuadraticBezier(_))
        | Some(CurveGeometry2::RationalQuadraticBezier(_)) => 2,
        Some(CurveGeometry2::CubicBezier(_)) => 3,
        Some(CurveGeometry2::RationalBezier(curve)) => curve.degree(),
        Some(CurveGeometry2::PolynomialBSpline(curve)) => curve.degree(),
        Some(CurveGeometry2::Nurbs(curve)) => curve.degree(),
    };
    let derivatives = curve
        .derivatives_at_side_raw(
            parameter,
            max_order,
            if at_start {
                CurveParameterSide2::Right
            } else {
                CurveParameterSide2::Left
            },
            policy,
        )
        .map_err(|error| error.with_operation(CurveOperation2::Offset))?;
    for (index, derivative) in derivatives.into_iter().enumerate() {
        let length_squared = derivative.dx() * derivative.dx() + derivative.dy() * derivative.dy();
        match real_sign(&length_squared, policy) {
            Some(RealSign::Positive) => {
                let length = length_squared.sqrt().map_err(|cause| {
                    curve_region_edit_error(CurveOperation2::Offset, cause.into())
                })?;
                let orientation = if !at_start && (index + 1).is_multiple_of(2) {
                    -Real::one()
                } else {
                    Real::one()
                };
                return Ok(Classification::Decided((
                    ((derivative.dx() * &orientation) / &length).map_err(|cause| {
                        curve_region_edit_error(CurveOperation2::Offset, cause.into())
                    })?,
                    ((derivative.dy() * orientation) / length).map_err(|cause| {
                        curve_region_edit_error(CurveOperation2::Offset, cause.into())
                    })?,
                )));
            }
            Some(RealSign::Zero) => {}
            Some(RealSign::Negative) => {
                return Err(curve_region_edit_error(
                    CurveOperation2::Offset,
                    CurveError::Topology(
                        "curve endpoint derivative squared norm was certified negative".into(),
                    ),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
    }
    Ok(Classification::Uncertain(UncertaintyReason::Boundary))
}

/// Join the two signed parallels of a line with straight end connectors.
/// Each side must produce exactly one span. An additional branch violates
/// the line topology. A refused band or undecided side stops the square cap.
pub(super) fn exact_line_stroke_band(
    line: LineSeg2,
    distance: &Real,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<CurveRegionBoundaryLoop2>> {
    let source = BezierSubcurve2::Quadratic(
        QuadraticBezier2::from_line_segment(line)
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
    );
    let left = match exact_offset_spans_from_materialized_curve(&source, distance, policy)
        .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?
    {
        Classification::Decided(mut spans) if spans.len() == 1 => {
            spans.pop().expect("a line offset produces one exact span")
        }
        Classification::Decided(_) => {
            return Err(curve_region_edit_error(
                CurveOperation2::Offset,
                CurveError::Topology("a line offset split into multiple source branches".into()),
            ));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let right_distance = -distance.clone();
    let right = match exact_offset_spans_from_materialized_curve(&source, &right_distance, policy)
        .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?
    {
        Classification::Decided(mut spans) if spans.len() == 1 => {
            spans.pop().expect("a line offset produces one exact span")
        }
        Classification::Decided(_) => {
            return Err(curve_region_edit_error(
                CurveOperation2::Offset,
                CurveError::Topology("a line offset split into multiple source branches".into()),
            ));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let boundary = decided!(
        exact_offset_span_band_loop(&right, &left, None, None, policy)
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
        Ok
    );
    Ok(Classification::Decided(boundary))
}
