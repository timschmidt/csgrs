//! Exact corner reconstruction for connected open or closed curve chains.
//!
//! The solver returns a connected fragment sequence. Region fill rules, loop
//! roles, and regularization belong to the caller that publishes that sequence.

use super::*;
use crate::curve::{corner_storage, decided_corner};

/// Nonempty exact fragments in traversal order. The caller certifies
/// connectivity and decides whether the closing seam is an editable vertex.
/// Solvers can return multiple candidate chains without assigning material sides.
pub(crate) struct CurveCornerChain2<'a> {
    /// Borrowed source fragments, including their original parameter charts.
    fragments: &'a [BezierSplitFragment2],
    /// Permit adjacency between the last and first fragments.
    closed: bool,
}

/// Evidence needed to publish each isolated fillet solution on the original
/// chain. Both slots in each pair follow incoming then outgoing traversal.
#[derive(Debug)]
struct CurveChainFilletPlacement2<'a> {
    /// Borrowed source fragments, including their original parameter charts.
    fragments: &'a [BezierSplitFragment2],
    /// Permit adjacency between the last and first fragments.
    closed: bool,
    /// Immediate neighbors of the vertex being edited.
    indices: [usize; 2],
    /// Fragments whose charts supplied the solve, possibly across a smooth seam.
    solve_indices: [usize; 2],
    /// Require finite run ownership after solving on extended circle supports.
    has_smooth_run: bool,
    /// Incoming solver family for diagnostics when retained cut evidence is absent.
    previous_family: CurveFamily2,
    /// Rational circle charts for exact continuation beyond a finite source interval.
    arcs: [Option<Shared<crate::curve::RetainedRationalCornerArc2>>; 2],
    /// Promoted parallel data valid only on the matching immediate fragment.
    promoted: [Option<&'a crate::BezierParallelFragment2>; 2],
}

impl CurveChainFilletPlacement2<'_> {
    /// Transfer both selected contacts to their owning fragments before
    /// reconstructing the fillet. Exclude a candidate if the smooth run cannot
    /// own a cut or both sides converge on one fragment. Propagate missing
    /// evidence and undecided predicates as errors.
    fn publish(
        &self,
        solution: crate::curve::FilletCorner2,
        radius: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Vec<BezierSplitFragment2>>> {
        let chain = CurveCornerChain2::new(self.fragments, self.closed);
        let [previous_index, next_index] = self.indices;
        let [previous_solve_index, next_solve_index] = self.solve_indices;
        let has_smooth_run = self.has_smooth_run;
        let previous_family = self.previous_family;
        let [previous_retained_arc, next_retained_arc] = &self.arcs;
        let (mut previous_cut, mut next_cut, center, clockwise, retained_frame) =
            solution.into_retained_cut_evidence().ok_or_else(|| {
                ExactCurveError::blocked(
                    CurveOperation2::Fillet,
                    previous_family,
                    UncertaintyReason::Unsupported,
                )
            })?;
        let mut previous_cut_index = previous_index;
        let mut next_cut_index = next_index;
        if has_smooth_run {
            let Some(index) = rebind_retained_cusp_run_cut(
                &chain,
                previous_index,
                previous_solve_index,
                true,
                false,
                &mut previous_cut,
                CurveOperation2::Fillet,
                policy,
            )?
            else {
                return Ok(None);
            };
            previous_cut_index = index;
            let Some(index) = rebind_retained_cusp_run_cut(
                &chain,
                next_index,
                next_solve_index,
                false,
                false,
                &mut next_cut,
                CurveOperation2::Fillet,
                policy,
            )?
            else {
                return Ok(None);
            };
            next_cut_index = index;
            if previous_cut_index == next_cut_index {
                return Ok(None);
            }
        }
        chain.reconstruct_fillet(
            previous_cut_index,
            next_cut_index,
            previous_cut,
            next_cut,
            center,
            clockwise,
            retained_frame,
            radius,
            [
                previous_retained_arc.as_deref(),
                next_retained_arc.as_deref(),
            ],
            [
                (previous_cut_index == previous_index)
                    .then(|| self.promoted[0])
                    .flatten(),
                (next_cut_index == next_index)
                    .then(|| self.promoted[1])
                    .flatten(),
            ],
            [
                previous_cut_index..previous_cut_index + 1,
                next_cut_index..next_cut_index + 1,
            ],
            policy,
        )
    }
}

impl<'a> CurveCornerChain2<'a> {
    /// Borrows a nonempty chain whose joins the caller has already certified.
    pub(crate) fn new(fragments: &'a [BezierSplitFragment2], closed: bool) -> Self {
        debug_assert!(!fragments.is_empty());
        Self { fragments, closed }
    }

    /// Borrow the unchanged source order, including any smooth internal seams.
    pub(super) fn fragments(&self) -> &'a [BezierSplitFragment2] {
        self.fragments
    }

    /// Step backward or forward from a valid index. Only closed chains
    /// wrap around, so a smooth run cannot jump between open endpoints.
    pub(super) fn neighbor(&self, index: usize, previous: bool) -> Option<usize> {
        if previous {
            index
                .checked_sub(1)
                .or_else(|| self.closed.then_some(self.fragments.len() - 1))
        } else if index + 1 < self.fragments.len() {
            Some(index + 1)
        } else {
            self.closed.then_some(0)
        }
    }

    /// Replace the join at the start of the indexed fragment by a straight
    /// chord. Setbacks measure Euclidean distance from the vertex. A zero
    /// setback stays at the vertex. Positive setbacks can cross certified
    /// smooth circle seams. Only the requested mode can allow a true extension.
    /// Reject an invalid vertex or design value before publishing candidates.
    /// Return the surviving placement order for use after region normalization.
    pub(super) fn chamfer_vertex_by_setbacks(
        &self,
        vertex_index: usize,
        previous_setback: Real,
        next_setback: Real,
        mode: CurveCornerMode2,
        policy: &CurveContext,
    ) -> ExactCurveResult<(
        CurveCornerSolutions2<Vec<BezierSplitFragment2>>,
        ChamferOrder,
    )> {
        let fragment_count = self.fragments().len();
        if vertex_index >= fragment_count || (vertex_index == 0 && !self.closed) {
            return Err(curve_region_edit_error(
                CurveOperation2::Chamfer,
                CurveError::InvalidCurveRange,
            ));
        }
        let previous_index = if vertex_index == 0 {
            fragment_count - 1
        } else {
            vertex_index - 1
        };
        let next_index = vertex_index;
        let previous_fragment = &self.fragments()[previous_index];
        let next_fragment = &self.fragments()[next_index];
        let mut previous_source =
            CornerCarrierPreparation2::admit(previous_fragment, CurveOperation2::Chamfer)?;
        let mut next_source =
            CornerCarrierPreparation2::admit(next_fragment, CurveOperation2::Chamfer)?;
        let previous_family = previous_source.family();
        let next_family = next_source.family();
        let previous_sign = validate_corner_design_value(
            &previous_setback,
            CurveOperation2::Chamfer,
            previous_family,
            policy,
        )?;
        let next_sign = validate_corner_design_value(
            &next_setback,
            CurveOperation2::Chamfer,
            next_family,
            policy,
        )?;
        let previous_has_smooth_run = previous_sign != RealSign::Zero
            && retained_cusp_smooth_run_neighbor(
                self,
                previous_index,
                true,
                CurveOperation2::Chamfer,
                policy,
            )?
            .is_some();
        let next_has_smooth_run = next_sign != RealSign::Zero
            && retained_cusp_smooth_run_neighbor(
                self,
                next_index,
                false,
                CurveOperation2::Chamfer,
                policy,
            )?
            .is_some();
        previous_source.prepare(CurveOperation2::Chamfer, policy)?;
        next_source.prepare(CurveOperation2::Chamfer, policy)?;
        let previous_carrier =
            previous_source.exact_carrier(true, CurveOperation2::Chamfer, policy)?;
        let next_carrier = next_source.exact_carrier(false, CurveOperation2::Chamfer, policy)?;
        let previous_retained_arc = previous_carrier.retained_rational_arc().cloned();
        let next_retained_arc = next_carrier.retained_rational_arc().cloned();
        let solutions = solve_exact_chamfer_corner(
            previous_carrier,
            next_carrier,
            &previous_setback,
            &next_setback,
            previous_sign,
            next_sign,
            mode,
            previous_has_smooth_run,
            next_has_smooth_run,
            previous_family,
            next_family,
            policy,
        )?;
        let mut order = ChamferOrder::default();
        let chains =
            filter_map_corner_solutions(CurveOperation2::Chamfer, solutions, |solution| {
                let (mut previous_cut, mut next_cut) =
                    solution.into_retained_cut_evidence().ok_or_else(|| {
                        ExactCurveError::blocked(
                            CurveOperation2::Chamfer,
                            previous_family,
                            UncertaintyReason::Unsupported,
                        )
                    })?;
                let mut previous_cut_index = previous_index;
                let mut next_cut_index = next_index;
                if previous_has_smooth_run {
                    match rebind_retained_cusp_run_cut(
                        self,
                        previous_index,
                        previous_index,
                        true,
                        true,
                        &mut previous_cut,
                        CurveOperation2::Chamfer,
                        policy,
                    )? {
                        Some(index) => previous_cut_index = index,
                        None if mode == CurveCornerMode2::TrimOrExtend
                            && previous_cut.placement == CornerPlacement2::Extension => {}
                        None => return Ok(None),
                    }
                }
                if next_has_smooth_run {
                    match rebind_retained_cusp_run_cut(
                        self,
                        next_index,
                        next_index,
                        false,
                        true,
                        &mut next_cut,
                        CurveOperation2::Chamfer,
                        policy,
                    )? {
                        Some(index) => next_cut_index = index,
                        None if mode == CurveCornerMode2::TrimOrExtend
                            && next_cut.placement == CornerPlacement2::Extension => {}
                        None => return Ok(None),
                    }
                }
                if (previous_has_smooth_run || next_has_smooth_run)
                    && previous_cut_index == next_cut_index
                {
                    return Ok(None);
                }
                let placements = (previous_cut.placement, next_cut.placement);
                let chain = self.reconstruct_chamfer(
                    previous_cut_index,
                    next_cut_index,
                    previous_cut,
                    next_cut,
                    previous_retained_arc.as_deref(),
                    next_retained_arc.as_deref(),
                    policy,
                )?;
                order.record(placements.0, placements.1, chain)
            })?;
        Ok((chains, order))
    }

    /// Replays already selected cuts; contact solving remains with the source
    /// domains, which may contain more than one rational chart.
    pub(crate) fn reconstruct_chamfer(
        &self,
        previous_index: usize,
        next_index: usize,
        mut previous_cut: CornerTrimCut2,
        mut next_cut: CornerTrimCut2,
        previous_retained_arc: Option<&crate::curve::RetainedRationalCornerArc2>,
        next_retained_arc: Option<&crate::curve::RetainedRationalCornerArc2>,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Vec<BezierSplitFragment2>>> {
        let fragment_count = self.fragments().len();
        let previous_fragment = &self.fragments()[previous_index];
        // Interior cuts retain the authored source parameter and circle
        // certificate. Only extensions need charts beyond that domain.
        let distinct_fragments = previous_index != next_index;
        let previous_replacement = match (
            distinct_fragments,
            previous_retained_arc,
            previous_cut.placement,
        ) {
            (true, Some(support), CornerPlacement2::Extension) => {
                Some(Self::retained_arc_extension_fragments(
                    std::slice::from_ref(&self.fragments()[previous_index]),
                    support,
                    &previous_cut,
                    None,
                    true,
                    CurveOperation2::Chamfer,
                    policy,
                )?)
            }
            _ => None,
        };
        let next_replacement = match (distinct_fragments, next_retained_arc, next_cut.placement) {
            (true, Some(support), CornerPlacement2::Extension) => {
                Some(Self::retained_arc_extension_fragments(
                    std::slice::from_ref(&self.fragments()[next_index]),
                    support,
                    &next_cut,
                    None,
                    false,
                    CurveOperation2::Chamfer,
                    policy,
                )?)
            }
            _ => None,
        };
        if fragment_count == 1
            && (previous_cut.placement == CornerPlacement2::Extension
                || next_cut.placement == CornerPlacement2::Extension)
        {
            if previous_replacement.is_some() || next_replacement.is_some() {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Chamfer,
                    CurveFamily2::CircularArc,
                    UncertaintyReason::Unsupported,
                ));
            }
            Self::retain_single_fragment_extension_cuts(
                previous_fragment,
                &mut previous_cut,
                &mut next_cut,
                CurveOperation2::Chamfer,
                policy,
            )?;
        } else {
            if previous_replacement.is_none() {
                Self::retain_corner_cut(
                    &self.fragments()[previous_index],
                    &mut previous_cut,
                    true,
                    CurveOperation2::Chamfer,
                    policy,
                )?;
            }
            if next_replacement.is_none() {
                Self::retain_corner_cut(
                    &self.fragments()[next_index],
                    &mut next_cut,
                    false,
                    CurveOperation2::Chamfer,
                    policy,
                )?;
            }
        }
        if fragment_count == 1
            && !retained_single_fragment_corner_cuts_are_separated(
                previous_fragment,
                &previous_cut,
                &next_cut,
                CurveOperation2::Chamfer,
                policy,
            )?
        {
            return Ok(None);
        }
        let rebuilt = self.rebuild_retained_chamfer(
            previous_index,
            next_index,
            previous_cut,
            next_cut,
            previous_replacement,
            next_replacement,
            policy,
        )?;
        Ok(Some(rebuilt))
    }

    /// Join certified distinct cuts with a line represented as a quadratic
    /// when both points have coordinates, or a selected algebraic chord
    /// otherwise. Preserve source replacements and traversal on both sides.
    fn rebuild_retained_chamfer(
        &self,
        previous_index: usize,
        next_index: usize,
        previous_cut: CornerTrimCut2,
        next_cut: CornerTrimCut2,
        previous_replacement: Option<Vec<BezierSplitFragment2>>,
        next_replacement: Option<Vec<BezierSplitFragment2>>,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<BezierSplitFragment2>> {
        // Source-chart retention preserves the solver's cut points and their
        // correlated evidence, including zero setbacks and internal seams.
        let previous_chord_point = previous_cut.point.clone();
        let next_chord_point = next_cut.point.clone();
        let chord = if let (Some(previous_point), Some(next_point)) = (
            previous_chord_point.coordinates(),
            next_chord_point.coordinates(),
        ) {
            BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve: BezierSubcurve2::Quadratic(
                    QuadraticBezier2::from_line_segment(
                        LineSeg2::try_new(previous_point.clone(), next_point.clone()).map_err(
                            |cause| curve_region_edit_error(CurveOperation2::Chamfer, cause),
                        )?,
                    )
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Chamfer, cause))?,
                ),
            }
        } else {
            // The solver already certified these original cut witnesses
            // distinct. Reuse that proof without rebuilding point equality.
            let certified = policy
                .strict_predicate_pass(|| {
                    crate::BezierAlgebraicChord2::try_new_from_certified_distinct_endpoints(
                        previous_chord_point.clone(),
                        next_chord_point.clone(),
                        policy,
                    )
                })
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Chamfer, cause))?;
            let chord = match certified {
                Classification::Decided(chord) => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "curve-region-retained-chamfer",
                        "certified-cut-chord",
                    );
                    chord
                }
                Classification::Uncertain(_) => retained_corner_decision(
                    crate::BezierAlgebraicChord2::try_new(
                        previous_chord_point,
                        next_chord_point,
                        policy,
                    )
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Chamfer, cause))?,
                    CurveOperation2::Chamfer,
                )?,
            };
            BezierSplitFragment2::AlgebraicChord(chord)
        };
        self.rebuild_retained_corner(
            previous_index,
            next_index,
            previous_cut,
            next_cut,
            corner_storage(CurveOperation2::Chamfer, crate::storage::singleton(chord))?,
            previous_replacement,
            next_replacement,
            CurveOperation2::Chamfer,
            policy,
        )
    }

    /// Continue a restricted rational circle through the unused parent
    /// interval, the circular complement and the remaining parent interval.
    /// Internal seams belong to the preceding cell. The finite source owns
    /// both outer endpoints. Append the incoming extension or prepend the
    /// outgoing one, keeping partial cells in their own parameter charts.
    /// A missing owner blocks publication and multiple owners violate topology.
    /// Reserve the complement cells and any parent remainders before
    /// appending them. Report storage failures on the circular support.
    fn retained_arc_extension_fragments(
        source_fragments: &[BezierSplitFragment2],
        arc: &crate::curve::RetainedRationalCornerArc2,
        cut: &CornerTrimCut2,
        contact: Option<&crate::curve::RetainedArcFilletContactSeed2>,
        previous: bool,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<BezierSplitFragment2>> {
        use crate::bezier_split::BezierSelectedFiberFragment2;
        let family = CurveFamily2::CircularArc;
        let source = &arc.fragment;
        let rational = source.rational_curve().expect("a rational circle chart");
        let compare = |left: &CurveParameter2, right: &CurveParameter2| {
            retained_corner_decision(
                left.cmp_by_refinement(right, policy)
                    .map_err(|cause| curve_region_edit_error(operation, cause))?,
                operation,
            )
        };
        // The complement of a selected interval consists of its remaining
        // parent suffix, the parent's circular complement, and its prefix.
        // Each cell keeps its own parameter chart and exact endpoint identity.
        let cell = |curve: &RationalBezier2,
                    start: CurveParameter2,
                    end: CurveParameter2,
                    start_point: CurvePoint2,
                    end_point: CurvePoint2|
         -> ExactCurveResult<Option<BezierSelectedFiberFragment2>> {
            Ok(match compare(&start, &end)? {
                std::cmp::Ordering::Equal => None,
                std::cmp::Ordering::Less => Some(BezierSelectedFiberFragment2::new(
                    BezierSelectedFiberSource2::Rational(curve.clone()),
                    CurveParameterRange2::new_validated(start, end),
                    start_point,
                    end_point,
                )),
                std::cmp::Ordering::Greater => Some(
                    BezierSelectedFiberFragment2::new(
                        BezierSelectedFiberSource2::Rational(curve.clone()),
                        CurveParameterRange2::new_validated(end, start),
                        end_point,
                        start_point,
                    )
                    .reversed(),
                ),
            })
        };
        let (source_start, source_end, parent_start, parent_end) = if source.is_reversed() {
            (
                source.range().end(),
                source.range().start(),
                Real::one(),
                Real::zero(),
            )
        } else {
            (
                source.range().start(),
                source.range().end(),
                Real::zero(),
                Real::one(),
            )
        };
        let support = arc.support();
        let mut cells = decided_corner(crate::storage::workspace(6), operation, family)?;
        cells.extend(cell(
            rational,
            source_end.clone(),
            parent_end.into(),
            source.end_point().clone(),
            support.end().clone().into(),
        )?);
        let complement_start = cells.len();
        let complement = crate::curve::retained_arc_complement_projective_spans(
            support, operation, family, policy,
        )?;
        // Four quarter turns usually suffice. Allow a finer decomposition
        // and leave room for the final parent interval.
        decided_corner(
            crate::storage::reserve_for_append(&mut cells, complement.len() + 1),
            operation,
            family,
        )?;
        for span in complement {
            let start = span.start().clone().into();
            let end = span.end().clone().into();
            cells.push(BezierSelectedFiberFragment2::new(
                BezierSelectedFiberSource2::Rational(
                    RationalBezier2::try_from(&span)
                        .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?,
                ),
                CurveParameterRange2::new_validated(Real::zero().into(), Real::one().into()),
                start,
                end,
            ));
        }
        cells.extend(cell(
            rational,
            parent_start.into(),
            source_start.clone(),
            support.start().clone().into(),
            source.start_point().clone(),
        )?);
        let mut selected = None;
        for (index, candidate) in cells.iter().enumerate() {
            let parameter = if let Some(crate::curve::RetainedArcFilletContactSeed2 {
                cell: crate::curve::RetainedArcFilletContactCell2::Complement(cell_index),
                parameter,
            }) = contact
            {
                if index != complement_start + cell_index {
                    continue;
                }
                parameter.clone()
            } else {
                let Some(parameter) =
                    crate::curve::RetainedRationalCornerArc2::parameter_at_incident_point(
                        candidate.rational_curve().expect("a circular cell"),
                        &cut.point,
                        operation,
                        family,
                        policy,
                    )?
                else {
                    continue;
                };
                parameter
            };
            let start_order = compare(&parameter, candidate.range().start())?;
            let end_order = compare(&parameter, candidate.range().end())?;
            if start_order.is_lt() || end_order.is_gt() {
                continue;
            }
            let (at_start, at_end) = if candidate.is_reversed() {
                (end_order.is_eq(), start_order.is_eq())
            } else {
                (start_order.is_eq(), end_order.is_eq())
            };
            // Earlier cells own shared endpoints; the retained finite source
            // owns the two outer endpoints of this complementary interval.
            if at_start || (at_end && index + 1 == cells.len()) {
                continue;
            }
            if selected.replace((index, parameter)).is_some() {
                return Err(curve_region_edit_error(
                    operation,
                    CurveError::Topology(
                        "one circular extension contact belongs to multiple cells".into(),
                    ),
                ));
            }
        }
        let (index, parameter) = selected.ok_or_else(|| {
            ExactCurveError::blocked(operation, family, UncertaintyReason::Predicate)
        })?;
        let selected = &cells[index];
        let (start, end) = if selected.is_reversed() {
            (selected.range().end(), selected.range().start())
        } else {
            (selected.range().start(), selected.range().end())
        };
        let partial = if previous {
            cell(
                selected.rational_curve().unwrap(),
                start.clone(),
                parameter,
                selected.start_point().clone(),
                cut.point.clone(),
            )?
        } else {
            cell(
                selected.rational_curve().unwrap(),
                parameter,
                end.clone(),
                cut.point.clone(),
                selected.end_point().clone(),
            )?
        };
        let publish = |fragment: BezierSelectedFiberFragment2| -> ExactCurveResult<_> {
            Ok(
                if fragment.range().start().scalar() == Some(&Real::zero())
                    && fragment.range().end().scalar() == Some(&Real::one())
                {
                    let curve = fragment.rational_curve().unwrap();
                    BezierSplitFragment2::Materialized {
                        start: BezierParameter2::Exact(Real::zero()),
                        end: BezierParameter2::Exact(Real::one()),
                        curve: BezierSubcurve2::Rational(if fragment.is_reversed() {
                            curve
                                .reversed()
                                .map_err(|error| error.with_operation(operation))?
                        } else {
                            curve.clone()
                        }),
                    }
                } else {
                    BezierSplitFragment2::SelectedFiber(fragment)
                },
            )
        };
        let whole = if previous {
            index
        } else {
            cells.len() - index - 1
        };
        let count = source_fragments.len() + whole + usize::from(partial.is_some());
        let mut fragments = decided_corner(crate::storage::workspace(count), operation, family)?;
        if previous {
            fragments.extend_from_slice(source_fragments);
            for fragment in cells[..index].iter().cloned().chain(partial) {
                fragments.push(publish(fragment)?);
            }
        } else {
            for fragment in partial
                .into_iter()
                .chain(cells[index + 1..].iter().cloned())
            {
                fragments.push(publish(fragment)?);
            }
            fragments.extend_from_slice(source_fragments);
        }
        Ok(fragments)
    }

    /// Decompose a represented directed arc into exact rational quadratic
    /// spans with local unit domains. Attribute any refusal to the edit.
    fn materialized_corner_arc_fragments(
        arc: &CircularArc2,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<BezierSplitFragment2>> {
        let decomposition = match arc
            .rational_bezier_decomposition_raw(policy)
            .map_err(|error| error.with_operation(operation))?
        {
            Classification::Decided(decomposition) => decomposition,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(
                    operation,
                    CurveFamily2::CircularArc,
                    reason,
                ));
            }
        };
        let mut fragments = decided_corner(
            crate::storage::workspace(decomposition.spans().len()),
            operation,
            CurveFamily2::CircularArc,
        )?;
        fragments.extend(decomposition.spans().iter().map(|span| {
            BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve: BezierSubcurve2::RationalQuadratic(span.curve().clone()),
            }
        }));
        Ok(fragments)
    }

    /// Lift a finite chart cover to the rational evaluators used by
    /// the incident-point inverse. Preserve chart order and the shared
    /// conic evidence. Refused storage blocks the circular source.
    fn circle_evaluators<'span>(
        spans: impl ExactSizeIterator<Item = &'span crate::RationalQuadraticBezier2>,
        operation: CurveOperation2,
    ) -> ExactCurveResult<Vec<RationalBezier2>> {
        let mut charts = decided_corner(
            crate::storage::workspace(spans.len()),
            operation,
            CurveFamily2::CircularArc,
        )?;
        for span in spans {
            charts.push(RationalBezier2::try_from(span).map_err(|cause| {
                ExactCurveError::invalid(operation, CurveFamily2::CircularArc, cause)
            })?);
        }
        Ok(charts)
    }

    /// Publishes the directed sweep between two certified incident points.
    /// Two represented endpoints use direct arc decomposition. Otherwise
    /// locate both points on half-open full-circle charts, preserving their
    /// selected witnesses at seams. Equal endpoints describe a full turn.
    pub(crate) fn incident_circle_arc_fragments(
        support: &CircularArc2,
        start: CurvePoint2,
        end: CurvePoint2,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<BezierSplitFragment2>> {
        use crate::bezier_split::BezierSelectedFiberFragment2;
        let family = CurveFamily2::CircularArc;
        if let (Some(start), Some(end)) = (start.coordinates(), end.coordinates()) {
            let arc = CircularArc2::new_with_certified_radius(
                start.clone(),
                end.clone(),
                support.center().clone(),
                support.radius_squared(),
                support.is_clockwise(),
                None,
            )
            .map_err(|cause| crate::ExactCurveError::invalid(operation, family, cause))?
            .with_retained_circular_conic(support.retained_circular_conic().cloned());
            return Self::materialized_corner_arc_fragments(&arc, operation, policy);
        }
        let circle = CircularArc2::new_with_certified_radius(
            support.start().clone(),
            support.start().clone(),
            support.center().clone(),
            support.radius_squared(),
            support.is_clockwise(),
            None,
        )
        .map_err(|cause| crate::ExactCurveError::invalid(operation, family, cause))?
        .with_retained_circular_conic(support.retained_circular_conic().cloned());
        let decomposition = retained_corner_decision(
            circle
                .rational_bezier_decomposition_raw(policy)
                .map_err(|error| error.with_operation(operation))?,
            operation,
        )?;
        let charts = Self::circle_evaluators(
            decomposition.spans().iter().map(|span| span.curve()),
            operation,
        )?;
        let zero: CurveParameter2 = Real::zero().into();
        let one: CurveParameter2 = Real::one().into();
        let compare = |first: &CurveParameter2, second: &CurveParameter2| {
            retained_corner_decision(
                first
                    .cmp_by_refinement(second, policy)
                    .map_err(|cause| curve_region_edit_error(operation, cause))?,
                operation,
            )
        };
        let locate = |point: &CurvePoint2| {
            for (index, chart) in charts.iter().enumerate() {
                if let Some(parameter) =
                    crate::curve::RetainedRationalCornerArc2::parameter_at_incident_point(
                        chart, point, operation, family, policy,
                    )?
                    && !compare(&parameter, &zero)?.is_lt()
                    && compare(&parameter, &one)?.is_lt()
                {
                    return Ok((index, parameter));
                }
            }
            Err(ExactCurveError::blocked(
                operation,
                family,
                UncertaintyReason::Predicate,
            ))
        };
        // Half-open chart ownership gives each circular seam one parameter.
        // An equal pair represents a full turn, as for a native circular arc.
        let (start_index, start_parameter) = locate(&start)?;
        let (end_index, end_parameter) = locate(&end)?;
        let mut fragments = decided_corner(
            crate::storage::workspace(charts.len() + 1),
            operation,
            family,
        )?;
        for step in 0..=charts.len() {
            let index = (start_index + step) % charts.len();
            let chart = &charts[index];
            let first = if step == 0 { &start_parameter } else { &zero };
            let finishes =
                index == end_index && (step > 0 || compare(first, &end_parameter)?.is_lt());
            let last = if finishes { &end_parameter } else { &one };
            if compare(first, last)?.is_lt() {
                let first_point = if step == 0 {
                    start.clone()
                } else {
                    chart.start().clone().into()
                };
                let last_point = if finishes {
                    end.clone()
                } else {
                    chart.end().clone().into()
                };
                fragments.push(BezierSplitFragment2::SelectedFiber(
                    BezierSelectedFiberFragment2::new(
                        BezierSelectedFiberSource2::Rational(chart.clone()),
                        CurveParameterRange2::new_validated(first.clone(), last.clone()),
                        first_point,
                        last_point,
                    ),
                ));
            } else if finishes {
                // The last contact is this chart's start, already retained by
                // the preceding chart as its end. Preserve the supplied point.
                if let Some(BezierSplitFragment2::SelectedFiber(previous)) = fragments.last_mut() {
                    *previous = BezierSelectedFiberFragment2::new(
                        previous.source().clone(),
                        previous.range().clone(),
                        previous.start_point().clone(),
                        end.clone(),
                    );
                }
            }
            if finishes {
                return Ok(fragments);
            }
        }
        Err(curve_region_edit_error(
            operation,
            CurveError::Topology("an incident circular sweep exceeded one complete turn".into()),
        ))
    }

    #[allow(clippy::too_many_arguments)]
    /// Splice the inserted pieces between the surviving source intervals.
    /// A closing edit rotates the chain to start at the insertion. Cuts on
    /// one fragment require compatible extension evidence and retain only
    /// the intervening span. Callers supply already certified joins.
    /// Count actual replacement charts and untouched fragments before
    /// publication. A failed reservation discards the entire edit.
    fn rebuild_retained_corner(
        &self,
        previous_index: usize,
        next_index: usize,
        previous_cut: CornerTrimCut2,
        next_cut: CornerTrimCut2,
        inserted: Vec<BezierSplitFragment2>,
        previous_replacement: Option<Vec<BezierSplitFragment2>>,
        next_replacement: Option<Vec<BezierSplitFragment2>>,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<BezierSplitFragment2>> {
        let fragment_count = self.fragments().len();
        let same_fragment = previous_index == next_index;
        if same_fragment && (previous_replacement.is_some() || next_replacement.is_some()) {
            return Err(ExactCurveError::blocked(
                operation,
                CurveFamily2::RationalBezier,
                UncertaintyReason::Unsupported,
            ));
        }
        let has_extension = previous_cut.placement == CornerPlacement2::Extension
            || next_cut.placement == CornerPlacement2::Extension;
        if same_fragment && has_extension {
            match (
                previous_cut.replacement.as_deref(),
                next_cut.replacement.as_deref(),
            ) {
                (Some(previous), Some(next)) if previous == next => {}
                (None, None)
                    if matches!(
                        self.fragments()[previous_index],
                        BezierSplitFragment2::RetainedBezier { .. }
                            | BezierSplitFragment2::AnalyticParallel(_)
                            | BezierSplitFragment2::SelectedFiber(_)
                    ) => {}
                _ => {
                    return Err(ExactCurveError::blocked(
                        operation,
                        CurveFamily2::RationalBezier,
                        UncertaintyReason::Unsupported,
                    ));
                }
            }
        }
        let middle_trim = if same_fragment
            && ((previous_cut.placement == CornerPlacement2::Trim
                && next_cut.placement == CornerPlacement2::Trim)
                || has_extension)
        {
            Some(retained_corner_fragment_between_cuts(
                &self.fragments()[previous_index],
                &previous_cut,
                &next_cut,
                operation,
                policy,
            )?)
        } else {
            None
        };
        // Keep the incoming predicate sequence ahead of the outgoing
        // one. Only a true trim can survive beside another cut on the
        // same fragment when no middle interval was selected.
        let side = |index: usize,
                    cut: CornerTrimCut2,
                    previous: bool,
                    replacement: Option<Vec<BezierSplitFragment2>>| {
            if same_fragment && (middle_trim.is_some() || cut.placement != CornerPlacement2::Trim) {
                return Ok(Vec::new());
            }
            if let Some(replacement) = replacement {
                return Ok(replacement);
            }
            let source = &self.fragments()[index];
            let piece = match cut.placement {
                CornerPlacement2::Trim => retained_corner_fragment_trim(
                    source,
                    cut.parameter,
                    &cut.point,
                    cut.replacement
                        .as_deref()
                        .and_then(|fragment| match fragment {
                            BezierSplitFragment2::Materialized { curve, .. } => Some(curve),
                            _ => None,
                        }),
                    previous,
                    operation,
                    policy,
                )?,
                CornerPlacement2::Corner => Some(source.clone()),
                CornerPlacement2::Extension => {
                    return retained_corner_fragment_extension(
                        source,
                        cut.parameter,
                        &cut.point,
                        cut.replacement.as_deref(),
                        previous,
                        operation,
                        policy,
                    );
                }
            };
            corner_piece_list(piece, operation)
        };
        let previous_trim = side(previous_index, previous_cut, true, previous_replacement)?;
        let next_trim = side(next_index, next_cut, false, next_replacement)?;
        let untouched = if same_fragment {
            0
        } else if previous_index > next_index {
            previous_index - next_index - 1
        } else {
            previous_index + (fragment_count - next_index - 1)
        };
        let count = untouched
            + inserted.len()
            + previous_trim.len()
            + next_trim.len()
            + usize::from(middle_trim.is_some());
        let mut fragments = corner_storage(operation, crate::storage::workspace(count))?;
        if same_fragment {
            fragments.extend(inserted);
            fragments.extend(middle_trim);
            fragments.extend(next_trim);
            fragments.extend(previous_trim);
        } else if previous_index > next_index {
            fragments.extend(inserted);
            fragments.extend(next_trim);
            fragments.extend_from_slice(&self.fragments()[next_index + 1..previous_index]);
            fragments.extend(previous_trim);
        } else {
            fragments.extend_from_slice(&self.fragments()[..previous_index]);
            fragments.extend(previous_trim);
            fragments.extend(inserted);
            fragments.extend(next_trim);
            fragments.extend_from_slice(&self.fragments()[next_index + 1..]);
        }
        debug_assert_eq!(fragments.len(), count);
        Ok(fragments)
    }

    /// Solve the radius and optional contact constraints at the start of
    /// the indexed fragment. A trim-only solve may temporarily use full
    /// circle supports to cross internal smooth seams. Only contacts owned
    /// by the finite run survive. An open endpoint is invalid, while zero
    /// radius yields a typed no-solution outcome.
    pub(super) fn fillet_vertex(
        &self,
        vertex_index: usize,
        request: &CurveFillet2,
        mode: CurveCornerMode2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveCornerSolutions2<Vec<BezierSplitFragment2>>> {
        let radius = &request.radius;
        let fragment_count = self.fragments().len();
        if vertex_index >= fragment_count || (vertex_index == 0 && !self.closed) {
            return Err(curve_region_edit_error(
                CurveOperation2::Fillet,
                CurveError::InvalidCurveRange,
            ));
        }
        let previous_index = if vertex_index == 0 {
            fragment_count - 1
        } else {
            vertex_index - 1
        };
        let next_index = vertex_index;
        let previous_run_authority = if mode == CurveCornerMode2::TrimOnly {
            retained_cusp_smooth_run_authority(
                self,
                previous_index,
                true,
                CurveOperation2::Fillet,
                policy,
            )?
        } else {
            None
        };
        let next_run_authority = if mode == CurveCornerMode2::TrimOnly {
            retained_cusp_smooth_run_authority(
                self,
                next_index,
                false,
                CurveOperation2::Fillet,
                policy,
            )?
        } else {
            None
        };
        let has_smooth_run = previous_run_authority.is_some() || next_run_authority.is_some();
        let previous_solve_index = previous_run_authority.unwrap_or(previous_index);
        let next_solve_index = next_run_authority.unwrap_or(next_index);
        let previous_solve_fragment = &self.fragments()[previous_solve_index];
        let next_solve_fragment = &self.fragments()[next_solve_index];
        let mut previous_source =
            CornerCarrierPreparation2::admit(previous_solve_fragment, CurveOperation2::Fillet)?;
        let mut next_source =
            CornerCarrierPreparation2::admit(next_solve_fragment, CurveOperation2::Fillet)?;
        let previous_family = previous_source.family();
        let next_family = next_source.family();
        let radius_sign =
            validate_corner_design_value(radius, CurveOperation2::Fillet, previous_family, policy)?;
        if radius_sign == RealSign::Zero {
            return Ok(CurveCornerSolutions2::NoSolution(
                crate::CurveCornerNoSolution2::ZeroDesignValue,
            ));
        }
        previous_source.prepare(CurveOperation2::Fillet, policy)?;
        next_source.prepare(CurveOperation2::Fillet, policy)?;
        let previous_carrier =
            previous_source.exact_carrier(true, CurveOperation2::Fillet, policy)?;
        let next_carrier = next_source.exact_carrier(false, CurveOperation2::Fillet, policy)?;
        let previous_retained_arc = previous_carrier.retained_rational_arc().cloned();
        let next_retained_arc = next_carrier.retained_rational_arc().cloned();
        let solve_mode = if has_smooth_run {
            CurveCornerMode2::TrimOrExtend
        } else {
            mode
        };
        let placement = CurveChainFilletPlacement2 {
            fragments: self.fragments(),
            closed: self.closed,
            indices: [previous_index, next_index],
            solve_indices: [previous_solve_index, next_solve_index],
            has_smooth_run,
            previous_family,
            arcs: [previous_retained_arc, next_retained_arc],
            promoted: [
                previous_source.promoted_parallel(),
                next_source.promoted_parallel(),
            ],
        };
        let sources = if request.has_constraints() {
            let build = |index: usize| {
                Curve2::from_retained_fragment(self.fragments()[index].clone())
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))
            };
            Some([build(previous_index)?, build(next_index)?])
        } else {
            None
        };
        let binding = sources
            .as_ref()
            .map(|sources| crate::curve::FilletConstraintBinding2 {
                request,
                sources: sources.each_ref(),
                maps: [None, None],
                charts: std::array::from_fn(|axis| {
                    crate::curve::FilletContactChart2::for_curve(
                        &sources[axis],
                        placement.arcs[axis].is_some(),
                    )
                }),
            });
        let solutions = solve_exact_fillet_corner(
            previous_carrier,
            next_carrier,
            radius,
            radius_sign,
            solve_mode,
            has_smooth_run,
            previous_family,
            next_family,
            binding.as_ref(),
            policy,
        )?;
        filter_map_corner_solutions(CurveOperation2::Fillet, solutions, |solution| {
            placement.publish(solution, radius, policy)
        })
    }

    /// Reconstruct solved cuts over both complete source domains. A deferred
    /// circular replacement can own several charts. Drop candidates with
    /// crossed single-fragment cuts or a rejected terminal contact. Return
    /// an error if reconstruction loses required evidence.
    pub(crate) fn reconstruct_fillet(
        &self,
        previous_index: usize,
        next_index: usize,
        mut previous_cut: CornerTrimCut2,
        mut next_cut: CornerTrimCut2,
        center: CurvePoint2,
        clockwise: bool,
        retained_frame: Option<RetainedFilletFrame2>,
        radius: &Real,
        retained_arcs: [Option<&crate::curve::RetainedRationalCornerArc2>; 2],
        promoted_parallels: [Option<&crate::BezierParallelFragment2>; 2],
        source_domains: [std::ops::Range<usize>; 2],
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Vec<BezierSplitFragment2>>> {
        let fragment_count = self.fragments().len();
        let previous_fragment = &self.fragments()[previous_index];
        debug_assert!(source_domains[0].contains(&previous_index));
        debug_assert!(source_domains[1].contains(&next_index));
        let deferred_arc_is_previous = retained_frame
            .as_ref()
            .and_then(|frame| frame.anchor_evidence.as_ref())
            .and_then(|evidence| evidence.deferred_arc_contact.as_ref())
            .map(|deferred| deferred.arc_is_previous);
        let mut replacements = [None, None];
        for (index, cut) in [&previous_cut, &next_cut].into_iter().enumerate() {
            if let Some(support) = retained_arcs[index]
                && deferred_arc_is_previous != Some(index == 0)
                && cut.placement == CornerPlacement2::Extension
            {
                replacements[index] = Some(Self::retained_arc_extension_fragments(
                    &self.fragments()[source_domains[index].clone()],
                    support,
                    cut,
                    None,
                    index == 0,
                    CurveOperation2::Fillet,
                    policy,
                )?);
            }
        }
        let [mut previous_replacement, mut next_replacement] = replacements;
        if fragment_count == 1
            && deferred_arc_is_previous.is_none()
            && (previous_cut.placement == CornerPlacement2::Extension
                || next_cut.placement == CornerPlacement2::Extension)
        {
            Self::retain_single_fragment_extension_cuts(
                previous_fragment,
                &mut previous_cut,
                &mut next_cut,
                CurveOperation2::Fillet,
                policy,
            )?;
        } else {
            if deferred_arc_is_previous != Some(true) && previous_replacement.is_none() {
                Self::retain_corner_cut(
                    &self.fragments()[previous_index],
                    &mut previous_cut,
                    true,
                    CurveOperation2::Fillet,
                    policy,
                )?;
            }
            if deferred_arc_is_previous != Some(false) && next_replacement.is_none() {
                Self::retain_corner_cut(
                    &self.fragments()[next_index],
                    &mut next_cut,
                    false,
                    CurveOperation2::Fillet,
                    policy,
                )?;
            }
        }
        if fragment_count == 1
            && !retained_single_fragment_corner_cuts_are_separated(
                previous_fragment,
                &previous_cut,
                &next_cut,
                CurveOperation2::Fillet,
                policy,
            )?
        {
            return Ok(None);
        }
        let mut candidate_valid = true;
        let inserted = Self::retained_fillet_fragments(
            [
                (
                    &self.fragments()[source_domains[0].clone()],
                    previous_index - source_domains[0].start,
                ),
                (
                    &self.fragments()[source_domains[1].clone()],
                    next_index - source_domains[1].start,
                ),
            ],
            &mut previous_cut,
            &mut next_cut,
            center,
            clockwise,
            retained_frame,
            radius,
            false,
            promoted_parallels[0],
            promoted_parallels[1],
            &mut previous_replacement,
            &mut next_replacement,
            &mut candidate_valid,
            policy,
        )?;
        if !candidate_valid {
            return Ok(None);
        }
        // A deferred native arc may span several charts. Its replacement
        // owns the complete authored side, including any complement cells.
        let previous_index = if previous_replacement.is_some() {
            source_domains[0].start
        } else {
            previous_index
        };
        let next_index = if next_replacement.is_some() {
            source_domains[1].end - 1
        } else {
            next_index
        };
        let rebuilt = self.rebuild_retained_corner(
            previous_index,
            next_index,
            previous_cut,
            next_cut,
            inserted,
            previous_replacement,
            next_replacement,
            CurveOperation2::Fillet,
            policy,
        )?;
        Ok(Some(rebuilt))
    }

    /// Find a certified tangency on a rational chart using the two fillet
    /// halves in order. Omit the anchor, apply the supplied source endpoint
    /// rules and retain the first half with a unique contact. Overlap or a
    /// degenerate projection blocks the query. Nonzero tangent cross or
    /// duplicate contacts within a half contradict the certificate.
    fn retained_deferred_arc_contact_on_rational(
        fillet: &crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
        source: &RationalBezier2,
        deferred: &crate::curve::RetainedDeferredArcFilletContact2,
        allow_source_start: bool,
        allow_source_end: bool,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<RetainedDeferredArcContact2>> {
        let zero = CurveParameter2::from(BezierParameter2::Exact(Real::zero()));
        let one = CurveParameter2::from(BezierParameter2::Exact(Real::one()));
        let circles = [
            fillet.clone(),
            fillet
                .complementary_half()
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?,
        ];
        for (fillet_half, circle) in circles.iter().enumerate() {
            let intersections = circle.certified_tangent_rational_intersections(
                source,
                deferred.source.support(),
                &deferred.source_radius,
                &deferred.signed_center_radius,
                policy,
            );
            let (intersections, parameter_map) = match intersections
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
            {
                Classification::Decided(intersections) => intersections,
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        reason,
                    ));
                }
            };
            let mut retained = None;
            let mut retain_contact = |
                source_parameter: CurveParameter2,
                location: crate::bezier_offset::BezierAlgebraicCuspSemicircleContactLocation2,
                tangent_cross_sign: RealSign,
                point: CurvePoint2,
                fillet_parameter: crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2,
            | -> ExactCurveResult<()> {
                use crate::bezier_offset::BezierAlgebraicCuspSemicircleContactLocation2;

                if tangent_cross_sign != RealSign::Zero {
                    return Err(curve_region_edit_error(
                        CurveOperation2::Fillet,
                        CurveError::Topology(
                            "a certified tangent arc contact had nonzero tangent cross".into(),
                        ),
                    ));
                }
                if (fillet_half == 0
                    && location == BezierAlgebraicCuspSemicircleContactLocation2::Start)
                    || (fillet_half == 1
                        && location == BezierAlgebraicCuspSemicircleContactLocation2::End)
                {
                    return Ok(());
                }
                let order = |boundary: &CurveParameter2| {
                    source_parameter
                        .cmp_by_refinement(boundary, policy)
                        .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))
                        .and_then(|ordering| match ordering {
                            Classification::Decided(ordering) => Ok(ordering),
                            Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                                CurveOperation2::Fillet,
                                CurveFamily2::CircularArc,
                                reason,
                            )),
                        })
                };
                let zero_order = order(&zero)?;
                let one_order = order(&one)?;
                let source_at_start = zero_order == std::cmp::Ordering::Equal;
                let source_at_end = one_order == std::cmp::Ordering::Equal;
                if zero_order == std::cmp::Ordering::Less
                    || one_order == std::cmp::Ordering::Greater
                    || (source_at_start && !allow_source_start)
                    || (source_at_end && !allow_source_end)
                {
                    return Ok(());
                }
                if retained.is_some() {
                    return Err(curve_region_edit_error(
                        CurveOperation2::Fillet,
                        CurveError::Topology(
                            "one tangent arc/Bezier fillet retained multiple circular contacts"
                                .into(),
                        ),
                    ));
                }
                retained = Some(RetainedDeferredArcContact2 {
                    source_parameter,
                    source_at_start,
                    source_at_end,
                    point,
                    fillet_parameter,
                    fillet_half: fillet_half as u8,
                });
                Ok(())
            };
            match intersections {
                crate::bezier_offset::BezierAlgebraicCuspSemicircleRationalIntersections2::SelectedFiber { contacts, overlaps } => {
                    if !overlaps.is_empty() {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        UncertaintyReason::Boundary,
                    ));
                                    }
                    for contact in contacts {
                        retain_contact(
                            CurveParameter2::from_selected_fiber(
                                contact.other_parameter().clone(),
                            ),
                            contact.location(),
                            contact.tangent_cross_sign(),
                            contact.point_evidence().map_err(|cause| {
                                ExactCurveError::invalid(CurveOperation2::Fillet, CurveFamily2::CircularArc, cause)
                            })?,
                            contact.cusp_parameter(),
                        )?;
                    }
                }
                crate::bezier_offset::BezierAlgebraicCuspSemicircleRationalIntersections2::Mapped { contacts, overlaps } => {
                    if !overlaps.is_empty() {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        UncertaintyReason::Boundary,
                    ));
                                    }
                    for contact in contacts {
                        use crate::bezier_offset::BezierAlgebraicCuspSemicircleContactLocation2;

                        let fillet_parameter = match contact.location {
                            BezierAlgebraicCuspSemicircleContactLocation2::Start => {
                                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(
                                    Real::zero(),
                                )
                            }
                            BezierAlgebraicCuspSemicircleContactLocation2::End => {
                                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(
                                    Real::one(),
                                )
                            }
                            BezierAlgebraicCuspSemicircleContactLocation2::Interior => parameter_map
                                .as_ref()
                                .ok_or_else(|| {
                                    curve_region_edit_error(
                                        CurveOperation2::Fillet,
                                        CurveError::Topology(
                                            "an ordinary retained arc contact lost its circle parameter map"
                                                .into(),
                                        ),
                                    )
                                })?
                                .contact_parameter(&contact),
                        };
                        retain_contact(
                            contact.other_parameter.clone(),
                            contact.location,
                            contact.tangent_cross_sign,
                            contact.point,
                            fillet_parameter,
                        )?;
                    }
                }
                crate::bezier_offset::BezierAlgebraicCuspSemicircleRationalIntersections2::DegenerateProjection => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        UncertaintyReason::Predicate,
                    ));
                }
            }
            if retained.is_some() {
                return Ok(retained);
            }
        }
        Ok(None)
    }

    /// Replays the source-circle parameter carried through an exact affine
    /// radial offset. The center solve has already certified incidence on the
    /// offset chart, so the same projective parameter names the source-circle
    /// tangency without asking a resultant solver to rediscover a double root.
    fn retained_preselected_arc_fillet_contact(
        source_fragments: &[BezierSplitFragment2],
        deferred: &crate::curve::RetainedDeferredArcFilletContact2,
        seed: &crate::curve::RetainedArcFilletContactSeed2,
        arc_cut: &mut CornerTrimCut2,
        policy: &CurveContext,
    ) -> ExactCurveResult<RetainedPreselectedArcFilletContact2> {
        let (source_spans, span_index, authored) = match seed.cell {
            crate::curve::RetainedArcFilletContactCell2::Authored(index) => {
                let decomposition = match deferred
                    .source
                    .support()
                    .rational_bezier_decomposition_raw(policy)
                    .map_err(|error| error.with_operation(CurveOperation2::Fillet))?
                {
                    Classification::Decided(decomposition) => decomposition,
                    Classification::Uncertain(reason) => {
                        return Err(ExactCurveError::blocked(
                            CurveOperation2::Fillet,
                            CurveFamily2::CircularArc,
                            reason,
                        ));
                    }
                };
                (
                    Self::circle_evaluators(
                        decomposition.spans().iter().map(|span| span.curve()),
                        CurveOperation2::Fillet,
                    )?,
                    index,
                    true,
                )
            }
            crate::curve::RetainedArcFilletContactCell2::Complement(index) => (
                Self::circle_evaluators(
                    crate::curve::retained_arc_complement_projective_spans(
                        deferred.source.support(),
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        policy,
                    )?
                    .iter(),
                    CurveOperation2::Fillet,
                )?,
                index,
                false,
            ),
        };
        let span = source_spans.get(span_index).ok_or_else(|| {
            curve_region_edit_error(
                CurveOperation2::Fillet,
                CurveError::Topology("a retained arc contact named a missing circle cell".into()),
            )
        })?;
        let source_curve = span.clone();
        let source_parallel = source_curve
            .parallel_left(Real::zero())
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?;
        let source_direction = match real_sign(&deferred.signed_center_radius, policy) {
            Some(sign @ (RealSign::Negative | RealSign::Positive)) => sign,
            Some(RealSign::Zero) => {
                return Err(curve_region_edit_error(
                    CurveOperation2::Fillet,
                    CurveError::Topology(
                        "a preselected arc contact retained a zero offset radius".into(),
                    ),
                ));
            }
            None => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Fillet,
                    CurveFamily2::CircularArc,
                    UncertaintyReason::RealSign,
                ));
            }
        };
        // The center solve already certified this projective parameter and
        // `fillet_cut_from_center` mapped its exact center point radially back
        // to the source circle. Reuse both pieces of evidence, including the
        // compact selected-fiber parameter, rather than solving the same
        // incidence again in a larger field.
        let point = arc_cut.point.clone();
        if let Some(arc) = deferred.source.retained_rational_arc() {
            let replacement = if arc_cut.placement == CornerPlacement2::Extension {
                Some(Self::retained_arc_extension_fragments(
                    source_fragments,
                    arc,
                    arc_cut,
                    Some(seed),
                    deferred.arc_is_previous,
                    CurveOperation2::Fillet,
                    policy,
                )?)
            } else {
                None
            };
            return Ok(RetainedPreselectedArcFilletContact2 {
                replacement,
                source_parallel,
                source_parameter: seed.parameter.clone(),
                source_direction,
            });
        }
        let single_trim = authored && source_spans.len() == 1;
        if single_trim {
            arc_cut.replace_fillet_chart(source_curve, CurveFamily2::CircularArc)?;
        }
        arc_cut.parameter = seed.parameter.clone();
        arc_cut.placement = if authored {
            CornerPlacement2::Trim
        } else {
            CornerPlacement2::Extension
        };
        if single_trim {
            return Ok(RetainedPreselectedArcFilletContact2 {
                replacement: None,
                source_parallel,
                source_parameter: seed.parameter.clone(),
                source_direction,
            });
        }
        arc_cut.replacement = None;
        let boundary_order = |boundary: Real| {
            seed.parameter
                .cmp_by_refinement(
                    &CurveParameter2::from(BezierParameter2::Exact(boundary)),
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))
                .and_then(|order| match order {
                    Classification::Decided(order) => Ok(order),
                    Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        reason,
                    )),
                })
        };
        let endpoint = if boundary_order(Real::zero())? == std::cmp::Ordering::Equal {
            Some(BezierEndpoint::Start)
        } else if boundary_order(Real::one())? == std::cmp::Ordering::Equal {
            Some(BezierEndpoint::End)
        } else {
            None
        };
        let replacement = retained_circular_cut_fragments(
            (!authored).then_some(source_fragments),
            &source_spans,
            span_index,
            &seed.parameter,
            &point,
            endpoint,
            deferred.arc_is_previous,
        )?;
        Ok(RetainedPreselectedArcFilletContact2 {
            replacement: Some(replacement),
            source_parallel,
            source_parameter: seed.parameter.clone(),
            source_direction,
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Locate a deferred circular cut in its original rational chart or a
    /// native arc decomposition. Try complementary charts only for allowed
    /// extensions. Keep the same selected point on the source and fillet.
    /// Return no candidate if the contact is outside the allowed domain.
    fn retained_deferred_arc_fillet_fragments(
        frame: &RetainedFilletFrame2,
        fillet: crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
        center: &CurvePoint2,
        source_fragments: &[BezierSplitFragment2],
        deferred: &crate::curve::RetainedDeferredArcFilletContact2,
        anchor_cut: &mut CornerTrimCut2,
        arc_cut: &mut CornerTrimCut2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<RetainedDeferredArcFilletResult2>> {
        if source_fragments.is_empty() {
            return Err(ExactCurveError::blocked(
                CurveOperation2::Fillet,
                CurveFamily2::CircularArc,
                UncertaintyReason::Unsupported,
            ));
        }
        let rational_arc = deferred.source.retained_rational_arc();
        let source_chart = matches!(
            deferred.domain,
            crate::curve::FilletContactDomain2::SourceChart(_)
        );
        // Existing rational arcs already own their parameter chart. Keep it
        // for contact selection so later incidence replays share the source
        // root instead of joining an independent canonical-circle parameter.
        // Native arcs alone need a rational cell cover.
        let mut spans = if let Some(arc) = rational_arc {
            decided_corner(
                crate::storage::singleton(
                    arc.fragment
                        .rational_curve()
                        .expect("a rational circle chart")
                        .clone(),
                ),
                CurveOperation2::Fillet,
                CurveFamily2::CircularArc,
            )?
        } else {
            let decomposition = match deferred
                .source
                .support()
                .rational_bezier_decomposition_raw(policy)
                .map_err(|error| error.with_operation(CurveOperation2::Fillet))?
            {
                Classification::Decided(decomposition) => decomposition,
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        reason,
                    ));
                }
            };
            Self::circle_evaluators(
                decomposition.spans().iter().map(|span| span.curve()),
                CurveOperation2::Fillet,
            )?
        };
        // The retained center lies on the signed concentric offset circle.
        // Its radial direction locates the source contact without adjoining a
        // second selected parameter just to reject another circular chart.
        // Each canonical chart is shorter than a semicircle. Unknown sides
        // leave the contact to the full certified intersection replay below.
        let radial_sign =
            policy.strict_predicate_pass(|| real_sign(&deferred.signed_center_radius, policy));
        let inside_side = match radial_sign {
            Some(sign @ (RealSign::Positive | RealSign::Negative)) => Some(
                if deferred.source.support().is_clockwise() ^ (sign == RealSign::Negative) {
                    crate::LineSide::Right
                } else {
                    crate::LineSide::Left
                },
            ),
            _ => None,
        };
        let center_side = |endpoint: &Point2| -> CurveResult<Option<crate::LineSide>> {
            policy.strict_predicate_pass(|| {
                let chord = match crate::bezier_offset::BezierAlgebraicChord2::try_new(
                    deferred.source.support().center().clone().into(),
                    endpoint.clone().into(),
                    policy,
                )? {
                    Classification::Decided(chord) => chord,
                    Classification::Uncertain(_) => return Ok(None),
                };
                chord
                    .oriented_support_side(center, policy)
                    .map(|side| match side {
                        Classification::Decided(side) => Some(side),
                        Classification::Uncertain(_) => None,
                    })
            })
        };
        // Canonical circular charts retain the full authored sweep. An internal
        // chart boundary belongs to its following chart; both outer source
        // endpoints remain excluded from a strict corner contact.
        let select_contact =
            |spans: &[RationalBezier2],
             authored: bool|
             -> ExactCurveResult<Option<(usize, RetainedDeferredArcContact2)>> {
                for (index, span) in spans.iter().enumerate() {
                    let include_start = rational_arc.is_some()
                        || index != 0
                        || (authored && source_chart && !deferred.arc_is_previous);
                    let include_end = rational_arc.is_some()
                        || (authored
                            && source_chart
                            && deferred.arc_is_previous
                            && index + 1 == spans.len());
                    // The radial half-plane shortcut requires canonical
                    // cells shorter than a semicircle. An authored rational
                    // chart can cover a major arc; its exact fiber owns
                    // admission without this optional rejection.
                    if let Some(inside_side) = inside_side
                        && (rational_arc.is_none() || !authored)
                    {
                        let outside_side = if inside_side == crate::LineSide::Left {
                            crate::LineSide::Right
                        } else {
                            crate::LineSide::Left
                        };
                        if center_side(span.start())
                            .map_err(|cause| {
                                curve_region_edit_error(CurveOperation2::Fillet, cause)
                            })?
                            .is_some_and(|side| {
                                side != inside_side
                                    && !(include_start && side == crate::LineSide::On)
                            })
                            || center_side(span.end())
                                .map_err(|cause| {
                                    curve_region_edit_error(CurveOperation2::Fillet, cause)
                                })?
                                .is_some_and(|side| {
                                    side != outside_side
                                        && !(include_end && side == crate::LineSide::On)
                                })
                        {
                            continue;
                        }
                    }
                    let Some(contact) = Self::retained_deferred_arc_contact_on_rational(
                        &fillet,
                        span,
                        deferred,
                        include_start,
                        include_end,
                        policy,
                    )?
                    else {
                        continue;
                    };
                    // The signed-radius tangency certificate has one contact on
                    // the source circle; replaying other charts cannot add one.
                    return Ok(Some((index, contact)));
                }
                Ok(None)
            };
        let mut selected = if rational_arc.is_none()
            && source_chart
            && arc_cut.placement == CornerPlacement2::Extension
        {
            None
        } else {
            select_contact(&spans, true)?
        };
        let mut placement = CornerPlacement2::Trim;
        if selected.is_none() {
            if source_chart && arc_cut.placement != CornerPlacement2::Extension {
                // The source inverse already certified this finite location.
                // A coincident fillet endpoint cannot become an extension.
                return Ok(None);
            }
            if deferred.domain.mode() != CurveCornerMode2::TrimOrExtend
                || deferred.source.support().start() == deferred.source.support().end()
            {
                return Ok(None);
            }
            spans = Self::circle_evaluators(
                crate::curve::retained_arc_complement_projective_spans(
                    deferred.source.support(),
                    CurveOperation2::Fillet,
                    CurveFamily2::CircularArc,
                    policy,
                )?
                .iter(),
                CurveOperation2::Fillet,
            )?;
            selected = select_contact(&spans, false)?;
            placement = CornerPlacement2::Extension;
        }
        let Some((span_index, contact)) = selected else {
            return Ok(None);
        };
        // This is the terminal fillet parameter's own point witness. Bind the
        // source cut to it before assembling any circular extension, so path
        // admission reuses the certified tangency instead of comparing two
        // separately evaluated images of the same selected center.
        let retains_source_parameter =
            rational_arc.is_some() || (source_chart && placement == CornerPlacement2::Trim);
        let contact_seed = crate::curve::RetainedArcFilletContactSeed2 {
            cell: if placement == CornerPlacement2::Extension {
                crate::curve::RetainedArcFilletContactCell2::Complement(span_index)
            } else {
                crate::curve::RetainedArcFilletContactCell2::Authored(span_index)
            },
            parameter: contact.source_parameter.clone(),
        };
        let single_trim =
            !retains_source_parameter && placement == CornerPlacement2::Trim && spans.len() == 1;
        if single_trim {
            arc_cut.replace_fillet_chart(spans[0].clone(), CurveFamily2::CircularArc)?;
        }
        arc_cut.point = contact.point.clone();
        let arc_replacement = if let Some(arc) = rational_arc {
            if arc_cut.placement == CornerPlacement2::Extension {
                Some(Self::retained_arc_extension_fragments(
                    source_fragments,
                    arc,
                    arc_cut,
                    Some(&contact_seed),
                    deferred.arc_is_previous,
                    CurveOperation2::Fillet,
                    policy,
                )?)
            } else {
                None
            }
        } else if retains_source_parameter || single_trim {
            None
        } else {
            let endpoint = if contact.source_at_start {
                Some(BezierEndpoint::Start)
            } else if contact.source_at_end {
                Some(BezierEndpoint::End)
            } else {
                None
            };
            arc_cut.replacement = None;
            Some(retained_circular_cut_fragments(
                (placement == CornerPlacement2::Extension).then_some(source_fragments),
                &spans,
                span_index,
                &contact.source_parameter,
                &contact.point,
                endpoint,
                deferred.arc_is_previous,
            )?)
        };
        if !retains_source_parameter {
            arc_cut.parameter = contact.source_parameter;
            arc_cut.placement = placement;
        }
        let crosses_complementary_half = contact.fillet_half != 0;
        let terminal_circle = if crosses_complementary_half {
            fillet
                .complementary_half()
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
        } else {
            fillet.clone()
        };
        let fillet_fragments = Self::publish_retained_circle_fillet(
            frame.anchor_is_previous,
            fillet,
            terminal_circle,
            contact.fillet_parameter,
            crosses_complementary_half,
            Some(contact.point),
            anchor_cut,
            arc_cut,
            policy,
        )?;
        Ok(Some(RetainedDeferredArcFilletResult2 {
            fillet_fragments,
            arc_replacement,
        }))
    }

    /// Recover the tangent relation in traversal order from the center
    /// solve, or evaluate it against a represented or chord normal. Only
    /// the latter path applies the companion reversal here. A policy
    /// mismatch or an unavailable required sign prevents publication.
    fn retained_fillet_sweep(
        frame: &RetainedFilletFrame2,
        other_parallel: &BezierParallel2,
        other_parameter: &CurveParameter2,
        other_reversed: bool,
        fillet_clockwise: bool,
        policy: &CurveContext,
    ) -> ExactCurveResult<(u8, RealSign, Option<RealSign>)> {
        let (tangent_cross, tangent_dot) = if let Some(relation) = frame.anchor_evidence.as_ref() {
            (relation.cross, relation.dot)
        } else {
            let relation = |cross: bool| -> ExactCurveResult<RealSign> {
                let classification = match &frame.radial_frame {
                    RetainedFilletRadialFrame2::RepresentedUnitNormal(unit_normal) => {
                        let line_tangent = (unit_normal.1.clone(), -unit_normal.0.clone());
                        other_parallel
                            .vector_tangent_cross_and_dot_signs(
                                other_parameter,
                                &line_tangent.0,
                                &line_tangent.1,
                                policy,
                            )
                            .map(|classification| {
                                classification.map(
                                    |(cross_sign, dot_sign)| {
                                        if cross { cross_sign } else { dot_sign }
                                    },
                                )
                            })
                    }
                    RetainedFilletRadialFrame2::ChordNormal {
                        anchor,
                        policy: frame_policy,
                    } => {
                        if frame_policy != policy {
                            return Err(curve_region_edit_error(
                                CurveOperation2::Fillet,
                                CurveError::Topology(
                                    "a chord-normal fillet sweep crossed predicate policies".into(),
                                ),
                            ));
                        }
                        if let Some(tangent) = anchor.certified_unit_tangent().or_else(|| {
                            anchor
                                .certified_axis_direction()
                                .map(BezierAlgebraicChordAxisDirection2::unit_tangent)
                        }) {
                            other_parallel
                                .vector_tangent_cross_and_dot_signs(
                                    other_parameter,
                                    &tangent.0,
                                    &tangent.1,
                                    policy,
                                )
                                .map(|classification| {
                                    classification.map(
                                        |(cross_sign, dot_sign)| {
                                            if cross { cross_sign } else { dot_sign }
                                        },
                                    )
                                })
                        } else {
                            let zero = Real::zero();
                            let one = Real::one();
                            anchor.tangent_cross_dot_parallel_linear_combination_sign(
                                other_parallel,
                                other_parameter,
                                if cross { &one } else { &zero },
                                if cross { &zero } else { &one },
                                policy,
                            )
                        }
                    }
                    _ => {
                        return Err(ExactCurveError::blocked(
                            CurveOperation2::Fillet,
                            CurveFamily2::RationalBezier,
                            UncertaintyReason::Unsupported,
                        ));
                    }
                }
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?;
                match classification {
                    Classification::Decided(sign) => Ok(sign),
                    Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::RationalBezier,
                        reason,
                    )),
                }
            };
            let (mut tangent_cross, mut tangent_dot) = (relation(true)?, relation(false)?);
            if other_reversed {
                tangent_cross = exact_sign_reverse(tangent_cross);
                tangent_dot = exact_sign_reverse(tangent_dot);
            }
            (Some(tangent_cross), Some(tangent_dot))
        };
        let (halves, cross) = Self::retained_fillet_sweep_from_tangent_relation(
            tangent_cross,
            tangent_dot,
            fillet_clockwise,
            CurveFamily2::RationalBezier,
        )?;
        Ok((halves, cross, tangent_dot))
    }

    /// Choose one half for a minor turn or a diameter, two for a major
    /// turn. Parallel tangents require a dot sign to distinguish antipodal
    /// contacts from incompatible equal directions.
    fn retained_fillet_sweep_from_tangent_relation(
        tangent_cross: Option<RealSign>,
        tangent_dot: Option<RealSign>,
        fillet_clockwise: bool,
        family: CurveFamily2,
    ) -> ExactCurveResult<(u8, RealSign)> {
        let undecided = || {
            ExactCurveError::blocked(
                CurveOperation2::Fillet,
                family,
                UncertaintyReason::Predicate,
            )
        };
        let tangent_cross = tangent_cross.ok_or_else(undecided)?;
        let sweep_halves = match (fillet_clockwise, tangent_cross) {
            (false, RealSign::Positive) | (true, RealSign::Negative) => 1_u8,
            (false, RealSign::Negative) | (true, RealSign::Positive) => 2_u8,
            (_, RealSign::Zero) if tangent_dot.is_none() => return Err(undecided()),
            (_, RealSign::Zero) if tangent_dot == Some(RealSign::Negative) => 1_u8,
            (_, RealSign::Zero) if tangent_dot == Some(RealSign::Positive) => {
                return Err(curve_region_edit_error(
                    CurveOperation2::Fillet,
                    CurveError::Topology(
                        "distinct fillet contacts retained the same oriented tangent".into(),
                    ),
                ));
            }
            (_, RealSign::Zero) => {
                return Err(curve_region_edit_error(
                    CurveOperation2::Fillet,
                    CurveError::Topology(
                        "regular fillet tangents had zero cross and dot products".into(),
                    ),
                ));
            }
        };
        Ok((sweep_halves, tangent_cross))
    }

    #[allow(clippy::too_many_arguments)]
    /// Publishes every retained selected-circle fillet through one exact
    /// one- or two-half representation. A supplied terminal point preserves
    /// correlated source-contact evidence; otherwise the terminal circle owns
    /// exact point recovery from its selected angular parameter.
    /// Reserve the whole sweep first. Each half stores ascending source
    /// parameters, with a traversal flag and both tangent endpoints.
    /// Reverse the half order when the anchor follows the terminal.
    fn publish_retained_circle_fillet(
        anchor_is_previous: bool,
        fillet: crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
        terminal_circle: crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
        terminal_parameter: crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2,
        crosses_complementary_half: bool,
        terminal_point: Option<CurvePoint2>,
        anchor_cut: &mut CornerTrimCut2,
        terminal_cut: &mut CornerTrimCut2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<BezierSplitFragment2>> {
        terminal_cut.point = if let Some(point) = terminal_point {
            point
        } else {
            match terminal_parameter
                .coincident_point_evidence(&terminal_circle, policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
            {
                Classification::Decided(Some(point)) => point,
                Classification::Decided(None) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        UncertaintyReason::Unsupported,
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        reason,
                    ));
                }
            }
        };
        anchor_cut.point = match fillet
            .start_point_evidence(policy)
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
        {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Fillet,
                    CurveFamily2::CircularArc,
                    reason,
                ));
            }
        };

        let zero =
            crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::zero());
        let mut fragments = decided_corner(
            crate::storage::workspace(1 + usize::from(crosses_complementary_half)),
            CurveOperation2::Fillet,
            CurveFamily2::CircularArc,
        )?;
        let mut append = |half, end| -> ExactCurveResult<()> {
            let piece = crate::BezierAlgebraicCuspSemicircleFragment2::from_certified_range(
                half,
                zero.clone(),
                end,
                !anchor_is_previous,
                policy,
            )
            .and_then(
                crate::BezierAlgebraicCuspSemicircleFragment2::with_certified_tangent_endpoints,
            )
            .map_err(|cause| {
                ExactCurveError::invalid(CurveOperation2::Fillet, CurveFamily2::CircularArc, cause)
            })?;
            fragments.push(BezierSplitFragment2::AlgebraicCuspSemicircle(piece));
            Ok(())
        };
        if crosses_complementary_half {
            append(
                fillet,
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one()),
            )?;
            append(terminal_circle, terminal_parameter)?;
        } else {
            append(fillet, terminal_parameter)?;
        }
        if !anchor_is_previous {
            fragments.reverse();
        }
        Ok(fragments)
    }

    #[allow(clippy::too_many_arguments)]
    /// Bind the companion parameter to the selected terminal half.
    /// Source derivative scale and reversal determine the radial side.
    /// Keep the local tangent map for selected normal frames. Other
    /// interior contacts use the promoted parallel parameter map.
    /// A stationary companion or an undecided sign blocks that construction.
    fn retained_parallel_fillet_fragments(
        frame: &RetainedFilletFrame2,
        fillet: crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
        other_parallel: &BezierParallel2,
        other_parameter: CurveParameter2,
        other_reversed: bool,
        fillet_clockwise: bool,
        anchor_cut: &mut CornerTrimCut2,
        other_cut: &mut CornerTrimCut2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<BezierSplitFragment2>> {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record("hypercurve", "curve-region-fillet-parallel", "entered");
        other_cut.parameter = other_parameter.clone();
        let (sweep_halves, tangent_cross, tangent_dot) = Self::retained_fillet_sweep(
            frame,
            other_parallel,
            &other_parameter,
            other_reversed,
            fillet_clockwise,
            policy,
        )?;
        #[cfg(feature = "dispatch-trace")]
        {
            let sign = |sign| match sign {
                RealSign::Negative => "negative",
                RealSign::Zero => "zero",
                RealSign::Positive => "positive",
            };
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-fillet-parallel-sweep",
                if sweep_halves == 1 {
                    "one-half"
                } else {
                    "two-halves"
                },
            );
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-fillet-parallel-cross",
                sign(tangent_cross),
            );
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-fillet-parallel-dot",
                tangent_dot.map_or("undecided", sign),
            );
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-fillet-parallel-anchor",
                if frame.anchor_is_previous {
                    "previous"
                } else {
                    "next"
                },
            );
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-fillet-parallel-direction",
                match (fillet_clockwise, other_reversed) {
                    (false, false) => "ccw-forward",
                    (false, true) => "ccw-reversed",
                    (true, false) => "cw-forward",
                    (true, true) => "cw-reversed",
                },
            );
        }
        let terminal_circle = if sweep_halves == 2 {
            fillet
                .complementary_half()
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
        } else {
            fillet.clone()
        };
        let fillet_parameter = if terminal_circle.uses_selected_parallel_normal_frame()
            || terminal_circle.uses_selected_chord_normal_frame()
        {
            let derivative_scale = match other_parallel
                .parallel_derivative_scale_sign(&other_parameter, policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
            {
                Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
                Classification::Decided(RealSign::Zero) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::RationalBezier,
                        UncertaintyReason::Boundary,
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::RationalBezier,
                        reason,
                    ));
                }
            };
            let traversal_agrees_with_source =
                (derivative_scale == RealSign::Positive) != other_reversed;
            // `fillet_clockwise` follows the locally published circle from
            // anchor to companion. Anchoring on the next boundary carrier
            // reverses that traversal, but it does not reverse the common
            // offset side on which the center was solved.
            let common_offset_clockwise = if frame.anchor_is_previous {
                fillet_clockwise
            } else {
                !fillet_clockwise
            };
            let signed_offset_sign = if common_offset_clockwise {
                RealSign::Negative
            } else {
                RealSign::Positive
            };
            let other_radial_sign = if traversal_agrees_with_source {
                exact_sign_reverse(signed_offset_sign)
            } else {
                signed_offset_sign
            };
            #[cfg(feature = "dispatch-trace")]
            {
                let sign = |value| match value {
                    RealSign::Negative => "negative",
                    RealSign::Zero => "zero",
                    RealSign::Positive => "positive",
                };
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "curve-region-fillet-parallel-derivative-scale",
                    sign(derivative_scale),
                );
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "curve-region-fillet-parallel-other-radial",
                    sign(other_radial_sign),
                );
            }
            // The solve uses traversal tangents. The angular map multiplies
            // source cross and dot signs by the two signed radii. Undo that
            // orientation here using the original anchor, before any half
            // switch negates the terminal chart's starting radius.
            let anchor_radial_sign =
                real_sign(fillet.radial_distance(), policy).ok_or_else(|| {
                    ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        UncertaintyReason::RealSign,
                    )
                })?;
            let orientation = exact_sign_product(anchor_radial_sign, other_radial_sign);
            let source_sign = |sign| exact_sign_product(orientation, sign);
            match terminal_circle
                .certified_selected_parallel_contact_parameter(
                    other_parallel.clone(),
                    other_parameter.clone(),
                    if tangent_cross == RealSign::Zero {
                        crate::bezier_offset::BezierAlgebraicCuspSemicircleContactLocation2::End
                    } else {
                        crate::bezier_offset::BezierAlgebraicCuspSemicircleContactLocation2::Interior
                    },
                    other_radial_sign,
                    source_sign(tangent_cross),
                    tangent_dot.map(source_sign),
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
            {
                Classification::Decided(parameter) => parameter,
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::RationalBezier,
                        reason,
                    ));
                }
            }
        } else if tangent_cross == RealSign::Zero {
            crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one())
        } else {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-fillet-parallel",
                "general-parameter-map",
            );
            let parameter_map = match terminal_circle
                .parallel_parameter_map(other_parallel, policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
            {
                Classification::Decided(parameter_map) => parameter_map,
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::RationalBezier,
                        reason,
                    ));
                }
            };
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-fillet-parallel",
                "parameter-map-decided",
            );
            let native_parameter = retained_corner_decision(
                other_parameter
                    .promoted_bezier_parameter_complete(policy)
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?,
                CurveOperation2::Fillet,
            )?;
            parameter_map.certified_interior_tangent_parameter(native_parameter)
        };
        Self::publish_retained_circle_fillet(
            frame.anchor_is_previous,
            fillet,
            terminal_circle,
            fillet_parameter,
            sweep_halves == 2,
            None,
            anchor_cut,
            other_cut,
            policy,
        )
    }

    /// Reconstructs a selected line, analytic, or circular/chord fillet from
    /// the center contact retained by the offset solver.
    ///
    /// Represented and analytic selected-normal frames map the chord cut
    /// directly. A concentric circular frame rejoins the authoritative
    /// selected-circle/chord incidence kernel and selects the already-authored
    /// chord cut; it does not introduce another family solver.
    fn retained_chord_fillet_fragments(
        frame: &RetainedFilletFrame2,
        fillet: crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
        chord: &crate::BezierAlgebraicChord2,
        fillet_clockwise: bool,
        anchor_cut: &mut CornerTrimCut2,
        chord_cut: &mut CornerTrimCut2,
        candidate_valid: &mut bool,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<BezierSplitFragment2>> {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record("hypercurve", "curve-region-fillet-chord", "entered");
        let Some(relation) = frame.anchor_evidence.as_ref() else {
            // Explicit center/contact constraints need not have a pair-solve
            // tangent record. Recheck the terminal contact on the constructed
            // circle, then invert its exact half chart. Its traversal already
            // encodes the requested fillet side; the selected point owns the
            // choice between one and two half charts.
            match policy
                .strict_predicate_pass(|| {
                    fillet.retained_point_incidence_sign(&chord_cut.point, policy)
                })
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
            {
                Classification::Decided(RealSign::Zero) => {}
                Classification::Decided(_) => {
                    return Err(curve_region_edit_error(
                        CurveOperation2::Fillet,
                        CurveError::Topology(
                            "a constrained fillet contact was absent from its circle".into(),
                        ),
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        reason,
                    ));
                }
            }
            let parameter = match fillet
                .parameter_at_certified_incident_point(&chord_cut.point, policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
            {
                Classification::Decided(parameter) => parameter,
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        reason,
                    ));
                }
            };
            let crosses_complementary_half = parameter.is_algebraic_cusp_complement();
            let terminal_circle = if crosses_complementary_half {
                fillet
                    .complementary_half()
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
            } else {
                fillet.clone()
            };
            return Self::publish_retained_circle_fillet(
                frame.anchor_is_previous,
                fillet,
                terminal_circle,
                parameter
                    .as_algebraic_cusp()
                    .expect("circle angular inversion returns its own parameter")
                    .clone(),
                crosses_complementary_half,
                Some(chord_cut.point.clone()),
                anchor_cut,
                chord_cut,
                policy,
            );
        };
        let (tangent_cross, tangent_dot) = match (relation.cross, relation.dot) {
            (Some(cross), Some(dot)) => (cross, dot),
            _ => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Fillet,
                    CurveFamily2::RationalBezier,
                    UncertaintyReason::Predicate,
                ));
            }
        };
        let (sweep_halves, tangent_cross) = Self::retained_fillet_sweep_from_tangent_relation(
            Some(tangent_cross),
            Some(tangent_dot),
            fillet_clockwise,
            CurveFamily2::RationalBezier,
        )?;
        let terminal_circle = if sweep_halves == 2 {
            fillet
                .complementary_half()
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
        } else {
            fillet.clone()
        };
        let fillet_parameter = if tangent_cross == RealSign::Zero {
            crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one())
        } else {
            let parameter = match &frame.radial_frame {
                RetainedFilletRadialFrame2::RepresentedUnitNormal(unit_normal) => {
                    let anchor_tangent = (unit_normal.1.clone(), -unit_normal.0.clone());
                    terminal_circle.certified_chord_normal_contact_parameter(
                        crate::bezier_offset::BezierSelectedChordNormalAnchor2::Represented(
                            anchor_tangent,
                        ),
                        chord.clone(),
                        chord_cut.point.clone(),
                        frame.radial_distance.clone(),
                        false,
                        policy,
                    )
                    .map(|classification| classification.map(Some))
                }
                RetainedFilletRadialFrame2::ChordNormal { anchor, .. } => terminal_circle
                    .certified_chord_normal_contact_parameter(
                        crate::bezier_offset::BezierSelectedChordNormalAnchor2::RetainedChord(
                            anchor.clone(),
                        ),
                        chord.clone(),
                        chord_cut.point.clone(),
                        frame.radial_distance.clone(),
                        false,
                        policy,
                    )
                    .map(|classification| classification.map(Some)),
                RetainedFilletRadialFrame2::ParallelNormal { .. } => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "curve-region-fillet-chord-frame",
                        "parallel-normal",
                    );
                    terminal_circle.certified_selected_chord_parallel_normal_contact_parameter(
                        chord.clone(),
                        chord_cut.point.clone(),
                        frame.radial_distance.clone(),
                        tangent_cross,
                        policy,
                    )
                    .map(|classification| classification.map(Some))
                }
                RetainedFilletRadialFrame2::SelectedConcentric { .. } => terminal_circle
                    .certified_selected_chord_retained_contact_parameter(
                        chord.clone(),
                        chord_cut.point.clone(),
                        frame.radial_distance.clone(),
                        policy,
                    ),
                RetainedFilletRadialFrame2::ConcentricArc { .. }
                    if terminal_circle.uses_selected_radial_frame() =>
                {
                    terminal_circle.certified_selected_chord_retained_contact_parameter(
                        chord.clone(),
                        chord_cut.point.clone(),
                        frame.radial_distance.clone(),
                        policy,
                    )
                }
                RetainedFilletRadialFrame2::ConcentricArc { .. } => {
                    let expected_parameter = chord_cut
                        .parameter
                        .as_algebraic_chord()
                        .cloned()
                        .ok_or_else(|| {
                            ExactCurveError::blocked(
                                CurveOperation2::Fillet,
                                CurveFamily2::RationalBezier,
                                UncertaintyReason::Unsupported,
                            )
                        })?;
                    let contacts = match terminal_circle
                        .chord_intersections(chord, policy)
                        .map_err(|cause| {
                            curve_region_edit_error(CurveOperation2::Fillet, cause)
                        })? {
                        Classification::Decided(
                            contacts,
                        ) => contacts,
                        Classification::Uncertain(reason) => {
                            return Err(ExactCurveError::blocked(
                                CurveOperation2::Fillet,
                                CurveFamily2::RationalBezier,
                                reason,
                            ));
                        }
                    };
                    let mut selected = None;
                    for contact in contacts {
                        let parameter_order = contact
                            .chord_parameter
                            .cmp_by_refinement(&expected_parameter, policy)
                            .map_err(|cause| {
                                curve_region_edit_error(CurveOperation2::Fillet, cause)
                            })?;
                        let same_point = policy.strict_predicate_pass(|| {
                            contact.point.same_point(&chord_cut.point, policy)
                        });
                        match (parameter_order, same_point) {
                            (
                                Classification::Decided(std::cmp::Ordering::Equal),
                                _,
                            )
                            | (_, Classification::Decided(true)) => {
                                if selected.replace(contact.cusp_parameter).is_some() {
                                    return Err(curve_region_edit_error(
                                        CurveOperation2::Fillet,
                                        CurveError::Topology(
                                            "one circular/chord fillet cut mapped to multiple circle contacts"
                                                .into(),
                                        ),
                                    ));
                                }
                                chord_cut.parameter = CurveParameter2::from_algebraic_chord(
                                    contact.chord_parameter,
                                );
                            }
                            (Classification::Decided(_), Classification::Decided(false)) => {}
                            (Classification::Uncertain(reason), _)
                            | (_, Classification::Uncertain(reason)) => {
                                return Err(ExactCurveError::blocked(
                                    CurveOperation2::Fillet,
                                    CurveFamily2::RationalBezier,
                                    reason,
                                ));
                            }
                        }
                    }
                    Ok(match selected {
                        Some(parameter) => Classification::Decided(Some(parameter)),
                        None => {
                            return Err(curve_region_edit_error(
                                CurveOperation2::Fillet,
                                CurveError::Topology(
                                    "the authored circular/chord fillet cut was absent from the selected circle"
                                        .into(),
                                ),
                            ));
                        }
                    })
                }
            }
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?;
            match parameter {
                Classification::Decided(Some(parameter)) => parameter,
                Classification::Decided(None) => {
                    *candidate_valid = false;
                    return Ok(Vec::new());
                }
                Classification::Uncertain(reason) => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "curve-region-fillet-chord-parameter",
                        match reason {
                            UncertaintyReason::StorageUnavailable => "storage-unavailable",
                            UncertaintyReason::BudgetExhausted => "budget-exhausted",
                            UncertaintyReason::Unsupported => "unsupported",
                            UncertaintyReason::Predicate => "predicate",
                            UncertaintyReason::Ordering => "ordering",
                            UncertaintyReason::RealSign => "real-sign",
                            UncertaintyReason::Boundary => "boundary",
                        },
                    );
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::RationalBezier,
                        reason,
                    ));
                }
            }
        };
        Self::publish_retained_circle_fillet(
            frame.anchor_is_previous,
            fillet,
            terminal_circle,
            fillet_parameter,
            sweep_halves == 2,
            None,
            anchor_cut,
            chord_cut,
            policy,
        )
    }

    #[allow(clippy::too_many_arguments)]
    /// Reconstructs the selected analytic/circular carrier-switch fillet from
    /// the same mapped contact that solved its center.
    ///
    /// The analytic anchor supplies the fillet's selected-normal frame. The
    /// trimmed circular companion keeps the original two-normal contact map at
    /// its endpoint, so angular ordering is replayed without invoking the
    /// general two-circle resultant or materializing either selected point.
    fn retained_parallel_cusp_fillet_fragments(
        frame: &RetainedFilletFrame2,
        fillet: crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
        companion: &crate::BezierAlgebraicCuspSemicircleFragment2,
        companion_parameter: crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2,
        companion_at_start: bool,
        anchor_parallel: &BezierParallel2,
        anchor_parameter: &CurveParameter2,
        source_direction: RealSign,
        companion_radial_sign: RealSign,
        fillet_clockwise: bool,
        anchor_cut: &mut CornerTrimCut2,
        companion_cut: &mut CornerTrimCut2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<BezierSplitFragment2>> {
        let evidence = frame.anchor_evidence.as_ref();
        let (sweep_halves, tangent_cross) = Self::retained_fillet_sweep_from_tangent_relation(
            evidence.and_then(|relation| relation.cross),
            evidence.and_then(|relation| relation.dot),
            fillet_clockwise,
            CurveFamily2::CircularArc,
        )?;
        let terminal_circle = if sweep_halves == 2 {
            fillet
                .complementary_half()
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
        } else {
            fillet.clone()
        };
        let contact_parameter = if tangent_cross == RealSign::Zero {
            crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one())
        } else {
            let complementary_companion;
            let zero =
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::zero());
            let one =
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one());
            let companion_is_complement = companion_cut.parameter.is_algebraic_cusp_complement();
            let (companion_circle, companion_start, companion_end) = if companion_is_complement {
                complementary_companion = companion
                    .semicircle()
                    .complementary_half()
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?;
                (&complementary_companion, &zero, &one)
            } else {
                (
                    companion.semicircle(),
                    companion.start_parameter(),
                    companion.end_parameter(),
                )
            };
            let (start, end) = match (companion_at_start, companion.is_reversed()) {
                (true, false) | (false, true) => {
                    (companion_parameter.clone(), companion_end.clone())
                }
                (true, true) | (false, false) => {
                    (companion_start.clone(), companion_parameter.clone())
                }
            };
            let trimmed_companion =
                crate::BezierAlgebraicCuspSemicircleFragment2::from_certified_range(
                    companion_circle.clone(),
                    start,
                    end,
                    companion.is_reversed(),
                    policy,
                )
                .map_err(|cause| {
                    ExactCurveError::invalid(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        cause,
                    )
                })?;
            let terminal_radial_sign = match real_sign(terminal_circle.radial_distance(), policy) {
                Some(sign @ (RealSign::Negative | RealSign::Positive)) => sign,
                Some(RealSign::Zero) => {
                    return Err(curve_region_edit_error(
                        CurveOperation2::Fillet,
                        CurveError::Topology(
                            "a retained carrier-switch fillet terminal circle collapsed".into(),
                        ),
                    ));
                }
                None => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        UncertaintyReason::RealSign,
                    ));
                }
            };
            let radial_product_sign = exact_sign_product(
                exact_sign_product(terminal_radial_sign, source_direction),
                companion_radial_sign,
            );
            match terminal_circle
                .certified_selected_circular_tangent_contact_parameter(
                    trimmed_companion,
                    companion_at_start,
                    anchor_parallel.clone(),
                    anchor_parameter.clone(),
                    source_direction,
                    radial_product_sign,
                    companion_cut.point.clone(),
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
            {
                Classification::Decided(parameter) => parameter,
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        reason,
                    ));
                }
            }
        };
        Self::publish_retained_circle_fillet(
            frame.anchor_is_previous,
            fillet,
            terminal_circle,
            contact_parameter,
            sweep_halves == 2,
            None,
            anchor_cut,
            companion_cut,
            policy,
        )
    }

    /// Publishes a fillet whose center is a genuinely two-field selected
    /// circle-pair contact. The start radial is retained by the fillet circle
    /// frame and the terminal angular parameter reuses that same pair map;
    /// neither endpoint requires a reconstructed Cartesian field.
    fn retained_pair_cusp_fillet_fragments(
        frame: &RetainedFilletFrame2,
        fillet: crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
        companion: &crate::BezierAlgebraicCuspSemicircleFragment2,
        fillet_clockwise: bool,
        anchor_cut: &mut CornerTrimCut2,
        companion_cut: &mut CornerTrimCut2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<BezierSplitFragment2>> {
        let relation = frame.anchor_evidence.as_ref().ok_or_else(|| {
            ExactCurveError::blocked(
                CurveOperation2::Fillet,
                CurveFamily2::CircularArc,
                UncertaintyReason::Predicate,
            )
        })?;
        let cross = if frame.anchor_is_previous {
            relation.cross
        } else {
            relation.cross.map(exact_sign_reverse)
        };
        let (sweep_halves, tangent_cross) = Self::retained_fillet_sweep_from_tangent_relation(
            cross,
            relation.dot,
            fillet_clockwise,
            CurveFamily2::CircularArc,
        )?;
        let terminal_circle = if sweep_halves == 2 {
            fillet
                .complementary_half()
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
        } else {
            fillet.clone()
        };
        let complementary_companion;
        let companion_circle = if companion_cut.parameter.is_algebraic_cusp_complement() {
            complementary_companion = companion
                .semicircle()
                .complementary_half()
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?;
            &complementary_companion
        } else {
            companion.semicircle()
        };
        let contact_parameter = if tangent_cross == RealSign::Zero {
            crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one())
        } else {
            match terminal_circle
                .certified_selected_pair_contact_parameter(companion_circle, policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
            {
                Classification::Decided(Some(parameter)) => parameter,
                Classification::Decided(None) => {
                    // The retained pair contact belongs to the other rational
                    // half-chart. Fall back to the exact full-circle selector,
                    // which owns complementary-half and diameter assignment.
                    return Self::retained_concentric_cusp_fillet_fragments(
                        frame,
                        fillet,
                        companion,
                        anchor_cut,
                        companion_cut,
                        policy,
                    );
                }
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        reason,
                    ));
                }
            }
        };
        Self::publish_retained_circle_fillet(
            frame.anchor_is_previous,
            fillet,
            terminal_circle,
            contact_parameter,
            sweep_halves == 2,
            None,
            anchor_cut,
            companion_cut,
            policy,
        )
    }

    /// Publishes a fillet anchored on a represented circular carrier and
    /// terminating on a selected circle. Both half charts are queried, with
    /// deterministic diameter ownership, so major sweeps and complementary
    /// source-circle extension use the same exact circle-pair authority.
    fn retained_concentric_cusp_fillet_fragments(
        frame: &RetainedFilletFrame2,
        fillet: crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
        companion: &crate::BezierAlgebraicCuspSemicircleFragment2,
        anchor_cut: &mut CornerTrimCut2,
        companion_cut: &mut CornerTrimCut2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<BezierSplitFragment2>> {
        let complementary_companion;
        let companion_is_complement = companion_cut.parameter.is_algebraic_cusp_complement();
        let companion_circle = if companion_is_complement {
            complementary_companion = companion
                .semicircle()
                .complementary_half()
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?;
            &complementary_companion
        } else {
            companion.semicircle()
        };
        if companion_cut.parameter.as_algebraic_cusp().is_none() {
            return Err(ExactCurveError::blocked(
                CurveOperation2::Fillet,
                CurveFamily2::CircularArc,
                UncertaintyReason::Unsupported,
            ));
        }
        let fillet_halves = [
            fillet.clone(),
            fillet
                .complementary_half()
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?,
        ];
        let endpoint = |location| match location {
            crate::bezier_offset::BezierAlgebraicCuspSemicircleContactLocation2::Start => {
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::zero())
            }
            crate::bezier_offset::BezierAlgebraicCuspSemicircleContactLocation2::End => {
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one())
            }
            crate::bezier_offset::BezierAlgebraicCuspSemicircleContactLocation2::Interior => {
                unreachable!("endpoint-only pair contacts are not interior")
            }
        };
        let mut selected = None;
        for (fillet_half, circle) in fillet_halves.iter().enumerate() {
            let intersections = match circle
                .pair_intersections(companion_circle, policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
            {
                Classification::Decided(intersections) => intersections,
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        reason,
                    ));
                }
            };
            let mut contacts = Vec::new();
            match intersections {
                crate::bezier_offset::BezierAlgebraicCuspSemicirclePairIntersections2::Contacts {
                    contacts: pair_contacts,
                    parameter_map,
                } => {
                    decided_corner(crate::storage::reserve_for_append(&mut contacts,pair_contacts.len()),CurveOperation2::Fillet,CurveFamily2::CircularArc)?;
                    for contact in pair_contacts {
                        contacts.push((
                            parameter_map.first_contact_parameter(&contact),
                            parameter_map.second_contact_parameter(&contact),
                            contact.first_location,
                        ));
                    }
                }
                crate::bezier_offset::BezierAlgebraicCuspSemicirclePairIntersections2::EndpointContacts(
                    pair_contacts,
                ) => {
                    decided_corner(crate::storage::reserve_for_append(&mut contacts,pair_contacts.len()),CurveOperation2::Fillet,CurveFamily2::CircularArc)?;
                    for contact in pair_contacts {
                        contacts.push((
                            endpoint(contact.first_location),
                            endpoint(contact.second_location),
                            contact.first_location,
                        ));
                    }
                }
                crate::bezier_offset::BezierAlgebraicCuspSemicirclePairIntersections2::NoContacts => {}
                crate::bezier_offset::BezierAlgebraicCuspSemicirclePairIntersections2::Overlap(_) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        UncertaintyReason::Boundary,
                    ));
                }
            }
            for (fillet_parameter, companion_parameter, fillet_location) in contacts {
                // The base half owns the non-anchor diameter point; the
                // complement owns neither shared endpoint.
                if fillet_location
                    == crate::bezier_offset::BezierAlgebraicCuspSemicircleContactLocation2::Start
                    || (fillet_half == 1
                        && fillet_location
                            == crate::bezier_offset::BezierAlgebraicCuspSemicircleContactLocation2::End)
                {
                    continue;
                }
                if selected.is_some() {
                    return Err(curve_region_edit_error(
                        CurveOperation2::Fillet,
                        CurveError::Topology(
                            "one retained circle tangency occupied multiple full-circle cells"
                                .into(),
                        ),
                    ));
                }
                selected = Some((fillet_half, fillet_parameter, companion_parameter));
            }
        }
        let Some((fillet_half, fillet_parameter, companion_parameter)) = selected else {
            return Err(curve_region_edit_error(
                CurveOperation2::Fillet,
                CurveError::Topology(
                    "a retained fillet lost its certified selected-circle tangency".into(),
                ),
            ));
        };
        companion_cut.parameter = if companion_is_complement {
            CurveParameter2::from_algebraic_cusp_complement(companion_parameter)
        } else {
            CurveParameter2::from_algebraic_cusp(companion_parameter)
        };
        Self::publish_retained_circle_fillet(
            frame.anchor_is_previous,
            fillet,
            fillet_halves[fillet_half].clone(),
            fillet_parameter,
            fillet_half != 0,
            None,
            anchor_cut,
            companion_cut,
            policy,
        )
    }

    /// Clips the existing two half charts of a certified fillet circle. Reuse
    /// contact parameters when their source shares the chart; unrelated exact
    /// contact evidence enters through the same certified circle inverse.
    /// A refused chart proof stops before the inverse can replace it.
    fn selected_circle_arc_fragments(
        circle: &crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
        contacts: [(&BezierSplitFragment2, &CornerTrimCut2); 2],
        clockwise: bool,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<BezierSplitFragment2>> {
        use crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2 as Parameter;
        let invalid = |cause| curve_region_edit_error(CurveOperation2::Fillet, cause);
        let blocked = |reason| {
            ExactCurveError::blocked(CurveOperation2::Fillet, CurveFamily2::CircularArc, reason)
        };
        let parameter = |(fragment, cut): (&BezierSplitFragment2, &CornerTrimCut2)| {
            if let BezierSplitFragment2::AlgebraicCuspSemicircle(source) = fragment
                && let Some(parameter) = cut.parameter.as_algebraic_cusp()
                && let Some(complementary) = ExactCurveError::decided_for(
                    CurveOperation2::Fillet,
                    CurveFamily2::CircularArc,
                    crate::policy::optional_specialization(policy.strict_predicate_pass(|| {
                        circle.shared_frame_chart_relation(source.semicircle(), policy)
                    })),
                )?
            {
                return Ok((
                    complementary ^ cut.parameter.is_algebraic_cusp_complement(),
                    parameter.clone(),
                ));
            }
            let parameter = match circle
                .parameter_at_certified_incident_point(&cut.point, policy)
                .map_err(invalid)?
            {
                Classification::Decided(parameter) => parameter,
                Classification::Uncertain(reason) => return Err(blocked(reason)),
            };
            Ok((
                parameter.is_algebraic_cusp_complement(),
                parameter
                    .as_algebraic_cusp()
                    .expect("a circle inverse retains its half-chart parameter")
                    .clone(),
            ))
        };
        let reversed = clockwise != circle.is_clockwise();
        let [start, end] = if reversed {
            [parameter(contacts[1])?, parameter(contacts[0])?]
        } else {
            [parameter(contacts[0])?, parameter(contacts[1])?]
        };
        let mut fragments = decided_corner(
            crate::storage::workspace(3),
            CurveOperation2::Fillet,
            CurveFamily2::CircularArc,
        )?;
        let mut push = |complementary, start: Parameter, end: Parameter| {
            match start.cmp_by_refinement(&end, policy).map_err(invalid)? {
                Classification::Decided(std::cmp::Ordering::Equal) => return Ok(()),
                Classification::Decided(std::cmp::Ordering::Less) => (),
                Classification::Decided(std::cmp::Ordering::Greater) => {
                    return Err(invalid(CurveError::InvalidBezierRange));
                }
                Classification::Uncertain(reason) => return Err(blocked(reason)),
            }
            fragments.push(BezierSplitFragment2::AlgebraicCuspSemicircle(
                crate::BezierAlgebraicCuspSemicircleFragment2::from_certified_range(
                    if complementary {
                        circle.complementary_half().map_err(invalid)?
                    } else {
                        circle.clone()
                    },
                    start,
                    end,
                    reversed,
                    policy,
                )
                .and_then(
                    crate::BezierAlgebraicCuspSemicircleFragment2::with_certified_tangent_endpoints,
                )
                .map_err(invalid)?,
            ));
            Ok(())
        };
        let same_half_forward = start.0 == end.0
            && match start.1.cmp_by_refinement(&end.1, policy).map_err(invalid)? {
                Classification::Decided(order) => order == std::cmp::Ordering::Less,
                Classification::Uncertain(reason) => return Err(blocked(reason)),
            };
        if same_half_forward {
            push(start.0, start.1, end.1)?;
        } else {
            push(start.0, start.1, Parameter::Exact(Real::one()))?;
            if start.0 == end.0 {
                push(
                    !start.0,
                    Parameter::Exact(Real::zero()),
                    Parameter::Exact(Real::one()),
                )?;
            }
            push(end.0, Parameter::Exact(Real::zero()), end.1)?;
        }
        if reversed {
            fragments.reverse();
        }
        Ok(fragments)
    }

    /// Record a double tangency on a scalar cut of a rationalizable
    /// Bézier or analytic parallel, using its replacement chart if present.
    /// Return no record for a selected parameter or a source requiring
    /// additional branch evidence. Propagate conversion errors.
    fn represented_fillet_tangent_contact(
        fragment: &BezierSplitFragment2,
        cut: &CornerTrimCut2,
        point: &Point2,
    ) -> CurveResult<Option<crate::rational_bezier::RationalQuadraticCircleTangentContact2>> {
        let Some(parameter) = cut.parameter.scalar() else {
            return Ok(None);
        };
        // A replacement owns the cut's chart after extension or reparameterization.
        let fragment = cut.replacement.as_deref().unwrap_or(fragment);
        let parallel = match fragment {
            BezierSplitFragment2::Materialized { curve, .. }
            | BezierSplitFragment2::RetainedBezier {
                source_curve: curve,
                ..
            } => RationalBezier2::try_from_subcurve(curve)?.parallel_left(Real::zero())?,
            BezierSplitFragment2::AnalyticParallel(fragment) => fragment.parallel().clone(),
            // Selected fibers can own a separately regularized tangent field.
            // A bare parallel record does not carry that field's branch proof.
            BezierSplitFragment2::SelectedFiber(_)
            | BezierSplitFragment2::Polynomial(_)
            | BezierSplitFragment2::AlgebraicChord(_)
            | BezierSplitFragment2::AlgebraicCuspSemicircle(_) => return Ok(None),
        };
        Ok(Some(
            crate::rational_bezier::RationalQuadraticCircleTangentContact2::Parallel(
                crate::rational_bezier::RationalQuadraticParallelCircleContact2 {
                    parallel,
                    parameter: parameter.clone(),
                    point: point.clone(),
                    eliminant_root_multiplicity: 2,
                },
            ),
        ))
    }

    #[allow(clippy::too_many_arguments)]
    /// Build the inserted circle from the solved center and cut witnesses.
    /// Prefer independently represented coordinates, then an existing
    /// coincident circle or a fixed-center chart cover when no frame was
    /// retained. Otherwise recover the anchored half charts and replay the
    /// companion contact in its own family. Update cuts and any full-side
    /// replacements together. A false candidate flag discards the empty
    /// vector returned for an inadmissible contact. Store represented
    /// contacts together in traversal order before publishing the support.
    /// Refused storage and other errors abort the edit.
    fn retained_fillet_fragments(
        sources: [(&[BezierSplitFragment2], usize); 2],
        previous_cut: &mut CornerTrimCut2,
        next_cut: &mut CornerTrimCut2,
        center: CurvePoint2,
        clockwise: bool,
        retained_frame: Option<RetainedFilletFrame2>,
        radius: &Real,
        allow_boundary_contact: bool,
        previous_promoted_parallel: Option<&crate::BezierParallelFragment2>,
        next_promoted_parallel: Option<&crate::BezierParallelFragment2>,
        previous_replacement: &mut Option<Vec<BezierSplitFragment2>>,
        next_replacement: &mut Option<Vec<BezierSplitFragment2>>,
        candidate_valid: &mut bool,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<BezierSplitFragment2>> {
        let [
            (previous_fragments, previous_index),
            (next_fragments, next_index),
        ] = sources;
        // A cut may lie beyond other charts of the authored source. Keep
        // the solved chart with its local parameter; the complete source
        // domain is retained separately for circular extension ownership.
        let previous_fragment = &previous_fragments[previous_index];
        let next_fragment = &next_fragments[next_index];
        // Prefer the ordinary exact-Real arc authority whenever every retained
        // point already has a STRICT standalone witness.  This is not an
        // approximation or a field flattening: algebraic images enter only
        // when both Cartesian coordinates reduce exactly to the canonical
        // scalar.  Genuinely selected or correlated points continue through
        // the procedural circle publisher below.
        let exact_point =
            |point| crate::curve::represented_fillet_point(point, CurveFamily2::CircularArc);
        let represented_previous = exact_point(&previous_cut.point)?;
        let represented_next = exact_point(&next_cut.point)?;
        let represented_center = exact_point(&center)?;
        let deferred_arc_contact = retained_frame
            .as_ref()
            .and_then(|frame| frame.anchor_evidence.as_ref())
            .and_then(|evidence| evidence.deferred_arc_contact.as_ref());
        if let (Some(deferred), Some(previous_point), Some(next_point), Some(center)) = (
            deferred_arc_contact,
            represented_previous.as_ref(),
            represented_next.as_ref(),
            represented_center.as_ref(),
        ) {
            let arc_contact = if deferred.arc_is_previous {
                previous_point
            } else {
                next_point
            };
            let fillet = CircularArc2::new_with_certified_radius(
                previous_point.clone(),
                next_point.clone(),
                center.clone(),
                radius * radius,
                clockwise,
                None,
            )
            .map_err(|cause| {
                ExactCurveError::invalid(CurveOperation2::Fillet, CurveFamily2::CircularArc, cause)
            })?;
            if let Some(arc) = deferred.source.retained_rational_arc() {
                let (cut, source, replacement) = if deferred.arc_is_previous {
                    (
                        &*previous_cut,
                        previous_fragments,
                        &mut *previous_replacement,
                    )
                } else {
                    (&*next_cut, next_fragments, &mut *next_replacement)
                };
                if cut.placement == CornerPlacement2::Extension {
                    *replacement = Some(Self::retained_arc_extension_fragments(
                        source,
                        arc,
                        cut,
                        None,
                        deferred.arc_is_previous,
                        CurveOperation2::Fillet,
                        policy,
                    )?);
                }
                return Self::materialized_corner_arc_fragments(
                    &fillet,
                    CurveOperation2::Fillet,
                    policy,
                );
            }
            let Some(cut) = crate::curve::arc_fillet_cut_from_incident_point(
                &deferred.source,
                arc_contact.clone().into(),
                true,
                deferred.arc_is_previous,
                deferred.domain,
                CurveFamily2::CircularArc,
                policy,
            )?
            else {
                *candidate_valid = false;
                return Ok(Vec::new());
            };
            let cut = cut
                .into_retained_evidence()
                .expect("a native deferred arc cut retains its endpoint parameter marker");
            let arc_cut = if deferred.arc_is_previous {
                &mut *previous_cut
            } else {
                &mut *next_cut
            };
            arc_cut.point = cut.point;
            arc_cut.placement = cut.placement;
            let retained_arc = CircularArc2::new_with_certified_radius(
                if deferred.arc_is_previous {
                    deferred.source.support().start().clone()
                } else {
                    arc_contact.clone()
                },
                if deferred.arc_is_previous {
                    arc_contact.clone()
                } else {
                    deferred.source.support().end().clone()
                },
                deferred.source.support().center().clone(),
                deferred.source.support().radius_squared(),
                deferred.source.support().is_clockwise(),
                None,
            )
            .map_err(|cause| {
                ExactCurveError::invalid(CurveOperation2::Fillet, CurveFamily2::CircularArc, cause)
            })?
            .with_retained_circular_conic(
                deferred.source.support().retained_circular_conic().cloned(),
            );
            let replacement = Some(Self::materialized_corner_arc_fragments(
                &retained_arc,
                CurveOperation2::Fillet,
                policy,
            )?);
            if deferred.arc_is_previous {
                *previous_replacement = replacement;
            } else {
                *next_replacement = replacement;
            }
            return Self::materialized_corner_arc_fragments(
                &fillet,
                CurveOperation2::Fillet,
                policy,
            );
        }
        let has_deferred_arc_contact = deferred_arc_contact.is_some();
        if !has_deferred_arc_contact
            && let (Some(previous_point), Some(next_point), Some(center)) = (
                represented_previous.as_ref(),
                represented_next.as_ref(),
                represented_center.as_ref(),
            )
        {
            let [incoming, outgoing] = [
                Self::represented_fillet_tangent_contact(
                    previous_fragment,
                    previous_cut,
                    previous_point,
                ),
                Self::represented_fillet_tangent_contact(next_fragment, next_cut, next_point),
            ];
            let error = |cause| curve_region_edit_error(CurveOperation2::Fillet, cause);
            let tangent_contacts =
                crate::rational_bezier::RationalQuadraticCircleTangentContact2::share_pair(
                    incoming.map_err(error)?,
                    outgoing.map_err(error)?,
                )
                .map_err(error)?;
            let circle = crate::storage::share(crate::rational_bezier::RationalQuadraticCircle2 {
                center: center.clone(),
                radius_squared: radius * radius,
                tangent_contacts,
            })
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?;
            let arc = CircularArc2::new_with_certified_radius(
                previous_point.clone(),
                next_point.clone(),
                center.clone(),
                radius * radius,
                clockwise,
                None,
            )
            .map_err(|cause| {
                ExactCurveError::invalid(CurveOperation2::Fillet, CurveFamily2::CircularArc, cause)
            })?
            .with_retained_circular_conic(Some(circle));
            return Self::materialized_corner_arc_fragments(&arc, CurveOperation2::Fillet, policy);
        }

        if retained_frame.is_none() {
            for fragment in [previous_fragment, next_fragment] {
                let BezierSplitFragment2::AlgebraicCuspSemicircle(source) = fragment else {
                    continue;
                };
                let circle = source.semicircle();
                let matches_circle = policy.strict_predicate_pass(|| {
                    if crate::classify::compare_reals(&circle.radial_distance().abs(), radius, policy)
                        != Some(std::cmp::Ordering::Equal)
                    {
                        return Ok(false);
                    }
                    Ok(matches!(circle.center_point_evidence(policy)?, Classification::Decided(source_center)
                        if source_center.same_point(&center, policy) == Classification::Decided(true)))
                }).map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?;
                if matches_circle {
                    // A collapsed concentric offset already supplies the
                    // requested circle. Keep its selected center and frame
                    // rather than manufacturing a normal from zero radius.
                    return Self::selected_circle_arc_fragments(
                        circle,
                        [(previous_fragment, previous_cut), (next_fragment, next_cut)],
                        clockwise,
                        policy,
                    );
                }
            }
        }

        if retained_frame.is_none()
            && let Some(center) = represented_center.as_ref()
        {
            // A fixed represented center already names the exact circle.
            // Selected contacts need only its rational charts, not a newly
            // reconstructed normal frame or independent Cartesian images.
            let seam = Point2::new(center.x() + radius, center.y().clone());
            let support = CircularArc2::new_with_certified_radius(
                seam.clone(),
                seam,
                center.clone(),
                radius * radius,
                clockwise,
                None,
            )
            .map_err(|cause| {
                ExactCurveError::invalid(CurveOperation2::Fillet, CurveFamily2::CircularArc, cause)
            })?;
            return Self::incident_circle_arc_fragments(
                &support,
                previous_cut.point.clone(),
                next_cut.point.clone(),
                CurveOperation2::Fillet,
                policy,
            );
        }

        {
            let frame = retained_frame.ok_or_else(|| {
                ExactCurveError::blocked(
                    CurveOperation2::Fillet,
                    CurveFamily2::RationalBezier,
                    UncertaintyReason::Unsupported,
                )
            })?;
            let (anchor_cut, other_cut, other_fragment, other_promoted_parallel) =
                if frame.anchor_is_previous {
                    (
                        &mut *previous_cut,
                        &mut *next_cut,
                        next_fragment,
                        next_promoted_parallel,
                    )
                } else {
                    (
                        &mut *next_cut,
                        &mut *previous_cut,
                        previous_fragment,
                        previous_promoted_parallel,
                    )
                };
            if let Some(replacement) = frame
                .anchor_evidence
                .as_ref()
                .and_then(|relation| relation.canonical_anchor_curve.clone())
            {
                anchor_cut.replace_fillet_chart(replacement, CurveFamily2::RationalBezier)?;
            }
            let fillet_clockwise = if frame.anchor_is_previous {
                clockwise
            } else {
                !clockwise
            };
            let fillet = match match &frame.radial_frame {
                RetainedFilletRadialFrame2::RepresentedUnitNormal(unit_normal) => {
                    crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_center_and_certified_unit_normal(
                        &center,
                        unit_normal.clone(),
                        frame.radial_distance.clone(),
                        fillet_clockwise,
                        policy,
                    )
                }
                RetainedFilletRadialFrame2::ChordNormal {
                    anchor,
                    policy: frame_policy,
                } => {
                    if frame_policy != policy {
                        return Err(curve_region_edit_error(
                            CurveOperation2::Fillet,
                            CurveError::Topology(
                                "a chord-normal fillet frame crossed predicate policies".into(),
                            ),
                        ));
                    }
                    crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_center_and_chord_normal(
                        center.clone(),
                        anchor.clone(),
                        frame.radial_distance.clone(),
                        fillet_clockwise,
                        policy,
                    )
                }
                RetainedFilletRadialFrame2::ConcentricArc {
                    support_center,
                    normal_denominator,
                } => crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_center_and_certified_concentric_normal(
                    &center,
                    support_center,
                    normal_denominator.clone(),
                    frame.radial_distance.clone(),
                    fillet_clockwise,
                    policy,
                ),
                RetainedFilletRadialFrame2::SelectedConcentric {
                    support,
                    center_parameter,
                    normal_denominator,
                } => crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_selected_circle_radial(
                    support,
                    center_parameter.clone(),
                    normal_denominator.clone(),
                    frame.radial_distance.clone(),
                    fillet_clockwise,
                    policy,
                ),
                RetainedFilletRadialFrame2::ParallelNormal {
                    center_support,
                    center_parameter,
                    policy: frame_policy,
                } => {
                    if frame_policy != policy {
                        return Err(curve_region_edit_error(
                            CurveOperation2::Fillet,
                            CurveError::Topology(
                                "a parallel-normal fillet frame crossed predicate policies".into(),
                            ),
                        ));
                    }
                    crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                        center_support.clone(),
                        center_parameter.clone(),
                        frame.radial_distance.clone(),
                        fillet_clockwise,
                        policy,
                    )
                }
            }
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))? {
                Classification::Decided(Some(fillet)) => fillet,
                Classification::Decided(None) => {
                    return Err(curve_region_edit_error(
                        CurveOperation2::Fillet,
                        CurveError::Topology("a positive-radius retained fillet collapsed".into()),
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        reason,
                    ));
                }
            };
            let mut preselected_arc_contact = None;
            if let Some(deferred) = frame
                .anchor_evidence
                .as_ref()
                .and_then(|evidence| evidence.deferred_arc_contact.as_ref())
            {
                if let Some(seed) = &deferred.contact_seed {
                    if frame.anchor_is_previous != deferred.arc_is_previous {
                        return Err(curve_region_edit_error(
                            CurveOperation2::Fillet,
                            CurveError::Topology(
                                "a preselected circular fillet contact lost its arc anchor".into(),
                            ),
                        ));
                    }
                    let replay = Self::retained_preselected_arc_fillet_contact(
                        if frame.anchor_is_previous {
                            previous_fragments
                        } else {
                            next_fragments
                        },
                        deferred,
                        seed,
                        anchor_cut,
                        policy,
                    )?;
                    let RetainedPreselectedArcFilletContact2 {
                        replacement,
                        source_parallel,
                        source_parameter,
                        source_direction,
                    } = replay;
                    if deferred.arc_is_previous {
                        *previous_replacement = replacement;
                    } else {
                        *next_replacement = replacement;
                    }
                    preselected_arc_contact =
                        Some((source_parallel, source_parameter, source_direction));
                } else {
                    if frame.anchor_is_previous == deferred.arc_is_previous {
                        return Err(curve_region_edit_error(
                            CurveOperation2::Fillet,
                            CurveError::Topology(
                                "a deferred circular fillet contact was assigned to its anchor carrier"
                                    .into(),
                            ),
                        ));
                    }
                    let Some(result) = Self::retained_deferred_arc_fillet_fragments(
                        &frame,
                        fillet,
                        &center,
                        if frame.anchor_is_previous {
                            next_fragments
                        } else {
                            previous_fragments
                        },
                        deferred,
                        anchor_cut,
                        other_cut,
                        policy,
                    )?
                    else {
                        *candidate_valid = false;
                        return Ok(Vec::new());
                    };
                    if deferred.arc_is_previous {
                        *previous_replacement = result.arc_replacement;
                    } else {
                        *next_replacement = result.arc_replacement;
                    }
                    return Ok(result.fillet_fragments);
                }
            }
            if !matches!(
                &frame.radial_frame,
                RetainedFilletRadialFrame2::SelectedConcentric { .. }
            ) && let (
                Some((source_parallel, source_parameter, source_direction)),
                BezierSplitFragment2::AlgebraicCuspSemicircle(companion),
                Some(companion_parameter),
            ) = (
                preselected_arc_contact.as_ref(),
                other_fragment,
                other_cut.parameter.as_algebraic_cusp().cloned(),
            ) {
                // The center solve already retained the exact selected-circle
                // endpoint and its rational arc tangent. Publish that same
                // correlation directly; a second general circle-pair solve
                // would enlarge the field and can lose a major-cell root.
                let companion_radial_sign = if clockwise {
                    RealSign::Positive
                } else {
                    RealSign::Negative
                };
                return Self::retained_parallel_cusp_fillet_fragments(
                    &frame,
                    fillet,
                    companion,
                    companion_parameter,
                    frame.anchor_is_previous,
                    source_parallel,
                    source_parameter,
                    *source_direction,
                    companion_radial_sign,
                    fillet_clockwise,
                    anchor_cut,
                    other_cut,
                    policy,
                );
            }
            if let (
                BezierSplitFragment2::AlgebraicCuspSemicircle(companion),
                RetainedFilletRadialFrame2::SelectedConcentric { .. },
            ) = (other_fragment, &frame.radial_frame)
            {
                return Self::retained_pair_cusp_fillet_fragments(
                    &frame,
                    fillet,
                    companion,
                    fillet_clockwise,
                    anchor_cut,
                    other_cut,
                    policy,
                );
            }
            if let (
                BezierSplitFragment2::AlgebraicCuspSemicircle(companion),
                Some(source_direction),
                Some(companion_parameter),
            ) = (
                other_fragment,
                frame
                    .anchor_evidence
                    .as_ref()
                    .and_then(|evidence| evidence.source_direction),
                other_cut.parameter.as_algebraic_cusp().cloned(),
            ) && let Some((center_support, center_parameter)) = match &frame.radial_frame {
                RetainedFilletRadialFrame2::ParallelNormal {
                    center_support,
                    center_parameter,
                    ..
                } => Some((center_support.clone(), center_parameter.clone())),
                RetainedFilletRadialFrame2::ChordNormal { .. } => frame
                    .anchor_evidence
                    .as_ref()
                    .and_then(|evidence| evidence.center_parallel.as_ref())
                    .and_then(|center| {
                        center
                            .parameter
                            .as_ref()
                            .map(|parameter| (center.support.clone(), parameter.clone()))
                    }),
                RetainedFilletRadialFrame2::RepresentedUnitNormal(_)
                | RetainedFilletRadialFrame2::ConcentricArc { .. }
                | RetainedFilletRadialFrame2::SelectedConcentric { .. } => None,
            } {
                // The solved offset center lies on the opposite side of the
                // circular source from its tangency point.
                let companion_radial_sign = if clockwise {
                    RealSign::Positive
                } else {
                    RealSign::Negative
                };
                return Self::retained_parallel_cusp_fillet_fragments(
                    &frame,
                    fillet,
                    companion,
                    companion_parameter,
                    frame.anchor_is_previous,
                    &center_support,
                    &center_parameter,
                    source_direction,
                    companion_radial_sign,
                    fillet_clockwise,
                    anchor_cut,
                    other_cut,
                    policy,
                );
            }
            if let BezierSplitFragment2::AlgebraicChord(chord) = other_fragment {
                let chord = other_cut
                    .parameter
                    .as_algebraic_chord()
                    .map_or_else(|| chord.clone(), |parameter| parameter.chord().clone());
                return Self::retained_chord_fillet_fragments(
                    &frame,
                    fillet,
                    &chord,
                    fillet_clockwise,
                    anchor_cut,
                    other_cut,
                    candidate_valid,
                    policy,
                );
            }
            if matches!(other_fragment, BezierSplitFragment2::RetainedBezier { .. })
                && let Some(parameter) = other_cut.parameter.as_algebraic_chord()
            {
                let chord = parameter.chord().clone();
                return Self::retained_chord_fillet_fragments(
                    &frame,
                    fillet,
                    &chord,
                    fillet_clockwise,
                    anchor_cut,
                    other_cut,
                    candidate_valid,
                    policy,
                );
            }
            if let BezierSplitFragment2::Materialized {
                curve: BezierSubcurve2::Quadratic(line),
                ..
            } = other_fragment
                && line.retained_exact_line_image().is_some()
                && (other_cut.parameter.as_algebraic_chord().is_some()
                    || other_cut.parameter.is_retained_scalar())
            {
                let support = if let Some(parameter) = other_cut.parameter.as_algebraic_chord() {
                    parameter.chord().clone()
                } else {
                    retained_algebraic_line_support(
                        line.retained_exact_line_image()
                            .expect("the retained fillet companion is an exact line"),
                        CurveOperation2::Fillet,
                        policy,
                    )?
                };
                return Self::retained_chord_fillet_fragments(
                    &frame,
                    fillet,
                    &support,
                    fillet_clockwise,
                    anchor_cut,
                    other_cut,
                    candidate_valid,
                    policy,
                );
            }
            // Companion contacts consume the cut's exact replacement range
            // in its original support chart, including exterior endpoints.
            let replacement_companion = other_cut.replacement.clone();
            let other_fragment = replacement_companion.as_deref().unwrap_or(other_fragment);
            let allow_boundary_contact = allow_boundary_contact || replacement_companion.is_some();
            if let BezierSplitFragment2::SelectedFiber(other_fragment) = other_fragment {
                let expected_parameter = other_cut.parameter.clone();
                let expected = &expected_parameter;
                let compare = |boundary: &CurveParameter2| {
                    retained_corner_decision(
                        policy
                            .strict_predicate_pass(|| expected.cmp_by_refinement(boundary, policy))
                            .map_err(|cause| {
                                curve_region_edit_error(CurveOperation2::Fillet, cause)
                            })?,
                        CurveOperation2::Fillet,
                    )
                };
                let start_order = compare(other_fragment.range().start())?;
                let end_order = compare(other_fragment.range().end())?;
                let admissible = match other_cut.placement {
                    CornerPlacement2::Trim => start_order.is_gt() && end_order.is_lt(),
                    CornerPlacement2::Corner => {
                        (start_order.is_eq() || start_order.is_gt())
                            && (end_order.is_eq() || end_order.is_lt())
                    }
                    CornerPlacement2::Extension => !start_order.is_lt() && !end_order.is_gt(),
                };
                if !admissible {
                    return Err(curve_region_edit_error(
                        CurveOperation2::Fillet,
                        CurveError::Topology(
                            "a selected fillet companion lost its certified cut parameter".into(),
                        ),
                    ));
                }
                return Self::retained_parallel_fillet_fragments(
                    &frame,
                    fillet,
                    &other_fragment
                        .parallel_carrier()
                        .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?,
                    expected_parameter,
                    other_fragment.is_reversed(),
                    fillet_clockwise,
                    anchor_cut,
                    other_cut,
                    policy,
                );
            }
            let other_parallel_fragment = match other_fragment {
                BezierSplitFragment2::AnalyticParallel(fragment) => Some(fragment),
                BezierSplitFragment2::RetainedBezier { .. }
                | BezierSplitFragment2::SelectedFiber(_) => {
                    Some(other_promoted_parallel.ok_or_else(|| {
                        ExactCurveError::blocked(
                            CurveOperation2::Fillet,
                            CurveFamily2::RationalBezier,
                            UncertaintyReason::Unsupported,
                        )
                    })?)
                }
                _ => None,
            };
            if let Some(other_fragment) = other_parallel_fragment {
                let expected_parameter = other_cut.parameter.clone();
                match crate::bezier_offset::overlap_parameter_is_in_range(
                    &expected_parameter,
                    other_fragment.range(),
                    allow_boundary_contact,
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?
                {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        return Err(curve_region_edit_error(
                            CurveOperation2::Fillet,
                            CurveError::Topology(
                                "a retained parallel fillet lost its interior trim parameter"
                                    .into(),
                            ),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Err(ExactCurveError::blocked(
                            CurveOperation2::Fillet,
                            CurveFamily2::RationalBezier,
                            reason,
                        ));
                    }
                }
                return Self::retained_parallel_fillet_fragments(
                    &frame,
                    fillet,
                    other_fragment.parallel(),
                    expected_parameter,
                    other_fragment.is_reversed(),
                    fillet_clockwise,
                    anchor_cut,
                    other_cut,
                    policy,
                );
            }
            if let BezierSplitFragment2::AlgebraicCuspSemicircle(companion) = other_fragment {
                return Self::retained_concentric_cusp_fillet_fragments(
                    &frame, fillet, companion, anchor_cut, other_cut, policy,
                );
            }
            if let BezierSplitFragment2::Materialized { curve, .. } = other_fragment {
                let expected_parameter = other_cut.parameter.clone();
                let rational = RationalBezier2::try_from_subcurve(curve)
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?;
                let source_parallel = rational
                    .parallel_left(Real::zero())
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Fillet, cause))?;
                return Self::retained_parallel_fillet_fragments(
                    &frame,
                    fillet,
                    &source_parallel,
                    expected_parameter,
                    false,
                    fillet_clockwise,
                    anchor_cut,
                    other_cut,
                    policy,
                );
            }
            unreachable!("the retained fillet companion families are exhausted")
        }
    }

    /// Keep both cuts of an extended single-fragment loop on one carrier.
    /// Reject independent replacements. A pair of retained chord parameters
    /// already supplies the required common support.
    pub(super) fn retain_single_fragment_extension_cuts(
        fragment: &BezierSplitFragment2,
        previous_cut: &mut CornerTrimCut2,
        next_cut: &mut CornerTrimCut2,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<()> {
        if previous_cut.replacement.is_some() || next_cut.replacement.is_some() {
            return Err(curve_region_edit_error(
                operation,
                CurveError::Topology(
                    "a one-fragment extension arrived with an independent replacement carrier"
                        .into(),
                ),
            ));
        }
        if matches!(fragment, BezierSplitFragment2::RetainedBezier { .. })
            && previous_cut.parameter.as_algebraic_chord().is_some()
            && next_cut.parameter.as_algebraic_chord().is_some()
        {
            return Ok(());
        }

        retain_corner_extension_interval(fragment, previous_cut, next_cut, operation, policy)
    }

    /// Reuse a matching chord or circular chart parameter. For other
    /// extensions preserve the unedited endpoint and retain the entire
    /// extended interval in source order. A finite chord cut must remain
    /// on the segment. An unavailable endpoint blocks reconstruction.
    pub(super) fn retain_corner_cut(
        fragment: &BezierSplitFragment2,
        cut: &mut CornerTrimCut2,
        previous: bool,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<()> {
        if let BezierSplitFragment2::AlgebraicChord(chord) = fragment {
            if cut
                .parameter
                .as_algebraic_chord()
                .is_some_and(|parameter| parameter.chord() == chord)
            {
                // The corner solver already transported this cut from the
                // offset carrier onto the authored chord and classified its
                // finite-domain placement. Keep that structural parameter;
                // rebuilding it from the multi-field Cartesian point repeats
                // the same incidence proof and can require an unnecessary
                // compositum merely to rediscover the retained identity.
                return Ok(());
            }
            cut.parameter = if cut.placement == CornerPlacement2::Extension {
                CurveParameter2::from_algebraic_chord(
                    chord
                        .parameter_at_certified_support_point(cut.point.clone(), policy)
                        .map_err(|cause| curve_region_edit_error(operation, cause))?,
                )
            } else {
                match chord
                    .parameter_at_certified_point(cut.point.clone(), policy)
                    .map_err(|cause| curve_region_edit_error(operation, cause))?
                {
                    Classification::Decided(Some(parameter)) => {
                        CurveParameter2::from_algebraic_chord(parameter)
                    }
                    Classification::Decided(None) => {
                        return Err(curve_region_edit_error(
                            operation,
                            CurveError::Topology(
                                "an exact retained corner cut lay outside its chord".into(),
                            ),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Err(ExactCurveError::blocked(
                            operation,
                            CurveFamily2::RationalBezier,
                            reason,
                        ));
                    }
                }
            };
            return Ok(());
        }
        if matches!(fragment, BezierSplitFragment2::RetainedBezier { .. })
            && cut.parameter.as_algebraic_chord().is_some()
        {
            return Ok(());
        }
        if cut.placement != CornerPlacement2::Extension {
            return Ok(());
        }

        if matches!(fragment, BezierSplitFragment2::AlgebraicCuspSemicircle(_))
            && cut.parameter.is_algebraic_cusp()
        {
            // The retained parameter already names either the authored half
            // or its complementary chart. Reconstruction expands that exact
            // chart path into the required half-circle fragment sequence.
            return Ok(());
        }

        if cut.parameter.as_algebraic_chord().is_some()
            && matches!(
                fragment,
                BezierSplitFragment2::Materialized {
                    curve: BezierSubcurve2::Quadratic(curve),
                    ..
                } if curve.retained_exact_line_image().is_some()
            )
        {
            return Ok(());
        }

        let reversed = fragment.source_is_reversed();
        let range = if matches!(fragment, BezierSplitFragment2::Materialized { .. }) {
            CurveParameterRange2::unit()
        } else {
            fragment.curve_region_parameter_range()
        };
        let parameter = if previous != reversed {
            range.start()
        } else {
            range.end()
        };
        let point = retained_corner_decision(
            policy
                .strict_predicate_pass(|| curve_fragment_endpoint_point(fragment, previous, policy))
                .map_err(|cause| curve_region_edit_error(operation, cause))?,
            operation,
        )?
        .ok_or_else(|| {
            ExactCurveError::blocked(
                operation,
                CurveFamily2::RationalBezier,
                UncertaintyReason::Unsupported,
            )
        })?;
        let mut retained_endpoint = CornerTrimCut2 {
            parameter: parameter.clone(),
            point,
            placement: CornerPlacement2::Corner,
            replacement: None,
        };
        if previous {
            retain_corner_extension_interval(
                fragment,
                cut,
                &mut retained_endpoint,
                operation,
                policy,
            )
        } else {
            retain_corner_extension_interval(
                fragment,
                &mut retained_endpoint,
                cut,
                operation,
                policy,
            )
        }
    }
}

#[cfg(test)]
/// Open-chain edits and exact extended-fillet path and region regressions.
mod tests {
    use super::*;

    /// A cached semicircle still needs two owned fillet fragments. A
    /// failed publication must keep the original conic witnesses reusable.
    #[test]
    fn fillet_fragment_refusal_keeps_the_cached_semicircle() {
        let arc = CircularArc2::try_from_center(pt!(1, 0), pt!(-1, 0), pt!(0, 0), false).unwrap();
        let charts = arc.rational_bezier_decomposition().unwrap();
        let solve = || {
            CurveCornerChain2::circle_evaluators(
                charts.spans().iter().map(|span| span.curve()),
                CurveOperation2::Fillet,
            )
        };
        let denied = crate::storage::interrupt_workspace_for::<Point2, _>(3, 1, None, solve);
        assert_eq!(
            denied.err(),
            Some(ExactCurveError::blocked(
                CurveOperation2::Fillet,
                CurveFamily2::CircularArc,
                UncertaintyReason::StorageUnavailable
            ))
        );
        let evaluators = solve().unwrap();
        assert_eq!(evaluators.len(), 2);
        assert_eq!(evaluators[0].end(), &pt!(0, 1));
        assert_eq!(evaluators[1].start(), &pt!(0, 1));
        let fragments = || {
            CurveCornerChain2::materialized_corner_arc_fragments(
                &arc,
                CurveOperation2::Fillet,
                &CurveContext::STRICT,
            )
        };
        assert!(
            matches!(crate::storage::with_refused_workspace(2, 0, fragments),
            Err(ExactCurveError::Blocked(b)) if b.operation() == CurveOperation2::Fillet
                && b.family() == Some(CurveFamily2::CircularArc)
                && b.reason() == UncertaintyReason::StorageUnavailable)
        );
        let retry = fragments().unwrap();
        assert_eq!(retry.len(), 2);
        for (part, chart) in retry.iter().zip(charts.spans()) {
            let BezierSplitFragment2::Materialized {
                curve: BezierSubcurve2::RationalQuadratic(span),
                ..
            } = part
            else {
                panic!("a circle requires a rational quadratic")
            };
            assert_eq!(span, chart.curve());
            assert!(triomphe::Arc::ptr_eq(
                span.retained_circular_conic().unwrap(),
                chart.curve().retained_circular_conic().unwrap()
            ));
        }
    }

    /// Return the terminal half of a counterclockwise unit fillet from
    /// (0, −1) to (4/5, −3/5) or its antipode. Input signs refer to
    /// traversal in anchor-first order. Reversing the whole boundary
    /// negates both tangents and makes the outgoing edge the anchor.
    fn oblique_fillet_terminal(
        policy: &CurveContext,
        anchor_is_previous: bool,
        reversed: bool,
        major: bool,
        cross: Option<RealSign>,
        dot: Option<RealSign>,
    ) -> ExactCurveResult<crate::BezierAlgebraicCuspSemicircleFragment2> {
        let anchor =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(pt!(-1, 0), pt!(1, 0)).unwrap())
                .unwrap()
                .parallel_left(Real::zero())
                .unwrap();
        let parameter = CurveParameter2::from(r!(1 / 2));
        let radius = -Real::one();
        let Classification::Decided(Some(fillet)) =
            crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                anchor.clone(),
                parameter.clone(),
                radius.clone(),
                false,
                policy,
            )
            .unwrap()
        else {
            panic!("the horizontal center locus has a regular normal")
        };
        let frame = RetainedFilletFrame2 {
            anchor_is_previous,
            radial_frame: RetainedFilletRadialFrame2::ParallelNormal {
                center_support: anchor,
                center_parameter: parameter.clone(),
                policy: *policy,
            },
            radial_distance: radius,
            anchor_evidence: Some(crate::curve::RetainedFilletAnchorEvidence2 {
                cross,
                dot,
                center_parallel: None,
                source_direction: None,
                canonical_anchor_curve: None,
                deferred_arc_contact: None,
            }),
        };
        let endpoint = if major {
            Point2::new(-r!(4 / 5), r!(3 / 5))
        } else {
            Point2::new(r!(4 / 5), -r!(3 / 5))
        };
        let direction = if reversed != major { -1 } else { 1 };
        let other = QuadraticBezier2::from_line_segment(
            LineSeg2::try_new(
                endpoint.translated(Real::from(-3 * direction), Real::from(-4 * direction)),
                endpoint.translated(Real::from(3 * direction), Real::from(4 * direction)),
            )
            .unwrap(),
        )
        .unwrap()
        .parallel_left(Real::zero())
        .unwrap();
        let cut = |point: Point2| CornerTrimCut2 {
            parameter: parameter.clone(),
            point: point.into(),
            placement: CornerPlacement2::Trim,
            replacement: None,
        };
        let pieces = CurveCornerChain2::retained_parallel_fillet_fragments(
            &frame,
            fillet,
            &other,
            parameter.clone(),
            if anchor_is_previous {
                reversed
            } else {
                !reversed
            },
            false,
            &mut cut(pt!(0, -1)),
            &mut cut(endpoint),
            policy,
        )?;
        assert_eq!(pieces.len(), if major { 2 } else { 1 });
        let terminal = if anchor_is_previous {
            pieces.last()
        } else {
            pieces.first()
        };
        let Some(BezierSplitFragment2::AlgebraicCuspSemicircle(arc)) = terminal else {
            panic!("the terminal half must retain its selected circle")
        };
        assert_eq!(arc.is_reversed(), !anchor_is_previous);
        Ok(arc.clone())
    }

    /// The oblique tangency uses one or two selected halves. Neither
    /// direction may publish a partial circle after reservation failure.
    #[test]
    fn oblique_fillet_splice() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (major, sign) in [(false, RealSign::Positive), (true, RealSign::Negative)] {
                for previous in [false, true] {
                    let run = || {
                        oblique_fillet_terminal(
                            &policy,
                            previous,
                            false,
                            major,
                            Some(sign),
                            Some(sign),
                        )
                    };
                    let failure = crate::storage::refuse_workspace_for::<BezierSplitFragment2, _>(
                        1 + usize::from(major),
                        run,
                    );
                    assert_eq!(
                        failure.err(),
                        Some(ExactCurveError::blocked(
                            CurveOperation2::Fillet,
                            CurveFamily2::CircularArc,
                            UncertaintyReason::StorageUnavailable
                        ))
                    );
                    let terminal = run().unwrap();
                    assert_eq!(
                        terminal
                            .end_parameter()
                            .order_to_real(&r!(1 / 3), &policy)
                            .unwrap(),
                        Classification::Decided(std::cmp::Ordering::Equal)
                    );
                }
            }
        }
    }

    /// In this chart the radial and tangential numerators are 1−2t and
    /// 2t(1−t). Their ratio is 3:4 at t=1/3. Missing dot evidence cannot
    /// certify orthogonality, and reversing the source cannot change the cut.
    #[test]
    fn oblique_fillet_keeps_angular_order_under_partial_evidence_and_reversal() {
        use std::cmp::Ordering;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (major, sign) in [(false, RealSign::Positive), (true, RealSign::Negative)] {
                for dot in [Some(sign), None] {
                    for (previous, reversed) in
                        [(true, false), (true, true), (false, false), (false, true)]
                    {
                        let terminal = oblique_fillet_terminal(
                            &policy,
                            previous,
                            reversed,
                            major,
                            Some(sign),
                            dot,
                        )
                        .unwrap();
                        let parameter = terminal.end_parameter();
                        let check = |cut: &crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2| {
                            for (t, expected) in [
                                (r!(1 / 4), Ordering::Greater),
                                (r!(1 / 3), Ordering::Equal),
                                (r!(1 / 2), Ordering::Less),
                            ] {
                                assert_eq!(
                                    cut.order_to_real(&t, &policy).unwrap(),
                                    Classification::Decided(expected),
                                    "previous={previous}, major={major}, reversed={reversed}, dot={dot:?}, t={t:?}",
                                );
                            }
                        };
                        check(parameter);
                        #[cfg(feature = "svg")]
                        {
                            // Native replay recomputes both signs from the defining sources.
                            let circle = terminal.semicircle();
                            let definition = crate::tests::decided(
                                circle.native_parameter_definition(parameter).unwrap(),
                            )
                            .unwrap();
                            let replay = crate::tests::decided(
                                circle
                                    .replay_parameter_definition(definition, &policy)
                                    .unwrap(),
                            );
                            check(&replay);
                        }
                    }
                }
            }
        }
    }

    /// A dot alone cannot establish parallelism. Conversely, parallel
    /// tangents require a dot sign to prove that they are opposed.
    #[test]
    fn oblique_fillet_requires_evidence_for_the_selected_sweep() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let blocked = ExactCurveError::blocked(
                CurveOperation2::Fillet,
                CurveFamily2::RationalBezier,
                UncertaintyReason::Predicate,
            );
            for (major, dot) in [(false, RealSign::Positive), (true, RealSign::Negative)] {
                let error = oblique_fillet_terminal(&policy, true, false, major, None, Some(dot))
                    .unwrap_err();
                assert_eq!(error, blocked);
            }
            assert_eq!(
                CurveCornerChain2::retained_fillet_sweep_from_tangent_relation(
                    Some(RealSign::Zero),
                    None,
                    false,
                    CurveFamily2::RationalBezier
                ),
                Err(blocked)
            );
        }
    }

    /// Wrap a quadratic in its full materialized unit interval.
    fn native(curve: QuadraticBezier2) -> BezierSplitFragment2 {
        BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve: BezierSubcurve2::Quadratic(curve),
        }
    }

    /// Represent a nondegenerate line segment as a quadratic test fragment.
    fn line(start: Point2, end: Point2) -> BezierSplitFragment2 {
        native(QuadraticBezier2::from_line_segment(LineSeg2::try_new(start, end).unwrap()).unwrap())
    }

    /// Require certified equality at both unedited ends of an open chain.
    fn assert_endpoints(
        fragments: &[BezierSplitFragment2],
        start: &Point2,
        end: &Point2,
        policy: &CurveContext,
    ) {
        let first = Curve2::from_retained_fragment(fragments[0].clone()).unwrap();
        let last = Curve2::from_retained_fragment(fragments.last().unwrap().clone()).unwrap();
        for (actual, expected) in [(first.start(), start), (last.end(), end)] {
            let equality =
                actual.coincides_with_with_policy(&CurvePoint2::from(expected.clone()), policy);
            assert_eq!(equality.certainty, crate::CurveCertainty::Certified);
            assert_eq!(equality.value, Classification::Decided(true));
        }
    }

    /// A single extended line still needs a result slot. Failing
    /// that slot cannot turn the continuation into an empty trim.
    #[test]
    fn line_extension_splice() {
        let source = line(pt!(0, 0), pt!(1, 0));
        let operation = CurveOperation2::Chamfer;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let run = || {
                retained_corner_fragment_extension(
                    &source,
                    Real::from(2).into(),
                    &pt!(2, 0).into(),
                    None,
                    true,
                    operation,
                    &policy,
                )
            };
            assert_eq!(
                crate::storage::refuse_workspace_for::<BezierSplitFragment2, _>(1, run).err(),
                Some(ExactCurveError::blocked_unattributed(
                    operation,
                    UncertaintyReason::StorageUnavailable
                ))
            );
            let rebuilt = run().unwrap();
            assert_eq!(rebuilt.len(), 1);
            assert_endpoints(&rebuilt, &pt!(0, 0), &pt!(2, 0), &policy);
        }
    }

    /// At a shared quadrant endpoint retain just the complete upper
    /// quadrant on the surviving side and the two lower extension charts.
    /// Losing this list must block the fillet in either traversal role.
    #[test]
    fn circular_cut_splice() {
        let op = CurveOperation2::Fillet;
        let upper = CircularArc2::try_from_center(pt!(1, 0), pt!(-1, 0), pt!(0, 0), false).unwrap();
        let lower = CircularArc2::try_from_center(pt!(-1, 0), pt!(1, 0), pt!(0, 0), false).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let charts = upper.rational_bezier_decomposition().unwrap();
            let spans = CurveCornerChain2::circle_evaluators(
                charts.spans().iter().map(|span| span.curve()),
                op,
            )
            .unwrap();
            let extra =
                CurveCornerChain2::materialized_corner_arc_fragments(&lower, op, &policy).unwrap();
            assert_eq!((spans.len(), extra.len()), (2, 2));
            for previous in [false, true] {
                let (chart, endpoint, t) = if previous {
                    (1, BezierEndpoint::Start, Real::zero())
                } else {
                    (0, BezierEndpoint::End, Real::one())
                };
                let run = || {
                    retained_circular_cut_fragments(
                        Some(&extra),
                        &spans,
                        chart,
                        &t.clone().into(),
                        &pt!(0, 1).into(),
                        Some(endpoint),
                        previous,
                    )
                };
                assert_eq!(
                    crate::storage::refuse_workspace_for::<BezierSplitFragment2, _>(3, run).err(),
                    Some(ExactCurveError::blocked(
                        op,
                        CurveFamily2::CircularArc,
                        UncertaintyReason::StorageUnavailable
                    ))
                );
                let result = run().unwrap();
                assert_eq!(result.len(), 3);
                let vertices = if previous {
                    [pt!(-1, 0), pt!(0, -1), pt!(1, 0), pt!(0, 1)]
                } else {
                    [pt!(0, 1), pt!(-1, 0), pt!(0, -1), pt!(1, 0)]
                };
                for (fragment, pair) in result.iter().zip(vertices.windows(2)) {
                    assert_endpoints(std::slice::from_ref(fragment), &pair[0], &pair[1], &policy);
                }
            }
        }
    }

    /// On x = 16t(1−t) the distinct visits at 1/4 and 3/4
    /// coincide at x = 3. Keep the interval through x = 4, including
    /// when one or both cuts use the original chart endpoints.
    #[test]
    fn closed_interval_splice() {
        let source = native(QuadraticBezier2::new(pt!(0, 0), pt!(8, 0), pt!(0, 0)));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (start, x) in [(Real::zero(), 0), (r!(1 / 4), 3)] {
                for (end, y) in [(Real::one(), 0), (r!(3 / 4), 3)] {
                    let cut = |t: Real, v| CornerTrimCut2 {
                        parameter: t.into(),
                        point: Point2::from_values(v, 0).into(),
                        placement: CornerPlacement2::Trim,
                        replacement: None,
                    };
                    let kept = retained_corner_fragment_between_cuts(
                        &source,
                        &cut(end, y),
                        &cut(start.clone(), x),
                        CurveOperation2::Chamfer,
                        &policy,
                    )
                    .unwrap();
                    assert_endpoints(
                        std::slice::from_ref(&kept),
                        &Point2::from_values(x, 0),
                        &Point2::from_values(y, 0),
                        &policy,
                    );
                    if x == 3 && y == 3 {
                        let curve = Curve2::from_retained_fragment(kept).unwrap();
                        crate::test_support::assert_same_point(
                            &curve.point_at(&r!(1 / 2).into()).unwrap(),
                            &pt!(4, 0).into(),
                            &policy,
                        );
                    }
                }
            }
        }
    }

    /// Two replacement charts per side plus one connector need five
    /// slots even though the authored chain contains just two pieces.
    /// Refuse that exact reservation and recheck the split endpoints.
    #[test]
    fn replacement_splice() {
        use crate::test_support::{point, ratio};
        let source = [
            line(point(-4, 0), point(0, 0)),
            line(point(0, 0), point(0, 4)),
        ];
        let chain = CurveCornerChain2::new(&source, false);
        let operation = CurveOperation2::Chamfer;
        let cut = |n, x, y| CornerTrimCut2 {
            parameter: ratio(n, 4).into(),
            point: point(x, y).into(),
            placement: CornerPlacement2::Trim,
            replacement: None,
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let run = || {
                chain.rebuild_retained_corner(
                    0,
                    1,
                    cut(3, -1, 0),
                    cut(1, 0, 1),
                    vec![line(point(-1, 0), point(0, 1))],
                    Some(vec![
                        line(point(-4, 0), point(-2, 0)),
                        line(point(-2, 0), point(-1, 0)),
                    ]),
                    Some(vec![
                        line(point(0, 1), point(0, 2)),
                        line(point(0, 2), point(0, 4)),
                    ]),
                    operation,
                    &policy,
                )
            };
            assert_eq!(
                crate::storage::refuse_workspace_for::<BezierSplitFragment2, _>(5, run).err(),
                Some(ExactCurveError::blocked_unattributed(
                    operation,
                    UncertaintyReason::StorageUnavailable
                ))
            );
            let fragments = run().unwrap();
            assert_eq!(fragments.len(), 5);
            let vertices = [
                point(-4, 0),
                point(-2, 0),
                point(-1, 0),
                point(0, 1),
                point(0, 2),
                point(0, 4),
            ];
            for (fragment, pair) in fragments.iter().zip(vertices.windows(2)) {
                assert_endpoints(std::slice::from_ref(fragment), &pair[0], &pair[1], &policy);
            }
        }
    }

    /// Repeat a setback on an open algebraic chamfer while preserving the two free endpoints.
    #[test]
    fn open_selected_chamfers_reenter_without_region_fill_semantics() {
        let start = Point2::from_values(-4, 0);
        let end = Point2::from_values(1, 2);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = vec![
                line(start.clone(), Point2::from_values(0, 0)),
                native(QuadraticBezier2::new(
                    Point2::from_values(0, 0),
                    Point2::from_values(0, 1),
                    end.clone(),
                )),
            ];
            let outcome = resolve_certified_operation(&policy, |attempt| {
                CurveCornerChain2::new(&source, false).chamfer_vertex_by_setbacks(
                    1,
                    Real::one(),
                    Real::one(),
                    CurveCornerMode2::TrimOnly,
                    attempt,
                )
            })
            .unwrap();
            assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
            let (solutions, order) = outcome.value;
            let CurveCornerSolutions2::Unique(chamfered) = order.finish(solutions) else {
                panic!("the open algebraic setback has one exact solution")
            };
            assert_eq!(chamfered.len(), 3);
            assert!(chamfered.iter().any(|fragment| {
                Curve2::from_retained_fragment(fragment.clone())
                    .unwrap()
                    .geometry()
                    .is_none()
            }));
            assert_endpoints(&chamfered, &start, &end, &policy);
            let quarter = r!(1 / 4);
            let repeated = resolve_certified_operation(&policy, |attempt| {
                CurveCornerChain2::new(&chamfered, false).chamfer_vertex_by_setbacks(
                    1,
                    quarter.clone(),
                    quarter,
                    CurveCornerMode2::TrimOnly,
                    attempt,
                )
            })
            .unwrap();
            assert_eq!(repeated.certainty, crate::CurveCertainty::Certified);
            let (solutions, order) = repeated.value;
            let CurveCornerSolutions2::Unique(repeated) = order.finish(solutions) else {
                panic!("a retained open chamfer must accept another exact setback")
            };
            assert_eq!(repeated.len(), 4);
            assert_endpoints(&repeated, &start, &end, &policy);
        }
    }

    /// Check a unique unit-radius turn, both free endpoints and all intervening joins.
    #[test]
    fn open_fillet_keeps_terminal_endpoints_and_exact_connectivity() {
        let start = Point2::from_values(0, 0);
        let end = Point2::from_values(4, 4);
        let source = vec![
            line(start.clone(), Point2::from_values(4, 0)),
            line(Point2::from_values(4, 0), end.clone()),
        ];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let run = || {
                resolve_certified_operation(&policy, |attempt| {
                    CurveCornerChain2::new(&source, false).fillet_vertex(
                        1,
                        &crate::CurveFillet2::new(Real::one()),
                        CurveCornerMode2::TrimOnly,
                        attempt,
                    )
                })
            };
            use crate::rational_bezier::RationalQuadraticCircleTangentContact2 as Contact;
            assert_eq!(
                crate::storage::interrupt_owner::<[Contact], _>(0, None, run).err(),
                Some(ExactCurveError::blocked_unattributed(
                    CurveOperation2::Fillet,
                    UncertaintyReason::StorageUnavailable
                ))
            );
            let outcome = run().unwrap();
            assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
            let filleted = {
                let solutions = outcome.value;
                let mut candidates = solutions.into_solutions();
                assert_eq!(candidates.len(), 1, "expected one isolated fillet");
                candidates.pop().unwrap()
            };
            assert_endpoints(&filleted, &start, &end, &policy);
            for pair in filleted.windows(2) {
                assert_eq!(
                    curve_fragment_endpoints_equal(&pair[0], false, &pair[1], true, &policy),
                    Classification::Decided(true),
                );
            }
        }
    }

    /// Join two rational-control quadratics for the non-Pythagorean-hodograph
    /// extension regression. Optionally close their endpoints by a straight line.
    fn nonph_extended_fillet_path(closed: bool) -> crate::CurvePath2 {
        let q = |n: i64, d: i64| (Real::from(n) / Real::from(d)).unwrap();
        let end = Point2::new(-q(14, 65), q(196, 325));
        let mut curves = vec![
            Curve2::try_from(QuadraticBezier2::new(
                Point2::from_values(0, 0),
                Point2::new(q(1, 2), Real::zero()),
                Point2::from_values(1, 1),
            ))
            .unwrap(),
            Curve2::try_from(QuadraticBezier2::new(
                Point2::from_values(1, 1),
                Point2::new(q(99, 130), q(282, 325)),
                end.clone(),
            ))
            .unwrap(),
        ];
        if closed {
            curves.push(
                Curve2::try_from(LineSeg2::try_new(end, Point2::from_values(0, 0)).unwrap())
                    .unwrap(),
            );
        }
        crate::CurvePath2::try_new(curves).unwrap()
    }

    /// A center above 3/2 with radius 2/5 places every retained endpoint
    /// above 11/10, including after reversing the two input curves.
    #[test]
    fn extended_fillet_circle_endpoints_obey_the_exact_radius_bound() {
        let q = |n: i64, d: i64| (Real::from(n) / Real::from(d)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reversed in [false, true] {
                let source = nonph_extended_fillet_path(false);
                let source = if reversed {
                    source.reversed_with_policy(&policy).unwrap().into_value()
                } else {
                    source
                };
                let outcome = source
                    .fillet_vertex_with_policy(
                        1,
                        &crate::CurveFillet2::new(q(2, 5)),
                        CurveCornerMode2::TrimOrExtend,
                        &policy,
                    )
                    .unwrap();
                assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
                let candidates = {
                    let solutions = outcome.value;
                    let candidates = solutions.into_solutions();
                    assert!(
                        !candidates.is_empty(),
                        "expected at least one isolated fillet"
                    );
                    candidates
                };
                let mut checked = 0;
                for candidate in candidates {
                    for curve in candidate.curves() {
                        let Some(BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)) =
                            curve.retained_fragment()
                        else {
                            continue;
                        };
                        let Classification::Decided(center) = fragment
                            .semicircle()
                            .center_point_evidence(&policy)
                            .unwrap()
                        else {
                            panic!("retained center");
                        };
                        // Independent metric bound: C_y > 3/2 and r = 2/5
                        // imply every circle point has y > 11/10. The old
                        // companion chart produced an endpoint with y < 1.
                        let center_order = center
                            .compare_coordinate_with_policy(
                                &CurvePoint2::from(Point2::new(Real::zero(), q(3, 2))),
                                crate::Axis2::Y,
                                &policy,
                            )
                            .unwrap();
                        assert_eq!(center_order.certainty, crate::CurveCertainty::Certified);
                        assert_eq!(
                            center_order.value,
                            Classification::Decided(std::cmp::Ordering::Greater)
                        );
                        for parameter in [
                            curve.parameter_domain().start(),
                            curve.parameter_domain().end(),
                        ] {
                            let point = curve.point_at_with_policy(parameter, &policy).unwrap();
                            assert_eq!(point.certainty, crate::CurveCertainty::Certified);
                            let order = point
                                .value
                                .compare_coordinate_with_policy(
                                    &CurvePoint2::from(Point2::new(Real::zero(), q(11, 10))),
                                    crate::Axis2::Y,
                                    &policy,
                                )
                                .unwrap();
                            assert_eq!(order.certainty, crate::CurveCertainty::Certified);
                            assert_eq!(
                                order.value,
                                Classification::Decided(std::cmp::Ordering::Greater),
                                "reversed={reversed}, policy={policy:?}"
                            );
                            checked += 1;
                        }
                    }
                }
                assert!(checked >= 2);
            }
        }
    }

    /// Probe either side of the extended quadratic below the fillet with
    /// exact rational points, for both policies and traversal directions.
    #[test]
    fn extended_fillet_region_classifies_both_sides_of_its_companion() {
        let q = |n: i64, d: i64| (Real::from(n) / Real::from(d)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reversed in [false, true] {
                let source = nonph_extended_fillet_path(true);
                let source = if reversed {
                    source.reversed_with_policy(&policy).unwrap().into_value()
                } else {
                    source
                };
                let region = CurveRegion2::try_from_boundary_paths_with_policy(
                    &[source],
                    crate::FillRule::EvenOdd,
                    &policy,
                )
                .unwrap()
                .into_value();
                let outcome = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        if reversed { 2 } else { 1 },
                        &crate::CurveFillet2::new(q(2, 5)),
                        CurveCornerMode2::TrimOrExtend,
                        &policy,
                    )
                    .unwrap();
                assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
                let candidates = {
                    let solutions = outcome.value;
                    let candidates = solutions.into_solutions();
                    assert!(
                        !candidates.is_empty(),
                        "expected at least one isolated fillet"
                    );
                    candidates
                };
                for candidate in candidates {
                    // At original companion parameter -1/4 the point is
                    // (279/260, 5501/5200). At this height the other Bezier
                    // crosses at x=sqrt(5501/5200), to its left; the circle
                    // lies entirely above 11/10. These two rational offsets
                    // therefore lie inside and outside the small lens.
                    for (shift, expected) in [
                        (-1, RegionPointLocation::Inside),
                        (1, RegionPointLocation::Outside),
                    ] {
                        let point = Point2::new(q(279, 260) + q(shift, 10400), q(5501, 5200));
                        let classification = candidate
                            .classify_point_with_policy(&point.clone().into(), &policy)
                            .unwrap();
                        assert_eq!(classification.certainty, crate::CurveCertainty::Certified);
                        assert_eq!(
                            classification.value,
                            Classification::Decided(expected),
                            "reversed={reversed}, shift={shift}, policy={policy:?}"
                        );
                    }
                }
            }
        }
    }
}
