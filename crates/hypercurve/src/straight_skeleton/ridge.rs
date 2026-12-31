//! Finite ridges formed when opposite moving lines coincide at one wavefront time.

use super::*;

/// Coefficients borrowed from an inward unit-normal line. At absolute time t,
/// its equation is n·p = c + t in either contour orientation.
#[derive(Clone, Copy)]
pub(super) struct WavefrontLine2<'a> {
    /// Horizontal component of the inward normal.
    normal_x: &'a Real,
    /// Vertical component of the inward normal.
    normal_y: &'a Real,
    /// Oriented offset of the line at time zero.
    constant: &'a Real,
}

impl MovingSupport2 {
    /// Borrow the same unit-normal equation used by the mixed-support scheduler.
    pub(super) fn line_equation(&self) -> WavefrontLine2<'_> {
        WavefrontLine2 {
            normal_x: &self.normal_x,
            normal_y: &self.normal_y,
            constant: &self.constant,
        }
    }
}

impl ShapePreservingSupport2 {
    /// Borrow a straight support's equation for ridge and overlap predicates.
    pub(super) fn line_equation(&self) -> Option<WavefrontLine2<'_>> {
        match self {
            Self::Line {
                normal_x,
                normal_y,
                constant,
            } => Some(WavefrontLine2 {
                normal_x,
                normal_y,
                constant,
            }),
            Self::Circle { .. } => None,
        }
    }
}

impl WavefrontLine2<'_> {
    /// Opposed unit normals share a carrier when c₁ + c₂ + 2t vanishes.
    /// One nonzero residual excludes the contact even if another is unresolved.
    pub(super) fn opposed_at(
        self,
        other: Self,
        time: &Real,
        policy: &CurveContext,
    ) -> Option<bool> {
        let normal_x_sum = self.normal_x + other.normal_x;
        let normal_y_sum = self.normal_y + other.normal_y;
        let moved_constant_sum = self.constant + other.constant + (time.clone() + time);
        coincident_line_coefficients([
            real_sign(&normal_x_sum, policy),
            real_sign(&normal_y_sum, policy),
            real_sign(&moved_constant_sum, policy),
        ])
    }

    /// Verify the node belongs to this line at the ridge time. Distinguish
    /// a conflicting record from unresolved time or spatial incidence.
    fn check_ridge_node(
        self,
        nodes: &[StraightSkeletonNode2],
        index: usize,
        time: &Real,
        policy: &CurveContext,
    ) -> Result<(), StraightSkeletonBlocker2> {
        let node = nodes
            .get(index)
            .ok_or(StraightSkeletonBlocker2::InvalidSplitTopology)?;
        if node.time != *time {
            match compare_reals(&node.time, time, policy) {
                Some(Ordering::Equal) => {}
                Some(_) => return Err(StraightSkeletonBlocker2::InvalidSplitTopology),
                None => return Err(StraightSkeletonBlocker2::UncertainEventOrdering),
            }
        }
        let residual = self.normal_x * node.point.x() + self.normal_y * node.point.y()
            - (self.constant + time);
        match is_zero(&residual, policy) {
            Some(true) => Ok(()),
            Some(false) => Err(StraightSkeletonBlocker2::InvalidSplitTopology),
            None => Err(StraightSkeletonBlocker2::UncertainWavefrontRelation),
        }
    }
}

/// Join the two surviving junctions after establishing a single opposed carrier
/// and both endpoint incidences at the same time. One node needs no ridge arc.
pub(super) fn add_terminal_ridge(
    nodes: &[StraightSkeletonNode2],
    arcs: &mut Vec<StraightSkeletonArc2>,
    endpoints: [usize; 2],
    lines: (WavefrontLine2<'_>, WavefrontLine2<'_>),
    time: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<(), StraightSkeletonBlocker2>> {
    match lines.0.opposed_at(lines.1, time, policy) {
        Some(true) => {}
        Some(false) => return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology)),
        None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
    }
    for endpoint in endpoints {
        if let Err(blocker) = lines.0.check_ridge_node(nodes, endpoint, time, policy) {
            return Ok(Err(blocker));
        }
    }
    add_arc(
        arcs,
        endpoints[0],
        endpoints[1],
        StraightSkeletonArcKind2::TerminalRidge,
    )?;
    Ok(Ok(()))
}

/// Resolve adjacent coincident line portions after a collapse. Emit terminal ridges for the
/// overlap and move surviving pair starts and branch hints to the transition nodes.
#[allow(clippy::too_many_arguments)]
pub(super) fn trim_shape_preserving_coincident_line_overlaps(
    nodes: &mut Vec<StraightSkeletonNode2>,
    arcs: &mut Vec<StraightSkeletonArc2>,
    support_records: &[ShapePreservingSupportRecord2],
    active: &mut ActiveShapePreservingCycle2,
    time: &Real,
    orientation: RealSign,
    policy: &CurveContext,
) -> CurveResult<Result<Vec<(usize, usize)>, StraightSkeletonBlocker2>> {
    let mut trimmed = Vec::new();
    let mut event_nodes = Vec::new();
    loop {
        let count = active.supports.len();
        if count < 3 {
            break;
        }
        let mut overlap = None;
        for right_position in 0..count {
            let left_position = (right_position + count - 1) % count;
            let left = active.supports[left_position];
            let right = active.supports[right_position];
            let Some((left_line, right_line)) = support_records[left]
                .geometry
                .line_equation()
                .zip(support_records[right].geometry.line_equation())
            else {
                continue;
            };
            match left_line.opposed_at(right_line, time, policy) {
                Some(true) => {}
                Some(false) => continue,
                None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            }
            let previous = active.supports[(left_position + count - 1) % count];
            let next = active.supports[(right_position + 1) % count];
            let Some(shared_node) = active.pair_start.get(&(left, right)).copied() else {
                return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology));
            };
            if let Err(blocker) = left_line.check_ridge_node(nodes, shared_node, time, policy) {
                return Ok(Err(blocker));
            }
            let Some(left_start) = active.pair_start.get(&(previous, left)).copied() else {
                return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology));
            };
            let Some(right_start) = active.pair_start.get(&(right, next)).copied() else {
                return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology));
            };
            let left_other = match tracked_support_pair_point_at_time(
                &support_records[previous].geometry,
                &support_records[left].geometry,
                &nodes[left_start].point,
                &nodes[left_start].time,
                time,
                orientation,
                active.pair_branch.get(&(previous, left)).copied(),
                policy,
            )? {
                Ok(Some(point)) => point,
                Ok(None) => continue,
                Err(blocker) => return Ok(Err(blocker)),
            };
            let right_other = match tracked_support_pair_point_at_time(
                &support_records[right].geometry,
                &support_records[next].geometry,
                &nodes[right_start].point,
                &nodes[right_start].time,
                time,
                orientation,
                active.pair_branch.get(&(right, next)).copied(),
                policy,
            )? {
                Ok(Some(point)) => point,
                Ok(None) => continue,
                Err(blocker) => return Ok(Err(blocker)),
            };
            let (left_dx, left_dy) = left_other.delta_from(&nodes[shared_node].point);
            let (right_dx, right_dy) = right_other.delta_from(&nodes[shared_node].point);
            let direction = &left_dx * &right_dx + &left_dy * &right_dy;
            match real_sign(&direction, policy) {
                Some(RealSign::Positive) => {}
                Some(RealSign::Negative | RealSign::Zero) => continue,
                None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            }
            let left_distance = &left_dx * &left_dx + &left_dy * &left_dy;
            let right_distance = &right_dx * &right_dx + &right_dy * &right_dy;
            let Some(order) = compare_reals(&left_distance, &right_distance, policy) else {
                return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering));
            };
            overlap = Some((
                previous,
                left,
                right,
                next,
                shared_node,
                left_start,
                right_start,
                left_other,
                right_other,
                order,
            ));
            break;
        }
        let Some((
            previous,
            left,
            right,
            next,
            shared_node,
            left_start,
            right_start,
            left_other,
            right_other,
            order,
        )) = overlap
        else {
            break;
        };
        // Each overlap consumes a contiguous part of these two rows.
        let incident = [left, right];
        let pairs = [(previous, left), (left, right), (right, next)];
        let (point, removed_supports, retained_pair, branch_witness, removed_pairs) = match order {
            Ordering::Greater => (
                right_other,
                &incident[1..],
                (left, next),
                Some(left_other),
                &pairs[1..],
            ),
            Ordering::Less => (
                left_other,
                &incident[..1],
                (previous, right),
                Some(right_other),
                &pairs[..2],
            ),
            Ordering::Equal => (
                left_other,
                &incident[..],
                (previous, next),
                None,
                &pairs[..],
            ),
        };
        let mut transition_node = None;
        for support in removed_supports {
            let node = match recorded_support_event_node(
                nodes,
                &mut event_nodes,
                point.clone(),
                time.clone(),
                *support,
                support_records,
                policy,
            )? {
                Ok(node) => node,
                Err(blocker) => return Ok(Err(blocker)),
            };
            transition_node = Some(node);
            require_slots(storage::push(&mut trimmed, (*support, node)))?;
        }
        let transition_node = transition_node.expect("overlap removes at least one support");
        let arc_pair = match order {
            Ordering::Greater => (right, next),
            Ordering::Less => (previous, left),
            Ordering::Equal => (previous, left),
        };
        if let Err(blocker) = add_recorded_shape_preserving_arc(
            arcs,
            nodes,
            match order {
                Ordering::Greater => right_start,
                Ordering::Less | Ordering::Equal => left_start,
            },
            transition_node,
            arc_pair,
            support_records,
            orientation,
            policy,
        )? {
            return Ok(Err(blocker));
        }
        if order == Ordering::Equal
            && let Err(blocker) = add_recorded_shape_preserving_arc(
                arcs,
                nodes,
                right_start,
                transition_node,
                (right, next),
                support_records,
                orientation,
                policy,
            )?
        {
            return Ok(Err(blocker));
        }
        add_arc(
            arcs,
            shared_node,
            transition_node,
            StraightSkeletonArcKind2::TerminalRidge,
        )?;
        for &pair in removed_pairs {
            active.pair_start.remove(&pair);
            active.pair_branch.remove(&pair);
        }
        active
            .supports
            .retain(|support| !removed_supports.contains(support));
        if active.supports.len() >= 2 {
            active.pair_start.insert(retained_pair, transition_node);
            if let Some(witness) = branch_witness
                && let Some(measure) = support_pair_branch_measure(
                    &support_records[retained_pair.0].geometry,
                    &support_records[retained_pair.1].geometry,
                    &witness,
                )
            {
                match real_sign(&measure, policy) {
                    Some(sign @ (RealSign::Positive | RealSign::Negative)) => {
                        active.pair_branch.insert(retained_pair, sign);
                    }
                    Some(RealSign::Zero) => {}
                    None => {
                        return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                    }
                }
            }
        }
    }
    Ok(Ok(trimmed))
}
