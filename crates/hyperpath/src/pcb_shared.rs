//! Exact geometric helpers shared by the PCB clearance modules.
//!
//! Callers supply a certified-only policy for clearance reports. Squared distances,
//! projected bounds and margin witnesses use the original exact coordinates.

use std::cmp::Ordering;

use hyperlimit::{
    Point2, PredicatePolicy, SegmentIntersection, classify_segment_intersection_with_facts,
    compare_reals,
};
use hyperreal::Real;

use crate::pcb::{ClearanceStatus, PadBoardClearanceReport, PcbTrace, TraceClearanceReport};
use crate::segment::LinePathSegment;

/// Check each rectangular edge in order. A violation carries the first proved failing margin, even after an undecided edge.
/// A clear result carries the minimum only if its ordering was certified.
/// The caller supplies the rule comparison in the units of its threshold.
pub(crate) fn classify_margins(
    margins: &[Real; 4],
    policy: PredicatePolicy,
    compare_with_rule: impl Fn(&Real) -> Option<Ordering>,
) -> Option<(ClearanceStatus, Option<Real>)> {
    let mut minimum = Some(&margins[0]);
    let mut all_clear = true;
    for margin in margins {
        if let Some(current) = minimum {
            minimum = match compare_reals(margin, current, policy).value() {
                Some(Ordering::Less) => Some(margin),
                Some(Ordering::Equal | Ordering::Greater) => Some(current),
                None => None,
            };
        }
        match compare_with_rule(margin) {
            Some(Ordering::Less) => {
                return Some((ClearanceStatus::ClearanceViolation, Some(margin.clone())));
            }
            Some(Ordering::Equal | Ordering::Greater) => {}
            None => all_clear = false,
        }
    }
    all_clear.then(|| (ClearanceStatus::CertifiedClear, minimum.cloned()))
}

/// Compare each outer copper extent to its rectangular board edge under the same clearance rule.
pub(crate) fn pad_margin_report(
    margins: &[Real; 4],
    required: &Real,
    policy: PredicatePolicy,
) -> PadBoardClearanceReport {
    match classify_margins(margins, policy, |margin| {
        compare_reals(margin, required, policy).value()
    }) {
        Some((status, copper_gap)) => PadBoardClearanceReport { status, copper_gap },
        None => unknown_pad_board_report(),
    }
}

/// Test a closed radial limit against at least one center or squared distance.
/// Check the remaining diameter before calling `within` with its square.
/// A failed square test proves a violation even when the sign is unknown.
/// Success requires a certified nonnegative sign and every test to pass.
/// An unresolved test cannot hide a later violation.
pub(crate) fn classify_radial_containment<T>(
    remaining_diameter: Real,
    candidates: impl IntoIterator<Item = T>,
    policy: PredicatePolicy,
    within: impl Fn(T, &Real, PredicatePolicy) -> Option<bool>,
) -> ClearanceStatus {
    let mut status = match compare_reals(&remaining_diameter, &Real::zero(), policy).value() {
        Some(Ordering::Less) => return ClearanceStatus::ClearanceViolation,
        Some(Ordering::Equal | Ordering::Greater) => ClearanceStatus::CertifiedClear,
        None => ClearanceStatus::Unknown,
    };
    let limit_squared = remaining_diameter.clone() * remaining_diameter;
    for candidate in candidates {
        match within(candidate, &limit_squared, policy) {
            Some(false) => return ClearanceStatus::ClearanceViolation,
            Some(true) => {}
            None => status = ClearanceStatus::Unknown,
        }
    }
    status
}

/// Compare a squared distance to a squared diameter in common units.
/// Equality satisfies the closed board constraint. An undecided comparison
/// supplies no evidence for either side.
pub(crate) fn within_radial_limit(
    distance_squared: Real,
    limit_squared: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    compare_reals(&(distance_squared * Real::from(4)), limit_squared, policy)
        .value()
        .map(|order| order != Ordering::Greater)
}

/// Compare four times the squared distance to the squared sum of sweep diameters.
/// A polygonal pad contributes zero diameter when distance is measured to its
/// filled boundary. Closed copper contact is a short. For separated copper,
/// compare against the diameter sum plus twice the nonnegative spacing rule.
pub(crate) fn classify_swept_distance(
    distance_squared: Real,
    diameter_sum: &Real,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let four_distance_squared = distance_squared * Real::from(4);
    let overlap_limit_squared = diameter_sum.clone() * diameter_sum.clone();
    let clearance_limit = diameter_sum.clone() + required_clearance.clone() * Real::from(2);
    let clearance_limit_squared = clearance_limit.clone() * clearance_limit;
    let status = match compare_reals(&four_distance_squared, &overlap_limit_squared, policy).value()
    {
        Some(Ordering::Less | Ordering::Equal) => ClearanceStatus::NoShortViolation,
        Some(Ordering::Greater) => {
            match compare_reals(&four_distance_squared, &clearance_limit_squared, policy).value() {
                Some(Ordering::Less) => ClearanceStatus::ClearanceViolation,
                Some(Ordering::Equal | Ordering::Greater) => ClearanceStatus::CertifiedClear,
                None => ClearanceStatus::Unknown,
            }
        }
        None => ClearanceStatus::Unknown,
    };
    TraceClearanceReport {
        status,
        centerline_intersection: None,
        axis_gap: None,
    }
}

/// Compute the signed area determinant of two planar vectors.
pub(crate) fn cross(first: &Point2, second: &Point2) -> Real {
    first.x.clone() * second.y.clone() - first.y.clone() * second.x.clone()
}

/// Contract the two coordinate products into an exact scalar projection.
pub(crate) fn dot(first: &Point2, second: &Point2) -> Real {
    Real::signed_product_sum([true, true], [[&first.x, &second.x], [&first.y, &second.y]])
}

/// Compute the signed determinant of the displacements from the first point to the other two.
pub(crate) fn edge_cross(a: &Point2, b: &Point2, c: &Point2) -> Real {
    let ab_x = b.x.clone() - a.x.clone();
    let ab_y = b.y.clone() - a.y.clone();
    let ac_x = c.x.clone() - a.x.clone();
    let ac_y = c.y.clone() - a.y.clone();
    ab_x * ac_y - ab_y * ac_x
}

/// Project onto a closed segment. A zero-length segment gives the distance to its
/// single endpoint. Beyond either end, use that endpoint's squared distance.
/// In the interior, divide the squared cross product by the squared segment length.
/// An undecided length or projection comparison, negative squared length, or failed
/// scalar division returns `None`.
pub(crate) fn point_segment_distance_squared(
    point: &Point2,
    segment: &LinePathSegment,
    policy: PredicatePolicy,
) -> Option<Real> {
    let ab = Point2::new(
        segment.end().x.clone() - segment.start().x.clone(),
        segment.end().y.clone() - segment.start().y.clone(),
    );
    let ap = Point2::new(
        point.x.clone() - segment.start().x.clone(),
        point.y.clone() - segment.start().y.clone(),
    );
    let bp = Point2::new(
        point.x.clone() - segment.end().x.clone(),
        point.y.clone() - segment.end().y.clone(),
    );
    let length_squared = squared_norm(&ab);
    match compare_reals(&length_squared, &Real::zero(), policy).value()? {
        Ordering::Equal => return Some(squared_norm(&ap)),
        Ordering::Less => return None,
        Ordering::Greater => {}
    }
    let projection = dot(&ap, &ab);
    if !matches!(
        compare_reals(&projection, &Real::zero(), policy).value()?,
        Ordering::Greater
    ) {
        return Some(squared_norm(&ap));
    }
    if !matches!(
        compare_reals(&projection, &length_squared, policy).value()?,
        Ordering::Less
    ) {
        return Some(squared_norm(&bp));
    }
    let cross_value = cross(&ap, &ab);
    let cross_squared = cross_value.clone() * cross_value;
    (cross_squared / length_squared).ok()
}

/// Join consecutive vertices and close the walk. Empty input yields an empty edge
/// list. A singleton yields a point segment. Unresolved endpoint order returns
/// `None` for the whole list. Polygon admission separately checks simplicity.
pub(crate) fn polygon_edges(
    vertices: &[Point2],
    policy: PredicatePolicy,
) -> Option<Vec<LinePathSegment>> {
    (0..vertices.len())
        .map(|index| {
            LinePathSegment::new(
                vertices[index].clone(),
                vertices[(index + 1) % vertices.len()].clone(),
                policy,
            )
            .ok()
        })
        .collect()
}

/// Sum oriented edge determinants, closing the walk from its last vertex to its first.
pub(crate) fn polygon_signed_area_twice(vertices: &[Point2]) -> Real {
    let mut area = Real::zero();
    for index in 0..vertices.len() {
        let current = &vertices[index];
        let next = &vertices[(index + 1) % vertices.len()];
        area = area + current.x.clone() * next.y.clone() - next.x.clone() * current.y.clone();
    }
    area
}

/// Sum both squared vector components as one exact product sum.
pub(crate) fn squared_norm(vector: &Point2) -> Real {
    Real::signed_product_sum(
        [true, true],
        [[&vector.x, &vector.x], [&vector.y, &vector.y]],
    )
}

/// Return an undecided edge rule without a copper-margin witness.
pub(crate) fn unknown_pad_board_report() -> PadBoardClearanceReport {
    PadBoardClearanceReport {
        status: ClearanceStatus::Unknown,
        copper_gap: None,
    }
}

/// Report an undecided trace check without a distance or intersection witness.
pub(crate) fn unknown_trace_report() -> TraceClearanceReport {
    TraceClearanceReport {
        status: ClearanceStatus::Unknown,
        centerline_intersection: None,
        axis_gap: None,
    }
}

/// Initialize the minimum or replace it on a proved decrease. Return the
/// candidate intact if its order is unresolved so a threshold check can
/// still consume it without requiring an exact minimum.
pub(crate) fn update_minimum_distance(
    minimum: &mut Option<Real>,
    candidate: Real,
    policy: PredicatePolicy,
) -> Result<(), Real> {
    if let Some(current) = minimum {
        match compare_reals(&candidate, current, policy).value() {
            Some(Ordering::Less) => {}
            Some(_) => return Ok(()),
            None => return Err(candidate),
        }
    }
    *minimum = Some(candidate);
    Ok(())
}

/// Scan an admitted polygon for its x and y extrema. Any unresolved comparison returns
/// `None`. Both pad constructors validate the vertex count before this call.
///
/// # Panics
///
/// An empty slice has no first vertex to initialize the bounds.
pub(crate) fn vertex_extrema(
    vertices: &[Point2],
    policy: PredicatePolicy,
) -> Option<(Real, Real, Real, Real)> {
    let mut min_x = vertices[0].x.clone();
    let mut max_x = vertices[0].x.clone();
    let mut min_y = vertices[0].y.clone();
    let mut max_y = vertices[0].y.clone();
    for vertex in vertices.iter().skip(1) {
        if compare_reals(&vertex.x, &min_x, policy).value()? == Ordering::Less {
            min_x = vertex.x.clone();
        }
        if compare_reals(&vertex.x, &max_x, policy).value()? == Ordering::Greater {
            max_x = vertex.x.clone();
        }
        if compare_reals(&vertex.y, &min_y, policy).value()? == Ordering::Less {
            min_y = vertex.y.clone();
        }
        if compare_reals(&vertex.y, &max_y, policy).value()? == Ordering::Greater {
            max_y = vertex.y.clone();
        }
    }
    Some((min_x, max_x, min_y, max_y))
}

/// Minimize four endpoint-to-segment squared distances. The caller must first
/// establish disjointness so this minimum represents segment separation. An
/// undecided projection or minimum comparison returns `None`.
pub(crate) fn segment_segment_distance_squared(
    first: &LinePathSegment,
    second: &LinePathSegment,
    policy: PredicatePolicy,
) -> Option<Real> {
    let mut minimum = None;
    update_minimum_distance(
        &mut minimum,
        point_segment_distance_squared(first.start(), second, policy)?,
        policy,
    )
    .ok()?;
    update_minimum_distance(
        &mut minimum,
        point_segment_distance_squared(first.end(), second, policy)?,
        policy,
    )
    .ok()?;
    update_minimum_distance(
        &mut minimum,
        point_segment_distance_squared(second.start(), first, policy)?,
        policy,
    )
    .ok()?;
    update_minimum_distance(
        &mut minimum,
        point_segment_distance_squared(second.end(), first, policy)?,
        policy,
    )
    .ok()?;
    minimum
}

/// Evidence for the least separation of a trace from a pad. Keep comparable
/// distances together until one threshold test suffices. Test incomparable
/// candidates separately. Only certified copper contact overrides uncertainty
/// about another possible short.
pub(crate) struct PadSpacing<F> {
    /// Compare one squared distance with the contact and spacing limits.
    classify: F,
    /// Certified-only policy for incidence and distance comparisons.
    policy: PredicatePolicy,
    /// Combined ruling on candidates outside the running minimum.
    status: ClearanceStatus,
}

impl<F: Fn(Real) -> TraceClearanceReport> PadSpacing<F> {
    /// Begin with no outstanding comparisons. Callers supply a nonempty boundary.
    pub(crate) fn new(policy: PredicatePolicy, classify: F) -> Self {
        Self {
            classify,
            policy,
            status: ClearanceStatus::CertifiedClear,
        }
    }

    /// A contained endpoint proves contact. With one exterior endpoint,
    /// disjointness from every boundary edge suffices to prove the segment
    /// exterior. If both locations are unresolved only contact can settle the rule.
    pub(crate) fn contains_endpoint(
        &mut self,
        trace: &LinePathSegment,
        contains: impl Fn(&Point2) -> Option<bool>,
    ) -> bool {
        let start = contains(trace.start());
        if start == Some(true) {
            return true;
        }
        let end = contains(trace.end());
        if start.is_none() && end.is_none() {
            self.status = ClearanceStatus::Unknown;
        }
        end == Some(true)
    }

    /// An intersection proves contact. Preserve an unresolved incidence
    /// while allowing subsequent point or edge tests to witness a short.
    pub(crate) fn intersects(&mut self, trace: &LinePathSegment, edge: &LinePathSegment) -> bool {
        match classify_segment_intersection_with_facts(
            trace.start(),
            trace.end(),
            edge.start(),
            edge.end(),
            trace.facts().segment,
            edge.facts().segment,
            self.policy,
        )
        .value()
        {
            Some(SegmentIntersection::Disjoint) => false,
            Some(_) => true,
            None => {
                self.merge(ClearanceStatus::Unknown);
                false
            }
        }
    }

    /// Fold the four possible nearest endpoint projections into a minimum.
    /// If any projection is missing, a known distance can still prove contact.
    pub(crate) fn projections(
        &mut self,
        minimum: &mut Option<Real>,
        trace: &LinePathSegment,
        edge: &LinePathSegment,
    ) {
        for (point, segment) in [
            (trace.start(), edge),
            (trace.end(), edge),
            (edge.start(), trace),
            (edge.end(), trace),
        ] {
            match point_segment_distance_squared(point, segment, self.policy) {
                Some(d) => self.include(minimum, d),
                None => self.merge(ClearanceStatus::Unknown),
            }
        }
    }

    /// Keep one distance per comparable group. If the new distance cannot
    /// be ordered against the current best, consume its own rule comparison.
    fn include(&mut self, minimum: &mut Option<Real>, d: Real) {
        if let Err(unordered) = update_minimum_distance(minimum, d, self.policy) {
            self.merge((self.classify)(unordered).status);
        }
    }

    /// A spacing-only violation requires proof that no candidate shorts copper.
    /// Applicability is settled before any distances enter this accumulator.
    fn merge(&mut self, status: ClearanceStatus) {
        use ClearanceStatus::*;
        self.status = match (&self.status, status) {
            (NoShortViolation, _) | (_, NoShortViolation) => NoShortViolation,
            (Unknown, _) | (_, Unknown) => Unknown,
            (ClearanceViolation, _) | (_, ClearanceViolation) => ClearanceViolation,
            (CertifiedClear, CertifiedClear) => CertifiedClear,
            (NotApplicable, _) | (_, NotApplicable) => Unknown,
        };
    }

    /// Feed a certified centerline hit to the rule as a distance of zero,
    /// regardless of any earlier missing projections.
    pub(crate) fn contact(&self) -> TraceClearanceReport {
        (self.classify)(Real::zero())
    }

    /// Consume the final minimum and return the combined rule without a gap witness.
    pub(crate) fn finish(mut self, minimum: Option<Real>) -> TraceClearanceReport {
        if let Some(d) = minimum {
            self.merge((self.classify)(d).status);
        } else {
            self.merge(ClearanceStatus::Unknown);
        }
        TraceClearanceReport {
            status: self.status,
            centerline_intersection: None,
            axis_gap: None,
        }
    }
}

/// Check a simple filled polygon in traversal order. For each disjoint
/// edge, first reduce its projections, then compare with earlier edges.
/// A missing vertex order during edge construction leaves the rule unknown.
pub(crate) fn polygon_pad_spacing(
    trace: &PcbTrace,
    vertices: &[Point2],
    contains: impl Fn(&Point2) -> Option<bool>,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let segment = trace.swept().centerline();
    let mut spacing = PadSpacing::new(policy, |d| {
        classify_swept_distance(d, trace.swept().width(), required_clearance, policy)
    });
    if spacing.contains_endpoint(segment, contains) {
        return spacing.contact();
    }
    let Some(edges) = polygon_edges(vertices, policy) else {
        return unknown_trace_report();
    };
    let mut minimum = None;
    for edge in &edges {
        if spacing.intersects(segment, edge) {
            return spacing.contact();
        }
        let mut nearest = None;
        spacing.projections(&mut nearest, segment, edge);
        if let Some(d) = nearest {
            spacing.include(&mut minimum, d);
        }
    }
    spacing.finish(minimum)
}
