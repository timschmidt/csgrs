//! Complete parameter loci and their intersection in the retained source atlas.
use super::*;
use crate::storage;
use std::cmp::Ordering;

/// Require a certified answer and attribute a blocked predicate to intersection.
fn decided<T>(value: Classification<T>) -> ExactCurveResult<T> {
    ExactCurveError::decided(CurveOperation2::Intersection, value)
}
/// Order parameters in their shared chart and propagate invalid or undecided comparisons.
fn compare(
    a: &CurveParameter2,
    b: &CurveParameter2,
    policy: &CurveContext,
) -> ExactCurveResult<Ordering> {
    decided(a.cmp_by_refinement(b, policy).map_err(|cause| {
        ExactCurveError::invalid_unattributed(CurveOperation2::Intersection, cause)
    })?)
}
/// One endpoint of a component, paired across the local and authored charts.
struct ComponentBound<'a> {
    /// Exact local selection before affine transport.
    local: &'a CurveParameter2,
    /// Image in the authored chart, used to order and clip the component.
    global: CurveParameter2,
    /// Whether the component owns this endpoint.
    included: bool,
}

impl CurveLocationComponent2 {
    /// Constructs a nonempty parameter component in an explicit source chart.
    ///
    /// The chart maps local zero/one to `start`/`end`, which must differ.
    /// Local parameters must lie in `[0, 1]`; a singleton must be included.
    /// This checks the chart and its local bounds. It establishes no incidence
    /// with a specific curve or point.
    /// Consumers must validate the current source chart and recompute its image.
    pub fn from_span_parameters(
        span_index: usize,
        start: Real,
        end: Real,
        parameters: CurveParameterSet2,
        endpoint_inclusion: [bool; 2],
    ) -> ExactCurveResult<Self> {
        crate::curve::resolve_curve_operation(
            CurveOperation2::Intersection,
            None,
            &crate::policy::principal_context(),
            |policy| {
                let invalid = || {
                    ExactCurveError::invalid_unattributed(
                        CurveOperation2::Intersection,
                        CurveError::InvalidCurveParameter,
                    )
                };
                if compare(&start.clone().into(), &end.clone().into(), policy)?.is_eq() {
                    return Err(invalid());
                }
                let (a, b) = match &parameters {
                    CurveParameterSet2::Single(p) => (p, p),
                    CurveParameterSet2::Range(r) => (r.start(), r.end()),
                };
                for p in [a, b] {
                    if compare(p, &Real::zero().into(), policy)?.is_lt()
                        || compare(p, &Real::one().into(), policy)?.is_gt()
                    {
                        return Err(invalid());
                    }
                }
                if compare(a, b, policy)?.is_eq() && endpoint_inclusion != [true, true] {
                    return Err(invalid());
                }
                Ok(Self::new(
                    span_index,
                    CurveSpanRange2::from_endpoints(start.clone(), end.clone()),
                    parameters.clone(),
                    endpoint_inclusion,
                ))
            },
        )
        .map(CurveOutcome::into_value)
    }

    /// Transports the parameter chart by `scale * t + offset` and intersects
    /// its image with a closed parameter range. The scale must be nonzero.
    ///
    /// Original local selections, source span identity and excluded endpoints
    /// survive. A singleton intersection retains its source germ. This changes
    /// parameter coordinates; it does not transform or certify a curve image.
    pub fn affine_image_restricted(
        &self,
        scale: &Real,
        offset: &Real,
        domain: &CurveParameterRange2,
    ) -> ExactCurveResult<Option<Self>> {
        crate::curve::resolve_curve_operation(
            CurveOperation2::Intersection,
            None,
            &crate::policy::principal_context(),
            |policy| {
                if compare(&scale.clone().into(), &Real::zero().into(), policy)?.is_eq() {
                    return Err(ExactCurveError::invalid_unattributed(
                        CurveOperation2::Intersection,
                        CurveError::InvalidBezierRange,
                    ));
                }
                let (start, end) = self.span_range.endpoints();
                let mapped = Self::new(
                    self.span_index,
                    CurveSpanRange2::from_endpoints(scale * start + offset, scale * end + offset),
                    self.parameters.clone(),
                    self.endpoint_inclusion,
                );
                let [a, b] = mapped.global_bounds(policy)?;
                let [lower, upper] =
                    decided(domain.ordered_endpoints(policy).map_err(|cause| {
                        ExactCurveError::invalid_unattributed(CurveOperation2::Intersection, cause)
                    })?)?;
                let (lo, li, local_lo) = if compare(&a.global, lower, policy)?.is_lt() {
                    (lower, true, None)
                } else {
                    (&a.global, a.included, Some(a.local))
                };
                let (hi, hi_included, local_hi) = if compare(&b.global, upper, policy)?.is_gt() {
                    (upper, true, None)
                } else {
                    (&b.global, b.included, Some(b.local))
                };
                let local = |p, retained: Option<&CurveParameter2>| match retained {
                    Some(original) => Ok(original.clone()),
                    None => mapped.local_at(p, policy),
                };
                let parameters = match compare(lo, hi, policy)? {
                    Ordering::Greater => return Ok(None),
                    Ordering::Equal if !li || !hi_included => return Ok(None),
                    Ordering::Equal => {
                        CurveParameterSet2::Single(local(lo, local_lo.or(local_hi))?)
                    }
                    Ordering::Less => {
                        CurveParameterSet2::Range(CurveParameterRange2::new_validated(
                            local(lo, local_lo)?,
                            local(hi, local_hi)?,
                        ))
                    }
                };
                Ok(Some(Self::new(
                    mapped.span_index,
                    mapped.span_range,
                    parameters,
                    [li, hi_included],
                )))
            },
        )
        .map(CurveOutcome::into_value)
    }

    /// Decides membership in this parameter component, including its original
    /// endpoint exclusions, without materializing selected endpoints.
    pub fn contains_parameter(&self, parameter: &CurveParameter2) -> ExactCurveResult<bool> {
        crate::curve::resolve_curve_operation(
            CurveOperation2::Intersection,
            None,
            &crate::policy::principal_context(),
            |policy| self.contains(parameter, policy),
        )
        .map(CurveOutcome::into_value)
    }

    /// Assemble already validated local bounds and endpoint ownership in a source span.
    pub(crate) fn new(
        span_index: usize,
        span_range: CurveSpanRange2,
        parameters: CurveParameterSet2,
        endpoint_inclusion: [bool; 2],
    ) -> Self {
        Self {
            span_index,
            span_range,
            parameters,
            endpoint_inclusion,
        }
    }
    /// Original source span index, including distinct one-sided knot charts.
    pub const fn span_index(&self) -> usize {
        self.span_index
    }
    /// Original affine chart from local to authored parameters.
    pub const fn span_range(&self) -> &CurveSpanRange2 {
        &self.span_range
    }
    /// Local component closure, without materializing selected endpoints.
    /// Apply `endpoint_inclusion` to recover the represented set.
    pub const fn local_parameters(&self) -> &CurveParameterSet2 {
        &self.parameters
    }
    /// Inclusion at the local range's start and end; singles include their point.
    pub const fn endpoint_inclusion(&self) -> [bool; 2] {
        self.endpoint_inclusion
    }
    /// The component closure in the authored parameter chart. Range orientation and
    /// endpoint inclusion correspond to the original local range.
    /// A denied evaluation blocks transport even in an identity chart.
    pub fn parameters(&self) -> ExactCurveResult<CurveParameterSet2> {
        let map = |p: &CurveParameter2| {
            CurveLocation2::new(self.span_index, self.span_range.clone(), p.clone()).parameter()
        };
        Ok(match &self.parameters {
            CurveParameterSet2::Single(p) => CurveParameterSet2::Single(map(p)?),
            CurveParameterSet2::Range(r) => CurveParameterSet2::Range(
                CurveParameterRange2::try_new(map(r.start())?, map(r.end())?)?,
            ),
        })
    }
    /// Order the authored endpoint images and move their inclusion flags with them.
    fn global_bounds(&self, policy: &CurveContext) -> ExactCurveResult<[ComponentBound<'_>; 2]> {
        let (a, b) = match &self.parameters {
            CurveParameterSet2::Single(p) => (p, p),
            CurveParameterSet2::Range(r) => (r.start(), r.end()),
        };
        let map = |p: &CurveParameter2| {
            decided(
                CurveLocation2::new(self.span_index, self.span_range.clone(), p.clone())
                    .parameter_with_policy(policy)
                    .map_err(|cause| {
                        ExactCurveError::invalid_unattributed(CurveOperation2::Intersection, cause)
                    })?,
            )
        };
        let mut bounds = [
            ComponentBound {
                local: a,
                global: map(a)?,
                included: self.endpoint_inclusion[0],
            },
            ComponentBound {
                local: b,
                global: map(b)?,
                included: self.endpoint_inclusion[1],
            },
        ];
        if compare(&bounds[0].global, &bounds[1].global, policy)?.is_gt() {
            bounds.swap(0, 1);
        }
        Ok(bounds)
    }
    /// Pull an authored parameter into this nondegenerate span, preserving known endpoints.
    fn local_at(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveParameter2> {
        let (a, b) = self.span_range.endpoints();
        if let Some(BezierParameter2::Exact(value)) = parameter.as_bezier_parameter() {
            if value == a {
                return Ok(Real::zero().into());
            }
            if value == b {
                return Ok(Real::one().into());
            }
        }
        let inverse = (Real::one() / (b - a)).map_err(|cause| {
            ExactCurveError::invalid_unattributed(
                CurveOperation2::Intersection,
                CurveError::from(cause),
            )
        })?;
        decided(
            parameter
                .affine_image_unbounded(&inverse, &(-a * &inverse), policy)
                .map_err(|cause| {
                    ExactCurveError::invalid_unattributed(CurveOperation2::Intersection, cause)
                })?,
        )
    }
    /// Compare against both global bounds with their respective open or closed ends.
    fn contains(&self, p: &CurveParameter2, policy: &CurveContext) -> ExactCurveResult<bool> {
        let [a, b] = self.global_bounds(policy)?;
        let lower = compare(p, &a.global, policy)?;
        let upper = compare(p, &b.global, policy)?;
        Ok((lower.is_gt() || (lower.is_eq() && a.included))
            && (upper.is_lt() || (upper.is_eq() && b.included)))
    }
    /// Lift an isolated location into a closed singleton on its original span.
    fn from_location(location: CurveLocation2) -> Self {
        Self::new(
            location.span_index,
            location.span_range,
            CurveParameterSet2::Single(location.local_parameter),
            [true, true],
        )
    }
}
impl CurvePointLocations2 {
    /// Return a complete owned answer for intersection with the whole domain.
    /// Copy the outer list fallibly and keep each selected parameter intact.
    fn copy_locus(&self, family: CurveFamily2) -> ExactCurveResult<Self> {
        match self {
            Self::EntireCurve => Ok(Self::EntireCurve),
            Self::Locations(items) => {
                location_decision(family, storage::copy(items)).map(Self::Locations)
            }
            Self::Components(items) => {
                location_decision(family, storage::copy(items)).map(Self::Components)
            }
        }
    }

    /// Visit the finite component list in source order after handling the
    /// whole-domain identity. Lift isolated visits one at a time so that
    /// each inner scan needs no temporary list.
    fn components(&self) -> impl Iterator<Item = CurveLocationComponent2> + '_ {
        let (locations, components): (&[_], &[_]) = match self {
            Self::EntireCurve => {
                unreachable!("whole-domain intersections use the identity directly")
            }
            Self::Locations(items) => (items, &[]),
            Self::Components(items) => (&[], items),
        };
        locations
            .iter()
            .cloned()
            .map(CurveLocationComponent2::from_location)
            .chain(components.iter().cloned())
    }
}
impl Curve2 {
    /// Evaluates a selected parameter in an explicit source-span component.
    ///
    /// The component chart must use this curve's current authored parameters.
    /// Span index, chart and component membership are checked before evaluating
    /// the current source germ. This selects a one-sided value at a discontinuous
    /// knot; it does not change ordinary parameter-only evaluation or certify
    /// incidence with a separately supplied query point.
    /// Selected polynomial branches use span zero and the identity source
    /// parameter chart, retaining their original active graph domain.
    pub fn point_at_component(
        &self,
        component: &CurveLocationComponent2,
        parameter: &CurveParameter2,
    ) -> ExactCurveResult<CurvePoint2> {
        crate::curve::resolve_curve_operation(
            CurveOperation2::Evaluation,
            Some(self.family()),
            &crate::policy::principal_context(),
            |policy| {
                let invalid = || {
                    ExactCurveError::invalid(
                        CurveOperation2::Evaluation,
                        self.family(),
                        CurveError::InvalidCurveParameter,
                    )
                };
                if !component.contains(parameter, policy)? {
                    return Err(invalid());
                }
                if self.polynomial_branch().is_some() {
                    let (start, end) = component.span_range.endpoints();
                    if component.span_index != 0
                        || !compare(&start.clone().into(), &Real::zero().into(), policy)?.is_eq()
                        || !compare(&end.clone().into(), &Real::one().into(), policy)?.is_eq()
                    {
                        return Err(invalid());
                    }
                    return Ok(self.point_at_with_policy(parameter, policy)?.into_value());
                }
                let spans = self.source_spans(policy, CurveOperation2::Evaluation)?;
                let span = spans.get(component.span_index).ok_or_else(invalid)?;
                let chart = span.chart();
                let (actual_start, actual_end) = component.span_range.endpoints();
                let (expected_start, expected_end) = chart.endpoints();
                for (actual, expected) in
                    [(actual_start, expected_start), (actual_end, expected_end)]
                {
                    if !compare(&actual.clone().into(), &expected.clone().into(), policy)?.is_eq() {
                        return Err(invalid());
                    }
                }
                Ok(span
                    .curve(CurveOperation2::Evaluation)?
                    .point_at_with_policy(&component.local_at(parameter, policy)?, policy)?
                    .into_value())
            },
        )
        .map(CurveOutcome::into_value)
    }

    /// At a common parameter, compare the two one-sided images when the charts differ.
    fn same_component_source(
        &self,
        a: &CurveLocationComponent2,
        b: &CurveLocationComponent2,
        p: &CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<bool> {
        if a.span_index == b.span_index && a.span_range == b.span_range {
            return Ok(true);
        }
        let spans = self.source_spans(policy, CurveOperation2::Intersection)?;
        let point = |c: &CurveLocationComponent2| -> ExactCurveResult<CurvePoint2> {
            let span = spans.get(c.span_index).ok_or_else(|| {
                ExactCurveError::invalid_unattributed(
                    CurveOperation2::Intersection,
                    CurveError::InvalidCurveParameter,
                )
            })?;
            Ok(span
                .curve(CurveOperation2::Intersection)?
                .point_at_with_policy(&c.local_at(p, policy)?, policy)?
                .into_value())
        };
        decided(point(a)?.same_point(&point(b)?, policy))
    }
    /// Intersects two complete point-preimage results from this same unchanged
    /// curve and source atlas. Parameter equality alone does not identify
    /// distinct source germs at a discontinuous knot. Original open endpoints
    /// and selected parameter evidence survive the intersection.
    ///
    /// The caller supplies loci from the same source. Intersecting with
    /// `EntireCurve` copies the other answer without checking its chart.
    /// Refused list storage and canceled work block the entire result,
    /// including this identity case. Scalar payloads have separate costs.
    pub fn intersect_point_locations(
        &self,
        first: &CurvePointLocations2,
        second: &CurvePointLocations2,
    ) -> ExactCurveResult<CurvePointLocations2> {
        crate::curve::resolve_curve_operation(
            CurveOperation2::Intersection,
            Some(self.family()),
            &crate::policy::principal_context(),
            |policy| {
                if matches!(first, CurvePointLocations2::EntireCurve) {
                    return second.copy_locus(self.family());
                }
                if matches!(second, CurvePointLocations2::EntireCurve) {
                    return first.copy_locus(self.family());
                }
                let mut result = Vec::new();
                for a in first.components() {
                    let ab = a.global_bounds(policy)?;
                    for b in second.components() {
                        let bb = b.global_bounds(policy)?;
                        let (lo, lower_from_first, li) =
                            match compare(&ab[0].global, &bb[0].global, policy)? {
                                Ordering::Less => (&bb[0], false, bb[0].included),
                                Ordering::Greater => (&ab[0], true, ab[0].included),
                                Ordering::Equal => (&ab[0], true, ab[0].included && bb[0].included),
                            };
                        let (hi, hi_included) = match compare(&ab[1].global, &bb[1].global, policy)?
                        {
                            Ordering::Less => (&ab[1], ab[1].included),
                            Ordering::Greater => (&bb[1], bb[1].included),
                            Ordering::Equal => (&ab[1], ab[1].included && bb[1].included),
                        };
                        let set = match compare(&lo.global, &hi.global, policy)? {
                            Ordering::Greater => continue,
                            Ordering::Equal => {
                                if !li
                                    || !hi_included
                                    || !self.same_component_source(&a, &b, &lo.global, policy)?
                                {
                                    continue;
                                }
                                let local = if lower_from_first
                                    || (a.span_index == b.span_index
                                        && a.span_range == b.span_range)
                                {
                                    lo.local.clone()
                                } else {
                                    a.local_at(&lo.global, policy)?
                                };
                                CurveParameterSet2::Single(local)
                            }
                            Ordering::Less => {
                                // Native source atlas interiors are disjoint. A
                                // cross-chart common endpoint is handled above.
                                if a.span_index != b.span_index || a.span_range != b.span_range {
                                    return Err(ExactCurveError::blocked(
                                        CurveOperation2::Intersection,
                                        self.family(),
                                        UncertaintyReason::Unsupported,
                                    ));
                                }
                                CurveParameterSet2::Range(CurveParameterRange2::new_validated(
                                    lo.local.clone(),
                                    hi.local.clone(),
                                ))
                            }
                        };
                        location_decision(
                            self.family(),
                            storage::push(
                                &mut result,
                                CurveLocationComponent2::new(
                                    a.span_index,
                                    a.span_range.clone(),
                                    set,
                                    [li, hi_included],
                                ),
                            ),
                        )?;
                    }
                }
                self.normalize_point_components(result, policy)
            },
        )
        .map(CurveOutcome::into_value)
    }
    /// Remove covered singleton germs, then stably order all survivors by
    /// exact lower endpoint. Ranges precede isolated visits during coverage
    /// checks. Retain the input buffer for the ordered components.
    pub(super) fn normalize_point_components(
        &self,
        mut components: Vec<CurveLocationComponent2>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePointLocations2> {
        let family = self.family();
        let mut ranges = Vec::new();
        for range in
            components.extract_if(.., |c| matches!(c.parameters, CurveParameterSet2::Range(_)))
        {
            location_decision(family, storage::push(&mut ranges, range))?;
        }
        let mut kept = 0;
        for index in 0..components.len() {
            let point = &components[index];
            let [lower, _] = point.global_bounds(policy)?;
            let p = &lower.global;
            let mut duplicate = false;
            for previous in ranges.iter().chain(&components[..kept]) {
                if previous.contains(p, policy)?
                    && self.same_component_source(point, previous, p, policy)?
                {
                    duplicate = true;
                    break;
                }
            }
            if !duplicate {
                components.swap(kept, index);
                kept += 1;
            }
        }
        components.truncate(kept);
        let discrete = ranges.is_empty();
        // Extraction retained capacity for all the original ranges.
        components.extend(ranges);
        // Visit the sorted prefix from the left, preserving predicate order
        // and placing a tied lower bound after its predecessors.
        for end in 0..components.len() {
            let [lower, _] = components[end].global_bounds(policy)?;
            let mut index = 0;
            while index < end
                && !compare(
                    &components[index].global_bounds(policy)?[0].global,
                    &lower.global,
                    policy,
                )?
                .is_gt()
            {
                index += 1;
            }
            components[index..=end].rotate_right(1);
        }
        if !discrete {
            return Ok(CurvePointLocations2::Components(components));
        }
        let mut locations = location_decision(family, storage::workspace(components.len()))?;
        for c in components {
            let CurveParameterSet2::Single(p) = c.parameters else {
                unreachable!("ranges were extracted before deduplication")
            };
            locations.push(CurveLocation2::new(c.span_index, c.span_range, p));
        }
        Ok(CurvePointLocations2::Locations(locations))
    }
}

#[cfg(test)]
#[path = "curve_point_components/storage_tests.rs"]
mod storage_tests;
