//! Retained parameter components in their certified finite or incident charts.
//!
//! A projective chart is retained as a single fractional-linear map. Its
//! compact endpoint at infinity stays open and has no affine value.
//! Where the ray overlaps a finite chart, the finite chart owns the
//! contacts it includes. A shared chart pair records the remaining
//! positive-length cells for the current query. Event selection handles
//! isolated contacts separately. Refused storage or work leaves an
//! unfinished pair available for retry.

use super::*;
use triomphe::Arc;

/// A positive-length interval in increasing compact parameter order.
/// Both bounds retain their comparison authority, including selected roots.
#[derive(Clone, Debug)]
pub(super) struct ComponentParameterInterval2 {
    /// Lower and upper cuts before endpoint exclusions.
    pub(super) range: CurveParameterRange2,
    /// Whether the lower and upper cuts belong to this interval, respectively.
    pub(super) inclusion: [bool; 2],
}

impl ComponentParameterInterval2 {
    /// Clip a selector cell to the part of the chart that owns it. Both inputs
    /// must admit a shared endpoint for it to survive. A singleton supplies no
    /// free interval and returns `None`, as do disjoint inputs. The selector
    /// checks isolated events separately. An undecided order propagates.
    pub(super) fn intersection(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Self>>> {
        let mut ends = [None, None];
        let mut inclusion = [false; 2];
        for (index, (a, b)) in [
            (self.range.start(), other.range.start()),
            (self.range.end(), other.range.end()),
        ]
        .into_iter()
        .enumerate()
        {
            match a.cmp_by_refinement(b, policy)? {
                Classification::Decided(std::cmp::Ordering::Equal) => {
                    ends[index] = Some(a.clone());
                    inclusion[index] = self.inclusion[index] && other.inclusion[index];
                }
                Classification::Decided(order) => {
                    let use_first = if index == 0 {
                        order.is_gt()
                    } else {
                        order.is_lt()
                    };
                    ends[index] = Some(if use_first { a } else { b }.clone());
                    inclusion[index] = if use_first {
                        self.inclusion[index]
                    } else {
                        other.inclusion[index]
                    };
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        let [start, end] = ends.map(|end| end.expect("both interval bounds were selected"));
        match start.cmp_by_refinement(&end, policy)? {
            Classification::Decided(std::cmp::Ordering::Less) => {
                Ok(Classification::Decided(Some(Self {
                    range: CurveParameterRange2::new_validated(start, end),
                    inclusion,
                })))
            }
            Classification::Decided(_) => Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Test the lower cut first and then the upper cut if needed. An undecided
    /// comparison stops membership testing before the next cut.
    pub(super) fn contains(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        for (bound, included, lower) in [
            (self.range.start(), self.inclusion[0], true),
            (self.range.end(), self.inclusion[1], false),
        ] {
            match parameter.cmp_by_refinement(bound, policy)? {
                Classification::Decided(order) => {
                    let inside = if lower { order.is_gt() } else { order.is_lt() }
                        || (included && order.is_eq());
                    if !inside {
                        return Ok(Classification::Decided(false));
                    }
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        Ok(Classification::Decided(true))
    }
}

/// A compact coordinate `u` maps to a source parameter by `(a + bu)/(c + du)`.
/// The chart retains the original finite owner when an incident ray could
/// otherwise publish the same contact twice.
#[derive(Clone, Debug)]
pub(super) struct ComponentParameterChart2 {
    /// Coefficients `[a, b]`. The incident map has anchor `a` and `b = ±1 − a`.
    numerator: [Real; 2],
    /// Coefficients `[c, d]` for one on finite charts and `1 − u` on a ray.
    denominator: [Real; 2],
    /// Compact bounds before subtracting the finite owner's share.
    interval: ComponentParameterInterval2,
    /// For rays, the source range, inclusion in increasing source order and
    /// direction of travel from the anchor. Finite charts have no prior owner.
    finite_owner: Option<(
        CurveParameterRange2,
        [bool; 2],
        BezierParameterRayDirection2,
    )>,
}

impl ComponentParameterChart2 {
    /// Copy the certified map and compact bounds out of the discovery query.
    /// Finite charts inherit endpoint ownership. Rays exclude the anchor and
    /// the first barrier or infinity. A failed bound conversion propagates.
    pub(super) fn retain(
        chart: ParameterComponentChart2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let range = match chart.compact_range(policy)? {
            Classification::Decided(range) => range.clone(),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let (numerator, denominator, finite_owner) = match chart.mapping {
            ParameterComponentMap2::Identity => (
                [Real::zero(), Real::one()],
                [Real::one(), Real::zero()],
                None,
            ),
            ParameterComponentMap2::Affine(map) => (
                [map.offset.clone(), map.scale.clone()],
                [Real::one(), Real::zero()],
                None,
            ),
            ParameterComponentMap2::Incident(ray) => {
                let direction = match ray.direction {
                    BezierParameterRayDirection2::Increasing => Real::one(),
                    BezierParameterRayDirection2::Decreasing => -Real::one(),
                };
                (
                    [ray.anchor.clone(), direction - ray.anchor],
                    [Real::one(), -Real::one()],
                    Some((
                        chart.domain.finite.clone(),
                        chart.domain.inclusion,
                        ray.direction,
                    )),
                )
            }
        };
        let inclusion = if finite_owner.is_none() {
            chart.domain.inclusion
        } else {
            [false; 2]
        };
        Ok(Classification::Decided(Self {
            numerator,
            denominator,
            interval: ComponentParameterInterval2 { range, inclusion },
            finite_owner,
        }))
    }

    /// Partitions the compact chart after subtracting its finite owner.
    /// Each interior cut keeps the complement of the owner's inclusion.
    /// The anchor and barrier stay open even when a cut is clamped to them.
    /// Only positive-length cells survive. A pole on the certified ray or
    /// inverted cut is an error. Reserve space only when an interval
    /// survives. A refusal or uncertain order discards the entire partition.
    pub(super) fn owned_intervals(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<ComponentParameterInterval2>>> {
        let Some((finite, inclusion, direction)) = &self.finite_owner else {
            return Ok(crate::storage::copy(std::slice::from_ref(&self.interval)));
        };
        let endpoints = decided!(finite.ordered_endpoints(policy)?, Ok);
        let (endpoints, inclusion) = if *direction == BezierParameterRayDirection2::Increasing {
            (endpoints, *inclusion)
        } else {
            ([endpoints[1], endpoints[0]], [inclusion[1], inclusion[0]])
        };
        let anchor = CurveParameter2::from(self.numerator[0].clone());
        let inverse_numerator = [-self.numerator[0].clone(), self.denominator[0].clone()];
        let inverse_denominator = [self.numerator[1].clone(), -self.denominator[1].clone()];
        let range = &self.interval.range;
        let mut cuts = [None, None];
        for ((endpoint, included), cut) in endpoints.into_iter().zip(inclusion).zip(&mut cuts) {
            let on_ray = match endpoint.cmp_by_refinement(&anchor, policy)? {
                Classification::Decided(order) => {
                    if *direction == BezierParameterRayDirection2::Increasing {
                        order.is_gt()
                    } else {
                        order.is_lt()
                    }
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
            let mapped = if on_ray {
                match Self::image(endpoint, &inverse_numerator, &inverse_denominator, policy)? {
                    Classification::Decided(Some(mapped)) => mapped,
                    Classification::Decided(None) => {
                        return Err(CurveError::Topology(
                            "an incident chart inverse has a pole on its certified ray".into(),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            } else {
                range.start().clone()
            };
            // A finite endpoint outside the open ray must not close the
            // ray's anchor or regularity barrier when its cut is clamped.
            let included = if included {
                false
            } else {
                decided!(self.interval.contains(&mapped, policy)?, Ok)
            };
            let mapped = match mapped.cmp_by_refinement(range.start(), policy)? {
                Classification::Decided(order) if order.is_le() => range.start().clone(),
                Classification::Decided(_) => {
                    match mapped.cmp_by_refinement(range.end(), policy)? {
                        Classification::Decided(order) if order.is_ge() => range.end().clone(),
                        Classification::Decided(_) => mapped,
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
            *cut = Some((mapped, included));
        }
        let [(lower, lower_included), (upper, upper_included)] =
            cuts.map(|cut| cut.expect("both finite boundaries were transported"));
        let mut intervals = Vec::new();
        for (start, end, inclusion) in [
            (
                range.start(),
                &lower,
                [self.interval.inclusion[0], lower_included],
            ),
            (
                &upper,
                range.end(),
                [upper_included, self.interval.inclusion[1]],
            ),
        ] {
            match start.cmp_by_refinement(end, policy)? {
                Classification::Decided(std::cmp::Ordering::Less) => {
                    if intervals.is_empty() {
                        intervals = decided!(crate::storage::workspace(2), Ok);
                    }
                    intervals.push(ComponentParameterInterval2 {
                        range: CurveParameterRange2::new_validated(start.clone(), end.clone()),
                        inclusion,
                    })
                }
                Classification::Decided(std::cmp::Ordering::Equal) => {}
                Classification::Decided(std::cmp::Ordering::Greater) => {
                    return Err(CurveError::InvalidCurveRange);
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        Ok(Classification::Decided(intervals))
    }

    /// Apply a forward or inverse map without imposing unit bounds. Keep the
    /// input on identity maps. Return `None` only for a proved pole. Unresolved
    /// denominator signs and unavailable parameter transports propagate.
    fn image(
        parameter: &CurveParameter2,
        numerator: &[Real; 2],
        denominator: &[Real; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        if denominator == &[Real::one(), Real::zero()] {
            if numerator == &[Real::zero(), Real::one()] {
                return Ok(Classification::Decided(Some(parameter.clone())));
            }
            return Ok(parameter
                .affine_image_unbounded(&numerator[1], &numerator[0], policy)?
                .map(Some));
        }
        match parameter.polynomial_sign(denominator, policy)? {
            Classification::Decided(RealSign::Zero) => return Ok(Classification::Decided(None)),
            Classification::Decided(_) => {}
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        Ok(parameter
            .projective_image_unbounded(numerator, denominator, policy)?
            .map(Some))
    }

    /// Recover an owned compact coordinate from a source parameter. A finite
    /// owner takes precedence over a ray. A pole of the inverse map, an open
    /// endpoint or an out-of-range value gives `None`. An unresolved comparison
    /// or transport propagates to the caller.
    pub(super) fn local_parameter(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        if let Some((finite, inclusion, _)) = &self.finite_owner {
            match CurveParameterDomain2::new(finite, None)
                .with_finite_inclusion(*inclusion)
                .contains_finite_parameter(parameter, policy)?
            {
                Classification::Decided(true) => return Ok(Classification::Decided(None)),
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        let inverse_numerator = [-self.numerator[0].clone(), self.denominator[0].clone()];
        let inverse_denominator = [self.numerator[1].clone(), -self.denominator[1].clone()];
        let parameter =
            match Self::image(parameter, &inverse_numerator, &inverse_denominator, policy)? {
                Classification::Decided(Some(parameter)) => parameter,
                other => return Ok(other),
            };
        Ok(self
            .interval
            .contains(&parameter, policy)?
            .map(|inside| inside.then_some(parameter)))
    }
}

/// Retain the owned cells of the chart product in solver order. A chart
/// without positive-length cells makes the product empty. Stop there,
/// leaving isolated contacts to event selection. Only nonempty products
/// require a shared owner. An error or refusal drops any completed axis.
pub(super) fn retain_component_charts(
    charts: [ParameterComponentChart2<'_>; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RetainedComponentDomains2>>> {
    let mut retained = [None, None];
    let mut owned = [Vec::new(), Vec::new()];
    for ((chart, retained), cells) in charts.into_iter().zip(&mut retained).zip(&mut owned) {
        decided!(crate::policy::poll_work(), Ok);
        let chart = decided!(ComponentParameterChart2::retain(chart, policy)?, Ok);
        *cells = decided!(chart.owned_intervals(policy)?, Ok);
        if cells.is_empty() {
            return Ok(crate::policy::decided_after_work(None));
        }
        *retained = Some(chart);
    }
    let charts = retained.map(|chart| chart.expect("both component charts were retained"));
    Ok(Classification::from(crate::storage::proof_owner(charts))
        .map(|charts| Some((charts, owned))))
}

/// A retained locus and its exact clipping domains. Correspondences preserve
/// the solver's local selected roots and fiber ranks. Products retain either
/// fixed parameters or complete interval axes, including point-image families.
#[derive(Clone, Debug)]
pub(crate) struct CurveParameterComponent2 {
    /// Maps from the solver's compact axes to the two original supports.
    charts: Arc<[ComponentParameterChart2; 2]>,
    /// Owned cells in solver order after clipping against the chart domains.
    intervals: [ComponentParameterInterval2; 2],
    /// Relation or fixed coordinates inside the two cells.
    locus: ComponentParameterLocus2,
    /// Whether external operand order reverses the solver's axis order.
    swapped: bool,
    /// Common point certified for every pair, when supplied by the kernel.
    point_image: Option<CurvePoint2>,
}

/// A constrained component is empty, a selected pair, or still has a free axis.
/// The last case is an input requirement, never evidence of no solution.
#[derive(Clone, Debug)]
pub(crate) enum CurveParameterComponentSelection2 {
    /// The constraints exclude every pair on this component.
    Empty,
    /// Exactly one admissible pair remains.
    Selected(
        /// Source parameters in the caller's operand order.
        [CurveParameter2; 2],
    ),
    /// A correspondence or a free product axis still needs a contact.
    NeedsConstraint,
}

/// Compact parameter pairs before any operand swap. A correspondence
/// couples the two axes, while a product constrains each independently.
#[derive(Clone, Debug)]
enum ComponentParameterLocus2 {
    /// One selected branch with transport in either direction.
    Correspondence {
        /// Exact map with the overlap's original selection evidence.
        source: crate::curve_intersection::CurveOverlapCorrespondence2,
        /// Certified first-axis domain in the map's stored traversal order.
        range: CurveParameterRange2,
        /// Inclusion at the stored start and end, even for reversed traversal.
        inclusion: [bool; 2],
    },
    /// One or both axes vary independently within their owned cells.
    Product(
        /// A fixed compact coordinate for each constrained axis and `None` for each free one.
        [Option<CurveParameter2>; 2],
    ),
}

impl CurveParameterComponent2 {
    /// Bind an existing overlap map to its first-axis traversal and owned cells.
    /// The caller supplies the certified relation in the charts' axis order.
    pub(super) fn correspondence(
        source: crate::curve_intersection::CurveOverlapCorrespondence2,
        range: CurveParameterRange2,
        inclusion: [bool; 2],
        charts: Arc<[ComponentParameterChart2; 2]>,
        intervals: [ComponentParameterInterval2; 2],
    ) -> Self {
        Self {
            charts,
            intervals,
            locus: ComponentParameterLocus2::Correspondence {
                source,
                range,
                inclusion,
            },
            swapped: false,
            point_image: None,
        }
    }

    /// Retain the implicit solver's branch, first range and endpoint flags
    /// together so inverse selection can reuse its fiber evidence.
    pub(super) fn implicit(
        source: BezierParameterComponentOverlap2,
        charts: Arc<[ComponentParameterChart2; 2]>,
        intervals: [ComponentParameterInterval2; 2],
    ) -> Self {
        let overlap = source.overlap();
        let range = CurveParameterRange2::from_bezier_range(overlap.first_range().clone());
        let inclusion = [overlap.includes_start(), overlap.includes_end()];
        Self::correspondence(
            crate::curve_intersection::CurveOverlapCorrespondence2::ParameterComponent {
                source,
                swapped: false,
            },
            range,
            inclusion,
            charts,
            intervals,
        )
    }

    /// Bind fixed compact coordinates to independently varying intervals.
    /// At least one coordinate must remain free. A fully specified pair is
    /// an isolated contact and belongs in the caller's event list.
    pub(super) fn product(
        fixed: [Option<CurveParameter2>; 2],
        charts: Arc<[ComponentParameterChart2; 2]>,
        intervals: [ComponentParameterInterval2; 2],
    ) -> Self {
        debug_assert!(fixed.iter().any(Option::is_none));
        Self {
            charts,
            intervals,
            locus: ComponentParameterLocus2::Product(fixed),
            swapped: false,
            point_image: None,
        }
    }

    /// Attach the kernel's proof that every parameter pair maps to one point.
    pub(super) fn with_point_image(mut self, point: CurvePoint2) -> Self {
        self.point_image = Some(point);
        self
    }

    /// Borrow a known constant image. Absence makes no claim about variation.
    pub(crate) fn point_image(&self) -> Option<&CurvePoint2> {
        self.point_image.as_ref()
    }

    /// Returns the original finite chart that selects this axis's source
    /// frame, and whether the component uses its incident extension.
    /// Axis 0 or 1 follows external operand order. An unresolved transport
    /// propagates and a pole at a finite boundary is a topology error.
    /// Work refusal also blocks replay of an already retained range.
    pub(crate) fn source_chart_range(
        &self,
        axis: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(CurveParameterRange2, bool)>> {
        decided!(crate::policy::poll_work(), Ok);
        let chart = &self.charts[if self.swapped { 1 - axis } else { axis }];
        if let Some((finite, _, _)) = &chart.finite_owner {
            return Ok(Classification::Decided((finite.clone(), true)));
        }
        let mut endpoints = [None, None];
        for (parameter, endpoint) in [chart.interval.range.start(), chart.interval.range.end()]
            .into_iter()
            .zip(&mut endpoints)
        {
            *endpoint = Some(
                match ComponentParameterChart2::image(
                    parameter,
                    &chart.numerator,
                    &chart.denominator,
                    policy,
                )? {
                    Classification::Decided(Some(parameter)) => parameter,
                    Classification::Decided(None) => {
                        return Err(CurveError::Topology(
                            "a finite component chart has a pole at its boundary".into(),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                },
            );
        }
        let [start, end] = endpoints.map(|endpoint| endpoint.unwrap());
        Ok(crate::policy::decided_after_work((
            CurveParameterRange2::new_validated(start, end),
            false,
        )))
    }

    /// Exchange external operand roles without rebuilding the stored maps.
    pub(super) fn swapped(mut self) -> Self {
        self.swapped = !self.swapped;
        self
    }

    /// Check two supplied source coordinates against ownership and the retained
    /// relation. A failed comparison propagates without excluding the pair.
    pub(crate) fn contains_pair(
        &self,
        first: &CurveParameter2,
        second: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        Ok(self
            .constrain([Some(first), Some(second)], policy)?
            .map(|selection| match selection {
                CurveParameterComponentSelection2::Empty => false,
                CurveParameterComponentSelection2::Selected(_) => true,
                CurveParameterComponentSelection2::NeedsConstraint => {
                    unreachable!("two specified parameters determine a pair")
                }
            }))
    }

    /// Selects a pair using zero, one or two exact source-chart constraints.
    /// A refused work scope blocks selection even without constraints.
    /// A correspondence determines its opposite contact without reconstructing
    /// a Cartesian point. A product must have every free axis constrained.
    pub(crate) fn constrain(
        &self,
        mut constraints: [Option<&CurveParameter2>; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveParameterComponentSelection2>> {
        use CurveParameterComponentSelection2::{Empty, NeedsConstraint, Selected};
        decided!(crate::policy::decided_after_work(()), Ok);
        if self.swapped {
            constraints.swap(0, 1);
        }
        let mut local = [None, None];
        for (axis, constraint) in constraints.iter().enumerate() {
            let Some(parameter) = constraint else {
                continue;
            };
            let parameter = match self.charts[axis].local_parameter(parameter, policy)? {
                Classification::Decided(Some(parameter)) => parameter,
                Classification::Decided(None) => return Ok(Classification::Decided(Empty)),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
            match self.intervals[axis].contains(&parameter, policy)? {
                Classification::Decided(true) => local[axis] = Some(parameter),
                Classification::Decided(false) => return Ok(Classification::Decided(Empty)),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        match &self.locus {
            ComponentParameterLocus2::Correspondence {
                source,
                range,
                inclusion,
            } => {
                let axis = if local[0].is_some() {
                    0
                } else if local[1].is_some() {
                    1
                } else {
                    return Ok(Classification::Decided(NeedsConstraint));
                };
                let contains_first =
                    |first: &CurveParameter2| -> CurveResult<Classification<bool>> {
                        match CurveParameterDomain2::new(range, None)
                            .contains_finite_parameter(first, policy)?
                        {
                            Classification::Decided(true) => (),
                            other => return Ok(other),
                        }
                        for (boundary, included) in
                            [(range.start(), inclusion[0]), (range.end(), inclusion[1])]
                        {
                            if !included {
                                match first.same_value(boundary, policy)? {
                                    Classification::Decided(true) => {
                                        return Ok(Classification::Decided(false));
                                    }
                                    Classification::Decided(false) => (),
                                    Classification::Uncertain(reason) => {
                                        return Ok(Classification::Uncertain(reason));
                                    }
                                }
                            }
                        }
                        Ok(Classification::Decided(true))
                    };
                // Exclude a first-axis constraint before asking the algebraic
                // correspondence to transport it outside its certified range.
                if let Some(first) = &local[0] {
                    match contains_first(first)? {
                        Classification::Decided(true) => (),
                        Classification::Decided(false) => {
                            return Ok(Classification::Decided(Empty));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                let mapped = match source.map_parameter(
                    local[axis].as_ref().expect("a constrained contact"),
                    axis == 0,
                    policy,
                )? {
                    Classification::Decided(Some(mapped)) => mapped,
                    Classification::Decided(None) => return Ok(Classification::Decided(Empty)),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                if let Some(other) = &local[1 - axis] {
                    match mapped.same_value(other, policy)? {
                        Classification::Decided(true) => (),
                        Classification::Decided(false) => {
                            return Ok(Classification::Decided(Empty));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                } else {
                    local[1 - axis] = Some(mapped);
                }
                let first = local[0]
                    .as_ref()
                    .expect("a correspondence determines both contacts");
                match if axis == 0 {
                    Classification::Decided(true)
                } else {
                    contains_first(first)?
                } {
                    Classification::Decided(true) => (),
                    Classification::Decided(false) => return Ok(Classification::Decided(Empty)),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            ComponentParameterLocus2::Product(fixed) => {
                for (parameter, fixed) in local.iter_mut().zip(fixed) {
                    if let Some(fixed) = fixed {
                        if let Some(parameter) = parameter {
                            match parameter.same_value(fixed, policy)? {
                                Classification::Decided(true) => (),
                                Classification::Decided(false) => {
                                    return Ok(Classification::Decided(Empty));
                                }
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            }
                        } else {
                            *parameter = Some(fixed.clone());
                        }
                    }
                }
                if local.iter().any(Option::is_none) {
                    return Ok(Classification::Decided(NeedsConstraint));
                }
            }
        }
        let local = local.map(|parameter| parameter.expect("every contact is determined"));
        let mut selected = [None, None];
        for (axis, parameter) in local.iter().enumerate() {
            match self.intervals[axis].contains(parameter, policy)? {
                Classification::Decided(true) => (),
                Classification::Decided(false) => return Ok(Classification::Decided(Empty)),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
            selected[axis] = Some(if let Some(original) = constraints[axis] {
                original.clone()
            } else {
                let chart = &self.charts[axis];
                match ComponentParameterChart2::image(
                    parameter,
                    &chart.numerator,
                    &chart.denominator,
                    policy,
                )? {
                    Classification::Decided(Some(parameter)) => {
                        // Recheck chart ownership after forward transport. A
                        // computed contact cannot claim a finite owner's point
                        // through an overlapping incident chart.
                        match chart.local_parameter(&parameter, policy)? {
                            Classification::Decided(Some(_)) => parameter,
                            Classification::Decided(None) => {
                                return Ok(Classification::Decided(Empty));
                            }
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                    Classification::Decided(None) => return Ok(Classification::Decided(Empty)),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            });
        }
        let mut selected = selected.map(|parameter| parameter.expect("both source contacts"));
        if self.swapped {
            selected.swap(0, 1);
        }
        Ok(Classification::Decided(Selected(selected)))
    }
}

/// Retains an already-complete finite kernel result without discarding its
/// source maps, selected component evidence or constant point-image identity.
/// The input domains must have no incident extensions. Selected overlap
/// records take precedence. For other overlaps, use the rational parallel
/// map when available or the source map for a source correspondence.
/// Isolated contacts stay in the kernel result. Any unresolved conversion
/// stops retention of the whole list. Shared chart allocation and list
/// growth are fallible. Refusal discards every unpublished component.
pub(super) fn retain_finite_parallel_components(
    first: &BezierParallel2,
    second: &BezierParallel2,
    intersections: &BezierParallelPairIntersectionSet2,
    domains: [CurveParameterDomain2<'_>; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<CurveParameterComponent2>>> {
    decided!(crate::policy::poll_work(), Ok);
    debug_assert!(domains.iter().all(|domain| domain.extension.is_none()));
    if intersections.overlaps().is_empty() && intersections.parameter_components().is_empty() {
        return Ok(Classification::Decided(Vec::new()));
    }
    let mut charts = [None, None];
    for (domain, chart) in domains.into_iter().zip(&mut charts) {
        let [lower, upper] = decided!(domain.finite.ordered_endpoints(policy)?, Ok);
        *chart = Some(ComponentParameterChart2 {
            numerator: [Real::zero(), Real::one()],
            denominator: [Real::one(), Real::zero()],
            interval: ComponentParameterInterval2 {
                range: CurveParameterRange2::new_validated(lower.clone(), upper.clone()),
                inclusion: domain.inclusion,
            },
            finite_owner: None,
        });
    }
    let charts = charts.map(|chart| chart.expect("both finite source domains were retained"));
    let intervals = charts.each_ref().map(|chart| chart.interval.clone());
    let charts = decided!(
        Classification::from(crate::storage::proof_owner(charts)),
        Ok
    );
    let mut components = Vec::new();
    let mut rational_images = None;
    for overlap in intersections.overlaps() {
        decided!(crate::policy::poll_work(), Ok);
        let mut selected = false;
        for source in intersections
            .component_overlaps()
            .iter()
            .filter(|source| source.overlap() == overlap)
        {
            decided!(
                crate::storage::push(
                    &mut components,
                    CurveParameterComponent2::implicit(
                        source.clone(),
                        Arc::clone(&charts),
                        intervals.clone(),
                    )
                ),
                Ok
            );
            selected = true;
        }
        if selected {
            continue;
        }
        if rational_images.is_none() {
            let mut images = [None, None];
            for ((parallel, domain), image) in
                [first, second].into_iter().zip(domains).zip(&mut images)
            {
                *image = Some(
                    match parallel
                        .exact_rational_parallel_component_on_regular_range(domain.finite, policy)?
                    {
                        Classification::Decided(Some(component)) => component.curve().clone(),
                        Classification::Decided(None) => parallel.source().to_rational_bezier()?,
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    },
                );
            }
            rational_images =
                Some(images.map(|image| image.expect("both exact source maps were retained")));
        }
        let images = rational_images
            .as_ref()
            .expect("rational source correspondence");
        let correspondence = crate::curve_intersection::CurveOverlapCorrespondence2::rational(
            decided!(
                RationalBezierOverlapParameterCorrespondence2::for_overlap(
                    &images[0], &images[1], overlap, policy,
                ),
                Ok
            ),
            overlap,
        );
        decided!(
            crate::storage::push(
                &mut components,
                CurveParameterComponent2::correspondence(
                    correspondence,
                    CurveParameterRange2::from_bezier_range(overlap.first_range().clone()),
                    [overlap.includes_start(), overlap.includes_end()],
                    Arc::clone(&charts),
                    intervals.clone(),
                )
            ),
            Ok
        );
    }
    for component in intersections.parameter_components() {
        decided!(crate::policy::poll_work(), Ok);
        decided!(
            crate::storage::push(
                &mut components,
                CurveParameterComponent2::product(
                    [component.first_parameter(), component.second_parameter()]
                        .map(|parameter| parameter.cloned().map(CurveParameter2::from)),
                    Arc::clone(&charts),
                    intervals.clone(),
                )
                .with_point_image(component.point().clone()),
            ),
            Ok
        );
    }
    Ok(crate::policy::decided_after_work(components))
}

/// Exact chart ownership and contact selection under both predicate policies.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{decided_ok as decided, ratio as q};

    /// Reversing traversal leaves lower/upper ownership unchanged. Each
    /// interior cut belongs to exactly one of the ray and the finite chart.
    /// A barrier coinciding with an excluded finite endpoint stays open.
    #[test]
    fn reversed_half_open_owner_partitions_both_ray_directions() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (direction, sign) in [
                (BezierParameterRayDirection2::Increasing, 1),
                (BezierParameterRayDirection2::Decreasing, -1),
            ] {
                let anchor = Real::zero();
                let barrier = BezierParameter2::Exact(Real::from(4 * sign));
                let finite = CurveParameterRange2::new_validated(
                    Real::from(4 * sign).into(),
                    Real::from(2 * sign).into(),
                );
                for inclusion in [[false, true], [true, false]] {
                    for bounded in [false, true] {
                        let ray = BezierParameterRay2 {
                            anchor: &anchor,
                            direction,
                            barrier: bounded.then_some(&barrier),
                        };
                        let range = std::cell::OnceCell::new();
                        let domain = CurveParameterDomain2::new(&finite, Some(ray))
                            .with_finite_inclusion(inclusion);
                        let chart = decided(ComponentParameterChart2::retain(
                            ParameterComponentChart2 {
                                domain,
                                mapping: ParameterComponentMap2::Incident(ray),
                                range: &range,
                            },
                            &policy,
                        ));
                        let owned = decided(chart.owned_intervals(&policy));
                        assert_eq!(owned.len(), if bounded { 1 } else { 2 });
                        for k in 0..=5 {
                            let source = CurveParameter2::from(Real::from(k * sign));
                            let compact = CurveParameter2::from(q(k.into(), (k + 1).into()));
                            let finite_owns = match k * sign {
                                t if t == (2 * sign).min(4 * sign) => inclusion[0],
                                t if t == (2 * sign).max(4 * sign) => inclusion[1],
                                _ => k == 3,
                            };
                            let on_ray = k > 0 && (!bounded || k < 4) && !finite_owns;
                            assert_eq!(
                                decided(domain.contains_finite_parameter(&source, &policy)),
                                finite_owns
                            );
                            assert_eq!(
                                decided(chart.local_parameter(&source, &policy)).is_some(),
                                on_ray
                            );
                            assert_eq!(
                                owned
                                    .iter()
                                    .filter(|interval| decided(
                                        interval.contains(&compact, &policy)
                                    ))
                                    .count(),
                                usize::from(on_ray)
                            );
                        }
                    }
                }
            }
        }
    }

    /// No constraints leave a free product underdetermined. That outcome
    /// is unavailable when the enclosing operation has already stopped.
    #[test]
    fn component_selection_refusal_precedes_free_axis_result() {
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        let interval = ComponentParameterInterval2 {
            range: CurveParameterRange2::unit(),
            inclusion: [true; 2],
        };
        let chart = ComponentParameterChart2 {
            numerator: [Real::zero(), Real::one()],
            denominator: [Real::one(), Real::zero()],
            interval: interval.clone(),
            finite_owner: None,
        };
        let product = CurveParameterComponent2::product(
            [None, None],
            Arc::new([chart.clone(), chart]),
            [interval.clone(), interval],
        );
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let select = || product.constrain([None, None], &policy);
            let refused = with_budget(WorkBudget::ZERO, || {
                consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
                assert!(matches!(
                    select().unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ));
            });
            assert_eq!(
                refused.result.unwrap_err().kind(),
                WorkKind::AlgebraicPromotion
            );
            assert!(matches!(
                decided(select()),
                CurveParameterComponentSelection2::NeedsConstraint
            ));
        }
    }

    /// Check that the two open pieces exclude the closed finite owner, the
    /// anchor and infinity, and recover each admitted source coordinate.
    #[test]
    fn incident_charts_keep_poles_and_finite_ownership_excluded() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for direction in [
                BezierParameterRayDirection2::Increasing,
                BezierParameterRayDirection2::Decreasing,
            ] {
                let sign = if direction == BezierParameterRayDirection2::Increasing {
                    1
                } else {
                    -1
                };
                let finite = CurveParameterRange2::new_validated(
                    Real::from(2 * sign).into(),
                    Real::from(4 * sign).into(),
                );
                let anchor = Real::zero();
                let ray = BezierParameterRay2 {
                    anchor: &anchor,
                    direction,
                    barrier: None,
                };
                let range = std::cell::OnceCell::new();
                let chart = decided(ComponentParameterChart2::retain(
                    ParameterComponentChart2 {
                        domain: CurveParameterDomain2::new(&finite, Some(ray)),
                        mapping: ParameterComponentMap2::Incident(ray),
                        range: &range,
                    },
                    &policy,
                ));
                let refused = crate::storage::refuse_workspace_for::<ComponentParameterInterval2, _>(
                    2,
                    || chart.owned_intervals(&policy),
                );
                assert!(matches!(
                    refused,
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
                let owned = decided(chart.owned_intervals(&policy));
                assert_eq!(owned.len(), 2);
                for (value, count) in [
                    (q(0, 1), 0),
                    (q(1, 2), 1),
                    (q(2, 3), 0),
                    (q(3, 4), 0),
                    (q(4, 5), 0),
                    (q(9, 10), 1),
                    (q(1, 1), 0),
                ] {
                    let value = CurveParameter2::from(value);
                    assert_eq!(
                        owned
                            .iter()
                            .filter(|interval| decided(interval.contains(&value, &policy)))
                            .count(),
                        count
                    );
                }
                for (source, expected) in [
                    (sign, Some(q(1, 2))),
                    (2 * sign, None),
                    (3 * sign, None),
                    (4 * sign, None),
                    (9 * sign, Some(q(9, 10))),
                    (-sign, None),
                    (0, None),
                ] {
                    let local = decided(chart.local_parameter(&Real::from(source).into(), &policy));
                    match (local, expected) {
                        (Some(local), Some(expected)) => {
                            assert!(decided(local.same_value(&expected.into(), &policy)))
                        }
                        (None, None) => (),
                        _ => panic!("incident chart violated finite ownership"),
                    }
                }
                assert!(
                    decided(ComponentParameterChart2::image(
                        &Real::one().into(),
                        &chart.numerator,
                        &chart.denominator,
                        &policy,
                    ))
                    .is_none()
                );
            }
        }
    }

    /// A fixed coordinate must match exactly after either operand ordering.
    /// Two free coordinates still obey their own half-open intervals.
    #[test]
    fn product_components_keep_fixed_axes_and_operand_roles() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let interval = ComponentParameterInterval2 {
                range: CurveParameterRange2::unit(),
                inclusion: [true, false],
            };
            let chart = ComponentParameterChart2 {
                numerator: [Real::zero(), Real::one()],
                denominator: [Real::one(), Real::zero()],
                interval: interval.clone(),
                finite_owner: None,
            };
            let charts = Arc::new([chart.clone(), chart]);
            let point = CurvePoint2::from(Point2::new(Real::zero(), Real::zero()));
            let fixed = CurveParameter2::from(q(1, 2));
            let component = CurveParameterComponent2::product(
                [Some(fixed.clone()), None],
                charts.clone(),
                [interval.clone(), interval.clone()],
            )
            .with_point_image(point.clone());
            assert!(component.point_image.is_some());
            for (first, second, expected) in [
                (q(1, 2), q(0, 1), true),
                (q(1, 2), q(1, 1), false),
                (q(1, 3), q(1, 2), false),
                (q(1, 2), q(1, 3), true),
            ] {
                let first = CurveParameter2::from(first);
                let second = CurveParameter2::from(second);
                assert_eq!(
                    decided(component.contains_pair(&first, &second, &policy)),
                    expected
                );
                assert_eq!(
                    decided(
                        component
                            .clone()
                            .swapped()
                            .contains_pair(&second, &first, &policy)
                    ),
                    expected
                );
            }
            let product = CurveParameterComponent2::product(
                [None, None],
                charts,
                [interval.clone(), interval],
            )
            .with_point_image(point);
            assert!(decided(product.contains_pair(
                &q(1, 3).into(),
                &q(2, 3).into(),
                &policy
            )));
            assert!(!decided(product.contains_pair(
                &Real::one().into(),
                &q(2, 3).into(),
                &policy
            )));
        }
    }

    /// A compatible fixed contact alone leaves an affine product free. An
    /// irrational free contact recovers both parameters in operand order.
    #[test]
    fn contact_constraints_distinguish_free_axes_from_empty_components() {
        use CurveParameterComponentSelection2::{Empty, NeedsConstraint, Selected};
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let interval = ComponentParameterInterval2 {
                range: CurveParameterRange2::unit(),
                inclusion: [true, false],
            };
            let chart = ComponentParameterChart2 {
                numerator: [Real::from(2), Real::from(3)],
                denominator: [Real::one(), Real::zero()],
                interval: interval.clone(),
                finite_owner: None,
            };
            let charts = Arc::new([chart.clone(), chart]);
            let fixed = CurveParameter2::from(q(1, 2));
            let free = CurveParameter2::from(Real::from(2).sqrt().unwrap() + Real::from(2));
            let fixed_source = CurveParameter2::from(q(7, 2));
            for swapped in [false, true] {
                let mut component = CurveParameterComponent2::product(
                    [Some(fixed.clone()), None],
                    charts.clone(),
                    [interval.clone(), interval.clone()],
                );
                if swapped {
                    component = component.swapped();
                }
                /// Pass the same source constraints through either external operand order.
                fn inputs(
                    mut pair: [Option<&CurveParameter2>; 2],
                    swapped: bool,
                ) -> [Option<&CurveParameter2>; 2] {
                    if swapped {
                        pair.swap(0, 1);
                    }
                    pair
                }
                assert!(matches!(
                    decided(component.constrain([None, None], &policy)),
                    NeedsConstraint
                ));
                assert!(matches!(
                    decided(
                        component.constrain(inputs([Some(&fixed_source), None], swapped), &policy)
                    ),
                    NeedsConstraint
                ));
                let Selected(pair) =
                    decided(component.constrain(inputs([None, Some(&free)], swapped), &policy))
                else {
                    panic!("the remaining free axis was constrained");
                };
                assert_eq!(pair[usize::from(!swapped)], free);
                assert!(decided(
                    pair[usize::from(swapped)].same_value(&fixed_source, &policy)
                ));
                assert!(decided(
                    component.contains_pair(&pair[0], &pair[1], &policy)
                ));
                assert!(matches!(
                    decided(component.constrain(inputs([Some(&free), None], swapped), &policy)),
                    Empty
                ));
                let excluded = CurveParameter2::from(Real::from(5));
                assert!(matches!(
                    decided(component.constrain(inputs([None, Some(&excluded)], swapped), &policy)),
                    Empty
                ));
            }
            let product = CurveParameterComponent2::product(
                [None, None],
                charts,
                [interval.clone(), interval],
            );
            assert!(matches!(
                decided(product.constrain([Some(&free), None], &policy)),
                NeedsConstraint
            ));
            assert!(matches!(
                decided(product.constrain([Some(&free), Some(&fixed_source)], &policy)),
                Selected(_)
            ));
        }
    }

    /// Transport the diagonal relation through oppositely oriented affine
    /// maps and a ray. Check both directions, a reversed first range and
    /// contacts that belong exclusively to the finite chart.
    #[test]
    fn one_contact_replays_correspondence_through_both_source_charts() {
        use CurveParameterComponentSelection2::{Empty, NeedsConstraint, Selected};
        let equation =
            BivariatePolynomial::new(vec![vec![Real::zero(), -Real::one()], vec![Real::one()]]);
        let positive = BivariatePolynomial::new(vec![vec![Real::one()]]);
        let config = CurveIntersectionResultantConfig {
            min_precision: PARALLEL_INTERSECTION_RESULTANT_PRECISION,
            max_resultant_degree: MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let selection = decided(select_parameter_component_in_domain(
                &equation,
                &ParameterComponentSelector2::Positive(&positive, None),
                [CurveParameterDomain2::new(&CurveParameterRange2::unit(), None); 2],
                ParameterComponentQuery2::AllComponents(None),
                &policy,
                config,
            ));
            assert_eq!(selection.components.len(), 1);
            let mut component = selection.components.into_iter().next().unwrap();
            let interval = ComponentParameterInterval2 {
                range: CurveParameterRange2::unit(),
                inclusion: [false, false],
            };
            component.charts = Arc::new([
                ComponentParameterChart2 {
                    numerator: [Real::from(2), Real::from(3)],
                    denominator: [Real::one(), Real::zero()],
                    interval: interval.clone(),
                    finite_owner: None,
                },
                ComponentParameterChart2 {
                    numerator: [Real::from(5), Real::from(-2)],
                    denominator: [Real::one(), Real::zero()],
                    interval: interval.clone(),
                    finite_owner: None,
                },
            ]);
            component.intervals = [interval.clone(), interval.clone()];
            let local = Real::from(2).sqrt().unwrap() / Real::from(2);
            let local = local.unwrap();
            let first = CurveParameter2::from(Real::from(2) + Real::from(3) * &local);
            let second = CurveParameter2::from(Real::from(5) - Real::from(2) * &local);
            for swapped in [false, true] {
                let component = if swapped {
                    component.clone().swapped()
                } else {
                    component.clone()
                };
                let expected = if swapped {
                    [&second, &first]
                } else {
                    [&first, &second]
                };
                assert!(matches!(
                    decided(component.constrain([None, None], &policy)),
                    NeedsConstraint
                ));
                for axis in 0..2 {
                    let mut constraints = [None, None];
                    constraints[axis] = Some(expected[axis]);
                    let Selected(pair) = decided(component.constrain(constraints, &policy)) else {
                        panic!("one contact determines the corresponding contact");
                    };
                    assert_eq!(&pair[axis], expected[axis]);
                    assert!(decided(
                        pair[1 - axis].same_value(expected[1 - axis], &policy)
                    ));
                    assert!(decided(
                        component.contains_pair(&pair[0], &pair[1], &policy)
                    ));
                }
                let wrong = CurveParameter2::from(Real::from(4));
                assert!(matches!(
                    decided(component.constrain([Some(expected[0]), Some(&wrong)], &policy)),
                    Empty
                ));
                let endpoint = CurveParameter2::from(Real::from(5));
                assert!(matches!(
                    decided(component.constrain([Some(&endpoint), None], &policy)),
                    Empty
                ));
            }
            // A reversed correspondence range keeps inclusion attached to
            // its stored endpoints, independently of the chart orientation.
            let mut reversed_range = component.clone();
            for chart in Arc::make_mut(&mut reversed_range.charts) {
                chart.interval.inclusion = [true, true];
            }
            for interval in &mut reversed_range.intervals {
                interval.inclusion = [true, true];
            }
            let ComponentParameterLocus2::Correspondence {
                range, inclusion, ..
            } = &mut reversed_range.locus
            else {
                panic!("retained diagonal correspondence");
            };
            *range = CurveParameterRange2::new_validated(Real::one().into(), Real::zero().into());
            *inclusion = [true, false];
            let included = CurveParameter2::from(Real::from(5));
            let excluded = CurveParameter2::from(Real::from(2));
            assert!(matches!(
                decided(reversed_range.constrain([Some(&included), None], &policy)),
                Selected(_)
            ));
            assert!(matches!(
                decided(reversed_range.constrain([Some(&excluded), None], &policy)),
                Empty
            ));
            let included_other = CurveParameter2::from(Real::from(3));
            let excluded_other = CurveParameter2::from(Real::from(5));
            assert!(matches!(
                decided(reversed_range.constrain([None, Some(&included_other)], &policy)),
                Selected(_)
            ));
            assert!(matches!(
                decided(reversed_range.constrain([None, Some(&excluded_other)], &policy)),
                Empty
            ));
            // Forward transport onto a compact incident chart must still
            // subtract that chart's finite owner. Here u maps to u/(1-u),
            // whose points [2,4] belong to a separate finite source chart.
            component.charts = Arc::new([
                ComponentParameterChart2 {
                    numerator: [Real::zero(), Real::one()],
                    denominator: [Real::one(), Real::zero()],
                    interval: interval.clone(),
                    finite_owner: None,
                },
                ComponentParameterChart2 {
                    numerator: [Real::zero(), Real::one()],
                    denominator: [Real::one(), -Real::one()],
                    interval: interval.clone(),
                    finite_owner: Some((
                        CurveParameterRange2::new_validated(
                            Real::from(2).into(),
                            Real::from(4).into(),
                        ),
                        [true; 2],
                        BezierParameterRayDirection2::Increasing,
                    )),
                },
            ]);
            for (local, expected) in [
                (q(1, 2), Some(Real::one())),
                (q(2, 3), None),
                (q(3, 4), None),
                (q(4, 5), None),
                (q(9, 10), Some(Real::from(9))),
            ] {
                let parameter = CurveParameter2::from(local);
                let result = decided(component.constrain([Some(&parameter), None], &policy));
                match (result, expected) {
                    (Selected(pair), Some(expected)) => {
                        assert_eq!(pair[0], parameter);
                        assert!(decided(pair[1].same_value(&expected.into(), &policy)));
                    }
                    (Empty, None) => (),
                    _ => panic!("transported contact violated finite chart ownership"),
                }
            }
        }
    }

    /// Identity chart borrowing the unit range and its query-local bounds.
    fn unit_chart<'a>(
        range: &'a CurveParameterRange2,
        bounds: &'a std::cell::OnceCell<CurveParameterRange2>,
    ) -> ParameterComponentChart2<'a> {
        ParameterComponentChart2 {
            domain: CurveParameterDomain2::new(range, None),
            mapping: ParameterComponentMap2::Identity,
            range: bounds,
        }
    }

    /// A refused or cancelled shared chart allocation leaves the slot retryable.
    #[test]
    fn cut_regression_chart_owner_retry() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let range = CurveParameterRange2::unit();
            let bounds = std::cell::OnceCell::new();
            let chart = unit_chart(&range, &bounds);
            let slot = std::cell::OnceCell::new();
            let retain = || retained_component_domains(&slot, [chart; 2], &policy);
            let result = crate::storage::interrupt_owner::<[ComponentParameterChart2; 2], _>(
                0, None, retain,
            );
            assert!(matches!(
                result,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            assert!(slot.get().is_none());
            let token = crate::CancellationToken::new();
            let attempt = crate::evaluate_with_cancellable_budget(
                policy.predicate_policy(),
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    let result = crate::storage::interrupt_owner::<[ComponentParameterChart2; 2], _>(
                        0,
                        Some(token.clone()),
                        retain,
                    );
                    assert!(matches!(
                        result,
                        Ok(Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted
                        ))
                    ));
                },
            );
            assert_eq!(
                attempt.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            assert!(slot.get().is_none());
            assert_eq!(
                decided(retain()).unwrap().1.each_ref().map(Vec::len),
                [1, 1]
            );
        }
    }

    /// Refusing the second axis discards the first. Even a warm query
    /// slot cannot deliver a retained pair after work has stopped.
    #[test]
    fn cut_regression_chart_interval_retry() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let range = CurveParameterRange2::unit();
            let bounds = std::cell::OnceCell::new();
            let chart = unit_chart(&range, &bounds);
            let slot = std::cell::OnceCell::new();
            let retain = || retained_component_domains(&slot, [chart; 2], &policy);
            let result = crate::storage::interrupt_workspace_for::<ComponentParameterInterval2, _>(
                1, 1, None, retain,
            );
            assert!(matches!(
                result,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            assert!(slot.get().is_none());
            assert_eq!(
                decided(retain()).unwrap().1.each_ref().map(Vec::len),
                [1, 1]
            );
            crate::test_support::after_denial(|| {
                assert!(matches!(
                    retain(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            });
        }
    }

    /// A bounded incident ray already owned by the finite chart contributes
    /// no cells and never needs the opposite axis's interval buffer.
    #[test]
    fn cut_regression_finite_owner_covers_ray() {
        let finite = CurveParameterRange2::unit();
        let anchor = Real::zero();
        let barrier = BezierParameter2::Exact(Real::one());
        let ray = BezierParameterRay2 {
            anchor: &anchor,
            direction: BezierParameterRayDirection2::Increasing,
            barrier: Some(&barrier),
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let ranges = [std::cell::OnceCell::new(), std::cell::OnceCell::new()];
            let charts = [
                ParameterComponentChart2 {
                    domain: CurveParameterDomain2::new(&finite, Some(ray)),
                    mapping: ParameterComponentMap2::Incident(ray),
                    range: &ranges[0],
                },
                unit_chart(&finite, &ranges[1]),
            ];
            let slot = std::cell::OnceCell::new();
            let retain = || retained_component_domains(&slot, charts, &policy);
            assert!(decided(retain()).is_none());
            assert!(matches!(slot.get(), Some(None)));
            assert!(decided(retain()).is_none());
            assert!(ranges[1].get().is_none());
        }
    }

    /// A finite coincidence preserves the identity map after a refused
    /// component append. An aborted query cannot publish even a warm chart.
    #[test]
    fn cut_regression_finite_component_retry() {
        use crate::test_support::point as p;
        let parallel = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 2))
            .parallel_left(Real::zero())
            .unwrap();
        let finite = CurveParameterRange2::unit();
        let domains = [CurveParameterDomain2::new(&finite, None); 2];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let intersections = decided(parallel.parallel_intersections(&parallel, &policy));
            let retain = || {
                retain_finite_parallel_components(
                    &parallel,
                    &parallel,
                    &intersections,
                    domains,
                    &policy,
                )
            };
            let result =
                crate::storage::interrupt_growth::<CurveParameterComponent2, _>(0, None, retain);
            assert!(matches!(
                result,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            let components = decided(retain());
            assert_eq!(components.len(), 1);
            let t = q(1, 3).into();
            assert!(decided(components[0].contains_pair(&t, &t, &policy)));
            assert!(!decided(components[0].contains_pair(
                &t,
                &q(2, 3).into(),
                &policy
            )));
            crate::test_support::after_denial(|| {
                assert!(matches!(
                    components[0].source_chart_range(0, &policy),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            });
        }
    }
}
