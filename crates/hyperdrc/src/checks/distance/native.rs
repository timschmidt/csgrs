//! Certified boundary queries over the regularized native PCB region.

use std::cmp::Ordering;

use hypercurve::{
    Aabb2, Classification, ExactCurveError, ExactCurveResult, Point2, Segment2, UncertaintyReason,
};

use crate::{PREDICATE_POLICY, PcbGeometryUncertainty, PcbRegion, Scalar};

/// An exact boundary query or its operation-specific PCB uncertainty.
type MetricResult<T> = Result<T, PcbGeometryUncertainty>;

/// An immutable prepared boundary, including material and hole contours.
///
/// Segments come from the authoritative regularized region. Optional outward
/// finite bounds only schedule candidates; absent bounds keep a segment in
/// every query. Neither a report ring nor a failed metric becomes a proof.
pub(in crate::checks) struct PreparedRegionBoundary {
    /// Unbounded index entries first, then finite boxes ordered by minimum x.
    segments: Vec<NativeSegment>,
}

/// One directed boundary span and its optional broad-phase enclosures.
struct NativeSegment {
    /// Authoritative material or hole edge used by the exact narrow phase.
    segment: Segment2,
    /// Closed coordinate bounds when the native extrema were decided.
    bounds: Option<Aabb2>,
    /// Outward floating-point box in minimum-x, minimum-y, maximum-x, maximum-y order.
    finite: Option<[f64; 4]>,
}

/// Retain the first unresolved measurement or ordering during a search.
/// A proved threshold hit or a global minimum of zero can make that
/// decision unnecessary. Invalid input and resource failures interrupt
/// the search immediately.
struct MetricEvidence {
    /// Identify the point or region query in a propagated failure.
    operation: &'static str,
    /// Earliest deferred predicate failure in traversal order.
    unresolved: Option<PcbGeometryUncertainty>,
}

impl MetricEvidence {
    /// Begin a query with no outstanding comparisons.
    fn new(operation: &'static str) -> Self {
        Self {
            operation,
            unresolved: None,
        }
    }

    /// Preserve a blocked predicate without treating it as a measured
    /// distance. Other blockers, including storage denial, must propagate.
    fn measure(&mut self, result: ExactCurveResult<Scalar>) -> MetricResult<Option<Scalar>> {
        match result {
            Ok(squared) => Ok(Some(squared)),
            Err(ExactCurveError::Blocked(blocker))
                if matches!(
                    blocker.reason(),
                    UncertaintyReason::Ordering
                        | UncertaintyReason::RealSign
                        | UncertaintyReason::Predicate
                ) =>
            {
                check_budget(self.operation)?;
                self.unresolved.get_or_insert_with(|| {
                    failure(self.operation, ExactCurveError::Blocked(blocker))
                });
                Ok(None)
            }
            Err(error) => Err(failure(self.operation, error)),
        }
    }

    /// Defer an undecided comparison only while there is still a
    /// possibility of proving the query by another witness.
    fn order(&mut self, left: &Scalar, right: &Scalar) -> MetricResult<Option<Ordering>> {
        match compare(left, right, self.operation) {
            Ok(order) => Ok(Some(order)),
            Err(error) => {
                check_budget(self.operation)?;
                self.unresolved.get_or_insert(error);
                Ok(None)
            }
        }
    }

    /// Require complete evidence when the search found no decisive witness.
    fn finish(self) -> MetricResult<()> {
        self.unresolved.map_or(Ok(()), Err)
    }
}

/// An inclusive threshold and its optional outward index radius.
struct Clearance {
    /// Distinguish an undecided edge from certified separation.
    evidence: MetricEvidence,
    /// Exact square of a certified nonnegative threshold.
    squared: Scalar,
    /// Upper enclosure for scheduling only. Missing bounds keep every edge.
    radius: Option<f64>,
}

impl Clearance {
    /// Exclude negative distances before squaring. A required sign
    /// decision that STRICT cannot certify blocks the search.
    fn new(operation: &'static str, threshold: &Scalar) -> MetricResult<Option<Self>> {
        if compare(threshold, &Scalar::zero(), operation)?.is_lt() {
            return Ok(None);
        }
        Ok(Some(Self {
            evidence: MetricEvidence::new(operation),
            squared: threshold * threshold,
            radius: finite_enclosure(threshold).map(|bounds| bounds[1]),
        }))
    }

    /// Return true only on a certified inclusive hit. A false result
    /// means continue searching. Use [`Self::finish`] after the last pair.
    fn proves_hit(
        &mut self,
        left: Option<&Aabb2>,
        right: Option<&Aabb2>,
        measure: impl FnOnce() -> ExactCurveResult<Scalar>,
    ) -> MetricResult<bool> {
        if lower_bound_squared(left, right).is_some_and(|lower| {
            crate::scalar::compare(&lower, &self.squared) == Some(Ordering::Greater)
        }) {
            return Ok(false);
        }
        let Some(squared) = self.evidence.measure(measure())? else {
            return Ok(false);
        };
        Ok(self
            .evidence
            .order(&squared, &self.squared)?
            .is_some_and(|order| !order.is_gt()))
    }

    /// Only a fully excluded candidate set proves absence.
    fn finish(self) -> MetricResult<bool> {
        self.evidence.finish()?;
        Ok(false)
    }
}

impl PreparedRegionBoundary {
    /// Extract native line and arc contours after validating the source. Empty regions have no edges.
    pub(in crate::checks) fn new(region: &PcbRegion) -> MetricResult<Self> {
        region.evaluate_native("boundary-preparation", |native| {
            if native.is_empty() {
                return Ok(Self { segments: vec![] });
            }
            let native = native
                .native_contours_fast_path()
                .map_err(|error| failure("boundary-preparation", error))?
                .ok_or_else(|| {
                    failure(
                        "boundary-preparation",
                        "region has no exact line/arc boundary",
                    )
                })?;
            let mut segments = native
                .material_contours()
                .iter()
                .chain(native.hole_contours())
                .flat_map(|contour| contour.segments())
                .map(|segment| {
                    let bounds = match Aabb2::from_segment(segment) {
                        Ok(Classification::Decided(bounds)) => Some(bounds),
                        _ => None,
                    };
                    let finite = bounds.as_ref().and_then(finite_bounds);
                    NativeSegment {
                        segment: segment.clone(),
                        bounds,
                        finite,
                    }
                })
                .collect::<Vec<_>>();
            segments.sort_by(|left, right| match (&left.finite, &right.finite) {
                (None, None) => Ordering::Equal,
                (None, Some(_)) => Ordering::Less,
                (Some(_), None) => Ordering::Greater,
                (Some(left), Some(right)) => left[0].total_cmp(&right[0]),
            });
            Ok(Self { segments })
        })
    }

    /// Return the minimum distance between boundaries or `None` if either is empty.
    /// After an unresolved measurement or tie, only a certified contact
    /// can still prove the global minimum here. A positive upper bound
    /// alone leaves the first unresolved predicate blocking the result.
    pub(in crate::checks) fn distance_to(&self, other: &Self) -> MetricResult<Option<Scalar>> {
        evaluate("boundary-distance", || {
            let (outer, indexed) = if self.segments.len() <= other.segments.len() {
                (&self.segments, other)
            } else {
                (&other.segments, self)
            };
            let (Some(first), Some(seed)) = (outer.first(), indexed.segments.first()) else {
                return Ok(None);
            };
            let mut evidence = MetricEvidence::new("boundary-distance");
            let mut minimum = evidence.measure(first.segment.distance_squared(&seed.segment))?;
            for left in outer {
                // After an unresolved pair only a contact can certify
                // the global lower bound without the missing comparison.
                let radius = if evidence.unresolved.is_some() {
                    Some(0.0)
                } else {
                    minimum.as_ref().and_then(|squared| {
                        squared
                            .clone()
                            .sqrt()
                            .ok()
                            .and_then(|value| finite_enclosure(&value).map(|b| b[1]))
                    })
                };
                for right in indexed.candidates(left.finite.as_ref(), radius) {
                    // A refused seed was already visited. While it is
                    // unresolved only a different pair can settle the query.
                    if minimum.is_none() && std::ptr::eq(left, first) && std::ptr::eq(right, seed) {
                        continue;
                    }
                    if let Some(current) = &minimum
                        && lower_bound_squared(left.bounds.as_ref(), right.bounds.as_ref())
                            .is_some_and(|lower| {
                                crate::scalar::compare(&lower, current)
                                    .is_some_and(|order| !order.is_lt())
                            })
                    {
                        continue;
                    }
                    let Some(squared) =
                        evidence.measure(left.segment.distance_squared(&right.segment))?
                    else {
                        continue;
                    };
                    if evidence.unresolved.is_none()
                        && let Some(current) = &minimum
                        && evidence
                            .order(&squared, current)?
                            .is_some_and(|order| !order.is_lt())
                    {
                        continue;
                    }
                    if evidence.order(&squared, &Scalar::zero())? == Some(Ordering::Equal) {
                        return Ok(Some(Scalar::zero()));
                    }
                    if evidence.unresolved.is_none() {
                        minimum = Some(squared);
                    }
                }
            }
            if evidence.unresolved.is_some()
                && let Some(current) = &minimum
                && crate::scalar::compare(current, &Scalar::zero()) == Some(Ordering::Equal)
            {
                return Ok(Some(Scalar::zero()));
            }
            evidence.finish()?;
            minimum
                .map(|squared| {
                    squared
                        .sqrt()
                        .map_err(|error| failure("boundary-distance", error))
                })
                .transpose()
        })
    }

    /// Test inclusive boundary clearance. An empty boundary needs no
    /// sign decision. Otherwise a negative threshold excludes every pair.
    /// A later pair can prove contact after an unresolved comparison.
    pub(in crate::checks) fn within(&self, other: &Self, threshold: &Scalar) -> MetricResult<bool> {
        evaluate("boundary-clearance", || {
            if self.segments.is_empty() || other.segments.is_empty() {
                return Ok(false);
            }
            let Some(mut query) = Clearance::new("boundary-clearance", threshold)? else {
                return Ok(false);
            };
            for left in &self.segments {
                for right in other.candidates(left.finite.as_ref(), query.radius) {
                    if query.proves_hit(left.bounds.as_ref(), right.bounds.as_ref(), || {
                        left.segment.distance_squared(&right.segment)
                    })? {
                        return Ok(true);
                    }
                }
            }
            query.finish()
        })
    }

    /// Test inclusive point clearance against material and hole edges.
    /// Empty boundaries and negative thresholds provide no witness.
    /// An undecided projection blocks absence but can be superseded by a hit.
    pub(in crate::checks) fn point_within(
        &self,
        point: &[Scalar; 2],
        threshold: &Scalar,
    ) -> MetricResult<bool> {
        evaluate("point-boundary-clearance", || {
            if self.segments.is_empty() {
                return Ok(false);
            }
            let Some(mut query) = Clearance::new("point-boundary-clearance", threshold)? else {
                return Ok(false);
            };
            let point = Point2::new(point[0].clone(), point[1].clone());
            let bounds = Aabb2::from_point(point.clone());
            let finite = finite_bounds(&bounds);
            for segment in self.candidates(finite.as_ref(), query.radius) {
                if query.proves_hit(Some(&bounds), segment.bounds.as_ref(), || {
                    segment.segment.point_distance_squared(&point)
                })? {
                    return Ok(true);
                }
            }
            query.finish()
        })
    }

    /// Visit segments whose outward boxes may be within the supplied radius. Missing bounds keep a candidate.
    fn candidates<'a>(
        &'a self,
        query: Option<&'a [f64; 4]>,
        radius: Option<f64>,
    ) -> impl Iterator<Item = &'a NativeSegment> {
        let query = query
            .zip(radius)
            .filter(|(_, radius)| radius.is_finite() && *radius >= 0.0);
        let upper = query.map_or(self.segments.len(), |(bounds, radius)| {
            let maximum_x = (bounds[2] + radius).next_up();
            self.segments.partition_point(|segment| {
                segment
                    .finite
                    .as_ref()
                    .is_none_or(|finite| finite[0] <= maximum_x)
            })
        });
        self.segments[..upper].iter().filter(move |segment| {
            let Some(((bounds, radius), other)) = query.zip(segment.finite.as_ref()) else {
                return true;
            };
            !axis_gap_exceeds(bounds[0], bounds[2], other[0], other[2], radius)
                && !axis_gap_exceeds(bounds[1], bounds[3], other[1], other[3], radius)
        })
    }
}

/// Prepare both regions and measure the shortest connector between their boundaries.
pub(in crate::checks) fn region_boundary_distance(
    left: &PcbRegion,
    right: &PcbRegion,
) -> MetricResult<Option<Scalar>> {
    PreparedRegionBoundary::new(left)?.distance_to(&PreparedRegionBoundary::new(right)?)
}

/// Prepare both boundaries before testing the inclusive Euclidean threshold.
pub(in crate::checks) fn region_boundaries_within(
    left: &PcbRegion,
    right: &PcbRegion,
    threshold: &Scalar,
) -> MetricResult<bool> {
    PreparedRegionBoundary::new(left)?.within(&PreparedRegionBoundary::new(right)?, threshold)
}

/// Prepare the region and test whether any boundary edge is within the threshold of the supplied point.
pub(in crate::checks) fn point_region_boundary_within(
    point: &[Scalar; 2],
    region: &PcbRegion,
    threshold: &Scalar,
) -> MetricResult<bool> {
    PreparedRegionBoundary::new(region)?.point_within(point, threshold)
}

/// Compare a measured distance or rule threshold without dropping an unresolved
/// decision or borrowing the caller's preview policy.
pub(in crate::checks) fn compare_metrics(left: &Scalar, right: &Scalar) -> MetricResult<Ordering> {
    evaluate("boundary-metric-comparison", || {
        compare(left, right, "boundary-metric-comparison")
    })
}

/// Select the nearest measured candidate, retaining failures from every query
/// and comparison. Only a successfully empty boundary has no candidate.
pub(in crate::checks) fn minimum_metric<T>(
    candidates: impl IntoIterator<Item = MetricResult<Option<(T, Scalar)>>>,
) -> MetricResult<Option<(T, Scalar)>> {
    evaluate("boundary-metric-minimum", || {
        let mut minimum: Option<(T, Scalar)> = None;
        for candidate in candidates {
            let Some(candidate) = candidate? else {
                continue;
            };
            if minimum.as_ref().map_or(Ok(true), |current| {
                compare(&candidate.1, &current.1, "boundary-metric-minimum")
                    .map(|order| order.is_lt())
            })? {
                minimum = Some(candidate);
            }
        }
        Ok(minimum)
    })
}

/// Attach the operation name and diagnostic detail to a native metric failure.
fn failure(operation: &str, detail: impl std::fmt::Display) -> PcbGeometryUncertainty {
    PcbGeometryUncertainty {
        operation: operation.to_owned(),
        source: None,
        detail: detail.to_string(),
    }
}

/// Run a strict query outside any preview and preserve work denial before accepting its receipt.
fn evaluate<T>(operation: &str, body: impl FnOnce() -> MetricResult<T>) -> MetricResult<T> {
    check_budget(operation)?;
    let result = hypercurve::evaluate_under(PREDICATE_POLICY, body);
    check_budget(operation)?;
    result
        .certified()
        .ok_or_else(|| failure(operation, "native metric lacks a STRICT receipt"))?
}

/// Convert an existing solver work denial into an uncertainty attributed to this query.
fn check_budget(operation: &str) -> MetricResult<()> {
    match hypersolve::work_budget::exhaustion() {
        Some(exhaustion) => Err(failure(
            operation,
            format!("work budget exhausted: {exhaustion:?}"),
        )),
        None => Ok(()),
    }
}

/// Order native measurements under the PCB predicate policy and retain unresolved or exhausted outcomes.
fn compare(left: &Scalar, right: &Scalar, operation: &str) -> MetricResult<Ordering> {
    check_budget(operation)?;
    let value = crate::scalar::compare(left, right);
    check_budget(operation)?;
    value.ok_or_else(|| failure(operation, "native metric comparison is unresolved"))
}

/// Reuse the PCB scalar enclosure for native boundary scheduling.
pub(in crate::checks) use crate::projection::finite_enclosure;

/// Enclose both corners outward when all four exact bounds have finite projections.
fn finite_bounds(bounds: &Aabb2) -> Option<[f64; 4]> {
    Some([
        finite_enclosure(bounds.min_x())?[0],
        finite_enclosure(bounds.min_y())?[0],
        finite_enclosure(bounds.max_x())?[1],
        finite_enclosure(bounds.max_y())?[1],
    ])
}

/// Sum squared separations on provably disjoint axes. An unresolved axis contributes zero.
fn lower_bound_squared(left: Option<&Aabb2>, right: Option<&Aabb2>) -> Option<Scalar> {
    let (left, right) = (left?, right?);
    let gap = |left_min: &Scalar, left_max: &Scalar, right_min: &Scalar, right_max: &Scalar| {
        if crate::scalar::compare(left_max, right_min) == Some(Ordering::Less) {
            right_min - left_max
        } else if crate::scalar::compare(right_max, left_min) == Some(Ordering::Less) {
            left_min - right_max
        } else {
            Scalar::zero()
        }
    };
    let dx = gap(left.min_x(), left.max_x(), right.min_x(), right.max_x());
    let dy = gap(left.min_y(), left.max_y(), right.min_y(), right.max_y());
    Some(&dx * &dx + &dy * &dy)
}

/// Round the computed coordinate gap downward before rejecting a pair against the outward radius.
fn axis_gap_exceeds(
    left_min: f64,
    left_max: f64,
    right_min: f64,
    right_max: f64,
    radius: f64,
) -> bool {
    let gap = if left_max < right_min {
        right_min - left_max
    } else if right_max < left_min {
        left_min - right_max
    } else {
        0.0
    };
    gap.next_down() > radius
}
