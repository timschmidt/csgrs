//! Segment/plane event construction over exact Real expressions.
//!
//! A segment/plane crossing is the construction counterpart to plane-side
//! predicates. Opposite endpoint-side labels select construction of
//! `p0 + t (p1 - p0)` with `t = d0 / (d0 - d1)`. Source entry points derive
//! the plane evaluations. With supplied evaluations, their association with
//! the endpoints remains a caller obligation.
//!
//! Both side outcomes survive refusal. A decided relation includes the weakest
//! certainty and highest stage of both sides and any required division. Local
//! validation can check the fields, while source replay recomputes them.
//! Neither adds a total work, memory or cancellation budget.

use super::decision::{DecisionTrace, ReplayFailure, decided, finish_replay};
use super::triangle::triangle_support_plane;
use crate::classify::PlaneSide;
use crate::geometry::{Plane3, Point3};
use crate::predicate::{PredicateOutcome, PredicatePolicy};
use crate::predicates::order::{compare_reals_with_policy, divide_real_with_policy};
use crate::predicates::orient::orient3d_with_policy;
use crate::resolve::map_outcome;
use core::cmp::Ordering;
use hyperreal::{Problem, Real};

/// Relation label selected from endpoint sides and construction success.
/// Geometric interpretation depends on valid source associations and admissible
/// side decisions; this enum carries no certainty receipt or plane-validity proof.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SegmentPlaneRelation {
    /// Both retained endpoint labels are the same strict side.
    Disjoint,
    /// Both retained endpoint labels are On; no unique point is constructed.
    Coplanar,
    /// Exactly one retained endpoint label is On; that endpoint is copied.
    EndpointOnPlane,
    /// Opposite strict labels selected interpolation, and the quotient was constructed.
    ProperCrossing,
}

/// Inconsistent event metadata, a scalar construction error or unequal source replay.
/// Unresolved predicate checks propagate separately through the outer outcome.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SegmentPlaneValidationError {
    /// A relation contradicts the first unresolved side or overstates its evidence.
    InconsistentReceipt,
    /// Division of the plane values failed under the producing policy.
    ConstructionFailed(
        /// The original scalar error, qualified by the relation receipt.
        Problem,
    ),
    /// A disjoint event lacks two equal strict-side labels.
    DisjointSideFactsMismatch,
    /// A coplanar event does not retain two On labels.
    CoplanarSideFactsMismatch,
    /// An endpoint event was missing an endpoint index or used an invalid one.
    InvalidEndpointIndex,
    /// An endpoint event lacks point/parameter data, or parameter equality with
    /// its endpoint index is false. Point coordinates are not compared.
    MissingEndpointConstruction,
    /// An endpoint event's side facts do not put the chosen endpoint on the
    /// plane and the other endpoint on a decided strict side.
    EndpointSideFactsMismatch,
    /// A proper crossing event lacks opposite strict endpoint labels.
    ProperCrossingSideFactsMismatch,
    /// A proper crossing event lacks point/parameter data or retains an endpoint index.
    MissingProperCrossingConstruction,
    /// The parameter compared outside the open interval (0,1).
    ProperCrossingParameterOutOfRange,
    /// A proper crossing did not retain the determinant numerator and
    /// denominator that produced its segment parameter.
    MissingProperCrossingRatio,
    /// The quotient differs from the parameter or the numerator contradicts the first side.
    ProperCrossingRatioMismatch,
    /// Recomputing the stored ratio failed at the scalar layer.
    RatioDivisionFailed(
        /// Division error under the validation policy.
        Problem,
    ),
    /// A division error or refusal requires opposite strict endpoint sides.
    ConstructionFailedSideFactsMismatch,
    /// A relation that should not carry constructed geometry retained one.
    UnexpectedConstruction,
    /// Recomputing from the supplied segment and point-defined plane produced
    /// a different event or different construction expressions.
    SourceReplayMismatch,
}

/// Retained side decisions and the construction they selected.
///
/// Inspect the relation receipt before consuming geometry. A terminal side
/// can select an endpoint even when its true plane value is nonzero. The
/// public fields are claims and carry no source identity or plane-validity proof.
#[derive(Clone, Debug, PartialEq)]
pub struct SegmentPlaneIntersection {
    /// Combined decision, including any scalar division error. Unknown reports
    /// the first unresolved side in endpoint order, then unresolved division.
    pub relation: PredicateOutcome<Result<SegmentPlaneRelation, Problem>>,
    /// Copied endpoint or exact interpolated expression for a successful event.
    /// Its incidence is not independently checked by validate.
    pub point: Option<Point3>,
    /// Exact segment parameter `t` where `p(t) = p0 + t * (p1 - p0)`.
    /// The relation qualifies use of this expression, including denominator status.
    pub parameter: Option<Real>,
    /// Determinant ratio that produced [`Self::parameter`] for proper
    /// crossings.
    pub parameter_ratio: Option<SegmentPlaneParameterRatio>,
    /// Endpoint index, `0` or `1`, when [`SegmentPlaneRelation::EndpointOnPlane`].
    pub endpoint_on_plane: Option<usize>,
    /// Both decisions in segment order, even when one or both are unresolved.
    pub endpoint_sides: [PredicateOutcome<PlaneSide>; 2],
}

/// Determinant numerator and denominator for a segment/plane crossing.
/// These public expressions have no checked source binding or nonzero receipt.
/// The constructor stores d0 and d0-d1; manually supplied fields are not verified
/// as plane evaluations by event validation.
#[derive(Clone, Debug, PartialEq)]
pub struct SegmentPlaneParameterRatio {
    /// Oriented plane value at the first segment endpoint.
    pub numerator: Real,
    /// Difference between first and second endpoint plane values.
    pub denominator: Real,
}

impl SegmentPlaneIntersection {
    /// Check local consistency, joining stored receipts with fresh scalar checks.
    ///
    /// Endpoint parameters must match the index. A crossing needs opposite
    /// sides, a parameter in (0,1), a matching quotient and a numerator whose
    /// sign agrees with the first side. A stored refusal remains unresolved.
    /// STRICT governs fresh checks and cannot upgrade inherited approximation.
    /// Point coordinates and the source of the ratio require replay.
    pub fn validate(
        &self,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<(), SegmentPlaneValidationError>> {
        let mut trace = DecisionTrace::default();
        let result = self.check_fields(policy, &mut trace);
        finish_replay(trace, result)
    }

    /// Check receipt consistency before consuming a parameter or its retained ratio.
    fn check_fields(
        &self,
        policy: PredicatePolicy,
        trace: &mut DecisionTrace,
    ) -> Result<(), ReplayFailure<SegmentPlaneValidationError>> {
        use ReplayFailure::Invalid;
        use SegmentPlaneValidationError as Error;
        let empty = || {
            if self.point.is_some()
                || self.parameter.is_some()
                || self.parameter_ratio.is_some()
                || self.endpoint_on_plane.is_some()
            {
                Err(Invalid(Error::UnexpectedConstruction))
            } else {
                Ok(())
            }
        };
        let [a, b] = self.endpoint_sides;
        let sides =
            match decided(a, trace).and_then(|first| decided(b, trace).map(|last| [first, last])) {
                Ok(sides) => sides,
                Err(unknown) => {
                    empty()?;
                    if self.relation != unknown.into_outcome() {
                        return Err(Invalid(Error::InconsistentReceipt));
                    }
                    return Err(unknown.into());
                }
            };
        let opposite = matches!(
            sides,
            [PlaneSide::Above, PlaneSide::Below] | [PlaneSide::Below, PlaneSide::Above]
        );
        let relation = decided(self.relation, trace);
        if let PredicateOutcome::Decided {
            certainty, stage, ..
        } = self.relation
            && (certainty != trace.certainty || stage != trace.stage)
        {
            return Err(Invalid(Error::InconsistentReceipt));
        }
        if !matches!(relation, Ok(Ok(_))) {
            empty()?;
            if !opposite {
                return Err(Invalid(Error::ConstructionFailedSideFactsMismatch));
            }
        }
        let relation = relation?.map_err(|e| Invalid(Error::ConstructionFailed(e)))?;
        match relation {
            SegmentPlaneRelation::Disjoint => {
                if sides[0] != sides[1] || sides[0] == PlaneSide::On {
                    return Err(Invalid(Error::DisjointSideFactsMismatch));
                }
                empty()
            }
            SegmentPlaneRelation::Coplanar => {
                if sides != [PlaneSide::On; 2] {
                    return Err(Invalid(Error::CoplanarSideFactsMismatch));
                }
                empty()
            }
            SegmentPlaneRelation::EndpointOnPlane => {
                let endpoint = self
                    .endpoint_on_plane
                    .filter(|&i| i < 2)
                    .ok_or(Invalid(Error::InvalidEndpointIndex))?;
                let parameter = self
                    .parameter
                    .as_ref()
                    .filter(|_| self.point.is_some())
                    .ok_or(Invalid(Error::MissingEndpointConstruction))?;
                if self.parameter_ratio.is_some() {
                    return Err(Invalid(Error::UnexpectedConstruction));
                }
                if sides[endpoint] != PlaneSide::On || sides[1 - endpoint] == PlaneSide::On {
                    return Err(Invalid(Error::EndpointSideFactsMismatch));
                }
                if decided(
                    compare_reals_with_policy(parameter, &Real::from(endpoint as i64), policy),
                    trace,
                )? != Ordering::Equal
                {
                    return Err(Invalid(Error::MissingEndpointConstruction));
                }
                Ok(())
            }
            SegmentPlaneRelation::ProperCrossing => {
                if !opposite {
                    return Err(Invalid(Error::ProperCrossingSideFactsMismatch));
                }
                let parameter = self
                    .parameter
                    .as_ref()
                    .filter(|_| self.endpoint_on_plane.is_none() && self.point.is_some())
                    .ok_or(Invalid(Error::MissingProperCrossingConstruction))?;
                if decided(
                    compare_reals_with_policy(parameter, &Real::zero(), policy),
                    trace,
                )? != Ordering::Greater
                    || decided(
                        compare_reals_with_policy(parameter, &Real::one(), policy),
                        trace,
                    )? != Ordering::Less
                {
                    return Err(Invalid(Error::ProperCrossingParameterOutOfRange));
                }
                let ratio = self
                    .parameter_ratio
                    .as_ref()
                    .ok_or(Invalid(Error::MissingProperCrossingRatio))?;
                let quotient = decided(
                    divide_real_with_policy(&ratio.numerator, &ratio.denominator, policy),
                    trace,
                )?
                .map_err(|e| Invalid(Error::RatioDivisionFailed(e)))?;
                if decided(
                    compare_reals_with_policy(&quotient, parameter, policy),
                    trace,
                )? != Ordering::Equal
                    || decided(plane_side_from_value(&ratio.numerator, policy), trace)? != sides[0]
                {
                    return Err(Invalid(Error::ProperCrossingRatioMismatch));
                }
                Ok(())
            }
        }
    }

    /// Compare successful events after both receipts have entered the replay trace.
    ///
    /// A cached proof can take a different path on replay. Compare the
    /// resulting decisions and structural expressions independently of that path.
    pub(super) fn matches_construction(&self, replay: &Self) -> bool {
        self.relation.value() == replay.relation.value()
            && self.endpoint_sides.map(PredicateOutcome::value)
                == replay.endpoint_sides.map(PredicateOutcome::value)
            && self.endpoint_on_plane == replay.endpoint_on_plane
            && self.parameter == replay.parameter
            && self.parameter_ratio == replay.parameter_ratio
            && self.point == replay.point
    }

    /// Check locally, then reconstruct from an oriented point triple and the segment.
    ///
    /// Both receipts qualify the comparison. Different dispatch stages can
    /// establish the same event. Different structural Real expressions can
    /// fail this check even for equal geometry. Matching refusals never
    /// certify a construction.
    pub fn validate_against_sources(
        &self,
        a: &Point3,
        b: &Point3,
        c: &Point3,
        p0: &Point3,
        p1: &Point3,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<(), SegmentPlaneValidationError>> {
        let mut trace = DecisionTrace::default();
        let result = self.check_fields(policy, &mut trace).and_then(|()| {
            let replay = intersect_segment_with_oriented_plane_with_policy(a, b, c, p0, p1, policy);
            decided(replay.relation, &mut trace)?.map_err(|error| {
                ReplayFailure::Invalid(SegmentPlaneValidationError::ConstructionFailed(error))
            })?;
            if self.matches_construction(&replay) {
                Ok(())
            } else {
                Err(ReplayFailure::Invalid(
                    SegmentPlaneValidationError::SourceReplayMismatch,
                ))
            }
        });
        finish_replay(trace, result)
    }
}

/// Intersect a closed segment with an oriented point-defined plane.
///
/// Evaluates both endpoint orientations, in p0/p1 order, even if the first is
/// Unknown. Retains their receipts, derives the oriented plane and both
/// endpoint values, then composes the event. Plane evaluations are constructed
/// even for relations that need no interpolation. The a,b,c orientation is the
/// same as orient3; no noncollinearity or segment-length validation is performed.
pub fn intersect_segment_with_oriented_plane_with_policy(
    a: &Point3,
    b: &Point3,
    c: &Point3,
    p0: &Point3,
    p1: &Point3,
    policy: PredicatePolicy,
) -> SegmentPlaneIntersection {
    let outcomes = [
        orient3d_with_policy(a, b, c, p0, policy),
        orient3d_with_policy(a, b, c, p1, policy),
    ];
    let sides = outcomes.map(|side| map_outcome(side, PlaneSide::from));
    let plane = triangle_support_plane(a, b, c);
    intersect_segment_with_winding_plane(&plane, p0, p1, sides, policy)
}

/// Use one expression for a triangle report and its point-defined plane replay.
///
/// The supplied plane has normal `(b-a) × (c-a)`. The sides use
/// `orient3(a,b,c,x)`, the negative of the winding plane expression at x.
/// Negate both values before forming the ratio so its numerator has the
/// first side's convention. Reversing only the signs of an independently
/// expanded ratio can still produce structurally different symbolic terms.
pub(super) fn intersect_segment_with_winding_plane(
    plane: &Plane3,
    p0: &Point3,
    p1: &Point3,
    sides: [PredicateOutcome<PlaneSide>; 2],
    policy: PredicatePolicy,
) -> SegmentPlaneIntersection {
    let d0 = -point_plane_value(plane, p0);
    let d1 = -point_plane_value(plane, p1);
    event_from_sides(&d0, &d1, p0, p1, sides, policy)
}

/// Intersect a closed segment with an explicit oriented plane.
///
/// Builds both exact plane values before comparing each with zero under the
/// policy. A zero normal
/// is not rejected: a constant plane expression is classified by its value.
pub fn intersect_segment_with_plane_with_policy(
    plane: &Plane3,
    p0: &Point3,
    p1: &Point3,
    policy: PredicatePolicy,
) -> SegmentPlaneIntersection {
    let d0 = point_plane_value(plane, p0);
    let d1 = point_plane_value(plane, p1);
    intersect_segment_with_plane_values_with_policy(&d0, &d1, p0, p1, policy)
}

/// Intersect using supplied endpoint values of one affine plane expression.
///
/// Both signs are decided here, in endpoint order. The caller must associate
/// d0 and d1 with p0 and p1 respectively. No plane is supplied for replay.
pub fn intersect_segment_with_plane_values_with_policy(
    d0: &Real,
    d1: &Real,
    p0: &Point3,
    p1: &Point3,
    policy: PredicatePolicy,
) -> SegmentPlaneIntersection {
    let sides = [d0, d1].map(|d| plane_side_from_value(d, policy));
    event_from_sides(d0, d1, p0, p1, sides, policy)
}

/// Combine two internally derived sides, reusing determinant decisions for
/// point-defined planes. Only opposite sides require division.
fn event_from_sides(
    d0: &Real,
    d1: &Real,
    p0: &Point3,
    p1: &Point3,
    endpoint_sides: [PredicateOutcome<PlaneSide>; 2],
    policy: PredicatePolicy,
) -> SegmentPlaneIntersection {
    let mut trace = DecisionTrace::default();
    let mut point = None;
    let mut parameter = None;
    let mut parameter_ratio = None;
    let mut endpoint_on_plane = None;
    let result = (|| {
        let first = decided(endpoint_sides[0], &mut trace)?;
        let last = decided(endpoint_sides[1], &mut trace)?;
        let relation = match (first, last) {
            (PlaneSide::On, PlaneSide::On) => SegmentPlaneRelation::Coplanar,
            (PlaneSide::On, _) | (_, PlaneSide::On) => {
                let index = usize::from(first != PlaneSide::On);
                endpoint_on_plane = Some(index);
                point = Some([p0, p1][index].clone());
                parameter = Some(Real::from(index as i64));
                SegmentPlaneRelation::EndpointOnPlane
            }
            _ if first == last => SegmentPlaneRelation::Disjoint,
            _ => {
                let (t, ratio, hit) = decided(
                    interpolate_plane_root_with_policy(d0, d1, p0, p1, policy),
                    &mut trace,
                )?
                .map_err(ReplayFailure::Invalid)?;
                parameter = Some(t);
                parameter_ratio = Some(ratio);
                point = Some(hit);
                SegmentPlaneRelation::ProperCrossing
            }
        };
        Ok(relation)
    })();
    SegmentPlaneIntersection {
        relation: finish_replay(trace, result),
        point,
        parameter,
        parameter_ratio,
        endpoint_on_plane,
        endpoint_sides,
    }
}

/// Interpolate the affine root at `t = d0 / (d0 - d1)`, retaining its ratio.
///
/// The receipt qualifies division only. Equal values can yield DivideByZero.
/// No side or incidence checks are made. A root outside the segment gives
/// an extrapolated point. Use [crate::intersect_segment_with_plane_values]
/// to classify the closed segment before constructing a crossing.
pub fn interpolate_plane_root_with_policy(
    d0: &Real,
    d1: &Real,
    p0: &Point3,
    p1: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<Result<(Real, SegmentPlaneParameterRatio, Point3), Problem>> {
    let denominator = d0.clone() - d1;
    map_outcome(
        divide_real_with_policy(d0, &denominator, policy),
        |result| {
            result.map(|t| {
                let point = interpolate_point3(p0, p1, &t);
                let ratio = SegmentPlaneParameterRatio {
                    numerator: d0.clone(),
                    denominator,
                };
                (t, ratio, point)
            })
        },
    )
}

/// Return the exact affine point `start + t * (end - start)`.
/// Accepts any Real t, including extrapolation outside `[0,1]`. This arithmetic
/// construction supplies no segment-membership, plane-incidence or policy proof.
pub fn interpolate_point3(start: &Point3, end: &Point3, t: &Real) -> Point3 {
    Point3::new(
        start.x.clone() + t.clone() * (end.x.clone() - &start.x),
        start.y.clone() + t.clone() * (end.y.clone() - &start.y),
        start.z.clone() + t.clone() * (end.z.clone() - &start.z),
    )
}

/// Evaluate an explicit plane expression at a point.
/// Returns `normal.x*x + normal.y*y + normal.z*z + offset` in that order.
/// The normal is not normalized, so this is not generally signed Euclidean
/// distance; zero normals are evaluated as constant expressions.
pub fn point_plane_value(plane: &Plane3, point: &Point3) -> Real {
    plane.normal.x.clone() * point.x.clone()
        + plane.normal.y.clone() * point.y.clone()
        + plane.normal.z.clone() * point.z.clone()
        + &plane.offset
}

/// Return a segment parameter from one nonconstant coordinate axis.
///
/// Forms `(point-start)/(end-start)`. The denominator decision qualifies the
/// quotient or scalar error as in [`crate::reciprocal_real`]. An unresolved
/// sign retains its refinement need and stage without attempting division.
/// A terminal zero can refuse a nonconstant axis under approximation.
/// No `[0,1]` bound or consistency with other coordinates is tested, so this
/// scalar parameter alone does not prove incidence with a 3D segment.
pub fn segment_parameter_from_axis_with_policy(
    point: &Real,
    start: &Real,
    end: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Result<Real, Problem>> {
    let denominator = end.clone() - start;
    divide_real_with_policy(&(point.clone() - start), &denominator, policy)
}

/// Interpret a comparison with zero in the explicit plane convention.
fn plane_side_from_value(value: &Real, policy: PredicatePolicy) -> PredicateOutcome<PlaneSide> {
    map_outcome(
        compare_reals_with_policy(value, &Real::zero(), policy),
        |order| match order {
            Ordering::Less => PlaneSide::Below,
            Ordering::Equal => PlaneSide::On,
            Ordering::Greater => PlaneSide::Above,
        },
    )
}

/// Rational event relations, local/replay validation boundaries and division controls.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::Real;

    /// Supply a decided structural field for a deliberately inconsistent record.
    fn fact<T>(value: T) -> PredicateOutcome<T> {
        PredicateOutcome::decided(
            value,
            crate::Certainty::Exact,
            crate::Escalation::Structural,
        )
    }

    /// A distinct missing-side receipt for checking first-refusal propagation.
    fn unresolved<T>() -> PredicateOutcome<T> {
        PredicateOutcome::unknown(
            crate::RefinementNeed::ExactArithmetic,
            crate::Escalation::Undecided,
        )
    }

    /// Terminal-permitting policy used by rational event and metadata fixtures.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    /// Constructs an exact integer spatial fixture.
    fn p3(x: i64, y: i64, z: i64) -> Point3 {
        Point3::new(Real::from(x), Real::from(y), Real::from(z))
    }

    #[test]
    /// Checks a midpoint crossing, retained ratio presence and point-defined source replay.
    fn segment_plane_constructs_proper_crossing_as_ratio() {
        let event = crate::intersect_segment_with_oriented_plane(
            &p3(0, 0, 0),
            &p3(1, 0, 0),
            &p3(0, 1, 0),
            &p3(0, 0, -1),
            &p3(0, 0, 1),
            APPROX,
        );
        assert_eq!(
            event.relation.value().unwrap().unwrap(),
            SegmentPlaneRelation::ProperCrossing
        );
        let half = (Real::from(1) / &Real::from(2)).unwrap();
        assert_eq!(event.parameter, Some(half));
        assert!(event.parameter_ratio.is_some());
        event
            .validate_against_sources(
                &p3(0, 0, 0),
                &p3(1, 0, 0),
                &p3(0, 1, 0),
                &p3(0, 0, -1),
                &p3(0, 0, 1),
                APPROX,
            )
            .value()
            .unwrap()
            .unwrap();
    }

    #[test]
    /// Checks endpoint, coplanar and same-side relation labels for a point-defined plane.
    fn segment_plane_classifies_endpoint_coplanar_and_disjoint_cases() {
        let a = p3(0, 0, 0);
        let b = p3(1, 0, 0);
        let c = p3(0, 1, 0);
        assert_eq!(
            crate::intersect_segment_with_oriented_plane(
                &a,
                &b,
                &c,
                &p3(0, 0, 0),
                &p3(0, 0, 2),
                APPROX
            )
            .relation
            .value()
            .unwrap()
            .unwrap(),
            SegmentPlaneRelation::EndpointOnPlane
        );
        assert_eq!(
            crate::intersect_segment_with_oriented_plane(
                &a,
                &b,
                &c,
                &p3(0, 0, 1),
                &p3(1, 0, 1),
                APPROX
            )
            .relation
            .value()
            .unwrap()
            .unwrap(),
            SegmentPlaneRelation::Disjoint
        );
        assert_eq!(
            crate::intersect_segment_with_oriented_plane(
                &a,
                &b,
                &c,
                &p3(0, 0, 0),
                &p3(1, 0, 0),
                APPROX
            )
            .relation
            .value()
            .unwrap()
            .unwrap(),
            SegmentPlaneRelation::Coplanar
        );
    }

    #[test]
    /// Checks six successful explicit-plane cases with endpoint labels and local validation.
    /// Division refusals and scalar errors are exercised separately.
    fn explicit_plane_intersection_covers_every_decided_relation() {
        let plane = Plane3::new(p3(0, 0, 1), Real::from(0));
        let cases = [
            (
                p3(0, 0, -1),
                p3(0, 0, 1),
                SegmentPlaneRelation::ProperCrossing,
                [Some(PlaneSide::Below), Some(PlaneSide::Above)],
            ),
            (
                p3(0, 0, 0),
                p3(0, 0, 1),
                SegmentPlaneRelation::EndpointOnPlane,
                [Some(PlaneSide::On), Some(PlaneSide::Above)],
            ),
            (
                p3(0, 0, -1),
                p3(0, 0, 0),
                SegmentPlaneRelation::EndpointOnPlane,
                [Some(PlaneSide::Below), Some(PlaneSide::On)],
            ),
            (
                p3(0, 0, 0),
                p3(1, 1, 0),
                SegmentPlaneRelation::Coplanar,
                [Some(PlaneSide::On), Some(PlaneSide::On)],
            ),
            (
                p3(0, 0, 1),
                p3(1, 1, 2),
                SegmentPlaneRelation::Disjoint,
                [Some(PlaneSide::Above), Some(PlaneSide::Above)],
            ),
            (
                p3(0, 0, -1),
                p3(1, 1, -2),
                SegmentPlaneRelation::Disjoint,
                [Some(PlaneSide::Below), Some(PlaneSide::Below)],
            ),
        ];

        for (p0, p1, relation, sides) in cases {
            let intersection = crate::intersect_segment_with_plane(&plane, &p0, &p1, APPROX);
            assert_eq!(intersection.relation.value().unwrap().unwrap(), relation);
            assert_eq!(
                intersection.endpoint_sides.map(PredicateOutcome::value),
                sides
            );
            intersection.validate(APPROX).value().unwrap().unwrap();
        }
    }

    #[test]
    /// Checks selected metadata/parameter/ratio failures and a tiny proved nonzero denominator.
    /// Also shows a forged point passing local validation but failing source replay;
    /// the test name does not imply every possible inconsistency is detected.
    fn retained_segment_plane_validation_rejects_every_inconsistent_field_family() {
        let p0 = p3(0, 0, -1);
        let p1 = p3(0, 0, 1);
        let plane_a = p3(0, 0, 0);
        let plane_b = p3(1, 0, 0);
        let plane_c = p3(0, 1, 0);

        let unknown = event_from_sides(
            &Real::from(-1),
            &Real::one(),
            &p0,
            &p1,
            [unresolved(), fact(PlaneSide::Above)],
            APPROX,
        );
        assert_eq!(unknown.validate(APPROX), unresolved());

        let mut forged = unknown.clone();
        forged.endpoint_sides = [fact(PlaneSide::Below), fact(PlaneSide::Above)];
        // Opposite sides can still leave the division unresolved.
        assert_eq!(forged.validate(APPROX), unresolved());
        forged.endpoint_sides = [fact(PlaneSide::Above); 2];
        assert_eq!(
            forged.validate(APPROX),
            fact(Err(
                SegmentPlaneValidationError::ConstructionFailedSideFactsMismatch
            ))
        );
        forged.endpoint_sides = [fact(PlaneSide::Below), fact(PlaneSide::Above)];
        forged.relation = fact(Ok(SegmentPlaneRelation::ProperCrossing));
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::MissingProperCrossingConstruction)
        );

        let mut forged = unknown.clone();
        forged.point = Some(p0.clone());
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::UnexpectedConstruction)
        );

        let mut forged = unknown.clone();
        forged.relation = PredicateOutcome::decided(
            Err(Problem::DivideByZero),
            crate::Certainty::Exact,
            crate::Escalation::Exact,
        );
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::InconsistentReceipt)
        );

        let disjoint = crate::intersect_segment_with_plane(
            &Plane3::new(p3(0, 0, 1), Real::zero()),
            &p1,
            &p1,
            APPROX,
        );
        disjoint.validate(APPROX).value().unwrap().unwrap();
        let mut forged = disjoint.clone();
        forged.endpoint_sides[0] = PredicateOutcome::decided(
            PlaneSide::Above,
            crate::Certainty::Approximate,
            crate::Escalation::Refined,
        );
        assert_eq!(
            forged.validate(APPROX),
            PredicateOutcome::decided(
                Err(SegmentPlaneValidationError::InconsistentReceipt),
                crate::Certainty::Approximate,
                crate::Escalation::Refined
            )
        );
        let mut forged = disjoint;
        forged.endpoint_sides[1] = fact(PlaneSide::Below);
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::DisjointSideFactsMismatch)
        );

        let coplanar = crate::intersect_segment_with_plane(
            &Plane3::new(p3(0, 0, 1), Real::zero()),
            &plane_a,
            &plane_b,
            APPROX,
        );
        coplanar.validate(APPROX).value().unwrap().unwrap();
        let mut forged = coplanar;
        forged.endpoint_sides[1] = fact(PlaneSide::Above);
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::CoplanarSideFactsMismatch)
        );

        let endpoint = crate::intersect_segment_with_plane(
            &Plane3::new(p3(0, 0, 1), Real::zero()),
            &plane_a,
            &p1,
            APPROX,
        );
        endpoint.validate(APPROX).value().unwrap().unwrap();

        let mut forged = endpoint.clone();
        forged.endpoint_on_plane = None;
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::InvalidEndpointIndex)
        );
        let mut forged = endpoint.clone();
        forged.endpoint_on_plane = Some(2);
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::InvalidEndpointIndex)
        );
        let mut forged = endpoint.clone();
        forged.point = None;
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::MissingEndpointConstruction)
        );
        let mut forged = endpoint.clone();
        forged.parameter_ratio = Some(SegmentPlaneParameterRatio {
            numerator: Real::from(0),
            denominator: Real::from(1),
        });
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::UnexpectedConstruction)
        );
        let mut forged = endpoint.clone();
        forged.relation = PredicateOutcome::decided(
            Err(Problem::DivideByZero),
            crate::Certainty::Exact,
            crate::Escalation::Exact,
        );
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::UnexpectedConstruction)
        );
        let mut forged = endpoint.clone();
        forged.endpoint_sides = [fact(PlaneSide::Above), fact(PlaneSide::On)];
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::EndpointSideFactsMismatch)
        );
        let mut forged = endpoint;
        forged.parameter = Some(Real::from(1));
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::MissingEndpointConstruction)
        );

        let crossing = crate::intersect_segment_with_oriented_plane(
            &plane_a, &plane_b, &plane_c, &p0, &p1, APPROX,
        );
        crossing.validate(APPROX).value().unwrap().unwrap();

        let mut forged = crossing.clone();
        forged.endpoint_sides = [fact(PlaneSide::Above), fact(PlaneSide::Above)];
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::ProperCrossingSideFactsMismatch)
        );
        let mut forged = crossing.clone();
        forged.point = None;
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::MissingProperCrossingConstruction)
        );
        let mut forged = crossing.clone();
        forged.relation = PredicateOutcome::decided(
            Err(Problem::DivideByZero),
            crate::Certainty::Exact,
            crate::Escalation::Exact,
        );
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::UnexpectedConstruction)
        );
        let mut forged = crossing.clone();
        forged.parameter = Some(Real::from(0));
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::ProperCrossingParameterOutOfRange)
        );
        let mut forged = crossing.clone();
        forged.parameter = Some(Real::from(2));
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::ProperCrossingParameterOutOfRange)
        );
        let mut forged = crossing.clone();
        forged.parameter_ratio = None;
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::MissingProperCrossingRatio)
        );
        let mut forged = crossing.clone();
        forged.parameter_ratio.as_mut().unwrap().denominator = Real::from(0);
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::RatioDivisionFailed(
                Problem::DivideByZero
            ))
        );
        let root_two = Real::from(2).sqrt().unwrap();
        let root_two_over_pi = (root_two.clone() / Real::pi()).unwrap();
        let half = (Real::from(1) / Real::from(2)).unwrap();
        let shared_offset = root_two.clone() * Real::from(3) + half;
        let contact = (((root_two.clone() * Real::from(4) - shared_offset.clone()) * Real::pi())
            * root_two_over_pi.clone()
            / Real::from(4))
        .unwrap();
        let domain = (((root_two * Real::from(2) - shared_offset) * Real::pi()) * root_two_over_pi
            / Real::from(4))
        .unwrap()
            + Real::from(1);
        let exact_normal_form_positive = contact - domain + Real::from(2).powi_i64(-5000).unwrap();
        assert_eq!(
            compare_reals_with_policy(
                &exact_normal_form_positive,
                &Real::from(0),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(core::cmp::Ordering::Greater)
        );
        let mut forged = crossing.clone();
        forged.parameter_ratio.as_mut().unwrap().denominator = exact_normal_form_positive;
        assert_eq!(
            forged.validate(PredicatePolicy::STRICT).value().unwrap(),
            Err(SegmentPlaneValidationError::ProperCrossingRatioMismatch)
        );
        let mut forged = crossing.clone();
        forged.parameter_ratio.as_mut().unwrap().numerator = Real::from(3);
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::ProperCrossingRatioMismatch)
        );

        let mut forged = crossing;
        forged.point = Some(p3(9, 9, 0));
        forged.validate(APPROX).value().unwrap().unwrap();
        assert_eq!(
            forged
                .validate_against_sources(&plane_a, &plane_b, &plane_c, &p0, &p1, APPROX,)
                .value()
                .unwrap(),
            Err(SegmentPlaneValidationError::SourceReplayMismatch)
        );
    }

    #[test]
    /// Checks missing-side events, trusted inconsistent side/value inputs, zero-division
    /// failures and an unresolved tiny symbolic denominator with a distinct failure label.
    fn construction_failure_records_are_validated_and_preserved() {
        let p0 = p3(0, 0, -1);
        let p1 = p3(0, 0, 1);
        let unknown = event_from_sides(
            &Real::from(-1),
            &Real::from(1),
            &p0,
            &p1,
            [unresolved(), fact(PlaneSide::Above)],
            APPROX,
        );
        assert_eq!(unknown.relation, unresolved());
        assert_eq!(
            unknown.endpoint_sides,
            [unresolved(), fact(PlaneSide::Above)]
        );
        assert_eq!(unknown.validate(APPROX), unresolved());

        let failed = event_from_sides(
            &Real::from(0),
            &Real::from(0),
            &p0,
            &p1,
            [fact(PlaneSide::Below), fact(PlaneSide::Above)],
            PredicatePolicy::STRICT,
        );
        assert_eq!(failed.relation, fact(Err(Problem::DivideByZero)));
        assert_eq!(
            failed.validate(APPROX),
            fact(Err(SegmentPlaneValidationError::ConstructionFailed(
                Problem::DivideByZero
            )))
        );

        let mut forged = failed.clone();
        forged.endpoint_sides = [fact(PlaneSide::Above), fact(PlaneSide::Above)];
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::ConstructionFailedSideFactsMismatch)
        );
        let mut forged = failed.clone();
        forged.relation = fact(Ok(SegmentPlaneRelation::ProperCrossing));
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::MissingProperCrossingConstruction)
        );
        let mut forged = failed;
        forged.point = Some(p3(0, 0, 0));
        assert_eq!(
            forged.validate(APPROX).value().unwrap(),
            Err(SegmentPlaneValidationError::UnexpectedConstruction)
        );

        let tiny = "1e-2000".parse::<Real>().unwrap();
        let left = (Real::pi() + tiny.clone() + tiny.clone()).exp().unwrap();
        let right = (Real::pi() + tiny).exp().unwrap();
        let opaque_positive = left - right;
        assert_eq!(
            opaque_positive.zero_status(),
            hyperreal::ZeroKnowledge::Unknown
        );
        assert!(matches!(
            opaque_positive.certified_sign_until(-4096),
            hyperreal::CertifiedRealSign::Unknown { .. }
        ));
        let failed = event_from_sides(
            &opaque_positive,
            &Real::from(0),
            &p0,
            &p1,
            [fact(PlaneSide::Below), fact(PlaneSide::Above)],
            PredicatePolicy::STRICT,
        );
        let PredicateOutcome::Unknown { needed, stage } = crate::interpolate_plane_root(
            &opaque_positive,
            &Real::zero(),
            &p0,
            &p1,
            PredicatePolicy::STRICT,
        ) else {
            panic!("unresolved denominator")
        };
        assert_eq!(failed.relation, PredicateOutcome::unknown(needed, stage));
        assert_eq!(
            failed.validate(APPROX),
            PredicateOutcome::unknown(needed, stage)
        );
    }

    #[test]
    /// Checks constant-axis failure, rational and symbolic midpoint parameters,
    /// and both policy outcomes for a positive denominator too small to resolve.
    fn segment_parameter_rejects_constant_axes_and_solves_nonconstant_axes() {
        assert_eq!(
            crate::segment_parameter_from_axis(
                &Real::from(2),
                &Real::from(1),
                &Real::from(1),
                APPROX,
            ),
            PredicateOutcome::decided(
                Err(Problem::DivideByZero),
                crate::Certainty::Exact,
                crate::Escalation::Structural
            )
        );
        assert_eq!(
            crate::segment_parameter_from_axis(
                &Real::from(2),
                &Real::from(1),
                &Real::from(3),
                APPROX,
            ),
            PredicateOutcome::decided(
                Ok((Real::from(1) / &Real::from(2)).unwrap()),
                crate::Certainty::Exact,
                crate::Escalation::Structural
            )
        );

        let half = (Real::from(1) / Real::from(2)).unwrap();
        let denominator = crate::test_support::exact_normal_positive();
        let midpoint = &denominator * &half;
        let parameter = crate::segment_parameter_from_axis(
            &midpoint,
            &Real::zero(),
            &denominator,
            PredicatePolicy::STRICT,
        )
        .value()
        .expect("strict decision")
        .expect("policy-certified denominator should construct a parameter");
        assert_eq!(
            parameter.exact_rational_normal_form(),
            half.exact_rational()
        );

        let tiny = "1e-2000".parse::<Real>().unwrap();
        let left = (Real::pi() + tiny.clone() + tiny.clone()).exp().unwrap();
        let right = (Real::pi() + tiny).exp().unwrap();
        let unsupported = left - right;
        assert_eq!(
            crate::segment_parameter_from_axis(
                &(&unsupported * &half),
                &Real::zero(),
                &unsupported,
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::unknown(
                crate::RefinementNeed::RealRefinement,
                crate::Escalation::Undecided
            )
        );

        // Strict monotonicity of exp makes this denominator positive.
        // The terminal enclosure still straddles zero at 512 bits.
        assert_eq!(
            crate::segment_parameter_from_axis(
                &(&unsupported * &half),
                &Real::zero(),
                &unsupported,
                APPROX,
            ),
            PredicateOutcome::decided(
                Err(Problem::DivideByZero),
                crate::Certainty::Approximate,
                crate::Escalation::Refined,
            )
        );
    }
}
