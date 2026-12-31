//! Active-set feasibility search for closed 3D inequalities `n . x + d <= 0`.
//!
//! With exact decisions, a nonempty closed polyhedron has a point closest to
//! the origin; in three dimensions a basis of at most three active planes
//! suffices to recover such a candidate. This motivates testing the origin,
//! plane projections, pair-line projections, and finite triple intersections.
//! The implementation returns the first feasible candidate in its search order,
//! not necessarily the globally closest point. Constant inequalities with zero
//! normal are included rather than rejected as invalid planes.
//!
//! After candidate rejection, the search attempts dependencies involving up to
//! four planes. Nonnegative multipliers with zero weighted normal and positive
//! weighted offset give a Farkas contradiction. Exact Real expressions retain
//! the data, but their decision qualification belongs to the public outcome.
//! The classifier uses strict-first composite replay; direct report/certificate
//! validation retains the local decisions used in replay. A certificate-free
//! infeasibility claim requires a new feasibility search on the supplied planes.
//!
//! This is finite subset enumeration, not a configured total-work or memory
//! bound. Scalar uncertainty can stop the search before later candidates, and
//! arithmetic cost depends on the represented Real data. No practical uniform
//! completion bound follows from the fixed ambient dimension.

use crate::predicate::PredicatePolicy;
use crate::predicates::decision::{DecisionTrace, UnknownDecision, decided};
use hyperreal::Real;

use crate::classify::{HalfspaceFeasibility, PlaneSide};
use crate::geometry::{HomogeneousPoint3, Plane3, Point3, intersect_three_planes};
use crate::plane::classify_point_plane_without_filter_with_policy;
use crate::predicate::{Certainty, Escalation, PredicateOutcome, RefinementNeed, Sign};
use crate::predicates::order::{compare_reals_with_policy, reciprocal_real_with_policy};
use crate::real::{add_ref as add, mul_ref as mul, sub_ref as sub};
use crate::resolve::{map_outcome, resolve_composite_policy, resolve_real_sign_direct};

/// Feasibility label with optional construction data, qualified by its outer outcome.
///
/// Public fields do not retain certainty, source identity, or the rejected active
/// sets used by search. Constructors arrange fields without proving their claims.
/// Infeasible reports may lack a Farkas certificate; validation then repeats the feasibility
/// search on the supplied system.
#[derive(Clone, Debug, PartialEq)]
pub struct HalfspaceFeasibilityReport {
    /// Feasible or infeasible label, without its enclosing outcome receipt.
    pub status: HalfspaceFeasibility,
    /// Candidate coordinates retained for Feasible; the constructor does not
    /// verify membership, and qualification belongs to the producing outcome.
    pub witness: Option<Point3>,
    /// Optional contradiction data for Infeasible; absence is permitted even
    /// though no standalone infeasibility proof is then retained.
    pub infeasibility_certificate: Option<HalfspaceInfeasibilityCertificate>,
    /// Active plane indices used to construct [`Self::witness`].
    ///
    /// Empty entries mean the witness came from a lower-dimensional active set:
    /// no active planes for the origin, one active plane for a plane
    /// projection, two for a line projection, or three for a vertex.
    pub active_planes: [Option<usize>; 3],
}

impl HalfspaceFeasibilityReport {
    /// Package a witness and active indices as Feasible without checking any planes.
    ///
    /// No bounds, distinctness, activity, or witness-incidence checks occur here.
    pub fn feasible(witness: Point3, active_planes: [Option<usize>; 3]) -> Self {
        Self {
            status: HalfspaceFeasibility::Feasible,
            witness: Some(witness),
            infeasibility_certificate: None,
            active_planes,
        }
    }

    /// Package Infeasible with an optional certificate and no witness or active set.
    ///
    /// `None` is permitted and does not independently establish infeasibility.
    pub const fn infeasible(
        infeasibility_certificate: Option<HalfspaceInfeasibilityCertificate>,
    ) -> Self {
        Self {
            status: HalfspaceFeasibility::Infeasible,
            witness: None,
            infeasibility_certificate,
            active_planes: [None, None, None],
        }
    }

    /// Inspect only the status label, without requiring a present or valid witness.
    pub const fn is_feasible(&self) -> bool {
        matches!(self.status, HalfspaceFeasibility::Feasible)
    }

    /// Validate the status and its retained geometry against these closed halfspaces.
    ///
    /// A feasible witness must satisfy every inequality and lie on every listed
    /// active plane. Active indices must be distinct and in range. This checks
    /// incidence, independently of how the witness was constructed. Infeasible
    /// reports have no witness or witness indices. Replay their Farkas certificate
    /// when present, otherwise repeat the feasibility search under the given policy.
    /// A decided boolean retains the local replay qualification. An unresolved
    /// comparison or search returns its original uncertainty.
    pub fn validate_against_planes(
        &self,
        planes: &[Plane3],
        policy: PredicatePolicy,
    ) -> PredicateOutcome<bool> {
        match (&self.status, &self.witness) {
            (HalfspaceFeasibility::Feasible, Some(witness))
                if self.infeasibility_certificate.is_none() =>
            {
                for (slot, &entry) in self.active_planes.iter().enumerate() {
                    if let Some(index) = entry
                        && (index >= planes.len() || self.active_planes[..slot].contains(&entry))
                    {
                        return PredicateOutcome::decided(
                            false,
                            Certainty::Exact,
                            Escalation::Structural,
                        );
                    }
                }
                point_satisfies_halfspaces(witness, planes, &self.active_planes, policy)
            }
            (HalfspaceFeasibility::Infeasible, None) if self.active_planes == [None; 3] => {
                match &self.infeasibility_certificate {
                    Some(certificate) => certificate.validate_against_planes(planes, policy),
                    None => map_outcome(
                        classify_halfspace_feasibility3_with_policy(planes, policy),
                        |report| !report.is_feasible(),
                    ),
                }
            }
            _ => PredicateOutcome::decided(false, Certainty::Exact, Escalation::Structural),
        }
    }
}

/// Retained Farkas data intended to witness an inconsistent halfspace system.
///
/// For `n_i . x + d_i <= 0`, nonnegative multipliers with
/// `sum(lambda_i * n_i) = 0` and `sum(lambda_i * d_i) > 0` yield a contradiction
/// when the inequalities are summed. Four slots retain such a dependency in 3D.
/// Fields are mutable Real expressions, not self-validating proof objects; neither
/// child receipts nor source identity are stored. See the validation method's
/// replay contract for the qualification attached to a decided result.
#[derive(Clone, Debug, PartialEq)]
pub struct HalfspaceInfeasibilityCertificate {
    /// Up to four source-plane indices; absent slots should have zero multipliers.
    /// Repeated indices are permitted by validation.
    pub active_planes: [Option<usize>; 4],
    /// Intended nonnegative multipliers corresponding to [`Self::active_planes`].
    /// Public mutation can violate their signs or the absent-slot condition.
    pub multipliers: [Real; 4],
    /// Stored weighted offset expression, intended to be positive. Validation
    /// checks equality with a freshly accumulated expression under the replay policy.
    pub offset_sum: Real,
}

impl HalfspaceInfeasibilityCertificate {
    /// Replay multiplier signs, weighted sums, and positive offset under `policy`.
    ///
    /// Check the four multiplier signs in slot order. Present indices must refer
    /// to supplied planes, absent slots require zero, and at least one multiplier
    /// must be positive. Repeated plane indices are allowed. Recompute both sums,
    /// compare the stored offset to the recomputed value, then check the zero
    /// normal and positive offset. The weakest consumed certainty and latest
    /// stage qualify the boolean. The first unresolved decision stops replay.
    pub fn validate_against_planes(
        &self,
        planes: &[Plane3],
        policy: PredicatePolicy,
    ) -> PredicateOutcome<bool> {
        let mut trace = DecisionTrace::default();
        match self.check_dependency(planes, policy, &mut trace) {
            Ok(valid) => PredicateOutcome::decided(valid, trace.certainty, trace.stage),
            Err(unknown) => unknown.into_outcome(),
        }
    }

    /// Evaluate the Farkas identities, recording each sign and equality decision
    /// before its value influences admission or rejection.
    fn check_dependency(
        &self,
        planes: &[Plane3],
        policy: PredicatePolicy,
        trace: &mut DecisionTrace,
    ) -> Result<bool, UnknownDecision> {
        let mut normal_sum = Point3::new(Real::from(0), Real::from(0), Real::from(0));
        let mut offset_sum = Real::from(0);
        let mut saw_positive_multiplier = false;

        for slot in 0..4 {
            let multiplier = &self.multipliers[slot];
            let sign = decided(sign_of(multiplier, policy), trace)?;
            if sign == Sign::Negative {
                return Ok(false);
            }
            saw_positive_multiplier |= sign == Sign::Positive;

            match self.active_planes[slot] {
                Some(index) if index < planes.len() => {
                    let plane = &planes[index];
                    normal_sum = add_points(&normal_sum, &scale_point(&plane.normal, multiplier));
                    offset_sum = add(&offset_sum, &mul(multiplier, &plane.offset));
                }
                Some(_) => {
                    return Ok(false);
                }
                None => {
                    if sign != Sign::Zero {
                        return Ok(false);
                    }
                }
            }
        }

        if !saw_positive_multiplier {
            return Ok(false);
        }
        if offset_sum != self.offset_sum
            && !decided(
                compare_reals_with_policy(&offset_sum, &self.offset_sum, policy),
                trace,
            )?
            .is_eq()
        {
            return Ok(false);
        }
        if !decided(point_zero(&normal_sum, policy), trace)? {
            return Ok(false);
        }
        Ok(decided(sign_of(&offset_sum, policy), trace)? == Sign::Positive)
    }
}

/// Search a finite list of closed halfspaces for a witness or infeasible report.
///
/// Test origin, single-plane projections, pair-line projections, then triple-plane
/// intersections in input/lexicographic subset order. Recheck each candidate against
/// all planes in input order; a decided violation advances search, but the first
/// Unknown aborts that pass. Zero denominators skip constructions. The empty system
/// accepts the origin with Exact/Structural certainty/stage. Zero-normal planes
/// represent constant inequalities; normals need not be normalized.
///
/// After all candidates are rejected or skipped, attempt one-, two-, three-, and
/// four-plane Farkas dependencies. A completed search with no certificate still
/// returns Infeasible with no certificate, relying on the preceding candidate
/// search rather than publishing replayable rejected-candidate evidence. Unknown
/// in certificate search returns Unknown instead of an infeasible report.
///
/// APPROXIMATE_512 first runs the full composition under STRICT. A decided strict
/// outcome is retained; only strict uncertainty triggers replay, whose decided
/// result is conservatively Approximate/Refined. Other policies evaluate directly.
/// Keep the enclosing receipt. Each completed pass joins every decision it
/// consumed, including rejected candidates, singular projections and the
/// certificate search. Subset enumeration and nested scalar work have no shared
/// total-work budget or cancellation contract here.
pub fn classify_halfspace_feasibility3_with_policy(
    planes: &[Plane3],
    policy: PredicatePolicy,
) -> PredicateOutcome<HalfspaceFeasibilityReport> {
    resolve_composite_policy(policy, |policy| {
        let mut trace = DecisionTrace::default();
        match search_halfspaces(planes, policy, &mut trace) {
            Ok(report) => PredicateOutcome::decided(report, trace.certainty, trace.stage),
            Err(unknown) => unknown.into_outcome(),
        }
    })
}

/// One search step. A missing candidate permits the next subset. An
/// unresolved decision stops the pass. Decided receipts accumulate in
/// the caller's trace for both successful and skipped constructions.
type Search<T> = Result<Option<T>, UnknownDecision>;

/// Run one active-set pass in increasing subset size and index order.
/// The first accepted witness ends the search. Only complete rejection
/// of the primal candidates permits an infeasible report.
fn search_halfspaces(
    planes: &[Plane3],
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Result<HalfspaceFeasibilityReport, UnknownDecision> {
    crate::trace_dispatch!("hyperlimit", "halfspace_feasibility3", "active-set-search");

    let origin = Point3::new(Real::from(0), Real::from(0), Real::from(0));
    if let Some(report) = accept_candidate(&origin, [None; 3], planes, policy, trace)? {
        return Ok(report);
    }
    for (index, plane) in planes.iter().enumerate() {
        if let Some(point) = closest_point_on_plane(plane, policy, trace)?
            && let Some(report) =
                accept_candidate(&point, [Some(index), None, None], planes, policy, trace)?
        {
            return Ok(report);
        }
    }
    for first in 0..planes.len() {
        for second in first + 1..planes.len() {
            if let Some(point) =
                closest_point_on_plane_pair(&planes[first], &planes[second], policy, trace)?
                && let Some(report) = accept_candidate(
                    &point,
                    [Some(first), Some(second), None],
                    planes,
                    policy,
                    trace,
                )?
            {
                return Ok(report);
            }
        }
    }
    for first in 0..planes.len() {
        for second in first + 1..planes.len() {
            for third in second + 1..planes.len() {
                let homogeneous =
                    intersect_three_planes(&planes[first], &planes[second], &planes[third]);
                if let Some(point) = affine_point_with_policy(&homogeneous, policy, trace)?
                    && let Some(report) = accept_candidate(
                        &point,
                        [Some(first), Some(second), Some(third)],
                        planes,
                        policy,
                        trace,
                    )?
                {
                    return Ok(report);
                }
            }
        }
    }
    infeasible_report(find_farkas_certificate(planes, policy, trace))
}

/// Package the optional contradiction after exhaustive primal rejection.
/// Even then an unresolved certificate search aborts the pass.
fn infeasible_report(
    search: Search<Box<HalfspaceInfeasibilityCertificate>>,
) -> Result<HalfspaceFeasibilityReport, UnknownDecision> {
    Ok(HalfspaceFeasibilityReport::infeasible(
        search?.map(|certificate| *certificate),
    ))
}

/// Enumerate constant, pair, triple, then quadruple contradiction candidates.
///
/// Visit subsets in increasing input-index order, returning on the first accepted
/// dependency or Unknown. Zero-normal constant candidates use multiplier one.
/// Pair/triple helpers nominate dependencies; quadruples use signed 3x3 minors.
/// A returned certificate passes normal-sum and positive-offset checks.
/// Absence alone says nothing about feasibility.
fn find_farkas_certificate(
    planes: &[Plane3],
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Search<Box<HalfspaceInfeasibilityCertificate>> {
    crate::trace_dispatch!("hyperlimit", "halfspace_feasibility3", "farkas-certificate");

    for (index, plane) in planes.iter().enumerate() {
        if decided(point_zero(&plane.normal, policy), trace)?
            && let Some(certificate) = accept_farkas_dependency(
                planes,
                [Some(index), None, None, None],
                [1.into(), 0.into(), 0.into(), 0.into()],
                policy,
                trace,
            )?
        {
            return Ok(Some(certificate));
        }
    }
    for first in 0..planes.len() {
        for second in first + 1..planes.len() {
            if let Some(multipliers) =
                pair_dependency(&planes[first].normal, &planes[second].normal, policy, trace)?
                && let Some(certificate) = accept_farkas_dependency(
                    planes,
                    [Some(first), Some(second), None, None],
                    multipliers,
                    policy,
                    trace,
                )?
            {
                return Ok(Some(certificate));
            }
        }
    }
    for first in 0..planes.len() {
        for second in first + 1..planes.len() {
            for third in second + 1..planes.len() {
                if let Some(multipliers) = triple_dependency(
                    &planes[first].normal,
                    &planes[second].normal,
                    &planes[third].normal,
                    policy,
                    trace,
                )? && let Some(certificate) = accept_farkas_dependency(
                    planes,
                    [Some(first), Some(second), Some(third), None],
                    multipliers,
                    policy,
                    trace,
                )? {
                    return Ok(Some(certificate));
                }
            }
        }
    }
    for first in 0..planes.len() {
        for second in first + 1..planes.len() {
            for third in second + 1..planes.len() {
                for fourth in third + 1..planes.len() {
                    let multipliers = four_plane_dependency(
                        &planes[first].normal,
                        &planes[second].normal,
                        &planes[third].normal,
                        &planes[fourth].normal,
                    );
                    if let Some(certificate) = accept_farkas_dependency(
                        planes,
                        [Some(first), Some(second), Some(third), Some(fourth)],
                        multipliers,
                        policy,
                        trace,
                    )? {
                        return Ok(Some(certificate));
                    }
                }
            }
        }
    }
    Ok(None)
}

/// Nominate `[b, -a, 0, 0]` from the first axis where both normals decide nonzero.
///
/// Query first then second normal on x, y, z, stopping at the first Unknown.
/// Axes with a decided zero are skipped. This cancels one coordinate only;
/// nonnegative orientation and the full weighted normal must be checked later.
fn pair_dependency(
    first: &Point3,
    second: &Point3,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Search<[Real; 4]> {
    for (a, b) in [
        (&first.x, &second.x),
        (&first.y, &second.y),
        (&first.z, &second.z),
    ] {
        let a_sign = decided(sign_of(a, policy), trace)?;
        let b_sign = decided(sign_of(b, policy), trace)?;
        if a_sign == Sign::Zero || b_sign == Sign::Zero {
            continue;
        }
        let multipliers = [b.clone(), neg(a), Real::from(0), Real::from(0)];
        return Ok(Some(multipliers));
    }
    Ok(None)
}

/// Try YZ, XZ, then XY 2x2 minors as a three-normal dependency.
///
/// For each projection, orient multipliers to a nonnegative ray and check the full
/// 3D weighted sum. The fourth multiplier is zero. Unknown stops immediately;
/// a rejected orientation or nonzero sum advances to the next projection.
/// Only the later certificate check decides offset positivity.
fn triple_dependency(
    first: &Point3,
    second: &Point3,
    third: &Point3,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Search<[Real; 4]> {
    for projection in 0..3 {
        let multipliers = match projection {
            0 => [
                det2(&second.y, &second.z, &third.y, &third.z),
                det2(&third.y, &third.z, &first.y, &first.z),
                det2(&first.y, &first.z, &second.y, &second.z),
                Real::from(0),
            ],
            1 => [
                det2(&second.x, &second.z, &third.x, &third.z),
                det2(&third.x, &third.z, &first.x, &first.z),
                det2(&first.x, &first.z, &second.x, &second.z),
                Real::from(0),
            ],
            _ => [
                det2(&second.x, &second.y, &third.x, &third.y),
                det2(&third.x, &third.y, &first.x, &first.y),
                det2(&first.x, &first.y, &second.x, &second.y),
                Real::from(0),
            ],
        };
        if let Some(oriented) =
            orient_nonnegative_multipliers(multipliers, [true, true, true, false], policy, trace)?
        {
            let zero = Point3::new(0.into(), 0.into(), 0.into());
            let normal_sum = weighted_normal_sum(&[first, second, third, &zero], &oriented);
            if decided(point_zero(&normal_sum, policy), trace)? {
                return Ok(Some(oriented));
            }
        }
    }
    Ok(None)
}

/// Construct alternating 3x3 minors of four normal columns.
///
/// The signs are `+,-,+,-`, omitting each normal in turn. These cofactor expressions
/// annihilate the 3x4 normal matrix algebraically, but can all vanish at lower rank.
/// No sign, nontriviality, offset, or predicate qualification is established here.
fn four_plane_dependency(
    first: &Point3,
    second: &Point3,
    third: &Point3,
    fourth: &Point3,
) -> [Real; 4] {
    [
        det3(second, third, fourth),
        neg(&det3(first, third, fourth)),
        det3(first, second, fourth),
        neg(&det3(first, second, third)),
    ]
}

/// Orient a candidate ray, then check zero normal sum and positive offset sum.
///
/// Reject invalid indices and require zero multipliers on absent slots
/// just as in public replay. Stop at the first unresolved decision.
fn accept_farkas_dependency(
    planes: &[Plane3],
    active_planes: [Option<usize>; 4],
    multipliers: [Real; 4],
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Search<Box<HalfspaceInfeasibilityCertificate>> {
    let Some(multipliers) = orient_nonnegative_multipliers(
        multipliers,
        active_planes.map(|index| index.is_some()),
        policy,
        trace,
    )?
    else {
        return Ok(None);
    };

    let mut offset_sum = Real::from(0);
    let zero = Point3::new(0.into(), 0.into(), 0.into());
    let mut normals = [&zero, &zero, &zero, &zero];
    for slot in 0..4 {
        match active_planes[slot] {
            Some(index) if index < planes.len() => {
                normals[slot] = &planes[index].normal;
                offset_sum = add(&offset_sum, &mul(&multipliers[slot], &planes[index].offset));
            }
            Some(_) => return Ok(None),
            None => {}
        }
    }

    let normal_sum = weighted_normal_sum(&normals, &multipliers);
    if !decided(point_zero(&normal_sum, policy), trace)?
        || decided(sign_of(&offset_sum, policy), trace)? != Sign::Positive
    {
        return Ok(None);
    }
    Ok(Some(Box::new(HalfspaceInfeasibilityCertificate {
        active_planes,
        multipliers,
        offset_sum,
    })))
}

/// Keep a nonnegative nonzero ray or negate a nonpositive nonzero ray.
///
/// Scan all four signs in order so a later Unknown still takes priority
/// over mixed signs or a nonzero coefficient in an absent slot.
fn orient_nonnegative_multipliers(
    multipliers: [Real; 4],
    occupied: [bool; 4],
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Search<[Real; 4]> {
    let mut positive = false;
    let mut negative = false;
    let mut invalid_slot = false;
    for (multiplier, present) in multipliers.iter().zip(occupied) {
        let sign = decided(sign_of(multiplier, policy), trace)?;
        positive |= sign == Sign::Positive;
        negative |= sign == Sign::Negative;
        invalid_slot |= !present && sign != Sign::Zero;
    }
    Ok(match (positive, negative, invalid_slot) {
        (true, false, false) => Some(multipliers),
        (false, true, false) => Some(multipliers.each_ref().map(neg)),
        _ => None,
    })
}

/// Replay a candidate against all constraints including the active equalities.
/// The generating subset supplies distinct in-range indices. A decided
/// violation advances the search and its receipt stays in the pass trace.
fn accept_candidate(
    candidate: &Point3,
    active_planes: [Option<usize>; 3],
    planes: &[Plane3],
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Search<HalfspaceFeasibilityReport> {
    let accepted = decided(
        point_satisfies_halfspaces(candidate, planes, &active_planes, policy),
        trace,
    )?;
    Ok(accepted.then(|| HalfspaceFeasibilityReport::feasible(candidate.clone(), active_planes)))
}

/// Test `n . point + d <= 0` in source order using the unfiltered plane predicate.
///
/// Join the weakest certainty and latest stage of decided memberships, returning
/// false at the first violated inequality or active equality. Unknown stops the
/// scan with the child need and stage. Empty input returns true/Exact/Structural.
fn point_satisfies_halfspaces(
    point: &Point3,
    planes: &[Plane3],
    active_planes: &[Option<usize>],
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    let mut trace = DecisionTrace::default();
    for (index, plane) in planes.iter().enumerate() {
        let side = match decided(
            classify_point_plane_without_filter_with_policy(point, plane, policy),
            &mut trace,
        ) {
            Ok(value) => value,
            Err(unknown) => return unknown.into_outcome(),
        };
        if side == PlaneSide::Above
            || (side != PlaneSide::On && active_planes.contains(&Some(index)))
        {
            return PredicateOutcome::decided(false, trace.certainty, trace.stage);
        }
    }
    PredicateOutcome::decided(true, trace.certainty, trace.stage)
}

/// Keep the denominator receipt even for a singular projection. Only
/// division by a decided zero skips a candidate. Other scalar errors
/// lack a usable construction and stop the pass.
fn projection_reciprocal(
    value: &Real,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Search<Real> {
    match decided(reciprocal_real_with_policy(value, policy), trace)? {
        Ok(reciprocal) => Ok(Some(reciprocal)),
        Err(hyperreal::Problem::DivideByZero) => Ok(None),
        Err(_) => Err(UnknownDecision {
            needed: RefinementNeed::Unsupported,
            stage: Escalation::Undecided,
        }),
    }
}

/// Construct the origin projection `-d * n / (n . n)` when division is admitted.
///
/// DivideByZero skips the plane, including a policy-decided terminal zero.
/// Other arithmetic errors become Unsupported/Undecided; Unknown retains its
/// need/stage. The point still needs full membership replay.
fn closest_point_on_plane(
    plane: &Plane3,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Search<Point3> {
    let norm2 = dot(&plane.normal, &plane.normal);
    let Some(reciprocal) = projection_reciprocal(&norm2, policy, trace)? else {
        return Ok(None);
    };
    let scale = mul(&neg(&plane.offset), &reciprocal);
    Ok(Some(scale_point(&plane.normal, &scale)))
}

/// Solve the 2x2 normal Gram system for the origin projection onto a plane pair.
///
/// With `a=n1.n1`, `b=n1.n2`, `c=n2.n2`, divide by `a*c-b*b` and combine the two
/// normal vectors with the resulting coefficients. A decided zero determinant
/// skips the construction; other errors become Unsupported/Undecided. Unknown
/// propagates. The point remains a candidate until all halfspaces accept it.
fn closest_point_on_plane_pair(
    first: &Plane3,
    second: &Plane3,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Search<Point3> {
    let a = dot(&first.normal, &first.normal);
    let b = dot(&first.normal, &second.normal);
    let c = dot(&second.normal, &second.normal);
    let det = sub(&mul(&a, &c), &mul(&b, &b));
    let Some(reciprocal) = projection_reciprocal(&det, policy, trace)? else {
        return Ok(None);
    };

    let rhs_first = neg(&first.offset);
    let rhs_second = neg(&second.offset);
    let lambda_first_num = sub(&mul(&rhs_first, &c), &mul(&b, &rhs_second));
    let lambda_second_num = sub(&mul(&a, &rhs_second), &mul(&b, &rhs_first));
    let lambda_first = mul(&lambda_first_num, &reciprocal);
    let lambda_second = mul(&lambda_second_num, &reciprocal);

    Ok(Some(add_points(
        &scale_point(&first.normal, &lambda_first),
        &scale_point(&second.normal, &lambda_second),
    )))
}

/// Recover candidate Cartesian coordinates from a homogeneous triple intersection.
///
/// Known zero weight skips; known nonzero weight tries direct affine conversion.
/// Unknown weight first uses a policy-controlled reciprocal. DivideByZero skips,
/// other errors become Unsupported/Undecided, and success scales x/y/z.
/// Only an unresolved reciprocal triggers a direct affine retry. If that
/// also fails without proving zero, retain the original unresolved decision.
fn affine_point_with_policy(
    point: &HomogeneousPoint3,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Search<Point3> {
    match point.w.zero_status() {
        hyperreal::ZeroKnowledge::Zero => return Ok(None),
        hyperreal::ZeroKnowledge::NonZero => {
            return point
                .to_affine_point()
                .map(Some)
                .map_err(|_| UnknownDecision {
                    needed: RefinementNeed::Unsupported,
                    stage: Escalation::Undecided,
                });
        }
        hyperreal::ZeroKnowledge::Unknown => {}
    }
    match decided(reciprocal_real_with_policy(&point.w, policy), trace) {
        Ok(Err(hyperreal::Problem::DivideByZero)) => Ok(None),
        Ok(Err(_)) => Err(UnknownDecision {
            needed: RefinementNeed::Unsupported,
            stage: Escalation::Undecided,
        }),
        Ok(Ok(reciprocal)) => Ok(Some(Point3::new(
            mul(&point.x, &reciprocal),
            mul(&point.y, &reciprocal),
            mul(&point.z, &reciprocal),
        ))),
        Err(unknown) => match point.to_affine_point() {
            Ok(point) => Ok(Some(point)),
            Err(hyperreal::Problem::DivideByZero) => Ok(None),
            Err(_) => Err(unknown),
        },
    }
}

/// Accumulate four scaled normal vectors in slot order as exact Real expressions.
fn weighted_normal_sum(normals: &[&Point3; 4], multipliers: &[Real; 4]) -> Point3 {
    let mut sum = Point3::new(Real::from(0), Real::from(0), Real::from(0));
    for index in 0..4 {
        sum = add_points(&sum, &scale_point(normals[index], &multipliers[index]));
    }
    sum
}

/// Query x, y, z signs in order, stopping at the first nonzero or Unknown.
///
/// Join the receipts of all inspected coordinates. Approximate zero on any
/// coordinate qualifies a successful zero-vector decision.
fn point_zero(point: &Point3, policy: PredicatePolicy) -> PredicateOutcome<bool> {
    let mut trace = DecisionTrace::default();
    for coordinate in [&point.x, &point.y, &point.z] {
        match decided(sign_of(coordinate, policy), &mut trace) {
            Ok(Sign::Zero) => {}
            Ok(_) => return PredicateOutcome::decided(false, trace.certainty, trace.stage),
            Err(unknown) => return unknown.into_outcome(),
        }
    }
    PredicateOutcome::decided(true, trace.certainty, trace.stage)
}

/// Construct `ax*by - ay*bx`, the signed determinant of two planar vectors.
fn det2(ax: &Real, ay: &Real, bx: &Real, by: &Real) -> Real {
    sub(&mul(ax, by), &mul(ay, bx))
}

/// Construct `a . (b cross c)` using three 2x2 cofactors, without deciding its sign.
fn det3(a: &Point3, b: &Point3, c: &Point3) -> Real {
    let by_cz = mul(&b.y, &c.z);
    let bz_cy = mul(&b.z, &c.y);
    let bz_cx = mul(&b.z, &c.x);
    let bx_cz = mul(&b.x, &c.z);
    let bx_cy = mul(&b.x, &c.y);
    let by_cx = mul(&b.y, &c.x);
    let x_cofactor = sub(&by_cz, &bz_cy);
    let y_cofactor = sub(&bz_cx, &bx_cz);
    let z_cofactor = sub(&bx_cy, &by_cx);
    add(
        &add(&mul(&a.x, &x_cofactor), &mul(&a.y, &y_cofactor)),
        &mul(&a.z, &z_cofactor),
    )
}

/// Resolve a scalar sign directly under policy, using RealRefinement for uncertainty.
fn sign_of(value: &Real, policy: PredicatePolicy) -> PredicateOutcome<Sign> {
    resolve_real_sign_direct(value, policy, RefinementNeed::RealRefinement)
}

/// Construct the exact three-coordinate Euclidean dot-product expression.
fn dot(left: &Point3, right: &Point3) -> Real {
    add(
        &add(&mul(&left.x, &right.x), &mul(&left.y, &right.y)),
        &mul(&left.z, &right.z),
    )
}

/// Multiply all three coordinates by one Real scalar without deciding its sign.
fn scale_point(point: &Point3, scale: &Real) -> Point3 {
    Point3::new(
        mul(&point.x, scale),
        mul(&point.y, scale),
        mul(&point.z, scale),
    )
}

/// Add coordinate vectors componentwise in construction-expression order.
fn add_points(left: &Point3, right: &Point3) -> Point3 {
    Point3::new(
        add(&left.x, &right.x),
        add(&left.y, &right.y),
        add(&left.z, &right.z),
    )
}

/// Construct exact additive negation as zero minus the supplied value.
fn neg(value: &Real) -> Real {
    sub(&Real::from(0), value)
}

/// Finite controls for active sets, dependency construction, certificate replay, and Unknown.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::predicates::decision::{max_certainty, max_stage, stage_rank};
    use crate::test_support::exact_normal_positive;

    /// Approximation-permitted policy for rational controls and selected helper calls.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    /// Construct a spatial fixture point from supplied exact Real coordinates.
    fn point(x: Real, y: Real, z: Real) -> Point3 {
        Point3::new(x, y, z)
    }

    /// Construct a spatial fixture point from exact integer coordinates.
    fn p3(x: i32, y: i32, z: i32) -> Point3 {
        point(x.into(), y.into(), z.into())
    }

    /// Construct an integer-coefficient fixture inequality `n . x + offset <= 0`.
    fn plane(nx: i32, ny: i32, nz: i32, offset: i32) -> Plane3 {
        Plane3::new(p3(nx, ny, nz), offset.into())
    }

    /// Assert the normalized sine/cosine identity and return a harder angle-addition zero.
    fn terminal_zero() -> Real {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let original = &sine * &sine + &cosine * &cosine - Real::one();
        // Preserve the original identity as a newly certified proof case.
        assert_eq!(
            original.exact_rational_normal_form(),
            Some(hyperreal::Rational::zero())
        );
        // A separate angle-addition identity retains the terminal-policy control.
        crate::test_support::terminally_unresolved_zero()
    }

    /// Check strict Unknown for unresolved multiplier, normal, and offset components.
    #[test]
    fn unresolved_farkas_certificate_components_propagate() {
        let unresolved_multiplier = HalfspaceInfeasibilityCertificate {
            active_planes: [None; 4],
            multipliers: [terminal_zero(), 0.into(), 0.into(), 0.into()],
            offset_sum: 0.into(),
        };
        assert!(matches!(
            unresolved_multiplier.validate_against_planes(&[], PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));

        let unresolved_normal = [Plane3::new(
            point(terminal_zero(), 0.into(), 0.into()),
            1.into(),
        )];
        let certificate = HalfspaceInfeasibilityCertificate {
            active_planes: [Some(0), None, None, None],
            multipliers: [1.into(), 0.into(), 0.into(), 0.into()],
            offset_sum: 1.into(),
        };
        assert!(matches!(
            certificate.validate_against_planes(&unresolved_normal, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));

        let unresolved_offset = [Plane3::new(p3(0, 0, 0), terminal_zero())];
        let certificate = HalfspaceInfeasibilityCertificate {
            offset_sum: terminal_zero(),
            ..certificate
        };
        assert!(matches!(
            certificate.validate_against_planes(&unresolved_offset, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
    }

    /// Check positive/negative ray handling, mixed/all-zero rejection, and strict Unknown.
    #[test]
    fn multiplier_orientation_covers_both_rays_mixed_zero_and_unknown() {
        assert!(matches!(
            orient_nonnegative_multipliers(
                [1.into(), 2.into(), 0.into(), 0.into()],
                [true; 4],
                APPROX,
                &mut DecisionTrace::default()
            ),
            Ok(Some(_))
        ));
        let negative = orient_nonnegative_multipliers(
            [(-1).into(), (-2).into(), 0.into(), 0.into()],
            [true; 4],
            APPROX,
            &mut DecisionTrace::default(),
        );
        assert!(matches!(
            negative,
            Ok(Some(values))
                if values[0] == Real::from(1) && values[1] == Real::from(2)
        ));
        assert!(matches!(
            orient_nonnegative_multipliers(
                [1.into(), (-1).into(), 0.into(), 0.into()],
                [true; 4],
                APPROX,
                &mut DecisionTrace::default()
            ),
            Ok(None)
        ));
        assert!(matches!(
            orient_nonnegative_multipliers(
                [0.into(), 0.into(), 0.into(), 0.into()],
                [true; 4],
                APPROX,
                &mut DecisionTrace::default()
            ),
            Ok(None)
        ));
        assert!(matches!(
            orient_nonnegative_multipliers(
                [terminal_zero(), 0.into(), 0.into(), 0.into()],
                [true; 4],
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));
    }

    /// Check rational projections, singular skips, and symbolic uncertainty branches.
    ///
    /// The deep-positive controls also compare constructed coordinates with exact two
    /// and three. These are value/branch assertions, not dispatch or cost measurements.
    #[test]
    fn active_set_candidate_construction_covers_point_skip_and_unknown() {
        assert!(matches!(
            closest_point_on_plane(&plane(0, 0, 0, 1), APPROX, &mut DecisionTrace::default()),
            Ok(None)
        ));
        assert!(matches!(
            closest_point_on_plane(&plane(1, 0, 0, -2), APPROX, &mut DecisionTrace::default()),
            Ok(Some(value)) if value == p3(2, 0, 0)
        ));
        let unresolved_plane = Plane3::new(point(terminal_zero(), 0.into(), 0.into()), 1.into());
        assert!(matches!(
            closest_point_on_plane(
                &unresolved_plane,
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));
        assert!(matches!(
            classify_halfspace_feasibility3_with_policy(
                core::slice::from_ref(&unresolved_plane),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        assert!(matches!(
            closest_point_on_plane_pair(
                &plane(1, 0, 0, 0),
                &plane(2, 0, 0, 1),
                APPROX,
                &mut DecisionTrace::default()
            ),
            Ok(None)
        ));
        assert!(matches!(
            closest_point_on_plane_pair(&plane(1, 0, 0, -2), &plane(0, 1, 0, -3), APPROX, &mut DecisionTrace::default()),
            Ok(Some(value)) if value == p3(2, 3, 0)
        ));

        let deep_positive = exact_normal_positive();
        let deep_plane = Plane3::new(
            point(deep_positive.clone(), Real::zero(), Real::zero()),
            -(deep_positive.clone() * Real::from(2)),
        );
        let Ok(Some(deep_point)) = closest_point_on_plane(
            &deep_plane,
            PredicatePolicy::STRICT,
            &mut DecisionTrace::default(),
        ) else {
            panic!("policy-certified norm should construct its closest point");
        };
        assert_eq!(
            crate::compare_reals(&deep_point.x, &Real::from(2), PredicatePolicy::STRICT).value(),
            Some(core::cmp::Ordering::Equal)
        );

        let first_deep = deep_plane;
        let second_deep = Plane3::new(
            point(Real::zero(), deep_positive.clone(), Real::zero()),
            -(deep_positive * Real::from(3)),
        );
        let Ok(Some(deep_point)) = closest_point_on_plane_pair(
            &first_deep,
            &second_deep,
            PredicatePolicy::STRICT,
            &mut DecisionTrace::default(),
        ) else {
            panic!("policy-certified Gram determinant should construct its closest point");
        };
        assert_eq!(
            crate::compare_reals(&deep_point.x, &Real::from(2), PredicatePolicy::STRICT).value(),
            Some(core::cmp::Ordering::Equal)
        );
        assert_eq!(
            crate::compare_reals(&deep_point.y, &Real::from(3), PredicatePolicy::STRICT).value(),
            Some(core::cmp::Ordering::Equal)
        );
        let almost_parallel = Plane3::new(point(1.into(), terminal_zero(), 0.into()), 0.into());
        assert!(matches!(
            closest_point_on_plane_pair(
                &plane(1, 0, 0, 0),
                &almost_parallel,
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));

        let first = plane(1, 0, 0, 1);
        let second = Plane3::new(point((-1).into(), terminal_zero(), 0.into()), 1.into());
        assert!(matches!(
            classify_halfspace_feasibility3_with_policy(&[first, second], PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));

        assert!(matches!(
            affine_point_with_policy(
                &HomogeneousPoint3::new(1.into(), 2.into(), 3.into(), 0.into()),
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Ok(None)
        ));
        assert!(matches!(
            affine_point_with_policy(
                &HomogeneousPoint3::new(1.into(), 2.into(), 3.into(), terminal_zero()),
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));
    }

    /// Require a strict feasible triple witness at `(1/3,3,4)` with the expected indices.
    ///
    /// Also replay membership; the assertions do not count proof-cache reuse or dispatch.
    #[test]
    fn active_set_reuses_policy_certified_nonzero_triple_weight() {
        let deep_positive = exact_normal_positive();
        let x_target = (Real::from(1) / Real::from(3)).unwrap();
        let planes = [
            Plane3::new(
                point(-deep_positive.clone(), Real::zero(), Real::zero()),
                deep_positive.clone() * &x_target,
            ),
            Plane3::new(
                point(Real::zero(), -deep_positive.clone(), Real::zero()),
                deep_positive.clone() * Real::from(3),
            ),
            Plane3::new(
                point(Real::zero(), Real::zero(), -deep_positive.clone()),
                deep_positive * Real::from(4),
            ),
        ];

        let report = classify_halfspace_feasibility3_with_policy(&planes, PredicatePolicy::STRICT)
            .value()
            .expect("the exact-normal triple weight should construct a feasible vertex");

        assert_eq!(report.status, HalfspaceFeasibility::Feasible);
        assert_eq!(report.active_planes, [Some(0), Some(1), Some(2)]);
        let witness = report.witness.as_ref().expect("feasible witness");
        for (coordinate, expected) in [
            (&witness.x, &x_target),
            (&witness.y, &Real::from(3)),
            (&witness.z, &Real::from(4)),
        ] {
            assert_eq!(
                crate::compare_reals(coordinate, expected, PredicatePolicy::STRICT).value(),
                Some(core::cmp::Ordering::Equal)
            );
        }
        assert_eq!(
            report
                .validate_against_planes(&planes, PredicatePolicy::STRICT)
                .value(),
            Some(true)
        );
    }

    /// Check selected dependency successes, misses, exact cofactors, and symbolic Unknown.
    #[test]
    fn dependency_search_covers_pair_triple_and_four_plane_bases() {
        assert!(matches!(
            pair_dependency(
                &p3(1, 0, 0),
                &p3(-1, 0, 0),
                APPROX,
                &mut DecisionTrace::default()
            ),
            Ok(Some(_))
        ));
        assert!(matches!(
            pair_dependency(
                &p3(0, 0, 0),
                &p3(0, 0, 0),
                APPROX,
                &mut DecisionTrace::default()
            ),
            Ok(None)
        ));
        assert!(matches!(
            pair_dependency(
                &point(terminal_zero(), 0.into(), 0.into()),
                &p3(1, 0, 0),
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));
        assert!(matches!(
            pair_dependency(
                &p3(1, 0, 0),
                &point(terminal_zero(), 0.into(), 0.into()),
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));

        assert!(matches!(
            triple_dependency(
                &p3(1, 0, 0),
                &p3(0, 1, 0),
                &p3(-1, -1, 0),
                APPROX,
                &mut DecisionTrace::default()
            ),
            Ok(Some(_))
        ));
        assert!(matches!(
            triple_dependency(
                &p3(1, 0, 0),
                &p3(0, 1, 0),
                &p3(0, 0, 1),
                APPROX,
                &mut DecisionTrace::default()
            ),
            Ok(None)
        ));

        let dependency =
            four_plane_dependency(&p3(1, 0, 0), &p3(0, 1, 0), &p3(0, 0, 1), &p3(-1, -1, -1));
        assert_eq!(
            dependency,
            [
                Real::from(-1),
                Real::from(-1),
                Real::from(-1),
                Real::from(-1),
            ]
        );

        let pi_sine = Real::pi().sin();
        let pi_cosine = Real::pi().cos();
        let independent_terminal_zero = &pi_sine * &pi_sine + &pi_cosine * &pi_cosine - Real::one();
        let symbolic_dependency = triple_dependency(
            &point(terminal_zero(), 1.into(), 0.into()),
            &p3(0, 0, 1),
            &point(neg(&independent_terminal_zero), (-1).into(), (-1).into()),
            PredicatePolicy::STRICT,
            &mut DecisionTrace::default(),
        );
        assert!(matches!(symbolic_dependency, Err(UnknownDecision { .. })));

        let unknown_multiplier = triple_dependency(
            &p3(1, 0, 0),
            &p3(0, 1, 0),
            &point(0.into(), terminal_zero(), 1.into()),
            PredicatePolicy::STRICT,
            &mut DecisionTrace::default(),
        );
        assert!(matches!(unknown_multiplier, Err(UnknownDecision { .. })));
    }

    /// Exercise constant/pair/triple/quadruple search controls and selected Unknown paths.
    ///
    /// Both completed searches map to Infeasible at the packaging boundary. Unknown
    /// stays Unknown. These fixtures do not enumerate all search or uncertainty paths.
    #[test]
    fn farkas_search_exercises_every_active_set_and_uncertainty_exit() {
        assert!(matches!(
            find_farkas_certificate(
                &[Plane3::new(p3(0, 0, 0), terminal_zero())],
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));
        assert!(matches!(
            find_farkas_certificate(
                &[plane(0, 0, 0, -1)],
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Ok(None)
        ));

        assert!(matches!(
            find_farkas_certificate(
                &[
                    Plane3::new(p3(1, 0, 0), terminal_zero()),
                    plane(-1, 0, 0, 0),
                ],
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));
        assert!(matches!(
            find_farkas_certificate(
                &[
                    Plane3::new(point(1.into(), terminal_zero(), 0.into()), 0.into()),
                    plane(0, 1, 0, 0),
                ],
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));

        let triple = [plane(1, 0, 0, 1), plane(0, 1, 0, 1), plane(-1, -1, 0, 1)];
        assert!(matches!(
            find_farkas_certificate(
                &triple,
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Ok(Some(_))
        ));
        let triple_unknown = [
            Plane3::new(p3(1, 0, 0), terminal_zero()),
            plane(0, 1, 0, 0),
            plane(-1, -1, 0, 0),
        ];
        assert!(matches!(
            find_farkas_certificate(
                &triple_unknown,
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));
        let triple_not_found = [plane(1, 0, 0, -1), plane(0, 1, 0, -1), plane(-1, -1, 0, -1)];
        assert!(matches!(
            find_farkas_certificate(
                &triple_not_found,
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Ok(None)
        ));
        let triple_dependency_unknown = [
            Plane3::new(point(1.into(), 0.into(), terminal_zero()), 0.into()),
            plane(1, 1, 0, 0),
            plane(1, 2, 0, 0),
        ];
        assert!(matches!(
            find_farkas_certificate(
                &triple_dependency_unknown,
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));

        let four = [
            plane(1, 0, 0, 1),
            plane(0, 1, 0, 1),
            plane(0, 0, 1, 1),
            plane(-1, -1, -1, 1),
        ];
        assert!(matches!(
            find_farkas_certificate(
                &four,
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Ok(Some(_))
        ));
        let four_unknown = [
            Plane3::new(p3(1, 0, 0), terminal_zero()),
            plane(0, 1, 0, 0),
            plane(0, 0, 1, 0),
            plane(-1, -1, -1, 0),
        ];
        assert!(matches!(
            find_farkas_certificate(
                &four_unknown,
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));
        let four_not_found = [
            plane(1, 0, 0, -1),
            plane(0, 1, 0, -1),
            plane(0, 0, 1, -1),
            plane(-1, -1, -1, -1),
        ];
        assert!(matches!(
            find_farkas_certificate(
                &four_not_found,
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Ok(None)
        ));

        let found = find_farkas_certificate(
            &[plane(0, 0, 0, 1)],
            PredicatePolicy::STRICT,
            &mut DecisionTrace::default(),
        );
        assert_eq!(
            infeasible_report(found).ok().map(|report| report.status),
            Some(HalfspaceFeasibility::Infeasible)
        );
        assert_eq!(
            infeasible_report(Ok(None)).ok().map(|report| report.status),
            Some(HalfspaceFeasibility::Infeasible)
        );
        assert!(matches!(
            infeasible_report(Err(UnknownDecision {
                needed: RefinementNeed::RealRefinement,
                stage: Escalation::Undecided,
            })),
            Err(UnknownDecision {
                needed: RefinementNeed::RealRefinement,
                stage: Escalation::Undecided
            })
        ));
    }

    /// Check accepted contradiction data, bad indices/nonzero normals, and unresolved parts.
    #[test]
    fn farkas_dependency_acceptance_checks_indices_normal_and_offset() {
        let planes = [plane(0, 0, 0, 1)];
        assert!(matches!(
            accept_farkas_dependency(
                &planes,
                [Some(0), None, None, None],
                [1.into(), 0.into(), 0.into(), 0.into()],
                APPROX,
                &mut DecisionTrace::default()
            ),
            Ok(Some(_))
        ));
        assert!(matches!(
            accept_farkas_dependency(
                &planes,
                [Some(9), None, None, None],
                [1.into(), 0.into(), 0.into(), 0.into()],
                APPROX,
                &mut DecisionTrace::default()
            ),
            Ok(None)
        ));
        assert!(matches!(
            accept_farkas_dependency(
                &[plane(1, 0, 0, 1)],
                [Some(0), None, None, None],
                [1.into(), 0.into(), 0.into(), 0.into()],
                APPROX,
                &mut DecisionTrace::default()
            ),
            Ok(None)
        ));
        assert!(matches!(
            accept_farkas_dependency(
                &planes,
                [Some(0), None, None, None],
                [terminal_zero(), 0.into(), 0.into(), 0.into()],
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));

        let unresolved_normal = [Plane3::new(
            point(terminal_zero(), 0.into(), 0.into()),
            1.into(),
        )];
        assert!(matches!(
            accept_farkas_dependency(
                &unresolved_normal,
                [Some(0), None, None, None],
                [1.into(), 0.into(), 0.into(), 0.into()],
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));
        let unresolved_offset = [Plane3::new(p3(0, 0, 0), terminal_zero())];
        assert!(matches!(
            accept_farkas_dependency(
                &unresolved_offset,
                [Some(0), None, None, None],
                [1.into(), 0.into(), 0.into(), 0.into()],
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));
    }

    /// Check selected Unknown propagation, empty certificate search, and receipt ranks.
    ///
    /// The assertions cover finite cases, not total decision of arbitrary Real inputs.
    #[test]
    fn candidate_acceptance_zero_checks_and_trace_ranking_are_total() {
        let unresolved = Plane3::new(p3(0, 0, 0), terminal_zero());
        assert!(matches!(
            point_satisfies_halfspaces(&p3(0, 0, 0), &[unresolved], &[], PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            accept_candidate(
                &p3(0, 0, 0),
                [None; 3],
                &[Plane3::new(p3(0, 0, 0), terminal_zero())],
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));
        assert!(matches!(
            point_zero(
                &point(terminal_zero(), 0.into(), 0.into()),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        assert!(matches!(
            find_farkas_certificate(&[], APPROX, &mut DecisionTrace::default()),
            Ok(None)
        ));
        assert!(matches!(
            find_farkas_certificate(
                &[Plane3::new(
                    point(terminal_zero(), 0.into(), 0.into()),
                    0.into(),
                )],
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default()
            ),
            Err(UnknownDecision { .. })
        ));

        assert_eq!(
            max_certainty(Certainty::Exact, Certainty::Filtered),
            Certainty::Filtered
        );
        assert_eq!(
            max_certainty(Certainty::Filtered, Certainty::Approximate),
            Certainty::Approximate
        );
        assert_eq!(stage_rank(Escalation::Structural), 0);
        assert_eq!(stage_rank(Escalation::Filter), 1);
        assert_eq!(stage_rank(Escalation::Exact), 2);
        assert_eq!(stage_rank(Escalation::Refined), 3);
        assert_eq!(stage_rank(Escalation::Undecided), 4);
        assert_eq!(
            max_stage(Escalation::Filter, Escalation::Exact),
            Escalation::Exact
        );
    }

    /// An absent constraint cannot carry a nonzero multiplier, even when
    /// the occupied slot alone gives a valid contradiction.
    #[test]
    fn farkas_construction_rejects_nonzero_inactive_multiplier() {
        for policy in [PredicatePolicy::STRICT, APPROX] {
            assert!(matches!(
                accept_farkas_dependency(
                    &[plane(0, 0, 0, 1)],
                    [Some(0), None, None, None],
                    [1.into(), 1.into(), 0.into(), 0.into()],
                    policy,
                    &mut DecisionTrace::default()
                ),
                Ok(None)
            ));
        }
    }
}
