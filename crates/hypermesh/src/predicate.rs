//! Scalar and point-plane decisions with operation-local certainty.
//!
//! Rational filters certify separated signs. Inconclusive filters leave
//! the exact product sum available. General expressions follow the active
//! Hyperlimit policy, including any authorized terminal approximation.

use std::cmp::Ordering;

use hyperlattice::{HomogeneousPoint3, Point3, Rational, Real, homogeneous_point_plane_expression};
use hyperlimit::{Sign, classify_real_sign};
use hyperreal::{
    RationalLinearForm4Filter, RationalLinearForm4Query, RationalStorageClass, RealSign,
};

use crate::context::{DecisionContext, MeshContext, MeshOutcome};
use crate::error::{HypermeshError, HypermeshResult};
use crate::geometry::Plane;

/// Maximum retained plane entries per decision context, including declined filters. This
/// count does not bound the size of the shared rational payloads.
const RATIONAL_LINEAR_FORM4_FILTER_CACHE_CAPACITY: usize = 8_192;
/// Maximum power-of-two table size. Twice the entry limit keeps at least half the slots
/// empty for linear probing.
const RATIONAL_LINEAR_FORM4_FILTER_SLOT_CAPACITY: usize =
    RATIONAL_LINEAR_FORM4_FILTER_CACHE_CAPACITY * 2;
/// Slots allocated on the first insertion, enough for eight entries before growth.
const INITIAL_RATIONAL_LINEAR_FORM4_FILTER_SLOT_CAPACITY: usize = 16;
/// Vacancy marker outside the range of valid dense entry indices.
const EMPTY_RATIONAL_LINEAR_FORM4_FILTER_SLOT: u16 = u16::MAX;

/// A prepared rational plane or a remembered filter refusal, keyed by the four immutable
/// coefficient allocations.
struct CachedRationalLinearForm4Filter {
    /// Mixed storage identities used to choose a starting slot and reject nonmatching
    /// probes cheaply.
    fingerprint: u64,
    /// Owning coefficient clones in normal and offset order. Retaining them prevents
    /// address reuse while their identities serve as keys.
    owners: [Rational; 4],
    /// Normalized sign filter when conversion succeeded. A cached refusal still allows
    /// exact product sums.
    filter: Option<RationalLinearForm4Filter>,
}

/// Operation-local cache of rational plane filters. Collisions require checking every
/// storage identity. Numerically equal planes with separate allocations may occupy
/// separate entries. Each decision context owns a `RefCell` table shared by
/// nested receipt scopes on one thread. Isolated work starts empty.
/// Dropping the context releases every cached owner. The filter
/// proves a separated rational sign independently of policy and precision.
/// At 8,192 entries the next miss clears all keys. This count bounds neither
/// payload bytes nor arithmetic work. Refused growth skips retention only.
pub(crate) struct RationalLinearForm4FilterCache {
    /// Open-addressed slots contain compact indices into `entries`. Keeping
    /// storage owners only in the dense entry array avoids duplicating four
    /// pointers in every hash-table entry.
    slots: Vec<u16>,
    /// Dense storage of owners and filter outcomes in insertion order since the last
    /// capacity reset.
    entries: Vec<CachedRationalLinearForm4Filter>,
}

impl Default for RationalLinearForm4FilterCache {
    /// Start with no storage allocated for planes or lookup slots.
    fn default() -> Self {
        Self::new()
    }
}

impl RationalLinearForm4FilterCache {
    /// Make an empty cache suitable for a fresh decision context. Defer slot allocation
    /// until insertion.
    pub(crate) const fn new() -> Self {
        Self {
            slots: Vec::new(),
            entries: Vec::new(),
        }
    }

    /// Mix the four ordered storage identities into a probe hash. Matching hashes alone
    /// cannot establish a cache hit.
    #[inline]
    fn fingerprint(key: [usize; 4]) -> u64 {
        let mut mixed = 4_u64.wrapping_mul(0x517c_c1b7_2722_0a95);
        for word in key {
            mixed = mixed.rotate_left(19).wrapping_add(word as u64);
        }
        mixed = (mixed ^ (mixed >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        mixed = (mixed ^ (mixed >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        mixed ^ (mixed >> 31)
    }

    /// Verify the identities of all four retained coefficient payloads against the lookup
    /// key.
    #[inline]
    fn entry_matches(entry: &CachedRationalLinearForm4Filter, key: [usize; 4]) -> bool {
        entry
            .owners
            .iter()
            .zip(key)
            .all(|(owner, identity)| owner.storage_identity() == identity)
    }

    /// Probe cyclically from the hash slot to an exact identity match or the first
    /// vacancy. A hit may designate a cached filter refusal.
    #[inline]
    fn find_index(&self, key: [usize; 4]) -> Option<usize> {
        if self.slots.is_empty() {
            return None;
        }
        let fingerprint = Self::fingerprint(key);
        let mut slot = fingerprint as usize & (self.slots.len() - 1);
        loop {
            let entry_index = self.slots[slot];
            if entry_index == EMPTY_RATIONAL_LINEAR_FORM4_FILTER_SLOT {
                return None;
            }
            let entry_index = usize::from(entry_index);
            let entry = &self.entries[entry_index];
            if entry.fingerprint == fingerprint && Self::entry_matches(entry, key) {
                return Some(entry_index);
            }
            slot = (slot + 1) & (self.slots.len() - 1);
        }
    }

    /// Expose the distinction between a missing key and a retained refusal to cache tests.
    #[inline]
    #[cfg(test)]
    fn find(&self, key: [usize; 4]) -> Option<Option<RationalLinearForm4Filter>> {
        self.find_index(key).map(|index| self.entries[index].filter)
    }

    /// Prepare the initial slots or double a half-full table. A refused
    /// reservation leaves every old slot usable for the next query.
    fn grow_slots(&mut self) -> bool {
        let new_capacity = (self.slots.len() * 2).clamp(
            INITIAL_RATIONAL_LINEAR_FORM4_FILTER_SLOT_CAPACITY,
            RATIONAL_LINEAR_FORM4_FILTER_SLOT_CAPACITY,
        );
        debug_assert!(new_capacity > self.slots.len());
        let mut slots = Vec::new();
        if slots.try_reserve_exact(new_capacity).is_err() {
            return false;
        }
        slots.resize(new_capacity, EMPTY_RATIONAL_LINEAR_FORM4_FILTER_SLOT);
        self.slots = slots;
        for (entry_index, entry) in self.entries.iter().enumerate() {
            let mut slot = entry.fingerprint as usize & (new_capacity - 1);
            while self.slots[slot] != EMPTY_RATIONAL_LINEAR_FORM4_FILTER_SLOT {
                slot = (slot + 1) & (new_capacity - 1);
            }
            self.slots[slot] = entry_index as u16;
        }
        true
    }

    /// Cache a known miss if both tables have room. Publish the slot only
    /// after its owner is in place. At capacity reuse both cleared buffers.
    #[inline]
    fn insert(&mut self, entry: CachedRationalLinearForm4Filter) {
        if self.entries.len() >= RATIONAL_LINEAR_FORM4_FILTER_CACHE_CAPACITY {
            crate::trace_dispatch!("rational-linear-form4-filter-cache", "clear-at-capacity");
            self.entries.clear();
            self.slots.fill(EMPTY_RATIONAL_LINEAR_FORM4_FILTER_SLOT);
        }
        if self.entries.len() >= self.slots.len() / 2 && !self.grow_slots() {
            return;
        }
        if self.entries.try_reserve(1).is_err() {
            return;
        }
        let mut slot = entry.fingerprint as usize & (self.slots.len() - 1);
        while self.slots[slot] != EMPTY_RATIONAL_LINEAR_FORM4_FILTER_SLOT {
            slot = (slot + 1) & (self.slots.len() - 1);
        }
        let entry_index = self.entries.len();
        debug_assert!(entry_index < usize::from(EMPTY_RATIONAL_LINEAR_FORM4_FILTER_SLOT));
        self.entries.push(entry);
        self.slots[slot] = entry_index as u16;
    }
}

/// Reuse or prepare a sign filter for the supplied plane. The coefficient references must
/// be its own ordered normal and offset. Both successful and declined preparations
/// can be cached. A cache reservation failure leaves this call's filter available.
#[inline(always)]
fn rational_linear_form4_filter(
    decisions: &DecisionContext,
    plane: &Plane,
    coefficients: [&Rational; 4],
) -> Option<RationalLinearForm4Filter> {
    let key = coefficients.map(Rational::storage_identity);
    let mut cache = decisions.rational_linear_form4_filters.borrow_mut();
    if let Some(index) = cache.find_index(key) {
        crate::trace_dispatch!("rational-linear-form4-filter-cache", "hit");
        return cache.entries[index].filter;
    }
    crate::trace_dispatch!("rational-linear-form4-filter-cache", "miss");
    let filter = RationalLinearForm4Filter::from_reals([
        &plane.normal.x,
        &plane.normal.y,
        &plane.normal.z,
        &plane.offset,
    ]);
    cache.insert(CachedRationalLinearForm4Filter {
        fingerprint: RationalLinearForm4FilterCache::fingerprint(key),
        owners: coefficients.map(Clone::clone),
        filter,
    });
    filter
}

/// Flag a multiple-limb or very large stored coefficient as a reason to consider delaying
/// exact crossing arithmetic.
fn exact_crossing_is_expensive(coefficients: [&Rational; 4]) -> bool {
    coefficients.into_iter().any(|coefficient| {
        matches!(
            coefficient.storage_class(),
            RationalStorageClass::MultiLimb | RationalStorageClass::VeryLarge
        )
    })
}

/// Identify all-rational planes with a wide coefficient for lazy intersection scheduling.
/// A general real coefficient declines this specialization.
pub(crate) fn rational_plane_exact_crossing_is_expensive(plane: &Plane) -> bool {
    let [Some(a), Some(b), Some(c), Some(d)] = [
        &plane.normal.x,
        &plane.normal.y,
        &plane.normal.z,
        &plane.offset,
    ]
    .map(Real::exact_rational_ref) else {
        return false;
    };
    exact_crossing_is_expensive([a, b, c, d])
}

/// One borrowed point/plane predicate schedule.
///
/// A polygon-pair intersection classifies several vertices against the same
/// support plane. Retaining the plane's exact coefficient references and its
/// cached certified filter for that short schedule avoids repeating the
/// operation-local cache lookup. An unavailable or inconclusive filter still
/// reaches the identical exact-rational or general `Real` fallback.
#[derive(Clone, Copy)]
pub(crate) struct PointPlanePredicate<'plane> {
    /// Original plane for expression evaluation whenever rational dispatch is unavailable.
    plane: &'plane Plane,
    /// Borrowed coefficient schedule available only when all four stored scalars expose
    /// exact rationals.
    exact_rational: Option<ExactRationalPlanePredicate<'plane>>,
}

/// Rational plane data reused across vertices, including an exact fallback independent of
/// filter availability.
#[derive(Clone, Copy)]
struct ExactRationalPlanePredicate<'plane> {
    /// Exact x, y and z normal components followed by the signed offset.
    coefficients: [&'plane Rational; 4],
    /// Optional normalized coefficients for proving separated signs before exact product
    /// summation.
    filter: Option<RationalLinearForm4Filter>,
}

impl<'plane> PointPlanePredicate<'plane> {
    /// Borrow a plane and look up its filter once if every coefficient has an exact
    /// rational representation.
    #[inline]
    pub(crate) fn new(decisions: &DecisionContext, plane: &'plane Plane) -> Self {
        let coefficients = [
            &plane.normal.x,
            &plane.normal.y,
            &plane.normal.z,
            &plane.offset,
        ]
        .map(Real::exact_rational_ref);
        let exact_rational = match coefficients {
            [Some(a), Some(b), Some(c), Some(d)] => {
                let coefficients = [a, b, c, d];
                Some(ExactRationalPlanePredicate {
                    coefficients,
                    filter: rational_linear_form4_filter(decisions, plane, coefficients),
                })
            }
            _ => None,
        };
        Self {
            plane,
            exact_rational,
        }
    }

    /// Classify the affine expression under the active policy. Any supplied filter query
    /// must describe this unchanged point at unit weight. Record a consumed terminal or
    /// propagate an unresolved required sign.
    #[inline]
    pub(crate) fn classify(
        &self,
        decisions: &DecisionContext,
        point: &Point3,
        rational_query: Option<&RationalLinearForm4Query>,
    ) -> HypermeshResult<Classification> {
        if let [Some(x), Some(y), Some(z)] =
            [&point.x, &point.y, &point.z].map(Real::exact_rational_ref)
            && let Some(classification) = self.classify_exact_rational_coordinates(
                [x, y, z],
                Rational::one_ref(),
                rational_query,
            )
        {
            crate::trace_dispatch!("classify-point", "affine-exact-rational");
            return Ok(classification);
        }

        crate::trace_dispatch!("classify-point", "affine-real-fallback");
        classify_real(decisions, &self.plane.expression_at_point(point))
    }

    /// Attempts a certified classification without consuming the caller's
    /// approximate terminal. Optional schedules use this to decline cleanly
    /// when the ordinary required predicate path must make the decision.
    #[inline]
    pub(crate) fn probe_strict(
        &self,
        decisions: &DecisionContext,
        point: &Point3,
        rational_query: Option<&RationalLinearForm4Query>,
    ) -> Option<Classification> {
        if let [Some(x), Some(y), Some(z)] =
            [&point.x, &point.y, &point.z].map(Real::exact_rational_ref)
            && let Some(classification) = self.classify_exact_rational_coordinates(
                [x, y, z],
                Rational::one_ref(),
                rational_query,
            )
        {
            return Some(classification);
        }

        let value = self.plane.expression_at_point(point);
        decisions
            .probe(classify_real_sign(
                &value,
                hyperlimit::PredicatePolicy::STRICT,
            ))
            .map(|sign| match sign {
                Sign::Negative => Classification::Negative,
                Sign::Zero => Classification::On,
                Sign::Positive => Classification::Positive,
            })
    }

    /// Copy the plane filter for use in crossing enclosures when coefficient preparation
    /// succeeded.
    #[inline]
    pub(crate) fn rational_filter(&self) -> Option<RationalLinearForm4Filter> {
        self.exact_rational.and_then(|exact| exact.filter)
    }

    /// Decide the homogeneous form for a rational plane or return `None` for a general
    /// plane. Any supplied query must encode these same coordinates and weight.
    #[inline]
    fn classify_exact_rational_coordinates(
        &self,
        coordinates: [&Rational; 3],
        homogeneous_weight: &Rational,
        rational_query: Option<&RationalLinearForm4Query>,
    ) -> Option<Classification> {
        let exact = self.exact_rational?;
        Some(classify_exact_rational_coordinates_with_filter(
            exact.coefficients,
            coordinates,
            homogeneous_weight,
            rational_query,
            exact.filter,
        ))
    }
}

/// Sign selected for an oriented plane expression. The enclosing mesh receipt
/// records whether the policy consumed its approximate terminal.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Classification {
    /// Point is on the negative side of the plane.
    Negative,
    /// The expression was classified as zero under the active policy.
    On,
    /// Point is on the positive side of the plane.
    Positive,
}

impl Classification {
    /// Translate a sign supplied by a scalar certificate or enclosure filter.
    pub(crate) fn from_real_sign(sign: RealSign) -> Self {
        match sign {
            RealSign::Negative => Self::Negative,
            RealSign::Zero => Self::On,
            RealSign::Positive => Self::Positive,
        }
    }

    /// Returns true when the classification is positive.
    pub const fn is_positive(self) -> bool {
        matches!(self, Self::Positive)
    }

    /// Returns true when the classification is negative.
    pub const fn is_negative(self) -> bool {
        matches!(self, Self::Negative)
    }

    /// Returns true when the point is on the negative side or on the plane.
    pub const fn is_non_positive(self) -> bool {
        !self.is_positive()
    }

    /// Returns true when the point is on the positive side or on the plane.
    pub const fn is_non_negative(self) -> bool {
        !self.is_negative()
    }
}

/// Decide the sign of `normal · point + offset` without normalizing the
/// plane or checking that its normal is nonzero. The outcome records any
/// permitted terminal approximation. An unresolved required sign returns
/// [`HypermeshError::PredicateUndecided`].
pub fn classify_point(
    context: &MeshContext,
    point: &Point3,
    plane: &Plane,
) -> HypermeshResult<MeshOutcome<Classification>> {
    let decisions = DecisionContext::new(context);
    let classification = classify_point_decision(&decisions, point, plane)?;
    Ok(decisions.finish(classification))
}

/// Prepare a one-point query and classify it under the enclosing operation's policy and
/// certainty receipt.
pub(crate) fn classify_point_decision(
    decisions: &DecisionContext,
    point: &Point3,
    plane: &Plane,
) -> HypermeshResult<Classification> {
    Point3PredicateQuery::new(point).classify(decisions, point, plane)
}

/// Classifies a point with certified query facts retained by its source owner.
///
/// The query is only a floating filter input. An inconclusive filter reaches
/// the same exact-rational fallback as [`classify_point_decision`].
/// The caller must keep the query paired with its unchanged affine point.
pub(crate) fn classify_point_with_rational_query_decision(
    decisions: &DecisionContext,
    point: &Point3,
    plane: &Plane,
    rational_query: &RationalLinearForm4Query,
) -> HypermeshResult<Classification> {
    classify_point_with_optional_rational_query_decision(
        decisions,
        point,
        plane,
        Some(rational_query),
    )
}

/// Compact scalar-owned query facts cached for repeated plane predicates.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Point3PredicateQuery {
    /// Optional normalized snapshot of the affine coordinates at unit weight. It carries
    /// no source identity and must be rebuilt after a coordinate change.
    rational_filter_query: Option<RationalLinearForm4Query>,
}

impl Point3PredicateQuery {
    /// Retains the certified floating query without cloning exact coordinates.
    pub(crate) fn new(point: &Point3) -> Self {
        let exact_coordinates = match (
            point.x.exact_rational_ref(),
            point.y.exact_rational_ref(),
            point.z.exact_rational_ref(),
        ) {
            (Some(x), Some(y), Some(z)) => Some([x, y, z]),
            _ => None,
        };
        crate::trace_dispatch!(
            "point3-evidence",
            if exact_coordinates.is_some() {
                "exact-rational"
            } else {
                "general-real"
            }
        );
        let rational_filter_query =
            exact_coordinates.and_then(RationalLinearForm4Query::from_affine_point3);
        if rational_filter_query.is_some() {
            crate::trace_dispatch!("point3-evidence", "rational-filter-query");
        }
        Self {
            rational_filter_query,
        }
    }

    /// Returns the compact certified filter query, when this representation
    /// supplies one.
    pub(crate) const fn rational_filter_query(self) -> Option<RationalLinearForm4Query> {
        self.rational_filter_query
    }

    /// Classifies the immutable point that supplied these retained query facts.
    pub(crate) fn classify(
        &self,
        decisions: &DecisionContext,
        point: &Point3,
        plane: &Plane,
    ) -> HypermeshResult<Classification> {
        classify_point_with_optional_rational_query_decision(
            decisions,
            point,
            plane,
            self.rational_filter_query.as_ref(),
        )
    }
}

/// Prepare a plane schedule and use the source point's retained query when supplied,
/// falling back to its full coordinates.
fn classify_point_with_optional_rational_query_decision(
    decisions: &DecisionContext,
    point: &Point3,
    plane: &Plane,
    rational_filter_query: Option<&RationalLinearForm4Query>,
) -> HypermeshResult<Classification> {
    PointPlanePredicate::new(decisions, plane).classify(decisions, point, rational_filter_query)
}

/// Decide the sign of `a*x + b*y + c*z + d*w` for the supplied representative.
/// For finite points this agrees with affine sidedness when w is positive.
/// Negating all four coordinates reverses a nonzero sign. The outcome carries
/// the certainty of the comparison, and an unresolved sign returns an error.
/// This raw expression also accepts zero weight and yields zero on the
/// all-zero tuple. It does not validate a finite point or projective direction.
///
/// For a finite point with negative weight, reverse the nonzero sign to
/// recover affine sidedness. Use [`classify_point`] for affine inputs.
/// A qualified zero does not certify incidence.
pub fn classify_homogeneous_plane_form(
    context: &MeshContext,
    point: &HomogeneousPoint3,
    plane: &Plane,
) -> HypermeshResult<MeshOutcome<Classification>> {
    let decisions = DecisionContext::new(context);
    let classification = classify_homogeneous_plane_form_decision(&decisions, point, plane)?;
    Ok(decisions.finish(classification))
}

/// Try the exact rational four-term form, then classify the retained expression
/// in the enclosing receipt. Neither path divides by or validates the weight.
pub(crate) fn classify_homogeneous_plane_form_decision(
    decisions: &DecisionContext,
    point: &HomogeneousPoint3,
    plane: &Plane,
) -> HypermeshResult<Classification> {
    if let Some(weight) = point.w.exact_rational_ref()
        && let Some(classification) =
            classify_exact_rational_terms(decisions, plane, [&point.x, &point.y, &point.z], weight)
    {
        crate::trace_dispatch!("classify-point", "projective-exact-rational");
        return Ok(classification);
    }
    crate::trace_dispatch!("classify-point", "projective-real-fallback");
    classify_real(decisions, &homogeneous_point_plane_expression(point, plane))
}

/// Require rational spatial coordinates in addition to the supplied rational weight.
/// Decline to expression evaluation if a coordinate or coefficient lacks a rational view.
fn classify_exact_rational_terms(
    decisions: &DecisionContext,
    plane: &Plane,
    coordinates: [&Real; 3],
    homogeneous_weight: &Rational,
) -> Option<Classification> {
    let [Some(x), Some(y), Some(z)] = coordinates.map(Real::exact_rational_ref) else {
        return None;
    };
    classify_exact_rational_coordinates(decisions, plane, [x, y, z], homogeneous_weight, None)
}

/// Try the rational specialization of a newly borrowed plane with the given homogeneous
/// coordinates and any matching query.
fn classify_exact_rational_coordinates(
    decisions: &DecisionContext,
    plane: &Plane,
    coordinates: [&Rational; 3],
    homogeneous_weight: &Rational,
    rational_query: Option<&RationalLinearForm4Query>,
) -> Option<Classification> {
    PointPlanePredicate::new(decisions, plane).classify_exact_rational_coordinates(
        coordinates,
        homogeneous_weight,
        rational_query,
    )
}

/// Try to certify a nonzero sign from the matching plane filter and point query. On
/// absence or overlap with zero, order the four exact products against zero as a single
/// signed sum.
fn classify_exact_rational_coordinates_with_filter(
    [a, b, c, d]: [&Rational; 4],
    [x, y, z]: [&Rational; 3],
    homogeneous_weight: &Rational,
    rational_query: Option<&RationalLinearForm4Query>,
    filter: Option<RationalLinearForm4Filter>,
) -> Classification {
    let filtered_sign = filter.and_then(|filter| match rational_query {
        Some(query) => filter.sign(query),
        None => filter.sign_rationals([x, y, z, homogeneous_weight]),
    });
    if let Some(sign) = filtered_sign {
        crate::trace_dispatch!(
            "classify-point",
            if homogeneous_weight.is_one() {
                "affine-rational-floating-filter"
            } else {
                "projective-rational-floating-filter"
            }
        );
        return Classification::from_real_sign(sign);
    }

    match Rational::signed_product_sum_ordering(
        [true; 4],
        [[a, x], [b, y], [c, z], [d, homogeneous_weight]],
    ) {
        Ordering::Less => Classification::Negative,
        Ordering::Equal => Classification::On,
        Ordering::Greater => Classification::Positive,
    }
}

/// Compare two scalars and report the certainty of the order. Stored
/// rationals use exact order. A policy-authorized terminal can yield
/// qualified equality. An unresolved comparison returns
/// [`HypermeshError::PredicateUndecided`].
pub fn compare_real(
    context: &MeshContext,
    left: &Real,
    right: &Real,
) -> HypermeshResult<MeshOutcome<Ordering>> {
    let decisions = DecisionContext::new(context);
    let ordering = compare_real_decision(&decisions, left, right)?;
    Ok(decisions.finish(ordering))
}

/// Use total rational order when both values expose it. Otherwise consume Hyperlimit's
/// policy decision or propagate an undecided ordering.
pub(crate) fn compare_real_decision(
    decisions: &DecisionContext,
    left: &Real,
    right: &Real,
) -> HypermeshResult<Ordering> {
    if let (Some(left), Some(right)) = (left.exact_rational_ref(), right.exact_rational_ref()) {
        crate::trace_dispatch!("compare-real", "exact-rational");
        return Ok(left
            .partial_cmp(right)
            .expect("exact rationals are totally ordered"));
    }
    crate::trace_dispatch!("compare-real", "hyperlimit");
    decisions.decide(
        hyperlimit::compare_reals(left, right, decisions.policy()),
        "Real ordering",
    )
}

/// Decide equality of two triples in coordinate order.
///
/// Compare rational pairs directly and accept identical retained expressions.
/// Probe other pairs under the active policy. A later mismatch disproves
/// equality even after an undecided probe. Without a mismatch, any unresolved
/// comparison returns [`HypermeshError::PredicateUndecided`]. The receipt
/// retains all consumed approximations, including those before a mismatch.
#[inline]
pub(crate) fn coordinates3_equal(
    decisions: &DecisionContext,
    left: [&Real; 3],
    right: [&Real; 3],
) -> HypermeshResult<bool> {
    let mut unresolved = None;
    for (left, right) in left.into_iter().zip(right) {
        if let (Some(left), Some(right)) = (left.exact_rational_ref(), right.exact_rational_ref()) {
            if left != right {
                return Ok(false);
            }
            continue;
        }
        if left == right {
            continue;
        }
        match decisions.resolve(hyperlimit::compare_reals(left, right, decisions.policy())) {
            Ok(Ordering::Equal) => {}
            Ok(_) => return Ok(false),
            Err(request) => {
                unresolved.get_or_insert(request);
            }
        }
    }
    if let Some(request) = unresolved {
        Err(HypermeshError::PredicateUndecided {
            predicate: "3D coordinate equality",
            refinement: Some(request),
        })
    } else {
        Ok(true)
    }
}

/// Returns true when retained exact-rational coordinates already disprove
/// affine-point equality. Unknown coordinate representations never contradict.
#[inline]
pub(crate) fn exact_rational_points_contradict(left: &Point3, right: &Point3) -> bool {
    let left = [&left.x, &left.y, &left.z].map(Real::exact_rational_ref);
    let right = [&right.x, &right.y, &right.z].map(Real::exact_rational_ref);
    left.into_iter()
        .zip(right)
        .any(|(left, right)| matches!((left, right), (Some(left), Some(right)) if left != right))
}

/// Compare affine points through [`coordinates3_equal`], sharing its
/// decision policy and cumulative certainty.
#[inline]
pub(crate) fn points_equal(
    decisions: &DecisionContext,
    left: &Point3,
    right: &Point3,
) -> HypermeshResult<bool> {
    coordinates3_equal(
        decisions,
        [&left.x, &left.y, &left.z],
        [&right.x, &right.y, &right.z],
    )
}

/// Classify a scalar relative to zero directly for a rational, otherwise consume the
/// active sign predicate or return its typed refusal.
pub(crate) fn classify_real(
    decisions: &DecisionContext,
    value: &Real,
) -> HypermeshResult<Classification> {
    if let Some(value) = value.exact_rational_ref() {
        crate::trace_dispatch!("classify-real", "exact-rational");
        return Ok(
            match value
                .partial_cmp(&Rational::zero())
                .expect("exact rationals are totally ordered")
            {
                Ordering::Less => Classification::Negative,
                Ordering::Equal => Classification::On,
                Ordering::Greater => Classification::Positive,
            },
        );
    }
    crate::trace_dispatch!("classify-real", "hyperlimit");
    decisions
        .decide(
            classify_real_sign(value, decisions.policy()),
            "Real sign classification",
        )
        .map(|sign| match sign {
            Sign::Negative => Classification::Negative,
            Sign::Zero => Classification::On,
            Sign::Positive => Classification::Positive,
        })
}

/// Check filter ownership, scalar dispatch, signed plane forms and decision receipts.
#[cfg(test)]
mod tests {
    use super::*;

    /// Keep each supplied scalar representation intact when assembling an affine query
    /// fixture.
    fn point(x: Real, y: Real, z: Real) -> Point3 {
        Point3::new(x, y, z)
    }

    /// Refuse the first slot allocation and the dense owner allocation
    /// separately. An operation can use its prepared filter without caching it.
    #[test]
    fn refused_filter_cache_still_classifies_and_retries() {
        let plane = Plane::axis_aligned(0, 2.into());
        let query = point(3.into(), 0.into(), 0.into());
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            for skip in 0..2 {
                let decisions = DecisionContext::new(&MeshContext::new(policy));
                let prepared = crate::test_allocation::refuse(None, skip, || {
                    PointPlanePredicate::new(&decisions, &plane)
                });
                assert!(prepared.rational_filter().is_some());
                assert!(
                    decisions
                        .rational_linear_form4_filters
                        .borrow()
                        .entries
                        .is_empty()
                );
                assert_eq!(
                    prepared.classify(&decisions, &query, None),
                    Ok(Classification::Positive)
                );
                for _ in 0..2 {
                    assert_eq!(
                        classify_point_decision(&decisions, &query, &plane),
                        Ok(Classification::Positive)
                    );
                    assert_eq!(
                        decisions
                            .rational_linear_form4_filters
                            .borrow()
                            .entries
                            .len(),
                        1
                    );
                }
                assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
            }
        }
    }

    /// Refuse each growth allocation at half occupancy, then check all
    /// old cache keys and retry the ninth insertion on the same context.
    #[test]
    fn refused_filter_growth_keeps_earlier_proofs() {
        let planes = (1..=9)
            .map(|n| Plane::axis_aligned(0, Real::from(n)))
            .collect::<Vec<_>>();
        let keys = planes
            .iter()
            .map(|p| {
                [&p.normal.x, &p.normal.y, &p.normal.z, &p.offset]
                    .map(|v| v.exact_rational_ref().unwrap().storage_identity())
            })
            .collect::<Vec<_>>();
        for skip in 0..2 {
            let decisions =
                DecisionContext::new(&MeshContext::new(hyperlimit::PredicatePolicy::STRICT));
            for plane in &planes[..8] {
                PointPlanePredicate::new(&decisions, plane);
            }
            let ninth = crate::test_allocation::refuse(None, skip, || {
                PointPlanePredicate::new(&decisions, &planes[8])
            });
            let on = point(9.into(), 0.into(), 0.into());
            assert_eq!(
                ninth.classify(&decisions, &on, None),
                Ok(Classification::On)
            );
            {
                let cache = decisions.rational_linear_form4_filters.borrow();
                assert_eq!(cache.entries.len(), 8);
                assert!(cache.find(keys[8]).is_none());
                for (index, &key) in keys[..8].iter().enumerate() {
                    assert_eq!(cache.find_index(key), Some(index));
                }
            }
            assert_eq!(
                classify_point_decision(&decisions, &on, &planes[8]),
                Ok(Classification::On)
            );
            let cache = decisions.rational_linear_form4_filters.borrow();
            assert_eq!(cache.entries.len(), 9);
            for (index, &key) in keys.iter().enumerate() {
                assert_eq!(cache.find_index(key), Some(index));
            }
            assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
        }
    }

    /// Retained owner identity controls rational filter reuse. A local
    /// receipt shares the cache, an isolated proof starts cold and an
    /// offset edit must miss even when the normal still shares storage.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn filter_dispatch_tracks_the_complete_plane_in_each_context() {
        use crate::MeshCertainty::Certified;
        use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let decisions = DecisionContext::new(&MeshContext::new(policy));
            let plane = Plane::axis_aligned(0, 2.into());
            let mut edited = plane.clone();
            let query = point(3.into(), 0.into(), 0.into());
            let sign = |ctx: &DecisionContext, plane: &Plane| {
                classify_point_decision(ctx, &query, plane).unwrap()
            };
            reset();
            with_recording(|| {
                assert_eq!(sign(&decisions, &plane), Classification::Positive);
                let local = decisions
                    .with_local_receipt(|| Ok(sign(&decisions, &edited)))
                    .unwrap();
                assert_eq!(local.value, Classification::Positive);
                assert_eq!(local.certainty, Certified);
                let isolated = decisions.isolated();
                assert_eq!(sign(&isolated, &plane), Classification::Positive);
                assert_eq!(isolated.certainty(), Certified);
                edited.offset = (-4).into();
                assert_eq!(sign(&decisions, &edited), Classification::Negative);
                assert_eq!(sign(&decisions, &plane), Classification::Positive);
            });
            assert_eq!(decisions.certainty(), Certified);
            let trace = take_trace();
            for (path, count) in [("miss", 3), ("hit", 2), ("clear-at-capacity", 0)] {
                assert_eq!(
                    trace.path_count("hypermesh", "rational-linear-form4-filter-cache", path),
                    count
                );
            }
            assert_eq!(
                trace.path_count("hypermesh", "classify-point", "affine-exact-rational"),
                5
            );
            assert_eq!(
                trace.path_count(
                    "hypermesh",
                    "classify-point",
                    "affine-rational-floating-filter"
                ),
                5
            );
        }
    }

    /// Force two plane keys into one starting slot and retain both negative cache results.
    /// Verify lookups of another 512 entries across growth.
    #[test]
    fn linear_form_filter_cache_retains_owners_and_probes_collisions() {
        let mut cache = RationalLinearForm4FilterCache::default();
        let mut first_by_slot = std::collections::HashMap::new();
        let (first, second) = (1_i64..20_000)
            .find_map(|value| {
                let owners = std::array::from_fn(|offset| Rational::new(value + offset as i64));
                let key = owners.each_ref().map(|owner| owner.storage_identity());
                let slot = RationalLinearForm4FilterCache::fingerprint(key) as usize
                    & (RATIONAL_LINEAR_FORM4_FILTER_SLOT_CAPACITY - 1);
                if let Some(first) = first_by_slot.remove(&slot) {
                    Some((first, (key, owners)))
                } else {
                    first_by_slot.insert(slot, (key, owners));
                    None
                }
            })
            .expect("more candidates than slots must produce a collision");

        let (first_key, first_owners) = first;
        let (second_key, second_owners) = second;
        cache.insert(CachedRationalLinearForm4Filter {
            fingerprint: RationalLinearForm4FilterCache::fingerprint(first_key),
            owners: first_owners,
            filter: None,
        });
        cache.insert(CachedRationalLinearForm4Filter {
            fingerprint: RationalLinearForm4FilterCache::fingerprint(second_key),
            owners: second_owners,
            filter: None,
        });

        assert!(matches!(cache.find(first_key), Some(None)));
        assert!(matches!(cache.find(second_key), Some(None)));
        assert_eq!(cache.entries.len(), 2);

        let mut grown_keys = Vec::new();
        for value in 30_000_i64..30_512 {
            let owners = std::array::from_fn(|offset| Rational::new(value + offset as i64));
            let key = owners.each_ref().map(|owner| owner.storage_identity());
            cache.insert(CachedRationalLinearForm4Filter {
                fingerprint: RationalLinearForm4FilterCache::fingerprint(key),
                owners,
                filter: None,
            });
            grown_keys.push(key);
        }
        assert!(cache.slots.len() > INITIAL_RATIONAL_LINEAR_FORM4_FILTER_SLOT_CAPACITY);
        assert!(
            grown_keys
                .into_iter()
                .all(|key| matches!(cache.find(key), Some(None)))
        );
    }

    /// Insert one plane beyond the entry limit and check that only the latest key survives
    /// in the retained maximum slot table.
    #[test]
    fn linear_form_filter_cache_clears_at_bounded_capacity() {
        let mut cache = RationalLinearForm4FilterCache::default();
        let mut first_key = None;
        for value in 0..=RATIONAL_LINEAR_FORM4_FILTER_CACHE_CAPACITY {
            let base = i64::try_from(value).unwrap() * 4;
            let owners = std::array::from_fn(|offset| Rational::new(base + offset as i64));
            let key = owners.each_ref().map(|owner| owner.storage_identity());
            first_key.get_or_insert(key);
            cache.insert(CachedRationalLinearForm4Filter {
                fingerprint: RationalLinearForm4FilterCache::fingerprint(key),
                owners,
                filter: None,
            });
        }

        assert_eq!(cache.entries.len(), 1);
        let retained_key = cache.entries[0]
            .owners
            .each_ref()
            .map(|owner| owner.storage_identity());
        assert!(cache.find(first_key.unwrap()).is_none());
        assert!(matches!(cache.find(retained_key), Some(None)));
        assert_eq!(
            cache.slots.len(),
            RATIONAL_LINEAR_FORM4_FILTER_SLOT_CAPACITY
        );
    }

    /// Distinguish word-sized coefficients from a stored 2^128 coefficient when selecting
    /// crossing work.
    #[test]
    fn exact_crossing_schedule_uses_scalar_storage_cost_not_geometry_identity() {
        let word_plane =
            Plane::from_coefficients(Real::one(), Real::from(2), Real::zero(), Real::from(-3));
        let wide = Rational::new(2)
            .powi(128_i64.into())
            .expect("positive integer powers remain exact");
        let wide_plane = Plane::from_coefficients(
            Real::from(wide),
            Real::from(2),
            Real::zero(),
            Real::from(-3),
        );
        assert!(!rational_plane_exact_crossing_is_expensive(&word_plane));
        assert!(rational_plane_exact_crossing_is_expensive(&wide_plane));
    }

    /// Check a retained affine query against the x = 2 and y = 4 planes and compare both
    /// decisions with fresh preparation.
    #[test]
    fn point_query_matches_direct_exact_classification() {
        let point = point(Real::from(2), Real::from(3), Real::from(5));
        let query = Point3PredicateQuery::new(&point);
        let planes = [
            Plane::from_coefficients(Real::one(), Real::zero(), Real::zero(), Real::from(-2)),
            Plane::from_coefficients(Real::zero(), Real::one(), Real::zero(), Real::from(-4)),
        ];

        assert_eq!(
            query
                .classify(
                    &crate::test_support::approximate_decisions(),
                    &point,
                    &planes[0],
                )
                .unwrap(),
            Classification::On
        );
        assert_eq!(
            query
                .classify(
                    &crate::test_support::approximate_decisions(),
                    &point,
                    &planes[1],
                )
                .unwrap(),
            Classification::Negative
        );
        for plane in &planes {
            assert_eq!(
                query.classify(&crate::test_support::approximate_decisions(), &point, plane,),
                classify_point_decision(
                    &crate::test_support::approximate_decisions(),
                    &point,
                    plane,
                )
            );
        }
    }

    /// Use one cached plane for points on both sides and on the plane, keeping certified
    /// receipts under both policies.
    #[test]
    fn point_plane_predicate_reuses_one_complete_plane_schedule() {
        let plane =
            Plane::from_coefficients(Real::from(3), Real::from(-2), Real::one(), Real::from(-7));
        let points = [
            point(Real::zero(), Real::zero(), Real::zero()),
            point(Real::from(3), Real::one(), Real::zero()),
            point(Real::from(4), Real::zero(), Real::zero()),
        ];

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let predicate = PointPlanePredicate::new(&decisions, &plane);
            assert!(predicate.rational_filter().is_some());
            assert_eq!(
                points
                    .each_ref()
                    .map(|point| predicate.classify(&decisions, point, None).unwrap()),
                [
                    Classification::Negative,
                    Classification::On,
                    Classification::Positive,
                ]
            );
            assert_eq!(
                decisions
                    .rational_linear_form4_filters
                    .borrow()
                    .entries
                    .len(),
                1
            );
            assert_eq!(
                decisions.certainty(),
                crate::context::MeshCertainty::Certified
            );
        }
    }

    /// Classify cancellation and a positive residual for coefficients scaled by the fourth
    /// power of one plus 2^-2048. Require certification under both policies.
    #[test]
    fn wide_dyadic_point_plane_sign_uses_complete_exact_path_under_both_policies() {
        let denominator = Rational::new(2)
            .powi(2048_i64.into())
            .expect("fixture exponent is positive");
        let scale = (&denominator + Rational::one()) / &denominator;
        let scale_squared = &scale * &scale;
        let coefficient_scale = &scale_squared * &scale_squared;
        let plane = Plane::from_coefficients(
            Real::from(coefficient_scale.clone()),
            Real::from(-coefficient_scale.clone()),
            Real::zero(),
            Real::zero(),
        );
        let on_plane = point(
            Real::from(scale.clone()),
            Real::from(scale.clone()),
            Real::zero(),
        );
        let positive = point(
            Real::from(Rational::new(2) * &scale),
            Real::from(scale),
            Real::zero(),
        );

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            assert_eq!(
                Point3PredicateQuery::new(&on_plane)
                    .classify(&decisions, &on_plane, &plane)
                    .unwrap(),
                Classification::On
            );
            assert_eq!(
                Point3PredicateQuery::new(&positive)
                    .classify(&decisions, &positive, &plane)
                    .unwrap(),
                Classification::Positive
            );
            assert_eq!(
                decisions.certainty(),
                crate::context::MeshCertainty::Certified
            );
        }
    }

    /// Check the positive sign of π − 3 with fresh and retained point queries when the
    /// normal lacks a rational view.
    #[test]
    fn symbolic_coefficients_preserve_general_exact_fallback() {
        let point = point(Real::one(), Real::zero(), Real::zero());
        let plane =
            Plane::from_coefficients(Real::pi(), Real::zero(), Real::zero(), Real::from(-3));

        assert_eq!(
            classify_point_decision(
                &crate::test_support::approximate_decisions(),
                &point,
                &plane,
            )
            .unwrap(),
            Classification::Positive
        );
        assert_eq!(
            Point3PredicateQuery::new(&point)
                .classify(
                    &crate::test_support::approximate_decisions(),
                    &point,
                    &plane,
                )
                .unwrap(),
            Classification::Positive
        );
    }

    /// Check that a weight of three multiplies the offset so the homogeneous form 6 − 2w
    /// vanishes.
    #[test]
    fn exact_form_dispatch_respects_homogeneous_weight() {
        let plane =
            Plane::from_coefficients(Real::one(), Real::zero(), Real::zero(), Real::from(-2));
        let point =
            HomogeneousPoint3::new(Real::from(6), Real::zero(), Real::zero(), Real::from(3));
        assert_eq!(
            classify_homogeneous_plane_form_decision(
                &crate::test_support::approximate_decisions(),
                &point,
                &plane,
            )
            .unwrap(),
            Classification::On
        );
    }

    /// Defer an unresolved coordinate until the remaining coordinates have
    /// had a chance to disprove equality. A consumed terminal stays recorded
    /// even if a later rational coordinate decides the result.
    #[test]
    fn coordinate_equality_distinguishes_undecided_from_a_later_mismatch() {
        use crate::context::MeshCertainty::{Approximate512Consumed, Certified};
        let hidden = crate::test_uncertainty::terminal_zero(Real::zero());
        let zero = Real::zero();
        let one = Real::one();
        let left = [&hidden, &zero, &zero];
        let strict = DecisionContext::new(&MeshContext::new(hyperlimit::PredicatePolicy::STRICT));
        assert_eq!(
            coordinates3_equal(&strict, left, [&zero; 3]),
            Err(HypermeshError::PredicateUndecided {
                predicate: "3D coordinate equality",
                refinement: Some(hyperlimit::PredicateRefinement {
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided,
                })
            })
        );
        assert_eq!(
            coordinates3_equal(&strict, left, [&zero, &zero, &one]),
            Ok(false)
        );
        assert_eq!(strict.certainty(), Certified);
        for (z, expected) in [(&zero, true), (&one, false)] {
            let decisions = crate::test_support::approximate_decisions();
            assert_eq!(
                coordinates3_equal(&decisions, left, [&zero, &zero, z]),
                Ok(expected)
            );
            assert_eq!(decisions.certainty(), Approximate512Consumed);
        }
    }

    /// A speculative strict classification can decline without qualifying
    /// the enclosing receipt. A subsequent required decision on the same
    /// point records the permitted terminal.
    #[test]
    fn strict_plane_probe_leaves_the_terminal_to_the_required_decision() {
        let decisions = crate::test_support::approximate_decisions();
        let hidden = crate::test_uncertainty::terminal_zero(Real::zero());
        let point = point(hidden, Real::one(), Real::zero());
        let plane = Plane::axis_aligned(0, Real::zero());
        let predicate = PointPlanePredicate::new(&decisions, &plane);
        assert_eq!(predicate.probe_strict(&decisions, &point, None), None);
        assert_eq!(
            decisions.certainty(),
            crate::context::MeshCertainty::Certified
        );
        assert_eq!(
            predicate.classify(&decisions, &point, None),
            Ok(Classification::On)
        );
        assert_eq!(
            decisions.certainty(),
            crate::context::MeshCertainty::Approximate512Consumed
        );
    }

    /// A zero weight removes the offset term. The raw form also evaluates
    /// the null tuple without admitting it as a projective point.
    #[test]
    fn raw_homogeneous_form_keeps_zero_weight_semantics() {
        let plane =
            Plane::from_coefficients(Real::one(), Real::zero(), Real::zero(), Real::from(-7));
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            for (x, expected) in [
                (-1, Classification::Negative),
                (0, Classification::On),
                (1, Classification::Positive),
            ] {
                let point =
                    HomogeneousPoint3::new(Real::from(x), Real::zero(), Real::zero(), Real::zero());
                let outcome = classify_homogeneous_plane_form(&context, &point, &plane).unwrap();
                assert_eq!(outcome.value, expected);
                assert_eq!(outcome.certainty, crate::context::MeshCertainty::Certified);
            }
        }
    }

    /// Verify strict order and equality on stored integer rationals under the permissive
    /// policy.
    #[test]
    fn exact_real_comparison_matches_rational_ordering() {
        assert_eq!(
            compare_real_decision(
                &crate::test_support::approximate_decisions(),
                &Real::from(-3),
                &Real::from(2),
            )
            .unwrap(),
            Ordering::Less,
        );
        assert_eq!(
            compare_real_decision(
                &crate::test_support::approximate_decisions(),
                &Real::from(5),
                &Real::from(5),
            )
            .unwrap(),
            Ordering::Equal,
        );
    }

    /// Exercise symbolic order, identity, both signs of π and exact zero in the bounded
    /// campaign configuration.
    #[cfg(feature = "fuzz-bounded-campaign")]
    #[test]
    fn fuzz_campaign_uses_central_symbolic_comparison_and_zero_classification() {
        assert_eq!(
            compare_real_decision(
                &crate::test_support::approximate_decisions(),
                &Real::e(),
                &Real::pi(),
            )
            .unwrap(),
            Ordering::Less,
        );
        assert_eq!(
            compare_real_decision(
                &crate::test_support::approximate_decisions(),
                &Real::pi(),
                &Real::pi(),
            )
            .unwrap(),
            Ordering::Equal,
        );
        assert_eq!(
            classify_real(&crate::test_support::approximate_decisions(), &Real::pi()).unwrap(),
            Classification::Positive,
        );
        assert_eq!(
            classify_real(&crate::test_support::approximate_decisions(), &-Real::pi()).unwrap(),
            Classification::Negative,
        );
        assert_eq!(
            classify_real(&crate::test_support::approximate_decisions(), &Real::zero()).unwrap(),
            Classification::On,
        );
    }
}
