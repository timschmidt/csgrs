//! Plane classification helpers.
//!
//! Explicit planes use `normal . point + offset`; oriented point triples use
//! the sign convention of the 3D orientation determinant. Retained filters
//! accelerate those same expressions without changing their meaning. A chosen
//! policy governs unresolved signs, not plane validity or a total work budget.
//!
//! Box reports rely on the outer decision for classification certainty.
//! Triangle reports keep every vertex receipt and the aggregate outcome.
//! Report validation checks consistency or replay under the supplied
//! policy. Source fidelity and plane validity require separate evidence.

use crate::predicate::PredicatePolicy;
use crate::predicates::decision::{
    DecisionTrace, ReplayFailure, decided, finish_replay, max_certainty, max_stage,
};
use core::cmp::Ordering;

use hyperreal::{
    AffineDet3ExactWordFilter, AffineDet3Filter, LinearForm3Filter, Rational,
    RationalLinearForm4Filter, RationalLinearForm4Query, Real, RealExactSetFacts, RealSign,
    ZeroKnowledge,
};

use crate::SymbolicDependencyMask;
use crate::classify::{PlaneAabbRelation, PlaneSegmentRelation, PlaneSide, PlaneTriangleRelation};
use crate::geometry::Point3;
use crate::predicate::{Certainty, Escalation, PredicateOutcome, RefinementNeed, Sign};
use crate::predicates::order::compare_reals_with_policy;
use crate::predicates::orient::orient3d_with_policy;
use crate::real::{add_ref, mul_ref, positive_difference, sub_ref};
use crate::resolve::{
    map_outcome, resolve_real_sign, resolve_real_sign_direct, signed_term_filter,
};

/// Plane represented by `normal . point + offset = 0`.
///
/// Coefficients remain exact and need not form a unit normal. No constructor
/// check excludes a zero normal: then the expression is constant and does not
/// define an ordinary oriented plane. Classifiers evaluate that expression
/// without diagnosing the degenerate carrier. Public mutation invalidates any
/// previously derived facts or filters unless their transport is proved.
/// Derived equality compares stored scalar representations, not geometric
/// equivalence under a common nonzero coefficient scale.
#[derive(Clone, Debug, PartialEq)]
pub struct Plane3 {
    /// Plane normal vector.
    pub normal: Point3,
    /// Constant offset in `normal . point + offset = 0`.
    pub offset: Real,
}

/// Cheap structural facts for a [`Plane3`].
///
/// The facts are conservative scheduling metadata for repeated point-plane
/// classification. They record exact-set and sparse-support signals for the
/// coefficients of `normal . point + offset = 0`, but they do not decide which
/// side a query point lies on. Object structure remains at the geometry layer,
/// while certified predicates decide topology. Sparse coefficient support
/// carries the same structure into linear-form scheduling.
///
/// This Copy snapshot has public fields and no source identity or validation.
/// Query methods trust it; rebuild after changing coefficients. Masks produced
/// by [`Plane3::structural_facts`] use only their low four bits.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Plane3Facts {
    /// Exact-rational representation facts for normal coordinates plus offset.
    pub coefficient_exact: RealExactSetFacts,
    /// Union of scalar symbolic dependency families for normal coordinates plus offset.
    ///
    /// Plane evidence can carry this scheduling fact next to exact-set
    /// and sparse coefficient facts without inspecting `Real` internals. It is
    /// not a side classification certificate; point-plane sidedness still comes
    /// from exact sign resolution.
    pub coefficient_symbolic_dependencies: SymbolicDependencyMask,
    /// Structural facts for the normal vector.
    pub normal: crate::geometry::Point3Facts,
    /// Bit mask of coefficients known to be exactly zero.
    ///
    /// Bits 0, 1, and 2 correspond to `normal.x`, `normal.y`, and `normal.z`;
    /// bit 3 corresponds to `offset`.
    pub coefficient_zero_mask: u8,
    /// Bit mask of coefficients known to be nonzero.
    pub coefficient_nonzero_mask: u8,
    /// Bit mask of coefficients whose zero status is unknown.
    pub coefficient_unknown_zero_mask: u8,
}

/// Inconsistency detected in a plane/box report under the chosen policy.
/// The enclosing predicate outcome carries the qualification of this
/// diagnosis or the refinement request that prevented validation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PlaneAabbReportValidationError {
    /// Support corners must be present exactly when all axis orders are proved.
    SupportMismatch,
    /// The lower expression exceeds the upper expression.
    ExtremumOrderMismatch,
    /// A stored sign differs from the recomputed sign.
    ExtremumSignMismatch,
    /// The retained extrema signs derive a different coarse relation.
    RelationMismatch,
    /// A decided source replay differs in at least one stored field.
    SourceReplayMismatch,
}

/// Coarse vertex-side relation between a query triangle and an oriented plane.
///
/// Read the enclosing predicate receipt for qualification. A side
/// classification does not establish plane nondegeneracy.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TrianglePlaneRelation {
    /// Every query vertex is strictly above the oriented plane.
    StrictlyAbove,
    /// Every query vertex is strictly below the oriented plane.
    StrictlyBelow,
    /// Every query vertex is on the plane.
    Coplanar,
    /// Query vertices occur on both sides, or on one side plus the plane.
    Straddling,
}

/// Structural inconsistency in a retained triangle/plane report.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TrianglePlaneReportValidationError {
    /// The retained vertex sides do not derive the retained relation.
    RelationMismatch,
    /// Recomputed relation/side fields differ, or supplied source indices are out of range.
    SourceReplayMismatch,
}

/// Report-bearing triangle/plane classification with retained side facts.
///
/// Every vertex keeps its own decision or refinement need. The relation
/// joins the three receipts or reports the first unresolved vertex.
/// Structural validation accepts consistent unresolved records. Only
/// certified decisions can establish a geometric relation.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TrianglePlaneReport {
    /// Coarse relation with the weakest certainty and highest consumed stage.
    pub relation: PredicateOutcome<TrianglePlaneRelation>,
    /// Three orientation results in query order, including later results
    /// when an earlier vertex was undecided.
    pub vertex_sides: [PredicateOutcome<PlaneSide>; 3],
}

impl TrianglePlaneReport {
    /// Validate that retained vertex side facts imply the reported relation.
    ///
    /// Checks the relation truth table only, without source geometry or predicate
    /// replay. The aggregate qualification and first refusal must also match.
    pub fn validate(&self) -> Result<(), TrianglePlaneReportValidationError> {
        if triangle_plane_relation_from_sides(self.vertex_sides) == self.relation {
            Ok(())
        } else {
            Err(TrianglePlaneReportValidationError::RelationMismatch)
        }
    }

    /// Compare a structurally checked report with freshly classified sides.
    /// Both relations are derived from the three decisions, including the
    /// first refusal. A proof cache hit may change a certified stage.
    fn compare_replay(&self, replay: Self) -> Result<(), TrianglePlaneReportValidationError> {
        for (stored, fresh) in self.vertex_sides.into_iter().zip(replay.vertex_sides) {
            if stored == fresh {
                continue;
            }
            match (stored, fresh) {
                (
                    PredicateOutcome::Decided {
                        value: a,
                        certainty: ca,
                        stage: sa,
                    },
                    PredicateOutcome::Decided {
                        value: b,
                        certainty: cb,
                        stage: sb,
                    },
                ) if a == b
                    && ca == cb
                    && PredicatePolicy::STRICT.accepts(ca)
                    && sa != Escalation::Undecided
                    && sb != Escalation::Undecided => {}
                _ => return Err(TrianglePlaneReportValidationError::SourceReplayMismatch),
            }
        }
        Ok(())
    }

    /// Validate this record by recomputing the three ordered vertex sides.
    ///
    /// Match side labels and certainty. Certified dispatch stages can differ.
    /// Terminal decisions and unresolved requests must agree in full. A
    /// matching refusal checks the record only. It establishes no geometric
    /// relation. Keep the original receipts for the classification history.
    /// Replay proves neither plane nondegeneracy nor unique source identity.
    pub fn validate_against_triangles(
        &self,
        plane: [&Point3; 3],
        query: [&Point3; 3],
        policy: PredicatePolicy,
    ) -> Result<(), TrianglePlaneReportValidationError> {
        self.validate()?;
        let replay = classify_triangle_against_oriented_plane_with_policy(plane, query, policy);
        self.compare_replay(replay)
    }

    /// Validate this report against indexed source triangles.
    ///
    /// Checks structural consistency first, then bounds of all six indices,
    /// then the same decision comparison as [Self::validate_against_triangles].
    /// Out-of-range indices map to SourceReplayMismatch. Repeated indices
    /// and degenerate faces are allowed. Matching Unknown records can pass.
    pub fn validate_against_sources(
        &self,
        points: &[Point3],
        face: [usize; 3],
        query: [usize; 3],
        policy: PredicatePolicy,
    ) -> Result<(), TrianglePlaneReportValidationError> {
        self.validate()?;
        if !triangle_indices_in_range(points, face) || !triangle_indices_in_range(points, query) {
            return Err(TrianglePlaneReportValidationError::SourceReplayMismatch);
        }
        let replay = classify_triangle_against_oriented_plane_with_policy(
            [&points[face[0]], &points[face[1]], &points[face[2]]],
            [&points[query[0]], &points[query[1]], &points[query[2]]],
            policy,
        );
        self.compare_replay(replay)
    }
}

/// Report-bearing closed AABB/oriented-plane classification.
///
/// The extrema are exact expressions over the closed box, including
/// when an approximate term comparison cannot select the support
/// corners. Keep the enclosing [`PredicateOutcome`] for the certainty
/// of the classification. Public fields do not authenticate the source.
#[derive(Clone, Debug, PartialEq)]
pub struct PlaneAabbReport {
    /// Coarse relation between the closed box and plane.
    pub relation: PlaneAabbRelation,
    /// Minimizing and maximizing corners, in that order, when every
    /// axis choice was proved. A certified tie uses the inputs in order.
    pub support_points: Option<[Point3; 2]>,
    /// Exact minimum of the plane expression, without normalizing the normal.
    pub lower_value: Real,
    /// Exact maximum of the plane expression in the same units.
    pub upper_value: Real,
    /// Sign classification of [`Self::lower_value`], qualified by the outer outcome.
    pub lower_sign: Sign,
    /// Sign classification of [`Self::upper_value`], qualified by the outer outcome.
    pub upper_sign: Sign,
    /// Certified ordering of the first and second endpoint products
    /// per axis. A terminal choice leaves that entry absent.
    pub axis_term_orderings: [Option<Ordering>; 3],
}

impl PlaneAabbReport {
    /// Check corner availability, value order, signs and the derived relation.
    ///
    /// The receipt covers this check only. The points, term orders and
    /// evaluations require [`Self::validate_against_sources`] for replay.
    /// A refused comparison returns its original refinement need and stage.
    pub fn validate(
        &self,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<(), PlaneAabbReportValidationError>> {
        let mut trace = DecisionTrace::default();
        let result = self.check(policy, &mut trace);
        finish_replay(trace, result)
    }

    /// Accumulate the checks shared by local validation and source replay.
    /// Preserve the first inconsistency or unresolved comparison.
    fn check(
        &self,
        policy: PredicatePolicy,
        trace: &mut DecisionTrace,
    ) -> Result<(), ReplayFailure<PlaneAabbReportValidationError>> {
        use PlaneAabbReportValidationError as Error;
        if self.support_points.is_some() != self.axis_term_orderings.iter().all(Option::is_some) {
            return Err(ReplayFailure::Invalid(Error::SupportMismatch));
        }
        let order = compare_reals_with_policy(&self.lower_value, &self.upper_value, policy);
        if decided(order, trace)? == Ordering::Greater {
            return Err(ReplayFailure::Invalid(Error::ExtremumOrderMismatch));
        }
        for (value, sign) in [
            (&self.lower_value, self.lower_sign),
            (&self.upper_value, self.upper_sign),
        ] {
            let actual = resolve_real_sign_direct(value, policy, RefinementNeed::RealRefinement);
            if decided(actual, trace)? != sign {
                return Err(ReplayFailure::Invalid(Error::ExtremumSignMismatch));
            }
        }
        if plane_aabb_relation_from_extrema(self.lower_sign, self.upper_sign) != self.relation {
            return Err(ReplayFailure::Invalid(Error::RelationMismatch));
        }
        Ok(())
    }

    /// Run the local checks, then compare all fields with a fresh report.
    /// The receipt combines both steps. A policy refusal remains unknown.
    /// A change in expression structure, available witnesses or tie order
    /// can fail replay even for geometrically equivalent inputs.
    pub fn validate_against_sources(
        &self,
        plane: &Plane3,
        min: &Point3,
        max: &Point3,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<(), PlaneAabbReportValidationError>> {
        let mut trace = DecisionTrace::default();
        let result = self.check(policy, &mut trace).and_then(|()| {
            let replay = classify_plane_aabb3_report_with_policy(plane, min, max, policy);
            if &decided(replay, &mut trace)? == self {
                Ok(())
            } else {
                Err(ReplayFailure::Invalid(
                    PlaneAabbReportValidationError::SourceReplayMismatch,
                ))
            }
        });
        finish_replay(trace, result)
    }
}

impl Plane3Facts {
    /// Counts coefficients known to be exactly zero.
    pub fn coefficient_zero_count(self) -> u32 {
        self.coefficient_zero_mask.count_ones()
    }

    /// Counts coefficients known to be nonzero.
    pub fn coefficient_nonzero_count(self) -> u32 {
        self.coefficient_nonzero_mask.count_ones()
    }

    /// Counts coefficients with unknown zero status.
    pub fn coefficient_unknown_zero_count(self) -> u32 {
        self.coefficient_unknown_zero_mask.count_ones()
    }

    /// Returns whether the plane normal is structurally known to be zero.
    ///
    /// A zero normal is usually invalid domain geometry for oriented topology,
    /// but this fact remains advisory: callers must decide domain policy above
    /// the predicate layer.
    /// False is absence of this proof, not proof that the normal is nonzero.
    pub fn normal_known_zero(self) -> bool {
        self.normal.known_zero
    }

    /// Returns whether the normal has known zero or one-hot support.
    /// Zero normals qualify as sparse; this is not an oriented-plane validity test.
    pub fn normal_has_sparse_support(self) -> bool {
        self.normal.has_sparse_support()
    }

    /// Returns whether all coefficients share one exact denominator.
    pub fn has_shared_denominator_schedule(self) -> bool {
        self.coefficient_exact.has_shared_denominator_schedule()
    }

    /// Returns whether all coefficients are exact dyadics.
    pub fn has_dyadic_schedule(self) -> bool {
        self.coefficient_exact.has_dyadic_schedule()
    }
}

impl Plane3 {
    /// Construct a plane from a normal vector and offset.
    /// Stores coefficients unchanged, without normalizing or validating the normal.
    pub const fn new(normal: Point3, offset: Real) -> Self {
        Self { normal, offset }
    }

    /// Return structural facts for this plane's coefficients.
    /// The snapshot does not retain coefficient identity and is not updated by later mutation.
    pub fn structural_facts(&self) -> Plane3Facts {
        plane3_facts(self)
    }
}

/// Reusable exact-predicate evidence for a fixed explicit plane.
///
/// The borrow binds facts and both linear-form filters to the same
/// coefficients. Prepare new evidence after changing the plane.
/// An unavailable filter leaves the other decision paths available.
///
/// ```compile_fail,E0506
/// use hyperlimit::{Plane3, Point3, Real, plane3_evidence};
/// let mut plane = Plane3::new(Point3::new(1.into(), 0.into(), 0.into()), Real::zero());
/// let evidence = plane3_evidence(&plane);
/// plane.normal.x = Real::from(-1);
/// let _ = evidence.facts();
/// ```
#[derive(Clone, Copy, Debug)]
pub struct Plane3Evidence<'a> {
    /// Immutable source shared by the prepared filters and scalar fallback.
    plane: &'a Plane3,
    /// Structural coefficient snapshot used to select exact expression schedules.
    facts: Plane3Facts,
    /// Optional certified floating linear-form filter for eligible exact-dyadic coefficients.
    filter: Option<LinearForm3Filter>,
    /// Optional certified floating filter with rational conversion-error bounds.
    rational_filter: Option<RationalLinearForm4Filter>,
}

impl Plane3Evidence<'_> {
    /// Return structural facts for the source plane.
    pub const fn facts(&self) -> Plane3Facts {
        self.facts
    }
}

/// Derive reusable exact-predicate evidence for an explicit plane.
/// Prepares dyadic and rational filters before collecting structural facts;
/// neither filter availability nor the facts validate a nonzero normal.
pub fn plane3_evidence(plane: &Plane3) -> Plane3Evidence<'_> {
    crate::trace_dispatch!("hyperlimit", "plane3_evidence", "derive");
    let coefficients = [
        &plane.normal.x,
        &plane.normal.y,
        &plane.normal.z,
        &plane.offset,
    ];
    let filter = LinearForm3Filter::from_reals(coefficients);
    let rational_filter = RationalLinearForm4Filter::from_reals(coefficients);
    Plane3Evidence {
        plane,
        facts: plane.structural_facts(),
        filter,
        rational_filter,
    }
}

/// Classify a point using retained explicit-plane evidence and a policy.
///
/// Uses the borrowed plane for every path. Tries the retained
/// dyadic filter, then the exact rational path with its optional retained filter, then the generic Real path
/// with trusted facts. Successful filters remain certified under either policy;
/// only subsequent unresolved sign work may consume an approximate terminal.
#[inline]
pub fn classify_point_plane_with_evidence_and_policy(
    point: &Point3,
    evidence: &Plane3Evidence<'_>,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneSide> {
    let plane = evidence.plane;
    if let Some(sign) = evidence
        .filter
        .and_then(|filter| filter.sign([&point.x, &point.y, &point.z]))
    {
        crate::trace_dispatch!(
            "hyperlimit",
            "classify_point_plane",
            "evidence-certified-linear-form3-filter"
        );
        return PredicateOutcome::decided(
            PlaneSide::from(crate::real::map_real_sign(sign)),
            Certainty::Exact,
            Escalation::Exact,
        );
    }
    if let Some(outcome) =
        classify_exact_rational_point_plane(point, plane, evidence.rational_filter)
    {
        return outcome;
    }
    classify_point_plane_with_facts(point, plane, evidence.facts, policy)
}

/// Reusable exact-predicate evidence for a fixed oriented triangle plane.
///
/// This reduces the oriented plane through `a`, `b`, and `c` once into an exact
/// explicit plane. Repeated point queries can then share the same retained
/// point-plane evidence instead of rebuilding the `orient3d` determinant.
/// Unlike [`Plane3Evidence`], it owns the derived plane and offers only shared
/// access to it. It does not retain the original points or verify their affine
/// independence. The plane normal is `-(b-a) x (c-a)`, matching `orient3d` here.
#[derive(Clone, Debug)]
pub struct OrientedPlane3Evidence {
    /// Certified floating determinant filter for eligible exact-dyadic source triples.
    filter: Option<AffineDet3Filter>,
    /// Checked i128 homogeneous-plane fallback, prepared only when the dyadic filter is unavailable.
    exact_word_filter: Option<Box<AffineDet3ExactWordFilter>>,
    /// Exact explicit coefficients with the orientation determinant's sign convention.
    plane: Plane3,
    /// Snapshot derived from the owned plane, reused for expression scheduling.
    facts: Plane3Facts,
}

impl OrientedPlane3Evidence {
    /// Return the explicit plane built from the oriented point triple.
    /// This immutable view has the negative cross-product normal and is not normalized.
    pub fn plane(&self) -> &Plane3 {
        &self.plane
    }

    /// Return cached structural facts for the explicit plane coefficients.
    pub fn facts(&self) -> Plane3Facts {
        self.facts
    }
}

/// Derive reusable evidence for the oriented plane through `a`, `b`, and `c`.
///
/// Let `cross = (b-a) x (c-a)`. The owned plane is `(-cross, cross . a)`, so
/// `(a,b,c) = ((0,0,0),(1,0,0),(0,1,0))` classifies positive z as Below.
/// Collinear input is not rejected and may yield an all-zero expression.
/// Construction retains exact coefficients without a policy or normalizing division.
pub fn oriented_plane3_evidence(a: &Point3, b: &Point3, c: &Point3) -> OrientedPlane3Evidence {
    crate::trace_dispatch!("hyperlimit", "oriented_plane3_evidence", "derive");
    let abx = sub(&b.x, &a.x);
    let aby = sub(&b.y, &a.y);
    let abz = sub(&b.z, &a.z);
    let acx = sub(&c.x, &a.x);
    let acy = sub(&c.y, &a.y);
    let acz = sub(&c.z, &a.z);

    let cross_x = sub(&mul(&aby, &acz), &mul(&abz, &acy));
    let cross_y = sub(&mul(&abz, &acx), &mul(&abx, &acz));
    let cross_z = sub(&mul(&abx, &acy), &mul(&aby, &acx));

    let nx_ax = mul(&cross_x, &a.x);
    let ny_ay = mul(&cross_y, &a.y);
    let nz_az = mul(&cross_z, &a.z);
    let nxy_a = add(&nx_ax, &ny_ay);
    let dot_a = add(&nxy_a, &nz_az);
    let zero = sub(&a.x, &a.x);
    let nx = sub(&zero, &cross_x);
    let ny = sub(&zero, &cross_y);
    let nz = sub(&zero, &cross_z);

    let plane = Plane3::new(Point3::new(nx, ny, nz), dot_a);
    let facts = plane.structural_facts();
    let filter =
        AffineDet3Filter::from_reals([&a.x, &a.y, &a.z], [&b.x, &b.y, &b.z], [&c.x, &c.y, &c.z]);
    let exact_word_filter = if filter.is_none() {
        AffineDet3ExactWordFilter::from_reals(
            [&a.x, &a.y, &a.z],
            [&b.x, &b.y, &b.z],
            [&c.x, &c.y, &c.z],
        )
        .map(Box::new)
    } else {
        None
    };
    OrientedPlane3Evidence {
        filter,
        exact_word_filter,
        plane,
        facts,
    }
}

/// Classify a point using retained oriented-plane evidence and a policy.
/// Tries its dyadic determinant filter, then the optional checked-word filter,
/// falling back to its owned explicit plane and facts. Each declined filter
/// leaves the exact fallback available; no source triple is reconstructed.
#[inline]
pub fn classify_point_oriented_plane_with_evidence_and_policy(
    point: &Point3,
    evidence: &OrientedPlane3Evidence,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneSide> {
    if let Some(sign) = evidence
        .filter
        .and_then(|filter| filter.sign([&point.x, &point.y, &point.z]))
    {
        crate::trace_dispatch!(
            "hyperlimit",
            "oriented_plane3_evidence",
            "certified-real-det3-filter"
        );
        return PredicateOutcome::decided(
            PlaneSide::from(crate::real::map_real_sign(sign)),
            Certainty::Exact,
            Escalation::Exact,
        );
    }
    if evidence.exact_word_filter.is_some() {
        return classify_point_oriented_plane_exact_word(point, evidence, policy);
    }
    classify_point_plane_with_facts(point, &evidence.plane, evidence.facts, policy)
}

/// Try the retained checked-word determinant, then classify with the owned explicit plane.
/// Kept as a separate cold route; calling it without a word filter also reaches the fallback.
#[cold]
#[inline(never)]
fn classify_point_oriented_plane_exact_word(
    point: &Point3,
    evidence: &OrientedPlane3Evidence,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneSide> {
    if let Some(sign) = evidence
        .exact_word_filter
        .as_deref()
        .and_then(|filter| filter.sign([&point.x, &point.y, &point.z]))
    {
        crate::trace_dispatch!(
            "hyperlimit",
            "oriented_plane3_evidence",
            "exact-word-homogeneous-det3"
        );
        return PredicateOutcome::decided(
            PlaneSide::from(crate::real::map_real_sign(sign)),
            Certainty::Exact,
            Escalation::Exact,
        );
    }
    classify_point_plane_with_facts(point, &evidence.plane, evidence.facts, policy)
}

/// Enter generic point-plane classification with a trusted coefficient snapshot.
/// Facts must still match the plane, especially before the known-exact scalar path.
#[inline(always)]
fn classify_point_plane_with_facts(
    point: &Point3,
    plane: &Plane3,
    facts: Plane3Facts,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneSide> {
    classify_point_plane_real(point, plane, Some(facts), policy)
}

/// Classify a point relative to a plane with an explicit escalation policy.
///
/// Signs of `normal . point + offset` map to Below/On/Above. Tries a certified
/// dyadic filter, then a direct rational product sum, then the shared Real
/// pipeline. No normal-length or plane-validity check is performed. Approximate
/// On is qualified by the outcome and need not prove exact incidence.
pub fn classify_point_plane_with_policy(
    point: &Point3,
    plane: &Plane3,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneSide> {
    if let Some(sign) = Real::certified_linear_form3_sign(
        [
            &plane.normal.x,
            &plane.normal.y,
            &plane.normal.z,
            &plane.offset,
        ],
        [&point.x, &point.y, &point.z],
    ) {
        crate::trace_dispatch!(
            "hyperlimit",
            "classify_point_plane",
            "certified-linear-form3-filter"
        );
        return PredicateOutcome::decided(
            PlaneSide::from(crate::real::map_real_sign(sign)),
            Certainty::Exact,
            Escalation::Exact,
        );
    }
    if let Some(outcome) = classify_exact_rational_point_plane(point, plane, None) {
        return outcome;
    }
    classify_point_plane_real(point, plane, None, policy)
}

/// Decide an exposed-rational plane/query pair, using a retained filter before exact summation.
/// Requires all seven input scalars to expose rational references; otherwise
/// declines. A supplied filter must match the plane. Filter hits are Exact at
/// Filter stage, while complete rational product sums are Exact at Exact stage.
#[inline]
fn classify_exact_rational_point_plane(
    point: &Point3,
    plane: &Plane3,
    filter: Option<RationalLinearForm4Filter>,
) -> Option<PredicateOutcome<PlaneSide>> {
    let [Some(a), Some(b), Some(c), Some(d)] = [
        &plane.normal.x,
        &plane.normal.y,
        &plane.normal.z,
        &plane.offset,
    ]
    .map(Real::exact_rational_ref) else {
        return None;
    };
    let [Some(x), Some(y), Some(z)] = [&point.x, &point.y, &point.z].map(Real::exact_rational_ref)
    else {
        return None;
    };

    if let Some(sign) = filter.and_then(|filter| {
        RationalLinearForm4Query::from_affine_point3([x, y, z])
            .and_then(|query| filter.sign(&query))
    }) {
        crate::trace_dispatch!(
            "hyperlimit",
            "classify_point_plane",
            "evidence-rational-linear-form-filter"
        );
        return Some(PredicateOutcome::decided(
            PlaneSide::from(crate::real::map_real_sign(sign)),
            Certainty::Exact,
            Escalation::Filter,
        ));
    }

    let one = Rational::one();
    let sign =
        match Rational::signed_product_sum_ordering([true; 4], [[a, x], [b, y], [c, z], [d, &one]])
        {
            Ordering::Less => RealSign::Negative,
            Ordering::Equal => RealSign::Zero,
            Ordering::Greater => RealSign::Positive,
        };
    crate::trace_dispatch!(
        "hyperlimit",
        "classify_point_plane",
        "exact-rational-product-sum-sign"
    );
    Some(PredicateOutcome::decided(
        PlaneSide::from(crate::real::map_real_sign(sign)),
        Certainty::Exact,
        Escalation::Exact,
    ))
}

/// Classify a point/plane pair directly through the generic Real expression pipeline.
///
/// Use this internal route when the caller already knows the pair is ineligible
/// or when constructing a filter for a single comparison would cost more than
/// it saves. This skips both initial dyadic filtering and the separate direct
/// rational point-plane route of the public classifier. The generic sign
/// resolver still has its structural, exact-recognition and refinement stages.
#[inline(always)]
pub(crate) fn classify_point_plane_without_filter_with_policy(
    point: &Point3,
    plane: &Plane3,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneSide> {
    classify_point_plane_real(point, plane, None, policy)
}

/// Try a locally prepared dyadic plane filter before the generic Real expression route.
/// The filter must match the supplied plane; no retained rational filter is tried here.
#[inline(always)]
fn classify_point_plane_with_filter(
    filter: Option<LinearForm3Filter>,
    point: &Point3,
    plane: &Plane3,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneSide> {
    if let Some(sign) = filter.and_then(|filter| filter.sign([&point.x, &point.y, &point.z])) {
        crate::trace_dispatch!(
            "hyperlimit",
            "classify_point_plane",
            "local-certified-linear-form3-filter"
        );
        return PredicateOutcome::decided(
            PlaneSide::from(crate::real::map_real_sign(sign)),
            Certainty::Exact,
            Escalation::Exact,
        );
    }
    classify_point_plane_without_filter_with_policy(point, plane, policy)
}

/// Classify a closed segment relative to a plane with an explicit escalation
/// policy.
///
/// Queries start and then end through the generic point-plane route; an unknown
/// start prevents querying end. A decided relation joins both local certainty
/// and stage labels. Endpoint equality and plane nondegeneracy are not separately
/// validated, and no intersection coordinate is constructed.
pub fn classify_plane_segment_with_policy(
    plane: &Plane3,
    start: &Point3,
    end: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneSegmentRelation> {
    let start_outcome = classify_point_plane_without_filter_with_policy(start, plane, policy);
    let (start_side, start_certainty, start_stage) = match start_outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => (value, certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    };

    let end_outcome = classify_point_plane_without_filter_with_policy(end, plane, policy);
    let (end_side, end_certainty, end_stage) = match end_outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => (value, certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    };

    let relation = match (start_side, end_side) {
        (PlaneSide::Below, PlaneSide::Below) => PlaneSegmentRelation::Below,
        (PlaneSide::Above, PlaneSide::Above) => PlaneSegmentRelation::Above,
        (PlaneSide::On, PlaneSide::On) => PlaneSegmentRelation::Coplanar,
        (PlaneSide::On, _) | (_, PlaneSide::On) => PlaneSegmentRelation::EndpointTouch,
        (PlaneSide::Below, PlaneSide::Above) | (PlaneSide::Above, PlaneSide::Below) => {
            PlaneSegmentRelation::Crossing
        }
    };
    PredicateOutcome::decided(
        relation,
        max_certainty(start_certainty, end_certainty),
        max_stage(start_stage, end_stage),
    )
}

/// Classify a triangle relative to a plane with an explicit escalation policy.
///
/// Prepares one dyadic filter, then eagerly classifies all three vertices in
/// a/b/c order before examining their outcomes. The first Unknown in that array
/// is returned; a decided result joins all three certainty/stage labels. This
/// classifies vertex sides without proving nonzero triangle area or plane validity.
pub fn classify_plane_triangle_with_policy(
    plane: &Plane3,
    a: &Point3,
    b: &Point3,
    c: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneTriangleRelation> {
    let filter = LinearForm3Filter::from_reals([
        &plane.normal.x,
        &plane.normal.y,
        &plane.normal.z,
        &plane.offset,
    ]);
    let outcomes = [
        classify_point_plane_with_filter(filter, a, plane, policy),
        classify_point_plane_with_filter(filter, b, plane, policy),
        classify_point_plane_with_filter(filter, c, plane, policy),
    ];
    let mut trace = DecisionTrace::default();
    let mut sides = [PlaneSide::On; 3];
    for (side, outcome) in sides.iter_mut().zip(outcomes) {
        match decided(outcome, &mut trace) {
            Ok(value) => *side = value,
            Err(unknown) => return unknown.into_outcome(),
        }
    }
    PredicateOutcome::decided(sides.into(), trace.certainty, trace.stage)
}

/// Classify a query triangle against an oriented plane triangle with an
/// explicit predicate policy and retained per-vertex side facts.
///
/// Evaluates all three orientations in order, retaining even the results
/// after an unresolved vertex. The defining triple may be collinear.
pub fn classify_triangle_against_oriented_plane_with_policy(
    plane: [&Point3; 3],
    query: [&Point3; 3],
    policy: PredicatePolicy,
) -> TrianglePlaneReport {
    let vertex_sides = query.map(|point| {
        map_outcome(
            orient3d_with_policy(plane[0], plane[1], plane[2], point, policy),
            PlaneSide::from,
        )
    });
    TrianglePlaneReport {
        relation: triangle_plane_relation_from_sides(vertex_sides),
        vertex_sides,
    }
}

/// Combine three side decisions in vertex order, preserving the first
/// refusal even if the other sides differ. Equal labels give a strict
/// side or coplanarity. All other complete triples straddle or touch.
pub fn triangle_plane_relation_from_sides(
    sides: [PredicateOutcome<PlaneSide>; 3],
) -> PredicateOutcome<TrianglePlaneRelation> {
    let mut trace = DecisionTrace::default();
    let mut labels = [PlaneSide::On; 3];
    for (label, side) in labels.iter_mut().zip(sides) {
        match decided(side, &mut trace) {
            Ok(value) => *label = value,
            Err(unknown) => return unknown.into_outcome(),
        }
    }
    use PlaneSide::{Above, Below, On};
    let relation = match labels {
        [Above, Above, Above] => TrianglePlaneRelation::StrictlyAbove,
        [Below, Below, Below] => TrianglePlaneRelation::StrictlyBelow,
        [On, On, On] => TrianglePlaneRelation::Coplanar,
        _ => TrianglePlaneRelation::Straddling,
    };
    PredicateOutcome::decided(relation, trace.certainty, trace.stage)
}

/// Check only index bounds; repeated indices and degenerate geometry remain allowed.
fn triangle_indices_in_range(points: &[Point3], indices: [usize; 3]) -> bool {
    indices.iter().all(|&index| index < points.len())
}

/// Classify a closed 3D AABB relative to a plane with an explicit escalation
/// policy.
///
/// Builds the full report and retains the relation with the aggregate
/// certainty and stage. Each axis accepts either endpoint order and
/// zero width. A zero normal evaluates a constant expression.
pub fn classify_plane_aabb3_with_policy(
    plane: &Plane3,
    min: &Point3,
    max: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneAabbRelation> {
    match classify_plane_aabb3_report_with_policy(plane, min, max, policy) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(value.relation, certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Policy-controlled report-bearing AABB/plane classifier.
///
/// Compare endpoint products in x/y/z order. A certified tie uses
/// the first endpoint for the lower corner and the second for the upper.
/// For an approximate comparison of products `a` and `b`, subtract
/// `max(a-b, 0)` from `a` and add it to `b`. This preserves both exact
/// extrema without claiming a corner. At most three absolute values
/// enter the correction. The policy does not bound total scalar work.
///
/// Resolve the upper sign before the lower. Every consumed decision
/// qualifies the report. Approximate signs can miss a strict separation.
/// A refusal stops the query without publishing a partial report.
pub fn classify_plane_aabb3_report_with_policy(
    plane: &Plane3,
    min: &Point3,
    max: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneAabbReport> {
    crate::trace_dispatch!("hyperlimit", "classify_plane_aabb3", "term-interval");
    let axis_normals = [&plane.normal.x, &plane.normal.y, &plane.normal.z];
    let box_min = [&min.x, &min.y, &min.z];
    let box_max = [&max.x, &max.y, &max.z];
    let mut lower_coords = box_min;
    let mut upper_coords = box_max;
    let mut axis_term_orderings = [None; 3];
    let mut correction: Option<Real> = None;
    let mut certainty = Certainty::Exact;
    let mut stage = Escalation::Structural;

    for axis in 0..3 {
        let min_term = mul(axis_normals[axis], box_min[axis]);
        let max_term = mul(axis_normals[axis], box_max[axis]);
        let (ordering, strength) = match compare_reals_with_policy(&min_term, &max_term, policy) {
            PredicateOutcome::Decided {
                value,
                certainty: strength,
                stage: child_stage,
            } => {
                absorb_trace(&mut certainty, &mut stage, strength, child_stage);
                (value, strength)
            }
            PredicateOutcome::Unknown { needed, stage } => {
                return PredicateOutcome::unknown(needed, stage);
            }
        };
        if strength == Certainty::Approximate {
            let excess = positive_difference(&min_term, &max_term);
            correction = Some(match correction {
                Some(sum) => add(&sum, &excess),
                None => excess,
            });
        } else {
            axis_term_orderings[axis] = Some(ordering);
            if ordering == Ordering::Greater {
                lower_coords[axis] = box_max[axis];
                upper_coords[axis] = box_min[axis];
            }
        }
    }

    let facts = plane.structural_facts();
    let upper_value = point_plane_expression_from_coords(
        upper_coords,
        plane,
        Some(facts),
        "classify_plane_aabb3",
    );

    let upper_value = match &correction {
        Some(excess) => add(&upper_value, excess),
        None => upper_value,
    };
    let upper_sign =
        match resolve_real_sign_direct(&upper_value, policy, RefinementNeed::RealRefinement) {
            PredicateOutcome::Decided {
                value,
                certainty: value_certainty,
                stage: value_stage,
            } => {
                absorb_trace(&mut certainty, &mut stage, value_certainty, value_stage);
                value
            }
            PredicateOutcome::Unknown { needed, stage } => {
                return PredicateOutcome::unknown(needed, stage);
            }
        };
    let lower_value = point_plane_expression_from_coords(
        lower_coords,
        plane,
        Some(facts),
        "classify_plane_aabb3",
    );
    let lower_value = match &correction {
        Some(excess) => sub(&lower_value, excess),
        None => lower_value,
    };
    let lower_sign =
        match resolve_real_sign_direct(&lower_value, policy, RefinementNeed::RealRefinement) {
            PredicateOutcome::Decided {
                value,
                certainty: value_certainty,
                stage: value_stage,
            } => {
                absorb_trace(&mut certainty, &mut stage, value_certainty, value_stage);
                value
            }
            PredicateOutcome::Unknown { needed, stage } => {
                return PredicateOutcome::unknown(needed, stage);
            }
        };
    let relation = plane_aabb_relation_from_extrema(lower_sign, upper_sign);
    PredicateOutcome::decided(
        PlaneAabbReport {
            relation,
            support_points: correction.is_none().then(|| {
                [
                    point3_from_coords(lower_coords),
                    point3_from_coords(upper_coords),
                ]
            }),
            lower_value,
            upper_value,
            lower_sign,
            upper_sign,
            axis_term_orderings,
        },
        certainty,
        stage,
    )
}

/// Build the exact plane expression and resolve its sign with a lazy same-sign term filter.
/// Optional facts must match the coefficients; the filter constructs x/y/z
/// products only if structural expression facts did not already decide the sign.
fn classify_point_plane_real(
    point: &Point3,
    plane: &Plane3,
    plane_facts: Option<Plane3Facts>,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneSide> {
    crate::trace_dispatch!("hyperlimit", "classify_point_plane", "real-dot");
    let value = point_plane_expression(point, plane, plane_facts);

    map_outcome(
        resolve_real_sign(
            &value,
            policy,
            || {
                let x_term = mul(&plane.normal.x, &point.x);
                let y_term = mul(&plane.normal.y, &point.y);
                let z_term = mul(&plane.normal.z, &point.z);
                signed_term_filter(&[
                    (&x_term, Sign::Positive),
                    (&y_term, Sign::Positive),
                    (&z_term, Sign::Positive),
                    (&plane.offset, Sign::Positive),
                ])
            },
            || None,
            RefinementNeed::RealRefinement,
        ),
        PlaneSide::from,
    )
}

/// Map extrema signs to a box relation, testing strictly negative upper before positive lower.
/// Assumes consistent lower/upper selection; this truth table does not check ordering.
fn plane_aabb_relation_from_extrema(lower_sign: Sign, upper_sign: Sign) -> PlaneAabbRelation {
    if upper_sign == Sign::Negative {
        PlaneAabbRelation::Below
    } else if lower_sign == Sign::Positive {
        PlaneAabbRelation::Above
    } else {
        PlaneAabbRelation::Intersecting
    }
}

/// Clone three exact scalar coordinates into an owned support-point record.
fn point3_from_coords(coordinates: [&Real; 3]) -> Point3 {
    Point3::new(
        coordinates[0].clone(),
        coordinates[1].clone(),
        coordinates[2].clone(),
    )
}

/// Build `normal . point + offset` as one fixed product-sum when the object
/// facts make that route valid.
///
/// Plane evidence carries coefficient exactness and sparse-support facts beside
/// the plane rather than forcing every query to rediscover them. This helper
/// consumes those facts at the predicate-object boundary and passes the whole
/// point-plane polynomial to `hyperreal` before scalar expansion. The
/// exact-rational path can then delay normalization across the complete form.
fn point_plane_expression(
    point: &Point3,
    plane: &Plane3,
    plane_facts: Option<Plane3Facts>,
) -> Real {
    point_plane_expression_from_coords(
        [&point.x, &point.y, &point.z],
        plane,
        plane_facts,
        "classify_point_plane",
    )
}

/// Form the four-term plane polynomial, trusting retained coefficient exactness when supplied.
/// Query exactness is inspected afresh. Only coefficient exact-rational facts
/// select the known-exact aggregate path here; sparse masks do not independently
/// select it. `trace_operation` labels this construction when tracing is enabled.
fn point_plane_expression_from_coords(
    coordinates: [&Real; 3],
    plane: &Plane3,
    plane_facts: Option<Plane3Facts>,
    trace_operation: &'static str,
) -> Real {
    let _ = trace_operation;
    let one = Real::one();
    let terms = [
        [&plane.normal.x, coordinates[0]],
        [&plane.normal.y, coordinates[1]],
        [&plane.normal.z, coordinates[2]],
        [&plane.offset, &one],
    ];

    if let Some(plane_facts) = plane_facts {
        let coordinate_exact = Real::exact_set_facts(coordinates);
        if plane_facts.coefficient_exact.all_exact_rational && coordinate_exact.all_exact_rational {
            crate::trace_dispatch!("hyperlimit", trace_operation, "evidence-exact-product-sum");
            return Real::exact_rational_signed_product_sum_known_exact([true; 4], terms);
        }
    }

    crate::trace_dispatch!("hyperlimit", trace_operation, "fixed-real-product-sum");
    Real::signed_product_sum([true; 4], terms)
}

/// Snapshot coefficient exactness, zero masks, symbolic dependencies and normal support.
/// Preserves the inspection order; neither source identity nor normal validity is retained.
fn plane3_facts(plane: &Plane3) -> Plane3Facts {
    let coefficients = [
        &plane.normal.x,
        &plane.normal.y,
        &plane.normal.z,
        &plane.offset,
    ];
    let coefficient_exact = Real::exact_set_facts(coefficients);
    let (coefficient_zero_mask, coefficient_nonzero_mask, coefficient_unknown_zero_mask) =
        plane_coefficient_zero_masks(coefficients);

    Plane3Facts {
        coefficient_exact,
        coefficient_symbolic_dependencies: plane_coefficient_symbolic_dependencies(coefficients),
        normal: plane.normal.structural_facts(),
        coefficient_zero_mask,
        coefficient_nonzero_mask,
        coefficient_unknown_zero_mask,
    }
}

/// Union the four coefficients' detailed symbolic dependency families in coordinate order.
fn plane_coefficient_symbolic_dependencies(coordinates: [&Real; 4]) -> SymbolicDependencyMask {
    coordinates
        .into_iter()
        .fold(SymbolicDependencyMask::NONE, |mask, coordinate| {
            mask.union(coordinate.detailed_facts().symbolic.dependencies)
        })
}

/// Partition coefficient indices into known-zero, known-nonzero and unknown masks.
/// Bits 0 through 3 follow the supplied normal-x/y/z/offset order.
fn plane_coefficient_zero_masks(coordinates: [&Real; 4]) -> (u8, u8, u8) {
    let mut known_zero_mask = 0_u8;
    let mut known_nonzero_mask = 0_u8;
    let mut unknown_zero_mask = 0_u8;
    for (index, coordinate) in coordinates.into_iter().enumerate() {
        let bit = 1_u8 << index;
        match coordinate.structural_facts().zero {
            ZeroKnowledge::Zero => known_zero_mask |= bit,
            ZeroKnowledge::NonZero => known_nonzero_mask |= bit,
            ZeroKnowledge::Unknown => unknown_zero_mask |= bit,
        }
    }
    (known_zero_mask, known_nonzero_mask, unknown_zero_mask)
}

/// Join a consumed decision's certainty and ranked stage into an aggregate receipt.
/// Stage ranking records summary metadata rather than chronological evaluation order.
fn absorb_trace(
    certainty: &mut Certainty,
    stage: &mut Escalation,
    value_certainty: Certainty,
    value_stage: Escalation,
) {
    *certainty = max_certainty(*certainty, value_certainty);
    *stage = max_stage(*stage, value_stage);
}

/// Classify a point relative to the oriented plane through `a`, `b`, and `c`
/// with an explicit escalation policy.
///
/// Maps the orientation determinant sign directly to Below/On/Above, preserving
/// its outcome metadata. This corresponds to the normal `-(b-a) x (c-a)`:
/// the positive z side of the standard counterclockwise xy triple is Below.
/// A degenerate defining triple is not rejected as invalid plane input.
pub fn classify_point_oriented_plane_with_policy(
    a: &Point3,
    b: &Point3,
    c: &Point3,
    point: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneSide> {
    crate::trace_dispatch!("hyperlimit", "classify_point_oriented_plane", "orient3d");
    map_outcome(
        orient3d_with_policy(a, b, c, point, policy),
        PlaneSide::from,
    )
}

/// Forward borrowed exact addition to the shared traced arithmetic helper.
fn add(left: &Real, right: &Real) -> Real {
    add_ref(left, right)
}

/// Forward borrowed exact multiplication to the shared traced arithmetic helper.
fn mul(left: &Real, right: &Real) -> Real {
    mul_ref(left, right)
}

/// Forward borrowed exact subtraction to the shared traced arithmetic helper.
fn sub(left: &Real, right: &Real) -> Real {
    sub_ref(left, right)
}

#[cfg(test)]
/// Plane relation, retained-evidence, policy/replay and dispatch-count regression witnesses.
/// Value-only comparisons are distinguished from complete receipt and trace assertions.
mod tests {
    use super::*;
    use crate::predicates::decision::{certainty_rank, stage_rank};
    use hyperreal::Rational;

    /// Permit approximate terminals in general fixtures; specific strict checks select their own policy.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    #[cfg(feature = "dispatch-trace")]
    /// Return this module's lazily initialized lock for trace reset/record/take sequences.
    fn dispatch_trace_test_lock() -> &'static std::sync::Mutex<()> {
        /// Process-lifetime mutex shared by this module's dispatch instrumentation tests.
        static LOCK: std::sync::OnceLock<std::sync::Mutex<()>> = std::sync::OnceLock::new();
        LOCK.get_or_init(|| std::sync::Mutex::new(()))
    }

    /// Import a finite fixture number as its exact binary64 value.
    fn real(value: f64) -> Real {
        Real::try_from(value).expect("finite test Real")
    }

    /// Construct a point or coefficient vector from three exact binary64 fixture values.
    fn p3(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(real(x), real(y), real(z))
    }

    /// Construct an exact ratio; authored fixture denominators must be nonzero.
    fn rational(numerator: i64, denominator: u64) -> Real {
        Real::new(Rational::fraction(numerator, denominator).expect("valid test rational"))
    }

    /// Retain the now-recognized Pythagorean zero before returning an angle-addition terminal control.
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

    #[test]
    /// Check independent above/below expectations for the plane z = 2.
    fn classifies_point_plane() {
        let plane = Plane3::new(p3(0.0, 0.0, 1.0), real(-2.0));

        assert_eq!(
            crate::classify_point_plane(&p3(0.0, 0.0, 3.0), &plane, APPROX).value(),
            Some(PlaneSide::Above)
        );
        assert_eq!(
            crate::classify_point_plane(&p3(0.0, 0.0, 1.0), &plane, APPROX).value(),
            Some(PlaneSide::Below)
        );
    }

    #[test]
    /// Exercise all five endpoint-side relations against z = 2 with integer fixtures.
    fn classifies_plane_segment_relation() {
        let plane = Plane3::new(p3(0.0, 0.0, 1.0), real(-2.0));

        assert_eq!(
            crate::classify_plane_segment(&plane, &p3(0.0, 0.0, 0.0), &p3(1.0, 0.0, 1.0), APPROX)
                .value(),
            Some(PlaneSegmentRelation::Below)
        );
        assert_eq!(
            crate::classify_plane_segment(&plane, &p3(0.0, 0.0, 3.0), &p3(1.0, 0.0, 4.0), APPROX)
                .value(),
            Some(PlaneSegmentRelation::Above)
        );
        assert_eq!(
            crate::classify_plane_segment(&plane, &p3(0.0, 0.0, 2.0), &p3(1.0, 0.0, 2.0), APPROX)
                .value(),
            Some(PlaneSegmentRelation::Coplanar)
        );
        assert_eq!(
            crate::classify_plane_segment(&plane, &p3(0.0, 0.0, 1.0), &p3(1.0, 0.0, 3.0), APPROX)
                .value(),
            Some(PlaneSegmentRelation::Crossing)
        );
        assert_eq!(
            crate::classify_plane_segment(&plane, &p3(0.0, 0.0, 2.0), &p3(1.0, 0.0, 3.0), APPROX)
                .value(),
            Some(PlaneSegmentRelation::EndpointTouch)
        );
    }

    #[test]
    /// Exercise all five triangle-side relations against z = 2 without inferring area validity.
    fn classifies_plane_triangle_relation() {
        let plane = Plane3::new(p3(0.0, 0.0, 1.0), real(-2.0));

        assert_eq!(
            crate::classify_plane_triangle(
                &plane,
                &p3(0.0, 0.0, 0.0),
                &p3(1.0, 0.0, 1.0),
                &p3(0.0, 1.0, 1.0),
                APPROX
            )
            .value(),
            Some(PlaneTriangleRelation::Below)
        );
        assert_eq!(
            crate::classify_plane_triangle(
                &plane,
                &p3(0.0, 0.0, 3.0),
                &p3(1.0, 0.0, 4.0),
                &p3(0.0, 1.0, 3.0),
                APPROX
            )
            .value(),
            Some(PlaneTriangleRelation::Above)
        );
        assert_eq!(
            crate::classify_plane_triangle(
                &plane,
                &p3(0.0, 0.0, 2.0),
                &p3(1.0, 0.0, 2.0),
                &p3(0.0, 1.0, 2.0),
                APPROX
            )
            .value(),
            Some(PlaneTriangleRelation::Coplanar)
        );
        assert_eq!(
            crate::classify_plane_triangle(
                &plane,
                &p3(0.0, 0.0, 1.0),
                &p3(1.0, 0.0, 3.0),
                &p3(0.0, 1.0, 1.0),
                APPROX
            )
            .value(),
            Some(PlaneTriangleRelation::Split)
        );
        assert_eq!(
            crate::classify_plane_triangle(
                &plane,
                &p3(0.0, 0.0, 2.0),
                &p3(1.0, 0.0, 3.0),
                &p3(0.0, 1.0, 3.0),
                APPROX
            )
            .value(),
            Some(PlaneTriangleRelation::BoundaryTouch)
        );
    }

    #[test]
    /// Check below/above/intersecting boxes and reversed bounds against x - 2*y + z - 1.
    fn classifies_plane_aabb3_relation_from_extreme_terms() {
        let plane = Plane3::new(p3(1.0, -2.0, 1.0), real(-1.0));

        assert_eq!(
            crate::classify_plane_aabb3(&plane, &p3(0.0, 2.0, 0.0), &p3(1.0, 3.0, 1.0), APPROX)
                .value(),
            Some(PlaneAabbRelation::Below)
        );
        assert_eq!(
            crate::classify_plane_aabb3(&plane, &p3(3.0, 0.0, 1.0), &p3(4.0, 0.0, 2.0), APPROX)
                .value(),
            Some(PlaneAabbRelation::Above)
        );
        assert_eq!(
            crate::classify_plane_aabb3(&plane, &p3(0.0, 0.0, 0.0), &p3(2.0, 2.0, 2.0), APPROX)
                .value(),
            Some(PlaneAabbRelation::Intersecting)
        );
        assert_eq!(
            crate::classify_plane_aabb3(&plane, &p3(1.0, 3.0, 1.0), &p3(0.0, 2.0, 0.0), APPROX)
                .value(),
            Some(PlaneAabbRelation::Below)
        );
    }

    #[test]
    /// Check independent support corners, signs and axis ordering, then forged values/signs and changed-source rejection.
    fn plane_aabb3_report_retains_support_extrema() {
        let plane = Plane3::new(p3(1.0, -2.0, 1.0), real(-1.0));
        let min = p3(0.0, 0.0, 0.0);
        let max = p3(2.0, 2.0, 2.0);
        let report = crate::classify_plane_aabb3_report(&plane, &min, &max, APPROX)
            .value()
            .expect("exact rational plane/AABB report should decide");

        assert_eq!(report.relation, PlaneAabbRelation::Intersecting);
        assert_eq!(
            report.support_points,
            Some([p3(0.0, 2.0, 0.0), p3(2.0, 0.0, 2.0)])
        );
        assert_eq!(report.lower_sign, Sign::Negative);
        assert_eq!(report.upper_sign, Sign::Positive);
        assert_eq!(
            report.axis_term_orderings,
            [Ordering::Less, Ordering::Greater, Ordering::Less].map(Some)
        );
        assert_eq!(
            report.validate(APPROX),
            PredicateOutcome::decided(Ok(()), Certainty::Exact, Escalation::Exact)
        );
        assert_eq!(
            report.validate_against_sources(&plane, &min, &max, APPROX,),
            PredicateOutcome::decided(Ok(()), Certainty::Exact, Escalation::Exact)
        );

        let mut forged = report.clone();
        forged.lower_value = forged.upper_value.clone() + Real::from(1);
        assert_eq!(
            forged.validate(APPROX),
            PredicateOutcome::decided(
                Err(PlaneAabbReportValidationError::ExtremumOrderMismatch),
                Certainty::Exact,
                Escalation::Exact
            )
        );

        let mut forged = report.clone();
        forged.lower_sign = Sign::Positive;
        assert_eq!(
            forged.validate(APPROX),
            PredicateOutcome::decided(
                Err(PlaneAabbReportValidationError::ExtremumSignMismatch),
                Certainty::Exact,
                Escalation::Exact
            )
        );

        assert_eq!(
            report.validate_against_sources(&plane, &min, &p3(3.0, 2.0, 2.0), APPROX),
            PredicateOutcome::decided(
                Err(PlaneAabbReportValidationError::SourceReplayMismatch),
                Certainty::Exact,
                Escalation::Exact
            )
        );
    }

    #[test]
    /// Check strict-side reports, reversed endpoint order and rejection of a forged coarse relation.
    fn plane_aabb3_report_distinguishes_strict_sides_and_reversed_bounds() {
        let plane = Plane3::new(p3(1.0, -2.0, 1.0), real(-1.0));
        let below = crate::classify_plane_aabb3_report(
            &plane,
            &p3(0.0, 2.0, 0.0),
            &p3(1.0, 3.0, 1.0),
            APPROX,
        )
        .value()
        .expect("below box should decide");
        let above = crate::classify_plane_aabb3_report(
            &plane,
            &p3(3.0, 0.0, 1.0),
            &p3(4.0, 0.0, 2.0),
            APPROX,
        )
        .value()
        .expect("above box should decide");
        let reversed = crate::classify_plane_aabb3_report(
            &plane,
            &p3(1.0, 3.0, 1.0),
            &p3(0.0, 2.0, 0.0),
            APPROX,
        )
        .value()
        .expect("reversed caller bounds should preserve endpoint set");

        assert_eq!(below.relation, PlaneAabbRelation::Below);
        assert_eq!(below.upper_sign, Sign::Negative);
        assert_eq!(
            below.validate(APPROX),
            PredicateOutcome::decided(Ok(()), Certainty::Exact, Escalation::Exact)
        );
        assert_eq!(above.relation, PlaneAabbRelation::Above);
        assert_eq!(above.lower_sign, Sign::Positive);
        assert_eq!(
            above.validate(APPROX),
            PredicateOutcome::decided(Ok(()), Certainty::Exact, Escalation::Exact)
        );
        assert_eq!(reversed.relation, PlaneAabbRelation::Below);
        assert_eq!(
            reversed.validate(APPROX),
            PredicateOutcome::decided(Ok(()), Certainty::Exact, Escalation::Exact)
        );

        let mut forged = above.clone();
        forged.relation = PlaneAabbRelation::Intersecting;
        assert_eq!(
            forged.validate(APPROX),
            PredicateOutcome::decided(
                Err(PlaneAabbReportValidationError::RelationMismatch),
                Certainty::Exact,
                Escalation::Exact
            )
        );
    }

    #[test]
    /// Pin the orientation convention: the counterclockwise xy triple labels positive z Below.
    fn classifies_point_oriented_plane_from_points() {
        let a = p3(0.0, 0.0, 0.0);
        let b = p3(1.0, 0.0, 0.0);
        let c = p3(0.0, 1.0, 0.0);

        assert_eq!(
            crate::classify_point_oriented_plane(&a, &b, &c, &p3(0.0, 0.0, 1.0), APPROX).value(),
            Some(PlaneSide::Below)
        );
    }

    #[test]
    /// Check exact coefficient masks/schedules and retained-versus-immediate side-value agreement.
    fn plane_evidence_preserves_coefficient_structure() {
        let plane = Plane3::new(
            Point3::new(Real::from(0), Real::from(3), Real::from(0)),
            Real::from(-6),
        );
        let facts = plane.structural_facts();

        assert_eq!(facts.coefficient_zero_mask, 0b0101);
        assert_eq!(facts.coefficient_nonzero_mask, 0b1010);
        assert_eq!(facts.coefficient_unknown_zero_mask, 0);
        assert_eq!(facts.coefficient_zero_count(), 2);
        assert_eq!(facts.coefficient_nonzero_count(), 2);
        assert_eq!(facts.coefficient_unknown_zero_count(), 0);
        assert!(facts.normal_has_sparse_support());
        assert!(!facts.normal_known_zero());
        assert!(facts.has_dyadic_schedule());
        assert!(facts.has_shared_denominator_schedule());
        assert!(facts.coefficient_symbolic_dependencies.is_empty());

        let evidence = plane3_evidence(&plane);
        assert_eq!(evidence.facts(), facts);
        let point = Point3::new(0.into(), 3.into(), 0.into());
        assert_eq!(
            crate::classify_point_plane_with_evidence(&point, &evidence, APPROX).value(),
            crate::classify_point_plane(&point, &plane, APPROX).value()
        );
    }

    #[test]
    /// Require exact On/Exact-stage receipts for 3/3 + 5/5 + 7/7 - 3 in both plane paths.
    fn exact_rational_plane_cascade_preserves_cancellation_and_evidence() {
        let plane = Plane3::new(
            Point3::new(rational(1, 3), rational(1, 5), rational(1, 7)),
            Real::from(-3),
        );
        let point = Point3::new(Real::from(3), Real::from(5), Real::from(7));
        let evidence = plane3_evidence(&plane);
        let expected =
            PredicateOutcome::decided(PlaneSide::On, Certainty::Exact, Escalation::Exact);

        assert_eq!(
            crate::classify_point_plane(&point, &plane, APPROX),
            expected
        );
        assert_eq!(
            crate::classify_point_plane_with_evidence(&point, &evidence, APPROX),
            expected
        );
    }

    #[test]
    /// Compare 25 rational query side values with a materialized-expression sign from the same scalar kernel.
    /// This checks path agreement, not an independent sign oracle or complete receipt equality.
    fn exact_rational_plane_cascade_matches_materialized_expression_signs() {
        let plane = Plane3::new(
            Point3::new(rational(17, 19), rational(-23, 29), rational(31, 37)),
            rational(-41, 43),
        );
        let evidence = plane3_evidence(&plane);

        for index in -12_i64..=12 {
            let point = Point3::new(
                rational(index, 47),
                rational(2 * index - 1, 53),
                rational(3 * index + 2, 59),
            );
            let expression = point_plane_expression(&point, &plane, None);
            let expected = map_outcome(
                crate::resolve::resolve_real_sign_direct(
                    &expression,
                    PredicatePolicy::STRICT,
                    RefinementNeed::RealRefinement,
                ),
                PlaneSide::from,
            );

            assert_eq!(
                crate::classify_point_plane(&point, &plane, APPROX).value(),
                expected.value()
            );
            assert_eq!(
                crate::classify_point_plane_with_evidence(&point, &evidence, APPROX).value(),
                expected.value()
            );
        }
    }

    #[test]
    /// Compare three binary64 query side values from retained and direct orientation routes.
    /// Calling the word helper here does not itself prove a word-filter hit; it can fall back.
    fn oriented_plane_evidence_matches_orient3d_side() {
        let a = p3(-0.85, -0.7, -0.25);
        let b = p3(0.9, -0.35, 0.35);
        let c = p3(-0.35, 0.85, 0.05);
        let evidence = oriented_plane3_evidence(&a, &b, &c);
        assert_eq!(evidence.facts(), evidence.plane().structural_facts());

        for point in [
            p3(0.2, -0.1, 0.8),
            p3(-0.4, 0.3, -0.2),
            p3(0.1, 0.2, 0.38 * 0.1 + 0.24 * 0.2),
        ] {
            assert_eq!(
                classify_point_oriented_plane_exact_word(&point, &evidence, APPROX).value(),
                crate::classify_point_oriented_plane(&a, &b, &c, &point, APPROX).value()
            );
            assert_eq!(
                crate::classify_point_oriented_plane_with_evidence(&point, &evidence, APPROX)
                    .value(),
                crate::classify_point_oriented_plane(&a, &b, &c, &point, APPROX).value()
            );
        }
    }

    #[test]
    /// Require rational source word evidence and full retained/direct outcome equality for a pi query.
    fn oriented_plane_exact_word_evidence_falls_back_for_symbolic_queries() {
        let a = Point3::new(rational(1, 3), Real::from(0), Real::from(0));
        let b = Point3::new(Real::from(0), rational(1, 5), Real::from(0));
        let c = Point3::new(Real::from(0), Real::from(0), rational(1, 7));
        let point = Point3::new(Real::pi(), Real::from(0), Real::from(0));
        let evidence = oriented_plane3_evidence(&a, &b, &c);

        assert!(evidence.filter.is_none());
        assert!(evidence.exact_word_filter.is_some());
        assert_eq!(
            crate::classify_point_oriented_plane_with_evidence(&point, &evidence, APPROX),
            crate::classify_point_oriented_plane(&a, &b, &c, &point, APPROX)
        );
    }

    #[test]
    /// Require the exact structural Below receipt for pi - 4.
    fn classifies_point_plane_with_hyperreal_structural_facts() {
        use crate::predicate::{Certainty, Escalation};

        let plane = Plane3::new(Point3::new(Real::from(1), 0.into(), 0.into()), (-4).into());
        let point = Point3::new(Real::pi(), 0.into(), 0.into());

        assert_eq!(
            crate::classify_point_plane(&point, &plane, APPROX),
            PredicateOutcome::decided(PlaneSide::Below, Certainty::Exact, Escalation::Structural)
        );
    }

    #[test]
    /// Check PI/TRIG/EXP dependency-family propagation through plane facts and retained evidence.
    fn plane_evidence_summarizes_symbolic_dependencies() {
        let trig = (Real::from(hyperreal::Rational::fraction(1, 5).unwrap()) * Real::pi()).sin();
        let plane = Plane3::new(Point3::new(Real::pi(), trig, 0.into()), Real::e());
        let facts = plane.structural_facts();

        assert!(
            facts
                .coefficient_symbolic_dependencies
                .contains(SymbolicDependencyMask::PI)
        );
        assert!(
            facts
                .coefficient_symbolic_dependencies
                .contains(SymbolicDependencyMask::TRIG)
        );
        assert!(
            facts
                .coefficient_symbolic_dependencies
                .contains(SymbolicDependencyMask::EXP)
        );

        let evidence = plane3_evidence(&plane);
        assert_eq!(
            evidence.facts().coefficient_symbolic_dependencies,
            facts.coefficient_symbolic_dependencies
        );
    }

    #[test]
    /// Exercise strict unknowns at segment endpoints, triangle vertices, box terms and extrema, plus receipt rankings.
    fn plane_unknown_paths_and_helper_rankings_are_explicit() {
        let uncertain = terminal_zero();
        let uncertain_plane = Plane3::new(
            Point3::new(Real::zero(), Real::zero(), Real::one()),
            uncertain.clone(),
        );

        assert!(matches!(
            classify_plane_segment_with_policy(
                &uncertain_plane,
                &p3(0.0, 0.0, 0.0),
                &p3(0.0, 0.0, 1.0),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            classify_plane_segment_with_policy(
                &uncertain_plane,
                &p3(0.0, 0.0, -1.0),
                &p3(0.0, 0.0, 0.0),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            classify_plane_triangle_with_policy(
                &uncertain_plane,
                &p3(0.0, 0.0, -1.0),
                &p3(1.0, 0.0, 0.0),
                &p3(0.0, 1.0, 1.0),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        let uncertain_axis_plane = Plane3::new(
            Point3::new(uncertain.clone(), Real::zero(), Real::zero()),
            Real::zero(),
        );
        assert!(matches!(
            classify_plane_aabb3_report_with_policy(
                &uncertain_axis_plane,
                &p3(0.0, 0.0, 0.0),
                &p3(1.0, 1.0, 1.0),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            classify_plane_aabb3_with_policy(
                &uncertain_axis_plane,
                &p3(0.0, 0.0, 0.0),
                &p3(1.0, 1.0, 1.0),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            classify_plane_aabb3_report_with_policy(
                &uncertain_plane,
                &p3(0.0, 0.0, 0.0),
                &p3(0.0, 0.0, 0.0),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            classify_plane_aabb3_report_with_policy(
                &uncertain_plane,
                &p3(0.0, 0.0, 0.0),
                &p3(0.0, 0.0, 1.0),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        let facts = Plane3::new(
            Point3::new(uncertain.clone(), Real::zero(), Real::one()),
            Real::zero(),
        )
        .structural_facts();
        assert_eq!(facts.coefficient_unknown_zero_mask, 0b0001);

        assert_eq!(
            max_certainty(Certainty::Filtered, Certainty::Exact),
            Certainty::Filtered
        );
        assert_eq!(
            max_certainty(Certainty::Exact, Certainty::Approximate),
            Certainty::Approximate
        );
        assert_eq!(certainty_rank(Certainty::Exact), 0);
        assert_eq!(certainty_rank(Certainty::Filtered), 1);
        assert_eq!(certainty_rank(Certainty::Approximate), 2);
        assert_eq!(
            max_stage(Escalation::Exact, Escalation::Filter),
            Escalation::Exact
        );
        assert_eq!(
            max_stage(Escalation::Structural, Escalation::Refined),
            Escalation::Refined
        );
        assert_eq!(stage_rank(Escalation::Structural), 0);
        assert_eq!(stage_rank(Escalation::Filter), 1);
        assert_eq!(stage_rank(Escalation::Exact), 2);
        assert_eq!(stage_rank(Escalation::Refined), 3);
        assert_eq!(stage_rank(Escalation::Undecided), 4);
    }

    #[test]
    /// Exercise symbolic filter declines, exact-word completion, changed-triangle replay and unresolved-order validation.
    /// Retain the refinement request when the stored values cannot be ordered.
    fn plane_evidence_and_report_replay_cover_fallback_and_mismatch_paths() {
        let plane = Plane3::new(
            Point3::new(Real::pi(), Real::e(), Real::from(2).sqrt().unwrap()),
            Real::one().sin(),
        );
        let point = Point3::new(Real::from(1), Real::from(2), Real::from(3));
        let evidence = plane3_evidence(&plane);
        assert!(evidence.filter.is_none());
        assert!(evidence.rational_filter.is_none());
        assert_eq!(
            classify_point_plane_with_evidence_and_policy(&point, &evidence, APPROX),
            classify_point_plane_with_policy(&point, &plane, APPROX)
        );

        let a = Point3::new(rational(1, 3), Real::zero(), Real::zero());
        let b = Point3::new(Real::zero(), rational(1, 5), Real::zero());
        let c = Point3::new(Real::zero(), Real::zero(), rational(1, 7));
        let exact_word = oriented_plane3_evidence(&a, &b, &c);
        assert!(exact_word.filter.is_none());
        assert!(exact_word.exact_word_filter.is_some());
        let exact_query = p3(0.0, 0.0, 0.0);
        assert!(matches!(
            classify_point_oriented_plane_exact_word(&exact_query, &exact_word, APPROX),
            PredicateOutcome::Decided {
                stage: Escalation::Exact,
                ..
            }
        ));

        let face = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(0.0, 1.0, 0.0)];
        let above = [p3(0.0, 0.0, 1.0), p3(1.0, 0.0, 1.0), p3(0.0, 1.0, 1.0)];
        let below = [p3(0.0, 0.0, -1.0), p3(1.0, 0.0, -1.0), p3(0.0, 1.0, -1.0)];
        let report = classify_triangle_against_oriented_plane_with_policy(
            [&face[0], &face[1], &face[2]],
            [&above[0], &above[1], &above[2]],
            APPROX,
        );
        assert_eq!(
            report.validate_against_triangles(
                [&face[0], &face[1], &face[2]],
                [&below[0], &below[1], &below[2]],
                APPROX,
            ),
            Err(TrianglePlaneReportValidationError::SourceReplayMismatch)
        );
        let points = [
            face[0].clone(),
            face[1].clone(),
            face[2].clone(),
            below[0].clone(),
            below[1].clone(),
            below[2].clone(),
        ];
        assert_eq!(
            report.validate_against_sources(&points, [0, 1, 2], [3, 4, 5], APPROX),
            Err(TrianglePlaneReportValidationError::SourceReplayMismatch)
        );

        let base = classify_plane_aabb3_report_with_policy(
            &Plane3::new(p3(0.0, 0.0, 1.0), Real::zero()),
            &p3(0.0, 0.0, 0.0),
            &p3(1.0, 1.0, 1.0),
            APPROX,
        )
        .value()
        .unwrap();
        let mut unknown_order = base;
        unknown_order.lower_value = terminal_zero();
        unknown_order.upper_value = Real::zero();
        assert_eq!(
            unknown_order.validate(PredicatePolicy::STRICT),
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
        );
    }

    #[cfg(feature = "dispatch-trace")]
    #[test]
    /// Require one rational-filter trace hit and zero generic/known-shared-denominator product-sum hits.
    /// The fifths fixture has an independent negative plane-expression expectation under STRICT.
    fn point_plane_evidence_reuses_rational_linear_form_filter() {
        let _trace_lock = dispatch_trace_test_lock()
            .lock()
            .expect("dispatch trace test lock poisoned");
        let fifth = |value| Real::from(Rational::fraction(value, 5).unwrap());
        let plane = Plane3::new(Point3::new(fifth(2), fifth(-3), fifth(4)), fifth(-6));
        let point = Point3::new(fifth(5), fifth(5), fifth(5));
        let evidence = plane3_evidence(&plane);

        hyperreal::dispatch_trace::reset();
        let outcome = hyperreal::dispatch_trace::with_recording(|| {
            classify_point_plane_with_evidence_and_policy(
                &point,
                &evidence,
                PredicatePolicy::STRICT,
            )
        });

        assert_eq!(outcome.value(), Some(PlaneSide::Below));
        let trace = hyperreal::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count(
                "hyperlimit",
                "classify_point_plane",
                "evidence-rational-linear-form-filter"
            ),
            1
        );
        assert_eq!(
            trace.path_count(
                "hyperlimit",
                "classify_point_plane",
                "fixed-real-product-sum"
            ),
            0
        );
        assert_eq!(
            trace.path_count("real", "product_sum", "exact-rational-known-shared-denom"),
            0
        );
    }

    /// Negating a plane needs a new borrow before using prepared filters again.
    #[test]
    fn plane_receipt_cannot_reuse_stale_filter() {
        let mut plane = Plane3::new(p3(1.0, 0.0, 0.0), Real::zero());
        let query = p3(2.0, 0.0, 0.0);
        for (x, expected) in [(1, PlaneSide::Above), (-1, PlaneSide::Below)] {
            plane.normal.x = Real::from(x);
            let evidence = plane3_evidence(&plane);
            for policy in [PredicatePolicy::STRICT, APPROX] {
                let result = crate::classify_point_plane_with_evidence(&query, &evidence, policy);
                assert!(
                    matches!(result, PredicateOutcome::Decided { value, certainty: Certainty::Exact | Certainty::Filtered, .. } if value == expected)
                );
            }
        }
    }

    /// Reversing endpoints cannot reverse the range. A stronger comparison
    /// recovers corner witnesses without certifying the earlier receipt.
    #[test]
    fn plane_receipt_tie_preserves_box_extrema() {
        let plane = Plane3::new(p3(1.0, 0.0, 0.0), Real::zero());
        for reversed in [false, true] {
            let (step, hidden) = crate::test_support::terminal_displacement(1);
            let p = Point3::new(hidden, Real::zero(), Real::zero());
            let origin = p3(0.0, 0.0, 0.0);
            let (a, b) = if reversed {
                (&origin, &p)
            } else {
                (&p, &origin)
            };
            let classify = |policy| crate::classify_plane_aabb3_report(&plane, a, b, policy);
            let refused =
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided);
            assert_eq!(classify(PredicatePolicy::STRICT), refused);
            let PredicateOutcome::Decided {
                value: report,
                certainty: Certainty::Approximate,
                stage,
            } = classify(APPROX)
            else {
                panic!("expected qualified extrema")
            };
            assert_eq!(report.support_points, None);
            assert_eq!(
                report.axis_term_orderings,
                [None, Some(Ordering::Equal), Some(Ordering::Equal)]
            );
            assert_eq!(
                crate::classify_plane_aabb3(&plane, a, b, APPROX),
                PredicateOutcome::decided(report.relation, Certainty::Approximate, stage)
            );
            assert_eq!(classify(PredicatePolicy::STRICT), refused);
            assert_eq!(
                report.validate_against_sources(&plane, a, b, APPROX),
                PredicateOutcome::decided(Ok(()), Certainty::Approximate, stage)
            );
            let mut forged = report.clone();
            forged.support_points = Some([a.clone(), b.clone()]);
            assert_eq!(
                forged.validate(APPROX).value(),
                Some(Err(PlaneAabbReportValidationError::SupportMismatch))
            );
            assert_eq!(
                report
                    .lower_value
                    .certified_cmp_until(&report.upper_value, -2304)
                    .ordering(),
                Some(Ordering::Less)
            );
            let half = Real::average_pair(&step, &Real::zero());
            for (value, target) in [
                (&report.lower_value, Real::zero()),
                (&report.upper_value, step),
            ] {
                assert_eq!(
                    value
                        .certified_cmp_until(&(&target - &half), -2304)
                        .ordering(),
                    Some(Ordering::Greater)
                );
                assert_eq!(
                    value
                        .certified_cmp_until(&(&target + &half), -2304)
                        .ordering(),
                    Some(Ordering::Less)
                );
            }
            assert_eq!(
                p.x.certified_cmp_until(&origin.x, -2304).ordering(),
                Some(Ordering::Greater)
            );
            let recovered = classify(PredicatePolicy::STRICT).value().unwrap();
            assert_eq!(recovered.support_points, Some([origin, p]));
        }
    }

    /// Three hidden products with opposite signs must contribute their
    /// individual extrema. The offset translates both ends identically.
    #[test]
    fn plane_receipt_accumulates_independent_axis_corrections() {
        for reversed in [false, true] {
            let (step, hidden) = crate::test_support::terminal_displacement(1);
            let plane = Plane3::new(p3(1.0, -2.0, 4.0), step.clone());
            let start = Point3::new(hidden.clone(), hidden.clone(), hidden);
            let end = p3(0.0, 0.0, 0.0);
            let (a, b) = if reversed {
                (&end, &start)
            } else {
                (&start, &end)
            };
            let report = crate::classify_plane_aabb3_report(&plane, a, b, APPROX)
                .value()
                .unwrap();
            assert_eq!(report.axis_term_orderings, [None; 3]);
            assert_eq!(report.support_points, None);
            // x, y and z contribute [0,1], [-2,0], [0,4] in step units.
            for (bound, k) in [(report.lower_value, -1), (report.upper_value, 6)] {
                for (side, expected) in [(-1, Ordering::Greater), (1, Ordering::Less)] {
                    let neighbor =
                        Real::average_pair(&(&step * Real::from(2 * k + side)), &Real::zero());
                    assert_eq!(
                        bound.certified_cmp_until(&neighbor, -2304).ordering(),
                        Some(expected)
                    );
                }
            }
        }
    }

    /// An unresolved evaluation cannot refute a sign. A local proof about
    /// rational fields cannot erase a refusal during the source replay.
    #[test]
    fn plane_receipt_validation_preserves_refusal() {
        let p = p3(0.0, 0.0, 0.0);
        let plane = Plane3::new(p3(1.0, 0.0, 0.0), terminal_zero());
        let report = crate::classify_plane_aabb3_report(&plane, &p, &p, APPROX)
            .value()
            .unwrap();
        let refused =
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided);
        assert_eq!(report.validate(PredicatePolicy::STRICT), refused);
        assert_eq!(
            report.validate(APPROX),
            PredicateOutcome::decided(Ok(()), Certainty::Approximate, Escalation::Refined)
        );
        let exact = Plane3::new(plane.normal.clone(), Real::zero());
        let other = crate::classify_plane_aabb3_report(&exact, &p, &p, APPROX)
            .value()
            .unwrap();
        assert_eq!(
            other.validate_against_sources(&plane, &p, &p, PredicatePolicy::STRICT),
            refused
        );
        assert_eq!(
            other.validate_against_sources(&plane, &p, &p, APPROX),
            PredicateOutcome::decided(
                Err(PlaneAabbReportValidationError::SourceReplayMismatch),
                Certainty::Approximate,
                Escalation::Refined
            )
        );
    }

    /// A unit-circle zero can take an exact proof on first use and a
    /// structural shortcut on replay. Check both borrowed and indexed paths.
    #[test]
    fn triangle_plane_replay_accepts_a_cached_certified_zero() {
        for policy in [PredicatePolicy::STRICT, APPROX] {
            for indexed_first in [false, true] {
                let points = [
                    p3(0.0, 0.0, 0.0),
                    p3(4.0, 0.0, 0.0),
                    p3(0.0, 4.0, 0.0),
                    Point3::new(0.into(), 0.into(), crate::test_support::unit_circle_zero()),
                    p3(1.0, 0.0, 0.0),
                    p3(0.0, 1.0, 0.0),
                ];
                let plane = [0, 1, 2];
                let query = [3, 4, 5];
                let a = plane.map(|i| &points[i]);
                let b = query.map(|i| &points[i]);
                let report = crate::classify_triangle_against_oriented_plane(a, b, policy);
                assert_eq!(
                    report.relation,
                    PredicateOutcome::decided(
                        TrianglePlaneRelation::Coplanar,
                        Certainty::Exact,
                        Escalation::Exact
                    )
                );
                let indexed = || report.validate_against_sources(&points, plane, query, policy);
                let borrowed = || report.validate_against_triangles(a, b, policy);
                if indexed_first {
                    indexed().unwrap();
                    borrowed().unwrap();
                } else {
                    borrowed().unwrap();
                    indexed().unwrap();
                }
                let mut forged = report;
                forged.vertex_sides[0] = PredicateOutcome::decided(
                    PlaneSide::On,
                    Certainty::Filtered,
                    Escalation::Filter,
                );
                forged.relation = triangle_plane_relation_from_sides(forged.vertex_sides);
                forged.validate().unwrap();
                assert_eq!(
                    forged.validate_against_triangles(a, b, policy),
                    Err(TrianglePlaneReportValidationError::SourceReplayMismatch)
                );
            }
        }
    }

    /// Identical side labels can arise from an exact zero and a terminal.
    /// A strict refusal still leaves every subsequent vertex decision intact.
    #[test]
    fn plane_receipt_triangle_retains_qualification() {
        let a = p3(0.0, 0.0, 0.0);
        let b = p3(1.0, 0.0, 0.0);
        let c = p3(0.0, 1.0, 0.0);
        let d = Point3::new(Real::zero(), Real::zero(), terminal_zero());
        let query = |p, policy| {
            crate::classify_triangle_against_oriented_plane([&a, &b, &c], [p, &b, &c], policy)
        };
        let exact = query(&a, APPROX);
        let approx = query(&d, APPROX);
        assert_ne!(exact, approx);
        assert_eq!(
            approx.vertex_sides[0],
            PredicateOutcome::decided(PlaneSide::On, Certainty::Approximate, Escalation::Refined)
        );
        assert_eq!(
            approx.relation,
            PredicateOutcome::decided(
                TrianglePlaneRelation::Coplanar,
                Certainty::Approximate,
                Escalation::Refined
            )
        );
        let strict = query(&d, PredicatePolicy::STRICT);
        assert_eq!(strict.vertex_sides[1..], exact.vertex_sides[1..]);
        assert_eq!(
            strict.relation,
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
        );
        assert_eq!(strict.validate(), Ok(()));
        assert_eq!(
            approx.validate_against_triangles([&a, &b, &c], [&a, &b, &c], APPROX),
            Err(TrianglePlaneReportValidationError::SourceReplayMismatch)
        );
        let mut forged = approx;
        forged.relation = exact.relation;
        assert_eq!(
            forged.validate(),
            Err(TrianglePlaneReportValidationError::RelationMismatch)
        );
    }

    /// Enumerate all eight evaluations independently, including repeated
    /// corners, arbitrary axis reversal and constant plane expressions.
    #[test]
    fn plane_box_reports_match_integer_corner_enumeration() {
        let point = |[x, y, z]: [i32; 3]| Point3::new(x.into(), y.into(), z.into());
        for [x, y, z, k] in [
            [1, -2, 3, 5],
            [-2, 0, 1, -3],
            [0, 0, 0, -1],
            [0, 0, 0, 0],
            [0, 0, 0, 1],
        ] {
            let plane = Plane3::new(point([x, y, z]), Real::from(k));
            for first in [[3, -2, 1], [0, 0, 0], [1, -2, 2]] {
                let second = [1, -2, 2];
                let corners = (0..8).map(|mask| {
                    let [a, b, c] = std::array::from_fn(|i| {
                        if mask & (1 << i) == 0 {
                            first[i]
                        } else {
                            second[i]
                        }
                    });
                    x * a + y * b + z * c + k
                });
                let lo = corners.clone().min().unwrap();
                let hi = corners.max().unwrap();
                let relation = if hi < 0 {
                    PlaneAabbRelation::Below
                } else if lo > 0 {
                    PlaneAabbRelation::Above
                } else {
                    PlaneAabbRelation::Intersecting
                };
                for policy in [PredicatePolicy::STRICT, APPROX] {
                    let (a, b) = (point(first), point(second));
                    let report = crate::classify_plane_aabb3_report(&plane, &a, &b, policy)
                        .value()
                        .unwrap();
                    assert_eq!(report.lower_value, Real::from(lo));
                    assert_eq!(report.upper_value, Real::from(hi));
                    assert_eq!(report.relation, relation);
                    assert!(report.support_points.is_some());
                    assert_eq!(
                        report.validate_against_sources(&plane, &a, &b, policy),
                        PredicateOutcome::decided(Ok(()), Certainty::Exact, Escalation::Exact)
                    );
                }
            }
        }
    }

    /// A rational box needs three axis orders and two plane evaluations.
    /// Local validation adds one order, and source replay repeats the scan.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn plane_box_trace_counts_include_replay() {
        let _guard = dispatch_trace_test_lock().lock().unwrap();
        let plane = Plane3::new(p3(1.0, -2.0, 1.0), Real::from(-1));
        let a = p3(0.0, 0.0, 0.0);
        let b = p3(2.0, 2.0, 2.0);
        for policy in [PredicatePolicy::STRICT, APPROX] {
            hyperreal::dispatch_trace::reset();
            hyperreal::dispatch_trace::with_recording(|| {
                let report = crate::classify_plane_aabb3_report(&plane, &a, &b, policy)
                    .value()
                    .unwrap();
                assert_eq!(
                    report
                        .validate_against_sources(&plane, &a, &b, policy)
                        .value(),
                    Some(Ok(()))
                );
            });
            let trace = hyperreal::dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hyperlimit", "classify_plane_aabb3", "term-interval"),
                2
            );
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                7
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                6
            );
        }
    }
}
