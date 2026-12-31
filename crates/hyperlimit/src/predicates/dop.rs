//! Directional support slabs, indexed witnesses, and conservative projection classifiers.
//!
//! Slabs encode `min <= axis . point <= max` using unnormalized functionals.
//! General carriers retain bounds and optional indices; witnessed carriers also
//! retain point copies and caller-declared projection margins. Bounds are exact
//! scalar expressions, while selection/classification certainty depends on policy.
//! Build, refresh, replay and query outcomes carry local receipts. Keep the outcome
//! alongside its carrier or report when a later operation needs that provenance.
//!
//! Box queries test per-axis interval overlap; nonseparation need not imply a
//! common spatial point. Plane queries use carrier and closed-side halfspace
//! feasibility, inheriting its certificate limitations. Empty general carriers
//! classify as Degenerate. Failure to reserve slabs, enclosures, undo records, box reports
//! or plane rows returns [`crate::RefinementNeed::StorageUnavailable`] at
//! [`crate::Escalation::Undecided`] on predicate paths. Raw conversion returns
//! [`std::collections::TryReserveError`]. These checks do not cover allocations inside scalars,
//! derived clones or the feasibility solver, or impose a total work bound.

use crate::predicate::{PredicatePolicy, RefinementNeed};
use crate::predicates::convex::ConvexContacts;
use crate::predicates::decision::{DecisionTrace, UnknownDecision, decided, max_stage};
use core::cmp::Ordering;
use std::collections::TryReserveError;

use hyperreal::Real;

use crate::classify::{
    ConvexPointLocation, HalfspaceFeasibility, SupportDopPlaneRelation, SupportDopRelation,
};
use crate::geometry::{Plane3, Point3};
use crate::predicate::{Certainty, Escalation, PredicateOutcome};
use crate::predicates::halfspace::{
    HalfspaceFeasibilityReport, classify_halfspace_feasibility3_with_policy,
};
use crate::predicates::order::compare_reals_with_policy;
use crate::real::{add_ref, mul_ref, sub_ref};

/// A refused row allocation supplies no evidence about the geometry.
const STORAGE_UNAVAILABLE: UnknownDecision = UnknownDecision {
    needed: RefinementNeed::StorageUnavailable,
    stage: Escalation::Undecided,
};

/// Reserve a known row count before filling the vector. A capacity overflow
/// or allocator refusal leaves the caller without a partially filled buffer.
fn reserved_rows<T>(count: usize) -> Result<Vec<T>, TryReserveError> {
    let mut rows = Vec::new();
    rows.try_reserve_exact(count)?;
    Ok(rows)
}

/// Integer coefficients of an unnormalized support functional `axis . point`.
///
/// Scaling an axis scales its projection bounds and margins; these are not
/// Euclidean distances unless the axis is unit length. Construction stores any
/// coefficients, including zero; [`Self::validate`] checks nonzeroness separately.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SupportDopAxis3 {
    /// Integer coefficients of the support direction.
    pub direction: [i64; 3],
}

impl SupportDopAxis3 {
    /// Store integer coefficients without checking nonzeroness or normalizing the direction.
    pub const fn new(direction: [i64; 3]) -> Self {
        Self { direction }
    }

    /// Return whether this axis has at least one nonzero coefficient.
    pub const fn is_nonzero(self) -> bool {
        self.direction[0] != 0 || self.direction[1] != 0 || self.direction[2] != 0
    }

    /// Validate that the direction can define a support functional.
    pub fn validate(self) -> Result<(), SupportDopValidationError> {
        if self.is_nonzero() {
            Ok(())
        } else {
            Err(SupportDopValidationError::ZeroAxis)
        }
    }

    /// Convert coefficients exactly to the general point-vector carrier, without validation.
    pub fn to_point3(self) -> Point3 {
        Point3::new(
            Real::from(self.direction[0]),
            Real::from(self.direction[1]),
            Real::from(self.direction[2]),
        )
    }

    /// Three axes that produce the same six planes as an exact AABB.
    pub const fn orthogonal_axes() -> [Self; 3] {
        [
            Self::new([1, 0, 0]),
            Self::new([0, 1, 0]),
            Self::new([0, 0, 1]),
        ]
    }

    /// Thirteen axes for a 26-DOP over axis, face-diagonal, and body-diagonal
    /// support directions.
    pub const fn kdop26_axes() -> [Self; 13] {
        [
            Self::new([1, 0, 0]),
            Self::new([0, 1, 0]),
            Self::new([0, 0, 1]),
            Self::new([1, 1, 0]),
            Self::new([1, -1, 0]),
            Self::new([1, 0, 1]),
            Self::new([1, 0, -1]),
            Self::new([0, 1, 1]),
            Self::new([0, 1, -1]),
            Self::new([1, 1, 1]),
            Self::new([1, 1, -1]),
            Self::new([1, -1, 1]),
            Self::new([-1, 1, 1]),
        ]
    }
}

/// Caller-declared origin of a support projection margin.
///
/// These tags record a claimed loss model; they do not measure adapter error or
/// prove that a supplied margin bounds it. Exact finite-float import alone does
/// not require a lossy tag.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SupportDopExpansionKind {
    /// Declares no source-loss expansion; the tag itself does not prove fidelity.
    None,
    /// Declares loss through an adapter; no numeric error is inferred from the tag.
    LossyAdapter,
    /// Declares integer-grid rounding; callers supply a margin in projection units.
    IntegerGridRounding,
}

/// Caller-supplied expansion metadata in unnormalized projection units.
///
/// All slabs use the same scalar margin. Validation checks sign/count consistency,
/// not whether the margin encloses source loss. Fields are mutable and carry no
/// certainty receipt; revalidate after changes.
#[derive(Clone, Debug, PartialEq)]
pub struct SupportDopExpansionReport {
    /// Expansion source category.
    pub kind: SupportDopExpansionKind,
    /// Number of axes covered by this report.
    pub axis_count: usize,
    /// Declared expanded count: zero for None-kind and axis_count for other kinds.
    pub expanded_slabs: usize,
    /// Scalar projection margin subtracted/added on each side; sign and adequacy are unchecked on storage.
    pub expansion: Real,
}

impl SupportDopExpansionReport {
    /// Build a zero-margin report with no expanded slabs; this records a claim, not a proof of source fidelity.
    pub fn exact(axis_count: usize) -> Self {
        Self {
            kind: SupportDopExpansionKind::None,
            axis_count,
            expanded_slabs: 0,
            expansion: Real::from(0),
        }
    }

    /// Store a grid-rounding margin for every axis without validating its sign or adequacy.
    pub fn integer_grid_rounding(axis_count: usize, expansion: Real) -> Self {
        Self {
            kind: SupportDopExpansionKind::IntegerGridRounding,
            axis_count,
            expanded_slabs: axis_count,
            expansion,
        }
    }

    /// Mark every axis as lossy with a zero numeric margin; no error bound is inferred.
    pub fn lossy_adapter(axis_count: usize) -> Self {
        Self {
            kind: SupportDopExpansionKind::LossyAdapter,
            axis_count,
            expanded_slabs: axis_count,
            expansion: Real::from(0),
        }
    }

    /// Replay the margin sign and kind/count checks. A decided result carries the
    /// weakest consumed certainty. An unresolved comparison retains its refinement
    /// need and stage. An approximate success can hide a negative margin.
    /// [`WitnessedSupportSlab3::expanded_bounds`] checks the sign again
    /// without a terminal approximation. Adequacy for external rounding loss
    /// requires separate evidence.
    pub fn replay(
        &self,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<(), SupportDopValidationError>> {
        let mut replay = DecisionTrace::default();
        let result = self.check(policy, &mut replay);
        finish_replay(replay, result)
    }

    /// Check nonnegativity before the kind-specific consistency rules.
    fn check(
        &self,
        policy: PredicatePolicy,
        replay: &mut DecisionTrace,
    ) -> Result<(), ReplayFailure<SupportDopValidationError>> {
        let zero = Real::zero();
        if decided(
            compare_reals_with_policy(&self.expansion, &zero, policy),
            replay,
        )? == Ordering::Less
        {
            return Err(ReplayFailure::Invalid(
                SupportDopValidationError::NegativeExpansion,
            ));
        }
        match self.kind {
            SupportDopExpansionKind::None => {
                if self.expanded_slabs != 0
                    || decided(
                        compare_reals_with_policy(&self.expansion, &zero, policy),
                        replay,
                    )? != Ordering::Equal
                {
                    return Err(ReplayFailure::Invalid(
                        SupportDopValidationError::ExpansionKindMismatch,
                    ));
                }
            }
            SupportDopExpansionKind::LossyAdapter
            | SupportDopExpansionKind::IntegerGridRounding => {
                if self.expanded_slabs != self.axis_count {
                    return Err(ReplayFailure::Invalid(
                        SupportDopValidationError::ExpansionKindMismatch,
                    ));
                }
            }
        }
        Ok(())
    }
}

/// Retained source index, point copy, and unnormalized projection expression.
///
/// Public fields can be inconsistent. This record alone proves neither source
/// identity nor extremality; witnessed-DOP validation checks those relationships
/// under its supplied policy.
#[derive(Clone, Debug, PartialEq)]
pub struct SupportWitness3 {
    /// Source point index that witnesses the retained support distance.
    pub vertex: usize,
    /// Exact point copied from the source point set at construction time.
    pub point: Point3,
    /// Retained axis dot-product expression, not a normalized Euclidean distance.
    pub distance: Real,
}

/// Integer-axis candidates with source point copies and raw projection bounds.
///
/// A terminal tie can hide a strict improvement. Use [`Self::to_support_slab3`]
/// for the enclosing interval and its proved indices. The public candidates
/// describe policy selection and may differ from those extrema. Construct with
/// [`WitnessedSupportDop3::build`] and replay after editing any public field.
#[derive(Clone, Debug, PartialEq)]
pub struct WitnessedSupportSlab3 {
    /// Integer direction used by this support functional.
    pub axis: SupportDopAxis3,
    /// Selected lower candidate, qualified by the containing DOP's outcome.
    pub min: SupportWitness3,
    /// Selected upper candidate, subject to the same qualification.
    pub max: SupportWitness3,
    /// Independent bounds when final witness validation consumed a terminal
    /// comparison. Otherwise the candidates themselves establish both bounds.
    enclosure: Option<Box<ProjectionBounds>>,
}

impl WitnessedSupportSlab3 {
    /// Borrow the raw interval and return only indices proved to attain its bounds.
    fn bounds(&self) -> [(&Real, Option<usize>); 2] {
        match self.enclosure.as_deref() {
            Some([(lo, i), (hi, j)]) => [(lo, *i), (hi, *j)],
            None => [
                (&self.min.distance, Some(self.min.vertex)),
                (&self.max.distance, Some(self.max.vertex)),
            ],
        }
    }

    /// Start a candidate edit without copying the old enclosure. Final
    /// validation derives it afresh and the undo log owns the original.
    fn candidates(&self) -> Self {
        Self {
            axis: self.axis,
            min: self.min.clone(),
            max: self.max.clone(),
            enclosure: None,
        }
    }

    /// Allocate the pair only for a qualified slab. Exact reservation lets
    /// the boxed array take the two entries without growing the buffer.
    fn store_enclosure(bounds: ProjectionBounds) -> Result<Box<ProjectionBounds>, UnknownDecision> {
        let mut rows = reserved_rows(bounds.len()).map_err(|_| STORAGE_UNAVAILABLE)?;
        rows.extend(bounds);
        Ok(rows
            .try_into()
            .expect("the two projection bounds fill the array"))
    }

    /// Validate candidates with a fresh trace so a qualified margin, earlier
    /// axis or discarded candidate alone cannot trigger a second reduction.
    /// Merge even a rejected validation into the operation's receipt.
    fn checked_enclosure(
        &self,
        points: &[Point3],
        policy: PredicatePolicy,
        replay: &mut DecisionTrace,
    ) -> Result<Option<ProjectionBounds>, ReplayFailure<SupportDopValidationError>> {
        let mut local = DecisionTrace::default();
        let result = validate_witnessed_slab(self, points, policy, &mut local);
        absorb_trace(
            &mut replay.certainty,
            &mut replay.stage,
            local.certainty,
            local.stage,
        );
        result?;
        if local.certainty == Certainty::Approximate {
            Ok(Some(projection_bounds(
                &self.axis.to_point3(),
                points,
                0,
                policy,
                replay,
            )?))
        } else {
            Ok(None)
        }
    }

    /// Return the lower and upper projections after applying a certified margin.
    ///
    /// A terminal tie cannot authorize expansion. Even when the policy allows
    /// approximation, the margin must be provably nonnegative and a report
    /// declaring no expansion must have a proved zero margin. An unresolved
    /// comparison returns its refinement need. A zero axis, a report covering
    /// no axes, or inconsistent metadata produces a validation error.
    ///
    /// The receipt covers these checks only. A single slab cannot verify the
    /// containing carrier's axis count, the source witnesses or the adequacy
    /// of the margin for adapter loss. Retain the construction receipt and
    /// use [`WitnessedSupportDop3::replay`] after edits.
    pub fn expanded_bounds(
        &self,
        report: &SupportDopExpansionReport,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<[Real; 2], SupportDopValidationError>> {
        let mut trace = DecisionTrace::default();
        let result = self
            .axis
            .validate()
            .map_err(ReplayFailure::Invalid)
            .and_then(|()| {
                if report.axis_count == 0 {
                    return Err(ReplayFailure::Invalid(
                        SupportDopValidationError::ExpansionAxisCountMismatch,
                    ));
                }
                report.check(policy.certified_only(), &mut trace)?;
                let [(lower, _), (upper, _)] = self.bounds();
                Ok([lower - &report.expansion, upper + &report.expansion])
            });
        finish_replay(trace, result)
    }

    /// Copy the axis, raw bounds, and proved indices to a classifier slab.
    /// Bounds from unresolved choices may have no attaining index on record.
    ///
    /// Point copies and expansion metadata are omitted, and no margin is applied.
    /// The conversion performs no validation and does not establish source fidelity.
    pub fn to_support_slab3(&self) -> SupportSlab3 {
        let [(min, min_witness), (max, max_witness)] = self.bounds();
        SupportSlab3 {
            axis: self.axis.to_point3(),
            min: min.clone(),
            max: max.clone(),
            min_witness,
            max_witness,
        }
    }
}

/// Support bounds with indexed source-point copies and declared expansion metadata.
///
/// Retain the outcome of construction or refresh for its selection certainty.
/// Public fields allow edits. Replay against the source points to establish the
/// current bounds and indexed witnesses under a supplied policy.
#[derive(Clone, Debug, PartialEq)]
pub struct WitnessedSupportDop3 {
    /// Number of points summarized by this object.
    pub vertex_count: usize,
    /// One min/max support slab per retained axis.
    pub slabs: Vec<WitnessedSupportSlab3>,
    /// Conservative adapter/rounding expansion metadata.
    pub expansion: SupportDopExpansionReport,
}

impl WitnessedSupportDop3 {
    /// Select minimum and maximum witnesses on each supplied nonzero integer axis,
    /// then check the selected bounds against every source point. Both slices must
    /// be nonempty. Equal projections leave the existing candidate in place.
    ///
    /// If final validation needs a terminal decision, a second, balanced
    /// reduction retains both alternatives for each unresolved extremum.
    /// This adds linear work and logarithmic split depth on that axis,
    /// excluding scalar evaluation and expression storage.
    ///
    /// Pass `None` for zero expansion. A supplied report declares one common margin
    /// in projection units. Bounds store the raw extrema. The outcome includes the
    /// qualification of candidate selection, margin checks and full-source validation.
    /// Keep it when later decisions depend on this construction. Failure to reserve
    /// slabs or their optional enclosures returns [`RefinementNeed::StorageUnavailable`]
    /// without a carrier.
    ///
    /// ```
    /// use hyperlimit::{Certainty, Point3, PredicateOutcome, PredicatePolicy,
    ///                  SupportDopAxis3, WitnessedSupportDop3};
    ///
    /// let points = [Point3::new(3.into(), 0.into(), 0.into()),
    ///               Point3::new((-2).into(), 1.into(), 0.into())];
    /// let axes = [SupportDopAxis3::new([1, 0, 0])];
    /// let outcome = WitnessedSupportDop3::build(&points, &axes, None, PredicatePolicy::STRICT);
    /// match outcome {
    ///     PredicateOutcome::Decided {
    ///         value: Ok(dop), certainty: Certainty::Exact | Certainty::Filtered, ..
    ///     } => assert_eq!((dop.slabs[0].min.vertex, dop.slabs[0].max.vertex), (1, 0)),
    ///     other => panic!("expected certified integer extrema, got {other:?}"),
    /// }
    /// ```
    pub fn build(
        points: &[Point3],
        axes: &[SupportDopAxis3],
        expansion: Option<SupportDopExpansionReport>,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<Self, SupportDopValidationError>> {
        let mut replay = DecisionTrace::default();
        let result = Self::build_checked(
            points,
            axes,
            expansion.unwrap_or_else(|| SupportDopExpansionReport::exact(axes.len())),
            policy,
            &mut replay,
        );
        finish_replay(replay, result)
    }

    /// Check dimensions and margin metadata, select candidates, then replay all their evidence.
    fn build_checked(
        points: &[Point3],
        axes: &[SupportDopAxis3],
        expansion: SupportDopExpansionReport,
        policy: PredicatePolicy,
        replay: &mut DecisionTrace,
    ) -> Result<Self, ReplayFailure<SupportDopValidationError>> {
        if points.is_empty() {
            return Err(ReplayFailure::Invalid(
                SupportDopValidationError::EmptyPointSet,
            ));
        }
        if axes.is_empty() {
            return Err(ReplayFailure::Invalid(
                SupportDopValidationError::EmptyAxisSet,
            ));
        }
        if expansion.axis_count != axes.len() {
            return Err(ReplayFailure::Invalid(
                SupportDopValidationError::ExpansionAxisCountMismatch,
            ));
        }
        expansion.check(policy, replay)?;
        let mut slabs = Vec::new();
        for &axis in axes {
            let slab = compute_witnessed_slab(points, axis, policy, replay)?;
            if slabs.is_empty() {
                // Preserve rejection of an invalid first axis before requesting storage.
                slabs
                    .try_reserve_exact(axes.len())
                    .map_err(|_| STORAGE_UNAVAILABLE)?;
            }
            slabs.push(slab);
        }
        let mut support = Self {
            vertex_count: points.len(),
            slabs,
            expansion,
        };
        support.check_header(points, policy, replay)?;
        for slab in &mut support.slabs {
            slab.enclosure = slab
                .checked_enclosure(points, policy, replay)?
                .map(WitnessedSupportSlab3::store_enclosure)
                .transpose()?;
        }
        Ok(support)
    }

    /// Convert raw slabs to a predicate carrier without applying expansion margins.
    ///
    /// Drops witness point copies and expansion metadata. The resulting carrier's
    /// source point count is zero, as for any [`SupportDop3::from_slabs`] construction.
    /// No validation or certainty transport is performed. Returns the reservation
    /// error if the raw slab vector cannot be allocated. The source remains intact.
    pub fn to_support_dop3(&self) -> Result<SupportDop3, TryReserveError> {
        let mut slabs = reserved_rows(self.slabs.len())?;
        slabs.extend(
            self.slabs
                .iter()
                .map(WitnessedSupportSlab3::to_support_slab3),
        );
        Ok(SupportDop3::from_slabs(slabs))
    }

    /// Check dimensions, expansion metadata, retained point copies, projected distances
    /// and extremality against every source point. Each point copy must structurally
    /// match the indexed source, even if a different expression denotes the same coordinates.
    /// Rebuilding an enclosure must reproduce its expressions and optional
    /// indices structurally. A change in source, policy or available proof
    /// can require refresh even when the mathematical extrema agree.
    /// Both success and a specific mismatch carry the local predicate receipt. An
    /// unresolved required comparison returns its original need and stage.
    pub fn replay(
        &self,
        points: &[Point3],
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<(), SupportDopValidationError>> {
        let mut replay = DecisionTrace::default();
        let result = self
            .check_header(points, policy, &mut replay)
            .and_then(|()| {
                for slab in &self.slabs {
                    if slab
                        .checked_enclosure(points, policy, &mut replay)?
                        .as_ref()
                        != slab.enclosure.as_deref()
                    {
                        return Err(ReplayFailure::Invalid(
                            SupportDopValidationError::EnclosureMismatch,
                        ));
                    }
                }
                Ok(())
            });
        finish_replay(replay, result)
    }

    /// Check source and slab counts and the common margin before validating axes.
    fn check_header(
        &self,
        points: &[Point3],
        policy: PredicatePolicy,
        replay: &mut DecisionTrace,
    ) -> Result<(), ReplayFailure<SupportDopValidationError>> {
        if points.is_empty() {
            return Err(ReplayFailure::Invalid(
                SupportDopValidationError::EmptyPointSet,
            ));
        }
        if self.slabs.is_empty() {
            return Err(ReplayFailure::Invalid(
                SupportDopValidationError::EmptyAxisSet,
            ));
        }
        if self.vertex_count != points.len() {
            return Err(ReplayFailure::Invalid(
                SupportDopValidationError::VertexCountMismatch,
            ));
        }
        if self.expansion.axis_count != self.slabs.len() {
            return Err(ReplayFailure::Invalid(
                SupportDopValidationError::ExpansionAxisCountMismatch,
            ));
        }
        self.expansion.check(policy, replay)
    }

    /// Refresh changed extrema and validate all axes against the full point set.
    /// A changed witness triggers an axis rebuild. Other changed points may extend
    /// a bound. Duplicate indices are counted as supplied. On success the counters
    /// describe these updates and the outcome qualifies selection and validation.
    ///
    /// Rejection, an unresolved required comparison or failure to reserve an
    /// enclosure or undo entry restores every previous slab. Storage failure returns
    /// [`RefinementNeed::StorageUnavailable`]. The log grows only for changed
    /// axes, once per axis even if both extrema change.
    /// Full-source validation can rebuild an enclosure even with an empty
    /// change list. This counts as a rebuild if neither candidate changed.
    /// Keep earlier receipts for inherited source provenance.
    pub fn refresh(
        &mut self,
        points: &[Point3],
        changed_vertices: &[usize],
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<SupportDopRefreshReport, SupportDopValidationError>> {
        let mut replay = DecisionTrace::default();
        let result = self.refresh_checked(points, changed_vertices, policy, &mut replay);
        finish_replay(replay, result)
    }

    /// Keep previous values for touched axes until full-source validation has succeeded.
    fn refresh_checked(
        &mut self,
        points: &[Point3],
        changed_vertices: &[usize],
        policy: PredicatePolicy,
        replay: &mut DecisionTrace,
    ) -> Result<SupportDopRefreshReport, ReplayFailure<SupportDopValidationError>> {
        let mut previous = Vec::new();
        let result = self
            .update_slabs(points, changed_vertices, policy, replay, &mut previous)
            .and_then(|mut report| {
                self.check_header(points, policy, replay)?;
                // Candidate edits form a sorted prefix. Later enclosure-only edits
                // append to the log and must never replace the original undo entry.
                let candidate_edits = previous.len();
                for (index, slab) in self.slabs.iter_mut().enumerate() {
                    let enclosure = slab.checked_enclosure(points, policy, replay)?;
                    if enclosure.as_ref() == slab.enclosure.as_deref() {
                        continue;
                    }
                    let enclosure = enclosure
                        .map(WitnessedSupportSlab3::store_enclosure)
                        .transpose()?;
                    if previous[..candidate_edits]
                        .binary_search_by_key(&index, |(i, _)| *i)
                        .is_err()
                    {
                        previous.try_reserve(1).map_err(|_| STORAGE_UNAVAILABLE)?;
                        let replacement = slab.candidates();
                        previous.push((index, std::mem::replace(slab, replacement)));
                        report.axes_unchanged -= 1;
                        report.axes_rebuilt += 1;
                    }
                    slab.enclosure = enclosure;
                }
                Ok(report)
            });
        if result.is_err() {
            for (index, slab) in previous {
                self.slabs[index] = slab;
            }
        }
        result
    }

    /// Rebuild invalidated axes and extend other extrema, saving each changed slab once.
    fn update_slabs(
        &mut self,
        points: &[Point3],
        changed_vertices: &[usize],
        policy: PredicatePolicy,
        replay: &mut DecisionTrace,
        previous: &mut Vec<(usize, WitnessedSupportSlab3)>,
    ) -> Result<SupportDopRefreshReport, ReplayFailure<SupportDopValidationError>> {
        if self.vertex_count != points.len() {
            return Err(ReplayFailure::Invalid(
                SupportDopValidationError::VertexCountMismatch,
            ));
        }
        if self.expansion.axis_count != self.slabs.len() {
            return Err(ReplayFailure::Invalid(
                SupportDopValidationError::ExpansionAxisCountMismatch,
            ));
        }
        for &vertex in changed_vertices {
            if vertex >= points.len() {
                return Err(ReplayFailure::Invalid(
                    SupportDopValidationError::ChangedVertexOutOfRange,
                ));
            }
        }

        let mut report = SupportDopRefreshReport {
            changed_vertices: changed_vertices.len(),
            axis_count: self.slabs.len(),
            axes_rebuilt: 0,
            axes_extended: 0,
            axes_unchanged: 0,
            invalidated_witness_axes: 0,
        };

        for (index, slab) in self.slabs.iter_mut().enumerate() {
            let witness_invalidated = changed_vertices
                .iter()
                .any(|&vertex| vertex == slab.min.vertex || vertex == slab.max.vertex);
            let updated = if witness_invalidated {
                let updated = compute_witnessed_slab(points, slab.axis, policy, replay)?;
                report.axes_rebuilt += 1;
                report.invalidated_witness_axes += 1;
                updated
            } else {
                let mut extended = None;
                for &vertex in changed_vertices {
                    let distance = support_distance_on_integer_axis(&points[vertex], slab.axis);
                    let current = extended.as_ref().unwrap_or(slab);
                    if matches!(
                        candidate_order(&distance, &current.min.distance, policy, replay),
                        Some(Ordering::Less)
                    ) {
                        extended.get_or_insert_with(|| slab.candidates()).min =
                            support_witness(vertex, &points[vertex], distance.clone());
                    }
                    let current = extended.as_ref().unwrap_or(slab);
                    if matches!(
                        candidate_order(&distance, &current.max.distance, policy, replay),
                        Some(Ordering::Greater)
                    ) {
                        extended.get_or_insert_with(|| slab.candidates()).max =
                            support_witness(vertex, &points[vertex], distance);
                    }
                }
                let Some(updated) = extended else {
                    report.axes_unchanged += 1;
                    continue;
                };
                report.axes_extended += 1;
                updated
            };

            // No fallible work may separate replacement from recording the old slab.
            previous.try_reserve(1).map_err(|_| STORAGE_UNAVAILABLE)?;
            previous.push((index, std::mem::replace(slab, updated)));
        }

        Ok(report)
    }
}

/// Counts from a completed witnessed-DOP refresh, not a work or timing measurement.
///
/// Rebuilt, extended, and unchanged axes partition the visited slabs on success.
/// Final full-source validation is additional work and is not counted here.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SupportDopRefreshReport {
    /// Length of the supplied index list, including duplicates.
    pub changed_vertices: usize,
    /// Number of support axes retained by the k-DOP.
    pub axis_count: usize,
    /// Axes with invalidated candidates or an enclosure-only change.
    pub axes_rebuilt: usize,
    /// Axes updated in place because a changed non-witness became more
    /// extreme.
    pub axes_extended: usize,
    /// Axes untouched after evaluating changed non-witness points.
    pub axes_unchanged: usize,
    /// Axes whose retained support witness was explicitly invalidated.
    pub invalidated_witness_axes: usize,
}

/// Witnessed-DOP construction, refresh, or validation failure.
///
/// On the receipt-bearing interfaces, rejected inputs and inconsistent evidence
/// are decided errors. Required unresolved comparisons and refused slab, enclosure or
/// undo storage are returned separately as [`PredicateOutcome::Unknown`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SupportDopValidationError {
    /// No source points were supplied.
    EmptyPointSet,
    /// No support axes were supplied.
    EmptyAxisSet,
    /// An axis direction was zero.
    ZeroAxis,
    /// Retained point count disagrees with the source point count.
    VertexCountMismatch,
    /// Expansion report axis count disagrees with the slab count.
    ExpansionAxisCountMismatch,
    /// A support witness points outside the source point slice.
    WitnessOutOfRange,
    /// The retained point copy differs under Point3 PartialEq from its indexed source.
    WitnessPointMismatch,
    /// Recomputed projection differs from the recorded value.
    WitnessDistanceMismatch,
    /// A min witness is not minimal for its axis.
    WitnessNotMinimal,
    /// A max witness is not maximal for its axis.
    WitnessNotMaximal,
    /// Replayed projection bounds or attaining indices differ from the retained enclosure.
    EnclosureMismatch,
    /// Margin comparison is negative under the supplied policy.
    NegativeExpansion,
    /// Expansion kind, slab count, or zero-expansion state is contradictory.
    ExpansionKindMismatch,
    /// A changed point index is outside the source point slice.
    ChangedVertexOutOfRange,
}

/// One unnormalized directional interval `min <= axis . point <= max`.
///
/// Public bounds and optional source indices carry no source points or certainty
/// receipts. General slab classification checks bound ordering, not axis
/// nonzeroness, witness validity, or joint feasibility of all slabs.
#[derive(Clone, Debug, PartialEq)]
pub struct SupportSlab3 {
    /// Projection direction used by this slab.
    pub axis: Point3,
    /// Minimum exact projection value.
    pub min: Real,
    /// Maximum exact projection value.
    pub max: Real,
    /// Source index attaining [`Self::min`] if selected. Explicit slabs
    /// and extrema built from unresolved choices can lack an index.
    pub min_witness: Option<usize>,
    /// Source index attaining [`Self::max`] if selected. Explicit slabs
    /// and extrema built from unresolved choices can lack an index.
    pub max_witness: Option<usize>,
}

impl SupportSlab3 {
    /// Store an axis and explicit bounds with no witness indices or validation.
    ///
    /// Classification checks bound ordering as visited, but does not reject a zero
    /// axis. Use [`SupportDop3::from_points`] to select bounds and retain source indices;
    /// keep that constructor's outcome receipt separately.
    pub fn new(axis: Point3, min: Real, max: Real) -> Self {
        Self {
            axis,
            min,
            max,
            min_witness: None,
            max_witness: None,
        }
    }

    /// Return the exact projection `axis . point`.
    pub fn project_point(&self, point: &Point3) -> Real {
        project_point_on_axis(&self.axis, point)
    }
}

/// Stop on a proved violation, an undecided comparison or a storage refusal.
/// Each outcome rolls back a pending refresh.
enum ReplayFailure<E> {
    /// A structural check or a decided predicate refuted the evidence.
    Invalid(
        /// Diagnostic for the rejected input or inconsistent field.
        E,
    ),
    /// Preserve the first required refusal, including its refinement need.
    Unknown(
        /// Child refinement need and stage before receipt aggregation.
        UnknownDecision,
    ),
}

impl<E> From<UnknownDecision> for ReplayFailure<E> {
    /// Propagate a child refusal without manufacturing a field error.
    fn from(unknown: UnknownDecision) -> Self {
        Self::Unknown(unknown)
    }
}

/// Attach the aggregate receipt to success and proved mismatch. A refusal
/// keeps the stage of the child that blocked this replay.
fn finish_replay<T, E>(
    trace: DecisionTrace,
    result: Result<T, ReplayFailure<E>>,
) -> PredicateOutcome<Result<T, E>> {
    let value = match result {
        Ok(value) => Ok(value),
        Err(ReplayFailure::Invalid(error)) => Err(error),
        Err(ReplayFailure::Unknown(unknown)) => return unknown.into_outcome(),
    };
    PredicateOutcome::decided(value, trace.certainty, trace.stage)
}

/// Diagnostics for the retained box report and its source comparison.
///
/// Local validation checks interval relations, not that the intervals were produced
/// by a particular source box. Source replay recomputes those relations.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SupportDopAabb3ValidationError {
    /// An empty retained DOP did not report the structural degenerate relation.
    EmptyDopRelationMismatch,
    /// A report item is not the next prefix slab tested by the classifier.
    SlabIndexMismatch,
    /// Invalid bounds lack a Degenerate relation.
    SlabBoundsInvalid,
    /// A valid retained slab is missing its exact query projection interval.
    MissingQueryInterval,
    /// A degenerate retained slab unexpectedly carries a query projection.
    DegenerateSlabHasQueryInterval,
    /// Retained query order is inverted.
    QueryIntervalInvalid,
    /// Interval replay yields a different per-slab relation.
    SlabRelationMismatch,
    /// The first separating or degenerate slab does not match the terminal id.
    TerminalSlabMismatch,
    /// A non-terminal report does not cover every retained slab.
    MissingSlabEvidence,
    /// The retained slab relations derive a different coarse relation.
    RelationMismatch,
    /// Source recomputation gives a different report.
    SourceReplayMismatch,
}

/// Copied slab and selected query interval for one visited projection axis.
///
/// Fields contain no local certainty or source-box identity. They are mutable
/// claims until checked; local validation cannot reconstruct a source box from
/// this record.
#[derive(Clone, Debug, PartialEq)]
pub struct SupportDopAabb3SlabReport {
    /// Index of the retained slab tested by this report item.
    pub slab_index: usize,
    /// Copied retained slab used by local replay; its source relationship is not stored.
    pub slab: SupportSlab3,
    /// Selected minimum AABB projection; absent when invalid bounds terminate before projection.
    pub query_min: Option<Real>,
    /// Selected maximum AABB projection; absent for an invalid terminal slab.
    pub query_max: Option<Real>,
    /// Relation derived from this slab alone.
    pub relation: SupportDopRelation,
}

/// Visited slab prefix and derived conservative AABB relation.
///
/// A separating or invalid slab terminates the prefix; otherwise every slab is
/// included. The enclosing PredicateOutcome carries operation certainty, which
/// this record does not store. Nonseparation and BoundaryTouch describe interval
/// relations and need not establish a common spatial intersection point.
#[derive(Clone, Debug, PartialEq)]
pub struct SupportDopAabb3Report {
    /// Coarse relation derived from the retained slab evidence.
    pub relation: SupportDopRelation,
    /// Number of slabs retained by the source DOP.
    pub slab_count: usize,
    /// First slab that decided [`SupportDopRelation::Separated`] or
    /// [`SupportDopRelation::Degenerate`], when classification stopped early.
    pub terminal_slab: Option<usize>,
    /// Prefix of visited slab reports.
    pub slab_reports: Vec<SupportDopAabb3SlabReport>,
}

impl SupportDopAabb3Report {
    /// Check the visited slab prefix, its query intervals and the coarse box relation.
    /// With `Some((dop, min, max))`, recompute the report from that box and compare
    /// the complete retained values. Local replay alone accepts internally consistent
    /// projections without establishing their source box, axes or witness indices.
    ///
    /// Source comparison uses structural equality of retained expressions.
    /// Mathematically equal scalars with different representations can give a
    /// source mismatch.
    ///
    /// Both success and a specific mismatch carry the weakest consumed certainty
    /// and highest stage. An undecided child returns its original need and stage.
    /// A refused report buffer propagates [`RefinementNeed::StorageUnavailable`].
    /// These describe this replay. Keep the construction outcome for its provenance.
    pub fn replay(
        &self,
        sources: Option<(&SupportDop3, &Point3, &Point3)>,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<(), SupportDopAabb3ValidationError>> {
        let mut replay = DecisionTrace::default();
        let result = self.check(sources, policy, &mut replay);
        finish_replay(replay, result)
    }

    /// Run local checks first. When sources are supplied, include their
    /// classification in the same receipt before comparing the retained values.
    fn check(
        &self,
        sources: Option<(&SupportDop3, &Point3, &Point3)>,
        policy: PredicatePolicy,
        replay: &mut DecisionTrace,
    ) -> Result<(), ReplayFailure<SupportDopAabb3ValidationError>> {
        self.check_local(policy, replay)?;
        if let Some((dop, min, max)) = sources {
            let fresh = decided(dop.classify_aabb3_report(min, max, policy), replay)?;
            if &fresh != self {
                return Err(ReplayFailure::Invalid(
                    SupportDopAabb3ValidationError::SourceReplayMismatch,
                ));
            }
        }
        Ok(())
    }

    /// Inspect the retained report in classifier order and stop at the first failed check.
    fn check_local(
        &self,
        policy: PredicatePolicy,
        replay: &mut DecisionTrace,
    ) -> Result<(), ReplayFailure<SupportDopAabb3ValidationError>> {
        if self.slab_count == 0 {
            return if self.relation == SupportDopRelation::Degenerate
                && self.terminal_slab.is_none()
                && self.slab_reports.is_empty()
            {
                Ok(())
            } else {
                Err(ReplayFailure::Invalid(
                    SupportDopAabb3ValidationError::EmptyDopRelationMismatch,
                ))
            };
        }

        let mut boundary = false;
        let mut derived_relation = None;
        for (position, slab_report) in self.slab_reports.iter().enumerate() {
            if slab_report.slab_index != position || position >= self.slab_count {
                return Err(ReplayFailure::Invalid(
                    SupportDopAabb3ValidationError::SlabIndexMismatch,
                ));
            }

            let slab_bounds_valid =
                decided(validate_slab_bounds(&slab_report.slab, policy), replay)?;

            if !slab_bounds_valid {
                if slab_report.relation != SupportDopRelation::Degenerate {
                    return Err(ReplayFailure::Invalid(
                        SupportDopAabb3ValidationError::SlabBoundsInvalid,
                    ));
                }
                if slab_report.query_min.is_some() || slab_report.query_max.is_some() {
                    return Err(ReplayFailure::Invalid(
                        SupportDopAabb3ValidationError::DegenerateSlabHasQueryInterval,
                    ));
                }
                if self.terminal_slab != Some(position) || position + 1 != self.slab_reports.len() {
                    return Err(ReplayFailure::Invalid(
                        SupportDopAabb3ValidationError::TerminalSlabMismatch,
                    ));
                }
                derived_relation = Some(SupportDopRelation::Degenerate);
                break;
            }

            let query_min = slab_report
                .query_min
                .as_ref()
                .ok_or(ReplayFailure::Invalid(
                    SupportDopAabb3ValidationError::MissingQueryInterval,
                ))?;
            let query_max = slab_report
                .query_max
                .as_ref()
                .ok_or(ReplayFailure::Invalid(
                    SupportDopAabb3ValidationError::MissingQueryInterval,
                ))?;
            if decided(
                compare_reals_with_policy(query_min, query_max, policy),
                replay,
            )? == Ordering::Greater
            {
                return Err(ReplayFailure::Invalid(
                    SupportDopAabb3ValidationError::QueryIntervalInvalid,
                ));
            }

            let replayed = decided(
                classify_interval_overlap(
                    query_min,
                    query_max,
                    &slab_report.slab.min,
                    &slab_report.slab.max,
                    policy,
                ),
                replay,
            )?;
            if replayed != slab_report.relation {
                return Err(ReplayFailure::Invalid(
                    SupportDopAabb3ValidationError::SlabRelationMismatch,
                ));
            }

            match slab_report.relation {
                SupportDopRelation::Separated | SupportDopRelation::Degenerate => {
                    if self.terminal_slab != Some(position)
                        || position + 1 != self.slab_reports.len()
                    {
                        return Err(ReplayFailure::Invalid(
                            SupportDopAabb3ValidationError::TerminalSlabMismatch,
                        ));
                    }
                    derived_relation = Some(slab_report.relation);
                    break;
                }
                SupportDopRelation::BoundaryTouch => boundary = true,
                SupportDopRelation::ConservativeOverlap => {}
            }
        }

        let derived_relation = match derived_relation {
            Some(relation) => relation,
            None => {
                if self.terminal_slab.is_some() {
                    return Err(ReplayFailure::Invalid(
                        SupportDopAabb3ValidationError::TerminalSlabMismatch,
                    ));
                }
                if self.slab_reports.len() != self.slab_count {
                    return Err(ReplayFailure::Invalid(
                        SupportDopAabb3ValidationError::MissingSlabEvidence,
                    ));
                }
                if boundary {
                    SupportDopRelation::BoundaryTouch
                } else {
                    SupportDopRelation::ConservativeOverlap
                }
            }
        };

        if derived_relation == self.relation {
            Ok(())
        } else {
            Err(ReplayFailure::Invalid(
                SupportDopAabb3ValidationError::RelationMismatch,
            ))
        }
    }
}

/// Diagnostics for the retained plane report and its source comparison.
///
/// Undecided feasibility checks propagate their original uncertainty.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SupportDopPlane3ValidationError {
    /// An empty retained DOP did not report the structural degenerate relation.
    EmptyDopRelationMismatch,
    /// Halfspace count is not twice the slab count, or the empty sentinel form is inconsistent.
    SlabHalfspaceCountMismatch,
    /// Carrier evidence is absent or false on validation.
    CarrierFeasibilityMismatch,
    /// A side feasibility report was missing for a feasible retained DOP.
    MissingSideFeasibility,
    /// A side feasibility report was present for an infeasible retained DOP.
    UnexpectedSideFeasibility,
    /// Below-side evidence validation is false.
    BelowFeasibilityMismatch,
    /// Above-side evidence validation is false.
    AboveFeasibilityMismatch,
    /// The retained feasibility statuses derive a different coarse relation.
    RelationMismatch,
    /// Source recomputation gives a different report.
    SourceReplayMismatch,
}

/// Halfspace systems and feasibility reports used for a DOP/plane relation.
///
/// Each slab yields `axis . point - max <= 0` and `-axis . point + min <= 0`.
/// Carrier and both closed query sides are tested, so tangency counts as
/// Intersecting. Empty/invalid/infeasible carriers use Degenerate.
///
/// The enclosing outcome carries certainty; this mutable record does not. A
/// halfspace infeasibility report may have no certificate, so these fields alone
/// are not a universal standalone proof of the relation. [`Self::replay`] checks
/// the retained evidence and returns the certainty of that check.
#[derive(Clone, Debug, PartialEq)]
pub struct SupportDopPlane3Report {
    /// Coarse relation between the retained DOP and the oriented plane.
    pub relation: SupportDopPlaneRelation,
    /// Number of slabs retained by the source DOP.
    pub slab_count: usize,
    /// Query plane used to form the closed side feasibility systems.
    pub plane: Plane3,
    /// Stored halfspaces; local validation checks count, not derivation from a source DOP.
    pub slab_halfspaces: Vec<Plane3>,
    /// Carrier feasibility claim; absent for empty or invalid-bound sentinels.
    pub carrier_feasibility: Option<HalfspaceFeasibilityReport>,
    /// Feasibility of `DOP ∩ {plane.normal . point + plane.offset <= 0}`.
    pub below_feasibility: Option<HalfspaceFeasibilityReport>,
    /// Feasibility of `DOP ∩ {plane.normal . point + plane.offset >= 0}`.
    pub above_feasibility: Option<HalfspaceFeasibilityReport>,
}

impl SupportDopPlane3Report {
    /// Check the slab count, the carrier and closed-side halfspace reports, and
    /// their derived relation. A missing contradiction certificate triggers a
    /// fresh feasibility search. Local replay accepts an empty-halfspace
    /// degenerate sentinel by shape. Supply `Some((dop, plane))` to also
    /// recompute and compare the complete report against its geometric inputs.
    ///
    /// Source comparison uses structural equality of retained expressions.
    /// Mathematically equal scalars with different representations can give a
    /// source mismatch.
    ///
    /// Both success and a specific mismatch carry the weakest consumed certainty
    /// and highest stage. An undecided child returns its original need and stage.
    /// A refused report buffer propagates [`RefinementNeed::StorageUnavailable`].
    /// These describe this replay. Keep the construction outcome for its provenance.
    pub fn replay(
        &self,
        sources: Option<(&SupportDop3, &Plane3)>,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<(), SupportDopPlane3ValidationError>> {
        let mut replay = DecisionTrace::default();
        let result = self.check(sources, policy, &mut replay);
        finish_replay(replay, result)
    }

    /// Run local checks first. When sources are supplied, include their
    /// classification in the same receipt before comparing the retained values.
    fn check(
        &self,
        sources: Option<(&SupportDop3, &Plane3)>,
        policy: PredicatePolicy,
        replay: &mut DecisionTrace,
    ) -> Result<(), ReplayFailure<SupportDopPlane3ValidationError>> {
        self.check_local(policy, replay)?;
        if let Some((dop, plane)) = sources {
            let fresh = decided(dop.classify_plane3_report(plane, policy), replay)?;
            if &fresh != self {
                return Err(ReplayFailure::Invalid(
                    SupportDopPlane3ValidationError::SourceReplayMismatch,
                ));
            }
        }
        Ok(())
    }

    /// Inspect the retained report in classifier order and stop at the first failed check.
    fn check_local(
        &self,
        policy: PredicatePolicy,
        replay: &mut DecisionTrace,
    ) -> Result<(), ReplayFailure<SupportDopPlane3ValidationError>> {
        if self.slab_count == 0 {
            return if self.relation == SupportDopPlaneRelation::Degenerate
                && self.slab_halfspaces.is_empty()
                && self.carrier_feasibility.is_none()
                && self.below_feasibility.is_none()
                && self.above_feasibility.is_none()
            {
                Ok(())
            } else {
                Err(ReplayFailure::Invalid(
                    SupportDopPlane3ValidationError::EmptyDopRelationMismatch,
                ))
            };
        }

        if self.slab_halfspaces.is_empty() {
            return if self.relation == SupportDopPlaneRelation::Degenerate
                && self.carrier_feasibility.is_none()
                && self.below_feasibility.is_none()
                && self.above_feasibility.is_none()
            {
                Ok(())
            } else {
                Err(ReplayFailure::Invalid(
                    SupportDopPlane3ValidationError::SlabHalfspaceCountMismatch,
                ))
            };
        }

        if self.slab_count.checked_mul(2) != Some(self.slab_halfspaces.len()) {
            return Err(ReplayFailure::Invalid(
                SupportDopPlane3ValidationError::SlabHalfspaceCountMismatch,
            ));
        }

        let carrier = self
            .carrier_feasibility
            .as_ref()
            .ok_or(ReplayFailure::Invalid(
                SupportDopPlane3ValidationError::CarrierFeasibilityMismatch,
            ))?;
        if !decided(
            carrier.validate_against_planes(&self.slab_halfspaces, policy),
            replay,
        )? {
            return Err(ReplayFailure::Invalid(
                SupportDopPlane3ValidationError::CarrierFeasibilityMismatch,
            ));
        }

        if !carrier.is_feasible() {
            if self.below_feasibility.is_some() || self.above_feasibility.is_some() {
                return Err(ReplayFailure::Invalid(
                    SupportDopPlane3ValidationError::UnexpectedSideFeasibility,
                ));
            }
            return if self.relation == SupportDopPlaneRelation::Degenerate {
                Ok(())
            } else {
                Err(ReplayFailure::Invalid(
                    SupportDopPlane3ValidationError::RelationMismatch,
                ))
            };
        }

        let below = self
            .below_feasibility
            .as_ref()
            .ok_or(ReplayFailure::Invalid(
                SupportDopPlane3ValidationError::MissingSideFeasibility,
            ))?;
        let above = self
            .above_feasibility
            .as_ref()
            .ok_or(ReplayFailure::Invalid(
                SupportDopPlane3ValidationError::MissingSideFeasibility,
            ))?;

        let mut side = side_halfspaces(&self.slab_halfspaces, &self.plane)?;
        if !decided(below.validate_against_planes(&side, policy), replay)? {
            return Err(ReplayFailure::Invalid(
                SupportDopPlane3ValidationError::BelowFeasibilityMismatch,
            ));
        }

        side[self.slab_halfspaces.len()] = negate_plane(&self.plane);
        if !decided(above.validate_against_planes(&side, policy), replay)? {
            return Err(ReplayFailure::Invalid(
                SupportDopPlane3ValidationError::AboveFeasibilityMismatch,
            ));
        }

        let derived_relation = support_dop_plane_relation_from_side_feasibility(
            below.is_feasible(),
            above.is_feasible(),
        );
        if derived_relation == self.relation {
            Ok(())
        } else {
            Err(ReplayFailure::Invalid(
                SupportDopPlane3ValidationError::RelationMismatch,
            ))
        }
    }
}

/// Ordered support slabs with a source-count annotation.
///
/// Represents their closed intersection, which may be unbounded or infeasible.
/// The empty list is handled as Degenerate by classifiers, not as a universal-set
/// identity. Axes need not be normalized or nonzero. Bounds store exact scalar
/// expressions, but no constructor certainty or source points are retained;
/// classification receipts describe the current query, not source fidelity.
#[derive(Clone, Debug, PartialEq)]
pub struct SupportDop3 {
    /// Ordered directional constraints, with no retained constructor receipt.
    slabs: Vec<SupportSlab3>,
    /// Input count from from_points; zero for from_slabs regardless of witness indices.
    source_point_count: usize,
}

impl SupportDop3 {
    /// Bound every point projection, retaining the first attaining index
    /// when certified comparisons identify it.
    ///
    /// Empty axes or points produce an empty carrier with Exact/Structural certainty
    /// and the original point count. Nonempty scans aggregate comparison receipts and
    /// propagate the first Unknown. An approximate selection triggers a
    /// balanced second scan of that axis. It preserves exact extrema using
    /// absolute differences and leaves an unresolved witness index absent.
    /// The extra scan is linear in the number of projections with logarithmic
    /// recursion depth. Scalar expression evaluation has separate costs.
    /// Keep the construction receipt, which can still be approximate.
    /// The carrier itself stores no certainty. Zero axes
    /// are accepted and joint feasibility is not separately checked. A failed
    /// slab reservation returns [`RefinementNeed::StorageUnavailable`].
    pub fn from_points(
        axes: &[Point3],
        points: &[Point3],
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Self> {
        crate::trace_dispatch!("hyperlimit", "support_dop3", "build-from-points");
        if axes.is_empty() || points.is_empty() {
            return PredicateOutcome::decided(
                Self {
                    slabs: Vec::new(),
                    source_point_count: points.len(),
                },
                Certainty::Exact,
                Escalation::Structural,
            );
        }

        let Ok(mut slabs) = reserved_rows(axes.len()) else {
            return STORAGE_UNAVAILABLE.into_outcome();
        };
        let mut certainty = Certainty::Exact;
        let mut stage = Escalation::Structural;
        for axis in axes {
            match build_slab(axis, points, policy) {
                PredicateOutcome::Decided {
                    value,
                    certainty: slab_certainty,
                    stage: slab_stage,
                } => {
                    absorb_trace(&mut certainty, &mut stage, slab_certainty, slab_stage);
                    slabs.push(value);
                }
                PredicateOutcome::Unknown { needed, stage } => {
                    return PredicateOutcome::unknown(needed, stage);
                }
            }
        }

        PredicateOutcome::decided(
            Self {
                slabs,
                source_point_count: points.len(),
            },
            certainty,
            stage,
        )
    }

    /// Store supplied slabs unchecked and set the source-point count to zero.
    pub fn from_slabs(slabs: Vec<SupportSlab3>) -> Self {
        Self {
            slabs,
            source_point_count: 0,
        }
    }

    /// Return the retained slabs.
    pub fn slabs(&self) -> &[SupportSlab3] {
        &self.slabs
    }

    /// Return the number of source points used by [`Self::from_points`].
    pub const fn source_point_count(&self) -> usize {
        self.source_point_count
    }

    /// Classify projections against slabs in order, retaining consumed comparison receipts.
    ///
    /// A visited inverted slab gives Degenerate; the first outside projection gives
    /// Outside. Later slabs are not checked after either terminal result.
    /// Otherwise equality to a bound gives Boundary only on a nonzero axis.
    /// A zero axis admits all points if its interval contains zero and
    /// excludes every point otherwise. A nonempty set of satisfied slabs
    /// with no nonconstant contact gives Inside.
    ///
    /// Empty carriers give Exact/Structural Degenerate. Unresolved bound or
    /// projection comparisons stop the scan. An unresolved axis check can
    /// still be superseded by a later nonconstant contact or exclusion.
    /// The receipt does not recover qualification lost during carrier construction.
    pub fn classify_point(
        &self,
        point: &Point3,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<ConvexPointLocation> {
        if self.slabs.is_empty() {
            return PredicateOutcome::decided(
                ConvexPointLocation::Degenerate,
                Certainty::Exact,
                Escalation::Structural,
            );
        }

        let mut certainty = Certainty::Exact;
        let mut stage = Escalation::Structural;
        let mut contacts = ConvexContacts::default();
        for slab in &self.slabs {
            match validate_slab_bounds(slab, policy) {
                PredicateOutcome::Decided {
                    value: true,
                    certainty: value_certainty,
                    stage: value_stage,
                } => absorb_trace(&mut certainty, &mut stage, value_certainty, value_stage),
                PredicateOutcome::Decided {
                    value: false,
                    certainty: value_certainty,
                    stage: value_stage,
                } => {
                    absorb_trace(&mut certainty, &mut stage, value_certainty, value_stage);
                    return PredicateOutcome::decided(
                        ConvexPointLocation::Degenerate,
                        certainty,
                        stage,
                    );
                }
                PredicateOutcome::Unknown { needed, stage } => {
                    return PredicateOutcome::unknown(needed, stage);
                }
            }
            let value = slab.project_point(point);
            match classify_projection_interval(&value, &slab.min, &slab.max, policy) {
                PredicateOutcome::Decided {
                    value,
                    certainty: value_certainty,
                    stage: value_stage,
                } => {
                    absorb_trace(&mut certainty, &mut stage, value_certainty, value_stage);
                    match value {
                        ProjectionIntervalLocation::Below | ProjectionIntervalLocation::Above => {
                            return PredicateOutcome::decided(
                                ConvexPointLocation::Outside,
                                certainty,
                                stage,
                            );
                        }
                        ProjectionIntervalLocation::OnMin | ProjectionIntervalLocation::OnMax => {
                            contacts.record_normal(&slab.axis, policy);
                        }
                        ProjectionIntervalLocation::Inside => {}
                    }
                }
                PredicateOutcome::Unknown { needed, stage } => {
                    return PredicateOutcome::unknown(needed, stage);
                }
            }
        }

        contacts.included_location(certainty, stage)
    }

    /// Return the report classifier's coarse AABB relation with its receipt unchanged.
    ///
    /// A certified separating interval proves disjointness. Nonseparation, including
    /// BoundaryTouch, is only an axis-projection test, not a common intersection
    /// witness. Approximate results retain their qualification. See
    /// [`Self::classify_aabb3_report`] for traversal and input conventions.
    pub fn classify_aabb3(
        &self,
        min: &Point3,
        max: &Point3,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<SupportDopRelation> {
        match self.classify_aabb3_report(min, max, policy) {
            PredicateOutcome::Decided {
                value,
                certainty,
                stage,
            } => PredicateOutcome::decided(value.relation, certainty, stage),
            PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
        }
    }

    /// Project a coordinatewise box onto visited axes and retain the slab-prefix report.
    ///
    /// The two corner coordinates may be supplied in either order on each axis:
    /// projection selects each coordinate product's minimum and maximum. Slab bounds
    /// are checked before projection. A terminal product tie uses an exact
    /// absolute difference to preserve both extrema and keeps the approximate
    /// receipt. This can retain a square root in the projection expression.
    /// The first inverted or separating slab returns
    /// Degenerate or Separated; later slabs remain unchecked. Empty carriers return
    /// Exact/Structural Degenerate without examining the box.
    ///
    /// Otherwise all slabs are visited: endpoint contact on any interval gives
    /// BoundaryTouch, and remaining overlap gives ConservativeOverlap.
    /// A projection strictly inside a slab can be a singleton. Both labels
    /// are conservative spatial relations. The outcome aggregates consumed receipts and
    /// propagates Unknown. Failure to reserve the full report capacity before the
    /// scan returns [`RefinementNeed::StorageUnavailable`], even if an early exit
    /// would have been possible. The report itself carries no certainty or source fidelity.
    pub fn classify_aabb3_report(
        &self,
        min: &Point3,
        max: &Point3,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<SupportDopAabb3Report> {
        if self.slabs.is_empty() {
            return PredicateOutcome::decided(
                SupportDopAabb3Report {
                    relation: SupportDopRelation::Degenerate,
                    slab_count: 0,
                    terminal_slab: None,
                    slab_reports: Vec::new(),
                },
                Certainty::Exact,
                Escalation::Structural,
            );
        }

        let mut certainty = Certainty::Exact;
        let mut stage = Escalation::Structural;
        let mut boundary = false;
        let Ok(mut slab_reports) = reserved_rows(self.slabs.len()) else {
            return STORAGE_UNAVAILABLE.into_outcome();
        };
        for (slab_index, slab) in self.slabs.iter().enumerate() {
            match validate_slab_bounds(slab, policy) {
                PredicateOutcome::Decided {
                    value: true,
                    certainty: value_certainty,
                    stage: value_stage,
                } => absorb_trace(&mut certainty, &mut stage, value_certainty, value_stage),
                PredicateOutcome::Decided {
                    value: false,
                    certainty: value_certainty,
                    stage: value_stage,
                } => {
                    absorb_trace(&mut certainty, &mut stage, value_certainty, value_stage);
                    slab_reports.push(SupportDopAabb3SlabReport {
                        slab_index,
                        slab: slab.clone(),
                        query_min: None,
                        query_max: None,
                        relation: SupportDopRelation::Degenerate,
                    });
                    return PredicateOutcome::decided(
                        SupportDopAabb3Report {
                            relation: SupportDopRelation::Degenerate,
                            slab_count: self.slabs.len(),
                            terminal_slab: Some(slab_index),
                            slab_reports,
                        },
                        certainty,
                        stage,
                    );
                }
                PredicateOutcome::Unknown { needed, stage } => {
                    return PredicateOutcome::unknown(needed, stage);
                }
            }
            let (query_min, query_max, interval_certainty, interval_stage) =
                match project_aabb3_on_axis(&slab.axis, min, max, policy) {
                    PredicateOutcome::Decided {
                        value,
                        certainty: value_certainty,
                        stage: value_stage,
                    } => (value.0, value.1, value_certainty, value_stage),
                    PredicateOutcome::Unknown { needed, stage } => {
                        return PredicateOutcome::unknown(needed, stage);
                    }
                };
            absorb_trace(
                &mut certainty,
                &mut stage,
                interval_certainty,
                interval_stage,
            );

            match classify_interval_overlap(&query_min, &query_max, &slab.min, &slab.max, policy) {
                PredicateOutcome::Decided {
                    value,
                    certainty: value_certainty,
                    stage: value_stage,
                } => {
                    absorb_trace(&mut certainty, &mut stage, value_certainty, value_stage);
                    slab_reports.push(SupportDopAabb3SlabReport {
                        slab_index,
                        slab: slab.clone(),
                        query_min: Some(query_min),
                        query_max: Some(query_max),
                        relation: value,
                    });
                    match value {
                        SupportDopRelation::Separated | SupportDopRelation::Degenerate => {
                            return PredicateOutcome::decided(
                                SupportDopAabb3Report {
                                    relation: value,
                                    slab_count: self.slabs.len(),
                                    terminal_slab: Some(slab_index),
                                    slab_reports,
                                },
                                certainty,
                                stage,
                            );
                        }
                        SupportDopRelation::BoundaryTouch => boundary = true,
                        SupportDopRelation::ConservativeOverlap => {}
                    }
                }
                PredicateOutcome::Unknown { needed, stage } => {
                    return PredicateOutcome::unknown(needed, stage);
                }
            }
        }

        PredicateOutcome::decided(
            SupportDopAabb3Report {
                relation: if boundary {
                    SupportDopRelation::BoundaryTouch
                } else {
                    SupportDopRelation::ConservativeOverlap
                },
                slab_count: self.slabs.len(),
                terminal_slab: None,
                slab_reports,
            },
            certainty,
            stage,
        )
    }

    /// Return the plane report's coarse relation while preserving its outcome receipt.
    pub fn classify_plane3(
        &self,
        plane: &Plane3,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<SupportDopPlaneRelation> {
        match self.classify_plane3_report(plane, policy) {
            PredicateOutcome::Decided {
                value,
                certainty,
                stage,
            } => PredicateOutcome::decided(value.relation, certainty, stage),
            PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
        }
    }

    /// Lower slabs to closed halfspaces, then classify carrier and both plane-side systems.
    ///
    /// Order is carrier, below side, above side. Both closed sides feasible gives
    /// Intersecting, including tangency; only below/above feasible gives that strict
    /// side. Empty carriers, inverted slab bounds, or infeasible carriers give
    /// Degenerate, with no side queries for those early cases. The query plane and
    /// slab axes are not separately required to have nonzero normals.
    ///
    /// Each consumed decided receipt is accumulated and Unknown propagates. The
    /// returned report omits those receipts and inherits the halfspace solver's
    /// certificate limitations. Retain the enclosing outcome for operation certainty.
    /// Failure to reserve either the two rows per slab or the shared side-query
    /// buffer returns [`RefinementNeed::StorageUnavailable`] without a partial report.
    pub fn classify_plane3_report(
        &self,
        plane: &Plane3,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<SupportDopPlane3Report> {
        if self.slabs.is_empty() {
            return PredicateOutcome::decided(
                SupportDopPlane3Report {
                    relation: SupportDopPlaneRelation::Degenerate,
                    slab_count: 0,
                    plane: plane.clone(),
                    slab_halfspaces: Vec::new(),
                    carrier_feasibility: None,
                    below_feasibility: None,
                    above_feasibility: None,
                },
                Certainty::Exact,
                Escalation::Structural,
            );
        }

        let (slab_halfspaces, mut certainty, mut stage) =
            match support_dop_slab_halfspaces(&self.slabs, policy) {
                PredicateOutcome::Decided {
                    value,
                    certainty,
                    stage,
                } => (value, certainty, stage),
                PredicateOutcome::Unknown { needed, stage } => {
                    return PredicateOutcome::unknown(needed, stage);
                }
            };

        if slab_halfspaces.is_empty() {
            return PredicateOutcome::decided(
                SupportDopPlane3Report {
                    relation: SupportDopPlaneRelation::Degenerate,
                    slab_count: self.slabs.len(),
                    plane: plane.clone(),
                    slab_halfspaces,
                    carrier_feasibility: None,
                    below_feasibility: None,
                    above_feasibility: None,
                },
                certainty,
                stage,
            );
        }

        let carrier_feasibility =
            match classify_halfspace_feasibility3_with_policy(&slab_halfspaces, policy) {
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

        if carrier_feasibility.status == HalfspaceFeasibility::Infeasible {
            return PredicateOutcome::decided(
                SupportDopPlane3Report {
                    relation: SupportDopPlaneRelation::Degenerate,
                    slab_count: self.slabs.len(),
                    plane: plane.clone(),
                    slab_halfspaces,
                    carrier_feasibility: Some(carrier_feasibility),
                    below_feasibility: None,
                    above_feasibility: None,
                },
                certainty,
                stage,
            );
        }

        let mut side = match side_halfspaces(&slab_halfspaces, plane) {
            Ok(side) => side,
            Err(unknown) => return unknown.into_outcome(),
        };
        let below_feasibility = match classify_halfspace_feasibility3_with_policy(&side, policy) {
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

        side[slab_halfspaces.len()] = negate_plane(plane);
        let above_feasibility = match classify_halfspace_feasibility3_with_policy(&side, policy) {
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

        let relation = support_dop_plane_relation_from_side_feasibility(
            below_feasibility.is_feasible(),
            above_feasibility.is_feasible(),
        );
        PredicateOutcome::decided(
            SupportDopPlane3Report {
                relation,
                slab_count: self.slabs.len(),
                plane: plane.clone(),
                slab_halfspaces,
                carrier_feasibility: Some(carrier_feasibility),
                below_feasibility: Some(below_feasibility),
                above_feasibility: Some(above_feasibility),
            },
            certainty,
            stage,
        )
    }
}

/// Forward to [`SupportDop3::from_points`], preserving its policy outcome and construction limits.
pub fn support_dop3_from_points_with_policy(
    axes: &[Point3],
    points: &[Point3],
    policy: PredicatePolicy,
) -> PredicateOutcome<SupportDop3> {
    SupportDop3::from_points(axes, points, policy)
}

/// Scan nonempty points for candidate extrema on a nonzero integer axis.
///
/// Only decided strict improvements replace witnesses; equal or unknown comparisons
/// leave the current candidate. Ties therefore retain the first point. This helper
/// must be followed by full witnessed-slab validation before publishing success;
/// it records decided comparisons and leaves required ordering proofs to validation.
fn compute_witnessed_slab(
    points: &[Point3],
    axis: SupportDopAxis3,
    policy: PredicatePolicy,
    replay: &mut DecisionTrace,
) -> Result<WitnessedSupportSlab3, ReplayFailure<SupportDopValidationError>> {
    axis.validate().map_err(ReplayFailure::Invalid)?;
    let first = points.first().ok_or(ReplayFailure::Invalid(
        SupportDopValidationError::EmptyPointSet,
    ))?;
    let first_distance = support_distance_on_integer_axis(first, axis);
    let mut min = support_witness(0, first, first_distance.clone());
    let mut max = support_witness(0, first, first_distance);
    for (vertex, point) in points.iter().enumerate().skip(1) {
        let distance = support_distance_on_integer_axis(point, axis);
        if matches!(
            candidate_order(&distance, &min.distance, policy, replay),
            Some(Ordering::Less)
        ) {
            min = support_witness(vertex, point, distance.clone());
        }
        if matches!(
            candidate_order(&distance, &max.distance, policy, replay),
            Some(Ordering::Greater)
        ) {
            max = support_witness(vertex, point, distance);
        }
    }
    Ok(WitnessedSupportSlab3 {
        axis,
        min,
        max,
        enclosure: None,
    })
}

/// Validate the axis, both source witnesses, bound order, and every point's projection.
///
/// Unknown order blocks replay. Inverted bounds or an outlying point
/// produce the corresponding extremum error. Required comparisons contribute to the replay receipt.
fn validate_witnessed_slab(
    slab: &WitnessedSupportSlab3,
    points: &[Point3],
    policy: PredicatePolicy,
    replay: &mut DecisionTrace,
) -> Result<(), ReplayFailure<SupportDopValidationError>> {
    slab.axis.validate().map_err(ReplayFailure::Invalid)?;
    validate_support_witness(&slab.min, slab.axis, points, policy, replay)?;
    validate_support_witness(&slab.max, slab.axis, points, policy, replay)?;
    if decided(
        compare_reals_with_policy(&slab.min.distance, &slab.max.distance, policy),
        replay,
    )? == Ordering::Greater
    {
        return Err(ReplayFailure::Invalid(
            SupportDopValidationError::WitnessNotMinimal,
        ));
    }
    for point in points {
        let distance = support_distance_on_integer_axis(point, slab.axis);
        if decided(
            compare_reals_with_policy(&distance, &slab.min.distance, policy),
            replay,
        )? == Ordering::Less
        {
            return Err(ReplayFailure::Invalid(
                SupportDopValidationError::WitnessNotMinimal,
            ));
        }
        if decided(
            compare_reals_with_policy(&distance, &slab.max.distance, policy),
            replay,
        )? == Ordering::Greater
        {
            return Err(ReplayFailure::Invalid(
                SupportDopValidationError::WitnessNotMaximal,
            ));
        }
    }
    Ok(())
}

/// Check an indexed point copy with PartialEq, then compare its recomputed projection.
///
/// Only a proved inequality gives a distance mismatch. A missing proof blocks replay.
fn validate_support_witness(
    retained: &SupportWitness3,
    axis: SupportDopAxis3,
    points: &[Point3],
    policy: PredicatePolicy,
    replay: &mut DecisionTrace,
) -> Result<(), ReplayFailure<SupportDopValidationError>> {
    let point = points.get(retained.vertex).ok_or(ReplayFailure::Invalid(
        SupportDopValidationError::WitnessOutOfRange,
    ))?;
    if point != &retained.point {
        return Err(ReplayFailure::Invalid(
            SupportDopValidationError::WitnessPointMismatch,
        ));
    }
    let replay_distance = support_distance_on_integer_axis(point, axis);
    if decided(
        compare_reals_with_policy(&replay_distance, &retained.distance, policy),
        replay,
    )? != Ordering::Equal
    {
        return Err(ReplayFailure::Invalid(
            SupportDopValidationError::WitnessDistanceMismatch,
        ));
    }
    Ok(())
}

/// Package an index, cloned source point, and supplied projection without checking their relation.
fn support_witness(vertex: usize, point: &Point3, distance: Real) -> SupportWitness3 {
    SupportWitness3 {
        vertex,
        point: point.clone(),
        distance,
    }
}

/// Form the exact dot-product expression with integer coefficients, without axis validation.
fn support_distance_on_integer_axis(point: &Point3, axis: SupportDopAxis3) -> Real {
    point.x.clone() * Real::from(axis.direction[0])
        + point.y.clone() * Real::from(axis.direction[1])
        + point.z.clone() * Real::from(axis.direction[2])
}

/// Record a decided candidate comparison. A refusal leaves the current candidate in
/// place. Full-source validation must establish every published bound independently.
fn candidate_order(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
    replay: &mut DecisionTrace,
) -> Option<Ordering> {
    decided(compare_reals_with_policy(left, right, policy), replay).ok()
}

/// Check only `slab.min <= slab.max`, preserving the comparison outcome; axes and witnesses are unchecked.
fn validate_slab_bounds(slab: &SupportSlab3, policy: PredicatePolicy) -> PredicateOutcome<bool> {
    match compare_reals_with_policy(&slab.min, &slab.max, policy) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(value != Ordering::Greater, certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Validate slab orders and emit upper/lower closed halfspaces in source order.
///
/// An inverted slab returns an empty vector sentinel with consumed receipts;
/// Unknown propagates. Empty input also gives an empty vector. Axes and witness
/// indices are unchecked. Accepted slabs produce two planes each.
fn support_dop_slab_halfspaces(
    slabs: &[SupportSlab3],
    policy: PredicatePolicy,
) -> PredicateOutcome<Vec<Plane3>> {
    let Some(mut halfspaces) = slabs
        .len()
        .checked_mul(2)
        .and_then(|count| reserved_rows(count).ok())
    else {
        return STORAGE_UNAVAILABLE.into_outcome();
    };
    let mut certainty = Certainty::Exact;
    let mut stage = Escalation::Structural;

    for slab in slabs {
        match validate_slab_bounds(slab, policy) {
            PredicateOutcome::Decided {
                value: true,
                certainty: value_certainty,
                stage: value_stage,
            } => absorb_trace(&mut certainty, &mut stage, value_certainty, value_stage),
            PredicateOutcome::Decided {
                value: false,
                certainty: value_certainty,
                stage: value_stage,
            } => {
                absorb_trace(&mut certainty, &mut stage, value_certainty, value_stage);
                return PredicateOutcome::decided(Vec::new(), certainty, stage);
            }
            PredicateOutcome::Unknown { needed, stage } => {
                return PredicateOutcome::unknown(needed, stage);
            }
        }

        halfspaces.push(Plane3::new(slab.axis.clone(), negate(&slab.max)));
        halfspaces.push(Plane3::new(negate_point(&slab.axis), slab.min.clone()));
    }

    PredicateOutcome::decided(halfspaces, certainty, stage)
}

/// Copy the carrier rows once and append the closed below-side plane.
/// After checking that side, replace only the last row with its negation
/// for the above-side check. A failed reservation leaves the carrier intact.
fn side_halfspaces(
    slab_halfspaces: &[Plane3],
    plane: &Plane3,
) -> Result<Vec<Plane3>, UnknownDecision> {
    let count = slab_halfspaces
        .len()
        .checked_add(1)
        .ok_or(STORAGE_UNAVAILABLE)?;
    let mut halfspaces = reserved_rows(count).map_err(|_| STORAGE_UNAVAILABLE)?;
    halfspaces.extend_from_slice(slab_halfspaces);
    halfspaces.push(plane.clone());
    Ok(halfspaces)
}

/// Map feasibility of both closed sides to Intersecting, strict Below/Above, or Degenerate.
fn support_dop_plane_relation_from_side_feasibility(
    below_feasible: bool,
    above_feasible: bool,
) -> SupportDopPlaneRelation {
    match (below_feasible, above_feasible) {
        (true, true) => SupportDopPlaneRelation::Intersecting,
        (true, false) => SupportDopPlaneRelation::Below,
        (false, true) => SupportDopPlaneRelation::Above,
        (false, false) => SupportDopPlaneRelation::Degenerate,
    }
}

/// Negate normal and offset together, reversing a closed halfspace inequality.
fn negate_plane(plane: &Plane3) -> Plane3 {
    Plane3::new(negate_point(&plane.normal), negate(&plane.offset))
}

/// Negate each point-vector coordinate without interpreting it as a normalized direction.
fn negate_point(point: &Point3) -> Point3 {
    Point3::new(negate(&point.x), negate(&point.y), negate(&point.z))
}

/// Form exact scalar negation as zero minus the supplied value.
fn negate(value: &Real) -> Real {
    sub_ref(&Real::from(0), value)
}

/// Scan a nonempty point slice for the first attaining projection indices.
/// An approximate comparison cannot eliminate a source, so recompute
/// the whole affected axis before publishing either bound.
///
/// Compare minimum before maximum at each point and accumulate consumed receipts;
/// Unknown stops the scan. Panics for empty points, which callers exclude. The
/// axis is accepted without a nonzero check.
fn build_slab(
    axis: &Point3,
    points: &[Point3],
    policy: PredicatePolicy,
) -> PredicateOutcome<SupportSlab3> {
    let mut min = project_point_on_axis(axis, &points[0]);
    let mut max = min.clone();
    let mut min_witness = Some(0);
    let mut max_witness = Some(0);
    let mut certainty = Certainty::Exact;
    let mut stage = Escalation::Structural;

    for (index, point) in points.iter().enumerate().skip(1) {
        let projection = project_point_on_axis(axis, point);
        match compare_reals_with_policy(&projection, &min, policy) {
            PredicateOutcome::Decided {
                value,
                certainty: value_certainty,
                stage: value_stage,
            } => {
                absorb_trace(&mut certainty, &mut stage, value_certainty, value_stage);
                if value == Ordering::Less {
                    min = projection.clone();
                    min_witness = Some(index);
                }
            }
            PredicateOutcome::Unknown { needed, stage } => {
                return PredicateOutcome::unknown(needed, stage);
            }
        }
        match compare_reals_with_policy(&projection, &max, policy) {
            PredicateOutcome::Decided {
                value,
                certainty: value_certainty,
                stage: value_stage,
            } => {
                absorb_trace(&mut certainty, &mut stage, value_certainty, value_stage);
                if value == Ordering::Greater {
                    max = projection;
                    max_witness = Some(index);
                }
            }
            PredicateOutcome::Unknown { needed, stage } => {
                return PredicateOutcome::unknown(needed, stage);
            }
        }
    }

    if certainty == Certainty::Approximate {
        let mut trace = DecisionTrace { certainty, stage };
        [(min, min_witness), (max, max_witness)] =
            match projection_bounds(axis, points, 0, policy, &mut trace) {
                Ok(bounds) => bounds,
                Err(unknown) => return unknown.into_outcome(),
            };
        certainty = trace.certainty;
        stage = trace.stage;
    }
    PredicateOutcome::decided(
        SupportSlab3 {
            axis: axis.clone(),
            min,
            max,
            min_witness,
            max_witness,
        },
        certainty,
        stage,
    )
}

/// Lower then upper projection, each with its source index when proved.
type ProjectionBounds = [(Real, Option<usize>); 2];

/// Reduce a nonempty source range with balanced splits to avoid a linear
/// chain of nested absolute values. A certified tie keeps the left
/// subtree's witness. A terminal comparison keeps both defining values
/// through the positive part of their difference. An ancestor may replace
/// that bound and recover a witness by proving a strict improvement.
fn projection_bounds(
    axis: &Point3,
    points: &[Point3],
    start: usize,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Result<ProjectionBounds, UnknownDecision> {
    if points.len() == 1 {
        let projection = project_point_on_axis(axis, &points[0]);
        return Ok([(projection.clone(), Some(start)), (projection, Some(start))]);
    }
    let (left, right) = points.split_at(points.len() / 2);
    let mut bounds = projection_bounds(axis, left, start, policy, trace)?;
    let other = projection_bounds(axis, right, start + left.len(), policy, trace)?;
    for ((bound, candidate), improvement) in bounds
        .iter_mut()
        .zip(other)
        .zip([Ordering::Less, Ordering::Greater])
    {
        let outcome = compare_reals_with_policy(&candidate.0, &bound.0, policy);
        let order = decided(outcome, trace)?;
        if matches!(
            outcome,
            PredicateOutcome::Decided {
                certainty: Certainty::Approximate,
                ..
            }
        ) {
            let value = if improvement == Ordering::Less {
                sub_ref(&bound.0, &positive_difference(&bound.0, &candidate.0))
            } else {
                add(&bound.0, &positive_difference(&candidate.0, &bound.0))
            };
            *bound = (value, None);
        } else if order == improvement {
            *bound = candidate;
        }
    }
    Ok(bounds)
}

/// Compute max(a-b, 0) as (d + |d|)/2 for d = a-b. An unresolved sign
/// leaves an exact square-root expression in the scalar graph.
fn positive_difference(a: &Real, b: &Real) -> Real {
    let difference = sub_ref(a, b);
    Real::average_pair(&difference, &difference.abs())
}

/// Location of a scalar relative to an assumed ordered closed interval.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum ProjectionIntervalLocation {
    /// Strictly less than the lower bound.
    Below,
    /// Equal to the lower bound, including a collapsed interval.
    OnMin,
    /// Strictly between the ordered bounds.
    Inside,
    /// Equal to the upper bound after excluding lower-bound equality.
    OnMax,
    /// Strictly greater than the upper bound.
    Above,
}

/// Compare against the lower bound first, returning Below early, then the upper bound.
///
/// Assumes ordered bounds; equality at both endpoints prefers OnMin. Preserves
/// consumed receipts and propagates Unknown without inferring a relation.
fn classify_projection_interval(
    value: &Real,
    min: &Real,
    max: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<ProjectionIntervalLocation> {
    let mut certainty = Certainty::Exact;
    let mut stage = Escalation::Structural;
    let min_cmp = match compare_reals_with_policy(value, min, policy) {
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
    if min_cmp == Ordering::Less {
        return PredicateOutcome::decided(ProjectionIntervalLocation::Below, certainty, stage);
    }

    let max_cmp = match compare_reals_with_policy(value, max, policy) {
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
    let location = match (min_cmp, max_cmp) {
        (Ordering::Equal, _) => ProjectionIntervalLocation::OnMin,
        (_, Ordering::Equal) => ProjectionIntervalLocation::OnMax,
        (_, Ordering::Greater) => ProjectionIntervalLocation::Above,
        _ => ProjectionIntervalLocation::Inside,
    };
    PredicateOutcome::decided(location, certainty, stage)
}

/// Test ordered closed intervals for separation, endpoint touch, or overlap.
///
/// Checks query-max versus slab-min before query-min versus slab-max, stopping
/// at separation. Does not validate interval order. Consumed receipts accumulate;
/// Unknown propagates and this helper never returns Degenerate.
fn classify_interval_overlap(
    query_min: &Real,
    query_max: &Real,
    slab_min: &Real,
    slab_max: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<SupportDopRelation> {
    let mut certainty = Certainty::Exact;
    let mut stage = Escalation::Structural;

    let query_before = match compare_reals_with_policy(query_max, slab_min, policy) {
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
    if query_before == Ordering::Less {
        return PredicateOutcome::decided(SupportDopRelation::Separated, certainty, stage);
    }

    let query_after = match compare_reals_with_policy(query_min, slab_max, policy) {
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
    if query_after == Ordering::Greater {
        return PredicateOutcome::decided(SupportDopRelation::Separated, certainty, stage);
    }

    let relation = if query_before == Ordering::Equal || query_after == Ordering::Equal {
        SupportDopRelation::BoundaryTouch
    } else {
        SupportDopRelation::ConservativeOverlap
    };
    PredicateOutcome::decided(relation, certainty, stage)
}

/// Select coordinatewise product extrema and form an axis-projection interval.
///
/// Corner coordinates may be unordered. Each axis coefficient times each corner
/// coordinate is compared before the lower/upper dot products are formed.
/// Consumes three comparisons, accumulates their receipts, and stops on Unknown.
/// For a terminal tie between products u and v, the provisional lower
/// term u exceeds the minimum by max(u-v, 0). The provisional upper term
/// v needs exactly the same correction in the opposite direction. Sum
/// these positive parts exactly, even when several axes tie.
fn project_aabb3_on_axis(
    axis: &Point3,
    min: &Point3,
    max: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<(Real, Real)> {
    crate::trace_dispatch!("hyperlimit", "support_dop3", "project-aabb3");
    let axis_coords = [&axis.x, &axis.y, &axis.z];
    let box_min = [&min.x, &min.y, &min.z];
    let box_max = [&max.x, &max.y, &max.z];
    let mut lower_coords = box_min;
    let mut upper_coords = box_max;
    let mut correction: Option<Real> = None;
    let mut certainty = Certainty::Exact;
    let mut stage = Escalation::Structural;

    for index in 0..3 {
        let min_term = mul(axis_coords[index], box_min[index]);
        let max_term = mul(axis_coords[index], box_max[index]);
        match compare_reals_with_policy(&min_term, &max_term, policy) {
            PredicateOutcome::Decided {
                value,
                certainty: value_certainty,
                stage: value_stage,
            } => {
                absorb_trace(&mut certainty, &mut stage, value_certainty, value_stage);
                if value == Ordering::Greater {
                    lower_coords[index] = box_max[index];
                    upper_coords[index] = box_min[index];
                } else if value == Ordering::Equal && value_certainty == Certainty::Approximate {
                    let excess = positive_difference(&min_term, &max_term);
                    correction = Some(match correction {
                        Some(sum) => add(&sum, &excess),
                        None => excess,
                    });
                }
            }
            PredicateOutcome::Unknown { needed, stage } => {
                return PredicateOutcome::unknown(needed, stage);
            }
        }
    }

    let lower = project_coords_on_axis(axis, lower_coords);
    let upper = project_coords_on_axis(axis, upper_coords);
    let bounds = match correction {
        Some(excess) => (sub_ref(&lower, &excess), add(&upper, &excess)),
        None => (lower, upper),
    };
    PredicateOutcome::decided(bounds, certainty, stage)
}

/// Project a point using the shared coordinate-dot-product expression builder.
fn project_point_on_axis(axis: &Point3, point: &Point3) -> Real {
    project_coords_on_axis(axis, [&point.x, &point.y, &point.z])
}

/// Form the exact expression `(axis.x*x + axis.y*y) + axis.z*z` without deciding its sign.
fn project_coords_on_axis(axis: &Point3, coords: [&Real; 3]) -> Real {
    let x = mul(&axis.x, coords[0]);
    let y = mul(&axis.y, coords[1]);
    let z = mul(&axis.z, coords[2]);
    add(&add(&x, &y), &z)
}

/// Delegate scalar multiplication to the owning Real arithmetic helper.
fn mul(left: &Real, right: &Real) -> Real {
    mul_ref(left, right)
}

/// Delegate scalar addition to the owning Real arithmetic helper.
fn add(left: &Real, right: &Real) -> Real {
    add_ref(left, right)
}

/// Accumulate the weakest consumed certainty and latest escalation stage in place.
fn absorb_trace(
    certainty: &mut Certainty,
    stage: &mut Escalation,
    value_certainty: Certainty,
    value_stage: Escalation,
) {
    *certainty = max_certainty(*certainty, value_certainty);
    *stage = max_stage(*stage, value_stage);
}

/// Choose Approximate over Filtered over Exact, retaining the weaker of two receipts.
fn max_certainty(left: Certainty, right: Certainty) -> Certainty {
    match (left, right) {
        (Certainty::Approximate, _) | (_, Certainty::Approximate) => Certainty::Approximate,
        (Certainty::Filtered, _) | (_, Certainty::Filtered) => Certainty::Filtered,
        _ => Certainty::Exact,
    }
}

/// Finite controls for projection relations, uncertainty propagation, and retained validation errors.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::predicates::decision::stage_rank;

    /// Approximate-terminal policy for decided integer controls; strict uncertainty cases select STRICT explicitly.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    /// Build a point from three exactly converted integer coordinates.
    fn p3(x: i32, y: i32, z: i32) -> Point3 {
        Point3::new(x.into(), y.into(), z.into())
    }

    /// Require normal-form proof of the unit-circle identity at e, then return a separate unresolved zero.
    ///
    /// The shared angle-addition fixture supplies terminal-policy coverage without
    /// losing the original now-certified identity assertion.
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

    /// Build an unchecked x-axis slab from the supplied scalar bounds.
    fn x_slab(min: Real, max: Real) -> SupportSlab3 {
        SupportSlab3::new(p3(1, 0, 0), min, max)
    }

    /// Check all five scalar locations, separation on both sides, and selected strict unknowns.
    ///
    /// Integer relation assertions extract values; uncertainty controls assert Unknown
    /// without constraining its reason or stage.
    #[test]
    fn projection_and_overlap_helpers_cover_every_location_and_unknown_boundary() {
        for (value, expected) in [
            (-1, ProjectionIntervalLocation::Below),
            (0, ProjectionIntervalLocation::OnMin),
            (1, ProjectionIntervalLocation::Inside),
            (2, ProjectionIntervalLocation::OnMax),
            (3, ProjectionIntervalLocation::Above),
        ] {
            assert_eq!(
                classify_projection_interval(
                    &Real::from(value),
                    &Real::from(0),
                    &Real::from(2),
                    APPROX,
                )
                .value(),
                Some(expected)
            );
        }
        assert!(matches!(
            classify_projection_interval(
                &terminal_zero(),
                &Real::from(0),
                &Real::from(2),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            classify_projection_interval(
                &(&Real::from(2) + &terminal_zero()),
                &Real::from(0),
                &Real::from(2),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        assert_eq!(
            classify_interval_overlap(
                &Real::from(-3),
                &Real::from(-1),
                &Real::from(0),
                &Real::from(2),
                APPROX,
            )
            .value(),
            Some(SupportDopRelation::Separated)
        );
        assert_eq!(
            classify_interval_overlap(
                &Real::from(3),
                &Real::from(4),
                &Real::from(0),
                &Real::from(2),
                APPROX,
            )
            .value(),
            Some(SupportDopRelation::Separated)
        );
        assert!(matches!(
            classify_interval_overlap(
                &Real::from(-1),
                &terminal_zero(),
                &Real::from(0),
                &Real::from(2),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            classify_interval_overlap(
                &(&Real::from(2) + &terminal_zero()),
                &Real::from(3),
                &Real::from(0),
                &Real::from(2),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
    }

    /// Require Unknown through point/box/plane wrappers for selected unresolved bounds and projections.
    ///
    /// Also checks unresolved extremum construction. These fixtures do not assert a
    /// particular uncertainty reason or dispatch stage.
    #[test]
    fn strict_support_dop_classifiers_propagate_slab_and_projection_uncertainty() {
        let uncertain_bounds = SupportDop3::from_slabs(vec![x_slab(terminal_zero(), 0.into())]);
        assert!(matches!(
            uncertain_bounds.classify_point(&p3(0, 0, 0), PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            uncertain_bounds.classify_aabb3_report(
                &p3(0, 0, 0),
                &p3(1, 1, 1),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            uncertain_bounds.classify_aabb3(&p3(0, 0, 0), &p3(1, 1, 1), PredicatePolicy::STRICT,),
            PredicateOutcome::Unknown { .. }
        ));
        let plane = Plane3::new(p3(1, 0, 0), 0.into());
        assert!(matches!(
            uncertain_bounds.classify_plane3_report(&plane, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            uncertain_bounds.classify_plane3(&plane, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));

        let dop = SupportDop3::from_slabs(vec![x_slab(0.into(), 2.into())]);
        assert!(matches!(
            dop.classify_point(
                &Point3::new(terminal_zero(), 0.into(), 0.into()),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            dop.classify_point(
                &Point3::new(&Real::from(2) + &terminal_zero(), 0.into(), 0.into()),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        assert!(matches!(
            dop.classify_aabb3_report(
                &Point3::new(terminal_zero(), 0.into(), 0.into()),
                &p3(0, 1, 1),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        let opaque_zero = terminal_zero();
        assert!(matches!(
            dop.classify_aabb3_report(
                &Point3::new(&opaque_zero - &Real::from(1), 0.into(), 0.into()),
                &Point3::new(opaque_zero, 1.into(), 1.into()),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        assert!(matches!(
            SupportDop3::from_points(
                &[p3(1, 0, 0)],
                &[
                    p3(0, 0, 0),
                    Point3::new(terminal_zero(), 0.into(), 0.into()),
                ],
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
    }

    /// Require Unknown for an unresolved carrier axis and two unresolved query-plane controls.
    #[test]
    fn plane_report_propagates_carrier_and_each_query_side_uncertainty() {
        let uncertain_axis = SupportDop3::from_slabs(vec![SupportSlab3::new(
            Point3::new(1.into(), terminal_zero(), 0.into()),
            1.into(),
            2.into(),
        )]);
        assert!(matches!(
            uncertain_axis.classify_plane3_report(
                &Plane3::new(p3(1, 0, 0), 0.into()),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        let exact_slab = SupportDop3::from_slabs(vec![x_slab(0.into(), 2.into())]);
        let uncertain_normal = || Point3::new(0.into(), terminal_zero(), 0.into());
        assert!(matches!(
            exact_slab.classify_plane3_report(
                &Plane3::new(uncertain_normal(), 1.into()),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            exact_slab.classify_plane3_report(
                &Plane3::new(uncertain_normal(), (-1).into()),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
    }

    /// Require Unknown at selected min/max scan and box-projection comparisons.
    ///
    /// A negative-axis integer control must project the box to `[-2, 0]`; its receipt
    /// is not independently asserted.
    #[test]
    fn slab_building_distinguishes_unknown_minimum_and_later_unknown_maximum() {
        assert!(matches!(
            build_slab(
                &p3(1, 0, 0),
                &[
                    p3(0, 0, 0),
                    Point3::new(terminal_zero(), 0.into(), 0.into())
                ],
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            build_slab(
                &p3(1, 0, 0),
                &[
                    p3(0, 0, 0),
                    p3(1, 0, 0),
                    Point3::new(&Real::from(1) + &terminal_zero(), 0.into(), 0.into()),
                ],
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        let projected = project_aabb3_on_axis(&p3(-1, 0, 0), &p3(0, 0, 0), &p3(2, 1, 1), APPROX)
            .value()
            .expect("integer AABB projection should decide");
        assert_eq!(projected, (Real::from(-2), Real::from(0)));
        assert!(matches!(
            project_aabb3_on_axis(
                &p3(1, 0, 0),
                &Point3::new(terminal_zero(), 0.into(), 0.into()),
                &p3(0, 1, 1),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
    }

    /// Preserve unresolved interval order and relation. Reject a missing terminal index.
    #[test]
    fn aabb_report_replay_distinguishes_unknown_intervals_from_wrong_terminals() {
        let slab = x_slab(0.into(), 0.into());
        let report = SupportDopAabb3Report {
            relation: SupportDopRelation::ConservativeOverlap,
            slab_count: 1,
            terminal_slab: None,
            slab_reports: vec![SupportDopAabb3SlabReport {
                slab_index: 0,
                slab: slab.clone(),
                query_min: Some(0.into()),
                query_max: Some(terminal_zero()),
                relation: SupportDopRelation::ConservativeOverlap,
            }],
        };
        assert_eq!(
            report.replay(None, PredicatePolicy::STRICT),
            PredicateOutcome::unknown(crate::RefinementNeed::RealRefinement, Escalation::Undecided)
        );

        let report = SupportDopAabb3Report {
            relation: SupportDopRelation::ConservativeOverlap,
            slab_count: 1,
            terminal_slab: None,
            slab_reports: vec![SupportDopAabb3SlabReport {
                slab_index: 0,
                slab: slab.clone(),
                query_min: Some(terminal_zero()),
                query_max: Some(2.into()),
                relation: SupportDopRelation::ConservativeOverlap,
            }],
        };
        assert_eq!(
            report.replay(None, PredicatePolicy::STRICT),
            PredicateOutcome::unknown(crate::RefinementNeed::RealRefinement, Escalation::Undecided)
        );

        let report = SupportDopAabb3Report {
            relation: SupportDopRelation::Separated,
            slab_count: 1,
            terminal_slab: None,
            slab_reports: vec![SupportDopAabb3SlabReport {
                slab_index: 0,
                slab,
                query_min: Some(1.into()),
                query_max: Some(2.into()),
                relation: SupportDopRelation::Separated,
            }],
        };
        assert_eq!(
            report.replay(None, APPROX).value(),
            Some(Err(SupportDopAabb3ValidationError::TerminalSlabMismatch))
        );
    }

    /// Publish the same receipt as the full replay for a single slab.
    fn replay_slab(
        slab: &WitnessedSupportSlab3,
        points: &[Point3],
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<(), SupportDopValidationError>> {
        let mut trace = DecisionTrace::default();
        let result = validate_witnessed_slab(slab, points, policy, &mut trace);
        finish_replay(trace, result)
    }

    /// Separate proved inversion from undecided bound and point comparisons.
    #[test]
    fn witnessed_slab_validation_preserves_unknown_and_inverted_bounds() {
        let points = [p3(0, 0, 0), p3(1, 0, 0)];
        let axis = SupportDopAxis3::new([1, 0, 0]);
        let inverted = WitnessedSupportSlab3 {
            enclosure: None,
            axis,
            min: support_witness(1, &points[1], 1.into()),
            max: support_witness(0, &points[0], 0.into()),
        };
        assert_eq!(
            replay_slab(&inverted, &points, APPROX).value(),
            Some(Err(SupportDopValidationError::WitnessNotMinimal))
        );

        let uncertain_point = Point3::new(terminal_zero(), 0.into(), 0.into());
        let uncertain_points = [uncertain_point.clone(), p3(0, 0, 0)];
        let uncertain = WitnessedSupportSlab3 {
            enclosure: None,
            axis,
            min: support_witness(0, &uncertain_point, terminal_zero()),
            max: support_witness(1, &uncertain_points[1], 0.into()),
        };
        assert_eq!(
            replay_slab(&uncertain, &uncertain_points, PredicatePolicy::STRICT),
            PredicateOutcome::unknown(crate::RefinementNeed::RealRefinement, Escalation::Undecided)
        );

        let opaque_point = Point3::new(terminal_zero(), 0.into(), 0.into());
        let points = [p3(0, 0, 0), p3(1, 0, 0), opaque_point];
        let uncertain_min_order = WitnessedSupportSlab3 {
            enclosure: None,
            axis,
            min: support_witness(0, &points[0], 0.into()),
            max: support_witness(1, &points[1], 1.into()),
        };
        assert_eq!(
            replay_slab(&uncertain_min_order, &points, PredicatePolicy::STRICT),
            PredicateOutcome::unknown(crate::RefinementNeed::RealRefinement, Escalation::Undecided)
        );

        let opaque_point = Point3::new(terminal_zero(), 0.into(), 0.into());
        let points = [p3(-1, 0, 0), p3(0, 0, 0), opaque_point];
        let uncertain_max_order = WitnessedSupportSlab3 {
            enclosure: None,
            axis,
            min: support_witness(0, &points[0], (-1).into()),
            max: support_witness(1, &points[1], 0.into()),
        };
        assert_eq!(
            replay_slab(&uncertain_max_order, &points, PredicatePolicy::STRICT),
            PredicateOutcome::unknown(crate::RefinementNeed::RealRefinement, Escalation::Undecided)
        );
    }

    /// Check selected unknown helpers, all four side-feasibility labels, and certainty/stage rankings.
    #[test]
    fn support_dop_helpers_cover_unknowns_side_relations_and_trace_ranks() {
        let slab = x_slab(terminal_zero(), 0.into());
        assert!(matches!(
            validate_slab_bounds(&slab, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        let mut replay = DecisionTrace::default();
        let unknown = PredicateOutcome::<bool>::unknown(
            crate::RefinementNeed::RealRefinement,
            Escalation::Undecided,
        );
        let result: Result<_, ReplayFailure<SupportDopAabb3ValidationError>> =
            decided(unknown, &mut replay).map_err(ReplayFailure::Unknown);
        assert!(matches!(result, Err(ReplayFailure::Unknown(_))));
        assert_eq!(
            finish_replay(replay, result),
            PredicateOutcome::unknown(crate::RefinementNeed::RealRefinement, Escalation::Undecided)
        );
        assert!(matches!(
            support_dop_slab_halfspaces(&[slab], PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));

        assert_eq!(
            support_dop_plane_relation_from_side_feasibility(true, true),
            SupportDopPlaneRelation::Intersecting
        );
        assert_eq!(
            support_dop_plane_relation_from_side_feasibility(true, false),
            SupportDopPlaneRelation::Below
        );
        assert_eq!(
            support_dop_plane_relation_from_side_feasibility(false, true),
            SupportDopPlaneRelation::Above
        );
        assert_eq!(
            support_dop_plane_relation_from_side_feasibility(false, false),
            SupportDopPlaneRelation::Degenerate
        );

        assert_eq!(
            max_certainty(Certainty::Exact, Certainty::Filtered),
            Certainty::Filtered
        );
        assert_eq!(
            max_certainty(Certainty::Filtered, Certainty::Approximate),
            Certainty::Approximate
        );
        assert_eq!(
            max_stage(Escalation::Filter, Escalation::Exact),
            Escalation::Exact
        );
        assert_eq!(stage_rank(Escalation::Structural), 0);
        assert_eq!(stage_rank(Escalation::Filter), 1);
        assert_eq!(stage_rank(Escalation::Exact), 2);
        assert_eq!(stage_rank(Escalation::Refined), 3);
        assert_eq!(stage_rank(Escalation::Undecided), 4);
    }

    /// A singleton strictly inside a wider slab is neither separated
    /// nor at its boundary. The overlap label cannot prove positive width.
    #[test]
    fn support_singleton_projection_inside_slab() {
        let origin = p3(0, 0, 0);
        let dop = SupportDop3::from_slabs(vec![x_slab((-1).into(), 1.into())]);
        for policy in [PredicatePolicy::STRICT, APPROX] {
            assert_eq!(
                dop.classify_aabb3(&origin, &origin, policy),
                PredicateOutcome::decided(
                    SupportDopRelation::ConservativeOverlap,
                    Certainty::Exact,
                    Escalation::Exact
                )
            );
        }
    }

    /// The slab is the displaced face. Its intersection survives corner
    /// reversal, and both local and source replay must keep the receipt.
    #[test]
    fn terminal_extent_retains_support_projection() {
        for sign in [-1, 1] {
            for reverse in [false, true] {
                let (delta, hidden) = crate::test_support::terminal_displacement(sign);
                let origin = p3(0, 0, 0);
                let vertex = Point3::new(hidden, 1.into(), 1.into());
                let (a, b) = if reverse {
                    (&vertex, &origin)
                } else {
                    (&origin, &vertex)
                };
                let dop = SupportDop3::from_slabs(vec![x_slab(delta.clone(), delta)]);
                let strict = dop.classify_aabb3(a, b, PredicatePolicy::STRICT);
                assert!(matches!(strict, PredicateOutcome::Unknown { .. }));
                let PredicateOutcome::Decided {
                    value: report,
                    certainty: Certainty::Approximate,
                    stage: Escalation::Refined,
                } = dop.classify_aabb3_report(a, b, APPROX)
                else {
                    panic!("missing qualified projection")
                };
                assert_eq!(report.relation, SupportDopRelation::BoundaryTouch);
                assert_eq!(report.terminal_slab, None);
                for sources in [None, Some((&dop, a, b))] {
                    assert_eq!(
                        report.replay(sources, APPROX),
                        PredicateOutcome::decided(
                            Ok(()),
                            Certainty::Approximate,
                            Escalation::Refined
                        )
                    );
                }
                assert_eq!(dop.classify_aabb3(a, b, PredicatePolicy::STRICT), strict);
                let row = &report.slab_reports[0];
                let lo = row.query_min.as_ref().unwrap();
                let hi = row.query_max.as_ref().unwrap();
                assert_eq!(
                    lo.certified_cmp_until(hi, -2304).ordering(),
                    Some(Ordering::Less)
                );
            }
        }
    }

    /// Opposite signs on x and y make the two extremizing vertices
    /// different from both supplied corners. The projected interval must
    /// contain both +delta and -delta and exclude a far slab.
    #[test]
    fn terminal_extent_reconstructs_mixed_support_corners() {
        let (delta, hidden) = crate::test_support::terminal_displacement(1);
        let a = p3(0, 0, 0);
        let b = Point3::new(hidden.clone(), hidden, 0.into());
        for (q, expected) in [
            (-&delta, SupportDopRelation::BoundaryTouch),
            (delta, SupportDopRelation::BoundaryTouch),
            (1.into(), SupportDopRelation::Separated),
        ] {
            let dop = SupportDop3::from_slabs(vec![SupportSlab3::new(p3(1, -1, 0), q.clone(), q)]);
            let report = dop.classify_aabb3_report(&a, &b, APPROX).value().unwrap();
            assert_eq!(report.relation, expected);
            assert_eq!(
                report.replay(Some((&dop, &a, &b)), APPROX).value(),
                Some(Ok(()))
            );
        }
    }

    /// Check three product comparisons even when a tied coordinate
    /// needs the positive part of a difference. Ordinary coordinates
    /// need no absolute-value fallback.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn terminal_extent_support_product_comparison_counts() {
        use hyperreal::dispatch_trace;
        let (_, hidden) = crate::test_support::terminal_displacement(-1);
        let a = p3(0, 0, 0);
        let axis = p3(1, -1, 0);
        for (x, certainty, count) in [
            (Real::one(), Certainty::Exact, 0),
            (hidden, Certainty::Approximate, 1),
        ] {
            let b = Point3::new(x, 1.into(), 1.into());
            dispatch_trace::reset();
            let outcome =
                dispatch_trace::with_recording(|| project_aabb3_on_axis(&axis, &a, &b, APPROX));
            let trace = dispatch_trace::take_trace();
            assert!(
                matches!(outcome, PredicateOutcome::Decided { certainty: actual, .. } if actual == certainty)
            );
            assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), 3);
            assert_eq!(
                trace.path_count("real", "abs", "sqrt-square-fallback"),
                count
            );
        }
    }

    /// A construction tie cannot authorize dropping either source from
    /// the support interval. A later strict comparison can independently
    /// establish a unique extremum on one side.
    #[test]
    fn terminal_extent_encloses_source_points_without_false_indices() {
        let axis = p3(1, 0, 0);
        for sign in [-1, 1] {
            for reverse in [false, true] {
                let (delta, hidden) = crate::test_support::terminal_displacement(sign);
                let probe = Point3::new(delta, 0.into(), 0.into());
                let mut points = vec![p3(0, 0, 0), Point3::new(hidden, 1.into(), 0.into())];
                if reverse {
                    points.reverse();
                }
                let build = |points: &[Point3], policy| {
                    SupportDop3::from_points(core::slice::from_ref(&axis), points, policy)
                };
                assert!(matches!(
                    build(&points, PredicatePolicy::STRICT),
                    PredicateOutcome::Unknown { .. }
                ));
                let PredicateOutcome::Decided {
                    value: dop,
                    certainty: Certainty::Approximate,
                    stage: Escalation::Refined,
                } = build(&points, APPROX)
                else {
                    panic!("missing qualified enclosure")
                };
                for source in points.iter().chain([&probe]) {
                    assert_eq!(
                        dop.classify_point(source, APPROX).value(),
                        Some(ConvexPointLocation::Boundary)
                    );
                }
                let slab = &dop.slabs()[0];
                assert_eq!((slab.min_witness, slab.max_witness), (None, None));
                assert_eq!(
                    slab.min.certified_cmp_until(&slab.max, -2304).ordering(),
                    Some(Ordering::Less)
                );
            }
        }
        let (_, hidden) = crate::test_support::terminal_displacement(1);
        let points = [
            p3(0, 0, 0),
            Point3::new(hidden, 1.into(), 0.into()),
            p3(5, 1, 0),
        ];
        let dop = SupportDop3::from_points(&[axis], &points, APPROX)
            .value()
            .unwrap();
        let slab = &dop.slabs()[0];
        assert_eq!((slab.min_witness, slab.max_witness), (None, Some(2)));
        assert_eq!(slab.max, Real::from(5));
    }

    /// Force several balanced merges and bracket the final endpoints
    /// independently to half the distance between successive projections.
    #[test]
    fn terminal_extent_balanced_support_keeps_interior_candidates() {
        let (delta, hidden) = crate::test_support::terminal_displacement(1);
        let points = [0, 4, -2, 1, -3, 2, 5, 3, -1]
            .map(|i| Point3::new(&hidden * Real::from(i), 0.into(), 0.into()));
        let result = SupportDop3::from_points(&[p3(1, 0, 0)], &points, APPROX);
        let PredicateOutcome::Decided {
            value: dop,
            certainty: Certainty::Approximate,
            ..
        } = result
        else {
            panic!("missing balanced projection")
        };
        let slab = &dop.slabs()[0];
        for (end, index) in [(&slab.min, -3), (&slab.max, 5)] {
            for (side, order) in [(-1, Ordering::Greater), (1, Ordering::Less)] {
                let probe =
                    Real::average_pair(&(&delta * Real::from(2 * index + side)), &Real::zero());
                assert_eq!(
                    end.certified_cmp_until(&probe, -2304).ordering(),
                    Some(order)
                );
            }
        }
    }

    /// The candidate scan visits two bounds for every new source.
    /// Only a qualified axis needs two more comparisons per merge.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn terminal_extent_support_rebuild_is_axis_local() {
        use hyperreal::dispatch_trace;
        let (_, hidden) = crate::test_support::terminal_displacement(-1);
        let points = [
            p3(0, 0, 0),
            Point3::new(hidden, 1.into(), 0.into()),
            p3(1, 2, 0),
        ];
        for (axis, count) in [(p3(0, 1, 0), 4), (p3(1, 0, 0), 8)] {
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                SupportDop3::from_points(&[axis], &points, APPROX)
            });
            let trace = dispatch_trace::take_trace();
            assert!(result.value().is_some());
            assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), count);
        }
    }

    /// An unresolved order permits candidate indices but does not prove
    /// they give the entire interval. Both source orders must contain the
    /// rational probe at the displaced endpoint after either conversion.
    #[test]
    fn witnessed_conversion_keeps_both_source_projections() {
        let axes = [SupportDopAxis3::new([1, 0, 0])];
        for sign in [-1, 1] {
            for reverse in [false, true] {
                let (delta, hidden) = crate::test_support::terminal_displacement(sign);
                let mut points = [p3(0, 0, 0), Point3::new(hidden, 1.into(), 0.into())];
                if reverse {
                    points.reverse();
                }
                let PredicateOutcome::Decided {
                    value: Ok(dop),
                    certainty: Certainty::Approximate,
                    ..
                } = WitnessedSupportDop3::build(&points, &axes, None, APPROX)
                else {
                    panic!("missing qualified support")
                };
                let probe = Point3::new(delta, 0.into(), 0.into());
                let raw = dop.to_support_dop3().unwrap();
                let slab = &dop.slabs[0];
                assert_eq!((slab.min.vertex, slab.max.vertex), (0, 0));
                assert_eq!(raw.slabs()[0], slab.to_support_slab3());
                assert_eq!(
                    raw.classify_point(&probe, APPROX).value(),
                    Some(ConvexPointLocation::Boundary)
                );
                let [lo, hi] = slab
                    .expanded_bounds(&dop.expansion, APPROX)
                    .value()
                    .unwrap()
                    .unwrap();
                assert_eq!(
                    (raw.slabs()[0].min_witness, raw.slabs()[0].max_witness),
                    (None, None)
                );
                assert_eq!(
                    lo.certified_cmp_until(&hi, -2304).ordering(),
                    Some(Ordering::Less)
                );
            }
        }
    }

    /// A nonwitness moving just past the old maximum ties under the
    /// terminal policy. Refresh must replace its raw support expression.
    #[test]
    fn witnessed_conversion_updates_nonwitness_extrema() {
        let axes = [SupportDopAxis3::new([1, 0, 0])];
        let initial = [p3(-2, 0, 0), p3(0, 0, 0), p3(-1, 0, 0)];
        let mut dop = WitnessedSupportDop3::build(&initial, &axes, None, APPROX)
            .value()
            .unwrap()
            .unwrap();
        let original = dop.clone();
        let (delta, hidden) = crate::test_support::terminal_displacement(1);
        let changed = [
            initial[0].clone(),
            initial[1].clone(),
            Point3::new(hidden, 0.into(), 0.into()),
        ];
        assert!(matches!(
            dop.refresh(&changed, &[2], PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        assert_eq!(dop, original);
        assert!(matches!(
            dop.replay(&changed, APPROX),
            PredicateOutcome::Decided {
                value: Err(SupportDopValidationError::EnclosureMismatch),
                certainty: Certainty::Approximate,
                ..
            }
        ));
        let PredicateOutcome::Decided {
            value: Ok(report),
            certainty: Certainty::Approximate,
            ..
        } = dop.refresh(&changed, &[2, 2], APPROX)
        else {
            panic!("missing qualified refresh")
        };
        let probe = Point3::new(delta, 0.into(), 0.into());
        let raw = dop.to_support_dop3().unwrap();
        assert_eq!(
            raw.classify_point(&probe, APPROX).value(),
            Some(ConvexPointLocation::Boundary)
        );
        assert_eq!(report.axes_unchanged, 0);
        assert_eq!(
            (raw.slabs()[0].min_witness, raw.slabs()[0].max_witness),
            (Some(0), None)
        );
        assert_eq!(dop.replay(&changed, APPROX).value(), Some(Ok(())));
        dop.refresh(&initial, &[2], PredicatePolicy::STRICT)
            .value()
            .unwrap()
            .unwrap();
        assert_eq!(dop, original);
    }

    /// A later invalid witness restores both the changed candidate and its
    /// new enclosure on an earlier axis. The retry applies the declared
    /// margin to the full range, including the hidden positive displacement.
    #[test]
    fn witnessed_extension_with_enclosure_rolls_back_before_retry() {
        let axes = [
            SupportDopAxis3::new([1, 0, 0]),
            SupportDopAxis3::new([0, 1, 0]),
        ];
        let points = [
            p3(-2, -2, 0),
            p3(0, 1, 0),
            p3(-1, 0, 0),
            p3(-1, 0, 0),
            p3(-1, 2, 0),
        ];
        let expansion = SupportDopExpansionReport::integer_grid_rounding(2, 1.into());
        let mut dop = WitnessedSupportDop3::build(&points, &axes, Some(expansion), APPROX)
            .value()
            .unwrap()
            .unwrap();
        let original = dop.clone();
        let mut changed = points;
        changed[2].x = (-3).into();
        changed[3].x = crate::test_support::terminal_displacement(1).1;
        changed[4].y = 3.into();
        assert_eq!(
            dop.refresh(&changed, &[2, 3], APPROX).value(),
            Some(Err(SupportDopValidationError::WitnessPointMismatch))
        );
        assert_eq!(dop, original);
        changed[4].y = 2.into();
        let report = dop
            .refresh(&changed, &[2, 3], APPROX)
            .value()
            .unwrap()
            .unwrap();
        assert_eq!(
            (
                report.axes_extended,
                report.axes_unchanged,
                report.axes_rebuilt
            ),
            (1, 1, 0)
        );
        assert_eq!(dop.replay(&changed, APPROX).value(), Some(Ok(())));
        let first = &dop.slabs[0];
        let [lower, upper] = first
            .expanded_bounds(&dop.expansion, APPROX)
            .value()
            .unwrap()
            .unwrap();
        assert_eq!(lower, Real::from(-4));
        assert_eq!(
            upper.certified_cmp_until(&Real::one(), -2304).ordering(),
            Some(Ordering::Greater)
        );
        // The deeper comparison can now prove the original candidate was
        // strictly below the maximum. Re-select it using the new evidence.
        assert_eq!(
            dop.replay(&changed, APPROX).value(),
            Some(Err(SupportDopValidationError::WitnessNotMaximal))
        );
        dop.refresh(&changed, &[3], APPROX)
            .value()
            .unwrap()
            .unwrap();
        assert_eq!(dop.slabs[0].max.vertex, 3);
        assert_eq!(dop.replay(&changed, APPROX).value(), Some(Ok(())));
    }

    /// Only the axis whose final extrema required a terminal comparison
    /// gets the two extra comparisons, independently on build and replay.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn witnessed_enclosure_dispatch_is_axis_local() {
        use hyperreal::dispatch_trace;
        let axes = [
            SupportDopAxis3::new([1, 0, 0]),
            SupportDopAxis3::new([0, 1, 0]),
        ];
        let points = [
            p3(0, 0, 0),
            Point3::new(terminal_zero(), 1.into(), 0.into()),
        ];
        dispatch_trace::reset();
        let dop = dispatch_trace::with_recording(|| {
            WitnessedSupportDop3::build(&points, &axes, None, APPROX)
        })
        .value()
        .unwrap()
        .unwrap();
        assert_eq!(
            dispatch_trace::take_trace().operation_count("hyperlimit", "compare_reals"),
            24
        );
        assert!(dop.slabs[0].enclosure.is_some());
        assert!(dop.slabs[1].enclosure.is_none());
        dispatch_trace::reset();
        assert_eq!(
            dispatch_trace::with_recording(|| dop.replay(&points, APPROX)).value(),
            Some(Ok(()))
        );
        assert_eq!(
            dispatch_trace::take_trace().operation_count("hyperlimit", "compare_reals"),
            18
        );
    }

    /// An exactly negative margin can tie with zero at the terminal.
    /// The only source point must stay in any published expansion.
    #[test]
    fn witnessed_negative_margin_cannot_invert_singleton() {
        let points = [p3(0, 0, 0)];
        let axes = [SupportDopAxis3::new([1, 0, 0])];
        let margin = SupportDopExpansionReport::integer_grid_rounding(
            1,
            crate::test_support::terminal_displacement(-1).1,
        );
        let PredicateOutcome::Decided {
            value: Ok(dop),
            certainty: Certainty::Approximate,
            ..
        } = WitnessedSupportDop3::build(&points, &axes, Some(margin), APPROX)
        else {
            panic!("expected a qualified margin")
        };
        let slab = &dop.slabs[0];
        for policy in [PredicatePolicy::STRICT, APPROX, PredicatePolicy::STRICT] {
            assert_eq!(
                slab.expanded_bounds(&dop.expansion, policy),
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            );
        }
        // The unchecked arithmetic would have inverted this singleton.
        let lo = -dop.expansion.expansion.clone();
        let hi = &dop.expansion.expansion;
        assert_eq!(
            lo.certified_cmp_until(hi, -2304).ordering(),
            Some(Ordering::Greater)
        );
        assert_eq!(
            slab.expanded_bounds(&dop.expansion, APPROX).value(),
            Some(Err(SupportDopValidationError::NegativeExpansion))
        );
    }
}
