//! Shoelace signs, local turns and even-odd classification for polygonal rings.
//!
//! [`crate::RingView`] borrows a cyclic walk in slice order or checked index order.
//! These predicates do not validate simplicity, hole nesting, material side or
//! arrangement topology. Shoelace area and local turn consistency are separate
//! from even-odd membership. Exact coordinates remain authoritative, while the
//! explicit policy controls whether an unresolved decision may use a qualified
//! approximate terminal.
//!
//! [Ring reports](crate::Ring2Report) preserve separate area and turn outcomes.
//! Even-odd edge records share their enclosing outcome’s receipt.
//! Structural validation of parity reports checks internal
//! metadata. [Parity replay](crate::RingEvenOddReport::replay) returns the
//! fresh classification's qualification, independent of the original receipt.
//! All queries borrow the ring. Native rational area sums use constant
//! auxiliary storage. Wide sums, symbolic expressions, scalar predicates
//! and explicit edge reports can allocate. Failed reservations for symbolic
//! product pairs and edge reports return [`crate::RefinementNeed::StorageUnavailable`].
//! Scalar storage can still fail independently. There is no total resource bound.

use crate::error::RingIndexError;
use crate::predicate::PredicatePolicy;
use crate::predicates::decision::{DecisionTrace, UnknownDecision, decided};
use core::cmp::Ordering;

use crate::classify::{PointSegmentLocation, RingConvexity, RingPointLocation};
use crate::geometry::Point2;
use crate::predicate::{Certainty, Escalation, PredicateOutcome, RefinementNeed, Sign};
use crate::predicates::order::compare_reals_with_policy;
use crate::predicates::orient::orient2d_with_policy;
use crate::predicates::segment::classify_collinear_point_segment_with_policy;
use crate::real::{add_ref, mul_ref, sub_ref};
use crate::resolve::{map_outcome, resolve_real_sign, signed_term_filter_iter};
use hyperreal::{Rational, Real, ZeroKnowledge};

/// Independent shoelace and turn decisions plus structural edge counts.
///
/// Produced by [`RingView::report`]. Each decision carries its own certainty
/// and stage or the reason it stopped. A caller using both must consume both
/// receipts. The counts only describe structural zero knowledge. The report
/// neither binds the source nor establishes simplicity or material side.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Ring2Report {
    /// Raw position count, including any explicit closing vertices.
    pub vertex_count: usize,
    /// Cyclic edges with two structurally zero coordinate differences.
    pub known_degenerate_edges: usize,
    /// Edges with one structurally zero and one known nonzero difference.
    pub known_axis_aligned_edges: usize,
    /// Edges with at least one unresolved coordinate difference.
    pub unknown_edge_zero_status: usize,
    /// Sign of the algebraic shoelace sum, including any storage failure.
    pub signed_area: PredicateOutcome<Sign>,
    /// Local consistency of visited turns, including zero-turn receipts.
    pub convexity: PredicateOutcome<RingConvexity>,
}

/// Failure of retained even-odd report metadata validation or source replay.
///
/// The report is a predicate-layer audit trail, not a polygon arrangement data
/// structure. These errors describe checked metadata inconsistencies or a
/// failed source replay; absence of an error does not certify the source
/// geometry, policy admissibility or all producer invariants.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RingEvenOddValidationError {
    /// Short-ring metadata, report length or edge positions violate cyclic traversal order.
    EdgeCountMismatch,
    /// Boundary ray metadata, multiple boundary records or the retained boundary
    /// index disagree with the checked boundary conventions.
    BoundaryMismatch,
    /// The straddle orientation and the segment label disagree on collinearity.
    SegmentLocationMismatch,
    /// A non-boundary edge lacks above flags, or a straddle lacks upward/orientation.
    MissingStraddleFacts,
    /// A non-straddling edge retained orientation/upward facts or a crossing.
    UnexpectedStraddleFacts,
    /// Shared endpoint heights, straddle direction, crossing decision or
    /// aggregate count disagree.
    CrossingMismatch,
    /// Retained crossing parity derives a different point/ring location.
    LocationMismatch,
    /// Fresh classification produced a different report value.
    SourceReplayMismatch,
}

/// Retained decision values for one edge visited by an even-odd point/ring test.
///
/// Boundary is decided first through orientation and collinear segment classification. Only
/// non-boundary y-straddling edges retain the orientation and upward facts used
/// by the crossing-number test.
/// Fields carry no individual certainty, source coordinates or source identity;
/// preserve the enclosing classifier outcome. Publicly constructed records are
/// not automatically proofs, even if structural validation accepts them.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RingEvenOddEdgeReport {
    /// Edge position in ring order, not a global vertex index for indexed input.
    pub edge_index: usize,
    /// Decided point/segment relation, qualified by the enclosing outcome.
    pub segment_location: PointSegmentLocation,
    /// Whether the first edge endpoint is strictly above the query point.
    pub a_above: Option<bool>,
    /// Whether the second edge endpoint is strictly above the query point.
    pub b_above: Option<bool>,
    /// Whether the directed edge goes upward in y.
    /// Must equal `b_above` on a straddle and be absent otherwise.
    pub upward: Option<bool>,
    /// Decided orientation of `(a, b, point)` for y-straddling non-boundary edges.
    pub orientation: Option<Sign>,
    /// Whether this edge toggles even-odd parity for the positive-x ray.
    pub crosses_right: bool,
}

impl RingEvenOddEdgeReport {
    /// Tests whether the retained relation names an endpoint or segment interior.
    /// Performs no geometric replay or certainty check.
    pub const fn is_boundary(&self) -> bool {
        self.segment_location.is_on_segment()
    }

    /// Tests whether both above flags exist and differ.
    /// Does not check orientation, upward direction or their geometric validity.
    pub const fn is_y_straddling(&self) -> bool {
        matches!((self.a_above, self.b_above), (Some(a), Some(b)) if a != b)
    }
}

/// Report-bearing point-in-ring classification under the even-odd rule.
///
/// The coarse result is a [`RingPointLocation`]. This
/// report keeps the per-edge decision values that produced it: boundary
/// point/segment decisions, y-straddle comparisons, orientation signs, crossing
/// toggles, and final parity. The standard crossing-number classifier is
/// evaluated with policy-controlled Real predicates. The report has no own
/// certainty/stage receipt or source geometry; keep its producing outcome.
/// Fields are public, and structural validation does not establish provenance.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RingEvenOddReport {
    /// Coarse point/ring location.
    pub location: RingPointLocation,
    /// Number of cyclic edges in the caller-supplied ring.
    pub edge_count: usize,
    /// Number of retained positive-x ray crossings before classification
    /// terminated.
    pub crossing_count: usize,
    /// Edge position selected by the producer's decided on-segment relation.
    pub boundary_edge: Option<usize>,
    /// Per-edge decisions visited in cyclic order by the producer. A boundary
    /// result stops at the first decided boundary edge; later edges are absent.
    pub edges: Vec<RingEvenOddEdgeReport>,
}

impl RingEvenOddReport {
    /// Validate retained parity, boundary, and edge-crossing facts.
    ///
    /// A short ring requires an empty Outside report. Otherwise positions
    /// must start at zero and follow the entire ring or end at the first
    /// boundary. Consecutive edges must agree on the strict-above flag
    /// at their shared vertex, including the closing pair on a full walk.
    /// Checks straddle direction, collinearity on straddles, crossing count
    /// and final location. Use [`Self::replay`] to check the decisions against
    /// coordinates under a chosen policy.
    pub fn validate(&self) -> Result<(), RingEvenOddValidationError> {
        if self.edge_count < 3 {
            if !self.edges.is_empty() || self.crossing_count != 0 || self.boundary_edge.is_some() {
                return Err(RingEvenOddValidationError::EdgeCountMismatch);
            }
            return if self.location == RingPointLocation::Outside {
                Ok(())
            } else {
                Err(RingEvenOddValidationError::LocationMismatch)
            };
        }

        if self.boundary_edge.is_none() && self.edges.len() != self.edge_count {
            return Err(RingEvenOddValidationError::EdgeCountMismatch);
        }

        let mut crossings = 0_usize;
        let mut boundary = None;
        // A complete walk wraps around. A terminal boundary edge carries
        // no height flags, so a prefix has no closing comparison.
        let mut previous_above = self.edges.last().and_then(|edge| edge.b_above);
        let mut heights_match = true;
        for (position, edge) in self.edges.iter().enumerate() {
            if edge.edge_index >= self.edge_count {
                return Err(RingEvenOddValidationError::EdgeCountMismatch);
            }
            validate_even_odd_edge_report(edge)?;
            if edge.is_boundary() {
                if position + 1 != self.edges.len() {
                    return Err(RingEvenOddValidationError::BoundaryMismatch);
                }
                boundary = Some(edge.edge_index);
            }
            if edge.edge_index != position {
                return Err(RingEvenOddValidationError::EdgeCountMismatch);
            }
            if let (Some(previous), Some(current)) = (previous_above, edge.a_above) {
                // Keep the existing diagnostics for malformed edge order and fields.
                heights_match &= previous == current;
            }
            previous_above = edge.b_above;
            if edge.crosses_right {
                crossings += 1;
            }
        }

        if boundary != self.boundary_edge {
            return Err(RingEvenOddValidationError::BoundaryMismatch);
        }
        if self.crossing_count != crossings {
            return Err(RingEvenOddValidationError::CrossingMismatch);
        }

        let expected = if boundary.is_some() {
            RingPointLocation::Boundary
        } else if crossings % 2 == 1 {
            RingPointLocation::Inside
        } else {
            RingPointLocation::Outside
        };
        if self.location != expected {
            Err(RingEvenOddValidationError::LocationMismatch)
        } else if !heights_match {
            Err(RingEvenOddValidationError::CrossingMismatch)
        } else {
            Ok(())
        }
    }

    /// Check the retained decisions against a fresh even-odd classification.
    ///
    /// Structural errors return an exact [`Escalation::Structural`] rejection
    /// before any predicate runs. Otherwise use the supplied walk's order
    /// and policy. A decided match or [`RingEvenOddValidationError::SourceReplayMismatch`]
    /// carries the weakest certainty and highest stage of the fresh classification.
    /// Its first unresolved predicate returns [`PredicateOutcome::Unknown`]
    /// with the original need and stage, even after a difference was observed.
    ///
    /// Replay compares the raw length, visited edge records and location.
    /// At a boundary only the visited prefix is compared. Matching decisions
    /// do not identify the original coordinates or certify the unvisited
    /// suffix. Retain the original outcome separately for its provenance.
    ///
    /// Use [`RingView::indexed`] for the original index order. The comparison
    /// borrows both inputs without allocating a second report. Scalar work
    /// may allocate and has no local work or memory budget.
    pub fn replay(
        &self,
        ring: RingView<'_>,
        point: &Point2,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<(), RingEvenOddValidationError>> {
        if let Err(error) = self.validate() {
            return PredicateOutcome::decided(Err(error), Certainty::Exact, Escalation::Structural);
        }
        let mut expected = self.edges.iter();
        let mut matches = self.edge_count == ring.len();
        let outcome = even_odd_location(ring, point, policy, |edge| {
            matches &= expected.next() == Some(&edge);
        });
        // Validation already derived the aggregate fields from the retained edges.
        match outcome {
            PredicateOutcome::Decided {
                value,
                certainty,
                stage,
            } => {
                let result = if matches && expected.next().is_none() && value == self.location {
                    Ok(())
                } else {
                    Err(RingEvenOddValidationError::SourceReplayMismatch)
                };
                PredicateOutcome::decided(result, certainty, stage)
            }
            PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
        }
    }
}

/// A borrowed planar walk in slice order or validated index order.
///
/// Both forms preserve repetitions and close the walk cyclically. Empty,
/// short and self-intersecting walks are valid inputs. Copying the view
/// shares the slices without caching any decisions or selecting a policy.
///
/// ```
/// use hyperlimit::{Point2, PredicateOutcome, PredicatePolicy, RingView, Sign};
/// let points = [Point2::new(0.into(), 0.into()), Point2::new(3.into(), 0.into()),
///               Point2::new(0.into(), 2.into())];
/// let ring = RingView::indexed(&points, &[2, 1, 0]).unwrap();
/// let report = ring.report(PredicatePolicy::STRICT);
/// assert!(matches!(report.signed_area, PredicateOutcome::Decided {
///     value: Sign::Negative, certainty: hyperlimit::Certainty::Exact, ..
/// }));
/// assert_eq!(report.convexity, ring.turns(PredicatePolicy::STRICT));
/// ```
#[derive(Clone, Copy)]
pub struct RingView<'a> {
    /// Coordinate storage, which may contain unused vertices.
    points: &'a [Point2],
    /// Positions in cyclic order, or the entire coordinate slice when absent.
    indices: Option<&'a [usize]>,
}

impl<'a> RingView<'a> {
    /// Visit the entire slice in its original order.
    pub fn direct(points: &'a [Point2]) -> Self {
        Self {
            points,
            indices: None,
        }
    }

    /// Borrow a cyclic walk after checking every index in traversal order.
    ///
    /// Returns [`RingIndexError`] at the first out-of-range reference,
    /// even for a short walk or a suffix after a boundary hit. Repetitions
    /// and unused points are allowed. A successful scan takes linear time
    /// and constant space. Reuse the view without rechecking the indices.
    pub fn indexed(points: &'a [Point2], indices: &'a [usize]) -> Result<Self, RingIndexError> {
        for (position, &index) in indices.iter().enumerate() {
            if index >= points.len() {
                return Err(RingIndexError {
                    position,
                    index,
                    vertex_count: points.len(),
                });
            }
        }
        Ok(Self {
            points,
            indices: Some(indices),
        })
    }

    /// Return the sign of twice the signed area of a closed polygonal ring.
    ///
    /// The input may repeat its first vertex at the end; the repeated closing edge
    /// contributes zero. The function constructs the exact shoelace expression
    /// `sum(x_i*y_next - y_i*x_next)` and decides its sign under the policy.
    /// For a simple ring, counterclockwise is positive; for a self-intersecting
    /// walk this is signed algebraic area, not the area of its even-odd filled set.
    /// Fewer than three vertices gives Exact/Structural Zero. Other rational
    /// inputs use Exact/Exact accumulation; symbolic fallback may remain Unknown
    /// or return an Approximate sign. The outcome receipt must be retained.
    /// Native rational reduction borrows coordinates without a term buffer.
    /// Wide arithmetic and symbolic fallback can allocate with ring length.
    /// A failed reservation for symbolic product pairs returns
    /// [`crate::RefinementNeed::StorageUnavailable`] at [`Escalation::Undecided`].
    pub fn area_sign(self, policy: PredicatePolicy) -> PredicateOutcome<Sign> {
        ring_area_sign_by(
            self.len(),
            |i| {
                let p = self.vertex(i);
                [&p.x, &p.y]
            },
            policy,
        )
    }

    /// Classify local turn consistency without computing area or edge counts.
    ///
    /// Omit one structurally equal closing vertex. Fewer than three remaining
    /// positions give exact structural degeneracy. Otherwise visit cyclic
    /// triples starting at the first position. Stop on the first unknown or
    /// once both nonzero signs occur. Zero turns count toward the weakest
    /// certainty and highest stage even though they supply no direction.
    /// All zero turns give degeneracy. Uniform turns do not prove simplicity.
    ///
    /// Unresolved orientations return [`PredicateOutcome::Unknown`] with
    /// their reason and stage.
    /// The scan uses constant state. Scalar operations can allocate and
    /// have no cumulative work or memory limit here.
    pub fn turns(self, policy: PredicatePolicy) -> PredicateOutcome<RingConvexity> {
        let len = open_ring_len(self);
        if len < 3 {
            return PredicateOutcome::decided(
                RingConvexity::Degenerate,
                Certainty::Exact,
                Escalation::Structural,
            );
        }

        let mut trace = DecisionTrace::default();
        let mut saw_positive = false;
        let mut saw_negative = false;
        let mut previous = self.vertex(len - 1);
        for (current, next) in self.edges(len) {
            let sign = match decided(
                orient2d_with_policy(previous, current, next, policy),
                &mut trace,
            ) {
                Ok(sign) => sign,
                Err(unknown) => return unknown.into_outcome(),
            };

            match sign {
                Sign::Positive => saw_positive = true,
                Sign::Negative => saw_negative = true,
                Sign::Zero => {}
            }

            if saw_positive && saw_negative {
                return PredicateOutcome::decided(
                    RingConvexity::MixedTurns,
                    trace.certainty,
                    trace.stage,
                );
            }
            previous = current;
        }

        let value = if saw_positive || saw_negative {
            RingConvexity::LocallyConvex
        } else {
            RingConvexity::Degenerate
        };
        PredicateOutcome::decided(value, trace.certainty, trace.stage)
    }

    /// Evaluate area, then local turns, then structural edge counts.
    ///
    /// A refused symbolic area buffer leaves the area unknown with
    /// [`RefinementNeed::StorageUnavailable`]. Turns and counts are still
    /// evaluated independently. Counts use all raw edges, including a
    /// repeated closing vertex, and are zero below two positions. A known
    /// diagonal contributes to none of the three counters.
    ///
    /// The scans borrow the vertices. Scalar work, limb storage
    /// and symbolic expressions can grow without a local budget. Only the
    /// symbolic area table has a checked reservation.
    pub fn report(self, policy: PredicatePolicy) -> Ring2Report {
        let mut facts = Ring2Report {
            vertex_count: self.len(),
            known_degenerate_edges: 0,
            known_axis_aligned_edges: 0,
            unknown_edge_zero_status: 0,
            signed_area: self.area_sign(policy),
            convexity: self.turns(policy),
        };

        if self.len() < 2 {
            return facts;
        }

        for (current, next) in self.edges(self.len()) {
            let dx = sub_ref(&next.x, &current.x);
            let dy = sub_ref(&next.y, &current.y);

            match (dx.structural_facts().zero, dy.structural_facts().zero) {
                (ZeroKnowledge::Zero, ZeroKnowledge::Zero) => facts.known_degenerate_edges += 1,
                (ZeroKnowledge::Zero, ZeroKnowledge::NonZero)
                | (ZeroKnowledge::NonZero, ZeroKnowledge::Zero) => {
                    facts.known_axis_aligned_edges += 1;
                }
                (ZeroKnowledge::Unknown, _) | (_, ZeroKnowledge::Unknown) => {
                    facts.unknown_edge_zero_status += 1;
                }
                (ZeroKnowledge::NonZero, ZeroKnowledge::NonZero) => {}
            }
        }

        facts
    }

    /// Classify a point against a closed polygonal ring by the even-odd rule with an
    /// explicit predicate escalation policy.
    ///
    /// Each edge's boundary test precedes its positive-x ray-crossing test; this is
    /// one edge-by-edge pass, not a separate global boundary pass. No intersection
    /// coordinates are constructed. Strict-above y comparisons give the vertex
    /// crossing convention, and a repeated closing vertex is accepted.
    ///
    /// Fewer than three supplied vertices returns Outside without testing boundary,
    /// including a query on a supplied point/segment. Other outcomes retain the
    /// weakest consumed certainty and highest stage. The first Unknown stops
    /// traversal. The walk uses constant auxiliary space outside the predicates
    /// and retains no per-edge report.
    pub fn locate_even_odd(
        self,
        point: &Point2,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<RingPointLocation> {
        even_odd_location(self, point, policy, |_| {})
    }

    /// Include both the interior and boundary under the even-odd rule.
    /// Preserve the receipt or unresolved decision from [`Self::locate_even_odd`].
    /// Walks with fewer than three positions return false even at a supplied vertex.
    pub fn contains_even_odd(
        self,
        point: &Point2,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<bool> {
        map_outcome(
            self.locate_even_odd(point, policy),
            RingPointLocation::is_inside_or_boundary,
        )
    }

    /// Locate the point as in [`Self::locate_even_odd`] and retain each visited edge.
    /// Edge indices are traversal positions, including when vertices repeat.
    /// A boundary hit ends the report at that edge. Keep the enclosing outcome
    /// for the combined certainty and stage. Uncertainty publishes no prefix.
    ///
    /// For at least three positions, reserve a full walk before any predicates.
    /// Reservation failure returns [`RefinementNeed::StorageUnavailable`] at
    /// [`Escalation::Undecided`]. Scalar allocations remain independently unbounded.
    pub fn even_odd_report(
        self,
        point: &Point2,
        policy: PredicatePolicy,
    ) -> PredicateOutcome<RingEvenOddReport> {
        let mut edges = Vec::new();
        if self.len() >= 3 && edges.try_reserve_exact(self.len()).is_err() {
            return PredicateOutcome::unknown(
                RefinementNeed::StorageUnavailable,
                Escalation::Undecided,
            );
        }
        let mut report = RingEvenOddReport {
            location: RingPointLocation::Outside,
            edge_count: self.len(),
            crossing_count: 0,
            boundary_edge: None,
            edges,
        };
        let outcome = even_odd_location(self, point, policy, |edge| {
            if edge.is_boundary() {
                report.boundary_edge = Some(edge.edge_index);
            }
            report.crossing_count += usize::from(edge.crosses_right);
            report.edges.push(edge);
        });
        map_outcome(outcome, |location| {
            report.location = location;
            report
        })
    }

    /// Visit the cyclic edges of a prefix of the walk. Turn scans can
    /// omit one closing vertex while edge counts use every position.
    fn edges(self, len: usize) -> impl Iterator<Item = (&'a Point2, &'a Point2)> {
        (0..len).map(move |i| {
            let next = if i + 1 == len { 0 } else { i + 1 };
            (self.vertex(i), self.vertex(next))
        })
    }

    /// Raw number of positions, including any explicit closing vertices.
    fn len(self) -> usize {
        self.indices.map_or(self.points.len(), <[usize]>::len)
    }

    /// Borrow a vertex at a position strictly below the raw length.
    fn vertex(self, i: usize) -> &'a Point2 {
        &self.points[self.indices.map_or(i, |ring| ring[i])]
    }
}

/// Sign the shoelace sum of a stable, replayable coordinate projection.
///
/// The accessor must return the same pair for each position below `len`.
/// Try the rational kernel before symbolic construction. Keep both products
/// per edge for the lazy filter, without redoing multiplications or inspecting
/// facts before the structural decision. A failed reservation publishes no
/// sign. Arithmetic and refinement have no cumulative work or memory budget.
pub(super) fn ring_area_sign_by<'a>(
    len: usize,
    coordinates: impl Fn(usize) -> [&'a Real; 2] + Copy,
    policy: PredicatePolicy,
) -> PredicateOutcome<Sign> {
    if len < 3 {
        return PredicateOutcome::decided(Sign::Zero, Certainty::Exact, Escalation::Structural);
    }
    if let Some(outcome) = exact_rational_ring_area_sign(len, coordinates) {
        return outcome;
    }

    let mut products = Vec::new();
    if products.try_reserve_exact(len).is_err() {
        return PredicateOutcome::unknown(
            RefinementNeed::StorageUnavailable,
            Escalation::Undecided,
        );
    }
    let mut area: Option<Real> = None;
    for index in 0..len {
        let [x, y] = coordinates(index);
        let [next_x, next_y] = coordinates((index + 1) % len);
        let positive = mul_ref(x, next_y);
        let negative = mul_ref(y, next_x);
        let wedge = sub_ref(&positive, &negative);
        products.push([positive, negative]);
        area = Some(match area {
            Some(current) => add_ref(&current, &wedge),
            None => wedge,
        });
    }

    let area = area.expect("three or more points produce at least one wedge");
    resolve_real_sign(
        &area,
        policy,
        || {
            signed_term_filter_iter(products.iter().flat_map(|[positive, negative]| {
                [(positive, Sign::Positive), (negative, Sign::Negative)]
            }))
        },
        || None,
        RefinementNeed::RealRefinement,
    )
}

/// Compare rational products without materializing the sum. Require stable
/// coordinate pairs throughout replay. A nonrational storage class declines
/// the entire path without proving irrationality. Success is Exact/Exact.
fn exact_rational_ring_area_sign<'a>(
    len: usize,
    coordinates: impl Fn(usize) -> [&'a Real; 2] + Copy,
) -> Option<PredicateOutcome<Sign>> {
    for index in 0..len {
        let [x, y] = coordinates(index);
        x.exact_rational_ref()?;
        y.exact_rational_ref()?;
    }
    let rational = |i| {
        coordinates(i).map(|v| {
            v.exact_rational_ref()
                .expect("checked rational coordinates")
        })
    };
    let products = (0..len).flat_map(|index| {
        let [x, y] = rational(index);
        let [next_x, next_y] = rational((index + 1) % len);
        [(true, [x, next_y]), (false, [y, next_x])]
    });
    let sign = match Rational::signed_product_sum2_ordering_iter(products) {
        Ordering::Less => Sign::Negative,
        Ordering::Equal => Sign::Zero,
        Ordering::Greater => Sign::Positive,
    };
    Some(PredicateOutcome::decided(
        sign,
        Certainty::Exact,
        Escalation::Exact,
    ))
}

/// Visit a checked ring in source order. Test orientation and boundary
/// before strict-above comparisons. Emit each decided edge once, stopping
/// at a boundary or the first unresolved predicate. Scalar work can allocate.
fn even_odd_location(
    view: RingView<'_>,
    point: &Point2,
    policy: PredicatePolicy,
    mut record: impl FnMut(RingEvenOddEdgeReport),
) -> PredicateOutcome<RingPointLocation> {
    let len = view.len();
    if len < 3 {
        return PredicateOutcome::decided(
            RingPointLocation::Outside,
            Certainty::Exact,
            Escalation::Structural,
        );
    }
    let mut trace = DecisionTrace::default();
    let mut inside = false;
    for index in 0..len {
        let a = view.vertex(index);
        let b = view.vertex((index + 1) % len);

        // The orientation is needed both for the complete point/segment report
        // and, on y-straddling edges, for crossing parity. Decide it once and
        // retain the result for both decisions.
        let orientation = match decided(orient2d_with_policy(a, b, point, policy), &mut trace) {
            Ok(sign) => sign,
            Err(unknown) => return unknown.into_outcome(),
        };
        let segment_location = match orientation {
            Sign::Zero => match decided(
                classify_collinear_point_segment_with_policy(a, b, point, policy),
                &mut trace,
            ) {
                Ok(location) => location,
                Err(unknown) => return unknown.into_outcome(),
            },
            Sign::Positive | Sign::Negative => PointSegmentLocation::OffLine,
        };
        if segment_location.is_on_segment() {
            record(RingEvenOddEdgeReport {
                edge_index: index,
                segment_location,
                a_above: None,
                b_above: None,
                upward: None,
                orientation: None,
                crosses_right: false,
            });
            return PredicateOutcome::decided(
                RingPointLocation::Boundary,
                trace.certainty,
                trace.stage,
            );
        }

        let a_above = match compare_greater(&a.y, &point.y, policy, &mut trace) {
            Ok(value) => value,
            Err(unknown) => return unknown.into_outcome(),
        };
        let b_above = match compare_greater(&b.y, &point.y, policy, &mut trace) {
            Ok(value) => value,
            Err(unknown) => return unknown.into_outcome(),
        };
        if a_above == b_above {
            record(RingEvenOddEdgeReport {
                edge_index: index,
                segment_location,
                a_above: Some(a_above),
                b_above: Some(b_above),
                upward: None,
                orientation: None,
                crosses_right: false,
            });
            continue;
        }

        // For certified comparisons a y-straddle proves endpoint order: if only
        // b is above the query then b > a, otherwise b < a. Reuse the decision;
        // any terminal qualification remains in the enclosing trace receipt.
        let upward = b_above;

        let crosses_right = matches!(
            (upward, orientation),
            (true, Sign::Positive) | (false, Sign::Negative)
        );
        if crosses_right {
            inside = !inside;
        }
        record(RingEvenOddEdgeReport {
            edge_index: index,
            segment_location,
            a_above: Some(a_above),
            b_above: Some(b_above),
            upward: Some(upward),
            orientation: Some(orientation),
            crosses_right,
        });
    }

    PredicateOutcome::decided(
        if inside {
            RingPointLocation::Inside
        } else {
            RingPointLocation::Outside
        },
        trace.certainty,
        trace.stage,
    )
}

/// Checks boundary/straddle metadata shape and the stored crossing truth table.
///
/// Boundary labels require absent ray metadata. Other edges need both
/// above flags. Only straddles retain direction and orientation, which must
/// agree with the second flag and segment relation respectively.
fn validate_even_odd_edge_report(
    edge: &RingEvenOddEdgeReport,
) -> Result<(), RingEvenOddValidationError> {
    if edge.is_boundary() {
        if edge.a_above.is_some()
            || edge.b_above.is_some()
            || edge.upward.is_some()
            || edge.orientation.is_some()
            || edge.crosses_right
        {
            return Err(RingEvenOddValidationError::BoundaryMismatch);
        }
        return Ok(());
    }

    let (Some(a_above), Some(b_above)) = (edge.a_above, edge.b_above) else {
        return Err(RingEvenOddValidationError::MissingStraddleFacts);
    };
    if a_above == b_above {
        if edge.upward.is_some() || edge.orientation.is_some() || edge.crosses_right {
            return Err(RingEvenOddValidationError::UnexpectedStraddleFacts);
        }
        return Ok(());
    }

    let (Some(upward), Some(orientation)) = (edge.upward, edge.orientation) else {
        return Err(RingEvenOddValidationError::MissingStraddleFacts);
    };
    if upward != b_above {
        return Err(RingEvenOddValidationError::CrossingMismatch);
    }
    if (orientation == Sign::Zero)
        != (edge.segment_location == PointSegmentLocation::CollinearOutside)
    {
        return Err(RingEvenOddValidationError::SegmentLocationMismatch);
    }
    let expected_crosses = matches!(
        (upward, orientation),
        (true, Sign::Positive) | (false, Sign::Negative)
    );
    if edge.crosses_right == expected_crosses {
        Ok(())
    } else {
        Err(RingEvenOddValidationError::CrossingMismatch)
    }
}

/// Omits one final vertex only when it is structurally equal to the first.
/// Uses point PartialEq, not policy-decided mathematical coordinate equality;
/// no interior duplicates or additional repeated closing vertices are removed.
fn open_ring_len(points: RingView<'_>) -> usize {
    let mut len = points.len();
    if len > 1 && points.vertex(0) == points.vertex(len - 1) {
        len -= 1;
    }
    len
}

/// Extracts a strict-greater comparison while joining its decided receipt.
/// Unknown returns its hint/stage without modifying the local trace.
fn compare_greater(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Result<bool, UnknownDecision> {
    Ok(decided(compare_reals_with_policy(left, right, policy), trace)? == Ordering::Greater)
}

/// Finite ring fixtures, report consistency checks and policy-uncertainty controls.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::predicates::decision::{certainty_rank, stage_rank};

    /// Allows terminal decisions while ordinary rational fixtures remain exact.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    /// Constructs an exact integer planar fixture.
    fn p2(x: i32, y: i32) -> Point2 {
        Point2::new(hyperreal::Real::from(x), hyperreal::Real::from(y))
    }

    /// Constructs rational coordinates with a caller-supplied nonzero denominator.
    fn rational_p2(x: i32, y: i32, denominator: i32) -> Point2 {
        Point2::new(
            (hyperreal::Real::from(x) / hyperreal::Real::from(denominator)).unwrap(),
            (hyperreal::Real::from(y) / hyperreal::Real::from(denominator)).unwrap(),
        )
    }

    /// Retains a proved unit-circle identity before returning a separate
    /// angle-addition zero used to exercise the current unresolved frontier.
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
    /// Checks clockwise/counterclockwise rectangle signs and collinear/empty zeros.
    fn ring_area_sign_classifies_winding_and_degenerate_rings() {
        let ccw = [p2(0, 0), p2(4, 0), p2(4, 3), p2(0, 3)];
        let cw = [p2(0, 0), p2(0, 3), p2(4, 3), p2(4, 0)];
        let line = [p2(0, 0), p2(1, 1), p2(2, 2)];

        assert_eq!(
            RingView::direct(&ccw).area_sign(APPROX).value(),
            Some(Sign::Positive)
        );
        assert_eq!(
            RingView::direct(&cw).area_sign(APPROX).value(),
            Some(Sign::Negative)
        );
        assert_eq!(
            RingView::direct(&line).area_sign(APPROX).value(),
            Some(Sign::Zero)
        );
        assert_eq!(
            RingView::direct(&[]).area_sign(APPROX).value(),
            Some(Sign::Zero)
        );
    }

    #[test]
    /// Requires a positive Exact/Exact receipt for rational coordinates.
    /// The assertion checks the receipt, not an allocation or dispatch count.
    fn exact_rational_ring_area_uses_sign_only_accumulation() {
        let ring = [
            rational_p2(0, 0, 11),
            rational_p2(40, 0, 11),
            rational_p2(40, 40, 11),
            rational_p2(0, 40, 11),
        ];
        let outcome = RingView::direct(&ring).area_sign(APPROX);
        assert!(matches!(
            outcome,
            PredicateOutcome::Decided {
                value: Sign::Positive,
                certainty: Certainty::Exact,
                stage: Escalation::Exact,
            }
        ));
    }

    #[test]
    /// Checks square location values and closed-boundary Boolean membership.
    fn point_ring_even_odd_classifies_inside_outside_and_boundary() {
        let ring = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];

        assert_eq!(
            RingView::direct(&ring)
                .locate_even_odd(&p2(2, 2), APPROX)
                .value(),
            Some(RingPointLocation::Inside)
        );
        assert_eq!(
            RingView::direct(&ring)
                .locate_even_odd(&p2(5, 2), APPROX)
                .value(),
            Some(RingPointLocation::Outside)
        );
        assert_eq!(
            RingView::direct(&ring)
                .locate_even_odd(&p2(4, 2), APPROX)
                .value(),
            Some(RingPointLocation::Boundary)
        );
        assert_eq!(
            RingView::direct(&ring)
                .contains_even_odd(&p2(4, 2), APPROX)
                .value(),
            Some(true)
        );
    }

    #[test]
    /// Checks a square interior's one crossing, all edge records and source replay.
    /// The source comparison must be exact under the terminal-enabled policy.
    fn point_ring_even_odd_report_retains_crossing_parity() {
        let ring = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
        let point = p2(2, 2);
        let report = RingView::direct(&ring)
            .even_odd_report(&point, APPROX)
            .value()
            .expect("axis-aligned square containment should decide exactly");

        assert_eq!(report.location, RingPointLocation::Inside);
        assert_eq!(report.edge_count, 4);
        assert_eq!(report.boundary_edge, None);
        assert_eq!(report.crossing_count, 1);
        assert_eq!(report.edges.len(), 4);
        assert_eq!(
            report
                .edges
                .iter()
                .filter(|edge| edge.crosses_right)
                .count(),
            1
        );
        assert_eq!(report.validate(), Ok(()));
        assert_eq!(
            report.replay(RingView::direct(&ring), &point, APPROX),
            PredicateOutcome::decided(Ok(()), Certainty::Exact, Escalation::Exact)
        );
    }

    /// Rejection for a different location still requires all four
    /// orientations and eight height comparisons. Malformed metadata
    /// must fail before the classifier consumes any decisions.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn parity_replay_distinguishes_geometric_and_structural_rejections() {
        use hyperreal::dispatch_trace as trace;
        let ring = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
        let view = RingView::direct(&ring);
        for policy in [PredicatePolicy::STRICT, APPROX] {
            let mut report = RingView::direct(&ring)
                .even_odd_report(&p2(2, 0), policy)
                .value()
                .unwrap();
            let query = p2(2, 2);
            trace::reset();
            let mismatch = trace::with_recording(|| report.replay(view, &query, policy));
            assert_eq!(
                mismatch,
                PredicateOutcome::decided(
                    Err(RingEvenOddValidationError::SourceReplayMismatch),
                    Certainty::Exact,
                    Escalation::Exact
                )
            );
            let rows = trace::take_trace();
            assert_eq!(
                rows.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
                4
            );
            assert_eq!(
                rows.path_count("hyperlimit", "compare_reals", "exact-rational"),
                8
            );
            assert_eq!(rows.layer_count("hyperlimit"), 12);
            report.edges[0].crosses_right = true;
            trace::reset();
            let malformed = trace::with_recording(|| report.replay(view, &query, policy));
            assert_eq!(
                malformed,
                PredicateOutcome::decided(
                    Err(RingEvenOddValidationError::BoundaryMismatch),
                    Certainty::Exact,
                    Escalation::Structural
                )
            );
            assert_eq!(trace::take_trace().layer_count("hyperlimit"), 0);
        }
    }

    #[test]
    /// Checks a boundary prefix with no crossings and rejection of a removed boundary index.
    fn point_ring_even_odd_report_keeps_boundary_and_parity_distinct() {
        let ring = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
        let point = p2(4, 2);
        let report = RingView::direct(&ring)
            .even_odd_report(&point, APPROX)
            .value()
            .expect("edge boundary should decide exactly");

        assert_eq!(report.location, RingPointLocation::Boundary);
        assert_eq!(report.boundary_edge, Some(1));
        assert_eq!(report.crossing_count, 0);
        assert!(report.edges.last().is_some_and(|edge| edge.is_boundary()));
        assert_eq!(report.validate(), Ok(()));

        let mut forged = report.clone();
        forged.boundary_edge = None;
        assert_eq!(
            forged.validate(),
            Err(RingEvenOddValidationError::EdgeCountMismatch)
        );
    }

    #[test]
    /// Checks diamond inside/outside parity when the ray passes through vertex heights.
    fn point_ring_even_odd_report_handles_vertex_straddles_without_double_counting() {
        let diamond = [p2(0, 2), p2(2, 4), p2(4, 2), p2(2, 0)];
        let inside = RingView::direct(&diamond)
            .even_odd_report(&p2(2, 2), APPROX)
            .value()
            .expect("diamond interior should decide exactly");
        let outside = RingView::direct(&diamond)
            .even_odd_report(&p2(5, 2), APPROX)
            .value()
            .expect("diamond exterior should decide exactly");

        assert_eq!(inside.location, RingPointLocation::Inside);
        assert_eq!(inside.crossing_count, 1);
        assert_eq!(inside.validate(), Ok(()));
        assert_eq!(outside.location, RingPointLocation::Outside);
        assert_eq!(outside.crossing_count, 0);
        assert_eq!(outside.validate(), Ok(()));
    }

    #[test]
    /// Requires CollinearOutside metadata for a query beyond a horizontal square edge.
    fn point_ring_even_odd_report_retains_collinear_outside_edge_evidence() {
        let ring = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
        let report = RingView::direct(&ring)
            .even_odd_report(&p2(6, 0), APPROX)
            .value()
            .expect("collinear exterior point should decide exactly");

        assert_eq!(report.location, RingPointLocation::Outside);
        assert_eq!(
            report.edges[0].segment_location,
            PointSegmentLocation::CollinearOutside
        );
        assert_eq!(report.validate(), Ok(()));
    }

    #[test]
    /// Check the indexed square’s parity, edge records and invalid reference diagnostic.
    /// Replay borrows the original indices and ignores the unused point.
    fn indexed_ring_even_odd_report_replays_caller_topology() {
        let points = [p2(9, 9), p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
        let ring = [1, 2, 3, 4];
        let point = p2(2, 2);
        let report = RingView::indexed(&points, &ring)
            .unwrap()
            .even_odd_report(&point, APPROX)
            .value()
            .expect("indexed square containment should decide exactly");

        assert_eq!(report.location, RingPointLocation::Inside);
        assert_eq!(report.crossing_count, 1);
        assert_eq!(report.validate(), Ok(()));
        let view = RingView::indexed(&points, &ring).unwrap();
        assert_eq!(
            report.replay(view, &point, APPROX),
            PredicateOutcome::decided(Ok(()), Certainty::Exact, Escalation::Exact)
        );
        let reversed = RingView::indexed(&points, &[4, 3, 2, 1]).unwrap();
        assert_eq!(
            report.replay(reversed, &point, APPROX),
            PredicateOutcome::decided(
                Err(RingEvenOddValidationError::SourceReplayMismatch),
                Certainty::Exact,
                Escalation::Exact
            )
        );
        assert_eq!(
            RingView::indexed(&points, &[1, 99]).err(),
            Some(RingIndexError {
                position: 1,
                index: 99,
                vertex_count: points.len()
            })
        );
    }

    #[test]
    /// Checks square interior membership with an explicitly repeated closing vertex.
    fn point_ring_even_odd_accepts_repeated_closing_vertex() {
        let ring = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4), p2(0, 0)];

        assert_eq!(
            RingView::direct(&ring)
                .locate_even_odd(&p2(1, 1), APPROX)
                .value(),
            Some(RingPointLocation::Inside)
        );
    }

    #[test]
    /// Checks raw duplicate-closing edge counts alongside area and local-turn summaries.
    fn ring_facts_count_raw_edges_but_classify_open_turns() {
        let ring = [p2(0, 0), p2(4, 0), p2(4, 3), p2(0, 3), p2(0, 0)];
        let facts = RingView::direct(&ring).report(APPROX);

        assert_eq!(facts.vertex_count, 5);
        assert_eq!(facts.known_degenerate_edges, 1);
        assert_eq!(facts.known_axis_aligned_edges, 4);
        assert_eq!(facts.unknown_edge_zero_status, 0);
        assert_eq!(
            facts.signed_area,
            PredicateOutcome::decided(Sign::Positive, Certainty::Exact, Escalation::Exact)
        );
        assert_eq!(
            facts.convexity,
            PredicateOutcome::decided(
                RingConvexity::LocallyConvex,
                Certainty::Exact,
                Escalation::Exact
            )
        );
    }

    #[test]
    /// Check area, location, turns and inclusive membership on the same indexed walk.
    fn indexed_ring_predicates_reuse_caller_topology() {
        let points = [p2(9, 9), p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
        let ring = [1, 2, 3, 4];
        let view = RingView::indexed(&points, &ring).unwrap();

        assert_eq!(view.area_sign(APPROX).value(), Some(Sign::Positive));
        assert_eq!(
            view.locate_even_odd(&p2(2, 2), APPROX).value(),
            Some(RingPointLocation::Inside)
        );
        assert_eq!(
            view.turns(APPROX),
            PredicateOutcome::decided(
                RingConvexity::LocallyConvex,
                Certainty::Exact,
                Escalation::Exact
            )
        );
        assert_eq!(
            RingView::indexed(&points, &[1, 99]).err(),
            Some(RingIndexError {
                position: 1,
                index: 99,
                vertex_count: 5
            })
        );

        assert_eq!(
            RingView::direct(&points[1..]).turns(APPROX),
            PredicateOutcome::decided(
                RingConvexity::LocallyConvex,
                Certainty::Exact,
                Escalation::Exact
            )
        );
        assert_eq!(
            view.contains_even_odd(&p2(2, 2), PredicatePolicy::STRICT)
                .value(),
            Some(true)
        );
    }

    #[test]
    /// Require the unresolved height to stop every query on either traversal.
    fn strict_even_odd_classifier_propagates_unresolved_comparisons() {
        let ring = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
        let point = Point2::new(Real::from(2), terminal_zero());
        assert!(matches!(
            RingView::direct(&ring).even_odd_report(&point, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));

        assert!(matches!(
            RingView::direct(&ring).locate_even_odd(&point, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            RingView::indexed(&ring, &[0, 1, 2, 3])
                .unwrap()
                .locate_even_odd(&point, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            RingView::direct(&ring).contains_even_odd(&point, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            RingView::indexed(&ring, &[0, 1, 2, 3])
                .unwrap()
                .contains_even_odd(&point, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
    }

    #[test]
    /// Checks empty/diagonal/unknown-zero summaries and typed invalid-index area failure.
    fn ring_facts_cover_empty_indexed_diagonal_and_unknown_edges() {
        let empty = RingView::direct(&[]).report(APPROX);
        assert_eq!(empty.vertex_count, 0);
        assert_eq!(empty.known_degenerate_edges, 0);

        let diagonal = [p2(0, 0), p2(1, 1), p2(2, 3)];
        let facts = RingView::indexed(&diagonal, &[0, 1, 2])
            .unwrap()
            .report(APPROX);
        assert_eq!(facts.vertex_count, 3);
        assert_eq!(facts.known_axis_aligned_edges, 0);
        assert_eq!(facts.unknown_edge_zero_status, 0);

        let unresolved = [
            p2(0, 0),
            Point2::new(terminal_zero(), Real::from(1)),
            p2(2, 2),
        ];
        let facts = RingView::direct(&unresolved).report(PredicatePolicy::STRICT);
        assert!(facts.unknown_edge_zero_status > 0);

        let expected = RingIndexError {
            position: 1,
            index: 9,
            vertex_count: diagonal.len(),
        };
        let invalid = RingView::indexed(&diagonal, &[0, 9]);
        assert_eq!(invalid.map(|view| view.report(APPROX)), Err(expected));
        assert_eq!(invalid.map(|view| view.area_sign(APPROX)), Err(expected));
    }

    #[test]
    /// Checks short-ring Outside report values and strict replay, even at a supplied point.
    /// Short walks replay structurally without evaluating an edge.
    fn degenerate_ring_reports_are_exact_and_replayable() {
        for ring in [&[][..], &[p2(0, 0)][..], &[p2(0, 0), p2(1, 0)][..]] {
            let report = RingView::direct(ring)
                .even_odd_report(&p2(0, 0), PredicatePolicy::STRICT)
                .value()
                .expect("rings with fewer than three points have an exact outside result");
            assert_eq!(report.location, RingPointLocation::Outside);
            assert_eq!(report.edge_count, ring.len());
            assert_eq!(report.validate(), Ok(()));
            assert_eq!(
                report.replay(RingView::direct(ring), &p2(0, 0), PredicatePolicy::STRICT),
                PredicateOutcome::decided(Ok(()), Certainty::Exact, Escalation::Structural)
            );
        }
    }

    #[test]
    /// Checks metadata rejection when the retained boundary index differs from its edge.
    fn ring_report_validation_rejects_a_different_boundary_index() {
        let ring = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
        let point = p2(4, 2);
        let mut report = RingView::direct(&ring)
            .even_odd_report(&point, APPROX)
            .value()
            .expect("boundary classification should decide");
        report.boundary_edge = Some(0);
        assert_eq!(
            report.validate(),
            Err(RingEvenOddValidationError::BoundaryMismatch)
        );
    }

    #[test]
    /// Checks short, uniform-turn, zero-turn, mixed-turn and strict unresolved summaries.
    fn ring_convexity_covers_turn_classes_and_unresolved_turns() {
        assert_eq!(
            RingView::direct(&[p2(0, 0), p2(1, 0)]).turns(APPROX),
            PredicateOutcome::decided(
                RingConvexity::Degenerate,
                Certainty::Exact,
                Escalation::Structural
            )
        );
        assert_eq!(
            RingView::direct(&[p2(0, 0), p2(0, 2), p2(2, 2), p2(2, 0)]).turns(APPROX),
            PredicateOutcome::decided(
                RingConvexity::LocallyConvex,
                Certainty::Exact,
                Escalation::Exact
            )
        );
        assert_eq!(
            RingView::direct(&[p2(0, 0), p2(1, 1), p2(2, 2)]).turns(APPROX),
            PredicateOutcome::decided(
                RingConvexity::Degenerate,
                Certainty::Exact,
                Escalation::Exact
            )
        );
        assert_eq!(
            RingView::direct(&[p2(0, 0), p2(2, 0), p2(1, 1), p2(2, 2), p2(0, 2)]).turns(APPROX),
            PredicateOutcome::decided(
                RingConvexity::MixedTurns,
                Certainty::Exact,
                Escalation::Exact
            )
        );

        let unresolved = [
            p2(0, 0),
            p2(1, 0),
            Point2::new(Real::from(2), terminal_zero()),
        ];
        assert_eq!(
            RingView::direct(&unresolved).turns(PredicatePolicy::STRICT),
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
        );
    }

    /// The five-site rectangle has one collinear triple. Only that
    /// orientation depends on an unresolved zero. Its qualification must
    /// survive later exact turns, including an early mixed-turn exit.
    #[test]
    fn turn_receipts_include_zero_turns_and_remain_separate_from_area() {
        let mut points = vec![
            p2(0, 0),
            p2(1, 0),
            Point2::new(2.into(), terminal_zero()),
            p2(2, 2),
            p2(0, 2),
        ];
        let strict = PredicatePolicy::STRICT;
        let unresolved =
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided);
        for (len, expected) in [
            (5, RingConvexity::LocallyConvex),
            (6, RingConvexity::MixedTurns),
        ] {
            if len == 6 {
                points.insert(3, p2(1, 1));
            }
            let ids: Vec<_> = (0..len).collect();
            for view in [
                RingView::direct(&points),
                RingView::indexed(&points, &ids).unwrap(),
            ] {
                let report = view.report(strict);
                assert!(matches!(
                    report.signed_area,
                    PredicateOutcome::Decided {
                        value: Sign::Positive,
                        certainty: Certainty::Exact,
                        ..
                    }
                ));
                assert_eq!(report.convexity, unresolved);
                let qualified = view.report(APPROX);
                assert_eq!(qualified.signed_area, report.signed_area);
                assert_eq!(
                    qualified.convexity,
                    PredicateOutcome::decided(
                        expected,
                        Certainty::Approximate,
                        Escalation::Refined
                    )
                );
                assert_eq!(view.turns(APPROX), qualified.convexity);
                assert_eq!(view.turns(strict), unresolved);
                assert_eq!(view.report(strict), report);
            }
        }
        // Restricting to the first three sites makes both decisions
        // depend on the same unresolved identity.
        let view = RingView::direct(&points[..3]);
        assert_eq!(
            view.report(strict).signed_area,
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
        );
        let report = view.report(APPROX);
        assert_eq!(
            report.signed_area,
            PredicateOutcome::decided(Sign::Zero, Certainty::Approximate, Escalation::Refined)
        );
        assert_eq!(
            report.convexity,
            PredicateOutcome::decided(
                RingConvexity::Degenerate,
                Certainty::Approximate,
                Escalation::Refined
            )
        );
    }

    /// Two laps of the same square double signed area but cancel parity.
    /// Reversing both laps reverses the area sign and preserves the two
    /// crossings. Repeated positions are part of the walk, including in replay.
    #[test]
    fn ring_double_winding_keeps_area_and_parity_separate() {
        let points = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
        let query = p2(2, 2);
        for (indices, sign) in [
            ([0, 1, 2, 3, 0, 1, 2, 3], Sign::Positive),
            ([3, 2, 1, 0, 3, 2, 1, 0], Sign::Negative),
        ] {
            let view = RingView::indexed(&points, &indices).unwrap();
            for policy in [PredicatePolicy::STRICT, APPROX] {
                assert_eq!(
                    view.area_sign(policy),
                    PredicateOutcome::decided(sign, Certainty::Exact, Escalation::Exact)
                );
                let report = view.even_odd_report(&query, policy);
                let PredicateOutcome::Decided {
                    value,
                    certainty: Certainty::Exact,
                    stage: Escalation::Exact,
                } = report
                else {
                    panic!("rational double walk requires exact parity");
                };
                assert_eq!(value.edges.len(), 8);
                assert_eq!(value.crossing_count, 2);
                assert_eq!(value.location, RingPointLocation::Outside);
                assert_eq!(
                    value.replay(view, &query, policy),
                    PredicateOutcome::decided(Ok(()), Certainty::Exact, Escalation::Exact)
                );
                assert_eq!(
                    view.contains_even_odd(&query, policy),
                    PredicateOutcome::decided(false, Certainty::Exact, Escalation::Exact)
                );
            }
        }
    }

    /// A bad index preempts even a boundary hit at the first position.
    /// Repeated errors identify the first invalid reference without scalar work.
    #[test]
    fn indexed_ring_rejects_first_bad_reference_before_every_query() {
        let points = [
            p2(0, 0),
            p2(1, 0),
            Point2::new(Real::from(2), terminal_zero()),
        ];
        let ids = [0, 1, 2, 3, usize::MAX];
        let expected = RingIndexError {
            position: 3,
            index: 3,
            vertex_count: 3,
        };
        assert_eq!(
            expected.to_string(),
            "ring position 3 references vertex 3 in a table of 3 vertices"
        );
        for policy in [PredicatePolicy::STRICT, APPROX] {
            let check = || {
                let invalid = RingView::indexed(&points, &ids);
                assert_eq!(invalid.map(|v| v.report(policy)), Err(expected));
                assert_eq!(invalid.map(|v| v.turns(policy)), Err(expected));
                assert_eq!(invalid.map(|v| v.area_sign(policy)), Err(expected));
                assert_eq!(
                    invalid.map(|v| v.locate_even_odd(&points[0], policy)),
                    Err(expected)
                );
                assert_eq!(
                    invalid.map(|v| v.contains_even_odd(&points[0], policy)),
                    Err(expected)
                );
                assert_eq!(
                    invalid.map(|v| v.even_odd_report(&points[0], policy)),
                    Err(expected)
                );
            };
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                trace::with_recording(check);
                assert!(trace::take_trace().dispatch.is_empty());
            }
            #[cfg(not(feature = "dispatch-trace"))]
            check();
        }
    }

    /// A reversed explicitly closed square has four negative turns and
    /// one collapsed edge. Invalid and short walks have distinct contracts.
    #[test]
    fn indexed_report_preserves_raw_counts_and_effective_turns() {
        let points = [p2(0, 0), p2(2, 0), p2(2, 2), p2(0, 2)];
        assert_eq!(
            RingView::indexed(&points, &[0, 4]).err(),
            Some(RingIndexError {
                position: 1,
                index: 4,
                vertex_count: 4
            })
        );
        for policy in [PredicatePolicy::STRICT, APPROX] {
            let short = RingView::indexed(&points, &[0, 1, 0]).unwrap();
            assert_eq!(
                short.turns(policy),
                PredicateOutcome::decided(
                    RingConvexity::Degenerate,
                    Certainty::Exact,
                    Escalation::Structural
                )
            );
            let view = RingView::indexed(&points, &[0, 3, 2, 1, 0]).unwrap();
            let expected = Ring2Report {
                vertex_count: 5,
                known_degenerate_edges: 1,
                known_axis_aligned_edges: 4,
                unknown_edge_zero_status: 0,
                signed_area: PredicateOutcome::decided(
                    Sign::Negative,
                    Certainty::Exact,
                    Escalation::Exact,
                ),
                convexity: PredicateOutcome::decided(
                    RingConvexity::LocallyConvex,
                    Certainty::Exact,
                    Escalation::Exact,
                ),
            };
            assert_eq!(view.report(policy), expected);
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                assert_eq!(trace::with_recording(|| view.report(policy)), expected);
                let rows = trace::take_trace();
                assert_eq!(
                    rows.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
                    4
                );
                assert_eq!(rows.path_count("hyperlimit", "real_op", "sub-ref"), 10);
                assert_eq!(rows.layer_count("hyperlimit"), 14);
                assert_eq!(
                    rows.path_count("rational", "product_sum_ordering_slice", "word-sized"),
                    1
                );
            }
        }
    }

    /// Two opposing turns suffice before reaching a later symbolic zero.
    /// The unvisited triple would block strict classification if scanned.
    #[test]
    fn mixed_turns_stop_before_an_unresolved_suffix() {
        let points = [
            p2(0, 0),
            p2(1, 0),
            p2(2, -1),
            p2(3, 0),
            Point2::new(4.into(), terminal_zero()),
            p2(5, 0),
            p2(0, 2),
        ];
        assert!(matches!(
            crate::orient2(&points[3], &points[4], &points[5], PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        for policy in [PredicatePolicy::STRICT, APPROX] {
            let run = || RingView::direct(&points).turns(policy);
            let expected = PredicateOutcome::decided(
                RingConvexity::MixedTurns,
                Certainty::Exact,
                Escalation::Exact,
            );
            assert_eq!(run(), expected);
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                assert_eq!(trace::with_recording(run), expected);
                assert_eq!(trace::take_trace().layer_count("hyperlimit"), 2);
            }
        }
    }

    #[test]
    /// Checks receipt joins, all rank constants and unchanged Unknown hint/stage forwarding.
    fn decision_trace_retains_the_least_certain_and_latest_stage() {
        let mut trace = DecisionTrace::default();
        assert!(matches!(
            decided(
                PredicateOutcome::decided(7, Certainty::Filtered, Escalation::Filter,),
                &mut trace,
            ),
            Ok(7)
        ));
        assert_eq!(trace.certainty, Certainty::Filtered);
        assert_eq!(trace.stage, Escalation::Filter);

        assert!(matches!(
            decided(
                PredicateOutcome::decided(9, Certainty::Approximate, Escalation::Refined,),
                &mut trace,
            ),
            Ok(9)
        ));
        assert_eq!(trace.certainty, Certainty::Approximate);
        assert_eq!(trace.stage, Escalation::Refined);
        assert_eq!(certainty_rank(Certainty::Exact), 0);
        assert_eq!(certainty_rank(Certainty::Filtered), 1);
        assert_eq!(certainty_rank(Certainty::Approximate), 2);
        assert_eq!(stage_rank(Escalation::Structural), 0);
        assert_eq!(stage_rank(Escalation::Filter), 1);
        assert_eq!(stage_rank(Escalation::Exact), 2);
        assert_eq!(stage_rank(Escalation::Refined), 3);
        assert_eq!(stage_rank(Escalation::Undecided), 4);

        let unknown = decided::<()>(
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided),
            &mut trace,
        )
        .expect_err("unknown decisions must propagate");
        assert!(matches!(
            unknown.into_outcome::<()>(),
            PredicateOutcome::Unknown {
                needed: RefinementNeed::RealRefinement,
                stage: Escalation::Undecided,
            }
        ));
    }

    #[test]
    /// Rejects two retained boundary records and checks three strict unresolved fixtures.
    fn ring_report_rejects_multiple_boundaries_and_propagates_late_unknowns() {
        let ring = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
        let boundary = RingView::direct(&ring)
            .even_odd_report(&p2(4, 2), APPROX)
            .value()
            .expect("boundary report");
        let boundary_edge = boundary
            .edges
            .last()
            .expect("boundary edge is retained")
            .clone();
        let forged = RingEvenOddReport {
            location: RingPointLocation::Boundary,
            edge_count: 4,
            crossing_count: 0,
            boundary_edge: Some(boundary_edge.edge_index),
            edges: vec![boundary_edge.clone(), boundary_edge],
        };
        assert_eq!(
            forged.validate(),
            Err(RingEvenOddValidationError::BoundaryMismatch)
        );

        let unresolved = terminal_zero();
        assert!(matches!(
            RingView::direct(&[p2(0, 0), p2(1, 0), p2(0, 1)]).even_odd_report(
                &Point2::new(unresolved.clone(), Real::zero()),
                PredicatePolicy::STRICT
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            RingView::direct(&[p2(0, 0), p2(0, 1), p2(-1, 1)]).even_odd_report(
                &Point2::new(Real::one(), unresolved.clone()),
                PredicatePolicy::STRICT
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            RingView::direct(&[p2(0, -1), p2(0, 0), p2(-1, 0)]).even_odd_report(
                &Point2::new(Real::one(), unresolved),
                PredicatePolicy::STRICT
            ),
            PredicateOutcome::Unknown { .. }
        ));
    }

    /// Keep the unresolved angle-addition identity distinct from an exact
    /// zero even after an approximate query warms the scalar caches.
    #[test]
    fn symbolic_area_preserves_terminal_policy_and_stage() {
        let ring = [
            p2(0, 0),
            p2(1, 0),
            Point2::new(Real::one(), terminal_zero()),
        ];
        for policy in [PredicatePolicy::STRICT, APPROX, PredicatePolicy::STRICT] {
            let expected = if policy == APPROX {
                PredicateOutcome::decided(Sign::Zero, Certainty::Approximate, Escalation::Refined)
            } else {
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            };
            assert_eq!(RingView::direct(&ring).area_sign(policy), expected);
            assert_eq!(
                RingView::indexed(&ring, &[0, 1, 2])
                    .unwrap()
                    .area_sign(policy),
                expected
            );
        }
    }

    /// Twice the signed area is pi minus its lower convergent 103993/33102.
    /// Four zero products and two opposite signs require refinement.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn symbolic_area_keeps_signed_product_dispatch() {
        use hyperreal::dispatch_trace as trace;
        let ring = [
            p2(0, 0),
            Point2::new(Real::pi(), Real::one()),
            rational_p2(103993, 33102, 33102),
        ];
        for policy in [PredicatePolicy::STRICT, APPROX] {
            trace::reset();
            let outcome = trace::with_recording(|| RingView::direct(&ring).area_sign(policy));
            assert_eq!(
                outcome,
                PredicateOutcome::decided(Sign::Positive, Certainty::Exact, Escalation::Refined)
            );
            let rows = trace::take_trace();
            assert_eq!(
                rows.path_count("hyperlimit", "signed_term_filter", "zero-term"),
                4
            );
            assert_eq!(
                rows.path_count("hyperlimit", "signed_term_filter", "mixed-signs"),
                1
            );
        }
    }

    /// Each forgery keeps the original parity. Require the producer's
    /// traversal order and consistency of every retained straddle decision.
    #[test]
    fn parity_alone_cannot_validate_forged_edge_records() {
        use RingEvenOddValidationError::*;
        let ring = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
        for policy in [PredicatePolicy::STRICT, APPROX] {
            let classify = |q| {
                RingView::direct(&ring)
                    .even_odd_report(&q, policy)
                    .value()
                    .unwrap()
            };
            let report = classify(p2(2, 2));
            let mut duplicate = report.clone();
            duplicate.edges[0].edge_index = 1;
            let mut reordered = report.clone();
            reordered.edges.swap(1, 3);
            let mut direction = report.clone();
            direction.edges[1].upward = Some(false);
            direction.edges[1].orientation = Some(Sign::Negative);
            let mut collinear = report.clone();
            collinear.edges[1].segment_location = PointSegmentLocation::CollinearOutside;
            let mut after = classify(p2(2, 0));
            after.edges.push(report.edges[2].clone());
            after.edges[1].edge_index = 1;
            for (forged, error) in [
                (duplicate, EdgeCountMismatch),
                (reordered, EdgeCountMismatch),
                (direction, CrossingMismatch),
                (collinear, SegmentLocationMismatch),
                (after, BoundaryMismatch),
            ] {
                assert_eq!(forged.validate(), Err(error));
                assert_eq!(
                    forged.replay(RingView::direct(&ring), &p2(2, 2), policy),
                    PredicateOutcome::decided(Err(error), Certainty::Exact, Escalation::Structural)
                );
            }
            let mut missing = classify(p2(4, 2));
            missing.edges.remove(0);
            assert_eq!(missing.validate(), Err(EdgeCountMismatch));
            let mut wrong_count = classify(p2(2, 0));
            wrong_count.edge_count += 1;
            assert_eq!(wrong_count.validate(), Ok(()));
            assert_eq!(
                wrong_count.replay(RingView::direct(&ring), &p2(2, 0), policy),
                PredicateOutcome::decided(
                    Err(SourceReplayMismatch),
                    Certainty::Exact,
                    Escalation::Exact
                )
            );
        }
    }
}
