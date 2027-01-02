//! Closed contour topology.

use std::{
    cmp::Ordering,
    sync::{
        Arc, Weak,
        atomic::{AtomicBool, Ordering::Relaxed},
    },
};

use hyperreal::Real;
use once_cell::sync::OnceCell;

use crate::bbox::{Aabb2, aabb_decided_misses_point, contour_query_bounds, segment_query_bounds};
use crate::classify::{classify_oriented_line, compare_reals};
use crate::curve_string::{
    merge_adjacent_line_segments, validate_segment_connections, validate_segment_junction,
};
use crate::{
    BulgeVertex2, Classification, CurveContext, CurveError, CurveResult, CurveString2, LineSeg2,
    LineSide, Point2, Segment2, UncertaintyReason,
};

/// Fill rule used when classifying contour interiors.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FillRule {
    /// A point off the boundary is inside when its winding number is nonzero.
    NonZero,
    /// A point off the boundary is inside when its winding number is odd.
    EvenOdd,
}

/// Point location relative to a closed contour.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ContourPointLocation {
    /// The point is outside the filled contour.
    Outside,
    /// The point lies on the contour boundary.
    Boundary,
    /// The point is inside the filled contour.
    Inside,
}

/// A closed sequence of connected native segments.
#[derive(Debug)]
pub struct Contour2 {
    /// Directed segments in the supplied boundary order.
    curve: CurveString2,
    /// Rule for turning the oriented winding number into interior membership.
    fill_rule: FillRule,
    /// Proof of adjacency and closure. Checked loops start with this set.
    /// Successful exact validation fills it for unchecked loops.
    connections_validated: AtomicBool,
    /// Policy required to reuse a retained loop's junction decisions before exact revalidation.
    connection_policy: Option<CurveContext>,
    /// Signed Green integral evaluated on demand and shared by clones.
    signed_area_cache: Arc<OnceCell<Option<Real>>>,
    /// Signed first moment about the y axis. Errors leave this cell empty.
    signed_x_first_moment_cache: Arc<OnceCell<Option<Real>>>,
    /// Lossless dyadic line bounds when the complete boundary admits that filter.
    exact_dyadic_line_aabbs_cache: Arc<OnceCell<Option<triomphe::Arc<ExactDyadicLineAabbs>>>>,
}

/// Identity of one immutable directed segment sequence and its clones. The weak
/// handle uses the contour's per-construction area-cache allocation. It keeps
/// the identity distinct after the contour is dropped without retaining geometry.
#[derive(Clone, Debug)]
pub(crate) struct ContourSource(
    /// Weak key shared by clones of one immutable segment sequence.
    Weak<OnceCell<Option<Real>>>,
);

impl ContourSource {
    /// Shared allocation certifies identical source charts. Other contours
    /// require geometric replay even when their segment counts agree.
    pub(crate) fn same_source(&self, other: &Self) -> bool {
        self.0.ptr_eq(&other.0)
    }
}

/// Compact line bounds whose binary64 coordinates are lossless exact dyadics.
///
/// These bounds may reject candidates, but never replace exact segment predicates.
#[derive(Clone, Copy, Debug)]
pub(crate) struct ExactF64Aabb {
    /// Least endpoint abscissa.
    pub(crate) min_x: f64,
    /// Least endpoint ordinate.
    pub(crate) min_y: f64,
    /// Greatest endpoint abscissa.
    pub(crate) max_x: f64,
    /// Greatest endpoint ordinate.
    pub(crate) max_y: f64,
}

impl ExactF64Aabb {
    /// Strict separation along either axis excludes contact. Touching bounds remain candidates.
    pub(crate) fn is_disjoint(self, other: Self) -> bool {
        self.max_x < other.min_x
            || other.max_x < self.min_x
            || self.max_y < other.min_y
            || other.max_y < self.min_y
    }
}

/// Shared certified bounds and sweep order for an all-line contour.
#[derive(Debug)]
pub(crate) struct ExactDyadicLineAabbs {
    /// Enclosure of all segment bounds.
    pub(crate) contour: ExactF64Aabb,
    /// Per-segment enclosure in the original boundary order.
    pub(crate) segments: Vec<ExactF64Aabb>,
    /// Bits 0 and 1 select maximum x and y for the source start. Together
    /// with the exact bounds this reconstructs both directed endpoints without
    /// retaining four duplicate binary64 coordinates per segment.
    start_at_max: Vec<u8>,
    /// Segment indices ordered by exact dyadic minimum x. The low 16 bits hold
    /// the ordered segment index and the high 16 bits hold the segment with the
    /// greatest maximum x in the prefix through that entry. Contours exceeding
    /// the compact index range retain their bounds and use the exact fallback.
    pub(crate) min_x_order_with_prefix_max: Option<Vec<u32>>,
}

impl ExactDyadicLineAabbs {
    /// Recover the directed start and end from the exact bounds and two orientation bits.
    pub(crate) fn segment_endpoints(&self, index: usize) -> [[f64; 2]; 2] {
        debug_assert_eq!(self.segments.len(), self.start_at_max.len());
        let bounds = self.segments[index];
        let start_at_max = self.start_at_max[index];
        let (start_x, end_x) = if start_at_max & 1 == 0 {
            (bounds.min_x, bounds.max_x)
        } else {
            (bounds.max_x, bounds.min_x)
        };
        let (start_y, end_y) = if start_at_max & 2 == 0 {
            (bounds.min_y, bounds.max_y)
        } else {
            (bounds.max_y, bounds.min_y)
        };
        [[start_x, start_y], [end_x, end_y]]
    }

    /// Decode the original segment index in the low half of a sweep entry.
    #[inline]
    pub(crate) const fn ordered_segment_index(packed_entry: u32) -> usize {
        (packed_entry as u16) as usize
    }

    /// Decode the index attaining the greatest right bound in the sweep prefix.
    #[inline]
    fn prefix_max_segment_index(packed_entry: u32) -> usize {
        ((packed_entry >> 16) as u16) as usize
    }

    /// Skip the longest sorted prefix whose right bounds are strictly below the query x. Without a packed index, start at zero.
    #[inline]
    pub(crate) fn first_possible_x_overlap(&self, min_x: f64) -> usize {
        let Some(order) = &self.min_x_order_with_prefix_max else {
            return 0;
        };
        order.partition_point(|&packed_entry| {
            self.segments[Self::prefix_max_segment_index(packed_entry)].max_x < min_x
        })
    }
}

impl Clone for Contour2 {
    /// Copy the ordered segments and any established junction proof. Boundary
    /// integrals and conservative line bounds remain shared across clones.
    fn clone(&self) -> Self {
        self.clone_with_segments(self.curve.clone())
    }
}

impl PartialEq for Contour2 {
    /// Compare ordered segment data and fill rule, independently of caches and validation history.
    fn eq(&self, other: &Self) -> bool {
        self.curve == other.curve && self.fill_rule == other.fill_rule
    }
}

impl Contour2 {
    /// Copy the ordered boundary after reserving its segment array.
    ///
    /// Like [`Clone::clone`], this shares the source identity, integrals
    /// and line bounds and copies the current junction proof and policy.
    /// Copying an unchecked contour leaves its validation obligations
    /// unchanged. A refused segment array returns
    /// [`UncertaintyReason::StorageUnavailable`] without modifying the
    /// source. This checks the array allocation only.
    pub fn try_clone(&self) -> Classification<Self> {
        crate::storage::copy(self.segments())
            .map(|segments| self.clone_with_segments(CurveString2::new_unchecked(segments)))
    }

    /// Bind the original evidence to an identical copy of the segments.
    /// The caller must preserve every segment and its traversal order.
    fn clone_with_segments(&self, curve: CurveString2) -> Self {
        Self {
            curve,
            fill_rule: self.fill_rule,
            connections_validated: AtomicBool::new(self.connections_validated.load(Relaxed)),
            connection_policy: self.connection_policy,
            signed_area_cache: self.signed_area_cache.clone(),
            signed_x_first_moment_cache: self.signed_x_first_moment_cache.clone(),
            exact_dyadic_line_aabbs_cache: self.exact_dyadic_line_aabbs_cache.clone(),
        }
    }

    /// Check the same junctions as [`Self::try_new_with_fill_rule`] using
    /// the nonzero winding rule.
    pub fn try_new(segments: Vec<Segment2>) -> CurveResult<Self> {
        Self::try_new_with_fill_rule(segments, FillRule::NonZero)
    }

    /// Require a nonempty connected sequence and a proved closing join.
    /// Disconnected and undecidable junctions return distinct errors. As
    /// with [`CurveString2::try_new`], segment construction owns circle
    /// incidence. Self-intersections are allowed under either fill rule.
    pub fn try_new_with_fill_rule(
        segments: Vec<Segment2>,
        fill_rule: FillRule,
    ) -> CurveResult<Self> {
        let curve = CurveString2::try_new(segments)?;
        validate_closed_curve_string(&curve)?;
        Ok(Self::from_curve_string(
            curve,
            fill_rule,
            Some(CurveContext::STRICT),
        ))
    }

    /// Store the supplied segments and fill rule without proving their junctions.
    /// Queries that consume the closed boundary check adjacency and closure on use.
    /// The segment accessors expose the supplied sequence directly.
    pub fn new_unchecked(curve: CurveString2, fill_rule: FillRule) -> Self {
        Self::from_curve_string(curve, fill_rule, None)
    }

    /// Allocate fresh geometry caches and retain the caller's junction evidence.
    fn from_curve_string(
        curve: CurveString2,
        fill_rule: FillRule,
        connection_policy: Option<CurveContext>,
    ) -> Self {
        Self {
            curve,
            fill_rule,
            connections_validated: AtomicBool::new(connection_policy == Some(CurveContext::STRICT)),
            connection_policy,
            signed_area_cache: Arc::new(OnceCell::new()),
            signed_x_first_moment_cache: Arc::new(OnceCell::new()),
            exact_dyadic_line_aabbs_cache: Arc::default(),
        }
    }

    /// Attach the loop builder's junction policy to the materialized segments.
    /// Without a transferable proof, consumers verify the Cartesian joins.
    pub(crate) fn from_segments_with_connectivity(
        segments: Vec<Segment2>,
        fill_rule: FillRule,
        connection_policy: Option<CurveContext>,
    ) -> Self {
        Self::from_curve_string(
            CurveString2::new_unchecked(segments),
            fill_rule,
            connection_policy,
        )
    }

    /// Whether every Cartesian junction, including closure, already has an exact proof.
    pub(crate) fn has_certified_connections(&self) -> bool {
        self.connections_validated.load(Relaxed)
    }

    /// Replay a compatible junction receipt or require the same exact joins as the checked constructor.
    /// Scan an unchecked cycle in traversal order. Only success is cached.
    /// Concurrent readers can prove the same immutable junctions independently.
    pub(crate) fn validate_connections(&self, policy: &CurveContext) -> CurveResult<()> {
        if self.has_certified_connections() {
            return Ok(());
        }
        if crate::curve::replay_path_certificate(self.connection_policy, policy) {
            return Ok(());
        }
        validate_segment_connections(self.segments())?;
        validate_closed_curve_string(&self.curve)?;
        // The segments are immutable. This bit publishes no additional data.
        self.connections_validated.store(true, Relaxed);
        Ok(())
    }

    /// Carry a failed junction proof across a public operation boundary with its cause.
    fn require_connections(
        &self,
        operation: crate::CurveOperation2,
    ) -> crate::ExactCurveResult<()> {
        self.validate_connections(&crate::policy::principal_context())
            .map_err(|cause| crate::ExactCurveError::invalid_unattributed(operation, cause))
    }

    /// Constructs a closed contour from exact bulge vertices.
    ///
    /// The final vertex's bulge defines the segment back to the first vertex.
    /// Uses [`FillRule::NonZero`] and the same validation as
    /// [`Self::from_bulge_vertices_with_fill_rule`].
    pub fn from_bulge_vertices(vertices: &[BulgeVertex2]) -> CurveResult<Self> {
        Self::from_bulge_vertices_with_fill_rule(vertices, FillRule::NonZero)
    }

    /// Constructs a closed contour from exact bulge vertices and a fill rule.
    /// Supply at least two vertices. Each bulge must define a valid
    /// segment to its successor, including the closing edge.
    /// A refused segment buffer returns [`CurveError::StorageUnavailable`].
    pub fn from_bulge_vertices_with_fill_rule(
        vertices: &[BulgeVertex2],
        fill_rule: FillRule,
    ) -> CurveResult<Self> {
        if vertices.len() < 2 {
            return Err(CurveError::InsufficientVertices);
        }

        let mut segments =
            crate::storage::require_slots(crate::storage::workspace(vertices.len()))?;
        for adjacent in vertices.windows(2) {
            segments.push(adjacent[0].segment_to(&adjacent[1])?);
        }
        segments.push(vertices[vertices.len() - 1].segment_to(&vertices[0])?);
        Self::try_new_with_fill_rule(segments, fill_rule)
    }

    /// Bind incidence to the ordered segments of this contour or an immutable clone.
    pub(crate) fn source_identity(&self) -> ContourSource {
        ContourSource(Arc::downgrade(&self.signed_area_cache))
    }

    /// Returns the underlying closed curve string.
    pub const fn curve_string(&self) -> &CurveString2 {
        &self.curve
    }

    /// Returns the segments in contour order.
    pub fn segments(&self) -> &[Segment2] {
        self.curve.segments()
    }

    /// Move the ordered segments out for revalidation under a new fill rule.
    /// The contour's cached junction and integral evidence stays behind.
    pub(crate) fn into_segments(self) -> Vec<Segment2> {
        self.curve.into_segments()
    }

    /// Returns true when two closed contours have the same exact boundary.
    ///
    /// This is an exact structural comparison, not a geometric overlap test. It
    /// accepts cyclic start-index changes and reversed traversal direction, but
    /// it still requires the same fill rule and the same unsplit segment
    /// sequence up to those two closed-contour symmetries.
    pub fn has_same_exact_boundary(&self, other: &Self) -> bool {
        self.fill_rule == other.fill_rule
            && same_exact_segment_cycle(self.segments(), other.segments())
    }

    /// Returns the fill rule.
    pub const fn fill_rule(&self) -> FillRule {
        self.fill_rule
    }

    /// Merges adjacent same-direction line segments around this closed contour.
    ///
    /// This is the closed-boundary counterpart to
    /// [`CurveString2::merge_adjacent_collinear_lines`]. It inspects the
    /// wraparound adjacency as well as interior adjacencies, preserves corners,
    /// arcs and collinear reversals. A merged line runs between the outer
    /// endpoints of its source segments. If any line-line support or direction
    /// predicate is unresolved, no contour is materialized. The result
    /// has a new contour identity and retains the fill rule. A refusal of
    /// either the adjacency table or the output segments blocks construction
    /// with [`UncertaintyReason::StorageUnavailable`]. Denied work blocks
    /// publication even when no adjacent lines can merge.
    pub fn merge_adjacent_collinear_lines(&self) -> crate::ExactCurveResult<Contour2> {
        self.merge_adjacent_collinear_lines_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::merge_adjacent_collinear_lines`] under an explicit predicate policy.
    pub(crate) fn merge_adjacent_collinear_lines_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Contour2>> {
        crate::policy::classify_result_with_work(|| {
            self.validate_connections(policy)?;
            let source_segment_count = self.segments().len();
            let mut adjacency = decided!(crate::storage::workspace(source_segment_count), Ok);
            let mut break_index = None;
            let mut runs = 0;
            for index in 0..source_segment_count {
                decided!(crate::policy::poll_work(), Ok);
                let next_index = (index + 1) % source_segment_count;
                match merge_adjacent_line_segments(
                    &self.segments()[index],
                    &self.segments()[next_index],
                    policy,
                )? {
                    Classification::Decided(Some(_)) => {
                        adjacency.push(true);
                    }
                    Classification::Decided(None) => {
                        adjacency.push(false);
                        break_index = Some(index);
                        runs += 1;
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }

            let Some(break_index) = break_index else {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            };

            let start_index = (break_index + 1) % source_segment_count;
            // Each nonmergeable junction ends one run, including the final
            // junction just before start_index. Retain one segment per run.
            let mut output_segments = decided!(crate::storage::workspace(runs), Ok);
            let mut run_start_index = start_index;
            let mut current_index = start_index;
            loop {
                decided!(crate::policy::poll_work(), Ok);
                let next_index = (current_index + 1) % source_segment_count;
                if next_index == start_index {
                    push_contour_line_merge_run(
                        self.segments(),
                        run_start_index,
                        current_index,
                        &mut output_segments,
                    )?;
                    break;
                }

                if !adjacency[current_index] {
                    push_contour_line_merge_run(
                        self.segments(),
                        run_start_index,
                        current_index,
                        &mut output_segments,
                    )?;
                    run_start_index = next_index;
                }
                current_index = next_index;
            }

            Ok(Classification::Decided(
                Self::from_segments_with_connectivity(
                    output_segments,
                    self.fill_rule,
                    Some(policy.retained_object_policy()),
                ),
            ))
        })
    }

    /// Returns this contour's exact signed area when every segment can provide
    /// a Green's-theorem boundary contribution.
    ///
    /// The returned value is `1/2 * integral(x dy - y dx)` around the closed
    /// contour. Straight segments are polynomial and always supported.
    /// Circular arcs use the circular-segment term
    /// `r^2 / 2 * (theta - sin(theta))`. Bulge arcs retain
    /// `theta = 4 atan(bulge)`; center-defined arcs derive the directed sweep
    /// from exact radial cross/dot evidence and Hyperreal `atan2`.
    ///
    /// This is the line/arc counterpart to Green's-theorem area accumulation
    /// used for Bezier moments in this crate. Keeping area facts on exact
    /// curve objects follows exact-computation discipline.
    /// Clones share the first completed result, including `None` for an
    /// unresolved sweep. Invalid connections and arithmetic errors propagate.
    /// Denied work blocks even a cache hit. Errors leave a cold cache retryable.
    pub fn signed_area(&self) -> CurveResult<Option<Real>> {
        if self.connections_validated.load(Relaxed)
            && let Some(area) = self.signed_area_cache.get()
        {
            crate::policy::check_curve_work()?;
            return Ok(area.clone());
        }
        self.signed_area_with_policy(&crate::policy::principal_context())
    }

    /// Replay the closed-boundary receipt under the consuming policy before using the shared integral.
    pub(crate) fn signed_area_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Option<Real>> {
        self.validate_connections(policy)?;
        self.cached_integral(&self.signed_area_cache, compute_contour_signed_area)
    }

    /// Returns the exact signed first moment `∬ x dA` of this contour.
    ///
    /// The boundary integral is `1/2 * ∮ x² dy`. Straight segments integrate
    /// polynomially. Circular arcs retain their exact directed sweep and
    /// integrate the trigonometric primitive from exact endpoint radial
    /// coordinates. An unresolved arc sweep remains `None`; it is never
    /// replaced by sampling. The same connection, cache and work rules
    /// as [`Self::signed_area`] apply.
    pub fn signed_x_first_moment(&self) -> CurveResult<Option<Real>> {
        self.validate_connections(&crate::policy::principal_context())?;
        self.cached_integral(
            &self.signed_x_first_moment_cache,
            compute_contour_signed_x_first_moment,
        )
    }

    /// Share a completed strict integral across clones after checking the
    /// junctions. Check work before publishing into the cell and on reuse.
    /// A failed attempt must leave the computation available to the next caller.
    fn cached_integral(
        &self,
        cache: &OnceCell<Option<Real>>,
        integrate: fn(&[Segment2]) -> CurveResult<Option<Real>>,
    ) -> CurveResult<Option<Real>> {
        crate::policy::check_curve_work()?;
        let value = cache.get_or_try_init(|| {
            crate::policy::curve_result_with_work(|| integrate(self.segments()))
        })?;
        crate::policy::require_projection(Classification::Decided(value.clone()))
    }

    /// Cache lossless binary64 line bounds for strict predicates. Mixed contours and unrepresentable coordinates use the general path.
    /// Failed reservations and denied work leave the cache open for retry.
    pub(crate) fn exact_dyadic_line_aabbs(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Option<triomphe::Arc<ExactDyadicLineAabbs>>> {
        crate::policy::check_curve_work()?;
        if policy != &CurveContext::STRICT {
            return Ok(None);
        }
        self.exact_dyadic_line_aabbs_cache
            .get_or_try_init(|| {
                crate::policy::curve_result_with_work(|| {
                    exact_dyadic_line_aabbs(self.segments())?
                        .map(crate::storage::share)
                        .transpose()
                })
            })
            .cloned()
    }

    /// Returns the segment count.
    pub fn len(&self) -> usize {
        self.curve.len()
    }

    /// Returns true when there are no segments.
    pub fn is_empty(&self) -> bool {
        self.curve.is_empty()
    }

    /// Build the contour enclosure before the individual segment boxes.
    /// Preserve geometric declines in source order and propagate a refused
    /// table or point owner before invoking the location predicate.
    fn with_query_bounds<T>(
        &self,
        query: impl FnOnce(Option<&Aabb2>, &[Option<Aabb2>]) -> Classification<T>,
    ) -> Classification<T> {
        let whole = decided!(contour_query_bounds(self));
        let segments = decided!(segment_query_bounds(self.segments()));
        crate::policy::classification_after_work(query(whole.as_ref(), &segments))
    }

    /// Return the signed number of turns around a point off the boundary.
    ///
    /// Refused bounds or circular charts block the scan. A boundary hit returns a
    /// classification blocker with reason `Boundary`.
    /// An exact count outside the return type’s range gives `Unsupported`.
    /// For an off-boundary point, classification applies the fill rule to the
    /// full count even when that count exceeds the reporting range.
    pub fn winding_number(&self, point: &Point2) -> crate::ExactCurveResult<i32> {
        self.require_connections(crate::CurveOperation2::Classification)?;
        let winding = crate::ExactCurveError::decided(
            crate::CurveOperation2::Classification,
            self.winding_number_with_policy(point, &crate::policy::principal_context()),
        )?;
        reported_winding_number(winding)
    }

    /// [`Self::winding_number`] under an explicit predicate policy.
    pub(crate) fn winding_number_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<i64> {
        self.with_query_bounds(|whole, segments| {
            contour_winding_number_with_cached_aabbs(self, point, whole, segments, policy)
        })
    }

    /// Classifies a point against this contour.
    ///
    /// The query first uses the contour bounding box as a conservative rejection
    /// test, then checks the boundary explicitly before applying the fill rule
    /// to the winding number. Keeping those stages separate makes boundary
    /// handling explicit. Refused box or circular chart storage blocks the query.
    pub fn classify_point(&self, point: &Point2) -> crate::ExactCurveResult<ContourPointLocation> {
        self.require_connections(crate::CurveOperation2::Classification)?;
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Classification,
            self.classify_point_with_policy(point, &crate::policy::principal_context()),
        )
    }

    /// [`Self::classify_point`] under an explicit predicate policy.
    pub(crate) fn classify_point_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<ContourPointLocation> {
        self.with_query_bounds(|whole, segments| {
            classify_contour_point_with_cached_aabbs(self, point, whole, segments, policy)
        })
    }

    /// Classify points in input order with one shared boundary and winding index.
    ///
    /// The outer result reports invalid connections, failed preparation,
    /// refused output storage or exhaustion of the shared work budget. An
    /// empty batch still checks connections and work but needs no index.
    /// After preparation, a local failure such as a refused boundary
    /// candidate list occupies only that point's slot. Later points can
    /// still be decided using the same index.
    pub fn classify_points(
        &self,
        points: &[Point2],
    ) -> crate::ExactCurveResult<Vec<crate::ExactCurveResult<ContourPointLocation>>> {
        let operation = crate::CurveOperation2::Classification;
        self.require_connections(operation)?;
        let policy = crate::policy::principal_context();
        crate::ExactCurveError::decided(
            operation,
            crate::policy::classify_with_work(|| {
                if points.is_empty() {
                    return Classification::Decided(Vec::new());
                }
                let index = decided!(crate::prepared::ContourQuery2::from_contour(self, &policy));
                let mut results = decided!(crate::storage::workspace(points.len()));
                for point in points {
                    decided!(crate::policy::poll_work());
                    results.push(crate::ExactCurveError::decided(
                        operation,
                        index.classify_point(point, &policy),
                    ));
                }
                Classification::Decided(results)
            }),
        )
    }

    /// Summarize each stored segment once per traversal, including the
    /// closing segment. As for [`CurveString2::structural_facts`], unavailable
    /// geometric bounds lower coverage. Work or storage refusal blocks the
    /// entire query before any partial count can escape.
    pub fn structural_facts(&self) -> crate::ExactCurveResult<crate::CurveStringFacts> {
        self.curve_string().structural_facts()
    }

    /// Returns true when the point lies on any segment of the contour.
    ///
    /// Segment boxes are used only to skip decided misses. A box hit or
    /// uncertain ordering still falls back to exact segment containment so edge
    /// and vertex boundary cases remain explicit. A refused enclosure blocks the query.
    pub fn point_on_boundary(&self, point: &Point2) -> crate::ExactCurveResult<bool> {
        self.require_connections(crate::CurveOperation2::Classification)?;
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Classification,
            self.point_on_boundary_with_policy(point, &crate::policy::principal_context()),
        )
    }

    /// [`Self::point_on_boundary`] under an explicit predicate policy.
    pub(crate) fn point_on_boundary_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        self.with_query_bounds(|whole, segments| {
            point_on_contour_boundary_with_cached_aabbs(self, point, whole, segments, policy)
        })
    }

    /// Validate both contours and collect point, overlap and uncertain events.
    /// Segment indices follow the original operand order. A disjoint pair
    /// yields an empty set. Denied work, cancellation or a refused bounds
    /// table blocks collection. An incomplete binary index is never cached.
    /// A failed sweep, event or overlap allocation discards the entire set.
    pub fn intersect_contour(
        &self,
        other: &Self,
    ) -> crate::ExactCurveResult<crate::ContourIntersectionSet> {
        self.intersect_contour_with_policy(other, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Intersection,
                    cause,
                )
            })
    }

    /// [`Self::intersect_contour`] under an explicit predicate policy.
    pub(crate) fn intersect_contour_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<crate::ContourIntersectionSet> {
        self.validate_connections(policy)?;
        other.validate_connections(policy)?;
        crate::events::intersect_contours(self, other, policy)
    }

    /// Collects normalized topology events between segments of this contour.
    ///
    /// An ordinary join between adjacent segments is filtered out. A full
    /// circle visits that join twice, so its contact with the next or
    /// preceding segment survives. Crossings, tangencies, endpoint contacts, and overlaps
    /// that are not just the connected vertex remain in the result. This keeps
    /// one record per retained contact of each unordered segment pair.
    /// An undecided vertex match leaves an uncertain event. Denied work,
    /// cancellation or a refused bounds table blocks collection even for
    /// a simple loop. Both temporary pair events and retained contacts
    /// require storage. A refused allocation discards the entire set.
    pub fn intersect_self(&self) -> crate::ExactCurveResult<crate::ContourIntersectionSet> {
        self.intersect_self_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Intersection,
                    cause,
                )
            })
    }

    /// [`Self::intersect_self`] under an explicit predicate policy.
    pub(crate) fn intersect_self_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<crate::ContourIntersectionSet> {
        self.validate_connections(policy)?;
        crate::events::intersect_contour_self(self, policy)
    }

    /// Splits this contour into traversal-order fragments at events from one
    /// contour-pair intersection set. The operand selects the segment indices
    /// and parameters to replay. Invalid connections or events fail validation.
    /// An unresolved cut or resource refusal blocks the whole split.
    pub fn split_at_intersections(
        &self,
        intersections: &crate::ContourIntersectionSet,
        operand: crate::ContourOperand,
    ) -> crate::ExactCurveResult<crate::ContourFragmentSet> {
        self.split_at_intersections_with_policy(
            intersections,
            operand,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(crate::CurveOperation2::Subdivision, cause)
        })
        .and_then(|value| {
            crate::ExactCurveError::decided(crate::CurveOperation2::Subdivision, value)
        })
    }

    /// [`Self::split_at_intersections`] under an explicit predicate policy.
    pub(crate) fn split_at_intersections_with_policy(
        &self,
        intersections: &crate::ContourIntersectionSet,
        operand: crate::ContourOperand,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::ContourFragmentSet>> {
        self.validate_connections(policy)?;
        crate::fragment::split_contour_at_intersections(self, intersections, operand, policy)
    }

    /// Splits this contour into traversal-order fragments at self-intersection
    /// events collected from this same contour. Both visits supply cuts.
    /// Repeated endpoint cuts preserve the original segment and its range.
    /// Invalid incidence, uncertain order and resource refusal propagate.
    pub fn split_at_self_intersections(
        &self,
        intersections: &crate::ContourIntersectionSet,
    ) -> crate::ExactCurveResult<crate::ContourFragmentSet> {
        self.split_at_self_intersections_with_policy(
            intersections,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(crate::CurveOperation2::Subdivision, cause)
        })
        .and_then(|value| {
            crate::ExactCurveError::decided(crate::CurveOperation2::Subdivision, value)
        })
    }

    /// [`Self::split_at_self_intersections`] under an explicit predicate policy.
    pub(crate) fn split_at_self_intersections_with_policy(
        &self,
        intersections: &crate::ContourIntersectionSet,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::ContourFragmentSet>> {
        self.validate_connections(policy)?;
        crate::fragment::split_contour_at_self_intersections(self, intersections, policy)
    }
}

/// Use certified misses, segment membership, then winding with the declared fill rule. The supplied bounds must belong to this contour.
pub(crate) fn classify_contour_point_with_cached_aabbs(
    contour: &Contour2,
    point: &Point2,
    contour_box: Option<&Aabb2>,
    segment_boxes: &[Option<Aabb2>],
    policy: &CurveContext,
) -> Classification<ContourPointLocation> {
    // Keep the boundary-first point-in-polygon structure. Cached boxes only
    // reject decided misses; they never replace exact segment-boundary checks
    // or the winding pass.
    if contour_box_misses_point(contour_box, point, policy) {
        return Classification::Decided(ContourPointLocation::Outside);
    }

    match point_on_contour_boundary_with_cached_aabbs(
        contour,
        point,
        contour_box,
        segment_boxes,
        policy,
    ) {
        Classification::Decided(true) => {
            return Classification::Decided(ContourPointLocation::Boundary);
        }
        Classification::Decided(false) => {}
        Classification::Uncertain(reason) => return Classification::Uncertain(reason),
    }

    let winding = decided!(contour_winding_number_unchecked_with_cached_aabb(
        contour,
        point,
        contour_box,
        segment_boxes,
        policy,
    ));

    let inside = match contour.fill_rule {
        FillRule::NonZero => winding != 0,
        FillRule::EvenOdd => winding.rem_euclid(2) != 0,
    };

    Classification::Decided(if inside {
        ContourPointLocation::Inside
    } else {
        ContourPointLocation::Outside
    })
}

/// Exclude boundary points before accumulating oriented ray crossings. A certified exterior-box miss has winding zero.
pub(crate) fn contour_winding_number_with_cached_aabbs(
    contour: &Contour2,
    point: &Point2,
    contour_box: Option<&Aabb2>,
    segment_boxes: &[Option<Aabb2>],
    policy: &CurveContext,
) -> Classification<i64> {
    if contour_box_misses_point(contour_box, point, policy) {
        return Classification::Decided(0);
    }

    match point_on_contour_boundary_with_cached_aabbs(
        contour,
        point,
        contour_box,
        segment_boxes,
        policy,
    ) {
        Classification::Decided(true) => {
            return Classification::Uncertain(UncertaintyReason::Boundary);
        }
        Classification::Decided(false) => {}
        Classification::Uncertain(reason) => return Classification::Uncertain(reason),
    }

    contour_winding_number_unchecked_with_cached_aabb(
        contour,
        point,
        contour_box,
        segment_boxes,
        policy,
    )
}

/// Test candidate segments in order. Stop on a proven hit or resource failure. Otherwise retain the first geometric uncertainty.
pub(crate) fn point_on_contour_boundary_with_cached_aabbs(
    contour: &Contour2,
    point: &Point2,
    contour_box: Option<&Aabb2>,
    segment_boxes: &[Option<Aabb2>],
    policy: &CurveContext,
) -> Classification<bool> {
    if contour_box_misses_point(contour_box, point, policy) {
        return Classification::Decided(false);
    }

    let mut blocker = None;
    for (index, segment) in contour.segments().iter().enumerate() {
        if segment_boxes
            .get(index)
            .and_then(Option::as_ref)
            .is_some_and(|bbox| aabb_decided_misses_point(bbox, point, policy))
        {
            continue;
        }

        match segment.contains_point_with_policy(point, policy) {
            Classification::Decided(true) => return Classification::Decided(true),
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Classification::Uncertain(reason);
            }
            Classification::Uncertain(reason) => {
                blocker.get_or_insert(reason);
            }
        }
    }

    match blocker {
        Some(reason) => Classification::Uncertain(reason),
        None => Classification::Decided(false),
    }
}

/// Convert a completed native winding for the public 32-bit result. A limit of
/// that result type cannot affect internal fill-rule classification.
fn reported_winding_number(winding: i64) -> crate::ExactCurveResult<i32> {
    i32::try_from(winding).map_err(|_| {
        crate::ExactCurveError::blocked_unattributed(
            crate::CurveOperation2::Classification,
            UncertaintyReason::Unsupported,
        )
    })
}

/// Count oriented crossings of the positive horizontal ray after boundary exclusion. A missing crossing decision leaves winding unresolved.
fn contour_winding_number_unchecked_with_cached_aabb(
    contour: &Contour2,
    point: &Point2,
    contour_box: Option<&Aabb2>,
    segment_boxes: &[Option<Aabb2>],
    policy: &CurveContext,
) -> Classification<i64> {
    if contour_box_misses_point(contour_box, point, policy) {
        return Classification::Decided(0);
    }

    let mut winding = 0;
    for (index, segment) in contour.segments().iter().enumerate() {
        decided!(crate::policy::poll_work());
        let segment_box = segment_boxes.get(index).and_then(Option::as_ref);
        // Winding casts a horizontal ray toward positive x. A segment whose
        // certified maximum x is strictly left of the query cannot cross that
        // ray. Boundary membership has already been checked, so equality stays
        // in the exact winding path while strict separation is safe to skip.
        if segment_box.is_some_and(|bbox| {
            matches!(
                compare_reals(bbox.max_x(), point.x(), policy),
                Some(Ordering::Less)
            )
        }) {
            continue;
        }
        let delta = match segment {
            Segment2::Line(line) => {
                process_line_winding(line.start(), line.end(), segment_box, point, policy)
            }
            Segment2::Arc(arc) => Some(decided!(process_arc_winding(arc, point, policy))),
        };
        let Some(delta) = delta else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        winding += i64::from(delta);
    }

    Classification::Decided(winding)
}

/// Prune only when the supplied contour enclosure proves strict separation from the point.
fn contour_box_misses_point(
    contour_box: Option<&Aabb2>,
    point: &Point2,
    policy: &CurveContext,
) -> bool {
    contour_box.is_some_and(|bbox| aabb_decided_misses_point(bbox, point, policy))
}

/// Build exact endpoint boxes and orientation bits. Up to 65,536 edges also get a packed x-sweep index.
fn exact_dyadic_line_aabbs(segments: &[Segment2]) -> CurveResult<Option<ExactDyadicLineAabbs>> {
    use crate::{policy::require_projection, storage::workspace};
    let mut bounds = require_projection(workspace(segments.len()))?;
    let mut start_at_max = require_projection(workspace(segments.len()))?;
    for segment in segments {
        let Segment2::Line(line) = segment else {
            return Ok(None);
        };
        let coordinates = || {
            Some([
                line.start().x().to_f64_exact_dyadic()?,
                line.start().y().to_f64_exact_dyadic()?,
                line.end().x().to_f64_exact_dyadic()?,
                line.end().y().to_f64_exact_dyadic()?,
            ])
        };
        let Some([start_x, start_y, end_x, end_y]) = coordinates() else {
            return Ok(None);
        };
        if ![start_x, start_y, end_x, end_y]
            .into_iter()
            .all(f64::is_finite)
        {
            return Ok(None);
        }
        bounds.push(ExactF64Aabb {
            min_x: start_x.min(end_x),
            min_y: start_y.min(end_y),
            max_x: start_x.max(end_x),
            max_y: start_y.max(end_y),
        });
        start_at_max.push(u8::from(start_x > end_x) | (u8::from(start_y > end_y) << 1));
    }
    let segments = bounds;
    let mut boxes = segments.iter().copied();
    let Some(first) = boxes.next() else {
        return Ok(None);
    };
    let contour = boxes.fold(first, |bounds, segment| ExactF64Aabb {
        min_x: bounds.min_x.min(segment.min_x),
        min_y: bounds.min_y.min(segment.min_y),
        max_x: bounds.max_x.max(segment.max_x),
        max_y: bounds.max_y.max(segment.max_y),
    });
    let min_x_order_with_prefix_max = if segments.len() <= usize::from(u16::MAX) + 1 {
        let mut order = require_projection(workspace(segments.len()))?;
        order.extend(0..segments.len() as u32);
        order.sort_unstable_by(|left, right| {
            segments[*left as usize]
                .min_x
                .total_cmp(&segments[*right as usize].min_x)
                .then_with(|| left.cmp(right))
        });
        let mut prefix_max_segment_index = order[0];
        for entry in &mut order {
            let index = *entry;
            if segments[index as usize].max_x > segments[prefix_max_segment_index as usize].max_x {
                prefix_max_segment_index = index;
            }
            *entry = index | (prefix_max_segment_index << 16);
        }
        Some(order)
    } else {
        None
    };
    Ok(Some(ExactDyadicLineAabbs {
        contour,
        segments,
        start_at_max,
        min_x_order_with_prefix_max,
    }))
}

/// Return half the directed endpoint determinant, the shoelace term for this edge.
pub(crate) fn line_signed_area_contribution(start: &Point2, end: &Point2) -> CurveResult<Real> {
    (line_doubled_signed_area_contribution(start, end) / Real::from(2_i8)).map_err(CurveError::from)
}

/// Compute the signed endpoint determinant with the fused difference of products.
fn line_doubled_signed_area_contribution(start: &Point2, end: &Point2) -> Real {
    Real::diff_of_products(start.x(), end.y(), end.x(), start.y())
}

/// Accumulate the sixteen signed rational products of an eight-line chunk. The caller establishes exact rational coordinates.
fn exact_eight_line_doubled_signed_area(segments: &[Segment2]) -> Real {
    debug_assert_eq!(segments.len(), 8);
    let line = |index| {
        let Segment2::Line(line) = &segments[index] else {
            unreachable!("all-line contour was checked before exact accumulation")
        };
        line
    };
    let lines = [
        line(0),
        line(1),
        line(2),
        line(3),
        line(4),
        line(5),
        line(6),
        line(7),
    ];
    Real::exact_rational_signed_product_sum_known_exact(
        [
            true, false, true, false, true, false, true, false, true, false, true, false, true,
            false, true, false,
        ],
        [
            [lines[0].start().x(), lines[0].end().y()],
            [lines[0].end().x(), lines[0].start().y()],
            [lines[1].start().x(), lines[1].end().y()],
            [lines[1].end().x(), lines[1].start().y()],
            [lines[2].start().x(), lines[2].end().y()],
            [lines[2].end().x(), lines[2].start().y()],
            [lines[3].start().x(), lines[3].end().y()],
            [lines[3].end().x(), lines[3].start().y()],
            [lines[4].start().x(), lines[4].end().y()],
            [lines[4].end().x(), lines[4].start().y()],
            [lines[5].start().x(), lines[5].end().y()],
            [lines[5].end().x(), lines[5].start().y()],
            [lines[6].start().x(), lines[6].end().y()],
            [lines[6].end().x(), lines[6].start().y()],
            [lines[7].start().x(), lines[7].end().y()],
            [lines[7].end().x(), lines[7].start().y()],
        ],
    )
}

/// Sum oriented line and arc contributions. Batch only exact rational line terms and preserve symbolic traversal order. An unresolved arc sweep yields no area.
fn compute_contour_signed_area(segments: &[Segment2]) -> CurveResult<Option<Real>> {
    if segments
        .iter()
        .all(|segment| matches!(segment, Segment2::Line(_)))
    {
        if segments.iter().all(|segment| {
            let Segment2::Line(line) = segment else {
                unreachable!("all-line contour was checked before exact accumulation")
            };
            [
                line.start().x(),
                line.start().y(),
                line.end().x(),
                line.end().y(),
            ]
            .into_iter()
            .all(|coordinate| coordinate.exact_rational_ref().is_some())
        }) {
            let mut doubled_area = Real::zero();
            let (chunks, remainder) = segments.as_chunks::<8>();
            for chunk in chunks {
                doubled_area += exact_eight_line_doubled_signed_area(chunk);
            }
            for segment in remainder {
                let Segment2::Line(line) = segment else {
                    unreachable!("all-line contour was checked before exact accumulation")
                };
                doubled_area += line_doubled_signed_area_contribution(line.start(), line.end());
            }
            return (doubled_area / Real::from(2_i8))
                .map(Some)
                .map_err(CurveError::from);
        }
        let doubled_area = segments.iter().fold(Real::zero(), |area, segment| {
            let Segment2::Line(line) = segment else {
                unreachable!("all-line contour was checked before accumulation")
            };
            area + line_doubled_signed_area_contribution(line.start(), line.end())
        });
        return (doubled_area / Real::from(2_i8))
            .map(Some)
            .map_err(CurveError::from);
    }

    let mut area = Real::zero();

    for segment in segments {
        match segment {
            Segment2::Line(line) => {
                area = &area + &line_signed_area_contribution(line.start(), line.end())?;
            }
            Segment2::Arc(arc) => match arc_signed_area_contribution(arc)? {
                Some(contribution) => area = &area + &contribution,
                None => return Ok(None),
            },
        }
    }

    // Reduce a complete integral before it is added to independent loops.
    // Unsupported forms retain their exact expression and existing behavior.
    Ok(Some(area.compact_pi_laurent().unwrap_or(area)))
}

/// Integrate half of x² dy over each line or arc. An unresolved directed sweep yields no moment.
fn compute_contour_signed_x_first_moment(segments: &[Segment2]) -> CurveResult<Option<Real>> {
    let mut moment = Real::zero();
    for segment in segments {
        let contribution = match segment {
            Segment2::Line(line) => {
                let x0 = line.start().x();
                let x1 = line.end().x();
                ((line.end().y() - line.start().y()) * (x0 * x0 + x0 * x1 + x1 * x1)
                    / Real::from(6_i8))?
            }
            Segment2::Arc(arc) => {
                let Some(sweep) = crate::policy::optional_projection(
                    arc.directed_sweep_angle_raw(&CurveContext::STRICT)?,
                )?
                else {
                    return Ok(None);
                };
                let signed_sweep = if arc.is_clockwise() { -sweep } else { sweep };
                let radius = arc.radius_squared().sqrt()?;
                let start_x = ((arc.start().x() - arc.center().x()) / &radius)?;
                let start_y = ((arc.start().y() - arc.center().y()) / &radius)?;
                let end_x = ((arc.end().x() - arc.center().x()) / &radius)?;
                let end_y = ((arc.end().y() - arc.center().y()) / &radius)?;
                let integral_cos = &end_y - &start_y;
                let integral_cos_squared = (&signed_sweep / Real::from(2_i8))?
                    + ((&end_x * &end_y - &start_x * &start_y) / Real::from(2_i8))?;
                let integral_cos_cubed =
                    &end_y - ((&end_y * &end_y * &end_y) / Real::from(3_i8))? - &start_y
                        + ((&start_y * &start_y * &start_y) / Real::from(3_i8))?;
                let center_x = arc.center().x();
                let radius_squared = &radius * &radius;
                ((center_x * center_x * &radius * integral_cos
                    + Real::from(2_i8) * center_x * &radius_squared * integral_cos_squared
                    + &radius_squared * &radius * integral_cos_cubed)
                    / Real::from(2_i8))?
            }
        };
        moment += contribution;
    }
    Ok(Some(moment))
}

/// Add the chord determinant and the signed circular segment area. Use a retained bulge or recover the directed central angle.
/// Materializing a reversed coefficient can allocate its negative rational scale.
pub(crate) fn arc_signed_area_contribution(arc: &crate::CircularArc2) -> CurveResult<Option<Real>> {
    let chord = line_signed_area_contribution(arc.start(), arc.end())?;
    let bulge = arc.bulge().map(|view| view.value());
    let segment = match bulge.as_deref() {
        Some(bulge) => {
            let b2 = bulge * bulge;
            let one_plus_b2 = Real::one() + &b2;
            let sin_numerator = (Real::from(4_i8) * bulge) * (Real::one() - &b2);
            let sin_denominator = &one_plus_b2 * &one_plus_b2;
            let sin_theta = (sin_numerator / sin_denominator)?;
            let theta = Real::from(4_i8) * bulge.clone().atan()?;
            (arc.radius_squared() * (theta - sin_theta) / Real::from(2_i8))?
        }
        None => {
            let start = arc.start().delta_from(arc.center());
            let end = arc.end().delta_from(arc.center());
            let cross = (&start.0 * &end.1) - (&start.1 * &end.0);
            let dot = (&start.0 * &end.0) + (&start.1 * &end.1);
            let Some(theta) = center_arc_signed_sweep(arc, cross.clone(), dot)? else {
                return Ok(None);
            };
            ((arc.radius_squared() * theta - cross) / Real::from(2_i8))?
        }
    };
    Ok(Some(chord + segment))
}

/// Select a signed angle using the directed sweep class and radial cross and dot products. Geometric uncertainty or unavailable atan2 leaves the sweep unknown. Resource failures propagate.
fn center_arc_signed_sweep(
    arc: &crate::CircularArc2,
    cross: Real,
    dot: Real,
) -> CurveResult<Option<Real>> {
    let sweep = match crate::arc_bezier::classify_sweep(arc) {
        Ok(sweep) => sweep,
        Err(crate::ExactCurveError::Blocked(blocker)) if blocker.reason().is_resource_failure() => {
            return Err(CurveError::Blocked {
                reason: blocker.reason(),
            });
        }
        Err(crate::ExactCurveError::Blocked(_)) => return Ok(None),
        Err(crate::ExactCurveError::Invalid { cause, .. }) => return Err(cause),
    };
    let theta = match sweep {
        crate::arc_bezier::ArcSweepKind::FullCircle => {
            if arc.is_clockwise() {
                -Real::tau()
            } else {
                Real::tau()
            }
        }
        crate::arc_bezier::ArcSweepKind::Semicircle => {
            if arc.is_clockwise() {
                -Real::pi()
            } else {
                Real::pi()
            }
        }
        crate::arc_bezier::ArcSweepKind::Minor => match cross.atan2(dot) {
            Ok(theta) => theta,
            Err(_) => return Ok(None),
        },
        crate::arc_bezier::ArcSweepKind::Major => {
            let principal = match cross.atan2(dot) {
                Ok(theta) => theta,
                Err(_) => return Ok(None),
            };
            if arc.is_clockwise() {
                principal - Real::tau()
            } else {
                principal + Real::tau()
            }
        }
    };
    Ok(Some(theta))
}

/// Copy a singleton, or join the first start to the last end of a certified codirected run, including a run across index zero.
fn push_contour_line_merge_run(
    source_segments: &[Segment2],
    first_source_index: usize,
    last_source_index: usize,
    output_segments: &mut Vec<Segment2>,
) -> CurveResult<()> {
    let segment = if first_source_index == last_source_index {
        source_segments[first_source_index].clone()
    } else {
        Segment2::Line(LineSeg2::try_new(
            source_segments[first_source_index].start().clone(),
            source_segments[last_source_index].end().clone(),
        )?)
    };
    output_segments.push(segment);
    Ok(())
}

/// Require a nonempty string whose last endpoint meets its first.
fn validate_closed_curve_string(curve: &CurveString2) -> CurveResult<()> {
    let start = curve.start().ok_or(CurveError::EmptyCurveString)?;
    let end = curve.end().ok_or(CurveError::EmptyCurveString)?;
    validate_segment_junction(start, end)
}

/// Compare equal-length cycles up to rotation and reversal, accepting two empty sequences.
fn same_exact_segment_cycle(first: &[Segment2], second: &[Segment2]) -> bool {
    if first.len() != second.len() {
        return false;
    }
    if first.is_empty() {
        return true;
    }

    same_directed_segment_cycle(first, second) || same_reversed_segment_cycle(first, second)
}

/// Try each cyclic starting index while preserving segment order and direction.
fn same_directed_segment_cycle(first: &[Segment2], second: &[Segment2]) -> bool {
    let len = first.len();
    (0..len).any(|offset| {
        first
            .iter()
            .enumerate()
            .all(|(index, segment)| segment == &second[(index + offset) % len])
    })
}

/// Try each starting index with reversed order and reversed segment traversal.
fn same_reversed_segment_cycle(first: &[Segment2], second: &[Segment2]) -> bool {
    let len = first.len();
    (0..len).any(|offset| {
        first.iter().enumerate().all(|(index, segment)| {
            let reversed_index = (offset + len - 1 - index) % len;
            segment.is_reverse_of(&second[reversed_index])
        })
    })
}

/// Count the directed line crossing for a query already known off the boundary. Use half-open endpoint heights and skip orientation when the box proves a crossing.
fn process_line_winding(
    start: &Point2,
    end: &Point2,
    segment_box: Option<&Aabb2>,
    point: &Point2,
    policy: &CurveContext,
) -> Option<i32> {
    if le_real(start.y(), point.y(), policy)? {
        if !gt_real(end.y(), point.y(), policy)? {
            return Some(0);
        }
        if segment_box.is_some_and(|bbox| {
            crate::bbox::aabb_decided_strictly_right_of_point(bbox, point, policy)
        }) {
            return Some(1);
        }
        return Some(i32::from(is_left(start, end, point, policy)?));
    }
    if !le_real(end.y(), point.y(), policy)? {
        return Some(0);
    }
    if segment_box
        .is_some_and(|bbox| crate::bbox::aabb_decided_strictly_right_of_point(bbox, point, policy))
    {
        return Some(-1);
    }
    Some(if is_left(start, end, point, policy)? {
        0
    } else {
        -1
    })
}

/// Count signed crossings only after boundary exclusion. Major and
/// full turns use the antipode to keep both contributions within the
/// half-turn domain. Preserve chart and sweep blockers. A missing
/// chord, disk or endpoint comparison leaves the crossing unresolved.
pub(crate) fn process_arc_winding(
    arc: &crate::CircularArc2,
    point: &Point2,
    policy: &CurveContext,
) -> Classification<i32> {
    let split = match crate::arc_bezier::winding_split(arc, policy) {
        Ok(value) => decided!(value),
        Err(crate::ExactCurveError::Blocked(blocker)) => {
            return Classification::Uncertain(blocker.reason());
        }
        Err(crate::ExactCurveError::Invalid { cause, .. }) => {
            return crate::policy::projection_failure(cause);
        }
    };
    let crossings = |start, end| {
        process_minor_arc_winding(
            start,
            end,
            arc.center(),
            arc.radius_squared_ref(),
            arc.is_clockwise(),
            point,
            policy,
        )
    };
    let delta = match split {
        Some(opposite) => crossings(arc.start(), opposite)
            .and_then(|first| crossings(opposite, arc.end()).map(|second| first + second)),
        None => crossings(arc.start(), arc.end()),
    };
    Classification::from(delta.ok_or(UncertaintyReason::Ordering))
}

/// Combine chord side, strict disk membership and half-open heights for a sweep of at most π. Consult endpoint abscissas only for the remaining ambiguous crossings.
fn process_minor_arc_winding(
    start: &Point2,
    end: &Point2,
    center: &Point2,
    radius_squared: &Real,
    clockwise: bool,
    point: &Point2,
    policy: &CurveContext,
) -> Option<i32> {
    // Arc winding is the circular-arc extension of the boundary-first winding
    // classifier used for polygon point containment. The tests below split the
    // arc by its endpoint chord and circle interior so the horizontal-ray count
    // changes exactly when the directed arc crosses the query ray. The
    // boundary and degeneracy discipline follows boundary-first winding classification.
    let is_ccw = !clockwise;
    let point_is_left = if is_ccw {
        is_left(start, end, point, policy)?
    } else {
        is_left_or_equal(start, end, point, policy)?
    };

    let inside_circle = point_inside_circle(center, radius_squared, point, policy)?;
    let decision = minor_arc_winding_decision(
        le_real(start.y(), point.y(), policy)?,
        gt_real(end.y(), point.y(), policy)?,
        point_is_left,
        inside_circle,
        is_ccw,
    );
    match decision {
        MinorArcWindingDecision::Delta(delta) => Some(delta),
        MinorArcWindingDecision::PointBetweenStartAndEnd(delta) => Some(
            if lt_real(start.x(), point.x(), policy)? && lt_real(point.x(), end.x(), policy)? {
                delta
            } else {
                0
            },
        ),
        MinorArcWindingDecision::PointBetweenEndAndStart(delta) => Some(
            if lt_real(end.x(), point.x(), policy)? && lt_real(point.x(), start.x(), policy)? {
                delta
            } else {
                0
            },
        ),
    }
}

/// Half-open line crossing after exact endpoint-side and orientation decisions.
pub(crate) const fn line_winding_decision(
    start_at_or_below: bool,
    end_above: bool,
    side: crate::classify::LineSide,
) -> i32 {
    if start_at_or_below && end_above && matches!(side, crate::classify::LineSide::Left) {
        1
    } else if !start_at_or_below && !end_above && matches!(side, crate::classify::LineSide::Right) {
        -1
    } else {
        0
    }
}

/// The exact circular-arc winding state after all non-coordinate predicates.
/// Endpoint x ordering is requested only for the two geometrically ambiguous
/// branches, keeping the common native and algebraic paths allocation-free and
/// avoiding independent-field predicates unless they affect the answer.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum MinorArcWindingDecision {
    /// Unconditional signed contribution to winding.
    Delta(
        /// Signed increment if the crossing condition holds.
        i32,
    ),
    /// Apply the contribution only when start.x &lt; query.x &lt; end.x.
    PointBetweenStartAndEnd(
        /// Signed increment if the crossing condition holds.
        i32,
    ),
    /// Apply the contribution only when end.x &lt; query.x &lt; start.x.
    PointBetweenEndAndStart(
        /// Signed increment if the crossing condition holds.
        i32,
    ),
}

/// Select the signed crossing contribution or the strict x-range check still required, given chord side, circle interior and the two endpoint heights.
pub(crate) const fn minor_arc_winding_decision(
    start_at_or_below: bool,
    end_above: bool,
    point_is_left: bool,
    inside_circle: bool,
    is_ccw: bool,
) -> MinorArcWindingDecision {
    if start_at_or_below {
        if end_above {
            MinorArcWindingDecision::Delta(if is_ccw {
                (point_is_left || inside_circle) as i32
            } else {
                (point_is_left && !inside_circle) as i32
            })
        } else if is_ccw && !point_is_left && inside_circle {
            MinorArcWindingDecision::PointBetweenEndAndStart(1)
        } else if !is_ccw && point_is_left && inside_circle {
            MinorArcWindingDecision::PointBetweenStartAndEnd(-1)
        } else {
            MinorArcWindingDecision::Delta(0)
        }
    } else if !end_above {
        MinorArcWindingDecision::Delta(if is_ccw {
            -((!point_is_left && !inside_circle) as i32)
        } else if point_is_left {
            -(inside_circle as i32)
        } else {
            -1
        })
    } else if is_ccw && !point_is_left && inside_circle {
        MinorArcWindingDecision::PointBetweenStartAndEnd(1)
    } else if !is_ccw && point_is_left && inside_circle {
        MinorArcWindingDecision::PointBetweenEndAndStart(-1)
    } else {
        MinorArcWindingDecision::Delta(0)
    }
}

/// Test strict disk interior by comparing squared distance with squared radius under the supplied policy.
fn point_inside_circle(
    center: &Point2,
    radius_squared: &Real,
    point: &Point2,
    policy: &CurveContext,
) -> Option<bool> {
    let distance_squared = point.distance_squared(center);
    Some(matches!(
        compare_reals(&distance_squared, radius_squared, policy)?,
        Ordering::Less
    ))
}

/// Test positive orientation of the query relative to the directed chord, propagating an undecided predicate.
fn is_left(start: &Point2, end: &Point2, point: &Point2, policy: &CurveContext) -> Option<bool> {
    match classify_oriented_line(start, end, point, policy) {
        Classification::Decided(side) => Some(side == LineSide::Left),
        Classification::Uncertain(_) => None,
    }
}

/// Accept the left and collinear sides of the directed chord for clockwise arc winding.
fn is_left_or_equal(
    start: &Point2,
    end: &Point2,
    point: &Point2,
    policy: &CurveContext,
) -> Option<bool> {
    match classify_oriented_line(start, end, point, policy) {
        Classification::Decided(side) => Some(matches!(side, LineSide::Left | LineSide::On)),
        Classification::Uncertain(_) => None,
    }
}

/// Test the inclusive upper bound used for half-open endpoint heights.
fn le_real(left: &Real, right: &Real, policy: &CurveContext) -> Option<bool> {
    Some(!matches!(
        compare_reals(left, right, policy)?,
        Ordering::Greater
    ))
}

/// Test the strict endpoint x bound used by a conditional arc crossing.
fn lt_real(left: &Real, right: &Real, policy: &CurveContext) -> Option<bool> {
    Some(matches!(
        compare_reals(left, right, policy)?,
        Ordering::Less
    ))
}

/// Test whether an endpoint lies strictly above the query ray.
fn gt_real(left: &Real, right: &Real, policy: &CurveContext) -> Option<bool> {
    Some(matches!(
        compare_reals(left, right, policy)?,
        Ordering::Greater
    ))
}

/// Independent area, moment, topology and storage witnesses for native contours.
#[cfg(test)]
mod tests {
    use super::*;

    /// Lift two integer fixture coordinates into an exact point.
    fn point(x: i32, y: i32) -> Point2 {
        Point2::new(x.into(), y.into())
    }

    /// Only the published count is narrowed, and each first unrepresentable
    /// value must stay distinct from a boundary or resource refusal.
    #[test]
    fn winding_report_checks_both_i32_limits() {
        for limit in [i32::MIN, i32::MAX] {
            assert_eq!(reported_winding_number(i64::from(limit)).unwrap(), limit);
        }
        for winding in [i64::from(i32::MIN) - 1, i64::from(i32::MAX) + 1] {
            assert!(matches!(
                reported_winding_number(winding),
                Err(crate::ExactCurveError::Blocked(blocker))
                    if blocker.reason() == UncertaintyReason::Unsupported
                        && blocker.operation() == crate::CurveOperation2::Classification
            ));
        }
    }

    /// Join two radius-two semicircles with the selected traversal.
    fn center_circle(clockwise: bool) -> Contour2 {
        Contour2::try_new(vec![
            Segment2::Arc(
                crate::CircularArc2::try_from_center(
                    point(2, 0),
                    point(-2, 0),
                    point(0, 0),
                    clockwise,
                )
                .unwrap(),
            ),
            Segment2::Arc(
                crate::CircularArc2::try_from_center(
                    point(-2, 0),
                    point(2, 0),
                    point(0, 0),
                    clockwise,
                )
                .unwrap(),
            ),
        ])
        .unwrap()
    }

    /// Check that both shared endpoints are ordinary junctions for a disk or a half disk.
    #[test]
    fn two_segment_contour_filters_both_ordinary_connectivity_vertices() {
        for contour in [
            center_circle(false),
            Contour2::try_new(vec![
                Segment2::Arc(
                    crate::CircularArc2::try_from_center(
                        point(2, 0),
                        point(-2, 0),
                        point(0, 0),
                        false,
                    )
                    .unwrap(),
                ),
                Segment2::Line(crate::LineSeg2::try_new(point(-2, 0), point(2, 0)).unwrap()),
            ])
            .unwrap(),
        ] {
            assert!(
                contour
                    .intersect_self_with_policy(&CurveContext::STRICT)
                    .unwrap()
                    .is_empty()
            );
        }
    }

    /// Compare fused determinants with the explicit products on integer and radical endpoints.
    #[test]
    fn line_area_fuses_exact_products_and_preserves_symbolic_operand_order() {
        let exact_start = point(-7, 5);
        let exact_end = point(11, -13);
        assert_eq!(
            line_doubled_signed_area_contribution(&exact_start, &exact_end),
            exact_start.x() * exact_end.y() - exact_end.x() * exact_start.y()
        );

        let sqrt_two = Real::from(2).sqrt().unwrap();
        let symbolic_start = Point2::new(sqrt_two.clone(), Real::from(3));
        let symbolic_end = Point2::new(Real::from(5), -sqrt_two);
        assert_eq!(
            line_doubled_signed_area_contribution(&symbolic_start, &symbolic_end),
            symbolic_start.x() * symbolic_end.y() - symbolic_end.x() * symbolic_start.y()
        );
    }

    /// Include a radical coordinate in an eight-edge loop and check the original ordered sum.
    #[test]
    fn line_area_batch_preserves_symbolic_contour_accumulation() {
        let sqrt_two = Real::from(2).sqrt().unwrap();
        let vertices = [
            point(0, 0),
            Point2::new(sqrt_two, Real::zero()),
            point(2, 0),
            point(2, 1),
            point(2, 2),
            point(1, 2),
            point(0, 2),
            point(0, 1),
        ];
        let segments = (0..vertices.len())
            .map(|index| {
                LineSeg2::try_new(
                    vertices[index].clone(),
                    vertices[(index + 1) % vertices.len()].clone(),
                )
                .map(Segment2::Line)
                .unwrap()
            })
            .collect::<Vec<_>>();
        let former_doubled_area = segments.iter().fold(Real::zero(), |area, segment| {
            let Segment2::Line(line) = segment else {
                unreachable!()
            };
            area + line_doubled_signed_area_contribution(line.start(), line.end())
        });
        let former_area = (former_doubled_area / Real::from(2_i8)).unwrap();

        assert_eq!(
            compute_contour_signed_area(&segments).unwrap(),
            Some(former_area)
        );
    }

    /// Only a successful nonempty cycle scan publishes a reusable junction proof.
    /// A clone observes the proof available when its segments were copied.
    #[test]
    fn unchecked_connections_cache_only_completed_proofs() {
        let circle = center_circle(false);
        let unchecked = Contour2::new_unchecked(circle.curve_string().clone(), circle.fill_rule());
        let cold = unchecked.clone();
        assert!(!cold.connections_validated.load(Relaxed));
        assert!(unchecked.signed_area().unwrap().is_some());
        assert!(unchecked.clone().connections_validated.load(Relaxed));
        assert!(!cold.connections_validated.load(Relaxed));

        let open = Contour2::new_unchecked(
            CurveString2::new_unchecked(vec![circle.segments()[0].clone()]),
            FillRule::EvenOdd,
        );
        for _ in 0..2 {
            assert_eq!(
                open.validate_connections(&CurveContext::STRICT),
                Err(CurveError::DisconnectedCurveString)
            );
            assert!(!open.connections_validated.load(Relaxed));
        }
    }

    /// Refuse a segment array before publishing a copy. Retry before
    /// and after proving the junctions. Both copies share incidence
    /// identity and integral storage, with separate proof snapshots.
    #[test]
    fn contour_copy_storage_retry() {
        let disk = center_circle(false);
        let source = Contour2::new_unchecked(disk.curve_string().clone(), FillRule::EvenOdd);
        let copy = || match source.try_clone() {
            Classification::Decided(value) => value,
            Classification::Uncertain(reason) => panic!("{reason:?}"),
        };
        assert_eq!(
            crate::storage::with_refused_workspace(2, 0, || source.try_clone()),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert!(source.signed_area_cache.get().is_none());
        let cold = copy();
        source.validate_connections(&CurveContext::STRICT).unwrap();
        let warm = copy();
        assert!(!cold.connections_validated.load(Relaxed));
        assert!(warm.connections_validated.load(Relaxed));
        for other in [&cold, &warm] {
            assert_eq!(other, &source);
            assert!(
                other
                    .source_identity()
                    .same_source(&source.source_identity())
            );
            assert!(Arc::ptr_eq(
                &other.signed_x_first_moment_cache,
                &source.signed_x_first_moment_cache
            ));
            assert!(Arc::ptr_eq(
                &other.exact_dyadic_line_aabbs_cache,
                &source.exact_dyadic_line_aabbs_cache
            ));
            assert_ne!(other.segments().as_ptr(), source.segments().as_ptr());
        }
        assert_eq!(
            warm.signed_area().unwrap(),
            Some(Real::from(4) * Real::pi())
        );
        assert!(cold.signed_area_cache.get().is_some());
    }

    /// The first and last edges form one side of a square. Refuse the
    /// five junctions and the four retained edges independently. Retrying
    /// must restore the oriented side across the seam and the fill rule.
    #[test]
    fn contour_merge_storage_retry() {
        let points = [
            point(1, 0),
            point(2, 0),
            point(2, 2),
            point(0, 2),
            point(0, 0),
        ];
        let segments = (0..points.len())
            .map(|i| {
                Segment2::Line(
                    LineSeg2::try_new(points[i].clone(), points[(i + 1) % points.len()].clone())
                        .unwrap(),
                )
            })
            .collect();
        let input =
            Contour2::new_unchecked(CurveString2::try_new(segments).unwrap(), FillRule::EvenOdd);
        let run = || input.merge_adjacent_collinear_lines();
        for slots in [5, 4] {
            assert!(matches!(
                crate::storage::with_refused_workspace(slots, 0, run),
                Err(crate::ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::StorageUnavailable
                        && b.operation() == crate::CurveOperation2::Construction
            ));
            let merged = run().unwrap();
            assert_eq!(merged.len(), 4);
            assert_eq!(merged.segments()[0].start(), &point(0, 0));
            assert_eq!(merged.segments()[0].end(), &point(2, 0));
            assert_eq!(merged.signed_area().unwrap(), Some(Real::from(4)));
            assert_eq!(merged.fill_rule(), FillRule::EvenOdd);
            assert_eq!(input.len(), 5);
            assert!(
                !input
                    .source_identity()
                    .same_source(&merged.source_identity())
            );
        }
    }

    /// Denial during the first request must leave both shared integrals
    /// available for an independent retry. Warm hits still obey denial.
    #[test]
    fn contour_integrals_retry_across_clones() {
        for clockwise in [false, true] {
            let circle = center_circle(clockwise);
            let other = circle.clone();
            let blocked = || {
                let expected = Err(CurveError::Blocked {
                    reason: UncertaintyReason::BudgetExhausted,
                });
                crate::test_support::after_denial(|| {
                    let area = circle.signed_area();
                    let moment = circle.signed_x_first_moment();
                    assert_eq!((area, moment), (expected.clone(), expected));
                });
            };
            blocked();
            assert!(circle.signed_area_cache.get().is_none());
            assert!(circle.signed_x_first_moment_cache.get().is_none());
            let area = Real::from(if clockwise { -4 } else { 4 }) * Real::pi();
            assert_eq!(other.signed_area(), Ok(Some(area.clone())));
            assert_eq!(other.signed_x_first_moment(), Ok(Some(Real::zero())));
            blocked();
            assert_eq!(circle.signed_area(), Ok(Some(area)));
            assert_eq!(circle.signed_x_first_moment(), Ok(Some(Real::zero())));
        }
    }

    /// A cancelled bounds row must not start the packed order. Both
    /// directed endpoint coordinates survive a retry through a clone.
    #[test]
    fn contour_bounds_stop_before_packed_order() {
        use crate::{CancellationToken, WorkBudget, WorkKind};
        let ring = Contour2::from_bulge_vertices(
            &[point(0, 0), point(2, 0), point(2, 2), point(0, 2)]
                .map(|p| BulgeVertex2::new(p, Real::zero())),
        )
        .unwrap();
        let query = || ring.exact_dyadic_line_aabbs(&CurveContext::STRICT);
        let token = CancellationToken::new();
        let report = crate::evaluate_with_cancellable_budget(
            crate::PredicatePolicy::STRICT,
            WorkBudget::UNLIMITED,
            &token,
            || {
                let count = crate::bezier_offset::matching_rows::<u32>(ring.len(), || {
                    let result = crate::storage::interrupt_workspace_for::<ExactF64Aabb, _>(
                        ring.len(),
                        0,
                        Some(token.clone()),
                        query,
                    );
                    assert_eq!(
                        result.unwrap_err(),
                        CurveError::Blocked {
                            reason: UncertaintyReason::BudgetExhausted
                        }
                    );
                });
                assert_eq!(count, 0);
            },
        );
        assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert!(ring.exact_dyadic_line_aabbs_cache.get().is_none());
        let retry = ring
            .clone()
            .exact_dyadic_line_aabbs(&CurveContext::STRICT)
            .unwrap()
            .unwrap();
        assert_eq!(retry.segment_endpoints(0), [[0., 0.], [2., 0.]]);
        assert!(triomphe::Arc::ptr_eq(&retry, &query().unwrap().unwrap()));
    }

    /// A pair of arcs needs no line predicates. Denied work must still
    /// block publication. An unrestricted retry preserves both sweeps.
    #[test]
    fn denied_contour_merge() {
        let ring = center_circle(false);
        crate::test_support::after_denial(|| {
            assert!(
                matches!(ring.merge_adjacent_collinear_lines(),Err(crate::ExactCurveError::Blocked(b))
                if b.reason()==UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(ring.merge_adjacent_collinear_lines().unwrap(), ring);
    }

    /// Check cache identity across clones before and after computing the square area.
    #[test]
    fn contour_clones_share_lazy_exact_signed_area() {
        let contour = Contour2::from_bulge_vertices(&[
            BulgeVertex2::new(point(0, 0), Real::zero()),
            BulgeVertex2::new(point(2, 0), Real::zero()),
            BulgeVertex2::new(point(2, 2), Real::zero()),
            BulgeVertex2::new(point(0, 2), Real::zero()),
        ])
        .unwrap();
        let clone = contour.clone();

        assert!(Arc::ptr_eq(
            &contour.signed_area_cache,
            &clone.signed_area_cache
        ));
        assert!(clone.signed_area_cache.get().is_none());
        assert_eq!(contour.signed_area().unwrap(), Some(Real::from(4)));
        assert_eq!(clone.signed_area().unwrap(), Some(Real::from(4)));
        assert!(clone.signed_area_cache.get().is_some());
    }

    /// Check rectangle and translated disk moments, including reversal of the disk.
    #[test]
    fn line_and_arc_contours_retain_exact_signed_x_first_moment() {
        let rectangle = Contour2::try_new(vec![
            Segment2::Line(LineSeg2::try_new(point(0, 0), point(2, 0)).unwrap()),
            Segment2::Line(LineSeg2::try_new(point(2, 0), point(2, 2)).unwrap()),
            Segment2::Line(LineSeg2::try_new(point(2, 2), point(0, 2)).unwrap()),
            Segment2::Line(LineSeg2::try_new(point(0, 2), point(0, 0)).unwrap()),
        ])
        .unwrap();
        assert_eq!(
            rectangle.signed_x_first_moment().unwrap(),
            Some(Real::from(4))
        );

        let center = point(3, 0);
        let circle = Contour2::try_new(vec![
            Segment2::Arc(
                crate::CircularArc2::try_from_center(
                    point(4, 0),
                    point(2, 0),
                    center.clone(),
                    false,
                )
                .unwrap(),
            ),
            Segment2::Arc(
                crate::CircularArc2::try_from_center(point(2, 0), point(4, 0), center, false)
                    .unwrap(),
            ),
        ])
        .unwrap();
        assert_eq!(
            circle.signed_x_first_moment().unwrap(),
            Some(Real::from(3) * Real::pi())
        );
        let reversed = Contour2::try_new(
            circle
                .segments()
                .iter()
                .rev()
                .map(|segment| segment.reversed().unwrap())
                .collect(),
        )
        .unwrap();
        assert_eq!(
            reversed.signed_x_first_moment().unwrap(),
            Some(-(Real::from(3) * Real::pi()))
        );
    }

    /// Check native storage size, directed endpoint reconstruction and clone-shared bound data.
    #[test]
    fn exact_dyadic_line_bounds_use_compact_lossless_coordinates() {
        assert_eq!(
            size_of::<Contour2>(),
            size_of::<CurveString2>() + 4 * size_of::<usize>(),
            "the fill rule and junction evidence share one word alongside three clone-shared caches",
        );
        let contour = Contour2::from_bulge_vertices(&[
            BulgeVertex2::new(point(-2, 0), Real::zero()),
            BulgeVertex2::new(point(3, 0), Real::zero()),
            BulgeVertex2::new(point(3, 4), Real::zero()),
            BulgeVertex2::new(point(-2, 4), Real::zero()),
        ])
        .unwrap();
        let bounds = contour
            .exact_dyadic_line_aabbs(&CurveContext::STRICT)
            .unwrap()
            .unwrap();

        assert_eq!(size_of::<ExactF64Aabb>(), 32);
        assert_eq!(bounds.segments.len(), contour.len());
        assert_eq!(bounds.contour.min_x, -2.0);
        assert_eq!(bounds.contour.min_y, 0.0);
        assert_eq!(bounds.contour.max_x, 3.0);
        assert_eq!(bounds.contour.max_y, 4.0);
        assert_eq!(
            bounds.min_x_order_with_prefix_max.as_deref(),
            Some(&[0, 2, 3, 1][..])
        );
        assert_eq!(bounds.first_possible_x_overlap(3.0), 0);
        assert_eq!(bounds.first_possible_x_overlap(4.0), contour.len());
        assert_eq!(bounds.segment_endpoints(0), [[-2.0, 0.0], [3.0, 0.0]]);
        assert_eq!(bounds.segment_endpoints(2), [[3.0, 4.0], [-2.0, 4.0]]);
        assert_eq!(bounds.segment_endpoints(3), [[-2.0, 4.0], [-2.0, 0.0]]);
        let clone = contour.clone();
        let replay = clone
            .exact_dyadic_line_aabbs(&CurveContext::STRICT)
            .unwrap()
            .unwrap();
        assert!(triomphe::Arc::ptr_eq(&bounds, &replay));
    }

    /// Exercise packed prefix maxima where the largest right bound changes within the sorted sweep.
    #[test]
    fn exact_dyadic_line_bounds_pack_changing_prefix_maximum() {
        let contour = Contour2::from_bulge_vertices(&[
            BulgeVertex2::new(point(0, 0), Real::zero()),
            BulgeVertex2::new(point(1, 0), Real::zero()),
            BulgeVertex2::new(point(10, 1), Real::zero()),
            BulgeVertex2::new(point(10, 2), Real::zero()),
        ])
        .unwrap();
        let bounds = contour
            .exact_dyadic_line_aabbs(&CurveContext::STRICT)
            .unwrap()
            .unwrap();
        let packed = bounds.min_x_order_with_prefix_max.as_deref().unwrap();

        assert_eq!(
            packed
                .iter()
                .copied()
                .map(ExactDyadicLineAabbs::ordered_segment_index)
                .collect::<Vec<_>>(),
            [0, 3, 1, 2]
        );
        assert_eq!(
            packed
                .iter()
                .copied()
                .map(ExactDyadicLineAabbs::prefix_max_segment_index)
                .collect::<Vec<_>>(),
            [0, 3, 3, 3]
        );
        assert_eq!(bounds.first_possible_x_overlap(2.0), 1);
        assert_eq!(bounds.first_possible_x_overlap(10.0), 1);
        assert_eq!(bounds.first_possible_x_overlap(11.0), contour.len());
    }

    /// Compare a square with 1,024 directed unit edges against its exact side squared.
    #[test]
    fn large_exact_polygon_signed_area_matches_closed_form() {
        let side = 256;
        let mut vertices = Vec::with_capacity(4 * side as usize);
        for x in 0..side {
            vertices.push(BulgeVertex2::new(point(x, 0), Real::zero()));
        }
        for y in 0..side {
            vertices.push(BulgeVertex2::new(point(side, y), Real::zero()));
        }
        for x in (1..=side).rev() {
            vertices.push(BulgeVertex2::new(point(x, side), Real::zero()));
        }
        for y in (1..=side).rev() {
            vertices.push(BulgeVertex2::new(point(0, y), Real::zero()));
        }

        let contour = Contour2::from_bulge_vertices(&vertices).unwrap();
        assert_eq!(contour.len(), 1_024);
        assert_eq!(
            contour.signed_area().unwrap(),
            Some(Real::from(side * side))
        );
    }

    /// Require opposite signed areas of magnitude 4π for two radius-two half turns.
    #[test]
    fn center_defined_circle_signed_area_is_exact_in_both_orientations() {
        let expected = Real::from(4) * Real::pi();

        assert_eq!(
            center_circle(false).signed_area().unwrap(),
            Some(expected.clone())
        );
        assert_eq!(center_circle(true).signed_area().unwrap(), Some(-expected));
    }

    /// Check translation cancellation in the signed area of a unit quarter disk.
    #[test]
    fn translated_center_defined_arc_sector_has_exact_signed_area() {
        let center = point(3, 4);
        let contour = Contour2::try_new(vec![
            Segment2::Arc(
                crate::CircularArc2::try_from_center(
                    point(4, 4),
                    point(3, 5),
                    center.clone(),
                    false,
                )
                .unwrap(),
            ),
            Segment2::Line(LineSeg2::try_new(point(3, 5), center.clone()).unwrap()),
            Segment2::Line(LineSeg2::try_new(center, point(4, 4)).unwrap()),
        ])
        .unwrap();
        let expected = (Real::pi() / Real::from(4)).unwrap();

        assert_eq!(contour.signed_area().unwrap(), Some(expected));
    }
}

#[cfg(test)]
mod arc_winding_tests;
