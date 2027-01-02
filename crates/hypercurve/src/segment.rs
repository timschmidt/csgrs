//! Line and circular-arc segment primitives.

use hyperreal::{Real, RealSign, SignedRealRef, ZeroKnowledge};
use once_cell::sync::OnceCell;
use std::sync::{Mutex, OnceLock};
use triomphe::Arc;

use crate::classify::{
    LineSide, classify_oriented_line, compare_reals, in_closed_unit_interval, is_zero,
};
use crate::policy::resolve_certified_operation;
use crate::storage;
use crate::{
    Classification, CurveContext, CurveError, CurveOutcome, CurveResult, ParamRange, Point2,
};
use std::cmp::Ordering;

/// A finite line segment with ordered endpoints.
///
/// Equality compares the endpoints and the ordered chord defining the
/// support. A trim can retain a longer source chord. For an authored
/// segment the endpoints themselves define that chord, even after
/// computing an offset. Equality ignores offset history and cached
/// proofs. A negative comparison alone cannot prove distinct images.
#[derive(Clone, Debug)]
pub struct LineSeg2 {
    /// First included point in traversal order.
    start: Point2,
    /// Last included point in traversal order.
    end: Point2,
    /// A construction or scalar proof established positive length. An unset flag leaves the question open.
    endpoints_decided_distinct: bool,
    /// Original supporting endpoints, initialized on the first request for fragment support.
    support: OnceCell<Arc<LineSupport2>>,
    /// The segment inherited a supporting line through restriction or proof transport.
    has_retained_support: bool,
    /// The fragment runs against the orientation of its retained support.
    support_direction_reversed: bool,
    /// Whether traversal opposes the chord used to measure the offset.
    /// A new trim support may already face the current direction.
    offset_direction_reversed: bool,
    /// Source chord and displacement in its fixed left-normal frame.
    offset_provenance: Option<Arc<LineOffsetProvenance2>>,
}

impl PartialEq for LineSeg2 {
    /// Compare defining points without initializing either support cache.
    fn eq(&self, other: &Self) -> bool {
        self.start == other.start
            && self.end == other.end
            && ((!self.has_retained_support && !other.has_retained_support)
                || self.defining_chord() == other.defining_chord())
    }
}

/// Two defining points retained independently of the current trim interval.
#[derive(Debug, PartialEq)]
pub(crate) struct LineSupport2 {
    /// Origin of the directed source chord.
    start: Point2,
    /// Second source point defining the positive chord direction.
    end: Point2,
}

/// A signed parallel construction relative to one oriented supporting line.
#[derive(Debug, PartialEq)]
struct LineOffsetProvenance2 {
    /// Oriented source chord that fixes the positive left normal.
    source: Arc<LineSupport2>,
    /// Signed perpendicular displacement from the source support, including successive offsets.
    left_distance: Real,
}

/// Create a support slot for a new segment, optionally seeded with the supplied source
/// chord.
fn line_support_cell(support: Option<Arc<LineSupport2>>) -> OnceCell<Arc<LineSupport2>> {
    let cell = OnceCell::new();
    if let Some(support) = support {
        let _ = cell.set(support);
    }
    cell
}

/// Relation between infinite line supports derived from their directed offset histories.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum RetainedLineRelation2 {
    /// The displacements describe the same infinite line.
    Coincident,
    /// The signed displacements select different parallel lines.
    ParallelDistinct,
    /// The displacement order could not be decided.
    Uncertain,
}

/// Location of a circle point relative to the selected angular interval.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum ArcSweepPointLocation2 {
    /// The point is at either included end of the sweep.
    Endpoint,
    /// The point lies inside the directed sweep.
    Interior,
    /// The point lies beyond the selected sweep.
    Outside,
}

impl LineSeg2 {
    /// Construct a directed support at a fixed coordinate. The other
    /// coordinate runs from zero to `step` in the same chart. Refusal of
    /// either point owner, exhausted work or a zero step fails construction.
    pub(crate) fn coordinate_level(
        axis: crate::Axis2,
        value: &Real,
        step: Real,
    ) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            let point = |t| match axis {
                crate::Axis2::X => Point2::try_new(value.clone(), t),
                crate::Axis2::Y => Point2::try_new(t, value.clone()),
            };
            Self::try_new(point(Real::zero())?, point(step)?)
        })
    }

    /// Reject known coincidence before retaining a new or mapped support.
    /// A rational coordinate proof avoids allocating the squared distance.
    /// Otherwise retain the existing representation and length checks.
    /// Return false only when distinctness remains unproved.
    fn check_endpoints(start: &Point2, end: &Point2) -> CurveResult<bool> {
        match start.immediate_equality(end) {
            Some(false) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "line-endpoint-admission",
                    "distinct-rational",
                );
                return Ok(true);
            }
            Some(true) => return Err(CurveError::ZeroLengthLine),
            None => {}
        }
        if start == end {
            return Err(CurveError::ZeroLengthLine);
        }
        match start.distance_squared(end).zero_status() {
            ZeroKnowledge::Zero => Err(CurveError::ZeroLengthLine),
            ZeroKnowledge::NonZero => Ok(true),
            ZeroKnowledge::Unknown => Ok(false),
        }
    }

    /// Construct a directed chord. Check rational coordinates directly
    /// before forming a squared length. Equal endpoint representations or
    /// a proved zero length give [`CurveError::ZeroLengthLine`]. If the
    /// available tests are inconclusive, the segment carries no proof
    /// of distinctness. Wider distance calculations can allocate.
    pub fn try_new(start: Point2, end: Point2) -> CurveResult<Self> {
        let endpoints_decided_distinct = Self::check_endpoints(&start, &end)?;
        Ok(Self {
            start,
            end,
            endpoints_decided_distinct,
            support: OnceCell::new(),
            has_retained_support: false,
            support_direction_reversed: false,
            offset_direction_reversed: false,
            offset_provenance: None,
        })
    }

    /// Constructs a line segment without validating endpoint distinctness.
    pub fn new_unchecked(start: Point2, end: Point2) -> Self {
        Self {
            start,
            end,
            endpoints_decided_distinct: false,
            support: OnceCell::new(),
            has_retained_support: false,
            support_direction_reversed: false,
            offset_direction_reversed: false,
            offset_provenance: None,
        }
    }

    /// Returns the segment start point.
    pub const fn start(&self) -> &Point2 {
        &self.start
    }

    /// Returns the segment end point.
    pub const fn end(&self) -> &Point2 {
        &self.end
    }

    /// Returns `(end.x - start.x, end.y - start.y)`.
    pub fn delta(&self) -> (Real, Real) {
        self.end.delta_from(&self.start)
    }

    /// Only an inherited support can supply defining points independent
    /// of the current endpoints. A lazy copy of the endpoints is a cache.
    fn defining_chord(&self) -> (&Point2, &Point2) {
        if self.has_retained_support {
            let support = self
                .support
                .get()
                .expect("inherited support is initialized");
            (&support.start, &support.end)
        } else {
            (&self.start, &self.end)
        }
    }

    /// Return the displacement of the stored support in its original orientation, falling
    /// back to the segment endpoints.
    pub(crate) fn support_delta(&self) -> (Real, Real) {
        self.support.get().map_or_else(
            || self.delta(),
            |support| support.end.delta_from(&support.start),
        )
    }

    /// Direction of the supporting line oriented with this segment.
    ///
    /// The result is a positive multiple of [`Self::delta`]. A fragment cut
    /// at irrational points keeps its exact source direction here, so signs
    /// against it avoid subtracting the fragment's wide endpoints.
    pub(crate) fn directed_support_delta(&self) -> (Real, Real) {
        let (dx, dy) = self.support_delta();
        if self.has_retained_support && self.support_direction_reversed {
            (-dx, -dy)
        } else {
            (dx, dy)
        }
    }

    /// Rebuilds this segment between equal-valued endpoint representations.
    ///
    /// The caller certifies that `start` and `end` equal this segment's
    /// endpoints; retained support and offset provenance carry over.
    pub(crate) fn with_endpoint_representations(
        &self,
        start: Point2,
        end: Point2,
    ) -> CurveResult<Self> {
        let validated = Self::try_new(start, end)?;
        // Offset provenance exists independently of a retained trim support.
        // Equal endpoint representations preserve both facts, and any earlier
        // exact proof that the endpoints are distinct.
        Ok(Self {
            endpoints_decided_distinct: self.endpoints_decided_distinct
                || validated.endpoints_decided_distinct,
            support: line_support_cell(self.support.get().cloned()),
            has_retained_support: self.has_retained_support,
            support_direction_reversed: self.support_direction_reversed,
            offset_direction_reversed: self.offset_direction_reversed,
            offset_provenance: self.offset_provenance.clone(),
            ..validated
        })
    }

    /// Whether a restriction or its image inherits a supporting line independently of its
    /// own endpoints.
    pub(crate) const fn has_retained_support(&self) -> bool {
        self.has_retained_support
    }

    /// Whether construction has established that the directed interval has nonzero length.
    pub(crate) const fn endpoints_decided_distinct(&self) -> bool {
        self.endpoints_decided_distinct
    }

    /// Proves that both segments have the same supporting line.
    ///
    /// A shared allocation is a positive proof that both segments lie on the
    /// line through that support's endpoints: a segment either created the
    /// support from its own endpoints, was cut from it at certified points,
    /// or was mapped together with it by one affine transform, which gives
    /// the image its own allocation. Independent images can also retain equal
    /// defining endpoints, in either order. Compare those exact values, not
    /// the trimmed segment endpoints; separate allocations alone say nothing
    /// about the lines. Failure to recognize this witness is not distinctness.
    pub(crate) fn shares_support_line(&self, other: &Self) -> bool {
        if matches!(
            (self.support.get(), other.support.get()),
            (Some(first), Some(second)) if Arc::ptr_eq(first, second)
        ) {
            return true;
        }
        let (first_start, first_end) = self
            .support
            .get()
            .map_or((&self.start, &self.end), |support| {
                (&support.start, &support.end)
            });
        let (second_start, second_end) = other
            .support
            .get()
            .map_or((&other.start, &other.end), |support| {
                (&support.start, &support.end)
            });
        (first_start == second_start && first_end == second_end)
            || (first_start == second_end && first_end == second_start)
    }

    /// Anchor point for predicates on the inherited supporting line, or the authored
    /// start.
    pub(crate) fn support_start(&self) -> &Point2 {
        self.support
            .get()
            .map_or(&self.start, |support| &support.start)
    }

    /// Restrict the supplied support using the caller’s proof that the distinct endpoints
    /// lie on it in the current traversal order.
    pub(crate) fn fragment_between_after_distinct_endpoints(
        &self,
        start: Point2,
        end: Point2,
        support: Arc<LineSupport2>,
    ) -> Self {
        Self {
            start,
            end,
            endpoints_decided_distinct: true,
            support: line_support_cell(Some(support)),
            has_retained_support: true,
            support_direction_reversed: self.support_direction_reversed,
            offset_direction_reversed: self.offset_direction_reversed,
            offset_provenance: self.offset_provenance.clone(),
        }
    }

    /// Restricts the support to endpoints whose nonzero parameter interval and
    /// direction the caller has certified. Endpoint incidence is also supplied
    /// by that construction; ordinary endpoint validation remains in force.
    pub(crate) fn fragment_between_with_certified_direction(
        &self,
        start: Point2,
        end: Point2,
        reversed: bool,
    ) -> CurveResult<Self> {
        let source = if reversed {
            self.reversed()
        } else {
            self.clone()
        };
        let validated = Self::try_new(start, end)?;
        Ok(Self {
            endpoints_decided_distinct: source.endpoints_decided_distinct
                || validated.endpoints_decided_distinct,
            support: line_support_cell(Some(source.fragment_support()?)),
            has_retained_support: true,
            support_direction_reversed: source.support_direction_reversed,
            offset_direction_reversed: source.offset_direction_reversed,
            offset_provenance: source.offset_provenance.clone(),
            ..validated
        })
    }

    /// Share a chord across restrictions. A failed first allocation returns
    /// storage failure and leaves the slot empty for the next attempt.
    pub(crate) fn fragment_support(&self) -> CurveResult<Arc<LineSupport2>> {
        self.support
            .get_or_try_init(|| {
                storage::share(LineSupport2 {
                    start: self.start.clone(),
                    end: self.end.clone(),
                })
            })
            .cloned()
    }

    /// Try to prove strict separation by projecting two trims of the same retained support
    /// onto a nonconstant coordinate. A false result means separation was not established.
    pub(crate) fn retained_support_intervals_decided_disjoint(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Option<bool> {
        if !self.has_retained_support || !other.has_retained_support {
            return None;
        }
        let first_support = self.support.get()?;
        let second_support = other.support.get()?;
        if !Arc::ptr_eq(first_support, second_support) {
            return None;
        }
        let use_x = match compare_reals(first_support.start.x(), first_support.end.x(), policy) {
            Some(Ordering::Less | Ordering::Greater) => true,
            Some(Ordering::Equal) => false,
            None => match compare_reals(first_support.start.y(), first_support.end.y(), policy) {
                Some(Ordering::Less | Ordering::Greater) => false,
                Some(Ordering::Equal) | None => return None,
            },
        };
        let (first_start, first_end) = ordered_line_endpoints(self, use_x, policy)?;
        let (second_start, second_end) = ordered_line_endpoints(other, use_x, policy)?;
        Some(
            compare_reals(first_end, second_start, policy) == Some(Ordering::Less)
                || compare_reals(second_end, first_start, policy) == Some(Ordering::Less),
        )
    }

    /// Keep the original endpoints, traversal and trim support. A first offset
    /// also establishes the zero baseline for comparing later parallel supports.
    pub(crate) fn zero_offset_after_distinct_endpoints(&self) -> CurveResult<Self> {
        // On a cold source the first parallel initializes the trim chord.
        // Clone afterwards so both lines can reuse that same owner.
        let history = match &self.offset_provenance {
            Some(history) => history.clone(),
            None => self.parallel_provenance(Real::zero())?,
        };
        Ok(Self {
            endpoints_decided_distinct: true,
            offset_provenance: Some(history),
            ..self.clone()
        })
    }

    /// Validate the translated endpoints before retaining their offset history.
    pub(crate) fn offset_between(
        &self,
        start: Point2,
        end: Point2,
        distance: Real,
    ) -> CurveResult<Self> {
        let mut offset = Self::try_new(start, end)?;
        offset.offset_provenance = Some(self.parallel_provenance(distance)?);
        offset.offset_direction_reversed = self.offset_direction_reversed;
        Ok(offset)
    }

    /// Keep the original chord even across traversal changes. A positive
    /// step moves left of traversal, hence right of a reversed source.
    /// Publish the frame and displacement only after both owners exist.
    fn parallel_provenance(&self, distance: Real) -> CurveResult<Arc<LineOffsetProvenance2>> {
        let (source, left_distance) = match &self.offset_provenance {
            None => {
                let source = self.fragment_support()?;
                // Orient the first frame with traversal, including a first
                // offset of a reversed trim. All later steps reuse this frame.
                let source = if self.support_direction_reversed {
                    storage::share(LineSupport2 {
                        start: source.end.clone(),
                        end: source.start.clone(),
                    })?
                } else {
                    source
                };
                (source, distance)
            }
            Some(previous) => {
                let total = if self.offset_direction_reversed {
                    &previous.left_distance - &distance
                } else {
                    &previous.left_distance + &distance
                };
                (previous.source.clone(), total)
            }
        };
        storage::share(LineOffsetProvenance2 {
            source,
            left_distance,
        })
    }

    /// Compare accumulated displacements on a common source, correcting for opposite
    /// source orientations. Unrelated sources supply no witness.
    pub(crate) fn retained_offset_relation(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Option<RetainedLineRelation2> {
        let first = self.offset_provenance.as_ref()?;
        let second = other.offset_provenance.as_ref()?;
        let second_distance = if first.source == second.source {
            second.left_distance.clone()
        } else if first.source.start == second.source.end && first.source.end == second.source.start
        {
            -second.left_distance.clone()
        } else {
            return None;
        };

        Some(
            match compare_reals(&first.left_distance, &second_distance, policy) {
                Some(Ordering::Equal) => RetainedLineRelation2::Coincident,
                Some(Ordering::Less | Ordering::Greater) => RetainedLineRelation2::ParallelDistinct,
                None => RetainedLineRelation2::Uncertain,
            },
        )
    }

    /// Apply a line-preserving point map to the endpoints and inherited support. A
    /// provably collapsed chord fails. Propagate the first point error without
    /// publishing a partial segment or dropping its inherited support.
    pub(crate) fn map_points<F>(&self, mut map: F) -> CurveResult<Self>
    where
        F: FnMut(&Point2) -> CurveResult<Point2>,
    {
        let start = map(&self.start)?;
        let end = map(&self.end)?;
        self.map_points_between(start, end, map)
    }

    /// Rebuild between already mapped endpoints, mapping the inherited support with the
    /// same transformation. Discard signed displacement because a general affine map
    /// changes Euclidean distances.
    pub(crate) fn map_points_between<F>(
        &self,
        start: Point2,
        end: Point2,
        mut map: F,
    ) -> CurveResult<Self>
    where
        F: FnMut(&Point2) -> CurveResult<Point2>,
    {
        let endpoints_decided_distinct = Self::check_endpoints(&start, &end)?;
        let support = self
            .has_retained_support
            .then(|| self.support.get())
            .flatten()
            .map(|support| {
                storage::share(LineSupport2 {
                    start: map(&support.start)?,
                    end: map(&support.end)?,
                })
            })
            .transpose()?;
        Ok(Self {
            start,
            end,
            endpoints_decided_distinct,
            support: line_support_cell(support),
            has_retained_support: self.has_retained_support,
            support_direction_reversed: self.support_direction_reversed,
            // An arbitrary point map need not preserve signed offset distance.
            offset_direction_reversed: false,
            offset_provenance: None,
        })
    }

    /// Returns squared segment length.
    pub fn length_squared(&self) -> Real {
        self.start.distance_squared(&self.end)
    }

    /// Evaluate `(1 − t) start + t end`, extrapolating outside `[0, 1]`.
    /// Keep the original scalar on each constant axis. Refusal of the
    /// result point returns [`CurveError::StorageUnavailable`]. Scalar
    /// arithmetic has its own allocation requirements.
    pub fn point_at(&self, t: Real) -> CurveResult<Point2> {
        crate::policy::curve_result_with_work(|| {
            let [x, y] = self.coordinates_at(t);
            Point2::try_new(x, y)
        })
    }

    /// Evaluate the supporting line without constructing a point owner.
    /// Retain the source expression on constant axes even for extrapolation.
    pub(crate) fn coordinates_at(&self, t: Real) -> [Real; 2] {
        let [x, y] = self
            .start
            .affine_coordinates(&self.end, &(Real::one() - &t), &t);
        [
            if self.start.x() == self.end.x() {
                self.start.x().clone()
            } else {
                x
            },
            if self.start.y() == self.end.y() {
                self.start.y().clone()
            } else {
                y
            },
        ]
    }

    /// Swap endpoints without allocating or recomputing a normal. Keep
    /// inherited trim support and the original signed offset history.
    /// A lazy support built from the old endpoints has the wrong order
    /// for the new traversal and is discarded.
    pub fn reversed(&self) -> Self {
        self.clone().into_reversed()
    }

    /// Reverse traversal relative to both the trim chord and the offset
    /// source, which need not have the same orientation.
    pub(crate) fn into_reversed(mut self) -> Self {
        if self.offset_provenance.is_some() {
            self.offset_direction_reversed = !self.offset_direction_reversed;
        }
        std::mem::swap(&mut self.start, &mut self.end);
        if self.has_retained_support {
            self.support_direction_reversed = !self.support_direction_reversed;
        } else {
            self.support.take();
        }
        self
    }

    /// Classifies a point relative to this oriented line segment's supporting line.
    pub fn classify_point(&self, point: &Point2) -> crate::ExactCurveResult<LineSide> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::Line,
            self.classify_point_with_policy(point, &crate::policy::principal_context()),
        )
    }

    /// [`Self::classify_point`] under an explicit predicate policy.
    pub(crate) fn classify_point_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<LineSide> {
        let support_start = self.support_start();
        let support_end = self.support.get().map_or(&self.end, |support| &support.end);
        let side = classify_oriented_line(support_start, support_end, point, policy);
        if self.has_retained_support && self.support_direction_reversed {
            // Retained support keeps the source orientation when a fragment
            // reverses. The public classifier follows this segment's traversal.
            side.map(|side| match side {
                LineSide::Left => LineSide::Right,
                LineSide::Right => LineSide::Left,
                LineSide::On => LineSide::On,
            })
        } else {
            side
        }
    }

    /// Classifies whether a point lies on this finite line segment.
    pub fn contains_point(&self, point: &Point2) -> crate::ExactCurveResult<bool> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::Line,
            self.contains_point_with_policy(point, &crate::policy::principal_context()),
        )
    }

    /// [`Self::contains_point`] under an explicit predicate policy.
    pub(crate) fn contains_point_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        let side = decided!(self.classify_point_with_policy(point, policy));
        self.contains_point_with_classified_side(point, side, policy)
    }

    /// Given the point’s side of the support, test its affine parameter against the closed
    /// unit interval only when collinear.
    pub(crate) fn contains_point_with_classified_side(
        &self,
        point: &Point2,
        side: LineSide,
        policy: &CurveContext,
    ) -> Classification<bool> {
        if side != LineSide::On {
            return Classification::Decided(false);
        }

        match parameter_on_line(self, point, policy) {
            ParameterOnLine::Decided(t) => in_closed_unit_interval(&t, policy)
                .map(Classification::Decided)
                .unwrap_or(Classification::Uncertain(
                    crate::UncertaintyReason::Ordering,
                )),
            ParameterOnLine::Uncertain(reason) => Classification::Uncertain(reason),
        }
    }

    /// Returns conservative structural facts for this line segment.
    ///
    /// Axis-aligned and shared-scale facts are scheduling hints only. They help
    /// select faster exact kernels without becoming a substitute for the
    /// orientation predicates used for topology.
    pub fn structural_facts(&self) -> crate::LineSeg2Facts {
        crate::facts::compute_line_segment_facts(self)
    }
}

/// A finite circular arc segment.
#[derive(Clone, Debug)]
pub struct CircularArc2 {
    /// Geometry, construction witnesses and lazy evaluations shared by clones of this directed arc.
    pub(crate) retained_facts: Arc<CircularArcRetainedFacts2>,
}

/// Immutable directed arc geometry and the evidence derived from that geometry.
#[derive(Debug)]
pub(crate) struct CircularArcRetainedFacts2 {
    /// First radial point in traversal order.
    start: Point2,
    /// Final radial point in traversal order.
    end: Point2,
    /// Origin for radius and sweep computations.
    center: Point2,
    /// Stored squared radius of the supporting circle.
    radius_squared: Real,
    /// Both endpoint radii have been certified equal to the stored radius.
    endpoints_on_stored_circle: bool,
    /// Increasing traversal fraction turns clockwise around the center when set.
    clockwise: bool,
    /// Original signed CAD coefficient, independent of later changes of traversal.
    source_bulge: Option<Real>,
    /// Whether to negate the stored coefficient for this traversal.
    /// Absent coefficients always have this bit clear.
    bulge_negated: bool,
    /// Proved rational quadratic circle support carrying reusable contact witnesses.
    circular_conic: Option<triomphe::Arc<crate::rational_bezier::RationalQuadraticCircle2>>,
    /// Lazily computed structural facts shared across clones.
    structural_facts: OnceLock<Box<crate::CircularArc2Facts>>,
    /// Policy-aware classification of the directed sweep, including the full-circle case.
    pub(crate) sweep_kind: crate::policy::PolicyEvaluationCache<crate::arc_bezier::ArcSweepKind>,
    /// Policy-aware cache of exact rational quadratic charts for the arc.
    pub(crate) bezier_decomposition:
        crate::policy::PolicyEvaluationCache<crate::CircularArcBezierDecomposition2>,
    /// Point selected at the half parameter of the retained sweep lineage or rational decomposition.
    representative_point: crate::policy::PolicyEvaluationCache<Point2>,
    /// Angular extent in traversal order, measured in radians.
    directed_sweep_angle: crate::policy::PolicyEvaluationCache<Real>,
    /// Map from a restriction’s local sweep fractions to its root arc.
    parameter_lineage: OnceLock<Box<CircularArcParameterLineage2>>,
    /// Certified parameter and point pairs shared across clones. Linear
    /// lookup, with one record per distinct retained parameter and no eviction.
    parameter_witnesses: OnceLock<Box<Mutex<Vec<CircularArcParameterWitness2>>>>,
    /// Recent restrictions keyed by the parent range and both selected endpoints.
    fragments: OnceLock<Box<Mutex<Vec<CircularArcFragmentWitness2>>>>,
}

impl CircularArcRetainedFacts2 {
    /// Initialize shared arc geometry with the supplied endpoint-incidence status and
    /// empty evaluation caches.
    fn new(
        start: Point2,
        end: Point2,
        center: Point2,
        radius_squared: Real,
        endpoints_on_stored_circle: bool,
        clockwise: bool,
        source_bulge: Option<SignedRealRef<'_>>,
    ) -> Self {
        Self {
            start,
            end,
            center,
            radius_squared,
            endpoints_on_stored_circle,
            clockwise,
            source_bulge: source_bulge.map(|view| view.source().clone()),
            bulge_negated: matches!(source_bulge, Some(SignedRealRef::Negated(_))),
            circular_conic: None,
            structural_facts: OnceLock::new(),
            sweep_kind: crate::policy::PolicyEvaluationCache::new(),
            bezier_decomposition: crate::policy::PolicyEvaluationCache::new(),
            representative_point: crate::policy::PolicyEvaluationCache::new(),
            directed_sweep_angle: crate::policy::PolicyEvaluationCache::new(),
            parameter_lineage: OnceLock::new(),
            parameter_witnesses: OnceLock::new(),
            fragments: OnceLock::new(),
        }
    }
}

/// Exact sweep fraction map for evaluating nested restrictions on their root.
#[derive(Clone, Debug)]
struct CircularArcParameterLineage2 {
    /// Radial point at fraction zero of the original sweep.
    root_start: Point2,
    /// Angular extent of the root before restrictions.
    root_sweep_angle: Real,
    /// Interval in root sweep fractions occupied by this fragment.
    root_range: ParamRange,
}

/// A point and the angular parameter obtained from its incidence.
#[derive(Clone, Debug)]
struct CircularArcParameterWitness2 {
    /// Fraction of this arc’s directed angular sweep.
    parameter: Real,
    /// Incident point from which the fraction was obtained.
    point: Point2,
}

/// A previous restriction reusable with matching parent interval and endpoint selections.
#[derive(Clone, Debug)]
struct CircularArcFragmentWitness2 {
    /// Sweep interval in the immediate parent’s parameterization.
    source_range: ParamRange,
    /// First selected endpoint of the cached restriction.
    start: Point2,
    /// Last selected endpoint of the cached restriction.
    end: Point2,
    /// Restricted arc with its own retained lineage and sweep evidence.
    fragment: CircularArc2,
}

/// Maximum number of recent restrictions cached per arc. The oldest is evicted first.
const MAX_RETAINED_ARC_FRAGMENTS: usize = 8;

impl PartialEq for CircularArc2 {
    /// Compare endpoints, center, squared radius, orientation and directed bulge.
    /// The backing sign before reversal or reflection does not affect equality.
    fn eq(&self, other: &Self) -> bool {
        self.start() == other.start()
            && self.end() == other.end()
            && self.center() == other.center()
            && self.radius_squared_ref() == other.radius_squared_ref()
            && self.is_clockwise() == other.is_clockwise()
            && self.bulge() == other.bulge()
    }
}

impl CircularArc2 {
    /// Borrow the geometry and evidence for this particular directed arc.
    fn data(&self) -> &CircularArcRetainedFacts2 {
        &self.retained_facts
    }

    /// Borrow the proved rational quadratic supporting circle, if the arc retained one.
    pub(crate) fn retained_circular_conic(
        &self,
    ) -> Option<&triomphe::Arc<crate::rational_bezier::RationalQuadraticCircle2>> {
        self.data().circular_conic.as_ref()
    }

    /// Attaches an already proved supporting circle to a freshly constructed
    /// arc. The caller owns equality of the center and radius; endpoint and
    /// sweep certification remain separate. Restrictions and reversal retain
    /// the support's contacts even when a contact lies outside the new sweep.
    pub(crate) fn with_retained_circular_conic(
        mut self,
        circle: Option<triomphe::Arc<crate::rational_bezier::RationalQuadraticCircle2>>,
    ) -> Self {
        if circle.is_some() {
            Arc::get_mut(&mut self.retained_facts)
                .expect("new arc retained facts are uniquely owned")
                .circular_conic = circle;
        }
        self
    }

    /// Allocate shared storage from the supplied geometry, orientation and incidence
    /// status. The caller owns validation. A refused owner leaves no
    /// directed arc or seeded cache.
    fn from_geometry(
        start: Point2,
        end: Point2,
        center: Point2,
        radius_squared: Real,
        endpoints_on_stored_circle: bool,
        clockwise: bool,
        source_bulge: Option<SignedRealRef<'_>>,
    ) -> CurveResult<Self> {
        Ok(Self {
            retained_facts: storage::share(CircularArcRetainedFacts2::new(
                start,
                end,
                center,
                radius_squared,
                endpoints_on_stored_circle,
                clockwise,
                source_bulge,
            ))?,
        })
    }

    /// Construct a directed arc with the start radius as its supporting radius.
    /// A known zero start radius or a known mismatch with the end radius is an
    /// error. An undecided radial equality leaves endpoint incidence unverified.
    /// Coincident endpoints on a nonzero circle select a full turn.
    /// Refused storage for the directed facts returns [`CurveError::StorageUnavailable`].
    pub fn try_from_center(
        start: Point2,
        end: Point2,
        center: Point2,
        clockwise: bool,
    ) -> CurveResult<Self> {
        Self::try_from_center_with_bulge(start, end, center, clockwise, None)
    }

    /// Store an explicit squared radius without checking positivity or endpoint incidence.
    pub(crate) fn new_unchecked_with_radius(
        start: Point2,
        end: Point2,
        center: Point2,
        radius_squared: Real,
        clockwise: bool,
        bulge: Option<SignedRealRef<'_>>,
    ) -> CurveResult<Self> {
        Self::from_geometry(start, end, center, radius_squared, false, clockwise, bulge)
    }

    /// Store the caller’s proof that both endpoints lie on the specified circle. Sweep
    /// classification remains lazy.
    pub(crate) fn new_with_certified_radius(
        start: Point2,
        end: Point2,
        center: Point2,
        radius_squared: Real,
        clockwise: bool,
        bulge: Option<SignedRealRef<'_>>,
    ) -> CurveResult<Self> {
        Self::from_geometry(start, end, center, radius_squared, true, clockwise, bulge)
    }

    /// Seed both endpoint incidence and the caller’s certified sweep classification on a
    /// newly allocated arc.
    pub(crate) fn new_with_certified_radius_and_sweep(
        start: Point2,
        end: Point2,
        center: Point2,
        radius_squared: Real,
        clockwise: bool,
        sweep_kind: crate::arc_bezier::ArcSweepKind,
    ) -> CurveResult<Self> {
        let arc =
            Self::new_with_certified_radius(start, end, center, radius_squared, clockwise, None)?;
        arc.retained_facts.sweep_kind.seed_certified(sweep_kind);
        Ok(arc)
    }

    /// Apply the center constructor’s radius checks and attach the supplied
    /// bulge. The caller must have established that its signed sweep belongs
    /// to this chord and center. Transforms can transport that relation.
    pub(crate) fn try_from_center_with_bulge(
        start: Point2,
        end: Point2,
        center: Point2,
        clockwise: bool,
        bulge: Option<SignedRealRef<'_>>,
    ) -> CurveResult<Self> {
        let start_radius_squared = start.distance_squared(&center);
        if start_radius_squared.zero_status() == ZeroKnowledge::Zero {
            return Err(CurveError::ZeroRadiusArc);
        }

        let end_radius_squared = end.distance_squared(&center);
        let mismatch = &start_radius_squared - &end_radius_squared;
        let endpoints_on_stored_circle = match mismatch.zero_status() {
            ZeroKnowledge::Zero => true,
            ZeroKnowledge::NonZero => return Err(CurveError::RadiusMismatch),
            ZeroKnowledge::Unknown => false,
        };

        Self::from_geometry(
            start,
            end,
            center,
            start_radius_squared,
            endpoints_on_stored_circle,
            clockwise,
            bulge,
        )
    }

    /// Construct a directed arc from CAD bulge geometry. A positive bulge selects
    /// counterclockwise traversal. A negative bulge selects clockwise traversal.
    /// A known zero chord, zero or undecided bulge sign, failed center
    /// construction or refused arc owner returns a typed error.
    ///
    /// The formula keeps the center computation in rational operations:
    /// `center = midpoint + left_perp(chord) * ((1 - b^2) / (4b))`.
    pub fn from_bulge(start: Point2, end: Point2, bulge: Real) -> CurveResult<Self> {
        if start.distance_squared(&end).zero_status() == ZeroKnowledge::Zero {
            return Err(CurveError::ZeroLengthLine);
        }

        let clockwise = clockwise_from_bulge(&bulge)?;
        let four_b = Real::from(4_i8) * &bulge;
        let b2 = &bulge * &bulge;
        let offset_factor = ((Real::one() - &b2) / four_b)?;
        let two = Real::from(2_i8);
        let mid_x = ((start.x() + end.x()) / &two)?;
        let mid_y = ((start.y() + end.y()) / &two)?;
        let (dx, dy) = end.delta_from(&start);

        let center = Point2::new(
            mid_x - (&dy * &offset_factor),
            mid_y + (&dx * &offset_factor),
        );

        let mut arc = Self::try_from_center(start, end, center, clockwise)?;
        Arc::get_mut(&mut arc.retained_facts)
            .expect("new arc retained facts are uniquely owned")
            .source_bulge = Some(bulge);
        Ok(arc)
    }

    /// Returns the arc start point.
    pub fn start(&self) -> &Point2 {
        &self.data().start
    }

    /// Returns the arc end point.
    pub fn end(&self) -> &Point2 {
        &self.data().end
    }

    /// Returns the arc center.
    pub fn center(&self) -> &Point2 {
        &self.data().center
    }

    /// Returns the squared radius.
    pub fn radius_squared(&self) -> Real {
        self.retained_facts.radius_squared.clone()
    }

    /// Returns the stored squared radius by reference.
    pub fn radius_squared_ref(&self) -> &Real {
        &self.data().radius_squared
    }

    /// Check positivity of the stored squared radius and both endpoint incidences.
    /// Reuse construction proofs when available and attribute failure to the caller.
    pub(crate) fn validate_circle_support(
        &self,
        operation: crate::CurveOperation2,
        family: crate::CurveFamily2,
        policy: &CurveContext,
    ) -> crate::ExactCurveResult<()> {
        match crate::classify::real_sign(self.radius_squared_ref(), policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero) => {
                return Err(crate::ExactCurveError::invalid(
                    operation,
                    family,
                    CurveError::ZeroRadiusArc,
                ));
            }
            Some(RealSign::Negative) => {
                return Err(crate::ExactCurveError::invalid(
                    operation,
                    family,
                    CurveError::RadiusMismatch,
                ));
            }
            None => {
                return Err(crate::ExactCurveError::blocked(
                    operation,
                    family,
                    crate::UncertaintyReason::RealSign,
                ));
            }
        }
        match self.endpoints_match_stored_circle(policy) {
            Some(true) => Ok(()),
            Some(false) => Err(crate::ExactCurveError::invalid(
                operation,
                family,
                CurveError::RadiusMismatch,
            )),
            None => Err(crate::ExactCurveError::blocked(
                operation,
                family,
                crate::UncertaintyReason::RealSign,
            )),
        }
    }

    /// Check both radial equations against the stored circle, reusing an existing
    /// incidence certificate. An unresolved comparison leaves incidence open.
    pub(crate) fn endpoints_match_stored_circle(&self, policy: &CurveContext) -> Option<bool> {
        if !self.endpoints_on_stored_circle_are_certified() {
            for endpoint in [self.start(), self.end()] {
                let delta = endpoint.distance_squared(self.center()) - self.radius_squared_ref();
                if !is_zero(&delta, policy)? {
                    return Some(false);
                }
            }
        }
        Some(true)
    }

    /// Whether construction already proved incidence of both endpoints on the stored circle.
    pub(crate) fn endpoints_on_stored_circle_are_certified(&self) -> bool {
        self.data().endpoints_on_stored_circle
    }

    /// Decides endpoint membership without requiring a comparison with the
    /// other endpoint once either incidence is proved.
    pub(crate) fn contains_endpoint(&self, point: &Point2, policy: &CurveContext) -> Option<bool> {
        if point == self.start() || point == self.end() {
            return Some(true);
        }
        let at_start = points_equal(point, self.start(), policy);
        if at_start == Some(true) {
            return Some(true);
        }
        match points_equal(point, self.end(), policy) {
            Some(true) => Some(true),
            Some(false) if at_start == Some(false) => Some(false),
            Some(false) | None => None,
        }
    }

    /// Returns whether this arc travels clockwise from start to end.
    pub fn is_clockwise(&self) -> bool {
        self.data().clockwise
    }

    /// Borrow the CAD bulge for this traversal, if retained.
    ///
    /// Reversing the arc or reflecting it reverses the sign. Reading the
    /// view and reversing it do not allocate a negative scalar. Use
    /// [`SignedRealRef::value`] for the signed coefficient. The
    /// source alone can have the opposite sign from the current bulge.
    pub fn bulge(&self) -> Option<SignedRealRef<'_>> {
        let source = self.data().source_bulge.as_ref()?;
        Some(if self.data().bulge_negated {
            SignedRealRef::Negated(source)
        } else {
            SignedRealRef::Direct(source)
        })
    }

    /// Classifies whether a point lies inside this arc's angular sweep.
    ///
    /// Supports minor, semicircular, major, and full-circle sweeps. The point
    /// does not have to be on the circle; callers that need point-on-arc
    /// semantics should also compare squared distance to
    /// [`CircularArc2::radius_squared`].
    /// The half-plane tests are the finite-arc containment counterpart to the
    /// circle and arc primitive tests catalogued by standard geometric constructions.
    pub fn contains_sweep_point(&self, point: &Point2) -> crate::ExactCurveResult<bool> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::CircularArc,
            self.contains_sweep_point_with_policy(point, &crate::policy::principal_context()),
        )
    }

    /// [`Self::contains_sweep_point`] under an explicit predicate policy.
    pub(crate) fn contains_sweep_point_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        if self.contains_endpoint(point, policy) == Some(true) {
            return Classification::Decided(true);
        }

        self.contains_non_endpoint_sweep_point(point, policy)
    }

    /// Use the directed radial half-planes after classifying the sweep. A failed sweep
    /// classification leaves membership uncertain.
    fn contains_non_endpoint_sweep_point(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        let sweep_kind = match crate::arc_bezier::classify_sweep_with_policy(self, policy) {
            Ok(Classification::Decided(kind)) => kind,
            Ok(Classification::Uncertain(reason)) => {
                return Classification::Uncertain(reason);
            }
            Err(_) => return Classification::Uncertain(crate::UncertaintyReason::Predicate),
        };
        self.classify_sweep_sides(sweep_kind, policy, |at_start| {
            let endpoint = if at_start { self.start() } else { self.end() };
            classify_oriented_line(self.center(), endpoint, point, policy)
        })
    }

    /// Distinguish endpoints before testing the open angular interval. Radial distance is
    /// a separate incidence condition.
    pub(crate) fn strict_sweep_point_location(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<ArcSweepPointLocation2> {
        match self.contains_endpoint(point, policy) {
            Some(true) => {
                return Classification::Decided(ArcSweepPointLocation2::Endpoint);
            }
            Some(false) => {}
            None => {
                return Classification::Uncertain(crate::UncertaintyReason::RealSign);
            }
        }
        self.contains_non_endpoint_sweep_point(point, policy)
            .map(|contains| {
                if contains {
                    ArcSweepPointLocation2::Interior
                } else {
                    ArcSweepPointLocation2::Outside
                }
            })
    }

    /// Classifies a point whose incidence on this circle is already certified.
    /// The endpoint chord selects the directed sweep without reconstructing
    /// Cartesian coordinates or an inverse angular parameter.
    pub(crate) fn strict_incident_point_evidence_location(
        &self,
        point: &crate::CurvePoint2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<ArcSweepPointLocation2>> {
        if let Some(point) = point.coordinates() {
            return Ok(self.strict_sweep_point_location(point, policy));
        }
        match points_equal(self.start(), self.end(), policy) {
            Some(true) => {
                return Ok(point
                    .same_point(&self.start().clone().into(), policy)
                    .map(|same| {
                        if same {
                            ArcSweepPointLocation2::Endpoint
                        } else {
                            ArcSweepPointLocation2::Interior
                        }
                    }));
            }
            Some(false) => (),
            None => {
                return Ok(Classification::Uncertain(
                    crate::UncertaintyReason::RealSign,
                ));
            }
        }
        let chord = decided!(
            crate::BezierAlgebraicChord2::try_new_from_certified_distinct_endpoints(
                self.start().clone().into(),
                self.end().clone().into(),
                policy,
            )?,
            Ok
        );
        Ok(chord.oriented_support_side(point, policy)?.map(|side| {
            if side == LineSide::On {
                ArcSweepPointLocation2::Endpoint
            } else if (side == LineSide::Left) == self.is_clockwise() {
                ArcSweepPointLocation2::Interior
            } else {
                ArcSweepPointLocation2::Outside
            }
        }))
    }

    /// Combines radial half-plane predicates without requiring an irrelevant
    /// boundary sign. A minor sweep is an intersection; a major sweep is a
    /// union. Try both bounded exact predicates before refining either one.
    pub(crate) fn classify_sweep_sides(
        &self,
        sweep_kind: crate::arc_bezier::ArcSweepKind,
        policy: &CurveContext,
        mut classify: impl FnMut(bool) -> Classification<LineSide>,
    ) -> Classification<bool> {
        if sweep_kind == crate::arc_bezier::ArcSweepKind::FullCircle {
            return Classification::Decided(true);
        }
        let decisive = sweep_kind == crate::arc_bezier::ArcSweepKind::Major;
        let mut sides = [Classification::Uncertain(crate::UncertaintyReason::Predicate); 2];
        for bounded in [true, false] {
            for (index, at_start) in [true, false].into_iter().enumerate() {
                if sides[index].is_uncertain() {
                    let side = if bounded {
                        policy.bounded_exact_predicate_pass(|| classify(at_start))
                    } else {
                        classify(at_start)
                    };
                    let inside_side = if at_start != self.is_clockwise() {
                        LineSide::Left
                    } else {
                        LineSide::Right
                    };
                    sides[index] = side.map(|side| side == LineSide::On || side == inside_side);
                }
                if sides[index] == Classification::Decided(decisive) {
                    return Classification::Decided(decisive);
                }
            }
            if sides.iter().all(Classification::is_decided) {
                return Classification::Decided(!decisive);
            }
            if policy.has_bounded_exact_predicate_budget() {
                break;
            }
        }
        sides
            .into_iter()
            .find(Classification::is_uncertain)
            .expect("the sweep still needs one unresolved half-plane")
    }

    /// Classify incidence with the supporting circle and directed sweep.
    /// A stored endpoint can settle the query when construction certified its
    /// radius. Otherwise the query must decide the radius equation. An unresolved
    /// sign remains a blocker under strict policy.
    pub fn contains_point(&self, point: &Point2) -> crate::ExactCurveResult<bool> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::CircularArc,
            self.contains_point_with_policy(point, &crate::policy::principal_context()),
        )
    }

    /// [`Self::contains_point`] under an explicit predicate policy.
    pub(crate) fn contains_point_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        if self.endpoints_on_stored_circle_are_certified()
            && self.contains_endpoint(point, policy) == Some(true)
        {
            return Classification::Decided(true);
        }
        let radius_delta = point.distance_squared(self.center()) - self.radius_squared();
        match is_zero(&radius_delta, policy) {
            Some(false) => Classification::Decided(false),
            Some(true) => self.contains_sweep_point_with_policy(point, policy),
            None => Classification::Uncertain(crate::UncertaintyReason::RealSign),
        }
    }

    /// Returns conservative structural facts for this arc.
    ///
    /// These facts can schedule future circle/arc exact kernels while leaving
    /// topological decisions to certified predicates and exact sign queries.
    pub fn structural_facts(&self) -> crate::CircularArc2Facts {
        **self
            .retained_facts
            .structural_facts
            .get_or_init(|| Box::new(crate::facts::compute_circular_arc_facts(self)))
    }

    /// Returns a point in the interior of this arc's supported sweep.
    ///
    /// Restrictions with retained angular lineage bisect the sweep on
    /// the root circle. Other arcs use parameter one half in the rational
    /// decomposition. Even a single rational span can put that point
    /// away from the angular bisector. Use [`Self::point_at_sweep_fraction`] when
    /// the exact half angle matters. Unresolved chart or sweep decisions
    /// block the result.
    pub fn representative_point(&self) -> crate::ExactCurveResult<Point2> {
        self.representative_point_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CircularArc,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CircularArc,
                    value,
                )
            })
    }

    /// [`Self::representative_point`] under an explicit predicate policy.
    pub(crate) fn representative_point_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Point2>> {
        crate::policy::resolve_cached_evaluation(
            &self.retained_facts.representative_point,
            policy,
            |attempt| self.compute_representative_point(attempt),
        )
        .map(|classification| classification.map(Clone::clone))
    }

    /// Evaluate the middle sweep fraction for a retained restriction, otherwise the half
    /// parameter of the rational decomposition.
    fn compute_representative_point(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Point2>> {
        let half = (Real::one() / Real::from(2_i8))?;
        if self.retained_facts.parameter_lineage.get().is_some() {
            return self.point_at_sweep_fraction_with_policy(&half, policy);
        }
        match self.rational_bezier_decomposition_raw(policy) {
            Ok(Classification::Decided(decomposition)) => {
                match decomposition.point_at_raw(&half, policy) {
                    Ok(point) => Ok(Classification::Decided(point)),
                    Err(crate::ExactCurveError::Invalid { cause, .. }) => Err(cause),
                    Err(crate::ExactCurveError::Blocked(blocker)) => {
                        Ok(Classification::Uncertain(blocker.reason()))
                    }
                }
            }
            Ok(Classification::Uncertain(reason)) => Ok(Classification::Uncertain(reason)),
            Err(crate::ExactCurveError::Invalid { cause, .. }) => Err(cause),
            Err(crate::ExactCurveError::Blocked(blocker)) => {
                Ok(Classification::Uncertain(blocker.reason()))
            }
        }
    }

    /// A full turn visits its start twice. Reuse a certified sweep kind or
    /// compare endpoints under the active policy. An unresolved comparison
    /// leaves the number of visits unknown.
    pub(crate) fn is_full_turn(&self, policy: &CurveContext) -> Option<bool> {
        self.retained_facts
            .sweep_kind
            .certified()
            .map(|kind| *kind == crate::arc_bezier::ArcSweepKind::FullCircle)
            .or_else(|| points_equal(self.start(), self.end(), policy))
    }

    /// Return the directed fraction of the total angular sweep. Fractions
    /// increase in traversal order from zero to one in either direction.
    /// At a full circle's shared endpoint this returns zero, the first visit.
    /// An off-arc point blocks with [`crate::UncertaintyReason::Boundary`].
    /// Unresolved incidence or angle comparisons also block the result.
    ///
    /// [`Self::rational_bezier_decomposition`] uses separate rational charts.
    pub fn sweep_fraction(&self, point: &Point2) -> crate::ExactCurveResult<Real> {
        self.sweep_fraction_with_policy(point, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CircularArc,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CircularArc,
                    value,
                )
            })
    }

    /// [`Self::sweep_fraction`] under an explicit predicate policy.
    pub(crate) fn sweep_fraction_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        decided!(crate::policy::poll_work(), Ok);
        match self.contains_point_with_policy(point, policy) {
            Classification::Decided(true) => self.sweep_fraction_for_incident_point(point, policy),
            Classification::Decided(false) => Ok(Classification::Uncertain(
                crate::UncertaintyReason::Boundary,
            )),
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Evaluates this arc at a directed-angular sweep fraction.
    ///
    /// Zero returns the stored start point and one returns the stored end point.
    /// Interior fractions follow traversal order in either direction.
    /// On a full circle both endpoints give the same position, so applying
    /// [`Self::sweep_fraction`] there recovers zero even for input one.
    /// A fraction outside `[0, 1]` is invalid. Undecided bounds, an
    /// unresolved sweep or work denial block evaluation. Denied work also
    /// blocks previously cached points.
    pub fn point_at_sweep_fraction(&self, fraction: &Real) -> crate::ExactCurveResult<Point2> {
        self.point_at_sweep_fraction_with_policy(fraction, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CircularArc,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CircularArc,
                    value,
                )
            })
    }

    /// [`Self::point_at_sweep_fraction`] under an explicit predicate policy.
    pub(crate) fn point_at_sweep_fraction_with_policy(
        &self,
        fraction: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Point2>> {
        decided!(crate::policy::poll_work(), Ok);
        match in_closed_unit_interval(fraction, policy) {
            Some(true) => {}
            Some(false) => return Err(CurveError::InvalidCurveParameter),
            None => {
                return Ok(Classification::Uncertain(
                    crate::UncertaintyReason::Ordering,
                ));
            }
        }
        match compare_reals(fraction, &Real::zero(), policy) {
            Some(Ordering::Equal) => return Ok(Classification::Decided(self.start().clone())),
            Some(_) => {}
            None => {
                return Ok(Classification::Uncertain(
                    crate::UncertaintyReason::Ordering,
                ));
            }
        }
        match compare_reals(fraction, &Real::one(), policy) {
            Some(Ordering::Equal) => return Ok(Classification::Decided(self.end().clone())),
            Some(_) => {}
            None => {
                return Ok(Classification::Uncertain(
                    crate::UncertaintyReason::Ordering,
                ));
            }
        }
        if let Some(point) = self.retained_parameter_witness(fraction) {
            return Ok(Classification::Decided(point));
        }

        let sweep_angle = decided!(self.retained_directed_sweep_angle(policy)?, Ok);
        let (radial, traversal_angle) =
            if let Some(lineage) = self.retained_facts.parameter_lineage.get() {
                let root_width = lineage.root_range.end() - lineage.root_range.start();
                let root_fraction = lineage.root_range.start() + &(root_width * fraction);
                (
                    lineage.root_start.delta_from(self.center()),
                    &lineage.root_sweep_angle * root_fraction,
                )
            } else {
                (
                    self.start().delta_from(self.center()),
                    sweep_angle * fraction,
                )
            };
        let signed_angle = if self.is_clockwise() {
            -traversal_angle
        } else {
            traversal_angle
        };
        let cosine = signed_angle.clone().cos();
        let sine = signed_angle.sin();
        Ok(Classification::Decided(Point2::new(
            self.center().x() + (&radial.0 * &cosine) - (&radial.1 * &sine),
            self.center().y() + (&radial.0 * sine) + (&radial.1 * cosine),
        )))
    }

    /// Splits this arc at a strict interior directed-angular sweep fraction.
    ///
    /// Unlike splitting through the arc's rational-Bézier public parameter,
    /// this operation retains the original angular lineage. Nested splits
    /// therefore evaluate their endpoints from the root circle and do not
    /// accumulate algebraically equivalent rational-projection expressions.
    pub fn split_at_sweep_fraction(
        &self,
        fraction: &Real,
    ) -> crate::ExactCurveResult<(Self, Self)> {
        self.split_at_sweep_fraction_with_policy(fraction, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::CircularArc,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::CircularArc,
                    value,
                )
            })
    }

    /// [`Self::split_at_sweep_fraction`] under an explicit predicate policy.
    pub(crate) fn split_at_sweep_fraction_with_policy(
        &self,
        fraction: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(Self, Self)>> {
        let middle = decided!(
            self.point_at_sweep_fraction_with_policy(fraction, policy)?,
            Ok
        );
        self.split_at_retained_sweep_point_with_policy(fraction, middle, policy)
    }

    /// Splits this arc through an exact point with a retained sweep fraction.
    ///
    /// `point` must be retained exact contact evidence already certified on
    /// this arc at `fraction`. This method validates the strict fraction but
    /// deliberately does not re-solve point incidence: doing so would discard
    /// the caller's contact certificate and reconstruct the same image through
    /// trigonometric predicates. The retained point becomes the shared
    /// endpoint while the source arc's angular lineage is preserved.
    pub fn split_at_retained_sweep_point(
        &self,
        fraction: &Real,
        point: Point2,
    ) -> crate::ExactCurveResult<(Self, Self)> {
        self.split_at_retained_sweep_point_with_policy(
            fraction,
            point,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid(
                crate::CurveOperation2::Subdivision,
                crate::CurveFamily2::CircularArc,
                cause,
            )
        })
        .and_then(|value| {
            crate::ExactCurveError::decided_for(
                crate::CurveOperation2::Subdivision,
                crate::CurveFamily2::CircularArc,
                value,
            )
        })
    }

    /// [`Self::split_at_retained_sweep_point`] under an explicit predicate policy.
    pub(crate) fn split_at_retained_sweep_point_with_policy(
        &self,
        fraction: &Real,
        point: Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(Self, Self)>> {
        decided!(crate::policy::poll_work(), Ok);
        match compare_reals(fraction, &Real::zero(), policy) {
            Some(Ordering::Greater) => {}
            Some(_) => return Err(CurveError::InvalidCurveParameter),
            None => {
                return Ok(Classification::Uncertain(
                    crate::UncertaintyReason::Ordering,
                ));
            }
        }
        match compare_reals(fraction, &Real::one(), policy) {
            Some(Ordering::Less) => {}
            Some(_) => return Err(CurveError::InvalidCurveParameter),
            None => {
                return Ok(Classification::Uncertain(
                    crate::UncertaintyReason::Ordering,
                ));
            }
        }
        let first_range = ParamRange::new(Real::zero(), fraction.clone());
        let second_range = ParamRange::new(fraction.clone(), Real::one());
        let first = decided!(
            self.fragment_between_sweep_range(
                self.start().clone(),
                point.clone(),
                &first_range,
                policy,
            )?,
            Ok
        );
        let second = decided!(
            self.fragment_between_sweep_range(point, self.end().clone(), &second_range, policy,)?,
            Ok
        );
        Ok(Classification::Decided((first, second)))
    }

    /// Returns the exact piecewise-rational public parameter at a directed
    /// angular sweep fraction.
    ///
    /// This is the parameter-space inverse needed when an angularly
    /// parameterized owner splits a native circular arc. The angular point is
    /// constructed exactly, then replayed through the retained rational
    /// quadratic decomposition's certified point-parameter solvers.
    pub fn parameter_at_sweep_fraction(&self, fraction: &Real) -> crate::ExactCurveResult<Real> {
        self.parameter_at_sweep_fraction_with_policy(fraction, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CircularArc,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CircularArc,
                    value,
                )
            })
    }

    /// [`Self::parameter_at_sweep_fraction`] under an explicit predicate policy.
    pub(crate) fn parameter_at_sweep_fraction_with_policy(
        &self,
        fraction: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        decided!(crate::policy::poll_work(), Ok);
        match compare_reals(fraction, &Real::zero(), policy) {
            Some(Ordering::Equal) => return Ok(Classification::Decided(Real::zero())),
            Some(Ordering::Greater) => {}
            Some(Ordering::Less) => return Err(CurveError::InvalidCurveParameter),
            None => {
                return Ok(Classification::Uncertain(
                    crate::UncertaintyReason::Ordering,
                ));
            }
        }
        match compare_reals(fraction, &Real::one(), policy) {
            Some(Ordering::Equal) => return Ok(Classification::Decided(Real::one())),
            Some(Ordering::Less) => {}
            Some(Ordering::Greater) => return Err(CurveError::InvalidCurveParameter),
            None => {
                return Ok(Classification::Uncertain(
                    crate::UncertaintyReason::Ordering,
                ));
            }
        }
        let point = decided!(
            self.point_at_sweep_fraction_with_policy(fraction, policy)?,
            Ok
        );
        self.parameter_at_incident_point(&point, policy)
    }

    /// Projects a point already certified on this sweep into its rational
    /// chart. Reuses Cartesian incidence without an angle/evaluation round trip.
    /// A full circle's shared endpoint belongs to the start of the traversal.
    pub(crate) fn parameter_at_incident_point(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        if point == self.start() {
            return Ok(Classification::Decided(Real::zero()));
        }
        if point == self.end() {
            return Ok(Classification::Decided(Real::one()));
        }
        let decomposition = match self.rational_bezier_decomposition_raw(policy) {
            Ok(Classification::Decided(decomposition)) => decomposition,
            Ok(Classification::Uncertain(reason)) => {
                return Ok(Classification::Uncertain(reason));
            }
            Err(crate::ExactCurveError::Invalid { cause, .. }) => return Err(cause),
            Err(crate::ExactCurveError::Blocked(blocker)) => {
                return Ok(Classification::Uncertain(blocker.reason()));
            }
        };
        for span in decomposition.spans() {
            let (start, end) = span.parameter_range();
            let width = end - start;
            let start_radial = span.curve().start().delta_from(self.center());
            let end_radial = span.curve().end().delta_from(self.center());
            let point_radial = point.delta_from(self.center());
            let radius_squared =
                &start_radial.0 * &start_radial.0 + &start_radial.1 * &start_radial.1;
            let start_point_dot =
                &start_radial.0 * &point_radial.0 + &start_radial.1 * &point_radial.1;
            let start_point_cross =
                &start_radial.0 * &point_radial.1 - &start_radial.1 * &point_radial.0;
            let start_end_dot = &start_radial.0 * &end_radial.0 + &start_radial.1 * &end_radial.1;
            let start_end_cross = &start_radial.0 * &end_radial.1 - &start_radial.1 * &end_radial.0;
            let denominator = (&radius_squared + start_point_dot) * start_end_cross;
            match crate::classify::is_zero(&denominator, policy) {
                Some(true) => continue, // The point is at this chart's projective pole.
                Some(false) => {}
                None => {
                    return Ok(Classification::Uncertain(
                        crate::UncertaintyReason::RealSign,
                    ));
                }
            }
            let local = (start_point_cross * (&radius_squared + start_end_dot) / denominator)?;
            // Chart parameters are rational coordinates, not angular fractions.
            // Test the projected point in each chart's own finite domain.
            match (
                compare_reals(&Real::zero(), &local, policy),
                compare_reals(&local, &Real::one(), policy),
            ) {
                (
                    Some(Ordering::Less | Ordering::Equal),
                    Some(Ordering::Less | Ordering::Equal),
                ) => {
                    return Ok(Classification::Decided(start + &(width * local)));
                }
                (Some(_), Some(_)) => {}
                _ => {
                    return Ok(Classification::Uncertain(
                        crate::UncertaintyReason::Ordering,
                    ));
                }
            }
        }
        Ok(Classification::Uncertain(
            crate::UncertaintyReason::Boundary,
        ))
    }

    /// Returns the exact positive angular sweep in traversal order.
    ///
    /// Counterclockwise and clockwise arcs both report a positive magnitude;
    /// orientation remains available through [`CircularArc2::is_clockwise`].
    /// Semicircles report `pi` and full circles report `tau`. The result is retained with the arc and is
    /// the angular measure used by [`CircularArc2::sweep_fraction`].
    #[inline(always)]
    pub fn directed_sweep_angle(&self) -> crate::ExactCurveResult<&Real> {
        self.directed_sweep_angle_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CircularArc,
                    cause,
                )
            })
            .and_then(|outcome| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CircularArc,
                    outcome.into_value(),
                )
            })
    }

    /// [`Self::directed_sweep_angle`] under an explicit predicate policy.
    pub(crate) fn directed_sweep_angle_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<&Real>>> {
        resolve_certified_operation(policy, |attempt| {
            self.retained_directed_sweep_angle(attempt)
        })
    }

    /// Clone the cached traversal angle for a caller participating in the current policy
    /// evaluation.
    pub(crate) fn directed_sweep_angle_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        self.retained_directed_sweep_angle(policy)
            .map(|classification| classification.map(Clone::clone))
    }

    /// Borrow the angle from the policy-aware cache, computing it on demand.
    #[inline]
    fn retained_directed_sweep_angle(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<&Real>> {
        crate::policy::resolve_cached_evaluation(
            &self.retained_facts.directed_sweep_angle,
            policy,
            |attempt| self.compute_directed_sweep_angle(attempt),
        )
    }

    /// Look up an incident point previously associated with the same angular parameter
    /// representation.
    fn retained_parameter_witness(&self, parameter: &Real) -> Option<Point2> {
        let witnesses = self.retained_facts.parameter_witnesses.get()?;
        witnesses
            .lock()
            .expect("arc parameter witness cache mutex poisoned")
            .iter()
            .find(|witness| witness.parameter == *parameter)
            .map(|witness| witness.point.clone())
    }

    /// Remember the first incident point for a sweep fraction so evaluation can reuse its
    /// exact coordinates.
    fn retain_parameter_witness(&self, parameter: &Real, point: &Point2) {
        let witnesses = self
            .retained_facts
            .parameter_witnesses
            .get_or_init(|| Box::new(Mutex::new(Vec::new())));
        let mut witnesses = witnesses
            .lock()
            .expect("arc parameter witness cache mutex poisoned");
        if witnesses
            .iter()
            .any(|witness| witness.parameter == *parameter)
        {
            return;
        }
        witnesses.push(CircularArcParameterWitness2 {
            parameter: parameter.clone(),
            point: point.clone(),
        });
    }

    /// Half and full turns have known magnitudes once the sweep class is decided.
    /// For other arcs the endpoint radii determine the positive traversal angle.
    fn compute_directed_sweep_angle(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        let sweep_kind = match crate::arc_bezier::classify_sweep_with_policy(self, policy) {
            Ok(Classification::Decided(kind)) => kind,
            Ok(Classification::Uncertain(reason)) => {
                return Ok(Classification::Uncertain(reason));
            }
            Err(crate::ExactCurveError::Invalid { cause, .. }) => return Err(cause),
            Err(crate::ExactCurveError::Blocked(blocker)) => {
                return Ok(Classification::Uncertain(blocker.reason()));
            }
        };
        use crate::arc_bezier::ArcSweepKind;
        match sweep_kind {
            ArcSweepKind::Semicircle => Ok(Classification::Decided(Real::pi())),
            ArcSweepKind::FullCircle => Ok(Classification::Decided(Real::tau())),
            ArcSweepKind::Minor | ArcSweepKind::Major => {
                directed_radial_angle(self, self.end(), policy)
            }
        }
    }

    /// Restrict to supplied incident endpoints on a parent sweep interval, composing its
    /// parameter range with the root lineage. Seed certified sweep facts only when the
    /// source angle was certified. Only publish restrictions to the
    /// parent cache when construction used neither a preview nor a terminal.
    /// Otherwise a later strict read could bypass the source angle check.
    pub(crate) fn fragment_between_sweep_range(
        &self,
        start: Point2,
        end: Point2,
        source_range: &ParamRange,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        decided!(crate::policy::poll_work(), Ok);
        if let Some(fragment) = self.retained_fragment(source_range, &start, &end) {
            return Ok(Classification::Decided(fragment));
        }
        let source_sweep = match self.retained_directed_sweep_angle(policy)? {
            Classification::Decided(angle) => angle.clone(),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let source_sweep_is_certified = self
            .retained_facts
            .directed_sweep_angle
            .certified()
            .is_some();
        let (root_start, root_sweep_angle, parent_root_range) =
            if let Some(lineage) = self.retained_facts.parameter_lineage.get() {
                (
                    lineage.root_start.clone(),
                    lineage.root_sweep_angle.clone(),
                    lineage.root_range.clone(),
                )
            } else {
                (
                    self.start().clone(),
                    source_sweep,
                    ParamRange::new(Real::zero(), Real::one()),
                )
            };
        let parent_root_width = parent_root_range.end() - parent_root_range.start();
        let root_range = ParamRange::new(
            parent_root_range.start() + &(&parent_root_width * source_range.start()),
            parent_root_range.start() + &(&parent_root_width * source_range.end()),
        );
        let fragment_sweep = &root_sweep_angle * (root_range.end() - root_range.start());
        let fragment = Self::new_with_certified_radius(
            start.clone(),
            end.clone(),
            self.center().clone(),
            self.radius_squared(),
            self.is_clockwise(),
            None,
        )?
        .with_retained_circular_conic(self.retained_circular_conic().cloned());
        let _ =
            fragment
                .retained_facts
                .parameter_lineage
                .set(Box::new(CircularArcParameterLineage2 {
                    root_start,
                    root_sweep_angle,
                    root_range,
                }));
        let reusable =
            source_sweep_is_certified && policy.retained_object_policy() == CurveContext::STRICT;
        if reusable {
            fragment
                .retained_facts
                .directed_sweep_angle
                .seed_certified(fragment_sweep.clone());
            if let Some(kind) =
                sweep_kind_from_directed_angle(&fragment_sweep, &policy.strict_counterpart())
            {
                fragment.retained_facts.sweep_kind.seed_certified(kind);
            }
        }
        decided!(crate::policy::poll_work(), Ok);
        if reusable {
            self.retain_fragment(source_range, &start, &end, &fragment);
        }
        Ok(Classification::Decided(fragment))
    }

    /// Look up a previous restriction by parent sweep interval and both selected points.
    fn retained_fragment(
        &self,
        source_range: &ParamRange,
        start: &Point2,
        end: &Point2,
    ) -> Option<Self> {
        let fragments = self.retained_facts.fragments.get()?;
        fragments
            .lock()
            .expect("arc fragment cache mutex poisoned")
            .iter()
            .find(|witness| {
                witness.source_range == *source_range
                    && witness.start == *start
                    && witness.end == *end
            })
            .map(|witness| witness.fragment.clone())
    }

    /// Cache a restriction for reuse, evicting the oldest entry when the per-arc limit is
    /// reached.
    fn retain_fragment(
        &self,
        source_range: &ParamRange,
        start: &Point2,
        end: &Point2,
        fragment: &Self,
    ) {
        let fragments = self
            .retained_facts
            .fragments
            .get_or_init(|| Box::new(Mutex::new(Vec::new())));
        let mut fragments = fragments.lock().expect("arc fragment cache mutex poisoned");
        if fragments.len() == MAX_RETAINED_ARC_FRAGMENTS {
            fragments.remove(0);
        }
        fragments.push(CircularArcFragmentWitness2 {
            source_range: source_range.clone(),
            start: start.clone(),
            end: end.clone(),
            fragment: fragment.clone(),
        });
    }

    /// For a known incident point, divide its traversal angle by the total sweep and
    /// retain the pair on certified construction. A full circle's shared endpoint maps to
    /// zero.
    pub(crate) fn sweep_fraction_for_incident_point(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        decided!(crate::policy::poll_work(), Ok);
        match points_equal(point, self.start(), policy) {
            Some(true) => return Ok(Classification::Decided(Real::zero())),
            Some(false) => {}
            None => {
                return Ok(Classification::Uncertain(
                    crate::UncertaintyReason::RealSign,
                ));
            }
        }
        match points_equal(point, self.end(), policy) {
            Some(true) => return Ok(Classification::Decided(Real::one())),
            Some(false) => {}
            None => {
                return Ok(Classification::Uncertain(
                    crate::UncertaintyReason::RealSign,
                ));
            }
        }

        let point_angle = decided!(directed_radial_angle(self, point, policy)?, Ok);
        let total_angle = match self.retained_directed_sweep_angle(policy)? {
            Classification::Decided(angle) => angle.clone(),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let parameter = (point_angle / total_angle).map_err(CurveError::from)?;
        decided!(crate::policy::poll_work(), Ok);
        // This cache has no receipt. A preview or terminal incidence
        // must never become the point used by a later certified query.
        if policy.retained_object_policy() == CurveContext::STRICT {
            self.retain_parameter_witness(&parameter, point);
        }
        Ok(Classification::Decided(parameter))
    }

    /// Exchange the endpoints and toggle clockwise traversal along the same arc.
    /// A certified sweep class or positive angular magnitude applies in either
    /// direction. Rational charts and local parameters follow the new traversal.
    /// A refused facts owner returns [`CurveError::StorageUnavailable`]
    /// without changing the source. Flip the retained CAD bulge view
    /// without negating its scalar. Cloning symbolic definitions may allocate.
    pub fn reversed(&self) -> CurveResult<Self> {
        let reversed = Self::from_geometry(
            self.end().clone(),
            self.start().clone(),
            self.center().clone(),
            self.radius_squared(),
            self.endpoints_on_stored_circle_are_certified(),
            !self.is_clockwise(),
            self.bulge().map(|bulge| -bulge),
        )?
        .with_retained_circular_conic(self.retained_circular_conic().cloned());
        if let Some(&kind) = self.retained_facts.sweep_kind.certified() {
            reversed.retained_facts.sweep_kind.seed_certified(kind);
        }
        if let Some(angle) = self.retained_facts.directed_sweep_angle.certified() {
            reversed
                .retained_facts
                .directed_sweep_angle
                .seed_certified(angle.clone());
        }
        Ok(reversed)
    }
}

/// A native line or circular-arc segment.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum Segment2 {
    /// Straight line segment.
    Line(
        /// Directed chord, including any retained support and offset history.
        LineSeg2,
    ),
    /// Circular arc segment.
    Arc(
        /// Selected circular sweep and its construction witnesses.
        CircularArc2,
    ),
}

impl Segment2 {
    /// Returns the segment primitive family without computing structural facts.
    pub const fn kind(&self) -> crate::SegmentKind {
        match self {
            Self::Line(_) => crate::SegmentKind::Line,
            Self::Arc(_) => crate::SegmentKind::Arc,
        }
    }

    /// Constructs a native segment from a bulge value.
    ///
    /// Zero bulge maps to a line. Nonzero bulge maps to a circular arc.
    /// If structural facts leave the choice open, try the strict predicate.
    /// An unresolved choice returns [`CurveError::AmbiguousBulge`].
    pub fn from_bulge(start: Point2, end: Point2, bulge: Real) -> CurveResult<Self> {
        match is_zero(&bulge, &CurveContext::STRICT) {
            Some(true) => LineSeg2::try_new(start, end).map(Self::Line),
            Some(false) => CircularArc2::from_bulge(start, end, bulge).map(Self::Arc),
            None => Err(CurveError::AmbiguousBulge),
        }
    }

    /// Returns the segment start point.
    pub fn start(&self) -> &Point2 {
        match self {
            Self::Line(line) => line.start(),
            Self::Arc(arc) => arc.start(),
        }
    }

    /// Returns the segment end point.
    pub fn end(&self) -> &Point2 {
        match self {
            Self::Line(line) => line.end(),
            Self::Arc(arc) => arc.end(),
        }
    }

    /// Classifies whether a point lies on this finite segment.
    pub fn contains_point(&self, point: &Point2) -> crate::ExactCurveResult<bool> {
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Classification,
            self.contains_point_with_policy(point, &crate::policy::principal_context()),
        )
    }

    /// [`Self::contains_point`] under an explicit predicate policy.
    pub(crate) fn contains_point_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        match self {
            Self::Line(line) => line.contains_point_with_policy(point, policy),
            Self::Arc(arc) => arc.contains_point_with_policy(point, policy),
        }
    }

    /// Returns conservative structural facts for this native segment.
    pub fn structural_facts(&self) -> crate::Segment2Facts {
        crate::facts::segment_facts(self)
    }

    /// Evaluate [`Self::point_at`] at one half. This chooses a chart
    /// parameter on an arc and need not bisect its angular sweep.
    pub fn representative_point(&self) -> crate::ExactCurveResult<Point2> {
        self.representative_point_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Evaluation,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Evaluation, value)
            })
    }

    /// [`Self::representative_point`] under an explicit predicate policy.
    pub(crate) fn representative_point_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Point2>> {
        let half = (Real::one() / Real::from(2_i8))?;
        self.point_at_with_policy(&half, policy)
    }

    /// Evaluate a line affinely or an arc in its piecewise rational
    /// Bézier charts. To use an angular fraction, call
    /// [`CircularArc2::point_at_sweep_fraction`] on the arc.
    /// Parameters outside `[0, 1]` are invalid. Undecided bounds or
    /// an unresolved chart selection block evaluation.
    pub fn point_at(&self, parameter: &Real) -> crate::ExactCurveResult<Point2> {
        self.point_at_with_policy(parameter, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Evaluation,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Evaluation, value)
            })
    }

    /// [`Self::point_at`] under an explicit predicate policy.
    pub(crate) fn point_at_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Point2>> {
        match in_closed_unit_interval(parameter, policy) {
            Some(true) => {}
            Some(false) => return Err(CurveError::InvalidCurveParameter),
            None => {
                return Ok(Classification::Uncertain(
                    crate::UncertaintyReason::Ordering,
                ));
            }
        }
        match self {
            Self::Line(line) => line
                .point_at(parameter.clone())
                .map(Classification::Decided),
            Self::Arc(arc) => match arc.rational_bezier_decomposition_raw(policy) {
                Ok(Classification::Uncertain(reason)) => Ok(Classification::Uncertain(reason)),
                Ok(Classification::Decided(decomposition)) => {
                    match decomposition.point_at_raw(parameter, policy) {
                        Ok(point) => Ok(Classification::Decided(point)),
                        Err(crate::ExactCurveError::Invalid { cause, .. }) => Err(cause),
                        Err(crate::ExactCurveError::Blocked(blocker)) => {
                            Ok(Classification::Uncertain(blocker.reason()))
                        }
                    }
                }
                Err(crate::ExactCurveError::Invalid { cause, .. }) => Err(cause),
                Err(crate::ExactCurveError::Blocked(blocker)) => {
                    Ok(Classification::Uncertain(blocker.reason()))
                }
            },
        }
    }

    /// Structural equality against the opposite traversal, without creating
    /// a fresh arc cache for a comparison. Include the directed bulge
    /// just as in [`CircularArc2`] equality.
    pub(crate) fn is_reverse_of(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Line(a), Self::Line(b)) => a == &b.reversed(),
            (Self::Arc(a), Self::Arc(b)) => {
                a.start() == b.end()
                    && a.end() == b.start()
                    && a.center() == b.center()
                    && a.radius_squared_ref() == b.radius_squared_ref()
                    && a.is_clockwise() != b.is_clockwise()
                    && a.bulge() == b.bulge().map(|value| -value)
            }
            _ => false,
        }
    }

    /// Reverse a line by sharing its evidence or an arc by building
    /// directed facts. Propagate a refused arc allocation.
    pub fn reversed(&self) -> CurveResult<Self> {
        match self {
            Self::Line(line) => Ok(Self::Line(line.reversed())),
            Self::Arc(arc) => arc.reversed().map(Self::Arc),
        }
    }
}

/// Parameter recovery before clipping a collinear point to the finite segment.
#[allow(clippy::large_enum_variant)]
enum ParameterOnLine {
    /// Projection onto an axis supplied a parameter.
    Decided(
        /// Affine parameter on the infinite line, before finite interval clipping.
        Real,
    ),
    /// The axis choice or division could not be justified.
    Uncertain(
        /// Cause passed to the consuming incidence predicate.
        crate::UncertaintyReason,
    ),
}

/// Project a known collinear point onto a usable coordinate to recover its affine
/// parameter. Coordinate choice or division can remain unresolved.
fn parameter_on_line(line: &LineSeg2, point: &Point2, policy: &CurveContext) -> ParameterOnLine {
    let (dx, dy) = line.delta();
    let delta = point.delta_from(line.start());

    match is_zero(&dx, policy) {
        Some(false) => match delta.0 / dx {
            Ok(t) => ParameterOnLine::Decided(t),
            Err(_) => ParameterOnLine::Uncertain(crate::UncertaintyReason::RealSign),
        },
        Some(true) => match delta.1 / dy {
            Ok(t) => ParameterOnLine::Decided(t),
            Err(_) => ParameterOnLine::Uncertain(crate::UncertaintyReason::RealSign),
        },
        None => match is_zero(&dy, policy) {
            Some(false) => match delta.1 / dy {
                Ok(t) => ParameterOnLine::Decided(t),
                Err(_) => ParameterOnLine::Uncertain(crate::UncertaintyReason::RealSign),
            },
            Some(true) => ParameterOnLine::Uncertain(crate::UncertaintyReason::RealSign),
            None => ParameterOnLine::Uncertain(crate::UncertaintyReason::RealSign),
        },
    }
}

/// Choose clockwise traversal for a negative bulge. A zero or undecided sign gives an
/// ambiguous bulge error.
fn clockwise_from_bulge(bulge: &Real) -> CurveResult<bool> {
    if let Some(sign) = bulge.structural_facts().sign {
        return match sign {
            RealSign::Negative => Ok(true),
            RealSign::Positive => Ok(false),
            RealSign::Zero => Err(CurveError::AmbiguousBulge),
        };
    }

    // Bulge sign chooses the arc sweep orientation, so route it through the
    // shared predicate policy used by the rest of curve topology.
    match crate::classify::real_sign(bulge, &CurveContext::STRICT) {
        Some(RealSign::Negative) => Ok(true),
        Some(RealSign::Positive) => Ok(false),
        Some(RealSign::Zero) => Err(CurveError::AmbiguousBulge),
        None => Err(CurveError::AmbiguousBulge),
    }
}

/// Borrow the two selected axis coordinates in nondecreasing order when the policy can
/// compare them.
fn ordered_line_endpoints<'a>(
    line: &'a LineSeg2,
    use_x: bool,
    policy: &CurveContext,
) -> Option<(&'a Real, &'a Real)> {
    let (start, end) = if use_x {
        (line.start().x(), line.end().x())
    } else {
        (line.start().y(), line.end().y())
    };
    match compare_reals(start, end, policy)? {
        Ordering::Less | Ordering::Equal => Some((start, end)),
        Ordering::Greater => Some((end, start)),
    }
}

/// Prove coincidence from represented coordinates, then try the squared
/// distance under the caller's policy. An unresolved distance returns `None`.
pub(crate) fn points_equal(left: &Point2, right: &Point2, policy: &CurveContext) -> Option<bool> {
    if left == right {
        return Some(true);
    }
    crate::classify::is_zero(&left.distance_squared(right), policy)
}

/// Compute the angle from the start radius in traversal order using the signs of the cross
/// and dot products. Two zero products give an invalid parameter.
fn directed_radial_angle(
    arc: &CircularArc2,
    point: &Point2,
    policy: &CurveContext,
) -> CurveResult<Classification<Real>> {
    let start = arc.start().delta_from(arc.center());
    let radial = point.delta_from(arc.center());
    let cross = (&start.0 * &radial.1) - (&start.1 * &radial.0);
    let directed_cross = if arc.is_clockwise() { -cross } else { cross };
    let dot = (&start.0 * &radial.0) + (&start.1 * &radial.1);
    let Some(cross_sign) = crate::classify::real_sign(&directed_cross, policy) else {
        return Ok(Classification::Uncertain(
            crate::UncertaintyReason::RealSign,
        ));
    };
    let Some(dot_sign) = crate::classify::real_sign(&dot, policy) else {
        return Ok(Classification::Uncertain(
            crate::UncertaintyReason::RealSign,
        ));
    };
    let angle = match (cross_sign, dot_sign) {
        (RealSign::Zero, RealSign::Positive) => Real::zero(),
        (RealSign::Zero, RealSign::Negative) => Real::pi(),
        (RealSign::Zero, RealSign::Zero) => {
            return Err(CurveError::InvalidCurveParameter);
        }
        (RealSign::Positive, RealSign::Zero) => (Real::pi() / Real::from(2_i8))?,
        (RealSign::Negative, RealSign::Zero) => (Real::from(3_i8) * Real::pi() / Real::from(2_i8))?,
        (cross_sign, RealSign::Positive) => {
            let base = (directed_cross / dot)?.atan()?;
            if cross_sign == RealSign::Positive {
                base
            } else {
                base + Real::tau()
            }
        }
        (_, RealSign::Negative) => (directed_cross / dot)?.atan()? + Real::pi(),
    };
    Ok(Classification::Decided(angle))
}

/// Classify a nonnegative angular extent relative to half and full turns. An extent above
/// one turn or an undecided comparison gives no classification.
fn sweep_kind_from_directed_angle(
    angle: &Real,
    policy: &CurveContext,
) -> Option<crate::arc_bezier::ArcSweepKind> {
    match compare_reals(angle, &Real::tau(), policy)? {
        Ordering::Equal => return Some(crate::arc_bezier::ArcSweepKind::FullCircle),
        Ordering::Greater => return None,
        Ordering::Less => {}
    }
    Some(match compare_reals(angle, &Real::pi(), policy)? {
        Ordering::Less => crate::arc_bezier::ArcSweepKind::Minor,
        Ordering::Equal => crate::arc_bezier::ArcSweepKind::Semicircle,
        Ordering::Greater => crate::arc_bezier::ArcSweepKind::Major,
    })
}

/// Regression coverage for directed supports, selected angular intervals and their retained proofs.
#[cfg(test)]
mod policy_cache_tests {
    use super::*;

    /// Lift two small integers into an exact Cartesian fixture point.
    fn point(x: i8, y: i8) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

    /// Three translations, including a reversal and a zero step,
    /// accumulate two distances in the source frame. Check dispatch
    /// independently of rational cache hits on the individual operands.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn line_offset_frame_dispatch() {
        use hyperreal::dispatch_trace;
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            for _ in 0..2 {
                let source = LineSeg2::try_new(point(0, 0), point(6, 0)).unwrap();
                let result = crate::evaluate_under(policy, || {
                    dispatch_trace::reset();
                    let chain = dispatch_trace::with_recording(|| {
                        let start = source.offset_left(3.into()).unwrap();
                        let back = start.reversed().offset_left(Real::zero()).unwrap();
                        let next = back.offset_left(2.into()).unwrap();
                        let last = next.reversed().offset_left((-1).into()).unwrap();
                        (next, last)
                    });
                    let trace = dispatch_trace::take_trace();
                    assert_eq!(trace.path_count("real", "add", "same-symbolic-basis"), 13);
                    // Three exact admissions each avoid both coordinate subtractions.
                    assert_eq!(trace.path_count("real", "sub", "same-symbolic-basis"), 7);
                    assert_eq!(
                        trace.path_count(
                            "hypercurve",
                            "line-endpoint-admission",
                            "distinct-rational"
                        ),
                        3
                    );
                    assert_eq!(
                        trace.path_count(
                            "hyperlimit",
                            "resolve_real_sign_direct",
                            "structural-real-facts"
                        ),
                        3
                    );
                    chain
                })
                .certified()
                .unwrap();
                assert_eq!(result.0.start(), &point(6, 1));
                assert_eq!(result.1, source);
            }
        }
    }

    /// A zero step on a cold source creates its supporting chord exactly
    /// once. Restrictions of the result can reuse the source allocation.
    #[test]
    fn cold_zero_offset_shares_chord() {
        let line = LineSeg2::try_new(point(0, 0), point(8, 0)).unwrap();
        assert!(line.support.get().is_none());
        let zero = line.offset_left(Real::zero()).unwrap();
        assert!(Arc::ptr_eq(
            line.support.get().unwrap(),
            zero.support
                .get()
                .expect("a zero offset preserves the source chord")
        ));
    }

    /// The first displacement fixes a left normal. A reversed trim can
    /// later acquire its own chord in the opposite direction. Its trim
    /// direction and displacement direction must then evolve independently.
    #[test]
    fn offset_history_after_reversed_restriction() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let line = LineSeg2::try_new(point(0, 0), point(8, 0)).unwrap();
            let parallel = line.offset_left(3.into()).unwrap();
            let cut = parallel
                .fragment_between_with_certified_direction(point(6, 3), point(2, 3), true)
                .unwrap();
            let other = cut.reversed();
            assert!(Arc::ptr_eq(
                cut.offset_provenance.as_ref().unwrap(),
                other.offset_provenance.as_ref().unwrap()
            ));
            for (edge, y, dx) in [(&cut, 1, -4), (&other, 5, 4)] {
                let step = || edge.offset_left(2.into());
                assert!(matches!(
                    storage::interrupt_owner::<LineOffsetProvenance2, _>(0, None, step),
                    Err(CurveError::StorageUnavailable)
                ));
                let moved = step().unwrap();
                assert_eq!(moved.start().y(), &Real::from(y));
                assert_eq!(moved.end().y(), &Real::from(y));
                assert_eq!(moved.delta(), (Real::from(dx), Real::zero()));
                let expected = line.offset_left(y.into()).unwrap();
                assert_eq!(
                    moved.retained_offset_relation(&expected, &policy),
                    Some(RetainedLineRelation2::Coincident)
                );
                assert_eq!(
                    moved.retained_offset_relation(&parallel, &policy),
                    Some(RetainedLineRelation2::ParallelDistinct)
                );
                let back = moved.reversed().offset_left(2.into()).unwrap();
                assert_eq!(
                    back.retained_offset_relation(&parallel, &policy),
                    Some(RetainedLineRelation2::Coincident)
                );
                assert_eq!(back.start(), edge.end());
                assert_eq!(back.end(), edge.start());
            }
        }
    }

    /// Refusal before the first trim must leave the source cache retryable.
    /// Neither a changed orientation nor a mapped support may lose its owner.
    #[test]
    fn line_chord_owner_retry() {
        let line = LineSeg2::try_new(point(0, 0), point(8, 0)).unwrap();
        let trim = || line.fragment_support();
        assert!(matches!(
            storage::interrupt_owner::<LineSupport2, _>(0, None, trim),
            Err(CurveError::StorageUnavailable)
        ));
        assert!(line.support.get().is_none());
        let cut = line
            .fragment_between_after_distinct_endpoints(point(2, 0), point(6, 0), trim().unwrap())
            .reversed();
        let step = || cut.offset_left(3.into());
        assert!(matches!(
            storage::interrupt_owner::<LineSupport2, _>(0, None, step),
            Err(CurveError::StorageUnavailable)
        ));
        assert_eq!(step().unwrap().start(), &point(6, -3));
        for skip in 0..2 {
            assert_eq!(
                Point2::refuse_storage(skip, step),
                Err(CurveError::StorageUnavailable)
            );
        }
        let translation = crate::Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            0.into(),
            1.into(),
        )
        .unwrap();
        let transform = || cut.transform_similarity(&translation);
        for skip in 0..4 {
            assert_eq!(
                Point2::refuse_storage(skip, transform),
                Err(CurveError::StorageUnavailable)
            );
        }
        assert!(matches!(
            storage::interrupt_owner::<LineSupport2, _>(0, None, transform),
            Err(CurveError::StorageUnavailable)
        ));
        let mapped = transform().unwrap();
        assert_eq!(mapped.start(), &point(6, 1));
        assert_eq!(
            mapped.directed_support_delta(),
            (Real::from(-8), Real::zero())
        );
    }

    /// A cold construction and a reversal of a certified sweep both need
    /// a facts owner. A refused later reversal cannot publish a partial link.
    #[test]
    fn arc_owner_link_retry() {
        let build = || CircularArc2::try_from_center(point(1, 0), point(0, 1), point(0, 0), false);
        assert!(matches!(
            storage::interrupt_owner::<CircularArcRetainedFacts2, _>(0, None, build),
            Err(CurveError::StorageUnavailable)
        ));
        let arc = build().unwrap();
        let chain = crate::CurveString2::try_new(vec![Segment2::Arc(arc.clone())]).unwrap();
        let lead = crate::CurveString2::try_new(vec![Segment2::Line(
            LineSeg2::try_new(point(-1, 1), point(0, 1)).unwrap(),
        )])
        .unwrap();
        let link = || lead.link_connected_endpoints(&chain);
        assert!(
            matches!(storage::interrupt_owner::<CircularArcRetainedFacts2,_>(0,None,link),Err(crate::ExactCurveError::Blocked(b))
            if b.operation()==crate::CurveOperation2::Construction && b.reason()==crate::UncertaintyReason::StorageUnavailable)
        );
        let retry = link().unwrap().unwrap();
        assert_eq!(retry.start(), lead.start());
        assert_eq!(retry.end(), chain.start());
        assert_eq!(retry.segments()[1], Segment2::Arc(arc.reversed().unwrap()));
    }

    /// Computing a parallel initializes the source's support cache. A
    /// cold copy still has the same defining chord, while a trim can
    /// have identical endpoints and a different retained chord.
    #[test]
    fn line_equality_survives_support_initialization() {
        let source = LineSeg2::try_new(point(1, 0), point(3, 0)).unwrap();
        let cold = source.clone();
        assert_eq!(source, cold);
        let offset = source.offset_left(r!(2)).unwrap();
        assert_eq!(offset.start(), &point(1, 2));
        assert!(source.support.get().is_some());
        assert_eq!(source, cold);
        assert_eq!(cold, source);
        assert_eq!(source.reversed().reversed(), source);
        assert_ne!(source, cold.reversed());
        let full = source.fragment_between_after_distinct_endpoints(
            point(1, 0),
            point(3, 0),
            source.fragment_support().unwrap(),
        );
        assert_eq!(source, full);
        assert_eq!(full, cold);
        assert!(cold.support.get().is_none());

        let parent = LineSeg2::try_new(point(0, 0), point(4, 0)).unwrap();
        let trim = parent.fragment_between_after_distinct_endpoints(
            point(1, 0),
            point(3, 0),
            parent.fragment_support().unwrap(),
        );
        assert_ne!(source, trim);
        assert_ne!(cold, trim);
        assert_ne!(full, trim);
        assert_eq!(trim.reversed().reversed(), trim);
        assert!(trim.shares_support_line(&parent));
    }

    /// A zero parallel keeps both the trim interval's support and its directed offset relation.
    #[test]
    fn zero_offset_preserves_directed_line_fragment() {
        let source = LineSeg2::try_new(point(0, 0), point(4, 0)).unwrap();
        let fragment = source.fragment_between_after_distinct_endpoints(
            point(1, 0),
            point(3, 0),
            source.fragment_support().unwrap(),
        );
        for line in [fragment.clone(), fragment.reversed()] {
            let Segment2::Line(identity) = Segment2::Line(line.clone()).offset_left(r!(0)).unwrap()
            else {
                panic!("expected the line fragment");
            };
            assert!(identity.has_retained_support());
            assert!(identity.shares_support_line(&source));
            assert!(identity.start().shares_storage(line.start()));
            assert!(identity.end().shares_storage(line.end()));
            let parallel = line.offset_left(r!(1)).unwrap();
            assert_eq!(
                identity.retained_offset_relation(&parallel, &CurveContext::STRICT),
                Some(RetainedLineRelation2::ParallelDistinct)
            );
            let repeated = parallel.offset_left(r!(0)).unwrap();
            assert!(repeated.start().shares_storage(parallel.start()));
            assert_eq!(
                repeated.retained_offset_relation(
                    &identity.offset_left(r!(1)).unwrap(),
                    &CurveContext::STRICT
                ),
                Some(RetainedLineRelation2::Coincident)
            );
        }
    }

    /// The identity preserves circle and sweep witnesses through either traversal.
    #[test]
    fn zero_offset_retains_directed_arc_facts() {
        let arc =
            CircularArc2::try_from_center(point(1, 0), point(0, 1), point(0, 0), false).unwrap();
        for source in [arc.clone(), arc.reversed().unwrap()] {
            let Segment2::Arc(identity) = Segment2::Arc(source.clone()).offset_left(r!(0)).unwrap()
            else {
                panic!("expected a circular arc");
            };
            assert!(Arc::ptr_eq(
                &source.retained_facts,
                &identity.retained_facts
            ));
            let outward = if source.is_clockwise() { r!(1) } else { r!(-1) };
            assert_eq!(
                identity.offset_left(outward).unwrap().radius_squared(),
                r!(4)
            );
        }
    }

    /// A zero displacement still rejects unchecked data with invalid geometry.
    #[test]
    fn zero_offset_keeps_invalid_inputs_fallible() {
        let line = LineSeg2::new_unchecked(point(0, 0), point(0, 0));
        assert!(matches!(
            line.offset_left(r!(0)),
            Err(CurveError::ZeroLengthLine)
        ));
        for (end, radius_squared, error) in [
            (point(0, 2), r!(1), CurveError::RadiusMismatch),
            (point(0, 1), r!(4), CurveError::RadiusMismatch),
            (point(0, 1), r!(0), CurveError::ZeroRadiusArc),
            (point(0, 1), r!(-1), CurveError::RadiusMismatch),
        ] {
            let arc = CircularArc2::new_unchecked_with_radius(
                point(1, 0),
                end,
                point(0, 0),
                radius_squared,
                false,
                None,
            )
            .unwrap();
            assert_eq!(
                arc.offset_left_with_policy(r!(0), &CurveContext::STRICT),
                Err(error)
            );
        }
    }

    /// A strictly unresolved radial equation must not produce a newly certified circle.
    #[test]
    fn zero_offset_keeps_unresolved_circle_incidence_explicit() {
        let arc = CircularArc2::new_unchecked_with_radius(
            point(1, 0),
            point(0, 1),
            point(0, 0),
            r!(1) + crate::test_support::terminally_unresolved_zero(),
            false,
            None,
        )
        .unwrap();
        assert_eq!(
            arc.offset_left_with_policy(r!(0), &CurveContext::STRICT)
                .unwrap(),
            Classification::Uncertain(crate::UncertaintyReason::RealSign)
        );
        assert!(matches!(
            arc.rational_bezier_decomposition_raw(&CurveContext::STRICT),
            Ok(Classification::Uncertain(
                crate::UncertaintyReason::RealSign
            ))
        ));
    }

    /// A stored endpoint proves finite-arc membership only with circle incidence.
    /// A transported proof survives preparation even when the radial expression
    /// alone needs the approximate terminal.
    #[test]
    fn endpoint_membership_preserves_circle_incidence_in_prepared_queries() {
        let end = point(0, 1);
        let certified = CircularArc2::new_with_certified_radius(
            point(1, 0),
            end.clone(),
            point(0, 0),
            r!(1) + crate::test_support::terminally_unresolved_zero(),
            false,
            None,
        )
        .unwrap();
        let unchecked = CircularArc2::new_unchecked_with_radius(
            point(1, 0),
            end.clone(),
            point(0, 0),
            r!(4),
            false,
            None,
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (arc, expected) in [(&certified, true), (&unchecked, false)] {
                let prepared = crate::prepared::PreparedCircularArc2::from_circular_arc(arc);
                for location in [
                    crate::evaluate_under(policy.predicate_policy(), || {
                        prepared.contains_point(&end, &policy)
                    }),
                    crate::evaluate_under(policy.predicate_policy(), || {
                        arc.contains_point_with_policy(&end, &policy)
                    }),
                ] {
                    assert_eq!(
                        location.certified().unwrap(),
                        Classification::Decided(expected)
                    );
                }
            }
        }
    }

    /// Both endpoints lie on the unit circle. Giving their carrier squared radius
    /// four must fail before publishing rational spans with contradictory support.
    #[test]
    fn rational_decomposition_rejects_an_inconsistent_stored_circle() {
        let arc = CircularArc2::new_unchecked_with_radius(
            point(1, 0),
            point(0, 1),
            point(0, 0),
            r!(4),
            false,
            None,
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert!(matches!(
                arc.rational_bezier_decomposition_raw(&policy),
                Err(crate::ExactCurveError::Invalid {
                    operation: crate::CurveOperation2::BezierDecomposition,
                    cause: CurveError::RadiusMismatch,
                    ..
                })
            ));
        }
    }

    /// A proved trigonometric identity preserves admissible unchecked geometry.
    /// A nonzero rational distance still changes its exact image under either policy.
    #[test]
    fn zero_offset_accepts_proved_distance_and_revalidates_unchecked_geometry() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let zero = &sine * &sine + &cosine * &cosine - r!(1);
        let line = LineSeg2::new_unchecked(point(0, 0), point(4, 0));
        let identity = line.offset_left(zero.clone()).unwrap();
        assert!(identity.start().shares_storage(line.start()));
        assert!(identity.endpoints_decided_distinct());
        let arc = CircularArc2::new_unchecked_with_radius(
            point(1, 0),
            point(0, 1),
            point(0, 0),
            r!(1),
            false,
            None,
        )
        .unwrap();
        let delta = r!(1 / 1000000);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let identity =
                crate::test_support::decided_ok(arc.offset_left_with_policy(zero.clone(), &policy));
            assert!(Arc::ptr_eq(&identity.retained_facts, &arc.retained_facts));
            let inward = crate::test_support::decided_ok(
                identity.offset_left_with_policy(delta.clone(), &policy),
            );
            assert_eq!(inward.start(), &Point2::new(r!(1) - &delta, r!(0)));
        }
    }

    /// Check the signed parallel of a reversed trim against its known horizontal normal
    /// and successive offset distances.
    #[test]
    fn reversed_retained_line_first_offset_keeps_oriented_source() {
        let policy = CurveContext::STRICT;
        let half = r!(1 / 2);
        for origin in [
            point(0, 0),
            Point2::new(Real::from(2).sqrt().unwrap(), Real::from(3).sqrt().unwrap()),
        ] {
            let source = LineSeg2::try_new(
                origin.clone(),
                origin.translated(Real::from(4), Real::zero()),
            )
            .unwrap();
            let fragment = source.fragment_between_after_distinct_endpoints(
                origin.translated(Real::one(), Real::zero()),
                origin.translated(Real::from(3), Real::zero()),
                source.fragment_support().unwrap(),
            );
            for reversed in [false, true] {
                let fragment = if reversed {
                    fragment.reversed()
                } else {
                    fragment.clone()
                };
                assert!(fragment.offset_provenance.is_none());
                let sign = Real::from(if reversed { -1 } else { 1 });
                let image = fragment.offset_left(Real::one()).unwrap();
                // The independently known horizontal left normal has y = +/-1.
                assert_eq!(
                    crate::CurvePoint2::from(image.start().clone()).same_point(
                        &fragment
                            .start()
                            .translated(Real::zero(), sign.clone())
                            .into(),
                        &policy
                    ),
                    Classification::Decided(true)
                );
                let expected = source.offset_left(sign.clone()).unwrap();
                let opposite = source.offset_left(-sign.clone()).unwrap();
                assert_eq!(
                    image.retained_offset_relation(&expected, &policy),
                    Some(RetainedLineRelation2::Coincident)
                );
                assert_eq!(
                    image.retained_offset_relation(&opposite, &policy),
                    Some(RetainedLineRelation2::ParallelDistinct)
                );
                for reverse_again in [false, true] {
                    let image = if reverse_again {
                        image.reversed()
                    } else {
                        image.clone()
                    };
                    let repeated = image.offset_left(half.clone()).unwrap();
                    let total = &sign
                        * if reverse_again {
                            Real::one() - &half
                        } else {
                            Real::one() + &half
                        };
                    let expected = source.offset_left(total).unwrap();
                    assert_eq!(
                        repeated.retained_offset_relation(&expected, &policy),
                        Some(RetainedLineRelation2::Coincident)
                    );
                }
            }
        }
    }

    /// Verify that rebuilding equal endpoints carries coincident and distinct offset
    /// witnesses through another displacement.
    #[test]
    fn equal_line_endpoint_representations_preserve_offset_provenance() {
        let policy = CurveContext::STRICT;
        let center = Point2::new(Real::from(2).sqrt().unwrap(), Real::from(3).sqrt().unwrap());
        let source =
            LineSeg2::try_new(center.clone(), center.translated(3.into(), 4.into())).unwrap();
        let half = r!(1 / 2);
        let quarter = r!(1 / 4);
        for retained_support in [false, true] {
            let offset = source.offset_left(half.clone()).unwrap();
            assert!(!offset.has_retained_support());
            let distinct = source.offset_left(&half + &quarter).unwrap();
            let offset = if retained_support {
                offset.fragment_between_after_distinct_endpoints(
                    offset.point_at(quarter.clone()).unwrap(),
                    offset.point_at(&half + &quarter).unwrap(),
                    offset.fragment_support().unwrap(),
                )
            } else {
                offset
            };
            assert_eq!(
                offset.retained_offset_relation(&distinct, &policy),
                Some(RetainedLineRelation2::ParallelDistinct)
            );
            let represented = offset
                .with_endpoint_representations(offset.start().clone(), offset.end().clone())
                .unwrap();
            assert_eq!(
                represented.retained_offset_relation(&distinct, &policy),
                Some(RetainedLineRelation2::ParallelDistinct)
            );
            assert_eq!(
                represented.retained_offset_relation(&offset, &policy),
                Some(RetainedLineRelation2::Coincident)
            );
            assert_eq!(represented.has_retained_support(), retained_support);
            let repeated = represented.offset_left(-(&half + &quarter)).unwrap();
            let expected = source.offset_left(-quarter.clone()).unwrap();
            assert_eq!(
                repeated.retained_offset_relation(&expected, &policy),
                Some(RetainedLineRelation2::Coincident)
            );
        }
    }

    /// Compare supporting lines after independent affine images and reversal, including a
    /// case without a proof of equality.
    #[test]
    fn support_line_identity_survives_independent_maps_and_reversal() {
        let source = LineSeg2::try_new(point(0, 0), point(4, 0)).unwrap();
        let cut = source.fragment_between_after_distinct_endpoints(
            point(1, 0),
            point(2, 0),
            source.fragment_support().unwrap(),
        );
        let map = |p: &Point2| {
            Point2::try_new(
                Real::from(3) * p.x() - Real::from(4) * p.y() + Real::from(7),
                Real::from(4) * p.x() + Real::from(3) * p.y() - Real::from(2),
            )
        };
        let image = source.map_points(map).unwrap();
        let cut_image = cut.map_points(map).unwrap();
        assert!(!Arc::ptr_eq(
            &image.fragment_support().unwrap(),
            &cut_image.fragment_support().unwrap()
        ));
        for first in [&image, &image.reversed()] {
            for second in [&cut_image, &cut_image.reversed()] {
                assert!(first.shares_support_line(second));
                assert!(second.shares_support_line(first));
            }
        }
        let separation = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
        let shifted = cut_image
            .map_points(|p| Ok(p.translated(Real::zero(), separation.clone())))
            .unwrap();
        assert!(!image.shares_support_line(&shifted));
        let uncertain = cut_image
            .map_points(|p| {
                Ok(p.translated(
                    Real::zero(),
                    crate::test_support::terminally_unresolved_zero(),
                ))
            })
            .unwrap();
        assert!(!image.shares_support_line(&uncertain));
    }

    /// Exercise minor and major sweeps where one radial side decides containment while the
    /// other remains unresolved.
    #[test]
    fn sweep_membership_uses_a_decisive_half_plane() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let unresolved_zero = &sine * &sine + &cosine * &cosine - Real::one();
        // Preserve the original identity as a newly certified proof case.
        assert_eq!(
            unresolved_zero.exact_rational_normal_form(),
            Some(hyperreal::Rational::zero())
        );
        // A separate angle-addition identity retains the terminal-policy control.
        let unresolved_zero = crate::test_support::terminally_unresolved_zero();
        let opposite = Point2::new(Real::from(-1), unresolved_zero.clone());
        let boundary = Point2::new(Real::one(), unresolved_zero);
        assert!(
            classify_oriented_line(&point(0, 0), &point(1, 0), &opposite, &CurveContext::STRICT,)
                .is_uncertain()
        );
        for major in [false, true] {
            let arc = CircularArc2::try_from_center(point(1, 0), point(0, 1), point(0, 0), major)
                .unwrap();
            for arc in [arc.clone(), arc.reversed().unwrap()] {
                let prepared = crate::prepared::PreparedCircularArc2::from_circular_arc(&arc);
                for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                    policy.strict_predicate_pass(|| {
                        // The opposite radial ray is excluded by the minor
                        // sweep's other side and included by the major sweep.
                        // Reversal swaps which side carries the unknown sign.
                        for result in [
                            arc.contains_sweep_point_with_policy(&opposite, &policy),
                            prepared.contains_sweep_point(&opposite, &policy),
                        ] {
                            assert_eq!(result, Classification::Decided(major));
                        }
                        // At the positive ray the unresolved side is essential;
                        // the same optimization must preserve that uncertainty.
                        assert!(
                            arc.contains_sweep_point_with_policy(&boundary, &policy)
                                .is_uncertain()
                        );
                        assert!(
                            prepared
                                .contains_sweep_point(&boundary, &policy)
                                .is_uncertain()
                        );
                    });
                }
            }
        }
    }

    /// The angle-addition identity makes these endpoint radii antipodal even
    /// though the strict radial cross predicate cannot rediscover that proof.
    /// Reversal and conversion must consume the construction's half-turn.
    #[test]
    fn certified_semicircle_reversal_keeps_usable_sweep() {
        use crate::arc_bezier::ArcSweepKind;
        let center = Point2::new(
            Real::from(3) + crate::test_support::terminally_unresolved_zero(),
            Real::one(),
        );
        let start = point(3, 0);
        let end = point(3, 2);
        let radius = Real::one();
        let source = CircularArc2::new_with_certified_radius_and_sweep(
            start.clone(),
            end.clone(),
            center.clone(),
            radius.clone(),
            false,
            ArcSweepKind::Semicircle,
        )
        .unwrap();
        let unseeded =
            CircularArc2::new_with_certified_radius(start, end, center, radius, false, None)
                .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for arc in [
                source.reversed().unwrap(),
                source.reversed().unwrap().reversed().unwrap(),
            ] {
                let charts = arc
                    .rational_bezier_decomposition_with_policy(&policy)
                    .unwrap();
                assert_eq!(charts.certainty, crate::CurveCertainty::Certified);
                let spans = charts.value.spans();
                assert_eq!(spans.len(), 2);
                assert_eq!(spans[0].curve().start(), arc.start());
                assert_eq!(spans[1].curve().end(), arc.end());
                assert_eq!(spans[0].curve().end(), spans[1].curve().start());
                let angle = arc.directed_sweep_angle_with_policy(&policy).unwrap();
                assert_eq!(angle.certainty, crate::CurveCertainty::Certified);
                assert_eq!(angle.value, Classification::Decided(&Real::pi()));
            }
        }
        let approximate = unseeded
            .directed_sweep_angle_with_policy(&CurveContext::APPROXIMATE_512)
            .unwrap();
        assert_eq!(
            approximate.certainty,
            crate::CurveCertainty::Approximate512Consumed
        );
        let reversed = unseeded.reversed().unwrap();
        assert!(
            reversed
                .directed_sweep_angle_with_policy(&CurveContext::STRICT)
                .unwrap()
                .value
                .is_uncertain()
        );
        assert_eq!(
            reversed
                .directed_sweep_angle_with_policy(&CurveContext::APPROXIMATE_512)
                .unwrap()
                .certainty,
            crate::CurveCertainty::Approximate512Consumed
        );
    }

    /// Reversing a warm major arc keeps its positive angle but places the first
    /// quarter-turn seam relative to the new start and direction of traversal.
    #[test]
    fn major_arc_reversal_transports_angle_and_rebuilds_charts() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let arc =
                CircularArc2::try_from_center(point(5, 0), point(3, 4), point(0, 0), true).unwrap();
            let angle = arc.directed_sweep_angle_with_policy(&policy).unwrap();
            let Classification::Decided(angle) = angle.value else {
                panic!("expected a major arc angle")
            };
            let charts = arc
                .rational_bezier_decomposition_with_policy(&policy)
                .unwrap();
            assert_eq!(charts.value.spans()[0].curve().end(), &point(0, -5));
            let reversed = arc.reversed().unwrap();
            assert_eq!(
                reversed.retained_facts.directed_sweep_angle.certified(),
                Some(angle)
            );
            assert_eq!(
                reversed.retained_facts.sweep_kind.certified(),
                Some(&crate::arc_bezier::ArcSweepKind::Major)
            );
            assert!(
                reversed
                    .retained_facts
                    .bezier_decomposition
                    .certified()
                    .is_none()
            );
            let charts = reversed
                .rational_bezier_decomposition_with_policy(&policy)
                .unwrap();
            assert_eq!(charts.certainty, crate::CurveCertainty::Certified);
            assert_eq!(charts.value.spans()[0].curve().end(), &point(-4, 3));
            assert_eq!(
                charts.value.spans().last().unwrap().curve().end(),
                arc.start()
            );
        }
    }

    /// A terminal semicircle decision qualifies each split. The same
    /// retained midpoint cannot authorize a later strict subdivision.
    #[test]
    fn sweep_replay_checks_the_source_angle() {
        let start = point(3, 0);
        let center = Point2::new(
            Real::from(3_i8) + crate::test_support::terminally_unresolved_zero(),
            Real::one(),
        );
        let arc = CircularArc2::new_with_certified_radius(
            start.clone(),
            point(3, 2),
            center.clone(),
            start.distance_squared(&center),
            false,
            None,
        )
        .unwrap();
        let split = || arc.split_at_retained_sweep_point(&r!(1 / 2), point(4, 1));
        assert!(matches!(split(), Err(crate::ExactCurveError::Blocked(_))));
        for _ in 0..2 {
            let (first, second) = crate::test_support::qualified_observation(split).unwrap();
            assert_eq!(first.end(), &point(4, 1));
            assert_eq!(second.start(), first.end());
            assert!(matches!(split(), Err(crate::ExactCurveError::Blocked(_))));
        }
    }

    /// A policy-only radial equality cannot teach the source that the
    /// corresponding angular fraction selects a certified Cartesian point.
    #[test]
    fn sweep_replay_requires_proved_incidence() {
        let arc =
            CircularArc2::try_from_center(point(1, 0), point(-1, 0), point(0, 0), false).unwrap();
        let top = Point2::new(
            Real::zero(),
            Real::one() + crate::test_support::terminally_unresolved_zero(),
        );
        assert!(matches!(
            arc.sweep_fraction(&top),
            Err(crate::ExactCurveError::Blocked(_))
        ));
        let half = crate::test_support::qualified_observation(|| arc.sweep_fraction(&top)).unwrap();
        assert_eq!(half, r!(1 / 2));
        assert_eq!(arc.point_at_sweep_fraction(&half).unwrap(), point(0, 1));
    }

    /// A preview can display provisional cuts. A later strict query on
    /// an existing clone must compute its own witnesses, even if the
    /// preview happened to choose exactly the same parameter.
    #[test]
    fn sweep_replay_excludes_preview_witnesses() {
        for preview in [
            crate::CurvePreviewOptions::try_strict(0.1, 0.1).unwrap(),
            crate::CurvePreviewOptions::try_approximate_512(0.1, 0.1).unwrap(),
        ] {
            let arc = CircularArc2::try_from_center(point(1, 0), point(-1, 0), point(0, 0), false)
                .unwrap();
            let shared = arc.clone();
            let top = point(0, 1);
            preview.evaluate(|| {
                let half = arc.sweep_fraction(&top).unwrap();
                assert_eq!(half, r!(1 / 2));
                let (first, second) = arc.split_at_sweep_fraction(&half).unwrap();
                assert_eq!(first.end(), second.start());
            });
            assert!(shared.retained_facts.parameter_witnesses.get().is_none());
            assert!(shared.retained_facts.fragments.get().is_none());
            let half = shared.sweep_fraction(&top).unwrap();
            let (first, _) = shared.split_at_sweep_fraction(&half).unwrap();
            assert!(first.end().shares_storage(&top));
            assert!(arc.retained_facts.fragments.get().is_some());
        }
    }

    /// A warm restriction, its midpoint and its inverse must still
    /// respect work denial. Retry can reuse the certified witnesses.
    #[test]
    fn sweep_replay_checks_work_before_returning_cached_results() {
        let arc =
            CircularArc2::try_from_center(point(1, 0), point(-1, 0), point(0, 0), false).unwrap();
        let top = point(0, 1);
        let half = arc.sweep_fraction(&top).unwrap();
        let split = || arc.split_at_retained_sweep_point(&half, top.clone());
        let expected = split().unwrap();
        crate::test_support::after_denial(|| {
            for error in [
                split().err(),
                arc.point_at_sweep_fraction(&half).err(),
                arc.sweep_fraction(arc.start()).err(),
                arc.parameter_at_sweep_fraction(&Real::one()).err(),
            ] {
                assert!(matches!(error, Some(crate::ExactCurveError::Blocked(b))
                        if b.reason() == crate::UncertaintyReason::BudgetExhausted));
            }
        });
        assert_eq!(split().unwrap(), expected);
        assert_eq!(arc.point_at_sweep_fraction(&half).unwrap(), top);
    }

    /// Check that subdividing a sweep with terminal approximation leaves the certified
    /// sweep and angle cache slots empty.
    #[test]
    fn approximate_sweep_fragment_does_not_gain_certified_cache_facts() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let undecidable_zero = &sine * &sine + &cosine * &cosine - Real::one();
        // Preserve the original identity as a newly certified proof case.
        assert_eq!(
            undecidable_zero.exact_rational_normal_form(),
            Some(hyperreal::Rational::zero())
        );
        // A separate angle-addition identity retains the terminal-policy control.
        let undecidable_zero = crate::test_support::terminally_unresolved_zero();
        let center = Point2::new(Real::from(3_i8) + undecidable_zero, Real::one());
        let start = point(3, 0);
        let end = point(3, 2);
        let arc = CircularArc2::new_with_certified_radius(
            start.clone(),
            end,
            center.clone(),
            start.distance_squared(&center),
            false,
            None,
        )
        .unwrap();
        let half = r!(1 / 2);

        let Classification::Decided((first, _)) = arc
            .split_at_sweep_fraction_with_policy(&half, &CurveContext::APPROXIMATE_512)
            .unwrap()
        else {
            panic!("the authorized terminal must split the ambiguous semicircle");
        };
        assert!(
            first
                .retained_facts
                .directed_sweep_angle
                .certified()
                .is_none()
        );
        assert!(first.retained_facts.sweep_kind.certified().is_none());
    }
}
