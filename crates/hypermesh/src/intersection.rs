//! Pairwise convex polygon intersection primitives.

use std::hash::{Hash, Hasher};

use hyperlattice::{Point3, Real};
use hyperreal::{RationalLinearForm4Filter, RationalLinearForm4Query};

use crate::bvh::ExactBvh;
use crate::context::{DecisionContext, MeshCertainty, MeshContext, MeshOutcome};
use crate::error::{HypermeshError, HypermeshResult, reserve_exact, reserve_more, reserved};
use crate::geometry::{
    Classification, Plane, axis_ref, compact_derived_coordinates, compare_real_decision,
    retain_exact_axis_plane_coordinate,
};
use crate::point_interner::PointInterner;
use crate::polygon::{ConstructionPlaneIdentity, ConstructionVertexIdentity, ConvexPolygon};
use crate::predicate::{
    Point3PredicateQuery, PointPlanePredicate, classify_point_decision,
    classify_point_with_rational_query_decision, classify_real, exact_rational_points_contradict,
    rational_plane_exact_crossing_is_expensive,
};
use crate::storage_hash::{StorageHashMap, StorageIdentityHasher, reserve_entries};

/// Report contradictory incidence or missing records separately from an
/// unresolved predicate. The caller must abandon this arrangement.
const fn invalid_contact(reason: &'static str) -> HypermeshError {
    HypermeshError::SurfaceArrangementFailed { reason }
}

/// Closed contact interval between two polygons. Either endpoint may come
/// first. The order does not encode an oriented boundary or a material side.
#[derive(Clone, Debug, PartialEq)]
pub struct IntersectionSegment {
    /// First segment endpoint.
    pub v0: Point3,
    /// Second segment endpoint.
    pub v1: Point3,
    /// Caller-supplied label for the second polygon, copied without a bounds check.
    pub other_polygon_idx: usize,
}

/// Isolated contact under the policy used by [intersect_polygons].
#[derive(Clone, Debug, PartialEq)]
pub struct IntersectionPoint {
    /// Affine position chosen by the contact calculation.
    pub point: Point3,
    /// Caller-supplied label for the second polygon, copied without a bounds check.
    pub other_polygon_idx: usize,
}

/// Identifies the other face in an area overlap. Recovering the planar
/// boundary requires both source polygons.
#[derive(Clone, Debug, PartialEq)]
pub struct OverlapInfo {
    /// Caller-supplied label for the second polygon, copied without a bounds check.
    pub other_polygon_idx: usize,
}

/// Closed-set contact of convex polygons, classified by dimension and
/// support-plane incidence. Check the enclosing [MeshOutcome] for the
/// certainty of the classification and any constructed coordinates.
#[derive(Clone, Debug, PartialEq)]
pub enum PairwiseIntersection {
    /// The closed polygons are disjoint.
    Disjoint,
    /// One-point intersection between non-coplanar support planes.
    NonCoplanarPoint(
        /// Contact position and the second polygon’s label.
        IntersectionPoint,
    ),
    /// Positive-length intersection between non-coplanar support planes.
    NonCoplanarSegment(
        /// Endpoints along the common support line and the second polygon’s label.
        IntersectionSegment,
    ),
    /// One-point boundary contact between coplanar polygons.
    CoplanarPoint(
        /// Boundary position and the second polygon’s label.
        IntersectionPoint,
    ),
    /// Positive-length, zero-area boundary contact between coplanar polygons.
    CoplanarSegment(
        /// Endpoints of the shared interval and the second polygon’s label.
        IntersectionSegment,
    ),
    /// Positive-area intersection between coplanar polygons.
    CoplanarOverlap(
        /// Identity of the second polygon in the area overlap.
        OverlapInfo,
    ),
}

/// A retained contact with affine coordinates and any recipe available to bind it in the
/// arrangement.
#[derive(Clone, Debug)]
struct ConstructedIntersectionPoint {
    /// Materialized position used for geometry and rational consistency checks.
    point: Point3,
    /// Source vertex or constructed crossing identity when available. Public pair queries
    /// need no recipe to return the position.
    identity: Option<ConstructionVertexIdentity>,
}

/// The surviving interval of contact, with each endpoint carrying its own construction
/// history.
#[derive(Clone, Debug)]
struct ConstructedIntersectionSegment {
    /// First endpoint in the order selected by the intersection pass.
    v0: ConstructedIntersectionPoint,
    /// Second endpoint of the retained interval.
    v1: ConstructedIntersectionPoint,
}

/// Borrow a contained source vertex while a coplanar contact is reduced to its distinct
/// extrema.
#[derive(Clone, Debug)]
struct DeferredCoplanarPoint<'point> {
    /// Position in one of the materialized polygon rows.
    point: &'point Point3,
    /// Recipe retained when requested. Equal candidates can contribute a smaller recipe
    /// while the original position stays borrowed.
    identity: Option<ConstructionVertexIdentity>,
}

impl DeferredCoplanarPoint<'_> {
    /// Clone the selected position and recipe into a contact that can outlive the vertex
    /// rows.
    fn materialize(&self) -> ConstructedIntersectionPoint {
        ConstructedIntersectionPoint {
            point: self.point.clone(),
            identity: self.identity.clone(),
        }
    }
}

/// A coordinate used as a one-dimensional parameter on the common line of two nonparallel
/// supports. The corresponding cross-product component must be nonzero under the decision
/// policy.
#[derive(Clone, Copy, Debug)]
enum SupportLineAxis {
    /// Use the x direction selected by the yz minor.
    X,
    /// Use the y direction selected by the zx minor.
    Y,
    /// Use the z direction selected by the xy minor.
    Z,
}

impl SupportLineAxis {
    /// Return the zero-based coordinate index expected by the rational intersection
    /// filter.
    const fn index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
        }
    }

    /// Borrow the selected component for all comparisons on this support line.
    fn coordinate(self, point: &Point3) -> &Real {
        match self {
            Self::X => &point.x,
            Self::Y => &point.y,
            Self::Z => &point.z,
        }
    }
}

/// Borrow the data for one slice endpoint. The selected coordinate suffices for interval
/// clipping before the surviving point is built.
#[derive(Clone, Debug)]
enum DeferredIntersectionGeometry<'a> {
    /// An authored on-plane vertex remains borrowed until interval clipping
    /// proves that it survives into the constructed intersection.
    Affine {
        /// Materialized vertex classified on the cutting plane.
        point: &'a Point3,
        /// Coordinate shared by both slices for interval comparisons.
        axis: SupportLineAxis,
        /// Optional certified bounds on the selected coordinate.
        enclosure: Option<[f64; 2]>,
    },
    /// A proper segment/plane crossing. The eager schedule already stores
    /// the exact ratio. Lazy comparisons can use certified bounds alone.
    SegmentPlane {
        /// Eager numerator data or the cutting plane and axis needed to compute it later.
        ratio: DeferredSegmentPlaneRatio<'a>,
        /// Optional certified bounds on the crossing coordinate used to short-circuit
        /// order tests.
        enclosure: Option<[f64; 2]>,
        /// Endpoint classified on the positive side, even when the authored edge runs the
        /// other way.
        start: &'a Point3,
        /// Endpoint classified on the negative side.
        end: &'a Point3,
        /// Two retained distinct support planes that meet exactly in the
        /// segment's line, when the segment is a source crease.
        crease: Option<[&'a Plane; 2]>,
    },
}

/// How to obtain the coordinate ratio and interpolation parameter of a proper crossing.
/// Both use the difference between positive and negative support values as denominator.
#[derive(Clone, Debug)]
enum DeferredSegmentPlaneRatio<'a> {
    /// Retain products formed while visiting the edge.
    Exact {
        /// Positive support times the negative endpoint coordinate minus negative support
        /// times the positive endpoint coordinate.
        coordinate_numerator: Real,
        /// Positive endpoint support minus negative endpoint support.
        denominator: Real,
        /// Support value at the positive endpoint, for interpolation toward the negative
        /// endpoint.
        parameter_numerator: Real,
        /// Cutting plane used for crease intersection and exact axis-coordinate recovery.
        plane: &'a Plane,
    },
    /// Retain a recipe so a successful filter comparison can avoid forming exact products.
    Lazy {
        /// Plane whose values at the two endpoints determine the crossing.
        plane: &'a Plane,
        /// Component needed to order the crossing against the other slice.
        axis: SupportLineAxis,
    },
}

/// Choose per polygon slice whether to form crossing products immediately or try certified
/// rational bounds first.
enum PolygonPlaneCrossingSchedule<'a> {
    /// Use retained support values if supplied, otherwise evaluate the endpoints on
    /// demand.
    Eager,
    /// Use an expensive rational cutting plane’s filter with all three source queries for
    /// a triangle with two proper crossings.
    Lazy {
        /// Certified schedule for the cutting plane.
        filter: RationalLinearForm4Filter,
        /// Point queries aligned with the three vertices in authored traversal order.
        queries: [&'a RationalLinearForm4Query; 3],
    },
}

impl DeferredSegmentPlaneRatio<'_> {
    /// Return the selected coordinate as numerator and denominator. Lazy crossings
    /// recompute both from the endpoints in positive-to-negative order.
    fn exact_coordinate_ratio(&self, start: &Point3, end: &Point3) -> (Real, Real) {
        match self {
            Self::Exact {
                coordinate_numerator,
                denominator,
                ..
            } => (coordinate_numerator.clone(), denominator.clone()),
            Self::Lazy { plane, axis } => {
                exact_segment_plane_coordinate_ratio(plane, start, end, *axis)
            }
        }
    }
}

/// For opposite support values p and n, return the interpolation fraction p/(p − n) as a
/// pair without division.
fn exact_segment_plane_parameter_ratio(
    plane: &Plane,
    positive_endpoint: &Point3,
    negative_endpoint: &Point3,
) -> (Real, Real) {
    let positive_support = plane.expression_at_point(positive_endpoint);
    let negative_support = plane.expression_at_point(negative_endpoint);
    let denominator = &positive_support - negative_support;
    (positive_support, denominator)
}

/// Return the selected coordinate at the proper crossing as a signed product difference
/// over the positive support difference.
fn exact_segment_plane_coordinate_ratio(
    plane: &Plane,
    positive_endpoint: &Point3,
    negative_endpoint: &Point3,
    axis: SupportLineAxis,
) -> (Real, Real) {
    let positive_support = plane.expression_at_point(positive_endpoint);
    let negative_support = plane.expression_at_point(negative_endpoint);
    let denominator = &positive_support - &negative_support;
    let numerator = Real::signed_product_sum(
        [true, false],
        [
            [&positive_support, axis.coordinate(negative_endpoint)],
            [&negative_support, axis.coordinate(positive_endpoint)],
        ],
    );
    (numerator, denominator)
}

/// One candidate for an extreme of a polygon’s closed slice on the common line.
#[derive(Clone, Debug)]
struct DeferredIntersectionPoint<'a> {
    /// Source position or crossing recipe retained through comparisons.
    geometry: DeferredIntersectionGeometry<'a>,
    /// Optional incidence recipe, possibly chosen from another equal candidate.
    identity: Option<ConstructionVertexIdentity>,
    /// Forward slice before reverse slice, then the edge that first encounters the
    /// contact. Break ties and order the output with this key.
    discovery_order: (bool, usize),
}

/// Extrema of one convex polygon slice, ordered along the axis shared by both polygons.
#[derive(Default)]
struct DeferredIntersectionSpan<'a> {
    /// First retained coordinate in axis order. Absence denotes an empty slice.
    minimum: Option<DeferredIntersectionPoint<'a>>,
    /// Last distinct coordinate. A minimum alone represents a point.
    maximum: Option<DeferredIntersectionPoint<'a>>,
}

/// A selected endpoint borrowing the geometric description while owning the recipe chosen
/// across coincident bounds.
struct DeferredIntersectionEndpoint<'span, 'point> {
    /// Candidate selected for materialization, respecting discovery order on ties.
    source: &'span DeferredIntersectionPoint<'point>,
    /// Least available construction identity of the equal candidates.
    identity: Option<ConstructionVertexIdentity>,
}

/// Internal contact for a polygon pair. Point and segment payloads can retain recipes for
/// corefinement. The arrangement pass may omit a proved intrinsic source vertex.
#[derive(Clone, Debug)]
enum ConstructedPairwiseIntersection {
    /// No contact to emit, including an optionally suppressed shared point.
    Disjoint,
    /// A single retained point on the line common to distinct planes.
    NonCoplanarPoint(
        /// Position and any retained incidence recipe.
        ConstructedIntersectionPoint,
    ),
    /// Positive-length interval along that line.
    NonCoplanarSegment(
        /// Selected endpoints of the intersected slices.
        ConstructedIntersectionSegment,
    ),
    /// A single retained point in a common plane.
    CoplanarPoint(
        /// One surviving contained vertex with its optional recipe.
        ConstructedIntersectionPoint,
    ),
    /// Boundary interval in a common plane.
    CoplanarSegment(
        /// Retained extremes of the common boundary.
        ConstructedIntersectionSegment,
    ),
    /// The interiors overlap in their common plane. The arrangement computes an overlay
    /// from the two source faces.
    CoplanarOverlap,
}

/// Buffers reused across polygon pairs. Clear all four before each pair so queries,
/// schedules and signs never bind to another geometry.
#[derive(Default)]
struct PairwiseIntersectionScratch<'point> {
    /// Contained vertices borrowed until duplicate removal and endpoint selection finish.
    coplanar_points: Vec<DeferredCoplanarPoint<'point>>,
    /// Optional signs for each edge against each opposite vertex, with the left polygon’s
    /// edge rows first.
    coplanar_classifications: Vec<Option<Classification>>,
    /// Point filter queries created on demand, with right vertices first.
    coplanar_queries: Vec<Option<Point3PredicateQuery>>,
    /// Edge plane schedules created on demand, with left edges first.
    coplanar_plane_predicates: Vec<Option<PointPlanePredicate<'point>>>,
}

impl ConstructedPairwiseIntersection {
    /// Whether the decided pair lies in one support plane. Non-coplanar
    /// classifications come from non-parallel supports, so their planes are
    /// distinct. A disjoint pair carries no retained plane relation.
    fn plane_relation(&self) -> Option<bool> {
        match self {
            Self::Disjoint => None,
            Self::NonCoplanarPoint(_) | Self::NonCoplanarSegment(_) => Some(false),
            Self::CoplanarPoint(_) | Self::CoplanarSegment(_) | Self::CoplanarOverlap => Some(true),
        }
    }

    /// Move the contact coordinates into the public result, attaching the supplied tag to
    /// each nonempty case and leaving out internal recipes.
    fn into_public(self, other_polygon_idx: usize) -> PairwiseIntersection {
        match self {
            Self::Disjoint => PairwiseIntersection::Disjoint,
            Self::NonCoplanarPoint(point) => {
                PairwiseIntersection::NonCoplanarPoint(IntersectionPoint {
                    point: point.point,
                    other_polygon_idx,
                })
            }
            Self::NonCoplanarSegment(segment) => {
                PairwiseIntersection::NonCoplanarSegment(IntersectionSegment {
                    v0: segment.v0.point,
                    v1: segment.v1.point,
                    other_polygon_idx,
                })
            }
            Self::CoplanarPoint(point) => PairwiseIntersection::CoplanarPoint(IntersectionPoint {
                point: point.point,
                other_polygon_idx,
            }),
            Self::CoplanarSegment(segment) => {
                PairwiseIntersection::CoplanarSegment(IntersectionSegment {
                    v0: segment.v0.point,
                    v1: segment.v1.point,
                    other_polygon_idx,
                })
            }
            Self::CoplanarOverlap => {
                PairwiseIntersection::CoplanarOverlap(OverlapInfo { other_polygon_idx })
            }
        }
    }
}

/// Set bit 31 for a point ID. With this bit clear the payload selects a segment.
const INTERSECTION_EVENT_POINT: u32 = 1 << 31;
/// Set bit 30 for contact in a shared plane. Test the overlap sentinel first.
const INTERSECTION_EVENT_COPLANAR: u32 = 1 << 30;
/// Select the low 30 payload bits without the point and coplanarity tags.
const INTERSECTION_EVENT_INDEX_MASK: u32 = INTERSECTION_EVENT_COPLANAR - 1;
/// Exclusive bound on either arena index. Reserving the largest payload keeps the all-ones
/// word free for overlap.
const INTERSECTION_EVENT_INDEX_LIMIT: usize = INTERSECTION_EVENT_INDEX_MASK as usize;
/// Area overlap needs only the adjacent face ID. No point or segment accompanies this tag.
const COPLANAR_OVERLAP_EVENT: u32 = u32::MAX;
/// Tag face-indexed cutting planes in operation-local recipes so lookup can
/// distinguish them from persistent source and projective plane identities.
const PAIRWISE_FACE_PLANE_NAMESPACE: u32 = u32::MAX;

/// Interpret the geometry word in a directed face event before looking up any arena
/// references.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum StoredIntersectionKind {
    /// Cut along the intersection of two distinct support planes.
    NonCoplanarSegment,
    /// Linear contact between faces in the same plane.
    CoplanarSegment,
    /// Isolated contact across distinct planes.
    NonCoplanarPoint,
    /// Isolated contact within the common plane.
    CoplanarPoint,
    /// Overlapping faces in one plane, with no explicit overlap boundary.
    CoplanarOverlap,
}

/// Pack the two tags with an arena index, rejecting indices at or beyond the reserved
/// payload. Overlap ignores the supplied index.
fn encode_intersection_geometry(
    kind: StoredIntersectionKind,
    index: usize,
) -> HypermeshResult<u32> {
    if kind == StoredIntersectionKind::CoplanarOverlap {
        return Ok(COPLANAR_OVERLAP_EVENT);
    }
    let index = u32::try_from(index)
        .ok()
        .filter(|&index| index < INTERSECTION_EVENT_INDEX_MASK)
        .ok_or(HypermeshError::CapacityOverflow {
            operation: "pairwise intersection geometry arena",
        })?;
    let tag = match kind {
        StoredIntersectionKind::NonCoplanarSegment => 0,
        StoredIntersectionKind::CoplanarSegment => INTERSECTION_EVENT_COPLANAR,
        StoredIntersectionKind::NonCoplanarPoint => INTERSECTION_EVENT_POINT,
        StoredIntersectionKind::CoplanarPoint => {
            INTERSECTION_EVENT_POINT | INTERSECTION_EVENT_COPLANAR
        }
        StoredIntersectionKind::CoplanarOverlap => unreachable!(),
    };
    Ok(tag | index)
}

/// Recognize the overlap sentinel first, then split the remaining words into kind and
/// payload. Bounds are checked against the graph separately.
fn decode_intersection_geometry(geometry: u32) -> (StoredIntersectionKind, Option<usize>) {
    if geometry == COPLANAR_OVERLAP_EVENT {
        return (StoredIntersectionKind::CoplanarOverlap, None);
    }
    let kind = match geometry & (INTERSECTION_EVENT_POINT | INTERSECTION_EVENT_COPLANAR) {
        0 => StoredIntersectionKind::NonCoplanarSegment,
        INTERSECTION_EVENT_COPLANAR => StoredIntersectionKind::CoplanarSegment,
        INTERSECTION_EVENT_POINT => StoredIntersectionKind::NonCoplanarPoint,
        _ => StoredIntersectionKind::CoplanarPoint,
    };
    (
        kind,
        Some((geometry & INTERSECTION_EVENT_INDEX_MASK) as usize),
    )
}

/// Check the point reference or both endpoint references of a stored segment. Overlap
/// carries no geometry references. This checks storage only.
fn intersection_geometry_exists(
    geometry: u32,
    points: &[Point3],
    segments: &[PairwiseIntersectionSegment],
) -> bool {
    let (kind, index) = decode_intersection_geometry(geometry);
    match kind {
        StoredIntersectionKind::NonCoplanarPoint | StoredIntersectionKind::CoplanarPoint => {
            index.is_some_and(|index| points.get(index).is_some())
        }
        StoredIntersectionKind::NonCoplanarSegment | StoredIntersectionKind::CoplanarSegment => {
            index
                .and_then(|index| segments.get(index))
                .is_some_and(|segment| {
                    segment
                        .endpoints
                        .iter()
                        .all(|&point| points.get(point as usize).is_some())
                })
        }
        StoredIntersectionKind::CoplanarOverlap => true,
    }
}

/// Directed contact queued in discovery order before assignment to a face row.
#[derive(Clone, Debug, PartialEq)]
struct PendingIntersectionEvent {
    /// Source face whose row will receive the event.
    face: u32,
    /// Opposite source face, in the same index space.
    other_polygon: u32,
    /// Tagged point or segment index, or the overlap sentinel.
    geometry: u32,
}

/// One directed contact in a completed row. The containing row identifies the first face.
#[derive(Clone, Debug, PartialEq)]
struct PairwiseIntersectionEvent {
    /// Index of the source face on the other side of this contact.
    other_polygon: u32,
    /// Packed geometry shared by both directions of a paired contact.
    geometry: u32,
}

/// Single endpoint pair referenced by both face rows of a segment contact.
#[derive(Clone, Debug, PartialEq)]
struct PairwiseIntersectionSegment {
    /// Indices in the graph point table, in the order supplied by the intersection pass.
    endpoints: [u32; 2],
}

/// A contact decoded for corefinement. Point and endpoint IDs address graph-local
/// construction points. The caller supplies the owning face by selecting its row.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum PairwiseIntersectionEventIds {
    /// A single common point on two distinct planes.
    NonCoplanarPoint {
        /// Graph point for the contact.
        point: u32,
        /// Face in the other support plane.
        other_polygon: u32,
    },
    /// A cut along the common line of distinct planes.
    NonCoplanarSegment {
        /// Graph points in stored order, shared by both directed events.
        endpoints: [u32; 2],
        /// Face on the other side of the pair.
        other_polygon: u32,
    },
    /// A single contact in a common support plane.
    CoplanarPoint {
        /// Graph point at which the faces touch.
        point: u32,
        /// Coplanar face touching the current face.
        other_polygon: u32,
    },
    /// Contact along a segment in the common plane.
    CoplanarSegment {
        /// Graph point IDs delimiting the shared span.
        endpoints: [u32; 2],
        /// Coplanar face sharing this span.
        other_polygon: u32,
    },
    /// Coplanar area contact requiring the source faces to recover the overlap.
    CoplanarOverlap {
        /// Other face participating in the overlap.
        other_polygon: u32,
    },
}

/// Narrow an index to the graph ID width or return count overflow with the caller’s
/// operation label. Packed geometry has a tighter limit.
fn compact_intersection_index(value: usize, operation: &'static str) -> HypermeshResult<u32> {
    u32::try_from(value).map_err(|_| HypermeshError::CapacityOverflow { operation })
}

/// Compact face-indexed intersection adjacency backed by contiguous rows.
///
/// Empty faces cost one 32-bit offset rather than a separately allocated `Vec`
/// header. The two directed events for a non-coplanar cut share one endpoint
/// record. Events retain their deterministic BVH discovery order within each
/// row without retaining a global candidate-pair buffer.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PairwiseIntersectionGraph {
    /// Prefix sums of row lengths with one terminal offset. Equal neighbors mark an empty
    /// row.
    offsets: Box<[u32]>,
    /// Affine point storage shared across rows by construction or exact point identity.
    points: Vec<Point3>,
    /// Least retained recipe per point in structural order. Entries can be absent for
    /// points supplied without construction history.
    point_identities: Vec<Option<ConstructionVertexIdentity>>,
    /// Endpoint pairs addressed by tagged segment indices.
    segments: Vec<PairwiseIntersectionSegment>,
    /// Directed events grouped by face, stable within each row.
    events: Vec<PairwiseIntersectionEvent>,
    /// Sorted, deduplicated keys for authored adjacencies proved to meet only along the
    /// shared edge by the distinct radial rays of their incident triangles.
    radially_separated_face_pair_keys: Box<[u64]>,
    /// Sorted unique pairs decided to share a support plane, for later plane reduction.
    coplanar_face_pair_keys: Box<[u64]>,
    /// Sorted unique pairs whose distinct support planes rule out same-plane reduction.
    distinct_plane_face_pair_keys: Box<[u64]>,
}

/// Source-face pair facts that outlive the pairwise intersection graph.
///
/// Every key is a sorted [`source_face_pair_key`]; each list is sorted and
/// free of duplicates. The facts were decided under the operation policy by
/// the pairwise pass; none is recomputed from coordinates.
#[derive(Debug, Default)]
pub(crate) struct SourceFacePairFacts {
    /// Pairs whose authored reversed edge separates two distinct radial rays,
    /// so the two source triangles meet only along that edge.
    pub(crate) radially_separated: Box<[u64]>,
    /// Pairs decided to lie in one support plane.
    pub(crate) coplanar: Box<[u64]>,
    /// Pairs decided to lie in two distinct support planes.
    pub(crate) distinct_planes: Box<[u64]>,
}

/// Pack two distinct source faces with the smaller index in the high word. Either order
/// gives the same key. Self-pairs have no key.
pub(crate) fn source_face_pair_key(left: u32, right: u32) -> Option<u64> {
    if left == right {
        return None;
    }
    let [first, second] = if left < right {
        [left, right]
    } else {
        [right, left]
    };
    Some((u64::from(first) << u32::BITS) | u64::from(second))
}

impl PairwiseIntersectionGraph {
    /// Number of source faces, including those with no intersection events.
    pub(crate) fn len(&self) -> usize {
        self.offsets.len().saturating_sub(1)
    }

    /// Size of the point table including entries without a canonical recipe.
    pub(crate) fn construction_point_count(&self) -> usize {
        self.points.len()
    }

    /// Check the requested row range immediately and decode its contacts on demand.
    /// Invalid segment references fail at iteration. Resolve point coordinates and recipes
    /// separately with [Self::construction_point].
    pub(crate) fn event_ids(
        &self,
        face: usize,
    ) -> HypermeshResult<
        impl ExactSizeIterator<Item = HypermeshResult<PairwiseIntersectionEventIds>> + '_,
    > {
        let end_face = face
            .checked_add(1)
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "source-face intersection row index overflowed",
            })?;
        let start =
            self.offsets
                .get(face)
                .copied()
                .ok_or(HypermeshError::SurfaceArrangementFailed {
                    reason: "source-face intersection row is absent",
                })?;
        let end = self.offsets.get(end_face).copied().ok_or(
            HypermeshError::SurfaceArrangementFailed {
                reason: "source-face intersection row terminal is absent",
            },
        )?;
        let events = self.events.get(start as usize..end as usize).ok_or(
            HypermeshError::SurfaceArrangementFailed {
                reason: "source-face intersection row range is invalid",
            },
        )?;
        Ok(events.iter().map(|event| {
            let (kind, index) = decode_intersection_geometry(event.geometry);
            Ok(match kind {
                StoredIntersectionKind::NonCoplanarPoint => {
                    PairwiseIntersectionEventIds::NonCoplanarPoint {
                        point: compact_intersection_index(
                            index.ok_or(HypermeshError::SurfaceArrangementFailed {
                                reason: "point intersection event has no point index",
                            })?,
                            "intersection point event IDs",
                        )?,
                        other_polygon: event.other_polygon,
                    }
                }
                StoredIntersectionKind::NonCoplanarSegment => {
                    PairwiseIntersectionEventIds::NonCoplanarSegment {
                        endpoints: self
                            .segments
                            .get(index.ok_or(HypermeshError::SurfaceArrangementFailed {
                                reason: "segment intersection event has no segment index",
                            })?)
                            .ok_or(HypermeshError::SurfaceArrangementFailed {
                                reason: "intersection event references an absent segment",
                            })?
                            .endpoints,
                        other_polygon: event.other_polygon,
                    }
                }
                StoredIntersectionKind::CoplanarPoint => {
                    PairwiseIntersectionEventIds::CoplanarPoint {
                        point: compact_intersection_index(
                            index.ok_or(HypermeshError::SurfaceArrangementFailed {
                                reason: "point intersection event has no point index",
                            })?,
                            "intersection point event IDs",
                        )?,
                        other_polygon: event.other_polygon,
                    }
                }
                StoredIntersectionKind::CoplanarSegment => {
                    PairwiseIntersectionEventIds::CoplanarSegment {
                        endpoints: self
                            .segments
                            .get(index.ok_or(HypermeshError::SurfaceArrangementFailed {
                                reason: "segment intersection event has no segment index",
                            })?)
                            .ok_or(HypermeshError::SurfaceArrangementFailed {
                                reason: "intersection event references an absent segment",
                            })?
                            .endpoints,
                        other_polygon: event.other_polygon,
                    }
                }
                StoredIntersectionKind::CoplanarOverlap => {
                    PairwiseIntersectionEventIds::CoplanarOverlap {
                        other_polygon: event.other_polygon,
                    }
                }
            })
        }))
    }

    /// Borrow an affine point and its canonical recipe together. An absent point or
    /// missing recipe fails corefinement even if the event row itself decoded.
    pub(crate) fn construction_point(
        &self,
        point: u32,
    ) -> HypermeshResult<(&Point3, &ConstructionVertexIdentity)> {
        let index = point as usize;
        let point = self
            .points
            .get(index)
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "intersection event references an absent construction point",
            })?;
        let identity = self
            .point_identities
            .get(index)
            .and_then(Option::as_ref)
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "intersection construction point has no canonical recipe",
            })?;
        Ok((point, identity))
    }

    /// Moves the source-face pair facts out of the graph, leaving its
    /// construction points and events for corefinement.
    pub(crate) fn take_face_pair_facts(&mut self) -> SourceFacePairFacts {
        SourceFacePairFacts {
            radially_separated: std::mem::take(&mut self.radially_separated_face_pair_keys),
            coplanar: std::mem::take(&mut self.coplanar_face_pair_keys),
            distinct_planes: std::mem::take(&mut self.distinct_plane_face_pair_keys),
        }
    }
}

/// One recipe-to-point binding in a fingerprint chain. Full recipe equality decides a hit.
struct ConstructionPointAlias {
    /// Structural recipe checked after the fingerprint matches.
    identity: ConstructionVertexIdentity,
    /// Affine point table index shared by equivalent constructions.
    point: u32,
    /// Earlier binding for this fingerprint, or the all-ones chain terminator.
    next: u32,
}

/// Collect directed contacts and support facts for a fixed face table. The caller abandons
/// the builder on error. Only finishing validates row counts and publishes the graph.
pub(crate) struct PairwiseIntersectionGraphBuilder {
    /// Directed contact count per face, reused as scatter cursors during finalization.
    counts: Box<[u32]>,
    /// Affine positions accumulated by the exact interner.
    points: Vec<Point3>,
    /// Canonical recipe slots kept parallel to the position table.
    point_identities: Vec<Option<ConstructionVertexIdentity>>,
    /// Most recently added binding per recipe fingerprint.
    construction_heads: StorageHashMap<u64, usize>,
    /// All retained recipe bindings, including noncanonical aliases, linked by
    /// fingerprint.
    construction_aliases: Vec<ConstructionPointAlias>,
    /// Shares exact positions without spending policy decisions on symbolic comparison.
    point_interner: PointInterner<()>,
    /// One compact endpoint record per accepted segment pair.
    segments: Vec<PairwiseIntersectionSegment>,
    /// Directed contacts queued before grouping by owner.
    events: Vec<PendingIntersectionEvent>,
    /// Unsorted keys of authored pairs separated by the radial test.
    radially_separated_face_pair_keys: Vec<u64>,
    /// Unsorted keys for common support planes.
    coplanar_face_pair_keys: Vec<u64>,
    /// Unsorted keys for distinct support planes.
    distinct_plane_face_pair_keys: Vec<u64>,
}

impl PairwiseIntersectionGraphBuilder {
    /// Allocate one counter per face and seed radial storage at three slots per two faces,
    /// rounded down. Face count must fit u32. Native reservation refusals retain their
    /// original cause.
    pub(crate) fn new(face_count: usize) -> HypermeshResult<Self> {
        u32::try_from(face_count).map_err(|_| HypermeshError::CapacityOverflow {
            operation: "pairwise intersection face arena",
        })?;
        let mut counts = reserved(face_count, "pairwise intersection face arena")?;
        counts.resize(face_count, 0);
        // A consistently oriented triangle surface ordinarily contributes
        // three face-edge incidences for every two authored adjacencies. This
        // is only a storage seed: nonmanifold inputs may exceed it and retain
        // the same checked growth path.
        let radial_pair_capacity =
            face_count
                .checked_add(face_count / 2)
                .ok_or(HypermeshError::CapacityOverflow {
                    operation: "radially separated source-face pairs",
                })?;
        let radially_separated_face_pair_keys =
            reserved(radial_pair_capacity, "radially separated source-face pairs")?;
        Ok(Self {
            counts: counts.into_boxed_slice(),
            points: Vec::new(),
            point_identities: Vec::new(),
            construction_heads: StorageHashMap::default(),
            construction_aliases: Vec::new(),
            point_interner: PointInterner::new_exact_unreserved(),
            segments: Vec::new(),
            events: Vec::new(),
            radially_separated_face_pair_keys,
            coplanar_face_pair_keys: Vec::new(),
            distinct_plane_face_pair_keys: Vec::new(),
        })
    }

    /// Record a decided common or distinct plane relation for two different in-range
    /// faces. Later finalization removes repeated keys within each list.
    fn append_face_plane_relation(
        &mut self,
        left: usize,
        right: usize,
        coplanar: bool,
    ) -> HypermeshResult<()> {
        let pair = source_face_pair_key(self.face_id(left)?, self.face_id(right)?)
            .ok_or(invalid_contact("intersection requires two distinct faces"))?;
        let keys = if coplanar {
            &mut self.coplanar_face_pair_keys
        } else {
            &mut self.distinct_plane_face_pair_keys
        };
        reserve_more(keys, 1, "source-face plane relations")?;
        keys.push(pair);
        Ok(())
    }

    /// Retain a proved radial separation for distinct source faces. Storage grows beyond
    /// the triangle adjacency estimate when needed.
    fn append_radially_separated_face_pair(
        &mut self,
        left: usize,
        right: usize,
    ) -> HypermeshResult<()> {
        let pair = source_face_pair_key(self.face_id(left)?, self.face_id(right)?)
            .ok_or(invalid_contact("intersection requires two distinct faces"))?;
        reserve_more(
            &mut self.radially_separated_face_pair_keys,
            1,
            "radially separated source-face pairs",
        )?;
        self.radially_separated_face_pair_keys.push(pair);
        Ok(())
    }

    /// Reject a missing face as inconsistent incidence. Only an ID that
    /// cannot fit in the compact representation exceeds capacity.
    fn face_id(&self, face: usize) -> HypermeshResult<u32> {
        if face >= self.counts.len() {
            return Err(invalid_contact("intersection references a missing face"));
        }
        u32::try_from(face).map_err(|_| HypermeshError::CapacityOverflow {
            operation: "pairwise intersection face ID",
        })
    }

    /// Reserve space for more directed events only if the total still fits the terminal
    /// u32 offset.
    fn reserve_events(&mut self, additional: usize) -> HypermeshResult<()> {
        let new_len = self
            .events
            .len()
            .checked_add(additional)
            .filter(|&len| len <= u32::MAX as usize)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "pairwise intersection graph",
            })?;
        debug_assert!(new_len >= self.events.len());
        reserve_more(&mut self.events, additional, "pairwise intersection graph")
    }

    /// Keep every new segment index below the reserved 30-bit payload before attempting
    /// growth.
    fn reserve_segments(&mut self, additional: usize) -> HypermeshResult<()> {
        self.segments
            .len()
            .checked_add(additional)
            .filter(|&len| len <= INTERSECTION_EVENT_INDEX_LIMIT)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "pairwise intersection segment arena",
            })?;
        reserve_more(
            &mut self.segments,
            additional,
            "pairwise intersection segment arena",
        )
    }

    /// Check that adding directed events to an already validated face cannot overflow its
    /// counter.
    fn check_row_capacity(&self, face: usize, additional: u32) -> HypermeshResult<()> {
        self.counts[face]
            .checked_add(additional)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "pairwise intersection graph row",
            })?;
        Ok(())
    }

    /// Increment a checked row and enqueue a directed contact. The caller has checked both
    /// IDs and reserved space for the event.
    fn append_prechecked(&mut self, face: usize, face_id: u32, other_polygon: u32, geometry: u32) {
        self.counts[face] += 1;
        self.events.push(PendingIntersectionEvent {
            face: face_id,
            other_polygon,
            geometry,
        });
    }

    /// Queue a single directed test event after checking the owner and row size.
    /// Finalization checks its adjacent face and geometry.
    #[cfg(test)]
    fn append(&mut self, face: usize, other_polygon: u32, geometry: u32) -> HypermeshResult<()> {
        let face_id = self.face_id(face)?;
        self.check_row_capacity(face, 1)?;
        self.reserve_events(1)?;
        self.append_prechecked(face, face_id, other_polygon, geometry);
        Ok(())
    }

    /// Build a one-way overlap fixture after checking both face indices.
    #[cfg(test)]
    pub(crate) fn append_coplanar_overlap(
        &mut self,
        face: usize,
        other_polygon_idx: usize,
    ) -> HypermeshResult<()> {
        let other_polygon = self.face_id(other_polygon_idx)?;
        self.append(face, other_polygon, COPLANAR_OVERLAP_EVENT)
    }

    /// Enqueue a reciprocal cut for test coordinates without binding recipes.
    #[cfg(test)]
    pub(crate) fn append_non_coplanar_segment_pair(
        &mut self,
        left: usize,
        right: usize,
        v0: Point3,
        v1: Point3,
    ) -> HypermeshResult<()> {
        self.append_constructed_segment_pair(
            left,
            right,
            ConstructedIntersectionSegment {
                v0: ConstructedIntersectionPoint {
                    point: v0,
                    identity: None,
                },
                v1: ConstructedIntersectionPoint {
                    point: v1,
                    identity: None,
                },
            },
            StoredIntersectionKind::NonCoplanarSegment,
        )
    }

    /// Supply an unlabelled endpoint pair for a reciprocal coplanar segment fixture.
    #[cfg(test)]
    pub(crate) fn append_coplanar_segment_pair(
        &mut self,
        left: usize,
        right: usize,
        v0: Point3,
        v1: Point3,
    ) -> HypermeshResult<()> {
        self.append_constructed_segment_pair(
            left,
            right,
            ConstructedIntersectionSegment {
                v0: ConstructedIntersectionPoint {
                    point: v0,
                    identity: None,
                },
                v1: ConstructedIntersectionPoint {
                    point: v1,
                    identity: None,
                },
            },
            StoredIntersectionKind::CoplanarSegment,
        )
    }

    /// Reserve for two directed events and up to two new points. Reject a self-pair or
    /// endpoints interned to one ID. Both rows use one segment record.
    fn append_constructed_segment_pair(
        &mut self,
        left: usize,
        right: usize,
        segment: ConstructedIntersectionSegment,
        kind: StoredIntersectionKind,
    ) -> HypermeshResult<()> {
        debug_assert!(matches!(
            kind,
            StoredIntersectionKind::NonCoplanarSegment | StoredIntersectionKind::CoplanarSegment
        ));
        if left == right {
            return Err(invalid_contact("intersection requires two distinct faces"));
        }
        let left_id = self.face_id(left)?;
        let right_id = self.face_id(right)?;
        self.check_row_capacity(left, 1)?;
        self.check_row_capacity(right, 1)?;
        self.reserve_segments(1)?;
        self.reserve_events(2)?;
        self.points
            .len()
            .checked_add(2)
            .filter(|&len| len <= INTERSECTION_EVENT_INDEX_LIMIT)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "pairwise intersection point arena",
            })?;
        let endpoints = self.intern_constructed_point_pair([segment.v0, segment.v1])?;
        if endpoints[0] == endpoints[1] {
            return Err(invalid_contact(
                "intersection segment has coincident endpoint IDs",
            ));
        }
        debug_assert!(
            endpoints
                .iter()
                .all(|&point| point < INTERSECTION_EVENT_INDEX_LIMIT)
        );
        let endpoints = endpoints.map(|point| {
            u32::try_from(point).expect("intersection point capacity was checked before insertion")
        });
        let geometry = encode_intersection_geometry(kind, self.segments.len())?;
        self.segments
            .push(PairwiseIntersectionSegment { endpoints });
        self.append_prechecked(left, left_id, right_id, geometry);
        self.append_prechecked(right, right_id, left_id, geometry);
        Ok(())
    }

    /// Create a reciprocal point contact across distinct planes without a construction
    /// recipe for tests.
    #[cfg(test)]
    pub(crate) fn append_non_coplanar_point_pair(
        &mut self,
        left: usize,
        right: usize,
        point: Point3,
    ) -> HypermeshResult<()> {
        self.append_constructed_point_pair(
            left,
            right,
            ConstructedIntersectionPoint {
                point,
                identity: None,
            },
            StoredIntersectionKind::NonCoplanarPoint,
        )
    }

    /// Create a reciprocal coplanar point fixture without a construction recipe.
    #[cfg(test)]
    pub(crate) fn append_coplanar_point_pair(
        &mut self,
        left: usize,
        right: usize,
        point: Point3,
    ) -> HypermeshResult<()> {
        self.append_constructed_point_pair(
            left,
            right,
            ConstructedIntersectionPoint {
                point,
                identity: None,
            },
            StoredIntersectionKind::CoplanarPoint,
        )
    }

    /// Queue the same point reference on two distinct face rows. Check space for a new
    /// point before attempting structural reuse.
    fn append_constructed_point_pair(
        &mut self,
        left: usize,
        right: usize,
        point: ConstructedIntersectionPoint,
        kind: StoredIntersectionKind,
    ) -> HypermeshResult<()> {
        debug_assert!(matches!(
            kind,
            StoredIntersectionKind::NonCoplanarPoint | StoredIntersectionKind::CoplanarPoint
        ));
        if left == right {
            return Err(invalid_contact("intersection requires two distinct faces"));
        }
        let left_id = self.face_id(left)?;
        let right_id = self.face_id(right)?;
        self.check_row_capacity(left, 1)?;
        self.check_row_capacity(right, 1)?;
        self.reserve_events(2)?;
        self.points
            .len()
            .checked_add(1)
            .filter(|&len| len <= INTERSECTION_EVENT_INDEX_LIMIT)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "pairwise intersection point arena",
            })?;
        let point = self.intern_constructed_point(point)?;
        let geometry = encode_intersection_geometry(kind, point)?;
        self.append_prechecked(left, left_id, right_id, geometry);
        self.append_prechecked(right, right_id, left_id, geometry);
        Ok(())
    }

    /// Reserve canonical slots and, for labelled inputs, fingerprint heads and alias
    /// links. The point interner manages position storage separately.
    fn reserve_construction_points(
        &mut self,
        additional_points: usize,
        additional_identities: usize,
    ) -> HypermeshResult<()> {
        /// All three tables support the same recipe insertion.
        const OPERATION: &str = "pairwise intersection construction arena";
        reserve_more(&mut self.point_identities, additional_points, OPERATION)?;
        if additional_identities == 0 {
            return Ok(());
        }
        reserve_entries(
            &mut self.construction_heads,
            additional_identities,
            OPERATION,
        )?;
        reserve_more(
            &mut self.construction_aliases,
            additional_identities,
            OPERATION,
        )
    }

    /// Follow the fingerprint chain to an equal recipe. Missing recipes or unmatched
    /// identities give no hit. Broken links and conflicting rational coordinates
    /// are arrangement failures.
    fn structurally_interned_point(
        &self,
        point: &ConstructedIntersectionPoint,
    ) -> HypermeshResult<Option<usize>> {
        let Some(identity) = point.identity.as_ref() else {
            return Ok(None);
        };
        let fingerprint = construction_identity_fingerprint(identity);
        let mut alias = self.construction_heads.get(&fingerprint).copied();
        while let Some(index) = alias {
            let entry = self
                .construction_aliases
                .get(index)
                .ok_or(invalid_contact("construction alias is missing"))?;
            if &entry.identity == identity {
                let point_index = entry.point as usize;
                let existing = self.points.get(point_index).ok_or(invalid_contact(
                    "construction alias references a missing point",
                ))?;
                if exact_rational_points_contradict(existing, &point.point) {
                    return Err(invalid_contact(
                        "one construction identity has conflicting rational coordinates",
                    ));
                }
                return Ok(Some(point_index));
            }
            alias = (entry.next != u32::MAX).then_some(entry.next as usize);
        }
        Ok(None)
    }

    /// Append the next canonical slot or keep the least recipe for a reused point. Link
    /// each supplied recipe into the fingerprint table so a noncanonical alias remains
    /// usable.
    fn record_constructed_point(
        &mut self,
        index: usize,
        identity: Option<ConstructionVertexIdentity>,
    ) -> HypermeshResult<()> {
        if index >= self.point_identities.len() {
            if index != self.point_identities.len() || index >= self.points.len() {
                return Err(invalid_contact("point identity rows are out of sequence"));
            }
            self.point_identities.push(identity.clone());
        } else if let Some(identity) = identity.as_ref() {
            let canonical = &mut self.point_identities[index];
            if canonical
                .as_ref()
                .is_none_or(|existing| identity < existing)
            {
                *canonical = Some(identity.clone());
            }
        }
        if let Some(identity) = identity {
            let compact = u32::try_from(index).map_err(|_| HypermeshError::CapacityOverflow {
                operation: "pairwise intersection construction arena",
            })?;
            let alias = u32::try_from(self.construction_aliases.len()).map_err(|_| {
                HypermeshError::CapacityOverflow {
                    operation: "pairwise intersection construction arena",
                }
            })?;
            let fingerprint = construction_identity_fingerprint(&identity);
            let next = self
                .construction_heads
                .insert(fingerprint, alias as usize)
                .map_or(u32::MAX, |next| {
                    u32::try_from(next)
                        .expect("construction alias capacity is checked before insertion")
                });
            self.construction_aliases.push(ConstructionPointAlias {
                identity,
                point: compact,
                next,
            });
        }
        Ok(())
    }

    /// Try recipe identity first. On a miss, intern the affine value and retain its recipe
    /// if supplied. Symbolic values need no new equality predicate.
    fn intern_constructed_point(
        &mut self,
        point: ConstructedIntersectionPoint,
    ) -> HypermeshResult<usize> {
        if let Some(index) = self.structurally_interned_point(&point)? {
            return Ok(index);
        }
        self.reserve_construction_points(1, point.identity.is_some() as usize)?;
        let identity = point.identity;
        let index = self
            .point_interner
            .intern_exact_or_append(&mut self.points, point.point)?;
        self.record_constructed_point(index, identity)?;
        Ok(index)
    }

    /// Reuse known recipes before interning the remaining endpoints. A shared new recipe
    /// binds both endpoints to one point unless their rational values contradict it.
    fn intern_constructed_point_pair(
        &mut self,
        points: [ConstructedIntersectionPoint; 2],
    ) -> HypermeshResult<[usize; 2]> {
        let structural = [
            self.structurally_interned_point(&points[0])?,
            self.structurally_interned_point(&points[1])?,
        ];
        let [first_point, second_point] = points;
        match structural {
            [Some(first), Some(second)] => return Ok([first, second]),
            [Some(first), None] => {
                return Ok([first, self.intern_constructed_point(second_point)?]);
            }
            [None, Some(second)] => {
                return Ok([self.intern_constructed_point(first_point)?, second]);
            }
            [None, None] => {}
        }
        if first_point.identity.is_some() && first_point.identity == second_point.identity {
            let second_materialization = second_point.point;
            let first = self.intern_constructed_point(first_point)?;
            if exact_rational_points_contradict(&self.points[first], &second_materialization) {
                return Err(invalid_contact(
                    "one construction identity has conflicting rational coordinates",
                ));
            }
            return Ok([first, first]);
        }

        let identity_count =
            first_point.identity.is_some() as usize + second_point.identity.is_some() as usize;
        self.reserve_construction_points(2, identity_count)?;
        let ConstructedIntersectionPoint {
            point: first_materialization,
            identity: first_identity,
        } = first_point;
        let ConstructedIntersectionPoint {
            point: second_materialization,
            identity: second_identity,
        } = second_point;
        let endpoints = self.point_interner.intern_exact_pair_or_append(
            &mut self.points,
            [first_materialization, second_materialization],
        )?;
        self.record_constructed_point(endpoints[0], first_identity)?;
        self.record_constructed_point(endpoints[1], second_identity)?;
        Ok(endpoints)
    }

    /// Append reciprocal area-overlap markers after validating two distinct rows and
    /// reserving both events. No explicit overlap polygon is stored.
    pub(crate) fn append_coplanar_overlap_pair(
        &mut self,
        left: usize,
        right: usize,
    ) -> HypermeshResult<()> {
        if left == right {
            return Err(invalid_contact("intersection requires two distinct faces"));
        }
        let left_id = self.face_id(left)?;
        let right_id = self.face_id(right)?;
        self.check_row_capacity(left, 1)?;
        self.check_row_capacity(right, 1)?;
        self.reserve_events(2)?;
        self.append_prechecked(left, left_id, right_id, COPLANAR_OVERLAP_EVENT);
        self.append_prechecked(right, right_id, left_id, COPLANAR_OVERLAP_EVENT);
        Ok(())
    }

    /// Consume the builder, sort and deduplicate each fact table, then scatter contacts in
    /// discovery order using checked prefix sums. Inconsistent counts and absent geometry
    /// abort the arrangement before publication.
    pub(crate) fn finish(self) -> HypermeshResult<PairwiseIntersectionGraph> {
        let Self {
            mut counts,
            points,
            point_identities,
            construction_heads,
            construction_aliases,
            point_interner,
            segments,
            events,
            mut radially_separated_face_pair_keys,
            mut coplanar_face_pair_keys,
            mut distinct_plane_face_pair_keys,
        } = self;
        drop(point_interner);
        drop(construction_heads);
        drop(construction_aliases);
        if point_identities.len() != points.len() {
            return Err(invalid_contact("point and identity counts differ"));
        }
        for keys in [
            &mut radially_separated_face_pair_keys,
            &mut coplanar_face_pair_keys,
            &mut distinct_plane_face_pair_keys,
        ] {
            keys.sort_unstable();
            keys.dedup();
        }

        let offset_capacity =
            counts
                .len()
                .checked_add(1)
                .ok_or(HypermeshError::CapacityOverflow {
                    operation: "pairwise intersection graph offsets",
                })?;
        let mut offsets = reserved(offset_capacity, "pairwise intersection graph offsets")?;
        offsets.push(0u32);
        for &count in counts.iter() {
            let next = offsets.last().copied().unwrap().checked_add(count).ok_or(
                HypermeshError::CapacityOverflow {
                    operation: "pairwise intersection graph offsets",
                },
            )?;
            offsets.push(next);
        }
        if offsets.last().copied().unwrap_or(0) as usize != events.len() {
            return Err(invalid_contact(
                "intersection row counts disagree with event count",
            ));
        }

        let mut ordered = reserved(events.len(), "pairwise intersection graph rows")?;
        ordered.resize(
            events.len(),
            PairwiseIntersectionEvent {
                other_polygon: 0,
                geometry: COPLANAR_OVERLAP_EVENT,
            },
        );
        for (face, cursor) in counts.iter_mut().enumerate() {
            *cursor = offsets[face];
        }
        for event in events {
            let face = event.face as usize;
            if face >= counts.len()
                || event.other_polygon as usize >= counts.len()
                || !intersection_geometry_exists(event.geometry, &points, &segments)
            {
                return Err(invalid_contact(
                    "intersection event references a missing face or geometry",
                ));
            }
            let cursor = &mut counts[face];
            if *cursor >= offsets[face + 1] {
                return Err(invalid_contact("intersection row exceeds its event count"));
            }
            ordered[*cursor as usize] = PairwiseIntersectionEvent {
                other_polygon: event.other_polygon,
                geometry: event.geometry,
            };
            *cursor += 1;
        }
        if counts
            .iter()
            .enumerate()
            .any(|(face, &cursor)| cursor != offsets[face + 1])
        {
            return Err(invalid_contact("intersection row is missing events"));
        }

        Ok(PairwiseIntersectionGraph {
            offsets: offsets.into_boxed_slice(),
            points,
            point_identities,
            segments,
            events: ordered,
            radially_separated_face_pair_keys: radially_separated_face_pair_keys.into_boxed_slice(),
            coplanar_face_pair_keys: coplanar_face_pair_keys.into_boxed_slice(),
            distinct_plane_face_pair_keys: distinct_plane_face_pair_keys.into_boxed_slice(),
        })
    }
}

/// Intersect two closed convex polygons, including shared vertices and edges.
///
/// Materialize both vertex cycles before checking for empty operands.
/// Nonempty results carry `other_polygon_idx` unchanged, even if it differs
/// from the second polygon’s own index. A positive-area overlap identifies
/// the other polygon without constructing the overlap boundary.
///
/// The outcome records any terminal approximation used for this query.
/// Vertex construction, unresolved predicates, inconsistent geometry and
/// failed work buffer reservations can return an error instead of a contact.
pub fn intersect_polygons(
    context: &MeshContext,
    polygon: &ConvexPolygon,
    other: &ConvexPolygon,
    other_polygon_idx: usize,
) -> HypermeshResult<MeshOutcome<PairwiseIntersection>> {
    let decisions = DecisionContext::new(context);
    let polygon_vertices = polygon.vertices_decision(&decisions)?;
    let other_vertices = other.vertices_decision(&decisions)?;
    let intersection = intersect_polygons_with_vertices(
        &decisions,
        polygon,
        &polygon_vertices,
        other,
        &other_vertices,
        other_polygon_idx,
    )?;
    Ok(decisions.finish(intersection))
}

/// Adapt the public query’s two materialized vertex cycles to the pair
/// classifier. Use fresh scratch, omit internal plane labels and keep
/// authored shared points in the closed-set result.
pub(crate) fn intersect_polygons_with_vertices(
    decisions: &DecisionContext,
    polygon: &ConvexPolygon,
    polygon_vertices: &[Point3],
    other: &ConvexPolygon,
    other_vertices: &[Point3],
    other_polygon_idx: usize,
) -> HypermeshResult<PairwiseIntersection> {
    let mut scratch = PairwiseIntersectionScratch::default();
    intersect_polygons_with_vertices_constructed(
        decisions,
        polygon,
        polygon_vertices,
        None,
        other,
        other_vertices,
        None,
        false,
        &mut scratch,
    )
    .map(|intersection| intersection.into_public(other_polygon_idx))
}

/// The supplied row must be the materialized vertex cycle of `polygon`, as
/// required by every retained-vertex intersection entry point.
#[inline]
fn classify_polygon_vertex_decision(
    decisions: &DecisionContext,
    polygon: &ConvexPolygon,
    vertices: &[Point3],
    vertex: usize,
    plane: &Plane,
) -> HypermeshResult<Classification> {
    let point = vertices
        .get(vertex)
        .ok_or(invalid_contact("polygon vertex is missing from its cycle"))?;
    match polygon.known_vertex_predicate_query(vertex) {
        Some(query) => classify_point_with_rational_query_decision(decisions, point, plane, query),
        None => classify_point_decision(decisions, point, plane),
    }
}

/// Classifies through one point/plane schedule already shared by the current
/// polygon-pair walk.
#[inline]
fn classify_polygon_vertex_with_plane_predicate_decision(
    decisions: &DecisionContext,
    polygon: &ConvexPolygon,
    vertices: &[Point3],
    vertex: usize,
    plane_predicate: &PointPlanePredicate<'_>,
) -> HypermeshResult<Classification> {
    let point = vertices
        .get(vertex)
        .ok_or(invalid_contact("polygon vertex is missing from its cycle"))?;
    plane_predicate.classify(
        decisions,
        point,
        polygon.known_vertex_predicate_query(vertex),
    )
}

/// Classify the triangle’s three vertices against a shared plane predicate, reusing a
/// supplied on-plane incidence. Stop on the first required decision error.
#[inline]
fn classify_triangle_vertices_with_plane_predicate_decision(
    decisions: &DecisionContext,
    polygon: &ConvexPolygon,
    vertices: &[Point3],
    retained_on_plane: Option<usize>,
    plane_predicate: &PointPlanePredicate<'_>,
) -> HypermeshResult<[Classification; 3]> {
    let mut classes = [Classification::On; 3];
    for (vertex, class) in classes.iter_mut().enumerate() {
        if retained_on_plane == Some(vertex) {
            continue;
        }
        *class = classify_polygon_vertex_with_plane_predicate_decision(
            decisions,
            polygon,
            vertices,
            vertex,
            plane_predicate,
        )?;
    }
    Ok(classes)
}

/// Probe the two remaining corners of a triangle without permitting a terminal
/// approximation. Decline on a missing position or unresolved sign.
#[inline]
fn probe_triangle_vertices_with_plane_predicate_strict(
    decisions: &DecisionContext,
    polygon: &ConvexPolygon,
    vertices: &[Point3],
    retained_on_plane: usize,
    plane_predicate: &PointPlanePredicate<'_>,
) -> Option<[Classification; 3]> {
    let mut classes = [Classification::On; 3];
    for (vertex, class) in classes.iter_mut().enumerate() {
        if retained_on_plane == vertex {
            continue;
        }
        *class = plane_predicate.probe_strict(
            decisions,
            vertices.get(vertex)?,
            polygon.known_vertex_predicate_query(vertex),
        )?;
    }
    Some(classes)
}

/// Result of checking whether an authored shared vertex accounts for a triangle pair’s
/// entire intersection.
enum RetainedSharedVertexSchedule {
    /// Use ordinary polygon classification without reusing partial probes.
    Unavailable,
    /// The shared point is the entire contact and can be omitted from arrangement events.
    PointOnly,
    /// Both sign triples are available for the ordinary intersection pass.
    Classified(
        /// Left vertices against the right support followed by the reverse test.
        [[Classification; 3]; 2],
    ),
}

/// Reset the pair buffers, test for empty operands and dispatch by support-plane relation.
/// Only the arrangement path can suppress a proved shared source point. Both materialized
/// cycles must match their polygons.
fn intersect_polygons_with_vertices_constructed<'point>(
    decisions: &DecisionContext,
    polygon: &'point ConvexPolygon,
    polygon_vertices: &'point [Point3],
    polygon_support_identity: Option<ConstructionPlaneIdentity>,
    other: &'point ConvexPolygon,
    other_vertices: &'point [Point3],
    other_support_identity: Option<ConstructionPlaneIdentity>,
    // Arrangement graph construction may omit an authored shared point after
    // the ordinary support classifications prove that it is the whole
    // intersection. Public closed-set intersection callers always pass false.
    omit_authored_shared_point: bool,
    scratch: &mut PairwiseIntersectionScratch<'point>,
) -> HypermeshResult<ConstructedPairwiseIntersection> {
    scratch.coplanar_points.clear();
    scratch.coplanar_classifications.clear();
    scratch.coplanar_queries.clear();
    scratch.coplanar_plane_predicates.clear();
    if polygon.vertex_count() == 0 || other.vertex_count() == 0 {
        return Ok(ConstructedPairwiseIntersection::Disjoint);
    }
    let polygon_support = polygon.support_plane();
    let other_support = other.support_plane();
    let retained_triangle_classes = if omit_authored_shared_point {
        match retained_shared_vertex_schedule(
            decisions,
            polygon,
            polygon_vertices,
            polygon_support,
            other,
            other_vertices,
            other_support,
        )? {
            RetainedSharedVertexSchedule::Unavailable => None,
            RetainedSharedVertexSchedule::PointOnly => {
                crate::trace_dispatch!("pairwise-intersection", "known-shared-vertex");
                return Ok(ConstructedPairwiseIntersection::Disjoint);
            }
            RetainedSharedVertexSchedule::Classified(classes) => Some(classes),
        }
    } else {
        None
    };
    let Some(support_line_axis) =
        support_line_order_axis(decisions, polygon_support, other_support)?
    else {
        let retain_construction =
            polygon_support_identity.is_some() && other_support_identity.is_some();
        crate::trace_dispatch!("intersect-polygons", "parallel-supports");
        return if classify_polygon_vertex_decision(
            decisions,
            other,
            other_vertices,
            0,
            polygon_support,
        )? == Classification::On
        {
            intersect_coplanar_constructed(
                decisions,
                polygon,
                polygon_vertices,
                other,
                other_vertices,
                retain_construction,
                scratch,
            )
        } else {
            Ok(ConstructedPairwiseIntersection::Disjoint)
        };
    };

    intersect_nonparallel_polygons_constructed(
        decisions,
        polygon,
        polygon_vertices,
        polygon_support_identity,
        other,
        other_vertices,
        other_support_identity,
        retained_triangle_classes,
        support_line_axis,
    )
}

/// Clip the closed slices on the common support line. For two triangles, try the forward
/// separator before preparing the reverse schedule and reuse the decided signs when
/// collecting crossings.
fn intersect_nonparallel_polygons_constructed<'point>(
    decisions: &DecisionContext,
    polygon: &'point ConvexPolygon,
    polygon_vertices: &'point [Point3],
    polygon_support_identity: Option<ConstructionPlaneIdentity>,
    other: &'point ConvexPolygon,
    other_vertices: &'point [Point3],
    other_support_identity: Option<ConstructionPlaneIdentity>,
    retained_triangle_classes: Option<[[Classification; 3]; 2]>,
    support_line_axis: SupportLineAxis,
) -> HypermeshResult<ConstructedPairwiseIntersection> {
    let polygon_support = polygon.support_plane();
    let other_support = other.support_plane();
    let other_support_predicate = PointPlanePredicate::new(decisions, other_support);
    // A closed triangle reaches a plane only through an on-plane vertex or a
    // pair of vertices on opposite sides. Certifying this symmetric support
    // separator before constructing crossings avoids exact points that the
    // other direction would later reject. Ordinary successful triangle pairs
    // need all six classifications. A retained source incidence can supply
    // the two exact on-plane facts and four certified strict probes instead;
    // those same facts may prove that the complete slice is the shared vertex.
    let polygon_classes = if polygon_vertices.len() == 3 && other_vertices.len() == 3 {
        let polygon_classes = if let Some(classes) = retained_triangle_classes {
            classes[0]
        } else {
            classify_triangle_vertices_with_plane_predicate_decision(
                decisions,
                polygon,
                polygon_vertices,
                None,
                &other_support_predicate,
            )?
        };
        if !triangle_reaches_plane(polygon_classes) {
            crate::trace_dispatch!("intersect-polygons", "separating-support-plane");
            return Ok(ConstructedPairwiseIntersection::Disjoint);
        }
        Some(polygon_classes)
    } else {
        None
    };

    // Do not look up the reverse plane filter until the forward separator has
    // passed. A rejected triangle pair has no reverse predicates to schedule.
    let polygon_support_predicate = PointPlanePredicate::new(decisions, polygon_support);
    let triangle_classes = if let Some(polygon_classes) = polygon_classes {
        let other_classes = if let Some(classes) = retained_triangle_classes {
            classes[1]
        } else {
            classify_triangle_vertices_with_plane_predicate_decision(
                decisions,
                other,
                other_vertices,
                None,
                &polygon_support_predicate,
            )?
        };
        if !triangle_reaches_plane(other_classes) {
            crate::trace_dispatch!("intersect-polygons", "separating-support-plane");
            return Ok(ConstructedPairwiseIntersection::Disjoint);
        }
        Some([polygon_classes, other_classes])
    } else {
        None
    };

    crate::trace_dispatch!("intersect-polygons", "support-line-slice-forward");
    let polygon_span = collect_polygon_plane_slice(
        decisions,
        polygon,
        polygon_vertices,
        triangle_classes.as_ref().map(|classes| &classes[0]),
        other_support,
        &other_support_predicate,
        other,
        other_support_identity,
        support_line_axis,
        false,
    )?;

    crate::trace_dispatch!("intersect-polygons", "support-line-slice-reverse");
    let other_span = collect_polygon_plane_slice(
        decisions,
        other,
        other_vertices,
        triangle_classes.as_ref().map(|classes| &classes[1]),
        polygon_support,
        &polygon_support_predicate,
        polygon,
        polygon_support_identity,
        support_line_axis,
        true,
    )?;
    intersect_deferred_spans(decisions, polygon_span, other_span)
}

/// Operation-local affine vertices in one checked face-indexed range arena.
///
/// Retained points are cloned structurally and derived points use the caller's
/// policy-aware decision context. The arena records no topology conclusion.
struct PolygonVertexArena {
    /// Start of each face’s vertex cycle plus the final point count. Empty cycles have
    /// repeated offsets.
    offsets: Vec<u32>,
    /// Affine vertices in face order and then boundary order, including repeated
    /// occurrences on adjacent faces.
    points: Vec<Point3>,
}

impl PolygonVertexArena {
    /// Check the face and combined vertex counts against u32 and reserve both tables
    /// before obtaining coordinates. Reuse retained cycles or solve missing vertices
    /// through the shared decision context.
    fn build(decisions: &DecisionContext, polygons: &[ConvexPolygon]) -> HypermeshResult<Self> {
        u32::try_from(polygons.len()).map_err(|_| HypermeshError::CapacityOverflow {
            operation: "pairwise polygon vertex face arena",
        })?;
        let offset_capacity =
            polygons
                .len()
                .checked_add(1)
                .ok_or(HypermeshError::CapacityOverflow {
                    operation: "pairwise polygon vertex offsets",
                })?;
        let point_capacity = polygons
            .iter()
            .try_fold(0usize, |total, polygon| {
                total.checked_add(polygon.vertex_count())
            })
            .filter(|&total| total <= u32::MAX as usize)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "pairwise polygon vertex arena",
            })?;

        let mut offsets = reserved(offset_capacity, "pairwise polygon vertex offsets")?;
        let mut points = reserved(point_capacity, "pairwise polygon vertex arena")?;
        offsets.push(0);

        for polygon in polygons {
            if let Some(vertices) = polygon.known_vertices.as_ref() {
                points.extend(vertices.iter().cloned());
            } else {
                for index in 0..polygon.vertex_count() {
                    points.push(polygon.vertex_point_decision(decisions, index)?);
                }
            }
            offsets.push(
                u32::try_from(points.len())
                    .expect("pairwise polygon vertex capacity was checked before construction"),
            );
        }
        debug_assert_eq!(points.len(), point_capacity);
        Ok(Self { offsets, points })
    }

    /// Borrow one cycle, possibly empty. A missing row or invalid offset
    /// range indicates inconsistent arrangement storage.
    fn row(&self, polygon: usize) -> HypermeshResult<&[Point3]> {
        let next = polygon
            .checked_add(1)
            .ok_or(invalid_contact("polygon vertex row is missing"))?;
        let start = self
            .offsets
            .get(polygon)
            .copied()
            .ok_or(invalid_contact("polygon vertex row is missing"))? as usize;
        let end = self
            .offsets
            .get(next)
            .copied()
            .ok_or(invalid_contact("polygon vertex row is missing"))? as usize;
        self.points
            .get(start..end)
            .ok_or(invalid_contact("polygon vertex range exceeds its arena"))
    }
}

/// Build symmetric contact rows by streaming candidates in hierarchy order.
/// The hierarchy must index these polygons in the same order. Only its
/// length is checked here. Embedded flags must certify the corresponding
/// source meshes. Intrinsic shared features can be omitted, with radial
/// and plane facts retained separately where available.
///
/// The decision context carries the operation’s certainty. A failed
/// candidate prevents publication, even if earlier contacts were stored.
pub(crate) fn pairwise_intersections_by_polygon_from_bvh(
    decisions: &DecisionContext,
    polygons: &[ConvexPolygon],
    certified_embedded_inputs: &[bool],
    bvh: &ExactBvh,
) -> HypermeshResult<PairwiseIntersectionGraph> {
    if bvh.len() != polygons.len() {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "intersection hierarchy and source-face counts differ",
        });
    }
    let mut graph = PairwiseIntersectionGraphBuilder::new(polygons.len())?;
    let groups = embedded_input_exclusion_groups(polygons, certified_embedded_inputs, &mut graph)?;
    let vertices = PolygonVertexArena::build(decisions, polygons)?;
    let mut scratch = PairwiseIntersectionScratch::default();
    let mut failure = None;

    bvh.intersect_self_candidates_excluding_decision(
        decisions,
        groups.as_deref(),
        |global_i, global_j| {
            if failure.is_some() {
                return;
            }
            if let Err(error) = append_pairwise_intersection(
                decisions,
                polygons,
                &vertices,
                certified_embedded_inputs,
                &mut graph,
                &mut scratch,
                global_i,
                global_j,
            ) {
                failure = Some(error);
            }
        },
    )?;
    if let Some(error) = failure {
        return Err(error);
    }
    graph.finish()
}

/// Exclusion groups for the broad phase: each certified embedded input whose
/// triangles all keep their source vertex identities is one group, and its
/// radially separated pairs are recorded here from those identities.
///
/// Distinct triangles of such an input meet only in shared vertices or
/// edges, so the only fact a pairwise test of two of them contributes is the
/// radial separation of two that traverse a shared edge in opposite
/// directions. Recording it from edge adjacency gives the same facts as
/// testing every pair with overlapping bounds, without exact bounds tests
/// that grow with the input.
fn embedded_input_exclusion_groups(
    polygons: &[ConvexPolygon],
    certified_embedded_inputs: &[bool],
    graph: &mut PairwiseIntersectionGraphBuilder,
) -> HypermeshResult<Option<Vec<u32>>> {
    if !certified_embedded_inputs.contains(&true) {
        return Ok(None);
    }
    /// Both tables track which source-face pairs the hierarchy may skip.
    const OPERATION: &str = "embedded input exclusion groups";
    let overflow = || HypermeshError::CapacityOverflow {
        operation: OPERATION,
    };
    let mut groups = reserved(polygons.len(), OPERATION)?;
    groups.resize(polygons.len(), crate::bvh::NO_EXCLUSION_GROUP);
    for (mesh, _) in certified_embedded_inputs
        .iter()
        .enumerate()
        .filter(|(_, certified)| **certified)
    {
        let group = u32::try_from(mesh).map_err(|_| overflow())?;
        let members = polygons
            .iter()
            .enumerate()
            .filter(|(_, polygon)| usize::try_from(polygon.mesh_index).ok() == Some(mesh));
        // Directed source edges `(from, to, polygon)`; a mesh with any other
        // polygon keeps the ordinary pairwise tests.
        let edge_count = members
            .clone()
            .count()
            .checked_mul(3)
            .ok_or_else(overflow)?;
        let mut edges = reserved(edge_count, OPERATION)?;
        let mut complete = true;
        for (index, polygon) in members.clone() {
            let index = u32::try_from(index).map_err(|_| overflow())?;
            match polygon.known_source_triangle_identity() {
                Some((identity_mesh, [a, b, c])) if identity_mesh == group => {
                    edges.extend([(a, b, index), (b, c, index), (c, a, index)]);
                }
                _ => {
                    complete = false;
                    break;
                }
            }
        }
        if !complete {
            continue;
        }
        edges.sort_unstable();
        for &(from, to, index) in &edges {
            let start = edges.partition_point(|&(f, t, _)| (f, t) < (to, from));
            for &(_, _, other) in edges[start..]
                .iter()
                .take_while(|&&(f, t, _)| (f, t) == (to, from))
            {
                if index < other {
                    graph.append_radially_separated_face_pair(index as usize, other as usize)?;
                }
            }
        }
        for (index, _) in members {
            groups[index] = group;
        }
    }
    Ok(Some(groups))
}

/// Build a hierarchy for these test polygons and run the ordinary pair pass without
/// embedded-input certificates.
#[cfg(test)]
pub(crate) fn pairwise_intersections_by_polygon(
    decisions: &DecisionContext,
    polygons: &[ConvexPolygon],
) -> HypermeshResult<PairwiseIntersectionGraph> {
    let bvh = ExactBvh::build_decision(decisions, polygons)?;
    pairwise_intersections_by_polygon_from_bvh(decisions, polygons, &[], &bvh)
}

/// Process one hierarchy candidate using the matching face and vertex tables. Preserve
/// proved support facts, omit intrinsic same-input features and queue each remaining
/// contact on both faces. Trusted embedded pairs need only the reversed-edge test.
fn append_pairwise_intersection<'point>(
    decisions: &DecisionContext,
    polygons: &'point [ConvexPolygon],
    vertices: &'point PolygonVertexArena,
    certified_embedded_inputs: &[bool],
    graph: &mut PairwiseIntersectionGraphBuilder,
    scratch: &mut PairwiseIntersectionScratch<'point>,
    global_i: usize,
    global_j: usize,
) -> HypermeshResult<()> {
    crate::trace_dispatch!("pairwise-intersection", "bvh-candidate");
    let same_mesh = polygons[global_i].mesh_index == polygons[global_j].mesh_index;
    if same_mesh
        && usize::try_from(polygons[global_i].mesh_index)
            .ok()
            .and_then(|mesh_index| certified_embedded_inputs.get(mesh_index))
            .copied()
            .unwrap_or(false)
    {
        // Distinct triangles of a retained arrangement output meet only in a
        // shared vertex or edge. Two that traverse a shared edge in opposite
        // directions therefore lie on opposite sides of it, which is the
        // radial separation the full test below would prove numerically; any
        // other pair would be discarded as a shared feature or as disjoint.
        // Taking these facts from the retained structure also avoids exact
        // zero tests between coplanar pieces of one face.
        crate::trace_dispatch!("pairwise-intersection", "certified-embedded-input");
        if shared_reversed_triangle_edge(&polygons[global_i], &polygons[global_j])?.is_some() {
            graph.append_radially_separated_face_pair(global_i, global_j)?;
        }
        return Ok(());
    }
    let left_vertices = vertices.row(global_i)?;
    let right_vertices = vertices.row(global_j)?;
    let shared_manifold_edge = if same_mesh {
        polygon_cycles_share_reversed_manifold_triangle_edge(
            decisions,
            left_vertices,
            &polygons[global_i],
            right_vertices,
            &polygons[global_j],
        )?
    } else {
        None
    };
    if let Some(coplanar) = shared_manifold_edge {
        crate::trace_dispatch!("pairwise-intersection", "known-manifold-edge");
        graph.append_radially_separated_face_pair(global_i, global_j)?;
        graph.append_face_plane_relation(global_i, global_j, coplanar)?;
        return Ok(());
    }
    crate::trace_dispatch!(
        "pairwise-intersection",
        if same_mesh {
            "same-mesh-polygon-test"
        } else {
            "cross-mesh-polygon-test"
        }
    );
    let left_support_identity = pairwise_support_identity(global_i)?;
    let right_support_identity = pairwise_support_identity(global_j)?;
    let intersection = intersect_polygons_with_vertices_constructed(
        decisions,
        &polygons[global_i],
        left_vertices,
        left_support_identity,
        &polygons[global_j],
        right_vertices,
        right_support_identity,
        same_mesh,
        scratch,
    )
    .inspect_err(|_error| {
        crate::trace_dispatch!("pairwise-intersection", "polygon-test-failed");
        if cfg!(debug_assertions) {
            eprintln!(
                "[DEBUG] pairwise failure: left={global_i}/mesh{} right={global_j}/mesh{}",
                polygons[global_i].mesh_index, polygons[global_j].mesh_index,
            );
        }
    })?;
    if let Some(coplanar) = intersection.plane_relation() {
        graph.append_face_plane_relation(global_i, global_j, coplanar)?;
    }
    if same_mesh
        && pairwise_intersection_is_shared_input_feature(
            decisions,
            &intersection,
            &polygons[global_i],
            left_vertices,
            &polygons[global_j],
            right_vertices,
        )?
    {
        crate::trace_dispatch!("pairwise-intersection", "same-mesh-shared-feature");
        return Ok(());
    }
    match intersection {
        ConstructedPairwiseIntersection::NonCoplanarPoint(point) => {
            crate::trace_dispatch!("pairwise-intersection", "nonempty-contact");
            graph.append_constructed_point_pair(
                global_i,
                global_j,
                point,
                StoredIntersectionKind::NonCoplanarPoint,
            )
        }
        ConstructedPairwiseIntersection::NonCoplanarSegment(segment) => {
            crate::trace_dispatch!("pairwise-intersection", "nonempty-cut");
            graph.append_constructed_segment_pair(
                global_i,
                global_j,
                segment,
                StoredIntersectionKind::NonCoplanarSegment,
            )
        }
        ConstructedPairwiseIntersection::CoplanarPoint(point) => {
            crate::trace_dispatch!("pairwise-intersection", "nonempty-contact");
            graph.append_constructed_point_pair(
                global_i,
                global_j,
                point,
                StoredIntersectionKind::CoplanarPoint,
            )
        }
        ConstructedPairwiseIntersection::CoplanarSegment(segment) => {
            crate::trace_dispatch!("pairwise-intersection", "nonempty-contact");
            graph.append_constructed_segment_pair(
                global_i,
                global_j,
                segment,
                StoredIntersectionKind::CoplanarSegment,
            )
        }
        ConstructedPairwiseIntersection::CoplanarOverlap => {
            crate::trace_dispatch!("pairwise-intersection", "nonempty-cut");
            graph.append_coplanar_overlap_pair(global_i, global_j)
        }
        ConstructedPairwiseIntersection::Disjoint => Ok(()),
    }
}

/// Encode a local face number as a cutting plane in the pairwise namespace. Every
/// representable face returns a present identity. Conversion beyond u32 reports capacity
/// overflow.
pub(crate) fn pairwise_support_identity(
    face: usize,
) -> HypermeshResult<Option<ConstructionPlaneIdentity>> {
    Ok(Some(ConstructionPlaneIdentity {
        mesh: PAIRWISE_FACE_PLANE_NAMESPACE,
        plane: u32::try_from(face).map_err(|_| HypermeshError::CapacityOverflow {
            operation: "pairwise construction support plane",
        })?,
    }))
}

/// The source face whose support plane `plane` names, when it is one of the
/// operation-local identities from [`pairwise_support_identity`].
pub(crate) fn pairwise_support_face(plane: ConstructionPlaneIdentity) -> Option<u32> {
    (plane.mesh == PAIRWISE_FACE_PLANE_NAMESPACE).then_some(plane.plane)
}

/// Decide whether a same-input point or full edge is already represented by both source
/// cycles. Area overlap always requires separate processing.
fn pairwise_intersection_is_shared_input_feature(
    decisions: &DecisionContext,
    intersection: &ConstructedPairwiseIntersection,
    left: &ConvexPolygon,
    left_vertices: &[Point3],
    right: &ConvexPolygon,
    right_vertices: &[Point3],
) -> HypermeshResult<bool> {
    match intersection {
        ConstructedPairwiseIntersection::NonCoplanarPoint(contact)
        | ConstructedPairwiseIntersection::CoplanarPoint(contact) => {
            shared_vertex_identity_at_point(
                decisions,
                left,
                left_vertices,
                right,
                right_vertices,
                &contact.point,
            )
        }
        ConstructedPairwiseIntersection::NonCoplanarSegment(segment)
        | ConstructedPairwiseIntersection::CoplanarSegment(segment) => {
            shared_edge_identity_for_segment(
                decisions,
                left,
                left_vertices,
                right,
                right_vertices,
                &segment.v0.point,
                &segment.v1.point,
            )
        }
        ConstructedPairwiseIntersection::Disjoint
        | ConstructedPairwiseIntersection::CoplanarOverlap => Ok(false),
    }
}

/// Look for the contact position on both cycles with the same construction identity.
/// Missing identity tables decline the shortcut. A missing entry in a present table
/// indicates inconsistent incidence.
fn shared_vertex_identity_at_point(
    decisions: &DecisionContext,
    left: &ConvexPolygon,
    left_vertices: &[Point3],
    right: &ConvexPolygon,
    right_vertices: &[Point3],
    point: &Point3,
) -> HypermeshResult<bool> {
    let (Some(left_identities), Some(right_identities)) = (
        left.known_vertex_identities(),
        right.known_vertex_identities(),
    ) else {
        return Ok(false);
    };
    for (left_index, left_point) in left_vertices.iter().enumerate() {
        if left_point != point && !crate::predicate::points_equal(decisions, left_point, point)? {
            continue;
        }
        let Some(left_identity) = left_identities.get(left_index) else {
            return Err(invalid_contact("polygon vertex identity is missing"));
        };
        for (right_index, right_point) in right_vertices.iter().enumerate() {
            let Some(right_identity) = right_identities.get(right_index) else {
                return Err(invalid_contact("polygon vertex identity is missing"));
            };
            if left_identity == right_identity
                && (right_point == point
                    || crate::predicate::points_equal(decisions, right_point, point)?)
            {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Require a common edge identity and agreement with both endpoints on each face. A
/// subsegment alone cannot be suppressed as a shared edge.
fn shared_edge_identity_for_segment(
    decisions: &DecisionContext,
    left: &ConvexPolygon,
    left_vertices: &[Point3],
    right: &ConvexPolygon,
    right_vertices: &[Point3],
    v0: &Point3,
    v1: &Point3,
) -> HypermeshResult<bool> {
    let (Some(left_identities), Some(right_identities)) =
        (left.known_edge_identities(), right.known_edge_identities())
    else {
        return Ok(false);
    };
    for left_index in 0..left_identities.len() {
        let Some(left_identity) = left_identities.get(left_index) else {
            return Err(invalid_contact("polygon edge identity is missing"));
        };
        for right_index in 0..right_identities.len() {
            let Some(right_identity) = right_identities.get(right_index) else {
                return Err(invalid_contact("polygon edge identity is missing"));
            };
            if right_identity != left_identity {
                continue;
            }
            if segment_matches_polygon_edge(decisions, left_vertices, left_index, v0, v1)?
                && segment_matches_polygon_edge(decisions, right_vertices, right_index, v0, v1)?
            {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Compare the contact to a complete cycle edge in either orientation, wrapping the final
/// edge to vertex zero. Reject an absent edge.
fn segment_matches_polygon_edge(
    decisions: &DecisionContext,
    vertices: &[Point3],
    edge: usize,
    v0: &Point3,
    v1: &Point3,
) -> HypermeshResult<bool> {
    let Some(start) = vertices.get(edge) else {
        return Err(invalid_contact("polygon edge endpoint is missing"));
    };
    let Some(end) = edge
        .checked_add(1)
        .map(|next| next % vertices.len())
        .and_then(|next| vertices.get(next))
    else {
        return Err(invalid_contact("polygon edge endpoint is missing"));
    };
    Ok(
        (points_match(decisions, start, v0)? && points_match(decisions, end, v1)?)
            || (points_match(decisions, start, v1)? && points_match(decisions, end, v0)?),
    )
}

/// Accept directly equal positions before invoking policy-aware coordinate equality.
fn points_match(
    decisions: &DecisionContext,
    left: &Point3,
    right: &Point3,
) -> HypermeshResult<bool> {
    Ok(left == right || crate::predicate::points_equal(decisions, left, right)?)
}

/// Locate exactly one common source index in two triangles of the same mesh and require
/// matching retained positions. Contradictory rational positions fail. Other mismatches
/// leave the full test in charge.
fn retained_shared_triangle_vertex(
    left_polygon: &ConvexPolygon,
    left: &[Point3],
    right_polygon: &ConvexPolygon,
    right: &[Point3],
) -> HypermeshResult<Option<[usize; 2]>> {
    if left.len() != 3 || right.len() != 3 {
        return Ok(None);
    }
    let (Some((left_mesh, left_vertices)), Some((right_mesh, right_vertices))) = (
        left_polygon.known_source_triangle_identity(),
        right_polygon.known_source_triangle_identity(),
    ) else {
        return Ok(None);
    };
    if left_mesh != right_mesh {
        return Ok(None);
    }

    let mut shared = None;
    for (left_vertex, left_identity) in left_vertices.iter().enumerate() {
        for (right_vertex, right_identity) in right_vertices.iter().enumerate() {
            if left_identity != right_identity {
                continue;
            }
            if shared.replace((left_vertex, right_vertex)).is_some() {
                return Ok(None);
            }
        }
    }
    let Some((left_shared, right_shared)) = shared else {
        return Ok(None);
    };
    if left[left_shared] != right[right_shared] {
        if exact_rational_points_contradict(&left[left_shared], &right[right_shared]) {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "one source vertex identity has contradictory points",
            });
        }
        return Ok(None);
    }

    Ok(Some([left_shared, right_shared]))
}

/// Use strict probes on the remaining corners of triangles with one shared vertex. Either
/// slice can prove point-only contact. Otherwise reuse both complete sign triples or
/// decline the shortcut without consuming a terminal approximation.
#[inline]
fn retained_shared_vertex_schedule(
    decisions: &DecisionContext,
    left_polygon: &ConvexPolygon,
    left: &[Point3],
    left_support: &Plane,
    right_polygon: &ConvexPolygon,
    right: &[Point3],
    right_support: &Plane,
) -> HypermeshResult<RetainedSharedVertexSchedule> {
    if left_support == right_support {
        return Ok(RetainedSharedVertexSchedule::Unavailable);
    }
    let Some([left_shared, right_shared]) =
        retained_shared_triangle_vertex(left_polygon, left, right_polygon, right)?
    else {
        return Ok(RetainedSharedVertexSchedule::Unavailable);
    };

    // Source identity and equal retained coordinates certify the shared
    // vertex's incidence with both authored supports. Classify only the four
    // remaining vertices. When all four probes certify, retain a failed
    // point-only proof for the ordinary nonparallel intersection schedule.
    let right_plane = PointPlanePredicate::new(decisions, right_support);
    let Some(left_classes) = probe_triangle_vertices_with_plane_predicate_strict(
        decisions,
        left_polygon,
        left,
        left_shared,
        &right_plane,
    ) else {
        return Ok(RetainedSharedVertexSchedule::Unavailable);
    };
    if triangle_plane_slice_vertex(left_classes) == Some(left_shared) {
        return Ok(RetainedSharedVertexSchedule::PointOnly);
    }

    let left_plane = PointPlanePredicate::new(decisions, left_support);
    let Some(right_classes) = probe_triangle_vertices_with_plane_predicate_strict(
        decisions,
        right_polygon,
        right,
        right_shared,
        &left_plane,
    ) else {
        return Ok(RetainedSharedVertexSchedule::Unavailable);
    };
    if triangle_plane_slice_vertex(right_classes) == Some(right_shared) {
        return Ok(RetainedSharedVertexSchedule::PointOnly);
    }

    Ok(RetainedSharedVertexSchedule::Classified([
        left_classes,
        right_classes,
    ]))
}

/// Find the unique on-plane corner when both remaining corners are strictly on the same
/// side. Other sign patterns yield no isolated vertex.
fn triangle_plane_slice_vertex([c0, c1, c2]: [Classification; 3]) -> Option<usize> {
    if c0 == Classification::On && c1 != Classification::On && c1 == c2 {
        Some(0)
    } else if c1 == Classification::On && c0 != Classification::On && c0 == c2 {
        Some(1)
    } else if c2 == Classification::On && c0 != Classification::On && c0 == c1 {
        Some(2)
    } else {
        None
    }
}

/// For two source triangles that traverse one authored edge in opposite
/// directions and meet only along it, returns whether they are coplanar.
/// Returns `None` when no such edge separates them; the full pairwise test
/// then decides their intersection.
fn polygon_cycles_share_reversed_manifold_triangle_edge(
    decisions: &DecisionContext,
    left: &[Point3],
    left_polygon: &ConvexPolygon,
    right: &[Point3],
    right_polygon: &ConvexPolygon,
) -> HypermeshResult<Option<bool>> {
    if left.len() != 3 || right.len() != 3 {
        return Ok(None);
    }
    let Some((left_index, right_index)) =
        shared_reversed_triangle_edge(left_polygon, right_polygon)?
    else {
        return Ok(None);
    };
    let left_opposite = (left_index + 2) % 3;
    let right_opposite = (right_index + 2) % 3;
    if classify_polygon_vertex_decision(
        decisions,
        right_polygon,
        right,
        right_opposite,
        left_polygon.support_plane(),
    )? != Classification::On
        || classify_polygon_vertex_decision(
            decisions,
            left_polygon,
            left,
            left_opposite,
            right_polygon.support_plane(),
        )? != Classification::On
    {
        // An opposite vertex off the other support: distinct planes.
        return Ok(Some(false));
    }
    // Coplanar PWN neighbors meet only at their authored edge when
    // each opposite vertex lies strictly outside the other's edge
    // half-space. Same-side or collinear folds still reach the full
    // coplanar-overlap path.
    let separated = classify_polygon_vertex_decision(
        decisions,
        right_polygon,
        right,
        right_opposite,
        &left_polygon.edge_planes()[left_index],
    )? == Classification::Positive
        && classify_polygon_vertex_decision(
            decisions,
            left_polygon,
            left,
            left_opposite,
            &right_polygon.edge_planes()[right_index],
        )? == Classification::Positive;
    Ok(separated.then_some(true))
}

/// Edge indices `(left, right)` of the source-triangle edge that the two
/// triangles traverse in opposite directions, by retained source identity.
fn shared_reversed_triangle_edge(
    left_polygon: &ConvexPolygon,
    right_polygon: &ConvexPolygon,
) -> HypermeshResult<Option<(usize, usize)>> {
    let (Some(left_vertices), Some(left_edges), Some(right_vertices), Some(right_edges)) = (
        left_polygon.known_vertex_identities(),
        left_polygon.known_edge_identities(),
        right_polygon.known_vertex_identities(),
        right_polygon.known_edge_identities(),
    ) else {
        return Ok(None);
    };
    if left_vertices.len() != 3 || right_vertices.len() != 3 {
        return Ok(None);
    }
    for left_index in 0..3 {
        let Some(left_edge) = left_edges.get(left_index) else {
            return Err(invalid_contact("polygon edge identity is missing"));
        };
        let Some(left_start) = left_vertices.get(left_index) else {
            return Err(invalid_contact("polygon edge endpoint is missing"));
        };
        let Some(left_end) = left_vertices.get((left_index + 1) % 3) else {
            return Err(invalid_contact("polygon edge endpoint is missing"));
        };
        for right_index in 0..3 {
            let Some(right_edge) = right_edges.get(right_index) else {
                return Err(invalid_contact("polygon edge identity is missing"));
            };
            if left_edge != right_edge {
                continue;
            }
            let Some(right_start) = right_vertices.get(right_index) else {
                return Err(invalid_contact("polygon edge endpoint is missing"));
            };
            let Some(right_end) = right_vertices.get((right_index + 1) % 3) else {
                return Err(invalid_contact("polygon edge endpoint is missing"));
            };
            if left_start != right_end || left_end != right_start {
                continue;
            }
            return Ok(Some((left_index, right_index)));
        }
    }
    Ok(None)
}

/// Classify nonempty convex polygons on one plane with cleared scratch. If open interiors
/// separate, collect vertices contained in the opposite closed polygon and reduce them to
/// a point, interval or empty contact.
fn intersect_coplanar_constructed<'point>(
    decisions: &DecisionContext,
    polygon: &'point ConvexPolygon,
    polygon_vertices: &'point [Point3],
    other: &'point ConvexPolygon,
    other_vertices: &'point [Point3],
    retain_construction: bool,
    scratch: &mut PairwiseIntersectionScratch<'point>,
) -> HypermeshResult<ConstructedPairwiseIntersection> {
    let PairwiseIntersectionScratch {
        coplanar_points,
        coplanar_classifications,
        coplanar_queries,
        coplanar_plane_predicates,
    } = scratch;
    let mut relation = CoplanarClassificationCache::new(
        decisions,
        polygon,
        polygon_vertices,
        other,
        other_vertices,
        coplanar_classifications,
        coplanar_queries,
        coplanar_plane_predicates,
    )?;
    if relation.polygons_share_area()? {
        return Ok(ConstructedPairwiseIntersection::CoplanarOverlap);
    }

    // The intersection of two closed convex polygons is convex. Once the exact
    // separating-axis proof has rejected positive area, any remaining
    // intersection is one point or one collinear segment. Every endpoint of
    // that intersection is an input vertex contained in the other closed
    // polygon, so no projected edge/edge construction or tolerance path is
    // required.
    let capacity = polygon_vertices
        .len()
        .checked_add(other_vertices.len())
        .ok_or(HypermeshError::CapacityOverflow {
            operation: "coplanar polygon contact candidates",
        })?;
    reserve_exact(
        coplanar_points,
        capacity,
        "coplanar polygon contact candidates",
    )?;
    for (index, point) in polygon_vertices.iter().enumerate() {
        if relation.left_vertex_is_contained(index)? {
            coplanar_points.push(DeferredCoplanarPoint {
                point,
                identity: retain_construction
                    .then(|| polygon_vertex_identity(polygon, index))
                    .flatten(),
            });
        }
    }
    for (index, point) in other_vertices.iter().enumerate() {
        if relation.right_vertex_is_contained(index)? {
            coplanar_points.push(DeferredCoplanarPoint {
                point,
                identity: retain_construction
                    .then(|| polygon_vertex_identity(other, index))
                    .flatten(),
            });
        }
    }
    dedup_deferred_coplanar_points(decisions, coplanar_points)?;

    materialize_coplanar_intersection(decisions, polygon.support_plane(), coplanar_points)
}

/// Lazily retains policy-decided point/edge signs and each demanded edge
/// plane schedule shared by the separating-axis and lower-dimensional-contact
/// passes for one coplanar polygon pair. The original predicate order and
/// short-circuit behavior stay intact, so this cache cannot consume a terminal
/// policy decision that the geometric result did not already require.
struct CoplanarClassificationCache<'context, 'geometry, 'scratch> {
    /// Rows of left edge planes evaluated at right vertices.
    right_vertices_against_left: CoplanarClassificationMatrix<'context, 'geometry, 'scratch>,
    /// Rows of right edge planes evaluated at left vertices.
    left_vertices_against_right: CoplanarClassificationMatrix<'context, 'geometry, 'scratch>,
}

/// One direction of the convex separating-axis and containment tests, with storage
/// borrowed for this pair only.
struct CoplanarClassificationMatrix<'context, 'geometry, 'scratch> {
    /// Shared policy and certainty receipt for all signs consumed by the pair.
    decisions: &'context DecisionContext,
    /// Polygon whose closed edge halfspaces define containment.
    container: &'geometry ConvexPolygon,
    /// Opposite polygon supplying any retained filter queries in vertex order.
    vertex_owner: &'geometry ConvexPolygon,
    /// Container boundary planes with the interior on the negative side.
    edges: &'geometry [Plane],
    /// Materialized cycle of the opposite polygon.
    vertices: &'geometry [Point3],
    /// Edge-major signs. Empty cells await a successful decision.
    values: &'scratch mut [Option<Classification>],
    /// Local query slots for vertices lacking retained rational filters.
    queries: &'scratch mut [Option<Point3PredicateQuery>],
    /// One reusable predicate per container edge, initialized on first demand.
    plane_predicates: &'scratch mut [Option<PointPlanePredicate<'geometry>>],
}

impl<'context, 'geometry, 'scratch> CoplanarClassificationCache<'context, 'geometry, 'scratch> {
    /// Check both matrix dimensions and partition the cleared scratch vectors into
    /// opposite tests. All cells start empty, even when reusing an earlier pair’s
    /// capacity.
    fn new(
        decisions: &'context DecisionContext,
        left: &'geometry ConvexPolygon,
        left_vertices: &'geometry [Point3],
        right: &'geometry ConvexPolygon,
        right_vertices: &'geometry [Point3],
        values: &'scratch mut Vec<Option<Classification>>,
        queries: &'scratch mut Vec<Option<Point3PredicateQuery>>,
        plane_predicates: &'scratch mut Vec<Option<PointPlanePredicate<'geometry>>>,
    ) -> HypermeshResult<Self> {
        let left_edges = left.edge_planes();
        let right_edges = right.edge_planes();
        let left_matrix_len = left_edges.len().checked_mul(right_vertices.len()).ok_or(
            HypermeshError::CapacityOverflow {
                operation: "coplanar classification matrix",
            },
        )?;
        let right_matrix_len = right_edges.len().checked_mul(left_vertices.len()).ok_or(
            HypermeshError::CapacityOverflow {
                operation: "coplanar classification matrix",
            },
        )?;
        let len = left_matrix_len.checked_add(right_matrix_len).ok_or(
            HypermeshError::CapacityOverflow {
                operation: "coplanar classification matrix",
            },
        )?;
        values.clear();
        reserve_exact(values, len, "coplanar classification matrix")?;
        values.resize(len, None);
        let (left_values, right_values) = values.split_at_mut(left_matrix_len);
        let query_len = right_vertices
            .len()
            .checked_add(left_vertices.len())
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "coplanar point query scratch",
            })?;
        queries.clear();
        reserve_exact(queries, query_len, "coplanar point query scratch")?;
        queries.resize(query_len, None);
        let (right_queries, left_queries) = queries.split_at_mut(right_vertices.len());
        let predicate_len = left_edges.len().checked_add(right_edges.len()).ok_or(
            HypermeshError::CapacityOverflow {
                operation: "coplanar plane predicate scratch",
            },
        )?;
        plane_predicates.clear();
        reserve_exact(
            plane_predicates,
            predicate_len,
            "coplanar plane predicate scratch",
        )?;
        plane_predicates.resize(predicate_len, None);
        let (left_plane_predicates, right_plane_predicates) =
            plane_predicates.split_at_mut(left_edges.len());
        Ok(Self {
            right_vertices_against_left: CoplanarClassificationMatrix {
                decisions,
                container: left,
                vertex_owner: right,
                edges: left_edges,
                vertices: right_vertices,
                values: left_values,
                queries: right_queries,
                plane_predicates: left_plane_predicates,
            },
            left_vertices_against_right: CoplanarClassificationMatrix {
                decisions,
                container: right,
                vertex_owner: left,
                edges: right_edges,
                vertices: left_vertices,
                values: right_values,
                queries: left_queries,
                plane_predicates: right_plane_predicates,
            },
        })
    }

    /// Positive area requires neither polygon to supply a separating edge. Stop after the
    /// first separation or propagate the required decision error.
    fn polygons_share_area(&mut self) -> HypermeshResult<bool> {
        Ok(!self
            .right_vertices_against_left
            .has_open_interior_separator()?
            && !self
                .left_vertices_against_right
                .has_open_interior_separator()?)
    }

    /// Test one left vertex against the closed right polygon.
    fn left_vertex_is_contained(&mut self, vertex: usize) -> HypermeshResult<bool> {
        self.left_vertices_against_right.vertex_is_contained(vertex)
    }

    /// Test one right vertex against the closed left polygon.
    fn right_vertex_is_contained(&mut self, vertex: usize) -> HypermeshResult<bool> {
        self.right_vertices_against_left.vertex_is_contained(vertex)
    }
}

impl CoplanarClassificationMatrix<'_, '_, '_> {
    /// Convex separating-axis test for positive-area coplanar overlap under the pair policy.
    ///
    /// Every edge plane bounds the polygon's negative halfspace. If every
    /// vertex of the other polygon is on or outside one edge, their open
    /// interiors are separated; if neither polygon supplies such an edge,
    /// their planar intersection has positive area.
    fn has_open_interior_separator(&mut self) -> HypermeshResult<bool> {
        if self.vertices.is_empty() {
            return Ok(true);
        }
        for edge in 0..self.edges.len() {
            let mut reaches_negative_halfspace = false;
            for vertex in 0..self.vertices.len() {
                if self.classification(edge, vertex)? == Classification::Negative {
                    reaches_negative_halfspace = true;
                    break;
                }
            }
            if !reaches_negative_halfspace {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Check closed containment using cached signs and retained positions. A positive sign
    /// can settle exclusion despite an earlier undecided edge. Unresolved signs without an
    /// exclusion propagate as a predicate error.
    fn vertex_is_contained(&mut self, vertex: usize) -> HypermeshResult<bool> {
        let cached = self.cached_vertex_containment(vertex)?;
        if cached == Some(true) {
            return Ok(true);
        }
        if cached == Some(false) && self.decisions.certainty() == MeshCertainty::Certified {
            return Ok(false);
        }
        let point = self
            .vertices
            .get(vertex)
            .ok_or(invalid_contact("coplanar vertex is missing"))?;
        if self.container.has_retained_vertex(point) {
            return Ok(true);
        }
        if cached == Some(false) {
            return Ok(false);
        }

        let mut unresolved = None;
        for edge in 0..self.edges.len() {
            match self.classification(edge, vertex) {
                Ok(Classification::Positive) => return Ok(false),
                Ok(Classification::Negative | Classification::On) => {}
                Err(HypermeshError::PredicateUndecided { refinement, .. }) => {
                    unresolved.get_or_insert(refinement);
                }
                Err(error) => return Err(error),
            }
        }
        if let Some(refinement) = unresolved {
            Err(HypermeshError::PredicateUndecided {
                predicate: "affine point/polygon containment",
                refinement,
            })
        } else {
            Ok(true)
        }
    }

    /// Reuses only predicates already demanded by the separating-axis walk.
    /// A fully populated non-positive column proves containment without
    /// another predicate. A certified cached positive proves exclusion;
    /// after any approximate terminal, retained vertex identity keeps its
    /// stronger original priority.
    fn cached_vertex_containment(&self, vertex: usize) -> HypermeshResult<Option<bool>> {
        if vertex >= self.vertices.len() {
            return Err(invalid_contact("coplanar vertex is missing"));
        }
        let mut missing = false;
        for edge in 0..self.edges.len() {
            match self
                .values
                .get(self.index(edge, vertex)?)
                .copied()
                .flatten()
            {
                Some(Classification::Positive) => return Ok(Some(false)),
                Some(Classification::Negative | Classification::On) => {}
                None => missing = true,
            }
        }
        Ok((!missing).then_some(true))
    }

    /// Reuse the cached sign or classify with the matching edge schedule and retained or
    /// local point query. Store only successful decisions. Missing rows or slots
    /// invalidate the arrangement.
    fn classification(&mut self, edge: usize, vertex: usize) -> HypermeshResult<Classification> {
        let index = self.index(edge, vertex)?;
        if let Some(classification) = self.values.get(index).copied().flatten() {
            return Ok(classification);
        }
        let point = self
            .vertices
            .get(vertex)
            .ok_or(invalid_contact("coplanar vertex is missing"))?;
        let plane = self
            .edges
            .get(edge)
            .ok_or(invalid_contact("coplanar edge is missing"))?;
        let plane_predicate = self
            .plane_predicates
            .get_mut(edge)
            .ok_or(invalid_contact("coplanar edge predicate slot is missing"))?
            .get_or_insert_with(|| PointPlanePredicate::new(self.decisions, plane));
        let classification = match self.vertex_owner.known_vertex_predicate_query(vertex) {
            Some(query) => plane_predicate.classify(self.decisions, point, Some(query))?,
            None => {
                let query = self
                    .queries
                    .get_mut(vertex)
                    .ok_or(invalid_contact("coplanar vertex query slot is missing"))?
                    .get_or_insert_with(|| Point3PredicateQuery::new(point));
                plane_predicate.classify(
                    self.decisions,
                    point,
                    query.rational_filter_query().as_ref(),
                )?
            }
        };
        *self
            .values
            .get_mut(index)
            .ok_or(invalid_contact("coplanar classification slot is missing"))? =
            Some(classification);
        Ok(classification)
    }

    /// Validate the edge and vertex before computing their checked row-major offset.
    fn index(&self, edge: usize, vertex: usize) -> HypermeshResult<usize> {
        if edge >= self.edges.len() || vertex >= self.vertices.len() {
            return Err(invalid_contact(
                "coplanar classification index is out of bounds",
            ));
        }
        edge.checked_mul(self.vertices.len())
            .and_then(|index| index.checked_add(vertex))
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "coplanar classification matrix index",
            })
    }
}

/// Emit disjoint, point or segment contact from deduplicated candidates.
/// Two endpoints keep discovery order. With more than two candidates,
/// select lexicographic extrema under the pair policy and check every
/// candidate for collinearity. Noncollinear candidates invalidate the segment.
fn materialize_coplanar_intersection(
    decisions: &DecisionContext,
    support: &Plane,
    points: &[DeferredCoplanarPoint<'_>],
) -> HypermeshResult<ConstructedPairwiseIntersection> {
    let Some(first) = points.first() else {
        return Ok(ConstructedPairwiseIntersection::Disjoint);
    };
    match points {
        [_] => {
            return Ok(ConstructedPairwiseIntersection::CoplanarPoint(
                first.materialize(),
            ));
        }
        [v0, v1] => {
            return Ok(ConstructedPairwiseIntersection::CoplanarSegment(
                ConstructedIntersectionSegment {
                    v0: v0.materialize(),
                    v1: v1.materialize(),
                },
            ));
        }
        _ => {}
    }

    let mut minimum = first;
    let mut maximum = first;
    for point in &points[1..] {
        if compare_points_lexicographically(decisions, point.point, minimum.point)?.is_lt() {
            minimum = point;
        }
        if compare_points_lexicographically(decisions, point.point, maximum.point)?.is_gt() {
            maximum = point;
        }
    }
    for point in points {
        if !support.points_are_collinear_on_support(
            decisions,
            minimum.point,
            maximum.point,
            point.point,
        )? {
            return Err(invalid_contact(
                "coplanar segment candidates are not collinear",
            ));
        }
    }
    Ok(ConstructedPairwiseIntersection::CoplanarSegment(
        ConstructedIntersectionSegment {
            v0: minimum.materialize(),
            v1: maximum.materialize(),
        },
    ))
}

/// Intersects two closed convex slices on the line shared by nonparallel
/// polygon supports, then materializes only the surviving endpoints.
///
/// Any coordinate with a certified nonzero support-line direction is a
/// one-to-one affine parameter on that line. Comparing the retained rational
/// numerators and denominators therefore orders each complete closed slice
/// without performing three coordinate divisions for candidates that the
/// interval intersection will reject.
fn intersect_deferred_spans<'point>(
    decisions: &DecisionContext,
    left: DeferredIntersectionSpan<'point>,
    right: DeferredIntersectionSpan<'point>,
) -> HypermeshResult<ConstructedPairwiseIntersection> {
    let Some([left_minimum, left_maximum]) = deferred_span_interval(&left) else {
        return Ok(ConstructedPairwiseIntersection::Disjoint);
    };
    let Some([right_minimum, right_maximum]) = deferred_span_interval(&right) else {
        return Ok(ConstructedPairwiseIntersection::Disjoint);
    };

    let minimum = deferred_point_maximum(decisions, left_minimum, right_minimum)?;
    let maximum = deferred_point_minimum(decisions, left_maximum, right_maximum)?;
    match compare_deferred_points(decisions, minimum.source, maximum.source)? {
        std::cmp::Ordering::Greater => Ok(ConstructedPairwiseIntersection::Disjoint),
        std::cmp::Ordering::Equal => {
            let point =
                materialize_deferred_point(merge_equal_deferred_endpoints(minimum, maximum))?;
            Ok(ConstructedPairwiseIntersection::NonCoplanarPoint(point))
        }
        std::cmp::Ordering::Less => {
            let (v0, v1) = if minimum.source.discovery_order <= maximum.source.discovery_order {
                (minimum, maximum)
            } else {
                (maximum, minimum)
            };
            Ok(ConstructedPairwiseIntersection::NonCoplanarSegment(
                ConstructedIntersectionSegment {
                    v0: materialize_deferred_point(v0)?,
                    v1: materialize_deferred_point(v1)?,
                },
            ))
        }
    }
}

/// Borrow the two interval bounds, repeating the only point of a singleton slice. An empty
/// slice has no interval.
fn deferred_span_interval<'span, 'point>(
    span: &'span DeferredIntersectionSpan<'point>,
) -> Option<[&'span DeferredIntersectionPoint<'point>; 2]> {
    let minimum = span.minimum.as_ref()?;
    let maximum = span.maximum.as_ref().unwrap_or(minimum);
    Some([minimum, maximum])
}

/// Choose the larger lower bound. Equal coordinates combine recipes while keeping the
/// earlier geometric source.
fn deferred_point_maximum<'span, 'point>(
    decisions: &DecisionContext,
    left: &'span DeferredIntersectionPoint<'point>,
    right: &'span DeferredIntersectionPoint<'point>,
) -> HypermeshResult<DeferredIntersectionEndpoint<'span, 'point>> {
    Ok(match compare_deferred_points(decisions, left, right)? {
        std::cmp::Ordering::Less => deferred_endpoint(right),
        std::cmp::Ordering::Greater => deferred_endpoint(left),
        std::cmp::Ordering::Equal => merge_equal_deferred_sources(left, right),
    })
}

/// Choose the smaller upper bound, reconciling coincident candidates by recipe and
/// discovery order.
fn deferred_point_minimum<'span, 'point>(
    decisions: &DecisionContext,
    left: &'span DeferredIntersectionPoint<'point>,
    right: &'span DeferredIntersectionPoint<'point>,
) -> HypermeshResult<DeferredIntersectionEndpoint<'span, 'point>> {
    Ok(match compare_deferred_points(decisions, left, right)? {
        std::cmp::Ordering::Less => deferred_endpoint(left),
        std::cmp::Ordering::Greater => deferred_endpoint(right),
        std::cmp::Ordering::Equal => merge_equal_deferred_sources(left, right),
    })
}

/// Extend the closed span with one candidate, coalescing ties at either end and dropping
/// strictly interior candidates. Propagate undecided comparisons.
fn extend_deferred_span<'point>(
    decisions: &DecisionContext,
    span: &mut DeferredIntersectionSpan<'point>,
    candidate: DeferredIntersectionPoint<'point>,
) -> HypermeshResult<()> {
    let Some(minimum) = span.minimum.as_ref() else {
        span.minimum = Some(candidate);
        return Ok(());
    };
    if span.maximum.is_none() {
        match compare_deferred_points(decisions, &candidate, minimum)? {
            std::cmp::Ordering::Less => {
                span.maximum = span.minimum.take();
                span.minimum = Some(candidate);
            }
            std::cmp::Ordering::Equal => merge_equal_deferred_point(
                span.minimum
                    .as_mut()
                    .expect("the deferred point span has a minimum"),
                candidate,
            ),
            std::cmp::Ordering::Greater => span.maximum = Some(candidate),
        }
        return Ok(());
    }

    match compare_deferred_points(decisions, &candidate, minimum)? {
        std::cmp::Ordering::Less => span.minimum = Some(candidate),
        std::cmp::Ordering::Equal => merge_equal_deferred_point(
            span.minimum
                .as_mut()
                .expect("the deferred segment has a minimum"),
            candidate,
        ),
        std::cmp::Ordering::Greater => {
            let maximum = span
                .maximum
                .as_mut()
                .expect("the deferred segment has a maximum");
            match compare_deferred_points(decisions, &candidate, maximum)? {
                std::cmp::Ordering::Less => {}
                std::cmp::Ordering::Equal => merge_equal_deferred_point(maximum, candidate),
                std::cmp::Ordering::Greater => {
                    *maximum = candidate;
                }
            }
        }
    }
    Ok(())
}

/// Order candidates on one shared axis. For affine pairs, try their certified bounds
/// before comparing the actual selected coordinates under the operation policy.
#[inline]
fn compare_deferred_points(
    decisions: &DecisionContext,
    left: &DeferredIntersectionPoint<'_>,
    right: &DeferredIntersectionPoint<'_>,
) -> HypermeshResult<std::cmp::Ordering> {
    if let (
        DeferredIntersectionGeometry::Affine {
            point: left,
            axis: left_axis,
            enclosure: left_enclosure,
        },
        DeferredIntersectionGeometry::Affine {
            point: right,
            axis: right_axis,
            enclosure: right_enclosure,
        },
    ) = (&left.geometry, &right.geometry)
    {
        if let (Some(left), Some(right)) = (left_enclosure, right_enclosure)
            && let Some(ordering) = certified_enclosure_ordering(*left, *right)
        {
            crate::trace_dispatch!("deferred-point-compare", "affine-enclosure");
            return Ok(ordering);
        }
        crate::trace_dispatch!("deferred-point-compare", "affine-exact");
        return compare_real_decision(
            decisions,
            left_axis.coordinate(left),
            right_axis.coordinate(right),
        );
    }
    compare_deferred_points_with_segment(decisions, left, right)
}

/// Compare at least one segment crossing. If bounds overlap, compare positive-denominator
/// ratios by cross products or compare a ratio with the affine coordinate.
#[inline(never)]
fn compare_deferred_points_with_segment(
    decisions: &DecisionContext,
    left: &DeferredIntersectionPoint<'_>,
    right: &DeferredIntersectionPoint<'_>,
) -> HypermeshResult<std::cmp::Ordering> {
    match (&left.geometry, &right.geometry) {
        (
            DeferredIntersectionGeometry::SegmentPlane {
                ratio: left_ratio,
                enclosure: left_enclosure,
                start: left_start,
                end: left_end,
                ..
            },
            DeferredIntersectionGeometry::SegmentPlane {
                ratio: right_ratio,
                enclosure: right_enclosure,
                start: right_start,
                end: right_end,
                ..
            },
        ) => {
            if let (Some(left), Some(right)) = (left_enclosure, right_enclosure)
                && let Some(ordering) = certified_enclosure_ordering(*left, *right)
            {
                crate::trace_dispatch!("deferred-point-compare", "segment-enclosure");
                return Ok(ordering);
            }
            crate::trace_dispatch!("deferred-point-compare", "segment-exact");
            let (left_numerator, left_denominator) =
                left_ratio.exact_coordinate_ratio(left_start, left_end);
            let (right_numerator, right_denominator) =
                right_ratio.exact_coordinate_ratio(right_start, right_end);
            Ok(classification_ordering(classify_two_product_difference(
                decisions,
                &left_numerator,
                &right_denominator,
                &right_numerator,
                &left_denominator,
            )?))
        }
        (
            DeferredIntersectionGeometry::SegmentPlane {
                ratio,
                enclosure,
                start,
                end,
                ..
            },
            DeferredIntersectionGeometry::Affine {
                point: affine,
                axis,
                enclosure: affine_enclosure,
            },
        ) => {
            if let (Some(left), Some(right)) = (*enclosure, *affine_enclosure)
                && let Some(ordering) = certified_enclosure_ordering(left, right)
            {
                crate::trace_dispatch!("deferred-point-compare", "mixed-enclosure");
                return Ok(ordering);
            }
            crate::trace_dispatch!("deferred-point-compare", "mixed-exact");
            let (coordinate_numerator, denominator) = ratio.exact_coordinate_ratio(start, end);
            compare_ratio_to_affine(
                decisions,
                &coordinate_numerator,
                &denominator,
                axis.coordinate(affine),
            )
        }
        (
            DeferredIntersectionGeometry::Affine {
                point: affine,
                axis,
                enclosure: affine_enclosure,
            },
            DeferredIntersectionGeometry::SegmentPlane {
                ratio,
                enclosure,
                start,
                end,
                ..
            },
        ) => {
            if let (Some(left), Some(right)) = (*affine_enclosure, *enclosure)
                && let Some(ordering) = certified_enclosure_ordering(left, right)
            {
                crate::trace_dispatch!("deferred-point-compare", "mixed-enclosure");
                return Ok(ordering);
            }
            crate::trace_dispatch!("deferred-point-compare", "mixed-exact");
            let (coordinate_numerator, denominator) = ratio.exact_coordinate_ratio(start, end);
            compare_ratio_to_affine(
                decisions,
                &coordinate_numerator,
                &denominator,
                axis.coordinate(affine),
            )
            .map(std::cmp::Ordering::reverse)
        }
        (
            DeferredIntersectionGeometry::Affine { .. },
            DeferredIntersectionGeometry::Affine { .. },
        ) => {
            unreachable!("affine pairs are handled before segment dispatch")
        }
    }
}

/// Decide order from strictly separated closed bounds or matching singleton bounds.
/// Touching or otherwise overlapping nonsingleton intervals require another proof.
fn certified_enclosure_ordering(left: [f64; 2], right: [f64; 2]) -> Option<std::cmp::Ordering> {
    if left[1] < right[0] {
        Some(std::cmp::Ordering::Less)
    } else if left[0] > right[1] {
        Some(std::cmp::Ordering::Greater)
    } else if left[0] == left[1] && right[0] == right[1] && left[0] == right[0] {
        Some(std::cmp::Ordering::Equal)
    } else {
        None
    }
}

/// Bound a stored dyadic by its exact binary64 value if possible, otherwise try a stored
/// rational enclosure. Leave other expressions to scalar comparison.
fn certified_real_enclosure(value: &Real) -> Option<[f64; 2]> {
    if let Some(exact) = value.to_f64_exact_dyadic() {
        return Some([exact, exact]);
    }
    value.exact_rational_ref()?.to_f64_enclosure()
}

/// Borrow an on-plane vertex with any certified bounds for the chosen coordinate.
fn affine_deferred_geometry(
    point: &Point3,
    axis: SupportLineAxis,
) -> DeferredIntersectionGeometry<'_> {
    let enclosure = certified_real_enclosure(axis.coordinate(point));
    DeferredIntersectionGeometry::Affine {
        point,
        axis,
        enclosure,
    }
}

/// Bound the quotient using all four corner divisions and outward binary64 neighbors.
/// Decline if input bounds are missing, the denominator lower bound is nonpositive or a
/// quotient is NaN.
fn certified_ratio_enclosure(numerator: &Real, denominator: &Real) -> Option<[f64; 2]> {
    let numerator = certified_real_enclosure(numerator)?;
    let denominator = certified_real_enclosure(denominator)?;
    if denominator[0] <= 0.0 {
        return None;
    }
    let quotients = [
        numerator[0] / denominator[0],
        numerator[0] / denominator[1],
        numerator[1] / denominator[0],
        numerator[1] / denominator[1],
    ];
    if quotients.iter().any(|value| value.is_nan()) {
        return None;
    }
    let lower = quotients.into_iter().fold(f64::INFINITY, f64::min);
    let upper = quotients.into_iter().fold(f64::NEG_INFINITY, f64::max);
    Some([lower.next_down(), upper.next_up()])
}

/// Compare a positive-denominator ratio with an affine value by the sign of numerator
/// minus denominator times value. Stored rational operands have a direct sign test.
fn compare_ratio_to_affine(
    decisions: &DecisionContext,
    numerator: &Real,
    denominator: &Real,
    affine: &Real,
) -> HypermeshResult<std::cmp::Ordering> {
    let classification = if let [Some(numerator), Some(denominator), Some(affine)] =
        [numerator, denominator, affine].map(Real::exact_rational_ref)
    {
        let one = hyperlattice::Rational::one_ref();
        match hyperlattice::Rational::signed_product_sum_ordering(
            [true, false],
            [[numerator, one], [denominator, affine]],
        ) {
            std::cmp::Ordering::Less => Classification::Negative,
            std::cmp::Ordering::Equal => Classification::On,
            std::cmp::Ordering::Greater => Classification::Positive,
        }
    } else {
        classify_real(decisions, &(numerator - &(denominator * affine)))?
    };
    Ok(classification_ordering(classification))
}

/// Interpret the classified sign of a difference as a comparison of its operands.
fn classification_ordering(classification: Classification) -> std::cmp::Ordering {
    match classification {
        Classification::Negative => std::cmp::Ordering::Less,
        Classification::On => std::cmp::Ordering::Equal,
        Classification::Positive => std::cmp::Ordering::Greater,
    }
}

/// Select a single bound, retaining its source by reference and cloning its recipe for
/// possible reconciliation.
fn deferred_endpoint<'span, 'point>(
    point: &'span DeferredIntersectionPoint<'point>,
) -> DeferredIntersectionEndpoint<'span, 'point> {
    DeferredIntersectionEndpoint {
        source: point,
        identity: point.identity.clone(),
    }
}

/// For tied source candidates choose the earlier geometry and the least available recipe
/// independently.
fn merge_equal_deferred_sources<'span, 'point>(
    left: &'span DeferredIntersectionPoint<'point>,
    right: &'span DeferredIntersectionPoint<'point>,
) -> DeferredIntersectionEndpoint<'span, 'point> {
    DeferredIntersectionEndpoint {
        source: if right.discovery_order < left.discovery_order {
            right
        } else {
            left
        },
        identity: canonical_deferred_identity(left.identity.as_ref(), right.identity.as_ref()),
    }
}

/// Collapse equal clipped bounds to one contact, keeping the earliest source and the least
/// of the already reconciled recipes.
fn merge_equal_deferred_endpoints<'span, 'point>(
    mut left: DeferredIntersectionEndpoint<'span, 'point>,
    mut right: DeferredIntersectionEndpoint<'span, 'point>,
) -> DeferredIntersectionEndpoint<'span, 'point> {
    let identity = canonical_deferred_identity(left.identity.as_ref(), right.identity.as_ref());
    if right.source.discovery_order < left.source.discovery_order {
        right.identity = identity;
        right
    } else {
        left.identity = identity;
        left
    }
}

/// Merge a candidate into an equal span extremum, replacing the geometry only for earlier
/// discovery and retaining the least available identity.
fn merge_equal_deferred_point<'point>(
    existing: &mut DeferredIntersectionPoint<'point>,
    mut candidate: DeferredIntersectionPoint<'point>,
) {
    let identity =
        canonical_deferred_identity(existing.identity.as_ref(), candidate.identity.as_ref());
    if candidate.discovery_order < existing.discovery_order {
        candidate.identity = identity;
        *existing = candidate;
    } else {
        existing.identity = identity;
    }
}

/// Clone the least present recipe in structural order. If neither candidate has a recipe,
/// leave the identity absent.
fn canonical_deferred_identity(
    left: Option<&ConstructionVertexIdentity>,
    right: Option<&ConstructionVertexIdentity>,
) -> Option<ConstructionVertexIdentity> {
    match (left, right) {
        (Some(left), Some(right)) => Some(left.min(right).clone()),
        (Some(left), None) => Some(left.clone()),
        (None, Some(right)) => Some(right.clone()),
        (None, None) => None,
    }
}

/// Clone an affine survivor or construct a crossing from the crease planes when possible,
/// otherwise interpolate with the retained or recomputed ratio. Preserve the selected
/// recipe and compact derived coordinates.
fn materialize_deferred_point(
    point: DeferredIntersectionEndpoint<'_, '_>,
) -> HypermeshResult<ConstructedIntersectionPoint> {
    let affine = match &point.source.geometry {
        DeferredIntersectionGeometry::Affine { point, .. } => (*point).clone(),
        DeferredIntersectionGeometry::SegmentPlane {
            ratio,
            start,
            end,
            crease,
            ..
        } => {
            let plane = match ratio {
                DeferredSegmentPlaneRatio::Lazy { plane, .. }
                | DeferredSegmentPlaneRatio::Exact { plane, .. } => *plane,
            };
            let crease_point = crease.and_then(|[first, second]| {
                crease_plane_crossing(start, end, first, second, plane)
            });
            let mut point = match (crease_point, ratio) {
                (Some(point), _) => point,
                (None, DeferredSegmentPlaneRatio::Lazy { plane, .. }) => {
                    crate::trace_dispatch!("deferred-segment-plane", "materialized");
                    let (parameter_numerator, denominator) =
                        exact_segment_plane_parameter_ratio(plane, start, end);
                    intersect_segment_plane_from_ratio(
                        start,
                        end,
                        &parameter_numerator,
                        &denominator,
                    )?
                }
                (
                    None,
                    DeferredSegmentPlaneRatio::Exact {
                        parameter_numerator,
                        denominator,
                        ..
                    },
                ) => intersect_segment_plane_from_ratio(
                    start,
                    end,
                    parameter_numerator,
                    denominator,
                )?,
            };
            retain_exact_axis_plane_coordinate(&mut point, plane);
            compact_derived_coordinates(&mut point, start, end);
            point
        }
    };
    Ok(ConstructedIntersectionPoint {
        point: affine,
        identity: point.identity,
    })
}

/// Compare x, then y, then z under the pair policy. Return at the first unequal component
/// or propagate an unresolved comparison.
fn compare_points_lexicographically(
    decisions: &DecisionContext,
    left: &Point3,
    right: &Point3,
) -> HypermeshResult<std::cmp::Ordering> {
    for (left, right) in [
        (&left.x, &right.x),
        (&left.y, &right.y),
        (&left.z, &right.z),
    ] {
        let ordering = compare_real_decision(decisions, left, right)?;
        if !ordering.is_eq() {
            return Ok(ordering);
        }
    }
    Ok(std::cmp::Ordering::Equal)
}

/// A closed triangle meets a plane unless all three corners lie strictly on one side.
fn triangle_reaches_plane([c0, c1, c2]: [Classification; 3]) -> bool {
    c0 == Classification::On || c0 != c1 || c1 != c2
}

/// Two proper crossings require both strict sides and no corner on the plane, allowing all
/// three endpoint support values to be shared.
fn triangle_has_two_proper_plane_crossings([c0, c1, c2]: [Classification; 3]) -> bool {
    c0 != Classification::On
        && c1 != Classification::On
        && c2 != Classification::On
        && (c0 != c1 || c1 != c2)
}

/// Computes the closed slice of one convex polygon by a nonparallel plane.
///
/// Every emitted point lies on a polygon boundary edge and on `plane`. The
/// slice is therefore complete without testing those points against a second
/// polygon; the caller intersects the two convex slice intervals afterward.
fn collect_polygon_plane_slice<'point>(
    decisions: &DecisionContext,
    edge_polygon: &'point ConvexPolygon,
    vertices: &'point [Point3],
    retained_classifications: Option<&[Classification; 3]>,
    plane: &'point Plane,
    plane_predicate: &PointPlanePredicate<'point>,
    plane_owner: &ConvexPolygon,
    plane_identity: Option<ConstructionPlaneIdentity>,
    axis: SupportLineAxis,
    reverse_slice: bool,
) -> HypermeshResult<DeferredIntersectionSpan<'point>> {
    let mut span = DeferredIntersectionSpan::default();
    if let [v0, v1, v2] = vertices {
        let [c0, c1, c2] = match retained_classifications {
            Some(classifications) => *classifications,
            None => {
                let classify = |vertex| {
                    classify_polygon_vertex_with_plane_predicate_decision(
                        decisions,
                        edge_polygon,
                        vertices,
                        vertex,
                        plane_predicate,
                    )
                };
                [classify(0)?, classify(1)?, classify(2)?]
            }
        };
        let two_proper_crossings = triangle_has_two_proper_plane_crossings([c0, c1, c2]);
        let lazy_schedule = if two_proper_crossings
            && !plane_owner.support_plane_has_lossless_primitive_storage()
            && rational_plane_exact_crossing_is_expensive(plane)
        {
            let [q0, q1, q2] =
                [0, 1, 2].map(|vertex| edge_polygon.known_vertex_predicate_query(vertex));
            if let (Some(filter), Some(q0), Some(q1), Some(q2)) =
                (plane_predicate.rational_filter(), q0, q1, q2)
            {
                Some(PolygonPlaneCrossingSchedule::Lazy {
                    filter,
                    queries: [q0, q1, q2],
                })
            } else {
                None
            }
        } else {
            None
        };
        let support_values = (lazy_schedule.is_none() && two_proper_crossings).then(|| {
            [
                plane.expression_at_point(v0),
                plane.expression_at_point(v1),
                plane.expression_at_point(v2),
            ]
        });
        let crossing_schedule = lazy_schedule.unwrap_or(PolygonPlaneCrossingSchedule::Eager);
        extend_polygon_plane_slice_edge(
            decisions,
            &mut span,
            edge_polygon,
            0,
            0,
            v0,
            v1,
            c0,
            c1,
            support_values
                .as_ref()
                .map(|values| (&values[0], &values[1])),
            &crossing_schedule,
            plane,
            plane_identity,
            axis,
            reverse_slice,
        )?;
        extend_polygon_plane_slice_edge(
            decisions,
            &mut span,
            edge_polygon,
            1,
            usize::from(c0 == Classification::On),
            v1,
            v2,
            c1,
            c2,
            support_values
                .as_ref()
                .map(|values| (&values[1], &values[2])),
            &crossing_schedule,
            plane,
            plane_identity,
            axis,
            reverse_slice,
        )?;
        extend_polygon_plane_slice_edge(
            decisions,
            &mut span,
            edge_polygon,
            2,
            if c1 == Classification::On { 2 } else { 1 },
            v2,
            v0,
            c2,
            c0,
            support_values
                .as_ref()
                .map(|values| (&values[2], &values[0])),
            &crossing_schedule,
            plane,
            plane_identity,
            axis,
            reverse_slice,
        )?;
        return Ok(span);
    }

    if vertices.is_empty() {
        return Ok(span);
    }
    let first_class = classify_polygon_vertex_with_plane_predicate_decision(
        decisions,
        edge_polygon,
        vertices,
        0,
        plane_predicate,
    )?;
    let last_class = if vertices.len() == 1 {
        first_class
    } else {
        classify_polygon_vertex_with_plane_predicate_decision(
            decisions,
            edge_polygon,
            vertices,
            vertices.len() - 1,
            plane_predicate,
        )?
    };
    let mut previous_class = last_class;
    let mut start_class = first_class;
    let crossing_schedule = PolygonPlaneCrossingSchedule::Eager;
    for index in 0..vertices.len() {
        let start = &vertices[index];
        let end = &vertices[(index + 1) % vertices.len()];
        let end_class = if index + 1 == vertices.len() {
            first_class
        } else if index + 2 == vertices.len() {
            last_class
        } else {
            classify_polygon_vertex_with_plane_predicate_decision(
                decisions,
                edge_polygon,
                vertices,
                index + 1,
                plane_predicate,
            )?
        };
        let vertex_discovery_edge = if index == 0 || previous_class == Classification::On {
            index
        } else {
            index - 1
        };
        extend_polygon_plane_slice_edge(
            decisions,
            &mut span,
            edge_polygon,
            index,
            vertex_discovery_edge,
            start,
            end,
            start_class,
            end_class,
            None,
            &crossing_schedule,
            plane,
            plane_identity,
            axis,
            reverse_slice,
        )?;
        previous_class = start_class;
        start_class = end_class;
    }
    Ok(span)
}

/// Emit an on-plane start vertex once or record a strict crossing from positive to
/// negative side. Retain the discovery edge, any available incidence recipe and a schedule
/// for comparing the crossing coordinate.
#[inline]
fn extend_polygon_plane_slice_edge<'point>(
    decisions: &DecisionContext,
    span: &mut DeferredIntersectionSpan<'point>,
    edge_polygon: &'point ConvexPolygon,
    edge_index: usize,
    vertex_discovery_edge: usize,
    start: &'point Point3,
    end: &'point Point3,
    start_class: Classification,
    end_class: Classification,
    support_values: Option<(&Real, &Real)>,
    crossing_schedule: &PolygonPlaneCrossingSchedule<'_>,
    plane: &'point Plane,
    plane_identity: Option<ConstructionPlaneIdentity>,
    axis: SupportLineAxis,
    reverse_slice: bool,
) -> HypermeshResult<()> {
    if start_class == Classification::On {
        extend_deferred_span(
            decisions,
            span,
            DeferredIntersectionPoint {
                geometry: affine_deferred_geometry(start, axis),
                identity: plane_identity
                    .and_then(|_| polygon_vertex_identity(edge_polygon, edge_index)),
                discovery_order: (reverse_slice, vertex_discovery_edge),
            },
        )?;
    }

    if !matches!(
        (start_class, end_class),
        (Classification::Negative, Classification::Positive)
            | (Classification::Positive, Classification::Negative)
    ) {
        return Ok(());
    }
    crate::trace_dispatch!("deferred-segment-plane", "proper-crossing");

    let (positive_endpoint, negative_endpoint) = if start_class == Classification::Positive {
        (start, end)
    } else {
        (end, start)
    };
    let crease = edge_polygon.crease_supports(edge_index);
    let geometry = match crossing_schedule {
        PolygonPlaneCrossingSchedule::Lazy { filter, queries } => {
            crate::trace_dispatch!("deferred-segment-plane", "lazy-certified-schedule");
            let enclosure = filter.segment_intersection_coordinate_enclosure(
                queries[edge_index],
                queries[(edge_index + 1) % 3],
                axis.index(),
            );
            crate::trace_dispatch!(
                "deferred-segment-plane",
                if enclosure.is_some() {
                    "ratio-enclosure"
                } else {
                    "ratio-enclosure-unavailable"
                }
            );
            DeferredIntersectionGeometry::SegmentPlane {
                ratio: DeferredSegmentPlaneRatio::Lazy { plane, axis },
                enclosure,
                start: positive_endpoint,
                end: negative_endpoint,
                crease,
            }
        }
        PolygonPlaneCrossingSchedule::Eager => {
            crate::trace_dispatch!("deferred-segment-plane", "eager-exact-schedule");
            let owned_support_values;
            let (start_support, end_support) = match support_values {
                Some(values) => values,
                None => {
                    owned_support_values = (
                        plane.expression_at_point(start),
                        plane.expression_at_point(end),
                    );
                    (&owned_support_values.0, &owned_support_values.1)
                }
            };
            let (positive_support, negative_support) = if start_class == Classification::Positive {
                (start_support, end_support)
            } else {
                (end_support, start_support)
            };
            let denominator = positive_support - negative_support;
            let coordinate_numerator = Real::signed_product_sum(
                [true, false],
                [
                    [positive_support, axis.coordinate(negative_endpoint)],
                    [negative_support, axis.coordinate(positive_endpoint)],
                ],
            );
            let enclosure = certified_ratio_enclosure(&coordinate_numerator, &denominator);
            DeferredIntersectionGeometry::SegmentPlane {
                ratio: DeferredSegmentPlaneRatio::Exact {
                    coordinate_numerator,
                    denominator,
                    parameter_numerator: positive_support.clone(),
                    plane,
                },
                enclosure,
                start: positive_endpoint,
                end: negative_endpoint,
                crease,
            }
        }
    };
    extend_deferred_span(
        decisions,
        span,
        DeferredIntersectionPoint {
            geometry,
            identity: edge_plane_intersection_identity(edge_polygon, edge_index, plane_identity),
            discovery_order: (reverse_slice, edge_index),
        },
    )
}

/// Recover the vertex recipe at this cycle position if the polygon retained it.
fn polygon_vertex_identity(
    polygon: &ConvexPolygon,
    vertex: usize,
) -> Option<ConstructionVertexIdentity> {
    polygon.known_vertex_identities()?.get(vertex)
}

/// Combine the authored edge identity with the cutting plane identity. Incomplete inputs
/// leave the crossing unlabelled.
fn edge_plane_intersection_identity(
    polygon: &ConvexPolygon,
    edge: usize,
    plane: Option<ConstructionPlaneIdentity>,
) -> Option<ConstructionVertexIdentity> {
    Some(
        polygon
            .known_edge_identities()?
            .get(edge)?
            .intersection_identity(plane?),
    )
}

/// Graph traversal limit when comparing construction depths; a larger graph
/// counts as deeper than any complete one.
const CREASE_DEPTH_NODE_LIMIT: usize = 1 << 12;

/// Take the maximum expression depth across coordinates, with zero for no inputs. Treat
/// any traversal exceeding the per-value node limit as maximal depth.
fn construction_depth<'a>(values: impl IntoIterator<Item = &'a Real>) -> usize {
    values
        .into_iter()
        .map(|value| {
            let size = value.representation_size(CREASE_DEPTH_NODE_LIMIT);
            if size.complete {
                size.depth
            } else {
                usize::MAX
            }
        })
        .max()
        .unwrap_or(0)
}

/// Borrow the three normal components followed by the additive offset to measure the
/// support’s expression depth.
fn plane_coefficients(plane: &Plane) -> [&Real; 4] {
    [
        &plane.normal.x,
        &plane.normal.y,
        &plane.normal.z,
        &plane.offset,
    ]
}

/// The crossing of a source crease with a cutting plane, from planes alone.
///
/// `first` and `second` are distinct planes that both contain the segment
/// from `start` to `end`, so they meet exactly in its line, and the segment
/// crosses `cutting` properly. The three normals are therefore independent,
/// and their unique common point is the crossing: the same point as
/// interpolation between the segment's endpoints. Built from the planes, its
/// expression does not grow with the endpoints' construction history.
///
/// Compare the deepest endpoint coordinate to the deepest coefficient of
/// the two crease planes. Only a strictly deeper endpoint triggers this
/// route. Source provenance alone does not choose the schedule. Keep shared
/// expressions and recover exact axis-plane coordinates. If a required
/// determinant division fails, return `None` so the caller can interpolate.
fn crease_plane_crossing(
    start: &Point3,
    end: &Point3,
    first: &Plane,
    second: &Plane,
    cutting: &Plane,
) -> Option<Point3> {
    let endpoints = construction_depth(
        [start, end]
            .into_iter()
            .flat_map(|point| [&point.x, &point.y, &point.z]),
    );
    if endpoints
        <= construction_depth(
            plane_coefficients(first)
                .into_iter()
                .chain(plane_coefficients(second)),
        )
    {
        return None;
    }
    let homogeneous = hyperlattice::intersect_three_planes(first, second, cutting);
    let coordinate = |axis: usize, value: &Real| {
        let [start, end] = [start, end].map(|point| axis_ref(point, axis));
        if start == end {
            Some(start.clone())
        } else {
            (value / &homogeneous.w).ok()
        }
    };
    let mut point = Point3::new(
        coordinate(0, &homogeneous.x)?,
        coordinate(1, &homogeneous.y)?,
        coordinate(2, &homogeneous.z)?,
    );
    retain_exact_axis_plane_coordinate(&mut point, first);
    retain_exact_axis_plane_coordinate(&mut point, second);
    crate::trace_dispatch!("deferred-segment-plane", "crease-plane-triple");
    Some(point)
}

/// Interpolate the selected edge at the supplied numerator over denominator. Use fused
/// rational interpolation for stored dyadics and reuse equal coordinates on the general
/// path. Preserve division errors as [HypermeshError::SegmentPlaneScalar].
fn intersect_segment_plane_from_ratio(
    start: &Point3,
    end: &Point3,
    numerator: &Real,
    denominator: &Real,
) -> HypermeshResult<Point3> {
    if [
        &start.x,
        &start.y,
        &start.z,
        &end.x,
        &end.y,
        &end.z,
        numerator,
        denominator,
    ]
    .into_iter()
    .all(Real::is_exact_dyadic_rational)
    {
        let [x, y, z] = Real::exact_rational_interpolate_point3_known_dyadic(
            [&start.x, &start.y, &start.z],
            [&end.x, &end.y, &end.z],
            numerator,
            denominator,
        )
        .map_err(HypermeshError::SegmentPlaneScalar)?;
        return Ok(Point3::new(x, y, z));
    }
    let t = (numerator / denominator).map_err(HypermeshError::SegmentPlaneScalar)?;
    // A coordinate both endpoints store as one expression is constant along
    // the segment; keeping it lets later comparisons decide it structurally.
    let coordinate = |start: &Real, end: &Real| {
        if start == end {
            start.clone()
        } else {
            start + &(t.clone() * (end - start))
        }
    };

    Ok(Point3::new(
        coordinate(&start.x, &end.x),
        coordinate(&start.y, &end.y),
        coordinate(&start.z, &end.z),
    ))
}

/// Choose a nonzero component of the cross product of the support normals. Try all needed
/// strict probes before any terminal decision. Return no axis for parallelism or a
/// predicate error if undecided.
fn support_line_order_axis(
    decisions: &DecisionContext,
    left: &Plane,
    right: &Plane,
) -> HypermeshResult<Option<SupportLineAxis>> {
    let components = [
        (
            SupportLineAxis::X,
            &left.normal.y,
            &right.normal.z,
            &left.normal.z,
            &right.normal.y,
        ),
        (
            SupportLineAxis::Y,
            &left.normal.z,
            &right.normal.x,
            &left.normal.x,
            &right.normal.z,
        ),
        (
            SupportLineAxis::Z,
            &left.normal.x,
            &right.normal.y,
            &left.normal.y,
            &right.normal.x,
        ),
    ];
    let mut unresolved = 0_u8;
    let mut refinement = None;
    for (index, &(axis, a, b, c, d)) in components.iter().enumerate() {
        match probe_two_product_difference_strict(decisions, a, b, c, d) {
            Ok(Classification::Negative | Classification::Positive) => return Ok(Some(axis)),
            Ok(Classification::On) => {}
            Err(request) => {
                refinement.get_or_insert(request);
                unresolved |= 1 << index;
            }
        }
    }
    if unresolved == 0 {
        return Ok(None);
    }
    if decisions.policy() == hyperlimit::PredicatePolicy::STRICT {
        return Err(HypermeshError::PredicateUndecided {
            predicate: "polygon support-plane parallelism",
            refinement,
        });
    }

    // Parallelism is a composite predicate. Only after every component has
    // exhausted its strict proof path may APPROXIMATE_512 resolve the still
    // unknown components. A later certified nonzero component therefore keeps
    // the whole support-line decision certified.
    for (index, &(axis, a, b, c, d)) in components.iter().enumerate() {
        if unresolved & (1 << index) != 0
            && classify_two_product_difference(decisions, a, b, c, d)? != Classification::On
        {
            return Ok(Some(axis));
        }
    }
    Ok(None)
}

/// Try the sign of a·b − c·d with the rational kernel and then strict scalar refinement.
/// An unresolved sign leaves later components eligible to settle parallelism.
fn probe_two_product_difference_strict(
    decisions: &DecisionContext,
    a: &Real,
    b: &Real,
    c: &Real,
    d: &Real,
) -> Result<Classification, hyperlimit::PredicateRefinement> {
    if let Some(classification) = classify_exact_two_product_difference(a, b, c, d) {
        return Ok(classification);
    }
    let value = Real::signed_product_sum([true, false], [[a, b], [c, d]]);
    decisions
        .resolve(hyperlimit::classify_real_sign(
            &value,
            hyperlimit::PredicatePolicy::STRICT,
        ))
        .map(|sign| match sign {
            hyperlimit::Sign::Negative => Classification::Negative,
            hyperlimit::Sign::Zero => Classification::On,
            hyperlimit::Sign::Positive => Classification::Positive,
        })
}

/// Decide the two-product difference directly for four stored rationals. Decline other
/// representations.
fn classify_exact_two_product_difference(
    a: &Real,
    b: &Real,
    c: &Real,
    d: &Real,
) -> Option<Classification> {
    let [Some(a), Some(b), Some(c), Some(d)] = [a, b, c, d].map(Real::exact_rational_ref) else {
        return None;
    };
    Some(
        match hyperlattice::Rational::signed_product_sum_ordering([true, false], [[a, b], [c, d]]) {
            std::cmp::Ordering::Less => Classification::Negative,
            std::cmp::Ordering::Equal => Classification::On,
            std::cmp::Ordering::Greater => Classification::Positive,
        },
    )
}

/// Use the stored rational difference sign when possible, otherwise classify the symbolic
/// signed sum under the caller’s policy.
fn classify_two_product_difference(
    decisions: &DecisionContext,
    a: &Real,
    b: &Real,
    c: &Real,
    d: &Real,
) -> HypermeshResult<Classification> {
    if let Some(classification) = classify_exact_two_product_difference(a, b, c, d) {
        return Ok(classification);
    }
    classify_real(
        decisions,
        &Real::signed_product_sum([true, false], [[a, b], [c, d]]),
    )
}

/// Hash a recipe to choose a collision chain. The graph builder checks the full identity
/// before sharing a point.
fn construction_identity_fingerprint(identity: &ConstructionVertexIdentity) -> u64 {
    let mut hasher = StorageIdentityHasher::default();
    identity.hash(&mut hasher);
    hasher.finish()
}

/// Keep the first position of each equal group and its least available recipe. Compare
/// under the operation policy and remove duplicates in place without discarding vector
/// capacity.
fn dedup_deferred_coplanar_points(
    decisions: &DecisionContext,
    points: &mut Vec<DeferredCoplanarPoint<'_>>,
) -> HypermeshResult<()> {
    let mut candidate = 0;
    while candidate < points.len() {
        let mut duplicate = None;
        for existing in 0..candidate {
            let existing_point = points[existing].point;
            let candidate_point = points[candidate].point;
            if existing_point == candidate_point
                || crate::predicate::points_equal(decisions, existing_point, candidate_point)?
            {
                duplicate = Some(existing);
                break;
            }
        }
        if let Some(existing) = duplicate {
            let point = points.remove(candidate);
            if point.identity.as_ref().is_some_and(|identity| {
                points[existing]
                    .identity
                    .as_ref()
                    .is_none_or(|existing| identity < existing)
            }) {
                points[existing].identity = point.identity;
            }
        } else {
            candidate += 1;
        }
    }
    Ok(())
}

/// Closed polygon contacts, support-line schedules, construction identities and
/// arrangement graph regressions.
#[cfg(test)]
mod tests {
    use hyperlattice::{Point3, Real};

    use super::{
        ConstructedIntersectionPoint, ConstructedIntersectionSegment,
        ConstructedPairwiseIntersection, CoplanarClassificationMatrix, DeferredCoplanarPoint,
        DeferredIntersectionGeometry, DeferredIntersectionPoint, DeferredIntersectionSpan,
        DeferredSegmentPlaneRatio, PairwiseIntersection, PairwiseIntersectionEvent,
        PairwiseIntersectionEventIds, PairwiseIntersectionGraphBuilder,
        PairwiseIntersectionScratch, PolygonVertexArena, RetainedSharedVertexSchedule,
        StoredIntersectionKind, affine_deferred_geometry, certified_enclosure_ordering,
        certified_ratio_enclosure, classify_two_product_difference, compare_deferred_points,
        dedup_deferred_coplanar_points, intersect_deferred_spans,
        intersect_polygons_with_vertices_constructed, pairwise_intersections_by_polygon_from_bvh,
        polygon_cycles_share_reversed_manifold_triangle_edge, retained_shared_triangle_vertex,
        retained_shared_vertex_schedule, source_face_pair_key, support_line_order_axis,
        triangle_has_two_proper_plane_crossings, triangle_plane_slice_vertex,
        triangle_reaches_plane,
    };
    use crate::bvh::ExactBvh;
    use crate::context::{DecisionContext, MeshContext};
    use crate::error::HypermeshError;
    use crate::geometry::{Classification, Plane};
    use crate::polygon::{ConstructionPlaneIdentity, ConstructionVertexIdentity};
    use crate::test_allocation::refuse;
    use crate::test_support::assert_refusal;

    /// A valid face count can still fail at either seed allocation. Recreating
    /// the builder must leave all face rows present and empty.
    #[test]
    fn graph_seed_refusals_preserve_the_source() {
        for (skip, stage) in [
            "pairwise intersection face arena",
            "radially separated source-face pairs",
        ]
        .into_iter()
        .enumerate()
        {
            assert_refusal(
                refuse(None, skip, || PairwiseIntersectionGraphBuilder::new(2)),
                stage,
            );
            let graph = PairwiseIntersectionGraphBuilder::new(2)
                .unwrap()
                .finish()
                .unwrap();
            assert_eq!(graph.offsets.as_ref(), [0, 0, 0]);
        }
    }

    /// Neither plane class nor growth beyond the initial radial estimate may
    /// publish a partial pair. Repeated insertions fold to one key at finish.
    #[test]
    fn graph_fact_refusals_allow_retry() {
        let mut graph = PairwiseIntersectionGraphBuilder::new(3).unwrap();
        for coplanar in [true, false] {
            let right = if coplanar { 1 } else { 2 };
            assert_refusal(
                refuse(None, 0, || {
                    graph.append_face_plane_relation(0, right, coplanar)
                }),
                "source-face plane relations",
            );
            assert!(if coplanar {
                graph.coplanar_face_pair_keys.is_empty()
            } else {
                graph.distinct_plane_face_pair_keys.is_empty()
            });
            graph
                .append_face_plane_relation(0, right, coplanar)
                .unwrap();
        }
        let seed = graph.radially_separated_face_pair_keys.capacity();
        for _ in 0..seed {
            graph.append_radially_separated_face_pair(0, 2).unwrap();
        }
        assert_refusal(
            refuse(None, 0, || graph.append_radially_separated_face_pair(1, 2)),
            "radially separated source-face pairs",
        );
        assert_eq!(graph.radially_separated_face_pair_keys.len(), seed);
        graph.append_radially_separated_face_pair(1, 2).unwrap();
        let facts = graph.finish().unwrap().take_face_pair_facts();
        assert_eq!(&*facts.coplanar, &[1]);
        assert_eq!(&*facts.distinct_planes, &[2]);
        assert_eq!(&*facts.radially_separated, &[2, (1u64 << 32) | 2]);
    }

    /// Decline each of the five segment, event and recipe reservations
    /// before interning. Retry must bind both directions to the same cut.
    #[test]
    fn graph_cut_refusals_keep_both_rows_empty() {
        let endpoint = |vertex| ConstructedIntersectionPoint {
            point: Point3::new(Real::from(vertex), Real::zero(), Real::zero()),
            identity: Some(ConstructionVertexIdentity::Source { mesh: 0, vertex }),
        };
        for (skip, stage) in [
            "pairwise intersection segment arena",
            "pairwise intersection graph",
            "pairwise intersection construction arena",
            "pairwise intersection construction arena",
            "pairwise intersection construction arena",
        ]
        .into_iter()
        .enumerate()
        {
            let mut builder = PairwiseIntersectionGraphBuilder::new(2).unwrap();
            let segment = ConstructedIntersectionSegment {
                v0: endpoint(0),
                v1: endpoint(1),
            };
            let kind = StoredIntersectionKind::NonCoplanarSegment;
            let retry = segment.clone();
            assert_refusal(
                refuse(None, skip, || {
                    builder.append_constructed_segment_pair(0, 1, segment, kind)
                }),
                stage,
            );
            assert_eq!(&*builder.counts, &[0, 0]);
            assert!(builder.events.is_empty() && builder.segments.is_empty());
            assert!(builder.points.is_empty() && builder.point_identities.is_empty());
            assert!(
                builder.construction_heads.is_empty() && builder.construction_aliases.is_empty()
            );
            builder
                .append_constructed_segment_pair(0, 1, retry, kind)
                .unwrap();
            let graph = builder.finish().unwrap();
            assert_eq!(&*graph.offsets, &[0, 1, 2]);
            for face in 0..2 {
                assert_eq!(
                    graph.event_ids(face).unwrap().next().unwrap().unwrap(),
                    PairwiseIntersectionEventIds::NonCoplanarSegment {
                        endpoints: [0, 1],
                        other_polygon: (1 - face) as u32,
                    }
                );
                let (point, identity) = graph.construction_point(face as u32).unwrap();
                let expected = endpoint(face as u32);
                assert_eq!(point, &expected.point);
                assert_eq!(Some(identity), expected.identity.as_ref());
            }
        }
    }

    /// Finalization consumes the builder. Rebuilding after either refusal
    /// must preserve the empty middle row and the reciprocal overlap.
    #[test]
    fn graph_finish_refusals_preserve_the_source() {
        let build = || {
            let mut builder = PairwiseIntersectionGraphBuilder::new(3).unwrap();
            builder.append_coplanar_overlap_pair(0, 2).unwrap();
            builder
        };
        for (skip, stage) in [
            "pairwise intersection graph offsets",
            "pairwise intersection graph rows",
        ]
        .into_iter()
        .enumerate()
        {
            let builder = build();
            assert_refusal(refuse(None, skip, || builder.finish()), stage);
            let graph = build().finish().unwrap();
            assert_eq!(&*graph.offsets, &[0, 1, 1, 2]);
            for (face, other_polygon) in [(0, 2), (2, 0)] {
                assert_eq!(
                    graph.event_ids(face).unwrap().next().unwrap().unwrap(),
                    PairwiseIntersectionEventIds::CoplanarOverlap { other_polygon }
                );
            }
        }
    }

    /// Vertex storage is reserved before cloning the first retained position.
    /// A fresh attempt must expose the original triangle in authored order.
    #[test]
    fn pair_buffer_refusal_preserves_vertex_rows() {
        let decisions = crate::test_support::approximate_decisions();
        let vertices = [
            Point3::origin(),
            Point3::new(Real::one(), Real::zero(), Real::zero()),
            Point3::new(Real::zero(), Real::one(), Real::zero()),
        ];
        let polygons = [crate::test_support::approximate_convex_triangle(
            &vertices[0],
            &vertices[1],
            &vertices[2],
            0,
            0,
        )];
        for (skip, stage) in [
            "pairwise polygon vertex offsets",
            "pairwise polygon vertex arena",
        ]
        .into_iter()
        .enumerate()
        {
            let build = || PolygonVertexArena::build(&decisions, &polygons);
            assert_refusal(refuse(None, skip, build), stage);
            let arena = build().unwrap();
            assert_eq!(arena.row(0).unwrap(), vertices);
        }
    }

    /// The exclusion vector and directed edges are required for this
    /// certified pair. Retry must recover its one reversed adjacency.
    #[test]
    fn pair_buffer_refusal_preserves_exclusion_adjacency() {
        let p = |x, y| Point3::new(Real::from(x), Real::from(y), Real::zero());
        let mut polygons = [
            crate::test_support::approximate_convex_triangle(&p(0, 0), &p(1, 0), &p(0, 1), 0, 0),
            crate::test_support::approximate_convex_triangle(&p(1, 0), &p(1, 1), &p(0, 1), 0, 1),
        ];
        polygons[0]
            .set_source_triangle_edge_identities(0, [0, 1, 2])
            .unwrap();
        polygons[1]
            .set_source_triangle_edge_identities(0, [1, 3, 2])
            .unwrap();
        for skip in 0..2 {
            let mut graph = PairwiseIntersectionGraphBuilder::new(2).unwrap();
            assert_refusal(
                refuse(None, skip, || {
                    super::embedded_input_exclusion_groups(&polygons, &[true], &mut graph)
                }),
                "embedded input exclusion groups",
            );
            assert!(graph.radially_separated_face_pair_keys.is_empty());
            let groups =
                super::embedded_input_exclusion_groups(&polygons, &[true], &mut graph).unwrap();
            assert_eq!(groups.unwrap(), [0, 0]);
            assert_eq!(graph.radially_separated_face_pair_keys, [1]);
        }
    }

    /// Each coplanar table is fallible even for two triangles. Reuse the
    /// partially prepared scratch and require the entire common edge.
    #[test]
    fn pair_buffer_refusal_preserves_coplanar_contact() {
        let p = |x, y| Point3::new(Real::from(x), Real::from(y), Real::zero());
        let left = [p(0, 0), p(1, 0), p(0, 1)];
        let right = [p(1, 0), p(1, 1), p(0, 1)];
        let a =
            crate::test_support::approximate_convex_triangle(&left[0], &left[1], &left[2], 0, 0);
        let b =
            crate::test_support::approximate_convex_triangle(&right[0], &right[1], &right[2], 1, 0);
        for (skip, stage) in [
            "coplanar classification matrix",
            "coplanar point query scratch",
            "coplanar plane predicate scratch",
            "coplanar polygon contact candidates",
        ]
        .into_iter()
        .enumerate()
        {
            let decisions = crate::test_support::approximate_decisions();
            let mut scratch = PairwiseIntersectionScratch::default();
            // The point query vector can request the same layout as the contacts.
            // Prepare the matrix buffers before targeting the contact allocation.
            if stage == "coplanar polygon contact candidates" {
                scratch.coplanar_classifications.reserve_exact(18);
                scratch.coplanar_queries.reserve_exact(6);
                scratch.coplanar_plane_predicates.reserve_exact(6);
            }
            let mut intersect = || {
                super::intersect_coplanar_constructed(
                    &decisions,
                    &a,
                    &left,
                    &b,
                    &right,
                    false,
                    &mut scratch,
                )
            };
            // Geometric predicates run before the candidate reservation.
            // Select that buffer by layout instead of counting their allocations.
            let failure = if stage == "coplanar polygon contact candidates" {
                let layout = std::alloc::Layout::array::<DeferredCoplanarPoint<'_>>(6).unwrap();
                refuse(Some(layout), 0, &mut intersect)
            } else {
                refuse(None, skip, &mut intersect)
            };
            assert_refusal(failure, stage);
            let ConstructedPairwiseIntersection::CoplanarSegment(edge) = intersect().unwrap()
            else {
                panic!("expected a shared edge")
            };
            assert_eq!(edge.v0.point, left[1]);
            assert_eq!(edge.v1.point, left[2]);
            assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
        }
    }

    /// Dyadic interpolation and ordinary division both preserve the
    /// original cause. An undecided denominator has a different diagnostic
    /// from a denominator known to vanish.
    #[test]
    fn crossing_interpolation_preserves_scalar_causes() {
        use hyperreal::Problem;
        use std::error::Error;

        let start = Point3::origin();
        let end = Point3::new(Real::one(), Real::zero(), Real::zero());
        for (numerator, denominator, expected) in [
            (Real::one(), Real::zero(), Problem::DivideByZero),
            (Real::pi(), Real::zero(), Problem::DivideByZero),
            (
                Real::one(),
                terminally_unresolved_zero(),
                Problem::UnknownZero,
            ),
        ] {
            let error =
                super::intersect_segment_plane_from_ratio(&start, &end, &numerator, &denominator)
                    .unwrap_err();
            assert_eq!(error, HypermeshError::SegmentPlaneScalar(expected));
            assert_eq!(
                error.source().and_then(|e| e.downcast_ref::<Problem>()),
                Some(&expected)
            );
        }
        let midpoint =
            super::intersect_segment_plane_from_ratio(&start, &end, &Real::one(), &Real::from(2))
                .unwrap();
        assert_eq!(
            midpoint,
            Point3::new(
                Real::new(hyperlattice::Rational::fraction(1, 2).unwrap()),
                Real::zero(),
                Real::zero()
            )
        );
    }

    /// An oblique placeholder plane for synthetic ratio fixtures. No axis
    /// coordinate is overwritten during materialization.
    fn unaligned_test_plane() -> &'static Plane {
        /// Shared support with normal (1, 1, 1) and zero offset.
        static PLANE: std::sync::OnceLock<Plane> = std::sync::OnceLock::new();
        PLANE.get_or_init(|| {
            Plane::from_coefficients(Real::one(), Real::one(), Real::one(), Real::zero())
        })
    }

    /// Encode a singleton interval with only its minimum populated.
    fn deferred_point_span<'point>(
        point: DeferredIntersectionPoint<'point>,
    ) -> DeferredIntersectionSpan<'point> {
        DeferredIntersectionSpan {
            minimum: Some(point),
            maximum: None,
        }
    }

    /// Check a proved trigonometric zero before returning the independent sine-addition
    /// residual that resists strict classification.
    fn terminally_unresolved_zero() -> Real {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        crate::test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one())
    }

    /// Retain the supplied distinct bounds of a test interval in axis order.
    fn deferred_segment_span<'point>(
        minimum: DeferredIntersectionPoint<'point>,
        maximum: DeferredIntersectionPoint<'point>,
    ) -> DeferredIntersectionSpan<'point> {
        DeferredIntersectionSpan {
            minimum: Some(minimum),
            maximum: Some(maximum),
        }
    }

    /// Cap the inline point and span sizes independently of the expression graphs they
    /// reference.
    #[test]
    fn deferred_support_line_carrier_stays_stack_compact() {
        let point_bytes = core::mem::size_of::<DeferredIntersectionPoint<'static>>();
        let span_bytes = core::mem::size_of::<DeferredIntersectionSpan<'static>>();
        assert!(
            point_bytes <= 256,
            "deferred point grew to {point_bytes} bytes"
        );
        assert!(
            span_bytes <= 528,
            "deferred span grew to {span_bytes} bytes"
        );
    }

    /// Enumerate all 27 sign triples to check closed triangle reachability against an
    /// independent side test.
    #[test]
    fn triangle_plane_prepass_rejects_only_one_open_halfspace() {
        let values = [
            Classification::Negative,
            Classification::On,
            Classification::Positive,
        ];
        for c0 in values {
            for c1 in values {
                for c2 in values {
                    let classifications = [c0, c1, c2];
                    let expected = classifications.contains(&Classification::On)
                        || (classifications.contains(&Classification::Negative)
                            && classifications.contains(&Classification::Positive));
                    assert_eq!(triangle_reaches_plane(classifications), expected);
                }
            }
        }
    }

    /// Compare the isolated-corner shortcut to the unique on-plane vertex with both other
    /// signs equal and strict.
    #[test]
    fn retained_vertex_slice_proof_covers_every_triangle_classification() {
        let values = [
            Classification::Negative,
            Classification::On,
            Classification::Positive,
        ];
        for c0 in values {
            for c1 in values {
                for c2 in values {
                    let classifications = [c0, c1, c2];
                    let expected = (0..3).find(|&vertex| {
                        classifications[vertex] == Classification::On
                            && (0..3)
                                .filter(|&other| other != vertex)
                                .map(|other| classifications[other])
                                .reduce(|first, second| {
                                    if first == second {
                                        first
                                    } else {
                                        Classification::On
                                    }
                                })
                                .is_some_and(|side| side != Classification::On)
                    });
                    assert_eq!(triangle_plane_slice_vertex(classifications), expected);
                }
            }
        }
    }

    /// Count actual strict side changes around each classified triangle to check
    /// eligibility for shared support values.
    #[test]
    fn triangle_support_values_are_shared_only_across_two_proper_crossings() {
        let values = [
            Classification::Negative,
            Classification::On,
            Classification::Positive,
        ];
        for c0 in values {
            for c1 in values {
                for c2 in values {
                    let classifications = [c0, c1, c2];
                    let proper_crossings = [(c0, c1), (c1, c2), (c2, c0)]
                        .into_iter()
                        .filter(|(start, end)| {
                            matches!(
                                (start, end),
                                (Classification::Negative, Classification::Positive)
                                    | (Classification::Positive, Classification::Negative)
                            )
                        })
                        .count();
                    assert_eq!(
                        triangle_has_two_proper_plane_crossings(classifications),
                        proper_crossings == 2,
                    );
                }
            }
        }
    }

    /// Compare direct two-product signs to the classified materialized difference on 512
    /// integer inputs.
    #[test]
    fn sign_only_two_product_difference_matches_materialized_value() {
        let decisions = crate::test_support::approximate_decisions();
        for seed in 0_i64..512 {
            let value = |multiplier: i64, addend: i64| {
                Real::from((seed * multiplier + addend).rem_euclid(43) - 21)
            };
            let [a, b, c, d] = [value(3, 1), value(5, 2), value(7, 3), value(11, 4)];
            let materialized = Real::signed_product_sum([true, false], [[&a, &b], [&c, &d]]);
            let expected = crate::predicate::classify_real(&decisions, &materialized).unwrap();
            assert_eq!(
                classify_two_product_difference(&decisions, &a, &b, &c, &d).unwrap(),
                expected,
                "seed={seed}",
            );
        }
    }

    /// Check 1,024 rational comparisons against divided exact values. Require more than
    /// 900 certified enclosure decisions.
    #[test]
    fn certified_deferred_ratio_order_matches_materialized_exact_rationals() {
        let decisions = crate::test_support::approximate_decisions();
        let origin = Point3::origin();
        let endpoint = |numerator: i64, denominator: i64| {
            let (numerator, denominator) = if denominator > 0 {
                (numerator, denominator)
            } else {
                (-numerator, -denominator)
            };
            let numerator = Real::from(numerator);
            let denominator = Real::from(denominator);
            let enclosure = certified_ratio_enclosure(&numerator, &denominator);
            DeferredIntersectionPoint {
                geometry: DeferredIntersectionGeometry::SegmentPlane {
                    ratio: DeferredSegmentPlaneRatio::Exact {
                        coordinate_numerator: numerator,
                        denominator,
                        parameter_numerator: Real::zero(),
                        plane: unaligned_test_plane(),
                    },
                    enclosure,
                    start: &origin,
                    end: &origin,
                    crease: None,
                },
                identity: None,
                discovery_order: (false, 0),
            }
        };

        let mut enclosure_decisions = 0;
        for seed in 0_i64..1_024 {
            let nonzero = |value: i64| if value == 0 { 1 } else { value };
            let left_numerator = (seed * 5 + 3).rem_euclid(47) - 23;
            let left_denominator = nonzero((seed * 7 + 1).rem_euclid(37) - 18);
            let right_numerator = (seed * 11 + 5).rem_euclid(43) - 21;
            let right_denominator = nonzero((seed * 13 + 2).rem_euclid(41) - 20);
            let left_value = (&Real::from(left_numerator) / &Real::from(left_denominator)).unwrap();
            let right_value =
                (&Real::from(right_numerator) / &Real::from(right_denominator)).unwrap();
            let expected = left_value
                .exact_rational_ref()
                .unwrap()
                .partial_cmp(right_value.exact_rational_ref().unwrap())
                .unwrap();
            let left = endpoint(left_numerator, left_denominator);
            let right = endpoint(right_numerator, right_denominator);
            if let (
                DeferredIntersectionGeometry::SegmentPlane {
                    enclosure: Some(left),
                    ..
                },
                DeferredIntersectionGeometry::SegmentPlane {
                    enclosure: Some(right),
                    ..
                },
            ) = (&left.geometry, &right.geometry)
                && let Some(filtered) = certified_enclosure_ordering(*left, *right)
            {
                enclosure_decisions += 1;
                assert_eq!(filtered, expected, "enclosure seed={seed}");
            }

            assert_eq!(
                compare_deferred_points(&decisions, &left, &right).unwrap(),
                expected,
                "seed={seed}",
            );
        }
        assert!(enclosure_decisions > 900);
        assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
    }

    /// When the only possible nonzero cross-product component resists proof, distinguish
    /// strict refusal from qualified parallelism.
    #[test]
    fn symbolic_support_parallelism_obeys_terminal_policy() {
        let left_value = Real::one();
        let right_value = Real::one() + terminally_unresolved_zero();
        let left = Plane::from_coefficients(Real::zero(), left_value, right_value, Real::zero());
        let right = Plane::from_coefficients(Real::zero(), Real::one(), Real::one(), Real::zero());

        let strict_context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let strict = DecisionContext::new(&strict_context);
        assert!(matches!(
            support_line_order_axis(&strict, &left, &right),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
        assert_eq!(strict.certainty(), crate::MeshCertainty::Certified);

        let approximate_context = MeshContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);
        let approximate = DecisionContext::new(&approximate_context);
        assert!(
            support_line_order_axis(&approximate, &left, &right)
                .unwrap()
                .is_none()
        );
        assert_eq!(
            approximate.certainty(),
            crate::MeshCertainty::Approximate512Consumed
        );
    }

    /// A proved nonzero y component must keep the axis selection certified under either
    /// policy.
    #[test]
    fn later_certified_support_component_avoids_terminal_approximation() {
        let first = Real::pi() + Real::e();
        let equivalent = Real::e() + Real::pi();
        let original = Plane::from_coefficients(Real::one(), first, equivalent, Real::zero());
        let unresolved = Plane::from_coefficients(
            Real::one(),
            Real::one(),
            Real::one() + terminally_unresolved_zero(),
            Real::zero(),
        );
        let right = Plane::from_coefficients(Real::zero(), Real::one(), Real::one(), Real::zero());

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            assert_eq!(
                super::probe_two_product_difference_strict(
                    &decisions,
                    &unresolved.normal.y,
                    &right.normal.z,
                    &unresolved.normal.z,
                    &right.normal.y
                ),
                Err(hyperlimit::PredicateRefinement {
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided,
                })
            );
            for left in [&original, &unresolved] {
                assert!(matches!(
                    support_line_order_axis(&decisions, left, &right),
                    Ok(Some(super::SupportLineAxis::Y))
                ));
            }
            assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
        }
    }

    /// Check empty, point and interval intersections in both operand orders and both
    /// policies for affine and ratio bounds.
    #[test]
    fn exact_closed_slice_intervals_cover_every_overlap_dimension_and_order() {
        /// Represent the indexed x coordinate directly or as a unit-denominator ratio with
        /// the same materialization.
        fn point<'point>(
            positions: &'point [Point3; 6],
            x: i64,
            ratio: bool,
        ) -> DeferredIntersectionPoint<'point> {
            let point = &positions[x as usize];
            DeferredIntersectionPoint {
                geometry: if ratio {
                    DeferredIntersectionGeometry::SegmentPlane {
                        ratio: DeferredSegmentPlaneRatio::Exact {
                            coordinate_numerator: Real::from(x),
                            denominator: Real::one(),
                            parameter_numerator: Real::zero(),
                            plane: unaligned_test_plane(),
                        },
                        enclosure: None,
                        start: point,
                        end: point,
                        crease: None,
                    }
                } else {
                    affine_deferred_geometry(point, super::SupportLineAxis::X)
                },
                identity: None,
                discovery_order: (false, x as usize),
            }
        }

        /// Map an optional closed interval to empty, singleton or two-bound storage.
        fn span<'point>(
            positions: &'point [Point3; 6],
            interval: Option<(i64, i64)>,
            ratio: bool,
        ) -> DeferredIntersectionSpan<'point> {
            match interval {
                None => DeferredIntersectionSpan::default(),
                Some((minimum, maximum)) if minimum == maximum => {
                    deferred_point_span(point(positions, minimum, ratio))
                }
                Some((minimum, maximum)) => deferred_segment_span(
                    point(positions, minimum, ratio),
                    point(positions, maximum, ratio),
                ),
            }
        }

        let cases = [
            (None, Some((0, 1)), None),
            (Some((0, 1)), Some((2, 3)), None),
            (Some((1, 1)), Some((1, 1)), Some((1, 1))),
            (Some((1, 1)), Some((0, 2)), Some((1, 1))),
            (Some((0, 1)), Some((1, 2)), Some((1, 1))),
            (Some((0, 3)), Some((1, 2)), Some((1, 2))),
            (Some((0, 3)), Some((2, 5)), Some((2, 3))),
            (Some((4, 4)), Some((0, 3)), None),
        ];
        let positions =
            std::array::from_fn(|x| Point3::new(Real::from(x as i64), Real::zero(), Real::zero()));

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            for &(left, right, expected) in &cases {
                for (left, right) in [(left, right), (right, left)] {
                    for (left_ratio, right_ratio) in
                        [(false, false), (false, true), (true, false), (true, true)]
                    {
                        let context = MeshContext::new(policy);
                        let decisions = DecisionContext::new(&context);
                        let actual = intersect_deferred_spans(
                            &decisions,
                            span(&positions, left, left_ratio),
                            span(&positions, right, right_ratio),
                        )
                        .unwrap();
                        let actual = match actual {
                            ConstructedPairwiseIntersection::Disjoint => None,
                            ConstructedPairwiseIntersection::NonCoplanarPoint(point) => {
                                Some((point.point.x.clone(), point.point.x))
                            }
                            ConstructedPairwiseIntersection::NonCoplanarSegment(segment) => {
                                Some((segment.v0.point.x, segment.v1.point.x))
                            }
                            _ => {
                                panic!(
                                    "closed support-line slices cannot produce a coplanar result"
                                )
                            }
                        };
                        assert_eq!(
                            actual,
                            expected.map(|(minimum, maximum)| {
                                (Real::from(minimum), Real::from(maximum))
                            }),
                            "left={left:?}, right={right:?}, policy={policy:?}",
                        );
                        assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
                    }
                }
            }
        }
    }

    /// When an eager ratio ties an affine vertex, use the earlier ratio and recover the
    /// exact midpoint.
    #[test]
    fn surviving_deferred_crossing_materializes_from_its_retained_ratio() {
        let start = Point3::origin();
        let end = Point3::new(Real::from(10), Real::zero(), Real::zero());
        let crossing = DeferredIntersectionPoint {
            geometry: DeferredIntersectionGeometry::SegmentPlane {
                ratio: DeferredSegmentPlaneRatio::Exact {
                    coordinate_numerator: Real::from(50),
                    denominator: Real::from(10),
                    parameter_numerator: Real::from(5),
                    plane: unaligned_test_plane(),
                },
                enclosure: None,
                start: &start,
                end: &end,
                crease: None,
            },
            identity: None,
            discovery_order: (false, 0),
        };
        let affine_point = Point3::new(Real::from(5), Real::zero(), Real::zero());
        let affine = DeferredIntersectionPoint {
            geometry: affine_deferred_geometry(&affine_point, super::SupportLineAxis::X),
            identity: None,
            discovery_order: (true, 0),
        };
        let decisions = crate::test_support::approximate_decisions();

        let result = intersect_deferred_spans(
            &decisions,
            deferred_point_span(crossing),
            deferred_point_span(affine),
        )
        .unwrap();
        let ConstructedPairwiseIntersection::NonCoplanarPoint(point) = result else {
            panic!("equal deferred endpoints must produce one materialized point");
        };
        assert_eq!(
            point.point,
            Point3::new(Real::from(5), Real::zero(), Real::zero())
        );
        assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
    }

    /// Check on-demand parameter reconstruction at x = 5 against an affine vertex under
    /// both policies.
    #[test]
    fn surviving_lazy_crossing_constructs_the_exact_ratio_on_demand() {
        let positive = Point3::new(Real::from(10), Real::zero(), Real::zero());
        let negative = Point3::origin();
        let plane =
            Plane::from_coefficients(Real::one(), Real::zero(), Real::zero(), Real::from(-5));
        let affine_point = Point3::new(Real::from(5), Real::zero(), Real::zero());

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let crossing = DeferredIntersectionPoint {
                geometry: DeferredIntersectionGeometry::SegmentPlane {
                    ratio: DeferredSegmentPlaneRatio::Lazy {
                        plane: &plane,
                        axis: super::SupportLineAxis::X,
                    },
                    enclosure: None,
                    start: &positive,
                    end: &negative,
                    crease: None,
                },
                identity: None,
                discovery_order: (false, 0),
            };
            let affine = DeferredIntersectionPoint {
                geometry: affine_deferred_geometry(&affine_point, super::SupportLineAxis::X),
                identity: None,
                discovery_order: (true, 0),
            };
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let result = intersect_deferred_spans(
                &decisions,
                deferred_point_span(crossing),
                deferred_point_span(affine),
            )
            .unwrap();
            let ConstructedPairwiseIntersection::NonCoplanarPoint(point) = result else {
                panic!("equal lazy and affine endpoints must produce one exact point");
            };
            assert_eq!(point.point, affine_point);
            assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
        }
    }

    /// The crease where the top `z = 3` meets the wall `x = sqrt(2) y`.
    fn crease_planes() -> [Plane; 2] {
        let root = Real::from(2).sqrt().unwrap();
        [
            Plane::from_coefficients(Real::zero(), Real::zero(), Real::one(), Real::from(-3)),
            Plane::from_coefficients(Real::one(), -root, Real::zero(), Real::zero()),
        ]
    }

    /// The plane `x + y + z = 3 + (sqrt(2) + 1) s`, which crosses the crease
    /// at `(sqrt(2) s, s, 3)`.
    fn crease_parameter_plane(parameter: Real) -> Plane {
        let root = Real::from(2).sqrt().unwrap();
        let offset = -(Real::from(3) + (root + Real::one()) * parameter);
        Plane::from_coefficients(Real::one(), Real::one(), Real::one(), offset)
    }

    /// Evaluate the authored crease at the specified y coordinate for exact point
    /// comparisons.
    fn crease_point(parameter: Real) -> Point3 {
        let root = Real::from(2).sqrt().unwrap();
        Point3::new(&root * &parameter, parameter, Real::from(3))
    }

    /// Two crease points after `generations` interpolations, each between
    /// the previous generation's points, as successive cuts build them.
    /// The fourth generation reverses the two parameter positions.
    fn derived_crease_endpoints(generations: usize) -> [Point3; 2] {
        let root = (Real::from(3).sqrt().unwrap() / Real::from(10)).unwrap();
        let [mut low, mut high] = [crease_point(Real::zero()), crease_point(Real::from(8))];
        for generation in 1..=generations {
            let step = Real::from(generation as i64);
            let [next_low, next_high] = [&step + &root, Real::from(8) - &step - &root].map(|s| {
                let plane = crease_parameter_plane(s);
                let (numerator, denominator) =
                    super::exact_segment_plane_parameter_ratio(&plane, &high, &low);
                super::intersect_segment_plane_from_ratio(&high, &low, &numerator, &denominator)
                    .unwrap()
            });
            [low, high] = [next_low, next_high];
        }
        [low, high]
    }

    /// Measure the deepest coordinate expression with the same traversal limit used by the
    /// crease selector.
    fn point_depth(point: &Point3) -> usize {
        super::construction_depth([&point.x, &point.y, &point.z])
    }

    /// Compare repeated interpolation to the authored crease point and the three-plane
    /// construction across four generations, including depth and certainty.
    #[test]
    fn crease_crossing_from_planes_equals_interpolation_without_its_history() {
        let [top, wall] = crease_planes();
        let cutting = crease_parameter_plane(Real::from(4));
        let expected = crease_point(Real::from(4));
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);
        let mut depths = Vec::new();
        for generations in 1..=4 {
            let [negative, positive] = derived_crease_endpoints(generations);
            let (numerator, denominator) =
                super::exact_segment_plane_parameter_ratio(&cutting, &positive, &negative);
            let interpolated = super::intersect_segment_plane_from_ratio(
                &positive,
                &negative,
                &numerator,
                &denominator,
            )
            .unwrap();
            let from_planes =
                super::crease_plane_crossing(&positive, &negative, &top, &wall, &cutting)
                    .expect("derived endpoints are deeper than the crease planes");
            // Both constructions are the same exact point.
            for point in [&interpolated, &from_planes] {
                for (value, exact) in [
                    (&point.x, &expected.x),
                    (&point.y, &expected.y),
                    (&point.z, &expected.z),
                ] {
                    assert_eq!(
                        crate::geometry::compare_real_decision(&decisions, value, exact).unwrap(),
                        std::cmp::Ordering::Equal,
                        "generation {generations}"
                    );
                }
            }
            // The top is an exact axis plane, so the crossing keeps z = 3.
            assert_eq!(from_planes.z, Real::from(3));
            depths.push((point_depth(&interpolated), point_depth(&from_planes)));
        }
        assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
        // Interpolation deepens with the endpoints' history; the planes do not.
        assert!(
            depths.windows(2).all(|pair| pair[0].0 < pair[1].0),
            "{depths:?}"
        );
        assert!(
            depths.iter().all(|&(_, planes)| planes == depths[0].1),
            "{depths:?}"
        );
        assert!(depths[0].1 < depths[0].0, "{depths:?}");
    }

    /// Decline the three-plane shortcut for shallow endpoints and when the determinant
    /// cannot be used as a divisor.
    #[test]
    fn crease_crossing_from_planes_is_used_only_where_it_is_shallower() {
        let [top, wall] = crease_planes();
        let cutting = crease_parameter_plane(Real::from(4));
        // Source vertices as shallow as the planes interpolate as before,
        // and so do exact rational endpoints.
        let [negative, positive] = derived_crease_endpoints(0);
        assert!(
            super::crease_plane_crossing(&positive, &negative, &top, &wall, &cutting).is_none()
        );
        let rational =
            [Real::zero(), Real::from(4)].map(|y| Point3::new(y, Real::one(), Real::zero()));
        assert!(
            super::crease_plane_crossing(&rational[1], &rational[0], &top, &wall, &cutting)
                .is_none()
        );
        // A determinant that no proof decides leaves the crossing to
        // interpolation instead of failing. The cutting normal (0, e, 1)
        // makes the determinant exactly e, a zero that strict policy and
        // hyperreal division cannot decide.
        let undecided = Plane::from_coefficients(
            Real::zero(),
            terminally_unresolved_zero(),
            Real::one(),
            Real::from(-3),
        );
        let [negative, positive] = derived_crease_endpoints(2);
        assert!(
            super::crease_plane_crossing(&positive, &negative, &top, &wall, &undecided).is_none()
        );
    }

    /// Check the materialized point against the compacted three-plane result, exact
    /// interpolation and the expression depth bound.
    #[test]
    fn surviving_crease_crossing_materializes_from_its_planes() {
        let [top, wall] = crease_planes();
        let cutting = crease_parameter_plane(Real::from(4));
        let [negative, positive] = derived_crease_endpoints(3);
        let crossing = |crease| DeferredIntersectionPoint {
            geometry: DeferredIntersectionGeometry::SegmentPlane {
                ratio: DeferredSegmentPlaneRatio::Lazy {
                    plane: &cutting,
                    axis: super::SupportLineAxis::X,
                },
                enclosure: None,
                start: &positive,
                end: &negative,
                crease,
            },
            identity: None,
            discovery_order: (false, 0),
        };
        let materialize = |point: &DeferredIntersectionPoint<'_>| {
            super::materialize_deferred_point(super::DeferredIntersectionEndpoint {
                source: point,
                identity: None,
            })
            .unwrap()
            .point
        };
        let from_planes = materialize(&crossing(Some([&top, &wall])));
        let interpolated = materialize(&crossing(None));
        // Materialization builds the crossing from the planes, then stores
        // its coordinates as their exact normal forms.
        let built = super::crease_plane_crossing(&positive, &negative, &top, &wall, &cutting)
            .expect("proper crease crossing");
        let mut expected = built.clone();
        crate::geometry::compact_derived_coordinates(&mut expected, &positive, &negative);
        assert_eq!(from_planes, expected);
        let (numerator, denominator) =
            super::exact_segment_plane_parameter_ratio(&cutting, &positive, &negative);
        let raw_interpolation = super::intersect_segment_plane_from_ratio(
            &positive,
            &negative,
            &numerator,
            &denominator,
        )
        .unwrap();
        assert!(point_depth(&built) < point_depth(&raw_interpolation));
        // Both routes reach the same point, and compaction leaves it no
        // deeper than the planes built it.
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        assert!(
            crate::predicate::points_equal(
                &DecisionContext::new(&context),
                &from_planes,
                &interpolated
            )
            .unwrap()
        );
        assert!(point_depth(&from_planes) <= point_depth(&built));
    }

    /// The point a Boolean materializes where the segment from `positive` to
    /// `negative` crosses `cutting`, with the crease planes if any.
    fn materialized_crossing(
        cutting: &Plane,
        positive: &Point3,
        negative: &Point3,
        crease: Option<[&Plane; 2]>,
    ) -> Point3 {
        let point = DeferredIntersectionPoint {
            geometry: DeferredIntersectionGeometry::SegmentPlane {
                ratio: DeferredSegmentPlaneRatio::Lazy {
                    plane: cutting,
                    axis: super::SupportLineAxis::X,
                },
                enclosure: None,
                start: positive,
                end: negative,
                crease,
            },
            identity: None,
            discovery_order: (false, 0),
        };
        super::materialize_deferred_point(super::DeferredIntersectionEndpoint {
            source: &point,
            identity: None,
        })
        .unwrap()
        .point
    }

    /// A nested radical expression to exceed the fixture’s crease-plane depth.
    fn deep_positive() -> Real {
        let root = |value: i64| Real::from(value).sqrt().unwrap();
        ((root(2) + root(3)) * root(5) + root(7)) * root(11) + root(13)
    }

    /// A tiny opaque determinant blocks direct division even though both endpoint sides
    /// can be certified. Interpolation must retain the crease coordinates and the bounded
    /// x residual.
    #[test]
    fn crease_crossing_with_an_undecided_cramer_division_interpolates() {
        // The crease y = 0, z = 1 of two axis planes, cut by a plane through
        // (1/3, 0, 1) whose normal (e, 1, 1) is nearly perpendicular to it.
        // Here e = 2^-2200 + u, where u is a zero that no proof decides, so
        // e has no structural nonzero fact. The three normals are
        // independent, but their determinant -e is too small for division
        // to decide. Endpoints 2^1800 away along the crease are about
        // e 2^1800 from the cutting plane on opposite sides, which strict
        // refinement decides, so the crossing is proper and interpolation
        // builds it.
        let tiny = (0..55).fold(Real::one(), |tiny, _| {
            (tiny / Real::from(1_i64 << 40)).unwrap()
        });
        let e = &tiny + &terminally_unresolved_zero();
        let third = (Real::one() / Real::from(3)).unwrap();
        let top = Plane::from_coefficients(Real::zero(), Real::zero(), Real::one(), -Real::one());
        let wall = Plane::from_coefficients(Real::zero(), Real::one(), Real::zero(), Real::zero());
        let cutting = Plane::from_coefficients(
            e.clone(),
            Real::one(),
            Real::one(),
            -(Real::one() + &third * &e),
        );
        let far = (0..45).fold(deep_positive(), |far, _| far * Real::from(1_i64 << 40));
        let [positive, negative] =
            [far.clone(), -far].map(|x| Point3::new(x, Real::zero(), Real::one()));
        assert!(
            point_depth(&positive)
                > super::construction_depth(
                    super::plane_coefficients(&top)
                        .into_iter()
                        .chain(super::plane_coefficients(&wall))
                )
        );
        // Before any refinement of e, Cramer's division does not decide, and
        // the planes leave the crossing to interpolation.
        let homogeneous = hyperlattice::intersect_three_planes(&top, &wall, &cutting);
        assert!((&homogeneous.x / &homogeneous.w).is_err());
        assert_eq!(
            super::crease_plane_crossing(&positive, &negative, &top, &wall, &cutting),
            None
        );

        let point = materialized_crossing(&cutting, &positive, &negative, Some([&top, &wall]));
        assert_eq!(
            point,
            materialized_crossing(&cutting, &positive, &negative, None)
        );
        // The crease's own coordinates stay exact. The crossing's x equals
        // 1/3 exactly, by a proof that needs u = 0, so check it to 2^-600.
        assert_eq!([&point.y, &point.z], [&Real::zero(), &Real::one()]);
        let [lower, upper] = (&point.x - &third)
            .certified_rational_interval(-640)
            .unwrap();
        let bound = (0..15)
            .fold(Real::one(), |bound, _| {
                (bound / Real::from(1_i64 << 40)).unwrap()
            })
            .exact_rational()
            .unwrap();
        assert!(-bound.clone() < lower && upper < bound);
        // Strict policy decides the sides of the endpoints, so the crossing
        // is proper.
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);
        let side = |point: &Point3| {
            crate::geometry::compare_real_decision(
                &decisions,
                &cutting.expression_at_point(point),
                &Real::zero(),
            )
            .unwrap()
        };
        assert_eq!(side(&positive), std::cmp::Ordering::Greater);
        assert_eq!(side(&negative), std::cmp::Ordering::Less);
        assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
    }

    /// Both crossing routes must preserve the shared radical y coordinate and constant z
    /// coordinate.
    #[test]
    fn crease_crossing_keeps_a_shared_symbolic_coordinate() {
        // The supports z - a y + a t = 0 and z - b y + b t = 0, with a, b and
        // t the square roots of 2, 3 and 5, meet in the line y = t, z = 0.
        // Endpoints (-h, t, 0) and (h, t, 0) store t as one expression; the
        // crossing with x = 0 is (0, t, 0) and keeps that expression, both
        // from the planes and by interpolation. Without it, Cramer's rule
        // gives y as (b - a) t / (b - a), equal to t only by a proof.
        let root = |value: i64| Real::from(value).sqrt().unwrap();
        let [a, b, t] = [root(2), root(3), root(5)];
        let support =
            |slope: &Real| Plane::from_coefficients(Real::zero(), -slope, Real::one(), slope * &t);
        let [first, second] = [support(&a), support(&b)];
        let cutting =
            Plane::from_coefficients(Real::one(), Real::zero(), Real::zero(), Real::zero());
        let h = deep_positive();
        let [positive, negative] = [h.clone(), -h].map(|x| Point3::new(x, t.clone(), Real::zero()));
        assert!(
            point_depth(&positive)
                > super::construction_depth(
                    super::plane_coefficients(&first)
                        .into_iter()
                        .chain(super::plane_coefficients(&second))
                )
        );
        let from_planes =
            super::crease_plane_crossing(&positive, &negative, &first, &second, &cutting)
                .expect("the endpoints are deeper than the supports");
        assert_eq!(from_planes.y, t);
        assert_eq!(from_planes.z, Real::zero());
        let materialized =
            materialized_crossing(&cutting, &positive, &negative, Some([&first, &second]));
        let interpolated = materialized_crossing(&cutting, &positive, &negative, None);
        for point in [&materialized, &interpolated] {
            assert_eq!(point, &Point3::new(Real::zero(), t.clone(), Real::zero()));
        }
        assert_eq!(materialized, from_planes);
    }

    /// Construct a test hull from the eight corners of the given integer bounds using the
    /// shared approximate-policy helper.
    fn integer_box(min: [i64; 3], max: [i64; 3]) -> crate::TriangleMesh {
        let corners = (0..8)
            .map(|corner: usize| {
                let pick = |axis: usize| {
                    Real::from(if corner >> axis & 1 == 1 {
                        max[axis]
                    } else {
                        min[axis]
                    })
                };
                Point3::new(pick(0), pick(1), pick(2))
            })
            .collect::<Vec<_>>();
        crate::test_support::approximate_convex_hull(&corners).unwrap()
    }

    /// The pairwise graph built by the plain canonical traversal, without
    /// exclusion groups, and the same pairwise tests.
    fn ungrouped_pairwise_graph(
        decisions: &DecisionContext,
        polygons: &[crate::polygon::ConvexPolygon],
        certified_embedded_inputs: &[bool],
    ) -> super::PairwiseIntersectionGraph {
        let bvh = ExactBvh::build_for_query_hierarchy_decision(decisions, polygons).unwrap();
        let mut graph = PairwiseIntersectionGraphBuilder::new(polygons.len()).unwrap();
        let vertices = PolygonVertexArena::build(decisions, polygons).unwrap();
        let mut scratch = PairwiseIntersectionScratch::default();
        let mut failure = None;
        bvh.hierarchy
            .intersect_self_candidates_excluding_decision(decisions, None, |first, second| {
                if failure.is_none() {
                    failure = super::append_pairwise_intersection(
                        decisions,
                        polygons,
                        &vertices,
                        certified_embedded_inputs,
                        &mut graph,
                        &mut scratch,
                        first,
                        second,
                    )
                    .err();
                }
            })
            .unwrap();
        assert!(failure.is_none(), "{failure:?}");
        graph.finish().unwrap()
    }

    /// Compare complete graphs for a drilled block with and without embedded-input
    /// exclusions, including a missing or mismatched source identity.
    #[test]
    fn embedded_input_groups_publish_the_ungrouped_pairwise_graph() {
        // A drilled block is a certified embedded input. Excluding pairs of
        // its own triangles from the broad phase, and taking their radial
        // separations from edge adjacency, must give the graph that the
        // plain traversal gives with the same pairwise tests. A triangle
        // without its source identity, or with another mesh's, leaves its
        // whole mesh to the plain traversal.
        let strict = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let drilled = crate::boolean(
            &strict,
            &[
                integer_box([0, 0, 0], [8, 8, 4]).as_ref(),
                integer_box([3, 2, -1], [5, 6, 5]).as_ref(),
            ],
            crate::BooleanProgram::Operation(crate::BooleanOp::Difference),
        )
        .unwrap()
        .into_value()
        .into_triangle_meshes()
        .unwrap()
        .pop()
        .unwrap();
        assert!(drilled.is_certified_embedded_complex());
        let cutter = integer_box([2, -1, 1], [6, 9, 3]);
        let decisions = DecisionContext::new(&strict);
        let group = |polygons: &[crate::polygon::ConvexPolygon], certified: &[bool]| {
            let mut graph = PairwiseIntersectionGraphBuilder::new(polygons.len()).unwrap();
            super::embedded_input_exclusion_groups(polygons, certified, &mut graph).unwrap()
        };
        let none = crate::bvh::NO_EXCLUSION_GROUP;
        // The drilled block with a plain cutter, and the drilled block as
        // both operands.
        for meshes in [
            [drilled.as_ref(), cutter.as_ref()],
            [drilled.as_ref(), drilled.as_ref()],
        ] {
            let soup = crate::mesh::build_polygon_soup_internal(&decisions, &meshes).unwrap();
            let certified = soup.certified_embedded_inputs.clone();
            let both = certified == [true, true];
            assert_eq!(certified, [true, both]);
            let polygons = soup.polygons;
            let groups = group(&polygons, &certified).unwrap();
            for (polygon, &group) in polygons.iter().zip(&groups) {
                let expected = match polygon.mesh_index {
                    0 => 0,
                    _ if both => 1,
                    _ => none,
                };
                assert_eq!(group, expected);
            }
            let first = polygons.iter().position(|p| p.mesh_index == 0).unwrap();
            let mut missing = polygons.clone();
            missing[first].known_identities = None;
            let mut mismatched = polygons.clone();
            let Some(crate::polygon::RetainedIdentityCycles::SourceTriangle { mesh, .. }) =
                &mut mismatched[first].known_identities
            else {
                panic!("source triangles keep their identities");
            };
            *mesh = 9;
            for (name, polygons) in [
                ("complete", &polygons),
                ("missing", &missing),
                ("mismatched", &mismatched),
            ] {
                if name != "complete" {
                    let groups = group(polygons, &certified).unwrap();
                    assert!(
                        polygons
                            .iter()
                            .zip(&groups)
                            .all(|(polygon, &group)| polygon.mesh_index != 0 || group == none),
                        "{name}"
                    );
                }
                let bvh =
                    ExactBvh::build_for_query_hierarchy_decision(&decisions, polygons).unwrap();
                assert_eq!(
                    pairwise_intersections_by_polygon_from_bvh(
                        &decisions,
                        polygons,
                        &certified,
                        &bvh.hierarchy
                    )
                    .unwrap(),
                    ungrouped_pairwise_graph(&decisions, polygons, &certified),
                    "{name}, both operands retained: {both}"
                );
            }
        }
        assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
    }

    /// At a four-sheet edge, check retained radial facts against every reversed source
    /// edge and the pairs found after rebuilding without certificates.
    #[test]
    fn retained_radial_separations_include_the_full_self_test_on_non_manifold_edges() {
        // Two boxes that share the edge x = y = 2 form a union whose edge
        // there has four triangles. The retained output records radial
        // separation for exactly the triangle pairs that traverse a shared
        // edge in opposite directions, at that edge too; the full self test
        // of the same rows, rebuilt, proves no other pair separated.
        let strict = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let union = crate::boolean(
            &strict,
            &[
                integer_box([0, 0, 0], [2, 2, 2]).as_ref(),
                integer_box([2, 2, 0], [4, 4, 2]).as_ref(),
            ],
            crate::BooleanProgram::Operation(crate::BooleanOp::Union),
        )
        .unwrap()
        .into_value()
        .into_triangle_meshes()
        .unwrap()
        .pop()
        .unwrap();
        assert!(union.is_certified_embedded_complex());
        let rebuilt = crate::TriangleMesh::new(union.positions.to_vec(), union.triangles.to_vec());
        let mut reversed_edge_pairs = Vec::new();
        let mut four_sheet_edge = false;
        for (index, left) in union.triangles.iter().enumerate() {
            let edges = |triangle: &crate::Triangle| {
                let [a, b, c] = triangle.indices();
                [[a, b], [b, c], [c, a]]
            };
            for [from, to] in edges(left) {
                let sheets = union
                    .triangles
                    .iter()
                    .filter(|triangle| {
                        edges(triangle)
                            .iter()
                            .any(|&edge| edge == [from, to] || edge == [to, from])
                    })
                    .count();
                four_sheet_edge |= sheets == 4;
            }
            for (other, right) in union.triangles.iter().enumerate().skip(index + 1) {
                if edges(left)
                    .iter()
                    .any(|&[from, to]| edges(right).contains(&[to, from]))
                {
                    let face = |index: usize| u32::try_from(index).unwrap();
                    reversed_edge_pairs
                        .push(source_face_pair_key(face(index), face(other)).unwrap());
                }
            }
        }
        assert!(four_sheet_edge);
        reversed_edge_pairs.sort_unstable();
        let decisions = DecisionContext::new(&strict);
        let radial = |mesh: &crate::TriangleMesh| {
            let soup =
                crate::mesh::build_polygon_soup_internal(&decisions, &[mesh.as_ref()]).unwrap();
            let bvh =
                ExactBvh::build_for_query_hierarchy_decision(&decisions, &soup.polygons).unwrap();
            let graph = pairwise_intersections_by_polygon_from_bvh(
                &decisions,
                &soup.polygons,
                &soup.certified_embedded_inputs,
                &bvh.hierarchy,
            )
            .unwrap();
            (
                soup.certified_embedded_inputs,
                graph.radially_separated_face_pair_keys.to_vec(),
            )
        };
        let (certified, retained) = radial(&union);
        assert_eq!(certified, [true]);
        assert_eq!(retained, reversed_edge_pairs);
        let (certified, full) = radial(&rebuilt);
        assert_eq!(certified, [false]);
        assert!(full.iter().all(|key| retained.binary_search(key).is_ok()));
        assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
    }

    /// Equal singleton slices must choose the lesser source recipe in either insertion
    /// order.
    #[test]
    fn equal_slice_endpoints_choose_the_canonical_construction_identity() {
        let identity = |vertex| ConstructionVertexIdentity::Source { mesh: 0, vertex };
        let origin = Point3::origin();
        let point = |vertex| DeferredIntersectionPoint {
            geometry: affine_deferred_geometry(&origin, super::SupportLineAxis::X),
            identity: Some(identity(vertex)),
            discovery_order: (false, 0),
        };
        let decisions = crate::test_support::approximate_decisions();

        for (left, right) in [(9, 2), (2, 9)] {
            let result = intersect_deferred_spans(
                &decisions,
                deferred_point_span(point(left)),
                deferred_point_span(point(right)),
            )
            .unwrap();
            let ConstructedPairwiseIntersection::NonCoplanarPoint(result) = result else {
                panic!("equal point slices must intersect in one point");
            };
            assert_eq!(result.identity, Some(identity(2)));
        }
        assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
    }

    /// Unlike the synthetic ratio keys, these are proper crossings of
    /// y = 0 or z = 0 landing on the x axis. Check the actual selected
    /// position after terminal equality for every storage combination.
    #[test]
    fn symbolic_crossing_equality_retains_the_first_position() {
        let axis = super::SupportLineAxis::X;
        let left_plane =
            Plane::from_coefficients(Real::zero(), Real::zero(), Real::one(), Real::zero());
        let right_plane =
            Plane::from_coefficients(Real::zero(), Real::one(), Real::zero(), Real::zero());
        let left = Point3::new(Real::one(), Real::zero(), Real::zero());
        let right = Point3::new(
            Real::one() + terminally_unresolved_zero(),
            Real::zero(),
            Real::zero(),
        );
        let left_edge = [1, -1].map(|z| Point3::new(left.x.clone(), Real::zero(), Real::from(z)));
        let right_edge = [1, -1].map(|y| Point3::new(right.x.clone(), Real::from(y), Real::zero()));
        let point = |reverse, ratio| {
            let (affine, [start, end], plane) = if reverse {
                (&right, &right_edge, &right_plane)
            } else {
                (&left, &left_edge, &left_plane)
            };
            deferred_point_span(DeferredIntersectionPoint {
                geometry: if ratio {
                    let (coordinate_numerator, denominator) =
                        super::exact_segment_plane_coordinate_ratio(plane, start, end, axis);
                    DeferredIntersectionGeometry::SegmentPlane {
                        ratio: DeferredSegmentPlaneRatio::Exact {
                            coordinate_numerator,
                            denominator,
                            parameter_numerator: Real::one(),
                            plane,
                        },
                        enclosure: None,
                        start,
                        end,
                        crease: None,
                    }
                } else {
                    affine_deferred_geometry(affine, axis)
                },
                identity: None,
                discovery_order: (reverse, 0),
            })
        };
        for left_ratio in [false, true] {
            for right_ratio in [false, true] {
                let intersect = |decisions: &DecisionContext| {
                    intersect_deferred_spans(
                        decisions,
                        point(false, left_ratio),
                        point(true, right_ratio),
                    )
                };
                let strict =
                    DecisionContext::new(&MeshContext::new(hyperlimit::PredicatePolicy::STRICT));
                assert!(matches!(
                    intersect(&strict),
                    Err(HypermeshError::PredicateUndecided { .. })
                ));
                assert_eq!(strict.certainty(), crate::MeshCertainty::Certified);
                let approximate = crate::test_support::approximate_decisions();
                let ConstructedPairwiseIntersection::NonCoplanarPoint(contact) =
                    intersect(&approximate).unwrap()
                else {
                    panic!("expected a single point")
                };
                assert_eq!(contact.point, left);
                assert_eq!(
                    approximate.certainty(),
                    crate::MeshCertainty::Approximate512Consumed
                );
            }
        }
    }

    /// Probe strict refusal and qualified point classification for synthetic affine and
    /// ratio keys. The ratio payloads use placeholder endpoints, so this test checks only
    /// the decision and receipt.
    #[test]
    fn symbolic_slice_endpoint_equality_obeys_terminal_policy() {
        /// Build a synthetic singleton for ordering. The ratio’s key comes from the affine
        /// position while its materialization uses the origin.
        fn point<'point>(
            origin: &'point Point3,
            affine: &'point Point3,
            ratio: bool,
        ) -> DeferredIntersectionSpan<'point> {
            deferred_point_span(DeferredIntersectionPoint {
                geometry: if ratio {
                    DeferredIntersectionGeometry::SegmentPlane {
                        ratio: DeferredSegmentPlaneRatio::Exact {
                            coordinate_numerator: affine.x.clone(),
                            denominator: Real::one(),
                            parameter_numerator: Real::zero(),
                            plane: unaligned_test_plane(),
                        },
                        enclosure: None,
                        start: origin,
                        end: origin,
                        crease: None,
                    }
                } else {
                    affine_deferred_geometry(affine, super::SupportLineAxis::X)
                },
                identity: None,
                discovery_order: (false, 0),
            })
        }

        let origin = Point3::origin();
        for (left_ratio, right_ratio) in
            [(false, false), (false, true), (true, false), (true, true)]
        {
            let left = Point3::new(Real::one(), Real::zero(), Real::zero());
            let right = Point3::new(
                Real::one() + terminally_unresolved_zero(),
                Real::zero(),
                Real::zero(),
            );
            let strict_context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
            let strict = DecisionContext::new(&strict_context);
            assert!(matches!(
                intersect_deferred_spans(
                    &strict,
                    point(&origin, &left, left_ratio),
                    point(&origin, &right, right_ratio),
                ),
                Err(HypermeshError::PredicateUndecided { .. })
            ));
            assert_eq!(strict.certainty(), crate::MeshCertainty::Certified);

            let approximate_context =
                MeshContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);
            let approximate = DecisionContext::new(&approximate_context);
            assert!(matches!(
                intersect_deferred_spans(
                    &approximate,
                    point(&origin, &left, left_ratio),
                    point(&origin, &right, right_ratio),
                )
                .unwrap(),
                ConstructedPairwiseIntersection::NonCoplanarPoint(_)
            ));
            assert_eq!(
                approximate.certainty(),
                crate::MeshCertainty::Approximate512Consumed
            );
        }
    }

    /// Check contiguous retained, empty and reconstructed cycles, invalid ranges and
    /// mismatched hierarchy size.
    #[test]
    fn polygon_vertex_arena_flattens_known_empty_and_constructed_rows() {
        let decisions = crate::test_support::approximate_decisions();
        let first = crate::test_support::approximate_convex_triangle(
            &Point3::origin(),
            &Point3::new(Real::one(), Real::zero(), Real::zero()),
            &Point3::new(Real::zero(), Real::one(), Real::zero()),
            0,
            0,
        );
        let mut constructed = crate::test_support::approximate_convex_triangle(
            &Point3::new(Real::zero(), Real::zero(), Real::one()),
            &Point3::new(Real::one(), Real::zero(), Real::one()),
            &Point3::new(Real::zero(), Real::one(), Real::one()),
            1,
            1,
        );
        constructed.clear_known_vertices();
        let expected_constructed = constructed.vertices_decision(&decisions).unwrap();

        let arena = PolygonVertexArena::build(
            &decisions,
            &[
                first.clone(),
                crate::polygon::ConvexPolygon::empty(),
                constructed,
            ],
        )
        .unwrap();

        assert_eq!(arena.offsets, [0, 3, 3, 6]);
        assert_eq!(
            arena.row(0).unwrap(),
            first.vertices_decision(&decisions).unwrap()
        );
        assert!(arena.row(1).unwrap().is_empty());
        assert!(arena.row(2).unwrap().iter().zip(expected_constructed).all(
            |(actual, expected)| {
                crate::predicate::points_equal(&decisions, actual, &expected).unwrap()
            }
        ));
        for missing in [3, usize::MAX] {
            assert_eq!(
                arena.row(missing),
                Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "polygon vertex row is missing",
                })
            );
        }
        assert_eq!(arena.offsets.len() * size_of::<u32>(), 16);
        assert!(arena.offsets.len() * size_of::<u32>() < 3 * size_of::<Vec<Point3>>());

        let invalid = PolygonVertexArena {
            offsets: vec![0, 2],
            points: vec![Point3::origin()],
        };
        assert_eq!(
            invalid.row(0),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "polygon vertex range exceeds its arena",
            })
        );

        let bvh = ExactBvh::build_decision(&decisions, &[first]).unwrap();
        assert_eq!(
            pairwise_intersections_by_polygon_from_bvh(&decisions, &[], &[], &bvh).unwrap_err(),
            HypermeshError::SurfaceArrangementFailed {
                reason: "intersection hierarchy and source-face counts differ",
            }
        );
    }

    /// Reuse one buffer set for overlap then separation. Poisoned points and earlier edge
    /// predicates must not carry across.
    #[test]
    fn pairwise_scratch_resets_coplanar_facts_and_schedules() {
        let decisions = crate::test_support::approximate_decisions();
        let triangle = crate::test_support::approximate_convex_triangle(
            &Point3::origin(),
            &Point3::new(Real::from(4), Real::zero(), Real::zero()),
            &Point3::new(Real::zero(), Real::from(4), Real::zero()),
            0,
            0,
        );
        let disjoint = crate::test_support::approximate_convex_triangle(
            &Point3::new(Real::from(8), Real::zero(), Real::zero()),
            &Point3::new(Real::from(9), Real::zero(), Real::zero()),
            &Point3::new(Real::from(8), Real::one(), Real::zero()),
            1,
            0,
        );
        let triangle_vertices = triangle.vertices_decision(&decisions).unwrap();
        let disjoint_vertices = disjoint.vertices_decision(&decisions).unwrap();
        let poison = Point3::new(Real::pi(), Real::e(), Real::one());
        let mut scratch = PairwiseIntersectionScratch::default();
        scratch.coplanar_points.push(DeferredCoplanarPoint {
            point: &poison,
            identity: None,
        });

        assert!(matches!(
            intersect_polygons_with_vertices_constructed(
                &decisions,
                &triangle,
                &triangle_vertices,
                None,
                &triangle,
                &triangle_vertices,
                None,
                false,
                &mut scratch,
            )
            .unwrap(),
            ConstructedPairwiseIntersection::CoplanarOverlap
        ));
        assert!(scratch.coplanar_points.is_empty());
        assert!(scratch.coplanar_classifications.iter().any(Option::is_some));
        assert!(scratch.coplanar_queries.iter().any(Option::is_some));
        assert_eq!(scratch.coplanar_plane_predicates.len(), 6);
        assert!(
            scratch
                .coplanar_plane_predicates
                .iter()
                .all(Option::is_some)
        );

        assert!(matches!(
            intersect_polygons_with_vertices_constructed(
                &decisions,
                &triangle,
                &triangle_vertices,
                None,
                &disjoint,
                &disjoint_vertices,
                None,
                false,
                &mut scratch,
            )
            .unwrap(),
            ConstructedPairwiseIntersection::Disjoint
        ));
        assert!(scratch.coplanar_points.is_empty());
        assert_eq!(scratch.coplanar_plane_predicates.len(), 6);
        assert!(
            scratch.coplanar_plane_predicates[..3]
                .iter()
                .any(Option::is_some)
        );
        assert!(
            scratch
                .coplanar_plane_predicates
                .iter()
                .any(Option::is_none)
        );
        assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
    }

    /// A direct retained vertex match must survive a cached outside sign after an
    /// approximate decision.
    #[test]
    fn approximate_cached_exclusion_does_not_override_retained_vertex_identity() {
        let decisions = crate::test_support::approximate_decisions();
        decisions.absorb(crate::MeshCertainty::Approximate512Consumed);
        let triangle = crate::test_support::approximate_convex_triangle(
            &Point3::origin(),
            &Point3::new(Real::from(4), Real::zero(), Real::zero()),
            &Point3::new(Real::zero(), Real::from(4), Real::zero()),
            0,
            0,
        );
        let point = triangle.vertices_decision(&decisions).unwrap()[0].clone();
        let vertices = [point];
        let edges = triangle.edge_planes();
        let mut values = vec![None; edges.len()];
        values[0] = Some(Classification::Positive);
        let mut queries = vec![None];
        let mut plane_predicates = vec![None; edges.len()];
        let mut matrix = CoplanarClassificationMatrix {
            decisions: &decisions,
            container: &triangle,
            vertex_owner: &triangle,
            edges,
            vertices: &vertices,
            values: &mut values,
            queries: &mut queries,
            plane_predicates: &mut plane_predicates,
        };

        assert!(matrix.vertex_is_contained(0).unwrap());
        assert_eq!(
            decisions.certainty(),
            crate::MeshCertainty::Approximate512Consumed
        );
    }

    /// Keep the first borrowed position, smallest source index and scratch capacity when
    /// merging coincident vertices.
    #[test]
    fn deferred_coplanar_point_deduplication_retains_capacity_and_canonical_recipe() {
        let decisions = crate::test_support::approximate_decisions();
        let identity = |vertex| ConstructionVertexIdentity::Source { mesh: 0, vertex };
        let point = |point, identity_vertex| DeferredCoplanarPoint {
            point,
            identity: Some(identity(identity_vertex)),
        };
        let left_vertices = [
            Point3::new(Real::zero(), Real::zero(), Real::zero()),
            Point3::new(Real::one(), Real::zero(), Real::zero()),
        ];
        let right_vertices = [Point3::new(Real::zero(), Real::zero(), Real::zero())];
        let mut points = Vec::with_capacity(8);
        points.extend([
            point(&left_vertices[0], 9),
            point(&left_vertices[1], 4),
            point(&right_vertices[0], 2),
        ]);
        let capacity = points.capacity();

        dedup_deferred_coplanar_points(&decisions, &mut points).unwrap();

        assert_eq!(points.len(), 2);
        assert_eq!(points.capacity(), capacity);
        assert!(core::ptr::eq(points[0].point, &left_vertices[0]));
        assert_eq!(points[0].identity, Some(identity(2)));
        assert_eq!(points[1].identity, Some(identity(4)));
        assert!(
            core::mem::size_of::<DeferredCoplanarPoint>()
                < core::mem::size_of::<ConstructedIntersectionPoint>()
        );
        assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
    }

    /// Interleaved owners must retain their individual discovery order and leave missing
    /// rows empty.
    #[test]
    fn compact_graph_preserves_stream_order_without_per_face_vectors() {
        let mut graph = PairwiseIntersectionGraphBuilder::new(4).unwrap();
        graph.append_coplanar_overlap(2, 0).unwrap();
        graph.append_coplanar_overlap(0, 2).unwrap();
        graph.append_coplanar_overlap(2, 1).unwrap();
        let graph = graph.finish().unwrap();

        assert_eq!(graph.len(), 4);
        assert_eq!(graph.events.len(), 3);
        assert_eq!(&*graph.offsets, &[0, 1, 1, 3, 3]);
        assert_eq!(graph.event_ids(1).unwrap().len(), 0);
        assert_eq!(graph.event_ids(3).unwrap().len(), 0);
        assert_eq!(
            graph
                .event_ids(2)
                .unwrap()
                .map(|event| match event.unwrap() {
                    PairwiseIntersectionEventIds::CoplanarOverlap { other_polygon } => {
                        other_polygon
                    }
                    _ => unreachable!(),
                })
                .collect::<Vec<_>>(),
            vec![0, 1]
        );
    }

    /// Pin the offset storage for 64 empty faces and compare the inline event and row
    /// representations.
    #[test]
    fn empty_face_index_uses_one_u32_offset_per_face_and_a_terminal() {
        let graph = PairwiseIntersectionGraphBuilder::new(64)
            .unwrap()
            .finish()
            .unwrap();
        assert_eq!(graph.offsets.len() * size_of::<u32>(), 260);
        assert!(graph.events.is_empty());
        assert!(65 * size_of::<u32>() < 64 * size_of::<Vec<PairwiseIntersection>>());
        assert!(size_of::<PairwiseIntersectionEvent>() < size_of::<PairwiseIntersection>());
    }

    /// Both face rows refer to one two-index segment with reciprocal neighbor IDs.
    #[test]
    fn symmetric_segment_events_share_one_segment_and_endpoint_record() {
        let mut graph = PairwiseIntersectionGraphBuilder::new(2).unwrap();
        graph
            .append_non_coplanar_segment_pair(
                0,
                1,
                Point3::origin(),
                Point3::new(Real::one(), Real::zero(), Real::zero()),
            )
            .unwrap();
        let graph = graph.finish().unwrap();

        assert_eq!(graph.points.len(), 2);
        assert_eq!(graph.segments.len(), 1);
        assert_eq!(size_of::<super::PairwiseIntersectionSegment>(), 8);
        assert_eq!(graph.events.len(), 2);
        assert!(matches!(
            graph.event_ids(0).unwrap().next(),
            Some(Ok(PairwiseIntersectionEventIds::NonCoplanarSegment {
                other_polygon: 1,
                ..
            }))
        ));
        assert!(matches!(
            graph.event_ids(1).unwrap().next(),
            Some(Ok(PairwiseIntersectionEventIds::NonCoplanarSegment {
                other_polygon: 0,
                ..
            }))
        ));
    }

    /// Check the layout and decode contacts of all five kinds from one six-face graph.
    #[test]
    fn compact_graph_retains_every_pairwise_intersection_dimension() {
        let p2 = |x, y| Point3::new(Real::from(x), Real::from(y), Real::zero());
        let mut graph = PairwiseIntersectionGraphBuilder::new(6).unwrap();
        graph
            .append_non_coplanar_point_pair(0, 1, p2(0, 0))
            .unwrap();
        graph
            .append_non_coplanar_segment_pair(1, 2, p2(1, 0), p2(2, 0))
            .unwrap();
        graph.append_coplanar_point_pair(2, 3, p2(3, 0)).unwrap();
        graph
            .append_coplanar_segment_pair(3, 4, p2(4, 0), p2(5, 0))
            .unwrap();
        graph.append_coplanar_overlap_pair(4, 5).unwrap();
        let graph = graph.finish().unwrap();

        assert_eq!(graph.events.len(), 10);
        assert_eq!(size_of::<PairwiseIntersectionEvent>(), 8);
        assert_eq!(size_of::<super::PendingIntersectionEvent>(), 12);
        assert!(matches!(
            graph.event_ids(0).unwrap().next(),
            Some(Ok(PairwiseIntersectionEventIds::NonCoplanarPoint {
                point,
                other_polygon: 1,
            })) if graph.points[point as usize] == Point3::origin()
        ));
        assert!(matches!(
            graph.event_ids(1).unwrap().nth(1),
            Some(Ok(PairwiseIntersectionEventIds::NonCoplanarSegment {
                other_polygon: 2,
                ..
            }))
        ));
        assert!(matches!(
            graph.event_ids(2).unwrap().nth(1),
            Some(Ok(PairwiseIntersectionEventIds::CoplanarPoint {
                point,
                other_polygon: 3,
            })) if graph.points[point as usize] == p2(3, 0)
        ));
        assert!(matches!(
            graph.event_ids(3).unwrap().nth(1),
            Some(Ok(PairwiseIntersectionEventIds::CoplanarSegment {
                endpoints,
                other_polygon: 4,
            })) if graph.points[endpoints[0] as usize] == p2(4, 0)
                && graph.points[endpoints[1] as usize] == p2(5, 0)
        ));
        assert!(matches!(
            graph.event_ids(5).unwrap().next(),
            Some(Ok(PairwiseIntersectionEventIds::CoplanarOverlap {
                other_polygon: 4,
            }))
        ));
    }

    /// Round-trip the four indexed tags, keep the largest payload unavailable and decode
    /// the overlap sentinel without an index.
    #[test]
    fn compact_event_tag_reserves_are_checked_and_round_trip() {
        for kind in [
            super::StoredIntersectionKind::NonCoplanarSegment,
            super::StoredIntersectionKind::CoplanarSegment,
            super::StoredIntersectionKind::NonCoplanarPoint,
            super::StoredIntersectionKind::CoplanarPoint,
        ] {
            let encoded = super::encode_intersection_geometry(kind, 17).unwrap();
            assert_eq!(
                super::decode_intersection_geometry(encoded),
                (kind, Some(17))
            );
            let last = super::INTERSECTION_EVENT_INDEX_LIMIT - 1;
            let word = super::encode_intersection_geometry(kind, last).unwrap();
            assert_eq!(
                super::decode_intersection_geometry(word),
                (kind, Some(last))
            );
            assert!(matches!(
                super::encode_intersection_geometry(kind, super::INTERSECTION_EVENT_INDEX_LIMIT),
                Err(HypermeshError::CapacityOverflow {
                    operation: "pairwise intersection geometry arena"
                })
            ));
        }
        assert_eq!(
            super::decode_intersection_geometry(super::COPLANAR_OVERLAP_EVENT),
            (super::StoredIntersectionKind::CoplanarOverlap, None)
        );
    }

    /// Suppress authored shared edges and vertices while keeping a coincident contact with
    /// distinct source IDs.
    #[test]
    fn intrinsic_source_features_are_not_duplicated_as_intersection_events() {
        let decisions = crate::test_support::approximate_decisions();
        let p = |x, y| Point3::new(Real::from(x), Real::from(y), Real::zero());
        let mut host =
            crate::test_support::approximate_convex_triangle(&p(0, 0), &p(2, 0), &p(0, 2), 0, 0);
        host.set_source_triangle_edge_identities(0, [0, 1, 2])
            .unwrap();
        let mut shared_edge =
            crate::test_support::approximate_convex_triangle(&p(2, 0), &p(0, 0), &p(1, -2), 0, 1);
        shared_edge
            .set_source_triangle_edge_identities(0, [1, 0, 3])
            .unwrap();
        let mut shared_vertex =
            crate::test_support::approximate_convex_triangle(&p(2, 0), &p(3, -1), &p(3, 0), 0, 2);
        shared_vertex
            .set_source_triangle_edge_identities(0, [1, 4, 5])
            .unwrap();

        let graph = super::pairwise_intersections_by_polygon(
            &decisions,
            &[host.clone(), shared_edge, shared_vertex],
        )
        .unwrap();
        assert_eq!(graph.events.len(), 0);
        assert!(graph.points.is_empty());
        assert!(graph.segments.is_empty());
        assert_eq!(
            graph.radially_separated_face_pair_keys.as_ref(),
            [source_face_pair_key(0, 1).unwrap()]
        );

        let mut distinct_vertex =
            crate::test_support::approximate_convex_triangle(&p(2, 0), &p(3, -1), &p(3, 0), 0, 3);
        distinct_vertex
            .set_source_triangle_edge_identities(0, [10, 11, 12])
            .unwrap();
        let graph =
            super::pairwise_intersections_by_polygon(&decisions, &[host, distinct_vertex]).unwrap();
        assert_eq!(graph.events.len(), 2);
        assert!(matches!(
            graph.event_ids(0).unwrap().next(),
            Some(Ok(PairwiseIntersectionEventIds::CoplanarPoint {
                other_polygon: 1,
                ..
            }))
        ));
        assert!(graph.radially_separated_face_pair_keys.is_empty());
    }

    /// A shared vertex may account for the entire contact or belong to a real cut. Require
    /// the segment in the latter case.
    #[test]
    fn retained_shared_vertex_side_proof_precedes_pairwise_construction() {
        let p = |x, y, z| Point3::new(Real::from(x), Real::from(y), Real::from(z));
        let mut host = crate::test_support::approximate_convex_triangle(
            &p(0, 0, 0),
            &p(2, 0, 0),
            &p(0, 2, 0),
            0,
            0,
        );
        host.set_source_triangle_edge_identities(0, [0, 1, 2])
            .unwrap();
        let mut point_contact = crate::test_support::approximate_convex_triangle(
            &p(0, 0, 0),
            &p(1, -1, 1),
            &p(-1, 1, 1),
            0,
            1,
        );
        point_contact
            .set_source_triangle_edge_identities(0, [0, 3, 4])
            .unwrap();
        let mut segment_contact = crate::test_support::approximate_convex_triangle(
            &p(0, 0, 0),
            &p(1, -1, 1),
            &p(-1, 2, -1),
            0,
            2,
        );
        segment_contact
            .set_source_triangle_edge_identities(0, [0, 5, 6])
            .unwrap();

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let host_vertices = host.vertices_decision(&decisions).unwrap();
            let point_vertices = point_contact.vertices_decision(&decisions).unwrap();
            let segment_vertices = segment_contact.vertices_decision(&decisions).unwrap();
            assert_eq!(
                retained_shared_triangle_vertex(
                    &host,
                    &host_vertices,
                    &point_contact,
                    &point_vertices,
                )
                .unwrap(),
                Some([0, 0])
            );
            assert_eq!(
                retained_shared_triangle_vertex(
                    &host,
                    &host_vertices,
                    &segment_contact,
                    &segment_vertices,
                )
                .unwrap(),
                Some([0, 0])
            );

            let graph = super::pairwise_intersections_by_polygon(
                &decisions,
                &[host.clone(), point_contact.clone()],
            )
            .unwrap();
            assert!(graph.events.is_empty());
            let graph = super::pairwise_intersections_by_polygon(
                &decisions,
                &[host.clone(), segment_contact.clone()],
            )
            .unwrap();
            assert!(matches!(
                graph.event_ids(0).unwrap().next(),
                Some(Ok(PairwiseIntersectionEventIds::NonCoplanarSegment {
                    other_polygon: 1,
                    ..
                }))
            ));
            assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
        }
    }

    /// An inconclusive strict probe leaves the policy receipt intact until the ordinary
    /// pair test needs the unresolved sign.
    #[test]
    fn retained_shared_vertex_schedule_obeys_terminal_policy() {
        let first = Real::one();
        let equivalent = Real::one() + terminally_unresolved_zero();
        let origin = Point3::origin();
        let mut host = crate::test_support::approximate_convex_triangle(
            &origin,
            &Point3::new(Real::one(), Real::one(), Real::zero()),
            &Point3::new(Real::from(2), Real::one(), Real::zero()),
            0,
            0,
        );
        host.set_source_triangle_edge_identities(0, [0, 1, 2])
            .unwrap();
        let mut other = crate::test_support::approximate_convex_triangle(
            &origin,
            &Point3::new(Real::zero(), Real::zero(), Real::one()),
            &Point3::new(equivalent, first, Real::zero()),
            0,
            1,
        );
        other
            .set_source_triangle_edge_identities(0, [0, 3, 4])
            .unwrap();

        let strict_context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let strict = DecisionContext::new(&strict_context);
        let host_vertices = host.vertices_decision(&strict).unwrap();
        let other_vertices = other.vertices_decision(&strict).unwrap();
        assert!(matches!(
            retained_shared_vertex_schedule(
                &strict,
                &host,
                &host_vertices,
                host.support_plane(),
                &other,
                &other_vertices,
                other.support_plane(),
            ),
            Ok(RetainedSharedVertexSchedule::Unavailable)
        ));
        assert_eq!(strict.certainty(), crate::MeshCertainty::Certified);
        assert!(matches!(
            super::pairwise_intersections_by_polygon(&strict, &[host.clone(), other.clone()]),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
        assert_eq!(strict.certainty(), crate::MeshCertainty::Certified);

        let approximate_context = MeshContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);
        let approximate = DecisionContext::new(&approximate_context);
        let host_vertices = host.vertices_decision(&approximate).unwrap();
        let other_vertices = other.vertices_decision(&approximate).unwrap();
        assert!(matches!(
            retained_shared_vertex_schedule(
                &approximate,
                &host,
                &host_vertices,
                host.support_plane(),
                &other,
                &other_vertices,
                other.support_plane(),
            )
            .unwrap(),
            RetainedSharedVertexSchedule::Unavailable
        ));
        assert_eq!(approximate.certainty(), crate::MeshCertainty::Certified);
        super::pairwise_intersections_by_polygon(&approximate, &[host, other]).unwrap();
        assert_eq!(
            approximate.certainty(),
            crate::MeshCertainty::Approximate512Consumed
        );
    }

    /// A unit gap near 2³⁰ must survive coarse bounds under both policies without emitting
    /// a false contact.
    #[test]
    fn conservative_binary32_bvh_candidate_is_rejected_by_exact_narrow_phase() {
        let base = 1_i64 << 30;
        let p = |x, y| Point3::new(Real::from(x), Real::from(y), Real::zero());
        let polygons = [
            crate::test_support::approximate_convex_triangle(
                &p(base, 0),
                &p(base + 1, 0),
                &p(base, 1),
                0,
                0,
            ),
            crate::test_support::approximate_convex_triangle(
                &p(base + 2, 0),
                &p(base + 3, 0),
                &p(base + 2, 1),
                1,
                0,
            ),
        ];

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let graph = super::pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
            assert!(graph.events.is_empty());
            assert!(graph.points.is_empty());
            assert!(graph.segments.is_empty());
            assert!(graph.radially_separated_face_pair_keys.is_empty());
            assert_eq!(
                decisions.certainty(),
                crate::context::MeshCertainty::Certified
            );
        }
    }

    /// An opposite-side triangle can skip the full test only when its reversed edge also
    /// has matching source identity.
    #[test]
    fn manifold_edge_skip_requires_shared_construction_identity() {
        let decisions = crate::test_support::approximate_decisions();
        let p = |x, y| Point3::new(Real::from(x), Real::from(y), Real::zero());
        let mut host =
            crate::test_support::approximate_convex_triangle(&p(0, 0), &p(2, 0), &p(0, 2), 0, 0);
        host.set_source_triangle_edge_identities(0, [0, 1, 2])
            .unwrap();
        let mut authored_neighbor =
            crate::test_support::approximate_convex_triangle(&p(2, 0), &p(0, 0), &p(1, -2), 0, 1);
        authored_neighbor
            .set_source_triangle_edge_identities(0, [1, 0, 3])
            .unwrap();
        let mut coincident_component_edge = authored_neighbor.clone();
        coincident_component_edge
            .set_source_triangle_edge_identities(0, [10, 11, 12])
            .unwrap();
        let host_vertices = host.vertices_decision(&decisions).unwrap();
        let neighbor_vertices = authored_neighbor.vertices_decision(&decisions).unwrap();
        let component_vertices = coincident_component_edge
            .vertices_decision(&decisions)
            .unwrap();

        // The coplanar authored neighbour lies across the shared edge.
        assert_eq!(
            polygon_cycles_share_reversed_manifold_triangle_edge(
                &decisions,
                &host_vertices,
                &host,
                &neighbor_vertices,
                &authored_neighbor,
            )
            .unwrap(),
            Some(true)
        );
        assert!(
            polygon_cycles_share_reversed_manifold_triangle_edge(
                &decisions,
                &host_vertices,
                &host,
                &component_vertices,
                &coincident_component_edge,
            )
            .unwrap()
            .is_none()
        );
    }

    /// The common rational origin of two cuts occupies one point slot.
    #[test]
    fn exact_segment_endpoints_share_one_compact_point_arena() {
        let origin = Point3::origin();
        let mut graph = PairwiseIntersectionGraphBuilder::new(3).unwrap();
        graph
            .append_non_coplanar_segment_pair(
                0,
                1,
                origin.clone(),
                Point3::new(Real::one(), Real::zero(), Real::zero()),
            )
            .unwrap();
        graph
            .append_non_coplanar_segment_pair(
                0,
                2,
                origin,
                Point3::new(Real::zero(), Real::one(), Real::zero()),
            )
            .unwrap();
        let graph = graph.finish().unwrap();

        assert_eq!(graph.points.len(), 3);
        assert_eq!(graph.segments.len(), 2);
        assert_eq!(
            graph.segments[0].endpoints[0],
            graph.segments[1].endpoints[0]
        );
    }

    /// A vertical cutter crosses two labelled horizontal edges. Each point must retain the
    /// corresponding edge and cutter face.
    #[test]
    fn retained_graph_points_carry_canonical_crossing_recipes() {
        let decisions = crate::test_support::approximate_decisions();
        let p = |x, y, z| Point3::new(Real::from(x), Real::from(y), Real::from(z));
        let mut horizontal = crate::test_support::approximate_convex_triangle(
            &p(0, 0, 0),
            &p(2, 0, 0),
            &p(0, 2, 0),
            0,
            0,
        );
        horizontal
            .set_source_triangle_edge_identities(0, [0, 1, 2])
            .unwrap();
        let mut vertical = crate::test_support::approximate_convex_triangle(
            &p(1, -1, -1),
            &p(1, 3, -1),
            &p(1, -1, 3),
            1,
            1,
        );
        vertical
            .set_source_triangle_edge_identities(1, [0, 1, 2])
            .unwrap();

        let graph =
            super::pairwise_intersections_by_polygon(&decisions, &[horizontal, vertical]).unwrap();

        assert_eq!(graph.points.len(), 2);
        assert_eq!(graph.point_identities.len(), graph.points.len());
        let support = ConstructionPlaneIdentity {
            mesh: super::PAIRWISE_FACE_PLANE_NAMESPACE,
            plane: 1,
        };
        let mut identities = graph
            .point_identities
            .iter()
            .cloned()
            .collect::<Option<Vec<_>>>()
            .expect("normalized source triangles give every crossing a recipe");
        identities.sort_unstable();
        assert_eq!(
            identities,
            vec![
                ConstructionVertexIdentity::SourceEdgePlane {
                    mesh: 0,
                    endpoints: [0, 1],
                    plane: support,
                },
                ConstructionVertexIdentity::SourceEdgePlane {
                    mesh: 0,
                    endpoints: [1, 2],
                    plane: support,
                },
            ]
        );
    }

    /// Identical source recipes let two cuts share their radical endpoint and their
    /// rational origin.
    #[test]
    fn structural_recipe_interning_shares_symbolic_points_without_equality() {
        let symbolic = Point3::new(Real::from(2).sqrt().unwrap(), Real::zero(), Real::zero());
        let symbolic_identity = ConstructionVertexIdentity::Source { mesh: 0, vertex: 7 };
        let origin_identity = ConstructionVertexIdentity::Source { mesh: 0, vertex: 8 };
        let segment = |origin_vertex| ConstructedIntersectionSegment {
            v0: ConstructedIntersectionPoint {
                point: symbolic.clone(),
                identity: Some(symbolic_identity.clone()),
            },
            v1: ConstructedIntersectionPoint {
                point: Point3::origin(),
                identity: Some(ConstructionVertexIdentity::Source {
                    mesh: 0,
                    vertex: origin_vertex,
                }),
            },
        };
        let mut graph = PairwiseIntersectionGraphBuilder::new(3).unwrap();
        graph
            .append_constructed_segment_pair(
                0,
                1,
                segment(8),
                StoredIntersectionKind::NonCoplanarSegment,
            )
            .unwrap();
        graph
            .append_constructed_segment_pair(
                0,
                2,
                segment(8),
                StoredIntersectionKind::NonCoplanarSegment,
            )
            .unwrap();
        let graph = graph.finish().unwrap();

        assert_eq!(graph.points.len(), 2);
        assert_eq!(
            graph.segments[0].endpoints[0],
            graph.segments[1].endpoints[0]
        );
        assert_eq!(
            graph.point_identities[graph.segments[0].endpoints[0] as usize],
            Some(symbolic_identity)
        );
        assert_eq!(
            graph.point_identities[graph.segments[0].endpoints[1] as usize],
            Some(origin_identity)
        );
    }

    /// Force two fingerprints to reach one chain and check that unequal recipes retain
    /// separate positions.
    #[test]
    fn structural_recipe_interning_disambiguates_fingerprint_collisions() {
        let first_identity = ConstructionVertexIdentity::Source { mesh: 0, vertex: 4 };
        let second_identity = ConstructionVertexIdentity::Source { mesh: 0, vertex: 9 };
        let point = |coordinate, identity| ConstructedIntersectionPoint {
            point: Point3::new(Real::from(coordinate), Real::zero(), Real::zero()),
            identity: Some(identity),
        };
        let mut graph = PairwiseIntersectionGraphBuilder::new(3).unwrap();
        graph
            .append_constructed_point_pair(
                0,
                1,
                point(0, first_identity.clone()),
                StoredIntersectionKind::NonCoplanarPoint,
            )
            .unwrap();

        let first_fingerprint = super::construction_identity_fingerprint(&first_identity);
        let second_fingerprint = super::construction_identity_fingerprint(&second_identity);
        assert_ne!(first_fingerprint, second_fingerprint);
        assert_eq!(graph.construction_heads.insert(second_fingerprint, 0), None);
        graph
            .append_constructed_point_pair(
                0,
                2,
                point(1, second_identity.clone()),
                StoredIntersectionKind::CoplanarPoint,
            )
            .unwrap();
        let graph = graph.finish().unwrap();

        assert_eq!(graph.points.len(), 2);
        assert_eq!(
            graph.point_identities,
            [Some(first_identity), Some(second_identity)]
        );
    }

    /// Reusing a recipe with a contradictory rational position must leave the earlier
    /// contact intact.
    #[test]
    fn structural_recipe_interning_rejects_exact_materialization_contradictions() {
        let identity = ConstructionVertexIdentity::Source { mesh: 0, vertex: 4 };
        let point = |coordinate| ConstructedIntersectionPoint {
            point: Point3::new(Real::from(coordinate), Real::zero(), Real::zero()),
            identity: Some(identity.clone()),
        };
        let mut graph = PairwiseIntersectionGraphBuilder::new(3).unwrap();
        graph
            .append_constructed_point_pair(0, 1, point(0), StoredIntersectionKind::NonCoplanarPoint)
            .unwrap();

        assert!(matches!(
            graph.append_constructed_point_pair(
                0,
                2,
                point(1),
                StoredIntersectionKind::CoplanarPoint,
            ),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "one construction identity has conflicting rational coordinates",
            })
        ));
        let graph = graph.finish().unwrap();
        assert_eq!(graph.points.len(), 1);
        assert_eq!(graph.events.len(), 2);
    }

    /// Inserting two names for one exact point in either order must select the smaller
    /// source vertex.
    #[test]
    fn exact_aliases_choose_order_independent_canonical_recipe() {
        let point = |vertex| ConstructedIntersectionPoint {
            point: Point3::origin(),
            identity: Some(ConstructionVertexIdentity::Source { mesh: 0, vertex }),
        };
        let build = |first, second| {
            let mut graph = PairwiseIntersectionGraphBuilder::new(3).unwrap();
            graph
                .append_constructed_point_pair(
                    0,
                    1,
                    point(first),
                    StoredIntersectionKind::NonCoplanarPoint,
                )
                .unwrap();
            graph
                .append_constructed_point_pair(
                    0,
                    2,
                    point(second),
                    StoredIntersectionKind::CoplanarPoint,
                )
                .unwrap();
            graph.finish().unwrap()
        };
        let graph = build(9, 2);
        let reversed = build(2, 9);

        assert_eq!(graph.points.len(), 1);
        assert_eq!(
            graph.point_identities,
            [Some(ConstructionVertexIdentity::Source {
                mesh: 0,
                vertex: 2,
            })]
        );
        assert_eq!(reversed.point_identities, graph.point_identities);
    }

    /// An unlabelled pair containing a radical is appended intact on each use, including
    /// its rational endpoint.
    #[test]
    fn symbolic_segment_endpoints_do_not_add_an_equality_decision() {
        let symbolic = Point3::new(Real::from(2).sqrt().unwrap(), Real::zero(), Real::zero());
        let mut graph = PairwiseIntersectionGraphBuilder::new(3).unwrap();
        graph
            .append_non_coplanar_segment_pair(0, 1, symbolic.clone(), Point3::origin())
            .unwrap();
        graph
            .append_non_coplanar_segment_pair(0, 2, symbolic, Point3::origin())
            .unwrap();
        let graph = graph.finish().unwrap();

        assert_eq!(graph.points.len(), 4);
        assert_ne!(
            graph.segments[0].endpoints[0],
            graph.segments[1].endpoints[0]
        );
    }

    /// Reject an oversized face count or an absent face without publishing a contact.
    #[test]
    fn invalid_face_append_fails_without_mutating_the_arena() {
        #[cfg(target_pointer_width = "64")]
        assert!(PairwiseIntersectionGraphBuilder::new(usize::MAX).is_err());
        let mut graph = PairwiseIntersectionGraphBuilder::new(0).unwrap();
        assert_eq!(
            graph.append_coplanar_overlap(0, 0),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "intersection references a missing face",
            })
        );
        assert_eq!(graph.finish().unwrap().events.len(), 0);
    }

    /// A saturated opposite row must prevent all paired insertions and make finalization
    /// fail.
    #[test]
    fn pair_append_failures_leave_no_half_edge_or_orphan_segment() {
        let mut graph = PairwiseIntersectionGraphBuilder::new(2).unwrap();
        graph.counts[1] = u32::MAX;

        assert!(
            graph
                .append_non_coplanar_segment_pair(
                    0,
                    1,
                    Point3::origin(),
                    Point3::new(Real::one(), Real::zero(), Real::zero()),
                )
                .is_err()
        );
        assert!(
            graph
                .append_coplanar_segment_pair(
                    0,
                    1,
                    Point3::origin(),
                    Point3::new(Real::one(), Real::zero(), Real::zero()),
                )
                .is_err()
        );
        assert!(
            graph
                .append_non_coplanar_point_pair(0, 1, Point3::origin())
                .is_err()
        );
        assert!(
            graph
                .append_coplanar_point_pair(0, 1, Point3::origin())
                .is_err()
        );
        assert!(matches!(
            graph.append_coplanar_overlap_pair(0, 1),
            Err(HypermeshError::CapacityOverflow { .. })
        ));
        assert!(graph.events.is_empty());
        assert!(graph.points.is_empty());
        assert!(graph.segments.is_empty());
        assert_eq!(graph.counts[0], 0);
        assert!(matches!(
            graph.finish(),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "intersection row counts disagree with event count",
            })
        ));
    }

    /// Reject all five paired contact kinds on a single face before adding geometry.
    #[test]
    fn self_pair_is_rejected_without_mutation() {
        let mut graph = PairwiseIntersectionGraphBuilder::new(1).unwrap();
        assert_eq!(
            graph.append_coplanar_overlap_pair(0, 0),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "intersection requires two distinct faces",
            })
        );
        assert!(
            graph
                .append_non_coplanar_segment_pair(0, 0, Point3::origin(), Point3::origin(),)
                .is_err()
        );
        assert!(
            graph
                .append_coplanar_segment_pair(0, 0, Point3::origin(), Point3::origin())
                .is_err()
        );
        assert!(
            graph
                .append_non_coplanar_point_pair(0, 0, Point3::origin())
                .is_err()
        );
        assert!(
            graph
                .append_coplanar_point_pair(0, 0, Point3::origin())
                .is_err()
        );
        let graph = graph.finish().unwrap();
        assert_eq!(graph.events.len(), 0);
        assert!(graph.points.is_empty());
        assert!(graph.segments.is_empty());
    }
}
