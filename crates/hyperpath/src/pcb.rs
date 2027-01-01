//! Exact PCB spacing, board containment and via fabrication checks.
//!
//! Supply nonnegative clearances in the units of the retained coordinates.
//! A trace sweeps a disk of radius half its width along a closed segment.
//! The status depends on which pair of objects the rule compares.
//!
//! - [Trace pairs](check_trace_clearance) on the same layer and different
//!   nets must have a strictly positive copper gap. Tangency is a short.
//!   A positive gap equal to the required clearance passes.
//! - [Board margins](check_trace_board_clearance) allow equality at zero.
//!   The [orthogonal board rule](check_trace_orthogonal_board_clearance)
//!   also requires the open segment to stay in the board interior.
//! - A via has separate [land](check_trace_via_clearance) and
//!   [hole](check_trace_via_drill_clearance) checks. Check its
//!   [fabrication policy](certify_via_fabrication_policy) separately.
//!
//! Rule checks disable terminal approximation. A proved verdict may
//! lack a numeric gap. Inspect [the status](ClearanceStatus) first.
//! An undecided comparison cannot certify clearance.

use std::cmp::Ordering;

use hyperlimit::{
    Escalation, Point2, PredicateOutcome, PredicatePolicy, RefinementNeed, SegmentIntersection,
    classify_segment_intersection_with_facts, compare_point_segment2_distance_squared,
    compare_reals,
};
use hyperreal::{Real, RealExactSetFacts};

use crate::pcb_shared::{
    classify_margins, classify_swept_distance, pad_margin_report, point_segment_distance_squared,
    segment_segment_distance_squared, update_minimum_distance,
};
use crate::segment::{Axis, LinePathSegment, real_sign_with_policy};
use crate::swept::{DimensionError, SweptLineSegment, dimension_is_zero};

mod drill_policy;
mod rect_validation;

/// Identify the local dimension, corner fit or unit direction under test.
///
pub use rect_validation::RectPadCheck;
/// Distinguish a rejected rectangle from an outstanding proof request.
///
pub use rect_validation::RectPadError;
/// Check dimensions in local order for both axis-aligned and oriented pads.
pub(crate) use rect_validation::rect_extents;

/// Distinguish a proved limit violation from a missing drill or undecided ratio.
///
pub use drill_policy::ViaAspectRatioReport;
/// A proved violation takes precedence over unresolved checks.
///
pub use drill_policy::ViaFabricationAcceptance;
/// Identify invalid fabrication inputs separately from a rejected via.
///
pub use drill_policy::ViaFabricationError;
/// Locate the unresolved scalar in the supplied process limits.
///
pub use drill_policy::ViaFabricationField;
/// Supply stackup dimensions, process limits and permitted drill transitions.
///
pub use drill_policy::ViaFabricationPolicy;
/// Inspect the contributing transition, drill and aspect checks behind the combined
/// decision.
///
pub use drill_policy::ViaFabricationReport;
/// Compare the via’s layer transition with the allowed process policy.
///
pub use drill_policy::ViaTransitionPolicyReport;
/// Check the proposed via without changing its drill or copper geometry.
///
pub use drill_policy::certify_via_fabrication_policy;

/// Stable PCB net identifier.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct NetId(
    /// Opaque connectivity label compared for equality by routing rules.
    pub u32,
);

/// PCB copper layer identifier.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct TraceLayer(
    /// Zero-based copper layer index used by inclusive via spans.
    pub u16,
);

/// Exact discrete via transition class for a known board layer count.
///
/// Autorouters and DSN/SES-style interchange treat vias as layer-transition
/// objects before any geometric clearance is checked. This enum keeps that
/// discrete topology explicit and exact: layer indices are retained integers,
/// while copper/drill geometry remains in the `Real` predicates. The split
/// follows Yap's exact object/predicate model and the Lee/Hightower routing
/// tradition where graph transitions are proposed separately from final
/// geometric certification.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ViaLayerTransitionClass {
    /// The land is confined to one layer; no routing layer transition occurs.
    SingleLayerLand,
    /// One endpoint is on a board surface and the other is internal.
    BlindVia,
    /// The via connects internal layers only.
    BuriedVia,
    /// The via spans from the first to the last board layer.
    ThroughVia,
}

/// Exact via layer-transition report.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ViaLayerTransitionReport {
    /// Certified transition class.
    pub class: ViaLayerTransitionClass,
    /// Total board layer count used for classification.
    pub board_layer_count: u16,
    /// Inclusive start layer.
    pub start_layer: TraceLayer,
    /// Inclusive end layer.
    pub end_layer: TraceLayer,
    /// Inclusive number of layers spanned by the via object.
    pub spanned_layers: u16,
}

/// Exact relation between two inclusive via layer spans.
///
/// PCB routers and DSN/SES importers need to distinguish actual shared copper
/// layers from merely adjacent transition intervals. This discrete predicate
/// keeps via topology in the exact object layer before geometry clearance is
/// evaluated, matching Yap's separation of candidate topology from certified
/// geometric predicates and the Lee/Hightower routing split between graph
/// transitions and physical checks.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ViaLayerSpanRelation {
    /// The first via span is entirely below the second with at least one layer gap.
    DisjointBelow,
    /// The first via span ends immediately before the second begins.
    AdjacentBelow,
    /// The spans share exactly one layer.
    TouchingLayer,
    /// The spans share two or more layers.
    OverlappingLayers,
    /// The first via span begins immediately after the second ends.
    AdjacentAbove,
    /// The first via span is entirely above the second with at least one layer gap.
    DisjointAbove,
}

/// Exact via span relation report.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ViaLayerSpanReport {
    /// Certified relation between inclusive layer intervals.
    pub relation: ViaLayerSpanRelation,
    /// First via inclusive start layer.
    pub first_start: TraceLayer,
    /// First via inclusive end layer.
    pub first_end: TraceLayer,
    /// Second via inclusive start layer.
    pub second_start: TraceLayer,
    /// Second via inclusive end layer.
    pub second_end: TraceLayer,
    /// Inclusive overlap start when layers are shared.
    pub overlap_start: Option<TraceLayer>,
    /// Inclusive overlap end when layers are shared.
    pub overlap_end: Option<TraceLayer>,
    /// Number of shared layers, from zero through 65,536 inclusive.
    pub shared_layers: u32,
}

/// Exact retained intent for a via drill.
///
/// Drill fabrication is not the same predicate as copper clearance. A drilled
/// hole can be plated as a routing via, non-plated as a mechanical hole, or
/// retained from an interchange file without enough process intent. Keeping
/// this discrete fact explicit follows Yap's exact object/predicate split and
/// IPC-style separation between annular-ring and hole-to-copper rules.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ViaDrillIntent {
    /// No drill process intent was retained.
    Unspecified,
    /// The drill is intended to be plated and must satisfy annular-ring policy.
    Plated,
    /// The drill is non-plated and should be treated as a hole keepout, not a via land.
    NonPlated,
}

/// Exact fabrication-policy class for a retained via drill.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ViaDrillPolicyClass {
    /// No drill diameter was available.
    MissingDrill,
    /// A plated drill is present; annular-ring certification applies.
    PlatedCopperVia,
    /// A non-plated drill is present; annular-ring certification is not applicable.
    NonPlatedMechanicalHole,
    /// A drill exists, but the plating intent was not retained.
    UnspecifiedDrilledHole,
}

/// Exact via drill fabrication-policy report.
#[derive(Clone, Debug, PartialEq)]
pub struct ViaDrillPolicyReport {
    /// Classified drill policy.
    pub class: ViaDrillPolicyClass,
    /// Retained drill intent.
    pub intent: ViaDrillIntent,
    /// Exact drill diameter when present.
    pub drill_diameter: Option<Real>,
    /// Annular-ring certification for plated drills.
    pub annular_ring: Option<ViaAnnularRingReport>,
}

/// Sign class for a trace width or a retained PCB dimension.
/// Disk and capsule constructors admit only certified zero or positive sizes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TraceWidthClass {
    /// Width is exactly zero.
    Zero,
    /// The scalar has a certified positive sign.
    Positive,
    /// The classifier could not certify a sign within the supplied policy.
    Unknown,
}

impl TraceWidthClass {
    /// Retain the certified class of a disk radius or diameter, including a
    /// zero-size cross section. Preserve the sign failure for the constructor.
    pub(crate) fn from_dimension(
        value: &Real,
        policy: PredicatePolicy,
    ) -> Result<Self, DimensionError> {
        Ok(if dimension_is_zero(value, policy)? {
            Self::Zero
        } else {
            Self::Positive
        })
    }
}

/// Cached facts for one trace segment.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbTraceFacts {
    /// Exact-set facts across geometry and width.
    pub exact: RealExactSetFacts,
    /// Trace width class.
    pub width_class: TraceWidthClass,
    /// Certified centerline axis, with horizontal chosen for a stationary trace.
    pub axis_aligned: Option<Axis>,
}

/// Straight swept PCB trace segment.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbTrace {
    /// Electrical connectivity identifier used to exempt same-net copper from pair spacing.
    net: NetId,
    /// Copper layer used to select participating traces and pads.
    layer: TraceLayer,
    /// Centerline and full copper width consumed by spacing and contact checks.
    swept: SweptLineSegment,
    /// Width, axis alignment and scalar facts used to select trace predicates.
    facts: PcbTraceFacts,
}

/// Closed rectangular board with certified coordinate order.
///
/// The two corners can describe a segment or a single point. Edge rules
/// such as [trace clearance](check_trace_board_clearance) compare against
/// these coordinates directly. For polygonal boards use
/// [`PcbConvexBoardOutline`] or [`PcbOrthogonalBoardOutline`] as applicable.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbBoardOutline {
    /// Lower included corner of the rectangular board in both coordinates.
    min: Point2,
    /// Upper included corner of the rectangular board in both coordinates.
    max: Point2,
    /// Scalar representation facts for the retained outline coordinates.
    exact: RealExactSetFacts,
}

/// First coordinate that blocks construction of a [`PcbBoardOutline`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BoardBoundsError {
    /// The proposed minimum provably exceeds the maximum on this axis.
    Reversed(
        /// Coordinate with a strictly negative extent.
        Axis,
    ),
    /// The certified comparison could not establish the order in either direction.
    Unresolved {
        /// Coordinate whose order still needs proof.
        axis: Axis,
        /// Further capability requested by the scalar predicate.
        needed: RefinementNeed,
        /// Stage reported by the unsuccessful comparison.
        stage: Escalation,
    },
}

impl std::fmt::Display for BoardBoundsError {
    /// Name the affected axis and distinguish an invalid interval from missing proof.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Reversed(Axis::X) => "board outline x bounds must be ordered",
            Self::Reversed(Axis::Y) => "board outline y bounds must be ordered",
            Self::Unresolved { axis: Axis::X, .. } => "board outline x bound order is unresolved",
            Self::Unresolved { axis: Axis::Y, .. } => "board outline y bound order is unresolved",
        })
    }
}

impl std::error::Error for BoardBoundsError {}

/// Winding of a board or pad boundary, including a concave orthogonal loop.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BoardContourOrientation {
    /// Vertices wind counter-clockwise.
    CounterClockwise,
    /// Vertices wind clockwise.
    Clockwise,
}

/// Admission failures for straight-edged board and pad contours.
///
/// [`UnknownOrientation`](Self::UnknownOrientation) means the construction
/// lacks a proof. It does not establish a defect in the supplied polygon.
/// The other variants identify a failed geometric or vertex-count check.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BoardContourError {
    /// Too few vertices for the carrier. Orthogonal pads require four.
    /// Convex pads and both board constructors first require three.
    TooFewVertices,
    /// The polygon has zero signed area.
    DegenerateArea,
    /// A required predicate was undecided, including area, edge order or incidence.
    UnknownOrientation,
    /// A strict convex turn vanished or a rectilinear edge had zero length.
    CollinearEdge,
    /// The polygon is not strictly convex.
    NonConvex,
    /// At least one retained edge is not exactly horizontal or vertical.
    NonOrthogonal,
    /// Non-adjacent edges intersect, so the contour is not a simple polygon.
    SelfIntersecting,
}

impl std::fmt::Display for BoardContourError {
    /// Describe the failed guard without attributing an undecided predicate to invalid input.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::TooFewVertices => "contour has too few vertices",
            Self::DegenerateArea => "contour has zero signed area",
            Self::UnknownOrientation => "contour validation is unresolved",
            Self::CollinearEdge => "contour has a collinear turn or a zero-length edge",
            Self::NonConvex => "contour is not strictly convex",
            Self::NonOrthogonal => "contour has a non-axis-aligned edge",
            Self::SelfIntersecting => "nonadjacent contour edges intersect",
        })
    }
}

impl std::error::Error for BoardContourError {}

/// A simple polygon whose turns are all strict and have the same sign.
///
/// The closing edge joins the last supplied vertex to the first. Both
/// windings are valid. [Trace clearance](check_trace_convex_board_clearance)
/// uses the intersection of the inward half-planes. For a rectilinear
/// contour with notches, use [`PcbOrthogonalBoardOutline`].
#[derive(Clone, Debug, PartialEq)]
pub struct PcbConvexBoardOutline {
    /// Boundary in traversal order, with the closing edge implicit.
    vertices: Vec<Point2>,
    /// Winding determined from the certified sign of twice the signed area.
    orientation: BoardContourOrientation,
    /// Scalar representation facts for the retained outline coordinates.
    exact: RealExactSetFacts,
}

/// A simple horizontal and vertical loop, possibly with notches or tabs.
///
/// [Trace containment](check_trace_orthogonal_board_clearance) tests
/// open-segment contacts as well as endpoint locations. A straight
/// segment between two points in the board can cross a cutout.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbOrthogonalBoardOutline {
    /// Boundary in traversal order, with the closing edge implicit.
    vertices: Vec<Point2>,
    /// Winding determined from the certified sign of twice the signed area.
    orientation: BoardContourOrientation,
    /// Scalar representation facts for the retained outline coordinates.
    exact: RealExactSetFacts,
}

/// Cached facts for a circular pad or via land.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbPadFacts {
    /// Exact-set facts across center coordinates and diameter.
    pub exact: RealExactSetFacts,
    /// Diameter class.
    pub diameter_class: TraceWidthClass,
}

/// Cached facts for an exact rounded rectangular pad.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbRoundedRectPadFacts {
    /// Exact-set facts across center coordinates, extents, and radius.
    pub exact: RealExactSetFacts,
    /// Corner-radius sign class.
    pub corner_radius_class: TraceWidthClass,
}

/// Closed disk representing circular pad copper or a via land.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbCircularPad {
    /// Electrical connectivity identifier used to exempt same-net copper from pair spacing.
    net: NetId,
    /// Copper layer used to select participating traces and pads.
    layer: TraceLayer,
    /// Exact center in board coordinates.
    center: Point2,
    /// Full transverse diameter, admitted with a certified nonnegative sign.
    diameter: Real,
    /// Center and diameter representation facts with the certified diameter class.
    facts: PcbPadFacts,
}

/// Exact axis-aligned rectangular pad.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbRectPad {
    /// Electrical connectivity identifier used to exempt same-net copper from pair spacing.
    net: NetId,
    /// Copper layer used to select participating traces and pads.
    layer: TraceLayer,
    /// Exact center in board coordinates.
    center: Point2,
    /// Full extent along the first local axis before any rotation.
    width: Real,
    /// Full extent along the second local axis before any rotation.
    height: Real,
}

/// Closed copper swept by a disk over an axis-aligned inner rectangle.
///
/// The supplied dimensions describe the outer bounds. Subtract the
/// corner diameter from both to obtain the core dimensions. A zero
/// radius gives a sharp rectangle. At the largest admitted radius,
/// the core is a segment or point and the pad is a capsule or disk.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbRoundedRectPad {
    /// Electrical connectivity identifier used to exempt same-net copper from pair spacing.
    net: NetId,
    /// Copper layer used to select participating traces and pads.
    layer: TraceLayer,
    /// Exact center in board coordinates.
    center: Point2,
    /// Full extent along the first local axis before any rotation.
    width: Real,
    /// Full extent along the second local axis before any rotation.
    height: Real,
    /// Radius of the disk added to the inner rectangle. Its diameter fits both extents.
    corner_radius: Real,
    /// Coordinate and dimension facts together with the certified corner-radius class.
    facts: PcbRoundedRectPadFacts,
}

/// Cardinal rotation for exact rectangular-pad predicates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CardinalRotation {
    /// Zero degrees.
    Deg0,
    /// Ninety degrees counter-clockwise.
    Deg90,
    /// One hundred eighty degrees.
    Deg180,
    /// Two hundred seventy degrees counter-clockwise.
    Deg270,
}

/// Exact rectangular pad with a cardinal rotation.
///
/// The center and local dimensions remain fixed. A 90° or 270° turn
/// exchanges the two board-axis extents. A 180° turn preserves them.
/// For a general orientation specified by an exact unit vector, use
/// [`crate::PcbOrientedRectPad`].
#[derive(Clone, Debug, PartialEq)]
pub struct PcbCardinalRectPad {
    /// Electrical connectivity identifier used to exempt same-net copper from pair spacing.
    net: NetId,
    /// Copper layer used to select participating traces and pads.
    layer: TraceLayer,
    /// Exact center in board coordinates.
    center: Point2,
    /// Full extent along the first local axis before any rotation.
    width: Real,
    /// Full extent along the second local axis before any rotation.
    height: Real,
    /// Quarter-turn mapping from local dimensions to board axes.
    rotation: CardinalRotation,
}

impl PcbBoardOutline {
    /// Retain the supplied corners when both coordinates satisfy `min <= max`.
    /// The comparison disables the approximate terminal even for a permissive
    /// policy. Certified equality admits zero extent.
    ///
    /// # Errors
    ///
    /// Check x before y and stop at the first [reversed](BoardBoundsError::Reversed)
    /// or [unresolved](BoardBoundsError::Unresolved) interval.
    pub fn new(
        min: Point2,
        max: Point2,
        policy: PredicatePolicy,
    ) -> Result<Self, BoardBoundsError> {
        let policy = policy.certified_only();
        for (axis, low, high) in [(Axis::X, &min.x, &max.x), (Axis::Y, &min.y, &max.y)] {
            match compare_reals(low, high, policy) {
                PredicateOutcome::Decided {
                    value: Ordering::Greater,
                    ..
                } => {
                    return Err(BoardBoundsError::Reversed(axis));
                }
                PredicateOutcome::Decided { .. } => {}
                PredicateOutcome::Unknown { needed, stage } => {
                    return Err(BoardBoundsError::Unresolved {
                        axis,
                        needed,
                        stage,
                    });
                }
            }
        }
        let exact = Real::exact_set_facts([&min.x, &min.y, &max.x, &max.y]);
        Ok(Self { min, max, exact })
    }

    /// Return the exact minimum board corner.
    pub const fn min(&self) -> &Point2 {
        &self.min
    }

    /// Return the exact maximum board corner.
    pub const fn max(&self) -> &Point2 {
        &self.max
    }

    /// Return exact-set facts for the outline coordinates.
    pub const fn exact_facts(&self) -> &RealExactSetFacts {
        &self.exact
    }
}

impl PcbConvexBoardOutline {
    /// Supply at least three vertices without repeating the first at the end.
    /// Check signed area, then each strict turn, then nonadjacent edge
    /// pairs. A failed proof returns [`BoardContourError::UnknownOrientation`].
    /// Simplicity takes up to quadratic pair checks and linear edge storage.
    pub fn new(vertices: Vec<Point2>, policy: PredicatePolicy) -> Result<Self, BoardContourError> {
        let policy = policy.certified_only();
        if vertices.len() < 3 {
            return Err(BoardContourError::TooFewVertices);
        }
        let signed_area_twice = polygon_signed_area_twice(&vertices);
        let orientation = match compare_reals(&signed_area_twice, &Real::zero(), policy).value() {
            Some(Ordering::Greater) => BoardContourOrientation::CounterClockwise,
            Some(Ordering::Less) => BoardContourOrientation::Clockwise,
            Some(Ordering::Equal) => return Err(BoardContourError::DegenerateArea),
            None => return Err(BoardContourError::UnknownOrientation),
        };
        validate_strict_convexity(&vertices, orientation, policy)?;
        if vertices.len() > 3 {
            validate_simple_polygon_edges(&vertices, policy)?;
        }
        let refs = vertices
            .iter()
            .flat_map(|point| [&point.x, &point.y])
            .collect::<Vec<_>>();
        let exact = Real::exact_set_facts(refs);
        Ok(Self {
            vertices,
            orientation,
            exact,
        })
    }

    /// Return retained vertices in winding order.
    pub fn vertices(&self) -> &[Point2] {
        &self.vertices
    }

    /// Return certified contour orientation.
    pub const fn orientation(&self) -> BoardContourOrientation {
        self.orientation
    }

    /// Return exact-set facts for vertex coordinates.
    pub const fn exact_facts(&self) -> &RealExactSetFacts {
        &self.exact
    }
}

impl PcbOrthogonalBoardOutline {
    /// Retain a simple horizontal and vertical loop in either winding.
    /// The closing edge is implicit. Consecutive edges may subdivide a wall.
    /// Reject insufficient vertices, zero area, invalid edges, intersections
    /// and unresolved admission predicates even under a permissive policy.
    /// The simplicity check stores the edges and visits up to quadratically
    /// many pairs. Scalar comparison costs depend on the coordinates.
    pub fn new(vertices: Vec<Point2>, policy: PredicatePolicy) -> Result<Self, BoardContourError> {
        let policy = policy.certified_only();
        if vertices.len() < 3 {
            return Err(BoardContourError::TooFewVertices);
        }
        let signed_area_twice = polygon_signed_area_twice(&vertices);
        let orientation = match compare_reals(&signed_area_twice, &Real::zero(), policy).value() {
            Some(Ordering::Greater) => BoardContourOrientation::CounterClockwise,
            Some(Ordering::Less) => BoardContourOrientation::Clockwise,
            Some(Ordering::Equal) => return Err(BoardContourError::DegenerateArea),
            None => return Err(BoardContourError::UnknownOrientation),
        };
        validate_orthogonal_edges(&vertices, policy)?;
        validate_simple_polygon_edges(&vertices, policy)?;
        let refs = vertices
            .iter()
            .flat_map(|point| [&point.x, &point.y])
            .collect::<Vec<_>>();
        let exact = Real::exact_set_facts(refs);
        Ok(Self {
            vertices,
            orientation,
            exact,
        })
    }

    /// Return retained vertices in winding order.
    pub fn vertices(&self) -> &[Point2] {
        &self.vertices
    }

    /// Return certified contour orientation.
    pub const fn orientation(&self) -> BoardContourOrientation {
        self.orientation
    }

    /// Return exact-set facts for vertex coordinates.
    pub const fn exact_facts(&self) -> &RealExactSetFacts {
        &self.exact
    }
}

impl PcbRectPad {
    /// Retain closed rectangular copper, including a segment or point at zero extent.
    /// Check width before height. [Invalid](RectPadError::Invalid) means a
    /// proved negative value. An unresolved sign retains its predicate details.
    pub fn new(
        net: NetId,
        layer: TraceLayer,
        center: Point2,
        width: Real,
        height: Real,
        policy: PredicatePolicy,
    ) -> Result<Self, RectPadError> {
        let policy = policy.certified_only();
        rect_extents(&width, &height, policy)?;
        Ok(Self {
            net,
            layer,
            center,
            width,
            height,
        })
    }

    /// Return pad net.
    pub const fn net(&self) -> NetId {
        self.net
    }

    /// Return pad layer.
    pub const fn layer(&self) -> TraceLayer {
        self.layer
    }

    /// Return exact center.
    pub const fn center(&self) -> &Point2 {
        &self.center
    }

    /// Return exact width.
    pub const fn width(&self) -> &Real {
        &self.width
    }

    /// Return exact height.
    pub const fn height(&self) -> &Real {
        &self.height
    }
}

impl PcbRoundedRectPad {
    /// Certify width, height and corner radius as nonnegative in that order.
    /// Then test the corner diameter against both extents. Equality is
    /// allowed. A proved excess takes precedence over unresolved fit on
    /// the other axis. Otherwise return the first [unresolved](RectPadError::Unresolved) check.
    pub fn new(
        net: NetId,
        layer: TraceLayer,
        center: Point2,
        width: Real,
        height: Real,
        corner_radius: Real,
        policy: PredicatePolicy,
    ) -> Result<Self, RectPadError> {
        let policy = policy.certified_only();
        rect_extents(&width, &height, policy)?;
        let corner_radius_class = RectPadCheck::CornerRadius.nonnegative(&corner_radius, policy)?;
        let doubled_radius = corner_radius.clone() * Real::from(2);
        RectPadCheck::corner_fit(&doubled_radius, &width, &height, policy)?;
        let facts = PcbRoundedRectPadFacts {
            exact: Real::exact_set_facts([&center.x, &center.y, &width, &height, &corner_radius]),
            corner_radius_class,
        };
        Ok(Self {
            net,
            layer,
            center,
            width,
            height,
            corner_radius,
            facts,
        })
    }

    /// Return pad net.
    pub const fn net(&self) -> NetId {
        self.net
    }

    /// Return pad layer.
    pub const fn layer(&self) -> TraceLayer {
        self.layer
    }

    /// Return exact center.
    pub const fn center(&self) -> &Point2 {
        &self.center
    }

    /// Return exact full width.
    pub const fn width(&self) -> &Real {
        &self.width
    }

    /// Return exact full height.
    pub const fn height(&self) -> &Real {
        &self.height
    }

    /// Return exact corner radius.
    pub const fn corner_radius(&self) -> &Real {
        &self.corner_radius
    }

    /// Return cached exact facts.
    pub const fn facts(&self) -> &PcbRoundedRectPadFacts {
        &self.facts
    }
}

impl PcbCardinalRectPad {
    /// Require nonnegative local width then height, allowing either to vanish.
    /// Report the first invalid or unresolved extent before applying the quarter turn.
    pub fn new(
        net: NetId,
        layer: TraceLayer,
        center: Point2,
        width: Real,
        height: Real,
        rotation: CardinalRotation,
        policy: PredicatePolicy,
    ) -> Result<Self, RectPadError> {
        let policy = policy.certified_only();
        rect_extents(&width, &height, policy)?;
        Ok(Self {
            net,
            layer,
            center,
            width,
            height,
            rotation,
        })
    }

    /// Return pad net.
    pub const fn net(&self) -> NetId {
        self.net
    }

    /// Return pad layer.
    pub const fn layer(&self) -> TraceLayer {
        self.layer
    }

    /// Return exact center.
    pub const fn center(&self) -> &Point2 {
        &self.center
    }

    /// Return unrotated local width.
    pub const fn width(&self) -> &Real {
        &self.width
    }

    /// Return unrotated local height.
    pub const fn height(&self) -> &Real {
        &self.height
    }

    /// Return cardinal rotation.
    pub const fn rotation(&self) -> CardinalRotation {
        self.rotation
    }

    /// Return the board-axis rectangle with the same copper, net and layer.
    /// Recheck the effective extents under the supplied policy. A negative
    /// or unresolved extent returns the corresponding dimension error.
    pub fn effective_rect(&self, policy: PredicatePolicy) -> Result<PcbRectPad, RectPadError> {
        match self.rotation {
            CardinalRotation::Deg0 | CardinalRotation::Deg180 => PcbRectPad::new(
                self.net,
                self.layer,
                self.center.clone(),
                self.width.clone(),
                self.height.clone(),
                policy,
            ),
            CardinalRotation::Deg90 | CardinalRotation::Deg270 => PcbRectPad::new(
                self.net,
                self.layer,
                self.center.clone(),
                self.height.clone(),
                self.width.clone(),
                policy,
            ),
        }
    }
}

/// Exact via stack spanning a contiguous layer range.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbViaStack {
    /// Electrical connectivity identifier used to exempt same-net copper from pair spacing.
    net: NetId,
    /// Lowest layer index occupied by the land, inclusive.
    start_layer: TraceLayer,
    /// Highest layer index occupied by the land, inclusive.
    end_layer: TraceLayer,
    /// Circular land whose center and diameter apply across the entire span.
    pad: PcbCircularPad,
    /// Optional full hole diameter retained independently of the copper land.
    drill_diameter: Option<Real>,
    /// Fabrication intent supplied for the hole, used to select the annular-ring rule.
    drill_intent: ViaDrillIntent,
}

/// Count an ordered pair of inclusive layer endpoints in a type wide enough for the full span.
const fn inclusive_layer_count(start: TraceLayer, end: TraceLayer) -> u32 {
    (end.0 - start.0) as u32 + 1
}

/// First failed via construction guard in layer, land and drill order.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ViaError {
    /// The first layer index exceeds the last.
    ReversedLayerSpan,
    /// The copper land could not be admitted.
    Land(
        /// Sign outcome for the full copper diameter.
        DimensionError,
    ),
    /// The hole could not be admitted, regardless of plating intent.
    Drill(
        /// Sign outcome for the full drill diameter.
        DimensionError,
    ),
}

impl std::fmt::Display for ViaError {
    /// Name the rejected via component and any underlying sign failure.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::ReversedLayerSpan => f.write_str("via start layer exceeds end layer"),
            Self::Land(error) => write!(f, "via land {error}"),
            Self::Drill(error) => write!(f, "via drill {error}"),
        }
    }
}

impl std::error::Error for ViaError {
    /// Expose the scalar failure when construction reached a diameter check.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::ReversedLayerSpan => None,
            Self::Land(error) | Self::Drill(error) => Some(error),
        }
    }
}

/// A retained interval cannot be classified against the supplied board.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ViaLayerError {
    /// The board contains no copper layers.
    EmptyBoard,
    /// The inclusive end index reaches or exceeds the board layer count.
    OutsideBoard,
}

impl std::fmt::Display for ViaLayerError {
    /// Distinguish an empty board from an out-of-bounds layer index.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::EmptyBoard => "board layer count must be positive",
            Self::OutsideBoard => "via layer span exceeds board layer count",
        })
    }
}

impl std::error::Error for ViaLayerError {}

impl PcbViaStack {
    /// Retain a circular land over an ordered inclusive span with no drill data.
    /// Reject reversed layers or a negative or unresolved diameter. Board
    /// layer count and fabrication limits are checked separately.
    pub fn new(
        net: NetId,
        start_layer: TraceLayer,
        end_layer: TraceLayer,
        center: Point2,
        land_diameter: Real,
        policy: PredicatePolicy,
    ) -> Result<Self, ViaError> {
        if start_layer > end_layer {
            return Err(ViaError::ReversedLayerSpan);
        }
        let pad = PcbCircularPad::new(net, start_layer, center, land_diameter, policy)
            .map_err(ViaError::Land)?;
        Ok(Self {
            net,
            start_layer,
            end_layer,
            pad,
            drill_diameter: None,
            drill_intent: ViaDrillIntent::Unspecified,
        })
    }

    /// Retain a plated drill under the same layer and diameter checks as
    /// [explicit drill intent](Self::with_drill_intent). A zero drill is
    /// retained and will fail the aspect rule for positive board thickness.
    pub fn with_drill(
        net: NetId,
        start_layer: TraceLayer,
        end_layer: TraceLayer,
        center: Point2,
        land_diameter: Real,
        drill_diameter: Real,
        policy: PredicatePolicy,
    ) -> Result<Self, ViaError> {
        Self::with_drill_intent(
            net,
            start_layer,
            end_layer,
            center,
            land_diameter,
            drill_diameter,
            ViaDrillIntent::Plated,
            policy,
        )
    }

    /// Construct a drilled via stack after certifying both diameters are nonnegative.
    /// Reject reversed spans. A drill may exceed the land diameter at this
    /// stage. The given intent determines whether fabrication checks the ring.
    #[allow(clippy::too_many_arguments)]
    pub fn with_drill_intent(
        net: NetId,
        start_layer: TraceLayer,
        end_layer: TraceLayer,
        center: Point2,
        land_diameter: Real,
        drill_diameter: Real,
        drill_intent: ViaDrillIntent,
        policy: PredicatePolicy,
    ) -> Result<Self, ViaError> {
        let mut via = Self::new(net, start_layer, end_layer, center, land_diameter, policy)?;
        dimension_is_zero(&drill_diameter, policy).map_err(ViaError::Drill)?;
        via.drill_diameter = Some(drill_diameter);
        via.drill_intent = drill_intent;
        Ok(via)
    }

    /// Return whether this via is present on `layer`.
    pub const fn spans_layer(&self, layer: TraceLayer) -> bool {
        self.start_layer.0 <= layer.0 && layer.0 <= self.end_layer.0
    }

    /// Return inclusive start layer.
    pub const fn start_layer(&self) -> TraceLayer {
        self.start_layer
    }

    /// Return inclusive end layer.
    pub const fn end_layer(&self) -> TraceLayer {
        self.end_layer
    }

    /// Count both endpoints, including all 65,536 distinct layer identifiers
    /// when the span runs from layer zero through `u16::MAX`.
    pub const fn spanned_layer_count(&self) -> u32 {
        inclusive_layer_count(self.start_layer, self.end_layer)
    }

    /// Classify this via as a discrete board-layer transition.
    ///
    /// `board_layer_count` is the number of copper layers in the board, so
    /// valid retained layer indices are `0..board_layer_count`. The method
    /// rejects zero-layer boards and via spans outside that range instead of
    /// silently clamping them. It is intentionally a topological PCB predicate:
    /// annular-ring, drill, and clearance acceptance remain separate exact
    /// geometric/manufacturing checks.
    pub fn classify_layer_transition(
        &self,
        board_layer_count: u16,
    ) -> Result<ViaLayerTransitionReport, ViaLayerError> {
        if board_layer_count == 0 {
            return Err(ViaLayerError::EmptyBoard);
        }
        let last_layer = board_layer_count - 1;
        if self.end_layer.0 > last_layer {
            return Err(ViaLayerError::OutsideBoard);
        }
        let class = if self.start_layer == self.end_layer {
            ViaLayerTransitionClass::SingleLayerLand
        } else if self.start_layer.0 == 0 && self.end_layer.0 == last_layer {
            ViaLayerTransitionClass::ThroughVia
        } else if self.start_layer.0 == 0 || self.end_layer.0 == last_layer {
            ViaLayerTransitionClass::BlindVia
        } else {
            ViaLayerTransitionClass::BuriedVia
        };
        Ok(ViaLayerTransitionReport {
            class,
            board_layer_count,
            start_layer: self.start_layer,
            end_layer: self.end_layer,
            spanned_layers: u16::try_from(self.spanned_layer_count())
                .expect("span fits the validated board layer count"),
        })
    }

    /// Classify this via's inclusive layer interval against another via.
    ///
    /// This is a pure discrete-topology predicate. It intentionally does not
    /// inspect XY position, copper land diameter, or drill data; those remain
    /// exact geometric/manufacturing predicates after a router has established
    /// which layer intervals can interact.
    pub fn classify_layer_span_with(&self, other: &Self) -> ViaLayerSpanReport {
        let relation = if self.end_layer.0 < other.start_layer.0 {
            if self.end_layer.0.checked_add(1) == Some(other.start_layer.0) {
                ViaLayerSpanRelation::AdjacentBelow
            } else {
                ViaLayerSpanRelation::DisjointBelow
            }
        } else if other.end_layer.0 < self.start_layer.0 {
            if other.end_layer.0.checked_add(1) == Some(self.start_layer.0) {
                ViaLayerSpanRelation::AdjacentAbove
            } else {
                ViaLayerSpanRelation::DisjointAbove
            }
        } else if self.end_layer.0.checked_add(1) == Some(other.start_layer.0) {
            ViaLayerSpanRelation::AdjacentBelow
        } else if other.end_layer.0.checked_add(1) == Some(self.start_layer.0) {
            ViaLayerSpanRelation::AdjacentAbove
        } else {
            let overlap_start = self.start_layer.0.max(other.start_layer.0);
            let overlap_end = self.end_layer.0.min(other.end_layer.0);
            if overlap_start == overlap_end {
                ViaLayerSpanRelation::TouchingLayer
            } else {
                ViaLayerSpanRelation::OverlappingLayers
            }
        };
        let (overlap_start, overlap_end, shared_layers) = match relation {
            ViaLayerSpanRelation::TouchingLayer | ViaLayerSpanRelation::OverlappingLayers => {
                let start = self.start_layer.max(other.start_layer);
                let end = self.end_layer.min(other.end_layer);
                (Some(start), Some(end), inclusive_layer_count(start, end))
            }
            _ => (None, None, 0),
        };
        ViaLayerSpanReport {
            relation,
            first_start: self.start_layer,
            first_end: self.end_layer,
            second_start: other.start_layer,
            second_end: other.end_layer,
            overlap_start,
            overlap_end,
            shared_layers,
        }
    }

    /// Return via net.
    pub const fn net(&self) -> NetId {
        self.net
    }

    /// Return via center.
    pub const fn center(&self) -> &Point2 {
        self.pad.center()
    }

    /// Return via land diameter.
    pub const fn land_diameter(&self) -> &Real {
        self.pad.diameter()
    }

    /// Return optional exact drill diameter.
    pub const fn drill_diameter(&self) -> Option<&Real> {
        self.drill_diameter.as_ref()
    }

    /// Return retained drill process intent.
    pub const fn drill_intent(&self) -> ViaDrillIntent {
        self.drill_intent
    }

    /// Certify the annular ring against an exact minimum requirement.
    ///
    /// With a drill present, first certify that the minimum is nonnegative,
    /// then test `land >= drill + 2*minimum`. Either unresolved predicate
    /// returns [`ViaAnnularRingReport::Unknown`], even when the caller permits
    /// terminal approximation. A missing drill takes precedence over both checks.
    pub fn certify_annular_ring(
        &self,
        minimum: &Real,
        policy: PredicatePolicy,
    ) -> ViaAnnularRingReport {
        let Some(drill) = self.drill_diameter.as_ref() else {
            return ViaAnnularRingReport::UnknownNoDrill;
        };
        let policy = policy.certified_only();
        match real_sign_with_policy(minimum, policy) {
            Some(hyperreal::RealSign::Negative) => return ViaAnnularRingReport::InvalidMinimum,
            None => return ViaAnnularRingReport::Unknown,
            Some(hyperreal::RealSign::Positive | hyperreal::RealSign::Zero) => {}
        }
        let required = drill.clone() + minimum.clone() * Real::from(2);
        match compare_reals(self.land_diameter(), &required, policy).value() {
            Some(Ordering::Less) => ViaAnnularRingReport::Violation,
            Some(Ordering::Equal | Ordering::Greater) => ViaAnnularRingReport::Certified,
            None => ViaAnnularRingReport::Unknown,
        }
    }

    /// Classify retained drill fabrication policy exactly.
    ///
    /// Plated drills replay the annular-ring predicate; non-plated drills keep
    /// their hole geometry but skip annular-ring acceptance because no plated
    /// copper barrel is intended. Missing and unspecified cases are explicit so
    /// importers cannot accidentally treat absent fabrication intent as a
    /// certified via.
    pub fn classify_drill_policy(
        &self,
        minimum_annular_ring: &Real,
        policy: PredicatePolicy,
    ) -> ViaDrillPolicyReport {
        let Some(drill_diameter) = self.drill_diameter.as_ref() else {
            return ViaDrillPolicyReport {
                class: ViaDrillPolicyClass::MissingDrill,
                intent: self.drill_intent,
                drill_diameter: None,
                annular_ring: None,
            };
        };
        match self.drill_intent {
            ViaDrillIntent::Plated => ViaDrillPolicyReport {
                class: ViaDrillPolicyClass::PlatedCopperVia,
                intent: self.drill_intent,
                drill_diameter: Some(drill_diameter.clone()),
                annular_ring: Some(self.certify_annular_ring(minimum_annular_ring, policy)),
            },
            ViaDrillIntent::NonPlated => ViaDrillPolicyReport {
                class: ViaDrillPolicyClass::NonPlatedMechanicalHole,
                intent: self.drill_intent,
                drill_diameter: Some(drill_diameter.clone()),
                annular_ring: None,
            },
            ViaDrillIntent::Unspecified => ViaDrillPolicyReport {
                class: ViaDrillPolicyClass::UnspecifiedDrilledHole,
                intent: self.drill_intent,
                drill_diameter: Some(drill_diameter.clone()),
                annular_ring: None,
            },
        }
    }
}

/// Exact annular-ring certification result.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ViaAnnularRingReport {
    /// The via land is certified large enough for drill plus minimum ring.
    Certified,
    /// The via land is certified too small.
    Violation,
    /// No drill diameter was available.
    UnknownNoDrill,
    /// The minimum annular ring was invalid.
    InvalidMinimum,
    /// Exact comparison could not decide.
    Unknown,
}

impl PcbCircularPad {
    /// Construct a circular pad or via land with a certified nonnegative diameter.
    /// An unresolved sign cannot supply the cached diameter class.
    pub fn new(
        net: NetId,
        layer: TraceLayer,
        center: Point2,
        diameter: Real,
        policy: PredicatePolicy,
    ) -> Result<Self, DimensionError> {
        let diameter_class = TraceWidthClass::from_dimension(&diameter, policy)?;
        let facts = PcbPadFacts {
            exact: Real::exact_set_facts([&center.x, &center.y, &diameter]),
            diameter_class,
        };
        Ok(Self {
            net,
            layer,
            center,
            diameter,
            facts,
        })
    }

    /// Return pad net.
    pub const fn net(&self) -> NetId {
        self.net
    }

    /// Return pad layer.
    pub const fn layer(&self) -> TraceLayer {
        self.layer
    }

    /// Return exact center point.
    pub const fn center(&self) -> &Point2 {
        &self.center
    }

    /// Return exact diameter.
    pub const fn diameter(&self) -> &Real {
        &self.diameter
    }

    /// Return cached facts.
    pub const fn facts(&self) -> &PcbPadFacts {
        &self.facts
    }
}

impl PcbTrace {
    /// Attach a net and layer to an admitted sweep. Reuse its scalar and
    /// centerline facts and recheck the width sign with terminal approximation
    /// disabled. An unresolved sign leaves [`TraceWidthClass::Unknown`] in
    /// the facts. Spacing checks still use the original full width.
    pub fn new(
        net: NetId,
        layer: TraceLayer,
        swept: SweptLineSegment,
        policy: PredicatePolicy,
    ) -> Self {
        let policy = policy.certified_only();
        let width_class = match real_sign_with_policy(swept.width(), policy) {
            Some(hyperreal::RealSign::Zero) => TraceWidthClass::Zero,
            Some(hyperreal::RealSign::Positive) => TraceWidthClass::Positive,
            _ => TraceWidthClass::Unknown,
        };
        let facts = PcbTraceFacts {
            exact: swept.facts().exact,
            width_class,
            axis_aligned: swept.centerline().facts().axis_aligned,
        };
        Self {
            net,
            layer,
            swept,
            facts,
        }
    }

    /// Return net identifier.
    pub const fn net(&self) -> NetId {
        self.net
    }

    /// Return trace layer.
    pub const fn layer(&self) -> TraceLayer {
        self.layer
    }

    /// Return swept trace geometry.
    pub const fn swept(&self) -> &SweptLineSegment {
        &self.swept
    }

    /// Return cached facts.
    pub const fn facts(&self) -> &PcbTraceFacts {
        &self.facts
    }
}

/// Outcome of one PCB spacing or board-containment rule.
///
/// A [trace report](TraceClearanceReport) can omit a numeric gap even
/// when the rule has a definite outcome. The [Specctra audit](crate::SpecctraRouteRuleTraceClearanceStatus)
/// distinguishes these outcomes from the absence of a matching rule.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ClearanceStatus {
    /// The pair is exempt by net or layer, including a layer outside a via span.
    NotApplicable,
    /// Participating copper or a drill keepout touches or overlaps the trace.
    /// Contact takes precedence over a spacing violation even at zero clearance.
    NoShortViolation,
    /// The geometry meets this rule, including equality at an allowed threshold.
    CertifiedClear,
    /// A spacing or board-containment requirement provably fails.
    ClearanceViolation,
    /// The check lacks required data or a proof, for example a drill diameter
    /// or a certified distance comparison.
    Unknown,
}

/// Report for one via drill to board-outline clearance check.
#[derive(Clone, Debug, PartialEq)]
pub struct DrillBoardClearanceReport {
    /// Classification status.
    pub status: ClearanceStatus,
    /// Signed drill-center margin before subtracting the radius. When present,
    /// this is the minimum on success or the first proved failure in edge order.
    pub axis_gap: Option<Real>,
    /// Whether the via had no drill diameter.
    pub missing_drill: bool,
}

/// Report for one pad to board-outline clearance check.
#[derive(Clone, Debug, PartialEq)]
pub struct PadBoardClearanceReport {
    /// Classification status.
    pub status: ClearanceStatus,
    /// Optional signed distance from copper to a rectangular board edge.
    /// A negative value means overhang. Success reports a proved minimum
    /// when available. A violation can report any proved failing margin.
    pub copper_gap: Option<Real>,
}

/// Result of checking a trace against other copper, a drill or a board.
#[derive(Clone, Debug, PartialEq)]
pub struct TraceClearanceReport {
    /// Classification status.
    pub status: ClearanceStatus,
    /// Relation between two trace centerlines when the pair check established one.
    pub centerline_intersection: Option<SegmentIntersection>,
    /// Optional centerline separation between traces, or the signed centerline
    /// margin for a rectangular board. The latter can be a failing edge
    /// witness. Neither measurement subtracts the trace radius.
    pub axis_gap: Option<Real>,
}

impl TraceClearanceReport {
    /// Returns whether this particular rule passed or did not apply to the pair.
    pub const fn is_certified_clear(&self) -> bool {
        matches!(
            self.status,
            ClearanceStatus::NotApplicable | ClearanceStatus::CertifiedClear
        )
    }
}

/// Check the closed, round-ended copper sweeps of two straight traces.
/// Same-net and different-layer pairs are exempt. For a nonnegative spacing
/// requirement, copper contact (including tangency) is a no-short violation.
/// A strictly positive copper gap equal to the required spacing passes.
/// The axial specialization can return the exact centerline gap. Other
/// disjoint segments use their minimum squared Euclidean distance. An
/// unresolved required decision yields [`ClearanceStatus::Unknown`].
pub fn check_trace_clearance(
    first: &PcbTrace,
    second: &PcbTrace,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let policy = policy.certified_only();
    if first.layer != second.layer || first.net == second.net {
        return TraceClearanceReport {
            status: ClearanceStatus::NotApplicable,
            centerline_intersection: None,
            axis_gap: None,
        };
    }

    let axis_gap = axis_aligned_gap(first.swept.centerline(), second.swept.centerline(), policy);
    if let Some(gap) = axis_gap.as_ref()
        && real_sign_with_policy(gap, policy) == Some(hyperreal::RealSign::Positive)
    {
        return trace_clearance_from_axis_gap(
            first,
            second,
            required_clearance,
            gap.clone(),
            Some(SegmentIntersection::Disjoint),
            policy,
        );
    }

    let centerline = classify_segment_intersection_with_facts(
        first.swept.centerline().start(),
        first.swept.centerline().end(),
        second.swept.centerline().start(),
        second.swept.centerline().end(),
        first.swept.centerline().facts().segment,
        second.swept.centerline().facts().segment,
        policy,
    )
    .value();

    if matches!(
        centerline,
        Some(
            SegmentIntersection::Proper
                | SegmentIntersection::EndpointTouch
                | SegmentIntersection::CollinearOverlap
                | SegmentIntersection::Identical
        )
    ) {
        return TraceClearanceReport {
            status: ClearanceStatus::NoShortViolation,
            centerline_intersection: centerline,
            axis_gap: Some(Real::zero()),
        };
    }

    match axis_gap {
        Some(gap) => trace_clearance_from_axis_gap(
            first,
            second,
            required_clearance,
            gap,
            centerline,
            policy,
        ),
        None if centerline == Some(SegmentIntersection::Disjoint) => {
            let Some(distance) = segment_segment_distance_squared(
                first.swept.centerline(),
                second.swept.centerline(),
                policy,
            ) else {
                return TraceClearanceReport {
                    status: ClearanceStatus::Unknown,
                    centerline_intersection: centerline,
                    axis_gap: None,
                };
            };
            let diameters = first.swept.width().clone() + second.swept.width().clone();
            TraceClearanceReport {
                centerline_intersection: centerline,
                ..classify_swept_distance(distance, &diameters, required_clearance, policy)
            }
        }
        None => TraceClearanceReport {
            status: ClearanceStatus::Unknown,
            centerline_intersection: centerline,
            axis_gap: None,
        },
    }
}

/// Compare twice the axial centerline distance with the sum of copper widths.
/// Only after proving a positive copper gap can equality certify the spacing rule.
fn trace_clearance_from_axis_gap(
    first: &PcbTrace,
    second: &PcbTrace,
    required_clearance: &Real,
    gap: Real,
    centerline_intersection: Option<SegmentIntersection>,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let doubled_gap = gap.clone() * Real::from(2);
    let diameters = first.swept.width().clone() + second.swept.width().clone();
    let status = match compare_reals(&doubled_gap, &diameters, policy).value() {
        Some(Ordering::Less | Ordering::Equal) => ClearanceStatus::NoShortViolation,
        Some(Ordering::Greater) => {
            let required = diameters + required_clearance.clone() * Real::from(2);
            match compare_reals(&doubled_gap, &required, policy).value() {
                Some(Ordering::Less) => ClearanceStatus::ClearanceViolation,
                Some(Ordering::Equal | Ordering::Greater) => ClearanceStatus::CertifiedClear,
                None => ClearanceStatus::Unknown,
            }
        }
        None => ClearanceStatus::Unknown,
    };
    TraceClearanceReport {
        status,
        centerline_intersection,
        axis_gap: Some(gap),
    }
}

/// Check same-layer different-net clearance between a trace and a circular pad.
///
/// Project the center onto the closed centerline, including its end caps.
/// For center distance `d`, trace width `w` and pad diameter `D`, contact
/// (`2d <= w + D`) violates the no-short rule. Otherwise a nonnegative
/// spacing `s` passes at `2d >= w + D + 2s`. Unresolved projections or
/// comparisons yield [unknown](ClearanceStatus::Unknown). This report
/// supplies neither an axis gap nor a centerline intersection.
pub fn check_trace_pad_clearance(
    trace: &PcbTrace,
    pad: &PcbCircularPad,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let policy = policy.certified_only();
    if trace.layer != pad.layer || trace.net == pad.net {
        return TraceClearanceReport {
            status: ClearanceStatus::NotApplicable,
            centerline_intersection: None,
            axis_gap: None,
        };
    }
    let Some(distance_squared) =
        trace_point_distance_squared(trace.swept.centerline(), pad.center(), policy)
    else {
        return TraceClearanceReport {
            status: ClearanceStatus::Unknown,
            centerline_intersection: None,
            axis_gap: None,
        };
    };
    let four_distance_squared = distance_squared * Real::from(4);
    let overlap_limit = trace.swept.width().clone() + pad.diameter().clone();
    let overlap_limit_squared = overlap_limit.clone() * overlap_limit;
    let clearance_limit = trace.swept.width().clone()
        + pad.diameter().clone()
        + required_clearance.clone() * Real::from(2);
    let clearance_limit_squared = clearance_limit.clone() * clearance_limit;

    let status = match compare_reals(&four_distance_squared, &overlap_limit_squared, policy).value()
    {
        Some(Ordering::Less | Ordering::Equal) => ClearanceStatus::NoShortViolation,
        Some(Ordering::Greater) => {
            match compare_reals(&four_distance_squared, &clearance_limit_squared, policy).value() {
                Some(Ordering::Less) => ClearanceStatus::ClearanceViolation,
                Some(Ordering::Equal | Ordering::Greater) => ClearanceStatus::CertifiedClear,
                None => ClearanceStatus::Unknown,
            }
        }
        None => ClearanceStatus::Unknown,
    };

    TraceClearanceReport {
        status,
        centerline_intersection: None,
        axis_gap: None,
    }
}

/// Apply [circular pad spacing](check_trace_pad_clearance) to the land.
/// A layer outside the span is exempt. If the land diameter cannot be
/// revalidated the result is unknown. Same-net copper is exempt.
pub fn check_trace_via_clearance(
    trace: &PcbTrace,
    via: &PcbViaStack,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    if !via.spans_layer(trace.layer()) {
        return TraceClearanceReport {
            status: ClearanceStatus::NotApplicable,
            centerline_intersection: None,
            axis_gap: None,
        };
    }
    let Ok(pad) = PcbCircularPad::new(
        via.net(),
        trace.layer(),
        via.center().clone(),
        via.land_diameter().clone(),
        policy,
    ) else {
        return unknown_clearance_report();
    };
    check_trace_pad_clearance(trace, &pad, required_clearance, policy)
}

/// Check a trace against the exact drill keepout of a via stack.
///
/// Outside the via span this rule is inapplicable. Inside, a missing or
/// unresolved drill diameter gives [unknown](ClearanceStatus::Unknown).
/// Otherwise apply [circular pad spacing](check_trace_pad_clearance) with
/// the hole diameter and via net, including the same-net exemption.
/// Plating intent and annular ring acceptance are separate fabrication checks.
pub fn check_trace_via_drill_clearance(
    trace: &PcbTrace,
    via: &PcbViaStack,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    if !via.spans_layer(trace.layer()) {
        return TraceClearanceReport {
            status: ClearanceStatus::NotApplicable,
            centerline_intersection: None,
            axis_gap: None,
        };
    }
    let Some(drill_diameter) = via.drill_diameter() else {
        return unknown_clearance_report();
    };
    let Ok(drill) = PcbCircularPad::new(
        via.net(),
        trace.layer(),
        via.center().clone(),
        drill_diameter.clone(),
        policy,
    ) else {
        return unknown_clearance_report();
    };
    check_trace_pad_clearance(trace, &drill, required_clearance, policy)
}

/// Check a straight trace against a closed axis-aligned rectangular pad.
///
/// Supply a nonnegative clearance. For different nets on the same layer,
/// compare the segment's squared distance to the rectangle with the squared
/// trace radius and the squared sum of radius and clearance. Copper contact
/// counts as a short. Equality at positive clearance passes. A missing
/// distance or unresolved comparison leaves the status unknown.
pub fn check_trace_rect_pad_clearance(
    trace: &PcbTrace,
    pad: &PcbRectPad,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let policy = policy.certified_only();
    if trace.layer != pad.layer || trace.net == pad.net {
        return TraceClearanceReport {
            status: ClearanceStatus::NotApplicable,
            centerline_intersection: None,
            axis_gap: None,
        };
    }
    let Some(distance_squared) = rect_pad_bounds(pad)
        .and_then(|bounds| segment_rect_distance_squared(trace.swept.centerline(), bounds, policy))
    else {
        return TraceClearanceReport {
            status: ClearanceStatus::Unknown,
            centerline_intersection: None,
            axis_gap: None,
        };
    };
    let four_distance_squared = distance_squared * Real::from(4);
    let overlap_limit = trace.swept.width().clone();
    let overlap_limit_squared = overlap_limit.clone() * overlap_limit;
    let clearance_limit = trace.swept.width().clone() + required_clearance.clone() * Real::from(2);
    let clearance_limit_squared = clearance_limit.clone() * clearance_limit;
    let status = match compare_reals(&four_distance_squared, &overlap_limit_squared, policy).value()
    {
        Some(Ordering::Less | Ordering::Equal) => ClearanceStatus::NoShortViolation,
        Some(Ordering::Greater) => {
            match compare_reals(&four_distance_squared, &clearance_limit_squared, policy).value() {
                Some(Ordering::Less) => ClearanceStatus::ClearanceViolation,
                Some(Ordering::Equal | Ordering::Greater) => ClearanceStatus::CertifiedClear,
                None => ClearanceStatus::Unknown,
            }
        }
        None => ClearanceStatus::Unknown,
    };
    TraceClearanceReport {
        status,
        centerline_intersection: None,
        axis_gap: None,
    }
}

/// Check a straight trace against a closed axis-aligned rounded rectangular pad.
///
/// For a participating pair, let `d` be the distance from the centerline
/// to the inner rectangle and `r` the sum of the trace and corner radii.
/// Contact at `d <= r` violates the no-short rule. Otherwise require
/// `d >= r + clearance` for the supplied nonnegative clearance.
/// The comparisons use squared doubled distances. Unresolved bounds,
/// distance or threshold decisions leave the verdict unknown.
pub fn check_trace_rounded_rect_pad_clearance(
    trace: &PcbTrace,
    pad: &PcbRoundedRectPad,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let policy = policy.certified_only();
    if trace.layer != pad.layer || trace.net == pad.net {
        return TraceClearanceReport {
            status: ClearanceStatus::NotApplicable,
            centerline_intersection: None,
            axis_gap: None,
        };
    }
    let Some(distance_squared) = rounded_rect_inner_bounds(pad)
        .and_then(|bounds| segment_rect_distance_squared(trace.swept.centerline(), bounds, policy))
    else {
        return TraceClearanceReport {
            status: ClearanceStatus::Unknown,
            centerline_intersection: None,
            axis_gap: None,
        };
    };
    let four_distance_squared = distance_squared * Real::from(4);
    let rounded_kernel_diameter = pad.corner_radius().clone() * Real::from(2);
    let overlap_limit = trace.swept.width().clone() + rounded_kernel_diameter.clone();
    let overlap_limit_squared = overlap_limit.clone() * overlap_limit;
    let clearance_limit = trace.swept.width().clone()
        + rounded_kernel_diameter
        + required_clearance.clone() * Real::from(2);
    let clearance_limit_squared = clearance_limit.clone() * clearance_limit;
    let status = match compare_reals(&four_distance_squared, &overlap_limit_squared, policy).value()
    {
        Some(Ordering::Less | Ordering::Equal) => ClearanceStatus::NoShortViolation,
        Some(Ordering::Greater) => {
            match compare_reals(&four_distance_squared, &clearance_limit_squared, policy).value() {
                Some(Ordering::Less) => ClearanceStatus::ClearanceViolation,
                Some(Ordering::Equal | Ordering::Greater) => ClearanceStatus::CertifiedClear,
                None => ClearanceStatus::Unknown,
            }
        }
        None => ClearanceStatus::Unknown,
    };
    TraceClearanceReport {
        status,
        centerline_intersection: None,
        axis_gap: None,
    }
}

/// Check a straight trace against a cardinally rotated rectangular pad.
///
/// Construct the [effective rectangle](PcbCardinalRectPad::effective_rect)
/// and apply [`check_trace_rect_pad_clearance`] with the same nonnegative
/// clearance and policy. Diagonal traces participate. If the effective
/// rectangle cannot be certified, return [`ClearanceStatus::Unknown`].
pub fn check_trace_cardinal_rect_pad_clearance(
    trace: &PcbTrace,
    pad: &PcbCardinalRectPad,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    match pad.effective_rect(policy) {
        Ok(rect) => check_trace_rect_pad_clearance(trace, &rect, required_clearance, policy),
        Err(_) => TraceClearanceReport {
            status: ClearanceStatus::Unknown,
            centerline_intersection: None,
            axis_gap: None,
        },
    }
}

/// Check exact clearance from a trace to an axis-aligned board outline.
///
/// The trace centerline must stay inside the rectangle shrunk by
/// `trace_width / 2 + required_clearance`. The implementation compares doubled
/// margins against `trace_width + 2 * clearance`. Supply nonnegative clearance.
/// Equality passes. The optional gap measures the undoubled centerline
/// margin, either the first proved violation or the certified minimum.
/// Unresolved endpoint extrema or an undecided rule without a proved
/// violation give [`ClearanceStatus::Unknown`].
pub fn check_trace_board_clearance(
    trace: &PcbTrace,
    board: &PcbBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let policy = policy.certified_only();
    let Some(min_x) = real_min(
        &trace.swept.centerline().start().x,
        &trace.swept.centerline().end().x,
        policy,
    ) else {
        return unknown_clearance_report();
    };
    let Some(max_x) = real_max(
        &trace.swept.centerline().start().x,
        &trace.swept.centerline().end().x,
        policy,
    ) else {
        return unknown_clearance_report();
    };
    let Some(min_y) = real_min(
        &trace.swept.centerline().start().y,
        &trace.swept.centerline().end().y,
        policy,
    ) else {
        return unknown_clearance_report();
    };
    let Some(max_y) = real_max(
        &trace.swept.centerline().start().y,
        &trace.swept.centerline().end().y,
        policy,
    ) else {
        return unknown_clearance_report();
    };

    let margins = [
        min_x.to_owned() - board.min().x.clone(),
        board.max().x.clone() - max_x.to_owned(),
        min_y.to_owned() - board.min().y.clone(),
        board.max().y.clone() - max_y.to_owned(),
    ];
    let required_doubled = trace.swept.width().clone() + required_clearance.clone() * Real::from(2);
    match classify_doubled_margins(&margins, &required_doubled, policy) {
        Some((status, margin)) => TraceClearanceReport {
            status,
            centerline_intersection: None,
            axis_gap: margin,
        },
        None => unknown_clearance_report(),
    }
}

/// Check exact clearance from a trace to a strictly convex board outline.
///
/// Let `A` be the edge determinant at a trace endpoint, signed positive
/// toward the interior, and `L` the edge length. The signed distance to
/// the supporting line is `A / L`. For nonnegative clearance, require
/// both `A >= 0` and `4 A² >= (trace_width + 2 clearance)² L²`.
/// The sign test excludes exterior points even when the square is large.
/// Convexity makes the two endpoint tests sufficient for the entire sweep.
/// The check visits at most two endpoints per edge and reports no numeric
/// gap. An unresolved comparison leaves the verdict unknown unless
/// another check proves a violation.
///
/// The triangle below has a sloping edge on `3x + 4y = 120`. Both trace
/// endpoints satisfy `3x + 4y = 95`, so the centerline sits five units
/// inside the edge. The width-two sweep leaves four units of clearance.
///
/// ```
/// use hyperlimit::{Point2, PredicatePolicy};
/// use hyperpath::{
///     ClearanceStatus, LinePathSegment, NetId, PcbConvexBoardOutline, PcbTrace,
///     SweptLineSegment, TraceLayer, check_trace_convex_board_clearance,
/// };
///
/// let policy = PredicatePolicy::STRICT;
/// let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
/// let board = PcbConvexBoardOutline::new(vec![p(0, 0), p(40, 0), p(0, 30)], policy)?;
/// let line = LinePathSegment::new(p(13, 14), p(17, 11), policy)?;
/// let copper = SweptLineSegment::new(line, 2.into(), policy)?;
/// let trace = PcbTrace::new(NetId(1), TraceLayer(0), copper, policy);
/// let check = |gap: i32| check_trace_convex_board_clearance(&trace, &board, &gap.into(), policy);
/// assert_eq!(check(4).status, ClearanceStatus::CertifiedClear);
/// assert_eq!(check(5).status, ClearanceStatus::ClearanceViolation);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub fn check_trace_convex_board_clearance(
    trace: &PcbTrace,
    board: &PcbConvexBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let policy = policy.certified_only();
    let required_doubled = trace.swept.width().clone() + required_clearance.clone() * Real::from(2);
    let required_squared = required_doubled.clone() * required_doubled;
    let mut status = ClearanceStatus::CertifiedClear;
    for edge_index in 0..board.vertices.len() {
        let edge_start = &board.vertices[edge_index];
        let edge_end = &board.vertices[(edge_index + 1) % board.vertices.len()];
        let edge_length_squared = squared_distance_points(edge_start, edge_end);
        for point in [
            trace.swept.centerline().start(),
            trace.swept.centerline().end(),
        ] {
            let signed = oriented_edge_side(edge_start, edge_end, point, board.orientation);
            match compare_reals(&signed, &Real::zero(), policy).value() {
                Some(Ordering::Less) => {
                    return TraceClearanceReport {
                        status: ClearanceStatus::ClearanceViolation,
                        centerline_intersection: None,
                        axis_gap: None,
                    };
                }
                Some(Ordering::Equal | Ordering::Greater) => {}
                None => status = ClearanceStatus::Unknown,
            }
            let lhs = signed.clone() * signed * Real::from(4);
            let rhs = required_squared.clone() * edge_length_squared.clone();
            match compare_reals(&lhs, &rhs, policy).value() {
                Some(Ordering::Less) => {
                    return TraceClearanceReport {
                        status: ClearanceStatus::ClearanceViolation,
                        centerline_intersection: None,
                        axis_gap: None,
                    };
                }
                Some(Ordering::Equal | Ordering::Greater) => {}
                None => status = ClearanceStatus::Unknown,
            }
        }
    }
    TraceClearanceReport {
        status,
        centerline_intersection: None,
        axis_gap: None,
    }
}

/// Check exact clearance from a straight trace to a simple orthogonal board.
///
/// The centerline endpoints must be inside or on the retained simple polygon,
/// and the open segment between distinct endpoints must be strictly inside.
/// Crossing, running along an edge or touching a vertex in the open segment
/// fails even at zero required separation. An exact midpoint distinguishes an
/// interior chord from an exterior one once open-segment contacts are excluded.
/// The squared distance to every board edge must be at least
/// `(trace_width / 2 + clearance)^2`. Supply a nonnegative clearance.
/// Axial traces use coordinate gaps. For disjoint diagonal traces, test
/// both pairs of endpoints against the opposite segment. An undecided check
/// leaves the status unknown unless another check proves a violation.
/// A constant number of scans visits the retained contour. Scalar refinement
/// costs depend on the coordinates and the predicate policy.
pub fn check_trace_orthogonal_board_clearance(
    trace: &PcbTrace,
    board: &PcbOrthogonalBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let policy = policy.certified_only();
    let mut status = ClearanceStatus::CertifiedClear;
    let mut has_inside_endpoint = false;
    for point in [
        trace.swept.centerline().start(),
        trace.swept.centerline().end(),
    ] {
        match classify_point_in_orthogonal_polygon(point, board.vertices(), policy) {
            Some(OrthogonalPointLocation::Inside) => has_inside_endpoint = true,
            Some(OrthogonalPointLocation::Boundary) => {}
            Some(OrthogonalPointLocation::Outside) => {
                return TraceClearanceReport {
                    status: ClearanceStatus::ClearanceViolation,
                    centerline_intersection: None,
                    axis_gap: None,
                };
            }
            None => status = ClearanceStatus::Unknown,
        }
    }

    let trace_segment = trace.swept.centerline();
    let required_doubled = trace.swept.width().clone() + required_clearance.clone() * Real::from(2);
    // Axial gaps are compared at twice their length. Hyperlimit takes
    // the actual squared distance threshold for point projections.
    let axial = trace_segment.facts().axis_aligned.is_some();
    let limit = if axial {
        required_doubled
    } else {
        Real::average_pair(&required_doubled, &Real::zero())
    };
    let required_squared = limit.clone() * limit;
    for edge_index in 0..board.vertices.len() {
        let Ok(edge) = LinePathSegment::new(
            board.vertices[edge_index].clone(),
            board.vertices[(edge_index + 1) % board.vertices.len()].clone(),
            policy,
        ) else {
            status = ClearanceStatus::Unknown;
            continue;
        };
        let intersection = classify_segment_intersection_with_facts(
            trace_segment.start(),
            trace_segment.end(),
            edge.start(),
            edge.end(),
            trace_segment.facts().segment,
            edge.facts().segment,
            policy,
        )
        .value();
        match intersection {
            Some(
                SegmentIntersection::Proper
                | SegmentIntersection::CollinearOverlap
                | SegmentIntersection::Identical,
            ) => {
                return TraceClearanceReport {
                    status: ClearanceStatus::ClearanceViolation,
                    centerline_intersection: None,
                    axis_gap: None,
                };
            }
            Some(SegmentIntersection::EndpointTouch) => {
                match contact_at_trace_end(trace_segment, &edge, policy) {
                    Some(true) => {}
                    Some(false) => {
                        status = ClearanceStatus::ClearanceViolation;
                        break;
                    }
                    None => status = ClearanceStatus::Unknown,
                }
            }
            Some(SegmentIntersection::Disjoint) => {}
            None => status = ClearanceStatus::Unknown,
        }
        let meets_spacing = if axial {
            axis_aligned_segment_segment_distance_squared(trace_segment, &edge, policy)
                .and_then(|d| {
                    compare_reals(&(d * Real::from(4)), &required_squared, policy).value()
                })
                .map(|order| order != Ordering::Less)
        } else {
            diagonal_edge_meets_spacing(
                trace_segment,
                &edge,
                intersection,
                &required_squared,
                policy,
            )
        };
        match meets_spacing {
            Some(false) => {
                status = ClearanceStatus::ClearanceViolation;
                break;
            }
            Some(true) => {}
            None => status = ClearanceStatus::Unknown,
        }
    }
    if !has_inside_endpoint && status != ClearanceStatus::ClearanceViolation {
        // With no open-segment boundary contacts, the open chord lies in one
        // component of the boundary complement. Two boundary endpoints alone
        // do not identify that component in a concave board.
        let midpoint = Point2::new(
            Real::average_pair(&trace_segment.start().x, &trace_segment.end().x),
            Real::average_pair(&trace_segment.start().y, &trace_segment.end().y),
        );
        match classify_point_in_orthogonal_polygon(&midpoint, board.vertices(), policy) {
            Some(OrthogonalPointLocation::Outside) => status = ClearanceStatus::ClearanceViolation,
            Some(OrthogonalPointLocation::Inside | OrthogonalPointLocation::Boundary) => {}
            None => status = ClearanceStatus::Unknown,
        }
    }
    TraceClearanceReport {
        status,
        centerline_intersection: None,
        axis_gap: None,
    }
}

/// Check exact clearance from a circular pad to an axis-aligned board outline.
///
/// Compare twice each signed center margin with `diameter + 2 * clearance`
/// for a nonnegative clearance. Equality passes. When available, the
/// reported copper gap subtracts the radius from the minimum center
/// margin on success or from the first proved failing margin on rejection.
/// An undecided comparison with no proved violation leaves the rule unknown.
pub fn check_circular_pad_board_clearance(
    pad: &PcbCircularPad,
    board: &PcbBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> PadBoardClearanceReport {
    let policy = policy.certified_only();
    let margins = [
        pad.center().x.clone() - board.min().x.clone(),
        board.max().x.clone() - pad.center().x.clone(),
        pad.center().y.clone() - board.min().y.clone(),
        board.max().y.clone() - pad.center().y.clone(),
    ];
    let required_doubled = pad.diameter().clone() + required_clearance.clone() * Real::from(2);
    let Some((status, minimum_center_margin)) =
        classify_doubled_margins(&margins, &required_doubled, policy)
    else {
        return unknown_pad_board_report();
    };
    let copper_gap = minimum_center_margin.and_then(|margin| {
        (pad.diameter().clone() / Real::from(2))
            .ok()
            .map(|radius| margin - radius)
    });
    PadBoardClearanceReport { status, copper_gap }
}

/// Check exact clearance from an axis-aligned rectangular pad to a board.
///
/// Compare the four signed copper-edge margins to a nonnegative requirement.
/// A violation reports the first failing margin. Success includes the minimum
/// when its order is certified. Unavailable bounds or an undecided comparison
/// against the rule without a proved violation leave the status unknown.
pub fn check_rect_pad_board_clearance(
    pad: &PcbRectPad,
    board: &PcbBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> PadBoardClearanceReport {
    let policy = policy.certified_only();
    let Some((min_x, max_x, min_y, max_y)) = rect_pad_bounds(pad) else {
        return unknown_pad_board_report();
    };
    let margins = [
        min_x - board.min().x.clone(),
        board.max().x.clone() - max_x,
        min_y - board.min().y.clone(),
        board.max().y.clone() - max_y,
    ];
    pad_margin_report(&margins, required_clearance, policy)
}

/// Check exact clearance from an axis-aligned rounded rectangular pad to a board.
///
/// The corner arcs reach the same four board-axis extrema as the outer
/// rectangle. Compare those margins with a nonnegative clearance using
/// the [rectangular pad rule](check_rect_pad_board_clearance). The corner
/// radius matters separately for [trace spacing](check_trace_rounded_rect_pad_clearance).
pub fn check_rounded_rect_pad_board_clearance(
    pad: &PcbRoundedRectPad,
    board: &PcbBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> PadBoardClearanceReport {
    let policy = policy.certified_only();
    let Some((min_x, max_x, min_y, max_y)) = rounded_rect_outer_bounds(pad) else {
        return unknown_pad_board_report();
    };
    let margins = [
        min_x - board.min().x.clone(),
        board.max().x.clone() - max_x,
        min_y - board.min().y.clone(),
        board.max().y.clone() - max_y,
    ];
    pad_margin_report(&margins, required_clearance, policy)
}

/// Check exact clearance from a cardinally rotated rectangular pad to a board.
///
/// Revalidate the rotated extents and apply [`check_rect_pad_board_clearance`]
/// with the supplied nonnegative clearance. Failed conversion leaves the
/// status unknown and the gap absent.
pub fn check_cardinal_rect_pad_board_clearance(
    pad: &PcbCardinalRectPad,
    board: &PcbBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> PadBoardClearanceReport {
    match pad.effective_rect(policy) {
        Ok(rect) => check_rect_pad_board_clearance(&rect, board, required_clearance, policy),
        Err(_) => unknown_pad_board_report(),
    }
}

/// Check exact drill clearance from a via to an axis-aligned board outline.
///
/// Require each signed center margin to reach the drill radius plus the
/// nonnegative clearance. A missing drill gives [`ClearanceStatus::Unknown`]
/// with `missing_drill` set. Otherwise an undecided margin can leave the
/// status unknown unless another edge fails. The optional witness measures
/// from the drill center, even when the land extends past the edge.
pub fn check_via_drill_board_clearance(
    via: &PcbViaStack,
    board: &PcbBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> DrillBoardClearanceReport {
    let policy = policy.certified_only();
    let Some(drill_diameter) = via.drill_diameter() else {
        return DrillBoardClearanceReport {
            status: ClearanceStatus::Unknown,
            axis_gap: None,
            missing_drill: true,
        };
    };
    let margins = [
        via.center().x.clone() - board.min().x.clone(),
        board.max().x.clone() - via.center().x.clone(),
        via.center().y.clone() - board.min().y.clone(),
        board.max().y.clone() - via.center().y.clone(),
    ];
    let required_doubled = drill_diameter.clone() + required_clearance.clone() * Real::from(2);
    let Some((status, minimum_margin)) =
        classify_doubled_margins(&margins, &required_doubled, policy)
    else {
        return DrillBoardClearanceReport {
            status: ClearanceStatus::Unknown,
            axis_gap: None,
            missing_drill: false,
        };
    };
    DrillBoardClearanceReport {
        status,
        axis_gap: minimum_margin,
        missing_drill: false,
    }
}

/// Return an undecided edge rule without a copper-margin witness.
fn unknown_pad_board_report() -> PadBoardClearanceReport {
    PadBoardClearanceReport {
        status: ClearanceStatus::Unknown,
        copper_gap: None,
    }
}

/// For parallel axial segments require overlapping longitudinal projections.
/// For perpendicular ones require a zero projection gap on at least one axis.
/// Return the exact transverse gap or `None` to defer to segment predicates.
fn axis_aligned_gap(
    first: &LinePathSegment,
    second: &LinePathSegment,
    policy: PredicatePolicy,
) -> Option<Real> {
    match (first.facts().axis_aligned, second.facts().axis_aligned) {
        (Some(Axis::X), Some(Axis::X))
            if intervals_overlap(
                &first.start().x,
                &first.end().x,
                &second.start().x,
                &second.end().x,
                policy,
            )? =>
        {
            coordinate_gap(&first.start().y, &second.start().y, policy)
        }
        (Some(Axis::Y), Some(Axis::Y))
            if intervals_overlap(
                &first.start().y,
                &first.end().y,
                &second.start().y,
                &second.end().y,
                policy,
            )? =>
        {
            coordinate_gap(&first.start().x, &second.start().x, policy)
        }
        (Some(Axis::X), Some(Axis::Y)) | (Some(Axis::Y), Some(Axis::X)) => {
            // A zero gap on one axis makes the other gap the full distance.
            // With two positive gaps the closest pair lies at the endpoints.
            let x_gap = interval_gap(
                &first.start().x,
                &first.end().x,
                &second.start().x,
                &second.end().x,
                policy,
            )?;
            let y_gap = interval_gap(
                &first.start().y,
                &first.end().y,
                &second.start().y,
                &second.end().y,
                policy,
            )?;
            if real_sign_with_policy(&x_gap, policy) == Some(hyperreal::RealSign::Zero) {
                Some(y_gap)
            } else if real_sign_with_policy(&y_gap, policy) == Some(hyperreal::RealSign::Zero) {
                Some(x_gap)
            } else {
                None
            }
        }
        _ => None,
    }
}

/// Return an undecided trace rule with neither a distance nor an intersection witness.
fn unknown_clearance_report() -> TraceClearanceReport {
    TraceClearanceReport {
        status: ClearanceStatus::Unknown,
        centerline_intersection: None,
        axis_gap: None,
    }
}

/// Check center margins against a diameter-based rule while retaining the witness in length units.
fn classify_doubled_margins(
    margins: &[Real; 4],
    required: &Real,
    policy: PredicatePolicy,
) -> Option<(ClearanceStatus, Option<Real>)> {
    classify_margins(margins, policy, |margin| {
        compare_reals(&(margin.clone() * Real::from(2)), required, policy).value()
    })
}

/// Sum oriented edge determinants, closing the walk from its last vertex to its first.
fn polygon_signed_area_twice(vertices: &[Point2]) -> Real {
    let mut area = Real::zero();
    for index in 0..vertices.len() {
        let current = &vertices[index];
        let next = &vertices[(index + 1) % vertices.len()];
        area = area + current.x.clone() * next.y.clone() - next.x.clone() * current.y.clone();
    }
    area
}

/// Require a nonzero turn matching the winding at every vertex. Simplicity is checked separately.
fn validate_strict_convexity(
    vertices: &[Point2],
    orientation: BoardContourOrientation,
    policy: PredicatePolicy,
) -> Result<(), BoardContourError> {
    for index in 0..vertices.len() {
        let previous = &vertices[index];
        let current = &vertices[(index + 1) % vertices.len()];
        let next = &vertices[(index + 2) % vertices.len()];
        let cross = edge_cross(previous, current, next);
        let expected = match orientation {
            BoardContourOrientation::CounterClockwise => Ordering::Greater,
            BoardContourOrientation::Clockwise => Ordering::Less,
        };
        match compare_reals(&cross, &Real::zero(), policy).value() {
            Some(Ordering::Equal) => return Err(BoardContourError::CollinearEdge),
            Some(ordering) if ordering == expected => {}
            Some(_) => return Err(BoardContourError::NonConvex),
            None => return Err(BoardContourError::UnknownOrientation),
        }
    }
    Ok(())
}

/// Require every consecutive pair, including the closing edge, to define a nonzero horizontal or vertical segment.
fn validate_orthogonal_edges(
    vertices: &[Point2],
    policy: PredicatePolicy,
) -> Result<(), BoardContourError> {
    for index in 0..vertices.len() {
        let start = &vertices[index];
        let end = &vertices[(index + 1) % vertices.len()];
        let same_x = compare_reals(&start.x, &end.x, policy)
            .value()
            .ok_or(BoardContourError::UnknownOrientation)?
            == Ordering::Equal;
        let same_y = compare_reals(&start.y, &end.y, policy)
            .value()
            .ok_or(BoardContourError::UnknownOrientation)?
            == Ordering::Equal;
        match (same_x, same_y) {
            (true, true) => return Err(BoardContourError::CollinearEdge),
            (true, false) | (false, true) => {}
            (false, false) => return Err(BoardContourError::NonOrthogonal),
        }
    }
    Ok(())
}

/// Reject intersections between nonadjacent edges of a closed vertex walk.
/// Edge construction or incidence can fail when coordinate order is unresolved.
pub(super) fn validate_simple_polygon_edges(
    vertices: &[Point2],
    policy: PredicatePolicy,
) -> Result<(), BoardContourError> {
    let edges = polygon_edges(vertices, policy)?;
    for first in 0..edges.len() {
        for second in (first + 1)..edges.len() {
            if polygon_edges_are_adjacent(first, second, edges.len()) {
                continue;
            }
            let intersection = classify_segment_intersection_with_facts(
                edges[first].start(),
                edges[first].end(),
                edges[second].start(),
                edges[second].end(),
                edges[first].facts().segment,
                edges[second].facts().segment,
                policy,
            )
            .value()
            .ok_or(BoardContourError::UnknownOrientation)?;
            if !matches!(intersection, SegmentIntersection::Disjoint) {
                return Err(BoardContourError::SelfIntersecting);
            }
        }
    }
    Ok(())
}

/// Construct consecutive closed-walk segments, including the last-to-first edge. Unresolved endpoint order prevents construction.
fn polygon_edges(
    vertices: &[Point2],
    policy: PredicatePolicy,
) -> Result<Vec<LinePathSegment>, BoardContourError> {
    (0..vertices.len())
        .map(|index| {
            LinePathSegment::new(
                vertices[index].clone(),
                vertices[(index + 1) % vertices.len()].clone(),
                policy,
            )
            .map_err(|_| BoardContourError::UnknownOrientation)
        })
        .collect()
}

/// Test whether two distinct increasing edge indices share a vertex, including the closing vertex.
fn polygon_edges_are_adjacent(first: usize, second: usize, edge_count: usize) -> bool {
    first + 1 == second || (first == 0 && second + 1 == edge_count)
}

/// Location relative to the closed rectilinear board contour.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum OrthogonalPointLocation {
    /// A ray from the point crosses the boundary an odd number of times.
    Inside,
    /// The point lies on a retained edge or vertex.
    Boundary,
    /// The point is off the boundary and has even crossing parity.
    Outside,
}

/// Test boundary incidence first, then count vertical crossings to the right using a lower-inclusive, upper-exclusive height interval.
fn classify_point_in_orthogonal_polygon(
    point: &Point2,
    vertices: &[Point2],
    policy: PredicatePolicy,
) -> Option<OrthogonalPointLocation> {
    let mut inside = false;
    for index in 0..vertices.len() {
        let start = &vertices[index];
        let end = &vertices[(index + 1) % vertices.len()];
        if point_on_axis_aligned_segment(point, start, end, policy)? {
            return Some(OrthogonalPointLocation::Boundary);
        }
        if compare_reals(&start.x, &end.x, policy).value()? != Ordering::Equal {
            continue;
        }
        let y_min = real_min(&start.y, &end.y, policy)?;
        let y_max = real_max(&start.y, &end.y, policy)?;
        let crosses_lower = !matches!(
            compare_reals(&point.y, y_min, policy).value()?,
            Ordering::Less
        );
        let crosses_upper = matches!(
            compare_reals(&point.y, y_max, policy).value()?,
            Ordering::Less
        );
        let right_of_point = matches!(
            compare_reals(&start.x, &point.x, policy).value()?,
            Ordering::Greater
        );
        if crosses_lower && crosses_upper && right_of_point {
            inside = !inside;
        }
    }
    Some(if inside {
        OrthogonalPointLocation::Inside
    } else {
        OrthogonalPointLocation::Outside
    })
}

/// For disjoint planar segments a closest pair includes an endpoint.
/// Test the four candidates directly, without ordering them or dividing by
/// squared length. When incidence is unresolved, a close endpoint still
/// proves a violation, but passing all four tests cannot exclude a crossing.
/// The caller has already rejected crossings and overlaps.
fn diagonal_edge_meets_spacing(
    trace: &LinePathSegment,
    edge: &LinePathSegment,
    intersection: Option<SegmentIntersection>,
    required_squared: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    if required_squared
        .exact_rational_ref()
        .is_some_and(|r| r.is_zero())
    {
        return Some(true);
    }
    if intersection == Some(SegmentIntersection::EndpointTouch) {
        return compare_reals(&Real::zero(), required_squared, policy)
            .value()
            .map(|order| order != Ordering::Less);
    }
    let mut meets_spacing = intersection.map(|_| true);
    for (point, segment) in [
        (trace.start(), edge),
        (trace.end(), edge),
        (edge.start(), trace),
        (edge.end(), trace),
    ] {
        match compare_point_segment2_distance_squared(
            point,
            segment.start(),
            segment.end(),
            required_squared,
            policy,
        )
        .value()
        {
            Some(Ordering::Less) => return Some(false),
            Some(Ordering::Equal | Ordering::Greater) => {}
            None => meets_spacing = None,
        }
    }
    meets_spacing
}

/// Locate a singleton contact already certified between a trace and a board edge.
/// Only the edge needs axial alignment. A true result proves contact at a
/// trace endpoint. A false result places the contact in the open segment.
fn contact_at_trace_end(
    trace: &LinePathSegment,
    edge: &LinePathSegment,
    policy: PredicatePolicy,
) -> Option<bool> {
    let mut result = Some(false);
    for endpoint in [trace.start(), trace.end()] {
        match point_on_axis_aligned_segment(endpoint, edge.start(), edge.end(), policy) {
            Some(true) => return Some(true),
            Some(false) => {}
            None => result = None,
        }
    }
    result
}

/// Test incidence on a horizontal or vertical closed segment by equality on one axis and containment on the other.
fn point_on_axis_aligned_segment(
    point: &Point2,
    start: &Point2,
    end: &Point2,
    policy: PredicatePolicy,
) -> Option<bool> {
    let same_x = compare_reals(&start.x, &end.x, policy).value()? == Ordering::Equal;
    let same_y = compare_reals(&start.y, &end.y, policy).value()? == Ordering::Equal;
    if same_x {
        let point_same_x = compare_reals(&point.x, &start.x, policy).value()? == Ordering::Equal;
        return Some(point_same_x && interval_contains_point(&start.y, &end.y, &point.y, policy)?);
    }
    if same_y {
        let point_same_y = compare_reals(&point.y, &start.y, policy).value()? == Ordering::Equal;
        return Some(point_same_y && interval_contains_point(&start.x, &end.x, &point.x, policy)?);
    }
    Some(false)
}

/// Return the edge determinant with sign chosen so a point strictly inside the supporting half-plane has positive value.
fn oriented_edge_side(
    edge_start: &Point2,
    edge_end: &Point2,
    point: &Point2,
    orientation: BoardContourOrientation,
) -> Real {
    let cross = edge_cross(edge_start, edge_end, point);
    match orientation {
        BoardContourOrientation::CounterClockwise => cross,
        BoardContourOrientation::Clockwise => -cross,
    }
}

/// Compute the signed determinant of the displacements from the first point to the other two.
fn edge_cross(a: &Point2, b: &Point2, c: &Point2) -> Real {
    let ab_x = b.x.clone() - a.x.clone();
    let ab_y = b.y.clone() - a.y.clone();
    let ac_x = c.x.clone() - a.x.clone();
    let ac_y = c.y.clone() - a.y.clone();
    ab_x * ac_y - ab_y * ac_x
}

/// Sum the squared coordinate differences without extracting a square root.
pub(crate) fn squared_distance_points(a: &Point2, b: &Point2) -> Real {
    let dx = b.x.clone() - a.x.clone();
    let dy = b.y.clone() - a.y.clone();
    dx.clone() * dx + dy.clone() * dy
}

/// Check whether two closed coordinate projections share a point, accepting either endpoint order.
fn intervals_overlap(
    a0: &Real,
    a1: &Real,
    b0: &Real,
    b1: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    let lower = real_max(real_min(a0, a1, policy)?, real_min(b0, b1, policy)?, policy)?;
    let upper = real_min(real_max(a0, a1, policy)?, real_max(b0, b1, policy)?, policy)?;
    Some(!matches!(
        compare_reals(lower, upper, policy).value()?,
        Ordering::Greater
    ))
}

/// Order the two endpoints and test the closed interval, including singleton intervals.
fn interval_contains_point(
    a0: &Real,
    a1: &Real,
    point: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    let min = real_min(a0, a1, policy)?;
    let max = real_max(a0, a1, policy)?;
    Some(
        !matches!(compare_reals(point, min, policy).value()?, Ordering::Less)
            && !matches!(
                compare_reals(point, max, policy).value()?,
                Ordering::Greater
            ),
    )
}

/// Return zero for intersecting closed intervals and the distance between their nearest ends otherwise.
fn interval_gap(
    a0: &Real,
    a1: &Real,
    b0: &Real,
    b1: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    if intervals_overlap(a0, a1, b0, b1, policy)? {
        return Some(Real::zero());
    }
    let a_max = real_max(a0, a1, policy)?;
    let b_min = real_min(b0, b1, policy)?;
    if compare_reals(a_max, b_min, policy).value()? == Ordering::Less {
        return Some(b_min.clone() - a_max.clone());
    }
    let b_max = real_max(b0, b1, policy)?;
    let a_min = real_min(a0, a1, policy)?;
    Some(a_min.clone() - b_max.clone())
}

/// Subtract the smaller coordinate from the larger once their order is established.
fn coordinate_gap(first: &Real, second: &Real, policy: PredicatePolicy) -> Option<Real> {
    match compare_reals(first, second, policy).value()? {
        Ordering::Less | Ordering::Equal => Some(second.clone() - first.clone()),
        Ordering::Greater => Some(first.clone() - second.clone()),
    }
}

/// Use longitudinal and transverse gaps on an axial trace. Otherwise project
/// onto the closed segment. Either path can leave a required order unresolved.
fn trace_point_distance_squared(
    segment: &LinePathSegment,
    point: &Point2,
    policy: PredicatePolicy,
) -> Option<Real> {
    let (axis_gap, cross_gap) = match segment.facts().axis_aligned {
        Some(Axis::X) => (
            interval_point_gap(&segment.start().x, &segment.end().x, &point.x, policy)?,
            coordinate_gap(&segment.start().y, &point.y, policy)?,
        ),
        Some(Axis::Y) => (
            interval_point_gap(&segment.start().y, &segment.end().y, &point.y, policy)?,
            coordinate_gap(&segment.start().x, &point.x, policy)?,
        ),
        None => return point_segment_distance_squared(point, segment, policy),
    };
    Some(Real::signed_product_sum(
        [true, true],
        [[&axis_gap, &axis_gap], [&cross_gap, &cross_gap]],
    ))
}

/// Return zero inside the closed projection or the distance to its nearer endpoint outside.
fn interval_point_gap(a0: &Real, a1: &Real, point: &Real, policy: PredicatePolicy) -> Option<Real> {
    let min = real_min(a0, a1, policy)?;
    let max = real_max(a0, a1, policy)?;
    if compare_reals(point, min, policy).value()? == Ordering::Less {
        return Some(min.clone() - point.clone());
    }
    if compare_reals(point, max, policy).value()? == Ordering::Greater {
        return Some(point.clone() - max.clone());
    }
    Some(Real::zero())
}

/// Measure squared distance to a closed axis-aligned rectangle, including a collapsed line or point.
/// Independent projection gaps give the Euclidean distance for an axis-aligned segment.
/// A diagonal needs containment, edge incidence, and the nearest disjoint edge distance.
pub(crate) fn segment_rect_distance_squared(
    segment: &LinePathSegment,
    (min_x, max_x, min_y, max_y): (Real, Real, Real, Real),
    policy: PredicatePolicy,
) -> Option<Real> {
    if segment.facts().axis_aligned.is_some() {
        let x_gap = interval_gap(&segment.start().x, &segment.end().x, &min_x, &max_x, policy)?;
        let y_gap = interval_gap(&segment.start().y, &segment.end().y, &min_y, &max_y, policy)?;
        return Some(Real::signed_product_sum(
            [true, true],
            [[&x_gap, &x_gap], [&y_gap, &y_gap]],
        ));
    }
    if interval_contains_point(&min_x, &max_x, &segment.start().x, policy)?
        && interval_contains_point(&min_y, &max_y, &segment.start().y, policy)?
    {
        return Some(Real::zero());
    }
    let corners = [
        Point2::new(min_x.clone(), min_y.clone()),
        Point2::new(max_x.clone(), min_y),
        Point2::new(max_x, max_y.clone()),
        Point2::new(min_x, max_y),
    ];
    let mut minimum = None;
    for edge in crate::pcb_shared::polygon_edges(&corners, policy)? {
        let intersection = classify_segment_intersection_with_facts(
            segment.start(),
            segment.end(),
            edge.start(),
            edge.end(),
            segment.facts().segment,
            edge.facts().segment,
            policy,
        )
        .value()?;
        if intersection != SegmentIntersection::Disjoint {
            return Some(Real::zero());
        }
        update_minimum_distance(
            &mut minimum,
            segment_segment_distance_squared(segment, &edge, policy)?,
            policy,
        )
        .ok()?;
    }
    minimum
}

/// Measure squared Euclidean distance from the two projection gaps when both segments are axis-aligned.
fn axis_aligned_segment_segment_distance_squared(
    first: &LinePathSegment,
    second: &LinePathSegment,
    policy: PredicatePolicy,
) -> Option<Real> {
    if first.facts().axis_aligned.is_none() || second.facts().axis_aligned.is_none() {
        return None;
    }
    let x_gap = interval_gap(
        &first.start().x,
        &first.end().x,
        &second.start().x,
        &second.end().x,
        policy,
    )?;
    let y_gap = interval_gap(
        &first.start().y,
        &first.end().y,
        &second.start().y,
        &second.end().y,
        policy,
    )?;
    Some(Real::signed_product_sum(
        [true, true],
        [[&x_gap, &x_gap], [&y_gap, &y_gap]],
    ))
}

/// Compute minimum and maximum x followed by minimum and maximum y from the full pad dimensions.
fn rect_pad_bounds(pad: &PcbRectPad) -> Option<(Real, Real, Real, Real)> {
    let half_width = (pad.width().clone() / Real::from(2)).ok()?;
    let half_height = (pad.height().clone() / Real::from(2)).ok()?;
    Some((
        pad.center().x.clone() - half_width.clone(),
        pad.center().x.clone() + half_width,
        pad.center().y.clone() - half_height.clone(),
        pad.center().y.clone() + half_height,
    ))
}

/// Compute the four axial copper extrema from the full outer dimensions of the rounded pad.
fn rounded_rect_outer_bounds(pad: &PcbRoundedRectPad) -> Option<(Real, Real, Real, Real)> {
    let half_width = (pad.width().clone() / Real::from(2)).ok()?;
    let half_height = (pad.height().clone() / Real::from(2)).ok()?;
    Some((
        pad.center().x.clone() - half_width.clone(),
        pad.center().x.clone() + half_width,
        pad.center().y.clone() - half_height.clone(),
        pad.center().y.clone() + half_height,
    ))
}

/// Inset the outer half-extents by the corner radius to recover the rectangle swept by the corner disk.
fn rounded_rect_inner_bounds(pad: &PcbRoundedRectPad) -> Option<(Real, Real, Real, Real)> {
    let half_width = (pad.width().clone() / Real::from(2)).ok()?;
    let half_height = (pad.height().clone() / Real::from(2)).ok()?;
    let inner_half_width = half_width - pad.corner_radius().clone();
    let inner_half_height = half_height - pad.corner_radius().clone();
    Some((
        pad.center().x.clone() - inner_half_width.clone(),
        pad.center().x.clone() + inner_half_width,
        pad.center().y.clone() - inner_half_height.clone(),
        pad.center().y.clone() + inner_half_height,
    ))
}

/// Borrow the smaller operand, selecting the left on equality. An unresolved order yields no selection.
pub(crate) fn real_min<'a>(
    left: &'a Real,
    right: &'a Real,
    policy: PredicatePolicy,
) -> Option<&'a Real> {
    match compare_reals(left, right, policy).value()? {
        Ordering::Less | Ordering::Equal => Some(left),
        Ordering::Greater => Some(right),
    }
}

/// Borrow the larger operand, selecting the right on equality. An unresolved order yields no selection.
pub(crate) fn real_max<'a>(
    left: &'a Real,
    right: &'a Real,
    policy: PredicatePolicy,
) -> Option<&'a Real> {
    match compare_reals(left, right, policy).value()? {
        Ordering::Less | Ordering::Equal => Some(right),
        Ordering::Greater => Some(left),
    }
}
