//! Exact rectangular stock, contour and deposition planning.
//!
//! These operations require certified comparisons, even when the caller
//! permits a terminal approximation. Closed rectangles include zero
//! extents. Subtraction retains contact in its report and keeps only
//! positive-area pieces as material. A stopped schedule can retain a
//! certified prefix. Check its stop reason before using it as a complete
//! plan. Count limits do not bound expression size, allocation or total
//! work. The plans do not certify cutter clearance or process safety.

use std::cmp::Ordering;

use hyperlimit::{
    Point2, PredicatePolicy, Sign, classify_real_sign, closed_intervals_intersect, compare_reals,
    point2_equal, real_max, real_min,
};
use hyperreal::{Real, RealExactSetFacts};

mod pocket_link;
mod rest;

/// Identify a failed ring schedule, comparison or connector endpoint.
///
pub use pocket_link::PocketLinkGraphError;
/// Trace one connector leg to its two neighboring ring indices.
///
pub use pocket_link::PocketLinkSegment;
/// Locate a directed boundary segment by ring and side.
///
pub use pocket_link::PocketRingSegment;
/// Select the fixed coordinate of a rectangular ring edge.
///
pub use pocket_link::PocketRingSide;
/// Inspect the stop condition alongside the emitted rings and links.
///
pub use pocket_link::RectangularPocketLinkGraph;
/// Generate candidate connectors without claiming cutter engagement or stock
/// clearance.
///
pub use pocket_link::rectangular_pocket_link_graph;
/// Reconcile the removed region with the difference for one stock piece.
///
pub use rest::RectangularRestCutRecord;
/// Distinguish missing cutters, failed region operations and unavailable area proof.
///
pub use rest::RectangularRestMaterialError;
/// Follow the remaining stock and area balance across all cutters.
///
pub use rest::RectangularRestMaterialGraph;
/// Compare the stock before and after one indexed cutter.
///
pub use rest::RectangularRestMaterialStage;
/// Apply rectangular cutters in order and replay area conservation at each stage.
///
pub use rest::rectangular_rest_material_graph;

/// Exact axis-aligned rectangular pocket boundary.
#[derive(Clone, Debug, PartialEq)]
pub struct RectangularPocket {
    /// Componentwise lower bounds, included on both axes.
    min: Point2,
    /// Componentwise upper bounds. Either extent may be zero.
    max: Point2,
    /// Structural scalar facts shared by the four retained coordinates.
    exact: RealExactSetFacts,
}

/// One scheduled contour-parallel rectangular pocket ring.
///
/// The ring is an exact planning record, not a machined output contour. A later
/// arrangement stage still has to certify loop validity, linking, gouge
/// absence, and rest-material interaction.
#[derive(Clone, Debug, PartialEq)]
pub struct PocketOffsetRing {
    /// Zero-based ring index.
    pub index: usize,
    /// Exact inset from the source pocket boundary.
    pub inset: Real,
    /// Exact minimum corner of the inset rectangle.
    pub min: Point2,
    /// Exact maximum corner of the inset rectangle.
    pub max: Point2,
}

/// Reason rectangular ring or bead generation stopped.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RectangularScheduleStop {
    /// The item count reached the caller’s cap. The next placement was not tested.
    LimitReached,
    /// The next ring or bead would exceed the rectangular region.
    GeometryExhausted,
    /// Exact comparison could not certify whether the next item is valid.
    Unknown,
}

/// Immediate contour-parallel pocket-ring result.
#[derive(Clone, Debug, PartialEq)]
pub struct PocketRingReport {
    /// Rings in construction order.
    pub rings: Vec<PocketOffsetRing>,
    /// Why ring generation stopped.
    pub stop: RectangularScheduleStop,
}

/// Errors while constructing exact rectangular pockets.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RectangularPocketError {
    /// The lower bound exceeds the upper bound on an axis.
    UnorderedBounds,
    /// The comparison budget could not establish closed coordinate order.
    PredicateUnresolved,
}

/// Errors while generating exact rectangular pocket rings.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PocketRingError {
    /// Tool radius was proved negative.
    NegativeToolRadius,
    /// Stepover was proved zero or negative.
    NonPositiveStepover,
    /// No rings were requested.
    ZeroMaxRings,
    /// The selected predicate policy could not certify the tool-radius or stepover sign.
    PredicateUnresolved,
}

/// Fill direction for exact rectangular additive bead schedules.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BeadFillAxis {
    /// Beads run horizontally; pitch advances in Y.
    Horizontal,
    /// Beads run vertically; pitch advances in X.
    Vertical,
}

/// One exact additive bead centerline inside a rectangular region.
///
/// This is a deposition schedule primitive, not a complete additive process
/// plan. Later region set algebra, bead overlap policy, starts/stops,
/// supports, and thermal/process constraints still need exact predicates
/// before output.
#[derive(Clone, Debug, PartialEq)]
pub struct AdditiveBeadLine {
    /// Zero-based bead index.
    pub index: usize,
    /// Exact centerline segment.
    pub segment: crate::segment::LinePathSegment,
    /// Exact bead center coordinate on the pitch axis.
    pub pitch_position: Real,
}

/// Immediate rectangular additive-bead result.
#[derive(Clone, Debug, PartialEq)]
pub struct RectangularBeadReport {
    /// Bead centerlines in construction order.
    pub beads: Vec<AdditiveBeadLine>,
    /// Why bead generation stopped.
    pub stop: RectangularScheduleStop,
}

/// Errors while generating exact additive beads.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RectangularBeadError {
    /// Bead width was proved zero or negative.
    NonPositiveBeadWidth,
    /// Spacing was proved zero or negative.
    NonPositiveSpacing,
    /// No beads were requested.
    ZeroMaxBeads,
    /// A required sign or coordinate comparison could not be certified.
    PredicateUnresolved,
}

/// One exact connector between adjacent additive bead centerlines.
///
/// The connector is a graph edge, not automatically an accepted extrusion or
/// travel move. The split follows Yap's exact-computation boundary and the
/// continuous-additive-toolpath graph literature, e.g. Zhao et al.,
/// "Continuous toolpath planning in a graphical framework for sparse infill
/// additive manufacturing": a path graph can be generated first, but exact
/// geometry and process predicates still decide whether each edge is usable.
#[derive(Clone, Debug, PartialEq)]
pub struct AdditiveInfillLink {
    /// Index of the bead whose traversal ends at the connector start.
    pub from_bead: usize,
    /// Index of the bead whose traversal starts at the connector end.
    pub to_bead: usize,
    /// Exact connector segment between the two bead traversal endpoints.
    pub connector: crate::segment::LinePathSegment,
}

/// Exact serpentine graph over a rectangular additive bead schedule.
///
/// `deposition_segments` are the bead centerlines in traversal order. Odd
/// beads are reversed so every connector joins the previous deposition end to
/// the next deposition start exactly. This is intentionally a topology carrier:
/// starts/stops, pressure advance, wipe/coast moves, support interaction, and
/// thermal constraints are later certifications.
#[derive(Clone, Debug, PartialEq)]
pub struct RectangularInfillGraph {
    /// Source rectangular region.
    pub region: RectangularPocket,
    /// Fill direction.
    pub axis: BeadFillAxis,
    /// Exact bead width.
    pub bead_width: Real,
    /// Exact centerline pitch.
    pub spacing: Real,
    /// Generated bead centerlines.
    pub beads: Vec<AdditiveBeadLine>,
    /// Why bead generation stopped.
    pub stop: RectangularScheduleStop,
    /// Bead centerlines oriented in serpentine traversal order.
    pub deposition_segments: Vec<crate::segment::LinePathSegment>,
    /// Exact connector edges between adjacent deposition segments.
    pub links: Vec<AdditiveInfillLink>,
}

/// Errors while constructing exact additive infill graphs.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum InfillGraphError {
    /// Bead generation failed.
    Beads(
        /// Failure returned by the bead scheduler before graph construction.
        RectangularBeadError,
    ),
    /// No bead centerlines were available to graph.
    EmptyBeads,
    /// A generated connector endpoint failed exact equality validation.
    InvalidConnectorEndpoint,
    /// A required sign or coordinate comparison could not be certified.
    PredicateUnresolved,
}

/// Exact support-footprint containment status.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SupportFootprintStatus {
    /// The expanded support footprint is exactly contained in the base region.
    ContainedInBase,
    /// At least one support-footprint side lies outside the base region.
    OutsideBase,
    /// Exact comparison could not certify containment under the policy.
    Unknown,
}

/// Exact rectangular additive support-footprint report.
///
/// Support generation is usually implemented as an image/slice heuristic. This
/// carrier keeps the construction in Yap's exact object layer: derive a
/// footprint, retain the source overhang/base rectangles, and expose a
/// predicate result before a downstream process planner accepts support moves.
/// The staged treatment mirrors additive slicing/support surveys such as
/// Kulkarni, Marsan, and Dutta, "A review of process planning techniques in
/// layered manufacturing", while avoiding tolerance-only geometry decisions.
#[derive(Clone, Debug, PartialEq)]
pub struct RectangularSupportReport {
    /// Overhang region that requested support.
    pub overhang: RectangularPocket,
    /// Base/build envelope used to validate the support footprint.
    pub base: RectangularPocket,
    /// Exact XY expansion margin around the overhang.
    pub xy_margin: Real,
    /// Expanded support footprint.
    pub footprint: RectangularPocket,
    /// Exact containment classification against `base`.
    pub status: SupportFootprintStatus,
}

/// Errors while constructing exact rectangular support footprints.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SupportFootprintError {
    /// XY margin was proved negative.
    NegativeMargin,
    /// Expanded support footprint bounds were not exactly ordered.
    InvalidFootprint,
    /// The sign of the margin or the order of generated bounds could not be certified.
    PredicateUnresolved,
}

/// Exact relation between two rectangular regions.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RectangularRegionRelation {
    /// The rectangles have no common point.
    Disjoint,
    /// The rectangles meet at an edge or point, but have no shared area.
    Touching,
    /// The rectangles overlap with positive area.
    AreaOverlap,
}

/// Exact closed intersection of two rectangular regions.
///
/// This is a retained rectangular set-algebra carrier for additive clipping
/// and support/infill planning. It does not materialize mesh topology or run a
/// solid boolean. Exact rectangle/rectangle operations are a useful Yap-style
/// primitive: construct the candidate region, classify it by exact
/// comparisons, and keep the predicate result visible to downstream callers.
/// This mirrors CGAL arrangement practice where topology decisions are
/// explicit predicates rather than tolerance side effects.
#[derive(Clone, Debug, PartialEq)]
pub struct RectangularRegionIntersection {
    /// First input region.
    pub first: RectangularPocket,
    /// Second input region.
    pub second: RectangularPocket,
    /// Closed intersection rectangle when the inputs touch or overlap.
    pub intersection: Option<RectangularPocket>,
    /// Certified relation between the inputs.
    pub relation: RectangularRegionRelation,
}

/// Exact rectangular subtraction planning record.
///
/// `remainder` contains interior-disjoint closed rectangles covering the regularized difference
/// for axis-aligned rectangular inputs. The pieces are intentionally emitted as
/// a planning carrier rather than simplified into an arbitrary polygon; later
/// arrangement/linking stages can consume the pieces with their exact
/// relation status intact.
#[derive(Clone, Debug, PartialEq)]
pub struct RectangularRegionDifference {
    /// Region being cut.
    pub subject: RectangularPocket,
    /// Region removed from `subject`.
    pub cutter: RectangularPocket,
    /// Exact intersection used for the subtraction, if any.
    pub intersection: Option<RectangularPocket>,
    /// Positive-area remainder rectangles.
    pub remainder: Vec<RectangularPocket>,
    /// Certified relation between subject and cutter.
    pub relation: RectangularRegionRelation,
}

/// Errors while constructing exact rectangular region set-algebra reports.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RegionBooleanError {
    /// Exact comparison could not decide a required ordering.
    UnknownComparison,
    /// A generated rectangle failed bound validation or a claimed area
    /// overlap lacked its intersection rectangle.
    InvalidRegion,
}

impl std::fmt::Display for RegionBooleanError {
    /// Distinguish an unresolved order from a rejected rectangle.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::UnknownComparison => "could not certify rectangle ordering",
            Self::InvalidRegion => "invalid rectangle in a region operation",
        })
    }
}

impl std::error::Error for RegionBooleanError {}

impl From<RectangularPocketError> for RegionBooleanError {
    /// Preserve the distinction between reversed coordinates and an unavailable order proof.
    fn from(error: RectangularPocketError) -> Self {
        match error {
            RectangularPocketError::UnorderedBounds => Self::InvalidRegion,
            RectangularPocketError::PredicateUnresolved => Self::UnknownComparison,
        }
    }
}

impl RectangularPocket {
    /// Admit a closed rectangle, including a point or segment.
    ///
    /// Check X before Y using only certified comparisons. A proved
    /// inversion on either axis gives [`RectangularPocketError::UnorderedBounds`],
    /// even if the other comparison is unresolved. Otherwise an undecided
    /// order gives [`RectangularPocketError::PredicateUnresolved`].
    pub fn new(
        min: Point2,
        max: Point2,
        policy: PredicatePolicy,
    ) -> Result<Self, RectangularPocketError> {
        let policy = policy.certified_only();
        let mut unresolved = false;
        for (low, high) in [(&min.x, &max.x), (&min.y, &max.y)] {
            match compare_reals(low, high, policy).value() {
                Some(Ordering::Greater) => return Err(RectangularPocketError::UnorderedBounds),
                Some(_) => {}
                None => unresolved = true,
            }
        }
        if unresolved {
            return Err(RectangularPocketError::PredicateUnresolved);
        }
        let exact = Real::exact_set_facts([&min.x, &min.y, &max.x, &max.y]);
        Ok(Self { min, max, exact })
    }

    /// Certify that the closed rectangle contributes two-dimensional material.
    fn has_positive_area(&self, policy: PredicatePolicy) -> Result<bool, RegionBooleanError> {
        Ok(positive_extent(&self.min.x, &self.max.x, policy)?
            && positive_extent(&self.min.y, &self.max.y, policy)?)
    }

    /// Return exact minimum corner.
    pub const fn min(&self) -> &Point2 {
        &self.min
    }

    /// Return exact maximum corner.
    pub const fn max(&self) -> &Point2 {
        &self.max
    }

    /// Return structural facts captured at admission, independent of later refinements.
    pub const fn exact_facts(&self) -> &RealExactSetFacts {
        &self.exact
    }

    /// Return exact pocket width.
    pub fn width(&self) -> Real {
        self.max.x.clone() - self.min.x.clone()
    }

    /// Return exact pocket height.
    pub fn height(&self) -> Real {
        self.max.y.clone() - self.min.y.clone()
    }
}

/// Returns exact contour-parallel rings for a rectangular pocket.
///
/// The first ring is inset by `tool_radius`; each next ring is inset by one
/// additional `stepover`. The radius must be nonnegative and the stepover
/// strictly positive. Closed insets include a final point or segment when the
/// tool fits exactly. A zero ring cap is invalid. A positive cap stops the
/// schedule before the next inset is tested. Inspect [`PocketRingReport::stop`]
/// to distinguish a capped prefix, exhausted geometry and an undecided inset.
/// [`rectangular_pocket_link_graph`] requires positive area for every ring.
pub fn rectangular_pocket_rings(
    pocket: &RectangularPocket,
    tool_radius: Real,
    stepover: Real,
    max_rings: usize,
    policy: PredicatePolicy,
) -> Result<PocketRingReport, PocketRingError> {
    let policy = policy.certified_only();
    if max_rings == 0 {
        return Err(PocketRingError::ZeroMaxRings);
    }
    match classify_real_sign(&tool_radius, policy).value() {
        Some(Sign::Negative) => return Err(PocketRingError::NegativeToolRadius),
        Some(Sign::Zero | Sign::Positive) => {}
        None => return Err(PocketRingError::PredicateUnresolved),
    }
    match compare_reals(&stepover, &Real::zero(), policy).value() {
        Some(Ordering::Greater) => {}
        Some(_) => return Err(PocketRingError::NonPositiveStepover),
        None => return Err(PocketRingError::PredicateUnresolved),
    }

    let mut rings = Vec::new();
    let mut inset = tool_radius.clone();
    let stop_reason = loop {
        if rings.len() == max_rings {
            break RectangularScheduleStop::LimitReached;
        }
        let (min, max) = match inset_rect(pocket, &inset, policy) {
            Ok(corners) => corners,
            Err(stop) => break stop,
        };
        rings.push(PocketOffsetRing {
            index: rings.len(),
            inset: inset.clone(),
            min,
            max,
        });
        inset += stepover.clone();
    };

    Ok(PocketRingReport {
        rings,
        stop: stop_reason,
    })
}

/// Returns exact additive bead centerlines for a rectangular region.
///
/// The first bead centerline is inset by `bead_width / 2` from the low side of
/// the pitch axis, and later beads advance by `spacing`. This is the additive
/// analogue of the pocket-ring scheduler: it creates exact candidate
/// centerlines for infill/skin planning while leaving region set algebra,
/// supports, corner starts/stops, and process validation to downstream exact
/// predicates. Width and spacing require certified positive signs. The report
/// retains the certified prefix if the next pitch comparison is unresolved.
/// A zero cap is an error. A center exactly half a width from the far
/// side is included. Each line spans the full orthogonal extent, which
/// may be zero. This checks the pitch axis only and does not account
/// for deposition beyond the ends of a centerline.
/// Reaching the cap takes precedence over testing the next pitch, even
/// when the last accepted line lies exactly at the far-side limit.
pub fn rectangular_beads(
    region: &RectangularPocket,
    axis: BeadFillAxis,
    bead_width: Real,
    spacing: Real,
    max_beads: usize,
    policy: PredicatePolicy,
) -> Result<RectangularBeadReport, RectangularBeadError> {
    let policy = policy.certified_only();
    if max_beads == 0 {
        return Err(RectangularBeadError::ZeroMaxBeads);
    }
    match compare_reals(&bead_width, &Real::zero(), policy).value() {
        Some(Ordering::Greater) => {}
        Some(_) => return Err(RectangularBeadError::NonPositiveBeadWidth),
        None => return Err(RectangularBeadError::PredicateUnresolved),
    }
    match compare_reals(&spacing, &Real::zero(), policy).value() {
        Some(Ordering::Greater) => {}
        Some(_) => return Err(RectangularBeadError::NonPositiveSpacing),
        None => return Err(RectangularBeadError::PredicateUnresolved),
    }
    let half_width = (bead_width.clone() / Real::from(2))
        .map_err(|_| RectangularBeadError::NonPositiveBeadWidth)?;
    let mut beads = Vec::new();
    let mut pitch_position = match axis {
        BeadFillAxis::Horizontal => region.min.y.clone() + half_width.clone(),
        BeadFillAxis::Vertical => region.min.x.clone() + half_width.clone(),
    };
    let stop_reason = loop {
        if beads.len() == max_beads {
            break RectangularScheduleStop::LimitReached;
        }
        let limit = match axis {
            BeadFillAxis::Horizontal => region.max.y.clone() - half_width.clone(),
            BeadFillAxis::Vertical => region.max.x.clone() - half_width.clone(),
        };
        let Some(ordering) = compare_reals(&pitch_position, &limit, policy).value() else {
            break RectangularScheduleStop::Unknown;
        };
        if ordering == Ordering::Greater {
            break RectangularScheduleStop::GeometryExhausted;
        }

        let segment = match axis {
            BeadFillAxis::Horizontal => crate::segment::LinePathSegment::new(
                Point2::new(region.min.x.clone(), pitch_position.clone()),
                Point2::new(region.max.x.clone(), pitch_position.clone()),
                policy,
            ),
            BeadFillAxis::Vertical => crate::segment::LinePathSegment::new(
                Point2::new(pitch_position.clone(), region.min.y.clone()),
                Point2::new(pitch_position.clone(), region.max.y.clone()),
                policy,
            ),
        }
        .map_err(|_| RectangularBeadError::PredicateUnresolved)?;
        beads.push(AdditiveBeadLine {
            index: beads.len(),
            segment,
            pitch_position: pitch_position.clone(),
        });
        pitch_position += spacing.clone();
    };

    Ok(RectangularBeadReport {
        beads,
        stop: stop_reason,
    })
}

/// Returns an exact serpentine infill graph for a rectangular region.
///
/// The graph alternates bead direction, then inserts exact straight connectors
/// between consecutive oriented bead centerlines. It validates every generated
/// connector endpoint with `hyperlimit` equality rather than relying on object
/// identity. A nonempty prefix retains its scheduler stop reason.
/// Empty geometry gives [`InfillGraphError::EmptyBeads`].
/// An unresolved first placement returns [`InfillGraphError::PredicateUnresolved`].
pub fn rectangular_serpentine_infill_graph(
    region: RectangularPocket,
    axis: BeadFillAxis,
    bead_width: Real,
    spacing: Real,
    max_beads: usize,
    policy: PredicatePolicy,
) -> Result<RectangularInfillGraph, InfillGraphError> {
    let policy = policy.certified_only();
    let report = rectangular_beads(
        &region,
        axis,
        bead_width.clone(),
        spacing.clone(),
        max_beads,
        policy,
    )
    .map_err(InfillGraphError::Beads)?;
    if report.beads.is_empty() {
        if report.stop == RectangularScheduleStop::Unknown {
            return Err(InfillGraphError::PredicateUnresolved);
        }
        return Err(InfillGraphError::EmptyBeads);
    }

    let deposition_segments: Vec<_> = report
        .beads
        .iter()
        .enumerate()
        .map(|(index, bead)| {
            if index % 2 == 0 {
                Ok(bead.segment.clone())
            } else {
                crate::segment::LinePathSegment::new(
                    bead.segment.end().clone(),
                    bead.segment.start().clone(),
                    policy,
                )
                .map_err(|_| InfillGraphError::PredicateUnresolved)
            }
        })
        .collect::<Result<_, _>>()?;

    let mut links = Vec::new();
    for (index, pair) in deposition_segments.windows(2).enumerate() {
        let current = &pair[0];
        let next = &pair[1];
        let connector = crate::segment::LinePathSegment::new(
            current.end().clone(),
            next.start().clone(),
            policy,
        )
        .map_err(|_| InfillGraphError::PredicateUnresolved)?;
        if !point2_equal(current.end(), connector.start(), policy)
            .value()
            .ok_or(InfillGraphError::PredicateUnresolved)?
            || !point2_equal(next.start(), connector.end(), policy)
                .value()
                .ok_or(InfillGraphError::PredicateUnresolved)?
        {
            return Err(InfillGraphError::InvalidConnectorEndpoint);
        }
        links.push(AdditiveInfillLink {
            from_bead: index,
            to_bead: index + 1,
            connector,
        });
    }

    Ok(RectangularInfillGraph {
        region,
        axis,
        bead_width,
        spacing,
        beads: report.beads,
        stop: report.stop,
        deposition_segments,
        links,
    })
}

/// Create and classify an exact rectangular support footprint.
///
/// Expand both ends of each axis by a certified nonnegative margin.
/// Keep the full footprint, including any portion outside the base.
/// Equality at an edge counts as containment. One exterior side suffices
/// even if a different comparison remains unresolved. Without a violation
/// all four inequalities must certify for [`SupportFootprintStatus::ContainedInBase`].
pub fn rectangular_support_footprint(
    overhang: RectangularPocket,
    base: RectangularPocket,
    xy_margin: Real,
    policy: PredicatePolicy,
) -> Result<RectangularSupportReport, SupportFootprintError> {
    let policy = policy.certified_only();
    match compare_reals(&xy_margin, &Real::zero(), policy).value() {
        Some(Ordering::Less) => return Err(SupportFootprintError::NegativeMargin),
        Some(_) => {}
        None => return Err(SupportFootprintError::PredicateUnresolved),
    }

    let footprint_min = Point2::new(
        overhang.min.x.clone() - xy_margin.clone(),
        overhang.min.y.clone() - xy_margin.clone(),
    );
    let footprint_max = Point2::new(
        overhang.max.x.clone() + xy_margin.clone(),
        overhang.max.y.clone() + xy_margin.clone(),
    );
    let footprint = RectangularPocket::new(footprint_min, footprint_max, policy).map_err(
        |error| match error {
            RectangularPocketError::UnorderedBounds => SupportFootprintError::InvalidFootprint,
            RectangularPocketError::PredicateUnresolved => {
                SupportFootprintError::PredicateUnresolved
            }
        },
    )?;
    let status = classify_rect_containment(&footprint, &base, policy);

    Ok(RectangularSupportReport {
        overhang,
        base,
        xy_margin,
        footprint,
        status,
    })
}

/// Compute the closed intersection, retaining point and edge witnesses.
/// If corner selection is unresolved, a certified separating axis still
/// establishes disjointness. Otherwise return the missing comparison as an error.
pub fn intersect_rectangular_regions(
    first: RectangularPocket,
    second: RectangularPocket,
    policy: PredicatePolicy,
) -> Result<RectangularRegionIntersection, RegionBooleanError> {
    let policy = policy.certified_only();
    let has_separating_axis = || {
        [
            (&first.min.x, &first.max.x, &second.min.x, &second.max.x),
            (&first.min.y, &first.max.y, &second.min.y, &second.max.y),
        ]
        .into_iter()
        .any(|(first_min, first_max, second_min, second_max)| {
            closed_intervals_intersect(first_min, first_max, second_min, second_max, policy).value()
                == Some(false)
        })
    };
    let (intersection, relation) = match intersection_bounds(&first, &second, policy) {
        Err(RegionBooleanError::UnknownComparison) if has_separating_axis() => {
            (None, RectangularRegionRelation::Disjoint)
        }
        result => result?,
    };
    Ok(RectangularRegionIntersection {
        first,
        second,
        intersection,
        relation,
    })
}

/// Select the closed intersection corners and distinguish contact from positive area.
fn intersection_bounds(
    first: &RectangularPocket,
    second: &RectangularPocket,
    policy: PredicatePolicy,
) -> Result<(Option<RectangularPocket>, RectangularRegionRelation), RegionBooleanError> {
    let min = Point2::new(
        real_max(&first.min.x, &second.min.x, policy)
            .value()
            .cloned()
            .ok_or(RegionBooleanError::UnknownComparison)?,
        real_max(&first.min.y, &second.min.y, policy)
            .value()
            .cloned()
            .ok_or(RegionBooleanError::UnknownComparison)?,
    );
    let max = Point2::new(
        real_min(&first.max.x, &second.max.x, policy)
            .value()
            .cloned()
            .ok_or(RegionBooleanError::UnknownComparison)?,
        real_min(&first.max.y, &second.max.y, policy)
            .value()
            .cloned()
            .ok_or(RegionBooleanError::UnknownComparison)?,
    );
    let x_order = compare_reals(&min.x, &max.x, policy)
        .value()
        .ok_or(RegionBooleanError::UnknownComparison)?;
    let y_order = compare_reals(&min.y, &max.y, policy)
        .value()
        .ok_or(RegionBooleanError::UnknownComparison)?;
    let (intersection, relation) = match (x_order, y_order) {
        (Ordering::Greater, _) | (_, Ordering::Greater) => {
            (None, RectangularRegionRelation::Disjoint)
        }
        (Ordering::Equal, _) | (_, Ordering::Equal) => {
            let intersection = RectangularPocket::new(min, max, policy)?;
            (Some(intersection), RectangularRegionRelation::Touching)
        }
        (Ordering::Less, Ordering::Less) => {
            let intersection = RectangularPocket::new(min, max, policy)?;
            (Some(intersection), RectangularRegionRelation::AreaOverlap)
        }
    };

    Ok((intersection, relation))
}

/// Subtract one exact rectangular region from another.
///
/// The positive-area remainder is split into at most four rectangles around the
/// intersection: left, right, bottom, and top strips. Edge-only contact does
/// not remove area. A positive-area subject then remains whole, and a point
/// or segment subject has an empty material cover.
pub fn subtract_rectangular_region(
    subject: RectangularPocket,
    cutter: RectangularPocket,
    policy: PredicatePolicy,
) -> Result<RectangularRegionDifference, RegionBooleanError> {
    let policy = policy.certified_only();
    let intersection_report =
        intersect_rectangular_regions(subject.clone(), cutter.clone(), policy)?;
    if intersection_report.relation != RectangularRegionRelation::AreaOverlap {
        let remains = subject.has_positive_area(policy)?;
        return Ok(RectangularRegionDifference {
            subject: intersection_report.first,
            cutter: intersection_report.second,
            intersection: intersection_report.intersection,
            remainder: if remains { vec![subject] } else { Vec::new() },
            relation: intersection_report.relation,
        });
    }

    let intersection = intersection_report
        .intersection
        .clone()
        .ok_or(RegionBooleanError::InvalidRegion)?;
    let mut remainder = Vec::new();
    push_positive_rect(
        &mut remainder,
        Point2::new(subject.min.x.clone(), subject.min.y.clone()),
        Point2::new(intersection.min.x.clone(), subject.max.y.clone()),
        policy,
    )?;
    push_positive_rect(
        &mut remainder,
        Point2::new(intersection.max.x.clone(), subject.min.y.clone()),
        Point2::new(subject.max.x.clone(), subject.max.y.clone()),
        policy,
    )?;
    push_positive_rect(
        &mut remainder,
        Point2::new(intersection.min.x.clone(), subject.min.y.clone()),
        Point2::new(intersection.max.x.clone(), intersection.min.y.clone()),
        policy,
    )?;
    push_positive_rect(
        &mut remainder,
        Point2::new(intersection.min.x.clone(), intersection.max.y.clone()),
        Point2::new(intersection.max.x.clone(), subject.max.y.clone()),
        policy,
    )?;

    Ok(RectangularRegionDifference {
        subject: intersection_report.first,
        cutter: intersection_report.second,
        intersection: Some(intersection),
        remainder,
        relation: intersection_report.relation,
    })
}

/// Construct both inset corners. A proved reversal on either axis exhausts the ring schedule.
fn inset_rect(
    pocket: &RectangularPocket,
    inset: &Real,
    policy: PredicatePolicy,
) -> Result<(Point2, Point2), RectangularScheduleStop> {
    let min = Point2::new(
        pocket.min.x.clone() + inset.clone(),
        pocket.min.y.clone() + inset.clone(),
    );
    let max = Point2::new(
        pocket.max.x.clone() - inset.clone(),
        pocket.max.y.clone() - inset.clone(),
    );
    let x = compare_reals(&min.x, &max.x, policy).value();
    let y = compare_reals(&min.y, &max.y, policy).value();
    match (x, y) {
        (Some(Ordering::Greater), _) | (_, Some(Ordering::Greater)) => {
            Err(RectangularScheduleStop::GeometryExhausted)
        }
        (Some(_), Some(_)) => Ok((min, max)),
        _ => Err(RectangularScheduleStop::Unknown),
    }
}

/// Check the four closed side inequalities. Any proved violation establishes exterior material.
fn classify_rect_containment(
    inner: &RectangularPocket,
    outer: &RectangularPocket,
    policy: PredicatePolicy,
) -> SupportFootprintStatus {
    let comparisons = [
        compare_reals(&outer.min.x, &inner.min.x, policy).value(),
        compare_reals(&outer.min.y, &inner.min.y, policy).value(),
        compare_reals(&inner.max.x, &outer.max.x, policy).value(),
        compare_reals(&inner.max.y, &outer.max.y, policy).value(),
    ];
    if comparisons.contains(&Some(Ordering::Greater)) {
        SupportFootprintStatus::OutsideBase
    } else if comparisons.contains(&None) {
        SupportFootprintStatus::Unknown
    } else {
        SupportFootprintStatus::ContainedInBase
    }
}

/// Append a closed strip only when both extents are certified positive.
fn push_positive_rect(
    output: &mut Vec<RectangularPocket>,
    min: Point2,
    max: Point2,
    policy: PredicatePolicy,
) -> Result<(), RegionBooleanError> {
    if positive_extent(&min.x, &max.x, policy)? && positive_extent(&min.y, &max.y, policy)? {
        output.push(RectangularPocket::new(min, max, policy)?);
    }
    Ok(())
}

/// Decide whether this ordered coordinate interval contributes positive length.
fn positive_extent(
    min: &Real,
    max: &Real,
    policy: PredicatePolicy,
) -> Result<bool, RegionBooleanError> {
    Ok(compare_reals(min, max, policy)
        .value()
        .ok_or(RegionBooleanError::UnknownComparison)?
        == Ordering::Less)
}
