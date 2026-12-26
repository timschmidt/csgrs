//! Manufacturing intent for a PCB panel and its placed child boards.
//! Validation checks filled linear substrates and their pairwise clearances. Assembly
//! and test access refer to child instance names. SVG is a decimal review drawing.

use crate::predicate::RealPredicateExt as _;
use hypercurve::{BooleanOp, CurveRegion2, ExactCurveError, Segment2};
use std::collections::{BTreeMap, BTreeSet};

use hyperlattice::Point2;

use crate::{
    BoardId, BoardOutline, CoordinateFrame2, DesignForTestIntent, Real, RigidTransform2, TestAccess,
};

/// One child board instance retained inside a panel.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PanelBoardInstance {
    /// Instance name, unique among the named features of this panel.
    pub id: String,
    /// Source board identity used for assembly and test-access expansion.
    pub board: BoardId,
    /// Exterior and substrate cutouts in the child’s local coordinates.
    pub outline: BoardOutline,
    /// Map from board-local coordinates to the panel, applied before placement checks.
    pub transform: RigidTransform2,
}

/// Panel rail or reserved web region.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PanelRail {
    /// Rail identifier in the panel’s feature namespace.
    pub id: String,
    #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
    /// Authored corner of the rectangular rail in panel coordinates.
    pub origin: Point2,
    /// Horizontal extent, checked against the panel’s minimum rail size.
    pub width: Real,
    /// Vertical extent, checked against the same minimum.
    pub height: Real,
}

/// Tooling-hole manufacturing intent.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PanelToolingHole {
    /// Tooling feature identifier in the panel.
    pub id: String,
    #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
    /// Authored drill center in panel coordinates.
    pub center: Point2,
    /// Specified drill diameter in panel length units.
    pub diameter: Real,
    /// Whether the design calls for a plated hole.
    pub plated: bool,
}

/// Global or child-local optical fiducial.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PanelFiducial {
    /// Optical target identifier in the panel.
    pub id: String,
    /// Owning child for a local target, or `None` for a global target.
    pub child: Option<String>,
    #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
    /// Target center in the owning coordinate system.
    pub center: Point2,
    /// Diameter of the fiducial copper.
    pub copper_diameter: Real,
    /// Diameter of the reserved opening around the target.
    pub clearance_diameter: Real,
}

/// Typed board-separation feature.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum PanelSeparationFeature {
    /// Solid tab connecting the named board to its surroundings.
    BreakawayTab {
        /// Feature identifier in the panel.
        id: String,
        /// Child instance attached by this feature.
        child: String,
        /// Authored feature width in panel length units.
        width: Real,
    },
    /// Perforated breakaway feature on one child.
    MouseBites {
        /// Feature identifier in the panel.
        id: String,
        /// Child instance attached by this feature.
        child: String,
        /// Diameter of each perforation.
        hole_diameter: Real,
        /// Center-to-center spacing of successive holes.
        pitch: Real,
        /// Requested number of perforations.
        count: usize,
    },
    /// Straight scored line leaving a specified substrate thickness.
    VScore {
        /// Feature identifier in the panel.
        id: String,
        /// First endpoint of the score line in panel coordinates.
        start: [Real; 2],
        /// Last endpoint of the score line in panel coordinates.
        end: [Real; 2],
        /// Thickness of substrate to leave at the score.
        remaining_thickness: Real,
    },
    /// Separation cut along an ordered polyline.
    RoutedPath {
        /// Feature identifier in the panel.
        id: String,
        /// Authored feature width in panel length units.
        width: Real,
        /// Ordered vertices of the authored routing path.
        points: Vec<[Real; 2]>,
    },
}

impl PanelSeparationFeature {
    /// Borrow the shared feature ID for panel-wide uniqueness checks.
    fn id(&self) -> &str {
        match self {
            Self::BreakawayTab { id, .. }
            | Self::MouseBites { id, .. }
            | Self::VScore { id, .. }
            | Self::RoutedPath { id, .. } => id,
        }
    }
}

/// Process-monitor or impedance coupon.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PanelCoupon {
    /// Coupon identifier in the panel.
    pub id: String,
    /// Design-supplied description of the process or measurement.
    pub purpose: String,
    /// Coupon-local substrate contours.
    pub outline: BoardOutline,
    /// Placement of the coupon in panel coordinates.
    pub transform: RigidTransform2,
}

/// Marking region reserved on the panel or one child.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PanelMarkingRegion {
    /// Marking identifier in the panel.
    pub id: String,
    /// Owning child, or `None` for a panel-level marking.
    pub child: Option<String>,
    /// Boundary of the reserved marking area in the owning coordinates.
    pub outline: BoardOutline,
}

/// Typed special edge-process requirement.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum PanelEdgeRequirement {
    /// Request plating on a named child edge.
    EdgePlating {
        /// Child instance to receive the operation.
        child: String,
        /// Design-supplied edge identifier on that board.
        edge: String,
    },
    /// Request a bevel with an authored angle and depth.
    Bevel {
        /// Child instance to receive the operation.
        child: String,
        /// Design-supplied edge identifier on that board.
        edge: String,
        /// Specified bevel angle in degrees.
        angle_degrees: Real,
        /// Specified bevel depth in panel length units.
        depth: Real,
    },
}

/// Complete retained panel definition.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PanelDefinition {
    /// Panel identity used to qualify child-level evidence.
    pub id: String,
    /// Panel coordinate convention, checked for a nonblank ID and consistent handedness.
    pub frame: CoordinateFrame2,
    /// Panel substrate exterior and cutouts in panel coordinates.
    pub outline: BoardOutline,
    /// Required positive substrate thickness.
    pub thickness: Real,
    /// Required positive Euclidean separation between distinct child substrates.
    pub minimum_web: Real,
    /// Smallest admitted width and height of each panel rail.
    pub minimum_rail: Real,
    /// Placed source boards in authored evidence order.
    pub children: Vec<PanelBoardInstance>,
    /// Reserved rectangular web regions.
    pub rails: Vec<PanelRail>,
    /// Retained manufacturing keepout contours.
    pub keepouts: Vec<BoardOutline>,
    /// Retained tooling drills.
    pub tooling_holes: Vec<PanelToolingHole>,
    /// Global and child-local optical registration features.
    pub fiducials: Vec<PanelFiducial>,
    /// Separation features carried to manufacturing interchange.
    pub separation: Vec<PanelSeparationFeature>,
    /// Process-monitoring coupons with their local placements.
    pub coupons: Vec<PanelCoupon>,
    /// Panel or child marking reservations.
    pub markings: Vec<PanelMarkingRegion>,
    /// Operations requested for named edges of child boards.
    pub edge_requirements: Vec<PanelEdgeRequirement>,
}

/// One child-qualified test-access claim transformed into panel coordinates.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PanelTestAccess {
    /// Source child instance for this access claim.
    pub child: String,
    /// Qualified access record with transformed position and panel frame.
    pub access: TestAccess,
}

/// A reason panel validation, child selection or review output could not complete successfully.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PanelIssue {
    /// A required panel or feature identity is blank.
    EmptyId,
    /// Several named panel features share this identifier.
    DuplicateId(
        /// Repeated feature ID.
        String,
    ),
    /// The declared panel coordinate frame failed validation.
    InvalidFrame(
        /// Original coordinate convention error.
        crate::CoordinateTransformError,
    ),
    /// A required dimension is nonpositive or a rail falls below its minimum.
    NonPositiveDimension(
        /// Affected dimension or rail.
        String,
    ),
    /// A contour exceeds the current linear panel gate or drawing domain.
    CurvedOutlineRequiresCertifiedGeometry(
        /// Panel or child owning the contour.
        String,
    ),
    /// A strict scalar ordering required for this subject was undecided.
    IndeterminateGeometry(
        /// Feature or child pair requiring the comparison.
        String,
    ),
    /// The regularized substrate has no area.
    EmptySubstrate(
        /// Identity of the empty panel or child.
        String,
    ),
    /// The authored boundary failed conversion to the board geometry carrier.
    Boundary {
        /// Panel or child whose boundary could not be constructed.
        subject: String,
        /// Diagnostic from the owning geometry layer.
        source: crate::BoardBoundaryGeometryError,
    },
    /// An exact transform, arrangement or boundary metric could not complete.
    Geometry {
        /// Panel, child or child pair involved in the failed operation.
        subject: String,
        /// Diagnostic from the owning geometry layer.
        source: ExactCurveError,
    },
    /// The active solver scope denied work or observed cancellation.
    WorkDenied(
        /// Receipt from the denying solver scope.
        hypersolve::work_budget::BudgetExceeded,
    ),
    /// A coordinate could not be projected for the review drawing.
    DrawingCoordinate(
        /// Original checked decimal conversion error.
        hyperreal::Problem,
    ),
    /// A child label contains a character excluded by XML 1.0.
    InvalidDrawingId(
        /// Original child label.
        String,
    ),
    /// Positive-area child material remains outside the panel substrate.
    ChildOutsidePanel(
        /// Child instance with material outside.
        String,
    ),
    /// The two children share positive-area material.
    ChildOverlap {
        /// Earlier child in authored pair order.
        left: String,
        /// Later child in authored pair order.
        right: String,
    },
    /// The disjoint interiors have a boundary gap strictly below the minimum.
    ChildWebTooSmall {
        /// Earlier child in authored pair order.
        left: String,
        /// Later child in authored pair order.
        right: String,
    },
    /// A feature or point query names a child absent from the panel.
    UnknownChild(
        /// Unresolved child identifier.
        String,
    ),
    /// No panel child uses the requested source board.
    BoardNotPresent(
        /// Requested source board identifier.
        String,
    ),
}

impl std::fmt::Display for PanelIssue {
    /// Include the affected geometry or feature when rendering a validation issue.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Geometry { subject, source } => write!(f, "panel geometry {subject}: {source}"),
            Self::Boundary { subject, source } => write!(f, "panel boundary {subject}: {source}"),
            _ => write!(f, "{self:?}"),
        }
    }
}

impl std::error::Error for PanelIssue {
    /// Preserve the geometry, frame, formatting or solver diagnostic for programmatic inspection.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Geometry { source, .. } => Some(source),
            Self::Boundary { source, .. } => Some(source),
            Self::InvalidFrame(error) => Some(error),
            Self::DrawingCoordinate(error) => Some(error),
            Self::WorkDenied(error) => Some(error),
            _ => None,
        }
    }
}

impl PanelDefinition {
    /// Returns child instances of one source board in stable authored order.
    pub fn children_for_board<'a>(
        &'a self,
        board: &'a BoardId,
    ) -> impl Iterator<Item = &'a PanelBoardInstance> {
        self.children
            .iter()
            .filter(move |child| &child.board == board)
    }

    /// Select output instances in authored order, requiring each selected name to identify
    /// exactly one child across the panel, including children of other board types.
    pub(crate) fn output_children(
        &self,
        board: &BoardId,
    ) -> Result<Vec<&PanelBoardInstance>, PanelIssue> {
        let mut seen = BTreeMap::new();
        let mut selected = Vec::new();
        for child in &self.children {
            let matches = &child.board == board;
            if let Some(previous_matches) = seen.insert(child.id.as_str(), matches)
                && (matches || previous_matches)
            {
                return Err(PanelIssue::DuplicateId(child.id.clone()));
            }
            if matches {
                if child.id.trim().is_empty() {
                    return Err(PanelIssue::EmptyId);
                }
                selected.push(child);
            }
        }
        if selected.is_empty() {
            return Err(PanelIssue::BoardNotPresent(board.as_str().into()));
        }
        Ok(selected)
    }

    /// Prefix for child-qualified output identities. Escape the delimiter and escape
    /// character in both nonterminal names so the remaining component or access ID
    /// can contain arbitrary text and still be recovered as one trailing field.
    pub(crate) fn child_output_prefix(&self, child: &str) -> String {
        use crate::identity::identity_segment;
        format!(
            "panel:{}/child:{}",
            identity_segment(&self.id),
            identity_segment(child)
        )
    }

    /// Apply the named child’s placement to exact board coordinates in the placement's
    /// length unit. Blank, absent and ambiguous child names have distinct diagnostics.
    pub fn child_point_to_panel(
        &self,
        child: &str,
        point: [Real; 2],
    ) -> Result<[Real; 2], PanelIssue> {
        if child.trim().is_empty() {
            return Err(PanelIssue::EmptyId);
        }
        let mut matches = self
            .children
            .iter()
            .filter(|candidate| candidate.id == child);
        let instance = matches
            .next()
            .ok_or_else(|| PanelIssue::UnknownChild(child.into()))?;
        if matches.next().is_some() {
            return Err(PanelIssue::DuplicateId(child.into()));
        }
        Ok(instance.transform.apply(point))
    }

    /// Expand each access claim once per matching child, in child then access order.
    /// Resolve each validated access frame into native board axes and the panel’s
    /// length unit before applying the child placement. Scale the diameter by the
    /// same unit ratio. Only a mirrored placement swaps the physical board face.
    /// Return panel diagnostics for missing or ambiguous children and invalid frames.
    pub fn panelize_test_access(
        &self,
        board: &BoardId,
        intent: &DesignForTestIntent,
    ) -> Result<Vec<PanelTestAccess>, PanelIssue> {
        let children = self.output_children(board)?;
        self.frame.validate().map_err(PanelIssue::InvalidFrame)?;
        let mut output = Vec::new();
        let panel_unit = self.frame.unit.millimeter_factor();
        for child in children {
            let prefix = self.child_output_prefix(&child.id);
            for access in &intent.access {
                access.frame.validate().map_err(PanelIssue::InvalidFrame)?;
                let scale = (access.frame.unit.millimeter_factor() / &panel_unit)
                    .expect("panel length units are positive constants");
                let mut transformed = access.clone();
                transformed.id = format!("{prefix}/access:{}", access.id);
                transformed.position = access.board_position(&scale).map(|position| {
                    let [x, y] = child.transform.apply(position);
                    Point2::new(x, y)
                });
                transformed.probe_diameter = access
                    .probe_diameter
                    .as_ref()
                    .map(|diameter| diameter * &scale);
                transformed.side = access.side.after_reflection(child.transform.mirror_x);
                transformed.frame = self.frame.clone();
                output.push(PanelTestAccess {
                    child: child.id.clone(),
                    access: transformed,
                });
            }
        }
        Ok(output)
    }

    /// Validates exact linear-outline containment, overlap, web, and identities.
    ///
    /// Child containment includes shared boundaries. Pairwise clearance includes every
    /// exterior and hole edge and accepts equality with the minimum. One strict validation
    /// may examine every child pair and every pair of their boundary segments. Algebraic
    /// work depends on the coordinates. A solver denial takes precedence over partial findings.
    /// Tooling, keepouts, coupons and separation operations retain authored intent; the
    /// checks here cover the named references, child substrates and rail dimensions.
    pub fn validate(&self) -> Vec<PanelIssue> {
        use hypersolve::work_budget::{WorkKind, consume};
        if let Err(error) = consume(WorkKind::Cancellation, 0) {
            return vec![PanelIssue::WorkDenied(error)];
        }
        let issues = self.validation_issues();
        match consume(WorkKind::Cancellation, 0) {
            Ok(()) => issues,
            Err(error) => vec![PanelIssue::WorkDenied(error)],
        }
    }

    /// Collect structural, substrate and rail findings in authored order.
    fn validation_issues(&self) -> Vec<PanelIssue> {
        let mut issues = Vec::new();
        if self.id.trim().is_empty() {
            issues.push(PanelIssue::EmptyId);
        }
        if let Err(error) = self.frame.validate() {
            issues.push(PanelIssue::InvalidFrame(error));
        }
        let positive_thickness = self.thickness.predicate_gt(&Real::zero());
        let positive_web = self.minimum_web.predicate_gt(&Real::zero());
        for (name, positive) in [
            ("thickness", positive_thickness),
            ("minimum_web", positive_web),
            (
                "minimum_rail",
                self.minimum_rail.predicate_gt(&Real::zero()),
            ),
        ] {
            match positive {
                Some(true) => {}
                Some(false) => issues.push(PanelIssue::NonPositiveDimension(name.into())),
                None => issues.push(PanelIssue::IndeterminateGeometry(name.into())),
            }
        }
        let mut ids = BTreeSet::new();
        let named = self
            .children
            .iter()
            .map(|item| item.id.as_str())
            .chain(self.rails.iter().map(|item| item.id.as_str()))
            .chain(self.tooling_holes.iter().map(|item| item.id.as_str()))
            .chain(self.fiducials.iter().map(|item| item.id.as_str()))
            .chain(self.separation.iter().map(PanelSeparationFeature::id))
            .chain(self.coupons.iter().map(|item| item.id.as_str()))
            .chain(self.markings.iter().map(|item| item.id.as_str()));
        for id in named {
            if id.trim().is_empty() {
                issues.push(PanelIssue::EmptyId);
            } else if !ids.insert(id) {
                issues.push(PanelIssue::DuplicateId(id.into()));
            }
        }
        let child_ids = self
            .children
            .iter()
            .map(|child| child.id.as_str())
            .collect::<BTreeSet<_>>();
        for child in self
            .fiducials
            .iter()
            .filter_map(|item| item.child.as_deref())
            .chain(self.edge_requirements.iter().map(|edge| match edge {
                PanelEdgeRequirement::EdgePlating { child, .. }
                | PanelEdgeRequirement::Bevel { child, .. } => child.as_str(),
            }))
            .chain(
                self.markings
                    .iter()
                    .filter_map(|item| item.child.as_deref()),
            )
        {
            if !child_ids.contains(child) {
                issues.push(PanelIssue::UnknownChild(child.into()));
            }
        }
        for feature in &self.separation {
            let child = match feature {
                PanelSeparationFeature::BreakawayTab { child, .. }
                | PanelSeparationFeature::MouseBites { child, .. } => Some(child),
                _ => None,
            };
            if let Some(child) = child
                && !child_ids.contains(child.as_str())
            {
                issues.push(PanelIssue::UnknownChild(child.clone()));
            }
        }
        let web_squared =
            (positive_web == Some(true)).then(|| &self.minimum_web * &self.minimum_web);
        hypercurve::with_strict_topology(|| {
            self.check_substrates(web_squared.as_ref(), &mut issues)
        });
        for rail in &self.rails {
            match (
                rail.width.predicate_ge(&self.minimum_rail),
                rail.height.predicate_ge(&self.minimum_rail),
            ) {
                (Some(true), Some(true)) => {}
                (Some(_), Some(_)) => issues.push(PanelIssue::NonPositiveDimension(format!(
                    "rail:{} below minimum rail",
                    rail.id
                ))),
                _ => issues.push(PanelIssue::IndeterminateGeometry(format!(
                    "rail:{}",
                    rail.id
                ))),
            }
        }
        issues
    }

    /// Test containment by filled difference, overlap by filled intersection, and minimum
    /// web by the Euclidean distance between boundaries of disjoint regularized substrates.
    fn check_substrates(&self, web_squared: Option<&Real>, issues: &mut Vec<PanelIssue>) {
        let panel = match substrate(&self.id, &self.outline, None) {
            Ok(region) => region,
            Err(error) => {
                issues.push(error);
                return;
            }
        };
        let mut children = Vec::new();
        for child in &self.children {
            if hypersolve::work_budget::exhaustion().is_some() {
                return;
            }
            let region = match substrate(&child.id, &child.outline, Some(&child.transform)) {
                Ok(region) => region,
                Err(error) => {
                    issues.push(error);
                    continue;
                }
            };
            match region.boolean_region(&panel, BooleanOp::Difference) {
                Ok(outside) if outside.is_empty() => {}
                Ok(_) => issues.push(PanelIssue::ChildOutsidePanel(child.id.clone())),
                Err(source) => issues.push(PanelIssue::Geometry {
                    subject: child.id.clone(),
                    source,
                }),
            }
            if self.children.len() > 1 {
                match boundary_segments(&region) {
                    Ok(edges) => children.push(ChildSubstrate {
                        id: &child.id,
                        region,
                        edges,
                    }),
                    Err(source) => issues.push(PanelIssue::Geometry {
                        subject: child.id.clone(),
                        source,
                    }),
                }
            }
        }
        for (index, left) in children.iter().enumerate() {
            for right in &children[index + 1..] {
                if hypersolve::work_budget::exhaustion().is_some() {
                    return;
                }
                if let Err(issue) = left.check_separation(right, web_squared) {
                    issues.push(issue);
                }
            }
        }
    }

    /// Draw linear panel and child boundaries, including cutouts, for human review.
    /// Child transforms precede numeric projection. Integers are emitted exactly and other
    /// coordinates use checked decimal conversion with 12 fractional places and a -128
    /// refinement floor. Drawing text has no authority for geometry or web checks.
    pub fn to_svg(&self) -> Result<String, PanelIssue> {
        let mut svg =
            String::from(r#"<svg xmlns="http://www.w3.org/2000/svg" fill="none" stroke="black">"#);
        append_outline(&mut svg, &self.id, &self.outline, None)?;
        for child in &self.children {
            if child.id.chars().any(|ch| !matches!(ch, '\t' | '\n' | '\r' | '\u{20}'..='\u{d7ff}' | '\u{e000}'..='\u{fffd}' | '\u{10000}'..='\u{10ffff}')) {
                return Err(PanelIssue::InvalidDrawingId(child.id.clone()));
            }
            let label = crate::schematic::xml(&child.id)
                .replace('\t', "&#9;")
                .replace('\n', "&#10;")
                .replace('\r', "&#13;");
            svg.push_str(&format!(r#"<g data-child="{label}">"#));
            append_outline(&mut svg, &child.id, &child.outline, Some(&child.transform))?;
            svg.push_str("</g>");
        }
        svg.push_str("</svg>");
        Ok(svg)
    }
}

/// Regularized material in panel coordinates and its exact reusable metric supports.
struct ChildSubstrate<'a> {
    /// Authored instance name used in pair diagnostics.
    id: &'a str,
    /// Filled exterior minus cutouts after the child transform.
    region: CurveRegion2,
    /// Native images of all retained boundary pieces, including hole boundaries.
    edges: Vec<Segment2>,
}

impl ChildSubstrate<'_> {
    /// Positive-area intersection is overlap. For disjoint interiors, any boundary pair
    /// closer than the threshold violates the web. Exact equality is admissible.
    fn check_separation(
        &self,
        other: &Self,
        threshold_squared: Option<&Real>,
    ) -> Result<(), PanelIssue> {
        let geometry_error = |source| PanelIssue::Geometry {
            subject: format!("{}:{}", self.id, other.id),
            source,
        };
        let common = self
            .region
            .boolean_region(&other.region, BooleanOp::Intersection)
            .map_err(geometry_error)?;
        if !common.is_empty() {
            return Err(PanelIssue::ChildOverlap {
                left: self.id.into(),
                right: other.id.into(),
            });
        }
        let Some(threshold_squared) = threshold_squared else {
            return Ok(());
        };
        for left in &self.edges {
            for right in &other.edges {
                let squared = left.distance_squared(right).map_err(geometry_error)?;
                match squared.predicate_lt(threshold_squared) {
                    Some(false) => {}
                    Some(true) => {
                        return Err(PanelIssue::ChildWebTooSmall {
                            left: self.id.into(),
                            right: other.id.into(),
                        });
                    }
                    None => {
                        return Err(PanelIssue::IndeterminateGeometry(format!(
                            "{}:{}",
                            self.id, other.id
                        )));
                    }
                }
            }
        }
        Ok(())
    }
}

/// Construct the exterior-minus-cutouts region and move its exact filled set into the
/// panel frame. The current panel admission contract requires linear contours.
fn substrate(
    id: &str,
    outline: &BoardOutline,
    transform: Option<&RigidTransform2>,
) -> Result<CurveRegion2, PanelIssue> {
    if outline.exterior.is_curved() || outline.cutouts.iter().any(crate::BoardContour::is_curved) {
        return Err(PanelIssue::CurvedOutlineRequiresCertifiedGeometry(
            id.into(),
        ));
    }
    let geometry =
        crate::layout::certified_boundary(outline.boundary_geometry(crate::PREDICATE_POLICY))
            .map_err(|source| PanelIssue::Boundary {
                subject: id.into(),
                source,
            })?;
    let geometry_error = |source| PanelIssue::Geometry {
        subject: id.into(),
        source,
    };
    let region = geometry
        .region()
        .regularized_region()
        .map_err(geometry_error)?;
    if region.is_empty() {
        return Err(PanelIssue::EmptySubstrate(id.into()));
    }
    if let Some(transform) = transform {
        let [a, c] = transform.orient([Real::one(), Real::zero()]);
        let [b, d] = transform.orient([Real::zero(), Real::one()]);
        region
            .transform_affine(
                &a,
                &b,
                &c,
                &d,
                &transform.translation[0],
                &transform.translation[1],
            )
            .map_err(geometry_error)
    } else {
        Ok(region)
    }
}

/// Extract native segments of the regularized boundary once per child for pairwise clearance.
fn boundary_segments(region: &CurveRegion2) -> Result<Vec<Segment2>, ExactCurveError> {
    let mut edges = Vec::new();
    for path in region.boundary_paths()? {
        for curve in path.curves() {
            edges.push(curve.native_segment()?.into_segment());
        }
    }
    Ok(edges)
}

/// Draw each retained linear contour once, including the cutouts of this substrate.
fn append_outline(
    svg: &mut String,
    id: &str,
    outline: &BoardOutline,
    transform: Option<&RigidTransform2>,
) -> Result<(), PanelIssue> {
    for contour in std::iter::once(&outline.exterior).chain(&outline.cutouts) {
        let points = contour
            .linear_vertices()
            .ok_or_else(|| PanelIssue::CurvedOutlineRequiresCertifiedGeometry(id.into()))?;
        svg.push_str(&svg_polygon(&points, transform)?);
    }
    Ok(())
}

/// Write a closed review polyline with decimal coordinates after the exact child transform.
fn svg_polygon(
    points: &[Point2],
    transform: Option<&RigidTransform2>,
) -> Result<String, PanelIssue> {
    let points = points
        .iter()
        .map(|point| {
            let coordinates = [point.x.clone(), point.y.clone()];
            let [x, y] = match transform {
                Some(transform) => transform.apply(coordinates),
                None => coordinates,
            };
            Ok(format!("{},{}", svg_coordinate(&x)?, svg_coordinate(&y)?))
        })
        .collect::<Result<Vec<_>, PanelIssue>>()?
        .join(" ");
    Ok(format!(r#"<polygon points="{points}"/>"#))
}

/// Keep exact integers in the drawing and project other values to checked decimal text.
fn svg_coordinate(value: &Real) -> Result<String, PanelIssue> {
    if let Some(q) = value.exact_rational_ref()
        && q.is_integer()
    {
        return Ok(q.to_string());
    }
    value
        .try_decimal(12, -128)
        .map_err(PanelIssue::DrawingCoordinate)
}

#[cfg(test)]
mod tests;
