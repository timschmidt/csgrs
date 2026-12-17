//! Strict regularized operations on validated solids.
//!
//! The public [Boolean API](crate::boolean) binds operands to their
//! revisions. Pairwise operations try certified families and, where
//! applicable, partition and stitch a face intersection graph. A graph
//! can retain unsupported carriers, unresolved trims or isolated contacts.
//! Inspect both the relation and the trim before consuming a pair.
//! The sets module combines pairs for finite selections. Only a fully
//! validated volume result or a proven empty set constitutes success.

mod circle_traces;
mod coincident;
mod periodic;
mod revolution;
pub(crate) mod sets;
mod sweep;
use periodic::periodic_face_trace_lifts;
use revolution::coaxial_revolution_boolean;

#[cfg(test)]
pub(crate) mod seam_tests;

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::fmt;

use hypercurve::{
    Aabb2, BezierLineImageFitRelation, BooleanOp, Classification, Contour2, ContourPointLocation,
    Curve2, CurveGeometry2, CurvePath2, CurveRegion2, CurveRegionBoundaryContact2,
    CurveRegionBoundaryKind2, CurveRegionLoopRole, ExactCurveError, FillRule, LineArcIntersection,
    LineLineIntersection, LineSeg2, RationalBezier2, RationalQuadraticBezier2, RegionPointLocation,
    Segment2, UncertaintyReason,
};
use hyperlimit::{PredicateOutcome, compare_reals, point3_equal};

use crate::construction::{
    ConstructionError, SphereVoid, extrude_curve_region, sphere_pair_boolean, sphere_with_voids,
};
use crate::geometry::{
    AngleChart, Curve3ExactData, EllipseArcExactData, SurfaceExactData,
    SurfaceIntersectionBoundaryContact,
};
use crate::topology::{
    CertifiedConeFrustumProfile, CertifiedCylinderProfile, CertifiedSpherePairKind,
    CertifiedSphereProfile, CertifiedTorusProfile, CertifiedZPrismProfile,
};
use crate::{
    Aabb, ArenaFacePartition, ArenaModel, ArenaModelBuilder, Curve3, Curve3Kind,
    CurveParameterLocation, FaceId, GeometryError, Matrix4, Point3, QueryError, Real, ShellId,
    SolidId, SolidPointLocation, Surface, SurfaceBounds, SurfaceIntersectionCurve,
    SurfaceIntersectionLine, SurfaceIntersectionOperand, SurfaceIntersectionRay,
    SurfaceSurfaceIntersection, TopologyEditError,
};

/// A regularized Boolean result in the currently supported solid matrix.
#[derive(Clone, Debug)]
pub enum ArenaBooleanResult {
    /// The exact result has no volume.
    Empty,
    /// One validated connected solid represents the exact result.
    Solid {
        /// Newly validated result model.
        model: ArenaModel,
        /// Result solid in `model`.
        solid: SolidId,
    },
    /// Multiple validated connected solids represent a disconnected result.
    Solids {
        /// Newly validated result model.
        model: ArenaModel,
        /// Result solids in deterministic component order.
        solids: Vec<SolidId>,
    },
}

/// Regularized solid operation used by retained face selection.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BooleanOperation {
    /// Material belonging to either operand.
    Union,
    /// Material common to both operands.
    Intersection,
    /// Material in the first operand but not the second.
    Difference,
}

/// Selection decision for one exactly classified face fragment.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FaceSelectionAction {
    /// Retain the face with its current orientation.
    Keep,
    /// Retain the face with reversed orientation.
    KeepReversed,
    /// Exclude the face from the result boundary.
    Discard,
    /// Coincident-boundary ownership and orientation still need resolution.
    BoundaryNeedsResolution,
}

/// One face fragment classified against the opposite solid.
#[derive(Clone, Debug)]
pub struct ArenaClassifiedFace {
    /// Face in the partitioned operand model.
    pub face: FaceId,
    /// Exact parameter-interior point used for classification.
    pub witness: Point3,
    /// Exact location of the witness against the opposite solid.
    pub location: SolidPointLocation,
    /// Operation- and operand-aware boundary selection.
    pub action: FaceSelectionAction,
}

/// Partitioned operand plus complete exact face-selection evidence.
#[derive(Clone, Debug)]
pub struct ArenaFaceSelection {
    /// Operand model after retained intersection traces were applied.
    pub model: ArenaModel,
    /// Operand solid, whose typed ID remains stable through partitioning.
    pub solid: SolidId,
    /// Exact source-face partition records.
    pub partitions: Vec<ArenaFacePartition>,
    /// Every face in the partitioned solid, classified exactly.
    pub faces: Vec<ArenaClassifiedFace>,
}

/// One exact or explicitly unsupported carrier relation in a solid
/// intersection graph.
#[derive(Clone, Debug)]
pub enum FacePairRelation {
    /// The two complete surface carriers have this exact intersection.
    Exact(
        /// Intersection before restricting either surface to its face.
        SurfaceSurfaceIntersection,
    ),
    /// No separation proof eliminated this pair. The carrier relation is
    /// unsupported or lacks operand charts needed for face trimming.
    Unsupported,
}

/// Trim-processing evidence attached to one exact carrier relation.
#[derive(Clone, Debug)]
pub enum FacePairTrim {
    /// This carrier family does not yet have a trim-clipping implementation.
    NotAvailable,
    /// Both faces are boundaryless and the complete relation has no more
    /// specific retained point or parameterized-curve evidence.
    CompleteCarrier,
    /// Exact boundary traces on coincident carriers retain both actual charts.
    /// Planar straight supports may extend across the target face. Circular
    /// traces and cone/torus iso-parameter boundaries retain their finite curves;
    /// the latter require a proof of identical complete parameterizations.
    CoincidentFaces {
        /// Traces to apply to the first face.
        first_traces: Vec<SurfaceIntersectionCurve>,
        /// Traces to apply to the second face.
        second_traces: Vec<SurfaceIntersectionCurve>,
    },
    /// An exact two-dimensional overlap in one face carrier's parameter space.
    SurfaceRegion {
        /// Operand whose surface parameters express `region`.
        parameterized_on: SurfaceIntersectionOperand,
        /// Exact filled overlap region in that surface parameter space.
        region: CurveRegion2,
        /// Exact region difference proves the complete contained face survives.
        covers_contained_face: bool,
    },
    /// The regularized area intersection is empty, but the closed face
    /// boundaries meet at points or share curves in a common plane chart.
    PlanarBoundaryContact {
        /// Source plane whose UV coordinates express both regions.
        parameterized_on: SurfaceIntersectionOperand,
        /// Complete boundary incidence in original operand order, including
        /// exact paired parameters, selected points and oriented overlap ranges.
        boundary: hypercurve::CurveRegionIntersectionResult2,
    },
    /// Exact curve fragments lie in the interiors or boundaries of both faces.
    CurveFragments(
        /// Spatial traces with no paired surface charts in this result.
        Vec<Curve3>,
    ),
    /// Spatial fragments with operand-specific chart evidence. A full
    /// non-axial circle on a boundaryless sphere clipped by a plane face
    /// can have only the planar pcurve. Materializing an unavailable chart
    /// returns [`GeometryError::UnsupportedIntersection`].
    SurfaceCurveFragments(
        /// Clipped traces with their spatial and face parameter correspondences.
        Vec<SurfaceIntersectionCurve>,
    ),
    /// Multiple exact components survive both face trims.
    ///
    /// Either collection may be empty, but `Components` is used only when the
    /// retained result cannot be expressed by a singular trim variant.
    /// Points come from explicit carrier points. Clipping a curve to a
    /// single point does not add it to this collection.
    Components {
        /// Isolated exact point contacts.
        point_contacts: Vec<Point3>,
        /// Finite exact curve fragments with their available operand charts.
        surface_curve_fragments: Vec<SurfaceIntersectionCurve>,
    },
    /// One exact isolated point lies on both face trims.
    PointContact(
        /// Represented location shared by the two closed trims.
        Point3,
    ),
    /// The complete carrier relation misses at least one face trim.
    NoContact,
    /// No positive-length fragment survives the curve clipping pass.
    /// Isolated contacts can still exist. Native plane-line clipping
    /// also omits spans running along the face boundary.
    NoCurveInterior,
    /// Hypercurve could not certify the trim operation.
    Unresolved(
        /// Reason Hypercurve could not complete this decision.
        UncertaintyReason,
    ),
}

/// One retained candidate relation between model-local faces from two solids.
#[derive(Clone, Debug)]
pub struct ArenaFacePairIntersection {
    /// Source face in the first revision.
    first_face: FaceId,
    /// Source face in the second revision.
    second_face: FaceId,
    /// Complete-carrier intersection or explicit lack of a usable carrier representation.
    relation: FacePairRelation,
    /// Finite-face evidence, including unavailable or unresolved clipping.
    trim: FacePairTrim,
}

impl ArenaFacePairIntersection {
    /// Returns the face ID from the first model.
    pub const fn first_face(&self) -> FaceId {
        self.first_face
    }

    /// Returns the face ID from the second model.
    pub const fn second_face(&self) -> FaceId {
        self.second_face
    }

    /// Returns the retained complete-carrier relation.
    pub const fn relation(&self) -> &FacePairRelation {
        &self.relation
    }

    /// Returns exact face-trim evidence for the carrier relation.
    pub const fn trim(&self) -> &FacePairTrim {
        &self.trim
    }
}

/// Certified broad-phase and exact carrier evidence for two solids.
///
/// Supported exact carrier intersections retain face-trim evidence, including
/// spatial line and planar-clipped conic fragments. This object is the stable
/// input to intersection-driven splitting: it distinguishes certified AABB
/// rejection, exact carrier/finite-face disjointness, retained intersections/coincidence,
/// unsupported carrier pairs, and unresolved trim decisions.
#[derive(Clone, Debug)]
pub struct ArenaSolidIntersectionGraph {
    /// Immutable revision owning the first face of each pair.
    first_model: ArenaModel,
    /// Selected first solid, including any void shells.
    first_solid: SolidId,
    /// Immutable revision owning the second face of each pair.
    second_model: ArenaModel,
    /// Selected second solid, including any void shells.
    second_solid: SolidId,
    /// Checked Cartesian product of the two face counts before rejection.
    candidate_pairs: usize,
    /// Pairs removed by a strictly positive gap between certified boxes.
    broad_phase_rejections: usize,
    /// Remaining pairs removed by empty carrier intersection or plane separation.
    exact_disjoint_pairs: usize,
    /// Retained exact nonempty carrier relations, even when finite trims miss.
    exact_intersection_pairs: usize,
    /// Pairs still lacking a consumable carrier relation after separation tests.
    unsupported_pairs: usize,
    /// Spatial fragments in curve and mixed results, excluding coincident boundary
    /// traces.
    trimmed_curve_fragments: usize,
    /// Exact carrier pairs marked `FacePairTrim::Unresolved`.
    unresolved_trim_pairs: usize,
    /// Surviving pairs in nested operand face order. Both revisions stay live for later
    /// partitioning.
    intersections: Vec<ArenaFacePairIntersection>,
}

impl ArenaSolidIntersectionGraph {
    /// Returns the complete Cartesian face-pair count before broad phase.
    pub const fn candidate_pairs(&self) -> usize {
        self.candidate_pairs
    }

    /// Returns the number of pairs rejected by certified disjoint bounds.
    pub const fn broad_phase_rejections(&self) -> usize {
        self.broad_phase_rejections
    }

    /// Returns surviving pairs proved disjoint by their carriers or by strict
    /// plane separation of a finite face bound.
    pub const fn exact_disjoint_pairs(&self) -> usize {
        self.exact_disjoint_pairs
    }

    /// Returns the number of retained pairs with exact nonempty carrier
    /// relations.
    pub const fn exact_intersection_pairs(&self) -> usize {
        self.exact_intersection_pairs
    }

    /// Returns the number of broad-phase survivors outside the carrier matrix.
    pub const fn unsupported_pairs(&self) -> usize {
        self.unsupported_pairs
    }

    /// Count clipped spatial fragments, including those in mixed results.
    /// Coincident traces and planar boundary ranges are excluded.
    pub const fn trimmed_curve_fragments(&self) -> usize {
        self.trimmed_curve_fragments
    }

    /// Returns the number of exact carrier pairs whose trim certification
    /// remains unresolved.
    pub const fn unresolved_trim_pairs(&self) -> usize {
        self.unresolved_trim_pairs
    }

    /// Returns retained intersecting, coincident, and unsupported pairs.
    pub fn intersections(&self) -> &[ArenaFacePairIntersection] {
        &self.intersections
    }

    /// Partitions every planar first-model face that has retained curve
    /// fragments.
    ///
    /// Source faces are processed by stable face ID. Each face's traces are
    /// independently canonicalized by [`ArenaModel::split_face_by_curves`], so
    /// face-pair enumeration and curve direction cannot alter result topology.
    pub fn partition_first_planar_faces(
        &self,
    ) -> Result<(ArenaModel, Vec<ArenaFacePartition>), BooleanError> {
        crate::context::strict(|| partition_graph_planar_faces(&self.first_model, self, true))
    }

    /// Partitions every planar second-model face that has retained curve
    /// fragments.
    ///
    /// Curved traces remain an explicit topology error until the curved-face
    /// splitter is available.
    pub fn partition_second_planar_faces(
        &self,
    ) -> Result<(ArenaModel, Vec<ArenaFacePartition>), BooleanError> {
        crate::context::strict(|| partition_graph_planar_faces(&self.second_model, self, false))
    }

    /// Partitions every first-model face carrying a transferable exact curve.
    ///
    /// Planar support traces and retained two-pcurve surface traces share one
    /// exact arrangement. A positive-length carrier without a transferable
    /// pcurve is an explicit error rather than a silently skipped face.
    pub fn partition_first_faces(
        &self,
    ) -> Result<(ArenaModel, Vec<ArenaFacePartition>), BooleanError> {
        crate::context::strict(|| partition_graph_faces(&self.first_model, self, true))
    }

    /// Partitions every second-model face carrying a transferable exact curve.
    ///
    /// Planar support traces and retained two-pcurve surface traces share one
    /// exact arrangement. A positive-length carrier without a transferable
    /// pcurve is an explicit error rather than a silently skipped face.
    pub fn partition_second_faces(
        &self,
    ) -> Result<(ArenaModel, Vec<ArenaFacePartition>), BooleanError> {
        crate::context::strict(|| partition_graph_faces(&self.second_model, self, false))
    }

    /// Partitions and exactly selects every first-operand face.
    pub fn select_first_faces(
        &self,
        operation: BooleanOperation,
    ) -> Result<ArenaFaceSelection, BooleanError> {
        crate::context::strict(|| select_graph_faces(self, operation, true))
    }

    /// Partitions and exactly selects every second-operand face.
    pub fn select_second_faces(
        &self,
        operation: BooleanOperation,
    ) -> Result<ArenaFaceSelection, BooleanError> {
        crate::context::strict(|| select_graph_faces(self, operation, false))
    }

    /// Partitions, selects, and identity-stitches all transferable result
    /// faces into validated connected solids.
    pub fn stitch_selected_faces(
        &self,
        operation: BooleanOperation,
    ) -> Result<ArenaBooleanResult, BooleanError> {
        crate::context::strict(|| stitch_graph_faces(self, operation))
    }
}

/// Failure to certify or represent a regularized solid Boolean.
#[derive(Clone, Debug)]
pub enum BooleanError {
    /// Union of two validated connected solids returned an impossible component
    /// count. This is a kernel invariant failure, not successful empty geometry.
    InvalidUnionComponentCount {
        /// Observed number of connected components (must be one or two).
        count: usize,
    },
    /// The operand pair is outside the active exact Boolean matrix.
    UnsupportedOperand,
    /// A prism union needs equal slabs, or its subtraction cutter does not
    /// contain the source slab. Other geometry routes may still apply.
    IncompatibleExtrusionSlabs,
    /// Hypercurve could not decide the exact planar Boolean.
    Unresolved(
        /// Reason Hypercurve could not complete this decision.
        UncertaintyReason,
    ),
    /// A geometry evaluation, strict predicate or count calculation failed.
    Geometry(
        /// Original geometry or predicate failure.
        GeometryError,
    ),
    /// A result model could not be constructed or validated.
    Construction(
        /// Construction or validation failure while assembling the result.
        ConstructionError,
    ),
    /// Exact intersection-driven topology editing failed.
    Topology(
        /// Original failure of an intersection-driven topology edit.
        TopologyEditError,
    ),
    /// An exact retained-model query failed.
    Query(
        /// Original query failure, including invalid references.
        QueryError,
    ),
    /// No certified parameter-interior witness was found for a face.
    FaceInteriorWitnessUnavailable {
        /// Face that could not supply a witness.
        face: FaceId,
        /// Last exact classification blocker, when one was encountered.
        reason: Option<UncertaintyReason>,
    },
    /// A coincident overlap requires a curved or otherwise unsupported split.
    CoplanarPartitionUnsupported {
        /// Face from the first operand.
        first_face: FaceId,
        /// Face from the second operand.
        second_face: FaceId,
    },
    /// A positive-length retained carrier lacks topology-transfer evidence on
    /// this face.
    FacePartitionUnsupported {
        /// Face whose retained curve cannot yet be transferred.
        face: FaceId,
    },
    /// A curved coincident face needs carrier-specific material-side ownership.
    FaceBoundaryOwnershipUnsupported {
        /// Curved face whose boundary ownership cannot yet be certified.
        face: FaceId,
    },
    /// Coincident opposite faces disagree about the material side.
    CoincidentOwnershipAmbiguous {
        /// Partitioned face whose ownership is ambiguous.
        face: FaceId,
    },
    /// A selected face still has unresolved coincident-boundary ownership.
    SelectedFaceUnresolved {
        /// Face that cannot be transferred soundly.
        face: FaceId,
    },
    /// A closed selected shell has no certified orientation witness.
    SelectedShellOrientationUnsupported {
        /// Shell whose outer/void role could not be certified.
        shell: ShellId,
    },
    /// A selected inward shell is not strictly contained by one outer component.
    UncontainedSelectedVoid {
        /// Inward shell that could not be assigned.
        shell: ShellId,
    },
    /// A selected inward shell is contained by multiple outer components.
    AmbiguousSelectedVoid {
        /// Inward shell with ambiguous ownership.
        shell: ShellId,
    },
    /// Both the optimized family kernel and the retained graph route failed.
    FallbackFailed {
        /// Failure from the optimized family kernel.
        optimized: Box<BooleanError>,
        /// Failure from the general retained graph route.
        graph: Box<BooleanError>,
    },
}

impl fmt::Display for BooleanError {
    /// Render the specific blocker, retaining both diagnostics for failed fallback.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidUnionComponentCount { count } => write!(
                formatter,
                "union of two connected solids returned {count} components"
            ),
            Self::UnsupportedOperand => {
                formatter.write_str("Boolean operands are outside the supported exact matrix")
            }
            Self::IncompatibleExtrusionSlabs => {
                formatter.write_str("the prism reduction cannot represent this operation over the supplied height intervals")
            }
            Self::Unresolved(reason) => {
                write!(formatter, "Boolean certification unresolved: {reason:?}")
            }
            Self::Geometry(error) => error.fmt(formatter),
            Self::Construction(error) => error.fmt(formatter),
            Self::Topology(error) => error.fmt(formatter),
            Self::Query(error) => error.fmt(formatter),
            Self::FaceInteriorWitnessUnavailable { face, reason } => {
                write!(
                    formatter,
                    "no exact interior witness is available for face {face:?}"
                )?;
                if let Some(reason) = reason {
                    write!(formatter, ": {reason:?}")?;
                }
                Ok(())
            }
            Self::CoplanarPartitionUnsupported {
                first_face,
                second_face,
            } => write!(
                formatter,
                "coincident planar faces {first_face:?} and {second_face:?} require a curved or \
                 unsupported split"
            ),
            Self::FacePartitionUnsupported { face } => {
                write!(
                    formatter,
                    "face {face:?} has a positive-length retained carrier without transferable pcurve evidence"
                )
            }
            Self::FaceBoundaryOwnershipUnsupported { face } => write!(
                formatter,
                "curved face {face:?} lies on the opposite boundary without certified material-side ownership"
            ),
            Self::CoincidentOwnershipAmbiguous { face } => {
                write!(
                    formatter,
                    "coincident ownership is ambiguous for face {face:?}"
                )
            }
            Self::SelectedFaceUnresolved { face } => {
                write!(formatter, "selected face {face:?} has unresolved ownership")
            }
            Self::SelectedShellOrientationUnsupported { shell } => write!(
                formatter,
                "selected shell {shell:?} has no certified outer/void orientation"
            ),
            Self::UncontainedSelectedVoid { shell } => {
                write!(
                    formatter,
                    "selected inward shell {shell:?} has no containing outer shell"
                )
            }
            Self::AmbiguousSelectedVoid { shell } => write!(
                formatter,
                "selected inward shell {shell:?} is contained by multiple outer shells"
            ),
            Self::FallbackFailed { optimized, graph } => write!(
                formatter,
                "optimized Boolean failed ({optimized}); retained graph fallback failed ({graph})"
            ),
        }
    }
}

impl std::error::Error for BooleanError {
    /// Expose a single underlying error when present. Inspect both fields
    /// directly for a failed pair of routes.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Geometry(error) => Some(error),
            Self::Construction(error) => Some(error),
            Self::Topology(error) => Some(error),
            Self::Query(error) => Some(error),
            // FallbackFailed retains both causes in its public fields.
            _ => None,
        }
    }
}

impl From<GeometryError> for BooleanError {
    /// Preserve the original geometry or predicate failure for inspection.
    fn from(value: GeometryError) -> Self {
        Self::Geometry(value)
    }
}

impl From<ConstructionError> for BooleanError {
    /// Preserve the original model construction failure for inspection.
    fn from(value: ConstructionError) -> Self {
        Self::Construction(value)
    }
}

impl From<TopologyEditError> for BooleanError {
    /// Preserve the original topology edit failure for inspection.
    fn from(value: TopologyEditError) -> Self {
        Self::Topology(value)
    }
}

impl From<QueryError> for BooleanError {
    /// Preserve the original retained model query failure for inspection.
    fn from(value: QueryError) -> Self {
        Self::Query(value)
    }
}

/// Split planar faces of the chosen operand using available graph traces and coplanar
/// straight supports from the other solid. Skip nonplanes and point-only or
/// unresolved trims. Reject unavailable coincident cuts and unsupported region
/// transfers. Edits run in face order on a clone. This partial diagnostic pass does
/// not establish readiness for selection.
fn partition_graph_planar_faces(
    model: &ArenaModel,
    graph: &ArenaSolidIntersectionGraph,
    first: bool,
) -> Result<(ArenaModel, Vec<ArenaFacePartition>), BooleanError> {
    let mut traces = BTreeMap::<FaceId, Vec<Curve3>>::new();
    for pair in &graph.intersections {
        let face = if first {
            pair.first_face
        } else {
            pair.second_face
        };
        let Some(face_record) = model.face(face) else {
            return Err(BooleanError::Topology(
                TopologyEditError::InvalidReference {
                    kind: crate::EntityKind::Face,
                    index: face.index(),
                },
            ));
        };
        if model
            .surface(face_record.surface())
            .expect("validated graph face surface")
            .kind()
            != crate::SurfaceKind::Plane
        {
            continue;
        }
        if matches!(
            (&pair.relation, &pair.trim),
            (
                FacePairRelation::Exact(SurfaceSurfaceIntersection::Coincident),
                FacePairTrim::NotAvailable
            )
        ) {
            return Err(BooleanError::CoplanarPartitionUnsupported {
                first_face: pair.first_face,
                second_face: pair.second_face,
            });
        }
        match &pair.trim {
            FacePairTrim::CurveFragments(fragments) => {
                for fragment in planar_line_support_split_traces(model, face, fragments)? {
                    push_unique_planar_trace(traces.entry(face).or_default(), fragment)?;
                }
            }
            FacePairTrim::SurfaceCurveFragments(fragments) => {
                let curves = fragments
                    .iter()
                    .map(|fragment| fragment.curve().clone())
                    .collect::<Vec<_>>();
                for fragment in planar_line_support_split_traces(model, face, &curves)? {
                    push_unique_planar_trace(traces.entry(face).or_default(), fragment)?;
                }
            }
            FacePairTrim::Components {
                surface_curve_fragments,
                ..
            } => {
                let curves = surface_curve_fragments
                    .iter()
                    .map(|fragment| fragment.curve().clone())
                    .collect::<Vec<_>>();
                for fragment in planar_line_support_split_traces(model, face, &curves)? {
                    push_unique_planar_trace(traces.entry(face).or_default(), fragment)?;
                }
            }
            FacePairTrim::CoincidentFaces {
                first_traces,
                second_traces,
            } => {
                let fragments = if first { first_traces } else { second_traces };
                if !fragments.is_empty() {
                    for fragment in fragments {
                        push_unique_planar_trace(
                            traces.entry(face).or_default(),
                            fragment.curve().clone(),
                        )?;
                    }
                }
            }
            FacePairTrim::SurfaceRegion {
                parameterized_on, ..
            } => {
                let operand = if first {
                    SurfaceIntersectionOperand::First
                } else {
                    SurfaceIntersectionOperand::Second
                };
                if operand != *parameterized_on {
                    return Err(BooleanError::FacePartitionUnsupported { face });
                }
                let Some(region_traces) = surface_region_plane_traces(graph, pair)? else {
                    return Err(BooleanError::FacePartitionUnsupported { face });
                };
                for fragment in region_traces {
                    push_unique_planar_trace(traces.entry(face).or_default(), fragment)?;
                }
            }
            FacePairTrim::NotAvailable
            | FacePairTrim::CompleteCarrier
            | FacePairTrim::PointContact(_)
            | FacePairTrim::NoContact
            | FacePairTrim::PlanarBoundaryContact { .. }
            | FacePairTrim::NoCurveInterior
            | FacePairTrim::Unresolved(_) => {}
        }
    }
    let (source_solid, opposite_model, opposite_solid) = if first {
        (graph.first_solid, &graph.second_model, graph.second_solid)
    } else {
        (graph.second_solid, &graph.first_model, graph.first_solid)
    };
    add_opposite_planar_edge_supports(
        model,
        source_solid,
        opposite_model,
        opposite_solid,
        &mut traces,
    )?;

    let mut staged = model.clone();
    let mut partitions = Vec::with_capacity(traces.len());
    for (face, curves) in traces {
        let (next, partition) = staged.split_face_by_curves(face, &curves)?;
        staged = next;
        partitions.push(partition);
    }
    Ok((staged, partitions))
}

/// Partition the chosen operand before classifying material. Collect straight planar
/// cuts and charted traces by face, converting cuts to charted intervals when both
/// occur. Reject unresolved trims, unsupported carriers, missing target charts and
/// failed edits. Isolated points and boundary-only evidence require no split. Return
/// the staged revision and partitions in source face order.
fn partition_graph_faces(
    model: &ArenaModel,
    graph: &ArenaSolidIntersectionGraph,
    first: bool,
) -> Result<(ArenaModel, Vec<ArenaFacePartition>), BooleanError> {
    let mut planar_traces = BTreeMap::<FaceId, Vec<Curve3>>::new();
    let mut surface_traces = BTreeMap::<FaceId, Vec<SurfaceIntersectionCurve>>::new();
    for pair in &graph.intersections {
        let face = if first {
            pair.first_face
        } else {
            pair.second_face
        };
        let face_record = model.face(face).ok_or(BooleanError::Topology(
            TopologyEditError::InvalidReference {
                kind: crate::EntityKind::Face,
                index: face.index(),
            },
        ))?;
        let surface = model
            .surface(face_record.surface())
            .expect("validated graph face surface");
        match &pair.trim {
            FacePairTrim::SurfaceCurveFragments(fragments) => {
                if surface.kind() == crate::SurfaceKind::Plane
                    && fragments
                        .iter()
                        .all(|fragment| fragment.curve().kind() == crate::Curve3Kind::Line)
                {
                    let curves = fragments
                        .iter()
                        .map(|fragment| fragment.curve().clone())
                        .collect::<Vec<_>>();
                    for fragment in planar_line_support_split_traces(model, face, &curves)? {
                        push_unique_planar_trace(planar_traces.entry(face).or_default(), fragment)?;
                    }
                } else {
                    surface_traces
                        .entry(face)
                        .or_default()
                        .extend(fragments.iter().cloned());
                }
            }
            FacePairTrim::Components {
                surface_curve_fragments,
                ..
            } => {
                if surface.kind() == crate::SurfaceKind::Plane
                    && surface_curve_fragments
                        .iter()
                        .all(|fragment| fragment.curve().kind() == crate::Curve3Kind::Line)
                {
                    let curves = surface_curve_fragments
                        .iter()
                        .map(|fragment| fragment.curve().clone())
                        .collect::<Vec<_>>();
                    for fragment in planar_line_support_split_traces(model, face, &curves)? {
                        push_unique_planar_trace(planar_traces.entry(face).or_default(), fragment)?;
                    }
                } else {
                    surface_traces
                        .entry(face)
                        .or_default()
                        .extend(surface_curve_fragments.iter().cloned());
                }
            }
            FacePairTrim::CurveFragments(fragments) => {
                if surface.kind() != crate::SurfaceKind::Plane {
                    return Err(BooleanError::FacePartitionUnsupported { face });
                }
                for fragment in planar_line_support_split_traces(model, face, fragments)? {
                    push_unique_planar_trace(planar_traces.entry(face).or_default(), fragment)?;
                }
            }
            FacePairTrim::CoincidentFaces {
                first_traces,
                second_traces,
            } => {
                let fragments = if first { first_traces } else { second_traces };
                for fragment in fragments {
                    if surface.kind() == crate::SurfaceKind::Plane
                        && fragment.curve().kind() == crate::Curve3Kind::Line
                    {
                        push_unique_planar_trace(
                            planar_traces.entry(face).or_default(),
                            fragment.curve().clone(),
                        )?;
                    } else {
                        surface_traces
                            .entry(face)
                            .or_default()
                            .push(fragment.clone());
                    }
                }
            }
            FacePairTrim::Unresolved(reason) => return Err(BooleanError::Unresolved(*reason)),
            FacePairTrim::SurfaceRegion {
                parameterized_on,
                covers_contained_face,
                ..
            } => {
                let operand = if first {
                    SurfaceIntersectionOperand::First
                } else {
                    SurfaceIntersectionOperand::Second
                };
                if operand == *parameterized_on {
                    if surface.kind() != crate::SurfaceKind::Plane {
                        return Err(BooleanError::FacePartitionUnsupported { face });
                    }
                    let Some(region_traces) = surface_region_plane_traces(graph, pair)? else {
                        return Err(BooleanError::FacePartitionUnsupported { face });
                    };
                    for fragment in region_traces {
                        push_unique_planar_trace(planar_traces.entry(face).or_default(), fragment)?;
                    }
                } else if !covers_contained_face {
                    let Some(region_traces) = surface_region_contained_traces(graph, pair)? else {
                        return Err(BooleanError::FacePartitionUnsupported { face });
                    };
                    surface_traces
                        .entry(face)
                        .or_default()
                        .extend(region_traces);
                }
            }
            FacePairTrim::NotAvailable | FacePairTrim::CompleteCarrier => match &pair.relation {
                FacePairRelation::Unsupported => {
                    return Err(BooleanError::FacePartitionUnsupported { face });
                }
                FacePairRelation::Exact(
                    SurfaceSurfaceIntersection::None
                    | SurfaceSurfaceIntersection::Point(_)
                    | SurfaceSurfaceIntersection::Points(_),
                ) => {}
                FacePairRelation::Exact(_) => {
                    return Err(BooleanError::FacePartitionUnsupported { face });
                }
            },
            FacePairTrim::PointContact(_)
            | FacePairTrim::NoContact
            | FacePairTrim::PlanarBoundaryContact { .. }
            | FacePairTrim::NoCurveInterior => {}
        }
    }

    let (source_solid, opposite_model, opposite_solid) = if first {
        (graph.first_solid, &graph.second_model, graph.second_solid)
    } else {
        (graph.second_solid, &graph.first_model, graph.first_solid)
    };
    add_opposite_planar_edge_supports(
        model,
        source_solid,
        opposite_model,
        opposite_solid,
        &mut planar_traces,
    )?;

    let operand = if first {
        SurfaceIntersectionOperand::First
    } else {
        SurfaceIntersectionOperand::Second
    };
    let mut staged = model.clone();
    let mut partitions = Vec::new();
    for (face, curves) in planar_traces {
        let requires_surface_partition = surface_traces.contains_key(&face)
            || curves
                .iter()
                .any(|curve| curve.kind() != crate::Curve3Kind::Line);
        if requires_surface_partition {
            let surface = model
                .surface(model.face(face).expect("validated graph face").surface())
                .expect("validated graph face surface");
            let retained = surface_traces.entry(face).or_default();
            for curve in curves {
                retained.extend(retain_planar_surface_trace_boundary_contacts(
                    model, face, curve, surface, operand,
                )?);
            }
        } else {
            let (next, partition) = staged.split_face_by_curves(face, &curves)?;
            staged = next;
            partitions.push(partition);
        }
    }
    for (face, mut curves) in surface_traces {
        if curves.is_empty() {
            continue;
        }
        if curves
            .iter()
            .any(|curve| !curve.pcurve(operand).is_available())
        {
            return Err(BooleanError::FacePartitionUnsupported { face });
        }
        let surface = staged
            .surface(staged.face(face).expect("validated graph face").surface())
            .expect("validated graph face surface");
        if matches!(
            surface.kind(),
            crate::SurfaceKind::Plane | crate::SurfaceKind::Sphere
        ) {
            curves = coalesce_circle_traces(surface, curves, operand)?;
        } else if surface.kind() == crate::SurfaceKind::Cylinder {
            curves = periodic::axial_support_traces(&staged, face, curves, operand)?;
            curves = periodic::disjoint_iso_traces(curves, operand)?;
        }
        // Several face pairs can trace the same curve on this face (for
        // example a curved edge shared by coincident walls): keep one.
        curves = unique_surface_traces(curves, operand, surface)?;
        let (next, partition) = staged.split_face_by_surface_curves(face, &curves, operand)?;
        staged = next;
        partitions.push(partition);
    }
    partitions.sort_by_key(|partition| partition.source_face);
    Ok((staged, partitions))
}

/// Drops traces proved to repeat an earlier trace on the same face: equal
/// exact spatial data, or face-parameter curves whose complete relation is a
/// single closed overlap spanning both whole parameter domains.
fn unique_surface_traces(
    curves: Vec<SurfaceIntersectionCurve>,
    operand: SurfaceIntersectionOperand,
    surface: &Surface,
) -> Result<Vec<SurfaceIntersectionCurve>, BooleanError> {
    // Among proved repeats keep the authored native form (line, circle,
    // rational Bézier) over a generated image, so it stitches to the
    // operand edge it repeats.
    let rank = |curve: &SurfaceIntersectionCurve| match curve.curve().kind() {
        Curve3Kind::Line => 0,
        Curve3Kind::CircleArc => 1,
        Curve3Kind::RationalBezier => 2,
        _ => 3,
    };
    let mut kept: Vec<(SurfaceIntersectionCurve, Curve2)> = Vec::with_capacity(curves.len());
    'candidates: for curve in curves {
        // Compare a certified tensor iso-curve through its native projection
        // when this face is planar. The existing iso-curve chart law proves
        // the entire spatial image, and the trace proves incidence with this
        // plane. Keep the original trace/pcurve for subsequent face editing.
        let image = if surface.kind() == crate::SurfaceKind::Plane
            && let Some(iso) = curve.curve().tensor_image_as_iso_curve()?
        {
            SurfaceIntersectionCurve::on_plane(iso, surface)?
                .pcurve(SurfaceIntersectionOperand::First)
                .materialize()?
                .curve()
                .clone()
        } else {
            curve.pcurve(operand).materialize()?.curve().clone()
        };
        for (existing, existing_image) in kept.iter_mut() {
            if matches!(
                crate::topology::compare_curve3_exact_data(
                    &curve.curve().exact_data(),
                    &existing.curve().exact_data(),
                ),
                Ok(Ordering::Equal)
            ) {
                continue 'candidates;
            }
            let relation = image
                .intersect_curve(existing_image)
                .map_err(GeometryError::from)?;
            if relation.is_complete()
                && relation.contacts().is_empty()
                && let [overlap] = relation.overlaps()
                && overlap.includes_start()
                && overlap.includes_end()
                && covers_whole_domain(overlap.first_range(), &image)?
                && covers_whole_domain(overlap.second_range(), existing_image)?
            {
                if rank(&curve) < rank(existing) {
                    *existing = curve;
                    *existing_image = image;
                }
                continue 'candidates;
            }
        }
        kept.push((curve, image));
    }
    Ok(kept.into_iter().map(|(curve, _)| curve).collect())
}

/// Whether an overlap range spans the curve's whole scalar parameter domain;
/// unrepresentable endpoints prove nothing.
fn covers_whole_domain(
    range: &hypercurve::CurveParameterRange2,
    curve: &Curve2,
) -> Result<bool, GeometryError> {
    let domain = curve.parameter_domain();
    let (Some(start), Some(end), Some(lower), Some(upper)) = (
        range.start().scalar(),
        range.end().scalar(),
        domain.start().scalar(),
        domain.end().scalar(),
    ) else {
        return Ok(false);
    };
    let equal = |a: &Real, b: &Real| -> Result<bool, GeometryError> {
        Ok(exact_order(a, b)? == Ordering::Equal)
    };
    Ok(
        (equal(start, lower)? && equal(end, upper)?)
            || (equal(start, upper)? && equal(end, lower)?),
    )
}

/// Prepare a planar support for splitting alongside charted traces. Clip in the
/// selected operand and keep the incident boundary records at each retained interval
/// end. Distinguish missing interval support from an unresolved classification.
fn retain_planar_surface_trace_boundary_contacts(
    model: &ArenaModel,
    face: FaceId,
    curve: Curve3,
    surface: &Surface,
    operand: SurfaceIntersectionOperand,
) -> Result<Vec<SurfaceIntersectionCurve>, BooleanError> {
    let trace = SurfaceIntersectionCurve::on_plane(curve, surface)?;
    let intervals = match retained_curve_face_intervals(
        model,
        face,
        trace.pcurve(operand),
        trace.curve(),
        None,
    )? {
        Classification::Decided(Some(intervals)) => intervals,
        Classification::Decided(None) => {
            return Err(BooleanError::FacePartitionUnsupported { face });
        }
        Classification::Uncertain(reason) => {
            return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
        }
    };
    intervals
        .into_iter()
        .map(
            |interval| -> Result<SurfaceIntersectionCurve, BooleanError> {
                Ok(trace
                    .trimmed_interval(&interval.start, &interval.end)?
                    .with_boundary_contacts(
                        operand,
                        interval.start_contacts,
                        interval.end_contacts,
                    ))
            },
        )
        .collect()
}

/// Identify the containing plane and contained face from the original graph
/// revisions. Request plane cuts from the projected boundary. Return `None` without
/// the containment relation or an admitted transfer and propagate proof failures.
fn surface_region_plane_traces(
    graph: &ArenaSolidIntersectionGraph,
    pair: &ArenaFacePairIntersection,
) -> Result<Option<Vec<Curve3>>, BooleanError> {
    let FacePairRelation::Exact(SurfaceSurfaceIntersection::ContainedSurface(contained)) =
        &pair.relation
    else {
        return Ok(None);
    };
    let (contained_model, contained_face, plane_model, plane_face) = match contained {
        SurfaceIntersectionOperand::First => (
            &graph.first_model,
            pair.first_face,
            &graph.second_model,
            pair.second_face,
        ),
        SurfaceIntersectionOperand::Second => (
            &graph.second_model,
            pair.second_face,
            &graph.first_model,
            pair.first_face,
        ),
    };
    contained_face_boundary_traces_on_plane(
        contained_model,
        contained_face,
        plane_model,
        plane_face,
    )
}

/// Transfer the plane boundary into the chart of the partially covered face in the
/// original operand order. Return `None` when containment or the inverse transfer is
/// unavailable. Propagate geometric and topology errors.
fn surface_region_contained_traces(
    graph: &ArenaSolidIntersectionGraph,
    pair: &ArenaFacePairIntersection,
) -> Result<Option<Vec<SurfaceIntersectionCurve>>, BooleanError> {
    let FacePairRelation::Exact(SurfaceSurfaceIntersection::ContainedSurface(contained)) =
        &pair.relation
    else {
        return Ok(None);
    };
    let (contained_model, contained_face, plane_model, plane_face) = match contained {
        SurfaceIntersectionOperand::First => (
            &graph.first_model,
            pair.first_face,
            &graph.second_model,
            pair.second_face,
        ),
        SurfaceIntersectionOperand::Second => (
            &graph.second_model,
            pair.second_face,
            &graph.first_model,
            pair.first_face,
        ),
    };
    contained_face_boundary_traces_from_plane(
        contained_model,
        contained_face,
        plane_model,
        plane_face,
    )
}

/// Prepare circular cuts for one plane or sphere. With at least two circles normalize
/// traversal, group by common angular parameterization and join proved ranges. Planes
/// also admit a separate image-based pass. Preserve noncircles and propagate failed
/// comparisons and reversals. Group discovery can compare every pair.
fn coalesce_circle_traces(
    surface: &Surface,
    curves: Vec<SurfaceIntersectionCurve>,
    operand: SurfaceIntersectionOperand,
) -> Result<Vec<SurfaceIntersectionCurve>, BooleanError> {
    if curves
        .iter()
        .filter(|trace| trace.curve().kind() == crate::Curve3Kind::CircleArc)
        .take(2)
        .count()
        < 2
    {
        return Ok(curves);
    }

    let mut normalized = Vec::with_capacity(curves.len());
    let mut result = Vec::new();
    for curve in curves {
        if curve.curve().kind() != crate::Curve3Kind::CircleArc {
            result.push(curve);
            continue;
        }
        let Curve3ExactData::EllipseArc(data) = curve.curve().exact_data() else {
            unreachable!("circle kind carries ellipse-arc exact data");
        };
        normalized.push(if data.direction < 0 {
            curve.reversed()?
        } else {
            curve
        });
    }
    let mut groups: Vec<Vec<SurfaceIntersectionCurve>> = Vec::new();
    for curve in normalized {
        let mut matching = None;
        for (index, group) in groups.iter().enumerate() {
            if circle_supports_equal(group[0].curve(), curve.curve())? {
                matching = Some(index);
                break;
            }
        }
        match matching {
            Some(index) => groups[index].push(curve),
            None => groups.push(vec![curve]),
        }
    }
    for group in groups {
        result.extend(coalesce_circle_group(surface, group, operand)?);
    }
    if surface.kind() == crate::SurfaceKind::Plane {
        circle_traces::coalesce_planar_images(surface, result)
    } else {
        Ok(result)
    }
}

/// Check two normalized circles for the same center, frame, radii, direction and
/// angular phase relative to the spatial parameter. Other frames can trace the same
/// image without passing this test. Propagate undecided equality.
fn circle_supports_equal(first: &Curve3, second: &Curve3) -> Result<bool, GeometryError> {
    let (Curve3ExactData::EllipseArc(first), Curve3ExactData::EllipseArc(second)) =
        (first.exact_data(), second.exact_data())
    else {
        return Ok(false);
    };
    Ok(first.circle
        && second.circle
        && first.direction == second.direction
        && points_exactly_equal(&first.center, &second.center)?
        && vectors_exactly_equal(&first.x, &second.x)?
        && vectors_exactly_equal(&first.y, &second.y)?
        && exact_order(&first.x_radius, &second.x_radius)? == Ordering::Equal
        && exact_order(&first.y_radius, &second.y_radius)? == Ordering::Equal
        && exact_order(
            &(&first.angle_at_start - &first.domain_start),
            &(&second.angle_at_start - &second.domain_start),
        )? == Ordering::Equal)
}

/// Order positive arcs in one angular chart and discard exact parameterized repeats.
/// Merge overlapping or touching intervals. Across a single-turn seam join only the
/// two abutting planar ranges, preserving other gaps. A spherical split requires full
/// coverage and a common certified target latitude map. Leave incompatible pieces
/// separate. Original graph incidences remain available. Sorting and duplicate checks
/// can take quadratic work.
fn coalesce_circle_group(
    surface: &Surface,
    normalized: Vec<SurfaceIntersectionCurve>,
    operand: SurfaceIntersectionOperand,
) -> Result<Vec<SurfaceIntersectionCurve>, BooleanError> {
    if normalized.len() < 2 {
        return Ok(normalized);
    }
    let Curve3ExactData::EllipseArc(reference) = normalized[0].curve().exact_data() else {
        unreachable!("normalized circle retains conic data");
    };
    let mut ordered: Vec<SurfaceIntersectionCurve> = Vec::with_capacity(normalized.len());
    for curve in normalized {
        // Two incident source faces can report the same existing seam. The
        // graph retains both incidences; the target face needs one copy of the
        // complete trace. Support or endpoint equality alone is insufficient.
        if ordered.iter().any(|existing| {
            curve_domains_certify_same_parameterization(
                curve.curve(),
                curve.curve().domain(),
                existing.curve(),
                existing.curve().domain(),
            )
        }) {
            continue;
        }
        let mut insertion = ordered.len();
        while insertion > 0
            && exact_order(
                curve.curve().domain().represented_start()?,
                ordered[insertion - 1]
                    .curve()
                    .domain()
                    .represented_start()?,
            )? == Ordering::Less
        {
            insertion -= 1;
        }
        ordered.insert(insertion, curve);
    }
    let normalized = ordered;
    let start = normalized[0].curve().domain().represented_start()?.clone();
    let mut end = start.clone();
    let mut ranges = Vec::<(Real, Real)>::new();
    for curve in &normalized {
        let domain = curve.curve().domain();
        if exact_order(domain.represented_start()?, domain.represented_end()?)? != Ordering::Less {
            return Ok(normalized);
        }
        if ranges.is_empty() || exact_order(domain.represented_start()?, &end)? == Ordering::Greater
        {
            ranges.push((
                domain.represented_start()?.clone(),
                domain.represented_end()?.clone(),
            ));
        } else {
            ranges.last_mut().expect("a preceding interval").1 =
                exact_max(&end, domain.represented_end()?)?;
        }
        end = exact_max(&end, domain.represented_end()?)?;
    }
    let span_order = exact_order(&(&end - &start), &Real::tau())?;
    if ranges.len() > 1 {
        if surface.kind() != crate::SurfaceKind::Plane || span_order != Ordering::Equal {
            return Ok(normalized);
        }
        // The first and last connected intervals meet at the periodic seam.
        // Lift only the first interval by one complete period. Other gaps
        // remain separate components of the exact trace union.
        let first = ranges.remove(0);
        ranges.last_mut().expect("at least two intervals").1 = first.1 + Real::tau();
        return ranges
            .into_iter()
            .map(|(start, end)| {
                let joined = Curve3::from_exact_data(Curve3ExactData::EllipseArc(Box::new(
                    EllipseArcExactData {
                        angle_at_start: &reference.angle_at_start + &start
                            - &reference.domain_start,
                        domain_start: start,
                        domain_end: end,
                        ..(*reference).clone()
                    },
                )))?;
                Ok(SurfaceIntersectionCurve::on_plane(joined, surface)?)
            })
            .collect();
    }
    if span_order == Ordering::Greater
        || (surface.kind() != crate::SurfaceKind::Plane && span_order != Ordering::Equal)
    {
        return Ok(normalized);
    }
    // The sorted intervals prove the entire union, including its interior.
    // A partial circle is useful when a preceding line trace creates the two
    // boundary attachments. Endpoint agreement alone never joins a gap.
    let joined =
        Curve3::from_exact_data(Curve3ExactData::EllipseArc(Box::new(EllipseArcExactData {
            angle_at_start: &reference.angle_at_start + &start - &reference.domain_start,
            domain_start: start,
            domain_end: end,
            ..*reference
        })))?;
    if surface.kind() == crate::SurfaceKind::Plane {
        return Ok(vec![SurfaceIntersectionCurve::on_plane(joined, surface)?]);
    }
    match SurfaceIntersectionCurve::joined_latitude(joined, &normalized, operand)? {
        Some(trace) => Ok(vec![trace]),
        None => Ok(normalized),
    }
}

/// Collect opposite edges once and visit them in index order for every source plane.
/// Extend a coplanar segment only if clipping proves an interior crossing. Skip
/// unsupported classifications of this optional probe. Propagate other undecided
/// tests, missing coordinates and construction errors. The supplementary cuts can
/// partition beyond the original segment.
fn add_opposite_planar_edge_supports(
    source_model: &ArenaModel,
    source_solid: SolidId,
    opposite_model: &ArenaModel,
    opposite_solid: SolidId,
    traces: &mut BTreeMap<FaceId, Vec<Curve3>>,
) -> Result<(), BooleanError> {
    let mut opposite_edges = Vec::new();
    for face_id in solid_faces(opposite_model, opposite_solid)? {
        let face = opposite_model
            .face(face_id)
            .expect("validated opposite face");
        for wire_id in face.outer().into_iter().chain(face.inner().iter().copied()) {
            for edge_use in opposite_model
                .wire(wire_id)
                .expect("validated opposite wire")
                .edge_uses()
            {
                let edge = opposite_model
                    .edge_use(*edge_use)
                    .expect("validated opposite use")
                    .edge();
                if !opposite_edges.contains(&edge) {
                    opposite_edges.push(edge);
                }
            }
        }
    }
    opposite_edges.sort_unstable();

    for face_id in solid_faces(source_model, source_solid)? {
        let face = source_model.face(face_id).expect("validated source face");
        let surface = source_model
            .surface(face.surface())
            .expect("validated source surface");
        if surface.kind() != crate::SurfaceKind::Plane {
            continue;
        }
        let origin = surface
            .plane_origin()
            .expect("planar support collection requires a plane");
        let (u, v) = surface
            .plane_directions()
            .expect("planar support collection requires a plane");
        let normal = u.cross(v);
        for edge_id in &opposite_edges {
            let edge = opposite_model
                .edge(*edge_id)
                .expect("validated opposite edge");
            let curve = opposite_model
                .curve(edge.curve())
                .expect("validated opposite curve");
            if curve.kind() != crate::Curve3Kind::Line {
                continue;
            }
            let start = opposite_model
                .vertex(edge.start())
                .expect("validated opposite vertex")
                .point();
            let end = opposite_model
                .vertex(edge.end())
                .expect("validated opposite vertex")
                .point();
            let plane_value = normal.dot(&crate::Vector3::from(origin.clone()));
            if start.compare_linear_form(&normal, &plane_value)? != Ordering::Equal
                || end.compare_linear_form(&normal, &plane_value)? != Ordering::Equal
            {
                continue;
            }
            let start = start
                .try_coordinates()
                .ok_or(GeometryError::UnrepresentablePoint)?;
            let end = end
                .try_coordinates()
                .ok_or(GeometryError::UnrepresentablePoint)?;
            let relevant = match trim_segment_to_planar_face(source_model, face_id, start, end)? {
                Classification::Decided(fragments) => {
                    let mut crosses_interior = false;
                    for fragment in &fragments {
                        if planar_trace_crosses_face_interior(source_model, face_id, fragment)? {
                            crosses_interior = true;
                            break;
                        }
                    }
                    crosses_interior
                }
                Classification::Uncertain(UncertaintyReason::Unsupported) => false,
                Classification::Uncertain(reason) => {
                    return Err(BooleanError::Unresolved(reason));
                }
            };
            if !relevant {
                continue;
            }
            let support = Curve3::line(start.clone(), end.clone())?;
            for trace in planar_line_support_split_traces(
                source_model,
                face_id,
                std::slice::from_ref(&support),
            )? {
                if planar_trace_crosses_face_interior(source_model, face_id, &trace)? {
                    push_unique_planar_trace(traces.entry(face_id).or_default(), trace)?;
                }
            }
        }
    }
    Ok(())
}

/// Test the represented midpoint of an already clipped planar interval. Require
/// strict interior membership and propagate undecided location. The caller supplies a
/// single cell between boundary events.
fn planar_trace_crosses_face_interior(
    model: &ArenaModel,
    face: FaceId,
    trace: &Curve3,
) -> Result<bool, GeometryError> {
    let middle = ((trace.domain().represented_start()? + trace.domain().represented_end()?)
        / Real::from(2))
    .map_err(GeometryError::Numeric)?;
    let point = trace.evaluate_real(&middle)?;
    let surface = face_surface(model, face);
    let parameter = project_to_plane(surface, &point)?;
    match crate::error::classified(
        planar_face_region(model, face)?.classify_point(&parameter.clone().into()),
    )? {
        Classification::Decided(RegionPointLocation::Inside) => Ok(true),
        Classification::Decided(RegionPointLocation::Outside | RegionPointLocation::Boundary) => {
            Ok(false)
        }
        Classification::Uncertain(reason) => {
            Err(GeometryError::PlanarClassificationUnresolved(reason))
        }
    }
}

/// Extend each straight cut to the chart bounds, clip its entire support to the face
/// interior and combine repeated intervals. Pass nonlines through unchanged and
/// preserve unresolved classifications or geometry errors.
fn planar_line_support_split_traces(
    model: &ArenaModel,
    face: FaceId,
    fragments: &[Curve3],
) -> Result<Vec<Curve3>, BooleanError> {
    let mut traces = Vec::new();
    for fragment in fragments {
        if fragment.kind() != crate::Curve3Kind::Line {
            traces.push(fragment.clone());
            continue;
        }
        let start = fragment.evaluate_real(fragment.domain().represented_start()?)?;
        let end = fragment.evaluate_real(fragment.domain().represented_end()?)?;
        let direction = &end - &start;
        let span = match spanning_segment_on_planar_face(model, face, &start, &direction)? {
            Classification::Decided(span) => span,
            Classification::Uncertain(reason) => return Err(BooleanError::Unresolved(reason)),
        };
        let Some((span_start, span_end)) = span else {
            continue;
        };
        match trim_segment_to_planar_face(model, face, &span_start, &span_end)? {
            Classification::Decided(fragments) => {
                for fragment in fragments {
                    push_unique_planar_trace(&mut traces, fragment)?;
                }
            }
            Classification::Uncertain(reason) => return Err(BooleanError::Unresolved(reason)),
        }
    }
    Ok(traces)
}

/// Skip certified duplicate parameterized traces. Union collinear closed line
/// intervals that meet, restarting the scan after each extension. Keep strict gaps
/// and other curve families separate. Propagate ordering or construction errors.
/// Discard the staged vector on failure since earlier merges can have removed
/// entries.
fn push_unique_planar_trace(
    traces: &mut Vec<Curve3>,
    mut candidate: Curve3,
) -> Result<(), GeometryError> {
    let mut index = 0;
    while index < traces.len() {
        let trace = &traces[index];
        if curve_domains_certify_same_parameterization(
            &candidate,
            candidate.domain(),
            trace,
            trace.domain(),
        ) {
            return Ok(());
        }
        if candidate.kind() == Curve3Kind::Line && trace.kind() == Curve3Kind::Line {
            let start = trace.start()?;
            let direction = trace.end()? - &start;
            let a = candidate.start()? - &start;
            let b = candidate.end()? - &start;
            if exact_order(&direction.cross(&a).norm_squared(), &Real::zero())? == Ordering::Equal
                && exact_order(&direction.cross(&b).norm_squared(), &Real::zero())?
                    == Ordering::Equal
            {
                let norm = direction.norm_squared();
                let a = (a.dot(&direction) / &norm).map_err(GeometryError::Numeric)?;
                let b = (b.dot(&direction) / norm).map_err(GeometryError::Numeric)?;
                let lower = exact_min(&a, &b)?;
                let upper = exact_max(&a, &b)?;
                if exact_order(&lower, &Real::one())? != Ordering::Greater
                    && exact_order(&upper, &Real::zero())? != Ordering::Less
                {
                    if exact_order(&lower, &Real::zero())? != Ordering::Less
                        && exact_order(&upper, &Real::one())? != Ordering::Greater
                    {
                        return Ok(());
                    }
                    // The complete collinear intervals overlap or meet. Their
                    // union is one split trace; the graph retains both source
                    // incidences. Strict separation, however tiny, is a gap.
                    candidate = Curve3::line(
                        start.clone() + direction.clone() * exact_min(&lower, &Real::zero())?,
                        start + direction * exact_max(&upper, &Real::one())?,
                    )?;
                    traces.remove(index);
                    index = 0;
                    continue;
                }
            }
        }
        index += 1;
    }
    traces.push(candidate);
    Ok(())
}

/// Partition one operand, then classify interior witnesses against the opposite
/// solid. Try direct coincident ownership for cylinders before spatial
/// classification. Prefer a nonboundary witness when possible. Resolve remaining
/// plane or cylinder boundaries or retain an explicit ownership blocker. Return the
/// edited revision with one classification per face or fail on missing evidence.
fn select_graph_faces(
    graph: &ArenaSolidIntersectionGraph,
    operation: BooleanOperation,
    first: bool,
) -> Result<ArenaFaceSelection, BooleanError> {
    let (source_model, source_solid, opposite_model, opposite_solid) = if first {
        (
            &graph.first_model,
            graph.first_solid,
            &graph.second_model,
            graph.second_solid,
        )
    } else {
        (
            &graph.second_model,
            graph.second_solid,
            &graph.first_model,
            graph.first_solid,
        )
    };
    let (model, partitions) = partition_graph_faces(source_model, graph, first)?;
    let mut faces = Vec::new();
    for face in solid_faces(&model, source_solid)? {
        let face_record = model.face(face).expect("validated solid face");
        let surface = model
            .surface(face_record.surface())
            .expect("validated face surface");
        let mut classified_witness = None;
        let mut boundary_action = None;
        for (witness, parameter) in face_interior_parameter_witnesses(&model, face)? {
            if surface.kind() == crate::SurfaceKind::Cylinder {
                let action = match resolve_coincident_boundary_action(
                    graph, operation, first, &model, face, &witness, &parameter,
                ) {
                    Ok(action) => action,
                    Err(
                        BooleanError::Geometry(GeometryError::PredicateUnresolved { .. })
                        | BooleanError::Unresolved(_),
                    ) => FaceSelectionAction::BoundaryNeedsResolution,
                    Err(error) => return Err(error),
                };
                if action != FaceSelectionAction::BoundaryNeedsResolution {
                    // Coincident carrier and exact trim membership already
                    // prove this witness is on the opposite boundary. Reusing
                    // that fact avoids reconstructing an unrelated radial
                    // expression in the opposite solid classifier.
                    classified_witness = Some((witness, parameter, SolidPointLocation::Boundary));
                    boundary_action = Some(action);
                    break;
                }
            }
            let location = opposite_model.classify_point(opposite_solid, &witness)?;
            if classified_witness.is_none() || location != SolidPointLocation::Boundary {
                classified_witness = Some((witness, parameter, location));
            }
            if location != SolidPointLocation::Boundary {
                break;
            }
        }
        let (witness, parameter, location) = classified_witness
            .ok_or(BooleanError::FaceInteriorWitnessUnavailable { face, reason: None })?;
        let action = if let Some(action) = boundary_action {
            action
        } else if location == SolidPointLocation::Boundary {
            if matches!(
                surface.kind(),
                crate::SurfaceKind::Plane | crate::SurfaceKind::Cylinder
            ) {
                resolve_coincident_boundary_action(
                    graph, operation, first, &model, face, &witness, &parameter,
                )?
            } else {
                return Err(BooleanError::FaceBoundaryOwnershipUnsupported { face });
            }
        } else {
            face_selection_action(operation, first, location)
        };
        faces.push(ArenaClassifiedFace {
            face,
            witness,
            location,
            action,
        });
    }
    Ok(ArenaFaceSelection {
        model,
        solid: source_solid,
        partitions,
        faces,
    })
}

/// Compare material sides on matching plane or cylinder trims containing the witness.
/// Use the exact cylinder chart transition when available. Conflicting sides are
/// ambiguous, no match leaves ownership open and uncertain membership propagates. The
/// first operand owns shared material for union or intersection and opposite-side
/// contact for difference.
fn resolve_coincident_boundary_action(
    graph: &ArenaSolidIntersectionGraph,
    operation: BooleanOperation,
    first: bool,
    source_model: &ArenaModel,
    face: FaceId,
    witness: &Point3,
    parameter: &crate::Point2,
) -> Result<FaceSelectionAction, BooleanError> {
    let source_face = source_model.face(face).expect("validated selected face");
    let source_surface = source_model
        .surface(source_face.surface())
        .expect("validated selected surface");
    let (opposite_model, opposite_solid) = if first {
        (&graph.second_model, graph.second_solid)
    } else {
        (&graph.first_model, graph.first_solid)
    };
    let mut material_sides_agree = None;
    for opposite_face_id in solid_faces(opposite_model, opposite_solid)? {
        let opposite_face = opposite_model
            .face(opposite_face_id)
            .expect("validated opposite face");
        let opposite_surface = opposite_model
            .surface(opposite_face.surface())
            .expect("validated opposite surface");
        if opposite_surface.kind() != source_surface.kind()
            || !matches!(
                source_surface.intersect_surface(opposite_surface)?,
                SurfaceSurfaceIntersection::Coincident
            )
        {
            continue;
        }
        let contains = if let Some(parameter) =
            source_surface.coincident_cylinder_parameter(opposite_surface, parameter)?
        {
            Some(parameters_in_face_trim(
                opposite_model,
                opposite_face_id,
                vec![hypercurve::Point2::new(parameter.x, parameter.y)],
            )?)
        } else {
            point_in_supported_face_trim(opposite_model, opposite_face_id, witness)?
        };
        let Some(contains) = contains else {
            continue;
        };
        match contains {
            Classification::Decided(false) => continue,
            Classification::Uncertain(reason) => return Err(BooleanError::Unresolved(reason)),
            Classification::Decided(true) => {}
        }
        let agree = if source_surface.kind() == crate::SurfaceKind::Cylinder {
            // Both validated right-handed cylinder frames have an outward
            // radial normal everywhere, independently of phase or axis sign.
            source_face.orientation() == opposite_face.orientation()
        } else {
            oriented_plane_normals_agree(
                source_surface,
                source_face.orientation(),
                opposite_surface,
                opposite_face.orientation(),
            )?
        };
        // A witness may lie on a seam between two valid, coplanar/coaxial
        // subdivisions. Their agreeing material sides establish one answer.
        if material_sides_agree
            .replace(agree)
            .is_some_and(|previous| previous != agree)
        {
            return Err(BooleanError::CoincidentOwnershipAmbiguous { face });
        }
    }
    let Some(material_sides_agree) = material_sides_agree else {
        return Ok(FaceSelectionAction::BoundaryNeedsResolution);
    };
    use BooleanOperation::{Difference, Intersection, Union};
    use FaceSelectionAction::{Discard, Keep};
    Ok(match (operation, material_sides_agree, first) {
        (Union | Intersection, true, true) => Keep,
        (Union | Intersection, true, false)
        | (Union | Intersection, false, _)
        | (Difference, true, _) => Discard,
        (Difference, false, true) => Keep,
        (Difference, false, false) => Discard,
    })
}

/// For two known coincident planes apply the face orientations to the chart normals.
/// A positive exact dot product means equal material sides. Propagate an undecidable
/// sign.
fn oriented_plane_normals_agree(
    first: &Surface,
    first_orientation: crate::Orientation,
    second: &Surface,
    second_orientation: crate::Orientation,
) -> Result<bool, GeometryError> {
    let (first_u, first_v) = first
        .plane_directions()
        .expect("coincident planar ownership requires a plane");
    let (second_u, second_v) = second
        .plane_directions()
        .expect("coincident planar ownership requires a plane");
    let first_sign = match first_orientation {
        crate::Orientation::Forward => Real::one(),
        crate::Orientation::Reversed => -Real::one(),
    };
    let second_sign = match second_orientation {
        crate::Orientation::Forward => Real::one(),
        crate::Orientation::Reversed => -Real::one(),
    };
    let first_normal = first_u.cross(first_v) * first_sign;
    let second_normal = second_u.cross(second_v) * second_sign;
    Ok(exact_order(&first_normal.dot(&second_normal), &Real::zero())? == Ordering::Greater)
}

/// Translate an opposite-solid classification to a regularized boundary action.
/// Difference keeps the outer part of the first operand and reverses interior cuts
/// supplied by the second. Boundary membership alone does not settle ownership.
fn face_selection_action(
    operation: BooleanOperation,
    first: bool,
    location: SolidPointLocation,
) -> FaceSelectionAction {
    use FaceSelectionAction::{BoundaryNeedsResolution, Discard, Keep, KeepReversed};
    use SolidPointLocation::{Boundary, Inside, Outside};
    match location {
        Boundary => BoundaryNeedsResolution,
        Outside => match (operation, first) {
            (BooleanOperation::Union, _) | (BooleanOperation::Difference, true) => Keep,
            (BooleanOperation::Intersection, _) | (BooleanOperation::Difference, false) => Discard,
        },
        Inside => match (operation, first) {
            (BooleanOperation::Intersection, _) => Keep,
            (BooleanOperation::Difference, false) => KeepReversed,
            (BooleanOperation::Union, _) | (BooleanOperation::Difference, true) => Discard,
        },
    }
}

/// Return the first available interior point for a planar containment probe,
/// preserving the failure when the witness search cannot certify one.
fn planar_face_interior_witness(model: &ArenaModel, face: FaceId) -> Result<Point3, BooleanError> {
    face_interior_witnesses(model, face)?
        .into_iter()
        .next()
        .ok_or(BooleanError::FaceInteriorWitnessUnavailable { face, reason: None })
}

/// Drop the chart parameters from the ordered face probes for consumers that only
/// need spatial points. Propagate candidate or certification failures.
fn face_interior_witnesses(model: &ArenaModel, face: FaceId) -> Result<Vec<Point3>, BooleanError> {
    Ok(face_interior_parameter_witnesses(model, face)?
        .into_iter()
        .map(|(point, _)| point)
        .collect())
}

/// Propose spatial points with their source UV parameters. Use domain representatives
/// for whole surfaces and four longitudes at an interior latitude for spherical caps
/// or bands. For other trimmed faces classify vertex averages and grids of
/// denominators 2, 4 and 8. Blocked outer bounds trigger extra boundary probes and
/// finite chart bounds when available. If those probes miss, clip a horizontal
/// section through the bounds and test its retained intervals. Stop at eight
/// successes. Missing witnesses do not prove that the face is empty.
fn face_interior_parameter_witnesses(
    model: &ArenaModel,
    face: FaceId,
) -> Result<Vec<(Point3, crate::Point2)>, BooleanError> {
    let face_record = model.face(face).expect("validated face");
    let surface = model
        .surface(face_record.surface())
        .expect("validated face surface");
    let Some(outer) = face_record.outer() else {
        let parameter = crate::Point2::new(
            surface_parameter_witness(surface.domain().u())?,
            surface_parameter_witness(surface.domain().v())?,
        );
        return Ok(vec![(surface.evaluate_real(&parameter)?, parameter)]);
    };
    if surface.kind() == crate::SurfaceKind::Sphere
        && let Some((lower, upper)) = model.spherical_latitude_range(face)?
    {
        let latitude = ((lower + upper) / Real::from(2)).map_err(GeometryError::Numeric)?;
        let quarter = (Real::pi() / Real::from(2)).map_err(GeometryError::Numeric)?;
        return (0..4)
            .map(|index| {
                let parameter = crate::Point2::new(&quarter * Real::from(index), latitude.clone());
                Ok((surface.evaluate_real(&parameter)?, parameter))
            })
            .collect();
    }
    let outer = model.build_model_wire_curve_path(outer)?;
    // Selected vertices without scalar coordinates decline candidate proposals;
    // the exact inside proof and grid below remain authoritative.
    let vertices = outer
        .curves()
        .iter()
        .filter_map(|curve| curve.start().coordinates().cloned())
        .collect::<Vec<_>>();
    let mut candidates = Vec::with_capacity(vertices.len() + 60);
    let vertex_average = average_planar_points(&vertices)?;
    if let Some(average) = &vertex_average {
        candidates.push(average.clone());
    }
    if vertices.len() >= 3 {
        for index in 0..vertices.len() {
            candidates.push(
                average_planar_points(&[
                    vertices[(index + vertices.len() - 1) % vertices.len()].clone(),
                    vertices[index].clone(),
                    vertices[(index + 1) % vertices.len()].clone(),
                ])?
                .expect("three points are nonempty"),
            );
        }
    }
    let mut last_reason = None;
    let grid_bounds = match outer.bounds() {
        Ok(bounds) => Some((
            bounds.min_x().clone(),
            bounds.max_x().clone(),
            bounds.min_y().clone(),
            bounds.max_y().clone(),
        )),
        Err(ExactCurveError::Blocked(blocker)) => {
            last_reason = Some(blocker.reason());
            append_curved_boundary_witness_candidates(
                model,
                &outer,
                face_record.inner(),
                &vertices,
                &vertex_average,
                &mut candidates,
            )?;
            match (
                finite_surface_parameter_bounds(surface.domain().u()),
                finite_surface_parameter_bounds(surface.domain().v()),
            ) {
                (Some((min_x, max_x)), Some((min_y, max_y))) => Some((min_x, max_x, min_y, max_y)),
                _ => None,
            }
        }
        Err(error) => return Err(GeometryError::from(error).into()),
    };
    if let Some((min_x, max_x, min_y, max_y)) = &grid_bounds {
        for denominator_value in [2_u64, 4, 8] {
            let denominator = Real::from(denominator_value);
            for u_index in 1..denominator_value {
                for v_index in 1..denominator_value {
                    let u_fraction =
                        (Real::from(u_index) / &denominator).map_err(GeometryError::Numeric)?;
                    let v_fraction =
                        (Real::from(v_index) / &denominator).map_err(GeometryError::Numeric)?;
                    candidates.push(hypercurve::Point2::new(
                        min_x + (max_x - min_x) * u_fraction,
                        min_y + (max_y - min_y) * v_fraction,
                    ));
                }
            }
        }
    }
    let mut witnesses = Vec::new();
    let mut consider = |candidate: hypercurve::Point2, witnesses: &mut Vec<_>| {
        match model.classify_surface_parameter_on_face(face, &candidate.clone().into())? {
            Classification::Decided(ContourPointLocation::Inside) => {
                let parameter = crate::Point2::new(candidate.x().clone(), candidate.y().clone());
                witnesses.push((surface.evaluate_real(&parameter)?, parameter));
            }
            Classification::Decided(
                ContourPointLocation::Outside | ContourPointLocation::Boundary,
            ) => {}
            Classification::Uncertain(reason) => last_reason = Some(reason),
        }
        Ok::<_, GeometryError>(())
    };
    for candidate in candidates {
        consider(candidate, &mut witnesses)?;
        if witnesses.len() == 8 {
            return Ok(witnesses);
        }
    }
    if witnesses.is_empty()
        && let Some((min_x, max_x, min_y, max_y)) = grid_bounds
    {
        // A thin annulus can miss every grid point regardless of the
        // alignment of its seams. Clip in UV and sample the line's source
        // intervals, including intervals with selected endpoints. A closed
        // clip can follow a boundary, so still require strict membership.
        let y = Real::average_pair(&min_y, &max_y);
        let line = LineSeg2::try_new(
            hypercurve::Point2::new(min_x, y.clone()),
            hypercurve::Point2::new(max_x, y),
        )
        .map_err(GeometryError::from)?;
        let region = planar_face_region(model, face)?;
        for fragment in Curve2::from(line.clone())
            .trim_inside_region_with_parameters(&region)
            .map_err(GeometryError::from)?
        {
            let t = fragment
                .parameter_range()
                .and_then(|range| range.interior_scalar())
                .map_err(GeometryError::from)?;
            consider(line.point_at(t), &mut witnesses)?;
            if witnesses.len() == 8 {
                break;
            }
        }
    }
    if witnesses.is_empty() {
        Err(BooleanError::FaceInteriorWitnessUnavailable {
            face,
            reason: last_reason,
        })
    } else {
        Ok(witnesses)
    }
}

/// When outer bounds are blocked, propose averages using vertices, points inside
/// each curve's own domain and outer–hole pairs. Work and storage can grow as the
/// product of the boundary sizes. Missing coordinates and invalid evaluations
/// propagate. Every proposal still requires an interior test.
fn append_curved_boundary_witness_candidates(
    model: &ArenaModel,
    outer: &CurvePath2,
    inner_wires: &[crate::WireId],
    vertices: &[hypercurve::Point2],
    vertex_average: &Option<hypercurve::Point2>,
    candidates: &mut Vec<hypercurve::Point2>,
) -> Result<(), GeometryError> {
    let probe = |curve: &Curve2| {
        let parameter = curve.parameter_domain().interior_scalar()?;
        curve.point_at(&parameter.into())
    };
    let mut outer_boundary_probes = vertices.to_vec();
    for curve in outer.curves() {
        let sample = probe(curve)?
            .coordinates()
            .cloned()
            .ok_or(GeometryError::UnsupportedPcurveContour)?;
        outer_boundary_probes.push(sample.clone());
        candidates.push(
            average_planar_points(&[
                curve
                    .start()
                    .coordinates()
                    .cloned()
                    .ok_or(GeometryError::UnsupportedPcurveContour)?,
                sample.clone(),
                curve
                    .end()
                    .coordinates()
                    .cloned()
                    .ok_or(GeometryError::UnsupportedPcurveContour)?,
            ])?
            .expect("three curve points are nonempty"),
        );
        if let Some(average) = vertex_average {
            candidates.push(
                average_planar_points(&[sample, average.clone()])?
                    .expect("two curve points are nonempty"),
            );
        }
    }
    for inner_wire in inner_wires {
        let inner_wire = model.wire(*inner_wire).expect("validated inner wire");
        let inner_curves = inner_wire
            .edge_uses()
            .iter()
            .map(|edge_use| {
                let edge_use = model.edge_use(*edge_use).expect("validated edge use");
                model
                    .pcurve(edge_use.pcurve())
                    .expect("validated pcurve")
                    .curve()
                    .clone()
            })
            .collect::<Vec<_>>();
        let inner = CurvePath2::try_new(inner_curves).map_err(GeometryError::from)?;
        let mut inner_boundary_probes = inner
            .curves()
            .iter()
            .map(|curve| curve.start().clone())
            .collect::<Vec<_>>();
        for curve in inner.curves() {
            inner_boundary_probes.push(probe(curve)?);
        }
        for outer_probe in &outer_boundary_probes {
            for inner_probe in &inner_boundary_probes {
                candidates.push(
                    average_planar_points(&[
                        outer_probe.clone(),
                        inner_probe
                            .coordinates()
                            .cloned()
                            .ok_or(GeometryError::UnsupportedPcurveContour)?,
                    ])?
                    .expect("two boundary probes are nonempty"),
                );
            }
        }
    }
    Ok(())
}

/// Choose zero on an unbounded axis, the represented midpoint on a closed interval, a
/// half turn on a periodic axis or one unit past a lower bound. Propagate missing
/// scalar bounds and failed division.
fn surface_parameter_witness(
    domain: &crate::SurfaceParameterDomain,
) -> Result<Real, GeometryError> {
    match domain {
        crate::SurfaceParameterDomain::Unbounded => Ok(Real::zero()),
        crate::SurfaceParameterDomain::Closed(domain) => {
            ((domain.represented_start()? + domain.represented_end()?) / Real::from(2))
                .map_err(GeometryError::Numeric)
        }
        crate::SurfaceParameterDomain::Periodic { start, period } => {
            Ok(start + (period / Real::from(2)).map_err(GeometryError::Numeric)?)
        }
        crate::SurfaceParameterDomain::LowerBounded { start } => Ok(start + Real::one()),
    }
}

/// Return represented closed endpoints or one authored period for fallback witness
/// grids. Unbounded axes and selected endpoints without scalar views give `None`.
fn finite_surface_parameter_bounds(domain: &crate::SurfaceParameterDomain) -> Option<(Real, Real)> {
    match domain {
        crate::SurfaceParameterDomain::Closed(domain) => Some((
            domain.start().try_real()?.clone(),
            domain.end().try_real()?.clone(),
        )),
        crate::SurfaceParameterDomain::Periodic { start, period } => {
            Some((start.clone(), start + period))
        }
        crate::SurfaceParameterDomain::Unbounded
        | crate::SurfaceParameterDomain::LowerBounded { .. } => None,
    }
}

/// Compute a coordinate mean for a candidate in the face chart. An empty list gives
/// `None` and division failures propagate. The mean need not lie in material.
fn average_planar_points(
    points: &[hypercurve::Point2],
) -> Result<Option<hypercurve::Point2>, GeometryError> {
    if points.is_empty() {
        return Ok(None);
    }
    let (x, y) = points
        .iter()
        .fold((Real::zero(), Real::zero()), |(x, y), point| {
            (x + point.x(), y + point.y())
        });
    let count = Real::from(points.len() as u64);
    Ok(Some(hypercurve::Point2::new(
        (x / &count).map_err(GeometryError::Numeric)?,
        (y / count).map_err(GeometryError::Numeric)?,
    )))
}

/// One destination edge and the source-side facts needed to establish
/// whether a later face can share it.
#[derive(Clone)]
struct StitchedEdge {
    /// Edge already staged in the result.
    id: crate::EdgeId,
    /// Destination carrier reusable for another trim of the same source.
    curve_id: crate::Curve3Id,
    /// Exact point at the start of the stored trim.
    start: crate::GeometricPoint3,
    /// Exact point at the end of the stored trim.
    end: crate::GeometricPoint3,
    /// Spatial support in the destination parameterization.
    curve: Curve3,
    /// Retained parameter interval, including selected endpoints.
    domain: crate::ParameterRange,
    /// Whether the first operand supplied this edge.
    is_first: bool,
    /// A single selected use leaves room for the opposite operand.
    cross_matchable: bool,
}

/// Exact parameter transport from one validated source edge to its copy.
#[derive(Clone)]
struct StitchedEdgeTransfer {
    /// Staged edge shared by mapped face uses.
    id: crate::EdgeId,
    /// Whether the destination traverses the source backwards.
    reversed: bool,
    /// Trim interval in destination coordinates.
    domain: crate::ParameterRange,
    /// Multiplier in the source-to-destination parameter map.
    scale: Real,
    /// Translation applied after scaling the source parameter.
    offset: Real,
}

/// Selected face with the incidence and orientation needed for shell assembly.
struct StitchedFace {
    /// New face in the destination arena.
    id: FaceId,
    /// Shared destination edges used to find connected components.
    edges: Vec<crate::EdgeId>,
    /// Source shell role adjusted for Boolean face reversal.
    source_outer_after_reversal: bool,
}

/// Use a representative only to nominate a container for a shell family
/// lacking a nesting proof. A proved contact or escape rules it out.
/// Preserve invalid input, exhaustion, cancellation and undecided predicates.
/// The assembled set of cavities still requires full certification.
fn selected_void_candidate(
    nesting: Result<(), crate::BuildError>,
    representative: impl FnOnce() -> Result<bool, crate::BuildError>,
) -> Result<bool, crate::BuildError> {
    match nesting {
        Ok(()) => Ok(true),
        Err(crate::BuildError::VoidShellOutside(_)) => Ok(false),
        Err(crate::BuildError::UnsupportedSolidShell(_)) => representative(),
        Err(error) => Err(error),
    }
}

/// Split selected faces at shared events, transfer trims and group
/// incident faces into shells. Resolve each cavity against exactly one
/// exterior, then revalidate the complete solids before publication.
/// An empty selection yields a successful empty Boolean result.
fn stitch_graph_faces(
    graph: &ArenaSolidIntersectionGraph,
    operation: BooleanOperation,
) -> Result<ArenaBooleanResult, BooleanError> {
    let mut first = graph.select_first_faces(operation)?;
    let mut second = graph.select_second_faces(operation)?;
    let mut atomic_points = selected_edge_endpoints(&first)?;
    for point in selected_edge_endpoints(&second)? {
        push_atomic_point(&mut atomic_points, point)?;
    }
    atomize_selected_edges(&mut first, &atomic_points)?;
    atomize_selected_edges(&mut second, &atomic_points)?;
    let mut selected_edge_uses = selected_edge_use_counts(&first, true)?;
    selected_edge_uses.extend(selected_edge_use_counts(&second, false)?);
    for selection in [&first, &second] {
        if let Some(face) = selection
            .faces
            .iter()
            .find(|face| face.action == FaceSelectionAction::BoundaryNeedsResolution)
        {
            return Err(BooleanError::SelectedFaceUnresolved { face: face.face });
        }
    }
    let regularize_to_planar =
        selection_can_use_plane_charts(&first)? && selection_can_use_plane_charts(&second)?;

    let mut builder = ArenaModelBuilder::new();
    let mut vertices = Vec::<(crate::GeometricPoint3, crate::VertexId)>::new();
    let mut edges = Vec::<StitchedEdge>::new();
    let mut source_edges = BTreeMap::<(bool, crate::EdgeId), StitchedEdgeTransfer>::new();
    let mut source_surfaces = BTreeMap::<(bool, crate::SurfaceId), crate::SurfaceId>::new();
    let mut faces = Vec::<StitchedFace>::new();
    for (is_first, selection) in [(true, &first), (false, &second)] {
        for classified in &selection.faces {
            let reversed = match classified.action {
                FaceSelectionAction::Keep => false,
                FaceSelectionAction::KeepReversed => true,
                FaceSelectionAction::Discard => continue,
                FaceSelectionAction::BoundaryNeedsResolution => {
                    return Err(BooleanError::SelectedFaceUnresolved {
                        face: classified.face,
                    });
                }
            };
            faces.push(copy_selected_face(
                &selection.model,
                classified.face,
                is_first,
                reversed,
                &mut builder,
                &mut vertices,
                &mut edges,
                &mut source_edges,
                &mut source_surfaces,
                &selected_edge_uses,
                regularize_to_planar,
            )?);
        }
    }
    if faces.is_empty() {
        return Ok(ArenaBooleanResult::Empty);
    }
    let mut visited = vec![false; faces.len()];
    let mut outer_shells = Vec::new();
    let mut void_shells = Vec::new();
    for root in 0..faces.len() {
        if visited[root] {
            continue;
        }
        visited[root] = true;
        let mut pending = vec![root];
        let mut component = Vec::new();
        let mut source_outer_after_reversal = None;
        while let Some(index) = pending.pop() {
            component.push(faces[index].id);
            source_outer_after_reversal = Some(
                source_outer_after_reversal.unwrap_or(false)
                    || faces[index].source_outer_after_reversal,
            );
            for candidate in 0..faces.len() {
                if !visited[candidate]
                    && faces[index]
                        .edges
                        .iter()
                        .any(|edge| faces[candidate].edges.contains(edge))
                {
                    visited[candidate] = true;
                    pending.push(candidate);
                }
            }
        }
        component.sort_unstable();
        let shell = builder.shell(component).map_err(ConstructionError::from)?;
        let is_outer = if regularize_to_planar {
            match builder
                .shell_orientation(shell)
                .map_err(ConstructionError::from)?
            {
                Ordering::Greater => true,
                Ordering::Less => false,
                Ordering::Equal => source_outer_after_reversal
                    .ok_or(BooleanError::SelectedShellOrientationUnsupported { shell })?,
            }
        } else {
            // Boundary-chord tetrahedra are an exact orientation witness for
            // planar shells only. Curved shell volume depends on the carrier
            // patches between those chords, so retain the exact material-side
            // role transferred from the source solids instead.
            source_outer_after_reversal
                .ok_or(BooleanError::SelectedShellOrientationUnsupported { shell })?
        };
        if is_outer {
            outer_shells.push(shell);
        } else {
            void_shells.push(shell);
        }
    }
    let mut assigned_voids = vec![Vec::new(); outer_shells.len()];
    for void_shell in void_shells {
        // With one possible container, certify the entire group below.
        // Preserve its specific contact or containment diagnostic.
        if let [only] = assigned_voids.as_mut_slice() {
            only.push(void_shell);
            continue;
        }
        let mut container = None;
        for (index, outer_shell) in outer_shells.iter().enumerate() {
            let contains = selected_void_candidate(
                builder.certify_void_shell_nesting(*outer_shell, &[void_shell]),
                || {
                    if !builder.shell_is_planar(*outer_shell)? {
                        return Ok(false);
                    }
                    match builder.shell_representative_point(void_shell) {
                        Ok(point) => Ok(builder
                            .classify_point_against_planar_shell(*outer_shell, &point)?
                            == SolidPointLocation::Inside),
                        Err(crate::BuildError::EmptyShell) => Ok(false),
                        Err(error) => Err(error),
                    }
                },
            )
            .map_err(ConstructionError::from)?;
            if contains && container.replace(index).is_some() {
                return Err(BooleanError::AmbiguousSelectedVoid { shell: void_shell });
            }
        }
        let Some(container) = container else {
            return Err(BooleanError::UncontainedSelectedVoid { shell: void_shell });
        };
        assigned_voids[container].push(void_shell);
    }
    for (outer_shell, voids) in outer_shells.iter().zip(&assigned_voids) {
        builder
            .certify_void_shell_nesting(*outer_shell, voids)
            .map_err(ConstructionError::from)?;
    }
    let mut solids = Vec::with_capacity(outer_shells.len());
    for (outer_shell, voids) in outer_shells.into_iter().zip(assigned_voids) {
        solids.push(
            builder
                .solid(outer_shell, voids)
                .map_err(ConstructionError::from)?,
        );
    }
    let model = builder.finish().map_err(ConstructionError::from)?;
    Ok(if solids.len() == 1 {
        ArenaBooleanResult::Solid {
            model,
            solid: solids[0],
        }
    } else {
        ArenaBooleanResult::Solids { model, solids }
    })
}

/// Check that every retained face admits a canonical plane and has no boundary
/// requiring the original chart. An empty selection qualifies. Propagate failed
/// planarity decisions. Both operands must qualify before shell orientation uses
/// planar signed volume.
fn selection_can_use_plane_charts(selection: &ArenaFaceSelection) -> Result<bool, BooleanError> {
    for classified in &selection.faces {
        if matches!(
            classified.action,
            FaceSelectionAction::Discard | FaceSelectionAction::BoundaryNeedsResolution
        ) {
            continue;
        }
        let face = selection
            .model
            .face(classified.face)
            .expect("validated selected face");
        if face_requires_retained_surface_chart(&selection.model, classified.face) {
            return Ok(false);
        }
        if selection
            .model
            .surface(face.surface())
            .expect("validated selected surface")
            .canonical_plane()?
            .is_none()
        {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Keep an existing plane chart eligible. For other surfaces require the original
/// chart when any trim lacks represented endpoints or a native line, rational Bézier
/// or NURBS support. A separate test establishes planarity.
fn face_requires_retained_surface_chart(model: &ArenaModel, face: FaceId) -> bool {
    let face = model.face(face).expect("validated selected face");
    if model
        .surface(face.surface())
        .expect("validated surface")
        .kind()
        == crate::SurfaceKind::Plane
    {
        return false;
    }
    face.outer()
        .into_iter()
        .chain(face.inner().iter().copied())
        .any(|wire| {
            model
                .wire(wire)
                .expect("validated selected wire")
                .edge_uses()
                .iter()
                .any(|usage| {
                    let edge = model
                        .edge_use(*usage)
                        .expect("validated selected use")
                        .edge();
                    let edge = model.edge(edge).expect("validated selected edge");
                    // Scalar parameter endpoints do not imply represented
                    // point coordinates or a projectable curve image. Native
                    // controls have a complete plane projection; other retained
                    // images must keep their original surface/pcurve chart.
                    edge.domain().try_real_endpoints().is_none()
                        || !matches!(
                            model.curve(edge.curve()).expect("validated curve").kind(),
                            Curve3Kind::Line | Curve3Kind::RationalBezier | Curve3Kind::Nurbs
                        )
                })
        })
}

/// Count every outer and inner wire use on kept faces, including reversed faces and
/// repeated seam edges. Key by operand and source edge. Only a single retained use
/// can acquire a partner across operands.
fn selected_edge_use_counts(
    selection: &ArenaFaceSelection,
    is_first: bool,
) -> Result<BTreeMap<(bool, crate::EdgeId), usize>, BooleanError> {
    let mut counts = BTreeMap::new();
    for classified in &selection.faces {
        if matches!(
            classified.action,
            FaceSelectionAction::Discard | FaceSelectionAction::BoundaryNeedsResolution
        ) {
            continue;
        }
        let face = selection
            .model
            .face(classified.face)
            .expect("validated selected face");
        for wire_id in face.outer().into_iter().chain(face.inner().iter().copied()) {
            for edge_use in selection
                .model
                .wire(wire_id)
                .expect("validated selected wire")
                .edge_uses()
            {
                let edge = selection
                    .model
                    .edge_use(*edge_use)
                    .expect("validated selected use")
                    .edge();
                *counts.entry((is_first, edge)).or_insert(0) += 1;
            }
        }
    }
    Ok(counts)
}

/// One exact endpoint of a retained edge, with the source parameter visits available
/// to subdivide other edges during stitching.
#[derive(Clone)]
struct AtomicPoint {
    /// Spatial location shared by the accumulated visits.
    point: crate::GeometricPoint3,
    /// Source curves and exact trim parameters, including repeated visits.
    curve_parameters: Vec<(Curve3, crate::Parameter)>,
}

/// Gather both trim endpoints from each retained edge use in source curve order.
/// Merge coincident points without discarding parameter visits. Propagate failed
/// point comparisons.
fn selected_edge_endpoints(
    selection: &ArenaFaceSelection,
) -> Result<Vec<AtomicPoint>, BooleanError> {
    let mut points = Vec::new();
    for classified in &selection.faces {
        if matches!(
            classified.action,
            FaceSelectionAction::Discard | FaceSelectionAction::BoundaryNeedsResolution
        ) {
            continue;
        }
        let face = selection
            .model
            .face(classified.face)
            .expect("validated selected face");
        for wire_id in face.outer().into_iter().chain(face.inner().iter().copied()) {
            let wire = selection
                .model
                .wire(wire_id)
                .expect("validated selected wire");
            for edge_use in wire.edge_uses() {
                let edge = selection
                    .model
                    .edge(
                        selection
                            .model
                            .edge_use(*edge_use)
                            .expect("validated selected use")
                            .edge(),
                    )
                    .expect("validated selected edge");
                let curve = selection
                    .model
                    .curve(edge.curve())
                    .expect("validated selected curve")
                    .clone();
                for (vertex, parameter) in [
                    (edge.start(), edge.domain().start()),
                    (edge.end(), edge.domain().end()),
                ] {
                    push_atomic_point(
                        &mut points,
                        AtomicPoint {
                            point: selection
                                .model
                                .vertex(vertex)
                                .expect("validated selected vertex")
                                .point()
                                .clone(),
                            curve_parameters: vec![(curve.clone(), parameter.clone())],
                        },
                    )?;
                }
            }
        }
    }
    Ok(points)
}

/// Append all source visits to the first proved coincident point. Keep distinct
/// points separate. A failed comparison leaves the list unchanged.
fn push_atomic_point(
    points: &mut Vec<AtomicPoint>,
    mut candidate: AtomicPoint,
) -> Result<(), GeometryError> {
    for point in points.iter_mut() {
        if point.point.coincides_with(&candidate.point)? {
            point
                .curve_parameters
                .append(&mut candidate.curve_parameters);
            return Ok(());
        }
    }
    points.push(candidate);
    Ok(())
}

/// Split retained edges at strict interior visits from either operand. Reuse
/// parameters on matching charts, otherwise query the curve for preimages. Refuse
/// component sets and ignore absent or whole-domain locations. Lift angular visits to
/// every relevant turn. Apply cuts from high to low so the original edge keeps the
/// remaining lower interval. Discard the staged selection if a later edit or decision
/// fails.
fn atomize_selected_edges(
    selection: &mut ArenaFaceSelection,
    points: &[AtomicPoint],
) -> Result<(), BooleanError> {
    let mut edge_ids = Vec::new();
    for classified in &selection.faces {
        if matches!(
            classified.action,
            FaceSelectionAction::Discard | FaceSelectionAction::BoundaryNeedsResolution
        ) {
            continue;
        }
        let face = selection
            .model
            .face(classified.face)
            .expect("validated selected face");
        for wire_id in face.outer().into_iter().chain(face.inner().iter().copied()) {
            for edge_use in selection
                .model
                .wire(wire_id)
                .expect("validated selected wire")
                .edge_uses()
            {
                let edge = selection
                    .model
                    .edge_use(*edge_use)
                    .expect("validated selected use")
                    .edge();
                if !edge_ids.contains(&edge) {
                    edge_ids.push(edge);
                }
            }
        }
    }
    edge_ids.sort_unstable();
    for edge_id in edge_ids {
        let edge = selection
            .model
            .edge(edge_id)
            .expect("validated selected edge")
            .clone();
        let curve = selection
            .model
            .curve(edge.curve())
            .expect("validated selected curve");
        let mut cuts = Vec::new();
        for point in points {
            let parameters = point
                .curve_parameters
                .iter()
                .filter_map(|(source, parameter)| {
                    source
                        .has_certified_same_parameterization(curve)
                        .then_some(parameter.clone())
                })
                .collect::<Vec<_>>();
            let parameters = if parameters.is_empty() {
                let location = curve.parameters_of(&point.point)?;
                match location {
                    crate::CurveParameterLocation::Parameters(parameters) => parameters,
                    crate::CurveParameterLocation::Components(_) => {
                        return Err(GeometryError::UnsupportedIntersection.into());
                    }
                    _ => continue,
                }
            } else {
                parameters
            };
            let parameters = if matches!(
                curve.kind(),
                crate::Curve3Kind::CircleArc | crate::Curve3Kind::EllipseArc
            ) {
                // A retained source preimage may use another turn of the same
                // exact angular chart. Keep every equivalent target preimage
                // before testing the edge interval; otherwise a coalesced arc
                // crossing the seam can miss a required atomic subdivision.
                parameters
                    .into_iter()
                    .map(|parameter| {
                        crate::geometry::angular_parameter_lifts(
                            parameter
                                .try_real()
                                .ok_or(GeometryError::UnrepresentableParameter)?,
                            &edge.domain().represented_domain()?,
                        )
                    })
                    .collect::<Result<Vec<_>, GeometryError>>()?
                    .into_iter()
                    .flatten()
                    .map(crate::Parameter::from_real)
                    .collect()
            } else {
                parameters
            };
            for parameter in parameters {
                if parameter.compare(edge.domain().start())? == Ordering::Greater
                    && parameter.compare(edge.domain().end())? == Ordering::Less
                {
                    insert_descending_parameter(&mut cuts, parameter)?;
                }
            }
        }
        for cut in cuts {
            let (model, _) = selection.model.split_edge(edge_id, cut)?;
            selection.model = model;
        }
    }
    Ok(())
}

/// Insert a selected or scalar cut in descending order, preserving the existing
/// representative on proved equality. Propagate undecided comparisons before mutating
/// the sequence.
fn insert_descending_parameter(
    values: &mut Vec<crate::Parameter>,
    candidate: crate::Parameter,
) -> Result<(), GeometryError> {
    for (index, value) in values.iter().enumerate() {
        match candidate.compare(value)? {
            Ordering::Equal => return Ok(()),
            Ordering::Greater => {
                values.insert(index, candidate);
                return Ok(());
            }
            Ordering::Less => {}
        }
    }
    values.push(candidate);
    Ok(())
}

/// Transfer one retained face into the destination arena. Share surfaces by operand
/// and source identity. Use a canonical plane only when the chart checks admit it.
/// Reverse orientation and wire traversal together when requested. Return the unique
/// incident edges and adjusted shell role, including the boundaryless case. Propagate
/// certification or builder failures.
#[allow(clippy::too_many_arguments)]
fn copy_selected_face(
    model: &ArenaModel,
    face_id: FaceId,
    is_first: bool,
    reversed: bool,
    builder: &mut ArenaModelBuilder,
    vertices: &mut Vec<(crate::GeometricPoint3, crate::VertexId)>,
    edges: &mut Vec<StitchedEdge>,
    source_edges: &mut BTreeMap<(bool, crate::EdgeId), StitchedEdgeTransfer>,
    source_surfaces: &mut BTreeMap<(bool, crate::SurfaceId), crate::SurfaceId>,
    selected_edge_uses: &BTreeMap<(bool, crate::EdgeId), usize>,
    regularize_to_planar: bool,
) -> Result<StitchedFace, BooleanError> {
    // Selected trims keep their pcurves without scalar reprojection. A flat
    // support alone does not prove that a replacement plane has the same UV
    // chart. Retain the surface and supporting curves together until that
    // complete chart transport is available.
    let regularize_to_planar =
        regularize_to_planar && !face_requires_retained_surface_chart(model, face_id);
    let face = model.face(face_id).expect("validated selected face");
    let surface = model
        .surface(face.surface())
        .expect("validated selected surface");
    let transferred_surface = if regularize_to_planar {
        surface
            .canonical_plane()?
            .unwrap_or_else(|| surface.clone())
    } else {
        surface.clone()
    };
    let projected_plane =
        (transferred_surface.kind() == crate::SurfaceKind::Plane).then_some(&transferred_surface);
    let surface_id = if let Some(surface) = source_surfaces.get(&(is_first, face.surface())) {
        *surface
    } else {
        let copied = builder
            .surface(transferred_surface.clone())
            .map_err(ConstructionError::from)?;
        source_surfaces.insert((is_first, face.surface()), copied);
        copied
    };
    let source_outer_after_reversal = source_face_is_outer_boundary(model, face_id)? != reversed;
    if face.is_whole_surface() {
        let id = builder
            .whole_face(
                surface_id,
                if reversed {
                    face.orientation().reversed()
                } else {
                    face.orientation()
                },
            )
            .map_err(ConstructionError::from)?;
        return Ok(StitchedFace {
            id,
            edges: Vec::new(),
            source_outer_after_reversal,
        });
    }
    let outer = copy_selected_wire(
        model,
        face.outer()
            .expect("selected trimmed face has an outer wire"),
        is_first,
        reversed,
        builder,
        vertices,
        edges,
        source_edges,
        selected_edge_uses,
        projected_plane,
        regularize_to_planar,
    )?;
    let mut face_edges = outer.1;
    let mut inner = Vec::with_capacity(face.inner().len());
    for wire in face.inner() {
        let copied = copy_selected_wire(
            model,
            *wire,
            is_first,
            reversed,
            builder,
            vertices,
            edges,
            source_edges,
            selected_edge_uses,
            projected_plane,
            regularize_to_planar,
        )?;
        inner.push(copied.0);
        face_edges.extend(copied.1);
    }
    face_edges.sort_unstable();
    face_edges.dedup();
    let orientation = if reversed {
        face.orientation().reversed()
    } else {
        face.orientation()
    };
    let id = builder
        .face(surface_id, orientation, outer.0, inner)
        .map_err(ConstructionError::from)?;
    Ok(StitchedFace {
        id,
        edges: face_edges,
        source_outer_after_reversal,
    })
}

/// Find the validated owning shell and solid and compare the shell to the exterior.
/// Reject a face without the required ownership chain.
fn source_face_is_outer_boundary(model: &ArenaModel, face: FaceId) -> Result<bool, BooleanError> {
    let shell = model
        .shell_of_face(face)
        .ok_or(BooleanError::UnsupportedOperand)?;
    let solid_id = model
        .solid_of_shell(shell)
        .ok_or(BooleanError::UnsupportedOperand)?;
    let solid = model
        .solid(solid_id)
        .ok_or(BooleanError::UnsupportedOperand)?;
    Ok(solid.outer() == shell)
}

/// Transfer oriented uses, reversing order for a reversed face and correcting
/// direction for matched edges. Reproject eligible plane curves and derive angular or
/// affine correspondence. Otherwise carry the source pcurve and compose its
/// correspondence with the edge transfer. Preserve the validated wire simplicity
/// claim. Discard staged output on error.
#[allow(clippy::too_many_arguments)]
fn copy_selected_wire(
    model: &ArenaModel,
    wire_id: crate::WireId,
    is_first: bool,
    reversed: bool,
    builder: &mut ArenaModelBuilder,
    vertices: &mut Vec<(crate::GeometricPoint3, crate::VertexId)>,
    stitched_edges: &mut Vec<StitchedEdge>,
    source_edges: &mut BTreeMap<(bool, crate::EdgeId), StitchedEdgeTransfer>,
    selected_edge_uses: &BTreeMap<(bool, crate::EdgeId), usize>,
    projected_plane: Option<&Surface>,
    regularize_to_planar: bool,
) -> Result<(crate::WireId, Vec<crate::EdgeId>), BooleanError> {
    let wire = model.wire(wire_id).expect("validated selected wire");
    let uses = if reversed {
        wire.edge_uses().iter().rev().copied().collect::<Vec<_>>()
    } else {
        wire.edge_uses().to_vec()
    };
    let mut copied_uses = Vec::with_capacity(uses.len());
    let mut copied_edges = Vec::with_capacity(uses.len());
    for use_id in uses {
        let edge_use = model.edge_use(use_id).expect("validated selected edge use");
        let transfer = copy_or_match_selected_edge(
            model,
            edge_use.edge(),
            is_first,
            builder,
            vertices,
            stitched_edges,
            source_edges,
            selected_edge_uses,
            regularize_to_planar,
        )?;
        let mapped_edge = transfer.id;
        let edge_reversed = transfer.reversed;
        let mapped_domain = &transfer.domain;
        let source_pcurve = model
            .pcurve(edge_use.pcurve())
            .expect("validated selected pcurve");
        let mut direction = if reversed {
            edge_use.direction().reversed()
        } else {
            edge_use.direction()
        };
        if edge_reversed {
            direction = direction.reversed();
        }
        let projected_curve = if let Some(plane) =
            projected_plane.filter(|_| mapped_domain.try_real_endpoints().is_some())
        {
            let mapped_curve = &stitched_edges
                .iter()
                .find(|edge| edge.id == mapped_edge)
                .expect("every mapped edge has retained transfer geometry")
                .curve;
            if !regularize_to_planar && mapped_curve.kind() != crate::Curve3Kind::Line {
                None
            } else {
                let origin = plane
                    .plane_origin()
                    .expect("projected transfer target is a plane");
                let (u, v) = plane
                    .plane_directions()
                    .expect("projected transfer target is a plane");
                crate::geometry::project_curve_to_plane_frame(mapped_curve, origin, u, v)?
            }
        } else {
            None
        };
        let (pcurve, correspondence) = if let Some(mut curve) = projected_curve {
            if direction == crate::Direction::Reversed {
                curve = curve.reversed().map_err(GeometryError::from)?;
            }
            let pcurve = crate::Pcurve::new(curve);
            let correspondence = if pcurve.kind() == hypercurve::CurveFamily2::CircularArc {
                // Native circular projection retains the whole circle image,
                // but its rational parameter is not affine in the spatial
                // angle. Preserve the existing angular relation for replay.
                crate::ParameterCorrespondence::angular_sweep()
            } else {
                let pcurve_start = pcurve.represented_start()?;
                let pcurve_end = pcurve.represented_end()?;
                let represented = mapped_domain.represented_domain()?;
                let (edge_start, edge_end) = match direction {
                    crate::Direction::Forward => (represented.start(), represented.end()),
                    crate::Direction::Reversed => (represented.end(), represented.start()),
                };
                let scale = ((edge_end - edge_start) / (pcurve_end - pcurve_start))
                    .map_err(GeometryError::Numeric)?;
                let offset = edge_start - &scale * pcurve_start;
                crate::ParameterCorrespondence::affine(scale, offset)
                    .map_err(ConstructionError::from)?
            };
            (pcurve, correspondence)
        } else {
            let pcurve = if reversed {
                source_pcurve.reversed()?
            } else {
                source_pcurve.clone()
            };
            let correspondence = if reversed {
                edge_use
                    .parameter_correspondence()
                    .reversed_pcurve(source_pcurve)?
            } else {
                edge_use.parameter_correspondence().clone()
            }
            .remapped_edge(&transfer.scale, &transfer.offset)?;
            (pcurve, correspondence)
        };
        let pcurve = builder.pcurve(pcurve).map_err(ConstructionError::from)?;
        copied_uses.push(
            builder
                .edge_use_with_image_certificate(
                    mapped_edge,
                    direction,
                    pcurve,
                    correspondence,
                    // The source use was validated before selection. Direct
                    // transfers retain that proof; projected planar pcurves
                    // are constructed from the mapped spatial curve itself.
                    true,
                )
                .map_err(ConstructionError::from)?,
        );
        copied_edges.push(mapped_edge);
    }
    Ok((
        builder
            .wire_with_simplicity_certificate(copied_uses, true)
            .map_err(ConstructionError::from)?,
        copied_edges,
    ))
}

/// Reuse prior transfers of the same source edge. Restrict scalar trims and retain
/// selected domains on their original supports. In planar mode allow certified line
/// images. For singly used edges search the other operand for a proved forward,
/// reversed or affinely related trim. Return the composed parameter map or stage a
/// new edge with exact endpoints. Failed constructions and required comparisons
/// propagate.
#[allow(clippy::too_many_arguments)]
fn copy_or_match_selected_edge(
    model: &ArenaModel,
    source_edge_id: crate::EdgeId,
    is_first: bool,
    builder: &mut ArenaModelBuilder,
    vertices: &mut Vec<(crate::GeometricPoint3, crate::VertexId)>,
    stitched_edges: &mut Vec<StitchedEdge>,
    source_edges: &mut BTreeMap<(bool, crate::EdgeId), StitchedEdgeTransfer>,
    selected_edge_uses: &BTreeMap<(bool, crate::EdgeId), usize>,
    regularize_to_planar: bool,
) -> Result<StitchedEdgeTransfer, BooleanError> {
    if let Some(mapped) = source_edges.get(&(is_first, source_edge_id)) {
        return Ok(mapped.clone());
    }
    let edge = model
        .edge(source_edge_id)
        .expect("validated selected source edge");
    let start = model
        .vertex(edge.start())
        .expect("validated selected start")
        .point();
    let end = model
        .vertex(edge.end())
        .expect("validated selected end")
        .point();
    let curve = model.curve(edge.curve()).expect("validated selected curve");
    // Keep a selected trim in its original canonical chart. The edge domain
    // is already the authoritative restriction; no coefficients or endpoints
    // need to be independently materialized to copy that exact edge.
    let (mut restricted_curve, mut restricted_domain, mut scale, mut offset) =
        if let Some((start, end)) = edge.domain().try_real_endpoints() {
            let restricted = curve.subcurve(start, end)?;
            let domain = restricted.domain().clone();
            let (a, b) = domain
                .try_real_endpoints()
                .ok_or(GeometryError::UnrepresentableParameter)?;
            let scale = ((b - a) / (end - start)).map_err(GeometryError::Numeric)?;
            let offset = a - &scale * start;
            (restricted, domain, scale, offset)
        } else {
            (
                curve.clone(),
                edge.domain().clone(),
                Real::one(),
                Real::zero(),
            )
        };
    if regularize_to_planar
        && restricted_domain.try_real_endpoints().is_some()
        && let Some(line) = restricted_curve.canonical_line()?
    {
        restricted_curve = line;
        restricted_domain = restricted_curve.domain().clone();
        let (start, end) = edge
            .domain()
            .try_real_endpoints()
            .expect("represented source above");
        let (a, b) = restricted_domain
            .try_real_endpoints()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        scale = ((b - a) / (end - start)).map_err(GeometryError::Numeric)?;
        offset = a - &scale * start;
    }
    let cross_matchable = selected_edge_uses
        .get(&(is_first, source_edge_id))
        .is_some_and(|uses| *uses == 1);
    if cross_matchable {
        for candidate in stitched_edges.iter() {
            if candidate.is_first == is_first || !candidate.cross_matchable {
                continue;
            }
            if curve_domains_certify_same_parameterization(
                &restricted_curve,
                &restricted_domain,
                &candidate.curve,
                &candidate.domain,
            ) {
                let mapped = StitchedEdgeTransfer {
                    id: candidate.id,
                    reversed: false,
                    domain: candidate.domain.clone(),
                    scale: scale.clone(),
                    offset: offset.clone(),
                };
                source_edges.insert((is_first, source_edge_id), mapped.clone());
                return Ok(mapped);
            }
            let reversed_curve = restricted_curve.reversed()?;
            let reversed_domain = restricted_domain
                .affine_image(&-Real::one(), &restricted_curve.reversal_pivot())?;
            if curve_domains_certify_same_parameterization(
                &reversed_curve,
                &reversed_domain,
                &candidate.curve,
                &candidate.domain,
            ) {
                let mapped = StitchedEdgeTransfer {
                    id: candidate.id,
                    reversed: true,
                    domain: candidate.domain.clone(),
                    scale: -&scale,
                    offset: restricted_curve.reversal_pivot() - &offset,
                };
                source_edges.insert((is_first, source_edge_id), mapped.clone());
                return Ok(mapped);
            }
            let same =
                start.coincides_with(&candidate.start)? && end.coincides_with(&candidate.end)?;
            let reversed =
                start.coincides_with(&candidate.end)? && end.coincides_with(&candidate.start)?;
            if (same || reversed)
                && let Some((factor, translation)) =
                    restricted_curve.affine_parameter_map_to(&candidate.curve)?
            {
                let mapped_domain = restricted_domain.affine_image(&factor, &translation)?;
                if mapped_domain.start().compare(candidate.domain.start())? == Ordering::Equal
                    && mapped_domain.end().compare(candidate.domain.end())? == Ordering::Equal
                {
                    let reverse = exact_order(&factor, &Real::zero())? == Ordering::Less;
                    if if reverse { reversed } else { same } {
                        let mapped = StitchedEdgeTransfer {
                            id: candidate.id,
                            reversed: reverse,
                            domain: candidate.domain.clone(),
                            scale: &factor * &scale,
                            offset: &factor * &offset + translation,
                        };
                        source_edges.insert((is_first, source_edge_id), mapped.clone());
                        return Ok(mapped);
                    }
                }
            }
            for reverse in [false, true] {
                if restricted_domain.try_real_endpoints().is_some()
                    && candidate.domain.try_real_endpoints().is_some()
                    && (if reverse { reversed } else { same })
                    && exact_edge_curve_equal(&restricted_curve, &candidate.curve, reverse)?
                {
                    let (a, b) = restricted_domain
                        .try_real_endpoints()
                        .expect("represented above");
                    let (c, d) = candidate
                        .domain
                        .try_real_endpoints()
                        .expect("represented above");
                    let factor = ((d - c) / (b - a)).map_err(GeometryError::Numeric)?;
                    let (new_scale, new_offset) = if reverse {
                        (-&factor * &scale, d - &factor * (&offset - a))
                    } else {
                        (&factor * &scale, c + &factor * (&offset - a))
                    };
                    let mapped = StitchedEdgeTransfer {
                        id: candidate.id,
                        reversed: reverse,
                        domain: candidate.domain.clone(),
                        scale: new_scale,
                        offset: new_offset,
                    };
                    source_edges.insert((is_first, source_edge_id), mapped.clone());
                    return Ok(mapped);
                }
            }
        }
    }
    let start_id = copy_or_match_vertex(start, builder, vertices)?;
    let end_id = copy_or_match_vertex(end, builder, vertices)?;
    let curve_id = if let Some(source) = stitched_edges
        .iter()
        .find(|source| source.curve.shares_identity(&restricted_curve))
    {
        source.curve_id
    } else {
        builder
            .curve(restricted_curve.clone())
            .map_err(ConstructionError::from)?
    };
    let id = builder
        .edge_with_endpoint_certificate(start_id, end_id, curve_id, restricted_domain.clone(), true)
        .map_err(ConstructionError::from)?;
    stitched_edges.push(StitchedEdge {
        id,
        curve_id,
        start: start.clone(),
        end: end.clone(),
        curve: restricted_curve,
        domain: restricted_domain.clone(),
        is_first,
        cross_matchable,
    });
    let mapped = StitchedEdgeTransfer {
        id,
        reversed: false,
        domain: restricted_domain,
        scale,
        offset,
    };
    source_edges.insert((is_first, source_edge_id), mapped.clone());
    Ok(mapped)
}

/// Require a common certified curve parameterization and equal lower and upper trim
/// parameters. A comparison failure declines this shortcut and allows other matching
/// proofs.
fn curve_domains_certify_same_parameterization(
    first_curve: &Curve3,
    first_domain: &crate::ParameterRange,
    second_curve: &Curve3,
    second_domain: &crate::ParameterRange,
) -> bool {
    first_curve.has_certified_same_parameterization(second_curve)
        && first_domain.start().compare(second_domain.start()) == Ok(Ordering::Equal)
        && first_domain.end().compare(second_domain.end()) == Ok(Ordering::Equal)
}

/// Accept only a positive strict equality decision. A false return also covers
/// undecided point comparisons and cannot prove separation.
fn points_certifiably_equal(first: &Point3, second: &Point3) -> bool {
    point3_equal(first, second, crate::STRICT_PREDICATES).value() == Some(true)
}

/// Compare directed represented edge curves after optional reversal. Lines use both
/// endpoints. For other curves prefer identical exact data, then allow equal-length
/// circular charts with certified parameter translation. Unordered planar images
/// remain separate. Propagate other comparison and reversal failures.
fn exact_edge_curve_equal(
    candidate: &Curve3,
    existing: &Curve3,
    reversed: bool,
) -> Result<bool, GeometryError> {
    let candidate = if reversed {
        candidate.reversed()?
    } else {
        candidate.clone()
    };
    // A line edge curve is the directed segment between its exact endpoints.
    // Compare them here rather than relying on every caller to have done so.
    if let (Curve3ExactData::Line(actual), Curve3ExactData::Line(expected)) =
        (candidate.exact_data(), existing.exact_data())
    {
        return Ok(points_certifiably_equal(&actual.start, &expected.start)
            && points_certifiably_equal(&actual.end, &expected.end));
    }
    match crate::topology::compare_curve3_exact_data(
        &candidate.exact_data(),
        &existing.exact_data(),
    ) {
        Ok(Ordering::Equal) => return Ok(true),
        Ok(_) => {}
        // Planar images over one frame with structurally distinct sources
        // have no canonical order; they are not proved equal, so the edge is
        // kept separate rather than merged or refused.
        Err(GeometryError::UnsupportedIntersection)
            if matches!(
                (candidate.exact_data(), existing.exact_data()),
                (
                    Curve3ExactData::PlanarImage(_),
                    Curve3ExactData::PlanarImage(_)
                )
            ) =>
        {
            return Ok(false);
        }
        Err(error) => return Err(error),
    }
    let (Curve3ExactData::EllipseArc(actual), Curve3ExactData::EllipseArc(mut expected)) =
        (candidate.exact_data(), existing.exact_data())
    else {
        return Ok(false);
    };
    if !actual.circle
        || !expected.circle
        || exact_order(
            &(&actual.domain_end - &actual.domain_start),
            &(&expected.domain_end - &expected.domain_start),
        )? != Ordering::Equal
    {
        return Ok(false);
    }
    // The edge remap translates equal-length angular charts. The native image
    // validator proves center, radii, start radial vector and signed tangent;
    // that proves every parameter, including reflected/rotated circle frames.
    expected.domain_start = actual.domain_start.clone();
    expected.domain_end = actual.domain_end.clone();
    crate::topology::circle_data_parameterizations_equal(&actual, &expected).map_err(|error| {
        match error {
            crate::BuildError::Geometry(error) => error,
            _ => unreachable!("complete circle comparison only compares exact geometry"),
        }
    })
}

/// Reuse the first staged vertex with proved point coincidence, including selected
/// coordinates. Otherwise append the source point to the builder and lookup list.
/// Propagate comparison or allocation-limit errors.
fn copy_or_match_vertex(
    point: &crate::GeometricPoint3,
    builder: &mut ArenaModelBuilder,
    vertices: &mut Vec<(crate::GeometricPoint3, crate::VertexId)>,
) -> Result<crate::VertexId, BooleanError> {
    for (candidate, id) in vertices.iter() {
        if point.coincides_with(candidate)? {
            return Ok(*id);
        }
    }
    let id = builder
        .vertex(point.clone())
        .map_err(ConstructionError::from)?;
    vertices.push((point.clone(), id));
    Ok(id)
}

/// Count the Cartesian face pairs before visiting them. On a 32-bit
/// target even two 65,536-face shells exceed the reporting range.
/// A count outside the target word is a representation limit.
fn face_pair_count(first: usize, second: usize) -> Result<usize, GeometryError> {
    first
        .checked_mul(second)
        .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))
}

/// Builds certified face-pair broad-phase and exact carrier-intersection
/// evidence for two solids.
///
/// An unrepresentable Cartesian face count fails with `Problem::OutOfRange`
/// before pair enumeration. Retained memory can grow with the number of
/// pairs and their traces. Solver counters do not bound this walk.
///
/// Use [`intersect_faces`] when the operands are validated faces that do not
/// belong to solids, such as open tensor patches.
pub fn intersection_graph(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
) -> Result<ArenaSolidIntersectionGraph, BooleanError> {
    crate::context::strict(|| {
        let first_faces = solid_faces(first_model, first_solid)?
            .into_iter()
            .map(|face| Ok((face, certified_face_bounds(first_model, face)?)))
            .collect::<Result<Vec<_>, GeometryError>>()?;
        let second_faces = solid_faces(second_model, second_solid)?
            .into_iter()
            .map(|face| Ok((face, certified_face_bounds(second_model, face)?)))
            .collect::<Result<Vec<_>, GeometryError>>()?;
        let candidate_pairs = face_pair_count(first_faces.len(), second_faces.len())?;
        let mut broad_phase_rejections = 0;
        let mut exact_disjoint_pairs = 0;
        let mut exact_intersection_pairs = 0;
        let mut unsupported_pairs = 0;
        let mut trimmed_curve_fragments = 0;
        let mut unresolved_trim_pairs = 0;
        let mut intersections = Vec::new();
        for (first_face, first_bounds) in &first_faces {
            for (second_face, second_bounds) in &second_faces {
                if let (Some(first), Some(second)) = (first_bounds, second_bounds)
                    && aabbs_strictly_separated(first, second)?
                {
                    broad_phase_rejections += 1;
                    continue;
                }
                match intersect_face_carriers(first_model, *first_face, second_model, *second_face)?
                {
                    None => exact_disjoint_pairs += 1,
                    Some(pair) => match &pair.relation {
                        FacePairRelation::Exact(_) => {
                            exact_intersection_pairs += 1;
                            match &pair.trim {
                                FacePairTrim::CurveFragments(fragments) => {
                                    trimmed_curve_fragments += fragments.len();
                                }
                                FacePairTrim::SurfaceCurveFragments(fragments) => {
                                    trimmed_curve_fragments += fragments.len();
                                }
                                FacePairTrim::Components {
                                    surface_curve_fragments,
                                    ..
                                } => {
                                    trimmed_curve_fragments += surface_curve_fragments.len();
                                }
                                FacePairTrim::Unresolved(_) => unresolved_trim_pairs += 1,
                                FacePairTrim::NotAvailable
                                | FacePairTrim::CompleteCarrier
                                | FacePairTrim::CoincidentFaces { .. }
                                | FacePairTrim::SurfaceRegion { .. }
                                | FacePairTrim::PointContact(_)
                                | FacePairTrim::NoContact
                                | FacePairTrim::PlanarBoundaryContact { .. }
                                | FacePairTrim::NoCurveInterior => {}
                            }
                            intersections.push(pair);
                        }
                        FacePairRelation::Unsupported => {
                            unsupported_pairs += 1;
                            intersections.push(pair);
                        }
                    },
                }
            }
        }
        debug_assert_eq!(
            candidate_pairs,
            broad_phase_rejections
                + exact_disjoint_pairs
                + exact_intersection_pairs
                + unsupported_pairs
        );
        Ok(ArenaSolidIntersectionGraph {
            first_model: first_model.clone(),
            first_solid,
            second_model: second_model.clone(),
            second_solid,
            candidate_pairs,
            broad_phase_rejections,
            exact_disjoint_pairs,
            exact_intersection_pairs,
            unsupported_pairs,
            trimmed_curve_fragments,
            unresolved_trim_pairs,
            intersections,
        })
    })
}

/// Intersects two validated faces, including faces in open shells.
///
/// `None` means certified broad-phase or complete-carrier disjointness.
/// Strict separation of a plane and a finite face box also suffices.
/// Otherwise the returned record retains either the exact carrier relation and
/// its two-face trim evidence, or an explicit unsupported carrier pair.
pub fn intersect_faces(
    first_model: &ArenaModel,
    first_face: FaceId,
    second_model: &ArenaModel,
    second_face: FaceId,
) -> Result<Option<ArenaFacePairIntersection>, BooleanError> {
    crate::context::strict(|| {
        if first_model.face(first_face).is_none() {
            return Err(QueryError::InvalidReference {
                kind: crate::EntityKind::Face,
                index: first_face.index(),
            }
            .into());
        }
        if second_model.face(second_face).is_none() {
            return Err(QueryError::InvalidReference {
                kind: crate::EntityKind::Face,
                index: second_face.index(),
            }
            .into());
        }
        let first_bounds = certified_face_bounds(first_model, first_face)?;
        let second_bounds = certified_face_bounds(second_model, second_face)?;
        if let (Some(first), Some(second)) = (&first_bounds, &second_bounds)
            && aabbs_strictly_separated(first, second)?
        {
            return Ok(None);
        }
        intersect_face_carriers(first_model, first_face, second_model, second_face)
    })
}

/// Partitions one rational Bézier or NURBS face by the exact boundary of a
/// coplanar trimmed plane region.
///
/// Affine tensor carriers retain native inverse pcurves without fitting. A
/// returned `None` means that the tensor does not have the cutter's supporting
/// plane, the inputs or traces are unsupported, or no usable traces remain.
pub fn partition_contained_face_by_plane_region(
    contained_model: &ArenaModel,
    contained_face: FaceId,
    plane_model: &ArenaModel,
    plane_face: FaceId,
) -> Result<Option<(ArenaModel, ArenaFacePartition)>, BooleanError> {
    crate::context::strict(|| {
        if contained_model.face(contained_face).is_none() {
            return Err(QueryError::InvalidReference {
                kind: crate::EntityKind::Face,
                index: contained_face.index(),
            }
            .into());
        }
        if plane_model.face(plane_face).is_none() {
            return Err(QueryError::InvalidReference {
                kind: crate::EntityKind::Face,
                index: plane_face.index(),
            }
            .into());
        }
        let tensor = face_surface(contained_model, contained_face);
        let cutter = face_surface(plane_model, plane_face);
        if cutter.kind() != crate::SurfaceKind::Plane
            || !matches!(
                tensor.kind(),
                crate::SurfaceKind::RationalBezier | crate::SurfaceKind::Nurbs
            )
        {
            return Ok(None);
        }
        // A graph call already carries a ContainedSurface relation. Direct
        // callers supply only faces. Extending straight edges into cutting
        // planes is valid here only after proving the tensor lies in the cutter.
        let Some(support) = tensor.canonical_plane()? else {
            return Ok(None);
        };
        if !support.planes_coincident(cutter)? {
            return Ok(None);
        }
        let Some(traces) = contained_face_boundary_traces_from_plane(
            contained_model,
            contained_face,
            plane_model,
            plane_face,
        )?
        else {
            return Ok(None);
        };
        if traces.is_empty() {
            return Ok(None);
        }
        contained_model
            .split_face_by_surface_curves(
                contained_face,
                &traces,
                SurfaceIntersectionOperand::First,
            )
            .map(Some)
            .map_err(BooleanError::from)
    })
}

/// Retain nonempty carrier relations separately from their finite trim results. Treat
/// an atlas curve lacking operand pcurves as unsupported. A strict plane separation
/// can still eliminate an unsupported pair. Return `None` only for a proven miss, and
/// propagate other geometry errors.
fn intersect_face_carriers(
    first_model: &ArenaModel,
    first_face: FaceId,
    second_model: &ArenaModel,
    second_face: FaceId,
) -> Result<Option<ArenaFacePairIntersection>, BooleanError> {
    let first_surface = face_surface(first_model, first_face);
    let second_surface = face_surface(second_model, second_face);
    let carrier_intersection = match first_surface.intersect_surface(second_surface) {
        // Pieces sectioned through an internal atlas carry no face pcurves,
        // so face trimming cannot consume them; such pairs keep the existing
        // unsupported-carrier handling below.
        Ok(intersection) if intersection.has_curve_without_operand_pcurves() => {
            Err(GeometryError::UnsupportedIntersection)
        }
        result => result,
    };
    match carrier_intersection {
        Ok(SurfaceSurfaceIntersection::None) => Ok(None),
        Ok(intersection) => {
            let trim = trim_face_pair_intersection(
                first_model,
                first_face,
                second_model,
                second_face,
                &intersection,
            )?;
            Ok(Some(ArenaFacePairIntersection {
                first_face,
                second_face,
                relation: FacePairRelation::Exact(intersection),
                trim,
            }))
        }
        Err(GeometryError::UnsupportedIntersection) => {
            // Infinite supports may have an unrepresented intersection far
            // outside these finite faces. A strict plane/bounds separation
            // proves that the unsupported carrier work is unnecessary.
            if plane_separates_finite_face(first_surface, second_model, second_face)?
                || plane_separates_finite_face(second_surface, first_model, first_face)?
            {
                return Ok(None);
            }
            Ok(Some(ArenaFacePairIntersection {
                first_face,
                second_face,
                relation: FacePairRelation::Unsupported,
                trim: FacePairTrim::NotAvailable,
            }))
        }
        Err(error) => Err(error.into()),
    }
}

/// Try to reject a face using the signed range of a plane on its certified box. A
/// nonplane, absent box, touching interval or undecided plane classification leaves
/// the pair live. Propagate failures while constructing the box.
fn plane_separates_finite_face(
    plane: &Surface,
    model: &ArenaModel,
    face: FaceId,
) -> Result<bool, GeometryError> {
    let Some(origin) = plane.plane_origin() else {
        return Ok(false);
    };
    let Some(bounds) = certified_face_bounds(model, face)? else {
        return Ok(false);
    };
    let (u, v) = plane.plane_directions().expect("plane carries directions");
    let normal = u.cross(v);
    let offset = -normal.dot(&(origin - &Point3::new(Real::zero(), Real::zero(), Real::zero())));
    let plane = hyperlimit::Plane3::new(
        Point3::new(
            normal.0[0].clone(),
            normal.0[1].clone(),
            normal.0[2].clone(),
        ),
        offset,
    );
    Ok(matches!(
        hyperlimit::classify_plane_aabb3(
            &plane,
            &bounds.mins,
            &bounds.maxs,
            crate::STRICT_PREDICATES
        ),
        PredicateOutcome::Decided {
            value: hyperlimit::PlaneAabbRelation::Below | hyperlimit::PlaneAabbRelation::Above,
            ..
        }
    ))
}

/// Restrict a known carrier relation to two validated faces. Keep complete relations
/// for two boundaryless faces, partition coincident faces in both directions and clip
/// points, curves and contained regions by dimension. For two planes try native line
/// segments first, then paired affine charts for unsupported contours or
/// unrepresentable parameters. Preserve unsupported trims, unresolved classifications
/// and geometry errors separately.
fn trim_face_pair_intersection(
    first_model: &ArenaModel,
    first_face: FaceId,
    second_model: &ArenaModel,
    second_face: FaceId,
    intersection: &SurfaceSurfaceIntersection,
) -> Result<FacePairTrim, GeometryError> {
    if face_is_boundaryless(first_model, first_face)
        && face_is_boundaryless(second_model, second_face)
    {
        return match intersection {
            SurfaceSurfaceIntersection::Point(point) => Ok(FacePairTrim::PointContact(
                point
                    .try_coordinates()
                    .ok_or(GeometryError::UnsupportedSelectedEvaluation)?
                    .clone(),
            )),
            SurfaceSurfaceIntersection::Points(points) => Ok(point_contacts_trim(
                points
                    .iter()
                    .map(|point| {
                        point
                            .try_coordinates()
                            .cloned()
                            .ok_or(GeometryError::UnsupportedSelectedEvaluation)
                    })
                    .collect::<Result<Vec<_>, _>>()?,
            )),
            SurfaceSurfaceIntersection::Curve(curve) => {
                Ok(FacePairTrim::SurfaceCurveFragments(vec![
                    curve.as_ref().clone(),
                ]))
            }
            SurfaceSurfaceIntersection::Curves(curves) => {
                Ok(FacePairTrim::SurfaceCurveFragments(curves.clone()))
            }
            SurfaceSurfaceIntersection::Components(components) => trim_intersection_components(
                first_model,
                first_face,
                second_model,
                second_face,
                components,
            ),
            _ => Ok(FacePairTrim::CompleteCarrier),
        };
    }
    if matches!(intersection, SurfaceSurfaceIntersection::Coincident) {
        let first_traces = coplanar_boundary_split_traces(
            second_model,
            second_face,
            first_model,
            first_face,
            SurfaceIntersectionOperand::First,
        )?;
        let second_traces = coplanar_boundary_split_traces(
            first_model,
            first_face,
            second_model,
            second_face,
            SurfaceIntersectionOperand::Second,
        )?;
        return Ok(match (first_traces, second_traces) {
            (
                Classification::Decided(Some(first_traces)),
                Classification::Decided(Some(second_traces)),
            ) if first_traces.is_empty()
                && second_traces.is_empty()
                && face_surface(first_model, first_face).kind() == crate::SurfaceKind::Plane =>
            {
                let first_witness = planar_face_interior_witness(first_model, first_face)
                    .map_err(boolean_witness_geometry_error)?;
                match point_in_supported_face_trim(second_model, second_face, &first_witness)? {
                    Some(Classification::Decided(true)) => FacePairTrim::CoincidentFaces {
                        first_traces,
                        second_traces,
                    },
                    Some(Classification::Uncertain(reason)) => FacePairTrim::Unresolved(reason),
                    Some(Classification::Decided(false)) => {
                        let target = face_surface(second_model, second_face);
                        let first = planar_face_region_in_chart(first_model, first_face, target)?;
                        let second = planar_face_region(second_model, second_face)?;
                        if first
                            .boolean_region(&second, BooleanOp::Intersection)?
                            .is_empty()
                        {
                            planar_boundary_contact(
                                &first,
                                &second,
                                SurfaceIntersectionOperand::Second,
                            )?
                        } else {
                            FacePairTrim::CoincidentFaces {
                                first_traces,
                                second_traces,
                            }
                        }
                    }
                    None => FacePairTrim::NotAvailable,
                }
            }
            (
                Classification::Decided(Some(first_traces)),
                Classification::Decided(Some(second_traces)),
            ) => FacePairTrim::CoincidentFaces {
                first_traces,
                second_traces,
            },
            (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
                FacePairTrim::Unresolved(reason)
            }
            (Classification::Decided(None), _) | (_, Classification::Decided(None)) => {
                FacePairTrim::NotAvailable
            }
        });
    }
    if let SurfaceSurfaceIntersection::ContainedSurface(contained) = intersection {
        return trim_contained_surface_region(
            first_model,
            first_face,
            second_model,
            second_face,
            *contained,
        );
    }
    if let SurfaceSurfaceIntersection::Point(point) = intersection {
        return trim_point_contact(first_model, first_face, second_model, second_face, point);
    }
    if let SurfaceSurfaceIntersection::Points(points) = intersection {
        let mut retained = Vec::new();
        for point in points {
            match trim_point_contact(first_model, first_face, second_model, second_face, point)? {
                FacePairTrim::PointContact(point) => retained.push(point),
                FacePairTrim::NoContact => {}
                FacePairTrim::Unresolved(reason) => {
                    return Ok(FacePairTrim::Unresolved(reason));
                }
                _ => return Ok(FacePairTrim::NotAvailable),
            }
        }
        return Ok(point_contacts_trim(retained));
    }
    if let SurfaceSurfaceIntersection::Circle(curve) | SurfaceSurfaceIntersection::Ellipse(curve) =
        intersection
    {
        let planar_face = if face_surface(first_model, first_face).kind()
            == crate::SurfaceKind::Plane
            && face_is_boundaryless(second_model, second_face)
        {
            Some((
                first_model,
                first_face,
                SurfaceIntersectionOperand::First,
                face_surface(second_model, second_face),
            ))
        } else if face_is_boundaryless(first_model, first_face)
            && face_surface(second_model, second_face).kind() == crate::SurfaceKind::Plane
        {
            Some((
                second_model,
                second_face,
                SurfaceIntersectionOperand::Second,
                face_surface(first_model, first_face),
            ))
        } else {
            None
        };
        return match planar_face {
            Some((model, face, operand, opposite_surface)) => {
                trim_conic_to_planar_face(curve, model, face, operand, opposite_surface)
            }
            None => Ok(FacePairTrim::NotAvailable),
        };
    }
    if let SurfaceSurfaceIntersection::Curve(curve) = intersection {
        return trim_retained_surface_curve(
            first_model,
            first_face,
            second_model,
            second_face,
            curve,
        );
    }
    if let SurfaceSurfaceIntersection::Curves(curves) = intersection {
        let mut retained = Vec::new();
        for curve in curves {
            match trim_retained_surface_curve(
                first_model,
                first_face,
                second_model,
                second_face,
                curve,
            )? {
                FacePairTrim::SurfaceCurveFragments(fragments) => retained.extend(fragments),
                FacePairTrim::NoCurveInterior | FacePairTrim::NoContact => {}
                FacePairTrim::Unresolved(reason) => return Ok(FacePairTrim::Unresolved(reason)),
                FacePairTrim::NotAvailable => return Ok(FacePairTrim::NotAvailable),
                _ => return Ok(FacePairTrim::NotAvailable),
            }
        }
        return Ok(if retained.is_empty() {
            FacePairTrim::NoCurveInterior
        } else {
            FacePairTrim::SurfaceCurveFragments(retained)
        });
    }
    if let SurfaceSurfaceIntersection::Components(components) = intersection {
        return trim_intersection_components(
            first_model,
            first_face,
            second_model,
            second_face,
            components,
        );
    }
    if let SurfaceSurfaceIntersection::Rays(rays) = intersection {
        return trim_supported_surface_rays(
            first_model,
            first_face,
            second_model,
            second_face,
            rays,
        );
    }
    if let SurfaceSurfaceIntersection::Ray(ray) = intersection {
        return trim_supported_surface_rays(
            first_model,
            first_face,
            second_model,
            second_face,
            std::slice::from_ref(ray.as_ref()),
        );
    }
    if let SurfaceSurfaceIntersection::Lines(lines) = intersection {
        return trim_supported_surface_lines(
            first_model,
            first_face,
            second_model,
            second_face,
            lines,
        );
    }
    let SurfaceSurfaceIntersection::Line(line) = intersection else {
        return Ok(FacePairTrim::NotAvailable);
    };
    let first_surface = face_surface(first_model, first_face);
    let second_surface = face_surface(second_model, second_face);
    if first_surface.kind() != crate::SurfaceKind::Plane
        || second_surface.kind() != crate::SurfaceKind::Plane
    {
        return trim_supported_surface_lines(
            first_model,
            first_face,
            second_model,
            second_face,
            std::slice::from_ref(line.as_ref()),
        );
    }
    let (span_start, span_end) = match spanning_segment_on_planar_face(
        first_model,
        first_face,
        &line.point,
        &line.direction,
    )? {
        Classification::Decided(Some(span)) => span,
        Classification::Decided(None) => return Ok(FacePairTrim::NoCurveInterior),
        Classification::Uncertain(reason) => return Ok(FacePairTrim::Unresolved(reason)),
    };
    let native = (|| -> Result<FacePairTrim, GeometryError> {
        let first_fragments =
            match trim_segment_to_planar_face(first_model, first_face, &span_start, &span_end)? {
                Classification::Decided(fragments) => fragments,
                Classification::Uncertain(reason) => return Ok(FacePairTrim::Unresolved(reason)),
            };
        if first_fragments.is_empty() {
            return Ok(FacePairTrim::NoCurveInterior);
        }
        let mut common_fragments = Vec::new();
        for fragment in first_fragments {
            let start = fragment.evaluate_real(fragment.domain().represented_start()?)?;
            let end = fragment.evaluate_real(fragment.domain().represented_end()?)?;
            match trim_segment_to_planar_face(second_model, second_face, &start, &end)? {
                Classification::Decided(fragments) => common_fragments.extend(fragments),
                Classification::Uncertain(reason) => return Ok(FacePairTrim::Unresolved(reason)),
            }
        }
        Ok(if common_fragments.is_empty() {
            FacePairTrim::NoCurveInterior
        } else {
            FacePairTrim::CurveFragments(common_fragments)
        })
    })();
    match native {
        Err(GeometryError::UnsupportedPcurveContour | GeometryError::UnrepresentableParameter) => {
            let first_source = Curve2::from(LineSeg2::try_new(
                project_to_plane(first_surface, &span_start)?,
                project_to_plane(first_surface, &span_end)?,
            )?);
            let second_source = Curve2::from(LineSeg2::try_new(
                project_to_plane(second_surface, &span_start)?,
                project_to_plane(second_surface, &span_end)?,
            )?);
            let (u, v) = first_surface.plane_directions().expect("planar line pair");
            let curve = Curve3::planar_image(
                first_source.clone(),
                first_surface
                    .plane_origin()
                    .expect("planar line pair")
                    .clone(),
                u.clone(),
                v.clone(),
            )?;
            // The exact plane-plane intersection supplies the common line.
            // Both plane charts and this line are affine in the same unit
            // parameter, so their endpoint projections prove the whole image.
            let retained = SurfaceIntersectionCurve::from_certified_exact_pcurves(
                curve,
                first_source,
                second_source,
            )?;
            trim_retained_surface_curve(
                first_model,
                first_face,
                second_model,
                second_face,
                &retained,
            )
        }
        other => other,
    }
}

/// Express a face already known to lie in a plane in that plane’s chart. An untrimmed
/// plane or an empty regularized remainder proves coverage. Otherwise retain the area
/// intersection or test both boundaries in operand order before declaring a miss.
/// Return unavailable for a nonplane target or unsupported projection.
fn trim_contained_surface_region(
    first_model: &ArenaModel,
    first_face: FaceId,
    second_model: &ArenaModel,
    second_face: FaceId,
    contained: SurfaceIntersectionOperand,
) -> Result<FacePairTrim, GeometryError> {
    let (contained_model, contained_face, plane_model, plane_face, plane_operand) = match contained
    {
        SurfaceIntersectionOperand::First => (
            first_model,
            first_face,
            second_model,
            second_face,
            SurfaceIntersectionOperand::Second,
        ),
        SurfaceIntersectionOperand::Second => (
            second_model,
            second_face,
            first_model,
            first_face,
            SurfaceIntersectionOperand::First,
        ),
    };
    let plane_surface = face_surface(plane_model, plane_face);
    if plane_surface.kind() != crate::SurfaceKind::Plane {
        return Ok(FacePairTrim::NotAvailable);
    }
    let Some(contained_region) =
        project_face_region_to_plane(contained_model, contained_face, plane_surface)?
    else {
        return Ok(FacePairTrim::NotAvailable);
    };
    let (region, covers_contained_face) = if face_is_boundaryless(plane_model, plane_face) {
        (contained_region, true)
    } else {
        let plane_region = planar_face_region(plane_model, plane_face)?;
        let remainder = contained_region.boolean_region(&plane_region, BooleanOp::Difference)?;
        if remainder.is_empty() {
            (contained_region, true)
        } else {
            let area = contained_region.boolean_region(&plane_region, BooleanOp::Intersection)?;
            if area.is_empty() {
                return match plane_operand {
                    SurfaceIntersectionOperand::Second => {
                        planar_boundary_contact(&contained_region, &plane_region, plane_operand)
                    }
                    SurfaceIntersectionOperand::First => {
                        planar_boundary_contact(&plane_region, &contained_region, plane_operand)
                    }
                };
            }
            (area, false)
        }
    };
    Ok(FacePairTrim::SurfaceRegion {
        parameterized_on: plane_operand,
        region,
        covers_contained_face,
    })
}

/// Express a planar face's complete filled trim in a coincident plane's
/// chart. The projected origin and basis endpoints determine the affine
/// coordinate change, including shears and orientation reversal.
fn planar_face_region_in_chart(
    model: &ArenaModel,
    face: FaceId,
    target: &Surface,
) -> Result<CurveRegion2, GeometryError> {
    let source = face_surface(model, face);
    let origin = source.plane_origin().expect("coplanar trim source");
    let (u, v) = source.plane_directions().expect("coplanar trim source");
    let offset = project_to_plane(target, origin)?;
    let u_end = project_to_plane(target, &(origin.clone() + u.clone()))?;
    let v_end = project_to_plane(target, &(origin.clone() + v.clone()))?;
    Ok(planar_face_region(model, face)?.transform_affine(
        &(u_end.x() - offset.x()),
        &(v_end.x() - offset.x()),
        &(u_end.y() - offset.y()),
        &(v_end.y() - offset.y()),
        offset.x(),
        offset.y(),
    )?)
}

/// Classify the closed boundaries of two regions with a proved empty area
/// intersection. Both regions use the named plane chart and must be passed
/// in face-pair order so the caller can reuse their parameter correspondences.
fn planar_boundary_contact(
    first: &CurveRegion2,
    second: &CurveRegion2,
    parameterized_on: SurfaceIntersectionOperand,
) -> Result<FacePairTrim, GeometryError> {
    let boundary = match crate::error::classified(first.intersect_region(second))? {
        Classification::Decided(boundary) => boundary,
        Classification::Uncertain(reason) => return Ok(FacePairTrim::Unresolved(reason)),
    };
    if boundary.is_disjoint() {
        return Ok(FacePairTrim::NoContact);
    }
    if !boundary.is_complete() {
        return Ok(boundary
            .blockers()
            .iter()
            .find_map(|b| b.uncertainty_reason())
            .map_or(FacePairTrim::NotAvailable, FacePairTrim::Unresolved));
    }
    Ok(FacePairTrim::PlanarBoundaryContact {
        parameterized_on,
        boundary,
    })
}

/// Union regular sheets of a coplanar revolution to preserve multiply
/// covered material. Other projections use the oriented outer and inner
/// paths with nonzero winding. Return no region for a missing image and
/// propagate geometric and planar Boolean errors.
fn project_face_region_to_plane(
    model: &ArenaModel,
    face: FaceId,
    plane: &Surface,
) -> Result<Option<CurveRegion2>, GeometryError> {
    if face_surface(model, face).kind() == crate::SurfaceKind::Revolution {
        return revolution::planar_image(model, face, plane);
    }
    let Some(paths) = project_face_boundary_paths_to_plane(model, face, plane)? else {
        return Ok(None);
    };
    let face = model.face(face).expect("validated contained face");
    let roles = std::iter::once(CurveRegionLoopRole::Material)
        .chain(std::iter::repeat_n(
            CurveRegionLoopRole::Hole,
            face.inner().len(),
        ))
        .collect::<Vec<_>>();
    let fill_rules = vec![FillRule::NonZero; paths.len()];
    Ok(Some(
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(&paths, &roles, &fill_rules)?,
    ))
}

/// For a face known to lie in the target plane, restrict spatial edges to represented
/// endpoints, apply wire traversal and project outer then inner wires. Return `None`
/// without an outer wire or supported projection. Reject unavailable scalar endpoints
/// and invalid paths.
fn project_face_boundary_paths_to_plane(
    model: &ArenaModel,
    face: FaceId,
    plane: &Surface,
) -> Result<Option<Vec<CurvePath2>>, GeometryError> {
    let face = model.face(face).expect("validated contained face");
    let Some(outer) = face.outer() else {
        return Ok(None);
    };
    let origin = plane
        .plane_origin()
        .expect("contained-region target must be a plane");
    let (u, v) = plane
        .plane_directions()
        .expect("contained-region target must be a plane");
    let wires = std::iter::once(outer).chain(face.inner().iter().copied());
    let mut paths = Vec::with_capacity(1 + face.inner().len());
    for wire in wires {
        let wire = model.wire(wire).expect("validated contained-face wire");
        let mut projected = Vec::with_capacity(wire.edge_uses().len());
        for edge_use in wire.edge_uses() {
            let edge_use = model
                .edge_use(*edge_use)
                .expect("validated contained-face edge use");
            let edge = model
                .edge(edge_use.edge())
                .expect("validated contained-face edge");
            let curve = model
                .curve(edge.curve())
                .expect("validated contained-face spatial curve")
                .subcurve(
                    (edge.domain().start())
                        .try_real()
                        .ok_or(crate::GeometryError::UnrepresentableParameter)?,
                    (edge.domain().end())
                        .try_real()
                        .ok_or(crate::GeometryError::UnrepresentableParameter)?,
                )?;
            let curve = match edge_use.direction() {
                crate::Direction::Forward => curve,
                crate::Direction::Reversed => curve.reversed()?,
            };
            let Some(curve) = crate::geometry::project_curve_to_plane_frame(&curve, origin, u, v)?
            else {
                return Ok(None);
            };
            projected.push(curve);
        }
        paths.push(CurvePath2::try_new(projected)?);
    }
    Ok(Some(paths))
}

/// Prepare splitting lines on the plane containing the source face. Clip projected
/// boundaries to any plane trim and require an exact straight image for each native
/// Bézier span. Unsupported projections, blocked clipped decompositions or missing
/// line certificates give `None`. Propagate other failures and partition along
/// complete supports.
pub(crate) fn contained_face_boundary_traces_on_plane(
    contained_model: &ArenaModel,
    contained_face: FaceId,
    plane_model: &ArenaModel,
    plane_face: FaceId,
) -> Result<Option<Vec<Curve3>>, BooleanError> {
    let plane = face_surface(plane_model, plane_face);
    if plane.kind() != crate::SurfaceKind::Plane {
        return Ok(None);
    }
    let Some(paths) = project_face_boundary_paths_to_plane(contained_model, contained_face, plane)?
    else {
        return Ok(None);
    };
    let plane_region = (!face_is_boundaryless(plane_model, plane_face))
        .then(|| planar_face_region(plane_model, plane_face))
        .transpose()?;
    let mut traces = Vec::new();
    for curve in paths.iter().flat_map(|path| path.curves()) {
        if let Some(region) = &plane_region {
            for fragment in curve
                .trim_inside_region(region)
                .map_err(GeometryError::from)?
            {
                let spans = match fragment.native_bezier_fragments() {
                    Ok(spans) => spans,
                    Err(ExactCurveError::Blocked(_)) => return Ok(None),
                    Err(error) => return Err(GeometryError::from(error).into()),
                };
                for span in spans {
                    let Some(line) = lift_planar_line_image(plane, &span.curve())? else {
                        return Ok(None);
                    };
                    traces.push(line);
                }
            }
        } else {
            for fragment in curve
                .native_bezier_fragments()
                .map_err(GeometryError::from)?
            {
                let Some(line) = lift_planar_line_image(plane, &fragment.curve())? else {
                    return Ok(None);
                };
                traces.push(line);
            }
        }
    }
    planar_line_support_split_traces(plane_model, plane_face, &traces).map(Some)
}

/// Transfer boundary traces to a tensor already proved to lie in the cutter
/// plane. Straight edges partition by their full line supports. Curved edges
/// require an exact inverse parameter curve over their retained domain.
fn contained_face_boundary_traces_from_plane(
    contained_model: &ArenaModel,
    contained_face: FaceId,
    plane_model: &ArenaModel,
    plane_face: FaceId,
) -> Result<Option<Vec<SurfaceIntersectionCurve>>, BooleanError> {
    let plane = face_surface(plane_model, plane_face);
    if plane.kind() != crate::SurfaceKind::Plane {
        return Ok(None);
    }
    let Some((plane_u, plane_v)) = plane.plane_directions() else {
        unreachable!("plane kind carries plane directions");
    };
    let plane_normal = plane_u.cross(plane_v);
    let plane_face_record = plane_model.face(plane_face).expect("validated plane face");
    let Some(_) = plane_face_record.outer() else {
        return Ok(None);
    };
    let contained_surface = face_surface(contained_model, contained_face);
    if !matches!(
        contained_surface.kind(),
        crate::SurfaceKind::RationalBezier | crate::SurfaceKind::Nurbs
    ) {
        return Ok(None);
    }
    let affine_parameter_plane = contained_surface.affine_parameter_plane()?;

    let mut support_planes = Vec::<Surface>::new();
    let mut traces = Vec::new();
    for wire_id in plane_face_record
        .outer()
        .into_iter()
        .chain(plane_face_record.inner().iter().copied())
    {
        let wire_trace_start = traces.len();
        let wire = plane_model.wire(wire_id).expect("validated plane wire");
        for edge_use_id in wire.edge_uses() {
            let edge_use = plane_model
                .edge_use(*edge_use_id)
                .expect("validated plane edge use");
            let edge = plane_model
                .edge(edge_use.edge())
                .expect("validated plane edge");
            let edge_curve = plane_model
                .curve(edge.curve())
                .expect("validated plane edge curve");
            if edge_curve.kind() != crate::Curve3Kind::Line {
                if !matches!(
                    edge_curve.kind(),
                    crate::Curve3Kind::RationalBezier | crate::Curve3Kind::Nurbs
                ) {
                    return Ok(None);
                }
                let curve = edge_curve.subcurve(
                    (edge.domain().start())
                        .try_real()
                        .ok_or(crate::GeometryError::UnrepresentableParameter)?,
                    (edge.domain().end())
                        .try_real()
                        .ok_or(crate::GeometryError::UnrepresentableParameter)?,
                )?;
                let pcurve = if let Some(parameter_plane) = &affine_parameter_plane {
                    let parameter_origin = parameter_plane
                        .plane_origin()
                        .expect("affine parameter certificate is a plane");
                    let (parameter_u, parameter_v) = parameter_plane
                        .plane_directions()
                        .expect("affine parameter certificate is a plane");
                    let Some(pcurve) = crate::geometry::project_curve_to_plane_frame(
                        &curve,
                        parameter_origin,
                        parameter_u,
                        parameter_v,
                    )?
                    else {
                        return Ok(None);
                    };
                    pcurve
                } else {
                    let Some(pcurve) = contained_surface.affine_bilinear_inverse_pcurve(&curve)?
                    else {
                        return Ok(None);
                    };
                    pcurve
                };
                let candidate = SurfaceIntersectionCurve::from_certified_exact_pcurves(
                    curve,
                    pcurve.clone(),
                    pcurve,
                )?;
                if !push_contained_face_curve_fragments(
                    contained_model,
                    contained_face,
                    candidate,
                    false,
                    &mut traces,
                )? {
                    return Ok(None);
                }
                continue;
            }
            let start = plane_model
                .vertex(edge.start())
                .expect("validated plane start vertex")
                .represented_point()?;
            let end = plane_model
                .vertex(edge.end())
                .expect("validated plane end vertex")
                .represented_point()?;
            let support = Surface::plane(start.clone(), end - start, plane_normal.clone())?;
            let mut duplicate = false;
            for prior in &support_planes {
                if matches!(
                    prior.intersect_surface(&support)?,
                    SurfaceSurfaceIntersection::Coincident
                ) {
                    duplicate = true;
                    break;
                }
            }
            if duplicate {
                continue;
            }
            support_planes.push(support.clone());

            let intersection = contained_surface.intersect_surface(&support)?;
            let candidates = match intersection {
                SurfaceSurfaceIntersection::None
                | SurfaceSurfaceIntersection::Point(_)
                | SurfaceSurfaceIntersection::Points(_) => Vec::new(),
                SurfaceSurfaceIntersection::Curve(curve) => vec![*curve],
                SurfaceSurfaceIntersection::Curves(curves) => curves,
                SurfaceSurfaceIntersection::Components(components)
                    if components.curves().is_empty() =>
                {
                    components.surface_curves().to_vec()
                }
                SurfaceSurfaceIntersection::Coincident
                | SurfaceSurfaceIntersection::ContainedSurface(_)
                | SurfaceSurfaceIntersection::Line(_)
                | SurfaceSurfaceIntersection::Lines(_)
                | SurfaceSurfaceIntersection::Ray(_)
                | SurfaceSurfaceIntersection::Rays(_)
                | SurfaceSurfaceIntersection::Circle(_)
                | SurfaceSurfaceIntersection::Circles(_)
                | SurfaceSurfaceIntersection::Ellipse(_)
                | SurfaceSurfaceIntersection::Components(_) => return Ok(None),
            };
            for candidate in candidates {
                if !push_contained_face_curve_fragments(
                    contained_model,
                    contained_face,
                    candidate,
                    true,
                    &mut traces,
                )? {
                    return Ok(None);
                }
            }
        }
        if let Some(parameter_plane) = &affine_parameter_plane
            && let Some(closed) = concatenate_closed_contained_spline_trace(
                &traces[wire_trace_start..],
                parameter_plane,
            )?
        {
            traces.truncate(wire_trace_start);
            traces.push(closed);
        }
    }
    Ok(Some(traces))
}

/// Attempt one closed trace in a certified affine tensor chart. Search remaining
/// spline pieces for a unique endpoint continuation in either direction, requiring
/// quadratic work in the piece count in the worst case. Elevate native rational spans
/// to a common degree, concatenate on unit intervals and lift back to space. Both
/// selectors refer to this chart. Unsupported, open or ambiguous chains return
/// `None`. Propagate predicate and construction failures.
fn concatenate_closed_contained_spline_trace(
    traces: &[SurfaceIntersectionCurve],
    parameter_plane: &Surface,
) -> Result<Option<SurfaceIntersectionCurve>, BooleanError> {
    if traces.len() < 2
        || traces.iter().any(|trace| {
            !matches!(
                trace.curve().kind(),
                crate::Curve3Kind::RationalBezier | crate::Curve3Kind::Nurbs
            )
        })
    {
        return Ok(None);
    }
    let mut remaining = traces[1..].to_vec();
    let mut ordered = vec![traces[0].clone()];
    while !remaining.is_empty() {
        let end = ordered
            .last()
            .expect("ordered trace chain is nonempty")
            .curve()
            .end()?;
        let mut matches = Vec::new();
        for (index, candidate) in remaining.iter().enumerate() {
            if points_exactly_equal(&end, &candidate.curve().start()?)? {
                matches.push((index, false));
            } else if points_exactly_equal(&end, &candidate.curve().end()?)? {
                matches.push((index, true));
            }
        }
        let [(index, reverse)] = matches.as_slice() else {
            return Ok(None);
        };
        let candidate = remaining.remove(*index);
        ordered.push(if *reverse {
            candidate.reversed()?
        } else {
            candidate
        });
    }
    if !points_exactly_equal(
        &ordered.last().expect("at least two traces").curve().end()?,
        &ordered[0].curve().start()?,
    )? {
        return Ok(None);
    }
    let mut spans = Vec::<RationalBezier2>::new();
    for trace in &ordered {
        let pcurve = trace.first_pcurve().materialize()?;
        if !matches!(
            pcurve.curve().family(),
            hypercurve::CurveFamily2::RationalBezier | hypercurve::CurveFamily2::Nurbs
        ) {
            return Ok(None);
        }
        for fragment in pcurve
            .curve()
            .native_bezier_fragments()
            .map_err(GeometryError::from)?
        {
            let rational = match fragment.curve() {
                CurveGeometry2::QuadraticBezier(curve) => RationalBezier2::try_new(
                    curve.control_points().into_iter().cloned().collect(),
                    vec![Real::one(); 3],
                )
                .map_err(GeometryError::from)?,
                CurveGeometry2::CubicBezier(curve) => RationalBezier2::try_new(
                    curve.control_points().into_iter().cloned().collect(),
                    vec![Real::one(); 4],
                )
                .map_err(GeometryError::from)?,
                CurveGeometry2::RationalQuadraticBezier(curve) => RationalBezier2::try_new(
                    curve.control_points().into_iter().cloned().collect(),
                    curve.weights().into_iter().cloned().collect(),
                )
                .map_err(GeometryError::from)?,
                CurveGeometry2::RationalBezier(curve) => curve,
                _ => return Ok(None),
            };
            spans.push(rational);
        }
    }
    let Some(degree) = spans.iter().map(RationalBezier2::degree).max() else {
        return Ok(None);
    };
    let pcurves = spans
        .iter()
        .map(|span| {
            span.elevated_to_degree(degree)
                .map(Curve2::from)
                .map_err(GeometryError::from)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let boundaries = (0..=pcurves.len())
        .map(|index| Real::from(u64::try_from(index).expect("trace count fits u64")))
        .collect::<Vec<_>>();
    let pcurve =
        crate::geometry::concatenate_rational_bezier_spans_as_nurbs(&pcurves, &boundaries)?;
    let origin = parameter_plane
        .plane_origin()
        .expect("affine parameter certificate is a plane");
    let (u, v) = parameter_plane
        .plane_directions()
        .expect("affine parameter certificate is a plane");
    let Some(spatial) = crate::geometry::lift_curve_from_plane_frame(&pcurve, origin, u, v)? else {
        return Ok(None);
    };
    Ok(Some(
        SurfaceIntersectionCurve::from_certified_exact_pcurves(spatial, pcurve.clone(), pcurve)?,
    ))
}

/// Append intervals inside the contained face with its pcurve and endpoint contacts
/// in both slots. Skip boundary and exterior midpoints. In line mode skip a boundary
/// refusal during interval extraction and require a canonical spatial line for
/// retained intervals. Other uncertainty is an error. On false the caller must
/// discard the accumulation, including any earlier intervals.
fn push_contained_face_curve_fragments(
    contained_model: &ArenaModel,
    contained_face: FaceId,
    candidate: SurfaceIntersectionCurve,
    require_line_image: bool,
    traces: &mut Vec<SurfaceIntersectionCurve>,
) -> Result<bool, BooleanError> {
    let intervals = match retained_curve_face_intervals(
        contained_model,
        contained_face,
        candidate.first_pcurve(),
        candidate.curve(),
        None,
    )? {
        Classification::Decided(Some(intervals)) => intervals,
        Classification::Decided(None) => return Ok(false),
        Classification::Uncertain(UncertaintyReason::Boundary) if require_line_image => {
            return Ok(true);
        }
        Classification::Uncertain(reason) => {
            return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
        }
    };
    for interval in intervals {
        let fragment = candidate
            .trimmed_interval(&interval.start, &interval.end)?
            .with_boundary_contacts(
                SurfaceIntersectionOperand::First,
                interval.start_contacts,
                interval.end_contacts,
            );
        let midpoint = ((fragment.curve().domain().represented_start()?
            + fragment.curve().domain().represented_end()?)
            / Real::from(2))
        .map_err(GeometryError::Numeric)?;
        let parameter = fragment.first_pcurve().point_at(&midpoint.into())?;
        match contained_model.classify_surface_parameter_on_face(contained_face, &parameter)? {
            Classification::Decided(ContourPointLocation::Inside) => {}
            Classification::Decided(
                ContourPointLocation::Boundary | ContourPointLocation::Outside,
            ) => continue,
            Classification::Uncertain(reason) => {
                return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
            }
        }
        if require_line_image && fragment.curve().canonical_line()?.is_none() {
            return Ok(false);
        }
        // Both graph operand selectors address the same contained face here.
        // Preserve its native tensor pcurve in both slots so caller operand
        // order cannot change topology.
        let pcurve = fragment.first_pcurve().clone();
        let start_contacts = fragment
            .start_boundary_contacts(SurfaceIntersectionOperand::First)
            .to_vec();
        let end_contacts = fragment
            .end_boundary_contacts(SurfaceIntersectionOperand::First)
            .to_vec();
        traces.push(
            SurfaceIntersectionCurve::new(fragment.curve().clone(), pcurve.clone(), pcurve)
                .with_boundary_contacts(
                    SurfaceIntersectionOperand::First,
                    start_contacts.clone(),
                    end_contacts.clone(),
                )
                .with_boundary_contacts(
                    SurfaceIntersectionOperand::Second,
                    start_contacts,
                    end_contacts,
                ),
        );
    }
    Ok(true)
}

/// Lift endpoints of a certified straight Bézier image through the plane frame.
/// Return `None` for unsupported families and absent or undecided fits. Propagate
/// evaluation or line construction errors.
fn lift_planar_line_image(
    surface: &Surface,
    curve: &CurveGeometry2,
) -> Result<Option<Curve3>, GeometryError> {
    let relation = match curve {
        CurveGeometry2::QuadraticBezier(curve) => {
            crate::error::classified(curve.fit_exact_line_image())?
        }
        CurveGeometry2::CubicBezier(curve) => {
            crate::error::classified(curve.fit_exact_line_image())?
        }
        CurveGeometry2::RationalQuadraticBezier(curve) => {
            crate::error::classified(curve.fit_exact_line_image())?
        }
        CurveGeometry2::RationalBezier(curve) => {
            crate::error::classified(curve.fit_exact_line_image())?
        }
        _ => return Ok(None),
    };
    let Classification::Decided(BezierLineImageFitRelation::Fit(fit)) = relation else {
        return Ok(None);
    };
    let lift = |point: &hypercurve::Point2| {
        surface.evaluate_real(&crate::Point2::new(point.x().clone(), point.y().clone()))
    };
    Ok(Some(Curve3::line(
        lift(fit.line().start())?,
        lift(fit.line().end())?,
    )?))
}

/// Encode zero, one or several retained isolated points without inventing a curve
/// component.
fn point_contacts_trim(mut points: Vec<Point3>) -> FacePairTrim {
    match points.len() {
        0 => FacePairTrim::NoContact,
        1 => FacePairTrim::PointContact(points.pop().expect("one retained point contact")),
        _ => FacePairTrim::Components {
            point_contacts: points,
            surface_curve_fragments: Vec::new(),
        },
    }
}

/// Clip each explicit point and each charted curve of a mixed carrier. Uncharted
/// spatial curves prevent this reduction. Preserve an unavailable or unresolved
/// component instead of publishing a partial collection. A curve can touch a trim at
/// isolated points even if it supplies no positive interval.
fn trim_intersection_components(
    first_model: &ArenaModel,
    first_face: FaceId,
    second_model: &ArenaModel,
    second_face: FaceId,
    components: &crate::SurfaceIntersectionComponents,
) -> Result<FacePairTrim, GeometryError> {
    if !components.curves().is_empty() {
        return Ok(FacePairTrim::NotAvailable);
    }

    let mut point_contacts = Vec::new();
    for point in components.points() {
        match trim_point_contact(first_model, first_face, second_model, second_face, point)? {
            FacePairTrim::PointContact(point) => point_contacts.push(point),
            FacePairTrim::NoContact => {}
            FacePairTrim::Unresolved(reason) => return Ok(FacePairTrim::Unresolved(reason)),
            FacePairTrim::NotAvailable => return Ok(FacePairTrim::NotAvailable),
            _ => return Ok(FacePairTrim::NotAvailable),
        }
    }

    let mut surface_curve_fragments = Vec::new();
    let mut possible_point_contact = false;
    for curve in components.surface_curves() {
        match trim_retained_surface_curve(
            first_model,
            first_face,
            second_model,
            second_face,
            curve,
        )? {
            FacePairTrim::SurfaceCurveFragments(fragments) => {
                surface_curve_fragments.extend(fragments);
            }
            FacePairTrim::NoCurveInterior => possible_point_contact = true,
            FacePairTrim::NoContact => {}
            FacePairTrim::Unresolved(reason) => return Ok(FacePairTrim::Unresolved(reason)),
            FacePairTrim::NotAvailable => return Ok(FacePairTrim::NotAvailable),
            _ => return Ok(FacePairTrim::NotAvailable),
        }
    }

    Ok(
        match (
            point_contacts.is_empty(),
            surface_curve_fragments.is_empty(),
        ) {
            (false, false) => FacePairTrim::Components {
                point_contacts,
                surface_curve_fragments,
            },
            (false, true) if point_contacts.len() == 1 => {
                FacePairTrim::PointContact(point_contacts.pop().expect("one point contact"))
            }
            (false, true) => FacePairTrim::Components {
                point_contacts,
                surface_curve_fragments,
            },
            (true, false) => FacePairTrim::SurfaceCurveFragments(surface_curve_fragments),
            (true, true) if possible_point_contact => FacePairTrim::NoCurveInterior,
            (true, true) => FacePairTrim::NoContact,
        },
    )
}

/// Try every relevant periodic lift on the first face and then on the second.
/// Accumulate all positive spans. An unresolved or unavailable clip prevents a
/// complete curve answer. No surviving span still allows isolated contact.
fn trim_retained_surface_curve(
    first_model: &ArenaModel,
    first_face: FaceId,
    second_model: &ArenaModel,
    second_face: FaceId,
    intersection: &SurfaceIntersectionCurve,
) -> Result<FacePairTrim, GeometryError> {
    let mut fragments = Vec::new();
    for first in periodic_face_trace_lifts(
        first_model,
        first_face,
        intersection,
        SurfaceIntersectionOperand::First,
    )? {
        for both in periodic_face_trace_lifts(
            second_model,
            second_face,
            &first,
            SurfaceIntersectionOperand::Second,
        )? {
            match trim_surface_curve_in_authored_charts(
                first_model,
                first_face,
                second_model,
                second_face,
                &both,
            )? {
                FacePairTrim::SurfaceCurveFragments(parts) => fragments.extend(parts),
                FacePairTrim::NoCurveInterior | FacePairTrim::NoContact => {}
                other => return Ok(other),
            }
        }
    }
    Ok(if fragments.is_empty() {
        FacePairTrim::NoCurveInterior
    } else {
        FacePairTrim::SurfaceCurveFragments(fragments)
    })
}

/// Clip each pcurve in its authored chart and intersect the two interval lists in the
/// shared spatial parameter. Keep only positive lengths, attach contacts at matching
/// ends and merge adjacent pieces. The pair scan can take quadratic work before
/// sorting. Preserve unavailable or uncertain clipping and propagate comparison
/// errors.
fn trim_surface_curve_in_authored_charts(
    first_model: &ArenaModel,
    first_face: FaceId,
    second_model: &ArenaModel,
    second_face: FaceId,
    intersection: &SurfaceIntersectionCurve,
) -> Result<FacePairTrim, GeometryError> {
    let first = match retained_curve_face_intervals(
        first_model,
        first_face,
        intersection.first_pcurve(),
        intersection.curve(),
        Some(face_surface(second_model, second_face)),
    )? {
        Classification::Decided(intervals) => intervals,
        Classification::Uncertain(reason) => return Ok(FacePairTrim::Unresolved(reason)),
    };
    let second = match retained_curve_face_intervals(
        second_model,
        second_face,
        intersection.second_pcurve(),
        intersection.curve(),
        Some(face_surface(first_model, first_face)),
    )? {
        Classification::Decided(intervals) => intervals,
        Classification::Uncertain(reason) => return Ok(FacePairTrim::Unresolved(reason)),
    };
    let (Some(first), Some(second)) = (first, second) else {
        return Ok(FacePairTrim::NotAvailable);
    };
    let mut common = Vec::new();
    for first_interval in &first {
        for second_interval in &second {
            let start = if first_interval.start.compare(&second_interval.start)? == Ordering::Less {
                second_interval.start.clone()
            } else {
                first_interval.start.clone()
            };
            let end = if first_interval.end.compare(&second_interval.end)? == Ordering::Greater {
                second_interval.end.clone()
            } else {
                first_interval.end.clone()
            };
            if start.compare(&end)? == Ordering::Less {
                common.push(CommonRetainedParameterInterval {
                    first_start_contacts: contacts_at_interval_start(first_interval, &start)?,
                    first_end_contacts: contacts_at_interval_end(first_interval, &end)?,
                    second_start_contacts: contacts_at_interval_start(second_interval, &start)?,
                    second_end_contacts: contacts_at_interval_end(second_interval, &end)?,
                    start,
                    end,
                });
            }
        }
    }
    let fragments = coalesce_common_parameter_intervals(common)?
        .into_iter()
        .map(
            |interval| -> Result<SurfaceIntersectionCurve, GeometryError> {
                Ok(intersection
                    .trimmed_interval(&interval.start, &interval.end)?
                    .with_boundary_contacts(
                        SurfaceIntersectionOperand::First,
                        interval.first_start_contacts,
                        interval.first_end_contacts,
                    )
                    .with_boundary_contacts(
                        SurfaceIntersectionOperand::Second,
                        interval.second_start_contacts,
                        interval.second_end_contacts,
                    ))
            },
        )
        .collect::<Result<Vec<_>, _>>()?;
    Ok(if fragments.is_empty() {
        FacePairTrim::NoCurveInterior
    } else {
        FacePairTrim::SurfaceCurveFragments(fragments)
    })
}

/// Positive span on the spatial trace after clipping by one face. Keep selected
/// parameter identities when scalar endpoints are unavailable.
#[derive(Clone, Debug)]
struct FaceRetainedParameterInterval {
    /// Lower spatial parameter.
    start: crate::Parameter,
    /// Upper spatial parameter.
    end: crate::Parameter,
    /// Boundary preimages at the lower end.
    start_contacts: Vec<SurfaceIntersectionBoundaryContact>,
    /// Boundary preimages at the upper end.
    end_contacts: Vec<SurfaceIntersectionBoundaryContact>,
}

/// Positive overlap of two face clips in spatial parameter order. Endpoint evidence
/// stays separate for the two face revisions.
#[derive(Clone, Debug)]
struct CommonRetainedParameterInterval {
    /// Lower common parameter.
    start: crate::Parameter,
    /// Upper common parameter.
    end: crate::Parameter,
    /// First face incidence at the lower end.
    first_start_contacts: Vec<SurfaceIntersectionBoundaryContact>,
    /// First face incidence at the upper end.
    first_end_contacts: Vec<SurfaceIntersectionBoundaryContact>,
    /// Second face incidence at the lower end.
    second_start_contacts: Vec<SurfaceIntersectionBoundaryContact>,
    /// Second face incidence at the upper end.
    second_end_contacts: Vec<SurfaceIntersectionBoundaryContact>,
}

/// Spatial parameter spans surviving a single face trim. An empty list excludes
/// positive length only.
type ExactParameterIntervals = Vec<FaceRetainedParameterInterval>;

/// A boundaryless face accepts the entire spatial domain. Otherwise clip each
/// available carrier against the closed face region, including coincident boundary
/// ranges. Convert endpoints back to the spatial chart, reversing their contacts with
/// their order. Use a polynomial abscissa only after proving equality to the selected
/// parameter. Return `None` for unavailable charts, uncertainty for blocked clipping
/// or missing selected contacts, and errors for failed inversions.
fn retained_curve_face_intervals(
    model: &ArenaModel,
    face: FaceId,
    pcurve: &crate::SurfaceIntersectionPcurve,
    spatial_curve: &Curve3,
    canonical_surface: Option<&Surface>,
) -> Result<Classification<Option<ExactParameterIntervals>>, GeometryError> {
    let spatial_domain = spatial_curve.domain();
    if face_is_boundaryless(model, face) {
        return Ok(Classification::Decided(Some(vec![
            FaceRetainedParameterInterval {
                start: spatial_domain.start().clone(),
                end: spatial_domain.end().clone(),
                start_contacts: Vec::new(),
                end_contacts: Vec::new(),
            },
        ])));
    }
    let Some(carriers) = pcurve.clipping_carriers()? else {
        return Ok(Classification::Decided(None));
    };
    let region = planar_face_region(model, face)?;
    let mut intervals = Vec::new();
    for carrier in carriers {
        let defining = carrier
            .curve()
            .polynomial_branch()
            .filter(|branch| {
                branch.image_transform().is_none() && branch.rational_maps().is_empty()
            })
            .map(|branch| branch.topology().geometric_equation());
        let mapped = carrier.curve().polynomial_branch();
        let trimmed = match carrier.curve().trim_inside_region_with_parameters(&region) {
            Ok(fragments) => fragments,
            Err(ExactCurveError::Blocked(blocker)) => {
                return Ok(Classification::Uncertain(blocker.reason()));
            }
            Err(error) => return Err(GeometryError::from(error)),
        };
        for fragment in trimmed {
            let represented = match fragment.represented_parameter_range() {
                Some(range) => Some(range),
                // A native polynomial branch's parameter is its abscissa: a
                // selected end is certified from the branch's defining
                // polynomial and proved equal to the selected parameter.
                None => match defining {
                    Some(defining) => {
                        let range = fragment.parameter_range().map_err(GeometryError::from)?;
                        let mut ends = Vec::with_capacity(2);
                        for parameter in [range.start(), range.end()] {
                            let point = carrier
                                .curve()
                                .point_at(parameter)
                                .map_err(GeometryError::from)?;
                            let Some(certified) =
                                crate::geometry::certified_scalar_point(&point, defining)?
                            else {
                                break;
                            };
                            let abscissa = certified.x().clone();
                            if crate::Parameter::from_curve(parameter)?
                                .compare(&crate::Parameter::from_real(abscissa.clone()))?
                                != Ordering::Equal
                            {
                                break;
                            }
                            ends.push(abscissa);
                        }
                        match ends.as_slice() {
                            [start, end] => Some((start.clone(), end.clone())),
                            _ => None,
                        }
                    }
                    None => None,
                },
            };
            let (pcurve_start, pcurve_end) = if let Some((start, end)) = represented {
                (
                    crate::Parameter::from_real(start),
                    crate::Parameter::from_real(end),
                )
            } else {
                let range = fragment.parameter_range()?;
                (
                    crate::Parameter::from_curve(range.start())?,
                    crate::Parameter::from_curve(range.end())?,
                )
            };
            // Hypercurve's closed-set trim proves the complete retained
            // interval, including positive-length boundary overlaps. A trace
            // already on this face's boundary can still partition the other
            // operand; discarding it here would remove the closing cap.
            let Some(mut start_contacts) = model_boundary_contacts(
                model,
                face,
                fragment.start_boundary_contacts(),
                canonical_surface,
                defining,
                mapped,
            )?
            else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            let Some(mut end_contacts) = model_boundary_contacts(
                model,
                face,
                fragment.end_boundary_contacts(),
                canonical_surface,
                defining,
                mapped,
            )?
            else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            let mut start = retained_spatial_parameter(
                &carrier,
                &pcurve_start,
                &start_contacts,
                spatial_curve,
            )?;
            let mut end =
                retained_spatial_parameter(&carrier, &pcurve_end, &end_contacts, spatial_curve)?;
            if start.compare(&end)? == Ordering::Greater {
                std::mem::swap(&mut start, &mut end);
                std::mem::swap(&mut start_contacts, &mut end_contacts);
            }
            if start.compare(&end)? == Ordering::Less {
                intervals.push(FaceRetainedParameterInterval {
                    start,
                    end,
                    start_contacts,
                    end_contacts,
                });
            }
        }
    }
    Ok(Classification::Decided(Some(
        coalesce_face_parameter_intervals(intervals)?,
    )))
}

/// Map a pcurve parameter into the spatial domain. For an interior angular contact
/// prefer a unique lift from a proven identical parameterization. Keep the endpoint
/// correspondence at a seam. Propagate unrepresentable lifts and failed inversions.
fn retained_spatial_parameter(
    carrier: &crate::MaterializedSurfacePcurve,
    parameter: &crate::Parameter,
    contacts: &[SurfaceIntersectionBoundaryContact],
    spatial_curve: &Curve3,
) -> Result<crate::Parameter, GeometryError> {
    if matches!(
        carrier.correspondence(),
        crate::SurfacePcurveCorrespondence::AngularSweep { .. }
    ) && matches!(
        spatial_curve.kind(),
        crate::Curve3Kind::CircleArc | crate::Curve3Kind::EllipseArc
    ) {
        let domain = carrier.curve().parameter_domain();
        let (start, end) = domain
            .scalar_endpoints()
            .ok_or(GeometryError::UnsupportedPcurveContour)?;
        // Keep the two parameter identities at the seam. Interior contacts on
        // the same complete native parameterization already carry their exact
        // spatial preimage; recovering it from independently expanded curve
        // coordinates discards that evidence and can needlessly fail.
        if parameter.compare(&start.clone().into())? != Ordering::Equal
            && parameter.compare(&end.clone().into())? != Ordering::Equal
        {
            for contact in contacts {
                if contact
                    .curve()
                    .has_certified_same_parameterization(spatial_curve)
                {
                    let lifts = crate::geometry::angular_parameter_lifts(
                        contact
                            .parameter()
                            .try_real()
                            .ok_or(GeometryError::UnrepresentableParameter)?,
                        &spatial_curve.domain().represented_domain()?,
                    )?;
                    if let [lift] = lifts.as_slice() {
                        return Ok(lift.clone().into());
                    }
                }
            }
        }
    }
    carrier.spatial_parameter_at(&parameter.curve_parameter())
}

/// Recover source edge uses from the contact point in the face chart. Prepared planar
/// indices can change during region normalization. Search every relevant wire for
/// exact preimages, keeping both uses at subdivisions. Retain a selected point if no
/// scalar view is certified. Return `None` for missing contact points and an error
/// for unmatched incidence or failed mapping.
fn model_boundary_contacts(
    model: &ArenaModel,
    face_id: FaceId,
    contacts: &[CurveRegionBoundaryContact2],
    canonical_surface: Option<&Surface>,
    defining: Option<&hypersolve::BivariatePolynomial>,
    mapped: Option<&hypercurve::PolynomialCurveBranch2>,
) -> Result<Option<Vec<SurfaceIntersectionBoundaryContact>>, GeometryError> {
    let face = model.face(face_id).expect("validated trim face");
    let mut translated = Vec::with_capacity(contacts.len());
    for contact in contacts {
        let Some(selected) = contact.point() else {
            return Ok(None);
        };
        let canonical_coordinate = |coordinate: &Real| {
            coordinate
                .exact_rational_normal_form()
                .map(Real::new)
                .unwrap_or_else(|| coordinate.clone())
        };
        // A useful native view is retained when it can be proved. Otherwise
        // carry the complete selected UV point; materialization is optional.
        let represented = if let Some(point) = selected.coordinates() {
            Some(point.clone())
        } else {
            match (defining, mapped) {
                (Some(defining), _) => crate::geometry::certified_scalar_point(selected, defining)?,
                (None, Some(branch)) => crate::geometry::certified_branch_point(selected, branch)?,
                (None, None) => None,
            }
        };
        let pcurve_point: hypercurve::CurvePoint2 = match represented {
            Some(point) => hypercurve::Point2::new(
                canonical_coordinate(point.x()),
                canonical_coordinate(point.y()),
            )
            .into(),
            None => selected.clone(),
        };
        let surface = model
            .surface(face.surface())
            .expect("validated trim face surface");
        let spatial_point = surface.point_at(&pcurve_point)?;
        let spatial_point = match spatial_point.try_coordinates() {
            Some(point) => Point3::new(
                canonical_coordinate(&point.x),
                canonical_coordinate(&point.y),
                canonical_coordinate(&point.z),
            )
            .into(),
            None => spatial_point,
        };
        // Native region preparation may reverse, subdivide, coalesce or
        // reorder authored boundaries. Its fragment/contour indices identify
        // that prepared region, never the original BREP edge-use arena.
        // Recover every incident source use from exact native preimages;
        // this also preserves both sides of an authored subdivision vertex.
        let outer = face.outer();
        let wires = match contact.kind() {
            CurveRegionBoundaryKind2::Material => outer.as_slice(),
            CurveRegionBoundaryKind2::Hole => face.inner(),
        };
        let before = translated.len();
        for wire_id in wires {
            let wire = model.wire(*wire_id).expect("validated boundary wire");
            for &edge_use_id in wire.edge_uses() {
                let edge_use = model.edge_use(edge_use_id).expect("validated boundary use");
                let pcurve = model
                    .pcurve(edge_use.pcurve())
                    .expect("validated boundary pcurve");
                for parameter in pcurve.parameters_at_point(&pcurve_point)? {
                    let observed_parameter = model
                        .edge_parameter_at(edge_use_id, &parameter)
                        .map_err(|error| match error {
                            QueryError::Geometry(error) => error,
                            QueryError::InvalidReference { .. } => {
                                GeometryError::UnsupportedIntersection
                            }
                        })?;
                    let edge = model
                        .edge(edge_use.edge())
                        .expect("validated boundary edge");
                    let curve = model
                        .curve(edge.curve())
                        .expect("validated boundary curve")
                        .clone();
                    let affine_parameter = edge_use
                        .parameter_correspondence()
                        .affine_coefficients()
                        // Preserve the planar cut's authored UV contact. Other
                        // surface families retain their canonical preimages;
                        // extending this choice requires independent replay.
                        .filter(|_| {
                            canonical_surface
                                .is_some_and(|surface| surface.kind() == crate::SurfaceKind::Plane)
                        })
                        .map(|_| observed_parameter.clone());
                    let edge_parameter = match (canonical_surface, observed_parameter.try_real()) {
                        (Some(surface), Some(value)) => {
                            canonical_surface_edge_parameter(surface, &curve, value)?
                                .map(crate::Parameter::from_real)
                                .unwrap_or(observed_parameter)
                        }
                        // The original boundary inverse and edge correspondence
                        // already identify this contact. Both pcurve images of
                        // the intersection carry the canonical-surface proof.
                        _ => observed_parameter,
                    };
                    translated.push(SurfaceIntersectionBoundaryContact::new(
                        curve,
                        edge_parameter,
                        affine_parameter,
                        pcurve_point.clone(),
                        spatial_point.clone(),
                    ));
                }
            }
        }
        if translated.len() == before {
            return Err(GeometryError::UnsupportedIntersection);
        }
    }
    Ok(Some(translated))
}

/// Choose a canonical parameter for a contact already proved by the boundary
/// correspondence. A complete represented point list allows midpoint comparisons
/// between sorted roots to identify that contact. This requires the incidence
/// precondition. For selected roots require an equality proof, propagating an
/// unresolved comparison if none succeeds. Return `None` when the support supplies no
/// usable point list.
fn canonical_surface_edge_parameter(
    surface: &Surface,
    curve: &Curve3,
    observed: &Real,
) -> Result<Option<Real>, GeometryError> {
    let intersection = match surface.intersect_curve(curve) {
        Ok(intersection) => intersection,
        Err(GeometryError::UnsupportedIntersection) => return Ok(None),
        Err(error) => return Err(error),
    };
    let crate::CurveSurfaceIntersection::Points(points) = intersection else {
        return Ok(None);
    };
    if points.is_empty() {
        return Ok(None);
    }
    if points
        .iter()
        .any(|point| point.parameter.try_real().is_none())
    {
        // The boundary mapper already supplied an exact represented value.
        // Reuse it only after equality with a retained contact is proved; the
        // absence of a stored scalar view is not proof that this view is wrong.
        let observed_parameter = crate::Parameter::from_real(observed.clone());
        let mut unresolved = None;
        for point in &points {
            match point.parameter.compare(&observed_parameter) {
                Ok(Ordering::Equal) => return Ok(Some(observed.clone())),
                Ok(_) => {}
                Err(error) => {
                    unresolved.get_or_insert(error);
                }
            }
        }
        return Err(unresolved.unwrap_or(GeometryError::UnrepresentableParameter));
    }
    let mut parameters = Vec::with_capacity(points.len());
    for point in points {
        let parameter = point
            .parameter
            .try_real()
            .cloned()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        let mut insertion = parameters.len();
        while insertion > 0
            && exact_order(&parameter, &parameters[insertion - 1])? == Ordering::Less
        {
            insertion -= 1;
        }
        parameters.insert(insertion, parameter);
    }
    if parameters.len() == 1 {
        return Ok(parameters.pop());
    }
    for index in 0..parameters.len() - 1 {
        let midpoint = ((&parameters[index] + &parameters[index + 1]) / Real::from(2))
            .map_err(GeometryError::Numeric)?;
        if exact_order(observed, &midpoint)? == Ordering::Less {
            return Ok(Some(parameters[index].clone()));
        }
    }
    Ok(parameters.pop())
}

/// Check conversion from a selected plane contact to an independently supplied scalar
/// view.
#[cfg(test)]
mod retained_plane_contact_tests {
    use super::*;

    /// Match the selected root of (2t²−1)(t²+1) and reject a different scalar.
    #[test]
    fn canonical_plane_contact_can_reuse_a_proven_represented_parameter() {
        let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
        // (2t^2-1)(t^2+1) has the sole unit root sqrt(1/2). The
        // boundary's existing Real view is usable only after exact comparison.
        let curve = Curve3::rational_bezier(
            [q(-1, 1), q(-1, 1), q(-5, 6), q(-1, 2), q(2, 1)]
                .into_iter()
                .zip(0..5)
                .map(|(z, x)| crate::Point3::new(x.into(), 0.into(), z))
                .collect(),
            vec![Real::one(); 5],
        )
        .unwrap();
        let plane = Surface::plane(
            crate::Point3::origin(),
            crate::Vector3::x(),
            crate::Vector3::y(),
        )
        .unwrap();
        let crate::CurveSurfaceIntersection::Points(points) =
            plane.intersect_curve(&curve).unwrap()
        else {
            panic!("one selected root");
        };
        assert_eq!(points.len(), 1);
        assert!(points[0].parameter.try_real().is_none());
        let observed = q(1, 2).sqrt().unwrap();
        let parameter = canonical_surface_edge_parameter(&plane, &curve, &observed)
            .unwrap()
            .unwrap();
        assert_eq!(exact_order(&parameter, &observed).unwrap(), Ordering::Equal);
        assert_eq!(
            canonical_surface_edge_parameter(&plane, &curve, &Real::zero()).unwrap_err(),
            GeometryError::UnrepresentableParameter
        );
    }
}

/// Copy starting edge incidence only if clipping retained the same lower parameter.
/// Propagate undecided endpoint equality.
fn contacts_at_interval_start(
    interval: &FaceRetainedParameterInterval,
    parameter: &crate::Parameter,
) -> Result<Vec<SurfaceIntersectionBoundaryContact>, GeometryError> {
    Ok(if parameter.compare(&interval.start)? == Ordering::Equal {
        interval.start_contacts.clone()
    } else {
        Vec::new()
    })
}

/// Copy ending edge incidence only if clipping retained the same upper parameter.
/// Propagate undecided endpoint equality.
fn contacts_at_interval_end(
    interval: &FaceRetainedParameterInterval,
    parameter: &crate::Parameter,
) -> Result<Vec<SurfaceIntersectionBoundaryContact>, GeometryError> {
    Ok(if parameter.compare(&interval.end)? == Ordering::Equal {
        interval.end_contacts.clone()
    } else {
        Vec::new()
    })
}

/// Result of restricting a spatial line to one face before intersecting the two
/// operand domains.
#[derive(Clone, Debug)]
enum SupportedLineFaceTrim {
    /// This face imposes no finite parameter restriction.
    Unbounded,
    /// Finite positive spans, possibly none.
    Intervals(
        /// Increasing endpoint pairs on the spatial line.
        Vec<(Real, Real)>,
    ),
    /// No usable parameter line or represented clipping range.
    Unsupported,
}

/// Intersect both face clips with each ray minimum. Remap each positive segment and
/// both pcurves to a common line domain. Preserve unavailable and unresolved
/// clipping. Zero length alone cannot exclude point contacts.
fn trim_supported_surface_rays(
    first_model: &ArenaModel,
    first_face: FaceId,
    second_model: &ArenaModel,
    second_face: FaceId,
    rays: &[SurfaceIntersectionRay],
) -> Result<FacePairTrim, GeometryError> {
    let mut fragments = Vec::new();
    for ray in rays {
        let line = SurfaceIntersectionLine {
            point: ray.point.clone(),
            direction: ray.direction.clone(),
        };
        let first = match ray_face_trim_intervals(
            first_model,
            first_face,
            ray,
            SurfaceIntersectionOperand::First,
        )? {
            Classification::Decided(trim) => trim,
            Classification::Uncertain(reason) => return Ok(FacePairTrim::Unresolved(reason)),
        };
        let second = match ray_face_trim_intervals(
            second_model,
            second_face,
            ray,
            SurfaceIntersectionOperand::Second,
        )? {
            Classification::Decided(trim) => trim,
            Classification::Uncertain(reason) => return Ok(FacePairTrim::Unresolved(reason)),
        };
        let intervals = match common_line_trim_intervals(&first, &second)? {
            Some(intervals) => intervals,
            None => return Ok(FacePairTrim::NotAvailable),
        };
        for (start, end) in intervals {
            let start = exact_max(&start, &ray.minimum)?;
            if exact_order(&start, &end)? != Ordering::Less {
                continue;
            }
            let first_pcurve =
                retained_ray_pcurve(ray, SurfaceIntersectionOperand::First, &start, &end)?;
            let second_pcurve =
                retained_ray_pcurve(ray, SurfaceIntersectionOperand::Second, &start, &end)?;
            fragments.push(SurfaceIntersectionCurve::from_certified_exact_pcurves(
                Curve3::line(
                    line.point.clone() + line.direction.clone() * &start,
                    line.point.clone() + line.direction.clone() * &end,
                )?,
                first_pcurve,
                second_pcurve,
            )?);
        }
    }
    Ok(if fragments.is_empty() {
        FacePairTrim::NoCurveInterior
    } else {
        FacePairTrim::SurfaceCurveFragments(fragments)
    })
}

/// Evaluate one ray chart at the supplied spatial parameters and connect the images
/// by a directed segment. Reject invalid or collapsed parameter images.
fn retained_ray_pcurve(
    ray: &SurfaceIntersectionRay,
    operand: SurfaceIntersectionOperand,
    start: &Real,
    end: &Real,
) -> Result<Curve2, GeometryError> {
    let pcurve = ray.pcurve(operand);
    let start = pcurve.point_at(start);
    let end = pcurve.point_at(end);
    Ok(Curve2::from(LineSeg2::try_new(
        hypercurve::Point2::new(start.x, start.y),
        hypercurve::Point2::new(end.x, end.y),
    )?))
}

/// Bound a plane–cylinder generator with the planar trim and clip its two charts
/// through the periodic trace path. Other lines use common positive intervals and
/// need one usable parameter line on each surface. Distinguish absent charts and
/// unresolved trims from no positive overlap.
fn trim_supported_surface_lines(
    first_model: &ArenaModel,
    first_face: FaceId,
    second_model: &ArenaModel,
    second_face: FaceId,
    lines: &[SurfaceIntersectionLine],
) -> Result<FacePairTrim, GeometryError> {
    let first_surface = face_surface(first_model, first_face);
    let second_surface = face_surface(second_model, second_face);
    let planar_bound = match (first_surface.kind(), second_surface.kind()) {
        (crate::SurfaceKind::Plane, crate::SurfaceKind::Cylinder) => {
            Some((first_model, first_face))
        }
        (crate::SurfaceKind::Cylinder, crate::SurfaceKind::Plane) => {
            Some((second_model, second_face))
        }
        _ => None,
    };
    if let Some((plane_model, plane_face)) = planar_bound {
        let mut fragments = Vec::new();
        for line in lines {
            // Every contact lies in this finite planar-face span. Retain both
            // exact charts before clipping so periodic lifts and boundary
            // endpoint witnesses use the same path as other surface curves.
            let (start, end) = match spanning_segment_on_planar_face(
                plane_model,
                plane_face,
                &line.point,
                &line.direction,
            )? {
                Classification::Decided(Some(span)) => span,
                Classification::Decided(None) => continue,
                Classification::Uncertain(reason) => return Ok(FacePairTrim::Unresolved(reason)),
            };
            let Some(trace) = SurfaceIntersectionCurve::on_plane_cylinder_line(
                Curve3::line(start, end)?,
                first_surface,
                second_surface,
            )?
            else {
                return Ok(FacePairTrim::NotAvailable);
            };
            match trim_retained_surface_curve(
                first_model,
                first_face,
                second_model,
                second_face,
                &trace,
            )? {
                FacePairTrim::SurfaceCurveFragments(parts) => fragments.extend(parts),
                FacePairTrim::NoContact | FacePairTrim::NoCurveInterior => {}
                other => return Ok(other),
            }
        }
        return Ok(if fragments.is_empty() {
            FacePairTrim::NoCurveInterior
        } else {
            FacePairTrim::SurfaceCurveFragments(fragments)
        });
    }
    let mut fragments = Vec::new();
    for line in lines {
        let first = match line_face_trim_intervals(first_model, first_face, line)? {
            Classification::Decided(trim) => trim,
            Classification::Uncertain(reason) => return Ok(FacePairTrim::Unresolved(reason)),
        };
        let second = match line_face_trim_intervals(second_model, second_face, line)? {
            Classification::Decided(trim) => trim,
            Classification::Uncertain(reason) => return Ok(FacePairTrim::Unresolved(reason)),
        };
        let intervals = match common_line_trim_intervals(&first, &second)? {
            Some(intervals) => intervals,
            None => return Ok(FacePairTrim::NotAvailable),
        };
        for (start, end) in intervals {
            if exact_order(&start, &end)? != Ordering::Less {
                continue;
            }
            let Some(first_pcurve) = retained_line_pcurve(first_surface, line, &start, &end)?
            else {
                return Ok(FacePairTrim::NotAvailable);
            };
            let Some(second_pcurve) = retained_line_pcurve(second_surface, line, &start, &end)?
            else {
                return Ok(FacePairTrim::NotAvailable);
            };
            fragments.push(SurfaceIntersectionCurve::from_certified_exact_pcurves(
                Curve3::line(
                    line.point.clone() + line.direction.clone() * &start,
                    line.point.clone() + line.direction.clone() * &end,
                )?,
                first_pcurve,
                second_pcurve,
            )?);
        }
    }
    Ok(if fragments.is_empty() {
        FacePairTrim::NoCurveInterior
    } else {
        FacePairTrim::SurfaceCurveFragments(fragments)
    })
}

/// Create a directed segment in the surface chart for a spatial parameter interval.
/// Return `None` if the chart does not supply exactly one parameter line. Propagate
/// degenerate endpoints and mapping failures.
fn retained_line_pcurve(
    surface: &Surface,
    line: &SurfaceIntersectionLine,
    start: &Real,
    end: &Real,
) -> Result<Option<Curve2>, GeometryError> {
    let Some(parameter_lines) = surface_parameter_lines(surface, line)? else {
        return Ok(None);
    };
    let [parameter_line] = parameter_lines.as_slice() else {
        return Ok(None);
    };
    Ok(Some(Curve2::from(LineSeg2::try_new(
        point_on_parameter_line(&parameter_line.0, &parameter_line.1, start),
        point_on_parameter_line(&parameter_line.0, &parameter_line.1, end),
    )?)))
}

/// Intersect finite parameter intervals pairwise, retaining positive lengths and
/// removing exact duplicate pairs. A single unrestricted side leaves the other clip
/// unchanged. Two unrestricted sides or any unsupported side give no finite
/// representation.
fn common_line_trim_intervals(
    first: &SupportedLineFaceTrim,
    second: &SupportedLineFaceTrim,
) -> Result<Option<Vec<(Real, Real)>>, GeometryError> {
    let intervals = match (first, second) {
        (SupportedLineFaceTrim::Unsupported, _) | (_, SupportedLineFaceTrim::Unsupported) => {
            return Ok(None);
        }
        (SupportedLineFaceTrim::Unbounded, SupportedLineFaceTrim::Unbounded) => {
            return Ok(None);
        }
        (SupportedLineFaceTrim::Unbounded, SupportedLineFaceTrim::Intervals(intervals))
        | (SupportedLineFaceTrim::Intervals(intervals), SupportedLineFaceTrim::Unbounded) => {
            intervals.clone()
        }
        (SupportedLineFaceTrim::Intervals(first), SupportedLineFaceTrim::Intervals(second)) => {
            let mut common = Vec::new();
            for (first_start, first_end) in first {
                for (second_start, second_end) in second {
                    let start = exact_max(first_start, second_start)?;
                    let end = exact_min(first_end, second_end)?;
                    if exact_order(&start, &end)? == Ordering::Less {
                        push_unique_line_interval(&mut common, start, end)?;
                    }
                }
            }
            common
        }
    };
    Ok(Some(intervals))
}

/// Allow an unrestricted line on a boundaryless face. Otherwise derive the parameter
/// lines and clip them, distinguishing an unsupported chart from an uncertain trim.
fn line_face_trim_intervals(
    model: &ArenaModel,
    face: FaceId,
    line: &SurfaceIntersectionLine,
) -> Result<Classification<SupportedLineFaceTrim>, GeometryError> {
    if face_is_boundaryless(model, face) {
        return Ok(Classification::Decided(SupportedLineFaceTrim::Unbounded));
    }
    let surface = face_surface(model, face);
    let Some(parameter_lines) = surface_parameter_lines(surface, line)? else {
        return Ok(Classification::Decided(SupportedLineFaceTrim::Unsupported));
    };
    parameter_lines_face_trim_intervals(model, face, parameter_lines)
}

/// Clip the supporting parameter line of one ray on one operand. The caller imposes
/// the ray minimum after intersecting both face clips.
fn ray_face_trim_intervals(
    model: &ArenaModel,
    face: FaceId,
    ray: &SurfaceIntersectionRay,
    operand: SurfaceIntersectionOperand,
) -> Result<Classification<SupportedLineFaceTrim>, GeometryError> {
    let pcurve = ray.pcurve(operand);
    parameter_lines_face_trim_intervals(
        model,
        face,
        vec![(
            hypercurve::Point2::new(pcurve.origin().x.clone(), pcurve.origin().y.clone()),
            hypercurve::Point2::new(
                pcurve.direction().0[0].clone(),
                pcurve.direction().0[1].clone(),
            ),
        )],
    )
}

/// Span the trim bounds on each UV line, clip against the closed region and map
/// represented ends back into spatial line parameters. Keep distinct positive
/// intervals. Expose selected-only ranges as unsupported and blocked clipping as
/// uncertain.
fn parameter_lines_face_trim_intervals(
    model: &ArenaModel,
    face: FaceId,
    parameter_lines: Vec<(hypercurve::Point2, hypercurve::Point2)>,
) -> Result<Classification<SupportedLineFaceTrim>, GeometryError> {
    if face_is_boundaryless(model, face) {
        return Ok(Classification::Decided(SupportedLineFaceTrim::Unbounded));
    }
    let region = planar_face_region(model, face)?;
    let bounds = hypersolve::decided!(crate::error::classified_present(region.bounds())?, Ok);
    let mut intervals = Vec::new();
    for (origin, direction) in parameter_lines {
        let Some((span_start, span_end)) =
            spanning_parameter_line_interval(&origin, &direction, &bounds)?
        else {
            continue;
        };
        let start = point_on_parameter_line(&origin, &direction, &span_start);
        let end = point_on_parameter_line(&origin, &direction, &span_end);
        let source_line = LineSeg2::try_new(start, end)?;
        let source = CurvePath2::try_new(vec![source_line.clone().into()])?;
        let trimmed = match source.trim_inside_region(&region) {
            Ok(paths) => paths,
            Err(ExactCurveError::Blocked(blocker)) => {
                return Ok(Classification::Uncertain(blocker.reason()));
            }
            Err(error) => return Err(GeometryError::from(error)),
        };
        for retained_path in trimmed {
            for fragment in retained_path.fragments() {
                let Some((start_parameter, end_parameter)) =
                    fragment.trim_fragment().represented_parameter_range()
                else {
                    return Ok(Classification::Decided(SupportedLineFaceTrim::Unsupported));
                };
                let start_point = source_line.point_at(start_parameter);
                let end_point = source_line.point_at(end_parameter);
                let mut start = parameter_on_parameter_line(&origin, &direction, &start_point)?;
                let mut end = parameter_on_parameter_line(&origin, &direction, &end_point)?;
                if exact_order(&start, &end)? == Ordering::Greater {
                    std::mem::swap(&mut start, &mut end);
                }
                if exact_order(&start, &end)? == Ordering::Less {
                    push_unique_line_interval(&mut intervals, start, end)?;
                }
            }
        }
    }
    Ok(Classification::Decided(SupportedLineFaceTrim::Intervals(
        intervals,
    )))
}

/// Project a known incident line into a plane chart, or verify the direction of an
/// extrusion generator and invert its base point on the profile. The latter requires
/// represented profile parameters and a line origin on the profile. Missing discrete
/// preimages decline the mapping. Mixed inverse loci and failed decisions are errors.
fn surface_parameter_lines(
    surface: &Surface,
    line: &SurfaceIntersectionLine,
) -> Result<Option<Vec<(hypercurve::Point2, hypercurve::Point2)>>, GeometryError> {
    if surface.kind() == crate::SurfaceKind::Plane {
        let origin = project_to_plane(surface, &line.point)?;
        let end = project_to_plane(surface, &(line.point.clone() + line.direction.clone()))?;
        return Ok(Some(vec![(
            origin.clone(),
            hypercurve::Point2::new(end.x() - origin.x(), end.y() - origin.y()),
        )]));
    }
    let Some((profile, extrusion_direction)) = surface.extrusion_profile_and_direction() else {
        return Ok(None);
    };
    let direction_squared = extrusion_direction.norm_squared();
    let factor = (line.direction.dot(extrusion_direction) / &direction_squared)
        .map_err(GeometryError::Numeric)?;
    let replay = extrusion_direction.clone() * &factor;
    for (actual, expected) in line.direction.0.iter().zip(replay.0.iter()) {
        if exact_order(actual, expected)? != Ordering::Equal {
            return Ok(None);
        }
    }
    let parameters = match profile.parameters_of(&line.point)? {
        CurveParameterLocation::None | CurveParameterLocation::EntireDomain => return Ok(None),
        CurveParameterLocation::Components(_) => {
            return Err(GeometryError::UnsupportedIntersection);
        }
        CurveParameterLocation::Parameters(parameters) => parameters,
    };
    Ok(Some(
        parameters
            .into_iter()
            .map(|parameter| {
                let parameter = parameter
                    .try_real()
                    .cloned()
                    .ok_or(GeometryError::UnrepresentableParameter)?;
                Ok((
                    hypercurve::Point2::new(parameter, Real::zero()),
                    hypercurve::Point2::new(Real::zero(), factor.clone()),
                ))
            })
            .collect::<Result<_, GeometryError>>()?,
    ))
}

/// Enclose every possible box contact by the extreme parameters of the box sides
/// along nonconstant coordinates. This can overestimate the actual clip. No varying
/// coordinate or no positive span yields `None`. Propagate ordering and division
/// errors.
fn spanning_parameter_line_interval(
    origin: &hypercurve::Point2,
    direction: &hypercurve::Point2,
    bounds: &Aabb2,
) -> Result<Option<(Real, Real)>, GeometryError> {
    let mut minimum: Option<Real> = None;
    let mut maximum: Option<Real> = None;
    for (coordinate, delta, lower, upper) in [
        (origin.x(), direction.x(), bounds.min_x(), bounds.max_x()),
        (origin.y(), direction.y(), bounds.min_y(), bounds.max_y()),
    ] {
        if exact_order(delta, &Real::zero())? == Ordering::Equal {
            continue;
        }
        for bound in [lower, upper] {
            let parameter = ((bound - coordinate) / delta).map_err(GeometryError::Numeric)?;
            minimum = Some(match minimum {
                Some(current) => exact_min(&parameter, &current)?,
                None => parameter.clone(),
            });
            maximum = Some(match maximum {
                Some(current) => exact_max(&parameter, &current)?,
                None => parameter,
            });
        }
    }
    let (Some(minimum), Some(maximum)) = (minimum, maximum) else {
        return Ok(None);
    };
    Ok((exact_order(&minimum, &maximum)? == Ordering::Less).then_some((minimum, maximum)))
}

/// Evaluate the affine parameter line at the supplied spatial line parameter without
/// clipping it.
fn point_on_parameter_line(
    origin: &hypercurve::Point2,
    direction: &hypercurve::Point2,
    parameter: &Real,
) -> hypercurve::Point2 {
    hypercurve::Point2::new(
        origin.x() + direction.x() * parameter,
        origin.y() + direction.y() * parameter,
    )
}

/// Invert a known point on an affine parameter line using the first nonzero direction
/// coordinate. Reject a zero direction and propagate unresolved signs or failed
/// division.
fn parameter_on_parameter_line(
    origin: &hypercurve::Point2,
    direction: &hypercurve::Point2,
    point: &hypercurve::Point2,
) -> Result<Real, GeometryError> {
    if exact_order(direction.x(), &Real::zero())? != Ordering::Equal {
        return ((point.x() - origin.x()) / direction.x()).map_err(GeometryError::Numeric);
    }
    if exact_order(direction.y(), &Real::zero())? != Ordering::Equal {
        return ((point.y() - origin.y()) / direction.y()).map_err(GeometryError::Numeric);
    }
    Err(GeometryError::DegenerateLine)
}

/// Insertion-sort by lower parameter, then unite touching or overlapping spans.
/// Accumulate contacts at equal exterior ends. Interior junctions disappear. Sorting
/// can take quadratic comparisons, each of which can fail.
fn coalesce_face_parameter_intervals(
    intervals: Vec<FaceRetainedParameterInterval>,
) -> Result<Vec<FaceRetainedParameterInterval>, GeometryError> {
    let mut ordered: Vec<FaceRetainedParameterInterval> = Vec::with_capacity(intervals.len());
    for interval in intervals {
        let mut insertion = ordered.len();
        while insertion > 0
            && interval.start.compare(&ordered[insertion - 1].start)? == Ordering::Less
        {
            insertion -= 1;
        }
        ordered.insert(insertion, interval);
    }
    let mut coalesced: Vec<FaceRetainedParameterInterval> = Vec::with_capacity(ordered.len());
    for interval in ordered {
        let Some(previous) = coalesced.last_mut() else {
            coalesced.push(interval);
            continue;
        };
        let start_order = interval.start.compare(&previous.end)?;
        if start_order == Ordering::Greater {
            coalesced.push(interval);
            continue;
        }
        if interval.start.compare(&previous.start)? == Ordering::Equal {
            previous
                .start_contacts
                .extend(interval.start_contacts.clone());
        }
        match interval.end.compare(&previous.end)? {
            Ordering::Greater => {
                previous.end = interval.end;
                previous.end_contacts = interval.end_contacts;
            }
            Ordering::Equal => previous.end_contacts.extend(interval.end_contacts),
            Ordering::Less => {}
        }
    }
    Ok(coalesced)
}

/// Unite touching or overlapping two-face spans after insertion sorting. Preserve
/// independent contacts from both operands at each surviving end. Sorting is
/// quadratic in the worst case. An unresolved order aborts the union.
fn coalesce_common_parameter_intervals(
    intervals: Vec<CommonRetainedParameterInterval>,
) -> Result<Vec<CommonRetainedParameterInterval>, GeometryError> {
    let mut ordered: Vec<CommonRetainedParameterInterval> = Vec::with_capacity(intervals.len());
    for interval in intervals {
        let mut insertion = ordered.len();
        while insertion > 0
            && interval.start.compare(&ordered[insertion - 1].start)? == Ordering::Less
        {
            insertion -= 1;
        }
        ordered.insert(insertion, interval);
    }
    let mut coalesced: Vec<CommonRetainedParameterInterval> = Vec::with_capacity(ordered.len());
    for interval in ordered {
        let Some(previous) = coalesced.last_mut() else {
            coalesced.push(interval);
            continue;
        };
        if interval.start.compare(&previous.end)? == Ordering::Greater {
            coalesced.push(interval);
            continue;
        }
        if interval.start.compare(&previous.start)? == Ordering::Equal {
            previous
                .first_start_contacts
                .extend(interval.first_start_contacts.clone());
            previous
                .second_start_contacts
                .extend(interval.second_start_contacts.clone());
        }
        match interval.end.compare(&previous.end)? {
            Ordering::Greater => {
                previous.end = interval.end;
                previous.first_end_contacts = interval.first_end_contacts;
                previous.second_end_contacts = interval.second_end_contacts;
            }
            Ordering::Equal => {
                previous
                    .first_end_contacts
                    .extend(interval.first_end_contacts);
                previous
                    .second_end_contacts
                    .extend(interval.second_end_contacts);
            }
            Ordering::Less => {}
        }
    }
    Ok(coalesced)
}

/// Append an ordered positive interval unless an equal endpoint pair is already
/// present. Preserve partially overlapping intervals and propagate undecided
/// comparisons.
fn push_unique_line_interval(
    intervals: &mut Vec<(Real, Real)>,
    start: Real,
    end: Real,
) -> Result<(), GeometryError> {
    for (existing_start, existing_end) in intervals.iter() {
        if exact_order(existing_start, &start)? == Ordering::Equal
            && exact_order(existing_end, &end)? == Ordering::Equal
        {
            return Ok(());
        }
    }
    intervals.push((start, end));
    Ok(())
}

/// Recover a geometry failure or the last face-witness blocker. Missing reasons and
/// other Boolean failures become unsupported planar classification here.
fn boolean_witness_geometry_error(error: BooleanError) -> GeometryError {
    match error {
        BooleanError::Geometry(error) => error,
        BooleanError::FaceInteriorWitnessUnavailable { reason, .. } => {
            GeometryError::PlanarClassificationUnresolved(
                reason.unwrap_or(UncertaintyReason::Unsupported),
            )
        }
        _ => GeometryError::PlanarClassificationUnresolved(UncertaintyReason::Unsupported),
    }
}

/// Transfer source boundaries onto a coincident target in operand order. Clip finite
/// curved edges with target contacts. Extend straight edges to line supports and keep
/// interior pieces with both ends on the boundary. Delegate nonplanes to shared chart
/// transfer. Distinguish unavailable traces from uncertain classification and an
/// empty split list.
fn coplanar_boundary_split_traces(
    source_model: &ArenaModel,
    source_face: FaceId,
    target_model: &ArenaModel,
    target_face: FaceId,
    target_operand: SurfaceIntersectionOperand,
) -> Result<Classification<Option<Vec<SurfaceIntersectionCurve>>>, GeometryError> {
    let target_surface = face_surface(target_model, target_face);
    let source_surface = face_surface(source_model, source_face);
    if source_surface.kind() != crate::SurfaceKind::Plane
        || target_surface.kind() != crate::SurfaceKind::Plane
    {
        return coincident::common_parameter_boundary_traces(
            source_model,
            source_face,
            target_model,
            target_face,
            target_operand,
        );
    }
    let retain = |curve| match target_operand {
        SurfaceIntersectionOperand::First => {
            SurfaceIntersectionCurve::on_coincident_planes(curve, target_surface, source_surface)
        }
        SurfaceIntersectionOperand::Second => {
            SurfaceIntersectionCurve::on_coincident_planes(curve, source_surface, target_surface)
        }
    };
    let target_region = planar_face_region(target_model, target_face)?;
    let source_face = source_model
        .face(source_face)
        .expect("validated coincident source face");
    let mut traces = Vec::new();
    for wire_id in source_face
        .outer()
        .into_iter()
        .chain(source_face.inner().iter().copied())
    {
        let wire = source_model
            .wire(wire_id)
            .expect("validated coincident source wire");
        for edge_use_id in wire.edge_uses() {
            let edge_use = source_model
                .edge_use(*edge_use_id)
                .expect("validated coincident source use");
            let edge = source_model
                .edge(edge_use.edge())
                .expect("validated coincident source edge");
            let source_curve = source_model
                .curve(edge.curve())
                .expect("validated coincident source curve");
            // Curved boundary edges (circular, spline or generated) are
            // retained on the coincident planes and kept where they lie in
            // the target face.
            if source_curve.kind() != crate::Curve3Kind::Line {
                let curve = source_curve.subcurve(
                    edge.domain()
                        .start()
                        .try_real()
                        .ok_or(GeometryError::UnsupportedIntersection)?,
                    edge.domain()
                        .end()
                        .try_real()
                        .ok_or(GeometryError::UnsupportedIntersection)?,
                )?;
                let retained = retain(curve)?;
                match retained_curve_face_intervals(
                    target_model,
                    target_face,
                    retained.pcurve(target_operand),
                    retained.curve(),
                    None,
                )? {
                    Classification::Decided(Some(intervals)) => {
                        for interval in intervals {
                            traces.push(
                                retained
                                    .trimmed_interval(&interval.start, &interval.end)?
                                    .with_boundary_contacts(
                                        target_operand,
                                        interval.start_contacts,
                                        interval.end_contacts,
                                    ),
                            );
                        }
                    }
                    Classification::Decided(None) => return Ok(Classification::Decided(None)),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                continue;
            }
            if source_curve.kind() != crate::Curve3Kind::Line {
                return Ok(Classification::Decided(None));
            }
            let start = source_model
                .vertex(edge.start())
                .expect("validated coincident source vertex")
                .represented_point()?;
            let end = source_model
                .vertex(edge.end())
                .expect("validated coincident source vertex")
                .represented_point()?;
            let direction = end - start;
            let Some((span_start, span_end)) = (hypersolve::decided!(
                spanning_segment_on_planar_face(target_model, target_face, start, &direction,)?,
                Ok
            )) else {
                continue;
            };
            let fragments = hypersolve::decided!(
                trim_segment_to_planar_face(target_model, target_face, &span_start, &span_end,)?,
                Ok
            );
            for fragment in fragments {
                let start = fragment.evaluate_real(fragment.domain().represented_start()?)?;
                let end = fragment.evaluate_real(fragment.domain().represented_end()?)?;
                let middle_parameter = ((fragment.domain().represented_start()?
                    + fragment.domain().represented_end()?)
                    / Real::from(2))
                .map_err(GeometryError::Numeric)?;
                let middle = fragment.evaluate_real(&middle_parameter)?;
                let classify = |point: &Point3| {
                    let parameter = project_to_plane(target_surface, point)?;
                    crate::error::classified(
                        target_region.classify_point(&parameter.clone().into()),
                    )
                    .map_err(GeometryError::from)
                };
                let start_location = classify(&start)?;
                let middle_location = classify(&middle)?;
                let end_location = classify(&end)?;
                for location in [&start_location, &middle_location, &end_location] {
                    if let Classification::Uncertain(reason) = location {
                        return Ok(Classification::Uncertain(*reason));
                    }
                }
                match middle_location {
                    Classification::Decided(RegionPointLocation::Inside) => {
                        if matches!(
                            (start_location, end_location),
                            (
                                Classification::Decided(RegionPointLocation::Boundary),
                                Classification::Decided(RegionPointLocation::Boundary)
                            )
                        ) {
                            traces.push(retain(fragment)?);
                        } else {
                            return Ok(Classification::Decided(None));
                        }
                    }
                    Classification::Decided(
                        RegionPointLocation::Boundary | RegionPointLocation::Outside,
                    ) => {}
                    Classification::Uncertain(_) => unreachable!("handled above"),
                }
            }
        }
    }
    Ok(Classification::Decided(Some(traces)))
}

/// Check a known carrier point against both closed trims. For a normal
/// plane section, recover a selected axis point by incidence and check
/// every profile visit until a retained longitude exists. Other cases
/// require coordinates on the supplied point. Missing inverse support
/// gives unavailable. When both classifications are available, one proved miss
/// suffices even if the other is uncertain. Retain a point only on two affirmative
/// decisions.
fn trim_point_contact(
    first_model: &ArenaModel,
    first_face: FaceId,
    second_model: &ArenaModel,
    second_face: FaceId,
    contact: &crate::GeometricPoint3,
) -> Result<FacePairTrim, GeometryError> {
    for (model, face, other, opposite) in [
        (first_model, first_face, second_model, second_face),
        (second_model, second_face, first_model, first_face),
    ] {
        if let Some((point, profile)) = face_surface(model, face)
            .revolution_section_point(face_surface(other, opposite), contact)?
        {
            if !revolution::axis_in_trim(model, face, profile, contact, &point)? {
                return Ok(FacePairTrim::NoContact);
            }
            return Ok(
                match point_in_supported_face_trim(other, opposite, &point)? {
                    Some(Classification::Decided(true)) => FacePairTrim::PointContact(point),
                    Some(Classification::Decided(false)) => FacePairTrim::NoContact,
                    Some(Classification::Uncertain(reason)) => FacePairTrim::Unresolved(reason),
                    None => FacePairTrim::NotAvailable,
                },
            );
        }
    }
    let point = contact
        .try_coordinates()
        .ok_or(GeometryError::UnsupportedSelectedEvaluation)?;
    let Some(first) = point_in_supported_face_trim(first_model, first_face, point)? else {
        return Ok(FacePairTrim::NotAvailable);
    };
    let Some(second) = point_in_supported_face_trim(second_model, second_face, point)? else {
        return Ok(FacePairTrim::NotAvailable);
    };
    match (first, second) {
        (Classification::Decided(true), Classification::Decided(true)) => {
            Ok(FacePairTrim::PointContact(point.clone()))
        }
        (Classification::Decided(false), _) | (_, Classification::Decided(false)) => {
            Ok(FacePairTrim::NoContact)
        }
        (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
            Ok(FacePairTrim::Unresolved(reason))
        }
    }
}

/// Test trim membership assuming carrier incidence. A boundaryless face accepts the
/// point directly. Replay supported inverses before testing a full latitude
/// interval, the whole collapsed longitude fiber at a pole or apex, or the
/// discrete lifts of a regular chart point. Unavailable inverses return
/// `None`. Evaluation and strict predicate failures propagate.
fn point_in_supported_face_trim(
    model: &ArenaModel,
    face: FaceId,
    point: &Point3,
) -> Result<Option<Classification<bool>>, GeometryError> {
    if face_is_boundaryless(model, face) {
        return Ok(Some(Classification::Decided(true)));
    }
    let surface = face_surface(model, face);
    let Some(parameters) = surface_parameters_of_point(surface, point)? else {
        return Ok(None);
    };
    if let Some(parameter) = parameters.first() {
        // Sphere and cone inverses have a common second coordinate for
        // every replayed longitude, even when the whole fiber collapses.
        let v = parameter.y();
        let collapsed = match surface.kind() {
            crate::SurfaceKind::Sphere => {
                if let Some((lower, upper)) = model.spherical_latitude_range(face)? {
                    return Ok(Some(Classification::Decided(
                        exact_order(v, &lower)? != Ordering::Less
                            && exact_order(v, &upper)? != Ordering::Greater,
                    )));
                }
                let pole = (Real::pi() / Real::from(2))?;
                exact_order(&v.clone().abs(), &pole)? == Ordering::Equal
            }
            crate::SurfaceKind::Cone => exact_order(v, &Real::zero())? == Ordering::Equal,
            _ => false,
        };
        if collapsed {
            let outer = model
                .face(face)
                .expect("validated face")
                .outer()
                .expect("trimmed face");
            let path = model.build_model_wire_curve_path(outer)?;
            return Ok(Some(horizontal_fiber_meets_trim(&path, v)?));
        }
    }
    Ok(Some(parameters_in_face_trim(model, face, parameters)?))
}

/// A horizontal fiber meets a bounded closed trim exactly when it meets
/// the outer boundary. Every interior point can travel horizontally to an
/// outer crossing, and holes cannot remove that boundary. Span the full
/// chart width, retaining isolated contacts and overlaps at any longitude.
/// A blocked intersection cannot establish separation.
fn horizontal_fiber_meets_trim(
    outer: &CurvePath2,
    v: &Real,
) -> Result<Classification<bool>, GeometryError> {
    let bounds = hypersolve::decided!(crate::error::classified(outer.bounds())?, Ok);
    if exact_order(v, bounds.min_y())? == Ordering::Less
        || exact_order(v, bounds.max_y())? == Ordering::Greater
    {
        return Ok(Classification::Decided(false));
    }
    let fiber = Curve2::from(LineSeg2::try_new(
        hypercurve::Point2::new(bounds.min_x().clone(), v.clone()),
        hypercurve::Point2::new(bounds.max_x().clone(), v.clone()),
    )?);
    for curve in outer.curves() {
        let report =
            hypersolve::decided!(crate::error::classified(curve.intersect_curve(&fiber))?, Ok);
        if let Some(error) = GeometryError::from_intersection_blockers(&report) {
            return Err(error);
        }
        if !report.is_disjoint() {
            return Ok(Classification::Decided(true));
        }
    }
    Ok(Classification::Decided(false))
}

/// Check whether any supplied parameter lies inside or on the boundary. For periodic
/// charts materialize the Cartesian product of lifts meeting the region bounds.
/// Preserve the last unresolved classification if no lift succeeds. An empty
/// candidate list gives false.
fn parameters_in_face_trim(
    model: &ArenaModel,
    face: FaceId,
    parameters: Vec<hypercurve::Point2>,
) -> Result<Classification<bool>, GeometryError> {
    let surface = face_surface(model, face);
    let region = planar_face_region(model, face)?;
    let parameters = if matches!(
        surface.domain().u(),
        crate::SurfaceParameterDomain::Periodic { .. }
    ) || matches!(
        surface.domain().v(),
        crate::SurfaceParameterDomain::Periodic { .. }
    ) {
        let bounds = hypersolve::decided!(crate::error::classified_present(region.bounds())?, Ok);
        let mut lifted = Vec::new();
        for point in parameters {
            let u = periodic::periodic_offsets(
                surface.domain().u(),
                point.x(),
                point.x(),
                bounds.min_x(),
                bounds.max_x(),
            )?;
            let v = periodic::periodic_offsets(
                surface.domain().v(),
                point.y(),
                point.y(),
                bounds.min_y(),
                bounds.max_y(),
            )?;
            for u in &u {
                for v in &v {
                    lifted.push(hypercurve::Point2::new(point.x() + u, point.y() + v));
                }
            }
        }
        lifted
    } else {
        parameters
    };
    let mut unresolved = None;
    for parameter in parameters {
        match crate::error::classified(region.classify_point(&parameter.clone().into()))? {
            Classification::Decided(RegionPointLocation::Inside)
            | Classification::Decided(RegionPointLocation::Boundary) => {
                return Ok(Classification::Decided(true));
            }
            Classification::Decided(RegionPointLocation::Outside) => {}
            Classification::Uncertain(reason) => unresolved = Some(reason),
        }
    }
    Ok(match unresolved {
        Some(reason) => Classification::Uncertain(reason),
        None => Classification::Decided(false),
    })
}

/// Generate inverse candidates for planes, cylinders, spheres, cones and tori. Retain
/// only parameters whose strict forward evaluation matches the spatial point.
/// Propagate undecided equality and arithmetic failures. Other families return
/// `None`. At a pole or apex the angular convention supplies seam representatives
/// only, without enumerating a collapsed fiber.
fn surface_parameters_of_point(
    surface: &Surface,
    point: &Point3,
) -> Result<Option<Vec<hypercurve::Point2>>, GeometryError> {
    let parameters = match surface.exact_data() {
        SurfaceExactData::Plane { .. } => vec![project_to_plane(surface, point)?],
        SurfaceExactData::Cylinder {
            origin, x, y, axis, ..
        } => {
            let offset = point - &origin;
            periodic_parameters(
                AngleChart::Periodic.atan2(offset.dot(&y), offset.dot(&x))?,
                offset.dot(&axis),
            )?
        }
        SurfaceExactData::Sphere {
            center,
            x,
            y,
            axis,
            radius,
        } => {
            let offset = point - &center;
            let latitude = (offset.dot(&axis) / radius)
                .map_err(GeometryError::Numeric)?
                .asin()
                .map_err(GeometryError::Numeric)?;
            periodic_parameters(
                AngleChart::Periodic.atan2(offset.dot(&y), offset.dot(&x))?,
                latitude,
            )?
        }
        SurfaceExactData::Cone {
            apex,
            x,
            y,
            axis,
            semi_angle,
        } => {
            let offset = point - &apex;
            let parameter =
                (offset.dot(&axis) / semi_angle.cos()).map_err(GeometryError::Numeric)?;
            periodic_parameters(
                AngleChart::Periodic.atan2(offset.dot(&y), offset.dot(&x))?,
                parameter,
            )?
        }
        SurfaceExactData::Torus {
            center,
            x,
            y,
            axis,
            major_radius,
            ..
        } => {
            let offset = point - &center;
            let x_coordinate = offset.dot(&x);
            let y_coordinate = offset.dot(&y);
            let radial = (&x_coordinate * &x_coordinate + &y_coordinate * &y_coordinate)
                .sqrt()
                .map_err(GeometryError::Numeric)?;
            let longitude = AngleChart::Periodic.atan2(y_coordinate, x_coordinate)?;
            let latitude = AngleChart::Periodic.atan2(offset.dot(&axis), radial - major_radius)?;
            periodic_parameter_pairs(longitude, latitude)?
        }
        SurfaceExactData::Extrusion { .. }
        | SurfaceExactData::Revolution { .. }
        | SurfaceExactData::RationalBezier { .. }
        | SurfaceExactData::Nurbs { .. } => return Ok(None),
    };
    let mut replayed = Vec::new();
    for parameter in parameters {
        match point3_equal(
            &surface.evaluate_real(&crate::Point2::new(
                parameter.x().clone(),
                parameter.y().clone(),
            ))?,
            point,
            crate::STRICT_PREDICATES,
        ) {
            PredicateOutcome::Decided { value: true, .. } => replayed.push(parameter),
            PredicateOutcome::Decided { value: false, .. } => {}
            PredicateOutcome::Unknown { needed, stage } => {
                return Err(GeometryError::PredicateUnresolved { needed, stage });
            }
        }
    }
    Ok(Some(replayed))
}

/// Pair each seam representative of the first angle with the unchanged second
/// coordinate. Propagate strict ordering failures.
fn periodic_parameters(
    angle: Real,
    second: Real,
) -> Result<Vec<hypercurve::Point2>, GeometryError> {
    let angles = canonical_periodic_angles(angle)?;
    Ok(angles
        .into_iter()
        .map(|angle| hypercurve::Point2::new(angle, second.clone()))
        .collect())
}

/// Form all canonical longitude and latitude pairs for a torus, including both
/// endpoints of each seam. Propagate strict ordering failures.
fn periodic_parameter_pairs(
    first: Real,
    second: Real,
) -> Result<Vec<hypercurve::Point2>, GeometryError> {
    let first = canonical_periodic_angles(first)?;
    let second = canonical_periodic_angles(second)?;
    Ok(first
        .into_iter()
        .flat_map(|first| {
            second
                .iter()
                .cloned()
                .map(move |second| hypercurve::Point2::new(first.clone(), second))
        })
        .collect())
}

/// For an angle from the periodic inverse chart add one turn if negative and include
/// the upper seam at zero. Require decided comparisons. This performs only one shift.
fn canonical_periodic_angles(angle: Real) -> Result<Vec<Real>, GeometryError> {
    let angle = if exact_order(&angle, &Real::zero())? == Ordering::Less {
        angle + Real::tau()
    } else {
        angle
    };
    let mut angles = vec![angle.clone()];
    if exact_order(&angle, &Real::zero())? == Ordering::Equal {
        angles.push(Real::tau());
    }
    Ok(angles)
}

/// Check that the validated face has neither an outer wire nor any holes. Its carrier
/// can still have a bounded parameter domain.
fn face_is_boundaryless(model: &ArenaModel, face: FaceId) -> bool {
    let face = model.face(face).expect("validated graph face");
    face.outer().is_none() && face.inner().is_empty()
}

/// Enclose possible line hits using the extreme parameters at the chart box sides
/// along nonconstant coordinates. The span can extend outside the box. Reject a
/// constant projection, return no span without positive extent and preserve
/// unavailable bounds or failed arithmetic.
fn spanning_segment_on_planar_face(
    model: &ArenaModel,
    face: FaceId,
    point: &Point3,
    direction: &crate::Vector3,
) -> Result<Classification<Option<(Point3, Point3)>>, GeometryError> {
    let surface = face_surface(model, face);
    let region = planar_face_region(model, face)?;
    let bounds = hypersolve::decided!(crate::error::classified_present(region.bounds())?, Ok);
    let projected_point = project_to_plane(surface, point)?;
    let projected_direction = {
        let projected_end = project_to_plane(surface, &(point.clone() + direction.clone()))?;
        hypercurve::Point2::new(
            projected_end.x() - projected_point.x(),
            projected_end.y() - projected_point.y(),
        )
    };
    let mut minimum: Option<Real> = None;
    let mut maximum: Option<Real> = None;
    for (coordinate, delta, lower, upper) in [
        (
            projected_point.x(),
            projected_direction.x(),
            bounds.min_x(),
            bounds.max_x(),
        ),
        (
            projected_point.y(),
            projected_direction.y(),
            bounds.min_y(),
            bounds.max_y(),
        ),
    ] {
        if exact_order(delta, &Real::zero())? == Ordering::Equal {
            continue;
        }
        for bound in [lower, upper] {
            let parameter = ((bound - coordinate) / delta).map_err(GeometryError::Numeric)?;
            let replaces_minimum = match &minimum {
                Some(current) => exact_order(&parameter, current)? == Ordering::Less,
                None => true,
            };
            if replaces_minimum {
                minimum = Some(parameter.clone());
            }
            let replaces_maximum = match &maximum {
                Some(current) => exact_order(&parameter, current)? == Ordering::Greater,
                None => true,
            };
            if replaces_maximum {
                maximum = Some(parameter);
            }
        }
    }
    let (Some(minimum), Some(maximum)) = (minimum, maximum) else {
        return Err(GeometryError::DegenerateLine);
    };
    if exact_order(&minimum, &maximum)? != Ordering::Less {
        return Ok(Classification::Decided(None));
    }
    Ok(Classification::Decided(Some((
        point.clone() + direction.clone() * minimum,
        point.clone() + direction.clone() * maximum,
    ))))
}

/// Project a coplanar segment, order scalar boundary contacts including ends of
/// straight overlaps, then lift intervals with interior midpoints. Exclude isolated
/// points and boundary runs. For nonnative paths reject blocked, overlapping curved
/// or nonscalar cuts so the caller can try retained charts. Propagate undecided
/// intersections and membership.
fn trim_segment_to_planar_face(
    model: &ArenaModel,
    face: FaceId,
    start: &Point3,
    end: &Point3,
) -> Result<Classification<Vec<Curve3>>, GeometryError> {
    let surface = face_surface(model, face);
    let region = planar_face_region(model, face)?;
    let start = project_to_plane(surface, start)?;
    let end = project_to_plane(surface, end)?;
    let source = LineSeg2::try_new(start, end)?;
    let mut cuts = vec![Real::zero(), Real::one()];
    let contours = match model.face_contours(face) {
        Ok(contours) => contours,
        Err(GeometryError::UnsupportedPcurveContour) => {
            // Generated or spline boundary edges: cut the line at its exact
            // contacts with each boundary curve. Cuts must be scalar line
            // parameters, since the trimmed pieces are native lines.
            let line = Curve2::from(source.clone());
            for path in model.face_curve_paths(face)? {
                for curve in path.curves() {
                    // A straight boundary edge cuts like a native contour
                    // line, including at the ends of an overlap.
                    if let Some(CurveGeometry2::Line(segment)) = curve.geometry() {
                        match source.intersect_line(segment)? {
                            LineLineIntersection::None => {}
                            LineLineIntersection::Point { a_param, .. } => {
                                insert_sorted_parameter(&mut cuts, a_param)?;
                            }
                            LineLineIntersection::Overlap { a_range, .. } => {
                                insert_sorted_parameter(&mut cuts, a_range.start().clone())?;
                                insert_sorted_parameter(&mut cuts, a_range.end().clone())?;
                            }
                            LineLineIntersection::Uncertain { reason } => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                        continue;
                    }
                    let crossing = line.intersect_curve(curve)?;
                    // An overlap with a curved boundary edge is not mapped.
                    if !crossing.blockers().is_empty()
                        || !crossing.parameter_components().is_empty()
                        || !crossing.overlaps().is_empty()
                    {
                        return Err(GeometryError::UnsupportedPcurveContour);
                    }
                    for contact in crossing.contacts() {
                        let parameter = contact.first().parameter()?;
                        let Some(value) = parameter.scalar().cloned() else {
                            return Err(GeometryError::UnsupportedPcurveContour);
                        };
                        insert_sorted_parameter(&mut cuts, value)?;
                    }
                }
            }
            &[][..]
        }
        Err(error) => return Err(error),
    };
    for segment in contours.iter().flat_map(|contour| contour.segments()) {
        match segment {
            Segment2::Line(line) => match source.intersect_line(line)? {
                LineLineIntersection::None => {}
                LineLineIntersection::Point { a_param, .. } => {
                    insert_sorted_parameter(&mut cuts, a_param)?;
                }
                LineLineIntersection::Overlap { a_range, .. } => {
                    insert_sorted_parameter(&mut cuts, a_range.start().clone())?;
                    insert_sorted_parameter(&mut cuts, a_range.end().clone())?;
                }
                LineLineIntersection::Uncertain { reason } => {
                    return Ok(Classification::Uncertain(reason));
                }
            },
            Segment2::Arc(arc) => match source.intersect_arc(arc)? {
                LineArcIntersection::None => {}
                LineArcIntersection::Point(point) => {
                    insert_sorted_parameter(&mut cuts, point.line_param)?;
                }
                LineArcIntersection::TwoPoints { first, second } => {
                    insert_sorted_parameter(&mut cuts, first.line_param)?;
                    insert_sorted_parameter(&mut cuts, second.line_param)?;
                }
                LineArcIntersection::Uncertain { reason } => {
                    return Ok(Classification::Uncertain(reason));
                }
            },
        }
    }
    let mut curves = Vec::new();
    for interval in cuts.windows(2) {
        if exact_order(&interval[0], &interval[1])? != Ordering::Less {
            continue;
        }
        let midpoint =
            ((&interval[0] + &interval[1]) / Real::from(2)).map_err(GeometryError::Numeric)?;
        match crate::error::classified(region.classify_point(&source.point_at(midpoint).into()))? {
            Classification::Decided(RegionPointLocation::Inside) => {
                let start = source.point_at(interval[0].clone());
                let end = source.point_at(interval[1].clone());
                let start = surface
                    .evaluate_real(&crate::Point2::new(start.x().clone(), start.y().clone()))?;
                let end =
                    surface.evaluate_real(&crate::Point2::new(end.x().clone(), end.y().clone()))?;
                curves.push(Curve3::line(start, end)?);
            }
            Classification::Decided(
                RegionPointLocation::Outside | RegionPointLocation::Boundary,
            ) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(Classification::Decided(curves))
}

/// Insert a represented parameter in increasing order. Keep the existing
/// representative on equality and leave the vector intact if ordering fails.
fn insert_sorted_parameter(
    parameters: &mut Vec<Real>,
    parameter: Real,
) -> Result<(), GeometryError> {
    for (index, current) in parameters.iter().enumerate() {
        match exact_order(&parameter, current)? {
            Ordering::Less => {
                parameters.insert(index, parameter);
                return Ok(());
            }
            Ordering::Equal => return Ok(()),
            Ordering::Greater => {}
        }
    }
    parameters.push(parameter);
    Ok(())
}

/// Build the filled region in the face chart, preserving the outer loop and holes.
/// Prefer native contours. For unsupported contour families use exact boundary paths
/// and their opposing nonzero windings. Propagate other extraction and admission
/// errors.
fn planar_face_region(model: &ArenaModel, face: FaceId) -> Result<CurveRegion2, GeometryError> {
    let contours = match model.face_contours(face) {
        Ok(contours) => contours,
        // Boundaries with generated or spline edges have no line/arc contour:
        // their exact curve paths fill the same region (outer and holes have
        // opposite windings, so the non-zero rule selects the material).
        Err(GeometryError::UnsupportedPcurveContour) => {
            return Ok(CurveRegion2::try_from_boundary_paths(
                &model.face_curve_paths(face)?,
                hypercurve::FillRule::NonZero,
            )?);
        }
        Err(error) => return Err(error),
    };
    Ok(CurveRegion2::try_from_native_contours(
        vec![contours[0].clone()],
        contours[1..].to_vec(),
    )?)
}

/// One material component of a native planar result, grouped by Hypercurve loop
/// ownership for solid reconstruction.
struct NativeContourProfile {
    /// Directed material boundary.
    material: Contour2,
    /// Hole boundaries owned by that material loop.
    holes: Vec<Contour2>,
}

/// Reconstruct native contour order from loop roles, then group boundaries by
/// material component. Preserve undecided classification. Inconsistent loop indices
/// or contour counts are an unsupported contour error.
fn native_contour_profiles(
    region: &CurveRegion2,
) -> Result<Classification<Vec<NativeContourProfile>>, GeometryError> {
    let roles = hypersolve::decided!(
        crate::error::classified(region.loop_roles()).map_err(GeometryError::from)?,
        Ok
    );
    let native = hypersolve::decided!(
        crate::error::classified_present(region.native_contours_fast_path())
            .map_err(GeometryError::from)?,
        Ok
    );
    let mut material_index = 0;
    let mut hole_index = 0;
    let mut contours_by_loop = Vec::with_capacity(roles.len());
    for role in roles {
        let contour = match role {
            CurveRegionLoopRole::Material => {
                let contour = native.material_contours().get(material_index);
                material_index += 1;
                contour
            }
            CurveRegionLoopRole::Hole => {
                let contour = native.hole_contours().get(hole_index);
                hole_index += 1;
                contour
            }
        }
        .ok_or(GeometryError::UnsupportedPcurveContour)?;
        contours_by_loop.push(contour);
    }
    if material_index != native.material_contours().len()
        || hole_index != native.hole_contours().len()
    {
        return Err(GeometryError::UnsupportedPcurveContour);
    }
    let profiles = hypersolve::decided!(
        crate::error::classified(region.boundary_profiles()).map_err(GeometryError::from)?,
        Ok
    );
    profiles
        .into_iter()
        .map(|profile| {
            let material = contours_by_loop
                .get(profile.material_loop_index())
                .ok_or(GeometryError::UnsupportedPcurveContour)?;
            let holes = profile
                .hole_loop_indices()
                .iter()
                .map(|index| {
                    contours_by_loop
                        .get(*index)
                        .map(|contour| (*contour).clone())
                        .ok_or(GeometryError::UnsupportedPcurveContour)
                })
                .collect::<Result<Vec<_>, _>>()?;
            Ok(NativeContourProfile {
                material: (*material).clone(),
                holes,
            })
        })
        .collect::<Result<Vec<_>, _>>()
        .map(Classification::Decided)
}

/// Solve the two-by-two Gram system of a validated plane frame for the orthogonal
/// projection of a represented point. Propagate division failures. Callers needing
/// incidence must establish it separately.
fn project_to_plane(
    surface: &Surface,
    point: &Point3,
) -> Result<hypercurve::Point2, GeometryError> {
    let origin = surface
        .plane_origin()
        .expect("planar trim requires a plane");
    let (u, v) = surface
        .plane_directions()
        .expect("planar trim requires a plane");
    let displacement = point - origin;
    let uu = u.dot(u);
    let uv = u.dot(v);
    let vv = v.dot(v);
    let du = displacement.dot(u);
    let dv = displacement.dot(v);
    let determinant = &uu * &vv - &uv * &uv;
    Ok(hypercurve::Point2::new(
        ((&du * &vv - &dv * &uv) / &determinant).map_err(GeometryError::Numeric)?,
        ((&dv * &uu - &du * &uv) / determinant).map_err(GeometryError::Numeric)?,
    ))
}

/// Borrow the carrier of a validated face. The caller has already checked the face
/// index against this revision.
fn face_surface(model: &ArenaModel, face: FaceId) -> &Surface {
    model
        .surface(model.face(face).expect("validated graph face").surface())
        .expect("validated graph surface")
}

/// Collect outer faces followed by each void's faces in stored shell order. Reject an
/// absent solid before following validated shell references.
fn solid_faces(model: &ArenaModel, solid: SolidId) -> Result<Vec<FaceId>, BooleanError> {
    let solid = model.solid(solid).ok_or(BooleanError::UnsupportedOperand)?;
    let mut faces = Vec::new();
    for shell in std::iter::once(solid.outer()).chain(solid.voids().iter().copied()) {
        faces.extend_from_slice(model.shell(shell).expect("validated solid shell").faces());
    }
    Ok(faces)
}

/// Enclose an entire face for broad-phase rejection. Use a bounded carrier directly.
/// On planes, cylinders, positive cone nappes and extrusion surfaces a finite trim
/// admits a boundary enclosure, including holes. Use the whole curve box of each
/// edge, which may extend beyond the trim. Return `None` if the construction cannot
/// supply a box and propagate failed evaluations.
fn certified_face_bounds(model: &ArenaModel, face: FaceId) -> Result<Option<Aabb>, GeometryError> {
    let face = model.face(face).expect("validated face");
    let surface = model
        .surface(face.surface())
        .expect("validated face surface");
    match surface.bounds()? {
        SurfaceBounds::Bounded(bounds) => Ok(Some(*bounds)),
        SurfaceBounds::Unbounded
            if !matches!(
                surface.kind(),
                crate::SurfaceKind::Plane
                    | crate::SurfaceKind::Cylinder
                    | crate::SurfaceKind::Cone
                    | crate::SurfaceKind::Extrusion
            ) =>
        {
            Ok(None)
        }
        SurfaceBounds::Unbounded => {
            // A finite planar trim lies in the convex hull of its boundary,
            // including when the trim is concave or contains holes. On the
            // supported positive cone nappe, every Cartesian coordinate has
            // no strict two-parameter interior extremum, so its exact trimmed
            // boundary bounds certify the complete face as well.
            // A cylinder or extrusion coordinate is affine along each axial line: it is
            // either monotone or constant there. Every such line in a finite
            // trim reaches its boundary, so the same boundary enclosure holds.
            let mut bounds: Option<Aabb> = None;
            for wire_id in face.outer().into_iter().chain(face.inner().iter().copied()) {
                let wire = model.wire(wire_id).expect("validated face wire");
                for use_id in wire.edge_uses() {
                    let edge = model
                        .edge(
                            model
                                .edge_use(*use_id)
                                .expect("validated face edge use")
                                .edge(),
                        )
                        .expect("validated face edge");
                    let curve_bounds = model
                        .curve(edge.curve())
                        .expect("validated edge curve")
                        .bounds()?;
                    bounds = Some(match bounds {
                        Some(current) => union_aabbs(&current, &curve_bounds)?,
                        None => curve_bounds,
                    });
                }
            }
            Ok(bounds)
        }
    }
}

/// Enclose both certified boxes by componentwise extrema. Prefer the first bound on
/// equality and stop on an undecided comparison.
fn union_aabbs(first: &Aabb, second: &Aabb) -> Result<Aabb, GeometryError> {
    let minimum = |first: &Real, second: &Real| {
        Ok::<_, GeometryError>(if exact_order(first, second)? == Ordering::Greater {
            second.clone()
        } else {
            first.clone()
        })
    };
    let maximum = |first: &Real, second: &Real| {
        Ok::<_, GeometryError>(if exact_order(first, second)? == Ordering::Less {
            second.clone()
        } else {
            first.clone()
        })
    };
    Ok(Aabb::new(
        Point3::new(
            minimum(&first.mins.x, &second.mins.x)?,
            minimum(&first.mins.y, &second.mins.y)?,
            minimum(&first.mins.z, &second.mins.z)?,
        ),
        Point3::new(
            maximum(&first.maxs.x, &second.maxs.x)?,
            maximum(&first.maxs.y, &second.maxs.y)?,
            maximum(&first.maxs.z, &second.maxs.z)?,
        ),
    ))
}

/// Look for an open gap along x, y or z in order. Stop at the first gap or failed
/// comparison. Touching intervals still require narrow-phase work.
fn aabbs_strictly_separated(first: &Aabb, second: &Aabb) -> Result<bool, GeometryError> {
    for (first_max, second_min, second_max, first_min) in [
        (&first.maxs.x, &second.mins.x, &second.maxs.x, &first.mins.x),
        (&first.maxs.y, &second.mins.y, &second.maxs.y, &first.mins.y),
        (&first.maxs.z, &second.mins.z, &second.maxs.z, &first.mins.z),
    ] {
        if exact_order(first_max, second_min)? == Ordering::Less
            || exact_order(second_max, first_min)? == Ordering::Less
        {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Returns the regularized union of two supported exact solids.
pub fn union(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
) -> Result<ArenaBooleanResult, BooleanError> {
    crate::context::strict(|| {
        boolean(
            first_model,
            first_solid,
            second_model,
            second_solid,
            BooleanOp::Union,
        )
    })
}

/// Returns the regularized intersection of two supported exact solids.
pub fn intersection(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
) -> Result<ArenaBooleanResult, BooleanError> {
    crate::context::strict(|| {
        boolean(
            first_model,
            first_solid,
            second_model,
            second_solid,
            BooleanOp::Intersection,
        )
    })
}

/// Returns the regularized difference of two supported exact solids.
pub fn difference(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
) -> Result<ArenaBooleanResult, BooleanError> {
    crate::context::strict(|| {
        boolean(
            first_model,
            first_solid,
            second_model,
            second_solid,
            BooleanOp::Difference,
        )
    })
}

/// Compute a regularized pair result for validated solids under the caller's strict
/// scope. XOR is composed above this layer. Try a box gap, analytic containment and
/// primitive, common-axis and translated sweep reductions in order. A specialist
/// can decline with `None`. Its error normally stops dispatch.
///
/// For a failed prism reduction, partition and stitch a fresh intersection graph. If
/// that also fails on incompatible slabs, try the product identities for certified
/// vertical prisms. A failed identity proof can propagate its own error. Otherwise
/// retain both route failures. The solver limits do not bound all face pairs,
/// partitions or output storage.
fn boolean(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
    operation: BooleanOp,
) -> Result<ArenaBooleanResult, BooleanError> {
    if let Some(result) = disjoint_boolean(
        first_model,
        first_solid,
        second_model,
        second_solid,
        operation,
    )? {
        return Ok(result);
    }
    if let Some(result) = sphere_cylinder_containment_boolean(
        first_model,
        first_solid,
        second_model,
        second_solid,
        operation,
    )? {
        return Ok(result);
    }
    if let Some(result) = sphere_boolean(
        first_model,
        first_solid,
        second_model,
        second_solid,
        operation,
    )? {
        return Ok(result);
    }
    if let Some(result) = identical_torus_boolean(
        first_model,
        first_solid,
        second_model,
        second_solid,
        operation,
    )? {
        return Ok(result);
    }
    if let Some(result) = coaxial_revolution_boolean(
        first_model,
        first_solid,
        second_model,
        second_solid,
        operation,
    )? {
        return Ok(result);
    }
    if let Some(result) = oriented_cylinder_boolean(
        first_model,
        first_solid,
        second_model,
        second_solid,
        operation,
    )? {
        return Ok(result);
    }
    if let Some(result) = cone_frustum_interval_boolean(
        first_model,
        first_solid,
        second_model,
        second_solid,
        operation,
    )? {
        return Ok(result);
    }
    if let Some(result) = sweep::sweep_interval_boolean(
        first_model,
        first_solid,
        second_model,
        second_solid,
        operation,
    )? {
        return Ok(result);
    }
    let optimized = match z_prism_boolean(
        first_model,
        first_solid,
        second_model,
        second_solid,
        operation,
    ) {
        Err(BooleanError::UnsupportedOperand) => match oriented_prism_boolean(
            first_model,
            first_solid,
            second_model,
            second_solid,
            operation,
        ) {
            Ok(Some(result)) => Ok(result),
            Ok(None) => Err(BooleanError::UnsupportedOperand),
            Err(error) => Err(error),
        },
        result => result,
    };
    match optimized {
        Ok(result) => Ok(result),
        Err(optimized_error) => {
            let fallback = intersection_graph(first_model, first_solid, second_model, second_solid)
                .and_then(|graph| {
                    graph.stitch_selected_faces(match operation {
                        BooleanOp::Union => BooleanOperation::Union,
                        BooleanOp::Intersection => BooleanOperation::Intersection,
                        BooleanOp::Difference => BooleanOperation::Difference,
                        BooleanOp::Xor => {
                            unreachable!("solid Boolean API does not expose XOR")
                        }
                    })
                });
            match fallback {
                Ok(result) => Ok(result),
                Err(graph) => {
                    if matches!(optimized_error, BooleanError::IncompatibleExtrusionSlabs)
                        && let Some(result) = prism_interval_continuation(
                            first_model,
                            first_solid,
                            second_model,
                            second_solid,
                            operation,
                        )?
                    {
                        return Ok(result);
                    }
                    Err(BooleanError::FallbackFailed {
                        optimized: Box::new(optimized_error),
                        graph: Box::new(graph),
                    })
                }
            }
        }
    }
}

/// Check an intact sphere and finite cylinder in either order for strict nesting,
/// including offset centers. A tangent pair needs another route. Select the
/// containing solid for union and the contained solid for intersection. Only
/// subtraction of the inner from the outer creates a cavity. Propagate unresolved
/// distance comparisons.
fn sphere_cylinder_containment_boolean(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
    operation: BooleanOp,
) -> Result<Option<ArenaBooleanResult>, BooleanError> {
    let first_sphere = first_model.certified_sphere_profile(first_solid);
    let first_cylinder = first_model.certified_cylinder_profile(first_solid);
    let second_sphere = second_model.certified_sphere_profile(second_solid);
    let second_cylinder = second_model.certified_cylinder_profile(second_solid);
    let relation = match (
        first_sphere.as_ref(),
        first_cylinder.as_ref(),
        second_sphere.as_ref(),
        second_cylinder.as_ref(),
    ) {
        (Some(sphere), None, None, Some(cylinder)) => {
            if sphere.strictly_contains_cylinder(cylinder)? {
                Some(Ordering::Greater)
            } else if cylinder.strictly_contains_sphere(sphere)? {
                Some(Ordering::Less)
            } else {
                None
            }
        }
        (None, Some(cylinder), Some(sphere), None) => {
            if cylinder.strictly_contains_sphere(sphere)? {
                Some(Ordering::Greater)
            } else if sphere.strictly_contains_cylinder(cylinder)? {
                Some(Ordering::Less)
            } else {
                None
            }
        }
        _ => None,
    };
    let Some(relation) = relation else {
        return Ok(None);
    };
    Ok(Some(match operation {
        BooleanOp::Union => {
            if relation == Ordering::Greater {
                ArenaBooleanResult::Solid {
                    model: first_model.clone(),
                    solid: first_solid,
                }
            } else {
                ArenaBooleanResult::Solid {
                    model: second_model.clone(),
                    solid: second_solid,
                }
            }
        }
        BooleanOp::Intersection => {
            if relation == Ordering::Greater {
                ArenaBooleanResult::Solid {
                    model: second_model.clone(),
                    solid: second_solid,
                }
            } else {
                ArenaBooleanResult::Solid {
                    model: first_model.clone(),
                    solid: first_solid,
                }
            }
        }
        BooleanOp::Difference if relation == Ordering::Less => ArenaBooleanResult::Empty,
        BooleanOp::Difference => {
            contained_solid_difference(first_model, first_solid, second_model, second_solid)?
        }
        BooleanOp::Xor => unreachable!("not exposed by HyperBREP"),
    }))
}

/// Transfer two strictly nested, cavity-free shells into a common arena. Preserve the
/// outer uses and reverse the inner uses. The two inputs have independent edge and
/// surface identifiers. Check both shells, the void relation and the final model
/// before exposing the solid.
fn contained_solid_difference(
    outer_model: &ArenaModel,
    outer_solid: SolidId,
    inner_model: &ArenaModel,
    inner_solid: SolidId,
) -> Result<ArenaBooleanResult, BooleanError> {
    let mut builder = ArenaModelBuilder::new();
    let mut vertices = Vec::<(crate::GeometricPoint3, crate::VertexId)>::new();
    let mut edges = Vec::<StitchedEdge>::new();
    let mut source_edges = BTreeMap::<(bool, crate::EdgeId), StitchedEdgeTransfer>::new();
    let mut source_surfaces = BTreeMap::<(bool, crate::SurfaceId), crate::SurfaceId>::new();
    let selected_edge_uses = BTreeMap::new();
    let mut outer_faces = Vec::new();
    for face in solid_faces(outer_model, outer_solid)? {
        outer_faces.push(
            copy_selected_face(
                outer_model,
                face,
                true,
                false,
                &mut builder,
                &mut vertices,
                &mut edges,
                &mut source_edges,
                &mut source_surfaces,
                &selected_edge_uses,
                false,
            )?
            .id,
        );
    }
    let mut inner_faces = Vec::new();
    for face in solid_faces(inner_model, inner_solid)? {
        inner_faces.push(
            copy_selected_face(
                inner_model,
                face,
                false,
                true,
                &mut builder,
                &mut vertices,
                &mut edges,
                &mut source_edges,
                &mut source_surfaces,
                &selected_edge_uses,
                false,
            )?
            .id,
        );
    }
    let outer = builder
        .shell(outer_faces)
        .map_err(ConstructionError::from)?;
    let inner = builder
        .shell(inner_faces)
        .map_err(ConstructionError::from)?;
    let solid = builder
        .solid(outer, vec![inner])
        .map_err(ConstructionError::from)?;
    let model = builder.finish().map_err(ConstructionError::from)?;
    Ok(ArenaBooleanResult::Solid { model, solid })
}

/// Apply Hypercurve to two certified products in the same XY chart. Intersect over
/// the common positive height, unite over equal slabs, or subtract when the cutter
/// covers the entire first slab. Discard zero-height contact. A missing product
/// certificate differs from an incompatible height range. Extrude all material
/// components and holes or propagate the failed proof or construction.
fn z_prism_boolean(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
    operation: BooleanOp,
) -> Result<ArenaBooleanResult, BooleanError> {
    let CertifiedZPrismProfile {
        region: first,
        z_min: first_min,
        z_max: first_max,
    } = first_model
        .certified_z_prism_profile(first_solid)?
        .ok_or(BooleanError::UnsupportedOperand)?;
    let CertifiedZPrismProfile {
        region: second,
        z_min: second_min,
        z_max: second_max,
    } = second_model
        .certified_z_prism_profile(second_solid)?
        .ok_or(BooleanError::UnsupportedOperand)?;
    let (z_min, z_max) = match operation {
        BooleanOp::Intersection => {
            let z_min = exact_max(&first_min, &second_min)?;
            let z_max = exact_min(&first_max, &second_max)?;
            if exact_order(&z_min, &z_max)? != Ordering::Less {
                return Ok(ArenaBooleanResult::Empty);
            }
            (z_min, z_max)
        }
        BooleanOp::Union => {
            if exact_order(&first_min, &second_min)? != Ordering::Equal
                || exact_order(&first_max, &second_max)? != Ordering::Equal
            {
                return Err(BooleanError::IncompatibleExtrusionSlabs);
            }
            (first_min, first_max)
        }
        BooleanOp::Difference => {
            // For I contained in J, regularized (A x I) \ (B x J)
            // is (regularized A \ B) x I. This rule is directed; a partial
            // overlap or a gap, however small, does not meet its precondition.
            if exact_order(&second_min, &first_min)? == Ordering::Greater
                || exact_order(&first_max, &second_max)? == Ordering::Greater
            {
                return Err(BooleanError::IncompatibleExtrusionSlabs);
            }
            (first_min, first_max)
        }
        BooleanOp::Xor => unreachable!("not exposed by HyperBREP"),
    };

    let result = first
        .boolean_region(&second, operation)
        .map_err(GeometryError::from)?;
    if result.is_empty() {
        return Ok(ArenaBooleanResult::Empty);
    }
    let (model, solids) = extrude_curve_region(&result, z_min, z_max)?;
    if solids.len() == 1 {
        Ok(ArenaBooleanResult::Solid {
            model,
            solid: solids[0],
        })
    } else {
        Ok(ArenaBooleanResult::Solids { model, solids })
    }
}

/// For a proved common profile R, regularized set operations on R × I reduce
/// to finite interval operations. Disjoint planar material also proves that
/// subtraction is the identity; two separate planar material components permit
/// the existing solids to represent their union across different height ranges.
/// These are complete product-set proofs, not general shell intersections.
fn prism_interval_continuation(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
    operation: BooleanOp,
) -> Result<Option<ArenaBooleanResult>, BooleanError> {
    if !matches!(operation, BooleanOp::Union | BooleanOp::Difference) {
        return Ok(None);
    }
    let Some(first) = first_model.certified_z_prism_profile(first_solid)? else {
        return Ok(None);
    };
    let Some(second) = second_model.certified_z_prism_profile(second_solid)? else {
        return Ok(None);
    };
    if !first
        .region
        .boolean_region(&second.region, BooleanOp::Xor)
        .map_err(GeometryError::from)?
        .is_empty()
    {
        // Equal bounds, point contacts and nested holes do not determine
        // material intersection. Consume the complete strict planar result.
        if !first
            .region
            .boolean_region(&second.region, BooleanOp::Intersection)
            .map_err(GeometryError::from)?
            .is_empty()
        {
            return Ok(None);
        }
        if operation == BooleanOp::Difference {
            return Ok(Some(ArenaBooleanResult::Solid {
                model: first_model.clone(),
                solid: first_solid,
            }));
        }
        // An empty material intersection alone permits shared boundary faces.
        // Those can join the volumes and need stitching. Require two separate
        // material components of the exact planar union before keeping both
        // original solids. Each operand must itself have one material component.
        let components = |region: &CurveRegion2| {
            region
                .material_components()
                .map(|components| components.len())
                .map_err(GeometryError::from)
        };
        if components(&first.region)? == 1
            && components(&second.region)? == 1
            && components(
                &first
                    .region
                    .boolean_region(&second.region, BooleanOp::Union)
                    .map_err(GeometryError::from)?,
            )? == 2
        {
            return Ok(Some(merge_owned_solids(vec![
                (first_model.clone(), first_solid),
                (second_model.clone(), second_solid),
            ])?));
        }
        return Ok(None);
    }
    let ranges = match operation {
        BooleanOp::Union => {
            if exact_order(
                &exact_max(&first.z_min, &second.z_min)?,
                &exact_min(&first.z_max, &second.z_max)?,
            )? == Ordering::Greater
            {
                // The positive gap remains two components. Retain their
                // existing models so normalization can continue with another
                // interval without inventing connecting material.
                return Ok(Some(merge_owned_solids(vec![
                    (first_model.clone(), first_solid),
                    (second_model.clone(), second_solid),
                ])?));
            }
            vec![(
                exact_min(&first.z_min, &second.z_min)?,
                exact_max(&first.z_max, &second.z_max)?,
            )]
        }
        BooleanOp::Difference => {
            let mut ranges = Vec::with_capacity(2);
            for (start, end) in [
                (first.z_min.clone(), exact_min(&first.z_max, &second.z_min)?),
                (exact_max(&first.z_min, &second.z_max)?, first.z_max.clone()),
            ] {
                if exact_order(&start, &end)? == Ordering::Less {
                    ranges.push((start, end));
                }
            }
            ranges
        }
        _ => unreachable!("only union and difference reach interval continuation"),
    };
    let mut components = Vec::new();
    for (start, end) in ranges {
        let (model, solids) = extrude_curve_region(&first.region, start, end)?;
        components.extend(solids.into_iter().map(|solid| (model.clone(), solid)));
    }
    Ok(Some(match components.len() {
        0 => ArenaBooleanResult::Empty,
        1 => {
            let (model, solid) = components.pop().expect("one product component");
            ArenaBooleanResult::Solid { model, solid }
        }
        _ => merge_owned_solids(components)?,
    }))
}

/// Recognize identical uncut ring tori by center, radii and axis line through the
/// center. Opposite unit axes describe the same set. Reuse the first selection for
/// union or intersection. Subtraction is empty. Decline different supports and
/// propagate unresolved comparisons.
fn identical_torus_boolean(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
    operation: BooleanOp,
) -> Result<Option<ArenaBooleanResult>, BooleanError> {
    let Some(CertifiedTorusProfile {
        center: first_center,
        axis: first_axis,
        major_radius: first_major,
        minor_radius: first_minor,
    }) = first_model.certified_torus_profile(first_solid)
    else {
        return Ok(None);
    };
    let Some(CertifiedTorusProfile {
        center: second_center,
        axis: second_axis,
        major_radius: second_major,
        minor_radius: second_minor,
    }) = second_model.certified_torus_profile(second_solid)
    else {
        return Ok(None);
    };
    let same_axis = vectors_exactly_equal(&first_axis, &second_axis)?
        || vectors_exactly_opposite(&first_axis, &second_axis)?;
    if !same_axis
        || !points_exactly_equal(&first_center, &second_center)?
        || exact_order(&first_major, &second_major)? != Ordering::Equal
        || exact_order(&first_minor, &second_minor)? != Ordering::Equal
    {
        return Ok(None);
    }
    Ok(Some(match operation {
        BooleanOp::Union | BooleanOp::Intersection => ArenaBooleanResult::Solid {
            model: first_model.clone(),
            solid: first_solid,
        },
        BooleanOp::Difference => ArenaBooleanResult::Empty,
        BooleanOp::Xor => unreachable!("not exposed by HyperBREP"),
    }))
}

/// Reuse the existing planar-region operation after a proved common-axis
/// isometry. This also accepts previous prism outputs and archive replays,
/// which need not retain the primitive-cylinder certificate.
fn oriented_prism_boolean(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
    operation: BooleanOp,
) -> Result<Option<ArenaBooleanResult>, BooleanError> {
    let Some((origin, axis)) = first_model.certified_right_prism_frame(first_solid)? else {
        return Ok(None);
    };
    // The caller has already tried this chart. Reframing a vertical unsupported
    // operand is not a new geometric proof and needlessly repeats its work.
    if exact_order(&axis[0], &Real::zero())? == Ordering::Equal
        && exact_order(&axis[1], &Real::zero())? == Ordering::Equal
    {
        return Ok(None);
    }
    let Some((_, second_axis)) = second_model.certified_right_prism_frame(second_solid)? else {
        return Ok(None);
    };
    if exact_order(&axis.cross(&second_axis).norm_squared(), &Real::zero())? != Ordering::Equal {
        return Ok(None);
    }
    let (x, y) = axis
        .orthonormal_basis_checked()
        .map_err(GeometryError::Numeric)?;
    let linear = orthonormal_linear(&x, &y, &axis);
    let translation = [origin.x, origin.y, origin.z];
    let to_local = Matrix4::affine_orthonormal_inverse(linear.clone(), translation.clone());
    let to_world = Matrix4::affine_orthonormal(linear, translation);
    let first = first_model.transformed(&to_local)?;
    let second = second_model.transformed(&to_local)?;
    match z_prism_boolean(&first, first_solid, &second, second_solid, operation) {
        Ok(result) => Ok(Some(transform_boolean_result(result, &to_world)?)),
        Err(BooleanError::UnsupportedOperand) => Ok(None),
        Err(error) => Err(error),
    }
}

/// Reduce two intact parallel cylinders to one orthonormal frame. Align opposite axes
/// by reversing the second interval and changing both signs. Equal coaxial disks need
/// only interval arithmetic. Other pairs use an exact planar operation in the first
/// frame. When the slabs prevent that reduction, test for separation in either factor
/// or containment in both. Tangency alone allows unchanged difference. A union of
/// separate solids needs a positive gap. Decline nonparallel axes and propagate
/// uncertified geometry or unsupported combinations.
fn oriented_cylinder_boolean(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
    operation: BooleanOp,
) -> Result<Option<ArenaBooleanResult>, BooleanError> {
    let Some(first) = first_model.certified_cylinder_profile(first_solid) else {
        return Ok(None);
    };
    let Some(second) = second_model.certified_cylinder_profile(second_solid) else {
        return Ok(None);
    };
    let second = if vectors_exactly_equal(&first.axis, &second.axis)? {
        second
    } else if vectors_exactly_opposite(&first.axis, &second.axis)? {
        CertifiedCylinderProfile {
            origin: second.origin,
            axis: first.axis.clone(),
            radius: second.radius,
            v_min: -second.v_max,
            v_max: -second.v_min,
        }
    } else {
        return Ok(None);
    };
    let origin_offset = &second.origin - &first.origin;
    let axial_offset = origin_offset.dot(&first.axis);
    let radial_offset = origin_offset - first.axis.clone() * &axial_offset;
    let radius_order = exact_order(&first.radius, &second.radius)?;
    let distance_squared = radial_offset.norm_squared();
    let coaxial = exact_order(&distance_squared, &Real::zero())? == Ordering::Equal;
    if radius_order == Ordering::Equal && coaxial {
        return Ok(Some(coaxial_cylinder_interval_boolean(
            first_model,
            first_solid,
            &first,
            &second,
            axial_offset,
            operation,
        )?));
    }

    let (x, y) = first
        .axis
        .orthonormal_basis_checked()
        .map_err(GeometryError::Numeric)?;
    let linear = orthonormal_linear(&x, &y, &first.axis);
    let translation = [
        first.origin.x.clone(),
        first.origin.y.clone(),
        first.origin.z.clone(),
    ];
    let to_local = Matrix4::affine_orthonormal_inverse(linear.clone(), translation.clone());
    let to_world = Matrix4::affine_orthonormal(linear, translation);
    let local_first = first_model.transformed(&to_local)?;
    let local_second = second_model.transformed(&to_local)?;
    match z_prism_boolean(
        &local_first,
        first_solid,
        &local_second,
        second_solid,
        operation,
    ) {
        Ok(result) => return Ok(Some(transform_boolean_result(result, &to_world)?)),
        Err(BooleanError::IncompatibleExtrusionSlabs) => {}
        Err(error) => return Err(error),
    }

    // A shared cap or external wall tangency removes no volume.
    // Keeping both original solids for union requires a positive gap.
    let second_min = &axial_offset + &second.v_min;
    let second_max = &axial_offset + &second.v_max;
    let radius_sum = &first.radius + &second.radius;
    let separated = |order| {
        order == Ordering::Less || (operation == BooleanOp::Difference && order == Ordering::Equal)
    };
    if separated(exact_order(&first.v_max, &second_min)?)
        || separated(exact_order(&second_max, &first.v_min)?)
        || separated(exact_order(
            &(&radius_sum * &radius_sum),
            &distance_squared,
        )?)
    {
        return Ok(Some(if operation == BooleanOp::Difference {
            ArenaBooleanResult::Solid {
                model: first_model.clone(),
                solid: first_solid,
            }
        } else {
            merge_owned_solids(vec![
                (first_model.clone(), first_solid),
                (second_model.clone(), second_solid),
            ])?
        }));
    }

    // Only a union can reuse a containing cylinder here. A cutter
    // containing the first cylinder would already cover its slab.
    if operation == BooleanOp::Union {
        let clearance = &first.radius - &second.radius;
        if exact_order(&distance_squared, &(&clearance * &clearance))? != Ordering::Greater {
            // Squaring loses the direction. Require the wider disk's
            // interval to contain the narrower disk's entire interval.
            let a = [&first.v_min, &first.v_max];
            let b = [&second_min, &second_max];
            let (outer, inner, model, solid) = if radius_order == Ordering::Greater {
                (a, b, first_model, first_solid)
            } else {
                (b, a, second_model, second_solid)
            };
            if exact_order(outer[0], inner[0])? != Ordering::Greater
                && exact_order(outer[1], inner[1])? != Ordering::Less
            {
                return Ok(Some(ArenaBooleanResult::Solid {
                    model: model.clone(),
                    solid,
                }));
            }
        }
    }
    Err(BooleanError::IncompatibleExtrusionSlabs)
}

/// Operate on axial intervals of equal-radius coaxial cylinders with aligned
/// directions. Translate the second interval into the first chart. End contact joins
/// a union but removes no regularized volume. An interior cut can retain two ends,
/// ordered from lower to higher. A separated union keeps operand order. Construction
/// and comparison failures propagate.
#[allow(clippy::too_many_arguments)]
fn coaxial_cylinder_interval_boolean(
    first_model: &ArenaModel,
    first_solid: SolidId,
    first: &CertifiedCylinderProfile,
    second: &CertifiedCylinderProfile,
    axial_offset: Real,
    operation: BooleanOp,
) -> Result<ArenaBooleanResult, BooleanError> {
    let first_min = first.v_min.clone();
    let first_max = first.v_max.clone();
    let second_min = &axial_offset + &second.v_min;
    let second_max = axial_offset + &second.v_max;
    let overlap_min = exact_max(&first_min, &second_min)?;
    let overlap_max = exact_min(&first_max, &second_max)?;
    let has_volume_overlap = exact_order(&overlap_min, &overlap_max)? == Ordering::Less;

    match operation {
        BooleanOp::Intersection => {
            if !has_volume_overlap {
                Ok(ArenaBooleanResult::Empty)
            } else {
                cylinder_interval_result(first, overlap_min, overlap_max)
            }
        }
        BooleanOp::Union => {
            let separated = exact_order(&first_max, &second_min)? == Ordering::Less
                || exact_order(&second_max, &first_min)? == Ordering::Less;
            if separated {
                merge_owned_solids(vec![
                    oriented_cylinder_segment(first, first_min, first_max)?,
                    oriented_cylinder_segment(first, second_min, second_max)?,
                ])
            } else {
                cylinder_interval_result(
                    first,
                    exact_min(&first_min, &second_min)?,
                    exact_max(&first_max, &second_max)?,
                )
            }
        }
        BooleanOp::Difference => {
            if !has_volume_overlap {
                return Ok(ArenaBooleanResult::Solid {
                    model: first_model.clone(),
                    solid: first_solid,
                });
            }
            let retain_below = exact_order(&first_min, &overlap_min)? == Ordering::Less;
            let retain_above = exact_order(&overlap_max, &first_max)? == Ordering::Less;
            match (retain_below, retain_above) {
                (false, false) => Ok(ArenaBooleanResult::Empty),
                (true, false) => cylinder_interval_result(first, first_min, overlap_min),
                (false, true) => cylinder_interval_result(first, overlap_max, first_max),
                (true, true) => {
                    let lower = oriented_cylinder_segment(first, first_min, overlap_min)?;
                    let upper = oriented_cylinder_segment(first, overlap_max, first_max)?;
                    merge_owned_solids(vec![lower, upper])
                }
            }
        }
        BooleanOp::Xor => unreachable!("not exposed by HyperBREP"),
    }
}

/// Publish a positive interval along the reference cylinder as one validated solid.
/// The caller has already removed empty intervals.
fn cylinder_interval_result(
    profile: &CertifiedCylinderProfile,
    minimum: Real,
    maximum: Real,
) -> Result<ArenaBooleanResult, BooleanError> {
    let (model, solid) = oriented_cylinder_segment(profile, minimum, maximum)?;
    Ok(ArenaBooleanResult::Solid { model, solid })
}

/// Build a circular solid from the supplied radius and positive parameter span, place
/// its base at the lower axial parameter and rotate its height direction onto the
/// unit axis. Propagate basis, construction and transform failures.
fn oriented_cylinder_segment(
    profile: &CertifiedCylinderProfile,
    minimum: Real,
    maximum: Real,
) -> Result<(ArenaModel, SolidId), BooleanError> {
    let height = &maximum - &minimum;
    let base = profile.origin.clone() + profile.axis.clone() * minimum;
    let (model, solid) = crate::construction::cylinder(profile.radius.clone(), height)?;
    let (x, y) = profile
        .axis
        .orthonormal_basis_checked()
        .map_err(GeometryError::Numeric)?;
    let transform = Matrix4::affine_orthonormal(
        orthonormal_linear(&x, &y, &profile.axis),
        [base.x, base.y, base.z],
    );
    Ok((model.transformed(&transform)?, solid))
}

/// Place the three supplied orthonormal frame directions in matrix columns. Callers
/// establish unit lengths and orthogonality before using the rigid inverse.
fn orthonormal_linear(
    x: &crate::Vector3,
    y: &crate::Vector3,
    z: &crate::Vector3,
) -> [[Real; 3]; 3] {
    [
        [x.0[0].clone(), y.0[0].clone(), z.0[0].clone()],
        [x.0[1].clone(), y.0[1].clone(), z.0[1].clone()],
        [x.0[2].clone(), y.0[2].clone(), z.0[2].clone()],
    ]
}

/// Compare corresponding components in order. Stop at the first difference or
/// unresolved comparison. Parallel vectors of different lengths differ.
fn vectors_exactly_equal(
    first: &crate::Vector3,
    second: &crate::Vector3,
) -> Result<bool, GeometryError> {
    for (first, second) in first.0.iter().zip(&second.0) {
        if exact_order(first, second)? != Ordering::Equal {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Check equality to the componentwise negation. Callers use unit vectors to decide
/// whether an axial coordinate needs reversal. Propagate undecided signs.
fn vectors_exactly_opposite(
    first: &crate::Vector3,
    second: &crate::Vector3,
) -> Result<bool, GeometryError> {
    for (first, second) in first.0.iter().zip(&second.0) {
        if exact_order(first, &-second.clone())? != Ordering::Equal {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Reduce uncut frusta on one nappe to positive slant intervals. Require the same
/// apex, oriented axis and semi-angle. A common end joins a union but gives empty
/// intersection. Preserve both remaining intervals of a through cut. Decline other
/// cones and propagate comparison or reconstruction errors.
fn cone_frustum_interval_boolean(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
    operation: BooleanOp,
) -> Result<Option<ArenaBooleanResult>, BooleanError> {
    let Some(first) = first_model.certified_cone_frustum_profile(first_solid) else {
        return Ok(None);
    };
    let Some(second) = second_model.certified_cone_frustum_profile(second_solid) else {
        return Ok(None);
    };
    if !vectors_exactly_equal(&first.axis, &second.axis)?
        || !points_exactly_equal(&first.apex, &second.apex)?
        || exact_order(&first.semi_angle, &second.semi_angle)? != Ordering::Equal
    {
        return Ok(None);
    }
    let overlap_min = exact_max(&first.v_min, &second.v_min)?;
    let overlap_max = exact_min(&first.v_max, &second.v_max)?;
    let has_volume_overlap = exact_order(&overlap_min, &overlap_max)? == Ordering::Less;
    Ok(Some(match operation {
        BooleanOp::Intersection => {
            if has_volume_overlap {
                cone_frustum_interval_result(&first, overlap_min, overlap_max)?
            } else {
                ArenaBooleanResult::Empty
            }
        }
        BooleanOp::Union => {
            let separated = exact_order(&first.v_max, &second.v_min)? == Ordering::Less
                || exact_order(&second.v_max, &first.v_min)? == Ordering::Less;
            if separated {
                merge_owned_solids(vec![
                    oriented_cone_frustum_segment(
                        &first,
                        first.v_min.clone(),
                        first.v_max.clone(),
                    )?,
                    oriented_cone_frustum_segment(
                        &first,
                        second.v_min.clone(),
                        second.v_max.clone(),
                    )?,
                ])?
            } else {
                cone_frustum_interval_result(
                    &first,
                    exact_min(&first.v_min, &second.v_min)?,
                    exact_max(&first.v_max, &second.v_max)?,
                )?
            }
        }
        BooleanOp::Difference => {
            if !has_volume_overlap {
                ArenaBooleanResult::Solid {
                    model: first_model.clone(),
                    solid: first_solid,
                }
            } else {
                let retain_below = exact_order(&first.v_min, &overlap_min)? == Ordering::Less;
                let retain_above = exact_order(&overlap_max, &first.v_max)? == Ordering::Less;
                match (retain_below, retain_above) {
                    (false, false) => ArenaBooleanResult::Empty,
                    (true, false) => {
                        cone_frustum_interval_result(&first, first.v_min.clone(), overlap_min)?
                    }
                    (false, true) => {
                        cone_frustum_interval_result(&first, overlap_max, first.v_max.clone())?
                    }
                    (true, true) => merge_owned_solids(vec![
                        oriented_cone_frustum_segment(&first, first.v_min.clone(), overlap_min)?,
                        oriented_cone_frustum_segment(&first, overlap_max, first.v_max.clone())?,
                    ])?,
                }
            }
        }
        BooleanOp::Xor => unreachable!("not exposed by HyperBREP"),
    }))
}

/// Wrap one reconstructed positive slant interval on the reference cone in a
/// single-solid result. The caller excludes the apex and zero width.
fn cone_frustum_interval_result(
    profile: &CertifiedConeFrustumProfile,
    minimum: Real,
    maximum: Real,
) -> Result<ArenaBooleanResult, BooleanError> {
    let (model, solid) = oriented_cone_frustum_segment(profile, minimum, maximum)?;
    Ok(ArenaBooleanResult::Solid { model, solid })
}

/// Convert positive slant distances to radii by sine and to axial distances by
/// cosine. The constructor starts at the wider base, so place it at the upper
/// parameter and point the local height axis toward the apex. Propagate invalid
/// dimensions, basis errors and failed placement.
fn oriented_cone_frustum_segment(
    profile: &CertifiedConeFrustumProfile,
    minimum: Real,
    maximum: Real,
) -> Result<(ArenaModel, SolidId), BooleanError> {
    let sine = profile.semi_angle.clone().sin();
    let cosine = profile.semi_angle.clone().cos();
    let base_radius = &maximum * &sine;
    let top_radius = &minimum * sine;
    let height = (&maximum - &minimum) * &cosine;
    let (model, solid) = crate::construction::cone_frustum(base_radius, top_radius, height)?;
    let local_z = -profile.axis.clone();
    let (x, y) = local_z
        .orthonormal_basis_checked()
        .map_err(GeometryError::Numeric)?;
    let base = profile.apex.clone() + profile.axis.clone() * (maximum * cosine);
    let transform = Matrix4::affine_orthonormal(
        orthonormal_linear(&x, &y, &local_z),
        [base.x, base.y, base.z],
    );
    Ok((model.transformed(&transform)?, solid))
}

/// Compare represented coordinates in x, y, z order. Return false on a proven
/// difference and propagate the first unresolved comparison.
fn points_exactly_equal(first: &Point3, second: &Point3) -> Result<bool, GeometryError> {
    for (first, second) in [
        (&first.x, &second.x),
        (&first.y, &second.y),
        (&first.z, &second.z),
    ] {
        let ordering = exact_order(first, second)?;
        if ordering != Ordering::Equal {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Map a local result back to its world frame, keeping the selection identifiers in
/// the transformed model. Empty needs no transform. Failure to transport the geometry
/// aborts the result.
fn transform_boolean_result(
    result: ArenaBooleanResult,
    transform: &Matrix4,
) -> Result<ArenaBooleanResult, GeometryError> {
    Ok(match result {
        ArenaBooleanResult::Empty => ArenaBooleanResult::Empty,
        ArenaBooleanResult::Solid { model, solid } => ArenaBooleanResult::Solid {
            model: model.transformed(transform)?,
            solid,
        },
        ArenaBooleanResult::Solids { model, solids } => ArenaBooleanResult::Solids {
            model: model.transformed(transform)?,
            solids,
        },
    })
}

/// Import the selected component of each source in order, remapping its topology into
/// a shared arena. Callers establish that no union or sewing remains to be done.
/// Validate the assembled revision before returning any identifiers.
fn merge_owned_solids(
    sources: Vec<(ArenaModel, SolidId)>,
) -> Result<ArenaBooleanResult, BooleanError> {
    let mut builder = ArenaModelBuilder::new();
    let mut solids = Vec::with_capacity(sources.len());
    for (model, solid) in sources {
        let remapped = model
            .append_solids_to_builder(&mut builder, &[solid])
            .map_err(ConstructionError::from)?;
        solids.push(remapped[0]);
    }
    let model = builder
        .finish()
        .map_err(ConstructionError::from)
        .map_err(BooleanError::from)?;
    Ok(ArenaBooleanResult::Solids { model, solids })
}

/// Compare center distance squared to the squared sum and difference of two intact
/// sphere radii. Coincidence and containment can reuse a complete operand. Strictly
/// internal subtraction constructs a translated spherical cavity. Proper crossings
/// generate two trimmed caps.
///
/// Exterior tangency gives empty intersection and unchanged difference. Leave its
/// union and a pinched internal cavity to other routes. Propagate undecided
/// comparisons and failed constructions.
fn sphere_boolean(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
    operation: BooleanOp,
) -> Result<Option<ArenaBooleanResult>, BooleanError> {
    let Some(CertifiedSphereProfile {
        center: first_center,
        radius: first_radius,
    }) = first_model.certified_sphere_profile(first_solid)
    else {
        return Ok(None);
    };
    let Some(CertifiedSphereProfile {
        center: second_center,
        radius: second_radius,
    }) = second_model.certified_sphere_profile(second_solid)
    else {
        return Ok(None);
    };
    let distance_squared = (&second_center - &first_center).norm_squared();
    let radii_equal = exact_order(&first_radius, &second_radius)? == Ordering::Equal;
    let centers_equal = exact_order(&distance_squared, &Real::zero())? == Ordering::Equal;
    if centers_equal && radii_equal {
        return Ok(Some(match operation {
            BooleanOp::Union | BooleanOp::Intersection => ArenaBooleanResult::Solid {
                model: first_model.clone(),
                solid: first_solid,
            },
            BooleanOp::Difference => ArenaBooleanResult::Empty,
            BooleanOp::Xor => unreachable!("not exposed by HyperBREP"),
        }));
    }
    let radius_sum = &first_radius + &second_radius;
    if exact_order(&distance_squared, &(&radius_sum * &radius_sum))? == Ordering::Equal {
        return Ok(match operation {
            BooleanOp::Intersection => Some(ArenaBooleanResult::Empty),
            BooleanOp::Difference => Some(ArenaBooleanResult::Solid {
                model: first_model.clone(),
                solid: first_solid,
            }),
            BooleanOp::Union => None,
            BooleanOp::Xor => unreachable!("not exposed by HyperBREP"),
        });
    }
    let radius_difference = (&first_radius - &second_radius).abs();
    if !centers_equal
        && exact_order(
            &distance_squared,
            &(&radius_difference * &radius_difference),
        )? == Ordering::Equal
    {
        let first_is_outer = exact_order(&first_radius, &second_radius)? == Ordering::Greater;
        return Ok(match operation {
            BooleanOp::Union => Some(if first_is_outer {
                ArenaBooleanResult::Solid {
                    model: first_model.clone(),
                    solid: first_solid,
                }
            } else {
                ArenaBooleanResult::Solid {
                    model: second_model.clone(),
                    solid: second_solid,
                }
            }),
            BooleanOp::Intersection => Some(if first_is_outer {
                ArenaBooleanResult::Solid {
                    model: second_model.clone(),
                    solid: second_solid,
                }
            } else {
                ArenaBooleanResult::Solid {
                    model: first_model.clone(),
                    solid: first_solid,
                }
            }),
            BooleanOp::Difference if !first_is_outer => Some(ArenaBooleanResult::Empty),
            BooleanOp::Difference => None,
            BooleanOp::Xor => unreachable!("not exposed by HyperBREP"),
        });
    }
    let first_contains_second =
        sphere_strictly_contains(&first_radius, &second_radius, &distance_squared)?;
    let second_contains_first =
        sphere_strictly_contains(&second_radius, &first_radius, &distance_squared)?;
    if !first_contains_second && !second_contains_first {
        let partial_overlap = exact_order(&distance_squared, &(&radius_sum * &radius_sum))?
            == Ordering::Less
            && exact_order(
                &distance_squared,
                &(&radius_difference * &radius_difference),
            )? == Ordering::Greater;
        if !partial_overlap {
            return Ok(None);
        }
        let kind = match operation {
            BooleanOp::Union => CertifiedSpherePairKind::Union,
            BooleanOp::Intersection => CertifiedSpherePairKind::Intersection,
            BooleanOp::Difference => CertifiedSpherePairKind::Difference,
            BooleanOp::Xor => unreachable!("not exposed by HyperBREP"),
        };
        let (model, solid) = sphere_pair_boolean(
            first_center,
            first_radius,
            second_center,
            second_radius,
            kind,
        )?;
        return Ok(Some(ArenaBooleanResult::Solid { model, solid }));
    }
    Ok(Some(match operation {
        BooleanOp::Union => {
            if first_contains_second {
                ArenaBooleanResult::Solid {
                    model: first_model.clone(),
                    solid: first_solid,
                }
            } else {
                ArenaBooleanResult::Solid {
                    model: second_model.clone(),
                    solid: second_solid,
                }
            }
        }
        BooleanOp::Intersection => {
            if first_contains_second {
                ArenaBooleanResult::Solid {
                    model: second_model.clone(),
                    solid: second_solid,
                }
            } else {
                ArenaBooleanResult::Solid {
                    model: first_model.clone(),
                    solid: first_solid,
                }
            }
        }
        BooleanOp::Difference if second_contains_first => ArenaBooleanResult::Empty,
        BooleanOp::Difference => {
            let relative_center = &second_center - &first_center;
            let (model, solid) = sphere_with_voids(
                first_radius,
                &[SphereVoid {
                    center: Point3::from(relative_center),
                    radius: second_radius,
                }],
            )?;
            let model = model.transformed(&crate::Matrix4::affine_translation([
                first_center.x,
                first_center.y,
                first_center.z,
            ]))?;
            ArenaBooleanResult::Solid { model, solid }
        }
        BooleanOp::Xor => unreachable!("not exposed by HyperBREP"),
    }))
}

/// Require positive radial clearance before comparing its square with the squared
/// center distance. Exclude internal tangency. A failed sign proof remains an error.
fn sphere_strictly_contains(
    outer_radius: &Real,
    inner_radius: &Real,
    center_distance_squared: &Real,
) -> Result<bool, GeometryError> {
    let clearance = outer_radius - inner_radius;
    if exact_order(&clearance, &Real::zero())? != Ordering::Greater {
        return Ok(false);
    }
    Ok(exact_order(center_distance_squared, &(&clearance * &clearance))? == Ordering::Less)
}

/// Use a strictly positive gap between certified boxes on any axis to prove
/// separation. Return empty intersection, the first solid for difference or both
/// selected solids in order for union. A missing solid, unavailable bound or touching
/// boxes leave the decision to other routes. Propagate query and comparison errors.
fn disjoint_boolean(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
    operation: BooleanOp,
) -> Result<Option<ArenaBooleanResult>, BooleanError> {
    if first_model.solid(first_solid).is_none() || second_model.solid(second_solid).is_none() {
        return Ok(None);
    }
    let Some(first_bounds) = sets::solid_bounds(first_model, first_solid)? else {
        return Ok(None);
    };
    let Some(second_bounds) = sets::solid_bounds(second_model, second_solid)? else {
        return Ok(None);
    };
    let separated = [
        (&first_bounds.maxs.x, &second_bounds.mins.x),
        (&second_bounds.maxs.x, &first_bounds.mins.x),
        (&first_bounds.maxs.y, &second_bounds.mins.y),
        (&second_bounds.maxs.y, &first_bounds.mins.y),
        (&first_bounds.maxs.z, &second_bounds.mins.z),
        (&second_bounds.maxs.z, &first_bounds.mins.z),
    ]
    .into_iter()
    .try_fold(false, |separated, (upper, lower)| {
        Ok::<_, GeometryError>(separated || exact_order(upper, lower)? == Ordering::Less)
    })?;
    if !separated {
        return Ok(None);
    }
    Ok(Some(match operation {
        BooleanOp::Intersection => ArenaBooleanResult::Empty,
        BooleanOp::Difference => ArenaBooleanResult::Solid {
            model: first_model.clone(),
            solid: first_solid,
        },
        BooleanOp::Union => {
            let mut builder = ArenaModelBuilder::new();
            let first = first_model
                .append_solids_to_builder(&mut builder, &[first_solid])
                .map_err(ConstructionError::from)?[0];
            let second = second_model
                .append_solids_to_builder(&mut builder, &[second_solid])
                .map_err(ConstructionError::from)?[0];
            let model = builder.finish().map_err(ConstructionError::from)?;
            ArenaBooleanResult::Solids {
                model,
                solids: vec![first, second],
            }
        }
        BooleanOp::Xor => unreachable!("not exposed by HyperBREP"),
    }))
}

/// Compare real values with strict predicates. Preserve the required refinement and
/// escalation stage on an unresolved decision.
fn exact_order(left: &Real, right: &Real) -> Result<Ordering, GeometryError> {
    match compare_reals(left, right, crate::STRICT_PREDICATES) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(GeometryError::PredicateUnresolved { needed, stage })
        }
    }
}

/// Clone the lesser bound, choosing the left representation on equality. Propagate an
/// unresolved ordering.
fn exact_min(left: &Real, right: &Real) -> Result<Real, GeometryError> {
    Ok(if exact_order(left, right)? == Ordering::Greater {
        right.clone()
    } else {
        left.clone()
    })
}

/// Clone the greater bound, choosing the left representation on equality. Propagate
/// an unresolved ordering.
fn exact_max(left: &Real, right: &Real) -> Result<Real, GeometryError> {
    Ok(if exact_order(left, right)? == Ordering::Less {
        right.clone()
    } else {
        left.clone()
    })
}

/// Clip a full elliptic or circular turn against a plane face opposite an untrimmed
/// surface. Represent each quarter as an exact rational quadratic and retain endpoint
/// incidence while clipping. The resulting spatial fragments have a plane chart only.
/// Reject partial turns as unavailable and preserve blocked trim or contact proofs as
/// unresolved.
fn trim_conic_to_planar_face(
    curve: &Curve3,
    model: &ArenaModel,
    face: FaceId,
    operand: SurfaceIntersectionOperand,
    opposite_surface: &Surface,
) -> Result<FacePairTrim, GeometryError> {
    let Curve3ExactData::EllipseArc(data) = curve.exact_data() else {
        return Ok(FacePairTrim::NotAvailable);
    };
    let sweep = &data.domain_end - &data.domain_start;
    if exact_order(&sweep, &Real::tau())? != Ordering::Equal {
        return Ok(FacePairTrim::NotAvailable);
    }
    let surface = face_surface(model, face);
    let region = planar_face_region(model, face)?;
    let quarter = (Real::tau() / Real::from(4)).map_err(GeometryError::Numeric)?;
    let half_quarter = (&quarter / Real::from(2)).map_err(GeometryError::Numeric)?;
    let weight = half_quarter.cos();
    let direction = Real::from(data.direction);
    let mut retained_fragments = Vec::new();
    for index in 0..4 {
        let start_angle = &data.angle_at_start + &direction * (&quarter * Real::from(index));
        let end_angle = &start_angle + &direction * &quarter;
        let middle_angle = (&start_angle + &end_angle) / Real::from(2);
        let middle_angle = middle_angle.map_err(GeometryError::Numeric)?;
        let start = ellipse_arc_point(&data, &start_angle, None)?;
        let control = ellipse_arc_point(&data, &middle_angle, Some(&weight))?;
        let end = ellipse_arc_point(&data, &end_angle, None)?;
        let planar = Curve2::from(RationalQuadraticBezier2::try_new(
            project_to_plane(surface, &start)?,
            project_to_plane(surface, &control)?,
            project_to_plane(surface, &end)?,
            Real::one(),
            weight.clone(),
            Real::one(),
        )?);
        let fragments = match planar.trim_inside_region_with_parameters(&region) {
            Ok(fragments) => fragments,
            Err(ExactCurveError::Blocked(blocker)) => {
                return Ok(FacePairTrim::Unresolved(blocker.reason()));
            }
            Err(error) => return Err(GeometryError::from(error)),
        };
        for fragment in fragments {
            let Some(start_contacts) = model_boundary_contacts(
                model,
                face,
                fragment.start_boundary_contacts(),
                Some(opposite_surface),
                None,
                None,
            )?
            else {
                return Ok(FacePairTrim::Unresolved(UncertaintyReason::Unsupported));
            };
            let Some(end_contacts) = model_boundary_contacts(
                model,
                face,
                fragment.end_boundary_contacts(),
                Some(opposite_surface),
                None,
                None,
            )?
            else {
                return Ok(FacePairTrim::Unresolved(UncertaintyReason::Unsupported));
            };
            let spans = match fragment.curve().native_bezier_fragments() {
                Ok(spans) => spans,
                Err(ExactCurveError::Blocked(blocker)) => {
                    return Ok(FacePairTrim::Unresolved(blocker.reason()));
                }
                Err(error) => return Err(GeometryError::from(error)),
            };
            let [span] = spans else {
                return Ok(FacePairTrim::Unresolved(UncertaintyReason::Unsupported));
            };
            retained_fragments.push(
                SurfaceIntersectionCurve::on_single_plane(
                    lift_planar_bezier(surface, &span.curve())?,
                    surface,
                    operand,
                )?
                .with_boundary_contacts(operand, start_contacts, end_contacts),
            );
        }
    }
    let retained_fragments =
        merge_adjacent_planar_surface_fragments(surface, operand, retained_fragments)?;
    Ok(if retained_fragments.is_empty() {
        FacePairTrim::NoCurveInterior
    } else {
        FacePairTrim::SurfaceCurveFragments(retained_fragments)
    })
}

/// Join directed pieces of one planar conic when strict comparison proves the end of
/// one equals the start of another. Undecided joins stay separate. Only contacts at
/// the outside ends survive concatenation. Restart the pair scan after each merge,
/// giving cubic worst-case search work. Propagate curve evaluation and concatenation
/// errors.
fn merge_adjacent_planar_surface_fragments(
    surface: &Surface,
    operand: SurfaceIntersectionOperand,
    fragments: Vec<SurfaceIntersectionCurve>,
) -> Result<Vec<SurfaceIntersectionCurve>, GeometryError> {
    let mut groups = fragments
        .into_iter()
        .map(|fragment| vec![fragment])
        .collect::<Vec<_>>();
    loop {
        let mut merged = false;
        'pairs: for first in 0..groups.len() {
            for second in 0..groups.len() {
                if first == second {
                    continue;
                }
                let first_end = groups[first]
                    .last()
                    .expect("fragment group is nonempty")
                    .curve()
                    .end()?;
                let second_start = groups[second]
                    .first()
                    .expect("fragment group is nonempty")
                    .curve()
                    .start()?;
                // This pass only compacts an already exact fragment set. Merge
                // solely on a positive strict certificate; uncertainty leaves
                // the fragments separate without changing their union.
                if !matches!(
                    point3_equal(&first_end, &second_start, crate::STRICT_PREDICATES),
                    PredicateOutcome::Decided { value: true, .. }
                ) {
                    continue;
                }
                let appended = groups.remove(second);
                let destination = if second < first { first - 1 } else { first };
                groups[destination].extend(appended);
                merged = true;
                break 'pairs;
            }
        }
        if !merged {
            break;
        }
    }
    groups
        .into_iter()
        .map(|group| {
            if group.len() == 1 {
                Ok(group.into_iter().next().expect("singleton group"))
            } else {
                let start_contacts = group
                    .first()
                    .expect("fragment group is nonempty")
                    .start_boundary_contacts(operand)
                    .to_vec();
                let end_contacts = group
                    .last()
                    .expect("fragment group is nonempty")
                    .end_boundary_contacts(operand)
                    .to_vec();
                let curves = group
                    .iter()
                    .map(|fragment| fragment.curve().clone())
                    .collect::<Vec<_>>();
                Ok(SurfaceIntersectionCurve::on_single_plane(
                    concatenate_spatial_rational_beziers(&curves)?,
                    surface,
                    operand,
                )?
                .with_boundary_contacts(operand, start_contacts, end_contacts))
            }
        })
        .collect()
}

/// Join a nonempty, already connected chain of rational Bézier spans of equal degree.
/// Rescale each span to match the shared endpoint weight and use one unit knot
/// interval per span, with degree-fold interior knots for positional continuity.
/// Reject other families or degrees and propagate division and validation failures.
fn concatenate_spatial_rational_beziers(curves: &[Curve3]) -> Result<Curve3, GeometryError> {
    let mut degree = None;
    let mut control_points = Vec::new();
    let mut weights = Vec::new();
    for (index, curve) in curves.iter().enumerate() {
        let Curve3ExactData::RationalBezier {
            control_points: mut curve_points,
            weights: mut curve_weights,
        } = curve.exact_data()
        else {
            return Err(GeometryError::UnsupportedIntersection);
        };
        let curve_degree = curve_points.len() - 1;
        if degree.is_some_and(|degree| degree != curve_degree) {
            return Err(GeometryError::InvalidDegree);
        }
        degree = Some(curve_degree);
        if index > 0 {
            let preceding_weight = weights
                .last()
                .expect("preceding span has an endpoint weight");
            if exact_order(preceding_weight, &curve_weights[0])? != Ordering::Equal {
                let scale =
                    (preceding_weight / &curve_weights[0]).map_err(GeometryError::Numeric)?;
                for weight in &mut curve_weights {
                    *weight = &*weight * &scale;
                }
            }
            curve_points.remove(0);
            curve_weights.remove(0);
        }
        control_points.extend(curve_points);
        weights.extend(curve_weights);
    }
    let degree = degree.ok_or(GeometryError::InvalidDegree)?;
    let mut knots = vec![Real::zero(); degree + 1];
    for boundary in 1..curves.len() {
        knots.extend(std::iter::repeat_n(
            Real::from(u64::try_from(boundary).expect("curve count fits u64")),
            degree,
        ));
    }
    knots.extend(std::iter::repeat_n(
        Real::from(u64::try_from(curves.len()).expect("curve count fits u64")),
        degree + 1,
    ));
    Curve3::nurbs(degree, control_points, weights, knots)
}

/// Evaluate the ellipse at a geometric angle. For the middle control of a rational
/// quarter arc divide the displacement from the center by the supplied nonzero
/// weight. Propagate failed division.
fn ellipse_arc_point(
    data: &EllipseArcExactData,
    angle: &Real,
    weight: Option<&Real>,
) -> Result<Point3, GeometryError> {
    let mut x_scale = &data.x_radius * angle.clone().cos();
    let mut y_scale = &data.y_radius * angle.clone().sin();
    if let Some(weight) = weight {
        x_scale = (x_scale / weight).map_err(GeometryError::Numeric)?;
        y_scale = (y_scale / weight).map_err(GeometryError::Numeric)?;
    }
    Ok(data.center.clone() + data.x.clone() * x_scale + data.y.clone() * y_scale)
}

/// Lift affine controls through the plane frame and preserve their weights.
/// Polynomial quadratics and cubics use unit weights. Reject other carriers or
/// missing affine controls, and propagate surface evaluation or curve construction
/// errors.
fn lift_planar_bezier(surface: &Surface, curve: &CurveGeometry2) -> Result<Curve3, GeometryError> {
    let (points, weights): (Vec<_>, Vec<_>) = match curve {
        CurveGeometry2::QuadraticBezier(curve) => (
            curve.control_points().into_iter().cloned().collect(),
            vec![Real::one(); 3],
        ),
        CurveGeometry2::CubicBezier(curve) => (
            curve.control_points().into_iter().cloned().collect(),
            vec![Real::one(); 4],
        ),
        CurveGeometry2::RationalQuadraticBezier(curve) => (
            curve.control_points().into_iter().cloned().collect(),
            curve.weights().into_iter().cloned().collect(),
        ),
        CurveGeometry2::RationalBezier(curve) => (
            curve
                .affine_control_points()
                .ok_or(GeometryError::UnsupportedIntersection)?
                .to_vec(),
            curve.weights().to_vec(),
        ),
        _ => return Err(GeometryError::UnsupportedIntersection),
    };
    let points = points
        .into_iter()
        .map(|point| {
            surface.evaluate_real(&crate::Point2::new(point.x().clone(), point.y().clone()))
        })
        .collect::<Result<Vec<_>, _>>()?;
    Curve3::rational_bezier(points, weights)
}

/// Exact expectations for dispatch, partitioning, selection and stitching.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::Point3;
    use proptest::prelude::*;

    /// The first product beyond a target word must fail before the
    /// Cartesian walk. A later representable count still succeeds.
    #[test]
    fn cartesian_face_count_cannot_wrap() {
        let side = 1usize << (usize::BITS / 2);
        assert_eq!(
            face_pair_count(side, side),
            Err(GeometryError::Numeric(hyperreal::Problem::OutOfRange))
        );
        assert_eq!(face_pair_count(side, side - 1), Ok(usize::MAX - (side - 1)));
        assert_eq!(face_pair_count(usize::MAX, 1), Ok(usize::MAX));
        assert_eq!(face_pair_count(0, usize::MAX), Ok(0));
    }

    /// A representative inside the exterior cannot override an earlier
    /// refusal or proved contact. Retry with a completed nesting proof.
    #[test]
    fn cavity_assignment_propagates_nesting_failures() {
        use crate::BuildError;
        let shell = ShellId::from_index(0).unwrap();
        let forbidden = || panic!("unexpected representative");
        for error in [
            GeometryError::Numeric(hyperreal::Problem::Exhausted),
            GeometryError::Numeric(hyperreal::Problem::Cancelled),
            GeometryError::PlanarClassificationUnresolved(UncertaintyReason::Ordering),
            GeometryError::WorkBudget(
                crate::BudgetExceeded::new(crate::WorkKind::RootRefinement, 0, 0, 1).unwrap(),
            ),
        ] {
            let refusal = BuildError::Geometry(error);
            assert_eq!(
                selected_void_candidate(Err(refusal.clone()), forbidden),
                Err(refusal)
            );
        }
        assert_eq!(
            selected_void_candidate(Err(BuildError::VoidShellOutside(shell)), forbidden),
            Ok(false)
        );
        assert_eq!(
            selected_void_candidate(Err(BuildError::UnsupportedSolidShell(shell)), || Ok(true)),
            Ok(true)
        );
        assert_eq!(selected_void_candidate(Ok(()), forbidden), Ok(true));
    }

    /// Compare independently constructed scalar expectations under the
    /// test oracle policy. Production admission remains strict.
    fn compare_reals(
        left: &Real,
        right: &Real,
        _policy: hyperlimit::PredicatePolicy,
    ) -> hyperlimit::PredicateOutcome<Ordering> {
        hyperlimit::compare_reals(left, right, crate::TEST_ORACLE_PREDICATES)
    }

    /// Compare spatial test expectations under the same oracle policy.
    fn point3_equal(
        left: &Point3,
        right: &Point3,
        _policy: hyperlimit::PredicatePolicy,
    ) -> hyperlimit::PredicateOutcome<bool> {
        hyperlimit::point3_equal(left, right, crate::TEST_ORACLE_PREDICATES)
    }

    /// Lift integer fixture coordinates without an intervening float.
    fn p(x: i32, y: i32, z: i32) -> Point3 {
        Point3::new(Real::from(x), Real::from(y), Real::from(z))
    }

    /// Use the authored knot interval on each wire. The bottom midpoints
    /// are (4, 0) and (4, 2), so their mean lies in the lower strip.
    /// Also check a narrow frame whose hole covers the full grid.
    #[test]
    fn boundary_witnesses_use_each_spline_domain() {
        let square = |a: i32, b: i32, start: i32| {
            let points = [(a, a), (b, a), (b, b), (a, b)]
                .map(|(x, y)| hypercurve::Point2::from_values(x, y));
            CurvePath2::try_new(
                (0..4)
                    .map(|i| {
                        Curve2::try_nurbs(
                            1,
                            vec![points[i].clone(), points[(i + 1) % 4].clone()],
                            vec![Real::one(); 2],
                            [start, start, start + 4, start + 4]
                                .map(Real::from)
                                .to_vec(),
                        )
                        .unwrap()
                    })
                    .collect(),
            )
            .unwrap()
        };
        let outer = square(0, 8, 2);
        let inner = square(2, 6, 10);
        let (model, face) = crate::construction::planar_face(
            &outer,
            &[inner],
            Point3::origin(),
            crate::Vector3::x(),
            crate::Vector3::y(),
        )
        .unwrap();
        let mut candidates = Vec::new();
        append_curved_boundary_witness_candidates(
            &model,
            &outer,
            model.face(face).unwrap().inner(),
            &[],
            &None,
            &mut candidates,
        )
        .unwrap();
        assert!(candidates.contains(&hypercurve::Point2::from_values(4, 0)));
        assert!(candidates.contains(&hypercurve::Point2::from_values(4, 1)));

        let (frame, face) = crate::construction::planar_face(
            &square(0, 32, 2),
            &[square(1, 31, 10)],
            Point3::origin(),
            crate::Vector3::x(),
            crate::Vector3::y(),
        )
        .unwrap();
        let witnesses = face_interior_parameter_witnesses(&frame, face).unwrap();
        assert!(!witnesses.is_empty());
        for (point, uv) in witnesses {
            let between = |a: i32, x: &Real, b: i32| {
                exact_order(&a.into(), x).unwrap() == Ordering::Less
                    && exact_order(x, &b.into()).unwrap() == Ordering::Less
            };
            assert!(between(0, &uv.x, 32) && between(0, &uv.y, 32));
            assert!(
                [&uv.x, &uv.y]
                    .into_iter()
                    .any(|x| between(0, x, 1) || between(31, x, 32))
            );
            assert_eq!(point, Point3::new(uv.x, uv.y, Real::zero()));
        }
    }

    /// Copy a lens with scalar trim limits and selected algebraic vertices. Require
    /// the tensor chart to survive, check that the midpoint lifts onto its edge and
    /// validate replay before and after splitting.
    #[test]
    fn scalar_trim_parameters_do_not_authorize_a_different_surface_chart() {
        use hypersolve::bivariate_topology::{
            BivariateCurveDomain, BivariateTopologyConfig, decompose_bivariate_curve,
        };
        let polynomial = |rows: Vec<Vec<i32>>| {
            hypersolve::BivariatePolynomial::new(
                rows.into_iter()
                    .map(|row| row.into_iter().map(Real::from).collect())
                    .collect(),
            )
        };
        let branch = |equation| {
            let topology = decompose_bivariate_curve(
                &equation,
                &BivariateCurveDomain {
                    first: [0.into(), 1.into()],
                    second: [0.into(), 1.into()],
                },
                BivariateTopologyConfig::default(),
            )
            .unwrap();
            hypercurve::PolynomialCurveSet2::from_topology(
                topology,
                hypersolve::AlgebraicFiberRootIsolationConfig::default(),
            )
            .unwrap()
            .curves()[0]
                .clone()
        };
        // Two regular graph arcs enclose a lens. Their endpoints have rational
        // abscissas and nonradical ordinates, while both parameter domains are
        // the represented interval [0,1].
        let lower = branch(polynomial(vec![vec![-1, 10, 0, 0, 0, 10], vec![-1]]));
        let upper = branch(polynomial(vec![
            vec![-1, 10, 0, 0, 0, 10],
            vec![-2],
            vec![1],
        ]));
        let lower3 = Curve3::planar_image(
            lower.clone(),
            Point3::origin(),
            crate::Vector3::x(),
            crate::Vector3::y(),
        )
        .unwrap();
        let upper3 = Curve3::planar_image(
            upper.clone(),
            Point3::origin(),
            crate::Vector3::x(),
            crate::Vector3::y(),
        )
        .unwrap();
        let mut builder = ArenaModelBuilder::new();
        let start = builder
            .vertex(lower3.point_at(lower3.domain().start()).unwrap())
            .unwrap();
        let end = builder
            .vertex(lower3.point_at(lower3.domain().end()).unwrap())
            .unwrap();
        let mut uses = Vec::new();
        for (curve, pcurve, direction) in [
            (lower3, lower, crate::Direction::Forward),
            (
                upper3,
                upper.reversed().unwrap(),
                crate::Direction::Reversed,
            ),
        ] {
            let domain = curve.domain().clone();
            let curve = builder.curve(curve).unwrap();
            let edge = builder.edge(start, end, curve, domain).unwrap();
            let pcurve = builder.pcurve(crate::Pcurve::new(pcurve)).unwrap();
            uses.push(
                builder
                    .edge_use(
                        edge,
                        direction,
                        pcurve,
                        crate::ParameterCorrespondence::identity(),
                    )
                    .unwrap(),
            );
        }
        let wire = builder.wire(uses).unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        let surface = Surface::rational_bezier(
            (0..3)
                .map(|j| {
                    (0..3)
                        .map(|i| {
                            Point3::new(Real::from(i) * &half, Real::from(j) * &half, 0.into())
                        })
                        .collect()
                })
                .collect(),
            vec![vec![Real::one(); 3]; 3],
        )
        .unwrap();
        let surface_id = builder.surface(surface.clone()).unwrap();
        let face = builder
            .face(surface_id, crate::Orientation::Forward, wire, Vec::new())
            .unwrap();
        builder.shell(vec![face]).unwrap();
        let source = builder.finish().unwrap();
        crate::ImportedModel::from_json(
            &source.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();
        assert!(
            source
                .edges()
                .all(|(_, edge)| edge.domain().try_real_endpoints().is_some())
        );
        assert!(
            source
                .vertices()
                .all(|(_, vertex)| vertex.point().try_coordinates().is_none())
        );
        let preserve = face_requires_retained_surface_chart(&source, face);
        let target = if preserve {
            surface.clone()
        } else {
            surface.canonical_plane().unwrap().unwrap()
        };
        let mut builder = ArenaModelBuilder::new();
        let (copied, _) = copy_selected_wire(
            &source,
            wire,
            true,
            false,
            &mut builder,
            &mut Vec::new(),
            &mut Vec::new(),
            &mut BTreeMap::new(),
            &BTreeMap::new(),
            (target.kind() == crate::SurfaceKind::Plane).then_some(&target),
            !preserve,
        )
        .unwrap();
        let target_id = builder.surface(target).unwrap();
        let face = builder
            .face(target_id, crate::Orientation::Forward, copied, Vec::new())
            .unwrap();
        builder.shell(vec![face]).unwrap();
        let result = builder.finish().unwrap();
        let usage = result.edge_uses().next().unwrap().1;
        let edge = result.edge(usage.edge()).unwrap();
        let parameter = crate::Parameter::from_real(half.clone());
        let spatial = result
            .curve(edge.curve())
            .unwrap()
            .point_at(&parameter)
            .unwrap();
        assert_eq!(
            spatial
                .compare_linear_form(&crate::Vector3::x(), &half)
                .unwrap(),
            Ordering::Equal
        );
        let uv = result
            .pcurve(usage.pcurve())
            .unwrap()
            .point_at(&parameter)
            .unwrap();
        let lifted = result.surface(target_id).unwrap().point_at(&uv).unwrap();
        assert!(
            spatial.coincides_with(&lifted).unwrap(),
            "a different UV frame changed the exact world image"
        );
        let encoded = result.to_json().unwrap();
        crate::ImportedModel::from_json(&encoded, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert!(
            result
                .surface(target_id)
                .unwrap()
                .has_same_tensor_definition(&surface)
                .unwrap()
        );
        let edge = result.edges().next().unwrap().0;
        let (split, _) = result.split_edge(edge, half.into()).unwrap();
        crate::ImportedModel::from_json(
            &split.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();
    }

    /// Split a degree-elevated cube cap at a quintic root. Preserve the inherited UV
    /// frame through copying and a second split after replay. Stitch the cube, check
    /// edge use counts and compare the replayed slab cut with a half cube by both
    /// directed differences.
    #[test]
    fn selected_flat_tensor_trims_keep_their_surface_parameterization() {
        let (model, _) = crate::construction::cuboid(p(0, 0, 0), p(1, 1, 1)).unwrap();
        let (face, surface_id, plane) = model
            .faces()
            .find_map(|(id, face)| {
                let surface = model.surface(face.surface()).unwrap();
                (surface.plane_origin() == Some(&p(0, 0, 1))).then_some((
                    id,
                    face.surface(),
                    surface.clone(),
                ))
            })
            .unwrap();
        let origin = plane.plane_origin().unwrap();
        let (u, v) = plane.plane_directions().unwrap();
        // Degree elevation preserves S(u,v), but the canonical support-plane
        // frame uses the first control spacing, half the original u direction.
        let controls: Vec<Vec<[Real; 3]>> = (0..3)
            .map(|j| {
                (0..3)
                    .map(|i| {
                        let point = origin.clone()
                            + u.clone() * (Real::from(i) / Real::from(2)).unwrap()
                            + v.clone() * (Real::from(j) / Real::from(2)).unwrap();
                        [point.x, point.y, point.z]
                    })
                    .collect()
            })
            .collect();
        let mut raw: serde_json::Value = serde_json::from_str(&model.to_json().unwrap()).unwrap();
        raw["surfaces"][surface_id.index()] = serde_json::json!({"RationalBezier": {
            "control_points":controls, "weights":vec![vec![Real::one();3];3]
        }});
        // Preserve the elevated native iso-curve definitions at all four
        // sides; adjacent planar faces carry the same affine quadratic law.
        for usage in model
            .wire(model.face(face).unwrap().outer().unwrap())
            .unwrap()
            .edge_uses()
        {
            let edge = model.edge(model.edge_use(*usage).unwrap().edge()).unwrap();
            let source = model.curve(edge.curve()).unwrap();
            let [a, b] = [Real::zero(), Real::one()].map(|t| source.evaluate_real(&t).unwrap());
            let middle = a.clone() + (&b - &a) * (Real::one() / Real::from(2)).unwrap();
            raw["curves"][edge.curve().index()] = serde_json::json!({"RationalBezier": {
                "control_points":[[a.x,a.y,a.z],[middle.x,middle.y,middle.z],[b.x,b.y,b.z]],
                "weights":vec![Real::one();3]
            }});
            for (id, other) in model
                .edge_uses()
                .filter(|(_, other)| other.edge() == model.edge_use(*usage).unwrap().edge())
            {
                if id == *usage {
                    continue;
                }
                let line = model
                    .pcurve(other.pcurve())
                    .unwrap()
                    .line_segment()
                    .unwrap();
                let a = line.start();
                let b = line.end();
                let middle = hypercurve::Point2::new(
                    ((a.x() + b.x()) / Real::from(2)).unwrap(),
                    ((a.y() + b.y()) / Real::from(2)).unwrap(),
                );
                raw["pcurves"][other.pcurve().index()] = serde_json::json!({"RationalBezier": {
                    "homogeneous_controls":[[a.x(),a.y(),&Real::one()],
                        [middle.x(),middle.y(),&Real::one()],[b.x(),b.y(),&Real::one()]]
                }});
            }
        }
        let model =
            crate::ImportedModel::from_json(&raw.to_string(), &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
        let edge = model
            .edge_use(
                model
                    .wire(model.face(face).unwrap().outer().unwrap())
                    .unwrap()
                    .edge_uses()[0],
            )
            .unwrap()
            .edge();
        let roots = hypercurve::BezierParameterPolynomial::try_new_power_basis(
            [-1, 1, 0, 0, 0, 1].into_iter().map(Real::from).collect(),
        )
        .unwrap()
        .isolate_unit_interval_roots()
        .unwrap();
        let alpha = crate::Parameter::from_curve(&roots[0].clone().into()).unwrap();
        let (model, _) = model.split_edge(edge, alpha.clone()).unwrap();
        let mut builder = ArenaModelBuilder::new();
        let copied = copy_selected_face(
            &model,
            face,
            true,
            false,
            &mut builder,
            &mut Vec::new(),
            &mut Vec::new(),
            &mut BTreeMap::new(),
            &mut BTreeMap::new(),
            &BTreeMap::new(),
            true,
        )
        .unwrap();
        builder.shell(vec![copied.id]).unwrap();
        let output = builder.finish().unwrap();
        let target = output
            .surface(output.face(copied.id).unwrap().surface())
            .unwrap();
        let original = model.surface(model.face(face).unwrap().surface()).unwrap();
        assert!(target.has_same_tensor_definition(original).unwrap());
        let parameter: hypercurve::CurvePoint2 =
            hypercurve::Point2::new((Real::one() / Real::from(2)).unwrap(), Real::zero()).into();
        assert!(
            target
                .point_at(&parameter)
                .unwrap()
                .coincides_with(&original.point_at(&parameter).unwrap())
                .unwrap(),
            "an inherited pcurve requires the original surface parameterization"
        );
        let cold = crate::ImportedModel::from_json(
            &output.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();
        let next = alpha
            .affine_image(&(Real::one() / Real::from(2)).unwrap(), &Real::zero())
            .unwrap();
        let selected = cold
            .edges()
            .find(|(_, edge)| {
                edge.domain().start().compare(&Real::zero().into()).unwrap() == Ordering::Equal
                    && edge.domain().end().compare(&alpha).unwrap() == Ordering::Equal
            })
            .unwrap()
            .0;
        let (again, _) = cold.split_edge(selected, next).unwrap();
        crate::ImportedModel::from_json(
            &again.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();
        // The full reconstruction target previously stopped at selected native
        // rational inverses during atomization. Keep it beside the face-level
        // frame regression, then consume its cold-replayed result again.
        let (container, container_solid) =
            crate::construction::cuboid(p(-1, -1, -1), p(2, 2, 2)).unwrap();
        let source_solid = model.solids().next().unwrap().0;
        let graph = intersection_graph(&model, source_solid, &container, container_solid).unwrap();
        let ArenaBooleanResult::Solid {
            model: reconstructed,
            solid,
        } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("one exact cube");
        };
        let half = (Real::one() / Real::from(2)).unwrap();
        assert_eq!(
            reconstructed
                .classify_point(
                    solid,
                    &Point3::new(half.clone(), half.clone(), half.clone())
                )
                .unwrap(),
            SolidPointLocation::Inside
        );
        assert_eq!(
            reconstructed.classify_point(solid, &p(-1, 0, 0)).unwrap(),
            SolidPointLocation::Outside
        );
        assert_eq!(
            reconstructed.classify_point(solid, &p(0, 0, 1)).unwrap(),
            SolidPointLocation::Boundary
        );
        for (edge, _) in reconstructed.edges() {
            assert_eq!(
                reconstructed
                    .edge_uses()
                    .filter(|(_, usage)| usage.edge() == edge)
                    .count(),
                2
            );
        }
        let reconstructed = crate::ImportedModel::from_json(
            &reconstructed.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();
        let (slab, slab_solid) = crate::construction::cuboid(
            p(-1, -1, -1),
            Point3::new(half.clone(), 2.into(), 2.into()),
        )
        .unwrap();
        let ArenaBooleanResult::Solid {
            model: cut,
            solid: cut_solid,
        } = intersection(&reconstructed, solid, &slab, slab_solid).unwrap()
        else {
            panic!("one exact half cube");
        };
        let (expected, expected_solid) =
            crate::construction::cuboid(p(0, 0, 0), Point3::new(half, 1.into(), 1.into())).unwrap();
        assert!(matches!(
            difference(&cut, cut_solid, &expected, expected_solid).unwrap(),
            ArenaBooleanResult::Empty
        ));
        assert!(matches!(
            difference(&expected, expected_solid, &cut, cut_solid).unwrap(),
            ArenaBooleanResult::Empty
        ));
        crate::ImportedModel::from_json(&cut.to_json().unwrap(), &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
    }

    /// Stitch a replayed cube split along a line with selected endpoints. Require
    /// both points to survive as vertices, check membership and stable encoding, then
    /// stitch the reloaded solid again.
    #[test]
    fn stitching_consumes_selected_points_and_trim_domains_after_replay() {
        let (model, solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (face, surface) = model
            .faces()
            .find_map(|(id, face)| {
                let surface = model.surface(face.surface()).unwrap();
                (surface.plane_origin() == Some(&p(0, 0, 2))).then_some((id, surface))
            })
            .unwrap();
        let roots = hypercurve::BezierParameterPolynomial::try_new_power_basis(
            [-1, 1, 0, 0, 0, 1].into_iter().map(Real::from).collect(),
        )
        .unwrap()
        .isolate_unit_interval_roots()
        .unwrap();
        let alpha: hypercurve::CurveParameter2 = roots[0].clone().into();
        let uv = |y| {
            Curve2::from(
                LineSeg2::try_new(
                    hypercurve::Point2::from_values(0, y),
                    hypercurve::Point2::from_values(2, y),
                )
                .unwrap(),
            )
            .point_at(&alpha)
            .unwrap()
        };
        let planar = Curve2::try_line(uv(0), uv(2)).unwrap();
        let (u, v) = surface.plane_directions().unwrap();
        let curve = Curve3::planar_image(
            planar.clone(),
            surface.plane_origin().unwrap().clone(),
            u.clone(),
            v.clone(),
        )
        .unwrap();
        let expected = [
            curve.point_at(curve.domain().start()).unwrap(),
            curve.point_at(curve.domain().end()).unwrap(),
        ];
        let trace =
            SurfaceIntersectionCurve::from_exact_pcurves(curve, planar.clone(), planar).unwrap();
        let (split, _) = model
            .split_face_by_surface_curve(face, &trace, SurfaceIntersectionOperand::First)
            .unwrap();
        let text = split.to_json().unwrap();
        let cold = crate::ImportedModel::from_json(&text, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        let (container, container_solid) =
            crate::construction::cuboid(p(-1, -1, -1), p(3, 3, 3)).unwrap();
        let graph = intersection_graph(&cold, solid, &container, container_solid).unwrap();
        let selection = graph
            .select_first_faces(BooleanOperation::Intersection)
            .unwrap();
        let atoms = selected_edge_endpoints(&selection).unwrap();
        assert!(!atoms.is_empty());
        assert!(
            selection
                .model
                .vertices()
                .any(|(_, vertex)| vertex.point().try_coordinates().is_none())
        );
        let ArenaBooleanResult::Solid {
            model: stitched,
            solid,
        } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("one complete cube");
        };
        for point in &expected {
            assert!(
                stitched
                    .vertices()
                    .any(|(_, vertex)| vertex.point().coincides_with(point).unwrap())
            );
        }
        for point in [p(1, 1, 1), p(1, 1, -1), p(3, 1, 1)] {
            assert_eq!(
                stitched.classify_point(solid, &point).unwrap(),
                if point == p(1, 1, 1) {
                    SolidPointLocation::Inside
                } else {
                    SolidPointLocation::Outside
                }
            );
        }
        let json = stitched.to_json().unwrap();
        let replayed = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(replayed.to_json().unwrap(), json);
        let graph = intersection_graph(&replayed, solid, &container, container_solid).unwrap();
        assert!(matches!(
            graph
                .stitch_selected_faces(BooleanOperation::Intersection)
                .unwrap(),
            ArenaBooleanResult::Solid { .. }
        ));
    }

    /// Decline the oriented prism shortcut for cylinders with distinct axes,
    /// including a relative rotation with half-angle tangent `10⁻¹²`.
    #[test]
    fn prism_frame_requires_exactly_parallel_axes() {
        let (model, solid) = crate::construction::cylinder(Real::from(1), Real::from(6)).unwrap();
        let rotation = |t: Real| {
            let denominator = Real::one() + &t * &t;
            let c = ((Real::one() - &t * &t) / &denominator).unwrap();
            let s = (Real::from(2) * t / denominator).unwrap();
            Matrix4::from_row_major([
                Real::one(),
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::zero(),
                c.clone(),
                -&s,
                Real::zero(),
                Real::zero(),
                s,
                c,
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::one(),
            ])
        };
        let first_frame = rotation((Real::one() / Real::from(2)).unwrap());
        let first = model.transformed(&first_frame).unwrap();
        let tiny = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
        for second_frame in [Matrix4::identity(), first_frame * rotation(tiny)] {
            let second = model.transformed(&second_frame).unwrap();
            assert!(
                oriented_prism_boolean(&first, solid, &second, solid, BooleanOp::Difference)
                    .unwrap()
                    .is_none()
            );
        }
    }

    /// Reject right-prism and vertical profile certificates for a sheared circular
    /// extrusion. Check interior membership and volume `6π` after replay of both the
    /// shear and its reflection.
    #[test]
    fn prism_frame_rejects_skew_extrusion_as_a_vertical_product() {
        let uv = |x: i32, y: i32| hypercurve::Point2::new(Real::from(x), Real::from(y));
        let path = CurvePath2::try_new(
            [((1, 0), (-1, 0)), ((-1, 0), (1, 0))]
                .into_iter()
                .map(|(a, b)| {
                    Curve2::from(
                        hypercurve::CircularArc2::try_from_center(
                            uv(a.0, a.1),
                            uv(b.0, b.1),
                            uv(0, 0),
                            false,
                        )
                        .unwrap(),
                    )
                })
                .collect(),
        )
        .unwrap();
        let (model, solid) =
            crate::construction::extrude_path(&path, Real::zero(), Real::from(6)).unwrap();
        let shear = Matrix4::from_row_major([
            Real::one(),
            Real::zero(),
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::one(),
        ]);
        let skew = model.transformed(&shear).unwrap();
        let witness = Point3::new(
            (Real::from(-1) / Real::from(2)).unwrap(),
            Real::zero(),
            (Real::one() / Real::from(10)).unwrap(),
        );
        assert_eq!(
            skew.classify_point(solid, &witness).unwrap(),
            SolidPointLocation::Inside
        );
        assert!(skew.certified_right_prism_frame(solid).unwrap().is_none());
        assert!(skew.certified_z_prism_profile(solid).unwrap().is_none());
        for map in [
            shear.clone(),
            Matrix4::from_row_major([
                -Real::one(),
                0.into(),
                (-1).into(),
                0.into(),
                0.into(),
                1.into(),
                0.into(),
                0.into(),
                0.into(),
                0.into(),
                1.into(),
                0.into(),
                0.into(),
                0.into(),
                0.into(),
                1.into(),
            ]),
        ] {
            let moved = model.transformed(&map).unwrap();
            let text = moved.to_json().unwrap();
            let cold = crate::ImportedModel::from_json(&text, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(cold.to_json().unwrap(), text);
            assert_eq!(
                exact_order(
                    &cold.solid_volume(solid).unwrap(),
                    &(Real::from(6) * Real::pi())
                )
                .unwrap(),
                Ordering::Equal
            );
            let inside = map.transform_point3(&p(0, 0, 3)).unwrap();
            assert_eq!(
                cold.classify_point(solid, &inside).unwrap(),
                SolidPointLocation::Inside
            );
        }
    }

    /// Resolve trimmed cap contacts to cylinder edges. Require nonempty contact lists
    /// at both ends and replay their spatial points under strict predicates.
    #[test]
    fn prepared_circle_contacts_retain_actual_brep_edges() {
        let (model, _) = crate::construction::cylinder(Real::from(5), Real::from(6)).unwrap();
        let mut count = 0;
        for (face_id, face) in model.faces() {
            if face_surface(&model, face_id).kind() != crate::SurfaceKind::Plane {
                continue;
            }
            let region = planar_face_region(&model, face_id).unwrap();
            for &edge_use in model.wire(face.outer().unwrap()).unwrap().edge_uses() {
                let pcurve = model
                    .pcurve(model.edge_use(edge_use).unwrap().pcurve())
                    .unwrap();
                for fragment in pcurve
                    .curve()
                    .trim_inside_region_with_parameters(&region)
                    .unwrap()
                {
                    for contacts in [
                        fragment.start_boundary_contacts(),
                        fragment.end_boundary_contacts(),
                    ] {
                        let retained =
                            model_boundary_contacts(&model, face_id, contacts, None, None, None)
                                .unwrap()
                                .unwrap();
                        assert!(!retained.is_empty());
                        for contact in retained {
                            let replay = contact
                                .curve()
                                .evaluate_real(contact.parameter().try_real().unwrap())
                                .unwrap();
                            assert_eq!(
                                hyperlimit::point3_equal(
                                    &replay,
                                    contact.spatial_point().try_coordinates().unwrap(),
                                    crate::STRICT_PREDICATES
                                )
                                .value(),
                                Some(true)
                            );
                            count += 1;
                        }
                    }
                }
            }
        }
        assert!(count >= 8);
    }

    /// Compare each chart domain and materialized midpoint against the retained map.
    /// Replay both surfaces at the spatial midpoint. These checks require represented
    /// values and sample only the specified parameters.
    fn assert_surface_fragment_replays(
        fragment: &SurfaceIntersectionCurve,
        first_surface: &Surface,
        second_surface: &Surface,
    ) {
        for pcurve in [fragment.first_pcurve(), fragment.second_pcurve()] {
            assert_eq!(
                compare_reals(
                    pcurve.domain().represented_start().unwrap(),
                    fragment.curve().domain().represented_start().unwrap(),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            assert_eq!(
                compare_reals(
                    pcurve.domain().represented_end().unwrap(),
                    fragment.curve().domain().represented_end().unwrap(),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            let materialized = pcurve.materialize().unwrap();
            let curve_domain = materialized.curve().parameter_domain();
            let curve_parameter = ((curve_domain.start().scalar().unwrap()
                + curve_domain.end().scalar().unwrap())
                / Real::from(2))
            .unwrap();
            let spatial_parameter = materialized
                .spatial_parameter_at(&curve_parameter.clone().into())
                .unwrap()
                .try_real()
                .unwrap()
                .clone();
            let retained_point = pcurve
                .point_at(&Real::clone(&spatial_parameter).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap();
            let materialized_point = materialized
                .curve()
                .point_at(&curve_parameter.clone().into())
                .unwrap()
                .coordinates()
                .expect("native pcurve coordinates")
                .clone();
            assert_eq!(
                compare_reals(
                    &retained_point.x,
                    materialized_point.x(),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            assert_eq!(
                compare_reals(
                    &retained_point.y,
                    materialized_point.y(),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }
        let parameter = ((fragment.curve().domain().represented_start().unwrap()
            + fragment.curve().domain().represented_end().unwrap())
            / Real::from(2))
        .unwrap();
        let spatial = fragment.curve().evaluate_real(&parameter).unwrap();
        let first = first_surface
            .evaluate_real(
                &fragment
                    .first_pcurve()
                    .point_at(&Real::clone(&parameter).into())
                    .map(crate::geometry::represented_test_surface_parameter)
                    .unwrap(),
            )
            .unwrap();
        let second = second_surface
            .evaluate_real(
                &fragment
                    .second_pcurve()
                    .point_at(&Real::clone(&parameter).into())
                    .map(crate::geometry::represented_test_surface_parameter)
                    .unwrap(),
            )
            .unwrap();
        assert_eq!(
            point3_equal(&spatial, &first, crate::STRICT_PREDICATES).value(),
            Some(true)
        );
        assert_eq!(
            point3_equal(&spatial, &second, crate::STRICT_PREDICATES).value(),
            Some(true)
        );
    }

    /// Replace the unit box top with the same affine chart as a bilinear rational
    /// Bézier or clamped NURBS surface. Return the committed model, solid and edited
    /// face.
    fn unit_affine_tensor_cap(nurbs: bool) -> (ArenaModel, SolidId, FaceId) {
        let (source, solid) =
            crate::construction::cuboid(p(0, 0, 0), p(1, 1, 1)).expect("unit cuboid");
        let (face, surface, origin, u, v) = source
            .faces()
            .find_map(|(face_id, face)| {
                let surface = source.surface(face.surface()).expect("validated surface");
                let SurfaceExactData::Plane { origin, u, v } = surface.exact_data() else {
                    return None;
                };
                (compare_reals(&origin.z, &Real::one(), crate::STRICT_PREDICATES).value()
                    == Some(Ordering::Equal))
                .then(|| {
                    (
                        face_id,
                        face.surface(),
                        origin.clone(),
                        u.clone(),
                        v.clone(),
                    )
                })
            })
            .expect("unit cuboid has an upper cap");
        let control_points = vec![
            vec![origin.clone(), origin.clone() + u.clone()],
            vec![origin.clone() + v.clone(), origin + u + v],
        ];
        let weights = vec![vec![Real::one(), Real::one()]; 2];
        let tensor = if nurbs {
            let knots = vec![Real::zero(), Real::zero(), Real::one(), Real::one()];
            Surface::nurbs(1, 1, control_points, weights, knots.clone(), knots)
                .expect("affine NURBS tensor cap")
        } else {
            Surface::rational_bezier(control_points, weights).expect("affine rational tensor cap")
        };
        let mut edit = source.edit();
        edit.replace_surface(surface, tensor)
            .expect("replace cap surface");
        (edit.commit().expect("certified tensor cap"), solid, face)
    }

    /// Clip a flat unit cap by a partially covering coplanar face. Check the native
    /// Bézier and NURBS traces, two descendants and unit volume. Compare Bézier
    /// operand encodings and exercise graph partitioning.
    #[test]
    fn partial_surface_region_partitions_contained_affine_tensor_from_exact_pcurves() {
        let (tensor, solid, tensor_face) = unit_affine_tensor_cap(false);
        let half = (Real::one() / Real::from(2)).unwrap();
        let three_halves = (Real::from(3) / Real::from(2)).unwrap();
        let points = [
            hypercurve::Point2::new(half.clone(), Real::from(-1)),
            hypercurve::Point2::new(three_halves.clone(), Real::from(-1)),
            hypercurve::Point2::new(three_halves, Real::from(2)),
            hypercurve::Point2::new(half, Real::from(2)),
        ];
        let outer = CurvePath2::try_new(
            (0..points.len())
                .map(|index| {
                    Curve2::from(
                        LineSeg2::try_new(
                            points[index].clone(),
                            points[(index + 1) % points.len()].clone(),
                        )
                        .unwrap(),
                    )
                })
                .collect(),
        )
        .unwrap();
        let (plane, plane_face) = crate::construction::planar_face(
            &outer,
            &[],
            p(0, 0, 1),
            crate::Vector3::x(),
            crate::Vector3::y(),
        )
        .unwrap();
        let pair = intersect_faces(&tensor, tensor_face, &plane, plane_face)
            .unwrap()
            .expect("partial contained faces intersect");
        assert!(matches!(
            pair.relation(),
            FacePairRelation::Exact(SurfaceSurfaceIntersection::ContainedSurface(
                SurfaceIntersectionOperand::First
            ))
        ));
        assert!(matches!(
            pair.trim(),
            FacePairTrim::SurfaceRegion {
                parameterized_on: SurfaceIntersectionOperand::Second,
                covers_contained_face: false,
                ..
            }
        ));

        let traces =
            contained_face_boundary_traces_from_plane(&tensor, tensor_face, &plane, plane_face)
                .unwrap()
                .expect("affine tensor inverse pcurves are represented");
        assert_eq!(traces.len(), 1);
        assert_eq!(traces[0].curve().kind(), crate::Curve3Kind::RationalBezier);
        assert!(traces[0].curve().canonical_line().unwrap().is_some());
        let materialized = traces[0].first_pcurve().materialize().unwrap();
        let (scale, offset) = materialized
            .correspondence()
            .affine_coefficients()
            .expect("tensor graph uses affine correspondence");
        assert_eq!(
            (
                scale.to_string(),
                offset.to_string(),
                materialized
                    .curve()
                    .parameter_domain()
                    .start()
                    .scalar()
                    .unwrap()
                    .to_string(),
                materialized
                    .curve()
                    .parameter_domain()
                    .end()
                    .scalar()
                    .unwrap()
                    .to_string(),
            ),
            (
                "1".to_owned(),
                "0".to_owned(),
                "0".to_owned(),
                "1".to_owned(),
            )
        );
        assert!(traces[0].second_pcurve().materialize().is_ok());
        let tensor_surface = face_surface(&tensor, tensor_face);
        assert_surface_fragment_replays(&traces[0], tensor_surface, tensor_surface);

        let (first_split, first_partition) = tensor
            .split_face_by_surface_curves(tensor_face, &traces, SurfaceIntersectionOperand::First)
            .unwrap();
        let (second_split, second_partition) = tensor
            .split_face_by_surface_curves(tensor_face, &traces, SurfaceIntersectionOperand::Second)
            .unwrap();
        assert_eq!(first_partition.faces.len(), 2);
        assert_eq!(second_partition.faces.len(), 2);
        assert_eq!(
            first_split.to_json().unwrap(),
            second_split.to_json().unwrap()
        );
        assert_eq!(
            compare_reals(
                &first_split.solid_volume(solid).unwrap(),
                &Real::one(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let json = first_split.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );

        let (nurbs, nurbs_solid, nurbs_face) = unit_affine_tensor_cap(true);
        let nurbs_traces =
            contained_face_boundary_traces_from_plane(&nurbs, nurbs_face, &plane, plane_face)
                .unwrap()
                .expect("affine NURBS inverse pcurves are represented");
        assert_eq!(nurbs_traces.len(), 1);
        assert_eq!(nurbs_traces[0].curve().kind(), crate::Curve3Kind::Nurbs);
        let (nurbs_split, nurbs_partition) = nurbs
            .split_face_by_surface_curves(
                nurbs_face,
                &nurbs_traces,
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        assert_eq!(nurbs_partition.faces.len(), 2);
        assert_eq!(
            compare_reals(
                &nurbs_split.solid_volume(nurbs_solid).unwrap(),
                &Real::one(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        nurbs_split
            .edit()
            .commit()
            .expect("partitioned NURBS cap revalidates");

        let (cutter, cutter_solid) = crate::construction::cuboid(
            crate::Point3::new(
                (Real::one() / Real::from(2)).unwrap(),
                Real::from(-1),
                Real::from(-1),
            ),
            crate::Point3::new(
                (Real::from(3) / Real::from(2)).unwrap(),
                Real::from(2),
                Real::one(),
            ),
        )
        .unwrap();
        let cutter_face = cutter
            .faces()
            .find_map(|(face_id, face)| {
                let SurfaceExactData::Plane { origin, .. } = cutter
                    .surface(face.surface())
                    .expect("validated cutter surface")
                    .exact_data()
                else {
                    return None;
                };
                (compare_reals(&origin.z, &Real::one(), crate::STRICT_PREDICATES).value()
                    == Some(Ordering::Equal))
                .then_some(face_id)
            })
            .expect("cutter has an upper coplanar cap");
        let pair = intersect_faces(&tensor, tensor_face, &cutter, cutter_face)
            .unwrap()
            .expect("partial tensor/cutter caps intersect");
        let graph = ArenaSolidIntersectionGraph {
            first_model: tensor.clone(),
            first_solid: solid,
            second_model: cutter,
            second_solid: cutter_solid,
            candidate_pairs: 1,
            broad_phase_rejections: 0,
            exact_disjoint_pairs: 0,
            exact_intersection_pairs: 1,
            unsupported_pairs: 0,
            trimmed_curve_fragments: 0,
            unresolved_trim_pairs: 0,
            intersections: vec![pair],
        };
        let (partitioned, partitions) = graph.partition_first_faces().unwrap();
        let tensor_partition = partitions
            .iter()
            .find(|partition| partition.source_face == tensor_face)
            .expect("graph partitions the partial contained tensor face");
        assert_eq!(tensor_partition.faces.len(), 2);
        assert_eq!(
            compare_reals(
                &partitioned.solid_volume(solid).unwrap(),
                &Real::one(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        partitioned
            .clone()
            .edit()
            .commit()
            .expect("graph partition result revalidates");
    }

    /// Extrude a unit square with the supplied hole loops and replace the top plane
    /// by its affine rational Bézier chart. Require the edited trims to validate.
    fn unit_affine_tensor_cap_with_holes(
        holes: &[Vec<crate::Point2>],
    ) -> (ArenaModel, SolidId, FaceId) {
        let outer = [
            crate::Point2::new(Real::zero(), Real::zero()),
            crate::Point2::new(Real::one(), Real::zero()),
            crate::Point2::new(Real::one(), Real::one()),
            crate::Point2::new(Real::zero(), Real::one()),
        ];
        let (source, solid) =
            crate::construction::extrude_region(&outer, holes, Real::zero(), Real::one()).unwrap();
        let (face, surface, origin, u, v) = source
            .faces()
            .find_map(|(face_id, face)| {
                let surface = source.surface(face.surface()).expect("validated surface");
                let SurfaceExactData::Plane { origin, u, v } = surface.exact_data() else {
                    return None;
                };
                (compare_reals(&origin.z, &Real::one(), crate::STRICT_PREDICATES).value()
                    == Some(Ordering::Equal))
                .then(|| {
                    (
                        face_id,
                        face.surface(),
                        origin.clone(),
                        u.clone(),
                        v.clone(),
                    )
                })
            })
            .expect("unit extrusion has an upper cap");
        let tensor = Surface::rational_bezier(
            vec![
                vec![origin.clone(), origin.clone() + u.clone()],
                vec![origin.clone() + v.clone(), origin + u + v],
            ],
            vec![vec![Real::one(), Real::one()]; 2],
        )
        .expect("affine tensor cap");
        let mut edit = source.edit();
        edit.replace_surface(surface, tensor)
            .expect("replace holed cap surface");
        (
            edit.commit().expect("certified holed tensor cap"),
            solid,
            face,
        )
    }

    /// Place a centered square hole of side 1/2 through the unit extrusion for
    /// partial-coverage tests on a tensor face.
    fn unit_holed_affine_tensor_cap() -> (ArenaModel, SolidId, FaceId) {
        let quarter = (Real::one() / Real::from(4)).unwrap();
        let three_quarters = (Real::from(3) / Real::from(4)).unwrap();
        let hole = vec![
            crate::Point2::new(quarter.clone(), quarter.clone()),
            crate::Point2::new(three_quarters.clone(), quarter.clone()),
            crate::Point2::new(three_quarters.clone(), three_quarters.clone()),
            crate::Point2::new(quarter, three_quarters),
        ];
        unit_affine_tensor_cap_with_holes(&[hole])
    }

    /// Require a nonlinear rational Bézier cut to give one open split of the affine
    /// cap. Check both operand choices for identical output, unit volume and stable
    /// replay.
    #[test]
    fn curved_surface_region_partitions_constant_weight_affine_tensor_from_exact_pcurve() {
        let (tensor, solid, tensor_face) = unit_affine_tensor_cap_with_holes(&[]);
        let quarter = (Real::one() / Real::from(4)).unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        let three_quarters = (Real::from(3) / Real::from(4)).unwrap();
        let curve_start = hypercurve::Point2::new(Real::zero(), quarter);
        let curve_end = hypercurve::Point2::new(Real::one(), three_quarters);
        let curved = Curve2::from(hypercurve::QuadraticBezier2::new(
            curve_start.clone(),
            hypercurve::Point2::new(half, Real::zero()),
            curve_end.clone(),
        ));
        let outer = CurvePath2::try_new(vec![
            curved,
            Curve2::from(
                LineSeg2::try_new(
                    curve_end,
                    hypercurve::Point2::new(Real::one(), Real::from(2)),
                )
                .unwrap(),
            ),
            Curve2::from(
                LineSeg2::try_new(
                    hypercurve::Point2::new(Real::one(), Real::from(2)),
                    hypercurve::Point2::new(Real::zero(), Real::from(2)),
                )
                .unwrap(),
            ),
            Curve2::from(
                LineSeg2::try_new(
                    hypercurve::Point2::new(Real::zero(), Real::from(2)),
                    curve_start,
                )
                .unwrap(),
            ),
        ])
        .unwrap();
        let (plane, plane_face) = crate::construction::planar_face(
            &outer,
            &[],
            p(0, 0, 1),
            crate::Vector3::x(),
            crate::Vector3::y(),
        )
        .unwrap();
        let traces =
            contained_face_boundary_traces_from_plane(&tensor, tensor_face, &plane, plane_face)
                .unwrap()
                .expect("affine tensor inverse of a rational boundary is exact");
        assert_eq!(traces.len(), 1);
        assert_eq!(traces[0].curve().kind(), crate::Curve3Kind::RationalBezier);
        assert!(traces[0].curve().canonical_line().unwrap().is_none());
        assert_eq!(
            traces[0]
                .first_pcurve()
                .materialize()
                .unwrap()
                .curve()
                .family(),
            hypercurve::CurveFamily2::RationalBezier
        );

        let (first, first_partition) = tensor
            .split_face_by_surface_curves(tensor_face, &traces, SurfaceIntersectionOperand::First)
            .unwrap();
        let (second, second_partition) = tensor
            .split_face_by_surface_curves(tensor_face, &traces, SurfaceIntersectionOperand::Second)
            .unwrap();
        assert_eq!(first_partition.faces.len(), 2);
        assert_eq!(second_partition.faces.len(), 2);
        assert!(matches!(
            first_partition.traces[0].splits.as_slice(),
            [crate::ArenaSurfaceCurveFaceSplit::Open(_)]
        ));
        assert_eq!(first.to_json().unwrap(), second.to_json().unwrap());
        assert_eq!(
            compare_reals(
                &first.solid_volume(solid).unwrap(),
                &Real::one(),
                crate::STRICT_PREDICATES,
            )
            .value(),
            Some(Ordering::Equal)
        );
        let json = first.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Recover quartic rational Bézier pcurves for projective Bézier and
    /// native-domain NURBS charts. Reject endpoint-preserving forgeries and require
    /// both operand choices to agree on the two-face split.
    #[test]
    fn curved_region_partitions_mobius_reparameterized_affine_tensor_exactly() {
        let (tensor, tensor_face) = crate::construction::rational_bezier_patch(
            vec![vec![p(0, 0, 1), p(1, 0, 1)], vec![p(0, 1, 1), p(1, 1, 1)]],
            vec![
                vec![Real::one(), Real::from(2)],
                vec![Real::from(3), Real::from(6)],
            ],
        )
        .unwrap();

        let quarter = (Real::one() / Real::from(4)).unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        let three_quarters = (Real::from(3) / Real::from(4)).unwrap();
        let curve_start = hypercurve::Point2::new(Real::zero(), quarter);
        let curve_end = hypercurve::Point2::new(Real::one(), three_quarters);
        let outer = CurvePath2::try_new(vec![
            Curve2::from(hypercurve::QuadraticBezier2::new(
                curve_start.clone(),
                hypercurve::Point2::new(half, Real::zero()),
                curve_end.clone(),
            )),
            Curve2::from(
                LineSeg2::try_new(
                    curve_end,
                    hypercurve::Point2::new(Real::one(), Real::from(2)),
                )
                .unwrap(),
            ),
            Curve2::from(
                LineSeg2::try_new(
                    hypercurve::Point2::new(Real::one(), Real::from(2)),
                    hypercurve::Point2::new(Real::zero(), Real::from(2)),
                )
                .unwrap(),
            ),
            Curve2::from(
                LineSeg2::try_new(
                    hypercurve::Point2::new(Real::zero(), Real::from(2)),
                    curve_start,
                )
                .unwrap(),
            ),
        ])
        .unwrap();
        let (plane, plane_face) = crate::construction::planar_face(
            &outer,
            &[],
            p(0, 0, 1),
            crate::Vector3::x(),
            crate::Vector3::y(),
        )
        .unwrap();
        let traces =
            contained_face_boundary_traces_from_plane(&tensor, tensor_face, &plane, plane_face)
                .unwrap()
                .expect("degree-one projective tensor inverse is Möbius-rational");
        assert_eq!(traces.len(), 1);
        assert_eq!(traces[0].curve().kind(), crate::Curve3Kind::RationalBezier);
        let materialized = traces[0].first_pcurve().materialize().unwrap();
        let Some(hypercurve::CurveGeometry2::RationalBezier(inverse)) =
            materialized.curve().geometry()
        else {
            panic!("Möbius inverse retains a rational Bézier pcurve");
        };
        assert_eq!(inverse.degree(), 4);
        let mut forged_controls = inverse.affine_control_points().unwrap().to_vec();
        forged_controls[2] = hypercurve::Point2::new(
            forged_controls[2].x() + (Real::one() / Real::from(100)).unwrap(),
            forged_controls[2].y().clone(),
        );
        let forged = Curve2::from(
            RationalBezier2::try_new(forged_controls, inverse.weights().to_vec()).unwrap(),
        );
        let forged_trace = SurfaceIntersectionCurve::from_exact_pcurves(
            traces[0].curve().clone(),
            forged.clone(),
            forged,
        )
        .unwrap();
        assert!(
            tensor
                .split_face_by_surface_curves(
                    tensor_face,
                    &[forged_trace],
                    SurfaceIntersectionOperand::First,
                )
                .is_err(),
            "an endpoint-preserving Möbius inverse forgery must not publish"
        );
        let (first_operand, first_partition) = tensor
            .split_face_by_surface_curves(tensor_face, &traces, SurfaceIntersectionOperand::First)
            .unwrap();
        let (second_operand, second_partition) = tensor
            .split_face_by_surface_curves(tensor_face, &traces, SurfaceIntersectionOperand::Second)
            .unwrap();
        assert_eq!(first_partition.faces.len(), 2);
        assert_eq!(second_partition.faces.len(), 2);
        assert_eq!(
            first_operand.to_json().unwrap(),
            second_operand.to_json().unwrap()
        );

        let (partitioned, partition) =
            partition_contained_face_by_plane_region(&tensor, tensor_face, &plane, plane_face)
                .unwrap()
                .expect("Möbius inverse pcurve partitions the projective tensor");
        assert_eq!(partition.faces.len(), 2);
        let json = partitioned.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );

        let (nurbs, nurbs_face) = crate::construction::nurbs_patch(
            1,
            1,
            vec![vec![p(0, 0, 1), p(1, 0, 1)], vec![p(0, 1, 1), p(1, 1, 1)]],
            vec![
                vec![Real::one(), Real::from(2)],
                vec![Real::from(3), Real::from(6)],
            ],
            vec![Real::from(2), Real::from(2), Real::from(5), Real::from(5)],
            vec![Real::from(-3), Real::from(-3), Real::from(7), Real::from(7)],
        )
        .unwrap();
        let nurbs_traces =
            contained_face_boundary_traces_from_plane(&nurbs, nurbs_face, &plane, plane_face)
                .unwrap()
                .expect("degree-one projective NURBS inverse is Möbius-rational");
        assert_eq!(nurbs_traces.len(), 1);
        let native = nurbs_traces[0].first_pcurve().materialize().unwrap();
        let Some(hypercurve::CurveGeometry2::RationalBezier(native_inverse)) =
            native.curve().geometry()
        else {
            panic!("native-domain Möbius inverse retains a rational Bézier pcurve");
        };
        assert_eq!(native_inverse.degree(), 4);
        let mut forged_controls = native_inverse.affine_control_points().unwrap().to_vec();
        forged_controls[2] = hypercurve::Point2::new(
            forged_controls[2].x() + (Real::one() / Real::from(100)).unwrap(),
            forged_controls[2].y().clone(),
        );
        let forged = Curve2::from(
            RationalBezier2::try_new(forged_controls, native_inverse.weights().to_vec()).unwrap(),
        );
        let forged_trace = SurfaceIntersectionCurve::from_exact_pcurves(
            nurbs_traces[0].curve().clone(),
            forged.clone(),
            forged,
        )
        .unwrap();
        assert!(
            nurbs
                .split_face_by_surface_curves(
                    nurbs_face,
                    &[forged_trace],
                    SurfaceIntersectionOperand::First,
                )
                .is_err(),
            "an endpoint-preserving native-domain Möbius inverse forgery must not publish"
        );
        let (first_nurbs, first_nurbs_partition) = nurbs
            .split_face_by_surface_curves(
                nurbs_face,
                &nurbs_traces,
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        let (second_nurbs, second_nurbs_partition) = nurbs
            .split_face_by_surface_curves(
                nurbs_face,
                &nurbs_traces,
                SurfaceIntersectionOperand::Second,
            )
            .unwrap();
        assert_eq!(first_nurbs_partition.faces.len(), 2);
        assert_eq!(second_nurbs_partition.faces.len(), 2);
        assert_eq!(
            first_nurbs.to_json().unwrap(),
            second_nurbs.to_json().unwrap()
        );
        let (partitioned_nurbs, contained_nurbs_partition) =
            partition_contained_face_by_plane_region(&nurbs, nurbs_face, &plane, plane_face)
                .unwrap()
                .expect("native-domain Möbius pcurve partitions the NURBS tensor");
        assert_eq!(contained_nurbs_partition.faces.len(), 2);
        let json = partitioned_nurbs.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Keep a curved NURBS boundary in its native spatial family when partitioning
    /// the affine NURBS cap. Check two descendants, unit volume and stable replay.
    #[test]
    fn curved_nurbs_region_partitions_constant_weight_affine_nurbs_tensor() {
        let (source, solid, tensor_face) = unit_affine_tensor_cap_with_holes(&[]);
        let source_surface = source.face(tensor_face).unwrap().surface();
        let tensor_surface = Surface::nurbs(
            1,
            1,
            vec![vec![p(0, 0, 1), p(1, 0, 1)], vec![p(0, 1, 1), p(1, 1, 1)]],
            vec![vec![Real::one(), Real::one()]; 2],
            vec![Real::zero(), Real::zero(), Real::one(), Real::one()],
            vec![Real::zero(), Real::zero(), Real::one(), Real::one()],
        )
        .unwrap();
        let mut edit = source.edit();
        edit.replace_surface(source_surface, tensor_surface)
            .unwrap();
        let tensor = edit.commit().unwrap();

        let quarter = (Real::one() / Real::from(4)).unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        let three_quarters = (Real::from(3) / Real::from(4)).unwrap();
        let curve_start = hypercurve::Point2::new(Real::zero(), quarter);
        let curve_end = hypercurve::Point2::new(Real::one(), three_quarters);
        let curved = Curve2::try_nurbs(
            2,
            vec![
                curve_start.clone(),
                hypercurve::Point2::new(half, Real::zero()),
                curve_end.clone(),
            ],
            vec![Real::one(), Real::from(2), Real::one()],
            vec![
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::one(),
                Real::one(),
                Real::one(),
            ],
        )
        .unwrap();
        let outer = CurvePath2::try_new(vec![
            curved,
            Curve2::from(
                LineSeg2::try_new(
                    curve_end,
                    hypercurve::Point2::new(Real::one(), Real::from(2)),
                )
                .unwrap(),
            ),
            Curve2::from(
                LineSeg2::try_new(
                    hypercurve::Point2::new(Real::one(), Real::from(2)),
                    hypercurve::Point2::new(Real::zero(), Real::from(2)),
                )
                .unwrap(),
            ),
            Curve2::from(
                LineSeg2::try_new(
                    hypercurve::Point2::new(Real::zero(), Real::from(2)),
                    curve_start,
                )
                .unwrap(),
            ),
        ])
        .unwrap();
        let (plane, plane_face) = crate::construction::planar_face(
            &outer,
            &[],
            p(0, 0, 1),
            crate::Vector3::x(),
            crate::Vector3::y(),
        )
        .unwrap();
        let traces =
            contained_face_boundary_traces_from_plane(&tensor, tensor_face, &plane, plane_face)
                .unwrap()
                .expect("affine NURBS tensor inverse of a NURBS boundary is exact");
        assert_eq!(traces.len(), 1);
        assert_eq!(traces[0].curve().kind(), crate::Curve3Kind::Nurbs);
        let (partitioned, partition) =
            partition_contained_face_by_plane_region(&tensor, tensor_face, &plane, plane_face)
                .unwrap()
                .expect("public contained-region partition is exact");
        assert_eq!(partition.faces.len(), 2);
        assert_eq!(
            compare_reals(
                &partitioned.solid_volume(solid).unwrap(),
                &Real::one(),
                crate::STRICT_PREDICATES,
            )
            .value(),
            Some(Ordering::Equal)
        );
        let json = partitioned.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Lift two semicircles through a sheared planar chart to one NURBS trace on the
    /// tensor cap. Check the NURBS pcurve, two resulting faces, volume and replay.
    #[test]
    fn circular_parameter_region_partitions_elliptic_tensor_boundary_as_exact_nurbs() {
        let (tensor, solid, tensor_face) = unit_affine_tensor_cap_with_holes(&[]);
        let radius = (Real::one() / Real::from(8)).unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        let center = hypercurve::Point2::new(half.clone(), half.clone());
        let right = hypercurve::Point2::new(&half + &radius, half.clone());
        let left = hypercurve::Point2::new(&half - &radius, half.clone());
        let outer = CurvePath2::try_new(vec![
            Curve2::from(
                hypercurve::CircularArc2::try_from_center(
                    right.clone(),
                    left.clone(),
                    center.clone(),
                    false,
                )
                .unwrap(),
            ),
            Curve2::from(
                hypercurve::CircularArc2::try_from_center(left, right, center, false).unwrap(),
            ),
        ])
        .unwrap();
        let (plane, plane_face) = crate::construction::planar_face(
            &outer,
            &[],
            p(0, 0, 1),
            crate::Vector3::x(),
            crate::Vector3::new([half, Real::one(), Real::zero()]),
        )
        .unwrap();
        let traces =
            contained_face_boundary_traces_from_plane(&tensor, tensor_face, &plane, plane_face)
                .unwrap()
                .expect("circular planar boundary promotes to exact rational spans");
        assert_eq!(traces.len(), 1);
        assert_eq!(traces[0].curve().kind(), crate::Curve3Kind::Nurbs);
        assert_eq!(
            traces[0]
                .first_pcurve()
                .materialize()
                .unwrap()
                .curve()
                .family(),
            hypercurve::CurveFamily2::Nurbs
        );
        let (partitioned, partition) =
            partition_contained_face_by_plane_region(&tensor, tensor_face, &plane, plane_face)
                .unwrap()
                .expect("circular region partitions the affine tensor");
        assert_eq!(partition.faces.len(), 2);
        assert_eq!(
            compare_reals(
                &partitioned.solid_volume(solid).unwrap(),
                &Real::one(),
                crate::STRICT_PREDICATES,
            )
            .value(),
            Some(Ordering::Equal)
        );
        let json = partitioned.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Combine a closed boundary of mixed spline degrees into one NURBS trace with a
    /// cubic pcurve. Check the two-face partition, unit volume and stable replay.
    #[test]
    fn mixed_degree_closed_spline_region_normalizes_to_one_exact_nurbs_trace() {
        let (tensor, solid, tensor_face) = unit_affine_tensor_cap_with_holes(&[]);
        let quarter = (Real::one() / Real::from(4)).unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        let three_quarters = (Real::from(3) / Real::from(4)).unwrap();
        let third = (Real::one() / Real::from(3)).unwrap();
        let two_thirds = (Real::from(2) / Real::from(3)).unwrap();
        let start = hypercurve::Point2::new(quarter.clone(), half.clone());
        let end = hypercurve::Point2::new(three_quarters.clone(), half.clone());
        let upper = Curve2::from(hypercurve::QuadraticBezier2::new(
            start.clone(),
            hypercurve::Point2::new(half.clone(), three_quarters),
            end.clone(),
        ));
        let lower = Curve2::try_nurbs(
            3,
            vec![
                end,
                hypercurve::Point2::new(two_thirds, quarter.clone()),
                hypercurve::Point2::new(third, quarter),
                start,
            ],
            vec![Real::one(), Real::from(2), Real::from(2), Real::one()],
            vec![
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::one(),
                Real::one(),
                Real::one(),
                Real::one(),
            ],
        )
        .unwrap();
        let outer = CurvePath2::try_new(vec![upper, lower]).unwrap();
        let (plane, plane_face) = crate::construction::planar_face(
            &outer,
            &[],
            p(0, 0, 1),
            crate::Vector3::x(),
            crate::Vector3::new([
                (Real::one() / Real::from(4)).unwrap(),
                Real::one(),
                Real::zero(),
            ]),
        )
        .unwrap();
        let traces =
            contained_face_boundary_traces_from_plane(&tensor, tensor_face, &plane, plane_face)
                .unwrap()
                .expect("mixed exact spline boundary is representable");
        assert_eq!(traces.len(), 1);
        assert_eq!(traces[0].curve().kind(), crate::Curve3Kind::Nurbs);
        let materialized = traces[0].first_pcurve().materialize().unwrap();
        assert_eq!(
            materialized.curve().family(),
            hypercurve::CurveFamily2::Nurbs
        );
        let Some(hypercurve::CurveGeometry2::Nurbs(closed)) = materialized.curve().geometry()
        else {
            unreachable!("closed mixed spline trace was just proved to be NURBS");
        };
        assert_eq!(closed.degree(), 3);

        let (partitioned, partition) =
            partition_contained_face_by_plane_region(&tensor, tensor_face, &plane, plane_face)
                .unwrap()
                .expect("mixed exact spline loop partitions the affine tensor");
        assert_eq!(partition.faces.len(), 2);
        assert_eq!(
            compare_reals(
                &partitioned.solid_volume(solid).unwrap(),
                &Real::one(),
                crate::STRICT_PREDICATES,
            )
            .value(),
            Some(Ordering::Equal)
        );
        let json = partitioned.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Split across a square hole with two straight Bézier bridges. Require identical
    /// encoding across operand and trace orders and preserve the perforated volume of
    /// `3/4` through partitioning.
    #[test]
    fn partial_surface_region_partitions_holed_affine_tensor_into_exact_fragments() {
        let (tensor, solid, tensor_face) = unit_holed_affine_tensor_cap();
        let half = (Real::one() / Real::from(2)).unwrap();
        let points = [
            hypercurve::Point2::new(half.clone(), Real::from(-1)),
            hypercurve::Point2::new(Real::from(2), Real::from(-1)),
            hypercurve::Point2::new(Real::from(2), Real::from(2)),
            hypercurve::Point2::new(half, Real::from(2)),
        ];
        let outer = CurvePath2::try_new(
            (0..points.len())
                .map(|index| {
                    Curve2::from(
                        LineSeg2::try_new(
                            points[index].clone(),
                            points[(index + 1) % points.len()].clone(),
                        )
                        .unwrap(),
                    )
                })
                .collect(),
        )
        .unwrap();
        let (plane, plane_face) = crate::construction::planar_face(
            &outer,
            &[],
            p(0, 0, 1),
            crate::Vector3::x(),
            crate::Vector3::y(),
        )
        .unwrap();
        let traces =
            contained_face_boundary_traces_from_plane(&tensor, tensor_face, &plane, plane_face)
                .unwrap()
                .expect("holed tensor inverse pcurves are represented");
        assert_eq!(traces.len(), 2);
        assert!(traces.iter().all(|trace| {
            trace.curve().kind() == crate::Curve3Kind::RationalBezier
                && trace.curve().canonical_line().unwrap().is_some()
        }));

        let (first, first_partition) = tensor
            .split_face_by_surface_curves(tensor_face, &traces, SurfaceIntersectionOperand::First)
            .unwrap();
        let (second, second_partition) = tensor
            .split_face_by_surface_curves(tensor_face, &traces, SurfaceIntersectionOperand::Second)
            .unwrap();
        let reversed = traces
            .iter()
            .rev()
            .map(SurfaceIntersectionCurve::reversed)
            .collect::<Result<Vec<_>, _>>()
            .unwrap();
        let (reordered, reordered_partition) = tensor
            .split_face_by_surface_curves(tensor_face, &reversed, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(first_partition.faces.len(), 2);
        assert_eq!(second_partition.faces.len(), 2);
        assert_eq!(reordered_partition.faces.len(), 2);
        assert!(first_partition.traces.iter().all(|trace| {
            matches!(
                trace.splits.as_slice(),
                [crate::ArenaSurfaceCurveFaceSplit::Bridge(_)]
            )
        }));
        assert_eq!(first.to_json().unwrap(), second.to_json().unwrap());
        assert_eq!(first.to_json().unwrap(), reordered.to_json().unwrap());
        assert_eq!(
            compare_reals(
                &first.solid_volume(solid).unwrap(),
                &(Real::from(3) / Real::from(4)).unwrap(),
                crate::STRICT_PREDICATES,
            )
            .value(),
            Some(Ordering::Equal)
        );
        let json = first.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Cross one of two holes with a pair of bridges. Count exactly one remaining
    /// inner wire across the two descendants and check volume and replay.
    #[test]
    fn paired_bridge_partition_assigns_uncrossed_holes_to_one_exact_descendant() {
        let eighth = (Real::one() / Real::from(8)).unwrap();
        let quarter = (Real::one() / Real::from(4)).unwrap();
        let three_eighths = (Real::from(3) / Real::from(8)).unwrap();
        let five_eighths = (Real::from(5) / Real::from(8)).unwrap();
        let three_quarters = (Real::from(3) / Real::from(4)).unwrap();
        let seven_eighths = (Real::from(7) / Real::from(8)).unwrap();
        let crossed = vec![
            crate::Point2::new(eighth.clone(), quarter.clone()),
            crate::Point2::new(three_eighths.clone(), quarter.clone()),
            crate::Point2::new(three_eighths, three_quarters.clone()),
            crate::Point2::new(eighth, three_quarters.clone()),
        ];
        let residual = vec![
            crate::Point2::new(five_eighths.clone(), quarter.clone()),
            crate::Point2::new(seven_eighths.clone(), quarter),
            crate::Point2::new(seven_eighths, three_quarters.clone()),
            crate::Point2::new(five_eighths, three_quarters),
        ];
        let (tensor, solid, tensor_face) = unit_affine_tensor_cap_with_holes(&[crossed, residual]);
        let cut = (Real::one() / Real::from(4)).unwrap();
        let points = [
            hypercurve::Point2::new(cut.clone(), Real::from(-1)),
            hypercurve::Point2::new(Real::from(2), Real::from(-1)),
            hypercurve::Point2::new(Real::from(2), Real::from(2)),
            hypercurve::Point2::new(cut, Real::from(2)),
        ];
        let outer = CurvePath2::try_new(
            (0..points.len())
                .map(|index| {
                    Curve2::from(
                        LineSeg2::try_new(
                            points[index].clone(),
                            points[(index + 1) % points.len()].clone(),
                        )
                        .unwrap(),
                    )
                })
                .collect(),
        )
        .unwrap();
        let (plane, plane_face) = crate::construction::planar_face(
            &outer,
            &[],
            p(0, 0, 1),
            crate::Vector3::x(),
            crate::Vector3::y(),
        )
        .unwrap();
        let traces =
            contained_face_boundary_traces_from_plane(&tensor, tensor_face, &plane, plane_face)
                .unwrap()
                .expect("one crossed and one residual hole are represented");
        assert_eq!(traces.len(), 2);
        let (partitioned, partition) = tensor
            .split_face_by_surface_curves(tensor_face, &traces, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(partition.faces.len(), 2);
        assert_eq!(
            partition
                .faces
                .iter()
                .map(|face| partitioned.face(*face).unwrap().inner().len())
                .sum::<usize>(),
            1
        );
        assert_eq!(
            compare_reals(
                &partitioned.solid_volume(solid).unwrap(),
                &(Real::from(3) / Real::from(4)).unwrap(),
                crate::STRICT_PREDICATES,
            )
            .value(),
            Some(Ordering::Equal)
        );
        let json = partitioned.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Thread two holes with three bridges sharing one split record. Check wire
    /// compaction, two hole-free faces and stable output across operand and trace
    /// orders, then validate volume and replay.
    #[test]
    fn bridge_cycle_compacts_two_crossed_holes_into_two_exact_descendants() {
        let eighth = (Real::one() / Real::from(8)).unwrap();
        let quarter = (Real::one() / Real::from(4)).unwrap();
        let three_eighths = (Real::from(3) / Real::from(8)).unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        let five_eighths = (Real::from(5) / Real::from(8)).unwrap();
        let three_quarters = (Real::from(3) / Real::from(4)).unwrap();
        let seven_eighths = (Real::from(7) / Real::from(8)).unwrap();
        let lower = vec![
            crate::Point2::new(quarter.clone(), eighth.clone()),
            crate::Point2::new(three_quarters.clone(), eighth),
            crate::Point2::new(three_quarters.clone(), three_eighths.clone()),
            crate::Point2::new(quarter.clone(), three_eighths),
        ];
        let upper = vec![
            crate::Point2::new(quarter.clone(), five_eighths.clone()),
            crate::Point2::new(three_quarters.clone(), five_eighths),
            crate::Point2::new(three_quarters, seven_eighths.clone()),
            crate::Point2::new(quarter, seven_eighths),
        ];
        let (tensor, solid, tensor_face) = unit_affine_tensor_cap_with_holes(&[lower, upper]);
        let points = [
            hypercurve::Point2::new(half.clone(), Real::from(-1)),
            hypercurve::Point2::new(Real::from(2), Real::from(-1)),
            hypercurve::Point2::new(Real::from(2), Real::from(2)),
            hypercurve::Point2::new(half, Real::from(2)),
        ];
        let outer = CurvePath2::try_new(
            (0..points.len())
                .map(|index| {
                    Curve2::from(
                        LineSeg2::try_new(
                            points[index].clone(),
                            points[(index + 1) % points.len()].clone(),
                        )
                        .unwrap(),
                    )
                })
                .collect(),
        )
        .unwrap();
        let (plane, plane_face) = crate::construction::planar_face(
            &outer,
            &[],
            p(0, 0, 1),
            crate::Vector3::x(),
            crate::Vector3::y(),
        )
        .unwrap();
        let traces =
            contained_face_boundary_traces_from_plane(&tensor, tensor_face, &plane, plane_face)
                .unwrap()
                .expect("one support threading two holes is represented");
        assert_eq!(traces.len(), 3);

        let (first, first_partition) = tensor
            .split_face_by_surface_curves(tensor_face, &traces, SurfaceIntersectionOperand::First)
            .unwrap();
        let (second, second_partition) = tensor
            .split_face_by_surface_curves(tensor_face, &traces, SurfaceIntersectionOperand::Second)
            .unwrap();
        let reversed = traces
            .iter()
            .rev()
            .map(SurfaceIntersectionCurve::reversed)
            .collect::<Result<Vec<_>, _>>()
            .unwrap();
        let (reordered, reordered_partition) = tensor
            .split_face_by_surface_curves(tensor_face, &reversed, SurfaceIntersectionOperand::First)
            .unwrap();
        for partition in [&first_partition, &second_partition, &reordered_partition] {
            assert_eq!(partition.faces.len(), 2);
            let shared = &partition.traces[0].splits[0].bridge().unwrap().face;
            assert!(partition.traces.iter().all(|trace| {
                std::sync::Arc::ptr_eq(shared, &trace.splits[0].bridge().unwrap().face)
            }));
            assert!(partition.traces.iter().all(|trace| {
                let [split] = trace.splits.as_slice() else {
                    return false;
                };
                split.bridge().is_some_and(|bridge| {
                    bridge.face.edges.len() == 3
                        && bridge
                            .face
                            .wire_remap
                            .iter()
                            .filter(|wire| wire.is_none())
                            .count()
                            == 1
                })
            }));
        }
        assert_eq!(first.to_json().unwrap(), second.to_json().unwrap());
        assert_eq!(first.to_json().unwrap(), reordered.to_json().unwrap());
        assert_eq!(first.counts().wires + 1, tensor.counts().wires);
        assert_eq!(
            first_partition
                .faces
                .iter()
                .map(|face| first.face(*face).unwrap().inner().len())
                .sum::<usize>(),
            0
        );
        assert_eq!(
            compare_reals(
                &first.solid_volume(solid).unwrap(),
                &(Real::from(3) / Real::from(4)).unwrap(),
                crate::STRICT_PREDICATES,
            )
            .value(),
            Some(Ordering::Equal)
        );
        let json = first.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Rotate by an exact orthonormal frame and place the lowest corner of
    /// a unit cube at height (z_translation_numerator − 12)/25.
    fn rational_corner_transform(z_translation_numerator: i32) -> Matrix4 {
        let fraction = |numerator: i32| {
            (Real::from(numerator) / Real::from(25)).expect("nonzero rational denominator")
        };
        Matrix4::affine_orthonormal(
            [
                [fraction(9), fraction(-12), fraction(20)],
                [fraction(20), fraction(15), Real::zero()],
                [fraction(-12), fraction(16), fraction(15)],
            ],
            [fraction(16), fraction(5), fraction(z_translation_numerator)],
        )
    }

    /// Require at least one result solid and compare the sum of certified component
    /// volumes with the integer expectation under the test oracle policy.
    fn assert_volume(result: ArenaBooleanResult, expected: i32) {
        let (model, solids) = match result {
            ArenaBooleanResult::Solid { model, solid } => (model, vec![solid]),
            ArenaBooleanResult::Solids { model, solids } => (model, solids),
            ArenaBooleanResult::Empty => panic!("expected nonempty Boolean solid"),
        };
        let volume = solids
            .into_iter()
            .map(|solid| model.solid_volume(solid).unwrap())
            .fold(Real::zero(), |sum, volume| sum + volume);
        assert_eq!(
            compare_reals(&volume, &Real::from(expected), crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
    }
    /// Distinguish a complete circular carrier from an isolated point of tangency for
    /// whole spheres. Check graph accounting for the crossing and retention of the
    /// tangent pair.
    #[test]
    fn intersection_graph_retains_exact_sphere_carrier_intersections() {
        let (first, first_solid) = crate::construction::sphere(Real::from(2)).unwrap();
        let (second, second_solid) = crate::construction::sphere(Real::from(2)).unwrap();
        let second = second
            .transformed(&crate::Matrix4::affine_translation([
                Real::from(2),
                Real::zero(),
                Real::zero(),
            ]))
            .unwrap();

        let graph = intersection_graph(&first, first_solid, &second, second_solid).unwrap();
        assert_eq!(graph.candidate_pairs(), 1);
        assert_eq!(graph.broad_phase_rejections(), 0);
        assert_eq!(graph.exact_disjoint_pairs(), 0);
        assert_eq!(graph.exact_intersection_pairs(), 1);
        assert_eq!(graph.unsupported_pairs(), 0);
        assert_eq!(graph.intersections().len(), 1);
        assert!(matches!(
            graph.intersections()[0].relation(),
            FacePairRelation::Exact(SurfaceSurfaceIntersection::Circle(_))
        ));
        assert!(matches!(
            graph.intersections()[0].trim(),
            FacePairTrim::CompleteCarrier
        ));

        let tangent = second
            .transformed(&crate::Matrix4::affine_translation([
                Real::from(2),
                Real::zero(),
                Real::zero(),
            ]))
            .unwrap();
        let graph = intersection_graph(&first, first_solid, &tangent, second_solid).unwrap();
        assert_eq!(graph.broad_phase_rejections(), 0);
        assert!(matches!(
            graph.intersections()[0].relation(),
            FacePairRelation::Exact(SurfaceSurfaceIntersection::Point(_))
        ));
        assert!(matches!(
            graph.intersections()[0].trim(),
            FacePairTrim::PointContact(_)
        ));
    }

    /// Reassemble a latitude from two halves in the sphere chart. The
    /// midpoint alone cannot distinguish t from τ − t. At π/2 their
    /// images have opposite y coordinates. A planar projection also has
    /// equal v at each half's endpoints without being a latitude line.
    #[test]
    fn joined_latitude_preserves_the_sphere_longitude() {
        use crate::Vector3;
        let sphere = Surface::sphere(
            p(0, 0, 0),
            Vector3::x(),
            -Vector3::y(),
            -Vector3::z(),
            2.into(),
        )
        .unwrap();
        let other = Surface::sphere(
            p(0, 0, 2),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            2.into(),
        )
        .unwrap();
        let plane = Surface::plane(p(0, 0, 1), Vector3::x(), Vector3::y()).unwrap();
        for source in [&other, &plane] {
            let SurfaceSurfaceIntersection::Curve(trace) =
                source.intersect_surface(&sphere).unwrap()
            else {
                panic!("expected an axial latitude");
            };
            let operand = SurfaceIntersectionOperand::Second;
            let shifted = trace
                .translated_iso_pcurve(operand, &Real::tau(), &Real::zero())
                .unwrap();
            let mismatched = [
                trace.subcurve(&Real::zero(), &Real::pi()).unwrap(),
                shifted.subcurve(&Real::pi(), &Real::tau()).unwrap(),
            ];
            assert!(
                SurfaceIntersectionCurve::joined_latitude(
                    trace.curve().clone(),
                    &mismatched,
                    operand
                )
                .unwrap()
                .is_none()
            );
            for trace in [trace.as_ref(), &shifted] {
                let pieces = vec![
                    trace.subcurve(&Real::pi(), &Real::tau()).unwrap(),
                    trace
                        .subcurve(&Real::zero(), &Real::pi())
                        .unwrap()
                        .reversed()
                        .unwrap(),
                ];
                let joined =
                    coalesce_circle_traces(&sphere, pieces, SurfaceIntersectionOperand::Second)
                        .unwrap();
                let [circle] = joined.as_slice() else {
                    panic!("expected a full turn")
                };
                assert!(!circle.first_pcurve().is_available());
                assert!(!circle.has_image_certificate(SurfaceIntersectionOperand::First));
                assert!(circle.has_image_certificate(SurfaceIntersectionOperand::Second));
                for t in [
                    Real::zero(),
                    (Real::pi() / Real::from(2)).unwrap(),
                    Real::pi(),
                    Real::tau(),
                ] {
                    let parameter = t.clone().into();
                    let uv = circle.second_pcurve().point_at(&parameter).unwrap();
                    assert_eq!(uv, trace.second_pcurve().point_at(&parameter).unwrap());
                    let expected = trace.curve().evaluate_real(&t).unwrap();
                    assert!(
                        points_exactly_equal(&circle.curve().evaluate_real(&t).unwrap(), &expected)
                            .unwrap()
                    );
                    let actual = sphere
                        .evaluate_real(&crate::geometry::represented_test_surface_parameter(uv))
                        .unwrap();
                    assert_eq!(
                        point3_equal(&actual, &expected, crate::STRICT_PREDICATES).value(),
                        Some(true)
                    );
                }
            }
        }
    }

    /// Replay the common latitude on both axial spheres and split each into two faces
    /// without changing volume. Mirroring the second chart must reverse its longitude
    /// from τ to zero.
    #[test]
    fn axial_sphere_graph_partitions_both_whole_faces_from_retained_pcurves() {
        let (first, first_solid) = crate::construction::sphere(Real::from(2)).unwrap();
        let (second, second_solid) = crate::construction::sphere(Real::from(2)).unwrap();
        let second = second
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                Real::from(2),
            ]))
            .unwrap();
        let graph = intersection_graph(&first, first_solid, &second, second_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let pair = &graph.intersections()[0];
        let FacePairRelation::Exact(SurfaceSurfaceIntersection::Curve(curve)) = pair.relation()
        else {
            panic!("axial spheres must retain one exact two-pcurve circle");
        };
        let FacePairTrim::SurfaceCurveFragments(fragments) = pair.trim() else {
            panic!("whole spheres must retain the complete parameterized circle");
        };
        assert_eq!(fragments.len(), 1);
        assert_surface_fragment_replays(
            &fragments[0],
            face_surface(&first, pair.first_face()),
            face_surface(&second, pair.second_face()),
        );
        assert!(curve.first_pcurve().materialize().is_ok());
        assert!(curve.second_pcurve().materialize().is_ok());

        let (partitioned_first, first_partitions) = graph.partition_first_faces().unwrap();
        let (partitioned_second, second_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(first_partitions.len(), 1);
        assert_eq!(second_partitions.len(), 1);
        assert_eq!(first_partitions[0].traces.len(), 1);
        assert_eq!(second_partitions[0].traces.len(), 1);
        assert_eq!(partitioned_first.faces().count(), 2);
        assert_eq!(partitioned_second.faces().count(), 2);
        let expected_volume = (Real::from(32) * Real::pi() / Real::from(3)).unwrap();
        assert_eq!(
            compare_reals(
                &partitioned_first.solid_volume(first_solid).unwrap(),
                &expected_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                &partitioned_second.solid_volume(second_solid).unwrap(),
                &expected_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let (mirrored, mirrored_solid) = crate::construction::sphere(Real::from(2)).unwrap();
        let mirrored = mirrored
            .transformed(&Matrix4::affine_orthonormal(
                [
                    [Real::one(), Real::zero(), Real::zero()],
                    [Real::zero(), -Real::one(), Real::zero()],
                    [Real::zero(), Real::zero(), -Real::one()],
                ],
                [Real::zero(), Real::zero(), Real::from(2)],
            ))
            .unwrap();
        let mirrored_graph =
            intersection_graph(&first, first_solid, &mirrored, mirrored_solid).unwrap();
        let mirrored_pair = &mirrored_graph.intersections()[0];
        let FacePairRelation::Exact(SurfaceSurfaceIntersection::Curve(mirrored_curve)) =
            mirrored_pair.relation()
        else {
            panic!("mirrored axial spheres must retain one exact curve");
        };
        let second_pcurve = mirrored_curve.second_pcurve().materialize().unwrap();
        assert_eq!(
            second_pcurve
                .curve()
                .start()
                .coordinates()
                .expect("native fixture endpoint")
                .x(),
            &Real::tau()
        );
        assert_eq!(
            second_pcurve
                .curve()
                .end()
                .coordinates()
                .expect("native fixture endpoint")
                .x(),
            &Real::zero()
        );
        let (partitioned_mirrored, mirrored_partitions) =
            mirrored_graph.partition_second_faces().unwrap();
        assert_eq!(mirrored_partitions.len(), 1);
        assert_eq!(partitioned_mirrored.faces().count(), 2);
        assert_eq!(
            compare_reals(
                &partitioned_mirrored.solid_volume(mirrored_solid).unwrap(),
                &expected_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Stitch two spherical caps to a cylinder band from eight fragments. Check both
    /// charts, partition volumes, surface area, membership at the joint and volume
    /// under replay, operand reversal and rigid motion.
    #[test]
    fn coaxial_sphere_cylinder_intersection_stitches_exact_mixed_shell() {
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(3)).unwrap();
        let (cylinder, cylinder_solid) =
            crate::construction::cylinder(Real::from(2), Real::from(6)).unwrap();
        let cylinder = cylinder
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                -Real::from(3),
            ]))
            .unwrap();
        let graph = intersection_graph(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap();
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match pair.trim() {
                FacePairTrim::SurfaceCurveFragments(fragments) => Some(fragments),
                _ => None,
            })
            .flatten()
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 8);
        assert!(retained.iter().all(|trace| {
            trace.first_pcurve().materialize().is_ok()
                && trace.second_pcurve().materialize().is_ok()
        }));

        let (partitioned_sphere, sphere_partitions) = graph.partition_first_faces().unwrap();
        assert_eq!(sphere_partitions.len(), 1);
        assert_eq!(sphere_partitions[0].traces.len(), 2);
        assert_eq!(
            compare_reals(
                &partitioned_sphere.solid_volume(sphere_solid).unwrap(),
                &sphere.solid_volume(sphere_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let sphere_json = partitioned_sphere.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&sphere_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            sphere_json
        );

        let (partitioned_cylinder, cylinder_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(cylinder_partitions.len(), 4);
        assert!(
            cylinder_partitions
                .iter()
                .all(|partition| partition.traces.len() == 2)
        );
        assert_eq!(
            compare_reals(
                &partitioned_cylinder.solid_volume(cylinder_solid).unwrap(),
                &cylinder.solid_volume(cylinder_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let cylinder_json = partitioned_cylinder.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&cylinder_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            cylinder_json
        );

        let ArenaBooleanResult::Solid { model, solid } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("the two spherical caps and central cylinder band must form one exact solid");
        };
        let sqrt_five = Real::from(5).sqrt().unwrap();
        let expected =
            (Real::from(4) * Real::pi() * (Real::from(27) - Real::from(5) * sqrt_five.clone())
                / Real::from(3))
            .unwrap();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let expected_area = Real::from(4) * Real::pi() * (Real::from(9) - sqrt_five.clone());
        let area = model
            .faces()
            .map(|(face, _)| model.face_area(face).unwrap())
            .fold(Real::zero(), |sum, face_area| sum + face_area);
        assert_eq!(
            compare_reals(&area, &expected_area, crate::TEST_ORACLE_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        for (point, location) in [
            (p(0, 0, 0), SolidPointLocation::Inside),
            (p(2, 0, 0), SolidPointLocation::Boundary),
            (p(0, 0, 3), SolidPointLocation::Boundary),
            (p(0, 0, 2), SolidPointLocation::Inside),
            (p(3, 0, 0), SolidPointLocation::Outside),
            (
                Point3::new(
                    (Real::from(5) / Real::from(2)).unwrap(),
                    Real::zero(),
                    Real::zero(),
                ),
                SolidPointLocation::Outside,
            ),
            (
                Point3::new(
                    Real::from(2),
                    Real::zero(),
                    (Real::from(5) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Outside,
            ),
            (p(0, 0, 4), SolidPointLocation::Outside),
            (
                Point3::new(Real::from(2), Real::zero(), sqrt_five),
                SolidPointLocation::Boundary,
            ),
        ] {
            assert_eq!(model.classify_point(solid, &point).unwrap(), location);
        }
        let json = model.to_json().unwrap();
        let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(decoded.to_json().unwrap(), json);
        assert_eq!(
            compare_reals(
                &decoded.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let reversed =
            intersection_graph(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap();
        let (_, reversed_sphere_partitions) = reversed.partition_second_faces().unwrap();
        assert_eq!(reversed_sphere_partitions.len(), 1);
        assert_eq!(reversed_sphere_partitions[0].traces.len(), 2);
        let ArenaBooleanResult::Solid {
            model: reversed_model,
            solid: reversed_solid,
        } = reversed
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("operand reversal must retain the same exact mixed solid");
        };
        assert_eq!(
            compare_reals(
                &reversed_model.solid_volume(reversed_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for (index, result) in [
            intersection(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap(),
            intersection(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap(),
        ]
        .into_iter()
        .enumerate()
        {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("standard operand order {index} must retain the exact mixed solid");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal),
                "standard operand order {index}"
            );
        }

        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_sphere = sphere.transformed(&cyclic).unwrap();
        let oriented_cylinder = cylinder.transformed(&cyclic).unwrap();
        let oriented = intersection_graph(
            &oriented_sphere,
            sphere_solid,
            &oriented_cylinder,
            cylinder_solid,
        )
        .unwrap();
        let (_, oriented_sphere_partitions) = oriented.partition_first_faces().unwrap();
        assert_eq!(oriented_sphere_partitions.len(), 1);
        assert_eq!(oriented_sphere_partitions[0].traces.len(), 2);
        let ArenaBooleanResult::Solid {
            model: oriented_model,
            solid: oriented_solid,
        } = oriented
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("rigid reorientation must retain the same exact mixed solid");
        };
        assert_eq!(
            compare_reals(
                &oriented_model.solid_volume(oriented_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let reflected = model
            .transformed(&Matrix4::affine_nonuniform_scale([
                Real::one(),
                -Real::one(),
                Real::one(),
            ]))
            .unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Drill a radius-two bore through a radius-three sphere. Check that the inward
    /// wall bounds the void, compare volume and area with the napkin ring formulas
    /// and repeat volume checks after replay and rigid motions.
    #[test]
    fn coaxial_sphere_minus_cylinder_stitches_an_exact_napkin_ring() {
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(3)).unwrap();
        let (cylinder, cylinder_solid) =
            crate::construction::cylinder(Real::from(2), Real::from(6)).unwrap();
        let cylinder = cylinder
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                -Real::from(3),
            ]))
            .unwrap();
        let graph = intersection_graph(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap();
        let ArenaBooleanResult::Solid { model, solid } = graph
            .stitch_selected_faces(BooleanOperation::Difference)
            .unwrap()
        else {
            panic!("the spherical and inward cylindrical bands must form one exact solid");
        };
        let sqrt_five = Real::from(5).sqrt().unwrap();
        let expected = (Real::from(20) * Real::pi() * sqrt_five.clone() / Real::from(3)).unwrap();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let expected_area = Real::from(20) * Real::pi() * sqrt_five.clone();
        let area = model
            .faces()
            .map(|(face, _)| model.face_area(face).unwrap())
            .fold(Real::zero(), |sum, face_area| sum + face_area);
        assert_eq!(
            compare_reals(&area, &expected_area, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        for (point, location) in [
            (p(0, 0, 0), SolidPointLocation::Outside),
            (p(2, 0, 0), SolidPointLocation::Boundary),
            (
                Point3::new(
                    (Real::from(5) / Real::from(2)).unwrap(),
                    Real::zero(),
                    Real::zero(),
                ),
                SolidPointLocation::Inside,
            ),
            (p(3, 0, 0), SolidPointLocation::Boundary),
            (p(0, 0, 3), SolidPointLocation::Outside),
            (
                Point3::new(Real::from(2), Real::zero(), sqrt_five),
                SolidPointLocation::Boundary,
            ),
        ] {
            assert_eq!(model.classify_point(solid, &point).unwrap(), location);
        }

        let ArenaBooleanResult::Solid {
            model: standard,
            solid: standard_solid,
        } = difference(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap()
        else {
            panic!("the standard API must retain one exact napkin-ring solid");
        };
        assert_eq!(
            compare_reals(
                &standard.solid_volume(standard_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let json = standard.to_json().unwrap();
        let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(decoded.to_json().unwrap(), json);
        assert_eq!(
            compare_reals(
                &decoded.solid_volume(standard_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_sphere = sphere.transformed(&cyclic).unwrap();
        let oriented_cylinder = cylinder.transformed(&cyclic).unwrap();
        let ArenaBooleanResult::Solid {
            model: oriented,
            solid: oriented_solid,
        } = difference(
            &oriented_sphere,
            sphere_solid,
            &oriented_cylinder,
            cylinder_solid,
        )
        .unwrap()
        else {
            panic!("rigid reorientation must retain one exact napkin-ring solid");
        };
        assert_eq!(
            compare_reals(
                &oriented.solid_volume(oriented_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let reflected = standard
            .transformed(&Matrix4::affine_nonuniform_scale([
                Real::one(),
                -Real::one(),
                Real::one(),
            ]))
            .unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(standard_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Separate the two cylinder ends cut by a sphere. Check pole ownership,
    /// individual volumes and total area. Neither curved end qualifies as a whole
    /// cylinder or vertical prism.
    #[test]
    fn coaxial_cylinder_minus_sphere_stitches_two_exact_components() {
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(3)).unwrap();
        let (cylinder, cylinder_solid) =
            crate::construction::cylinder(Real::from(2), Real::from(8)).unwrap();
        let cylinder = cylinder
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                -Real::from(4),
            ]))
            .unwrap();
        let graph = intersection_graph(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap();
        let ArenaBooleanResult::Solids { model, solids } = graph
            .stitch_selected_faces(BooleanOperation::Difference)
            .unwrap()
        else {
            panic!("the two cylindrical ends must remain disconnected exact solids");
        };
        assert_eq!(solids.len(), 2);
        let sqrt_five = Real::from(5).sqrt().unwrap();
        let expected = ((Real::from(20) * sqrt_five.clone() - Real::from(12)) * Real::pi()
            / Real::from(3))
        .unwrap();
        let expected_component =
            ((Real::from(10) * sqrt_five.clone() - Real::from(6)) * Real::pi() / Real::from(3))
                .unwrap();
        for solid in &solids {
            assert_eq!(
                compare_reals(
                    &model.solid_volume(*solid).unwrap(),
                    &expected_component,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }
        let volume = solids
            .iter()
            .map(|solid| model.solid_volume(*solid).unwrap())
            .fold(Real::zero(), |sum, volume| sum + volume);
        assert_eq!(
            compare_reals(&volume, &expected, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        let expected_area = (Real::from(76) - Real::from(20) * sqrt_five.clone()) * Real::pi();
        let area = model
            .faces()
            .map(|(face, _)| model.face_area(face).unwrap())
            .fold(Real::zero(), |sum, face_area| sum + face_area);
        assert_eq!(
            compare_reals(&area, &expected_area, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );

        let top = *solids
            .iter()
            .find(|solid| {
                model.classify_point(**solid, &p(0, 0, 3)).unwrap() == SolidPointLocation::Boundary
            })
            .expect("one component owns the upper spherical pole");
        let bottom = *solids
            .iter()
            .find(|solid| **solid != top)
            .expect("the other component is the lower end");
        for (point, location) in [
            (
                Point3::new(
                    Real::zero(),
                    Real::zero(),
                    (Real::from(7) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Inside,
            ),
            (p(0, 0, 3), SolidPointLocation::Boundary),
            (p(0, 0, 4), SolidPointLocation::Boundary),
            (
                Point3::new(
                    Real::from(2),
                    Real::zero(),
                    (Real::from(7) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Boundary,
            ),
            (
                Point3::new(
                    Real::zero(),
                    Real::zero(),
                    (Real::from(5) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Outside,
            ),
            (
                Point3::new(Real::from(2), Real::zero(), sqrt_five.clone()),
                SolidPointLocation::Boundary,
            ),
            (p(0, 0, 5), SolidPointLocation::Outside),
        ] {
            assert_eq!(model.classify_point(top, &point).unwrap(), location);
        }
        assert_eq!(
            model.classify_point(bottom, &p(0, 0, -3)).unwrap(),
            SolidPointLocation::Boundary
        );
        assert_eq!(
            model.classify_point(bottom, &p(0, 0, -4)).unwrap(),
            SolidPointLocation::Boundary
        );
        assert_eq!(
            model.classify_point(bottom, &p(0, 0, 0)).unwrap(),
            SolidPointLocation::Outside
        );

        let ArenaBooleanResult::Solids {
            model: standard,
            solids: standard_solids,
        } = difference(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap()
        else {
            panic!("the standard API must retain both exact cylinder ends");
        };
        assert_eq!(standard_solids.len(), 2);
        for solid in &standard_solids {
            assert!(standard.certified_cylinder_profile(*solid).is_none());
            assert!(
                standard
                    .certified_z_prism_profile(*solid)
                    .unwrap()
                    .is_none()
            );
        }
        let standard_volume = standard_solids
            .iter()
            .map(|solid| standard.solid_volume(*solid).unwrap())
            .fold(Real::zero(), |sum, volume| sum + volume);
        assert_eq!(
            compare_reals(&standard_volume, &expected, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        let json = standard.to_json().unwrap();
        let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(decoded.to_json().unwrap(), json);
        let decoded_volume = standard_solids
            .iter()
            .map(|solid| decoded.solid_volume(*solid).unwrap())
            .fold(Real::zero(), |sum, volume| sum + volume);
        assert_eq!(
            compare_reals(&decoded_volume, &expected, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );

        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_sphere = sphere.transformed(&cyclic).unwrap();
        let oriented_cylinder = cylinder.transformed(&cyclic).unwrap();
        let ArenaBooleanResult::Solids {
            model: oriented,
            solids: oriented_solids,
        } = difference(
            &oriented_cylinder,
            cylinder_solid,
            &oriented_sphere,
            sphere_solid,
        )
        .unwrap()
        else {
            panic!("rigid reorientation must retain both exact cylinder ends");
        };
        let oriented_volume = oriented_solids
            .iter()
            .map(|solid| oriented.solid_volume(*solid).unwrap())
            .fold(Real::zero(), |sum, volume| sum + volume);
        assert_eq!(
            compare_reals(&oriented_volume, &expected, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        let reflected = standard
            .transformed(&Matrix4::affine_nonuniform_scale([
                Real::one(),
                -Real::one(),
                Real::one(),
            ]))
            .unwrap();
        let reflected_volume = standard_solids
            .iter()
            .map(|solid| reflected.solid_volume(*solid).unwrap())
            .fold(Real::zero(), |sum, volume| sum + volume);
        assert_eq!(
            compare_reals(&reflected_volume, &expected, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
    }

    /// Join the spherical band to both capped cylinder ends. Check that buried wall
    /// points become interior, compare volume and area and reject primitive profile
    /// certificates in both operand orders.
    #[test]
    fn coaxial_sphere_cylinder_union_stitches_one_exact_extended_shell() {
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(3)).unwrap();
        let (cylinder, cylinder_solid) =
            crate::construction::cylinder(Real::from(2), Real::from(8)).unwrap();
        let cylinder = cylinder
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                -Real::from(4),
            ]))
            .unwrap();
        let graph = intersection_graph(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap();
        let ArenaBooleanResult::Solid { model, solid } = graph
            .stitch_selected_faces(BooleanOperation::Union)
            .unwrap()
        else {
            panic!("the spherical band and two capped cylinder ends must form one exact solid");
        };
        let sqrt_five = Real::from(5).sqrt().unwrap();
        let expected = ((Real::from(96) + Real::from(20) * sqrt_five.clone()) * Real::pi()
            / Real::from(3))
        .unwrap();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let expected_area = (Real::from(40) + Real::from(4) * sqrt_five.clone()) * Real::pi();
        let area = model
            .faces()
            .map(|(face, _)| model.face_area(face).unwrap())
            .fold(Real::zero(), |sum, face_area| sum + face_area);
        assert_eq!(
            compare_reals(&area, &expected_area, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        for (point, location) in [
            (p(0, 0, 0), SolidPointLocation::Inside),
            (p(3, 0, 0), SolidPointLocation::Boundary),
            (p(0, 0, 4), SolidPointLocation::Boundary),
            (
                Point3::new(
                    Real::zero(),
                    Real::zero(),
                    (Real::from(7) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Inside,
            ),
            (
                Point3::new(
                    Real::from(2),
                    Real::zero(),
                    (Real::from(7) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Boundary,
            ),
            (
                Point3::new(Real::from(2), Real::zero(), sqrt_five.clone()),
                SolidPointLocation::Boundary,
            ),
            (p(0, 0, 3), SolidPointLocation::Inside),
            (p(2, 0, 0), SolidPointLocation::Inside),
            (
                Point3::new(
                    (Real::from(5) / Real::from(2)).unwrap(),
                    Real::zero(),
                    (Real::from(5) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Outside,
            ),
            (p(0, 0, 5), SolidPointLocation::Outside),
        ] {
            assert_eq!(model.classify_point(solid, &point).unwrap(), location);
        }

        for (index, result) in [
            union(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap(),
            union(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap(),
        ]
        .into_iter()
        .enumerate()
        {
            let ArenaBooleanResult::Solid {
                model: standard,
                solid: standard_solid,
            } = result
            else {
                panic!("standard union operand order {index} must retain one exact solid");
            };
            assert_eq!(
                compare_reals(
                    &standard.solid_volume(standard_solid).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            assert!(standard.certified_sphere_profile(standard_solid).is_none());
            assert!(
                standard
                    .certified_cylinder_profile(standard_solid)
                    .is_none()
            );
            assert!(
                standard
                    .certified_z_prism_profile(standard_solid)
                    .unwrap()
                    .is_none()
            );
        }

        let ArenaBooleanResult::Solid {
            model: standard,
            solid: standard_solid,
        } = union(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap()
        else {
            unreachable!("standard union was checked above");
        };
        let json = standard.to_json().unwrap();
        let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(decoded.to_json().unwrap(), json);
        assert_eq!(
            compare_reals(
                &decoded.solid_volume(standard_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_sphere = sphere.transformed(&cyclic).unwrap();
        let oriented_cylinder = cylinder.transformed(&cyclic).unwrap();
        let ArenaBooleanResult::Solid {
            model: oriented,
            solid: oriented_solid,
        } = union(
            &oriented_sphere,
            sphere_solid,
            &oriented_cylinder,
            cylinder_solid,
        )
        .unwrap()
        else {
            panic!("rigid reorientation must retain one exact extended shell");
        };
        assert_eq!(
            compare_reals(
                &oriented.solid_volume(oriented_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let reflected = standard
            .transformed(&Matrix4::affine_nonuniform_scale([
                Real::one(),
                -Real::one(),
                Real::one(),
            ]))
            .unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(standard_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// End the cylinder at the sphere’s equator. Check the planar closure of the
    /// intersection, membership on the recessed and extended shells, and area,
    /// volume, replay and reflection for all four results.
    #[test]
    fn one_sided_finite_sphere_cylinder_intersection_retains_exact_cap_band() {
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(3)).unwrap();
        let (cylinder, cylinder_solid) =
            crate::construction::cylinder(Real::from(2), Real::from(4)).unwrap();
        let cylinder = cylinder
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                -Real::from(4),
            ]))
            .unwrap();
        let graph = intersection_graph(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap();
        let ArenaBooleanResult::Solid { model, solid } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("one spherical cap, cylinder band, and planar cap must close exactly");
        };
        let sqrt_five = Real::from(5).sqrt().unwrap();
        let expected =
            ((Real::from(54) - Real::from(10) * &sqrt_five) * Real::pi() / Real::from(3)).unwrap();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let expected_area = (Real::from(22) - Real::from(2) * &sqrt_five) * Real::pi();
        let area = model
            .faces()
            .map(|(face, _)| model.face_area(face).unwrap())
            .fold(Real::zero(), |sum, face_area| sum + face_area);
        assert_eq!(
            compare_reals(&area, &expected_area, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        for (point, location) in [
            (p(0, 0, -3), SolidPointLocation::Boundary),
            (
                Point3::new(
                    Real::zero(),
                    Real::zero(),
                    -(Real::from(5) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Inside,
            ),
            (
                Point3::new(Real::from(2), Real::zero(), -sqrt_five.clone()),
                SolidPointLocation::Boundary,
            ),
            (p(2, 0, -1), SolidPointLocation::Boundary),
            (p(0, 0, 0), SolidPointLocation::Boundary),
            (p(1, 0, 0), SolidPointLocation::Boundary),
            (p(0, 0, 1), SolidPointLocation::Outside),
            (
                Point3::new(
                    (Real::from(5) / Real::from(2)).unwrap(),
                    Real::zero(),
                    -Real::one(),
                ),
                SolidPointLocation::Outside,
            ),
        ] {
            assert_eq!(model.classify_point(solid, &point).unwrap(), location);
        }
        assert!(model.certified_sphere_profile(solid).is_none());
        assert!(model.certified_cylinder_profile(solid).is_none());
        assert!(model.certified_z_prism_profile(solid).unwrap().is_none());
        for result in [
            intersection(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap(),
            intersection(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap(),
        ] {
            let ArenaBooleanResult::Solid {
                model: standard,
                solid: standard_solid,
            } = result
            else {
                panic!("standard intersection must retain the one-sided mixed solid");
            };
            assert_eq!(
                compare_reals(
                    &standard.solid_volume(standard_solid).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }

        let expected_union =
            ((Real::from(102) + Real::from(10) * &sqrt_five) * Real::pi() / Real::from(3)).unwrap();
        let expected_union_area = (Real::from(38) + Real::from(2) * &sqrt_five) * Real::pi();
        for result in [
            union(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap(),
            union(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap(),
        ] {
            let ArenaBooleanResult::Solid {
                model: union_model,
                solid: union_solid,
            } = result
            else {
                panic!("one-sided union must retain one exact extended sphere");
            };
            assert_eq!(
                compare_reals(
                    &union_model.solid_volume(union_solid).unwrap(),
                    &expected_union,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            let union_area = union_model
                .faces()
                .map(|(face, _)| union_model.face_area(face).unwrap())
                .fold(Real::zero(), |sum, face_area| sum + face_area);
            assert_eq!(
                compare_reals(&union_area, &expected_union_area, crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );
            for (point, location) in [
                (p(0, 0, -3), SolidPointLocation::Inside),
                (p(0, 0, 0), SolidPointLocation::Inside),
                (p(2, 0, -1), SolidPointLocation::Inside),
                (p(0, 0, -4), SolidPointLocation::Boundary),
                (p(2, 0, -3), SolidPointLocation::Boundary),
                (p(0, 0, 3), SolidPointLocation::Boundary),
                (p(0, 0, 4), SolidPointLocation::Outside),
            ] {
                assert_eq!(
                    union_model.classify_point(union_solid, &point).unwrap(),
                    location
                );
            }
            assert!(union_model.certified_sphere_profile(union_solid).is_none());
            assert!(
                union_model
                    .certified_cylinder_profile(union_solid)
                    .is_none()
            );
        }

        let expected_sphere_difference =
            ((Real::from(54) + Real::from(10) * &sqrt_five) * Real::pi() / Real::from(3)).unwrap();
        let expected_sphere_difference_area =
            (Real::from(22) + Real::from(10) * &sqrt_five) * Real::pi();
        let ArenaBooleanResult::Solid {
            model: sphere_difference,
            solid: sphere_difference_solid,
        } = difference(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap()
        else {
            panic!("one-sided sphere difference must retain one exact recessed sphere");
        };
        assert_eq!(
            compare_reals(
                &sphere_difference
                    .solid_volume(sphere_difference_solid)
                    .unwrap(),
                &expected_sphere_difference,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let sphere_difference_area = sphere_difference
            .faces()
            .map(|(face, _)| sphere_difference.face_area(face).unwrap())
            .fold(Real::zero(), |sum, face_area| sum + face_area);
        assert_eq!(
            compare_reals(
                &sphere_difference_area,
                &expected_sphere_difference_area,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for (point, location) in [
            (p(0, 0, -3), SolidPointLocation::Outside),
            (p(0, 0, -2), SolidPointLocation::Outside),
            (p(2, 0, -1), SolidPointLocation::Boundary),
            (p(1, 0, 0), SolidPointLocation::Boundary),
            (p(0, 0, 1), SolidPointLocation::Inside),
            (p(0, 0, 3), SolidPointLocation::Boundary),
        ] {
            assert_eq!(
                sphere_difference
                    .classify_point(sphere_difference_solid, &point)
                    .unwrap(),
                location,
                "sphere difference point {point:?}"
            );
        }
        assert!(
            sphere_difference
                .certified_sphere_profile(sphere_difference_solid)
                .is_none()
        );

        let expected_cylinder_difference =
            ((Real::from(10) * &sqrt_five - Real::from(6)) * Real::pi() / Real::from(3)).unwrap();
        let ArenaBooleanResult::Solid {
            model: cylinder_difference,
            solid: cylinder_difference_solid,
        } = difference(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap()
        else {
            panic!("one-sided cylinder difference must retain its single exact outer end");
        };
        assert_eq!(
            compare_reals(
                &cylinder_difference
                    .solid_volume(cylinder_difference_solid)
                    .unwrap(),
                &expected_cylinder_difference,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let expected_cylinder_difference_area =
            (Real::from(38) - Real::from(10) * &sqrt_five) * Real::pi();
        let cylinder_difference_area = cylinder_difference
            .faces()
            .map(|(face, _)| cylinder_difference.face_area(face).unwrap())
            .fold(Real::zero(), |sum, face_area| sum + face_area);
        assert_eq!(
            compare_reals(
                &cylinder_difference_area,
                &expected_cylinder_difference_area,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let ArenaBooleanResult::Solid {
            model: union_replay,
            solid: union_replay_solid,
        } = union(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap()
        else {
            unreachable!("one-sided union was checked above");
        };
        for (result_model, result_solid, expected_volume) in [
            (&model, solid, &expected),
            (&union_replay, union_replay_solid, &expected_union),
            (
                &sphere_difference,
                sphere_difference_solid,
                &expected_sphere_difference,
            ),
            (
                &cylinder_difference,
                cylinder_difference_solid,
                &expected_cylinder_difference,
            ),
        ] {
            let json = result_model.to_json().unwrap();
            let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(decoded.to_json().unwrap(), json);
            assert_eq!(
                compare_reals(
                    &decoded.solid_volume(result_solid).unwrap(),
                    expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }

        let reflection = Matrix4::affine_nonuniform_scale([Real::one(), -Real::one(), Real::one()]);
        for (result_model, result_solid, expected_volume) in [
            (&model, solid, &expected),
            (&union_replay, union_replay_solid, &expected_union),
            (
                &sphere_difference,
                sphere_difference_solid,
                &expected_sphere_difference,
            ),
            (
                &cylinder_difference,
                cylinder_difference_solid,
                &expected_cylinder_difference,
            ),
        ] {
            let reflected = result_model.transformed(&reflection).unwrap();
            assert_eq!(
                compare_reals(
                    &reflected.solid_volume(result_solid).unwrap(),
                    expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }

        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_sphere = sphere.transformed(&cyclic).unwrap();
        let oriented_cylinder = cylinder.transformed(&cyclic).unwrap();
        for (result, expected_volume) in [
            (
                intersection(
                    &oriented_sphere,
                    sphere_solid,
                    &oriented_cylinder,
                    cylinder_solid,
                )
                .unwrap(),
                &expected,
            ),
            (
                union(
                    &oriented_sphere,
                    sphere_solid,
                    &oriented_cylinder,
                    cylinder_solid,
                )
                .unwrap(),
                &expected_union,
            ),
            (
                difference(
                    &oriented_sphere,
                    sphere_solid,
                    &oriented_cylinder,
                    cylinder_solid,
                )
                .unwrap(),
                &expected_sphere_difference,
            ),
        ] {
            let ArenaBooleanResult::Solid {
                model: oriented,
                solid: oriented_solid,
            } = result
            else {
                panic!("rigid reorientation must retain one one-sided mixed solid");
            };
            assert_eq!(
                compare_reals(
                    &oriented.solid_volume(oriented_solid).unwrap(),
                    expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }
    }

    /// Subtract a strictly enclosed cylinder as one void. Check volume `34π`, area
    /// `42π`, membership, primitive identities for union and intersection, empty
    /// reverse difference and a replay archive below 100,000 bytes.
    #[test]
    fn sphere_minus_strictly_contained_cylinder_retains_exact_native_void() {
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(3)).unwrap();
        let (cylinder, cylinder_solid) =
            crate::construction::cylinder(Real::one(), Real::from(2)).unwrap();
        let cylinder = cylinder
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                -Real::one(),
            ]))
            .unwrap();
        let ArenaBooleanResult::Solid { model, solid } =
            difference(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap()
        else {
            panic!("a strictly contained cylinder must become one native void");
        };
        assert_eq!(model.solid(solid).unwrap().voids().len(), 1);
        let expected = Real::from(34) * Real::pi();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let expected_area = Real::from(42) * Real::pi();
        let area = model
            .faces()
            .map(|(face, _)| model.face_area(face).unwrap())
            .fold(Real::zero(), |sum, face_area| sum + face_area);
        assert_eq!(
            compare_reals(&area, &expected_area, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        for (point, location) in [
            (p(0, 0, 0), SolidPointLocation::Outside),
            (p(1, 0, 0), SolidPointLocation::Boundary),
            (p(0, 0, 1), SolidPointLocation::Boundary),
            (p(0, 0, 2), SolidPointLocation::Inside),
            (p(3, 0, 0), SolidPointLocation::Boundary),
            (p(4, 0, 0), SolidPointLocation::Outside),
        ] {
            assert_eq!(model.classify_point(solid, &point).unwrap(), location);
        }
        assert!(model.certified_sphere_profile(solid).is_none());
        assert!(model.certified_cylinder_profile(solid).is_none());
        assert!(model.certified_z_prism_profile(solid).unwrap().is_none());

        for result in [
            union(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap(),
            union(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap(),
        ] {
            let ArenaBooleanResult::Solid {
                model: union_model,
                solid: union_solid,
            } = result
            else {
                panic!("strict containment union must retain the sphere");
            };
            assert_eq!(
                compare_reals(
                    &union_model.solid_volume(union_solid).unwrap(),
                    &(Real::from(36) * Real::pi()),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            assert!(union_model.certified_sphere_profile(union_solid).is_some());
        }
        for result in [
            intersection(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap(),
            intersection(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap(),
        ] {
            let ArenaBooleanResult::Solid {
                model: intersection_model,
                solid: intersection_solid,
            } = result
            else {
                panic!("strict containment intersection must retain the cylinder");
            };
            assert_eq!(
                compare_reals(
                    &intersection_model.solid_volume(intersection_solid).unwrap(),
                    &(Real::from(2) * Real::pi()),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            assert!(
                intersection_model
                    .certified_cylinder_profile(intersection_solid)
                    .is_some()
            );
        }
        assert!(matches!(
            difference(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap(),
            ArenaBooleanResult::Empty
        ));

        let json = model.to_json().unwrap();
        assert!(
            json.len() < 100_000,
            "canonical mixed-shell pcurves must not retain arrangement-expression history"
        );
        let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(decoded.to_json().unwrap(), json);
        assert_eq!(
            compare_reals(
                &decoded.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_sphere = sphere.transformed(&cyclic).unwrap();
        let oriented_cylinder = cylinder.transformed(&cyclic).unwrap();
        let ArenaBooleanResult::Solid {
            model: oriented,
            solid: oriented_solid,
        } = difference(
            &oriented_sphere,
            sphere_solid,
            &oriented_cylinder,
            cylinder_solid,
        )
        .unwrap()
        else {
            panic!("rigid reorientation must retain the cylindrical void");
        };
        assert_eq!(
            compare_reals(
                &oriented.solid_volume(oriented_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let reflected = model
            .transformed(&Matrix4::affine_nonuniform_scale([
                Real::one(),
                -Real::one(),
                Real::one(),
            ]))
            .unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Keep the spherical cavity as one inner shell. Check volume `44π/3`, area
    /// `28π`, membership and replay. Only the intact results of containment retain
    /// the corresponding primitive profiles.
    #[test]
    fn cylinder_minus_strictly_contained_sphere_retains_exact_native_void() {
        let (cylinder, cylinder_solid) =
            crate::construction::cylinder(Real::from(2), Real::from(4)).unwrap();
        let cylinder = cylinder
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                -Real::from(2),
            ]))
            .unwrap();
        let (sphere, sphere_solid) = crate::construction::sphere(Real::one()).unwrap();
        let ArenaBooleanResult::Solid { model, solid } =
            difference(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap()
        else {
            panic!("a strictly contained sphere must become one native void");
        };
        assert_eq!(model.solid(solid).unwrap().voids().len(), 1);
        let expected = (Real::from(44) * Real::pi() / Real::from(3)).unwrap();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let expected_area = Real::from(28) * Real::pi();
        let area = model
            .faces()
            .map(|(face, _)| model.face_area(face).unwrap())
            .fold(Real::zero(), |sum, face_area| sum + face_area);
        assert_eq!(
            compare_reals(&area, &expected_area, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        for (point, location) in [
            (p(0, 0, 0), SolidPointLocation::Outside),
            (p(1, 0, 0), SolidPointLocation::Boundary),
            (
                Point3::new(
                    (Real::from(3) / Real::from(2)).unwrap(),
                    Real::zero(),
                    Real::zero(),
                ),
                SolidPointLocation::Inside,
            ),
            (p(2, 0, 0), SolidPointLocation::Boundary),
            (p(0, 0, 2), SolidPointLocation::Boundary),
            (
                Point3::new(
                    Real::zero(),
                    Real::zero(),
                    (Real::from(3) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Inside,
            ),
            (p(0, 0, 3), SolidPointLocation::Outside),
        ] {
            assert_eq!(model.classify_point(solid, &point).unwrap(), location);
        }
        assert!(model.certified_sphere_profile(solid).is_none());
        assert!(model.certified_cylinder_profile(solid).is_none());
        assert!(model.certified_z_prism_profile(solid).unwrap().is_none());

        for result in [
            union(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap(),
            union(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap(),
        ] {
            let ArenaBooleanResult::Solid {
                model: union_model,
                solid: union_solid,
            } = result
            else {
                panic!("strict containment union must retain the cylinder");
            };
            assert_eq!(
                compare_reals(
                    &union_model.solid_volume(union_solid).unwrap(),
                    &(Real::from(16) * Real::pi()),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            assert!(
                union_model
                    .certified_cylinder_profile(union_solid)
                    .is_some()
            );
        }
        for result in [
            intersection(&cylinder, cylinder_solid, &sphere, sphere_solid).unwrap(),
            intersection(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap(),
        ] {
            let ArenaBooleanResult::Solid {
                model: intersection_model,
                solid: intersection_solid,
            } = result
            else {
                panic!("strict containment intersection must retain the sphere");
            };
            let sphere_volume = (Real::from(4) * Real::pi() / Real::from(3)).unwrap();
            assert_eq!(
                compare_reals(
                    &intersection_model.solid_volume(intersection_solid).unwrap(),
                    &sphere_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            assert!(
                intersection_model
                    .certified_sphere_profile(intersection_solid)
                    .is_some()
            );
        }
        assert!(matches!(
            difference(&sphere, sphere_solid, &cylinder, cylinder_solid).unwrap(),
            ArenaBooleanResult::Empty
        ));

        let json = model.to_json().unwrap();
        let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(decoded.to_json().unwrap(), json);
        assert_eq!(
            compare_reals(
                &decoded.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_cylinder = cylinder.transformed(&cyclic).unwrap();
        let oriented_sphere = sphere.transformed(&cyclic).unwrap();
        let ArenaBooleanResult::Solid {
            model: oriented,
            solid: oriented_solid,
        } = difference(
            &oriented_cylinder,
            cylinder_solid,
            &oriented_sphere,
            sphere_solid,
        )
        .unwrap()
        else {
            panic!("rigid reorientation must retain the spherical void");
        };
        assert_eq!(
            compare_reals(
                &oriented.solid_volume(oriented_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let reflected = model
            .transformed(&Matrix4::affine_nonuniform_scale([
                Real::one(),
                -Real::one(),
                Real::one(),
            ]))
            .unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Exercise off-axis containment in both directions, including a graph with
    /// unavailable face trims. Check void membership and replay. Require tangent
    /// union to report fallback failure with an unsupported optimized operand.
    #[test]
    fn off_axis_sphere_cylinder_containment_bypasses_unsupported_carriers_exactly() {
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(5)).unwrap();
        let (inner_cylinder, inner_cylinder_solid) =
            crate::construction::cylinder(Real::one(), Real::from(2)).unwrap();
        let inner_cylinder = inner_cylinder
            .transformed(&Matrix4::affine_translation([
                Real::one(),
                Real::zero(),
                -Real::one(),
            ]))
            .unwrap();
        // The carrier pair is now sectioned exactly through the cylinder
        // atlas, but its pieces carry no face pcurves, so face trimming still
        // treats the pair as unsupported and exercises the containment bypass.
        assert!(
            intersection_graph(&sphere, sphere_solid, &inner_cylinder, inner_cylinder_solid)
                .unwrap()
                .unsupported_pairs()
                > 0
        );
        let sphere_volume = (Real::from(500) * Real::pi() / Real::from(3)).unwrap();
        let inner_cylinder_volume = Real::from(2) * Real::pi();
        for (result, expected) in [
            (
                union(&sphere, sphere_solid, &inner_cylinder, inner_cylinder_solid).unwrap(),
                sphere_volume.clone(),
            ),
            (
                union(&inner_cylinder, inner_cylinder_solid, &sphere, sphere_solid).unwrap(),
                sphere_volume.clone(),
            ),
            (
                intersection(&sphere, sphere_solid, &inner_cylinder, inner_cylinder_solid).unwrap(),
                inner_cylinder_volume.clone(),
            ),
            (
                intersection(&inner_cylinder, inner_cylinder_solid, &sphere, sphere_solid).unwrap(),
                inner_cylinder_volume,
            ),
        ] {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("strict off-axis containment must retain one whole operand");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }
        assert!(matches!(
            difference(&inner_cylinder, inner_cylinder_solid, &sphere, sphere_solid).unwrap(),
            ArenaBooleanResult::Empty
        ));
        let ArenaBooleanResult::Solid {
            model: bored_sphere,
            solid: bored_sphere_solid,
        } = difference(&sphere, sphere_solid, &inner_cylinder, inner_cylinder_solid).unwrap()
        else {
            panic!("off-axis contained cylinder must become one native void");
        };
        let bored_sphere_volume =
            (Real::from(500) * Real::pi() / Real::from(3)).unwrap() - Real::from(2) * Real::pi();
        assert_eq!(
            compare_reals(
                &bored_sphere.solid_volume(bored_sphere_solid).unwrap(),
                &bored_sphere_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for (point, location) in [
            (p(1, 0, 0), SolidPointLocation::Outside),
            (p(2, 0, 0), SolidPointLocation::Boundary),
            (p(0, 3, 0), SolidPointLocation::Inside),
            (p(5, 0, 0), SolidPointLocation::Boundary),
        ] {
            assert_eq!(
                bored_sphere
                    .classify_point(bored_sphere_solid, &point)
                    .unwrap(),
                location
            );
        }
        assert!(
            bored_sphere
                .certified_sphere_profile(bored_sphere_solid)
                .is_none()
        );
        let json = bored_sphere.to_json().unwrap();
        let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(decoded.to_json().unwrap(), json);
        assert_eq!(
            compare_reals(
                &decoded.solid_volume(bored_sphere_solid).unwrap(),
                &bored_sphere_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_sphere = sphere.transformed(&cyclic).unwrap();
        let oriented_inner_cylinder = inner_cylinder.transformed(&cyclic).unwrap();
        let ArenaBooleanResult::Solid {
            model: oriented_bored_sphere,
            solid: oriented_bored_sphere_solid,
        } = difference(
            &oriented_sphere,
            sphere_solid,
            &oriented_inner_cylinder,
            inner_cylinder_solid,
        )
        .unwrap()
        else {
            panic!("rigid reorientation must retain off-axis containment");
        };
        assert_eq!(
            compare_reals(
                &oriented_bored_sphere
                    .solid_volume(oriented_bored_sphere_solid)
                    .unwrap(),
                &bored_sphere_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let reflected = bored_sphere
            .transformed(&Matrix4::affine_nonuniform_scale([
                Real::one(),
                -Real::one(),
                Real::one(),
            ]))
            .unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(bored_sphere_solid).unwrap(),
                &bored_sphere_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let (outer_cylinder, outer_cylinder_solid) =
            crate::construction::cylinder(Real::from(4), Real::from(6)).unwrap();
        let outer_cylinder = outer_cylinder
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                -Real::from(3),
            ]))
            .unwrap();
        let (inner_sphere, inner_sphere_solid) = crate::construction::sphere(Real::one()).unwrap();
        let inner_sphere = inner_sphere
            .transformed(&Matrix4::affine_translation([
                Real::one(),
                Real::zero(),
                Real::zero(),
            ]))
            .unwrap();
        // Formerly an unsupported carrier pair: the cylinder atlas now proves
        // the off-axis sphere carrier disjoint from the cylinder carrier, so
        // no unsupported pair remains and the void result below is unchanged.
        assert_eq!(
            intersection_graph(
                &outer_cylinder,
                outer_cylinder_solid,
                &inner_sphere,
                inner_sphere_solid
            )
            .unwrap()
            .unsupported_pairs(),
            0
        );
        let ArenaBooleanResult::Solid {
            model: hollow_cylinder,
            solid: hollow_cylinder_solid,
        } = difference(
            &outer_cylinder,
            outer_cylinder_solid,
            &inner_sphere,
            inner_sphere_solid,
        )
        .unwrap()
        else {
            panic!("off-axis contained sphere must become one native void");
        };
        let hollow_cylinder_volume = (Real::from(284) * Real::pi() / Real::from(3)).unwrap();
        assert_eq!(
            compare_reals(
                &hollow_cylinder.solid_volume(hollow_cylinder_solid).unwrap(),
                &hollow_cylinder_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for (point, location) in [
            (p(1, 0, 0), SolidPointLocation::Outside),
            (p(2, 0, 0), SolidPointLocation::Boundary),
            (p(3, 0, 0), SolidPointLocation::Inside),
            (p(4, 0, 0), SolidPointLocation::Boundary),
        ] {
            assert_eq!(
                hollow_cylinder
                    .classify_point(hollow_cylinder_solid, &point)
                    .unwrap(),
                location
            );
        }
        assert!(
            hollow_cylinder
                .certified_cylinder_profile(hollow_cylinder_solid)
                .is_none()
        );
        let hollow_json = hollow_cylinder.to_json().unwrap();
        let decoded_hollow =
            crate::ImportedModel::from_json(&hollow_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
        assert_eq!(decoded_hollow.to_json().unwrap(), hollow_json);
        assert_eq!(
            compare_reals(
                &decoded_hollow.solid_volume(hollow_cylinder_solid).unwrap(),
                &hollow_cylinder_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert!(matches!(
            difference(
                &inner_sphere,
                inner_sphere_solid,
                &outer_cylinder,
                outer_cylinder_solid
            )
            .unwrap(),
            ArenaBooleanResult::Empty
        ));
        for (result, expected) in [
            (
                union(
                    &outer_cylinder,
                    outer_cylinder_solid,
                    &inner_sphere,
                    inner_sphere_solid,
                )
                .unwrap(),
                Real::from(96) * Real::pi(),
            ),
            (
                intersection(
                    &inner_sphere,
                    inner_sphere_solid,
                    &outer_cylinder,
                    outer_cylinder_solid,
                )
                .unwrap(),
                (Real::from(4) * Real::pi() / Real::from(3)).unwrap(),
            ),
        ] {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("reverse off-axis containment must retain one whole operand");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }

        let tangent_radius = Real::from(26).sqrt().unwrap();
        let (tangent_sphere, tangent_sphere_solid) =
            crate::construction::sphere(tangent_radius).unwrap();
        let (tangent_cylinder, tangent_cylinder_solid) =
            crate::construction::cylinder(Real::one(), Real::from(2)).unwrap();
        let tangent_cylinder = tangent_cylinder
            .transformed(&Matrix4::affine_translation([
                Real::from(4),
                Real::zero(),
                -Real::one(),
            ]))
            .unwrap();
        assert!(matches!(
            union(
                &tangent_sphere,
                tangent_sphere_solid,
                &tangent_cylinder,
                tangent_cylinder_solid,
            ),
            Err(BooleanError::FallbackFailed { optimized, .. })
                if matches!(optimized.as_ref(), BooleanError::UnsupportedOperand)
        ));
    }

    /// Use a finite slab to clip a sphere at one latitude. Check both pcurves and
    /// partition volumes, then verify that the upper cap closes with a disk and
    /// retains volume `5π/3` after replay and rigid motion.
    #[test]
    fn axial_sphere_halfspace_intersection_stitches_an_exact_cap() {
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(2)).unwrap();
        let (slab, slab_solid) = crate::construction::cuboid(p(-3, -3, 1), p(3, 3, 3)).unwrap();
        let graph = intersection_graph(&sphere, sphere_solid, &slab, slab_solid).unwrap();
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match pair.trim() {
                FacePairTrim::SurfaceCurveFragments(fragments) => Some(fragments),
                _ => None,
            })
            .flatten()
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 1);
        assert!(retained[0].first_pcurve().materialize().is_ok());
        assert!(retained[0].second_pcurve().materialize().is_ok());

        let (partitioned_sphere, sphere_partitions) = graph.partition_first_faces().unwrap();
        assert_eq!(sphere_partitions.len(), 1);
        assert_eq!(
            compare_reals(
                &partitioned_sphere.solid_volume(sphere_solid).unwrap(),
                &sphere.solid_volume(sphere_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let (partitioned_slab, slab_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(slab_partitions.len(), 1);
        assert_eq!(
            compare_reals(
                &partitioned_slab.solid_volume(slab_solid).unwrap(),
                &slab.solid_volume(slab_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let ArenaBooleanResult::Solid { model, solid } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("the upper spherical cap and its planar disk must form one exact solid");
        };
        let expected = (Real::from(5) * Real::pi() / Real::from(3)).unwrap();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for (point, location) in [
            (
                Point3::new(
                    Real::zero(),
                    Real::zero(),
                    (Real::from(3) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Inside,
            ),
            (p(0, 0, 0), SolidPointLocation::Outside),
            (p(0, 0, 1), SolidPointLocation::Boundary),
            (p(0, 0, 2), SolidPointLocation::Boundary),
        ] {
            assert_eq!(model.classify_point(solid, &point).unwrap(), location);
        }
        let json = model.to_json().unwrap();
        let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(decoded.to_json().unwrap(), json);
        assert_eq!(
            compare_reals(
                &decoded.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        for (index, result) in [
            intersection(&sphere, sphere_solid, &slab, slab_solid).unwrap(),
            intersection(&slab, slab_solid, &sphere, sphere_solid).unwrap(),
        ]
        .into_iter()
        .enumerate()
        {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("operand order {index} must retain one exact spherical cap");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal),
                "operand order {index}"
            );
        }

        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_sphere = sphere.transformed(&cyclic).unwrap();
        let oriented_slab = slab.transformed(&cyclic).unwrap();
        let ArenaBooleanResult::Solid {
            model: oriented,
            solid: oriented_solid,
        } = intersection(&oriented_sphere, sphere_solid, &oriented_slab, slab_solid).unwrap()
        else {
            panic!("rigidly oriented clipping must retain one exact spherical cap");
        };
        assert_eq!(
            compare_reals(
                &oriented.solid_volume(oriented_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let reflected = model
            .transformed(&Matrix4::affine_nonuniform_scale([
                Real::one(),
                -Real::one(),
                Real::one(),
            ]))
            .unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Cut two latitudes from a sphere and check that partitioning preserves its area
    /// and volume. Stitch the middle band with two disks, sample membership and
    /// compare volume `22π/3` in both operand orders.
    #[test]
    fn axial_sphere_slab_intersection_stitches_an_exact_band() {
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(2)).unwrap();
        let (slab, slab_solid) = crate::construction::cuboid(p(-3, -3, -1), p(3, 3, 1)).unwrap();
        let graph = intersection_graph(&sphere, sphere_solid, &slab, slab_solid).unwrap();
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match pair.trim() {
                FacePairTrim::SurfaceCurveFragments(fragments) => Some(fragments),
                _ => None,
            })
            .flatten()
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 2);
        assert!(retained.iter().all(|trace| {
            trace.first_pcurve().materialize().is_ok()
                && trace.second_pcurve().materialize().is_ok()
        }));
        let (partitioned_sphere, sphere_partitions) = graph.partition_first_faces().unwrap();
        assert_eq!(sphere_partitions.len(), 1);
        assert_eq!(sphere_partitions[0].traces.len(), 2);
        assert_eq!(
            compare_reals(
                &partitioned_sphere.solid_volume(sphere_solid).unwrap(),
                &sphere.solid_volume(sphere_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let partitioned_area = partitioned_sphere
            .faces()
            .map(|(face, _)| partitioned_sphere.face_area(face).unwrap())
            .fold(Real::zero(), |sum, area| sum + area);
        assert_eq!(
            compare_reals(
                &partitioned_area,
                &(Real::from(16) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let ArenaBooleanResult::Solid { model, solid } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("the spherical band and two planar disks must form one exact solid");
        };
        let expected = (Real::from(22) * Real::pi() / Real::from(3)).unwrap();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for (point, location) in [
            (p(0, 0, 0), SolidPointLocation::Inside),
            (p(0, 0, 1), SolidPointLocation::Boundary),
            (
                Point3::new(
                    Real::zero(),
                    Real::zero(),
                    (Real::from(3) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Outside,
            ),
            (p(2, 0, 0), SolidPointLocation::Boundary),
        ] {
            assert_eq!(model.classify_point(solid, &point).unwrap(), location);
        }
        let json = model.to_json().unwrap();
        let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(decoded.to_json().unwrap(), json);
        assert_eq!(
            compare_reals(
                &decoded.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        for (index, result) in [
            intersection(&sphere, sphere_solid, &slab, slab_solid).unwrap(),
            intersection(&slab, slab_solid, &sphere, sphere_solid).unwrap(),
        ]
        .into_iter()
        .enumerate()
        {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("operand order {index} must retain one exact spherical band");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal),
                "operand order {index}"
            );
        }

        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_sphere = sphere.transformed(&cyclic).unwrap();
        let oriented_slab = slab.transformed(&cyclic).unwrap();
        let ArenaBooleanResult::Solid {
            model: oriented,
            solid: oriented_solid,
        } = intersection(&oriented_sphere, sphere_solid, &oriented_slab, slab_solid).unwrap()
        else {
            panic!("rigidly oriented clipping must retain one exact spherical band");
        };
        assert_eq!(
            compare_reals(
                &oriented.solid_volume(oriented_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let reflected = model
            .transformed(&Matrix4::affine_nonuniform_scale([
                Real::one(),
                -Real::one(),
                Real::one(),
            ]))
            .unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Account for all 36 separated face pairs in the broad phase. No pair should
    /// need an exact disjointness decision or enter the intersection list.
    #[test]
    fn intersection_graph_certifiably_rejects_disjoint_trimmed_planes() {
        let (first, first_solid) = crate::construction::cuboid(p(0, 0, 0), p(1, 1, 1)).unwrap();
        let (second, second_solid) = crate::construction::cuboid(p(3, 0, 0), p(4, 1, 1)).unwrap();

        let graph = intersection_graph(&first, first_solid, &second, second_solid).unwrap();
        assert_eq!(graph.candidate_pairs(), 36);
        assert_eq!(graph.broad_phase_rejections(), 36);
        assert_eq!(graph.exact_disjoint_pairs(), 0);
        assert!(graph.intersections().is_empty());
    }

    /// Separate spheres with overlapping bounds by exact carrier comparison. Check
    /// that the offset torus fixture instead records and counts unsupported pairs.
    #[test]
    fn intersection_graph_distinguishes_exact_disjoint_and_unsupported_pairs() {
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(2)).unwrap();
        let disjoint = sphere
            .transformed(&crate::Matrix4::affine_translation([
                Real::from(3),
                Real::from(3),
                Real::zero(),
            ]))
            .unwrap();
        let graph = intersection_graph(&sphere, sphere_solid, &disjoint, sphere_solid).unwrap();
        assert_eq!(graph.candidate_pairs(), 1);
        assert_eq!(graph.broad_phase_rejections(), 0);
        assert_eq!(graph.exact_disjoint_pairs(), 1);
        assert!(graph.intersections().is_empty());

        let (torus, torus_solid) = crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let torus = torus
            .transformed(&Matrix4::affine_translation([
                Real::one(),
                Real::zero(),
                Real::zero(),
            ]))
            .unwrap();
        let graph = intersection_graph(&sphere, sphere_solid, &torus, torus_solid).unwrap();
        assert!(!graph.intersections().is_empty());
        let unsupported = graph
            .intersections()
            .iter()
            .filter(|pair| matches!(pair.relation(), FacePairRelation::Unsupported))
            .count();
        assert!(unsupported > 0);
        assert_eq!(graph.unsupported_pairs(), unsupported);
    }

    /// Trim transverse plane intersections to two line fragments. Check boundary
    /// membership on both solids and distinguish excluded interiors from unresolved
    /// trims.
    #[test]
    fn intersection_graph_clips_transverse_planar_carriers_to_both_faces() {
        let (first, first_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (second, second_solid) = crate::construction::cuboid(p(1, 1, 0), p(3, 3, 2)).unwrap();
        let graph = intersection_graph(&first, first_solid, &second, second_solid).unwrap();
        let fragments = graph
            .intersections()
            .iter()
            .filter_map(|pair| match pair.trim() {
                FacePairTrim::CurveFragments(fragments) => Some(fragments),
                FacePairTrim::NotAvailable
                | FacePairTrim::CompleteCarrier
                | FacePairTrim::SurfaceCurveFragments(_)
                | FacePairTrim::Components { .. }
                | FacePairTrim::CoincidentFaces { .. }
                | FacePairTrim::SurfaceRegion { .. }
                | FacePairTrim::PointContact(_)
                | FacePairTrim::NoContact
                | FacePairTrim::PlanarBoundaryContact { .. }
                | FacePairTrim::NoCurveInterior
                | FacePairTrim::Unresolved(_) => None,
            })
            .flatten()
            .collect::<Vec<_>>();

        assert_eq!(fragments.len(), 2);
        assert_eq!(graph.trimmed_curve_fragments(), 2);
        assert_eq!(graph.unresolved_trim_pairs(), 0);
        assert!(
            graph
                .intersections()
                .iter()
                .any(|pair| matches!(pair.trim(), FacePairTrim::NoCurveInterior))
        );
        let half = (Real::one() / Real::from(2)).unwrap();
        for fragment in fragments {
            assert_eq!(fragment.kind(), crate::Curve3Kind::Line);
            for parameter in [
                fragment.domain().represented_start().unwrap(),
                &half,
                fragment.domain().represented_end().unwrap(),
            ] {
                let point = fragment.evaluate_real(parameter).unwrap();
                assert_eq!(
                    first.classify_point(first_solid, &point).unwrap(),
                    crate::SolidPointLocation::Boundary
                );
                assert_eq!(
                    second.classify_point(second_solid, &point).unwrap(),
                    crate::SolidPointLocation::Boundary
                );
            }
        }
    }

    /// Rebuild four planar sides as generic extrusions to exercise plane–extrusion
    /// clipping. Replay both charts and check generator and transverse fragment
    /// samples against both solid boundaries.
    #[test]
    fn intersection_graph_clips_plane_extrusion_curves_in_both_parameter_spaces() {
        let profile_points = [
            hypercurve::Point2::new(Real::zero(), Real::zero()),
            hypercurve::Point2::new(Real::from(2), Real::zero()),
            hypercurve::Point2::new(Real::from(2), Real::from(2)),
            hypercurve::Point2::new(Real::zero(), Real::from(2)),
        ];
        let profile = Contour2::try_new(
            (0..profile_points.len())
                .map(|index| {
                    LineSeg2::try_new(
                        profile_points[index].clone(),
                        profile_points[(index + 1) % profile_points.len()].clone(),
                    )
                    .map(Segment2::Line)
                })
                .collect::<Result<Vec<_>, _>>()
                .unwrap(),
        )
        .unwrap();
        let (extruded, extruded_solid) =
            crate::construction::extrude_contour(&profile, Real::zero(), Real::from(3)).unwrap();
        // Native straight profiles now publish plane carriers. Re-author the
        // identical complete side maps as generic extrusions so this original
        // dispatch/trim regression continues to exercise Plane/Extrusion.
        assert!(
            extruded
                .surfaces()
                .all(|(_, surface)| surface.kind() == crate::SurfaceKind::Plane)
        );
        let mut edit = extruded.edit();
        let mut authored = 0;
        for (id, surface) in extruded.surfaces() {
            let SurfaceExactData::Plane { origin, u, v } = surface.exact_data() else {
                unreachable!()
            };
            if vectors_exactly_equal(&v, &crate::Vector3::z()).unwrap() {
                edit.replace_surface(
                    id,
                    Surface::extrusion(Curve3::line(origin.clone(), origin + u).unwrap(), v)
                        .unwrap(),
                )
                .unwrap();
                authored += 1;
            }
        }
        assert_eq!(authored, 4);
        let extruded = edit.commit().unwrap();
        let (cutter, cutter_solid) = crate::construction::cuboid(p(1, -1, 1), p(3, 3, 2)).unwrap();
        let graph = intersection_graph(&extruded, extruded_solid, &cutter, cutter_solid).unwrap();
        for pair in graph.intersections() {
            let FacePairTrim::SurfaceCurveFragments(fragments) = pair.trim() else {
                continue;
            };
            let first_surface = face_surface(&extruded, pair.first_face());
            let second_surface = face_surface(&cutter, pair.second_face());
            for fragment in fragments {
                assert_surface_fragment_replays(fragment, first_surface, second_surface);
            }
        }

        let fragments = graph
            .intersections()
            .iter()
            .filter(|pair| {
                face_surface(&extruded, pair.first_face()).kind() == crate::SurfaceKind::Extrusion
                    && matches!(
                        pair.relation(),
                        FacePairRelation::Exact(
                            SurfaceSurfaceIntersection::Line(_)
                                | SurfaceSurfaceIntersection::Lines(_)
                        )
                    )
            })
            .filter_map(|pair| match pair.trim() {
                FacePairTrim::SurfaceCurveFragments(fragments) => Some(fragments),
                _ => None,
            })
            .flatten()
            .collect::<Vec<_>>();
        assert!(!fragments.is_empty());
        let half = (Real::one() / Real::from(2)).unwrap();
        let expected = Point3::new(
            Real::one(),
            Real::zero(),
            (Real::from(3) / Real::from(2)).unwrap(),
        );
        assert!(fragments.iter().any(|fragment| {
            point3_equal(
                &fragment.curve().evaluate_real(&half).unwrap(),
                &expected,
                crate::STRICT_PREDICATES,
            )
            .value()
                == Some(true)
        }));
        for fragment in fragments {
            let point = fragment.curve().evaluate_real(&half).unwrap();
            assert_eq!(
                extruded.classify_point(extruded_solid, &point).unwrap(),
                crate::SolidPointLocation::Boundary
            );
            assert_eq!(
                cutter.classify_point(cutter_solid, &point).unwrap(),
                crate::SolidPointLocation::Boundary
            );
        }

        let transverse_fragments = graph
            .intersections()
            .iter()
            .filter(|pair| {
                face_surface(&extruded, pair.first_face()).kind() == crate::SurfaceKind::Extrusion
                    && matches!(
                        pair.relation(),
                        FacePairRelation::Exact(SurfaceSurfaceIntersection::Curve(_))
                    )
            })
            .filter_map(|pair| match pair.trim() {
                FacePairTrim::SurfaceCurveFragments(fragments) => Some(fragments),
                _ => None,
            })
            .flatten()
            .collect::<Vec<_>>();
        assert!(!transverse_fragments.is_empty());
        let expected = Point3::new(
            (Real::from(3) / Real::from(2)).unwrap(),
            Real::zero(),
            Real::one(),
        );
        assert!(transverse_fragments.iter().any(|fragment| {
            point3_equal(
                &fragment.curve().evaluate_real(&half).unwrap(),
                &expected,
                crate::STRICT_PREDICATES,
            )
            .value()
                == Some(true)
        }));
        for fragment in transverse_fragments {
            let point = fragment.curve().evaluate_real(&half).unwrap();
            assert_eq!(
                extruded.classify_point(extruded_solid, &point).unwrap(),
                crate::SolidPointLocation::Boundary
            );
            assert_eq!(
                cutter.classify_point(cutter_solid, &point).unwrap(),
                crate::SolidPointLocation::Boundary
            );
        }
    }

    /// Partition the curved sweep without changing its volume. Check resolved face
    /// selection and two volume-32 cuts, one planar and one retaining a Bézier side.
    /// Require paired edge uses on the split side and stable replay.
    #[test]
    fn curved_sweep_certificate_survives_exact_tensor_face_partition() {
        let profile = [
            crate::Point2::new(Real::zero(), Real::zero()),
            crate::Point2::new(Real::from(4), Real::zero()),
            crate::Point2::new(Real::from(4), Real::from(4)),
            crate::Point2::new(Real::zero(), Real::from(4)),
        ];
        let path = crate::Curve3::rational_bezier(
            vec![p(0, 0, 0), p(1, 0, 2), p(0, 0, 4)],
            vec![Real::one(), Real::one(), Real::one()],
        )
        .unwrap();
        let (sweep, sweep_solid) = crate::construction::sweep_curve(
            &profile,
            crate::Vector3::x(),
            crate::Vector3::y(),
            path,
        )
        .unwrap();
        let (slab, slab_solid) = crate::construction::cuboid(p(1, -1, -1), p(3, 5, 5)).unwrap();
        let graph = intersection_graph(&sweep, sweep_solid, &slab, slab_solid).unwrap();
        let (caps_partitioned, cap_partitions) = graph.partition_first_planar_faces().unwrap();
        assert!(!cap_partitions.is_empty());
        assert_eq!(
            compare_reals(
                &caps_partitioned.solid_volume(sweep_solid).unwrap(),
                &sweep.solid_volume(sweep_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
        crate::ImportedModel::from_json(
            &caps_partitioned.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();

        let (all_partitioned, all_partitions) = graph.partition_first_faces().unwrap();
        assert!(all_partitions.len() > cap_partitions.len());
        assert_eq!(
            compare_reals(
                &all_partitioned.solid_volume(sweep_solid).unwrap(),
                &sweep.solid_volume(sweep_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
        let all_json = all_partitioned.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&all_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            all_json
        );
        let (slab_partitioned, slab_partitions) = graph.partition_second_faces().unwrap();
        assert!(!slab_partitions.is_empty());
        assert_eq!(
            compare_reals(
                &slab_partitioned.solid_volume(slab_solid).unwrap(),
                &slab.solid_volume(slab_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
        let selected = graph
            .select_first_faces(BooleanOperation::Intersection)
            .unwrap();
        assert_eq!(
            selected.faces.len(),
            solid_faces(&selected.model, sweep_solid).unwrap().len()
        );
        assert!(selected.faces.iter().any(|classified| {
            let face = selected.model.face(classified.face).unwrap();
            matches!(
                selected.model.surface(face.surface()).unwrap().kind(),
                crate::SurfaceKind::RationalBezier | crate::SurfaceKind::Nurbs
            )
        }));
        assert!(selected.faces.iter().all(|classified| {
            classified.location != SolidPointLocation::Boundary
                && classified.action != FaceSelectionAction::BoundaryNeedsResolution
        }));
        assert!(
            selected
                .faces
                .iter()
                .any(|classified| classified.action == FaceSelectionAction::Keep)
        );
        assert!(
            selected
                .faces
                .iter()
                .any(|classified| classified.action == FaceSelectionAction::Discard)
        );
        let selected_json = selected.model.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&selected_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            selected_json
        );

        let ArenaBooleanResult::Solid {
            model: stitched,
            solid: stitched_solid,
        } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("the regularized curved sweep/slab intersection must remain one solid");
        };
        assert!(stitched.faces().all(|(_, face)| {
            stitched.surface(face.surface()).unwrap().kind() == crate::SurfaceKind::Plane
        }));
        assert!(stitched.edges().all(
            |(_, edge)| stitched.curve(edge.curve()).unwrap().kind() == crate::Curve3Kind::Line
        ));
        assert_eq!(
            compare_reals(
                &stitched.solid_volume(stitched_solid).unwrap(),
                &Real::from(32),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let stitched_json = stitched.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&stitched_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            stitched_json
        );
        let ArenaBooleanResult::Solid {
            model: standard,
            solid: standard_solid,
        } = intersection(&sweep, sweep_solid, &slab, slab_solid).unwrap()
        else {
            panic!("the standard intersection API must publish the regularized result");
        };
        assert_eq!(
            compare_reals(
                &standard.solid_volume(standard_solid).unwrap(),
                &Real::from(32),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let (transverse_slab, transverse_slab_solid) =
            crate::construction::cuboid(p(-10, -10, 1), p(10, 10, 3)).unwrap();
        let transverse_graph =
            intersection_graph(&sweep, sweep_solid, &transverse_slab, transverse_slab_solid)
                .unwrap();
        let transverse_selection = transverse_graph
            .select_first_faces(BooleanOperation::Intersection)
            .unwrap();
        assert!(transverse_selection.partitions.len() >= 4);
        let ArenaBooleanResult::Solid {
            model: transverse_stitched,
            solid: transverse_stitched_solid,
        } = transverse_graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("transverse clipping must retain one certified curved sweep");
        };
        assert!(transverse_stitched.faces().any(|(_, face)| {
            transverse_stitched.surface(face.surface()).unwrap().kind()
                == crate::SurfaceKind::RationalBezier
        }));
        assert_eq!(
            compare_reals(
                &transverse_stitched
                    .solid_volume(transverse_stitched_solid)
                    .unwrap(),
                &Real::from(32),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let transverse_json = transverse_stitched.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&transverse_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            transverse_json
        );
        let reflected = transverse_stitched
            .transformed(&crate::Matrix4::affine_nonuniform_scale([
                -Real::one(),
                Real::one(),
                Real::one(),
            ]))
            .unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(transverse_stitched_solid).unwrap(),
                &Real::from(32),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let ArenaBooleanResult::Solid {
            model: transverse_standard,
            solid: transverse_standard_solid,
        } = intersection(&sweep, sweep_solid, &transverse_slab, transverse_slab_solid).unwrap()
        else {
            panic!("the standard API must publish the transversely clipped curved sweep");
        };
        assert_eq!(
            compare_reals(
                &transverse_standard
                    .solid_volume(transverse_standard_solid)
                    .unwrap(),
                &Real::from(32),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let ArenaBooleanResult::Solid {
            model: reversed_operands,
            solid: reversed_solid,
        } = intersection(&transverse_slab, transverse_slab_solid, &sweep, sweep_solid).unwrap()
        else {
            panic!("intersection must remain symmetric across operand order");
        };
        assert_eq!(
            compare_reals(
                &reversed_operands.solid_volume(reversed_solid).unwrap(),
                &Real::from(32),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let mut by_face =
            std::collections::HashMap::<FaceId, Vec<crate::SurfaceIntersectionCurve>>::new();
        for pair in graph.intersections() {
            let FacePairTrim::SurfaceCurveFragments(fragments) = pair.trim() else {
                continue;
            };
            by_face
                .entry(pair.first_face())
                .or_default()
                .extend(fragments.iter().cloned());
        }
        let (face, fragments) = by_face
            .into_iter()
            .find(|(_, fragments)| fragments.len() == 2)
            .expect("a retained sweep side has both slab-boundary traces");

        let original_volume = sweep.solid_volume(sweep_solid).unwrap();
        let (partitioned, partition) = sweep
            .split_face_by_surface_curves(
                face,
                &fragments,
                crate::SurfaceIntersectionOperand::First,
            )
            .unwrap();
        assert_eq!(partition.faces.len(), 3);
        assert_eq!(partition.traces.len(), 2);
        assert_eq!(
            compare_reals(
                &partitioned.solid_volume(sweep_solid).unwrap(),
                &original_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
        for trace in partition.traces {
            for split in trace.splits {
                assert_eq!(
                    partitioned
                        .uses_of_edge(split.open().unwrap().face.edge)
                        .unwrap()
                        .len(),
                    2
                );
            }
        }
        let json = partitioned.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Intersect open Bézier and NURBS patches with a trimmed plane. Check chart
    /// replay, paired uses of the cut edge, the native NURBS interval `[2, 4]` and
    /// the typed error for an unknown face.
    #[test]
    fn face_intersection_clips_open_tensor_iso_curves_without_solid_ownership() {
        let controls = vec![
            vec![p(0, 0, 0), p(1, 2, 0), p(2, 0, 0)],
            vec![p(0, 0, 2), p(1, 2, 2), p(2, 0, 2)],
        ];
        let weights = vec![
            vec![Real::one(), Real::from(2), Real::one()],
            vec![Real::one(), Real::from(2), Real::one()],
        ];
        let (patch, patch_face) =
            crate::construction::rational_bezier_patch(controls, weights).unwrap();
        let (plane_model, plane_solid) =
            crate::construction::cuboid(p(-1, -1, 1), p(3, 3, 2)).unwrap();
        let plane_face = FaceId::from_index(0).unwrap();
        assert!(
            plane_model
                .shell(plane_model.solid(plane_solid).unwrap().outer())
                .unwrap()
                .faces()
                .contains(&plane_face)
        );

        let pair = intersect_faces(&patch, patch_face, &plane_model, plane_face)
            .unwrap()
            .expect("open tensor face meets the trimmed plane face");
        assert!(matches!(
            pair.relation(),
            FacePairRelation::Exact(SurfaceSurfaceIntersection::Curve(curve))
                if curve.curve().kind() == crate::Curve3Kind::RationalBezier
        ));
        let FacePairTrim::SurfaceCurveFragments(fragments) = pair.trim() else {
            panic!("contained tensor iso-curve must survive both face trims");
        };
        assert_eq!(fragments.len(), 1);
        assert_surface_fragment_replays(
            &fragments[0],
            face_surface(&patch, patch_face),
            face_surface(&plane_model, plane_face),
        );
        let half = (Real::one() / Real::from(2)).unwrap();
        let point = fragments[0].curve().evaluate_real(&half).unwrap();
        let patch_surface = face_surface(&patch, patch_face);
        let expected = patch_surface
            .evaluate_real(&crate::Point2::new(half.clone(), half.clone()))
            .unwrap();
        assert_eq!(
            point3_equal(&point, &expected, crate::STRICT_PREDICATES).value(),
            Some(true)
        );
        assert_eq!(
            plane_model.classify_point(plane_solid, &point).unwrap(),
            crate::SolidPointLocation::Boundary
        );
        let original_counts = patch.counts();
        let (split_patch, split) = patch
            .split_face_by_surface_curve(
                patch_face,
                &fragments[0],
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        assert_eq!(split_patch.counts().faces, original_counts.faces + 1);
        assert_eq!(
            split_patch
                .uses_of_edge(split.open().unwrap().face.edge)
                .unwrap()
                .len(),
            2
        );
        assert_eq!(
            split_patch
                .curve(
                    split_patch
                        .edge(split.open().unwrap().face.edge)
                        .unwrap()
                        .curve(),
                )
                .unwrap()
                .kind(),
            crate::Curve3Kind::RationalBezier
        );
        crate::ImportedModel::from_json(
            &split_patch.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();

        let reverse = intersect_faces(&plane_model, plane_face, &patch, patch_face)
            .unwrap()
            .expect("face intersection is symmetric");
        let FacePairTrim::SurfaceCurveFragments(reverse_fragments) = reverse.trim() else {
            panic!("reversed operands must retain the same tensor iso-curve");
        };
        assert_eq!(reverse_fragments.len(), 1);
        assert_surface_fragment_replays(
            &reverse_fragments[0],
            face_surface(&plane_model, plane_face),
            face_surface(&patch, patch_face),
        );
        assert_eq!(
            point3_equal(
                &reverse_fragments[0].curve().evaluate_real(&half).unwrap(),
                &point,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(true)
        );

        let (nurbs, nurbs_face) = crate::construction::nurbs_patch(
            2,
            1,
            vec![
                vec![p(0, 0, 0), p(1, 2, 0), p(2, 0, 0)],
                vec![p(0, 0, 3), p(1, 2, 3), p(2, 0, 3)],
            ],
            vec![
                vec![Real::one(), Real::from(2), Real::one()],
                vec![Real::one(), Real::from(2), Real::one()],
            ],
            vec![
                Real::from(2),
                Real::from(2),
                Real::from(2),
                Real::from(4),
                Real::from(4),
                Real::from(4),
            ],
            vec![Real::zero(), Real::zero(), Real::one(), Real::one()],
        )
        .unwrap();
        let nurbs_pair = intersect_faces(&nurbs, nurbs_face, &plane_model, plane_face)
            .unwrap()
            .expect("open NURBS face meets the trimmed plane face");
        let FacePairTrim::SurfaceCurveFragments(nurbs_fragments) = nurbs_pair.trim() else {
            panic!("contained NURBS iso-curve must survive both face trims");
        };
        assert_eq!(nurbs_fragments.len(), 1);
        assert_surface_fragment_replays(
            &nurbs_fragments[0],
            face_surface(&nurbs, nurbs_face),
            face_surface(&plane_model, plane_face),
        );
        assert_eq!(nurbs_fragments[0].curve().kind(), crate::Curve3Kind::Nurbs);
        assert_eq!(
            nurbs_fragments[0]
                .curve()
                .domain()
                .represented_start()
                .unwrap(),
            &Real::from(2)
        );
        assert_eq!(
            nurbs_fragments[0]
                .curve()
                .domain()
                .represented_end()
                .unwrap(),
            &Real::from(4)
        );
        let (split_nurbs, nurbs_split) = nurbs
            .split_face_by_surface_curve(
                nurbs_face,
                &nurbs_fragments[0],
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        let split_edge = split_nurbs
            .edge(nurbs_split.open().unwrap().face.edge)
            .unwrap();
        assert_eq!(
            split_nurbs.curve(split_edge.curve()).unwrap().kind(),
            crate::Curve3Kind::Nurbs
        );
        assert_eq!(split_edge.domain().start().try_real(), Some(&Real::from(2)));
        assert_eq!(split_edge.domain().end().try_real(), Some(&Real::from(4)));
        assert_eq!(
            split_nurbs
                .uses_of_edge(nurbs_split.open().unwrap().face.edge)
                .unwrap()
                .len(),
            2
        );

        let unknown = FaceId::from_index(patch.counts().faces).unwrap();
        assert!(matches!(
            intersect_faces(&patch, unknown, &plane_model, plane_face),
            Err(BooleanError::Query(QueryError::InvalidReference {
                kind: crate::EntityKind::Face,
                ..
            }))
        ));
    }

    /// Find a retained planar fragment that splits its first face at a boundary edge.
    /// Require the split solid to keep volume eight and validate its archive.
    #[test]
    fn planar_graph_fragments_drive_exact_boundary_attached_face_splits() {
        let (first, first_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (second, second_solid) = crate::construction::cuboid(p(1, 1, 0), p(3, 3, 2)).unwrap();
        let graph = intersection_graph(&first, first_solid, &second, second_solid).unwrap();
        let split = graph.intersections().iter().find_map(|pair| {
            let FacePairTrim::CurveFragments(fragments) = pair.trim() else {
                return None;
            };
            fragments
                .iter()
                .find_map(|fragment| first.split_face_by_curve(pair.first_face(), fragment).ok())
        });
        let (split_model, split) =
            split.expect("at least one retained planar trace must split its first face");

        assert!(split.start_edge.is_some() || split.end_edge.is_some());
        assert_eq!(
            compare_reals(
                &split_model.solid_volume(first_solid).unwrap(),
                &Real::from(8),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        crate::ImportedModel::from_json(
            &split_model.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();
    }

    /// Cut the cylinder at two heights. Require eight circular fragments, partitions
    /// on four sides and two slab faces, and a cylindrical result of volume `8π` in
    /// either operand order.
    #[test]
    fn axial_cylinder_slab_intersection_retains_exact_latitude_pcurves() {
        let (cylinder, cylinder_solid) =
            crate::construction::cylinder(Real::from(2), Real::from(4)).unwrap();
        let (slab, slab_solid) = crate::construction::cuboid(p(-3, -3, 1), p(3, 3, 3)).unwrap();
        let graph = intersection_graph(&cylinder, cylinder_solid, &slab, slab_solid).unwrap();
        let latitude_pairs = graph
            .intersections()
            .iter()
            .filter(|pair| {
                matches!(
                    pair.relation(),
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Curve(_))
                ) && matches!(pair.trim(), FacePairTrim::SurfaceCurveFragments(_))
            })
            .collect::<Vec<_>>();
        assert_eq!(latitude_pairs.len(), 8);
        for pair in latitude_pairs {
            let FacePairTrim::SurfaceCurveFragments(fragments) = pair.trim() else {
                unreachable!("filtered retained latitude pair");
            };
            assert_eq!(fragments.len(), 1);
            let fragment = &fragments[0];
            assert_eq!(fragment.curve().kind(), crate::Curve3Kind::CircleArc);
            for pcurve in [fragment.first_pcurve(), fragment.second_pcurve()] {
                pcurve.materialize().unwrap();
            }
        }

        let (partitioned_cylinder, cylinder_partitions) = graph.partition_first_faces().unwrap();
        assert_eq!(cylinder_partitions.len(), 4);
        assert_eq!(
            compare_reals(
                &partitioned_cylinder.solid_volume(cylinder_solid).unwrap(),
                &cylinder.solid_volume(cylinder_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let (partitioned_slab, slab_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(slab_partitions.len(), 2);
        assert_eq!(
            compare_reals(
                &partitioned_slab.solid_volume(slab_solid).unwrap(),
                &slab.solid_volume(slab_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let result = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap();
        let ArenaBooleanResult::Solid { model, solid } = result else {
            panic!("axial cylinder/slab clipping must retain one exact cylinder");
        };
        let expected = Real::from(8) * Real::pi();
        assert!(model.faces().any(|(_, face)| {
            model.surface(face.surface()).unwrap().kind() == crate::SurfaceKind::Cylinder
        }));
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let json = model.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );

        for result in [
            intersection(&cylinder, cylinder_solid, &slab, slab_solid).unwrap(),
            intersection(&slab, slab_solid, &cylinder, cylinder_solid).unwrap(),
        ] {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("the standard API must preserve the exact axial cylinder clip");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }

        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [Real::from(5), -Real::from(2), Real::from(7)],
        );
        let oriented_cylinder = cylinder.transformed(&cyclic).unwrap();
        let oriented_slab = slab.transformed(&cyclic).unwrap();
        let ArenaBooleanResult::Solid {
            model: oriented,
            solid: oriented_solid,
        } = intersection(
            &oriented_cylinder,
            cylinder_solid,
            &oriented_slab,
            slab_solid,
        )
        .unwrap()
        else {
            panic!("rigidly oriented axial clipping must retain one exact cylinder");
        };
        assert_eq!(
            compare_reals(
                &oriented.solid_volume(oriented_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let reflected = model
            .transformed(&Matrix4::affine_nonuniform_scale([
                -Real::one(),
                Real::one(),
                Real::one(),
            ]))
            .unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Partition four conical sides and two slab faces with eight latitude fragments.
    /// Check for a retained cone and volume `19π/3` through operand reversal,
    /// reorientation and reflection.
    #[test]
    fn transverse_cone_frustum_slab_intersection_retains_exact_latitude_pcurves() {
        let (frustum, frustum_solid) =
            crate::construction::cone_frustum(Real::from(4), Real::one(), Real::from(3)).unwrap();
        let (slab, slab_solid) = crate::construction::cuboid(p(-5, -5, 1), p(5, 5, 2)).unwrap();
        let graph = intersection_graph(&frustum, frustum_solid, &slab, slab_solid).unwrap();
        let latitude_pairs = graph
            .intersections()
            .iter()
            .filter(|pair| {
                matches!(
                    pair.relation(),
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Curve(_))
                ) && matches!(pair.trim(), FacePairTrim::SurfaceCurveFragments(_))
            })
            .collect::<Vec<_>>();
        assert_eq!(latitude_pairs.len(), 8);
        for pair in latitude_pairs {
            let FacePairTrim::SurfaceCurveFragments(fragments) = pair.trim() else {
                unreachable!("filtered retained latitude pair");
            };
            assert_eq!(fragments.len(), 1);
            for pcurve in [fragments[0].first_pcurve(), fragments[0].second_pcurve()] {
                pcurve.materialize().unwrap();
            }
        }

        let (partitioned_frustum, frustum_partitions) = graph.partition_first_faces().unwrap();
        assert_eq!(frustum_partitions.len(), 4);
        assert_eq!(
            compare_reals(
                &partitioned_frustum.solid_volume(frustum_solid).unwrap(),
                &frustum.solid_volume(frustum_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let (_, slab_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(slab_partitions.len(), 2);

        let ArenaBooleanResult::Solid { model, solid } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("transverse frustum/slab clipping must retain one exact frustum");
        };
        let expected = (Real::from(19) * Real::pi() / Real::from(3)).unwrap();
        assert!(model.faces().any(|(_, face)| {
            model.surface(face.surface()).unwrap().kind() == crate::SurfaceKind::Cone
        }));
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let json = model.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );

        for (index, result) in [
            intersection(&frustum, frustum_solid, &slab, slab_solid).unwrap(),
            intersection(&slab, slab_solid, &frustum, frustum_solid).unwrap(),
        ]
        .into_iter()
        .enumerate()
        {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("the standard API must preserve the exact transverse frustum clip");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal),
                "operand order {index}"
            );
        }

        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_frustum = frustum.transformed(&cyclic).unwrap();
        let oriented_slab = slab.transformed(&cyclic).unwrap();
        let ArenaBooleanResult::Solid {
            model: oriented,
            solid: oriented_solid,
        } = intersection(&oriented_frustum, frustum_solid, &oriented_slab, slab_solid).unwrap()
        else {
            panic!("rigidly oriented transverse clipping must retain one exact frustum");
        };
        assert_eq!(
            compare_reals(
                &oriented.solid_volume(oriented_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let reflected = model
            .transformed(&Matrix4::affine_nonuniform_scale([
                Real::one(),
                -Real::one(),
                Real::one(),
            ]))
            .unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Use sixteen arcs with two materializable pcurves each to section a hollow
    /// revolution. Check partition volumes, retained profile, open bore, volume `15π`
    /// and area `40π`.
    #[test]
    fn transverse_revolution_slab_intersection_retains_exact_profile_sections() {
        let (revolution, revolution_solid) = crate::construction::revolve(&[
            crate::Point2::new(Real::one(), Real::zero()),
            crate::Point2::new(Real::from(4), Real::zero()),
            crate::Point2::new(Real::from(4), Real::from(3)),
            crate::Point2::new(Real::one(), Real::from(3)),
        ])
        .unwrap();
        let (slab, slab_solid) = crate::construction::cuboid(p(-5, -5, 1), p(5, 5, 2)).unwrap();
        let graph = intersection_graph(&revolution, revolution_solid, &slab, slab_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match pair.trim() {
                FacePairTrim::SurfaceCurveFragments(fragments) => Some(fragments),
                _ => None,
            })
            .flatten()
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 16);
        assert!(retained.iter().all(|trace| {
            trace.curve().kind() == crate::Curve3Kind::CircleArc
                && trace.first_pcurve().materialize().is_ok()
                && trace.second_pcurve().materialize().is_ok()
        }));

        let (partitioned_revolution, revolution_partitions) =
            graph.partition_first_faces().unwrap();
        assert_eq!(revolution_partitions.len(), 8);
        assert_eq!(
            compare_reals(
                &partitioned_revolution
                    .solid_volume(revolution_solid)
                    .unwrap(),
                &revolution.solid_volume(revolution_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let (partitioned_slab, slab_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(slab_partitions.len(), 2);
        assert_eq!(
            compare_reals(
                &partitioned_slab.solid_volume(slab_solid).unwrap(),
                &slab.solid_volume(slab_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let ArenaBooleanResult::Solid { model, solid } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("the transverse revolution slab must retain one exact solid");
        };
        let expected_volume = Real::from(15) * Real::pi();
        let expected_area = Real::from(40) * Real::pi();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let area = model
            .faces()
            .map(|(face, _)| model.face_area(face).unwrap())
            .fold(Real::zero(), |sum, face_area| sum + face_area);
        assert_eq!(
            compare_reals(&area, &expected_area, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        assert!(model.certified_revolution_profile(solid).is_some());
        for (point, expected) in [
            (p(2, 0, 1), SolidPointLocation::Boundary),
            (
                Point3::new(
                    Real::from(2),
                    Real::zero(),
                    (Real::from(3) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Inside,
            ),
            (
                Point3::new(
                    Real::zero(),
                    Real::zero(),
                    (Real::from(3) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Outside,
            ),
            (
                Point3::new(
                    Real::from(5),
                    Real::zero(),
                    (Real::from(3) / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Outside,
            ),
        ] {
            assert_eq!(model.classify_point(solid, &point).unwrap(), expected);
        }
        let json = model.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
        for result in [
            intersection(&revolution, revolution_solid, &slab, slab_solid).unwrap(),
            intersection(&slab, slab_solid, &revolution, revolution_solid).unwrap(),
        ] {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("the standard API must retain the revolution slab clip");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }
    }

    /// Require the clipped revolution to retain a curved profile with no native
    /// polygon list. Check matching interior samples in the profile and solid and
    /// volume `5081π/320` in both operand orders.
    #[test]
    fn transverse_nurbs_revolution_slab_retains_exact_spline_profile() {
        let cp = |x, y| hypercurve::Point2::new(Real::from(x), Real::from(y));
        let profile = hypercurve::CurvePath2::try_new(vec![
            hypercurve::Curve2::from(hypercurve::LineSeg2::try_new(cp(2, 0), cp(4, 0)).unwrap()),
            hypercurve::Curve2::try_nurbs(
                2,
                vec![cp(4, 0), cp(5, 1), cp(4, 2)],
                vec![Real::one(); 3],
                vec![
                    Real::zero(),
                    Real::zero(),
                    Real::zero(),
                    Real::one(),
                    Real::one(),
                    Real::one(),
                ],
            )
            .unwrap(),
            hypercurve::Curve2::from(hypercurve::LineSeg2::try_new(cp(4, 2), cp(2, 2)).unwrap()),
            hypercurve::Curve2::from(hypercurve::LineSeg2::try_new(cp(2, 2), cp(2, 0)).unwrap()),
        ])
        .unwrap();
        let (revolution, revolution_solid) = crate::construction::revolve_path(&profile).unwrap();
        let slab_min = Point3::new(
            Real::from(-6),
            Real::from(-6),
            (Real::one() / Real::from(2)).unwrap(),
        );
        let slab_max = Point3::new(
            Real::from(6),
            Real::from(6),
            (Real::from(3) / Real::from(2)).unwrap(),
        );
        let (slab, slab_solid) = crate::construction::cuboid(slab_min, slab_max).unwrap();

        let graph = intersection_graph(&revolution, revolution_solid, &slab, slab_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let ArenaBooleanResult::Solid { model, solid } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("the transverse NURBS revolution clip must retain one exact solid");
        };
        let expected = (Real::from(5_081) * Real::pi() / Real::from(320)).unwrap();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let certificate = model
            .certified_revolution_profile(solid)
            .expect("the curved revolution profile remains available to later Booleans");
        assert!(certificate.native_polygons().is_none());
        assert_eq!(
            certificate
                .region()
                .unwrap()
                .classify_point(&cp(3, 1).into())
                .unwrap(),
            RegionPointLocation::Inside
        );
        assert_eq!(
            model.classify_point(solid, &p(3, 0, 1)).unwrap(),
            SolidPointLocation::Inside
        );
        let json = model.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );

        for result in [
            intersection(&revolution, revolution_solid, &slab, slab_solid).unwrap(),
            intersection(&slab, slab_solid, &revolution, revolution_solid).unwrap(),
        ] {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("the standard API must retain the exact NURBS revolution clip");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }
    }

    /// Clip across a multi-span NURBS profile at a knot. Check the resulting solid by
    /// membership, replay and volume `223π/24` in both operand orders.
    #[test]
    fn transverse_multi_span_nurbs_revolution_deduplicates_exact_knot_seam() {
        let cp = |x, y| hypercurve::Point2::new(Real::from(x), Real::from(y));
        let profile = hypercurve::CurvePath2::try_new(vec![
            hypercurve::Curve2::from(hypercurve::LineSeg2::try_new(cp(2, 0), cp(4, 0)).unwrap()),
            hypercurve::Curve2::try_nurbs(
                1,
                vec![cp(4, 0), cp(5, 1), cp(4, 2)],
                vec![Real::one(), Real::from(2), Real::from(3)],
                vec![
                    Real::zero(),
                    Real::zero(),
                    Real::one(),
                    Real::from(2),
                    Real::from(2),
                ],
            )
            .unwrap(),
            hypercurve::Curve2::from(hypercurve::LineSeg2::try_new(cp(4, 2), cp(2, 2)).unwrap()),
            hypercurve::Curve2::from(hypercurve::LineSeg2::try_new(cp(2, 2), cp(2, 0)).unwrap()),
        ])
        .unwrap();
        let (revolution, revolution_solid) = crate::construction::revolve_path(&profile).unwrap();
        let slab_min = p(-6, -6, 1);
        let slab_max = Point3::new(
            Real::from(6),
            Real::from(6),
            (Real::from(3) / Real::from(2)).unwrap(),
        );
        let (slab, slab_solid) = crate::construction::cuboid(slab_min, slab_max).unwrap();

        let graph = intersection_graph(&revolution, revolution_solid, &slab, slab_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let ArenaBooleanResult::Solid { model, solid } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("the multi-span NURBS knot-seam clip must retain one exact solid");
        };
        let expected = (Real::from(223) * Real::pi() / Real::from(24)).unwrap();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for (point, expected_location) in [
            (
                Point3::new(
                    Real::from(4),
                    Real::zero(),
                    (Real::from(5) / Real::from(4)).unwrap(),
                ),
                SolidPointLocation::Inside,
            ),
            (
                Point3::new(
                    (Real::from(19) / Real::from(4)).unwrap(),
                    Real::zero(),
                    (Real::from(5) / Real::from(4)).unwrap(),
                ),
                SolidPointLocation::Boundary,
            ),
            (
                Point3::new(
                    Real::from(5),
                    Real::zero(),
                    (Real::from(5) / Real::from(4)).unwrap(),
                ),
                SolidPointLocation::Outside,
            ),
        ] {
            assert_eq!(
                model.classify_point(solid, &point).unwrap(),
                expected_location
            );
        }
        let json = model.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );

        for result in [
            intersection(&revolution, revolution_solid, &slab, slab_solid).unwrap(),
            intersection(&slab, slab_solid, &revolution, revolution_solid).unwrap(),
        ] {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("the standard API must retain the exact multi-span NURBS clip");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }
    }

    /// Cut a frustum along two generators. Check three cone faces and three planes,
    /// half volume and surface area. Exercise complementary selections, compact
    /// replay and transformed interior points.
    #[test]
    fn axial_cone_rays_partition_an_exact_half_frustum_cut() {
        let (frustum, frustum_solid) =
            crate::construction::cone_frustum(Real::from(4), Real::one(), Real::from(3)).unwrap();
        let diagonal = (Real::one() / Real::from(2).sqrt().unwrap()).unwrap();
        let frame_rotation = Matrix4::affine_orthonormal(
            [
                [diagonal.clone(), -diagonal.clone(), Real::zero()],
                [diagonal.clone(), diagonal, Real::zero()],
                [Real::zero(), Real::zero(), Real::one()],
            ],
            [Real::zero(), Real::zero(), Real::zero()],
        );
        let frustum = frustum.transformed(&frame_rotation).unwrap();
        let (cutter, cutter_solid) = crate::construction::cuboid(p(0, -5, -1), p(5, 5, 4)).unwrap();

        let graph = intersection_graph(&frustum, frustum_solid, &cutter, cutter_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match pair.trim() {
                FacePairTrim::SurfaceCurveFragments(fragments) => Some(fragments),
                _ => None,
            })
            .flatten()
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 2);
        assert!(retained.iter().all(|trace| {
            trace.curve().kind() == crate::Curve3Kind::Line
                && trace.first_pcurve().materialize().is_ok()
                && trace.second_pcurve().materialize().is_ok()
        }));

        let (partitioned_frustum, frustum_partitions) = graph.partition_first_faces().unwrap();
        assert_eq!(frustum_partitions.len(), 4);
        assert_eq!(
            compare_reals(
                &partitioned_frustum.solid_volume(frustum_solid).unwrap(),
                &frustum.solid_volume(frustum_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let (partitioned_cutter, cutter_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(cutter_partitions.len(), 1);
        assert_eq!(
            compare_reals(
                &partitioned_cutter.solid_volume(cutter_solid).unwrap(),
                &cutter.solid_volume(cutter_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let ArenaBooleanResult::Solid { model, solid } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("the selected axial half-frustum must be one exact solid");
        };
        let expected_volume = (Real::from(21) * Real::pi() / Real::from(2)).unwrap();
        let expected_area = ((Real::from(15) * Real::from(2).sqrt().unwrap() + Real::from(17))
            * Real::pi()
            / Real::from(2))
        .unwrap()
            + Real::from(15);
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let area = model
            .faces()
            .map(|(face, _)| model.face_area(face).unwrap())
            .fold(Real::zero(), |sum, face_area| sum + face_area);
        assert_eq!(
            compare_reals(&area, &expected_area, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            model
                .faces()
                .filter(|(_, face)| {
                    model.surface(face.surface()).unwrap().kind() == crate::SurfaceKind::Cone
                })
                .count(),
            3
        );
        assert_eq!(
            model
                .faces()
                .filter(|(_, face)| {
                    model.surface(face.surface()).unwrap().kind() == crate::SurfaceKind::Plane
                })
                .count(),
            3
        );
        assert!(model.certified_cone_frustum_profile(solid).is_none());

        let height = (Real::from(3) / Real::from(2)).unwrap();
        let interior = Point3::new(Real::one(), Real::zero(), height.clone());
        let excluded = Point3::new(-Real::one(), Real::zero(), height.clone());
        for (point, location) in [
            (interior.clone(), SolidPointLocation::Inside),
            (excluded.clone(), SolidPointLocation::Outside),
            (
                Point3::new(Real::zero(), Real::one(), height.clone()),
                SolidPointLocation::Boundary,
            ),
            (
                Point3::new(
                    (Real::from(5) / Real::from(2)).unwrap(),
                    Real::zero(),
                    height,
                ),
                SolidPointLocation::Boundary,
            ),
            (p(1, 0, 0), SolidPointLocation::Boundary),
            (p(0, 0, 4), SolidPointLocation::Outside),
        ] {
            assert_eq!(model.classify_point(solid, &point).unwrap(), location);
        }

        let json = model.to_json().unwrap();
        let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(decoded.to_json().unwrap(), json);
        assert_eq!(
            compare_reals(
                &decoded.solid_volume(solid).unwrap(),
                &expected_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            decoded.classify_point(solid, &interior).unwrap(),
            SolidPointLocation::Inside
        );

        for (index, result) in [
            intersection(&frustum, frustum_solid, &cutter, cutter_solid).unwrap(),
            intersection(&cutter, cutter_solid, &frustum, frustum_solid).unwrap(),
            difference(&frustum, frustum_solid, &cutter, cutter_solid).unwrap(),
        ]
        .into_iter()
        .enumerate()
        {
            let ArenaBooleanResult::Solid {
                model: standard,
                solid: standard_solid,
            } = result
            else {
                panic!("axial frustum operation {index} must retain one exact half-frustum");
            };
            assert_eq!(
                compare_reals(
                    &standard.solid_volume(standard_solid).unwrap(),
                    &expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal),
                "operation {index}"
            );
            let standard_area = standard
                .faces()
                .map(|(face, _)| standard.face_area(face).unwrap())
                .fold(Real::zero(), |sum, face_area| sum + face_area);
            assert_eq!(
                compare_reals(&standard_area, &expected_area, crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal),
                "operation {index}"
            );
            assert!(
                standard
                    .certified_cone_frustum_profile(standard_solid)
                    .is_none(),
                "operation {index}"
            );
            let (retained, rejected) = if index == 2 {
                (&excluded, &interior)
            } else {
                (&interior, &excluded)
            };
            assert_eq!(
                standard.classify_point(standard_solid, retained).unwrap(),
                SolidPointLocation::Inside,
                "operation {index}"
            );
            assert_eq!(
                standard.classify_point(standard_solid, rejected).unwrap(),
                SolidPointLocation::Outside,
                "operation {index}"
            );
            let standard_json = standard.to_json().unwrap();
            assert!(
                standard_json.len() < 100_000,
                "operation {index} must retain canonical mixed-shell pcurves"
            );
            let standard_decoded =
                crate::ImportedModel::from_json(&standard_json, &crate::ArchiveLimits::default())
                    .unwrap()
                    .validate()
                    .unwrap();
            assert_eq!(
                standard_decoded.to_json().unwrap(),
                standard_json,
                "operation {index}"
            );
        }

        let reflection = Matrix4::affine_nonuniform_scale([-Real::one(), Real::one(), Real::one()]);
        let reflected = model.transformed(&reflection).unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(solid).unwrap(),
                &expected_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            reflected.classify_point(solid, &excluded).unwrap(),
            SolidPointLocation::Inside
        );
        let reflected_json = reflected.to_json().unwrap();
        assert!(
            reflected_json.len() < 100_000,
            "reflection must retain canonical mixed-shell pcurves"
        );
        assert_eq!(
            crate::ImportedModel::from_json(&reflected_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            reflected_json
        );

        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_frustum = frustum.transformed(&cyclic).unwrap();
        let oriented_cutter = cutter.transformed(&cyclic).unwrap();
        let ArenaBooleanResult::Solid {
            model: oriented,
            solid: oriented_solid,
        } = intersection(
            &oriented_frustum,
            frustum_solid,
            &oriented_cutter,
            cutter_solid,
        )
        .unwrap()
        else {
            panic!("rigidly oriented axial clipping must retain one exact half-frustum");
        };
        assert_eq!(
            compare_reals(
                &oriented.solid_volume(oriented_solid).unwrap(),
                &expected_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            oriented
                .classify_point(oriented_solid, &p(-1, 7, 2))
                .unwrap(),
            SolidPointLocation::Inside
        );
    }

    /// Subtract a cutter after a rational rotation of the axial setup. Require a
    /// single half frustum with volume `21π/2` and stable encoding after replay.
    #[test]
    fn rationally_rotated_axial_frustum_difference_stitches_exactly() {
        let (frustum, frustum_solid) =
            crate::construction::cone_frustum(Real::from(4), Real::one(), Real::from(3)).unwrap();
        let three_fifths = (Real::from(3) / Real::from(5)).unwrap();
        let four_fifths = (Real::from(4) / Real::from(5)).unwrap();
        let rotation = Matrix4::affine_orthonormal(
            [
                [three_fifths.clone(), -four_fifths.clone(), Real::zero()],
                [four_fifths, three_fifths, Real::zero()],
                [Real::zero(), Real::zero(), Real::one()],
            ],
            [Real::zero(), Real::zero(), Real::zero()],
        );
        let frustum = frustum.transformed(&rotation).unwrap();
        let (cutter, cutter_solid) = crate::construction::cuboid(p(0, -5, -1), p(5, 5, 4)).unwrap();

        let ArenaBooleanResult::Solid { model, solid } =
            difference(&frustum, frustum_solid, &cutter, cutter_solid).unwrap()
        else {
            panic!("the rationally rotated axial difference must retain one exact half-frustum");
        };
        let expected = (Real::from(21) * Real::pi() / Real::from(2)).unwrap();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES,
            )
            .value(),
            Some(Ordering::Equal),
        );
        let json = model.to_json().unwrap();
        let replayed = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(
            compare_reals(
                &replayed.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES,
            )
            .value(),
            Some(Ordering::Equal),
        );
        assert_eq!(replayed.to_json().unwrap(), json);
    }

    /// Clip the torus above a transverse plane. Require eight arcs with both charts,
    /// eight torus partitions and one slab partition. Check input volumes and the
    /// stitched upper section’s volume.
    #[test]
    fn transverse_torus_graph_partitions_both_exact_circle_supports() {
        let (torus, torus_solid) = crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        let (slab, slab_solid) = crate::construction::cuboid(
            Point3::new(-Real::from(5), -Real::from(5), half),
            p(5, 5, 2),
        )
        .unwrap();
        let graph = intersection_graph(&torus, torus_solid, &slab, slab_solid).unwrap();
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match pair.trim() {
                FacePairTrim::SurfaceCurveFragments(fragments) => Some(fragments),
                _ => None,
            })
            .flatten()
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 8);
        assert!(retained.iter().all(|trace| {
            trace.curve().kind() == crate::Curve3Kind::CircleArc
                && trace.first_pcurve().materialize().is_ok()
                && trace.second_pcurve().materialize().is_ok()
        }));

        let (partitioned_torus, torus_partitions) = graph.partition_first_faces().unwrap();
        assert_eq!(torus_partitions.len(), 8);
        assert_eq!(
            compare_reals(
                &partitioned_torus.solid_volume(torus_solid).unwrap(),
                &torus.solid_volume(torus_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let (partitioned_slab, slab_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(slab_partitions.len(), 1);
        assert_eq!(
            compare_reals(
                &partitioned_slab.solid_volume(slab_solid).unwrap(),
                &slab.solid_volume(slab_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let ArenaBooleanResult::Solid { model, solid } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("the upper torus band must stitch through its natural tangent closure");
        };
        let expected = Real::from(2) * Real::pi() * Real::pi()
            - (Real::from(3) * Real::pi() * Real::from(3).sqrt().unwrap() / Real::from(2)).unwrap();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Trim two common latitudes of coaxial tori to one fragment per retained pair.
    /// Replay each fragment, partition eight faces per torus and check reversed
    /// angles on the mirrored second torus.
    #[test]
    fn coaxial_torus_graph_partitions_both_exact_latitude_supports() {
        let (first, first_solid) = crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let (second, second_solid) =
            crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let second = second
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                Real::one(),
            ]))
            .unwrap();

        let graph = intersection_graph(&first, first_solid, &second, second_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match (pair.relation(), pair.trim()) {
                (
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Curves(curves)),
                    FacePairTrim::SurfaceCurveFragments(fragments),
                ) => Some((pair, curves, fragments)),
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 8);
        for (pair, curves, fragments) in retained {
            assert_eq!(curves.len(), 2);
            assert_eq!(fragments.len(), 1);
            assert!(curves.iter().all(|curve| {
                curve.curve().kind() == crate::Curve3Kind::CircleArc
                    && curve.first_pcurve().materialize().is_ok()
                    && curve.second_pcurve().materialize().is_ok()
            }));
            assert_surface_fragment_replays(
                &fragments[0],
                face_surface(&first, pair.first_face()),
                face_surface(&second, pair.second_face()),
            );
        }

        let first_volume = first.solid_volume(first_solid).unwrap();
        let second_volume = second.solid_volume(second_solid).unwrap();
        let (partitioned_first, first_partitions) = graph.partition_first_faces().unwrap();
        let (partitioned_second, second_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(first_partitions.len(), 8);
        assert_eq!(second_partitions.len(), 8);
        assert_eq!(
            compare_reals(
                &partitioned_first.solid_volume(first_solid).unwrap(),
                &first_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                &partitioned_second.solid_volume(second_solid).unwrap(),
                &second_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for model in [&partitioned_first, &partitioned_second] {
            let json = model.to_json().unwrap();
            let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(decoded.to_json().unwrap(), json);
        }

        let (mirrored, mirrored_solid) =
            crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let mirrored = mirrored
            .transformed(&Matrix4::affine_orthonormal(
                [
                    [Real::one(), Real::zero(), Real::zero()],
                    [Real::zero(), -Real::one(), Real::zero()],
                    [Real::zero(), Real::zero(), -Real::one()],
                ],
                [Real::zero(), Real::zero(), Real::one()],
            ))
            .unwrap();
        let graph = intersection_graph(&first, first_solid, &mirrored, mirrored_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match (pair.relation(), pair.trim()) {
                (
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Curves(curves)),
                    FacePairTrim::SurfaceCurveFragments(fragments),
                ) => Some((curves, fragments)),
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 8);
        assert!(retained.iter().all(|(curves, fragments)| {
            curves.iter().all(|curve| {
                let pcurve = curve.second_pcurve().materialize().unwrap();
                compare_reals(
                    pcurve
                        .curve()
                        .start()
                        .coordinates()
                        .expect("native fixture endpoint")
                        .x(),
                    &Real::tau(),
                    crate::STRICT_PREDICATES,
                )
                .value()
                    == Some(Ordering::Equal)
                    && compare_reals(
                        pcurve
                            .curve()
                            .end()
                            .coordinates()
                            .expect("native fixture endpoint")
                            .x(),
                        &Real::zero(),
                        crate::STRICT_PREDICATES,
                    )
                    .value()
                        == Some(Ordering::Equal)
            }) && fragments.len() == 1
        }));
        let mirrored_volume = mirrored.solid_volume(mirrored_solid).unwrap();
        let (partitioned_mirrored, mirrored_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(mirrored_partitions.len(), 8);
        assert_eq!(
            compare_reals(
                &partitioned_mirrored.solid_volume(mirrored_solid).unwrap(),
                &mirrored_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Reassemble the eight sphere–torus fragments into two traces on one sphere
    /// face. Check eight torus partitions, preserved volumes and the mirrored torus’s
    /// reversed longitude.
    #[test]
    fn coaxial_sphere_torus_graph_partitions_both_exact_latitude_supports() {
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(3)).unwrap();
        let (torus, torus_solid) = crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let graph = intersection_graph(&sphere, sphere_solid, &torus, torus_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match (pair.relation(), pair.trim()) {
                (
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Curves(curves)),
                    FacePairTrim::SurfaceCurveFragments(fragments),
                ) => Some((pair, curves, fragments)),
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 8);
        for (pair, curves, fragments) in retained {
            assert_eq!(curves.len(), 2);
            assert_eq!(fragments.len(), 1);
            assert_surface_fragment_replays(
                &fragments[0],
                face_surface(&sphere, pair.first_face()),
                face_surface(&torus, pair.second_face()),
            );
        }

        let sphere_volume = sphere.solid_volume(sphere_solid).unwrap();
        let torus_volume = torus.solid_volume(torus_solid).unwrap();
        let (partitioned_sphere, sphere_partitions) = graph.partition_first_faces().unwrap();
        let (partitioned_torus, torus_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(sphere_partitions.len(), 1);
        assert_eq!(sphere_partitions[0].traces.len(), 2);
        assert_eq!(torus_partitions.len(), 8);
        assert_eq!(
            compare_reals(
                &partitioned_sphere.solid_volume(sphere_solid).unwrap(),
                &sphere_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                &partitioned_torus.solid_volume(torus_solid).unwrap(),
                &torus_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for model in [&partitioned_sphere, &partitioned_torus] {
            let json = model.to_json().unwrap();
            let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(decoded.to_json().unwrap(), json);
        }

        let (mirrored, mirrored_solid) =
            crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let mirrored = mirrored
            .transformed(&Matrix4::affine_orthonormal(
                [
                    [Real::one(), Real::zero(), Real::zero()],
                    [Real::zero(), -Real::one(), Real::zero()],
                    [Real::zero(), Real::zero(), -Real::one()],
                ],
                [Real::zero(), Real::zero(), Real::zero()],
            ))
            .unwrap();
        let graph = intersection_graph(&sphere, sphere_solid, &mirrored, mirrored_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match (pair.relation(), pair.trim()) {
                (
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Curves(curves)),
                    FacePairTrim::SurfaceCurveFragments(fragments),
                ) => Some((curves, fragments)),
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 8);
        assert!(retained.iter().all(|(curves, fragments)| {
            curves.iter().all(|curve| {
                let pcurve = curve.second_pcurve().materialize().unwrap();
                compare_reals(
                    pcurve
                        .curve()
                        .start()
                        .coordinates()
                        .expect("native fixture endpoint")
                        .x(),
                    &Real::tau(),
                    crate::STRICT_PREDICATES,
                )
                .value()
                    == Some(Ordering::Equal)
                    && compare_reals(
                        pcurve
                            .curve()
                            .end()
                            .coordinates()
                            .expect("native fixture endpoint")
                            .x(),
                        &Real::zero(),
                        crate::STRICT_PREDICATES,
                    )
                    .value()
                        == Some(Ordering::Equal)
            }) && fragments.len() == 1
        }));
        let (partitioned_mirrored, mirrored_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(mirrored_partitions.len(), 8);
        assert_eq!(
            compare_reals(
                &partitioned_mirrored.solid_volume(mirrored_solid).unwrap(),
                &torus_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Recover two latitude traces on each of four cylinder sides against eight torus
    /// faces. Check both chart lifts and partition volumes, then reverse the torus
    /// frame and verify its angular traversal.
    #[test]
    fn coaxial_cylinder_torus_graph_partitions_both_exact_latitude_supports() {
        let (cylinder, cylinder_solid) =
            crate::construction::cylinder((Real::from(7) / Real::from(2)).unwrap(), Real::from(4))
                .unwrap();
        let cylinder = cylinder
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                -Real::from(2),
            ]))
            .unwrap();
        let (torus, torus_solid) = crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let graph = intersection_graph(&cylinder, cylinder_solid, &torus, torus_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match (pair.relation(), pair.trim()) {
                (
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Curves(curves)),
                    FacePairTrim::SurfaceCurveFragments(fragments),
                ) if face_surface(&cylinder, pair.first_face()).kind()
                    == crate::SurfaceKind::Cylinder =>
                {
                    Some((pair, curves, fragments))
                }
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 8);
        for (pair, curves, fragments) in retained {
            assert_eq!(curves.len(), 2);
            assert_eq!(fragments.len(), 1);
            assert_surface_fragment_replays(
                &fragments[0],
                face_surface(&cylinder, pair.first_face()),
                face_surface(&torus, pair.second_face()),
            );
        }

        let cylinder_volume = cylinder.solid_volume(cylinder_solid).unwrap();
        let torus_volume = torus.solid_volume(torus_solid).unwrap();
        let (partitioned_cylinder, cylinder_partitions) = graph.partition_first_faces().unwrap();
        let (partitioned_torus, torus_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(cylinder_partitions.len(), 4);
        assert!(
            cylinder_partitions
                .iter()
                .all(|partition| partition.traces.len() == 2)
        );
        assert_eq!(torus_partitions.len(), 8);
        assert_eq!(
            compare_reals(
                &partitioned_cylinder.solid_volume(cylinder_solid).unwrap(),
                &cylinder_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                &partitioned_torus.solid_volume(torus_solid).unwrap(),
                &torus_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for model in [&partitioned_cylinder, &partitioned_torus] {
            let json = model.to_json().unwrap();
            let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(decoded.to_json().unwrap(), json);
        }

        let (mirrored, mirrored_solid) =
            crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let mirrored = mirrored
            .transformed(&Matrix4::affine_orthonormal(
                [
                    [Real::one(), Real::zero(), Real::zero()],
                    [Real::zero(), -Real::one(), Real::zero()],
                    [Real::zero(), Real::zero(), -Real::one()],
                ],
                [Real::zero(), Real::zero(), Real::zero()],
            ))
            .unwrap();
        let graph =
            intersection_graph(&cylinder, cylinder_solid, &mirrored, mirrored_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match (pair.relation(), pair.trim()) {
                (
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Curves(curves)),
                    FacePairTrim::SurfaceCurveFragments(fragments),
                ) if face_surface(&cylinder, pair.first_face()).kind()
                    == crate::SurfaceKind::Cylinder =>
                {
                    Some((curves, fragments))
                }
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 8);
        assert!(retained.iter().all(|(curves, fragments)| {
            curves.iter().all(|curve| {
                let pcurve = curve.second_pcurve().materialize().unwrap();
                compare_reals(
                    pcurve
                        .curve()
                        .start()
                        .coordinates()
                        .expect("native fixture endpoint")
                        .x(),
                    &Real::tau(),
                    crate::STRICT_PREDICATES,
                )
                .value()
                    == Some(Ordering::Equal)
                    && compare_reals(
                        pcurve
                            .curve()
                            .end()
                            .coordinates()
                            .expect("native fixture endpoint")
                            .x(),
                        &Real::zero(),
                        crate::STRICT_PREDICATES,
                    )
                    .value()
                        == Some(Ordering::Equal)
            }) && fragments.len() == 1
        }));
        let (partitioned_mirrored, mirrored_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(mirrored_partitions.len(), 8);
        assert_eq!(
            compare_reals(
                &partitioned_mirrored.solid_volume(mirrored_solid).unwrap(),
                &torus_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Trim each of eight cone–torus pairs to one fragment. Require two traces per
    /// frustum side, volume-preserving partitions and a switch from descending to
    /// ascending torus angle under reflection.
    #[test]
    fn coaxial_cone_torus_graph_partitions_both_exact_latitude_supports() {
        let (frustum, frustum_solid) =
            crate::construction::cone_frustum(Real::from(4), Real::from(2), Real::from(2)).unwrap();
        let (torus, torus_solid) =
            crate::construction::torus(Real::from(3), (Real::one() / Real::from(2)).unwrap())
                .unwrap();
        let torus = torus
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                Real::one(),
            ]))
            .unwrap();
        let graph = intersection_graph(&frustum, frustum_solid, &torus, torus_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match (pair.relation(), pair.trim()) {
                (
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Curves(curves)),
                    FacePairTrim::SurfaceCurveFragments(fragments),
                ) if face_surface(&frustum, pair.first_face()).kind()
                    == crate::SurfaceKind::Cone =>
                {
                    Some((pair, curves, fragments))
                }
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 8);
        for (pair, curves, fragments) in retained {
            assert_eq!(curves.len(), 2);
            assert_eq!(fragments.len(), 1);
            assert!(curves.iter().all(|curve| {
                let pcurve = curve.second_pcurve().materialize().unwrap();
                compare_reals(
                    pcurve
                        .curve()
                        .start()
                        .coordinates()
                        .expect("native fixture endpoint")
                        .x(),
                    &Real::tau(),
                    crate::STRICT_PREDICATES,
                )
                .value()
                    == Some(Ordering::Equal)
                    && compare_reals(
                        pcurve
                            .curve()
                            .end()
                            .coordinates()
                            .expect("native fixture endpoint")
                            .x(),
                        &Real::zero(),
                        crate::STRICT_PREDICATES,
                    )
                    .value()
                        == Some(Ordering::Equal)
            }));
            assert_surface_fragment_replays(
                &fragments[0],
                face_surface(&frustum, pair.first_face()),
                face_surface(&torus, pair.second_face()),
            );
        }

        let frustum_volume = frustum.solid_volume(frustum_solid).unwrap();
        let torus_volume = torus.solid_volume(torus_solid).unwrap();
        let (partitioned_frustum, frustum_partitions) = graph.partition_first_faces().unwrap();
        let (partitioned_torus, torus_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(frustum_partitions.len(), 4);
        assert!(
            frustum_partitions
                .iter()
                .all(|partition| partition.traces.len() == 2)
        );
        assert_eq!(torus_partitions.len(), 8);
        assert_eq!(
            compare_reals(
                &partitioned_frustum.solid_volume(frustum_solid).unwrap(),
                &frustum_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                &partitioned_torus.solid_volume(torus_solid).unwrap(),
                &torus_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for model in [&partitioned_frustum, &partitioned_torus] {
            let json = model.to_json().unwrap();
            let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(decoded.to_json().unwrap(), json);
        }

        let (matching, matching_solid) =
            crate::construction::torus(Real::from(3), (Real::one() / Real::from(2)).unwrap())
                .unwrap();
        let matching = matching
            .transformed(&Matrix4::affine_orthonormal(
                [
                    [Real::one(), Real::zero(), Real::zero()],
                    [Real::zero(), -Real::one(), Real::zero()],
                    [Real::zero(), Real::zero(), -Real::one()],
                ],
                [Real::zero(), Real::zero(), Real::one()],
            ))
            .unwrap();
        let graph = intersection_graph(&frustum, frustum_solid, &matching, matching_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match (pair.relation(), pair.trim()) {
                (
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Curves(curves)),
                    FacePairTrim::SurfaceCurveFragments(fragments),
                ) if face_surface(&frustum, pair.first_face()).kind()
                    == crate::SurfaceKind::Cone =>
                {
                    Some((curves, fragments))
                }
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 8);
        assert!(retained.iter().all(|(curves, fragments)| {
            curves.iter().all(|curve| {
                let pcurve = curve.second_pcurve().materialize().unwrap();
                compare_reals(
                    pcurve
                        .curve()
                        .start()
                        .coordinates()
                        .expect("native fixture endpoint")
                        .x(),
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                )
                .value()
                    == Some(Ordering::Equal)
                    && compare_reals(
                        pcurve
                            .curve()
                            .end()
                            .coordinates()
                            .expect("native fixture endpoint")
                            .x(),
                        &Real::tau(),
                        crate::STRICT_PREDICATES,
                    )
                    .value()
                        == Some(Ordering::Equal)
            }) && fragments.len() == 1
        }));
    }

    /// Stitch a half torus along two meridians. Require twelve toroidal faces and two
    /// disks, check area and volume and distinguish the two halves by membership
    /// through replay and rigid motion.
    #[test]
    fn axial_torus_graph_partitions_both_exact_meridian_supports() {
        let (torus, torus_solid) = crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let (cutter, cutter_solid) = crate::construction::cuboid(p(0, -5, -5), p(5, 5, 5)).unwrap();
        let diagonal = (Real::one() / Real::from(2).sqrt().unwrap()).unwrap();
        let rotation = Matrix4::affine_orthonormal(
            [
                [diagonal.clone(), -diagonal.clone(), Real::zero()],
                [diagonal.clone(), diagonal.clone(), Real::zero()],
                [Real::zero(), Real::zero(), Real::one()],
            ],
            [Real::zero(), Real::zero(), Real::zero()],
        );
        let cutter = cutter.transformed(&rotation).unwrap();

        let graph = intersection_graph(&torus, torus_solid, &cutter, cutter_solid).unwrap();
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match pair.trim() {
                FacePairTrim::SurfaceCurveFragments(fragments) => Some(fragments),
                _ => None,
            })
            .flatten()
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 8);
        assert!(retained.iter().all(|trace| {
            trace.curve().kind() == crate::Curve3Kind::CircleArc
                && trace.first_pcurve().materialize().is_ok()
                && trace.second_pcurve().materialize().is_ok()
        }));

        let (partitioned_torus, torus_partitions) = graph.partition_first_faces().unwrap();
        assert_eq!(torus_partitions.len(), 8);
        assert_eq!(
            compare_reals(
                &partitioned_torus.solid_volume(torus_solid).unwrap(),
                &torus.solid_volume(torus_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let (partitioned_cutter, cutter_partitions) = graph.partition_second_faces().unwrap();
        assert_eq!(cutter_partitions.len(), 1);
        assert_eq!(
            compare_reals(
                &partitioned_cutter.solid_volume(cutter_solid).unwrap(),
                &cutter.solid_volume(cutter_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let ArenaBooleanResult::Solid { model, solid } = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap()
        else {
            panic!("the selected axial half-torus must be one exact solid");
        };
        let expected_volume = Real::pi() * Real::pi() * Real::from(3);
        let expected_area = Real::from(6) * Real::pi() * Real::pi() + Real::from(2) * Real::pi();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let area = model
            .faces()
            .map(|(face, _)| model.face_area(face).unwrap())
            .fold(Real::zero(), |sum, face_area| sum + face_area);
        assert_eq!(
            compare_reals(&area, &expected_area, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            model
                .faces()
                .filter(|(_, face)| {
                    model.surface(face.surface()).unwrap().kind() == crate::SurfaceKind::Torus
                })
                .count(),
            12
        );
        assert_eq!(
            model
                .faces()
                .filter(|(_, face)| {
                    model.surface(face.surface()).unwrap().kind() == crate::SurfaceKind::Plane
                })
                .count(),
            2
        );
        assert!(model.certified_torus_profile(solid).is_none());

        let positive = crate::Vector3::from_xyz(diagonal.clone(), diagonal.clone(), Real::zero());
        let boundary_radial =
            crate::Vector3::from_xyz(-diagonal.clone(), diagonal.clone(), Real::zero());
        let interior = Point3::origin() + positive.clone() * Real::from(3);
        let excluded = Point3::origin() - positive.clone() * Real::from(3);
        let cut_boundary = Point3::origin() + boundary_radial * Real::from(3);
        let curved_boundary = Point3::origin() + positive * Real::from(4);
        for (point, location) in [
            (interior.clone(), SolidPointLocation::Inside),
            (excluded.clone(), SolidPointLocation::Outside),
            (cut_boundary, SolidPointLocation::Boundary),
            (curved_boundary, SolidPointLocation::Boundary),
            (Point3::origin(), SolidPointLocation::Outside),
        ] {
            assert_eq!(model.classify_point(solid, &point).unwrap(), location);
        }

        let json = model.to_json().unwrap();
        let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(decoded.to_json().unwrap(), json);
        assert_eq!(
            compare_reals(
                &decoded.solid_volume(solid).unwrap(),
                &expected_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            decoded.classify_point(solid, &interior).unwrap(),
            SolidPointLocation::Inside
        );

        for (index, result) in [
            intersection(&torus, torus_solid, &cutter, cutter_solid).unwrap(),
            intersection(&cutter, cutter_solid, &torus, torus_solid).unwrap(),
            difference(&torus, torus_solid, &cutter, cutter_solid).unwrap(),
        ]
        .into_iter()
        .enumerate()
        {
            let ArenaBooleanResult::Solid {
                model: standard,
                solid: standard_solid,
            } = result
            else {
                panic!("axial torus operation {index} must retain one exact half-torus");
            };
            assert_eq!(
                compare_reals(
                    &standard.solid_volume(standard_solid).unwrap(),
                    &expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal),
                "operation {index}"
            );
            assert!(
                standard.certified_torus_profile(standard_solid).is_none(),
                "operation {index}"
            );
            let standard_area = standard
                .faces()
                .map(|(face, _)| standard.face_area(face).unwrap())
                .fold(Real::zero(), |sum, face_area| sum + face_area);
            assert_eq!(
                compare_reals(&standard_area, &expected_area, crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal),
                "operation {index}"
            );
            let (retained, rejected) = if index == 2 {
                (&excluded, &interior)
            } else {
                (&interior, &excluded)
            };
            assert_eq!(
                standard.classify_point(standard_solid, retained).unwrap(),
                SolidPointLocation::Inside,
                "operation {index}"
            );
            assert_eq!(
                standard.classify_point(standard_solid, rejected).unwrap(),
                SolidPointLocation::Outside,
                "operation {index}"
            );
            let standard_json = standard.to_json().unwrap();
            let standard_decoded =
                crate::ImportedModel::from_json(&standard_json, &crate::ArchiveLimits::default())
                    .unwrap()
                    .validate()
                    .unwrap();
            assert_eq!(
                standard_decoded.to_json().unwrap(),
                standard_json,
                "operation {index}"
            );
            assert_eq!(
                compare_reals(
                    &standard_decoded.solid_volume(standard_solid).unwrap(),
                    &expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal),
                "operation {index}"
            );
        }

        let reflection = Matrix4::affine_nonuniform_scale([Real::one(), -Real::one(), Real::one()]);
        let reflected = model.transformed(&reflection).unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(solid).unwrap(),
                &expected_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let reflected_interior = Point3::new(
            Real::from(3) * diagonal.clone(),
            -Real::from(3) * diagonal.clone(),
            Real::zero(),
        );
        assert_eq!(
            reflected
                .classify_point(solid, &reflected_interior)
                .unwrap(),
            SolidPointLocation::Inside
        );
        let reflected_json = reflected.to_json().unwrap();
        let reflected_decoded =
            crate::ImportedModel::from_json(&reflected_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
        assert_eq!(reflected_decoded.to_json().unwrap(), reflected_json);
        assert_eq!(
            compare_reals(
                &reflected_decoded.solid_volume(solid).unwrap(),
                &expected_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            reflected_decoded
                .classify_point(solid, &reflected_interior)
                .unwrap(),
            SolidPointLocation::Inside
        );

        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_torus = torus.transformed(&cyclic).unwrap();
        let oriented_cutter = cutter.transformed(&cyclic).unwrap();
        let ArenaBooleanResult::Solid {
            model: oriented,
            solid: oriented_solid,
        } = intersection(&oriented_torus, torus_solid, &oriented_cutter, cutter_solid).unwrap()
        else {
            panic!("rigidly oriented axial clipping must retain one exact half-torus");
        };
        assert_eq!(
            compare_reals(
                &oriented.solid_volume(oriented_solid).unwrap(),
                &expected_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let oriented_interior = Point3::new(
            -Real::from(3),
            Real::from(6) + Real::from(3) * diagonal.clone(),
            Real::from(2) + Real::from(3) * diagonal,
        );
        assert_eq!(
            oriented
                .classify_point(oriented_solid, &oriented_interior)
                .unwrap(),
            SolidPointLocation::Inside
        );
    }

    /// Close the central torus band as one solid. Check membership across the slab
    /// boundary and compare the analytic volume after replay, operand reversal,
    /// reorientation and reflection.
    #[test]
    fn transverse_torus_central_band_stitches_as_an_exact_solid() {
        let (torus, torus_solid) = crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        let (slab, slab_solid) = crate::construction::cuboid(
            Point3::new(-Real::from(5), -Real::from(5), -half.clone()),
            Point3::new(Real::from(5), Real::from(5), half),
        )
        .unwrap();
        let graph = intersection_graph(&torus, torus_solid, &slab, slab_solid).unwrap();
        let result = graph
            .stitch_selected_faces(BooleanOperation::Intersection)
            .unwrap();
        let ArenaBooleanResult::Solid { model, solid } = result else {
            panic!("the transverse central torus band must be one exact solid");
        };
        let expected = Real::from(2) * Real::pi() * Real::pi()
            + Real::from(3) * Real::pi() * Real::from(3).sqrt().unwrap();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for (point, location) in [
            (p(3, 0, 0), SolidPointLocation::Inside),
            (
                Point3::new(
                    Real::from(3),
                    Real::zero(),
                    (Real::one() / Real::from(2)).unwrap(),
                ),
                SolidPointLocation::Boundary,
            ),
            (
                Point3::new(
                    Real::from(3),
                    Real::zero(),
                    (Real::from(3) / Real::from(4)).unwrap(),
                ),
                SolidPointLocation::Outside,
            ),
            (p(4, 0, 0), SolidPointLocation::Boundary),
            (p(0, 0, 0), SolidPointLocation::Outside),
        ] {
            assert_eq!(model.classify_point(solid, &point).unwrap(), location);
        }
        let json = model.to_json().unwrap();
        let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(decoded.to_json().unwrap(), json);
        assert_eq!(
            compare_reals(
                &decoded.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        for (index, result) in [
            intersection(&torus, torus_solid, &slab, slab_solid).unwrap(),
            intersection(&slab, slab_solid, &torus, torus_solid).unwrap(),
        ]
        .into_iter()
        .enumerate()
        {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("operand order {index} must preserve the exact torus band");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal),
                "operand order {index}"
            );
        }

        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [-Real::from(3), Real::from(6), Real::from(2)],
        );
        let oriented_torus = torus.transformed(&cyclic).unwrap();
        let oriented_slab = slab.transformed(&cyclic).unwrap();
        let ArenaBooleanResult::Solid {
            model: oriented,
            solid: oriented_solid,
        } = intersection(&oriented_torus, torus_solid, &oriented_slab, slab_solid).unwrap()
        else {
            panic!("rigidly oriented transverse clipping must retain one exact torus band");
        };
        assert_eq!(
            compare_reals(
                &oriented.solid_volume(oriented_solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let reflected = model
            .transformed(&Matrix4::affine_nonuniform_scale([
                Real::one(),
                -Real::one(),
                Real::one(),
            ]))
            .unwrap();
        assert_eq!(
            compare_reals(
                &reflected.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Require four partitions in increasing source-face order on each box. Each
    /// partitioned model gains eight faces while retaining volume eight and a valid
    /// archive.
    #[test]
    fn planar_graph_partitions_both_models_in_deterministic_face_order() {
        let (first, first_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (second, second_solid) = crate::construction::cuboid(p(1, 1, 0), p(3, 3, 2)).unwrap();
        let graph = intersection_graph(&first, first_solid, &second, second_solid).unwrap();

        let (first_partitioned, first_partitions) = graph.partition_first_planar_faces().unwrap();
        let (second_partitioned, second_partitions) =
            graph.partition_second_planar_faces().unwrap();

        assert_eq!(first_partitions.len(), 4);
        assert_eq!(second_partitions.len(), 4);
        assert!(
            first_partitions
                .windows(2)
                .all(|pair| pair[0].source_face < pair[1].source_face)
        );
        assert!(
            second_partitions
                .windows(2)
                .all(|pair| pair[0].source_face < pair[1].source_face)
        );
        assert_eq!(first_partitioned.counts().faces, first.counts().faces + 8);
        assert_eq!(second_partitioned.counts().faces, second.counts().faces + 8);
        assert_eq!(
            compare_reals(
                &first_partitioned.solid_volume(first_solid).unwrap(),
                &Real::from(8),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                &second_partitioned.solid_volume(second_solid).unwrap(),
                &Real::from(8),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for model in [first_partitioned, second_partitioned] {
            crate::ImportedModel::from_json(
                &model.to_json().unwrap(),
                &crate::ArchiveLimits::default(),
            )
            .unwrap()
            .validate()
            .unwrap();
        }
    }

    /// Check keep and discard actions on separated boxes, then resolve ownership on
    /// overlapping coplanar faces. Include the reversed inner wall of a difference
    /// and the unresolved boundary action before ownership is known.
    #[test]
    fn planar_face_selection_classifies_exact_witnesses_and_applies_operation_matrix() {
        let (first, first_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (disjoint, disjoint_solid) =
            crate::construction::cuboid(p(3, 0, 0), p(5, 2, 2)).unwrap();
        let disjoint_graph =
            intersection_graph(&first, first_solid, &disjoint, disjoint_solid).unwrap();

        let first_union = disjoint_graph
            .select_first_faces(BooleanOperation::Union)
            .unwrap();
        let second_union = disjoint_graph
            .select_second_faces(BooleanOperation::Union)
            .unwrap();
        assert!(first_union.partitions.is_empty());
        assert!(second_union.partitions.is_empty());
        assert_eq!(first_union.faces.len(), 6);
        assert_eq!(second_union.faces.len(), 6);
        assert!(first_union.faces.iter().all(|face| {
            face.location == SolidPointLocation::Outside && face.action == FaceSelectionAction::Keep
        }));
        assert!(second_union.faces.iter().all(|face| {
            face.location == SolidPointLocation::Outside && face.action == FaceSelectionAction::Keep
        }));

        let first_intersection = disjoint_graph
            .select_first_faces(BooleanOperation::Intersection)
            .unwrap();
        assert!(
            first_intersection
                .faces
                .iter()
                .all(|face| face.action == FaceSelectionAction::Discard)
        );
        let second_difference = disjoint_graph
            .select_second_faces(BooleanOperation::Difference)
            .unwrap();
        assert!(
            second_difference
                .faces
                .iter()
                .all(|face| face.action == FaceSelectionAction::Discard)
        );

        let (overlapping, overlapping_solid) =
            crate::construction::cuboid(p(1, 1, 0), p(3, 3, 2)).unwrap();
        let overlapping_graph =
            intersection_graph(&first, first_solid, &overlapping, overlapping_solid).unwrap();
        let selected = overlapping_graph
            .select_first_faces(BooleanOperation::Intersection)
            .unwrap();
        assert_eq!(selected.partitions.len(), 4);
        assert_eq!(selected.faces.len(), 14);
        assert!(
            selected
                .faces
                .iter()
                .any(|face| face.location == SolidPointLocation::Inside)
        );
        assert!(
            selected
                .faces
                .iter()
                .any(|face| face.location == SolidPointLocation::Outside)
        );
        assert!(selected.faces.iter().any(|face| {
            face.location == SolidPointLocation::Boundary
                && face.action == FaceSelectionAction::Keep
        }));
        assert!(
            selected
                .faces
                .iter()
                .all(|face| face.action != FaceSelectionAction::BoundaryNeedsResolution)
        );
        for operation in [
            BooleanOperation::Union,
            BooleanOperation::Intersection,
            BooleanOperation::Difference,
        ] {
            let first_selection = overlapping_graph.select_first_faces(operation).unwrap();
            let second_selection = overlapping_graph.select_second_faces(operation).unwrap();
            let first_boundary = first_selection
                .faces
                .iter()
                .filter(|face| face.location == SolidPointLocation::Boundary)
                .collect::<Vec<_>>();
            let second_boundary = second_selection
                .faces
                .iter()
                .filter(|face| face.location == SolidPointLocation::Boundary)
                .collect::<Vec<_>>();
            assert!(!first_boundary.is_empty());
            assert!(!second_boundary.is_empty());
            assert!(first_boundary.iter().all(|face| {
                face.action
                    == if operation == BooleanOperation::Difference {
                        FaceSelectionAction::Discard
                    } else {
                        FaceSelectionAction::Keep
                    }
            }));
            assert!(
                second_boundary
                    .iter()
                    .all(|face| face.action == FaceSelectionAction::Discard)
            );
        }
        crate::ImportedModel::from_json(
            &selected.model.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();

        assert_eq!(
            face_selection_action(
                BooleanOperation::Difference,
                false,
                SolidPointLocation::Inside,
            ),
            FaceSelectionAction::KeepReversed
        );
        assert_eq!(
            face_selection_action(BooleanOperation::Union, true, SolidPointLocation::Boundary,),
            FaceSelectionAction::BoundaryNeedsResolution
        );
    }

    /// Select one whole face per nested sphere. Keep the inner sphere for
    /// intersection and reverse it for subtraction. Check stitched volumes and replay
    /// for each operation.
    #[test]
    fn all_face_selection_classifies_boundaryless_spheres_without_fake_seams() {
        let (outer, outer_solid) = crate::construction::sphere(Real::from(2)).unwrap();
        let (inner, inner_solid) = crate::construction::sphere(Real::one()).unwrap();
        let graph = intersection_graph(&outer, outer_solid, &inner, inner_solid).unwrap();

        let outer_intersection = graph
            .select_first_faces(BooleanOperation::Intersection)
            .unwrap();
        assert_eq!(outer_intersection.faces.len(), 1);
        assert_eq!(
            outer_intersection.faces[0].location,
            SolidPointLocation::Outside
        );
        assert_eq!(
            outer_intersection.faces[0].action,
            FaceSelectionAction::Discard
        );

        let inner_intersection = graph
            .select_second_faces(BooleanOperation::Intersection)
            .unwrap();
        assert_eq!(inner_intersection.faces.len(), 1);
        assert_eq!(
            inner_intersection.faces[0].location,
            SolidPointLocation::Inside
        );
        assert_eq!(
            inner_intersection.faces[0].action,
            FaceSelectionAction::Keep
        );

        let outer_difference = graph
            .select_first_faces(BooleanOperation::Difference)
            .unwrap();
        let inner_difference = graph
            .select_second_faces(BooleanOperation::Difference)
            .unwrap();
        assert_eq!(outer_difference.faces[0].action, FaceSelectionAction::Keep);
        assert_eq!(
            inner_difference.faces[0].action,
            FaceSelectionAction::KeepReversed
        );

        for (operation, expected_volume) in [
            (
                BooleanOperation::Union,
                (Real::from(32) * Real::pi() / Real::from(3)).unwrap(),
            ),
            (
                BooleanOperation::Intersection,
                (Real::from(4) * Real::pi() / Real::from(3)).unwrap(),
            ),
            (
                BooleanOperation::Difference,
                (Real::from(28) * Real::pi() / Real::from(3)).unwrap(),
            ),
        ] {
            let ArenaBooleanResult::Solid { model, solid } =
                graph.stitch_selected_faces(operation).unwrap()
            else {
                panic!("nested spheres have one connected volumetric result");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            let json = model.to_json().unwrap();
            assert_eq!(
                crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                    .unwrap()
                    .validate()
                    .unwrap()
                    .to_json()
                    .unwrap(),
                json
            );
        }
    }

    /// Transfer disjoint torus shells into a two-solid union. Check that every face
    /// still uses a torus surface and the combined volume is `12π²`, then validate
    /// replay.
    #[test]
    fn all_face_stitching_transfers_intact_curved_shells_without_planar_fallbacks() {
        let (first, first_solid) = crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let (second, second_solid) =
            crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let second = second
            .transformed(&crate::Matrix4::affine_translation([
                Real::from(10),
                Real::zero(),
                Real::zero(),
            ]))
            .unwrap();
        let graph = intersection_graph(&first, first_solid, &second, second_solid).unwrap();
        let ArenaBooleanResult::Solids { model, solids } = graph
            .stitch_selected_faces(BooleanOperation::Union)
            .unwrap()
        else {
            panic!("disjoint tori must remain two connected curved solids");
        };
        assert_eq!(solids.len(), 2);
        assert!(model.faces().all(|(_, face)| {
            model.surface(face.surface()).unwrap().kind() == crate::SurfaceKind::Torus
        }));
        let volume = solids
            .iter()
            .map(|solid| model.solid_volume(*solid).unwrap())
            .fold(Real::zero(), |sum, volume| sum + volume);
        assert_eq!(
            compare_reals(
                &volume,
                &(Real::from(12) * Real::pi() * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let json = model.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Check which operand owns coincident planar material. For touching boxes only
    /// subtraction keeps the first contact face, and the second contributes no
    /// duplicate.
    #[test]
    fn coincident_planar_ownership_uses_material_side_truth_table() {
        let (first, first_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let identical_graph = intersection_graph(&first, first_solid, &first, first_solid).unwrap();
        for operation in [
            BooleanOperation::Union,
            BooleanOperation::Intersection,
            BooleanOperation::Difference,
        ] {
            let selected = identical_graph.select_first_faces(operation).unwrap();
            assert!(selected.partitions.is_empty());
            assert!(selected.faces.iter().all(|face| {
                face.location == SolidPointLocation::Boundary
                    && face.action
                        == if operation == BooleanOperation::Difference {
                            FaceSelectionAction::Discard
                        } else {
                            FaceSelectionAction::Keep
                        }
            }));
        }

        let (touching, touching_solid) =
            crate::construction::cuboid(p(2, 0, 0), p(4, 2, 2)).unwrap();
        let touching_graph =
            intersection_graph(&first, first_solid, &touching, touching_solid).unwrap();
        for operation in [
            BooleanOperation::Union,
            BooleanOperation::Intersection,
            BooleanOperation::Difference,
        ] {
            let first_selection = touching_graph.select_first_faces(operation).unwrap();
            let second_selection = touching_graph.select_second_faces(operation).unwrap();
            let first_boundary = first_selection
                .faces
                .iter()
                .find(|face| face.location == SolidPointLocation::Boundary)
                .expect("touching first face");
            let second_boundary = second_selection
                .faces
                .iter()
                .find(|face| face.location == SolidPointLocation::Boundary)
                .expect("touching second face");
            assert_eq!(
                first_boundary.action,
                if operation == BooleanOperation::Difference {
                    FaceSelectionAction::Keep
                } else {
                    FaceSelectionAction::Discard
                }
            );
            assert_eq!(second_boundary.action, FaceSelectionAction::Discard);
        }
    }

    /// Stitch overlapping boxes into one solid per operation and check volumes and
    /// replay. Require two components for separated union and empty results for
    /// disjoint intersection and self-subtraction.
    #[test]
    fn selected_planar_faces_stitch_into_exact_regularized_solids() {
        let (first, first_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (second, second_solid) = crate::construction::cuboid(p(1, 1, 0), p(3, 3, 2)).unwrap();
        let graph = intersection_graph(&first, first_solid, &second, second_solid).unwrap();
        for (operation, expected_volume) in [
            (BooleanOperation::Union, Real::from(14)),
            (BooleanOperation::Intersection, Real::from(2)),
            (BooleanOperation::Difference, Real::from(6)),
        ] {
            let result = graph
                .stitch_selected_faces(operation)
                .unwrap_or_else(|error| panic!("{operation:?} stitching failed: {error:?}"));
            let (model, solids) = match result {
                ArenaBooleanResult::Solid { model, solid } => (model, vec![solid]),
                ArenaBooleanResult::Solids { model, solids } => (model, solids),
                ArenaBooleanResult::Empty => panic!("overlapping cuboids have a volumetric result"),
            };
            assert_eq!(solids.len(), 1);
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solids[0]).unwrap(),
                    &expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            crate::ImportedModel::from_json(
                &model.to_json().unwrap(),
                &crate::ArchiveLimits::default(),
            )
            .unwrap()
            .validate()
            .unwrap();
        }

        let (disjoint, disjoint_solid) =
            crate::construction::cuboid(p(4, 0, 0), p(6, 2, 2)).unwrap();
        let disjoint_graph =
            intersection_graph(&first, first_solid, &disjoint, disjoint_solid).unwrap();
        assert!(matches!(
            disjoint_graph
                .stitch_selected_faces(BooleanOperation::Intersection)
                .unwrap(),
            ArenaBooleanResult::Empty
        ));
        let ArenaBooleanResult::Solids { model, solids } = disjoint_graph
            .stitch_selected_faces(BooleanOperation::Union)
            .unwrap()
        else {
            panic!("disjoint union must retain two connected solids");
        };
        assert_eq!(solids.len(), 2);
        assert_eq!(
            compare_reals(
                &(model.solid_volume(solids[0]).unwrap() + model.solid_volume(solids[1]).unwrap()),
                &Real::from(16),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let identical_graph = intersection_graph(&first, first_solid, &first, first_solid).unwrap();
        assert!(matches!(
            identical_graph
                .stitch_selected_faces(BooleanOperation::Difference)
                .unwrap(),
            ArenaBooleanResult::Empty
        ));
    }

    /// Cut a through hole in a box. Compare volumes for all three selections, sample
    /// the bore and remaining wall after subtraction and validate replay.
    #[test]
    fn contained_planar_selection_stitches_inner_walls_and_through_holes() {
        let (outer, outer_solid) = crate::construction::cuboid(p(0, 0, 0), p(4, 4, 2)).unwrap();
        let (inner, inner_solid) = crate::construction::cuboid(p(1, 1, 0), p(3, 3, 2)).unwrap();
        let graph = intersection_graph(&outer, outer_solid, &inner, inner_solid).unwrap();
        for (operation, expected_volume) in [
            (BooleanOperation::Union, Real::from(32)),
            (BooleanOperation::Intersection, Real::from(8)),
            (BooleanOperation::Difference, Real::from(24)),
        ] {
            let ArenaBooleanResult::Solid { model, solid } =
                graph.stitch_selected_faces(operation).unwrap()
            else {
                panic!("contained planar Boolean must produce one connected solid");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            if operation == BooleanOperation::Difference {
                assert_eq!(
                    model.classify_point(solid, &p(2, 2, 1)).unwrap(),
                    SolidPointLocation::Outside
                );
                let half = (Real::one() / Real::from(2)).unwrap();
                assert_eq!(
                    model
                        .classify_point(solid, &Point3::new(half.clone(), half, Real::one()))
                        .unwrap(),
                    SolidPointLocation::Inside
                );
            }
            crate::ImportedModel::from_json(
                &model.to_json().unwrap(),
                &crate::ArchiveLimits::default(),
            )
            .unwrap()
            .validate()
            .unwrap();
        }
    }

    /// Rotate and translate overlapping boxes together and check the public Boolean
    /// volumes. Repeat union and difference after permuting axes so their world-Z
    /// intervals differ.
    #[test]
    fn standard_boolean_api_falls_through_to_oriented_planar_brep_stitching() {
        let (first, first_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (second, second_solid) = crate::construction::cuboid(p(1, 1, 0), p(3, 3, 2)).unwrap();
        let three_fifths = (Real::from(3) / Real::from(5)).unwrap();
        let four_fifths = (Real::from(4) / Real::from(5)).unwrap();
        let transform = Matrix4::affine_orthonormal(
            [
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), three_fifths.clone(), -four_fifths.clone()],
                [Real::zero(), four_fifths, three_fifths],
            ],
            [Real::from(5), Real::from(7), Real::from(11)],
        );
        let first = first.transformed(&transform).unwrap();
        let second = second.transformed(&transform).unwrap();
        for (operation, expected_volume) in [
            (BooleanOperation::Union, Real::from(14)),
            (BooleanOperation::Intersection, Real::from(2)),
            (BooleanOperation::Difference, Real::from(6)),
        ] {
            let result = match operation {
                BooleanOperation::Union => {
                    union(&first, first_solid, &second, second_solid).unwrap()
                }
                BooleanOperation::Intersection => {
                    intersection(&first, first_solid, &second, second_solid).unwrap()
                }
                BooleanOperation::Difference => {
                    difference(&first, first_solid, &second, second_solid).unwrap()
                }
            };
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("oriented overlapping cuboids must produce one solid");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }

        let (first, first_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (second, second_solid) = crate::construction::cuboid(p(1, 1, 0), p(3, 3, 2)).unwrap();
        let cyclic = Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [Real::zero(), Real::zero(), Real::zero()],
        );
        let first = first.transformed(&cyclic).unwrap();
        let second = second.transformed(&cyclic).unwrap();
        for (result, expected_volume) in [
            (
                union(&first, first_solid, &second, second_solid).unwrap(),
                Real::from(14),
            ),
            (
                difference(&first, first_solid, &second, second_solid).unwrap(),
                Real::from(6),
            ),
        ] {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("incompatible world-z slabs must fall through to planar stitching");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }
    }

    /// Check positive intersection volume and interior membership of the transformed
    /// box center. Use that volume to verify union and subtraction identities and
    /// validate each archive.
    #[test]
    fn skew_cuboid_booleans_publish_exact_planar_shells() {
        let (first, first_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (second, second_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let three_fifths = (Real::from(3) / Real::from(5)).unwrap();
        let four_fifths = (Real::from(4) / Real::from(5)).unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        let transform = Matrix4::affine_orthonormal(
            [
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), three_fifths.clone(), -four_fifths.clone()],
                [Real::zero(), four_fifths.clone(), three_fifths.clone()],
            ],
            [half.clone(), half.clone(), half],
        );
        let second = second.transformed(&transform).unwrap();
        let ArenaBooleanResult::Solid { model, solid } =
            intersection(&first, first_solid, &second, second_solid).unwrap()
        else {
            panic!("overlapping skew cuboids must produce one convex solid");
        };
        let second_center = transform
            .transform_point3(&p(1, 1, 1))
            .expect("orthonormal transform");
        assert_eq!(
            model.classify_point(solid, &second_center).unwrap(),
            SolidPointLocation::Inside
        );
        assert_eq!(
            exact_order(&model.solid_volume(solid).unwrap(), &Real::zero()).unwrap(),
            Ordering::Greater
        );
        let intersection_volume = model.solid_volume(solid).unwrap();
        crate::ImportedModel::from_json(
            &model.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();

        for (result, expected_volume) in [
            (
                union(&first, first_solid, &second, second_solid).unwrap(),
                Real::from(16) - &intersection_volume,
            ),
            (
                difference(&first, first_solid, &second, second_solid).unwrap(),
                Real::from(8) - intersection_volume,
            ),
        ] {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("overlapping skew cuboid union/difference must remain connected");
            };
            assert_eq!(
                exact_order(&model.solid_volume(solid).unwrap(), &expected_volume).unwrap(),
                Ordering::Equal
            );
            crate::ImportedModel::from_json(
                &model.to_json().unwrap(),
                &crate::ArchiveLimits::default(),
            )
            .unwrap()
            .validate()
            .unwrap();
        }
    }

    /// Make the rotated cutter leave a nonmanifold line contact. Require the fallback
    /// error to retain the graph builder’s `SelfIntersectingSolidShell` diagnostic.
    #[test]
    fn difference_rejects_a_non_manifold_exact_line_contact() {
        let (first, first_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (second, second_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let three_fifths = (Real::from(3) / Real::from(5)).unwrap();
        let four_fifths = (Real::from(4) / Real::from(5)).unwrap();
        let transform = Matrix4::affine_orthonormal(
            [
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), three_fifths.clone(), -four_fifths.clone()],
                [Real::zero(), four_fifths, three_fifths],
            ],
            [
                (Real::one() / Real::from(2)).unwrap(),
                Real::one(),
                Real::zero(),
            ],
        );
        let second = second.transformed(&transform).unwrap();
        assert!(matches!(
            difference(&first, first_solid, &second, second_solid),
            Err(BooleanError::FallbackFailed { graph, .. })
                if matches!(
                    graph.as_ref(),
                    BooleanError::Construction(ConstructionError::Build(
                        crate::BuildError::SelfIntersectingSolidShell(_)
                    ))
                )
        ));
    }

    /// A gap of 1/25 leaves one cavity and volume seven. Check the
    /// removed center and replay the assembled solid.
    #[test]
    fn contained_skew_planar_difference_publishes_an_exact_void_shell() {
        let (outer, outer_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (inner, inner_solid) = crate::construction::cuboid(p(0, 0, 0), p(1, 1, 1)).unwrap();
        let transform = rational_corner_transform(13);
        let inner = inner.transformed(&transform).unwrap();
        let ArenaBooleanResult::Solid { model, solid } =
            difference(&outer, outer_solid, &inner, inner_solid).unwrap()
        else {
            panic!("strictly contained skew cuboid must become one void shell");
        };
        assert_eq!(model.solid(solid).unwrap().voids().len(), 1);
        assert_eq!(
            exact_order(&model.solid_volume(solid).unwrap(), &Real::from(7)).unwrap(),
            Ordering::Equal
        );
        let half = (Real::one() / Real::from(2)).unwrap();
        let inner_center = transform
            .transform_point3(&Point3::new(half.clone(), half.clone(), half))
            .unwrap();
        assert_eq!(
            model.classify_point(solid, &inner_center).unwrap(),
            SolidPointLocation::Outside
        );
        crate::ImportedModel::from_json(
            &model.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();
    }

    /// Closing that gap puts just the lowest corner on the exterior.
    /// Preserve the nesting diagnostic through the Boolean fallback.
    #[test]
    fn contained_skew_planar_difference_rejects_exact_point_contact() {
        let (outer, outer_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (inner, inner_solid) = crate::construction::cuboid(p(0, 0, 0), p(1, 1, 1)).unwrap();
        let inner = inner.transformed(&rational_corner_transform(12)).unwrap();
        assert!(matches!(
            difference(&outer, outer_solid, &inner, inner_solid),
            Err(BooleanError::FallbackFailed { graph, .. })
                if matches!(
                    graph.as_ref(),
                    BooleanError::Construction(ConstructionError::Build(
                        crate::BuildError::VoidShellOutside(_)
                    ))
                )
        ));
    }

    /// Retain the sphere’s tangency at `(1, 0, 0)` on a box face. Moving the trims
    /// away must classify the remaining point carriers as `NoContact`.
    #[test]
    fn intersection_graph_classifies_planar_point_contacts_against_face_trims() {
        let (sphere, sphere_solid) = crate::construction::sphere(Real::one()).unwrap();
        let (containing_face, containing_solid) =
            crate::construction::cuboid(p(1, -2, -2), p(3, 2, 2)).unwrap();
        let graph =
            intersection_graph(&sphere, sphere_solid, &containing_face, containing_solid).unwrap();
        let point_contacts = graph
            .intersections()
            .iter()
            .filter_map(|pair| match pair.trim() {
                FacePairTrim::PointContact(point) => Some(point),
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(point_contacts, vec![&p(1, 0, 0)]);

        let (missing_face, missing_solid) =
            crate::construction::cuboid(p(1, 1, -2), p(3, 3, 2)).unwrap();
        let graph =
            intersection_graph(&sphere, sphere_solid, &missing_face, missing_solid).unwrap();
        let trimmed_points = graph
            .intersections()
            .iter()
            .filter(|pair| {
                matches!(
                    pair.relation(),
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Point(_))
                )
            })
            .collect::<Vec<_>>();
        assert!(!trimmed_points.is_empty());
        assert!(
            trimmed_points
                .iter()
                .all(|pair| matches!(pair.trim(), FacePairTrim::NoContact))
        );
    }

    /// Place a box at the extended cone’s apex. Check broad-phase rejection and
    /// ensure the finite frustum contributes no apex point to the graph.
    #[test]
    fn intersection_graph_bounds_reject_unreachable_cone_apex_carriers() {
        let (frustum, frustum_solid) =
            crate::construction::cone_frustum(Real::from(2), Real::one(), Real::from(3)).unwrap();
        let (apex_plane, apex_solid) =
            crate::construction::cuboid(p(-1, -1, 6), p(1, 1, 7)).unwrap();
        let graph = intersection_graph(&frustum, frustum_solid, &apex_plane, apex_solid).unwrap();
        let apex_pairs = graph
            .intersections()
            .iter()
            .filter(|pair| {
                matches!(
                    pair.relation(),
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Point(point))
                        if point.try_coordinates() == Some(&p(0, 0, 6))
                )
            })
            .collect::<Vec<_>>();
        assert!(apex_pairs.is_empty());
        assert!(graph.broad_phase_rejections() >= 4);
    }

    /// Cut across the hole of a planar cap. Require two separate top fragments whose
    /// midpoints lie on both solid boundaries.
    #[test]
    fn intersection_graph_planar_clipping_respects_face_holes() {
        let outer = vec![
            crate::Point2::new(Real::zero(), Real::zero()),
            crate::Point2::new(Real::from(4), Real::zero()),
            crate::Point2::new(Real::from(4), Real::from(4)),
            crate::Point2::new(Real::zero(), Real::from(4)),
        ];
        let hole = vec![
            crate::Point2::new(Real::one(), Real::one()),
            crate::Point2::new(Real::one(), Real::from(3)),
            crate::Point2::new(Real::from(3), Real::from(3)),
            crate::Point2::new(Real::from(3), Real::one()),
        ];
        let (holed, holed_solid) =
            crate::construction::extrude_region(&outer, &[hole], Real::zero(), Real::from(2))
                .unwrap();
        let (cutter, cutter_solid) = crate::construction::cuboid(p(-1, 2, 1), p(5, 5, 3)).unwrap();
        let top = FaceId::from_index(1).unwrap();
        let graph = intersection_graph(&holed, holed_solid, &cutter, cutter_solid).unwrap();
        let top_fragments = graph
            .intersections()
            .iter()
            .filter(|pair| pair.first_face() == top)
            .filter_map(|pair| match pair.trim() {
                FacePairTrim::CurveFragments(fragments) => Some(fragments),
                _ => None,
            })
            .flatten()
            .collect::<Vec<_>>();
        assert_eq!(top_fragments.len(), 2);
        for fragment in top_fragments {
            let midpoint = fragment
                .evaluate_real(&(Real::one() / Real::from(2)).unwrap())
                .unwrap();
            assert_eq!(
                holed.classify_point(holed_solid, &midpoint).unwrap(),
                crate::SolidPointLocation::Boundary
            );
            assert_eq!(
                cutter.classify_point(cutter_solid, &midpoint).unwrap(),
                crate::SolidPointLocation::Boundary
            );
        }
    }

    /// Non-axial circles clipped to box faces retain the plane image only.
    /// Check both material boundaries and allow partitioning only where
    /// the retained chart supports the split.
    #[test]
    fn intersection_graph_clips_spherical_conics_to_planar_face_regions() {
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(2)).unwrap();
        let (box_model, box_solid) = crate::construction::cuboid(p(1, 1, -3), p(3, 3, 3)).unwrap();
        let graph = intersection_graph(&sphere, sphere_solid, &box_model, box_solid).unwrap();
        let conic_pairs = graph
            .intersections()
            .iter()
            .filter(|pair| {
                matches!(
                    pair.relation(),
                    FacePairRelation::Exact(
                        SurfaceSurfaceIntersection::Circle(_)
                            | SurfaceSurfaceIntersection::Ellipse(_)
                    )
                )
            })
            .collect::<Vec<_>>();
        assert!(!conic_pairs.is_empty());
        assert!(conic_pairs.iter().all(|pair| {
            matches!(
                pair.trim(),
                FacePairTrim::SurfaceCurveFragments(_) | FacePairTrim::NoCurveInterior
            )
        }));
        let fragments = conic_pairs
            .iter()
            .filter_map(|pair| match pair.trim() {
                FacePairTrim::SurfaceCurveFragments(fragments) => Some(fragments),
                _ => None,
            })
            .flatten()
            .collect::<Vec<_>>();
        assert!(!fragments.is_empty());
        for fragment in fragments {
            assert!(!fragment.first_pcurve().is_available());
            assert!(matches!(
                fragment.first_pcurve().materialize(),
                Err(GeometryError::UnsupportedIntersection)
            ));
            assert!(fragment.second_pcurve().is_available());
            assert!(fragment.second_pcurve().materialize().is_ok());
            assert!(matches!(
                fragment.curve().kind(),
                crate::Curve3Kind::RationalBezier | crate::Curve3Kind::Nurbs
            ));
            let middle = ((fragment.curve().domain().represented_start().unwrap()
                + fragment.curve().domain().represented_end().unwrap())
                / Real::from(2))
            .unwrap();
            let point = fragment.curve().evaluate_real(&middle).unwrap();
            assert_eq!(
                sphere.classify_point(sphere_solid, &point).unwrap(),
                crate::SolidPointLocation::Boundary
            );
            assert_eq!(
                box_model.classify_point(box_solid, &point).unwrap(),
                crate::SolidPointLocation::Boundary
            );
        }
        assert!(matches!(
            graph.partition_second_planar_faces(),
            Err(BooleanError::Topology(
                TopologyEditError::UnsupportedFaceSplitCurve(
                    crate::Curve3Kind::RationalBezier | crate::Curve3Kind::Nurbs
                )
            ))
        ));
        assert!(matches!(
            graph.partition_first_faces(),
            Err(BooleanError::FacePartitionUnsupported { .. })
        ));
        let (partitioned_box, partitions) = graph.partition_second_faces().unwrap();
        assert!(!partitions.is_empty());
        assert_eq!(
            compare_reals(
                &partitioned_box.solid_volume(box_solid).unwrap(),
                &box_model.solid_volume(box_solid).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Require an unknown first solid to fail graph construction with
    /// `UnsupportedOperand`.
    #[test]
    fn intersection_graph_rejects_unknown_solid_ids() {
        let (model, solid) = crate::construction::sphere(Real::one()).unwrap();
        let invalid = SolidId::from_index(solid.index() + 1).unwrap();
        assert!(matches!(
            intersection_graph(&model, invalid, &model, solid),
            Err(BooleanError::UnsupportedOperand)
        ));
    }

    /// Retain four sphere–cone relations with one fragment apiece. Materialize both
    /// surface charts before and after trimming.
    #[test]
    fn coaxial_sphere_cone_graph_retains_quarter_circle_pcurves() {
        let (frustum, frustum_solid) =
            crate::construction::cone_frustum(Real::from(4), Real::from(2), Real::from(2)).unwrap();
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(3)).unwrap();
        let sphere = sphere
            .transformed(&Matrix4::affine_orthonormal(
                [
                    [Real::one(), Real::zero(), Real::zero()],
                    [Real::zero(), -Real::one(), Real::zero()],
                    [Real::zero(), Real::zero(), -Real::one()],
                ],
                [Real::zero(), Real::zero(), Real::from(4)],
            ))
            .unwrap();
        let graph = intersection_graph(&sphere, sphere_solid, &frustum, frustum_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match (pair.relation(), pair.trim()) {
                (
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Curve(curve)),
                    FacePairTrim::SurfaceCurveFragments(fragments),
                ) => Some((curve, fragments)),
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 4);
        for (curve, fragments) in retained {
            assert_eq!(fragments.len(), 1);
            assert!(curve.first_pcurve().materialize().is_ok());
            assert!(curve.second_pcurve().materialize().is_ok());
            let fragment = &fragments[0];
            assert!(fragment.first_pcurve().materialize().is_ok());
            assert!(fragment.second_pcurve().materialize().is_ok());
        }
    }

    /// Keep the carrier’s isolated point distinct from its parameterized circle.
    /// Check that each of four trimmed pairs yields one fragment with both charts.
    #[test]
    fn coaxial_sphere_cone_graph_clips_mixed_carrier_components() {
        let (frustum, frustum_solid) =
            crate::construction::cone_frustum(Real::from(4), Real::from(2), Real::from(2)).unwrap();
        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(3)).unwrap();
        let sphere = sphere
            .transformed(&Matrix4::affine_orthonormal(
                [
                    [Real::one(), Real::zero(), Real::zero()],
                    [Real::zero(), -Real::one(), Real::zero()],
                    [Real::zero(), Real::zero(), -Real::one()],
                ],
                [Real::zero(), Real::zero(), Real::one()],
            ))
            .unwrap();
        let graph = intersection_graph(&sphere, sphere_solid, &frustum, frustum_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| match (pair.relation(), pair.trim()) {
                (
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Components(components)),
                    FacePairTrim::SurfaceCurveFragments(fragments),
                ) => Some((components, fragments)),
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 4);
        for (components, fragments) in retained {
            assert_eq!(components.points().len(), 1);
            assert_eq!(components.surface_curves().len(), 1);
            assert!(components.curves().is_empty());
            assert_eq!(fragments.len(), 1);
            assert!(fragments[0].first_pcurve().materialize().is_ok());
            assert!(fragments[0].second_pcurve().materialize().is_ok());
        }
    }

    /// Exercise the mixed clipping stage directly on a square chart.
    /// The explicit point misses. The segment x + y = 0 meets the square
    /// at its corner, so a zero-length clip cannot prove disjointness.
    #[test]
    fn mixed_trim_preserves_possible_isolated_contact() {
        let (model, _) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (face, plane) = model
            .faces()
            .find_map(|(id, face)| {
                let surface = model.surface(face.surface()).unwrap();
                (surface.plane_origin() == Some(&p(0, 0, 2))).then_some((id, surface))
            })
            .unwrap();
        let trace = SurfaceIntersectionCurve::on_plane(
            Curve3::line(p(-1, 1, 2), p(1, -1, 2)).unwrap(),
            plane,
        )
        .unwrap();
        assert!(matches!(
            trim_point_contact(&model, face, &model, face, &p(0, 0, 2).into()).unwrap(),
            FacePairTrim::PointContact(_)
        ));
        assert!(matches!(
            trim_retained_surface_curve(&model, face, &model, face, &trace).unwrap(),
            FacePairTrim::NoCurveInterior
        ));
        let components = crate::SurfaceIntersectionComponents::new(
            vec![p(3, 3, 2).into()],
            Vec::new(),
            vec![trace],
        );
        let trim = trim_intersection_components(&model, face, &model, face, &components).unwrap();
        assert!(matches!(trim, FacePairTrim::NoCurveInterior), "{trim:?}");
    }

    /// Keep both the polar point and the full equator after clipping
    /// a mixed collection against two complete sphere faces.
    #[test]
    fn mixed_component_trim_retains_points_and_curves_together() {
        let (first, _) = crate::construction::sphere(Real::from(2)).unwrap();
        let second = first.clone();
        let first_face = first.faces().next().unwrap().0;
        let second_face = second.faces().next().unwrap().0;
        let circle = Curve3::circle_arc(
            Point3::origin(),
            crate::Vector3::x(),
            crate::Vector3::y(),
            Real::from(2),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        let section =
            SurfaceIntersectionCurve::from_iso_v_pcurves(circle, Real::zero(), Real::zero());
        let components = crate::SurfaceIntersectionComponents::new(
            vec![p(0, 0, 2).into()],
            Vec::new(),
            vec![section],
        );

        let FacePairTrim::Components {
            point_contacts,
            surface_curve_fragments,
        } = trim_intersection_components(&first, first_face, &second, second_face, &components)
            .unwrap()
        else {
            panic!("both exact component dimensions must survive whole-face clipping");
        };
        assert_eq!(point_contacts.len(), 1);
        assert_eq!(surface_curve_fragments.len(), 1);
        assert_eq!(
            compare_reals(
                surface_curve_fragments[0]
                    .curve()
                    .domain()
                    .represented_end()
                    .unwrap(),
                &Real::tau(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Require four quarter circles at each cap contact, checking center, radius,
    /// sweep and materialization in both charts for the cylinder and cone fixture.
    fn assert_coaxial_cap_boundary_traces(
        graph: &ArenaSolidIntersectionGraph,
        cylinder: &ArenaModel,
        cone: &ArenaModel,
    ) {
        let mut counts = [0; 2];
        for pair in graph.intersections() {
            let kinds = (
                face_surface(cylinder, pair.first_face()).kind(),
                face_surface(cone, pair.second_face()).kind(),
            );
            let (index, radius, z) = match kinds {
                (crate::SurfaceKind::Cylinder, crate::SurfaceKind::Plane) => (0, 3, 0),
                (crate::SurfaceKind::Plane, crate::SurfaceKind::Cone) => (1, 2, 2),
                _ => continue,
            };
            let FacePairTrim::SurfaceCurveFragments(fragments) = pair.trim() else {
                continue;
            };
            assert_eq!(fragments.len(), 1);
            let Curve3ExactData::EllipseArc(arc) = fragments[0].curve().exact_data() else {
                panic!("cap boundary must retain an exact circle");
            };
            assert!(arc.circle);
            assert!(points_exactly_equal(&arc.center, &p(0, 0, z)).unwrap());
            assert_eq!(
                exact_order(&arc.x_radius, &Real::from(radius)).unwrap(),
                Ordering::Equal
            );
            assert_eq!(
                exact_order(
                    &(&arc.domain_end - &arc.domain_start),
                    &(Real::pi() / Real::from(2)).unwrap()
                )
                .unwrap(),
                Ordering::Equal
            );
            assert!(fragments[0].first_pcurve().materialize().is_ok());
            assert!(fragments[0].second_pcurve().materialize().is_ok());
            counts[index] += 1;
        }
        assert_eq!(
            counts,
            [4, 4],
            "complete new cap incidences accompany the four preserved interior traces"
        );
    }

    /// Check four interior cylinder–cone fragments with both charts and the
    /// additional quarter-circle incidences at each cap boundary.
    #[test]
    fn coaxial_cylinder_cone_graph_retains_quarter_circle_pcurves() {
        let (frustum, frustum_solid) =
            crate::construction::cone_frustum(Real::from(4), Real::from(2), Real::from(2)).unwrap();
        let (cylinder, cylinder_solid) =
            crate::construction::cylinder(Real::from(3), Real::from(2)).unwrap();
        let cylinder = cylinder
            .transformed(&Matrix4::affine_orthonormal(
                [
                    [Real::one(), Real::zero(), Real::zero()],
                    [Real::zero(), -Real::one(), Real::zero()],
                    [Real::zero(), Real::zero(), -Real::one()],
                ],
                [Real::zero(), Real::zero(), Real::from(2)],
            ))
            .unwrap();
        let graph = intersection_graph(&cylinder, cylinder_solid, &frustum, frustum_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| {
                if face_surface(&cylinder, pair.first_face()).kind() != crate::SurfaceKind::Cylinder
                    || face_surface(&frustum, pair.second_face()).kind() != crate::SurfaceKind::Cone
                {
                    return None;
                }
                match (pair.relation(), pair.trim()) {
                    (
                        FacePairRelation::Exact(SurfaceSurfaceIntersection::Curve(curve)),
                        FacePairTrim::SurfaceCurveFragments(fragments),
                    ) => Some((curve, fragments)),
                    _ => None,
                }
            })
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 4);
        assert_coaxial_cap_boundary_traces(&graph, &cylinder, &frustum);
        for (curve, fragments) in retained {
            assert_eq!(fragments.len(), 1);
            assert!(curve.first_pcurve().materialize().is_ok());
            assert!(curve.second_pcurve().materialize().is_ok());
            assert!(fragments[0].first_pcurve().materialize().is_ok());
            assert!(fragments[0].second_pcurve().materialize().is_ok());
        }
    }

    /// Check descending angular coordinates from τ to zero for mirrored sphere and
    /// cylinder contacts with a frustum. Preserve four interior fragments and the
    /// cylinder’s cap incidences.
    #[test]
    fn mirrored_coaxial_graphs_retain_reversed_angular_pcurves() {
        let (frustum, frustum_solid) =
            crate::construction::cone_frustum(Real::from(4), Real::from(2), Real::from(2)).unwrap();

        let (sphere, sphere_solid) = crate::construction::sphere(Real::from(3)).unwrap();
        let sphere = sphere
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                Real::from(4),
            ]))
            .unwrap();
        let sphere_graph =
            intersection_graph(&sphere, sphere_solid, &frustum, frustum_solid).unwrap();
        assert_eq!(sphere_graph.unsupported_pairs(), 0);
        let sphere_relations = sphere_graph
            .intersections()
            .iter()
            .filter_map(|pair| match (pair.relation(), pair.trim()) {
                (
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Curve(curve)),
                    FacePairTrim::SurfaceCurveFragments(fragments),
                ) => Some((curve, fragments)),
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(sphere_relations.len(), 4);
        for (curve, fragments) in sphere_relations {
            let sphere_pcurve = curve.first_pcurve().materialize().unwrap();
            assert_eq!(
                sphere_pcurve
                    .curve()
                    .start()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::tau()
            );
            assert_eq!(
                sphere_pcurve
                    .curve()
                    .end()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::zero()
            );
            assert_eq!(fragments.len(), 1);
            assert!(fragments[0].first_pcurve().materialize().is_ok());
            assert!(fragments[0].second_pcurve().materialize().is_ok());
        }

        let (cylinder, cylinder_solid) =
            crate::construction::cylinder(Real::from(3), Real::from(2)).unwrap();
        let cylinder_graph =
            intersection_graph(&cylinder, cylinder_solid, &frustum, frustum_solid).unwrap();
        assert_eq!(cylinder_graph.unsupported_pairs(), 0);
        let cylinder_relations = cylinder_graph
            .intersections()
            .iter()
            .filter_map(|pair| {
                if face_surface(&cylinder, pair.first_face()).kind() != crate::SurfaceKind::Cylinder
                    || face_surface(&frustum, pair.second_face()).kind() != crate::SurfaceKind::Cone
                {
                    return None;
                }
                match (pair.relation(), pair.trim()) {
                    (
                        FacePairRelation::Exact(SurfaceSurfaceIntersection::Curve(curve)),
                        FacePairTrim::SurfaceCurveFragments(fragments),
                    ) => Some((curve, fragments)),
                    _ => None,
                }
            })
            .collect::<Vec<_>>();
        assert_eq!(cylinder_relations.len(), 4);
        assert_coaxial_cap_boundary_traces(&cylinder_graph, &cylinder, &frustum);
        for (curve, fragments) in cylinder_relations {
            let cylinder_pcurve = curve.first_pcurve().materialize().unwrap();
            assert_eq!(
                cylinder_pcurve
                    .curve()
                    .start()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::tau()
            );
            assert_eq!(
                cylinder_pcurve
                    .curve()
                    .end()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::zero()
            );
            assert_eq!(fragments.len(), 1);
        }
    }

    /// Require four coaxial cone pairs to retain one fragment each, with both pcurves
    /// materializable on the carrier and on its restriction.
    #[test]
    fn coaxial_cone_graph_retains_quarter_circle_pcurves() {
        let (wide, wide_solid) =
            crate::construction::cone_frustum(Real::from(4), Real::from(2), Real::from(2)).unwrap();
        let (narrow, narrow_solid) =
            crate::construction::cone_frustum(Real::from(3), Real::from(2), Real::from(2)).unwrap();
        let narrow = narrow
            .transformed(&Matrix4::affine_orthonormal(
                [
                    [Real::one(), Real::zero(), Real::zero()],
                    [Real::zero(), Real::one(), Real::zero()],
                    [Real::zero(), Real::zero(), Real::one()],
                ],
                [
                    Real::zero(),
                    Real::zero(),
                    (Real::one() / Real::from(2)).unwrap(),
                ],
            ))
            .unwrap();
        let graph = intersection_graph(&wide, wide_solid, &narrow, narrow_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| {
                if face_surface(&wide, pair.first_face()).kind() != crate::SurfaceKind::Cone
                    || face_surface(&narrow, pair.second_face()).kind() != crate::SurfaceKind::Cone
                {
                    return None;
                }
                match (pair.relation(), pair.trim()) {
                    (
                        FacePairRelation::Exact(SurfaceSurfaceIntersection::Curve(curve)),
                        FacePairTrim::SurfaceCurveFragments(fragments),
                    ) => Some((curve, fragments)),
                    _ => None,
                }
            })
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 4);
        for (curve, fragments) in retained {
            assert_eq!(fragments.len(), 1);
            assert!(curve.first_pcurve().materialize().is_ok());
            assert!(curve.second_pcurve().materialize().is_ok());
            assert!(fragments[0].first_pcurve().materialize().is_ok());
            assert!(fragments[0].second_pcurve().materialize().is_ok());
        }
    }

    /// Intersect a rectangular meridian with an oblique quadrilateral by revolution.
    /// Check both lifts on all 24 fragments and require no unsupported or unresolved
    /// pairs.
    #[test]
    fn coaxial_revolution_graph_clips_general_meridian_contacts() {
        let profile = |points: &[(i32, i32)]| {
            points
                .iter()
                .map(|(radius, axial)| crate::Point2::new(Real::from(*radius), Real::from(*axial)))
                .collect::<Vec<_>>()
        };
        let (first, first_solid) =
            crate::construction::revolve(&profile(&[(2, 0), (8, 0), (8, 6), (2, 6)])).unwrap();
        let (second, second_solid) =
            crate::construction::revolve(&profile(&[(4, -2), (10, 2), (6, 8), (3, 4)])).unwrap();
        let graph = intersection_graph(&first, first_solid, &second, second_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        assert_eq!(graph.unresolved_trim_pairs(), 0);

        let mut fragment_count = 0;
        for pair in graph.intersections() {
            let (
                FacePairRelation::Exact(SurfaceSurfaceIntersection::Curve(_)),
                FacePairTrim::SurfaceCurveFragments(fragments),
            ) = (pair.relation(), pair.trim())
            else {
                continue;
            };
            let first_surface = face_surface(&first, pair.first_face());
            let second_surface = face_surface(&second, pair.second_face());
            for fragment in fragments {
                assert_surface_fragment_replays(fragment, first_surface, second_surface);
            }
            fragment_count += fragments.len();
        }
        assert_eq!(fragment_count, graph.trimmed_curve_fragments());
        assert_eq!(fragment_count, 24);
    }

    /// Reverse the second cone axis. Check its carrier angle runs from τ to zero and
    /// both pcurves remain available on each of four trimmed fragments.
    #[test]
    fn counteroriented_coaxial_cone_graph_reverses_angular_pcurves() {
        let (first, first_solid) =
            crate::construction::cone_frustum(Real::from(4), Real::from(2), Real::from(2)).unwrap();
        let (second, second_solid) =
            crate::construction::cone_frustum(Real::from(4), Real::from(2), Real::from(2)).unwrap();
        let second = second
            .transformed(&Matrix4::affine_orthonormal(
                [
                    [Real::one(), Real::zero(), Real::zero()],
                    [Real::zero(), -Real::one(), Real::zero()],
                    [Real::zero(), Real::zero(), -Real::one()],
                ],
                [Real::zero(), Real::zero(), Real::one()],
            ))
            .unwrap();
        let graph = intersection_graph(&first, first_solid, &second, second_solid).unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        let retained = graph
            .intersections()
            .iter()
            .filter_map(|pair| {
                if face_surface(&first, pair.first_face()).kind() != crate::SurfaceKind::Cone
                    || face_surface(&second, pair.second_face()).kind() != crate::SurfaceKind::Cone
                {
                    return None;
                }
                match (pair.relation(), pair.trim()) {
                    (
                        FacePairRelation::Exact(SurfaceSurfaceIntersection::Curve(curve)),
                        FacePairTrim::SurfaceCurveFragments(fragments),
                    ) => Some((curve, fragments)),
                    _ => None,
                }
            })
            .collect::<Vec<_>>();
        assert_eq!(retained.len(), 4);
        for (curve, fragments) in retained {
            assert_eq!(fragments.len(), 1);
            let second_pcurve = curve.second_pcurve().materialize().unwrap();
            assert_eq!(
                second_pcurve
                    .curve()
                    .start()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::tau()
            );
            assert_eq!(
                second_pcurve
                    .curve()
                    .end()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::zero()
            );
            assert!(fragments[0].first_pcurve().materialize().is_ok());
            assert!(fragments[0].second_pcurve().materialize().is_ok());
        }
    }

    /// Check empty intersection, retained volume and two-component union for
    /// separated spheres. At external tangency the intersection still regularizes to
    /// empty and union reports fallback failure.
    #[test]
    fn certified_aabb_disjoint_booleans_support_nonprismatic_solids() {
        let (first, first_solid) = crate::construction::sphere(Real::one()).unwrap();
        let (second, second_solid) = crate::construction::sphere(Real::one()).unwrap();
        let second = second
            .transformed(&crate::Matrix4::affine_translation([
                Real::from(5),
                Real::zero(),
                Real::zero(),
            ]))
            .unwrap();

        assert!(matches!(
            intersection(&first, first_solid, &second, second_solid).unwrap(),
            ArenaBooleanResult::Empty
        ));
        let ArenaBooleanResult::Solid { model, solid } =
            difference(&first, first_solid, &second, second_solid).unwrap()
        else {
            panic!("disjoint difference must retain the first solid");
        };
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &(Real::from(4) * Real::pi() / Real::from(3)).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let ArenaBooleanResult::Solids { model, solids } =
            union(&first, first_solid, &second, second_solid).unwrap()
        else {
            panic!("disjoint union must return two merged-model solids");
        };
        assert_eq!(solids.len(), 2);
        assert_eq!(model.counts().solids, 2);
        let total = solids
            .iter()
            .map(|solid| model.solid_volume(*solid).unwrap())
            .fold(Real::zero(), |sum, volume| sum + volume);
        assert_eq!(
            compare_reals(
                &total,
                &(Real::from(8) * Real::pi() / Real::from(3)).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        crate::ImportedModel::from_json(
            &model.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();

        let touching = crate::construction::sphere(Real::one())
            .unwrap()
            .0
            .transformed(&crate::Matrix4::affine_translation([
                Real::from(2),
                Real::zero(),
                Real::zero(),
            ]))
            .unwrap();
        assert!(matches!(
            union(&first, first_solid, &touching, second_solid),
            Err(BooleanError::FallbackFailed { optimized, .. })
                if matches!(optimized.as_ref(), BooleanError::UnsupportedOperand)
        ));
        assert!(matches!(
            intersection(&first, first_solid, &touching, second_solid).unwrap(),
            ArenaBooleanResult::Empty
        ));
        assert!(matches!(
            difference(&first, first_solid, &touching, second_solid).unwrap(),
            ArenaBooleanResult::Solid { .. }
        ));
    }

    /// Check volumes and cavity membership for nested spheres. At internal tangency
    /// require empty inner-minus-outer and a typed failure when subtracting the
    /// touching inner shell.
    #[test]
    fn contained_sphere_booleans_retain_exact_spherical_cavities() {
        let (outer, outer_solid) = crate::construction::sphere(Real::from(5)).unwrap();
        let outer = outer
            .transformed(&crate::Matrix4::affine_translation([
                Real::from(10),
                Real::zero(),
                Real::zero(),
            ]))
            .unwrap();
        let (inner, inner_solid) = crate::construction::sphere(Real::from(2)).unwrap();
        let inner = inner
            .transformed(&crate::Matrix4::affine_translation([
                Real::from(11),
                Real::zero(),
                Real::zero(),
            ]))
            .unwrap();

        let ArenaBooleanResult::Solid { model, solid } =
            union(&outer, outer_solid, &inner, inner_solid).unwrap()
        else {
            panic!("contained sphere union must retain the outer sphere");
        };
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &(Real::from(500) * Real::pi() / Real::from(3)).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let ArenaBooleanResult::Solid { model, solid } =
            intersection(&outer, outer_solid, &inner, inner_solid).unwrap()
        else {
            panic!("contained sphere intersection must retain the inner sphere");
        };
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &(Real::from(32) * Real::pi() / Real::from(3)).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let ArenaBooleanResult::Solid { model, solid } =
            difference(&outer, outer_solid, &inner, inner_solid).unwrap()
        else {
            panic!("contained sphere difference must author a spherical void");
        };
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &(Real::from(156) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            model.classify_point(solid, &p(11, 0, 0)).unwrap(),
            crate::SolidPointLocation::Outside
        );
        assert_eq!(
            model.classify_point(solid, &p(6, 0, 0)).unwrap(),
            crate::SolidPointLocation::Inside
        );
        crate::ImportedModel::from_json(
            &model.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();

        assert!(matches!(
            difference(&inner, inner_solid, &outer, outer_solid).unwrap(),
            ArenaBooleanResult::Empty
        ));

        let (tangent_outer, tangent_outer_solid) =
            crate::construction::sphere(Real::from(3)).unwrap();
        let (tangent_inner, tangent_inner_solid) =
            crate::construction::sphere(Real::one()).unwrap();
        let tangent_inner = tangent_inner
            .transformed(&crate::Matrix4::affine_translation([
                Real::from(2),
                Real::zero(),
                Real::zero(),
            ]))
            .unwrap();
        assert!(matches!(
            union(
                &tangent_outer,
                tangent_outer_solid,
                &tangent_inner,
                tangent_inner_solid
            )
            .unwrap(),
            ArenaBooleanResult::Solid { .. }
        ));
        assert!(matches!(
            intersection(
                &tangent_outer,
                tangent_outer_solid,
                &tangent_inner,
                tangent_inner_solid
            )
            .unwrap(),
            ArenaBooleanResult::Solid { .. }
        ));
        assert!(matches!(
            difference(
                &tangent_inner,
                tangent_inner_solid,
                &tangent_outer,
                tangent_outer_solid
            )
            .unwrap(),
            ArenaBooleanResult::Empty
        ));
        assert!(matches!(
            difference(
                &tangent_outer,
                tangent_outer_solid,
                &tangent_inner,
                tangent_inner_solid
            ),
            Err(BooleanError::FallbackFailed { optimized, .. })
                if matches!(optimized.as_ref(), BooleanError::UnsupportedOperand)
        ));
    }

    /// Check two periodic faces and four edges for each overlapping-sphere result.
    /// Verify area, volume, membership and replay, then require an isolated period
    /// shift to fail spherical trim validation.
    #[test]
    fn partially_overlapping_spheres_build_two_exact_periodic_caps() {
        let (first, first_solid) = crate::construction::sphere(Real::from(2)).unwrap();
        let (second, second_solid) = crate::construction::sphere(Real::from(2)).unwrap();
        let second = second
            .transformed(&crate::Matrix4::affine_translation([
                Real::from(2),
                Real::zero(),
                Real::zero(),
            ]))
            .unwrap();
        let cases = [
            (
                union(&first, first_solid, &second, second_solid).unwrap(),
                Real::from(18) * Real::pi(),
                Real::from(24) * Real::pi(),
                p(1, 0, 0),
                crate::SolidPointLocation::Inside,
            ),
            (
                intersection(&first, first_solid, &second, second_solid).unwrap(),
                (Real::from(10) * Real::pi() / Real::from(3)).unwrap(),
                Real::from(8) * Real::pi(),
                p(1, 0, 0),
                crate::SolidPointLocation::Inside,
            ),
            (
                difference(&first, first_solid, &second, second_solid).unwrap(),
                (Real::from(22) * Real::pi() / Real::from(3)).unwrap(),
                Real::from(16) * Real::pi(),
                p(-1, 0, 0),
                crate::SolidPointLocation::Inside,
            ),
        ];
        for (result, expected_volume, expected_area, interior, expected_location) in cases {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("partial sphere Boolean must produce one stitched solid");
            };
            assert_eq!(model.counts().faces, 2);
            assert_eq!(model.counts().edges, 4);
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            let area = model
                .faces()
                .map(|(face, _)| model.face_area(face).unwrap())
                .fold(Real::zero(), |sum, area| sum + area);
            assert_eq!(
                compare_reals(&area, &expected_area, crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );
            assert_eq!(
                model.classify_point(solid, &interior).unwrap(),
                expected_location
            );
            let circle_point =
                Point3::new(Real::one(), Real::from(3).sqrt().unwrap(), Real::zero());
            assert_eq!(
                model.classify_point(solid, &circle_point).unwrap(),
                crate::SolidPointLocation::Boundary
            );
            let decoded = crate::ImportedModel::from_json(
                &model.to_json().unwrap(),
                &crate::ArchiveLimits::default(),
            )
            .unwrap()
            .validate()
            .unwrap();
            assert_eq!(
                compare_reals(
                    &decoded.solid_volume(solid).unwrap(),
                    &expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            let (pcurve_id, pcurve) = model.pcurves().nth(1).unwrap();
            let line = pcurve.line_segment().unwrap();
            let shifted = crate::Pcurve::new(hypercurve::Curve2::from(
                hypercurve::LineSeg2::try_new(
                    hypercurve::Point2::new(
                        line.start().x() + Real::tau(),
                        line.start().y().clone(),
                    ),
                    hypercurve::Point2::new(line.end().x() + Real::tau(), line.end().y().clone()),
                )
                .unwrap(),
            ));
            let mut edit = model.edit();
            edit.replace_pcurve(pcurve_id, shifted).unwrap();
            let crate::EditError::Validation(report) = edit.commit().unwrap_err() else {
                panic!("period-shifted isolated pcurve must fail full periodic-wire replay");
            };
            assert!(
                report
                    .errors()
                    .iter()
                    .any(|error| matches!(error, crate::BuildError::InvalidSphericalTrim(_)))
            );
            let reflected = model
                .transformed(&crate::Matrix4::affine_nonuniform_scale([
                    -Real::one(),
                    Real::one(),
                    Real::one(),
                ]))
                .unwrap();
            let reflected = crate::ImportedModel::from_json(
                &reflected.to_json().unwrap(),
                &crate::ArchiveLimits::default(),
            )
            .unwrap()
            .validate()
            .unwrap();
            assert_eq!(
                compare_reals(
                    &reflected.solid_volume(solid).unwrap(),
                    &expected_volume,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }
    }

    /// Sum all certified component volumes for test comparisons, taking the empty
    /// result to have zero volume.
    fn result_volume(result: ArenaBooleanResult) -> Real {
        match result {
            ArenaBooleanResult::Empty => Real::zero(),
            ArenaBooleanResult::Solid { model, solid } => model.solid_volume(solid).unwrap(),
            ArenaBooleanResult::Solids { model, solids } => solids
                .into_iter()
                .map(|solid| model.solid_volume(solid).unwrap())
                .fold(Real::zero(), |sum, volume| sum + volume),
        }
    }

    /// Compare component volume sums against integer expectations for a box overlap,
    /// a shared-slab union and an end cut.
    #[test]
    fn exact_z_prism_booleans_build_valid_regularized_results() {
        let (first, first_solid) = crate::construction::cuboid(p(0, 0, 0), p(3, 3, 2)).unwrap();
        let (second, second_solid) = crate::construction::cuboid(p(1, 1, 1), p(4, 4, 3)).unwrap();
        assert_volume(
            intersection(&first, first_solid, &second, second_solid).unwrap(),
            4,
        );

        let (left, left_solid) = crate::construction::cuboid(p(0, 0, 0), p(2, 1, 2)).unwrap();
        let (right, right_solid) = crate::construction::cuboid(p(1, 0, 0), p(3, 1, 2)).unwrap();
        assert_volume(union(&left, left_solid, &right, right_solid).unwrap(), 6);

        let (whole, whole_solid) = crate::construction::cuboid(p(0, 0, 0), p(3, 1, 2)).unwrap();
        let (cut, cut_solid) = crate::construction::cuboid(p(2, 0, 0), p(3, 1, 2)).unwrap();
        assert_volume(difference(&whole, whole_solid, &cut, cut_solid).unwrap(), 4);
    }

    /// Distinguish empty intersection and disconnected union. Reuse the through-hole
    /// prism to check that its plug has no interior overlap and restores volume
    /// sixteen on union.
    #[test]
    fn exact_z_prism_boolean_empty_disconnected_and_holed_results_are_explicit() {
        let (first, first_solid) = crate::construction::cuboid(p(0, 0, 0), p(1, 1, 1)).unwrap();
        let (second, second_solid) = crate::construction::cuboid(p(2, 2, 2), p(3, 3, 3)).unwrap();
        assert!(matches!(
            intersection(&first, first_solid, &second, second_solid).unwrap(),
            ArenaBooleanResult::Empty
        ));

        let (same_slab, same_slab_solid) =
            crate::construction::cuboid(p(2, 2, 0), p(3, 3, 1)).unwrap();
        let disconnected = union(&first, first_solid, &same_slab, same_slab_solid).unwrap();
        let ArenaBooleanResult::Solids { solids, .. } = disconnected else {
            panic!("disjoint union must retain separate solids");
        };
        assert_eq!(solids.len(), 2);

        let (outer, outer_solid) = crate::construction::cuboid(p(0, 0, 0), p(4, 4, 1)).unwrap();
        let (inner, inner_solid) = crate::construction::cuboid(p(1, 1, 0), p(3, 3, 1)).unwrap();
        let ring = difference(&outer, outer_solid, &inner, inner_solid).unwrap();
        assert_volume(ring.clone(), 12);
        let ArenaBooleanResult::Solid {
            model: ring_model,
            solid: ring_solid,
        } = ring
        else {
            panic!("box difference must produce one through-hole prism");
        };
        assert!(matches!(
            intersection(&ring_model, ring_solid, &inner, inner_solid).unwrap(),
            ArenaBooleanResult::Empty
        ));
        assert_volume(
            union(&ring_model, ring_solid, &inner, inner_solid).unwrap(),
            16,
        );
    }

    /// Compare the common volume of parallel cylinders with three times the circular
    /// lens area. Sample both sides of the lens and validate replay.
    #[test]
    fn overlapping_native_cylinders_produce_an_exact_arc_bounded_lens() {
        let (first, first_solid) =
            crate::construction::cylinder(Real::from(2), Real::from(3)).unwrap();
        let second = first
            .transformed(&crate::Matrix4::affine_translation([
                Real::one(),
                Real::zero(),
                Real::zero(),
            ]))
            .unwrap();
        let result = intersection(&first, first_solid, &second, first_solid).unwrap();
        let ArenaBooleanResult::Solid { model, solid } = result else {
            panic!("overlapping equal cylinders must produce one lens solid");
        };
        let quarter = (Real::one() / Real::from(4)).unwrap();
        let lens_area = Real::from(8) * quarter.acos().unwrap()
            - (Real::from(15).sqrt().unwrap() / Real::from(2)).unwrap();
        let expected = lens_area * Real::from(3);
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            model.classify_point(solid, &p(0, 0, 1)).unwrap(),
            crate::SolidPointLocation::Inside
        );
        assert_eq!(
            model.classify_point(solid, &p(-2, 0, 1)).unwrap(),
            crate::SolidPointLocation::Outside
        );
        crate::ImportedModel::from_json(
            &model.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();
    }

    /// Exercise overlap, antiparallel axes, interior removal, separation and cap
    /// contact along a common cylinder axis. Check component volumes and the
    /// transition from empty contact intersection to a single joined cylinder.
    #[test]
    fn oriented_coaxial_cylinders_regularize_exact_axial_intervals() {
        let orient = |base_x: i32| {
            crate::Matrix4::affine_orthonormal(
                [
                    [Real::zero(), Real::zero(), Real::one()],
                    [Real::one(), Real::zero(), Real::zero()],
                    [Real::zero(), Real::one(), Real::zero()],
                ],
                [Real::from(base_x), Real::zero(), Real::zero()],
            )
        };
        let (first, solid) = crate::construction::cylinder(Real::from(2), Real::from(4)).unwrap();
        let first = first.transformed(&orient(10)).unwrap();
        let (second, second_solid) =
            crate::construction::cylinder(Real::from(2), Real::from(4)).unwrap();
        let second = second.transformed(&orient(12)).unwrap();

        let cases = [
            (
                intersection(&first, solid, &second, second_solid).unwrap(),
                Real::from(8) * Real::pi(),
            ),
            (
                union(&first, solid, &second, second_solid).unwrap(),
                Real::from(24) * Real::pi(),
            ),
            (
                difference(&first, solid, &second, second_solid).unwrap(),
                Real::from(8) * Real::pi(),
            ),
        ];
        for (result, expected) in cases {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("overlapping coaxial interval result must be connected");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            crate::ImportedModel::from_json(
                &model.to_json().unwrap(),
                &crate::ArchiveLimits::default(),
            )
            .unwrap()
            .validate()
            .unwrap();
        }

        let (reversed, reversed_solid) =
            crate::construction::cylinder(Real::from(2), Real::from(2)).unwrap();
        let reversed = reversed
            .transformed(&crate::Matrix4::affine_orthonormal(
                [
                    [Real::zero(), Real::zero(), -Real::one()],
                    [Real::one(), Real::zero(), Real::zero()],
                    [Real::zero(), -Real::one(), Real::zero()],
                ],
                [Real::from(14), Real::zero(), Real::zero()],
            ))
            .unwrap();
        let ArenaBooleanResult::Solid { model, solid } =
            intersection(&first, solid, &reversed, reversed_solid).unwrap()
        else {
            panic!("antiparallel coaxial cylinders must share one exact interval");
        };
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &(Real::from(8) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let (cut, cut_solid) = crate::construction::cylinder(Real::from(2), Real::one()).unwrap();
        let cut = cut.transformed(&orient(11)).unwrap();
        let ArenaBooleanResult::Solids { model, solids } =
            difference(&first, solid, &cut, cut_solid).unwrap()
        else {
            panic!("interior axial interval removal must return two cylinders");
        };
        assert_eq!(solids.len(), 2);
        let volume = solids
            .iter()
            .map(|solid| model.solid_volume(*solid).unwrap())
            .fold(Real::zero(), |sum, volume| sum + volume);
        assert_eq!(
            compare_reals(
                &volume,
                &(Real::from(12) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            model.classify_point(solids[0], &p(10, 0, 0)).unwrap(),
            crate::SolidPointLocation::Boundary
        );
        assert_eq!(
            model.classify_point(solids[1], &p(13, 0, 0)).unwrap(),
            crate::SolidPointLocation::Inside
        );
        crate::ImportedModel::from_json(
            &model.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();

        let (separate, separate_solid) =
            crate::construction::cylinder(Real::from(2), Real::one()).unwrap();
        let separate = separate.transformed(&orient(20)).unwrap();
        let ArenaBooleanResult::Solids { model, solids } =
            union(&first, solid, &separate, separate_solid).unwrap()
        else {
            panic!("axially separated cylinders must remain separate solids");
        };
        assert_eq!(solids.len(), 2);
        let volume = solids
            .iter()
            .map(|solid| model.solid_volume(*solid).unwrap())
            .fold(Real::zero(), |sum, volume| sum + volume);
        assert_eq!(
            compare_reals(
                &volume,
                &(Real::from(20) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let (touching, touching_solid) =
            crate::construction::cylinder(Real::from(2), Real::one()).unwrap();
        let touching = touching.transformed(&orient(14)).unwrap();
        assert!(matches!(
            intersection(&first, solid, &touching, touching_solid).unwrap(),
            ArenaBooleanResult::Empty
        ));
        let ArenaBooleanResult::Solid { model, solid } =
            union(&first, solid, &touching, touching_solid).unwrap()
        else {
            panic!("coaxial cylinders meeting on a cap must merge exactly");
        };
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &(Real::from(20) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Intersect parallel cylinders in a rotated frame. Compare the volume with the
    /// circular lens formula, check a world-space interior point and validate replay.
    #[test]
    fn oriented_parallel_cylinder_boolean_uses_exact_local_arc_profiles() {
        let transform = |radial_y: i32| {
            crate::Matrix4::affine_orthonormal(
                [
                    [Real::zero(), Real::zero(), Real::one()],
                    [Real::one(), Real::zero(), Real::zero()],
                    [Real::zero(), Real::one(), Real::zero()],
                ],
                [Real::from(10), Real::from(radial_y), Real::zero()],
            )
        };
        let (canonical, solid) =
            crate::construction::cylinder(Real::from(2), Real::from(3)).unwrap();
        let first = canonical.transformed(&transform(0)).unwrap();
        let second = canonical.transformed(&transform(1)).unwrap();
        let ArenaBooleanResult::Solid { model, solid } =
            intersection(&first, solid, &second, solid).unwrap()
        else {
            panic!("oriented parallel cylinders must return one exact lens");
        };
        let quarter = (Real::one() / Real::from(4)).unwrap();
        let expected = (Real::from(8) * quarter.acos().unwrap()
            - (Real::from(15).sqrt().unwrap() / Real::from(2)).unwrap())
            * Real::from(3);
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &expected,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            model.classify_point(solid, &p(11, 1, 0)).unwrap(),
            crate::SolidPointLocation::Inside
        );
        crate::ImportedModel::from_json(
            &model.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();
    }

    /// Remove an interior slant interval of a shared cone. Check two replayable
    /// remnants and compare their combined volume, the overlap and the union with
    /// frustum formulas.
    #[test]
    fn oriented_coincident_cone_frustums_regularize_slant_intervals() {
        let orient = crate::Matrix4::affine_orthonormal(
            [
                [Real::zero(), Real::zero(), Real::one()],
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ],
            [Real::from(10), Real::zero(), Real::zero()],
        );
        let (outer, outer_solid) =
            crate::construction::cone_frustum(Real::from(4), Real::one(), Real::from(3)).unwrap();
        let outer = outer.transformed(&orient).unwrap();
        let (cut, cut_solid) =
            crate::construction::cone_frustum(Real::from(3), Real::from(2), Real::one()).unwrap();
        let cut = cut
            .transformed(&crate::Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                Real::one(),
            ]))
            .unwrap()
            .transformed(&orient)
            .unwrap();

        let ArenaBooleanResult::Solid { model, solid } =
            intersection(&outer, outer_solid, &cut, cut_solid).unwrap()
        else {
            panic!("coincident frustum interval intersection must be one solid");
        };
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &(Real::from(19) * Real::pi() / Real::from(3)).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let ArenaBooleanResult::Solids { model, solids } =
            difference(&outer, outer_solid, &cut, cut_solid).unwrap()
        else {
            panic!("interior frustum interval cut must return two solids");
        };
        assert_eq!(solids.len(), 2);
        let volume = solids
            .iter()
            .map(|solid| model.solid_volume(*solid).unwrap())
            .fold(Real::zero(), |sum, volume| sum + volume);
        assert_eq!(
            compare_reals(
                &volume,
                &(Real::from(44) * Real::pi() / Real::from(3)).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        crate::ImportedModel::from_json(
            &model.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();

        let ArenaBooleanResult::Solid { model, solid } =
            union(&outer, outer_solid, &cut, cut_solid).unwrap()
        else {
            panic!("contained frustum interval union must retain one span");
        };
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &(Real::from(21) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Reverse a torus frame without changing its image. Check one replayable solid
    /// of volume `6π²` for union and intersection and an empty difference.
    #[test]
    fn identical_tori_ignore_periodic_frame_axis_reversal() {
        let (first, solid) = crate::construction::torus(Real::from(3), Real::one()).unwrap();
        let second = first
            .transformed(&crate::Matrix4::affine_nonuniform_scale([
                Real::one(),
                Real::one(),
                -Real::one(),
            ]))
            .unwrap();
        for result in [
            union(&first, solid, &second, solid).unwrap(),
            intersection(&first, solid, &second, solid).unwrap(),
        ] {
            let ArenaBooleanResult::Solid { model, solid } = result else {
                panic!("identical torus Boolean must retain one solid");
            };
            assert_eq!(
                compare_reals(
                    &model.solid_volume(solid).unwrap(),
                    &(Real::from(6) * Real::pi() * Real::pi()),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            crate::ImportedModel::from_json(
                &model.to_json().unwrap(),
                &crate::ArchiveLimits::default(),
            )
            .unwrap()
            .validate()
            .unwrap();
        }
        assert!(matches!(
            difference(&first, solid, &second, solid).unwrap(),
            ArenaBooleanResult::Empty
        ));
    }

    /// Compare volume sums before and after replay for coaxial profiles with opposed
    /// axes. Check overlap boundaries and refill a removed cavity to recover volume
    /// `96π`.
    #[test]
    fn coaxial_revolutions_regularize_exact_profile_regions_across_reversed_axes() {
        let profile = |points: &[(i32, i32)]| {
            points
                .iter()
                .map(|(radius, axial)| crate::Point2::new(Real::from(*radius), Real::from(*axial)))
                .collect::<Vec<_>>()
        };
        let (first, first_solid) =
            crate::construction::revolve(&profile(&[(1, 0), (3, 0), (3, 2), (1, 2)])).unwrap();
        let (second, second_solid) =
            crate::construction::revolve(&profile(&[(2, -3), (4, -3), (4, -1), (2, -1)])).unwrap();
        let reverse_axis = crate::Matrix4::affine_orthonormal(
            [
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), -Real::one(), Real::zero()],
                [Real::zero(), Real::zero(), -Real::one()],
            ],
            [Real::zero(), Real::zero(), Real::zero()],
        );
        let second = second.transformed(&reverse_axis).unwrap();

        for (operation, expected) in [
            (
                union(&first, first_solid, &second, second_solid).unwrap(),
                Real::from(35) * Real::pi(),
            ),
            (
                intersection(&first, first_solid, &second, second_solid).unwrap(),
                Real::from(5) * Real::pi(),
            ),
            (
                difference(&first, first_solid, &second, second_solid).unwrap(),
                Real::from(11) * Real::pi(),
            ),
        ] {
            let (model, solids) = match operation {
                ArenaBooleanResult::Solid { model, solid } => (model, vec![solid]),
                ArenaBooleanResult::Solids { model, solids } => (model, solids),
                ArenaBooleanResult::Empty => panic!("overlapping revolution result has volume"),
            };
            let volume = solids
                .iter()
                .map(|solid| model.solid_volume(*solid).unwrap())
                .fold(Real::zero(), |sum, volume| sum + volume);
            assert_eq!(
                compare_reals(&volume, &expected, crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );
            let rebuilt = crate::ImportedModel::from_json(
                &model.to_json().unwrap(),
                &crate::ArchiveLimits::default(),
            )
            .unwrap()
            .validate()
            .unwrap();
            let rebuilt_volume = solids
                .iter()
                .map(|solid| rebuilt.solid_volume(*solid).unwrap())
                .fold(Real::zero(), |sum, volume| sum + volume);
            assert_eq!(
                compare_reals(&rebuilt_volume, &expected, crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );
        }

        let ArenaBooleanResult::Solid { model, solid } =
            intersection(&first, first_solid, &second, second_solid).unwrap()
        else {
            panic!("rectangular profile intersection is connected");
        };
        assert_eq!(
            model.classify_point(solid, &p(2, 0, 1)).unwrap(),
            crate::SolidPointLocation::Boundary
        );
        assert_eq!(
            model.classify_point(solid, &p(3, 0, 2)).unwrap(),
            crate::SolidPointLocation::Boundary
        );
        assert_eq!(
            model.classify_point(solid, &p(2, 0, 0)).unwrap(),
            crate::SolidPointLocation::Outside
        );

        let (outer, outer_solid) =
            crate::construction::revolve(&profile(&[(1, 0), (5, 0), (5, 4), (1, 4)])).unwrap();
        let (cavity, cavity_solid) =
            crate::construction::revolve(&profile(&[(2, 1), (3, 1), (3, 2), (2, 2)])).unwrap();
        let ArenaBooleanResult::Solid {
            model: cut,
            solid: cut_solid,
        } = difference(&outer, outer_solid, &cavity, cavity_solid).unwrap()
        else {
            panic!("contained revolution difference is one solid with one void");
        };
        assert_eq!(
            compare_reals(
                &cut.solid_volume(cut_solid).unwrap(),
                &(Real::from(91) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            cut.classify_point(cut_solid, &p(2, 0, 1)).unwrap(),
            crate::SolidPointLocation::Boundary
        );
        let ArenaBooleanResult::Solid {
            model: refilled,
            solid: refilled_solid,
        } = union(&cut, cut_solid, &cavity, cavity_solid).unwrap()
        else {
            panic!("union with the exact cavity refills the revolution");
        };
        assert_eq!(
            compare_reals(
                &refilled.solid_volume(refilled_solid).unwrap(),
                &(Real::from(96) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Check an annular cylinder by bore and wall samples and by volume after replay.
    /// A separated cylinder union must retain two components of total volume `4π`.
    #[test]
    fn curved_boolean_results_retain_holes_and_disconnected_components() {
        let (outer, outer_solid) =
            crate::construction::cylinder(Real::from(3), Real::from(2)).unwrap();
        let (inner, inner_solid) =
            crate::construction::cylinder(Real::one(), Real::from(2)).unwrap();
        let ring = difference(&outer, outer_solid, &inner, inner_solid).unwrap();
        let ArenaBooleanResult::Solid {
            model: ring_model,
            solid: ring_solid,
        } = ring
        else {
            panic!("concentric cylinder difference must produce one ring solid");
        };
        assert_eq!(
            compare_reals(
                &ring_model.solid_volume(ring_solid).unwrap(),
                &(Real::from(16) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            ring_model.classify_point(ring_solid, &p(0, 0, 1)).unwrap(),
            crate::SolidPointLocation::Outside
        );
        assert_eq!(
            ring_model.classify_point(ring_solid, &p(2, 0, 1)).unwrap(),
            crate::SolidPointLocation::Inside
        );
        let decoded_ring = crate::ImportedModel::from_json(
            &ring_model.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();
        assert_eq!(
            compare_reals(
                &decoded_ring.solid_volume(ring_solid).unwrap(),
                &(Real::from(16) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let (first, first_solid) =
            crate::construction::cylinder(Real::one(), Real::from(2)).unwrap();
        let second = first
            .transformed(&crate::Matrix4::affine_translation([
                Real::from(5),
                Real::zero(),
                Real::zero(),
            ]))
            .unwrap();
        let separated = union(&first, first_solid, &second, first_solid).unwrap();
        let ArenaBooleanResult::Solids { model, solids } = separated else {
            panic!("disjoint cylinders must remain separate solids");
        };
        assert_eq!(solids.len(), 2);
        let volume = solids
            .iter()
            .map(|solid| model.solid_volume(*solid).unwrap())
            .fold(Real::zero(), |sum, volume| sum + volume);
        assert_eq!(
            compare_reals(
                &volume,
                &(Real::from(4) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(48))]

        /// Generate integer boxes with shared depth and height. Derive the common
        /// volume from interval overlap and check intersection, inclusion–exclusion
        /// and subtraction against component volume sums.
        #[test]
        fn integer_prism_booleans_obey_exact_volume_identities(
            first_width in 1_i32..7,
            second_start in 0_i32..7,
            second_width in 1_i32..7,
            depth in 1_i32..5,
            height in 1_i32..4,
        ) {
            let second_end = second_start + second_width;
            let (first, first_solid) =
                crate::construction::cuboid(p(0, 0, 0), p(first_width, depth, height)).unwrap();
            let (second, second_solid) = crate::construction::cuboid(
                p(second_start, 0, 0),
                p(second_end, depth, height),
            )
            .unwrap();
            let overlap_width =
                (first_width.min(second_end) - second_start.max(0)).max(0);
            let overlap_volume = overlap_width * depth * height;
            let first_volume = first_width * depth * height;
            let second_volume = second_width * depth * height;

            let intersection_volume = result_volume(
                intersection(&first, first_solid, &second, second_solid).unwrap(),
            );
            prop_assert_eq!(
                compare_reals(&intersection_volume, &Real::from(overlap_volume), crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );

            let union_volume = result_volume(
                union(&first, first_solid, &second, second_solid).unwrap(),
            );
            prop_assert_eq!(
                compare_reals(
                    &union_volume,
                    &Real::from(first_volume + second_volume - overlap_volume), crate::STRICT_PREDICATES)
                .value(),
                Some(Ordering::Equal)
            );

            let difference_volume = result_volume(
                difference(&first, first_solid, &second, second_solid).unwrap(),
            );
            prop_assert_eq!(
                compare_reals(
                    &difference_volume,
                    &Real::from(first_volume - overlap_volume), crate::STRICT_PREDICATES)
                .value(),
                Some(Ordering::Equal)
            );
        }
    }
}
