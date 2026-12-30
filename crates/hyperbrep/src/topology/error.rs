//! Failures from model ownership, staging, validation, queries and topology edits.
//! Arena indices identify slots in the model or builder that issued the error.
//! Wrapped errors retain their typed causes. A validation report can carry more
//! than one blocker, accessible through [`ValidationReport::errors`].

use super::*;

/// A reference belongs to a different construction scope or model revision.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum GeometryReferenceError {
    /// A construction key was issued by another builder.
    ForeignBuilder {
        /// Entity family of the rejected key.
        kind: EntityKind,
    },
    /// A reference or construction key belongs to another model revision.
    ForeignModel {
        /// Entity family of the rejected reference.
        kind: EntityKind,
    },
}

impl fmt::Display for GeometryReferenceError {
    /// Format the rejected entity family and the scope requirement.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ForeignBuilder { kind } => {
                write!(formatter, "{kind:?} key belongs to another builder")
            }
            Self::ForeignModel { kind } => write!(
                formatter,
                "{kind:?} reference belongs to another model revision"
            ),
        }
    }
}

impl std::error::Error for GeometryReferenceError {}

/// Kind of model record referenced by an invalid ID.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub enum EntityKind {
    /// Vertex record.
    Vertex,
    /// Spatial curve record.
    Curve3,
    /// Parameter-space curve record.
    Pcurve,
    /// Surface record.
    Surface,
    /// Edge record.
    Edge,
    /// Edge-use record.
    EdgeUse,
    /// Wire record.
    Wire,
    /// Face record.
    Face,
    /// Shell record.
    Shell,
    /// Solid record.
    Solid,
}

/// Failure while querying a validated model with a model-local ID.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum QueryError {
    /// A supplied typed ID does not resolve in this model.
    InvalidReference {
        /// Referenced record family.
        kind: EntityKind,
        /// Invalid model-local index.
        index: usize,
    },
    /// Exact geometry evaluation failed.
    Geometry(
        /// Original geometry failure, including any unresolved predicate.
        GeometryError,
    ),
}

impl fmt::Display for QueryError {
    /// Report the invalid index or display the underlying geometry failure.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidReference { kind, index } => {
                write!(formatter, "invalid {kind:?} reference at index {index}")
            }
            Self::Geometry(error) => error.fmt(formatter),
        }
    }
}

impl std::error::Error for QueryError {
    /// Expose the geometry cause when evaluation failed.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Geometry(error) => Some(error),
            _ => None,
        }
    }
}

impl From<GeometryError> for QueryError {
    /// Preserve the original geometry failure as the typed cause.
    fn from(value: GeometryError) -> Self {
        Self::Geometry(value)
    }
}

/// Failure while staging a transactional model edit.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum EditError {
    /// A target or related entity belongs to another model revision.
    Reference(
        /// Scope mismatch from the rejected key or reference.
        GeometryReferenceError,
    ),
    /// A transform, chart refresh or reservation of replacement IDs
    /// failed. The transaction still contains earlier successful edits.
    Geometry(
        /// Original geometry failure, including any unresolved predicate.
        GeometryError,
    ),
    /// A replacement targeted an ID outside the staged model.
    InvalidReference {
        /// Referenced record family.
        kind: EntityKind,
        /// Invalid model-local index.
        index: usize,
    },
    /// The staged snapshot did not pass canonical model validation.
    Validation(
        /// Findings from the failed validation pass.
        ValidationReport,
    ),
}

impl fmt::Display for EditError {
    /// Identify the invalid edit target or delegate to the retained cause.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Reference(error) => error.fmt(formatter),
            Self::Geometry(error) => error.fmt(formatter),
            Self::InvalidReference { kind, index } => {
                write!(formatter, "invalid {kind:?} edit target at index {index}")
            }
            Self::Validation(report) => report.fmt(formatter),
        }
    }
}

impl std::error::Error for EditError {
    /// Expose ownership, geometry or validation failures from the staged edit.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Reference(error) => Some(error),
            Self::Geometry(error) => Some(error),
            Self::Validation(report) => Some(report),
            _ => None,
        }
    }
}

impl From<GeometryError> for EditError {
    /// Preserve the original geometry failure as the typed cause.
    fn from(value: GeometryError) -> Self {
        Self::Geometry(value)
    }
}

/// Failure while applying a topology-changing exact edit.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TopologyEditError {
    /// A related entity belongs to another model revision.
    Reference(
        /// Scope mismatch from the rejected key or reference.
        GeometryReferenceError,
    ),
    /// The target record does not exist in this model.
    InvalidReference {
        /// Referenced record family.
        kind: EntityKind,
        /// Invalid model-local index.
        index: usize,
    },
    /// A face split was requested for a complete closed-surface face.
    WholeSurfaceFace(
        /// Target face without an outer wire.
        FaceId,
    ),
    /// The vertex-only chord API supports only parameterized planes; authored
    /// surface curves use [`crate::FaceRef::split_by_surface_curve`].
    UnsupportedFaceSplitSurface(
        /// Surface family of the requested target.
        SurfaceKind,
    ),
    /// The requested curve family or parameter correspondence has no complete
    /// exact face-split certificate.
    UnsupportedFaceSplitCurve(
        /// Spatial curve family supplied to the edit.
        Curve3Kind,
    ),
    /// One curve endpoint does not lie on the face's outer boundary.
    FaceSplitEndpointNotOnOuterBoundary {
        /// Face being split.
        face: FaceId,
        /// Curve endpoint that could not be attached to the boundary.
        endpoint: Endpoint,
    },
    /// A retained endpoint pcurve does not lift to the supplied spatial point
    /// on the target face. This is an invalid chart/image relation.
    SurfaceCurveEndpointImageMismatch {
        /// Face whose chart is being consumed.
        face: FaceId,
        /// Endpoint with the mismatched image.
        endpoint: Endpoint,
    },
    /// A split endpoint has multiple boundary locations, including
    /// distinct interior parameters on one edge. A unique incident vertex
    /// takes precedence over interior visits.
    FaceSplitEndpointAmbiguous {
        /// Face being split.
        face: FaceId,
        /// Curve endpoint with multiple exact boundary locations.
        endpoint: Endpoint,
    },
    /// A closed trace is not wholly inside the face's material region.
    ClosedFaceSplitNotInMaterial {
        /// Face whose material region does not wholly contain the trace.
        face: FaceId,
    },
    /// Two input traces have the same direction-independent exact carrier.
    DuplicateFaceSplitTrace {
        /// First duplicate index in the caller's trace slice.
        first: usize,
        /// Second duplicate index in the caller's trace slice.
        second: usize,
    },
    /// Two input traces have a positive-length collinear overlap.
    OverlappingFaceSplitTraces {
        /// First overlapping index in the caller's trace slice.
        first: usize,
        /// Second overlapping index in the caller's trace slice.
        second: usize,
    },
    /// The edit could not assign the arranged trace segment to a descendant face.
    FaceSplitTraceNotInSingleRegion {
        /// Original face being partitioned.
        face: FaceId,
        /// Index in the caller's trace slice.
        trace: usize,
        /// Arranged segment index along the canonical trace direction.
        segment: usize,
    },
    /// One arranged trace segment belongs to more than one current descendant
    /// face.
    FaceSplitTraceAmbiguous {
        /// Original face being partitioned.
        face: FaceId,
        /// Index in the caller's trace slice.
        trace: usize,
        /// Arranged segment index along the canonical trace direction.
        segment: usize,
    },
    /// A requested split vertex is not a unique vertex of the outer boundary.
    VertexNotOnOuterBoundary {
        /// Face being split.
        face: FaceId,
        /// Vertex absent from, or repeated by, the outer boundary.
        vertex: VertexId,
    },
    /// The inputs do not form a cut of the requested kind. Examples include
    /// an adjacent-vertex chord, a disconnected chain, a trace already on
    /// the boundary, or a closed cut with zero signed chart area.
    DegenerateFaceSplit,
    /// The requested exact geometry operation failed.
    Geometry(
        /// Original geometry failure, including any unresolved predicate.
        GeometryError,
    ),
    /// Rebuilding an edited local record failed.
    Build(
        /// Original construction failure for the edited record.
        BuildError,
    ),
    /// The complete edited snapshot did not pass canonical validation.
    Validation(
        /// Findings from the failed validation pass.
        ValidationReport,
    ),
}

impl fmt::Display for TopologyEditError {
    /// Describe the failing attachment or partition, or display its nested cause.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Reference(error) => error.fmt(formatter),
            Self::InvalidReference { kind, index } => {
                write!(
                    formatter,
                    "invalid {kind:?} topology-edit target at index {index}"
                )
            }
            Self::WholeSurfaceFace(face) => {
                write!(formatter, "face {face:?} has no trimmable boundary")
            }
            Self::UnsupportedFaceSplitSurface(surface) => {
                write!(
                    formatter,
                    "exact face splitting is unsupported on {surface:?}"
                )
            }
            Self::UnsupportedFaceSplitCurve(curve) => {
                write!(
                    formatter,
                    "exact curve-driven face splitting is unsupported for {curve:?}"
                )
            }
            Self::FaceSplitEndpointNotOnOuterBoundary { face, endpoint } => {
                write!(
                    formatter,
                    "{endpoint:?} endpoint is not on face {face:?}'s outer boundary"
                )
            }
            Self::SurfaceCurveEndpointImageMismatch { face, endpoint } => write!(
                formatter,
                "{endpoint:?} pcurve endpoint does not lift to the spatial endpoint on face {face:?}",
            ),
            Self::FaceSplitEndpointAmbiguous { face, endpoint } => {
                write!(
                    formatter,
                    "{endpoint:?} endpoint is ambiguous on the boundary of face {face:?}"
                )
            }
            Self::ClosedFaceSplitNotInMaterial { face } => {
                write!(
                    formatter,
                    "closed face-split trace is not wholly inside face {face:?}'s material region"
                )
            }
            Self::DuplicateFaceSplitTrace { first, second } => {
                write!(
                    formatter,
                    "face-split traces {first} and {second} have the same direction-independent exact carrier"
                )
            }
            Self::OverlappingFaceSplitTraces { first, second } => {
                write!(
                    formatter,
                    "face-split traces {first} and {second} overlap over positive exact length"
                )
            }
            Self::FaceSplitTraceNotInSingleRegion {
                face,
                trace,
                segment,
            } => {
                write!(
                    formatter,
                    "face-split trace {trace} segment {segment} does not belong to one descendant of face {face:?}"
                )
            }
            Self::FaceSplitTraceAmbiguous {
                face,
                trace,
                segment,
            } => {
                write!(
                    formatter,
                    "face-split trace {trace} segment {segment} is ambiguous across descendants of face {face:?}"
                )
            }
            Self::VertexNotOnOuterBoundary { face, vertex } => {
                write!(
                    formatter,
                    "vertex {vertex:?} is not unique on face {face:?}'s outer boundary"
                )
            }
            Self::DegenerateFaceSplit => {
                formatter.write_str("inputs do not define the requested face split")
            }
            Self::Geometry(error) => error.fmt(formatter),
            Self::Build(error) => error.fmt(formatter),
            Self::Validation(report) => report.fmt(formatter),
        }
    }
}

impl std::error::Error for TopologyEditError {
    /// Expose a wrapped scope, geometry, construction or validation failure.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Reference(error) => Some(error),
            Self::Geometry(error) => Some(error),
            Self::Build(error) => Some(error),
            Self::Validation(report) => Some(report),
            _ => None,
        }
    }
}

impl From<GeometryError> for TopologyEditError {
    /// Preserve the original geometry failure as the typed cause.
    fn from(value: GeometryError) -> Self {
        Self::Geometry(value)
    }
}

impl From<BuildError> for TopologyEditError {
    /// Preserve the original construction failure as the typed cause.
    fn from(value: BuildError) -> Self {
        Self::Build(value)
    }
}

/// Endpoint involved in an edge or pcurve agreement failure.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub enum Endpoint {
    /// Start of the directed interval.
    Start,
    /// End of the directed interval.
    End,
}

/// Failure while staging or validating a canonical BREP model.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum BuildError {
    /// An input key was issued by a different builder.
    Reference(
        /// Scope mismatch from the rejected key or reference.
        GeometryReferenceError,
    ),
    /// An arena cannot assign another compact identifier.
    CapacityExceeded(
        /// Arena whose next index cannot be represented.
        EntityKind,
    ),
    /// A supplied typed ID does not resolve in this builder.
    InvalidReference {
        /// Referenced record family.
        kind: EntityKind,
        /// Invalid model-local index.
        index: usize,
    },
    /// Exact geometry construction or evaluation failed.
    Geometry(
        /// Original geometry failure, including any unresolved predicate.
        GeometryError,
    ),
    /// This curve family lacks a certificate for a regular closed edge.
    UnsupportedClosedEdge(
        /// Spatial family of the proposed one-vertex edge.
        Curve3Kind,
    ),
    /// A shared-vertex edge on a regular angular carrier does not span exactly one period.
    ClosedEdgePeriodMismatch,
    /// A curve/domain endpoint does not agree with the edge's vertex point.
    EdgeEndpointMismatch {
        /// Mismatched endpoint.
        endpoint: Endpoint,
    },
    /// An affine pcurve-to-edge correspondence has zero scale.
    DegenerateParameterCorrespondence,
    /// A wire has no edge uses.
    EmptyWire,
    /// One edge use appeared more than once in a wire.
    DuplicateEdgeUse(
        /// Use encountered twice in the proposed wire.
        EdgeUseId,
    ),
    /// An edge use already belongs to another wire.
    EdgeUseAlreadyOwned(
        /// Use already claimed by another wire.
        EdgeUseId,
    ),
    /// Consecutive oriented edge uses do not share a topological vertex.
    DisconnectedWire {
        /// Index of the first edge use in the broken pair.
        at: usize,
    },
    /// A wire is not closed by topological vertex identity.
    OpenWire,
    /// A face repeats one of its wires.
    DuplicateWire(
        /// Repeated boundary wire in the proposed face.
        WireId,
    ),
    /// A wire already belongs to another face.
    WireAlreadyOwned(
        /// Boundary wire already assigned to a face.
        WireId,
    ),
    /// A boundaryless whole face was requested for a non-closed carrier.
    UnsupportedWholeSurface(
        /// Carrier family requested for a face without trim wires.
        SurfaceKind,
    ),
    /// A complete closed-surface face cannot also carry trimming wires.
    WholeSurfaceHasInnerBoundaries,
    /// A planar wire encloses no certified nonzero parameter-space area.
    DegenerateWireArea(
        /// Wire whose chart supplied no usable nonzero signed area.
        WireId,
    ),
    /// The chart winding disagrees with the face orientation and outer or hole role.
    InconsistentWireOrientation(
        /// Wire with the unexpected traversal direction.
        WireId,
    ),
    /// The periodic latitude validator cannot represent the supplied wire or
    /// hole arrangement. A band can have one inner latitude wire.
    UnsupportedSphericalTrim(
        /// Wire at which the latitude specialization declined.
        WireId,
    ),
    /// A latitude trim violates chart continuity, direction, latitude range
    /// or the one-turn closure rule, or a band's two latitudes are misordered
    /// or incorrectly oriented.
    InvalidSphericalTrim(
        /// Wire associated with the failed latitude or band check.
        WireId,
    ),
    /// A face wire violates simplicity. A certified contact away from
    /// the permitted seam suffices even if the same curve pair has an
    /// unresolved span. A complete report missing a required seam also
    /// fails this check.
    SelfIntersectingWire(
        /// Boundary wire rejected by the simplicity check.
        WireId,
    ),
    /// The planar intersection solver could not complete a span pair needed
    /// for wire simplicity or disjointness. A known seam contact alone
    /// cannot rule out additional visits. Repeated wire IDs indicate a
    /// comparison within one loop. Simplicity checks stop at the first
    /// failing curve pair in path order.
    IncompleteWireIntersection {
        /// Wires supplying the first and second operands.
        wires: [WireId; 2],
        /// Curve positions in the two validation paths after contiguous
        /// restrictions have been reassembled.
        curves: [usize; 2],
        /// First unresolved promoted span pair, including its original reason.
        blocker: hypercurve::CurveIntersectionPairBlocker2,
    },
    /// Two face boundary wires have a certified shared point or arc.
    /// This witness takes precedence over geometric blockers elsewhere
    /// in the same path intersection report.
    IntersectingFaceWires {
        /// First conflicting wire.
        first: WireId,
        /// Second conflicting wire.
        second: WireId,
    },
    /// An inner wire is not strictly contained by the outer wire.
    InnerWireOutside(
        /// Hole rejected by the outer-boundary containment check.
        WireId,
    ),
    /// Two inner wires are nested rather than defining disjoint holes.
    NestedInnerWires {
        /// First nested wire.
        first: WireId,
        /// Second nested wire.
        second: WireId,
    },
    /// The current geometry-family combination has no image-agreement proof.
    UnsupportedEdgeUseAgreement {
        /// Spatial curve family.
        curve: Curve3Kind,
        /// Pcurve family.
        pcurve: CurveFamily2,
        /// Surface family.
        surface: SurfaceKind,
    },
    /// The correspondence does not map pcurve endpoints to the directed edge domain.
    ParameterCorrespondenceMismatch {
        /// Mismatched pcurve endpoint.
        endpoint: Endpoint,
    },
    /// Surface-evaluated pcurve and spatial edge disagree.
    EdgeUseImageMismatch {
        /// Mismatched pcurve endpoint.
        endpoint: Endpoint,
    },
    /// The complete analytic support frame of a pcurve image disagrees with
    /// its spatial edge.
    EdgeUseSupportMismatch,
    /// The directed analytic sweep of a pcurve image disagrees with its edge
    /// interval.
    EdgeUseSweepMismatch,
    /// A shell has no faces.
    EmptyShell,
    /// A shell repeats one face.
    DuplicateFace(
        /// Repeated face in the proposed shell.
        FaceId,
    ),
    /// A face already belongs to another shell.
    FaceAlreadyOwned(
        /// Face already assigned to a shell.
        FaceId,
    ),
    /// Shell faces do not form one edge-connected component.
    DisconnectedShell,
    /// A solid repeats one shell.
    DuplicateShell(
        /// Repeated shell in the proposed solid.
        ShellId,
    ),
    /// A shell already belongs to another solid.
    ShellAlreadyOwned(
        /// Shell already assigned to a solid.
        ShellId,
    ),
    /// A shell edge does not have exactly two uses.
    NonManifoldSolidEdge {
        /// Edge with invalid use count.
        edge: EdgeId,
        /// Number of uses in the shell.
        uses: usize,
    },
    /// A closed-shell edge pair traverses in the same direction.
    InconsistentSolidEdgeOrientation(
        /// Edge whose paired uses have matching direction.
        EdgeId,
    ),
    /// The incident edge germs do not form one circular vertex link.
    NonManifoldSolidVertex(
        /// Vertex whose incident edge germs failed the link check.
        VertexId,
    ),
    /// The shell orientation witness vanishes or lacks a required nonzero
    /// factor. A zero vertex fan alone cannot prove collapse of a curved shell.
    DegenerateShellVolume(
        /// Shell rejected by the signed-volume check.
        ShellId,
    ),
    /// A solid's outer shell is not certified outward-oriented.
    InwardSolidShell(
        /// Outer shell rejected by the outward-orientation check.
        ShellId,
    ),
    /// A void shell is not certified inward-oriented.
    OutwardVoidShell(
        /// Void shell rejected by the inward-orientation check.
        ShellId,
    ),
    /// The shell is not recognized by the active non-self-intersection proof.
    UnsupportedSolidShell(
        /// Shell lacking a recognized validation certificate.
        ShellId,
    ),
    /// Face sheets contact away from one shared topological edge or vertex.
    /// This includes torus patches covering the same open parameter cell.
    SelfIntersectingSolidShell(
        /// Shell with an impermissible contact between sheets.
        ShellId,
    ),
    /// A void shell is not strictly contained by the outer shell.
    VoidShellOutside(
        /// Void shell rejected by the outer-shell containment check.
        ShellId,
    ),
    /// Two void shells touch, overlap, or contain one another.
    IntersectingVoidShells {
        /// First conflicting void shell.
        first: ShellId,
        /// Second conflicting void shell.
        second: ShellId,
    },
    /// A staged edge use was never assigned to a wire.
    OrphanEdgeUse(
        /// Stored use without an owning wire.
        EdgeUseId,
    ),
    /// A staged wire was never assigned to a face.
    OrphanWire(
        /// Stored wire without an owning face.
        WireId,
    ),
    /// A staged face was never assigned to a shell.
    OrphanFace(
        /// Stored face without an owning shell.
        FaceId,
    ),
}

impl BuildError {
    /// Inspect failures of geometric evaluation and retained wire contacts
    /// before attempting a different construction. An arena index limit
    /// is a representation restriction, separate from allocator refusal.
    pub(crate) fn is_resource_failure(&self) -> bool {
        match self {
            Self::Geometry(error) => error.is_resource_failure(),
            Self::IncompleteWireIntersection { blocker, .. } => {
                blocker.kind().uncertainty_reason().is_resource_failure()
            }
            _ => false,
        }
    }
}

impl fmt::Display for BuildError {
    /// Display the variant and its diagnostic fields in debug form.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(formatter, "{self:?}")
    }
}

impl std::error::Error for BuildError {
    /// Expose the original scope or geometry error when present.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Reference(error) => Some(error),
            Self::Geometry(error) => Some(error),
            _ => None,
        }
    }
}

impl From<GeometryError> for BuildError {
    /// Preserve the original geometry failure as the typed cause.
    fn from(value: GeometryError) -> Self {
        Self::Geometry(value)
    }
}

/// Blockers reported by one failed validation pass. Finishing a builder groups
/// orphan uses, wires and faces in arena order. If that list cannot grow,
/// the storage error replaces its incomplete prefix. A failed replay,
/// proof check or final table reservation can stop at the first error.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ValidationReport {
    /// Typed findings in the order the failing pass reported them.
    pub(super) errors: Vec<BuildError>,
}

impl ValidationReport {
    /// Borrows the reported blockers in validation order.
    pub fn errors(&self) -> &[BuildError] {
        &self.errors
    }

    /// Transfers ownership of the same ordered findings.
    pub fn into_errors(self) -> Vec<BuildError> {
        self.errors
    }
}

impl fmt::Display for ValidationReport {
    /// Display the number of blockers. Inspect the report for their individual causes.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            formatter,
            "{} model validation blocker(s)",
            self.errors.len()
        )
    }
}

impl std::error::Error for ValidationReport {}
