//! Immutable typed-arena topology and validated construction.

use std::collections::{HashMap, HashSet};
use std::fmt;
use std::sync::{Arc, OnceLock};

use hypercurve::{
    BooleanOp, CircularArc2, Classification, Contour2, ContourPointLocation, CubicBezier2, Curve2,
    CurveFamily2, CurveGeometry2, CurvePath2, CurveRegion2, LineLineIntersection, LineSeg2,
    Point2 as CurvePoint2, QuadraticBezier2, RationalBezier2, RationalQuadraticBezier2,
    RegionPointLocation, Segment2,
};
use hyperlattice::{Aabb, Matrix4, Point2, Point3, Real, Vector3};
use hyperlimit::{PredicateOutcome, compare_point3_lexicographic, compare_reals, point3_equal};

#[cfg(test)]
use crate::ParameterDomain;

use crate::error::GeometryError;
use crate::geometry::{
    Curve3, Curve3ExactData, Curve3Kind, CurveParameterLocation, EllipseArcExactData, Pcurve,
    Surface, SurfaceExactData, SurfaceIntersectionBoundaryContact, SurfaceIntersectionCurve,
    SurfaceIntersectionOperand, SurfaceIntersectionPcurve, SurfaceIsoAxis, SurfaceKind,
    SurfacePcurveCorrespondence, SweepProgress, affine_transform_orientation,
    materialize_nurbs_parameter_graph, rational_bilinear_parameter_curve,
    resolve_planar_classification,
};
use crate::{GeometricPoint3, Parameter, ParameterRange};

mod builder;
mod correspondence;
mod edit;
mod error;
mod helpers;
mod ids;
mod measure;
mod model;
mod profile;
/// Distinguish rejected loop contacts from an incomplete simplicity proof.
pub(crate) use profile::NativeLoopCheck;
/// Check supported profile fragments before admitting a closed loop.
pub(crate) use profile::check_native_loop;
/// Require a revolution profile to stay strictly clear of the axis.
pub(crate) use profile::positive_radius;
/// Materialize a checked row of native spans for profile construction.
pub(crate) use profile::publish_native_spans;
/// Apply the same exterior and hole roles to retained or projected paths.
pub(crate) use profile::region_from_outer_and_holes;
mod query;
mod records;
mod sweep;
/// Fixed section relative to a candidate shared wall trajectory.
pub(crate) use sweep::TranslationSection;
/// Share exact coordinate reduction between sweep queries and reconstruction.
pub(crate) use sweep::compact_sweep_coordinate;
mod transfer;
mod transform;
mod validation;
mod wire_geometry;

/// Allow isolated stationary parameters on a proved straight sweep.
pub(crate) use crate::geometry::certified_straight_sweep_image;
/// Require strict transverse progress across the swept section planes.
pub(crate) use crate::geometry::certified_sweep_progress;
/// Use angular sweep for circular arcs whose pcurve parameter is nonlinear in the edge angle.
pub use correspondence::ParameterCorrespondence;
/// Track the arena records created by each split or partition before binding them to the
/// edited model.
///
pub use edit::*;
/// Construction, editing and queries can fail at different stages. Keep the affected entity
/// and the cause when reporting a failure.
///
pub use error::*;
/// Compare complete circle maps including their phase and direction.
pub(crate) use helpers::circle_data_parameterizations_equal;
/// Order supported trace definitions for deterministic editing.
pub(crate) use helpers::compare_curve3_exact_data;
use helpers::*;
/// Resolve a position only in its original arena. A position alone cannot identify an entity
/// across revisions.
///
pub use ids::*;
/// Keep construction keys bound to the builder that issued them.
pub(crate) use model::ConstructionScope;
use records::FaceBoundary;
/// Use the validated incidence and orientation of the owning revision when interpreting these
/// records.
///
pub use records::*;

/// A positive difference of exponentials whose sign requires more precision
/// than the default strict comparison supplies.
#[cfg(test)]
fn unresolved_positive_difference() -> Real {
    let tiny: Real = "1e-2000".parse().unwrap();
    (Real::pi() + &tiny + &tiny).exp().unwrap() - (Real::pi() + &tiny).exp().unwrap()
}

#[cfg(test)]
mod builder_tests;
#[cfg(test)]
mod tests;

/// How to attach one split endpoint to an existing face boundary.
enum FaceSplitEndpointLocation {
    /// Reuse an exact incident vertex.
    Vertex(
        /// Vertex already incident to the trimmed boundary.
        VertexId,
    ),
    /// Subdivide the incident edge at an interior parameter.
    Edge {
        /// Shared spatial edge to divide.
        edge: EdgeId,
        /// Selected position on the spatial carrier.
        parameter: Parameter,
        /// Use and chart contact for a split backed by intersection evidence.
        /// A one-element array keeps the checked allocation and its length
        /// invariant without placing the full contact in every location.
        pcurve_split: Option<Box<[(EdgeUseId, SurfaceIntersectionBoundaryContact); 1]>>,
    },
}

/// Planar line cut ordered by its exact endpoints for repeatable partitioning.
struct OrderedFaceSplitTrace {
    /// Position in the caller’s input list.
    source_index: usize,
    /// Line directed from the lesser to the greater endpoint.
    curve: Curve3,
    /// First point in exact lexicographic order.
    lower: Point3,
    /// Last point in exact lexicographic order.
    upper: Point3,
}

/// Intersection with its chart evidence and spatial ordering key.
#[derive(Clone)]
struct OrderedSurfaceCurveTrace {
    /// Input position retained through sorting.
    source_index: usize,
    /// Oriented trace with both surface correspondences.
    intersection: SurfaceIntersectionCurve,
    /// Spatial carrier in the chosen traversal for exact comparison.
    exact_key: Curve3,
}

/// Immutable validated BREP arena.
#[derive(Clone, Debug)]
pub struct ArenaModel {
    /// Shared immutable geometry, topology and revision-local proof caches.
    data: Arc<ModelData>,
}

/// Transactional copy-on-write model edit.
///
/// Replacement operations may temporarily violate model invariants so related
/// records can be changed together. [`ArenaEdit::commit`] replays the entire staged
/// snapshot through [`ArenaModelBuilder`]; failure leaves the source model intact.
#[derive(Clone, Debug)]
pub struct ArenaEdit {
    /// Private snapshot to rebuild on commit, shared until the first write.
    staged: ArenaModel,
    /// A wire or face replacement may have changed the chart of an edge use.
    chart_owners_dirty: bool,
}

/// Owned records, reverse incidence tables and reusable certificates of one
/// immutable arena revision. Per-solid vectors are indexed by solid slot.
#[derive(Clone, Debug)]
struct ModelData {
    /// Canonical exact points in vertex-ID order.
    vertices: Vec<Vertex>,
    /// Spatial carrier arena, including complete sources of trimmed edges.
    curves: Vec<Curve3>,
    /// Face-chart curves referenced by directed edge uses.
    pcurves: Vec<Pcurve>,
    /// Support surfaces, including staged records that no face consumes.
    surfaces: Vec<Surface>,
    /// Canonical edges with endpoint IDs, source carrier and trim interval.
    edges: Vec<Edge>,
    /// Oriented edge occurrences with pcurve and chart correspondence.
    edge_uses: Vec<EdgeUse>,
    /// Ordered loops of directed uses.
    wires: Vec<Wire>,
    /// Oriented supports with whole or trimmed boundaries.
    faces: Vec<Face>,
    /// Connected face collections with validated adjacency.
    shells: Vec<Shell>,
    /// Volume records with outer shell and optional cavities.
    solids: Vec<Solid>,
    /// Distinct incident edge IDs by vertex in insertion order.
    vertex_edges: Vec<Vec<EdgeId>>,
    /// All directed occurrences of each shared edge.
    edge_uses_by_edge: Vec<Vec<EdgeUseId>>,
    /// Unique containing wire per validated edge use.
    edge_use_wire: Vec<WireId>,
    /// Unique containing face for each wire.
    wire_face: Vec<FaceId>,
    /// Unique containing shell for each face.
    face_shell: Vec<ShellId>,
    /// Owner of a volume shell, or None for a sheet shell.
    shell_solid: Vec<Option<SolidId>>,
    /// Which solid slots carry validated certification state for reuse.
    solid_certificates_valid: Vec<bool>,
    /// Recognized cylindrical solids and the geometry needed by native queries.
    certified_cylinders: Vec<Option<CertifiedCylinderShell>>,
    /// Sphere-based solids, including clips, Boolean regions and strict cavities.
    certified_spheres: Vec<Option<CertifiedSphereShell>>,
    /// Two-sphere construction relations used in exact measure and membership.
    certified_sphere_pairs: Vec<Option<CertifiedSpherePairShell>>,
    /// Admitted frustum data for analytic volume and classification.
    certified_cone_frustums: Vec<Option<CertifiedConeFrustumShell>>,
    /// Admitted ring-torus frames and radii.
    certified_tori: Vec<Option<CertifiedTorusShell>>,
    /// Profile and cavity proofs by solid index, absent for other families.
    certified_revolutions: Vec<Option<CertifiedRevolutionShell>>,
    /// Section and wall data for recognized loft solids.
    certified_lofts: Vec<Option<CertifiedLoftShell>>,
    /// Retained path and profile evidence for supported sweep queries.
    certified_curve_sweeps: Vec<Option<CertifiedCurveSweepShell>>,
    /// Prism profile and frame evidence for membership and Boolean dispatch.
    certified_prisms: Vec<Option<CertifiedPrismShell>>,
    /// Orthonormal or transported frames and material sections by height band.
    certified_axial_shells: Vec<Option<CertifiedAxialShell>>,
    /// Graph, base and footprint data for admitted tensor-capped solids.
    certified_tensor_graphs: Vec<Option<CertifiedTensorGraphShell>>,
    /// First successful full-model enclosure, including a successful empty result.
    bounds: OnceLock<Option<Aabb>>,
    /// Per-face cache of successfully materialized planar contours.
    face_contours: Vec<OnceLock<Vec<Contour2>>>,
}

/// Family witnesses for one solid, including any certified cavity effects.
#[derive(Clone, Debug)]
struct CertifiedSolid {
    /// Finite cylinder, possibly with spherical subtraction.
    cylinder: Option<CertifiedCylinderShell>,
    /// Whole or restricted sphere with applicable cavities.
    sphere: Option<CertifiedSphereShell>,
    /// Oriented Boolean between two balls.
    sphere_pair: Option<CertifiedSpherePairShell>,
    /// Bounded cone with its angular selection.
    cone_frustum: Option<CertifiedConeFrustumShell>,
    /// Ring torus with its retained axial or angular region.
    torus: Option<CertifiedTorusShell>,
    /// Full turn with the retained meridian and any void profiles.
    revolution: Option<CertifiedRevolutionShell>,
    /// Ordered sections and interpolation laws.
    loft: Option<CertifiedLoftShell>,
    /// Moving frame and progress proof along a sweep.
    curve_sweep: Option<CertifiedCurveSweepShell>,
    /// Extruded profile and cap parameter limits.
    prism: Option<CertifiedPrismShell>,
    /// Constant sections between ordered height events.
    axial: Option<CertifiedAxialShell>,
    /// Footprint and height graph over a planar base.
    tensor_graph: Option<CertifiedTensorGraphShell>,
}

/// A complete oriented boundary proof, reconstructed from native faces. Each
/// open height band has this exact material section. The frame is orthonormal
/// on admission; validated transforms may carry an invertible affine frame.
#[derive(Clone, Debug)]
struct CertifiedAxialShell {
    /// Reference point for heights and section coordinates.
    origin: Point3,
    /// First transverse basis vector.
    u: Vector3,
    /// Second transverse basis vector.
    v: Vector3,
    /// Displacement per unit of axial height.
    axis: Vector3,
    /// Distinct sorted heights of shell events.
    heights: Vec<Real>,
    /// Section between each consecutive pair of heights.
    bands: Vec<CertifiedAxialBand>,
}

/// Constant material in one open height interval.
#[derive(Clone, Debug)]
struct CertifiedAxialBand {
    /// Filled section including holes and disconnected components.
    region: CurveRegion2,
    /// Section area before applying the spatial frame determinant.
    area: Real,
}

/// Builder-owned proofs have two scopes: admission is partial, whereas a
/// validated transfer preserves its complete set of available certificates.
/// A missing admission proof must be retried, never cached as impossible.
#[derive(Debug)]
enum BuilderSolidCertificates {
    /// Positive family proofs known so far for a newly checked solid.
    Admitted(
        /// Newly recognized families eligible for reuse at commit.
        CertifiedSolid,
    ),
    /// Complete set of available proofs transported by the caller.
    Transferred(
        /// Inherited whole-solid witnesses, including absent families.
        CertifiedSolid,
    ),
}

impl BuilderSolidCertificates {
    /// Move one family into the final model, once per field at commit.
    /// A transfer carries even an absent slot. An admitted record supplies
    /// only eligible positive evidence. Outer `None` asks the caller to
    /// run the original recognition path for this family.
    fn take_family<T>(
        &mut self,
        family: impl FnOnce(&mut CertifiedSolid) -> &mut Option<T>,
        admissible: bool,
    ) -> Option<Option<T>> {
        match self {
            Self::Transferred(proofs) => Some(family(proofs).take()),
            Self::Admitted(proofs) if admissible => family(proofs).take().map(Some),
            Self::Admitted(_) => None,
        }
    }
}

/// Translated disk between horizontal caps used for cavity nesting.
#[derive(Clone, Debug)]
struct CertifiedZPrismShell {
    /// Horizontal x displacement per unit increase in z.
    dx_dz: Real,
    /// Horizontal y displacement per unit increase in z.
    dy_dz: Real,
    /// Complete upper boundary in the xy plane.
    contour: Contour2,
    /// Lower cap height.
    z_min: Real,
    /// Upper cap height.
    z_max: Real,
}

/// Affine extrusion of a filled profile between parallel caps.
#[derive(Clone, Debug)]
struct CertifiedPrismShell {
    /// Planar footprint and available measure.
    profile: CertifiedPrismProfile,
    /// Frame origin at zero extrusion parameter.
    origin: Point3,
    /// First profile basis vector.
    u: Vector3,
    /// Second profile basis vector.
    v: Vector3,
    /// Displacement per unit parameter.
    extrusion: Vector3,
    /// Parameter of the first cap.
    parameter_min: Real,
    /// Parameter of the last cap.
    parameter_max: Real,
}

/// Footprint evidence for classification and volume of an admitted prism.
#[derive(Clone, Debug)]
enum CertifiedPrismProfile {
    /// Boundary paths recovered from the cap.
    Paths {
        /// Exterior loop in profile coordinates.
        outer: CurvePath2,
        /// Interior loops excluded from the material.
        holes: Vec<CurvePath2>,
        /// Profile area derived from cap geometry during validation and replay.
        area: Option<Real>,
    },
    /// Direct evidence from an exact region construction.
    CurveRegion {
        /// Authoritative filled region in the profile frame.
        region: CurveRegion2,
        /// Available profile area before spatial scaling.
        area: Option<Real>,
    },
}

/// Finite cylinder and any spherical exclusion needed to describe material.
#[derive(Clone, Debug)]
struct CertifiedCylinderShell {
    /// Reference point for axial parameters.
    origin: Point3,
    /// Unit vector along the cylinder.
    axis: Vector3,
    /// Radial distance to the wall.
    radius: Real,
    /// Lower axial parameter.
    v_min: Real,
    /// Upper axial parameter.
    v_max: Real,
    /// Absent for an intact cylinder.
    sphere_subtraction: Option<CertifiedCylinderSphereSubtraction>,
}

/// Ball removed from a finite cylindrical carrier.
#[derive(Clone, Debug)]
enum CertifiedCylinderSphereSubtraction {
    /// A cavity strictly inside the cylinder.
    Void {
        /// Center in model space.
        center: Point3,
        /// Positive sphere radius.
        radius: Real,
    },
    /// One connected remainder after a cut through the wall.
    Component {
        /// Center in model space.
        center: Point3,
        /// Positive sphere radius.
        radius: Real,
        /// Retained end of the cut cylinder.
        side: CertifiedCylinderSphereComponentSide,
    },
}

/// Position of a retained component along the cylinder axis.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum CertifiedCylinderSphereComponentSide {
    /// Component at the smaller axial parameters.
    Lower,
    /// Component at the larger axial parameters.
    Upper,
}

/// Ball with optional clipping or Boolean relation and enclosed voids.
#[derive(Clone, Debug)]
struct CertifiedSphereShell {
    /// Center in model space.
    center: Point3,
    /// Positive sphere radius.
    radius: Real,
    /// Interior volumes removed from a whole sphere.
    voids: Vec<CertifiedSphereVoid>,
    /// Selection law for the outer boundary.
    region: CertifiedSphereRegion,
}

/// Strict cavity in an otherwise whole ball.
#[derive(Clone, Debug)]
enum CertifiedSphereVoid {
    /// Interior spherical shell.
    Sphere {
        /// Center in model space.
        center: Point3,
        /// Positive sphere radius.
        radius: Real,
    },
    /// Capped cylindrical cavity.
    Cylinder(
        /// Axis, radius and cap limits of the excluded interior.
        Box<[CertifiedSphereCylinderVoid; 1]>,
    ),
}

impl CertifiedSphereVoid {
    /// Keep the larger frame out of the common spherical record.
    /// Reserve exactly one frame so boxing needs no shrink or growth.
    fn cylinder(frame: CertifiedSphereCylinderVoid) -> crate::GeometryResult<Self> {
        let Ok(slot) = crate::reservation::geometry_vec([frame])?
            .into_boxed_slice()
            .try_into()
        else {
            unreachable!("one cylindrical cavity frame")
        };
        Ok(Self::Cylinder(slot))
    }
}

/// Cylinder strictly enclosed by a spherical exterior.
#[derive(Clone, Debug)]
struct CertifiedSphereCylinderVoid {
    /// Reference point for axial parameters.
    origin: Point3,
    /// Unit vector along the cylinder.
    axis: Vector3,
    /// Radial distance to the wall.
    radius: Real,
    /// Lower axial parameter.
    v_min: Real,
    /// Upper axial parameter.
    v_max: Real,
}

/// Material selection relative to the supporting ball.
#[derive(Clone, Debug)]
enum CertifiedSphereRegion {
    /// No exterior clipping.
    Whole,
    /// Height slab through the ball.
    Axial(
        /// Unit axis and included height limits.
        CertifiedSphereAxialClip,
    ),
    /// Inside or outside a coaxial wall.
    Radial(
        /// Wall radius, axis and retained side.
        CertifiedSphereRadialClip,
    ),
    /// Boolean against a capped cylinder.
    FiniteCylinder(
        /// Cylinder limits and operand selection law.
        CertifiedSphereFiniteCylinderRegion,
    ),
}

/// Height interval measured from the sphere center.
#[derive(Clone, Debug)]
struct CertifiedSphereAxialClip {
    /// Unit direction for signed height.
    axis: Vector3,
    /// Included lower height.
    min: Real,
    /// Included upper height.
    max: Real,
}

/// Cylindrical wall through the sphere’s axial frame.
#[derive(Clone, Debug)]
struct CertifiedSphereRadialClip {
    /// Unit direction through the center.
    axis: Vector3,
    /// Radius of the clipping cylinder.
    radius: Real,
    /// Which side of the wall belongs to the solid.
    side: CertifiedSphereRadialSide,
}

/// Capped cylinder used to evaluate a sphere-based Boolean.
#[derive(Clone, Debug)]
struct CertifiedSphereFiniteCylinderRegion {
    /// Reference point for axial parameters.
    origin: Point3,
    /// Unit vector along the cylinder.
    axis: Vector3,
    /// Radial distance to the wall.
    radius: Real,
    /// Lower axial parameter.
    v_min: Real,
    /// Upper axial parameter.
    v_max: Real,
    /// How to combine cylinder and sphere membership.
    operation: CertifiedSphereFiniteCylinderOperation,
}

/// Region operation with the sphere first and cylinder second.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum CertifiedSphereFiniteCylinderOperation {
    /// Material of either operand.
    Union,
    /// Material common to both operands.
    Intersection,
    /// First operand with the second interior removed.
    Difference,
}

/// Radial material side, including the common boundary.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum CertifiedSphereRadialSide {
    /// At most the clipping radius.
    Inside,
    /// At least the clipping radius.
    Outside,
}

/// Operation on the two balls recovered from the retained caps.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum CertifiedSpherePairKind {
    /// Material of either operand.
    Union,
    /// Material common to both operands.
    Intersection,
    /// First operand with the second interior removed.
    Difference,
}

/// Ordered operands of a two-sphere boundary.
#[derive(Clone, Debug)]
struct CertifiedSpherePairShell {
    /// Center of the first ball.
    first_center: Point3,
    /// Radius of the first ball.
    first_radius: Real,
    /// Center of the second ball.
    second_center: Point3,
    /// Radius of the second ball.
    second_radius: Real,
    /// Boolean determining which cap interiors survive.
    kind: CertifiedSpherePairKind,
}

/// One spherical face bounded by a circle of constant latitude.
#[derive(Clone, Debug)]
struct CertifiedSphericalCapFace {
    /// Center of the sphere.
    center: Point3,
    /// Unit vector toward the positive pole.
    axis: Vector3,
    /// Sphere radius.
    radius: Real,
    /// Angular height of the trimming circle.
    latitude: Real,
    /// Whether the face contains the positive pole.
    upper: bool,
    /// Material orientation relative to the sphere chart.
    orientation: Orientation,
}

/// Bounded conical solid in generator coordinates.
#[derive(Clone, Debug)]
struct CertifiedConeFrustumShell {
    /// Common apex of the cone generators.
    apex: Point3,
    /// Unit direction of increasing axial height.
    axis: Vector3,
    /// Angle of a generator from the axis.
    semi_angle: Real,
    /// Lower distance along a generator.
    v_min: Real,
    /// Upper distance along a generator.
    v_max: Real,
    /// Retained angular range.
    region: CertifiedConeFrustumRegion,
}

/// Angular selection for a frustum.
#[derive(Clone, Debug)]
enum CertifiedConeFrustumRegion {
    /// All azimuths.
    Whole,
    /// Half-space bounded by an axial plane.
    LongitudinalHalf {
        /// Normal pointing into the kept half.
        interior_normal: Vector3,
    },
    /// Convex wedge between radial planes.
    Sector(
        /// Interior half-spaces and their angular sweep.
        CertifiedAngularSector,
    ),
}

/// A convex angular sector, certified from complete periodic surface coverage.
#[derive(Clone, Debug)]
struct CertifiedAngularSector {
    /// Half-space normals pointing into the sector.
    interior_normals: Vec<Vector3>,
    /// Included angle in radians for volume integration.
    sweep: Real,
}

/// Ring torus with possible planar restrictions.
#[derive(Clone, Debug)]
struct CertifiedTorusShell {
    /// Center of the generating circle’s orbit.
    center: Point3,
    /// Unit rotation axis.
    axis: Vector3,
    /// Distance from the axis to the tube centerline.
    major_radius: Real,
    /// Radius of the tube cross section.
    minor_radius: Real,
    /// Retained part of the torus.
    region: CertifiedTorusRegion,
}

/// Clipping law applied to the torus tube.
#[derive(Clone, Debug)]
enum CertifiedTorusRegion {
    /// Untrimmed ring.
    Whole,
    /// Slab perpendicular to the axis.
    Axial {
        /// Minimum signed height from the center.
        min: Real,
        /// Maximum signed height from the center.
        max: Real,
    },
    /// Half of the ring bounded by an axial plane.
    LongitudinalHalf {
        /// Normal pointing into the retained half.
        interior_normal: Vector3,
    },
    /// Angular restriction with height limits.
    SectorBand {
        /// Kept azimuthal sector.
        angular: CertifiedAngularSector,
        /// Minimum signed height from the center.
        min: Real,
        /// Maximum signed height from the center.
        max: Real,
    },
}

/// Meridian and axis recovered from oriented, closed face records.
/// The outer and cavity loops use positive radial coordinates.
#[derive(Clone, Debug)]
pub(crate) struct CertifiedRevolutionShell {
    /// Reference point for axial heights.
    pub(crate) axis_origin: Point3,
    /// Unit vector defining increasing height.
    pub(crate) axis: Vector3,
    /// Boundary of the outer material profile.
    profile: CertifiedRevolutionBoundary,
    /// Cavity profiles to remove from the outer interior.
    voids: Vec<CertifiedRevolutionBoundary>,
}

/// One oriented profile loop in radius and signed axial height.
#[derive(Clone, Debug)]
enum CertifiedRevolutionBoundary {
    /// Native line and arc segments with direct contour predicates.
    Native(
        /// Complete directed contour for membership and contact tests.
        Contour2,
    ),
    /// A path retaining spline spans or procedural source charts.
    Curved(
        /// Directed curve path with its retained source intervals.
        CurvePath2,
    ),
}

impl CertifiedRevolutionBoundary {
    /// Return the signed integral of radius over the profile interior.
    /// The volume consumer multiplies by a full turn. A missing integral
    /// is distinct from an unresolved geometric decision.
    fn signed_x_first_moment(&self) -> Result<Option<Real>, GeometryError> {
        match self {
            Self::Native(contour) => contour.signed_x_first_moment().map_err(GeometryError::from),
            Self::Curved(path) => crate::error::classified(
                path.boundary_loop()
                    .map_err(GeometryError::from)?
                    .area_moments(),
            )
            .map_err(GeometryError::from)
            .and_then(resolve_planar_classification)
            .map(|moments| moments.map(|moments| moments.x_moment().clone())),
        }
    }

    /// Locate a represented radius and height using this loop’s native predicates.
    fn classify_point(
        &self,
        point: &CurvePoint2,
    ) -> Result<Classification<ContourPointLocation>, GeometryError> {
        match self {
            Self::Native(contour) => {
                crate::error::classified(contour.classify_point(point)).map_err(GeometryError::from)
            }
            Self::Curved(path) => {
                crate::error::classified(path.classify_point(&point.clone().into()))
                    .map_err(GeometryError::from)
            }
        }
    }

    /// Use the first directed endpoint as a witness after contact exclusion.
    fn start(&self) -> hypercurve::CurvePoint2 {
        match self {
            Self::Native(contour) => contour.segments()[0].start().clone().into(),
            Self::Curved(path) => path.start(),
        }
    }

    /// Use represented coordinates when available and otherwise preserve
    /// the selected point for exact curve-path membership.
    fn classify_retained_point(
        &self,
        point: &hypercurve::CurvePoint2,
    ) -> Result<Classification<ContourPointLocation>, GeometryError> {
        if let Some(coordinates) = point.coordinates() {
            return self.classify_point(coordinates);
        }
        crate::error::classified(self.as_curve_path()?.classify_point(point))
            .map_err(GeometryError::from)
    }

    /// Promote native segments in order after checking the curve array,
    /// or share the existing path. Propagate refused storage and invalid joins.
    fn as_curve_path(&self) -> Result<CurvePath2, GeometryError> {
        match self {
            Self::Native(contour) => CurvePath2::try_new(crate::reservation::collect_geometry(
                contour
                    .segments()
                    .iter()
                    .cloned()
                    .map(|segment| Curve2::try_from(segment).map_err(GeometryError::from)),
            )?)
            .map_err(GeometryError::from),
            Self::Curved(path) => Ok(path.clone()),
        }
    }

    /// Detect every shared image between profile loops, including a
    /// parameter interval paired with one point on the other operand.
    /// An incomplete path intersection cannot certify disjointness.
    fn intersects(&self, other: &Self) -> Result<bool, GeometryError> {
        if let (Self::Native(first), Self::Native(second)) = (self, other) {
            return first
                .intersect_contour(second)
                .map(|intersections| !intersections.is_empty())
                .map_err(GeometryError::from);
        }
        let result = self
            .as_curve_path()?
            .intersect_path(&other.as_curve_path()?)
            .map_err(GeometryError::from)?;
        if crate::error::first_pair_blocker(
            result.blockers().iter().map(|pair| pair.blocker().kind()),
        )?
        .is_some()
        {
            return Err(GeometryError::UnsupportedIntersection);
        }
        Ok(!result.is_disjoint())
    }

    /// Borrow only an already stored line/arc contour.
    const fn native_contour(&self) -> Option<&Contour2> {
        match self {
            Self::Native(contour) => Some(contour),
            Self::Curved(_) => None,
        }
    }
}

/// A solid between a planar base region and a rational Bézier tensor graph
/// above it, with planar walls parallel to `direction`. Points decompose as
/// `p - origin = a u + b v + c direction`; the solid is `(a, b)` in `profile`
/// and `0 <= c <= f(a, b)`, where `f` is the graph height of `top` or, over
/// a cap's region, the cap's height.
#[derive(Clone, Debug)]
struct CertifiedTensorGraphShell {
    /// Reference point in the base plane.
    origin: Point3,
    /// First base tangent.
    u: Vector3,
    /// Second base tangent.
    v: Vector3,
    /// Transverse displacement per unit graph height.
    direction: Vector3,
    /// Outer footprint in base coordinates.
    profile: CurvePath2,
    /// Holes of the base region, in the base frame.
    profile_holes: Vec<CurvePath2>,
    /// Tensor support giving the upper height outside the caps.
    top: Surface,
    /// Up-facing planar caps parallel to the base at one height `c`; each
    /// keeps its plane frame and its exact outer boundary in that frame.
    caps: Vec<CertifiedGraphCap>,
}

/// One planar cap of a tensor graph solid.
#[derive(Clone, Debug)]
struct CertifiedGraphCap {
    /// Reference point in the cap plane.
    origin: Point3,
    /// First chart tangent.
    u: Vector3,
    /// Second chart tangent.
    v: Vector3,
    /// Cap level in the base frame.
    height: Real,
    /// Outer cap loop in cap coordinates.
    boundary: CurvePath2,
    /// Inner boundaries of the cap's region, in the cap frame.
    holes: Vec<CurvePath2>,
}

/// Piecewise interpolated sections with a common spatial frame.
#[derive(Clone, Debug)]
struct CertifiedLoftShell {
    /// Reference point at zero height.
    origin: Point3,
    /// First section axis.
    u: Vector3,
    /// Second section axis.
    v: Vector3,
    /// Displacement per height unit.
    height_axis: Vector3,
    /// Contiguous section intervals in height order.
    spans: Vec<CertifiedLoftSpan>,
    /// Integrated section area before applying the spatial Jacobian.
    parameter_volume: Real,
}

impl CertifiedLoftShell {
    /// Signed volume scale of the section frame. At admission the lower
    /// cap is reversed, so a positive value points into the solid. A later
    /// reflection can change this sign while also reversing the boundary.
    fn signed_jacobian(&self) -> Real {
        self.u.dot(&self.v.cross(&self.height_axis))
    }
}

/// Interpolation law between adjacent sections.
#[derive(Clone, Debug)]
struct CertifiedLoftSpan {
    /// Lower section parameter.
    start: Real,
    /// Upper section parameter.
    end: Real,
    /// How to reconstruct each intermediate footprint.
    interpolation: CertifiedLoftInterpolation,
}

/// Section correspondence established by the wall geometry.
#[derive(Clone, Debug)]
enum CertifiedLoftInterpolation {
    /// Scale and translate one contour continuously.
    Homothetic {
        /// Reference section at the lower endpoint.
        profile: Contour2,
        /// Upper scale relative to the lower section.
        scale: Real,
        /// Upper displacement after scaling.
        translation: CurvePoint2,
    },
    /// Interpolate corresponding vertices of convex sections.
    ConvexCorresponding {
        /// Lower polygon in correspondence order.
        lower: Vec<CurvePoint2>,
        /// Upper polygon with matching indices.
        upper: Vec<CurvePoint2>,
    },
}

/// Moving planar section whose progress selects a unique cross section.
#[derive(Clone, Debug)]
struct CertifiedCurveSweepShell {
    /// Local exterior contour.
    profile: Contour2,
    /// Local interior contours.
    holes: Vec<Contour2>,
    /// Spatial trajectory of the frame origin.
    path: Curve3,
    /// First basis vector as a function of the path parameter.
    u_path: Curve3,
    /// Second basis vector as a function of the path parameter.
    v_path: Curve3,
    /// Area factor integrated against normalized transverse progress.
    area_scale_integral: Real,
    /// Evidence for affine inversion or monotone section recovery.
    progress: SweepProgress,
}

/// Connected tensor wall boundary spanning two sweep sections.
struct TensorPathChain {
    /// Start vertex on the lower section.
    lower: VertexId,
    /// End vertex on the upper section.
    upper: VertexId,
    /// Carrier directed from lower to upper.
    curve: Curve3,
    /// First retained boundary parameter.
    parameter_start: Real,
    /// Last retained boundary parameter.
    parameter_end: Real,
}

/// Pin the warmed ordering decisions for a complete footprint under
/// both ambient policies. A declined proof cannot satisfy the counts.
#[cfg(all(test, feature = "dispatch-trace"))]
pub(crate) fn check_profile_dispatch<T>(
    recover: impl Fn() -> Result<Option<T>, GeometryError>,
    rational: u64,
    structural_signs: [u64; 2],
) {
    use hypercurve::PredicatePolicy;
    use hyperreal::dispatch_trace;
    for (policy, signs) in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512]
        .into_iter()
        .zip(structural_signs)
    {
        hypercurve::evaluate_under(policy, || {
            assert!(recover().unwrap().is_some());
            dispatch_trace::reset();
            assert!(dispatch_trace::with_recording(&recover).unwrap().is_some());
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                rational
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                signs
            );
        })
        .certified()
        .unwrap();
    }
}

/// Vertical prism operand recovered for planar Boolean operations.
pub(crate) struct CertifiedZPrismProfile {
    /// Complete xy material footprint.
    pub(crate) region: CurveRegion2,
    /// Lower cap height.
    pub(crate) z_min: Real,
    /// Upper cap height.
    pub(crate) z_max: Real,
}

/// Unclipped ball for exact pairwise operations.
#[derive(Clone, Debug)]
pub(crate) struct CertifiedSphereProfile {
    /// Center in model space.
    pub(crate) center: Point3,
    /// Positive sphere radius.
    pub(crate) radius: Real,
}

/// Uncut finite cylinder for exact pairwise operations.
#[derive(Clone, Debug)]
pub(crate) struct CertifiedCylinderProfile {
    /// Reference point for axial parameters.
    pub(crate) origin: Point3,
    /// Unit vector along the cylinder.
    pub(crate) axis: Vector3,
    /// Radial distance to the wall.
    pub(crate) radius: Real,
    /// Lower axial parameter.
    pub(crate) v_min: Real,
    /// Upper axial parameter.
    pub(crate) v_max: Real,
}

impl CertifiedSphereProfile {
    /// Compare the farthest cap rim to the sphere radius using the larger
    /// axial separation and radial offset plus cylinder radius. Tangency
    /// fails strict containment. Propagate numeric and predicate failures.
    pub(crate) fn strictly_contains_cylinder(
        &self,
        cylinder: &CertifiedCylinderProfile,
    ) -> Result<bool, GeometryError> {
        let offset = &self.center - &cylinder.origin;
        let center_parameter = offset.dot(&cylinder.axis);
        let radial = offset - cylinder.axis.clone() * &center_parameter;
        let radial_distance = radial
            .norm_squared()
            .sqrt()
            .map_err(GeometryError::Numeric)?;
        let maximum_radial = radial_distance + &cylinder.radius;
        let lower_height = (&cylinder.v_min - &center_parameter).abs();
        let upper_height = (&cylinder.v_max - center_parameter).abs();
        let maximum_height = if decided_model_order(compare_reals(
            &lower_height,
            &upper_height,
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Greater
        {
            lower_height
        } else {
            upper_height
        };
        Ok(decided_model_order(compare_reals(
            &(&maximum_radial * &maximum_radial + &maximum_height * &maximum_height),
            &(&self.radius * &self.radius),
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Less)
    }
}

impl CertifiedCylinderProfile {
    /// Require positive clearance at the cylindrical wall and both caps.
    /// Tangency returns false and undecided comparisons propagate.
    pub(crate) fn strictly_contains_sphere(
        &self,
        sphere: &CertifiedSphereProfile,
    ) -> Result<bool, GeometryError> {
        let offset = &sphere.center - &self.origin;
        let center_parameter = offset.dot(&self.axis);
        let radial = offset - self.axis.clone() * &center_parameter;
        let radial_distance = radial
            .norm_squared()
            .sqrt()
            .map_err(GeometryError::Numeric)?;
        Ok(decided_model_order(compare_reals(
            &(&radial_distance + &sphere.radius),
            &self.radius,
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Less
            && decided_model_order(compare_reals(
                &self.v_min,
                &(&center_parameter - &sphere.radius),
                crate::STRICT_PREDICATES,
            ))? == std::cmp::Ordering::Less
            && decided_model_order(compare_reals(
                &(&center_parameter + &sphere.radius),
                &self.v_max,
                crate::STRICT_PREDICATES,
            ))? == std::cmp::Ordering::Less)
    }
}

/// Full angular frustum for pairwise operations.
#[derive(Clone, Debug)]
pub(crate) struct CertifiedConeFrustumProfile {
    /// Common apex of the cone generators.
    pub(crate) apex: Point3,
    /// Unit direction of increasing axial height.
    pub(crate) axis: Vector3,
    /// Angle of a generator from the axis.
    pub(crate) semi_angle: Real,
    /// Lower distance along a generator.
    pub(crate) v_min: Real,
    /// Upper distance along a generator.
    pub(crate) v_max: Real,
}

impl CertifiedRevolutionShell {
    /// Borrow the original material contour and all cavities in shell
    /// order. A single retained path requires the general region route.
    fn native_contours(
        &self,
    ) -> Option<(&Contour2, impl ExactSizeIterator<Item = &Contour2> + Clone)> {
        let outer = self.profile.native_contour()?;
        for hole in &self.voids {
            hole.native_contour()?;
        }
        let holes = self.voids.iter().map(|hole| {
            hole.native_contour()
                .expect("all voids checked on the same immutable shell")
        });
        Some((outer, holes))
    }

    /// Borrow polygonal boundaries without converting arcs or retained
    /// paths to chords. A single curved segment declines this route.
    pub(crate) fn native_polygons(
        &self,
    ) -> Option<(&Contour2, impl ExactSizeIterator<Item = &Contour2>)> {
        let (outer, holes) = self.native_contours()?;
        std::iter::once(outer)
            .chain(holes.clone())
            .all(|contour| {
                contour
                    .segments()
                    .iter()
                    .all(|segment| matches!(segment, Segment2::Line(_)))
            })
            .then_some((outer, holes))
    }

    /// Replay the certified material and cavity roles as one filled region.
    /// Preserve the planar reason for a refused contour copy. Check the
    /// path, role and fill tables before admitting a mixed profile.
    pub(crate) fn region(&self) -> Result<CurveRegion2, GeometryError> {
        use crate::reservation::{collect_geometry, geometry_vec};
        if let Some((outer, holes)) = self.native_contours() {
            let copy = |boundary: &Contour2| resolve_planar_classification(boundary.try_clone());
            return CurveRegion2::try_from_native_contours(
                geometry_vec([copy(outer)?])?,
                collect_geometry(holes.map(copy))?,
            )
            .map_err(GeometryError::from);
        }
        let paths = collect_geometry(
            std::iter::once(&self.profile)
                .chain(&self.voids)
                .map(CertifiedRevolutionBoundary::as_curve_path),
        )?;
        region_from_outer_and_holes(&paths)
    }
}

/// Unclipped ring torus for pairwise operations.
#[derive(Clone, Debug)]
pub(crate) struct CertifiedTorusProfile {
    /// Center of the generating circle’s orbit.
    pub(crate) center: Point3,
    /// Unit rotation axis.
    pub(crate) axis: Vector3,
    /// Distance from the axis to the tube centerline.
    pub(crate) major_radius: Real,
    /// Radius of the tube cross section.
    pub(crate) minor_radius: Real,
}

/// Wrap one failed replay step in the same report used for commit errors.
fn single_validation_error(error: BuildError) -> ValidationReport {
    ValidationReport {
        errors: vec![error],
    }
}

/// Clear the bounds and every planar contour after an edit. Fixed-slot
/// replacements reuse the table, including after chart transport. A split
/// that changes the face count must reserve its new table before any
/// descendant can be queried. Discard the staged split on refusal.
fn reset_model_caches(data: &mut ModelData) -> Result<(), GeometryError> {
    if data.face_contours.len() == data.faces.len() {
        data.face_contours.fill_with(OnceLock::new);
    } else {
        data.face_contours =
            crate::reservation::geometry_table((0..data.faces.len()).map(|_| OnceLock::new()))?;
    }
    data.bounds = OnceLock::new();
    Ok(())
}

/// Clear all reusable geometry and solid proofs before replaying edits
/// whose effects have no narrower validated dependency set. Derived
/// bounds and contour caches are reset separately.
fn invalidate_model_certificates(data: &mut ModelData) {
    for edge in &mut data.edges {
        edge.endpoint_certificate = false;
    }
    for edge_use in &mut data.edge_uses {
        edge_use.image_certificate = false;
    }
    for wire in &mut data.wires {
        wire.simplicity_certificate = false;
    }
    data.solid_certificates_valid.fill(false);
    data.certified_cylinders.fill(None);
    data.certified_spheres.fill(None);
    data.certified_sphere_pairs.fill(None);
    data.certified_cone_frustums.fill(None);
    data.certified_tori.fill(None);
    data.certified_revolutions.fill(None);
    data.certified_lofts.fill(None);
    data.certified_curve_sweeps.fill(None);
    data.certified_prisms.fill(None);
    data.certified_axial_shells.fill(None);
    data.certified_tensor_graphs.fill(None);
}

/// Drop retired loops and renumber surviving face references in order.
/// Return a map from old slots to surviving IDs for the edit to consume.
/// Reserve both arrays before taking the staged wires. Allocation failures
/// propagate as geometry errors. A bad ID or face reference can still leave
/// the staged copy incomplete, so discard it on failure. Replay rebuilds
/// reverse ownership.
fn compact_wire_arena(
    data: &mut ModelData,
    retired: &std::collections::HashSet<WireId>,
) -> Result<Vec<Option<WireId>>, TopologyEditError> {
    let mut remap = crate::reservation::reserved_geometry_buffer(data.wires.len())?;
    remap.resize(data.wires.len(), None);
    let mut compacted = crate::reservation::reserved_geometry_buffer(
        data.wires.len().saturating_sub(retired.len()),
    )?;
    for (index, wire) in std::mem::take(&mut data.wires).into_iter().enumerate() {
        let old =
            WireId::from_index(index).ok_or(BuildError::CapacityExceeded(EntityKind::Wire))?;
        if retired.contains(&old) {
            continue;
        }
        let new = WireId::from_index(compacted.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Wire))?;
        remap[index] = Some(new);
        compacted.push(wire);
    }
    let remap_wire = |wire: WireId| {
        remap
            .get(wire.index())
            .copied()
            .flatten()
            .ok_or(BuildError::InvalidReference {
                kind: EntityKind::Wire,
                index: wire.index(),
            })
    };
    for face in &mut data.faces {
        let FaceBoundary::Trimmed { outer, inner } = &mut face.boundary else {
            continue;
        };
        *outer = remap_wire(*outer)?;
        for wire in inner {
            *wire = remap_wire(*wire)?;
        }
    }
    data.wires = compacted;
    Ok(remap)
}

/// Exact parameter subsets along a transverse plane intersection.
struct FaceLineMaterial {
    /// Spans in the face interior or on its boundary.
    intervals: Vec<(Real, Real)>,
    /// Sorted boundary hits including isolated tangencies.
    contacts: Vec<Real>,
}

/// Incremental constructor for a canonical validated model.
///
/// Successful solid admission retains strict proofs for the lifetime of this
/// builder. Finalization reuses those proofs and derives any remaining
/// applicable families. Adding records cannot change an admitted boundary;
/// model edits invalidate affected proof state before replay. Failed admission
/// publishes neither a solid nor its proofs.
///
/// Retention is one record per admitted solid, released when the builder is
/// consumed or dropped. This is not a heap-byte, total-work or cancellation
/// budget, and there is no global cache or configurable eviction policy here.
#[derive(Debug, Default)]
pub struct ArenaModelBuilder {
    /// Staged endpoint records in vertex slot order.
    vertices: Vec<Vertex>,
    /// Shared spatial carriers before edge restriction.
    curves: Vec<Curve3>,
    /// Face-chart carriers referenced by directed uses.
    pcurves: Vec<Pcurve>,
    /// Parameterized supports available to faces.
    surfaces: Vec<Surface>,
    /// Spatial intervals with validated or inherited endpoint evidence.
    edges: Vec<Edge>,
    /// Directed occurrences awaiting or carrying image proofs.
    edge_uses: Vec<EdgeUse>,
    /// Closed cycles of uses, optionally carrying chart proofs.
    wires: Vec<Wire>,
    /// Whole or trimmed oriented supports.
    faces: Vec<Face>,
    /// Edge-connected face groups, including possible sheets.
    shells: Vec<Shell>,
    /// Admitted volume records in publication order.
    solids: Vec<Solid>,
    /// Distinct incident edges for each staged vertex.
    vertex_edges: Vec<Vec<EdgeId>>,
    /// All directed occurrences by edge, including opposite uses.
    edge_uses_by_edge: Vec<Vec<EdgeUseId>>,
    /// Owning loop per use, required at commit.
    edge_use_wire: Vec<Option<WireId>>,
    /// Owning face per wire, required at commit.
    wire_face: Vec<Option<FaceId>>,
    /// Owning shell per face, required at commit.
    face_shell: Vec<Option<ShellId>>,
    /// Owning solid per shell, left empty for a sheet.
    shell_solid: Vec<Option<SolidId>>,
    /// One partial or transferred proof record per admitted solid.
    solid_certificates: Vec<BuilderSolidCertificates>,
}
