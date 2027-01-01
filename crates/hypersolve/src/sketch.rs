//! Sketch-level semantic problem carriers above generic residual rows.
//!
//! This module is intentionally a modeling layer, not a second solver. It
//! retains typed handles, entities, high-level constraints, and source-row
//! provenance, then lowers them into the existing [`Problem`] residual format.
//! That split follows the exact geometric computation boundary: constructions
//! and proposal-friendly residuals may be convenient, but exact replay and
//! certificate reports decide trust. The handle/entity vocabulary is also shaped by the
//! public SolveSpaceLib surface, but no GPL implementation code is copied; see
//! SolveSpace's public `slvs.h` API and SolveSpace technology notes for the
//! behavioral reference.

use hyperreal::{Real, RealSign};

use crate::model::{Constraint, ConstraintKind, HandleCapacityError, Problem, VariableId};
use crate::sketch_arc_incidence::{
    ArcPointBranchPredicate, ArcPointIncidenceExprs, arc_point_incidence_exprs,
};
use crate::sketch_arc_length::{
    LineArcLengthExprs, LineArcSweepLengthExprs, line_arc_length_exprs, line_arc_sweep_length_exprs,
};
use crate::sketch_arc_tangent::{
    ArcArcTangentExprs, ArcCubicSecondOrderContactExprs, ArcTangentExprs, arc_arc_tangent_exprs,
    arc_cubic_second_order_contact_exprs, arc_tangent_exprs,
};
use crate::sketch_builders::{
    angle, distance, incidence, objective, orientation, ranges, symmetry, tangency,
};
use crate::sketch_circle_tangent::{CircleCircleTangentExprs, circle_circle_tangent_exprs};
use crate::sketch_cubic_tangent::{CubicPointTangentExprs, cubic_point_tangent_exprs};
use crate::sketch_oriented_angle::{OrientedAngleExprs, oriented_angle_exprs};
use crate::sketch_projection::{
    projected_direction_squared_length, projected_direction2, projected_distance_squared,
    projected_point_line_distance_squared_parts, quaternion_frame_axes_expr,
    unit_quaternion_residual,
};
use crate::sketch_workplane_symmetry::{WorkplaneSymmetryExprs, workplane_point_symmetry_exprs};
use crate::symbolic::{Expr, SymbolId};

/// Stable caller-facing handle for a sketch parameter.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct SketchParameterHandle(
    /// Index in the sketch’s retained scalar parameter list.
    pub u32,
);

/// Stable caller-facing handle for a sketch entity.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct SketchEntityHandle(
    /// Index in the sketch’s retained entity list. Resolve the referenced family before using its data.
    pub u32,
);

/// Stable caller-facing handle for a sketch constraint.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct SketchConstraintHandle(
    /// Index used to relate a retained constraint to its generated residual and diagnostic rows.
    pub u32,
);

/// Stable caller-facing handle for a sketch group.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct SketchGroupHandle(
    /// Caller-supplied group identifier shared by objects assigned to that group.
    pub u32,
);

/// Editor/API metadata retained across sketch lowering.
///
/// These fields are descriptive data and explicit proof inputs, not hidden
/// solver tolerances. Source units, displayed labels, and declared tolerances
/// may guide UI round-tripping or design-rule checks, but exact residual
/// replay remains the proof boundary, following the exact-geometric-computation model. The metadata mirrors the SolveSpace-style need to
/// round-trip reference dimensions, construction geometry, and comments
/// without turning every annotation into an equation.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SketchRoundTripMetadata {
    /// Source unit label such as `"mm"`, `"inch"`, or `"rad"`.
    pub source_unit: Option<String>,
    /// Declared exact source tolerance, retained as data rather than a hidden
    /// residual acceptance threshold.
    pub declared_tolerance: Option<Real>,
    /// UI/display label supplied by an editor or importer.
    pub display_label: Option<String>,
    /// Human-readable comment that should not generate residual rows.
    pub comment: Option<String>,
    /// Whether this object is normal geometry, construction-only geometry, a
    /// reference dimension, or a diagnostic/comment object.
    pub role: SketchRoundTripRole,
    /// Optional lossy proposal adapter label for diagnostics.
    pub lossy_adapter_label: Option<String>,
}

/// Round-trip role for sketch objects.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum SketchRoundTripRole {
    /// Ordinary solving geometry or constraint data.
    #[default]
    Normal,
    /// Construction geometry retained for editing but not necessarily exported
    /// as manufacturing geometry.
    Construction,
    /// Reference/display dimension that should not create proof obligations.
    ReferenceDimension,
    /// Diagnostic/comment-only object.
    DiagnosticOnly,
}

/// A retained scalar parameter before lowering to a solver variable.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchParameter {
    /// Stable source handle.
    pub handle: SketchParameterHandle,
    /// Optional group ownership for group-scoped solves.
    pub group: Option<SketchGroupHandle>,
    /// Human-readable source name.
    pub name: String,
    /// Initial exact value.
    pub value: Real,
    /// Whether proposal engines should treat this parameter as fixed.
    pub fixed: bool,
    /// Exact parameter-domain obligations checked before numerical iteration.
    pub domains: Vec<SketchParameterDomain>,
    /// Editor/API round-trip metadata.
    pub metadata: SketchRoundTripMetadata,
}

/// First-class exact domain obligation for a scalar sketch parameter.
///
/// Domains are preflight checks, not solver tolerances. They let callers reject
/// invalid retained sketch state before numerical iteration while keeping
/// the exact proof boundary explicit: each check must be certified exactly or
/// reported as unresolved.
#[derive(Clone, Debug, PartialEq)]
pub enum SketchParameterDomain {
    /// The parameter is intentionally locked to this exact value.
    Locked {
        /// Exact reference value compared with the retained parameter during preflight.
        value: Real,
    },
    /// The parameter must stay within optional exact closed bounds.
    Bounded {
        /// Inclusive lower bound.
        lower: Option<Real>,
        /// Inclusive upper bound.
        upper: Option<Real>,
    },
    /// The parameter must be greater than or equal to zero.
    Nonnegative,
    /// The parameter must be strictly greater than zero.
    Positive,
    /// The parameter must be nonzero.
    Nonzero,
    /// Angular parameter constrained to an exact closed interval.
    AngularRange {
        /// Inclusive lower angle bound.
        lower: Real,
        /// Inclusive upper angle bound.
        upper: Real,
    },
    /// Periodic parameter with a strictly positive exact period.
    Periodic {
        /// Exact period that must be positive.
        period: Real,
    },
}

/// First-class exact domain obligation for a retained sketch entity.
///
/// Entity domains are semantic preflight checks, not hidden solver tolerances.
/// They keep SolveSpace-style retained objects such as normals, radii, lines,
/// arcs, and tangent carriers honest before numerical proposal engines run.
/// Each obligation must be certified exactly or reported as unresolved,
/// following the exact-geometric-computation model.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SketchEntityDomain {
    /// A retained 2D or 3D normal/quaternion must have squared length one.
    UnitNormal,
    /// A retained distance, circle radius, or arc radius must be strictly
    /// positive.
    PositiveRadius,
    /// A retained 2D line segment must have nonzero exact length.
    NonzeroLengthLineSegment2,
    /// A retained 3D line segment must have nonzero exact length.
    NonzeroLengthLineSegment3,
    /// A retained 2D circular arc must have distinct start and end points.
    NondegenerateArc2,
    /// A retained 2D line segment used as a tangent carrier must have nonzero
    /// direction. This is deliberately separate from generic line length so
    /// future tangent reports can explain the source relation.
    NonzeroTangentLineSegment2,
}

/// Point entity in a two-dimensional workplane.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchPoint2 {
    /// X coordinate parameter.
    pub x: SketchParameterHandle,
    /// Y coordinate parameter.
    pub y: SketchParameterHandle,
}

/// Point entity in free three-dimensional space.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchPoint3 {
    /// X coordinate parameter.
    pub x: SketchParameterHandle,
    /// Y coordinate parameter.
    pub y: SketchParameterHandle,
    /// Z coordinate parameter.
    pub z: SketchParameterHandle,
}

/// Retained scalar distance parameter.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchDistance {
    /// Exact distance value parameter.
    pub value: SketchParameterHandle,
}

/// Retained two-dimensional normal/direction carrier.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchNormal2 {
    /// X component parameter.
    pub x: SketchParameterHandle,
    /// Y component parameter.
    pub y: SketchParameterHandle,
}

/// Retained three-dimensional normal/quaternion carrier.
///
/// SolveSpace represents normals with quaternion-like parameters and derives
/// frame directions from that retained object. Hyper keeps the components as
/// exact parameters and leaves unit-length/frame certification to explicit
/// residual or predicate reports, matching the exact construction/proof split.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchNormal3 {
    /// Scalar component.
    pub w: SketchParameterHandle,
    /// X component.
    pub x: SketchParameterHandle,
    /// Y component.
    pub y: SketchParameterHandle,
    /// Z component.
    pub z: SketchParameterHandle,
}

/// Retained 2D line segment carrier.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchLineSegment2 {
    /// Start point entity.
    pub start: SketchEntityHandle,
    /// End point entity.
    pub end: SketchEntityHandle,
}

/// Retained 3D line segment carrier.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchLineSegment3 {
    /// Start point entity.
    pub start: SketchEntityHandle,
    /// End point entity.
    pub end: SketchEntityHandle,
}

/// Retained 2D circle carrier.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchCircle2 {
    /// Center point entity.
    pub center: SketchEntityHandle,
    /// Distance entity whose scalar parameter supplies the radius.
    pub radius: SketchEntityHandle,
}

/// Planar center, endpoint and radius references. Endpoint contact constrains the selected end.
/// A relation that needs the arc sweep supplies its branch and endpoint obligations.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchArcOfCircle2 {
    /// Center point entity.
    pub center: SketchEntityHandle,
    /// Start point entity.
    pub start: SketchEntityHandle,
    /// End point entity.
    pub end: SketchEntityHandle,
    /// Distance entity whose scalar parameter supplies the radius.
    pub radius: SketchEntityHandle,
}

/// Four ordered planar control-point handles for a cubic Bézier polynomial.
/// Point and derivative constraints evaluate at the supplied parameter. Add
/// [a parameter range](SketchSolveProblem::add_parameter_range) from zero through one
/// when the required contact must lie on the finite Bézier span.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchCubic2 {
    /// First control point.
    pub p0: SketchEntityHandle,
    /// Second control point.
    pub p1: SketchEntityHandle,
    /// Third control point.
    pub p2: SketchEntityHandle,
    /// Fourth control point.
    pub p3: SketchEntityHandle,
}

/// Four ordered spatial control-point handles for a cubic Bézier polynomial.
/// Point and derivative constraints evaluate at the supplied parameter. Add
/// [a parameter range](SketchSolveProblem::add_parameter_range) from zero through one
/// when the required contact must lie on the finite Bézier span.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchCubic3 {
    /// First control point.
    pub p0: SketchEntityHandle,
    /// Second control point.
    pub p1: SketchEntityHandle,
    /// Third control point.
    pub p2: SketchEntityHandle,
    /// Fourth control point.
    pub p3: SketchEntityHandle,
}

/// Retained workplane carrier.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchWorkplane {
    /// 3D point supplying the origin for workplane lift and projection.
    pub origin: SketchEntityHandle,
    /// A 3D normal supplies the quaternion for frame construction. Its squared norm must be certified equal to one.
    pub normal: SketchEntityHandle,
}

/// Retained sketch entity families.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SketchEntityKind {
    /// SolveSpace-style `POINT_IN_2D`.
    Point2D(
        /// Parameters for two coordinates in a plane.
        SketchPoint2,
    ),
    /// SolveSpace-style `POINT_IN_3D`.
    Point3D(
        /// Parameters for three spatial coordinates.
        SketchPoint3,
    ),
    /// SolveSpace-style scalar `DISTANCE`.
    Distance(
        /// Handle of the scalar used by length and radius expressions.
        SketchDistance,
    ),
    /// SolveSpace-style `NORMAL_IN_2D`.
    Normal2D(
        /// Two direction components with an optional unit-normal obligation.
        SketchNormal2,
    ),
    /// SolveSpace-style `NORMAL_IN_3D`.
    Normal3D(
        /// Four quaternion components used to construct workplane axes.
        SketchNormal3,
    ),
    /// SolveSpace-style `LINE_SEGMENT`.
    LineSegment2(
        /// Ordered endpoints resolved as planar points by planar constraints.
        SketchLineSegment2,
    ),
    /// SolveSpace-style 3D `LINE_SEGMENT`.
    LineSegment3(
        /// Ordered spatial endpoints used by lengths and workplane projections.
        SketchLineSegment3,
    ),
    /// SolveSpace-style `CUBIC`.
    Cubic2(
        /// Four planar control points in Bézier parameter order.
        SketchCubic2,
    ),
    /// 3D cubic Bezier carrier retained for projected workplane replay.
    Cubic3(
        /// Four spatial control points retained for projection into a workplane.
        SketchCubic3,
    ),
    /// SolveSpace-style `CIRCLE`.
    Circle2(
        /// Center point and distance entity supplying the parent circle.
        SketchCircle2,
    ),
    /// SolveSpace-style `ARC_OF_CIRCLE`.
    ArcOfCircle2(
        /// Center, start, end and distance references; applicable constraints carry the sweep selection.
        SketchArcOfCircle2,
    ),
    /// SolveSpace-style `WORKPLANE`.
    Workplane(
        /// Origin and normal references resolved when the frame is requested.
        SketchWorkplane,
    ),
}

/// Endpoint selector for retained circular-arc constraints.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchArcEndpoint {
    /// Use the arc's retained start point.
    Start,
    /// Use the arc's retained end point.
    End,
}

/// Endpoint selector for retained line-segment constraints.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchLineEndpoint {
    /// Use the line's retained start point and orient the tangent toward the
    /// line's end point.
    Start,
    /// Use the line's retained end point and orient the tangent toward the
    /// line's start point.
    End,
}

/// Orientation branch for retained 2D tangent constraints.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchTangentOrientation {
    /// Choose the positive radial-vector cross tangent sign at a regular contact.
    CounterClockwise,
    /// Choose the negative radial-vector cross tangent sign at a regular contact.
    Clockwise,
}

/// Radius-vector branch for retained 2D arc-arc tangency.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchArcTangencyBranch {
    /// Select collinear radial vectors with a strictly positive dot product. Arcs on the
    /// same circle can satisfy this branch at a shared endpoint.
    SameRadiusDirection,
    /// Select collinear radial vectors with a strictly negative dot product.
    OppositeRadiusDirection,
}

/// Select the radius sum or difference for isolated contact between circles of positive radius.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchCircleTangencyBranch {
    /// The circles touch externally when
    /// `|center_b-center_a|^2 == (r_a+r_b)^2`.
    External,
    /// One circle touches the other internally when their centers are distinct and
    /// `|center_b-center_a|^2 == (r_a-r_b)^2`.
    Internal,
}

/// Select the traversal and length measured between two radii of a circle.
///
/// The minor angle lies in [0, π] and the major angle is its full-turn
/// complement. At antipodal endpoints all four lengths are π times the
/// radius. At coincident endpoints minor length is zero and major length is
/// one circumference. Construction preflight separately checks degeneracy.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchArcLengthSweep {
    /// Counterclockwise minor sweep from start radius to end radius.
    CounterClockwiseMinor,
    /// Clockwise minor sweep from start radius to end radius.
    ClockwiseMinor,
    /// Counterclockwise major sweep from start radius to end radius.
    CounterClockwiseMajor,
    /// Clockwise major sweep from start radius to end radius.
    ClockwiseMajor,
}

impl SketchArcLengthSweep {
    /// Return true when this branch uses the major sweep angle `2*pi-theta`.
    pub const fn is_major(self) -> bool {
        matches!(self, Self::CounterClockwiseMajor | Self::ClockwiseMajor)
    }

    /// Select the inclusive orientation test on the ordered start and end radii.
    /// A true result requires their determinant to be nonnegative. A false
    /// result requires it to be nonpositive. Either admits collinear radii.
    pub const fn requires_nonnegative_cross(self) -> bool {
        matches!(self, Self::CounterClockwiseMinor | Self::ClockwiseMajor)
    }
}

/// Explicit retained branch for point-on-circular-arc incidence.
///
/// Each selection includes its sector boundaries. At antipodal endpoints the
/// direction selects a semicircle. At coincident endpoints the minor selection
/// contains only that point, and the two complementary major halves together
/// cover the circle. Construction preflight separately flags coincident arc endpoints.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchArcPointSweep {
    /// Counterclockwise minor sweep from start radius to end radius.
    CounterClockwiseMinor,
    /// Clockwise minor sweep from start radius to end radius.
    ClockwiseMinor,
    /// Counterclockwise major sweep, using the half after the start radius.
    CounterClockwiseMajorAfterStart,
    /// Counterclockwise major sweep, using the half before the end radius.
    CounterClockwiseMajorBeforeEnd,
    /// Clockwise major sweep, using the half after the start radius.
    ClockwiseMajorAfterStart,
    /// Clockwise major sweep, using the half before the end radius.
    ClockwiseMajorBeforeEnd,
}

impl SketchArcPointSweep {
    /// Multiplier on the start-to-end radius determinant for the nonnegative sweep predicate.
    pub(crate) const fn arc_cross_sign(self) -> i8 {
        match self {
            Self::CounterClockwiseMinor
            | Self::ClockwiseMajorAfterStart
            | Self::ClockwiseMajorBeforeEnd => 1,
            Self::ClockwiseMinor
            | Self::CounterClockwiseMajorAfterStart
            | Self::CounterClockwiseMajorBeforeEnd => -1,
        }
    }

    /// Ordered signed sector tests. A minor sweep also bounds angular travel from the start.
    pub(crate) fn point_predicates(self) -> Vec<(ArcPointBranchPredicate, i8)> {
        match self {
            Self::CounterClockwiseMinor => vec![
                (ArcPointBranchPredicate::StartToPoint, 1),
                (ArcPointBranchPredicate::PointToEnd, 1),
                (ArcPointBranchPredicate::MinorAngleBound, 1),
            ],
            Self::ClockwiseMinor => vec![
                (ArcPointBranchPredicate::StartToPoint, -1),
                (ArcPointBranchPredicate::PointToEnd, -1),
                (ArcPointBranchPredicate::MinorAngleBound, 1),
            ],
            Self::CounterClockwiseMajorAfterStart => {
                vec![(ArcPointBranchPredicate::StartToPoint, 1)]
            }
            Self::CounterClockwiseMajorBeforeEnd => {
                vec![(ArcPointBranchPredicate::PointToEnd, 1)]
            }
            Self::ClockwiseMajorAfterStart => {
                vec![(ArcPointBranchPredicate::StartToPoint, -1)]
            }
            Self::ClockwiseMajorBeforeEnd => {
                vec![(ArcPointBranchPredicate::PointToEnd, -1)]
            }
        }
    }
}

/// A retained source entity.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchEntity {
    /// Stable source handle.
    pub handle: SketchEntityHandle,
    /// Optional group ownership.
    pub group: Option<SketchGroupHandle>,
    /// Human-readable source name.
    pub name: String,
    /// Entity payload.
    pub kind: SketchEntityKind,
    /// Exact entity-domain obligations checked before numerical iteration.
    pub domains: Vec<SketchEntityDomain>,
    /// Editor/API round-trip metadata.
    pub metadata: SketchRoundTripMetadata,
}

/// Retained high-level sketch constraint families.
#[derive(Clone, Debug, PartialEq)]
pub enum SketchConstraintKind {
    /// Equate corresponding coordinates of two retained points. Both points must have the same
    /// dimension, either two or three. Lowering records a separate equality for each coordinate.
    PointsCoincident {
        /// First point entity.
        a: SketchEntityHandle,
        /// Second point entity.
        b: SketchEntityHandle,
    },
    /// Equate squared point separation to the squared scalar of a distance entity. Points must have
    /// the same dimension. A signed distance and its negation produce the same polynomial. A
    /// required sign needs its own domain obligation.
    PointPointDistance {
        /// First point entity.
        a: SketchEntityHandle,
        /// Second point entity.
        b: SketchEntityHandle,
        /// Distance entity.
        distance: SketchEntityHandle,
    },
    /// Bound the separation of two points of equal dimension. Lowering requires structurally known
    /// nonnegative bounds and, when both are present, a nonnegative upper-minus-lower difference.
    /// It then compares squared distances inclusively. With both bounds omitted, valid point
    /// references produce a reference-only row.
    PointPointDistanceRange {
        /// First point entity.
        a: SketchEntityHandle,
        /// Second point entity.
        b: SketchEntityHandle,
        /// Optional exact lower distance bound.
        lower: Option<Real>,
        /// Optional exact upper distance bound.
        upper: Option<Real>,
    },
    /// Bound the length of the point-pair displacement projected onto the two workplane axes. A
    /// present bound requires a unit-quaternion row and an inclusive squared-distance inequality.
    /// Lowering checks bound signs and order before squaring. With neither bound present, it
    /// validates the workplane and points and emits no equation.
    ProjectedPointPointDistanceRange {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First 3D point entity.
        a: SketchEntityHandle,
        /// Second 3D point entity.
        b: SketchEntityHandle,
        /// Optional exact lower projected distance bound.
        lower: Option<Real>,
        /// Optional exact upper projected distance bound.
        upper: Option<Real>,
    },
    /// Equate the squared length of the spatial point-pair displacement projected into the
    /// workplane to the squared distance scalar. Lowering emits the workplane unit-quaternion
    /// equality first. The displacement along the workplane normal is unrestricted.
    ProjectedPointPointDistance {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First 3D point entity.
        a: SketchEntityHandle,
        /// Second 3D point entity.
        b: SketchEntityHandle,
        /// Distance entity.
        distance: SketchEntityHandle,
    },
    /// Equate the squared workplane projection of a spatial point-pair displacement to the squared
    /// radius of a retained planar circle or arc. Lowering also emits the workplane unit-quaternion
    /// equality. Radius sign and arc selection require separate evidence.
    ProjectedPointRadiusEquality3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First 3D point of the projected distance.
        a: SketchEntityHandle,
        /// Second 3D point of the projected distance.
        b: SketchEntityHandle,
        /// Retained 2D circle or circular-arc entity supplying the radius.
        curve: SketchEntityHandle,
    },
    /// Compare the squared distance to a projected supporting line with the squared radius of a
    /// planar circle or arc. Replay checks the workplane unit equation and the squared supporting
    /// direction's strict positivity. The squared equation uses the magnitude of the radius parameter.
    ProjectedPointLineRadiusEquality3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D point entity whose projected distance to the line is compared.
        point: SketchEntityHandle,
        /// 3D line segment entity projected into the workplane.
        line: SketchEntityHandle,
        /// Retained 2D circle or circular-arc entity supplying the radius.
        curve: SketchEntityHandle,
    },
    /// Compare the squared lengths of two spatial point-pair displacements after projecting both
    /// into the same workplane. Lowering emits a unit-frame equality followed by the difference of
    /// squared lengths.
    ProjectedEqualPointPointDistances3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First point of the first projected distance.
        a: SketchEntityHandle,
        /// Second point of the first projected distance.
        b: SketchEntityHandle,
        /// First point of the second projected distance.
        c: SketchEntityHandle,
        /// Second point of the second projected distance.
        d: SketchEntityHandle,
    },
    /// Require a spatial point’s workplane projection to lie on a planar circle.
    ///
    /// Replay checks the unit frame, squared distance in U/V coordinates and nonnegative
    /// source radius. Height above the workplane is unrestricted. At zero radius the projected
    /// point must coincide with the center, and the circle is degenerate in preflight.
    ProjectedPointOnCircle3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D point entity projected into the workplane.
        point: SketchEntityHandle,
        /// Retained 2D circle entity in workplane coordinates.
        circle: SketchEntityHandle,
    },
    /// Equate the two workplane coordinates of the projected spatial point with the center
    /// coordinates of a planar circle or arc. Lowering emits the unit-frame equality and both
    /// coordinate equalities. The radius and arc endpoints do not enter these rows.
    ProjectedPointConcentric3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D point entity projected into the workplane as the center.
        point: SketchEntityHandle,
        /// Retained 2D circle or circular-arc entity in workplane coordinates.
        curve: SketchEntityHandle,
    },
    /// Test tangency between the projected supporting line and the planar circle in a unit
    /// workplane. The polynomial equates the squared cross product of the center offset and
    /// projected direction to the squared radius times the squared projected direction.
    /// Replay requires a nonzero projected direction and a strictly positive radius.
    /// Contact can occur anywhere on the projected supporting line.
    ProjectedLineCircleTangent3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D line segment entity projected into the workplane.
        line: SketchEntityHandle,
        /// Retained 2D circle entity in workplane coordinates.
        circle: SketchEntityHandle,
    },
    /// Select external or internal contact for two planar circles. The squared center separation
    /// must equal the squared sum or squared difference of radii, respectively. For a single
    /// contact, replay requires two positive radii and, on the internal branch, distinct centers.
    CircleCircleTangent2 {
        /// First retained 2D circle.
        first: SketchEntityHandle,
        /// Second retained 2D circle.
        second: SketchEntityHandle,
        /// Internal or external tangency branch.
        branch: SketchCircleTangencyBranch,
    },
    /// Project the spatial point relative to the workplane origin. In addition to the unit-frame
    /// equality, lowering checks the start, end and projected point against the same squared
    /// radius. Signed cross-product inequalities select the requested sweep and, for a major arc,
    /// its specified half. The same positive-radius and minor-angle checks as
    /// [`Self::PointOnArc2`] apply in the plane.
    ProjectedPointOnArc3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D point entity projected into the workplane.
        point: SketchEntityHandle,
        /// Retained 2D circular arc entity in workplane coordinates.
        arc: SketchEntityHandle,
        /// Explicit arc and point-sector branch.
        sweep: SketchArcPointSweep,
    },
    /// Require a point on the infinite supporting line of a planar segment. The offset from the
    /// start has zero determinant with the direction, whose squared length must be positive.
    PointOnLine2 {
        /// 2D point entity.
        point: SketchEntityHandle,
        /// 2D line segment entity used as the support line.
        line: SketchEntityHandle,
    },
    /// Require the projected point to lie on the infinite line through the projected endpoints.
    /// Replay checks the unit frame, zero UV determinant and positive squared UV direction
    /// length. Spatial displacements normal to the plane do not contribute.
    ProjectedPointOnLine3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D point entity projected into the workplane.
        point: SketchEntityHandle,
        /// 3D line segment entity whose projection supplies the support line.
        line: SketchEntityHandle,
    },
    /// Constrain the unsigned distance between a projected point and a projected infinite line.
    /// Alongside the unit-frame and squared-distance equalities, replay requires a nonzero projected
    /// supporting direction and a nonnegative target scalar. Coordinates normal to the plane may vary.
    ProjectedPointLineDistance {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D point entity.
        point: SketchEntityHandle,
        /// 3D line segment entity.
        line: SketchEntityHandle,
        /// Distance entity.
        distance: SketchEntityHandle,
    },
    /// Bound distance to the projected infinite support in a unit workplane. Each supplied bound
    /// gives an inclusive squared-distance inequality. Replay requires positive projected support
    /// length squared whenever either bound is present. Omitting both bounds validates the
    /// references and emits a reference-only row.
    ProjectedPointLineDistanceRange {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D point entity.
        point: SketchEntityHandle,
        /// 3D line segment entity.
        line: SketchEntityHandle,
        /// Optional exact lower projected point-line distance bound.
        lower: Option<Real>,
        /// Optional exact upper projected point-line distance bound.
        upper: Option<Real>,
    },
    /// Equate a projected point-pair distance to a projected supporting-line distance. Replay
    /// checks the unit frame, the cross-multiplied squared equality and positive squared length
    /// of the supporting direction. The projected point pair may coincide.
    ProjectedEqualPointDistancePointLineDistance3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First 3D point of the point-pair distance.
        a: SketchEntityHandle,
        /// Second 3D point of the point-pair distance.
        b: SketchEntityHandle,
        /// 3D point used for the projected point-line distance.
        point: SketchEntityHandle,
        /// 3D line used as the projected distance carrier.
        line: SketchEntityHandle,
    },
    /// Equate two distances measured from projected points to projected infinite lines. Replay
    /// checks the unit frame and the cross-multiplied squared equality, then requires each
    /// supporting direction's squared length to be strictly positive in the plane.
    ProjectedEqualPointLineDistances3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First 3D point entity.
        a_point: SketchEntityHandle,
        /// First 3D line segment entity.
        a_line: SketchEntityHandle,
        /// Second 3D point entity.
        b_point: SketchEntityHandle,
        /// Second 3D line segment entity.
        b_line: SketchEntityHandle,
    },
    /// Equate the squared lengths of two line-segment directions after projection into the same
    /// unit workplane. Their spatial lengths and normal components can differ.
    ProjectedEqualLengthLines3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First 3D line segment.
        a: SketchEntityHandle,
        /// Second 3D line segment.
        b: SketchEntityHandle,
    },
    /// Equate the squared length of a projected spatial segment to the squared radius supplied by a
    /// planar circle or arc. A unit-frame equality accompanies the metric row. A required radius
    /// sign is a separate obligation.
    ProjectedLineRadiusEquality3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D line segment whose projected length is compared.
        line: SketchEntityHandle,
        /// Retained 2D circle or circular-arc entity supplying the radius.
        curve: SketchEntityHandle,
    },
    /// Bound the length of a spatial segment after workplane projection. A present nonnegative
    /// bound produces an inclusive squared-length inequality together with the shared unit-frame
    /// guard. With no bounds, lowering validates the workplane, segment and endpoints and emits no
    /// equation.
    ProjectedLineLengthRange3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D line segment whose projected length is bounded.
        line: SketchEntityHandle,
        /// Optional exact lower projected length bound.
        lower: Option<Real>,
        /// Optional exact upper projected length bound.
        upper: Option<Real>,
    },
    /// Constrain the ratio of two segment lengths measured in a common unit workplane frame.
    /// Lowering requires a structurally nonnegative scalar numerator and a structurally positive
    /// scalar denominator. Replay tests the cross-multiplied squared lengths and requires the
    /// denominator length squared to be strictly positive. A zero numerator permits a zero first
    /// length.
    ProjectedLengthRatioLines3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First 3D line segment.
        a: SketchEntityHandle,
        /// Second 3D line segment.
        b: SketchEntityHandle,
        /// Exact nonnegative ratio numerator.
        numerator: Real,
        /// Exact strictly positive ratio denominator.
        denominator: Real,
    },
    /// Constrain the ratio of two projected point-pair distances using the workplane unit
    /// equation. Lowering requires a structurally nonnegative scalar numerator and a structurally
    /// positive scalar denominator. Replay tests the cross-multiplied squared lengths and
    /// requires the denominator length squared to be strictly positive. A zero numerator permits
    /// a zero first length.
    ProjectedPointDistanceRatio3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First endpoint of the numerator-side point-pair distance.
        a: SketchEntityHandle,
        /// Second endpoint of the numerator-side point-pair distance.
        b: SketchEntityHandle,
        /// First endpoint of the denominator-side point-pair distance.
        c: SketchEntityHandle,
        /// Second endpoint of the denominator-side point-pair distance.
        d: SketchEntityHandle,
        /// Exact nonnegative ratio numerator.
        numerator: Real,
        /// Exact strictly positive ratio denominator.
        denominator: Real,
    },
    /// Constrain the ordered difference of two spatial segment lengths measured along the axes of
    /// a unit workplane. For squared lengths `L` and `S` and distance parameter `d`, replay
    /// requires `(L + S - d²)² = 4LS`, `L - S - d² >= 0` and `d >= 0`. Together these select
    /// `sqrt(L) = sqrt(S) + d`, including equality at zero difference.
    ProjectedLengthDifferenceLines3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// Line expected to have the longer projected length.
        longer: SketchEntityHandle,
        /// Line expected to have the shorter projected length.
        shorter: SketchEntityHandle,
        /// Distance entity for the exact projected length difference.
        difference: SketchEntityHandle,
    },
    /// Constrain the ordered difference of two point-pair distances projected into the same unit
    /// workplane. The squared distances and distance parameter satisfy the same equality and
    /// both sign conditions as [`SketchConstraintKind::ProjectedLengthDifferenceLines3`].
    ProjectedPointDistanceDifference3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First endpoint of the longer projected point-pair distance.
        longer_a: SketchEntityHandle,
        /// Second endpoint of the longer projected point-pair distance.
        longer_b: SketchEntityHandle,
        /// First endpoint of the shorter projected point-pair distance.
        shorter_a: SketchEntityHandle,
        /// Second endpoint of the shorter projected point-pair distance.
        shorter_b: SketchEntityHandle,
        /// Distance entity for the exact projected distance difference.
        difference: SketchEntityHandle,
    },
    /// Compare a projected segment length with the distance from a projected point to an infinite
    /// supporting line. Replay checks the unit frame, the cross-multiplied squared equality
    /// and strict positivity of the squared supporting direction. The compared segment can
    /// project to a point when the projected query lies on the supporting line.
    ProjectedEqualLengthPointLineDistance3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D line whose projected length is compared.
        length_line: SketchEntityHandle,
        /// 3D point used for the projected point-line distance.
        point: SketchEntityHandle,
        /// 3D line used as the projected distance carrier.
        distance_line: SketchEntityHandle,
    },
    /// Equate the squared end-to-end displacements of two planar segments. Segment degeneracy is
    /// checked separately in construction preflight.
    EqualLengthLines2 {
        /// First line entity.
        a: SketchEntityHandle,
        /// Second line entity.
        b: SketchEntityHandle,
    },
    /// Constrain the first planar segment length divided by the second. Lowering requires a
    /// structurally nonnegative scalar numerator and a structurally positive scalar denominator.
    /// Replay tests the cross-multiplied squared lengths and requires the denominator length
    /// squared to be strictly positive. A zero numerator permits a zero first length.
    LengthRatioLines2 {
        /// First line entity.
        a: SketchEntityHandle,
        /// Second line entity.
        b: SketchEntityHandle,
        /// Exact nonnegative ratio numerator.
        numerator: Real,
        /// Exact strictly positive ratio denominator.
        denominator: Real,
    },
    /// Constrain the ordered difference of two planar segment lengths. For squared lengths `L`
    /// and `S` and distance parameter `d`, replay requires `(L + S - d²)² = 4LS`, `L - S - d² >=
    /// 0` and `d >= 0`. Together these select `sqrt(L) = sqrt(S) + d`, including equality at zero
    /// difference.
    LengthDifferenceLines2 {
        /// Line expected to be longer.
        longer: SketchEntityHandle,
        /// Line expected to be shorter.
        shorter: SketchEntityHandle,
        /// Distance entity for the exact length difference.
        difference: SketchEntityHandle,
    },
    /// Equate a planar segment length to the minor arc length. For valid endpoint radius vectors,
    /// the principal unsigned angle lies in `[0, π]`. Replay checks both endpoint radii and
    /// compares the squared segment length with the squared radius times the squared angle. The
    /// angle uses a symbolic inverse cosine. Replay also requires a strictly positive unsquared radius.
    EqualLineArcLength2 {
        /// Line whose length is compared.
        line: SketchEntityHandle,
        /// Circular arc whose minor endpoint sweep length is compared.
        arc: SketchEntityHandle,
    },
    /// Compare a planar segment length with the chosen circular sweep. In addition to endpoint
    /// incidence, replay checks the signed endpoint determinant for the requested direction. A
    /// major sweep uses `2π − θ` and a minor sweep uses the principal unsigned angle `θ`. The
    /// determinant test includes zero at parallel and antiparallel endpoint radii. The original radius must be positive.
    EqualLineArcSweepLength2 {
        /// Line whose length is compared.
        line: SketchEntityHandle,
        /// Circular arc whose retained sweep length is compared.
        arc: SketchEntityHandle,
        /// Explicit sweep branch.
        sweep: SketchArcLengthSweep,
    },
    /// Compare the projected displacement of a spatial segment with a circular sweep already
    /// expressed in the plane. Replay adds the workplane unit equation to the endpoint incidence,
    /// selected orientation and symbolic length conditions of
    /// [`SketchConstraintKind::EqualLineArcSweepLength2`].
    ProjectedEqualLineArcSweepLength3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D line whose projected length is compared.
        line: SketchEntityHandle,
        /// Circular arc whose retained sweep length is compared.
        arc: SketchEntityHandle,
        /// Explicit sweep branch.
        sweep: SketchArcLengthSweep,
    },
    /// Constrain the unsigned distance from a planar point to the infinite line through two endpoints.
    /// For query displacement `q` from the start, direction `v` and target `d`, replay checks
    /// `cross(q,v)² = d² |v|²`, `|v|² > 0` and `d >= 0`. A query on the extension has zero
    /// distance. The two signed residuals in the retained forms are for proposals.
    PointLineDistance2 {
        /// Point entity.
        point: SketchEntityHandle,
        /// 2D line entity.
        line: SketchEntityHandle,
        /// Distance entity.
        distance: SketchEntityHandle,
    },
    /// Equate a planar segment length with the unsigned distance to an infinite supporting line.
    /// Replay cross-multiplies their squared lengths and requires the squared direction of the
    /// supporting line to be positive. A zero compared length satisfies the metric precisely
    /// when the query lies on that regular support. The retained forms expose the equality
    /// followed by the strict supporting-length guard.
    EqualLengthPointLineDistance2 {
        /// Line whose length is compared.
        length_line: SketchEntityHandle,
        /// Point used by the point-line distance.
        point: SketchEntityHandle,
        /// Line used by the point-line distance.
        distance_line: SketchEntityHandle,
    },
    /// Equate the unsigned distances of two planar queries to their respective infinite lines.
    /// Replay cross-multiplies the squared determinants and direction lengths and checks strict
    /// positivity of each supporting direction's squared length at the candidate. The retained
    /// forms expose the equality followed by the two strict guards in operand order.
    EqualPointLineDistances2 {
        /// First point entity.
        a_point: SketchEntityHandle,
        /// First line entity.
        a_line: SketchEntityHandle,
        /// Second point entity.
        b_point: SketchEntityHandle,
        /// Second line entity.
        b_line: SketchEntityHandle,
    },
    /// Equate the retained radius scalars of two planar circles or circular arcs. Replay subtracts
    /// one scalar from the other. Positive-radius domains and endpoint incidence are separate
    /// obligations.
    EqualRadius2 {
        /// First circle or circular-arc entity.
        a: SketchEntityHandle,
        /// Second circle or circular-arc entity.
        b: SketchEntityHandle,
    },
    /// Require two planar circles or circular arcs to have equal centers. Replay compares the x and
    /// y coordinates independently. Radii, endpoint selections and sweep are unrestricted by these rows.
    Concentric2 {
        /// First circle or circular-arc entity.
        a: SketchEntityHandle,
        /// Second circle or circular-arc entity.
        b: SketchEntityHandle,
    },
    /// Require equal y coordinates for the two endpoints of a planar segment. Construction preflight
    /// checks segment degeneracy separately.
    Horizontal {
        /// Line entity.
        line: SketchEntityHandle,
    },
    /// Require equal x coordinates for the two endpoints of a planar segment. Construction preflight
    /// checks segment degeneracy separately.
    Vertical {
        /// Line entity.
        line: SketchEntityHandle,
    },
    /// Parallel planar lines have zero direction cross product. Each candidate must also
    /// prove that both segment directions have positive squared length.
    ParallelLines2 {
        /// First line entity.
        a: SketchEntityHandle,
        /// Second line entity.
        b: SketchEntityHandle,
    },
    /// Perpendicular planar lines have zero direction dot product. Each candidate must also
    /// prove that both segment directions have positive squared length.
    PerpendicularLines2 {
        /// First line entity.
        a: SketchEntityHandle,
        /// Second line entity.
        b: SketchEntityHandle,
    },
    /// Equally oriented planar lines have zero direction cross product and strictly positive
    /// dot product. Either collapsed segment fails the orientation test.
    SameDirectionLines2 {
        /// First line entity.
        a: SketchEntityHandle,
        /// Second line entity.
        b: SketchEntityHandle,
    },
    /// Compare two oriented tangent carriers by zero cross product and strictly positive dot
    /// product. Endpoint coincidence requires a separate constraint.
    TangentSameDirectionLines2 {
        /// Candidate tangent-carrier line entity.
        candidate: SketchEntityHandle,
        /// Target tangent-carrier line entity.
        target: SketchEntityHandle,
    },
    /// Constrain the selected endpoints to coincide on the circle of the given positive radius.
    /// The direction from the selected line endpoint toward its opposite endpoint must be perpendicular
    /// to the radial vector and strictly on the requested clockwise or counterclockwise branch.
    ArcLineTangent2 {
        /// Circular arc entity.
        arc: SketchEntityHandle,
        /// Endpoint of the arc where tangency is enforced.
        arc_endpoint: SketchArcEndpoint,
        /// Line segment entity.
        line: SketchEntityHandle,
        /// Endpoint of the line that must coincide with the arc endpoint.
        line_endpoint: SketchLineEndpoint,
        /// Signed orientation branch for the outgoing line tangent.
        orientation: SketchTangentOrientation,
    },
    /// Project the selected spatial endpoint and its direction toward the opposite endpoint into
    /// a unit workplane. Apply the planar arc-line contact tests in that frame. A segment normal
    /// to the workplane has no projected tangent.
    ProjectedArcLineTangent3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// Circular arc entity in workplane coordinates.
        arc: SketchEntityHandle,
        /// Endpoint of the arc where tangency is enforced.
        arc_endpoint: SketchArcEndpoint,
        /// 3D line segment entity projected into the workplane.
        line: SketchEntityHandle,
        /// Endpoint of the 3D line that must project to the arc endpoint.
        line_endpoint: SketchLineEndpoint,
        /// Signed orientation branch for the projected outgoing line tangent.
        orientation: SketchTangentOrientation,
    },
    /// In a unit workplane, compare the projected cubic point and derivative at the supplied parameter
    /// with the selected planar arc endpoint. Require a positive radius and a strictly oriented
    /// perpendicular derivative. A derivative normal to the plane fails.
    ProjectedArcCubicCurveTangent3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// Circular arc entity in workplane coordinates.
        arc: SketchEntityHandle,
        /// Endpoint of the arc where tangency is enforced.
        arc_endpoint: SketchArcEndpoint,
        /// Retained 3D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Parameter for polynomial evaluation. To restrict contact to the Bézier span, add
        /// a candidate range constraint on this parameter from zero through one.
        parameter: SketchParameterHandle,
        /// Signed orientation branch for the projected outgoing cubic tangent.
        orientation: SketchTangentOrientation,
    },
    /// Require regular oriented contact between the projected cubic and the selected positive-radius
    /// arc. For projected position B and planar circle center C, the additional equation is
    /// `B′·B′ + (B − C)·B″ = 0` at the retained parameter.
    ProjectedArcCubicCurveSecondOrderContact3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// Circular arc entity in workplane coordinates.
        arc: SketchEntityHandle,
        /// Endpoint of the arc where contact is enforced.
        arc_endpoint: SketchArcEndpoint,
        /// Retained 3D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Parameter for polynomial evaluation. To restrict contact to the Bézier span, add
        /// a candidate range constraint on this parameter from zero through one.
        parameter: SketchParameterHandle,
        /// Signed orientation branch for the projected outgoing cubic tangent.
        orientation: SketchTangentOrientation,
    },
    /// Require both positive-radius arcs to share their selected endpoint and have collinear radial
    /// vectors there. The branch selects a strictly positive or strictly negative radial dot product.
    /// Each endpoint is selected independently. Only those points enter the contact equations.
    ArcArcTangent2 {
        /// First circular arc entity.
        first: SketchEntityHandle,
        /// Endpoint of the first arc where tangency is enforced.
        first_endpoint: SketchArcEndpoint,
        /// Second circular arc entity.
        second: SketchEntityHandle,
        /// Endpoint of the second arc where tangency is enforced.
        second_endpoint: SketchArcEndpoint,
        /// Same/opposite radius-vector branch.
        branch: SketchArcTangencyBranch,
    },
    /// At the supplied parameter require the cubic point to coincide with the selected arc endpoint
    /// on a circle of positive radius. The derivative must be perpendicular to the radial vector
    /// with the strictly signed cross product chosen by the orientation.
    ArcCubicTangent2 {
        /// Circular arc entity.
        arc: SketchEntityHandle,
        /// Endpoint of the arc where tangency is enforced.
        arc_endpoint: SketchArcEndpoint,
        /// Retained 2D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Parameter for polynomial evaluation. To restrict contact to the Bézier span, add
        /// a candidate range constraint on this parameter from zero through one.
        parameter: SketchParameterHandle,
        /// Signed orientation branch for the outgoing cubic tangent.
        orientation: SketchTangentOrientation,
    },
    /// Require oriented arc-cubic tangency at the supplied parameter and a zero second derivative
    /// of squared circle incidence. The row uses half that derivative at the supplied
    /// polynomial parameter. Positive radius and strict orientation enforce regular contact.
    /// Constrain the parameter separately when contact must lie on the finite Bézier span.
    ArcCubicSecondOrderContact2 {
        /// Circular arc entity.
        arc: SketchEntityHandle,
        /// Endpoint of the arc where contact is enforced.
        arc_endpoint: SketchArcEndpoint,
        /// Retained 2D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Parameter for polynomial evaluation. To restrict contact to the Bézier span, add
        /// a candidate range constraint on this parameter from zero through one.
        parameter: SketchParameterHandle,
        /// Signed orientation branch for the outgoing cubic tangent.
        orientation: SketchTangentOrientation,
    },
    /// Constrain the selected line endpoint to the cubic point at the retained parameter.
    ///
    /// The line direction points from that endpoint toward the other endpoint. Replay
    /// requires zero cross product and strictly positive dot product with the Bernstein
    /// derivative. Use a parameter range constraint to restrict evaluation to the segment.
    CubicLineTangent2 {
        /// Retained 2D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Polynomial evaluation parameter. Add a range constraint from zero through one
        /// to require contact on the finite Bézier span.
        parameter: SketchParameterHandle,
        /// Line segment entity whose selected endpoint lies on the cubic.
        line: SketchEntityHandle,
        /// Endpoint of the line used for incidence and outgoing tangent.
        line_endpoint: SketchLineEndpoint,
    },
    /// Constrain a projected line endpoint and outgoing direction against a planar cubic.
    ///
    /// Replay checks the unit workplane frame and endpoint incidence in its U/V coordinates.
    /// The projected line direction and the planar derivative must have zero cross product
    /// and strictly positive dot product. A line normal to the plane fails this branch.
    ProjectedCubicLineTangent3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// Retained 2D cubic Bezier entity in workplane coordinates.
        cubic: SketchEntityHandle,
        /// Polynomial evaluation parameter. Add a range constraint from zero through one
        /// to require contact on the finite Bézier span.
        parameter: SketchParameterHandle,
        /// 3D line segment whose selected endpoint projects onto the cubic.
        line: SketchEntityHandle,
        /// Endpoint of the 3D line used for incidence and outgoing tangent.
        line_endpoint: SketchLineEndpoint,
    },
    /// Constrain a spatial cubic and a selected line endpoint in workplane coordinates.
    ///
    /// Replay checks the unit frame and projects the cubic controls and outgoing line into U/V.
    /// The endpoint must coincide with the projected cubic point. The projected derivative
    /// and line direction must have zero cross product and strictly positive dot product.
    ProjectedCubicCurveLineTangent3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// Retained 3D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Polynomial evaluation parameter. Add a range constraint from zero through one
        /// to require contact on the finite Bézier span.
        parameter: SketchParameterHandle,
        /// 3D line segment whose selected endpoint projects onto the cubic.
        line: SketchEntityHandle,
        /// Endpoint of the 3D line used for incidence and outgoing tangent.
        line_endpoint: SketchLineEndpoint,
    },
    /// Require oriented G1 contact between two projected spatial cubics.
    ///
    /// Replay checks the unit frame and compares positions and derivatives at the retained
    /// parameters in workplane coordinates. Positions must coincide. Zero cross product and
    /// strictly positive dot product certify collinear, nonzero, equally oriented velocities.
    /// Each parameter evaluates its cubic polynomial even outside the finite span.
    /// To require contact on both spans, add a [range](SketchSolveProblem::add_parameter_range)
    /// from zero through one for each parameter.
    ProjectedCubicCurveCubicCurveTangent3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First retained 3D cubic Bezier entity.
        first: SketchEntityHandle,
        /// Independent evaluation parameter for the first projected cubic.
        first_parameter: SketchParameterHandle,
        /// Second retained 3D cubic Bezier entity.
        second: SketchEntityHandle,
        /// Independent evaluation parameter for the second projected cubic.
        second_parameter: SketchParameterHandle,
    },
    /// Require parametric C2 contact between two projected spatial cubics.
    ///
    /// Replay checks the unit frame and equates the two U/V positions, velocities and
    /// accelerations at the retained parameters. Matching stationary jets satisfy these rows.
    ProjectedCubicCurveCubicCurveC2Continuity3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First retained 3D cubic Bezier entity.
        first: SketchEntityHandle,
        /// Parameter on the first cubic.
        first_parameter: SketchParameterHandle,
        /// Second retained 3D cubic Bezier entity.
        second: SketchEntityHandle,
        /// Parameter on the second cubic.
        second_parameter: SketchParameterHandle,
    },
    /// Require regular oriented G2 contact between two projected spatial cubics.
    ///
    /// Replay checks the unit frame and applies the planar signed-curvature equations of
    /// [`SketchConstraintKind::CubicCubicG2Continuity2`] to the projected jets. Each
    /// projected velocity must be nonzero, even when the spatial velocity is normal to the plane.
    ProjectedCubicCurveCubicCurveG2Continuity3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First retained 3D cubic Bezier entity.
        first: SketchEntityHandle,
        /// Parameter on the first cubic.
        first_parameter: SketchParameterHandle,
        /// Second retained 3D cubic Bezier entity.
        second: SketchEntityHandle,
        /// Parameter on the second cubic.
        second_parameter: SketchParameterHandle,
    },
    /// Require oriented G1 contact at the retained parameters of two planar cubics.
    ///
    /// The two Bernstein positions must coincide. The derivatives for increasing parameter
    /// must have zero cross product and strictly positive dot product. Their speeds may
    /// differ. Each parameter ranges over its full polynomial unless a separate range
    /// constraint limits it to the authored span.
    CubicCubicTangent2 {
        /// First retained 2D cubic Bezier entity.
        first: SketchEntityHandle,
        /// Parameter on the first cubic.
        first_parameter: SketchParameterHandle,
        /// Second retained 2D cubic Bezier entity.
        second: SketchEntityHandle,
        /// Parameter on the second cubic.
        second_parameter: SketchParameterHandle,
    },
    /// Require oriented G1 contact and equal signed curvature between two planar cubics.
    ///
    /// For velocities v and w and respective accelerations a and b, replay requires
    /// `cross(v,a)² |w|⁶ = cross(w,b)² |v|⁶` and `cross(v,a) cross(w,b) ≥ 0`.
    /// The strictly positive G1 dot product excludes zero speeds before these equations
    /// can certify contact. Both curvatures may be zero. Acceleration along the tangent
    /// can differ even when the two velocities are equal.
    CubicCubicG2Continuity2 {
        /// First retained 2D cubic Bezier entity.
        first: SketchEntityHandle,
        /// Parameter on the first cubic.
        first_parameter: SketchParameterHandle,
        /// Second retained 2D cubic Bezier entity.
        second: SketchEntityHandle,
        /// Parameter on the second cubic.
        second_parameter: SketchParameterHandle,
    },
    /// Require equal parameterized jets at the retained parameters of two planar cubics.
    ///
    /// Replay equates both coordinates of position, velocity and acceleration.
    /// The two velocities may vanish, including when the common acceleration is nonzero.
    CubicCubicC2Continuity2 {
        /// First retained 2D cubic Bezier entity.
        first: SketchEntityHandle,
        /// Parameter on the first cubic.
        first_parameter: SketchParameterHandle,
        /// Second retained 2D cubic Bezier entity.
        second: SketchEntityHandle,
        /// Parameter on the second cubic.
        second_parameter: SketchParameterHandle,
    },
    /// Require equal unsigned angles in [0, π] between two ordered pairs of planar line directions.
    ///
    /// Each direction runs from its segment start to its end and must have positive squared length.
    /// Replay compares squared cosines by cross multiplication and requires the product of the
    /// two dot products to be nonnegative. This selects the same cosine sign and admits right
    /// angles and mirror images. The inverse-cosine difference is a proposal-only form.
    EqualAngleLines2 {
        /// First line in the first angle.
        a: SketchEntityHandle,
        /// Second line in the first angle.
        b: SketchEntityHandle,
        /// First line in the second angle.
        c: SketchEntityHandle,
        /// Second line in the second angle.
        d: SketchEntityHandle,
    },
    /// Require the same oriented turn modulo 2π between two ordered pairs of planar lines.
    ///
    /// Each pair contributes the vector (dot, cross) of its start-to-end directions.
    /// A zero determinant and strictly positive scalar product of the two angle vectors
    /// prove that they point the same way. This excludes a zero direction in either pair.
    EqualOrientedAngleLines2 {
        /// First line in the first oriented angle.
        a: SketchEntityHandle,
        /// Second line in the first oriented angle.
        b: SketchEntityHandle,
        /// First line in the second oriented angle.
        c: SketchEntityHandle,
        /// Second line in the second oriented angle.
        d: SketchEntityHandle,
    },
    /// Require equal oriented turns after projecting four spatial lines into one workplane.
    ///
    /// Replay checks the unit quaternion and compares the angle vectors in the workplane U/V
    /// frame as in [`SketchConstraintKind::EqualOrientedAngleLines2`]. A line normal to
    /// the plane has zero projected direction and fails the strict branch predicate.
    ProjectedEqualOrientedAngleLines3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First 3D line in the first oriented angle.
        a: SketchEntityHandle,
        /// Second 3D line in the first oriented angle.
        b: SketchEntityHandle,
        /// First 3D line in the second oriented angle.
        c: SketchEntityHandle,
        /// Second 3D line in the second oriented angle.
        d: SketchEntityHandle,
    },
    /// Parallelism in the workplane requires a unit frame, zero projected cross product and
    /// positive squared length for each projected direction. A segment normal to the plane fails.
    ProjectedParallelLines3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First 3D line segment.
        a: SketchEntityHandle,
        /// Second 3D line segment.
        b: SketchEntityHandle,
    },
    /// Perpendicularity in the workplane requires a unit frame, zero projected dot product and
    /// positive squared length for each projected direction. A segment normal to the plane fails.
    ProjectedPerpendicularLines3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First 3D line segment.
        a: SketchEntityHandle,
        /// Second 3D line segment.
        b: SketchEntityHandle,
    },
    /// Require a unit workplane frame, zero projected cross product and strictly positive
    /// projected dot product. A vanished or oppositely oriented projection fails.
    ProjectedSameDirectionLines3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// Candidate 3D line segment.
        a: SketchEntityHandle,
        /// Target 3D line segment.
        b: SketchEntityHandle,
    },
    /// Constrain a planar point to the midpoint of two endpoints.
    ///
    /// Replay requires `2p = a + b` in both coordinates. Coincident endpoints are valid
    /// and require the midpoint to coincide with them.
    AtMidpoint2 {
        /// Point constrained to the midpoint.
        point: SketchEntityHandle,
        /// First endpoint entity.
        a: SketchEntityHandle,
        /// Second endpoint entity.
        b: SketchEntityHandle,
    },
    /// Reflect two planar points across the horizontal line at the supplied exact height.
    ///
    /// Replay requires equal x coordinates and a y sum of twice the axis height.
    /// An on-axis point is its own reflection.
    SymmetricHorizontal2 {
        /// First point entity.
        a: SketchEntityHandle,
        /// Second point entity.
        b: SketchEntityHandle,
        /// Exact horizontal mirror-axis coordinate.
        axis_y: Real,
    },
    /// Reflect two planar points across the vertical line at the supplied exact x coordinate.
    ///
    /// Replay requires equal y coordinates and an x sum of twice the axis coordinate.
    /// An on-axis point is its own reflection.
    SymmetricVertical2 {
        /// First point entity.
        a: SketchEntityHandle,
        /// Second point entity.
        b: SketchEntityHandle,
        /// Exact vertical mirror-axis coordinate.
        axis_x: Real,
    },
    /// Require two planar points to be mirror images across the supporting line of a segment.
    ///
    /// Their midpoint must lie on the infinite line and their difference must be perpendicular
    /// to its direction. A strictly positive squared direction length excludes coincident
    /// axis endpoints. A pair of coincident points is valid precisely on the mirror line.
    SymmetricLine2 {
        /// First point entity.
        a: SketchEntityHandle,
        /// Second point entity.
        b: SketchEntityHandle,
        /// 2D line segment used as the mirror axis.
        axis: SketchEntityHandle,
    },
    /// Require two spatial points to project to mirror images in a retained workplane.
    ///
    /// After checking the unit frame, replay requires the projected midpoint to lie on the
    /// projected supporting line and the projected displacement to be perpendicular to it.
    /// The projected axis must have strictly positive squared length. Heights of the two points
    /// along the workplane normal are unrestricted.
    ProjectedSymmetricLine3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First 3D point entity.
        a: SketchEntityHandle,
        /// Second 3D point entity.
        b: SketchEntityHandle,
        /// 3D line segment whose projection is the mirror axis.
        axis: SketchEntityHandle,
    },
    /// Require two spatial points to be mirror images across a retained workplane.
    ///
    /// The unit quaternion supplies the plane normal. Replay checks that the midpoint lies
    /// on the plane and that the displacement is parallel to the normal. A point in the
    /// plane can be its own reflection.
    SymmetricWorkplane3 {
        /// First 3D point entity.
        a: SketchEntityHandle,
        /// Second 3D point entity.
        b: SketchEntityHandle,
        /// Workplane used as the mirror plane.
        workplane: SketchEntityHandle,
    },
    /// Require the distance between a planar point and circle center to equal the retained radius.
    ///
    /// Replay checks the squared-distance equation and the nonnegative unsquared radius.
    /// At radius zero only the center satisfies the distance relation. Construction preflight
    /// separately classifies the zero-radius circle as degenerate.
    PointOnCircle {
        /// Point entity.
        point: SketchEntityHandle,
        /// Circle entity.
        circle: SketchEntityHandle,
    },
    /// Require the point and both endpoints to lie on the circle of the retained
    /// positive radius. Replay includes each closed sector boundary and checks
    /// the angular extent of a minor arc. See [`SketchArcPointSweep`] for major
    /// half selection and coincident or antipodal endpoints.
    PointOnArc2 {
        /// Point entity.
        point: SketchEntityHandle,
        /// Circular arc entity.
        arc: SketchEntityHandle,
        /// Explicit arc and point-sector branch.
        sweep: SketchArcPointSweep,
    },
    /// Require a planar point to equal the cubic Bézier polynomial at the retained
    /// parameter. Replay checks both Bernstein coordinates. The polynomial is
    /// defined outside the segment. A bounded parameter domain checks the source
    /// value during preflight. Add a [range constraint](Self::ParameterRange)
    /// to enforce the segment interval on subsequent candidate bindings.
    PointOnCubic2 {
        /// Point constrained to the curve.
        point: SketchEntityHandle,
        /// Retained 2D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Curve parameter used by the incidence equations.
        parameter: SketchParameterHandle,
    },
    /// Require a spatial point's workplane coordinates to equal a planar cubic
    /// at the retained parameter. Replay checks the frame's unit quaternion and
    /// both in-plane coordinates. The normal displacement is free. Parameter
    /// bounds follow the same rules as [planar incidence](Self::PointOnCubic2).
    ProjectedPointOnCubic3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D point constrained to the projected curve point.
        point: SketchEntityHandle,
        /// Retained 2D cubic Bezier entity in workplane coordinates.
        cubic: SketchEntityHandle,
        /// Curve parameter used by the incidence equations.
        parameter: SketchParameterHandle,
    },
    /// Project a spatial point and four spatial Bézier controls into the same
    /// workplane, relative to its origin. Replay checks the frame's unit
    /// quaternion and both projected coordinates at the retained parameter.
    /// Differences along the plane normal are allowed. Parameter bounds follow
    /// the same rules as [planar incidence](Self::PointOnCubic2).
    ProjectedPointOnCubicCurve3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// 3D point constrained to the projected curve point.
        point: SketchEntityHandle,
        /// Retained 3D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Curve parameter used by the incidence equations.
        parameter: SketchParameterHandle,
    },
    /// Require inclusive candidate bounds. Each supplied endpoint adds one inequality,
    /// lower first. Two absent endpoints retain a reference-only row once the
    /// parameter resolves. Reversed bounds yield incompatible inequalities.
    ParameterRange {
        /// Parameter constrained by the range.
        parameter: SketchParameterHandle,
        /// Optional exact lower bound.
        lower: Option<Real>,
        /// Optional exact upper bound.
        upper: Option<Real>,
    },
    /// Require `upper - lower >= 0` on candidate bindings. Either missing handle
    /// produces a source diagnostic. Equality satisfies the relation.
    ParameterOrdering {
        /// Parameter that must not exceed `upper`.
        lower: SketchParameterHandle,
        /// Parameter that must be greater than or equal to `lower`.
        upper: SketchParameterHandle,
    },
    /// Require `upper - lower >= margin`. Lowering first checks the retained
    /// margin's structural sign. A negative margin produces an invalid-bound row,
    /// and an unknown sign produces an unresolved-bound row.
    ParameterMargin {
        /// Lower-side parameter.
        lower: SketchParameterHandle,
        /// Upper-side parameter.
        upper: SketchParameterHandle,
        /// Required exact nonnegative margin.
        margin: Real,
    },
    /// Retain the weighted soft residual `parameter - target`. Candidate
    /// certification checks active soft rows for zero residual, independently of
    /// the objective weight.
    StayNearParameter {
        /// Parameter to bias.
        parameter: SketchParameterHandle,
        /// Exact target value.
        target: Real,
        /// Exact objective row weight.
        weight: Real,
    },
}

/// A retained high-level sketch constraint.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchConstraint {
    /// Stable source handle.
    pub handle: SketchConstraintHandle,
    /// Optional group ownership.
    pub group: Option<SketchGroupHandle>,
    /// Human-readable source name.
    pub name: String,
    /// When true, lowering emits only a reference diagnostic and skips the constraint equations.
    pub reference: bool,
    /// Copied to each generated row. Candidate certification examines active rows.
    pub active: bool,
    /// High-level constraint payload.
    pub kind: SketchConstraintKind,
    /// Editor/API round-trip metadata.
    pub metadata: SketchRoundTripMetadata,
}

/// Construction used to express a semantic constraint in the lowered problem.
/// Several equations and domain guards may share a strategy tag. A projected
/// constraint can also emit a separately tagged unit-frame guard. The row
/// status records whether lowering succeeded, and candidate replay checks
/// satisfaction at the supplied parameter values.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchResidualStrategy {
    /// Equal coordinates for coincidence or a horizontal or vertical alignment.
    CoordinateEquality,
    /// Equate squared separation to the squared target, admitting either target sign.
    SquaredDistance,
    /// Compare squared point separation to each supplied squared bound, lower row first.
    BoundedSquaredDistance,
    /// Compare squared in-plane separation to a supplied squared bound after the frame guard.
    BoundedSquaredProjectedDistance,
    /// Require the projection frame’s quaternion to have squared norm one.
    WorkplaneUnitQuaternion,
    /// Squared distance after exact projection onto a retained workplane.
    SquaredProjectedDistance,
    /// Squared equality between two point-pair distances after exact workplane projection.
    SquaredProjectedEqualPointPointDistances,
    /// Squared equality between projected 3D point-pair distance and retained radius.
    SquaredProjectedPointRadiusEquality,
    /// Squared equality between projected 3D point-line distance and retained radius.
    SquaredProjectedPointLineRadiusEquality,
    /// Squared point-line distance after exact projection onto a workplane.
    SquaredProjectedPointLineDistance,
    /// Squared projected point-line distance inequality with denominator clearing.
    BoundedSquaredProjectedPointLineDistance,
    /// Squared equality between 3D line lengths after exact workplane projection.
    SquaredProjectedLineLengthEquality,
    /// Squared equality between projected 3D line length and retained circle/arc radius.
    SquaredProjectedLineRadiusEquality,
    /// Squared projected 3D line-length inequality after exact workplane projection.
    BoundedSquaredProjectedLineLength,
    /// Squared ratio between 3D line lengths after exact workplane projection.
    SquaredProjectedLineLengthRatio,
    /// Squared ratio between projected 3D point-pair distances.
    SquaredProjectedPointDistanceRatio,
    /// Squared 3D line length difference after exact workplane projection.
    SquaredProjectedLineLengthDifference,
    /// Squared projected point-pair distance difference after exact workplane projection.
    SquaredProjectedPointDistanceDifference,
    /// Squared equality between projected 3D line length and projected point-line distance.
    SquaredProjectedLineLengthPointLineDistance,
    /// Squared equality between projected point-pair distance and point-line distance.
    SquaredProjectedPointDistancePointLineDistance,
    /// Squared equality between two projected 3D point-line distances.
    SquaredProjectedEqualPointLineDistances,
    /// Exact projected 3D line length to retained arc sweep length package.
    ProjectedLineArcSweepLength,
    /// Workplane circle membership via squared distance and the unsquared radius sign.
    ProjectedSquaredIncidence,
    /// Exact projected 3D line/circle tangency package.
    ProjectedLineCircleTangency,
    /// Exact retained 2D circle/circle tangency package.
    CircleCircleTangency,
    /// Exact projected point-on-arc incidence and branch package.
    ProjectedPointArcIncidence,
    /// Collinearity and a strictly positive planar supporting-direction length squared.
    PointLineIncidence,
    /// Collinearity and a strictly positive supporting-direction length squared in the workplane.
    ProjectedPointLineIncidence,
    /// Squared 2D line length equality.
    SquaredLineLengthEquality,
    /// Squared 2D line length ratio equality.
    SquaredLineLengthRatio,
    /// Squared 2D line length difference equality/order package.
    SquaredLineLengthDifference,
    /// Exact retained line/minor-arc length package.
    LineArcLength,
    /// Exact retained line/branch-aware-arc sweep length package.
    LineArcSweepLength,
    /// Squared 2D point-to-line distance equality.
    SquaredPointLineDistance,
    /// Squared 2D line-length-to-point-line-distance equality.
    SquaredLineLengthPointLineDistance,
    /// Squared equality between two 2D point-line distances.
    SquaredEqualPointLineDistances,
    /// Exact retained radius equality.
    RadiusEquality,
    /// Exact retained circle/arc center coordinate equality package.
    Concentricity,
    /// Exact workplane-projected 3D point to circle/arc center equality package.
    ProjectedConcentricity,
    /// Planar circle membership via squared distance and the unsquared radius sign.
    SquaredIncidence,
    /// Exact point-on-arc incidence and branch package.
    PointArcIncidence,
    /// Exact cubic-Bezier coordinate incidence in Bernstein form.
    CubicBezierIncidence,
    /// Exact workplane-projected cubic-Bezier coordinate incidence package.
    ProjectedCubicBezierIncidence,
    /// Exact workplane-projected 3D cubic-Bezier coordinate incidence package.
    ProjectedCubicCurveIncidence,
    /// Emit one inclusive inequality per supplied bound. An unrestricted range emits no equation.
    ParameterRange,
    /// Scalar nondecreasing parameter relation.
    ParameterOrdering,
    /// Scalar ordered relation with an exact nonnegative margin.
    ParameterMargin,
    /// 2D direction cross-product equality and positive squared lengths.
    DirectionCrossProduct,
    /// 2D direction dot-product equality and positive squared lengths.
    DirectionDotProduct,
    /// Exact same-orientation relation for two retained 2D directions.
    DirectionSameOrientation,
    /// Exact same-direction predicate package for retained G1 tangent carriers.
    TangentSameDirection,
    /// Exact endpoint/radius/tangent predicate package for retained arc-line tangency.
    ArcLineTangent,
    /// Exact workplane-projected endpoint/radius/tangent package for arc-line tangency.
    ProjectedArcLineTangent,
    /// Exact workplane-projected 3D cubic/arc endpoint tangent package.
    ProjectedArcCubicCurveTangent,
    /// Exact workplane-projected 3D cubic/arc second-order contact package.
    ProjectedArcCubicCurveSecondOrderContact,
    /// Exact endpoint/radius/radius-branch package for retained arc-arc tangency.
    ArcArcTangent,
    /// Exact endpoint/radius/cubic-derivative package for retained arc-cubic tangency.
    ArcCubicTangent,
    /// Exact endpoint/radius/cubic first- and second-derivative contact package.
    ArcCubicSecondOrderContact,
    /// Exact point/derivative package for retained cubic-line tangency.
    CubicLineTangent,
    /// Exact workplane-projected cubic/3D-line tangency package.
    ProjectedCubicLineTangent,
    /// Exact workplane-projected 3D cubic/3D-line tangency package.
    ProjectedCubicCurveLineTangent,
    /// Exact workplane-projected 3D cubic/3D cubic G1 tangency package.
    ProjectedCubicCurveCubicCurveTangent,
    /// Exact point/derivative package for retained cubic-cubic tangency.
    CubicCubicTangent,
    /// Exact point/tangent/signed-curvature package for geometric cubic G2 continuity.
    CubicCubicG2Continuity,
    /// Exact point/first/second derivative rows for parametric cubic C2 continuity.
    CubicCubicC2Continuity,
    /// Exact projected point/first/second derivative rows for 3D cubic C2 continuity.
    ProjectedCubicCurveCubicCurveC2Continuity,
    /// Exact projected point/tangent/signed-curvature rows for 3D cubic G2 continuity.
    ProjectedCubicCurveCubicCurveG2Continuity,
    /// Squared-cosine equality, matching cosine sign and four nonzero direction guards.
    SquaredCosineAngleEquality,
    /// Exact angle-vector package for oriented 2D line-pair angles.
    OrientedAngleEquality,
    /// Exact workplane-projected oriented angle package for 3D line-pair angles.
    ProjectedOrientedAngleEquality,
    /// Projected cross-product equality and positive squared lengths in the workplane.
    ProjectedDirectionCrossProduct,
    /// Projected dot-product equality and positive squared lengths in the workplane.
    ProjectedDirectionDotProduct,
    /// Exact projected 3D same-direction predicate package.
    ProjectedDirectionSameOrientation,
    /// Linear coordinate equality for a retained midpoint relation.
    MidpointCoordinateEquality,
    /// Linear coordinate equality for retained axis symmetry.
    AxisSymmetryCoordinateEquality,
    /// Exact midpoint-on-axis/perpendicular rows for retained line symmetry.
    LineSymmetryPolynomial,
    /// Exact workplane-projected midpoint/perpendicular rows for line symmetry.
    ProjectedLineSymmetryPolynomial,
    /// Exact midpoint-on-plane/normal-offset rows for retained workplane symmetry.
    WorkplaneSymmetryPolynomial,
    /// Soft stay-near objective.
    SoftObjective,
}

/// Status for one generated residual row.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SketchGeneratedRowStatus {
    /// The row was generated into the lowered [`Problem`].
    Generated,
    /// A referenced entity handle was not present.
    MissingEntity(
        /// Entity handle that could not be resolved in the source sketch.
        SketchEntityHandle,
    ),
    /// A referenced parameter handle was not present.
    MissingParameter(
        /// Parameter handle that could not be resolved in the source sketch.
        SketchParameterHandle,
    ),
    /// The referenced entity family is incompatible with this constraint.
    WrongEntityKind {
        /// The rejected entity handle.
        handle: SketchEntityHandle,
        /// Expected entity family.
        expected: &'static str,
    },
    /// No equation was needed, including for reference constraints and unrestricted bounds.
    ReferenceOnly,
    /// The source exact bound is invalid for this relation.
    InvalidExactBound,
    /// The source exact bound could not be certified enough for safe lowering.
    UnresolvedExactBound,
}

impl SketchGeneratedRowStatus {
    /// Whether this row records a failed lowering obligation. Generated equations
    /// and intentional reference-only diagnostics both complete their lowering.
    pub(crate) fn is_lowering_failure(&self) -> bool {
        !matches!(self, Self::Generated | Self::ReferenceOnly)
    }
}

/// Connect one lowered equation or diagnostic to its source sketch constraint.
/// A constraint that emits several equations appears in several records.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchGeneratedRow {
    /// Source sketch constraint.
    pub constraint: SketchConstraintHandle,
    /// Index in the lowered problem’s constraint list for a generated equation.
    pub residual_index: Option<usize>,
    /// Diagnostic label, which can include the row’s role within the source constraint.
    pub name: String,
    /// Construction selected for this row or diagnostic, when available.
    pub strategy: Option<SketchResidualStrategy>,
    /// Generation status.
    pub status: SketchGeneratedRowStatus,
}

/// Identifies a term in a sketch constraint's residual package. A kind can
/// occur several times, for example once per endpoint or once per supplied
/// bound. The corresponding [lowered constraint](crate::Constraint) gives
/// the comparison with zero, including the direction of a range bound.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchResidualFormKind {
    /// First minus second point coordinate in axis order. Horizontal segments use
    /// the Y difference and vertical segments use the X difference, start minus end.
    CoordinateDifference,
    /// First squared segment length minus the second. Both may vanish.
    SquaredLineLengthEqualityPolynomial,
    /// First squared length times the squared ratio denominator minus the second
    /// squared length times the squared numerator. Also require a nonzero second segment.
    SquaredLineLengthRatioPolynomial,
    /// For squared lengths A, B and requested difference d, require
    /// `(A + B - d²)² - 4AB = 0` together with both sign guards.
    SquaredLineLengthDifferencePolynomial,
    /// Require `A - B - d² >= 0` to select the ordered planar length difference.
    LineLengthDifferenceBranchPredicate,
    /// First retained circle or arc radius minus the second. Radius validity is separate.
    RadiusDifference,
    /// Determinant of two planar directions. Zero imposes parallel support.
    DirectionCrossProductPolynomial,
    /// Dot product of two planar directions. Zero imposes perpendicularity.
    DirectionDotProductPolynomial,
    /// Strictly positive dot product distinguishes codirection from reversal or collapse.
    DirectionSameOrientationPredicate,
    /// Twice the point coordinate minus the sum of the two endpoint coordinates, X then Y.
    MidpointCoordinateDifference,
    /// Sum of the two coordinates perpendicular to the mirror axis minus twice
    /// its ordinate for a horizontal axis or twice its abscissa for a vertical axis.
    AxisSymmetryMirrorSum,
    /// Determinant of twice the midpoint displacement from the axis start and
    /// the axis direction. Require zero and a separate positive direction length.
    LineSymmetryMidpointOnAxisPolynomial,
    /// Dot product of the first point minus the second with the mirror direction.
    /// A zero value makes the offset perpendicular to the axis.
    LineSymmetryPerpendicularOffsetPolynomial,
    /// Parameter minus the inclusive lower bound. Replay requires a nonnegative value.
    ParameterLowerBound,
    /// Parameter minus the inclusive upper bound. Replay requires a nonpositive value.
    ParameterUpperBound,
    /// Upper parameter minus lower parameter. Equality is allowed.
    ParameterOrdering,
    /// Upper parameter minus lower parameter minus the required nonnegative gap.
    /// The remaining slack must be nonnegative.
    ParameterMargin,
    /// Parameter minus target. Exact replay checks zero even for a zero proposal weight.
    StayNearParameter,
    /// `|a-b|^2 - d^2`, retained as a polynomial exact-replay form.
    SquaredDistancePolynomial,
    /// `sqrt(|a-b|^2) - d`, retained for proposal compatibility.
    TrueDistanceProposal,
    /// `w^2+x^2+y^2+z^2-1`, retained as a workplane-frame proof guard.
    WorkplaneUnitQuaternionPolynomial,
    /// Squared projected-distance polynomial proof row.
    SquaredProjectedDistancePolynomial,
    /// Squared equality between two projected point-pair distances.
    SquaredProjectedEqualPointPointDistancesPolynomial,
    /// Squared projected point-pair distance to retained circle/arc radius proof row.
    SquaredProjectedPointRadiusEqualityPolynomial,
    /// Squared projected point-line distance to retained circle/arc radius proof row.
    SquaredProjectedPointLineRadiusEqualityPolynomial,
    /// Squared projected-distance range inequality proof row.
    BoundedSquaredProjectedDistancePolynomial,
    /// True projected distance residual retained for proposal/UI parity.
    TrueProjectedDistanceProposal,
    /// Squared projected point-line distance polynomial proof row.
    SquaredProjectedPointLineDistancePolynomial,
    /// Squared projected point-line distance range inequality proof row.
    BoundedSquaredProjectedPointLineDistancePolynomial,
    /// Squared projected line-length equality polynomial proof row.
    SquaredProjectedLineLengthEqualityPolynomial,
    /// Squared projected line-length to retained circle/arc radius proof row.
    SquaredProjectedLineRadiusEqualityPolynomial,
    /// Squared projected line-length range inequality proof row.
    BoundedSquaredProjectedLineLengthPolynomial,
    /// Squared projected line-length ratio polynomial proof row.
    SquaredProjectedLineLengthRatioPolynomial,
    /// Squared projected point-pair distance-ratio polynomial proof row.
    SquaredProjectedPointDistanceRatioPolynomial,
    /// Squared projected line-length difference polynomial proof row.
    SquaredProjectedLineLengthDifferencePolynomial,
    /// Projected line-length difference branch predicate.
    ProjectedLineLengthDifferenceBranchPredicate,
    /// Squared projected point-pair distance difference polynomial proof row.
    SquaredProjectedPointDistanceDifferencePolynomial,
    /// Projected point-pair distance difference branch predicate.
    ProjectedPointDistanceDifferenceBranchPredicate,
    /// Polynomial endpoint-on-radius proof row for line/minor-arc length.
    LineArcLengthEndpointRadiusPolynomial,
    /// Squared line length minus the square of radius times the principal endpoint angle in radians.
    LineArcLengthTranscendentalEquality,
    /// Exact signed orientation predicate for branch-aware arc sweep length.
    LineArcSweepLengthBranchPredicate,
    /// Exact symbolic branch-aware arc sweep length proof row.
    LineArcSweepLengthTranscendentalEquality,
    /// Exact symbolic projected 3D line to retained arc sweep length proof row.
    ProjectedLineArcSweepLengthTranscendentalEquality,
    /// Squared projected line-length to point-line-distance proof row.
    SquaredProjectedLineLengthPointLineDistancePolynomial,
    /// Squared projected point-pair distance to point-line distance proof row.
    SquaredProjectedPointDistancePointLineDistancePolynomial,
    /// Squared equality between two projected point-line distances.
    SquaredProjectedEqualPointLineDistancesPolynomial,
    /// Positive signed projected point-line distance proposal branch.
    ProjectedPointLineSignedDistancePositiveProposal,
    /// Negative signed projected point-line distance proposal branch.
    ProjectedPointLineSignedDistanceNegativeProposal,
    /// Squared point-line distance polynomial proof row.
    SquaredPointLineDistancePolynomial,
    /// Positive signed point-line distance proposal branch.
    PointLineSignedDistancePositiveProposal,
    /// Negative signed point-line distance proposal branch.
    PointLineSignedDistanceNegativeProposal,
    /// Squared circle-incidence polynomial proof row.
    SquaredCircleIncidencePolynomial,
    /// Exact unnormalized point-on-line collinearity proof row.
    PointLineIncidencePolynomial,
    /// Exact projected point-on-line collinearity proof row.
    ProjectedPointLineIncidencePolynomial,
    /// Denominator-cleared projected 3D line/circle tangency proof row.
    ProjectedLineCircleTangencyPolynomial,
    /// Branch-specific retained 2D circle/circle tangency proof row.
    CircleCircleTangencyPolynomial,
    /// Exact retained circle/arc center coordinate equality row.
    ConcentricCenterCoordinatePolynomial,
    /// Exact projected 3D point to retained circle/arc center coordinate row.
    ProjectedConcentricCenterCoordinatePolynomial,
    /// Point-on-arc endpoint-on-radius proof row.
    ArcIncidenceEndpointRadiusPolynomial,
    /// Point-on-arc point-on-radius proof row.
    ArcIncidencePointRadiusPolynomial,
    /// Point-on-arc retained sweep branch predicate.
    ArcIncidenceSweepBranchPredicate,
    /// Point-on-arc retained point branch predicate.
    ArcIncidencePointBranchPredicate,
    /// Squared projected point-on-circle incidence proof row.
    ProjectedCircleIncidencePolynomial,
    /// Projected point-on-arc endpoint-on-radius proof row.
    ProjectedArcIncidenceEndpointRadiusPolynomial,
    /// Projected point-on-arc point-on-radius proof row.
    ProjectedArcIncidencePointRadiusPolynomial,
    /// Projected point-on-arc retained sweep branch predicate.
    ProjectedArcIncidenceSweepBranchPredicate,
    /// Projected point-on-arc retained point branch predicate.
    ProjectedArcIncidencePointBranchPredicate,
    /// True radial circle-incidence proposal form.
    CircleRadialDistanceProposal,
    /// Difference of the two squared cosines after clearing the four squared direction
    /// lengths. Replay requires zero, four positive squared lengths, and matching cosine signs.
    SquaredCosineAnglePolynomial,
    /// Difference of the two principal angles in radians. Evaluation divides each dot product
    /// by the product of its direction lengths and fails at a collapsed direction.
    TrueAngleProposal,
    /// Determinant of the two (dot, cross) angle vectors. Replay requires zero and the
    /// separate positive scalar product to select the same oriented turn.
    OrientedAngleVectorCollinearityPolynomial,
    /// Scalar product of the two (dot, cross) angle vectors. Strict positivity excludes
    /// oppositely directed angle vectors and every collapsed input direction.
    OrientedAngleSameBranchPredicate,
    /// Zero determinant of the angle vectors built from the four U/V direction projections.
    ProjectedOrientedAngleVectorCollinearityPolynomial,
    /// Strictly positive scalar product of the projected angle vectors. A line parallel to
    /// the workplane normal contributes a zero angle vector.
    ProjectedOrientedAngleSameBranchPredicate,
    /// Signed U/V determinant. Parallelism requires zero together with nonzero projected
    /// directions. Same-orientation replay also requires a positive projected dot product.
    ProjectedDirectionCrossProductPolynomial,
    /// U/V scalar product required to vanish for perpendicularity. Both projected
    /// squared lengths must also be positive.
    ProjectedDirectionDotProductPolynomial,
    /// Projected dot product required to be strictly positive for the same orientation.
    ProjectedDirectionSameOrientationPredicate,
    /// Signed determinant of two start-to-end planar line directions. Zero and a positive
    /// dot product certify alignment. The line endpoints can be distinct.
    TangentCrossProductPredicate,
    /// Tangent dot product required to be strictly positive for the same orientation.
    TangentDotProductPredicate,
    /// Squared center-to-selected-endpoint length minus the squared arc radius.
    ArcLineTangentEndpointRadiusPolynomial,
    /// One coordinate of the selected line endpoint minus the arc endpoint, in x then y order.
    ArcLineTangentEndpointIncidencePolynomial,
    /// Dot product of the outward radius and the direction from the selected line endpoint to its opposite.
    ArcLineTangentRadiusPerpendicularPolynomial,
    /// Signed radial-vector cross outgoing-line-tangent product. Replay requires strict positivity.
    ArcLineTangentOrientationPredicate,
    /// Squared planar center-to-endpoint length minus the squared arc radius.
    ProjectedArcLineTangentEndpointRadiusPolynomial,
    /// U then V component of the projected line endpoint relative to the plane origin, minus the arc endpoint.
    ProjectedArcLineTangentEndpointIncidencePolynomial,
    /// Dot product of the outward planar radius and the projected end-to-opposite-end direction.
    ProjectedArcLineTangentRadiusPerpendicularPolynomial,
    /// Signed radial-vector cross projected-line-tangent product. Replay requires strict positivity.
    ProjectedArcLineTangentOrientationPredicate,
    /// Squared planar center-to-endpoint length minus the squared arc radius.
    ProjectedArcCubicCurveTangentEndpointRadiusPolynomial,
    /// One component of projected cubic position minus arc endpoint, in U then V order.
    ProjectedArcCubicCurveTangentEndpointIncidencePolynomial,
    /// Dot product of the planar center-to-endpoint vector and projected first derivative.
    ProjectedArcCubicCurveTangentRadiusPerpendicularPolynomial,
    /// Signed radial-vector cross measured cubic derivative. Oriented contact requires strict positivity.
    ProjectedArcCubicCurveTangentOrientationPredicate,
    /// Squared planar center-to-endpoint length minus the squared arc radius.
    ProjectedArcCubicCurveSecondOrderEndpointRadiusPolynomial,
    /// One component of projected cubic position minus arc endpoint, in U then V order.
    ProjectedArcCubicCurveSecondOrderEndpointIncidencePolynomial,
    /// Dot product of the planar center-to-endpoint vector and projected first derivative.
    ProjectedArcCubicCurveSecondOrderRadiusPerpendicularPolynomial,
    /// Signed radial-vector cross measured cubic derivative. Oriented contact requires strict positivity.
    ProjectedArcCubicCurveSecondOrderOrientationPredicate,
    /// Half the second derivative of squared circle incidence using the projected cubic position,
    /// velocity and acceleration in the workplane.
    ProjectedArcCubicCurveSecondOrderContactPolynomial,
    /// Squared center-to-endpoint length minus the squared radius, once per arc in operand order.
    ArcArcTangentEndpointRadiusPolynomial,
    /// One coordinate of the first selected endpoint minus the second, in x then y order.
    ArcArcTangentEndpointIncidencePolynomial,
    /// Determinant of the first and second center-to-endpoint vectors. Replay requires zero.
    ArcArcTangentRadiusCrossProductPredicate,
    /// Signed dot product of the selected radial vectors. Replay requires strict positivity.
    ArcArcTangentRadiusBranchPredicate,
    /// Squared distance from center to selected endpoint minus the squared radius.
    ArcCubicTangentEndpointRadiusPolynomial,
    /// One coordinate of the cubic position minus the selected arc endpoint, in x then y order.
    ArcCubicTangentEndpointIncidencePolynomial,
    /// Dot product of the center-to-endpoint vector and cubic velocity. Replay requires zero.
    ArcCubicTangentRadiusPerpendicularPolynomial,
    /// Signed radial-vector cross measured cubic derivative. Oriented contact requires strict positivity.
    ArcCubicTangentOrientationPredicate,
    /// Squared distance from center to selected endpoint minus the squared radius at second-order contact.
    ArcCubicSecondOrderEndpointRadiusPolynomial,
    /// One coordinate of the cubic position minus the selected endpoint at second-order contact.
    ArcCubicSecondOrderEndpointIncidencePolynomial,
    /// First-order tangency equation using the radial vector at the selected endpoint and the cubic velocity.
    ArcCubicSecondOrderRadiusPerpendicularPolynomial,
    /// Signed radial-vector cross measured cubic derivative. Oriented contact requires strict positivity.
    ArcCubicSecondOrderOrientationPredicate,
    /// Half the second derivative of squared circle incidence. With cubic position B and circle
    /// center C, replay requires `B′·B′ + (B−C)·B″ = 0` at the candidate parameter.
    ArcCubicSecondOrderContactPolynomial,
    /// One coordinate of the selected line endpoint minus the cubic position at the retained
    /// parameter.
    CubicLineTangentEndpointIncidencePolynomial,
    /// Determinant of the cubic velocity and the line direction away from its selected
    /// endpoint. Replay requires zero.
    CubicLineTangentCrossProductPredicate,
    /// Exact cubic derivative/line tangent strictly positive dot-product branch predicate.
    CubicLineTangentDotProductPredicate,
    /// One projected coordinate of the spatial line endpoint minus the planar cubic position
    /// in the same workplane.
    ProjectedCubicLineTangentEndpointIncidencePolynomial,
    /// Zero determinant between the planar cubic velocity and the projected outgoing line
    /// direction.
    ProjectedCubicLineTangentCrossProductPredicate,
    /// Exact projected cubic derivative/line tangent strictly positive dot-product branch predicate.
    ProjectedCubicLineTangentDotProductPredicate,
    /// One workplane coordinate of the projected line endpoint minus the projected spatial
    /// cubic position.
    ProjectedCubicCurveLineTangentEndpointIncidencePolynomial,
    /// Zero determinant between the projected spatial cubic velocity and the projected
    /// outgoing line direction.
    ProjectedCubicCurveLineTangentCrossProductPredicate,
    /// Exact projected 3D cubic derivative/line tangent strictly positive dot-product branch predicate.
    ProjectedCubicCurveLineTangentDotProductPredicate,
    /// One component of the difference of the two projected cubic positions at their
    /// respective parameters.
    ProjectedCubicCurveCubicCurveTangentPointIncidencePolynomial,
    /// Zero determinant of the two projected cubic velocities. The separate positive dot
    /// product excludes stationary projections.
    ProjectedCubicCurveCubicCurveTangentCrossProductPredicate,
    /// Exact projected 3D cubic/cubic derivative strictly positive dot-product branch predicate.
    ProjectedCubicCurveCubicCurveTangentDotProductPredicate,
    /// One coordinate of the first projected position minus the second, in x then y order.
    ProjectedCubicCurveCubicCurveC2PointPolynomial,
    /// First minus second projected velocity component, each differentiated in its own parameter.
    ProjectedCubicCurveCubicCurveC2FirstDerivativePolynomial,
    /// First minus second projected acceleration component, each differentiated twice in its own parameter.
    ProjectedCubicCurveCubicCurveC2SecondDerivativePolynomial,
    /// One coordinate of the first projected position minus the second at their respective parameters.
    ProjectedCubicCurveCubicCurveG2PointIncidencePolynomial,
    /// Determinant of the two projected velocities in operand order. Replay requires zero.
    ProjectedCubicCurveCubicCurveG2TangentCrossProductPredicate,
    /// Dot product of the two projected velocities. Strict positivity selects regular, codirected contact.
    ProjectedCubicCurveCubicCurveG2TangentDotProductPredicate,
    /// Squared projected curvature numerators scaled by the opposite speed to the sixth power, first term minus second.
    ProjectedCubicCurveCubicCurveG2CurvatureMagnitudePolynomial,
    /// Product of the signed projected curvature numerators. Nonnegativity permits two straight jets.
    ProjectedCubicCurveCubicCurveG2CurvatureSignPredicate,
    /// One coordinate of the first position minus the second at their respective parameters.
    CubicCubicTangentPointIncidencePolynomial,
    /// Determinant of the two velocities in operand order. Replay requires zero.
    CubicCubicTangentCrossProductPredicate,
    /// Dot product of the two velocities. Replay requires strict positivity.
    CubicCubicTangentDotProductPredicate,
    /// One coordinate of the first position minus the second at their respective parameters.
    CubicCubicG2PointIncidencePolynomial,
    /// Determinant of the two velocities in operand order. Replay requires zero.
    CubicCubicG2TangentCrossProductPredicate,
    /// Dot product of the two velocities. Strict positivity selects regular, codirected contact.
    CubicCubicG2TangentDotProductPredicate,
    /// Squared curvature numerators scaled by the opposite speed to the sixth power, first term minus second.
    CubicCubicG2CurvatureMagnitudePolynomial,
    /// Product of the signed curvature numerators. Nonnegativity permits two straight jets.
    CubicCubicG2CurvatureSignPredicate,
    /// One coordinate of the first position minus the second, in x then y order.
    CubicCubicC2PointPolynomial,
    /// First minus second velocity component, each differentiated in its own parameter.
    CubicCubicC2FirstDerivativePolynomial,
    /// First minus second acceleration component, each differentiated twice in its own parameter.
    CubicCubicC2SecondDerivativePolynomial,
    /// Exact midpoint-on-workplane proof row for 3D workplane symmetry.
    WorkplaneSymmetryMidpointPlanePolynomial,
    /// Exact normal-offset cross-product proof row for 3D workplane symmetry.
    WorkplaneSymmetryNormalOffsetPolynomial,
    /// Exact projected midpoint-on-axis proof row for projected line symmetry.
    ProjectedLineSymmetryMidpointOnAxisPolynomial,
    /// Exact projected perpendicular-offset proof row for projected line symmetry.
    ProjectedLineSymmetryPerpendicularOffsetPolynomial,
    /// Exact cubic-Bezier coordinate incidence proof row.
    CubicBezierIncidencePolynomial,
    /// Exact projected cubic-Bezier coordinate incidence proof row.
    ProjectedCubicBezierIncidencePolynomial,
    /// Exact projected 3D cubic-Bezier coordinate incidence proof row.
    ProjectedCubicCurveIncidencePolynomial,
    /// Squared direction length used as a metric denominator. Replay requires strict positivity
    /// in the coordinates where the ratio or supporting-line distance is measured.
    PositiveDenominatorLengthSquared,
    /// Unsquared distance parameter in an ordered length difference. Replay requires it to
    /// be greater than or equal to zero.
    NonnegativeLengthDifference,
    /// Unsquared target of an unsigned point-to-line distance. Replay requires this parameter
    /// to be nonnegative, including when the query lies on the support.
    NonnegativePointLineDistance,
    /// Squared length of one planar or projected direction. Replay requires it to be positive.
    PositiveDirectionLengthSquared,
    /// Unsquared radius of an arc used for a sweep or oriented contact. Replay requires strict positivity.
    PositiveArcRadius,
    /// Product of the two line-pair dot products. Ordinary angle equality requires a nonnegative sign.
    NonnegativeAngleDotProduct,
    /// Unsquared circle radius. Distance membership requires this value to be nonnegative.
    NonnegativeCircleRadius,
    /// Unsquared radius required to be strictly positive for regular circle contact.
    PositiveCircleRadius,
    /// Squared center separation required to be positive for isolated internal circle contact.
    PositiveCenterSeparationSquared,
    /// Squared planar or spatial separation minus the squared lower bound. Require a nonnegative value.
    SquaredDistanceLowerBound,
    /// Squared planar or spatial separation minus the squared upper bound. Require a nonpositive value.
    SquaredDistanceUpperBound,
    /// Squared segment length times squared support length minus the squared query determinant.
    /// Equality compares the segment length with the unsigned distance to the regular planar support.
    SquaredLineLengthPointLineDistancePolynomial,
    /// First squared query determinant times the second squared support length minus the reverse
    /// product. Equality compares unsigned distances when both planar supports have positive length.
    SquaredEqualPointLineDistancesPolynomial,
}

/// Proof role for a retained residual form.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchResidualFormRole {
    /// An equation or inequality to evaluate at the candidate using its required comparison.
    ExactProof,
    /// The form is retained for proposal or UI compatibility only.
    ProposalOnly,
}

/// One retained residual form for a high-level sketch constraint.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchResidualForm {
    /// Expression family or geometric guard within the source constraint.
    pub kind: SketchResidualFormKind,
    /// Whether the expression participates in proof or supplies a proposal residual.
    pub role: SketchResidualFormRole,
    /// Strategy of the corresponding generic proof row. Proposal forms have no row strategy.
    pub strategy: Option<SketchResidualStrategy>,
    /// Candidate-dependent scalar expression. Equality rows require zero and inequalities use the lowered row kind.
    pub residual: Expr,
}

/// Status for retained residual-form extraction.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SketchResidualFormsStatus {
    /// The expressions were constructed. Satisfaction still depends on the candidate.
    Generated,
    /// No constraint exists for the requested handle.
    MissingConstraint(
        /// Requested handle with no entry in the sketch constraint table.
        SketchConstraintHandle,
    ),
    /// A reference constraint or a validated range with no bounds requires no proof rows.
    ReferenceOnly,
    /// A reference, entity dimension or known scalar bound violates the constraint's input requirements.
    InvalidInputs,
    /// A required bound sign or ordering has no structural certificate. The diagnostic identifies
    /// the first unresolved check, and extraction stops before constructing proof or proposal forms.
    UnresolvedExactBound,
}

/// Report containing retained residual forms for one source constraint.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchResidualFormsReport {
    /// Requested constraint handle.
    pub constraint: SketchConstraintHandle,
    /// Extraction status.
    pub status: SketchResidualFormsStatus,
    /// Ordered proof and proposal expressions. Non-generated reports have an empty list.
    pub forms: Vec<SketchResidualForm>,
    /// Validation diagnostics, when form construction could not proceed.
    pub diagnostics: Vec<SketchGeneratedRow>,
}

impl SketchResidualFormsReport {
    /// Retain the validation rows that stopped extraction, distinguishing unresolved bounds from invalid operands.
    fn validation_failure(
        constraint: SketchConstraintHandle,
        diagnostics: Vec<SketchGeneratedRow>,
    ) -> Self {
        let status = if diagnostics
            .iter()
            .any(|row| row.status == SketchGeneratedRowStatus::UnresolvedExactBound)
        {
            SketchResidualFormsStatus::UnresolvedExactBound
        } else {
            SketchResidualFormsStatus::InvalidInputs
        };
        Self {
            constraint,
            status,
            forms: Vec::new(),
            diagnostics,
        }
    }
}

/// Result of lowering a semantic sketch into generic residual rows.
#[derive(Clone, Debug)]
pub struct SketchLoweringReport {
    /// Variables and residual rows used by candidate replay, with comparison kind, weight and activation.
    pub problem: Problem,
    /// One status row per generated or attempted residual.
    pub rows: Vec<SketchGeneratedRow>,
}

impl SketchLoweringReport {
    /// Check that every recorded status is [`SketchGeneratedRowStatus::Generated`].
    /// Returns true for an empty report and false for a reference-only row. This inspects
    /// the status list alone, so callers that edit the public report must maintain its indices.
    pub fn all_generated(&self) -> bool {
        self.rows
            .iter()
            .all(|row| row.status == SketchGeneratedRowStatus::Generated)
    }
}

/// Authored parameters, entities and constraints in insertion order. Handles
/// are indices relative to this sketch. A handle from another sketch can name
/// an unrelated item at the same position. Names serve as labels. Each table’s
/// highest representable index is `u32::MAX`. Insertion methods panic before
/// changing a table if any required handle would overflow. Use
/// [`Self::check_capacity`] to handle this limit as a typed error before insertion.
///
/// Entity constructors retain their supplied handles. Lowering resolves the
/// references needed for each constraint and records failures in the report.
/// Domain preflight and candidate replay check different obligations.
#[derive(Clone, Debug, Default)]
pub struct SketchSolveProblem {
    /// Parameters in handle order, carrying solver names and initial values.
    parameters: Vec<SketchParameter>,
    /// Entity definitions in handle order, including references to their defining points and
    /// parameters.
    entities: Vec<SketchEntity>,
    /// Authored constraints in handle order, used to attribute generated rows and diagnostics.
    constraints: Vec<SketchConstraint>,
}

impl SketchSolveProblem {
    /// Create a sketch with empty parameter, entity and constraint tables.
    pub fn new() -> Self {
        Self::default()
    }

    /// Borrow the parameters in the order used to create generic solver variables.
    pub fn parameters(&self) -> &[SketchParameter] {
        &self.parameters
    }

    /// Borrow the authored entity definitions in entity-handle order.
    pub fn entities(&self) -> &[SketchEntity] {
        &self.entities
    }

    /// Borrow the source constraints in lowering order, including inactive and reference constraints.
    pub fn constraints(&self) -> &[SketchConstraint] {
        &self.constraints
    }

    /// Check proposed additions to the parameter, entity and constraint tables, in that order.
    ///
    /// Each resulting length must fit `usize` and each occupied index must fit `u32`.
    /// The first table that fails supplies the error. This check allocates nothing and
    /// applies to the current lengths. Compound constructors consume one entity and
    /// one parameter for a distance, two for a planar point or normal, three for a
    /// spatial point and four for a spatial quaternion normal. Other entity constructors
    /// reference existing definitions. Each constraint builder consumes one constraint.
    ///
    /// ```
    /// use hypersolve::{HandleCapacityError, SketchSolveProblem};
    /// let mut sketch = SketchSolveProblem::new();
    /// sketch.check_capacity(4, 2, 1)?;
    /// let a = sketch.add_point2d("a", 0.into(), 0.into());
    /// let b = sketch.add_point2d("b", 0.into(), 0.into());
    /// sketch.add_points_coincident("join", a, b);
    /// # Ok::<(), HandleCapacityError>(())
    /// ```
    pub fn check_capacity(
        &self,
        additional_parameters: usize,
        additional_entities: usize,
        additional_constraints: usize,
    ) -> Result<(), HandleCapacityError> {
        HandleCapacityError::Parameters
            .check_growth(self.parameters.len(), additional_parameters)?;
        HandleCapacityError::Entities.check_growth(self.entities.len(), additional_entities)?;
        HandleCapacityError::Constraints
            .check_growth(self.constraints.len(), additional_constraints)
    }

    /// Append an unfixed scalar parameter outside any group and retain its exact initial value.
    pub fn add_parameter(&mut self, name: impl Into<String>, value: Real) -> SketchParameterHandle {
        self.add_parameter_in_group(name, value, None)
    }

    /// Append an unfixed parameter with the supplied group label, empty domain list and default metadata.
    pub fn add_parameter_in_group(
        &mut self,
        name: impl Into<String>,
        value: Real,
        group: Option<SketchGroupHandle>,
    ) -> SketchParameterHandle {
        let handle = SketchParameterHandle(
            HandleCapacityError::Parameters
                .index(self.parameters.len())
                .expect("sketch parameter handle space exhausted"),
        );
        self.parameters.push(SketchParameter {
            handle,
            group,
            name: name.into(),
            value,
            fixed: false,
            domains: Vec::new(),
            metadata: SketchRoundTripMetadata::default(),
        });
        handle
    }

    /// Attach an exact preflight domain obligation to a retained parameter.
    ///
    /// Returns `false` if the index is outside this sketch’s parameter table. The domain is stored at the sketch
    /// layer and does not generate a residual row by itself; callers can run
    /// [`crate::preflight_sketch_parameter_domains`] before lowering or
    /// numerical iteration.
    pub fn add_parameter_domain(
        &mut self,
        handle: SketchParameterHandle,
        domain: SketchParameterDomain,
    ) -> bool {
        let Some(parameter) = self.parameters.get_mut(handle.0 as usize) else {
            return false;
        };
        parameter.domains.push(domain);
        true
    }

    /// Lock a retained parameter to its current exact value.
    ///
    /// This marks the lowered solver variable as fixed and records a
    /// [`SketchParameterDomain::Locked`] preflight obligation using the current
    /// value. An absent index returns `false`. Each successful call appends a lock obligation.
    pub fn lock_parameter(&mut self, handle: SketchParameterHandle) -> bool {
        let Some(parameter) = self.parameters.get_mut(handle.0 as usize) else {
            return false;
        };
        parameter.fixed = true;
        parameter.domains.push(SketchParameterDomain::Locked {
            value: parameter.value.clone(),
        });
        true
    }

    /// Attach round-trip metadata to a retained parameter.
    ///
    /// Returns `false` for an absent parameter index. Metadata is kept
    /// on the semantic sketch layer and is not interpreted as proof data during
    /// lowering.
    pub fn set_parameter_metadata(
        &mut self,
        handle: SketchParameterHandle,
        metadata: SketchRoundTripMetadata,
    ) -> bool {
        let Some(parameter) = self.parameters.get_mut(handle.0 as usize) else {
            return false;
        };
        parameter.metadata = metadata;
        true
    }

    /// Admit every component and the entity that will own them before appending the first
    /// parameter. Component order sets both the parameter indices and the returned handle order.
    fn add_entity_parameters<const N: usize>(
        &mut self,
        name: &str,
        components: [(&str, Real); N],
    ) -> [SketchParameterHandle; N] {
        self.check_capacity(N, 1, 0)
            .expect("insufficient sketch handle space for entity");
        components.map(|(axis, value)| self.add_parameter(format!("{name}.{axis}"), value))
    }

    /// Append x and y parameters, in that order, and a planar point referring to both.
    pub fn add_point2d(&mut self, name: impl Into<String>, x: Real, y: Real) -> SketchEntityHandle {
        let name = name.into();
        let [x, y] = self.add_entity_parameters(&name, [("x", x), ("y", y)]);
        self.add_entity(name, SketchEntityKind::Point2D(SketchPoint2 { x, y }))
    }

    /// Append x, y and z parameters in axis order, then a spatial point referring to them.
    pub fn add_point3d(
        &mut self,
        name: impl Into<String>,
        x: Real,
        y: Real,
        z: Real,
    ) -> SketchEntityHandle {
        let name = name.into();
        let [x, y, z] = self.add_entity_parameters(&name, [("x", x), ("y", y), ("z", z)]);
        self.add_entity(name, SketchEntityKind::Point3D(SketchPoint3 { x, y, z }))
    }

    /// Wrap a new scalar parameter named `<name>.value` in a distance entity. Its sign is unrestricted at construction.
    pub fn add_distance(&mut self, name: impl Into<String>, value: Real) -> SketchEntityHandle {
        let name = name.into();
        let [value] = self.add_entity_parameters(&name, [("value", value)]);
        self.add_entity(name, SketchEntityKind::Distance(SketchDistance { value }))
    }

    /// Store the two supplied components as separate parameters. Direction length is checked by its consumer.
    pub fn add_normal2d(
        &mut self,
        name: impl Into<String>,
        x: Real,
        y: Real,
    ) -> SketchEntityHandle {
        let name = name.into();
        let [x, y] = self.add_entity_parameters(&name, [("x", x), ("y", y)]);
        self.add_entity(name, SketchEntityKind::Normal2D(SketchNormal2 { x, y }))
    }

    /// Add a retained 3D normal/quaternion and its component parameters.
    ///
    /// The parameters are stored in scalar-first order. Projected metric constraints add
    /// a unit-quaternion equation evaluated at the candidate.
    pub fn add_normal3d(
        &mut self,
        name: impl Into<String>,
        w: Real,
        x: Real,
        y: Real,
        z: Real,
    ) -> SketchEntityHandle {
        let name = name.into();
        let [w, x, y, z] =
            self.add_entity_parameters(&name, [("w", w), ("x", x), ("y", y), ("z", z)]);
        self.add_entity(
            name,
            SketchEntityKind::Normal3D(SketchNormal3 { w, x, y, z }),
        )
    }

    /// Record the start and end handles for a directed planar segment. The endpoints may coincide.
    pub fn add_line_segment2(
        &mut self,
        name: impl Into<String>,
        start: SketchEntityHandle,
        end: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::LineSegment2(SketchLineSegment2 { start, end }),
        )
    }

    /// Record the start and end handles for a spatial segment. A projection may have zero length.
    pub fn add_line_segment3(
        &mut self,
        name: impl Into<String>,
        start: SketchEntityHandle,
        end: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::LineSegment3(SketchLineSegment3 { start, end }),
        )
    }

    /// Record four planar Bézier controls in parameter order, from the start point to the end point.
    pub fn add_cubic2(
        &mut self,
        name: impl Into<String>,
        p0: SketchEntityHandle,
        p1: SketchEntityHandle,
        p2: SketchEntityHandle,
        p3: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::Cubic2(SketchCubic2 { p0, p1, p2, p3 }),
        )
    }

    /// Record four spatial Bézier controls in parameter order for later evaluation or projection.
    pub fn add_cubic3(
        &mut self,
        name: impl Into<String>,
        p0: SketchEntityHandle,
        p1: SketchEntityHandle,
        p2: SketchEntityHandle,
        p3: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::Cubic3(SketchCubic3 { p0, p1, p2, p3 }),
        )
    }

    /// Record the planar center and radius-entity handles. The consuming relation supplies its radius domain.
    pub fn add_circle2(
        &mut self,
        name: impl Into<String>,
        center: SketchEntityHandle,
        radius: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::Circle2(SketchCircle2 { center, radius }),
        )
    }

    /// Record the planar center, ordered endpoints and radius entity. A sweep-sensitive constraint supplies its branch.
    pub fn add_arc_of_circle2(
        &mut self,
        name: impl Into<String>,
        center: SketchEntityHandle,
        start: SketchEntityHandle,
        end: SketchEntityHandle,
        radius: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::ArcOfCircle2(SketchArcOfCircle2 {
                center,
                start,
                end,
                radius,
            }),
        )
    }

    /// Record a spatial origin and quaternion normal. Consumers resolve both references when building frame expressions.
    pub fn add_workplane(
        &mut self,
        name: impl Into<String>,
        origin: SketchEntityHandle,
        normal: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::Workplane(SketchWorkplane { origin, normal }),
        )
    }

    /// Append the entity definition with no group or domain obligations and default round-trip metadata.
    pub fn add_entity(
        &mut self,
        name: impl Into<String>,
        kind: SketchEntityKind,
    ) -> SketchEntityHandle {
        let handle = SketchEntityHandle(
            HandleCapacityError::Entities
                .index(self.entities.len())
                .expect("sketch entity handle space exhausted"),
        );
        self.entities.push(SketchEntity {
            handle,
            group: None,
            name: name.into(),
            kind,
            domains: Vec::new(),
            metadata: SketchRoundTripMetadata::default(),
        });
        handle
    }

    /// Attach an exact preflight domain obligation to a retained entity.
    ///
    /// Returns `false` if the index is outside this sketch’s entity table. The obligation is stored at the
    /// semantic sketch layer and does not generate residual rows by itself;
    /// callers can run [`crate::preflight_sketch_entity_domains`] before
    /// lowering or numerical iteration.
    pub fn add_entity_domain(
        &mut self,
        handle: SketchEntityHandle,
        domain: SketchEntityDomain,
    ) -> bool {
        let Some(entity) = self.entities.get_mut(handle.0 as usize) else {
            return false;
        };
        entity.domains.push(domain);
        true
    }

    /// Attach round-trip metadata to a retained entity.
    ///
    /// Returns `false` for an absent entity index. Construction/reference roles
    /// remain descriptive until a typed constraint chooses to generate proof
    /// rows.
    pub fn set_entity_metadata(
        &mut self,
        handle: SketchEntityHandle,
        metadata: SketchRoundTripMetadata,
    ) -> bool {
        let Some(entity) = self.entities.get_mut(handle.0 as usize) else {
            return false;
        };
        entity.metadata = metadata;
        true
    }

    /// Require two points of equal dimension to coincide. Lowering emits one coordinate difference per
    /// axis in XY or XYZ order.
    pub fn add_points_coincident(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        incidence::points_coincident(self, name, a, b).handle
    }

    /// Compare point separation with the magnitude of a distance parameter. The points must have the
    /// same dimension. Exact replay uses the squared equality. The optional square-root proposal
    /// subtracts the signed parameter, so the two forms can differ at a negative binding.
    pub fn add_point_point_distance(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        distance: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::point_point_distance(self, name, a, b, distance).handle
    }

    /// Bound the separation of two points of equal dimension. Lowering checks the structural signs of
    /// the bounds and their order before squaring, and distinguishes invalid bounds from unresolved
    /// signs. Omitting both bounds retains the validated operands as a reference-only row.
    ///
    /// A pair separated by five units satisfies an inclusive minimum of five.
    ///
    /// ```
    /// use hypersolve::{SketchResidualFormKind, SketchSolveProblem, certify_candidate, context_from_problem};
    /// let mut sketch = SketchSolveProblem::new();
    /// let a = sketch.add_point2d("origin", 0.into(), 0.into());
    /// let b = sketch.add_point2d("point", 3.into(), 4.into());
    /// let h = sketch.add_point_point_distance_range("clearance", a, b, Some(5.into()), None);
    /// let forms = sketch.residual_forms_for_constraint(h);
    /// assert_eq!(forms.forms[0].kind, SketchResidualFormKind::SquaredDistanceLowerBound);
    /// let model = sketch.lower_to_problem().problem;
    /// assert!(certify_candidate(&model.analyze(), &context_from_problem(&model)).all_satisfied());
    /// ```
    pub fn add_point_point_distance_range(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        lower: Option<Real>,
        upper: Option<Real>,
    ) -> SketchConstraintHandle {
        distance::point_point_distance_range(self, name, a, b, lower, upper).handle
    }

    /// Bound the UV separation of two spatial points. Each present bound contributes an inclusive
    /// squared inequality after the unit-frame equality. With neither bound, lowering validates the
    /// frame and points and retains a reference-only row.
    pub fn add_projected_point_point_distance_range(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        lower: Option<Real>,
        upper: Option<Real>,
    ) -> SketchConstraintHandle {
        distance::projected_point_point_distance_range(self, name, workplane, a, b, lower, upper)
            .handle
    }

    /// Compare the UV separation of two spatial points with the magnitude of a distance parameter.
    /// Replay checks the unit quaternion and squared length. The optional square-root proposal
    /// subtracts the signed parameter.
    pub fn add_projected_point_point_distance(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        distance: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_point_point_distance(self, name, workplane, a, b, distance).handle
    }

    /// Compare the UV separation of two spatial points with the magnitude of a planar circle or arc’s
    /// radius parameter. Replay checks the unit frame and the squared values. A radius sign or arc
    /// endpoint incidence requires a separate obligation.
    pub fn add_projected_point_radius_equality3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        curve: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_point_radius_equality3(self, name, workplane, a, b, curve).handle
    }

    /// Retain [`SketchConstraintKind::ProjectedPointLineRadiusEquality3`] and return its source handle.
    /// The supporting direction must have positive squared length at replay.
    pub fn add_projected_point_line_radius_equality3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        curve: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_point_line_radius_equality3(self, name, workplane, point, line, curve)
            .handle
    }

    /// Equate the UV lengths of two spatial point-pair displacements. After checking the unit frame,
    /// replay compares squared lengths. Independent components along the workplane normal may differ.
    pub fn add_projected_equal_point_point_distances3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        c: SketchEntityHandle,
        d: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_equal_point_point_distances3(self, name, workplane, a, b, c, d).handle
    }

    /// Retain [`SketchConstraintKind::ProjectedPointLineDistance`] and return its source handle.
    /// The supporting direction must have positive squared length at replay.
    pub fn add_projected_point_line_distance(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        distance: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_point_line_distance(self, name, workplane, point, line, distance).handle
    }

    /// Retain [`SketchConstraintKind::ProjectedPointLineDistanceRange`] and return its source handle.
    /// An unrestricted range retains its source references without a metric row.
    pub fn add_projected_point_line_distance_range(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        lower: Option<Real>,
        upper: Option<Real>,
    ) -> SketchConstraintHandle {
        distance::projected_point_line_distance_range(
            self, name, workplane, point, line, lower, upper,
        )
        .handle
    }

    /// Equate the projected lengths of two spatial segments. Replay checks the shared unit frame and
    /// compares the squared UV displacements, including zero lengths.
    pub fn add_projected_equal_length_lines3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_equal_length_lines3(self, name, workplane, a, b).handle
    }

    /// Compare a spatial segment’s projected length with the magnitude of a planar circle or arc’s
    /// radius. Replay checks the unit frame and squared values. The relation only consumes the radius
    /// from the curve.
    pub fn add_projected_line_radius_equality3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        line: SketchEntityHandle,
        curve: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_line_radius_equality3(self, name, workplane, line, curve).handle
    }

    /// Bound the UV length of a spatial segment. Lowering validates structural bound signs and order
    /// before emitting a unit-frame equality and inclusive squared inequalities. An unrestricted range
    /// validates the frame and segment references.
    pub fn add_projected_line_length_range3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        line: SketchEntityHandle,
        lower: Option<Real>,
        upper: Option<Real>,
    ) -> SketchConstraintHandle {
        distance::projected_line_length_range3(self, name, workplane, line, lower, upper).handle
    }

    /// Retain the ratio of two projected segment lengths. See
    /// [`SketchConstraintKind::ProjectedLengthRatioLines3`] for the replay equations and domain.
    pub fn add_projected_length_ratio_lines3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        numerator: Real,
        denominator: Real,
    ) -> SketchConstraintHandle {
        distance::projected_length_ratio_lines3(self, name, workplane, a, b, numerator, denominator)
            .handle
    }

    /// Retain the ratio of two projected point-pair distances. See
    /// [`SketchConstraintKind::ProjectedPointDistanceRatio3`] for the replay equations and
    /// domain.
    pub fn add_projected_point_distance_ratio3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        first: (SketchEntityHandle, SketchEntityHandle),
        second: (SketchEntityHandle, SketchEntityHandle),
        numerator: Real,
        denominator: Real,
    ) -> SketchConstraintHandle {
        distance::projected_point_distance_ratio3(
            self,
            name,
            workplane,
            first,
            second,
            numerator,
            denominator,
        )
        .handle
    }

    /// Equate the squared endpoint displacements of two planar segments. Two zero-length segments
    /// satisfy this metric row.
    pub fn add_equal_length_lines2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::equal_length_lines2(self, name, a, b).handle
    }

    /// Retain the ratio of two planar segment lengths. See
    /// [`SketchConstraintKind::LengthRatioLines2`] for the replay equations and domain.
    pub fn add_length_ratio_lines2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        numerator: Real,
        denominator: Real,
    ) -> SketchConstraintHandle {
        distance::length_ratio_lines2(self, name, a, b, numerator, denominator).handle
    }

    /// Retain the ordered difference of two planar segment lengths. See
    /// [`SketchConstraintKind::LengthDifferenceLines2`] for the replay equations and domain.
    pub fn add_length_difference_lines2(
        &mut self,
        name: impl Into<String>,
        longer: SketchEntityHandle,
        shorter: SketchEntityHandle,
        difference: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::length_difference_lines2(self, name, longer, shorter, difference).handle
    }

    /// Add a retained relation equating a 2D line length to a circular minor
    /// arc length.
    ///
    /// Replay checks endpoint incidence, squared segment length against squared minor-arc length,
    /// and positivity of the original radius.
    pub fn add_equal_line_arc_length2(
        &mut self,
        name: impl Into<String>,
        line: SketchEntityHandle,
        arc: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::equal_line_arc_length2(self, name, line, arc).handle
    }

    /// Add a retained relation equating a 2D line length to an explicit
    /// circular arc sweep length. Candidate replay checks both endpoints against
    /// the positive radius and applies the orientation test of [`SketchArcLengthSweep`].
    pub fn add_equal_line_arc_sweep_length2(
        &mut self,
        name: impl Into<String>,
        line: SketchEntityHandle,
        arc: SketchEntityHandle,
        sweep: SketchArcLengthSweep,
    ) -> SketchConstraintHandle {
        distance::equal_line_arc_sweep_length2(self, name, line, arc, sweep).handle
    }

    /// Add a retained relation equating a projected 3D line length to an
    /// explicit circular arc sweep length. The arc is expressed in workplane
    /// coordinates. Replay checks the unit frame and measures the component of
    /// the segment parallel to that plane.
    pub fn add_projected_equal_line_arc_sweep_length3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        line: SketchEntityHandle,
        arc: SketchEntityHandle,
        sweep: SketchArcLengthSweep,
    ) -> SketchConstraintHandle {
        distance::projected_equal_line_arc_sweep_length3(self, name, workplane, line, arc, sweep)
            .handle
    }

    /// Retain [`SketchConstraintKind::PointLineDistance2`] and return its source handle.
    /// Both sides of the infinite supporting line use the same nonnegative target.
    pub fn add_point_line_distance2(
        &mut self,
        name: impl Into<String>,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        distance: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::point_line_distance2(self, name, point, line, distance).handle
    }

    /// Retain [`SketchConstraintKind::EqualLengthPointLineDistance2`] and return its source handle.
    /// The supporting direction must have positive squared length at replay.
    pub fn add_equal_length_point_line_distance2(
        &mut self,
        name: impl Into<String>,
        length_line: SketchEntityHandle,
        point: SketchEntityHandle,
        distance_line: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::equal_length_point_line_distance2(self, name, length_line, point, distance_line)
            .handle
    }

    /// Retain [`SketchConstraintKind::EqualPointLineDistances2`] and return its source handle.
    /// Both supporting directions must have positive squared length at replay.
    pub fn add_equal_point_line_distances2(
        &mut self,
        name: impl Into<String>,
        a_point: SketchEntityHandle,
        a_line: SketchEntityHandle,
        b_point: SketchEntityHandle,
        b_line: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::equal_point_line_distances2(self, name, a_point, a_line, b_point, b_line).handle
    }

    /// Equate the signed radius parameters of two planar circles or arcs. The row subtracts the
    /// parameters directly. Radius domains and arc endpoint incidence are separate obligations.
    pub fn add_equal_radius2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::equal_radius2(self, name, a, b).handle
    }

    /// Equate the two center coordinates of planar circles or arcs. Each coordinate has its own row.
    /// The radii and selected arcs are unconstrained by this relation.
    pub fn add_concentric2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::concentric2(self, name, a, b).handle
    }

    /// Equate the UV projection of a spatial point to a planar circle or arc center. Replay checks
    /// the unit workplane and each projected coordinate. The point may lie off the workplane.
    pub fn add_projected_point_concentric3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        curve: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_point_concentric3(self, name, workplane, point, curve).handle
    }

    /// Equate the y coordinates of a planar segment’s endpoints. Collapsed segments satisfy the
    /// coordinate equation. Construction preflight checks degeneracy separately.
    pub fn add_horizontal(
        &mut self,
        name: impl Into<String>,
        line: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::horizontal(self, name, line).handle
    }

    /// Equate the x coordinates of a planar segment’s endpoints. Collapsed segments satisfy the
    /// coordinate equation. Construction preflight checks degeneracy separately.
    pub fn add_vertical(
        &mut self,
        name: impl Into<String>,
        line: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::vertical(self, name, line).handle
    }

    /// Parallel planar lines have zero direction cross product. Each candidate must also
    /// prove that both segment directions have positive squared length.
    pub fn add_parallel_lines2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::parallel_lines2(self, name, a, b).handle
    }

    /// Perpendicular planar lines have zero direction dot product. Each candidate must also
    /// prove that both segment directions have positive squared length.
    pub fn add_perpendicular_lines2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::perpendicular_lines2(self, name, a, b).handle
    }

    /// Equally oriented planar lines have zero direction cross product and strictly positive
    /// dot product. Either collapsed segment fails the orientation test.
    pub fn add_same_direction_lines2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::same_direction_lines2(self, name, a, b).handle
    }

    /// Compare two oriented tangent carriers by zero cross product and strictly positive dot
    /// product. Endpoint coincidence requires a separate constraint.
    pub fn add_tangent_same_direction_lines2(
        &mut self,
        name: impl Into<String>,
        candidate: SketchEntityHandle,
        target: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        tangency::tangent_same_direction_lines2(self, name, candidate, target).handle
    }

    /// Constrain the selected endpoints to coincide on the circle of the given positive radius.
    /// The direction from the selected line endpoint toward its opposite endpoint must be perpendicular
    /// to the radial vector and strictly on the requested clockwise or counterclockwise branch.
    pub fn add_arc_line_tangent2(
        &mut self,
        name: impl Into<String>,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
        orientation: SketchTangentOrientation,
    ) -> SketchConstraintHandle {
        tangency::arc_line_tangent2(
            self,
            name,
            arc,
            arc_endpoint,
            line,
            line_endpoint,
            orientation,
        )
        .handle
    }

    /// Project the selected spatial endpoint and its direction toward the opposite endpoint into
    /// a unit workplane. Apply the planar arc-line contact tests in that frame. A segment normal
    /// to the workplane has no projected tangent.
    #[allow(clippy::too_many_arguments)]
    pub fn add_projected_arc_line_tangent3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
        orientation: SketchTangentOrientation,
    ) -> SketchConstraintHandle {
        tangency::projected_arc_line_tangent3(
            self,
            name,
            workplane,
            arc,
            arc_endpoint,
            line,
            line_endpoint,
            orientation,
        )
        .handle
    }

    /// In a unit workplane, compare the projected cubic point and derivative at the supplied parameter
    /// with the selected planar arc endpoint. Require a positive radius and a strictly oriented
    /// perpendicular derivative. A derivative normal to the plane fails.
    #[allow(clippy::too_many_arguments)]
    pub fn add_projected_arc_cubic_curve_tangent3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        orientation: SketchTangentOrientation,
    ) -> SketchConstraintHandle {
        tangency::projected_arc_cubic_curve_tangent3(
            self,
            name,
            workplane,
            arc,
            arc_endpoint,
            cubic,
            parameter,
            orientation,
        )
        .handle
    }

    /// Require regular oriented contact between the projected cubic and the selected positive-radius
    /// arc. For projected position B and planar circle center C, the additional equation is
    /// `B′·B′ + (B − C)·B″ = 0` at the retained parameter.
    #[allow(clippy::too_many_arguments)]
    pub fn add_projected_arc_cubic_curve_second_order_contact3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        orientation: SketchTangentOrientation,
    ) -> SketchConstraintHandle {
        tangency::projected_arc_cubic_curve_second_order_contact3(
            self,
            name,
            workplane,
            arc,
            arc_endpoint,
            cubic,
            parameter,
            orientation,
        )
        .handle
    }

    /// Retain the ordered difference of two projected segment lengths. See
    /// [`SketchConstraintKind::ProjectedLengthDifferenceLines3`] for the replay equations and
    /// domain.
    pub fn add_projected_length_difference_lines3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        longer: SketchEntityHandle,
        shorter: SketchEntityHandle,
        difference: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_length_difference_lines3(
            self, name, workplane, longer, shorter, difference,
        )
        .handle
    }

    /// Retain the ordered difference of two projected point-pair distances. See
    /// [`SketchConstraintKind::ProjectedPointDistanceDifference3`] for the replay equations and
    /// domain.
    pub fn add_projected_point_distance_difference3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        longer: (SketchEntityHandle, SketchEntityHandle),
        shorter: (SketchEntityHandle, SketchEntityHandle),
        difference: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_point_distance_difference3(
            self, name, workplane, longer, shorter, difference,
        )
        .handle
    }

    /// Compare a projected segment length with a distance to an infinite supporting line in
    /// the same workplane. Replay requires a nonzero projected supporting direction.
    pub fn add_projected_equal_length_point_line_distance3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        length_line: SketchEntityHandle,
        point: SketchEntityHandle,
        distance_line: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_equal_length_point_line_distance3(
            self,
            name,
            workplane,
            length_line,
            point,
            distance_line,
        )
        .handle
    }

    /// Retain [`SketchConstraintKind::ProjectedEqualPointDistancePointLineDistance3`] and return its source handle.
    /// The supporting direction must have positive squared length at replay.
    pub fn add_projected_equal_point_distance_point_line_distance3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_equal_point_distance_point_line_distance3(
            self, name, workplane, a, b, point, line,
        )
        .handle
    }

    /// Retain [`SketchConstraintKind::ProjectedEqualPointLineDistances3`] and return its source handle.
    /// Both supporting directions must have positive squared length at replay.
    pub fn add_projected_equal_point_line_distances3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a_point: SketchEntityHandle,
        a_line: SketchEntityHandle,
        b_point: SketchEntityHandle,
        b_line: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_equal_point_line_distances3(
            self, name, workplane, a_point, a_line, b_point, b_line,
        )
        .handle
    }

    /// Require both positive-radius arcs to share their selected endpoint and have collinear radial
    /// vectors there. The branch selects a strictly positive or strictly negative radial dot product.
    pub fn add_arc_arc_tangent2(
        &mut self,
        name: impl Into<String>,
        first: SketchEntityHandle,
        first_endpoint: SketchArcEndpoint,
        second: SketchEntityHandle,
        second_endpoint: SketchArcEndpoint,
        branch: SketchArcTangencyBranch,
    ) -> SketchConstraintHandle {
        tangency::arc_arc_tangent2(
            self,
            name,
            first,
            first_endpoint,
            second,
            second_endpoint,
            branch,
        )
        .handle
    }

    /// At the supplied parameter require the cubic point to coincide with the selected arc endpoint
    /// on a circle of positive radius. The derivative must be perpendicular to the radial vector
    /// with the strictly signed cross product chosen by the orientation.
    /// To restrict the cubic to its authored span, use [`Self::add_parameter_range`] with bounds 0 and 1.
    pub fn add_arc_cubic_tangent2(
        &mut self,
        name: impl Into<String>,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        orientation: SketchTangentOrientation,
    ) -> SketchConstraintHandle {
        tangency::arc_cubic_tangent2(self, name, arc, arc_endpoint, cubic, parameter, orientation)
            .handle
    }

    /// Require oriented arc-cubic tangency at the supplied parameter and a zero second derivative
    /// of squared circle incidence. The row uses half that derivative at the supplied
    /// polynomial parameter. Positive radius and strict orientation enforce regular contact.
    /// Constrain the parameter separately when contact must lie on the finite Bézier span.
    pub fn add_arc_cubic_second_order_contact2(
        &mut self,
        name: impl Into<String>,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        orientation: SketchTangentOrientation,
    ) -> SketchConstraintHandle {
        tangency::arc_cubic_second_order_contact2(
            self,
            name,
            arc,
            arc_endpoint,
            cubic,
            parameter,
            orientation,
        )
        .handle
    }

    /// Constrain the selected line endpoint to the cubic point at the retained parameter.
    ///
    /// See [`SketchConstraintKind::CubicLineTangent2`] for the replay equations.
    pub fn add_cubic_line_tangent2(
        &mut self,
        name: impl Into<String>,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
    ) -> SketchConstraintHandle {
        tangency::cubic_line_tangent2(self, name, cubic, parameter, line, line_endpoint).handle
    }

    /// Require oriented G1 contact at the retained parameters of two planar cubics.
    ///
    /// See [`SketchConstraintKind::CubicCubicTangent2`] for the replay equations.
    pub fn add_cubic_cubic_tangent2(
        &mut self,
        name: impl Into<String>,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
    ) -> SketchConstraintHandle {
        tangency::cubic_cubic_tangent2(self, name, first, first_parameter, second, second_parameter)
            .handle
    }

    /// Require oriented G1 contact and equal signed curvature between two planar cubics.
    ///
    /// See [`SketchConstraintKind::CubicCubicG2Continuity2`] for the replay equations.
    pub fn add_cubic_cubic_g2_continuity2(
        &mut self,
        name: impl Into<String>,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
    ) -> SketchConstraintHandle {
        tangency::cubic_cubic_g2_continuity2(
            self,
            name,
            first,
            first_parameter,
            second,
            second_parameter,
        )
        .handle
    }

    /// Require equal parameterized jets at the retained parameters of two planar cubics.
    ///
    /// See [`SketchConstraintKind::CubicCubicC2Continuity2`] for the replay equations.
    pub fn add_cubic_cubic_c2_continuity2(
        &mut self,
        name: impl Into<String>,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
    ) -> SketchConstraintHandle {
        tangency::cubic_cubic_c2_continuity2(
            self,
            name,
            first,
            first_parameter,
            second,
            second_parameter,
        )
        .handle
    }

    /// Require equal unsigned angles in [0, π] between two ordered pairs of planar line directions.
    ///
    /// See [`SketchConstraintKind::EqualAngleLines2`] for the candidate proof.
    pub fn add_equal_angle_lines2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        c: SketchEntityHandle,
        d: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        angle::equal_angle_lines2(self, name, a, b, c, d).handle
    }

    /// Require the same oriented turn modulo 2π between two ordered pairs of planar lines.
    ///
    /// See [`SketchConstraintKind::EqualOrientedAngleLines2`] for the candidate proof.
    pub fn add_equal_oriented_angle_lines2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        c: SketchEntityHandle,
        d: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        angle::equal_oriented_angle_lines2(self, name, a, b, c, d).handle
    }

    /// Require equal oriented turns after projecting four spatial lines into one workplane.
    ///
    /// See [`SketchConstraintKind::ProjectedEqualOrientedAngleLines3`] for the candidate proof.
    pub fn add_projected_equal_oriented_angle_lines3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        c: SketchEntityHandle,
        d: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        angle::projected_equal_oriented_angle_lines3(self, name, workplane, a, b, c, d).handle
    }

    /// Parallelism in the workplane requires a unit frame, zero projected cross product and
    /// positive squared length for each projected direction. A segment normal to the plane fails.
    pub fn add_projected_parallel_lines3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::projected_parallel_lines3(self, name, workplane, a, b).handle
    }

    /// Perpendicularity in the workplane requires a unit frame, zero projected dot product and
    /// positive squared length for each projected direction. A segment normal to the plane fails.
    pub fn add_projected_perpendicular_lines3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::projected_perpendicular_lines3(self, name, workplane, a, b).handle
    }

    /// Require a unit workplane frame, zero projected cross product and strictly positive
    /// projected dot product. A vanished or oppositely oriented projection fails.
    pub fn add_projected_same_direction_lines3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::projected_same_direction_lines3(self, name, workplane, a, b).handle
    }

    /// Constrain a planar point to the midpoint of two endpoints.
    ///
    /// See [`SketchConstraintKind::AtMidpoint2`] for the replay equations.
    pub fn add_at_midpoint2(
        &mut self,
        name: impl Into<String>,
        point: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        symmetry::at_midpoint2(self, name, point, a, b).handle
    }

    /// Reflect two planar points across the horizontal line at the supplied exact height.
    ///
    /// See [`SketchConstraintKind::SymmetricHorizontal2`] for the replay equations.
    pub fn add_symmetric_horizontal2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        axis_y: Real,
    ) -> SketchConstraintHandle {
        symmetry::symmetric_horizontal2(self, name, a, b, axis_y).handle
    }

    /// Reflect two planar points across the vertical line at the supplied exact x coordinate.
    ///
    /// See [`SketchConstraintKind::SymmetricVertical2`] for the replay equations.
    pub fn add_symmetric_vertical2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        axis_x: Real,
    ) -> SketchConstraintHandle {
        symmetry::symmetric_vertical2(self, name, a, b, axis_x).handle
    }

    /// Require two planar points to be mirror images across the supporting line of a segment.
    ///
    /// See [`SketchConstraintKind::SymmetricLine2`] for the replay equations.
    pub fn add_symmetric_line2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        axis: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        symmetry::symmetric_line2(self, name, a, b, axis).handle
    }

    /// Require two spatial points to project to mirror images in a retained workplane.
    ///
    /// See [`SketchConstraintKind::ProjectedSymmetricLine3`] for the replay equations.
    pub fn add_projected_symmetric_line3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        axis: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        symmetry::projected_symmetric_line3(self, name, workplane, a, b, axis).handle
    }

    /// Require two spatial points to be mirror images across a retained workplane.
    ///
    /// See [`SketchConstraintKind::SymmetricWorkplane3`] for the replay equations.
    pub fn add_symmetric_workplane3(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        workplane: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        symmetry::symmetric_workplane3(self, name, a, b, workplane).handle
    }

    /// Require the distance between a planar point and circle center to equal the retained radius.
    ///
    /// See [`SketchConstraintKind::PointOnCircle`] for the domain and proof rows.
    pub fn add_point_on_circle(
        &mut self,
        name: impl Into<String>,
        point: SketchEntityHandle,
        circle: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        incidence::point_on_circle(self, name, point, circle).handle
    }

    /// Require the planar point to lie on the selected oriented arc. See
    /// [the sweep and endpoint conditions](SketchConstraintKind::PointOnArc2).
    pub fn add_point_on_arc2(
        &mut self,
        name: impl Into<String>,
        point: SketchEntityHandle,
        arc: SketchEntityHandle,
        sweep: SketchArcPointSweep,
    ) -> SketchConstraintHandle {
        incidence::point_on_arc2(self, name, point, arc, sweep).handle
    }

    /// Require a spatial point’s workplane projection to lie on a planar circle.
    ///
    /// See [`SketchConstraintKind::ProjectedPointOnCircle3`] for the domain and proof rows.
    pub fn add_projected_point_on_circle3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        circle: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        incidence::projected_point_on_circle3(self, name, workplane, point, circle).handle
    }

    /// Require the infinite line through the projected spatial endpoints to touch a planar
    /// circle. Its contact may lie beyond either endpoint. Replay checks the workplane’s
    /// unit quaternion, the distance equation, a nonzero projected direction and a positive radius.
    pub fn add_projected_line_circle_tangent3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        line: SketchEntityHandle,
        circle: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        tangency::projected_line_circle_tangent3(self, name, workplane, line, circle).handle
    }

    /// Add a retained 2D circle/circle tangent relation.
    ///
    /// Replay requires positive radii. The internal branch also excludes coincident centers.
    pub fn add_circle_circle_tangent2(
        &mut self,
        name: impl Into<String>,
        first: SketchEntityHandle,
        second: SketchEntityHandle,
        branch: SketchCircleTangencyBranch,
    ) -> SketchConstraintHandle {
        tangency::circle_circle_tangent2(self, name, first, second, branch).handle
    }

    /// Project the spatial point into the workplane and test the selected planar arc.
    /// See [the frame and sweep conditions](SketchConstraintKind::ProjectedPointOnArc3).
    pub fn add_projected_point_on_arc3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        arc: SketchEntityHandle,
        sweep: SketchArcPointSweep,
    ) -> SketchConstraintHandle {
        incidence::projected_point_on_arc3(self, name, workplane, point, arc, sweep).handle
    }

    /// Require incidence on the infinite line through two distinct planar endpoints. See
    /// [the constraint](SketchConstraintKind::PointOnLine2) for its replay conditions.
    pub fn add_point_on_line2(
        &mut self,
        name: impl Into<String>,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        incidence::point_on_line2(self, name, point, line).handle
    }

    /// Require supporting-line incidence in a unit workplane. The line must have distinct
    /// projected endpoints. See [the constraint](SketchConstraintKind::ProjectedPointOnLine3).
    pub fn add_projected_point_on_line3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        incidence::projected_point_on_line3(self, name, workplane, point, line).handle
    }

    /// Retain a [cubic incidence constraint](SketchConstraintKind::PointOnCubic2) and return its source handle.
    pub fn add_point_on_cubic2(
        &mut self,
        name: impl Into<String>,
        point: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
    ) -> SketchConstraintHandle {
        incidence::point_on_cubic2(self, name, point, cubic, parameter).handle
    }

    /// Retain a [cubic incidence constraint](SketchConstraintKind::ProjectedPointOnCubic3) and return its source handle.
    pub fn add_projected_point_on_cubic3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
    ) -> SketchConstraintHandle {
        incidence::projected_point_on_cubic3(self, name, workplane, point, cubic, parameter).handle
    }

    /// Retain a [cubic incidence constraint](SketchConstraintKind::ProjectedPointOnCubicCurve3) and return its source handle.
    pub fn add_projected_point_on_cubic_curve3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
    ) -> SketchConstraintHandle {
        incidence::projected_point_on_cubic_curve3(self, name, workplane, point, cubic, parameter)
            .handle
    }

    /// Constrain a projected line endpoint and outgoing direction against a planar cubic.
    ///
    /// See [`SketchConstraintKind::ProjectedCubicLineTangent3`] for the replay equations.
    pub fn add_projected_cubic_line_tangent3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
    ) -> SketchConstraintHandle {
        tangency::projected_cubic_line_tangent3(
            self,
            name,
            workplane,
            cubic,
            parameter,
            line,
            line_endpoint,
        )
        .handle
    }

    /// Constrain a spatial cubic and a selected line endpoint in workplane coordinates.
    ///
    /// See [`SketchConstraintKind::ProjectedCubicCurveLineTangent3`] for the replay equations.
    pub fn add_projected_cubic_curve_line_tangent3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
    ) -> SketchConstraintHandle {
        tangency::projected_cubic_curve_line_tangent3(
            self,
            name,
            workplane,
            cubic,
            parameter,
            line,
            line_endpoint,
        )
        .handle
    }

    /// Require oriented G1 contact between two projected spatial cubics.
    ///
    /// See [`SketchConstraintKind::ProjectedCubicCurveCubicCurveTangent3`] for the replay equations.
    pub fn add_projected_cubic_curve_cubic_curve_tangent3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
    ) -> SketchConstraintHandle {
        tangency::projected_cubic_curve_cubic_curve_tangent3(
            self,
            name,
            workplane,
            first,
            first_parameter,
            second,
            second_parameter,
        )
        .handle
    }

    /// Require parametric C2 contact between two projected spatial cubics.
    ///
    /// See [`SketchConstraintKind::ProjectedCubicCurveCubicCurveC2Continuity3`] for the replay equations.
    pub fn add_projected_cubic_curve_cubic_curve_c2_continuity3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
    ) -> SketchConstraintHandle {
        tangency::projected_cubic_curve_cubic_curve_c2_continuity3(
            self,
            name,
            workplane,
            first,
            first_parameter,
            second,
            second_parameter,
        )
        .handle
    }

    /// Require regular oriented G2 contact between two projected spatial cubics.
    ///
    /// See [`SketchConstraintKind::ProjectedCubicCurveCubicCurveG2Continuity3`] for the replay equations.
    pub fn add_projected_cubic_curve_cubic_curve_g2_continuity3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
    ) -> SketchConstraintHandle {
        tangency::projected_cubic_curve_cubic_curve_g2_continuity3(
            self,
            name,
            workplane,
            first,
            first_parameter,
            second,
            second_parameter,
        )
        .handle
    }

    /// Retain an inclusive [candidate range](SketchConstraintKind::ParameterRange) and return its handle.
    pub fn add_parameter_range(
        &mut self,
        name: impl Into<String>,
        parameter: SketchParameterHandle,
        lower: Option<Real>,
        upper: Option<Real>,
    ) -> SketchConstraintHandle {
        ranges::parameter_range(self, name, parameter, lower, upper).handle
    }

    /// Retain the candidate inequality `upper - lower >= 0` and return its handle.
    pub fn add_parameter_ordering(
        &mut self,
        name: impl Into<String>,
        lower: SketchParameterHandle,
        upper: SketchParameterHandle,
    ) -> SketchConstraintHandle {
        ranges::parameter_ordering(self, name, lower, upper).handle
    }

    /// Retain a [minimum separation](SketchConstraintKind::ParameterMargin) and return its handle.
    pub fn add_parameter_margin(
        &mut self,
        name: impl Into<String>,
        lower: SketchParameterHandle,
        upper: SketchParameterHandle,
        margin: Real,
    ) -> SketchConstraintHandle {
        ranges::parameter_margin(self, name, lower, upper, margin).handle
    }

    /// Bias one parameter toward its target with a weighted soft residual. Exact replay
    /// checks the unweighted difference as described in [the objective](SketchConstraintKind::StayNearParameter).
    pub fn add_stay_near_parameter(
        &mut self,
        name: impl Into<String>,
        parameter: SketchParameterHandle,
        target: Real,
        weight: Real,
    ) -> SketchConstraintHandle {
        objective::stay_near_parameter(self, name, parameter, target, weight).handle
    }

    /// Append a source constraint and return its stable index. A reference constraint produces
    /// a diagnostic row. For a driving constraint, lowering copies `active` to its residuals
    /// and resolves the operands required by its kind. See [batch capacity](Self::check_capacity).
    pub fn add_constraint(
        &mut self,
        name: impl Into<String>,
        kind: SketchConstraintKind,
        reference: bool,
        active: bool,
    ) -> SketchConstraintHandle {
        let handle = SketchConstraintHandle(
            HandleCapacityError::Constraints
                .index(self.constraints.len())
                .expect("sketch constraint handle space exhausted"),
        );
        self.constraints.push(SketchConstraint {
            handle,
            group: None,
            name: name.into(),
            reference,
            active,
            kind,
            metadata: SketchRoundTripMetadata::default(),
        });
        handle
    }

    /// Replace the metadata for an existing constraint, returning false for an unknown handle.
    /// Assigning [the reference-dimension role](SketchRoundTripRole::ReferenceDimension) sets
    /// the constraint's reference flag. Later metadata replacements preserve that flag.
    pub fn set_constraint_metadata(
        &mut self,
        handle: SketchConstraintHandle,
        metadata: SketchRoundTripMetadata,
    ) -> bool {
        let Some(constraint) = self.constraints.get_mut(handle.0 as usize) else {
            return false;
        };
        if metadata.role == SketchRoundTripRole::ReferenceDimension {
            constraint.reference = true;
        }
        constraint.metadata = metadata;
        true
    }

    /// Lower the semantic sketch layer into a generic residual [`Problem`].
    ///
    /// Parameters become generic variables in handle order, with their initial values
    /// and fixed flags. Each constraint contributes equations, inequalities or diagnostic
    /// records. Parameter-domain obligations remain on the sketch for construction preflight.
    /// To enforce a bound at candidate replay, add an explicit [range](Self::add_parameter_range).
    /// Inspect the source rows for lowering failures before interpreting the active residuals.
    pub fn lower_to_problem(&self) -> SketchLoweringReport {
        let mut problem = Problem::default();
        for parameter in &self.parameters {
            let id = problem.add_variable(parameter.name.clone(), parameter.value.clone());
            debug_assert_eq!(id, VariableId(parameter.handle.0));
            if let Some(variable) = problem.variables.last_mut() {
                variable.fixed = parameter.fixed;
            }
        }

        let mut rows = Vec::new();
        for constraint in &self.constraints {
            self.lower_constraint(constraint, &mut problem, &mut rows);
        }
        SketchLoweringReport { problem, rows }
    }

    /// Return retained residual forms for a high-level sketch constraint.
    ///
    /// Proof expressions include geometric equations and their domain guards.
    /// Some families also expose proposal residuals, such as a signed distance
    /// or an unsigned angle evaluated with inverse cosine. Use
    /// [`Self::lower_to_problem`] for executable row comparisons and candidate
    /// replay. Filtering to [`SketchResidualFormRole::ExactProof`] preserves
    /// solver row order. Inactive driving constraints still expose their forms.
    /// The unweighted residual of a soft objective must vanish for exact replay.
    ///
    /// A reference constraint returns before inspecting its operands. A parameter,
    /// distance or length range with neither bound validates its operands before returning
    /// [`SketchResidualFormsStatus::ReferenceOnly`].
    ///
    /// An upper bound requires a nonpositive residual. Here the expression
    /// is generated successfully and its positive value violates the bound.
    ///
    /// ```
    /// use hypersolve::{SketchResidualFormKind, SketchResidualFormsStatus, SketchSolveProblem};
    ///
    /// let mut sketch = SketchSolveProblem::new();
    /// let t = sketch.add_parameter("t", 3.into());
    /// let range = sketch.add_parameter_range("cap", t, None, Some(2.into()));
    /// let report = sketch.residual_forms_for_constraint(range);
    /// assert_eq!(report.status, SketchResidualFormsStatus::Generated);
    /// assert_eq!(report.forms.len(), 1);
    /// assert_eq!(report.forms[0].kind, SketchResidualFormKind::ParameterUpperBound);
    /// let problem = sketch.lower_to_problem().problem;
    /// let context = hypersolve::context_from_problem(&problem);
    /// let value = report.forms[0].residual.eval_real(context.bindings()).unwrap();
    /// assert_eq!(value, hyperreal::Real::from(1));
    /// assert!(hypersolve::certify_candidate(&problem.analyze(), &context).has_certified_violation());
    /// ```
    pub fn residual_forms_for_constraint(
        &self,
        handle: SketchConstraintHandle,
    ) -> SketchResidualFormsReport {
        let Some(constraint) = self.constraints.get(handle.0 as usize) else {
            return SketchResidualFormsReport {
                constraint: handle,
                status: SketchResidualFormsStatus::MissingConstraint(handle),
                forms: Vec::new(),
                diagnostics: Vec::new(),
            };
        };
        if constraint.reference {
            return SketchResidualFormsReport {
                constraint: handle,
                status: SketchResidualFormsStatus::ReferenceOnly,
                forms: Vec::new(),
                diagnostics: Vec::new(),
            };
        }

        use SketchResidualFormKind as Form;
        let proofs = |kinds: &[Form]| self.forms_from_lowering(constraint, kinds);
        match constraint.kind {
            SketchConstraintKind::PointsCoincident { .. } => {
                proofs(&[Form::CoordinateDifference; 3])
            }
            SketchConstraintKind::Horizontal { .. } | SketchConstraintKind::Vertical { .. } => {
                proofs(&[Form::CoordinateDifference])
            }
            SketchConstraintKind::EqualLengthLines2 { .. } => {
                proofs(&[Form::SquaredLineLengthEqualityPolynomial])
            }
            SketchConstraintKind::LengthRatioLines2 { .. } => proofs(&[
                Form::SquaredLineLengthRatioPolynomial,
                Form::PositiveDenominatorLengthSquared,
            ]),
            SketchConstraintKind::LengthDifferenceLines2 { .. } => proofs(&[
                Form::SquaredLineLengthDifferencePolynomial,
                Form::LineLengthDifferenceBranchPredicate,
                Form::NonnegativeLengthDifference,
            ]),
            SketchConstraintKind::EqualRadius2 { .. } => proofs(&[Form::RadiusDifference]),
            SketchConstraintKind::ParallelLines2 { .. } => proofs(&[
                Form::DirectionCrossProductPolynomial,
                Form::PositiveDirectionLengthSquared,
                Form::PositiveDirectionLengthSquared,
            ]),
            SketchConstraintKind::PerpendicularLines2 { .. } => proofs(&[
                Form::DirectionDotProductPolynomial,
                Form::PositiveDirectionLengthSquared,
                Form::PositiveDirectionLengthSquared,
            ]),
            SketchConstraintKind::SameDirectionLines2 { .. } => proofs(&[
                Form::DirectionCrossProductPolynomial,
                Form::DirectionSameOrientationPredicate,
            ]),
            SketchConstraintKind::AtMidpoint2 { .. } => {
                proofs(&[Form::MidpointCoordinateDifference; 2])
            }
            SketchConstraintKind::SymmetricHorizontal2 { .. }
            | SketchConstraintKind::SymmetricVertical2 { .. } => {
                proofs(&[Form::CoordinateDifference, Form::AxisSymmetryMirrorSum])
            }
            SketchConstraintKind::SymmetricLine2 { .. } => proofs(&[
                Form::LineSymmetryMidpointOnAxisPolynomial,
                Form::LineSymmetryPerpendicularOffsetPolynomial,
                Form::PositiveDirectionLengthSquared,
            ]),
            SketchConstraintKind::ParameterRange { lower: None, .. } => {
                proofs(&[Form::ParameterUpperBound])
            }
            SketchConstraintKind::ParameterRange { .. } => {
                proofs(&[Form::ParameterLowerBound, Form::ParameterUpperBound])
            }
            SketchConstraintKind::ParameterOrdering { .. } => proofs(&[Form::ParameterOrdering]),
            SketchConstraintKind::ParameterMargin { .. } => proofs(&[Form::ParameterMargin]),
            SketchConstraintKind::StayNearParameter { .. } => proofs(&[Form::StayNearParameter]),
            SketchConstraintKind::PointPointDistance { a, b, distance } => {
                let mut diagnostics = Vec::new();
                let (Some(a), Some(b), Some(distance)) = (
                    self.point_coordinates(a, constraint, &mut diagnostics),
                    self.point_coordinates(b, constraint, &mut diagnostics),
                    self.distance_expr(distance, constraint, &mut diagnostics),
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                if a.len() != b.len() {
                    diagnostics.push(wrong_entity_row(
                        constraint,
                        b.handle,
                        "matching point dimension",
                    ));
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                }
                let distance_squared = squared_distance(&a.exprs, &b.exprs);
                let squared = distance_squared.clone() - distance.clone() * distance.clone();
                let true_distance = distance_squared.sqrt() - distance;
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredDistancePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::SquaredDistance),
                            residual: squared,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::TrueDistanceProposal,
                            role: SketchResidualFormRole::ProposalOnly,
                            strategy: None,
                            residual: true_distance,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::PointPointDistanceRange {
                a,
                b,
                ref lower,
                ref upper,
            } => {
                let mut diagnostics = Vec::new();
                let Some(residuals) = self.point_distance_range_residuals(
                    constraint,
                    a,
                    b,
                    lower.as_ref(),
                    upper.as_ref(),
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport::validation_failure(handle, diagnostics);
                };
                let mut forms = Vec::new();
                for (residual, kind) in residuals.into_iter().zip([
                    SketchResidualFormKind::SquaredDistanceLowerBound,
                    SketchResidualFormKind::SquaredDistanceUpperBound,
                ]) {
                    if let Some(residual) = residual {
                        forms.push(SketchResidualForm {
                            kind,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::BoundedSquaredDistance),
                            residual,
                        });
                    }
                }
                let status = if forms.is_empty() {
                    SketchResidualFormsStatus::ReferenceOnly
                } else {
                    SketchResidualFormsStatus::Generated
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointPointDistance {
                workplane,
                a,
                b,
                distance,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_point_distance_exprs(
                    workplane,
                    a,
                    b,
                    distance,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let unit_guard = unit_quaternion_residual(&parts.quaternion);
                let squared = parts.projected_squared.clone()
                    - parts.distance.clone() * parts.distance.clone();
                let true_distance = parts.projected_squared.sqrt() - parts.distance;
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_guard,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredProjectedDistancePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::SquaredProjectedDistance),
                            residual: squared,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::TrueProjectedDistanceProposal,
                            role: SketchResidualFormRole::ProposalOnly,
                            strategy: None,
                            residual: true_distance,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointRadiusEquality3 {
                workplane,
                a,
                b,
                curve,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_point_radius_equality_exprs(
                    workplane,
                    a,
                    b,
                    curve,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind:
                                SketchResidualFormKind::SquaredProjectedPointRadiusEqualityPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedPointRadiusEquality,
                            ),
                            residual: parts.point_squared - parts.radius.clone() * parts.radius,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointLineRadiusEquality3 {
                workplane,
                point,
                line,
                curve,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_point_line_radius_equality_exprs(
                    workplane,
                    point,
                    line,
                    curve,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredProjectedPointLineRadiusEqualityPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedPointLineRadiusEquality,
                            ),
                            residual: parts.distance_numerator
                                - parts.radius.clone()
                                    * parts.radius
                                    * parts.distance_denominator.clone(),
                        },
                        support_guard_form(parts.distance_denominator, SketchResidualStrategy::SquaredProjectedPointLineRadiusEquality),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedEqualPointPointDistances3 {
                workplane,
                a,
                b,
                c,
                d,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_equal_point_point_distances_exprs(
                    workplane,
                    [(a, b), (c, d)],
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredProjectedEqualPointPointDistancesPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedEqualPointPointDistances,
                            ),
                            residual: parts.first_squared - parts.second_squared,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointPointDistanceRange {
                workplane,
                a,
                b,
                ref lower,
                ref upper,
            } => {
                let mut diagnostics = Vec::new();
                if !validate_distance_bounds_with_strategy(
                    constraint,
                    lower.as_ref(),
                    upper.as_ref(),
                    SketchResidualStrategy::BoundedSquaredProjectedDistance,
                    &mut diagnostics,
                ) {
                    return SketchResidualFormsReport::validation_failure(handle, diagnostics);
                }
                let Some(build_parts) = self.prepare_projected_point_range(
                    workplane,
                    a,
                    b,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                if lower.is_none() && upper.is_none() {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::ReferenceOnly,
                        forms: Vec::new(),
                        diagnostics,
                    };
                }
                let parts = build_parts();
                let mut forms = vec![SketchResidualForm {
                    kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                    residual: unit_quaternion_residual(&parts.quaternion),
                }];
                if let Some(lower) = lower {
                    forms.push(SketchResidualForm {
                        kind: SketchResidualFormKind::BoundedSquaredProjectedDistancePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::BoundedSquaredProjectedDistance),
                        residual: parts.projected_squared.clone()
                            - Expr::real(lower.clone() * lower.clone()),
                    });
                }
                if let Some(upper) = upper {
                    forms.push(SketchResidualForm {
                        kind: SketchResidualFormKind::BoundedSquaredProjectedDistancePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::BoundedSquaredProjectedDistance),
                        residual: parts.projected_squared
                            - Expr::real(upper.clone() * upper.clone()),
                    });
                }
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedLineCircleTangent3 {
                workplane,
                line,
                circle,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_line_circle_tangent_exprs(
                    workplane,
                    line,
                    circle,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedLineCircleTangencyPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedLineCircleTangency),
                            residual: parts.tangency,
                        },
                        support_guard_form(
                            parts.direction_squared,
                            SketchResidualStrategy::ProjectedLineCircleTangency,
                        ),
                        positive_circle_radius_form(
                            parts.radius,
                            SketchResidualStrategy::ProjectedLineCircleTangency,
                        ),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::Concentric2 { a, b } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.concentric_exprs(a, b, constraint, &mut diagnostics) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: parts
                        .center
                        .into_iter()
                        .map(|residual| SketchResidualForm {
                            kind: SketchResidualFormKind::ConcentricCenterCoordinatePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::Concentricity),
                            residual,
                        })
                        .collect(),
                    diagnostics,
                }
            }
            SketchConstraintKind::CircleCircleTangent2 {
                first,
                second,
                branch,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.circle_circle_tangent_exprs(
                    first,
                    second,
                    branch,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let strategy = SketchResidualStrategy::CircleCircleTangency;
                let mut forms = vec![SketchResidualForm {
                    kind: SketchResidualFormKind::CircleCircleTangencyPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(strategy),
                    residual: parts.tangency,
                }];
                forms.extend(
                    parts
                        .radii
                        .map(|r| positive_circle_radius_form(r, strategy)),
                );
                if let Some(separation) = parts.internal_separation_squared {
                    forms.push(SketchResidualForm {
                        kind: SketchResidualFormKind::PositiveCenterSeparationSquared,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(strategy),
                        residual: separation,
                    });
                }
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointLineDistance {
                workplane,
                point,
                line,
                distance,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_point_line_distance_exprs(
                    workplane,
                    point,
                    line,
                    distance,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let unit_guard = unit_quaternion_residual(&parts.quaternion);
                let squared = parts.distance_numerator.clone()
                    - parts.distance.clone()
                        * parts.distance.clone()
                        * parts.distance_denominator.clone();
                let scaled_distance =
                    parts.distance.clone() * parts.distance_denominator.clone().sqrt();
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_guard,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredProjectedPointLineDistancePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedPointLineDistance,
                            ),
                            residual: squared,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedPointLineSignedDistancePositiveProposal,
                            role: SketchResidualFormRole::ProposalOnly,
                            strategy: None,
                            residual: parts.signed_cross.clone() - scaled_distance.clone(),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedPointLineSignedDistanceNegativeProposal,
                            role: SketchResidualFormRole::ProposalOnly,
                            strategy: None,
                            residual: parts.signed_cross + scaled_distance,
                        },
                        support_guard_form(parts.distance_denominator, SketchResidualStrategy::SquaredProjectedPointLineDistance),
                        SketchResidualForm {
                            kind: SketchResidualFormKind::NonnegativePointLineDistance,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::SquaredProjectedPointLineDistance),
                            residual: parts.distance,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointLineDistanceRange {
                workplane,
                point,
                line,
                ref lower,
                ref upper,
            } => {
                let mut diagnostics = Vec::new();
                if !validate_distance_bounds_with_strategy(
                    constraint,
                    lower.as_ref(),
                    upper.as_ref(),
                    SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance,
                    &mut diagnostics,
                ) {
                    return SketchResidualFormsReport::validation_failure(handle, diagnostics);
                }
                let Some(build_parts) = self.prepare_projected_point_line_range(
                    workplane,
                    point,
                    line,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                if lower.is_none() && upper.is_none() {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::ReferenceOnly,
                        forms: Vec::new(),
                        diagnostics,
                    };
                }
                let parts = build_parts();
                let mut forms = vec![SketchResidualForm {
                    kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                    residual: unit_quaternion_residual(&parts.quaternion),
                }];
                if let Some(lower) = lower {
                    forms.push(SketchResidualForm {
                        kind: SketchResidualFormKind::BoundedSquaredProjectedPointLineDistancePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(
                            SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance,
                        ),
                        residual: parts.distance_numerator.clone()
                            - Expr::real(lower.clone() * lower.clone())
                                * parts.distance_denominator.clone(),
                    });
                }
                if let Some(upper) = upper {
                    forms.push(SketchResidualForm {
                        kind: SketchResidualFormKind::BoundedSquaredProjectedPointLineDistancePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(
                            SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance,
                        ),
                        residual: parts.distance_numerator
                            - Expr::real(upper.clone() * upper.clone())
                                * parts.distance_denominator.clone(),
                    });
                }
                forms.push(support_guard_form(
                    parts.distance_denominator,
                    SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance,
                ));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointOnCircle3 {
                workplane,
                point,
                circle,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_point_circle_incidence_exprs(
                    workplane,
                    point,
                    circle,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedCircleIncidencePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedSquaredIncidence),
                            residual: parts.incidence,
                        },
                        circle_radius_form(
                            parts.radius,
                            SketchResidualStrategy::ProjectedSquaredIncidence,
                        ),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointConcentric3 {
                workplane,
                point,
                curve,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_point_concentric_exprs(
                    workplane,
                    point,
                    curve,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = vec![SketchResidualForm {
                    kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                    residual: unit_quaternion_residual(&parts.quaternion),
                }];
                forms.extend(parts.center.into_iter().map(|residual| SketchResidualForm {
                    kind: SketchResidualFormKind::ProjectedConcentricCenterCoordinatePolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ProjectedConcentricity),
                    residual,
                }));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointOnArc3 {
                workplane,
                point,
                arc,
                sweep,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_point_arc_incidence_exprs(
                    workplane,
                    point,
                    arc,
                    sweep,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = vec![
                    SketchResidualForm {
                        kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                        residual: unit_quaternion_residual(&parts.quaternion),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcIncidenceEndpointRadiusPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedPointArcIncidence),
                        residual: parts.arc.endpoint_radius[0].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcIncidenceEndpointRadiusPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedPointArcIncidence),
                        residual: parts.arc.endpoint_radius[1].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcIncidencePointRadiusPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedPointArcIncidence),
                        residual: parts.arc.point_radius,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcIncidenceSweepBranchPredicate,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedPointArcIncidence),
                        residual: parts.arc.sweep_branch,
                    },
                ];
                forms.extend(parts.arc.point_branch.into_iter().map(|residual| {
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcIncidencePointBranchPredicate,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedPointArcIncidence),
                        residual,
                    }
                }));
                forms.push(positive_arc_radius_form(
                    parts.arc.radius,
                    SketchResidualStrategy::ProjectedPointArcIncidence,
                ));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointOnLine3 {
                workplane,
                point,
                line,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_point_line_incidence_exprs(
                    workplane,
                    point,
                    line,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedPointLineIncidencePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedPointLineIncidence),
                            residual: parts.incidence,
                        },
                        direction_guard_form(
                            &parts.direction,
                            SketchResidualStrategy::ProjectedPointLineIncidence,
                        ),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedEqualLengthLines3 { workplane, a, b } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_line_length_equality_exprs(
                    workplane,
                    a,
                    b,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind:
                                SketchResidualFormKind::SquaredProjectedLineLengthEqualityPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedLineLengthEquality,
                            ),
                            residual: parts.first_squared - parts.second_squared,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedLineRadiusEquality3 {
                workplane,
                line,
                curve,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_line_radius_equality_exprs(
                    workplane,
                    line,
                    curve,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind:
                                SketchResidualFormKind::SquaredProjectedLineRadiusEqualityPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedLineRadiusEquality,
                            ),
                            residual: parts.line_squared - parts.radius.clone() * parts.radius,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedLineLengthRange3 {
                workplane,
                line,
                ref lower,
                ref upper,
            } => {
                let mut diagnostics = Vec::new();
                if !validate_distance_bounds_with_strategy(
                    constraint,
                    lower.as_ref(),
                    upper.as_ref(),
                    SketchResidualStrategy::BoundedSquaredProjectedLineLength,
                    &mut diagnostics,
                ) {
                    return SketchResidualFormsReport::validation_failure(handle, diagnostics);
                }
                let Some(build_parts) = self.prepare_projected_line_length_range(
                    workplane,
                    line,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                if lower.is_none() && upper.is_none() {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::ReferenceOnly,
                        forms: Vec::new(),
                        diagnostics,
                    };
                }
                let parts = build_parts();
                let mut forms = vec![SketchResidualForm {
                    kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                    residual: unit_quaternion_residual(&parts.quaternion),
                }];
                if let Some(lower) = lower {
                    forms.push(SketchResidualForm {
                        kind: SketchResidualFormKind::BoundedSquaredProjectedLineLengthPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::BoundedSquaredProjectedLineLength),
                        residual: parts.projected_squared.clone()
                            - Expr::real(lower.clone() * lower.clone()),
                    });
                }
                if let Some(upper) = upper {
                    forms.push(SketchResidualForm {
                        kind: SketchResidualFormKind::BoundedSquaredProjectedLineLengthPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::BoundedSquaredProjectedLineLength),
                        residual: parts.projected_squared
                            - Expr::real(upper.clone() * upper.clone()),
                    });
                }
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedLengthRatioLines3 {
                workplane,
                a,
                b,
                ref numerator,
                ref denominator,
            } => {
                let mut diagnostics = Vec::new();
                if !validate_length_ratio(
                    constraint,
                    numerator,
                    denominator,
                    SketchResidualStrategy::SquaredProjectedLineLengthRatio,
                    &mut diagnostics,
                ) {
                    return SketchResidualFormsReport::validation_failure(handle, diagnostics);
                }
                let Some(parts) = self.projected_line_length_equality_exprs(
                    workplane,
                    a,
                    b,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let numerator_squared = Expr::real(numerator.clone() * numerator.clone());
                let denominator_squared = Expr::real(denominator.clone() * denominator.clone());
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredProjectedLineLengthRatioPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::SquaredProjectedLineLengthRatio),
                            residual: parts.first_squared * denominator_squared
                                - parts.second_squared.clone() * numerator_squared,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::PositiveDenominatorLengthSquared,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::SquaredProjectedLineLengthRatio),
                            residual: parts.second_squared,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointDistanceRatio3 {
                workplane,
                a,
                b,
                c,
                d,
                ref numerator,
                ref denominator,
            } => {
                let mut diagnostics = Vec::new();
                if !validate_length_ratio(
                    constraint,
                    numerator,
                    denominator,
                    SketchResidualStrategy::SquaredProjectedPointDistanceRatio,
                    &mut diagnostics,
                ) {
                    return SketchResidualFormsReport::validation_failure(handle, diagnostics);
                }
                let Some(parts) = self.projected_equal_point_point_distances_exprs(
                    workplane,
                    [(a, b), (c, d)],
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let numerator_squared = Expr::real(numerator.clone() * numerator.clone());
                let denominator_squared = Expr::real(denominator.clone() * denominator.clone());
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind:
                                SketchResidualFormKind::SquaredProjectedPointDistanceRatioPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedPointDistanceRatio,
                            ),
                            residual: parts.first_squared * denominator_squared
                                - parts.second_squared.clone() * numerator_squared,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::PositiveDenominatorLengthSquared,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedPointDistanceRatio,
                            ),
                            residual: parts.second_squared,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedLengthDifferenceLines3 {
                workplane,
                longer,
                shorter,
                difference,
            } => {
                let mut diagnostics = Vec::new();
                let Some((parts, difference)) = self.projected_line_length_difference_exprs(
                    workplane,
                    longer,
                    shorter,
                    difference,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let difference_squared = difference.clone() * difference.clone();
                let sum_minus_difference = parts.first_squared.clone()
                    + parts.second_squared.clone()
                    - difference_squared.clone();
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredProjectedLineLengthDifferencePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedLineLengthDifference,
                            ),
                            residual: sum_minus_difference.clone() * sum_minus_difference
                                - Expr::int(4)
                                    * parts.first_squared.clone()
                                    * parts.second_squared.clone(),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedLineLengthDifferenceBranchPredicate,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedLineLengthDifference,
                            ),
                            residual: parts.first_squared - parts.second_squared - difference_squared,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::NonnegativeLengthDifference,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::SquaredProjectedLineLengthDifference),
                            residual: difference,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointDistanceDifference3 {
                workplane,
                longer_a,
                longer_b,
                shorter_a,
                shorter_b,
                difference,
            } => {
                let mut diagnostics = Vec::new();
                let Some((parts, difference)) = self.projected_point_distance_difference_exprs(
                    workplane,
                    (longer_a, longer_b),
                    (shorter_a, shorter_b),
                    difference,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let difference_squared = difference.clone() * difference.clone();
                let sum_minus_difference = parts.first_squared.clone()
                    + parts.second_squared.clone()
                    - difference_squared.clone();
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredProjectedPointDistanceDifferencePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedPointDistanceDifference,
                            ),
                            residual: sum_minus_difference.clone() * sum_minus_difference
                                - Expr::int(4)
                                    * parts.first_squared.clone()
                                    * parts.second_squared.clone(),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedPointDistanceDifferenceBranchPredicate,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedPointDistanceDifference,
                            ),
                            residual: parts.first_squared - parts.second_squared - difference_squared,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::NonnegativeLengthDifference,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::SquaredProjectedPointDistanceDifference),
                            residual: difference,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedEqualLengthPointLineDistance3 {
                workplane,
                length_line,
                point,
                distance_line,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_equal_length_point_line_distance_exprs(
                    workplane,
                    length_line,
                    point,
                    distance_line,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredProjectedLineLengthPointLineDistancePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedLineLengthPointLineDistance,
                            ),
                            residual: parts.length_squared * parts.distance_denominator.clone()
                                - parts.distance_numerator,
                        },
                        support_guard_form(
                            parts.distance_denominator,
                            SketchResidualStrategy::SquaredProjectedLineLengthPointLineDistance,
                        ),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedEqualPointDistancePointLineDistance3 {
                workplane,
                a,
                b,
                point,
                line,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_equal_point_distance_point_line_distance_exprs(
                    workplane,
                    (a, b),
                    point,
                    line,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredProjectedPointDistancePointLineDistancePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedPointDistancePointLineDistance,
                            ),
                            residual: parts.point_squared * parts.distance_denominator.clone()
                                - parts.distance_numerator,
                        },
                        support_guard_form(parts.distance_denominator, SketchResidualStrategy::SquaredProjectedPointDistancePointLineDistance),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedEqualPointLineDistances3 {
                workplane,
                a_point,
                a_line,
                b_point,
                b_line,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_equal_point_line_distances_exprs(
                    workplane,
                    [(a_point, a_line), (b_point, b_line)],
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredProjectedEqualPointLineDistancesPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::SquaredProjectedEqualPointLineDistances,
                            ),
                            residual: parts.a_numerator * parts.b_denominator.clone()
                                - parts.b_numerator * parts.a_denominator.clone(),
                        },
                        support_guard_form(parts.a_denominator, SketchResidualStrategy::SquaredProjectedEqualPointLineDistances),
                        support_guard_form(parts.b_denominator, SketchResidualStrategy::SquaredProjectedEqualPointLineDistances),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedSymmetricLine3 {
                workplane,
                a,
                b,
                axis,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_line_symmetry_exprs(
                    workplane,
                    a,
                    b,
                    axis,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedLineSymmetryMidpointOnAxisPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedLineSymmetryPolynomial),
                            residual: parts.midpoint_on_axis,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedLineSymmetryPerpendicularOffsetPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedLineSymmetryPolynomial),
                            residual: parts.perpendicular_offset,
                        },
                        direction_guard_form(&parts.axis_direction, SketchResidualStrategy::ProjectedLineSymmetryPolynomial),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::SymmetricWorkplane3 { a, b, workplane } => {
                let mut diagnostics = Vec::new();
                let Some(parts) =
                    self.workplane_symmetry_exprs(workplane, a, b, constraint, &mut diagnostics)
                else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = vec![
                    SketchResidualForm {
                        kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                        residual: parts.unit_guard,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::WorkplaneSymmetryMidpointPlanePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::WorkplaneSymmetryPolynomial),
                        residual: parts.midpoint_plane,
                    },
                ];
                forms.extend(parts.normal_offset_cross.into_iter().map(|residual| {
                    SketchResidualForm {
                        kind: SketchResidualFormKind::WorkplaneSymmetryNormalOffsetPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::WorkplaneSymmetryPolynomial),
                        residual,
                    }
                }));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::EqualLengthPointLineDistance2 {
                length_line,
                point,
                distance_line,
            } => {
                let mut diagnostics = Vec::new();
                let Some((equality, distance_denominator)) = self
                    .line_length_point_line_comparison(
                        length_line,
                        point,
                        distance_line,
                        constraint,
                        &mut diagnostics,
                    )
                else {
                    return SketchResidualFormsReport::validation_failure(handle, diagnostics);
                };
                let strategy = SketchResidualStrategy::SquaredLineLengthPointLineDistance;
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind:
                                SketchResidualFormKind::SquaredLineLengthPointLineDistancePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(strategy),
                            residual: equality,
                        },
                        support_guard_form(distance_denominator, strategy),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::EqualPointLineDistances2 {
                a_point,
                a_line,
                b_point,
                b_line,
            } => {
                let mut diagnostics = Vec::new();
                let Some((equality, a_denominator, b_denominator)) = self
                    .point_line_distance_comparison(
                        a_point,
                        a_line,
                        b_point,
                        b_line,
                        constraint,
                        &mut diagnostics,
                    )
                else {
                    return SketchResidualFormsReport::validation_failure(handle, diagnostics);
                };
                let strategy = SketchResidualStrategy::SquaredEqualPointLineDistances;
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredEqualPointLineDistancesPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(strategy),
                            residual: equality,
                        },
                        support_guard_form(a_denominator, strategy),
                        support_guard_form(b_denominator, strategy),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::PointLineDistance2 {
                point,
                line,
                distance,
            } => {
                let mut diagnostics = Vec::new();
                let (Some(point), Some((start, end)), Some(distance)) = (
                    self.point2_coordinates(point, constraint, &mut diagnostics),
                    self.line2_points(line, constraint, &mut diagnostics),
                    self.distance_expr(distance, constraint, &mut diagnostics),
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let direction = [
                    end.exprs[0].clone() - start.exprs[0].clone(),
                    end.exprs[1].clone() - start.exprs[1].clone(),
                ];
                let point_delta = [
                    point.exprs[0].clone() - start.exprs[0].clone(),
                    point.exprs[1].clone() - start.exprs[1].clone(),
                ];
                let cross = direction_cross2(&point_delta, &direction);
                let direction_norm_squared = squared_norm2(&direction);
                let scaled_distance = distance.clone() * direction_norm_squared.clone().sqrt();
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredPointLineDistancePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::SquaredPointLineDistance),
                            residual: cross.clone() * cross.clone()
                                - distance.clone()
                                    * distance.clone()
                                    * direction_norm_squared.clone(),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::PointLineSignedDistancePositiveProposal,
                            role: SketchResidualFormRole::ProposalOnly,
                            strategy: None,
                            residual: cross.clone() - scaled_distance.clone(),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::PointLineSignedDistanceNegativeProposal,
                            role: SketchResidualFormRole::ProposalOnly,
                            strategy: None,
                            residual: cross + scaled_distance,
                        },
                        support_guard_form(
                            direction_norm_squared,
                            SketchResidualStrategy::SquaredPointLineDistance,
                        ),
                        SketchResidualForm {
                            kind: SketchResidualFormKind::NonnegativePointLineDistance,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::SquaredPointLineDistance),
                            residual: distance,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::EqualLineArcLength2 { line, arc } => {
                let mut diagnostics = Vec::new();
                let Some(parts) =
                    self.line_arc_length_exprs(line, arc, constraint, &mut diagnostics)
                else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::LineArcLengthEndpointRadiusPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::LineArcLength),
                            residual: parts.endpoint_radius[0].clone(),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::LineArcLengthEndpointRadiusPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::LineArcLength),
                            residual: parts.endpoint_radius[1].clone(),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::LineArcLengthTranscendentalEquality,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::LineArcLength),
                            residual: parts.length_equality,
                        },
                        positive_arc_radius_form(
                            parts.radius,
                            SketchResidualStrategy::LineArcLength,
                        ),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::EqualLineArcSweepLength2 { line, arc, sweep } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.line_arc_sweep_length_exprs(
                    line,
                    arc,
                    sweep,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::LineArcLengthEndpointRadiusPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::LineArcSweepLength),
                            residual: parts.endpoint_radius[0].clone(),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::LineArcLengthEndpointRadiusPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::LineArcSweepLength),
                            residual: parts.endpoint_radius[1].clone(),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::LineArcSweepLengthBranchPredicate,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::LineArcSweepLength),
                            residual: parts.sweep_branch,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::LineArcSweepLengthTranscendentalEquality,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::LineArcSweepLength),
                            residual: parts.length_equality,
                        },
                        positive_arc_radius_form(
                            parts.radius,
                            SketchResidualStrategy::LineArcSweepLength,
                        ),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedEqualLineArcSweepLength3 {
                workplane,
                line,
                arc,
                sweep,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_line_arc_sweep_length_exprs(
                    workplane,
                    line,
                    arc,
                    sweep,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::LineArcLengthEndpointRadiusPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedLineArcSweepLength),
                            residual: parts.arc.endpoint_radius[0].clone(),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::LineArcLengthEndpointRadiusPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedLineArcSweepLength),
                            residual: parts.arc.endpoint_radius[1].clone(),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::LineArcSweepLengthBranchPredicate,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedLineArcSweepLength),
                            residual: parts.arc.sweep_branch,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedLineArcSweepLengthTranscendentalEquality,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedLineArcSweepLength),
                            residual: parts.arc.length_equality,
                        },
                        positive_arc_radius_form(parts.arc.radius, SketchResidualStrategy::ProjectedLineArcSweepLength),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::PointOnCircle { point, circle } => {
                let mut diagnostics = Vec::new();
                let Some((point_center_squared, radius)) =
                    self.circle_incidence_terms(point, circle, constraint, &mut diagnostics)
                else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let radius_squared = radius.clone() * radius.clone();
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredCircleIncidencePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::SquaredIncidence),
                            residual: point_center_squared.clone() - radius_squared,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::CircleRadialDistanceProposal,
                            role: SketchResidualFormRole::ProposalOnly,
                            strategy: None,
                            residual: point_center_squared.sqrt() - radius.clone(),
                        },
                        circle_radius_form(radius, SketchResidualStrategy::SquaredIncidence),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::PointOnArc2 { point, arc, sweep } => {
                let mut diagnostics = Vec::new();
                let Some(parts) =
                    self.point_arc_incidence_exprs(point, arc, sweep, constraint, &mut diagnostics)
                else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = vec![
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcIncidenceEndpointRadiusPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::PointArcIncidence),
                        residual: parts.endpoint_radius[0].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcIncidenceEndpointRadiusPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::PointArcIncidence),
                        residual: parts.endpoint_radius[1].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcIncidencePointRadiusPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::PointArcIncidence),
                        residual: parts.point_radius,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcIncidenceSweepBranchPredicate,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::PointArcIncidence),
                        residual: parts.sweep_branch,
                    },
                ];
                forms.extend(
                    parts
                        .point_branch
                        .into_iter()
                        .map(|residual| SketchResidualForm {
                            kind: SketchResidualFormKind::ArcIncidencePointBranchPredicate,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::PointArcIncidence),
                            residual,
                        }),
                );
                forms.push(positive_arc_radius_form(
                    parts.radius,
                    SketchResidualStrategy::PointArcIncidence,
                ));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::PointOnLine2 { point, line } => {
                let mut diagnostics = Vec::new();
                let Some((incidence, direction)) =
                    self.point_line_incidence_exprs(point, line, constraint, &mut diagnostics)
                else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::PointLineIncidencePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::PointLineIncidence),
                            residual: incidence,
                        },
                        direction_guard_form(
                            &direction,
                            SketchResidualStrategy::PointLineIncidence,
                        ),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::PointOnCubic2 {
                point,
                cubic,
                parameter,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.point_on_cubic2_exprs(
                    point,
                    cubic,
                    parameter,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: parts
                        .into_iter()
                        .map(|residual| SketchResidualForm {
                            kind: SketchResidualFormKind::CubicBezierIncidencePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::CubicBezierIncidence),
                            residual,
                        })
                        .collect(),
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointOnCubic3 {
                workplane,
                point,
                cubic,
                parameter,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_point_on_cubic3_exprs(
                    workplane,
                    point,
                    cubic,
                    parameter,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = vec![SketchResidualForm {
                    kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                    residual: unit_quaternion_residual(&parts.quaternion),
                }];
                forms.extend(
                    parts
                        .incidence
                        .into_iter()
                        .map(|residual| SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedCubicBezierIncidencePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedCubicBezierIncidence),
                            residual,
                        }),
                );
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPointOnCubicCurve3 {
                workplane,
                point,
                cubic,
                parameter,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_point_on_cubic_curve3_exprs(
                    workplane,
                    point,
                    cubic,
                    parameter,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = vec![SketchResidualForm {
                    kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                    residual: unit_quaternion_residual(&parts.quaternion),
                }];
                forms.extend(
                    parts
                        .incidence
                        .into_iter()
                        .map(|residual| SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedCubicCurveIncidencePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedCubicCurveIncidence),
                            residual,
                        }),
                );
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::EqualAngleLines2 { a, b, c, d } => {
                let mut diagnostics = Vec::new();
                let (Some(a), Some(b), Some(c), Some(d)) = (
                    self.line2_direction(a, constraint, &mut diagnostics),
                    self.line2_direction(b, constraint, &mut diagnostics),
                    self.line2_direction(c, constraint, &mut diagnostics),
                    self.line2_direction(d, constraint, &mut diagnostics),
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let (squared_cosine, dot_product) = unsigned_angle_comparisons(&a, &b, &c, &d);
                let first_angle = angle_cosine_expr(&a, &b).acos();
                let second_angle = angle_cosine_expr(&c, &d).acos();
                let strategy = SketchResidualStrategy::SquaredCosineAngleEquality;
                let mut forms = vec![
                    SketchResidualForm {
                        kind: SketchResidualFormKind::SquaredCosineAnglePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(strategy),
                        residual: squared_cosine,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::TrueAngleProposal,
                        role: SketchResidualFormRole::ProposalOnly,
                        strategy: None,
                        residual: first_angle - second_angle,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::NonnegativeAngleDotProduct,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(strategy),
                        residual: dot_product,
                    },
                ];
                forms.extend(
                    [&a, &b, &c, &d].map(|direction| direction_guard_form(direction, strategy)),
                );
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::EqualOrientedAngleLines2 { a, b, c, d } => {
                let mut diagnostics = Vec::new();
                let Some(parts) =
                    self.oriented_angle_exprs(a, b, c, d, constraint, &mut diagnostics)
                else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::OrientedAngleVectorCollinearityPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::OrientedAngleEquality),
                            residual: parts.angle_vector_collinear,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::OrientedAngleSameBranchPredicate,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::OrientedAngleEquality),
                            residual: parts.same_branch,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedEqualOrientedAngleLines3 {
                workplane,
                a,
                b,
                c,
                d,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_oriented_angle_exprs(
                    workplane,
                    a,
                    b,
                    c,
                    d,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedOrientedAngleVectorCollinearityPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedOrientedAngleEquality),
                            residual: parts.angle.angle_vector_collinear,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedOrientedAngleSameBranchPredicate,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedOrientedAngleEquality),
                            residual: parts.angle.same_branch,
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedParallelLines3 { workplane, a, b } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_direction_relation_exprs(
                    workplane,
                    a,
                    b,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedDirectionCrossProductPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedDirectionCrossProduct),
                            residual: direction_cross2(&parts.a, &parts.b),
                        },
                        direction_guard_form(
                            &parts.a,
                            SketchResidualStrategy::ProjectedDirectionCrossProduct,
                        ),
                        direction_guard_form(
                            &parts.b,
                            SketchResidualStrategy::ProjectedDirectionCrossProduct,
                        ),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedPerpendicularLines3 { workplane, a, b } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_direction_relation_exprs(
                    workplane,
                    a,
                    b,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedDirectionDotProductPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::ProjectedDirectionDotProduct),
                            residual: direction_dot2(&parts.a, &parts.b),
                        },
                        direction_guard_form(
                            &parts.a,
                            SketchResidualStrategy::ProjectedDirectionDotProduct,
                        ),
                        direction_guard_form(
                            &parts.b,
                            SketchResidualStrategy::ProjectedDirectionDotProduct,
                        ),
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedSameDirectionLines3 { workplane, a, b } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_direction_relation_exprs(
                    workplane,
                    a,
                    b,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                            residual: unit_quaternion_residual(&parts.quaternion),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::ProjectedDirectionCrossProductPolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::ProjectedDirectionSameOrientation,
                            ),
                            residual: direction_cross2(&parts.a, &parts.b),
                        },
                        SketchResidualForm {
                            kind:
                                SketchResidualFormKind::ProjectedDirectionSameOrientationPredicate,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::ProjectedDirectionSameOrientation,
                            ),
                            residual: direction_dot2(&parts.a, &parts.b),
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::TangentSameDirectionLines2 { candidate, target } => {
                let mut diagnostics = Vec::new();
                let (Some(candidate), Some(target)) = (
                    self.line2_direction(candidate, constraint, &mut diagnostics),
                    self.line2_direction(target, constraint, &mut diagnostics),
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::TangentCrossProductPredicate,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::TangentSameDirection),
                            residual: direction_cross2(&candidate, &target),
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::TangentDotProductPredicate,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::TangentSameDirection),
                            residual: direction_dot2(&candidate, &target),
                        },
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::CubicLineTangent2 {
                cubic,
                parameter,
                line,
                line_endpoint,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.cubic_line_tangent_exprs(
                    cubic,
                    parameter,
                    line,
                    line_endpoint,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = parts
                    .endpoint_incidence
                    .into_iter()
                    .map(|residual| SketchResidualForm {
                        kind: SketchResidualFormKind::CubicLineTangentEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::CubicLineTangent),
                        residual,
                    })
                    .collect::<Vec<_>>();
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::CubicLineTangentCrossProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::CubicLineTangent),
                    residual: parts.tangent_cross,
                });
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::CubicLineTangentDotProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::CubicLineTangent),
                    residual: parts.tangent_dot,
                });
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedCubicLineTangent3 {
                workplane,
                cubic,
                parameter,
                line,
                line_endpoint,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_cubic_line_tangent_exprs(
                    workplane,
                    cubic,
                    parameter,
                    line,
                    line_endpoint,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = Vec::with_capacity(5);
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                    residual: unit_quaternion_residual(&parts.quaternion),
                });
                forms.extend(parts.tangent.endpoint_incidence.into_iter().map(|residual| {
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedCubicLineTangentEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedCubicLineTangent),
                        residual,
                    }
                }));
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ProjectedCubicLineTangentCrossProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ProjectedCubicLineTangent),
                    residual: parts.tangent.tangent_cross,
                });
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ProjectedCubicLineTangentDotProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ProjectedCubicLineTangent),
                    residual: parts.tangent.tangent_dot,
                });
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedCubicCurveLineTangent3 {
                workplane,
                cubic,
                parameter,
                line,
                line_endpoint,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_cubic_curve_line_tangent_exprs(
                    workplane,
                    cubic,
                    parameter,
                    line,
                    line_endpoint,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = Vec::with_capacity(5);
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                    residual: unit_quaternion_residual(&parts.quaternion),
                });
                forms.extend(parts.tangent.endpoint_incidence.into_iter().map(|residual| {
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedCubicCurveLineTangentEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedCubicCurveLineTangent),
                        residual,
                    }
                }));
                forms.push(SketchResidualForm {
                    kind:
                        SketchResidualFormKind::ProjectedCubicCurveLineTangentCrossProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ProjectedCubicCurveLineTangent),
                    residual: parts.tangent.tangent_cross,
                });
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ProjectedCubicCurveLineTangentDotProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ProjectedCubicCurveLineTangent),
                    residual: parts.tangent.tangent_dot,
                });
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedCubicCurveCubicCurveTangent3 {
                workplane,
                first,
                first_parameter,
                second,
                second_parameter,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_cubic_curve_cubic_curve_tangent_exprs(
                    workplane,
                    first,
                    first_parameter,
                    second,
                    second_parameter,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = Vec::with_capacity(5);
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                    residual: unit_quaternion_residual(&parts.quaternion),
                });
                forms.extend(parts.tangent.point_incidence.into_iter().map(|residual| {
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedCubicCurveCubicCurveTangentPointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveTangent),
                        residual,
                    }
                }));
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ProjectedCubicCurveCubicCurveTangentCrossProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveTangent),
                    residual: parts.tangent.tangent_cross,
                });
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ProjectedCubicCurveCubicCurveTangentDotProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveTangent),
                    residual: parts.tangent.tangent_dot,
                });
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ArcCubicTangent2 {
                arc,
                arc_endpoint,
                cubic,
                parameter,
                orientation,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.arc_cubic_tangent_exprs(
                    arc,
                    arc_endpoint,
                    cubic,
                    parameter,
                    orientation,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = vec![
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcCubicTangentEndpointRadiusPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcCubicTangent),
                        residual: parts.arc_endpoint_radius,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcCubicTangentEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcCubicTangent),
                        residual: parts.endpoint_incidence[0].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcCubicTangentEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcCubicTangent),
                        residual: parts.endpoint_incidence[1].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcCubicTangentRadiusPerpendicularPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcCubicTangent),
                        residual: parts.radius_perpendicular,
                    },
                ];
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ArcCubicTangentOrientationPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ArcCubicTangent),
                    residual: parts.orientation,
                });
                forms.push(positive_arc_radius_form(
                    parts.radius,
                    SketchResidualStrategy::ArcCubicTangent,
                ));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ArcArcTangent2 {
                first,
                first_endpoint,
                second,
                second_endpoint,
                branch,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.arc_arc_tangent_exprs(
                    first,
                    first_endpoint,
                    second,
                    second_endpoint,
                    branch,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = Vec::with_capacity(8);
                forms.extend(parts.endpoint_radius.into_iter().map(|residual| {
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcArcTangentEndpointRadiusPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcArcTangent),
                        residual,
                    }
                }));
                forms.extend(parts.endpoint_incidence.into_iter().map(|residual| {
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcArcTangentEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcArcTangent),
                        residual,
                    }
                }));
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ArcArcTangentRadiusCrossProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ArcArcTangent),
                    residual: parts.radius_cross,
                });
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ArcArcTangentRadiusBranchPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ArcArcTangent),
                    residual: parts.radius_branch,
                });
                forms.extend(parts.radii.map(|radius| {
                    positive_arc_radius_form(radius, SketchResidualStrategy::ArcArcTangent)
                }));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ArcCubicSecondOrderContact2 {
                arc,
                arc_endpoint,
                cubic,
                parameter,
                orientation,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.arc_cubic_second_order_contact_exprs(
                    arc,
                    arc_endpoint,
                    cubic,
                    parameter,
                    orientation,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = vec![
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcCubicSecondOrderEndpointRadiusPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcCubicSecondOrderContact),
                        residual: parts.tangent.arc_endpoint_radius,
                    },
                    SketchResidualForm {
                        kind:
                            SketchResidualFormKind::ArcCubicSecondOrderEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcCubicSecondOrderContact),
                        residual: parts.tangent.endpoint_incidence[0].clone(),
                    },
                    SketchResidualForm {
                        kind:
                            SketchResidualFormKind::ArcCubicSecondOrderEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcCubicSecondOrderContact),
                        residual: parts.tangent.endpoint_incidence[1].clone(),
                    },
                    SketchResidualForm {
                        kind:
                            SketchResidualFormKind::ArcCubicSecondOrderRadiusPerpendicularPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcCubicSecondOrderContact),
                        residual: parts.tangent.radius_perpendicular,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcCubicSecondOrderOrientationPredicate,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcCubicSecondOrderContact),
                        residual: parts.tangent.orientation,
                    },
                ];
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ArcCubicSecondOrderContactPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ArcCubicSecondOrderContact),
                    residual: parts.second_order_contact,
                });
                forms.push(positive_arc_radius_form(
                    parts.tangent.radius,
                    SketchResidualStrategy::ArcCubicSecondOrderContact,
                ));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::CubicCubicTangent2 {
                first,
                first_parameter,
                second,
                second_parameter,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.cubic_cubic_tangent_exprs(
                    first,
                    first_parameter,
                    second,
                    second_parameter,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = parts
                    .point_incidence
                    .into_iter()
                    .map(|residual| SketchResidualForm {
                        kind: SketchResidualFormKind::CubicCubicTangentPointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::CubicCubicTangent),
                        residual,
                    })
                    .collect::<Vec<_>>();
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::CubicCubicTangentCrossProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::CubicCubicTangent),
                    residual: parts.tangent_cross,
                });
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::CubicCubicTangentDotProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::CubicCubicTangent),
                    residual: parts.tangent_dot,
                });
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::CubicCubicG2Continuity2 {
                first,
                first_parameter,
                second,
                second_parameter,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.cubic_cubic_g2_exprs(
                    first,
                    first_parameter,
                    second,
                    second_parameter,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = parts
                    .point_incidence
                    .into_iter()
                    .map(|residual| SketchResidualForm {
                        kind: SketchResidualFormKind::CubicCubicG2PointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::CubicCubicG2Continuity),
                        residual,
                    })
                    .collect::<Vec<_>>();
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::CubicCubicG2TangentCrossProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::CubicCubicG2Continuity),
                    residual: parts.tangent_cross,
                });
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::CubicCubicG2TangentDotProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::CubicCubicG2Continuity),
                    residual: parts.tangent_dot,
                });
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::CubicCubicG2CurvatureMagnitudePolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::CubicCubicG2Continuity),
                    residual: parts.curvature_magnitude,
                });
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::CubicCubicG2CurvatureSignPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::CubicCubicG2Continuity),
                    residual: parts.curvature_sign,
                });
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::CubicCubicC2Continuity2 {
                first,
                first_parameter,
                second,
                second_parameter,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.cubic_cubic_c2_exprs(
                    first,
                    first_parameter,
                    second,
                    second_parameter,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = Vec::with_capacity(6);
                forms.extend(parts.point.into_iter().map(|residual| SketchResidualForm {
                    kind: SketchResidualFormKind::CubicCubicC2PointPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::CubicCubicC2Continuity),
                    residual,
                }));
                forms.extend(parts.first_derivative.into_iter().map(|residual| {
                    SketchResidualForm {
                        kind: SketchResidualFormKind::CubicCubicC2FirstDerivativePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::CubicCubicC2Continuity),
                        residual,
                    }
                }));
                forms.extend(parts.second_derivative.into_iter().map(|residual| {
                    SketchResidualForm {
                        kind: SketchResidualFormKind::CubicCubicC2SecondDerivativePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::CubicCubicC2Continuity),
                        residual,
                    }
                }));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedCubicCurveCubicCurveC2Continuity3 {
                workplane,
                first,
                first_parameter,
                second,
                second_parameter,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_cubic_curve_cubic_curve_c2_exprs(
                    workplane,
                    first,
                    first_parameter,
                    second,
                    second_parameter,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = Vec::with_capacity(7);
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                    residual: unit_quaternion_residual(&parts.quaternion),
                });
                forms.extend(
                    parts
                        .c2
                        .point
                        .into_iter()
                        .map(|residual| {
                            SketchResidualForm {
                    kind: SketchResidualFormKind::ProjectedCubicCurveCubicCurveC2PointPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(
                        SketchResidualStrategy::ProjectedCubicCurveCubicCurveC2Continuity,
                    ),
                    residual,
                }
                        }),
                );
                forms.extend(parts.c2.first_derivative.into_iter().map(|residual| {
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedCubicCurveCubicCurveC2FirstDerivativePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(
                            SketchResidualStrategy::ProjectedCubicCurveCubicCurveC2Continuity,
                        ),
                        residual,
                    }
                }));
                forms.extend(parts.c2.second_derivative.into_iter().map(|residual| {
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedCubicCurveCubicCurveC2SecondDerivativePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(
                            SketchResidualStrategy::ProjectedCubicCurveCubicCurveC2Continuity,
                        ),
                        residual,
                    }
                }));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedCubicCurveCubicCurveG2Continuity3 {
                workplane,
                first,
                first_parameter,
                second,
                second_parameter,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_cubic_curve_cubic_curve_g2_exprs(
                    workplane,
                    first,
                    first_parameter,
                    second,
                    second_parameter,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = Vec::with_capacity(7);
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                    residual: unit_quaternion_residual(&parts.quaternion),
                });
                forms.extend(parts.g2.point_incidence.into_iter().map(|residual| {
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedCubicCurveCubicCurveG2PointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity),
                        residual,
                    }
                }));
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ProjectedCubicCurveCubicCurveG2TangentCrossProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity),
                    residual: parts.g2.tangent_cross,
                });
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ProjectedCubicCurveCubicCurveG2TangentDotProductPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity),
                    residual: parts.g2.tangent_dot,
                });
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ProjectedCubicCurveCubicCurveG2CurvatureMagnitudePolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity),
                    residual: parts.g2.curvature_magnitude,
                });
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ProjectedCubicCurveCubicCurveG2CurvatureSignPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity),
                    residual: parts.g2.curvature_sign,
                });
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ArcLineTangent2 {
                arc,
                arc_endpoint,
                line,
                line_endpoint,
                orientation,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.arc_line_tangent_exprs(
                    arc,
                    arc_endpoint,
                    line,
                    line_endpoint,
                    orientation,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = vec![
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcLineTangentEndpointRadiusPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcLineTangent),
                        residual: parts.arc_endpoint_radius,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcLineTangentEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcLineTangent),
                        residual: parts.endpoint_incidence[0].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcLineTangentEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcLineTangent),
                        residual: parts.endpoint_incidence[1].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcLineTangentRadiusPerpendicularPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcLineTangent),
                        residual: parts.radius_perpendicular,
                    },
                ];
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ArcLineTangentOrientationPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ArcLineTangent),
                    residual: parts.orientation,
                });
                forms.push(positive_arc_radius_form(
                    parts.radius,
                    SketchResidualStrategy::ArcLineTangent,
                ));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedArcLineTangent3 {
                workplane,
                arc,
                arc_endpoint,
                line,
                line_endpoint,
                orientation,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_arc_line_tangent_exprs(
                    workplane,
                    arc,
                    arc_endpoint,
                    line,
                    line_endpoint,
                    orientation,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = vec![
                    SketchResidualForm {
                        kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                        residual: unit_quaternion_residual(&parts.quaternion),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcLineTangentEndpointRadiusPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcLineTangent),
                        residual: parts.tangent.arc_endpoint_radius,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcLineTangentEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcLineTangent),
                        residual: parts.tangent.endpoint_incidence[0].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcLineTangentEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcLineTangent),
                        residual: parts.tangent.endpoint_incidence[1].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcLineTangentRadiusPerpendicularPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcLineTangent),
                        residual: parts.tangent.radius_perpendicular,
                    },
                ];
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ProjectedArcLineTangentOrientationPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ProjectedArcLineTangent),
                    residual: parts.tangent.orientation,
                });
                forms.push(positive_arc_radius_form(
                    parts.tangent.radius,
                    SketchResidualStrategy::ProjectedArcLineTangent,
                ));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedArcCubicCurveTangent3 {
                workplane,
                arc,
                arc_endpoint,
                cubic,
                parameter,
                orientation,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_arc_cubic_curve_tangent_exprs(
                    workplane,
                    arc,
                    arc_endpoint,
                    cubic,
                    parameter,
                    orientation,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = vec![
                    SketchResidualForm {
                        kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                        residual: unit_quaternion_residual(&parts.quaternion),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcCubicCurveTangentEndpointRadiusPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveTangent),
                        residual: parts.tangent.arc_endpoint_radius,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcCubicCurveTangentEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveTangent),
                        residual: parts.tangent.endpoint_incidence[0].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcCubicCurveTangentEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveTangent),
                        residual: parts.tangent.endpoint_incidence[1].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcCubicCurveTangentRadiusPerpendicularPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveTangent),
                        residual: parts.tangent.radius_perpendicular,
                    },
                ];
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ProjectedArcCubicCurveTangentOrientationPredicate,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveTangent),
                    residual: parts.tangent.orientation,
                });
                forms.push(positive_arc_radius_form(
                    parts.tangent.radius,
                    SketchResidualStrategy::ProjectedArcCubicCurveTangent,
                ));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::ProjectedArcCubicCurveSecondOrderContact3 {
                workplane,
                arc,
                arc_endpoint,
                cubic,
                parameter,
                orientation,
            } => {
                let mut diagnostics = Vec::new();
                let Some(parts) = self.projected_arc_cubic_curve_second_order_contact_exprs(
                    workplane,
                    arc,
                    arc_endpoint,
                    cubic,
                    parameter,
                    orientation,
                    constraint,
                    &mut diagnostics,
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let mut forms = vec![
                    SketchResidualForm {
                        kind: SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::WorkplaneUnitQuaternion),
                        residual: unit_quaternion_residual(&parts.quaternion),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderEndpointRadiusPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact),
                        residual: parts.contact.tangent.arc_endpoint_radius,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact),
                        residual: parts.contact.tangent.endpoint_incidence[0].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact),
                        residual: parts.contact.tangent.endpoint_incidence[1].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderRadiusPerpendicularPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact),
                        residual: parts.contact.tangent.radius_perpendicular,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderOrientationPredicate,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact),
                        residual: parts.contact.tangent.orientation,
                    },
                ];
                forms.push(SketchResidualForm {
                    kind:
                        SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderContactPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(
                        SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact,
                    ),
                    residual: parts.contact.second_order_contact,
                });
                forms.push(positive_arc_radius_form(
                    parts.contact.tangent.radius,
                    SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact,
                ));
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
        }
    }

    /// Lower just one driving constraint that has no additional proposal forms.
    /// The supplied labels follow its solver rows. Planar coincidence and a
    /// lower-only range use a prefix of the labels. Parameters resolve through
    /// the sketch, so no variable table or unrelated constraint is materialized.
    fn forms_from_lowering(
        &self,
        constraint: &SketchConstraint,
        kinds: &[SketchResidualFormKind],
    ) -> SketchResidualFormsReport {
        let mut problem = Problem::default();
        let mut rows = Vec::new();
        self.lower_constraint(constraint, &mut problem, &mut rows);
        if rows.iter().any(|row| row.status.is_lowering_failure()) {
            return SketchResidualFormsReport::validation_failure(constraint.handle, rows);
        }
        if matches!(rows.as_slice(), [row] if row.status == SketchGeneratedRowStatus::ReferenceOnly)
        {
            return SketchResidualFormsReport {
                constraint: constraint.handle,
                status: SketchResidualFormsStatus::ReferenceOnly,
                forms: Vec::new(),
                diagnostics: Vec::new(),
            };
        }
        // Each successful push appends one provenance record and one solver row.
        assert_eq!(problem.constraints.len(), rows.len());
        let forms = problem
            .constraints
            .into_iter()
            .enumerate()
            .map(|(index, row)| SketchResidualForm {
                kind: kinds[index],
                role: SketchResidualFormRole::ExactProof,
                strategy: rows[index].strategy,
                residual: row.residual,
            })
            .collect();
        SketchResidualFormsReport {
            constraint: constraint.handle,
            status: SketchResidualFormsStatus::Generated,
            forms,
            diagnostics: Vec::new(),
        }
    }

    /// Emit generic rows and provenance in source order for one sketch constraint. An explicit
    /// reference dimension contributes only its diagnostic row, before entity or parameter lookup.
    fn lower_constraint(
        &self,
        constraint: &SketchConstraint,
        problem: &mut Problem,
        rows: &mut Vec<SketchGeneratedRow>,
    ) {
        if constraint.reference {
            rows.push(SketchGeneratedRow {
                constraint: constraint.handle,
                residual_index: None,
                name: constraint.name.clone(),
                strategy: None,
                status: SketchGeneratedRowStatus::ReferenceOnly,
            });
            return;
        }

        match constraint.kind {
            SketchConstraintKind::PointsCoincident { a, b } => {
                let (Some(a), Some(b)) = (
                    self.point_coordinates(a, constraint, rows),
                    self.point_coordinates(b, constraint, rows),
                ) else {
                    return;
                };
                if a.len() != b.len() {
                    rows.push(wrong_entity_row(
                        constraint,
                        b.handle,
                        "matching point dimension",
                    ));
                    return;
                }
                for (axis, (a_coord, b_coord)) in a.exprs.iter().zip(b.exprs.iter()).enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} coordinate {axis}", constraint.name),
                        a_coord.clone() - b_coord.clone(),
                        SketchResidualStrategy::CoordinateEquality,
                    );
                }
            }
            SketchConstraintKind::PointPointDistance { a, b, distance } => {
                let (Some(a), Some(b), Some(distance)) = (
                    self.point_coordinates(a, constraint, rows),
                    self.point_coordinates(b, constraint, rows),
                    self.distance_expr(distance, constraint, rows),
                ) else {
                    return;
                };
                if a.len() != b.len() {
                    rows.push(wrong_entity_row(
                        constraint,
                        b.handle,
                        "matching point dimension",
                    ));
                    return;
                }
                let residual = squared_distance(&a.exprs, &b.exprs) - distance.clone() * distance;
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    residual,
                    SketchResidualStrategy::SquaredDistance,
                );
            }
            SketchConstraintKind::PointPointDistanceRange {
                a,
                b,
                ref lower,
                ref upper,
            } => {
                let Some([lower_residual, upper_residual]) = self.point_distance_range_residuals(
                    constraint,
                    a,
                    b,
                    lower.as_ref(),
                    upper.as_ref(),
                    rows,
                ) else {
                    return;
                };
                if let Some(residual) = lower_residual {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} lower distance", constraint.name),
                        residual,
                        SketchResidualStrategy::BoundedSquaredDistance,
                        ConstraintKind::GreaterOrEqual,
                        Real::one(),
                    );
                }
                if let Some(residual) = upper_residual {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} upper distance", constraint.name),
                        residual,
                        SketchResidualStrategy::BoundedSquaredDistance,
                        ConstraintKind::LessOrEqual,
                        Real::one(),
                    );
                }
                if lower.is_none() && upper.is_none() {
                    rows.push(SketchGeneratedRow {
                        constraint: constraint.handle,
                        residual_index: None,
                        name: constraint.name.clone(),
                        strategy: Some(SketchResidualStrategy::BoundedSquaredDistance),
                        status: SketchGeneratedRowStatus::ReferenceOnly,
                    });
                }
            }
            SketchConstraintKind::ProjectedPointPointDistanceRange {
                workplane,
                a,
                b,
                ref lower,
                ref upper,
            } => {
                // Validate bounds before squaring. Even a range with neither bound
                // checks source handles before emitting its reference-only diagnostic.
                if !validate_distance_bounds_with_strategy(
                    constraint,
                    lower.as_ref(),
                    upper.as_ref(),
                    SketchResidualStrategy::BoundedSquaredProjectedDistance,
                    rows,
                ) {
                    return;
                }
                let Some(build_parts) =
                    self.prepare_projected_point_range(workplane, a, b, constraint, rows)
                else {
                    return;
                };
                if lower.is_none() && upper.is_none() {
                    rows.push(SketchGeneratedRow {
                        constraint: constraint.handle,
                        residual_index: None,
                        name: constraint.name.clone(),
                        strategy: Some(SketchResidualStrategy::BoundedSquaredProjectedDistance),
                        status: SketchGeneratedRowStatus::ReferenceOnly,
                    });
                    return;
                }
                let parts = build_parts();
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                if let Some(lower) = lower {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} lower projected distance", constraint.name),
                        parts.projected_squared.clone() - Expr::real(lower.clone() * lower.clone()),
                        SketchResidualStrategy::BoundedSquaredProjectedDistance,
                        ConstraintKind::GreaterOrEqual,
                        Real::one(),
                    );
                }
                if let Some(upper) = upper {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} upper projected distance", constraint.name),
                        parts.projected_squared - Expr::real(upper.clone() * upper.clone()),
                        SketchResidualStrategy::BoundedSquaredProjectedDistance,
                        ConstraintKind::LessOrEqual,
                        Real::one(),
                    );
                }
            }
            SketchConstraintKind::ProjectedPointPointDistance {
                workplane,
                a,
                b,
                distance,
            } => {
                // The projected expression uses the polynomial quaternion frame.
                // Emit its unit-norm guard alongside the squared distance equation.
                let Some(parts) = self
                    .projected_point_distance_exprs(workplane, a, b, distance, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected distance", constraint.name),
                    parts.projected_squared - parts.distance.clone() * parts.distance,
                    SketchResidualStrategy::SquaredProjectedDistance,
                );
            }
            SketchConstraintKind::ProjectedPointRadiusEquality3 {
                workplane,
                a,
                b,
                curve,
            } => {
                // Compare squared UV separation with the squared radius. Either radius sign satisfies
                // the magnitude equation.
                let Some(parts) = self.projected_point_radius_equality_exprs(
                    workplane, a, b, curve, constraint, rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected point radius equality", constraint.name),
                    parts.point_squared - parts.radius.clone() * parts.radius,
                    SketchResidualStrategy::SquaredProjectedPointRadiusEquality,
                );
            }
            SketchConstraintKind::ProjectedEqualPointPointDistances3 {
                workplane,
                a,
                b,
                c,
                d,
            } => {
                // The common workplane origin cancels from both displacements. The frame must still
                // be unit.
                let Some(parts) = self.projected_equal_point_point_distances_exprs(
                    workplane,
                    [(a, b), (c, d)],
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected equal point distances", constraint.name),
                    parts.first_squared - parts.second_squared,
                    SketchResidualStrategy::SquaredProjectedEqualPointPointDistances,
                );
            }
            SketchConstraintKind::ProjectedPointOnCircle3 {
                workplane,
                point,
                circle,
            } => {
                // Project relative to the workplane origin. Keep the signed radius for the
                // nonnegative guard.
                let Some(parts) = self.projected_point_circle_incidence_exprs(
                    workplane, point, circle, constraint, rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    parts.incidence,
                    SketchResidualStrategy::ProjectedSquaredIncidence,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} nonnegative radius", constraint.name),
                    parts.radius,
                    SketchResidualStrategy::ProjectedSquaredIncidence,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::ProjectedPointConcentric3 {
                workplane,
                point,
                curve,
            } => {
                // Compare the two projected coordinates with the planar center independently of
                // radius.
                let Some(parts) = self
                    .projected_point_concentric_exprs(workplane, point, curve, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                for (axis, residual) in parts.center.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!(
                            "{} projected concentric center coordinate {axis}",
                            constraint.name
                        ),
                        residual,
                        SketchResidualStrategy::ProjectedConcentricity,
                    );
                }
            }
            SketchConstraintKind::ProjectedLineCircleTangent3 {
                workplane,
                line,
                circle,
            } => {
                // The contact lies on the projected line support. Clearing its squared length
                // requires the nonzero-direction guard.
                let Some(parts) = self
                    .projected_line_circle_tangent_exprs(workplane, line, circle, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected line circle tangent", constraint.name),
                    parts.tangency,
                    SketchResidualStrategy::ProjectedLineCircleTangency,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero projected direction",
                    parts.direction_squared,
                    SketchResidualStrategy::ProjectedLineCircleTangency,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "positive radius",
                    parts.radius,
                    SketchResidualStrategy::ProjectedLineCircleTangency,
                );
            }
            SketchConstraintKind::CircleCircleTangent2 {
                first,
                second,
                branch,
            } => {
                // Internal contact requires distinct centers because coincident circles satisfy the
                // squared difference equation.
                let Some(parts) =
                    self.circle_circle_tangent_exprs(first, second, branch, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} circle circle tangent", constraint.name),
                    parts.tangency,
                    SketchResidualStrategy::CircleCircleTangency,
                );
                let strategy = SketchResidualStrategy::CircleCircleTangency;
                for (label, radius) in ["positive first radius", "positive second radius"]
                    .into_iter()
                    .zip(parts.radii)
                {
                    self.push_positive_guard(problem, rows, constraint, label, radius, strategy);
                }
                if let Some(separation) = parts.internal_separation_squared {
                    self.push_positive_guard(
                        problem,
                        rows,
                        constraint,
                        "distinct circle centers",
                        separation,
                        strategy,
                    );
                }
            }
            SketchConstraintKind::ProjectedPointOnArc3 {
                workplane,
                point,
                arc,
                sweep,
            } => {
                let Some(parts) = self.projected_point_arc_incidence_exprs(
                    workplane, point, arc, sweep, constraint, rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                for (index, residual) in parts.arc.endpoint_radius.into_iter().enumerate() {
                    let endpoint = if index == 0 { "start" } else { "end" };
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} arc {} radius", constraint.name, endpoint),
                        residual,
                        SketchResidualStrategy::ProjectedPointArcIncidence,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected point radius", constraint.name),
                    parts.arc.point_radius,
                    SketchResidualStrategy::ProjectedPointArcIncidence,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} arc sweep branch", constraint.name),
                    parts.arc.sweep_branch,
                    SketchResidualStrategy::ProjectedPointArcIncidence,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
                for (index, residual) in parts.arc.point_branch.into_iter().enumerate() {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} point branch {index}", constraint.name),
                        residual,
                        SketchResidualStrategy::ProjectedPointArcIncidence,
                        ConstraintKind::GreaterOrEqual,
                        Real::one(),
                    );
                }
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "positive arc radius",
                    parts.arc.radius,
                    SketchResidualStrategy::ProjectedPointArcIncidence,
                );
            }
            SketchConstraintKind::ProjectedPointOnLine3 {
                workplane,
                point,
                line,
            } => {
                let Some(parts) = self
                    .projected_point_line_incidence_exprs(workplane, point, line, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected point-line incidence", constraint.name),
                    parts.incidence,
                    SketchResidualStrategy::ProjectedPointLineIncidence,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero supporting direction",
                    squared_norm2(&parts.direction),
                    SketchResidualStrategy::ProjectedPointLineIncidence,
                );
            }
            SketchConstraintKind::ProjectedPointLineDistance {
                workplane,
                point,
                line,
                distance,
            } => {
                let Some(parts) = self.projected_point_line_distance_exprs(
                    workplane, point, line, distance, constraint, rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected point-line distance", constraint.name),
                    parts.distance_numerator
                        - parts.distance.clone()
                            * parts.distance.clone()
                            * parts.distance_denominator.clone(),
                    SketchResidualStrategy::SquaredProjectedPointLineDistance,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero supporting line",
                    parts.distance_denominator,
                    SketchResidualStrategy::SquaredProjectedPointLineDistance,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} nonnegative distance", constraint.name),
                    parts.distance,
                    SketchResidualStrategy::SquaredProjectedPointLineDistance,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::ProjectedPointLineRadiusEquality3 {
                workplane,
                point,
                line,
                curve,
            } => {
                let Some(parts) = self.projected_point_line_radius_equality_exprs(
                    workplane, point, line, curve, constraint, rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected point-line radius equality", constraint.name),
                    parts.distance_numerator
                        - parts.radius.clone() * parts.radius * parts.distance_denominator.clone(),
                    SketchResidualStrategy::SquaredProjectedPointLineRadiusEquality,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero supporting line",
                    parts.distance_denominator,
                    SketchResidualStrategy::SquaredProjectedPointLineRadiusEquality,
                );
            }
            SketchConstraintKind::ProjectedPointLineDistanceRange {
                workplane,
                point,
                line,
                ref lower,
                ref upper,
            } => {
                if !validate_distance_bounds_with_strategy(
                    constraint,
                    lower.as_ref(),
                    upper.as_ref(),
                    SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance,
                    rows,
                ) {
                    return;
                }
                let Some(build_parts) = self
                    .prepare_projected_point_line_range(workplane, point, line, constraint, rows)
                else {
                    return;
                };
                if lower.is_none() && upper.is_none() {
                    rows.push(SketchGeneratedRow {
                        constraint: constraint.handle,
                        residual_index: None,
                        name: constraint.name.clone(),
                        strategy: Some(
                            SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance,
                        ),
                        status: SketchGeneratedRowStatus::ReferenceOnly,
                    });
                    return;
                }
                let parts = build_parts();
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                if let Some(lower) = lower {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} lower projected point-line distance", constraint.name),
                        parts.distance_numerator.clone()
                            - Expr::real(lower.clone() * lower.clone())
                                * parts.distance_denominator.clone(),
                        SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance,
                        ConstraintKind::GreaterOrEqual,
                        Real::one(),
                    );
                }
                if let Some(upper) = upper {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} upper projected point-line distance", constraint.name),
                        parts.distance_numerator
                            - Expr::real(upper.clone() * upper.clone())
                                * parts.distance_denominator.clone(),
                        SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance,
                        ConstraintKind::LessOrEqual,
                        Real::one(),
                    );
                }
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero supporting line",
                    parts.distance_denominator,
                    SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance,
                );
            }
            SketchConstraintKind::ProjectedEqualLengthLines3 { workplane, a, b } => {
                // The unit quaternion makes U and V orthonormal. Compare squared
                // projections of the two directions, including zero projections.
                let Some(parts) =
                    self.projected_line_length_equality_exprs(workplane, a, b, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected line length equality", constraint.name),
                    parts.first_squared - parts.second_squared,
                    SketchResidualStrategy::SquaredProjectedLineLengthEquality,
                );
            }
            SketchConstraintKind::ProjectedLineRadiusEquality3 {
                workplane,
                line,
                curve,
            } => {
                // Squaring the stored radius compares its magnitude. This row also accepts
                // a negative radius when the projected segment has the matching length.
                let Some(parts) = self
                    .projected_line_radius_equality_exprs(workplane, line, curve, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected line radius equality", constraint.name),
                    parts.line_squared - parts.radius.clone() * parts.radius,
                    SketchResidualStrategy::SquaredProjectedLineRadiusEquality,
                );
            }
            SketchConstraintKind::ProjectedLineLengthRange3 {
                workplane,
                line,
                ref lower,
                ref upper,
            } => {
                // Validate signs and endpoint order before squaring either bound.
                // An unrestricted range still resolves every geometry reference.
                if !validate_distance_bounds_with_strategy(
                    constraint,
                    lower.as_ref(),
                    upper.as_ref(),
                    SketchResidualStrategy::BoundedSquaredProjectedLineLength,
                    rows,
                ) {
                    return;
                }
                let Some(build_parts) =
                    self.prepare_projected_line_length_range(workplane, line, constraint, rows)
                else {
                    return;
                };
                if lower.is_none() && upper.is_none() {
                    rows.push(SketchGeneratedRow {
                        constraint: constraint.handle,
                        residual_index: None,
                        name: constraint.name.clone(),
                        strategy: Some(SketchResidualStrategy::BoundedSquaredProjectedLineLength),
                        status: SketchGeneratedRowStatus::ReferenceOnly,
                    });
                    return;
                }
                let parts = build_parts();
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                if let Some(lower) = lower {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} lower projected line length", constraint.name),
                        parts.projected_squared.clone() - Expr::real(lower.clone() * lower.clone()),
                        SketchResidualStrategy::BoundedSquaredProjectedLineLength,
                        ConstraintKind::GreaterOrEqual,
                        Real::one(),
                    );
                }
                if let Some(upper) = upper {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} upper projected line length", constraint.name),
                        parts.projected_squared - Expr::real(upper.clone() * upper.clone()),
                        SketchResidualStrategy::BoundedSquaredProjectedLineLength,
                        ConstraintKind::LessOrEqual,
                        Real::one(),
                    );
                }
            }
            SketchConstraintKind::ProjectedLengthRatioLines3 {
                workplane,
                a,
                b,
                ref numerator,
                ref denominator,
            } => {
                // Cross multiplication preserves the requested ratio once the ratio signs
                // are known and the projected denominator length is strictly positive.
                if !validate_length_ratio(
                    constraint,
                    numerator,
                    denominator,
                    SketchResidualStrategy::SquaredProjectedLineLengthRatio,
                    rows,
                ) {
                    return;
                }
                let Some(parts) =
                    self.projected_line_length_equality_exprs(workplane, a, b, constraint, rows)
                else {
                    return;
                };
                let numerator_squared = Expr::real(numerator.clone() * numerator.clone());
                let denominator_squared = Expr::real(denominator.clone() * denominator.clone());
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected line length ratio", constraint.name),
                    parts.first_squared * denominator_squared
                        - parts.second_squared.clone() * numerator_squared,
                    SketchResidualStrategy::SquaredProjectedLineLengthRatio,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} positive denominator length", constraint.name),
                    parts.second_squared,
                    SketchResidualStrategy::SquaredProjectedLineLengthRatio,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
            }
            SketchConstraintKind::ProjectedPointDistanceRatio3 {
                workplane,
                a,
                b,
                c,
                d,
                ref numerator,
                ref denominator,
            } => {
                // This is the point-pair counterpart of projected line-length
                // ratio. Ratio-domain validation happens before squaring, so
                // a negative numerator or nonpositive denominator is reported
                // rather than hidden by the polynomial replay row.
                if !validate_length_ratio(
                    constraint,
                    numerator,
                    denominator,
                    SketchResidualStrategy::SquaredProjectedPointDistanceRatio,
                    rows,
                ) {
                    return;
                }
                let Some(parts) = self.projected_equal_point_point_distances_exprs(
                    workplane,
                    [(a, b), (c, d)],
                    constraint,
                    rows,
                ) else {
                    return;
                };
                let numerator_squared = Expr::real(numerator.clone() * numerator.clone());
                let denominator_squared = Expr::real(denominator.clone() * denominator.clone());
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected point distance ratio", constraint.name),
                    parts.first_squared * denominator_squared
                        - parts.second_squared.clone() * numerator_squared,
                    SketchResidualStrategy::SquaredProjectedPointDistanceRatio,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} positive denominator length", constraint.name),
                    parts.second_squared,
                    SketchResidualStrategy::SquaredProjectedPointDistanceRatio,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
            }
            SketchConstraintKind::ProjectedLengthDifferenceLines3 {
                workplane,
                longer,
                shorter,
                difference,
            } => {
                // For projected lengths A and B the squared equation also admits A + B.
                // Require A² − B² − d² ≥ 0 and d ≥ 0 to select d = A − B.
                let Some((parts, difference)) = self.projected_line_length_difference_exprs(
                    workplane, longer, shorter, difference, constraint, rows,
                ) else {
                    return;
                };
                let difference_squared = difference.clone() * difference.clone();
                let sum_minus_difference = parts.first_squared.clone()
                    + parts.second_squared.clone()
                    - difference_squared.clone();
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected squared difference", constraint.name),
                    sum_minus_difference.clone() * sum_minus_difference
                        - Expr::int(4) * parts.first_squared.clone() * parts.second_squared.clone(),
                    SketchResidualStrategy::SquaredProjectedLineLengthDifference,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected longer branch", constraint.name),
                    parts.first_squared - parts.second_squared - difference_squared,
                    SketchResidualStrategy::SquaredProjectedLineLengthDifference,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} nonnegative difference", constraint.name),
                    difference,
                    SketchResidualStrategy::SquaredProjectedLineLengthDifference,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::ProjectedPointDistanceDifference3 {
                workplane,
                longer_a,
                longer_b,
                shorter_a,
                shorter_b,
                difference,
            } => {
                // This is the point-pair counterpart of projected line-length
                // difference. The square-root-free equality row proves the
                // metric relation, and the branch inequality makes the
                // intended longer point-pair explicit instead of implicit in
                // a proposal solver.
                let Some((parts, difference)) = self.projected_point_distance_difference_exprs(
                    workplane,
                    (longer_a, longer_b),
                    (shorter_a, shorter_b),
                    difference,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                let difference_squared = difference.clone() * difference.clone();
                let sum_minus_difference = parts.first_squared.clone()
                    + parts.second_squared.clone()
                    - difference_squared.clone();
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected point squared difference", constraint.name),
                    sum_minus_difference.clone() * sum_minus_difference
                        - Expr::int(4) * parts.first_squared.clone() * parts.second_squared.clone(),
                    SketchResidualStrategy::SquaredProjectedPointDistanceDifference,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected point longer branch", constraint.name),
                    parts.first_squared - parts.second_squared - difference_squared,
                    SketchResidualStrategy::SquaredProjectedPointDistanceDifference,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} nonnegative difference", constraint.name),
                    difference,
                    SketchResidualStrategy::SquaredProjectedPointDistanceDifference,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::ProjectedEqualLengthPointLineDistance3 {
                workplane,
                length_line,
                point,
                distance_line,
            } => {
                let Some(parts) = self.projected_equal_length_point_line_distance_exprs(
                    workplane,
                    length_line,
                    point,
                    distance_line,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected length point-line distance", constraint.name),
                    parts.length_squared * parts.distance_denominator.clone()
                        - parts.distance_numerator,
                    SketchResidualStrategy::SquaredProjectedLineLengthPointLineDistance,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero projected supporting line",
                    parts.distance_denominator,
                    SketchResidualStrategy::SquaredProjectedLineLengthPointLineDistance,
                );
            }
            SketchConstraintKind::ProjectedEqualPointDistancePointLineDistance3 {
                workplane,
                a,
                b,
                point,
                line,
            } => {
                let Some(parts) = self.projected_equal_point_distance_point_line_distance_exprs(
                    workplane,
                    (a, b),
                    point,
                    line,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!(
                        "{} projected point distance point-line distance",
                        constraint.name
                    ),
                    parts.point_squared * parts.distance_denominator.clone()
                        - parts.distance_numerator,
                    SketchResidualStrategy::SquaredProjectedPointDistancePointLineDistance,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero supporting line",
                    parts.distance_denominator,
                    SketchResidualStrategy::SquaredProjectedPointDistancePointLineDistance,
                );
            }
            SketchConstraintKind::ProjectedEqualPointLineDistances3 {
                workplane,
                a_point,
                a_line,
                b_point,
                b_line,
            } => {
                let Some(parts) = self.projected_equal_point_line_distances_exprs(
                    workplane,
                    [(a_point, a_line), (b_point, b_line)],
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected equal point-line distances", constraint.name),
                    parts.a_numerator * parts.b_denominator.clone()
                        - parts.b_numerator * parts.a_denominator.clone(),
                    SketchResidualStrategy::SquaredProjectedEqualPointLineDistances,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero first supporting line",
                    parts.a_denominator,
                    SketchResidualStrategy::SquaredProjectedEqualPointLineDistances,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero second supporting line",
                    parts.b_denominator,
                    SketchResidualStrategy::SquaredProjectedEqualPointLineDistances,
                );
            }
            SketchConstraintKind::EqualLengthLines2 { a, b } => {
                // Equal segment length has a square-root proposal reading, but
                // the exact-geometric-computation boundary is cleaner as
                // squared-length polynomial replay.
                let (Some(a), Some(b)) = (
                    self.line2_direction(a, constraint, rows),
                    self.line2_direction(b, constraint, rows),
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    squared_norm2(&a) - squared_norm2(&b),
                    SketchResidualStrategy::SquaredLineLengthEquality,
                );
            }
            SketchConstraintKind::LengthRatioLines2 {
                a,
                b,
                ref numerator,
                ref denominator,
            } => {
                // This keeps the exact proof in polynomial space. Squaring the
                // ratio is safe only after exact sign validation, otherwise a
                // negative ratio could be silently accepted.
                if !validate_length_ratio(
                    constraint,
                    numerator,
                    denominator,
                    SketchResidualStrategy::SquaredLineLengthRatio,
                    rows,
                ) {
                    return;
                }
                let (Some(a), Some(b)) = (
                    self.line2_direction(a, constraint, rows),
                    self.line2_direction(b, constraint, rows),
                ) else {
                    return;
                };
                let numerator_squared = Expr::real(numerator.clone() * numerator.clone());
                let denominator_squared = Expr::real(denominator.clone() * denominator.clone());
                let first_squared = squared_norm2(&a);
                let denominator_length_squared = squared_norm2(&b);
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    first_squared * denominator_squared
                        - denominator_length_squared.clone() * numerator_squared,
                    SketchResidualStrategy::SquaredLineLengthRatio,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} positive denominator length", constraint.name),
                    denominator_length_squared,
                    SketchResidualStrategy::SquaredLineLengthRatio,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
            }
            SketchConstraintKind::LengthDifferenceLines2 {
                longer,
                shorter,
                difference,
            } => {
                // Squaring loses the signs of both the length ordering and the parameter.
                // Replay each sign separately so the equations also handle zero difference.
                let (Some(longer), Some(shorter), Some(difference)) = (
                    self.line2_direction(longer, constraint, rows),
                    self.line2_direction(shorter, constraint, rows),
                    self.distance_expr(difference, constraint, rows),
                ) else {
                    return;
                };
                let longer_squared = squared_norm2(&longer);
                let shorter_squared = squared_norm2(&shorter);
                let difference_squared = difference.clone() * difference.clone();
                let sum_minus_difference =
                    longer_squared.clone() + shorter_squared.clone() - difference_squared.clone();
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} squared difference", constraint.name),
                    sum_minus_difference.clone() * sum_minus_difference
                        - Expr::int(4) * longer_squared.clone() * shorter_squared.clone(),
                    SketchResidualStrategy::SquaredLineLengthDifference,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} longer branch", constraint.name),
                    longer_squared - shorter_squared - difference_squared,
                    SketchResidualStrategy::SquaredLineLengthDifference,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} nonnegative difference", constraint.name),
                    difference,
                    SketchResidualStrategy::SquaredLineLengthDifference,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::EqualLineArcLength2 { line, arc } => {
                // Arc length is generally transcendental, so this package
                // keeps the boundary visible: polynomial endpoint-radius rows
                // prove the retained arc geometry, and the exact symbolic
                // squared `acos` residual proves the minor-sweep length
                // relation without adding a line-length square-root branch.
                // This is the exact-decision discipline exact replay policy applied without
                // pretending circular arc length is a polynomial predicate.
                let Some(parts) = self.line_arc_length_exprs(line, arc, constraint, rows) else {
                    return;
                };
                for (index, residual) in parts.endpoint_radius.into_iter().enumerate() {
                    let endpoint = if index == 0 { "start" } else { "end" };
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} arc {} radius", constraint.name, endpoint),
                        residual,
                        SketchResidualStrategy::LineArcLength,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} minor arc length", constraint.name),
                    parts.length_equality,
                    SketchResidualStrategy::LineArcLength,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "positive arc radius",
                    parts.radius,
                    SketchResidualStrategy::LineArcLength,
                );
            }
            SketchConstraintKind::EqualLineArcSweepLength2 { line, arc, sweep } => {
                // This is the branch-aware companion to the minor-arc package:
                // the signed cross-product predicate proves the retained
                // clockwise/counterclockwise major/minor choice, while the
                // exact `acos` row keeps circular sweep length non-polynomial
                // and report-bearing.
                let Some(parts) =
                    self.line_arc_sweep_length_exprs(line, arc, sweep, constraint, rows)
                else {
                    return;
                };
                for (index, residual) in parts.endpoint_radius.into_iter().enumerate() {
                    let endpoint = if index == 0 { "start" } else { "end" };
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} arc {} radius", constraint.name, endpoint),
                        residual,
                        SketchResidualStrategy::LineArcSweepLength,
                    );
                }
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} sweep branch", constraint.name),
                    parts.sweep_branch,
                    SketchResidualStrategy::LineArcSweepLength,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} sweep length", constraint.name),
                    parts.length_equality,
                    SketchResidualStrategy::LineArcSweepLength,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "positive arc radius",
                    parts.radius,
                    SketchResidualStrategy::LineArcSweepLength,
                );
            }
            SketchConstraintKind::ProjectedEqualLineArcSweepLength3 {
                workplane,
                line,
                arc,
                sweep,
            } => {
                // This is the 3D/workplane counterpart of the branch-aware
                // line-arc sweep package. The workplane unit guard proves the
                // projected metric, the arc rows prove the retained sweep
                // branch, and the exact `acos` length row remains
                // non-polynomial and report-bearing.
                let Some(parts) = self.projected_line_arc_sweep_length_exprs(
                    workplane, line, arc, sweep, constraint, rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                for (index, residual) in parts.arc.endpoint_radius.into_iter().enumerate() {
                    let endpoint = if index == 0 { "start" } else { "end" };
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} arc {} radius", constraint.name, endpoint),
                        residual,
                        SketchResidualStrategy::ProjectedLineArcSweepLength,
                    );
                }
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} sweep branch", constraint.name),
                    parts.arc.sweep_branch,
                    SketchResidualStrategy::ProjectedLineArcSweepLength,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected sweep length", constraint.name),
                    parts.arc.length_equality,
                    SketchResidualStrategy::ProjectedLineArcSweepLength,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "positive arc radius",
                    parts.arc.radius,
                    SketchResidualStrategy::ProjectedLineArcSweepLength,
                );
            }
            SketchConstraintKind::PointLineDistance2 {
                point,
                line,
                distance,
            } => {
                let (Some(point), Some((start, end)), Some(distance)) = (
                    self.point2_coordinates(point, constraint, rows),
                    self.line2_points(line, constraint, rows),
                    self.distance_expr(distance, constraint, rows),
                ) else {
                    return;
                };
                let direction = [
                    end.exprs[0].clone() - start.exprs[0].clone(),
                    end.exprs[1].clone() - start.exprs[1].clone(),
                ];
                let point_delta = [
                    point.exprs[0].clone() - start.exprs[0].clone(),
                    point.exprs[1].clone() - start.exprs[1].clone(),
                ];
                let cross = direction_cross2(&point_delta, &direction);
                let cross_squared = cross.clone() * cross;
                let distance_squared = distance.clone() * distance.clone();
                let direction_norm_squared = squared_norm2(&direction);
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    cross_squared - distance_squared * direction_norm_squared.clone(),
                    SketchResidualStrategy::SquaredPointLineDistance,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero supporting line",
                    direction_norm_squared,
                    SketchResidualStrategy::SquaredPointLineDistance,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} nonnegative distance", constraint.name),
                    distance,
                    SketchResidualStrategy::SquaredPointLineDistance,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::PointOnLine2 { point, line } => {
                let Some((incidence, direction)) =
                    self.point_line_incidence_exprs(point, line, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    incidence,
                    SketchResidualStrategy::PointLineIncidence,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero supporting direction",
                    squared_norm2(&direction),
                    SketchResidualStrategy::PointLineIncidence,
                );
            }
            SketchConstraintKind::EqualLengthPointLineDistance2 {
                length_line,
                point,
                distance_line,
            } => {
                let Some((equality, distance_denominator)) = self
                    .line_length_point_line_comparison(
                        length_line,
                        point,
                        distance_line,
                        constraint,
                        rows,
                    )
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    equality,
                    SketchResidualStrategy::SquaredLineLengthPointLineDistance,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero supporting line",
                    distance_denominator,
                    SketchResidualStrategy::SquaredLineLengthPointLineDistance,
                );
            }
            SketchConstraintKind::EqualPointLineDistances2 {
                a_point,
                a_line,
                b_point,
                b_line,
            } => {
                let Some((equality, a_denominator, b_denominator)) = self
                    .point_line_distance_comparison(
                        a_point, a_line, b_point, b_line, constraint, rows,
                    )
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    equality,
                    SketchResidualStrategy::SquaredEqualPointLineDistances,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero first supporting line",
                    a_denominator,
                    SketchResidualStrategy::SquaredEqualPointLineDistances,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero second supporting line",
                    b_denominator,
                    SketchResidualStrategy::SquaredEqualPointLineDistances,
                );
            }
            SketchConstraintKind::EqualRadius2 { a, b } => {
                // Radius equality is exact scalar equality over retained
                // circle/arc radius carriers. Positive-radius semantics remain
                // explicit preflight domains.
                let (Some(a), Some(b)) = (
                    self.circle_or_arc_radius_expr(a, constraint, rows),
                    self.circle_or_arc_radius_expr(b, constraint, rows),
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    a - b,
                    SketchResidualStrategy::RadiusEquality,
                );
            }
            SketchConstraintKind::Concentric2 { a, b } => {
                // Concentricity is exact center-coordinate equality over
                // retained circle/arc carriers. It is intentionally separate
                // from radius equality and from point-point coincidence so
                // failed-constraint reports preserve the source relation.
                let Some(parts) = self.concentric_exprs(a, b, constraint, rows) else {
                    return;
                };
                for (axis, residual) in parts.center.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} concentric center coordinate {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::Concentricity,
                    );
                }
            }
            SketchConstraintKind::Horizontal { line } => {
                let Some((start, end)) = self.line2_points(line, constraint, rows) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    start.exprs[1].clone() - end.exprs[1].clone(),
                    SketchResidualStrategy::CoordinateEquality,
                );
            }
            SketchConstraintKind::Vertical { line } => {
                let Some((start, end)) = self.line2_points(line, constraint, rows) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    start.exprs[0].clone() - end.exprs[0].clone(),
                    SketchResidualStrategy::CoordinateEquality,
                );
            }
            SketchConstraintKind::ParallelLines2 { a, b } => {
                let (Some(a), Some(b)) = (
                    self.line2_direction(a, constraint, rows),
                    self.line2_direction(b, constraint, rows),
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    direction_cross2(&a, &b),
                    SketchResidualStrategy::DirectionCrossProduct,
                );
                self.push_direction_guards(
                    problem,
                    rows,
                    constraint,
                    [&a, &b],
                    SketchResidualStrategy::DirectionCrossProduct,
                );
            }
            SketchConstraintKind::PerpendicularLines2 { a, b } => {
                let (Some(a), Some(b)) = (
                    self.line2_direction(a, constraint, rows),
                    self.line2_direction(b, constraint, rows),
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    direction_dot2(&a, &b),
                    SketchResidualStrategy::DirectionDotProduct,
                );
                self.push_direction_guards(
                    problem,
                    rows,
                    constraint,
                    [&a, &b],
                    SketchResidualStrategy::DirectionDotProduct,
                );
            }
            SketchConstraintKind::SameDirectionLines2 { a, b } => {
                let (Some(a), Some(b)) = (
                    self.line2_direction(a, constraint, rows),
                    self.line2_direction(b, constraint, rows),
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} parallel support", constraint.name),
                    direction_cross2(&a, &b),
                    SketchResidualStrategy::DirectionSameOrientation,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} orientation", constraint.name),
                    direction_dot2(&a, &b),
                    SketchResidualStrategy::DirectionSameOrientation,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
            }
            SketchConstraintKind::TangentSameDirectionLines2 { candidate, target } => {
                let (Some(candidate), Some(target)) = (
                    self.line2_direction(candidate, constraint, rows),
                    self.line2_direction(target, constraint, rows),
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} tangent support", constraint.name),
                    direction_cross2(&candidate, &target),
                    SketchResidualStrategy::TangentSameDirection,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} tangent orientation", constraint.name),
                    direction_dot2(&candidate, &target),
                    SketchResidualStrategy::TangentSameDirection,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
            }
            SketchConstraintKind::CubicLineTangent2 {
                cubic,
                parameter,
                line,
                line_endpoint,
            } => {
                // This is a retained differential cubic tangency package.
                // The cubic point and derivative are exact Bernstein
                // expressions, while acceptance is exact replay of endpoint
                // incidence, tangent support, and same-direction branch. No
                // derivative or line tangent is normalized by a proposal path.
                let Some(parts) = self.cubic_line_tangent_exprs(
                    cubic,
                    parameter,
                    line,
                    line_endpoint,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                for (axis, residual) in parts.endpoint_incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} cubic endpoint coordinate {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::CubicLineTangent,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} cubic tangent support", constraint.name),
                    parts.tangent_cross,
                    SketchResidualStrategy::CubicLineTangent,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} cubic tangent orientation", constraint.name),
                    parts.tangent_dot,
                    SketchResidualStrategy::CubicLineTangent,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
            }
            SketchConstraintKind::ProjectedCubicLineTangent3 {
                workplane,
                cubic,
                parameter,
                line,
                line_endpoint,
            } => {
                // This is the projected counterpart of retained cubic/line
                // tangency: exact workplane-frame replay, exact Bernstein
                // cubic point/derivative replay, and an explicit tangent
                // orientation branch. The candidate path never normalizes the
                // projected line tangent or cubic derivative.
                let Some(parts) = self.projected_cubic_line_tangent_exprs(
                    workplane,
                    cubic,
                    parameter,
                    line,
                    line_endpoint,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit quaternion", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                for (axis, residual) in parts.tangent.endpoint_incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!(
                            "{} projected cubic endpoint coordinate {axis}",
                            constraint.name
                        ),
                        residual,
                        SketchResidualStrategy::ProjectedCubicLineTangent,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected cubic tangent support", constraint.name),
                    parts.tangent.tangent_cross,
                    SketchResidualStrategy::ProjectedCubicLineTangent,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected cubic tangent orientation", constraint.name),
                    parts.tangent.tangent_dot,
                    SketchResidualStrategy::ProjectedCubicLineTangent,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
            }
            SketchConstraintKind::ProjectedCubicCurveLineTangent3 {
                workplane,
                cubic,
                parameter,
                line,
                line_endpoint,
            } => {
                // This extends projected cubic/line tangency to a retained 3D
                // cubic carrier. The cubic control net and line tangent are
                // projected through the same certified workplane frame before
                // exact Bernstein point/derivative replay.
                let Some(parts) = self.projected_cubic_curve_line_tangent_exprs(
                    workplane,
                    cubic,
                    parameter,
                    line,
                    line_endpoint,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit quaternion", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                for (axis, residual) in parts.tangent.endpoint_incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!(
                            "{} projected 3D cubic endpoint coordinate {axis}",
                            constraint.name
                        ),
                        residual,
                        SketchResidualStrategy::ProjectedCubicCurveLineTangent,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected 3D cubic tangent support", constraint.name),
                    parts.tangent.tangent_cross,
                    SketchResidualStrategy::ProjectedCubicCurveLineTangent,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected 3D cubic tangent orientation", constraint.name),
                    parts.tangent.tangent_dot,
                    SketchResidualStrategy::ProjectedCubicCurveLineTangent,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
            }
            SketchConstraintKind::ProjectedCubicCurveCubicCurveTangent3 {
                workplane,
                first,
                first_parameter,
                second,
                second_parameter,
            } => {
                // This is the workplane-projected analogue of retained
                // cubic/cubic G1 tangency. Both 3D control nets are projected
                // first, then exact Bernstein point/derivative replay supplies
                // the proof rows.
                let Some(parts) = self.projected_cubic_curve_cubic_curve_tangent_exprs(
                    workplane,
                    first,
                    first_parameter,
                    second,
                    second_parameter,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit quaternion", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                for (axis, residual) in parts.tangent.point_incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!(
                            "{} projected 3D cubic/cubic point coordinate {axis}",
                            constraint.name
                        ),
                        residual,
                        SketchResidualStrategy::ProjectedCubicCurveCubicCurveTangent,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!(
                        "{} projected 3D cubic/cubic tangent support",
                        constraint.name
                    ),
                    parts.tangent.tangent_cross,
                    SketchResidualStrategy::ProjectedCubicCurveCubicCurveTangent,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!(
                        "{} projected 3D cubic/cubic tangent orientation",
                        constraint.name
                    ),
                    parts.tangent.tangent_dot,
                    SketchResidualStrategy::ProjectedCubicCurveCubicCurveTangent,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
            }
            SketchConstraintKind::ArcCubicTangent2 {
                arc,
                arc_endpoint,
                cubic,
                parameter,
                orientation,
            } => {
                let Some(parts) = self.arc_cubic_tangent_exprs(
                    arc,
                    arc_endpoint,
                    cubic,
                    parameter,
                    orientation,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} arc endpoint radius", constraint.name),
                    parts.arc_endpoint_radius,
                    SketchResidualStrategy::ArcCubicTangent,
                );
                for (axis, residual) in parts.endpoint_incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} cubic endpoint coordinate {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::ArcCubicTangent,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} radius cubic perpendicular", constraint.name),
                    parts.radius_perpendicular,
                    SketchResidualStrategy::ArcCubicTangent,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} cubic tangent orientation", constraint.name),
                    parts.orientation,
                    SketchResidualStrategy::ArcCubicTangent,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "positive arc radius",
                    parts.radius,
                    SketchResidualStrategy::ArcCubicTangent,
                );
            }
            SketchConstraintKind::ArcArcTangent2 {
                first,
                first_endpoint,
                second,
                second_endpoint,
                branch,
            } => {
                let Some(parts) = self.arc_arc_tangent_exprs(
                    first,
                    first_endpoint,
                    second,
                    second_endpoint,
                    branch,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                for (index, residual) in parts.endpoint_radius.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} arc endpoint radius {index}", constraint.name),
                        residual,
                        SketchResidualStrategy::ArcArcTangent,
                    );
                }
                for (axis, residual) in parts.endpoint_incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} endpoint coordinate {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::ArcArcTangent,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} radius collinearity", constraint.name),
                    parts.radius_cross,
                    SketchResidualStrategy::ArcArcTangent,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} radius branch", constraint.name),
                    parts.radius_branch,
                    SketchResidualStrategy::ArcArcTangent,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
                for (label, radius) in ["positive first radius", "positive second radius"]
                    .into_iter()
                    .zip(parts.radii)
                {
                    self.push_positive_guard(
                        problem,
                        rows,
                        constraint,
                        label,
                        radius,
                        SketchResidualStrategy::ArcArcTangent,
                    );
                }
            }
            SketchConstraintKind::ArcCubicSecondOrderContact2 {
                arc,
                arc_endpoint,
                cubic,
                parameter,
                orientation,
            } => {
                let Some(parts) = self.arc_cubic_second_order_contact_exprs(
                    arc,
                    arc_endpoint,
                    cubic,
                    parameter,
                    orientation,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} arc endpoint radius", constraint.name),
                    parts.tangent.arc_endpoint_radius,
                    SketchResidualStrategy::ArcCubicSecondOrderContact,
                );
                for (axis, residual) in parts.tangent.endpoint_incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} cubic endpoint coordinate {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::ArcCubicSecondOrderContact,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} radius cubic perpendicular", constraint.name),
                    parts.tangent.radius_perpendicular,
                    SketchResidualStrategy::ArcCubicSecondOrderContact,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} cubic tangent orientation", constraint.name),
                    parts.tangent.orientation,
                    SketchResidualStrategy::ArcCubicSecondOrderContact,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} cubic second order circle contact", constraint.name),
                    parts.second_order_contact,
                    SketchResidualStrategy::ArcCubicSecondOrderContact,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "positive arc radius",
                    parts.tangent.radius,
                    SketchResidualStrategy::ArcCubicSecondOrderContact,
                );
            }
            SketchConstraintKind::CubicCubicTangent2 {
                first,
                first_parameter,
                second,
                second_parameter,
            } => {
                // This is the curve/curve differential package: exact
                // Bernstein point coincidence plus unnormalized derivative
                // cross/dot predicates. Strict orientation excludes stationary derivatives.
                let Some(parts) = self.cubic_cubic_tangent_exprs(
                    first,
                    first_parameter,
                    second,
                    second_parameter,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                for (axis, residual) in parts.point_incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} cubic point coordinate {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::CubicCubicTangent,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} cubic tangent support", constraint.name),
                    parts.tangent_cross,
                    SketchResidualStrategy::CubicCubicTangent,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} cubic tangent orientation", constraint.name),
                    parts.tangent_dot,
                    SketchResidualStrategy::CubicCubicTangent,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
            }
            SketchConstraintKind::CubicCubicG2Continuity2 {
                first,
                first_parameter,
                second,
                second_parameter,
            } => {
                // Geometric G2 continuity compares signed curvature after
                // clearing speed denominators. This keeps the branch evidence
                // exact and avoids normalizing derivatives into primitive
                // curvature values.
                let Some(parts) = self.cubic_cubic_g2_exprs(
                    first,
                    first_parameter,
                    second,
                    second_parameter,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                for (axis, residual) in parts.point_incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} g2 cubic point coordinate {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::CubicCubicG2Continuity,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} g2 cubic tangent support", constraint.name),
                    parts.tangent_cross,
                    SketchResidualStrategy::CubicCubicG2Continuity,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} g2 cubic tangent orientation", constraint.name),
                    parts.tangent_dot,
                    SketchResidualStrategy::CubicCubicG2Continuity,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} g2 curvature magnitude", constraint.name),
                    parts.curvature_magnitude,
                    SketchResidualStrategy::CubicCubicG2Continuity,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} g2 curvature sign", constraint.name),
                    parts.curvature_sign,
                    SketchResidualStrategy::CubicCubicG2Continuity,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::CubicCubicC2Continuity2 {
                first,
                first_parameter,
                second,
                second_parameter,
            } => {
                // Parametric C2 equates point, velocity, and
                // acceleration vectors exactly, preserving the retained
                // parameterization as proof input.
                let Some(parts) = self.cubic_cubic_c2_exprs(
                    first,
                    first_parameter,
                    second,
                    second_parameter,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                for (axis, residual) in parts.point.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} c2 point coordinate {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::CubicCubicC2Continuity,
                    );
                }
                for (axis, residual) in parts.first_derivative.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} c2 first derivative {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::CubicCubicC2Continuity,
                    );
                }
                for (axis, residual) in parts.second_derivative.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} c2 second derivative {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::CubicCubicC2Continuity,
                    );
                }
            }
            SketchConstraintKind::ProjectedCubicCurveCubicCurveC2Continuity3 {
                workplane,
                first,
                first_parameter,
                second,
                second_parameter,
            } => {
                // Projected parametric C2 keeps the same strict retained
                // parameterization as ordinary cubic C2, but proves every
                // coordinate after exact workplane projection.
                let Some(parts) = self.projected_cubic_curve_cubic_curve_c2_exprs(
                    workplane,
                    first,
                    first_parameter,
                    second,
                    second_parameter,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit quaternion", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                for (axis, residual) in parts.c2.point.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!(
                            "{} projected 3D c2 point coordinate {axis}",
                            constraint.name
                        ),
                        residual,
                        SketchResidualStrategy::ProjectedCubicCurveCubicCurveC2Continuity,
                    );
                }
                for (axis, residual) in parts.c2.first_derivative.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!(
                            "{} projected 3D c2 first derivative {axis}",
                            constraint.name
                        ),
                        residual,
                        SketchResidualStrategy::ProjectedCubicCurveCubicCurveC2Continuity,
                    );
                }
                for (axis, residual) in parts.c2.second_derivative.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!(
                            "{} projected 3D c2 second derivative {axis}",
                            constraint.name
                        ),
                        residual,
                        SketchResidualStrategy::ProjectedCubicCurveCubicCurveC2Continuity,
                    );
                }
            }
            SketchConstraintKind::ProjectedCubicCurveCubicCurveG2Continuity3 {
                workplane,
                first,
                first_parameter,
                second,
                second_parameter,
            } => {
                // Projected geometric G2 compares signed curvature after
                // clearing speed denominators in the exact projected workplane
                // coordinates; it deliberately does not equate accelerations.
                let Some(parts) = self.projected_cubic_curve_cubic_curve_g2_exprs(
                    workplane,
                    first,
                    first_parameter,
                    second,
                    second_parameter,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit quaternion", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                for (axis, residual) in parts.g2.point_incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!(
                            "{} projected 3D g2 point coordinate {axis}",
                            constraint.name
                        ),
                        residual,
                        SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected 3D g2 tangent support", constraint.name),
                    parts.g2.tangent_cross,
                    SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected 3D g2 tangent orientation", constraint.name),
                    parts.g2.tangent_dot,
                    SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected 3D g2 curvature magnitude", constraint.name),
                    parts.g2.curvature_magnitude,
                    SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected 3D g2 curvature sign", constraint.name),
                    parts.g2.curvature_sign,
                    SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::ArcLineTangent2 {
                arc,
                arc_endpoint,
                line,
                line_endpoint,
                orientation,
            } => {
                let Some(parts) = self.arc_line_tangent_exprs(
                    arc,
                    arc_endpoint,
                    line,
                    line_endpoint,
                    orientation,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} arc endpoint radius", constraint.name),
                    parts.arc_endpoint_radius,
                    SketchResidualStrategy::ArcLineTangent,
                );
                for (axis, residual) in parts.endpoint_incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} endpoint coordinate {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::ArcLineTangent,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} radius perpendicular", constraint.name),
                    parts.radius_perpendicular,
                    SketchResidualStrategy::ArcLineTangent,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} tangent orientation", constraint.name),
                    parts.orientation,
                    SketchResidualStrategy::ArcLineTangent,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "positive arc radius",
                    parts.radius,
                    SketchResidualStrategy::ArcLineTangent,
                );
            }
            SketchConstraintKind::ProjectedArcLineTangent3 {
                workplane,
                arc,
                arc_endpoint,
                line,
                line_endpoint,
                orientation,
            } => {
                let Some(parts) = self.projected_arc_line_tangent_exprs(
                    workplane,
                    arc,
                    arc_endpoint,
                    line,
                    line_endpoint,
                    orientation,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} arc endpoint radius", constraint.name),
                    parts.tangent.arc_endpoint_radius,
                    SketchResidualStrategy::ProjectedArcLineTangent,
                );
                for (axis, residual) in parts.tangent.endpoint_incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} projected endpoint coordinate {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::ProjectedArcLineTangent,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected radius perpendicular", constraint.name),
                    parts.tangent.radius_perpendicular,
                    SketchResidualStrategy::ProjectedArcLineTangent,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected tangent orientation", constraint.name),
                    parts.tangent.orientation,
                    SketchResidualStrategy::ProjectedArcLineTangent,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "positive arc radius",
                    parts.tangent.radius,
                    SketchResidualStrategy::ProjectedArcLineTangent,
                );
            }
            SketchConstraintKind::ProjectedArcCubicCurveTangent3 {
                workplane,
                arc,
                arc_endpoint,
                cubic,
                parameter,
                orientation,
            } => {
                let Some(parts) = self.projected_arc_cubic_curve_tangent_exprs(
                    workplane,
                    arc,
                    arc_endpoint,
                    cubic,
                    parameter,
                    orientation,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected arc cubic endpoint radius", constraint.name),
                    parts.tangent.arc_endpoint_radius,
                    SketchResidualStrategy::ProjectedArcCubicCurveTangent,
                );
                for (axis, residual) in parts.tangent.endpoint_incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!(
                            "{} projected cubic endpoint coordinate {axis}",
                            constraint.name
                        ),
                        residual,
                        SketchResidualStrategy::ProjectedArcCubicCurveTangent,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected cubic radius perpendicular", constraint.name),
                    parts.tangent.radius_perpendicular,
                    SketchResidualStrategy::ProjectedArcCubicCurveTangent,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected cubic tangent orientation", constraint.name),
                    parts.tangent.orientation,
                    SketchResidualStrategy::ProjectedArcCubicCurveTangent,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "positive arc radius",
                    parts.tangent.radius,
                    SketchResidualStrategy::ProjectedArcCubicCurveTangent,
                );
            }
            SketchConstraintKind::ProjectedArcCubicCurveSecondOrderContact3 {
                workplane,
                arc,
                arc_endpoint,
                cubic,
                parameter,
                orientation,
            } => {
                let Some(parts) = self.projected_arc_cubic_curve_second_order_contact_exprs(
                    workplane,
                    arc,
                    arc_endpoint,
                    cubic,
                    parameter,
                    orientation,
                    constraint,
                    rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected arc cubic endpoint radius", constraint.name),
                    parts.contact.tangent.arc_endpoint_radius,
                    SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact,
                );
                for (axis, residual) in parts
                    .contact
                    .tangent
                    .endpoint_incidence
                    .into_iter()
                    .enumerate()
                {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!(
                            "{} projected cubic endpoint coordinate {axis}",
                            constraint.name
                        ),
                        residual,
                        SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected cubic radius perpendicular", constraint.name),
                    parts.contact.tangent.radius_perpendicular,
                    SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected cubic tangent orientation", constraint.name),
                    parts.contact.tangent.orientation,
                    SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!(
                        "{} projected cubic second order circle contact",
                        constraint.name
                    ),
                    parts.contact.second_order_contact,
                    SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "positive arc radius",
                    parts.contact.tangent.radius,
                    SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact,
                );
            }
            SketchConstraintKind::EqualAngleLines2 { a, b, c, d } => {
                let (Some(a), Some(b), Some(c), Some(d)) = (
                    self.line2_direction(a, constraint, rows),
                    self.line2_direction(b, constraint, rows),
                    self.line2_direction(c, constraint, rows),
                    self.line2_direction(d, constraint, rows),
                ) else {
                    return;
                };
                let strategy = SketchResidualStrategy::SquaredCosineAngleEquality;
                let (squared_cosine, dot_product) = unsigned_angle_comparisons(&a, &b, &c, &d);
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    squared_cosine,
                    strategy,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} cosine sign", constraint.name),
                    dot_product,
                    strategy,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
                for (label, direction) in [
                    ("nonzero direction a", &a),
                    ("nonzero direction b", &b),
                    ("nonzero direction c", &c),
                    ("nonzero direction d", &d),
                ] {
                    self.push_positive_guard(
                        problem,
                        rows,
                        constraint,
                        label,
                        squared_norm2(direction),
                        strategy,
                    );
                }
            }
            SketchConstraintKind::EqualOrientedAngleLines2 { a, b, c, d } => {
                // Branch-sensitive angle equality is certified by the exact
                // angle vector `(dot, cross)`. The exact-decision discipline motivates avoiding
                // `atan2` in the proof path; the second row is a predicate that
                // rejects the opposite angle-vector branch and either zero angle vector.
                let Some(parts) = self.oriented_angle_exprs(a, b, c, d, constraint, rows) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} angle vector collinearity", constraint.name),
                    parts.angle_vector_collinear,
                    SketchResidualStrategy::OrientedAngleEquality,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} same angle branch", constraint.name),
                    parts.same_branch,
                    SketchResidualStrategy::OrientedAngleEquality,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
            }
            SketchConstraintKind::ProjectedEqualOrientedAngleLines3 {
                workplane,
                a,
                b,
                c,
                d,
            } => {
                // This is the workplane-projected 3D angle package. The
                // workplane unit guard is part of the proof because the U/V
                // metric is valid only for a certified frame. Once the 3D
                // directions are projected, the same exact `(dot, cross)`
                // angle-vector rows used by `EqualOrientedAngleLines2`
                // certify equality and branch without `atan2`.
                let Some(parts) =
                    self.projected_oriented_angle_exprs(workplane, a, b, c, d, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected angle vector collinearity", constraint.name),
                    parts.angle.angle_vector_collinear,
                    SketchResidualStrategy::ProjectedOrientedAngleEquality,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected same angle branch", constraint.name),
                    parts.angle.same_branch,
                    SketchResidualStrategy::ProjectedOrientedAngleEquality,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
            }
            SketchConstraintKind::ProjectedParallelLines3 { workplane, a, b } => {
                let Some(parts) =
                    self.projected_direction_relation_exprs(workplane, a, b, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected parallel", constraint.name),
                    direction_cross2(&parts.a, &parts.b),
                    SketchResidualStrategy::ProjectedDirectionCrossProduct,
                );
                self.push_direction_guards(
                    problem,
                    rows,
                    constraint,
                    [&parts.a, &parts.b],
                    SketchResidualStrategy::ProjectedDirectionCrossProduct,
                );
            }
            SketchConstraintKind::ProjectedPerpendicularLines3 { workplane, a, b } => {
                let Some(parts) =
                    self.projected_direction_relation_exprs(workplane, a, b, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected perpendicular", constraint.name),
                    direction_dot2(&parts.a, &parts.b),
                    SketchResidualStrategy::ProjectedDirectionDotProduct,
                );
                self.push_direction_guards(
                    problem,
                    rows,
                    constraint,
                    [&parts.a, &parts.b],
                    SketchResidualStrategy::ProjectedDirectionDotProduct,
                );
            }
            SketchConstraintKind::ProjectedSameDirectionLines3 { workplane, a, b } => {
                let Some(parts) =
                    self.projected_direction_relation_exprs(workplane, a, b, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected parallel support", constraint.name),
                    direction_cross2(&parts.a, &parts.b),
                    SketchResidualStrategy::ProjectedDirectionSameOrientation,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected orientation", constraint.name),
                    direction_dot2(&parts.a, &parts.b),
                    SketchResidualStrategy::ProjectedDirectionSameOrientation,
                    ConstraintKind::GreaterThan,
                    Real::one(),
                );
            }
            SketchConstraintKind::AtMidpoint2 { point, a, b } => {
                // the exact-geometric-computation model makes
                // exact predicates the decision boundary. The midpoint
                // relation therefore lowers to integer-coefficient linear
                // equations instead of computing a rounded midpoint.
                let (Some(point), Some(a), Some(b)) = (
                    self.point2_coordinates(point, constraint, rows),
                    self.point2_coordinates(a, constraint, rows),
                    self.point2_coordinates(b, constraint, rows),
                ) else {
                    return;
                };
                for axis in 0..2 {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} coordinate {axis}", constraint.name),
                        Expr::int(2) * point.exprs[axis].clone()
                            - a.exprs[axis].clone()
                            - b.exprs[axis].clone(),
                        SketchResidualStrategy::MidpointCoordinateEquality,
                    );
                }
            }
            SketchConstraintKind::SymmetricHorizontal2 { a, b, ref axis_y } => {
                // Horizontal symmetry is exact affine replay: matching x
                // coordinates and a y-coordinate sum fixed to twice the exact
                // mirror axis. No midpoint rounding is introduced.
                let (Some(a), Some(b)) = (
                    self.point2_coordinates(a, constraint, rows),
                    self.point2_coordinates(b, constraint, rows),
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} x coordinate", constraint.name),
                    a.exprs[0].clone() - b.exprs[0].clone(),
                    SketchResidualStrategy::AxisSymmetryCoordinateEquality,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} y mirror", constraint.name),
                    a.exprs[1].clone() + b.exprs[1].clone()
                        - Expr::real(axis_y.clone() * Real::from(2)),
                    SketchResidualStrategy::AxisSymmetryCoordinateEquality,
                );
            }
            SketchConstraintKind::SymmetricVertical2 { a, b, ref axis_x } => {
                // Vertical symmetry mirrors the horizontal package with exact
                // affine rows. The retained axis value is proof input, not an
                // editor tolerance.
                let (Some(a), Some(b)) = (
                    self.point2_coordinates(a, constraint, rows),
                    self.point2_coordinates(b, constraint, rows),
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} y coordinate", constraint.name),
                    a.exprs[1].clone() - b.exprs[1].clone(),
                    SketchResidualStrategy::AxisSymmetryCoordinateEquality,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} x mirror", constraint.name),
                    a.exprs[0].clone() + b.exprs[0].clone()
                        - Expr::real(axis_x.clone() * Real::from(2)),
                    SketchResidualStrategy::AxisSymmetryCoordinateEquality,
                );
            }
            SketchConstraintKind::SymmetricLine2 { a, b, axis } => {
                let (Some(a), Some(b), Some((start, end))) = (
                    self.point2_coordinates(a, constraint, rows),
                    self.point2_coordinates(b, constraint, rows),
                    self.line2_points(axis, constraint, rows),
                ) else {
                    return;
                };
                let axis_direction = [
                    end.exprs[0].clone() - start.exprs[0].clone(),
                    end.exprs[1].clone() - start.exprs[1].clone(),
                ];
                let doubled_midpoint_delta = [
                    a.exprs[0].clone() + b.exprs[0].clone() - Expr::int(2) * start.exprs[0].clone(),
                    a.exprs[1].clone() + b.exprs[1].clone() - Expr::int(2) * start.exprs[1].clone(),
                ];
                let point_delta = [
                    a.exprs[0].clone() - b.exprs[0].clone(),
                    a.exprs[1].clone() - b.exprs[1].clone(),
                ];
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} midpoint on axis", constraint.name),
                    direction_cross2(&doubled_midpoint_delta, &axis_direction),
                    SketchResidualStrategy::LineSymmetryPolynomial,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} perpendicular offset", constraint.name),
                    direction_dot2(&point_delta, &axis_direction),
                    SketchResidualStrategy::LineSymmetryPolynomial,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero mirror axis",
                    squared_norm2(&axis_direction),
                    SketchResidualStrategy::LineSymmetryPolynomial,
                );
            }
            SketchConstraintKind::ProjectedSymmetricLine3 {
                workplane,
                a,
                b,
                axis,
            } => {
                let Some(parts) =
                    self.projected_line_symmetry_exprs(workplane, a, b, axis, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected midpoint on axis", constraint.name),
                    parts.midpoint_on_axis,
                    SketchResidualStrategy::ProjectedLineSymmetryPolynomial,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected perpendicular offset", constraint.name),
                    parts.perpendicular_offset,
                    SketchResidualStrategy::ProjectedLineSymmetryPolynomial,
                );
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero projected mirror axis",
                    squared_norm2(&parts.axis_direction),
                    SketchResidualStrategy::ProjectedLineSymmetryPolynomial,
                );
            }
            SketchConstraintKind::SymmetricWorkplane3 { a, b, workplane } => {
                let Some(parts) = self.workplane_symmetry_exprs(workplane, a, b, constraint, rows)
                else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    parts.unit_guard,
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} midpoint on workplane", constraint.name),
                    parts.midpoint_plane,
                    SketchResidualStrategy::WorkplaneSymmetryPolynomial,
                );
                for (axis, residual) in parts.normal_offset_cross.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} normal offset cross {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::WorkplaneSymmetryPolynomial,
                    );
                }
            }
            SketchConstraintKind::PointOnCircle { point, circle } => {
                let Some((distance_squared, radius)) =
                    self.circle_incidence_terms(point, circle, constraint, rows)
                else {
                    return;
                };
                let residual = distance_squared - radius.clone() * radius.clone();
                let strategy = SketchResidualStrategy::SquaredIncidence;
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    residual,
                    strategy,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} nonnegative radius", constraint.name),
                    radius,
                    strategy,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::PointOnArc2 { point, arc, sweep } => {
                let Some(parts) =
                    self.point_arc_incidence_exprs(point, arc, sweep, constraint, rows)
                else {
                    return;
                };
                for (index, residual) in parts.endpoint_radius.into_iter().enumerate() {
                    let endpoint = if index == 0 { "start" } else { "end" };
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} arc {} radius", constraint.name, endpoint),
                        residual,
                        SketchResidualStrategy::PointArcIncidence,
                    );
                }
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} point radius", constraint.name),
                    parts.point_radius,
                    SketchResidualStrategy::PointArcIncidence,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} arc sweep branch", constraint.name),
                    parts.sweep_branch,
                    SketchResidualStrategy::PointArcIncidence,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
                for (index, residual) in parts.point_branch.into_iter().enumerate() {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} point branch {index}", constraint.name),
                        residual,
                        SketchResidualStrategy::PointArcIncidence,
                        ConstraintKind::GreaterOrEqual,
                        Real::one(),
                    );
                }
                self.push_positive_guard(
                    problem,
                    rows,
                    constraint,
                    "positive arc radius",
                    parts.radius,
                    SketchResidualStrategy::PointArcIncidence,
                );
            }
            SketchConstraintKind::PointOnCubic2 {
                point,
                cubic,
                parameter,
            } => {
                let Some(residuals) =
                    self.point_on_cubic2_exprs(point, cubic, parameter, constraint, rows)
                else {
                    return;
                };
                for (axis, residual) in residuals.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} cubic coordinate {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::CubicBezierIncidence,
                    );
                }
            }
            SketchConstraintKind::ProjectedPointOnCubic3 {
                workplane,
                point,
                cubic,
                parameter,
            } => {
                let Some(parts) = self.projected_point_on_cubic3_exprs(
                    workplane, point, cubic, parameter, constraint, rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                for (axis, residual) in parts.incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} projected cubic coordinate {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::ProjectedCubicBezierIncidence,
                    );
                }
            }
            SketchConstraintKind::ProjectedPointOnCubicCurve3 {
                workplane,
                point,
                cubic,
                parameter,
            } => {
                let Some(parts) = self.projected_point_on_cubic_curve3_exprs(
                    workplane, point, cubic, parameter, constraint, rows,
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    format!("{} workplane unit", constraint.name),
                    unit_quaternion_residual(&parts.quaternion),
                    SketchResidualStrategy::WorkplaneUnitQuaternion,
                );
                for (axis, residual) in parts.incidence.into_iter().enumerate() {
                    self.push_residual(
                        problem,
                        rows,
                        constraint,
                        format!("{} projected 3D cubic coordinate {axis}", constraint.name),
                        residual,
                        SketchResidualStrategy::ProjectedCubicCurveIncidence,
                    );
                }
            }
            SketchConstraintKind::ParameterRange {
                parameter,
                ref lower,
                ref upper,
            } => {
                let Some(parameter_expr) = self.parameter_expr(parameter, constraint, rows) else {
                    return;
                };
                if let Some(lower) = lower {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} lower", constraint.name),
                        parameter_expr.clone() - Expr::real(lower.clone()),
                        SketchResidualStrategy::ParameterRange,
                        ConstraintKind::GreaterOrEqual,
                        Real::one(),
                    );
                }
                if let Some(upper) = upper {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} upper", constraint.name),
                        parameter_expr - Expr::real(upper.clone()),
                        SketchResidualStrategy::ParameterRange,
                        ConstraintKind::LessOrEqual,
                        Real::one(),
                    );
                }
                if lower.is_none() && upper.is_none() {
                    rows.push(SketchGeneratedRow {
                        constraint: constraint.handle,
                        residual_index: None,
                        name: constraint.name.clone(),
                        strategy: Some(SketchResidualStrategy::ParameterRange),
                        status: SketchGeneratedRowStatus::ReferenceOnly,
                    });
                }
            }
            SketchConstraintKind::ParameterOrdering { lower, upper } => {
                let (Some(lower_expr), Some(upper_expr)) = (
                    self.parameter_expr(lower, constraint, rows),
                    self.parameter_expr(upper, constraint, rows),
                ) else {
                    return;
                };
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    upper_expr - lower_expr,
                    SketchResidualStrategy::ParameterOrdering,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::ParameterMargin {
                lower,
                upper,
                ref margin,
            } => {
                if !validate_parameter_margin(constraint, margin, rows) {
                    return;
                }
                let (Some(lower_expr), Some(upper_expr)) = (
                    self.parameter_expr(lower, constraint, rows),
                    self.parameter_expr(upper, constraint, rows),
                ) else {
                    return;
                };
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    upper_expr - lower_expr - Expr::real(margin.clone()),
                    SketchResidualStrategy::ParameterMargin,
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::StayNearParameter {
                parameter,
                ref target,
                ref weight,
            } => {
                let Some(parameter_expr) = self.parameter_expr(parameter, constraint, rows) else {
                    return;
                };
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    parameter_expr - Expr::real(target.clone()),
                    SketchResidualStrategy::SoftObjective,
                    ConstraintKind::Soft,
                    weight.clone(),
                );
            }
        }
    }

    /// Preserve one source-attributed strict positivity row for each direction of a line pair.
    fn push_direction_guards(
        &self,
        problem: &mut Problem,
        rows: &mut Vec<SketchGeneratedRow>,
        constraint: &SketchConstraint,
        directions: [&[Expr; 2]; 2],
        strategy: SketchResidualStrategy,
    ) {
        for (label, direction) in ["nonzero first direction", "nonzero second direction"]
            .into_iter()
            .zip(directions)
        {
            self.push_positive_guard(
                problem,
                rows,
                constraint,
                label,
                squared_norm2(direction),
                strategy,
            );
        }
    }

    /// Require strict positivity of the named operand expression at the candidate and retain
    /// the source constraint and strategy in the generic row.
    fn push_positive_guard(
        &self,
        problem: &mut Problem,
        rows: &mut Vec<SketchGeneratedRow>,
        constraint: &SketchConstraint,
        label: &str,
        residual: Expr,
        strategy: SketchResidualStrategy,
    ) {
        self.push_residual_with_kind(
            problem,
            rows,
            constraint,
            format!("{} {label}", constraint.name),
            residual,
            strategy,
            ConstraintKind::GreaterThan,
            Real::one(),
        );
    }

    /// Append a unit-weight equality and record its source constraint and proof strategy.
    fn push_residual(
        &self,
        problem: &mut Problem,
        rows: &mut Vec<SketchGeneratedRow>,
        constraint: &SketchConstraint,
        name: String,
        residual: Expr,
        strategy: SketchResidualStrategy,
    ) {
        self.push_residual_with_kind(
            problem,
            rows,
            constraint,
            name,
            residual,
            strategy,
            ConstraintKind::Equality,
            Real::one(),
        );
    }

    #[allow(clippy::too_many_arguments)]
    /// Inherit the source active flag, append the weighted residual and attach its new
    /// zero-based index to the provenance row.
    fn push_residual_with_kind(
        &self,
        problem: &mut Problem,
        rows: &mut Vec<SketchGeneratedRow>,
        constraint: &SketchConstraint,
        name: String,
        residual: Expr,
        strategy: SketchResidualStrategy,
        kind: ConstraintKind,
        weight: Real,
    ) {
        let residual_index = problem.constraints.len();
        let mut lowered = Constraint::equality(name.clone(), residual);
        lowered.kind = kind;
        lowered.active = constraint.active;
        lowered.weight = weight;
        problem.add_constraint(lowered);
        rows.push(SketchGeneratedRow {
            constraint: constraint.handle,
            residual_index: Some(residual_index),
            name,
            strategy: Some(strategy),
            status: SketchGeneratedRowStatus::Generated,
        });
    }

    /// Resolve an entity handle as an index into this sketch’s retained entities.
    fn entity(&self, handle: SketchEntityHandle) -> Option<&SketchEntity> {
        self.entities.get(handle.0 as usize)
    }

    /// Build a symbol with the stored parameter handle and name, or record the missing
    /// parameter on the source constraint.
    fn parameter_expr(
        &self,
        handle: SketchParameterHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<Expr> {
        let Some(parameter) = self.parameters.get(handle.0 as usize) else {
            rows.push(SketchGeneratedRow {
                constraint: constraint.handle,
                residual_index: None,
                name: constraint.name.clone(),
                strategy: None,
                status: SketchGeneratedRowStatus::MissingParameter(handle),
            });
            return None;
        };
        Some(Expr::symbol(
            SymbolId(parameter.handle.0),
            parameter.name.clone(),
        ))
    }

    /// Resolve a planar or spatial point’s component parameters in coordinate order. Preserve
    /// the source handle for dimension diagnostics.
    fn point_coordinates(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<CoordinateExprs> {
        let Some(entity) = self.entity(handle) else {
            rows.push(missing_entity_row(constraint, handle));
            return None;
        };
        let exprs = match &entity.kind {
            SketchEntityKind::Point2D(point) => vec![
                self.parameter_expr(point.x, constraint, rows)?,
                self.parameter_expr(point.y, constraint, rows)?,
            ],
            SketchEntityKind::Point3D(point) => vec![
                self.parameter_expr(point.x, constraint, rows)?,
                self.parameter_expr(point.y, constraint, rows)?,
                self.parameter_expr(point.z, constraint, rows)?,
            ],
            _ => {
                rows.push(wrong_entity_row(constraint, handle, "point"));
                return None;
            }
        };
        Some(CoordinateExprs { handle, exprs })
    }

    /// Require a distance entity and resolve its retained scalar symbol. Append a diagnostic
    /// for the first missing or incompatible reference.
    fn distance_expr(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<Expr> {
        let Some(entity) = self.entity(handle) else {
            rows.push(missing_entity_row(constraint, handle));
            return None;
        };
        let SketchEntityKind::Distance(distance) = &entity.kind else {
            rows.push(wrong_entity_row(constraint, handle, "distance"));
            return None;
        };
        self.parameter_expr(distance.value, constraint, rows)
    }

    /// Resolve only the retained distance entity and parameter of a planar circle or arc.
    fn circle_or_arc_radius_expr(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<Expr> {
        let Some(entity) = self.entity(handle) else {
            rows.push(missing_entity_row(constraint, handle));
            return None;
        };
        let radius = match &entity.kind {
            SketchEntityKind::Circle2(circle) => circle.radius,
            SketchEntityKind::ArcOfCircle2(arc) => arc.radius,
            _ => {
                rows.push(wrong_entity_row(
                    constraint,
                    handle,
                    "circle or circular arc",
                ));
                return None;
            }
        };
        self.distance_expr(radius, constraint, rows)
    }

    /// Require a point with exactly two resolved component symbols, recording the offending
    /// handle on failure.
    fn point2_coordinates(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<CoordinateExprs> {
        let point = self.point_coordinates(handle, constraint, rows)?;
        if point.len() != 2 {
            rows.push(wrong_entity_row(constraint, handle, "2D point"));
            return None;
        }
        Some(point)
    }

    /// Require a point with exactly three resolved component symbols, recording the offending
    /// handle on failure.
    fn point3_coordinates(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<CoordinateExprs> {
        let point = self.point_coordinates(handle, constraint, rows)?;
        if point.len() != 3 {
            rows.push(wrong_entity_row(constraint, handle, "3D point"));
            return None;
        }
        Some(point)
    }

    /// Read the four symbols of a 3D normal in scalar-first order. A separate equation checks
    /// their squared norm.
    fn normal3_quaternion(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<[Expr; 4]> {
        let Some(entity) = self.entity(handle) else {
            rows.push(missing_entity_row(constraint, handle));
            return None;
        };
        let SketchEntityKind::Normal3D(normal) = &entity.kind else {
            rows.push(wrong_entity_row(constraint, handle, "3D normal"));
            return None;
        };
        Some([
            self.parameter_expr(normal.w, constraint, rows)?,
            self.parameter_expr(normal.x, constraint, rows)?,
            self.parameter_expr(normal.y, constraint, rows)?,
            self.parameter_expr(normal.z, constraint, rows)?,
        ])
    }

    /// Resolve both workplane references and return the four quaternion symbols, including for
    /// direction-only operations in which the origin cancels.
    fn workplane_quaternion(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<[Expr; 4]> {
        self.workplane_origin_and_quaternion(handle, constraint, rows)
            .map(|(_, quaternion)| quaternion)
    }

    /// Require the workplane, its spatial origin and its 3D normal, in that order. Report
    /// failure on the originating constraint.
    fn workplane_origin_and_quaternion(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<(CoordinateExprs, [Expr; 4])> {
        let Some(entity) = self.entity(handle) else {
            rows.push(missing_entity_row(constraint, handle));
            return None;
        };
        let SketchEntityKind::Workplane(workplane) = &entity.kind else {
            rows.push(wrong_entity_row(constraint, handle, "workplane"));
            return None;
        };
        // The origin cancels out of point-to-point projected distance, but a
        // retained workplane with a broken origin is not a valid source object.
        // Validate it here so projected-distance rows cannot outlive stale
        // workplane references.
        let origin = self.point3_coordinates(workplane.origin, constraint, rows)?;
        let quaternion = self.normal3_quaternion(workplane.normal, constraint, rows)?;
        Some((origin, quaternion))
    }

    /// Resolve the two spatial points and distance carrier, then form the squared workplane
    /// separation used by proof and proposal forms.
    fn projected_point_distance_exprs(
        &self,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        distance: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedPointDistanceExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let a = self.point3_coordinates(a, constraint, rows)?;
        let b = self.point3_coordinates(b, constraint, rows)?;
        let distance = self.distance_expr(distance, constraint, rows)?;
        let delta = [
            a.exprs[0].clone() - b.exprs[0].clone(),
            a.exprs[1].clone() - b.exprs[1].clone(),
            a.exprs[2].clone() - b.exprs[2].clone(),
        ];
        Some(ProjectedPointDistanceExprs {
            projected_squared: projected_distance_squared(&delta, &quaternion),
            quaternion,
            distance,
        })
    }

    /// Resolve the planar query, arc, center, endpoints and signed radius in order.
    /// Return the three circle equations, closed sweep predicates and unsquared
    /// radius for the caller's strict positivity check. Failed lookup appends a diagnostic.
    fn point_arc_incidence_exprs(
        &self,
        point: SketchEntityHandle,
        arc: SketchEntityHandle,
        sweep: SketchArcPointSweep,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ArcPointIncidenceExprs> {
        let point = self.point2_coordinates(point, constraint, rows)?;
        let Some(arc_entity) = self.entity(arc) else {
            rows.push(missing_entity_row(constraint, arc));
            return None;
        };
        let SketchEntityKind::ArcOfCircle2(arc) = &arc_entity.kind else {
            rows.push(wrong_entity_row(
                constraint,
                arc_entity.handle,
                "2D circular arc",
            ));
            return None;
        };
        let center = self.point2_coordinates(arc.center, constraint, rows)?;
        let start = self.point2_coordinates(arc.start, constraint, rows)?;
        let end = self.point2_coordinates(arc.end, constraint, rows)?;
        let radius = self.distance_expr(arc.radius, constraint, rows)?;
        Some(arc_point_incidence_exprs(
            &coordinate_exprs2(&center),
            &coordinate_exprs2(&start),
            &coordinate_exprs2(&end),
            &coordinate_exprs2(&point),
            radius,
            sweep,
        ))
    }

    /// Resolve the planar query, circle, center and distance in source order.
    /// Return squared center distance and the original signed radius expression.
    fn circle_incidence_terms(
        &self,
        point: SketchEntityHandle,
        circle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<(Expr, Expr)> {
        let point = self.point_coordinates(point, constraint, rows)?;
        let Some(entity) = self.entity(circle) else {
            rows.push(missing_entity_row(constraint, circle));
            return None;
        };
        let SketchEntityKind::Circle2(circle) = &entity.kind else {
            rows.push(wrong_entity_row(constraint, entity.handle, "circle"));
            return None;
        };
        let (Some(center), Some(radius)) = (
            self.point_coordinates(circle.center, constraint, rows),
            self.distance_expr(circle.radius, constraint, rows),
        ) else {
            return None;
        };
        for operand in [&point, &center] {
            if operand.len() != 2 {
                rows.push(wrong_entity_row(
                    constraint,
                    operand.handle,
                    "2D point compatible with circle",
                ));
                return None;
            }
        }
        Some((squared_distance(&point.exprs, &center.exprs), radius))
    }

    /// Project the point relative to the origin, then subtract the circle center and form the
    /// squared-distance residual. Retain the frame and unsquared radius for their separate guards.
    fn projected_point_circle_incidence_exprs(
        &self,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        circle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedPointCircleIncidenceExprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let point = self.point3_coordinates(point, constraint, rows)?;
        let Some(circle_entity) = self.entity(circle) else {
            rows.push(missing_entity_row(constraint, circle));
            return None;
        };
        let SketchEntityKind::Circle2(circle) = &circle_entity.kind else {
            rows.push(wrong_entity_row(constraint, circle_entity.handle, "circle"));
            return None;
        };
        let center = self.point2_coordinates(circle.center, constraint, rows)?;
        let radius = self.distance_expr(circle.radius, constraint, rows)?;
        let delta = [
            point.exprs[0].clone() - origin.exprs[0].clone(),
            point.exprs[1].clone() - origin.exprs[1].clone(),
            point.exprs[2].clone() - origin.exprs[2].clone(),
        ];
        let (u_axis, v_axis, _) = quaternion_frame_axes_expr(&quaternion);
        let projected = [dot3_expr(&delta, &u_axis), dot3_expr(&delta, &v_axis)];
        let center = coordinate_exprs2(&center);
        let offset = [
            projected[0].clone() - center[0].clone(),
            projected[1].clone() - center[1].clone(),
        ];
        Some(ProjectedPointCircleIncidenceExprs {
            incidence: squared_norm2(&offset) - radius.clone() * radius.clone(),
            radius,
            quaternion,
        })
    }

    /// Resolve the center of a planar circle or arc and subtract it from the spatial point’s
    /// two workplane coordinates.
    fn projected_point_concentric_exprs(
        &self,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        curve: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedPointConcentricExprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let point = self.point3_coordinates(point, constraint, rows)?;
        let center = self.circle_or_arc_center_expr(curve, constraint, rows)?;
        let delta = [
            point.exprs[0].clone() - origin.exprs[0].clone(),
            point.exprs[1].clone() - origin.exprs[1].clone(),
            point.exprs[2].clone() - origin.exprs[2].clone(),
        ];
        let (u_axis, v_axis, _) = quaternion_frame_axes_expr(&quaternion);
        let projected = [dot3_expr(&delta, &u_axis), dot3_expr(&delta, &v_axis)];
        Some(ProjectedPointConcentricExprs {
            center: [
                projected[0].clone() - center.exprs[0].clone(),
                projected[1].clone() - center.exprs[1].clone(),
            ],
            quaternion,
        })
    }

    /// Take the two in-plane coordinates of the point relative to the workplane
    /// origin. Its displacement along the normal is free. Return the planar arc
    /// rows and the quaternion used by the caller to enforce a unit frame.
    fn projected_point_arc_incidence_exprs(
        &self,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        arc: SketchEntityHandle,
        sweep: SketchArcPointSweep,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedPointArcIncidenceExprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let point = self.point3_coordinates(point, constraint, rows)?;
        let Some(arc_entity) = self.entity(arc) else {
            rows.push(missing_entity_row(constraint, arc));
            return None;
        };
        let SketchEntityKind::ArcOfCircle2(arc) = &arc_entity.kind else {
            rows.push(wrong_entity_row(
                constraint,
                arc_entity.handle,
                "2D circular arc",
            ));
            return None;
        };
        let center = self.point2_coordinates(arc.center, constraint, rows)?;
        let start = self.point2_coordinates(arc.start, constraint, rows)?;
        let end = self.point2_coordinates(arc.end, constraint, rows)?;
        let radius = self.distance_expr(arc.radius, constraint, rows)?;
        let delta = [
            point.exprs[0].clone() - origin.exprs[0].clone(),
            point.exprs[1].clone() - origin.exprs[1].clone(),
            point.exprs[2].clone() - origin.exprs[2].clone(),
        ];
        let (u_axis, v_axis, _) = quaternion_frame_axes_expr(&quaternion);
        let projected = [dot3_expr(&delta, &u_axis), dot3_expr(&delta, &v_axis)];
        Some(ProjectedPointArcIncidenceExprs {
            arc: arc_point_incidence_exprs(
                &coordinate_exprs2(&center),
                &coordinate_exprs2(&start),
                &coordinate_exprs2(&end),
                &projected,
                radius,
                sweep,
            ),
            quaternion,
        })
    }

    /// Use the projected start and direction of the spatial segment and the planar circle
    /// center to form the denominator-cleared tangency residual for the supporting
    /// line. Return the frame, squared projected direction and unsquared radius
    /// for the caller's guards.
    fn projected_line_circle_tangent_exprs(
        &self,
        workplane: SketchEntityHandle,
        line: SketchEntityHandle,
        circle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedLineCircleTangentExprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let (start, end) = self.line3_points(line, constraint, rows)?;
        let Some(circle_entity) = self.entity(circle) else {
            rows.push(missing_entity_row(constraint, circle));
            return None;
        };
        let SketchEntityKind::Circle2(circle) = &circle_entity.kind else {
            rows.push(wrong_entity_row(constraint, circle_entity.handle, "circle"));
            return None;
        };
        let center = self.point2_coordinates(circle.center, constraint, rows)?;
        let radius = self.distance_expr(circle.radius, constraint, rows)?;
        let start_delta = [
            start.exprs[0].clone() - origin.exprs[0].clone(),
            start.exprs[1].clone() - origin.exprs[1].clone(),
            start.exprs[2].clone() - origin.exprs[2].clone(),
        ];
        let direction = [
            end.exprs[0].clone() - start.exprs[0].clone(),
            end.exprs[1].clone() - start.exprs[1].clone(),
            end.exprs[2].clone() - start.exprs[2].clone(),
        ];
        let (u_axis, v_axis, _) = quaternion_frame_axes_expr(&quaternion);
        let start_uv = [
            dot3_expr(&start_delta, &u_axis),
            dot3_expr(&start_delta, &v_axis),
        ];
        let direction_uv = projected_direction2(&direction, &quaternion);
        let center = coordinate_exprs2(&center);
        let center_delta = [
            center[0].clone() - start_uv[0].clone(),
            center[1].clone() - start_uv[1].clone(),
        ];
        let cross = center_delta[0].clone() * direction_uv[1].clone()
            - center_delta[1].clone() * direction_uv[0].clone();
        let direction_squared = squared_norm2(&direction_uv);
        Some(ProjectedLineCircleTangentExprs {
            quaternion,
            tangency: cross.clone() * cross
                - radius.clone() * radius.clone() * direction_squared.clone(),
            direction_squared,
            radius,
        })
    }

    /// Resolve both planar circles and pass their centers, radius symbols and selected contact
    /// branch to the polynomial builder.
    fn circle_circle_tangent_exprs(
        &self,
        first: SketchEntityHandle,
        second: SketchEntityHandle,
        branch: SketchCircleTangencyBranch,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<CircleCircleTangentExprs> {
        let first = self.circle2_parts(first, constraint, rows)?;
        let second = self.circle2_parts(second, constraint, rows)?;
        Some(circle_circle_tangent_exprs(
            &coordinate_exprs2(&first.center),
            first.radius,
            &coordinate_exprs2(&second.center),
            second.radius,
            branch,
        ))
    }

    /// Require a planar circle and resolve its center coordinates and radius parameter before
    /// constructing a circle relation.
    fn circle2_parts(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<CirclePartsExprs> {
        let Some(entity) = self.entity(handle) else {
            rows.push(missing_entity_row(constraint, handle));
            return None;
        };
        let SketchEntityKind::Circle2(circle) = &entity.kind else {
            rows.push(wrong_entity_row(constraint, entity.handle, "circle"));
            return None;
        };
        Some(CirclePartsExprs {
            center: self.point2_coordinates(circle.center, constraint, rows)?,
            radius: self.distance_expr(circle.radius, constraint, rows)?,
        })
    }

    /// Subtract the two resolved center coordinates of planar circles or arcs. Their radii do not
    /// participate.
    fn concentric_exprs(
        &self,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ConcentricExprs> {
        let a = self.circle_or_arc_center_expr(a, constraint, rows)?;
        let b = self.circle_or_arc_center_expr(b, constraint, rows)?;
        Some(ConcentricExprs {
            center: [
                a.exprs[0].clone() - b.exprs[0].clone(),
                a.exprs[1].clone() - b.exprs[1].clone(),
            ],
        })
    }

    /// Resolve only the planar center point of a circle or arc for a center-coordinate
    /// relation.
    fn circle_or_arc_center_expr(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<CoordinateExprs> {
        let Some(entity) = self.entity(handle) else {
            rows.push(missing_entity_row(constraint, handle));
            return None;
        };
        let center = match &entity.kind {
            SketchEntityKind::Circle2(circle) => circle.center,
            SketchEntityKind::ArcOfCircle2(arc) => arc.center,
            _ => {
                rows.push(wrong_entity_row(
                    constraint,
                    handle,
                    "circle or circular arc",
                ));
                return None;
            }
        };
        self.point2_coordinates(center, constraint, rows)
    }

    /// Check bounds before looking up both points in operand order. Return the lower and upper
    /// squared-distance differences for the supplied bounds. Two absent bounds still validate
    /// the dimensions and references and require no distance polynomial.
    fn point_distance_range_residuals(
        &self,
        constraint: &SketchConstraint,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        lower: Option<&Real>,
        upper: Option<&Real>,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<[Option<Expr>; 2]> {
        if !validate_distance_bounds(constraint, lower, upper, rows) {
            return None;
        }
        let (Some(a), Some(b)) = (
            self.point_coordinates(a, constraint, rows),
            self.point_coordinates(b, constraint, rows),
        ) else {
            return None;
        };
        if a.len() != b.len() {
            rows.push(wrong_entity_row(
                constraint,
                b.handle,
                "matching point dimension",
            ));
            return None;
        }
        if lower.is_none() && upper.is_none() {
            return Some([None, None]);
        }
        let squared = squared_distance(&a.exprs, &b.exprs);
        Some([
            lower.map(|bound| squared.clone() - Expr::real(bound.clone() * bound.clone())),
            upper.map(|bound| squared - Expr::real(bound.clone() * bound.clone())),
        ])
    }

    /// Resolve the retained geometry in lookup order. Build the projected polynomial only when a bound uses it.
    fn prepare_projected_point_range(
        &self,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<impl FnOnce() -> ProjectedPointRangeExprs + use<>> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let a = self.point3_coordinates(a, constraint, rows)?;
        let b = self.point3_coordinates(b, constraint, rows)?;
        let delta = [
            a.exprs[0].clone() - b.exprs[0].clone(),
            a.exprs[1].clone() - b.exprs[1].clone(),
            a.exprs[2].clone() - b.exprs[2].clone(),
        ];
        Some(move || ProjectedPointRangeExprs {
            projected_squared: projected_distance_squared(&delta, &quaternion),
            quaternion,
        })
    }

    /// Resolve both point pairs in order and retain their squared separations in a common
    /// workplane.
    fn projected_equal_point_point_distances_exprs(
        &self,
        workplane: SketchEntityHandle,
        pairs: [(SketchEntityHandle, SketchEntityHandle); 2],
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedEqualPointPointDistancesExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let first_squared =
            self.projected_point_pair_distance_squared(pairs[0], &quaternion, constraint, rows)?;
        let second_squared =
            self.projected_point_pair_distance_squared(pairs[1], &quaternion, constraint, rows)?;
        Some(ProjectedEqualPointPointDistancesExprs {
            quaternion,
            first_squared,
            second_squared,
        })
    }

    /// Resolve the spatial point pair and the planar radius used to compare projected
    /// separation with radius magnitude.
    fn projected_point_radius_equality_exprs(
        &self,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        curve: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedPointRadiusEqualityExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let point_squared =
            self.projected_point_pair_distance_squared((a, b), &quaternion, constraint, rows)?;
        let radius = self.circle_or_arc_radius_expr(curve, constraint, rows)?;
        Some(ProjectedPointRadiusEqualityExprs {
            quaternion,
            point_squared,
            radius,
        })
    }

    /// Resolve the two spatial points and project their difference using the supplied
    /// quaternion.
    fn projected_point_pair_distance_squared(
        &self,
        pair: (SketchEntityHandle, SketchEntityHandle),
        quaternion: &[Expr; 4],
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<Expr> {
        let a = self.point3_coordinates(pair.0, constraint, rows)?;
        let b = self.point3_coordinates(pair.1, constraint, rows)?;
        let delta = [
            a.exprs[0].clone() - b.exprs[0].clone(),
            a.exprs[1].clone() - b.exprs[1].clone(),
            a.exprs[2].clone() - b.exprs[2].clone(),
        ];
        Some(projected_distance_squared(&delta, quaternion))
    }

    /// Return the projected supporting-line determinant, its square, squared direction
    /// length and signed input distance. The caller requires a unit frame, positive
    /// squared direction length and nonnegative distance when lowering the metric row.
    fn projected_point_line_distance_exprs(
        &self,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        distance: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedPointLineDistanceExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let point = self.point3_coordinates(point, constraint, rows)?;
        let (start, end) = self.line3_points(line, constraint, rows)?;
        let distance = self.distance_expr(distance, constraint, rows)?;
        let point_delta = [
            point.exprs[0].clone() - start.exprs[0].clone(),
            point.exprs[1].clone() - start.exprs[1].clone(),
            point.exprs[2].clone() - start.exprs[2].clone(),
        ];
        let line_direction = [
            end.exprs[0].clone() - start.exprs[0].clone(),
            end.exprs[1].clone() - start.exprs[1].clone(),
            end.exprs[2].clone() - start.exprs[2].clone(),
        ];
        let (signed_cross, distance_denominator) =
            projected_point_line_distance_squared_parts(&point_delta, &line_direction, &quaternion);
        Some(ProjectedPointLineDistanceExprs {
            quaternion,
            distance_numerator: signed_cross.clone() * signed_cross.clone(),
            distance_denominator,
            signed_cross,
            distance,
        })
    }

    /// Resolve the planar point and endpoints and return their incidence determinant and the
    /// supporting direction used for its nondegeneracy check.
    fn point_line_incidence_exprs(
        &self,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<(Expr, [Expr; 2])> {
        let point = self.point2_coordinates(point, constraint, rows)?;
        let (start, end) = self.line2_points(line, constraint, rows)?;
        let point_delta = [
            point.exprs[0].clone() - start.exprs[0].clone(),
            point.exprs[1].clone() - start.exprs[1].clone(),
        ];
        let line_direction = [
            end.exprs[0].clone() - start.exprs[0].clone(),
            end.exprs[1].clone() - start.exprs[1].clone(),
        ];
        Some((
            direction_cross2(&point_delta, &line_direction),
            line_direction,
        ))
    }

    /// Resolve the spatial point and line endpoints, then take the determinant of their
    /// projected offset and direction.
    fn projected_point_line_incidence_exprs(
        &self,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedPointLineIncidenceExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let point = self.point3_coordinates(point, constraint, rows)?;
        let (start, end) = self.line3_points(line, constraint, rows)?;
        let point_delta = [
            point.exprs[0].clone() - start.exprs[0].clone(),
            point.exprs[1].clone() - start.exprs[1].clone(),
            point.exprs[2].clone() - start.exprs[2].clone(),
        ];
        let line_direction = [
            end.exprs[0].clone() - start.exprs[0].clone(),
            end.exprs[1].clone() - start.exprs[1].clone(),
            end.exprs[2].clone() - start.exprs[2].clone(),
        ];
        let projected_point_delta = projected_direction2(&point_delta, &quaternion);
        let projected_line_direction = projected_direction2(&line_direction, &quaternion);
        Some(ProjectedPointLineIncidenceExprs {
            quaternion,
            incidence: direction_cross2(&projected_point_delta, &projected_line_direction),
            direction: projected_line_direction,
        })
    }

    /// Return the squared projected determinant and squared projected direction length.
    /// Their ratio is squared distance to the supporting line in a unit frame with a
    /// nonzero projected direction. The constraint owns both guards.
    fn projected_point_line_distance_squared_parts(
        &self,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        quaternion: &[Expr; 4],
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<(Expr, Expr)> {
        let measure = self.projected_point_line_measure(point, line, constraint, rows)?;
        Some(measure(quaternion))
    }

    /// Resolve the point and line endpoints, then return their squared cross product and
    /// squared line length when supplied with a workplane quaternion. Reference errors
    /// reach the caller before it can request a polynomial.
    fn projected_point_line_measure(
        &self,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<impl FnOnce(&[Expr; 4]) -> (Expr, Expr) + use<>> {
        let point = self.point3_coordinates(point, constraint, rows)?;
        let (start, end) = self.line3_points(line, constraint, rows)?;
        let point_delta = [
            point.exprs[0].clone() - start.exprs[0].clone(),
            point.exprs[1].clone() - start.exprs[1].clone(),
            point.exprs[2].clone() - start.exprs[2].clone(),
        ];
        let line_direction = [
            end.exprs[0].clone() - start.exprs[0].clone(),
            end.exprs[1].clone() - start.exprs[1].clone(),
            end.exprs[2].clone() - start.exprs[2].clone(),
        ];
        Some(move |quaternion: &[Expr; 4]| {
            let (signed_cross, denominator) = projected_point_line_distance_squared_parts(
                &point_delta,
                &line_direction,
                quaternion,
            );
            (signed_cross.clone() * signed_cross, denominator)
        })
    }

    /// Resolve the retained geometry in lookup order. Build the projected polynomial only when a bound uses it.
    fn prepare_projected_point_line_range(
        &self,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<impl FnOnce() -> ProjectedPointLineRangeExprs + use<>> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let measure = self.projected_point_line_measure(point, line, constraint, rows)?;
        Some(move || {
            let (distance_numerator, distance_denominator) = measure(&quaternion);
            ProjectedPointLineRangeExprs {
                quaternion,
                distance_numerator,
                distance_denominator,
            }
        })
    }

    /// Combine the projected point-line numerator and denominator with the radius symbol of the
    /// selected planar curve.
    fn projected_point_line_radius_equality_exprs(
        &self,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        curve: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedPointLineRadiusEqualityExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let (distance_numerator, distance_denominator) = self
            .projected_point_line_distance_squared_parts(
                point,
                line,
                &quaternion,
                constraint,
                rows,
            )?;
        let radius = self.circle_or_arc_radius_expr(curve, constraint, rows)?;
        Some(ProjectedPointLineRadiusEqualityExprs {
            quaternion,
            distance_numerator,
            distance_denominator,
            radius,
        })
    }

    /// Resolve the ordered projected point-pair squared distances and the retained difference
    /// scalar for the length comparison.
    fn projected_point_distance_difference_exprs(
        &self,
        workplane: SketchEntityHandle,
        longer: (SketchEntityHandle, SketchEntityHandle),
        shorter: (SketchEntityHandle, SketchEntityHandle),
        difference: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<(ProjectedEqualPointPointDistancesExprs, Expr)> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let first_squared =
            self.projected_point_pair_distance_squared(longer, &quaternion, constraint, rows)?;
        let second_squared =
            self.projected_point_pair_distance_squared(shorter, &quaternion, constraint, rows)?;
        let difference = self.distance_expr(difference, constraint, rows)?;
        Some((
            ProjectedEqualPointPointDistancesExprs {
                quaternion,
                first_squared,
                second_squared,
            },
            difference,
        ))
    }

    /// Resolve two point-line pairs in the same workplane and retain each numerator and
    /// denominator for cross multiplication.
    fn projected_equal_point_line_distances_exprs(
        &self,
        workplane: SketchEntityHandle,
        pairs: [(SketchEntityHandle, SketchEntityHandle); 2],
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedEqualPointLineDistancesExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let (a_numerator, a_denominator) = self.projected_point_line_distance_squared_parts(
            pairs[0].0,
            pairs[0].1,
            &quaternion,
            constraint,
            rows,
        )?;
        let (b_numerator, b_denominator) = self.projected_point_line_distance_squared_parts(
            pairs[1].0,
            pairs[1].1,
            &quaternion,
            constraint,
            rows,
        )?;
        Some(ProjectedEqualPointLineDistancesExprs {
            quaternion,
            a_numerator,
            a_denominator,
            b_numerator,
            b_denominator,
        })
    }

    /// Build the squared point-pair separation and the squared-distance terms of the supporting
    /// line in the shared workplane.
    fn projected_equal_point_distance_point_line_distance_exprs(
        &self,
        workplane: SketchEntityHandle,
        point_pair: (SketchEntityHandle, SketchEntityHandle),
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedPointDistancePointLineDistanceExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let point_squared =
            self.projected_point_pair_distance_squared(point_pair, &quaternion, constraint, rows)?;
        let (distance_numerator, distance_denominator) = self
            .projected_point_line_distance_squared_parts(
                point,
                line,
                &quaternion,
                constraint,
                rows,
            )?;
        Some(ProjectedPointDistancePointLineDistanceExprs {
            quaternion,
            point_squared,
            distance_numerator,
            distance_denominator,
        })
    }

    /// Form the two squared projected line directions in the same frame for a length-equality
    /// row.
    fn projected_line_length_equality_exprs(
        &self,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedLineLengthEqualityExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let first_direction = self.line3_direction(a, constraint, rows)?;
        let second_direction = self.line3_direction(b, constraint, rows)?;
        Some(ProjectedLineLengthEqualityExprs {
            first_squared: projected_direction_squared_length(&first_direction, &quaternion),
            second_squared: projected_direction_squared_length(&second_direction, &quaternion),
            quaternion,
        })
    }

    /// Pair a segment’s squared projected length with the radius of a planar circle or arc.
    /// The consuming equality squares the radius and constrains the frame to be unit.
    /// A sign restriction on the radius requires a separate row.
    fn projected_line_radius_equality_exprs(
        &self,
        workplane: SketchEntityHandle,
        line: SketchEntityHandle,
        curve: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedLineRadiusEqualityExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let direction = self.line3_direction(line, constraint, rows)?;
        let radius = self.circle_or_arc_radius_expr(curve, constraint, rows)?;
        Some(ProjectedLineRadiusEqualityExprs {
            line_squared: projected_direction_squared_length(&direction, &quaternion),
            radius,
            quaternion,
        })
    }

    /// Resolve the retained geometry in lookup order. Build the projected polynomial only when a bound uses it.
    fn prepare_projected_line_length_range(
        &self,
        workplane: SketchEntityHandle,
        line: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<impl FnOnce() -> ProjectedLineLengthRangeExprs + use<>> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let direction = self.line3_direction(line, constraint, rows)?;
        Some(move || ProjectedLineLengthRangeExprs {
            projected_squared: projected_direction_squared_length(&direction, &quaternion),
            quaternion,
        })
    }

    /// Return the two projected squared segment lengths in longer/shorter operand order and the
    /// referenced difference scalar.
    fn projected_line_length_difference_exprs(
        &self,
        workplane: SketchEntityHandle,
        longer: SketchEntityHandle,
        shorter: SketchEntityHandle,
        difference: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<(ProjectedLineLengthEqualityExprs, Expr)> {
        Some((
            self.projected_line_length_equality_exprs(
                workplane, longer, shorter, constraint, rows,
            )?,
            self.distance_expr(difference, constraint, rows)?,
        ))
    }

    /// Keep the squared projected length and the two parts of the squared distance to
    /// the supporting line. The consuming row cross-multiplies the squared determinant
    /// and requires positive squared length for the projected supporting direction.
    fn projected_equal_length_point_line_distance_exprs(
        &self,
        workplane: SketchEntityHandle,
        length_line: SketchEntityHandle,
        point: SketchEntityHandle,
        distance_line: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedLineLengthPointLineDistanceExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let length_direction = self.line3_direction(length_line, constraint, rows)?;
        let point = self.point3_coordinates(point, constraint, rows)?;
        let (start, end) = self.line3_points(distance_line, constraint, rows)?;
        let point_delta = [
            point.exprs[0].clone() - start.exprs[0].clone(),
            point.exprs[1].clone() - start.exprs[1].clone(),
            point.exprs[2].clone() - start.exprs[2].clone(),
        ];
        let distance_direction = [
            end.exprs[0].clone() - start.exprs[0].clone(),
            end.exprs[1].clone() - start.exprs[1].clone(),
            end.exprs[2].clone() - start.exprs[2].clone(),
        ];
        let (signed_cross, distance_denominator) = projected_point_line_distance_squared_parts(
            &point_delta,
            &distance_direction,
            &quaternion,
        );
        Some(ProjectedLineLengthPointLineDistanceExprs {
            length_squared: projected_direction_squared_length(&length_direction, &quaternion),
            distance_numerator: signed_cross.clone() * signed_cross,
            distance_denominator,
            quaternion,
        })
    }

    /// Resolve the spatial points, plane origin and quaternion for reflection through the
    /// workplane.
    fn workplane_symmetry_exprs(
        &self,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<WorkplaneSymmetryExprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let a = self.point3_coordinates(a, constraint, rows)?;
        let b = self.point3_coordinates(b, constraint, rows)?;
        Some(workplane_point_symmetry_exprs(
            &coordinate_exprs3(&origin),
            &quaternion,
            &coordinate_exprs3(&a),
            &coordinate_exprs3(&b),
        ))
    }

    #[allow(clippy::too_many_arguments)]
    /// Resolve the selected arc endpoint and line endpoint. Compare their positions and apply the
    /// requested orientation to the direction from the selected line endpoint to the opposite one.
    fn arc_line_tangent_exprs(
        &self,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
        orientation: SketchTangentOrientation,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ArcTangentExprs> {
        let arc = self.arc2_endpoint_parts(arc, arc_endpoint, constraint, rows)?;
        let line = self.line2_endpoint_tangent(line, line_endpoint, constraint, rows)?;
        Some(arc_tangent_exprs(
            &coordinate_exprs2(&arc.center),
            &coordinate_exprs2(&arc.endpoint),
            arc.radius,
            &coordinate_exprs2(&line.endpoint),
            &line.tangent,
            tangent_orientation_sign(orientation),
        ))
    }

    #[allow(clippy::too_many_arguments)]
    /// Project the spatial line endpoint relative to the plane origin and its inward direction
    /// before comparing with the selected planar arc endpoint. The lowering requires a unit
    /// quaternion, a positive arc radius and a strictly oriented projected tangent.
    fn projected_arc_line_tangent_exprs(
        &self,
        workplane: SketchEntityHandle,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
        orientation: SketchTangentOrientation,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedArcTangentExprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let arc = self.arc2_endpoint_parts(arc, arc_endpoint, constraint, rows)?;
        let line = self.line3_endpoint_tangent(line, line_endpoint, constraint, rows)?;
        let endpoint_delta = [
            line.endpoint.exprs[0].clone() - origin.exprs[0].clone(),
            line.endpoint.exprs[1].clone() - origin.exprs[1].clone(),
            line.endpoint.exprs[2].clone() - origin.exprs[2].clone(),
        ];
        let projected_endpoint = projected_direction2(&endpoint_delta, &quaternion);
        let projected_tangent = projected_direction2(&line.tangent, &quaternion);
        Some(ProjectedArcTangentExprs {
            quaternion,
            tangent: arc_tangent_exprs(
                &coordinate_exprs2(&arc.center),
                &coordinate_exprs2(&arc.endpoint),
                arc.radius,
                &projected_endpoint,
                &projected_tangent,
                tangent_orientation_sign(orientation),
            ),
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Evaluate the projected spatial cubic and its derivative for oriented contact with the
    /// chosen planar arc endpoint. The signed cross product uses the projected derivative,
    /// so a spatial tangent parallel to the plane normal cannot satisfy strict orientation.
    fn projected_arc_cubic_curve_tangent_exprs(
        &self,
        workplane: SketchEntityHandle,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        orientation: SketchTangentOrientation,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedArcTangentExprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let arc = self.arc2_endpoint_parts(arc, arc_endpoint, constraint, rows)?;
        let cubic = self.projected_cubic3_point_tangent_exprs(
            cubic,
            parameter,
            &origin,
            &quaternion,
            constraint,
            rows,
        )?;
        Some(ProjectedArcTangentExprs {
            quaternion,
            tangent: arc_tangent_exprs(
                &coordinate_exprs2(&arc.center),
                &coordinate_exprs2(&arc.endpoint),
                arc.radius,
                &cubic.point,
                &cubic.tangent,
                tangent_orientation_sign(orientation),
            ),
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Evaluate the spatial cubic in workplane coordinates through second order. Compare with the
    /// selected arc endpoint using the orientation supplied by the constraint. The extra row
    /// adds projected speed squared to the dot product of the center-to-point vector
    /// with projected acceleration at the same parameter.
    fn projected_arc_cubic_curve_second_order_contact_exprs(
        &self,
        workplane: SketchEntityHandle,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        orientation: SketchTangentOrientation,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedArcCubicCurveSecondOrderContactExprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let arc = self.arc2_endpoint_parts(arc, arc_endpoint, constraint, rows)?;
        let cubic = self.projected_cubic3_point_tangent_exprs(
            cubic,
            parameter,
            &origin,
            &quaternion,
            constraint,
            rows,
        )?;
        Some(ProjectedArcCubicCurveSecondOrderContactExprs {
            quaternion,
            contact: arc_cubic_second_order_contact_exprs(
                &coordinate_exprs2(&arc.center),
                &coordinate_exprs2(&arc.endpoint),
                arc.radius,
                &cubic.point,
                &cubic.tangent,
                &cubic.second_derivative,
                tangent_orientation_sign(orientation),
            ),
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Evaluate the planar cubic polynomial at its retained parameter. Use the chosen arc endpoint
    /// for incidence and the orientation argument for the radial-vector cross derivative sign.
    fn arc_cubic_tangent_exprs(
        &self,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        orientation: SketchTangentOrientation,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ArcTangentExprs> {
        let arc = self.arc2_endpoint_parts(arc, arc_endpoint, constraint, rows)?;
        let cubic = self.cubic2_point_tangent_exprs(cubic, parameter, constraint, rows)?;
        Some(arc_tangent_exprs(
            &coordinate_exprs2(&arc.center),
            &coordinate_exprs2(&arc.endpoint),
            arc.radius,
            &cubic.point,
            &cubic.tangent,
            tangent_orientation_sign(orientation),
        ))
    }

    #[allow(clippy::too_many_arguments)]
    /// Resolve both planar arc endpoints and retain the requested same- or opposite-radius
    /// direction for the contact equations.
    fn arc_arc_tangent_exprs(
        &self,
        first: SketchEntityHandle,
        first_endpoint: SketchArcEndpoint,
        second: SketchEntityHandle,
        second_endpoint: SketchArcEndpoint,
        branch: SketchArcTangencyBranch,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ArcArcTangentExprs> {
        let first = self.arc2_endpoint_parts(first, first_endpoint, constraint, rows)?;
        let second = self.arc2_endpoint_parts(second, second_endpoint, constraint, rows)?;
        Some(arc_arc_tangent_exprs(
            &coordinate_exprs2(&first.center),
            &coordinate_exprs2(&first.endpoint),
            first.radius,
            &coordinate_exprs2(&second.center),
            &coordinate_exprs2(&second.endpoint),
            second.radius,
            arc_tangency_branch_sign(branch),
        ))
    }

    /// Test whether the projected axis bisects the interpoint displacement perpendicularly. A
    /// zero displacement permits coincident projected points on the axis. The lowering enforces
    /// a unit workplane quaternion and strictly positive projected axis length squared.
    fn projected_line_symmetry_exprs(
        &self,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        axis: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedLineSymmetryExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let a = self.point3_coordinates(a, constraint, rows)?;
        let b = self.point3_coordinates(b, constraint, rows)?;
        let (axis_start, axis_end) = self.line3_points(axis, constraint, rows)?;
        let axis_direction = [
            axis_end.exprs[0].clone() - axis_start.exprs[0].clone(),
            axis_end.exprs[1].clone() - axis_start.exprs[1].clone(),
            axis_end.exprs[2].clone() - axis_start.exprs[2].clone(),
        ];
        let doubled_midpoint_delta = [
            a.exprs[0].clone() + b.exprs[0].clone() - Expr::int(2) * axis_start.exprs[0].clone(),
            a.exprs[1].clone() + b.exprs[1].clone() - Expr::int(2) * axis_start.exprs[1].clone(),
            a.exprs[2].clone() + b.exprs[2].clone() - Expr::int(2) * axis_start.exprs[2].clone(),
        ];
        let point_delta = [
            a.exprs[0].clone() - b.exprs[0].clone(),
            a.exprs[1].clone() - b.exprs[1].clone(),
            a.exprs[2].clone() - b.exprs[2].clone(),
        ];
        let projected_axis = projected_direction2(&axis_direction, &quaternion);
        let projected_midpoint_delta = projected_direction2(&doubled_midpoint_delta, &quaternion);
        let projected_point_delta = projected_direction2(&point_delta, &quaternion);
        Some(ProjectedLineSymmetryExprs {
            quaternion,
            midpoint_on_axis: direction_cross2(&projected_midpoint_delta, &projected_axis),
            perpendicular_offset: direction_dot2(&projected_point_delta, &projected_axis),
            axis_direction: projected_axis,
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Compare the planar cubic position and its first two derivatives with a circular arc at the
    /// selected endpoint and orientation. The second-order row is half the second
    /// derivative of squared distance to the circle center at that parameter.
    fn arc_cubic_second_order_contact_exprs(
        &self,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        orientation: SketchTangentOrientation,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ArcCubicSecondOrderContactExprs> {
        let arc = self.arc2_endpoint_parts(arc, arc_endpoint, constraint, rows)?;
        let cubic = self.cubic2_point_tangent_exprs(cubic, parameter, constraint, rows)?;
        Some(arc_cubic_second_order_contact_exprs(
            &coordinate_exprs2(&arc.center),
            &coordinate_exprs2(&arc.endpoint),
            arc.radius,
            &cubic.point,
            &cubic.tangent,
            &cubic.second_derivative,
            tangent_orientation_sign(orientation),
        ))
    }

    /// Resolve four planar segment directions and compare the two ordered angle pairs using their
    /// determinant and inner-product invariants. The two (dot, cross) vectors
    /// must be collinear with positive mutual dot product. This excludes zero directions.
    fn oriented_angle_exprs(
        &self,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        c: SketchEntityHandle,
        d: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<OrientedAngleExprs> {
        let a = self.line2_direction(a, constraint, rows)?;
        let b = self.line2_direction(b, constraint, rows)?;
        let c = self.line2_direction(c, constraint, rows)?;
        let d = self.line2_direction(d, constraint, rows)?;
        Some(oriented_angle_exprs(&a, &b, &c, &d))
    }

    #[allow(clippy::too_many_arguments)]
    /// Compare two ordered angle pairs after projecting all four spatial segment directions into a
    /// common workplane. Replay requires a unit quaternion and excludes any
    /// direction whose projection vanishes.
    fn projected_oriented_angle_exprs(
        &self,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        c: SketchEntityHandle,
        d: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedOrientedAngleExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let a = projected_direction2(&self.line3_direction(a, constraint, rows)?, &quaternion);
        let b = projected_direction2(&self.line3_direction(b, constraint, rows)?, &quaternion);
        let c = projected_direction2(&self.line3_direction(c, constraint, rows)?, &quaternion);
        let d = projected_direction2(&self.line3_direction(d, constraint, rows)?, &quaternion);
        Some(ProjectedOrientedAngleExprs {
            angle: oriented_angle_exprs(&a, &b, &c, &d),
            quaternion,
        })
    }

    /// Resolve both spatial segment directions in the same workplane for exact relation replay.
    fn projected_direction_relation_exprs(
        &self,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedDirectionRelationExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let a = projected_direction2(&self.line3_direction(a, constraint, rows)?, &quaternion);
        let b = projected_direction2(&self.line3_direction(b, constraint, rows)?, &quaternion);
        Some(ProjectedDirectionRelationExprs { quaternion, a, b })
    }

    /// Resolve the start and end of a planar segment in traversal order. Invalid segment or point
    /// handles contribute a source diagnostic.
    fn line2_points(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<(CoordinateExprs, CoordinateExprs)> {
        let Some(entity) = self.entity(handle) else {
            rows.push(missing_entity_row(constraint, handle));
            return None;
        };
        let SketchEntityKind::LineSegment2(line) = &entity.kind else {
            rows.push(wrong_entity_row(constraint, handle, "2D line segment"));
            return None;
        };
        let start = self.point_coordinates(line.start, constraint, rows)?;
        let end = self.point_coordinates(line.end, constraint, rows)?;
        if start.len() != 2 || end.len() != 2 {
            rows.push(wrong_entity_row(constraint, handle, "2D line segment"));
            return None;
        }
        Some((start, end))
    }

    /// Resolve the start and end of a spatial segment in traversal order. Invalid segment or point
    /// handles contribute a source diagnostic.
    fn line3_points(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<(CoordinateExprs, CoordinateExprs)> {
        let Some(entity) = self.entity(handle) else {
            rows.push(missing_entity_row(constraint, handle));
            return None;
        };
        let SketchEntityKind::LineSegment3(line) = &entity.kind else {
            rows.push(wrong_entity_row(constraint, handle, "3D line segment"));
            return None;
        };
        let start = self.point_coordinates(line.start, constraint, rows)?;
        let end = self.point_coordinates(line.end, constraint, rows)?;
        if start.len() != 3 || end.len() != 3 {
            rows.push(wrong_entity_row(constraint, handle, "3D line segment"));
            return None;
        }
        Some((start, end))
    }

    /// Subtract the validated start coordinates from the end coordinates without normalizing the
    /// spatial displacement.
    fn line3_direction(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<[Expr; 3]> {
        let (start, end) = self.line3_points(handle, constraint, rows)?;
        Some([
            end.exprs[0].clone() - start.exprs[0].clone(),
            end.exprs[1].clone() - start.exprs[1].clone(),
            end.exprs[2].clone() - start.exprs[2].clone(),
        ])
    }

    /// Resolve the selected spatial endpoint and displacement toward the other endpoint,
    /// reporting invalid line or point references.
    fn line3_endpoint_tangent(
        &self,
        handle: SketchEntityHandle,
        endpoint: SketchLineEndpoint,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<LineEndpointTangent3Exprs> {
        let (start, end) = self.line3_points(handle, constraint, rows)?;
        let tangent = match endpoint {
            SketchLineEndpoint::Start => [
                end.exprs[0].clone() - start.exprs[0].clone(),
                end.exprs[1].clone() - start.exprs[1].clone(),
                end.exprs[2].clone() - start.exprs[2].clone(),
            ],
            SketchLineEndpoint::End => [
                start.exprs[0].clone() - end.exprs[0].clone(),
                start.exprs[1].clone() - end.exprs[1].clone(),
                start.exprs[2].clone() - end.exprs[2].clone(),
            ],
        };
        let endpoint = match endpoint {
            SketchLineEndpoint::Start => start,
            SketchLineEndpoint::End => end,
        };
        Some(LineEndpointTangent3Exprs { endpoint, tangent })
    }

    /// Resolve the selected planar endpoint and displacement toward the other endpoint,
    /// reporting invalid line or point references.
    fn line2_endpoint_tangent(
        &self,
        handle: SketchEntityHandle,
        endpoint: SketchLineEndpoint,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<LineEndpointTangentExprs> {
        let (start, end) = self.line2_points(handle, constraint, rows)?;
        let tangent = match endpoint {
            SketchLineEndpoint::Start => [
                end.exprs[0].clone() - start.exprs[0].clone(),
                end.exprs[1].clone() - start.exprs[1].clone(),
            ],
            SketchLineEndpoint::End => [
                start.exprs[0].clone() - end.exprs[0].clone(),
                start.exprs[1].clone() - end.exprs[1].clone(),
            ],
        };
        let endpoint = match endpoint {
            SketchLineEndpoint::Start => start,
            SketchLineEndpoint::End => end,
        };
        Some(LineEndpointTangentExprs { endpoint, tangent })
    }

    /// Subtract the validated start coordinates from the end coordinates without normalizing the
    /// planar displacement.
    fn line2_direction(
        &self,
        handle: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<[Expr; 2]> {
        let (start, end) = self.line2_points(handle, constraint, rows)?;
        Some([
            end.exprs[0].clone() - start.exprs[0].clone(),
            end.exprs[1].clone() - start.exprs[1].clone(),
        ])
    }

    /// Subtract the planar cubic Bernstein value at the referenced parameter from the query
    /// point after resolving all four control points. This polynomial extends to every real
    /// parameter. Restricting candidate replay to a segment requires separate range rows.
    fn point_on_cubic2_exprs(
        &self,
        point: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<[Expr; 2]> {
        let point = self.point2_coordinates(point, constraint, rows)?;
        let Some(entity) = self.entity(cubic) else {
            rows.push(missing_entity_row(constraint, cubic));
            return None;
        };
        let SketchEntityKind::Cubic2(cubic) = &entity.kind else {
            rows.push(wrong_entity_row(
                constraint,
                entity.handle,
                "2D cubic Bezier",
            ));
            return None;
        };
        let p0 = self.point2_coordinates(cubic.p0, constraint, rows)?;
        let p1 = self.point2_coordinates(cubic.p1, constraint, rows)?;
        let p2 = self.point2_coordinates(cubic.p2, constraint, rows)?;
        let p3 = self.point2_coordinates(cubic.p3, constraint, rows)?;
        let parameter = self.parameter_expr(parameter, constraint, rows)?;
        let curve = cubic_bezier_point2_exprs(
            &coordinate_exprs2(&p0),
            &coordinate_exprs2(&p1),
            &coordinate_exprs2(&p2),
            &coordinate_exprs2(&p3),
            parameter,
        );
        Some([
            point.exprs[0].clone() - curve[0].clone(),
            point.exprs[1].clone() - curve[1].clone(),
        ])
    }

    /// Compare the workplane projection of a spatial point with a planar cubic evaluated at the
    /// retained parameter. The normal coordinate is free. Callers also emit the unit-quaternion
    /// row for the returned frame. Missing handles or a wrong entity kind produce diagnostics.
    fn projected_point_on_cubic3_exprs(
        &self,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedCubicBezierIncidenceExprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let point = self.point3_coordinates(point, constraint, rows)?;
        let Some(entity) = self.entity(cubic) else {
            rows.push(missing_entity_row(constraint, cubic));
            return None;
        };
        let SketchEntityKind::Cubic2(cubic) = &entity.kind else {
            rows.push(wrong_entity_row(
                constraint,
                entity.handle,
                "2D cubic Bezier",
            ));
            return None;
        };
        let p0 = self.point2_coordinates(cubic.p0, constraint, rows)?;
        let p1 = self.point2_coordinates(cubic.p1, constraint, rows)?;
        let p2 = self.point2_coordinates(cubic.p2, constraint, rows)?;
        let p3 = self.point2_coordinates(cubic.p3, constraint, rows)?;
        let parameter = self.parameter_expr(parameter, constraint, rows)?;
        let point_delta = [
            point.exprs[0].clone() - origin.exprs[0].clone(),
            point.exprs[1].clone() - origin.exprs[1].clone(),
            point.exprs[2].clone() - origin.exprs[2].clone(),
        ];
        let projected_point = projected_direction2(&point_delta, &quaternion);
        let curve = cubic_bezier_point2_exprs(
            &coordinate_exprs2(&p0),
            &coordinate_exprs2(&p1),
            &coordinate_exprs2(&p2),
            &coordinate_exprs2(&p3),
            parameter,
        );
        Some(ProjectedCubicBezierIncidenceExprs {
            quaternion,
            incidence: [
                projected_point[0].clone() - curve[0].clone(),
                projected_point[1].clone() - curve[1].clone(),
            ],
        })
    }

    /// Compare a projected query point with the cubic formed from four spatial controls
    /// projected into the same workplane. Heights of the controls and query drop out independently.
    /// The two incidence rows use the polynomial extension at the supplied parameter.
    fn projected_point_on_cubic_curve3_exprs(
        &self,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedCubicBezierIncidenceExprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let point = self.point3_coordinates(point, constraint, rows)?;
        let Some(entity) = self.entity(cubic) else {
            rows.push(missing_entity_row(constraint, cubic));
            return None;
        };
        let SketchEntityKind::Cubic3(cubic) = &entity.kind else {
            rows.push(wrong_entity_row(
                constraint,
                entity.handle,
                "3D cubic Bezier",
            ));
            return None;
        };
        let p0 =
            self.projected_point3_coordinates(cubic.p0, &origin, &quaternion, constraint, rows)?;
        let p1 =
            self.projected_point3_coordinates(cubic.p1, &origin, &quaternion, constraint, rows)?;
        let p2 =
            self.projected_point3_coordinates(cubic.p2, &origin, &quaternion, constraint, rows)?;
        let p3 =
            self.projected_point3_coordinates(cubic.p3, &origin, &quaternion, constraint, rows)?;
        let parameter = self.parameter_expr(parameter, constraint, rows)?;
        let point_delta = [
            point.exprs[0].clone() - origin.exprs[0].clone(),
            point.exprs[1].clone() - origin.exprs[1].clone(),
            point.exprs[2].clone() - origin.exprs[2].clone(),
        ];
        let projected_point = projected_direction2(&point_delta, &quaternion);
        let curve = cubic_bezier_point2_exprs(&p0, &p1, &p2, &p3, parameter);
        Some(ProjectedCubicBezierIncidenceExprs {
            quaternion,
            incidence: [
                projected_point[0].clone() - curve[0].clone(),
                projected_point[1].clone() - curve[1].clone(),
            ],
        })
    }

    /// Resolve a spatial point, subtract the frame origin and return its two in-plane quaternion-
    /// axis components.
    fn projected_point3_coordinates(
        &self,
        point: SketchEntityHandle,
        origin: &CoordinateExprs,
        quaternion: &[Expr; 4],
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<[Expr; 2]> {
        let point = self.point3_coordinates(point, constraint, rows)?;
        let delta = [
            point.exprs[0].clone() - origin.exprs[0].clone(),
            point.exprs[1].clone() - origin.exprs[1].clone(),
            point.exprs[2].clone() - origin.exprs[2].clone(),
        ];
        Some(projected_direction2(&delta, quaternion))
    }

    /// Project the four spatial controls relative to the frame origin and evaluate position and
    /// the first and second parameter derivatives at the retained parameter.
    fn projected_cubic3_point_tangent_exprs(
        &self,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        origin: &CoordinateExprs,
        quaternion: &[Expr; 4],
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<CubicPointTangentExprs> {
        let Some(entity) = self.entity(cubic) else {
            rows.push(missing_entity_row(constraint, cubic));
            return None;
        };
        let SketchEntityKind::Cubic3(cubic) = &entity.kind else {
            rows.push(wrong_entity_row(
                constraint,
                entity.handle,
                "3D cubic Bezier",
            ));
            return None;
        };
        let p0 =
            self.projected_point3_coordinates(cubic.p0, origin, quaternion, constraint, rows)?;
        let p1 =
            self.projected_point3_coordinates(cubic.p1, origin, quaternion, constraint, rows)?;
        let p2 =
            self.projected_point3_coordinates(cubic.p2, origin, quaternion, constraint, rows)?;
        let p3 =
            self.projected_point3_coordinates(cubic.p3, origin, quaternion, constraint, rows)?;
        let parameter = self.parameter_expr(parameter, constraint, rows)?;
        Some(cubic_point_tangent_exprs(&p0, &p1, &p2, &p3, parameter))
    }

    /// Compare planar cubic position and tangent with a selected segment endpoint and its inward
    /// direction. Lowering requires a zero tangent determinant and a strictly positive dot
    /// product, which excludes a stationary cubic or a zero-length segment.
    fn cubic_line_tangent_exprs(
        &self,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<CubicLineTangentExprs> {
        let cubic = self.cubic2_point_tangent_exprs(cubic, parameter, constraint, rows)?;
        let line = self.line2_endpoint_tangent(line, line_endpoint, constraint, rows)?;
        Some(CubicLineTangentExprs {
            endpoint_incidence: [
                line.endpoint.exprs[0].clone() - cubic.point[0].clone(),
                line.endpoint.exprs[1].clone() - cubic.point[1].clone(),
            ],
            tangent_cross: direction_cross2(&cubic.tangent, &line.tangent),
            tangent_dot: direction_dot2(&cubic.tangent, &line.tangent),
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Compare the planar cubic with the projected position and inward direction of a spatial
    /// segment endpoint.
    fn projected_cubic_line_tangent_exprs(
        &self,
        workplane: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedCubicLineTangentExprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let cubic = self.cubic2_point_tangent_exprs(cubic, parameter, constraint, rows)?;
        let line = self.line3_endpoint_tangent(line, line_endpoint, constraint, rows)?;
        let endpoint_delta = [
            line.endpoint.exprs[0].clone() - origin.exprs[0].clone(),
            line.endpoint.exprs[1].clone() - origin.exprs[1].clone(),
            line.endpoint.exprs[2].clone() - origin.exprs[2].clone(),
        ];
        let projected_endpoint = projected_direction2(&endpoint_delta, &quaternion);
        let projected_tangent = projected_direction2(&line.tangent, &quaternion);
        Some(ProjectedCubicLineTangentExprs {
            quaternion,
            tangent: CubicLineTangentExprs {
                endpoint_incidence: [
                    projected_endpoint[0].clone() - cubic.point[0].clone(),
                    projected_endpoint[1].clone() - cubic.point[1].clone(),
                ],
                tangent_cross: direction_cross2(&cubic.tangent, &projected_tangent),
                tangent_dot: direction_dot2(&cubic.tangent, &projected_tangent),
            },
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Project both the spatial cubic and line endpoint into the same chart for coincidence and
    /// tangent alignment.
    fn projected_cubic_curve_line_tangent_exprs(
        &self,
        workplane: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedCubicLineTangentExprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let cubic = self.projected_cubic3_point_tangent_exprs(
            cubic,
            parameter,
            &origin,
            &quaternion,
            constraint,
            rows,
        )?;
        let line = self.line3_endpoint_tangent(line, line_endpoint, constraint, rows)?;
        let endpoint_delta = [
            line.endpoint.exprs[0].clone() - origin.exprs[0].clone(),
            line.endpoint.exprs[1].clone() - origin.exprs[1].clone(),
            line.endpoint.exprs[2].clone() - origin.exprs[2].clone(),
        ];
        let projected_endpoint = projected_direction2(&endpoint_delta, &quaternion);
        let projected_tangent = projected_direction2(&line.tangent, &quaternion);
        Some(ProjectedCubicLineTangentExprs {
            quaternion,
            tangent: CubicLineTangentExprs {
                endpoint_incidence: [
                    projected_endpoint[0].clone() - cubic.point[0].clone(),
                    projected_endpoint[1].clone() - cubic.point[1].clone(),
                ],
                tangent_cross: direction_cross2(&cubic.tangent, &projected_tangent),
                tangent_dot: direction_dot2(&cubic.tangent, &projected_tangent),
            },
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Compare workplane positions and tangent directions of two spatial cubics at independently
    /// retained parameters.
    fn projected_cubic_curve_cubic_curve_tangent_exprs(
        &self,
        workplane: SketchEntityHandle,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedCubicCubicTangentExprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let first = self.projected_cubic3_point_tangent_exprs(
            first,
            first_parameter,
            &origin,
            &quaternion,
            constraint,
            rows,
        )?;
        let second = self.projected_cubic3_point_tangent_exprs(
            second,
            second_parameter,
            &origin,
            &quaternion,
            constraint,
            rows,
        )?;
        Some(ProjectedCubicCubicTangentExprs {
            quaternion,
            tangent: CubicCubicTangentExprs {
                point_incidence: [
                    first.point[0].clone() - second.point[0].clone(),
                    first.point[1].clone() - second.point[1].clone(),
                ],
                tangent_cross: direction_cross2(&first.tangent, &second.tangent),
                tangent_dot: direction_dot2(&first.tangent, &second.tangent),
            },
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Compare projected positions and both derivatives componentwise, preserving the original
    /// cubic parameters.
    fn projected_cubic_curve_cubic_curve_c2_exprs(
        &self,
        workplane: SketchEntityHandle,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedCubicCubicC2Exprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let first = self.projected_cubic3_point_tangent_exprs(
            first,
            first_parameter,
            &origin,
            &quaternion,
            constraint,
            rows,
        )?;
        let second = self.projected_cubic3_point_tangent_exprs(
            second,
            second_parameter,
            &origin,
            &quaternion,
            constraint,
            rows,
        )?;
        Some(ProjectedCubicCubicC2Exprs {
            quaternion,
            c2: CubicCubicC2Exprs {
                point: [
                    first.point[0].clone() - second.point[0].clone(),
                    first.point[1].clone() - second.point[1].clone(),
                ],
                first_derivative: [
                    first.tangent[0].clone() - second.tangent[0].clone(),
                    first.tangent[1].clone() - second.tangent[1].clone(),
                ],
                second_derivative: [
                    first.second_derivative[0].clone() - second.second_derivative[0].clone(),
                    first.second_derivative[1].clone() - second.second_derivative[1].clone(),
                ],
            },
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Build projected incidence, tangent alignment and signed-curvature comparisons. Geometric
    /// curvature requires both projected speeds to be nonzero.
    fn projected_cubic_curve_cubic_curve_g2_exprs(
        &self,
        workplane: SketchEntityHandle,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedCubicCubicG2Exprs> {
        let (origin, quaternion) =
            self.workplane_origin_and_quaternion(workplane, constraint, rows)?;
        let first = self.projected_cubic3_point_tangent_exprs(
            first,
            first_parameter,
            &origin,
            &quaternion,
            constraint,
            rows,
        )?;
        let second = self.projected_cubic3_point_tangent_exprs(
            second,
            second_parameter,
            &origin,
            &quaternion,
            constraint,
            rows,
        )?;
        let first_curvature = direction_cross2(&first.tangent, &first.second_derivative);
        let second_curvature = direction_cross2(&second.tangent, &second.second_derivative);
        let first_speed_squared = direction_dot2(&first.tangent, &first.tangent);
        let second_speed_squared = direction_dot2(&second.tangent, &second.tangent);
        let first_speed_sixth = expr_cube(first_speed_squared.clone());
        let second_speed_sixth = expr_cube(second_speed_squared.clone());
        Some(ProjectedCubicCubicG2Exprs {
            quaternion,
            g2: CubicCubicG2Exprs {
                point_incidence: [
                    first.point[0].clone() - second.point[0].clone(),
                    first.point[1].clone() - second.point[1].clone(),
                ],
                tangent_cross: direction_cross2(&first.tangent, &second.tangent),
                tangent_dot: direction_dot2(&first.tangent, &second.tangent),
                curvature_magnitude: first_curvature.clone()
                    * first_curvature.clone()
                    * second_speed_sixth
                    - second_curvature.clone() * second_curvature.clone() * first_speed_sixth,
                curvature_sign: first_curvature * second_curvature,
            },
        })
    }

    /// Build point coincidence and tangent cross and dot terms for two planar cubics at the
    /// selected parameters.
    fn cubic_cubic_tangent_exprs(
        &self,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<CubicCubicTangentExprs> {
        let first = self.cubic2_point_tangent_exprs(first, first_parameter, constraint, rows)?;
        let second = self.cubic2_point_tangent_exprs(second, second_parameter, constraint, rows)?;
        Some(CubicCubicTangentExprs {
            point_incidence: [
                first.point[0].clone() - second.point[0].clone(),
                first.point[1].clone() - second.point[1].clone(),
            ],
            tangent_cross: direction_cross2(&first.tangent, &second.tangent),
            tangent_dot: direction_dot2(&first.tangent, &second.tangent),
        })
    }

    /// Subtract corresponding planar positions, first derivatives and second derivatives at the
    /// two retained parameters.
    fn cubic_cubic_c2_exprs(
        &self,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<CubicCubicC2Exprs> {
        let first = self.cubic2_point_tangent_exprs(first, first_parameter, constraint, rows)?;
        let second = self.cubic2_point_tangent_exprs(second, second_parameter, constraint, rows)?;
        Some(CubicCubicC2Exprs {
            point: [
                first.point[0].clone() - second.point[0].clone(),
                first.point[1].clone() - second.point[1].clone(),
            ],
            first_derivative: [
                first.tangent[0].clone() - second.tangent[0].clone(),
                first.tangent[1].clone() - second.tangent[1].clone(),
            ],
            second_derivative: [
                first.second_derivative[0].clone() - second.second_derivative[0].clone(),
                first.second_derivative[1].clone() - second.second_derivative[1].clone(),
            ],
        })
    }

    /// Build planar contact and signed-curvature terms without dividing by speed. A regular G2
    /// join requires nonzero tangents.
    fn cubic_cubic_g2_exprs(
        &self,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<CubicCubicG2Exprs> {
        let first = self.cubic2_point_tangent_exprs(first, first_parameter, constraint, rows)?;
        let second = self.cubic2_point_tangent_exprs(second, second_parameter, constraint, rows)?;
        let first_curvature = direction_cross2(&first.tangent, &first.second_derivative);
        let second_curvature = direction_cross2(&second.tangent, &second.second_derivative);
        let first_speed_squared = direction_dot2(&first.tangent, &first.tangent);
        let second_speed_squared = direction_dot2(&second.tangent, &second.tangent);
        let first_speed_sixth = expr_cube(first_speed_squared.clone());
        let second_speed_sixth = expr_cube(second_speed_squared.clone());
        Some(CubicCubicG2Exprs {
            point_incidence: [
                first.point[0].clone() - second.point[0].clone(),
                first.point[1].clone() - second.point[1].clone(),
            ],
            tangent_cross: direction_cross2(&first.tangent, &second.tangent),
            tangent_dot: direction_dot2(&first.tangent, &second.tangent),
            curvature_magnitude: first_curvature.clone()
                * first_curvature.clone()
                * second_speed_sixth
                - second_curvature.clone() * second_curvature.clone() * first_speed_sixth,
            curvature_sign: first_curvature * second_curvature,
        })
    }

    /// Resolve the planar controls and parameter and evaluate the cubic position, first derivative
    /// and second derivative.
    fn cubic2_point_tangent_exprs(
        &self,
        handle: SketchEntityHandle,
        parameter: SketchParameterHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<CubicPointTangentExprs> {
        let Some(entity) = self.entity(handle) else {
            rows.push(missing_entity_row(constraint, handle));
            return None;
        };
        let SketchEntityKind::Cubic2(cubic) = &entity.kind else {
            rows.push(wrong_entity_row(
                constraint,
                entity.handle,
                "2D cubic Bezier",
            ));
            return None;
        };
        let p0 = self.point2_coordinates(cubic.p0, constraint, rows)?;
        let p1 = self.point2_coordinates(cubic.p1, constraint, rows)?;
        let p2 = self.point2_coordinates(cubic.p2, constraint, rows)?;
        let p3 = self.point2_coordinates(cubic.p3, constraint, rows)?;
        let parameter = self.parameter_expr(parameter, constraint, rows)?;
        Some(cubic_point_tangent_exprs(
            &coordinate_exprs2(&p0),
            &coordinate_exprs2(&p1),
            &coordinate_exprs2(&p2),
            &coordinate_exprs2(&p3),
            parameter,
        ))
    }

    /// Resolve the center, chosen endpoint and retained radius of a planar circular arc,
    /// recording missing or incompatible references. Only the selected endpoint participates.
    /// The caller constructs the incidence equation and the unsquared radius guard.
    fn arc2_endpoint_parts(
        &self,
        handle: SketchEntityHandle,
        endpoint: SketchArcEndpoint,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ArcEndpointExprs> {
        let Some(entity) = self.entity(handle) else {
            rows.push(missing_entity_row(constraint, handle));
            return None;
        };
        let SketchEntityKind::ArcOfCircle2(arc) = &entity.kind else {
            rows.push(wrong_entity_row(constraint, handle, "2D circular arc"));
            return None;
        };
        let center = self.point2_coordinates(arc.center, constraint, rows)?;
        let endpoint = match endpoint {
            SketchArcEndpoint::Start => self.point2_coordinates(arc.start, constraint, rows)?,
            SketchArcEndpoint::End => self.point2_coordinates(arc.end, constraint, rows)?,
        };
        let radius = self.distance_expr(arc.radius, constraint, rows)?;
        Some(ArcEndpointExprs {
            center,
            endpoint,
            radius,
        })
    }

    /// Build endpoint radius equations and compare segment length with the principal unsigned
    /// minor-arc length, retaining the symbolic inverse cosine. The caller checks the original
    /// radius for strict positivity. Coincident endpoints permit a zero-length segment.
    fn line_arc_length_exprs(
        &self,
        line: SketchEntityHandle,
        arc: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<LineArcLengthExprs> {
        let line_direction = self.line2_direction(line, constraint, rows)?;
        let Some(entity) = self.entity(arc) else {
            rows.push(missing_entity_row(constraint, arc));
            return None;
        };
        let SketchEntityKind::ArcOfCircle2(arc) = &entity.kind else {
            rows.push(wrong_entity_row(
                constraint,
                entity.handle,
                "2D circular arc",
            ));
            return None;
        };
        let center = self.point2_coordinates(arc.center, constraint, rows)?;
        let start = self.point2_coordinates(arc.start, constraint, rows)?;
        let end = self.point2_coordinates(arc.end, constraint, rows)?;
        let radius = self.distance_expr(arc.radius, constraint, rows)?;
        Some(line_arc_length_exprs(
            &coordinate_exprs2(&center),
            &coordinate_exprs2(&start),
            &coordinate_exprs2(&end),
            radius,
            &line_direction,
        ))
    }

    /// Resolve a planar segment and arc and pass the major/minor and cross-sign selections into
    /// the sweep length equations. The orientation inequality is inclusive. Antipodal endpoints
    /// give a half turn in both sizes, and coincident endpoints give a zero or full turn.
    fn line_arc_sweep_length_exprs(
        &self,
        line: SketchEntityHandle,
        arc: SketchEntityHandle,
        sweep: SketchArcLengthSweep,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<LineArcSweepLengthExprs> {
        let line_direction = self.line2_direction(line, constraint, rows)?;
        let Some(entity) = self.entity(arc) else {
            rows.push(missing_entity_row(constraint, arc));
            return None;
        };
        let SketchEntityKind::ArcOfCircle2(arc) = &entity.kind else {
            rows.push(wrong_entity_row(
                constraint,
                entity.handle,
                "2D circular arc",
            ));
            return None;
        };
        let center = self.point2_coordinates(arc.center, constraint, rows)?;
        let start = self.point2_coordinates(arc.start, constraint, rows)?;
        let end = self.point2_coordinates(arc.end, constraint, rows)?;
        let radius = self.distance_expr(arc.radius, constraint, rows)?;
        Some(line_arc_sweep_length_exprs(
            &coordinate_exprs2(&center),
            &coordinate_exprs2(&start),
            &coordinate_exprs2(&end),
            radius,
            &line_direction,
            sweep,
        ))
    }

    /// Project the spatial segment displacement and compare it with the selected sweep of an arc
    /// already expressed in workplane coordinates. Only the two projected components count toward
    /// segment length. The returned quaternion supplies the separate unit-frame equation.
    fn projected_line_arc_sweep_length_exprs(
        &self,
        workplane: SketchEntityHandle,
        line: SketchEntityHandle,
        arc: SketchEntityHandle,
        sweep: SketchArcLengthSweep,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ProjectedLineArcSweepLengthExprs> {
        let quaternion = self.workplane_quaternion(workplane, constraint, rows)?;
        let line_direction = self.line3_direction(line, constraint, rows)?;
        let projected_direction = projected_direction2(&line_direction, &quaternion);
        let Some(entity) = self.entity(arc) else {
            rows.push(missing_entity_row(constraint, arc));
            return None;
        };
        let SketchEntityKind::ArcOfCircle2(arc) = &entity.kind else {
            rows.push(wrong_entity_row(
                constraint,
                entity.handle,
                "2D circular arc",
            ));
            return None;
        };
        let center = self.point2_coordinates(arc.center, constraint, rows)?;
        let start = self.point2_coordinates(arc.start, constraint, rows)?;
        let end = self.point2_coordinates(arc.end, constraint, rows)?;
        let radius = self.distance_expr(arc.radius, constraint, rows)?;
        Some(ProjectedLineArcSweepLengthExprs {
            arc: line_arc_sweep_length_exprs(
                &coordinate_exprs2(&center),
                &coordinate_exprs2(&start),
                &coordinate_exprs2(&end),
                radius,
                &projected_direction,
                sweep,
            ),
            quaternion,
        })
    }

    /// Resolve the measured segment and supporting line independently. Return their cleared
    /// equality and the squared supporting length that must be strictly positive.
    fn line_length_point_line_comparison(
        &self,
        length_line: SketchEntityHandle,
        point: SketchEntityHandle,
        distance_line: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<(Expr, Expr)> {
        let (Some(length_direction), Some((distance_numerator, distance_denominator))) = (
            self.line2_direction(length_line, constraint, rows),
            self.point_line_distance_squared_parts(point, distance_line, constraint, rows),
        ) else {
            return None;
        };
        Some((
            squared_norm2(&length_direction) * distance_denominator.clone() - distance_numerator,
            distance_denominator,
        ))
    }

    /// Resolve both query/support pairs in operand order. Return the cross-multiplied
    /// equality and the two squared lengths that guard the original denominators.
    fn point_line_distance_comparison(
        &self,
        a_point: SketchEntityHandle,
        a_line: SketchEntityHandle,
        b_point: SketchEntityHandle,
        b_line: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<(Expr, Expr, Expr)> {
        let (Some((a_numerator, a_denominator)), Some((b_numerator, b_denominator))) = (
            self.point_line_distance_squared_parts(a_point, a_line, constraint, rows),
            self.point_line_distance_squared_parts(b_point, b_line, constraint, rows),
        ) else {
            return None;
        };
        Some((
            a_numerator * b_denominator.clone() - b_numerator * a_denominator.clone(),
            a_denominator,
            b_denominator,
        ))
    }

    /// Return the squared determinant and squared line length for a planar supporting-line
    /// distance. Their quotient is squared distance to the infinite supporting line. Callers
    /// must require positive squared length before consuming that ratio.
    fn point_line_distance_squared_parts(
        &self,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<(Expr, Expr)> {
        let point = self.point2_coordinates(point, constraint, rows)?;
        let (start, end) = self.line2_points(line, constraint, rows)?;
        let direction = [
            end.exprs[0].clone() - start.exprs[0].clone(),
            end.exprs[1].clone() - start.exprs[1].clone(),
        ];
        let point_delta = [
            point.exprs[0].clone() - start.exprs[0].clone(),
            point.exprs[1].clone() - start.exprs[1].clone(),
        ];
        let cross = direction_cross2(&point_delta, &direction);
        Some((cross.clone() * cross, squared_norm2(&direction)))
    }
}

/// Retain the unsquared circle radius for candidate replay. Squared incidence also
/// holds for a negative radius; this guard admits zero and rejects negative bindings.
fn circle_radius_form(radius: Expr, strategy: SketchResidualStrategy) -> SketchResidualForm {
    SketchResidualForm {
        kind: SketchResidualFormKind::NonnegativeCircleRadius,
        role: SketchResidualFormRole::ExactProof,
        strategy: Some(strategy),
        residual: radius,
    }
}

/// Retain the unsquared radius of a circle used for tangency. The exact-proof row
/// requires a positive candidate binding to give the circle a regular tangent.
fn positive_circle_radius_form(
    radius: Expr,
    strategy: SketchResidualStrategy,
) -> SketchResidualForm {
    SketchResidualForm {
        kind: SketchResidualFormKind::PositiveCircleRadius,
        role: SketchResidualFormRole::ExactProof,
        strategy: Some(strategy),
        residual: radius,
    }
}

/// Retain the unsquared arc radius for candidate replay. A zero-radius candidate
/// can satisfy squared incidence while having no circular tangent or sweep.
fn positive_arc_radius_form(radius: Expr, strategy: SketchResidualStrategy) -> SketchResidualForm {
    SketchResidualForm {
        kind: SketchResidualFormKind::PositiveArcRadius,
        role: SketchResidualFormRole::ExactProof,
        strategy: Some(strategy),
        residual: radius,
    }
}

/// Retain squared length in the plane used by the constraint. Candidate replay
/// checks strict positivity there, including when a spatial direction projects to zero.
fn direction_guard_form(
    direction: &[Expr; 2],
    strategy: SketchResidualStrategy,
) -> SketchResidualForm {
    SketchResidualForm {
        kind: SketchResidualFormKind::PositiveDirectionLengthSquared,
        role: SketchResidualFormRole::ExactProof,
        strategy: Some(strategy),
        residual: squared_norm2(direction),
    }
}

/// Retain one supporting line’s squared length before clearing a distance denominator.
/// Replay requires a positive value for each support at the candidate coordinates.
fn support_guard_form(
    squared_length: Expr,
    strategy: SketchResidualStrategy,
) -> SketchResidualForm {
    SketchResidualForm {
        kind: SketchResidualFormKind::PositiveDenominatorLengthSquared,
        role: SketchResidualFormRole::ExactProof,
        strategy: Some(strategy),
        residual: squared_length,
    }
}

/// Resolved sketch point used to check dimension and build symbolic displacements.
#[derive(Clone, Debug)]
struct CoordinateExprs {
    /// Source point for dimension diagnostics.
    handle: SketchEntityHandle,
    /// Coordinate expressions in x, y and, for spatial points, z order.
    exprs: Vec<Expr>,
}

impl CoordinateExprs {
    /// Return the number of coordinate expressions retained for this point.
    fn len(&self) -> usize {
        self.exprs.len()
    }
}

/// Planar circular arc data needed by contact equations at a selected endpoint.
#[derive(Clone, Debug)]
struct ArcEndpointExprs {
    /// Coordinates of the retained center.
    center: CoordinateExprs,
    /// Coordinates of the start or end chosen by the caller.
    endpoint: CoordinateExprs,
    /// Scalar resolved from the arc’s distance entity.
    radius: Expr,
}

/// Selected planar segment endpoint and its inward direction.
#[derive(Clone, Debug)]
struct LineEndpointTangentExprs {
    /// Point selected by the endpoint enum.
    endpoint: CoordinateExprs,
    /// Displacement from the chosen endpoint to the other endpoint, with its original length.
    tangent: [Expr; 2],
}

/// Selected spatial segment endpoint and its inward direction.
#[derive(Clone, Debug)]
struct LineEndpointTangent3Exprs {
    /// Point selected by the endpoint enum.
    endpoint: CoordinateExprs,
    /// Displacement from the chosen endpoint to the other endpoint, with its original length.
    tangent: [Expr; 3],
}

/// Planar cubic contact with a selected line endpoint.
#[derive(Clone, Debug)]
struct CubicLineTangentExprs {
    /// Difference between the evaluated cubic point and the selected line endpoint.
    endpoint_incidence: [Expr; 2],
    /// Determinant of the two tangent vectors, zero for collinear directions.
    tangent_cross: Expr,
    /// Tangent dot product used to select the orientation branch.
    tangent_dot: Expr,
}

/// Center and radius shared by planar circles and circular arc supports.
#[derive(Clone, Debug)]
struct CirclePartsExprs {
    /// Resolved center point.
    center: CoordinateExprs,
    /// Scalar supplied by the distance entity for the radius.
    radius: Expr,
}

/// Equations for common centers, independent of radii.
#[derive(Clone, Debug)]
struct ConcentricExprs {
    /// Coordinate differences between the centers in the plane.
    center: [Expr; 2],
}

/// First-order planar contact terms at two retained cubic parameters.
#[derive(Clone, Debug)]
struct CubicCubicTangentExprs {
    /// Coordinate differences that vanish when the two evaluated points coincide.
    point_incidence: [Expr; 2],
    /// Determinant of the two tangent vectors, zero for collinear directions.
    tangent_cross: Expr,
    /// Tangent dot product used to select the orientation branch.
    tangent_dot: Expr,
}

/// Planar geometric curvature matching at two parameters with nonzero speeds.
#[derive(Clone, Debug)]
struct CubicCubicG2Exprs {
    /// Coordinate differences that vanish when the two evaluated points coincide.
    point_incidence: [Expr; 2],
    /// Determinant of the two tangent vectors, zero for collinear directions.
    tangent_cross: Expr,
    /// Tangent dot product used to select the orientation branch.
    tangent_dot: Expr,
    /// Difference of squared curvature numerators scaled by the opposite speed to the sixth
    /// power.
    curvature_magnitude: Expr,
    /// Product of the two signed curvature numerators used to compare bending direction.
    curvature_sign: Expr,
}

/// Componentwise parametric contact through second order at two chosen cubic parameters.
#[derive(Clone, Debug)]
struct CubicCubicC2Exprs {
    /// Coordinate differences that vanish when the two evaluated points coincide.
    point: [Expr; 2],
    /// Difference of the two first derivatives in their original parameterizations.
    first_derivative: [Expr; 2],
    /// Difference of the two second derivatives in those same parameterizations.
    second_derivative: [Expr; 2],
}

/// Clone x and y from a point already validated as planar.
fn coordinate_exprs2(coordinates: &CoordinateExprs) -> [Expr; 2] {
    debug_assert_eq!(coordinates.len(), 2);
    [coordinates.exprs[0].clone(), coordinates.exprs[1].clone()]
}

/// Clone x, y and z from a point already validated as spatial.
fn coordinate_exprs3(coordinates: &CoordinateExprs) -> [Expr; 3] {
    debug_assert_eq!(coordinates.len(), 3);
    [
        coordinates.exprs[0].clone(),
        coordinates.exprs[1].clone(),
        coordinates.exprs[2].clone(),
    ]
}

/// Form the third power by symbolic multiplication for speed-to-the-sixth curvature terms.
fn expr_cube(value: Expr) -> Expr {
    value.clone() * value.clone() * value
}

/// Evaluate both planar coordinates in the cubic Bernstein basis. The caller supplies the
/// parameter domain. Outside the unit interval the same expression evaluates the polynomial
/// extension of the span.
fn cubic_bezier_point2_exprs(
    p0: &[Expr; 2],
    p1: &[Expr; 2],
    p2: &[Expr; 2],
    p3: &[Expr; 2],
    parameter: Expr,
) -> [Expr; 2] {
    let one_minus_t = Expr::int(1) - parameter.clone();
    let b0 = one_minus_t.clone() * one_minus_t.clone() * one_minus_t.clone();
    let b1 = Expr::int(3) * one_minus_t.clone() * one_minus_t * parameter.clone();
    let b2 =
        Expr::int(3) * (Expr::int(1) - parameter.clone()) * parameter.clone() * parameter.clone();
    let b3 = parameter.clone() * parameter.clone() * parameter;
    [
        p0[0].clone() * b0.clone()
            + p1[0].clone() * b1.clone()
            + p2[0].clone() * b2.clone()
            + p3[0].clone() * b3.clone(),
        p0[1].clone() * b0 + p1[1].clone() * b1 + p2[1].clone() * b2 + p3[1].clone() * b3,
    ]
}

/// Return +1 for counterclockwise traversal and −1 for clockwise traversal.
fn tangent_orientation_sign(orientation: SketchTangentOrientation) -> i8 {
    match orientation {
        SketchTangentOrientation::CounterClockwise => 1,
        SketchTangentOrientation::Clockwise => -1,
    }
}

/// Return +1 when the radius vectors should point the same way and −1 for opposite directions.
fn arc_tangency_branch_sign(branch: SketchArcTangencyBranch) -> i8 {
    match branch {
        SketchArcTangencyBranch::SameRadiusDirection => 1,
        SketchArcTangencyBranch::OppositeRadiusDirection => -1,
    }
}

/// Differences of two spatial points projected onto the workplane axes. The signed
/// distance parameter is squared in the metric equality, and the normal separation is free.
#[derive(Clone, Debug)]
struct ProjectedPointDistanceExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared workplane length of the displacement between the two spatial points.
    projected_squared: Expr,
    /// Scalar expression from the referenced distance entity.
    distance: Expr,
}

/// Residuals for projection onto a planar circle.
#[derive(Clone, Debug)]
struct ProjectedPointCircleIncidenceExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared workplane distance to the circle center minus squared radius.
    incidence: Expr,
    /// Unsquared source radius used by the nonnegative distance check.
    radius: Expr,
}

/// Coordinate residuals for aligning a spatial point with a planar center.
#[derive(Clone, Debug)]
struct ProjectedPointConcentricExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Workplane point coordinates minus the retained center coordinates, in U, V order.
    center: [Expr; 2],
}

/// Frame and sector obligations for projected point-on-arc incidence.
#[derive(Clone, Debug)]
struct ProjectedPointArcIncidenceExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Endpoint and point radius residuals and signed inequalities for the selected arc sector.
    arc: ArcPointIncidenceExprs,
}

/// Terms for checking the projected supporting line against the circle radius.
#[derive(Clone, Debug)]
struct ProjectedLineCircleTangentExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared projected center-line determinant minus squared radius times squared projected line
    /// length.
    tangency: Expr,
    /// Candidate squared length of the supporting direction after projection into U/V.
    direction_squared: Expr,
    /// Unsquared radius used to exclude point circles and negative radius parameters.
    radius: Expr,
}

/// First-order contact of a planar arc with a spatial operand projected into the workplane.
#[derive(Clone, Debug)]
struct ProjectedArcTangentExprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// Incidence, radius and orientation evaluated using the projected point and tangent.
    tangent: ArcTangentExprs,
}

/// Second-order contact of a projected spatial cubic with a planar arc.
#[derive(Clone, Debug)]
struct ProjectedArcCubicCurveSecondOrderContactExprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// Planar incidence, tangent and curvature conditions.
    contact: ArcCubicSecondOrderContactExprs,
}

/// Reflection conditions for two projected points about a projected line.
#[derive(Clone, Debug)]
struct ProjectedLineSymmetryExprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// Determinant using twice the midpoint displacement from the axis origin, avoiding division by two.
    midpoint_on_axis: Expr,
    /// Dot product testing perpendicularity of the interpoint displacement to the axis.
    perpendicular_offset: Expr,
    /// U/V direction of the mirror axis. Its squared length must be strictly positive.
    axis_direction: [Expr; 2],
}

/// Workplane terms shared by the lower and upper point-pair inequalities.
#[derive(Clone, Debug)]
struct ProjectedPointRangeExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared workplane length of the point-pair displacement.
    projected_squared: Expr,
}

/// Squared projected separations for two spatial point pairs.
#[derive(Clone, Debug)]
struct ProjectedEqualPointPointDistancesExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared projected separation of the first pair of points.
    first_squared: Expr,
    /// Squared projected separation of the second pair of points.
    second_squared: Expr,
}

/// Compare squared projected separation to squared planar radius. Both signs of the
/// radius parameter satisfy the magnitude equation, including for an arc support.
#[derive(Clone, Debug)]
struct ProjectedPointRadiusEqualityExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared projected separation of the spatial point pair.
    point_squared: Expr,
    /// Scalar expression from the circle or arc’s retained distance entity.
    radius: Expr,
}

/// Exact polynomial terms and the signed determinant retained for alternate point-line proposal
/// forms.
#[derive(Clone, Debug)]
struct ProjectedPointLineDistanceExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared determinant of the projected point offset and line direction.
    distance_numerator: Expr,
    /// Squared length of the projected line direction. A distance quotient requires this to be
    /// positive.
    distance_denominator: Expr,
    /// Oriented determinant before squaring, used by the two signed proposal branches.
    signed_cross: Expr,
    /// Scalar expression from the referenced distance entity.
    distance: Expr,
}

/// Terms for collinearity of a point and a supporting line in workplane coordinates.
#[derive(Clone, Debug)]
struct ProjectedPointLineIncidenceExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Signed determinant of the projected point offset and line direction.
    incidence: Expr,
    /// Endpoint displacement in UV coordinates used to prove the support exists.
    direction: [Expr; 2],
}

/// Point-on-cubic equations in the common workplane chart. The two UV rows
/// share the same curve parameter. Any span restriction is a separate obligation.
#[derive(Clone, Debug)]
struct ProjectedCubicBezierIncidenceExprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// Projected query coordinates minus cubic coordinates at the retained parameter.
    incidence: [Expr; 2],
}

/// Cubic and line endpoint contact conditions in workplane coordinates.
#[derive(Clone, Debug)]
struct ProjectedCubicLineTangentExprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// Point coincidence and orientation terms computed in the plane.
    tangent: CubicLineTangentExprs,
}

/// First-order contact of two projected cubic curves.
#[derive(Clone, Debug)]
struct ProjectedCubicCubicTangentExprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// Planar point coincidence and tangent alignment at the two parameters.
    tangent: CubicCubicTangentExprs,
}

/// Second-order parametric contact of two projected cubic curves.
#[derive(Clone, Debug)]
struct ProjectedCubicCubicC2Exprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// Workplane position and first- and second-derivative differences.
    c2: CubicCubicC2Exprs,
}

/// Geometric curvature matching between two projected cubic curves.
#[derive(Clone, Debug)]
struct ProjectedCubicCubicG2Exprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// Planar incidence, tangent and curvature comparisons.
    g2: CubicCubicG2Exprs,
}

/// Metric terms shared by both projected point-line range inequalities.
#[derive(Clone, Debug)]
struct ProjectedPointLineRangeExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared determinant of the projected point offset and line direction.
    distance_numerator: Expr,
    /// Squared length of the projected line direction. A distance quotient requires this to be
    /// positive.
    distance_denominator: Expr,
}

/// Denominator-cleared terms comparing supporting-line distance with a retained radius.
#[derive(Clone, Debug)]
struct ProjectedPointLineRadiusEqualityExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared determinant of the projected point offset and line direction.
    distance_numerator: Expr,
    /// Squared length of the projected line direction. A distance quotient requires this to be
    /// positive.
    distance_denominator: Expr,
    /// Scalar expression from the circle or arc’s retained distance entity.
    radius: Expr,
}

/// Terms used to cross-multiply two projected supporting-line distances.
#[derive(Clone, Debug)]
struct ProjectedEqualPointLineDistancesExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared projected determinant for the first point and line.
    a_numerator: Expr,
    /// Squared projected direction of the first line.
    a_denominator: Expr,
    /// Squared projected determinant for the second point and line.
    b_numerator: Expr,
    /// Squared projected direction of the second line.
    b_denominator: Expr,
}

/// Terms for comparing a projected point-pair distance and a projected supporting-line distance.
#[derive(Clone, Debug)]
struct ProjectedPointDistancePointLineDistanceExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared projected separation of the spatial point pair.
    point_squared: Expr,
    /// Squared determinant of the projected point offset and line direction.
    distance_numerator: Expr,
    /// Squared length of the projected line direction. A distance quotient requires this to be
    /// positive.
    distance_denominator: Expr,
}

/// Squared projected lengths for the two segments being compared.
#[derive(Clone, Debug)]
struct ProjectedLineLengthEqualityExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared workplane length of the first segment direction.
    first_squared: Expr,
    /// Squared workplane length of the second segment direction.
    second_squared: Expr,
}

/// Metric terms comparing a projected segment with a planar circle or arc radius.
#[derive(Clone, Debug)]
struct ProjectedLineRadiusEqualityExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared length of the segment direction in workplane coordinates.
    line_squared: Expr,
    /// Scalar expression from the circle or arc’s retained distance entity.
    radius: Expr,
}

/// Metric terms shared by the lower and upper projected segment length bounds.
#[derive(Clone, Debug)]
struct ProjectedLineLengthRangeExprs {
    /// Retained scalar-first workplane quaternion used by the unit-frame guard.
    quaternion: [Expr; 4],
    /// Squared workplane length of the segment direction.
    projected_squared: Expr,
}

/// Terms for comparing a projected segment length with a projected supporting-line distance.
#[derive(Clone, Debug)]
struct ProjectedLineLengthPointLineDistanceExprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// Squared norm of the segment displacement in workplane coordinates.
    length_squared: Expr,
    /// Squared planar determinant of the query displacement and supporting-line direction.
    distance_numerator: Expr,
    /// Squared norm of the projected supporting-line direction. A distance requires this to be
    /// positive.
    distance_denominator: Expr,
}

/// Length comparison for a projected spatial segment and a selected planar arc sweep.
#[derive(Clone, Debug)]
struct ProjectedLineArcSweepLengthExprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// Line and arc metric terms and the requested sweep branch.
    arc: LineArcSweepLengthExprs,
}

/// Directed-angle equality for two pairs of projected directions.
#[derive(Clone, Debug)]
struct ProjectedOrientedAngleExprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// Collinearity and same-branch terms comparing the two planar angle vectors.
    angle: OrientedAngleExprs,
}

/// Parallelism, perpendicularity or orientation of projected directions.
#[derive(Clone, Debug)]
struct ProjectedDirectionRelationExprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// First segment direction in workplane coordinates.
    a: [Expr; 2],
    /// Second segment direction in workplane coordinates.
    b: [Expr; 2],
}

/// Attach a missing entity handle to its source constraint without allocating a residual index.
fn missing_entity_row(
    constraint: &SketchConstraint,
    handle: SketchEntityHandle,
) -> SketchGeneratedRow {
    SketchGeneratedRow {
        constraint: constraint.handle,
        residual_index: None,
        name: constraint.name.clone(),
        strategy: None,
        status: SketchGeneratedRowStatus::MissingEntity(handle),
    }
}

/// Report the incompatible entity handle and expected family on the original constraint.
fn wrong_entity_row(
    constraint: &SketchConstraint,
    handle: SketchEntityHandle,
    expected: &'static str,
) -> SketchGeneratedRow {
    SketchGeneratedRow {
        constraint: constraint.handle,
        residual_index: None,
        name: constraint.name.clone(),
        strategy: None,
        status: SketchGeneratedRowStatus::WrongEntityKind { handle, expected },
    }
}

/// Preserve the source handle, strategy and invalid or unresolved bound status in a diagnostic
/// row.
fn invalid_bound_row(
    constraint: &SketchConstraint,
    name: impl Into<String>,
    strategy: SketchResidualStrategy,
    status: SketchGeneratedRowStatus,
) -> SketchGeneratedRow {
    SketchGeneratedRow {
        constraint: constraint.handle,
        residual_index: None,
        name: name.into(),
        strategy: Some(strategy),
        status,
    }
}

/// Check structural signs and endpoint order using the unprojected squared-distance strategy.
fn validate_distance_bounds(
    constraint: &SketchConstraint,
    lower: Option<&Real>,
    upper: Option<&Real>,
    rows: &mut Vec<SketchGeneratedRow>,
) -> bool {
    validate_distance_bounds_with_strategy(
        constraint,
        lower,
        upper,
        SketchResidualStrategy::BoundedSquaredDistance,
        rows,
    )
}

/// Check lower then upper for a known nonnegative sign, followed by the sign of upper minus
/// lower. Append the first invalid or unresolved result before any bound is squared.
fn validate_distance_bounds_with_strategy(
    constraint: &SketchConstraint,
    lower: Option<&Real>,
    upper: Option<&Real>,
    strategy: SketchResidualStrategy,
    rows: &mut Vec<SketchGeneratedRow>,
) -> bool {
    for (label, bound) in [("lower", lower), ("upper", upper)] {
        if let Some(bound) = bound {
            match bound.structural_facts().sign {
                Some(RealSign::Negative) => {
                    rows.push(invalid_bound_row(
                        constraint,
                        format!("{} {label} distance", constraint.name),
                        strategy,
                        SketchGeneratedRowStatus::InvalidExactBound,
                    ));
                    return false;
                }
                Some(RealSign::Zero | RealSign::Positive) => {}
                None => {
                    rows.push(invalid_bound_row(
                        constraint,
                        format!("{} {label} distance", constraint.name),
                        strategy,
                        SketchGeneratedRowStatus::UnresolvedExactBound,
                    ));
                    return false;
                }
            }
        }
    }
    if let (Some(lower), Some(upper)) = (lower, upper) {
        match (upper.clone() - lower.clone()).structural_facts().sign {
            Some(RealSign::Negative) => {
                rows.push(invalid_bound_row(
                    constraint,
                    constraint.name.clone(),
                    strategy,
                    SketchGeneratedRowStatus::InvalidExactBound,
                ));
                return false;
            }
            Some(RealSign::Zero | RealSign::Positive) => {}
            None => {
                rows.push(invalid_bound_row(
                    constraint,
                    constraint.name.clone(),
                    strategy,
                    SketchGeneratedRowStatus::UnresolvedExactBound,
                ));
                return false;
            }
        }
    }
    true
}

/// Record a rejected or unresolved scalar margin with the parameter-margin strategy.
fn invalid_parameter_margin_row(
    constraint: &SketchConstraint,
    status: SketchGeneratedRowStatus,
) -> SketchGeneratedRow {
    SketchGeneratedRow {
        constraint: constraint.handle,
        residual_index: None,
        name: constraint.name.clone(),
        strategy: Some(SketchResidualStrategy::ParameterMargin),
        status,
    }
}

/// Permit a structurally nonnegative margin and distinguish a negative margin from an unknown
/// sign.
fn validate_parameter_margin(
    constraint: &SketchConstraint,
    margin: &Real,
    rows: &mut Vec<SketchGeneratedRow>,
) -> bool {
    match margin.structural_facts().sign {
        Some(RealSign::Negative) => {
            rows.push(invalid_parameter_margin_row(
                constraint,
                SketchGeneratedRowStatus::InvalidExactBound,
            ));
            false
        }
        Some(RealSign::Zero | RealSign::Positive) => true,
        None => {
            rows.push(invalid_parameter_margin_row(
                constraint,
                SketchGeneratedRowStatus::UnresolvedExactBound,
            ));
            false
        }
    }
}

/// Attach a ratio validation failure to the originating constraint and its selected strategy.
fn invalid_length_ratio_row(
    constraint: &SketchConstraint,
    strategy: SketchResidualStrategy,
    status: SketchGeneratedRowStatus,
) -> SketchGeneratedRow {
    SketchGeneratedRow {
        constraint: constraint.handle,
        residual_index: None,
        name: constraint.name.clone(),
        strategy: Some(strategy),
        status,
    }
}

/// Require a structurally nonnegative numerator and positive denominator, reporting the first
/// violated or undecided requirement.
fn validate_length_ratio(
    constraint: &SketchConstraint,
    numerator: &Real,
    denominator: &Real,
    strategy: SketchResidualStrategy,
    rows: &mut Vec<SketchGeneratedRow>,
) -> bool {
    let numerator_ok = match numerator.structural_facts().sign {
        Some(RealSign::Zero | RealSign::Positive) => true,
        Some(RealSign::Negative) => {
            rows.push(invalid_length_ratio_row(
                constraint,
                strategy,
                SketchGeneratedRowStatus::InvalidExactBound,
            ));
            false
        }
        None => {
            rows.push(invalid_length_ratio_row(
                constraint,
                strategy,
                SketchGeneratedRowStatus::UnresolvedExactBound,
            ));
            false
        }
    };
    if !numerator_ok {
        return false;
    }
    match denominator.structural_facts().sign {
        Some(RealSign::Positive) => true,
        Some(RealSign::Negative | RealSign::Zero) => {
            rows.push(invalid_length_ratio_row(
                constraint,
                strategy,
                SketchGeneratedRowStatus::InvalidExactBound,
            ));
            false
        }
        None => {
            rows.push(invalid_length_ratio_row(
                constraint,
                strategy,
                SketchGeneratedRowStatus::UnresolvedExactBound,
            ));
            false
        }
    }
}

/// Sum squared coordinate differences. Callers must supply equal-dimensional points because the
/// zip ends at the shorter slice.
fn squared_distance(a: &[Expr], b: &[Expr]) -> Expr {
    a.iter()
        .zip(b)
        .fold(Expr::zero(), |sum, (a_coord, b_coord)| {
            let delta = a_coord.clone() - b_coord.clone();
            sum + delta.clone() * delta
        })
}

/// Build the signed determinant, positive for a counterclockwise turn between nonzero planar
/// vectors.
fn direction_cross2(a: &[Expr; 2], b: &[Expr; 2]) -> Expr {
    a[0].clone() * b[1].clone() - a[1].clone() * b[0].clone()
}

/// Build the planar inner product used by angle, orientation and normality equations.
fn direction_dot2(a: &[Expr; 2], b: &[Expr; 2]) -> Expr {
    a[0].clone() * b[0].clone() + a[1].clone() * b[1].clone()
}

/// Build the spatial inner product before resolving components in a workplane frame.
fn dot3_expr(a: &[Expr; 3], b: &[Expr; 3]) -> Expr {
    a[0].clone() * b[0].clone() + a[1].clone() * b[1].clone() + a[2].clone() * b[2].clone()
}

/// Sum squared planar components without taking a square root.
fn squared_norm2(direction: &[Expr; 2]) -> Expr {
    direction[0].clone() * direction[0].clone() + direction[1].clone() * direction[1].clone()
}

/// Compare squared cosine magnitudes by cross multiplication and retain the dot-product
/// signs lost by squaring. The caller separately guards all four direction lengths.
fn unsigned_angle_comparisons(
    a: &[Expr; 2],
    b: &[Expr; 2],
    c: &[Expr; 2],
    d: &[Expr; 2],
) -> (Expr, Expr) {
    let first = direction_dot2(a, b);
    let second = direction_dot2(c, d);
    let squared = first.clone() * first.clone() * squared_norm2(c) * squared_norm2(d)
        - second.clone() * second.clone() * squared_norm2(a) * squared_norm2(b);
    (squared, first * second)
}

/// Divide the planar dot product by the product of the two lengths. Both direction vectors must
/// be nonzero.
fn angle_cosine_expr(a: &[Expr; 2], b: &[Expr; 2]) -> Expr {
    direction_dot2(a, b) / (squared_norm2(a).sqrt() * squared_norm2(b).sqrt())
}
