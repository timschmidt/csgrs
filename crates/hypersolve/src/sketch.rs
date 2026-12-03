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

use crate::model::{Constraint, ConstraintKind, Problem, VariableId};
use crate::sketch_arc_incidence::{
    ArcPointBranchPredicate, ArcPointIncidenceExprs, arc_point_incidence_exprs,
};
use crate::sketch_arc_length::{
    LineArcLengthExprs, LineArcSweepLengthExprs, line_arc_length_exprs, line_arc_sweep_length_exprs,
};
use crate::sketch_arc_tangent::{
    ArcArcTangentExprs, ArcCubicSecondOrderContactExprs, ArcCubicTangentExprs, ArcLineTangentExprs,
    arc_arc_tangent_exprs, arc_cubic_second_order_contact_exprs, arc_cubic_tangent_exprs,
    arc_line_tangent_exprs,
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

/// Retained 2D circular-arc carrier.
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

/// Retained 2D cubic Bezier carrier.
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

/// Retained 3D cubic Bezier carrier.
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
    /// The outgoing line tangent is counterclockwise from the radius vector,
    /// certified by `radius x tangent >= 0`.
    CounterClockwise,
    /// The outgoing line tangent is clockwise from the radius vector,
    /// certified by `radius x tangent <= 0`.
    Clockwise,
}

/// Radius-vector branch for retained 2D arc-arc tangency.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchArcTangencyBranch {
    /// The selected radius vectors point in the same direction, certified by
    /// `r_a . r_b >= 0`.
    SameRadiusDirection,
    /// The selected radius vectors point in opposite directions, certified by
    /// `r_a . r_b <= 0`.
    OppositeRadiusDirection,
}

/// Explicit retained branch for circle/circle tangency.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchCircleTangencyBranch {
    /// The circles touch externally, certified by
    /// `|center_b-center_a|^2 == (r_a+r_b)^2`.
    External,
    /// One circle touches the other internally, certified by
    /// `|center_b-center_a|^2 == (r_a-r_b)^2`.
    Internal,
}

/// Explicit retained branch for circular arc-length constraints.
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

    /// Return true when branch replay requires `(start-center) x (end-center) >= 0`.
    pub const fn requires_positive_cross(self) -> bool {
        matches!(self, Self::CounterClockwiseMinor | Self::ClockwiseMajor)
    }
}

/// Explicit retained branch for point-on-circular-arc incidence.
///
/// A point on the parent circle can lie on either the minor sweep or the
/// complementary major sweep. Major sweeps are unions of two half-plane
/// regions, so the major variants carry an additional half-branch. This keeps
/// the exact replay package conjunctive and report-bearing, following the exact-geometric-computation model, instead of hiding an
/// angle-wrap disjunction in a floating proposal.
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

    /// Ordered radius-cross tests and their signs. A minor sweep needs both half-planes.
    /// A major selection checks its specified half, including the zero boundary.
    pub(crate) fn point_cross_signs(self) -> Vec<(ArcPointBranchPredicate, i8)> {
        match self {
            Self::CounterClockwiseMinor => vec![
                (ArcPointBranchPredicate::StartToPoint, 1),
                (ArcPointBranchPredicate::PointToEnd, 1),
            ],
            Self::ClockwiseMinor => vec![
                (ArcPointBranchPredicate::StartToPoint, -1),
                (ArcPointBranchPredicate::PointToEnd, -1),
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
    /// Project the spatial point relative to the workplane origin and subtract the retained planar
    /// circle center. Lowering checks the unit frame and equates the squared length of that offset
    /// to the squared circle radius.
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
    /// Interpreting this as ordinary tangency requires a nonzero projected direction and a positive
    /// radius. The equation also vanishes for a collapsed projected line.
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
    /// contact, the radii must be positive and the centers distinct. Coincident equal circles also
    /// satisfy the internal polynomial.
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
    /// its specified half. Equality at a sector boundary is admitted.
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
    /// Set the determinant of the point offset and line direction to zero. This tests incidence on
    /// the supporting line when its endpoints are distinct. The row imposes no segment bounds and
    /// vanishes for every point when the endpoints coincide.
    PointOnLine2 {
        /// 2D point entity.
        point: SketchEntityHandle,
        /// 2D line segment entity used as the support line.
        line: SketchEntityHandle,
    },
    /// In a unit workplane, set the determinant of the projected point offset and projected line
    /// direction to zero. Interpreting this as supporting-line incidence requires distinct
    /// projected endpoints. Distinct spatial endpoints alone can project to the same point.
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
    /// angle uses a symbolic inverse cosine.
    EqualLineArcLength2 {
        /// Line whose length is compared.
        line: SketchEntityHandle,
        /// Circular arc whose minor endpoint sweep length is compared.
        arc: SketchEntityHandle,
    },
    /// Compare a planar segment length with the chosen circular sweep. In addition to endpoint
    /// incidence, replay checks the signed endpoint determinant for the requested direction. A
    /// major sweep uses `2π − θ` and a minor sweep uses the principal unsigned angle `θ`. The
    /// determinant test includes zero at parallel and antiparallel endpoint radii.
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
    /// supporting line to be positive. The compared length may be zero in the metric equation.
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
    /// positivity of each supporting direction's squared length at the candidate.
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
    /// 2D line parallelism constraint.
    ///
    /// Lowering emits the exact 2D direction cross product. The retained
    /// source relation stays visible for failed-constraint diagnostics, while
    /// ordinary exact replay remains the trust boundary; see the exact-geometric-computation model.
    ParallelLines2 {
        /// First line entity.
        a: SketchEntityHandle,
        /// Second line entity.
        b: SketchEntityHandle,
    },
    /// 2D line perpendicularity constraint.
    ///
    /// Lowering emits the exact 2D direction dot product. Degenerate line
    /// carriers are represented by explicit entity-domain/degen preflight
    /// reports rather than hidden normalization tolerances.
    PerpendicularLines2 {
        /// First line entity.
        a: SketchEntityHandle,
        /// Second line entity.
        b: SketchEntityHandle,
    },
    /// 2D line same-orientation relation.
    ///
    /// Lowering emits exact, unnormalized direction predicates: cross product
    /// equality for parallel support and dot product nonnegativity for common
    /// orientation. This mirrors the exact predicate style advocated by the exact-geometric-computation model, while leaving degenerate
    /// line carriers to explicit entity-domain preflight reports.
    SameDirectionLines2 {
        /// First line entity.
        a: SketchEntityHandle,
        /// Second line entity.
        b: SketchEntityHandle,
    },
    /// 2D same-direction G1 tangent-carrier relation.
    ///
    /// Lowering emits exact, unnormalized tangent predicates: cross-product
    /// equality for common tangent support and dot-product nonnegativity for
    /// the same-direction branch. Tangent construction and smoothing may be
    /// proposal behavior, but accepted candidates must pass exact replay in
    /// the style of the exact-geometric-computation model.
    TangentSameDirectionLines2 {
        /// Candidate tangent-carrier line entity.
        candidate: SketchEntityHandle,
        /// Target tangent-carrier line entity.
        target: SketchEntityHandle,
    },
    /// 2D circular-arc endpoint tangent to a line endpoint.
    ///
    /// This is the first retained `ARC_LINE_TANGENT` package. The caller
    /// explicitly selects the arc endpoint, line endpoint, and orientation
    /// branch. Lowering emits endpoint incidence, an arc endpoint-on-radius
    /// row, radius/tangent perpendicularity, and a signed orientation
    /// inequality without normalizing the radius or tangent. Degenerate arc
    /// and line objects remain explicit entity-domain obligations, following
    /// the exact-geometric-computation model, and the retained
    /// endpoint/orientation vocabulary follows the geometric-constraint-solver model.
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
    /// 2D circular-arc endpoint tangent to a projected 3D line endpoint.
    ///
    /// This is the retained workplane counterpart of
    /// [`SketchConstraintKind::ArcLineTangent2`]. The selected 3D line
    /// endpoint is projected into the retained workplane and constrained to
    /// the selected 2D arc endpoint; the projected outgoing line tangent is
    /// then checked with exact radius-perpendicularity and a signed
    /// orientation branch. Lowering also emits the workplane unit-quaternion
    /// guard because the projected endpoint and tangent are metric evidence
    /// only for a certified frame. Accordingly, the endpoint/orientation vocabulary follows
    /// the geometric-constraint-solver model, and the frame
    /// uses the unit-quaternion construction.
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
    /// 2D circular-arc endpoint tangent to a projected 3D cubic Bezier.
    ///
    /// Lowering proves the workplane unit-quaternion guard, projects the 3D
    /// cubic control net relative to the retained workplane origin, evaluates
    /// the projected cubic point and derivative exactly in Bernstein form, and
    /// replays the selected arc endpoint-on-radius, projected
    /// cubic/endpoint incidence, radius/derivative perpendicularity, and
    /// signed tangent-orientation rows. No projected derivative, radius
    /// vector, workplane axis, or angle is normalized. This follows the exact-geometric-computation model by retaining the
    /// workplane, arc endpoint, cubic carrier, parameter, and branch as proof
    /// objects. The workplane frame follows the unit-quaternion construction, and the Bernstein derivative follows the Bernstein/de Casteljau construction,
    /// the Bernstein/de Casteljau construction.
    ProjectedArcCubicCurveTangent3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// Circular arc entity in workplane coordinates.
        arc: SketchEntityHandle,
        /// Endpoint of the arc where tangency is enforced.
        arc_endpoint: SketchArcEndpoint,
        /// Retained 3D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Curve parameter used for projected point and derivative evaluation.
        parameter: SketchParameterHandle,
        /// Signed orientation branch for the projected outgoing cubic tangent.
        orientation: SketchTangentOrientation,
    },
    /// 2D circular-arc endpoint second-order contact with a projected 3D cubic.
    ///
    /// This is the workplane-projected counterpart of
    /// [`SketchConstraintKind::ArcCubicSecondOrderContact2`]. Lowering proves
    /// the retained unit-quaternion frame, projects the native 3D cubic
    /// control net into the workplane, evaluates `B(t)`, `B'(t)`, and
    /// `B''(t)` exactly in Bernstein form, and replays endpoint radius,
    /// projected endpoint incidence, radius/derivative perpendicularity,
    /// signed tangent orientation, and the differentiated circle-incidence
    /// row `B'(t).B'(t) + (B(t)-C).B''(t) == 0`. No projected vector, speed,
    /// radius, or curvature is normalized. The exact replay boundary follows
    /// the exact-geometric-computation model; the workplane frame
    /// follows the unit-quaternion construction;
    /// and the Bezier derivative control nets follow the Bernstein/de Casteljau construction.
    ProjectedArcCubicCurveSecondOrderContact3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// Circular arc entity in workplane coordinates.
        arc: SketchEntityHandle,
        /// Endpoint of the arc where contact is enforced.
        arc_endpoint: SketchArcEndpoint,
        /// Retained 3D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Curve parameter used for projected point/derivative evaluation.
        parameter: SketchParameterHandle,
        /// Signed orientation branch for the projected outgoing cubic tangent.
        orientation: SketchTangentOrientation,
    },
    /// 2D circular-arc endpoint tangent to another circular-arc endpoint.
    ///
    /// Lowering emits selected endpoint-on-radius rows for both arcs, endpoint
    /// coordinate coincidence, radius-vector collinearity, and an explicit
    /// same/opposite radius-vector branch. This covers retained arc-arc
    /// tangency without deriving contact topology from primitive floats.
    /// Degenerate arcs and ambiguous zero-radius branches remain explicit
    /// entity-domain obligations, and the endpoint-aware branch vocabulary follows
    /// the geometric-constraint-solver model.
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
    /// 2D circular-arc endpoint tangent to a cubic Bezier at a retained parameter.
    ///
    /// Lowering evaluates the cubic point and derivative exactly in Bernstein
    /// form, then emits selected arc endpoint-on-radius, cubic/endpoint
    /// incidence, radius/cubic-derivative perpendicularity, and a signed
    /// orientation branch. No radius, speed, or curvature is normalized.
    /// Degenerate arcs, stationary cubic parameters, and segment-domain policy
    /// remain explicit report-bearing obligations, following the exact-geometric-computation model. The derivative control net follows
    /// the Bernstein/de Casteljau construction.
    ArcCubicTangent2 {
        /// Circular arc entity.
        arc: SketchEntityHandle,
        /// Endpoint of the arc where tangency is enforced.
        arc_endpoint: SketchArcEndpoint,
        /// Retained 2D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Curve parameter used for point and derivative evaluation.
        parameter: SketchParameterHandle,
        /// Signed orientation branch for the outgoing cubic tangent.
        orientation: SketchTangentOrientation,
    },
    /// 2D circular-arc endpoint second-order contact with a cubic Bezier.
    ///
    /// Lowering extends [`SketchConstraintKind::ArcCubicTangent2`] with the
    /// exact circle-contact second derivative row
    /// `B'(t).B'(t) + (B(t)-C).B''(t) == 0`. This is a curvature-sensitive
    /// retained proof package, not a sampled osculating-circle heuristic. It
    /// avoids division by speed, radius, or curvature; stationary cubic
    /// parameters and degenerate arcs stay explicit domain obligations,
    /// following the exact-geometric-computation model. The cubic
    /// derivative control nets follow the Bernstein/de Casteljau model.
    ArcCubicSecondOrderContact2 {
        /// Circular arc entity.
        arc: SketchEntityHandle,
        /// Endpoint of the arc where contact is enforced.
        arc_endpoint: SketchArcEndpoint,
        /// Retained 2D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Curve parameter used for point and derivative evaluation.
        parameter: SketchParameterHandle,
        /// Signed orientation branch for the outgoing cubic tangent.
        orientation: SketchTangentOrientation,
    },
    /// 2D cubic-Bezier tangent to a selected line endpoint at a retained parameter.
    ///
    /// Lowering evaluates the retained cubic point and derivative exactly in
    /// Bernstein form, constrains the selected line endpoint to the curve
    /// point, emits `B'(t) x line_tangent == 0`, and emits
    /// `B'(t) . line_tangent >= 0` for the same-direction tangent branch.
    /// No derivative or line vector is normalized. Degenerate tangents and the
    /// usual segment domain for `t` remain explicit preflight/domain
    /// obligations, following the exact-geometric-computation model. The derivative control-net formula is the standard
    /// de Casteljau/Bernstein construction; see the Bernstein/de Casteljau construction.
    CubicLineTangent2 {
        /// Retained 2D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Curve parameter used for point and derivative evaluation.
        parameter: SketchParameterHandle,
        /// Line segment entity whose selected endpoint lies on the cubic.
        line: SketchEntityHandle,
        /// Endpoint of the line used for incidence and outgoing tangent.
        line_endpoint: SketchLineEndpoint,
    },
    /// Projected 3D line endpoint tangent to a retained 2D cubic Bezier.
    ///
    /// Lowering proves the workplane unit-quaternion guard, projects the
    /// selected 3D line endpoint and outgoing 3D line tangent into exact
    /// workplane `U/V` coordinates, evaluates the retained cubic point and
    /// derivative exactly in Bernstein form, then emits endpoint incidence,
    /// tangent-support, and same-direction branch rows. No projected tangent,
    /// cubic derivative, or workplane axis is normalized. This keeps the
    /// source frame, curve, parameter, endpoint, and branch as retained proof
    /// objects in the sense of the exact-geometric-computation model. The workplane frame follows the unit-quaternion construction, the Bernstein derivative follows the Bernstein/de Casteljau construction,
    /// the Bernstein/de Casteljau construction, and the retained
    /// line/curve tangency vocabulary follows the geometric-constraint literature, "Geometric
    /// Constraint Solver".
    ProjectedCubicLineTangent3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// Retained 2D cubic Bezier entity in workplane coordinates.
        cubic: SketchEntityHandle,
        /// Curve parameter used for point and derivative evaluation.
        parameter: SketchParameterHandle,
        /// 3D line segment whose selected endpoint projects onto the cubic.
        line: SketchEntityHandle,
        /// Endpoint of the 3D line used for incidence and outgoing tangent.
        line_endpoint: SketchLineEndpoint,
    },
    /// Projected 3D line endpoint tangent to a retained 3D cubic Bezier.
    ///
    /// Lowering proves the workplane unit-quaternion guard, projects the
    /// selected 3D line endpoint and outgoing line tangent, projects the 3D
    /// cubic control net relative to the same workplane origin, evaluates the
    /// projected cubic point and derivative exactly in Bernstein form, then
    /// replays endpoint incidence, tangent support, and same-direction branch
    /// rows. Projection is linear, so differentiating the projected control
    /// net is the same exact polynomial proof as projecting the 3D derivative;
    /// no vector is normalized. This does so by retaining the frame, curve, parameter, line
    /// endpoint, and branch as proof objects. The workplane frame follows
    /// the unit-quaternion construction, and the
    /// Bernstein derivative follows the Bernstein/de Casteljau construction.
    ProjectedCubicCurveLineTangent3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// Retained 3D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Curve parameter used for point and derivative evaluation.
        parameter: SketchParameterHandle,
        /// 3D line segment whose selected endpoint projects onto the cubic.
        line: SketchEntityHandle,
        /// Endpoint of the 3D line used for incidence and outgoing tangent.
        line_endpoint: SketchLineEndpoint,
    },
    /// Projected G1 tangency between two retained 3D cubic Bezier carriers.
    ///
    /// Lowering proves the workplane unit-quaternion guard, projects both 3D
    /// cubic control nets relative to the same workplane origin, evaluates
    /// both projected cubic points and derivatives exactly in Bernstein form,
    /// then replays point incidence, derivative support, and same-direction
    /// branch rows. Projection is linear, so the derivative of each projected
    /// control net is the exact projected derivative; no derivative vector,
    /// workplane axis, or angle is normalized. This keeps the frame, two
    /// curves, two retained parameters, and the orientation branch as proof
    /// objects in the exact-geometric-computation model. The
    /// quaternion frame follows the unit-quaternion construction, and the Bernstein derivative follows the Bernstein/de Casteljau construction.
    ProjectedCubicCurveCubicCurveTangent3 {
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
    /// Projected parametric C2 continuity between two retained 3D cubic Beziers.
    ///
    /// Lowering proves the workplane unit-quaternion guard, projects both 3D
    /// cubic control nets relative to the same retained workplane origin, and
    /// evaluates point, first derivative, and second derivative exactly in
    /// Bernstein form at the retained parameters. It then emits coordinate
    /// equality rows for `B_a(t_a) = B_b(t_b)`,
    /// `B_a'(t_a) = B_b'(t_b)`, and `B_a''(t_a) = B_b''(t_b)` in projected
    /// `U/V` coordinates. This is intentionally parametric C2, not geometric
    /// G2 curvature continuity, and it performs no speed, curvature, or frame
    /// normalization through primitive floats. The retained proof-object model
    /// follows the exact-geometric-computation model; the
    /// quaternion workplane frame follows the unit-quaternion construction; and the Bernstein derivative control nets
    /// follow the Bernstein/de Casteljau construction.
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
    /// Projected geometric G2 continuity between retained 3D cubic Beziers.
    ///
    /// Lowering proves the workplane unit-quaternion guard, projects both 3D
    /// cubic control nets into exact workplane `U/V` coordinates, and evaluates
    /// point, first derivative, and second derivative in Bernstein form at the
    /// retained parameters. It emits point coincidence, same-direction tangent
    /// branch rows, and the denominator-cleared signed-curvature equality
    /// `cross(Ba',Ba'')^2 * |Bb'|^6 - cross(Bb',Bb'')^2 * |Ba'|^6 == 0`,
    /// plus `cross(Ba',Ba'') * cross(Bb',Bb'') >= 0` for the same signed
    /// curvature branch. This is geometric G2, not parametric C2; no speed,
    /// curvature, or frame vector is normalized. The retained proof-object
    /// model follows the exact-geometric-computation model; the
    /// quaternion frame follows the unit-quaternion construction; and the Bernstein derivative control nets follow
    /// the Bernstein/de Casteljau construction.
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
    /// 2D cubic-Bezier tangent to another cubic Bezier at retained parameters.
    ///
    /// Lowering evaluates both retained cubic points and derivatives exactly
    /// in Bernstein form, emits coordinate coincidence for the two curve
    /// points, and certifies a same-direction derivative branch with
    /// `B_a'(t_a) x B_b'(t_b) == 0` and
    /// `B_a'(t_a) . B_b'(t_b) >= 0`. This is a retained differential
    /// constraint, not a sampled curve heuristic. Degenerate derivative and
    /// segment-domain assumptions stay in explicit preflight/domain reports,
    /// while the
    /// derivative formula follows the Bernstein/de Casteljau model.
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
    /// Geometric G2 curvature continuity between two retained 2D cubic Beziers.
    ///
    /// Lowering evaluates both cubic points, first derivatives, and second
    /// derivatives exactly in Bernstein form. It emits point coincidence,
    /// same-direction tangent branch rows, and a polynomial signed-curvature
    /// equality:
    /// `cross(Ba',Ba'')^2 * |Bb'|^6 - cross(Bb',Bb'')^2 * |Ba'|^6 == 0`,
    /// plus `cross(Ba',Ba'') * cross(Bb',Bb'') >= 0` for the same signed
    /// curvature branch. This is geometric G2, not parametric C2; no speed or
    /// curvature value is normalized through primitive floats. Degenerate
    /// derivative assumptions stay explicit, while the derivative control nets follow
    /// the Bernstein/de Casteljau construction.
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
    /// Parametric C2 continuity between two retained 2D cubic Beziers.
    ///
    /// Lowering evaluates both cubic points, first derivatives, and second
    /// derivatives exactly in Bernstein form, then emits coordinate equality
    /// rows for `B_a(t_a) = B_b(t_b)`, `B_a'(t_a) = B_b'(t_b)`, and
    /// `B_a''(t_a) = B_b''(t_b)`. This is intentionally parametric C2, not a
    /// sampled or normalized geometric-curvature test. Segment-domain and
    /// degeneracy assumptions remain explicit obligations, following the exact-geometric-computation model, while the derivative
    /// control nets follow the Bernstein/de Casteljau construction.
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
    /// Unsigned equal-angle relation between two 2D line pairs.
    ///
    /// Lowering compares squared cosines, which certifies ordinary equal
    /// unsigned angles without evaluating `acos` or any primitive-float angle.
    /// Oriented-angle branch choices remain future explicit predicate packages.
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
    /// Oriented equality between two 2D line-pair angles.
    ///
    /// Lowering compares the exact angle vectors `(dot, cross)` for the two
    /// line pairs. A polynomial collinearity row proves equal tangent of the
    /// angles, while a dot-product inequality selects the same oriented branch
    /// rather than the supplemental branch. This is the `ANGLE` proof package
    /// used when branch direction matters: the exact-geometric-computation model motivates keeping the exact rows separate from
    /// any `atan2` proposal value, and the geometric-constraint-solver model motivates retaining angle relations semantically.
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
    /// Oriented equality between two 3D line-pair angles projected to a workplane.
    ///
    /// Lowering first emits a unit-quaternion guard for the retained
    /// workplane, then projects all four 3D line directions into the exact
    /// `U/V` frame and reuses the oriented angle-vector package
    /// `(dot, cross)`. This is a 3D/workplane variant of
    /// [`SketchConstraintKind::EqualOrientedAngleLines2`]: no projected
    /// coordinates are rounded, no line directions are normalized, and no
    /// `atan2` value is trusted as evidence. Degenerate 3D lines and zero
    /// projected directions remain explicit domain/preflight obligations,
    /// following the exact-geometric-computation model, with the
    /// workplane frame polynomial from the unit-quaternion construction.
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
    /// Parallelism between two 3D line segments after workplane projection.
    ///
    /// Lowering emits the retained workplane unit-quaternion guard and the
    /// exact projected direction cross product `a_u*b_v - a_v*b_u == 0`.
    /// This is the 3D/workplane counterpart of
    /// [`SketchConstraintKind::ParallelLines2`]. It follows the exact-geometric-computation model by replaying the predicate in
    /// exact polynomial form rather than trusting rounded projected
    /// coordinates; the frame polynomial is the unit-quaternion
    /// rotation matrix from the unit-quaternion construction.
    ProjectedParallelLines3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First 3D line segment.
        a: SketchEntityHandle,
        /// Second 3D line segment.
        b: SketchEntityHandle,
    },
    /// Perpendicularity between two 3D line segments after workplane projection.
    ///
    /// Lowering emits the retained workplane unit-quaternion guard and the
    /// exact projected direction dot product `a_u*b_u + a_v*b_v == 0`. This
    /// keeps perpendicularity as an exact 3D/workplane predicate, not an angle
    /// measured through primitive floats. The proof boundary follows the exact-geometric-computation model; the retained workplane
    /// frame follows the unit-quaternion construction.
    ProjectedPerpendicularLines3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// First 3D line segment.
        a: SketchEntityHandle,
        /// Second 3D line segment.
        b: SketchEntityHandle,
    },
    /// Same-direction relation between two 3D line segments after workplane projection.
    ///
    /// Lowering emits the retained workplane unit-quaternion guard, the exact
    /// projected direction cross product `a_u*b_v - a_v*b_u == 0`, and the
    /// same-orientation branch predicate `a_u*b_u + a_v*b_v >= 0`. This is
    /// the 3D/workplane counterpart of
    /// [`SketchConstraintKind::SameDirectionLines2`]. The branch predicate is
    /// retained exact evidence, not a normalized floating-angle comparison,
    /// following the exact-geometric-computation model, with
    /// the unit-quaternion frame.
    ProjectedSameDirectionLines3 {
        /// Workplane entity that supplies origin and normal/quaternion.
        workplane: SketchEntityHandle,
        /// Candidate 3D line segment.
        a: SketchEntityHandle,
        /// Target 3D line segment.
        b: SketchEntityHandle,
    },
    /// 2D point-at-midpoint relation.
    ///
    /// Lowering emits exact linear coordinate equations without averaging in
    /// floating point: `2*point - a - b == 0` per axis. The retained midpoint
    /// object keeps SolveSpace-style provenance visible while ordinary exact
    /// residual replay remains the proof boundary, following the exact-geometric-computation model.
    AtMidpoint2 {
        /// Point constrained to the midpoint.
        point: SketchEntityHandle,
        /// First endpoint entity.
        a: SketchEntityHandle,
        /// Second endpoint entity.
        b: SketchEntityHandle,
    },
    /// 2D points symmetric across the horizontal line `y = axis_y`.
    ///
    /// Lowering emits `a.x - b.x == 0` and `a.y + b.y - 2*axis_y == 0`.
    /// Retaining the axis value exactly keeps SolveSpace-style horizontal
    /// symmetry explicit while candidate acceptance follows the exact-geometric-computation model, through exact replay.
    SymmetricHorizontal2 {
        /// First point entity.
        a: SketchEntityHandle,
        /// Second point entity.
        b: SketchEntityHandle,
        /// Exact horizontal mirror-axis coordinate.
        axis_y: Real,
    },
    /// 2D points symmetric across the vertical line `x = axis_x`.
    ///
    /// Lowering emits `a.y - b.y == 0` and `a.x + b.x - 2*axis_x == 0`.
    /// The mirror axis is retained as exact data rather than a hidden UI
    /// tolerance or floating construction.
    SymmetricVertical2 {
        /// First point entity.
        a: SketchEntityHandle,
        /// Second point entity.
        b: SketchEntityHandle,
        /// Exact vertical mirror-axis coordinate.
        axis_x: Real,
    },
    /// 2D points symmetric across a retained 2D line.
    ///
    /// Lowering emits two exact polynomial rows: the midpoint of `a` and `b`
    /// lies on the mirror line, and the segment from `a` to `b` is
    /// perpendicular to that line. The rows use the unnormalized line
    /// direction, so degenerate-axis handling remains an explicit
    /// entity-domain obligation. This does so by retaining the construction object while using
    /// exact predicates as the certification boundary.
    SymmetricLine2 {
        /// First point entity.
        a: SketchEntityHandle,
        /// Second point entity.
        b: SketchEntityHandle,
        /// 2D line segment used as the mirror axis.
        axis: SketchEntityHandle,
    },
    /// 3D points symmetric across a projected 3D line in a retained workplane.
    ///
    /// Lowering projects the two points and the mirror-axis line direction
    /// into the workplane `U/V` frame, then replays the same exact package as
    /// [`SketchConstraintKind::SymmetricLine2`]: the doubled midpoint lies on
    /// the projected axis, and the point offset is perpendicular to the
    /// projected axis. The rows do not normalize the axis direction or
    /// construct a rounded reflected point. Degenerate 3D axes and zero
    /// projected directions remain explicit entity-domain obligations,
    /// following the exact-geometric-computation model, with the
    /// workplane frame polynomial from the unit-quaternion construction.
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
    /// 3D points symmetric across a retained workplane.
    ///
    /// Lowering emits a unit-quaternion guard for the workplane frame, a
    /// midpoint-on-plane row, and three normal-offset cross-product rows.
    /// This is the 3D analogue of retained line symmetry: no reflected point
    /// is rounded into existence, no normal is normalized by primitive floats,
    /// and exact replay certifies the relation. The construction/proof split
    /// follows the exact-geometric-computation model, and the
    /// retained workplane normal uses the unit-quaternion frame.
    SymmetricWorkplane3 {
        /// First 3D point entity.
        a: SketchEntityHandle,
        /// Second 3D point entity.
        b: SketchEntityHandle,
        /// Workplane used as the mirror plane.
        workplane: SketchEntityHandle,
    },
    /// Point-on-circle incidence using squared radius residual.
    PointOnCircle {
        /// Point entity.
        point: SketchEntityHandle,
        /// Circle entity.
        circle: SketchEntityHandle,
    },
    /// Point-on-circular-arc incidence with retained sweep branch.
    ///
    /// Lowering proves both arc endpoints on the retained radius circle, the
    /// point on that same radius circle, the selected sweep orientation, and
    /// the selected point-sector branch. Major arcs carry an explicit
    /// half-branch through [`SketchArcPointSweep`] so exact replay remains a
    /// conjunction of reportable predicates. This follows the exact-geometric-computation model: arc membership is retained branch
    /// evidence, not a rounded angle or tolerance check.
    PointOnArc2 {
        /// Point entity.
        point: SketchEntityHandle,
        /// Circular arc entity.
        arc: SketchEntityHandle,
        /// Explicit arc and point-sector branch.
        sweep: SketchArcPointSweep,
    },
    /// 2D point-on-cubic-Bezier incidence at a retained parameter.
    ///
    /// Lowering emits the two exact Bernstein-coordinate equations
    /// `point.axis - B_axis(t) == 0`, where `B(t)` is the retained cubic
    /// Bezier control net. The parameter is retained as ordinary sketch data;
    /// callers should attach a [`SketchParameterDomain::Bounded`] obligation
    /// when they need the usual segment domain `0 <= t <= 1`. This keeps the
    /// proof package aligned with the exact-geometric-computation model: the curve object and parameter are preserved, while exact
    /// residual replay, not sampled floating geometry, accepts candidates.
    /// The Bernstein form follows de Casteljau's Bezier construction as
    /// presented in the Bernstein/de Casteljau construction.
    PointOnCubic2 {
        /// Point constrained to the curve.
        point: SketchEntityHandle,
        /// Retained 2D cubic Bezier entity.
        cubic: SketchEntityHandle,
        /// Curve parameter used by the incidence equations.
        parameter: SketchParameterHandle,
    },
    /// 3D/workplane point-on-cubic-Bezier incidence at a retained parameter.
    ///
    /// Lowering first proves the workplane unit-quaternion guard, projects the
    /// retained 3D point relative to the workplane origin into exact `U/V`
    /// coordinates, then replays the ordinary Bernstein-coordinate equations
    /// `point_uv.axis - B_axis(t) == 0` against a retained 2D cubic Bezier.
    /// The parameter is retained as source data; segment-domain policy remains
    /// an explicit [`SketchParameterDomain::Bounded`] or range obligation.
    /// This follows the exact-geometric-computation model: the
    /// projection frame, curve, and parameter are preserved, while exact
    /// residual replay accepts candidates. The workplane frame follows
    /// the unit-quaternion construction, and the
    /// Bernstein/de Casteljau curve model follows the Bernstein/de Casteljau construction.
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
    /// 3D/workplane point-on-3D-cubic-Bezier incidence at a retained parameter.
    ///
    /// Lowering first proves the workplane unit-quaternion guard, projects the
    /// retained 3D point and all four retained 3D cubic control points relative
    /// to the workplane origin, evaluates the projected cubic in exact
    /// Bernstein form, then replays `point_uv.axis - B_uv.axis(t) == 0`.
    /// The curve remains a 3D source object; the workplane projection is part
    /// of the proof package rather than a lossy preprocessing step. This is
    /// the exact-object/replay boundary advocated by the exact-geometric-computation model. The frame uses the unit-quaternion construction's unit
    /// quaternion rotation matrix from the unit-quaternion construction, and the cubic evaluation follows the
    /// Bernstein/de Casteljau model in the Bernstein/de Casteljau construction.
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
    /// Scalar parameter range constraint.
    ParameterRange {
        /// Parameter constrained by the range.
        parameter: SketchParameterHandle,
        /// Optional exact lower bound.
        lower: Option<Real>,
        /// Optional exact upper bound.
        upper: Option<Real>,
    },
    /// Nondecreasing relation between two scalar parameters.
    ///
    /// Lowering emits `upper - lower >= 0` as an exact inequality row. This is
    /// the generic monotonicity primitive for sketch parameters; domain-specific
    /// clearance or manufacturing interpretations should retain their own
    /// source objects and feed this only as a scalar proof obligation.
    ParameterOrdering {
        /// Parameter that must not exceed `upper`.
        lower: SketchParameterHandle,
        /// Parameter that must be greater than or equal to `lower`.
        upper: SketchParameterHandle,
    },
    /// Minimum exact separation between two ordered scalar parameters.
    ///
    /// Lowering emits `upper - lower - margin >= 0` after proving `margin` is
    /// nonnegative. This is the generic sketch-level design-rule-margin
    /// primitive; domain crates should still own fabrication-specific rule
    /// names, units, and geometry.
    ParameterMargin {
        /// Lower-side parameter.
        lower: SketchParameterHandle,
        /// Upper-side parameter.
        upper: SketchParameterHandle,
        /// Required exact nonnegative margin.
        margin: Real,
    },
    /// Soft objective that keeps a parameter near a target value.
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
    /// Whether this row contributes equations, not just diagnostics.
    pub reference: bool,
    /// Whether this row is an active proof obligation.
    pub active: bool,
    /// High-level constraint payload.
    pub kind: SketchConstraintKind,
    /// Editor/API round-trip metadata.
    pub metadata: SketchRoundTripMetadata,
}

/// Residual proof strategy selected while lowering a semantic constraint.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchResidualStrategy {
    /// Linear coordinate equality.
    CoordinateEquality,
    /// Squared Euclidean distance polynomial.
    SquaredDistance,
    /// Squared Euclidean distance inequality for bounded-distance constraints.
    BoundedSquaredDistance,
    /// Squared projected-distance inequality for bounded projected-distance constraints.
    BoundedSquaredProjectedDistance,
    /// Unit-quaternion guard for retained workplane projection rows.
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
    /// Squared projected point-on-circle incidence.
    ProjectedSquaredIncidence,
    /// Exact projected 3D line/circle tangency package.
    ProjectedLineCircleTangency,
    /// Exact retained 2D circle/circle tangency package.
    CircleCircleTangency,
    /// Exact projected point-on-arc incidence and branch package.
    ProjectedPointArcIncidence,
    /// Exact point-on-line collinearity proof row.
    PointLineIncidence,
    /// Exact workplane-projected point-on-line collinearity proof package.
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
    /// Incidence represented as a squared-distance polynomial.
    SquaredIncidence,
    /// Exact point-on-arc incidence and branch package.
    PointArcIncidence,
    /// Exact cubic-Bezier coordinate incidence in Bernstein form.
    CubicBezierIncidence,
    /// Exact workplane-projected cubic-Bezier coordinate incidence package.
    ProjectedCubicBezierIncidence,
    /// Exact workplane-projected 3D cubic-Bezier coordinate incidence package.
    ProjectedCubicCurveIncidence,
    /// Scalar parameter bound.
    ParameterRange,
    /// Scalar nondecreasing parameter relation.
    ParameterOrdering,
    /// Scalar ordered relation with an exact nonnegative margin.
    ParameterMargin,
    /// 2D direction cross-product equality.
    DirectionCrossProduct,
    /// 2D direction dot-product equality.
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
    /// Squared-cosine equality for unsigned 2D line angles.
    SquaredCosineAngleEquality,
    /// Exact angle-vector package for oriented 2D line-pair angles.
    OrientedAngleEquality,
    /// Exact workplane-projected oriented angle package for 3D line-pair angles.
    ProjectedOrientedAngleEquality,
    /// Exact projected 3D direction cross-product equality.
    ProjectedDirectionCrossProduct,
    /// Exact projected 3D direction dot-product equality.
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
    /// The source constraint is diagnostic/reference-only and emitted no row.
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

/// Provenance for one residual row produced from a high-level sketch
/// constraint.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchGeneratedRow {
    /// Source sketch constraint.
    pub constraint: SketchConstraintHandle,
    /// Residual index in the lowered [`Problem`], when generated.
    pub residual_index: Option<usize>,
    /// Source name assigned to the residual row.
    pub name: String,
    /// Selected proof strategy.
    pub strategy: Option<SketchResidualStrategy>,
    /// Generation status.
    pub status: SketchGeneratedRowStatus,
}

/// Residual form retained for one high-level sketch relation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchResidualFormKind {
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
    /// Exact symbolic squared `line - radius * acos(cos(endpoint angle))` proof row.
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
    /// Squared-cosine equality for an unsigned angle proof row.
    SquaredCosineAnglePolynomial,
    /// `acos(cos(first)) - acos(cos(second))`, retained for proposal/UI parity.
    TrueAngleProposal,
    /// Exact angle-vector collinearity proof row for oriented angle equality.
    OrientedAngleVectorCollinearityPolynomial,
    /// Exact same-branch predicate for oriented angle equality.
    OrientedAngleSameBranchPredicate,
    /// Exact workplane-projected angle-vector collinearity proof row.
    ProjectedOrientedAngleVectorCollinearityPolynomial,
    /// Exact same-branch predicate for workplane-projected oriented angle equality.
    ProjectedOrientedAngleSameBranchPredicate,
    /// Exact projected direction cross-product proof row.
    ProjectedDirectionCrossProductPolynomial,
    /// Exact projected direction dot-product proof row.
    ProjectedDirectionDotProductPolynomial,
    /// Exact projected same-orientation branch predicate.
    ProjectedDirectionSameOrientationPredicate,
    /// Exact cross-product equality for a G1 tangent support proof row.
    TangentCrossProductPredicate,
    /// Exact dot-product inequality for a same-direction tangent proof row.
    TangentDotProductPredicate,
    /// Exact selected arc endpoint-on-radius proof row for arc-line tangency.
    ArcLineTangentEndpointRadiusPolynomial,
    /// Exact selected endpoint coordinate-incidence proof row for arc-line tangency.
    ArcLineTangentEndpointIncidencePolynomial,
    /// Exact radius/tangent perpendicularity proof row for arc-line tangency.
    ArcLineTangentRadiusPerpendicularPolynomial,
    /// Exact signed orientation predicate for arc-line tangency.
    ArcLineTangentOrientationPredicate,
    /// Exact selected arc endpoint-on-radius row for projected arc-line tangency.
    ProjectedArcLineTangentEndpointRadiusPolynomial,
    /// Exact projected endpoint incidence row for projected arc-line tangency.
    ProjectedArcLineTangentEndpointIncidencePolynomial,
    /// Exact projected radius/tangent perpendicularity row for projected arc-line tangency.
    ProjectedArcLineTangentRadiusPerpendicularPolynomial,
    /// Exact signed projected orientation predicate for projected arc-line tangency.
    ProjectedArcLineTangentOrientationPredicate,
    /// Exact selected endpoint-on-radius row for projected 3D cubic/arc tangency.
    ProjectedArcCubicCurveTangentEndpointRadiusPolynomial,
    /// Exact projected cubic point/arc endpoint incidence row.
    ProjectedArcCubicCurveTangentEndpointIncidencePolynomial,
    /// Exact projected radius/cubic derivative perpendicularity row.
    ProjectedArcCubicCurveTangentRadiusPerpendicularPolynomial,
    /// Exact signed projected orientation predicate for projected cubic/arc tangency.
    ProjectedArcCubicCurveTangentOrientationPredicate,
    /// Exact selected endpoint-on-radius row for projected 3D cubic/arc second-order contact.
    ProjectedArcCubicCurveSecondOrderEndpointRadiusPolynomial,
    /// Exact projected cubic point/arc endpoint incidence row for second-order contact.
    ProjectedArcCubicCurveSecondOrderEndpointIncidencePolynomial,
    /// Exact projected radius/cubic derivative perpendicularity row for second-order contact.
    ProjectedArcCubicCurveSecondOrderRadiusPerpendicularPolynomial,
    /// Exact signed projected orientation predicate for projected second-order contact.
    ProjectedArcCubicCurveSecondOrderOrientationPredicate,
    /// Exact projected differentiated circle-incidence row for second-order contact.
    ProjectedArcCubicCurveSecondOrderContactPolynomial,
    /// Exact selected endpoint-on-radius proof row for arc-arc tangency.
    ArcArcTangentEndpointRadiusPolynomial,
    /// Exact selected endpoint coordinate-incidence proof row for arc-arc tangency.
    ArcArcTangentEndpointIncidencePolynomial,
    /// Exact radius-vector collinearity proof row for arc-arc tangency.
    ArcArcTangentRadiusCrossProductPredicate,
    /// Exact same/opposite radius branch predicate for arc-arc tangency.
    ArcArcTangentRadiusBranchPredicate,
    /// Exact selected arc endpoint-on-radius proof row for arc-cubic tangency.
    ArcCubicTangentEndpointRadiusPolynomial,
    /// Exact cubic point/arc endpoint coordinate-incidence proof row.
    ArcCubicTangentEndpointIncidencePolynomial,
    /// Exact radius/cubic-derivative perpendicularity proof row.
    ArcCubicTangentRadiusPerpendicularPolynomial,
    /// Exact signed orientation predicate for arc-cubic tangency.
    ArcCubicTangentOrientationPredicate,
    /// Exact selected arc endpoint-on-radius proof row for arc-cubic second-order contact.
    ArcCubicSecondOrderEndpointRadiusPolynomial,
    /// Exact cubic point/arc endpoint coordinate-incidence proof row for arc-cubic second-order contact.
    ArcCubicSecondOrderEndpointIncidencePolynomial,
    /// Exact radius/cubic-derivative perpendicularity proof row for arc-cubic second-order contact.
    ArcCubicSecondOrderRadiusPerpendicularPolynomial,
    /// Exact signed orientation predicate for arc-cubic second-order contact.
    ArcCubicSecondOrderOrientationPredicate,
    /// Exact differentiated circle-incidence proof row for arc-cubic second-order contact.
    ArcCubicSecondOrderContactPolynomial,
    /// Exact selected endpoint coordinate-incidence proof row for cubic-line tangency.
    CubicLineTangentEndpointIncidencePolynomial,
    /// Exact cubic derivative/line tangent cross-product proof row.
    CubicLineTangentCrossProductPredicate,
    /// Exact cubic derivative/line tangent dot-product branch predicate.
    CubicLineTangentDotProductPredicate,
    /// Exact projected endpoint coordinate-incidence row for cubic-line tangency.
    ProjectedCubicLineTangentEndpointIncidencePolynomial,
    /// Exact projected cubic derivative/line tangent cross-product proof row.
    ProjectedCubicLineTangentCrossProductPredicate,
    /// Exact projected cubic derivative/line tangent dot-product branch predicate.
    ProjectedCubicLineTangentDotProductPredicate,
    /// Exact projected 3D cubic endpoint incidence row for cubic-line tangency.
    ProjectedCubicCurveLineTangentEndpointIncidencePolynomial,
    /// Exact projected 3D cubic derivative/line tangent cross-product proof row.
    ProjectedCubicCurveLineTangentCrossProductPredicate,
    /// Exact projected 3D cubic derivative/line tangent dot-product branch predicate.
    ProjectedCubicCurveLineTangentDotProductPredicate,
    /// Exact projected 3D cubic/cubic point incidence proof row.
    ProjectedCubicCurveCubicCurveTangentPointIncidencePolynomial,
    /// Exact projected 3D cubic/cubic derivative cross-product proof row.
    ProjectedCubicCurveCubicCurveTangentCrossProductPredicate,
    /// Exact projected 3D cubic/cubic derivative dot-product branch predicate.
    ProjectedCubicCurveCubicCurveTangentDotProductPredicate,
    /// Exact projected 3D cubic/cubic C2 point coordinate equality proof row.
    ProjectedCubicCurveCubicCurveC2PointPolynomial,
    /// Exact projected 3D cubic/cubic C2 first-derivative equality proof row.
    ProjectedCubicCurveCubicCurveC2FirstDerivativePolynomial,
    /// Exact projected 3D cubic/cubic C2 second-derivative equality proof row.
    ProjectedCubicCurveCubicCurveC2SecondDerivativePolynomial,
    /// Exact projected 3D cubic/cubic G2 point incidence proof row.
    ProjectedCubicCurveCubicCurveG2PointIncidencePolynomial,
    /// Exact projected 3D cubic/cubic G2 tangent cross-product proof row.
    ProjectedCubicCurveCubicCurveG2TangentCrossProductPredicate,
    /// Exact projected 3D cubic/cubic G2 tangent dot-product branch predicate.
    ProjectedCubicCurveCubicCurveG2TangentDotProductPredicate,
    /// Exact projected 3D cubic/cubic G2 signed-curvature magnitude proof row.
    ProjectedCubicCurveCubicCurveG2CurvatureMagnitudePolynomial,
    /// Exact projected 3D cubic/cubic G2 signed-curvature branch predicate.
    ProjectedCubicCurveCubicCurveG2CurvatureSignPredicate,
    /// Exact cubic/cubic point coordinate-incidence proof row.
    CubicCubicTangentPointIncidencePolynomial,
    /// Exact cubic/cubic derivative cross-product proof row.
    CubicCubicTangentCrossProductPredicate,
    /// Exact cubic/cubic derivative dot-product branch predicate.
    CubicCubicTangentDotProductPredicate,
    /// Exact cubic/cubic G2 point coordinate-incidence proof row.
    CubicCubicG2PointIncidencePolynomial,
    /// Exact cubic/cubic G2 derivative cross-product proof row.
    CubicCubicG2TangentCrossProductPredicate,
    /// Exact cubic/cubic G2 derivative dot-product branch predicate.
    CubicCubicG2TangentDotProductPredicate,
    /// Exact cubic/cubic G2 signed-curvature magnitude proof row.
    CubicCubicG2CurvatureMagnitudePolynomial,
    /// Exact cubic/cubic G2 signed-curvature branch predicate.
    CubicCubicG2CurvatureSignPredicate,
    /// Exact cubic/cubic C2 point coordinate equality proof row.
    CubicCubicC2PointPolynomial,
    /// Exact cubic/cubic C2 first-derivative coordinate equality proof row.
    CubicCubicC2FirstDerivativePolynomial,
    /// Exact cubic/cubic C2 second-derivative coordinate equality proof row.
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
}

/// Proof role for a retained residual form.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchResidualFormRole {
    /// Exact replay may use this form as a proof obligation.
    ExactProof,
    /// The form is retained for proposal or UI compatibility only.
    ProposalOnly,
}

/// One retained residual form for a high-level sketch constraint.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchResidualForm {
    /// Residual form kind.
    pub kind: SketchResidualFormKind,
    /// Trust role of this form.
    pub role: SketchResidualFormRole,
    /// Lowering strategy when this form is accepted as a proof row.
    pub strategy: Option<SketchResidualStrategy>,
    /// Symbolic residual expression.
    pub residual: Expr,
}

/// Status for retained residual-form extraction.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SketchResidualFormsStatus {
    /// Forms were produced successfully.
    Generated,
    /// No constraint exists for the requested handle.
    MissingConstraint(
        /// Requested handle with no entry in the sketch constraint table.
        SketchConstraintHandle,
    ),
    /// The constraint is reference-only and intentionally has no proof row.
    ReferenceOnly,
    /// This constraint family has no retained multi-form package yet.
    UnsupportedConstraint,
    /// Entity or parameter validation failed while building forms.
    InvalidInputs,
}

/// Report containing retained residual forms for one source constraint.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchResidualFormsReport {
    /// Requested constraint handle.
    pub constraint: SketchConstraintHandle,
    /// Extraction status.
    pub status: SketchResidualFormsStatus,
    /// Retained residual forms.
    pub forms: Vec<SketchResidualForm>,
    /// Validation diagnostics, when form construction could not proceed.
    pub diagnostics: Vec<SketchGeneratedRow>,
}

/// Result of lowering a semantic sketch into generic residual rows.
#[derive(Clone, Debug)]
pub struct SketchLoweringReport {
    /// Lowered generic residual problem.
    pub problem: Problem,
    /// One status row per generated or attempted residual.
    pub rows: Vec<SketchGeneratedRow>,
}

impl SketchLoweringReport {
    /// Whether every reported row has a residual in the generic problem. A reference-only row
    /// makes this false. An empty report satisfies the check vacuously.
    pub fn all_generated(&self) -> bool {
        self.rows
            .iter()
            .all(|row| row.status == SketchGeneratedRowStatus::Generated)
    }
}

/// CAD/sketch-facing semantic layer above [`Problem`].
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
    /// Create an empty sketch problem.
    pub fn new() -> Self {
        Self::default()
    }

    /// Return retained parameters.
    pub fn parameters(&self) -> &[SketchParameter] {
        &self.parameters
    }

    /// Return retained entities.
    pub fn entities(&self) -> &[SketchEntity] {
        &self.entities
    }

    /// Return retained high-level constraints.
    pub fn constraints(&self) -> &[SketchConstraint] {
        &self.constraints
    }

    /// Add a scalar sketch parameter.
    pub fn add_parameter(&mut self, name: impl Into<String>, value: Real) -> SketchParameterHandle {
        self.add_parameter_in_group(name, value, None)
    }

    /// Add a scalar sketch parameter with optional group ownership.
    pub fn add_parameter_in_group(
        &mut self,
        name: impl Into<String>,
        value: Real,
        group: Option<SketchGroupHandle>,
    ) -> SketchParameterHandle {
        let handle = SketchParameterHandle(self.parameters.len() as u32);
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
    /// Returns `false` for stale handles. The domain is stored at the sketch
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
    /// value.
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
    /// Returns `false` when the handle is stale. Metadata is deliberately kept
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

    /// Add a retained 2D point and its coordinate parameters.
    pub fn add_point2d(&mut self, name: impl Into<String>, x: Real, y: Real) -> SketchEntityHandle {
        let name = name.into();
        let x = self.add_parameter(format!("{name}.x"), x);
        let y = self.add_parameter(format!("{name}.y"), y);
        self.add_entity(name, SketchEntityKind::Point2D(SketchPoint2 { x, y }))
    }

    /// Add a retained 3D point and its coordinate parameters.
    pub fn add_point3d(
        &mut self,
        name: impl Into<String>,
        x: Real,
        y: Real,
        z: Real,
    ) -> SketchEntityHandle {
        let name = name.into();
        let x = self.add_parameter(format!("{name}.x"), x);
        let y = self.add_parameter(format!("{name}.y"), y);
        let z = self.add_parameter(format!("{name}.z"), z);
        self.add_entity(name, SketchEntityKind::Point3D(SketchPoint3 { x, y, z }))
    }

    /// Add a retained scalar distance entity.
    pub fn add_distance(&mut self, name: impl Into<String>, value: Real) -> SketchEntityHandle {
        let name = name.into();
        let value = self.add_parameter(format!("{name}.value"), value);
        self.add_entity(name, SketchEntityKind::Distance(SketchDistance { value }))
    }

    /// Add a retained 2D normal/direction and its component parameters.
    pub fn add_normal2d(
        &mut self,
        name: impl Into<String>,
        x: Real,
        y: Real,
    ) -> SketchEntityHandle {
        let name = name.into();
        let x = self.add_parameter(format!("{name}.x"), x);
        let y = self.add_parameter(format!("{name}.y"), y);
        self.add_entity(name, SketchEntityKind::Normal2D(SketchNormal2 { x, y }))
    }

    /// Add a retained 3D normal/quaternion and its component parameters.
    ///
    /// The values are retained exactly as caller data. Unit-normal,
    /// right-handed-frame, or quaternion normalization checks should be added
    /// as explicit residuals/certificates by callers instead of hidden epsilon
    /// tests.
    pub fn add_normal3d(
        &mut self,
        name: impl Into<String>,
        w: Real,
        x: Real,
        y: Real,
        z: Real,
    ) -> SketchEntityHandle {
        let name = name.into();
        let w = self.add_parameter(format!("{name}.w"), w);
        let x = self.add_parameter(format!("{name}.x"), x);
        let y = self.add_parameter(format!("{name}.y"), y);
        let z = self.add_parameter(format!("{name}.z"), z);
        self.add_entity(
            name,
            SketchEntityKind::Normal3D(SketchNormal3 { w, x, y, z }),
        )
    }

    /// Add a retained 2D line segment between two point entities.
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

    /// Add a retained 3D line segment between two 3D point entities.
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

    /// Add a retained 2D cubic Bezier carrier.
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

    /// Add a retained 3D cubic Bezier carrier.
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

    /// Add a retained 2D circle with a point center and distance radius.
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

    /// Add a retained 2D circular arc.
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

    /// Add a retained workplane from an origin point and normal entity.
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

    /// Add a raw retained entity payload.
    pub fn add_entity(
        &mut self,
        name: impl Into<String>,
        kind: SketchEntityKind,
    ) -> SketchEntityHandle {
        let handle = SketchEntityHandle(self.entities.len() as u32);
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
    /// Returns `false` for stale handles. The obligation is stored at the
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
    /// Returns `false` when the handle is stale. Construction/reference roles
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

    /// Add a point coincidence constraint.
    pub fn add_points_coincident(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        incidence::points_coincident(self, name, a, b).handle
    }

    /// Add a point-to-point distance constraint.
    ///
    /// The lowered residual uses `|a-b|^2 - d^2`, following the common CAD
    /// solver practice of keeping distance constraints polynomial when the
    /// sign of the distance parameter is separately modeled. Exact replay then
    /// certifies the polynomial residual instead of trusting a square-root
    /// approximation; see the exact-decision discipline for the construction/proof split.
    pub fn add_point_point_distance(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        distance: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::point_point_distance(self, name, a, b, distance).handle
    }

    /// Add a bounded point-to-point distance constraint.
    ///
    /// Lowering emits `|a-b|^2 - lower^2 >= 0` and/or
    /// `|a-b|^2 - upper^2 <= 0` after exact bound validation. The validation is
    /// report-bearing because squaring an invalid negative bound would hide a
    /// modeling error.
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

    /// Add a bounded workplane-projected distance relation between two 3D points.
    ///
    /// Lowering validates exact nonnegative/ordered bounds before emitting the
    /// workplane unit guard and projected squared-distance inequalities.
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

    /// Add a workplane-projected point-to-point distance constraint.
    ///
    /// The retained relation lowers to an exact unit-workplane guard and a
    /// squared projected-distance row. Candidate replay therefore proves the
    /// projection algebra instead of relying on lossy workplane coordinates.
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

    /// Add projected point-pair distance to circle/arc radius equality.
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

    /// Add equality between two retained workplane-projected point distances.
    ///
    /// Lowering emits the unit-workplane guard and a single exact polynomial
    /// row comparing the two squared projected point-pair distances.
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

    /// Add a workplane-projected equal-length constraint for two 3D lines.
    ///
    /// The retained relation lowers to a unit-workplane guard and the exact
    /// squared projected line-length equality polynomial.
    pub fn add_projected_equal_length_lines3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_equal_length_lines3(self, name, workplane, a, b).handle
    }

    /// Add a workplane-projected line-length to circle/arc radius equality.
    pub fn add_projected_line_radius_equality3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        line: SketchEntityHandle,
        curve: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_line_radius_equality3(self, name, workplane, line, curve).handle
    }

    /// Add a bounded workplane-projected length constraint for one 3D line.
    ///
    /// The retained relation lowers to a unit-workplane guard and exact
    /// squared projected line-length inequalities after bound validation.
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

    /// Add a retained 2D line equal-length relation.
    ///
    /// The proof row compares squared lengths exactly, so candidate replay does
    /// not depend on a lossy square-root length computation.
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
    /// The proof package keeps the arc's endpoint-on-radius equations
    /// polynomial and the non-polynomial `radius * acos(cos(theta))` row
    /// explicit.
    pub fn add_equal_line_arc_length2(
        &mut self,
        name: impl Into<String>,
        line: SketchEntityHandle,
        arc: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::equal_line_arc_length2(self, name, line, arc).handle
    }

    /// Add a retained relation equating a 2D line length to an explicit
    /// circular arc sweep length.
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
    /// explicit circular arc sweep length.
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

    /// Add a retained 2D equal-radius relation for circles or circular arcs.
    pub fn add_equal_radius2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::equal_radius2(self, name, a, b).handle
    }

    /// Add a retained 2D concentricity relation for circles or circular arcs.
    pub fn add_concentric2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::concentric2(self, name, a, b).handle
    }

    /// Add a retained projected 3D point-to-circle/arc center relation.
    pub fn add_projected_point_concentric3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        curve: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        distance::projected_point_concentric3(self, name, workplane, point, curve).handle
    }

    /// Add a horizontal 2D line constraint.
    pub fn add_horizontal(
        &mut self,
        name: impl Into<String>,
        line: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::horizontal(self, name, line).handle
    }

    /// Add a vertical 2D line constraint.
    pub fn add_vertical(
        &mut self,
        name: impl Into<String>,
        line: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::vertical(self, name, line).handle
    }

    /// Add a retained 2D line parallelism constraint.
    ///
    /// Lowering emits `dir(a) x dir(b) == 0` as an exact polynomial row.
    pub fn add_parallel_lines2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::parallel_lines2(self, name, a, b).handle
    }

    /// Add a retained 2D line perpendicularity constraint.
    ///
    /// Lowering emits `dir(a) . dir(b) == 0` without normalizing either vector.
    pub fn add_perpendicular_lines2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::perpendicular_lines2(self, name, a, b).handle
    }

    /// Add a retained 2D line same-orientation constraint.
    ///
    /// Lowering emits exact cross-product and dot-product rows without
    /// direction normalization. Degenerate line detection stays in explicit
    /// sketch-domain preflight rather than a hidden epsilon.
    pub fn add_same_direction_lines2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::same_direction_lines2(self, name, a, b).handle
    }

    /// Add a retained 2D same-direction tangent-carrier relation.
    ///
    /// Lowering emits a G1 tangent package: exact cross-product equality and
    /// exact dot-product nonnegativity, with degenerate tangent carriers left
    /// to explicit entity-domain preflight.
    pub fn add_tangent_same_direction_lines2(
        &mut self,
        name: impl Into<String>,
        candidate: SketchEntityHandle,
        target: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        tangency::tangent_same_direction_lines2(self, name, candidate, target).handle
    }

    /// Add a retained 2D arc-line tangent relation with explicit endpoint and
    /// orientation flags.
    ///
    /// The selected line endpoint is constrained to the selected arc endpoint,
    /// the arc endpoint is checked against the retained radius, and the
    /// outgoing line tangent is certified perpendicular to the radius with the
    /// requested signed branch.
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

    /// Add a retained 3D/workplane arc-line tangent relation.
    ///
    /// The selected 3D line endpoint projects to the selected arc endpoint,
    /// and the projected outgoing line tangent replays the exact
    /// radius-perpendicularity and signed orientation branch.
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

    /// Add a retained 3D/workplane arc/cubic tangent relation.
    ///
    /// The projected 3D cubic point must coincide with the selected arc
    /// endpoint, and the projected cubic derivative replays exact
    /// radius-perpendicularity plus the signed tangent branch.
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

    /// Add retained projected second-order contact between a 2D arc endpoint
    /// and a native 3D cubic Bezier.
    ///
    /// The 3D cubic control net is projected into the retained workplane
    /// before replaying tangent contact and the exact differentiated
    /// circle-incidence row for the projected second derivative.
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

    /// Add a retained 2D arc/arc tangent relation with explicit endpoint and
    /// same/opposite radius-vector branch flags.
    ///
    /// The selected endpoints are constrained to coincide, both endpoints are
    /// checked against retained radii, and exact radius-vector predicates
    /// certify the chosen tangency branch.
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

    /// Add a retained 2D arc/cubic tangent relation with explicit endpoint,
    /// parameter, and orientation flags.
    ///
    /// The selected arc endpoint is constrained to the exact cubic point at
    /// `parameter`, while the retained radius vector is constrained
    /// perpendicular to the exact cubic derivative with the requested signed
    /// branch.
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

    /// Add retained second-order contact between a 2D arc endpoint and cubic.
    ///
    /// The proof package includes arc/cubic tangency plus the exact
    /// differentiated circle-incidence row for `B''(t)`.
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

    /// Add a retained 2D cubic-Bezier/line tangent relation.
    ///
    /// The selected line endpoint is constrained to the exact cubic point at
    /// `parameter`, and the outgoing line direction is constrained to the same
    /// direction as the exact cubic derivative. Segment-domain and
    /// nondegenerate-tangent assumptions are explicit sketch obligations, not
    /// hidden normalizations.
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

    /// Add a retained 2D cubic-Bezier/cubic-Bezier tangent relation.
    ///
    /// The two exact cubic points are constrained to coincide and their exact
    /// derivatives are constrained to the same tangent branch. Segment-domain
    /// and nonzero-derivative assumptions remain explicit obligations.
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

    /// Add retained geometric G2 curvature continuity between two cubics.
    ///
    /// The proof package keeps point/tangent replay and adds exact
    /// signed-curvature equality after clearing speed denominators.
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

    /// Add a retained parametric C2 continuity relation between two cubics.
    ///
    /// The proof package equates exact point, first derivative, and second
    /// derivative coordinates. This keeps parameterization explicit instead of
    /// smuggling geometric curvature normalization into lowering.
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

    /// Add a retained unsigned 2D equal-angle relation between two line pairs.
    ///
    /// The lowered proof row compares squared cosines exactly, preserving the
    /// source angle relation for diagnostics while avoiding trig in replay.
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

    /// Add a retained oriented 2D equal-angle relation between two line pairs.
    ///
    /// The lowered proof package compares the exact `(dot, cross)` angle
    /// vectors and adds a same-branch inequality. It therefore distinguishes
    /// equal unsigned angles from reversed oriented angles without using
    /// `atan2` during proof replay.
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

    /// Add a workplane-projected retained oriented angle equality for 3D lines.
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

    /// Add retained parallelism between two 3D lines projected into a workplane.
    ///
    /// Lowering emits the workplane unit guard and exact projected direction
    /// cross-product row.
    pub fn add_projected_parallel_lines3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::projected_parallel_lines3(self, name, workplane, a, b).handle
    }

    /// Add retained perpendicularity between two 3D lines projected into a workplane.
    ///
    /// Lowering emits the workplane unit guard and exact projected direction
    /// dot-product row.
    pub fn add_projected_perpendicular_lines3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::projected_perpendicular_lines3(self, name, workplane, a, b).handle
    }

    /// Add retained same-direction between two 3D lines projected into a workplane.
    ///
    /// Lowering emits the workplane unit guard, exact projected cross-product
    /// support row, and exact projected dot-product branch inequality.
    pub fn add_projected_same_direction_lines3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        orientation::projected_same_direction_lines3(self, name, workplane, a, b).handle
    }

    /// Add a retained 2D point-at-midpoint relation.
    ///
    /// Lowering emits one exact linear equality per coordinate. This mirrors
    /// SolveSpace's midpoint relation at the semantic layer while keeping
    /// candidate acceptance in the exactness boundary-style exact residual replay.
    pub fn add_at_midpoint2(
        &mut self,
        name: impl Into<String>,
        point: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        symmetry::at_midpoint2(self, name, point, a, b).handle
    }

    /// Add a retained 2D horizontal-axis point symmetry relation.
    pub fn add_symmetric_horizontal2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        axis_y: Real,
    ) -> SketchConstraintHandle {
        symmetry::symmetric_horizontal2(self, name, a, b, axis_y).handle
    }

    /// Add a retained 2D vertical-axis point symmetry relation.
    pub fn add_symmetric_vertical2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        axis_x: Real,
    ) -> SketchConstraintHandle {
        symmetry::symmetric_vertical2(self, name, a, b, axis_x).handle
    }

    /// Add a retained 2D line-axis point symmetry relation.
    ///
    /// Lowering emits exact rows for midpoint-on-axis and perpendicularity to
    /// the mirror-axis direction, avoiding normalized vectors or rounded
    /// reflected coordinates.
    pub fn add_symmetric_line2(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        axis: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        symmetry::symmetric_line2(self, name, a, b, axis).handle
    }

    /// Add a retained 3D/workplane line-axis point symmetry relation.
    ///
    /// Lowering emits a certified workplane frame guard plus exact projected
    /// rows for midpoint-on-axis and perpendicularity to the projected mirror
    /// axis, avoiding normalized vectors or rounded reflected coordinates.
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

    /// Add a retained 3D workplane point-symmetry relation.
    ///
    /// Lowering emits exact rows for a certified unit workplane frame, the
    /// mirrored midpoint lying on the workplane, and the point offset being
    /// parallel to the workplane normal. This covers the SolveSpace-style
    /// plane-symmetry relation without constructing a reflected point through
    /// lossy coordinates.
    pub fn add_symmetric_workplane3(
        &mut self,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        workplane: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        symmetry::symmetric_workplane3(self, name, a, b, workplane).handle
    }

    /// Add a point-on-circle incidence constraint.
    pub fn add_point_on_circle(
        &mut self,
        name: impl Into<String>,
        point: SketchEntityHandle,
        circle: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        incidence::point_on_circle(self, name, point, circle).handle
    }

    /// Add a retained 2D point-on-circular-arc incidence constraint.
    pub fn add_point_on_arc2(
        &mut self,
        name: impl Into<String>,
        point: SketchEntityHandle,
        arc: SketchEntityHandle,
        sweep: SketchArcPointSweep,
    ) -> SketchConstraintHandle {
        incidence::point_on_arc2(self, name, point, arc, sweep).handle
    }

    /// Add a retained projected 3D point-on-2D-circle incidence constraint.
    pub fn add_projected_point_on_circle3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        circle: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        incidence::projected_point_on_circle3(self, name, workplane, point, circle).handle
    }

    /// Add a retained projected 3D line/circle tangent relation.
    ///
    /// Lowering emits the workplane unit guard and an exact denominator-
    /// cleared line/circle tangency row in projected `U/V` coordinates.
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
    /// The explicit branch selects external `(r_a+r_b)` or internal
    /// `(r_a-r_b)` center-distance replay without square roots.
    pub fn add_circle_circle_tangent2(
        &mut self,
        name: impl Into<String>,
        first: SketchEntityHandle,
        second: SketchEntityHandle,
        branch: SketchCircleTangencyBranch,
    ) -> SketchConstraintHandle {
        tangency::circle_circle_tangent2(self, name, first, second, branch).handle
    }

    /// Add a retained projected 3D point-on-2D-circular-arc incidence constraint.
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

    /// Add a retained 2D point-on-line incidence constraint.
    pub fn add_point_on_line2(
        &mut self,
        name: impl Into<String>,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        incidence::point_on_line2(self, name, point, line).handle
    }

    /// Add a retained projected 3D point-on-line incidence constraint.
    pub fn add_projected_point_on_line3(
        &mut self,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
    ) -> SketchConstraintHandle {
        incidence::projected_point_on_line3(self, name, workplane, point, line).handle
    }

    /// Add a point-on-cubic-Bezier incidence constraint at a retained parameter.
    ///
    /// This emits exact Bernstein-coordinate proof rows. The curve parameter
    /// is not implicitly clamped; use [`Self::add_parameter_domain`] or
    /// [`Self::add_parameter_range`] to make the segment interval explicit.
    pub fn add_point_on_cubic2(
        &mut self,
        name: impl Into<String>,
        point: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
    ) -> SketchConstraintHandle {
        incidence::point_on_cubic2(self, name, point, cubic, parameter).handle
    }

    /// Add a retained projected 3D point-on-cubic-Bezier incidence constraint.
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

    /// Add projected 3D point-on-3D-cubic incidence at a retained parameter.
    ///
    /// The point and cubic control net are projected into the workplane before
    /// exact Bernstein-coordinate replay. Segment-domain policy for the
    /// parameter remains explicit.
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

    /// Add projected 3D line/cubic tangency at a retained cubic parameter.
    ///
    /// The selected 3D line endpoint and outgoing tangent are projected into
    /// the workplane and replayed against the exact 2D cubic point and
    /// derivative. The same-direction tangent branch is explicit.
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

    /// Add projected 3D line/3D-cubic tangency at a retained cubic parameter.
    ///
    /// The selected 3D line endpoint, line tangent, and cubic control net are
    /// projected into the workplane before exact Bernstein point/derivative
    /// replay. The same-direction tangent branch is explicit.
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

    /// Add projected G1 tangency between retained 3D cubic Bezier carriers.
    ///
    /// Both cubic control nets are projected into the retained workplane, then
    /// exact Bernstein point/derivative replay emits point incidence,
    /// derivative collinearity, and same-direction branch rows.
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

    /// Add projected parametric C2 continuity between retained 3D cubics.
    ///
    /// Both 3D cubic control nets are projected into the retained workplane,
    /// then exact Bernstein replay emits projected point, velocity, and
    /// acceleration equality rows.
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

    /// Add projected geometric G2 continuity between retained 3D cubics.
    ///
    /// Both 3D cubic control nets are projected into the retained workplane,
    /// then exact Bernstein replay emits projected point, tangent branch, and
    /// denominator-cleared signed-curvature equality rows.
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

    /// Add a scalar parameter range constraint.
    pub fn add_parameter_range(
        &mut self,
        name: impl Into<String>,
        parameter: SketchParameterHandle,
        lower: Option<Real>,
        upper: Option<Real>,
    ) -> SketchConstraintHandle {
        ranges::parameter_range(self, name, parameter, lower, upper).handle
    }

    /// Add a nondecreasing scalar parameter relation.
    ///
    /// Lowering emits the exact inequality `upper - lower >= 0`, matching the exact
    /// construction/proof split: the retained relation records intent, while
    /// ordinary exact candidate certification decides whether a candidate
    /// satisfies it.
    pub fn add_parameter_ordering(
        &mut self,
        name: impl Into<String>,
        lower: SketchParameterHandle,
        upper: SketchParameterHandle,
    ) -> SketchConstraintHandle {
        ranges::parameter_ordering(self, name, lower, upper).handle
    }

    /// Add a minimum exact margin between two ordered scalar parameters.
    ///
    /// Lowering emits `upper - lower - margin >= 0` after certifying that the
    /// retained margin is nonnegative. Invalid or unresolved margins are
    /// reported as lowering rows instead of being folded into a misleading
    /// inequality.
    pub fn add_parameter_margin(
        &mut self,
        name: impl Into<String>,
        lower: SketchParameterHandle,
        upper: SketchParameterHandle,
        margin: Real,
    ) -> SketchConstraintHandle {
        ranges::parameter_margin(self, name, lower, upper, margin).handle
    }

    /// Add a soft stay-near objective for one parameter.
    pub fn add_stay_near_parameter(
        &mut self,
        name: impl Into<String>,
        parameter: SketchParameterHandle,
        target: Real,
        weight: Real,
    ) -> SketchConstraintHandle {
        objective::stay_near_parameter(self, name, parameter, target, weight).handle
    }

    /// Add a retained high-level sketch constraint.
    pub fn add_constraint(
        &mut self,
        name: impl Into<String>,
        kind: SketchConstraintKind,
        reference: bool,
        active: bool,
    ) -> SketchConstraintHandle {
        let handle = SketchConstraintHandle(self.constraints.len() as u32);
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

    /// Attach round-trip metadata to a retained high-level constraint.
    ///
    /// A [`SketchRoundTripRole::ReferenceDimension`] role also marks the
    /// constraint as reference-only so lowering records a diagnostic row rather
    /// than an equation. This keeps displayed dimensions round-trippable
    /// without smuggling UI annotations into the exactness boundary-style proof obligations.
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
    /// The returned [`SketchLoweringReport`] is deliberately report-bearing:
    /// failed handles and wrong entity families become explicit rows instead of
    /// panics or silently missing equations. This mirrors the exact-report
    /// discipline in the exact-decision discipline and leaves all candidate acceptance to ordinary
    /// `hypersolve` certification.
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
    /// This is the first multiple-form package requested by the SolveSpace
    /// coverage plan. For point-to-point distance it keeps both
    /// `|a-b|^2 - d^2`, which is the polynomial exact-replay form, and
    /// `sqrt(|a-b|^2) - d`, which is useful for proposal engines and UI
    /// parity. For workplane-projected point distance it keeps the unit-frame
    /// guard and squared projected-distance rows as exact proof forms, while a
    /// square-root projected-distance residual remains proposal-only. For
    /// point-line distance it keeps the exact squared polynomial
    /// proof form plus both oriented signed-distance proposal branches; the
    /// branch is data until an orientation-aware constraint or predicate
    /// package certifies it. For point-on-circle incidence it keeps squared
    /// radius equality as proof and the true radial residual only as a
    /// proposal/UI form. For equal unsigned line angles it similarly keeps
    /// a squared-cosine polynomial proof form and an `acos` proposal form.
    /// Tangency keeps exact cross/dot predicate forms because the orientation
    /// branch is itself proof data, not a proposal residual. The exact-decision discipline is the
    /// controlling rule here: proposal-compatible forms are retained as data,
    /// but only exact replay/certification turns a residual into evidence.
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

        match constraint.kind {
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
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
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
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![SketchResidualForm {
                        kind: SketchResidualFormKind::CircleCircleTangencyPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::CircleCircleTangency),
                        residual: parts.tangency,
                    }],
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
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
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
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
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
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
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
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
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
                    ],
                    diagnostics,
                }
            }
            SketchConstraintKind::PointOnCircle { point, circle } => {
                let mut diagnostics = Vec::new();
                let Some(point) = self.point_coordinates(point, constraint, &mut diagnostics)
                else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let Some(circle_entity) = self.entity(circle) else {
                    diagnostics.push(missing_entity_row(constraint, circle));
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let SketchEntityKind::Circle2(circle) = &circle_entity.kind else {
                    diagnostics.push(wrong_entity_row(constraint, circle_entity.handle, "circle"));
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                let (Some(center), Some(radius)) = (
                    self.point_coordinates(circle.center, constraint, &mut diagnostics),
                    self.distance_expr(circle.radius, constraint, &mut diagnostics),
                ) else {
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                };
                if point.len() != 2 || center.len() != 2 {
                    diagnostics.push(wrong_entity_row(
                        constraint,
                        point.handle,
                        "2D point compatible with circle",
                    ));
                    return SketchResidualFormsReport {
                        constraint: handle,
                        status: SketchResidualFormsStatus::InvalidInputs,
                        forms: Vec::new(),
                        diagnostics,
                    };
                }
                let radius_squared = radius.clone() * radius.clone();
                let point_center_squared = squared_distance(&point.exprs, &center.exprs);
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
                            residual: point_center_squared.sqrt() - radius,
                        },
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
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            SketchConstraintKind::PointOnLine2 { point, line } => {
                let mut diagnostics = Vec::new();
                let Some(incidence) =
                    self.point_line_incidence_expr(point, line, constraint, &mut diagnostics)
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
                    forms: vec![SketchResidualForm {
                        kind: SketchResidualFormKind::PointLineIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::PointLineIncidence),
                        residual: incidence,
                    }],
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
                let squared_cosine = squared_cosine_angle_residual(&a, &b, &c, &d);
                let first_angle = angle_cosine_expr(&a, &b).acos();
                let second_angle = angle_cosine_expr(&c, &d).acos();
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms: vec![
                        SketchResidualForm {
                            kind: SketchResidualFormKind::SquaredCosineAnglePolynomial,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(SketchResidualStrategy::SquaredCosineAngleEquality),
                            residual: squared_cosine,
                        },
                        SketchResidualForm {
                            kind: SketchResidualFormKind::TrueAngleProposal,
                            role: SketchResidualFormRole::ProposalOnly,
                            strategy: None,
                            residual: first_angle - second_angle,
                        },
                    ],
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
                            residual: parts.cross,
                        },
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
                            residual: parts.dot,
                        },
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
                            residual: parts.cross,
                        },
                        SketchResidualForm {
                            kind:
                                SketchResidualFormKind::ProjectedDirectionSameOrientationPredicate,
                            role: SketchResidualFormRole::ExactProof,
                            strategy: Some(
                                SketchResidualStrategy::ProjectedDirectionSameOrientation,
                            ),
                            residual: parts.dot,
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
                let mut forms = Vec::with_capacity(6);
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
                        residual: parts.arc_endpoint_radius,
                    },
                    SketchResidualForm {
                        kind:
                            SketchResidualFormKind::ArcCubicSecondOrderEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcCubicSecondOrderContact),
                        residual: parts.endpoint_incidence[0].clone(),
                    },
                    SketchResidualForm {
                        kind:
                            SketchResidualFormKind::ArcCubicSecondOrderEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcCubicSecondOrderContact),
                        residual: parts.endpoint_incidence[1].clone(),
                    },
                    SketchResidualForm {
                        kind:
                            SketchResidualFormKind::ArcCubicSecondOrderRadiusPerpendicularPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcCubicSecondOrderContact),
                        residual: parts.radius_perpendicular,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ArcCubicSecondOrderOrientationPredicate,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ArcCubicSecondOrderContact),
                        residual: parts.orientation,
                    },
                ];
                forms.push(SketchResidualForm {
                    kind: SketchResidualFormKind::ArcCubicSecondOrderContactPolynomial,
                    role: SketchResidualFormRole::ExactProof,
                    strategy: Some(SketchResidualStrategy::ArcCubicSecondOrderContact),
                    residual: parts.second_order_contact,
                });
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
                        residual: parts.contact.arc_endpoint_radius,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact),
                        residual: parts.contact.endpoint_incidence[0].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderEndpointIncidencePolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact),
                        residual: parts.contact.endpoint_incidence[1].clone(),
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderRadiusPerpendicularPolynomial,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact),
                        residual: parts.contact.radius_perpendicular,
                    },
                    SketchResidualForm {
                        kind: SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderOrientationPredicate,
                        role: SketchResidualFormRole::ExactProof,
                        strategy: Some(SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact),
                        residual: parts.contact.orientation,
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
                SketchResidualFormsReport {
                    constraint: handle,
                    status: SketchResidualFormsStatus::Generated,
                    forms,
                    diagnostics,
                }
            }
            _ => SketchResidualFormsReport {
                constraint: handle,
                status: SketchResidualFormsStatus::UnsupportedConstraint,
                forms: Vec::new(),
                diagnostics: Vec::new(),
            },
        }
    }

    /// Emit generic rows and provenance in source order for one sketch constraint. An explicit
    /// reference dimension contributes only its diagnostic row.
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
                // the exact-geometric-computation model treats
                // exact predicates as the correctness boundary. For distance
                // ranges that means validating the retained distance bounds
                // before lowering to polynomial squared-distance inequalities.
                if !validate_distance_bounds(constraint, lower.as_ref(), upper.as_ref(), rows) {
                    return;
                }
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
                let squared_distance = squared_distance(&a.exprs, &b.exprs);
                if let Some(lower) = lower {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} lower distance", constraint.name),
                        squared_distance.clone() - Expr::real(lower.clone() * lower.clone()),
                        SketchResidualStrategy::BoundedSquaredDistance,
                        ConstraintKind::GreaterOrEqual,
                        Real::one(),
                    );
                }
                if let Some(upper) = upper {
                    self.push_residual_with_kind(
                        problem,
                        rows,
                        constraint,
                        format!("{} upper distance", constraint.name),
                        squared_distance - Expr::real(upper.clone() * upper.clone()),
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
                // This is the exact workplane-projected counterpart of
                // bounded point distance. Validate the retained bounds before
                // squaring, then replay the workplane unit predicate and
                // projected squared-distance inequalities. This keeps the exact
                // exact predicate boundary explicit and avoids accepting a
                // negative or inverted range by accident.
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
                // This is the exact workplane-projected distance package.
                // the exact-geometric-computation model is the
                // reason the retained workplane emits its unit-frame guard as
                // a proof row instead of letting a proposal engine normalize
                // the quaternion with primitive floats. The `U/V` axes are the
                // polynomial unit-quaternion frame from the unit-quaternion construction.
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
                // Compare a retained projected point-pair distance directly
                // to a circle/arc radius. Keeping this separate from helper
                // line construction preserves the source relation in exact
                // replay and failed-row diagnostics.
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
                // This is the point-pair counterpart of projected line-length
                // equality. The workplane unit guard proves the retained
                // metric frame, and the two projected squared distances are
                // compared directly without constructing normalized projected
                // coordinates. This is the exact-decision discipline retained-object/exact-
                // replay boundary with the unit-quaternion construction quaternion frame.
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
                // Project a retained 3D point into a certified workplane
                // frame, then replay the ordinary circle-incidence polynomial
                // in workplane coordinates. The exact-decision discipline keeps the frame guard
                // and incidence row as separate proof obligations; the unit-quaternion construction's
                // quaternion frame supplies the exact U/V axes.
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
            }
            SketchConstraintKind::ProjectedPointConcentric3 {
                workplane,
                point,
                curve,
            } => {
                // This is a projected center-coincidence proof package: the
                // retained workplane supplies certified U/V coordinates, and
                // the retained circle/arc supplies the exact 2D center. The
                // relation stays separate from point-on-circle incidence and
                // radius equality so diagnostics preserve the source intent.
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
                // This is the retained workplane analogue of line/circle
                // tangency. The projected line is not normalized; instead the
                // circle-center distance equation is denominator-cleared as
                // `cross_uv^2 - r^2*|dir_uv|^2 == 0`. The exact-decision discipline keeps that
                // polynomial replay as the trust boundary, while the unit-quaternion construction's
                // quaternion frame supplies the retained U/V axes.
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
            }
            SketchConstraintKind::CircleCircleTangent2 {
                first,
                second,
                branch,
            } => {
                // Circle/circle tangency is branch-sensitive even without an
                // explicit endpoint. External and internal contact use
                // different squared radius sums/differences, so the retained
                // branch is replayed as a polynomial rather than inferred
                // from a floating center-distance classifier.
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
            }
            SketchConstraintKind::ProjectedPointOnArc3 {
                workplane,
                point,
                arc,
                sweep,
            } => {
                // A projected point-on-arc relation is more than circle
                // incidence: it also replays the retained endpoint/radius
                // facts and the selected sweep/point branch. This keeps
                // the exact-decision discipline exact branch boundary explicit, while
                // the unit-quaternion construction quaternion frame supplies exact U/V axes.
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
            }
            SketchConstraintKind::ProjectedPointOnLine3 {
                workplane,
                point,
                line,
            } => {
                // This is the workplane counterpart of point-on-line
                // incidence. Projection remains retained evidence: exact
                // replay first proves the unit frame, then evaluates the
                // unnormalized U/V cross product. This follows the exact-decision discipline
                // exact geometric computation boundary and the unit-quaternion construction
                // unit-quaternion frame.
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
                self.push_support_guard(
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
                self.push_support_guard(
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
                self.push_support_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero supporting line",
                    parts.distance_denominator,
                    SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance,
                );
            }
            SketchConstraintKind::ProjectedEqualLengthLines3 { workplane, a, b } => {
                // This is the retained 3D/workplane equal-length package. The
                // workplane unit guard is generated as proof because the U/V
                // projected metric is meaningful only for a certified frame.
                // The line directions themselves are never normalized; the exactness boundary
                // keeps the acceptance boundary at exact polynomial
                // replay, while the unit-quaternion construction gives the quaternion frame.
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
                // Compare a projected 3D line length directly to a retained
                // circle/arc radius. The radius carrier is replayed as source
                // geometry, while the workplane guard keeps the projected
                // metric explicit instead of relying on rounded U/V lengths.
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
                // This bounded line-length relation follows the exact-decision discipline
                // construction/decision split: exact length bounds are
                // validated before squaring, then the projected squared
                // length is replayed as lower/upper polynomial inequalities.
                // the unit-quaternion construction quaternion frame remains an explicit
                // proof row because the U/V metric is valid only for unit
                // workplanes.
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
                // This extends projected line length from equality to exact
                // ratios. The ratio signs are certified before the polynomial
                // row is squared, so invalid semantic inputs cannot pass by
                // symmetry of squares. The exact-decision discipline keeps the ratio-domain and
                // workplane-frame obligations explicit proof rows.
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
                // This is the projected counterpart of 2D length difference:
                // no projected square root is trusted. The equality row
                // proves the algebraic relation and the inequality selects
                // the intended longer-branch, as required by the exact EGC
                // separation of construction and certified decision.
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
                self.push_support_guard(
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
                self.push_support_guard(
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
                self.push_support_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero first supporting line",
                    parts.a_denominator,
                    SketchResidualStrategy::SquaredProjectedEqualPointLineDistances,
                );
                self.push_support_guard(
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
                self.push_support_guard(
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
                // Point-on-line incidence is a support-line collinearity row,
                // not a segment-membership claim. The unnormalized cross
                // product keeps degenerate-line assumptions visible to
                // separate entity-domain preflight, under the exact-decision discipline.
                let Some(incidence) = self.point_line_incidence_expr(point, line, constraint, rows)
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
            }
            SketchConstraintKind::EqualLengthPointLineDistance2 {
                length_line,
                point,
                distance_line,
            } => {
                let (Some(length_direction), Some((distance_numerator, distance_denominator))) = (
                    self.line2_direction(length_line, constraint, rows),
                    self.point_line_distance_squared_parts(point, distance_line, constraint, rows),
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    squared_norm2(&length_direction) * distance_denominator.clone()
                        - distance_numerator,
                    SketchResidualStrategy::SquaredLineLengthPointLineDistance,
                );
                self.push_support_guard(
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
                let (Some((a_numerator, a_denominator)), Some((b_numerator, b_denominator))) = (
                    self.point_line_distance_squared_parts(a_point, a_line, constraint, rows),
                    self.point_line_distance_squared_parts(b_point, b_line, constraint, rows),
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    a_numerator * b_denominator.clone() - b_numerator * a_denominator.clone(),
                    SketchResidualStrategy::SquaredEqualPointLineDistances,
                );
                self.push_support_guard(
                    problem,
                    rows,
                    constraint,
                    "nonzero first supporting line",
                    a_denominator,
                    SketchResidualStrategy::SquaredEqualPointLineDistances,
                );
                self.push_support_guard(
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
            }
            SketchConstraintKind::SameDirectionLines2 { a, b } => {
                // the exact-geometric-computation model keeps
                // the exact predicate package explicit. Same-direction support
                // is certified by cross == 0, while orientation is certified
                // by dot >= 0 without lossy normalization.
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
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::TangentSameDirectionLines2 { candidate, target } => {
                // This is the retained G1 tangent-carrier package. the exact-geometric-computation model puts trust in
                // exact predicates, so the tangent branch is certified by
                // cross == 0 and dot >= 0 without normalizing or dividing by
                // tangent length.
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
                    ConstraintKind::GreaterOrEqual,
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
                    ConstraintKind::GreaterOrEqual,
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
                    ConstraintKind::GreaterOrEqual,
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
                    ConstraintKind::GreaterOrEqual,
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
                    ConstraintKind::GreaterOrEqual,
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
                // This is the retained mixed arc/cubic differential package:
                // exact arc endpoint/radius validation plus exact Bernstein
                // point/derivative rows. No tangent vector is normalized, so
                // stationary parameters and degenerate arcs stay explicit
                // domain/preflight obligations.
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
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::ArcArcTangent2 {
                first,
                first_endpoint,
                second,
                second_endpoint,
                branch,
            } => {
                // Arc/arc tangency is a retained branch package. The same or
                // opposite radius-vector choice is replayed as an exact
                // inequality instead of being inferred from a floating circle
                // contact classifier.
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
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::ArcCubicSecondOrderContact2 {
                arc,
                arc_endpoint,
                cubic,
                parameter,
                orientation,
            } => {
                // Second-order arc/cubic contact differentiates the retained
                // circle incidence equation instead of computing curvature
                // through primitive-float normalization.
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
                    parts.arc_endpoint_radius,
                    SketchResidualStrategy::ArcCubicSecondOrderContact,
                );
                for (axis, residual) in parts.endpoint_incidence.into_iter().enumerate() {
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
                    parts.radius_perpendicular,
                    SketchResidualStrategy::ArcCubicSecondOrderContact,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} cubic tangent orientation", constraint.name),
                    parts.orientation,
                    SketchResidualStrategy::ArcCubicSecondOrderContact,
                    ConstraintKind::GreaterOrEqual,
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
            }
            SketchConstraintKind::CubicCubicTangent2 {
                first,
                first_parameter,
                second,
                second_parameter,
            } => {
                // This is the curve/curve differential package: exact
                // Bernstein point coincidence plus unnormalized derivative
                // cross/dot predicates. Degenerate derivative handling stays
                // a reportable domain/preflight concern.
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
                    ConstraintKind::GreaterOrEqual,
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
                    ConstraintKind::GreaterOrEqual,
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
                // Parametric C2 continuity is deliberately stricter than
                // geometric smoothness. It equates point, velocity, and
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
                    ConstraintKind::GreaterOrEqual,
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
                // This is the retained arc-line tangent package. The exact-decision discipline
                // is the reason endpoint incidence, endpoint-on-radius,
                // perpendicularity, and signed orientation are separate exact
                // rows rather than a normalized floating tangent test. The
                // endpoint/orientation flags mirror the public constraint
                // vocabulary discussed by the geometric-constraint vocabulary.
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
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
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
                // This is the workplane-projected counterpart of retained
                // arc-line tangency. The selected 3D endpoint and outgoing
                // line tangent are projected through the certified U/V frame,
                // then the same endpoint/radius/perpendicular/orientation
                // proof package is replayed without normalizing tangent or
                // radius vectors. The exact-decision discipline supplies that exact replay
                // boundary; the geometric-constraint vocabulary motivate the explicit
                // endpoint/branch data, and the unit-quaternion construction gives the frame.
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
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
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
                // Projected arc/cubic tangency uses the same retained
                // endpoint/radius/perpendicular/orientation rows as ordinary
                // arc/cubic tangency, after projecting the native 3D cubic
                // control net through the certified workplane frame.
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
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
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
                // This is the projected version of retained second-order
                // arc/cubic contact: exact workplane projection first, then
                // the same tangent and differentiated circle-incidence rows
                // used by the 2D package. The circle-contact row avoids
                // curvature division, matching the exact proof/replay boundary.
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
                    parts.contact.arc_endpoint_radius,
                    SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact,
                );
                for (axis, residual) in parts.contact.endpoint_incidence.into_iter().enumerate() {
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
                    parts.contact.radius_perpendicular,
                    SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected cubic tangent orientation", constraint.name),
                    parts.contact.orientation,
                    SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact,
                    ConstraintKind::GreaterOrEqual,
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
            }
            SketchConstraintKind::EqualAngleLines2 { a, b, c, d } => {
                // Equal unsigned angle is certified by squared cosine equality
                // rather than by evaluating an inverse trig function. This is
                // the exact-geometric-computation boundary applied to angle
                // constraints; branch-sensitive equality is handled by
                // `EqualOrientedAngleLines2`.
                let (Some(a), Some(b), Some(c), Some(d)) = (
                    self.line2_direction(a, constraint, rows),
                    self.line2_direction(b, constraint, rows),
                    self.line2_direction(c, constraint, rows),
                    self.line2_direction(d, constraint, rows),
                ) else {
                    return;
                };
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    squared_cosine_angle_residual(&a, &b, &c, &d),
                    SketchResidualStrategy::SquaredCosineAngleEquality,
                );
            }
            SketchConstraintKind::EqualOrientedAngleLines2 { a, b, c, d } => {
                // Branch-sensitive angle equality is certified by the exact
                // angle vector `(dot, cross)`. The exact-decision discipline motivates avoiding
                // `atan2` in the proof path; the second row is a predicate that
                // rejects the opposite/supplemental angle-vector branch.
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
                    ConstraintKind::GreaterOrEqual,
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
                    ConstraintKind::GreaterOrEqual,
                    Real::one(),
                );
            }
            SketchConstraintKind::ProjectedParallelLines3 { workplane, a, b } => {
                // Projected parallelism is certified by the exact U/V
                // direction cross product after replaying the retained
                // workplane unit guard. The exact-decision discipline keeps the projected
                // predicate as the acceptance boundary; the unit-quaternion construction
                // quaternion frame supplies the polynomial projection.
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
                    parts.cross,
                    SketchResidualStrategy::ProjectedDirectionCrossProduct,
                );
            }
            SketchConstraintKind::ProjectedPerpendicularLines3 { workplane, a, b } => {
                // Projected perpendicularity replays the exact U/V direction
                // dot product under the same retained workplane guard. No
                // normalized projected directions or primitive-float angles
                // are trusted as proof.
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
                    parts.dot,
                    SketchResidualStrategy::ProjectedDirectionDotProduct,
                );
            }
            SketchConstraintKind::ProjectedSameDirectionLines3 { workplane, a, b } => {
                // This is the branch-sensitive projected counterpart of
                // `SameDirectionLines2`: cross == 0 proves common projected
                // support, and dot >= 0 certifies the same orientation branch.
                // Both predicates are exact polynomial replay rows under the
                // retained workplane unit guard, under the exact-decision discipline.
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
                    parts.cross,
                    SketchResidualStrategy::ProjectedDirectionSameOrientation,
                );
                self.push_residual_with_kind(
                    problem,
                    rows,
                    constraint,
                    format!("{} projected orientation", constraint.name),
                    parts.dot,
                    SketchResidualStrategy::ProjectedDirectionSameOrientation,
                    ConstraintKind::GreaterOrEqual,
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
                // the exact-geometric-computation model keeps
                // geometric decisions at exact predicate replay. A reflected
                // pair across a line is therefore certified by midpoint
                // incidence and perpendicularity, both using the unnormalized
                // retained line direction.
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
            }
            SketchConstraintKind::ProjectedSymmetricLine3 {
                workplane,
                a,
                b,
                axis,
            } => {
                // This is the workplane-projected counterpart of retained
                // line symmetry. The proof rows are exactly the 2D
                // midpoint-on-axis and perpendicular-offset predicates after
                // linear projection through the certified U/V frame; no
                // reflected point or normalized projected axis is constructed.
                // the exact-decision discipline supplies the exact replay boundary, and the unit-quaternion construction
                // supplies the unit-quaternion frame polynomial.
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
            }
            SketchConstraintKind::SymmetricWorkplane3 { a, b, workplane } => {
                // This is the retained 3D mirror-plane package. Following the exactness boundary
                //, the workplane is not normalized by a proposal engine:
                // exact replay first checks the unit-quaternion guard, then
                // proves midpoint incidence and normal offset using the
                // the unit-quaternion construction unit-quaternion frame polynomial.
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
                let Some(point) = self.point_coordinates(point, constraint, rows) else {
                    return;
                };
                let Some(circle) = self.entity(circle) else {
                    rows.push(missing_entity_row(constraint, circle));
                    return;
                };
                let SketchEntityKind::Circle2(circle) = &circle.kind else {
                    rows.push(wrong_entity_row(constraint, circle.handle, "circle"));
                    return;
                };
                let (Some(center), Some(radius)) = (
                    self.point_coordinates(circle.center, constraint, rows),
                    self.distance_expr(circle.radius, constraint, rows),
                ) else {
                    return;
                };
                if point.len() != 2 || center.len() != 2 {
                    rows.push(wrong_entity_row(
                        constraint,
                        point.handle,
                        "2D point compatible with circle",
                    ));
                    return;
                }
                let residual =
                    squared_distance(&point.exprs, &center.exprs) - radius.clone() * radius;
                self.push_residual(
                    problem,
                    rows,
                    constraint,
                    constraint.name.clone(),
                    residual,
                    SketchResidualStrategy::SquaredIncidence,
                );
            }
            SketchConstraintKind::PointOnArc2 { point, arc, sweep } => {
                // Point-on-arc incidence is a retained branch package, not a
                // point-on-circle shortcut. The exact-decision discipline requires the endpoint
                // radius facts, point radius fact, selected sweep predicate,
                // and selected point-sector predicate to replay explicitly.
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
            }
            SketchConstraintKind::PointOnCubic2 {
                point,
                cubic,
                parameter,
            } => {
                // This is retained cubic-Bezier incidence, not a sampled
                // curve test. The exact-decision discipline puts trust in exact replay, so the
                // de Casteljau/Bernstein curve equations are emitted per axis
                // and the segment-domain assumption for `t` remains an
                // explicit parameter-domain or range obligation.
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
                // This is retained cubic-Bezier incidence after exact
                // workplane projection. The 3D point is projected through the
                // certified U/V frame, then the same de Casteljau/Bernstein
                // coordinate equations are replayed against the 2D cubic.
                // the exact-decision discipline keeps projection, parameter, and curve source
                // objects explicit; the unit-quaternion construction supplies the frame, and
                // the Bernstein construction supplies the Bernstein curve model.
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
                // This is retained 3D cubic incidence through a workplane
                // projection: the point and every cubic control point are
                // projected into U/V before exact Bernstein replay. Projection
                // and curve evaluation both remain proof rows rather than
                // proposal-side coordinate baking.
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
                // the exact-geometric-computation model keeps
                // the semantic relation separate from the exact predicate
                // that certifies it. Monotonicity lowers to one scalar
                // inequality and lets candidate replay prove the sign.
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
                // This is the scalar form of a design-rule margin. Following
                // the exact-decision discipline, the margin is retained as exact input and checked
                // before it participates in the proof polynomial.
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

    /// Require the direction named by this operand label to have positive squared length at
    /// the candidate, preserving its source constraint and metric strategy in the generic row.
    fn push_support_guard(
        &self,
        problem: &mut Problem,
        rows: &mut Vec<SketchGeneratedRow>,
        constraint: &SketchConstraint,
        label: &str,
        squared_length: Expr,
        strategy: SketchResidualStrategy,
    ) {
        self.push_residual_with_kind(
            problem,
            rows,
            constraint,
            format!("{} {label}", constraint.name),
            squared_length,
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

    /// Resolve the planar query, arc geometry and selected sweep to build radial and angular
    /// membership conditions.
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

    /// Project the point relative to the origin, then subtract the circle center and form the
    /// squared-radius residual.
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
            incidence: squared_norm2(&offset) - radius.clone() * radius,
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

    /// Project the point relative to the workplane origin and reuse the planar arc’s radius,
    /// sweep and point-sector equations.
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
    /// center to form the denominator-cleared tangency residual.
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
        let direction_squared = direction_uv[0].clone() * direction_uv[0].clone()
            + direction_uv[1].clone() * direction_uv[1].clone();
        Some(ProjectedLineCircleTangentExprs {
            quaternion,
            tangency: cross.clone() * cross - radius.clone() * radius * direction_squared,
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
            matches!(branch, SketchCircleTangencyBranch::External),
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

    /// Retain the signed determinant, its square, squared projected direction and distance
    /// parameter for the exact metric row and signed proposals.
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

    /// Resolve the planar point and two segment endpoints and form the determinant for
    /// incidence on their supporting line.
    fn point_line_incidence_expr(
        &self,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<Expr> {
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
        Some(direction_cross2(&point_delta, &line_direction))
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
        })
    }

    /// Resolve the spatial geometry and evaluate its squared determinant and squared line
    /// length using the supplied workplane quaternion.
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

    /// Pair a segment’s squared projected direction with the retained radius symbol of a planar
    /// circle or arc.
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

    /// Resolve both projected segments and the query, keeping the supporting-line distance
    /// numerator and denominator separate for cross multiplication.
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
    /// Resolve the chosen planar endpoints and inward line direction for contact with the selected
    /// traversal of the circular arc.
    fn arc_line_tangent_exprs(
        &self,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
        orientation: SketchTangentOrientation,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ArcLineTangentExprs> {
        let arc = self.arc2_endpoint_parts(arc, arc_endpoint, constraint, rows)?;
        let line = self.line2_endpoint_tangent(line, line_endpoint, constraint, rows)?;
        Some(arc_line_tangent_exprs(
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
    /// before comparing with the selected planar arc endpoint.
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
    ) -> Option<ProjectedArcLineTangentExprs> {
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
        Some(ProjectedArcLineTangentExprs {
            quaternion,
            tangent: arc_line_tangent_exprs(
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
    /// chosen planar arc endpoint.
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
    ) -> Option<ProjectedArcCubicCurveTangentExprs> {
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
        Some(ProjectedArcCubicCurveTangentExprs {
            quaternion,
            tangent: arc_cubic_tangent_exprs(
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
    /// Evaluate the spatial cubic in the workplane chart through second order and compare with the
    /// selected arc endpoint and traversal.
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
    /// Evaluate the planar cubic at its retained parameter and compare its point and tangent with
    /// the selected arc endpoint and traversal.
    fn arc_cubic_tangent_exprs(
        &self,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        orientation: SketchTangentOrientation,
        constraint: &SketchConstraint,
        rows: &mut Vec<SketchGeneratedRow>,
    ) -> Option<ArcCubicTangentExprs> {
        let arc = self.arc2_endpoint_parts(arc, arc_endpoint, constraint, rows)?;
        let cubic = self.cubic2_point_tangent_exprs(cubic, parameter, constraint, rows)?;
        Some(arc_cubic_tangent_exprs(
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
    /// geometric reflection requires a nonzero projected axis.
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
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Compare the planar cubic position and its first two derivatives with a circular arc at the
    /// selected endpoint and orientation.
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
    /// determinant and inner-product invariants.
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
    /// common workplane.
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

    /// Return the planar determinant and dot product for two spatial segment directions in a
    /// common frame.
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
        Some(ProjectedDirectionRelationExprs {
            cross: direction_cross2(&a, &b),
            dot: direction_dot2(&a, &b),
            quaternion,
        })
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
    /// point after resolving all four control points.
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
    /// retained parameter.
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
    /// projected into the same workplane.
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
    /// both derivatives at the retained parameter.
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
    /// direction.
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
    /// recording missing or incompatible references.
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
    /// minor-arc length, retaining the symbolic inverse cosine.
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
    /// the sweep length equations.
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
            sweep.is_major(),
            sweep.requires_positive_cross(),
        ))
    }

    /// Project the spatial segment displacement and compare it with the selected sweep of an arc
    /// already expressed in workplane coordinates.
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
                sweep.is_major(),
                sweep.requires_positive_cross(),
            ),
            quaternion,
        })
    }

    /// Return the squared determinant and squared line length for a planar supporting-line
    /// distance. Their quotient requires distinct line endpoints.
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

/// Retain the denominator expression as a strict positivity obligation for the metric strategy.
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
/// parameter domain.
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

/// Point-pair metric terms for comparison with a distance carrier.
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
}

/// Contact of a planar arc with a spatial line endpoint in workplane coordinates.
#[derive(Clone, Debug)]
struct ProjectedArcLineTangentExprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// Arc and projected line endpoint contact terms.
    tangent: ArcLineTangentExprs,
}

/// Contact of a planar arc with a projected spatial cubic.
#[derive(Clone, Debug)]
struct ProjectedArcCubicCurveTangentExprs {
    /// Scalar-first quaternion for the workplane unit equation.
    quaternion: [Expr; 4],
    /// Incidence and oriented tangent terms at the chosen arc endpoint and cubic parameter.
    tangent: ArcCubicTangentExprs,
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
    /// Determinant testing incidence of the point-pair midpoint on the projected axis.
    midpoint_on_axis: Expr,
    /// Dot product testing perpendicularity of the interpoint displacement to the axis.
    perpendicular_offset: Expr,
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

/// Terms for comparing a projected spatial point pair to a planar radius.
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
}

/// Point-on-cubic equations in the common workplane chart.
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
    /// Signed planar determinant of the directions.
    cross: Expr,
    /// Planar inner product of the directions.
    dot: Expr,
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

/// Cross-multiply squared angle cosines for two direction pairs. Squaring identifies
/// supplementary angles and a zero direction makes the equality vacuous.
fn squared_cosine_angle_residual(
    a: &[Expr; 2],
    b: &[Expr; 2],
    c: &[Expr; 2],
    d: &[Expr; 2],
) -> Expr {
    let first_dot = direction_dot2(a, b);
    let second_dot = direction_dot2(c, d);
    first_dot.clone() * first_dot * squared_norm2(c) * squared_norm2(d)
        - second_dot.clone() * second_dot * squared_norm2(a) * squared_norm2(b)
}

/// Divide the planar dot product by the product of the two lengths. Both direction vectors must
/// be nonzero.
fn angle_cosine_expr(a: &[Expr; 2], b: &[Expr; 2]) -> Expr {
    direction_dot2(a, b) / (squared_norm2(a).sqrt() * squared_norm2(b).sqrt())
}
